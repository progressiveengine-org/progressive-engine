// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The game as an APK (experimental – docs/SDL.md, "Android"): Android starts the activity
 * itself (org.libsdl.nativeapp.NativeActivity, the classes the SDL fork j4niwzis/SDL writes
 * out), SDL3 bridges it, and what runs once SDL has the window is main_sdl.cpp's main
 * (SDL_main.h names it SDL_main on Android).
 *
 * Taken from progressive-chat's src/main_android.cc (the same author, AGPL-3.0-only), with
 * the lessons written down there: Android throws stdout and stderr away – they are piped
 * into logcat here (`adb logcat -s fahrsim`), and a crash says its signal there before the
 * system's tombstone; the program runs on the thread SDL was given (the one events are told
 * to), not on a thread of its own.
 */
#include <SDL3/SDL.h>
#include <SDL3/SDL_nativeactivity.h>
#include <android/log.h>
#include <android/native_activity.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <ucontext.h>
#include <unistd.h>

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <jni.h>

#include "core/config.h"

extern "C" int SDL_main(int argc, char** argv);

namespace {

constexpr const char* TAG = PE_LOG_TAG;

/** what was there before ours (Android's debuggerd: it writes the tombstone – the backtrace – into logcat) */
struct sigaction before[32];

extern "C" void crashSaysWhere(int signo, siginfo_t* why, void* context) {
  __android_log_print(ANDROID_LOG_ERROR, TAG, "gone: signal %d, code %d, at %p", signo, why ? why->si_code : 0, why ? why->si_addr : nullptr);
  // where it was: the instruction, and in which library at which offset (llvm-symbolizer on the unstripped
  // libmain.so names the function – the CI emulator job does that)
  uintptr_t pc = 0;
  if (const auto* uc = static_cast<const ucontext_t*>(context)) {
#if defined(__x86_64__)
    pc = static_cast<uintptr_t>(uc->uc_mcontext.gregs[REG_RIP]);
#elif defined(__aarch64__)
    pc = static_cast<uintptr_t>(uc->uc_mcontext.pc);
#elif defined(__arm__)
    pc = static_cast<uintptr_t>(uc->uc_mcontext.arm_pc);
#elif defined(__i386__)
    pc = static_cast<uintptr_t>(uc->uc_mcontext.gregs[REG_EIP]);
#endif
  }
  Dl_info where{};
  if (pc && dladdr(reinterpret_cast<void*>(pc), &where) && where.dli_fbase)
    __android_log_print(ANDROID_LOG_ERROR, TAG, "gone: pc %p = %s+0x%zx", reinterpret_cast<void*>(pc), where.dli_fname ? where.dli_fname : "?",
                        static_cast<size_t>(pc - reinterpret_cast<uintptr_t>(where.dli_fbase)));
  else __android_log_print(ANDROID_LOG_ERROR, TAG, "gone: pc %p", reinterpret_cast<void*>(pc));
  // (on to Android's own handler: the tombstone with the whole backtrace; else the default – the process ends)
  const struct sigaction& was = before[signo];
  if ((was.sa_flags & SA_SIGINFO) && was.sa_sigaction) {
    sigaction(signo, &was, nullptr);
    was.sa_sigaction(signo, why, context);
    return;
  }
  if (was.sa_handler != SIG_DFL && was.sa_handler != SIG_IGN && was.sa_handler != nullptr) {
    sigaction(signo, &was, nullptr);
    was.sa_handler(signo);
    return;
  }
  std::signal(signo, SIG_DFL);
  std::raise(signo);
}

struct CrashWatcher {
  CrashWatcher() {
    for (int one : {SIGSEGV, SIGBUS, SIGILL, SIGFPE, SIGABRT}) {
      struct sigaction how {};
      how.sa_sigaction = &crashSaysWhere;
      sigemptyset(&how.sa_mask);
      how.sa_flags = SA_SIGINFO | SA_ONSTACK | SA_RESTART;
      sigaction(one, &how, &before[one]);
    }
  }
} watcher;

/** stdout and stderr into logcat, line by line (once a process: an activity made again keeps it) */
void outputToLogcat() {
  static bool done = false;
  if (std::exchange(done, true)) return;
  int ends[2];
  if (pipe(ends) != 0) return;
  (void)fcntl(ends[1], F_SETPIPE_SZ, 1 << 20);   // (room for a burst: a full pipe would hold the game's thread)
  if (dup2(ends[1], STDOUT_FILENO) < 0 || dup2(ends[1], STDERR_FILENO) < 0) {
    close(ends[0]);
    close(ends[1]);
    return;
  }
  close(ends[1]);
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  std::setvbuf(stderr, nullptr, _IONBF, 0);
  std::thread([from = ends[0]] {
    std::string pending;
    char chunk[1024];
    for (;;) {
      const ssize_t got = read(from, chunk, sizeof chunk);
      if (got <= 0) return;
      pending.append(chunk, static_cast<size_t>(got));
      for (size_t end; (end = pending.find('\n')) != std::string::npos; pending.erase(0, end + 1)) {
        pending[end] = '\0';
        __android_log_write(ANDROID_LOG_INFO, TAG, pending.c_str());
      }
      if (pending.size() > 3000) {
        __android_log_write(ANDROID_LOG_INFO, TAG, pending.c_str());
        pending.clear();
      }
    }
  }).detach();
}

/**
 * The words the activity was started with (`am start … --es args "--script=…"`): handed to the game as its
 * command line (the CI emulator check scripts a run through the menus with it – docs/SDL.md).  Read once, on the
 * activity's own thread, where its JNIEnv is.
 */
std::string startArgs;

void readStartArgs(ANativeActivity* activity) {
  JNIEnv* env = activity ? activity->env : nullptr;
  if (!env || !activity->clazz) return;
  jclass cls = env->GetObjectClass(activity->clazz);
  jmethodID getIntent = cls ? env->GetMethodID(cls, "getIntent", "()Landroid/content/Intent;") : nullptr;
  jobject intent = getIntent ? env->CallObjectMethod(activity->clazz, getIntent) : nullptr;
  if (env->ExceptionCheck()) env->ExceptionClear();
  if (!intent) return;
  jclass icls = env->GetObjectClass(intent);
  jmethodID getExtra = icls ? env->GetMethodID(icls, "getStringExtra", "(Ljava/lang/String;)Ljava/lang/String;") : nullptr;
  jstring key = env->NewStringUTF("args");
  auto value = getExtra ? static_cast<jstring>(env->CallObjectMethod(intent, getExtra, key)) : nullptr;
  if (env->ExceptionCheck()) env->ExceptionClear();
  if (value) {
    const char* chars = env->GetStringUTFChars(value, nullptr);
    if (chars) {
      startArgs = chars;
      env->ReleaseStringUTFChars(value, chars);
    }
    env->DeleteLocalRef(value);
  }
  env->DeleteLocalRef(key);
  env->DeleteLocalRef(intent);
}

int run(int, char**) {
  outputToLogcat();
  {
    pthread_attr_t was;
    size_t tall = 0;
    void* low = nullptr;
    if (pthread_getattr_np(pthread_self(), &was) == 0) {
      pthread_attr_getstack(&was, &low, &tall);
      pthread_attr_destroy(&was);
    }
    __android_log_print(ANDROID_LOG_INFO, TAG, "started (the stack: %zu bytes)", tall);
  }
  // the program's name, then the start's words (split at blanks; a word "--script=…" may hold blanks of its own
  // only where it is the last one)
  std::vector<std::string> words = {std::string(PE_LOG_TAG) + "-sdl"};
  {
    std::string cur;
    for (size_t i = 0; i < startArgs.size(); i++) {
      const char c = startArgs[i];
      if (c == ' ' && !(cur.rfind("--script=", 0) == 0)) {
        if (!cur.empty()) words.push_back(cur);
        cur.clear();
      } else cur += c;
    }
    if (!cur.empty()) words.push_back(cur);
  }
  if (words.size() > 1) __android_log_print(ANDROID_LOG_INFO, TAG, "started with: %s", startArgs.c_str());
  std::vector<char*> argv;
  for (std::string& w : words) argv.push_back(w.data());
  argv.push_back(nullptr);
  const int said = SDL_main(static_cast<int>(words.size()), argv.data());
  __android_log_print(ANDROID_LOG_INFO, TAG, "it answered %d", said);
  return said;
}

}  // namespace

extern "C" __attribute__((visibility("default"))) void ANativeActivity_onCreate(ANativeActivity* activity, void* saved, size_t size) {
  readStartArgs(activity);
  SDL_AndroidNativeActivity(activity, saved, size, run);
}
