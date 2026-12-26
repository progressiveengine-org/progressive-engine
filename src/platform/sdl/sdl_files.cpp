// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.5 (G5, docs/EDITOR.md 7.3): files between the app and the user – what a web page does with
 * `<input type="file">`, a download and `navigator.share` (plat::pickFile, saveFile, shareFile).
 *
 *  - choosing a file: SDL's file dialog – the system's on the desktop; on Android the documents'
 *    picker (ACTION_OPEN_DOCUMENT – the SDL fork's NativeActivity carries it), whose answer is a
 *    `content://` address that SDL reads as a file; its name is asked of the ContentResolver;
 *  - saving (a patch, an exported asset): on the desktop the system's save dialog, beginning in the
 *    user's Downloads (where no dialog can be shown – no portal, no zenity –, the file is written
 *    into Downloads as a browser does); on Android into the device's Downloads (MediaStore, Android
 *    10 and newer – no question, as a phone's browser downloads), before Android 10 through the
 *    documents' "save as" (ACTION_CREATE_DOCUMENT);
 *  - sharing (Android): the file saved so, then the system's share sheet (ACTION_SEND with the
 *    file's content:// address, readable by the app chosen).  The desktop has no share sheet:
 *    plat::canShareFiles is false there, and a share is a save.
 *
 * The dialogs answer on a thread of their own (desktop) or in SDL's event loop (Android); the game
 * asks again every 50 ms (pickFile), or the answer writes the file itself (saveFile).
 */
#include "platform/sdl/sdl_host.h"

#include <cstdio>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <SDL3/SDL.h>

#include "core/config.h"
#include "core/task.h"
#include "platform/native/native.h"
#include "platform/plat.h"

#if defined(SDL_PLATFORM_ANDROID)
#include <jni.h>
#endif

namespace fs::sdl {

namespace {

/** ".glb,.png,image/png" → "glb;png" (SDL's filter: extensions only) */
std::string patternOf(const std::string& accept) {
  std::string pattern, cur;
  for (size_t i = 0; i <= accept.size(); i++) {
    const char c = i < accept.size() ? accept[i] : ',';
    if (c == ',') {
      // (a MIME type is no extension: left out – the extensions beside it say the same)
      if (!cur.empty() && cur.find('/') == std::string::npos) pattern += (pattern.empty() ? "" : ";") + cur;
      cur.clear();
    } else if (c != '.' && c != ' ' && c != '*') cur += c;
  }
  return pattern;
}

/** the bytes written to a path SDL can open (a file, or Android's content:// address) */
bool writeTo(const std::string& path, const Bytes& bytes) {
  SDL_IOStream* io = SDL_IOFromFile(path.c_str(), "wb");
  if (!io) return false;
  const bool ok = bytes.empty() || SDL_WriteIO(io, bytes.data(), bytes.size()) == bytes.size();
  return SDL_CloseIO(io) && ok;
}

/** the file's own name only: nothing a name could say leads out of the folder */
std::string plainName(const std::string& name) {
  std::string plain;
  for (char c : name) plain += (c == '/' || c == '\\' || c == ':') ? '_' : c;
  return plain.empty() ? std::string("file") : plain;
}

#if defined(SDL_PLATFORM_ANDROID)

/** a Java exception happened: told, cleared, and true */
bool thrown(JNIEnv* env, const char* what) {
  if (!env->ExceptionCheck()) return false;
  env->ExceptionDescribe();
  env->ExceptionClear();
  std::fprintf(stderr, "%s-sdl: files: %s went wrong (Java's exception above)\n", PE_LOG_TAG, what);
  return true;
}

/** a local frame for JNI's references, given back when it goes */
struct Frame {
  JNIEnv* env;
  bool ok;
  explicit Frame(JNIEnv* e) : env(e), ok(e && e->PushLocalFrame(64) == 0) {}
  ~Frame() {
    if (ok) env->PopLocalFrame(nullptr);
  }
};

int sdkInt(JNIEnv* env) {
  jclass v = env->FindClass("android/os/Build$VERSION");
  if (thrown(env, "Build.VERSION") || !v) return 0;
  const jint n = env->GetStaticIntField(v, env->GetStaticFieldID(v, "SDK_INT", "I"));
  return thrown(env, "SDK_INT") ? 0 : n;
}

jobject resolverOf(JNIEnv* env, jobject activity) {
  jobject r = env->CallObjectMethod(activity, env->GetMethodID(env->GetObjectClass(activity), "getContentResolver", "()Landroid/content/ContentResolver;"));
  return thrown(env, "getContentResolver") ? nullptr : r;
}

jobject uriOf(JNIEnv* env, const std::string& text) {
  jclass u = env->FindClass("android/net/Uri");
  jobject uri = env->CallStaticObjectMethod(u, env->GetStaticMethodID(u, "parse", "(Ljava/lang/String;)Landroid/net/Uri;"), env->NewStringUTF(text.c_str()));
  return thrown(env, "Uri.parse") ? nullptr : uri;
}

std::string utf8(JNIEnv* env, jstring s) {
  if (!s) return "";
  const char* c = env->GetStringUTFChars(s, nullptr);
  std::string out = c ? c : "";
  if (c) env->ReleaseStringUTFChars(s, c);
  return out;
}

/** the name the documents' provider gives a content:// address (OpenableColumns.DISPLAY_NAME) – '' when it says none */
std::string displayName(const std::string& address) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  Frame frame(env);
  auto activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
  if (!frame.ok || !activity) return "";
  jobject resolver = resolverOf(env, activity);
  jobject uri = uriOf(env, address);
  if (!resolver || !uri) return "";
  jobjectArray columns = env->NewObjectArray(1, env->FindClass("java/lang/String"), env->NewStringUTF("_display_name"));
  jobject cursor = env->CallObjectMethod(resolver,
                                         env->GetMethodID(env->GetObjectClass(resolver), "query",
                                                          "(Landroid/net/Uri;[Ljava/lang/String;Ljava/lang/String;[Ljava/lang/String;Ljava/lang/String;)Landroid/database/Cursor;"),
                                         uri, columns, nullptr, nullptr, nullptr);
  if (thrown(env, "query") || !cursor) return "";
  jclass cc = env->GetObjectClass(cursor);
  std::string name;
  if (env->CallBooleanMethod(cursor, env->GetMethodID(cc, "moveToFirst", "()Z")) && !thrown(env, "moveToFirst")) {
    auto s = static_cast<jstring>(env->CallObjectMethod(cursor, env->GetMethodID(cc, "getString", "(I)Ljava/lang/String;"), 0));
    if (!thrown(env, "getString")) name = utf8(env, s);
  }
  env->CallVoidMethod(cursor, env->GetMethodID(cc, "close", "()V"));
  thrown(env, "close");
  return name;
}

/**
 * Android 10 and newer: the file into the device's Downloads (folder DriveSim), as a phone's browser downloads – its
 * content:// address ('' when it could not be done, or before Android 10).
 */
std::string intoDownloads(const plat::native::SavedFile& f) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  Frame frame(env);
  auto activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
  if (!frame.ok || !activity || sdkInt(env) < 29) return "";
  jobject resolver = resolverOf(env, activity);
  if (!resolver) return "";
  jclass cvClass = env->FindClass("android/content/ContentValues");
  jobject values = env->NewObject(cvClass, env->GetMethodID(cvClass, "<init>", "()V"));
  const jmethodID put = env->GetMethodID(cvClass, "put", "(Ljava/lang/String;Ljava/lang/String;)V");
  env->CallVoidMethod(values, put, env->NewStringUTF("_display_name"), env->NewStringUTF(plainName(f.name).c_str()));
  env->CallVoidMethod(values, put, env->NewStringUTF("mime_type"), env->NewStringUTF(f.mime.empty() ? "application/octet-stream" : f.mime.c_str()));
  const std::string dlSubdir = std::string("Download/") + PE_GAME_NAME;
  env->CallVoidMethod(values, put, env->NewStringUTF("relative_path"), env->NewStringUTF(dlSubdir.c_str()));
  if (thrown(env, "ContentValues")) return "";
  jclass downloads = env->FindClass("android/provider/MediaStore$Downloads");
  if (thrown(env, "MediaStore.Downloads") || !downloads) return "";
  jobject collection = env->GetStaticObjectField(downloads, env->GetStaticFieldID(downloads, "EXTERNAL_CONTENT_URI", "Landroid/net/Uri;"));
  if (thrown(env, "EXTERNAL_CONTENT_URI") || !collection) return "";
  jmethodID insertMid = env->GetMethodID(env->GetObjectClass(resolver), "insert", "(Landroid/net/Uri;Landroid/content/ContentValues;)Landroid/net/Uri;");
  jobject uri = env->CallObjectMethod(resolver, insertMid, collection, values);
  if (thrown(env, "insert") || !uri) {
    // 3.1.3: Some Android 11-15 OEMs reject custom MIME types (e.g. application/gpx+xml) on MediaStore.Downloads.
    // Retry with application/octet-stream so export & share always obtain a valid content:// URI.
    env->CallVoidMethod(values, put, env->NewStringUTF("mime_type"), env->NewStringUTF("application/octet-stream"));
    if (thrown(env, "ContentValues fallback")) return "";
    uri = env->CallObjectMethod(resolver, insertMid, collection, values);
    if (thrown(env, "insert fallback") || !uri) return "";
  }
  const std::string address = utf8(env, static_cast<jstring>(env->CallObjectMethod(uri, env->GetMethodID(env->GetObjectClass(uri), "toString", "()Ljava/lang/String;"))));
  if (thrown(env, "toString")) return "";
  return writeTo(address, f.bytes) ? address : std::string();
}

/** the system's share sheet for a file at a content:// address */
bool shareAddress(const std::string& address, const std::string& mime, const std::string& name) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  Frame frame(env);
  auto activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
  if (!frame.ok || !activity) return false;
  jobject uri = uriOf(env, address);
  if (!uri) return false;
  // 3.1.3: Standardize custom MIME types like application/gpx+xml to "*/*" so messaging, mail,
  // and navigation apps all appear in the Android share chooser instead of matching zero targets.
  std::string shareMime = mime.empty() ? std::string("*/*") : mime;
  if (shareMime.rfind("image/", 0) != 0 && shareMime.rfind("video/", 0) != 0 &&
      shareMime.rfind("audio/", 0) != 0 && shareMime.rfind("text/", 0) != 0 &&
      shareMime != "application/pdf" && shareMime != "application/json") {
    shareMime = "*/*";
  }
  jclass ic = env->FindClass("android/content/Intent");
  jobject send = env->NewObject(ic, env->GetMethodID(ic, "<init>", "(Ljava/lang/String;)V"), env->NewStringUTF("android.intent.action.SEND"));
  env->CallObjectMethod(send, env->GetMethodID(ic, "setType", "(Ljava/lang/String;)Landroid/content/Intent;"), env->NewStringUTF(shareMime.c_str()));
  env->CallObjectMethod(send, env->GetMethodID(ic, "putExtra", "(Ljava/lang/String;Landroid/os/Parcelable;)Landroid/content/Intent;"), env->NewStringUTF("android.intent.extra.STREAM"), uri);
  env->CallObjectMethod(send, env->GetMethodID(ic, "putExtra", "(Ljava/lang/String;Ljava/lang/String;)Landroid/content/Intent;"), env->NewStringUTF("android.intent.extra.TITLE"), env->NewStringUTF(name.c_str()));
  env->CallObjectMethod(send, env->GetMethodID(ic, "putExtra", "(Ljava/lang/String;Ljava/lang/String;)Landroid/content/Intent;"), env->NewStringUTF("android.intent.extra.SUBJECT"), env->NewStringUTF(name.c_str()));
  // 3.1.3: Android 10+ requires ClipData on both the SEND intent and the chooser for FLAG_GRANT_READ_URI_PERMISSION.
  jobject clip = nullptr;
  if (jclass cdCls = env->FindClass("android/content/ClipData")) {
    if (jmethodID newRaw = env->GetStaticMethodID(cdCls, "newRawUri", "(Ljava/lang/CharSequence;Landroid/net/Uri;)Landroid/content/ClipData;")) {
      clip = env->CallStaticObjectMethod(cdCls, newRaw, env->NewStringUTF(name.c_str()), uri);
    }
    thrown(env, "ClipData.newRawUri");
  }
  jmethodID setClip = clip ? env->GetMethodID(ic, "setClipData", "(Landroid/content/ClipData;)V") : nullptr;
  if (clip && setClip) {
    env->CallVoidMethod(send, setClip, clip);
    thrown(env, "send.setClipData");
  }
  // (FLAG_GRANT_READ_URI_PERMISSION: the app chosen may read it)
  env->CallObjectMethod(send, env->GetMethodID(ic, "addFlags", "(I)Landroid/content/Intent;"), 1);
  if (thrown(env, "the share intent")) return false;
  jobject chooser = env->CallStaticObjectMethod(ic, env->GetStaticMethodID(ic, "createChooser", "(Landroid/content/Intent;Ljava/lang/CharSequence;)Landroid/content/Intent;"), send,
                                                env->NewStringUTF(name.c_str()));
  if (thrown(env, "createChooser") || !chooser) return false;
  if (clip && setClip) {
    env->CallVoidMethod(chooser, setClip, clip);
    thrown(env, "chooser.setClipData");
  }
  // (FLAG_ACTIVITY_NEW_TASK is not needed: an activity starts it)
  env->CallObjectMethod(chooser, env->GetMethodID(ic, "addFlags", "(I)Landroid/content/Intent;"), 1);
  env->CallVoidMethod(activity, env->GetMethodID(env->GetObjectClass(activity), "startActivity", "(Landroid/content/Intent;)V"), chooser);
  return !thrown(env, "startActivity");
}

/** open an external http(s) URL in the device browser via ACTION_VIEW */
bool openUrlAndroid(const std::string& url) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  Frame frame(env);
  auto activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
  if (!frame.ok || !activity) return false;
  jobject uri = uriOf(env, url);
  if (!uri) return false;
  jclass ic = env->FindClass("android/content/Intent");
  jobject view = env->NewObject(ic, env->GetMethodID(ic, "<init>", "(Ljava/lang/String;Landroid/net/Uri;)V"),
                                env->NewStringUTF("android.intent.action.VIEW"), uri);
  if (thrown(env, "view intent") || !view) return false;
  env->CallVoidMethod(activity, env->GetMethodID(env->GetObjectClass(activity), "startActivity", "(Landroid/content/Intent;)V"), view);
  return !thrown(env, "openUrl startActivity");
}

#endif

/** what a save dialog is asked to write, and what to do then (the address written to – '' none) */
struct Pending {
  plat::native::SavedFile file;
  std::function<void(const std::string&)> then;
};

/** the system's save dialog (desktop; Android before 10: ACTION_CREATE_DOCUMENT); the file is written when it answers */
void saveDialog(const plat::native::SavedFile& f, std::function<void(const std::string&)> then) {
  auto* pending = new Pending{f, std::move(then)};
  std::string start;
#if !defined(SDL_PLATFORM_ANDROID)
  if (const char* d = SDL_GetUserFolder(SDL_FOLDER_DOWNLOADS)) start = std::string(d) + "/" + plainName(f.name);
#else
  start = plainName(f.name);
#endif
  const std::string ext = std::filesystem::path(f.name).extension().string();
  const std::string pattern = ext.size() > 1 ? ext.substr(1) : std::string("*");
  // (SDL copies the filters and the place before it returns)
  const SDL_DialogFileFilter filters[] = {{"", pattern.c_str()}};
  SDL_ShowSaveFileDialog(
      [](void* user, const char* const* list, int) {
        std::unique_ptr<Pending> p(static_cast<Pending*>(user));
        std::string written;
        if (!list) {
          // (no dialog here – no portal, no zenity: into the Downloads folder, as a browser does)
          std::fprintf(stderr, "%s-sdl: no save dialog (%s)\n", PE_LOG_TAG, SDL_GetError());
#if !defined(SDL_PLATFORM_ANDROID)
          if (const char* d = SDL_GetUserFolder(SDL_FOLDER_DOWNLOADS)) {
            const std::string path = std::string(d) + "/" + plainName(p->file.name);
            if (writeTo(path, p->file.bytes)) written = path;
          }
#endif
        } else if (list[0]) {
          if (writeTo(list[0], p->file.bytes)) written = list[0];
        }
        std::printf("%s-sdl: %s %s\n", PE_LOG_TAG, written.empty() ? "not saved:" : "saved", written.empty() ? p->file.name.c_str() : written.c_str());
        if (p->then) p->then(written);
      },
      pending, nullptr, pattern == "*" ? nullptr : filters, pattern == "*" ? 0 : 1, start.empty() ? nullptr : start.c_str());
}

}  // namespace

void installFiles() {
  // a file is chosen in the system's dialog – SDL answers on a thread of its own, the game asks again each 50 ms
  plat::native::pickHook = [](std::string accept) -> Task<std::optional<plat::PickedFile>> {
    struct Answer {
      SDL_Mutex* lock = SDL_CreateMutex();
      bool done = false;
      std::string path;
    };
    auto* answer = new Answer();
    const std::string pattern = patternOf(accept);
    const SDL_DialogFileFilter filters[] = {{"", pattern.c_str()}};
    SDL_ShowOpenFileDialog(
        [](void* user, const char* const* list, int) {
          auto* a = static_cast<Answer*>(user);
          SDL_LockMutex(a->lock);
          if (list && list[0]) a->path = list[0];
          a->done = true;
          SDL_UnlockMutex(a->lock);
        },
        answer, nullptr, pattern.empty() ? nullptr : filters, pattern.empty() ? 0 : 1, nullptr, false);
    for (;;) {
      SDL_LockMutex(answer->lock);
      const bool done = answer->done;
      SDL_UnlockMutex(answer->lock);
      if (done) break;
      co_await plat::sleep(50);
    }
    const std::string path = answer->path;
    SDL_DestroyMutex(answer->lock);
    delete answer;
    if (path.empty()) co_return std::nullopt;
    plat::PickedFile f;
#if defined(SDL_PLATFORM_ANDROID)
    // (a content:// address: the provider names the file; SDL reads it – plat::native::readFile is SDL_LoadFile here)
    if (path.rfind("content://", 0) == 0) {
      f.name = displayName(path);
      if (f.name.empty()) f.name = std::filesystem::path(path).filename().string();
    } else
#endif
      f.name = std::filesystem::path(path).filename().string();
    if (!plat::native::readFile(path, f.bytes)) {
      std::fprintf(stderr, "%s-sdl: the file chosen could not be read: %s\n", PE_LOG_TAG, path.c_str());
      co_return std::nullopt;
    }
    std::printf("%s-sdl: chosen %s (%zu bytes)\n", PE_LOG_TAG, f.name.c_str(), f.bytes.size());
    co_return f;
  };

  // (2.6, lane t: plat::pasteText & plat::copyText – the system's clipboard)
  plat::native::pasteHook = []() -> std::optional<std::string> {
    if (!SDL_HasClipboardText()) return std::nullopt;
    char* text = SDL_GetClipboardText();
    if (!text) return std::nullopt;
    std::string out(text);
    SDL_free(text);
    if (out.empty()) return std::nullopt;
    return out;
  };
  plat::native::copyHook = [](const std::string& text) { SDL_SetClipboardText(text.c_str()); };
  plat::native::openUrlHook = [](const std::string& url) {
    if (url.empty()) return;
#if defined(SDL_PLATFORM_ANDROID)
    if (!openUrlAndroid(url)) SDL_OpenURL(url.c_str());
#else
    SDL_OpenURL(url.c_str());
#endif
  };
  plat::native::confirmHook = [](const std::string& text) -> bool {
    static const SDL_MessageBoxButtonData buttons[] = {
        {SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "Cancel"},
        {SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, 1, "OK"},
    };
    const std::string title = sdl::appTitle().empty() ? std::string(PE_GAME_NAME) : sdl::appTitle();
    SDL_MessageBoxData data{};
    data.flags = SDL_MESSAGEBOX_WARNING;
    data.title = title.c_str();
    data.message = text.c_str();
    data.numbuttons = 2;
    data.buttons = buttons;
    int pressed = 1;
    if (SDL_ShowMessageBox(&data, &pressed)) return pressed == 1;
    // Fallback when SDL_ShowMessageBox is unsupported (e.g. Android NativeActivity fork or headless desktop portal).
    return sdl::showConfirmDialog(text);
  };
  plat::native::saveHook = [](const plat::native::SavedFile& f) {
#if defined(SDL_PLATFORM_ANDROID)
    const std::string at = intoDownloads(f);
    if (!at.empty()) {
      std::printf("%s-sdl: saved %s (Downloads/%s: %s)\n", PE_LOG_TAG, f.name.c_str(), PE_GAME_NAME, at.c_str());
      return true;
    }
#endif
    saveDialog(f, nullptr);
    return true;
  };

#if defined(SDL_PLATFORM_ANDROID)
  plat::native::shareHook = [](const plat::native::SavedFile& f) {
    const std::string at = intoDownloads(f);
    if (!at.empty()) {
      std::printf("%s-sdl: shared %s (%s)\n", PE_LOG_TAG, f.name.c_str(), at.c_str());
      return shareAddress(at, f.mime, f.name);
    }
    // (before Android 10: saved where the user says, then shared from there)
    const std::string mime = f.mime, name = f.name;
    saveDialog(f, [mime, name](const std::string& written) {
      if (!written.empty()) shareAddress(written, mime, name);
    });
    return true;
  };
#endif
}

}  // namespace fs::sdl
