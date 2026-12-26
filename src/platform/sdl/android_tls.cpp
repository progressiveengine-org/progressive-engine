// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.4 (lane w): `wss://` on Android (sdl_host.h: androidSecureStream) – Java's own TLS, asked through
 * JNI as the HTTP requests are (android_net.cpp): a java.net.Socket connected within the time
 * limit, wrapped by the platform's default SSLSocketFactory (its trust store – the system's roots
 * and the ones the user added – and SNI for the host name), the handshake, and then the host name
 * checked against the certificate with the platform's default HostnameVerifier (an SSLSocket does
 * not do that by itself).  Nothing is loosened.
 *
 * The WebSocket's thread reads and writes through it (platform/native/netstream.h): wait() reads
 * with the socket's timeout set to the time asked (a SocketTimeoutException: nothing came – the
 * socket stays good), what came is kept for readSome().  SDL attaches the thread to the Java VM
 * the first time it asks for its JNIEnv.
 */
#include "core/config.h"
#include "platform/sdl/sdl_host.h"

#if defined(__ANDROID__)

#include <SDL3/SDL.h>
#include <jni.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "platform/native/netstream.h"

namespace fs::sdl {

namespace {

/** a Java exception: cleared, told (unless `quiet` is its class), and true */
bool thrown(JNIEnv* env, const char* what, jclass quiet = nullptr, bool* wasQuiet = nullptr) {
  if (!env->ExceptionCheck()) return false;
  jthrowable t = env->ExceptionOccurred();
  env->ExceptionClear();
  if (quiet && t && env->IsInstanceOf(t, quiet)) {
    if (wasQuiet) *wasQuiet = true;
    env->DeleteLocalRef(t);
    return true;
  }
  std::string why = "?";
  if (t) {
    jclass c = env->GetObjectClass(t);
    jmethodID m = env->GetMethodID(c, "toString", "()Ljava/lang/String;");
    if (m) {
      auto s = static_cast<jstring>(env->CallObjectMethod(t, m));
      if (!env->ExceptionCheck() && s) {
        const char* chars = env->GetStringUTFChars(s, nullptr);
        why = chars ? chars : "?";
        if (chars) env->ReleaseStringUTFChars(s, chars);
        env->DeleteLocalRef(s);
      } else env->ExceptionClear();
    }
    env->DeleteLocalRef(c);
    env->DeleteLocalRef(t);
  }
  std::fprintf(stderr, "%s-sdl: wss (%s): %s\n", PE_LOG_TAG, what, why.c_str());
  return true;
}

class JavaTls : public plat::native::NetStream {
 public:
  jobject socket = nullptr;   // (global references)
  jobject in = nullptr;
  jobject out = nullptr;
  jbyteArray chunk = nullptr;
  jclass timeoutClass = nullptr;
  jmethodID setSoTimeout = nullptr, read = nullptr, write = nullptr, flush = nullptr, close = nullptr;
  std::string got;
  bool gone = false;
  int timeout = -1;

  ~JavaTls() override {
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) return;
    if (socket && close) {
      env->CallVoidMethod(socket, close);
      env->ExceptionClear();
    }
    for (jobject o : {socket, in, out, static_cast<jobject>(chunk), static_cast<jobject>(timeoutClass)})
      if (o) env->DeleteGlobalRef(o);
  }

  bool wait(bool write, int ms) override {
    if (write) return !gone;
    if (!got.empty()) return true;
    if (gone) return true;   // (readSome says it)
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      gone = true;
      return true;
    }
    const int t = std::max(1, ms);
    if (t != timeout) {
      env->CallVoidMethod(socket, setSoTimeout, t);
      if (thrown(env, "timeout")) {
        gone = true;
        return true;
      }
      timeout = t;
    }
    const jint k = env->CallIntMethod(in, read, chunk, 0, static_cast<jint>(env->GetArrayLength(chunk)));
    bool nothing = false;
    if (thrown(env, "read", timeoutClass, &nothing)) {
      if (nothing) return false;
      gone = true;
      return true;
    }
    if (k < 0) {
      gone = true;
      return true;
    }
    if (k > 0) {
      const size_t at = got.size();
      got.resize(at + static_cast<size_t>(k));
      env->GetByteArrayRegion(chunk, 0, k, reinterpret_cast<jbyte*>(got.data() + at));
    }
    return k > 0;
  }

  bool writeAll(const char* data, size_t n) override {
    if (gone) return false;
    if (n == 0) return true;
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env || env->PushLocalFrame(4) != 0) {
      if (env) env->ExceptionClear();
      return false;
    }
    jbyteArray bytes = env->NewByteArray(static_cast<jsize>(n));
    bool ok = bytes && !env->ExceptionCheck();
    if (ok) {
      env->SetByteArrayRegion(bytes, 0, static_cast<jsize>(n), reinterpret_cast<const jbyte*>(data));
      env->CallVoidMethod(out, write, bytes);
      if (!thrown(env, "write")) env->CallVoidMethod(out, flush);
      ok = !thrown(env, "write");
    } else env->ExceptionClear();
    env->PopLocalFrame(nullptr);
    if (!ok) gone = true;
    return ok;
  }

  long readSome(char* into, size_t n) override {
    if (!got.empty()) {
      const size_t k = std::min(n, got.size());
      got.copy(into, k);
      got.erase(0, k);
      return static_cast<long>(k);
    }
    return gone ? -1 : 0;
  }

  bool pending() const override { return !got.empty(); }
};

}  // namespace

std::unique_ptr<plat::native::NetStream> androidSecureStream(const std::string& host, const std::string& port, int ms) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  if (!env) return nullptr;
  if (env->PushLocalFrame(64) != 0) {
    env->ExceptionClear();
    return nullptr;
  }
  auto t = std::make_unique<JavaTls>();
  const bool ok = [&] {
    const jint portNumber = std::atoi(port.c_str());
    jstring jhost = env->NewStringUTF(host.c_str());
    // a plain socket, connected within the time limit
    jclass socketClass = env->FindClass("java/net/Socket");
    jclass addrClass = env->FindClass("java/net/InetSocketAddress");
    if (thrown(env, "classes") || !socketClass || !addrClass) return false;
    jobject addr = env->NewObject(addrClass, env->GetMethodID(addrClass, "<init>", "(Ljava/lang/String;I)V"), jhost, portNumber);
    if (thrown(env, "address") || !addr) return false;
    jobject plain = env->NewObject(socketClass, env->GetMethodID(socketClass, "<init>", "()V"));
    if (thrown(env, "socket") || !plain) return false;
    env->CallVoidMethod(plain, env->GetMethodID(socketClass, "connect", "(Ljava/net/SocketAddress;I)V"), addr, static_cast<jint>(ms));
    if (thrown(env, "connect")) {
      env->CallVoidMethod(plain, env->GetMethodID(socketClass, "close", "()V"));
      env->ExceptionClear();
      return false;
    }
    // (kept – closed with the stream – until the TLS socket holds it)
    t->socket = env->NewGlobalRef(plain);
    t->close = env->GetMethodID(socketClass, "close", "()V");
    // TLS over it: the platform's factory (its trust store), the host name for SNI
    jclass factoryClass = env->FindClass("javax/net/ssl/SSLSocketFactory");
    if (thrown(env, "SSLSocketFactory") || !factoryClass) return false;
    jobject factory = env->CallStaticObjectMethod(factoryClass, env->GetStaticMethodID(factoryClass, "getDefault", "()Ljavax/net/SocketFactory;"));
    if (thrown(env, "factory") || !factory) return false;
    jobject sock = env->CallObjectMethod(
        factory, env->GetMethodID(factoryClass, "createSocket", "(Ljava/net/Socket;Ljava/lang/String;IZ)Ljava/net/Socket;"), plain, jhost, portNumber,
        JNI_TRUE);
    if (thrown(env, "TLS socket") || !sock) return false;
    // (closing the TLS socket closes the plain one: autoClose)
    env->DeleteGlobalRef(t->socket);
    t->socket = env->NewGlobalRef(sock);
    jclass sslClass = env->FindClass("javax/net/ssl/SSLSocket");
    if (thrown(env, "SSLSocket") || !sslClass) return false;
    t->setSoTimeout = env->GetMethodID(socketClass, "setSoTimeout", "(I)V");
    env->CallVoidMethod(sock, t->setSoTimeout, static_cast<jint>(std::max(ms, 1000)));
    if (thrown(env, "timeout")) return false;
    // the handshake (the chain checked against the trust store), then the host name against the certificate
    env->CallVoidMethod(sock, env->GetMethodID(sslClass, "startHandshake", "()V"));
    if (thrown(env, "handshake")) return false;
    jobject session = env->CallObjectMethod(sock, env->GetMethodID(sslClass, "getSession", "()Ljavax/net/ssl/SSLSession;"));
    if (thrown(env, "session") || !session) return false;
    jclass httpsClass = env->FindClass("javax/net/ssl/HttpsURLConnection");
    jclass verifierClass = env->FindClass("javax/net/ssl/HostnameVerifier");
    if (thrown(env, "HostnameVerifier") || !httpsClass || !verifierClass) return false;
    jobject verifier =
        env->CallStaticObjectMethod(httpsClass, env->GetStaticMethodID(httpsClass, "getDefaultHostnameVerifier", "()Ljavax/net/ssl/HostnameVerifier;"));
    if (thrown(env, "HostnameVerifier") || !verifier) return false;
    const jboolean matches = env->CallBooleanMethod(
        verifier, env->GetMethodID(verifierClass, "verify", "(Ljava/lang/String;Ljavax/net/ssl/SSLSession;)Z"), jhost, session);
    if (thrown(env, "verify")) return false;
    if (!matches) {
      std::fprintf(stderr, "%s-sdl: wss: the certificate is not for %s\n", PE_LOG_TAG, host.c_str());
      return false;
    }
    // its streams
    jobject in = env->CallObjectMethod(sock, env->GetMethodID(socketClass, "getInputStream", "()Ljava/io/InputStream;"));
    jobject out = env->CallObjectMethod(sock, env->GetMethodID(socketClass, "getOutputStream", "()Ljava/io/OutputStream;"));
    if (thrown(env, "streams") || !in || !out) return false;
    jclass inClass = env->FindClass("java/io/InputStream");
    jclass outClass = env->FindClass("java/io/OutputStream");
    jclass timeoutClass = env->FindClass("java/net/SocketTimeoutException");
    if (thrown(env, "streams") || !inClass || !outClass || !timeoutClass) return false;
    t->in = env->NewGlobalRef(in);
    t->out = env->NewGlobalRef(out);
    t->timeoutClass = static_cast<jclass>(env->NewGlobalRef(timeoutClass));
    t->read = env->GetMethodID(inClass, "read", "([BII)I");
    t->write = env->GetMethodID(outClass, "write", "([B)V");
    t->flush = env->GetMethodID(outClass, "flush", "()V");
    jbyteArray chunk = env->NewByteArray(16384);
    if (thrown(env, "buffer") || !chunk) return false;
    t->chunk = static_cast<jbyteArray>(env->NewGlobalRef(chunk));
    return t->read && t->write && t->flush && t->setSoTimeout;
  }();
  env->PopLocalFrame(nullptr);
  if (!ok) return nullptr;   // (the destructor closes what was opened)
  return t;
}

}  // namespace fs::sdl

#endif  // __ANDROID__
