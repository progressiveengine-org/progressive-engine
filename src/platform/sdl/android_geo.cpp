// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Smartphone GPS / network geolocation on Android (sdl_host.h: installGeolocation).
 *
 * Uses JNI directly against android.app.Activity (checkSelfPermission / requestPermissions)
 * and android.location.LocationManager (getProviders / getLastKnownLocation), matching the
 * zero-Java NativeActivity architecture of android_net.cpp and sdl_files.cpp.
 *
 * Because j4niwzis/SDL's NativeActivity stub does not implement SDL_RequestAndroidPermission,
 * we call Activity.requestPermissions directly on the first location request and wait on a
 * detached worker thread without stalling the GL/UI loop, delivering the fix back on the
 * main thread via plat::native::post().
 */
#include "core/config.h"
#include "platform/sdl/sdl_host.h"

#if defined(__ANDROID__)

#include <SDL3/SDL.h>
#include <jni.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "platform/native/maps_native.h"
#include "platform/native/native.h"
#include "platform/native/sensors_native.h"

namespace fs::sdl {

namespace {

constexpr jint LOCATION_REQ_CODE = 4201;
constexpr const char* PERM_FINE = "android.permission.ACCESS_FINE_LOCATION";
constexpr const char* PERM_COARSE = "android.permission.ACCESS_COARSE_LOCATION";

std::atomic<bool> gPromptActive{false};
std::atomic<bool> gPermDenied{false};

struct JniFrame {
  JNIEnv* env;
  bool ok;
  explicit JniFrame(JNIEnv* e, jint cap = 64) : env(e), ok(e && e->PushLocalFrame(cap) == 0) {
    if (e && !ok) e->ExceptionClear();
  }
  ~JniFrame() {
    if (ok) env->PopLocalFrame(nullptr);
  }
};

bool clearExc(JNIEnv* env, const char* what) {
  if (!env->ExceptionCheck()) return false;
  env->ExceptionClear();
  std::fprintf(stderr, "%s-sdl: geo: Java exception in %s\n", PE_LOG_TAG, what);
  return true;
}

int androidSdkInt(JNIEnv* env) {
  jclass ver = env->FindClass("android/os/Build$VERSION");
  if (clearExc(env, "Build.VERSION") || !ver) return 0;
  jfieldID f = env->GetStaticFieldID(ver, "SDK_INT", "I");
  if (clearExc(env, "SDK_INT") || !f) return 0;
  const jint sdk = env->GetStaticIntField(ver, f);
  return clearExc(env, "get SDK_INT") ? 0 : static_cast<int>(sdk);
}

bool hasLocationPermission(JNIEnv* env, jobject activity, int sdk) {
  if (sdk < 23) return true;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "activity class") || !actCls) return false;
  jmethodID checkPerm = env->GetMethodID(actCls, "checkSelfPermission", "(Ljava/lang/String;)I");
  if (clearExc(env, "checkSelfPermission") || !checkPerm) return false;
  for (const char* perm : {PERM_FINE, PERM_COARSE}) {
    jstring js = env->NewStringUTF(perm);
    const jint res = env->CallIntMethod(activity, checkPerm, js);
    env->DeleteLocalRef(js);
    if (!clearExc(env, "call checkSelfPermission") && res == 0) return true;
  }
  return false;
}

bool requestLocationPermissions(JNIEnv* env, jobject activity, int sdk) {
  if (sdk < 23) return true;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "activity class") || !actCls) return false;
  jmethodID reqPerm = env->GetMethodID(actCls, "requestPermissions", "([Ljava/lang/String;I)V");
  if (clearExc(env, "requestPermissions") || !reqPerm) return false;
  jclass strCls = env->FindClass("java/lang/String");
  if (clearExc(env, "java/lang/String") || !strCls) return false;
  jobjectArray arr = env->NewObjectArray(2, strCls, nullptr);
  if (clearExc(env, "NewObjectArray") || !arr) return false;
  env->SetObjectArrayElement(arr, 0, env->NewStringUTF(PERM_FINE));
  env->SetObjectArrayElement(arr, 1, env->NewStringUTF(PERM_COARSE));
  env->CallVoidMethod(activity, reqPerm, arr, LOCATION_REQ_CODE);
  if (clearExc(env, "call requestPermissions")) return false;
  return true;
}

bool activityHasFocus(JNIEnv* env, jobject activity) {
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "activity class focus") || !actCls) return true;
  jmethodID m = env->GetMethodID(actCls, "hasWindowFocus", "()Z");
  if (clearExc(env, "hasWindowFocus") || !m) return true;
  const jboolean f = env->CallBooleanMethod(activity, m);
  return clearExc(env, "call hasWindowFocus") ? true : (f != JNI_FALSE);
}

struct Fix {
  double lat = 0;
  double lon = 0;
  double acc = 50;
  double alt = 0;
  bool hasAlt = false;
  double speed = 0;
  bool hasSpeed = false;
  double bearing = 0;
  bool hasBearing = false;
  int64_t timeMs = 0;
};

plat::GeoPosition toGeoPosition(const Fix& f) {
  plat::GeoPosition p;
  p.coords.latitude = f.lat;
  p.coords.longitude = f.lon;
  p.coords.accuracy = f.acc;
  p.coords.altitude = f.alt;
  p.coords.hasAltitude = f.hasAlt;
  p.coords.speed = f.speed;
  p.coords.hasSpeed = f.hasSpeed;
  p.coords.heading = f.bearing;
  p.coords.hasHeading = f.hasBearing;
  p.coords.timestampMs = static_cast<double>(f.timeMs);
  return p;
}

std::optional<Fix> queryLocationManager(JNIEnv* env, jobject activity, int sdk) {
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "actCls") || !actCls) return std::nullopt;
  jmethodID getSvc = env->GetMethodID(actCls, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
  if (clearExc(env, "getSystemService") || !getSvc) return std::nullopt;
  jobject lm = env->CallObjectMethod(activity, getSvc, env->NewStringUTF("location"));
  if (clearExc(env, "location service") || !lm) return std::nullopt;

  jclass lmCls = env->FindClass("android/location/LocationManager");
  if (clearExc(env, "LocationManager") || !lmCls) return std::nullopt;
  jmethodID getLast = env->GetMethodID(lmCls, "getLastKnownLocation", "(Ljava/lang/String;)Landroid/location/Location;");
  if (clearExc(env, "getLastKnownLocation") || !getLast) return std::nullopt;

  // Gather enabled providers from the OS first, then append well-known provider names as fallbacks.
  std::vector<std::string> providers;
  auto addUnique = [&providers](const std::string& p) {
    if (p.empty()) return;
    if (std::find(providers.begin(), providers.end(), p) == providers.end()) providers.push_back(p);
  };
  if (jmethodID getProvs = env->GetMethodID(lmCls, "getProviders", "(Z)Ljava/util/List;"); !clearExc(env, "getProviders") && getProvs) {
    jobject list = env->CallObjectMethod(lm, getProvs, JNI_TRUE);
    if (!clearExc(env, "call getProviders") && list) {
      jclass listCls = env->GetObjectClass(list);
      jmethodID szM = env->GetMethodID(listCls, "size", "()I");
      jmethodID getM = env->GetMethodID(listCls, "get", "(I)Ljava/lang/Object;");
      if (!clearExc(env, "List methods") && szM && getM) {
        const jint n = env->CallIntMethod(list, szM);
        if (!clearExc(env, "List.size")) {
          for (jint i = 0; i < n && i < 16; i++) {
            auto s = static_cast<jstring>(env->CallObjectMethod(list, getM, i));
            if (!clearExc(env, "List.get") && s) {
              const char* chars = env->GetStringUTFChars(s, nullptr);
              if (chars) {
                addUnique(chars);
                env->ReleaseStringUTFChars(s, chars);
              }
              env->DeleteLocalRef(s);
            }
          }
        }
      }
    }
  }
  if (sdk >= 31) addUnique("fused");
  addUnique("gps");
  addUnique("network");
  addUnique("passive");

  jclass locCls = env->FindClass("android/location/Location");
  if (clearExc(env, "Location") || !locCls) return std::nullopt;
  jmethodID getLat = env->GetMethodID(locCls, "getLatitude", "()D");
  jmethodID getLon = env->GetMethodID(locCls, "getLongitude", "()D");
  jmethodID hasAcc = env->GetMethodID(locCls, "hasAccuracy", "()Z");
  jmethodID getAcc = env->GetMethodID(locCls, "getAccuracy", "()F");
  jmethodID hasAlt = env->GetMethodID(locCls, "hasAltitude", "()Z");
  jmethodID getAlt = env->GetMethodID(locCls, "getAltitude", "()D");
  jmethodID hasSpd = env->GetMethodID(locCls, "hasSpeed", "()Z");
  jmethodID getSpd = env->GetMethodID(locCls, "getSpeed", "()F");
  jmethodID hasBrg = env->GetMethodID(locCls, "hasBearing", "()Z");
  jmethodID getBrg = env->GetMethodID(locCls, "getBearing", "()F");
  jmethodID getTime = env->GetMethodID(locCls, "getTime", "()J");
  if (clearExc(env, "Location methods") || !getLat || !getLon || !getTime) return std::nullopt;

  std::optional<Fix> best;
  for (const std::string& prov : providers) {
    jstring jp = env->NewStringUTF(prov.c_str());
    jobject loc = env->CallObjectMethod(lm, getLast, jp);
    env->DeleteLocalRef(jp);
    if (clearExc(env, prov.c_str()) || !loc) continue;
    const double lat = env->CallDoubleMethod(loc, getLat);
    const double lon = env->CallDoubleMethod(loc, getLon);
    double acc = 50.0;
    if (hasAcc && getAcc && env->CallBooleanMethod(loc, hasAcc) != JNI_FALSE) {
      acc = static_cast<double>(env->CallFloatMethod(loc, getAcc));
    }
    bool okAlt = false, okSpd = false, okBrg = false;
    double alt = 0.0, spd = 0.0, brg = 0.0;
    if (hasAlt && getAlt && env->CallBooleanMethod(loc, hasAlt) != JNI_FALSE) {
      alt = env->CallDoubleMethod(loc, getAlt);
      okAlt = std::isfinite(alt);
    }
    if (hasSpd && getSpd && env->CallBooleanMethod(loc, hasSpd) != JNI_FALSE) {
      spd = static_cast<double>(env->CallFloatMethod(loc, getSpd));
      okSpd = std::isfinite(spd) && spd >= 0.0;
    }
    if (hasBrg && getBrg && env->CallBooleanMethod(loc, hasBrg) != JNI_FALSE) {
      brg = static_cast<double>(env->CallFloatMethod(loc, getBrg));
      okBrg = std::isfinite(brg);
    }
    const int64_t t = static_cast<int64_t>(env->CallLongMethod(loc, getTime));
    env->DeleteLocalRef(loc);
    if (clearExc(env, "Location getters")) continue;
    if (!std::isfinite(lat) || !std::isfinite(lon) || (std::abs(lat) < 1e-7 && std::abs(lon) < 1e-7)) continue;
    if (!std::isfinite(acc) || acc <= 0) acc = 50.0;

    const Fix cand{lat, lon, acc, alt, okAlt, spd, okSpd, brg, okBrg, t};
    if (!best) {
      best = cand;
    } else {
      // 3.1.3: Prefer a fresher fix (> 3 s newer) whenever its accuracy is usable (<= 80 m or within 3x),
      // so a stale pre-lockscreen fix never overrides fresh live GPS updates.
      const int64_t dt = cand.timeMs - best->timeMs;
      if (dt > 3000) {
        if (cand.acc <= 80.0 || cand.acc <= best->acc * 3.0) best = cand;
      } else if (std::abs(dt) <= 3000 && cand.acc < best->acc) {
        best = cand;
      }
    }
  }
  return best;
}

jobject makeWakePendingIntent(JNIEnv* env, jobject activity, int sdk) {
  jclass intentCls = env->FindClass("android/content/Intent");
  jclass piCls = env->FindClass("android/app/PendingIntent");
  if (clearExc(env, "Intent/PendingIntent classes") || !intentCls || !piCls) return nullptr;
  jmethodID intentCtor = env->GetMethodID(intentCls, "<init>", "(Landroid/content/Context;Ljava/lang/Class;)V");
  jmethodID getBc = env->GetStaticMethodID(piCls, "getBroadcast",
                                           "(Landroid/content/Context;ILandroid/content/Intent;I)Landroid/app/PendingIntent;");
  if (clearExc(env, "Intent/PendingIntent methods") || !intentCtor || !getBc) return nullptr;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "activity class for PendingIntent") || !actCls) return nullptr;
  jobject intent = env->NewObject(intentCls, intentCtor, activity, actCls);
  if (clearExc(env, "new Intent") || !intent) return nullptr;
  // FLAG_UPDATE_CURRENT (0x08000000); Android 12+ requires FLAG_MUTABLE (0x02000000) for LocationManager PendingIntents.
  const jint flags = sdk >= 31 ? (0x08000000 | 0x02000000) : 0x08000000;
  jobject pi = env->CallStaticObjectMethod(piCls, getBc, activity, static_cast<jint>(4202), intent, flags);
  if (clearExc(env, "PendingIntent.getBroadcast")) return nullptr;
  return pi;
}

bool startLocationWake(JNIEnv* env, jobject activity, int sdk, jobject pi, int64_t minTimeMs = 1000, float minDistM = 0.0f) {
  if (!pi) return false;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "wake actCls") || !actCls) return false;
  jmethodID getSvc = env->GetMethodID(actCls, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
  if (clearExc(env, "wake getSystemService") || !getSvc) return false;
  jobject lm = env->CallObjectMethod(activity, getSvc, env->NewStringUTF("location"));
  if (clearExc(env, "wake location service") || !lm) return false;
  jclass lmCls = env->FindClass("android/location/LocationManager");
  if (clearExc(env, "wake LocationManager") || !lmCls) return false;
  jmethodID req = env->GetMethodID(lmCls, "requestLocationUpdates", "(Ljava/lang/String;JFLandroid/app/PendingIntent;)V");
  if (clearExc(env, "requestLocationUpdates") || !req) return false;
  bool any = false;
  const char* provs[3] = {sdk >= 31 ? "fused" : "network", "gps", "network"};
  for (const char* p : provs) {
    jstring jp = env->NewStringUTF(p);
    env->CallVoidMethod(lm, req, jp, static_cast<jlong>(std::max<int64_t>(0, minTimeMs)), static_cast<jfloat>(std::max(0.0f, minDistM)), pi);
    env->DeleteLocalRef(jp);
    if (!clearExc(env, p)) any = true;
  }
  return any;
}

void stopLocationWake(JNIEnv* env, jobject activity, jobject pi) {
  if (!pi) return;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "stop actCls") || !actCls) return;
  jmethodID getSvc = env->GetMethodID(actCls, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
  if (clearExc(env, "stop getSystemService") || !getSvc) return;
  jobject lm = env->CallObjectMethod(activity, getSvc, env->NewStringUTF("location"));
  if (clearExc(env, "stop location service") || !lm) return;
  jclass lmCls = env->FindClass("android/location/LocationManager");
  if (clearExc(env, "stop LocationManager") || !lmCls) return;
  jmethodID rem = env->GetMethodID(lmCls, "removeUpdates", "(Landroid/app/PendingIntent;)V");
  if (clearExc(env, "removeUpdates") || !rem) return;
  env->CallVoidMethod(lm, rem, pi);
  clearExc(env, "call removeUpdates");
}

int64_t nowEpochMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

void getAndroidPosition(std::function<void(const plat::GeoPosition&)> ok, std::function<void(const plat::GeoError&)> fail,
                        const plat::GeoOptions& options) {
  bool needPrompt = false;
  bool promptedHere = false;
  {
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      plat::soon([fail] { fail(plat::GeoError{2}); });
      return;
    }
    JniFrame frame(env);
    if (!frame.ok) {
      plat::soon([fail] { fail(plat::GeoError{2}); });
      return;
    }
    jobject activity = static_cast<jobject>(SDL_GetAndroidActivity());
    if (!activity) {
      plat::soon([fail] { fail(plat::GeoError{2}); });
      return;
    }
    const int sdk = androidSdkInt(env);
    if (!hasLocationPermission(env, activity, sdk)) {
      needPrompt = true;
      if (!gPromptActive.exchange(true)) {
        promptedHere = true;
        if (!requestLocationPermissions(env, activity, sdk)) {
          gPromptActive.store(false);
          plat::soon([fail] { fail(plat::GeoError{1}); });
          return;
        }
      }
    }
  }

  const double timeoutMs = std::max(options.timeout > 0 ? options.timeout : 15000.0, needPrompt ? 30000.0 : 5000.0);
  std::thread([ok = std::move(ok), fail = std::move(fail), needPrompt, promptedHere, timeoutMs]() {
    struct PromptReset {
      bool own;
      ~PromptReset() {
        if (own) gPromptActive.store(false);
      }
    } reset{promptedHere};

    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      plat::native::post([fail] { fail(plat::GeoError{2}); });
      return;
    }

    auto started = std::chrono::steady_clock::now();
    bool granted = !needPrompt;
    bool sawLostFocus = false;
    int regainedTicks = 0;

    // Wait for runtime permission dialog result without blocking the SDL render thread.
    while (!granted) {
      {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            const int sdk = androidSdkInt(env);
            if (hasLocationPermission(env, activity, sdk)) {
              granted = true;
              break;
            }
            const bool focused = activityHasFocus(env, activity);
            if (!focused) {
              sawLostFocus = true;
              regainedTicks = 0;
            } else if (sawLostFocus) {
              regainedTicks++;
              if (regainedTicks >= 5) break;  // ~1 s after user dismissed dialog without granting
            }
          }
        }
      }
      const double elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      if (elapsed >= timeoutMs) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (!granted) {
      plat::native::post([fail] { fail(plat::GeoError{1}); });
      return;
    }

    // Query Android LocationManager; if missing or stale (> 15 s), briefly wake GPS/fused/network via PendingIntent.
    std::optional<Fix> fix;
    int sdk = 0;
    {
      JniFrame frame(env);
      if (frame.ok) {
        if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
          sdk = androidSdkInt(env);
          fix = queryLocationManager(env, activity, sdk);
        }
      }
    }

    const bool stale = !fix || (nowEpochMs() - fix->timeMs > 15000);
    if (stale) {
      jobject wakePi = nullptr;
      bool woke = false;
      {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            if (jobject localPi = makeWakePendingIntent(env, activity, sdk)) {
              wakePi = env->NewGlobalRef(localPi);
              woke = wakePi && startLocationWake(env, activity, sdk, wakePi);
            }
          }
        }
      }

      const int64_t initialTime = fix ? fix->timeMs : 0;
      const int maxTries = needPrompt ? 10 : (woke ? 8 : 3);
      for (int attempt = 0; attempt < maxTries; attempt++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            if (auto cand = queryLocationManager(env, activity, sdk)) {
              if (!fix || cand->timeMs > fix->timeMs || (cand->timeMs == fix->timeMs && cand->acc < fix->acc)) {
                fix = cand;
              }
            }
          }
        }
        if (fix && (fix->timeMs > initialTime || (nowEpochMs() - fix->timeMs <= 15000))) break;
      }

      if (wakePi) {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            stopLocationWake(env, activity, wakePi);
          }
        }
        env->DeleteGlobalRef(wakePi);
      }
    }

    if (fix) {
      const plat::GeoPosition pos = toGeoPosition(*fix);
      plat::native::post([ok, pos] { ok(pos); });
    } else {
      plat::native::post([fail] { fail(plat::GeoError{2}); });
    }
  }).detach();
}

std::mutex gWatchMu;
int gNextWatchId = 1;
std::map<int, std::shared_ptr<std::atomic<bool>>> gWatches;

int watchAndroidPosition(std::function<void(const plat::GeoPosition&)> ok, std::function<void(const plat::GeoError&)> fail,
                         const plat::GeoOptions& options) {
  bool needPrompt = false;
  bool promptedHere = false;
  {
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      plat::soon([fail] { if (fail) fail(plat::GeoError{2}); });
      return 0;
    }
    JniFrame frame(env);
    jobject activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
    if (!activity) {
      plat::soon([fail] { if (fail) fail(plat::GeoError{2}); });
      return 0;
    }
    const int sdk = androidSdkInt(env);
    if (!hasLocationPermission(env, activity, sdk)) {
      needPrompt = true;
      if (!gPromptActive.exchange(true)) {
        promptedHere = true;
        if (!requestLocationPermissions(env, activity, sdk)) {
          gPromptActive.store(false);
          plat::soon([fail] { if (fail) fail(plat::GeoError{1}); });
          return 0;
        }
      }
    }
  }

  auto stopFlag = std::make_shared<std::atomic<bool>>(false);
  int id = 0;
  {
    std::lock_guard<std::mutex> lk(gWatchMu);
    id = gNextWatchId++;
    gWatches[id] = stopFlag;
  }

  const int64_t reqIntervalMs = options.minTimeMs <= 0 ? 50 : static_cast<int64_t>(std::clamp(options.minTimeMs, 50.0, 30000.0));
  const float reqDistM = static_cast<float>(std::max(0.0, options.minDistanceM));

  std::thread([ok = std::move(ok), fail = std::move(fail), stopFlag, needPrompt, promptedHere, reqIntervalMs, reqDistM]() {
    struct PromptReset {
      bool own;
      ~PromptReset() { if (own) gPromptActive.store(false); }
    } reset{promptedHere};

    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      if (fail) plat::native::post([fail] { fail(plat::GeoError{2}); });
      return;
    }

    auto started = std::chrono::steady_clock::now();
    bool granted = !needPrompt;
    bool sawLostFocus = false;
    int regainedTicks = 0;
    while (!granted && !stopFlag->load()) {
      {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            const int sdk = androidSdkInt(env);
            if (hasLocationPermission(env, activity, sdk)) {
              granted = true;
              break;
            }
            const bool focused = activityHasFocus(env, activity);
            if (!focused) { sawLostFocus = true; regainedTicks = 0; }
            else if (sawLostFocus && ++regainedTicks >= 5) break;
          }
        }
      }
      if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count() >= 30000.0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (stopFlag->load()) return;
    if (!granted) {
      if (fail) plat::native::post([fail] { fail(plat::GeoError{1}); });
      return;
    }

    int sdk = 0;
    jobject wakePi = nullptr;
    const int64_t wakeIntervalMs = reqIntervalMs <= 500 ? 0 : reqIntervalMs;
    const float wakeDistM = reqIntervalMs <= 500 ? 0.0f : reqDistM;
    {
      JniFrame frame(env);
      if (frame.ok) {
        if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
          sdk = androidSdkInt(env);
          if (jobject localPi = makeWakePendingIntent(env, activity, sdk)) {
            wakePi = env->NewGlobalRef(localPi);
            if (wakePi) startLocationWake(env, activity, sdk, wakePi, wakeIntervalMs, wakeDistM);
          }
        }
      }
    }

    int64_t lastSentTime = -1;
    double lastLat = 0, lastLon = 0;
    bool wasFocused = true;
    auto lastLoopWall = std::chrono::system_clock::now();
    const int64_t sleepMs = reqIntervalMs <= 500
                                ? std::clamp<int64_t>(reqIntervalMs, 50, 500)
                                : std::clamp<int64_t>(reqIntervalMs, 100, 1000);
    while (!stopFlag->load()) {
      const auto nowWall = std::chrono::system_clock::now();
      const double wallGapMs = std::chrono::duration<double, std::milli>(nowWall - lastLoopWall).count();
      lastLoopWall = nowWall;
      std::optional<Fix> fix;
      {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            const bool focused = activityHasFocus(env, activity);
            const bool resumed = (!wasFocused && focused) || (wallGapMs > 4000.0);
            wasFocused = focused;
            if (resumed && wakePi) {
              // 3.1.3: Re-kick active GPS/Fused updates immediately after screen unlock or Doze resume.
              startLocationWake(env, activity, sdk, wakePi, wakeIntervalMs, wakeDistM);
            }
            fix = queryLocationManager(env, activity, sdk);
          }
        }
      }
      if (fix && !stopFlag->load()) {
        // 3.1.3: Never re-emit an unchanged stale cached fix; emit strictly when timestamp or position advances.
        const bool isNew = (fix->timeMs != lastSentTime) || (std::abs(fix->lat - lastLat) > 1e-7) || (std::abs(fix->lon - lastLon) > 1e-7);
        if (isNew) {
          lastSentTime = fix->timeMs;
          lastLat = fix->lat;
          lastLon = fix->lon;
          const plat::GeoPosition pos = toGeoPosition(*fix);
          if (ok) plat::native::post([ok, stopFlag, pos] { if (!stopFlag->load()) ok(pos); });
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
    }

    if (wakePi) {
      JniFrame frame(env);
      if (frame.ok) {
        if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
          stopLocationWake(env, activity, wakePi);
        }
      }
      env->DeleteGlobalRef(wakePi);
    }
  }).detach();

  return id;
}

void clearAndroidWatch(int id) {
  std::lock_guard<std::mutex> lk(gWatchMu);
  auto it = gWatches.find(id);
  if (it != gWatches.end()) {
    it->second->store(true);
    gWatches.erase(it);
  }
}

void queryAndroidPermission(std::function<void(const std::string&)> done) {
  if (!done) return;
  std::string state = "unsupported";
  if (auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv())) {
    JniFrame frame(env);
    if (frame.ok) {
      if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
        const int sdk = androidSdkInt(env);
        if (hasLocationPermission(env, activity, sdk)) {
          gPermDenied.store(false);
          state = "granted";
        } else {
          state = gPermDenied.load() ? "denied" : "prompt";
        }
      }
    }
  }
  plat::soon([done = std::move(done), state = std::move(state)] { done(state); });
}

void requestAndroidPermission(std::function<void(const std::string&)> done) {
  bool needPrompt = false;
  bool promptedHere = false;
  {
    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      if (done) plat::soon([done = std::move(done)] { done("unsupported"); });
      return;
    }
    JniFrame frame(env);
    jobject activity = frame.ok ? static_cast<jobject>(SDL_GetAndroidActivity()) : nullptr;
    if (!activity) {
      if (done) plat::soon([done = std::move(done)] { done("unsupported"); });
      return;
    }
    const int sdk = androidSdkInt(env);
    if (hasLocationPermission(env, activity, sdk)) {
      gPermDenied.store(false);
      if (done) plat::soon([done = std::move(done)] { done("granted"); });
      return;
    }
    needPrompt = true;
    if (!gPromptActive.exchange(true)) {
      promptedHere = true;
      if (!requestLocationPermissions(env, activity, sdk)) {
        gPromptActive.store(false);
        gPermDenied.store(true);
        if (done) plat::soon([done = std::move(done)] { done("denied"); });
        return;
      }
    }
  }

  std::thread([done = std::move(done), needPrompt, promptedHere]() {
    struct PromptReset {
      bool own;
      ~PromptReset() { if (own) gPromptActive.store(false); }
    } reset{promptedHere};

    auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
    if (!env) {
      if (done) plat::native::post([done] { done("unsupported"); });
      return;
    }
    auto started = std::chrono::steady_clock::now();
    bool granted = !needPrompt;
    bool sawLostFocus = false;
    int regainedTicks = 0;
    int noFocusLossTicks = 0;
    while (!granted) {
      {
        JniFrame frame(env);
        if (frame.ok) {
          if (jobject activity = static_cast<jobject>(SDL_GetAndroidActivity())) {
            const int sdk = androidSdkInt(env);
            if (hasLocationPermission(env, activity, sdk)) {
              granted = true;
              break;
            }
            const bool focused = activityHasFocus(env, activity);
            if (!focused) {
              sawLostFocus = true;
              regainedTicks = 0;
            } else if (sawLostFocus) {
              if (++regainedTicks >= 5) break;
            } else {
              // If Android suppressed the dialog ("Don't ask again"), focus never drops.
              if (++noFocusLossTicks >= 8) break;
            }
          }
        }
      }
      if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count() >= 30000.0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    gPermDenied.store(!granted);
    const std::string res = granted ? "granted" : "denied";
    if (done) plat::native::post([done, res] { done(res); });
  }).detach();
}

bool openAndroidAppSettings() {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  if (!env) return false;
  JniFrame frame(env);
  if (!frame.ok) return false;
  jobject activity = static_cast<jobject>(SDL_GetAndroidActivity());
  if (!activity) return false;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "settings actCls") || !actCls) return false;
  jmethodID getPkg = env->GetMethodID(actCls, "getPackageName", "()Ljava/lang/String;");
  jmethodID startAct = env->GetMethodID(actCls, "startActivity", "(Landroid/content/Intent;)V");
  if (clearExc(env, "settings act methods") || !getPkg || !startAct) return false;
  auto pkg = static_cast<jstring>(env->CallObjectMethod(activity, getPkg));
  if (clearExc(env, "getPackageName") || !pkg) return false;

  jclass uriCls = env->FindClass("android/net/Uri");
  jclass intentCls = env->FindClass("android/content/Intent");
  if (clearExc(env, "Uri/Intent classes") || !uriCls || !intentCls) return false;
  jmethodID fromParts = env->GetStaticMethodID(uriCls, "fromParts", "(Ljava/lang/String;Ljava/lang/String;Ljava/lang/String;)Landroid/net/Uri;");
  jmethodID intentCtor = env->GetMethodID(intentCls, "<init>", "(Ljava/lang/String;Landroid/net/Uri;)V");
  jmethodID addFlags = env->GetMethodID(intentCls, "addFlags", "(I)Landroid/content/Intent;");
  if (clearExc(env, "Uri/Intent methods") || !fromParts || !intentCtor || !addFlags) return false;

  jobject uri = env->CallStaticObjectMethod(uriCls, fromParts, env->NewStringUTF("package"), pkg, nullptr);
  if (clearExc(env, "Uri.fromParts") || !uri) return false;
  jobject intent = env->NewObject(intentCls, intentCtor, env->NewStringUTF("android.settings.APPLICATION_DETAILS_SETTINGS"), uri);
  if (clearExc(env, "new Intent settings") || !intent) return false;
  env->CallObjectMethod(intent, addFlags, static_cast<jint>(0x10000000));  // FLAG_ACTIVITY_NEW_TASK
  if (clearExc(env, "addFlags")) return false;
  env->CallVoidMethod(activity, startAct, intent);
  return !clearExc(env, "startActivity settings");
}

bool setAndroidScreenOrientation(const std::string& mode) {
  auto* env = static_cast<JNIEnv*>(SDL_GetAndroidJNIEnv());
  if (!env) return false;
  JniFrame frame(env);
  if (!frame.ok) return false;
  jobject activity = static_cast<jobject>(SDL_GetAndroidActivity());
  if (!activity) return false;
  jclass actCls = env->GetObjectClass(activity);
  if (clearExc(env, "ori actCls") || !actCls) return false;
  jmethodID setOri = env->GetMethodID(actCls, "setRequestedOrientation", "(I)V");
  if (clearExc(env, "setRequestedOrientation") || !setOri) return false;
  // ActivityInfo constants: PORTRAIT = 1, SENSOR_LANDSCAPE = 6, FULL_USER = 13
  jint orientation = 13;
  if (mode == "portrait") orientation = 1;
  else if (mode == "landscape") orientation = 6;
  else orientation = 13;
  env->CallVoidMethod(activity, setOri, orientation);
  return !clearExc(env, "call setRequestedOrientation");
}

bool setAndroidKeepScreenOn(bool on) {
  return on ? SDL_DisableScreenSaver() : SDL_EnableScreenSaver();
}

}  // namespace

void installGeolocation() {
  plat::Geolocation api;
  api.getCurrentPosition = getAndroidPosition;
  api.watchPosition = watchAndroidPosition;
  api.clearWatch = clearAndroidWatch;
  api.queryPermission = queryAndroidPermission;
  api.requestPermission = requestAndroidPermission;
  api.openAppSettings = openAndroidAppSettings;
  plat::native::setGeolocationProvider(std::move(api));
  plat::native::setOrientationProvider(setAndroidScreenOrientation);
  plat::native::setKeepScreenOnProvider(setAndroidKeepScreenOn);
}

}  // namespace fs::sdl

#else

#include <SDL3/SDL.h>

#include "platform/native/sensors_native.h"

namespace fs::sdl {

void installGeolocation() {
  plat::native::setKeepScreenOnProvider([](bool on) {
    return on ? SDL_DisableScreenSaver() : SDL_EnableScreenSaver();
  });
}

}  // namespace fs::sdl

#endif  // __ANDROID__
