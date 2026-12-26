// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3D attitude, accelerometer, linear acceleration, and gyroscope telemetry on Android
 * via the NDK ASensorManager (<android/sensor.h>, libandroid.so — zero Java required).
 *
 * Samples ASENSOR_TYPE_ACCELEROMETER, ASENSOR_TYPE_LINEAR_ACCELERATION,
 * ASENSOR_TYPE_GYROSCOPE, and ASENSOR_TYPE_ROTATION_VECTOR / GAME_ROTATION_VECTOR
 * on a background ALooper thread at the requested rate (1..100 Hz) and posts fused
 * ImuSample snapshots back to the main thread via plat::native::post().
 */
#include "core/config.h"
#include "platform/sdl/sdl_host.h"

#if defined(__ANDROID__)

#include <android/looper.h>
#include <android/sensor.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

#include "platform/native/native.h"
#include "platform/native/sensors_native.h"

namespace fs::sdl {

namespace {

constexpr double RAD_TO_DEG = 57.2957795130823208768;
// Android Hardware Sensor HAL constant TYPE_ACCELEROMETER_UNCALIBRATED (API 26+; not exposed as NDK enum before API 30).
constexpr int kSensorTypeAccelUncalibrated = 35;

int64_t nowEpochMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

/** Convert unit quaternion (qx, qy, qz, qw) from Android rotation vector to pitch/roll/yaw in degrees. */
void quatToEulerDeg(double qx, double qy, double qz, double qw, double& pitchDeg, double& rollDeg, double& yawDeg) {
  // Standard aerospace / Android ENU rotation-matrix extraction:
  const double sinp = std::clamp(2.0 * (qw * qx + qy * qz), -1.0, 1.0);
  pitchDeg = std::asin(sinp) * RAD_TO_DEG;
  const double sinr = 2.0 * (qw * qy - qz * qx);
  const double cosr = 1.0 - 2.0 * (qx * qx + qy * qy);
  rollDeg = std::atan2(sinr, cosr) * RAD_TO_DEG;
  const double siny = 2.0 * (qw * qz + qx * qy);
  const double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
  double az = -std::atan2(siny, cosy) * RAD_TO_DEG;
  while (az < 0.0) az += 360.0;
  while (az >= 360.0) az -= 360.0;
  yawDeg = az;
}

ASensorManager* acquireSensorManager() {
#if __ANDROID_API__ >= 26
  if (ASensorManager* mgr = ASensorManager_getInstanceForPackage(PE_ANDROID_PACKAGE)) return mgr;
#endif
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#endif
  ASensorManager* fallback = ASensorManager_getInstance();
#if defined(__clang__)
#pragma clang diagnostic pop
#endif
  return fallback;
}

std::mutex gImuMu;
int gNextImuHandle = 1;
std::map<int, std::shared_ptr<std::atomic<bool>>> gImuRuns;

bool androidHasImu() {
  ASensorManager* mgr = acquireSensorManager();
  if (!mgr) return false;
  return ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER) != nullptr ||
         ASensorManager_getDefaultSensor(mgr, kSensorTypeAccelUncalibrated) != nullptr ||
         ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_LINEAR_ACCELERATION) != nullptr ||
         ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ROTATION_VECTOR) != nullptr ||
         ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GAME_ROTATION_VECTOR) != nullptr;
}

int androidStartImu(int rateHz, std::function<void(const plat::ImuSample&)> cb) {
  if (!cb || !androidHasImu()) return 0;
  auto stopFlag = std::make_shared<std::atomic<bool>>(false);
  int handle = 0;
  {
    std::lock_guard<std::mutex> lk(gImuMu);
    handle = gNextImuHandle++;
    gImuRuns[handle] = stopFlag;
  }

  const int clampedHz = std::clamp(rateHz, 1, 100);
  const int32_t periodUs = 1000000 / clampedHz;
  const int64_t emitGapMs = std::max<int64_t>(16, 1000 / clampedHz);

  struct CoalescedDelivery {
    std::mutex mu;
    plat::ImuSample latest;
    std::atomic<bool> pending{false};
  };
  auto delivery = std::make_shared<CoalescedDelivery>();

  std::thread([cb = std::move(cb), stopFlag, delivery, periodUs, emitGapMs]() {
    ASensorManager* mgr = acquireSensorManager();
    if (!mgr) return;
    ALooper* looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
    if (!looper) return;
    ASensorEventQueue* queue = ASensorManager_createEventQueue(mgr, looper, 1, nullptr, nullptr);
    if (!queue) return;

    const ASensor* accel = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER);
    if (!accel) accel = ASensorManager_getDefaultSensor(mgr, kSensorTypeAccelUncalibrated);
    const ASensor* linAccel = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_LINEAR_ACCELERATION);
    const ASensor* gyro = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GYROSCOPE);
    const ASensor* rot = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ROTATION_VECTOR);
    if (!rot) rot = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GAME_ROTATION_VECTOR);

    auto enable = [&](const ASensor* s) {
      if (!s) return;
      if (ASensorEventQueue_enableSensor(queue, s) == 0) {
        const int32_t minDelay = ASensor_getMinDelay(s);
        const int32_t useUs = minDelay > 0 ? std::max(periodUs, minDelay) : periodUs;
        if (ASensorEventQueue_setEventRate(queue, s, useUs) < 0) {
          const int32_t safeUs = minDelay > 0 ? std::max<int32_t>(20000, minDelay) : 20000;
          ASensorEventQueue_setEventRate(queue, s, safeUs);
        }
      }
    };
    enable(accel);
    enable(linAccel);
    enable(gyro);
    enable(rot);

    plat::ImuSample cur;
    // Track hardware rotation-vector presence separately so gravity-based pitch/roll
    // continues updating on every accelerometer sample instead of freezing after sample #1.
    bool hasRotSensor = false;
    int64_t lastEmit = 0;
    ASensorEvent events[32];

    while (!stopFlag->load()) {
      const int poll = ALooper_pollOnce(40, nullptr, nullptr, nullptr);
      if (poll == ALOOPER_POLL_ERROR) break;
      ssize_t n = 0;
      while ((n = ASensorEventQueue_getEvents(queue, events, 32)) > 0) {
        for (ssize_t i = 0; i < n; i++) {
          const ASensorEvent& ev = events[i];
          if (ev.type == ASENSOR_TYPE_ACCELEROMETER || ev.type == kSensorTypeAccelUncalibrated) {
            cur.ax = ev.type == ASENSOR_TYPE_ACCELEROMETER ? ev.acceleration.x : ev.data[0];
            cur.ay = ev.type == ASENSOR_TYPE_ACCELEROMETER ? ev.acceleration.y : ev.data[1];
            cur.az = ev.type == ASENSOR_TYPE_ACCELEROMETER ? ev.acceleration.z : ev.data[2];
            cur.hasAccel = true;
            if (!hasRotSensor) {
              // Continuous fallback pitch/roll estimate from gravity vector when no rotation sensor fires.
              cur.pitchDeg = std::atan2(cur.ay, cur.az) * RAD_TO_DEG;
              cur.rollDeg = std::atan2(-cur.ax, std::hypot(cur.ay, cur.az)) * RAD_TO_DEG;
              cur.hasOrientation = true;
            }
          } else if (ev.type == ASENSOR_TYPE_LINEAR_ACCELERATION) {
            cur.lax = ev.acceleration.x;
            cur.lay = ev.acceleration.y;
            cur.laz = ev.acceleration.z;
            cur.hasLinearAccel = true;
            if (!cur.hasAccel) {
              cur.ax = cur.lax;
              cur.ay = cur.lay;
              cur.az = cur.laz;
              cur.hasAccel = true;
            }
          } else if (ev.type == ASENSOR_TYPE_GYROSCOPE) {
            cur.gx = ev.vector.x;
            cur.gy = ev.vector.y;
            cur.gz = ev.vector.z;
            cur.hasGyro = true;
          } else if (ev.type == ASENSOR_TYPE_ROTATION_VECTOR || ev.type == ASENSOR_TYPE_GAME_ROTATION_VECTOR) {
            const double qx = ev.data[0];
            const double qy = ev.data[1];
            const double qz = ev.data[2];
            double qw = ev.data[3];
            if (!std::isfinite(qw) || (qw == 0.0 && (qx != 0.0 || qy != 0.0 || qz != 0.0))) {
              const double sq = 1.0 - (qx * qx + qy * qy + qz * qz);
              qw = sq > 0.0 ? std::sqrt(sq) : 0.0;
            }
            cur.qx = qx;
            cur.qy = qy;
            cur.qz = qz;
            cur.qw = qw;
            quatToEulerDeg(qx, qy, qz, qw, cur.pitchDeg, cur.rollDeg, cur.yawDeg);
            hasRotSensor = true;
            cur.hasOrientation = true;
          }
        }
      }

      const int64_t now = nowEpochMs();
      if ((cur.hasAccel || cur.hasGyro || cur.hasOrientation) && (now - lastEmit >= emitGapMs) && !stopFlag->load()) {
        lastEmit = now;
        cur.tMs = static_cast<double>(now);
        {
          std::lock_guard<std::mutex> lk(delivery->mu);
          delivery->latest = cur;
        }
        // Coalesce pending main-thread deliveries to at most 1 queued task (prevents main-loop backlog).
        if (!delivery->pending.exchange(true)) {
          plat::native::post([cb, stopFlag, delivery] {
            delivery->pending.store(false);
            if (stopFlag->load()) return;
            plat::ImuSample snap;
            {
              std::lock_guard<std::mutex> lk(delivery->mu);
              snap = delivery->latest;
            }
            cb(snap);
          });
        }
      }
    }

    if (accel) ASensorEventQueue_disableSensor(queue, accel);
    if (linAccel) ASensorEventQueue_disableSensor(queue, linAccel);
    if (gyro) ASensorEventQueue_disableSensor(queue, gyro);
    if (rot) ASensorEventQueue_disableSensor(queue, rot);
    ASensorManager_destroyEventQueue(mgr, queue);
  }).detach();

  return handle;
}

void androidStopImu(int handle) {
  std::lock_guard<std::mutex> lk(gImuMu);
  auto it = gImuRuns.find(handle);
  if (it != gImuRuns.end()) {
    it->second->store(true);
    gImuRuns.erase(it);
  }
}

}  // namespace

void installImu() {
  plat::native::ImuProvider p;
  p.has = androidHasImu;
  p.start = androidStartImu;
  p.stop = androidStopImu;
  plat::native::setImuProvider(std::move(p));
}

}  // namespace fs::sdl

#else

namespace fs::sdl {

void installImu() {}

}  // namespace fs::sdl

#endif  // __ANDROID__
