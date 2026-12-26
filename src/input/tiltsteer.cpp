// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/ui/tiltsteer.ts @ v1.7.7
#include "input/tiltsteer.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include "core/js.h"
#include "platform/plat.h"
#include "platform/sensors.h"

namespace fs {

namespace {

constexpr double kMinMaxDeg = 20.0;
constexpr double kMaxMaxDeg = 55.0;
constexpr double kMinDeadzoneDeg = 0.0;
constexpr double kMaxDeadzoneDeg = 8.0;
constexpr double kMinExpo = 1.0;
constexpr double kMaxExpo = 2.2;
constexpr double kMinCutoffHz = 0.1;
constexpr double kMaxCutoffHz = 30.0;
constexpr double kMinBetaSpeed = 0.0;
constexpr double kMaxBetaSpeed = 2.0;

constexpr size_t kCalMaxSamples = 5;
constexpr double kCalWindowMs = 120.0;
constexpr double kCalSteadyJumpDeg = 5.0;
constexpr double kAutoNeutralClampDeg = 25.0;
constexpr double kExplicitNeutralClampDeg = 35.0;

double clamp01(double v) { return v < -1.0 ? -1.0 : v > 1.0 ? 1.0 : v; }

int normalizeScreenAngle(int deg) {
  const int r = ((deg % 360) + 360) % 360;
  return ((r + 45) / 90 * 90) % 360;
}

double medianOf(std::vector<double> samples) {
  if (samples.empty()) return 0.0;
  std::sort(samples.begin(), samples.end());
  const size_t n = samples.size();
  if (n % 2 == 1) return samples[n / 2];
  return 0.5 * (samples[n / 2 - 1] + samples[n / 2]);
}

TiltConfig sanitizeConfig(const TiltConfig& raw) {
  TiltConfig c = raw;
  c.maxDeg = std::clamp(std::isfinite(c.maxDeg) ? c.maxDeg : 35.0, kMinMaxDeg, kMaxMaxDeg);
  c.deadzoneDeg = std::clamp(std::isfinite(c.deadzoneDeg) ? c.deadzoneDeg : 2.2, kMinDeadzoneDeg, kMaxDeadzoneDeg);
  c.expo = std::clamp(std::isfinite(c.expo) ? c.expo : 1.45, kMinExpo, kMaxExpo);
  c.minCutoffHz = std::clamp(std::isfinite(c.minCutoffHz) ? c.minCutoffHz : 2.4, kMinCutoffHz, kMaxCutoffHz);
  c.betaSpeed = std::clamp(std::isfinite(c.betaSpeed) ? c.betaSpeed : 0.06, kMinBetaSpeed, kMaxBetaSpeed);
  return c;
}

}  // namespace

/**
 * Deterministic 1-Euro adaptive low-pass filter (Casiez et al., CHI 2012).
 * Uses low cutoff frequency when stationary to suppress MEMS jitter, and raises
 * cutoff proportionally to angular velocity for low-lag rapid steering swerves.
 */
class TiltSteer::OneEuroFilter {
 public:
  void reset() { initialized = false; }

  void seed(double x, double tMs) {
    xPrev = x;
    dxPrev = 0.0;
    tPrevMs = tMs;
    initialized = true;
  }

  double filter(double x, double tMs, double minCutoffHz, double betaSpeed) {
    if (!initialized) {
      seed(x, tMs);
      return x;
    }
    const double dt = std::clamp((tMs - tPrevMs) / 1000.0, 0.004, 0.1);
    tPrevMs = tMs;

    constexpr double kDCutoffHz = 1.0;
    const double dx = (x - xPrev) / dt;
    const double ad = alpha(kDCutoffHz, dt);
    const double edx = ad * dx + (1.0 - ad) * dxPrev;
    dxPrev = edx;

    const double cutoff = minCutoffHz + betaSpeed * std::abs(edx);
    const double ax = alpha(cutoff, dt);
    const double xHat = ax * x + (1.0 - ax) * xPrev;
    xPrev = xHat;
    return xHat;
  }

 private:
  static double alpha(double cutoffHz, double dt) {
    const double tau = 1.0 / (2.0 * std::numbers::pi * cutoffHz);
    return 1.0 / (1.0 + tau / dt);
  }

  bool initialized = false;
  double xPrev = 0.0;
  double dxPrev = 0.0;
  double tPrevMs = 0.0;
};

double tiltAngleDeg(double betaDeg, double gammaDeg, int screenAngleDeg) {
  if (!std::isfinite(betaDeg) || !std::isfinite(gammaDeg)) return 0.0;
  constexpr double kDegToRad = std::numbers::pi / 180.0;
  constexpr double kRadToDeg = 180.0 / std::numbers::pi;
  const double b = betaDeg * kDegToRad;
  const double g = gammaDeg * kDegToRad;
  const double cb = std::cos(b);
  const double sb = std::sin(b);
  const double cg = std::cos(g);
  const double sg = std::sin(g);

  // World-UP unit vector in W3C device coordinates (independent of compass alpha).
  const double ux = -cb * sg;
  const double uy = sb;
  const double uz = cb * cg;

  const int angle = normalizeScreenAngle(screenAngleDeg);
  double lat = 0.0;
  double vert = 0.0;
  switch (angle) {
    case 90:   // landscape-primary (device +y is screen left)
      lat = uy;
      vert = -ux;
      break;
    case 180:  // portrait-inverted
      lat = ux;
      vert = -uy;
      break;
    case 270:  // landscape-secondary (device +y is screen right)
      lat = -uy;
      vert = ux;
      break;
    default:   // 0: portrait-primary
      lat = -ux;
      vert = uy;
      break;
  }
  return std::atan2(lat, std::hypot(vert, uz)) * kRadToDeg;
}

double shapeTiltSteer(double deltaDeg, const TiltConfig& rawCfg) {
  if (!std::isfinite(deltaDeg)) return 0.0;
  const TiltConfig c = sanitizeConfig(rawCfg);
  const double mag = std::abs(deltaDeg);
  if (mag <= c.deadzoneDeg) return 0.0;
  const double span = c.maxDeg - c.deadzoneDeg;
  const double norm = std::min(1.0, (mag - c.deadzoneDeg) / span);
  double shaped = std::pow(norm, c.expo);
  if (deltaDeg < 0.0) shaped = -shaped;
  if (c.invert) shaped = -shaped;
  return clamp01(shaped);
}

double steerFromTilt(double gammaDeg, double neutralDeg) {
  if (!std::isfinite(gammaDeg) || !std::isfinite(neutralDeg)) return 0.0;
  return clamp01((gammaDeg - neutralDeg) / TILT_DEG);
}

TiltSteer::TiltSteer(std::function<void(double steer)> out_, TiltConfig cfg_)
    : out(std::move(out_)), cfg(sanitizeConfig(cfg_)), filter(std::make_unique<OneEuroFilter>()) {
  calSamples.reserve(kCalMaxSamples);
}

TiltSteer::~TiltSteer() {
  *alive = false;
  if (orientListener) dom::window().off("deviceorientation", orientListener);
  if (rotListener) dom::window().off("orientationchange", rotListener);
  clearAskListeners();
}

void TiltSteer::setConfig(const TiltConfig& next) { cfg = sanitizeConfig(next); }

void TiltSteer::recenter() { resetCalibration(kExplicitNeutralClampDeg, orientListener != 0 && value.has_value()); }

void TiltSteer::resetCalibration(double clampDeg, bool emitZero) {
  calSamples.clear();
  calStartMs = 0.0;
  calRawBaseline = 0.0;
  calClampDeg = clampDeg;
  calLocked = false;
  relAngleDeg = 0.0;
  filter->reset();
  if (emitZero) {
    value = 0.0;
    if (out) out(0.0);
  }
}

void TiltSteer::attachListeners() {
  value = std::nullopt;
  relAngleDeg = 0.0;
  hasScreenDeg = true;
  lastScreenDeg = plat::screenOrientationDeg();
  resetCalibration(kAutoNeutralClampDeg, false);
  orientListener = dom::window().on("deviceorientation", [this](dom::Event& e) { onOrient(e); });
  rotListener = dom::window().on("orientationchange", [this](dom::Event&) { onOrientationChange(); });
  plat::debug("[tilt] listening for deviceorientation");
}

void TiltSteer::clearAskListeners() {
  if (askPointerListener) {
    dom::window().off("pointerdown", askPointerListener, true);
    askPointerListener = 0;
  }
  if (askKeyListener) {
    dom::window().off("keydown", askKeyListener, true);
    askKeyListener = 0;
  }
}

void TiltSteer::onOrientationChange() {
  lastScreenDeg = plat::screenOrientationDeg();
  hasScreenDeg = true;
  resetCalibration(kAutoNeutralClampDeg, value.has_value());
  plat::debug("[tilt] orientation changed -> " + std::to_string(lastScreenDeg) + " deg, recalibrating");
}

void TiltSteer::logState(double nowMs, int screenDeg, double rawDeg, double betaDeg, double gammaDeg) {
  if (nowMs - lastLog > 1000.0) {
    lastLog = nowMs;
    plat::debug("[tilt] scr " + std::to_string(screenDeg) + "° raw " + toFixed(rawDeg, 1) + "° rel " +
                toFixed(relAngleDeg, 1) + "° (b=" + toFixed(betaDeg, 1) + " g=" + toFixed(gammaDeg, 1) +
                ") -> steer " + toFixed(value.value_or(0.0), 2));
  }
}

void TiltSteer::onOrient(dom::Event& e) {
  // Ignore events without valid numeric readings.
  if (!e.hasOrientation || !std::isfinite(e.beta) || !std::isfinite(e.gamma)) return;

  const double now = plat::dateMs();
  const int screenDeg = plat::screenOrientationDeg();
  if (hasScreenDeg && screenDeg != lastScreenDeg) {
    resetCalibration(kAutoNeutralClampDeg, false);
  }
  lastScreenDeg = screenDeg;
  hasScreenDeg = true;

  const double rawDeg = tiltAngleDeg(e.beta, e.gamma, screenDeg);

  if (!calLocked) {
    if (calSamples.empty()) {
      calStartMs = now;
      calSamples.push_back(rawDeg);
      calRawBaseline = rawDeg;
      neutralDeg = std::clamp(rawDeg, -calClampDeg, calClampDeg);
      filter->seed(calRawBaseline, now);
      relAngleDeg = 0.0;
      value = 0.0;
      logState(now, screenDeg, rawDeg, e.beta, e.gamma);
      if (out) out(0.0);
      return;
    }
    const bool windowOpen = (now - calStartMs) <= kCalWindowMs;
    const bool steady = std::abs(rawDeg - calRawBaseline) <= kCalSteadyJumpDeg;
    if (windowOpen && steady && calSamples.size() < kCalMaxSamples) {
      calSamples.push_back(rawDeg);
      calRawBaseline = medianOf(calSamples);
      neutralDeg = std::clamp(calRawBaseline, -calClampDeg, calClampDeg);
      filter->seed(calRawBaseline, now);
      if (calSamples.size() >= kCalMaxSamples) calLocked = true;
      relAngleDeg = 0.0;
      value = 0.0;
      logState(now, screenDeg, rawDeg, e.beta, e.gamma);
      if (out) out(0.0);
      return;
    }
    // Calibration window elapsed or driver turned deliberately: lock baseline and steer now.
    calLocked = true;
  }

  const double filteredDeg = filter->filter(rawDeg, now, cfg.minCutoffHz, cfg.betaSpeed);
  relAngleDeg = filteredDeg - neutralDeg;
  value = shapeTiltSteer(relAngleDeg, cfg);
  logState(now, screenDeg, rawDeg, e.beta, e.gamma);
  if (out) out(*value);
}

Task<bool> TiltSteer::start(bool fromUserGesture) {
  if (orientListener) co_return true;
  if (!plat::hasDeviceOrientation()) co_return false;

  const uint64_t mySession = ++sessionId;
  const std::shared_ptr<bool> token = alive;

  if (plat::deviceOrientationAsks() && fromUserGesture) {
    // Request iOS permission immediately inside the Settings toggle user gesture.
    bool granted = false;
    try {
      granted = (co_await plat::requestDeviceOrientationPermission()) == "granted";
    } catch (...) {
      granted = false;
    }
    if (!*token || sessionId != mySession || !granted) co_return false;
    attachListeners();
    co_return true;
  }

  // Attach listeners immediately (Android/desktop never ask; iOS asks on the first gesture if started at boot).
  attachListeners();
  if (plat::deviceOrientationAsks()) {
    dom::ListenOptions capture;
    capture.capture = true;
    askPointerListener = dom::window().on(
        "pointerdown", [this, mySession](dom::Event&) { askDeferred(mySession).detach(); }, capture);
    askKeyListener = dom::window().on(
        "keydown", [this, mySession](dom::Event&) { askDeferred(mySession).detach(); }, capture);
  }
  co_return true;
}

Task<void> TiltSteer::askDeferred(uint64_t expectedSession) {
  clearAskListeners();
  const std::shared_ptr<bool> token = alive;
  bool granted = false;
  try {
    granted = (co_await plat::requestDeviceOrientationPermission()) == "granted";
  } catch (...) {
    granted = false;
  }
  if (!*token || sessionId != expectedSession) co_return;
  if (!granted) stop();
}

void TiltSteer::stop() {
  ++sessionId;
  clearAskListeners();
  if (orientListener) {
    dom::window().off("deviceorientation", orientListener);
    orientListener = 0;
  }
  if (rotListener) {
    dom::window().off("orientationchange", rotListener);
    rotListener = 0;
  }
  const bool hadValue = value.has_value();
  resetCalibration(kAutoNeutralClampDeg, false);
  value = std::nullopt;
  if (hadValue && out) out(0.0);
}

}  // namespace fs
