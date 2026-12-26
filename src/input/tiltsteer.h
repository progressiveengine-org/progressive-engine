// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/ui/tiltsteer.ts @ v1.7.7
/**
 * Steering by tilting the phone (settings: tiltSteer) on a touch screen
 * (input/input.h). Uses the 3D World-UP gravity vector reconstructed from
 * W3C DeviceOrientationEvent's `beta` and `gamma` and projected onto the
 * current screen orientation (0 / 90 / 180 / 270 deg), making steering
 * invariant to viewing pitch, free of Euler gimbal-lock flips, and consistent
 * across portrait and both landscape orientations.
 *
 * Raw angles pass through an adaptive 1-Euro low-pass filter (tremor rejection
 * near center with zero-lag responsiveness on sharp swerves), multi-sample
 * median neutral calibration (with automatic recalibration on screen rotation
 * and an explicit recenter method), and a smooth deadzone + expo response curve.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "core/task.h"
#include "platform/dom.h"

namespace fs {

/** Legacy default degrees of tilt from straight ahead for `steerFromTilt()`. */
inline constexpr double TILT_DEG = 30;

/** Configurable response curve and adaptive filter parameters for tilt steering. */
struct TiltConfig {
  /** Degrees of tilt from neutral to reach full lock (clamped safely to [20, 55]). */
  double maxDeg = 35.0;
  /** Straight-ahead deadzone in degrees to eliminate hand tremor (clamped to [0, 8]). */
  double deadzoneDeg = 2.2;
  /** Response curve exponent around center (1.0 = linear, >1.0 = finer center precision; clamped to [1.0, 2.2]). */
  double expo = 1.45;
  /** Invert left/right steering direction. */
  bool invert = false;
  /** 1-Euro filter minimum cutoff frequency in Hz for steady-hand tremor rejection. */
  double minCutoffHz = 2.4;
  /** 1-Euro filter velocity responsiveness for low-lag quick swerves. */
  double betaSpeed = 0.06;
};

/** What the driver needs from the phone: the phone's left/right tilt, and a way to ask for it. */
class TiltSource {
 public:
  virtual ~TiltSource() = default;
  /** the current tilt -1 ... +1 (negative: tilted left), or null when nothing has arrived yet */
  virtual std::optional<double> steer() const = 0;
  /** start listening (asks the browser where it asks); false: no sensors / permission refused */
  virtual Task<bool> start(bool fromUserGesture = false) = 0;
  /** stop listening and centre the steer */
  virtual void stop() = 0;
};

/**
 * Pitch-invariant, gimbal-lock-free steering roll angle in degrees ([-90, +90],
 * positive = right / clockwise) computed from W3C DeviceOrientationEvent `beta`
 * and `gamma` (degrees) projected onto screen axes for `screenAngleDeg`
 * (normalized to 0, 90, 180, or 270). Independent of compass `alpha`.
 */
double tiltAngleDeg(double betaDeg, double gammaDeg, int screenAngleDeg);

/**
 * Shape a relative tilt angle (degrees from neutral) into a normalized steering
 * value in [-1, +1] with continuous deadzone rescaling, expo curve, and optional
 * inversion.
 */
double shapeTiltSteer(double deltaDeg, const TiltConfig& cfg);

/**
 * Legacy linear steer -1 ... +1 from a tilt delta scaled so `TILT_DEG` is full lock.
 */
double steerFromTilt(double gammaDeg, double neutralDeg);

/** The listeners and state of the tilt steering, when the setting is on. */
class TiltSteer : public TiltSource {
 public:
  /** `out`: where the steer goes every event (input.touch.steer) */
  explicit TiltSteer(std::function<void(double steer)> out, TiltConfig cfg = TiltConfig());
  ~TiltSteer() override;
  // (the page's listeners name this object: it stays where it is)
  TiltSteer(const TiltSteer&) = delete;
  TiltSteer& operator=(const TiltSteer&) = delete;

  std::optional<double> steer() const override { return value; }

  Task<bool> start(bool fromUserGesture = false) override;

  void stop() override;

  /** Update response curve and filter configuration. */
  void setConfig(const TiltConfig& next);
  const TiltConfig& config() const { return cfg; }

  /** Recenter neutral angle from the next steady readings (allows up to +-35 deg). */
  void recenter();

  /** Current relative filtered steering tilt angle in degrees (positive = right). */
  double angleDeg() const { return relAngleDeg; }

  /** True once neutral calibration has locked onto a steady baseline. */
  bool calibrated() const { return calLocked; }

 private:
  class OneEuroFilter;

  /** window's 'deviceorientation' and 'orientationchange' listeners (0: none) */
  int orientListener = 0;
  int rotListener = 0;
  /** deferred iOS permission gesture listeners (0: none) */
  int askPointerListener = 0;
  int askKeyListener = 0;
  uint64_t sessionId = 0;
  std::shared_ptr<bool> alive = std::make_shared<bool>(true);

  std::optional<double> value = std::nullopt;
  /** where the steer goes every event (input.touch.steer); null: not wired */
  const std::function<void(double steer)> out;
  TiltConfig cfg;
  std::unique_ptr<OneEuroFilter> filter;

  double lastLog = 0;
  double neutralDeg = 0;
  double relAngleDeg = 0;

  // Multi-sample neutral calibration state
  std::vector<double> calSamples;
  double calStartMs = 0;
  double calRawBaseline = 0;
  double calClampDeg = 25.0;
  bool calLocked = false;

  int lastScreenDeg = 0;
  bool hasScreenDeg = false;

  void attachListeners();
  void clearAskListeners();
  void resetCalibration(double clampDeg, bool emitZero);
  void onOrient(dom::Event& e);
  void onOrientationChange();
  void logState(double nowMs, int screenDeg, double rawDeg, double betaDeg, double gammaDeg);
  /** deferred iOS permission prompt triggered on the first touch or key when started outside a gesture */
  Task<void> askDeferred(uint64_t expectedSession);
};

}  // namespace fs
