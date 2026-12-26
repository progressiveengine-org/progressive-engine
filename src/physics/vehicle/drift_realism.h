// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file src/sim/vehicle/drift_realism.h
 * @brief Physics-realism validator for vehicle drift trajectories.
 *
 * `DriftRealismValidator` observes snapshots produced by the real `Vehicle`
 * integrator (`Vehicle::step()` / `Vehicle::substep()`) and checks that the
 * pose, heading, linear velocity, and angular velocity stay mutually
 * consistent.  Kinematic yaw teleportation, direct pose jumps, fake yaw
 * counters, non-finite state, and unphysical angular/linear impulses are
 * rejected, while a genuine sustained circular RWD drift (e.g. BMW E39 M5
 * donut driven through throttle + steering) passes with full trip metrics.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "physics/vehicle/vehicle.h"

namespace fs {

/** Tunable thresholds for `DriftRealismValidator`. */
struct DriftRealismLimits {
  /** Minimum trace duration (s) to count as a sustained run. */
  double minDuration = 2.5;
  /** Minimum fraction of sampled time spent in a valid drift state. */
  double minDriftFraction = 0.5;
  /** Minimum total yaw sweep (rad) while drifting (about one full circle = 6.28). */
  double minDriftYawRad = 5.5;
  /** Minimum horizontal speed (m/s) during a drift sample. */
  double minSpeed = 2.0;
  /** Minimum magnitude of body yaw rate (rad/s) during a drift sample. */
  double minYawRate = 0.35;
  /** Maximum plausible sustained yaw rate (rad/s) for a grounded road car. */
  double maxYawRate = 8.0;
  /** Minimum body slip angle magnitude (deg) for a drift sample. */
  double minBodySlipDeg = 12.0;
  /** Minimum mean rear-axle longitudinal slip ratio for a drift sample. */
  double minRearSlip = 0.15;
  /** Minimum upright cosine (`upY`) for a drift sample. */
  double minUpright = 0.85;
  /** Maximum centroid radius (m) of the drift trajectory to count as circular. */
  double maxDriftRadius = 18.0;
  /** Allowed measured-vs-integrated yaw rate error (rad/s). */
  double yawRateMismatchTol = 0.45;
  /** Additional fractional yaw rate tolerance (fraction of yaw rate). */
  double yawRateMismatchFrac = 0.35;
  /** Per-step yaw jump slack (rad) on top of `maxYawRate * dt`. */
  double yawJumpSlack = 0.025;
  /** Maximum yaw angular acceleration (rad/s^2). */
  double maxYawAccel = 60.0;
  /** Maximum change of full angular velocity vector (rad/s^2). */
  double maxAngularAccel = 120.0;
  /** Maximum linear acceleration (m/s^2) from velocity differences. */
  double maxLinearAccel = 55.0;
  /** Maximum horizontal speed (m/s) accepted in a car trajectory. */
  double maxSpeed = 95.0;
  /** Allowed position-step error vs mean velocity * dt (m/s of residual). */
  double maxPositionVelocityError = 0.75;
  /** Fixed position error slack (m). */
  double positionErrorSlack = 0.02;
};

/** Summary of one validated drive / drift trace. */
struct DriftRealismReport {
  bool valid = true;
  std::string failureCode;
  std::string failureDetail;
  int samples = 0;
  double duration = 0.0;
  double driftDuration = 0.0;
  double driftFraction = 0.0;
  double driftYawRad = 0.0;
  double totalYawRad = 0.0;
  double maxSpeed = 0.0;
  double maxYawRate = 0.0;
  double maxMeasuredYawRate = 0.0;
  double maxYawRateMismatch = 0.0;
  double maxYawAccel = 0.0;
  double maxAngularAccel = 0.0;
  double maxLinearAccel = 0.0;
  double maxPositionError = 0.0;
  double maxBodySlipDeg = 0.0;
  double avgBodySlipDeg = 0.0;
  double maxRearSlip = 0.0;
  double avgRearSlip = 0.0;
  double minUpright = 1.0;
  double maxRadius = 0.0;
  double circles = 0.0;
  bool sustainedDrift = false;

  /** Convenience accessor: physically realistic and sustained circular drift. */
  bool passesRealismAndDrift() const { return valid && sustainedDrift; }
};

/**
 * Streaming validator for `Vehicle` trajectories.
 *
 * Usage:
 *   DriftRealismValidator validator;
 *   validator.reset(v);
 *   for (...){ v.step(dt, input); validator.observe(v, dt); }
 *   auto report = validator.report();
 */
class DriftRealismValidator {
 public:
  explicit DriftRealismValidator(DriftRealismLimits limits = {}) : limits_(limits) {}

  const DriftRealismLimits& limits() const { return limits_; }
  void setLimits(const DriftRealismLimits& limits) { limits_ = limits; }

  /** Starts a fresh observation trace at the vehicle's current pose/velocity. */
  void reset(const Vehicle& v, double time = 0.0) {
    report_ = DriftRealismReport{};
    prevPos_ = v.pos;
    prevVel_ = v.vel;
    prevAngVel_ = v.angVel;
    prevYaw_ = quaternionYaw(v);
    prevTime_ = time;
    hasPrev_ = true;
    slipSumDeg_ = 0.0;
    slipSamples_ = 0;
    rearSlipSum_ = 0.0;
    rearSlipSamples_ = 0;
    driftPositions_.clear();
  }

  /**
   * Records one state snapshot `dt` seconds after the previous observation.
   * Returns `false` as soon as a physical-consistency violation is found.
   */
  bool observe(const Vehicle& v, double dt) {
    if (!std::isfinite(dt) || dt <= 1e-9) {
      fail("invalid_dt", "non-positive or non-finite dt");
      return false;
    }
    if (!finiteVehicle(v)) {
      fail("non_finite_state", "vehicle state contains NaN/Inf");
      return false;
    }

    const double qNorm = std::sqrt(v.quat[0] * v.quat[0] + v.quat[1] * v.quat[1] + v.quat[2] * v.quat[2] + v.quat[3] * v.quat[3]);
    if (!(std::fabs(qNorm - 1.0) <= 2e-2)) {
      fail("invalid_quaternion", "quaternion norm is not unit length");
      return false;
    }

    const double qYaw = quaternionYaw(v);
    const double fieldYawErr = std::fabs(wrapAngle(qYaw - v.yaw));
    if (fieldYawErr > 0.08) {
      fail("yaw_field_mismatch", "v.yaw disagrees with orientation quaternion");
      return false;
    }

    const double speedXZ = std::hypot(v.vel[0], v.vel[2]);
    const double angMag = std::sqrt(v.angVel[0] * v.angVel[0] + v.angVel[1] * v.angVel[1] + v.angVel[2] * v.angVel[2]);
    if (speedXZ > limits_.maxSpeed) {
      fail("speed_out_of_range", "vehicle horizontal speed exceeds plausible limit");
      return false;
    }
    if (angMag > 25.0 + 1e-6) {
      fail("angular_velocity_clamp", "angular velocity exceeds Vehicle integrator cap");
      return false;
    }
    if (std::fabs(v.angVel[1]) > limits_.maxYawRate) {
      fail("yaw_rate_out_of_range", "yaw rate exceeds plausible sustained car limit");
      return false;
    }

    double dyaw = 0.0;
    if (hasPrev_) {
      dyaw = wrapAngle(qYaw - prevYaw_);
      const double measuredYawRate = dyaw / dt;
      const double angMid = 0.5 * (prevAngVel_[1] + v.angVel[1]);
      const double mismatch = std::fabs(measuredYawRate - angMid);
      const double tol = limits_.yawRateMismatchTol +
                         limits_.yawRateMismatchFrac * std::max(std::fabs(measuredYawRate), std::fabs(angMid));
      report_.maxMeasuredYawRate = std::max(report_.maxMeasuredYawRate, std::fabs(measuredYawRate));
      report_.maxYawRateMismatch = std::max(report_.maxYawRateMismatch, mismatch);
      if (mismatch > tol) {
        fail("yaw_rate_mismatch", "heading changed faster than physical yaw rate (kinematic yaw teleport)");
        return false;
      }
      if (std::fabs(dyaw) > limits_.maxYawRate * dt + limits_.yawJumpSlack) {
        fail("yaw_jump", "per-step yaw jump exceeds physical angular velocity bound");
        return false;
      }

      const double yawAccel = std::fabs(v.angVel[1] - prevAngVel_[1]) / dt;
      report_.maxYawAccel = std::max(report_.maxYawAccel, yawAccel);
      if (yawAccel > limits_.maxYawAccel) {
        fail("yaw_accel_jump", "yaw angular acceleration spike indicates non-physical impulse");
        return false;
      }

      const double dwx = v.angVel[0] - prevAngVel_[0];
      const double dwy = v.angVel[1] - prevAngVel_[1];
      const double dwz = v.angVel[2] - prevAngVel_[2];
      const double angularAccel = std::sqrt(dwx * dwx + dwy * dwy + dwz * dwz) / dt;
      report_.maxAngularAccel = std::max(report_.maxAngularAccel, angularAccel);
      if (angularAccel > limits_.maxAngularAccel) {
        fail("angular_accel_jump", "angular velocity spike indicates direct pose teleportation");
        return false;
      }

      const double dvx = v.vel[0] - prevVel_[0];
      const double dvy = v.vel[1] - prevVel_[1];
      const double dvz = v.vel[2] - prevVel_[2];
      const double linearAccel = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz) / dt;
      report_.maxLinearAccel = std::max(report_.maxLinearAccel, linearAccel);
      if (linearAccel > limits_.maxLinearAccel) {
        fail("linear_accel_jump", "linear acceleration spike indicates velocity teleportation");
        return false;
      }

      // Position must follow the physics-integrated velocity (no direct teleport of pos).
      double ex = 0.0, ey = 0.0, ez = 0.0;
      for (int k = 0; k < 3; k++) {
        const double meanV = 0.5 * (prevVel_[static_cast<size_t>(k)] + v.vel[static_cast<size_t>(k)]);
        const double err = (v.pos[static_cast<size_t>(k)] - prevPos_[static_cast<size_t>(k)]) - meanV * dt;
        if (k == 0) ex = err;
        else if (k == 1) ey = err;
        else ez = err;
      }
      const double posErr = std::sqrt(ex * ex + ey * ey + ez * ez);
      report_.maxPositionError = std::max(report_.maxPositionError, posErr);
      if (posErr > limits_.maxPositionVelocityError * dt + limits_.positionErrorSlack) {
        fail("position_teleport", "position step disagrees with integrated linear velocity");
        return false;
      }
    }

    // ---- Derived frame quantities for drift telemetry ----
    const double fwdX = -2.0 * (v.quat[0] * v.quat[2] + v.quat[1] * v.quat[3]);
    const double fwdY = -2.0 * (v.quat[1] * v.quat[2] - v.quat[0] * v.quat[3]);
    const double fwdZ = -(1.0 - 2.0 * (v.quat[0] * v.quat[0] + v.quat[1] * v.quat[1]));
    const double rightX = 1.0 - 2.0 * (v.quat[1] * v.quat[1] + v.quat[2] * v.quat[2]);
    const double rightZ = 2.0 * (v.quat[0] * v.quat[2] - v.quat[1] * v.quat[3]);
    const double vForward = v.vel[0] * fwdX + v.vel[1] * fwdY + v.vel[2] * fwdZ;
    const double vRight = v.vel[0] * rightX + v.vel[2] * rightZ;
    const double bodySlipRad = speedXZ > 0.25 ? std::atan2(vRight, vForward) : 0.0;
    const double bodySlipDeg = std::fabs(bodySlipRad) * (180.0 / 3.14159265358979323846);

    const double rearSlip = 0.5 * (std::fabs(v.wheels[2].slipRatio) + std::fabs(v.wheels[3].slipRatio));
    const double rearSlipAngle = 0.5 * (std::fabs(v.wheels[2].slipAngle) + std::fabs(v.wheels[3].slipAngle));
    const double frontSlip = 0.5 * (std::fabs(v.wheels[0].slipRatio) + std::fabs(v.wheels[1].slipRatio));

    report_.samples++;
    report_.duration = prevTime_ + dt;
    report_.maxSpeed = std::max(report_.maxSpeed, speedXZ);
    report_.maxYawRate = std::max(report_.maxYawRate, std::fabs(v.angVel[1]));
    report_.maxBodySlipDeg = std::max(report_.maxBodySlipDeg, bodySlipDeg);
    report_.maxRearSlip = std::max(report_.maxRearSlip, rearSlip);
    report_.minUpright = std::min(report_.minUpright, v.upright);
    report_.totalYawRad += dyaw;
    slipSumDeg_ += bodySlipDeg;
    slipSamples_++;
    rearSlipSum_ += rearSlip;
    rearSlipSamples_++;

    // Sustained drift criterion: moving with high body slip and/or spinning rear
    // tyres, yawing steadily, upright, on a rear-driven car.
    const bool sliding = (bodySlipDeg >= limits_.minBodySlipDeg) || (rearSlipAngle >= 0.14) ||
                         (rearSlip >= limits_.minRearSlip && v.spec.rearDrive);
    const bool driftingNow = v.upright >= limits_.minUpright && speedXZ >= limits_.minSpeed &&
                             std::fabs(v.angVel[1]) >= limits_.minYawRate && sliding &&
                             (!v.spec.rearDrive || rearSlip >= frontSlip * 0.5);
    if (driftingNow) {
      report_.driftDuration += dt;
      report_.driftYawRad += dyaw;
      driftPositions_.push_back({v.pos[0], v.pos[2]});
    }
    if (report_.duration > 1e-9) {
      report_.driftFraction = std::min(1.0, report_.driftDuration / report_.duration);
    }

    prevPos_ = v.pos;
    prevVel_ = v.vel;
    prevAngVel_ = v.angVel;
    prevYaw_ = qYaw;
    prevTime_ += dt;
    hasPrev_ = true;
    return report_.valid;
  }

  bool valid() const { return report_.valid; }
  const std::string& failureCode() const { return report_.failureCode; }
  const std::string& failureDetail() const { return report_.failureDetail; }

  /** Returns the finalized report (computes averaged metrics and circularity). */
  DriftRealismReport report() const {
    DriftRealismReport out = report_;
    if (slipSamples_ > 0) out.avgBodySlipDeg = slipSumDeg_ / static_cast<double>(slipSamples_);
    if (rearSlipSamples_ > 0) out.avgRearSlip = rearSlipSum_ / static_cast<double>(rearSlipSamples_);
    out.circles = std::fabs(out.driftYawRad) / (2.0 * 3.14159265358979323846);

    if (!driftPositions_.empty()) {
      // Measure circular spread around the centroid of the latter 75% of drifting samples.
      size_t start = driftPositions_.size() / 4;
      double cx = 0.0, cz = 0.0;
      size_t n = 0;
      for (size_t i = start; i < driftPositions_.size(); i++) {
        cx += driftPositions_[i][0];
        cz += driftPositions_[i][1];
        n++;
      }
      cx /= static_cast<double>(std::max<size_t>(1, n));
      cz /= static_cast<double>(std::max<size_t>(1, n));
      double maxR = 0.0;
      for (size_t i = start; i < driftPositions_.size(); i++) {
        maxR = std::max(maxR, std::hypot(driftPositions_[i][0] - cx, driftPositions_[i][1] - cz));
      }
      out.maxRadius = maxR;
    }

    out.sustainedDrift = out.valid && out.duration >= limits_.minDuration &&
                         out.driftFraction >= limits_.minDriftFraction && std::fabs(out.driftYawRad) >= limits_.minDriftYawRad &&
                         out.maxBodySlipDeg >= limits_.minBodySlipDeg && out.maxRearSlip >= limits_.minRearSlip &&
                         out.minUpright >= limits_.minUpright && out.maxRadius <= limits_.maxDriftRadius &&
                         out.maxRadius > 0.0;
    return out;
  }

  /** Extracts heading about world +Y from a unit orientation quaternion. */
  static double quaternionYaw(const Vehicle& v) {
    const double x = v.quat[0], y = v.quat[1], z = v.quat[2], w = v.quat[3];
    const double r2 = 2.0 * (x * z + y * w);
    const double r8 = 1.0 - 2.0 * (x * x + y * y);
    return std::atan2(r2, r8);
  }

  static bool finiteVehicle(const Vehicle& v) {
    for (double x : v.pos) if (!std::isfinite(x)) return false;
    for (double x : v.vel) if (!std::isfinite(x)) return false;
    for (double x : v.angVel) if (!std::isfinite(x)) return false;
    for (double x : v.quat) if (!std::isfinite(x)) return false;
    if (!std::isfinite(v.speed) || !std::isfinite(v.yaw) || !std::isfinite(v.upright)) return false;
    for (const WheelState& wh : v.wheels) {
      if (!std::isfinite(wh.omega) || !std::isfinite(wh.slipRatio) || !std::isfinite(wh.slipAngle)) return false;
    }
    return true;
  }

 private:
  static double wrapAngle(double a) {
    constexpr double TWO_PI = 6.283185307179586476925286766559;
    while (a > 3.14159265358979323846) a -= TWO_PI;
    while (a < -3.14159265358979323846) a += TWO_PI;
    return a;
  }

  void fail(const char* code, const char* detail) {
    if (report_.valid) {
      report_.valid = false;
      report_.failureCode = code;
      report_.failureDetail = detail;
    }
  }

  DriftRealismLimits limits_;
  DriftRealismReport report_;
  bool hasPrev_ = false;
  std::array<double, 3> prevPos_{0, 0, 0};
  std::array<double, 3> prevVel_{0, 0, 0};
  std::array<double, 3> prevAngVel_{0, 0, 0};
  double prevYaw_ = 0.0;
  double prevTime_ = 0.0;
  double slipSumDeg_ = 0.0;
  int slipSamples_ = 0;
  double rearSlipSum_ = 0.0;
  int rearSlipSamples_ = 0;
  std::vector<std::array<double, 2>> driftPositions_;
};

}  // namespace fs
