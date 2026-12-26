// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/sim/vehicle/vehicle.ts @ v1.7.7
/**
 * @file src/sim/vehicle/vehicle.h
 * @brief Core 6-DOF rigid-body road-vehicle dynamics integrator (`fs::Vehicle`).
 *
 * Physical Architecture (4 independently sprung wheels on a 6-DOF chassis):
 *  - **Suspension**: Ray-plane ground contact using a 5-point rolling wheel
 *    envelope (`0`, `+-0.45R`, `+-0.75R`) so kerbs are climbed smoothly over a
 *    quarter revolution; linear spring + asymmetric bump/rebound damper +
 *    cross-axle anti-roll bar + progressive bump stop.
 *  - **Tyres**: Relaxation-length bristle model (`zx`, `zy`) with exact
 *    exponential integration above `1e-3 m/s` and standstill viscous spring
 *    damping (`tau`) stabilized implicitly via `wheelImp[i]`. Combined slip
 *    drives a load-sensitive Magic Formula (Pacejka) isotropic friction circle.
 *  - **Driveline**: Piecewise torque-curve engine with PI anti-stall idle
 *    governor, hysteretic fuel-cut limiter, cranking starter, and dead-engine
 *    Stribeck compression brake; coupled through a dry clutch or hydrodynamic
 *    torque converter to an open/lockable differential (FWD, RWD, or AWD +
 *    low-range). Clutch, dead-engine friction, and service/parking brakes are
 *    all solved as exact stop-at-zero / lock-or-clamp friction constraints.
 *  - **Body Shell Contact**: When rolled (`upY < 0.9`) or missing a wheel,
 *    evaluates penalty spring-damper + sliding Coulomb friction at shell
 *    corners (`bodyPoints`), emitting `lastBodyImpact` for roof-crush damage.
 *
 * Call Graph & Runtime Cadence:
 *  - Driven at fixed `PHYS_DT = 1/240 s` inside `Game::driveStep()`
 *    (`src/game/game_drive.cpp`), with `substeps = 2` (internal `h = 1/480 s`),
 *    followed by `Trailer::step()`, `Collider::resolve()`, `OffroadSim::step()`,
 *    and `RacingSim::step()`.
 *  - Pose and wheel states are read by `src/game/game_frame.cpp`,
 *    `src/game/game.cpp`, and `src/render/` (`getModelPosition`,
 *    `getWheelHeights`, `quat`, `wheels`).
 *  - Completely deterministic (`sim/jsmath.h`) and allocation-free inside `step()`.
 */
#pragma once

#include <array>

#include "physics/vehicle/types.h"

namespace fs {

struct VehicleHealthModifiers;

/**
 * Stateful 6-DOF rigid-body vehicle simulation.
 *
 * State conventions:
 *  - `pos` (m), `vel` (m/s), `angVel` (rad/s) are expressed in world coordinates
 *    (`+X` East, `+Y` Up, `+Z` South).
 *  - `quat` (`[x, y, z, w]`) maps body-local vectors (`+X` Right, `+Y` Up,
 *    `-Z` Forward) into world space.
 *  - `wheels` follows `[0 = FL, 1 = FR, 2 = RL, 3 = RR]`.
 */
class Vehicle {
 public:
  /** Immutable physical specification copied at construction time. */
  const VehicleSpec spec;
  /** World-space position of the vehicle centre of mass `[x, y, z]` (m). */
  std::array<double, 3> pos{0, 0, 0};
  /** Body-to-world unit orientation quaternion `[x, y, z, w]`. */
  std::array<double, 4> quat{0, 0, 0, 1};
  /** World-space linear velocity of the centre of mass `[vx, vy, vz]` (m/s). */
  std::array<double, 3> vel{0, 0, 0};
  /** World-space angular velocity vector `[wx, wy, wz]` (rad/s). */
  std::array<double, 3> angVel{0, 0, 0};
  /** Per-wheel kinematic, suspension, load, and slip telemetry `[FL, FR, RL, RR]`. */
  std::array<WheelState, 4> wheels{};
  /**
   * Body-frame offset from CoM to the visual model origin (the ground point
   * directly below the wheelbase midpoint at rest):
   *   `modelOrigin = {0, -cgHeight, wheelbase / 2 - cgToFront}` (m).
   * Renderers place the 3D root at `pos + R * modelOrigin` with `quat`.
   */
  std::array<double, 3> modelOrigin{0, 0, 0};

  // --- Derived telemetry, refreshed at the end of step() and teleport() ---
  /** Signed forward speed along body `-Z` axis (`vel . fwd`, m/s; negative in reverse). */
  double speed = 0;
  /** Heading angle about world `+Y` (rad; `0` = North `-Z`, positive = LEFT). */
  double yaw = 0;
  /** World Y-component of body `+Y` axis (`rot[4]`): `+1` upright, `0` on side, `-1` inverted. */
  double upright = 1;
  /** Instantaneous crankshaft speed (`engineOmega * 30 / pi`, rpm). */
  double rpm = 0;
  /** True while the engine is firing and self-sustaining above stall speed. */
  bool engineRunning = false;
  /** One-step pulse set true during `step()` if the engine stalled on this call. */
  bool stalledEvent = false;
  /** Effective internal throttle demand `[0, 1]` after merging driver throttle, idle PI, and rev-limiter cut. */
  double engineLoad = 0;
  /** Currently engaged gear (`-1` R, `0` N, `1..N` forward). */
  int gear = 0;
  /** Clutch lock indicator: `1.0` locked (non-slipping), `0.5` slipping under torque, `0.0` open/neutral. */
  double clutchLock = 0;
  /** Low-pass-filtered (`12 Hz` first-order) longitudinal body acceleration (m/s^2, `+` accelerating forward). */
  double accLong = 0;
  /** Low-pass-filtered (`12 Hz` first-order) lateral body acceleration (m/s^2, `+` toward body right). */
  double accLat = 0;
  /** True if any wheel's ABS pressure multiplier `absMul[i]` is currently below `0.9`. */
  bool absActive = false;
  /** One-step pulse set true if a manual shift was rejected due to wrong direction or unrev-matched clutchless engage. */
  bool gearGrind = false;
  /** Steering-wheel rotation angle (`rawDelta * steeringRatio`, rad, `+` right). */
  double steerWheelAngle = 0;
  /** Normalized self-aligning force-feedback torque proxy in `[-1, +1]`, derived from front-axle lateral force utilization. */
  double steerTorque = 0;
  /** Actual clutch pedal position `[0, 1]` applied in the last substep (may differ from `DriverInput::clutch` with `autoClutch`). */
  double clutchPedal = 0;
  /** Cumulative distance travelled along forward/reverse motion `integral(|vForward| dt)` (m). */
  double odometer = 0;

  /** True if at least one body-shell probe corner penetrated the ground during the last substep. */
  bool bodyContact = false;
  /** Peak inward normal impact speed of body-shell corners during the last substep (m/s; drives rollover roof crush in `game_drive.cpp`). */
  double lastBodyImpact = 0;
  /** Optional non-owning pointer to live wear/thermal/damage modifiers (`nullptr` = factory-new, zero overhead). */
  const VehicleHealthModifiers* healthMod = nullptr;
  /** Runtime 4WD/AWD engagement toggle (splits drive torque across all 4 wheels instead of 2). */
  bool awdActive = false;
  /** Runtime mechanical differential-lock toggle (equalizes driven wheel speeds with `420 N*m/(rad/s)` coupling). */
  bool diffLock = false;
  /** Runtime transfer-case low-range toggle (multiplies active gear ratio by `spec.lowRangeRatio`). */
  bool lowRange = false;
  /** One-substep external world-space force (N) and torque about CoM (N*m), consumed and zeroed on the next substep (used by winch, water current, buoyancy). */
  std::array<double, 3> extForce{0, 0, 0};
  std::array<double, 3> extTorque{0, 0, 0};
  /** Number of equal internal `substep(dt / substeps)` iterations executed per `step()` call (default `2`). */
  int substeps = 2;

  /**
   * Constructs the vehicle, computes static axle loads, strut attachment points,
   * and `modelOrigin`, and places the vehicle at rest at the world origin.
   */
  Vehicle(const VehicleSpec& spec, Ground& ground);

  /**
   * Places the vehicle at rest with its visual model origin at `(x, y, z)` (m)
   * and heading `yaw` (rad, `0` = North `-Z`, `+` = left), resetting velocities,
   * bristle deflections, ABS multipliers, and suspension states to static equilibrium.
   */
  void teleport(double x, double y, double z, double yaw);

  /**
   * Resets crankshaft speed, idle PI integrator, starter/shift timers, and
   * limiter state to a clean running-at-idle or stopped condition.
   */
  void resetDrivetrain(bool engineRunning);

  /**
   * Applies an instantaneous world-space impulse `(jx, jy, jz)` (N*s) at world
   * point `(px, py, pz)` (m), updating both linear (`J / m`) and angular
   * (`R * I^-1 * R^T * (r x J)`) velocities.
   *
   * Callers: `Collider::resolve()` (`sim/collision.cpp`), `OffroadSim` winch
   * (`sim/offroad.cpp`), and `Game::driveStep()` tram/barrier collisions.
   */
  void applyImpulse(double px, double py, double pz, double jx, double jy, double jz);

  /** Shifts world-space CoM position directly by `(dx, dy, dz)` (m) without altering velocity. */
  void translate(double dx, double dy, double dz);

  /**
   * Writes each wheel hub's height above the visual model ground plane in body
   * coordinates (`attach[i].y - susLen[i] - modelOrigin.y`, m) into `out[0..3]`.
   * Consumed by `src/game/game.cpp` to position 3D wheel meshes.
   */
  void getWheelHeights(double* out) const;

  /** Writes the world-space model origin `pos + R * modelOrigin` (m) into `out[0..2]`. */
  void getModelPosition(double* out) const;

  /** Transforms a body-frame point `(bx, by, bz)` (m relative to CoM) into world coordinates `out[0..2]` (m). */
  void toWorld(double bx, double by, double bz, double* out) const;

  /**
   * Advances vehicle physics by `dt` seconds across `substeps` equal integration
   * slices, clearing one-step event flags first and refreshing derived telemetry
   * via `derive(dt)` at completion.
   */
  void step(double dt, const DriverInput& input);

 private:
  Ground& ground;

  // --- Internal integration state (preserved across substeps) ---
  /** Crankshaft angular speed (rad/s). */
  double engineOmega = 0;
  /** PI idle-controller integral term `[0, 0.35]`. */
  double idleI = 0;
  /** True while fuel-cut rev limiter is latched (clears at `limiterRpm - 140`). */
  bool limiterCut = false;
  /** Cumulative time (s) spent cranking above `19 rad/s`; engine fires at `0.5 s`. */
  double fireTimer = 0;
  /** Countdown lockout timer (s) during automatic (`0.38 s`) or auto-clutch (`0.26 s`) gear shifts. */
  double shiftTimer = 0;
  /** Current selected forward gear inside automatic Drive mode (`1..gearRatios.size()`). */
  int autoGear = 1;
  /** Row-major 3x3 body-to-world rotation matrix refreshed from `quat` via `updateRot()`. */
  std::array<double, 9> rot{};
  /** Upper suspension strut attachment points in body coordinates `[FL, FR, RL, RR]` (m). */
  std::array<std::array<double, 3>, 4> attach{};
  /** Current substep suspension compressions from `L_MAX` (m). */
  std::array<double, 4> comp{};
  /** Previous substep suspension compressions (m), used for finite-difference damper velocity and anti-roll bar. */
  std::array<double, 4> compPrev{};
  /** Current strut lengths `L_MAX - comp` from attachment to wheel hub (m). */
  std::array<double, 4> susLen;
  /** Longitudinal tyre bristle deflections `zx` (m). */
  std::array<double, 4> zx{};
  /** Lateral tyre bristle deflections `zy` (m). */
  std::array<double, 4> zy{};
  /** Longitudinal tyre contact force `fxT` from the current substep (N), forwarded to the clutch & wheel-spin solver. */
  std::array<double, 4> fxTyre{};
  /**
   * Implicit wheel-damping stabilization factor per wheel:
   *   `1 + (F * tau / (relaxLong * kPeak)) * R^2 * h / wheelInertia`.
   * Divides wheel rotational updates so stiff standstill bristle damping never oscillates.
   */
  std::array<double, 4> wheelImp{1, 1, 1, 1};
  /** Per-wheel ABS hydraulic pressure multiplier `[0.04, 1.0]`. */
  std::array<double, 4> absMul{1, 1, 1, 1};
  /** Reusable scratch buffer for `Ground::sample()` (keeps `step()` allocation-free). */
  GroundSample sample{};
  /** Equilibrium suspension compressions at static curb weight `[front, rear]` (m). */
  std::array<double, 2> staticComp{0, 0};
  /** Target idle angular speed `spec.idleRpm / (30 / pi)` (rad/s). */
  double idleOmega = 0;
  /** World velocity at the end of the prior `step()` call (m/s), used to estimate body accelerations. */
  std::array<double, 3> prevVel{0, 0, 0};
  /** Mean normalized front-axle lateral force utilization, feeding `steerTorque`. */
  double frontLat = 0;
  /** Previous substep clutch torque `Tc` (N*m), used to infer driving vs. coasting driveline efficiency direction. */
  double lastTc = 0;
  /** Post-ignition stall-detection grace timer (s, initialized to `0.9 s` upon firing). */
  double startGrace = 0;

  /** Recomputes row-major 3x3 rotation matrix `rot` from unit quaternion `quat`. */
  void updateRot();
  /** Integrates world-space torque `(tx, ty, tz)` (N*m) over `h` (s) via `angVel += (R * I^-1 * R^T * T) * h`. */
  void addAngular(double tx, double ty, double tz, double h);
  /** Piecewise-linear interpolation of `spec.torqueCurve` at `rpm_` (returns N*m, `0` above curve end). */
  double torqueAt(double rpm) const;
  /** Overall driveline ratio `gearRatio * finalDrive` for `gear_` (negative in reverse, `0` in N/P). */
  double ratio(int gear) const;
  /** Executes one internal semi-implicit physics substep of duration `h` (s). */
  void substep(double h, const DriverInput& inp);
  /** Recomputes derived telemetry (`speed`, `yaw`, `upright`, `rpm`, `accLong`, `accLat`, `steerTorque`). */
  void derive(double dt);
};

}  // namespace fs
