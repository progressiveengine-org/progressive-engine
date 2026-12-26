// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/sim/trailer.ts @ v1.7.7
/**
 * @file src/sim/trailer.h
 * @brief Non-holonomic rigid-drawbar centre-axle trailer physics (`fs::Trailer`)
 *        and trailer fleet specifications (BE, C1E, CE, D1E, DE classes).
 *
 * Physical Model:
 *  - Single horizontal articulation joint at the tow-vehicle hitch point
 *    (`TruckHitch`) with a rigid drawbar of length `spec.hitchToAxle` (m) to the
 *    centre of the tandem axle group.
 *  - Zero-lateral-slip axle kinematics: on every step the axle group moves
 *    purely along the line connecting its prior position to the new hitch
 *    position, naturally reproducing corner-cutting in forward motion and
 *    divergent jackknifing while reversing.
 *  - Bidirectional longitudinal coupling: trailer inertia (low-pass smoothed),
 *    gravity slope force, rolling resistance, and service/handbrake braking
 *    produce an axial impulse applied back onto the towing `Vehicle` at the
 *    world hitch point via `Vehicle::applyImpulse()`. Lateral hitch forces are
 *    intentionally omitted.
 *
 * Inheritance & Call Graph:
 *  - Subclassed by `SemiTrailer` (`src/sim/semitrailer.h`) for fifth-wheel
 *    articulated semi-trailers (which adds kingpin load transfer and cab
 *    jackknife detection).
 *  - Stepped at `PHYS_DT = 1/240 s` right after `Vehicle::step()` in
 *    `Game::driveStep()` (`src/game/game_drive.cpp`).
 *  - Pose (`x, y, z, yaw, pitch, wheelSpin, coupled`) is consumed by
 *    `Game::frame()` (`src/game/game_frame.cpp`) -> `src/render/truck.cpp` and
 *    `CarTrailerModel`, and by `YardTask` (`src/game/yardtask.cpp`) for coupling
 *    and reversing exams.
 */
#pragma once

#include <array>
#include <optional>

#include "physics/vehicle/index.h"

namespace fs {

/**
 * Static geometric, inertial, braking, and coupling specification for a rigid-
 * drawbar trailer. Units: SI (`kg`, `m`, `m/s^2`).
 */
struct TrailerSpec {
  /** Total laden mass as driven (kg). */
  double mass = 0;
  /** Rigid drawbar lever length from the coupling eye to the tandem axle midpoint (m). */
  double hitchToAxle = 0;
  /** Longitudinal distance from the coupling eye rearward to the front body bulkhead (m). */
  double bodyFront = 0;
  /** Overall length from the coupling eye to the rearmost bumper (m). */
  double length = 0;
  /** Overall exterior body width (m). */
  double width = 0;
  /** Overall roof height above ground (m). */
  double height = 0;
  /** Longitudinal spacing between the front and rear axles of the tandem bogie (m). */
  double axleSpread = 0;
  /** Lateral wheel track width (m). */
  double track = 0;
  /** Tyre rolling radius used for visual wheel rotation `wheelSpin` (m). */
  double wheelRadius = 0;
  /** Maximum trailer braking deceleration at full service-brake pedal (m/s^2). */
  double brake = 0;
  /** Baseline tyre rolling-resistance coefficient on dry asphalt (dimensionless). */
  double rollingResistance = 0;
  /** Coupling mounting point on the tow vehicle; defaults to `TRUCK_HITCH` (1.70 m behind rear axle, 0.85 m high). */
  std::optional<TruckHitch> hitch = std::nullopt;
};

/** 7.9 m from the coupling to the rear end, 2.5 m wide, 6 t as driven (10 t gross). */
inline const TrailerSpec TANDEM_TRAILER = {
    .mass = 6000,
    .hitchToAxle = 5.4,
    .bodyFront = 1.5,
    .length = 7.9,
    .width = 2.5,
    .height = 3.6,
    .axleSpread = 1.3,
    .track = 2.04,
    .wheelRadius = 0.4,
    .brake = 6.2,
    .rollingResistance = 0.008,
};

/**
 * A tandem box trailer behind a car (class BE): 4.85 m from the coupling to
 * the rear end, 2.05 m wide, 1.4 t as driven, with an overrun brake.
 */
inline const TrailerSpec CAR_TRAILER = {
    .mass = 1400,
    .hitchToAxle = 3.1,
    .bodyFront = 1.15,
    .length = 4.85,
    .width = 2.05,
    .height = 2.1,
    .axleSpread = 0.8,
    .track = 1.75,
    .wheelRadius = 0.3,
    .brake = 5.5,
    .rollingResistance = 0.012,
    .hitch = TruckHitch{.behindRearAxle = 0.95, .height = 0.45},
};

/** The same box trailer behind a 7.5 t truck (class C1E): coupled higher, further behind the axle. */
inline const TrailerSpec LIGHT_TRUCK_TRAILER = [] {
  TrailerSpec t = CAR_TRAILER;
  t.mass = 2600;
  t.brake = 5.8;
  t.hitch = TruckHitch{.behindRearAxle = 2.25, .height = 0.75};
  return t;
}();
/** … and behind a bus or a minibus, for the luggage (classes D1E, DE). */
inline const TrailerSpec BUS_TRAILER = [] {
  TrailerSpec t = CAR_TRAILER;
  t.mass = 1800;
  t.hitch = TruckHitch{.behindRearAxle = 3.6, .height = 0.55};
  return t;
}();
inline const TrailerSpec MINIBUS_TRAILER = [] {
  TrailerSpec t = CAR_TRAILER;
  t.mass = 1500;
  t.hitch = TruckHitch{.behindRearAxle = 2.0, .height = 0.5};
  return t;
}();

/**
 * Plan-view footprint extents measured relative to the tandem axle midpoint (m).
 * Used by collision checks, yard-task bay evaluators, and renderer bounds.
 */
struct TrailerOutline {
  /** Distance forward from axle midpoint to front body wall (`hitchToAxle - bodyFront`, m). */
  double front;
  /** Distance rearward from axle midpoint to rear bumper (`length - hitchToAxle`, m). */
  double rear;
  /** Half exterior body width (`width / 2`, m). */
  double hw;
  /** Distance forward from axle midpoint to coupling eye (`hitchToAxle`, m). */
  double hitch;
};
/** Computes plan-view footprint dimensions from a `TrailerSpec`. */
TrailerOutline trailerOutline(const TrailerSpec& t);

/**
 * Stateful single-joint rigid-drawbar trailer coupled to a `Vehicle`.
 *
 * Coordinate conventions match `Vehicle`: world `+X` East, `+Y` Up, `+Z` South,
 * `yaw = 0` facing North (`-Z`), positive `yaw` turning LEFT.
 */
class Trailer {
 public:
  /** Immutable geometric and dynamic specification. */
  const TrailerSpec spec;
  /** World-space position of the ground point beneath the tandem axle midpoint (m). */
  double x = 0;
  double y = 0;
  double z = 0;
  /** Trailer heading about `+Y` (rad, `0` = North, `+` = left) and drawbar slope pitch (rad, `+` = nose up). */
  double yaw = 0;
  double pitch = 0;
  /** World-space coordinates of the coupling eye at the drawbar tip (m). */
  double hitchX = 0;
  double hitchY = 0;
  double hitchZ = 0;
  /** Signed speed of the axle group along the trailer's longitudinal axis (m/s, `+` forward). */
  double speed = 0;
  /**
   * Articulation angle between tow vehicle and trailer: `wrap_pi(truck.yaw - yaw)` (rad).
   * `0` = straight in line; positive = tow vehicle angled left relative to trailer.
   */
  double articulation = 0;
  /** True while mechanically latched to the tow vehicle's coupling. */
  bool coupled = false;
  /** True when the trailer's spring parking brake is applied (always set when uncoupled). */
  bool parked = true;
  /** Accumulated visual tyre rotation angle `integral(ds / wheelRadius)` (rad). */
  double wheelSpin = 0;

  Trailer(const TrailerSpec& spec, Ground& ground);
  virtual ~Trailer() = default;

  /** Returns the nominal coupling elevation above ground (m) from `spec.hitch` or `TRUCK_HITCH`. */
  double hitchHeight() const;

  /** Computes the tow vehicle's current world-space coupling coordinates into `out[0..2]` (m). */
  void hitchPoint(const Vehicle& v, double* out) const;

  /** Static helper returning the default 12 t truck coupling point (`TRUCK_HITCH`) in world space `out[0..2]` (m). */
  static void truckHitch(const Vehicle& truck, double* out);

  /** Places the trailer standalone (uncoupled, parked) with its axle midpoint at `(x, z)` (m) and heading `yaw` (rad). */
  virtual void place(double x, double z, double yaw);

  /** Teleports the trailer straight behind `truck` (`articulation = 0`) and couples it immediately. */
  virtual void coupleBehind(const Vehicle& truck);

  /** Latches the trailer to the tow vehicle in place (used after manually backing up to the drawbar eye). */
  void couple();

  /** Detaches the trailer, engages its spring parking brake, zeroes speed, and rests the drawbar on its support leg. */
  void uncouple();

  /**
   * Alignment error between the tow vehicle's coupling jaw and the trailer's drawbar eye,
   * evaluated by `YardTask::couple()` during backing/coupling exercises.
   */
  struct Offset {
    /** Horizontal planar distance between truck hitch and trailer eye (m). */
    double dist;
    /** Wrapped heading difference `wrap_pi(truck.yaw - yaw)` (rad). */
    double angle;
  };
  /** Computes current planar distance and angular alignment between `truck`'s hitch and this trailer's eye. */
  Offset offsetFrom(const Vehicle& truck);

  /**
   * Advances trailer kinematics and applies axial coupling reaction impulse to `truck`.
   *
   * Must be invoked after `truck.step(dt, input)` inside the same fixed physics tick
   * (`PHYS_DT = 1/240 s`). No-op when `coupled == false`.
   */
  virtual void step(double dt, Vehicle& truck, const DriverInput& input);

 protected:
  /** Scratch buffer holding the current tow-vehicle world hitch position `[hx, hy, hz]` (m). */
  std::array<double, 3> hit{0, 0, 0};

  /**
   * Projects axle height onto terrain via `ground.sample()`, recomputes drawbar
   * eye world coordinates, and solves trailer `pitch = atan2(hitchY - hitchHeight - y, L)`.
   * When `hitchY` is omitted (uncoupled), samples terrain under the drawbar support leg.
   */
  void settle(std::optional<double> hitchY = std::nullopt);

 private:
  Ground& ground;
  /** Exponentially smoothed axial acceleration (`alpha = 0.25`, clamped `+-30 m/s^2`) preventing coupling lag chatter (m/s^2). */
  double accel = 0;
  /** Reusable scratch buffer for `Ground::sample()` (keeps `step()` allocation-free). */
  GroundSample sample{};
};

}  // namespace fs
