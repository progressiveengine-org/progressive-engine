// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/sim/forklift.ts @ v1.7.7
/**
 * @file src/sim/forklift.h
 * @brief Kinematic drive, 3-axis hydraulic mast, pallet-slot engagement, and
 *        2-axis load-moment tipping physics for a 2.5 t counterbalance forklift.
 *
 * Physical Architecture:
 *  - **Rear-wheel-steered kinematics**: front axle driven/non-steered, rear
 *    axle steered up to `78 deg` (`maxSteer`) so the chassis pivots tightly
 *    about a point on the front-axle line with wide rear tail swing. Includes
 *    hydrostatic coasting deceleration and automatic curve-speed limiting
 *    (`v_curve = sqrt(curveLateral * wheelbase / |tan(steer)|)`).
 *  - **3-DOF Hydraulic Mast**: fork carriage lift (`0.045..3.3 m`, slowed up to
 *    30% under rated load, relief-valve blocked above `1.6 * capacity`), mast
 *    tilt (`-6 deg` forward to `+10 deg` back around `MAST_PIVOT = 0.35 m`),
 *    and lateral side-shift (`+-0.10 m`).
 *  - **Speculative Collision Rollback & Pallet Handling**: checks 3 chassis
 *    circles, 6 tine probe points, and SAT OBB overlap for carried pallets
 *    against obstacles and unengaged pallets, rolling back penetrating mast or
 *    chassis moves cleanly.
 *  - **2-Axis Dynamic Tipping**: integrates angular rotations about the front
 *    axle (forward pitch) and the 3-point stability triangle edge (lateral
 *    roll from outer front wheel to oscillating rear-axle pivot + stop width).
 *    Momentary excesses lift a wheel and settle back; sustained overload or
 *    high-speed cornering crosses `tipForward` / `tipSide`, dropping the load.
 *
 * Call Graph:
 *  - Stepped by `ForkliftWork::step()` (`src/game/forkliftplay.cpp`) from
 *    `Game::stepForklift()` (`src/game/game_forklift.cpp`); `FORKLIFT_SPEC` is
 *    only a proxy `VehicleSpec` for camera/audio/input scaffolding.
 *  - Rendered by `ForkliftModel::pose()` (`src/render/forklift.cpp`).
 *  - Tested by `tests/forklift_test.cpp`, `tests/forklift_play_test.cpp`,
 *    and `tests/forkliftmodes_test.cpp`.
 *
 * Coordinate Frame: world `+X` East, `+Y` Up, `+Z` South; `yaw = 0` faces North
 * (`-Z`), positive turns LEFT; forward = `(-sin yaw, -cos yaw)`. Reference
 * origin `(x, y, z)` lies on the ground directly beneath the wheelbase midpoint.
 */
#pragma once

#include <array>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "physics/vehicle/types.h"

namespace fs {

/** Gravitational acceleration used in forklift tipping moments (m/s^2). */
inline constexpr double FORK_G = 9.81;

/**
 * Complete geometric, kinematic, hydraulic, and stability-triangle specification
 * for a 2.5 t counterbalance forklift. Units: SI (`kg`, `m`, `rad`, `s`).
 */
struct ForkliftSpec {
  /** Unladen curb mass including operator and rear counterweight (kg). */
  double mass = 3900;
  /** Front-to-rear axle spacing (m). */
  double wheelbase = 1.65;
  /** Half front track width to tyre centrelines (m); forms the base of the stability triangle. */
  double halfTrack = 0.49;
  /** Unladen CoM distance aft of the front axle (m) and height above ground (m). */
  double cgBehind = 0.95;
  double cgHeight = 0.8;
  /** Rated lifting capacity (kg) at `ratedCentre` (m forward of the fork heel). */
  double capacity = 2500;
  double ratedCentre = 0.5;
  /** Horizontal offset of vertical fork carriage face (heel) ahead of front axle at zero tilt (m). */
  double heelAhead = 0.47;
  /** Usable horizontal fork tine blade length ahead of the heel (m). */
  double forkLength = 1.15;
  /** Fork tine geometry: half centre-to-centre spacing, tine width, and blade thickness (m). */
  double forkHalfGap = 0.3;
  double forkWidth = 0.12;
  double forkThick = 0.045;
  /** Vertical range of the fork top face above ground: lowered rest (`0.045 m`) to full mast lift (`3.30 m`). */
  double liftMin = 0.045;
  double liftMax = 3.3;
  /** Hydraulic speeds: unloaded lift (m/s), lower (m/s), tilt limits/rate (rad, rad/s), side-shift stroke/rate (m, m/s). */
  double liftSpeed = 0.5;
  double lowerSpeed = 0.55;
  double tiltForward = 6 * (3.141592653589793 / 180);
  double tiltBack = 10 * (3.141592653589793 / 180);
  double tiltRate = 4 * (3.141592653589793 / 180);
  double sideMax = 0.1;
  double sideRate = 0.12;
  /** Speed caps: unladen forward (`5.6 m/s ≈ 20 km/h`), laden forward (`5.0 m/s`), reverse (`5.0 m/s`). */
  double vmax = 5.6;
  double vmaxLaden = 5.0;
  double vReverse = 5.0;
  /** Longitudinal accelerations: drive (`1.6`), service brake (`2.0`), hydrostatic coasting (`0.9`, m/s^2). */
  double accel = 1.6;
  double brake = 2.0;
  double coast = 0.9;
  /** Maximum rear-axle steering lock (`78 deg` in rad) and steering slew rate (rad/s). */
  double maxSteer = 78 * (3.141592653589793 / 180);
  double steerRate = 1.4;
  /** Curve speed control lateral acceleration ceiling (`v_curve = sqrt(curveLateral * L / |tan steer|)`, m/s^2). */
  double curveLateral = 3.0;
  /** Hydraulic relief-valve overload threshold as a multiple of `capacity` (`1.6 * 2500 = 4000 kg`). */
  double relief = 1.6;
  /** Additional lateral stability-triangle lever arm gained once the oscillating rear axle contacts its stops (m). */
  double axleStops = 0.1;
  /** Chassis collision proxy: 3 horizontal circles along local Z (`+` = aft of wheelbase midpoint, m), circle radius (m), canopy height (m). */
  std::array<double, 3> circles = {-0.7, 0.02, 0.7};
  double radius = 0.58;
  double height = 2.2;
  /** Irrecoverable rollover pitch/roll angle thresholds beyond which the forklift tips over and sheds its load (rad). */
  double tipForward = 0.6;
  double tipSide = 0.5;
};
/** Default 2.5 t counterbalance forklift specification. */
inline const ForkliftSpec FORKLIFT{};

/**
 * Shadow `VehicleSpec` exported for game-shell systems (audio, input steering
 * scaling, HUD dimensions); the forklift itself is simulated by `fs::Forklift`,
 * not by `fs::Vehicle`.
 */
extern const VehicleSpec FORKLIFT_SPEC;

// ---------------------------------------------------------------------------- the world

/** A box standing upright, turned about y: its middle, half its sides along its own x and z, its yaw, from y0 to y1. */
struct OBox {
  double x = 0;
  double z = 0;
  double hx = 0;
  double hz = 0;
  double yaw = 0;
  double y0 = 0;
  double y1 = 0;
};

/** Something a pallet can be set down on: its top (an OBox's y1 is ignored), e.g. a rack's beams, a truck's floor. */
struct Shelf : OBox {
  std::string id;
  /** the top a pallet stands on */
  double y = 0;
};

/** What a pallet is: its sides (len along its z, wid along its x), the pallet's height, the goods on it. */
struct PalletDef {
  double len = 0;
  double wid = 0;
  double base = 0;
  double goods = 0;
  /** pallet and goods (kg) */
  double mass = 0;
  /** how the goods look (0 cartons, 1 sacks, 2 drums, 3 a crate) */
  int kind = 0;
};

/** A Euro pallet with goods of this height and mass. */
PalletDef euroPallet(double goods, double mass, int kind = 0);

/** On the forks: its middle this far ahead of the heel and to the right of the forks' middle, turned so much against the forklift. */
struct PalletFork {
  double d = 0;
  double s = 0;
  double yaw = 0;
};

/** A pallet in the world: where its bottom's middle is, its yaw; on the forks: where on them. */
struct Pallet {
  std::string id;
  PalletDef def;
  double x = 0;
  double y = 0;
  double z = 0;
  double yaw = 0;
  std::optional<PalletFork> fork;
  /** what it stands on (a shelf's id, 'ground') */
  std::string on = "ground";
};

/** The mast leans about its foot this high above the ground (just ahead of the front axle). */
inline constexpr double MAST_PIVOT = 0.35;

/** The deck's underside above the pallet's bottom: where the forks lift it. */
inline constexpr double DECK = 0.1;

/** (the pallets are owned by whoever made the world – the place, a test –, pointed to here) */
struct ForkWorld {
  /** the ground's height */
  std::function<double(double, double)> ground;
  std::vector<OBox> obstacles;
  std::vector<Shelf> shelves;
  std::vector<Pallet*> pallets;
};

/** What the operator does: the pedals, the direction (1 forwards, −1 backwards, 0 none), the parking brake, the wheel, the mast's levers (−1 … 1). */
struct ForkCommand {
  double throttle = 0;
  double brake = 0;
  double dir = 0;
  bool hold = false;
  double steer = 0;
  double lift = 0;
  double tilt = 0;
  double shift = 0;
};

/** What happened in a step. */
struct ForkEvents {
  /** ran into something at this speed (m/s; 0: nothing) */
  double hit = 0;
  /** a pallet taken onto the forks (and how far the forks were in, 0 … 1), one set down */
  Pallet* picked = nullptr;
  double pickedDepth = 0;
  Pallet* placed = nullptr;
  /** the relief valve opened: too heavy to lift */
  bool relief = false;
  /** the rear wheels came off the ground / a front wheel lifted sideways */
  bool rearLift = false;
  bool sideLift = false;
  /** it went over now */
  bool tipped = false;
};

// ---------------------------------------------------------------------------- geometry

/** Is the point inside the box (in the plan)? */
bool inBox(const OBox& b, double x, double z, double margin = 0);
/** Does a circle touch the box (in the plan)? */
bool circleBox(const OBox& b, double x, double z, double r);
/** Do two boxes overlap in the plan (separating axes)? */
bool boxBox(const OBox& a, const OBox& b);
/** A pallet as a box (with its goods). */
OBox palletBox(const Pallet& p);

/** The forks' frame: the heel's middle (on the forks' top), forwards and to the right. */
struct ForkFrame {
  double hx = 0;
  double hz = 0;
  double top = 0;
  double fx = 0;
  double fz = 0;
  double rx = 0;
  double rz = 0;
  double tilt = 0;
};

/** How a pallet lies on the forks: square to them, central, at the height of its openings – and how far they are in. */
struct Engagement {
  /** the forks fit into its openings (they may be slid in or out, it may be lifted) */
  bool fits = false;
  /** how far the forks are in, of the pallet's depth along them (0 … 1) */
  double depth = 0;
  /** its middle ahead of the heel, and to the right */
  double along = 0;
  double lateral = 0;
  /** how far it is turned against the forks (rad, the nearer of its two axes) */
  double misalign = 0;
};

/** The forks against a pallet (standing on something, not on the forks). */
Engagement engagement(const ForkFrame& f, const Pallet& p, const ForkliftSpec& spec = FORKLIFT);

/**
 * Evaluates the statutory load-chart capacity (kg) for a load whose centre of
 * gravity sits `centre` metres ahead of the fork heel:
 *   `C(centre) = capacity * (heelAhead + ratedCentre) / (heelAhead + max(ratedCentre, centre))`.
 * Reflects constant maximum load moment about the front axle fulcrum.
 */
double capacityAt(double centre, const ForkliftSpec& spec = FORKLIFT);

/**
 * Instantaneous static and inertial loading inputs for forklift stability checks.
 * Units: `mass` (kg), `ahead` / `height` (m relative to front axle & ground),
 * `decel` (`-aLong`, m/s^2, `+` when braking forward), `lateral` (`aLat`, m/s^2, `+` outward right).
 */
struct Loading {
  double mass = 0;
  double ahead = 0;
  double height = 0;
  double decel = 0;
  double lateral = 0;
};

/**
 * Dimensionless overturning-to-stabilizing moment ratios (`> 1.0` lifts wheels).
 * (Named `ForkStability` to avoid colliding with `fs::Stability` in `sim/crane.h`.)
 */
struct ForkStability {
  /** Forward overturning ratio about the front axle (`M_over / M_hold` at `pitch = 0`). */
  double forward = 0;
  /** Lateral overturning ratio about the 3-point stability triangle edge (`M_over / M_hold` at `roll = 0`). */
  double side = 0;
};

/**
 * Evaluates level-ground (`pitch = 0`, `roll = 0`) overturning-to-restoring
 * moment ratios for loading state `l`. A value `>= 1.0` indicates wheel lift-off.
 */
ForkStability stability(const Loading& l, const ForkliftSpec& spec = FORKLIFT);

// ---------------------------------------------------------------------------- the forklift

/**
 * Stateful counterbalance forklift simulator: chassis motion, hydraulic mast,
 * pallet pickup/placement, collision rollback, and 2-axis tipping dynamics.
 */
class Forklift {
 public:
  /** Immutable machine specification. */
  const ForkliftSpec spec;
  /** World coordinates of the ground point beneath the wheelbase midpoint (m) and heading `yaw` (rad, `+` left). */
  double x = 0;
  double y = 0;
  double z = 0;
  double yaw = 0;
  /** Signed forward drive speed at the front axle (m/s, `+` forward) and rear-wheel steer angle (rad, `+` right turn). */
  double v = 0;
  double steer = 0;
  /** Mast state: fork top elevation above ground `lift` (m), mast tilt `tilt` (rad, `+` tilted back), side-shift `side` (m, `+` right). */
  double lift;
  double tilt = 0;
  double side = 0;
  /**
   * Tipping rotation states (rad, rad/s):
   *  - `pitch` (`>= 0`): forward tip lifting rear wheels about the front axle.
   *  - `roll` (`>= 0`): lateral tip about the stability triangle edge toward `rollSide` (`+1` right, `-1` left).
   */
  double pitch = 0;
  double pitchV = 0;
  double roll = 0;
  double rollV = 0;
  double rollSide = 1;
  /** Terminal tip state: `""` upright, `"forward"`, or `"side"`. */
  std::string tipped;
  /** Instantaneous step accelerations: longitudinal `aLong` (m/s^2, `+` forward) and outward lateral `aLat = omega * v` (m/s^2, `+` right). */
  double aLong = 0;
  double aLat = 0;
  /** Yaw angular rate `(-v * tan(steer)) / wheelbase` (rad/s, `+` turning left). */
  double omega = 0;
  /** Non-owning pointer to the pallet currently carried on the forks (`nullptr` when unladen). */
  Pallet* load = nullptr;
  /** Cumulative wheel rolling arc distances `[front, rear]` (m) for visual wheel spin in `render/forklift.cpp`. */
  std::array<double, 2> rolled = {0, 0};
  /** Event flags generated during the most recent `step()` call. */
  ForkEvents ev;

  explicit Forklift(const ForkliftSpec& spec = FORKLIFT);

  /** Places the forklift stationary at `(x, y, z)` (m) facing `yaw` (rad). */
  void place(double x, double y, double z, double yaw);

  /** Computes the current world-space fork carriage frame `ForkFrame`. */
  ForkFrame forks() const { return forksAt(x, z, yaw, lift, tilt, side); }
  /** Computes the fork carriage frame for an arbitrary candidate pose `(x, z, yaw, lift, tilt, side)`. */
  ForkFrame forksAt(double x, double z, double yaw, double lift, double tilt, double side) const;

  /** Builds the current `Loading` struct (load mass, dynamic CoM lever arms with mast tilt, and step accelerations). */
  Loading loading() const;
  /** Distance from fork heel to carried pallet centre (m), matching the statutory load-chart abscissa (`0` unladen). */
  double loadCentre() const { return load && load->fork ? load->fork->d : 0; }
  /** Evaluates instantaneous static+inertial overturning ratios via `fs::stability(loading(), spec)`. */
  ForkStability stability() const { return fs::stability(loading(), spec); }

  /**
   * Returns the set of obstacle keys (`"o<idx>"`) and pallet IDs currently
   * overlapping the chassis circles, fork tine probes, or carried load OBB.
   * Excludes any pallet whose fork slots satisfy `engagement().fits`.
   */
  std::set<std::string> touching(const ForkWorld& w) const;

  /** Supporting surface returned by `supportOf()` when lowering a pallet. */
  struct Support {
    /** Surface top elevation (m). */
    double y;
    /** Surface identifier (`"ground"` or `Shelf::id`). */
    std::string on;
  };
  /** Finds the highest shelf or terrain surface beneath pallet `p`'s centre not above `p.y + 0.005 m`. */
  Support supportOf(const Pallet& p, const ForkWorld& w) const;

  /**
   * Advances forklift mast hydraulics, pallet placement/pickup, rear-steered
   * driving with curve speed control and collision rollback, and 2-axis tipping
   * dynamics by `dt` seconds. Returns a reference to `ev`.
   */
  const ForkEvents& step(double dt, const ForkCommand& cmd, const ForkWorld& w);

 private:
  /** Updates carried pallet world `(x, y, z, yaw)` from its `PalletFork` offset and frame `f`. */
  void carry(Pallet& p, const ForkFrame& f) const;
  /** Returns true if `touching(w)` contains any contact identifier absent from `before`. */
  bool newContact(const ForkWorld& w, const std::set<std::string>& before) const;
  /** Integrates forward-pitch and lateral-roll tipping equations and detects terminal rollover. */
  void tip(double dt, ForkEvents& ev);
};

}  // namespace fs
