// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (paddler.js, launch.js, instruments.js, kayak.js, chine.js, propeller-air.js)
/**
 * @file sierra_boats.h
 * Exact procedural C++ port of Sierra Water's boats, real multi-probe hydrodynamic
 * buoyancy/planing/banking physics, analytical 2-bone arm IK, GPU chine spray sheets,
 * and 3-blade helical underwater propeller bubble plume.
 *
 * Includes:
 *  - `HullSpring`: exact analytical damped-harmonic-oscillator ramp integrator (`kayak.js`).
 *  - `solveTwoBoneIK`: exact sphere-sphere intersection 2-bone arm IK solver (`paddler.js` / `launch.js`)
 *    guaranteeing sub-millimeter wrist/hand attachment on both the rotating helm wheel and
 *    the double-bladed kayak paddle shaft.
 *  - `LaunchSim`: exact 4.1 m `ALPINE` cedar/mahogany runabout with book-matched wood planking,
 *    4 mm ivory caulking inlays, curved wraparound tinted windshield + wiper, chrome fittings &
 *    `ALPINE` transom badge, pleated tan leather bench, illuminated marine gauges + wristwatch,
 *    inclined direct-drive bronze propeller & spade rudder, 2-bone IK skipper, `ChineSprayMesh`,
 *    and `PropellerPlumeMesh`.
 *  - `KayakSim`: exact 2.76 m orange `Sierra 2.76` touring/creek kayak with articulated paddler
 *    (gold river helmet, polarized eyewear, teal dry top, red sculpted PFD, ripstop 2-bone IK
 *    sleeves, feathered carbon-weave paddle with gloved hands), authentic calm touring cadence
 *    (~0.48 Hz = ~1 dip/sec), stroke-driven thrust surges, and exact blade-water contact outputs.
 *  - `SailboatSim`: companion classic lake sailing yacht riding the same 7-probe `HullSpring` waves.
 */
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"

namespace fs::sierra::boats {

/** Surface elevation probe callback: world (x, z, leadSeconds) -> world Y water surface (m). */
using SurfaceSampler = std::function<double(double x, double z, double leadSeconds)>;

/** Water current & depth probe callback: world (x, z) -> (vx, vz, depthM). */
struct FlowSample {
  double vx = 0.0;
  double vz = 0.0;
  double depth = 3.0;
};
using FlowSampler = std::function<FlowSample(double x, double z)>;

// ---------------------------------------------------------------------------
// Analytical Damped Harmonic Oscillator (`hullMotion` in kayak.js)
// ---------------------------------------------------------------------------

/**
 * Exact integrator for `y'' + 2 d y' + w^2 (y - target) = 0` assuming `target`
 * moves linearly over `dt` (matches `hullMotion(w, d)` in `kayak.js:47-61`).
 */
class HullSpring {
 public:
  HullSpring(double omega, double damping);
  void reset(double value = 0.0);
  double step(double position, double target, double dt);
  double velocity() const { return velocity_; }

 private:
  double k_ = 1.0;
  double d_ = 1.0;
  double f_ = 1.0;
  double previous_ = 0.0;
  double velocity_ = 0.0;
  bool initialized_ = false;
};

// ---------------------------------------------------------------------------
// Analytical 2-Bone Arm IK (`arm` in paddler.js & `skipper` in launch.js)
// ---------------------------------------------------------------------------

struct TwoBoneIKResult {
  Vector3 shoulder;
  Vector3 elbow;
  Vector3 hand;
  Quaternion upperQuat;
  Quaternion lowerQuat;
  double gripError = 0.0;  // Euclidean distance |actualHandEnd - targetHand| (m)
};

/**
 * Solve exact 2-bone arm IK from `shoulderIn` to `targetHand` with segment lengths
 * `upperLen`, `lowerLen`, bend preference vector `bendPref`, handedness `side` (+1 left / -1 right),
 * and optional scapular protraction slide (`paddler.js:551`).
 */
TwoBoneIKResult solveTwoBoneIK(const Vector3& shoulderIn, const Vector3& targetHand,
                               double upperLen, double lowerLen, const Vector3& bendPref,
                               double side, bool withScapularSlide = false);

// ---------------------------------------------------------------------------
// Shared Wake-Solver Coupling State (feeds `SierraWaterGPU::WakeSolver`)
// ---------------------------------------------------------------------------

struct WakeCraftState {
  bool active = false;
  bool motor = false;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;         // radians, +Z bow in local frame (forward = (sin(yaw), cos(yaw)))
  double pitch = 0.0;       // radians, rotation.x
  double roll = 0.0;        // radians, rotation.z
  double speed = 0.0;       // m/s
  double throttle = 0.0;    // 0..1
  double turnRate = 0.0;    // rad/s
  double planingLift = 0.0; // m above static buoyancy
  double elapsed = 0.0;     // s
  // Kayak paddle blade contact in world space:
  double bladeX = 0.0;
  double bladeY = 0.0;
  double bladeZ = 0.0;
  int bladeSide = 1;        // +1 or -1
  double bladeWet = 0.0;    // 0..1 immersion
  double propellerPhase = 0.0;
};

// ---------------------------------------------------------------------------
// Waypoint Autopilot Path (`setWaypoints` -> physical helm & throttle)
// ---------------------------------------------------------------------------

struct Waypoint {
  double x = 0.0;
  double z = 0.0;
  double targetSpeed = 6.0;  // m/s
};

// ---------------------------------------------------------------------------
// Chine Spray Sheet Mesh (exact port of `chine.js`)
// ---------------------------------------------------------------------------

class ChineSprayMesh {
 public:
  explicit ChineSprayMesh(const UniformPtr& sunDir, const TexturePtr& surfAtlas, const TexturePtr& foamAtlas);
  std::shared_ptr<Mesh> mesh;

  void reset();
  void update(const WakeCraftState& craft, double waterY, const SurfaceSampler& surface,
              const FlowSampler& flow, double warm = 0.0, double storm = 0.0, bool visible = true);

 private:
  static constexpr int kHz = 60;
  static constexpr int kRows = 30;
  static constexpr int kCols = 23;
  static constexpr int kSideRows = 16;  // ceil(60 * 0.94 / 4.1) + 2

  UniformPtr uContact_, uDrive_, uWater_, uStarboardLine_, uPortLine_, uTrim_;
  UniformPtr uAtlas_, uDensity_, uClock_, uClimate_, uSunDir_;

  std::array<double, 26> now_{};
  std::array<double, 26> prior_{};
  int latest_ = -1;
  double previous_ = -1.0;
  double previousHullY_ = 0.0;

  void writeRow(int i, double t, double f, double back = 0.0);
  double sampleStation(double side, double along, double beam, const SurfaceSampler& surface) const;
  void updateContactLine(double side, int k, bool fresh, double dt, const SurfaceSampler& surface);
};

// ---------------------------------------------------------------------------
// Underwater 3-Blade Helical Propeller Bubble Plume (exact port of `propeller-air.js`)
// ---------------------------------------------------------------------------

class PropellerPlumeMesh {
 public:
  explicit PropellerPlumeMesh(const UniformPtr& sunDir);
  std::shared_ptr<Group> group;

  void reset();
  void update(const WakeCraftState& craft, const Quaternion& boatQuat, const Vector3& boatPos,
              double waterY, const FlowSampler& flow, int viewportHeight,
              double light = 1.0, bool showUnderwater = false);

 private:
  static constexpr int kHz = 32;
  static constexpr int kSections = 72;
  static constexpr int kCount = 172;
  static constexpr int kStride = 16;

  std::shared_ptr<Points> points_;
  GeometryPtr geo_;
  AttrPtr originAttr_, travelAttr_, jetAttr_, waterAttr_;
  UniformPtr uClock_, uViewportH_, uLight_, uCoverage_, uSunDir_;

  Vector3 lastHub_{0.0, 0.0, 0.0};
  Vector3 velocity_{0.0, 0.0, 0.0};
  double previous_ = -1.0;
  double lastYaw_ = 0.0;
  double lastAir_ = -10.0;
};

// ---------------------------------------------------------------------------
// ALPINE 4.1 m Cedar/Mahogany Runabout (`launch.js` + `instruments.js` + `kayak.js`)
// ---------------------------------------------------------------------------

class LaunchSim {
 public:
  LaunchSim(const UniformPtr& sunDir, const TexturePtr& surfAtlas = nullptr,
            const TexturePtr& foamAtlas = nullptr);

  /** Root scene group (position/rotation driven in world space; +Z is bow). */
  std::shared_ptr<Group> boat;
  /** World-space auxiliary effects group (add to scene root alongside `boat`). */
  std::shared_ptr<Group> fxGroup;

  /** Bind live planar scenery reflection texture + projection matrix for clearcoat, chrome & glass. */
  void setReflection(const TexturePtr& reflTex, const Matrix4& reflVP, bool ready);

  /** Place boat at world (x, z, yawRad, speedMps) and reset springs & spray history. */
  void reset(double x, double z, double yawRad, double speedMps = 6.0, double waterY = 136.63);

  /** Configure closed-loop waypoint autopilot (physical helm/throttle follower). */
  void setWaypoints(std::vector<Waypoint> waypoints, bool loop = true);

  /** Set manual helm/throttle commands (used when waypoints are empty). */
  void setControls(double steer, double throttleTarget);

  /**
   * Advance real hydrodynamic physics (`motorLake` + 7-probe `HullSpring` buoyancy +
   * planing lift + turn banking + 2-bone IK skipper + gauges + propeller + chine spray + bubble plume).
   */
  void step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow,
            int viewportHeight = 1080, double warm = 0.0, double storm = 0.0,
            bool underwaterCamera = false);

  const WakeCraftState& wakeState() const { return state_; }
  /** Latest measured 2-bone arm IK wrist-to-helm error (m) for both arms (for tests/QA). */
  double maxHandIkError() const { return maxHandIkError_; }
  Vector3 skipperHeadWorld() const;
  Vector3 propellerHubWorld() const;

 private:
  struct ArmRig {
    std::shared_ptr<Mesh> upper;
    std::shared_ptr<Mesh> lower;
    std::shared_ptr<Mesh> hand;  // attached to wheel_
    Vector3 wristLocal;          // wrist target in wheel_ local frame
    double side = 1.0;
  };

  struct InstrumentHand {
    int start = 0;
    std::array<double, 5> dial{};
    double sinTilt = 0.0;
    double cosTilt = 1.0;
  };

  MaterialPtr varnishMat_;
  MaterialPtr glassMat_;
  UniformPtr uSunDir_;
  UniformPtr uSkipperHead_;
  UniformPtr uReflMap_;
  UniformPtr uReflVP_;
  UniformPtr uReflReady_;
  UniformPtr uLakeState_;

  std::shared_ptr<Mesh> prop_;
  std::shared_ptr<Mesh> rudder_;
  std::shared_ptr<Mesh> wheel_;
  std::shared_ptr<Mesh> torso_;
  std::shared_ptr<Mesh> head_;
  std::array<ArmRig, 2> arms_{};

  // Dynamic marine gauges + skipper wristwatch (instruments.js)
  std::shared_ptr<Mesh> instrumentsMesh_;
  std::vector<float> instBasePos_;
  std::vector<InstrumentHand> instHands_;
  int watchVertStart_ = 0;

  std::unique_ptr<ChineSprayMesh> chine_;
  std::unique_ptr<PropellerPlumeMesh> plume_;

  HullSpring heaveSpring_{9.5, 6.7};
  HullSpring pitchSpring_{9.1, 6.4};
  HullSpring rollSpring_{7.25, 5.45};

  std::vector<Waypoint> waypoints_;
  bool loopWaypoints_ = true;
  size_t wpIndex_ = 0;
  double manualSteer_ = 0.0;
  double manualThrottle_ = 0.55;

  double x_ = 0.0, z_ = 0.0;
  double yaw_ = 0.0, speed_ = 6.0, throttle_ = 0.52;
  double steer_ = 0.0, turn_ = 0.0;
  double heave_ = 0.0;
  double elapsed_ = 0.0;
  double propAngle_ = 0.0;
  double maxHandIkError_ = 0.0;
  WakeCraftState state_{};

  void buildGeometry();
  void buildInstruments();
  void animateRig(double dt);
};

// ---------------------------------------------------------------------------
// Sierra 2.76 Orange Kayak + Articulated 2-Bone IK Paddler (`paddler.js` + `kayak.js`)
// ---------------------------------------------------------------------------

class KayakSim {
 public:
  explicit KayakSim(const UniformPtr& sunDir);

  /** Root scene group (+Z is bow). */
  std::shared_ptr<Group> boat;

  void reset(double x, double z, double yawRad, double speedMps = 2.6, double waterY = 136.63);
  void setWaypoints(std::vector<Waypoint> waypoints, bool loop = true);
  void setControls(double steer, double effort);  // effort in [-1, 1], 0 = calm lake cruise

  /**
   * Advance real kayak hydrodynamics (`paddleLake` + stroke surge + 7-probe `HullSpring` buoyancy +
   * authentic ~0.48 Hz lake touring cadence + exact 2-bone arm IK + blade-water intersection).
   */
  void step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow);

  const WakeCraftState& wakeState() const { return state_; }
  /** Current full-cycle stroke cadence in Hz (1 full L+R cycle/s; ~0.46–0.52 Hz cruising). */
  double strokeCadenceHz() const { return cadenceHz_; }
  /** Latest measured 2-bone arm IK wrist-to-shaft-grip error (m) across both arms. */
  double maxHandIkError() const { return maxHandIkError_; }
  double strokePhase() const { return phase_; }

 private:
  struct ArmRig {
    std::shared_ptr<Mesh> upper;
    std::shared_ptr<Mesh> fore;
    double side = 1.0;
  };

  MaterialPtr mat_;
  UniformPtr uSunDir_;
  std::shared_ptr<Mesh> body_;
  std::shared_ptr<Mesh> head_;
  std::shared_ptr<Mesh> paddle_;
  std::array<ArmRig, 2> arms_{};

  HullSpring heaveSpring_{11.7, 8.35};
  HullSpring pitchSpring_{10.6, 7.6};
  HullSpring rollSpring_{10.25, 7.3};

  std::vector<Waypoint> waypoints_;
  bool loopWaypoints_ = true;
  size_t wpIndex_ = 0;
  double manualSteer_ = 0.0;
  double manualEffort_ = 0.0;

  double x_ = 0.0, z_ = 0.0;
  double yaw_ = 0.0, speed_ = 2.6, steer_ = 0.0, turn_ = 0.0;
  double heave_ = 0.0, phase_ = 0.83, elapsed_ = 0.0;
  double cadenceHz_ = 0.48;
  double maxHandIkError_ = 0.0;
  WakeCraftState state_{};

  void buildGeometry();
  void animatePaddler(double dt, const SurfaceSampler& surface);
};

// ---------------------------------------------------------------------------
// Classic Companion Sailing Yacht (7-Probe Hydrodynamic Buoyancy + Windward Heel)
// ---------------------------------------------------------------------------

class SailboatSim {
 public:
  explicit SailboatSim(const UniformPtr& sunDir, uint32_t hullHex = 0xf2f0ea, uint32_t stripeHex = 0x1d3f5e);

  std::shared_ptr<Group> boat;

  void reset(double x, double z, double yawRad, double speedMps = 2.2, double waterY = 136.63);
  void setWaypoints(std::vector<Waypoint> waypoints, bool loop = true);
  void step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow,
            double windForce = 0.75, double windDirX = 0.72, double windDirZ = -0.69);

  const WakeCraftState& wakeState() const { return state_; }

 private:
  std::shared_ptr<Group> boomGroup_;
  std::shared_ptr<Mesh> rudder_;
  HullSpring heaveSpring_{5.6, 4.1};
  HullSpring pitchSpring_{5.2, 3.8};
  HullSpring rollSpring_{4.6, 3.3};

  std::vector<Waypoint> waypoints_;
  bool loopWaypoints_ = true;
  size_t wpIndex_ = 0;

  double x_ = 0.0, z_ = 0.0, yaw_ = 0.0, speed_ = 2.2, turn_ = 0.0, heave_ = 0.0, elapsed_ = 0.0;
  WakeCraftState state_{};
};

}  // namespace fs::sierra::boats
