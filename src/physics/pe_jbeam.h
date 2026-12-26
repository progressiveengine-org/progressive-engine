// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3.0.0 (Destruction v2): 3D Mass-Spring JBeam-Lite Structural Chassis Cage.
 *
 * Fits a parametric 44-node, ~150-beam elastoplastic buckling chassis skeleton
 * to any vehicle bounding box:
 *  - Front & rear crash boxes (Pralldaempfer), left/right longitudinal frame rails
 *    (Laengstraeger), front core support / radiator crossmember, front & rear shock/strut
 *    towers, engine/subframe cradle, firewall bulkhead, floorpan sills, A/B/C roof pillars,
 *    roof cant rails & cross-bows, and hood/trunk structural ribs.
 *  - Sub-stepped semi-implicit Euler elastoplastic solver (dt_sub = 1/240 s) with axial
 *    stiffness k, plastic yield F_yield, Euler compression buckling (realistic rail kinks
 *    and upward hood V-tent folding), tensile fracture, and progressive 120-200 ms contact
 *    waves for silky slow-motion (F8 0.10x) crumple animation.
 *  - Computes physical wheel camber/toe/offset, per-corner lamp kill/flicker, panel stress
 *    stages, and radiator core rupture directly from structural node plastic displacements.
 *  - The damage goes where the body was hit: a hit told without its geometry (`ImpactGeometry::Auto`, as the
 *    scenery collider and the traffic tell it) is sorted by the face its contact normal points into – nose,
 *    tail, a flank – and everything else (a corner, a glancing blow, a post from the side or from behind) is a
 *    dent at the contact point along that normal (`LocalContact`).
 *  - The load path: once the crush zone of the nose or the tail has bottomed out, the rest of the push is carried
 *    on into the rails and suspension towers, then the firewall, sills and pillars – a little at town speeds, a
 *    lot on the motorway – and what was bent stays bent after the hit (members and mountings near the damage
 *    give up their elastic strain when the contact ends).
 */
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "engine/math.h"

namespace fs {

/** Impact obstacle geometry class for JBeam structural deformation and crash tests. */
enum class ImpactGeometry : uint8_t {
  Auto = 0,          // inferred from pole/roof/position/normal
  FlatWall = 1,      // full-width rigid barrier (symmetric frontal crush)
  OffsetBarrier = 2, // 40% small-overlap / ODB barrier (asymmetric twist & A-pillar pushback)
  RigidPole = 3,     // narrow 254 mm pole/tree (deep V-wrap & inward-pulled fenders)
  SideTBone = 4,     // broadside intrusion into door / B-pillar / sill
  RearEnd = 5,       // rear-end crush into trunk & rear frame rails
  RolloverRoof = 6,  // rollover asymmetric roof pillar collapse
  VehicleHit = 7,    // vehicle-to-vehicle deformable collision
  LocalContact = 8,  // dent at the contact point along the contact normal (corners, glancing hits, posts from the side or rear)
};

/** One localized impact event in body-local coordinates (+X right, +Y up, -Z forward). */
struct LocalImpact {
  double lx = 0, ly = 0.6, lz = 0;
  double nx = 0, ny = 0, nz = 1;  // inward push direction into the body
  double speed = 0;               // closing impact speed (m/s)
  double impulse = 0;             // impulse magnitude (N*s)
  bool pole = false;              // narrow rigid pole concentrates crush deeply
  bool roof = false;              // rollover / roof contact
  ImpactGeometry geometry = ImpactGeometry::Auto;
  double contactWidth = 0.0;      // >0: half-width / radius of barrier contact region (m)
  double durationSec = 0.0;       // >0: explicit progressive crumple duration (default 0.12..0.20 s)
};

/** Structural node indices of the 44-node JBeam chassis cage. */
enum JBeamNodeId : int {
  // Station 0: Front bumper & crash boxes
  JB_F_BUMP_L = 0,
  JB_F_BUMP_CL = 1,
  JB_F_BUMP_C = 2,
  JB_F_BUMP_CR = 3,
  JB_F_BUMP_R = 4,
  // Station 1: Front core support / radiator crossmember & upper nose
  JB_F_CORE_L = 5,
  JB_F_CORE_C = 6,
  JB_F_CORE_R = 7,
  // Station 2: Front longitudinal frame rails, engine cradle, shock towers, hood mid rib
  JB_F_RAIL_L = 8,
  JB_F_ENG_C = 9,
  JB_F_RAIL_R = 10,
  JB_F_STRUT_L = 11,
  JB_HOOD_MID = 12,
  JB_F_STRUT_R = 13,
  // Station 3: Firewall bulkhead, A-pillar cowls, front floorpan sills
  JB_FW_SILL_L = 14,
  JB_FW_TUNNEL = 15,
  JB_FW_SILL_R = 16,
  JB_COWL_L = 17,
  JB_COWL_C = 18,
  JB_COWL_R = 19,
  // Station 4: B-pillar / mid-cabin floorpan sills & beltline
  JB_MID_SILL_L = 20,
  JB_MID_FLOOR_C = 21,
  JB_MID_SILL_R = 22,
  JB_MID_BELT_L = 23,
  JB_MID_BELT_R = 24,
  // Station 5: Rear longitudinal rails, rear shock towers, C-pillar base
  JB_R_RAIL_L = 25,
  JB_R_FLOOR_C = 26,
  JB_R_RAIL_R = 27,
  JB_R_STRUT_L = 28,
  JB_R_DECK_C = 29,
  JB_R_STRUT_R = 30,
  // Station 6: Rear bumper & trunk deck
  JB_R_BUMP_L = 31,
  JB_R_BUMP_C = 32,
  JB_R_BUMP_R = 33,
  JB_TRUNK_L = 34,
  JB_TRUNK_C = 35,
  JB_TRUNK_R = 36,
  // Roof structure: A/B/C pillars, cant rails & cross-bows
  JB_ROOF_A_L = 37,
  JB_ROOF_A_C = 38,
  JB_ROOF_A_R = 39,
  JB_ROOF_B_L = 40,
  JB_ROOF_B_R = 41,
  JB_ROOF_C_L = 42,
  JB_ROOF_C_R = 43,

  JB_NODE_COUNT = 44,
};

/** Structural zone classification for cage nodes (used for panel skinning affinity). */
enum class JBeamZone : uint8_t {
  FrontBumper = 0,
  FrontStructure = 1,
  Hood = 2,
  Cabin = 3,
  Roof = 4,
  RearStructure = 5,
  RearBumper = 6,
};

struct JBeamNode {
  Vector3 restPos;
  Vector3 anchorPos;     // grounding rest anchor (yields plastically during hyper-velocity cell collapse)
  Vector3 pos;
  Vector3 vel;
  Vector3 force;
  double mass = 20.0;
  double invMass = 0.05;
  double anchorK = 0.0;  // grounding spring to anchorPos for safety-cell core frame
  double strain = 0.0;   // accumulated local plastic strain (0..1+)
  JBeamZone zone = JBeamZone::Cabin;
};

struct JBeamBeam {
  int a = 0;
  int b = 0;
  double restLen = 0.5;
  double curRestLen = 0.5;
  double stiffness = 18000.0;
  double damping = 280.0;
  double yieldForce = 900.0;
  double buckleForce = 1200.0;
  double minRestRatio = 0.40;
  double maxRestRatio = 1.25;
  double fractureStrain = 0.55;
  double plasticStrain = 0.0;
  Vector3 buckleDir{0, 1, 0};  // preferred transverse Euler buckling direction
  double buckleScale = 0.0;    // 0 = no transverse kink, >0 = kink strength
  bool buckled = false;
  bool broken = false;
};

/** Active progressive collision intrusion wave (advances smoothly over 120..200 ms). */
struct ActiveImpactWave {
  ImpactGeometry geometry = ImpactGeometry::FlatWall;
  LocalImpact impact;
  Vector3 inwardDir{0, 0, 1};
  double duration = 0.15;
  double elapsed = 0.0;
  double maxDepth = 0.45;
  double contactHalfW = 0.90;
  double prevProg = 0.0;
  double sideSign = -1.0;  // -1 left, +1 right (for offset/side/rollover)
  double hyperLevel = 0.0; // 0 for <=100 km/h, smoothly ramps 0..1 across 100..300 km/h
  bool active = true;
};

/** Individual corner electrical lamp state derived from corner JBeam nodes. */
enum class LampDamageState : uint8_t {
  Intact = 0,
  Flickering = 1,
  Killed = 2,
};

/** Derived mechanical, suspension, electrical & cooling cascade metrics from JBeam state. */
struct JBeamCascade {
  // Per-wheel (0=FL, 1=FR, 2=RL, 3=RR) suspension bend & damage from strut/rail nodes
  std::array<double, 4> wheelCamberRad{0, 0, 0, 0};
  std::array<double, 4> wheelToeRad{0, 0, 0, 0};
  std::array<double, 4> wheelOffsetY{0, 0, 0, 0};
  std::array<double, 4> wheelDamage{0, 0, 0, 0};
  std::array<bool, 4> wheelSheared{false, false, false, false};

  // Per-corner (0=FL, 1=FR, 2=RL, 3=RR) lamp damage & electrical status
  std::array<double, 4> lampDamage{0, 0, 0, 0};
  std::array<LampDamageState, 4> lampState{LampDamageState::Intact, LampDamageState::Intact,
                                           LampDamageState::Intact, LampDamageState::Intact};
  std::array<double, 4> lampIntensity{1.0, 1.0, 1.0, 1.0};

  // Cooling / fluid rupture driven directly by front core support & engine cradle crush
  double radiatorDamage = 0.0;   // 0..1
  double oilPanDamage = 0.0;     // 0..1
  bool radiatorRuptured = false; // triggers immediate pressurized steam plume + coolant puddle
  bool oilPanRuptured = false;   // triggers oil puddle/trail

  // Structural telemetry
  double maxNodeDisp = 0.0;
  double totalNodeDisp = 0.0;
  double maxCrushCm = 0.0;
  double hoodTentLift = 0.0;     // upward Y displacement of JB_HOOD_MID
  int buckledBeams = 0;
  int brokenBeams = 0;
};

class JBeamChassis {
 public:
  static constexpr double SUB_DT = 1.0 / 240.0;

  JBeamChassis();

  /** Fit the 44-node, ~141-beam structural cage to exact vehicle local bounds and mass class. */
  void initBounds(double xMin, double xMax, double yMin, double yMax, double zFront, double zRear,
                  double massKg = 1520.0);

  /** Convenience overload from vehicle L/W/H and mass centered at origin. */
  void initDimensions(double length, double width, double height, double massKg = 1520.0);

  /** Restore every node, beam, velocity, active wave, and cascade state to exact factory rest. */
  void reset();

  /**
   * Inject a localized impact as a progressive 120-200 ms elastic-plastic crumple wave (zero 1-frame snap).
   * `imp.lx/lz` is the contact on the body, `imp.nx/nz` the way it is pushed in (both in the vehicle's frame).
   */
  void injectImpact(const LocalImpact& imp);

  /** Advance the sub-stepped (1/240 s) elastoplastic buckling solver by `dt` seconds. Returns true if nodes moved. */
  bool step(double dt, double nowSec = 0.0);

  /** True if any wave is still active or nodes are still settling. */
  bool isActive() const { return !waves_.empty() || !sleeping_; }

  /** True if any mesh skinning update is needed since last `clearDirty()`. */
  bool dirty() const { return dirty_; }
  void clearDirty() { dirty_ = false; }

  const std::array<JBeamNode, JB_NODE_COUNT>& nodes() const { return nodes_; }
  const std::vector<JBeamBeam>& beams() const { return beams_; }
  const std::vector<ActiveImpactWave>& activeWaves() const { return waves_; }
  const JBeamCascade& cascade() const { return cascade_; }
  double peakHyperLevel() const { return peakHyperLevel_; }

  /** Helper: current displacement vector `pos - restPos` of node `id`. */
  Vector3 nodeDisplacement(int id) const;

  /** Helper: signed inward crush depth of node `id` along a given unit direction. */
  double nodeCrushAlong(int id, const Vector3& inwardDir) const;

  /** Bounds fitted to this chassis. */
  double xMin() const { return xMin_; }
  double xMax() const { return xMax_; }
  double yMin() const { return yMin_; }
  double yMax() const { return yMax_; }
  double zFront() const { return zFront_; }
  double zRear() const { return zRear_; }
  double length() const { return zRear_ - zFront_; }
  double width() const { return xMax_ - xMin_; }
  double height() const { return yMax_ - yMin_; }
  double vehicleMassKg() const { return vehicleMassKg_; }
  double stiffnessScale() const { return stiffScale_; }
  bool cabOver() const { return cabOver_; }

  /**
   * Optional rigid-pole geometry query so vertex skinning can wrap smoothly around a narrow
   * pole cylinder without clipping through the pole center.
   */
  struct PoleEnvelope {
    bool active = false;
    double x = 0.0;
    double z = 0.0;       // current deepest pole center Z
    double radius = 0.14;
    double depth = 0.0;
  };
  const PoleEnvelope& poleEnvelope() const { return poleEnv_; }

 private:
  void addBeam(int a, int b, double stiffness, double yieldStrain, double buckleStrain, double minRestRatio,
               const Vector3& buckleDir = Vector3(0, 1, 0), double buckleScale = 0.0, double fractureStrain = 0.55);
  ImpactGeometry resolveGeometry(const LocalImpact& imp) const;
  void applyWaveConstraint(ActiveImpactWave& wave, double subDt);
  void updateCascade(double nowSec);

  double xMin_ = -0.88, xMax_ = 0.88;
  double yMin_ = 0.0, yMax_ = 1.46;
  double zFront_ = -2.34, zRear_ = 2.34;
  double vehicleMassKg_ = 1520.0;
  double massScale_ = 1.0;
  double stiffScale_ = 1.0;
  bool cabOver_ = false;

  std::array<JBeamNode, JB_NODE_COUNT> nodes_{};
  std::vector<JBeamBeam> beams_;
  std::vector<ActiveImpactWave> waves_;
  JBeamCascade cascade_;
  PoleEnvelope poleEnv_;

  double subAcc_ = 0.0;
  double settleTimer_ = 0.0;
  double peakHyperLevel_ = 0.0;
  bool sleeping_ = true;
  bool dirty_ = false;
};

}  // namespace fs
