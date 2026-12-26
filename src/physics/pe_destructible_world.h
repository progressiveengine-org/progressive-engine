// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine 0.3.0 Candidate -- Unified Destructible World 3D Subsystem (`pe_destructible_world`).
 *
 * Zero-external-dependency C++26 structural destruction kernel designed to drop 1:1 into
 * `progressive-engine/src/physics/` and plug directly into DriveSim 3.2.0 (`SceneryCollider` + `JBeam`).
 *
 * Key Engine 0.3.0 Capabilities:
 *  - ONE unified elastoplastic tubular/beam/hinge/anchor/roof/glass physics solver for ALL urban &
 *    roadside infrastructure: StVO road signs, traffic lights (Ampel), streetlamps, ZOB Baunatal
 *    Umlaufsperre railings, bike racks, DB703 bus/tram shelter canopies + ESG tempered glass,
 *    DIN EN 1317 W-beam highway guardrails, steel bollards, and auto-classified GLB blueprints.
 *  - Spatial Hash Grid (4 m cells) + Map Tile Streaming (`tile_key`, `removeTile`) + Auto-Sleep /
 *    Auto-Wake state machine (`SleepingIntact` -> `AwakeSimulating` -> `SleepingDamaged`) so 10,000+
 *    intact roadside props across an open world consume 0.00 ms CPU until approached by a vehicle.
 *  - Exact DriveSim 3.2.0 2-way contact contract: outputs `DestructibleContactHit` (1:1 layout with
 *    DriveSim `CollisionHit` for localized 44-node JBeam soft-body chassis dents), exact Newton-3rd-law
 *    vehicle recoil `(dvx, dvz, d_omega_y, pitch, roll)`, and spatial `DestructibleAudioEvent` triggers.
 */
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace pe::physics {

enum class DestructibleKind : std::uint8_t {
  StvoRoadSign = 0,         // 54 mm galvanized sign pole + breakaway/cast base + reflective StVO plate
  TrafficLightAmpel = 1,    // 114 mm tall steel mast + cantilever signal arm + 3-aspect lamp head
  StreetLampLaterne = 2,    // 108 mm tapered lighting column + luminaire arm
  ZobUmlaufsperre = 3,      // Multi-bay staggered RAL 3020/9016 tubular steel pedestrian chicane
  BikeRackHoop = 4,         // 48 mm galvanized U-hoop Fahrradstaender
  ZobCanopyShelter = 5,     // Twin DB703 S355J2H structural columns + coupled roof + (H) sign + ESG glass
  WBeamGuardrail = 6,       // DIN EN 1317 corrugated W-beam tension ribbon on Sigma-100 posts
  SteelBollard = 7,         // 90 mm red/white pedestrian barrier bollard
  GenericGlbProp = 8,       // Auto-classified from arbitrary GLB bounding box + material tags
  RoadsideTree = 9,         // Mature deciduous boulevard tree: flexible trunk whip + falling leafy branches & bark!
};

enum class AnchorType : std::uint8_t {
  BreakawaySlipBase = 0,    // Low-energy shear base (StVO comfort breakaway: smooth drive-through!)
  CastInConcrete = 1,       // Deep embedded sleeve: concrete spalls + ductile ground-level kink hinge
  BoltedFlange4xM12 = 2,    // 4x M12 anchor bolts: clean bolt shear & flying post under moderate impact
  SoilDrivenPost = 3,       // Highway guardrail Sigma-100 post driven into verge soil (progressive yield)
};

enum class ObjectSleepState : std::uint8_t {
  SleepingIntact = 0,       // 0.00 ms CPU -- intact in spatial hash grid
  AwakeSimulating = 1,      // Active sub-stepped 3D elastoplastic simulation
  SleepingDamaged = 2,      // Permanently bent/broken wreckage at rest (0.00 ms CPU)
};

enum class AudioEventKind : std::uint8_t {
  MetalClang = 0,
  SignBreakaway = 1,
  WeldSnap = 2,
  ConcreteSpall = 3,
  GlassShatter = 4,
  CanopyCollapse = 5,
  GuardrailScrape = 6,
  WoodCrackBranchDrop = 7,
  WindshieldSpiderweb = 8,
};

enum class SignPlateStyle : std::uint8_t {
  None = 0,
  YieldTriangle205 = 1,     // StVO 205 Vorfahrt gewaehren (inverted red/white triangle)
  SpeedCircle274 = 2,       // StVO 274 Tempo 50 (red/white circular plate)
  CrossingBlue350 = 3,      // StVO 350 Royal-blue pedestrian crossing sign
  TrafficLightHead = 4,     // 3-aspect vertical Ampel signal box (red/amber/green)
  StreetLampHead = 5,       // Luminaire arm & LED lamp head
  TreeCanopyCrown = 6,      // Deciduous boulevard tree leafy crown riding & whipping on trunk top!
};

/// Input vehicle rigid-body state passed each frame by DriveSim / Progressive Engine.
struct VehicleRigidState {
  int vehicle_id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vz = 0.0;
  double heading_rad = 0.0;   // Forward direction in XZ = (cos(h), sin(h))
  double omega_y = 0.0;
  double mass_kg = 1550.0;
  double iyaw_kgm2 = 2850.0;
  double half_w = 0.94;
  double half_l = 2.35;
  double height = 1.62;
  bool is_bus = false;
};

/// 1:1 DriveSim CollisionHit-compatible contact record for localized 44-node JBeam chassis damage!
struct DestructibleContactHit {
  int vehicle_id = 0;
  int object_id = -1;
  DestructibleKind kind = DestructibleKind::StvoRoadSign;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double nx = 0.0, ny = 0.0, nz = 0.0;  // Contact normal pointing into the vehicle
  double local_x = 0.0, local_y = 0.0, local_z = 0.0;  // Vehicle GLB local space (front = -Z)
  double speed_m_s = 0.0;
  double impulse_ns = 0.0;
  double dent_depth_m = 0.0;
  bool pole = true;
  bool heavy_structure = false;
};

/// 2-way Newton's 3rd law impulse feedback returned to DriveSim's vehicle dynamics loop.
struct VehicleImpactFeedback {
  int vehicle_id = 0;
  double dvx = 0.0, dvz = 0.0;
  double d_omega_y = 0.0;
  double pitch_kick = 0.0;
  double roll_kick = 0.0;
  double peak_force_kn = 0.0;
  int hit_count = 0;
};

/// Spatial audio cue emitted by the physics kernel for Progressive Engine's 3D audio mixer.
struct DestructibleAudioEvent {
  AudioEventKind kind = AudioEventKind::MetalClang;
  int object_id = -1;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double intensity_01 = 0.5;
};

struct DestructibleNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double inv_mass = 1.0;
  int object_id = -1;
  bool is_anchor = false;
  bool anchor_broken = false;
  bool is_heavy_column = false;
  double concrete_spall_01 = 0.0;
  double plastic_kink_01 = 0.0;
  double paint_scrape_01 = 0.0;
};

struct DestructibleBeam3D {
  int a = 0, b = 0;
  int object_id = -1;
  double rest_len_m = 0.40;
  double cur_rest_len_m = 0.40;
  double radius_m = 0.030;
  double width_scale = 1.0;    // >1 for flat W-beam guardrail ribbon or square DB703 column
  double depth_scale = 1.0;
  double ovalization_01 = 0.0;
  double paint_scrape_01 = 0.0;
  std::uint32_t color_hex = 0x94a3b8u;
  bool is_post = false;
  bool is_box_profile = false; // True for DB703 H-columns & W-beam flat steel ribbons
  bool is_heavy_column = false;
  bool is_weld_end = false;
  bool broken = false;
};

struct DestructibleHinge3D {
  int prev = 0, mid = 0, next = 0;
  int object_id = -1;
  double rest_cos = 1.0;
  double yield_angle_rad = 0.035;
  double tear_angle_rad = 1.60;
  double plastic_angle_rad = 0.0;
  double moment_capacity_nm = 2600.0;
  bool is_weld_tjoint = false;
  bool broken = false;
};

/// Attached rigid plate, signal head, or coupled canopy roof riding on structural nodes.
struct DestructibleAttachment3D {
  int object_id = -1;
  SignPlateStyle style = SignPlateStyle::None;
  int node_top = -1;
  int node_prev = -1;
  int canopy_p0_top = -1;
  int canopy_p1_top = -1;
  double span_m = 5.50;
  double rest_top_y = 3.68;
  double x = 0.0, y = 0.0, z = 0.0;
  double dir_x = 0.0, dir_y = 1.0, dir_z = 0.0;
  double yaw_rad = 0.0;
  double pitch_rad = 0.0;
  double roll_rad = 0.0;
  bool is_canopy_roof = false;
  bool has_glass_pane = false;
  bool glass_shattered = false;
  double glass_cx = 0.0, glass_cy = 0.0, glass_cz = 0.0;
  double glass_w = 2.0, glass_h = 2.2;
  bool detached = false;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  int branches_remaining = 0;   // For TreeCanopyCrown: drops 3-6 leafy branches on trunk shock!
  double crown_radius_m = 1.65;
};

/// Rigid tumbling 3D leafy tree branch snapped from canopy crown by vehicle-trunk impact shockwave!
struct FallingBranch3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double length_m = 1.15;
  double radius_m = 0.042;
  double leaf_radius_m = 0.44;
  bool active = false;
};

struct DestructibleDebris3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.05, sy = 0.04, sz = 0.05;
  std::uint32_t color_hex = 0x9ca3afu;
  int kind = 0;  // 0=concrete_spall, 1=anchor_bolt, 2=glass_shard, 3=paint_chip
  bool active = false;
};

struct DestructibleSpark3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double age_s = 0.0, max_age_s = 0.42;
  bool active = false;
};

/// Single streamable destructible object in the Progressive Engine 0.3.0 spatial world.
struct DestructibleObject3D {
  int id = 0;
  std::uint64_t user_tag = 0;  // Caller-owned opaque tag (e.g. DriveSim PropRenderer/SignRenderer instance key)
  std::string tile_key;
  DestructibleKind kind = DestructibleKind::StvoRoadSign;
  AnchorType anchor = AnchorType::CastInConcrete;
  ObjectSleepState sleep_state = ObjectSleepState::SleepingIntact;
  double ground_y = 0.0;
  double steel_grade_mpa = 235.0;
  double min_x = 0.0, max_x = 0.0;
  double min_z = 0.0, max_z = 0.0;
  double max_y = 2.5;
  int node_begin = 0, node_end = 0;
  int beam_begin = 0, beam_end = 0;
  int hinge_begin = 0, hinge_end = 0;
  int attachment_idx = -1;
  double rest_timer_s = 0.0;
  double max_bend_deg = 0.0;
  double roof_sag_m = 0.0;
  bool ever_struck = false;
  bool just_struck = false;  // True only on the frame the intact object is first struck (O(1) static->dynamic swap!)
  bool broken_or_bent = false;
  bool removed = false;
};

/// Descriptor used by automatic GLB-to-Destructible blueprint ingestion for DriveSim assets.
struct GlbPropDescriptor {
  std::string tile_key = "tile_0";
  double cx = 0.0, ground_y = 0.0, cz = 0.0;
  double size_x = 0.15, size_y = 2.2, size_z = 0.15;
  double yaw_rad = 0.0;
  bool has_glass_material = false;
  bool has_red_white_stripes = false;
  bool is_long_barrier = false;
  double steel_grade_mpa = 235.0;
};

struct DestructibleWorldStats {
  int objects_total = 0;
  int objects_sleeping_intact = 0;
  int objects_awake = 0;
  int objects_sleeping_damaged = 0;
  int signs_ampels_broken = 0;
  int railings_guardrails_bent = 0;
  int canopies_damaged = 0;
  int glass_panels_shattered = 0;
  int trees_struck = 0;
  int branches_dropped = 0;
  int welds_broken = 0;
  int anchors_sheared = 0;
  int concrete_spalls = 0;
  double max_pillar_bend_deg = 0.0;
  double max_canopy_sag_m = 0.0;
  double max_tube_kink_deg = 0.0;
  double last_step_cpu_ms = 0.0;
  int total_jbeam_hits = 0;
  int total_audio_events = 0;
};

/// Progressive Engine 0.3.0 Unified Destructible World 3D Solver.
class DestructibleWorld3D {
 public:
  explicit DestructibleWorld3D(double cell_size_m = 4.0);

  void clear();
  void setDefaultGroundY(double gy) noexcept { default_ground_y_ = gy; }
  void setSteelGradeMpa(double fy_mpa) noexcept { default_steel_mpa_ = fy_mpa; }
  void setWakeMarginM(double margin_m) noexcept { wake_margin_m_ = margin_m; }
  void setObjectUserTag(int object_id, std::uint64_t tag) noexcept {
    if (object_id >= 0 && static_cast<std::size_t>(object_id) < objects_.size()) {
      objects_[static_cast<std::size_t>(object_id)].user_tag = tag;
    }
  }

  // Streaming tile lifecycle (matches DriveSim SceneryCollider::add / remove)
  void removeTile(std::string_view tile_key);

  // Unified high-level constructors for ALL DriveSim urban & highway roadside objects
  int addStvoRoadSign(std::string_view tile_key, double x, double ground_y, double z,
                      double yaw_rad, SignPlateStyle style,
                      AnchorType anchor = AnchorType::BreakawaySlipBase);
  int addTrafficLightAmpel(std::string_view tile_key, double x, double ground_y, double z,
                           double yaw_rad, AnchorType anchor = AnchorType::BoltedFlange4xM12);
  int addStreetLampLaterne(std::string_view tile_key, double x, double ground_y, double z,
                           double yaw_rad, AnchorType anchor = AnchorType::BoltedFlange4xM12);
  int addZobUmlaufsperreRun(std::string_view tile_key, double x0, double z0, double x1, double z1,
                            double ground_y, AnchorType anchor = AnchorType::CastInConcrete);
  int addBikeRackHoop(std::string_view tile_key, double cx, double ground_y, double cz,
                      double yaw_rad = 0.0);
  int addZobCanopyShelter(std::string_view tile_key, double p0x, double p0z, double p1x, double p1z,
                          double ground_y, AnchorType anchor = AnchorType::CastInConcrete);
  int addWBeamGuardrail(std::string_view tile_key, double x0, double z0, double x1, double z1,
                        double ground_y, double post_spacing_m = 2.0);
  int addSteelBollard(std::string_view tile_key, double x, double ground_y, double z,
                      AnchorType anchor = AnchorType::BreakawaySlipBase);
  int addRoadsideTree(std::string_view tile_key, double x, double ground_y, double z,
                      double trunk_diam_m = 0.36, double height_m = 5.4);

  /// Auto-classifies any DriveSim GLB asset descriptor into the matching destructible structural graph!
  int addFromGlbDescriptor(const GlbPropDescriptor& desc);

  /// Main frame step: queries spatial hash grid, wakes only nearby objects, runs coupled XPBD +
  /// 2-way vehicle hull contact, auto-sleeps settled wreckage, and returns DriveSim JBeam & audio cues!
  void step(double dt_s,
            const std::vector<VehicleRigidState>& vehicles,
            std::vector<VehicleImpactFeedback>& out_feedback,
            std::vector<DestructibleContactHit>& out_hits,
            std::vector<DestructibleAudioEvent>& out_audio);

  [[nodiscard]] const DestructibleWorldStats& stats() const noexcept { return stats_; }
  [[nodiscard]] const std::vector<DestructibleObject3D>& objects() const noexcept { return objects_; }
  [[nodiscard]] const std::vector<DestructibleNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<DestructibleBeam3D>& beams() const noexcept { return beams_; }
  [[nodiscard]] const std::vector<DestructibleHinge3D>& hinges() const noexcept { return hinges_; }
  [[nodiscard]] const std::vector<DestructibleAttachment3D>& attachments() const noexcept { return attachments_; }
  [[nodiscard]] const std::vector<DestructibleDebris3D>& debris() const noexcept { return debris_; }
  [[nodiscard]] const std::vector<FallingBranch3D>& fallingBranches() const noexcept { return branches_; }
  [[nodiscard]] const std::vector<DestructibleSpark3D>& sparks() const noexcept { return sparks_; }
  /// Object IDs that transitioned from intact static to live destructible on the most recent `step()` call.
  [[nodiscard]] const std::vector<int>& newlyStruckObjectIds() const noexcept { return newly_struck_ids_; }
  [[nodiscard]] double cellSizeM() const noexcept { return cell_size_m_; }

  // Analytical EN 10219 / DIN EN 1317 reference mechanics
  [[nodiscard]] static double tubePlasticMomentNm(double od_m, double wall_m, double fy_pa) noexcept;

 private:
  struct CellKey {
    int cx = 0, cz = 0;
    bool operator==(const CellKey& o) const noexcept { return cx == o.cx && cz == o.cz; }
  };
  struct CellKeyHash {
    std::size_t operator()(const CellKey& k) const noexcept {
      return (static_cast<std::size_t>(static_cast<std::uint32_t>(k.cx)) * 73856093u) ^
             (static_cast<std::size_t>(static_cast<std::uint32_t>(k.cz)) * 19349663u);
    }
  };

  void registerObjectInSpatialGrid(int obj_idx);
  void finishObjectBounds(int obj_idx);
  void wakeNearbyObjects(const std::vector<VehicleRigidState>& vehicles);
  void substepAwakeObjects(double dt_s,
                           const std::vector<VehicleRigidState>& vehicles,
                           std::vector<VehicleImpactFeedback>& out_feedback,
                           std::vector<DestructibleContactHit>& out_hits,
                           std::vector<DestructibleAudioEvent>& out_audio);
  void solveObjectConstraints(DestructibleObject3D& obj, double dt_s,
                              std::vector<DestructibleAudioEvent>& out_audio);
  void resolveVehicleContactsForObject(DestructibleObject3D& obj,
                                       double dt_s,
                                       const std::vector<VehicleRigidState>& vehicles,
                                       std::vector<VehicleImpactFeedback>& out_feedback,
                                       std::vector<DestructibleContactHit>& out_hits,
                                       std::vector<DestructibleAudioEvent>& out_audio);
  void updateAttachmentsAndGlass(double dt_s,
                                 const std::vector<VehicleRigidState>& vehicles,
                                 std::vector<DestructibleAudioEvent>& out_audio);
  void updateDebrisAndSparks(double dt_s, const std::vector<VehicleRigidState>& vehicles);
  void spawnConcreteSpall(double x, double y, double z, int count, bool with_bolts);
  void spawnGlassShards(double x, double y, double z, double w, double h, double vx, double vz, int count);
  void spawnTreeBranchesAndLeaves(double cx, double cy, double cz, double crown_r,
                                  double veh_vx, double veh_vz, int branch_count, int leaf_bark_count);
  void spawnSparks(double x, double y, double z, double vx, double vy, double vz, int count);
  double nextRand() noexcept;
  void refreshStats();

  double cell_size_m_ = 4.0;
  double default_ground_y_ = 0.0;
  double default_steel_mpa_ = 235.0;
  double wake_margin_m_ = 1.65;
  std::uint32_t rng_ = 0x30302026u;

  std::vector<DestructibleObject3D> objects_;
  std::vector<DestructibleNode3D> nodes_;
  std::vector<DestructibleBeam3D> beams_;
  std::vector<DestructibleHinge3D> hinges_;
  std::vector<DestructibleAttachment3D> attachments_;
  std::vector<DestructibleDebris3D> debris_;
  std::vector<FallingBranch3D> branches_;
  std::vector<DestructibleSpark3D> sparks_;
  std::unordered_map<CellKey, std::vector<int>, CellKeyHash> spatial_grid_;
  std::vector<int> awake_object_ids_;
  std::vector<int> newly_struck_ids_;
  DestructibleWorldStats stats_{};
};

// =================================================================================================
// Baunatal Proving Street 3D Demo Harness (Scene 99 / Tab #55) exercising DestructibleWorld3D!
// =================================================================================================
enum class ProvingStreetScenario : std::uint8_t {
  ComfortSignGauntlet = 0,       // Passat 3BG @ 54 km/h smoothly snaps StVO signs, bollards & Ampel!
  WBeamGuardrailRedirect = 1,    // Passat 3BG @ 72 km/h glancing 20 deg into EN 1317 W-beam -> redirects!
  CitaroFullBoulevard = 2,       // 12.2t Citaro Bus @ 52 km/h: Sign -> Ampel -> ZOB Railing -> DB703 Canopy!
  OpenWorldSleepBenchmark = 3,   // 100+ props across 4 streaming tiles: >80% stay SleepingIntact @ 0.00 ms!
  TreeImpactBranchDrop = 4,      // Passat 3BG @ 48 km/h strikes mature boulevard tree -> trunk whip, falling branches & PVB windshield spiderweb!
};

struct ProvingStreetConfig {
  ProvingStreetScenario scenario = ProvingStreetScenario::ComfortSignGauntlet;
  int vehicle_kind = 0;  // 0=Passat 3BG LOD1, 1=Bus Citaro LOD1, 2=Golf IV LOD1
  double speed_kmh = 54.0;
  double steel_grade_mpa = 235.0;
  bool breakaway_signs = true;
};

struct ProvingStreetDent {
  double local_x = 0.0, local_y = 0.55, local_z = -2.3;
  double radius_m = 0.36, depth_m = 0.0;
};

struct ProvingStreetSummary {
  double sim_time_s = 0.0;
  double veh_x = 0.0, veh_y = 0.0, veh_z = 0.0;
  double veh_vx = 0.0, veh_vz = 0.0;
  double veh_heading_rad = 0.0;
  double veh_speed_kmh = 54.0;
  double initial_speed_kmh = 54.0;
  double veh_pitch_rad = 0.0, veh_roll_rad = 0.0, veh_heave_m = 0.0;
  double veh_half_w = 0.94, veh_half_l = 2.35, veh_height = 1.62;
  double peak_impact_kn = 0.0;
  double max_veh_dent_mm = 0.0;
  double redirect_yaw_deg = 0.0;
  double windshield_crack_01 = 0.0;   // PVB laminated front windshield spiderweb intensity [0..1]
  bool side_glass_shattered = false;  // Tempered ESG door glass diced into safety cubes!
  DestructibleWorldStats world_stats{};
  bool impacted = false;
  bool launched = false;
  std::string outcome = "ARMED";
};

[[nodiscard]] ProvingStreetScenario parseProvingStreetScenario(std::string_view name) noexcept;

class ProvingStreet3DSolver {
 public:
  explicit ProvingStreet3DSolver(const ProvingStreetConfig& cfg = {});

  void configure(const ProvingStreetConfig& cfg);
  void armIntact();
  void launch();
  [[nodiscard]] ProvingStreetSummary step(double dt_s);

  [[nodiscard]] const ProvingStreetConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const ProvingStreetSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const DestructibleWorld3D& world() const noexcept { return world_; }
  [[nodiscard]] const std::vector<ProvingStreetDent>& vehicleDents() const noexcept { return dents_; }
  [[nodiscard]] const std::vector<DestructibleAudioEvent>& recentAudio() const noexcept { return last_audio_; }
  [[nodiscard]] std::string statusJson() const;

 private:
  void buildProvingStreet();
  void addDent(double lx, double ly, double lz, double depth_m);

  ProvingStreetConfig cfg_{};
  ProvingStreetSummary summary_{};
  DestructibleWorld3D world_{4.0};
  std::vector<ProvingStreetDent> dents_;
  std::vector<DestructibleAudioEvent> last_audio_;
  double veh_mass_kg_ = 1550.0;
  double veh_iyaw_ = 2850.0;
  double veh_omega_y_ = 0.0;
  double veh_vpitch_ = 0.0, veh_vroll_ = 0.0, veh_vheave_ = 0.0;
  double initial_heading_rad_ = 0.0;
  double time_s_ = 0.0;
};

/** Backward-compatible alias for legacy callers. */
using BaunatalProvingStreet3DSolver = ProvingStreet3DSolver;

}  // namespace pe::physics
