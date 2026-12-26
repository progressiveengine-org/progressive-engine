// SPDX-License-Identifier: AGPL-3.0-only
//
// Progressive Engine 0.3.0 -- Unified 3-Regime Real-Time Glass Fracture Kernel
// (`pe::physics::GlassFractureMesh` & `pe::physics::VehicleGlassRig`)
//
// Zero external dependencies (pure C++26 standard library).
// Designed for direct consumption by DriveSim (`damage.cpp`, `windscreen.cpp`, `jbeam.h`),
// Progressive Engine `DestructibleWorld3D`, and Material Simulator across Linux, macOS,
// Windows (`NOMINMAX`-safe), Android NDK, and Emscripten WebAssembly.
//
// Three physically distinct glazing regimes:
//   1. LaminatedPVB  (AS1 / ECE R43 2.1+0.76+2.1 mm windshields):
//      Dynamic impact-point (u, v) spiderweb rasterized into a ready-to-upload CPU RGBA8
//      texture (R=crack opacity, G=normal X, B=normal Y, A=PVB hole cutout mask) with dirty
//      flag (<0.1 ms GPU upload only on strike frames), 3D PVB membrane bow/punch-through,
//      and driver sight-zone obscuration (`driverViewObscuration01()`).
//   2. TemperedESG   (EN 12150 4-8 mm side doors, rear backlight, bus doors, ZOB shelters):
//      Instantaneous whole-pane dicing (v_crack ~ 1450 m/s, 100-120 MPa pre-stress) into
//      140-240 tumbling 4-8 mm safety-glass cubes (1 draw-call InstancedMesh ready) +
//      jagged perimeter weatherstrip crumbs + `shattered()` flag to reveal an open hole.
//   3. AnnealedFloat (architectural storefronts, kiosks, building windows, lamp lenses):
//      Large sharp radial/Voronoi dagger polygons -- border daggers stay wedged in frame
//      until dislodged, center daggers tumble out under gravity.
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace pe::physics {

enum class GlassRegime : std::uint8_t {
  LaminatedPVB = 0,   // Automotive laminated safety windshield (spiderweb + PVB bow/tear)
  TemperedESG = 1,    // Thermally toughened safety glass (explosive cube dice + open hole)
  AnnealedFloat = 2,  // Standard architectural float glass (large sharp Voronoi daggers)
};

enum class GlassAudioKind : std::uint8_t {
  WindshieldSpiderweb = 0,  // Sharp laminated glass crack + PVB delamination crunch
  PvbMembraneTear = 1,      // High-energy laminated punch-through rip
  TemperedEsgShatter = 2,   // Explosive tempered ESG cube cascade (doors, rear, bus shelter)
  FloatGlassBreak = 3,      // Large architectural shard fracture & clatter
};

/// Optional 3D local-to-world (or vehicle-local) orthonormal basis for spawning falling cubes/shards.
/// Normalized pane UV (u, v) in [0, 1]^2 maps to:
///   P(u, v) = origin + (u - 0.5) * width_m * right + (v - 0.5) * height_m * up
/// Outward pane normal is `normal` (cubes eject mostly along `-normal` into cabin or along velocity).
struct GlassPaneTransform {
  double ox = 0.0, oy = 1.2, oz = 0.0;
  double rx = 1.0, ry = 0.0, rz = 0.0;  // +U direction (pane right)
  double ux = 0.0, uy = 1.0, uz = 0.0;  // +V direction (pane up)
  double nx = 0.0, ny = 0.0, nz = 1.0;  // Outward normal
};

struct GlassPaneConfig {
  GlassRegime regime = GlassRegime::LaminatedPVB;
  double width_m = 1.46;
  double height_m = 0.84;
  double thickness_mm = 5.0;
  double crown_depth_m = 0.07;     // Cylindrical windshield curvature (0 for flat panes)
  int tex_width = 512;             // RGBA8 fracture map width for LaminatedPVB (0 disables texture)
  int tex_height = 256;            // RGBA8 fracture map height for LaminatedPVB
  int esg_cube_count = 180;        // Tumbling 4-8 mm safety-glass dice spawned on TemperedESG shatter
  int float_shard_count = 24;      // Large sharp Voronoi daggers spawned on AnnealedFloat break
  bool window_tint_film = false;   // Optional tint/security film retaining ~65% of ESG dice in frame
  std::uint32_t seed = 0x51a77e21u;
  GlassPaneTransform transform{};
};

struct GlassStrikeRecord {
  double u = 0.5;
  double v = 0.5;
  double energy_j = 0.0;
  double radius_m = 0.05;
  bool perforated_pvb = false;
};

/// 2D normalized UV crack segment (u0, v0) -> (u1, v1) for vector / 3D line overlays.
struct GlassCrackSeg2D {
  float u0 = 0.0f, v0 = 0.0f;
  float u1 = 0.0f, v1 = 0.0f;
  float intensity = 1.0f;
  bool is_ring = false;
};

/// Tumbling 4-8 mm tempered ESG safety-glass cube (or laminated micro-spall fleck).
/// Ready for single-draw-call GPU InstancedMesh rendering.
struct GlassCube3D {
  double px = 0.0, py = 0.0, pz = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  float size_m = 0.006f;
  float sparkle = 1.0f;
  bool active = false;
  bool settled = false;
};

/// Jagged tempered ESG tooth retained inside the rubber weatherstrip perimeter after shatter.
struct GlassPerimeterCrumb {
  float u = 0.0f;
  float v = 0.0f;
  float inward_m = 0.022f;
  float width_m = 0.035f;
  float angle_rad = 0.0f;
};

/// Large sharp polygonal shard for AnnealedFloat (buildings, kiosks, storefronts).
struct GlassShardVertex2D {
  float x = 0.0f;
  float y = 0.0f;
};

struct GlassShard3D {
  int id = 0;
  double rest_u = 0.5, rest_v = 0.5;
  double px = 0.0, py = 0.0, pz = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  bool wedged_in_frame = true;
  bool detached = false;
  bool active = false;
  std::vector<GlassShardVertex2D> local_poly;
};

struct GlassAudioEvent {
  GlassAudioKind kind = GlassAudioKind::WindshieldSpiderweb;
  int pane_id = 0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double intensity_01 = 1.0;
};

/// Optional simple AABB obstacle (e.g., vehicle hood/roof) so falling cubes bounce cleanly
/// off the car body with zero clipping.
struct GlassBounceBox {
  double min_x = 0.0, max_x = 0.0;
  double min_y = 0.0, max_y = 0.0;
  double min_z = 0.0, max_z = 0.0;
};

struct GlassPaneStats {
  GlassRegime regime = GlassRegime::LaminatedPVB;
  int strike_count = 0;
  double crack_intensity_01 = 0.0;
  double driver_obscuration_01 = 0.0;
  double max_pvb_bow_mm = 0.0;
  double cumulative_energy_j = 0.0;
  bool cracked = false;
  bool shattered = false;         // True when TemperedESG/AnnealedFloat opens a genuine window hole
  bool pvb_perforated = false;    // True when LaminatedPVB has a torn punch-through opening
  int active_cubes = 0;
  int detached_shards = 0;
  int wedged_shards = 0;
};

/// Unified 3-regime real-time glass pane fracture solver.
class GlassFractureMesh {
 public:
  explicit GlassFractureMesh(const GlassPaneConfig& cfg = {});

  void configure(const GlassPaneConfig& cfg);
  void setTransform(const GlassPaneTransform& tf) noexcept { cfg_.transform = tf; }
  void reset();

  /// Apply a localized impact at normalized pane coordinates `(u, v) in [0, 1]^2`.
  /// Returns true if new damage/fracture occurred (and optionally appends an audio cue).
  bool strikeUv(double u, double v, double energy_j, double radius_m = 0.055,
                double impact_vx = 0.0, double impact_vy = 0.0, double impact_vz = 0.0,
                std::vector<GlassAudioEvent>* out_audio = nullptr, int pane_id = 0);

  /// Apply structural frame racking/twist drift in millimeters (e.g. A-pillar / door crush).
  bool applyFrameRacking(double drift_mm,
                         double ref_vx = 0.0, double ref_vy = 0.0, double ref_vz = 0.0,
                         std::vector<GlassAudioEvent>* out_audio = nullptr, int pane_id = 0);

  /// Step ballistic ESG cubes / float shards / spall flecks. Zero-cost early out when idle.
  void step(double dt_s, double ground_y = 0.0,
            const std::vector<GlassBounceBox>* bounce_boxes = nullptr);

  /// Conformal 3D PVB membrane inward indentation [m] at normalized UV `(u, v)`.
  [[nodiscard]] double samplePvbBowM(double u, double v) const noexcept;
  /// Alias matching DriveSim `windscreen.cpp` / `damage.cpp` naming (returns inward indentation [m]).
  [[nodiscard]] double displacePoint(double u, double v) const noexcept { return samplePvbBowM(u, v); }
  /// Perturbed surface normal offset `(dnx, dny)` from PVB tenting at `(u, v)`.
  void samplePvbNormalDelta(double u, double v, double& out_dnx, double& out_dny) const noexcept;

  // --- GPU Texture Buffer for LaminatedPVB (R=crack alpha, G=nx, B=ny, A=PVB cutout mask) ---
  [[nodiscard]] int texWidth() const noexcept { return tex_w_; }
  [[nodiscard]] int texHeight() const noexcept { return tex_h_; }
  [[nodiscard]] const std::vector<std::uint8_t>& rgba8Texture() const noexcept { return rgba8_; }
  [[nodiscard]] bool textureDirty() const noexcept { return tex_dirty_; }
  void clearTextureDirty() noexcept { tex_dirty_ = false; }

  // --- State & Geometry Accessors ---
  [[nodiscard]] bool intact() const noexcept { return !stats_.cracked && !stats_.shattered; }
  [[nodiscard]] bool cracked() const noexcept { return stats_.cracked; }
  [[nodiscard]] bool shattered() const noexcept { return stats_.shattered; }
  [[nodiscard]] bool pvbPerforated() const noexcept { return stats_.pvb_perforated; }
  [[nodiscard]] double crackIntensity01() const noexcept { return stats_.crack_intensity_01; }
  [[nodiscard]] double driverViewObscuration01() const noexcept { return stats_.driver_obscuration_01; }
  [[nodiscard]] double maxPvbBowMm() const noexcept { return stats_.max_pvb_bow_mm; }
  [[nodiscard]] bool hasActiveDebris() const noexcept;

  [[nodiscard]] const GlassPaneConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const GlassPaneStats& stats() const noexcept { return stats_; }
  [[nodiscard]] const std::vector<GlassStrikeRecord>& strikes() const noexcept { return strikes_; }
  [[nodiscard]] const std::vector<GlassCrackSeg2D>& crackSegments() const noexcept { return crack_segs_; }
  [[nodiscard]] const std::vector<GlassCube3D>& cubes() const noexcept { return cubes_; }
  [[nodiscard]] const std::vector<GlassPerimeterCrumb>& perimeterCrumbs() const noexcept { return crumbs_; }
  [[nodiscard]] const std::vector<GlassShard3D>& shards() const noexcept { return shards_; }

  /// Analytical Griffith critical fracture stress [MPa] (validation / tuning reference).
  [[nodiscard]] static double analyticalGriffithStressMpa(double k_ic_mpa_sqrtm, double flaw_um,
                                                          double geom_y = 1.12) noexcept;

 private:
  void initTextureBuffer();
  void rasterizeStrikeToRgba8(const GlassStrikeRecord& st, int strike_idx);
  void drawCrackLineRgba8(double u0, double v0, double u1, double v1, double width_px, double strength);
  void stampHertzCoreRgba8(double cu, double cv, double radius_u, double strength, bool punch_hole);
  void recomputeObscuration();
  void spawnEsgCubesAndCrumbs(double hit_u, double hit_v, double energy_j,
                              double ivx, double ivy, double ivz);
  void spawnFloatShards(double hit_u, double hit_v, double energy_j,
                        double ivx, double ivy, double ivz);
  void uvToWorld(double u, double v, double out_offset_m,
                 double& out_x, double& out_y, double& out_z) const noexcept;
  double nextRand() noexcept;

  GlassPaneConfig cfg_{};
  GlassPaneStats stats_{};
  int tex_w_ = 0;
  int tex_h_ = 0;
  std::vector<std::uint8_t> rgba8_;
  bool tex_dirty_ = false;
  std::vector<GlassStrikeRecord> strikes_;
  std::vector<GlassCrackSeg2D> crack_segs_;
  std::vector<GlassCube3D> cubes_;
  std::vector<GlassPerimeterCrumb> crumbs_;
  std::vector<GlassShard3D> shards_;
  std::uint64_t rng_state_ = 0x9e3779b97f4a7c15ULL;
  double max_racking_mm_ = 0.0;
};

// ============================================================================
// 6-Pane Automotive Glazing Rig (1:1 adapter for DriveSim `VehicleDamageRig` + `JBeamChassis`)
// ============================================================================

enum class VehiclePaneId : std::uint8_t {
  Windshield = 0,  // LaminatedPVB (front crowned windscreen)
  RearWindow = 1,  // TemperedESG (rear backlight)
  DoorFL = 2,      // TemperedESG (front-left driver door window)
  DoorFR = 3,      // TemperedESG (front-right passenger door window)
  DoorRL = 4,      // TemperedESG (rear-left door window)
  DoorRR = 5,      // TemperedESG (rear-right door window)
  Count = 6,
};

struct VehicleGlassSummary {
  double windshield_crack_01 = 0.0;
  double windshield_obscuration_01 = 0.0;
  double max_pvb_bow_mm = 0.0;
  bool windshield_perforated = false;
  bool rear_shattered = false;
  bool door_fl_shattered = false;
  bool door_fr_shattered = false;
  bool door_rl_shattered = false;
  bool door_rr_shattered = false;
  int shattered_esg_panes = 0;
  int total_active_cubes = 0;
};

/// Manages all 6 automotive glass panes in vehicle-local space (-Z forward, +Y up, +X right).
class VehicleGlassRig {
 public:
  VehicleGlassRig();

  /// Configure default European passenger car or city bus glazing dimensions & transforms.
  void configureVehicle(bool is_bus, double half_w = 0.94, double half_l = 2.35, double height = 1.48,
                        int windshield_tex_w = 512, int windshield_tex_h = 256);

  /// Override a specific pane's exact 3D local transform (e.g., from DriveSim `windscreen.cpp`).
  void setPaneTransform(VehiclePaneId id, const GlassPaneTransform& tf);

  /// Reset all 6 panes to intact factory condition (used on DriveSim vehicle respawn / repair).
  void reset();

  /// Route a DriveSim `LocalImpact` (vehicle-local coordinates: -Z forward, +Y up, +X right)
  /// into the nearest struck pane(s) + high-energy shockwave transfer into windshield/doors.
  void applyVehicleImpact(double local_x, double local_y, double local_z,
                          double nx, double ny, double nz,
                          double speed_ms, double impulse_ns,
                          bool pole, bool roof,
                          double world_vx, double world_vy, double world_vz,
                          std::vector<GlassAudioEvent>& out_audio);

  /// Route DriveSim 44-node `JBeamChassis` structural crush displacements [meters] directly
  /// into windshield racking (cowl/A-pillar/roof) and tempered ESG door/rear window shatter!
  void applyJBeamDisplacements(double cowl_disp_m, double a_pillar_disp_m, double roof_disp_m,
                               double door_fl_disp_m, double door_fr_disp_m,
                               double door_rl_disp_m, double door_rr_disp_m,
                               double rear_disp_m,
                               double world_vx, double world_vy, double world_vz,
                               std::vector<GlassAudioEvent>& out_audio);

  void step(double dt_s, double ground_y = 0.0,
            const std::vector<GlassBounceBox>* bounce_boxes = nullptr);

  [[nodiscard]] GlassFractureMesh& pane(VehiclePaneId id) noexcept {
    return panes_[static_cast<std::size_t>(id)];
  }
  [[nodiscard]] const GlassFractureMesh& pane(VehiclePaneId id) const noexcept {
    return panes_[static_cast<std::size_t>(id)];
  }
  [[nodiscard]] VehicleGlassSummary summary() const noexcept;

 private:
  std::array<GlassFractureMesh, static_cast<std::size_t>(VehiclePaneId::Count)> panes_;
  bool is_bus_ = false;
  double half_w_ = 0.94;
  double half_l_ = 2.35;
  double height_ = 1.48;
};

[[nodiscard]] GlassRegime parseGlassRegime(std::string_view name) noexcept;

}  // namespace pe::physics
