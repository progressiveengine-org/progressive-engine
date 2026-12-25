// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Biome & Season Atmosphere system (`pe_engine`) layering cleanly
 * over `fs::env::DayNightSky` for shared reuse across open-world games,
 * shooters, and driving simulators (Native GLES 3.2 + WebAssembly WebGL 2).
 *
 * Provides spatial 3D biome volume blending (horizontal + vertical y bounds),
 * seasonal snow cover / sky tint modulation, and a single pooled
 * camera-following `fs::LineSegments` ambient-particle mesh (zero `fs::Light`
 * allocations).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "engine/atmosphere.h"
#include "engine/engine.h"

namespace fs::env {

enum class Season : int {
  Spring = 0,
  Summer = 1,
  Autumn = 2,
  Winter = 3,
};

/** Human-readable uppercase season label ("SPRING", "SUMMER", ...). */
const char* seasonName(Season season) noexcept;

enum class BiomeAmbientStyle : int {
  None = 0,
  Spores = 1,
  Sparks = 2,
  ArcaneMotes = 3,
  StoneDust = 4,
  FoundryEmbers = 5,
  Snowflakes = 6,
  RiftAsh = 7,
};

struct BiomeAtmosphereProfile {
  std::string id;
  Color zenith_tint{0x3a74c6};
  Color horizon_tint{0xc2d3e4};
  Color fog_tint{0xc2d3e4};
  Color hemi_sky_tint{0xbfd6ff};
  Color hemi_ground_tint{0x6b6a55};
  Color ambient_particle_color{0xffffff};
  double sky_tint_strength = 0.0;    // [0..1] how strongly this biome tints DayNightSky
  double fog_near_scale = 1.0;       // multiplier on base fog near distance
  double fog_far_scale = 1.0;        // multiplier on base fog far distance
  double sun_intensity_scale = 1.0;  // multiplier on directional sun intensity
  double particle_density = 0.35;    // [0..1] fraction of pooled air particles active
  double acoustic_reverb = 0.20;     // [0..1] generic hint for AcousticsEnv
  bool melt_snow = false;            // true for volcanic/acid/foundry/rift zones
  BiomeAmbientStyle ambient_style = BiomeAmbientStyle::None;
};

struct BiomeZoneVolume {
  std::uint32_t zone_id = 0;
  std::size_t profile_index = 0;
  Vector3 center{0.0, 0.0, 0.0};
  double radius_m = 30.0;
  double blend_width_m = 10.0;
  double min_y = -1000.0;  // vertical bounds (essential for underground Rift Chasm)
  double max_y = 1000.0;
  double y_blend_m = 3.0;
  int priority = 0;
};

struct BlendedBiomeAtmosphere {
  std::size_t dominant_profile_index = 0;
  double dominant_weight = 1.0;
  Color zenith_tint{0x3a74c6};
  Color horizon_tint{0xc2d3e4};
  Color fog_tint{0xc2d3e4};
  Color hemi_sky_tint{0xbfd6ff};
  Color hemi_ground_tint{0x6b6a55};
  Color particle_color{0xffffff};
  double sky_tint_strength = 0.0;
  double fog_near_scale = 1.0;
  double fog_far_scale = 1.0;
  double sun_intensity_scale = 1.0;
  double particle_density = 0.0;
  double acoustic_reverb = 0.2;
  double snow_cover = 0.0;  // [0..1] high in Winter unless profile melts snow
  BiomeAmbientStyle ambient_style = BiomeAmbientStyle::None;
};

class BiomeAtmosphereField {
 public:
  BiomeAtmosphereField();

  /** Clears all registered profiles and resets to a single default profile. */
  void clear();

  /** Registers a biome atmosphere profile and returns its index. */
  std::size_t addProfile(const BiomeAtmosphereProfile& profile);

  /** Selects which registered profile acts as the baseline outside zones. */
  void setDefaultProfileIndex(std::size_t index) noexcept;

  /** Adds a 3D atmosphere blend zone and returns its generated zone_id (> 0). */
  std::uint32_t addZone(const BiomeZoneVolume& zone);

  void setSeason(Season season) noexcept;
  void cycleSeason() noexcept;
  [[nodiscard]] Season season() const noexcept { return season_; }

  /** Samples smoothly blended atmosphere parameters at `world_pos`. */
  BlendedBiomeAtmosphere sample(const Vector3& world_pos) const;

  /** Attaches the single pooled ambient-particle mesh (zero extra Lights). */
  void attachToScene(const std::shared_ptr<Scene>& scene);

  /**
   * Samples atmosphere at `focus_pos`, smoothly modulates `sky` (colors, fog,
   * sun/hemi intensity, finite-value guarded), and updates camera-following
   * ambient particles.
   */
  BlendedBiomeAtmosphere update(double dt_s,
                                const Camera& camera,
                                const Vector3& focus_pos,
                                DayNightSky* sky = nullptr,
                                double base_fog_near = 32.0,
                                double base_fog_far = 160.0);

  [[nodiscard]] bool isParticleMeshVisible() const noexcept;
  [[nodiscard]] std::size_t profileCount() const noexcept { return profiles_.size(); }
  [[nodiscard]] std::size_t zoneCount() const noexcept { return zones_.size(); }
  [[nodiscard]] const BlendedBiomeAtmosphere& lastSample() const noexcept {
    return last_sample_;
  }

 private:
  struct AmbientParticle {
    Vector3 offset{};     // local offset in camera-relative volume
    Vector3 velocity{};   // drift velocity in m/s
    double phase = 0.0;   // per-particle phase for flutter/curl
    double speed_scale = 1.0;
    double length_m = 0.18;
    double size_m = 0.08;
    double seed = 0.0;
  };

  struct SampleParams {
    Color ambient_particle_color{0xffffff};
    bool melt_snow = false;
    BiomeAmbientStyle ambient_style = BiomeAmbientStyle::None;
  };

  struct SampleResult {
    BlendedBiomeAtmosphere blended{};
    SampleParams params{};
  };

  SampleResult computeSample(const Vector3& world_pos) const;
  void updateAmbientParticles(double dt,
                              const Camera& camera,
                              const BlendedBiomeAtmosphere& sample,
                              const SampleParams& params);

  Season season_ = Season::Spring;
  std::vector<BiomeAtmosphereProfile> profiles_;
  std::vector<BiomeZoneVolume> zones_;
  std::size_t default_profile_index_ = 0;
  std::uint32_t next_zone_id_ = 1;

  mutable BlendedBiomeAtmosphere last_sample_{};
  mutable std::vector<double> profile_weights_scratch_;

  // Camera-following pooled ambient particles.
  std::vector<AmbientParticle> particle_states_;
  std::vector<float> line_pos_;
  std::vector<float> line_col_;
  std::shared_ptr<LineSegments> particle_mesh_;
  BiomeAmbientStyle particle_style_ = BiomeAmbientStyle::None;
  double particle_sim_time_ = 0.0;
  std::uint64_t rng_state_ = 0xB107E5EA50F12345ULL;

  // Baseline captures for clean DayNightSky modulation without drift.
  DayNightSky* last_sky_ = nullptr;
  double base_sun_intensity_ = 3.2;
  double base_hemi_intensity_ = 1.2;
  double last_sun_scale_ = 1.0;
  double last_hemi_scale_ = 1.0;
  bool base_sky_captured_ = false;

  double nextUniform01() noexcept;
};

}  // namespace fs::env
