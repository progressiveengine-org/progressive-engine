// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Biome & Season Atmosphere system (`pe_engine`).
 */
#include "engine/biomes.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace fs::env {

namespace {

constexpr size_t kAmbientParticleCount = 220u;
constexpr double kParticleBoxXZ = 14.0;
constexpr double kParticleBoxMinY = -4.0;
constexpr double kParticleBoxMaxY = 10.0;
constexpr double kDefaultZenithScalarSq = 0.45 * 0.45 + 0.60 * 0.60 + 0.74 * 0.74;

constexpr double clampUnit(double v) noexcept {
  if (!std::isfinite(v)) return 0.0;
  if (v <= 0.0) return 0.0;
  if (v >= 1.0) return 1.0;
  return v;
}

double safeDouble(double v, double fallback = 0.0) noexcept {
  return std::isfinite(v) ? v : fallback;
}

double wrapRange(double val, double lo, double hi) noexcept {
  if (!std::isfinite(val) || !std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) {
    return lo;
  }
  const double span = hi - lo;
  double w = std::fmod(val - lo, span);
  if (w < 0.0) w += span;
  return lo + w;
}

double safeSmoothstep(double e0, double e1, double x) noexcept {
  if (!std::isfinite(e0) || !std::isfinite(e1) || !std::isfinite(x)) return 0.0;
  if (std::fabs(e1 - e0) < 1e-9) return x >= e0 ? 1.0 : 0.0;
  return fs::smoothstepD(e0, e1, x);
}

Color blendColor(const Color& a, const Color& b, double t) noexcept {
  const double k = clampUnit(t);
  const double ar = std::isfinite(a.r) ? a.r : 0.0;
  const double ag = std::isfinite(a.g) ? a.g : 0.0;
  const double ab = std::isfinite(a.b) ? a.b : 0.0;
  const double br = std::isfinite(b.r) ? b.r : ar;
  const double bg = std::isfinite(b.g) ? b.g : ag;
  const double bb = std::isfinite(b.b) ? b.b : ab;
  return Color(fs::lerpD(ar, br, k), fs::lerpD(ag, bg, k), fs::lerpD(ab, bb, k));
}

double blendScalar(double a, double b, double t, double fallback_a, double fallback_b) noexcept {
  const double sa = std::isfinite(a) ? a : fallback_a;
  const double sb = std::isfinite(b) ? b : fallback_b;
  const double k = clampUnit(t);
  return fs::lerpD(sa, sb, k);
}

float safeUnitFloat(double v) noexcept {
  return static_cast<float>(clampUnit(v));
}

double wave01(double phase, double seed, double time_s, double freq, double phase_mul) noexcept {
  const double arg = time_s * freq + phase * phase_mul + seed * 6.283185307179586;
  return 0.5 + 0.5 * std::sin(arg);
}

double zoneWeight(const BiomeZoneVolume& zone, const Vector3& pos) noexcept {
  if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z)) {
    return 0.0;
  }
  const double cx = safeDouble(zone.center.x);
  const double cz = safeDouble(zone.center.z);
  const double dx = pos.x - cx;
  const double dz = pos.z - cz;
  const double dist = std::sqrt(dx * dx + dz * dz);
  if (!std::isfinite(dist)) return 0.0;

  const double radius = (std::isfinite(zone.radius_m) && zone.radius_m > 0.0)
                            ? zone.radius_m
                            : 30.0;
  const double blend = (std::isfinite(zone.blend_width_m) && zone.blend_width_m >= 0.0)
                           ? zone.blend_width_m
                           : 10.0;

  double w = 1.0;
  if (blend <= 1e-6) {
    w = (dist <= radius) ? 1.0 : 0.0;
  } else {
    const double outer = radius + blend * 0.5;
    const double inner = std::max(0.0, radius - blend * 0.5);
    w = safeSmoothstep(outer, inner, dist);
  }
  if (w <= 0.0) return 0.0;

  const double min_y = safeDouble(zone.min_y, -1000.0);
  const double max_y = safeDouble(zone.max_y, 1000.0);
  const double y_blend = (std::isfinite(zone.y_blend_m) && zone.y_blend_m >= 0.0)
                             ? zone.y_blend_m
                             : 3.0;

  if (y_blend <= 1e-6) {
    if (pos.y < min_y || pos.y > max_y) return 0.0;
  } else {
    if (pos.y < min_y - y_blend || pos.y > max_y + y_blend) return 0.0;
    const double edge_margin = std::min(y_blend, (max_y - min_y) * 0.5);
    const double band = edge_margin > 1e-6 ? edge_margin : y_blend;
    const double w_low = safeSmoothstep(min_y - y_blend, min_y + band, pos.y);
    const double w_high = 1.0 - safeSmoothstep(max_y - band, max_y + y_blend, pos.y);
    w *= std::min(clampUnit(w_low), clampUnit(w_high));
  }
  return clampUnit(w);
}

Color safeColor(const Color& c) noexcept {
  return Color(safeDouble(c.r, 1.0), safeDouble(c.g, 1.0), safeDouble(c.b, 1.0));
}

Color fallbackColor() noexcept {
  return Color(0x3a74c6);
}

}  // namespace

const char* seasonName(Season season) noexcept {
  switch (season) {
    case Season::Spring:
      return "SPRING";
    case Season::Summer:
      return "SUMMER";
    case Season::Autumn:
      return "AUTUMN";
    case Season::Winter:
      return "WINTER";
  }
  return "SPRING";
}

BiomeAtmosphereField::BiomeAtmosphereField() {
  clear();

  // Patch size for the pooled LineSegments geometry; resized in update().
  auto geo = make<BufferGeometry>();
  geo->name = "pe_biomes_particle_geometry";

  AttrPtr pos = attr(std::vector<float>{}, 3);
  pos->setDynamic();
  AttrPtr col = attr(std::vector<float>{}, 3);
  col->setDynamic();
  geo->setAttribute("position", pos);
  geo->setAttribute("color", col);
  geo->setDrawRange(0, 0);

  MaterialParams params;
  params.color = Color(0xffffff);
  params.vertexColors = true;
  params.transparent = true;
  params.opacity = 0.55;
  params.blending = Blending::Additive;
  params.depthWrite = false;
  params.depthTest = true;
  params.fog = false;
  params.toneMapped = false;
  MaterialPtr mat = lineBasic(params);
  mat->name = "pe_biomes_particle_material";

  particle_mesh_ = make<LineSegments>(geo, mat);
  particle_mesh_->name = "pe_biomes_ambient_particles";
  particle_mesh_->frustumCulled = false;
  particle_mesh_->renderOrder = 918;
  particle_mesh_->visible = false;

  line_pos_.reserve(kAmbientParticleCount * 6u);
  line_col_.reserve(kAmbientParticleCount * 6u);
}

void BiomeAtmosphereField::clear() {
  profiles_.clear();
  zones_.clear();
  default_profile_index_ = 0;
  next_zone_id_ = 1;

  BiomeAtmosphereProfile default_profile;
  default_profile.id = "default";
  default_profile.zenith_tint = Color(0x3a74c6);
  default_profile.horizon_tint = Color(0xc2d3e4);
  default_profile.fog_tint = Color(0xc2d3e4);
  default_profile.hemi_sky_tint = Color(0xbfd6ff);
  default_profile.hemi_ground_tint = Color(0x6b6a55);
  default_profile.ambient_particle_color = Color(0xffffff);
  default_profile.sky_tint_strength = 0.0;
  default_profile.fog_near_scale = 1.0;
  default_profile.fog_far_scale = 1.0;
  default_profile.sun_intensity_scale = 1.0;
  default_profile.particle_density = 0.35;
  default_profile.acoustic_reverb = 0.20;
  default_profile.melt_snow = false;
  default_profile.ambient_style = BiomeAmbientStyle::None;
  profiles_.push_back(default_profile);

  season_ = Season::Spring;
  last_sample_ = computeSample(Vector3(0.0, 0.0, 0.0)).blended;
  base_sky_captured_ = false;
  last_sky_ = nullptr;
  last_sun_scale_ = 1.0;
  last_hemi_scale_ = 1.0;
  particle_sim_time_ = 0.0;
  particle_style_ = BiomeAmbientStyle::None;
  particle_states_.clear();
  line_pos_.clear();
  line_col_.clear();
  if (particle_mesh_ && particle_mesh_->geometry) {
    particle_mesh_->geometry->setDrawRange(0, 0);
    particle_mesh_->visible = false;
  }
}

std::size_t BiomeAtmosphereField::addProfile(const BiomeAtmosphereProfile& profile) {
  profiles_.push_back(profile);
  return profiles_.size() - 1u;
}

void BiomeAtmosphereField::setDefaultProfileIndex(std::size_t index) noexcept {
  if (profiles_.empty()) {
    default_profile_index_ = 0;
    return;
  }
  default_profile_index_ = std::min(index, profiles_.size() - 1u);
}

std::uint32_t BiomeAtmosphereField::addZone(const BiomeZoneVolume& zone) {
  BiomeZoneVolume stored = zone;
  if (stored.zone_id == 0u) {
    stored.zone_id = next_zone_id_++;
  } else {
    next_zone_id_ = std::max(next_zone_id_, stored.zone_id + 1u);
  }
  zones_.push_back(stored);
  return stored.zone_id;
}

void BiomeAtmosphereField::setSeason(Season season) noexcept {
  const int raw = static_cast<int>(season);
  if (raw < static_cast<int>(Season::Spring) || raw > static_cast<int>(Season::Winter)) {
    season_ = Season::Spring;
    return;
  }
  season_ = season;
}

void BiomeAtmosphereField::cycleSeason() noexcept {
  const int next_idx = (static_cast<int>(season_) + 1) % 4;
  season_ = static_cast<Season>(next_idx);
}

BiomeAtmosphereField::SampleResult BiomeAtmosphereField::computeSample(
    const Vector3& world_pos) const {
  SampleResult result{};
  BlendedBiomeAtmosphere& b = result.blended;

  if (profiles_.empty()) {
    b.dominant_profile_index = 0;
    b.dominant_weight = 1.0;
    b.zenith_tint = fallbackColor();
    b.horizon_tint = Color(0xc2d3e4);
    b.fog_tint = Color(0xc2d3e4);
    b.hemi_sky_tint = Color(0xbfd6ff);
    b.hemi_ground_tint = Color(0x6b6a55);
    b.particle_color = Color(0xffffff);
    b.sky_tint_strength = 0.0;
    b.fog_near_scale = 1.0;
    b.fog_far_scale = 1.0;
    b.sun_intensity_scale = 1.0;
    b.particle_density = 0.35;
    b.acoustic_reverb = 0.20;
    b.snow_cover = 0.0;
    b.ambient_style = BiomeAmbientStyle::None;
    return result;
  }

  const std::size_t def_idx = std::min(default_profile_index_, profiles_.size() - 1u);
  const BiomeAtmosphereProfile& base = profiles_[def_idx];

  b.dominant_profile_index = def_idx;
  b.dominant_weight = 1.0;
  b.zenith_tint = safeColor(base.zenith_tint);
  b.horizon_tint = safeColor(base.horizon_tint);
  b.fog_tint = safeColor(base.fog_tint);
  b.hemi_sky_tint = safeColor(base.hemi_sky_tint);
  b.hemi_ground_tint = safeColor(base.hemi_ground_tint);
  b.particle_color = safeColor(base.ambient_particle_color);
  b.sky_tint_strength = clampUnit(base.sky_tint_strength);
  b.fog_near_scale = std::max(0.05, safeDouble(base.fog_near_scale, 1.0));
  b.fog_far_scale = std::max(0.05, safeDouble(base.fog_far_scale, 1.0));
  b.sun_intensity_scale = std::max(0.0, safeDouble(base.sun_intensity_scale, 1.0));
  b.particle_density = clampUnit(base.particle_density);
  b.acoustic_reverb = clampUnit(base.acoustic_reverb);
  b.snow_cover = 0.0;
  b.ambient_style = base.ambient_style;

  // Per-attribute weights for channels not in BiomeAtmosphereProfile.
  double melt_weight = base.melt_snow ? 1.0 : 0.0;

  profile_weights_scratch_.assign(profiles_.size(), 0.0);
  profile_weights_scratch_[def_idx] = 1.0;

  // Process zones from lowest priority to highest so higher priority overrides
  // lower priority smoothly via alpha compositing.
  std::vector<const BiomeZoneVolume*> ordered_zones;
  ordered_zones.reserve(zones_.size());
  for (const BiomeZoneVolume& z : zones_) {
    ordered_zones.push_back(&z);
  }
  std::stable_sort(ordered_zones.begin(),
                   ordered_zones.end(),
                   [](const BiomeZoneVolume* a, const BiomeZoneVolume* b) {
                     return a->priority < b->priority;
                   });

  for (const BiomeZoneVolume* zone_ptr : ordered_zones) {
    const BiomeZoneVolume& zone = *zone_ptr;
    if (zone.profile_index >= profiles_.size()) continue;
    const double w = zoneWeight(zone, world_pos);
    if (w <= 1e-6) continue;

    const BiomeAtmosphereProfile& prof = profiles_[zone.profile_index];
    const Color z_zenith = safeColor(prof.zenith_tint);
    const Color z_horizon = safeColor(prof.horizon_tint);
    const Color z_fog = safeColor(prof.fog_tint);
    const Color z_hemi_sky = safeColor(prof.hemi_sky_tint);
    const Color z_hemi_ground = safeColor(prof.hemi_ground_tint);
    const Color z_particle = safeColor(prof.ambient_particle_color);
    const double z_sky_str = clampUnit(prof.sky_tint_strength);
    const double z_fog_near = std::max(0.05, safeDouble(prof.fog_near_scale, 1.0));
    const double z_fog_far = std::max(0.05, safeDouble(prof.fog_far_scale, 1.0));
    const double z_sun_scale = std::max(0.0, safeDouble(prof.sun_intensity_scale, 1.0));
    const double z_density = clampUnit(prof.particle_density);
    const double z_reverb = clampUnit(prof.acoustic_reverb);

    // Full color & palette channels blend cleanly across the active zone volume.
    b.zenith_tint = blendColor(b.zenith_tint, z_zenith, w);
    b.horizon_tint = blendColor(b.horizon_tint, z_horizon, w);
    b.fog_tint = blendColor(b.fog_tint, z_fog, w);
    b.hemi_sky_tint = blendColor(b.hemi_sky_tint, z_hemi_sky, w);
    b.hemi_ground_tint = blendColor(b.hemi_ground_tint, z_hemi_ground, w);
    b.particle_color = blendColor(b.particle_color, z_particle, w);

    // Style-specific scalar attributes use a smooth style match factor so an
    // outside biome's special style does not distort another biome's tint/fog/sun.
    const bool same_style = (prof.ambient_style == base.ambient_style);
    const double style_match = same_style ? 1.0 : clampUnit(w / 0.25);

    if (style_match > 0.0) {
      const double ws = w * style_match;
      b.sky_tint_strength = clampUnit(blendScalar(b.sky_tint_strength, z_sky_str, ws, 0.0, 0.0));
      b.fog_near_scale = std::max(0.05, blendScalar(b.fog_near_scale, z_fog_near, ws, 1.0, 1.0));
      b.fog_far_scale = std::max(0.05, blendScalar(b.fog_far_scale, z_fog_far, ws, 1.0, 1.0));
      b.sun_intensity_scale =
          std::max(0.0, blendScalar(b.sun_intensity_scale, z_sun_scale, ws, 1.0, 1.0));
      b.particle_density = clampUnit(blendScalar(b.particle_density, z_density, ws, 0.35, 0.35));
      b.acoustic_reverb = clampUnit(blendScalar(b.acoustic_reverb, z_reverb, ws, 0.20, 0.20));
    }

    // Ambient style and melt_snow transition once the zone is meaningfully present.
    const double identity_alpha = safeSmoothstep(0.05, 0.35, w);
    if (identity_alpha > 0.0) {
      if (prof.ambient_style != BiomeAmbientStyle::None) {
        b.ambient_style = prof.ambient_style;
      } else if (w >= 0.5) {
        b.ambient_style = BiomeAmbientStyle::None;
      }
    }

    const double melt_target = prof.melt_snow ? 1.0 : 0.0;
    melt_weight = fs::lerpD(melt_weight, melt_target, identity_alpha);

    // Update normalized profile weights for dominant selection.
    const double rem = clampUnit(1.0 - w);
    for (double& pw : profile_weights_scratch_) {
      pw *= rem;
    }
    profile_weights_scratch_[zone.profile_index] += w;
  }

  // Select dominant profile from the final normalized weights.
  std::size_t best_idx = def_idx;
  double best_weight = profile_weights_scratch_[def_idx];
  for (std::size_t i = 0; i < profile_weights_scratch_.size(); ++i) {
    if (profile_weights_scratch_[i] > best_weight + 1e-9) {
      best_weight = profile_weights_scratch_[i];
      best_idx = i;
    }
  }
  b.dominant_profile_index = best_idx;
  b.dominant_weight = clampUnit(best_weight);

  // Seasonal modulation.
  const bool is_winter = (season_ == Season::Winter);
  const double snow_target = (is_winter && melt_weight < 0.5) ? 1.0 : 0.0;
  const double snow_alpha = clampUnit(1.0 - melt_weight);
  b.snow_cover = clampUnit(snow_target * snow_alpha);

  double sky_tint_mult = 1.0;
  double fog_scale_mult = 1.0;
  double sun_scale_mult = 1.0;
  Color season_zenith_shift(0x000000);
  Color season_horizon_shift(0x000000);
  double season_tint_mix = 0.0;

  switch (season_) {
    case Season::Spring:
      sky_tint_mult = 1.00;
      fog_scale_mult = 1.00;
      sun_scale_mult = 1.00;
      season_tint_mix = 0.0;
      break;
    case Season::Summer:
      sky_tint_mult = 0.85;
      fog_scale_mult = 1.10;
      sun_scale_mult = 1.08;
      season_zenith_shift = Color(0x1e62d0);
      season_horizon_shift = Color(0xe6f0fa);
      season_tint_mix = 0.12;
      break;
    case Season::Autumn:
      sky_tint_mult = 1.15;
      fog_scale_mult = 0.88;
      sun_scale_mult = 0.94;
      season_zenith_shift = Color(0x7a5d8c);
      season_horizon_shift = Color(0xe0b684);
      season_tint_mix = 0.22;
      break;
    case Season::Winter:
      sky_tint_mult = 1.25;
      fog_scale_mult = 0.84;
      sun_scale_mult = 0.78;
      season_zenith_shift = Color(0x5a7da8);
      season_horizon_shift = Color(0xd8e8f6);
      season_tint_mix = 0.25;
      break;
  }

  // Apply subtle seasonal color drift only when snow/tint is meaningful, so
  // neutral curves still feel distinct without overpowering biome palettes.
  if (season_tint_mix > 0.0) {
    const double w_shift = season_tint_mix * clampUnit(0.45 + 0.55 * b.sky_tint_strength);
    b.zenith_tint = blendColor(b.zenith_tint, season_zenith_shift, w_shift);
    b.horizon_tint = blendColor(b.horizon_tint, season_horizon_shift, w_shift);
  }
  if (is_winter && b.snow_cover > 0.0) {
    const Color frost_zenith(0x4a6f9c);
    const Color frost_horizon(0xd6e8f8);
    const Color frost_fog(0xd4e4f2);
    const Color frost_ground(0x9eb2c8);
    const double s = b.snow_cover;
    b.zenith_tint = blendColor(b.zenith_tint, frost_zenith, s * 0.35);
    b.horizon_tint = blendColor(b.horizon_tint, frost_horizon, s * 0.45);
    b.fog_tint = blendColor(b.fog_tint, frost_fog, s * 0.55);
    b.hemi_sky_tint = blendColor(b.hemi_sky_tint, frost_horizon, s * 0.35);
    b.hemi_ground_tint = blendColor(b.hemi_ground_tint, frost_ground, s * 0.55);
    b.particle_color = blendColor(b.particle_color, Color(0xf4f9ff), s * 0.65);
  }

  b.sky_tint_strength =
      clampUnit(b.sky_tint_strength * sky_tint_mult + 0.18 * b.snow_cover);
  b.fog_near_scale = std::max(0.05, b.fog_near_scale * fog_scale_mult);
  b.fog_far_scale = std::max(0.05, b.fog_far_scale * fog_scale_mult);
  b.sun_intensity_scale = std::max(0.0, b.sun_intensity_scale * sun_scale_mult);
  b.particle_density = clampUnit(b.particle_density + 0.12 * b.snow_cover);

  // Winter auto-snowflakes when ground snow accumulates and style is unset/Spores.
  if (b.snow_cover > 0.35 &&
      (b.ambient_style == BiomeAmbientStyle::None ||
       b.ambient_style == BiomeAmbientStyle::Spores)) {
    b.ambient_style = BiomeAmbientStyle::Snowflakes;
  }

  result.params.ambient_particle_color = b.particle_color;
  result.params.melt_snow = (melt_weight >= 0.5);
  result.params.ambient_style = b.ambient_style;
  return result;
}

BlendedBiomeAtmosphere BiomeAtmosphereField::sample(const Vector3& world_pos) const {
  const SampleResult res = computeSample(world_pos);
  last_sample_ = res.blended;
  return last_sample_;
}

void BiomeAtmosphereField::attachToScene(const std::shared_ptr<Scene>& scene) {
  if (!scene || !particle_mesh_) return;
  if (particle_mesh_->parent != scene.get()) {
    scene->add(particle_mesh_);
  }
}

bool BiomeAtmosphereField::isParticleMeshVisible() const noexcept {
  return particle_mesh_ != nullptr && particle_mesh_->visible;
}

BlendedBiomeAtmosphere BiomeAtmosphereField::update(double dt_s,
                                                    const Camera& camera,
                                                    const Vector3& focus_pos,
                                                    DayNightSky* sky,
                                                    double base_fog_near,
                                                    double base_fog_far) {
  double dt = 0.0;
  if (std::isfinite(dt_s) && dt_s > 0.0) {
    dt = std::min(dt_s, 0.25);
  }

  const SampleResult res = computeSample(focus_pos);
  last_sample_ = res.blended;
  const BlendedBiomeAtmosphere& s = res.blended;

  if (sky != nullptr) {
    if (!base_sky_captured_ || last_sky_ != sky) {
      base_sky_captured_ = true;
      last_sky_ = sky;
      last_sun_scale_ = 1.0;
      last_hemi_scale_ = 1.0;
      if (sky->sun && std::isfinite(sky->sun->intensity) && sky->sun->intensity > 0.0) {
        base_sun_intensity_ = sky->sun->intensity;
      } else {
        base_sun_intensity_ = 3.2;
      }
      if (sky->hemi && std::isfinite(sky->hemi->intensity) && sky->hemi->intensity > 0.0) {
        base_hemi_intensity_ = sky->hemi->intensity;
      } else {
        base_hemi_intensity_ = 1.2;
      }
    } else {
      // Detect external DayNightSky updates (e.g. setPreset / setSun) so we
      // always scale fresh baseline intensities instead of stale ones.
      if (sky->sun && std::isfinite(sky->sun->intensity) &&
          std::fabs(sky->sun->intensity - base_sun_intensity_ * last_sun_scale_) > 1e-3) {
        base_sun_intensity_ = sky->sun->intensity;
      }
      if (sky->hemi && std::isfinite(sky->hemi->intensity) &&
          std::fabs(sky->hemi->intensity - base_hemi_intensity_ * last_hemi_scale_) > 1e-3) {
        base_hemi_intensity_ = sky->hemi->intensity;
      }
    }

    const double sky_tint = clampUnit(s.sky_tint_strength);
    const double fog_near_scale = std::max(0.05, safeDouble(s.fog_near_scale, 1.0));
    const double fog_far_scale = std::max(0.05, safeDouble(s.fog_far_scale, 1.0));
    const double sun_scale = std::max(0.0, safeDouble(s.sun_intensity_scale, 1.0));
    const double snow = clampUnit(s.snow_cover);

    const Color hour_tint =
        (s.snow_cover > 0.05) ? blendColor(s.horizon_tint, Color(0xe2eef8), 0.35)
                              : safeColor(s.horizon_tint);
    const double fog_tint_amount = clampUnit(sky_tint * 0.90 + 0.30 * snow);

    // Blend DayNightSky zenith & horizon preserving nighttime luminance.
    if (sky->uZenith) {
      Color& zenith_u = std::get<Color>(sky->uZenith->value);
      if (std::isfinite(zenith_u.r) && std::isfinite(zenith_u.g) && std::isfinite(zenith_u.b)) {
        const double lum_sq =
            zenith_u.r * zenith_u.r + zenith_u.g * zenith_u.g + zenith_u.b * zenith_u.b;
        const double dark_preserve =
            1.0 - 0.55 * (1.0 - safeSmoothstep(0.05, 1.0, lum_sq / kDefaultZenithScalarSq));
        const double amount = clampUnit(sky_tint * dark_preserve);
        zenith_u = blendColor(zenith_u, s.zenith_tint, amount);
      }
    }
    if (sky->uHorizon) {
      Color& horizon_u = std::get<Color>(sky->uHorizon->value);
      if (std::isfinite(horizon_u.r) && std::isfinite(horizon_u.g) &&
          std::isfinite(horizon_u.b)) {
        horizon_u = blendColor(horizon_u, hour_tint, clampUnit(sky_tint * 0.85));
      }
    }

    // Modulate directional sun intensity.
    if (sky->sun) {
      const double cur_scale = sun_scale;
      const double base_sun =
          (std::isfinite(base_sun_intensity_) && base_sun_intensity_ > 0.0)
              ? base_sun_intensity_
              : 3.2;
      sky->sun->intensity = fs::clampD(base_sun * cur_scale, 0.0, 16.0);
      last_sun_scale_ = cur_scale;
    }

    // Modulate hemisphere light colors & slight snow bounce intensity.
    if (sky->hemi) {
      const double hemi_scale = 1.0 + 0.18 * snow;
      const double base_hemi =
          (std::isfinite(base_hemi_intensity_) && base_hemi_intensity_ > 0.0)
              ? base_hemi_intensity_
              : 1.2;
      sky->hemi->intensity = fs::clampD(base_hemi * hemi_scale, 0.05, 8.0);
      last_hemi_scale_ = hemi_scale;

      if (std::isfinite(sky->hemi->color.r) && std::isfinite(sky->hemi->color.g) &&
          std::isfinite(sky->hemi->color.b)) {
        sky->hemi->color = blendColor(sky->hemi->color, s.hemi_sky_tint, clampUnit(sky_tint * 0.75));
      }
      if (std::isfinite(sky->hemi->groundColor.r) && std::isfinite(sky->hemi->groundColor.g) &&
          std::isfinite(sky->hemi->groundColor.b)) {
        sky->hemi->groundColor =
            blendColor(sky->hemi->groundColor, s.hemi_ground_tint, clampUnit(sky_tint * 0.65));
      }
    }

    // Modulate fog color and distance range.
    const double safe_near = (std::isfinite(base_fog_near) && base_fog_near > 0.0)
                                 ? base_fog_near
                                 : 32.0;
    const double safe_far = (std::isfinite(base_fog_far) && base_fog_far > 0.0)
                                ? base_fog_far
                                : 160.0;
    if (sky->fog) {
      Color fog_base = safeColor(sky->fog->color);
      if (sky->uHorizon) {
        const Color& current_horizon = std::get<Color>(sky->uHorizon->value);
        if (std::isfinite(current_horizon.r) && std::isfinite(current_horizon.g) &&
            std::isfinite(current_horizon.b)) {
          fog_base = current_horizon;
        }
      }
      sky->fog->color =
          blendColor(fog_base, (s.snow_cover > 0.05) ? s.fog_tint : hour_tint, fog_tint_amount);
      const double fn = fs::clampD(safe_near * fog_near_scale, 1.0, 400.0);
      const double ff = fs::clampD(safe_far * fog_far_scale, fn + 4.0, 2000.0);
      sky->fog->near = fn;
      sky->fog->far = ff;
    }
  }

  updateAmbientParticles(dt, camera, s, res.params);
  return s;
}

void BiomeAtmosphereField::updateAmbientParticles(double dt,
                                                  const Camera& camera,
                                                  const BlendedBiomeAtmosphere& sample,
                                                  const SampleParams& params) {
  if (!particle_mesh_ || !particle_mesh_->geometry) return;

  const BiomeAmbientStyle style = params.ambient_style;
  const bool switching_style = (style != particle_style_) || particle_states_.empty();
  if (switching_style) {
    particle_style_ = style;
    particle_states_.resize(kAmbientParticleCount);
    for (size_t i = 0; i < kAmbientParticleCount; ++i) {
      AmbientParticle& d = particle_states_[i];
      const bool is_spore = (particle_style_ == BiomeAmbientStyle::Spores);
      const bool is_snow = (particle_style_ == BiomeAmbientStyle::Snowflakes);
      const bool is_dust = (particle_style_ == BiomeAmbientStyle::StoneDust);
      const bool is_mote = (particle_style_ == BiomeAmbientStyle::ArcaneMotes);
      const bool is_ember = (particle_style_ == BiomeAmbientStyle::FoundryEmbers);
      const bool is_spark = (particle_style_ == BiomeAmbientStyle::Sparks);
      const bool is_ash = (particle_style_ == BiomeAmbientStyle::RiftAsh);

      double y_lo = kParticleBoxMinY;
      double y_hi = kParticleBoxMaxY;
      if (is_spore) {
        y_lo = -1.5;
        y_hi = 4.5;
      } else if (is_mote) {
        y_lo = -2.5;
        y_hi = 7.0;
      } else if (is_ember || is_spark || is_ash) {
        y_lo = -2.5;
        y_hi = 6.5;
      } else if (is_dust) {
        y_lo = -2.0;
        y_hi = 4.0;
      }

      d.offset.set(-kParticleBoxXZ + nextUniform01() * (kParticleBoxXZ * 2.0),
                   y_lo + nextUniform01() * (y_hi - y_lo),
                   -kParticleBoxXZ + nextUniform01() * (kParticleBoxXZ * 2.0));
      d.phase = nextUniform01() * 6.283185307179586;
      d.speed_scale = 0.75 + nextUniform01() * 0.55;
      d.seed = nextUniform01();

      if (is_spore) {
        d.velocity.set((nextUniform01() - 0.5) * 0.45,
                       0.04 + nextUniform01() * 0.12,
                       (nextUniform01() - 0.5) * 0.45);
        d.length_m = 0.07 + nextUniform01() * 0.08;
        d.size_m = 0.05;
      } else if (is_spark) {
        d.velocity.set((nextUniform01() - 0.35) * 4.5,
                       -(4.5 + nextUniform01() * 5.5),
                       (nextUniform01() - 0.35) * 4.5);
        d.length_m = 0.24 + nextUniform01() * 0.32;
        d.size_m = 0.06;
      } else if (is_mote) {
        d.velocity.set((nextUniform01() - 0.5) * 0.35,
                       0.65 + nextUniform01() * 0.85,
                       (nextUniform01() - 0.5) * 0.35);
        d.length_m = 0.12 + nextUniform01() * 0.16;
        d.size_m = 0.07;
      } else if (is_dust) {
        d.velocity.set(2.6 + nextUniform01() * 2.8,
                       (nextUniform01() - 0.5) * 0.25,
                       (nextUniform01() - 0.45) * 1.2);
        d.length_m = 0.22 + nextUniform01() * 0.32;
        d.size_m = 0.09;
      } else if (is_ember) {
        d.velocity.set((nextUniform01() - 0.5) * 0.5,
                       1.1 + nextUniform01() * 1.45,
                       (nextUniform01() - 0.5) * 0.5);
        d.length_m = 0.11 + nextUniform01() * 0.17;
        d.size_m = 0.65;
      } else if (is_snow) {
        d.velocity.set((nextUniform01() - 0.5) * 0.9,
                       -(0.65 + nextUniform01() * 0.75),
                       (nextUniform01() - 0.5) * 0.9);
        d.length_m = 0.06 + nextUniform01() * 0.07;
        d.size_m = 0.07;
      } else if (is_ash) {
        d.velocity.set((nextUniform01() - 0.5) * 1.1,
                       1.2 + nextUniform01() * 1.6,
                       (nextUniform01() - 0.5) * 1.1);
        d.length_m = 0.15 + nextUniform01() * 0.24;
        d.size_m = 0.9;
      } else {
        d.velocity.set((nextUniform01() - 0.5) * 0.6,
                       0.1 + nextUniform01() * 0.2,
                       (nextUniform01() - 0.5) * 0.6);
        d.length_m = 0.09 + nextUniform01() * 0.09;
        d.size_m = 0.05;
      }
    }
  }

  const double density = clampUnit(sample.particle_density);
  const size_t active_count =
      std::min(particle_states_.size(), static_cast<size_t>(particle_states_.size() * density));
  if (active_count == 0u) {
    particle_mesh_->visible = false;
    particle_mesh_->geometry->setDrawRange(0, 0);
    return;
  }

  particle_sim_time_ += dt;
  const double t = particle_sim_time_;

  const double cam_x = safeDouble(camera.position.x);
  const double cam_y = safeDouble(camera.position.y);
  const double cam_z = safeDouble(camera.position.z);

  const Color base_col = safeColor(params.ambient_particle_color);
  const float base_r = safeUnitFloat(base_col.r);
  const float base_g = safeUnitFloat(base_col.g);
  const float base_b = safeUnitFloat(base_col.b);

  line_pos_.resize(active_count * 6u);
  line_col_.resize(active_count * 6u);
  size_t out_idx = 0;

  for (size_t i = 0; i < particle_states_.size(); ++i) {
    AmbientParticle& p = particle_states_[i];

    Vector3 vel = p.velocity;
    double seg_len = p.length_m;
    float cr = base_r;
    float cg = base_g;
    float cb = base_b;

    switch (style) {
      case BiomeAmbientStyle::Spores: {
        // Gentle floating horizontal drift + slight vertical bob.
        const double bob = std::sin(t * 1.4 + p.phase) * 0.14;
        vel.y = p.velocity.y + bob;
        seg_len *= 0.85;
        cr = safeUnitFloat(base_col.r * (0.82 + 0.25 * wave01(p.phase, p.seed, t, 1.7, 1.0)));
        cg = safeUnitFloat(base_col.g * (0.95 + 0.20 * wave01(p.phase, p.seed, t, 2.1, 1.5)));
        cb = safeUnitFloat(base_col.b * (0.85 + 0.25 * wave01(p.phase, p.seed, t, 1.3, 0.7)));
        break;
      }
      case BiomeAmbientStyle::Sparks: {
        // Fast diagonal downward crackle streaks with flicker.
        const double flicker = (std::sin(t * 23.0 + p.phase * 7.0) > -0.15) ? 1.0 : 0.25;
        vel.x *= 1.0 + 0.25 * std::sin(t * 9.0 + p.phase);
        seg_len *= 1.0 + 0.45 * wave01(p.phase, p.seed, t, 17.0, 2.0);
        cr = safeUnitFloat(base_col.r * flicker);
        cg = safeUnitFloat(base_col.g * flicker);
        cb = safeUnitFloat(base_col.b * flicker);
        break;
      }
      case BiomeAmbientStyle::ArcaneMotes: {
        // Rising vertical luminous motes.
        vel.x = p.velocity.x * 0.35 + std::sin(t * 1.1 + p.phase) * 0.22;
        vel.z = p.velocity.z * 0.35 + std::cos(t * 0.9 + p.phase) * 0.22;
        const double glow = 0.72 + 0.42 * wave01(p.phase, p.seed, t, 2.6, 1.2);
        cr = safeUnitFloat(base_col.r * glow);
        cg = safeUnitFloat(base_col.g * glow);
        cb = safeUnitFloat(base_col.b * glow);
        break;
      }
      case BiomeAmbientStyle::StoneDust: {
        // Blowing horizontal wind grit.
        vel.y = p.velocity.y + std::sin(t * 3.2 + p.phase) * 0.28;
        seg_len *= 1.0 + 0.25 * wave01(p.phase, p.seed, t, 4.0, 1.0);
        const double shade = 0.70 + 0.30 * wave01(p.phase, p.seed, t, 1.8, 0.6);
        cr = safeUnitFloat(base_col.r * shade);
        cg = safeUnitFloat(base_col.g * shade);
        cb = safeUnitFloat(base_col.b * shade);
        break;
      }
      case BiomeAmbientStyle::FoundryEmbers: {
        // Rising glowing embers with swirl.
        vel.x = p.velocity.x + std::sin(t * 2.4 + p.phase) * 0.85;
        vel.z = p.velocity.z + std::cos(t * 2.1 + p.phase * 1.3) * 0.85;
        const double heat = 0.65 + 0.55 * wave01(p.phase, p.seed, t, 5.2, 1.4);
        cr = safeUnitFloat(base_col.r * (0.85 + 0.30 * heat));
        cg = safeUnitFloat(base_col.g * (0.55 + 0.55 * heat));
        cb = safeUnitFloat(base_col.b * (0.40 + 0.35 * heat));
        break;
      }
      case BiomeAmbientStyle::Snowflakes: {
        // Gentle drifting snowfall.
        vel.x = p.velocity.x + std::sin(t * 0.9 + p.phase) * 0.35;
        vel.z = p.velocity.z + std::cos(t * 0.8 + p.phase) * 0.35;
        const double sparkle = 0.82 + 0.22 * wave01(p.phase, p.seed, t, 1.6, 1.0);
        cr = safeUnitFloat(base_col.r * sparkle);
        cg = safeUnitFloat(base_col.g * sparkle);
        cb = safeUnitFloat(base_col.b * sparkle);
        break;
      }
      case BiomeAmbientStyle::RiftAsh: {
        // Turbulent upward crimson-violet ash streaks.
        vel.x = p.velocity.x * 0.6 + std::sin(t * 2.8 + p.phase) * 1.15;
        vel.z = p.velocity.z * 0.6 + std::cos(t * 2.3 + p.phase) * 1.15;
        seg_len *= 1.0 + 0.30 * wave01(p.phase, p.seed, t, 3.7, 2.1);
        const double pulse = 0.65 + 0.45 * wave01(p.phase, p.seed, t, 2.2, 0.8);
        cr = safeUnitFloat(base_col.r * (0.95 + 0.20 * pulse));
        cg = safeUnitFloat(base_col.g * 0.55 * pulse);
        cb = safeUnitFloat(base_col.b * (0.85 + 0.30 * pulse));
        break;
      }
      case BiomeAmbientStyle::None:
      default:
        // Subtle ambient dust drift.
        vel.y = p.velocity.y + std::sin(t * 1.2 + p.phase) * 0.10;
        cr = safeUnitFloat(base_col.r * 0.75);
        cg = safeUnitFloat(base_col.g * 0.75);
        cb = safeUnitFloat(base_col.b * 0.75);
        break;
    }

    double y_lo = kParticleBoxMinY;
    double y_hi = kParticleBoxMaxY;
    if (style == BiomeAmbientStyle::Spores) {
      y_lo = -1.5;
      y_hi = 4.5;
    } else if (style == BiomeAmbientStyle::ArcaneMotes) {
      y_lo = -2.5;
      y_hi = 7.0;
    } else if (style == BiomeAmbientStyle::FoundryEmbers ||
               style == BiomeAmbientStyle::Sparks ||
               style == BiomeAmbientStyle::RiftAsh) {
      y_lo = -2.5;
      y_hi = 6.5;
    } else if (style == BiomeAmbientStyle::StoneDust) {
      y_lo = -2.0;
      y_hi = 4.0;
    }

    const double safe_speed = std::isfinite(p.speed_scale) ? std::clamp(p.speed_scale, 0.25, 2.0) : 1.0;
    const double vx = std::isfinite(vel.x) ? (vel.x * safe_speed) : 0.0;
    const double vy = std::isfinite(vel.y) ? (vel.y * safe_speed) : 0.0;
    const double vz = std::isfinite(vel.z) ? (vel.z * safe_speed) : 0.0;

    if (dt > 0.0) {
      p.offset.x = wrapRange(p.offset.x + vx * dt, -kParticleBoxXZ, kParticleBoxXZ);
      p.offset.y = wrapRange(p.offset.y + vy * dt, y_lo, y_hi);
      p.offset.z = wrapRange(p.offset.z + vz * dt, -kParticleBoxXZ, kParticleBoxXZ);
    }

    if (i >= active_count) continue;

    const double speed = std::sqrt(vx * vx + vy * vy + vz * vz);
    double dir_x = 0.0;
    double dir_y = 1.0;
    double dir_z = 0.0;
    if (speed > 1e-6) {
      const double inv = 1.0 / speed;
      dir_x = vx * inv;
      dir_y = vy * inv;
      dir_z = vz * inv;
    }

    const double len = std::clamp(seg_len, 0.02, 1.25);
    const double px = safeDouble(cam_x + p.offset.x);
    const double py = safeDouble(cam_y + p.offset.y);
    const double pz = safeDouble(cam_z + p.offset.z);
    const double qx = safeDouble(px - dir_x * len);
    const double qy = safeDouble(py - dir_y * len);
    const double qz = safeDouble(pz - dir_z * len);

    line_pos_[out_idx] = static_cast<float>(px);
    line_pos_[out_idx + 1] = static_cast<float>(py);
    line_pos_[out_idx + 2] = static_cast<float>(pz);
    line_pos_[out_idx + 3] = static_cast<float>(qx);
    line_pos_[out_idx + 4] = static_cast<float>(qy);
    line_pos_[out_idx + 5] = static_cast<float>(qz);

    // Tail endpoint fades smoothly toward black for soft additive glow.
    line_col_[out_idx] = std::isfinite(cr) ? std::clamp(cr, 0.0f, 1.0f) : 1.0f;
    line_col_[out_idx + 1] = std::isfinite(cg) ? std::clamp(cg, 0.0f, 1.0f) : 1.0f;
    line_col_[out_idx + 2] = std::isfinite(cb) ? std::clamp(cb, 0.0f, 1.0f) : 1.0f;
    line_col_[out_idx + 3] = line_col_[out_idx] * 0.25f;
    line_col_[out_idx + 4] = line_col_[out_idx + 1] * 0.25f;
    line_col_[out_idx + 5] = line_col_[out_idx + 2] * 0.25f;

    out_idx += 6u;
  }

  if (particle_mesh_->geometry) {
    if (const AttrPtr pos_attr = particle_mesh_->geometry->getAttribute("position")) {
      pos_attr->f32 = line_pos_;
      pos_attr->needsUpdate();
      const size_t vert_count = pos_attr->count();
      particle_mesh_->geometry->setDrawRange(0, static_cast<int>(vert_count));
      particle_mesh_->geometry->computeBoundingSphere();
    }
    if (const AttrPtr col_attr = particle_mesh_->geometry->getAttribute("color")) {
      col_attr->f32 = line_col_;
      col_attr->needsUpdate();
    }
    particle_mesh_->visible = true;
    if (particle_mesh_->material) {
      particle_mesh_->material->opacity = fs::clampD(0.30 + 0.55 * density, 0.15, 0.90);
    }
  }
}

double BiomeAtmosphereField::nextUniform01() noexcept {
  std::uint64_t x = rng_state_;
  if (x == 0u) {
    x = 0xB107E5EA50F12345ULL;
  }
  x ^= x >> 12;
  x ^= x << 25;
  x ^= x >> 27;
  rng_state_ = x;
  const std::uint64_t bits = x * 0x2545F4914F6CDD1DULL;
  return static_cast<double>(bits >> 11) * (1.0 / 9007199254740992.0);
}

}  // namespace fs::env
