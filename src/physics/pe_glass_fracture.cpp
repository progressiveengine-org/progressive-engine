// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_glass_fracture.h"

#include <algorithm>
#include <cmath>

namespace pe::physics {

namespace {

constexpr double kPiG = 3.14159265358979323846;
constexpr double kGravityG = 9.81;

inline std::uint8_t clampU8(double v) noexcept {
  if (v <= 0.0) return 0u;
  if (v >= 255.0) return 255u;
  return static_cast<std::uint8_t>(std::lround(v));
}

inline double hashNoise(int x, int y, int seed) noexcept {
  std::uint32_t h = static_cast<std::uint32_t>(x * 374761393 + y * 668265263 + seed * 1442695041);
  h = (h ^ (h >> 13u)) * 1274126177u;
  h ^= (h >> 16u);
  return static_cast<double>(h & 0xFFFFu) / 65535.0;
}

}  // namespace

GlassRegime parseGlassRegime(std::string_view name) noexcept {
  if (name == "tempered_esg" || name == "esg" || name == "tempered" || name == "side_glass") {
    return GlassRegime::TemperedESG;
  }
  if (name == "annealed_float" || name == "float" || name == "architectural" || name == "building") {
    return GlassRegime::AnnealedFloat;
  }
  return GlassRegime::LaminatedPVB;
}

double GlassFractureMesh::analyticalGriffithStressMpa(
    double k_ic_mpa_sqrtm, double flaw_um, double geom_y) noexcept {
  const double a_m = std::max(1e-9, flaw_um * 1e-6);
  return k_ic_mpa_sqrtm / (std::max(0.1, geom_y) * std::sqrt(kPiG * a_m));
}

GlassFractureMesh::GlassFractureMesh(const GlassPaneConfig& cfg) {
  configure(cfg);
}

void GlassFractureMesh::configure(const GlassPaneConfig& cfg) {
  cfg_ = cfg;
  cfg_.width_m = std::clamp(cfg_.width_m, 0.12, 8.0);
  cfg_.height_m = std::clamp(cfg_.height_m, 0.12, 5.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 2.0, 40.0);
  cfg_.esg_cube_count = std::clamp(cfg_.esg_cube_count, 40, 320);
  cfg_.float_shard_count = std::clamp(cfg_.float_shard_count, 8, 48);
  cfg_.tex_width = (cfg_.tex_width <= 0) ? 0 : std::clamp(cfg_.tex_width, 64, 1024);
  cfg_.tex_height = (cfg_.tex_height <= 0) ? 0 : std::clamp(cfg_.tex_height, 64, 1024);
  reset();
}

void GlassFractureMesh::reset() {
  stats_ = {};
  stats_.regime = cfg_.regime;
  strikes_.clear();
  crack_segs_.clear();
  cubes_.clear();
  crumbs_.clear();
  shards_.clear();
  max_racking_mm_ = 0.0;
  rng_state_ = static_cast<std::uint64_t>(cfg_.seed) * 6364136223846793005ULL + 1442695040888963407ULL;
  initTextureBuffer();
}

double GlassFractureMesh::nextRand() noexcept {
  rng_state_ ^= rng_state_ >> 12u;
  rng_state_ ^= rng_state_ << 25u;
  rng_state_ ^= rng_state_ >> 27u;
  const std::uint64_t r = rng_state_ * 2685821657736338717ULL;
  return static_cast<double>((r >> 11u) & 0x1FFFFFULL) / static_cast<double>(0x200000ULL);
}

void GlassFractureMesh::initTextureBuffer() {
  if (cfg_.regime == GlassRegime::LaminatedPVB && cfg_.tex_width > 0 && cfg_.tex_height > 0) {
    tex_w_ = cfg_.tex_width;
    tex_h_ = cfg_.tex_height;
    rgba8_.resize(static_cast<std::size_t>(tex_w_) * static_cast<std::size_t>(tex_h_) * 4u);
    for (std::size_t i = 0; i < rgba8_.size(); i += 4u) {
      rgba8_[i + 0u] = 0u;    // R = crack opacity (0 = intact crystal clear)
      rgba8_[i + 1u] = 128u;  // G = normal_x (128 = 0.0 flat)
      rgba8_[i + 2u] = 128u;  // B = normal_y (128 = 0.0 flat)
      rgba8_[i + 3u] = 255u;  // A = PVB cutout mask (255 = solid retained glass)
    }
    tex_dirty_ = true;
  } else {
    tex_w_ = 0;
    tex_h_ = 0;
    rgba8_.clear();
    tex_dirty_ = false;
  }
}

void GlassFractureMesh::uvToWorld(double u, double v, double out_offset_m,
                                  double& out_x, double& out_y, double& out_z) const noexcept {
  const double lx = (u - 0.5) * cfg_.width_m;
  const double ly = (v - 0.5) * cfg_.height_m;
  const double crown = (cfg_.crown_depth_m > 0.0)
                           ? (cfg_.crown_depth_m * (1.0 - 4.0 * (u - 0.5) * (u - 0.5)))
                           : 0.0;
  const double lz = crown + out_offset_m;
  const auto& t = cfg_.transform;
  out_x = t.ox + lx * t.rx + ly * t.ux + lz * t.nx;
  out_y = t.oy + lx * t.ry + ly * t.uy + lz * t.ny;
  out_z = t.oz + lx * t.rz + ly * t.uz + lz * t.nz;
}

bool GlassFractureMesh::hasActiveDebris() const noexcept {
  for (const auto& c : cubes_) {
    if (c.active && !c.settled) return true;
  }
  for (const auto& s : shards_) {
    if (s.active && s.detached) return true;
  }
  return false;
}

void GlassFractureMesh::drawCrackLineRgba8(
    double u0, double v0, double u1, double v1, double width_px, double strength) {
  if (tex_w_ <= 0 || tex_h_ <= 0 || rgba8_.empty()) return;
  const double x0 = u0 * static_cast<double>(tex_w_ - 1);
  const double y0 = v0 * static_cast<double>(tex_h_ - 1);
  const double x1 = u1 * static_cast<double>(tex_w_ - 1);
  const double y1 = v1 * static_cast<double>(tex_h_ - 1);
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double len = std::hypot(dx, dy);
  if (len < 0.25) return;

  // Unit perpendicular bevel normal (creates metallic/crystalline facet glint across crack line!)
  const double pnx = -dy / len;
  const double pny = dx / len;
  const int steps = static_cast<int>(std::ceil(len * 1.4));
  const int rad = std::max(1, static_cast<int>(std::ceil(width_px)));

  for (int si = 0; si <= steps; ++si) {
    const double t = static_cast<double>(si) / static_cast<double>(std::max(1, steps));
    const double cx = x0 + dx * t;
    const double cy = y0 + dy * t;
    const int icx = static_cast<int>(std::floor(cx));
    const int icy = static_cast<int>(std::floor(cy));
    for (int oy = -rad; oy <= rad; ++oy) {
      const int py = icy + oy;
      if (py < 0 || py >= tex_h_) continue;
      for (int ox = -rad; ox <= rad; ++ox) {
        const int px = icx + ox;
        if (px < 0 || px >= tex_w_) continue;
        const double d_signed = (static_cast<double>(px) - cx) * pnx + (static_cast<double>(py) - cy) * pny;
        const double d_abs = std::abs(d_signed);
        if (d_abs > width_px + 0.75) continue;
        const double falloff = std::clamp(1.0 - d_abs / (width_px + 0.75), 0.0, 1.0);
        const double alpha_add = falloff * falloff * strength * 255.0;
        const std::size_t idx = (static_cast<std::size_t>(py) * static_cast<std::size_t>(tex_w_) +
                                 static_cast<std::size_t>(px)) * 4u;
        const double cur_r = static_cast<double>(rgba8_[idx + 0u]);
        if (alpha_add > cur_r) {
          rgba8_[idx + 0u] = clampU8(alpha_add);
          const double side = (d_signed >= 0.0) ? 1.0 : -1.0;
          const double n_scale = 0.78 * falloff * strength;
          rgba8_[idx + 1u] = clampU8(128.0 + side * pnx * n_scale * 120.0);
          rgba8_[idx + 2u] = clampU8(128.0 + side * pny * n_scale * 120.0);
        }
      }
    }
  }
}

void GlassFractureMesh::stampHertzCoreRgba8(
    double cu, double cv, double radius_u, double strength, bool punch_hole) {
  if (tex_w_ <= 0 || tex_h_ <= 0 || rgba8_.empty()) return;
  const double aspect = cfg_.width_m / std::max(0.1, cfg_.height_m);
  const double radius_v = radius_u * aspect;
  const int x_min = std::max(0, static_cast<int>(std::floor((cu - radius_u * 2.2) * tex_w_)));
  const int x_max = std::min(tex_w_ - 1, static_cast<int>(std::ceil((cu + radius_u * 2.2) * tex_w_)));
  const int y_min = std::max(0, static_cast<int>(std::floor((cv - radius_v * 2.2) * tex_h_)));
  const int y_max = std::min(tex_h_ - 1, static_cast<int>(std::ceil((cv + radius_v * 2.2) * tex_h_)));

  for (int py = y_min; py <= y_max; ++py) {
    const double v = static_cast<double>(py) / static_cast<double>(std::max(1, tex_h_ - 1));
    for (int px = x_min; px <= x_max; ++px) {
      const double u = static_cast<double>(px) / static_cast<double>(std::max(1, tex_w_ - 1));
      const double du = (u - cu) / std::max(1e-4, radius_u);
      const double dv = (v - cv) / std::max(1e-4, radius_v);
      const double r = std::hypot(du, dv);
      const double ang = std::atan2(dv, du);
      const double jag = 1.0 + 0.22 * std::sin(ang * 7.0) + 0.14 * std::cos(ang * 13.0);
      const double r_eff = r / jag;
      if (r_eff > 1.85) continue;

      const std::size_t idx = (static_cast<std::size_t>(py) * static_cast<std::size_t>(tex_w_) +
                               static_cast<std::size_t>(px)) * 4u;
      if (punch_hole && r_eff < 0.72) {
        // Genuine PVB punch-through hole: alpha cutout drops to 0 inside torn aperture!
        const double edge_soft = std::clamp((r_eff - 0.54) / 0.18, 0.0, 1.0);
        rgba8_[idx + 3u] = std::min(rgba8_[idx + 3u], clampU8(edge_soft * 255.0));
        rgba8_[idx + 0u] = std::max(rgba8_[idx + 0u], clampU8(230.0 * edge_soft));
      } else {
        // Milky pulverized Hertzian cone + crushed inner glass ring
        const double frost = std::exp(-r_eff * r_eff * 1.45) * strength;
        const double grain = 0.78 + 0.22 * hashNoise(px, py, 17);
        const double val = std::min(255.0, frost * grain * 255.0);
        if (val > static_cast<double>(rgba8_[idx + 0u])) {
          rgba8_[idx + 0u] = clampU8(val);
          const double inv_r = 1.0 / std::max(0.08, r);
          rgba8_[idx + 1u] = clampU8(128.0 + (du * inv_r) * frost * 95.0);
          rgba8_[idx + 2u] = clampU8(128.0 + (dv * inv_r) * frost * 95.0);
        }
      }
    }
  }
}

void GlassFractureMesh::rasterizeStrikeToRgba8(const GlassStrikeRecord& st, int strike_idx) {
  const double aspect = cfg_.width_m / std::max(0.1, cfg_.height_m);
  const double e_norm = std::clamp(std::sqrt(std::max(1.0, st.energy_j) / 140.0), 0.28, 1.55);
  const double max_ru = std::clamp(0.11 + 0.30 * e_norm, 0.12, 0.58);
  const double core_ru = std::clamp(st.radius_m / cfg_.width_m + 0.025 * e_norm, 0.024, 0.11);

  stampHertzCoreRgba8(st.u, st.v, core_ru, std::min(1.0, 0.70 + 0.30 * e_norm), st.perforated_pvb);

  const int n_spokes = std::clamp(static_cast<int>(12 + 10.0 * e_norm), 12, 24);
  const int n_rings = std::clamp(static_cast<int>(3 + 4.0 * e_norm), 3, 7);

  // Store spoke angles so concentric rings bridge cleanly between adjacent spokes (authentic spiderweb!)
  std::vector<double> spoke_ang;
  std::vector<double> spoke_len;
  spoke_ang.reserve(static_cast<std::size_t>(n_spokes));
  spoke_len.reserve(static_cast<std::size_t>(n_spokes));

  for (int si = 0; si < n_spokes; ++si) {
    const double base_a = (2.0 * kPiG * static_cast<double>(si)) / static_cast<double>(n_spokes) +
                          static_cast<double>(strike_idx) * 0.43;
    const double a = base_a + (nextRand() - 0.5) * (1.15 / static_cast<double>(n_spokes));
    const double len_u = max_ru * (0.58 + 0.56 * nextRand());
    spoke_ang.push_back(a);
    spoke_len.push_back(len_u);

    // Multi-segment jagged radial fracture arm with Yoffe bifurcation branch at 55% radius!
    double pu = st.u;
    double pv = st.v;
    const int segs = 5;
    for (int k = 1; k <= segs; ++k) {
      const double f = static_cast<double>(k) / static_cast<double>(segs);
      const double jitter = (nextRand() - 0.5) * 0.11 * f;
      const double nu = std::clamp(st.u + std::cos(a + jitter) * len_u * f, 0.005, 0.995);
      const double nv = std::clamp(st.v + std::sin(a + jitter) * len_u * aspect * f, 0.005, 0.995);
      const double w_px = (k <= 2) ? 1.85 : 1.15;
      const double str = std::clamp(1.05 - 0.35 * f, 0.52, 1.0);
      drawCrackLineRgba8(pu, pv, nu, nv, w_px, str);
      if (crack_segs_.size() < 420u) {
        crack_segs_.push_back(GlassCrackSeg2D{
            static_cast<float>(pu), static_cast<float>(pv),
            static_cast<float>(nu), static_cast<float>(nv),
            static_cast<float>(str), false});
      }
      // Yoffe dynamic crack bifurcation (~28 deg fork) on primary radial arms!
      if (k == 3 && (si % 2 == 0)) {
        const double b_sign = (si % 4 == 0) ? 1.0 : -1.0;
        const double ba = a + b_sign * (0.38 + 0.22 * nextRand());
        const double bl = len_u * (0.34 + 0.22 * nextRand());
        const double bu = std::clamp(nu + std::cos(ba) * bl, 0.005, 0.995);
        const double bv = std::clamp(nv + std::sin(ba) * bl * aspect, 0.005, 0.995);
        drawCrackLineRgba8(nu, nv, bu, bv, 1.05, 0.74);
        if (crack_segs_.size() < 420u) {
          crack_segs_.push_back(GlassCrackSeg2D{
              static_cast<float>(nu), static_cast<float>(nv),
              static_cast<float>(bu), static_cast<float>(bv),
              0.74f, false});
        }
      }
      pu = nu;
      pv = nv;
    }
  }

  // Concentric staggered hoop rings bridging adjacent radial spokes!
  for (int ri = 0; ri < n_rings; ++ri) {
    const double rf_base = 0.14 + 0.72 * (static_cast<double>(ri + 1) / static_cast<double>(n_rings + 1));
    for (int si = 0; si < n_spokes; ++si) {
      const int sj = (si + 1) % n_spokes;
      const double r_a = std::min(spoke_len[static_cast<std::size_t>(si)], max_ru) *
                         (rf_base + (nextRand() - 0.5) * 0.06);
      const double r_b = std::min(spoke_len[static_cast<std::size_t>(sj)], max_ru) *
                         (rf_base + (nextRand() - 0.5) * 0.06);
      if (ri >= 2 && nextRand() < 0.22) continue;  // Organic staggered breaks in outer rings
      const double u0 = std::clamp(st.u + std::cos(spoke_ang[static_cast<std::size_t>(si)]) * r_a, 0.005, 0.995);
      const double v0 = std::clamp(st.v + std::sin(spoke_ang[static_cast<std::size_t>(si)]) * r_a * aspect, 0.005, 0.995);
      const double u1 = std::clamp(st.u + std::cos(spoke_ang[static_cast<std::size_t>(sj)]) * r_b, 0.005, 0.995);
      const double v1 = std::clamp(st.v + std::sin(spoke_ang[static_cast<std::size_t>(sj)]) * r_b * aspect, 0.005, 0.995);
      const double str = std::clamp(0.92 - 0.10 * static_cast<double>(ri), 0.48, 0.95);
      drawCrackLineRgba8(u0, v0, u1, v1, 1.25, str);
      if (crack_segs_.size() < 420u) {
        crack_segs_.push_back(GlassCrackSeg2D{
            static_cast<float>(u0), static_cast<float>(v0),
            static_cast<float>(u1), static_cast<float>(v1),
            static_cast<float>(str), true});
      }
    }
  }

  tex_dirty_ = true;
}

void GlassFractureMesh::recomputeObscuration() {
  if (cfg_.regime == GlassRegime::TemperedESG) {
    stats_.driver_obscuration_01 = stats_.shattered ? (cfg_.window_tint_film ? 0.72 : 0.08) : 0.0;
    return;
  }
  if (cfg_.regime == GlassRegime::AnnealedFloat) {
    stats_.driver_obscuration_01 = stats_.cracked ? 0.45 : 0.0;
    return;
  }
  if (tex_w_ <= 0 || tex_h_ <= 0 || rgba8_.empty()) {
    stats_.driver_obscuration_01 = std::clamp(stats_.crack_intensity_01 * 0.72, 0.0, 1.0);
    return;
  }
  // Sample driver primary sight box: u in [0.14 .. 0.62], v in [0.22 .. 0.78]
  const int x0 = static_cast<int>(0.14 * tex_w_);
  const int x1 = static_cast<int>(0.62 * tex_w_);
  const int y0 = static_cast<int>(0.22 * tex_h_);
  const int y1 = static_cast<int>(0.78 * tex_h_);
  int total = 0;
  double sum = 0.0;
  for (int py = y0; py < y1; py += 2) {
    for (int px = x0; px < x1; px += 2) {
      const std::size_t idx = (static_cast<std::size_t>(py) * static_cast<std::size_t>(tex_w_) +
                               static_cast<std::size_t>(px)) * 4u;
      const double crack_a = static_cast<double>(rgba8_[idx + 0u]) / 255.0;
      const double hole = 1.0 - static_cast<double>(rgba8_[idx + 3u]) / 255.0;
      sum += std::min(1.0, crack_a * 1.35 + hole);
      total += 1;
    }
  }
  stats_.driver_obscuration_01 = (total > 0) ? std::clamp((sum / static_cast<double>(total)) * 2.1, 0.0, 1.0) : 0.0;
}

void GlassFractureMesh::spawnEsgCubesAndCrumbs(
    double hit_u, double hit_v, double energy_j, double ivx, double ivy, double ivz) {
  const auto& t = cfg_.transform;
  const int count = cfg_.window_tint_film ? (cfg_.esg_cube_count / 3) : cfg_.esg_cube_count;
  const double pop_speed = std::clamp(1.2 + std::sqrt(std::max(1.0, energy_j)) * 0.24, 1.2, 6.8);

  cubes_.reserve(cubes_.size() + static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    const double u = 0.04 + 0.92 * nextRand();
    const double v = 0.04 + 0.92 * nextRand();
    GlassCube3D c{};
    uvToWorld(u, v, (nextRand() - 0.5) * 0.008, c.px, c.py, c.pz);

    // Explosive pre-stress release bursts outward along BOTH +normal and -normal + impact velocity!
    const double du = (u - hit_u) * cfg_.width_m;
    const double dv = (v - hit_v) * cfg_.height_m;
    const double dist = std::hypot(du, dv);
    const double rad_boost = std::exp(-dist * 1.8) * pop_speed;
    const double normal_dir = (nextRand() < 0.72) ? 1.0 : -0.45;  // Most cubes blow outward cleanly
    const double vn = normal_dir * (0.45 + 0.85 * nextRand()) * pop_speed;

    c.vx = ivx * 0.35 + t.nx * vn + t.rx * (du * 1.4 + (nextRand() - 0.5) * 1.4) + t.ux * (dv * 0.9);
    c.vy = ivy * 0.25 + t.ny * vn + t.uy * (dv * 0.9 + 0.5 + 1.3 * nextRand()) + rad_boost * 0.25;
    c.vz = ivz * 0.35 + t.nz * vn + t.rz * (du * 1.4 + (nextRand() - 0.5) * 1.4) + t.uz * (dv * 0.9);
    c.rx = nextRand() * kPiG * 2.0;
    c.ry = nextRand() * kPiG * 2.0;
    c.rz = nextRand() * kPiG * 2.0;
    c.wx = (nextRand() - 0.5) * 28.0;
    c.wy = (nextRand() - 0.5) * 28.0;
    c.wz = (nextRand() - 0.5) * 28.0;
    c.size_m = static_cast<float>(0.0045 + 0.0045 * nextRand());  // Real 4.5 - 9 mm EN 12150 dice!
    c.sparkle = static_cast<float>(0.65 + 0.35 * nextRand());
    c.active = true;
    c.settled = false;
    cubes_.push_back(c);
  }

  // Generate jagged safety-glass teeth clinging inside the rubber weatherstrip perimeter!
  crumbs_.clear();
  const int n_crumbs = 32;
  crumbs_.reserve(static_cast<std::size_t>(n_crumbs));
  for (int i = 0; i < n_crumbs; ++i) {
    const int edge = i % 4;
    const double f = (static_cast<double>(i / 4) + 0.25 + 0.5 * nextRand()) / static_cast<double>(n_crumbs / 4);
    GlassPerimeterCrumb cr{};
    if (edge == 0) { cr.u = static_cast<float>(f); cr.v = 0.01f; cr.angle_rad = 0.0f; }
    else if (edge == 1) { cr.u = static_cast<float>(f); cr.v = 0.99f; cr.angle_rad = static_cast<float>(kPiG); }
    else if (edge == 2) { cr.u = 0.01f; cr.v = static_cast<float>(f); cr.angle_rad = static_cast<float>(0.5 * kPiG); }
    else { cr.u = 0.99f; cr.v = static_cast<float>(f); cr.angle_rad = static_cast<float>(-0.5 * kPiG); }
    cr.inward_m = static_cast<float>(0.014 + 0.026 * nextRand());
    cr.width_m = static_cast<float>(0.024 + 0.032 * nextRand());
    crumbs_.push_back(cr);
  }
}

void GlassFractureMesh::spawnFloatShards(
    double hit_u, double hit_v, double energy_j, double ivx, double ivy, double ivz) {
  const auto& t = cfg_.transform;
  shards_.clear();
  const int n_sectors = std::clamp(cfg_.float_shard_count / 2, 6, 20);
  const double hit_x = (hit_u - 0.5) * cfg_.width_m;
  const double hit_y = (hit_v - 0.5) * cfg_.height_m;
  const double r_mid = std::min(cfg_.width_m, cfg_.height_m) * 0.28;
  const double r_out = std::hypot(cfg_.width_m, cfg_.height_m) * 0.52;
  int id = 0;

  for (int s = 0; s < n_sectors; ++s) {
    const double a0 = (2.0 * kPiG * static_cast<double>(s)) / static_cast<double>(n_sectors);
    const double a1 = (2.0 * kPiG * static_cast<double>(s + 1)) / static_cast<double>(n_sectors);
    const double am = 0.5 * (a0 + a1);

    for (int ring = 0; ring < 2; ++ring) {
      const double ra = (ring == 0) ? 0.02 : r_mid * (0.85 + 0.25 * nextRand());
      const double rb = (ring == 0) ? r_mid : r_out;
      const double cx_l = std::clamp(hit_x + std::cos(am) * 0.5 * (ra + rb), -0.46 * cfg_.width_m, 0.46 * cfg_.width_m);
      const double cy_l = std::clamp(hit_y + std::sin(am) * 0.5 * (ra + rb), -0.46 * cfg_.height_m, 0.46 * cfg_.height_m);

      GlassShard3D sh{};
      sh.id = id++;
      sh.rest_u = std::clamp(cx_l / cfg_.width_m + 0.5, 0.02, 0.98);
      sh.rest_v = std::clamp(cy_l / cfg_.height_m + 0.5, 0.02, 0.98);
      uvToWorld(sh.rest_u, sh.rest_v, 0.0, sh.px, sh.py, sh.pz);

      const double p[4][2] = {
          {hit_x + std::cos(a0) * ra, hit_y + std::sin(a0) * ra},
          {hit_x + std::cos(a0) * rb, hit_y + std::sin(a0) * rb},
          {hit_x + std::cos(a1) * rb, hit_y + std::sin(a1) * rb},
          {hit_x + std::cos(a1) * ra, hit_y + std::sin(a1) * ra},
      };
      for (int k = 0; k < 4; ++k) {
        const double px_c = std::clamp(p[k][0], -0.5 * cfg_.width_m, 0.5 * cfg_.width_m) - cx_l;
        const double py_c = std::clamp(p[k][1], -0.5 * cfg_.height_m, 0.5 * cfg_.height_m) - cy_l;
        sh.local_poly.push_back(GlassShardVertex2D{static_cast<float>(px_c), static_cast<float>(py_c)});
      }

      // Inner daggers detach immediately; outer border daggers remain wedged in frame unless hit hard!
      const bool detach_now = (ring == 0) || (energy_j > 160.0 && nextRand() < 0.65);
      sh.wedged_in_frame = !detach_now;
      sh.detached = detach_now;
      sh.active = true;
      if (detach_now) {
        const double spd = std::clamp(0.8 + std::sqrt(std::max(1.0, energy_j)) * 0.16, 0.8, 5.2);
        sh.vx = ivx * 0.25 + t.nx * spd * (0.5 + 0.6 * nextRand()) + t.rx * std::cos(am) * 0.8;
        sh.vy = ivy * 0.20 + t.ny * spd * 0.4 + 0.4 + 0.9 * nextRand();
        sh.vz = ivz * 0.25 + t.nz * spd * (0.5 + 0.6 * nextRand()) + t.rz * std::cos(am) * 0.8;
        sh.wx = (nextRand() - 0.5) * 11.0;
        sh.wy = (nextRand() - 0.5) * 11.0;
        sh.wz = (nextRand() - 0.5) * 11.0;
      }
      shards_.push_back(std::move(sh));
    }
  }
}

bool GlassFractureMesh::strikeUv(
    double u, double v, double energy_j, double radius_m,
    double impact_vx, double impact_vy, double impact_vz,
    std::vector<GlassAudioEvent>* out_audio, int pane_id) {
  const double cu = std::clamp(u, 0.04, 0.96);
  const double cv = std::clamp(v, 0.04, 0.96);
  const double ej = std::max(0.0, energy_j);
  if (ej < 0.5) return false;

  double wx = 0.0, wy = 0.0, wz = 0.0;
  uvToWorld(cu, cv, 0.0, wx, wy, wz);

  if (cfg_.regime == GlassRegime::LaminatedPVB) {
    // Stone chip / Griffith threshold: ~3.5 J initiates localized crack; >420 J (or >650 J cumulative) tears PVB!
    if (ej < 3.5 && stats_.cumulative_energy_j + ej < 6.0) return false;
    stats_.cumulative_energy_j += ej;
    const bool tear_now = (ej >= 420.0) || (stats_.cumulative_energy_j >= 650.0);
    GlassStrikeRecord st{};
    st.u = cu;
    st.v = cv;
    st.energy_j = ej;
    st.radius_m = std::clamp(radius_m, 0.015, 0.22);
    st.perforated_pvb = tear_now;
    const int idx = static_cast<int>(strikes_.size());
    strikes_.push_back(st);

    stats_.strike_count = static_cast<int>(strikes_.size());
    stats_.cracked = true;
    if (tear_now) stats_.pvb_perforated = true;
    stats_.crack_intensity_01 = std::clamp(std::sqrt(stats_.cumulative_energy_j / 220.0), 0.25, 1.0);
    const double bow_mm = std::clamp(std::sqrt(stats_.cumulative_energy_j) * 3.4, 4.0, tear_now ? 88.0 : 62.0);
    stats_.max_pvb_bow_mm = std::max(stats_.max_pvb_bow_mm, bow_mm);

    rasterizeStrikeToRgba8(st, idx);
    recomputeObscuration();

    // Emit fine laminated surface spall flecks from impact star
    const int n_spall = tear_now ? 36 : 18;
    const auto& t = cfg_.transform;
    for (int i = 0; i < n_spall && cubes_.size() < 260u; ++i) {
      GlassCube3D c{};
      uvToWorld(cu + (nextRand() - 0.5) * 0.08, cv + (nextRand() - 0.5) * 0.08, 0.01, c.px, c.py, c.pz);
      const double dir = (tear_now && (i % 2 == 0)) ? -1.0 : 1.0;
      c.vx = impact_vx * 0.20 + t.nx * dir * (1.2 + 2.5 * nextRand()) + (nextRand() - 0.5) * 2.2;
      c.vy = impact_vy * 0.15 + 0.8 + 2.2 * nextRand();
      c.vz = impact_vz * 0.20 + t.nz * dir * (1.2 + 2.5 * nextRand()) + (nextRand() - 0.5) * 2.2;
      c.wx = (nextRand() - 0.5) * 32.0;
      c.wy = (nextRand() - 0.5) * 32.0;
      c.wz = (nextRand() - 0.5) * 32.0;
      c.size_m = static_cast<float>(0.0035 + 0.003 * nextRand());
      c.sparkle = 1.0f;
      c.active = true;
      cubes_.push_back(c);
    }
    stats_.active_cubes = static_cast<int>(cubes_.size());

    if (out_audio) {
      out_audio->push_back(GlassAudioEvent{
          tear_now ? GlassAudioKind::PvbMembraneTear : GlassAudioKind::WindshieldSpiderweb,
          pane_id, wx, wy, wz, std::clamp(ej / 180.0, 0.35, 1.0)});
    }
    return true;
  }

  if (cfg_.regime == GlassRegime::TemperedESG) {
    if (stats_.shattered) return false;
    // Sharp tip (radius < 4 mm) breaks compressive surface skin at ~1.2 J; blunt impact requires ~14 J!
    const double thresh_j = (radius_m < 0.005) ? 1.2 : 14.0;
    stats_.cumulative_energy_j += ej;
    if (ej < thresh_j && stats_.cumulative_energy_j < thresh_j * 1.4) return false;

    strikes_.push_back(GlassStrikeRecord{cu, cv, ej, radius_m, false});
    stats_.strike_count = static_cast<int>(strikes_.size());
    stats_.cracked = true;
    stats_.shattered = true;
    stats_.crack_intensity_01 = 1.0;
    spawnEsgCubesAndCrumbs(cu, cv, ej, impact_vx, impact_vy, impact_vz);
    recomputeObscuration();
    stats_.active_cubes = static_cast<int>(cubes_.size());

    if (out_audio) {
      out_audio->push_back(GlassAudioEvent{
          GlassAudioKind::TemperedEsgShatter, pane_id, wx, wy, wz, std::clamp(ej / 60.0, 0.55, 1.0)});
    }
    return true;
  }

  // AnnealedFloat: breaks into large sharp Voronoi daggers; subsequent strikes dislodge wedged border daggers!
  if (ej < 5.0 && stats_.cumulative_energy_j + ej < 8.0) return false;
  stats_.cumulative_energy_j += ej;
  strikes_.push_back(GlassStrikeRecord{cu, cv, ej, radius_m, false});
  stats_.strike_count = static_cast<int>(strikes_.size());
  if (!stats_.cracked) {
    stats_.cracked = true;
    stats_.shattered = true;
    stats_.crack_intensity_01 = 1.0;
    spawnFloatShards(cu, cv, ej, impact_vx, impact_vy, impact_vz);
  } else {
    // Secondary shock dislodges remaining frame-wedged daggers!
    const auto& t = cfg_.transform;
    for (auto& sh : shards_) {
      if (sh.wedged_in_frame && nextRand() < 0.70) {
        sh.wedged_in_frame = false;
        sh.detached = true;
        sh.vx = impact_vx * 0.2 + t.nx * (1.2 + 1.5 * nextRand());
        sh.vy = 0.5 + nextRand();
        sh.vz = impact_vz * 0.2 + t.nz * (1.2 + 1.5 * nextRand());
        sh.wx = (nextRand() - 0.5) * 10.0;
        sh.wy = (nextRand() - 0.5) * 10.0;
        sh.wz = (nextRand() - 0.5) * 10.0;
      }
    }
  }
  int det = 0, wed = 0;
  for (const auto& sh : shards_) {
    if (sh.detached) det += 1;
    else if (sh.wedged_in_frame) wed += 1;
  }
  stats_.detached_shards = det;
  stats_.wedged_shards = wed;
  recomputeObscuration();
  if (out_audio) {
    out_audio->push_back(GlassAudioEvent{
        GlassAudioKind::FloatGlassBreak, pane_id, wx, wy, wz, std::clamp(ej / 90.0, 0.45, 1.0)});
  }
  return true;
}

bool GlassFractureMesh::applyFrameRacking(
    double drift_mm, double ref_vx, double ref_vy, double ref_vz,
    std::vector<GlassAudioEvent>* out_audio, int pane_id) {
  if (drift_mm <= max_racking_mm_ + 0.5) return false;
  max_racking_mm_ = drift_mm;

  if (cfg_.regime == GlassRegime::LaminatedPVB) {
    // Cowl / A-pillar twist above 7.5 mm initiates corner-origin laminated stress cracks!
    if (drift_mm < 7.5) return false;
    const double eq_energy = (drift_mm - 5.0) * 11.5;
    const double u_corner = (strikes_.size() % 2 == 0) ? 0.22 : 0.78;
    const double v_corner = 0.24;
    return strikeUv(u_corner, v_corner, eq_energy, 0.08, ref_vx, ref_vy, ref_vz, out_audio, pane_id);
  }
  if (cfg_.regime == GlassRegime::TemperedESG) {
    // Door / window frame buckling >= 16 mm pinches tempered ESG edge -> instant explosive dice cascade!
    if (stats_.shattered || drift_mm < 16.0) return false;
    return strikeUv(0.50, 0.14, 48.0 + drift_mm * 2.0, 0.03, ref_vx, ref_vy, ref_vz, out_audio, pane_id);
  }
  // AnnealedFloat breaks early under architectural frame drift (>= 9 mm)
  if (drift_mm < 9.0) return false;
  return strikeUv(0.32, 0.26, 32.0 + drift_mm * 2.5, 0.06, ref_vx, ref_vy, ref_vz, out_audio, pane_id);
}

void GlassFractureMesh::step(
    double dt_s, double ground_y, const std::vector<GlassBounceBox>* bounce_boxes) {
  const double dt = std::clamp(dt_s, 0.0, 0.035);
  if (dt <= 0.0 || !hasActiveDebris()) return;

  int active_c = 0;
  for (auto& c : cubes_) {
    if (!c.active) continue;
    if (c.settled) { active_c += 1; continue; }

    const double spd = std::hypot(c.vx, std::hypot(c.vy, c.vz));
    const double damp = 1.0 / (1.0 + 0.42 * spd * dt);
    c.vx *= damp;
    c.vy = c.vy * damp - kGravityG * dt;
    c.vz *= damp;
    c.px += c.vx * dt;
    c.py += c.vy * dt;
    c.pz += c.vz * dt;
    c.rx += c.wx * dt;
    c.ry += c.wy * dt;
    c.rz += c.wz * dt;

    if (bounce_boxes) {
      for (const auto& b : *bounce_boxes) {
        if (c.px >= b.min_x && c.px <= b.max_x &&
            c.pz >= b.min_z && c.pz <= b.max_z &&
            c.py < b.max_y + c.size_m && c.py > b.min_y) {
          c.py = b.max_y + c.size_m;
          if (c.vy < 0.0) c.vy = -c.vy * 0.28;
          c.vx *= 0.65;
          c.vz *= 0.65;
          c.wx *= 0.60; c.wy *= 0.60; c.wz *= 0.60;
        }
      }
    }

    const double gy = ground_y + 0.5 * static_cast<double>(c.size_m);
    if (c.py <= gy) {
      c.py = gy;
      if (c.vy < -0.35) {
        c.vy = -c.vy * 0.26;
      } else {
        c.vy = 0.0;
      }
      c.vx *= 0.55;
      c.vz *= 0.55;
      c.wx *= 0.45; c.wy *= 0.45; c.wz *= 0.45;
      if (std::hypot(c.vx, c.vz) < 0.06 && std::abs(c.vy) < 0.05) {
        c.vx = c.vy = c.vz = 0.0;
        c.wx = c.wy = c.wz = 0.0;
        c.settled = true;
      }
    }
    active_c += 1;
  }
  stats_.active_cubes = active_c;

  for (auto& sh : shards_) {
    if (!sh.active || !sh.detached) continue;
    const double spd = std::hypot(sh.vx, std::hypot(sh.vy, sh.vz));
    const double damp = 1.0 / (1.0 + 0.25 * spd * dt);
    sh.vx *= damp;
    sh.vy = sh.vy * damp - kGravityG * dt;
    sh.vz *= damp;
    sh.px += sh.vx * dt;
    sh.py += sh.vy * dt;
    sh.pz += sh.vz * dt;
    sh.rx += sh.wx * dt;
    sh.ry += sh.wy * dt;
    sh.rz += sh.wz * dt;
    if (sh.py < ground_y + 0.015) {
      sh.py = ground_y + 0.015;
      if (sh.vy < 0.0) sh.vy = -sh.vy * 0.18;
      sh.vx *= 0.52; sh.vz *= 0.52;
      sh.wx *= 0.45; sh.wy *= 0.45; sh.wz *= 0.45;
    }
  }
}

double GlassFractureMesh::samplePvbBowM(double u, double v) const noexcept {
  if (cfg_.regime != GlassRegime::LaminatedPVB || strikes_.empty()) return 0.0;
  const double aspect = cfg_.width_m / std::max(0.1, cfg_.height_m);
  double bow = 0.0;
  for (const auto& st : strikes_) {
    const double du = (u - st.u) * cfg_.width_m;
    const double dv = (v - st.v) * cfg_.height_m;
    const double dist = std::hypot(du, dv);
    const double sigma = std::clamp(0.18 + 0.0005 * st.energy_j, 0.18, 0.42);
    const double amp = std::clamp(std::sqrt(st.energy_j) * 0.0034, 0.004, st.perforated_pvb ? 0.088 : 0.062);
    bow += amp * std::exp(-(dist * dist) / (2.0 * sigma * sigma));
  }
  (void)aspect;
  return std::min(0.095, bow);
}

void GlassFractureMesh::samplePvbNormalDelta(
    double u, double v, double& out_dnx, double& out_dny) const noexcept {
  const double eps = 0.01;
  const double bx0 = samplePvbBowM(std::max(0.0, u - eps), v);
  const double bx1 = samplePvbBowM(std::min(1.0, u + eps), v);
  const double by0 = samplePvbBowM(u, std::max(0.0, v - eps));
  const double by1 = samplePvbBowM(u, std::min(1.0, v + eps));
  out_dnx = -(bx1 - bx0) / std::max(1e-4, 2.0 * eps * cfg_.width_m);
  out_dny = -(by1 - by0) / std::max(1e-4, 2.0 * eps * cfg_.height_m);
}

// ============================================================================
// VehicleGlassRig -- 6-Pane Automotive Glazing Adapter
// ============================================================================

VehicleGlassRig::VehicleGlassRig() {
  configureVehicle(false);
}

void VehicleGlassRig::configureVehicle(
    bool is_bus, double half_w, double half_l, double height,
    int windshield_tex_w, int windshield_tex_h) {
  is_bus_ = is_bus;
  half_w_ = std::max(0.6, half_w);
  half_l_ = std::max(1.5, half_l);
  height_ = std::max(1.1, height);

  // 1. Front Windshield (LaminatedPVB -- AS1 / ECE R43)
  {
    GlassPaneConfig c{};
    c.regime = GlassRegime::LaminatedPVB;
    c.width_m = is_bus ? (half_w_ * 1.88) : (half_w_ * 1.56);
    c.height_m = is_bus ? 1.55 : 0.84;
    c.thickness_mm = 5.0;
    c.crown_depth_m = is_bus ? 0.04 : 0.085;
    c.tex_width = windshield_tex_w;
    c.tex_height = windshield_tex_h;
    c.seed = 0x1001u;
    const double rake = is_bus ? 0.10 : 0.92;  // Radians tilted back toward +Z
    c.transform.ox = 0.0;
    c.transform.oy = is_bus ? 1.98 : (height_ * 0.78);
    c.transform.oz = is_bus ? (-half_l_ + 0.14) : (-half_l_ * 0.31);
    c.transform.rx = 1.0; c.transform.ry = 0.0; c.transform.rz = 0.0;
    c.transform.ux = 0.0; c.transform.uy = std::cos(rake); c.transform.uz = std::sin(rake);
    c.transform.nx = 0.0; c.transform.ny = std::sin(rake); c.transform.nz = -std::cos(rake);
    panes_[static_cast<std::size_t>(VehiclePaneId::Windshield)].configure(c);
  }

  // 2. Rear Backlight Window (TemperedESG -- EN 12150)
  {
    GlassPaneConfig c{};
    c.regime = GlassRegime::TemperedESG;
    c.width_m = is_bus ? (half_w_ * 1.72) : (half_w_ * 1.42);
    c.height_m = is_bus ? 1.05 : 0.62;
    c.thickness_mm = 4.0;
    c.tex_width = 0; c.tex_height = 0;
    c.esg_cube_count = 160;
    c.seed = 0x2002u;
    c.transform.ox = 0.0;
    c.transform.oy = is_bus ? 2.05 : (height_ * 0.76);
    c.transform.oz = is_bus ? (half_l_ - 0.12) : (half_l_ * 0.54);
    c.transform.rx = -1.0; c.transform.ry = 0.0; c.transform.rz = 0.0;
    c.transform.ux = 0.0; c.transform.uy = 0.78; c.transform.uz = -0.62;
    c.transform.nx = 0.0; c.transform.ny = 0.62; c.transform.nz = 0.78;
    panes_[static_cast<std::size_t>(VehiclePaneId::RearWindow)].configure(c);
  }

  // 3..6 Side Door Windows (TemperedESG -- DoorFL, DoorFR, DoorRL, DoorRR)
  const double door_z[2] = {is_bus ? (-half_l_ * 0.55) : (-0.15),
                            is_bus ? (half_l_ * 0.15) : (0.78)};
  const VehiclePaneId ids[4] = {
      VehiclePaneId::DoorFL, VehiclePaneId::DoorFR,
      VehiclePaneId::DoorRL, VehiclePaneId::DoorRR};
  for (int i = 0; i < 4; ++i) {
    const bool is_right = (i % 2 == 1);
    const bool is_rear = (i >= 2);
    const double sx = is_right ? 1.0 : -1.0;
    GlassPaneConfig c{};
    c.regime = GlassRegime::TemperedESG;
    c.width_m = is_bus ? 1.65 : 0.78;
    c.height_m = is_bus ? 1.25 : 0.46;
    c.thickness_mm = 4.0;
    c.tex_width = 0; c.tex_height = 0;
    c.esg_cube_count = 150;
    c.seed = 0x3003u + static_cast<std::uint32_t>(i) * 97u;
    c.transform.ox = sx * (half_w_ - 0.04);
    c.transform.oy = is_bus ? 1.85 : (height_ * 0.75);
    c.transform.oz = door_z[is_rear ? 1 : 0];
    c.transform.rx = 0.0; c.transform.ry = 0.0; c.transform.rz = is_right ? 1.0 : -1.0;
    c.transform.ux = 0.0; c.transform.uy = 1.0; c.transform.uz = 0.0;
    c.transform.nx = sx;  c.transform.ny = 0.0; c.transform.nz = 0.0;
    panes_[static_cast<std::size_t>(ids[i])].configure(c);
  }
}

void VehicleGlassRig::setPaneTransform(VehiclePaneId id, const GlassPaneTransform& tf) {
  panes_[static_cast<std::size_t>(id)].setTransform(tf);
}

void VehicleGlassRig::reset() {
  for (auto& p : panes_) p.reset();
}

void VehicleGlassRig::applyVehicleImpact(
    double local_x, double local_y, double local_z,
    double nx, double ny, double nz,
    double speed_ms, double impulse_ns,
    bool pole, bool roof,
    double world_vx, double world_vy, double world_vz,
    std::vector<GlassAudioEvent>& out_audio) {
  (void)ny;
  const double kinetic_j = std::max(0.0, impulse_ns * std::max(0.5, speed_ms) * 0.028);
  const double hit_radius = pole ? 0.075 : 0.14;

  // 1. Direct or high-energy frontal/roof hit -> LaminatedPVB Windshield!
  const bool frontal_zone = (local_z < -half_l_ * 0.10) || (nz > 0.35);
  if (roof || frontal_zone) {
    const double u_hit = std::clamp(0.5 + local_x / std::max(0.6, half_w_ * 1.65), 0.12, 0.88);
    const double v_hit = roof ? 0.78 : std::clamp((local_y - height_ * 0.45) / (height_ * 0.55), 0.16, 0.76);
    // Direct upper-windshield/roof impact transmits 85% energy; lower bumper impact transmits chassis shockwave (~30%)
    const double direct_k = (roof || local_y > height_ * 0.58) ? 0.88 : 0.32;
    const double ws_e = kinetic_j * direct_k;
    if (ws_e >= 12.0) {
      panes_[static_cast<std::size_t>(VehiclePaneId::Windshield)].strikeUv(
          u_hit, v_hit, ws_e, hit_radius, world_vx, world_vy, world_vz, &out_audio,
          static_cast<int>(VehiclePaneId::Windshield));
    }
  }

  // 2. Side door impact (T-bone, tree side-slap, pole swipe) -> TemperedESG explosive dice cascade!
  if (std::abs(local_x) > half_w_ * 0.55 || std::abs(nx) > 0.45) {
    const bool right_side = (local_x >= 0.0);
    const bool rear_half = (local_z > 0.30);
    const VehiclePaneId pid = right_side
                                  ? (rear_half ? VehiclePaneId::DoorRR : VehiclePaneId::DoorFR)
                                  : (rear_half ? VehiclePaneId::DoorRL : VehiclePaneId::DoorFL);
    const double door_e = kinetic_j * (std::abs(nx) > 0.45 ? 0.75 : 0.35);
    if (door_e >= 16.0) {
      panes_[static_cast<std::size_t>(pid)].strikeUv(
          0.50, 0.45, door_e, hit_radius, world_vx, world_vy, world_vz, &out_audio,
          static_cast<int>(pid));
    }
  }

  // 3. Rear-end collision -> TemperedESG RearWindow!
  if (local_z > half_l_ * 0.35 || nz < -0.45) {
    const double rear_e = kinetic_j * 0.45;
    if (rear_e >= 24.0) {
      panes_[static_cast<std::size_t>(VehiclePaneId::RearWindow)].strikeUv(
          0.50, 0.45, rear_e, hit_radius, world_vx, world_vy, world_vz, &out_audio,
          static_cast<int>(VehiclePaneId::RearWindow));
    }
  }
}

void VehicleGlassRig::applyJBeamDisplacements(
    double cowl_disp_m, double a_pillar_disp_m, double roof_disp_m,
    double door_fl_disp_m, double door_fr_disp_m,
    double door_rl_disp_m, double door_rr_disp_m,
    double rear_disp_m,
    double world_vx, double world_vy, double world_vz,
    std::vector<GlassAudioEvent>& out_audio) {
  const double ws_drift_mm = std::max({cowl_disp_m, a_pillar_disp_m * 1.25, roof_disp_m * 1.35}) * 1000.0;
  panes_[static_cast<std::size_t>(VehiclePaneId::Windshield)].applyFrameRacking(
      ws_drift_mm, world_vx, world_vy, world_vz, &out_audio, static_cast<int>(VehiclePaneId::Windshield));

  const double esg_drifts[5] = {
      rear_disp_m * 1000.0,
      door_fl_disp_m * 1000.0,
      door_fr_disp_m * 1000.0,
      door_rl_disp_m * 1000.0,
      door_rr_disp_m * 1000.0,
  };
  const VehiclePaneId esg_ids[5] = {
      VehiclePaneId::RearWindow,
      VehiclePaneId::DoorFL, VehiclePaneId::DoorFR,
      VehiclePaneId::DoorRL, VehiclePaneId::DoorRR,
  };
  for (int i = 0; i < 5; ++i) {
    panes_[static_cast<std::size_t>(esg_ids[i])].applyFrameRacking(
        esg_drifts[i], world_vx, world_vy, world_vz, &out_audio, static_cast<int>(esg_ids[i]));
  }
}

void VehicleGlassRig::step(
    double dt_s, double ground_y, const std::vector<GlassBounceBox>* bounce_boxes) {
  for (auto& p : panes_) {
    p.step(dt_s, ground_y, bounce_boxes);
  }
}

VehicleGlassSummary VehicleGlassRig::summary() const noexcept {
  VehicleGlassSummary s{};
  const auto& ws = panes_[static_cast<std::size_t>(VehiclePaneId::Windshield)];
  s.windshield_crack_01 = ws.crackIntensity01();
  s.windshield_obscuration_01 = ws.driverViewObscuration01();
  s.max_pvb_bow_mm = ws.maxPvbBowMm();
  s.windshield_perforated = ws.pvbPerforated();
  s.rear_shattered = panes_[static_cast<std::size_t>(VehiclePaneId::RearWindow)].shattered();
  s.door_fl_shattered = panes_[static_cast<std::size_t>(VehiclePaneId::DoorFL)].shattered();
  s.door_fr_shattered = panes_[static_cast<std::size_t>(VehiclePaneId::DoorFR)].shattered();
  s.door_rl_shattered = panes_[static_cast<std::size_t>(VehiclePaneId::DoorRL)].shattered();
  s.door_rr_shattered = panes_[static_cast<std::size_t>(VehiclePaneId::DoorRR)].shattered();
  s.shattered_esg_panes = (s.rear_shattered ? 1 : 0) + (s.door_fl_shattered ? 1 : 0) +
                          (s.door_fr_shattered ? 1 : 0) + (s.door_rl_shattered ? 1 : 0) +
                          (s.door_rr_shattered ? 1 : 0);
  int c_sum = 0;
  for (const auto& p : panes_) c_sum += p.stats().active_cubes;
  s.total_active_cubes = c_sum;
  return s;
}

}  // namespace pe::physics
