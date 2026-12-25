// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Procedural 3D VFX Pools (`pe_engine`) implementation.
 */
#include "engine/procedural_vfx.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace fs::vfx {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kMinBeamSegments = 1;
constexpr int kMaxBeamSegments = 24;
constexpr double kBeamBaseOpacity = 0.92;
constexpr double kRingBaseOpacity = 0.85;
constexpr int kRingRadialSegments = 32;
constexpr double kRingInnerRadius = 0.85;
constexpr double kRingOuterRadius = 1.0;

std::uint32_t hashMix(std::uint32_t x) noexcept {
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return x;
}

double deterministicUnit(std::uint32_t seed, int index, std::uint32_t salt) noexcept {
  const std::uint32_t h =
      hashMix(seed ^ (static_cast<std::uint32_t>(index) * 0x9e3779b9u) ^ salt);
  return static_cast<double>(h) * (1.0 / 4294967296.0);
}

void buildPerpendicularBasis(const Vector3& dir, Vector3& out_u, Vector3& out_v) noexcept {
  Vector3 ref(0.0, 1.0, 0.0);
  if (std::fabs(dir.y) > 0.9) {
    ref.set(1.0, 0.0, 0.0);
  }
  // u = normalize(dir x ref)
  double ux = dir.y * ref.z - dir.z * ref.y;
  double uy = dir.z * ref.x - dir.x * ref.z;
  double uz = dir.x * ref.y - dir.y * ref.x;
  double ulen = std::sqrt(ux * ux + uy * uy + uz * uz);
  if (ulen < 1e-8) {
    out_u.set(1.0, 0.0, 0.0);
    out_v.set(0.0, 0.0, 1.0);
    return;
  }
  const double inv_u = 1.0 / ulen;
  ux *= inv_u;
  uy *= inv_u;
  uz *= inv_u;
  out_u.set(ux, uy, uz);

  // v = normalize(dir x u)
  double vx = dir.y * uz - dir.z * uy;
  double vy = dir.z * ux - dir.x * uz;
  double vz = dir.x * uy - dir.y * ux;
  double vlen = std::sqrt(vx * vx + vy * vy + vz * vz);
  if (vlen < 1e-8) {
    out_v.set(0.0, 1.0, 0.0);
    return;
  }
  const double inv_v = 1.0 / vlen;
  out_v.set(vx * inv_v, vy * inv_v, vz * inv_v);
}

GeometryPtr createShockwaveRingGeometry() {
  const int segs = kRingRadialSegments;
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<std::uint32_t> indices;
  positions.reserve(static_cast<std::size_t>(segs + 1) * 2u * 3u);
  normals.reserve(static_cast<std::size_t>(segs + 1) * 2u * 3u);
  uvs.reserve(static_cast<std::size_t>(segs + 1) * 2u * 2u);
  indices.reserve(static_cast<std::size_t>(segs) * 6u);

  for (int i = 0; i <= segs; ++i) {
    const double angle = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(segs);
    const double ca = std::cos(angle);
    const double sa = std::sin(angle);

    const double ix = kRingInnerRadius * ca;
    const double iz = kRingInnerRadius * sa;
    const double ox = kRingOuterRadius * ca;
    const double oz = kRingOuterRadius * sa;

    positions.push_back(static_cast<float>(ix));
    positions.push_back(0.0f);
    positions.push_back(static_cast<float>(iz));
    normals.push_back(0.0f);
    normals.push_back(1.0f);
    normals.push_back(0.0f);
    uvs.push_back(static_cast<float>(kRingInnerRadius));
    uvs.push_back(static_cast<float>(i) / static_cast<float>(segs));

    positions.push_back(static_cast<float>(ox));
    positions.push_back(0.0f);
    positions.push_back(static_cast<float>(oz));
    normals.push_back(0.0f);
    normals.push_back(1.0f);
    normals.push_back(0.0f);
    uvs.push_back(static_cast<float>(kRingOuterRadius));
    uvs.push_back(static_cast<float>(i) / static_cast<float>(segs));
  }

  for (int i = 0; i < segs; ++i) {
    const std::uint32_t in0 = static_cast<std::uint32_t>(i * 2);
    const std::uint32_t out0 = static_cast<std::uint32_t>(i * 2 + 1);
    const std::uint32_t in1 = static_cast<std::uint32_t>((i + 1) * 2);
    const std::uint32_t out1 = static_cast<std::uint32_t>((i + 1) * 2 + 1);

    indices.push_back(out0);
    indices.push_back(in0);
    indices.push_back(in1);

    indices.push_back(out0);
    indices.push_back(in1);
    indices.push_back(out1);
  }

  GeometryPtr geo = make<BufferGeometry>();
  geo->name = "pe_vfx_shockwave_ring_geometry";
  geo->setAttribute("position", attr(std::move(positions), 3));
  geo->setAttribute("normal", attr(std::move(normals), 3));
  geo->setAttribute("uv", attr(std::move(uvs), 2));
  geo->setIndex(indices);
  geo->computeBoundingBox();
  geo->computeBoundingSphere();
  return geo;
}

}  // namespace

void BeamArcPool::init(const std::shared_ptr<Scene>& scene, std::size_t max_segments) {
  if (!scene || max_segments == 0u) return;
  if (lines_) {
    lines_->removeFromParent();
    lines_.reset();
  }

  scene_ = scene;
  max_segments_ = max_segments;
  active_segments_ = 0u;

  const std::size_t total_floats = max_segments_ * 6u;  // 2 vertices per segment * 3 floats
  pos_scratch_.clear();
  pos_scratch_.reserve(total_floats);
  col_scratch_.clear();
  col_scratch_.reserve(total_floats);

  GeometryPtr geometry = make<BufferGeometry>();
  geometry->name = "pe_vfx_beam_arc_geometry";

  AttrPtr pos_attr = attr(std::vector<float>(total_floats, 0.0f), 3);
  pos_attr->setDynamic();
  AttrPtr col_attr = attr(std::vector<float>(total_floats, 0.0f), 3);
  col_attr->setDynamic();

  geometry->setAttribute("position", pos_attr);
  geometry->setAttribute("color", col_attr);
  geometry->setDrawRange(0, 0);

  MaterialParams params;
  params.color = Color(1.0, 1.0, 1.0);
  params.vertexColors = true;
  params.transparent = true;
  params.opacity = kBeamBaseOpacity;
  params.blending = Blending::Additive;
  params.depthWrite = false;
  params.fog = false;
  MaterialPtr mat = lineBasic(params);
  mat->name = "pe_vfx_beam_arc_material";

  lines_ = make<LineSegments>(geometry, mat);
  lines_->name = "pe_vfx_beam_arc_lines";
  lines_->frustumCulled = false;
  lines_->visible = false;
  lines_->renderOrder = 920;

  scene->add(lines_);
}

void BeamArcPool::beginFrame() noexcept {
  active_segments_ = 0u;
  pos_scratch_.clear();
  col_scratch_.clear();
}

void BeamArcPool::pushArc(const BeamArcDesc& desc) {
  if (!lines_ || !lines_->geometry || max_segments_ == 0u) return;
  if (active_segments_ >= max_segments_) return;

  int segs = std::clamp(desc.segments, kMinBeamSegments, kMaxBeamSegments);
  const std::size_t remaining = max_segments_ - active_segments_;
  const int draw_segs =
      static_cast<int>(std::min<std::size_t>(static_cast<std::size_t>(segs), remaining));
  if (draw_segs <= 0) return;

  const double dx = desc.end.x - desc.start.x;
  const double dy = desc.end.y - desc.start.y;
  const double dz = desc.end.z - desc.start.z;
  const double len = std::sqrt(dx * dx + dy * dy + dz * dz);

  Vector3 dir(1.0, 0.0, 0.0);
  if (len > 1e-6) {
    const double inv_len = 1.0 / len;
    dir.set(dx * inv_len, dy * inv_len, dz * inv_len);
  }

  Vector3 basis_u(1.0, 0.0, 0.0);
  Vector3 basis_v(0.0, 0.0, 1.0);
  const bool apply_jitter = (desc.jitter_m > 0.0 && draw_segs > 1);
  if (apply_jitter) {
    buildPerpendicularBasis(dir, basis_u, basis_v);
  }

  const Color color(desc.color_hex);
  const float cr = static_cast<float>(color.r);
  const float cg = static_cast<float>(color.g);
  const float cb = static_cast<float>(color.b);

  auto sample_point = [&](int idx) noexcept -> Vector3 {
    if (idx <= 0) return desc.start;
    if (idx >= segs) return desc.end;
    const double t = static_cast<double>(idx) / static_cast<double>(segs);
    Vector3 p(desc.start.x + dx * t, desc.start.y + dy * t, desc.start.z + dz * t);
    if (apply_jitter) {
      const double amp = desc.jitter_m * std::sin(kPi * t);
      const double off_u = (deterministicUnit(desc.seed, idx, 0x1b873593u) * 2.0 - 1.0) * amp;
      const double off_v = (deterministicUnit(desc.seed, idx, 0x85ebca6bu) * 2.0 - 1.0) * amp;
      p.x += basis_u.x * off_u + basis_v.x * off_v;
      p.y += basis_u.y * off_u + basis_v.y * off_v;
      p.z += basis_u.z * off_u + basis_v.z * off_v;
    }
    return p;
  };

  Vector3 p0 = sample_point(0);
  for (int i = 0; i < draw_segs; ++i) {
    const Vector3 p1 = sample_point(i + 1);
    pos_scratch_.push_back(static_cast<float>(p0.x));
    pos_scratch_.push_back(static_cast<float>(p0.y));
    pos_scratch_.push_back(static_cast<float>(p0.z));
    pos_scratch_.push_back(static_cast<float>(p1.x));
    pos_scratch_.push_back(static_cast<float>(p1.y));
    pos_scratch_.push_back(static_cast<float>(p1.z));

    col_scratch_.push_back(cr);
    col_scratch_.push_back(cg);
    col_scratch_.push_back(cb);
    col_scratch_.push_back(cr);
    col_scratch_.push_back(cg);
    col_scratch_.push_back(cb);

    ++active_segments_;
    p0 = p1;
  }
}

void BeamArcPool::commit() {
  if (!lines_ || !lines_->geometry) return;

  GeometryPtr& geometry = lines_->geometry;
  if (active_segments_ == 0u) {
    geometry->setDrawRange(0, 0);
    lines_->visible = false;
    return;
  }

  const AttrPtr pos_attr = geometry->getAttribute("position");
  const AttrPtr col_attr = geometry->getAttribute("color");
  if (!pos_attr || !col_attr) {
    lines_->visible = false;
    return;
  }

  const std::size_t active_floats =
      std::min<std::size_t>(active_segments_ * 6u, pos_attr->f32.size());
  std::copy_n(pos_scratch_.data(), active_floats, pos_attr->f32.data());
  if (active_floats < pos_attr->f32.size()) {
    std::fill(pos_attr->f32.begin() + static_cast<std::ptrdiff_t>(active_floats),
              pos_attr->f32.end(),
              0.0f);
  }
  pos_attr->needsUpdate();

  const std::size_t active_col_floats =
      std::min<std::size_t>(active_segments_ * 6u, col_attr->f32.size());
  std::copy_n(col_scratch_.data(), active_col_floats, col_attr->f32.data());
  if (active_col_floats < col_attr->f32.size()) {
    std::fill(col_attr->f32.begin() + static_cast<std::ptrdiff_t>(active_col_floats),
              col_attr->f32.end(),
              0.0f);
  }
  col_attr->needsUpdate();

  geometry->setDrawRange(0, static_cast<int>(active_segments_ * 2u));
  lines_->visible = true;
}

void ShockwaveRingPool::init(const std::shared_ptr<Scene>& scene, std::size_t max_rings) {
  if (!scene || max_rings == 0u) return;
  if (root_) {
    root_->removeFromParent();
    root_.reset();
  }
  slots_.clear();
  next_slot_ = 0u;

  scene_ = scene;
  root_ = make<Group>();
  root_->name = "pe_vfx_shockwave_ring_pool";
  scene->add(root_);

  GeometryPtr ring_geo = createShockwaveRingGeometry();
  slots_.reserve(max_rings);

  for (std::size_t i = 0; i < max_rings; ++i) {
    MaterialParams params;
    params.color = Color(1.0, 1.0, 1.0);
    params.transparent = true;
    params.opacity = 0.0;
    params.blending = Blending::Additive;
    params.side = Side::Double;
    params.depthWrite = false;
    params.fog = false;
    MaterialPtr mat = basic(params);
    mat->name = "pe_vfx_shockwave_ring_material";

    auto mesh = make<Mesh>(ring_geo, mat);
    mesh->name = "pe_vfx_shockwave_ring";
    mesh->frustumCulled = false;
    mesh->visible = false;
    mesh->renderOrder = 915;

    root_->add(mesh);
    slots_.push_back(Slot{mesh, ShockwaveRingDesc{}, 0.0, false});
  }
}

void ShockwaveRingPool::spawn(const ShockwaveRingDesc& desc) {
  if (slots_.empty()) return;

  const std::size_t idx = next_slot_ % slots_.size();
  next_slot_ = (idx + 1u) % slots_.size();
  Slot& slot = slots_[idx];

  slot.desc = desc;
  slot.age_s = 0.0;
  slot.active = true;

  if (!slot.mesh) return;

  const double start_r =
      (std::isfinite(desc.start_radius_m) && desc.start_radius_m > 0.0)
          ? desc.start_radius_m
          : 0.0;
  slot.mesh->position.set(desc.center.x, desc.center.y, desc.center.z);
  slot.mesh->scale.set(start_r, 1.0, start_r);
  if (slot.mesh->material) {
    slot.mesh->material->color.setHex(desc.color_hex);
    slot.mesh->material->opacity = kRingBaseOpacity;
  }
  slot.mesh->visible = true;
}

void ShockwaveRingPool::step(double dt_s) {
  const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;

  for (Slot& slot : slots_) {
    if (!slot.active) continue;
    slot.age_s += dt;
    if (!slot.mesh) continue;

    const double duration =
        std::isfinite(slot.desc.duration_s) ? std::max(slot.desc.duration_s, 0.05) : 0.9;
    const double t = std::clamp(slot.age_s / duration, 0.0, 1.0);

    const double start_r =
        std::isfinite(slot.desc.start_radius_m) ? std::max(0.0, slot.desc.start_radius_m) : 0.5;
    const double end_r =
        std::isfinite(slot.desc.end_radius_m) ? std::max(0.0, slot.desc.end_radius_m) : 12.0;
    const double r = std::max(0.0, start_r + (end_r - start_r) * t);
    slot.mesh->scale.set(r, 1.0, r);

    const double fade = 1.0 - t;
    const double opacity = kRingBaseOpacity * fade * fade;
    if (slot.mesh->material) {
      slot.mesh->material->opacity = opacity;
    }

    if (t >= 1.0) {
      slot.active = false;
      slot.mesh->visible = false;
      if (slot.mesh->material) {
        slot.mesh->material->opacity = 0.0;
      }
    }
  }
}

void ShockwaveRingPool::clear() {
  for (Slot& slot : slots_) {
    slot.active = false;
    slot.age_s = 0.0;
    if (slot.mesh) {
      slot.mesh->visible = false;
      if (slot.mesh->material) {
        slot.mesh->material->opacity = 0.0;
      }
    }
  }
  next_slot_ = 0u;
}

std::size_t ShockwaveRingPool::activeCount() const noexcept {
  std::size_t count = 0u;
  for (const Slot& slot : slots_) {
    if (slot.active) {
      ++count;
    }
  }
  return count;
}

}  // namespace fs::vfx
