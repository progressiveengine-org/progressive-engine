// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_destructible_world.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace pe::physics {
namespace {

constexpr double kPiP = 3.14159265358979323846;
constexpr double kGravityP = 9.81;

int cellCoord(double v, double cell_sz) noexcept {
  return static_cast<int>(std::floor(v / std::max(0.5, cell_sz)));
}

}  // namespace

double DestructibleWorld3D::tubePlasticMomentNm(double od_m, double wall_m, double fy_pa) noexcept {
  const double d_out = std::max(0.01, od_m);
  const double d_in = std::max(0.0, d_out - 2.0 * std::clamp(wall_m, 0.0005, 0.45 * d_out));
  return std::max(0.0, ((d_out * d_out * d_out - d_in * d_in * d_in) / 6.0) * fy_pa);
}

DestructibleWorld3D::DestructibleWorld3D(double cell_size_m)
    : cell_size_m_(std::clamp(cell_size_m, 1.0, 24.0)) {}

double DestructibleWorld3D::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>(rng_ & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

void DestructibleWorld3D::clear() {
  objects_.clear();
  nodes_.clear();
  beams_.clear();
  hinges_.clear();
  attachments_.clear();
  debris_.clear();
  branches_.clear();
  sparks_.clear();
  spatial_grid_.clear();
  awake_object_ids_.clear();
  newly_struck_ids_.clear();
  stats_ = {};
  rng_ = 0x30302026u;
}

void DestructibleWorld3D::removeTile(std::string_view tile_key) {
  for (auto& obj : objects_) {
    if (!obj.removed && obj.tile_key == tile_key) {
      obj.removed = true;
      obj.sleep_state = ObjectSleepState::SleepingIntact;
      for (int bi = obj.beam_begin; bi < obj.beam_end; ++bi) {
        beams_[static_cast<std::size_t>(bi)].broken = true;
      }
      if (obj.attachment_idx >= 0 &&
          static_cast<std::size_t>(obj.attachment_idx) < attachments_.size()) {
        attachments_[static_cast<std::size_t>(obj.attachment_idx)].detached = true;
        attachments_[static_cast<std::size_t>(obj.attachment_idx)].glass_shattered = true;
      }
    }
  }
  refreshStats();
}

void DestructibleWorld3D::finishObjectBounds(int obj_idx) {
  auto& obj = objects_[static_cast<std::size_t>(obj_idx)];
  obj.node_end = static_cast<int>(nodes_.size());
  obj.beam_end = static_cast<int>(beams_.size());
  obj.hinge_end = static_cast<int>(hinges_.size());
  obj.min_x = 1e9; obj.max_x = -1e9;
  obj.min_z = 1e9; obj.max_z = -1e9;
  obj.max_y = obj.ground_y + 1.0;
  for (int i = obj.node_begin; i < obj.node_end; ++i) {
    const auto& n = nodes_[static_cast<std::size_t>(i)];
    obj.min_x = std::min(obj.min_x, n.x0);
    obj.max_x = std::max(obj.max_x, n.x0);
    obj.min_z = std::min(obj.min_z, n.z0);
    obj.max_z = std::max(obj.max_z, n.z0);
    obj.max_y = std::max(obj.max_y, n.y0);
  }
  registerObjectInSpatialGrid(obj_idx);
  refreshStats();
}

void DestructibleWorld3D::registerObjectInSpatialGrid(int obj_idx) {
  const auto& obj = objects_[static_cast<std::size_t>(obj_idx)];
  const int c0x = cellCoord(obj.min_x - 0.5, cell_size_m_);
  const int c1x = cellCoord(obj.max_x + 0.5, cell_size_m_);
  const int c0z = cellCoord(obj.min_z - 0.5, cell_size_m_);
  const int c1z = cellCoord(obj.max_z + 0.5, cell_size_m_);
  for (int cx = c0x; cx <= c1x; ++cx) {
    for (int cz = c0z; cz <= c1z; ++cz) {
      spatial_grid_[CellKey{cx, cz}].push_back(obj_idx);
    }
  }
}

int DestructibleWorld3D::addStvoRoadSign(
    std::string_view tile_key, double x, double ground_y, double z,
    double yaw_rad, SignPlateStyle style, AnchorType anchor) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::StvoRoadSign;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double mp = tubePlasticMomentNm(0.054, 0.0026, default_steel_mpa_ * 1e6);
  constexpr double kYs[5] = {0.0, 0.56, 1.12, 1.68, 2.24};
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    DestructibleNode3D n{};
    n.x = n.x0 = x;
    n.y = n.y0 = ground_y + kYs[k];
    n.z = n.z0 = z;
    n.is_anchor = (k == 0);
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / 1.15);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 4; ++k) {
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1];
    b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = kYs[k + 1] - kYs[k];
    b.radius_m = 0.027;
    b.color_hex = 0xa8b3c2u;  // Hot-dip galvanized StVO steel tube
    b.is_post = true;
    beams_.push_back(b);
  }
  for (int k = 1; k <= 3; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1];
    h.object_id = oid;
    h.yield_angle_rad = 0.035;
    h.tear_angle_rad = 1.65;
    h.moment_capacity_nm = mp;
    hinges_.push_back(h);
  }

  DestructibleAttachment3D att{};
  att.object_id = oid;
  att.style = style;
  att.node_prev = ids[3];
  att.node_top = ids[4];
  att.x = x; att.y = ground_y + 2.24; att.z = z;
  att.yaw_rad = yaw_rad;
  objects_[static_cast<std::size_t>(oid)].attachment_idx = static_cast<int>(attachments_.size());
  attachments_.push_back(att);

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addTrafficLightAmpel(
    std::string_view tile_key, double x, double ground_y, double z,
    double yaw_rad, AnchorType anchor) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::TrafficLightAmpel;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double mp = tubePlasticMomentNm(0.114, 0.0040, default_steel_mpa_ * 1e6);
  constexpr double kYs[5] = {0.0, 0.85, 1.70, 2.55, 3.40};
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    DestructibleNode3D n{};
    n.x = n.x0 = x;
    n.y = n.y0 = ground_y + kYs[k];
    n.z = n.z0 = z;
    n.is_anchor = (k == 0);
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / 4.2);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 4; ++k) {
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1];
    b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = kYs[k + 1] - kYs[k];
    b.radius_m = 0.057;
    b.color_hex = 0x334155u;  // Dark German DB703 / anthracite Ampel steel mast
    b.is_post = true;
    beams_.push_back(b);
  }
  for (int k = 1; k <= 3; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1];
    h.object_id = oid;
    h.yield_angle_rad = 0.030;
    h.tear_angle_rad = 1.65;
    h.moment_capacity_nm = mp;
    hinges_.push_back(h);
  }

  DestructibleAttachment3D att{};
  att.object_id = oid;
  att.style = SignPlateStyle::TrafficLightHead;
  att.node_prev = ids[3];
  att.node_top = ids[4];
  att.x = x; att.y = ground_y + 3.40; att.z = z;
  att.yaw_rad = yaw_rad;
  objects_[static_cast<std::size_t>(oid)].attachment_idx = static_cast<int>(attachments_.size());
  attachments_.push_back(att);

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addStreetLampLaterne(
    std::string_view tile_key, double x, double ground_y, double z,
    double yaw_rad, AnchorType anchor) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::StreetLampLaterne;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double mp = tubePlasticMomentNm(0.102, 0.0036, default_steel_mpa_ * 1e6);
  constexpr double kYs[5] = {0.0, 1.15, 2.30, 3.45, 4.60};
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    DestructibleNode3D n{};
    n.x = n.x0 = x;
    n.y = n.y0 = ground_y + kYs[k];
    n.z = n.z0 = z;
    n.is_anchor = (k == 0);
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / 3.4);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 4; ++k) {
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1];
    b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = kYs[k + 1] - kYs[k];
    b.radius_m = 0.052 - 0.004 * k;
    b.color_hex = 0x64748bu;
    b.is_post = true;
    beams_.push_back(b);
  }
  for (int k = 1; k <= 3; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1];
    h.object_id = oid;
    h.yield_angle_rad = 0.030;
    h.tear_angle_rad = 1.65;
    h.moment_capacity_nm = mp;
    hinges_.push_back(h);
  }

  DestructibleAttachment3D att{};
  att.object_id = oid;
  att.style = SignPlateStyle::StreetLampHead;
  att.node_prev = ids[3];
  att.node_top = ids[4];
  att.x = x; att.y = ground_y + 4.60; att.z = z;
  att.yaw_rad = yaw_rad;
  objects_[static_cast<std::size_t>(oid)].attachment_idx = static_cast<int>(attachments_.size());
  attachments_.push_back(att);

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addZobUmlaufsperreRun(
    std::string_view tile_key, double x0, double z0, double x1, double z1,
    double ground_y, AnchorType anchor) {
  const double span = std::hypot(x1 - x0, z1 - z0);
  if (span < 0.25) return -1;

  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::ZobUmlaufsperre;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double fy_pa = default_steel_mpa_ * 1e6;
  const double mp_post = tubePlasticMomentNm(0.062, 0.0032, fy_pa);
  const double mp_top = tubePlasticMomentNm(0.064, 0.0032, fy_pa);
  const double mp_mid = tubePlasticMomentNm(0.054, 0.0029, fy_pa);

  const int n_posts = std::max(2, static_cast<int>(std::round(span / 1.45)) + 1);
  constexpr double kPy[5] = {0.0, 0.25, 0.54, 0.78, 1.03};
  constexpr std::uint32_t kPcol[4] = {0xebedf0u, 0xc81414u, 0xebedf0u, 0xc81414u};

  std::vector<int> mid_nodes, top_nodes;
  for (int p = 0; p < n_posts; ++p) {
    const double t = static_cast<double>(p) / static_cast<double>(n_posts - 1);
    const double px = x0 + (x1 - x0) * t;
    const double pz = z0 + (z1 - z0) * t;
    int ids[5] = {};
    for (int k = 0; k < 5; ++k) {
      DestructibleNode3D n{};
      n.x = n.x0 = px; n.y = n.y0 = ground_y + kPy[k]; n.z = n.z0 = pz;
      n.is_anchor = (k == 0);
      n.inv_mass = (k == 0) ? 0.0 : (1.0 / 1.45);
      n.object_id = oid;
      ids[k] = static_cast<int>(nodes_.size());
      nodes_.push_back(n);
    }
    mid_nodes.push_back(ids[2]);
    top_nodes.push_back(ids[4]);
    for (int k = 0; k < 4; ++k) {
      DestructibleBeam3D b{};
      b.a = ids[k]; b.b = ids[k + 1]; b.object_id = oid;
      b.rest_len_m = b.cur_rest_len_m = kPy[k + 1] - kPy[k];
      b.radius_m = 0.031; b.color_hex = kPcol[k]; b.is_post = true;
      beams_.push_back(b);
    }
    for (int k = 1; k <= 3; ++k) {
      DestructibleHinge3D h{};
      h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1]; h.object_id = oid;
      h.yield_angle_rad = 0.032; h.tear_angle_rad = 1.65; h.moment_capacity_nm = mp_post;
      hinges_.push_back(h);
    }
  }

  for (int r = 0; r < 2; ++r) {
    const bool is_top = (r == 1);
    const auto& pns = is_top ? top_nodes : mid_nodes;
    const double ry = ground_y + (is_top ? 1.03 : 0.54);
    int stripe = 0;
    for (int bay = 0; bay < n_posts - 1; ++bay) {
      const int na = pns[static_cast<std::size_t>(bay)];
      const int nb = pns[static_cast<std::size_t>(bay + 1)];
      const double ax = nodes_[static_cast<std::size_t>(na)].x0;
      const double az = nodes_[static_cast<std::size_t>(na)].z0;
      const double bx = nodes_[static_cast<std::size_t>(nb)].x0;
      const double bz = nodes_[static_cast<std::size_t>(nb)].z0;
      const double blen = std::hypot(bx - ax, bz - az);
      const int nseg = std::max(3, static_cast<int>(std::round(blen / 0.36)));
      std::vector<int> ch;
      ch.push_back(na);
      for (int s = 1; s < nseg; ++s) {
        const double f = static_cast<double>(s) / static_cast<double>(nseg);
        DestructibleNode3D rn{};
        rn.x = rn.x0 = ax + (bx - ax) * f; rn.y = rn.y0 = ry; rn.z = rn.z0 = az + (bz - az) * f;
        rn.inv_mass = 1.0 / (is_top ? 1.65 : 1.30); rn.object_id = oid;
        ch.push_back(static_cast<int>(nodes_.size()));
        nodes_.push_back(rn);
      }
      ch.push_back(nb);
      for (int s = 0; s < nseg; ++s) {
        DestructibleBeam3D b{};
        b.a = ch[static_cast<std::size_t>(s)]; b.b = ch[static_cast<std::size_t>(s + 1)]; b.object_id = oid;
        b.rest_len_m = b.cur_rest_len_m = blen / static_cast<double>(nseg);
        b.radius_m = is_top ? 0.032 : 0.027;
        b.color_hex = (stripe++ % 2 == 1) ? 0xc81414u : 0xebedf0u;
        b.is_weld_end = (s == 0 || s == nseg - 1);
        beams_.push_back(b);
      }
      for (int s = 1; s < nseg; ++s) {
        DestructibleHinge3D h{};
        h.prev = ch[static_cast<std::size_t>(s - 1)]; h.mid = ch[static_cast<std::size_t>(s)];
        h.next = ch[static_cast<std::size_t>(s + 1)]; h.object_id = oid;
        h.yield_angle_rad = 0.036; h.tear_angle_rad = 1.60;
        h.moment_capacity_nm = is_top ? mp_top : mp_mid;
        hinges_.push_back(h);
      }
      // Welded 90 deg T-joints at both post ends
      for (int end_i = 0; end_i < 2; ++end_i) {
        DestructibleHinge3D tw{};
        tw.prev = (end_i == 0 ? na : nb) - 1;
        tw.mid = (end_i == 0 ? na : nb);
        tw.next = (end_i == 0 ? ch[1] : ch[static_cast<std::size_t>(nseg - 1)]);
        tw.object_id = oid; tw.rest_cos = 0.0;
        tw.yield_angle_rad = 0.04; tw.tear_angle_rad = 1.12;
        tw.moment_capacity_nm = (is_top ? mp_top : mp_mid) * 0.9;
        tw.is_weld_tjoint = true;
        hinges_.push_back(tw);
      }
    }
  }

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addBikeRackHoop(
    std::string_view tile_key, double cx, double ground_y, double cz, double yaw_rad) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::BikeRackHoop;
  obj.anchor = AnchorType::CastInConcrete;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double c = std::cos(yaw_rad), s = std::sin(yaw_rad);
  const double lpts[5][3] = {
      {0.0, 0.00, -0.38}, {0.0, 0.45, -0.38}, {0.0, 0.84, -0.34}, {0.0, 0.84, +0.34}, {0.0, 0.00, +0.38}};
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    DestructibleNode3D n{};
    n.x = n.x0 = cx + lpts[k][0] * c - lpts[k][2] * s;
    n.y = n.y0 = ground_y + lpts[k][1];
    n.z = n.z0 = cz + lpts[k][0] * s + lpts[k][2] * c;
    n.is_anchor = (k == 0 || k == 4);
    n.inv_mass = n.is_anchor ? 0.0 : (1.0 / 1.15);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  const double mp = tubePlasticMomentNm(0.048, 0.0026, default_steel_mpa_ * 1e6);
  for (int k = 0; k < 4; ++k) {
    const auto& na = nodes_[static_cast<std::size_t>(ids[k])];
    const auto& nb = nodes_[static_cast<std::size_t>(ids[k + 1])];
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1]; b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = std::hypot(nb.x0 - na.x0, std::hypot(nb.y0 - na.y0, nb.z0 - na.z0));
    b.radius_m = 0.024; b.color_hex = 0x94a3b8u;
    b.is_post = (k == 0 || k == 3);
    beams_.push_back(b);
  }
  for (int k = 1; k <= 3; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1]; h.object_id = oid;
    h.yield_angle_rad = 0.04; h.tear_angle_rad = 1.55; h.moment_capacity_nm = mp;
    hinges_.push_back(h);
  }

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addZobCanopyShelter(
    std::string_view tile_key, double p0x, double p0z, double p1x, double p1z,
    double ground_y, AnchorType anchor) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::ZobCanopyShelter;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double mp_col = 46000.0 * (default_steel_mpa_ / 235.0);
  constexpr double kColY[5] = {0.0, 0.92, 1.84, 2.76, 3.68};
  int top_nodes[2] = {-1, -1};
  const double pxs[2] = {p0x, p1x};
  const double pzs[2] = {p0z, p1z};

  for (int pi = 0; pi < 2; ++pi) {
    int ids[5] = {};
    for (int k = 0; k < 5; ++k) {
      DestructibleNode3D n{};
      n.x = n.x0 = pxs[pi];
      n.y = n.y0 = ground_y + kColY[k];
      n.z = n.z0 = pzs[pi];
      n.is_anchor = (k == 0);
      n.is_heavy_column = true;
      const double m = (k == 0) ? 95.0 : ((k == 4) ? 140.0 : 42.0);
      n.inv_mass = (k == 0) ? 0.0 : (1.0 / m);
      n.object_id = oid;
      ids[k] = static_cast<int>(nodes_.size());
      nodes_.push_back(n);
    }
    top_nodes[pi] = ids[4];
    for (int k = 0; k < 4; ++k) {
      DestructibleBeam3D b{};
      b.a = ids[k]; b.b = ids[k + 1]; b.object_id = oid;
      b.rest_len_m = b.cur_rest_len_m = kColY[k + 1] - kColY[k];
      b.radius_m = 0.132; b.width_scale = 1.92; b.depth_scale = 1.92;
      b.color_hex = 0x2d333bu;  // DB703 Anthracite Steel
      b.is_post = true; b.is_box_profile = true; b.is_heavy_column = true;
      beams_.push_back(b);
    }
    for (int k = 1; k <= 3; ++k) {
      DestructibleHinge3D h{};
      h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1]; h.object_id = oid;
      h.yield_angle_rad = 0.025; h.tear_angle_rad = 1.85; h.moment_capacity_nm = mp_col;
      hinges_.push_back(h);
    }
  }

  DestructibleAttachment3D att{};
  att.object_id = oid;
  att.is_canopy_roof = true;
  att.canopy_p0_top = top_nodes[0];
  att.canopy_p1_top = top_nodes[1];
  att.span_m = std::max(1.5, std::hypot(p1x - p0x, p1z - p0z));
  att.rest_top_y = ground_y + 3.68;
  att.x = 0.5 * (p0x + p1x);
  att.y = ground_y + 3.76;
  att.z = 0.5 * (p0z + p1z);
  att.yaw_rad = std::atan2(-(p1z - p0z), p1x - p0x);
  att.pitch_rad = 0.06;
  att.has_glass_pane = true;
  att.glass_cx = p0x + (p1x - p0x) * 0.30;
  att.glass_cy = ground_y + 1.32;
  att.glass_cz = p0z + (p1z - p0z) * 0.30;
  att.glass_w = 2.05;
  att.glass_h = 2.20;
  objects_[static_cast<std::size_t>(oid)].attachment_idx = static_cast<int>(attachments_.size());
  attachments_.push_back(att);

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addWBeamGuardrail(
    std::string_view tile_key, double x0, double z0, double x1, double z1,
    double ground_y, double post_spacing_m) {
  const double total_len = std::hypot(x1 - x0, z1 - z0);
  if (total_len < 1.5) return -1;

  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::WBeamGuardrail;
  obj.anchor = AnchorType::SoilDrivenPost;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  // Authentic German DIN EN 1317 Esp/Schutzplanke: 0.75 m high corrugated galvanized W-beam on Sigma-100 posts
  const double fy_pa = default_steel_mpa_ * 1e6;
  const double mp_post = 6200.0 * (default_steel_mpa_ / 235.0);
  const double mp_ribbon = 9500.0 * (default_steel_mpa_ / 235.0);
  const int n_posts = std::max(3, static_cast<int>(std::round(total_len / std::clamp(post_spacing_m, 1.3, 4.0))) + 1);

  std::vector<int> rail_nodes;
  for (int p = 0; p < n_posts; ++p) {
    const double t = static_cast<double>(p) / static_cast<double>(n_posts - 1);
    const double px = x0 + (x1 - x0) * t;
    const double pz = z0 + (z1 - z0) * t;
    constexpr double kGy[3] = {0.0, 0.38, 0.75};
    int pids[3] = {};
    for (int k = 0; k < 3; ++k) {
      DestructibleNode3D n{};
      n.x = n.x0 = px; n.y = n.y0 = ground_y + kGy[k]; n.z = n.z0 = pz;
      n.is_anchor = (k == 0);
      n.inv_mass = (k == 0) ? 0.0 : (1.0 / 6.5);
      n.object_id = oid;
      pids[k] = static_cast<int>(nodes_.size());
      nodes_.push_back(n);
    }
    rail_nodes.push_back(pids[2]);
    for (int k = 0; k < 2; ++k) {
      DestructibleBeam3D b{};
      b.a = pids[k]; b.b = pids[k + 1]; b.object_id = oid;
      b.rest_len_m = b.cur_rest_len_m = kGy[k + 1] - kGy[k];
      b.radius_m = 0.048; b.width_scale = 1.6; b.depth_scale = 1.1;
      b.color_hex = 0x7a8492u;  // Galvanized Sigma-100 steel post
      b.is_post = true; b.is_box_profile = true;
      beams_.push_back(b);
    }
    DestructibleHinge3D ph{};
    ph.prev = pids[0]; ph.mid = pids[1]; ph.next = pids[2]; ph.object_id = oid;
    ph.yield_angle_rad = 0.04; ph.tear_angle_rad = 1.75; ph.moment_capacity_nm = mp_post;
    hinges_.push_back(ph);
  }

  // Continuous corrugated galvanized W-beam tension ribbon linking all Sigma-100 posts!
  for (int bay = 0; bay < n_posts - 1; ++bay) {
    const int na = rail_nodes[static_cast<std::size_t>(bay)];
    const int nb = rail_nodes[static_cast<std::size_t>(bay + 1)];
    const double ax = nodes_[static_cast<std::size_t>(na)].x0;
    const double az = nodes_[static_cast<std::size_t>(na)].z0;
    const double bx = nodes_[static_cast<std::size_t>(nb)].x0;
    const double bz = nodes_[static_cast<std::size_t>(nb)].z0;
    // Subdivide each 2 m bay with a midspan node so the W-beam visibly bows & cradles the car!
    DestructibleNode3D mid{};
    mid.x = mid.x0 = 0.5 * (ax + bx);
    mid.y = mid.y0 = ground_y + 0.75;
    mid.z = mid.z0 = 0.5 * (az + bz);
    mid.inv_mass = 1.0 / 9.5;
    mid.object_id = oid;
    const int nm = static_cast<int>(nodes_.size());
    nodes_.push_back(mid);

    const double half_l = 0.5 * std::hypot(bx - ax, bz - az);
    const int pair[2][2] = {{na, nm}, {nm, nb}};
    for (int s = 0; s < 2; ++s) {
      DestructibleBeam3D rb{};
      rb.a = pair[s][0]; rb.b = pair[s][1]; rb.object_id = oid;
      rb.rest_len_m = rb.cur_rest_len_m = half_l;
      rb.radius_m = 0.145; rb.width_scale = 2.1; rb.depth_scale = 0.55;  // Flat 310 mm W-beam steel ribbon!
      rb.color_hex = 0xc5cdd6u;  // Bright galvanized highway steel guardrail
      rb.is_box_profile = true;
      beams_.push_back(rb);
    }
    DestructibleHinge3D rh{};
    rh.prev = na; rh.mid = nm; rh.next = nb; rh.object_id = oid;
    rh.yield_angle_rad = 0.032; rh.tear_angle_rad = 1.55; rh.moment_capacity_nm = mp_ribbon;
    hinges_.push_back(rh);
  }
  (void)fy_pa;

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addSteelBollard(
    std::string_view tile_key, double x, double ground_y, double z, AnchorType anchor) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::SteelBollard;
  obj.anchor = anchor;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double mp = tubePlasticMomentNm(0.088, 0.0036, default_steel_mpa_ * 1e6);
  constexpr double kBy[4] = {0.0, 0.32, 0.64, 0.96};
  constexpr std::uint32_t kBcol[3] = {0xebedf0u, 0xc81414u, 0xebedf0u};
  int ids[4] = {};
  for (int k = 0; k < 4; ++k) {
    DestructibleNode3D n{};
    n.x = n.x0 = x; n.y = n.y0 = ground_y + kBy[k]; n.z = n.z0 = z;
    n.is_anchor = (k == 0);
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / 2.4);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 3; ++k) {
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1]; b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = kBy[k + 1] - kBy[k];
    b.radius_m = 0.044; b.color_hex = kBcol[k]; b.is_post = true;
    beams_.push_back(b);
  }
  for (int k = 1; k <= 2; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1]; h.object_id = oid;
    h.yield_angle_rad = 0.035; h.tear_angle_rad = 1.65; h.moment_capacity_nm = mp;
    hinges_.push_back(h);
  }

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addRoadsideTree(
    std::string_view tile_key, double x, double ground_y, double z,
    double trunk_diam_m, double height_m) {
  const int oid = static_cast<int>(objects_.size());
  DestructibleObject3D obj{};
  obj.id = oid;
  obj.tile_key = std::string(tile_key);
  obj.kind = DestructibleKind::RoadsideTree;
  obj.anchor = AnchorType::CastInConcrete;
  obj.ground_y = ground_y;
  obj.steel_grade_mpa = default_steel_mpa_;
  obj.node_begin = static_cast<int>(nodes_.size());
  obj.beam_begin = static_cast<int>(beams_.size());
  obj.hinge_begin = static_cast<int>(hinges_.size());
  objects_.push_back(obj);

  const double d_trunk = std::clamp(trunk_diam_m, 0.14, 0.65);
  const double h_trunk = std::clamp(height_m * 0.66, 3.10, 4.40);
  // Real European deciduous tree (Tilia/Acer, sigma_b ~ 75 MPa): flexible upright timber that arrests a car without folding flat!
  const double mp_timber = 12500000.0 * std::pow(d_trunk, 3.0);
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    const double f = static_cast<double>(k) / 4.0;
    DestructibleNode3D n{};
    n.x = n.x0 = x;
    n.y = n.y0 = ground_y + h_trunk * f;
    n.z = n.z0 = z;
    n.is_anchor = (k == 0);
    n.is_heavy_column = (d_trunk >= 0.24);
    const double m_node = (k == 0) ? 180.0 : ((k == 4) ? 110.0 : (58.0 * (d_trunk / 0.36)));
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / m_node);
    n.object_id = oid;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 4; ++k) {
    const double f = static_cast<double>(k) / 4.0;
    DestructibleBeam3D b{};
    b.a = ids[k]; b.b = ids[k + 1]; b.object_id = oid;
    b.rest_len_m = b.cur_rest_len_m = h_trunk * 0.25;
    b.radius_m = 0.5 * d_trunk * (1.08 - 0.34 * f);
    b.color_hex = 0x523b28u;  // Furrowed European broadleaf bark brown
    b.is_post = true;
    b.is_heavy_column = (d_trunk >= 0.24);
    beams_.push_back(b);
  }
  for (int k = 1; k <= 3; ++k) {
    DestructibleHinge3D h{};
    h.prev = ids[k - 1]; h.mid = ids[k]; h.next = ids[k + 1]; h.object_id = oid;
    h.yield_angle_rad = 0.022;
    h.tear_angle_rad = 1.65;
    h.moment_capacity_nm = mp_timber;
    hinges_.push_back(h);
  }

  DestructibleAttachment3D att{};
  att.object_id = oid;
  att.style = SignPlateStyle::TreeCanopyCrown;
  att.node_prev = ids[3];
  att.node_top = ids[4];
  att.x = x; att.y = ground_y + h_trunk; att.z = z;
  att.branches_remaining = 5;  // Drops 4-5 leafy branches on trunk shock!
  att.crown_radius_m = std::clamp(height_m * 0.34, 1.35, 2.35);
  objects_[static_cast<std::size_t>(oid)].attachment_idx = static_cast<int>(attachments_.size());
  attachments_.push_back(att);

  finishObjectBounds(oid);
  return oid;
}

int DestructibleWorld3D::addFromGlbDescriptor(const GlbPropDescriptor& desc) {
  // Automatic geometry & material classifier for arbitrary DriveSim static GLB props!
  const double horiz_span = std::max(desc.size_x, desc.size_z);
  const double c = std::cos(desc.yaw_rad), s = std::sin(desc.yaw_rad);
  if (desc.has_glass_material && desc.size_y > 2.4 && horiz_span > 3.0) {
    const double hl = 0.45 * horiz_span;
    return addZobCanopyShelter(desc.tile_key,
                               desc.cx - c * hl, desc.cz - s * hl,
                               desc.cx + c * hl, desc.cz + s * hl,
                               desc.ground_y, AnchorType::CastInConcrete);
  }
  if ((desc.is_long_barrier || desc.has_red_white_stripes) && horiz_span >= 1.2 && desc.size_y <= 1.3) {
    const double hl = 0.5 * horiz_span;
    if (desc.has_red_white_stripes) {
      return addZobUmlaufsperreRun(desc.tile_key,
                                   desc.cx - c * hl, desc.cz - s * hl,
                                   desc.cx + c * hl, desc.cz + s * hl,
                                   desc.ground_y, AnchorType::CastInConcrete);
    }
    return addWBeamGuardrail(desc.tile_key,
                             desc.cx - c * hl, desc.cz - s * hl,
                             desc.cx + c * hl, desc.cz + s * hl,
                             desc.ground_y, 2.0);
  }
  if (desc.size_y >= 3.9) {
    return addStreetLampLaterne(desc.tile_key, desc.cx, desc.ground_y, desc.cz, desc.yaw_rad);
  }
  if (desc.size_y >= 2.8) {
    return addTrafficLightAmpel(desc.tile_key, desc.cx, desc.ground_y, desc.cz, desc.yaw_rad);
  }
  if (desc.size_y <= 1.25 && horiz_span <= 0.40) {
    return addSteelBollard(desc.tile_key, desc.cx, desc.ground_y, desc.cz);
  }
  return addStvoRoadSign(desc.tile_key, desc.cx, desc.ground_y, desc.cz,
                         desc.yaw_rad, SignPlateStyle::YieldTriangle205);
}

void DestructibleWorld3D::spawnConcreteSpall(double x, double y, double z, int count, bool with_bolts) {
  for (int i = 0; i < count && debris_.size() < 220u; ++i) {
    const double ang = 2.0 * kPiP * nextRand();
    const double spd = 1.4 + 3.6 * nextRand();
    DestructibleDebris3D d{};
    d.x = x + (nextRand() - 0.5) * 0.10;
    d.y = y + 0.04 + 0.04 * nextRand();
    d.z = z + (nextRand() - 0.5) * 0.10;
    d.vx = std::cos(ang) * spd;
    d.vy = 1.6 + 3.2 * nextRand();
    d.vz = std::sin(ang) * spd;
    d.wx = (nextRand() - 0.5) * 24.0;
    d.wy = (nextRand() - 0.5) * 24.0;
    d.wz = (nextRand() - 0.5) * 24.0;
    const bool bolt = with_bolts && (i < 3);
    d.kind = bolt ? 1 : 0;
    d.sx = bolt ? 0.018 : (0.04 + 0.045 * nextRand());
    d.sy = bolt ? 0.055 : (0.025 + 0.032 * nextRand());
    d.sz = bolt ? 0.018 : (0.04 + 0.045 * nextRand());
    d.color_hex = bolt ? 0xdbe2e9u : ((i % 2 == 0) ? 0x9ca3afu : 0x6b7280u);
    d.active = true;
    debris_.push_back(d);
  }
}

void DestructibleWorld3D::spawnGlassShards(
    double x, double y, double z, double w, double h, double vx, double vz, int count) {
  for (int i = 0; i < count && debris_.size() < 220u; ++i) {
    const double ang = 2.0 * kPiP * nextRand();
    const double spd = 1.4 + 4.8 * nextRand();
    DestructibleDebris3D d{};
    d.x = x + (nextRand() - 0.5) * w * 0.85;
    d.y = y + (nextRand() - 0.5) * h * 0.80;
    d.z = z + (nextRand() - 0.5) * 0.16;
    d.vx = vx * 0.30 + std::cos(ang) * spd;
    d.vy = 0.6 + 3.0 * nextRand();
    d.vz = vz * 0.30 + std::sin(ang) * spd;
    d.wx = (nextRand() - 0.5) * 32.0;
    d.wy = (nextRand() - 0.5) * 32.0;
    d.wz = (nextRand() - 0.5) * 32.0;
    d.kind = 2;
    d.sx = 0.055 + 0.10 * nextRand();
    d.sy = 0.045 + 0.09 * nextRand();
    d.sz = 0.014;
    d.color_hex = (i % 2 == 0) ? 0x93c5fdu : 0xbae6fdu;
    d.active = true;
    debris_.push_back(d);
  }
}

void DestructibleWorld3D::spawnTreeBranchesAndLeaves(
    double cx, double cy, double cz, double crown_r,
    double veh_vx, double veh_vz, int branch_count, int leaf_bark_count) {
  const double v_spd = std::hypot(veh_vx, veh_vz);
  const double bx_dir = (v_spd > 0.2) ? (-veh_vx / v_spd) : -1.0;  // Back toward approaching vehicle hood!
  const double bz_dir = (v_spd > 0.2) ? (-veh_vz / v_spd) : 0.0;
  const double px_dir = -bz_dir;
  const double pz_dir = bx_dir;
  // Spawn 5 full 3D leafy wooden branches snapping from the crown: 3 rain directly onto car hood/roof, 2 onto verge/road!
  for (int i = 0; i < branch_count && branches_.size() < 36u; ++i) {
    FallingBranch3D br{};
    if (i < 3) {
      // Aim directly over the car hood, windshield & roof right behind the struck trunk!
      const double back_off = 0.85 + static_cast<double>(i) * 0.72 + (nextRand() - 0.5) * 0.28;
      const double side_off = (static_cast<double>(i) - 1.0) * 0.58 + (nextRand() - 0.5) * 0.25;
      br.x = cx + bx_dir * back_off + px_dir * side_off;
      br.y = cy + 0.15 + 0.75 * nextRand();
      br.z = cz + bz_dir * back_off + pz_dir * side_off;
      br.vx = bx_dir * (0.45 + 0.55 * nextRand()) + px_dir * ((nextRand() - 0.5) * 0.6);
      br.vy = -0.35 + 0.65 * nextRand();
      br.vz = bz_dir * (0.45 + 0.55 * nextRand()) + pz_dir * ((nextRand() - 0.5) * 0.6);
    } else {
      const double side_s = (i % 2 == 0) ? 1.0 : -1.0;
      const double back_off = 0.45 + 1.15 * nextRand();
      const double side_off = side_s * (1.25 + 0.65 * nextRand());
      br.x = cx + bx_dir * back_off + px_dir * side_off;
      br.y = cy + 0.25 + 0.90 * nextRand();
      br.z = cz + bz_dir * back_off + pz_dir * side_off;
      br.vx = bx_dir * 0.35 + px_dir * side_s * (0.9 + 0.7 * nextRand());
      br.vy = 0.2 + 0.8 * nextRand();
      br.vz = bz_dir * 0.35 + pz_dir * side_s * (0.9 + 0.7 * nextRand());
    }
    br.rx = (nextRand() - 0.5) * 1.4;
    br.ry = nextRand() * kPiP;
    br.rz = (nextRand() - 0.5) * 1.4;
    br.wx = (nextRand() - 0.5) * 5.2;
    br.wy = (nextRand() - 0.5) * 5.2;
    br.wz = (nextRand() - 0.5) * 5.2;
    br.length_m = 0.95 + 0.42 * nextRand();
    br.radius_m = 0.032 + 0.012 * nextRand();
    br.leaf_radius_m = 0.34 + 0.12 * nextRand();
    br.active = true;
    branches_.push_back(br);
    stats_.branches_dropped += 1;
  }
  // Spawn fluttering green leaves & brown bark splinters drifting down!
  for (int i = 0; i < leaf_bark_count && debris_.size() < 220u; ++i) {
    const double ang = 2.0 * kPiP * nextRand();
    const double rad = crown_r * (0.3 + 0.75 * nextRand());
    const bool is_bark = (i % 4 == 0);
    DestructibleDebris3D d{};
    d.x = cx + std::cos(ang) * (is_bark ? 0.25 : rad);
    d.y = is_bark ? (default_ground_y_ + 0.65 + 0.9 * nextRand()) : (cy + 0.2 + 1.4 * nextRand());
    d.z = cz + std::sin(ang) * (is_bark ? 0.25 : rad);
    d.vx = std::cos(ang) * (is_bark ? (2.0 + 3.0 * nextRand()) : (0.6 + 1.8 * nextRand()));
    d.vy = is_bark ? (1.2 + 2.4 * nextRand()) : (0.2 + 1.2 * nextRand());
    d.vz = std::sin(ang) * (is_bark ? (2.0 + 3.0 * nextRand()) : (0.6 + 1.8 * nextRand()));
    d.wx = (nextRand() - 0.5) * 18.0;
    d.wy = (nextRand() - 0.5) * 18.0;
    d.wz = (nextRand() - 0.5) * 18.0;
    d.kind = is_bark ? 3 : 4;  // 3=bark splinter, 4=fluttering green leaf cluster
    d.sx = is_bark ? (0.04 + 0.05 * nextRand()) : (0.11 + 0.08 * nextRand());
    d.sy = is_bark ? 0.025 : 0.018;
    d.sz = is_bark ? (0.09 + 0.08 * nextRand()) : (0.09 + 0.07 * nextRand());
    d.color_hex = is_bark ? 0x5c4028u : ((i % 2 == 0) ? 0x3f7a2du : 0x5ea33cu);
    d.active = true;
    debris_.push_back(d);
  }
}

void DestructibleWorld3D::spawnSparks(
    double x, double y, double z, double vx, double vy, double vz, int count) {
  for (int i = 0; i < count; ++i) {
    const double ang = 2.0 * kPiP * nextRand();
    const double spd = 2.2 + 6.2 * nextRand();
    DestructibleSpark3D sp{};
    sp.x = x; sp.y = y; sp.z = z;
    sp.vx = vx * 0.35 + std::cos(ang) * spd;
    sp.vy = std::abs(vy) * 0.25 + 1.4 + 3.8 * nextRand();
    sp.vz = vz * 0.35 + std::sin(ang) * spd;
    sp.age_s = 0.0;
    sp.max_age_s = 0.20 + 0.32 * nextRand();
    sp.active = true;
    if (sparks_.size() < 220u) {
      sparks_.push_back(sp);
    } else {
      for (auto& slot : sparks_) {
        if (!slot.active) { slot = sp; break; }
      }
    }
  }
}

void DestructibleWorld3D::wakeNearbyObjects(const std::vector<VehicleRigidState>& vehicles) {
  for (const auto& veh : vehicles) {
    const double rad = std::hypot(veh.half_l, veh.half_w) + wake_margin_m_;
    const int c0x = cellCoord(veh.x - rad, cell_size_m_);
    const int c1x = cellCoord(veh.x + rad, cell_size_m_);
    const int c0z = cellCoord(veh.z - rad, cell_size_m_);
    const int c1z = cellCoord(veh.z + rad, cell_size_m_);
    for (int cx = c0x; cx <= c1x; ++cx) {
      for (int cz = c0z; cz <= c1z; ++cz) {
        const auto it = spatial_grid_.find(CellKey{cx, cz});
        if (it == spatial_grid_.end()) continue;
        for (int oid : it->second) {
          auto& obj = objects_[static_cast<std::size_t>(oid)];
          if (obj.removed || obj.sleep_state == ObjectSleepState::AwakeSimulating) continue;
          if (veh.x + rad >= obj.min_x && veh.x - rad <= obj.max_x &&
              veh.z + rad >= obj.min_z && veh.z - rad <= obj.max_z) {
            obj.sleep_state = ObjectSleepState::AwakeSimulating;
            obj.rest_timer_s = 0.0;
            awake_object_ids_.push_back(oid);
          }
        }
      }
    }
  }
}

void DestructibleWorld3D::resolveVehicleContactsForObject(
    DestructibleObject3D& obj,
    double dt_s,
    const std::vector<VehicleRigidState>& vehicles,
    std::vector<VehicleImpactFeedback>& out_feedback,
    std::vector<DestructibleContactHit>& out_hits,
    std::vector<DestructibleAudioEvent>& out_audio) {
  for (std::size_t vi = 0; vi < vehicles.size(); ++vi) {
    const auto& veh = vehicles[vi];
    auto& fb = out_feedback[vi];
    const double fx = std::cos(veh.heading_rad);
    const double fz = std::sin(veh.heading_rad);
    const double rx = -fz;
    const double rz = fx;
    const double v_mag = std::hypot(veh.vx, veh.vz);

    double step_force_n = 0.0;
    for (int ni = obj.node_begin; ni < obj.node_end; ++ni) {
      auto& nd = nodes_[static_cast<std::size_t>(ni)];
      if (nd.inv_mass <= 0.0) continue;

      const double dx = nd.x - veh.x;
      const double dz = nd.z - veh.z;
      const double lx = dx * rx + dz * rz;
      const double ly = nd.y - veh.y;
      const double lz = -(dx * fx + dz * fz);

      const double r_pad = nd.is_heavy_column ? 0.145
                         : (obj.kind == DestructibleKind::WBeamGuardrail ? 0.11 : 0.055);
      if (ly < 0.14 || ly > veh.height + r_pad) continue;
      if (std::abs(lx) > veh.half_w + r_pad) continue;

      double z_front = -veh.half_l;
      double z_rear = veh.half_l;
      if (!veh.is_bus && ly > 0.88) {
        const double f_ws = std::clamp((ly - 0.88) / 0.68, 0.0, 1.0);
        z_front = -1.24 + f_ws * 0.82;
        z_rear = 1.88 - f_ws * 0.35;
      }
      if (lz < z_front - r_pad || lz > z_rear + r_pad) continue;

      const double pen_front = lz - (z_front - r_pad);
      const double pen_rear = (z_rear + r_pad) - lz;
      const double pen_left = lx - (-veh.half_w - r_pad);
      const double pen_right = (veh.half_w + r_pad) - lx;
      const double pen_top = (veh.is_bus ? (veh.height + r_pad)
                                         : ((lz < -1.20) ? (0.90 + r_pad) : (veh.height + r_pad))) - ly;

      double d_lx = 0.0, d_ly = 0.0, d_lz = 0.0;
      if (!veh.is_bus && ly > 0.78 && lz > -veh.half_l + 0.15 &&
          pen_top > 0.0 && pen_top < std::min({pen_front, pen_left, pen_right}) * 1.15) {
        d_ly = pen_top;
      } else if (pen_front <= pen_left && pen_front <= pen_right && pen_front <= pen_rear) {
        d_lz = -pen_front;
        if (!veh.is_bus && ly > 0.84) d_ly += pen_front * 0.42;
      } else if (pen_left <= pen_right && pen_left <= pen_rear) {
        d_lx = -pen_left;
      } else if (pen_right <= pen_rear) {
        d_lx = pen_right;
      } else {
        d_lz = pen_rear;
      }

      const double wdx = d_lx * rx - d_lz * fx;
      const double wdy = d_ly;
      const double wdz = d_lx * rz - d_lz * fz;
      const double pen_mag = std::hypot(wdx, std::hypot(wdy, wdz));
      if (pen_mag < 1e-6) continue;

      if (obj.kind == DestructibleKind::RoadsideTree) {
        // Mature 36 cm roadside tree trunk: stays upright with elastic timber whip, arrests vehicle with authentic Euro NCAP recoil!
        const double max_flex = 0.11;
        nd.x = std::clamp(nd.x + wdx * 0.15, nd.x0 - max_flex, nd.x0 + max_flex);
        nd.z = std::clamp(nd.z + wdz * 0.15, nd.z0 - max_flex, nd.z0 + max_flex);

        const double nx = wdx / pen_mag, ny = wdy / pen_mag, nz = wdz / pen_mag;
        const double eff_vx = veh.vx + fb.dvx;
        const double eff_vz = veh.vz + fb.dvz;
        const double rel_vx = nd.vx - eff_vx;
        const double rel_vz = nd.vz - eff_vz;
        const double vn = rel_vx * nx + rel_vz * nz;
        if (vn < 0.0) {
          // Arrest vehicle smoothly against solid tree trunk (e = 0.08 slight elastic bumper rebound, zero multi-substep double-impulse!)
          const double j_tree = -1.08 * vn * veh.mass_kg;
          fb.dvx -= (j_tree / veh.mass_kg) * nx;
          fb.dvz -= (j_tree / veh.mass_kg) * nz;
          fb.pitch_kick += std::min(0.45, (-vn) * 0.045);
          fb.hit_count += 1;
          const double f_inst = std::min(220000.0, j_tree / std::max(0.065, dt_s * 18.0));
          step_force_n += f_inst;
          nd.paint_scrape_01 = std::min(1.0, nd.paint_scrape_01 + 0.45);

          // Send elastic shock whip up the upper trunk nodes so the canopy visibly shudders and drops branches!
          for (int k = obj.node_begin + 1; k < obj.node_end; ++k) {
            auto& tn = nodes_[static_cast<std::size_t>(k)];
            const double h_frac = static_cast<double>(k - obj.node_begin) / 4.0;
            tn.vx += nx * std::min(2.8, (-vn) * 0.24 * h_frac);
            tn.vz += nz * std::min(2.8, (-vn) * 0.24 * h_frac);
          }

          if (!obj.ever_struck) {
            obj.ever_struck = true;
            obj.just_struck = true;
            newly_struck_ids_.push_back(obj.id);
            out_audio.push_back(DestructibleAudioEvent{
                AudioEventKind::WoodCrackBranchDrop, obj.id, nd.x, nd.y, nd.z,
                std::clamp(v_mag / 14.0, 0.35, 1.0)});
            stats_.total_audio_events += 1;
          }
          if (v_mag > 1.5 && out_hits.size() < 64u) {
            DestructibleContactHit hit{};
            hit.vehicle_id = veh.vehicle_id;
            hit.object_id = obj.id;
            hit.kind = obj.kind;
            hit.wx = nd.x; hit.wy = nd.y; hit.wz = nd.z;
            hit.nx = -nx; hit.ny = -ny; hit.nz = -nz;
            hit.local_x = lx;
            hit.local_y = std::clamp(ly, 0.32, 1.05);
            hit.local_z = std::clamp(lz, -veh.half_l, -veh.half_l + 0.45);
            hit.speed_m_s = -vn;
            hit.impulse_ns = j_tree;
            hit.dent_depth_m = std::clamp(v_mag * 0.016, 0.04, 0.24);
            hit.pole = true;
            hit.heavy_structure = true;
            out_hits.push_back(hit);
            stats_.total_jbeam_hits += 1;
          }
        }
        continue;
      }

      nd.x += wdx;
      nd.y += wdy;
      nd.z += wdz;

      const double nx = wdx / pen_mag, ny = wdy / pen_mag, nz = wdz / pen_mag;
      const double rel_vx = nd.vx - veh.vx;
      const double rel_vy = nd.vy;
      const double rel_vz = nd.vz - veh.vz;
      const double vn = rel_vx * nx + rel_vy * ny + rel_vz * nz;
      if (vn < 0.0) {
        const double j_imp = -1.12 * vn / nd.inv_mass;
        nd.vx += (j_imp * nd.inv_mass) * nx;
        nd.vy += (j_imp * nd.inv_mass) * ny;
        nd.vz += (j_imp * nd.inv_mass) * nz;

        const double max_nd_v = std::max(4.0, v_mag * 1.25 + 2.2);
        const double nd_spd = std::hypot(nd.vx, std::hypot(nd.vy, nd.vz));
        if (nd_spd > max_nd_v) {
          const double sc = max_nd_v / nd_spd;
          nd.vx *= sc; nd.vy *= sc; nd.vz *= sc;
        }
        nd.vy = std::min(nd.vy, 3.8);

        // Comfort-calibrated Newton's 3rd Law vehicle recoil:
        // Small StVO breakaway signs yield softly (smooth drive-through!), guardrails redirect laterally,
        // while DB703 canopy pillars arrest firmly!
        double recoil_k = 1.65;
        if (obj.kind == DestructibleKind::StvoRoadSign && obj.anchor == AnchorType::BreakawaySlipBase) {
          recoil_k = 0.55;
        } else if (obj.kind == DestructibleKind::WBeamGuardrail) {
          recoil_k = 4.20;  // Strong EN 1317 lateral redirection ribbon impulse!
        } else if (obj.kind == DestructibleKind::RoadsideTree) {
          recoil_k = 1.65;  // Rigid mature tree trunk delivers authentic Euro NCAP pole/tree arrest!
        } else if (nd.is_heavy_column) {
          recoil_k = 1.05;
        }

        const double rx_arm = nd.x - veh.x;
        const double rz_arm = nd.z - veh.z;
        fb.dvx -= (j_imp / veh.mass_kg) * nx * recoil_k;
        fb.dvz -= (j_imp / veh.mass_kg) * nz * recoil_k;
        const double torque_y = rz_arm * (-(j_imp * nx)) - rx_arm * (-(j_imp * nz));
        fb.d_omega_y += (torque_y / veh.iyaw_kgm2) * (obj.kind == DestructibleKind::WBeamGuardrail ? 2.4 : 0.95);
        fb.pitch_kick += (j_imp / veh.mass_kg) * (nd.is_heavy_column ? 0.08 : 0.05);
        fb.roll_kick += (lx / std::max(0.5, veh.half_w)) * (j_imp / veh.mass_kg) * 0.06;
        fb.hit_count += 1;

        const double f_inst = j_imp / std::max(1e-4, dt_s);
        step_force_n += f_inst;
        nd.paint_scrape_01 = std::min(1.0, nd.paint_scrape_01 + 0.35);

        if (!obj.ever_struck) {
          obj.ever_struck = true;
          obj.just_struck = true;
          newly_struck_ids_.push_back(obj.id);
          const AudioEventKind ak = (obj.kind == DestructibleKind::RoadsideTree)
                                        ? AudioEventKind::WoodCrackBranchDrop
                                        : ((obj.kind == DestructibleKind::WBeamGuardrail)
                                               ? AudioEventKind::GuardrailScrape
                                               : AudioEventKind::MetalClang);
          out_audio.push_back(DestructibleAudioEvent{ak, obj.id, nd.x, nd.y, nd.z,
                                                     std::clamp(v_mag / 18.0, 0.25, 1.0)});
          stats_.total_audio_events += 1;
        }

        // Emit DriveSim CollisionHit / JBeam localized dent record!
        if (v_mag > 2.0 && f_inst > 2800.0 && out_hits.size() < 64u) {
          DestructibleContactHit hit{};
          hit.vehicle_id = veh.vehicle_id;
          hit.object_id = obj.id;
          hit.kind = obj.kind;
          hit.wx = nd.x; hit.wy = nd.y; hit.wz = nd.z;
          hit.nx = -nx; hit.ny = -ny; hit.nz = -nz;  // Into vehicle
          hit.local_x = lx;
          hit.local_y = std::clamp(ly, 0.28, 1.15);
          hit.local_z = std::clamp(lz, -veh.half_l, -veh.half_l + 0.55);
          hit.speed_m_s = -vn;
          hit.impulse_ns = j_imp;
          hit.dent_depth_m = std::clamp(pen_mag * 1.15 + v_mag * 0.006, 0.015, 0.22);
          hit.pole = (obj.kind != DestructibleKind::WBeamGuardrail);
          hit.heavy_structure = nd.is_heavy_column;
          out_hits.push_back(hit);
          stats_.total_jbeam_hits += 1;
        }
        if (v_mag > 4.5 && nextRand() < 0.32) {
          spawnSparks(nd.x, nd.y, nd.z, veh.vx, 1.5, veh.vz, 3);
        }
      }
    }
    fb.peak_force_kn = std::max(fb.peak_force_kn, step_force_n * 1e-3);
  }
}

void DestructibleWorld3D::solveObjectConstraints(
    DestructibleObject3D& obj, double dt_s, std::vector<DestructibleAudioEvent>& out_audio) {
  const double fy_pa = obj.steel_grade_mpa * 1e6;
  const double base_mp = tubePlasticMomentNm(0.062, 0.0032, fy_pa);

  // 1. Anchor foundation constraints (Breakaway Slip-Base / Bolted 4xM12 / Cast-In Concrete / Soil-Driven)
  for (int bi = obj.beam_begin; bi < obj.beam_end; ++bi) {
    auto& seg = beams_[static_cast<std::size_t>(bi)];
    if (!seg.is_post || seg.broken) continue;
    auto& na = nodes_[static_cast<std::size_t>(seg.a)];
    auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
    if (!na.is_anchor) continue;

    const double dx = nb.x - na.x, dy = nb.y - na.y, dz = nb.z - na.z;
    const double horiz = std::hypot(dx, dz);
    const double lean_rad = std::atan2(horiz, std::max(0.02, dy));

    const double spall_ang = seg.is_heavy_column ? 0.055 : 0.090;
    if (obj.kind != DestructibleKind::RoadsideTree && lean_rad > spall_ang && na.concrete_spall_01 < 0.05) {
      na.concrete_spall_01 = 1.0;
      stats_.concrete_spalls += 1;
      spawnConcreteSpall(na.x, na.y, na.z, seg.is_heavy_column ? 14 : 6,
                         obj.anchor == AnchorType::BoltedFlange4xM12 || obj.anchor == AnchorType::BreakawaySlipBase);
      out_audio.push_back(DestructibleAudioEvent{AudioEventKind::ConcreteSpall, obj.id, na.x, na.y, na.z, 0.7});
      stats_.total_audio_events += 1;
    }

    if (!na.anchor_broken) {
      bool tear = false;
      if (obj.kind == DestructibleKind::RoadsideTree) {
        tear = false;  // Mature 36 cm live tree rootball stays firmly rooted in soil!
      } else if (seg.is_heavy_column) {
        tear = (obj.anchor == AnchorType::BoltedFlange4xM12 && lean_rad > 0.36) || (lean_rad > 0.85);
      } else if (obj.anchor == AnchorType::BreakawaySlipBase) {
        tear = (lean_rad > 0.085);  // Clean low-energy StVO breakaway!
      } else if (obj.anchor == AnchorType::BoltedFlange4xM12) {
        tear = (lean_rad > 0.14);
      } else if (obj.anchor == AnchorType::SoilDrivenPost) {
        tear = (lean_rad > 1.15);   // Highway guardrail Sigma-100 posts yield smoothly in soil!
      } else {
        // CastInConcrete sleeve: stays anchored in concrete, folds plastically at ground hinge!
        const double v_post = std::hypot(nb.vx, nb.vz);
        tear = (lean_rad > 1.25 && v_post > 8.5);
      }

      if (tear) {
        na.anchor_broken = true;
        na.inv_mass = seg.is_heavy_column ? (1.0 / 65.0) : (1.0 / 3.2);
        na.vy += seg.is_heavy_column ? 0.5 : 1.0;
        stats_.anchors_sheared += 1;
        spawnConcreteSpall(na.x, na.y, na.z, 8, true);
        spawnSparks(na.x, na.y + 0.04, na.z, nb.vx, 2.0, nb.vz, 8);
        out_audio.push_back(DestructibleAudioEvent{
            obj.anchor == AnchorType::BreakawaySlipBase ? AudioEventKind::SignBreakaway : AudioEventKind::WeldSnap,
            obj.id, na.x, na.y, na.z, 0.85});
        stats_.total_audio_events += 1;
      } else {
        na.x = na.x0; na.y = na.y0; na.z = na.z0;
        na.vx = na.vy = na.vz = 0.0;
        if (obj.kind == DestructibleKind::RoadsideTree) {
          // Critically-damped elastic live-timber cantilever: trunk shudders by 3-5 deg and springs cleanly back upright!
          for (int k = obj.node_begin + 1; k < obj.node_end; ++k) {
            auto& tn = nodes_[static_cast<std::size_t>(k)];
            const double max_sway = 0.09 + 0.065 * static_cast<double>(k - obj.node_begin);
            const double ex = tn.x - tn.x0;
            const double ez = tn.z - tn.z0;
            tn.vx += (-95.0 * ex - 10.5 * tn.vx) * dt_s;
            tn.vz += (-95.0 * ez - 10.5 * tn.vz) * dt_s;
            tn.x = std::clamp(tn.x, tn.x0 - max_sway, tn.x0 + max_sway);
            tn.z = std::clamp(tn.z, tn.z0 - max_sway, tn.z0 + max_sway);
            tn.y = tn.y0;
            tn.vy = 0.0;
          }
          continue;
        }
        if (horiz > 1e-4) {
          const double kink = std::clamp((lean_rad - 0.04) / 0.72, 0.0, 1.0);
          na.plastic_kink_01 = std::max(na.plastic_kink_01, kink);
          nb.plastic_kink_01 = std::max(nb.plastic_kink_01, kink);
          seg.ovalization_01 = std::max(seg.ovalization_01, kink * (seg.is_heavy_column ? 0.45 : 0.85));
          const double cap = seg.is_heavy_column
                                 ? (46000.0 * (obj.steel_grade_mpa / 235.0))
                                 : (obj.kind == DestructibleKind::WBeamGuardrail ? 6500.0 : base_mp * 1.42);
          const double m_base = lean_rad * (seg.is_heavy_column ? 145000.0 : 22000.0);
          const double m_res = std::min(m_base, cap * (1.0 - 0.48 * seg.ovalization_01));
          const double f_res = m_res / std::max(0.12, seg.rest_len_m);
          const double dv = std::min(horiz / std::max(1e-4, dt_s) * 0.45, f_res * nb.inv_mass * dt_s);
          nb.vx -= (dx / horiz) * dv;
          nb.vz -= (dz / horiz) * dv;
        }
      }
    }
  }

  // 2. Axial Steel Tube / W-Beam Ribbon XPBD Constraints + Plastic Yield + Weld Rupture
  for (int bi = obj.beam_begin; bi < obj.beam_end; ++bi) {
    auto& seg = beams_[static_cast<std::size_t>(bi)];
    if (seg.broken) continue;
    auto& na = nodes_[static_cast<std::size_t>(seg.a)];
    auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
    const double wsum = na.inv_mass + nb.inv_mass;
    if (wsum <= 0.0) continue;

    const double dx = nb.x - na.x, dy = nb.y - na.y, dz = nb.z - na.z;
    const double dist = std::hypot(dx, std::hypot(dy, dz));
    if (dist < 1e-6) continue;

    const double err = dist - seg.cur_rest_len_m;
    const double strain = err / std::max(0.05, seg.rest_len_m);
    seg.paint_scrape_01 = std::max({seg.paint_scrape_01, na.paint_scrape_01, nb.paint_scrape_01});

    const double tear_strain = seg.is_heavy_column ? 1.80
                             : (obj.kind == DestructibleKind::WBeamGuardrail ? 0.95
                                : (seg.is_weld_end ? 0.44 : 0.72));
    if (!seg.is_heavy_column && obj.kind != DestructibleKind::WBeamGuardrail &&
        (strain > tear_strain || (seg.is_weld_end && std::abs(strain) > 0.50))) {
      seg.broken = true;
      if (seg.is_weld_end) stats_.welds_broken += 1;
      spawnSparks(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y), 0.5 * (na.z + nb.z),
                  0.5 * (na.vx + nb.vx), 2.0, 0.5 * (na.vz + nb.vz), 10);
      out_audio.push_back(DestructibleAudioEvent{AudioEventKind::WeldSnap, obj.id, na.x, na.y, na.z, 0.8});
      stats_.total_audio_events += 1;
      continue;
    }

    if (std::abs(strain) > 0.018) {
      const double yshift = (strain > 0.0 ? (strain - 0.018) : (strain + 0.018)) * 0.14;
      seg.cur_rest_len_m = std::clamp(seg.cur_rest_len_m + yshift * seg.rest_len_m,
                                      seg.rest_len_m * 0.80, seg.rest_len_m * 1.18);
      seg.ovalization_01 = std::min(1.0, seg.ovalization_01 + std::abs(yshift) * 3.2);
    }

    const double stiff = (obj.kind == DestructibleKind::WBeamGuardrail) ? 0.92 : 0.86;
    const double corr = (err * stiff) / wsum;
    const double nx = dx / dist, ny = dy / dist, nz = dz / dist;
    na.x += corr * na.inv_mass * nx;
    na.y += corr * na.inv_mass * ny;
    na.z += corr * na.inv_mass * nz;
    nb.x -= corr * nb.inv_mass * nx;
    nb.y -= corr * nb.inv_mass * ny;
    nb.z -= corr * nb.inv_mass * nz;

    const double rvn = (nb.vx - na.vx) * nx + (nb.vy - na.vy) * ny + (nb.vz - na.vz) * nz;
    const double j_ax = (rvn * 0.35) / wsum;
    na.vx += j_ax * na.inv_mass * nx; na.vy += j_ax * na.inv_mass * ny; na.vz += j_ax * na.inv_mass * nz;
    nb.vx -= j_ax * nb.inv_mass * nx; nb.vy -= j_ax * nb.inv_mass * ny; nb.vz -= j_ax * nb.inv_mass * nz;
  }

  // 3. Elastoplastic 3-Node Bending Hinges & Welded T-Joints
  for (int hi = obj.hinge_begin; hi < obj.hinge_end; ++hi) {
    auto& h = hinges_[static_cast<std::size_t>(hi)];
    if (h.broken) continue;
    auto& n0 = nodes_[static_cast<std::size_t>(h.prev)];
    auto& n1 = nodes_[static_cast<std::size_t>(h.mid)];
    auto& n2 = nodes_[static_cast<std::size_t>(h.next)];

    const double v1x = n1.x - n0.x, v1y = n1.y - n0.y, v1z = n1.z - n0.z;
    const double v2x = n2.x - n1.x, v2y = n2.y - n1.y, v2z = n2.z - n1.z;
    const double l1 = std::hypot(v1x, std::hypot(v1y, v1z));
    const double l2 = std::hypot(v2x, std::hypot(v2y, v2z));
    if (l1 < 0.03 || l2 < 0.03) continue;

    const double u1x = v1x / l1, u1y = v1y / l1, u1z = v1z / l1;
    const double u2x = v2x / l2, u2y = v2y / l2, u2z = v2z / l2;
    const double cur_ang = std::acos(std::clamp(u1x * u2x + u1y * u2y + u1z * u2z, -1.0, 1.0));
    const double rest_ang = std::acos(std::clamp(h.rest_cos, -1.0, 1.0));
    const double d_ang = std::abs(cur_ang - rest_ang);

    if (d_ang > h.yield_angle_rad) {
      h.plastic_angle_rad = std::max(h.plastic_angle_rad, d_ang - h.yield_angle_rad);
      n1.plastic_kink_01 = std::max(n1.plastic_kink_01, std::clamp(h.plastic_angle_rad / 0.85, 0.0, 1.0));
      if (h.plastic_angle_rad > h.tear_angle_rad) {
        h.broken = true;
        if (h.is_weld_tjoint) {
          stats_.welds_broken += 1;
          for (int bi = obj.beam_begin; bi < obj.beam_end; ++bi) {
            auto& seg = beams_[static_cast<std::size_t>(bi)];
            if (!seg.broken && ((seg.a == h.mid && seg.b == h.next) || (seg.b == h.mid && seg.a == h.next))) {
              seg.broken = true;
              break;
            }
          }
          spawnSparks(n1.x, n1.y, n1.z, n1.vx, 2.2, n1.vz, 8);
        }
        continue;
      }
    }

    const double soften = 1.0 - 0.50 * n1.plastic_kink_01;
    const double eff_err = std::min(d_ang, h.yield_angle_rad * 1.8) * soften;
    if (eff_err < 1e-4) continue;

    double tx = 0.0, ty = 0.0, tz = 0.0;
    if (h.rest_cos > 0.5) {
      tx = u1x - u2x; ty = u1y - u2y; tz = u1z - u2z;
    } else {
      const double dot = u1x * u2x + u1y * u2y + u1z * u2z;
      tx = -dot * u1x; ty = -dot * u1y; tz = -dot * u1z;
    }
    const double tm = std::hypot(tx, std::hypot(ty, tz));
    if (tm < 1e-5) continue;
    tx /= tm; ty /= tm; tz /= tm;

    const double f_bend = (h.moment_capacity_nm * std::min(1.0, eff_err / h.yield_angle_rad)) / std::max(0.15, l2);
    const double dv = std::min(1.8, f_bend * n2.inv_mass * dt_s * 0.28);
    if (n2.inv_mass > 0.0) { n2.vx += tx * dv; n2.vy += ty * dv; n2.vz += tz * dv; }
    if (n1.inv_mass > 0.0) { n1.vx -= tx * dv * 0.5; n1.vy -= ty * dv * 0.5; n1.vz -= tz * dv * 0.5; }
  }
}

void DestructibleWorld3D::updateAttachmentsAndGlass(
    double dt_s,
    const std::vector<VehicleRigidState>& vehicles,
    std::vector<DestructibleAudioEvent>& out_audio) {
  for (auto& att : attachments_) {
    if (att.object_id < 0 || static_cast<std::size_t>(att.object_id) >= objects_.size()) continue;
    auto& obj = objects_[static_cast<std::size_t>(att.object_id)];
    if (obj.removed || obj.sleep_state != ObjectSleepState::AwakeSimulating) continue;

    if (att.is_canopy_roof && att.canopy_p0_top >= 0 && att.canopy_p1_top >= 0) {
      auto& p0 = nodes_[static_cast<std::size_t>(att.canopy_p0_top)];
      auto& p1 = nodes_[static_cast<std::size_t>(att.canopy_p1_top)];

      const double p0_horiz = std::hypot(p0.x - p0.x0, p0.z - p0.z0);
      if (p0_horiz > 0.08) {
        p0.vy -= std::min(20.0, 3.5 + p0_horiz * 10.5) * dt_s;
      }

      const double dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
      const double dist = std::hypot(dx, std::hypot(dy, dz));
      if (dist > 0.5) {
        const double err = dist - att.span_m;
        const double corr = err * 0.42;
        const double nx = dx / dist, ny = dy / dist, nz = dz / dist;
        p0.x += corr * 0.55 * nx; p0.y += corr * 0.55 * ny; p0.z += corr * 0.55 * nz;
        p1.x -= corr * 0.45 * nx; p1.y -= corr * 0.45 * ny; p1.z -= corr * 0.45 * nz;
      }

      if (p0.y > att.rest_top_y) { p0.y = att.rest_top_y; if (p0.vy > 0.0) p0.vy = 0.0; }
      if (p1.y > att.rest_top_y) { p1.y = att.rest_top_y; if (p1.vy > 0.0) p1.vy = 0.0; }

      // Heading-invariant zero-clip roof-on-vehicle-roof support contact (works at ANY road heading angle!):
      // Check full canopy roof footprint against vehicle oriented bounding footprint so the collapsing canopy
      // catches & slides cleanly ON TOP of a bus/car roof instead of ever slicing inside the cabin!
      const double roof_min_x = std::min(p0.x, p1.x) - 2.3;
      const double roof_max_x = std::max(p0.x, p1.x) + 1.8;
      const double roof_min_z = std::min(p0.z, p1.z) - 1.65;
      const double roof_max_z = std::max(p0.z, p1.z) + 1.65;
      double min_p0_y = obj.ground_y + 0.65;
      double min_p1_y = obj.ground_y + 1.20;
      for (const auto& veh : vehicles) {
        const double ch = std::abs(std::cos(veh.heading_rad));
        const double sh = std::abs(std::sin(veh.heading_rad));
        const double ext_x = veh.half_l * ch + veh.half_w * sh + 0.25;
        const double ext_z = veh.half_l * sh + veh.half_w * ch + 0.25;
        const bool overlaps_roof =
            (veh.x + ext_x >= roof_min_x && veh.x - ext_x <= roof_max_x) &&
            (veh.z + ext_z >= roof_min_z && veh.z - ext_z <= roof_max_z);
        if (overlaps_roof) {
          const double roof_clear_y = std::min(att.rest_top_y - 0.05, veh.y + veh.height + 0.20);
          min_p0_y = std::max(min_p0_y, roof_clear_y);
          min_p1_y = std::max(min_p1_y, roof_clear_y);
        }
      }
      if (p0.y < min_p0_y) { p0.y = min_p0_y; if (p0.vy < 0.0) p0.vy = -p0.vy * 0.10; }
      if (p1.y < min_p1_y) { p1.y = min_p1_y; if (p1.vy < 0.0) p1.vy = 0.0; }

      att.x = 0.5 * (p0.x + p1.x);
      att.y = 0.5 * (p0.y + p1.y) + 0.08;
      att.z = 0.5 * (p0.z + p1.z);
      const double sp_x = std::max(1.0, std::hypot(p1.x - p0.x, p1.z - p0.z));
      att.roll_rad = std::clamp(std::atan2(p1.y - p0.y, sp_x), -0.68, 0.68);
      att.yaw_rad = std::atan2(-(p1.z - p0.z), p1.x - p0.x);
      att.pitch_rad = std::clamp(0.06 + (p0.z - p0.z0) * 0.14, -0.42, 0.48);
      obj.roof_sag_m = std::max(0.0, att.rest_top_y - p0.y);

      if (att.has_glass_pane && !att.glass_shattered && (p0_horiz > 0.22 || obj.roof_sag_m > 0.08)) {
        att.glass_shattered = true;
        stats_.glass_panels_shattered += 1;
        const double vx = vehicles.empty() ? 0.0 : vehicles[0].vx;
        const double vz = vehicles.empty() ? 0.0 : vehicles[0].vz;
        spawnGlassShards(att.glass_cx, att.glass_cy, att.glass_cz, att.glass_w, att.glass_h, vx, vz, 44);
        out_audio.push_back(DestructibleAudioEvent{AudioEventKind::GlassShatter, obj.id,
                                                   att.glass_cx, att.glass_cy, att.glass_cz, 1.0});
        out_audio.push_back(DestructibleAudioEvent{AudioEventKind::CanopyCollapse, obj.id,
                                                   p0.x, p0.y, p0.z, 0.95});
        stats_.total_audio_events += 2;
      }
    } else if (att.node_top >= 0 && att.node_prev >= 0) {
      const auto& st = nodes_[static_cast<std::size_t>(att.node_top)];
      const auto& sp = nodes_[static_cast<std::size_t>(att.node_prev)];
      att.x = st.x; att.y = st.y; att.z = st.z;
      const double dx = st.x - sp.x, dy = st.y - sp.y, dz = st.z - sp.z;
      const double ln = std::hypot(dx, std::hypot(dy, dz));
      if (ln > 1e-4) {
        att.dir_x = dx / ln; att.dir_y = dy / ln; att.dir_z = dz / ln;
      }
      // Impact shockwave travels up tree trunk -> shakes loose 4-5 leafy branches + bark & leaves!
      if (att.style == SignPlateStyle::TreeCanopyCrown && att.branches_remaining > 0) {
        const double top_disp = std::hypot(st.x - st.x0, st.z - st.z0);
        if (obj.ever_struck || top_disp > 0.08) {
          const int drop_n = att.branches_remaining;
          att.branches_remaining = 0;
          const double vx = vehicles.empty() ? 0.0 : vehicles[0].vx;
          const double vz = vehicles.empty() ? 0.0 : vehicles[0].vz;
          spawnTreeBranchesAndLeaves(att.x, att.y, att.z, att.crown_radius_m, vx, vz, drop_n, 26);
          out_audio.push_back(DestructibleAudioEvent{
              AudioEventKind::WoodCrackBranchDrop, obj.id, att.x, att.y, att.z, 0.92});
          stats_.total_audio_events += 1;
        }
      }
    }
  }
}

void DestructibleWorld3D::updateDebrisAndSparks(double dt_s, const std::vector<VehicleRigidState>& vehicles) {
  // 1. Update tumbling 3D leafy branches with strict zero-clip bouncing on vehicle hood/roof & asphalt!
  for (auto& br : branches_) {
    if (!br.active) continue;
    const double spd = std::hypot(br.vx, std::hypot(br.vy, br.vz));
    const double damp = 1.0 / (1.0 + 0.55 * spd * dt_s);  // Leafy aerodynamic drag
    br.vx *= damp;
    br.vy = br.vy * damp - kGravityP * dt_s;
    br.vz *= damp;
    br.x += br.vx * dt_s;
    br.y += br.vy * dt_s;
    br.z += br.vz * dt_s;
    br.rx += br.wx * dt_s;
    br.ry += br.wy * dt_s;
    br.rz += br.wz * dt_s;

    // Bounce/rest cleanly on top of vehicle hood/roof (zero clipping through car cabin!)
    for (const auto& veh : vehicles) {
      const double ch = std::cos(veh.heading_rad), sh = std::sin(veh.heading_rad);
      const double rx_v = -sh, rz_v = ch;
      const double dx = br.x - veh.x, dz = br.z - veh.z;
      const double lx = dx * rx_v + dz * rz_v;
      const double lz = -(dx * ch + dz * sh);
      if (std::abs(lx) < veh.half_w + 0.12 && std::abs(lz) < veh.half_l + 0.12) {
        const double t_ws = std::clamp((-lz - 0.35) / 0.80, 0.0, 1.0);
        const double car_top = veh.height * (1.0 - t_ws) + 0.96 * t_ws;
        const double surf_y = veh.y + (veh.is_bus ? veh.height : car_top) + br.radius_m * 1.4;
        if (br.y < surf_y && br.y > veh.y + 0.45) {
          br.y = surf_y;
          if (br.vy < 0.0) br.vy = -br.vy * 0.28;
          br.vx = br.vx * 0.58 + veh.vx * 0.22;
          br.vz = br.vz * 0.58 + veh.vz * 0.22;
          br.wx *= 0.62; br.wy *= 0.62; br.wz *= 0.62;
        }
      }
    }

    const double gy = default_ground_y_ + br.radius_m * 1.4;
    if (br.y < gy) {
      br.y = gy;
      if (br.vy < 0.0) br.vy = -br.vy * 0.24;
      br.vx *= 0.60; br.vz *= 0.60;
      br.wx *= 0.55; br.wy *= 0.55; br.wz *= 0.55;
    }
  }

  for (auto& d : debris_) {
    if (!d.active) continue;
    const double spd = std::hypot(d.vx, std::hypot(d.vy, d.vz));
    const double drag_k = (d.kind == 4) ? 2.8 : 0.16;  // Fluttering leaves drift gently!
    const double g_eff = (d.kind == 4) ? (kGravityP * 0.35) : kGravityP;
    const double damp = 1.0 / (1.0 + drag_k * spd * dt_s);
    d.vx *= damp; d.vy = d.vy * damp - g_eff * dt_s; d.vz *= damp;
    d.x += d.vx * dt_s; d.y += d.vy * dt_s; d.z += d.vz * dt_s;
    d.rx += d.wx * dt_s; d.ry += d.wy * dt_s; d.rz += d.wz * dt_s;
    const double gy = default_ground_y_ + 0.5 * d.sy;
    if (d.y < gy) {
      d.y = gy; d.vy = std::abs(d.vy) * 0.24;
      d.vx *= 0.62; d.vz *= 0.62;
      d.wx *= 0.65; d.wy *= 0.65; d.wz *= 0.65;
    }
  }
  for (auto& sp : sparks_) {
    if (!sp.active) continue;
    sp.age_s += dt_s;
    if (sp.age_s >= sp.max_age_s) { sp.active = false; continue; }
    const double spd = std::hypot(sp.vx, std::hypot(sp.vy, sp.vz));
    const double damp = 1.0 / (1.0 + 1.8 * spd * dt_s);
    sp.vx *= damp; sp.vy = sp.vy * damp - kGravityP * dt_s; sp.vz *= damp;
    sp.x += sp.vx * dt_s; sp.y += sp.vy * dt_s; sp.z += sp.vz * dt_s;
    if (sp.y < default_ground_y_ + 0.01) {
      sp.y = default_ground_y_ + 0.01; sp.vy = std::abs(sp.vy) * 0.45;
      sp.vx *= 0.72; sp.vz *= 0.72;
    }
  }
}

void DestructibleWorld3D::substepAwakeObjects(
    double dt_s,
    const std::vector<VehicleRigidState>& vehicles,
    std::vector<VehicleImpactFeedback>& out_feedback,
    std::vector<DestructibleContactHit>& out_hits,
    std::vector<DestructibleAudioEvent>& out_audio) {
  const double node_damp = std::exp(-1.9 * dt_s);
  for (int oid : awake_object_ids_) {
    auto& obj = objects_[static_cast<std::size_t>(oid)];
    if (obj.removed || obj.sleep_state != ObjectSleepState::AwakeSimulating) continue;

    for (int ni = obj.node_begin; ni < obj.node_end; ++ni) {
      auto& nd = nodes_[static_cast<std::size_t>(ni)];
      if (nd.inv_mass <= 0.0) continue;
      nd.vx *= node_damp;
      nd.vy = nd.vy * node_damp - kGravityP * dt_s;
      nd.vz *= node_damp;
      nd.x += nd.vx * dt_s;
      nd.y += nd.vy * dt_s;
      nd.z += nd.vz * dt_s;
    }

    for (int it = 0; it < 4; ++it) {
      solveObjectConstraints(obj, dt_s / 4.0, out_audio);
      resolveVehicleContactsForObject(obj, dt_s, vehicles, out_feedback, out_hits, out_audio);
      for (int ni = obj.node_begin; ni < obj.node_end; ++ni) {
        auto& nd = nodes_[static_cast<std::size_t>(ni)];
        if (nd.inv_mass <= 0.0) continue;
        const double gy = obj.ground_y + 0.032;
        if (nd.y < gy) {
          nd.y = gy;
          if (nd.vy < 0.0) nd.vy = -nd.vy * 0.20;
          nd.vx *= 0.85; nd.vz *= 0.85;
        }
      }
    }
  }
  updateAttachmentsAndGlass(dt_s, vehicles, out_audio);
  updateDebrisAndSparks(dt_s, vehicles);
}

void DestructibleWorld3D::step(
    double dt_s,
    const std::vector<VehicleRigidState>& vehicles,
    std::vector<VehicleImpactFeedback>& out_feedback,
    std::vector<DestructibleContactHit>& out_hits,
    std::vector<DestructibleAudioEvent>& out_audio) {
  const auto t0 = std::chrono::steady_clock::now();
  out_feedback.assign(vehicles.size(), VehicleImpactFeedback{});
  for (std::size_t i = 0; i < vehicles.size(); ++i) out_feedback[i].vehicle_id = vehicles[i].vehicle_id;
  out_hits.clear();
  out_audio.clear();
  for (int oid : newly_struck_ids_) {
    if (oid >= 0 && static_cast<std::size_t>(oid) < objects_.size()) {
      objects_[static_cast<std::size_t>(oid)].just_struck = false;
    }
  }
  newly_struck_ids_.clear();

  wakeNearbyObjects(vehicles);

  const double clamped = std::clamp(dt_s, 0.0, 0.035);
  if (clamped > 0.0 && (!awake_object_ids_.empty() || !debris_.empty() || !branches_.empty() || !sparks_.empty())) {
    const int n_sub = std::max(1, static_cast<int>(std::ceil(clamped / 0.0014)));
    const double sub_dt = clamped / static_cast<double>(n_sub);
    for (int i = 0; i < n_sub; ++i) {
      substepAwakeObjects(sub_dt, vehicles, out_feedback, out_hits, out_audio);
    }

    // Auto-Sleep state machine: put settled objects cleanly back to 0.00 ms CPU sleep!
    std::vector<int> still_awake;
    still_awake.reserve(awake_object_ids_.size());
    for (int oid : awake_object_ids_) {
      auto& obj = objects_[static_cast<std::size_t>(oid)];
      if (obj.removed) continue;
      double max_v = 0.0;
      double max_bend = 0.0;
      for (int ni = obj.node_begin; ni < obj.node_end; ++ni) {
        const auto& n = nodes_[static_cast<std::size_t>(ni)];
        max_v = std::max(max_v, std::hypot(n.vx, std::hypot(n.vy, n.vz)));
      }
      for (int bi = obj.beam_begin; bi < obj.beam_end; ++bi) {
        const auto& seg = beams_[static_cast<std::size_t>(bi)];
        if (!seg.is_post) continue;
        const auto& na = nodes_[static_cast<std::size_t>(seg.a)];
        const auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
        const double lean = std::atan2(std::hypot(nb.x - na.x, nb.z - na.z), std::max(0.02, nb.y - na.y));
        max_bend = std::max(max_bend, lean * (180.0 / kPiP));
      }
      obj.max_bend_deg = std::max(obj.max_bend_deg, max_bend);
      if (obj.max_bend_deg > 7.5 || obj.roof_sag_m > 0.08) obj.broken_or_bent = true;

      bool veh_near = false;
      for (const auto& veh : vehicles) {
        const double rad = std::hypot(veh.half_l, veh.half_w) + wake_margin_m_;
        if (veh.x + rad >= obj.min_x && veh.x - rad <= obj.max_x &&
            veh.z + rad >= obj.min_z && veh.z - rad <= obj.max_z) {
          veh_near = true;
          break;
        }
      }
      if (!veh_near && max_v < 0.06) {
        obj.rest_timer_s += clamped;
      } else {
        obj.rest_timer_s = 0.0;
      }
      if (obj.rest_timer_s > 0.85) {
        obj.sleep_state = obj.broken_or_bent ? ObjectSleepState::SleepingDamaged : ObjectSleepState::SleepingIntact;
      } else {
        still_awake.push_back(oid);
      }
    }
    awake_object_ids_ = std::move(still_awake);
  }

  refreshStats();
  const auto t1 = std::chrono::steady_clock::now();
  stats_.last_step_cpu_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
}

void DestructibleWorld3D::refreshStats() {
  stats_.objects_total = 0;
  stats_.objects_sleeping_intact = 0;
  stats_.objects_awake = 0;
  stats_.objects_sleeping_damaged = 0;
  stats_.signs_ampels_broken = 0;
  stats_.railings_guardrails_bent = 0;
  stats_.canopies_damaged = 0;
  stats_.trees_struck = 0;
  stats_.max_pillar_bend_deg = 0.0;
  stats_.max_canopy_sag_m = 0.0;
  stats_.max_tube_kink_deg = 0.0;

  for (const auto& obj : objects_) {
    if (obj.removed) continue;
    stats_.objects_total += 1;
    if (obj.sleep_state == ObjectSleepState::SleepingIntact) stats_.objects_sleeping_intact += 1;
    else if (obj.sleep_state == ObjectSleepState::AwakeSimulating) stats_.objects_awake += 1;
    else stats_.objects_sleeping_damaged += 1;

    stats_.max_tube_kink_deg = std::max(stats_.max_tube_kink_deg, obj.max_bend_deg);
    if (obj.kind == DestructibleKind::ZobCanopyShelter) {
      stats_.max_pillar_bend_deg = std::max(stats_.max_pillar_bend_deg, obj.max_bend_deg);
      stats_.max_canopy_sag_m = std::max(stats_.max_canopy_sag_m, obj.roof_sag_m);
      if (obj.broken_or_bent) stats_.canopies_damaged += 1;
    } else if (obj.kind == DestructibleKind::StvoRoadSign ||
               obj.kind == DestructibleKind::TrafficLightAmpel ||
               obj.kind == DestructibleKind::StreetLampLaterne ||
               obj.kind == DestructibleKind::SteelBollard) {
      if (obj.broken_or_bent) stats_.signs_ampels_broken += 1;
    } else if (obj.kind == DestructibleKind::ZobUmlaufsperre ||
               obj.kind == DestructibleKind::WBeamGuardrail ||
               obj.kind == DestructibleKind::BikeRackHoop) {
      if (obj.broken_or_bent) stats_.railings_guardrails_bent += 1;
    } else if (obj.kind == DestructibleKind::RoadsideTree) {
      if (obj.ever_struck) stats_.trees_struck += 1;
    }
  }
}

// =================================================================================================
// Baunatal Proving Street 3D Demo Harness (Scene 99 / Tab #55)
// =================================================================================================
ProvingStreetScenario parseProvingStreetScenario(std::string_view name) noexcept {
  if (name == "guardrail_redirect" || name == "wbeam" || name == "guardrail") {
    return ProvingStreetScenario::WBeamGuardrailRedirect;
  }
  if (name == "bus_full_boulevard" || name == "citaro_boulevard" || name == "bus") {
    return ProvingStreetScenario::CitaroFullBoulevard;
  }
  if (name == "streaming_sleep_benchmark" || name == "sleep" || name == "benchmark") {
    return ProvingStreetScenario::OpenWorldSleepBenchmark;
  }
  if (name == "tree_branch_drop" || name == "tree" || name == "tree_impact") {
    return ProvingStreetScenario::TreeImpactBranchDrop;
  }
  return ProvingStreetScenario::ComfortSignGauntlet;
}

BaunatalProvingStreet3DSolver::BaunatalProvingStreet3DSolver(const ProvingStreetConfig& cfg) {
  configure(cfg);
}

void BaunatalProvingStreet3DSolver::configure(const ProvingStreetConfig& cfg) {
  cfg_ = cfg;
  cfg_.speed_kmh = std::clamp(cfg_.speed_kmh, 12.0, 115.0);
  cfg_.steel_grade_mpa = std::clamp(cfg_.steel_grade_mpa, 180.0, 460.0);
  cfg_.vehicle_kind = std::clamp(cfg_.vehicle_kind, 0, 2);
  armIntact();
}

void BaunatalProvingStreet3DSolver::buildBaunatalStreet() {
  world_.clear();
  world_.setDefaultGroundY(0.0);
  world_.setSteelGradeMpa(cfg_.steel_grade_mpa);
  world_.setWakeMarginM(1.65);

  const AnchorType sign_anc = cfg_.breakaway_signs ? AnchorType::BreakawaySlipBase : AnchorType::CastInConcrete;

  // --- TILE 0: West Approach Boulevard (x in [-24 .. -4]) ---
  // Left verge: DIN EN 1317 Highway W-Beam Schutzplanke Guardrail (20 m long, 11 Sigma-100 posts!)
  world_.addWBeamGuardrail("tile_0", -22.0, -3.35, -2.0, -3.35, 0.0, 2.0);
  // Right sidewalk curb (z = +2.85): StVO Signs + Bollards + Streetlamp!
  world_.addStvoRoadSign("tile_0", -14.5, 0.0, +2.35, -kPiP * 0.5, SignPlateStyle::SpeedCircle274, sign_anc);
  if (cfg_.scenario != ProvingStreetScenario::TreeImpactBranchDrop) {
    world_.addSteelBollard("tile_0", -11.5, 0.0, +2.35, sign_anc);
    world_.addStvoRoadSign("tile_0", -8.5, 0.0, +2.35, -kPiP * 0.5, SignPlateStyle::YieldTriangle205, sign_anc);
  }
  world_.addSteelBollard("tile_0", -6.0, 0.0, +2.35, sign_anc);
  world_.addStreetLampLaterne("tile_0", -16.0, 0.0, -4.30, 0.0, AnchorType::BoltedFlange4xM12);

  // --- TILE 1: Central ZOB Baunatal Intersection & Shelter (x in [-4 .. +22]) ---
  // Working 3-aspect StVO Traffic Light Ampel right at the crosswalk corner!
  world_.addTrafficLightAmpel("tile_1", -2.5, 0.0, +2.35, -kPiP * 0.5, AnchorType::BoltedFlange4xM12);
  // Authentic ZOB Baunatal Red/White Umlaufsperre Railing Chicane right alongside bus bay!
  world_.addZobUmlaufsperreRun("tile_1", +1.5, +2.30, +5.8, +2.30, 0.0, AnchorType::CastInConcrete);
  world_.addZobUmlaufsperreRun("tile_1", +5.8, +2.30, +5.8, +3.50, 0.0, AnchorType::CastInConcrete);
  // 3 galvanized Fahrradstaender bike hoops
  for (int b = 0; b < 3; ++b) {
    world_.addBikeRackHoop("tile_1", 7.2 + b * 0.85, 0.0, +3.45, kPiP * 0.5);
  }
  // Royal-blue ZOB crossing sign + Full ZOB DB703 Steel Canopy Shelter with ESG Glass & (H) Sign!
  world_.addStvoRoadSign("tile_1", +10.2, 0.0, +2.35, -kPiP * 0.5, SignPlateStyle::CrossingBlue350, sign_anc);
  world_.addZobCanopyShelter("tile_1", +12.5, +2.55, +18.0, +2.55, 0.0, AnchorType::CastInConcrete);
  // Opposite side background props (stay SLEEPING at 0.00 ms CPU unless approached!)
  world_.addWBeamGuardrail("tile_1", +2.0, -3.35, +18.0, -3.35, 0.0, 2.0);
  world_.addStreetLampLaterne("tile_1", +4.0, 0.0, -4.30, 0.0);
  world_.addStreetLampLaterne("tile_1", +16.0, 0.0, -4.30, 0.0);

  // Mature European Deciduous Roadside Trees lining Baunatal Boulevard (sleep at 0 ms until struck -> drop branches!)
  world_.addRoadsideTree("tile_0", -18.5, 0.0, -5.6, 0.40, 5.6);
  world_.addRoadsideTree("tile_0", -6.5, 0.0, -5.6, 0.38, 5.4);
  world_.addRoadsideTree("tile_1", +8.0, 0.0, -5.6, 0.42, 5.8);
  world_.addRoadsideTree("tile_1", +21.0, 0.0, +5.4, 0.38, 5.4);
  world_.addRoadsideTree("tile_0", -12.0, 0.0, +5.5, 0.40, 5.5);
  if (cfg_.scenario == ProvingStreetScenario::TreeImpactBranchDrop) {
    // Dedicated roadside maple/linden right on the verge for Euro NCAP Tree Impact + Falling Branches!
    world_.addRoadsideTree("tile_0", -7.2, 0.0, +2.35, 0.36, 5.4);
  }

  // --- TILE 2 & TILE 3: East Distant Boulevard + Open-World Sleep/Wake Streaming Props ---
  // Demonstrates automatic GLB descriptor classification + 0.00 ms CPU spatial sleep!
  GlbPropDescriptor glb_sign{};
  glb_sign.tile_key = "tile_2";
  glb_sign.cx = 23.0; glb_sign.cz = +2.35;
  glb_sign.size_x = 0.25; glb_sign.size_y = 2.20; glb_sign.size_z = 0.25;
  glb_sign.yaw_rad = -kPiP * 0.5;
  world_.addFromGlbDescriptor(glb_sign);

  world_.addStvoRoadSign("tile_2", 26.5, 0.0, -4.2, kPiP * 0.5, SignPlateStyle::SpeedCircle274, sign_anc);
  world_.addTrafficLightAmpel("tile_2", 29.0, 0.0, +3.8, -kPiP * 0.5);
  world_.addStreetLampLaterne("tile_2", 28.0, 0.0, -4.3, 0.0);

  // Populate extra distant boulevard blocks in OpenWorldSleepBenchmark (total ~100 streamable objects!)
  const int extra_count = (cfg_.scenario == ProvingStreetScenario::OpenWorldSleepBenchmark) ? 80 : 18;
  for (int i = 0; i < extra_count; ++i) {
    const std::string tk = (i % 2 == 0) ? "tile_2" : "tile_3";
    const double bx = -20.0 + (i % 20) * 3.1;
    const double side_z = (i / 20 == 0) ? -6.8 : ((i / 20 == 1) ? +7.6 : ((i / 20 == 2) ? -10.5 : +11.2));
    if (i % 4 == 0) {
      world_.addSteelBollard(tk, bx, 0.0, side_z, AnchorType::BreakawaySlipBase);
    } else if (i % 4 == 1) {
      world_.addStvoRoadSign(tk, bx, 0.0, side_z, 0.0, SignPlateStyle::YieldTriangle205, sign_anc);
    } else if (i % 4 == 2) {
      world_.addBikeRackHoop(tk, bx, 0.0, side_z, 0.0);
    } else {
      world_.addStreetLampLaterne(tk, bx, 0.0, side_z, 0.0);
    }
  }
}

void BaunatalProvingStreet3DSolver::armIntact() {
  time_s_ = 0.0;
  veh_omega_y_ = veh_vpitch_ = veh_vroll_ = veh_vheave_ = 0.0;
  dents_.clear();
  last_audio_.clear();

  buildBaunatalStreet();

  double hw = 0.94, hl = 2.35, vh = 1.62;
  if (cfg_.vehicle_kind == 1) {
    veh_mass_kg_ = 12200.0; veh_iyaw_ = 148000.0;
    hw = 1.28; hl = 6.08; vh = 3.06;
  } else if (cfg_.vehicle_kind == 2) {
    veh_mass_kg_ = 1280.0; veh_iyaw_ = 2150.0;
    hw = 0.92; hl = 2.20; vh = 1.60;
  } else {
    veh_mass_kg_ = 1550.0; veh_iyaw_ = 2850.0;
  }

  summary_ = {};
  summary_.veh_half_w = hw;
  summary_.veh_half_l = hl;
  summary_.veh_height = vh;
  summary_.initial_speed_kmh = cfg_.speed_kmh;
  summary_.veh_speed_kmh = cfg_.speed_kmh;

  const double v_ms = cfg_.speed_kmh / 3.6;
  if (cfg_.scenario == ProvingStreetScenario::WBeamGuardrailRedirect) {
    // Approach EN 1317 W-beam guardrail at 20 deg oblique glancing angle (redirect back to road!)
    summary_.veh_heading_rad = -0.34;  // Drives toward +X and -Z (into z = -3.35 guardrail!)
    summary_.veh_x = -21.5;
    summary_.veh_z = -0.65;
  } else if (cfg_.scenario == ProvingStreetScenario::CitaroFullBoulevard) {
    // Full-street destruction sweep: signs -> Ampel -> ZOB chicane -> DB703 canopy pillar & ESG glass!
    summary_.veh_heading_rad = 0.02;
    summary_.veh_x = -15.5;
    summary_.veh_z = +2.30;
  } else if (cfg_.scenario == ProvingStreetScenario::OpenWorldSleepBenchmark) {
    // Drives right along the curbside sign/bollard row while 80+ distant tile props sleep at 0.00 ms!
    summary_.veh_heading_rad = 0.0;
    summary_.veh_x = -19.5;
    summary_.veh_z = +2.25;
  } else if (cfg_.scenario == ProvingStreetScenario::TreeImpactBranchDrop) {
    // Euro NCAP roadside tree crash: Passat 3BG drives straight into mature verge maple -> trunk whip + 5 falling branches + PVB windshield spiderweb!
    summary_.veh_heading_rad = 0.0;
    summary_.veh_x = -13.2;
    summary_.veh_z = +2.35;
  } else {
    // Comfort Sign Gauntlet: Passat 3BG drives cleanly through Speed sign, Bollard, Yield sign & Ampel!
    summary_.veh_heading_rad = 0.0;
    summary_.veh_x = -19.5;
    summary_.veh_z = +2.30;
  }
  initial_heading_rad_ = summary_.veh_heading_rad;
  summary_.veh_y = 0.0;
  summary_.veh_vx = std::cos(summary_.veh_heading_rad) * v_ms;
  summary_.veh_vz = std::sin(summary_.veh_heading_rad) * v_ms;
  summary_.world_stats = world_.stats();
  summary_.outcome = "ARMED";
}

void BaunatalProvingStreet3DSolver::launch() {
  if (summary_.impacted || time_s_ > 0.1) armIntact();
  summary_.launched = true;
  summary_.outcome = "DRIVING PROVING STREET";
}

void BaunatalProvingStreet3DSolver::addDent(double lx, double ly, double lz, double depth_m) {
  const double d_c = std::clamp(depth_m, 0.006, 0.24);
  for (auto& d : dents_) {
    if (std::hypot(d.local_x - lx, d.local_z - lz) < 0.28) {
      d.depth_m = std::min(0.24, std::max(d.depth_m, d_c));
      summary_.max_veh_dent_mm = std::max(summary_.max_veh_dent_mm, d.depth_m * 1e3);
      return;
    }
  }
  if (dents_.size() < 12u) {
    dents_.push_back(ProvingStreetDent{lx, ly, lz, 0.36, d_c});
    summary_.max_veh_dent_mm = std::max(summary_.max_veh_dent_mm, d_c * 1e3);
  }
}

ProvingStreetSummary BaunatalProvingStreet3DSolver::step(double dt_s) {
  const double clamped = std::clamp(dt_s, 0.0, 0.035);
  if (summary_.launched && clamped > 0.0) {
    time_s_ += clamped;

    // Advance vehicle motion (gentle throttle preservation in comfort/boulevard run; coasting after heavy canopy hit)
    const double v_mag = std::hypot(summary_.veh_vx, summary_.veh_vz);
    if (v_mag > 0.05) {
      const bool heavy_hit = (world_.stats().canopies_damaged > 0 || world_.stats().trees_struck > 0);
      const double decel = heavy_hit ? 5.6 : 0.22;
      const double nv = std::max(0.0, v_mag - decel * clamped);
      summary_.veh_vx *= (nv / v_mag);
      summary_.veh_vz *= (nv / v_mag);
    }
    summary_.veh_x += summary_.veh_vx * clamped;
    summary_.veh_z += summary_.veh_vz * clamped;
    summary_.veh_heading_rad += veh_omega_y_ * clamped;
    veh_omega_y_ *= std::exp(-3.2 * clamped);

    // Align velocity gently with car tire slip heading so guardrail redirect curves smoothly back into lane!
    const double cur_v = std::hypot(summary_.veh_vx, summary_.veh_vz);
    if (cur_v > 0.5) {
      const double fx = std::cos(summary_.veh_heading_rad);
      const double fz = std::sin(summary_.veh_heading_rad);
      const double v_fwd = summary_.veh_vx * fx + summary_.veh_vz * fz;
      const double v_lat = -summary_.veh_vx * fz + summary_.veh_vz * fx;
      const double damp_lat = v_lat * std::exp(-5.5 * clamped);
      summary_.veh_vx = v_fwd * fx - damp_lat * fz;
      summary_.veh_vz = v_fwd * fz + damp_lat * fx;
    }

    VehicleRigidState vs{};
    vs.vehicle_id = 0;
    vs.x = summary_.veh_x; vs.y = summary_.veh_y; vs.z = summary_.veh_z;
    vs.vx = summary_.veh_vx; vs.vz = summary_.veh_vz;
    vs.heading_rad = summary_.veh_heading_rad;
    vs.omega_y = veh_omega_y_;
    vs.mass_kg = veh_mass_kg_;
    vs.iyaw_kgm2 = veh_iyaw_;
    vs.half_w = summary_.veh_half_w;
    vs.half_l = summary_.veh_half_l;
    vs.height = summary_.veh_height;
    vs.is_bus = (cfg_.vehicle_kind == 1);

    std::vector<VehicleRigidState> vehs = {vs};
    std::vector<VehicleImpactFeedback> fbs;
    std::vector<DestructibleContactHit> hits;
    std::vector<DestructibleAudioEvent> audio;
    world_.step(clamped, vehs, fbs, hits, audio);

    if (!fbs.empty()) {
      const auto& fb = fbs[0];
      summary_.veh_vx += fb.dvx;
      summary_.veh_vz += fb.dvz;
      veh_omega_y_ += fb.d_omega_y;
      veh_vpitch_ += fb.pitch_kick;
      veh_vroll_ += fb.roll_kick;
      summary_.peak_impact_kn = std::max(summary_.peak_impact_kn, fb.peak_force_kn);
      if (fb.hit_count > 0) summary_.impacted = true;
    }
    for (const auto& h : hits) {
      addDent(h.local_x, h.local_y, h.local_z, h.dent_depth_m);
    }
    // Realistic DriveSim 3.2.0 Vehicle Glass Cascade:
    // High-energy frontal crush or tree/pillar shock cracks PVB laminated windshield (retained spiderweb),
    // while severe chassis twist (>260 kN at >=58 km/h or canopy roof crush) shatters tempered ESG side glass!
    if (summary_.peak_impact_kn > 52.0 || world_.stats().trees_struck > 0) {
      const double target_crack = std::clamp((summary_.peak_impact_kn - 35.0) / 115.0, 0.72, 1.0);
      summary_.windshield_crack_01 = std::max(summary_.windshield_crack_01, target_crack);
    }
    if (!summary_.side_glass_shattered &&
        ((summary_.peak_impact_kn > 260.0 && cfg_.speed_kmh >= 58.0) || world_.stats().canopies_damaged > 0)) {
      summary_.side_glass_shattered = true;
    }
    if (!audio.empty()) last_audio_ = std::move(audio);

    // 3-DOF damped suspension response
    veh_vheave_ += (-56.0 * summary_.veh_heave_m - 10.0 * veh_vheave_) * clamped;
    summary_.veh_heave_m = std::clamp(summary_.veh_heave_m + veh_vheave_ * clamped, -0.06, 0.16);
    veh_vpitch_ += (-44.0 * summary_.veh_pitch_rad - 9.5 * veh_vpitch_) * clamped;
    summary_.veh_pitch_rad = std::clamp(summary_.veh_pitch_rad + veh_vpitch_ * clamped, -0.16, 0.16);
    veh_vroll_ += (-46.0 * summary_.veh_roll_rad - 9.5 * veh_vroll_) * clamped;
    summary_.veh_roll_rad = std::clamp(summary_.veh_roll_rad + veh_vroll_ * clamped, -0.18, 0.18);
  }

  summary_.sim_time_s = time_s_;
  summary_.veh_speed_kmh = std::hypot(summary_.veh_vx, summary_.veh_vz) * 3.6;
  summary_.redirect_yaw_deg = (summary_.veh_heading_rad - initial_heading_rad_) * (180.0 / kPiP);
  summary_.world_stats = world_.stats();

  if (summary_.impacted) {
    if (summary_.world_stats.trees_struck > 0 && summary_.world_stats.branches_dropped > 0) {
      summary_.outcome = "PE 0.3.0: TREE IMPACT -> BRANCHES DROPPED + PVB WINDSHIELD CRACK";
    } else if (summary_.world_stats.canopies_damaged > 0) {
      summary_.outcome = "PE 0.3.0: BOULEVARD + ZOB CANOPY COLLAPSED";
    } else if (cfg_.scenario == ProvingStreetScenario::WBeamGuardrailRedirect &&
               std::abs(summary_.redirect_yaw_deg) > 6.0) {
      summary_.outcome = "PE 0.3.0: W-BEAM GUARDRAIL REDIRECTED CAR";
    } else if (summary_.world_stats.signs_ampels_broken >= 2) {
      summary_.outcome = "PE 0.3.0: SMOOTH BREAKAWAY DRIVE-THROUGH";
    } else {
      summary_.outcome = "PE 0.3.0: DESTRUCTIBLE WORLD AWAKE";
    }
  }
  return summary_;
}

std::string BaunatalProvingStreet3DSolver::statusJson() const {
  const auto& ws = summary_.world_stats;
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"veh_speed_kmh\":" << summary_.veh_speed_kmh << ","
     << "\"initial_speed_kmh\":" << summary_.initial_speed_kmh << ","
     << "\"peak_impact_kn\":" << summary_.peak_impact_kn << ","
     << "\"max_veh_dent_mm\":" << summary_.max_veh_dent_mm << ","
     << "\"redirect_yaw_deg\":" << summary_.redirect_yaw_deg << ","
     << "\"windshield_crack_01\":" << summary_.windshield_crack_01 << ","
     << "\"side_glass_shattered\":" << (summary_.side_glass_shattered ? "true" : "false") << ","
     << "\"objects_total\":" << ws.objects_total << ","
     << "\"objects_sleeping_intact\":" << ws.objects_sleeping_intact << ","
     << "\"objects_awake\":" << ws.objects_awake << ","
     << "\"objects_sleeping_damaged\":" << ws.objects_sleeping_damaged << ","
     << "\"signs_ampels_broken\":" << ws.signs_ampels_broken << ","
     << "\"railings_guardrails_bent\":" << ws.railings_guardrails_bent << ","
     << "\"canopies_damaged\":" << ws.canopies_damaged << ","
     << "\"glass_panels_shattered\":" << ws.glass_panels_shattered << ","
     << "\"trees_struck\":" << ws.trees_struck << ","
     << "\"branches_dropped\":" << ws.branches_dropped << ","
     << "\"max_pillar_bend_deg\":" << ws.max_pillar_bend_deg << ","
     << "\"max_canopy_sag_m\":" << ws.max_canopy_sag_m << ","
     << "\"last_step_cpu_ms\":" << ws.last_step_cpu_ms << ","
     << "\"total_jbeam_hits\":" << ws.total_jbeam_hits << ","
     << "\"total_audio_events\":" << ws.total_audio_events << ","
     << "\"impacted\":" << (summary_.impacted ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

}  // namespace pe::physics
