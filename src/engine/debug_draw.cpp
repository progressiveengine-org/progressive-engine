// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic 3D wireframe debug line drawer implementation.
 */
#include "engine/debug_draw.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fs {

namespace {

constexpr double kTickHeight = 0.15;

bool isFiniteDouble(double v) noexcept {
  return std::isfinite(v);
}

bool isFiniteVec(const Vector3& v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool isFiniteColor(const Color& c) noexcept {
  return std::isfinite(c.r) && std::isfinite(c.g) && std::isfinite(c.b);
}

double clampUnit(double v) noexcept {
  if (v <= 0.0) return 0.0;
  if (v >= 1.0) return 1.0;
  return v;
}

void appendSegment(std::vector<float>& pos,
                   std::vector<float>& col,
                   const Vector3& a,
                   const Vector3& b,
                   float r,
                   float g,
                   float bl) {
  pos.push_back(static_cast<float>(a.x));
  pos.push_back(static_cast<float>(a.y));
  pos.push_back(static_cast<float>(a.z));
  pos.push_back(static_cast<float>(b.x));
  pos.push_back(static_cast<float>(b.y));
  pos.push_back(static_cast<float>(b.z));
  col.push_back(r);
  col.push_back(g);
  col.push_back(bl);
  col.push_back(r);
  col.push_back(g);
  col.push_back(bl);
}

void updateLineLayer(const std::shared_ptr<LineSegments>& lines,
                     const std::vector<float>& src_pos,
                     const std::vector<float>& src_col) {
  if (!lines || !lines->geometry) return;
  const AttrPtr pos_attr = lines->geometry->getAttribute("position");
  const AttrPtr col_attr = lines->geometry->getAttribute("color");
  if (!pos_attr || !col_attr) return;
  pos_attr->f32 = src_pos;
  col_attr->f32 = src_col;
  pos_attr->needsUpdate();
  col_attr->needsUpdate();
  lines->geometry->invalidateLayout();
  const size_t vert_count = pos_attr->count();
  lines->geometry->setDrawRange(0, static_cast<int>(vert_count));
  lines->geometry->computeBoundingSphere();
  lines->visible = vert_count > 0u;
}

}  // namespace

DebugDrawer::DebugDrawer() {
  root_ = make<Group>();
  root_->name = "pe_debug_drawer";
  root_->frustumCulled = false;
  root_->visible = enabled_;

  {
    auto geo = make<BufferGeometry>();
    geo->name = "pe_debug_drawer_solid";
    auto pos = attr(std::vector<float>{}, 3);
    pos->setDynamic();
    auto col = attr(std::vector<float>{}, 3);
    col->setDynamic();
    geo->setAttribute("position", pos);
    geo->setAttribute("color", col);

    MaterialParams params;
    params.color = Color(0xffffff);
    params.vertexColors = true;
    params.depthTest = true;
    params.depthWrite = false;
    params.fog = false;
    params.toneMapped = false;

    solid_lines_ = make<LineSegments>(geo, lineBasic(params));
    solid_lines_->name = "pe_debug_drawer_solid_lines";
    solid_lines_->frustumCulled = false;
    solid_lines_->renderOrder = 950;
    solid_lines_->visible = false;
  }

  {
    auto geo = make<BufferGeometry>();
    geo->name = "pe_debug_drawer_xray";
    auto pos = attr(std::vector<float>{}, 3);
    pos->setDynamic();
    auto col = attr(std::vector<float>{}, 3);
    col->setDynamic();
    geo->setAttribute("position", pos);
    geo->setAttribute("color", col);

    MaterialParams params;
    params.color = Color(0xffffff);
    params.vertexColors = true;
    params.transparent = true;
    params.opacity = 0.85;
    params.depthTest = false;
    params.depthWrite = false;
    params.fog = false;
    params.toneMapped = false;

    xray_lines_ = make<LineSegments>(geo, lineBasic(params));
    xray_lines_->name = "pe_debug_drawer_xray_lines";
    xray_lines_->frustumCulled = false;
    xray_lines_->renderOrder = 960;
    xray_lines_->visible = false;
  }

  root_->add(solid_lines_, xray_lines_);
}

void DebugDrawer::attachToScene(const std::shared_ptr<Scene>& scene) {
  if (!scene || !root_) return;
  scene->add(root_);
}

void DebugDrawer::setEnabled(bool enabled) noexcept {
  enabled_ = enabled;
  if (root_) root_->visible = enabled_;
}

void DebugDrawer::beginFrame() {
  solid_pos_.clear();
  solid_col_.clear();
  xray_pos_.clear();
  xray_col_.clear();
}

void DebugDrawer::addLine(const Vector3& a, const Vector3& b, const Color& color, bool xray) {
  if (!isFiniteVec(a) || !isFiniteVec(b) || !isFiniteColor(color)) return;
  std::vector<float>& pos = xray ? xray_pos_ : solid_pos_;
  std::vector<float>& col = xray ? xray_col_ : solid_col_;
  const float r = static_cast<float>(clampUnit(color.r));
  const float g = static_cast<float>(clampUnit(color.g));
  const float bl = static_cast<float>(clampUnit(color.b));
  appendSegment(pos, col, a, b, r, g, bl);
}

void DebugDrawer::addCross(const Vector3& center, double half_size, const Color& color, bool xray) {
  if (!isFiniteVec(center) || !isFiniteDouble(half_size) || !isFiniteColor(color)) return;
  if (half_size <= 0.0) return;
  addLine(Vector3(center.x - half_size, center.y, center.z), Vector3(center.x + half_size, center.y, center.z), color, xray);
  addLine(Vector3(center.x, center.y - half_size, center.z), Vector3(center.x, center.y + half_size, center.z), color, xray);
  addLine(Vector3(center.x, center.y, center.z - half_size), Vector3(center.x, center.y, center.z + half_size), color, xray);
}

void DebugDrawer::addBox(const Vector3& min_pt, const Vector3& max_pt, const Color& color, bool xray) {
  if (!isFiniteVec(min_pt) || !isFiniteVec(max_pt) || !isFiniteColor(color)) return;
  const double x0 = std::min(min_pt.x, max_pt.x);
  const double y0 = std::min(min_pt.y, max_pt.y);
  const double z0 = std::min(min_pt.z, max_pt.z);
  const double x1 = std::max(min_pt.x, max_pt.x);
  const double y1 = std::max(min_pt.y, max_pt.y);
  const double z1 = std::max(min_pt.z, max_pt.z);

  const Vector3 c000(x0, y0, z0);
  const Vector3 c100(x1, y0, z0);
  const Vector3 c010(x0, y1, z0);
  const Vector3 c110(x1, y1, z0);
  const Vector3 c001(x0, y0, z1);
  const Vector3 c101(x1, y0, z1);
  const Vector3 c011(x0, y1, z1);
  const Vector3 c111(x1, y1, z1);

  addLine(c000, c100, color, xray);
  addLine(c010, c110, color, xray);
  addLine(c001, c101, color, xray);
  addLine(c011, c111, color, xray);

  addLine(c000, c010, color, xray);
  addLine(c100, c110, color, xray);
  addLine(c001, c011, color, xray);
  addLine(c101, c111, color, xray);

  addLine(c000, c001, color, xray);
  addLine(c100, c101, color, xray);
  addLine(c010, c011, color, xray);
  addLine(c110, c111, color, xray);
}

void DebugDrawer::addSphere(const Vector3& center, double radius, const Color& color, int segments, bool xray) {
  if (!isFiniteVec(center) || !isFiniteDouble(radius) || !isFiniteColor(color)) return;
  if (radius <= 0.0 || segments < 4) return;

  const int segs = std::min(segments, 256);
  for (int i = 0; i < segs; ++i) {
    const double a0 = (static_cast<double>(i) / static_cast<double>(segs)) * TAU;
    const double a1 = (static_cast<double>(i + 1) / static_cast<double>(segs)) * TAU;
    const double c0 = std::cos(a0) * radius;
    const double s0 = std::sin(a0) * radius;
    const double c1 = std::cos(a1) * radius;
    const double s1 = std::sin(a1) * radius;

    // Circle in the XY plane.
    addLine(Vector3(center.x + c0, center.y + s0, center.z),
            Vector3(center.x + c1, center.y + s1, center.z),
            color,
            xray);
    // Circle in the XZ plane.
    addLine(Vector3(center.x + c0, center.y, center.z + s0),
            Vector3(center.x + c1, center.y, center.z + s1),
            color,
            xray);
    // Circle in the YZ plane.
    addLine(Vector3(center.x, center.y + c0, center.z + s0),
            Vector3(center.x, center.y + c1, center.z + s1),
            color,
            xray);
  }
}

void DebugDrawer::addCapsule(const Vector3& a, const Vector3& b, double radius, const Color& color, int segments, bool xray) {
  if (!isFiniteVec(a) || !isFiniteVec(b) || !isFiniteDouble(radius) || !isFiniteColor(color)) return;
  if (radius <= 0.0 || segments < 4) return;

  const int segs = std::min(segments, 128);
  Vector3 axis = b - a;
  const double length = axis.length();
  if (length <= 1e-9) {
    addSphere(a, radius, color, segs, xray);
    return;
  }

  const Vector3 u = axis * (1.0 / length);
  const Vector3 ref = (std::fabs(u.y) < 0.9) ? Vector3(0.0, 1.0, 0.0) : Vector3(1.0, 0.0, 0.0);
  Vector3 v = Vector3().crossVectors(u, ref).normalize();
  Vector3 w = Vector3().crossVectors(u, v).normalize();

  // End-cap rings perpendicular to the capsule axis.
  for (int i = 0; i < segs; ++i) {
    const double a0 = (static_cast<double>(i) / static_cast<double>(segs)) * TAU;
    const double a1 = (static_cast<double>(i + 1) / static_cast<double>(segs)) * TAU;
    const Vector3 dir0 = v * std::cos(a0) + w * std::sin(a0);
    const Vector3 dir1 = v * std::cos(a1) + w * std::sin(a1);
    const Vector3 off0 = dir0 * radius;
    const Vector3 off1 = dir1 * radius;
    addLine(a + off0, a + off1, color, xray);
    addLine(b + off0, b + off1, color, xray);
  }

  // Four longitudinal rails connecting the two end-cap rings.
  for (int i = 0; i < 4; ++i) {
    const double angle = (static_cast<double>(i) / 4.0) * TAU;
    const Vector3 offset = (v * std::cos(angle) + w * std::sin(angle)) * radius;
    addLine(a + offset, b + offset, color, xray);
  }

  // Hemisphere arcs around both end caps.
  const int arc_segs = std::max(2, segs / 2);
  const Vector3 dirs[2] = {v, w};
  for (int plane = 0; plane < 2; ++plane) {
    const Vector3& dir = dirs[plane];
    for (int i = 0; i < arc_segs; ++i) {
      const double phi0 = (static_cast<double>(i) / static_cast<double>(arc_segs)) * PI;
      const double phi1 = (static_cast<double>(i + 1) / static_cast<double>(arc_segs)) * PI;
      const Vector3 cap_a0 = a + (dir * std::cos(phi0) - u * std::sin(phi0)) * radius;
      const Vector3 cap_a1 = a + (dir * std::cos(phi1) - u * std::sin(phi1)) * radius;
      const Vector3 cap_b0 = b + (dir * std::cos(phi0) + u * std::sin(phi0)) * radius;
      const Vector3 cap_b1 = b + (dir * std::cos(phi1) + u * std::sin(phi1)) * radius;
      addLine(cap_a0, cap_a1, color, xray);
      addLine(cap_b0, cap_b1, color, xray);
    }
  }
}

void DebugDrawer::addPath(const std::vector<Vector3>& waypoints, const Color& color, double y_offset, bool xray) {
  if (!isFiniteDouble(y_offset) || !isFiniteColor(color) || waypoints.empty()) return;

  Vector3 prev{};
  bool has_prev = false;
  for (const Vector3& wp : waypoints) {
    if (!isFiniteVec(wp)) continue;
    const Vector3 p(wp.x, wp.y + y_offset, wp.z);
    if (has_prev) {
      addLine(prev, p, color, xray);
    }
    addLine(p, Vector3(p.x, p.y + kTickHeight, p.z), color, xray);
    prev = p;
    has_prev = true;
  }
}

void DebugDrawer::flush() {
  updateLineLayer(solid_lines_, solid_pos_, solid_col_);
  updateLineLayer(xray_lines_, xray_pos_, xray_col_);
  if (root_) root_->visible = enabled_;
}

}  // namespace fs
