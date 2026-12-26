// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3D physics, hitbox and scene debug wireframe drawer implementation.
 */
#include "engine/debugdraw.h"

#include <algorithm>
#include <cmath>

namespace fs {

namespace {

struct Vec3 {
  double x = 0, y = 0, z = 0;
};

/** Rotate a vehicle-local vector (pitch X, yaw Y, roll Z – matching Euler::YXZ) into world space. */
Vec3 rotateVehicleLocal(const DebugDrawData& d, double lx, double ly, double lz) {
  // R = Ry(yaw) * Rx(pitch) * Rz(roll)
  const double cr = std::cos(d.vehicleRoll), sr = std::sin(d.vehicleRoll);
  const double cp = std::cos(d.vehiclePitch), sp = std::sin(d.vehiclePitch);
  const double cy = std::cos(d.vehicleYaw), sy = std::sin(d.vehicleYaw);
  // Roll about Z
  const double x1 = lx * cr - ly * sr;
  const double y1 = lx * sr + ly * cr;
  const double z1 = lz;
  // Pitch about X
  const double x2 = x1;
  const double y2 = y1 * cp - z1 * sp;
  const double z2 = y1 * sp + z1 * cp;
  // Yaw about Y
  const double x3 = x2 * cy + z2 * sy;
  const double y3 = y2;
  const double z3 = -x2 * sy + z2 * cy;
  return Vec3{d.vehicleX + x3, d.vehicleY + y3, d.vehicleZ + z3};
}

struct LineBuilder {
  std::vector<float>& pos;
  std::vector<float>& col;
  size_t startVerts = 0;

  void begin() { startVerts = pos.size() / 3; }
  size_t builtVerts() const { return pos.size() / 3 - startVerts; }

  void seg(const Vec3& a, const Vec3& b, float r, float g, float bl) {
    pos.insert(pos.end(), {static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z), static_cast<float>(b.x),
                           static_cast<float>(b.y), static_cast<float>(b.z)});
    col.insert(col.end(), {r, g, bl, r, g, bl});
  }
};

void addObb(LineBuilder& lb, const Vec3& c, double yaw, double length, double width, double height,
            float r, float g, float b, bool bottomAtOrigin) {
  const double cy = std::cos(yaw), sy = std::sin(yaw);
  const double hw = width * 0.5, hl = length * 0.5;
  const double y0 = bottomAtOrigin ? 0.0 : -height * 0.5;
  const double y1 = bottomAtOrigin ? height : height * 0.5;
  auto tr = [&](double lx, double ly, double lz) -> Vec3 {
    return Vec3{c.x + lx * cy + lz * sy, c.y + ly, c.z - lx * sy + lz * cy};
  };
  const Vec3 bot[4] = {tr(-hw, y0, -hl), tr(hw, y0, -hl), tr(hw, y0, hl), tr(-hw, y0, hl)};
  const Vec3 top[4] = {tr(-hw, y1, -hl), tr(hw, y1, -hl), tr(hw, y1, hl), tr(-hw, y1, hl)};
  for (int i = 0; i < 4; i++) {
    const int j = (i + 1) & 3;
    lb.seg(bot[i], bot[j], r, g, b);
    lb.seg(top[i], top[j], r, g, b);
    lb.seg(bot[i], top[i], r, g, b);
  }
}

void addCircle(LineBuilder& lb, const Vec3& center, double radius, int segments, float r, float g, float b, bool horizontalPlane) {
  if (segments < 3 || radius <= 0.0) return;
  Vec3 prev{};
  for (int i = 0; i <= segments; i++) {
    const double a = (static_cast<double>(i) / static_cast<double>(segments)) * 6.283185307179586;
    const double ca = std::cos(a) * radius, sa = std::sin(a) * radius;
    const Vec3 p = horizontalPlane ? Vec3{center.x + ca, center.y, center.z + sa} : Vec3{center.x + ca, center.y + sa, center.z};
    if (i > 0) lb.seg(prev, p, r, g, b);
    prev = p;
  }
}

}  // namespace

DebugDraw::DebugDraw() {
  group_ = make<Group>();
  group_->name = "debugdraw";
  group_->visible = false;
  group_->matrixAutoUpdate = false;
  group_->frustumCulled = false;

  solidGeometry_ = make<BufferGeometry>();
  solidGeometry_->name = "debugdraw_solid";
  solidPosAttr_ = attr(std::vector<float>{}, 3);
  solidPosAttr_->setDynamic();
  solidColAttr_ = attr(std::vector<float>{}, 3);
  solidColAttr_->setDynamic();
  solidGeometry_->setAttribute("position", solidPosAttr_);
  solidGeometry_->setAttribute("color", solidColAttr_);

  MaterialParams solidParams;
  solidParams.color = Color(0xffffff);
  solidParams.vertexColors = true;
  solidParams.fog = false;
  solidParams.toneMapped = false;
  solidParams.depthTest = true;
  solidParams.depthWrite = true;
  solidLines_ = make<LineSegments>(solidGeometry_, lineBasic(solidParams));
  solidLines_->name = "debugdraw_solid_lines";
  solidLines_->frustumCulled = false;
  solidLines_->renderOrder = 950;

  MaterialParams xrayParams;
  xrayParams.color = Color(0xffffff);
  xrayParams.vertexColors = true;
  xrayParams.fog = false;
  xrayParams.toneMapped = false;
  xrayParams.transparent = true;
  xrayParams.opacity = 0.45;
  xrayParams.depthTest = false;
  xrayParams.depthWrite = false;
  xrayLines_ = make<LineSegments>(solidGeometry_, lineBasic(xrayParams));
  xrayLines_->name = "debugdraw_xray_lines";
  xrayLines_->frustumCulled = false;
  xrayLines_->renderOrder = 1990;
  xrayLines_->visible = false;

  group_->add(solidLines_, xrayLines_);
}

DebugDraw::~DebugDraw() = default;

void DebugDraw::clear() {
  solidPositions_.clear();
  solidColors_.clear();
  solidPosAttr_->f32.clear();
  solidColAttr_->f32.clear();
  solidPosAttr_->needsUpdate();
  solidColAttr_->needsUpdate();
  counts_ = LayerCounts{};
  if (group_) group_->visible = false;
  if (xrayLines_) xrayLines_->visible = false;
}

void DebugDraw::buildBuffers(const DebugDrawData& data, const DebugDrawFlags& flags, std::vector<float>& positions,
                             std::vector<float>& colors, LayerCounts* outCounts) {
  positions.clear();
  colors.clear();
  LayerCounts localCounts{};
  if (!flags.anyLayerEnabled()) {
    if (outCounts) *outCounts = localCounts;
    return;
  }
  LineBuilder lb{positions, colors};

  // 1. Vehicle OBB + forward arrow
  if (flags.vehicleObb && data.hasVehicle) {
    lb.begin();
    addObb(lb, Vec3{data.vehicleX, data.vehicleY, data.vehicleZ}, data.vehicleYaw, data.vehicleLength, data.vehicleWidth,
           data.vehicleHeight, 0.15f, 0.88f, 1.0f, true);
    // Forward arrow (-Z in vehicle local space) from front bumper
    const double hl = data.vehicleLength * 0.5;
    const double hy = data.vehicleHeight * 0.42;
    const double arrowLen = std::max(1.0, data.vehicleLength * 0.34);
    const Vec3 front = rotateVehicleLocal(data, 0.0, hy, -hl);
    const Vec3 tip = rotateVehicleLocal(data, 0.0, hy, -hl - arrowLen);
    lb.seg(front, tip, 1.0f, 0.30f, 0.25f);
    // Arrowhead wings
    const double wing = 0.28;
    lb.seg(tip, rotateVehicleLocal(data, -wing, hy, -hl - arrowLen * 0.65 + wing), 1.0f, 0.30f, 0.25f);
    lb.seg(tip, rotateVehicleLocal(data, wing, hy, -hl - arrowLen * 0.65 + wing), 1.0f, 0.30f, 0.25f);
    // Roof ridge / center axis indicator
    lb.seg(rotateVehicleLocal(data, 0.0, data.vehicleHeight, -hl), rotateVehicleLocal(data, 0.0, data.vehicleHeight, hl), 0.15f, 0.88f, 1.0f);
    localCounts.vehicleObb = lb.builtVerts();
  }

  // 2. 4 wheel contact markers / rays
  if (flags.vehicleObb && data.hasWheels) {
    lb.begin();
    for (const DebugWheel& w : data.wheels) {
      const float r = w.grounded ? 0.20f : 1.0f;
      const float g = w.grounded ? 1.0f : 0.22f;
      const float b = w.grounded ? 0.38f : 0.22f;
      const Vec3 c{w.x, w.y, w.z};
      const double rad = std::max(0.12, w.radius);
      // Vertical suspension/contact ray
      lb.seg(c, Vec3{w.x, w.y + rad * 1.45, w.z}, r, g, b);
      // Ground contact cross at wheel base
      const double cs = rad * 0.65;
      lb.seg(Vec3{w.x - cs, w.y, w.z}, Vec3{w.x + cs, w.y, w.z}, r, g, b);
      lb.seg(Vec3{w.x, w.y, w.z - cs}, Vec3{w.x, w.y, w.z + cs}, r, g, b);
      // Wheel rim ring
      addCircle(lb, c, rad * 0.75, 8, r, g, b, false);
    }
    localCounts.wheels = lb.builtVerts();
  }

  // 3. JBeam wireframe stress cage (vehicle-local nodes transformed to world)
  if (flags.jBeam && data.jbeamNodes.size() >= 2 && !data.jbeamBeams.empty()) {
    lb.begin();
    std::vector<Vec3> worldNodes;
    worldNodes.reserve(data.jbeamNodes.size());
    for (const DebugJBeamNode& n : data.jbeamNodes) {
      worldNodes.push_back(rotateVehicleLocal(data, n.x, n.y, n.z));
    }
    for (const DebugJBeamBeam& beam : data.jbeamBeams) {
      if (beam.a >= worldNodes.size() || beam.b >= worldNodes.size()) continue;
      float r = 0.25f, g = 1.0f, b = 0.45f;   // intact = lime green
      if (beam.state == 1) {
        r = 1.0f;
        g = 0.72f;
        b = 0.14f;   // buckled = amber
      } else if (beam.state == 2) {
        r = 1.0f;
        g = 0.18f;
        b = 0.18f;   // broken = red
      }
      lb.seg(worldNodes[beam.a], worldNodes[beam.b], r, g, b);
    }
    localCounts.jBeam = lb.builtVerts();
  }

  // 4. Traffic vehicle bounding boxes + velocity vectors
  if (flags.traffic && !data.traffic.empty()) {
    lb.begin();
    for (const DebugVehicleBox& v : data.traffic) {
      addObb(lb, Vec3{v.x, v.y, v.z}, v.yaw, std::max(0.5, v.length), std::max(0.5, v.width), std::max(0.5, v.height),
             0.25f, 0.85f, 1.0f, true);
      const double speed = std::sqrt(v.vx * v.vx + v.vy * v.vy + v.vz * v.vz);
      if (speed > 0.05) {
        const double scale = std::min(3.0, std::max(0.4, speed * 0.35));
        const Vec3 p0{v.x, v.y + v.height + 0.25, v.z};
        const Vec3 p1{v.x + v.vx * scale, p0.y + v.vy * scale, v.z + v.vz * scale};
        lb.seg(p0, p1, 1.0f, 0.85f, 0.15f);
      }
    }
    localCounts.traffic = lb.builtVerts();
  }

  // 5. Pedestrian vertical cylinders + facing arrows
  if (flags.pedestrians && !data.pedestrians.empty()) {
    lb.begin();
    for (const DebugPedCylinder& p : data.pedestrians) {
      const double rad = std::max(0.15, p.radius);
      const double h = std::max(0.6, p.height);
      const Vec3 bot{p.x, p.y, p.z};
      const Vec3 top{p.x, p.y + h, p.z};
      addCircle(lb, bot, rad, 8, 0.95f, 0.38f, 1.0f, true);
      addCircle(lb, top, rad, 8, 0.95f, 0.38f, 1.0f, true);
      for (int i = 0; i < 4; i++) {
        const double a = (static_cast<double>(i) / 4.0) * 6.283185307179586;
        const double cx = std::cos(a) * rad, cz = std::sin(a) * rad;
        lb.seg(Vec3{p.x + cx, p.y, p.z + cz}, Vec3{p.x + cx, p.y + h, p.z + cz}, 0.95f, 0.38f, 1.0f);
      }
      // Facing / heading arrow: yaw 0 faces north (-Z), positive CCW turns left
      const double fx = -std::sin(p.yaw), fz = -std::cos(p.yaw);
      const double arrow = rad + 0.65;
      const Vec3 a0{p.x, p.y + h * 0.65, p.z};
      const Vec3 a1{p.x + fx * arrow, a0.y, p.z + fz * arrow};
      lb.seg(a0, a1, 1.0f, 0.72f, 0.22f);
    }
    localCounts.pedestrians = lb.builtVerts();
  }

  // 6. World scenery colliders rendered at real collision height
  if (flags.scenery && !data.colliders.empty()) {
    lb.begin();
    for (const DebugColliderPrim& c : data.colliders) {
      const double y0 = std::isfinite(c.y0) ? c.y0 : 0.0;
      const double y1 = std::isfinite(c.y1) ? c.y1 : (y0 + 2.6);
      if (c.kind == 0) {
        // Wall segment: bottom, top and 4 vertical posts
        const Vec3 bl{c.x1, y0, c.z1}, br{c.x2, y0, c.z2};
        const Vec3 tl{c.x1, y1, c.z1}, tr{c.x2, y1, c.z2};
        lb.seg(bl, br, 1.0f, 0.42f, 0.16f);
        lb.seg(tl, tr, 1.0f, 0.42f, 0.16f);
        lb.seg(bl, tl, 1.0f, 0.42f, 0.16f);
        lb.seg(br, tr, 1.0f, 0.42f, 0.16f);
      } else {
        // Disc/pole: octagonal prism at real height
        const double rad = std::max(0.04, c.radius);
        const Vec3 b{c.x1, y0, c.z1};
        const Vec3 t{c.x1, y1, c.z1};
        addCircle(lb, b, rad, 8, 1.0f, 0.88f, 0.18f, true);
        addCircle(lb, t, rad, 8, 1.0f, 0.88f, 0.18f, true);
        for (int i = 0; i < 4; i++) {
          const double a = (static_cast<double>(i) / 4.0) * 6.283185307179586;
          const double cx = std::cos(a) * rad, cz = std::sin(a) * rad;
          lb.seg(Vec3{c.x1 + cx, y0, c.z1 + cz}, Vec3{c.x1 + cx, y1, c.z1 + cz}, 1.0f, 0.88f, 0.18f);
        }
      }
    }
    localCounts.scenery = lb.builtVerts();
  }

  // 7. Road / track centerlines and boundary rails
  if (flags.roadLines && !data.roadLines.empty()) {
    lb.begin();
    for (const DebugPolyline& pl : data.roadLines) {
      if (pl.points.size() < 2) continue;
      for (size_t i = 0; i + 1 < pl.points.size(); i++) {
        const Vector3& a = pl.points[i];
        const Vector3& b = pl.points[i + 1];
        lb.seg(Vec3{a.x, a.y + 0.06, a.z}, Vec3{b.x, b.y + 0.06, b.z}, 0.18f, 0.95f, 0.78f);
      }
      if (pl.closed) {
        const Vector3& a = pl.points.back();
        const Vector3& b = pl.points.front();
        lb.seg(Vec3{a.x, a.y + 0.06, a.z}, Vec3{b.x, b.y + 0.06, b.z}, 0.18f, 0.95f, 0.78f);
      }
    }
    localCounts.roadLines = lb.builtVerts();
  }

  // 8. Sun light direction indicator
  if (flags.sunLight && data.hasSun) {
    lb.begin();
    Vector3 dir = data.sunDir;
    if (dir.lengthSq() > 1e-8) dir.normalize();
    else dir.set(0.0, 1.0, 0.0);
    const Vec3 o{data.sunOrigin.x, data.sunOrigin.y, data.sunOrigin.z};
    const double len = 8.0;
    const Vec3 tip{o.x + dir.x * len, o.y + dir.y * len, o.z + dir.z * len};
    lb.seg(o, tip, 1.0f, 0.88f, 0.24f);
    // Arrow head wings
    const Vector3 up = std::abs(dir.y) < 0.9 ? Vector3(0, 1, 0) : Vector3(1, 0, 0);
    Vector3 side = Vector3().crossVectors(dir, up).normalize();
    Vector3 up2 = Vector3().crossVectors(side, dir).normalize();
    const Vec3 back{o.x + dir.x * (len - 1.1), o.y + dir.y * (len - 1.1), o.z + dir.z * (len - 1.1)};
    for (int i = 0; i < 4; i++) {
      const double a = (static_cast<double>(i) / 4.0) * 6.283185307179586;
      const double sx = std::cos(a) * 0.45, sy = std::sin(a) * 0.45;
      const Vec3 wing{back.x + side.x * sx + up2.x * sy, back.y + side.y * sx + up2.y * sy, back.z + side.z * sx + up2.z * sy};
      lb.seg(tip, wing, 1.0f, 0.88f, 0.24f);
    }
    // Origin orb cross
    lb.seg(Vec3{o.x - 0.45, o.y, o.z}, Vec3{o.x + 0.45, o.y, o.z}, 1.0f, 0.88f, 0.24f);
    lb.seg(Vec3{o.x, o.y - 0.45, o.z}, Vec3{o.x, o.y + 0.45, o.z}, 1.0f, 0.88f, 0.24f);
    lb.seg(Vec3{o.x, o.y, o.z - 0.45}, Vec3{o.x, o.y, o.z + 0.45}, 1.0f, 0.88f, 0.24f);
    localCounts.sunLight = lb.builtVerts();
  }

  if (outCounts) *outCounts = localCounts;
}

void DebugDraw::update(const DebugDrawData& data, const DebugDrawFlags& flags) {
  if (!flags.anyLayerEnabled()) {
    counts_ = LayerCounts{};
    if (group_) group_->visible = false;
    if (xrayLines_) xrayLines_->visible = false;
    if (!solidPositions_.empty()) {
      solidPositions_.clear();
      solidColors_.clear();
      solidPosAttr_->f32.clear();
      solidColAttr_->f32.clear();
      solidPosAttr_->needsUpdate();
      solidColAttr_->needsUpdate();
    }
    return;
  }

  buildBuffers(data, flags, solidPositions_, solidColors_, &counts_);
  const size_t verts = solidPositions_.size() / 3;
  if (verts == 0) {
    group_->visible = false;
    xrayLines_->visible = false;
    return;
  }

  solidPosAttr_->f32 = solidPositions_;
  solidColAttr_->f32 = solidColors_;
  solidPosAttr_->needsUpdate();
  solidColAttr_->needsUpdate();
  solidGeometry_->invalidateLayout();

  // Ensure LineSegments isn't discarded by drawRange (fresh geometry has INT_MAX count)
  solidGeometry_->setDrawRange(0, static_cast<int>(verts));
  solidGeometry_->computeBoundingSphere();

  group_->visible = true;
  solidLines_->visible = true;
  xrayLines_->visible = flags.xray;
}

}  // namespace fs
