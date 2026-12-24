// SPDX-License-Identifier: AGPL-3.0-only
#include "worldedit/scene_builder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace fs::worldedit {

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

fs::Json elementToJson(const SceneElement& e) {
  fs::Json j = fs::Json::makeObject();
  j.set("kind", fs::Json(e.kind));
  j.set("name", fs::Json(e.name));
  j.set("material", fs::Json(e.materialId));
  j.set("x", fs::Json(e.x));
  j.set("y", fs::Json(e.y));
  j.set("z", fs::Json(e.z));
  j.set("sx", fs::Json(e.sx));
  j.set("sy", fs::Json(e.sy));
  j.set("sz", fs::Json(e.sz));
  j.set("yaw", fs::Json(e.yawDeg));
  j.set("pitch", fs::Json(e.pitchDeg));
  j.set("roll", fs::Json(e.rollDeg));
  j.set("group", fs::Json(e.groupName));
  j.set("color", fs::Json(static_cast<double>(e.colorHex)));
  j.set("locked", fs::Json(e.locked));
  if (!e.props.isNull()) j.set("props", e.props);
  return j;
}

void applyJsonToElement(SceneElement& e, const fs::Json& j) {
  if (!j.isObject()) return;
  if (j.has("kind") && j.at("kind").isString()) e.kind = j.at("kind").str;
  if (j.has("name") && j.at("name").isString()) e.name = j.at("name").str;
  if (j.has("material") && j.at("material").isString()) e.materialId = j.at("material").str;
  if (j.has("x") && j.at("x").isNumber()) e.x = j.at("x").number;
  if (j.has("y") && j.at("y").isNumber()) e.y = j.at("y").number;
  if (j.has("z") && j.at("z").isNumber()) e.z = j.at("z").number;
  if (j.has("sx") && j.at("sx").isNumber()) e.sx = std::max(0.01, j.at("sx").number);
  if (j.has("sy") && j.at("sy").isNumber()) e.sy = std::max(0.01, j.at("sy").number);
  if (j.has("sz") && j.at("sz").isNumber()) e.sz = std::max(0.01, j.at("sz").number);
  if (j.has("yaw") && j.at("yaw").isNumber()) e.yawDeg = j.at("yaw").number;
  if (j.has("pitch") && j.at("pitch").isNumber()) e.pitchDeg = j.at("pitch").number;
  if (j.has("roll") && j.at("roll").isNumber()) e.rollDeg = j.at("roll").number;
  if (j.has("group") && j.at("group").isString()) e.groupName = j.at("group").str;
  if (j.has("color") && j.at("color").isNumber()) e.colorHex = static_cast<std::uint32_t>(j.at("color").number);
  if (j.has("locked") && j.at("locked").isBool()) e.locked = j.at("locked").boolean;
  if (j.has("props")) e.props = j.at("props");
}

std::string extractElementId(const EditRef& ref) {
  if (!ref.p.empty()) {
    const auto colon = ref.p.rfind(':');
    return (colon == std::string::npos) ? ref.p : ref.p.substr(colon + 1);
  }
  return ref.name;
}

void appendOrientedBoxTriangles(
    std::vector<fs::spatial::Triangle>& tris,
    const SceneElement& e,
    std::uint64_t objectId) {
  const double hx = 0.5 * std::max(0.01, e.sx);
  const double hy = 0.5 * std::max(0.01, e.sy);
  const double hz = 0.5 * std::max(0.01, e.sz);

  const fs::Euler euler(e.pitchDeg * kDegToRad, e.yawDeg * kDegToRad, e.rollDeg * kDegToRad, fs::Euler::Order::YXZ);
  fs::Quaternion q;
  q.setFromEuler(euler);
  fs::Matrix4 m;
  m.compose(fs::Vector3(e.x, e.y, e.z), q, fs::Vector3(1.0, 1.0, 1.0));

  const fs::Vector3 local[8] = {
      {-hx, -hy, -hz}, {+hx, -hy, -hz}, {+hx, +hy, -hz}, {-hx, +hy, -hz},
      {-hx, -hy, +hz}, {+hx, -hy, +hz}, {+hx, +hy, +hz}, {-hx, +hy, +hz},
  };
  fs::Vector3 world[8];
  for (int i = 0; i < 8; ++i) {
    world[i] = local[i];
    world[i].applyMatrix4(m);
  }

  static constexpr int kIdx[12][3] = {
      {0, 2, 1}, {0, 3, 2},  // -Z
      {4, 5, 6}, {4, 6, 7},  // +Z
      {0, 1, 5}, {0, 5, 4},  // -Y
      {3, 7, 6}, {3, 6, 2},  // +Y
      {0, 4, 7}, {0, 7, 3},  // -X
      {1, 2, 6}, {1, 6, 5},  // +X
  };

  for (const auto& f : kIdx) {
    fs::spatial::Triangle tri;
    tri.v0 = world[f[0]];
    tri.v1 = world[f[1]];
    tri.v2 = world[f[2]];
    tri.objectId = objectId;
    tri.layerMask = fs::spatial::Layer::kWorldStatic;
    tri.materialTag = 1u;
    tris.push_back(tri);
  }
}

}  // namespace

SceneBuilder::SceneBuilder(std::string region, std::string generated)
    : session_(std::move(region), std::move(generated)) {}

const SceneElement* SceneBuilder::findElement(std::string_view id) const {
  for (const auto& e : elements_) {
    if (e.id == id) return &e;
  }
  return nullptr;
}

void SceneBuilder::clear() {
  session_ = EditSession(session_.region, session_.generated, session_.patched);
  elements_.clear();
  bvhDirty_ = true;
}

std::vector<double> SceneBuilder::existingCornersXZ() const {
  std::vector<double> corners;
  corners.reserve(elements_.size() * 8);
  for (const auto& e : elements_) {
    const double hx = 0.5 * e.sx;
    const double hz = 0.5 * e.sz;
    const double c = std::cos(e.yawDeg * kDegToRad);
    const double s = std::sin(e.yawDeg * kDegToRad);
    for (const double sx : {-hx, hx}) {
      for (const double sz : {-hz, hz}) {
        corners.push_back(e.x + sx * c - sz * s);
        corners.push_back(e.z + sx * s + sz * c);
      }
    }
  }
  return corners;
}

std::string SceneBuilder::addElement(SceneElement spec, bool applySnap) {
  if (applySnap && snap_.any()) {
    const auto sn = snapPlace(snap_, spec.x, spec.z, 0.35, existingCornersXZ());
    spec.x = sn.x;
    spec.z = sn.z;
    if (snap_.grid > 0.0) {
      spec.y = std::max(0.5 * spec.sy, snapElevation(spec.y, snap_.grid * 0.5));
    }
  }
  spec.id = session_.newThingId();
  if (spec.name.empty()) {
    spec.name = spec.kind + "_" + spec.id;
  }

  EditOp op;
  op.op = "add";
  op.id = spec.id;
  op.k = "element";
  op.v = elementToJson(spec);

  EditStep step;
  step.label = "ed.step.add";
  step.what = spec.name;
  step.ops.push_back(std::move(op));
  session_.push(std::move(step));
  replaySession();
  return spec.id;
}

bool SceneBuilder::removeElements(const std::vector<std::string>& ids) {
  EditStep step;
  step.label = "ed.step.del";
  std::set<std::string> seen;
  for (const auto& id : ids) {
    if (!seen.insert(id).second) continue;
    const auto* e = findElement(id);
    if (!e || e->locked) continue;
    EditOp op;
    op.op = "del";
    op.t = session_.madeRef("element", id);
    op.was = elementToJson(*e);
    step.ops.push_back(std::move(op));
  }
  if (step.ops.empty()) return false;
  step.what = std::to_string(step.ops.size()) + " element(s)";
  session_.push(std::move(step));
  replaySession();
  return true;
}

bool SceneBuilder::updateElement(
    const std::string& id,
    const SceneElement& updated,
    const std::string& label) {
  const auto* cur = findElement(id);
  if (!cur || cur->locked) return false;
  EditOp op;
  op.op = "set";
  op.t = session_.madeRef("element", id);
  op.was = elementToJson(*cur);
  op.v = elementToJson(updated);

  EditStep step;
  step.label = label;
  step.what = cur->name;
  step.ops.push_back(std::move(op));
  session_.push(std::move(step));
  replaySession();
  return true;
}

std::array<double, 3> SceneBuilder::middleOf(const std::vector<std::string>& ids) const {
  double sx = 0.0, sy = 0.0, sz = 0.0;
  int count = 0;
  for (const auto& id : ids) {
    if (const auto* e = findElement(id)) {
      sx += e->x;
      sy += e->y;
      sz += e->z;
      ++count;
    }
  }
  if (count == 0) return {0.0, 0.0, 0.0};
  const double inv = 1.0 / static_cast<double>(count);
  return {sx * inv, sy * inv, sz * inv};
}

bool SceneBuilder::offsetElements(const std::vector<std::string>& ids, double dx, double dy, double dz) {
  if (std::abs(dx) < 1e-12 && std::abs(dy) < 1e-12 && std::abs(dz) < 1e-12) return false;
  EditStep step;
  step.label = "ed.step.move";
  std::set<std::string> seen;
  for (const auto& id : ids) {
    if (!seen.insert(id).second) continue;
    const auto* e = findElement(id);
    if (!e || e->locked) continue;
    fs::Json patch = fs::Json::makeObject();
    patch.set("x", fs::Json(e->x + dx));
    patch.set("y", fs::Json(std::max(0.0, e->y + dy)));
    patch.set("z", fs::Json(e->z + dz));
    EditOp op;
    op.op = "set";
    op.t = session_.madeRef("element", id);
    op.was = elementToJson(*e);
    op.v = std::move(patch);
    step.ops.push_back(std::move(op));
  }
  if (step.ops.empty()) return false;
  session_.push(std::move(step));
  replaySession();
  return true;
}

bool SceneBuilder::turnElements(const std::vector<std::string>& ids, double degrees) {
  if (std::abs(degrees) < 1e-9) return false;
  const auto mid = middleOf(ids);
  const double rad = degrees * kDegToRad;
  const double c = std::cos(rad);
  const double s = std::sin(rad);

  EditStep step;
  step.label = "ed.step.turn";
  std::set<std::string> seen;
  for (const auto& id : ids) {
    if (!seen.insert(id).second) continue;
    const auto* e = findElement(id);
    if (!e || e->locked) continue;
    const double rx = e->x - mid[0];
    const double rz = e->z - mid[2];
    const double nx = mid[0] + rx * c - rz * s;
    const double nz = mid[2] + rx * s + rz * c;
    fs::Json patch = fs::Json::makeObject();
    patch.set("x", fs::Json(nx));
    patch.set("z", fs::Json(nz));
    patch.set("yaw", fs::Json(e->yawDeg + degrees));
    EditOp op;
    op.op = "set";
    op.t = session_.madeRef("element", id);
    op.was = elementToJson(*e);
    op.v = std::move(patch);
    step.ops.push_back(std::move(op));
  }
  if (step.ops.empty()) return false;
  session_.push(std::move(step));
  replaySession();
  return true;
}

bool SceneBuilder::scaleElements(const std::vector<std::string>& ids, double factor) {
  if (!(factor > 0.05) || std::abs(factor - 1.0) < 1e-9) return false;
  const auto mid = middleOf(ids);
  EditStep step;
  step.label = "ed.step.scale";
  std::set<std::string> seen;
  for (const auto& id : ids) {
    if (!seen.insert(id).second) continue;
    const auto* e = findElement(id);
    if (!e || e->locked) continue;
    fs::Json patch = fs::Json::makeObject();
    patch.set("x", fs::Json(mid[0] + (e->x - mid[0]) * factor));
    patch.set("y", fs::Json(std::max(0.01, mid[1] + (e->y - mid[1]) * factor)));
    patch.set("z", fs::Json(mid[2] + (e->z - mid[2]) * factor));
    patch.set("sx", fs::Json(std::max(0.02, e->sx * factor)));
    patch.set("sy", fs::Json(std::max(0.02, e->sy * factor)));
    patch.set("sz", fs::Json(std::max(0.02, e->sz * factor)));
    EditOp op;
    op.op = "set";
    op.t = session_.madeRef("element", id);
    op.was = elementToJson(*e);
    op.v = std::move(patch);
    step.ops.push_back(std::move(op));
  }
  if (step.ops.empty()) return false;
  session_.push(std::move(step));
  replaySession();
  return true;
}

bool SceneBuilder::nameGroup(const std::vector<std::string>& ids, const std::string& groupName) {
  EditStep step;
  step.label = "ed.step.group";
  step.what = groupName;
  std::set<std::string> seen;
  for (const auto& id : ids) {
    if (!seen.insert(id).second) continue;
    const auto* e = findElement(id);
    if (!e) continue;
    fs::Json patch = fs::Json::makeObject();
    patch.set("group", fs::Json(groupName));
    EditOp op;
    op.op = "set";
    op.t = session_.madeRef("element", id);
    op.was = elementToJson(*e);
    op.v = std::move(patch);
    step.ops.push_back(std::move(op));
  }
  if (step.ops.empty()) return false;
  session_.push(std::move(step));
  replaySession();
  return true;
}

std::vector<std::string> SceneBuilder::groupMembers(const std::string& groupName) const {
  std::vector<std::string> out;
  if (groupName.empty()) return out;
  for (const auto& e : elements_) {
    if (e.groupName == groupName) out.push_back(e.id);
  }
  return out;
}

std::vector<std::string> SceneBuilder::selectWithGroup(const std::string& id) const {
  const auto* e = findElement(id);
  if (!e) return {};
  if (e->groupName.empty()) return {e->id};
  auto members = groupMembers(e->groupName);
  // Keep clicked element first as in DriveSim `selectGroup`
  auto it = std::find(members.begin(), members.end(), id);
  if (it != members.end() && it != members.begin()) {
    std::iter_swap(members.begin(), it);
  }
  return members;
}

std::vector<DimensionLine> SceneBuilder::measureDimensions(
    const std::string& id,
    double reachMetres) const {
  std::vector<DimensionLine> dims;
  const auto* src = findElement(id);
  if (!src) return dims;

  // 1. Ground elevation clearance from element bottom face to y = 0
  const double bottomY = std::max(0.0, src->y - 0.5 * src->sy);
  if (bottomY <= reachMetres) {
    DimensionLine g;
    g.kind = "ground";
    g.x1 = src->x;
    g.y1 = bottomY;
    g.z1 = src->z;
    g.x2 = src->x;
    g.y2 = 0.0;
    g.z2 = src->z;
    g.metres = bottomY;
    g.targetLabel = "ground";
    dims.push_back(std::move(g));
  }

  // 2. Nearest neighbor center-to-center distance within reach
  double bestDist = reachMetres;
  const SceneElement* nearest = nullptr;
  for (const auto& other : elements_) {
    if (other.id == src->id) continue;
    const double d = std::sqrt(
        (other.x - src->x) * (other.x - src->x) +
        (other.y - src->y) * (other.y - src->y) +
        (other.z - src->z) * (other.z - src->z));
    if (d <= bestDist) {
      bestDist = d;
      nearest = &other;
    }
  }
  if (nearest != nullptr) {
    DimensionLine n;
    n.kind = "neighbor";
    n.x1 = src->x;
    n.y1 = src->y;
    n.z1 = src->z;
    n.x2 = nearest->x;
    n.y2 = nearest->y;
    n.z2 = nearest->z;
    n.metres = bestDist;
    n.targetLabel = nearest->name;
    dims.push_back(std::move(n));
  }

  return dims;
}

bool SceneBuilder::undo() {
  if (!session_.undo()) return false;
  replaySession();
  return true;
}

bool SceneBuilder::redo() {
  if (!session_.redo()) return false;
  replaySession();
  return true;
}

std::string SceneBuilder::exportPatchJson(bool compacted, const std::string& game) const {
  const auto d = session_.doc(compacted, game);
  return patchDocToText(*d);
}

bool SceneBuilder::importPatchJson(std::string_view jsonText, std::string* err) {
  EditPatchDoc parsed;
  if (!patchDocFromText(jsonText, parsed, err)) return false;
  session_.adopt(parsed);
  replaySession();
  return true;
}

void SceneBuilder::replaySession() {
  elements_.clear();
  const auto activeOps = session_.ops();
  for (const auto& op : activeOps) {
    if (op.op == "add" && (op.k == "element" || op.k.empty())) {
      SceneElement e;
      e.id = op.id;
      applyJsonToElement(e, op.v);
      if (e.name.empty()) e.name = e.kind + "_" + e.id;
      elements_.push_back(std::move(e));
    } else if (op.op == "set") {
      const std::string targetId = extractElementId(op.t);
      for (auto& e : elements_) {
        if (e.id == targetId) {
          applyJsonToElement(e, op.v);
          break;
        }
      }
    } else if (op.op == "del") {
      const std::string targetId = extractElementId(op.t);
      elements_.erase(
          std::remove_if(elements_.begin(), elements_.end(),
                         [&](const SceneElement& e) { return e.id == targetId; }),
          elements_.end());
    }
  }
  bvhDirty_ = true;
}

void SceneBuilder::ensureBvh() const {
  if (!bvhDirty_) return;
  bvhObjectIds_.clear();
  std::vector<fs::spatial::Triangle> tris;
  tris.reserve(elements_.size() * 12);
  for (std::size_t i = 0; i < elements_.size(); ++i) {
    bvhObjectIds_.push_back(elements_[i].id);
    appendOrientedBoxTriangles(tris, elements_[i], static_cast<std::uint64_t>(i));
  }
  bvh_.build(tris);
  bvhDirty_ = false;
}

PickResult SceneBuilder::pickElement(
    const fs::Vector3& origin,
    const fs::Vector3& dir,
    double maxDist) const {
  ensureBvh();
  PickResult out;
  if (bvh_.empty()) return out;

  fs::spatial::RayQuery q;
  q.origin = origin;
  q.dir = dir;
  q.dir.normalize();
  q.tMin = 1e-4;
  q.tMax = std::max(0.1, maxDist);
  q.layerMask = fs::spatial::Layer::kAll;
  q.backfaceCull = false;

  const auto hit = bvh_.raycast(q);
  if (hit.hit && hit.objectId < bvhObjectIds_.size()) {
    out.hit = true;
    out.elementId = bvhObjectIds_[static_cast<std::size_t>(hit.objectId)];
    out.distance = hit.t;
    out.point = hit.point;
    out.normal = hit.normal;
  }
  return out;
}

}  // namespace fs::worldedit
