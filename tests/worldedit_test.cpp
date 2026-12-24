// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file worldedit_test.cpp
 * @brief Unit tests for Progressive Engine's `pe_worldedit` layer (migrated DriveSim
 *        4-mode EditCamera, SnapSettings, EditPatchDoc, EditSession undo/redo, and
 *        BVH-accelerated 3D SceneBuilder).
 */

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "worldedit/camera.h"
#include "worldedit/patch_doc.h"
#include "worldedit/scene_builder.h"
#include "worldedit/session.h"
#include "worldedit/snap.h"

namespace {

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

bool approx(double a, double b, double eps = 1e-4) {
  return std::abs(a - b) <= eps;
}

void testEditCameraModes() {
  fs::worldedit::EditCamera cam;
  cam.lookAt(0.0, 0.0, 0.0, 0.0, 10.0, 10.0);
  CHECK(std::strcmp(cam.mode(), "orbit") == 0, "default mode is orbit");
  CHECK(approx(cam.fov(), 50.0), "orbit fov is 50 deg");

  double ex = 0, ey = 0, ez = 0;
  cam.eye(ex, ey, ez);
  CHECK(approx(ey, 10.0, 1e-2) && approx(ez, 10.0, 1e-2), "lookAt eye restored (%.3f, %.3f)", ey, ez);

  cam.setMode("top");
  CHECK(std::strcmp(cam.mode(), "top") == 0 && approx(cam.fov(), 30.0), "top mode active");

  cam.setMode("fly");
  CHECK(std::strcmp(cam.mode(), "fly") == 0 && approx(cam.fov(), 60.0), "fly mode active");
  cam.zoom(0.5);  // flies forward

  cam.setMode("walk");
  CHECK(std::strcmp(cam.mode(), "walk") == 0, "walk mode active");
  cam.settle([](double, double) { return 2.5; });
  cam.eye(ex, ey, ez);
  CHECK(approx(ey, 2.5 + fs::worldedit::EditCamera::kEyeHeight, 1e-3),
        "walk settle keeps eye at ground + 1.7m (got %.3f)", ey);

  auto peCam = fs::perspectiveCamera(45.0, 1.5, 0.1, 500.0);
  cam.applyTo(*peCam, 16.0 / 9.0);
  CHECK(approx(peCam->fov, 60.0) && approx(peCam->position.y, ey, 1e-3), "applyTo updates fs::Camera");
}

void testSnapEngine() {
  fs::worldedit::SnapSettings s;
  s.grid = 0.5;
  s.corners = true;
  s.nodes = true;
  s.lines = true;
  s.edges = true;

  const std::string json = s.toText();
  const auto restored = fs::worldedit::SnapSettings::fromText(json);
  CHECK(approx(restored.grid, 0.5) && restored.corners && restored.lines && restored.edges,
        "SnapSettings JSON round-trip");

  // Priority 1: Node hook wins over grid & corners
  fs::worldedit::SnapHooks hooks;
  hooks.nearestNode = [](double, double, double) -> std::optional<fs::worldedit::SnapPoint> {
    return fs::worldedit::SnapPoint{1.23, 4.56};
  };
  auto res = fs::worldedit::snapPlace(s, 1.30, 4.50, 0.5, {1.25, 4.55}, {}, &hooks);
  CHECK(std::strcmp(res.to, "node") == 0 && approx(res.x, 1.23) && approx(res.z, 4.56),
        "node snap priority");

  // Priority 2: Corner snap wins over grid
  res = fs::worldedit::snapPlace(s, 2.08, 3.04, 0.3, {2.0, 3.0});
  CHECK(std::strcmp(res.to, "corner") == 0 && approx(res.x, 2.0) && approx(res.z, 3.0),
        "corner snap priority");

  // Priority 3: Offset edge snap
  fs::worldedit::SnapHooks segHooks;
  segHooks.nearbySegments = [](double, double, double) {
    return std::vector<fs::worldedit::SnapSegment>{{0.0, 0.0, 10.0, 0.0, 2.0}};
  };
  s.lines = false;
  res = fs::worldedit::snapPlace(s, 5.0, 2.15, 0.4, {}, {}, &segHooks);
  CHECK(std::strcmp(res.to, "edge") == 0 && approx(res.x, 5.0) && approx(res.z, 2.0),
        "offset edge snap (got %s %.2f %.2f)", res.to, res.x, res.z);

  // Priority 4: Grid fallback
  res = fs::worldedit::snapPlace(s, 1.62, -0.88, 0.2);
  CHECK(std::strcmp(res.to, "grid") == 0 && approx(res.x, 1.5) && approx(res.z, -1.0),
        "grid fallback (got %.2f %.2f)", res.x, res.z);
}

void testPatchCompactionAndSession() {
  fs::worldedit::EditSession sess("test_lab", "pe-1");
  const std::string id1 = sess.newThingId();
  const std::string id2 = sess.newThingId();

  fs::worldedit::EditStep s1;
  s1.label = "ed.step.add";
  fs::worldedit::EditOp add1;
  add1.op = "add";
  add1.id = id1;
  add1.k = "element";
  add1.v = fs::Json::makeObject();
  add1.v.set("x", fs::Json(1.0));
  s1.ops.push_back(add1);
  sess.push(s1);

  fs::worldedit::EditStep s2;
  s2.label = "ed.step.move";
  fs::worldedit::EditOp set1;
  set1.op = "set";
  set1.t = sess.madeRef("element", id1);
  set1.v = fs::Json::makeObject();
  set1.v.set("x", fs::Json(3.5));
  s2.ops.push_back(set1);
  sess.push(s2);

  fs::worldedit::EditStep s3;
  s3.label = "ed.step.add";
  fs::worldedit::EditOp add2;
  add2.op = "add";
  add2.id = id2;
  add2.k = "element";
  add2.v = fs::Json::makeObject();
  add2.v.set("x", fs::Json(9.0));
  s3.ops.push_back(add2);
  sess.push(s3);

  fs::worldedit::EditStep s4;
  s4.label = "ed.step.del";
  fs::worldedit::EditOp del2;
  del2.op = "del";
  del2.t = sess.madeRef("element", id2);
  s4.ops.push_back(del2);
  sess.push(s4);

  const auto compacted = sess.doc(true, "MaterialSimulator");
  CHECK(compacted->ops.size() == 1u, "compaction folds set into add and cancels add+del (got %zu)", compacted->ops.size());
  CHECK(approx(compacted->ops[0].v.at("x").asNum(), 3.5), "compacted x == 3.5");

  const std::string text = fs::worldedit::patchDocToText(*compacted);
  fs::worldedit::EditPatchDoc parsed;
  std::string err;
  CHECK(fs::worldedit::patchDocFromText(text, parsed, &err), "patchDocFromText succeeded (%s)", err.c_str());
  CHECK(parsed.ops.size() == 1u && approx(parsed.ops[0].v.at("x").asNum(), 3.5), "patch JSON round-trip intact");

  CHECK(sess.undo() != nullptr && sess.canRedo(), "undo works");
  const std::string sessJson = sess.toText();
  fs::worldedit::EditSession restored("test_lab", "pe-1");
  CHECK(restored.fromText(sessJson) && restored.cursor == sess.cursor, "EditSession toText/fromText round-trip");
}

void testSceneBuilderGroupsDimensionsAndBvh() {
  fs::worldedit::SceneBuilder builder("mat_lab", "pe-worldedit-1");
  builder.snap().grid = 0.5;
  builder.snap().corners = false;

  fs::worldedit::SceneElement col1;
  col1.kind = "column";
  col1.materialId = "concrete_c30_37";
  col1.x = 0.08;
  col1.y = 1.5;
  col1.z = 0.0;
  col1.sx = 0.4;
  col1.sy = 3.0;
  col1.sz = 0.4;
  const std::string c1 = builder.addElement(col1, true);

  fs::worldedit::SceneElement col2 = col1;
  col2.x = 4.0;
  const std::string c2 = builder.addElement(col2, true);

  CHECK(builder.elements().size() == 2u, "two columns added");
  CHECK(approx(builder.findElement(c1)->x, 0.0), "column 1 snapped to grid x=0.0");

  CHECK(builder.nameGroup({c1, c2}, "portal_frame"), "group assigned");
  const auto sel = builder.selectWithGroup(c2);
  CHECK(sel.size() == 2u && sel[0] == c2, "selectWithGroup expands group with clicked element first");

  // Offset & rotate group
  CHECK(builder.offsetElements(sel, 1.0, 0.0, 0.0), "group offset applied");
  CHECK(approx(builder.findElement(c1)->x, 1.0) && approx(builder.findElement(c2)->x, 5.0), "columns translated +1m X");

  CHECK(builder.turnElements(sel, 90.0), "group rotated 90 deg around centroid");
  const auto midAfter = builder.middleOf(sel);
  CHECK(approx(midAfter[0], 3.0, 1e-3), "group centroid X preserved after rotation");

  // Dimensions
  const auto dims = builder.measureDimensions(c1, 10.0);
  CHECK(dims.size() == 2u, "measured ground + nearest neighbor dimension lines (got %zu)", dims.size());

  // BVH Ray picking directly against rotated column 1 (from +X, unobstructed) and column 2 (front occluder from +Z)
  const auto* e1 = builder.findElement(c1);
  const auto pick = builder.pickElement(fs::Vector3(e1->x + 5.0, e1->y, e1->z), fs::Vector3(-1.0, 0.0, 0.0));
  CHECK(pick.hit && pick.elementId == c1, "BVH raycast picked rotated column 1 from +X");
  const auto pickFront = builder.pickElement(fs::Vector3(e1->x, e1->y, e1->z + 6.0), fs::Vector3(0.0, 0.0, -1.0));
  CHECK(pickFront.hit && pickFront.elementId == c2, "BVH raycast picked occluding front column 2 from +Z");

  // Undo & redo & patch export/import round-trip
  CHECK(builder.undo(), "undo rotation");
  CHECK(approx(builder.findElement(c1)->x, 1.0), "undo restored pre-rotation coordinates");
  CHECK(builder.redo(), "redo rotation");

  const std::string patchJson = builder.exportPatchJson(true, "MaterialSimulator");
  fs::worldedit::SceneBuilder cloneBuilder("mat_lab", "pe-worldedit-1");
  std::string err;
  CHECK(cloneBuilder.importPatchJson(patchJson, &err), "importPatchJson succeeded (%s)", err.c_str());
  CHECK(cloneBuilder.elements().size() == 2u, "cloned scene has 2 elements after patch import");
}

}  // namespace

int main() {
  testEditCameraModes();
  testSnapEngine();
  testPatchCompactionAndSession();
  testSceneBuilderGroupsDimensionsAndBvh();

  if (failures > 0) {
    std::printf("worldedit_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("worldedit_test: OK\n");
  return 0;
}
