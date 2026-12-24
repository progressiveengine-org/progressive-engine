// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine core platform
/**
 * Unit tests for generic 3D wireframe DebugDrawer.
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <vector>

#include "engine/debug_draw.h"

using namespace fs;

namespace {

bool near(double a, double b, double eps = 1e-5) {
  return std::fabs(a - b) <= eps;
}

void testConstructor() {
  DebugDrawer dd;
  assert(dd.isEnabled());
  const auto& root = dd.rootGroup();
  assert(root != nullptr);
  assert(root->name == "pe_debug_drawer");
  assert(root->visible);
  assert(root->children.size() == 2u);
  assert(dd.solidSegmentCount() == 0u);
  assert(dd.xraySegmentCount() == 0u);

  auto solid = std::dynamic_pointer_cast<LineSegments>(root->children[0]);
  auto xray = std::dynamic_pointer_cast<LineSegments>(root->children[1]);
  assert(solid != nullptr && solid->type == ObjectType::LineSegments);
  assert(xray != nullptr && xray->type == ObjectType::LineSegments);

  assert(!solid->frustumCulled);
  assert(solid->renderOrder == 950);
  assert(!solid->visible);
  assert(solid->material != nullptr);
  assert(solid->material->type == MaterialType::Line);
  assert(solid->material->vertexColors);
  assert(solid->material->depthTest);
  assert(!solid->material->depthWrite);

  assert(!xray->frustumCulled);
  assert(xray->renderOrder == 960);
  assert(!xray->visible);
  assert(xray->material != nullptr);
  assert(xray->material->type == MaterialType::Line);
  assert(xray->material->vertexColors);
  assert(!xray->material->depthTest);
  assert(!xray->material->depthWrite);
  assert(xray->material->transparent);
  assert(near(xray->material->opacity, 0.85));

  assert(solid->geometry != nullptr);
  assert(xray->geometry != nullptr);
  assert(solid->geometry->position() != nullptr);
  assert(solid->geometry->position()->itemSize == 3);
  assert(solid->geometry->color() != nullptr);
  assert(solid->geometry->color()->itemSize == 3);
  assert(xray->geometry->position() != nullptr);
  assert(xray->geometry->position()->itemSize == 3);
  assert(xray->geometry->color() != nullptr);
  assert(xray->geometry->color()->itemSize == 3);
}

void testSceneAndToggle() {
  DebugDrawer dd;
  dd.attachToScene(nullptr);
  assert(dd.rootGroup()->parent == nullptr);

  auto scene = make<Scene>();
  dd.attachToScene(scene);
  assert(dd.rootGroup()->parent == scene.get());
  assert(scene->children.size() == 1u);
  assert(scene->children[0] == dd.rootGroup());

  dd.setEnabled(false);
  assert(!dd.isEnabled());
  assert(!dd.rootGroup()->visible);

  dd.setEnabled(true);
  assert(dd.isEnabled());
  assert(dd.rootGroup()->visible);
}

void testPrimitivesAndFlush() {
  DebugDrawer dd;
  const Color red(1.0, 0.0, 0.0);
  const Color blue(0.0, 0.5, 1.0);

  const auto root = dd.rootGroup();
  auto solid = std::dynamic_pointer_cast<LineSegments>(root->children[0]);
  auto xray = std::dynamic_pointer_cast<LineSegments>(root->children[1]);
  assert(solid != nullptr && solid->geometry != nullptr);
  assert(xray != nullptr && xray->geometry != nullptr);

  const uint32_t solid_pos_ver = solid->geometry->position()->version;
  const uint32_t solid_col_ver = solid->geometry->color()->version;
  const uint32_t xray_pos_ver = xray->geometry->position()->version;
  const uint32_t xray_col_ver = xray->geometry->color()->version;

  dd.beginFrame();

  // Solid channel.
  dd.addLine(Vector3(0, 0, 0), Vector3(1, 2, 3), red, false);                      // 1
  dd.addBox(Vector3(0, 0, 0), Vector3(2, 4, 6), blue, false);                      // 12
  dd.addCross(Vector3(1, 1, 1), 0.5, red, false);                                  // 3
  dd.addSphere(Vector3(0, 0, 0), 1.0, blue, 8, false);                             // 3 * 8 = 24
  dd.addCapsule(Vector3(0, 0, 0), Vector3(0, 2, 0), 0.5, red, 12, false);          // 2*12 + 4 + 4*6 = 52
  dd.addPath({Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(2, 1, 0)}, blue, 0.12, false);  // 2 + 3 = 5

  // X-ray channel.
  dd.addLine(Vector3(0, 0, 0), Vector3(0, 1, 0), red, true);                       // 1
  dd.addCross(Vector3(0, 0, 0), 0.25, blue, true);                                 // 3
  dd.addBox(Vector3(-1, -1, -1), Vector3(1, 1, 1), red, true);                     // 12
  dd.addSphere(Vector3(0, 0, 0), 0.5, blue, 6, true);                              // 3 * 6 = 18
  dd.addCapsule(Vector3(0, 0, 0), Vector3(1, 0, 0), 0.2, red, 8, true);            // 2*8 + 4 + 4*4 = 36
  dd.addPath({Vector3(0, 0, 0), Vector3(0, 0, 2)}, red, 0.1, true);                // 1 + 2 = 3

  constexpr size_t kExpectedSolidSegs = 1u + 12u + 3u + 24u + 52u + 5u;
  constexpr size_t kExpectedXraySegs = 1u + 3u + 12u + 18u + 36u + 3u;
  assert(dd.solidSegmentCount() == kExpectedSolidSegs);
  assert(dd.xraySegmentCount() == kExpectedXraySegs);

  dd.flush();

  assert(root->visible);
  assert(solid->visible);
  assert(xray->visible);

  const AttrPtr solid_pos = solid->geometry->position();
  const AttrPtr solid_col = solid->geometry->color();
  const AttrPtr xray_pos = xray->geometry->position();
  const AttrPtr xray_col = xray->geometry->color();
  assert(solid_pos != nullptr && solid_col != nullptr);
  assert(xray_pos != nullptr && xray_col != nullptr);

  assert(solid_pos->count() == kExpectedSolidSegs * 2u);
  assert(solid_col->count() == kExpectedSolidSegs * 2u);
  assert(solid_pos->f32.size() == kExpectedSolidSegs * 6u);
  assert(solid_col->f32.size() == kExpectedSolidSegs * 6u);
  assert(solid->geometry->drawRange.count == static_cast<int>(kExpectedSolidSegs * 2u));

  assert(xray_pos->count() == kExpectedXraySegs * 2u);
  assert(xray_col->count() == kExpectedXraySegs * 2u);
  assert(xray_pos->f32.size() == kExpectedXraySegs * 6u);
  assert(xray_col->f32.size() == kExpectedXraySegs * 6u);
  assert(xray->geometry->drawRange.count == static_cast<int>(kExpectedXraySegs * 2u));

  assert(solid_pos->version > solid_pos_ver);
  assert(solid_col->version > solid_col_ver);
  assert(xray_pos->version > xray_pos_ver);
  assert(xray_col->version > xray_col_ver);

  // First solid segment matches the first addLine call.
  assert(near(solid_pos->getX(0), 0.0));
  assert(near(solid_pos->getY(0), 0.0));
  assert(near(solid_pos->getZ(0), 0.0));
  assert(near(solid_pos->getX(1), 1.0));
  assert(near(solid_pos->getY(1), 2.0));
  assert(near(solid_pos->getZ(1), 3.0));
  assert(near(solid_col->getX(0), 1.0));
  assert(near(solid_col->getY(0), 0.0));
  assert(near(solid_col->getZ(0), 0.0));

  // First xray segment matches the first xray addLine call.
  assert(near(xray_pos->getX(0), 0.0));
  assert(near(xray_pos->getY(0), 0.0));
  assert(near(xray_pos->getZ(0), 0.0));
  assert(near(xray_pos->getX(1), 0.0));
  assert(near(xray_pos->getY(1), 1.0));
  assert(near(xray_pos->getZ(1), 0.0));

  // Empty next frame resets visibility and attribute counts cleanly.
  dd.beginFrame();
  assert(dd.solidSegmentCount() == 0u);
  assert(dd.xraySegmentCount() == 0u);
  dd.flush();
  assert(root->visible);
  assert(!solid->visible);
  assert(!xray->visible);
  assert(solid_pos->count() == 0u);
  assert(solid_col->count() == 0u);
  assert(xray_pos->count() == 0u);
  assert(xray_col->count() == 0u);

  // Disabled root stays hidden across flush.
  dd.setEnabled(false);
  dd.flush();
  assert(!root->visible);
  dd.setEnabled(true);
}

void testGuards() {
  DebugDrawer dd;
  const Color white(1.0, 1.0, 1.0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  dd.beginFrame();
  dd.addLine(Vector3(nan, 0, 0), Vector3(1, 0, 0), white);
  dd.addLine(Vector3(0, 0, 0), Vector3(inf, 0, 0), white);
  dd.addLine(Vector3(0, 0, 0), Vector3(1, 0, 0), Color(nan, 0, 0));
  dd.addCross(Vector3(0, 0, 0), inf, white);
  dd.addCross(Vector3(0, 0, 0), 0.0, white);
  dd.addBox(Vector3(nan, 0, 0), Vector3(1, 1, 1), white);
  dd.addSphere(Vector3(0, 0, 0), 1.0, white, 3);
  dd.addSphere(Vector3(0, 0, 0), -1.0, white, 8);
  dd.addSphere(Vector3(0, 0, 0), nan, white, 8);
  dd.addCapsule(Vector3(0, 0, 0), Vector3(0, 1, 0), 0.5, white, 3);
  dd.addCapsule(Vector3(0, 0, 0), Vector3(0, 1, 0), -0.5, white, 8);
  dd.addPath({Vector3(nan, 0, 0)}, white);
  dd.addPath({}, white);

  assert(dd.solidSegmentCount() == 0u);
  assert(dd.xraySegmentCount() == 0u);
  dd.flush();

  auto solid = std::dynamic_pointer_cast<LineSegments>(dd.rootGroup()->children[0]);
  auto xray = std::dynamic_pointer_cast<LineSegments>(dd.rootGroup()->children[1]);
  assert(solid != nullptr && xray != nullptr);
  assert(!solid->visible);
  assert(!xray->visible);
  assert(solid->geometry->position()->count() == 0u);
  assert(xray->geometry->position()->count() == 0u);

  // Degenerate capsule (a == b) falls back to a sphere wireframe.
  dd.beginFrame();
  dd.addCapsule(Vector3(1, 2, 3), Vector3(1, 2, 3), 0.5, white, 6, false);
  assert(dd.solidSegmentCount() == 3u * 6u);
}

}  // namespace

int main() {
  testConstructor();
  testSceneAndToggle();
  testPrimitivesAndFlush();
  testGuards();
  std::printf("debug_draw: all checks passed\n");
  return 0;
}
