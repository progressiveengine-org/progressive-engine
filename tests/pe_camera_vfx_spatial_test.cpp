// SPDX-License-Identifier: AGPL-3.0-only
// LINK: spatial geo engine core platform
/**
 * Standalone Progressive Engine unit tests for Wave 3 cameras, VFX, spatial streaming,
 * and geolocation bounds (`engine/flycam.h`, `engine/menucam.h`, `engine/skidmarks.h`,
 * `engine/wheelfx.h`, `spatial/grid.h`, `spatial/mappack.h`, `spatial/regiontiles.h`,
 * `geo/geolocate.h`).
 */
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "engine/flycam.h"
#include "engine/menucam.h"
#include "engine/skidmarks.h"
#include "engine/wheelfx.h"
#include "geo/geolocate.h"
#include "spatial/grid.h"
#include "spatial/mappack.h"
#include "spatial/regiontiles.h"

using namespace fs;

namespace {

bool near(double a, double b, double eps = 1e-6) { return std::fabs(a - b) <= eps; }

void testCameras() {
  FlyCam fc;
  fc.start(0.0, 20.0, 0.0, 0.0, 0.0, -1.0);
  assert(fc.ready);
  const double v0 = fc.speed();
  FlyInput in;
  in.keyFwd = 0.5;
  in.speed = 1.0;
  const bool stepChanged = fc.update(0.5, in, [](double, double) { return 0.0; });
  assert(stepChanged && fc.speed() > v0);
  assert(fc.z < -1.0 && fc.y >= 1.0);

  SmartMenuCam mc;
  MenuCamTarget target;
  target.center = Vector3(0.0, 1.0, 0.0);
  target.anchors = {Vector3(0.0, 1.2, -2.0), Vector3(0.0, 1.2, 0.0), Vector3(0.0, 1.2, 2.0)};
  MenuCamObstacles obs;
  obs.walls.push_back(MenuCamObstacles::WallSeg{-10.0, -5.0, 10.0, -5.0, 0.0, 12.0});
  const MenuCamPose pose = mc.update(0.5, 0.016, target, obs);
  assert(mc.analyzed());
  assert(std::isfinite(pose.position.x) && std::isfinite(pose.position.y) && std::isfinite(pose.position.z));
  assert(pose.visibility > 0.0);
}

void testSkidMarksAndWheelFx() {
  SkidMarks sm;
  assert(sm.mesh != nullptr && sm.count() == 0);
  std::array<WheelState, 4> wh{};
  for (int i = 0; i < 4; ++i) {
    wh[i].contact = true;
    wh[i].hx = (i % 2 ? 0.8 : -0.8);
    wh[i].hy = 0.32;
    wh[i].hz = (i < 2 ? -1.3 : 1.3);
    wh[i].skid = 0.9;
  }
  SkidMarks::Wheels w;
  w.wheels = &wh;
  w.speed = 15.0;
  sm.update(0.0, w, nullptr);
  for (int step = 1; step <= 4; ++step) {
    for (int i = 0; i < 4; ++i) wh[i].hz -= 0.6;
    sm.update(step * 0.05, w, nullptr);
  }
  assert(sm.count() > 0);
  sm.clear();
  assert(sm.count() == 0);

  WheelFx fx(200);
  assert(fx.points != nullptr && fx.count() == 0);
  assert(WheelFx::smokeRate(0.9, 0.0) > 10.0);
  assert(WheelFx::dustRate(15.0, 0.3, 0.0, 0.0) > 5.0);
  assert(WheelFx::sprayRate(20.0, 0.8) > 5.0);
  WheelFx::Input fin;
  fin.speed = 18.0;
  for (int i = 0; i < 4; ++i) {
    fin.wheels[i].contact = true;
    fin.wheels[i].slide = 0.95;
    fin.wheels[i].hard = true;
  }
  for (int i = 0; i < 10; ++i) fx.update(0.05, &fin);
  assert(fx.count(0) > 0);
  fx.clear();
  assert(fx.count() == 0);
}

void testSpatialAndGeo() {
  assert(gridIndex(0.0, TILE) == 400);
  assert(near(gridStart(400, TILE), 0.0));

  const std::vector<uint8_t> raw = {0x00, 0x11, 0x22, 0xFF, 0x5A};
  const std::string b64 = base64Encode(raw);
  assert(base64Decode(b64) == raw);

  GridSet gs = GridSet::of({{400, 399}, {402, 401}});
  assert(gs.has(400, 399) && gs.has(402, 401) && !gs.has(401, 400));
  const GridSet restored = GridSet::from(gs.toJSON());
  assert(restored.has(400, 399) && restored.has(402, 401) && !restored.has(401, 400));

  PackInfo pi;
  pi.id = "testpack";
  pi.name = "test.tar";
  MapPack pack(pi, {{"map.json", {0.0, 128.0}}});
  assert(pack.has("map.json") && !pack.has("missing.json"));

  RegionTiles rt("https://example.test/parts/", "https://example.test/assets/");
  assert(rt.count() == 0u && !rt.has("400_400"));

  const MapBounds bounds{-100.0, 100.0, -200.0, 200.0};
  assert(onMap(0.0, 0.0, bounds));
  assert(!onMap(150.0, 0.0, bounds));
  assert(onMap(105.0, 0.0, bounds, 10.0));
}

}  // namespace

int main() {
  testCameras();
  testSkidMarksAndWheelFx();
  testSpatialAndGeo();
  std::printf("pe_camera_vfx_spatial_test: all checks passed\n");
  return 0;
}
