// SPDX-License-Identifier: AGPL-3.0-only
// LINK: water engine core platform
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "engine/renderer.h"
#include "platform/glhost.h"
#include "water/sierra_boats.h"
#include "water/sierra_water.h"

#define CHECK(cond)                                                                         \
  do {                                                                                      \
    if (!(cond)) {                                                                          \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      std::abort();                                                                         \
    }                                                                                       \
  } while (0)

using namespace fs;
using namespace fs::sierra::boats;

static void testTwoBoneIK() {
  // Verify exact analytical 2-bone arm IK precision across a wide grid of targets.
  const double L1 = 0.307, L2 = 0.336;
  const Vector3 shoulder(0.199, 0.592, -0.174);
  double worstErr = 0.0;
  for (int i = 0; i < 64; i++) {
    const double a = static_cast<double>(i) * 6.2831853 / 64.0;
    const Vector3 target(0.22 + 0.14 * std::cos(a), 0.48 + 0.12 * std::sin(a), 0.26 + 0.08 * std::sin(2.0 * a));
    const TwoBoneIKResult ik = solveTwoBoneIK(shoulder, target, L1, L2, Vector3(0.92, -0.94, -0.58), 1.0, true);
    CHECK(std::isfinite(ik.elbow.x) && std::isfinite(ik.elbow.y) && std::isfinite(ik.elbow.z));
    const double dUpper = ik.shoulder.distanceTo(ik.elbow);
    const double dLower = ik.elbow.distanceTo(target);
    CHECK(std::fabs(dUpper - L1) < 1e-4);
    CHECK(std::fabs(dLower - L2) < 1e-4);
    CHECK(ik.gripError < 0.001);  // < 1.0 mm!
    worstErr = std::max(worstErr, ik.gripError);
  }
  std::printf("[sierra_boats_test] 2-bone IK worst grip error = %.4f mm (PASS)\n", worstErr * 1000.0);
}

static void testKayakCadenceAndIK() {
  auto sunDir = uniform(Vector3(0.35, 0.55, 0.75).normalize());
  KayakSim kayak(sunDir);
  const double datumY = 136.63;
  kayak.reset(7000.0, -4580.0, 0.4, 2.5, datumY);
  kayak.setWaypoints({{7030.0, -4550.0, 2.6}, {7060.0, -4580.0, 2.6}, {7030.0, -4610.0, 2.6}, {7000.0, -4580.0, 2.6}}, true);

  double simT = 0.0;
  auto surf = [&](double wx, double wz, double lead) -> double {
    return datumY + 0.04 * std::sin(wx * 0.45 + (simT + lead) * 1.8) + 0.025 * std::cos(wz * 0.62 - (simT + lead) * 2.1);
  };
  auto flow = [](double, double) -> FlowSample { return {0.05, -0.02, 2.8}; };

  double maxIkErr = 0.0;
  double minCadence = 1e9, maxCadence = 0.0;
  double maxBladeWet = 0.0;
  int wetFrames = 0;
  const double dt = 1.0 / 60.0;
  for (int i = 0; i < 600; i++) {
    kayak.step(dt, datumY, surf, flow);
    simT += dt;
    const WakeCraftState& st = kayak.wakeState();
    CHECK(std::isfinite(st.x) && std::isfinite(st.y) && std::isfinite(st.z));
    CHECK(std::isfinite(st.pitch) && std::isfinite(st.roll) && std::isfinite(st.yaw));
    CHECK(std::fabs(st.y - datumY) < 0.35);
    CHECK(std::fabs(st.pitch) < 0.35 && std::fabs(st.roll) < 0.35);
    maxIkErr = std::max(maxIkErr, kayak.maxHandIkError());
    if (i > 60) {
      minCadence = std::min(minCadence, kayak.strokeCadenceHz());
      maxCadence = std::max(maxCadence, kayak.strokeCadenceHz());
    }
    maxBladeWet = std::max(maxBladeWet, st.bladeWet);
    if (st.bladeWet > 0.15) wetFrames++;
  }
  CHECK(maxIkErr < 0.0025);  // < 2.5 mm grip error across entire 10 s cruise!
  CHECK(minCadence >= 0.35 && maxCadence <= 0.65);  // realistic calm touring cadence (~0.48 Hz, NOT 2.5 Hz!)
  CHECK(maxBladeWet > 0.4 && wetFrames > 80);       // blade genuinely dips into water on every stroke!
  std::printf("[sierra_boats_test] Kayak 10s cruise: maxIkErr=%.4f mm cadence=[%.3f, %.3f] Hz wetFrames=%d (PASS)\n",
              maxIkErr * 1000.0, minCadence, maxCadence, wetFrames);
}

static void testLaunchHydrodynamicsAndIK() {
  auto sunDir = uniform(Vector3(0.35, 0.55, 0.75).normalize());
  LaunchSim launch(sunDir);
  const double datumY = 136.63;
  launch.reset(7000.0, -4580.0, 0.2, 7.5, datumY);
  launch.setWaypoints({{7070.0, -4540.0, 8.5}, {7110.0, -4610.0, 8.0}, {7020.0, -4640.0, 7.8}, {6980.0, -4580.0, 8.2}}, true);

  double simT = 0.0;
  auto surf = [&](double wx, double wz, double lead) -> double {
    return datumY + 0.05 * std::sin(wx * 0.35 + (simT + lead) * 1.9) + 0.03 * std::cos(wz * 0.50 - (simT + lead) * 2.3);
  };
  auto flow = [](double, double) -> FlowSample { return {0.0, 0.0, 3.5}; };

  double maxIkErr = 0.0;
  double maxPlaningLift = 0.0;
  double maxRollAbs = 0.0;
  const double dt = 1.0 / 60.0;
  for (int i = 0; i < 600; i++) {
    launch.step(dt, datumY, surf, flow, 1080, 0.0, 0.0, i > 500);
    simT += dt;
    const WakeCraftState& st = launch.wakeState();
    CHECK(std::isfinite(st.x) && std::isfinite(st.y) && std::isfinite(st.z));
    CHECK(std::isfinite(st.pitch) && std::isfinite(st.roll) && std::isfinite(st.yaw));
    CHECK(std::fabs(st.y - datumY) < 0.45);
    CHECK(std::fabs(st.pitch) < 0.30 && std::fabs(st.roll) < 0.30);
    maxIkErr = std::max(maxIkErr, launch.maxHandIkError());
    maxPlaningLift = std::max(maxPlaningLift, st.planingLift);
    maxRollAbs = std::max(maxRollAbs, std::fabs(st.roll));
  }
  CHECK(maxIkErr < 0.0025);     // < 2.5 mm skipper wrist-to-helm IK error!
  CHECK(maxPlaningLift > 0.03); // real planing lift at speed!
  CHECK(maxRollAbs > 0.02);     // real hydrodynamic turn banking!
  std::printf("[sierra_boats_test] Launch 10s cruise: maxIkErr=%.4f mm maxPlanLift=%.3f m maxBank=%.2f deg (PASS)\n",
              maxIkErr * 1000.0, maxPlaningLift, maxRollAbs * 180.0 / 3.14159265);
}

static void testGlShaderCompile() {
  if (!plat::gl::createContext("sierra_boats_test", 256, 256)) {
    std::printf("[sierra_boats_test] no GL context (skipping GL compile smoke)\n");
    return;
  }
  Renderer renderer;
  CHECK(renderer.init());
  renderer.setSize(256, 256);

  auto scene = make<Scene>();
  scene->background = Color(0x6090c0);
  auto sun = directionalLight(0xfff4dd, 2.5);
  sun->position.set(20.0, 30.0, 20.0);
  auto hemi = hemisphereLight(0x88bbff, 0x334433, 0.8);
  scene->add(sun, sun->target, hemi);

  auto sunDir = uniform(Vector3(0.4, 0.7, 0.5).normalize());
  LaunchSim launch(sunDir);
  KayakSim kayak(sunDir);
  SailboatSim sail(sunDir);
  launch.reset(0.0, 0.0, 0.3, 7.5, 0.0);
  kayak.reset(4.0, 1.0, -0.5, 2.5, 0.0);
  sail.reset(-6.0, 3.0, 0.8, 2.0, 0.0);

  auto flatSurf = [](double, double, double) { return 0.0; };
  auto flatFlow = [](double, double) { return FlowSample{0.0, 0.0, 3.0}; };
  for (int i = 0; i < 10; i++) {
    launch.step(1.0 / 60.0, 0.0, flatSurf, flatFlow, 256, 0.0, 0.0, i >= 5);
    kayak.step(1.0 / 60.0, 0.0, flatSurf, flatFlow);
    sail.step(1.0 / 60.0, 0.0, flatSurf, flatFlow);
  }
  scene->add(launch.boat, launch.fxGroup, kayak.boat, sail.boat);

  auto cam = perspectiveCamera(50.0, 1.0, 0.1, 200.0);
  cam->position.set(6.0, 3.0, -8.0);
  cam->lookAt(0.0, 0.5, 0.0);
  cam->updateMatrixWorld(true);

  renderer.render(*scene, *cam);
  CHECK(renderer.info.frameTriangles() > 5000);
  CHECK(renderer.info.frameCalls() >= 8);
  std::printf("[sierra_boats_test] GL render smoke: tris=%d calls=%d (PASS)\n",
              renderer.info.frameTriangles(), renderer.info.frameCalls());
}

int main() {
  testTwoBoneIK();
  testKayakCadenceAndIK();
  testLaunchHydrodynamicsAndIK();
  testGlShaderCompile();
  std::printf("sierra_boats_test: ALL CHECKS PASSED\n");
  return 0;
}
