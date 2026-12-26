// SPDX-License-Identifier: AGPL-3.0-only
// LINK: water engine core platform
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "engine/renderer.h"
#include "platform/glhost.h"
#include "water/sierra_boats.h"
#include "water/sierra_water_gpu.h"
#include "water/sierra_water_targets.h"

#define CHECK(cond)                                                                         \
  do {                                                                                      \
    if (!(cond)) {                                                                          \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      std::abort();                                                                         \
    }                                                                                       \
  } while (0)

using namespace fs;
using namespace fs::sierra::gpu;
using namespace fs::sierra::boats;

static void testSkylineSnellCpu() {
  SkylineSnell sky;
  sky.setCrowns({{20.0, 152.0, 0.0, 6.0}, {-15.0, 148.0, 22.0, 5.0}});
  sky.update(0.0, 136.0, 0.0);
  const auto& p = sky.packed();
  CHECK(p.size() == 256u);
  float maxCrown = 0.0f;
  for (size_t i = 0; i < p.size(); i += 2u) {
    CHECK(std::isfinite(p[i]) && std::isfinite(p[i + 1]));
    maxCrown = std::max(maxCrown, p[i]);
  }
  CHECK(maxCrown > 0.35f);
  std::printf("[sierra_water_gpu_test] SkylineSnell 128-bin maxCrown=%.3f (PASS)\n", maxCrown);
}

static void testFullGpuWaterPipeline() {
  if (!plat::gl::createContext("sierra_water_gpu_test", 512, 512)) {
    std::printf("[sierra_water_gpu_test] no GL context (skipping GPU checks)\n");
    return;
  }
  Renderer renderer;
  CHECK(renderer.init());
  renderer.setSize(512, 512);

  // 1) Construct unified GPU Sierra Water engine (128x128 FFT, 384x384 launch PDE, 256x256 kayak PDE, 256x256 foam)
  SierraWaterGPU water(128, 384, 256, 256);
  BasinConfig cfg;
  cfg.centerX = 0.0;
  cfg.centerZ = 0.0;
  cfg.waterY = 0.0;
  cfg.radiusX = 120.0;
  cfg.radiusZ = 120.0;
  cfg.maxDepth = 4.2;
  water.initBasin(cfg);

  // 2) Verify 128x128 GPU Stockham Radix-4 FFT accuracy vs exact direct 2D DFT & CPU buoyancy probe!
  water.spectrum.update(renderer, 3.75, 0.15);
  const SpectrumInspect sp = water.spectrum.inspect(renderer);
  std::printf("[sierra_water_gpu_test] Stockham FFT %dx%d: dftErr=[%.6f, %.6f] rms=[%.4f, %.4f] buoyRMSE=%.5f glErr=%u\n",
              sp.size, sp.size, sp.maxDftError[0], sp.maxDftError[1],
              sp.rmsHeight[0], sp.rmsHeight[1], sp.buoyancyRmse, sp.glError);
  CHECK(sp.glError == 0u);
  CHECK(sp.rmsHeight[0] > 0.01 && sp.rmsHeight[1] > 0.001);
  CHECK(sp.maxDftError[0] < 0.002 && sp.maxDftError[1] < 0.002);
  CHECK(sp.buoyancyRmse < 0.015);

  // 3) Step LaunchSim + KayakSim + 60 Hz MRT PDE WakeSolvers + MRT FoamSolver + RainRippleMap for 1.5 s (90 ticks)
  auto sunDirU = uniform(Vector3(0.35, 0.55, 0.75).normalize());
  LaunchSim launch(sunDirU);
  KayakSim kayak(sunDirU);
  launch.reset(0.0, -8.0, 0.25, 8.2, 0.0);
  launch.setWaypoints({{15.0, 20.0, 8.4}, {30.0, -5.0, 8.0}, {0.0, -25.0, 8.2}}, true);
  kayak.reset(8.0, 2.0, -0.4, 2.5, 0.0);
  kayak.setWaypoints({{-10.0, 12.0, 2.5}, {-15.0, -10.0, 2.5}, {8.0, 2.0, 2.5}}, true);

  SierraWaterEnv env;
  env.windForce = 1.05;
  env.clarity = 1.2;
  env.storm = 0.25;  // exercise GPU raindrop ripple pass as well!
  env.sunDir = Vector3(0.35, 0.55, 0.75).normalize();

  auto surfFn = [&](double wx, double wz, double lead) { return water.surfaceHeightAt(wx, wz, lead); };
  auto flowFn = [&](double wx, double wz) -> FlowSample {
    const Vector2 c = water.currentAt(wx, wz);
    return {c.x, c.y, std::max(0.2, water.depthAt(wx, wz))};
  };

  constexpr double dt = 1.0 / 60.0;
  for (int i = 0; i < 90; i++) {
    env.clock = static_cast<double>(i + 1) * dt;
    launch.step(dt, 0.0, surfFn, flowFn, 512, 0.0, 0.25, i > 45);
    kayak.step(dt, 0.0, surfFn, flowFn);
    water.step(renderer, dt, env, launch.wakeState().x, launch.wakeState().z,
               &launch.wakeState(), &kayak.wakeState());
  }

  const WakeInspect lw = water.launchWake.inspect(renderer);
  const WakeInspect kw = water.kayakWake.inspect(renderer);
  std::printf("[sierra_water_gpu_test] Launch PDE 384x384: h=[%.4f, %.4f] wet=%d foam=%d bad=%d\n",
              lw.minH, lw.maxH, lw.wetCells, lw.foamCells, lw.badNaNs);
  std::printf("[sierra_water_gpu_test] Kayak  PDE 256x256: h=[%.4f, %.4f] wet=%d foam=%d bad=%d\n",
              kw.minH, kw.maxH, kw.wetCells, kw.foamCells, kw.badNaNs);
  CHECK(lw.badNaNs == 0 && kw.badNaNs == 0);
  CHECK(lw.maxH > 0.015 && lw.minH < -0.015 && lw.wetCells > 800 && lw.foamCells > 100);
  CHECK(kw.maxH > 0.002 && kw.wetCells > 200 && kw.foamCells > 10);

  // 4) Full scene 2-pass refraction + 3D displaced water render (ABOVE water AND UNDERWATER + Meniscus!)
  auto scene = make<Scene>();
  scene->background = Color(0x6090c0);
  auto sun = directionalLight(0xfff4dd, 2.8);
  sun->position.set(25.0, 40.0, 35.0);
  auto hemi = hemisphereLight(0x88bbff, 0x334433, 0.9);
  scene->add(sun, sun->target, hemi);
  scene->add(water.bedMesh, water.waterMesh, launch.boat, launch.fxGroup, kayak.boat);

  auto beautyRT = std::make_shared<RenderTarget>(512, 512, true, 1);
  beautyRT->halfFloat = true;
  beautyRT->colorType = PixelType::HalfFloat;
  beautyRT->depthTexture = true;

  SierraPlanarReflection refl(256, 256);
  auto cam = perspectiveCamera(50.0, 1.0, 0.05, 500.0);

  // 4A: Above-water hero shot over launch & kayak
  cam->position.set(launch.wakeState().x + 8.0, 3.2, launch.wakeState().z - 10.0);
  cam->lookAt(launch.wakeState().x, 0.3, launch.wakeState().z);
  cam->updateMatrixWorld(true);

  water.waterMesh->visible = false;
  refl.update(renderer, *scene, *cam, 0.0, env.sunDir, true);
  water.setReflection(refl.texture(), refl.reflectionMatrix(), refl.ready(),
                      refl.depthTexture(), refl.reflectionFromTextureMatrix());

  renderer.setRenderTarget(beautyRT);
  renderer.clear();
  renderer.render(*scene, *cam);
  auto rsAbove = water.prepareWaterPass(renderer, *cam, env, beautyRT, &launch.wakeState(), &kayak.wakeState());
  CHECK(!rsAbove.submerged && !rsAbove.waterline);
  water.waterMesh->visible = true;
  water.bedMesh->visible = false;
  launch.boat->visible = false;
  kayak.boat->visible = false;
  renderer.setRenderTarget(beautyRT);
  renderer.render(*scene, *cam);
  CHECK(renderer.info.frameTriangles() > 40000);
  water.renderDiveAndMeniscus(renderer, *cam, env, beautyRT, nullptr);

  // 4B: Split-waterline meniscus + Underwater Snell's Window looking up at ALPINE bronze propeller!
  water.bedMesh->visible = true;
  launch.boat->visible = true;
  kayak.boat->visible = true;
  cam->position.set(launch.wakeState().x - 1.5, -0.85, launch.wakeState().z - 2.2);
  cam->lookAt(launch.wakeState().x, 0.1, launch.wakeState().z);
  cam->updateMatrixWorld(true);

  water.waterMesh->visible = false;
  renderer.setRenderTarget(beautyRT);
  renderer.clear();
  renderer.render(*scene, *cam);
  auto rsUnder = water.prepareWaterPass(renderer, *cam, env, beautyRT, &launch.wakeState(), &kayak.wakeState());
  CHECK(rsUnder.submerged);
  water.waterMesh->visible = true;
  water.bedMesh->visible = false;
  launch.boat->visible = false;
  kayak.boat->visible = false;
  renderer.setRenderTarget(beautyRT);
  renderer.render(*scene, *cam);
  water.renderDiveAndMeniscus(renderer, *cam, env, beautyRT, nullptr);

  // 4C: Exact waterline crossing (meniscus lens active!)
  water.bedMesh->visible = true;
  launch.boat->visible = true;
  kayak.boat->visible = true;
  const double surfY = water.surfaceHeightAt(launch.wakeState().x - 2.0, launch.wakeState().z - 2.5, 0.0);
  cam->position.set(launch.wakeState().x - 2.0, surfY + 0.04, launch.wakeState().z - 2.5);
  cam->lookAt(launch.wakeState().x, surfY, launch.wakeState().z);
  cam->updateMatrixWorld(true);
  water.waterMesh->visible = false;
  renderer.setRenderTarget(beautyRT);
  renderer.clear();
  renderer.render(*scene, *cam);
  auto rsSplit = water.prepareWaterPass(renderer, *cam, env, beautyRT, &launch.wakeState(), &kayak.wakeState());
  CHECK(rsSplit.waterline);
  water.waterMesh->visible = true;
  renderer.setRenderTarget(beautyRT);
  renderer.render(*scene, *cam);
  water.renderDiveAndMeniscus(renderer, *cam, env, beautyRT, nullptr);

  beautyRT->dispose();
  water.dispose();
  std::printf("[sierra_water_gpu_test] Full GPU pipeline (FFT+PDE+Foam+FlowArray+Rain+Bed+Refract+Snell+Meniscus) PASS!\n");
}

int main() {
  testSkylineSnellCpu();
  testFullGpuWaterPipeline();
  std::printf("sierra_water_gpu_test: ALL CHECKS PASSED\n");
  return 0;
}
