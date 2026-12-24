// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit tests for Surface Wetness, Procedural Micro-Relief Normal Patch, and
 * Post-FX Controller (`pe_engine`).
 */
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>

#include "engine/engine.h"
#include "engine/geometries.h"
#include "engine/renderer.h"
#include "engine/shaders.h"
#include "engine/surface_fx.h"

using namespace fs;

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

bool approx(double a, double b, double eps = 1e-5) {
  return std::fabs(a - b) <= eps;
}

void testMicroReliefNormalPatch() {
  env::WetnessUniforms u{};
  auto patch = env::createMicroReliefNormalPatch(&u, "test_micro_relief_v1");
  CHECK(patch != nullptr, "patch created");
  CHECK(patch->key == "test_micro_relief_v1", "custom cache key preserved (got %s)",
        patch->key.c_str());
  CHECK(u.wetness != nullptr && approx(std::get<double>(u.wetness->value), 0.0),
        "wetness uniform initialized to 0.0");
  CHECK(u.relief_strength != nullptr &&
            approx(std::get<double>(u.relief_strength->value), 0.35),
        "relief_strength uniform initialized to 0.35");
  CHECK(u.time_s != nullptr && approx(std::get<double>(u.time_s->value), 0.0),
        "time_s uniform initialized to 0.0");

  ShaderParams p;
  p.type = MaterialType::Phong;
  p.patch = patch.get();
  p.numDirLights = 1;
  p.numHemiLights = 1;
  p.vertexNormals = true;
  p.toneMapping = true;

  const std::string key = shaderKey(p);
  CHECK(key.find("|p:test_micro_relief_v1") != std::string::npos,
        "shaderKey includes patch key");

  std::string vs, fs;
  buildShader(p, vs, fs);

  CHECK(vs.find("#include") == std::string::npos, "vertex shader has no unresolved #include");
  CHECK(fs.find("#include") == std::string::npos, "fragment shader has no unresolved #include");
  CHECK(vs.find("vPeWorldPos") != std::string::npos, "vertex shader emits vPeWorldPos");
  CHECK(fs.find("uPeWetness") != std::string::npos, "fragment shader declares uPeWetness");
  CHECK(fs.find("uPeReliefStrength") != std::string::npos,
        "fragment shader declares uPeReliefStrength");
  CHECK(fs.find("uPeWetTime") != std::string::npos, "fragment shader declares uPeWetTime");
  CHECK(fs.find("peConcreteHeight") != std::string::npos,
        "fragment shader defines peConcreteHeight");
  CHECK(fs.find("dFdx( peH )") != std::string::npos && fs.find("dFdy( peH )") != std::string::npos,
        "fragment shader perturbs normal using dFdx/dFdy gradient");

  // Also verify compatibility with MeshLambertMaterial template.
  ShaderParams lp;
  lp.type = MaterialType::Lambert;
  lp.patch = patch.get();
  lp.numDirLights = 1;
  lp.numHemiLights = 1;
  lp.vertexNormals = true;
  std::string lvs, lfs;
  buildShader(lp, lvs, lfs);
  CHECK(lvs.find("#include") == std::string::npos && lfs.find("#include") == std::string::npos,
        "Lambert shader builds with no unresolved #include");
  CHECK(lfs.find("uPeWetness") != std::string::npos,
        "Lambert fragment shader includes uPeWetness");
}

void testSurfaceWetnessSystem() {
  env::SurfaceWetnessSystem sys;
  sys.registerMaterial(nullptr, 0.85, 145.0, true);
  CHECK(sys.trackedMaterialCount() == 0u, "null material is ignored");

  auto concrete = phong({.color = Color(0.5, 0.5, 0.5), .specular = Color(0.08, 0.08, 0.08), .shininess = 25.0});
  sys.registerMaterial(concrete, 0.85, 145.0, true);
  sys.registerMaterial(concrete, 0.5, 200.0, true);
  CHECK(sys.trackedMaterialCount() == 1u, "duplicate material id is deduplicated");
  CHECK(concrete->patch != nullptr, "micro-relief patch attached");
  const uint32_t ver_after_patch = concrete->version;
  CHECK(ver_after_patch > 0u, "material version bumped on patch attach");

  // Wet up in rain.
  for (int i = 0; i < 180; ++i) {
    sys.update(1.0 / 60.0, 1.0);
  }
  const double wet_after_rain = sys.wetness();
  CHECK(wet_after_rain > 0.9 && wet_after_rain <= 1.0,
        "wetness rises toward 1.0 in heavy rain (got %.4f)", wet_after_rain);
  CHECK(concrete->color.r < 0.4, "wet concrete albedo darkened (r=%.4f)", concrete->color.r);
  CHECK(approx(concrete->shininess, 25.0 + (145.0 - 25.0) * wet_after_rain, 1e-4),
        "shininess interpolated toward max_shininess");
  CHECK(concrete->specular.r > 0.3 && concrete->specular.g > 0.35 && concrete->specular.b > 0.4,
        "specular lifted toward cool sky tint");

  // Dry slowly when rain stops.
  const double wet_before_dry = sys.wetness();
  sys.update(0.5, 0.0);
  const double wet_after_dry = sys.wetness();
  CHECK(wet_after_dry < wet_before_dry, "wetness decreases after rain stops");
  CHECK(approx(wet_before_dry - wet_after_dry, 0.03, 1e-6),
        "dry rate matches 0.06 * dt clamped dt (drop=%.5f)",
        wet_before_dry - wet_after_dry);

  // Wet rate check from dry state.
  sys.setWetnessImmediate(0.0);
  CHECK(approx(sys.wetness(), 0.0), "setWetnessImmediate(0) resets wetness");
  sys.update(0.5, 1.0);
  CHECK(approx(sys.wetness(), 0.28 * 0.5 * (0.35 + 1.0), 1e-6),
        "wet rate matches 0.28 * dt * (0.35 + rain) (got %.5f)", sys.wetness());

  // Immediate wetness applies exact formulas.
  sys.setWetnessImmediate(1.5);
  CHECK(approx(sys.wetness(), 1.0), "wetness clamped to 1.0");
  const double expected_dark = 1.0 - 1.0 * 0.85 * 0.34;
  CHECK(approx(concrete->color.r, 0.5 * expected_dark, 1e-5),
        "wetted albedo matches porous darkening formula");
  CHECK(approx(concrete->shininess, 145.0, 1e-5), "shininess reaches max_shininess at wetness 1");
  CHECK(approx(concrete->specular.r, 0.08 * 0.15 + 0.48 * 0.85, 1e-5),
        "specular red matches 0.85 blend toward sky tint");

  // Clamping of porosity and max_shininess.
  env::SurfaceWetnessSystem clamp_sys;
  auto clamped_mat = phong({.color = Color(0.4, 0.4, 0.4), .shininess = 30.0});
  clamp_sys.registerMaterial(clamped_mat, 5.0, 9999.0, false);
  clamp_sys.setWetnessImmediate(1.0);
  CHECK(approx(clamped_mat->shininess, 300.0, 1e-5), "max_shininess clamped to 300");
  CHECK(approx(clamped_mat->color.r, 0.4 * (1.0 - 0.34), 1e-5),
        "porosity clamped to 1.0");

  // Multi-mesh scene traversal.
  env::SurfaceWetnessSystem scene_sys;
  auto scene = make<Scene>();
  auto group = make<Group>();
  scene->add(group);

  auto road_mat = phong({.color = Color(0.35, 0.36, 0.38)});
  auto wall_mat = lambert({.color = Color(0.6, 0.58, 0.54)});
  auto basic_mat = basic({.color = Color(0.9, 0.2, 0.2)});
  auto glass_mat = phong({.color = Color(0.8, 0.9, 1.0), .transparent = true, .opacity = 0.4});
  auto shader_mat = shaderMaterial("void main(){}", "void main(){}");

  auto mesh1 = make<Mesh>(boxGeometry(2, 1, 2), road_mat);
  auto mesh2 = make<Mesh>(boxGeometry(2, 1, 2), wall_mat);
  auto mesh3 = make<Mesh>(boxGeometry(1, 1, 1), basic_mat);
  auto mesh4 = make<Mesh>(boxGeometry(1, 1, 1), glass_mat);
  auto mesh5 = make<Mesh>(boxGeometry(1, 1, 1), shader_mat);
  auto mesh_multi = make<Mesh>(boxGeometry(1, 1, 1),
                               std::vector<MaterialPtr>{road_mat, wall_mat});
  group->add(mesh1, mesh2, mesh3, mesh4, mesh5, mesh_multi);
  scene->add(make<Mesh>(boxGeometry(1, 1, 1), road_mat));

  const std::size_t added = scene_sys.registerSceneSurfaces(scene, 0.80, true);
  CHECK(added == 2u, "registerSceneSurfaces registered 2 unique wettable materials (got %zu)", added);
  CHECK(scene_sys.trackedMaterialCount() == 2u, "tracked count is 2");
  CHECK(road_mat->patch != nullptr && wall_mat->patch == road_mat->patch,
        "shared micro-relief patch attached across scene materials");
  CHECK(basic_mat->patch == nullptr && glass_mat->patch == nullptr &&
            shader_mat->patch == nullptr,
        "non-wettable materials skipped");

  // Second call returns 0 new materials.
  CHECK(scene_sys.registerSceneSurfaces(scene, 0.80, true) == 0u,
        "re-scanning scene adds 0 new materials");

  // Non-finite dt/rain resilience.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  scene_sys.update(nan, nan);
  scene_sys.update(0.016, 0.5);
  CHECK(std::isfinite(scene_sys.wetness()), "wetness remains finite after NaN dt/rain");

  scene_sys.clear();
  CHECK(scene_sys.trackedMaterialCount() == 0u, "clear() empties tracked materials");
}

void testPostFxController() {
  Renderer renderer;
  env::PostFxController fx;

  CHECK(fx.preset() == env::PostFxPreset::Classic, "initial preset is Classic");
  CHECK(std::string(fx.presetName()) == "CLASSIC", "initial presetName is CLASSIC");
  CHECK(!fx.giPipelineEnabled(), "Classic disables GI pipeline");

  env::PostFxFrameParams params{};
  params.dt_s = 1.0 / 60.0;
  params.base_exposure = 0.85;

  fx.applyToRenderer(renderer, params);
  CHECK(renderer.toneMapping, "PostFxController enables toneMapping");
  CHECK(renderer.lighting.tier == LightingTier::Classic, "Classic maps to LightingTier::Classic");
  CHECK(!renderer.lighting.enabled(), "Classic leaves renderer.lighting.enabled() == false");

  // Cycle to High.
  fx.cyclePreset();
  CHECK(fx.preset() == env::PostFxPreset::High, "cyclePreset advances Classic -> High");
  CHECK(std::string(fx.presetName()) == "GI+BLOOM", "High presetName is GI+BLOOM");
  CHECK(fx.giPipelineEnabled(), "High enables GI pipeline flag");
  fx.applyToRenderer(renderer, params);
  CHECK(renderer.lighting.enabled(), "High enables renderer.lighting GI pipeline");
  CHECK(renderer.lighting.tier == LightingTier::High, "High maps to LightingTier::High");

  // Cycle to Ultra.
  fx.cyclePreset();
  CHECK(fx.preset() == env::PostFxPreset::Ultra, "cyclePreset advances High -> Ultra");
  CHECK(std::string(fx.presetName()) == "ULTRA+FXAA", "Ultra presetName is ULTRA+FXAA");
  fx.applyToRenderer(renderer, params);
  CHECK(renderer.lighting.tier == LightingTier::Ultra, "Ultra maps to LightingTier::Ultra");

  // Cycle wraps back to Classic.
  fx.cyclePreset();
  CHECK(fx.preset() == env::PostFxPreset::Classic, "cyclePreset wraps Ultra -> Classic");
  fx.applyToRenderer(renderer, params);
  CHECK(!renderer.lighting.enabled(), "wrapping to Classic disables GI pipeline");
  const double base_bloom = fx.effectiveBloom();
  const double base_ao = fx.effectiveAo();
  const double base_exp = fx.effectiveExposure();
  CHECK(approx(base_bloom, 0.24, 1e-5), "baseline bloom is 0.24 (got %.4f)", base_bloom);
  CHECK(approx(base_ao, 1.0, 1e-5), "baseline AO is 1.0 (got %.4f)", base_ao);
  CHECK(approx(base_exp, 0.85, 1e-5), "baseline exposure is 0.85 (got %.4f)", base_exp);
  CHECK(approx(renderer.lighting.giStrength, 1.0, 1e-5), "giStrength set to 1.0");
  CHECK(approx(renderer.lighting.contactShadows, 0.85, 1e-5), "contactShadows set to 0.85");

  // Concussion lifts bloom (smoothed over frames).
  env::PostFxFrameParams conc{};
  conc.dt_s = 1.0 / 60.0;
  conc.base_exposure = 0.85;
  conc.concussion_alpha = 1.0;
  for (int i = 0; i < 90; ++i) {
    fx.applyToRenderer(renderer, conc);
  }
  CHECK(fx.effectiveBloom() > base_bloom + 0.3,
        "concussion lifts smoothed bloom (%.4f vs %.4f)", fx.effectiveBloom(), base_bloom);
  CHECK(approx(renderer.lighting.bloomStrength, fx.effectiveBloom(), 1e-5),
        "renderer.lighting.bloomStrength mirrors effectiveBloom");

  // Settle concussion back to 0.
  for (int i = 0; i < 180; ++i) {
    fx.applyToRenderer(renderer, params);
  }
  CHECK(approx(fx.effectiveBloom(), base_bloom, 1e-3), "bloom settles back to baseline");

  // Lightning lifts exposure and bloom.
  env::PostFxFrameParams flash{};
  flash.dt_s = 1.0 / 60.0;
  flash.base_exposure = 0.85;
  flash.lightning_flash = 1.0;
  fx.applyToRenderer(renderer, flash);
  CHECK(approx(fx.effectiveExposure(), 0.85 + 0.35, 1e-5),
        "lightning lifts exposure by +0.35 (got %.4f)", fx.effectiveExposure());
  CHECK(approx(renderer.toneMappingExposure, fx.effectiveExposure(), 1e-5),
        "renderer.toneMappingExposure mirrors effectiveExposure");
  CHECK(fx.effectiveBloom() > base_bloom, "lightning lifts bloom");

  // Rain wetness lifts bloom.
  env::PostFxFrameParams rain{};
  rain.dt_s = 1.0 / 60.0;
  rain.base_exposure = 0.85;
  rain.rain_wetness = 1.0;
  fx.applyToRenderer(renderer, rain);
  CHECK(approx(fx.effectiveBloom(), 0.24 + 0.14, 1e-5),
        "rain wetness lifts bloom by +0.14 (got %.4f)", fx.effectiveBloom());

  // Suppression increases AO and dips exposure (smoothed over frames).
  env::PostFxFrameParams suppress{};
  suppress.dt_s = 1.0 / 60.0;
  suppress.base_exposure = 0.85;
  suppress.suppression_alpha = 1.0;
  for (int i = 0; i < 90; ++i) {
    fx.applyToRenderer(renderer, suppress);
  }
  CHECK(fx.effectiveAo() > base_ao + 0.3,
        "suppression raises AO (%.4f vs %.4f)", fx.effectiveAo(), base_ao);
  CHECK(fx.effectiveExposure() < base_exp - 0.1,
        "suppression dips exposure (%.4f vs %.4f)", fx.effectiveExposure(), base_exp);

  // Settle suppression back to 0 before checking NVG exposure lift.
  for (int i = 0; i < 180; ++i) {
    fx.applyToRenderer(renderer, params);
  }
  CHECK(approx(fx.effectiveAo(), base_ao, 1e-3), "AO settles back to baseline");
  CHECK(approx(fx.effectiveExposure(), base_exp, 1e-3), "exposure settles back to baseline");

  // NVG lifts exposure by +0.25.
  env::PostFxFrameParams nvg{};
  nvg.dt_s = 1.0 / 60.0;
  nvg.base_exposure = 0.85;
  nvg.nvg_active = true;
  fx.applyToRenderer(renderer, nvg);
  CHECK(approx(fx.effectiveExposure(), 0.85 + 0.25, 1e-5),
        "NVG lifts exposure by +0.25 (got %.4f)", fx.effectiveExposure());
}

}  // namespace

int main() {
  testMicroReliefNormalPatch();
  testSurfaceWetnessSystem();
  testPostFxController();
  if (failures == 0) {
    std::printf("surface_fx: all checks passed\n");
    return 0;
  }
  std::printf("surface_fx: %d check(s) failed\n", failures);
  return 1;
}
