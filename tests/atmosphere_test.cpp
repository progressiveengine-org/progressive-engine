// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine core platform
/**
 * Standalone verification of DayNightSky and BeamSpotlightRig (no GL context required).
 */
#include <cmath>
#include <cstdio>

#include "engine/atmosphere.h"
#include "engine/engine.h"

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

bool approx(double a, double b, double eps = 1e-6) {
  return std::fabs(a - b) <= eps;
}

bool finiteVec(const fs::Vector3& v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

void testPresetsAndLighting() {
  fs::env::DayNightSky sky;

  CHECK(sky.dome != nullptr, "sky dome created");
  CHECK(sky.dome->renderOrder == 1000, "sky dome renders after opaque geometry (renderOrder=1000)");
  CHECK(sky.dome->material != nullptr && !sky.dome->material->depthWrite && sky.dome->material->depthTest &&
            sky.dome->material->side == fs::Side::Back,
        "sky dome material is Early-Z back-sided without depth write");
  CHECK(sky.uSunDir != nullptr && sky.uZenith != nullptr && sky.uHorizon != nullptr && sky.uSunColor != nullptr,
        "sky uniforms initialized");
  CHECK(sky.sun != nullptr && sky.hemi != nullptr && sky.fog != nullptr, "sky lights and fog created");

  // 1. Noon checks
  sky.setPreset(fs::env::TimePreset::Noon);
  const double noon_dark = sky.darkness();
  const double noon_elev = sky.sunElevationDeg();
  const double noon_intensity = sky.sun->intensity;
  CHECK(approx(sky.timeHours(), 13.5), "Noon preset time is 13.5h (got %.4f)", sky.timeHours());
  CHECK(noon_dark < 0.1, "Noon darkness < 0.1 (got %.4f)", noon_dark);
  CHECK(noon_elev > 35.0, "Noon sun elevation > 35 deg (got %.2f)", noon_elev);
  CHECK(noon_intensity > 2.0, "Noon sun intensity is bright (got %.3f)", noon_intensity);

  // 2. Dawn and Dusk intermediate darkness
  sky.setPreset(fs::env::TimePreset::Dawn);
  const double dawn_dark = sky.darkness();
  CHECK(approx(sky.timeHours(), 6.17), "Dawn preset time is 6.17h");
  CHECK(dawn_dark > noon_dark && dawn_dark < 0.85, "Dawn darkness is intermediate (got %.4f)", dawn_dark);

  sky.setPreset(fs::env::TimePreset::Dusk);
  const double dusk_dark = sky.darkness();
  CHECK(approx(sky.timeHours(), 19.33), "Dusk preset time is 19.33h");
  CHECK(dusk_dark > noon_dark && dusk_dark < 0.85, "Dusk darkness is intermediate (got %.4f)", dusk_dark);

  // 3. Night checks
  sky.setPreset(fs::env::TimePreset::Night);
  const double night_dark = sky.darkness();
  const double night_elev = sky.sunElevationDeg();
  const double night_intensity = sky.sun->intensity;
  CHECK(approx(sky.timeHours(), 23.25), "Night preset time is 23.25h");
  CHECK(night_dark > 0.85, "Night darkness > 0.85 (got %.4f)", night_dark);
  CHECK(night_dark > dawn_dark && night_dark > dusk_dark && night_dark > noon_dark,
        "Night is darkest across all presets");
  CHECK(night_elev < 0.0, "Night sun elevation is negative (got %.2f)", night_elev);
  CHECK(night_intensity > 0.0 && night_intensity < 0.5,
        "Night has dim moonlight intensity (got %.3f)", night_intensity);
  CHECK(sky.hemi->intensity > 0.1, "Night hemisphere ambient remains readable (intensity %.3f)", sky.hemi->intensity);
  const double hemi_peak = std::max(sky.hemi->color.r, std::max(sky.hemi->color.g, sky.hemi->color.b));
  CHECK(hemi_peak > 0.15, "Night hemisphere color is non-black moonlit blue (peak %.3f)", hemi_peak);
  CHECK(sky.fog->color.r + sky.fog->color.g + sky.fog->color.b > 0.02,
        "Night fog color remains readable, not pitch black");
}

void testTimeWrappingAndAdvance() {
  fs::env::DayNightSky sky;

  // 4. setTimeHours wraps negative and >= 24 values into [0, 24)
  sky.setTimeHours(-1.0);
  CHECK(approx(sky.timeHours(), 23.0) && sky.timeHours() >= 0.0 && sky.timeHours() < 24.0,
        "setTimeHours(-1.0) wraps to 23.0 (got %.4f)", sky.timeHours());

  sky.setTimeHours(-24.0);
  CHECK(sky.timeHours() >= 0.0 && sky.timeHours() < 24.0 && approx(sky.timeHours(), 0.0),
        "setTimeHours(-24.0) wraps to 0.0 (got %.4f)", sky.timeHours());

  sky.setTimeHours(24.0);
  CHECK(sky.timeHours() >= 0.0 && sky.timeHours() < 24.0 && approx(sky.timeHours(), 0.0),
        "setTimeHours(24.0) wraps to 0.0 (got %.4f)", sky.timeHours());

  sky.setTimeHours(25.5);
  CHECK(approx(sky.timeHours(), 1.5) && sky.timeHours() >= 0.0 && sky.timeHours() < 24.0,
        "setTimeHours(25.5) wraps to 1.5 (got %.4f)", sky.timeHours());

  sky.setTimeHours(48.25);
  CHECK(approx(sky.timeHours(), 0.25), "setTimeHours(48.25) wraps to 0.25 (got %.4f)", sky.timeHours());

  // 5. advance(dt, rate) advances and wraps past 24:00 without NaN
  sky.setTimeHours(23.5);
  sky.advance(10.0, 0.1);  // +1.0h -> 00:30 -> 0.5
  CHECK(std::isfinite(sky.timeHours()) && approx(sky.timeHours(), 0.5, 1e-6),
        "advance past midnight wraps cleanly to 0.5 (got %.4f)", sky.timeHours());
  CHECK(std::isfinite(sky.sunElevationDeg()) && std::isfinite(sky.sunAzimuthDeg()) &&
            std::isfinite(sky.darkness()) && finiteVec(std::get<fs::Vector3>(sky.uSunDir->value)),
        "advance produces finite sky state");
}

void testAttachAndFollow() {
  fs::env::DayNightSky sky;
  auto scene = fs::make<fs::Scene>();

  // Null scene must be safe.
  sky.attachToScene(nullptr);
  CHECK(sky.dome->parent == nullptr && sky.sun->parent == nullptr, "attachToScene(nullptr) is a no-op");

  // 6. attachToScene populates scene and fog
  sky.attachToScene(scene, 25.0, 180.0);
  CHECK(sky.dome->parent == scene.get(), "dome attached to scene");
  CHECK(sky.sun->parent == scene.get(), "sun attached to scene");
  CHECK(sky.sun->target != nullptr && sky.sun->target->parent == scene.get(), "sun target attached to scene");
  CHECK(sky.hemi->parent == scene.get(), "hemi attached to scene");
  CHECK(scene->fog == sky.fog && approx(scene->fog->near, 25.0) && approx(scene->fog->far, 180.0),
        "scene fog configured with custom near/far");

  // follow(camera, focus) centers dome on camera and texel-snaps shadow box around focus.
  sky.setPreset(fs::env::TimePreset::Noon);
  auto cam = fs::perspectiveCamera(60.0, 16.0 / 9.0, 0.1, 2000.0);
  cam->position.set(12.5, 3.25, -8.75);
  const fs::Vector3 focus(40.0, 0.5, -15.0);

  sky.follow(*cam, focus);
  CHECK(approx(sky.dome->position.x, cam->position.x) &&
            approx(sky.dome->position.y, cam->position.y) &&
            approx(sky.dome->position.z, cam->position.z),
        "dome centered on camera");
  CHECK(finiteVec(sky.sun->position) && finiteVec(sky.sun->target->position), "sun and target positions finite");

  const fs::Vector3 target_after_first = sky.sun->target->position;
  const fs::Vector3 sun_after_first = sky.sun->position;
  CHECK(target_after_first.x > 0.0 && target_after_first.x < 80.0 &&
            target_after_first.z < 0.0 && target_after_first.z > -80.0,
        "sun target remains within shadow box near focus (%.2f, %.2f, %.2f)",
        target_after_first.x, target_after_first.y, target_after_first.z);

  // Sub-texel focus jitter must not move the shadow box.
  sky.follow(*cam, fs::Vector3(focus.x + 0.002, focus.y, focus.z));
  CHECK(approx(sky.sun->target->position.x, target_after_first.x, 1e-9) &&
            approx(sky.sun->target->position.y, target_after_first.y, 1e-9) &&
            approx(sky.sun->target->position.z, target_after_first.z, 1e-9),
        "texel-snapped focus suppresses sub-texel shimmer");

  // Moving camera moves dome without disturbing sun position relative to focus.
  cam->position.set(-20.0, 5.0, 30.0);
  sky.follow(*cam, focus);
  CHECK(approx(sky.dome->position.x, -20.0) && approx(sky.dome->position.z, 30.0),
        "dome follows camera relocation");
  CHECK(approx(sky.sun->target->position.x, target_after_first.x, 1e-9) &&
            approx(sky.sun->position.x, sun_after_first.x, 1e-9),
        "fixed focus keeps sun anchored despite camera motion");
}

void testBeamSpotlightRig() {
  fs::env::BeamSpotlightRig rig;
  auto scene = fs::make<fs::Scene>();

  rig.attachToScene(scene, fs::Color(0xFFF6E6), 4.5, 42.0, 0.42, 0.35);
  CHECK(rig.spotLight() != nullptr, "spotlight created");
  CHECK(rig.spotLight()->parent == scene.get(), "spotlight attached to scene");
  CHECK(rig.spotLight()->target != nullptr && rig.spotLight()->target->parent == scene.get(),
        "spotlight target attached to scene");
  CHECK(!rig.isEnabled(), "rig starts disabled");
  CHECK(rig.spotLight()->intensity == 0.0, "disabled rig starts with zero intensity");

  fs::Object3D* cone = scene->getObjectByName("beam_cone_mesh");
  CHECK(cone != nullptr && !cone->visible, "volumetric cone attached and hidden initially");

  // 7. Disabled -> intensity remains 0
  rig.update(fs::Vector3(1.0, 2.0, 3.0), fs::Vector3(0.0, 0.0, 0.0), 0.9, 30.0);
  CHECK(rig.spotLight()->intensity == 0.0, "disabled rig ignores update intensity");
  CHECK(finiteVec(rig.spotLight()->position) && finiteVec(rig.spotLight()->target->position),
        "update handles zero forward_dir safely");
  CHECK(approx(rig.spotLight()->target->position.x, 1.0) &&
            approx(rig.spotLight()->target->position.y, 2.0) &&
            approx(rig.spotLight()->target->position.z, 3.0 - 30.0),
        "zero forward_dir falls back to (0, 0, -1)");

  // Enabled daytime update
  rig.setEnabled(true);
  CHECK(rig.isEnabled(), "rig reports enabled");
  CHECK(rig.spotLight()->intensity > 0.0, "enabled rig has positive intensity");
  CHECK(cone != nullptr && cone->visible, "enabled rig shows volumetric cone");

  rig.update(fs::Vector3(5.0, 2.0, 10.0), fs::Vector3(0.0, 0.0, -2.0), 0.0, 30.0);
  const double day_intensity = rig.spotLight()->intensity;
  const double day_opacity = cone ? cone->as<fs::Mesh>()->material->opacity : 0.0;
  CHECK(approx(rig.spotLight()->position.x, 5.0) &&
            approx(rig.spotLight()->position.y, 2.0) &&
            approx(rig.spotLight()->position.z, 10.0),
        "spotlight origin follows update()");
  CHECK(approx(rig.spotLight()->target->position.x, 5.0) &&
            approx(rig.spotLight()->target->position.y, 2.0) &&
            approx(rig.spotLight()->target->position.z, -20.0),
        "spotlight target follows normalized forward_dir * range_m");
  CHECK(approx(rig.spotLight()->distance, 30.0), "spotlight distance matches range_m");
  CHECK(day_intensity > 0.0, "daytime enabled intensity > 0 (got %.3f)", day_intensity);
  CHECK(cone != nullptr && finiteVec(cone->position) &&
            std::isfinite(cone->quaternion.x) && std::isfinite(cone->quaternion.y) &&
            std::isfinite(cone->quaternion.z) && std::isfinite(cone->quaternion.w),
        "volumetric cone transform is finite");

  // Enabled night update boosts intensity and cone haze
  rig.update(fs::Vector3(5.0, 2.0, 10.0), fs::Vector3(0.0, 0.0, -2.0), 1.0, 30.0);
  const double night_intensity = rig.spotLight()->intensity;
  const double night_opacity = cone ? cone->as<fs::Mesh>()->material->opacity : 0.0;
  CHECK(night_intensity > day_intensity,
        "night darkness boosts spotlight intensity (day %.3f -> night %.3f)",
        day_intensity, night_intensity);
  CHECK(night_opacity > day_opacity,
        "night darkness makes volumetric cone haze more visible (day %.3f -> night %.3f)",
        day_opacity, night_opacity);

  // Disable again -> zero intensity and hidden cone
  rig.setEnabled(false);
  CHECK(!rig.isEnabled() && rig.spotLight()->intensity == 0.0, "setEnabled(false) zeroes intensity");
  CHECK(cone != nullptr && !cone->visible, "setEnabled(false) hides cone");
  rig.update(fs::Vector3(5.0, 2.0, 10.0), fs::Vector3(0.0, 0.0, -1.0), 1.0, 30.0);
  CHECK(rig.spotLight()->intensity == 0.0, "update after disable keeps intensity at zero");
}

}  // namespace

int main() {
  testPresetsAndLighting();
  testTimeWrappingAndAdvance();
  testAttachAndFollow();
  testBeamSpotlightRig();
  if (failures == 0) {
    std::printf("atmosphere: all checks passed\n");
    return 0;
  }
  std::printf("atmosphere: %d check(s) failed\n", failures);
  return 1;
}
