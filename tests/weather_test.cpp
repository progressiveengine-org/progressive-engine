// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine core platform
/**
 * Unit tests for generic DynamicWeather system.
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>

#include "engine/atmosphere.h"
#include "engine/engine.h"
#include "engine/weather.h"

using namespace fs;

namespace {

int failures = 0;

#define CHECK(cond, ...)                                 \
  do {                                                   \
    if (!(cond)) {                                       \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);                          \
      std::printf("\n");                                 \
      ++failures;                                        \
    }                                                    \
  } while (0)

bool approx(double a, double b, double eps = 1e-6) {
  return std::fabs(a - b) <= eps;
}

void testPresetsAndCycle() {
  env::DynamicWeather weather;

  CHECK(weather.preset() == env::WeatherPreset::Clear, "initial preset is Clear");
  CHECK(approx(weather.rainIntensity(), 0.0), "initial rainIntensity is 0");
  CHECK(!weather.isRainVisible(), "rain hidden initially");
  CHECK(approx(weather.fogDensityScale(), 1.0), "initial fogDensityScale is 1");
  CHECK(approx(weather.visibilityPenalty(), 0.0), "initial visibilityPenalty is 0");
  CHECK(std::strcmp(weather.presetName(), "CLEAR") == 0, "initial presetName is CLEAR");

  struct PresetExpect {
    env::WeatherPreset preset;
    const char* name;
    double rain;
    bool rain_visible;
    double fog_scale;
    double vis_penalty;
  };

  const PresetExpect expected[] = {
      {env::WeatherPreset::Overcast, "OVERCAST", 0.0, false, 0.80, 0.12},
      {env::WeatherPreset::Fog, "FOG", 0.0, false, 0.28, 0.45},
      {env::WeatherPreset::Rain, "RAIN", 0.65, true, 0.55, 0.28},
      {env::WeatherPreset::Storm, "STORM", 1.0, true, 0.38, 0.42},
      {env::WeatherPreset::Clear, "CLEAR", 0.0, false, 1.0, 0.0},
  };

  for (const PresetExpect& exp : expected) {
    weather.cyclePreset();
    CHECK(weather.preset() == exp.preset, "cyclePreset reached expected preset %s", exp.name);
    CHECK(std::strcmp(weather.presetName(), exp.name) == 0,
          "presetName expected %s (got %s)", exp.name, weather.presetName());
    CHECK(approx(weather.rainIntensity(), exp.rain),
          "%s rainIntensity expected %.2f (got %.4f)", exp.name, exp.rain, weather.rainIntensity());
    CHECK(weather.isRainVisible() == exp.rain_visible,
          "%s isRainVisible expected %d", exp.name, exp.rain_visible ? 1 : 0);
    CHECK(approx(weather.fogDensityScale(), exp.fog_scale),
          "%s fogDensityScale expected %.2f (got %.4f)", exp.name, exp.fog_scale,
          weather.fogDensityScale());
    CHECK(approx(weather.visibilityPenalty(), exp.vis_penalty),
          "%s visibilityPenalty expected %.2f (got %.4f)", exp.name, exp.vis_penalty,
          weather.visibilityPenalty());
  }

  // Direct setPreset checks as well.
  weather.setPreset(env::WeatherPreset::Fog);
  CHECK(weather.preset() == env::WeatherPreset::Fog &&
            std::strcmp(weather.presetName(), "FOG") == 0,
        "direct setPreset(Fog)");
  weather.setPreset(env::WeatherPreset::Storm);
  CHECK(weather.preset() == env::WeatherPreset::Storm &&
            std::strcmp(weather.presetName(), "STORM") == 0,
        "direct setPreset(Storm)");
  weather.setPreset(env::WeatherPreset::Clear);
  CHECK(weather.preset() == env::WeatherPreset::Clear &&
            std::strcmp(weather.presetName(), "CLEAR") == 0,
        "direct setPreset(Clear)");
}

void testSceneFogAndRainStreaks() {
  env::DynamicWeather weather;
  env::DayNightSky sky;
  auto scene = make<Scene>();
  sky.attachToScene(scene, 32.0, 160.0);

  // Null scene attach is a safe no-op.
  weather.attachToScene(nullptr);
  weather.attachToScene(scene);

  auto cam = perspectiveCamera(60.0, 16.0 / 9.0, 0.1, 2000.0);
  cam->position.set(4.0, 2.5, -7.0);

  // Clear weather sets baseline fog.
  weather.setPreset(env::WeatherPreset::Clear);
  weather.update(0.016, *cam, &sky, nullptr);
  const double clear_far = sky.fog->far;
  const double clear_near = sky.fog->near;
  CHECK(approx(clear_far, 160.0), "Clear preserves base fog far (got %.3f)", clear_far);
  CHECK(approx(clear_near, 32.0), "Clear preserves base fog near (got %.3f)", clear_near);
  CHECK(!weather.isRainVisible(), "Clear keeps rain hidden");

  // Fog tightens fog range compared to Clear.
  weather.setPreset(env::WeatherPreset::Fog);
  weather.update(0.016, *cam, &sky, nullptr);
  CHECK(sky.fog->far < clear_far,
        "Fog tightens sky fog far (clear %.2f -> fog %.2f)", clear_far, sky.fog->far);
  CHECK(sky.fog->near < clear_near,
        "Fog tightens sky fog near (clear %.2f -> fog %.2f)", clear_near, sky.fog->near);
  CHECK(!weather.isRainVisible(), "Fog keeps rain hidden");

  // Rain enables rain streak lines with finite vertices.
  weather.setPreset(env::WeatherPreset::Rain);
  weather.update(0.016, *cam, &sky, nullptr);
  CHECK(weather.isRainVisible(), "Rain makes rain visible");

  Object3D* rain_obj = scene->getObjectByName("pe_weather_rain_lines");
  CHECK(rain_obj != nullptr, "rain lines object attached to scene");
  auto rain_lines = std::dynamic_pointer_cast<LineSegments>(rain_obj ? rain_obj->shared_from_this() : nullptr);
  CHECK(rain_lines != nullptr && rain_lines->geometry != nullptr,
        "attached object is LineSegments with geometry");
  if (rain_lines && rain_lines->geometry) {
    CHECK(rain_lines->visible, "rain_lines visible during Rain");
    CHECK(!rain_lines->frustumCulled && rain_lines->renderOrder == 910,
          "rain_lines frustumCulled=false and renderOrder=910");
    CHECK(rain_lines->material != nullptr && rain_lines->material->transparent &&
              !rain_lines->material->depthWrite,
          "rain material transparent with depthWrite=false");

    const AttrPtr pos_attr = rain_lines->geometry->getAttribute("position");
    CHECK(pos_attr != nullptr && pos_attr->count() > 0u,
          "rain position attribute populated");
    if (pos_attr) {
      bool all_finite = true;
      bool in_bounds = true;
      for (size_t i = 0; i < pos_attr->f32.size(); ++i) {
        if (!std::isfinite(pos_attr->f32[i])) {
          all_finite = false;
          break;
        }
      }
      CHECK(all_finite, "all rain vertex coordinates are finite (no NaN/Inf)");
      for (size_t i = 0; i + 5 < pos_attr->f32.size(); i += 6) {
        const double px = pos_attr->f32[i + 0];
        const double py = pos_attr->f32[i + 1];
        const double pz = pos_attr->f32[i + 2];
        const double dx = px - cam->position.x;
        const double dy = py - cam->position.y;
        const double dz = pz - cam->position.z;
        if (std::fabs(dx) > 15.0 || dy < -5.0 || dy > 15.5 || std::fabs(dz) > 15.0) {
          in_bounds = false;
          break;
        }
      }
      CHECK(in_bounds, "rain streak endpoints stay near camera box");
    }
  }

  // Switching back to Clear hides rain and restores fog.
  weather.setPreset(env::WeatherPreset::Clear);
  weather.update(0.016, *cam, nullptr, nullptr);
  CHECK(!weather.isRainVisible(), "Clear hides rain again");

  // Non-finite dt and null sky/audio pointers are safe.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  weather.setPreset(env::WeatherPreset::Rain);
  weather.update(nan, *cam, nullptr, nullptr);
  weather.update(inf, *cam, nullptr, nullptr);
  weather.update(-1.0, *cam, nullptr, nullptr);
  CHECK(weather.isRainVisible(), "rain remains valid after non-finite/negative dt");
}

void testStormLightningAndDelayedThunder() {
  env::DynamicWeather weather;
  env::DayNightSky sky;
  auto cam = perspectiveCamera(60.0, 16.0 / 9.0, 0.1, 2000.0);
  cam->position.set(0.0, 5.0, 0.0);

  weather.setPreset(env::WeatherPreset::Storm);
  CHECK(approx(weather.fogDensityScale(), 0.38), "Storm fog scale is 0.38");

  const double dt = 0.02;
  double sim_time = 0.0;
  int flash_count = 0;
  int thunder_count = 0;
  bool has_pending_flash = false;
  double pending_flash_time = 0.0;
  double pending_flash_dist = 0.0;

  for (int step = 0; step < 750; ++step) {  // 15.0 seconds total
    env::WeatherAudioEvent audio;
    weather.update(dt, *cam, &sky, &audio);
    sim_time += dt;

    if (audio.lightning_flash_now) {
      CHECK(approx(weather.lightningFlashAlpha(), 1.0, 1e-6),
            "lightningFlashAlpha spikes to 1.0 on flash");
      CHECK(audio.lightning_distance_m >= 180.0 && audio.lightning_distance_m <= 1030.0,
            "lightning distance within [180, 1030] m (got %.2f)",
            audio.lightning_distance_m);
      // Hemisphere ambient should be boosted during active flash.
      const double base_hemi = 0.24 + 0.96 * (1.0 - sky.darkness());
      CHECK(sky.hemi->intensity > base_hemi + 1.0,
            "hemi intensity boosts during lightning flash (%.3f vs base %.3f)",
            sky.hemi->intensity, base_hemi);

      has_pending_flash = true;
      pending_flash_time = sim_time;
      pending_flash_dist = audio.lightning_distance_m;
      ++flash_count;
    }

    if (audio.thunder_now) {
      CHECK(has_pending_flash, "thunder arrives after a recorded lightning flash");
      const double expected_delay = pending_flash_dist / 343.0;
      const double measured_delay = sim_time - pending_flash_time;
      CHECK(measured_delay >= expected_delay - 1e-6 &&
                measured_delay <= expected_delay + dt + 1e-6,
            "thunder speed-of-sound delay matches distance/343 (expected %.4fs, got %.4fs)",
            expected_delay, measured_delay);
      CHECK(approx(audio.lightning_distance_m, pending_flash_dist, 1e-6),
            "thunder reports matching lightning distance (%.2f vs %.2f)",
            audio.lightning_distance_m, pending_flash_dist);
      const double expected_intensity =
          std::clamp(1.0 - pending_flash_dist / 1400.0, 0.25, 1.0);
      CHECK(approx(audio.intensity, expected_intensity, 1e-6) &&
                audio.intensity >= 0.25 && audio.intensity <= 1.0,
            "thunder intensity in [0.25, 1.0] and matches distance ramp (%.4f)",
            audio.intensity);
      has_pending_flash = false;
      ++thunder_count;
    }
  }

  CHECK(flash_count >= 1, "at least 1 lightning flash fired in 15s Storm (got %d)", flash_count);
  CHECK(thunder_count >= 1, "at least 1 delayed thunder arrived in 15s Storm (got %d)",
        thunder_count);

  // Advance 2 seconds in Clear to confirm flash alpha and hemi intensity settle cleanly.
  weather.setPreset(env::WeatherPreset::Clear);
  for (int i = 0; i < 10; ++i) {
    weather.update(0.2, *cam, &sky, nullptr);
  }
  const double base_hemi = 0.24 + 0.96 * (1.0 - sky.darkness());
  CHECK(approx(weather.lightningFlashAlpha(), 0.0, 1e-6),
        "lightningFlashAlpha decays to 0");
  CHECK(approx(sky.hemi->intensity, base_hemi, 1e-6),
        "hemi intensity returns to exact baseline without drift (%.6f vs %.6f)",
        sky.hemi->intensity, base_hemi);
}

}  // namespace

int main() {
  testPresetsAndCycle();
  testSceneFogAndRainStreaks();
  testStormLightningAndDelayedThunder();
  if (failures == 0) {
    std::printf("weather: all checks passed\n");
    return 0;
  }
  std::printf("weather: %d check(s) failed\n", failures);
  return 1;
}
