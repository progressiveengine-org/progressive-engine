// SPDX-License-Identifier: AGPL-3.0-only
// LINK: engine core platform
/**
 * Unit tests for generic Biome & Season Atmosphere system.
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>

#include "engine/atmosphere.h"
#include "engine/biomes.h"
#include "engine/engine.h"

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

bool approx(double a, double b, double eps = 1e-5) {
  return std::fabs(a - b) <= eps;
}

bool colorFinite(const Color& c) {
  return std::isfinite(c.r) && std::isfinite(c.g) && std::isfinite(c.b);
}

bool colorClose(const Color& a, const Color& b, double eps = 1e-4) {
  return approx(a.r, b.r, eps) && approx(a.g, b.g, eps) && approx(a.b, b.b, eps);
}

size_t countLights(Scene& scene) {
  size_t lights = 0;
  scene.traverse([&](Object3D& obj) {
    if (obj.type == ObjectType::Light) {
      ++lights;
    }
  });
  return lights;
}

void testSeasonNamesAndWrapAround() {
  env::BiomeAtmosphereField field;
  CHECK(field.profileCount() == 1u, "initial default profile count is 1");
  CHECK(field.zoneCount() == 0u, "initial zone count is 0");
  CHECK(field.season() == env::Season::Spring, "initial season is Spring");

  CHECK(std::strcmp(env::seasonName(env::Season::Spring), "SPRING") == 0,
        "seasonName(Spring) == SPRING");
  CHECK(std::strcmp(env::seasonName(env::Season::Summer), "SUMMER") == 0,
        "seasonName(Summer) == SUMMER");
  CHECK(std::strcmp(env::seasonName(env::Season::Autumn), "AUTUMN") == 0,
        "seasonName(Autumn) == AUTUMN");
  CHECK(std::strcmp(env::seasonName(env::Season::Winter), "WINTER") == 0,
        "seasonName(Winter) == WINTER");

  const env::Season expected_order[4] = {
      env::Season::Summer,
      env::Season::Autumn,
      env::Season::Winter,
      env::Season::Spring,
  };
  for (const env::Season exp : expected_order) {
    field.cycleSeason();
    CHECK(field.season() == exp, "cycleSeason reached %s", env::seasonName(exp));
  }
}

void testDefaultSeasonSamplingAndMeltSnow() {
  env::BiomeAtmosphereField field;
  const Vector3 origin(0.0, 0.0, 0.0);

  const env::Season seasons[4] = {
      env::Season::Spring,
      env::Season::Summer,
      env::Season::Autumn,
      env::Season::Winter,
  };

  env::BlendedBiomeAtmosphere last{};
  for (const env::Season s : seasons) {
    field.setSeason(s);
    last = field.sample(origin);
    CHECK(last.dominant_profile_index == 0u, "%s dominant profile is default", env::seasonName(s));
    CHECK(last.dominant_weight > 0.99, "%s dominant weight is 1", env::seasonName(s));
    CHECK(colorFinite(last.zenith_tint) && colorFinite(last.horizon_tint) &&
              colorFinite(last.fog_tint) && colorFinite(last.hemi_sky_tint) &&
              colorFinite(last.hemi_ground_tint) && colorFinite(last.particle_color),
          "%s sampled colors are finite", env::seasonName(s));
    CHECK(last.sun_intensity_scale > 0.0 && std::isfinite(last.sun_intensity_scale),
          "%s sun_intensity_scale is positive finite", env::seasonName(s));
    CHECK(last.fog_near_scale > 0.0 && last.fog_far_scale > 0.0,
          "%s fog scales are positive", env::seasonName(s));
    if (s == env::Season::Winter) {
      CHECK(last.snow_cover > 0.9, "Winter default profile has snow cover (got %.3f)",
            last.snow_cover);
      CHECK(last.ambient_style == env::BiomeAmbientStyle::Snowflakes,
            "Winter default profile auto-activates Snowflakes");
    } else {
      CHECK(approx(last.snow_cover, 0.0, 1e-6),
            "%s default profile has zero snow cover (got %.3f)", env::seasonName(s),
            last.snow_cover);
    }
  }

  // Add non-melting alpine profile and melting volcanic profile.
  env::BiomeAtmosphereProfile alpine;
  alpine.id = "alpine";
  alpine.particle_density = 0.45;
  alpine.fog_far_scale = 0.75;
  alpine.ambient_particle_color = Color(0xffffff);
  const std::size_t alpine_idx = field.addProfile(alpine);

  env::BiomeAtmosphereProfile volcanic;
  volcanic.id = "volcanic";
  volcanic.melt_snow = true;
  volcanic.particle_density = 0.75;
  volcanic.fog_far_scale = 0.65;
  volcanic.ambient_particle_color = Color(0xff7a38);
  volcanic.ambient_style = env::BiomeAmbientStyle::FoundryEmbers;
  const std::size_t volcanic_idx = field.addProfile(volcanic);

  env::BiomeZoneVolume alpine_zone;
  alpine_zone.profile_index = alpine_idx;
  alpine_zone.center.set(100.0, 0.0, 0.0);
  alpine_zone.radius_m = 30.0;
  alpine_zone.blend_width_m = 10.0;
  field.addZone(alpine_zone);

  env::BiomeZoneVolume volcanic_zone;
  volcanic_zone.profile_index = volcanic_idx;
  volcanic_zone.center.set(-100.0, 0.0, 0.0);
  volcanic_zone.radius_m = 30.0;
  volcanic_zone.blend_width_m = 10.0;
  field.addZone(volcanic_zone);

  field.setSeason(env::Season::Winter);
  const auto alpine_w = field.sample(Vector3(100.0, 0.0, 0.0));
  const auto volcanic_w = field.sample(Vector3(-100.0, 0.0, 0.0));
  CHECK(alpine_w.snow_cover > 0.9, "Winter alpine profile accumulates snow (got %.3f)",
        alpine_w.snow_cover);
  CHECK(approx(volcanic_w.snow_cover, 0.0, 1e-6),
        "Winter volcanic profile with melt_snow=true melts snow (got %.3f)",
        volcanic_w.snow_cover);
  CHECK(volcanic_w.ambient_style == env::BiomeAmbientStyle::FoundryEmbers,
        "Winter volcanic preserves FoundryEmbers style");

  // Spring drops alpine snow cover back to zero.
  field.setSeason(env::Season::Spring);
  const auto alpine_sp = field.sample(Vector3(100.0, 0.0, 0.0));
  CHECK(approx(alpine_sp.snow_cover, 0.0, 1e-6),
        "Spring alpine snow cover is zero (got %.3f)", alpine_sp.snow_cover);
}

void testSpatialAndVerticalBlending() {
  env::BiomeAtmosphereField field;

  env::BiomeAtmosphereProfile base_prof;
  base_prof.id = "surface";
  base_prof.zenith_tint = Color(0x3a74c6);
  base_prof.fog_tint = Color(0xc2d3e4);
  base_prof.particle_density = 0.25;
  base_prof.acoustic_reverb = 0.15;
  base_prof.fog_far_scale = 1.0;
  base_prof.sun_intensity_scale = 1.0;
  const std::size_t base_idx = field.addProfile(base_prof);
  field.setDefaultProfileIndex(base_idx);

  env::BiomeAtmosphereProfile rift_prof;
  rift_prof.id = "rift_chasm";
  rift_prof.zenith_tint = Color(0x401028);
  rift_prof.fog_tint = Color(0x501830);
  rift_prof.ambient_particle_color = Color(0xd04070);
  rift_prof.sky_tint_strength = 0.8;
  rift_prof.fog_near_scale = 0.4;
  rift_prof.fog_far_scale = 0.5;
  rift_prof.sun_intensity_scale = 0.45;
  rift_prof.particle_density = 0.85;
  rift_prof.acoustic_reverb = 0.75;
  rift_prof.melt_snow = true;
  rift_prof.ambient_style = env::BiomeAmbientStyle::RiftAsh;
  const std::size_t rift_idx = field.addProfile(rift_prof);

  // Horizontal zone centered at x=50, radius 20, blend width 10 (inner 15, outer 25).
  env::BiomeZoneVolume zone;
  zone.profile_index = rift_idx;
  zone.center.set(50.0, 0.0, 0.0);
  zone.radius_m = 20.0;
  zone.blend_width_m = 10.0;
  zone.min_y = -25.0;
  zone.max_y = -5.0;
  zone.y_blend_m = 3.0;
  const std::uint32_t zid = field.addZone(zone);
  CHECK(zid == 1u, "auto-generated zone_id starts at 1");

  // At y=0 (surface, outside vertical max_y=-5 with y_blend=3), zone must not affect surface.
  const auto surface_under = field.sample(Vector3(50.0, 0.0, 0.0));
  CHECK(surface_under.dominant_profile_index == base_idx,
        "surface y=0 stays on base profile");
  CHECK(approx(surface_under.particle_density, 0.25, 1e-5),
        "surface y=0 keeps base particle density (got %.4f)", surface_under.particle_density);
  CHECK(approx(surface_under.fog_far_scale, 1.0, 1e-5),
        "surface y=0 keeps base fog far scale (got %.4f)", surface_under.fog_far_scale);

  // Inside zone center at y=-12 (underground chasm).
  const auto chasm_center = field.sample(Vector3(50.0, -12.0, 0.0));
  CHECK(chasm_center.dominant_profile_index == rift_idx,
        "underground y=-12 center is dominated by rift profile");
  CHECK(chasm_center.dominant_weight > 0.99, "chasm center weight is ~1 (got %.4f)",
        chasm_center.dominant_weight);
  CHECK(approx(chasm_center.particle_density, 0.85, 1e-5),
        "chasm center particle density == 0.85 (got %.4f)", chasm_center.particle_density);
  CHECK(approx(chasm_center.fog_far_scale, 0.5, 1e-5),
        "chasm center fog_far_scale == 0.5 (got %.4f)", chasm_center.fog_far_scale);
  CHECK(approx(chasm_center.sun_intensity_scale, 0.45, 1e-5),
        "chasm center sun_intensity_scale == 0.45 (got %.4f)", chasm_center.sun_intensity_scale);
  CHECK(approx(chasm_center.acoustic_reverb, 0.75, 1e-5),
        "chasm center acoustic_reverb == 0.75 (got %.4f)", chasm_center.acoustic_reverb);
  CHECK(chasm_center.ambient_style == env::BiomeAmbientStyle::RiftAsh,
        "chasm center style is RiftAsh");

  // Horizontal mid-blend at dist=20 (edge of radius), y=-12 => weight ~0.5.
  const auto mid_blend = field.sample(Vector3(70.0, -12.0, 0.0));
  CHECK(mid_blend.particle_density > 0.25 && mid_blend.particle_density < 0.85,
        "horizontal mid-blend density strictly between base and rift (got %.4f)",
        mid_blend.particle_density);
  CHECK(mid_blend.fog_far_scale > 0.5 && mid_blend.fog_far_scale < 1.0,
        "horizontal mid-blend fog_far_scale strictly between (got %.4f)",
        mid_blend.fog_far_scale);
  CHECK(approx(mid_blend.dominant_weight, 0.5, 0.05),
        "mid-blend dominant weight is ~0.5 (got %.4f)", mid_blend.dominant_weight);

  // Outside horizontal blend (dist=35 > outer 25), y=-12 => pure base.
  const auto outside = field.sample(Vector3(85.0, -12.0, 0.0));
  CHECK(outside.dominant_profile_index == base_idx, "outside horizontal zone returns base profile");
  CHECK(approx(outside.particle_density, 0.25, 1e-5),
        "outside density matches base (got %.4f)", outside.particle_density);
  CHECK(approx(outside.fog_far_scale, 1.0, 1e-5),
        "outside fog scale matches base (got %.4f)", outside.fog_far_scale);

  // Priority override test: higher-priority zone smoothly wins overlap.
  env::BiomeAtmosphereProfile poison_prof;
  poison_prof.id = "acid";
  poison_prof.fog_far_scale = 0.2;
  poison_prof.particle_density = 0.95;
  poison_prof.melt_snow = true;
  poison_prof.ambient_style = env::BiomeAmbientStyle::Spores;
  const std::size_t poison_idx = field.addProfile(poison_prof);

  env::BiomeZoneVolume high_prio;
  high_prio.profile_index = poison_idx;
  high_prio.center.set(50.0, 0.0, 0.0);
  high_prio.radius_m = 8.0;
  high_prio.blend_width_m = 4.0;
  high_prio.min_y = -25.0;
  high_prio.max_y = -5.0;
  high_prio.y_blend_m = 3.0;
  high_prio.priority = 10;
  field.addZone(high_prio);

  const auto overlap = field.sample(Vector3(50.0, -12.0, 0.0));
  CHECK(overlap.dominant_profile_index == poison_idx,
        "higher-priority zone dominates overlap center");
  CHECK(overlap.ambient_style == env::BiomeAmbientStyle::Spores,
        "higher-priority zone overrides ambient style");
  CHECK(approx(overlap.fog_far_scale, 0.2, 1e-5),
        "higher-priority zone overrides fog_far_scale (got %.4f)", overlap.fog_far_scale);

  // Vertical transition around max_y=-5 with y_blend=3:
  // y=-1 (surface side) -> low weight; y=-5 (boundary) -> ~0.5; y=-12 -> full.
  const auto y_boundary = field.sample(Vector3(50.0, -5.0, 0.0));
  CHECK(y_boundary.particle_density > 0.25 && y_boundary.particle_density < 0.99,
        "vertical max_y boundary blends smoothly (got %.4f)", y_boundary.particle_density);
}

void testSceneAttachmentAndAmbientParticles() {
  env::BiomeAtmosphereField field;
  env::DayNightSky sky;
  auto scene = make<Scene>();
  sky.attachToScene(scene, 32.0, 160.0);

  const size_t lights_before = countLights(*scene);

  // Null scene attach is a safe no-op.
  field.attachToScene(nullptr);
  field.attachToScene(scene);

  const size_t lights_after = countLights(*scene);
  CHECK(lights_after == lights_before,
        "attachToScene adds zero fs::Light objects (%zu -> %zu)", lights_before, lights_after);

  Object3D* particle_obj = scene->getObjectByName("pe_biomes_ambient_particles");
  CHECK(particle_obj != nullptr, "ambient particle mesh attached to scene");
  auto particle_lines =
      std::dynamic_pointer_cast<LineSegments>(particle_obj ? particle_obj->shared_from_this()
                                                           : nullptr);
  CHECK(particle_lines != nullptr && particle_lines->geometry != nullptr,
        "attached biome particle object is LineSegments with geometry");

  // Add a distinct biome zone to observe DayNightSky modulation.
  env::BiomeAtmosphereProfile swamp;
  swamp.id = "swamp";
  swamp.zenith_tint = Color(0x2a5a48);
  swamp.horizon_tint = Color(0x8eb584);
  swamp.fog_tint = Color(0x7ea87c);
  swamp.hemi_sky_tint = Color(0x8ec098);
  swamp.hemi_ground_tint = Color(0x32402a);
  swamp.ambient_particle_color = Color(0xb8ff9a);
  swamp.sky_tint_strength = 0.85;
  swamp.fog_near_scale = 0.6;
  swamp.fog_far_scale = 0.7;
  swamp.sun_intensity_scale = 0.8;
  swamp.particle_density = 0.9;
  swamp.acoustic_reverb = 0.55;
  swamp.ambient_style = env::BiomeAmbientStyle::Spores;
  const std::size_t swamp_idx = field.addProfile(swamp);

  env::BiomeZoneVolume zone;
  zone.profile_index = swamp_idx;
  zone.center.set(0.0, 0.0, 0.0);
  zone.radius_m = 25.0;
  zone.blend_width_m = 6.0;
  field.addZone(zone);

  auto cam = perspectiveCamera(60.0, 16.0 / 9.0, 0.1, 2000.0);
  cam->position.set(2.0, 1.8, -4.0);

  const Color initial_zenith = std::get<Color>(sky.uZenith->value);
  const double base_sun_intensity = sky.sun->intensity;

  field.update(0.016, *cam, Vector3(0.0, 0.0, 0.0), &sky, 32.0, 160.0);

  CHECK(field.isParticleMeshVisible(), "particle mesh visible with Spores style");
  CHECK(!colorClose(std::get<Color>(sky.uZenith->value), initial_zenith, 1e-3),
        "DayNightSky zenith was tinted by swamp biome");
  CHECK(sky.fog->near < 32.0 && sky.fog->far < 160.0,
        "DayNightSky fog tightened by swamp zone (near=%.2f far=%.2f)",
        sky.fog->near, sky.fog->far);
  CHECK(sky.sun->intensity < base_sun_intensity,
        "DayNightSky sun intensity scaled by swamp zone (%.3f < %.3f)",
        sky.sun->intensity, base_sun_intensity);
  CHECK(countLights(*scene) == lights_before, "update() adds zero extra fs::Light objects");

  if (particle_lines && particle_lines->geometry) {
    const AttrPtr pos_attr = particle_lines->geometry->getAttribute("position");
    const AttrPtr col_attr = particle_lines->geometry->getAttribute("color");
    CHECK(pos_attr != nullptr && pos_attr->f32.size() > 0u, "particle positions populated");
    CHECK(col_attr != nullptr && col_attr->f32.size() == pos_attr->f32.size(),
          "particle colors match position length");
    if (pos_attr && col_attr) {
      bool all_finite = true;
      for (const float v : pos_attr->f32) {
        if (!std::isfinite(v)) {
          all_finite = false;
          break;
        }
      }
      for (const float v : col_attr->f32) {
        if (!std::isfinite(v)) {
          all_finite = false;
          break;
        }
      }
      CHECK(all_finite, "all particle positions and colors are finite");
    }
  }

  // Verify every BiomeAmbientStyle runs cleanly with finite outputs.
  const env::BiomeAmbientStyle styles[] = {
      env::BiomeAmbientStyle::Spores,
      env::BiomeAmbientStyle::Sparks,
      env::BiomeAmbientStyle::ArcaneMotes,
      env::BiomeAmbientStyle::StoneDust,
      env::BiomeAmbientStyle::FoundryEmbers,
      env::BiomeAmbientStyle::Snowflakes,
      env::BiomeAmbientStyle::RiftAsh,
  };
  for (const env::BiomeAmbientStyle st : styles) {
    field.clear();
    env::BiomeAtmosphereProfile prof;
    prof.id = "style_test";
    prof.particle_density = 0.8;
    prof.ambient_particle_color = Color(0xffaa66);
    prof.ambient_style = st;
    const std::size_t idx = field.addProfile(prof);
    field.setDefaultProfileIndex(idx);
    field.update(0.033, *cam, Vector3(0.0, 0.0, 0.0), &sky, 32.0, 160.0);
    CHECK(field.isParticleMeshVisible(), "style %d renders visible particles", static_cast<int>(st));
    if (particle_lines && particle_lines->geometry) {
      const AttrPtr pos_attr = particle_lines->geometry->getAttribute("position");
      CHECK(pos_attr != nullptr && pos_attr->f32.size() > 0u,
            "style %d produced particle vertices", static_cast<int>(st));
      if (pos_attr) {
        bool finite = true;
        for (const float v : pos_attr->f32) {
          if (!std::isfinite(v)) {
            finite = false;
            break;
          }
        }
        CHECK(finite, "style %d vertices are finite", static_cast<int>(st));
      }
    }
  }

  // Non-finite dt and null sky guards.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  field.update(nan, *cam, Vector3(0.0, 0.0, 0.0), &sky, 32.0, 160.0);
  field.update(inf, *cam, Vector3(0.0, 0.0, 0.0), nullptr, 32.0, 160.0);
  field.update(-1.0, *cam, Vector3(0.0, 0.0, 0.0), &sky, 32.0, 160.0);
  CHECK(colorFinite(std::get<Color>(sky.uZenith->value)), "sky remains finite after bad dt");
}

}  // namespace

int main() {
  testSeasonNamesAndWrapAround();
  testDefaultSeasonSamplingAndMeltSnow();
  testSpatialAndVerticalBlending();
  testSceneAttachmentAndAmbientParticles();
  if (failures == 0) {
    std::printf("biomes: all checks passed\n");
    return 0;
  }
  std::printf("biomes: %d check(s) failed\n", failures);
  return 1;
}
