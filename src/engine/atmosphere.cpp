// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/atmosphere.h"

#include <algorithm>
#include <cmath>

#include "engine/geometries.h"

namespace fs::env {

DayNightSky::DayNightSky() {
  uSunDir = fs::uniform(fs::Vector3(0.0, 1.0, 0.0));
  uZenith = fs::uniform(fs::Color(0x3a74c6));
  uHorizon = fs::uniform(fs::Color(0xc2d3e4));
  uSunColor = fs::uniform(fs::Color(0xfff2d0));

  fs::GeometryPtr geo = fs::sphereGeometry(1.0, 32, 16);
  fs::MaterialParams params;
  params.side = fs::Side::Back;
  params.depthWrite = false;
  params.depthTest = true;
  params.fog = false;

  const std::string vertex_shader = R"GLSL(
    varying vec3 vDir;
    void main() {
      vDir = normalize(position);
      vec4 p = modelViewMatrix * vec4(position, 0.0);
      gl_Position = projectionMatrix * vec4(p.xyz, 1.0);
      gl_Position.z = gl_Position.w; // far plane for Early-Z rejection
    })GLSL";

  const std::string fragment_shader = R"GLSL(
    uniform vec3 uSunDir;
    uniform vec3 uZenith;
    uniform vec3 uHorizon;
    uniform vec3 uSunColor;
    varying vec3 vDir;
    void main() {
      vec3 d = normalize(vDir);
      float h = clamp(d.y, -0.2, 1.0);
      float t = pow(1.0 - max(h, 0.0), 3.2);
      vec3 col = mix(uZenith, uHorizon, t);
      // Below the horizon: blend into the fog horizon color so terrain merges cleanly.
      col = mix(col, uHorizon, 1.0 - smoothstep(-0.08, 0.0, d.y));
      // Subtle horizon glow on the sunward side.
      vec3 horizDir = normalize(vec3(d.x, 0.0, d.z) + vec3(1e-5, 0.0, 0.0));
      vec3 sunHoriz = normalize(vec3(uSunDir.x, 0.0, uSunDir.z) + vec3(1e-5, 0.0, 0.0));
      float sunAz = max(dot(horizDir, sunHoriz), 0.0);
      float horizonBand = exp(-max(h, 0.0) * 7.0);
      col += uSunColor * pow(sunAz, 4.0) * horizonBand * 0.14;
      // Smooth sun halo and disk.
      float s = max(dot(d, uSunDir), 0.0);
      col += uSunColor * (pow(s, 900.0) * 6.0 + pow(s, 24.0) * 0.22 + pow(s, 4.0) * 0.06);
      gl_FragColor = vec4(col, 1.0);
      #include <tonemapping_fragment>
      #include <colorspace_fragment>
    })GLSL";

  fs::MaterialPtr mat = fs::shaderMaterial(
      vertex_shader,
      fragment_shader,
      {{"uSunDir", uSunDir},
       {"uZenith", uZenith},
       {"uHorizon", uHorizon},
       {"uSunColor", uSunColor}},
      params);
  mat->name = "day_night_sky";

  dome = fs::make<fs::Mesh>(geo, mat);
  dome->frustumCulled = false;
  dome->renderOrder = 1000;
  dome->name = "sky_dome";

  sun = fs::directionalLight(fs::Color(0xfff4e0), 3.2);
  sun->name = "sky_sun";
  sun->castShadow = true;
  if (sun->shadow.camera) {
    fs::Camera& sc = *sun->shadow.camera;
    sc.left = -80.0;
    sc.right = 80.0;
    sc.top = 80.0;
    sc.bottom = -80.0;
    sc.near = 60.0;
    sc.far = 640.0;
    sc.updateProjectionMatrix();
  }
  sun->shadow.mapSize.set(2048.0, 2048.0);
  sun->shadow.bias = -0.0004;
  sun->shadow.normalBias = 0.25;
  sun->shadow.radius = 1.6;

  hemi = fs::hemisphereLight(fs::Color(0xbfd6ff), fs::Color(0x6b6a55), 1.2);
  hemi->name = "sky_hemi";

  fog = std::make_shared<fs::Fog>(fs::Color(0xc2d3e4), 32.0, 160.0);

  setPreset(TimePreset::Noon);
}

void DayNightSky::attachToScene(const std::shared_ptr<fs::Scene>& scene,
                                double fog_near,
                                double fog_far) {
  if (!scene) return;
  if (dome) scene->add(dome);
  if (sun) {
    scene->add(sun);
    if (sun->target) scene->add(sun->target);
  }
  if (hemi) scene->add(hemi);
  if (!fog) {
    fog = std::make_shared<fs::Fog>(fs::Color(0xc2d3e4), fog_near, fog_far);
  }
  fog->near = fog_near;
  fog->far = fog_far;
  scene->fog = fog;
}

void DayNightSky::setSun(double elevation_deg, double azimuth_deg) {
  elevation_deg_ = elevation_deg;
  azimuth_deg_ = azimuth_deg;

  const double el = elevation_deg_ * fs::DEG;
  const double az = azimuth_deg_ * fs::DEG;
  // Compass azimuth: 0 = north (-Z), 90 = east (+X).
  fs::Vector3 dir(std::sin(az) * std::cos(el),
                  std::sin(el),
                  -std::cos(az) * std::cos(el));
  dir.normalize();
  if (uSunDir) {
    std::get<fs::Vector3>(uSunDir->value).copy(dir);
  }

  // Orthogonal shadow-map basis: light_right_ = up x dir, light_up_ = dir x light_right_.
  light_right_.set(dir.z, 0.0, -dir.x);
  if (light_right_.lengthSq() < 1e-12) {
    light_right_.set(1.0, 0.0, 0.0);
  } else {
    light_right_.normalize();
  }
  light_up_.crossVectors(dir, light_right_);
  if (light_up_.lengthSq() < 1e-12) {
    light_up_.set(0.0, 0.0, 1.0);
  } else {
    light_up_.normalize();
  }

  // Smooth color and intensity ramps across day, golden hour, twilight, and moonlit night.
  const double day = fs::smoothstepD(-4.0, 18.0, elevation_deg_);
  const double warm = 1.0 - fs::smoothstepD(2.0, 30.0, elevation_deg_);
  const double twilight = fs::smoothstepD(-6.0, -1.0, elevation_deg_) *
                          (1.0 - fs::smoothstepD(1.5, 11.0, elevation_deg_));
  darkness_ = fs::clampD(1.0 - fs::smoothstepD(-15.75, 18.25, elevation_deg_), 0.0, 1.0);

  fs::Color sun_col(0.60, 0.74, 0.94);
  sun_col.lerp(fs::Color(1.00, 0.66, 0.38), fs::smoothstepD(-8.0, 2.0, elevation_deg_));
  sun_col.lerp(fs::Color(1.00, 0.96, 0.88), fs::smoothstepD(10.0, 38.0, elevation_deg_));

  if (sun) {
    sun->color.copy(sun_col);
    sun->intensity = fs::lerpD(0.16, 3.20, day);
    sun->position.copy(dir).multiplyScalar(300.0);
  }

  if (uSunColor) {
    fs::Color sky_sun = sun_col;
    sky_sun.multiplyScalar(fs::lerpD(0.22, 1.0, day));
    std::get<fs::Color>(uSunColor->value).copy(sky_sun);
  }

  if (hemi) {
    hemi->intensity = 0.24 + 0.96 * day;
    fs::Color hemi_sky(0x6482bc);
    hemi_sky.lerp(fs::Color(0xbfd6ff), day);
    hemi->color.copy(hemi_sky);
    fs::Color hemi_ground(0x3a3738);
    hemi_ground.lerp(fs::Color(0x6b6a55), day);
    hemi->groundColor.copy(hemi_ground);
  }

  fs::Color zenith(0x060b18);
  zenith.lerp(fs::Color(0x3a74c6), day);
  zenith.lerp(fs::Color(0x13203d), twilight * 0.55);

  fs::Color horizon(0x141d30);
  horizon.lerp(fs::Color(0xc2d3e4), day);
  horizon.lerp(fs::Color(0xf0b890), warm * day * 0.45);
  horizon.lerp(fs::Color(0x6c4c60), twilight * 0.38);

  if (uZenith) std::get<fs::Color>(uZenith->value).copy(zenith);
  if (uHorizon) std::get<fs::Color>(uHorizon->value).copy(horizon);
  if (fog) fog->color.copy(horizon);
}

void DayNightSky::setTimeHours(double hours_0_24) {
  if (!std::isfinite(hours_0_24)) return;
  double h = std::fmod(hours_0_24, 24.0);
  if (h < 0.0) h += 24.0;
  if (h >= 24.0) h -= 24.0;
  if (h == 0.0) h = 0.0;
  time_hours_ = h;

  double elev = 0.0;
  double azim = 0.0;
  if (h >= 6.0 && h <= 19.0) {
    // Daylight arc: sunrise 06:00 (0 deg), peak ~58 deg near 12:30-13:00, sunset 19:00 (0 deg).
    const double phase = (h - 6.0) / 13.0;
    elev = 58.0 * std::sin(phase * fs::PI);
    azim = 90.0 + 180.0 * phase;  // East -> South -> West
  } else {
    // Night arc: sunset 19:00 (0 deg), trough -28 deg at 00:30, sunrise 06:00 (0 deg).
    const double since_sunset = (h >= 19.0) ? (h - 19.0) : (h + 5.0);
    const double phase = since_sunset / 11.0;
    elev = -28.0 * std::sin(phase * fs::PI);
    azim = 270.0 + 180.0 * phase;  // West -> North -> East
  }
  azim = std::fmod(azim, 360.0);
  if (azim < 0.0) azim += 360.0;
  setSun(elev, azim);
}

void DayNightSky::setPreset(TimePreset preset) {
  switch (preset) {
    case TimePreset::Dawn:
      setTimeHours(6.17);
      break;
    case TimePreset::Noon:
      setTimeHours(13.5);
      break;
    case TimePreset::Dusk:
      setTimeHours(19.33);
      break;
    case TimePreset::Night:
      setTimeHours(23.25);
      break;
  }
}

void DayNightSky::advance(double dt_s, double hours_per_second) {
  if (!std::isfinite(dt_s) || !std::isfinite(hours_per_second)) return;
  setTimeHours(time_hours_ + dt_s * hours_per_second);
}

void DayNightSky::follow(const fs::Camera& camera, const fs::Vector3& focus) {
  if (dome) {
    dome->position.copy(camera.position);
    dome->scale.setScalar(1.0);
  }
  const fs::Vector3 dir = uSunDir ? std::get<fs::Vector3>(uSunDir->value)
                                  : fs::Vector3(0.0, 1.0, 0.0);
  double fx = focus.x;
  double fy = focus.y;
  double fz = focus.z;
  if (sun && sun->castShadow && sun->shadow.camera) {
    const fs::Camera& cam = *sun->shadow.camera;
    const double map_x = sun->shadow.mapSize.x > 0.0 ? sun->shadow.mapSize.x : 1024.0;
    const double span = cam.right - cam.left;
    const double texel = span > 1e-6 ? (span / map_x) : 1.0;
    if (texel > 1e-6 && light_right_.lengthSq() > 1e-12 && light_up_.lengthSq() > 1e-12) {
      const fs::Vector3& r = light_right_;
      const fs::Vector3& u = light_up_;
      const double a = fs::jsRound((fx * r.x + fy * r.y + fz * r.z) / texel) * texel;
      const double b = fs::jsRound((fx * u.x + fy * u.y + fz * u.z) / texel) * texel;
      const double c = fs::jsRound((fx * dir.x + fy * dir.y + fz * dir.z) / texel) * texel;
      fx = r.x * a + u.x * b + dir.x * c;
      fy = r.y * a + u.y * b + dir.y * c;
      fz = r.z * a + u.z * b + dir.z * c;
    }
  }
  if (sun) {
    sun->position.set(fx + dir.x * 300.0, fy + dir.y * 300.0, fz + dir.z * 300.0);
    if (sun->target) {
      sun->target->position.set(fx, fy, fz);
      sun->target->updateMatrixWorld();
    }
  }
}

void BeamSpotlightRig::attachToScene(const std::shared_ptr<fs::Scene>& scene,
                                     const fs::Color& color,
                                     double intensity,
                                     double distance_m,
                                     double angle_rad,
                                     double penumbra) {
  base_intensity_ = intensity;
  enabled_ = false;

  spot_ = fs::spotLight(color, 0.0, distance_m, angle_rad, penumbra);
  spot_->name = "beam_spotlight";
  spot_->castShadow = false;
  if (spot_->target) spot_->target->name = "beam_spotlight_target";

  const double safe_dist = (std::isfinite(distance_m) && distance_m > 0.05) ? distance_m : 42.0;
  const double clamped_angle = fs::clampD(std::isfinite(angle_rad) ? angle_rad : 0.42, 0.05, 1.35);
  const double radius = std::max(0.18, std::tan(clamped_angle) * safe_dist);

  // Open-ended cone: apex at local y = 0, widening along local -Y to y = -safe_dist.
  fs::GeometryPtr cone_geo = fs::coneGeometry(radius, safe_dist, 20, 8, true);
  cone_geo->translate(0.0, -safe_dist * 0.5, 0.0);
  cone_geo->computeBoundingSphere();

  fs::MaterialParams params;
  params.color = color;
  params.transparent = true;
  params.opacity = 0.10;
  params.depthWrite = false;
  params.depthTest = true;
  params.side = fs::Side::Double;
  params.blending = fs::Blending::Additive;
  params.fog = false;
  params.toneMapped = false;

  fs::MaterialPtr cone_mat = fs::basic(params);
  cone_mat->name = "beam_cone";

  cone_mesh_ = fs::make<fs::Mesh>(cone_geo, cone_mat);
  cone_mesh_->name = "beam_cone_mesh";
  cone_mesh_->frustumCulled = false;
  cone_mesh_->renderOrder = 900;
  cone_mesh_->visible = false;
  cone_mesh_->castShadow = false;
  cone_mesh_->receiveShadow = false;
  cone_mesh_->userData["base_distance"] = safe_dist;

  if (scene) {
    scene->add(spot_);
    if (spot_->target) scene->add(spot_->target);
    scene->add(cone_mesh_);
  }
}

void BeamSpotlightRig::setEnabled(bool enabled) noexcept {
  enabled_ = enabled;
  if (cone_mesh_) cone_mesh_->visible = enabled_;
  if (spot_) {
    spot_->intensity = enabled_ ? base_intensity_ : 0.0;
  }
}

void BeamSpotlightRig::update(const fs::Vector3& origin,
                              const fs::Vector3& forward_dir,
                              double darkness,
                              double range_m) {
  fs::Vector3 dir = forward_dir;
  if (!std::isfinite(dir.x) || !std::isfinite(dir.y) || !std::isfinite(dir.z) ||
      dir.lengthSq() < 1e-12) {
    dir.set(0.0, 0.0, -1.0);
  } else {
    dir.normalize();
  }

  const double safe_range = (std::isfinite(range_m) && range_m > 0.05) ? range_m : 42.0;
  const double dark = std::isfinite(darkness) ? fs::clampD(darkness, 0.0, 1.0) : 0.5;

  if (spot_) {
    spot_->position.copy(origin);
    spot_->distance = safe_range;
    if (spot_->target) {
      spot_->target->position.set(origin.x + dir.x * safe_range,
                                  origin.y + dir.y * safe_range,
                                  origin.z + dir.z * safe_range);
    }
    spot_->intensity = enabled_ ? base_intensity_ * (0.65 + 0.65 * dark) : 0.0;
  }

  if (cone_mesh_) {
    cone_mesh_->visible = enabled_;
    cone_mesh_->position.copy(origin);
    const fs::Vector3 cone_axis(0.0, -1.0, 0.0);
    cone_mesh_->quaternion.setFromUnitVectors(cone_axis, dir);

    const auto it = cone_mesh_->userData.find("base_distance");
    const double base_dist = (it != cone_mesh_->userData.end() && it->second > 1e-3)
                                 ? it->second
                                 : safe_range;
    const double scale_factor = safe_range / base_dist;
    cone_mesh_->scale.setScalar(scale_factor);

    if (cone_mesh_->material) {
      cone_mesh_->material->opacity = 0.04 + 0.18 * dark;
    }
  }
}

}  // namespace fs::env
