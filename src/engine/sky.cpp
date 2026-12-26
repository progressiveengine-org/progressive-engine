// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/render/sky.ts @ v1.7.7
#include "engine/sky.h"

#include <cmath>

#include "core/js.h"
#include "engine/geometries.h"

namespace fs {

Sky::Sky() {
  GeometryPtr geo = sphereGeometry(1, 32, 16);
  MaterialParams params;
  params.side = Side::Back;
  params.depthWrite = false;
  params.depthTest = true;
  params.fog = false;
  MaterialPtr mat = shaderMaterial(
      R"GLSL(
        varying vec3 vDir;
        void main() {
          vDir = normalize(position);
          vec4 p = modelViewMatrix * vec4(position, 0.0);
          gl_Position = projectionMatrix * vec4(p.xyz, 1.0);
          gl_Position.z = gl_Position.w; // at the far plane
        })GLSL",
      R"GLSL(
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
          // below the horizon: fade to the fog colour so distant terrain blends in
          col = mix(col, uHorizon, smoothstep(0.0, -0.08, d.y));
          float s = max(dot(d, uSunDir), 0.0);
          col += uSunColor * (pow(s, 900.0) * 6.0 + pow(s, 24.0) * 0.22 + pow(s, 4.0) * 0.06);
          gl_FragColor = vec4(col, 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        })GLSL",
      {{"uSunDir", uSunDir}, {"uZenith", uZenith}, {"uHorizon", uHorizon}, {"uSunColor", uSunColor}}, params);
  mat->name = "sky";
  stockMat_ = mat;
  dome = make<Mesh>(geo, mat);
  dome->frustumCulled = false;
  // 3.0.0: draw sky dome AFTER opaque geometry (gl_Position.z = gl_Position.w with GL_LEQUAL) so Early-Z/Hi-Z rejects ~65% occluded pixels!
  dome->renderOrder = 1000;
  dome->name = "sky";
  setSun(52, 215);
}

void Sky::setSun(double elevationDeg, double azimuthDeg) {
  const double el = (elevationDeg * PI) / 180;
  const double az = (azimuthDeg * PI) / 180;
  // compass azimuth: 0 = north (-Z), 90 = east (+X)
  const Vector3 dir(std::sin(az) * std::cos(el), std::sin(el), -std::cos(az) * std::cos(el));
  std::get<Vector3>(uSunDir->value).copy(dir);
  sun->position.copy(dir).multiplyScalar(400);
  const double day = MathUtils::smoothstep(elevationDeg, -4, 18);
  const double warm = 1 - MathUtils::smoothstep(elevationDeg, 2, 30);
  const double twilight = MathUtils::smoothstep(elevationDeg, -6.0, -1.0) * (1.0 - MathUtils::smoothstep(elevationDeg, 1.5, 11.0));
  sun->color.setRGB(1, 0.96 - 0.3 * warm, 0.88 - 0.5 * warm);
  sun->intensity = 3.2 * day;
  hemi->intensity = 0.24 + 0.96 * day;
  // Cool moonlit night sky + subtle warm urban ground bounce at night; standard bright daylight palette by day.
  hemi->color.copy(Color(0x6482bc).lerp(Color(0xbfd6ff), day));
  hemi->groundColor.copy(Color(0x3a3738).lerp(Color(0x6b6a55), day));
  Color zenith = Color(0x060b18).lerp(Color(0x3a74c6), day);
  zenith.lerp(Color(0x13203d), twilight * 0.55);
  Color horizon = Color(0x141d30).lerp(Color(0xc2d3e4), day);
  horizon.lerp(Color(0xf0b890), warm * day * 0.45);
  horizon.lerp(Color(0x6c4c60), twilight * 0.38);
  std::get<Color>(uZenith->value).copy(zenith);
  std::get<Color>(uHorizon->value).copy(horizon);
  fog->color.copy(horizon);
}

void Sky::follow(const Camera& camera, const Vector3& focus) {
  dome->position.copy(camera.position);
  dome->scale.setScalar(1);
  const Vector3& dir = std::get<Vector3>(uSunDir->value);
  double fx = focus.x;
  double fy = focus.y;
  double fz = focus.z;
  if (sun->castShadow) {
    // The shadow box moves with the car.  Moved in whole texels of the shadow map (along the
    // light's own axes) the edges of the shadows stay still instead of crawling.
    const Camera& cam = *sun->shadow.camera;
    const double texel = (cam.right - cam.left) / sun->shadow.mapSize.x;
    const Vector3& r = lightRight_.set(dir.z, 0, -dir.x).normalize();   // up × dir
    const Vector3& u = lightUp_.crossVectors(dir, r);
    const double a = jsRound((fx * r.x + fz * r.z) / texel) * texel;
    const double b = jsRound((fx * u.x + fy * u.y + fz * u.z) / texel) * texel;
    const double c = fx * dir.x + fy * dir.y + fz * dir.z;
    fx = r.x * a + u.x * b + dir.x * c;
    fy = u.y * b + dir.y * c;
    fz = r.z * a + u.z * b + dir.z * c;
  }
  sun->position.set(fx + dir.x * 300, fy + dir.y * 300, fz + dir.z * 300);
  sun->target->position.set(fx, fy, fz);
  sun->target->updateMatrixWorld();
}

}  // namespace fs

// --- 2.6.x lane look (look-1): the look's sky ---
namespace fs {

void Sky::setLook(bool on, bool cheap) {
  if (on == lookOn_ && (!on || cheap == lookCheap_)) return;
  lookOn_ = on;
  if (!on) {
    dome->material = stockMat_;
    return;
  }
  if (!lookMat_ || cheap != lookCheap_) {
    MaterialParams params;
    params.side = Side::Back;
    params.depthWrite = false;
    params.depthTest = true;
    params.fog = false;
    const std::string octaves = cheap ? "3" : "5";
    lookMat_ = shaderMaterial(
        R"GLSL(
        varying vec3 vDir;
        void main() {
          vDir = normalize(position);
          vec4 p = modelViewMatrix * vec4(position, 0.0);
          gl_Position = projectionMatrix * vec4(p.xyz, 1.0);
          gl_Position.z = gl_Position.w; // at the far plane
        })GLSL",
        R"GLSL(
        uniform vec3 uSunDir;
        uniform vec3 uZenith;
        uniform vec3 uHorizon;
        uniform vec3 uSunColor;
        varying vec3 vDir;
        float skyHash(vec2 p) { p = fract(p * vec2(123.34, 456.21)); p += dot(p, p + 45.32); return fract(p.x * p.y); }
        float skyNoise(vec2 p) {
          vec2 i = floor(p); vec2 f = fract(p); f = f * f * (3.0 - 2.0 * f);
          return mix(mix(skyHash(i), skyHash(i + vec2(1.0, 0.0)), f.x), mix(skyHash(i + vec2(0.0, 1.0)), skyHash(i + vec2(1.0, 1.0)), f.x), f.y);
        }
        float skyClouds(vec2 p) {
          float s = 0.0, a = 0.5;
          for (int i = 0; i < )GLSL" + octaves + R"GLSL(; i++) { s += a * skyNoise(p); p = p * 2.03 + vec2(17.1, 9.2); a *= 0.5; }
          return s;
        }
        void main() {
          vec3 d = normalize(vDir);
          float h = max(d.y, 0.0);
          float s = max(dot(d, uSunDir), 0.0);
          // the blue deepens fast above the horizon; the horizon itself is the game's own (the fog's colour)
          vec3 col = mix(uHorizon, uZenith * 0.86, 1.0 - exp(-h * 4.2));
          col = mix(col, uHorizon, smoothstep(0.0, -0.08, d.y));
          // haze lit by the sun: towards it the sky is lighter (as the fog is – render/tiles_patch.cpp LOOK_FOG)
          col += uSunColor * (pow(s, 4.0) * 0.06 + pow(s, 24.0) * 0.22);
          col += uSunColor * pow(s, 8.0) * 0.12 * smoothstep(0.0, 0.1, h) * (1.0 - h);
          // Subtle evening twilight sunset ribbon on the sunward horizon during civil dusk
          float duskArc = smoothstep(0.14, -0.02, uSunDir.y) * smoothstep(-0.14, -0.02, uSunDir.y);
          vec3 horizDir = normalize(vec3(d.x, 0.0, d.z) + vec3(1e-5, 0.0, 0.0));
          vec3 sunHoriz = normalize(vec3(uSunDir.x, 0.0, uSunDir.z) + vec3(1e-5, 0.0, 0.0));
          float sunAzMatch = max(dot(horizDir, sunHoriz), 0.0);
          col += vec3(0.42, 0.20, 0.12) * duskArc * pow(sunAzMatch, 3.0) * exp(-h * 8.5) * 0.55;
          // fair-weather clouds on a plane above: lit from the sun's side, greyer below, gone into the haze far off
          vec2 cp = d.xz / max(d.y, 0.035) * 0.55;
          float c = skyClouds(cp + vec2(3.1, 7.7));
          float cover = smoothstep(0.5, 0.78, c) * smoothstep(0.03, 0.2, d.y);
          vec3 cloud = mix(uZenith, uHorizon, 0.8) * (1.05 + 0.35 * smoothstep(0.5, 0.9, c));
          cloud += uSunColor * (0.08 + 0.3 * pow(s, 3.0)) * dot(uHorizon, vec3(0.3333));
          col = mix(col, cloud, cover * 0.85);
          // Delicate sub-pixel circular pinpoint stars near zenith on clear nights (fade away completely above twilight)
          float nightSky = smoothstep(-0.02, -0.08, uSunDir.y) * smoothstep(0.14, 0.48, h) * (1.0 - cover * 0.85);
          if (nightSky > 0.01) {
            vec2 sp = (d.xz / (h + 0.42)) * 280.0;
            vec2 cell = floor(sp);
            vec2 f = fract(sp);
            float sh = skyHash(cell);
            if (sh > 0.986) {
              vec2 jitter = vec2(0.22 + 0.56 * skyHash(cell + vec2(17.1, 3.7)),
                                 0.22 + 0.56 * skyHash(cell + vec2(5.3, 29.4)));
              float dist = length(f - jitter);
              float rad = mix(0.055, 0.115, (sh - 0.986) / 0.014);
              float star = smoothstep(rad, rad * 0.18, dist) * (0.35 + 0.65 * skyHash(cell + vec2(11.3, 5.7)));
              col += mix(vec3(0.76, 0.86, 1.0), vec3(1.0, 0.90, 0.74), skyHash(cell + vec2(3.1, 19.4))) * (star * nightSky * 0.65);
            }
          }
          col += uSunColor * pow(s, 900.0) * 6.0 * (1.0 - cover);
          gl_FragColor = vec4(col, 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        })GLSL",
        {{"uSunDir", uSunDir}, {"uZenith", uZenith}, {"uHorizon", uHorizon}, {"uSunColor", uSunColor}}, params);
    lookMat_->name = "sky (look)";
    lookCheap_ = cheap;
  }
  dome->material = lookMat_;
}

}  // namespace fs
// --- lane look: end ---
