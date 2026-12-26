// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file sierra_water_shaders.cpp
 * @brief Portable GLSL ES 3.00 / WebGL2 shader builders implementing Sierra Water
 *        3.0.0 optical, wave, caustic, foam, Kelvin wake & anisotropic GGX glint.
 */
#include "water/sierra_water_shaders.h"

namespace fs::sierra {

namespace {

// ---------------------------------------------------------------------------
// Shared GLSL chunk: Sierra Water 3.0.0 optical, wave, caustic, foam & wake math
// ---------------------------------------------------------------------------
const char* const kSierraWaterChunk = R"GLSL(
// ---- Sierra Water 3.0.0 shared shader chunk ----
uniform float uFsWtrTime;
uniform vec3 uFsWtrZenith;
uniform vec3 uFsWtrHorizon;
uniform vec3 uFsWtrSunDir;
uniform vec3 uFsWtrSunColor;
uniform vec3 uOrigin;
uniform sampler2D uFsWtrSurfAtlas;
uniform sampler2D uFsWtrFoamAtlas;
uniform sampler2D uFsWtrCausticAtlas;
uniform sampler2D uFsWtrReflMap;
uniform mat4 uFsWtrReflVP;
uniform float uFsWtrReflReady;
uniform vec2 uFsWtrWind;
uniform float uFsWtrClarity;
uniform vec4 uFsWtrWakes[24];
uniform vec4 uFsWtrWakeDir[24];
// Non-zero while the planar reflection pass itself renders the scene (keeps
// terrain shading out of the shader and avoids sampling the bound texture).
uniform float uFsWtrSkip;
// Live GPU Sierra Water simulation textures (Ultra/NoMercy tiers; 0 = analytic fallback).
uniform float uFsWtrGpuActive;
uniform sampler2D uFsWtrWindMap;
uniform sampler2D uFsWtrWakeMap;
uniform vec4 uFsWtrWakeRegion;
uniform sampler2D uFsWtrFoamMap;
uniform vec4 uFsWtrFoamRegion;
uniform sampler2D uFsWtrRainMap;
uniform vec4 uFsWtrRainArea;
uniform float uFsWtrBasinCarve;
uniform vec4 uFsWtrBasinRect;

float swSaturate(float x) { return clamp(x, 0.0, 1.0); }
float swSmooth(float a, float b, float x) {
  float t = clamp((x - a) / max(1e-5, b - a), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

// Exact unpolarized dielectric air-water film Fresnel (IOR 1.333), from optics.js filmFresnel.
float swFilmFresnel(float vDotN, float path) {
  float v = clamp(vDotN, 0.0, 1.0);
  float t = sqrt(0.43722 + 0.56278 * v * v);
  float rs = (v - 1.333 * t) / max(1e-4, v + 1.333 * t);
  float rp = (t - 1.333 * v) / max(1e-4, t + 1.333 * v);
  float f = 0.5 * (rs * rs + rp * rp);
  return f * (0.43 + 0.57 * swSmooth(0.0, 0.13, path));
}

// Analytical sky dome reflection matching Sky::dome + warm dusk scattering + sun halo.
vec3 swSkyReflect(vec3 R, vec3 sunDir, vec3 sunColor) {
  float ry = clamp(R.y, 0.0, 1.0);
  float h = pow(1.0 - ry, 3.2);
  vec3 sky = mix(uFsWtrZenith, uFsWtrHorizon, h);
  // Warm dusk / golden hour scattering near horizon when sun is low.
  float sunLow = 1.0 - swSmooth(0.05, 0.42, sunDir.y);
  float horizonBand = pow(1.0 - ry, 5.5);
  sky += vec3(0.38, 0.16, 0.05) * (sunLow * horizonBand * 0.75);
  // Broad atmospheric sun halo.
  float sd = max(dot(R, sunDir), 0.0);
  sky += sunColor * (pow(sd, 8.0) * 0.14 + pow(sd, 64.0) * 0.35) * swSmooth(-0.04, 0.12, sunDir.y);
  return sky;
}

// Sierra Water 3.0.0 spectral river optics (lake-optics.js scatter + caustics.js):
//  - channel extinction (0.91, 0.65, 0.747) m^-1 scaled by clarity, mixed toward
//    the clearer lake absorption vector (0.298, 0.058, 0.044) for open-water basins;
//  - refracted vertical sun path + view path length through the water column so
//    deep channels become rich dark emerald/teal-blue while pebbled shallows
//    stay crystal clear with dancing Voronoi caustics;
//  - in-scattered green body + blue basin sky-return radiance.
vec3 swOptics(vec3 bedColor, float depth, float clarity, float sunY, vec3 V, vec3 N,
              vec2 worldXZ, float time, float dist, float lakeMask) {
  float cl = clamp(clarity, 0.4, 1.6);
  float d = max(depth, 0.0);
  float lm = clamp(lakeMask, 0.0, 1.0);

  // Dual-layer animated underwater caustics on shallow/medium sunlit bed.
  float ndv = max(dot(N, V), 0.0);
  float sunK = swSmooth(-0.08, 0.16, sunY);
  float causticVis = swSmooth(0.03, 0.28, d) * (1.0 - swSmooth(1.25, 3.4, d)) * swSmooth(0.05, 0.45, ndv) * sunK;
  float causticFactor = 1.0;
  if (causticVis > 0.001) {
    vec2 uv1 = worldXZ * 0.16 + vec2(time * 0.024, time * 0.018) + N.xz * min(d, 2.0) * 0.32;
    vec2 uv2 = worldXZ * 0.27 - vec2(time * 0.019, -time * 0.026) + vec2(0.37, 0.61);
    vec4 c1 = texture(uFsWtrCausticAtlas, uv1, 0.35 * swSmooth(20.0, 120.0, dist));
    vec4 c2 = texture(uFsWtrCausticAtlas, uv2, 0.55 * swSmooth(15.0, 90.0, dist));
    float net = c1.r * 0.62 + c2.g * 0.42 + c1.a * 0.16;
    causticFactor = 1.0 + (net * 1.85 - 0.38) * causticVis;
    causticFactor = max(0.42, causticFactor);
  }

  // Pebbled warm riverbed seen through the water column (already sun/shadow lit).
  vec3 pebble = bedColor * vec3(0.72, 0.74, 0.68);
  vec3 bedLit = pebble * causticFactor;

  // Sierra river channel extinction; open deep basins relax toward lake absorption.
  vec3 extRiver = vec3(0.91, 0.65, 0.747);
  vec3 extLake = vec3(0.723, 0.377, 0.344);
  vec3 ext = mix(extRiver, extLake, lm * 0.85) / cl;

  // Refracted view path (steepened by Snell's law) plus downwelling sun path.
  float sinV = sqrt(max(0.0, 1.0 - ndv * ndv));
  float cosRefr = sqrt(max(0.08, 1.0 - (sinV * sinV) / (1.333 * 1.333)));
  float path = d / max(cosRefr, 0.25);
  float downPath = d * 1.27;
  float L = min(path + downPath, d * 4.2 + 0.35);
  vec3 trans = exp(-ext * L);

  // In-scattered river body radiance (green-emerald near shallows, blue basin return).
  vec3 sourceGreen = (vec3(0.00145, 0.0094, 0.0066) + vec3(0.0082, 0.0255, 0.0165) * exp(-0.88 * d)) *
                     mix(vec3(0.145, 0.235, 0.30), vec3(1.0, 1.06, 0.99), sunK) * (0.92 + 0.16 * lm);
  float openWater = swSmooth(0.35, 2.1, d);
  float skyward = swSmooth(0.08, 0.78, ndv);
  vec3 skyReturn = (vec3(0.0021, 0.0148, 0.0132) + vec3(0.0028, 0.0115, 0.0082) * sunK) *
                   (0.25 + 0.75 * (1.0 - lm)) * openWater * skyward * (1.0 - 0.35 * sunK);
  vec3 source = sourceGreen + skyReturn;

  vec3 veil = vec3(1.0) - trans;
  vec3 result = bedLit * trans + source * veil;

  // Gentle clarity lift right at the wadeable margin so warm gravel reads clearly.
  float shallowClear = (1.0 - swSmooth(0.0, 0.75, d)) * (0.18 + 0.12 * swSaturate((cl - 0.8) * 0.9));
  result = mix(result, bedLit * 1.12 + source * 0.25, shallowClear * (1.0 - 0.25 * swSmooth(70.0, 230.0, dist)));
  return result;
}

// Anisotropic dual-lobe GGX direct sun reflection + golden-hour low-sun solar arc.
// Port of directSunGGX() in sierra_water.cpp / optics.js.
vec3 swDirectSunGGX(vec3 V, vec3 N, vec3 sun, vec2 longSlope, float rough, float windForce,
                    float lake, float sunRange, float arcFresnel, float vis, float warm,
                    float normalVar) {
  float nv = swSaturate(dot(N, V));
  float nl = swSaturate(dot(N, sun));
  vec3 R = N * (2.0 * nv) - V;
  float ldotr = swSaturate(dot(R, sun));
  vec3 toRay = R - sun * ldotr;
  float s = 0.00465;
  vec3 closest = normalize(sun + toRay * min(1.0, s / sqrt(max(1e-6, dot(toRay, toRay)))));
  vec3 H = normalize(V + closest);
  float nh = swSaturate(dot(N, H));
  float hv = swSaturate(dot(H, V));
  float fresnel = 0.0204 + 0.9796 * pow(1.0 - hv, 5.0);

  float lk = swSaturate(lake);
  float variance = (1.0 - lk) * 0.088 * normalVar + lk * 0.039 * normalVar;
  float a = 0.009 + 0.014 * rough + 0.028 * swSmooth(8.0, 50.0, sunRange);
  float aa = a * a + min(0.0034, variance);
  float ratio = 1.0 + 0.208 * lk * min(1.0, windForce) * (1.0 - rough);

  vec3 tangent = normalize(vec3(0.25708, 0.0, 0.96639));
  tangent = tangent - N * dot(tangent, N);
  float along = dot(tangent, H);
  float residual = max(0.0, 1.0 - nh * nh);
  float along2 = min(residual, (along * along) / max(0.001, dot(tangent, tangent)));
  float dn = along2 / ratio + (residual - along2) * ratio + nh * nh * aa;
  float D = aa / (3.14159265 * dn * dn);
  float mask = swSmooth(0.001, 0.09, nl) * swSmooth(0.0, 0.047, nv);
  float reflection = min(25.0, D * fresnel * (0.238 + (0.183 - 0.238) * lk) / max(0.19, nv));

  float spread = 1.0 - swSmooth(0.226, 0.415, sun.y);
  float close = swSmooth(0.143, 0.34, V.y);
  float shoulder = (0.51 + 0.122 * lk) * pow(nh, 320.0) * (0.124 + 0.68 * fresnel);

  float haze = 0.0;
  float altitude = R.y;
  if (spread > 0.0) {
    vec3 source = R;
    float bank = 0.0;
    float core = 1.0;
    float halo = 0.0;
    if (lk > 0.0) {
      vec3 planeN = normalize(N + vec3(longSlope.x, 0.0, longSlope.y));
      vec3 face = normalize(planeN + (N - planeN) * 0.092);
      vec3 groupRay = normalize(face * (2.0 * dot(V, face)) - V);
      source = R + (groupRay - R) * (0.74 * lk);
      altitude = R.y + (groupRay.y - R.y) * (0.77 * lk);
      float tilt = groupRay.y - sun.y;
      float across = groupRay.x * sun.z + groupRay.z * (-sun.x);
      float wing = swSmooth(0.028, 0.232, abs(across));
      float side = 2.2606893 * exp(-201.24 * tilt * tilt - 15.0 * across * across) *
                   wing * swSmooth(0.08, 0.28, source.y);
      core = exp(-108.0 * (1.0 - swSaturate(dot(groupRay, sun))));
      float fringe = 2.8 * side * spread;
      bank = swSmooth(0.112, 0.29, V.y) * lk * spread;
      float offset = source.y - sun.y;
      halo = 0.072 * core * swSmooth(0.0, 0.19, groupRay.y) +
             0.33 * side * exp(-71.0 * offset * offset);
      halo += fringe * 0.015;
    }
    vec2 srcXZ = vec2(source.x + 0.00001, source.z + 0.00001);
    vec2 sunXZ = vec2(sun.x + 0.00001, sun.z + 0.00001);
    float phi = swSaturate(dot(srcXZ, sunXZ) / max(1e-6, length(srcXZ) * length(sunXZ)));
    float horizon = lk * (1.0 - swSmooth(0.125, 0.291, V.y));
    float elev = source.y - 0.61 * sun.y;
    float widthFactor = 1.0 - 0.216 * horizon;
    float h0 = 15.0;
    float h1 = 29.0 + 92.0 * close;
    float h2 = 68.0 * widthFactor;
    float h3 = 76.0 * widthFactor + 119.0 * close;
    float v0 = 48.0;
    float v1 = 723.0 + 2090.0 * close;
    float v2 = 12.0;
    float v3 = 215.0 + 660.0 * close;
    float lphi = log2(max(1e-6, phi));
    float ev = 1.442695 * elev * elev;
    float hl0 = exp2(lphi * h0 - ev * v0);
    float hl1 = exp2(lphi * h1 - ev * v1);
    float hl2 = exp2(lphi * h2 - ev * v2);
    float hl3 = exp2(lphi * h3 - ev * v3);

    float roughArc = lk * sun.y * min(1.0, windForce);
    float incidence = V.y + (altitude - V.y) * (0.18 * roughArc);
    float shift = 0.11455 * roughArc;
    float arcC = 1.0 - swSmooth(0.084, 0.223 + 0.019 * lk, incidence);
    float arcM = 1.0 - swSmooth(0.084, 0.223 + 0.019 * lk, incidence - shift);
    float arcP = 1.0 - swSmooth(0.084, 0.223 + 0.019 * lk, incidence + shift);
    float distanceFade = (arcM * 0.5 + (arcC + arcP) * 0.5) * (1.0 + 1.24 * lk);
    haze += (hl0 * 0.255 + hl1 * 3.92 + hl2 * (3.51 * distanceFade) +
             hl3 * (3.47 * (1.0 + 0.14 * horizon))) *
            (arcFresnel * 2.15 + 0.024) * spread;
    haze = haze * (1.0 - bank * 0.903 * (1.0 - core)) + bank * halo;
  }

  float penumbra = (0.49 + 0.51 * vis) + (1.0 - (0.49 + 0.51 * vis)) * (0.316 * lk);
  penumbra *= swSmooth(-0.084, 0.122, altitude);
  penumbra *= 1.0 - lk * (0.45 + 0.215 * close);

  float clear = vis * vis * (1.0 - 0.58 * spread);
  float disk = (reflection + shoulder) * mask * clear;
  haze *= 1.0 - 0.71 * close * spread;
  haze *= 1.0 + 0.257 * (1.0 - close) * lk * spread;
  haze *= 1.0 + lk * 0.085 * (1.0 - close);

  float distFade = 1.0 - 0.79 * swSmooth(47.0, 135.0, sunRange);
  vec3 warmth = mix(vec3(1.0, 0.956, 0.908), vec3(1.0, 0.489, 0.173), clamp(warm, 0.0, 1.0));
  float total = (disk + haze * penumbra) * distFade;
  return warmth * total;
}

// Multi-scale normal synthesis from uFsWtrSurfAtlas + 4-mode swell + wind capillary ripples.
// Returns normalized world-space water normal; outputs cellular froth & capillary B fields.
vec3 swSurfaceNormal(vec2 worldXZ, float dist, float time, vec2 windDir, float windForce,
                     out float outAtlasA, out float outAtlasB, out vec2 outLongSlope) {
  float lk = clamp(windForce, 0.15, 2.2);
  vec2 wDir = length(windDir) > 1e-4 ? normalize(windDir) : normalize(vec2(0.72, 0.69));
  vec2 wPerp = vec2(-wDir.y, wDir.x);

  // Fine / medium / far distance weighting to prevent specular aliasing.
  float fine = 1.0 - swSmooth(25.0, 220.0, dist);
  float mid = 1.0 - swSmooth(90.0, 480.0, dist);
  float farK = 1.0 - swSmooth(350.0, 1400.0, dist);

  // Dual-band gravity-capillary atlas sampling:
  // Band 0 (26.4 m) and Band 1 (5.82 m) drifting along wind direction.
  vec2 uvLong = worldXZ / 26.4 + wDir * (time * 0.013) + vec2(time * 0.004, -time * 0.003);
  vec2 uvMid  = worldXZ / 5.82 + wDir * (time * 0.042) + wPerp * 0.19;
  vec4 sLong = texture(uFsWtrSurfAtlas, uvLong, mid * 0.8);
  vec4 sMid  = texture(uFsWtrSurfAtlas, uvMid, fine * 1.1);
  vec2 slopeLong = (sLong.rg - 0.5) * 2.0;
  vec2 slopeMid  = (sMid.rg - 0.5) * 2.0;

  // 4-mode incommensurate swell (lake-swell.js phases) for broad rolling surface tilt.
  float swellAmp = (1.0 - 0.55 * swSmooth(120.0, 600.0, dist)) * (0.45 + 0.55 * farK);
  vec2 swellSlope = vec2(0.0);
  swellSlope.x += 0.082 * cos(worldXZ.x * 0.113 + worldXZ.y * 0.047 + time * 0.84);
  swellSlope.y += 0.076 * cos(worldXZ.x * 0.092 - worldXZ.y * 0.104 + time * 0.71);
  swellSlope.x -= 0.058 * cos(worldXZ.x * 0.197 + worldXZ.y * 0.143 - time * 1.09);
  swellSlope.y += 0.054 * cos(worldXZ.x * 0.161 - worldXZ.y * 0.187 + time * 1.23);

  // Wind capillary ripples.
  vec2 uvCap = worldXZ * 0.58 - wDir * (time * 0.16) + wPerp * 0.07;
  vec4 sCap = texture(uFsWtrSurfAtlas, uvCap, fine * 1.4);
  vec2 slopeCap = (sCap.rg - 0.5) * 2.0;

  outAtlasA = sMid.a;
  outAtlasB = sMid.b;
  outLongSlope = slopeLong * (0.16 * lk);

  vec2 totalSlope = slopeLong * (0.115 * lk * mid) +
                    slopeMid * (0.072 * lk * fine) +
                    swellSlope * (0.14 * swellAmp) +
                    slopeCap * (0.032 * lk * fine * fine);
  if (uFsWtrGpuActive > 0.5) {
    // Sample live 128x128 GPU Stockham FFT dual-band wave gradient texture (spectrum.js)
    vec4 g0 = texture(uFsWtrWindMap, worldXZ / 26.4) - 0.5;
    vec4 g1 = texture(uFsWtrWindMap, worldXZ / 5.82) - 0.5;
    outLongSlope = g0.rg * (0.48 * lk);
    totalSlope = g0.rg * (0.50 * lk * mid) +
                 g1.ba * (0.34 * lk * fine) +
                 swellSlope * (0.09 * swellAmp) +
                 slopeCap * (0.036 * lk * fine * fine);
    if (uFsWtrRainArea.w > 0.005) {
      vec2 ruv = (worldXZ - uFsWtrRainArea.xy) * uFsWtrRainArea.z + 0.5;
      totalSlope += (texture(uFsWtrRainMap, ruv).rg - 0.5) * (0.64 * uFsWtrRainArea.w * fine);
    }
  }
  return normalize(vec3(-totalSlope.x, 1.0, -totalSlope.y));
}

// Delicate, narrow, lacy Worley shoreline foam from uFsWtrFoamAtlas.
// Tightly confined to the immediate waterline (edgeM in metres) with sparse
// cellular cut-outs showing the submerged riverbed below; calm river wind gives
// only a 0.3-1.0 m frothy whisper rather than a wide opaque rug.
float swShoreFoam(vec2 worldXZ, float depth, float edgeM, float time, float windForce, float dist) {
  float windCalm = swSmooth(0.35, 1.65, windForce);
  // Tight spring-tide swash run-up / draw-down pulse along the waterline.
  float swashPhase = time * 1.18 + worldXZ.x * 0.061 + worldXZ.y * 0.083;
  float swashPulse = 0.5 + 0.5 * sin(swashPhase);
  float runup = 0.72 + 0.28 * swashPulse * (0.55 + 0.45 * windCalm);

  // Narrow band: edge distance in metres (<= 0.28 .. 0.95 m) AND shallow depth.
  float edgeBand = 1.0 - swSmooth(0.04, (0.32 + 0.62 * windCalm) * runup, edgeM);
  float depthBand = 1.0 - swSmooth(0.010, (0.085 + 0.22 * windCalm) * runup, depth);
  float band = edgeBand * depthBand;
  if (band <= 0.001) return 0.0;

  // Animated lacy cellular network (two Worley scales with drifting advection).
  vec2 uv1 = worldXZ * 0.44 + vec2(time * 0.016, -time * 0.011);
  vec2 uv2 = worldXZ * 1.02 - vec2(time * 0.021, time * 0.017) + vec2(0.31, 0.73);
  float lod = 0.45 * swSmooth(18.0, 110.0, dist);
  vec4 f1 = texture(uFsWtrFoamAtlas, uv1, lod);
  vec4 f2 = texture(uFsWtrFoamAtlas, uv2, lod + 0.35 * swSmooth(12.0, 70.0, dist));

  // Sparse web filaments with real clear holes (never solid coverage).
  float webbing = f1.r * 0.55 + f1.g * 0.32 + f2.r * 0.26;
  float breakup = f1.a * (0.55 + 0.45 * f2.g);
  float filaments = swSmooth(0.40, 0.84, webbing + 0.26 * breakup);
  float wisp = swSmooth(0.56, 0.90, f2.g * 0.62 + f1.r * 0.52) * (0.45 + 0.25 * swashPulse);
  // Stronger winds stretch thin streaky breakers slightly further out.
  float streak = swSmooth(0.62, 0.94, f2.b * 0.65 + f1.g * 0.45) * windCalm * 0.35;

  float strength = mix(0.34, 0.78, windCalm);
  return clamp((filaments * 0.80 + wisp * 0.28 + streak) * band * strength, 0.0, 0.72);
}

float swHash2(vec2 p) {
  p = fract(p * vec2(123.34, 456.21));
  p += dot(p, p + 45.32);
  return fract(p.x * p.y);
}
float swNoise2(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(swHash2(i), swHash2(i + vec2(1.0, 0.0)), f.x),
             mix(swHash2(i + vec2(0.0, 1.0)), swHash2(i + vec2(1.0, 1.0)), f.x), f.y);
}

// Dynamic boat / wading Kelvin V-wake, cusp ridges, and turbulent twin hull-cheek foam plumes
// from uFsWtrWakes[24] / uFsWtrWakeDir[24]. `dir` is the forward velocity direction of the craft,
// so `aft = -dot(rel, dir)` grows positive behind the hull.
// Positive d.w = classic single-stamp V-cone (100% compatible with vehicle wading).
// Negative d.w = curved Huygens spline wake packet emitted along a boat's historical path,
// with hull beam encoded as length(d.xy) so consecutive stamps fuse into a continuous curving S-wake.
float swWakeField(vec2 worldXZ, float time, float dist, out vec2 wakeSlope) {
  wakeSlope = vec2(0.0);
  float foam = 0.0;
  float foamLod = 0.35 * swSmooth(14.0, 90.0, dist);
  for (int i = 0; i < 24; i++) {
    vec4 w = uFsWtrWakes[i];
    float strength = w.w;
    float age = w.z;
    if (strength <= 0.001 || age < 0.0 || age > 14.0) continue;
    vec4 d = uFsWtrWakeDir[i];
    float speed = max(d.z, 0.1);

    if (d.w < 0.0) {
      // ---- Curved Huygens spline wake packet mode ----
      float depth = max(-d.w, 0.05);
      float dirLen = length(d.xy);
      float beamM = clamp(dirLen, 0.35, 4.0);
      vec2 dir = dirLen > 1e-4 ? (d.xy / dirLen) : vec2(0.0, 1.0);
      vec2 perp = vec2(-dir.y, dir.x);
      vec2 rel = worldXZ - w.xy;
      float along = -dot(rel, dir);
      float across = dot(rel, perp);
      float absAcross = abs(across);

      float segSigma = max(1.15, speed * 0.34);
      if (abs(along) > segSigma * 3.1) continue;

      float fr = speed / sqrt(9.81 * depth);
      float halfAngle = fr < 0.85 ? 0.3398 : (fr > 1.25 ? asin(clamp(1.0 / fr, 0.22, 0.65)) : mix(0.3398, 0.48, swSmooth(0.85, 1.25, fr)));
      float s = max(0.0, age * speed + along);
      float wedgeHalf = beamM * 0.44 + s * tan(halfAngle) * 0.88;
      if (absAcross > wedgeHalf + 3.8) continue;

      float segMask = exp(-pow(along / segSigma, 2.0));
      float decay = exp(-age * 0.27);
      float bowFade = swSmooth(0.0, 0.35, s + beamM * 0.35);
      // Partition-of-unity overlap factor so packets spaced ~0.25 s apart fuse seamlessly.
      float amp = strength * decay * segMask * bowFade * 0.56;
      float sSign = across >= 0.0 ? 1.0 : -1.0;

      // Primary & secondary diverging Kelvin cusp walls along the curved V-arms.
      float armSigma = 0.28 + 0.046 * s;
      float armDist = absAcross - wedgeHalf;
      float vPrimary = exp(-pow(armDist / armSigma, 2.0));
      float vSecondary = exp(-pow((absAcross - wedgeHalf * 0.72) / (armSigma * 0.85), 2.0));
      float cuspPhase = s * 1.70 - absAcross * 3.50 - time * 4.3;
      float cuspWave = sin(cuspPhase);
      float cuspCrest = 0.5 + 0.5 * cos(cuspPhase);

      float wallSlope = -armDist / max(armSigma * armSigma, 0.14) * vPrimary;
      float vEnvelope = amp * swSmooth(0.14, 0.60, absAcross);
      wakeSlope += perp * (sSign * (clamp(wallSlope * 0.24, -0.32, 0.32) + 0.17 * vPrimary * cuspWave + 0.10 * vSecondary * sin(cuspPhase + 1.7)) * vEnvelope);
      wakeSlope += dir * ((0.12 * vPrimary * cuspCrest + 0.08 * vSecondary * cuspWave) * vEnvelope);

      // Gentle undulating transverse stern swells inside the dark glassy inner trough (never harsh ladder bars!).
      float inWedge = (1.0 - swSmooth(wedgeHalf * 0.62, wedgeHalf * 0.94, absAcross)) * swSmooth(1.2, 3.2, s) * exp(-age * 0.38);
      wakeSlope += dir * (sin(s * 1.45 - time * 4.4) * inWedge * amp * 0.068);

      // Domain-warped organic flow streaks parameterized in curved track coordinates (across, s).
      vec2 flowWarp = vec2(
        sin(s * 1.65 + across * 2.25 + time * 0.75) * 0.26 + cos(s * 3.05 - across * 4.0) * 0.13,
        cos(s * 1.28 - across * 2.85 - time * 0.58) * 0.30 + sin(s * 2.65 + across * 3.6) * 0.15
      );
      vec2 streakUv1 = vec2(across * 1.65, s * 0.46 - time * 0.42) + flowWarp * 0.52;
      vec2 streakUv2 = vec2(across * 3.40 + 0.41, s * 1.12 - time * 0.80) - flowWarp * 0.32;
      vec4 fm1 = texture(uFsWtrFoamAtlas, streakUv1, foamLod);
      vec4 fm2 = texture(uFsWtrFoamAtlas, streakUv2, foamLod + 0.25);
      float cloud = swNoise2(vec2(across * 2.35, s * 0.64 - time * 0.34) + flowWarp * 0.78) * 0.62 +
                    swNoise2(vec2(across * 5.75 + 11.3, s * 1.80 - time * 0.68)) * 0.38;
      float fineFroth = swSmooth(0.28, 0.84, fm1.r * 0.42 + fm2.r * 0.36 + fm2.g * 0.22);
      float wispyStreak = swSmooth(0.32, 0.82, cloud * 0.72 + fineFroth * 0.48);

      // Twin aerated hull-cheek foam ribbons curving gracefully behind the craft.
      float foamDecay = exp(-age * 0.48);
      float plumeHalf = beamM * 0.42 + 0.23 * s;
      float plumeSigma = 0.19 + 0.052 * s;
      float cheekBand = exp(-pow((absAcross - plumeHalf) / plumeSigma, 2.0));
      float nearHull = 1.0 - swSmooth(0.4, 4.4, s);
      float cheekPlume = cheekBand * amp * foamDecay * mix(wispyStreak * 0.92, 0.52 + 0.48 * fineFroth, nearHull * 0.72);

      // Churning prop-wash lace behind transom (fades fast into dark glassy trough).
      float sternHalf = beamM * 0.26 + 0.068 * max(0.0, s - 1.2);
      float sternBand = exp(-pow(across / sternHalf, 2.0));
      float sternSpan = swSmooth(0.8, 1.9, s) * (1.0 - swSmooth(3.5, 11.0, s));
      float sternLace = sternBand * sternSpan * amp * foamDecay * wispyStreak * (0.48 + 0.36 * nearHull);

      // Crisp breaking Kelvin crest wisps along the outer arms.
      float crestWisp = vPrimary * (0.36 + 0.64 * cuspCrest) * amp * foamDecay *
                        (1.0 - swSmooth(4.5, 16.0, s)) * swSmooth(0.44, 0.86, cloud * 0.65 + fineFroth * 0.50);

      foam += cheekPlume * 1.02 + sternLace * 0.56 + crestWisp * 0.50;
      continue;
    }

    // ---- Classic single-stamp V-cone mode (vehicle wading & static previews) ----
    vec2 dir = d.xy;
    float depth = max(d.w, 0.05);
    vec2 perp = vec2(-dir.y, dir.x);
    vec2 rel = worldXZ - w.xy;
    float aft = -dot(rel, dir);
    float across = dot(rel, perp);
    float absAcross = abs(across);
    float decay = exp(-age * 0.28);
    float amp = strength * decay;

    // Wake length & Kelvin half-angle coupled with Froude number (subcritical ~19.47 deg).
    float wakeLen = 8.0 + speed * 3.8;
    if (aft < -2.8 || aft > wakeLen + 4.0) continue;
    float fr = speed / sqrt(9.81 * depth);
    float halfAngle = fr < 0.85 ? 0.3398 : (fr > 1.25 ? asin(clamp(1.0 / fr, 0.22, 0.65)) : mix(0.3398, 0.48, swSmooth(0.85, 1.25, fr)));
    float aftFromBow = max(0.0, aft + 1.55);
    float wedgeHalf = 0.56 + aftFromBow * tan(halfAngle);
    if (absAcross > wedgeHalf + 4.0) continue;

    float behind = swSmooth(-1.85, -0.25, aft) * (1.0 - swSmooth(wakeLen * 0.50, wakeLen, aft));
    float sSign = across >= 0.0 ? 1.0 : -1.0;

    // Primary & secondary diverging Kelvin cusp wave walls along the V-arms.
    float armSigma = 0.36 + 0.052 * aftFromBow;
    float armDist = absAcross - wedgeHalf;
    float vPrimary = exp(-pow(armDist / armSigma, 2.0));
    float vSecondary = exp(-pow((absAcross - wedgeHalf * 0.72) / (armSigma * 0.85), 2.0));
    float cuspPhase = aftFromBow * 1.65 - absAcross * 3.45 - time * 4.4;
    float cuspWave = sin(cuspPhase);
    float cuspCrest = 0.5 + 0.5 * cos(cuspPhase);

    // Glassy undulating Kelvin wave normals catching sky & golden dusk glint.
    float wallSlope = -armDist / max(armSigma * armSigma, 0.14) * vPrimary;
    float vEnvelope = behind * amp * swSmooth(0.18, 0.70, absAcross);
    wakeSlope += perp * (sSign * (clamp(wallSlope * 0.36, -0.45, 0.45) + 0.28 * vPrimary * cuspWave + 0.17 * vSecondary * sin(cuspPhase + 1.7)) * vEnvelope);
    wakeSlope += dir * ((0.20 * vPrimary * cuspCrest + 0.13 * vSecondary * cuspWave) * vEnvelope);

    // Smooth transverse stern swells inside the darker glassy inner trough.
    float inWedge = (1.0 - swSmooth(wedgeHalf * 0.70, wedgeHalf * 1.0, absAcross)) * swSmooth(1.2, 3.0, aft) * behind;
    wakeSlope += dir * (sin(aft * 1.9 - time * 5.2) * inWedge * amp * 0.24);

    // Domain-warped high-frequency flow-elongated whitewater froth (zero regular honeycomb!).
    vec2 flowWarp = vec2(
      sin(aft * 1.7 + across * 2.3 + time * 0.8) * 0.28 + cos(aft * 3.1 - across * 4.1) * 0.14,
      cos(aft * 1.3 - across * 2.9 - time * 0.6) * 0.32 + sin(aft * 2.7 + across * 3.7) * 0.16
    );
    vec2 streakUv1 = vec2(across * 1.65, aft * 0.48 - time * 0.45) + flowWarp * 0.55;
    vec2 streakUv2 = vec2(across * 3.45 + 0.41, aft * 1.15 - time * 0.82) - flowWarp * 0.35;
    vec4 fm1 = texture(uFsWtrFoamAtlas, streakUv1, foamLod);
    vec4 fm2 = texture(uFsWtrFoamAtlas, streakUv2, foamLod + 0.25);
    // Chaotic wispy turbulence envelope breaks foam into natural organic plumes & streaks.
    float cloud = swNoise2(vec2(across * 2.4, aft * 0.65 - time * 0.35) + flowWarp * 0.8) * 0.62 +
                  swNoise2(vec2(across * 5.8 + 11.3, aft * 1.85 - time * 0.7)) * 0.38;
    float fineFroth = swSmooth(0.28, 0.84, fm1.r * 0.42 + fm2.r * 0.36 + fm2.g * 0.22);
    float wispyStreak = swSmooth(0.32, 0.82, cloud * 0.72 + fineFroth * 0.48);

    // Twin aerated hull-cheek & V-arm foam ribbons (hugging the flanks, flaring astern like Sierra Water).
    float plumeHalf = 0.68 + 0.245 * max(0.0, aft + 0.65);
    float plumeSigma = 0.24 + 0.058 * max(0.0, aft + 0.5);
    float cheekBand = exp(-pow((absAcross - plumeHalf) / plumeSigma, 2.0));
    float cheekSpan = swSmooth(-1.25, 0.35, aft) * (1.0 - swSmooth(3.5 + speed * 0.75, 8.5 + speed * 1.55, aft));
    float nearHull = 1.0 - swSmooth(0.5, 4.8, aft);
    float cheekPlume = cheekBand * cheekSpan * amp * mix(wispyStreak * 0.92, 0.52 + 0.48 * fineFroth, nearHull * 0.72);

    // Subtle churning prop-wash lace right behind the transom (fades fast into a dark glassy trough!).
    float sternHalf = 0.42 + 0.075 * max(0.0, aft - 1.6);
    float sternBand = exp(-pow(across / sternHalf, 2.0));
    float sternSpan = swSmooth(1.35, 2.35, aft) * (1.0 - swSmooth(3.8, 10.5, aft));
    float sternLace = sternBand * sternSpan * amp * wispyStreak * (0.48 + 0.36 * nearHull);

    // Fine outer Kelvin crest streaks (only near breaking crests, never a broad flat mat).
    float crestWisp = vPrimary * (0.35 + 0.65 * cuspCrest) * behind * amp *
                      (1.0 - swSmooth(5.0, 14.0, aft)) * swSmooth(0.45, 0.86, cloud * 0.65 + fineFroth * 0.50);

    foam += cheekPlume * 1.05 + sternLace * 0.58 + crestWisp * 0.48;
  }
  // Smooth physical slope saturation so overlapping curved Huygens packets never over-tilt normals.
  if (uFsWtrGpuActive > 0.5 && uFsWtrWakeRegion.z > 0.0) {
    vec2 wq = (worldXZ - uFsWtrWakeRegion.xy) * uFsWtrWakeRegion.z + 0.5;
    if (wq.x > 0.006 && wq.x < 0.994 && wq.y > 0.006 && wq.y < 0.994) {
      vec4 gw = texture(uFsWtrWakeMap, wq);
      wakeSlope += clamp(gw.rg * (0.48 / max(uFsWtrWakeRegion.w, 0.02)), vec2(-0.55), vec2(0.55));
      foam += gw.b * 0.92 + gw.a * 0.24;
    }
  }
  if (uFsWtrGpuActive > 0.5 && uFsWtrFoamRegion.z > 0.0) {
    vec2 fq = (worldXZ - uFsWtrFoamRegion.xy) * uFsWtrFoamRegion.z + 0.5;
    if (fq.x > 0.01 && fq.x < 0.99 && fq.y > 0.01 && fq.y < 0.99) {
      vec4 pf = texture(uFsWtrFoamMap, fq);
      foam += pf.r * 0.72;
    }
  }
  float wLen = length(wakeSlope);
  if (wLen > 1e-4) {
    wakeSlope *= (0.48 * tanh(wLen / 0.48)) / wLen;
  }
  return clamp(1.0 - exp(-foam * 1.15), 0.0, 1.0);
}

// Planar reflection sampling with reflected-ray UV projection (Sierra Water
// stage.js: project the reflected ray hit point through the mirror camera matrix
// `uFsWtrReflVP = bias * P_expanded * V_mirror`, already in UV [0, 1] space)
// plus slight roughness mip bias and analytical sky fallback near borders.
vec3 swPlanarReflection(vec3 worldPos, vec3 R, vec3 N, float rough, vec3 sunDir, vec3 sunColor) {
  vec3 sky = swSkyReflect(R, sunDir, sunColor);
  if (uFsWtrReflReady <= 0.5) return sky;
  vec3 hit = worldPos + R * (16.0 + 14.0 * rough);
  vec4 clip = uFsWtrReflVP * vec4(hit, 1.0);
  if (clip.w <= 1e-4) return sky;
  vec2 uv = clip.xy / clip.w;
  float inside = swSmooth(0.0, 0.055, uv.x) * swSmooth(0.0, 0.055, 1.0 - uv.x) *
                 swSmooth(0.0, 0.055, uv.y) * swSmooth(0.0, 0.055, 1.0 - uv.y);
  if (inside <= 0.001) return sky;
  uv = clamp(uv, vec2(0.003), vec2(0.997));
  float bias = clamp(-0.55 + rough * 0.82, -0.60, 0.48);
  vec3 planar = texture(uFsWtrReflMap, uv, bias).rgb;
  return mix(sky, planar, inside);
}
)GLSL";

// ---------------------------------------------------------------------------
// Terrain water shader (fs-terrain|fs-season-terrain|fs-water-terrain)
// Preserves ALL existing varyings & uniforms from fs-terrain|fs-season-terrain.
// ---------------------------------------------------------------------------
const char* const kTerrainVertex = R"GLSL(#define LAMBERT
varying vec3 vViewPosition;
#include <common>
#define FS_WATER_DROP

varying vec3 vFsWtrW;
#ifdef FS_WATER_DROP
uniform sampler2D map;

float fsWtrMask(vec3 c) {
  return smoothstep(0.02, 0.07, c.b - c.g) * step(c.r + 0.05, c.b);
}
#endif


varying vec2 vFsSeasonXZ;
uniform float uFsLeaves;
uniform float uFsSpring;
uniform float uFsBlossom;
uniform float uFsAutumn;

varying vec3 vFsWorld;

#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>

#ifdef FS_WATER_DROP
	transformed.y -= 0.150 * fsWtrMask(textureLod(map, vMapUv, 0.0).rgb);
#endif

vFsWorld = (modelMatrix * vec4(transformed, 1.0)).xyz;

	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>

vFsWtrW = (modelMatrix * vec4(transformed, 1.0)).xyz;


{
  vec4 fsW = vec4(transformed, 1.0);
#ifdef USE_INSTANCING
  fsW = instanceMatrix * fsW;
#endif
  vFsSeasonXZ = (modelMatrix * fsW).xz;
}

	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
})GLSL";

std::string buildTerrainFragment() {
  std::string s;
  s.reserve(12288);
  s += R"GLSL(#define LAMBERT
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
)GLSL";
  s += kSierraWaterChunk;
  s += R"GLSL(
varying vec3 vFsWtrW;
// how much this pixel is water (0 .. 1), and how deep (0 at the edge .. 1 in the middle)
float fsWtrK = 0.0;
float fsWtrDeep = 0.0;
float fsWtrDepthM = 0.0;
float fsWtrEdgeM = 8.0;
float fsWtrNearWater = 0.0;

float fsWtrMask(vec3 c) {
  return smoothstep(0.02, 0.07, c.b - c.g) * step(c.r + 0.05, c.b);
}

varying vec2 vFsSeasonXZ;
uniform float uFsLeaves;
uniform float uFsSpring;
uniform float uFsAutumn;
uniform float uFsDormant;
uniform float uFsSnow;
uniform float uFsRoadSnow;
float fsSeasonHash(vec2 p) {
  p = fract(p * vec2(127.13, 311.71));
  p += dot(p, p + 19.19);
  return fract(p.x * p.y);
}
float fsSeasonNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(fsSeasonHash(i), fsSeasonHash(i + vec2(1.0, 0.0)), f.x), mix(fsSeasonHash(i + vec2(0.0, 1.0)), fsSeasonHash(i + vec2(1.0, 1.0)), f.x), f.y);
}
// how much of a surface the snow covers: on what faces the sky, in patches where it is thin
float fsSnowCover(float amount, float up, float lo, float hi, vec2 xz) {
  if (amount <= 0.001) return 0.0;
  float n = fsSeasonNoise(xz * 0.31) * 0.65 + fsSeasonNoise(xz * 2.3) * 0.35;
  float e = 1.15 - 1.3 * amount;
  return smoothstep(lo, hi, up) * smoothstep(e - 0.15, e + 0.15, n);
}
// what the season does to a ground colour: green plants, fields, the forest floor
vec3 fsSeasonGround(vec3 c) {
  float mx = max(max(c.r, c.g), max(c.b, 1e-4));
  float veg = smoothstep(0.08, 0.3, (c.g - max(c.r, c.b)) / mx);
  float field = smoothstep(0.3, 0.45, (min(c.r, c.g) - c.b) / mx) * (1.0 - smoothstep(0.08, 0.2, abs(c.r - c.g) / mx));
  float l = dot(c, vec3(0.2126, 0.7152, 0.0722));
  float dark = 1.0 - smoothstep(0.06, 0.14, l);
  float fl = l / 0.35402;
  float litter = max(uFsAutumn * (1.0 - uFsLeaves), uFsDormant);
  vec3 o = c;
  o = mix(o, o * vec3(1.10000, 1.15000, 0.90000), uFsSpring * veg);
  o = mix(o, vec3(0.20156, 0.32314, 0.06848) * fl, uFsSpring * field * 0.7);
  o = mix(o, o * vec3(1.15000, 0.92000, 0.80000), uFsAutumn * veg * (1.0 - dark) * 0.6);
  o = mix(o, o * vec3(2.20000, 0.85000, 0.70000), veg * dark * litter * 0.8);
  o = mix(o, vec3(0.23840, 0.16203, 0.07819) * fl, uFsAutumn * field * 0.7);
  float dl = dot(o, vec3(0.2126, 0.7152, 0.0722));
  o = mix(o, dl * vec3(1.10000, 1.00000, 0.78000), uFsDormant * veg * (1.0 - dark) * 0.55);
  o = mix(o, vec3(0.18116, 0.13014, 0.07421) * fl, uFsDormant * field * 0.75);
  return o;
}

varying vec3 vFsWorld;

float fsHash(vec2 p) {
  p = fract(p * vec2(123.34, 456.21));
  p += dot(p, p + 45.32);
  return fract(p.x * p.y);
}
float fsNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(fsHash(i), fsHash(i + vec2(1.0, 0.0)), f.x),
             mix(fsHash(i + vec2(0.0, 1.0)), fsHash(i + vec2(1.0, 1.0)), f.x), f.y);
}

#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <envmap_physical_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_lambert_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>

#ifdef USE_MAP
#define FS_COVER_EDGE
vec3 fsCoverRGB;
{
  vec4 fsLin = texture2D(map, vMapUv);
  fsCoverRGB = fsLin.rgb;
  ivec2 fsN = textureSize(map, 0);
  vec2 fsP = vMapUv * vec2(fsN) - 0.5;
  vec2 fsDp = fwidth(fsP);
  float fsPx = max(fsDp.x, fsDp.y);
  vec2 fsDw = fwidth(vFsWorld.xz);
  float fsMpp = max(max(fsDw.x, fsDw.y), 1e-4);
  if (fsPx < 1.0) {
    vec2 fsI = floor(fsP);
    vec2 fsF = fsP - fsI;
    ivec2 fsI0 = ivec2(fsI);
    ivec2 fsHi = fsN - 1;
    vec4 fsT[4];
    fsT[0] = texelFetch(map, clamp(fsI0, ivec2(0), fsHi), 0);
    fsT[1] = texelFetch(map, clamp(fsI0 + ivec2(1, 0), ivec2(0), fsHi), 0);
    fsT[2] = texelFetch(map, clamp(fsI0 + ivec2(0, 1), ivec2(0), fsHi), 0);
    fsT[3] = texelFetch(map, clamp(fsI0 + ivec2(1, 1), ivec2(0), fsHi), 0);
    if (min(min(fsT[0].a, fsT[1].a), min(fsT[2].a, fsT[3].a)) > 0.01) {
      vec4 fsW = vec4((1.0 - fsF.x) * (1.0 - fsF.y), fsF.x * (1.0 - fsF.y), (1.0 - fsF.x) * fsF.y, fsF.x * fsF.y);
      vec4 fsD = vec4(fsT[0].a, fsT[1].a, fsT[2].a, fsT[3].a) * (255.0 / 80.0) - 0.1;
      float fsPhi[4];
      for (int k = 0; k < 4; k++) {
        float p = 0.0;
        for (int i = 0; i < 4; i++) {
          vec3 e = fsT[i].rgb - fsT[k].rgb;
          p += fsW[i] * (dot(e, e) < 1e-7 ? fsD[i] : -fsD[i]);
        }
        fsPhi[k] = p;
      }
      int fsB = 0;
      for (int k = 1; k < 4; k++) if (fsPhi[k] > fsPhi[fsB]) fsB = k;
      vec3 fsCb = fsT[fsB].rgb;
      float fsSecond = -1e9;
      vec3 fsCs = fsCb;
      for (int k = 0; k < 4; k++) {
        vec3 e = fsT[k].rgb - fsCb;
        if (dot(e, e) >= 1e-7 && fsPhi[k] > fsSecond) {
          fsSecond = fsPhi[k];
          fsCs = fsT[k].rgb;
        }
      }
      vec3 fsSharp = fsCb;
      if (fsSecond > -1e8) {
        float fsE = 0.5 * (fsPhi[fsB] - fsSecond);
        fsSharp = mix(fsCs, fsCb, clamp(fsE / fsMpp + 0.5, 0.5, 1.0));
        bool fsCbWater = fsWtrMask(fsCb) > 0.5;
        bool fsCsWater = fsWtrMask(fsCs) > 0.5;
        if (fsCbWater) {
          fsWtrEdgeM = min(fsE, 6.0);
          fsWtrNearWater = 1.0;
        } else if (fsCsWater) {
          fsWtrEdgeM = min(fsE, 6.0);
          fsWtrNearWater = 1.0;
        } else {
          fsWtrEdgeM = 8.0;
        }
      }
      fsCoverRGB = mix(fsSharp, fsLin.rgb, smoothstep(0.5, 1.0, fsPx));
    }
  }
  diffuseColor *= vec4(fsCoverRGB, 1.0);
}
#endif

      {
        float d = distance(vFsWorld, cameraPosition);
        float fine = 1.0 - smoothstep(8.0, 50.0, d);
        float mid = 1.0 - smoothstep(60.0, 400.0, d);
        float n = (fsNoise(vFsWorld.xz * 0.11) - 0.5) * 0.30 * (0.35 + 0.65 * mid)
                + (fsNoise(vFsWorld.xz * 1.3) - 0.5) * 0.22 * mid
                + (fsNoise(vFsWorld.xz * 19.0) - 0.5) * 0.30 * fine;
        diffuseColor.rgb *= 1.0 + n;
      }
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	{
  vec3 fsUpV = normalize((viewMatrix * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
  float fsUp = dot(normal, fsUpV);
  diffuseColor.rgb = fsSeasonGround(diffuseColor.rgb);
  // (no snow on the water)
  float fsWater = step(diffuseColor.r + 0.05, diffuseColor.b) * step(diffuseColor.g, diffuseColor.b);
  diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.77582, 0.81485, 0.87137), fsSnowCover(uFsSnow, fsUp, 0.55, 0.8, vFsSeasonXZ) * (1.0 - fsWater));
}

{
  float fsMaskRaw;
#ifdef FS_COVER_EDGE
  fsMaskRaw = fsWtrMask(fsCoverRGB);
#else
  fsMaskRaw = fsWtrMask(texture2D(map, vMapUv).rgb);
#endif
  fsMaskRaw = smoothstep(0.02, 0.085, fsMaskRaw);
  fsWtrK = fsMaskRaw;

  // Optional 3D displaced basin carve-out (exposes 3D pebbled bed, caustics, submerged hulls & underwater dive).
  if (uFsWtrBasinCarve > 0.5 && fsWtrK > 0.35) {
    vec2 bw = vFsWtrW.xz + uOrigin.xz;
    if (bw.x >= uFsWtrBasinRect.x && bw.x <= uFsWtrBasinRect.z &&
        bw.y >= uFsWtrBasinRect.y && bw.y <= uFsWtrBasinRect.w) {
      discard;
    }
  }

  // Wet darkened shoreline margin feathered onto the grassy bank edge.
  if (fsWtrNearWater > 0.5 && fsWtrK < 0.5) {
    float wetRim = 1.0 - smoothstep(0.0, 0.42, fsWtrEdgeM);
    diffuseColor.rgb *= mix(1.0, 0.66, wetRim);
  }

  if (fsWtrK > 0.001) {
    // Smooth continuous bathymetric depth profile with ZERO 2m cover-texel stair-stepping:
    // hardware-bilinear multi-mip water fraction measures continuous distance from shore,
    // while `edgeRamp` smoothly feathers the immediate sub-texel waterline down to 0.06 m
    // (reaching 1.0 well inside the border texel so there is zero seam at the texel edge).
    vec3 mip15 = textureLod(map, vMapUv, 1.5).rgb;
    vec3 mip25 = textureLod(map, vMapUv, 2.5).rgb;
    vec3 mip35 = textureLod(map, vMapUv, 3.5).rgb;
    float w15 = smoothstep(0.012, 0.068, mip15.b - mip15.g);
    float w25 = smoothstep(0.012, 0.068, mip25.b - mip25.g);
    float w35 = smoothstep(0.012, 0.068, mip35.b - mip35.g);
    float smoothDeep = clamp(w15 * 0.42 + w25 * 0.34 + w35 * 0.24, 0.0, 1.0);
    float edgeRamp = fsWtrNearWater > 0.5 ? smoothstep(0.0, 0.95, fsWtrEdgeM) : 1.0;
    float depthSmooth = 0.14 + smoothDeep * 2.05;
    fsWtrDepthM = clamp(depthSmooth * mix(0.28, 1.0, edgeRamp), 0.06, 2.25);
    fsWtrDeep = smoothstep(0.16, 0.78, smoothDeep);
    // Warm pebbled/sandy riverbed albedo so shallow transmission and caustics read
    // clearly through the clear water column (and the bed receives live shadows/sun).
    float pebbleN = fsNoise(vFsWorld.xz * 2.7) * 0.55 + fsNoise(vFsWorld.xz * 9.5) * 0.45;
    vec3 bedAlbedo = mix(vec3(0.17, 0.145, 0.105), vec3(0.36, 0.315, 0.24), pebbleN);
    if (uFsWtrSkip < 0.5) {
      diffuseColor.rgb = mix(diffuseColor.rgb, bedAlbedo, fsWtrK);
    }
  }
}

#include <emissivemap_fragment>
	#include <lights_lambert_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <envmap_fragment>

if (fsWtrK > 0.001 && uFsWtrSkip < 0.5) {
  vec3 fsV = vFsWtrW - cameraPosition;
  float fsDist = length(fsV);
  fsV /= max(fsDist, 1e-3);
  vec2 worldXZ = vFsWtrW.xz + uOrigin.xz;
  float fsT = uFsWtrTime;
  vec2 windDir = uFsWtrWind;
  float windForce = clamp(length(uFsWtrWind), 0.35, 2.0);

  // Multi-scale wave normals from uFsWtrSurfAtlas + swell + capillary.
  float atlasA = 0.5;
  float atlasB = 0.5;
  vec2 longSlope = vec2(0.0);
  vec3 fsN = swSurfaceNormal(worldXZ, fsDist, fsT, windDir, windForce, atlasA, atlasB, longSlope);

  // Dynamic boat / wading Kelvin V-wake & ripple stamps.
  vec2 wakeSlope = vec2(0.0);
  float wakeFoam = swWakeField(worldXZ, fsT, fsDist, wakeSlope);
  fsN = normalize(fsN + vec3(-wakeSlope.x, 0.0, -wakeSlope.y));

  // Exact dielectric Fresnel (IOR 1.333).
  float ndv = clamp(dot(fsN, -fsV), 0.0, 1.0);
  float fsF = swFilmFresnel(ndv, fsDist);
  vec3 fsR = reflect(fsV, fsN);
  fsR.y = abs(fsR.y);
  vec3 fsSunDir = normalize(uFsWtrSunDir);

  // Sierra spectral river optics + under-bed caustics.
  float clarity = uFsWtrClarity;
  float depthM = fsWtrDepthM + 0.03;
  vec3 opticalBody = swOptics(outgoingLight, depthM, clarity, fsSunDir.y, -fsV, fsN,
                              worldXZ, fsT, fsDist, 0.12 * fsWtrDeep);

  // Planar reflection (when ready) blended with analytical sky dome via filmFresnel.
  float rough = clamp(0.16 + 0.15 * windForce * (1.0 - 0.5 * (1.0 - smoothstep(20.0, 240.0, fsDist))), 0.0, 1.0);
  vec3 reflCol = swPlanarReflection(vFsWtrW + vec3(uOrigin.x, 0.0, uOrigin.z), fsR, fsN, rough, fsSunDir, uFsWtrSunColor);
  // Gently attenuate reflection energy in wave troughs / at steep viewing angles so deep
  // channels keep their rich dark emerald-teal depth instead of washing out to pale sky.
  vec3 fsWater = mix(opticalBody, reflCol * (0.86 + 0.14 * atlasB), clamp(fsF * (0.90 + 0.10 * fsWtrDeep), 0.0, 0.95));

  // Anisotropic GGX direct sun glint + golden-hour solar arc.
  float sunWarm = 1.0 - smoothstep(0.08, 0.38, fsSunDir.y);
  float sunVis = smoothstep(-0.06, 0.06, fsSunDir.y);
  vec3 ggx = swDirectSunGGX(-fsV, fsN, fsSunDir, longSlope, rough, windForce, 0.18,
                            fsDist, fsF, sunVis, sunWarm, 0.35 + 0.65 * atlasB);
  fsWater += uFsWtrSunColor * ggx * (0.72 + 0.28 * sunVis);

  // Emergent emerald subsurface crest scatter.
  float sssCrest = pow(max(0.0, 1.0 - ndv), 2.4) * (0.4 + 0.6 * atlasB) * max(0.0, fsSunDir.y);
  fsWater += vec3(0.035, 0.165, 0.118) * (sssCrest * 0.42 * smoothstep(0.15, 0.95, depthM));

  // Delicate lacy shoreline foam & rhythmic swash + dynamic boat/vehicle aerated wake foam.
  float shoreFoam = swShoreFoam(worldXZ, depthM, fsWtrEdgeM, fsT, windForce, fsDist);
  float wakeAmt = clamp(wakeFoam * 0.90, 0.0, 0.92);
  vec3 shoreCol = mix(vec3(0.70, 0.77, 0.79), uFsWtrHorizon * 1.05 + vec3(0.10), 0.35);
  vec3 wakeCol = mix(vec3(0.82, 0.89, 0.91), uFsWtrSunColor * 0.92 + uFsWtrHorizon * 0.30, 0.42);
  fsWater = mix(fsWater, shoreCol, clamp(shoreFoam, 0.0, 0.72) * (1.0 - 0.30 * fsF));
  fsWater = mix(fsWater, wakeCol, wakeAmt * (1.0 - 0.16 * fsF));

  outgoingLight = mix(outgoingLight, fsWater, fsWtrK);
}

#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
})GLSL";
  return s;
}

// ---------------------------------------------------------------------------
// Far-horizon water shader (fs-far|fs-season-far|fs-water-far)
// ---------------------------------------------------------------------------
const char* const kFarVertex = R"GLSL(#define LAMBERT
varying vec3 vViewPosition;
#include <common>

varying vec3 vFsWtrW;
#ifdef FS_WATER_DROP
uniform sampler2D map;

float fsWtrMask(vec3 c) {
  return smoothstep(0.02, 0.07, c.b - c.g) * step(c.r + 0.05, c.b);
}
#endif


varying vec2 vFsSeasonXZ;
uniform float uFsLeaves;
uniform float uFsSpring;
uniform float uFsBlossom;
uniform float uFsAutumn;

varying vec2 vFarXZ;
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>

	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>

vFsWtrW = (modelMatrix * vec4(transformed, 1.0)).xyz;


{
  vec4 fsW = vec4(transformed, 1.0);
#ifdef USE_INSTANCING
  fsW = instanceMatrix * fsW;
#endif
  vFsSeasonXZ = (modelMatrix * fsW).xz;
}

	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
vFarXZ = (modelMatrix * vec4(transformed, 1.0)).xz;
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
})GLSL";

std::string buildFarFragment() {
  std::string s;
  s.reserve(10240);
  s += R"GLSL(#define LAMBERT
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
)GLSL";
  s += kSierraWaterChunk;
  s += R"GLSL(
varying vec3 vFsWtrW;
// how much this pixel is water (0 .. 1), and how deep (0 at the edge .. 1 in the middle)
float fsWtrK = 0.0;
float fsWtrDeep = 0.0;

float fsWtrMask(vec3 c) {
  return smoothstep(0.02, 0.07, c.b - c.g) * step(c.r + 0.05, c.b);
}

varying vec2 vFsSeasonXZ;
uniform float uFsLeaves;
uniform float uFsSpring;
uniform float uFsAutumn;
uniform float uFsDormant;
uniform float uFsSnow;
uniform float uFsRoadSnow;
float fsSeasonHash(vec2 p) {
  p = fract(p * vec2(127.13, 311.71));
  p += dot(p, p + 19.19);
  return fract(p.x * p.y);
}
float fsSeasonNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(fsSeasonHash(i), fsSeasonHash(i + vec2(1.0, 0.0)), f.x), mix(fsSeasonHash(i + vec2(0.0, 1.0)), fsSeasonHash(i + vec2(1.0, 1.0)), f.x), f.y);
}
// how much of a surface the snow covers: on what faces the sky, in patches where it is thin
float fsSnowCover(float amount, float up, float lo, float hi, vec2 xz) {
  if (amount <= 0.001) return 0.0;
  float n = fsSeasonNoise(xz * 0.31) * 0.65 + fsSeasonNoise(xz * 2.3) * 0.35;
  float e = 1.15 - 1.3 * amount;
  return smoothstep(lo, hi, up) * smoothstep(e - 0.15, e + 0.15, n);
}
// what the season does to a ground colour: green plants, fields, the forest floor
vec3 fsSeasonGround(vec3 c) {
  float mx = max(max(c.r, c.g), max(c.b, 1e-4));
  float veg = smoothstep(0.08, 0.3, (c.g - max(c.r, c.b)) / mx);
  float field = smoothstep(0.3, 0.45, (min(c.r, c.g) - c.b) / mx) * (1.0 - smoothstep(0.08, 0.2, abs(c.r - c.g) / mx));
  float l = dot(c, vec3(0.2126, 0.7152, 0.0722));
  float dark = 1.0 - smoothstep(0.06, 0.14, l);
  float fl = l / 0.35402;
  float litter = max(uFsAutumn * (1.0 - uFsLeaves), uFsDormant);
  vec3 o = c;
  o = mix(o, o * vec3(1.10000, 1.15000, 0.90000), uFsSpring * veg);
  o = mix(o, vec3(0.20156, 0.32314, 0.06848) * fl, uFsSpring * field * 0.7);
  o = mix(o, o * vec3(1.15000, 0.92000, 0.80000), uFsAutumn * veg * (1.0 - dark) * 0.6);
  o = mix(o, o * vec3(2.20000, 0.85000, 0.70000), veg * dark * litter * 0.8);
  o = mix(o, vec3(0.23840, 0.16203, 0.07819) * fl, uFsAutumn * field * 0.7);
  float dl = dot(o, vec3(0.2126, 0.7152, 0.0722));
  o = mix(o, dl * vec3(1.10000, 1.00000, 0.78000), uFsDormant * veg * (1.0 - dark) * 0.55);
  o = mix(o, vec3(0.18116, 0.13014, 0.07421) * fl, uFsDormant * field * 0.75);
  return o;
}

varying vec2 vFarXZ;
uniform float uInner;
uniform vec2 uCam;
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <envmap_physical_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_lambert_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
  if (distance(vFarXZ, uCam) < uInner) discard;
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	{
  vec3 fsUpV = normalize((viewMatrix * vec4(0.0, 1.0, 0.0, 0.0)).xyz);
  float fsUp = dot(normal, fsUpV);
  diffuseColor.rgb = fsSeasonGround(diffuseColor.rgb);
  // (no snow on the water)
  float fsWater = step(diffuseColor.r + 0.05, diffuseColor.b) * step(diffuseColor.g, diffuseColor.b);
  diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.77582, 0.81485, 0.87137), fsSnowCover(uFsSnow, fsUp, 0.55, 0.8, vFsSeasonXZ) * (1.0 - fsWater));
}

{
  fsWtrK = fsWtrMask(vColor.rgb);
  fsWtrDeep = 1.0;
  if (uFsWtrSkip < 0.5) {
    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.18, 0.17, 0.13), fsWtrK);
  }
}

#include <emissivemap_fragment>
	#include <lights_lambert_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <envmap_fragment>

if (fsWtrK > 0.001 && uFsWtrSkip < 0.5) {
  vec3 fsV = vFsWtrW - cameraPosition;
  float fsDist = length(fsV);
  fsV /= max(fsDist, 1e-3);
  vec2 worldXZ = vFsWtrW.xz + uOrigin.xz;
  float fsT = uFsWtrTime;
  vec2 windDir = uFsWtrWind;
  float windForce = clamp(length(uFsWtrWind), 0.35, 2.0);

  // Distant Sierra Water multi-scale normal synthesis + linear swell.
  float atlasA = 0.5;
  float atlasB = 0.5;
  vec2 longSlope = vec2(0.0);
  vec3 fsN = swSurfaceNormal(worldXZ, fsDist, fsT, windDir, windForce * 0.85, atlasA, atlasB, longSlope);

  float ndv = clamp(dot(fsN, -fsV), 0.0, 1.0);
  float fsF = swFilmFresnel(ndv, fsDist);
  vec3 fsR = reflect(fsV, fsN);
  fsR.y = abs(fsR.y);
  vec3 fsSunDir = normalize(uFsWtrSunDir);

  // Deep river/lake optics + far reflection.
  vec3 opticalBody = swOptics(outgoingLight, 4.4, uFsWtrClarity, fsSunDir.y, -fsV, fsN,
                              worldXZ, fsT, fsDist, 0.85);
  float rough = clamp(0.35 + 0.18 * windForce, 0.0, 1.0);
  vec3 reflCol = swPlanarReflection(vFsWtrW + vec3(uOrigin.x, 0.0, uOrigin.z), fsR, fsN, rough, fsSunDir, uFsWtrSunColor);
  vec3 fsWater = mix(opticalBody, reflCol * (0.86 + 0.14 * atlasB), clamp(fsF * (0.90 + 0.10 * fsWtrDeep), 0.0, 0.95));

  // Anisotropic GGX direct sun reflection + low-sun arc for far water.
  float sunWarm = 1.0 - smoothstep(0.08, 0.38, fsSunDir.y);
  float sunVis = smoothstep(-0.06, 0.06, fsSunDir.y);
  vec3 ggx = swDirectSunGGX(-fsV, fsN, fsSunDir, longSlope, rough, windForce * 0.85, 0.65,
                            fsDist, fsF, sunVis, sunWarm, 0.45 + 0.55 * atlasB);
  fsWater += uFsWtrSunColor * ggx * (0.55 + 0.45 * sunVis);

  outgoingLight = mix(outgoingLight, fsWater, fsWtrK);
}

#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
})GLSL";
  return s;
}

}  // namespace

const char* sierraWaterTerrainVertex() { return kTerrainVertex; }
const char* sierraWaterTerrainFragment() {
  static const std::string s = buildTerrainFragment();
  return s.c_str();
}
const char* sierraWaterFarVertex() { return kFarVertex; }
const char* sierraWaterFarFragment() {
  static const std::string s = buildFarFragment();
  return s.c_str();
}

const char* sierraWaterTerrainFragmentES300() {
  static const std::string s =
      std::string("#version 300 es\nprecision highp float;\n#define varying in\n"
                  "layout(location = 0) out highp vec4 pc_fragColor;\n"
                  "#define gl_FragColor pc_fragColor\n#define texture2D texture\n") +
      sierraWaterTerrainFragment();
  return s.c_str();
}

const char* sierraWaterFarFragmentES300() {
  static const std::string s =
      std::string("#version 300 es\nprecision highp float;\n#define varying in\n"
                  "layout(location = 0) out highp vec4 pc_fragColor;\n"
                  "#define gl_FragColor pc_fragColor\n#define texture2D texture\n") +
      sierraWaterFarFragment();
  return s.c_str();
}

const char* sierraWaterUniformNames() {
  return "uFsLeaves uFsSpring uFsBlossom uFsAutumn uFsDormant uFsSnow uFsRoadSnow "
         "uInner uCam uOrientation "
         "uFsWtrTime uFsWtrZenith uFsWtrHorizon uFsWtrSunDir uFsWtrSunColor "
         "uFsWtrSurfAtlas uFsWtrFoamAtlas uFsWtrCausticAtlas "
         "uFsWtrReflMap uFsWtrReflVP uFsWtrReflReady "
         "uFsWtrWind uFsWtrClarity uFsWtrWakes uFsWtrWakeDir uFsWtrSkip";
}

const char* sierraWaterChunkPars() { return kSierraWaterChunk; }

}  // namespace fs::sierra
