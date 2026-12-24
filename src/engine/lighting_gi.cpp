// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/lighting_gi.h"

#include <algorithm>
#include <cmath>

namespace fs {

namespace {

constexpr uint32_t kGlRgba8 = 0x8058u;

RenderTargetPtr makeTarget(int w, int h, bool depthTex, bool halfFloat) {
  auto rt = std::make_shared<RenderTarget>(std::max(1, w), std::max(1, h), depthTex, 1);
  rt->depthTexture = depthTex;
  rt->halfFloat = halfFloat;
  rt->generateMipmaps = false;
  if (rt->texture) {
    rt->texture->minFilter = Filter::Linear;
    rt->texture->magFilter = Filter::Linear;
    rt->texture->wrapS = Wrapping::ClampToEdge;
    rt->texture->wrapT = Wrapping::ClampToEdge;
    rt->texture->generateMipmaps = false;
  }
  return rt;
}

}  // namespace

LightingGiPipeline::~LightingGiPipeline() { dispose(); }

std::string LightingGiPipeline::giPassFragmentSource(LightingTier tier) {
  const bool ultra = (tier == LightingTier::Ultra);
  const std::string dirs = ultra ? "6" : "4";
  const std::string steps = ultra ? "4" : "3";
  const std::string contactSteps = ultra ? "7" : "5";
  return R"GLSL(
in vec2 vUv;
uniform sampler2D uSceneColor;
uniform sampler2D uSceneDepth;
uniform mat4 uInvProj;
uniform mat4 uProj;
uniform vec3 uSunDirView;
uniform vec4 uSunColorElev;
uniform vec2 uFullSize;
uniform vec2 uNearFar;
uniform vec4 uGiParams;

float peIgn(vec2 p) {
  return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715))));
}

vec3 viewPosFromDepth(vec2 uv, float d) {
  vec4 clip = vec4(uv * 2.0 - 1.0, d * 2.0 - 1.0, 1.0);
  vec4 vp = uInvProj * clip;
  float invW = 1.0 / (abs(vp.w) > 1e-6 ? vp.w : 1e-6);
  return vp.xyz * invW;
}

float linearDepthFromHw(float d) {
  float n = uNearFar.x;
  float f = uNearFar.y;
  return (n * f) / max(f - d * (f - n), 1e-4);
}

void main() {
  float d0 = texture(uSceneDepth, vUv).r;
  if (d0 >= 0.999995) {
    gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0);
    return;
  }

  vec3 P = viewPosFromDepth(vUv, d0);
  float linZ = max(-P.z, uNearFar.x);
  float distFade = 1.0 - smoothstep(85.0, 145.0, linZ);
  if (distFade <= 0.001) {
    gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0);
    return;
  }

  // Depth-aware view-space normal reconstruction (avoids dark halos across object silhouettes)
  vec2 px = vec2(1.0) / max(uFullSize, vec2(1.0));
  float dL = texture(uSceneDepth, clamp(vUv - vec2(px.x, 0.0), vec2(0.001), vec2(0.999))).r;
  float dR = texture(uSceneDepth, clamp(vUv + vec2(px.x, 0.0), vec2(0.001), vec2(0.999))).r;
  float dB = texture(uSceneDepth, clamp(vUv - vec2(0.0, px.y), vec2(0.001), vec2(0.999))).r;
  float dT = texture(uSceneDepth, clamp(vUv + vec2(0.0, px.y), vec2(0.001), vec2(0.999))).r;

  vec3 pL = viewPosFromDepth(clamp(vUv - vec2(px.x, 0.0), vec2(0.001), vec2(0.999)), dL);
  vec3 pR = viewPosFromDepth(clamp(vUv + vec2(px.x, 0.0), vec2(0.001), vec2(0.999)), dR);
  vec3 pB = viewPosFromDepth(clamp(vUv - vec2(0.0, px.y), vec2(0.001), vec2(0.999)), dB);
  vec3 pT = viewPosFromDepth(clamp(vUv + vec2(0.0, px.y), vec2(0.001), vec2(0.999)), dT);

  vec3 dx = (abs(pR.z - P.z) < abs(P.z - pL.z)) ? (pR - P) : (P - pL);
  vec3 dy = (abs(pT.z - P.z) < abs(P.z - pB.z)) ? (pT - P) : (P - pB);
  vec3 cr = cross(dx, dy);
  float crLen = length(cr);
  vec3 N = (crLen > 1e-6) ? (cr / crLen) : vec3(0.0, 0.0, 1.0);
  if (dot(N, -P) < 0.0) N = -N;

  float phi = peIgn(gl_FragCoord.xy) * 6.2831853;
  float jitter = peIgn(gl_FragCoord.yx + vec2(17.0, 31.0));

  float worldRad = clamp(linZ * 0.085, 0.85, 4.5);
  float projScale = abs(uProj[1][1]);
  float uvRad = clamp((worldRad * projScale) / max(linZ, 0.5), 0.012, 0.095);
  vec2 aspectScale = vec2(uFullSize.y / max(uFullSize.x, 1.0), 1.0);

  const int DIRS = )GLSL" + dirs + R"GLSL(;
  const int STEPS = )GLSL" + steps + R"GLSL(;

  float aoAccum = 0.0;
  vec3 giAccum = vec3(0.0);

  for (int d = 0; d < DIRS; d++) {
    float ang = phi + (float(d) / float(DIRS)) * 6.2831853;
    vec2 dir2 = vec2(cos(ang), sin(ang)) * aspectScale;
    float maxOcc = 0.0;
    for (int s = 0; s < STEPS; s++) {
      float frac = (float(s) + 0.35 + 0.55 * jitter) / float(STEPS);
      vec2 suv = vUv + dir2 * (uvRad * frac * frac);
      if (suv.x < 0.002 || suv.x > 0.998 || suv.y < 0.002 || suv.y > 0.998) continue;
      float sd = texture(uSceneDepth, suv).r;
      if (sd >= 0.999995) continue;
      vec3 S = viewPosFromDepth(suv, sd);
      vec3 diff = S - P;
      float dist2 = dot(diff, diff);
      float dist = sqrt(max(dist2, 1e-6));
      float falloff = clamp(1.0 - dist / worldRad, 0.0, 1.0);
      if (falloff <= 0.0) continue;
      float nd = dot(N, diff / dist);
      float occ = clamp(nd - 0.14, 0.0, 1.0) * falloff * falloff;
      maxOcc = max(maxOcc, occ);

      if (nd > 0.08 && dist > 0.12) {
        vec3 scol = min(texture(uSceneColor, suv).rgb, vec3(3.5));
        float giW = nd * falloff / (1.0 + dist2 * 0.35);
        giAccum += scol * giW;
      }
    }
    aoAccum += (1.0 - maxOcc);
  }

  float ao = clamp(aoAccum / float(DIRS), 0.0, 1.0);
  ao = mix(1.0, pow(ao, 1.25), clamp(uGiParams.x * 0.72, 0.0, 1.0) * distFade);
  vec3 gi = (giAccum / float(DIRS)) * (0.48 * uGiParams.y * distFade);

  // Screen-space sun contact shadows for wheel/curb/facade micro-occlusion
  float contactVis = 1.0;
  float sunElev = uSunColorElev.a;
  if (uGiParams.z > 0.01 && sunElev > 0.04 && linZ < 65.0 && dot(N, uSunDirView) > 0.06) {
    const int CSTEPS = )GLSL" + contactSteps + R"GLSL(;
    float maxMarch = clamp(linZ * 0.045, 0.45, 1.65);
    float hitAccum = 0.0;
    for (int i = 0; i < CSTEPS; i++) {
      float t = ((float(i) + 0.3 + 0.6 * jitter) / float(CSTEPS)) * maxMarch;
      vec3 rayP = P + uSunDirView * t;
      vec4 clip = uProj * vec4(rayP, 1.0);
      if (clip.w <= 1e-5) break;
      vec3 ndc = clip.xyz / clip.w;
      vec2 suv = ndc.xy * 0.5 + 0.5;
      if (suv.x < 0.002 || suv.x > 0.998 || suv.y < 0.002 || suv.y > 0.998) break;
      float sd = texture(uSceneDepth, suv).r;
      if (sd >= 0.999995) continue;
      float sampleLinZ = linearDepthFromHw(sd);
      float rayLinZ = -rayP.z;
      float diffZ = rayLinZ - sampleLinZ;
      float thickness = clamp(0.18 + linZ * 0.018, 0.2, 0.85);
      if (diffZ > 0.025 && diffZ < thickness) {
        float w = 1.0 - (t / maxMarch);
        hitAccum = max(hitAccum, w);
      }
    }
    float cFade = (1.0 - smoothstep(35.0, 65.0, linZ)) * smoothstep(0.04, 0.16, sunElev);
    contactVis = 1.0 - hitAccum * clamp(uGiParams.z * 0.58, 0.0, 0.78) * cFade;
  }

  float vis = clamp(ao * contactVis, 0.0, 1.0);
  vec3 giEnc = gi / (vec3(1.0) + max(gi, vec3(0.0)));
  gl_FragColor = vec4(clamp(giEnc, 0.0, 0.99), vis);
}
)GLSL";
}

std::string LightingGiPipeline::blurPassFragmentSource() {
  return R"GLSL(
in vec2 vUv;
uniform sampler2D uGiRaw;
uniform sampler2D uSceneDepth;
uniform vec2 uHalfTexel;
uniform vec2 uNearFar;

float linearDepthFromHw(float d) {
  float n = uNearFar.x;
  float f = uNearFar.y;
  return (n * f) / max(f - d * (f - n), 1e-4);
}

void main() {
  float d0 = texture(uSceneDepth, vUv).r;
  if (d0 >= 0.999995) {
    gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0);
    return;
  }
  float z0 = linearDepthFromHw(d0);
  float zThresh = max(0.045 * z0, 0.14);

  vec4 sum = vec4(0.0);
  float wSum = 0.0;

  for (int dy = -1; dy <= 1; dy++) {
    for (int dx = -1; dx <= 1; dx++) {
      vec2 suv = clamp(vUv + vec2(float(dx), float(dy)) * uHalfTexel * 1.35, vec2(0.001), vec2(0.999));
      float sd = texture(uSceneDepth, suv).r;
      if (sd >= 0.999995) continue;
      float sz = linearDepthFromHw(sd);
      float wSpatial = (dx == 0 && dy == 0) ? 4.0 : ((dx == 0 || dy == 0) ? 2.0 : 1.0);
      float wDepth = exp(-abs(sz - z0) / zThresh);
      float w = wSpatial * wDepth;
      sum += texture(uGiRaw, suv) * w;
      wSum += w;
    }
  }

  gl_FragColor = (wSum > 1e-5) ? (sum / wSum) : texture(uGiRaw, vUv);
}
)GLSL";
}

std::string LightingGiPipeline::bloomPassFragmentSource(bool vertical) {
  if (!vertical) {
    return R"GLSL(
in vec2 vUv;
uniform sampler2D uSceneColor;
uniform vec2 uBloomTexel;
uniform vec4 uBloomParams;

vec3 extractBright(vec3 c, float thresh, float knee) {
  vec3 clamped = min(max(c, vec3(0.0)), vec3(8.0));
  float lum = dot(clamped, vec3(0.2126, 0.7152, 0.0722));
  float soft = clamp(lum - thresh + knee, 0.0, 2.0 * knee);
  soft = (soft * soft) / max(4.0 * knee, 1e-4);
  float contrib = max(lum - thresh, soft) / max(lum, 1e-4);
  return clamped * max(contrib, 0.0);
}

void main() {
  float thresh = uBloomParams.x;
  float knee = uBloomParams.y;
  vec3 acc = extractBright(texture(uSceneColor, vUv).rgb, thresh, knee) * 0.227027;
  vec2 o1 = vec2(uBloomTexel.x * 1.45, 0.0);
  vec2 o2 = vec2(uBloomTexel.x * 2.90, 0.0);
  vec2 o3 = vec2(uBloomTexel.x * 4.35, 0.0);
  vec2 o4 = vec2(uBloomTexel.x * 5.80, 0.0);
  acc += (extractBright(texture(uSceneColor, clamp(vUv + o1, vec2(0.001), vec2(0.999))).rgb, thresh, knee) +
          extractBright(texture(uSceneColor, clamp(vUv - o1, vec2(0.001), vec2(0.999))).rgb, thresh, knee)) * 0.1945946;
  acc += (extractBright(texture(uSceneColor, clamp(vUv + o2, vec2(0.001), vec2(0.999))).rgb, thresh, knee) +
          extractBright(texture(uSceneColor, clamp(vUv - o2, vec2(0.001), vec2(0.999))).rgb, thresh, knee)) * 0.1216216;
  acc += (extractBright(texture(uSceneColor, clamp(vUv + o3, vec2(0.001), vec2(0.999))).rgb, thresh, knee) +
          extractBright(texture(uSceneColor, clamp(vUv - o3, vec2(0.001), vec2(0.999))).rgb, thresh, knee)) * 0.054054;
  acc += (extractBright(texture(uSceneColor, clamp(vUv + o4, vec2(0.001), vec2(0.999))).rgb, thresh, knee) +
          extractBright(texture(uSceneColor, clamp(vUv - o4, vec2(0.001), vec2(0.999))).rgb, thresh, knee)) * 0.016216;
  gl_FragColor = vec4(acc, 1.0);
}
)GLSL";
  }
  return R"GLSL(
in vec2 vUv;
uniform sampler2D uBloomA;
uniform vec2 uBloomTexel;

void main() {
  vec3 acc = texture(uBloomA, vUv).rgb * 0.227027;
  vec2 o1 = vec2(0.0, uBloomTexel.y * 1.45);
  vec2 o2 = vec2(0.0, uBloomTexel.y * 2.90);
  vec2 o3 = vec2(0.0, uBloomTexel.y * 4.35);
  vec2 o4 = vec2(0.0, uBloomTexel.y * 5.80);
  acc += (texture(uBloomA, clamp(vUv + o1, vec2(0.001), vec2(0.999))).rgb +
          texture(uBloomA, clamp(vUv - o1, vec2(0.001), vec2(0.999))).rgb) * 0.1945946;
  acc += (texture(uBloomA, clamp(vUv + o2, vec2(0.001), vec2(0.999))).rgb +
          texture(uBloomA, clamp(vUv - o2, vec2(0.001), vec2(0.999))).rgb) * 0.1216216;
  acc += (texture(uBloomA, clamp(vUv + o3, vec2(0.001), vec2(0.999))).rgb +
          texture(uBloomA, clamp(vUv - o3, vec2(0.001), vec2(0.999))).rgb) * 0.054054;
  acc += (texture(uBloomA, clamp(vUv + o4, vec2(0.001), vec2(0.999))).rgb +
          texture(uBloomA, clamp(vUv - o4, vec2(0.001), vec2(0.999))).rgb) * 0.016216;
  gl_FragColor = vec4(acc, 1.0);
}
)GLSL";
}

std::string LightingGiPipeline::compositePassFragmentSource(bool fxaa) {
  std::string body = R"GLSL(
in vec2 vUv;
uniform sampler2D uSceneColor;
uniform sampler2D uSceneDepth;
uniform sampler2D uGiBlur;
uniform sampler2D uBloomB;
uniform vec2 uFullTexel;
uniform vec4 uCompParams;

vec3 peRRTAndODTFit(vec3 v) {
  vec3 a = v * (v + 0.0245786) - 0.000090537;
  vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081;
  return a / b;
}

vec3 peAcesFilmic(vec3 color, float exposure) {
  const mat3 ACESInputMat = mat3(
    vec3( 0.59719,  0.07600,  0.02840),
    vec3( 0.35458,  0.90834,  0.13383),
    vec3( 0.04823,  0.01566,  0.83777)
  );
  const mat3 ACESOutputMat = mat3(
    vec3( 1.60475, -0.10208, -0.00327),
    vec3(-0.53108,  1.10813, -0.07276),
    vec3(-0.07367, -0.00605,  1.07602)
  );
  color *= exposure / 0.6;
  color = ACESInputMat * color;
  color = peRRTAndODTFit(color);
  color = ACESOutputMat * color;
  return clamp(color, vec3(0.0), vec3(1.0));
}

vec3 peLinearToSrgb(vec3 c) {
  vec3 lo = c * 12.92;
  vec3 hi = 1.055 * pow(max(c, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
  return mix(hi, lo, step(c, vec3(0.0031308)));
}

float peLum(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }

vec3 sampleScene(vec2 uv) {
)GLSL";

  if (fxaa) {
    body += R"GLSL(
  vec3 rgbM  = texture(uSceneColor, uv).rgb;
  vec3 rgbNW = texture(uSceneColor, clamp(uv + vec2(-uFullTexel.x, -uFullTexel.y), vec2(0.0005), vec2(0.9995))).rgb;
  vec3 rgbNE = texture(uSceneColor, clamp(uv + vec2( uFullTexel.x, -uFullTexel.y), vec2(0.0005), vec2(0.9995))).rgb;
  vec3 rgbSW = texture(uSceneColor, clamp(uv + vec2(-uFullTexel.x,  uFullTexel.y), vec2(0.0005), vec2(0.9995))).rgb;
  vec3 rgbSE = texture(uSceneColor, clamp(uv + vec2( uFullTexel.x,  uFullTexel.y), vec2(0.0005), vec2(0.9995))).rgb;

  float lM  = peLum(rgbM  / (vec3(1.0) + max(rgbM,  vec3(0.0))));
  float lNW = peLum(rgbNW / (vec3(1.0) + max(rgbNW, vec3(0.0))));
  float lNE = peLum(rgbNE / (vec3(1.0) + max(rgbNE, vec3(0.0))));
  float lSW = peLum(rgbSW / (vec3(1.0) + max(rgbSW, vec3(0.0))));
  float lSE = peLum(rgbSE / (vec3(1.0) + max(rgbSE, vec3(0.0))));

  float lMin = min(lM, min(min(lNW, lNE), min(lSW, lSE)));
  float lMax = max(lM, max(max(lNW, lNE), max(lSW, lSE)));
  float range = lMax - lMin;
  if (range < max(0.045, lMax * 0.12)) return rgbM;

  vec2 dir;
  dir.x = -((lNW + lNE) - (lSW + lSE));
  dir.y =  ((lNW + lSW) - (lNE + lSE));
  float dirReduce = max((lNW + lNE + lSW + lSE) * 0.03125, 0.0078125);
  float rcpDirMin = 1.0 / (min(abs(dir.x), abs(dir.y)) + dirReduce);
  dir = clamp(dir * rcpDirMin, vec2(-4.0), vec2(4.0)) * uFullTexel;

  vec3 rgbA = 0.5 * (
    texture(uSceneColor, clamp(uv + dir * (1.0 / 3.0 - 0.5), vec2(0.0005), vec2(0.9995))).rgb +
    texture(uSceneColor, clamp(uv + dir * (2.0 / 3.0 - 0.5), vec2(0.0005), vec2(0.9995))).rgb
  );
  vec3 rgbB = rgbA * 0.5 + 0.25 * (
    texture(uSceneColor, clamp(uv + dir * -0.5, vec2(0.0005), vec2(0.9995))).rgb +
    texture(uSceneColor, clamp(uv + dir *  0.5, vec2(0.0005), vec2(0.9995))).rgb
  );
  float lB = peLum(rgbB / (vec3(1.0) + max(rgbB, vec3(0.0))));
  return (lB < lMin || lB > lMax) ? rgbA : rgbB;
)GLSL";
  } else {
    body += R"GLSL(
  return texture(uSceneColor, uv).rgb;
)GLSL";
  }

  body += R"GLSL(
}

void main() {
  vec3 col = max(sampleScene(vUv), vec3(0.0));
  float depth = texture(uSceneDepth, vUv).r;
  vec4 giSample = texture(uGiBlur, vUv);

  if (depth < 0.999995) {
    float lum = peLum(col);
    float emissiveGuard = 1.0 - smoothstep(0.95, 2.4, lum);
    float vis = giSample.a;
    col *= mix(1.0, vis, emissiveGuard);

    vec3 giEnc = clamp(giSample.rgb, vec3(0.0), vec3(0.96));
    vec3 giIrr = giEnc / max(vec3(1.0) - giEnc, vec3(0.04));
    vec3 surfaceMod = mix(vec3(0.55), clamp(col * 0.85 + vec3(0.14), vec3(0.14), vec3(1.15)), 0.55);
    col += giIrr * surfaceMod;
  }

  if (uCompParams.y > 0.001) {
    col += max(texture(uBloomB, vUv).rgb, vec3(0.0)) * uCompParams.y;
  }

  float exposure = uCompParams.x;
  vec3 mapped = (exposure > 0.0) ? peAcesFilmic(col, exposure) : clamp(col, vec3(0.0), vec3(1.0));
  vec3 outCol = (uCompParams.z > 0.5) ? peLinearToSrgb(mapped) : mapped;
  gl_FragColor = vec4(outCol, 1.0);
}
)GLSL";
  return body;
}

void LightingGiPipeline::ensureTargets(int width, int height) {
  const int w = std::max(1, width);
  const int h = std::max(1, height);
  if (sceneRt_ && curW_ == w && curH_ == h) return;

  const int hw = std::max(1, (w + 1) / 2);
  const int hh = std::max(1, (h + 1) / 2);
  const int qw = std::max(1, (w + 3) / 4);
  const int qh = std::max(1, (h + 3) / 4);

  if (!sceneRt_) {
    sceneRt_ = makeTarget(w, h, true, true);
    giRawRt_ = makeTarget(hw, hh, false, false);
    giBlurRt_ = makeTarget(hw, hh, false, false);
    bloomARt_ = makeTarget(qw, qh, false, true);
    bloomBRt_ = makeTarget(qw, qh, false, true);
  } else {
    sceneRt_->setSize(w, h);
    giRawRt_->setSize(hw, hh);
    giBlurRt_->setSize(hw, hh);
    bloomARt_->setSize(qw, qh);
    bloomBRt_->setSize(qw, qh);
  }
  curW_ = w;
  curH_ = h;
}

void LightingGiPipeline::ensureMaterials() {
  if (matGiHigh_) return;

  uSceneColor_ = uniform(TexturePtr(nullptr));
  uSceneDepth_ = uniform(TexturePtr(nullptr));
  uGiRaw_ = uniform(TexturePtr(nullptr));
  uGiBlur_ = uniform(TexturePtr(nullptr));
  uBloomA_ = uniform(TexturePtr(nullptr));
  uBloomB_ = uniform(TexturePtr(nullptr));
  uInvProj_ = uniform(Matrix4());
  uProj_ = uniform(Matrix4());
  uSunDirView_ = uniform(Vector3(0, 1, 0));
  uSunColorElev_ = uniform(Vector4(1, 1, 1, 0.5));
  uHalfTexel_ = uniform(Vector2(1.0 / 640.0, 1.0 / 360.0));
  uFullSize_ = uniform(Vector2(1280.0, 720.0));
  uFullTexel_ = uniform(Vector2(1.0 / 1280.0, 1.0 / 720.0));
  uBloomTexel_ = uniform(Vector2(1.0 / 320.0, 1.0 / 180.0));
  uNearFar_ = uniform(Vector2(0.25, 4500.0));
  uGiParams_ = uniform(Vector4(1.0, 1.0, 1.0, 1.0));
  uBloomParams_ = uniform(Vector4(1.12, 0.45, 0.0, 0.0));
  uCompParams_ = uniform(Vector4(0.85, 0.26, 1.0, 1.0));

  MaterialParams pp;
  pp.depthTest = false;
  pp.depthWrite = false;
  pp.fog = false;
  pp.toneMapped = false;

  const std::map<std::string, UniformPtr> giUniforms = {
      {"uSceneColor", uSceneColor_},
      {"uSceneDepth", uSceneDepth_},
      {"uInvProj", uInvProj_},
      {"uProj", uProj_},
      {"uSunDirView", uSunDirView_},
      {"uSunColorElev", uSunColorElev_},
      {"uFullSize", uFullSize_},
      {"uNearFar", uNearFar_},
      {"uGiParams", uGiParams_},
  };
  matGiHigh_ = shaderMaterial("", giPassFragmentSource(LightingTier::High), giUniforms, pp);
  matGiHigh_->name = "pe_lighting020_gi_high";
  matGiUltra_ = shaderMaterial("", giPassFragmentSource(LightingTier::Ultra), giUniforms, pp);
  matGiUltra_->name = "pe_lighting020_gi_ultra";

  matBlur_ = shaderMaterial("", blurPassFragmentSource(),
                            {{"uGiRaw", uGiRaw_},
                             {"uSceneDepth", uSceneDepth_},
                             {"uHalfTexel", uHalfTexel_},
                             {"uNearFar", uNearFar_}},
                            pp);
  matBlur_->name = "pe_lighting020_blur";

  matBloomH_ = shaderMaterial("", bloomPassFragmentSource(false),
                              {{"uSceneColor", uSceneColor_},
                               {"uBloomTexel", uBloomTexel_},
                               {"uBloomParams", uBloomParams_}},
                              pp);
  matBloomH_->name = "pe_lighting020_bloom_h";

  matBloomV_ = shaderMaterial("", bloomPassFragmentSource(true),
                              {{"uBloomA", uBloomA_},
                               {"uBloomTexel", uBloomTexel_}},
                              pp);
  matBloomV_->name = "pe_lighting020_bloom_v";

  const std::map<std::string, UniformPtr> compUniforms = {
      {"uSceneColor", uSceneColor_},
      {"uSceneDepth", uSceneDepth_},
      {"uGiBlur", uGiBlur_},
      {"uBloomB", uBloomB_},
      {"uFullTexel", uFullTexel_},
      {"uCompParams", uCompParams_},
  };
  matCompPlain_ = shaderMaterial("", compositePassFragmentSource(false), compUniforms, pp);
  matCompPlain_->name = "pe_lighting020_comp";
  matCompFxaa_ = shaderMaterial("", compositePassFragmentSource(true), compUniforms, pp);
  matCompFxaa_->name = "pe_lighting020_comp_fxaa";
}

void LightingGiPipeline::render(Renderer& renderer, Scene& scene, Camera& camera,
                                const Vector3& sunWorldDir, const Color& sunLinearColor, double sunIntensity) {
  if (!renderer.lighting.enabled() || !renderer.available()) {
    if (sceneRt_) dispose();
    renderer.render(scene, camera);
    return;
  }

  const RenderTargetPtr finalTarget = renderer.getRenderTarget();
  const int w = finalTarget ? finalTarget->width : renderer.bufferWidth();
  const int h = finalTarget ? finalTarget->height : renderer.bufferHeight();
  if (w <= 0 || h <= 0) {
    renderer.render(scene, camera);
    return;
  }

  ensureTargets(w, h);
  ensureMaterials();

  // Pass 1: Render linear HDR scene + 24-bit hardware depth into sceneRt_, preserving
  // primary-pass shadow map updates, shadow caching for mirrors, and frame render stats
  // across Pass 1 and the subsequent fullscreen post-processing passes.
  const bool prevPrimary = renderer.primaryPassTarget;
  renderer.primaryPassTarget = (finalTarget == nullptr);
  renderer.setRenderTarget(sceneRt_);
  renderer.render(scene, camera);

  // Detect whether hardware granted RGBA16F (otherwise Renderer fell back cleanly to RGBA8).
  const bool isHdr = sceneRt_->texture && sceneRt_->texture->gpuInternalFormat != 0u &&
                     sceneRt_->texture->gpuInternalFormat != kGlRgba8;

  // Transform sun world direction into camera view space (upper 3x3 of matrixWorldInverse).
  Vector3 sDir = sunWorldDir;
  if (sDir.lengthSq() > 1e-12) sDir.normalize();
  else sDir.set(0.0, 1.0, 0.0);
  const double sunElev = std::clamp(sDir.y, 0.0, 1.0);
  const double* m = camera.matrixWorldInverse.elements;
  Vector3 sunView(m[0] * sDir.x + m[4] * sDir.y + m[8] * sDir.z,
                  m[1] * sDir.x + m[5] * sDir.y + m[9] * sDir.z,
                  m[2] * sDir.x + m[6] * sDir.y + m[10] * sDir.z);
  if (sunView.lengthSq() > 1e-12) sunView.normalize();
  else sunView.set(0.0, 1.0, 0.0);

  Matrix4 invProj = camera.projectionMatrix;
  invProj.invert();

  const LightingConfig& cfg = renderer.lighting;
  const bool ultra = (cfg.tier == LightingTier::Ultra);

  uSceneColor_->value = sceneRt_->texture;
  uSceneDepth_->value = sceneRt_->depthMap;
  uGiRaw_->value = giRawRt_->texture;
  uGiBlur_->value = giBlurRt_->texture;
  uBloomA_->value = bloomARt_->texture;
  uBloomB_->value = bloomBRt_->texture;
  uInvProj_->value = invProj;
  uProj_->value = camera.projectionMatrix;
  uSunDirView_->value = sunView;
  uSunColorElev_->value = Vector4(sunLinearColor.r * sunIntensity,
                                  sunLinearColor.g * sunIntensity,
                                  sunLinearColor.b * sunIntensity,
                                  sunElev);
  uFullSize_->value = Vector2(static_cast<double>(w), static_cast<double>(h));
  uFullTexel_->value = Vector2(1.0 / static_cast<double>(w), 1.0 / static_cast<double>(h));
  uHalfTexel_->value = Vector2(1.0 / static_cast<double>(giRawRt_->width),
                               1.0 / static_cast<double>(giRawRt_->height));
  uBloomTexel_->value = Vector2(1.0 / static_cast<double>(bloomARt_->width),
                                1.0 / static_cast<double>(bloomARt_->height));
  uNearFar_->value = Vector2(std::max(camera.near, 0.01), std::max(camera.far, camera.near + 1.0));
  uGiParams_->value = Vector4(static_cast<double>(std::clamp(cfg.aoStrength, 0.0f, 2.0f)),
                              static_cast<double>(std::clamp(cfg.giStrength, 0.0f, 2.0f)),
                              static_cast<double>(std::clamp(cfg.contactShadows, 0.0f, 1.0f)),
                              isHdr ? 1.0 : 0.0);
  uBloomParams_->value = Vector4(isHdr ? 1.12 : 0.88, 0.45, 0.0, 0.0);

  const double bloomGain = static_cast<double>(std::clamp(cfg.bloomStrength, 0.0f, 1.0f)) *
                           (isHdr ? (ultra ? 1.15 : 0.92) : 0.45);
  const double exposure = renderer.toneMapping ? renderer.toneMappingExposure : 0.0;
  uCompParams_->value = Vector4(exposure, bloomGain, finalTarget == nullptr ? 1.0 : 0.0, isHdr ? 1.0 : 0.0);

  // Pass 2: Half-resolution GTAO + SSGI multi-bounce + screen-space contact shadows.
  renderer.renderFullscreen(ultra ? matGiUltra_ : matGiHigh_, giRawRt_);

  // Pass 3: Depth-aware bilateral edge-preserving denoise.
  renderer.renderFullscreen(matBlur_, giBlurRt_);

  // Pass 4: Quarter-resolution physical highlight & headlight bloom (separable H + V).
  if (bloomGain > 0.001) {
    renderer.renderFullscreen(matBloomH_, bloomARt_);
    renderer.renderFullscreen(matBloomV_, bloomBRt_);
  }

  // Pass 5: Composite onto final destination (screen or caller's RenderTarget) + ACES Filmic + sRGB.
  renderer.renderFullscreen(ultra ? matCompFxaa_ : matCompPlain_, finalTarget);

  renderer.primaryPassTarget = prevPrimary;
  renderer.setRenderTarget(finalTarget);
}

void LightingGiPipeline::dispose() {
  if (sceneRt_) {
    sceneRt_->dispose();
    sceneRt_.reset();
  }
  if (giRawRt_) {
    giRawRt_->dispose();
    giRawRt_.reset();
  }
  if (giBlurRt_) {
    giBlurRt_->dispose();
    giBlurRt_.reset();
  }
  if (bloomARt_) {
    bloomARt_->dispose();
    bloomARt_.reset();
  }
  if (bloomBRt_) {
    bloomBRt_->dispose();
    bloomBRt_.reset();
  }
  matGiHigh_.reset();
  matGiUltra_.reset();
  matBlur_.reset();
  matBloomH_.reset();
  matBloomV_.reset();
  matCompPlain_.reset();
  matCompFxaa_.reset();
  curW_ = 0;
  curH_ = 0;
}

}  // namespace fs
