// SPDX-License-Identifier: AGPL-3.0-only
// QuasiRay++ Pass 4: Irradiance-Demodulated 15-Tap 3D Euclidean RGB Dipole Separable SSS
// (adapted from jordan-gibbs/QuasiRay sssBlur.wgsl with thin-wall normal guard) + ACES Filmic Tonemap.

struct RenderParams {
  camPos: vec4<f32>,
  camForward: vec4<f32>,
  camRight: vec4<f32>,
  camUp: vec4<f32>,
  sunDir: vec4<f32>,
  sunColor: vec4<f32>,
  fluidMin: vec4<f32>,
  fluidMax: vec4<f32>,
  fluidAbsorption: vec4<f32>,
  fluidScatterColor: vec4<f32>,
  causticBounds: vec4<f32>,
  causticYAndMeta: vec4<f32>,
  dims: vec4<u32>,
  counts: vec4<u32>,
  glassBoundsMin: vec4<f32>,
  glassBoundsMax: vec4<f32>,
};

struct GBufferPixel {
  specAndDirect: vec4<f32>,
  diffuseIrradiance: vec4<f32>,
  albedoSss: vec4<f32>,
  normalDepth: vec4<f32>,
};

@group(0) @binding(0) var<uniform> params: RenderParams;
@group(0) @binding(1) var<storage, read> gbuffer: array<GBufferPixel>;
@group(0) @binding(2) var<storage, read_write> sssTemp: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read_write> outputRgba: array<u32>;

fn reconstructWorldPos(px: i32, py: i32, depth: f32) -> vec3<f32> {
  let w = f32(params.dims.x);
  let h = f32(params.dims.y);
  let ndcX = ((f32(px) + 0.5) / w) * 2.0 - 1.0;
  let ndcY = 1.0 - ((f32(py) + 0.5) / h) * 2.0;
  let tanHalfFov = tan(params.camPos.w * 0.5);
  let aspect = params.camForward.w;
  let rd = normalize(
    params.camForward.xyz +
    params.camRight.xyz * (ndcX * aspect * tanHalfFov) +
    params.camUp.xyz * (ndcY * tanHalfFov)
  );
  return params.camPos.xyz + rd * depth;
}

// 15-tap separable RGB dipole SSS kernel (7 taps on each side + center)
fn sssBlur1D(px: i32, py: i32, dirX: i32, dirY: i32, fromTemp: bool) -> vec3<f32> {
  let w = i32(params.dims.x);
  let h = i32(params.dims.y);
  let idx = u32(py * w + px);
  let center = gbuffer[idx];
  let centerIrr = select(center.diffuseIrradiance.rgb, sssTemp[idx].rgb, fromTemp);
  let sssStr = center.albedoSss.a;
  let baseRadius = center.diffuseIrradiance.a * params.causticYAndMeta.w;
  if (sssStr <= 0.01 || baseRadius <= 0.0005) {
    return centerIrr;
  }

  let centerDepth = center.normalDepth.w;
  let centerPos = reconstructWorldPos(px, py, centerDepth);
  let centerNorm = center.normalDepth.xyz;

  // Per-channel dipole falloff (red scatters deepest, blue shallowest — iconic skin & fruit glow)
  let radRgb = max(vec3<f32>(baseRadius, baseRadius * 0.48, baseRadius * 0.22), vec3<f32>(0.001));
  let invRad = vec3<f32>(1.0) / radRgb;

  // Compute screen-space step stride proportional to world SSS radius / pixel depth
  let pixelWorldSize = (2.0 * centerDepth * tan(params.camPos.w * 0.5)) / f32(h);
  let stepPx = clamp(i32(ceil((baseRadius * 0.45) / max(pixelWorldSize, 1e-5))), 1, 6);

  var accum = centerIrr;
  var wSum = vec3<f32>(1.0);

  for (var t: i32 = -7; t <= 7; t += 1) {
    if (t == 0) { continue; }
    let sx = clamp(px + dirX * t * stepPx, 0, w - 1);
    let sy = clamp(py + dirY * t * stepPx, 0, h - 1);
    let sIdx = u32(sy * w + sx);
    let tap = gbuffer[sIdx];
    if (tap.albedoSss.a <= 0.01) { continue; }

    let tapPos = reconstructWorldPos(sx, sy, tap.normalDepth.w);
    let dist3d = length(tapPos - centerPos);
    // Thin-wall normal guard (prevents cross-bleed across sharp creases / ears / fingers)
    let normalGuard = smoothstep(0.05, 0.45, dot(centerNorm, tap.normalDepth.xyz));
    let dipoleW = exp(-dist3d * invRad) * normalGuard;
    let tapIrr = select(tap.diffuseIrradiance.rgb, sssTemp[sIdx].rgb, fromTemp);
    accum += tapIrr * dipoleW;
    wSum += dipoleW;
  }

  let blurred = accum / max(wSum, vec3<f32>(1e-5));
  return mix(centerIrr, blurred, sssStr);
}

fn acesFilm(x: vec3<f32>) -> vec3<f32> {
  let a: f32 = 2.51;
  let b: f32 = 0.03;
  let c: f32 = 2.43;
  let d: f32 = 0.59;
  let e: f32 = 0.14;
  return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

fn linearToSrgb(c: vec3<f32>) -> vec3<f32> {
  let lo = c * 12.92;
  let hi = 1.055 * pow(max(c, vec3<f32>(0.0)), vec3<f32>(1.0 / 2.4)) - 0.055;
  return select(hi, lo, c <= vec3<f32>(0.0031308));
}

@compute @workgroup_size(8, 8)
fn sssHorizontal(@builtin(global_invocation_id) gid: vec3<u32>) {
  if (gid.x >= params.dims.x || gid.y >= params.dims.y) { return; }
  let irrH = sssBlur1D(i32(gid.x), i32(gid.y), 1, 0, false);
  sssTemp[gid.y * params.dims.x + gid.x] = vec4<f32>(irrH, 1.0);
}

@compute @workgroup_size(8, 8)
fn sssVerticalTonemap(@builtin(global_invocation_id) gid: vec3<u32>) {
  if (gid.x >= params.dims.x || gid.y >= params.dims.y) { return; }
  let idx = gid.y * params.dims.x + gid.x;
  let px = gbuffer[idx];

  let blurredIrr = sssBlur1D(i32(gid.x), i32(gid.y), 0, 1, true);
  // Remultiply crisp surface albedo onto blurred irradiance + recombine specular/dielectric radiance
  var linearCol = px.specAndDirect.rgb + blurredIrr * px.albedoSss.rgb;

  // Exposure + ACES Filmic tone mapping + exact sRGB encoding
  linearCol *= params.causticYAndMeta.z;
  let mapped = acesFilm(max(linearCol, vec3<f32>(0.0)));
  let srgb = clamp(linearToSrgb(mapped), vec3<f32>(0.0), vec3<f32>(1.0));

  let r = u32(srgb.r * 255.0 + 0.5);
  let g = u32(srgb.g * 255.0 + 0.5);
  let b = u32(srgb.b * 255.0 + 0.5);
  outputRgba[idx] = (r & 0xFFu) | ((g & 0xFFu) << 8u) | ((b & 0xFFu) << 16u) | (0xFFu << 24u);
}
