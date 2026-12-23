// SPDX-License-Identifier: AGPL-3.0-only
// QuasiRay++ Pass 2: Refractive Glass + Live 3D Fluid Photon Caustic Map Splat & Filter.
// Implements QuasiRay's nested dielectric refraction + Beer-Lambert absorption on photons
// projected through the glass vessel and live 3D pe_fluids density field onto the countertop.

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

struct BvhNode {
  bminX: f32, bminY: f32, bminZ: f32, leftOrFirst: u32,
  bmaxX: f32, bmaxY: f32, bmaxZ: f32, count: u32,
};

struct TlasInstance {
  model: mat4x4<f32>,
  invModel: mat4x4<f32>,
  bmin: vec4<f32>,
  bmax: vec4<f32>,
  blasNodeOffset: u32,
  blasTriOffset: u32,
  materialOverride: u32,
  flags: u32,
};

struct Triangle {
  v0: vec4<f32>,
  v1: vec4<f32>,
  v2: vec4<f32>,
  n0: vec4<f32>,
  n1: vec4<f32>,
  n2: vec4<f32>,
  materialId: u32,
  meshId: u32,
  localTriId: u32,
  flags: u32,
};

struct Material {
  albedo: vec4<f32>,
  emissive: vec4<f32>,
  pbr: vec4<f32>,
  absorption: vec4<f32>,
  sssRadius: vec4<f32>,
  albedoTex: u32,
  normalTex: u32,
  roughTex: u32,
  flags: u32,
};

@group(0) @binding(0) var<uniform> params: RenderParams;
@group(0) @binding(1) var<storage, read> bvhNodes: array<BvhNode>;
@group(0) @binding(2) var<storage, read> instances: array<TlasInstance>;
@group(0) @binding(3) var<storage, read> triangles: array<Triangle>;
@group(0) @binding(4) var<storage, read> materials: array<Material>;
@group(0) @binding(5) var<storage, read> fluidDensity: array<f32>;
@group(0) @binding(6) var<storage, read_write> causticAtomic: array<atomic<u32>>;
@group(0) @binding(7) var<storage, read_write> causticFiltered: array<vec4<f32>>;

const NO_OVERRIDE: u32 = 0xFFFFFFFFu;
const GLASS_IOR: f32 = 1.52;
const GLASS_SIGMA_A: vec3<f32> = vec3<f32>(0.32, 0.08, 0.12);

fn pcgHash(v: u32) -> u32 {
  var state = v * 747796405u + 2891336453u;
  let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
  return (word >> 22u) ^ word;
}

fn rand01(seed: ptr<function, u32>) -> f32 {
  *seed = pcgHash(*seed);
  return f32(*seed & 0x00FFFFFFu) * (1.0 / 16777216.0);
}

fn safeInv(v: vec3<f32>) -> vec3<f32> {
  return vec3<f32>(
    select(1e10, 1.0 / v.x, abs(v.x) > 1e-8),
    select(1e10, 1.0 / v.y, abs(v.y) > 1e-8),
    select(1e10, 1.0 / v.z, abs(v.z) > 1e-8),
  );
}

fn hitAabb(node: BvhNode, o: vec3<f32>, invD: vec3<f32>, tMin: f32, tMax: f32) -> bool {
  let bmin = vec3<f32>(node.bminX, node.bminY, node.bminZ);
  let bmax = vec3<f32>(node.bmaxX, node.bmaxY, node.bmaxZ);
  let t0 = (bmin - o) * invD;
  let t1 = (bmax - o) * invD;
  let tmin3 = min(t0, t1);
  let tmax3 = max(t0, t1);
  let tEnter = max(tMin, max(tmin3.x, max(tmin3.y, tmin3.z)));
  let tExit = min(tMax, min(tmax3.x, min(tmax3.y, tmax3.z)));
  return tExit >= tEnter;
}

fn sampleFluidDensity(wp: vec3<f32>) -> f32 {
  if (params.glassBoundsMax.w < 0.5) { return 0.0; }
  let uvw = (wp - params.fluidMin.xyz) / max(params.fluidMax.xyz - params.fluidMin.xyz, vec3<f32>(1e-4));
  if (any(uvw <= vec3<f32>(0.0)) || any(uvw >= vec3<f32>(1.0))) { return 0.0; }
  let res = params.counts.y;
  let g = uvw * f32(res - 1u);
  let i0 = vec3<u32>(floor(g));
  let i1 = min(i0 + vec3<u32>(1u), vec3<u32>(res - 1u));
  let f = fract(g);
  let strideY = res;
  let strideZ = res * res;
  let d000 = fluidDensity[i0.x + i0.y * strideY + i0.z * strideZ];
  let d100 = fluidDensity[i1.x + i0.y * strideY + i0.z * strideZ];
  let d010 = fluidDensity[i0.x + i1.y * strideY + i0.z * strideZ];
  let d110 = fluidDensity[i1.x + i1.y * strideY + i0.z * strideZ];
  let d001 = fluidDensity[i0.x + i0.y * strideY + i1.z * strideZ];
  let d101 = fluidDensity[i1.x + i0.y * strideY + i1.z * strideZ];
  let d011 = fluidDensity[i0.x + i1.y * strideY + i1.z * strideZ];
  let d111 = fluidDensity[i1.x + i1.y * strideY + i1.z * strideZ];
  let d00 = mix(d000, d100, f.x);
  let d10 = mix(d010, d110, f.x);
  let d01 = mix(d001, d101, f.x);
  let d11 = mix(d011, d111, f.x);
  return mix(mix(d00, d10, f.y), mix(d01, d11, f.y), f.z);
}

fn fluidGradientNormal(wp: vec3<f32>) -> vec3<f32> {
  let eps = (params.fluidMax.x - params.fluidMin.x) / f32(params.counts.y);
  let gx = sampleFluidDensity(wp + vec3<f32>(eps, 0.0, 0.0)) - sampleFluidDensity(wp - vec3<f32>(eps, 0.0, 0.0));
  let gy = sampleFluidDensity(wp + vec3<f32>(0.0, eps, 0.0)) - sampleFluidDensity(wp - vec3<f32>(0.0, eps, 0.0));
  let gz = sampleFluidDensity(wp + vec3<f32>(0.0, 0.0, eps)) - sampleFluidDensity(wp - vec3<f32>(0.0, 0.0, eps));
  let g = vec3<f32>(-gx, -gy, -gz);
  let l = length(g);
  return select(vec3<f32>(0.0, 1.0, 0.0), g / l, l > 1e-6);
}

struct PhotonHit {
  hit: bool,
  isFluid: bool,
  isGlass: bool,
  t: f32,
  pos: vec3<f32>,
  normal: vec3<f32>,
};

fn tracePhoton(origin: vec3<f32>, dir: vec3<f32>, insideFluid: bool) -> PhotonHit {
  var best: PhotonHit;
  best.hit = false;
  best.isFluid = false;
  best.isGlass = false;
  best.t = 10.0;

  let invD = safeInv(dir);
  var tlasStack: array<u32, 32>;
  var tlasSp: i32 = 1;
  tlasStack[0] = 0u;
  var bestInst: u32 = 0u;
  var bestTri: u32 = 0u;
  var bestU: f32 = 0.0;
  var bestV: f32 = 0.0;

  while (tlasSp > 0) {
    tlasSp -= 1;
    let node = bvhNodes[tlasStack[tlasSp]];
    if (!hitAabb(node, origin, invD, 0.0005, best.t)) { continue; }
    if (node.count > 0u) {
      for (var k: u32 = 0u; k < node.count; k += 1u) {
        let instIdx = node.leftOrFirst + k;
        let inst = instances[instIdx];
        let lo = (inst.invModel * vec4<f32>(origin, 1.0)).xyz;
        let ld = (inst.invModel * vec4<f32>(dir, 0.0)).xyz;
        let lInvD = safeInv(ld);
        var bStack: array<u32, 32>;
        var bSp: i32 = 1;
        bStack[0] = inst.blasNodeOffset;
        while (bSp > 0) {
          bSp -= 1;
          let bn = bvhNodes[bStack[bSp]];
          if (!hitAabb(bn, lo, lInvD, 0.0005, best.t)) { continue; }
          if (bn.count > 0u) {
            for (var ti: u32 = 0u; ti < bn.count; ti += 1u) {
              let gTri = bn.leftOrFirst + ti;
              let tri = triangles[gTri];
              let e1 = tri.v1.xyz - tri.v0.xyz;
              let e2 = tri.v2.xyz - tri.v0.xyz;
              let p = cross(ld, e2);
              let det = dot(e1, p);
              if (abs(det) < 1e-8) { continue; }
              let invDet = 1.0 / det;
              let tv = lo - tri.v0.xyz;
              let u = dot(tv, p) * invDet;
              if (u < 0.0 || u > 1.0) { continue; }
              let q = cross(tv, e1);
              let v = dot(ld, q) * invDet;
              if (v < 0.0 || u + v > 1.0) { continue; }
              let t = dot(e2, q) * invDet;
              if (t >= 0.0005 && t < best.t) {
                best.hit = true;
                best.t = t;
                bestInst = instIdx;
                bestTri = gTri;
                bestU = u;
                bestV = v;
              }
            }
          } else if (bSp + 2 <= 32) {
            bStack[bSp] = bn.leftOrFirst;
            bStack[bSp + 1] = bn.leftOrFirst + 1u;
            bSp += 2;
          }
        }
      }
    } else if (tlasSp + 2 <= 32) {
      tlasStack[tlasSp] = node.leftOrFirst;
      tlasStack[tlasSp + 1] = node.leftOrFirst + 1u;
      tlasSp += 2;
    }
  }

  if (best.hit) {
    let inst = instances[bestInst];
    let tri = triangles[bestTri];
    let w = 1.0 - bestU - bestV;
    let ln = normalize(tri.n0.xyz * w + tri.n1.xyz * bestU + tri.n2.xyz * bestV);
    best.pos = origin + dir * best.t;
    best.normal = normalize((transpose(inst.invModel) * vec4<f32>(ln, 0.0)).xyz);
    best.isGlass = (inst.flags & 2u) != 0u;
  }

  // Also test smooth 3D fluid isosurface inside fluidMin..fluidMax
  if (params.glassBoundsMax.w > 0.5) {
    let t0 = (params.fluidMin.xyz - origin) * invD;
    let t1 = (params.fluidMax.xyz - origin) * invD;
    let tEnter = max(0.001, max(min(t0.x, t1.x), max(min(t0.y, t1.y), min(t0.z, t1.z))));
    let tExit = min(best.t, min(max(t0.x, t1.x), min(max(t0.y, t1.y), max(t0.z, t1.z))));
    if (tExit > tEnter) {
      let iso = params.fluidMin.w;
      let stepSize = (params.fluidMax.x - params.fluidMin.x) / 72.0;
      var t = tEnter;
      var prevVal = sampleFluidDensity(origin + dir * t) - iso;
      for (var s: i32 = 0; s < 72; s += 1) {
        let nextT = min(t + stepSize, tExit);
        let curVal = sampleFluidDensity(origin + dir * nextT) - iso;
        let crossed = select((prevVal < 0.0 && curVal >= 0.0), (prevVal > 0.0 && curVal <= 0.0), insideFluid);
        if (crossed) {
          var a = t;
          var b = nextT;
          for (var bi: i32 = 0; bi < 4; bi += 1) {
            let mid = 0.5 * (a + b);
            let mv = sampleFluidDensity(origin + dir * mid) - iso;
            let sameSide = select((mv < 0.0), (mv > 0.0), insideFluid);
            if (sameSide) { a = mid; } else { b = mid; }
          }
          let th = 0.5 * (a + b);
          if (th < best.t) {
            best.hit = true;
            best.isFluid = true;
            best.isGlass = false;
            best.t = th;
            best.pos = origin + dir * th;
            best.normal = fluidGradientNormal(best.pos);
          }
          break;
        }
        t = nextT;
        prevVal = curVal;
        if (t >= tExit) { break; }
      }
    }
  }
  return best;
}

@compute @workgroup_size(64)
fn clearCaustics(@builtin(global_invocation_id) gid: vec3<u32>) {
  let res = params.counts.z;
  let total = res * res;
  if (gid.x >= total) { return; }
  let base = gid.x * 3u;
  atomicStore(&causticAtomic[base + 0u], 0u);
  atomicStore(&causticAtomic[base + 1u], 0u);
  atomicStore(&causticAtomic[base + 2u], 0u);
}

@compute @workgroup_size(64)
fn splatPhotons(@builtin(global_invocation_id) gid: vec3<u32>) {
  let photonCount = u32(params.glassBoundsMin.w);
  if (gid.x >= photonCount) { return; }

  var seed = pcgHash(gid.x * 1664525u + params.dims.z * 1013904223u + 918273u);
  let sunDir = normalize(params.sunDir.xyz);
  let rayDirBase = -sunDir;

  // Construct tight emitter plane perpendicular to sunDir covering glass+fluid bounds.
  let bCenter = 0.5 * (params.glassBoundsMin.xyz + params.glassBoundsMax.xyz);
  let bHalf = 0.5 * (params.glassBoundsMax.xyz - params.glassBoundsMin.xyz);
  let radius = length(bHalf) * 1.15;
  let up = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(sunDir.y) < 0.95);
  let tang = normalize(cross(up, sunDir));
  let bitang = cross(sunDir, tang);

  // Stratified disk sampling over emitter aperture.
  let rx = (rand01(&seed) * 2.0 - 1.0) * radius;
  let ry = (rand01(&seed) * 2.0 - 1.0) * radius;
  var ro = bCenter + sunDir * (radius + 0.35) + tang * rx + bitang * ry;

  // Soft light angular jitter matching sunCosRadius
  let jx = (rand01(&seed) - 0.5) * params.sunDir.w * 0.7;
  let jy = (rand01(&seed) - 0.5) * params.sunDir.w * 0.7;
  var rd = normalize(rayDirBase + tang * jx + bitang * jy);

  let emitterArea = (2.0 * radius) * (2.0 * radius);
  let res = params.counts.z;
  let cellArea = (params.causticBounds.z / f32(res)) * (params.causticBounds.w / f32(res));
  let photonWeight = (emitterArea / max(f32(photonCount), 1.0)) / max(cellArea, 1e-7);

  // Full-spectrum white photons (zero RGB chromatic confetti; Beer-Lambert tints fluid caustics naturally!)
  var flux = params.sunColor.rgb * photonWeight;
  var inGlass = false;
  var inFluid = false;
  var refracted = false;

  for (var bounce: i32 = 0; bounce < 8; bounce += 1) {
    let hit = tracePhoton(ro, rd, inFluid);
    if (!hit.hit) { break; }

    // Apply Beer-Lambert absorption across traveled dielectric medium
    if (inFluid) {
      let turbDamp = 1.0 - params.fluidAbsorption.w * 0.45;
      flux *= exp(-params.fluidAbsorption.rgb * hit.t) * turbDamp;
    } else if (inGlass) {
      flux *= exp(-GLASS_SIGMA_A * hit.t);
    }

    if (!hit.isGlass && !hit.isFluid) {
      // Splat refracted photon onto countertop caustic map if close to countertop Y plane
      if (refracted && abs(hit.pos.y - params.causticYAndMeta.x) < 0.06) {
        let u = (hit.pos.x - params.causticBounds.x) / params.causticBounds.z;
        let v = (hit.pos.z - params.causticBounds.y) / params.causticBounds.w;
        if (u >= 0.0 && u < 1.0 && v >= 0.0 && v < 1.0) {
          let px = min(u32(u * f32(res)), res - 1u);
          let py = min(u32(v * f32(res)), res - 1u);
          let idx = (py * res + px) * 3u;
          // Fixed-point 1024x encoding for atomic RGB accumulation
          let scaled = clamp(flux * 1024.0, vec3<f32>(0.0), vec3<f32>(65535.0));
          atomicAdd(&causticAtomic[idx + 0u], u32(scaled.r));
          atomicAdd(&causticAtomic[idx + 1u], u32(scaled.g));
          atomicAdd(&causticAtomic[idx + 2u], u32(scaled.b));
        }
      }
      break;
    }

    // Dielectric interface refraction (QuasiRay nested Glass/Fluid media stack)
    let frontFace = dot(rd, hit.normal) < 0.0;
    let n = select(-hit.normal, hit.normal, frontFace);
    var n1 = select(1.0, GLASS_IOR, inGlass);
    if (inFluid) { n1 = params.fluidMax.w; }

    var nextGlass = inGlass;
    var nextFluid = inFluid;
    if (hit.isGlass) {
      if (frontFace) {
        nextGlass = true;
        nextFluid = false;
      } else {
        nextGlass = false;
        nextFluid = sampleFluidDensity(hit.pos + rd * 0.0025) > params.fluidMin.w;
      }
    } else {
      nextFluid = frontFace;
    }
    var n2 = select(1.0, GLASS_IOR, nextGlass);
    if (nextFluid) { n2 = params.fluidMax.w; }

    let eta = n1 / n2;
    let cosI = clamp(dot(-rd, n), 0.0, 1.0);
    let k = 1.0 - eta * eta * (1.0 - cosI * cosI);
    if (k < 0.0) {
      // Total internal reflection
      rd = reflect(rd, n);
      ro = hit.pos + n * 0.0008;
    } else {
      let r0 = ((n1 - n2) / (n1 + n2)) * ((n1 - n2) / (n1 + n2));
      let fresnel = r0 + (1.0 - r0) * pow(1.0 - cosI, 5.0);
      flux *= (1.0 - fresnel);
      rd = normalize(eta * rd + (eta * cosI - sqrt(k)) * n);
      ro = hit.pos - n * 0.0008;
      inGlass = nextGlass;
      inFluid = nextFluid;
      refracted = true;
    }
  }
}

@compute @workgroup_size(8, 8)
fn filterCaustics(@builtin(global_invocation_id) gid: vec3<u32>) {
  let res = params.counts.z;
  if (gid.x >= res || gid.y >= res) { return; }

  // 7x7 Gaussian reconstruction kernel for silky noise-free caustic ribbons
  var sum = vec3<f32>(0.0);
  var wSum: f32 = 0.0;
  let sigma2: f32 = 5.2;
  for (var dy: i32 = -3; dy <= 3; dy += 1) {
    let sy = clamp(i32(gid.y) + dy, 0, i32(res) - 1);
    for (var dx: i32 = -3; dx <= 3; dx += 1) {
      let sx = clamp(i32(gid.x) + dx, 0, i32(res) - 1);
      let idx = (u32(sy) * res + u32(sx)) * 3u;
      let r = f32(atomicLoad(&causticAtomic[idx + 0u])) * (1.0 / 1024.0);
      let g = f32(atomicLoad(&causticAtomic[idx + 1u])) * (1.0 / 1024.0);
      let b = f32(atomicLoad(&causticAtomic[idx + 2u])) * (1.0 / 1024.0);
      let w = exp(-f32(dx * dx + dy * dy) / sigma2);
      sum += vec3<f32>(r, g, b) * w;
      wSum += w;
    }
  }
  let filtered = (sum / max(wSum, 1e-5)) * params.causticYAndMeta.y;
  causticFiltered[gid.y * res + gid.x] = vec4<f32>(min(filtered, vec3<f32>(16.0)), 1.0);
}
