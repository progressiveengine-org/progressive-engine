// SPDX-License-Identifier: AGPL-3.0-only
// QuasiRay++ Pass 1: Multi-bounce irradiance update on mesh-bound barycentric surfels.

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

struct Surfel {
  pos: vec4<f32>,
  normal: vec4<f32>,
  irradiance: vec4<f32>,
  bary: vec4<f32>,
  instanceId: u32,
  triId: u32,
  materialId: u32,
  pad: u32,
};

@group(0) @binding(0) var<uniform> params: RenderParams;
@group(0) @binding(1) var<storage, read> bvhNodes: array<BvhNode>;
@group(0) @binding(2) var<storage, read> instances: array<TlasInstance>;
@group(0) @binding(3) var<storage, read> triangles: array<Triangle>;
@group(0) @binding(4) var<storage, read> materials: array<Material>;
@group(0) @binding(5) var<storage, read_write> surfels: array<Surfel>;
@group(0) @binding(6) var hdriTex: texture_2d<f32>;

const PI: f32 = 3.14159265359;
const NO_OVERRIDE: u32 = 0xFFFFFFFFu;

fn pcgHash(v: u32) -> u32 {
  var state = v * 747796405u + 2891336453u;
  let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
  return (word >> 22u) ^ word;
}

fn rand01(seed: ptr<function, u32>) -> f32 {
  *seed = pcgHash(*seed);
  return f32(*seed & 0x00FFFFFFu) * (1.0 / 16777216.0);
}

fn sampleHdri(dir: vec3<f32>) -> vec3<f32> {
  let d = normalize(dir);
  let u = fract(atan2(d.z, d.x) / (2.0 * PI) + 0.5);
  let v = clamp(acos(clamp(d.y, -1.0, 1.0)) / PI, 0.0, 0.9999);
  let dim = textureDimensions(hdriTex);
  let fx = u * f32(dim.x) - 0.5;
  let fy = v * f32(dim.y) - 0.5;
  let x0 = i32(floor(fx));
  let y0 = clamp(i32(floor(fy)), 0, i32(dim.y) - 1);
  let x1 = (x0 + 1 + i32(dim.x)) % i32(dim.x);
  let y1 = min(y0 + 1, i32(dim.y) - 1);
  let wx0 = (x0 + i32(dim.x)) % i32(dim.x);
  let tx = fract(fx);
  let ty = fract(fy);
  let c00 = textureLoad(hdriTex, vec2<i32>(wx0, y0), 0).rgb;
  let c10 = textureLoad(hdriTex, vec2<i32>(x1, y0), 0).rgb;
  let c01 = textureLoad(hdriTex, vec2<i32>(wx0, y1), 0).rgb;
  let c11 = textureLoad(hdriTex, vec2<i32>(x1, y1), 0).rgb;
  let c0 = mix(c00, c10, tx);
  let c1 = mix(c01, c11, tx);
  return min(mix(c0, c1, ty) * params.sunColor.w, vec3<f32>(12.0));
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

struct HitInfo {
  hit: bool,
  t: f32,
  pos: vec3<f32>,
  normal: vec3<f32>,
  matId: u32,
};

fn traceSceneOpaque(origin: vec3<f32>, dir: vec3<f32>, tMin: f32, tMax: f32) -> HitInfo {
  var best: HitInfo;
  best.hit = false;
  best.t = tMax;
  best.matId = 0u;

  let invD = safeInv(dir);
  var tlasStack: array<u32, 32>;
  var tlasSp: i32 = 0;
  tlasStack[0] = 0u;
  tlasSp = 1;

  var bestInst: u32 = 0u;
  var bestTri: u32 = 0u;
  var bestU: f32 = 0.0;
  var bestV: f32 = 0.0;

  while (tlasSp > 0) {
    tlasSp -= 1;
    let node = bvhNodes[tlasStack[tlasSp]];
    if (!hitAabb(node, origin, invD, tMin, best.t)) { continue; }
    if (node.count > 0u) {
      for (var k: u32 = 0u; k < node.count; k += 1u) {
        let instIdx = node.leftOrFirst + k;
        let inst = instances[instIdx];
        if ((inst.flags & 2u) != 0u) { continue; } // Glass is transparent for diffuse surfel GI
        let lo = (inst.invModel * vec4<f32>(origin, 1.0)).xyz;
        let ld = (inst.invModel * vec4<f32>(dir, 0.0)).xyz;
        let lInvD = safeInv(ld);
        var bStack: array<u32, 32>;
        var bSp: i32 = 1;
        bStack[0] = inst.blasNodeOffset;
        while (bSp > 0) {
          bSp -= 1;
          let bn = bvhNodes[bStack[bSp]];
          if (!hitAabb(bn, lo, lInvD, tMin, best.t)) { continue; }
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
              if (t >= tMin && t < best.t) {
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
    let wn = normalize((transpose(inst.invModel) * vec4<f32>(ln, 0.0)).xyz);
    best.pos = origin + dir * best.t;
    best.normal = select(wn, -wn, dot(wn, dir) > 0.0);
    best.matId = select(tri.materialId, inst.materialOverride, inst.materialOverride != NO_OVERRIDE);
  }
  return best;
}

fn cosineHemisphere(n: vec3<f32>, u1: f32, u2: f32) -> vec3<f32> {
  let r = sqrt(u1);
  let phi = 2.0 * PI * u2;
  let x = r * cos(phi);
  let y = r * sin(phi);
  let z = sqrt(max(0.0, 1.0 - u1));
  let up = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(n.y) < 0.95);
  let t = normalize(cross(up, n));
  let b = cross(n, t);
  return normalize(t * x + b * y + n * z);
}

fn lookupSurfelIrradiance(pos: vec3<f32>, n: vec3<f32>, count: u32) -> vec3<f32> {
  var sum = vec3<f32>(0.0);
  var wSum: f32 = 0.0;
  let stride = max(1u, count / 128u);
  for (var i: u32 = 0u; i < count; i += stride) {
    let sf = surfels[i];
    let d = pos - sf.pos.xyz;
    let r = sf.pos.w * 2.4;
    let dist2 = dot(d, d);
    if (dist2 < r * r) {
      let nd = max(0.0, dot(n, sf.normal.xyz));
      if (nd > 0.25) {
        let w = (1.0 - sqrt(dist2) / r) * nd;
        sum += sf.irradiance.rgb * w;
        wSum += w;
      }
    }
  }
  return select(vec3<f32>(0.0), sum / max(wSum, 1e-4), wSum > 1e-4);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
  let idx = gid.x;
  let numSurfels = params.counts.x;
  if (idx >= numSurfels) { return; }

  var sf = surfels[idx];
  let p = sf.pos.xyz;
  let n = normalize(sf.normal.xyz);
  var seed = pcgHash(idx * 1973u + params.dims.z * 9277u + 1337u);

  let sunDir = normalize(params.sunDir.xyz);
  var accum = vec3<f32>(0.0);
  let kRays: u32 = 6u;

  for (var r: u32 = 0u; r < kRays; r += 1u) {
    let rd = cosineHemisphere(n, rand01(&seed), rand01(&seed));
    let hit = traceSceneOpaque(p + n * 0.0025, rd, 0.001, 25.0);
    if (!hit.hit) {
      accum += sampleHdri(rd);
    } else {
      let mat = materials[hit.matId];
      var rad = mat.emissive.rgb * mat.emissive.a;
      let ndl = max(0.0, dot(hit.normal, sunDir));
      if (ndl > 0.0) {
        let sh = traceSceneOpaque(hit.pos + hit.normal * 0.002, sunDir, 0.001, 25.0);
        if (!sh.hit) {
          rad += mat.albedo.rgb * params.sunColor.rgb * ndl * (1.0 / PI);
        }
      }
      // Second-bounce feedback from cached surfel irradiance
      let prevIrr = lookupSurfelIrradiance(hit.pos, hit.normal, numSurfels);
      rad += mat.albedo.rgb * prevIrr * (0.78 / PI);
      accum += rad;
    }
  }

  let newIrr = (accum / f32(kRays)) * PI;
  let prevWeight = sf.normal.w;
  let alpha = 1.0 / min(prevWeight + 1.0, 12.0);
  let blended = mix(sf.irradiance.rgb, newIrr, alpha);

  sf.irradiance = vec4<f32>(blended, 0.0);
  sf.normal.w = min(prevWeight + 1.0, 12.0);
  surfels[idx] = sf;
}
