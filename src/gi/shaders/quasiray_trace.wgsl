// SPDX-License-Identifier: AGPL-3.0-only
// QuasiRay++ Pass 3: Two-level TLAS/BLAS Hybrid Ray Tracer with:
//   - QuasiRay 3-layer nested dielectric stack (Air <-> Glass <-> Live 3D Fluid) + Beer-Lambert
//   - Volumetric turbidity & forward/back subsurface scattering for blood, honey, and mucus
//   - Poly Haven PBR texture array sampling + normal mapping + GGX specular + glossy bounce
//   - Mesh-bound barycentric surfel GI cache lookup
//   - Countertop photon caustic map projection
//   - Irradiance demodulation for Pass 4 QuasiRay 3D dipole separable SSS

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

struct GBufferPixel {
  specAndDirect: vec4<f32>,     // rgb = specular + transmission + emissive, a = matType
  diffuseIrradiance: vec4<f32>, // rgb = demodulated diffuse irradiance, a = sssRadius
  albedoSss: vec4<f32>,         // rgb = linear albedo, a = sssStrength
  normalDepth: vec4<f32>,       // xyz = world normal, w = linear depth
};

@group(0) @binding(0) var<uniform> params: RenderParams;
@group(0) @binding(1) var<storage, read> bvhNodes: array<BvhNode>;
@group(0) @binding(2) var<storage, read> instances: array<TlasInstance>;
@group(0) @binding(3) var<storage, read> triangles: array<Triangle>;
@group(0) @binding(4) var<storage, read> materials: array<Material>;
@group(0) @binding(5) var<storage, read> surfels: array<Surfel>;
@group(0) @binding(6) var<storage, read> fluidDensity: array<f32>;
@group(0) @binding(7) var<storage, read> causticFiltered: array<vec4<f32>>;
@group(0) @binding(8) var<storage, read_write> gbuffer: array<GBufferPixel>;

@group(1) @binding(0) var hdriTex: texture_2d<f32>;
@group(1) @binding(1) var texAtlas: texture_2d_array<f32>;
@group(1) @binding(2) var texSampler: sampler;

const PI: f32 = 3.14159265359;
const NO_TEX: u32 = 0xFFFFFFFFu;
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

fn srgbToLinear(c: vec3<f32>) -> vec3<f32> {
  return pow(max(c, vec3<f32>(0.0)), vec3<f32>(2.2));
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
  return min(mix(mix(c00, c10, tx), mix(c01, c11, tx), ty) * params.sunColor.w, vec3<f32>(18.0));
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
  let sy = res;
  let sz = res * res;
  let d000 = fluidDensity[i0.x + i0.y * sy + i0.z * sz];
  let d100 = fluidDensity[i1.x + i0.y * sy + i0.z * sz];
  let d010 = fluidDensity[i0.x + i1.y * sy + i0.z * sz];
  let d110 = fluidDensity[i1.x + i1.y * sy + i0.z * sz];
  let d001 = fluidDensity[i0.x + i0.y * sy + i1.z * sz];
  let d101 = fluidDensity[i1.x + i0.y * sy + i1.z * sz];
  let d011 = fluidDensity[i0.x + i1.y * sy + i1.z * sz];
  let d111 = fluidDensity[i1.x + i1.y * sy + i1.z * sz];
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

struct Hit {
  hit: bool,
  isFluid: bool,
  isGlass: bool,
  t: f32,
  pos: vec3<f32>,
  localPos: vec3<f32>,
  normal: vec3<f32>,
  uv: vec2<f32>,
  matId: u32,
};

fn traceAll(origin: vec3<f32>, dir: vec3<f32>, tMin: f32, tMax: f32, allowFluid: bool, insideFluid: bool) -> Hit {
  var best: Hit;
  best.hit = false;
  best.isFluid = false;
  best.isGlass = false;
  best.t = tMax;
  best.matId = 0u;
  best.uv = vec2<f32>(0.0);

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
    if (!hitAabb(node, origin, invD, tMin, best.t)) { continue; }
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
    best.pos = origin + dir * best.t;
    best.localPos = (inst.invModel * vec4<f32>(best.pos, 1.0)).xyz;
    best.normal = normalize((transpose(inst.invModel) * vec4<f32>(ln, 0.0)).xyz);
    let uv0 = vec2<f32>(tri.v0.w, tri.v1.w);
    let uv1 = vec2<f32>(tri.v2.w, tri.n0.w);
    let uv2 = vec2<f32>(tri.n1.w, tri.n2.w);
    best.uv = uv0 * w + uv1 * bestU + uv2 * bestV;
    best.matId = select(tri.materialId, inst.materialOverride, inst.materialOverride != NO_OVERRIDE);
    best.isGlass = (inst.flags & 2u) != 0u;
  }

  // Ray-march live 3D pe_fluids isosurface with fast empty-space skipping when outside solid glass wall
  if (allowFluid && params.glassBoundsMax.w > 0.5) {
    let t0 = (params.fluidMin.xyz - origin) * invD;
    let t1 = (params.fluidMax.xyz - origin) * invD;
    let tEnter = max(tMin, max(min(t0.x, t1.x), max(min(t0.y, t1.y), min(t0.z, t1.z))));
    let tExit = min(best.t, min(max(t0.x, t1.x), min(max(t0.y, t1.y), max(t0.z, t1.z))));
    if (tExit > tEnter) {
      let iso = params.fluidMin.w;
      let baseStep = (params.fluidMax.x - params.fluidMin.x) / 68.0;
      var t = tEnter;
      var prevVal = sampleFluidDensity(origin + dir * t) - iso;
      for (var s: i32 = 0; s < 68; s += 1) {
        let stepSize = select(baseStep, baseStep * 2.2, (!insideFluid && prevVal < -iso * 0.85));
        let nextT = min(t + stepSize, tExit);
        let curVal = sampleFluidDensity(origin + dir * nextT) - iso;
        let crossed = select((prevVal < 0.0 && curVal >= 0.0), (prevVal > 0.0 && curVal <= 0.0), insideFluid);
        if (crossed) {
          var a = t;
          var b = nextT;
          for (var bi: i32 = 0; bi < 5; bi += 1) {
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

fn traceShadowTransmission(origin: vec3<f32>, dir: vec3<f32>) -> vec3<f32> {
  // Returns RGB shadow transmission: (0,0,0) if blocked by opaque geometry,
  // Beer-Lambert colored transmission if passing through glass/fluid, (1,1,1) if clear.
  var ro = origin;
  var trans = vec3<f32>(1.0);
  for (var step: i32 = 0; step < 4; step += 1) {
    let h = traceAll(ro, dir, 0.001, 20.0, true, false);
    if (!h.hit) { return trans; }
    if (!h.isGlass && !h.isFluid) { return vec3<f32>(0.0); }
    if (h.isGlass) {
      trans *= vec3<f32>(0.90, 0.94, 0.93);
    } else {
      let approxThick = 0.045;
      let turb = 1.0 - params.fluidAbsorption.w * 0.55;
      trans *= exp(-params.fluidAbsorption.rgb * approxThick) * turb;
    }
    ro = h.pos + dir * 0.0025;
  }
  return trans;
}

fn sampleCausticMap(wp: vec3<f32>, n: vec3<f32>) -> vec3<f32> {
  if (abs(wp.y - params.causticYAndMeta.x) > 0.05 || n.y < 0.45) { return vec3<f32>(0.0); }
  let u = (wp.x - params.causticBounds.x) / params.causticBounds.z;
  let v = (wp.z - params.causticBounds.y) / params.causticBounds.w;
  if (u <= 0.0 || u >= 1.0 || v <= 0.0 || v >= 1.0) { return vec3<f32>(0.0); }
  let res = params.counts.z;
  let fx = u * f32(res) - 0.5;
  let fy = v * f32(res) - 0.5;
  let x0 = clamp(i32(floor(fx)), 0, i32(res) - 1);
  let y0 = clamp(i32(floor(fy)), 0, i32(res) - 1);
  let x1 = min(x0 + 1, i32(res) - 1);
  let y1 = min(y0 + 1, i32(res) - 1);
  let tx = fract(fx);
  let ty = fract(fy);
  let c00 = causticFiltered[u32(y0) * res + u32(x0)].rgb;
  let c10 = causticFiltered[u32(y0) * res + u32(x1)].rgb;
  let c01 = causticFiltered[u32(y1) * res + u32(x0)].rgb;
  let c11 = causticFiltered[u32(y1) * res + u32(x1)].rgb;
  return mix(mix(c00, c10, tx), mix(c01, c11, tx), ty);
}

fn querySurfelGi(wp: vec3<f32>, n: vec3<f32>, seed: ptr<function, u32>) -> vec3<f32> {
  let count = params.counts.x;
  if (count == 0u) { return sampleHdri(n) * 0.65; }
  var sum = vec3<f32>(0.0);
  var wSum: f32 = 0.0;
  // Deterministic stride guarantees zero salt-and-pepper speckle noise across smooth ceramics!
  let stride = max(1u, count / 160u);
  for (var i: u32 = 0u; i < count; i += stride) {
    let sf = surfels[i];
    let d = wp - sf.pos.xyz;
    let r = sf.pos.w * 3.5;
    let d2 = dot(d, d);
    if (d2 < r * r) {
      let nd = max(0.0, dot(n, sf.normal.xyz));
      if (nd > 0.12) {
        let falloff = 1.0 - sqrt(d2) / r;
        let w = falloff * falloff * nd;
        sum += sf.irradiance.rgb * w;
        wSum += w;
      }
    }
  }
  let fallback = sampleHdri(n) * 0.58;
  return select(fallback, mix(fallback, sum / max(wSum, 1e-4), clamp(wSum * 1.5, 0.0, 1.0)), wSum > 1e-4);
}

fn ggxD(ndh: f32, rough: f32) -> f32 {
  let a = max(rough * rough, 0.002);
  let a2 = a * a;
  let d = ndh * ndh * (a2 - 1.0) + 1.0;
  return a2 / max(PI * d * d, 1e-6);
}

fn schlickF(cosTheta: f32, f0: vec3<f32>) -> vec3<f32> {
  return f0 + (vec3<f32>(1.0) - f0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

fn smithG(ndv: f32, ndl: f32, rough: f32) -> f32 {
  let r = rough + 1.0;
  let k = (r * r) * 0.125;
  let gv = ndv / max(ndv * (1.0 - k) + k, 1e-5);
  let gl = ndl / max(ndl * (1.0 - k) + k, 1e-5);
  return gv * gl;
}

struct ShadeResult {
  specAndEmissive: vec3<f32>,
  diffuseIrradiance: vec3<f32>,
  albedo: vec3<f32>,
  sssStrength: f32,
  sssRadius: f32,
  normal: vec3<f32>,
};

fn hash31(p: vec3<f32>) -> f32 {
  var q = fract(p * 0.1031);
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}

fn valueNoise3(p: vec3<f32>) -> f32 {
  let i = floor(p);
  let f = fract(p);
  let u = f * f * (3.0 - 2.0 * f);
  let n000 = hash31(i + vec3<f32>(0.0, 0.0, 0.0));
  let n100 = hash31(i + vec3<f32>(1.0, 0.0, 0.0));
  let n010 = hash31(i + vec3<f32>(0.0, 1.0, 0.0));
  let n110 = hash31(i + vec3<f32>(1.0, 1.0, 0.0));
  let n001 = hash31(i + vec3<f32>(0.0, 0.0, 1.0));
  let n101 = hash31(i + vec3<f32>(1.0, 0.0, 1.0));
  let n011 = hash31(i + vec3<f32>(0.0, 1.0, 1.0));
  let n111 = hash31(i + vec3<f32>(1.0, 1.0, 1.0));
  let nx00 = mix(n000, n100, u.x);
  let nx10 = mix(n010, n110, u.x);
  let nx01 = mix(n001, n101, u.x);
  let nx11 = mix(n011, n111, u.x);
  return mix(mix(nx00, nx10, u.y), mix(nx01, nx11, u.y), u.z);
}

fn osteoHeight(lp: vec3<f32>) -> f32 {
  // Longitudinal Haversian / osteon striations + fine periosteal micro-porosity
  let grain = valueNoise3(vec3<f32>(lp.x * 165.0, lp.y * 30.0, lp.z * 165.0));
  let pore1 = pow(valueNoise3(lp * 280.0), 4.0);
  let pore2 = pow(valueNoise3(lp * 540.0), 5.0);
  var h = grain * 0.45 - pore1 * 0.85 - pore2 * 0.65;
  // Cranial vault serrated sutures (sagittal, coronal, lambdoid) on upper skull (lp.y > 0.64)
  if (lp.y > 0.635 && abs(lp.x) < 0.085 && lp.z > -0.11 && lp.z < 0.11) {
    let zigS = 0.0026 * sin(lp.z * 230.0) + 0.0014 * sin(lp.z * 590.0);
    let dSag = abs(lp.x - zigS);
    let sagMask = select(0.0, smoothstep(0.0020, 0.0002, dSag), (lp.z < 0.025 && lp.y > 0.68));
    let zigC = 0.0028 * sin(lp.x * 240.0) + 0.0014 * sin(lp.x * 610.0);
    let dCor = abs((lp.z - 0.020 + abs(lp.x) * 0.18) - zigC);
    let corMask = select(0.0, smoothstep(0.0020, 0.0002, dCor), (lp.y > 0.655));
    let zigL = 0.0028 * sin(lp.x * 230.0) + 0.0015 * sin(lp.y * 520.0);
    let dLam = abs((lp.z + 0.056 + abs(lp.x) * 0.35 - (lp.y - 0.68) * 0.55) - zigL);
    let lamMask = select(0.0, smoothstep(0.0022, 0.0002, dLam), (lp.z < -0.025 && lp.y > 0.64));
    let suture = max(sagMask, max(corMask, lamMask));
    h -= suture * 2.2;
  }
  return h;
}

fn shadeOpaqueHit(hit: Hit, viewDir: vec3<f32>, seed: ptr<function, u32>, doGlossyBounce: bool) -> ShadeResult {
  var res: ShadeResult;
  let mat = materials[hit.matId];
  var n = select(hit.normal, -hit.normal, dot(hit.normal, viewDir) < 0.0);

  // UV tiling flags for countertop wood & ceramic backsplash
  var uv = hit.uv;
  if ((mat.flags & 2u) != 0u) { uv *= 2.5; }
  if ((mat.flags & 4u) != 0u) { uv *= 4.0; }

  var albedo = mat.albedo.rgb;
  if (mat.albedoTex != NO_TEX) {
    let texCol = textureSampleLevel(texAtlas, texSampler, uv, i32(mat.albedoTex), 0.0).rgb;
    albedo *= srgbToLinear(texCol);
  }

  var rough = mat.pbr.x;
  var metal = mat.pbr.y;
  if (mat.roughTex != NO_TEX) {
    let rSample = textureSampleLevel(texAtlas, texSampler, uv, i32(mat.roughTex), 0.0);
    if ((mat.flags & 1u) != 0u) {
      // glTF ARM packed: R=AO, G=Roughness, B=Metallic
      rough = clamp(rSample.g * mat.pbr.x, 0.05, 0.98);
      metal = clamp(rSample.b * mat.pbr.y, 0.0, 1.0);
    } else {
      rough = clamp(rSample.r * mat.pbr.x, 0.05, 0.98);
    }
  }

  // Perturb normal slightly using tangent-space normal map when available
  if (mat.normalTex != NO_TEX) {
    let nmap = textureSampleLevel(texAtlas, texSampler, uv, i32(mat.normalTex), 0.0).xyz * 2.0 - vec3<f32>(1.0);
    let up = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(n.y) < 0.95);
    let t = normalize(cross(up, n));
    let b = cross(n, t);
    n = normalize(t * (nmap.x * 0.65) + b * (nmap.y * 0.65) + n * max(nmap.z, 0.25));
  }

  // Opt-in Photorealistic Procedural Osteology Surface Micro-Relief (mat.flags & 8u):
  // Haversian osteon striations, periosteal micro-porosity, warm mineral mottling & serrated cranial sutures!
  if ((mat.flags & 8u) != 0u) {
    let lp = hit.localPos;
    let m1 = valueNoise3(lp * 16.0);
    let m2 = valueNoise3(lp * 48.0 + vec3<f32>(11.3, 7.1, 3.7));
    let mottle = m1 * 0.65 + m2 * 0.35;
    let warmBone = vec3<f32>(0.76, 0.66, 0.51);
    let ivoryBone = vec3<f32>(0.93, 0.89, 0.80);
    albedo = mix(warmBone, ivoryBone, clamp(0.20 + mottle * 0.78, 0.0, 1.0));

    let h0 = osteoHeight(lp);
    let eps = 0.00075;
    let gx = osteoHeight(lp + vec3<f32>(eps, 0.0, 0.0)) - h0;
    let gy = osteoHeight(lp + vec3<f32>(0.0, eps, 0.0)) - h0;
    let gz = osteoHeight(lp + vec3<f32>(0.0, 0.0, eps)) - h0;
    let grad = vec3<f32>(gx, gy, gz) / eps;
    let surfGrad = grad - n * dot(grad, n);
    n = normalize(n - surfGrad * 0.00052);

    // Darken micro-pores, Haversian grooves & serrated cranial sutures subtly for realistic cavity AO
    let cavity = clamp(-h0 * 0.42, 0.0, 0.65);
    albedo *= (1.0 - cavity * 0.58);
    rough = clamp(rough + (1.0 - mottle) * 0.16 + cavity * 0.34, 0.24, 0.88);
  }

  // Soft-jittered directional kitchen window / sun light
  let sunBase = normalize(params.sunDir.xyz);
  let sunUp = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(sunBase.y) < 0.95);
  let sunT = normalize(cross(sunUp, sunBase));
  let sunB = cross(sunBase, sunT);
  let jx = (rand01(seed) * 2.0 - 1.0) * params.sunDir.w;
  let jy = (rand01(seed) * 2.0 - 1.0) * params.sunDir.w;
  let lDir = normalize(sunBase + sunT * jx + sunB * jy);

  let ndl = max(0.0, dot(n, lDir));
  let ndv = max(0.001, dot(n, viewDir));
  let f0 = mix(vec3<f32>(0.04), albedo, metal);

  var directIrr = vec3<f32>(0.0);
  var specRad = mat.emissive.rgb * mat.emissive.a;

  if (ndl > 0.0) {
    let shTrans = traceShadowTransmission(hit.pos + n * 0.0025, lDir);
    if (any(shTrans > vec3<f32>(0.001))) {
      let lRad = params.sunColor.rgb * shTrans;
      let h = normalize(lDir + viewDir);
      let ndh = max(0.0, dot(n, h));
      let vdh = max(0.0, dot(viewDir, h));
      let F = schlickF(vdh, f0);
      let D = ggxD(ndh, rough);
      let G = smithG(ndv, ndl, rough);
      let spec = (D * G * F) / max(4.0 * ndv * ndl, 1e-4);
      let kd = (vec3<f32>(1.0) - F) * (1.0 - metal);
      directIrr += kd * lRad * ndl * (1.0 / PI);
      specRad += spec * lRad * ndl;
    }
  }

  // Indirect diffuse from QuasiRay++ mesh-bound barycentric surfels + countertop caustics!
  let surfelIrr = querySurfelGi(hit.pos, n, seed) * (1.0 - metal) * (1.0 / PI);
  let causticIrr = sampleCausticMap(hit.pos, n) * (1.0 - metal) * (1.0 / PI);

  // Subtle ambient fill from HDRI in normal direction + glossy reflection ray
  let fView = schlickF(ndv, f0);
  if (doGlossyBounce && rough < 0.72) {
    let rBase = reflect(-viewDir, n);
    let rUp = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(rBase.y) < 0.95);
    let rT = normalize(cross(rUp, rBase));
    let rB = cross(rBase, rT);
    let spread = rough * rough * 0.55;
    let rDir = normalize(rBase + rT * ((rand01(seed) * 2.0 - 1.0) * spread) + rB * ((rand01(seed) * 2.0 - 1.0) * spread));
    if (dot(rDir, n) > 0.0) {
      let rh = traceAll(hit.pos + n * 0.0025, rDir, 0.001, 15.0, false, false);
      if (!rh.hit) {
        specRad += sampleHdri(rDir) * fView * (1.0 - rough * 0.6);
      } else if (!rh.isGlass && !rh.isFluid) {
        let rm = materials[rh.matId];
        var rAlb = rm.albedo.rgb;
        if (rm.albedoTex != NO_TEX) {
          var ruv = rh.uv;
          if ((rm.flags & 2u) != 0u) { ruv *= 2.5; }
          if ((rm.flags & 4u) != 0u) { ruv *= 4.0; }
          rAlb *= srgbToLinear(textureSampleLevel(texAtlas, texSampler, ruv, i32(rm.albedoTex), 0.0).rgb);
        }
        let rIrr = querySurfelGi(rh.pos, rh.normal, seed) * (1.0 / PI) + params.sunColor.rgb * max(0.0, dot(rh.normal, sunBase)) * 0.25;
        specRad += (rAlb * rIrr + rm.emissive.rgb * rm.emissive.a) * fView * (1.0 - rough * 0.5);
      } else {
        specRad += sampleHdri(rDir) * fView * 0.55;
      }
    }
  } else {
    specRad += sampleHdri(reflect(-viewDir, n)) * fView * (1.0 - rough) * 0.45;
  }

  // Clearcoat sheen (used on glazed ceramics, apple/lime skin wax, wet wood)
  if (mat.pbr.w > 0.01) {
    let ccF = 0.04 + 0.96 * pow(1.0 - ndv, 5.0);
    let ccH = normalize(lDir + viewDir);
    let ccSpec = ggxD(max(0.0, dot(n, ccH)), 0.08) * ccF * 0.25;
    specRad += (params.sunColor.rgb * ccSpec * ndl + sampleHdri(reflect(-viewDir, n)) * ccF * 0.35) * mat.pbr.w;
  }

  res.specAndEmissive = specRad;
  res.diffuseIrradiance = directIrr + surfelIrr + causticIrr;
  res.albedo = albedo;
  res.sssStrength = mat.sssRadius.w;
  res.sssRadius = max(mat.sssRadius.x, max(mat.sssRadius.y, mat.sssRadius.z));
  res.normal = n;
  return res;
}

fn interfaceFresnel(cosI: f32, n1: f32, n2: f32) -> f32 {
  let r0 = ((n1 - n2) / (n1 + n2)) * ((n1 - n2) / (n1 + n2));
  return r0 + (1.0 - r0) * pow(clamp(1.0 - cosI, 0.0, 1.0), 5.0);
}

fn traceDielectricChain(
    startOrigin: vec3<f32>, startDir: vec3<f32>, firstHit: Hit, seed: ptr<function, u32>) -> vec3<f32> {
  // QuasiRay nested dielectric tracer: Air (1.0) <-> Glass (1.52) <-> Live 3D Fluid (fluidIor)
  // Splits first bounce into reflected studio/kitchen highlight + refracted interior chain,
  // accumulating exact Beer-Lambert absorption + turbid volumetric in-scattering.
  var totalRad = vec3<f32>(0.0);
  var ro = startOrigin;
  var rd = startDir;
  var hit = firstHit;
  var throughput = vec3<f32>(1.0);
  var inGlass = false;
  var inFluid = false;
  let sunDir = normalize(params.sunDir.xyz);

  for (var depth: i32 = 0; depth < 12; depth += 1) {
    if (depth > 0) {
      hit = traceAll(ro, rd, 0.0006, 20.0, !inGlass, inFluid);
      if (!hit.hit) {
        totalRad += throughput * sampleHdri(rd);
        break;
      }
      // Beer-Lambert absorption & volumetric in-scattering along the segment we just traversed
      if (inFluid) {
        let segDist = min(hit.t, 0.35);
        let sigmaA = params.fluidAbsorption.rgb;
        let trans = exp(-sigmaA * segDist);
        let scatterStr = params.fluidAbsorption.w;
        if (scatterStr > 0.005) {
          // Physically motivated single-scattering glow for turbid bio-fluids (blood, honey, mucus)
          let midPos = ro + rd * (segDist * 0.5);
          let shT = traceShadowTransmission(midPos, sunDir);
          let cosPhase = dot(rd, sunDir);
          let hg = 0.25 + 0.75 * pow(clamp(0.5 + 0.5 * cosPhase, 0.0, 1.0), 2.5);
          let inScatter = params.fluidScatterColor.rgb * (params.sunColor.rgb * (0.28 + 0.55 * hg) * max(shT, vec3<f32>(0.18)) + sampleHdri(sunDir) * 0.38);
          let scatterWeight = (vec3<f32>(1.0) - trans) * scatterStr;
          totalRad += throughput * scatterWeight * inScatter;
        }
        throughput *= mix(trans, trans * (1.0 - scatterStr * 0.78), clamp(segDist * 14.0, 0.0, 1.0));
      } else if (inGlass) {
        throughput *= exp(-GLASS_SIGMA_A * min(hit.t, 0.25));
      }
    }

    if (!hit.isGlass && !hit.isFluid) {
      let sh = shadeOpaqueHit(hit, -rd, seed, false);
      totalRad += throughput * (sh.specAndEmissive + sh.diffuseIrradiance * sh.albedo);
      break;
    }

    // Dielectric interface (Air <-> Glass <-> Fluid)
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

    let cosI = clamp(dot(-rd, n), 0.0, 1.0);
    let eta = n1 / n2;
    let k = 1.0 - eta * eta * (1.0 - cosI * cosI);

    // Direct specular glint from kitchen window/sun on glass & fluid meniscus
    if (!inGlass && !inFluid) {
      let reflDir = reflect(rd, n);
      let h = normalize(sunDir - rd);
      let rough = select(0.025, max(0.02, params.fluidScatterColor.w), hit.isFluid);
      let glint = ggxD(max(0.0, dot(n, h)), rough) * interfaceFresnel(cosI, n1, n2) * 0.22;
      let envRefl = sampleHdri(reflDir);
      let F = interfaceFresnel(cosI, n1, n2);
      // Trace one reflection bounce if hitting nearby kitchen geometry for crisp reflections
      var reflCol = envRefl;
      let rh = traceAll(hit.pos + n * 0.0015, reflDir, 0.001, 10.0, false, false);
      if (rh.hit && !rh.isGlass) {
        let rsh = shadeOpaqueHit(rh, -reflDir, seed, false);
        reflCol = rsh.specAndEmissive + rsh.diffuseIrradiance * rsh.albedo;
      }
      totalRad += throughput * (reflCol * F + params.sunColor.rgb * min(glint, 8.0));
      if (k < 0.0) {
        rd = reflDir;
        ro = hit.pos + n * 0.0008;
      } else {
        throughput *= (1.0 - F);
        rd = normalize(eta * rd + (eta * cosI - sqrt(k)) * n);
        ro = hit.pos - n * 0.0008;
        inGlass = nextGlass;
        inFluid = nextFluid;
      }
    } else {
      if (k < 0.0) {
        // Total Internal Reflection inside glass or fluid
        rd = reflect(rd, n);
        ro = hit.pos + n * 0.0008;
      } else {
        let F = interfaceFresnel(cosI, n1, n2);
        // Russian-roulette / deterministic Fresnel branch for internal reflections
        if (rand01(seed) < F) {
          rd = reflect(rd, n);
          ro = hit.pos + n * 0.0008;
        } else {
          rd = normalize(eta * rd + (eta * cosI - sqrt(k)) * n);
          ro = hit.pos - n * 0.0008;
          inGlass = nextGlass;
          inFluid = nextFluid;
        }
      }
    }

    if (max(throughput.r, max(throughput.g, throughput.b)) < 0.01) { break; }
  }
  return totalRad;
}

@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
  let w = params.dims.x;
  let h = params.dims.y;
  if (gid.x >= w || gid.y >= h) { return; }

  let frameIdx = params.dims.z;
  let pixIdx = gid.y * w + gid.x;
  var seed = pcgHash(pixIdx * 1973u + frameIdx * 9277u + 26699u);

  // Sub-pixel jitter for anti-aliasing across progressive samples
  let jx = rand01(&seed);
  let jy = rand01(&seed);
  let ndcX = ((f32(gid.x) + jx) / f32(w)) * 2.0 - 1.0;
  let ndcY = 1.0 - ((f32(gid.y) + jy) / f32(h)) * 2.0;

  let tanHalfFov = tan(params.camPos.w * 0.5);
  let aspect = params.camForward.w;
  var ro = params.camPos.xyz;
  var rd = normalize(
    params.camForward.xyz +
    params.camRight.xyz * (ndcX * aspect * tanHalfFov) +
    params.camUp.xyz * (ndcY * tanHalfFov)
  );

  // Optional subtle physical depth of field
  if (params.camRight.w > 0.0001) {
    let focusPt = ro + rd * params.camUp.w;
    let a = rand01(&seed) * 2.0 * PI;
    let r = sqrt(rand01(&seed)) * params.camRight.w;
    ro += (params.camRight.xyz * cos(a) + params.camUp.xyz * sin(a)) * r;
    rd = normalize(focusPt - ro);
  }

  let hit = traceAll(ro, rd, 0.001, 40.0, true, false);

  var specOut = vec3<f32>(0.0);
  var diffIrrOut = vec3<f32>(0.0);
  var albOut = vec3<f32>(1.0);
  var sssStr: f32 = 0.0;
  var sssRad: f32 = 0.0;
  var normOut = -rd;
  var depthOut: f32 = 40.0;
  var matTypeOut: f32 = 0.0;

  if (!hit.hit) {
    specOut = sampleHdri(rd);
  } else if (hit.isGlass || hit.isFluid) {
    specOut = traceDielectricChain(ro, rd, hit, &seed);
    normOut = hit.normal;
    depthOut = hit.t;
    matTypeOut = select(1.0, 3.0, hit.isFluid);
  } else {
    let sh = shadeOpaqueHit(hit, -rd, &seed, true);
    specOut = sh.specAndEmissive;
    diffIrrOut = sh.diffuseIrradiance;
    albOut = sh.albedo;
    sssStr = sh.sssStrength;
    sssRad = sh.sssRadius;
    normOut = sh.normal;
    depthOut = hit.t;
    matTypeOut = select(0.0, 2.0, sssStr > 0.01);
  }

  // Clamp fireflies conservatively while preserving specular sparkles
  specOut = min(specOut, vec3<f32>(24.0));
  diffIrrOut = min(diffIrrOut, vec3<f32>(24.0));

  if (frameIdx == 0u) {
    gbuffer[pixIdx] = GBufferPixel(
      vec4<f32>(specOut, matTypeOut),
      vec4<f32>(diffIrrOut, sssRad),
      vec4<f32>(albOut, sssStr),
      vec4<f32>(normOut, depthOut),
    );
  } else {
    let prev = gbuffer[pixIdx];
    let alpha = 1.0 / f32(frameIdx + 1u);
    gbuffer[pixIdx] = GBufferPixel(
      vec4<f32>(mix(prev.specAndDirect.rgb, specOut, alpha), prev.specAndDirect.a),
      vec4<f32>(mix(prev.diffuseIrradiance.rgb, diffIrrOut, alpha), prev.diffuseIrradiance.a),
      vec4<f32>(mix(prev.albedoSss.rgb, albOut, alpha), prev.albedoSss.a),
      prev.normalDepth,
    );
  }
}
