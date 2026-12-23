// SPDX-License-Identifier: AGPL-3.0-only
// Progressive Engine 3D Variable-Viscosity Fluid Solver (WGSL Compute):
//   - Position-Based Fluids (Macklin & Muller) with artificial tensile pressure
//   - Non-Newtonian Carreau-Yasuda shear-rate-dependent viscosity + XSPH
//   - Akinci-inspired surface tension cohesion & glass-wall capillary adhesion
//   - Analytic tapered glass tumbler vessel + countertop collision
//   - Continuous 1-G <-> 0-G microgravity orb formation
//   - Direct GPU 64^3 metaball density field splat + 3D Gaussian surface smoothing

struct FluidParticle {
  pos: vec4<f32>,
  predPos: vec4<f32>,
  vel: vec4<f32>,
  aux: vec4<f32>,
};

struct FluidParams {
  domainMin: vec4<f32>,
  domainMax: vec4<f32>,
  gravity: vec4<f32>,
  rheology: vec4<f32>,
  surface: vec4<f32>,
  vesselA: vec4<f32>,
  vesselB: vec4<f32>,
  pour: vec4<f32>,
  pourVel: vec4<f32>,
  gridDims: vec4<u32>,
  counts: vec4<u32>,
  zeroGTarget: vec4<f32>,
};

@group(0) @binding(0) var<uniform> params: FluidParams;
@group(0) @binding(1) var<storage, read_write> particles: array<FluidParticle>;
@group(0) @binding(2) var<storage, read_write> deltaPos: array<vec4<f32>>;
@group(0) @binding(3) var<storage, read_write> cellCount: array<atomic<u32>>;
@group(0) @binding(4) var<storage, read_write> cellIndices: array<u32>;
@group(0) @binding(5) var<storage, read_write> densityRaw: array<f32>;
@group(0) @binding(6) var<storage, read_write> densityField: array<f32>;

const PI: f32 = 3.14159265359;
const PARTICLE_MASS: f32 = 6.2e-5; // Smoothly calibrated so static lattice settles calmly without bounce

fn hashCoord(p: vec3<f32>) -> vec3<i32> {
  let uvw = (p - params.domainMin.xyz) / max(params.domainMax.xyz - params.domainMin.xyz, vec3<f32>(1e-4));
  let gd = vec3<i32>(params.gridDims.xyz);
  return clamp(vec3<i32>(floor(uvw * vec3<f32>(gd))), vec3<i32>(0), gd - vec3<i32>(1));
}

fn cellLinear(c: vec3<i32>) -> u32 {
  let gd = params.gridDims.xyz;
  return u32(c.x) + u32(c.y) * gd.x + u32(c.z) * gd.x * gd.y;
}

fn poly6(r2: f32, h: f32) -> f32 {
  let h2 = h * h;
  if (r2 >= h2) { return 0.0; }
  let d = h2 - r2;
  let coeff = 315.0 / (64.0 * PI * pow(h, 9.0));
  return coeff * d * d * d;
}

fn spikyGrad(rVec: vec3<f32>, r: f32, h: f32) -> vec3<f32> {
  if (r <= 1e-5 || r >= h) { return vec3<f32>(0.0); }
  let d = h - r;
  let coeff = -45.0 / (PI * pow(h, 6.0));
  return (coeff * d * d / r) * rVec;
}

fn vesselInnerRadiusAtY(y: f32) -> f32 {
  let yBot = params.vesselA.z;
  let yTop = params.vesselA.w;
  let t = clamp((y - yBot) / max(yTop - yBot, 1e-4), 0.0, 1.0);
  return mix(params.vesselB.x, params.vesselB.y, t);
}

fn enforceVesselAndDomain(pIn: vec3<f32>, prevP: vec3<f32>) -> vec3<f32> {
  var p = pIn;
  let pad = 0.0025;
  p = clamp(p, params.domainMin.xyz + vec3<f32>(pad), params.domainMax.xyz - vec3<f32>(pad));
  p.y = max(p.y, params.vesselB.z + pad);

  if (params.vesselB.w > 0.5) {
    return p;
  }

  let cx = params.vesselA.x;
  let cz = params.vesselA.y;
  let yBot = params.vesselA.z;
  let yTop = params.vesselA.w;
  let wallThick = 0.0046;

  let dx = p.x - cx;
  let dz = p.z - cz;
  let r = sqrt(dx * dx + dz * dz);
  let prevR = length(vec2<f32>(prevP.x - cx, prevP.z - cz));
  let innerR = vesselInnerRadiusAtY(p.y) - 0.0012;
  let outerR = vesselInnerRadiusAtY(p.y) + wallThick + 0.0012;

  let wasInside = (prevR <= vesselInnerRadiusAtY(prevP.y) + 0.003);

  if (p.y < yTop + 0.004) {
    if (wasInside) {
      if (p.y < yBot + 0.0015) {
        p.y = yBot + 0.0015;
      }
      if (r > innerR && r > 1e-6) {
        let s = innerR / r;
        p.x = cx + dx * s;
        p.z = cz + dz * s;
      }
    } else if (r < outerR && r > 1e-6) {
      let s = outerR / r;
      p.x = cx + dx * s;
      p.z = cz + dz * s;
    }
  }
  return p;
}

@compute @workgroup_size(64)
fn clearGrid(@builtin(global_invocation_id) gid: vec3<u32>) {
  let totalCells = params.gridDims.x * params.gridDims.y * params.gridDims.z;
  if (gid.x >= totalCells) { return; }
  atomicStore(&cellCount[gid.x], 0u);
}

@compute @workgroup_size(64)
fn predictAndBin(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = gid.x;
  if (i >= params.counts.x) { return; }

  var pt = particles[i];
  let simTime = params.pour.w;
  let dt = params.gravity.w;

  if (pt.pos.w < 0.5) {
    if (simTime >= pt.aux.w) {
      pt.pos.w = 1.0;
      pt.predPos = vec4<f32>(pt.pos.xyz, 0.0);
    } else {
      particles[i] = pt;
      return;
    }
  }

  var vel = pt.vel.xyz;
  if (dt > 0.0) {
    if (params.vesselB.w > 0.5) {
      // 0-G mode: surface tension pulls liquid smoothly into a hovering spherical crystal lens
      let toCenter = params.zeroGTarget.xyz - pt.pos.xyz;
      let dist = length(toCenter);
      let targetR = 0.031;
      let pull = params.zeroGTarget.w;
      if (dist > 1e-5) {
        let dir = toCenter / dist;
        let radialErr = max(0.0, dist - targetR * 0.62);
        vel += dir * (pull * radialErr + 0.35) * dt;
        // Subtle quadrupole surface wave giving living zero-G liquid oscillations
        let wave = sin(simTime * 8.5 + pt.pos.x * 65.0) * 0.045;
        vel.y += wave * dt;
      }
    } else {
      vel += params.gravity.xyz * dt;
    }
  }

  let spd = length(vel);
  if (spd > 1.85) {
    vel *= (1.85 / spd);
  }

  let pred = enforceVesselAndDomain(pt.pos.xyz + vel * dt, pt.pos.xyz);
  pt.vel = vec4<f32>(vel, 0.0);
  pt.predPos = vec4<f32>(pred, 0.0);
  particles[i] = pt;

  let c = hashCoord(pred);
  let lin = cellLinear(c);
  let slot = atomicAdd(&cellCount[lin], 1u);
  let maxPer = params.gridDims.w;
  if (slot < maxPer) {
    cellIndices[lin * maxPer + slot] = i;
  }
}

@compute @workgroup_size(64)
fn solveLambda(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = gid.x;
  if (i >= params.counts.x) { return; }
  let pt = particles[i];
  if (pt.pos.w < 0.5) { return; }

  let h = params.domainMin.w;
  let rho0 = params.domainMax.w;
  let pi = pt.predPos.xyz;
  let c0 = hashCoord(pi);
  let gd = vec3<i32>(params.gridDims.xyz);
  let maxPer = params.gridDims.w;

  var rho: f32 = 0.0;
  var gradI = vec3<f32>(0.0);
  var sumGrad2: f32 = 0.0;

  for (var dz: i32 = -1; dz <= 1; dz += 1) {
    let cz = c0.z + dz;
    if (cz < 0 || cz >= gd.z) { continue; }
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      let cy = c0.y + dy;
      if (cy < 0 || cy >= gd.y) { continue; }
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let cx = c0.x + dx;
        if (cx < 0 || cx >= gd.x) { continue; }
        let lin = cellLinear(vec3<i32>(cx, cy, cz));
        let cnt = min(atomicLoad(&cellCount[lin]), maxPer);
        let base = lin * maxPer;
        for (var k: u32 = 0u; k < cnt; k += 1u) {
          let j = cellIndices[base + k];
          let pj = particles[j].predPos.xyz;
          let rVec = pi - pj;
          let r2 = dot(rVec, rVec);
          if (r2 < h * h) {
            rho += PARTICLE_MASS * poly6(r2, h);
            if (j != i && r2 > 1e-8) {
              let g = (PARTICLE_MASS / rho0) * spikyGrad(rVec, sqrt(r2), h);
              gradI += g;
              sumGrad2 += dot(g, g);
            }
          }
        }
      }
    }
  }
  sumGrad2 += dot(gradI, gradI);

  let C = clamp(rho / rho0 - 1.0, 0.0, 2.5);
  let eps = 6200.0;
  let lambda = -C / (sumGrad2 + eps);

  particles[i].predPos.w = rho;
  particles[i].vel.w = lambda;
}

@compute @workgroup_size(64)
fn computeDeltaPos(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = gid.x;
  if (i >= params.counts.x) { return; }
  let pt = particles[i];
  if (pt.pos.w < 0.5) {
    deltaPos[i] = vec4<f32>(0.0);
    return;
  }

  let h = params.domainMin.w;
  let rho0 = params.domainMax.w;
  let pi = pt.predPos.xyz;
  let lambdaI = pt.vel.w;
  let c0 = hashCoord(pi);
  let gd = vec3<i32>(params.gridDims.xyz);
  let maxPer = params.gridDims.w;

  let dq = 0.25 * h;
  let wDq = max(poly6(dq * dq, h), 1e-6);
  let kCorr = 0.00012;
  let surfTension = params.surface.y;

  var dp = vec3<f32>(0.0);
  var cohesion = vec3<f32>(0.0);
  var neighCount: f32 = 0.0;

  for (var dz: i32 = -1; dz <= 1; dz += 1) {
    let cz = c0.z + dz;
    if (cz < 0 || cz >= gd.z) { continue; }
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      let cy = c0.y + dy;
      if (cy < 0 || cy >= gd.y) { continue; }
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let cx = c0.x + dx;
        if (cx < 0 || cx >= gd.x) { continue; }
        let lin = cellLinear(vec3<i32>(cx, cy, cz));
        let cnt = min(atomicLoad(&cellCount[lin]), maxPer);
        let base = lin * maxPer;
        for (var k: u32 = 0u; k < cnt; k += 1u) {
          let j = cellIndices[base + k];
          if (j == i) { continue; }
          let pj = particles[j].predPos.xyz;
          let rVec = pi - pj;
          let r2 = dot(rVec, rVec);
          if (r2 > 1e-8 && r2 < h * h) {
            let r = sqrt(r2);
            let wRatio = poly6(r2, h) / wDq;
            let sCorr = -kCorr * wRatio * wRatio * wRatio * wRatio;
            let lambdaJ = particles[j].vel.w;
            dp += (lambdaI + lambdaJ + sCorr) * (PARTICLE_MASS / rho0) * spikyGrad(rVec, r, h);

            let q = r / h;
            let cohW = select(0.0, (1.0 - q) * (q - 0.36), q > 0.36 && q < 1.0);
            cohesion -= (rVec / r) * cohW;
            neighCount += 1.0;
          }
        }
      }
    }
  }

  dp += cohesion * (surfTension * 0.0014);

  // Strict per-iteration displacement clamp prevents any explosive velocity spike
  let dpLen = length(dp);
  let maxDp = 0.14 * h;
  if (dpLen > maxDp) {
    dp *= (maxDp / dpLen);
  }
  deltaPos[i] = vec4<f32>(dp, neighCount);
}

@compute @workgroup_size(64)
fn applyDeltaPos(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = gid.x;
  if (i >= params.counts.x) { return; }
  var pt = particles[i];
  if (pt.pos.w < 0.5) { return; }

  let nextPred = enforceVesselAndDomain(pt.predPos.xyz + deltaPos[i].xyz, pt.pos.xyz);
  pt.predPos = vec4<f32>(nextPred, pt.predPos.w);
  pt.aux.z = deltaPos[i].w;
  particles[i] = pt;
}

@compute @workgroup_size(64)
fn updateVelViscosity(@builtin(global_invocation_id) gid: vec3<u32>) {
  let i = gid.x;
  if (i >= params.counts.x) { return; }
  var pt = particles[i];
  if (pt.pos.w < 0.5) { return; }

  let dt = max(params.gravity.w, 1e-5);
  var vRaw = (pt.predPos.xyz - pt.pos.xyz) / dt;
  // Softly bound PBF constraint correction impulse so splashes stay realistic, never explosive
  let vDelta = vRaw - pt.vel.xyz;
  let dvLen = length(vDelta);
  if (dvLen > 0.45) {
    vRaw = pt.vel.xyz + vDelta * (0.45 / dvLen);
  }

  let h = params.domainMin.w;
  let pi = pt.predPos.xyz;
  let c0 = hashCoord(pi);
  let gd = vec3<i32>(params.gridDims.xyz);
  let maxPer = params.gridDims.w;

  var vDiffSum = vec3<f32>(0.0);
  var wSum: f32 = 0.0;
  var shearAccum: f32 = 0.0;
  var shearCount: f32 = 0.0;

  for (var dz: i32 = -1; dz <= 1; dz += 1) {
    let cz = c0.z + dz;
    if (cz < 0 || cz >= gd.z) { continue; }
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      let cy = c0.y + dy;
      if (cy < 0 || cy >= gd.y) { continue; }
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let cx = c0.x + dx;
        if (cx < 0 || cx >= gd.x) { continue; }
        let lin = cellLinear(vec3<i32>(cx, cy, cz));
        let cnt = min(atomicLoad(&cellCount[lin]), maxPer);
        let base = lin * maxPer;
        for (var k: u32 = 0u; k < cnt; k += 1u) {
          let j = cellIndices[base + k];
          if (j == i) { continue; }
          let pj = particles[j].predPos.xyz;
          let rVec = pi - pj;
          let r2 = dot(rVec, rVec);
          if (r2 < h * h) {
            let w = poly6(r2, h);
            let vj = (particles[j].predPos.xyz - particles[j].pos.xyz) / dt;
            let dv = vj - vRaw;
            vDiffSum += dv * w;
            wSum += w;
            shearAccum += length(dv) / (sqrt(r2) + 0.15 * h);
            shearCount += 1.0;
          }
        }
      }
    }
  }

  // Non-Newtonian Carreau-Yasuda constitutive law
  let gammaDot = select(0.0, shearAccum / shearCount, shearCount > 0.5);
  let mu0 = params.rheology.x;
  let muInf = params.rheology.y;
  let cyLambda = params.rheology.z;
  let cyN = params.rheology.w;
  let lg = cyLambda * gammaDot;
  let muEff = muInf + (mu0 - muInf) * pow(1.0 + lg * lg, (cyN - 1.0) * 0.5);

  let viscRatio = clamp(muEff / max(mu0, 1e-4), 0.05, 1.0);
  let xsphCoeff = clamp(params.surface.x * (0.35 + 0.65 * viscRatio), 0.015, 0.94);

  var vNew = vRaw;
  if (wSum > 1e-6) {
    vNew += (vDiffSum / wSum) * xsphCoeff;
  }

  // Glass-wall viscous drag / adhesion near inner glass surface
  if (params.vesselB.w < 0.5 && pi.y < params.vesselA.w + 0.002) {
    let r = length(vec2<f32>(pi.x - params.vesselA.x, pi.z - params.vesselA.y));
    let innerR = vesselInnerRadiusAtY(pi.y);
    if (r > innerR - 0.0045 || pi.y < params.vesselA.z + 0.0045) {
      vNew *= (1.0 - params.surface.z);
    }
  }

  vNew *= params.surface.w;

  pt.pos = vec4<f32>(pt.predPos.xyz, pt.pos.w);
  pt.vel = vec4<f32>(vNew, pt.vel.w);
  pt.aux.x = gammaDot;
  pt.aux.y = muEff;
  particles[i] = pt;
}

@compute @workgroup_size(4, 4, 4)
fn splatDensityField(@builtin(global_invocation_id) gid: vec3<u32>) {
  let res = params.counts.y;
  if (gid.x >= res || gid.y >= res || gid.z >= res) { return; }

  let uvw = vec3<f32>(gid) / f32(res - 1u);
  let wp = mix(params.domainMin.xyz, params.domainMax.xyz, uvw);
  let c0 = hashCoord(wp);
  let gd = vec3<i32>(params.gridDims.xyz);
  let maxPer = params.gridDims.w;

  // Smooth metaball kernel slightly larger than lattice spacing for unbroken continuous surface
  let kernR = params.domainMin.w * 1.15;
  let kernR2 = kernR * kernR;

  var field: f32 = 0.0;
  for (var dz: i32 = -1; dz <= 1; dz += 1) {
    let cz = c0.z + dz;
    if (cz < 0 || cz >= gd.z) { continue; }
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      let cy = c0.y + dy;
      if (cy < 0 || cy >= gd.y) { continue; }
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let cx = c0.x + dx;
        if (cx < 0 || cx >= gd.x) { continue; }
        let lin = cellLinear(vec3<i32>(cx, cy, cz));
        let cnt = min(atomicLoad(&cellCount[lin]), maxPer);
        let base = lin * maxPer;
        for (var k: u32 = 0u; k < cnt; k += 1u) {
          let j = cellIndices[base + k];
          let pj = particles[j].pos.xyz;
          let d = wp - pj;
          let r2 = dot(d, d);
          if (r2 < kernR2) {
            let t = 1.0 - r2 / kernR2;
            field += t * t * t;
          }
        }
      }
    }
  }

  // Smoothly taper fluid slightly inside glass wall so QuasiRay buriedExit gives seamless Glass<->Fluid contact
  if (params.vesselB.w < 0.5 && wp.y > params.vesselA.z - 0.001 && wp.y < params.vesselA.w + 0.001) {
    let r = length(vec2<f32>(wp.x - params.vesselA.x, wp.z - params.vesselA.y));
    let innerR = vesselInnerRadiusAtY(wp.y);
    if (r > innerR + 0.0016) {
      field *= smoothstep(innerR + 0.0038, innerR + 0.0014, r);
    }
  }

  let idx = gid.x + gid.y * res + gid.z * res * res;
  densityRaw[idx] = field;
}

@compute @workgroup_size(4, 4, 4)
fn smoothDensityField(@builtin(global_invocation_id) gid: vec3<u32>) {
  let res = params.counts.y;
  if (gid.x >= res || gid.y >= res || gid.z >= res) { return; }

  let sy = res;
  let sz = res * res;
  // Strictly zero outer 2 voxel border layers so isosurface can never form flat AABB slabs!
  if (gid.x <= 1u || gid.x >= res - 2u || gid.y <= 1u || gid.y >= res - 2u || gid.z <= 1u || gid.z >= res - 2u) {
    densityField[gid.x + gid.y * sy + gid.z * sz] = 0.0;
    return;
  }

  // 3x3x3 Gaussian volumetric surface smoothing removes discrete particle ripples -> silky optical liquid!
  var sum: f32 = 0.0;
  var wSum: f32 = 0.0;
  for (var dz: i32 = -1; dz <= 1; dz += 1) {
    let wz = select(0.55, 1.0, dz == 0);
    let z = i32(gid.z) + dz;
    for (var dy: i32 = -1; dy <= 1; dy += 1) {
      let wy = select(0.55, 1.0, dy == 0);
      let y = i32(gid.y) + dy;
      for (var dx: i32 = -1; dx <= 1; dx += 1) {
        let wx = select(0.55, 1.0, dx == 0);
        let x = i32(gid.x) + dx;
        let w = wx * wy * wz;
        sum += densityRaw[u32(x) + u32(y) * sy + u32(z) * sz] * w;
        wSum += w;
      }
    }
  }
  densityField[gid.x + gid.y * sy + gid.z * sz] = sum / max(wSum, 1e-5);
}
