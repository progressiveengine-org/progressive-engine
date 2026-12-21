// SPDX-License-Identifier: AGPL-3.0-only
#include "fluids/fluid_sim.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace fs::fluids {

namespace {

std::string readText(const std::string& path) {
  std::ifstream f(path, std::ios::in | std::ios::binary);
  if (!f) return {};
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

void releaseBuf(WGPUBuffer& b) {
  if (b) {
    wgpuBufferRelease(b);
    b = nullptr;
  }
}

void releasePipe(WGPUComputePipeline& p) {
  if (p) {
    wgpuComputePipelineRelease(p);
    p = nullptr;
  }
}

uint32_t xorshift(uint32_t& s) {
  s ^= s << 13;
  s ^= s >> 17;
  s ^= s << 5;
  return s;
}

float randF(uint32_t& s) {
  return static_cast<float>(xorshift(s) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

WGPUBindGroupLayoutEntry bEntry(uint32_t binding, WGPUBufferBindingType type) {
  WGPUBindGroupLayoutEntry e{};
  e.binding = binding;
  e.visibility = WGPUShaderStage_Compute;
  e.buffer.type = type;
  return e;
}

WGPUBindGroupEntry bBind(uint32_t binding, WGPUBuffer buf) {
  WGPUBindGroupEntry e{};
  e.binding = binding;
  e.buffer = buf;
  e.offset = 0u;
  e.size = WGPU_WHOLE_SIZE;
  return e;
}

}  // namespace

FluidOpticalProps presetOpticalProps(FluidPreset preset) {
  FluidOpticalProps p{};
  switch (preset) {
    case FluidPreset::Water:
      p.ior = 1.333f;
      p.absorption = {0.42f, 0.08f, 0.03f};
      p.scatterStrength = 0.0f;
      p.scatterColor = {0.82f, 0.94f, 1.0f};
      p.roughness = 0.012f;
      p.isoThreshold = 0.95f;
      break;
    case FluidPreset::WholeBlood:
      p.ior = 1.39f;
      p.absorption = {8.0f, 70.0f, 88.0f};
      p.scatterStrength = 0.72f;
      p.scatterColor = {0.92f, 0.025f, 0.015f};
      p.roughness = 0.024f;
      p.isoThreshold = 0.90f;
      break;
    case FluidPreset::Honey:
      p.ior = 1.49f;
      p.absorption = {3.0f, 15.5f, 52.0f};
      p.scatterStrength = 0.18f;
      p.scatterColor = {1.0f, 0.60f, 0.06f};
      p.roughness = 0.016f;
      p.isoThreshold = 0.88f;
      break;
    case FluidPreset::MucusGel:
      p.ior = 1.36f;
      p.absorption = {2.0f, 1.75f, 2.8f};
      p.scatterStrength = 0.86f;
      p.scatterColor = {0.86f, 0.93f, 0.76f};
      p.roughness = 0.065f;
      p.isoThreshold = 0.86f;
      break;
    case FluidPreset::ZeroGWater:
      p.ior = 1.333f;
      p.absorption = {0.32f, 0.05f, 0.02f};
      p.scatterStrength = 0.0f;
      p.scatterColor = {0.85f, 0.95f, 1.0f};
      p.roughness = 0.010f;
      p.isoThreshold = 0.95f;
      break;
  }
  return p;
}

const char* presetName(FluidPreset preset) {
  switch (preset) {
    case FluidPreset::Water: return "water";
    case FluidPreset::WholeBlood: return "blood";
    case FluidPreset::Honey: return "honey";
    case FluidPreset::MucusGel: return "mucus";
    case FluidPreset::ZeroGWater: return "zero_g";
  }
  return "water";
}

FluidSimulator::~FluidSimulator() { shutdown(); }

void FluidSimulator::shutdown() {
  if (bg_) { wgpuBindGroupRelease(bg_); bg_ = nullptr; }
  releasePipe(clearGridPipe_);
  releasePipe(predictBinPipe_);
  releasePipe(solveLambdaPipe_);
  releasePipe(computeDeltaPipe_);
  releasePipe(applyDeltaPipe_);
  releasePipe(updateVelViscPipe_);
  releasePipe(splatDensityPipe_);
  releasePipe(smoothDensityPipe_);

  releaseBuf(paramsBuf_);
  releaseBuf(particlesBuf_);
  releaseBuf(deltaPosBuf_);
  releaseBuf(cellCountBuf_);
  releaseBuf(cellIndicesBuf_);
  releaseBuf(densityRawBuf_);
  releaseBuf(densityBuf_);
  ctx_ = nullptr;
}

bool FluidSimulator::init(
    const fs::wgpu::Context& ctx, uint32_t numParticles, uint32_t densityRes,
    const std::string& shaderDir) {
  shutdown();
  if (!ctx.valid() || numParticles == 0u || densityRes < 16u) return false;
  ctx_ = &ctx;
  numParticles_ = numParticles;
  densityRes_ = densityRes;

  params_.gridDims[0] = 18u;
  params_.gridDims[1] = 28u;
  params_.gridDims[2] = 18u;
  params_.gridDims[3] = 48u;
  params_.counts[0] = numParticles_;
  params_.counts[1] = densityRes_;

  const uint32_t totalCells = params_.gridDims[0] * params_.gridDims[1] * params_.gridDims[2];
  const uint32_t maxPerCell = params_.gridDims[3];
  const uint64_t volBytes = static_cast<uint64_t>(densityRes_) * densityRes_ * densityRes_ * sizeof(float);

  paramsBuf_ = ctx_->createBuffer("fluid_params", sizeof(FluidSimParams),
                                  WGPUBufferUsage_Uniform | WGPUBufferUsage_CopyDst);
  particlesBuf_ = ctx_->createBuffer(
      "fluid_particles", static_cast<uint64_t>(numParticles_) * sizeof(GpuFluidParticle),
      WGPUBufferUsage_Storage | WGPUBufferUsage_CopyDst | WGPUBufferUsage_CopySrc);
  deltaPosBuf_ = ctx_->createBuffer(
      "fluid_delta_pos", static_cast<uint64_t>(numParticles_) * 16u, WGPUBufferUsage_Storage);
  cellCountBuf_ = ctx_->createBuffer(
      "fluid_cell_count", static_cast<uint64_t>(totalCells) * sizeof(uint32_t), WGPUBufferUsage_Storage);
  cellIndicesBuf_ = ctx_->createBuffer(
      "fluid_cell_indices", static_cast<uint64_t>(totalCells) * maxPerCell * sizeof(uint32_t),
      WGPUBufferUsage_Storage);
  densityRawBuf_ = ctx_->createBuffer("fluid_density_raw", volBytes, WGPUBufferUsage_Storage);
  densityBuf_ = ctx_->createBuffer("fluid_density_3d", volBytes, WGPUBufferUsage_Storage | WGPUBufferUsage_CopySrc);

  const std::string wgsl = readText(shaderDir + "/fluid_pbf.wgsl");
  if (wgsl.empty()) {
    std::fprintf(stderr, "[pe_fluids] Failed to read %s/fluid_pbf.wgsl\n", shaderDir.c_str());
    shutdown();
    return false;
  }
  WGPUShaderModule mod = ctx_->createShaderWGSL("fluid_pbf.wgsl", wgsl);
  if (!mod) {
    shutdown();
    return false;
  }

  WGPUBindGroupLayoutEntry entries[7]{};
  entries[0] = bEntry(0, WGPUBufferBindingType_Uniform);
  entries[1] = bEntry(1, WGPUBufferBindingType_Storage);
  entries[2] = bEntry(2, WGPUBufferBindingType_Storage);
  entries[3] = bEntry(3, WGPUBufferBindingType_Storage);
  entries[4] = bEntry(4, WGPUBufferBindingType_Storage);
  entries[5] = bEntry(5, WGPUBufferBindingType_Storage);
  entries[6] = bEntry(6, WGPUBufferBindingType_Storage);

  WGPUBindGroupLayoutDescriptor bld{};
  bld.entryCount = 7;
  bld.entries = entries;
  WGPUBindGroupLayout bgl = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &bld);

  WGPUPipelineLayoutDescriptor pld{};
  pld.bindGroupLayoutCount = 1u;
  pld.bindGroupLayouts = &bgl;
  WGPUPipelineLayout pl = wgpuDeviceCreatePipelineLayout(ctx_->device(), &pld);

  auto makePipe = [&](const char* entry, const char* label) -> WGPUComputePipeline {
    WGPUComputePipelineDescriptor cpd{};
    cpd.label = fs::wgpu::strView(label);
    cpd.layout = pl;
    cpd.compute.module = mod;
    cpd.compute.entryPoint = fs::wgpu::strView(entry);
    return wgpuDeviceCreateComputePipeline(ctx_->device(), &cpd);
  };

  clearGridPipe_ = makePipe("clearGrid", "fluid_clear_grid");
  predictBinPipe_ = makePipe("predictAndBin", "fluid_predict_bin");
  solveLambdaPipe_ = makePipe("solveLambda", "fluid_solve_lambda");
  computeDeltaPipe_ = makePipe("computeDeltaPos", "fluid_compute_delta");
  applyDeltaPipe_ = makePipe("applyDeltaPos", "fluid_apply_delta");
  updateVelViscPipe_ = makePipe("updateVelViscosity", "fluid_vel_visc");
  splatDensityPipe_ = makePipe("splatDensityField", "fluid_splat_density");
  smoothDensityPipe_ = makePipe("smoothDensityField", "fluid_smooth_density");

  WGPUBindGroupEntry binds[7]{};
  binds[0] = bBind(0, paramsBuf_);
  binds[1] = bBind(1, particlesBuf_);
  binds[2] = bBind(2, deltaPosBuf_);
  binds[3] = bBind(3, cellCountBuf_);
  binds[4] = bBind(4, cellIndicesBuf_);
  binds[5] = bBind(5, densityRawBuf_);
  binds[6] = bBind(6, densityBuf_);
  WGPUBindGroupDescriptor bgd{};
  bgd.layout = bgl;
  bgd.entryCount = 7;
  bgd.entries = binds;
  bg_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd);

  wgpuPipelineLayoutRelease(pl);
  wgpuBindGroupLayoutRelease(bgl);
  wgpuShaderModuleRelease(mod);

  if (!clearGridPipe_ || !predictBinPipe_ || !solveLambdaPipe_ || !computeDeltaPipe_ ||
      !applyDeltaPipe_ || !updateVelViscPipe_ || !splatDensityPipe_ || !smoothDensityPipe_ || !bg_) {
    shutdown();
    return false;
  }
  return reset(FluidPreset::Water, FluidVesselSpec{});
}

bool FluidSimulator::reset(FluidPreset preset, const FluidVesselSpec& vessel) {
  if (!ctx_ || !particlesBuf_) return false;
  preset_ = preset;

  // Tightly bound the glass tumbler + pouring stream entering cleanly from above camera top edge
  params_.domainMin[0] = vessel.centerX - 0.062f;
  params_.domainMin[1] = vessel.counterY;
  params_.domainMin[2] = vessel.centerZ - 0.062f;
  params_.domainMin[3] = 0.0104f;  // smoothing radius h = 10.4 mm (~2.4 * dx)

  params_.domainMax[0] = vessel.centerX + 0.062f;
  params_.domainMax[1] = vessel.counterY + 0.275f;
  params_.domainMax[2] = vessel.centerZ + 0.062f;
  params_.domainMax[3] = 1000.0f;

  params_.vesselA[0] = vessel.centerX;
  params_.vesselA[1] = vessel.centerZ;
  params_.vesselA[2] = vessel.innerBottomY;
  params_.vesselA[3] = vessel.innerTopY;

  params_.vesselB[0] = vessel.innerBottomR;
  params_.vesselB[1] = vessel.innerTopR;
  params_.vesselB[2] = vessel.counterY;
  params_.vesselB[3] = (preset == FluidPreset::ZeroGWater) ? 1.0f : 0.0f;

  params_.pour[0] = vessel.spoutPos[0];
  params_.pour[1] = vessel.spoutPos[1];
  params_.pour[2] = vessel.spoutPos[2];
  params_.pour[3] = 0.0f;

  params_.pourVel[0] = vessel.spoutVel[0];
  params_.pourVel[1] = vessel.spoutVel[1];
  params_.pourVel[2] = vessel.spoutVel[2];
  params_.pourVel[3] = vessel.pourRadius;

  params_.zeroGTarget[0] = vessel.centerX;
  params_.zeroGTarget[1] = vessel.innerTopY + 0.050f;
  params_.zeroGTarget[2] = vessel.centerZ;
  params_.zeroGTarget[3] = 0.0f;

  params_.counts[0] = numParticles_;
  params_.counts[1] = densityRes_;
  params_.counts[2] = 0u;

  switch (preset) {
    case FluidPreset::Water:
      params_.gravity[0] = 0.0f; params_.gravity[1] = -9.81f; params_.gravity[2] = 0.0f; params_.gravity[3] = 0.0026f;
      params_.rheology[0] = 0.001f; params_.rheology[1] = 0.001f; params_.rheology[2] = 1.0f; params_.rheology[3] = 1.0f;
      params_.surface[0] = 0.025f; params_.surface[1] = 0.08f; params_.surface[2] = 0.02f; params_.surface[3] = 0.998f;
      break;
    case FluidPreset::WholeBlood:
      params_.gravity[0] = 0.0f; params_.gravity[1] = -9.81f; params_.gravity[2] = 0.0f; params_.gravity[3] = 0.0026f;
      params_.rheology[0] = 0.056f; params_.rheology[1] = 0.0035f; params_.rheology[2] = 3.313f; params_.rheology[3] = 0.3568f;
      params_.surface[0] = 0.16f; params_.surface[1] = 0.11f; params_.surface[2] = 0.08f; params_.surface[3] = 0.995f;
      break;
    case FluidPreset::Honey:
      params_.gravity[0] = 0.0f; params_.gravity[1] = -9.81f; params_.gravity[2] = 0.0f; params_.gravity[3] = 0.0026f;
      params_.rheology[0] = 6.50f; params_.rheology[1] = 4.50f; params_.rheology[2] = 0.4f; params_.rheology[3] = 0.92f;
      params_.surface[0] = 0.90f; params_.surface[1] = 0.22f; params_.surface[2] = 0.35f; params_.surface[3] = 0.955f;
      break;
    case FluidPreset::MucusGel:
      params_.gravity[0] = 0.0f; params_.gravity[1] = -9.81f; params_.gravity[2] = 0.0f; params_.gravity[3] = 0.0026f;
      params_.rheology[0] = 2.80f; params_.rheology[1] = 0.08f; params_.rheology[2] = 4.2f; params_.rheology[3] = 0.28f;
      params_.surface[0] = 0.80f; params_.surface[1] = 0.45f; params_.surface[2] = 0.40f; params_.surface[3] = 0.968f;
      break;
    case FluidPreset::ZeroGWater:
      params_.gravity[0] = 0.0f; params_.gravity[1] = 0.0f; params_.gravity[2] = 0.0f; params_.gravity[3] = 0.0026f;
      params_.rheology[0] = 0.001f; params_.rheology[1] = 0.001f; params_.rheology[2] = 1.0f; params_.rheology[3] = 1.0f;
      params_.surface[0] = 0.08f; params_.surface[1] = 0.36f; params_.surface[2] = 0.0f; params_.surface[3] = 0.992f;
      params_.zeroGTarget[3] = 24.0f;
      break;
  }

  // Place particles on an overlap-free regular jittered 3D lattice (dx = 4.3 mm)
  // so initial PBF pressure is strictly hydrostatic (zero initial explosion!).
  std::vector<GpuFluidParticle> initPts(numParticles_);
  uint32_t rng = 777123u + static_cast<uint32_t>(preset) * 9973u;
  constexpr float kDx = 0.0043f;
  uint32_t idx = 0u;

  if (preset == FluidPreset::ZeroGWater) {
    const float cx = params_.zeroGTarget[0];
    const float cy = params_.zeroGTarget[1];
    const float cz = params_.zeroGTarget[2];
    const float rOrb = 0.033f;
    for (float y = -rOrb; y <= rOrb && idx < numParticles_; y += kDx) {
      for (float z = -rOrb; z <= rOrb && idx < numParticles_; z += kDx) {
        for (float x = -rOrb; x <= rOrb && idx < numParticles_; x += kDx) {
          // Slightly ellipsoidal starting shape that oscillates & coalesces under 0-G surface tension
          const float e = (x * x) / (rOrb * rOrb * 1.15f) + (y * y) / (rOrb * rOrb * 0.88f) + (z * z) / (rOrb * rOrb);
          if (e <= 1.0f) {
            auto& pt = initPts[idx++];
            pt.pos[0] = cx + x + (randF(rng) - 0.5f) * 0.0005f;
            pt.pos[1] = cy + y + (randF(rng) - 0.5f) * 0.0005f;
            pt.pos[2] = cz + z + (randF(rng) - 0.5f) * 0.0005f;
            pt.pos[3] = 1.0f;
            pt.predPos[0] = pt.pos[0]; pt.predPos[1] = pt.pos[1]; pt.predPos[2] = pt.pos[2];
            pt.vel[0] = -z * 0.05f;
            pt.vel[1] = 0.0f;
            pt.vel[2] = x * 0.05f;
            pt.aux[3] = 0.0f;
          }
        }
      }
    }
    // Unused trailing particles remain permanently dormant (spawnTime = 9999s)
    for (; idx < numParticles_; ++idx) {
      initPts[idx].pos[3] = 0.0f;
      initPts[idx].aux[3] = 9999.0f;
    }
  } else {
    // 1. Calm hydrostatic settled liquid pool inside glass tumbler (exact 4.3 mm lattice, ~46% full)
    const float yMin = vessel.innerBottomY + 0.0028f;
    const float fillFrac = (preset == FluidPreset::Honey || preset == FluidPreset::MucusGel) ? 0.42f : 0.48f;
    const float yMax = vessel.innerBottomY + (vessel.innerTopY - vessel.innerBottomY) * fillFrac;
    const uint32_t maxPool = static_cast<uint32_t>(numParticles_ * 0.72f);

    for (float y = yMin; y <= yMax && idx < maxPool; y += kDx) {
      const float t = (y - vessel.innerBottomY) / std::max(1e-4f, vessel.innerTopY - vessel.innerBottomY);
      const float rLim = (vessel.innerBottomR + (vessel.innerTopR - vessel.innerBottomR) * t) - 0.0024f;
      for (float z = -rLim; z <= rLim && idx < maxPool; z += kDx) {
        for (float x = -rLim; x <= rLim && idx < maxPool; x += kDx) {
          if (x * x + z * z <= rLim * rLim) {
            auto& pt = initPts[idx++];
            pt.pos[0] = vessel.centerX + x + (randF(rng) - 0.5f) * 0.0003f;
            pt.pos[1] = y + (randF(rng) - 0.5f) * 0.0003f;
            pt.pos[2] = vessel.centerZ + z + (randF(rng) - 0.5f) * 0.0003f;
            pt.pos[3] = 1.0f;
            pt.predPos[0] = pt.pos[0]; pt.predPos[1] = pt.pos[1]; pt.predPos[2] = pt.pos[2];
            pt.aux[3] = 0.0f;
          }
        }
      }
    }

    // 2. Graceful slender laminar pouring stream entering cleanly into the center of the glass
    const uint32_t maxStream = std::min<uint32_t>(numParticles_ - idx, 1050u);
    const float streamR = (preset == FluidPreset::Honey) ? 0.0046f
                        : (preset == FluidPreset::MucusGel) ? 0.0054f
                        : 0.0036f;
    const float vScale = (preset == FluidPreset::Honey) ? 0.68f
                       : (preset == FluidPreset::MucusGel) ? 0.74f
                       : 1.0f;
    const uint32_t perSlice = 5u;
    const uint32_t numSlices = std::max(1u, maxStream / perSlice);
    const float totalPourDuration = 0.44f;

    for (uint32_t s = 0; s < maxStream; ++s) {
      const uint32_t slice = s / perSlice;
      const uint32_t ringIdx = s % perSlice;
      float rx = 0.0f, rz = 0.0f;
      if (ringIdx > 0u) {
        const float ang = static_cast<float>(ringIdx - 1u) * (6.2831853f / 4.0f) + static_cast<float>(slice) * 0.65f;
        rx = std::cos(ang) * streamR * 0.75f;
        rz = std::sin(ang) * streamR * 0.75f;
      }
      auto& pt = initPts[idx++];
      pt.pos[0] = vessel.spoutPos[0] + rx;
      pt.pos[1] = vessel.spoutPos[1];
      pt.pos[2] = vessel.spoutPos[2] + rz;
      pt.pos[3] = 0.0f;
      pt.predPos[0] = pt.pos[0]; pt.predPos[1] = pt.pos[1]; pt.predPos[2] = pt.pos[2];
      pt.vel[0] = vessel.spoutVel[0] * vScale;
      pt.vel[1] = vessel.spoutVel[1] * vScale;
      pt.vel[2] = vessel.spoutVel[2] * vScale;
      pt.aux[3] = (static_cast<float>(slice) / static_cast<float>(numSlices)) * totalPourDuration;
    }
    // Remaining buffer slots stay dormant (zero overflow!)
    for (; idx < numParticles_; ++idx) {
      initPts[idx].pos[3] = 0.0f;
      initPts[idx].aux[3] = 9999.0f;
    }
  }

  ctx_->writeBuffer(particlesBuf_, 0u, initPts.data(), initPts.size() * sizeof(GpuFluidParticle));
  ctx_->writeBuffer(paramsBuf_, 0u, &params_, sizeof(params_));
  return updateDensityField();
}

bool FluidSimulator::step(uint32_t substeps, uint32_t pbfIterations) {
  if (!ctx_ || !bg_ || substeps == 0u) return false;
  const uint32_t totalCells = params_.gridDims[0] * params_.gridDims[1] * params_.gridDims[2];
  const uint32_t wgCells = (totalCells + 63u) / 64u;
  const uint32_t wgPts = (numParticles_ + 63u) / 64u;

  for (uint32_t s = 0; s < substeps; ++s) {
    params_.pour[3] += params_.gravity[3];
    params_.counts[2] += 1u;
    ctx_->writeBuffer(paramsBuf_, 0u, &params_, sizeof(params_));

    WGPUCommandEncoderDescriptor ed{};
    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);

    auto dispatch = [&](WGPUComputePipeline pipe, uint32_t wx, uint32_t wy = 1u, uint32_t wz = 1u) {
      WGPUComputePassDescriptor pd{};
      WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &pd);
      wgpuComputePassEncoderSetPipeline(pass, pipe);
      wgpuComputePassEncoderSetBindGroup(pass, 0u, bg_, 0u, nullptr);
      wgpuComputePassEncoderDispatchWorkgroups(pass, wx, wy, wz);
      wgpuComputePassEncoderEnd(pass);
      wgpuComputePassEncoderRelease(pass);
    };

    dispatch(clearGridPipe_, wgCells);
    dispatch(predictBinPipe_, wgPts);
    for (uint32_t it = 0; it < pbfIterations; ++it) {
      dispatch(solveLambdaPipe_, wgPts);
      dispatch(computeDeltaPipe_, wgPts);
      dispatch(applyDeltaPipe_, wgPts);
    }
    dispatch(updateVelViscPipe_, wgPts);

    WGPUCommandBufferDescriptor cbd{};
    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
    wgpuCommandEncoderRelease(enc);
    ctx_->submitAndWait(cmd);
    wgpuCommandBufferRelease(cmd);
  }

  return updateDensityField();
}

bool FluidSimulator::updateDensityField() {
  if (!ctx_ || !bg_) return false;
  const uint32_t totalCells = params_.gridDims[0] * params_.gridDims[1] * params_.gridDims[2];
  const uint32_t wgCells = (totalCells + 63u) / 64u;
  const uint32_t wgPts = (numParticles_ + 63u) / 64u;
  const uint32_t wgVol = (densityRes_ + 3u) / 4u;

  FluidSimParams zeroDt = params_;
  zeroDt.gravity[3] = 0.0f;
  ctx_->writeBuffer(paramsBuf_, 0u, &zeroDt, sizeof(zeroDt));

  WGPUCommandEncoderDescriptor ed{};
  WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);

  auto dispatch = [&](WGPUComputePipeline pipe, uint32_t wx, uint32_t wy = 1u, uint32_t wz = 1u) {
    WGPUComputePassDescriptor pd{};
    WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &pd);
    wgpuComputePassEncoderSetPipeline(pass, pipe);
    wgpuComputePassEncoderSetBindGroup(pass, 0u, bg_, 0u, nullptr);
    wgpuComputePassEncoderDispatchWorkgroups(pass, wx, wy, wz);
    wgpuComputePassEncoderEnd(pass);
    wgpuComputePassEncoderRelease(pass);
  };

  dispatch(clearGridPipe_, wgCells);
  dispatch(predictBinPipe_, wgPts);
  dispatch(splatDensityPipe_, wgVol, wgVol, wgVol);
  dispatch(smoothDensityPipe_, wgVol, wgVol, wgVol);

  WGPUCommandBufferDescriptor cbd{};
  WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
  wgpuCommandEncoderRelease(enc);
  ctx_->submitAndWait(cmd);
  wgpuCommandBufferRelease(cmd);

  ctx_->writeBuffer(paramsBuf_, 0u, &params_, sizeof(params_));
  return ctx_->lastError().empty();
}

bool FluidSimulator::readbackParticles(std::vector<GpuFluidParticle>& out) const {
  if (!ctx_ || !particlesBuf_) return false;
  out.resize(numParticles_);
  return ctx_->readbackBuffer(particlesBuf_, out.size() * sizeof(GpuFluidParticle), out.data());
}

bool FluidSimulator::readbackDensityField(std::vector<float>& out) const {
  if (!ctx_ || !densityBuf_) return false;
  out.resize(static_cast<size_t>(densityRes_) * densityRes_ * densityRes_);
  return ctx_->readbackBuffer(densityBuf_, out.size() * sizeof(float), out.data());
}

}  // namespace fs::fluids
