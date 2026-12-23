// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine 3D Variable-Viscosity Fluid Engine (`pe_fluids`).
 *
 * WebGPU compute Position-Based Fluids (PBF) solver with:
 *   - Non-Newtonian Carreau-Yasuda shear-rate-dependent viscosity (supports Newtonian Water,
 *     human physiological Whole Blood, high-viscosity Honey, and viscoelastic Mucus/Gel).
 *   - Akinci surface tension / cohesion & glass-wall capillary adhesion.
 *   - Continuous gravity control (1-G terrestrial pouring <-> 0-G microgravity orb formation).
 *   - Direct GPU 64^3 metaball density field splatting for zero-copy dielectric ray tracing
 *     and caustic photon refraction inside `pe_gi` (`QuasiRayRenderer`).
 */
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "webgpu/wgpu_context.h"

namespace fs::fluids {

enum class FluidPreset : uint32_t {
  Water = 0u,
  WholeBlood = 1u,
  Honey = 2u,
  MucusGel = 3u,
  ZeroGWater = 4u,
};

struct FluidOpticalProps {
  float ior = 1.333f;
  std::array<float, 3> absorption{0.45f, 0.06f, 0.02f};
  float scatterStrength = 0.0f;
  std::array<float, 3> scatterColor{0.80f, 0.92f, 1.0f};
  float roughness = 0.015f;
  float isoThreshold = 0.42f;
};

struct FluidVesselSpec {
  float centerX = 0.0f;
  float centerZ = 0.0f;
  float innerBottomY = 0.016f;  // Thick glass base rests on y = 0 countertop
  float innerTopY = 0.128f;
  float innerBottomR = 0.032f;
  float innerTopR = 0.040f;
  float counterY = 0.0f;
  std::array<float, 3> spoutPos{0.052f, 0.215f, 0.012f};
  std::array<float, 3> spoutVel{-0.26f, -0.45f, -0.05f};
  float pourRadius = 0.0055f;
};

struct alignas(16) GpuFluidParticle {
  float pos[4]{};      // xyz world position, w = active (1.0) or queued (0.0)
  float predPos[4]{};  // xyz PBF predicted position, w = density
  float vel[4]{};      // xyz velocity, w = PBF lambda
  float aux[4]{};      // x = shearRate (1/s), y = muEff (Pa*s), z = curvature, w = spawnTime
};
static_assert(sizeof(GpuFluidParticle) == 64);

struct alignas(16) FluidSimParams {
  float domainMin[4]{-0.085f, 0.0f, -0.085f, 0.0095f};  // xyz, w = smoothing radius h
  float domainMax[4]{0.085f, 0.255f, 0.085f, 1000.0f};  // xyz, w = rest density rho0
  float gravity[4]{0.0f, -9.81f, 0.0f, 0.003f};         // xyz, w = substep dt
  float rheology[4]{0.001f, 0.001f, 1.0f, 1.0f};        // mu0, muInf, cyLambda, cyN
  float surface[4]{0.02f, 0.072f, 0.02f, 0.999f};       // xsphBase, surfaceTension, wallAdhesion, velDamp
  float vesselA[4]{0.0f, 0.0f, 0.016f, 0.128f};         // centerX, centerZ, innerBottomY, innerTopY
  float vesselB[4]{0.032f, 0.040f, 0.0f, 0.0f};         // innerBottomR, innerTopR, counterY, zeroGMode
  float pour[4]{0.052f, 0.215f, 0.012f, 0.0f};          // spout xyz, w = simTime
  float pourVel[4]{-0.26f, -0.45f, -0.05f, 0.0055f};    // initial pour velocity xyz, w = streamRadius
  uint32_t gridDims[4]{24u, 36u, 24u, 32u};             // hashX, hashY, hashZ, maxPerCell
  uint32_t counts[4]{6144u, 64u, 0u, 0u};               // numParticles, densityRes, stepIndex, flags
  float zeroGTarget[4]{0.0f, 0.172f, 0.0f, 0.0f};       // 0-G orb center xyz, w = cohesion pull
};
static_assert(sizeof(FluidSimParams) == 192);

/// Returns physically motivated optical constants for `pe_gi` dielectric & volumetric shading.
FluidOpticalProps presetOpticalProps(FluidPreset preset);

/// Returns canonical preset name (`water`, `blood`, `honey`, `mucus`, `zero_g`).
const char* presetName(FluidPreset preset);

class FluidSimulator {
 public:
  FluidSimulator() = default;
  ~FluidSimulator();
  FluidSimulator(const FluidSimulator&) = delete;
  FluidSimulator& operator=(const FluidSimulator&) = delete;

  bool init(
      const fs::wgpu::Context& ctx, uint32_t numParticles = 6144u, uint32_t densityRes = 64u,
      const std::string& shaderDir = PE_FLUIDS_SHADER_DIR);
  void shutdown();

  /// Resets particles, rheology, and gravity to the requested preset & vessel geometry.
  bool reset(FluidPreset preset, const FluidVesselSpec& vessel = FluidVesselSpec{});

  /// Advances GPU PBF physics by `substeps` iterations and updates the 3D density scalar field.
  bool step(uint32_t substeps = 1u, uint32_t pbfIterations = 4u);

  /// Updates only the 3D metaball density field from current particle positions.
  bool updateDensityField();

  [[nodiscard]] WGPUBuffer densityFieldBuffer() const noexcept { return densityBuf_; }
  [[nodiscard]] uint32_t densityRes() const noexcept { return densityRes_; }
  [[nodiscard]] uint32_t particleCount() const noexcept { return numParticles_; }
  [[nodiscard]] const FluidSimParams& params() const noexcept { return params_; }
  [[nodiscard]] FluidPreset preset() const noexcept { return preset_; }

  bool readbackParticles(std::vector<GpuFluidParticle>& out) const;
  bool readbackDensityField(std::vector<float>& out) const;

 private:
  const fs::wgpu::Context* ctx_ = nullptr;
  uint32_t numParticles_ = 0u;
  uint32_t densityRes_ = 64u;
  FluidPreset preset_ = FluidPreset::Water;
  FluidSimParams params_{};

  WGPUBuffer paramsBuf_ = nullptr;
  WGPUBuffer particlesBuf_ = nullptr;
  WGPUBuffer deltaPosBuf_ = nullptr;
  WGPUBuffer cellCountBuf_ = nullptr;
  WGPUBuffer cellIndicesBuf_ = nullptr;
  WGPUBuffer densityRawBuf_ = nullptr;
  WGPUBuffer densityBuf_ = nullptr;

  WGPUComputePipeline clearGridPipe_ = nullptr;
  WGPUComputePipeline predictBinPipe_ = nullptr;
  WGPUComputePipeline solveLambdaPipe_ = nullptr;
  WGPUComputePipeline computeDeltaPipe_ = nullptr;
  WGPUComputePipeline applyDeltaPipe_ = nullptr;
  WGPUComputePipeline updateVelViscPipe_ = nullptr;
  WGPUComputePipeline splatDensityPipe_ = nullptr;
  WGPUComputePipeline smoothDensityPipe_ = nullptr;
  WGPUBindGroup bg_ = nullptr;
};

}  // namespace fs::fluids
