// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <cstdio>
#include <vector>

#include "fluids/fluid_sim.h"

namespace {

struct SimStats {
  uint32_t activeCount = 0;
  float meanSpeed = 0.0f;
  float meanY = 0.0f;
  float meanMuEff = 0.0f;
  float maxDensity = 0.0f;
  bool anyNaN = false;
};

SimStats measure(fs::fluids::FluidSimulator& sim) {
  std::vector<fs::fluids::GpuFluidParticle> pts;
  std::vector<float> field;
  sim.readbackParticles(pts);
  sim.readbackDensityField(field);
  SimStats st{};
  double sumSpd = 0.0, sumY = 0.0, sumMu = 0.0;
  for (const auto& p : pts) {
    if (!std::isfinite(p.pos[0]) || !std::isfinite(p.pos[1]) || !std::isfinite(p.pos[2]) ||
        !std::isfinite(p.vel[0]) || !std::isfinite(p.vel[1]) || !std::isfinite(p.vel[2])) {
      st.anyNaN = true;
    }
    if (p.pos[3] > 0.5f) {
      st.activeCount++;
      sumSpd += std::sqrt(p.vel[0] * p.vel[0] + p.vel[1] * p.vel[1] + p.vel[2] * p.vel[2]);
      sumY += p.pos[1];
      sumMu += p.aux[1];
    }
  }
  if (st.activeCount > 0u) {
    st.meanSpeed = static_cast<float>(sumSpd / st.activeCount);
    st.meanY = static_cast<float>(sumY / st.activeCount);
    st.meanMuEff = static_cast<float>(sumMu / st.activeCount);
  }
  for (float v : field) {
    if (v > st.maxDensity) st.maxDensity = v;
  }
  return st;
}

}  // namespace

int main() {
  using namespace fs::fluids;

  fs::wgpu::Context ctx;
  if (!ctx.init(true)) {
    std::fprintf(stderr, "FAIL: WebGPU init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }

  FluidSimulator sim;
  if (!sim.init(ctx, 2048u, 48u)) {
    std::fprintf(stderr, "FAIL: FluidSimulator::init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }

  // 1. Water preset: fast pour, low viscosity, non-zero 3D density field
  sim.reset(FluidPreset::Water);
  if (!sim.step(60u, 3u)) {
    std::fprintf(stderr, "FAIL: Water step failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  const auto water = measure(sim);

  // 2. Honey preset: high Carreau-Yasuda viscosity -> strictly higher muEff & lower mean speed than Water
  sim.reset(FluidPreset::Honey);
  if (!sim.step(60u, 3u)) {
    std::fprintf(stderr, "FAIL: Honey step failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  const auto honey = measure(sim);

  // 3. Whole Blood preset: physiological shear-thinning between Water and Honey
  sim.reset(FluidPreset::WholeBlood);
  if (!sim.step(60u, 3u)) {
    std::fprintf(stderr, "FAIL: WholeBlood step failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  const auto blood = measure(sim);

  // 4. Zero-G Water Orb preset: stays levitating above glass rim (meanY > 0.14 m)
  sim.reset(FluidPreset::ZeroGWater);
  if (!sim.step(60u, 3u)) {
    std::fprintf(stderr, "FAIL: ZeroGWater step failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  const auto zeroG = measure(sim);

  std::printf("Water:      active=%u meanSpd=%.4f meanY=%.4f muEff=%.4f maxDens=%.2f\n",
              water.activeCount, water.meanSpeed, water.meanY, water.meanMuEff, water.maxDensity);
  std::printf("WholeBlood: active=%u meanSpd=%.4f meanY=%.4f muEff=%.4f maxDens=%.2f\n",
              blood.activeCount, blood.meanSpeed, blood.meanY, blood.meanMuEff, blood.maxDensity);
  std::printf("Honey:      active=%u meanSpd=%.4f meanY=%.4f muEff=%.4f maxDens=%.2f\n",
              honey.activeCount, honey.meanSpeed, honey.meanY, honey.meanMuEff, honey.maxDensity);
  std::printf("ZeroGWater: active=%u meanSpd=%.4f meanY=%.4f muEff=%.4f maxDens=%.2f\n",
              zeroG.activeCount, zeroG.meanSpeed, zeroG.meanY, zeroG.meanMuEff, zeroG.maxDensity);

  if (water.anyNaN || blood.anyNaN || honey.anyNaN || zeroG.anyNaN) {
    std::fprintf(stderr, "FAIL: NaN detected in particle state\n");
    return 1;
  }
  if (water.maxDensity < 0.8f || honey.maxDensity < 0.8f || zeroG.maxDensity < 0.8f) {
    std::fprintf(stderr, "FAIL: 3D density field is unexpectedly empty\n");
    return 1;
  }
  if (!(honey.meanMuEff > blood.meanMuEff && blood.meanMuEff > water.meanMuEff)) {
    std::fprintf(stderr, "FAIL: expected muEff ordering Honey > Blood > Water\n");
    return 1;
  }
  if (!(honey.meanSpeed < water.meanSpeed)) {
    std::fprintf(stderr, "FAIL: expected viscous Honey meanSpeed (%.4f) < Water (%.4f)\n",
                 honey.meanSpeed, water.meanSpeed);
    return 1;
  }
  if (!(zeroG.meanY > 0.145f && water.meanY < 0.12f)) {
    std::fprintf(stderr, "FAIL: expected Zero-G orb levitation (%.4f > 0.145) vs 1-G settled water (%.4f < 0.12)\n",
                 zeroG.meanY, water.meanY);
    return 1;
  }

  std::printf("pe_fluids Carreau-Yasuda rheology + 0-G microgravity + 3D density splat PASSED.\n");
  return 0;
}
