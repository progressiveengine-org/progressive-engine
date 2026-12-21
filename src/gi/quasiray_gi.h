// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine QuasiRay++ Global Illumination Renderer (`pe_gi`).
 *
 * Four-pass WebGPU compute pipeline porting and extending jordan-gibbs/QuasiRay (MIT)
 * into C++26 Progressive Engine:
 *   Pass 1 (`surfel_update.wgsl`): Multi-bounce irradiance update on mesh-bound barycentric surfels.
 *   Pass 2 (`caustic_splat.wgsl`): Refracted glass + live 3D fluid photon caustic map splat & filter.
 *   Pass 3 (`quasiray_trace.wgsl`): Two-level TLAS/BLAS hybrid ray tracer with 3-layer nested
 *       dielectrics, Beer-Lambert absorption, turbid fluid scattering, Poly Haven PBR textures,
 *       surfel GI lookup, and irradiance demodulation.
 *   Pass 4 (`sss_tonemap.wgsl`): QuasiRay 15-tap 3D Euclidean RGB dipole separable SSS blur
 *       (with thin-wall normal guard) + ACES Filmic tone mapping.
 */
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "gi/bvh.h"
#include "webgpu/wgpu_context.h"

namespace fs::gi {

struct alignas(16) RenderParams {
  float camPos[4]{0.0f, 0.35f, 0.65f, 0.65f};          // xyz, w = fovY (rad)
  float camForward[4]{0.0f, -0.35f, -0.93f, 1.777f};   // xyz, w = aspect
  float camRight[4]{1.0f, 0.0f, 0.0f, 0.0f};           // xyz, w = aperture
  float camUp[4]{0.0f, 0.93f, -0.35f, 0.65f};          // xyz, w = focusDist
  float sunDir[4]{0.55f, 0.72f, 0.42f, 0.035f};        // xyz unit toward light, w = light angular radius
  float sunColor[4]{5.2f, 4.7f, 4.0f, 1.15f};          // rgb linear intensity, w = envIntensity
  float fluidMin[4]{-0.12f, 0.0f, -0.12f, 0.32f};      // xyz world AABB min, w = isoThreshold
  float fluidMax[4]{0.12f, 0.28f, 0.12f, 1.333f};      // xyz world AABB max, w = fluidIor
  float fluidAbsorption[4]{0.45f, 0.06f, 0.02f, 0.0f}; // rgb sigma_a (1/m), w = scatterStrength
  float fluidScatterColor[4]{0.8f, 0.9f, 1.0f, 0.01f}; // rgb in-scatter albedo, w = fluidRoughness
  float causticBounds[4]{-0.45f, -0.45f, 0.90f, 0.90f};// minX, minZ, sizeX, sizeZ
  float causticYAndMeta[4]{0.0f, 1.0f, 1.05f, 1.0f};   // counterY, causticIntensity, exposure, sssScale
  uint32_t dims[4]{1280u, 720u, 0u, 16u};              // width, height, frameIndex, totalFrames
  uint32_t counts[4]{0u, 64u, 512u, 0u};               // numSurfels, fluidGridRes, causticRes, flags
  float glassBoundsMin[4]{-0.08f, 0.0f, -0.08f, 262144.0f};  // xyz min, w = photonCount
  float glassBoundsMax[4]{0.08f, 0.24f, 0.08f, 0.0f};        // xyz max, w = fluidEnabled (1/0)
};
static_assert(sizeof(RenderParams) == 256);

struct CameraSpec {
  std::array<float, 3> eye{0.0f, 0.34f, 0.56f};
  std::array<float, 3> target{0.0f, 0.11f, 0.0f};
  std::array<float, 3> up{0.0f, 1.0f, 0.0f};
  float fovYDeg = 38.0f;
  float aperture = 0.0f;
};

struct TextureLayer {
  uint32_t width = 0u;
  uint32_t height = 0u;
  std::vector<uint8_t> rgba;  // tightly packed RGBA8Unorm
};

struct HdriImage {
  uint32_t width = 0u;
  uint32_t height = 0u;
  std::vector<float> rgba;  // tightly packed linear RGBA32Float
};

/// Loads a Radiance `.hdr` (RGBE) equirectangular environment map into linear RGBA32Float.
bool loadRadianceHdr(const std::string& path, HdriImage& out);

/// Generates a warm procedural sunlit kitchen studio HDRI fallback when offline.
HdriImage makeProceduralKitchenHdri(uint32_t width = 512u, uint32_t height = 256u);

class QuasiRayRenderer {
 public:
  QuasiRayRenderer() = default;
  ~QuasiRayRenderer();
  QuasiRayRenderer(const QuasiRayRenderer&) = delete;
  QuasiRayRenderer& operator=(const QuasiRayRenderer&) = delete;

  bool init(
      const fs::wgpu::Context& ctx, uint32_t width, uint32_t height,
      const std::string& shaderDir = PE_GI_SHADER_DIR);
  void shutdown();

  /// Uploads unified TLAS/BLAS scene buffers and mesh-bound barycentric surfels to the GPU.
  bool uploadScene(const PackedScene& scene);

  /// Updates only GPU surfels & instance transforms (fast path after mesh deformation / motion).
  void updateDynamicTransformsAndSurfels(const PackedScene& scene);

  /// Uploads equirectangular HDRI environment texture (`RGBA32Float`).
  bool uploadHdri(const HdriImage& hdri);

  /// Uploads a unified 2D texture array (`atlasSize x atlasSize`, `RGBA8Unorm`, auto-resized if needed).
  bool uploadTextureAtlas(const std::vector<TextureLayer>& layers, uint32_t atlasSize = 512u);

  /// Binds an external GPU fluid density buffer (`gridRes^3` floats) produced by `pe_fluids`.
  void setFluidFieldBuffer(WGPUBuffer fluidDensityBuf, uint32_t gridRes);

  /// Runs Pass 1 (surfel GI update, `iterations` bounces) + Pass 2 (photon caustics) +
  /// Pass 3 (`samplesPerPixel` progressive accumulated rays) + Pass 4 (QuasiRay SSS + ACES tonemap).
  bool renderFrame(
      const CameraSpec& cam, RenderParams params, uint32_t surfelPasses = 6u,
      uint32_t samplesPerPixel = 16u);

  /// Reads back the final tone-mapped sRGB `RGBA8` image (`width * height * 4` bytes).
  bool readbackRgba8(std::vector<uint8_t>& outRgba) const;

  [[nodiscard]] uint32_t width() const noexcept { return width_; }
  [[nodiscard]] uint32_t height() const noexcept { return height_; }

 private:
  bool createPipelines(const std::string& shaderDir);
  void ensureDefaultTextures();
  void rebuildBindGroups();

  const fs::wgpu::Context* ctx_ = nullptr;
  uint32_t width_ = 0u;
  uint32_t height_ = 0u;
  uint32_t causticRes_ = 512u;
  uint32_t numSurfels_ = 0u;
  uint32_t fluidGridRes_ = 64u;
  bool bindGroupsDirty_ = true;

  // Uniform & scene storage buffers
  WGPUBuffer paramsBuf_ = nullptr;
  WGPUBuffer bvhNodesBuf_ = nullptr;
  WGPUBuffer instancesBuf_ = nullptr;
  WGPUBuffer trianglesBuf_ = nullptr;
  WGPUBuffer materialsBuf_ = nullptr;
  WGPUBuffer surfelsBuf_ = nullptr;
  WGPUBuffer defaultFluidBuf_ = nullptr;
  WGPUBuffer activeFluidBuf_ = nullptr;

  // Caustic buffers (atomic fixed-point accumulation + filtered RGBA32F map)
  WGPUBuffer causticAtomicBuf_ = nullptr;
  WGPUBuffer causticFilteredBuf_ = nullptr;

  // G-buffer (64 bytes/pixel) + ping-pong SSS radiance + final RGBA8 u32 output
  WGPUBuffer gbufferBuf_ = nullptr;
  WGPUBuffer sssTempBuf_ = nullptr;
  WGPUBuffer outputRgbaBuf_ = nullptr;

  // Textures & sampler
  WGPUTexture hdriTex_ = nullptr;
  WGPUTextureView hdriView_ = nullptr;
  WGPUTexture atlasTex_ = nullptr;
  WGPUTextureView atlasView_ = nullptr;
  WGPUSampler linearSampler_ = nullptr;

  // Compute pipelines & layouts
  WGPUComputePipeline surfelPipe_ = nullptr;
  WGPUComputePipeline causticClearPipe_ = nullptr;
  WGPUComputePipeline causticSplatPipe_ = nullptr;
  WGPUComputePipeline causticFilterPipe_ = nullptr;
  WGPUComputePipeline tracePipe_ = nullptr;
  WGPUComputePipeline sssHorizPipe_ = nullptr;
  WGPUComputePipeline sssVertTonemapPipe_ = nullptr;

  WGPUBindGroup surfelBg_ = nullptr;
  WGPUBindGroup causticBg_ = nullptr;
  WGPUBindGroup traceBg0_ = nullptr;
  WGPUBindGroup traceBg1_ = nullptr;
  WGPUBindGroup sssBg_ = nullptr;
};

}  // namespace fs::gi
