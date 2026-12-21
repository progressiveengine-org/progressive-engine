// SPDX-License-Identifier: AGPL-3.0-only
#include "gi/quasiray_gi.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

namespace fs::gi {

namespace {

std::string readTextFile(const std::string& path) {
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

void releaseBg(WGPUBindGroup& bg) {
  if (bg) {
    wgpuBindGroupRelease(bg);
    bg = nullptr;
  }
}

void releasePipe(WGPUComputePipeline& p) {
  if (p) {
    wgpuComputePipelineRelease(p);
    p = nullptr;
  }
}

inline std::array<float, 3> norm3(std::array<float, 3> v) {
  const float l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (l < 1e-8f) return {0.0f, 1.0f, 0.0f};
  return {v[0] / l, v[1] / l, v[2] / l};
}

inline std::array<float, 3> cross3(std::array<float, 3> a, std::array<float, 3> b) {
  return {
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  };
}

// Resizes RGBA8 image with bilinear interpolation to target square size.
std::vector<uint8_t> resizeRgba8(const TextureLayer& src, uint32_t dstW, uint32_t dstH) {
  std::vector<uint8_t> out(static_cast<size_t>(dstW) * dstH * 4u, 255u);
  if (src.width == 0u || src.height == 0u || src.rgba.size() < static_cast<size_t>(src.width) * src.height * 4u) {
    return out;
  }
  if (src.width == dstW && src.height == dstH) {
    std::memcpy(out.data(), src.rgba.data(), out.size());
    return out;
  }
  for (uint32_t y = 0; y < dstH; ++y) {
    const float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(dstH) * static_cast<float>(src.height) - 0.5f;
    const int y0 = std::clamp(static_cast<int>(std::floor(v)), 0, static_cast<int>(src.height) - 1);
    const int y1 = std::min(y0 + 1, static_cast<int>(src.height) - 1);
    const float fy = std::clamp(v - static_cast<float>(y0), 0.0f, 1.0f);
    for (uint32_t x = 0; x < dstW; ++x) {
      const float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(dstW) * static_cast<float>(src.width) - 0.5f;
      const int x0 = std::clamp(static_cast<int>(std::floor(u)), 0, static_cast<int>(src.width) - 1);
      const int x1 = std::min(x0 + 1, static_cast<int>(src.width) - 1);
      const float fx = std::clamp(u - static_cast<float>(x0), 0.0f, 1.0f);
      const size_t i00 = (static_cast<size_t>(y0) * src.width + static_cast<size_t>(x0)) * 4u;
      const size_t i10 = (static_cast<size_t>(y0) * src.width + static_cast<size_t>(x1)) * 4u;
      const size_t i01 = (static_cast<size_t>(y1) * src.width + static_cast<size_t>(x0)) * 4u;
      const size_t i11 = (static_cast<size_t>(y1) * src.width + static_cast<size_t>(x1)) * 4u;
      const size_t dstIdx = (static_cast<size_t>(y) * dstW + x) * 4u;
      for (int c = 0; c < 4; ++c) {
        const float a = static_cast<float>(src.rgba[i00 + c]) * (1.0f - fx) + static_cast<float>(src.rgba[i10 + c]) * fx;
        const float b = static_cast<float>(src.rgba[i01 + c]) * (1.0f - fx) + static_cast<float>(src.rgba[i11 + c]) * fx;
        const float val = a * (1.0f - fy) + b * fy;
        out[dstIdx + c] = static_cast<uint8_t>(std::clamp(val + 0.5f, 0.0f, 255.0f));
      }
    }
  }
  return out;
}

WGPUBindGroupLayoutEntry bufEntry(uint32_t binding, WGPUBufferBindingType type) {
  WGPUBindGroupLayoutEntry e{};
  e.binding = binding;
  e.visibility = WGPUShaderStage_Compute;
  e.buffer.type = type;
  return e;
}

WGPUBindGroupEntry bufBind(uint32_t binding, WGPUBuffer buf) {
  WGPUBindGroupEntry e{};
  e.binding = binding;
  e.buffer = buf;
  e.offset = 0u;
  e.size = WGPU_WHOLE_SIZE;
  return e;
}

}  // namespace

bool loadRadianceHdr(const std::string& path, HdriImage& out) {
  std::ifstream f(path, std::ios::in | std::ios::binary);
  if (!f) return false;

  std::string line;
  if (!std::getline(f, line)) return false;
  if (line.rfind("#?RADIANCE", 0) != 0 && line.rfind("#?RGBE", 0) != 0) return false;

  // Read header lines until blank line
  while (std::getline(f, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) break;
  }

  // Resolution line: e.g. "-Y 512 +X 1024"
  if (!std::getline(f, line)) return false;
  int h = 0, w = 0;
  if (std::sscanf(line.c_str(), "-Y %d +X %d", &h, &w) != 2 || w <= 0 || h <= 0) {
    return false;
  }

  out.width = static_cast<uint32_t>(w);
  out.height = static_cast<uint32_t>(h);
  out.rgba.assign(static_cast<size_t>(w) * h * 4u, 1.0f);

  std::vector<uint8_t> scanline(static_cast<size_t>(w) * 4u);
  for (int y = 0; y < h; ++y) {
    uint8_t hdr[4]{};
    if (!f.read(reinterpret_cast<char*>(hdr), 4)) return false;

    if (hdr[0] == 2 && hdr[1] == 2 && (hdr[2] & 0x80) == 0 &&
        ((static_cast<int>(hdr[2]) << 8) | hdr[3]) == w) {
      // Adaptive RLE scanline
      for (int ch = 0; ch < 4; ++ch) {
        int x = 0;
        while (x < w) {
          uint8_t code = 0;
          if (!f.read(reinterpret_cast<char*>(&code), 1)) return false;
          if (code > 128) {
            const int run = code - 128;
            uint8_t val = 0;
            if (!f.read(reinterpret_cast<char*>(&val), 1)) return false;
            for (int i = 0; i < run && x < w; ++i, ++x) {
              scanline[static_cast<size_t>(x) * 4u + ch] = val;
            }
          } else {
            const int count = code;
            for (int i = 0; i < count && x < w; ++i, ++x) {
              uint8_t val = 0;
              if (!f.read(reinterpret_cast<char*>(&val), 1)) return false;
              scanline[static_cast<size_t>(x) * 4u + ch] = val;
            }
          }
        }
      }
    } else {
      // Uncompressed scanline fallback
      scanline[0] = hdr[0]; scanline[1] = hdr[1]; scanline[2] = hdr[2]; scanline[3] = hdr[3];
      if (w > 1) {
        if (!f.read(reinterpret_cast<char*>(scanline.data() + 4), static_cast<std::streamsize>(w - 1) * 4)) {
          return false;
        }
      }
    }

    for (int x = 0; x < w; ++x) {
      const uint8_t r = scanline[static_cast<size_t>(x) * 4u + 0u];
      const uint8_t g = scanline[static_cast<size_t>(x) * 4u + 1u];
      const uint8_t b = scanline[static_cast<size_t>(x) * 4u + 2u];
      const uint8_t e = scanline[static_cast<size_t>(x) * 4u + 3u];
      const size_t dst = (static_cast<size_t>(y) * w + x) * 4u;
      if (e > 0) {
        const float scale = std::ldexp(1.0f, static_cast<int>(e) - 136);
        out.rgba[dst + 0u] = (static_cast<float>(r) + 0.5f) * scale;
        out.rgba[dst + 1u] = (static_cast<float>(g) + 0.5f) * scale;
        out.rgba[dst + 2u] = (static_cast<float>(b) + 0.5f) * scale;
      } else {
        out.rgba[dst + 0u] = out.rgba[dst + 1u] = out.rgba[dst + 2u] = 0.0f;
      }
      out.rgba[dst + 3u] = 1.0f;
    }
  }
  return true;
}

HdriImage makeProceduralKitchenHdri(uint32_t width, uint32_t height) {
  HdriImage img;
  img.width = width;
  img.height = height;
  img.rgba.resize(static_cast<size_t>(width) * height * 4u);
  constexpr float kPi = 3.14159265359f;
  for (uint32_t y = 0; y < height; ++y) {
    const float theta = (static_cast<float>(y) + 0.5f) / static_cast<float>(height) * kPi;
    const float sinT = std::sin(theta);
    const float dy = std::cos(theta);
    for (uint32_t x = 0; x < width; ++x) {
      const float phi = ((static_cast<float>(x) + 0.5f) / static_cast<float>(width) - 0.5f) * 2.0f * kPi;
      const float dx = sinT * std::cos(phi);
      const float dz = sinT * std::sin(phi);

      // Warm cozy daylight kitchen studio: soft ceiling bounce + bright sunlit window + cool fill
      float r = 0.28f + 0.22f * std::max(0.0f, dy);
      float g = 0.27f + 0.23f * std::max(0.0f, dy);
      float b = 0.26f + 0.27f * std::max(0.0f, dy);
      if (dy < 0.0f) {
        r *= 0.45f; g *= 0.40f; b *= 0.35f;
      }
      // Large sunlit kitchen window at (+X, +Y, +Z)
      const float winDot = std::max(0.0f, dx * 0.62f + dy * 0.55f + dz * 0.56f);
      if (winDot > 0.86f) {
        const float w = (winDot - 0.86f) / 0.14f;
        r += 5.5f * w; g += 5.1f * w; b += 4.6f * w;
      }
      // Cool skylight fill window on left (-X, +Y)
      const float fillDot = std::max(0.0f, -dx * 0.72f + dy * 0.58f + dz * 0.38f);
      if (fillDot > 0.88f) {
        const float w = (fillDot - 0.88f) / 0.12f;
        r += 1.6f * w; g += 2.0f * w; b += 2.6f * w;
      }
      const size_t dst = (static_cast<size_t>(y) * width + x) * 4u;
      img.rgba[dst + 0u] = r;
      img.rgba[dst + 1u] = g;
      img.rgba[dst + 2u] = b;
      img.rgba[dst + 3u] = 1.0f;
    }
  }
  return img;
}

QuasiRayRenderer::~QuasiRayRenderer() { shutdown(); }

void QuasiRayRenderer::shutdown() {
  releaseBg(surfelBg_);
  releaseBg(causticBg_);
  releaseBg(traceBg0_);
  releaseBg(traceBg1_);
  releaseBg(sssBg_);

  releasePipe(surfelPipe_);
  releasePipe(causticClearPipe_);
  releasePipe(causticSplatPipe_);
  releasePipe(causticFilterPipe_);
  releasePipe(tracePipe_);
  releasePipe(sssHorizPipe_);
  releasePipe(sssVertTonemapPipe_);

  if (linearSampler_) { wgpuSamplerRelease(linearSampler_); linearSampler_ = nullptr; }
  if (hdriView_) { wgpuTextureViewRelease(hdriView_); hdriView_ = nullptr; }
  if (hdriTex_) { wgpuTextureRelease(hdriTex_); hdriTex_ = nullptr; }
  if (atlasView_) { wgpuTextureViewRelease(atlasView_); atlasView_ = nullptr; }
  if (atlasTex_) { wgpuTextureRelease(atlasTex_); atlasTex_ = nullptr; }

  releaseBuf(paramsBuf_);
  releaseBuf(bvhNodesBuf_);
  releaseBuf(instancesBuf_);
  releaseBuf(trianglesBuf_);
  releaseBuf(materialsBuf_);
  releaseBuf(surfelsBuf_);
  releaseBuf(defaultFluidBuf_);
  activeFluidBuf_ = nullptr;
  releaseBuf(causticAtomicBuf_);
  releaseBuf(causticFilteredBuf_);
  releaseBuf(gbufferBuf_);
  releaseBuf(sssTempBuf_);
  releaseBuf(outputRgbaBuf_);
  ctx_ = nullptr;
}

bool QuasiRayRenderer::init(
    const fs::wgpu::Context& ctx, uint32_t width, uint32_t height, const std::string& shaderDir) {
  shutdown();
  if (!ctx.valid() || width == 0u || height == 0u) return false;
  ctx_ = &ctx;
  width_ = width;
  height_ = height;

  paramsBuf_ = ctx_->createBuffer("gi_params", sizeof(RenderParams),
                                  WGPUBufferUsage_Uniform | WGPUBufferUsage_CopyDst);

  // Default zeroed 64^3 fluid density buffer when no external pe_fluids field is bound
  std::vector<float> zeroFluid(64u * 64u * 64u, 0.0f);
  defaultFluidBuf_ = ctx_->createBufferWithData(
      "gi_default_fluid", zeroFluid.data(), zeroFluid.size() * sizeof(float), WGPUBufferUsage_Storage);
  activeFluidBuf_ = defaultFluidBuf_;
  fluidGridRes_ = 64u;

  const uint64_t causticPixels = static_cast<uint64_t>(causticRes_) * causticRes_;
  causticAtomicBuf_ = ctx_->createBuffer(
      "gi_caustic_atomic", causticPixels * 3u * sizeof(uint32_t), WGPUBufferUsage_Storage);
  causticFilteredBuf_ = ctx_->createBuffer(
      "gi_caustic_filtered", causticPixels * 4u * sizeof(float), WGPUBufferUsage_Storage);

  const uint64_t numPixels = static_cast<uint64_t>(width_) * height_;
  gbufferBuf_ = ctx_->createBuffer("gi_gbuffer", numPixels * 64u, WGPUBufferUsage_Storage);
  sssTempBuf_ = ctx_->createBuffer("gi_sss_temp", numPixels * 16u, WGPUBufferUsage_Storage);
  outputRgbaBuf_ = ctx_->createBuffer(
      "gi_output_rgba", numPixels * sizeof(uint32_t), WGPUBufferUsage_Storage | WGPUBufferUsage_CopySrc);

  WGPUSamplerDescriptor sDesc{};
  sDesc.label = fs::wgpu::strView("gi_linear_sampler");
  sDesc.addressModeU = WGPUAddressMode_Repeat;
  sDesc.addressModeV = WGPUAddressMode_Repeat;
  sDesc.addressModeW = WGPUAddressMode_ClampToEdge;
  sDesc.magFilter = WGPUFilterMode_Linear;
  sDesc.minFilter = WGPUFilterMode_Linear;
  sDesc.mipmapFilter = WGPUMipmapFilterMode_Nearest;
  sDesc.maxAnisotropy = 1u;
  linearSampler_ = wgpuDeviceCreateSampler(ctx_->device(), &sDesc);

  ensureDefaultTextures();
  if (!createPipelines(shaderDir)) {
    shutdown();
    return false;
  }
  bindGroupsDirty_ = true;
  return true;
}

void QuasiRayRenderer::ensureDefaultTextures() {
  if (!hdriTex_) {
    uploadHdri(makeProceduralKitchenHdri(256u, 128u));
  }
  if (!atlasTex_) {
    TextureLayer white{};
    white.width = 4u;
    white.height = 4u;
    white.rgba.assign(4u * 4u * 4u, 255u);
    uploadTextureAtlas({white}, 4u);
  }
}

bool QuasiRayRenderer::createPipelines(const std::string& shaderDir) {
  auto loadMod = [&](const std::string& filename) -> WGPUShaderModule {
    const std::string full = shaderDir + "/" + filename;
    const std::string code = readTextFile(full);
    if (code.empty()) {
      std::fprintf(stderr, "[pe_gi] Failed to load WGSL shader: %s\n", full.c_str());
      return nullptr;
    }
    return ctx_->createShaderWGSL(filename, code);
  };

  auto makePipe = [&](WGPUShaderModule mod, const char* entry,
                      const std::vector<WGPUBindGroupLayout>& bgls, const char* label) -> WGPUComputePipeline {
    WGPUPipelineLayoutDescriptor pld{};
    pld.bindGroupLayoutCount = bgls.size();
    pld.bindGroupLayouts = bgls.data();
    WGPUPipelineLayout pl = wgpuDeviceCreatePipelineLayout(ctx_->device(), &pld);

    WGPUComputePipelineDescriptor cpd{};
    cpd.label = fs::wgpu::strView(label);
    cpd.layout = pl;
    cpd.compute.module = mod;
    cpd.compute.entryPoint = fs::wgpu::strView(entry);
    WGPUComputePipeline pipe = wgpuDeviceCreateComputePipeline(ctx_->device(), &cpd);
    wgpuPipelineLayoutRelease(pl);
    return pipe;
  };

  // --- Pass 1: Surfel GI update ---
  WGPUShaderModule surfelMod = loadMod("surfel_update.wgsl");
  if (!surfelMod) return false;
  {
    WGPUBindGroupLayoutEntry entries[7]{};
    entries[0] = bufEntry(0, WGPUBufferBindingType_Uniform);
    entries[1] = bufEntry(1, WGPUBufferBindingType_ReadOnlyStorage);
    entries[2] = bufEntry(2, WGPUBufferBindingType_ReadOnlyStorage);
    entries[3] = bufEntry(3, WGPUBufferBindingType_ReadOnlyStorage);
    entries[4] = bufEntry(4, WGPUBufferBindingType_ReadOnlyStorage);
    entries[5] = bufEntry(5, WGPUBufferBindingType_Storage);
    entries[6].binding = 6;
    entries[6].visibility = WGPUShaderStage_Compute;
    entries[6].texture.sampleType = WGPUTextureSampleType_UnfilterableFloat;
    entries[6].texture.viewDimension = WGPUTextureViewDimension_2D;

    WGPUBindGroupLayoutDescriptor bld{};
    bld.entryCount = 7;
    bld.entries = entries;
    WGPUBindGroupLayout bgl = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &bld);
    surfelPipe_ = makePipe(surfelMod, "main", {bgl}, "gi_surfel_pipe");
    wgpuBindGroupLayoutRelease(bgl);
    wgpuShaderModuleRelease(surfelMod);
  }

  // --- Pass 2: Caustic clear / splat / filter ---
  WGPUShaderModule causticMod = loadMod("caustic_splat.wgsl");
  if (!causticMod) return false;
  {
    WGPUBindGroupLayoutEntry entries[8]{};
    entries[0] = bufEntry(0, WGPUBufferBindingType_Uniform);
    entries[1] = bufEntry(1, WGPUBufferBindingType_ReadOnlyStorage);
    entries[2] = bufEntry(2, WGPUBufferBindingType_ReadOnlyStorage);
    entries[3] = bufEntry(3, WGPUBufferBindingType_ReadOnlyStorage);
    entries[4] = bufEntry(4, WGPUBufferBindingType_ReadOnlyStorage);
    entries[5] = bufEntry(5, WGPUBufferBindingType_ReadOnlyStorage);
    entries[6] = bufEntry(6, WGPUBufferBindingType_Storage);
    entries[7] = bufEntry(7, WGPUBufferBindingType_Storage);

    WGPUBindGroupLayoutDescriptor bld{};
    bld.entryCount = 8;
    bld.entries = entries;
    WGPUBindGroupLayout bgl = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &bld);
    causticClearPipe_ = makePipe(causticMod, "clearCaustics", {bgl}, "gi_caustic_clear");
    causticSplatPipe_ = makePipe(causticMod, "splatPhotons", {bgl}, "gi_caustic_splat");
    causticFilterPipe_ = makePipe(causticMod, "filterCaustics", {bgl}, "gi_caustic_filter");
    wgpuBindGroupLayoutRelease(bgl);
    wgpuShaderModuleRelease(causticMod);
  }

  // --- Pass 3: Hybrid trace ---
  WGPUShaderModule traceMod = loadMod("quasiray_trace.wgsl");
  if (!traceMod) return false;
  {
    WGPUBindGroupLayoutEntry e0[9]{};
    e0[0] = bufEntry(0, WGPUBufferBindingType_Uniform);
    e0[1] = bufEntry(1, WGPUBufferBindingType_ReadOnlyStorage);
    e0[2] = bufEntry(2, WGPUBufferBindingType_ReadOnlyStorage);
    e0[3] = bufEntry(3, WGPUBufferBindingType_ReadOnlyStorage);
    e0[4] = bufEntry(4, WGPUBufferBindingType_ReadOnlyStorage);
    e0[5] = bufEntry(5, WGPUBufferBindingType_ReadOnlyStorage);
    e0[6] = bufEntry(6, WGPUBufferBindingType_ReadOnlyStorage);
    e0[7] = bufEntry(7, WGPUBufferBindingType_ReadOnlyStorage);
    e0[8] = bufEntry(8, WGPUBufferBindingType_Storage);

    WGPUBindGroupLayoutEntry e1[3]{};
    e1[0].binding = 0;
    e1[0].visibility = WGPUShaderStage_Compute;
    e1[0].texture.sampleType = WGPUTextureSampleType_UnfilterableFloat;
    e1[0].texture.viewDimension = WGPUTextureViewDimension_2D;

    e1[1].binding = 1;
    e1[1].visibility = WGPUShaderStage_Compute;
    e1[1].texture.sampleType = WGPUTextureSampleType_Float;
    e1[1].texture.viewDimension = WGPUTextureViewDimension_2DArray;

    e1[2].binding = 2;
    e1[2].visibility = WGPUShaderStage_Compute;
    e1[2].sampler.type = WGPUSamplerBindingType_Filtering;

    WGPUBindGroupLayoutDescriptor b0{}, b1{};
    b0.entryCount = 9; b0.entries = e0;
    b1.entryCount = 3; b1.entries = e1;
    WGPUBindGroupLayout bgl0 = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &b0);
    WGPUBindGroupLayout bgl1 = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &b1);
    tracePipe_ = makePipe(traceMod, "main", {bgl0, bgl1}, "gi_trace_pipe");
    wgpuBindGroupLayoutRelease(bgl0);
    wgpuBindGroupLayoutRelease(bgl1);
    wgpuShaderModuleRelease(traceMod);
  }

  // --- Pass 4: Separable SSS + ACES Tonemap ---
  WGPUShaderModule sssMod = loadMod("sss_tonemap.wgsl");
  if (!sssMod) return false;
  {
    WGPUBindGroupLayoutEntry entries[4]{};
    entries[0] = bufEntry(0, WGPUBufferBindingType_Uniform);
    entries[1] = bufEntry(1, WGPUBufferBindingType_ReadOnlyStorage);
    entries[2] = bufEntry(2, WGPUBufferBindingType_Storage);
    entries[3] = bufEntry(3, WGPUBufferBindingType_Storage);

    WGPUBindGroupLayoutDescriptor bld{};
    bld.entryCount = 4;
    bld.entries = entries;
    WGPUBindGroupLayout bgl = wgpuDeviceCreateBindGroupLayout(ctx_->device(), &bld);
    sssHorizPipe_ = makePipe(sssMod, "sssHorizontal", {bgl}, "gi_sss_horiz");
    sssVertTonemapPipe_ = makePipe(sssMod, "sssVerticalTonemap", {bgl}, "gi_sss_vert_tonemap");
    wgpuBindGroupLayoutRelease(bgl);
    wgpuShaderModuleRelease(sssMod);
  }

  return surfelPipe_ && causticClearPipe_ && causticSplatPipe_ && causticFilterPipe_ &&
         tracePipe_ && sssHorizPipe_ && sssVertTonemapPipe_;
}

bool QuasiRayRenderer::uploadScene(const PackedScene& scene) {
  if (!ctx_ || scene.bvhNodes.empty() || scene.instances.empty() || scene.triangles.empty()) {
    return false;
  }
  releaseBuf(bvhNodesBuf_);
  releaseBuf(instancesBuf_);
  releaseBuf(trianglesBuf_);
  releaseBuf(materialsBuf_);
  releaseBuf(surfelsBuf_);

  bvhNodesBuf_ = ctx_->createBufferWithData(
      "gi_bvh_nodes", scene.bvhNodes.data(), scene.bvhNodes.size() * sizeof(GpuBvhNode), WGPUBufferUsage_Storage);
  instancesBuf_ = ctx_->createBufferWithData(
      "gi_instances", scene.instances.data(), scene.instances.size() * sizeof(GpuTlasInstance),
      WGPUBufferUsage_Storage);
  trianglesBuf_ = ctx_->createBufferWithData(
      "gi_triangles", scene.triangles.data(), scene.triangles.size() * sizeof(GpuTriangle), WGPUBufferUsage_Storage);

  std::vector<GpuMaterial> mats = scene.materials;
  if (mats.empty()) mats.emplace_back();
  materialsBuf_ = ctx_->createBufferWithData(
      "gi_materials", mats.data(), mats.size() * sizeof(GpuMaterial), WGPUBufferUsage_Storage);

  std::vector<GpuSurfel> sf = scene.surfels;
  numSurfels_ = static_cast<uint32_t>(sf.size());
  if (sf.empty()) sf.emplace_back();
  surfelsBuf_ = ctx_->createBufferWithData(
      "gi_surfels", sf.data(), sf.size() * sizeof(GpuSurfel), WGPUBufferUsage_Storage);

  bindGroupsDirty_ = true;
  return true;
}

void QuasiRayRenderer::updateDynamicTransformsAndSurfels(const PackedScene& scene) {
  if (!ctx_ || !instancesBuf_ || !surfelsBuf_) return;
  if (!scene.instances.empty()) {
    ctx_->writeBuffer(instancesBuf_, 0u, scene.instances.data(), scene.instances.size() * sizeof(GpuTlasInstance));
  }
  if (!scene.bvhNodes.empty()) {
    ctx_->writeBuffer(bvhNodesBuf_, 0u, scene.bvhNodes.data(), scene.bvhNodes.size() * sizeof(GpuBvhNode));
  }
  if (!scene.surfels.empty()) {
    ctx_->writeBuffer(surfelsBuf_, 0u, scene.surfels.data(), scene.surfels.size() * sizeof(GpuSurfel));
  }
}

bool QuasiRayRenderer::uploadHdri(const HdriImage& hdri) {
  if (!ctx_ || hdri.width == 0u || hdri.height == 0u ||
      hdri.rgba.size() < static_cast<size_t>(hdri.width) * hdri.height * 4u) {
    return false;
  }
  if (hdriView_) { wgpuTextureViewRelease(hdriView_); hdriView_ = nullptr; }
  if (hdriTex_) { wgpuTextureRelease(hdriTex_); hdriTex_ = nullptr; }

  hdriTex_ = ctx_->createTexture2D(
      "gi_hdri", hdri.width, hdri.height, WGPUTextureFormat_RGBA32Float,
      WGPUTextureUsage_TextureBinding | WGPUTextureUsage_CopyDst);
  ctx_->uploadTexture2D(hdriTex_, hdri.width, hdri.height, 16u, hdri.rgba.data());

  WGPUTextureViewDescriptor vd{};
  vd.format = WGPUTextureFormat_RGBA32Float;
  vd.dimension = WGPUTextureViewDimension_2D;
  vd.mipLevelCount = 1u;
  vd.arrayLayerCount = 1u;
  hdriView_ = wgpuTextureCreateView(hdriTex_, &vd);
  bindGroupsDirty_ = true;
  return hdriView_ != nullptr;
}

bool QuasiRayRenderer::uploadTextureAtlas(const std::vector<TextureLayer>& layers, uint32_t atlasSize) {
  if (!ctx_ || layers.empty() || atlasSize == 0u) return false;
  if (atlasView_) { wgpuTextureViewRelease(atlasView_); atlasView_ = nullptr; }
  if (atlasTex_) { wgpuTextureRelease(atlasTex_); atlasTex_ = nullptr; }

  const uint32_t layerCount = std::max<uint32_t>(2u, static_cast<uint32_t>(layers.size()));
  atlasTex_ = ctx_->createTexture2DArray(
      "gi_tex_atlas", atlasSize, atlasSize, layerCount, WGPUTextureFormat_RGBA8Unorm,
      WGPUTextureUsage_TextureBinding | WGPUTextureUsage_CopyDst);

  for (uint32_t i = 0; i < layers.size(); ++i) {
    auto resized = resizeRgba8(layers[i], atlasSize, atlasSize);
    ctx_->uploadTexture2DLayer(atlasTex_, i, atlasSize, atlasSize, 4u, resized.data());
  }
  if (layers.size() == 1u) {
    auto resized = resizeRgba8(layers[0], atlasSize, atlasSize);
    ctx_->uploadTexture2DLayer(atlasTex_, 1u, atlasSize, atlasSize, 4u, resized.data());
  }

  WGPUTextureViewDescriptor vd{};
  vd.format = WGPUTextureFormat_RGBA8Unorm;
  vd.dimension = WGPUTextureViewDimension_2DArray;
  vd.mipLevelCount = 1u;
  vd.arrayLayerCount = layerCount;
  atlasView_ = wgpuTextureCreateView(atlasTex_, &vd);
  bindGroupsDirty_ = true;
  return atlasView_ != nullptr;
}

void QuasiRayRenderer::setFluidFieldBuffer(WGPUBuffer fluidDensityBuf, uint32_t gridRes) {
  activeFluidBuf_ = fluidDensityBuf ? fluidDensityBuf : defaultFluidBuf_;
  fluidGridRes_ = gridRes > 0u ? gridRes : 64u;
  bindGroupsDirty_ = true;
}

void QuasiRayRenderer::rebuildBindGroups() {
  if (!ctx_ || !bvhNodesBuf_ || !hdriView_ || !atlasView_) return;

  releaseBg(surfelBg_);
  releaseBg(causticBg_);
  releaseBg(traceBg0_);
  releaseBg(traceBg1_);
  releaseBg(sssBg_);

  // Pass 1: Surfel GI
  {
    WGPUBindGroupEntry e[7]{};
    e[0] = bufBind(0, paramsBuf_);
    e[1] = bufBind(1, bvhNodesBuf_);
    e[2] = bufBind(2, instancesBuf_);
    e[3] = bufBind(3, trianglesBuf_);
    e[4] = bufBind(4, materialsBuf_);
    e[5] = bufBind(5, surfelsBuf_);
    e[6].binding = 6; e[6].textureView = hdriView_;
    WGPUBindGroupLayout bgl = wgpuComputePipelineGetBindGroupLayout(surfelPipe_, 0u);
    WGPUBindGroupDescriptor bgd{};
    bgd.layout = bgl;
    bgd.entryCount = 7;
    bgd.entries = e;
    surfelBg_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd);
    wgpuBindGroupLayoutRelease(bgl);
  }

  // Pass 2: Caustic clear/splat/filter
  {
    WGPUBindGroupEntry e[8]{};
    e[0] = bufBind(0, paramsBuf_);
    e[1] = bufBind(1, bvhNodesBuf_);
    e[2] = bufBind(2, instancesBuf_);
    e[3] = bufBind(3, trianglesBuf_);
    e[4] = bufBind(4, materialsBuf_);
    e[5] = bufBind(5, activeFluidBuf_);
    e[6] = bufBind(6, causticAtomicBuf_);
    e[7] = bufBind(7, causticFilteredBuf_);
    WGPUBindGroupLayout bgl = wgpuComputePipelineGetBindGroupLayout(causticSplatPipe_, 0u);
    WGPUBindGroupDescriptor bgd{};
    bgd.layout = bgl;
    bgd.entryCount = 8;
    bgd.entries = e;
    causticBg_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd);
    wgpuBindGroupLayoutRelease(bgl);
  }

  // Pass 3: Hybrid trace
  {
    WGPUBindGroupEntry e0[9]{};
    e0[0] = bufBind(0, paramsBuf_);
    e0[1] = bufBind(1, bvhNodesBuf_);
    e0[2] = bufBind(2, instancesBuf_);
    e0[3] = bufBind(3, trianglesBuf_);
    e0[4] = bufBind(4, materialsBuf_);
    e0[5] = bufBind(5, surfelsBuf_);
    e0[6] = bufBind(6, activeFluidBuf_);
    e0[7] = bufBind(7, causticFilteredBuf_);
    e0[8] = bufBind(8, gbufferBuf_);
    WGPUBindGroupLayout bgl0 = wgpuComputePipelineGetBindGroupLayout(tracePipe_, 0u);
    WGPUBindGroupDescriptor bgd0{};
    bgd0.layout = bgl0; bgd0.entryCount = 9; bgd0.entries = e0;
    traceBg0_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd0);
    wgpuBindGroupLayoutRelease(bgl0);

    WGPUBindGroupEntry e1[3]{};
    e1[0].binding = 0; e1[0].textureView = hdriView_;
    e1[1].binding = 1; e1[1].textureView = atlasView_;
    e1[2].binding = 2; e1[2].sampler = linearSampler_;
    WGPUBindGroupLayout bgl1 = wgpuComputePipelineGetBindGroupLayout(tracePipe_, 1u);
    WGPUBindGroupDescriptor bgd1{};
    bgd1.layout = bgl1; bgd1.entryCount = 3; bgd1.entries = e1;
    traceBg1_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd1);
    wgpuBindGroupLayoutRelease(bgl1);
  }

  // Pass 4: Separable SSS + ACES Tonemap
  {
    WGPUBindGroupEntry e[4]{};
    e[0] = bufBind(0, paramsBuf_);
    e[1] = bufBind(1, gbufferBuf_);
    e[2] = bufBind(2, sssTempBuf_);
    e[3] = bufBind(3, outputRgbaBuf_);
    WGPUBindGroupLayout bgl = wgpuComputePipelineGetBindGroupLayout(sssHorizPipe_, 0u);
    WGPUBindGroupDescriptor bgd{};
    bgd.layout = bgl; bgd.entryCount = 4; bgd.entries = e;
    sssBg_ = wgpuDeviceCreateBindGroup(ctx_->device(), &bgd);
    wgpuBindGroupLayoutRelease(bgl);
  }

  bindGroupsDirty_ = false;
}

bool QuasiRayRenderer::renderFrame(
    const CameraSpec& cam, RenderParams params, uint32_t surfelPasses, uint32_t samplesPerPixel) {
  if (!ctx_ || !bvhNodesBuf_) return false;
  if (bindGroupsDirty_) rebuildBindGroups();
  if (!traceBg0_ || !traceBg1_) return false;

  // Compute orthonormal camera basis
  const auto fwd = norm3({cam.target[0] - cam.eye[0], cam.target[1] - cam.eye[1], cam.target[2] - cam.eye[2]});
  const auto right = norm3(cross3(fwd, cam.up));
  const auto up = norm3(cross3(right, fwd));
  const float focusDist = std::sqrt(
      (cam.target[0] - cam.eye[0]) * (cam.target[0] - cam.eye[0]) +
      (cam.target[1] - cam.eye[1]) * (cam.target[1] - cam.eye[1]) +
      (cam.target[2] - cam.eye[2]) * (cam.target[2] - cam.eye[2]));

  params.camPos[0] = cam.eye[0]; params.camPos[1] = cam.eye[1]; params.camPos[2] = cam.eye[2];
  params.camPos[3] = cam.fovYDeg * (3.14159265359f / 180.0f);
  params.camForward[0] = fwd[0]; params.camForward[1] = fwd[1]; params.camForward[2] = fwd[2];
  params.camForward[3] = static_cast<float>(width_) / static_cast<float>(height_);
  params.camRight[0] = right[0]; params.camRight[1] = right[1]; params.camRight[2] = right[2];
  params.camRight[3] = cam.aperture;
  params.camUp[0] = up[0]; params.camUp[1] = up[1]; params.camUp[2] = up[2];
  params.camUp[3] = focusDist;

  params.dims[0] = width_;
  params.dims[1] = height_;
  params.dims[3] = std::max<uint32_t>(1u, samplesPerPixel);
  params.counts[0] = numSurfels_;
  params.counts[1] = fluidGridRes_;
  params.counts[2] = causticRes_;

  // Pass 1: Multi-bounce Surfel GI updates
  if (numSurfels_ > 0u) {
    const uint32_t wgSurfels = (numSurfels_ + 63u) / 64u;
    for (uint32_t p = 0; p < surfelPasses; ++p) {
      params.dims[2] = p;
      ctx_->writeBuffer(paramsBuf_, 0u, &params, sizeof(params));
      WGPUCommandEncoderDescriptor ed{};
      WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);
      WGPUComputePassDescriptor pd{};
      WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &pd);
      wgpuComputePassEncoderSetPipeline(pass, surfelPipe_);
      wgpuComputePassEncoderSetBindGroup(pass, 0u, surfelBg_, 0u, nullptr);
      wgpuComputePassEncoderDispatchWorkgroups(pass, wgSurfels, 1u, 1u);
      wgpuComputePassEncoderEnd(pass);
      wgpuComputePassEncoderRelease(pass);
      WGPUCommandBufferDescriptor cbd{};
      WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
      wgpuCommandEncoderRelease(enc);
      ctx_->submitAndWait(cmd);
      wgpuCommandBufferRelease(cmd);
    }
  }

  // Pass 2: Photon Caustic Map clear -> splat -> filter
  {
    params.dims[2] = 0u;
    ctx_->writeBuffer(paramsBuf_, 0u, &params, sizeof(params));
    const uint32_t photonCount = static_cast<uint32_t>(std::max(1.0f, params.glassBoundsMin[3]));
    WGPUCommandEncoderDescriptor ed{};
    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);

    auto runCausticPass = [&](WGPUComputePipeline pipe, uint32_t wx, uint32_t wy) {
      WGPUComputePassDescriptor pd{};
      WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &pd);
      wgpuComputePassEncoderSetPipeline(pass, pipe);
      wgpuComputePassEncoderSetBindGroup(pass, 0u, causticBg_, 0u, nullptr);
      wgpuComputePassEncoderDispatchWorkgroups(pass, wx, wy, 1u);
      wgpuComputePassEncoderEnd(pass);
      wgpuComputePassEncoderRelease(pass);
    };
    runCausticPass(causticClearPipe_, (causticRes_ * causticRes_ + 63u) / 64u, 1u);
    runCausticPass(causticSplatPipe_, (photonCount + 63u) / 64u, 1u);
    runCausticPass(causticFilterPipe_, (causticRes_ + 7u) / 8u, (causticRes_ + 7u) / 8u);

    WGPUCommandBufferDescriptor cbd{};
    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
    wgpuCommandEncoderRelease(enc);
    ctx_->submitAndWait(cmd);
    wgpuCommandBufferRelease(cmd);
  }

  // Pass 3: Progressive Hybrid Primary + Nested Dielectric + Fluid Ray Trace
  const uint32_t wgX = (width_ + 7u) / 8u;
  const uint32_t wgY = (height_ + 7u) / 8u;
  const uint32_t spp = std::max<uint32_t>(1u, samplesPerPixel);
  for (uint32_t s = 0; s < spp; ++s) {
    params.dims[2] = s;
    ctx_->writeBuffer(paramsBuf_, 0u, &params, sizeof(params));

    WGPUCommandEncoderDescriptor ed{};
    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);
    WGPUComputePassDescriptor pd{};
    WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &pd);
    wgpuComputePassEncoderSetPipeline(pass, tracePipe_);
    wgpuComputePassEncoderSetBindGroup(pass, 0u, traceBg0_, 0u, nullptr);
    wgpuComputePassEncoderSetBindGroup(pass, 1u, traceBg1_, 0u, nullptr);
    wgpuComputePassEncoderDispatchWorkgroups(pass, wgX, wgY, 1u);
    wgpuComputePassEncoderEnd(pass);
    wgpuComputePassEncoderRelease(pass);

    WGPUCommandBufferDescriptor cbd{};
    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
    wgpuCommandEncoderRelease(enc);
    ctx_->submitAndWait(cmd);
    wgpuCommandBufferRelease(cmd);
  }

  // Pass 4: QuasiRay 15-Tap Separable 3D Dipole SSS (Horiz -> Vert + ACES Tonemap)
  {
    WGPUCommandEncoderDescriptor ed{};
    WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx_->device(), &ed);

    WGPUComputePassDescriptor pd{};
    WGPUComputePassEncoder p1 = wgpuCommandEncoderBeginComputePass(enc, &pd);
    wgpuComputePassEncoderSetPipeline(p1, sssHorizPipe_);
    wgpuComputePassEncoderSetBindGroup(p1, 0u, sssBg_, 0u, nullptr);
    wgpuComputePassEncoderDispatchWorkgroups(p1, wgX, wgY, 1u);
    wgpuComputePassEncoderEnd(p1);
    wgpuComputePassEncoderRelease(p1);

    WGPUComputePassEncoder p2 = wgpuCommandEncoderBeginComputePass(enc, &pd);
    wgpuComputePassEncoderSetPipeline(p2, sssVertTonemapPipe_);
    wgpuComputePassEncoderSetBindGroup(p2, 0u, sssBg_, 0u, nullptr);
    wgpuComputePassEncoderDispatchWorkgroups(p2, wgX, wgY, 1u);
    wgpuComputePassEncoderEnd(p2);
    wgpuComputePassEncoderRelease(p2);

    WGPUCommandBufferDescriptor cbd{};
    WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbd);
    wgpuCommandEncoderRelease(enc);
    ctx_->submitAndWait(cmd);
    wgpuCommandBufferRelease(cmd);
  }

  return ctx_->lastError().empty();
}

bool QuasiRayRenderer::readbackRgba8(std::vector<uint8_t>& outRgba) const {
  if (!ctx_ || !outputRgbaBuf_) return false;
  const size_t bytes = static_cast<size_t>(width_) * height_ * 4u;
  outRgba.resize(bytes);
  return ctx_->readbackBuffer(outputRgbaBuf_, bytes, outRgba.data());
}

}  // namespace fs::gi
