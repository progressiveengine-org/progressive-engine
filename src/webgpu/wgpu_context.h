// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine WebGPU RHI (`pe_webgpu`):
 * Thin, zero-overhead C++26 wrapper around standard `webgpu/webgpu.h`
 * (wgpu-native v29+ on Vulkan/Metal/D3D12 and Emscripten WebGPU in browser).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <webgpu/webgpu.h>
#if !defined(__EMSCRIPTEN__)
#include <webgpu/wgpu.h>
#endif

namespace fs::wgpu {

struct AdapterSummary {
  std::string vendor;
  std::string device;
  std::string description;
  WGPUBackendType backend = WGPUBackendType_Undefined;
  WGPUAdapterType type = WGPUAdapterType_Unknown;
};

[[nodiscard]] inline WGPUStringView strView(std::string_view s) noexcept {
  return WGPUStringView{s.data(), s.size()};
}

class Context {
 public:
  Context() = default;
  ~Context();
  Context(const Context&) = delete;
  Context& operator=(const Context&) = delete;

  /// Initializes WebGPU instance, hardware (or fallback) adapter, device, and queue.
  bool init(bool preferHighPerformance = true);
  void shutdown();

  [[nodiscard]] bool valid() const noexcept { return device_ != nullptr && queue_ != nullptr; }
  [[nodiscard]] WGPUInstance instance() const noexcept { return instance_; }
  [[nodiscard]] WGPUAdapter adapter() const noexcept { return adapter_; }
  [[nodiscard]] WGPUDevice device() const noexcept { return device_; }
  [[nodiscard]] WGPUQueue queue() const noexcept { return queue_; }
  [[nodiscard]] const AdapterSummary& adapterInfo() const noexcept { return info_; }
  [[nodiscard]] const std::string& lastError() const noexcept { return lastError_; }
  void clearLastError() noexcept { lastError_.clear(); }

  /// Allocates a GPU buffer (sizes automatically rounded up to 4-byte WebGPU alignment).
  [[nodiscard]] WGPUBuffer createBuffer(std::string_view label, uint64_t size, WGPUBufferUsage usage) const;

  /// Creates and initializes a GPU buffer with host data via queue writeBuffer.
  [[nodiscard]] WGPUBuffer createBufferWithData(
      std::string_view label, const void* data, size_t bytes, WGPUBufferUsage usage) const;

  void writeBuffer(WGPUBuffer buf, uint64_t offset, const void* data, size_t bytes) const;

  /// Compiles a WGSL shader module.
  [[nodiscard]] WGPUShaderModule createShaderWGSL(std::string_view label, std::string_view wgsl) const;

  /// Creates a 2D texture (e.g. RGBA8Unorm / RGBA32Float storage & sampled targets).
  [[nodiscard]] WGPUTexture createTexture2D(
      std::string_view label, uint32_t width, uint32_t height, WGPUTextureFormat format,
      WGPUTextureUsage usage) const;

  /// Creates a 2D texture array (e.g. unified PBR texture atlas for Poly Haven & glTF materials).
  [[nodiscard]] WGPUTexture createTexture2DArray(
      std::string_view label, uint32_t width, uint32_t height, uint32_t layers, WGPUTextureFormat format,
      WGPUTextureUsage usage) const;

  /// Uploads tightly packed 2D texture pixel data (bytesPerRow = width * bytesPerPixel).
  void uploadTexture2D(
      WGPUTexture tex, uint32_t width, uint32_t height, uint32_t bytesPerPixel, const void* data) const;

  /// Uploads a single layer into a 2D texture array.
  void uploadTexture2DLayer(
      WGPUTexture tex, uint32_t layer, uint32_t width, uint32_t height, uint32_t bytesPerPixel,
      const void* data) const;

  /// Submits a finished command buffer and waits synchronously for GPU completion.
  void submitAndWait(WGPUCommandBuffer cmd) const;

  /// Copies `bytes` from a GPU buffer (must have CopySrc) into host memory synchronously.
  bool readbackBuffer(WGPUBuffer src, size_t bytes, void* dstOut) const;

  /// Reads back a 2D texture (RGBA8Unorm or RGBA32Float) into tightly packed host memory.
  bool readbackTexture2D(
      WGPUTexture tex, uint32_t width, uint32_t height, uint32_t bytesPerPixel, void* dstOut) const;

  /// Polls pending GPU/callback events (blocking if wait == true).
  void poll(bool wait = true) const;

 private:
  WGPUInstance instance_ = nullptr;
  WGPUAdapter adapter_ = nullptr;
  WGPUDevice device_ = nullptr;
  WGPUQueue queue_ = nullptr;
  AdapterSummary info_{};
  mutable std::string lastError_;
};

}  // namespace fs::wgpu
