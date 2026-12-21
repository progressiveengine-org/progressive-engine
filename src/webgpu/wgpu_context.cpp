// SPDX-License-Identifier: AGPL-3.0-only
#include "webgpu/wgpu_context.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace fs::wgpu {

namespace {

std::string fromStringView(WGPUStringView sv) {
  if (!sv.data || sv.length == 0) return {};
  return std::string(sv.data, sv.length);
}

uint64_t alignUp(uint64_t value, uint64_t alignment) {
  return (value + alignment - 1) & ~(alignment - 1);
}

struct AdapterResult {
  WGPUAdapter adapter = nullptr;
  bool done = false;
  std::string message;
};

struct DeviceResult {
  WGPUDevice device = nullptr;
  bool done = false;
  std::string message;
};

struct MapResult {
  WGPUMapAsyncStatus status = WGPUMapAsyncStatus_Error;
  bool done = false;
};

}  // namespace

Context::~Context() { shutdown(); }

void Context::shutdown() {
  if (queue_) {
    wgpuQueueRelease(queue_);
    queue_ = nullptr;
  }
  if (device_) {
    wgpuDeviceRelease(device_);
    device_ = nullptr;
  }
  if (adapter_) {
    wgpuAdapterRelease(adapter_);
    adapter_ = nullptr;
  }
  if (instance_) {
    wgpuInstanceRelease(instance_);
    instance_ = nullptr;
  }
}

bool Context::init(bool preferHighPerformance) {
  shutdown();
  lastError_.clear();

  WGPUInstanceDescriptor instDesc{};
  instance_ = wgpuCreateInstance(&instDesc);
  if (!instance_) {
    lastError_ = "wgpuCreateInstance failed";
    return false;
  }

  auto requestAdapter = [&](bool forceFallback) -> AdapterResult {
    AdapterResult res{};
    WGPURequestAdapterOptions opts{};
    opts.powerPreference =
        preferHighPerformance ? WGPUPowerPreference_HighPerformance : WGPUPowerPreference_LowPower;
    opts.forceFallbackAdapter = forceFallback ? 1u : 0u;
    WGPURequestAdapterCallbackInfo cb{};
    cb.mode = WGPUCallbackMode_AllowProcessEvents;
    cb.userdata1 = &res;
    cb.callback = [](WGPURequestAdapterStatus status, WGPUAdapter adapter, WGPUStringView msg, void* u1, void*) {
      auto* out = static_cast<AdapterResult*>(u1);
      if (status == WGPURequestAdapterStatus_Success) {
        out->adapter = adapter;
      } else {
        out->message = fromStringView(msg);
      }
      out->done = true;
    };
    wgpuInstanceRequestAdapter(instance_, &opts, cb);
    while (!res.done) {
      wgpuInstanceProcessEvents(instance_);
    }
    return res;
  };

  auto ar = requestAdapter(false);
  if (!ar.adapter) {
    ar = requestAdapter(true);
  }
  if (!ar.adapter) {
    lastError_ = "WebGPU adapter request failed: " + ar.message;
    shutdown();
    return false;
  }
  adapter_ = ar.adapter;

  WGPUAdapterInfo rawInfo{};
  if (wgpuAdapterGetInfo(adapter_, &rawInfo) == WGPUStatus_Success) {
    info_.vendor = fromStringView(rawInfo.vendor);
    info_.device = fromStringView(rawInfo.device);
    info_.description = fromStringView(rawInfo.description);
    info_.backend = rawInfo.backendType;
    info_.type = rawInfo.adapterType;
    wgpuAdapterInfoFreeMembers(rawInfo);
  }

  WGPULimits supportedLimits{};
  wgpuAdapterGetLimits(adapter_, &supportedLimits);

  WGPULimits reqLimits = supportedLimits;
  // Ensure generous storage buffers & buffer sizes for BVH, surfels, and fluid PBF compute.
  reqLimits.maxStorageBuffersPerShaderStage = std::min<uint32_t>(supportedLimits.maxStorageBuffersPerShaderStage, 16u);

  DeviceResult dr{};
  WGPUDeviceDescriptor devDesc{};
  devDesc.label = strView("ProgressiveEngineWebGPU");
  devDesc.requiredLimits = &reqLimits;
  devDesc.uncapturedErrorCallbackInfo.userdata1 = this;
  devDesc.uncapturedErrorCallbackInfo.callback =
      [](WGPUDevice const*, WGPUErrorType type, WGPUStringView msg, void* u1, void*) {
        auto* self = static_cast<Context*>(u1);
        std::string text = fromStringView(msg);
        if (self) self->lastError_ = text;
        std::fprintf(stderr, "[pe_webgpu ERROR type=%d] %s\n", static_cast<int>(type), text.c_str());
      };

  WGPURequestDeviceCallbackInfo dcb{};
  dcb.mode = WGPUCallbackMode_AllowProcessEvents;
  dcb.userdata1 = &dr;
  dcb.callback = [](WGPURequestDeviceStatus status, WGPUDevice device, WGPUStringView msg, void* u1, void*) {
    auto* out = static_cast<DeviceResult*>(u1);
    if (status == WGPURequestDeviceStatus_Success) {
      out->device = device;
    } else {
      out->message = fromStringView(msg);
    }
    out->done = true;
  };
  wgpuAdapterRequestDevice(adapter_, &devDesc, dcb);
  while (!dr.done) {
    wgpuInstanceProcessEvents(instance_);
  }
  if (!dr.device) {
    lastError_ = "WebGPU device request failed: " + dr.message;
    shutdown();
    return false;
  }

  device_ = dr.device;
  queue_ = wgpuDeviceGetQueue(device_);
  return valid();
}

WGPUBuffer Context::createBuffer(std::string_view label, uint64_t size, WGPUBufferUsage usage) const {
  WGPUBufferDescriptor desc{};
  desc.label = strView(label);
  desc.usage = usage;
  desc.size = std::max<uint64_t>(16u, alignUp(size, 16u));
  desc.mappedAtCreation = 0u;
  return wgpuDeviceCreateBuffer(device_, &desc);
}

WGPUBuffer Context::createBufferWithData(
    std::string_view label, const void* data, size_t bytes, WGPUBufferUsage usage) const {
  WGPUBuffer buf = createBuffer(label, std::max<size_t>(bytes, 16u), usage | WGPUBufferUsage_CopyDst);
  if (data && bytes > 0) {
    writeBuffer(buf, 0, data, bytes);
  }
  return buf;
}

void Context::writeBuffer(WGPUBuffer buf, uint64_t offset, const void* data, size_t bytes) const {
  if (!buf || !data || bytes == 0) return;
  const size_t aligned = static_cast<size_t>(alignUp(bytes, 4u));
  if (aligned == bytes) {
    wgpuQueueWriteBuffer(queue_, buf, offset, data, bytes);
  } else {
    std::vector<uint8_t> tmp(aligned, 0u);
    std::memcpy(tmp.data(), data, bytes);
    wgpuQueueWriteBuffer(queue_, buf, offset, tmp.data(), tmp.size());
  }
}

WGPUShaderModule Context::createShaderWGSL(std::string_view label, std::string_view wgsl) const {
  WGPUShaderSourceWGSL wgslSrc{};
  wgslSrc.chain.sType = WGPUSType_ShaderSourceWGSL;
  wgslSrc.code = strView(wgsl);

  WGPUShaderModuleDescriptor desc{};
  desc.nextInChain = &wgslSrc.chain;
  desc.label = strView(label);
  return wgpuDeviceCreateShaderModule(device_, &desc);
}

WGPUTexture Context::createTexture2D(
    std::string_view label, uint32_t width, uint32_t height, WGPUTextureFormat format,
    WGPUTextureUsage usage) const {
  return createTexture2DArray(label, width, height, 1u, format, usage);
}

WGPUTexture Context::createTexture2DArray(
    std::string_view label, uint32_t width, uint32_t height, uint32_t layers, WGPUTextureFormat format,
    WGPUTextureUsage usage) const {
  WGPUTextureDescriptor desc{};
  desc.label = strView(label);
  desc.usage = usage;
  desc.dimension = WGPUTextureDimension_2D;
  desc.size = WGPUExtent3D{width, height, std::max<uint32_t>(1u, layers)};
  desc.format = format;
  desc.mipLevelCount = 1u;
  desc.sampleCount = 1u;
  return wgpuDeviceCreateTexture(device_, &desc);
}

void Context::uploadTexture2D(
    WGPUTexture tex, uint32_t width, uint32_t height, uint32_t bytesPerPixel, const void* data) const {
  uploadTexture2DLayer(tex, 0u, width, height, bytesPerPixel, data);
}

void Context::uploadTexture2DLayer(
    WGPUTexture tex, uint32_t layer, uint32_t width, uint32_t height, uint32_t bytesPerPixel,
    const void* data) const {
  if (!tex || !data) return;
  WGPUTexelCopyTextureInfo dst{};
  dst.texture = tex;
  dst.mipLevel = 0u;
  dst.origin = WGPUOrigin3D{0u, 0u, layer};
  dst.aspect = WGPUTextureAspect_All;

  WGPUTexelCopyBufferLayout layout{};
  layout.offset = 0u;
  layout.bytesPerRow = width * bytesPerPixel;
  layout.rowsPerImage = height;

  WGPUExtent3D extent{width, height, 1u};
  wgpuQueueWriteTexture(queue_, &dst, data, static_cast<size_t>(width) * height * bytesPerPixel, &layout, &extent);
}

void Context::submitAndWait(WGPUCommandBuffer cmd) const {
  wgpuQueueSubmit(queue_, 1u, &cmd);
  poll(true);
}

bool Context::readbackBuffer(WGPUBuffer src, size_t bytes, void* dstOut) const {
  if (!src || !dstOut || bytes == 0) return false;
  const uint64_t copyBytes = alignUp(bytes, 4u);
  WGPUBuffer staging = createBuffer("readback_staging", copyBytes, WGPUBufferUsage_CopyDst | WGPUBufferUsage_MapRead);
  if (!staging) return false;

  WGPUCommandEncoderDescriptor encDesc{};
  WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(device_, &encDesc);
  wgpuCommandEncoderCopyBufferToBuffer(enc, src, 0u, staging, 0u, copyBytes);
  WGPUCommandBufferDescriptor cbDesc{};
  WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbDesc);
  wgpuCommandEncoderRelease(enc);
  wgpuQueueSubmit(queue_, 1u, &cmd);
  wgpuCommandBufferRelease(cmd);

  MapResult mr{};
  WGPUBufferMapCallbackInfo mcb{};
  mcb.mode = WGPUCallbackMode_AllowProcessEvents;
  mcb.userdata1 = &mr;
  mcb.callback = [](WGPUMapAsyncStatus status, WGPUStringView, void* u1, void*) {
    auto* out = static_cast<MapResult*>(u1);
    out->status = status;
    out->done = true;
  };
  wgpuBufferMapAsync(staging, WGPUMapMode_Read, 0u, copyBytes, mcb);
  while (!mr.done) {
    poll(true);
  }
  bool ok = false;
  if (mr.status == WGPUMapAsyncStatus_Success) {
    const void* mapped = wgpuBufferGetConstMappedRange(staging, 0u, copyBytes);
    if (mapped) {
      std::memcpy(dstOut, mapped, bytes);
      ok = true;
    }
    wgpuBufferUnmap(staging);
  }
  wgpuBufferRelease(staging);
  return ok;
}

bool Context::readbackTexture2D(
    WGPUTexture tex, uint32_t width, uint32_t height, uint32_t bytesPerPixel, void* dstOut) const {
  if (!tex || !dstOut) return false;
  const uint32_t unpaddedRow = width * bytesPerPixel;
  const uint32_t paddedRow = static_cast<uint32_t>(alignUp(unpaddedRow, 256u));
  const uint64_t totalBytes = static_cast<uint64_t>(paddedRow) * height;

  WGPUBuffer staging =
      createBuffer("tex_readback_staging", totalBytes, WGPUBufferUsage_CopyDst | WGPUBufferUsage_MapRead);
  if (!staging) return false;

  WGPUCommandEncoderDescriptor encDesc{};
  WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(device_, &encDesc);
  WGPUTexelCopyTextureInfo src{};
  src.texture = tex;
  src.mipLevel = 0u;
  src.origin = WGPUOrigin3D{0u, 0u, 0u};
  src.aspect = WGPUTextureAspect_All;

  WGPUTexelCopyBufferInfo dst{};
  dst.buffer = staging;
  dst.layout.offset = 0u;
  dst.layout.bytesPerRow = paddedRow;
  dst.layout.rowsPerImage = height;

  WGPUExtent3D extent{width, height, 1u};
  wgpuCommandEncoderCopyTextureToBuffer(enc, &src, &dst, &extent);
  WGPUCommandBufferDescriptor cbDesc{};
  WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, &cbDesc);
  wgpuCommandEncoderRelease(enc);
  wgpuQueueSubmit(queue_, 1u, &cmd);
  wgpuCommandBufferRelease(cmd);

  MapResult mr{};
  WGPUBufferMapCallbackInfo mcb{};
  mcb.mode = WGPUCallbackMode_AllowProcessEvents;
  mcb.userdata1 = &mr;
  mcb.callback = [](WGPUMapAsyncStatus status, WGPUStringView, void* u1, void*) {
    auto* out = static_cast<MapResult*>(u1);
    out->status = status;
    out->done = true;
  };
  wgpuBufferMapAsync(staging, WGPUMapMode_Read, 0u, totalBytes, mcb);
  while (!mr.done) {
    poll(true);
  }
  bool ok = false;
  if (mr.status == WGPUMapAsyncStatus_Success) {
    const auto* mapped = static_cast<const uint8_t*>(wgpuBufferGetConstMappedRange(staging, 0u, totalBytes));
    if (mapped) {
      auto* outBytes = static_cast<uint8_t*>(dstOut);
      for (uint32_t y = 0; y < height; ++y) {
        std::memcpy(outBytes + static_cast<size_t>(y) * unpaddedRow, mapped + static_cast<size_t>(y) * paddedRow,
                    unpaddedRow);
      }
      ok = true;
    }
    wgpuBufferUnmap(staging);
  }
  wgpuBufferRelease(staging);
  return ok;
}

void Context::poll(bool wait) const {
#if !defined(__EMSCRIPTEN__)
  if (device_) {
    wgpuDevicePoll(device_, wait ? 1u : 0u, nullptr);
  }
#endif
  if (instance_) {
    wgpuInstanceProcessEvents(instance_);
  }
}

}  // namespace fs::wgpu
