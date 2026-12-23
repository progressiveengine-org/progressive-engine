// SPDX-License-Identifier: AGPL-3.0-only
#include "webgpu/wgpu_context.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

int main() {
  fs::wgpu::Context ctx;
  if (!ctx.init(true)) {
    std::cerr << "WebGPU init failed: " << ctx.lastError() << "\n";
    return 1;
  }
  std::cout << "WebGPU Adapter: " << ctx.adapterInfo().device
            << " (" << ctx.adapterInfo().description << ")\n";

  // Verify real GPU WGSL compute execution (square & scale 256 floats).
  constexpr uint32_t kCount = 256;
  std::vector<float> input(kCount);
  for (uint32_t i = 0; i < kCount; ++i) input[i] = static_cast<float>(i + 1);

  WGPUBuffer buf = ctx.createBufferWithData(
      "smoke_io", input.data(), input.size() * sizeof(float),
      WGPUBufferUsage_Storage | WGPUBufferUsage_CopySrc);

  constexpr const char* kWgsl = R"(
@group(0) @binding(0) var<storage, read_write> data: array<f32>;

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
  let idx = gid.x;
  if (idx < arrayLength(&data)) {
    let x = data[idx];
    data[idx] = x * x + 0.5;
  }
}
)";

  WGPUShaderModule mod = ctx.createShaderWGSL("smoke_compute", kWgsl);
  assert(mod != nullptr);

  WGPUComputePipelineDescriptor pDesc{};
  pDesc.label = fs::wgpu::strView("smoke_pipe");
  pDesc.compute.module = mod;
  pDesc.compute.entryPoint = fs::wgpu::strView("main");
  WGPUComputePipeline pipe = wgpuDeviceCreateComputePipeline(ctx.device(), &pDesc);
  assert(pipe != nullptr);

  WGPUBindGroupLayout bgl = wgpuComputePipelineGetBindGroupLayout(pipe, 0u);
  WGPUBindGroupEntry bge{};
  bge.binding = 0u;
  bge.buffer = buf;
  bge.offset = 0u;
  bge.size = input.size() * sizeof(float);
  WGPUBindGroupDescriptor bgDesc{};
  bgDesc.layout = bgl;
  bgDesc.entryCount = 1u;
  bgDesc.entries = &bge;
  WGPUBindGroup bg = wgpuDeviceCreateBindGroup(ctx.device(), &bgDesc);

  WGPUCommandEncoder enc = wgpuDeviceCreateCommandEncoder(ctx.device(), nullptr);
  WGPUComputePassDescriptor cpDesc{};
  WGPUComputePassEncoder pass = wgpuCommandEncoderBeginComputePass(enc, &cpDesc);
  wgpuComputePassEncoderSetPipeline(pass, pipe);
  wgpuComputePassEncoderSetBindGroup(pass, 0u, bg, 0u, nullptr);
  wgpuComputePassEncoderDispatchWorkgroups(pass, (kCount + 63u) / 64u, 1u, 1u);
  wgpuComputePassEncoderEnd(pass);
  wgpuComputePassEncoderRelease(pass);

  WGPUCommandBuffer cmd = wgpuCommandEncoderFinish(enc, nullptr);
  wgpuCommandEncoderRelease(enc);
  ctx.submitAndWait(cmd);
  wgpuCommandBufferRelease(cmd);

  std::vector<float> output(kCount, 0.0f);
  assert(ctx.readbackBuffer(buf, output.size() * sizeof(float), output.data()));
  for (uint32_t i = 0; i < kCount; ++i) {
    const float expected = input[i] * input[i] + 0.5f;
    assert(std::abs(output[i] - expected) < 1e-3f);
  }
  assert(ctx.lastError().empty());

  wgpuBindGroupRelease(bg);
  wgpuBindGroupLayoutRelease(bgl);
  wgpuComputePipelineRelease(pipe);
  wgpuShaderModuleRelease(mod);
  wgpuBufferRelease(buf);

  std::cout << "pe_webgpu hardware WGSL compute smoke test PASSED (256/256 exact).\n";
  return 0;
}
