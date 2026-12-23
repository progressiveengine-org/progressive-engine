// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <cstdio>
#include <vector>

#include "gi/bvh.h"
#include "gi/quasiray_gi.h"

namespace {

fs::gi::Blas makeUnitCubeBlas(uint32_t matId) {
  // 12 triangles covering [-0.5, 0.5]^3 with outward normals.
  static constexpr float kVerts[8][3] = {
      {-0.5f, -0.5f, -0.5f}, { 0.5f, -0.5f, -0.5f}, { 0.5f,  0.5f, -0.5f}, {-0.5f,  0.5f, -0.5f},
      {-0.5f, -0.5f,  0.5f}, { 0.5f, -0.5f,  0.5f}, { 0.5f,  0.5f,  0.5f}, {-0.5f,  0.5f,  0.5f},
  };
  static constexpr int kFaces[6][4] = {
      {4, 5, 6, 7}, {1, 0, 3, 2}, {0, 4, 7, 3}, {5, 1, 2, 6}, {3, 7, 6, 2}, {0, 1, 5, 4},
  };
  static constexpr float kNorms[6][3] = {
      {0, 0, 1}, {0, 0, -1}, {-1, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, -1, 0},
  };

  fs::gi::Blas blas;
  blas.name = "unit_cube";
  uint32_t tid = 0u;
  for (int f = 0; f < 6; ++f) {
    const int i0 = kFaces[f][0], i1 = kFaces[f][1], i2 = kFaces[f][2], i3 = kFaces[f][3];
    auto push = [&](int a, int b, int c) {
      fs::gi::GpuTriangle t{};
      for (int k = 0; k < 3; ++k) {
        t.v0[k] = kVerts[a][k];
        t.v1[k] = kVerts[b][k];
        t.v2[k] = kVerts[c][k];
        t.n0[k] = t.n1[k] = t.n2[k] = kNorms[f][k];
      }
      t.materialId = matId;
      t.localTriId = tid++;
      blas.triangles.push_back(t);
    };
    push(i0, i1, i2);
    push(i0, i2, i3);
  }
  blas.buildSah();
  return blas;
}

}  // namespace

int main() {
  using namespace fs::gi;

  // 1. Test 32 dynamic instances (exceeding QuasiRay 0.2's 15-object cap!).
  std::vector<Blas> blases;
  blases.push_back(makeUnitCubeBlas(0u));

  std::vector<InstanceDesc> instances;
  for (int i = 0; i < 32; ++i) {
    InstanceDesc d{};
    d.blasIndex = 0u;
    d.model = mat4Translate(static_cast<float>(i) * 2.0f, 0.0f, 0.0f);
    instances.push_back(d);
  }
  std::vector<GpuMaterial> mats(1);
  auto scene = packTwoLevelScene(blases, instances, mats);

  // Verify ray hits instance #27 at x = 54.0.
  auto hit = traceRayCpu(scene, {54.0f, 0.0f, 5.0f}, {0.0f, 0.0f, -1.0f});
  if (!hit.hit || std::fabs(hit.t - 4.5f) > 1e-4f || std::fabs(hit.normal[2] - 1.0f) > 1e-4f) {
    std::fprintf(stderr, "FAIL: TLAS/BLAS hit mismatch: hit=%d t=%f nz=%f\n",
                 hit.hit ? 1 : 0, hit.t, hit.normal[2]);
    return 1;
  }

  // 2. Test O(N) BLAS refit after mesh deformation (+3.0 in Y).
  std::vector<float> deformed;
  deformed.reserve(blases[0].triangles.size() * 9u);
  for (const auto& t : blases[0].triangles) {
    deformed.insert(deformed.end(), {t.v0[0], t.v0[1] + 3.0f, t.v0[2]});
    deformed.insert(deformed.end(), {t.v1[0], t.v1[1] + 3.0f, t.v1[2]});
    deformed.insert(deformed.end(), {t.v2[0], t.v2[1] + 3.0f, t.v2[2]});
  }
  blases[0].updateVerticesAndRefit(deformed);
  if (std::fabs(blases[0].bounds.minY - 2.5f) > 1e-4f || std::fabs(blases[0].bounds.maxY - 3.5f) > 1e-4f) {
    std::fprintf(stderr, "FAIL: BLAS refit bounds mismatch: [%f, %f]\n",
                 blases[0].bounds.minY, blases[0].bounds.maxY);
    return 1;
  }

  // 3. Test barycentric surfels track moving/deforming geometry accurately.
  generateBarycentricSurfels(scene, 512u, 42u);
  if (scene.surfels.size() != 512u) {
    std::fprintf(stderr, "FAIL: expected 512 surfels, got %zu\n", scene.surfels.size());
    return 1;
  }
  const float oldY0 = scene.surfels[0].pos[1];
  // Move every instance up by +2.5 meters and sync barycentric surfels without regenerating!
  for (auto& inst : scene.instances) {
    inst.model[13] += 2.5f;
    std::array<float, 16> m{};
    std::copy(inst.model, inst.model + 16, m.begin());
    const auto inv = mat4Inverse(m);
    std::copy(inv.begin(), inv.end(), inst.invModel);
  }
  syncBarycentricSurfels(scene);
  if (std::fabs((scene.surfels[0].pos[1] - oldY0) - 2.5f) > 1e-4f) {
    std::fprintf(stderr, "FAIL: barycentric surfel did not track instance translation (delta=%f)\n",
                 scene.surfels[0].pos[1] - oldY0);
    return 1;
  }

  std::printf("pe_gi TLAS/BLAS (32 instances) + O(N) refit + 512 barycentric surfels PASSED.\n");

  // 4. Test all 4 WGSL QuasiRay++ compute pipelines end-to-end on real WebGPU hardware.
  fs::wgpu::Context ctx;
  if (!ctx.init(true)) {
    std::fprintf(stderr, "FAIL: WebGPU init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  QuasiRayRenderer renderer;
  if (!renderer.init(ctx, 128u, 72u)) {
    std::fprintf(stderr, "FAIL: QuasiRayRenderer::init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  if (!renderer.uploadScene(scene)) {
    std::fprintf(stderr, "FAIL: uploadScene failed\n");
    return 1;
  }
  CameraSpec cam{};
  cam.eye = {0.0f, 3.0f, 4.0f};
  cam.target = {0.0f, 2.5f, 0.0f};
  RenderParams rp{};
  rp.glassBoundsMin[3] = 4096.0f;
  if (!renderer.renderFrame(cam, rp, 2u, 2u)) {
    std::fprintf(stderr, "FAIL: renderFrame failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  std::vector<uint8_t> rgba;
  if (!renderer.readbackRgba8(rgba) || rgba.size() != 128u * 72u * 4u) {
    std::fprintf(stderr, "FAIL: readbackRgba8 failed\n");
    return 1;
  }
  uint64_t lumSum = 0;
  for (size_t i = 0; i < rgba.size(); i += 4u) {
    lumSum += rgba[i] + rgba[i + 1] + rgba[i + 2];
  }
  if (lumSum == 0) {
    std::fprintf(stderr, "FAIL: rendered image is completely black\n");
    return 1;
  }
  std::printf("pe_gi 4-pass WebGPU WGSL pipeline test PASSED (avg rgb=%.1f).\n",
              static_cast<double>(lumSum) / static_cast<double>(128 * 72 * 3));
  return 0;
}
