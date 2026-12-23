// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine QuasiRay++ Global Illumination (`pe_gi`) — Geometry, BVH & Surfels.
 *
 * Extends the QuasiRay hybrid GI architecture (MIT, Jordan Gibbs 2026) with:
 *   1. True Two-Level TLAS/BLAS BVH (no 15-object cap; supports arbitrary instancing).
 *   2. Fast O(N) BLAS refit for deforming meshes (organic tissue, garments, fluid skins).
 *   3. Mesh-bound barycentric surfels `(instanceId, triId, u, v)` that track deforming
 *      surfaces smoothly across frames without regenerating the GI cache.
 */
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace fs::gi {

constexpr uint32_t kNoTexture = 0xFFFFFFFFu;
constexpr uint32_t kNoOverride = 0xFFFFFFFFu;

enum class MaterialType : uint32_t {
  OpaquePbr = 0u,
  DielectricGlass = 1u,
  SubsurfaceOrganic = 2u,
  FluidVolume = 3u,
};

struct alignas(16) Vec3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float pad = 0.0f;
};

struct Aabb {
  float minX = 1e30f, minY = 1e30f, minZ = 1e30f;
  float maxX = -1e30f, maxY = -1e30f, maxZ = -1e30f;

  void expand(float x, float y, float z) noexcept;
  void expand(const Aabb& other) noexcept;
  [[nodiscard]] float surfaceArea() const noexcept;
  [[nodiscard]] std::array<float, 3> center() const noexcept;
  [[nodiscard]] bool valid() const noexcept { return minX <= maxX && minY <= maxY && minZ <= maxZ; }
};

/// 112-byte GPU-aligned triangle carrying smooth normals and UVs.
struct alignas(16) GpuTriangle {
  float v0[4]{};  // xyz, u0
  float v1[4]{};  // xyz, v0
  float v2[4]{};  // xyz, u1
  float n0[4]{};  // xyz, v1
  float n1[4]{};  // xyz, u2
  float n2[4]{};  // xyz, v2
  uint32_t materialId = 0u;
  uint32_t meshId = 0u;
  uint32_t localTriId = 0u;
  uint32_t flags = 0u;
};
static_assert(sizeof(GpuTriangle) == 112);

/// 32-byte GPU-aligned BVH node used uniformly for both TLAS and BLAS.
struct alignas(16) GpuBvhNode {
  float bmin[3]{};
  uint32_t leftOrFirst = 0u;  // Leaf: first primitive index; Internal: left child index (right = left + 1)
  float bmax[3]{};
  uint32_t count = 0u;        // >0: leaf primitive count; 0: internal node
};
static_assert(sizeof(GpuBvhNode) == 32);

/// 192-byte GPU-aligned TLAS instance referencing a BLAS range inside the unified BVH buffer.
struct alignas(16) GpuTlasInstance {
  float model[16]{};     // Column-major local -> world 4x4 matrix
  float invModel[16]{};  // Column-major world -> local 4x4 matrix
  float bmin[4]{};       // World-space AABB min
  float bmax[4]{};       // World-space AABB max
  uint32_t blasNodeOffset = 0u;
  uint32_t blasTriOffset = 0u;
  uint32_t materialOverride = kNoOverride;
  uint32_t flags = 0u;  // bit 0: casts caustic photons, bit 1: glass/dielectric, bit 2: double-sided
};
static_assert(sizeof(GpuTlasInstance) == 176);

/// 96-byte GPU-aligned PBR + QuasiRay Dielectric + QuasiRay SSS material.
struct alignas(16) GpuMaterial {
  float albedo[4]{1.0f, 1.0f, 1.0f, 1.0f};        // linear RGB, a = transmission/opacity
  float emissive[4]{0.0f, 0.0f, 0.0f, 0.0f};      // linear RGB, a = strength
  float pbr[4]{0.45f, 0.0f, 1.5f, 0.0f};          // roughness, metallic, ior, clearcoat
  float absorption[4]{0.0f, 0.0f, 0.0f, 0.0f};    // Beer-Lambert sigma_a (1/m), w = MaterialType
  float sssRadius[4]{0.0f, 0.0f, 0.0f, 0.0f};     // RGB dipole radius (m), w = sssStrength
  uint32_t albedoTex = kNoTexture;
  uint32_t normalTex = kNoTexture;
  uint32_t roughTex = kNoTexture;
  uint32_t flags = 0u;  // bit 0: ARM packed (G=rough, B=metal), bit 1: UV repeat scale x4, bit 2: UV repeat x8
};
static_assert(sizeof(GpuMaterial) == 96);

/// 80-byte GPU-aligned mesh-bound barycentric surfel for dynamic GI.
struct alignas(16) GpuSurfel {
  float pos[4]{};         // xyz = world position, w = surfel world radius
  float normal[4]{};      // xyz = world unit normal, w = accumulated sample weight
  float irradiance[4]{};  // rgb = cached indirect diffuse irradiance, w = variance
  float bary[4]{};        // u, v, 1 - u - v, triangle area weight
  uint32_t instanceId = 0u;
  uint32_t triId = 0u;    // global index in unified triangle buffer
  uint32_t materialId = 0u;
  uint32_t pad = 0u;
};
static_assert(sizeof(GpuSurfel) == 80);

/// Local-space triangle mesh + Bottom-Level Acceleration Structure (BLAS).
struct Blas {
  std::string name;
  std::vector<GpuTriangle> triangles;
  std::vector<GpuBvhNode> nodes;
  Aabb bounds{};

  /// Builds a binned-SAH BVH over `triangles`. Reorders `triangles` in-place for cache locality.
  void buildSah();

  /// O(N) bottom-up refit after vertex positions/normals are deformed in-place.
  void refit();

  /// Updates vertex positions from a flat xyz float array (3 floats per triangle corner = 9*N) and refits.
  void updateVerticesAndRefit(const std::vector<float>& flatCornerPositions);
};

struct InstanceDesc {
  uint32_t blasIndex = 0u;
  std::array<float, 16> model{
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1};
  uint32_t materialOverride = kNoOverride;
  uint32_t flags = 0u;
};

/// Unified CPU scene ready to pack into WebGPU buffers (`bvhNodes`, `instances`, `triangles`, `materials`, `surfels`).
struct PackedScene {
  std::vector<GpuBvhNode> bvhNodes;         // [0 .. tlasNodeCount) = TLAS, followed by each BLAS
  std::vector<GpuTlasInstance> instances;   // Reordered to match TLAS leaves
  std::vector<GpuTriangle> triangles;       // Concatenated BLAS triangles
  std::vector<GpuMaterial> materials;
  std::vector<GpuSurfel> surfels;
  uint32_t tlasNodeCount = 0u;
  std::vector<uint32_t> blasNodeOffsets;
  std::vector<uint32_t> blasTriOffsets;
};

struct RayHit {
  bool hit = false;
  float t = 1e30f;
  uint32_t instanceIdx = 0u;
  uint32_t globalTriIdx = 0u;
  float u = 0.0f;
  float v = 0.0f;
  std::array<float, 3> pos{};
  std::array<float, 3> normal{};
};

/// Matrix helper utilities (column-major 4x4 matching WGSL `mat4x4<f32>`).
std::array<float, 16> mat4Identity();
std::array<float, 16> mat4Translate(float x, float y, float z);
std::array<float, 16> mat4Scale(float sx, float sy, float sz);
std::array<float, 16> mat4RotateY(float radians);
std::array<float, 16> mat4RotateX(float radians);
std::array<float, 16> mat4RotateZ(float radians);
std::array<float, 16> mat4Mul(const std::array<float, 16>& a, const std::array<float, 16>& b);
std::array<float, 16> mat4Inverse(const std::array<float, 16>& m);
std::array<float, 3> transformPoint(const std::array<float, 16>& m, const std::array<float, 3>& p);
std::array<float, 3> transformNormal(const std::array<float, 16>& invM, const std::array<float, 3>& n);

/// Packs multiple BLAS meshes + arbitrary TLAS instances into GPU-ready unified buffers.
PackedScene packTwoLevelScene(
    const std::vector<Blas>& blases, const std::vector<InstanceDesc>& instances,
    const std::vector<GpuMaterial>& materials);

/// Generates area-weighted mesh-bound barycentric surfels across opaque/SSS instances.
void generateBarycentricSurfels(PackedScene& scene, uint32_t targetCount, uint32_t seed = 1337u);

/// Updates every surfel's world position & normal from its bound `(instanceId, triId, u, v)` after deformation/motion.
void syncBarycentricSurfels(PackedScene& scene);

/// CPU reference two-level ray intersection (mirrors WGSL traversal for deterministic unit testing).
RayHit traceRayCpu(
    const PackedScene& scene, const std::array<float, 3>& origin, const std::array<float, 3>& dir,
    float tMin = 1e-4f, float tMax = 1e20f);

}  // namespace fs::gi
