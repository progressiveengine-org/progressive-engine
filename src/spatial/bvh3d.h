// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room 3D binned-SAH BVH (`pe_spatial`) for Progressive Engine.
 * Supports fast allocation-free raycast, multi-hit penetration raycastAll,
 * early-out anyHit occlusion, analytic sphere sweep, AABB overlap, collision
 * layer masks, and direct ingestion from `fs::BufferGeometry` and `fs::gltf::Model`
 * (honoring `FS_COLLIDER` / `FS_DRIVABLE` tags).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "engine/math/linear.h"
#include "engine/math/shapes.h"

namespace fs {
class BufferGeometry;
namespace gltf {
struct Model;
}  // namespace gltf
}  // namespace fs

namespace fs::spatial {

namespace Layer {
inline constexpr std::uint32_t kNone = 0u;
inline constexpr std::uint32_t kWorldStatic = 1u << 0;
inline constexpr std::uint32_t kPenetrable = 1u << 1;
inline constexpr std::uint32_t kDrivable = 1u << 2;
inline constexpr std::uint32_t kHitbox = 1u << 3;
inline constexpr std::uint32_t kProjectile = 1u << 4;
inline constexpr std::uint32_t kSoundOcclusion = 1u << 5;
inline constexpr std::uint32_t kTrigger = 1u << 6;
inline constexpr std::uint32_t kAll = 0xFFFFFFFFu;
}  // namespace Layer

struct Triangle {
  Vector3 v0{};
  Vector3 v1{};
  Vector3 v2{};
  std::uint64_t objectId = 0;
  std::uint32_t layerMask = Layer::kWorldStatic;
  std::uint16_t materialTag = 0;
  double thicknessHint = 0.15;
};

struct RayQuery {
  Vector3 origin{};
  Vector3 dir{0, 0, -1};  // Must be unit length.
  double tMin = 0.0;
  double tMax = 1000.0;
  std::uint32_t layerMask = Layer::kAll;
  bool backfaceCull = false;
};

struct RayHit {
  bool hit = false;
  double t = std::numeric_limits<double>::infinity();
  Vector3 point{};
  Vector3 normal{0, 1, 0};
  std::uint32_t triIndex = 0;
  std::uint64_t objectId = 0;
  std::uint32_t layerMask = Layer::kNone;
  std::uint16_t materialTag = 0;
  bool frontFace = true;
};

struct SphereSweepHit {
  bool hit = false;
  double t = 1.0;
  Vector3 center{};
  Vector3 point{};
  Vector3 normal{0, 1, 0};
  std::uint32_t triIndex = 0;
  std::uint64_t objectId = 0;
  std::uint32_t layerMask = Layer::kNone;
  std::uint16_t materialTag = 0;
};

struct BvhStats {
  std::size_t triangleCount = 0;
  std::size_t nodeCount = 0;
  std::size_t leafCount = 0;
  std::size_t maxDepth = 0;
};

class Bvh3D {
 public:
  void clear() noexcept;
  void build(std::vector<Triangle> triangles);

  [[nodiscard]] bool empty() const noexcept { return triangles_.empty(); }
  [[nodiscard]] const BvhStats& stats() const noexcept { return stats_; }
  [[nodiscard]] Box3 worldBounds() const noexcept;
  [[nodiscard]] const std::vector<Triangle>& triangles() const noexcept { return triangles_; }

  [[nodiscard]] RayHit raycast(const RayQuery& query) const noexcept;
  void raycastAll(const RayQuery& query, std::vector<RayHit>& outHits) const;
  [[nodiscard]] bool anyHit(const RayQuery& query) const noexcept;

  [[nodiscard]] SphereSweepHit sweepSphere(const Vector3& origin,
                                           const Vector3& delta,
                                           double radius,
                                           std::uint32_t layerMask = Layer::kAll) const noexcept;

  void overlapAabb(const Box3& box,
                   std::uint32_t layerMask,
                   std::vector<std::uint32_t>& outTriIndices) const;

 private:
  struct Node {
    Box3 bounds{};
    std::uint32_t leftOrFirst = 0;
    std::uint32_t count = 0;
    std::uint32_t layerUnion = Layer::kNone;
  };

  std::vector<Triangle> triangles_;
  std::vector<std::uint32_t> triIndices_;
  std::vector<Node> nodes_;
  BvhStats stats_{};

  std::uint32_t buildRecursive(std::uint32_t first, std::uint32_t count, std::size_t depth);
};

void appendBoxTriangles(std::vector<Triangle>& out,
                        const Vector3& center,
                        const Vector3& halfExtents,
                        std::uint64_t objectId,
                        std::uint32_t layerMask,
                        std::uint16_t materialTag = 0,
                        double thicknessHint = 0.25);

void appendFromBufferGeometry(std::vector<Triangle>& out,
                              const BufferGeometry& geom,
                              std::uint64_t objectId,
                              std::uint32_t layerMask,
                              std::uint16_t materialTag = 0,
                              const Vector3& offset = {},
                              double thicknessHint = 0.20);

void appendFromGltfModel(std::vector<Triangle>& out,
                         const gltf::Model& model,
                         std::uint64_t objectId,
                         std::uint16_t defaultMaterialTag = 0,
                         const Vector3& offset = {},
                         bool preferTaggedColliders = true);

}  // namespace fs::spatial
