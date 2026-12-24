// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file spatial_bvh_test.cpp
 * @brief Unit tests for fs::spatial::Bvh3D and geometry ingestion adapters.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "engine/engine.h"
#include "engine/geometries.h"
#include "engine/gltf.h"
#include "spatial/bvh3d.h"

namespace {

using namespace fs::spatial;
using fs::Box3;
using fs::Vector3;

inline constexpr double kEps = 1e-6;

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

[[nodiscard]] inline bool approxEqual(double a, double b, double eps = kEps) noexcept {
  return std::abs(a - b) <= eps;
}

struct RefRayResult {
  bool hit = false;
  double t = 0.0;
  std::uint32_t triIndex = 0;
  std::uint32_t layerMask = Layer::kNone;
  std::uint16_t materialTag = 0;
  bool frontFace = true;
};

RefRayResult bruteForceRaycast(const std::vector<Triangle>& tris, const RayQuery& q) {
  RefRayResult best{};
  bool hasBest = false;
  for (std::uint32_t triIndex = 0; triIndex < tris.size(); ++triIndex) {
    const Triangle& tri = tris[triIndex];
    if ((tri.layerMask & q.layerMask) == 0u) {
      continue;
    }
    const Vector3 e1 = tri.v1 - tri.v0;
    const Vector3 e2 = tri.v2 - tri.v0;
    const Vector3 pvec = q.dir.clone().cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) <= 1e-12) {
      continue;
    }
    const bool front = det > 0.0;
    if (q.backfaceCull && !front) {
      continue;
    }
    const double invDet = 1.0 / det;
    const Vector3 tvec = q.origin - tri.v0;
    const double u = tvec.dot(pvec) * invDet;
    if (u < -1e-9 || u > 1.0 + 1e-9) {
      continue;
    }
    const Vector3 qvec = tvec.clone().cross(e1);
    const double v = q.dir.dot(qvec) * invDet;
    if (v < -1e-9 || u + v > 1.0 + 1e-9) {
      continue;
    }
    const double t = e2.dot(qvec) * invDet;
    if (t < q.tMin || t > q.tMax) {
      continue;
    }
    if (!hasBest || t < best.t - 1e-12 ||
        (std::abs(t - best.t) <= 1e-12 && triIndex < best.triIndex)) {
      hasBest = true;
      best.hit = true;
      best.t = t;
      best.triIndex = triIndex;
      best.layerMask = tri.layerMask;
      best.materialTag = tri.materialTag;
      best.frontFace = front;
    }
  }
  return best;
}

void testEmptyAndBasicQueries() {
  Bvh3D bvh;
  CHECK(bvh.empty(), "newly constructed BVH is empty");
  CHECK(bvh.stats().triangleCount == 0u && bvh.stats().nodeCount == 0u, "empty stats");
  CHECK(bvh.worldBounds().isEmpty(), "empty worldBounds is empty");

  RayQuery q{};
  q.origin = Vector3{0.0, 0.0, 0.0};
  q.dir = Vector3{0.0, 0.0, -1.0};
  CHECK(!bvh.raycast(q).hit, "empty raycast misses");
  CHECK(!bvh.anyHit(q), "empty anyHit returns false");

  std::vector<RayHit> hits;
  bvh.raycastAll(q, hits);
  CHECK(hits.empty(), "empty raycastAll returns no hits");

  std::vector<std::uint32_t> overlaps;
  Box3 box(Vector3{-1.0, -1.0, -1.0}, Vector3{1.0, 1.0, 1.0});
  bvh.overlapAabb(box, Layer::kAll, overlaps);
  CHECK(overlaps.empty(), "empty overlapAabb returns none");

  const SphereSweepHit sweep = bvh.sweepSphere(Vector3{0.0, 1.0, 0.0},
                                               Vector3{0.0, -5.0, 0.0}, 0.3);
  CHECK(!sweep.hit, "empty sweepSphere misses");
}

void testRaycastAgainstBruteForce() {
  std::vector<Triangle> tris;
  // Structured scene: floor, four walls, pillars, platforms, parked blocks.
  appendBoxTriangles(tris, {0.0, -0.15, 0.0}, {20.0, 0.15, 20.0}, 1u, Layer::kWorldStatic, 1u, 0.30);
  appendBoxTriangles(tris, {0.0, 2.0, -10.0}, {20.0, 2.0, 0.30}, 2u, Layer::kWorldStatic, 2u, 0.30);
  appendBoxTriangles(tris, {-10.0, 2.0, 0.0}, {0.30, 2.0, 20.0}, 3u, Layer::kWorldStatic, 3u, 0.30);
  appendBoxTriangles(tris, {10.0, 2.0, 0.0}, {0.30, 2.0, 20.0}, 4u, Layer::kWorldStatic, 4u, 0.30);

  for (int i = 0; i < 16; ++i) {
    const double x = -8.0 + static_cast<double>(i % 4) * 5.3;
    const double z = -7.0 + static_cast<double>(i / 4) * 4.7;
    const double h = 0.6 + static_cast<double>(i % 5) * 0.5;
    const std::uint32_t layer = (i % 3 == 0) ? (Layer::kWorldStatic | Layer::kPenetrable)
                                             : Layer::kWorldStatic;
    appendBoxTriangles(tris, {x, h, z}, {0.35 + 0.1 * (i % 3), h, 0.40},
                       static_cast<std::uint64_t>(10 + i), layer,
                       static_cast<std::uint16_t>(10 + i), 0.25);
  }

  Bvh3D bvh;
  bvh.build(tris);
  CHECK(bvh.stats().triangleCount == tris.size(), "triangleCount matches");
  CHECK(bvh.stats().nodeCount >= 1u && bvh.stats().leafCount >= 1u, "tree stats populated");

  // Deterministic LCG so test is reproducible without external RNG.
  std::uint64_t state = 0x123456789ABCDEF0ULL;
  auto next01 = [&]() -> double {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>((state >> 11) & ((1ULL << 53) - 1ULL)) /
           static_cast<double>(1ULL << 53);
  };

  int hitCount = 0;
  for (int r = 0; r < 100; ++r) {
    const Vector3 origin{
        (next01() - 0.5) * 18.0,
        0.2 + next01() * 3.8,
        (next01() - 0.5) * 18.0,
    };
    Vector3 dir{
        next01() * 2.0 - 1.0,
        next01() * 2.0 - 1.0,
        next01() * 2.0 - 1.0,
    };
    dir.normalize();

    RayQuery q{};
    q.origin = origin;
    q.dir = dir;
    q.tMin = 1e-4;
    q.tMax = 60.0;
    q.layerMask = (r % 4 == 0) ? (Layer::kWorldStatic | Layer::kPenetrable) : Layer::kWorldStatic;
    q.backfaceCull = false;

    const RayHit got = bvh.raycast(q);
    const RefRayResult ref = bruteForceRaycast(tris, q);
    CHECK(got.hit == ref.hit, "ray %d hit mismatch (got=%d ref=%d)", r, got.hit ? 1 : 0, ref.hit ? 1 : 0);
    if (got.hit && ref.hit) {
      ++hitCount;
      CHECK(approxEqual(got.t, ref.t, 1e-5), "ray %d t mismatch (got=%.6f ref=%.6f)", r, got.t, ref.t);
      CHECK(got.triIndex == ref.triIndex, "ray %d triIndex mismatch (got=%u ref=%u)",
            r, got.triIndex, ref.triIndex);
      CHECK(got.layerMask == ref.layerMask, "ray %d layerMask mismatch", r);
      CHECK(got.materialTag == ref.materialTag, "ray %d materialTag mismatch", r);
    }

    const bool any = bvh.anyHit(q);
    CHECK(any == ref.hit, "ray %d anyHit mismatch", r);
  }
  CHECK(hitCount > 20, "random rays produced meaningful hits (%d)", hitCount);
}

void testRaycastAllAndAnyHit() {
  std::vector<Triangle> tris;
  // Three parallel thin walls at z = -2, -5, -8 (each slab 0.1m thick).
  appendBoxTriangles(tris, {0.0, 1.0, -2.0}, {2.0, 1.0, 0.05}, 101u, Layer::kWorldStatic, 1u, 0.10);
  appendBoxTriangles(tris, {0.0, 1.0, -5.0}, {2.0, 1.0, 0.05}, 102u, Layer::kWorldStatic, 2u, 0.10);
  appendBoxTriangles(tris, {0.0, 1.0, -8.0}, {2.0, 1.0, 0.05}, 103u, Layer::kPenetrable, 3u, 0.10);

  Bvh3D bvh;
  bvh.build(tris);

  RayQuery q{};
  q.origin = Vector3{0.5, 1.0, 0.0};
  q.dir = Vector3{0.0, 0.0, -1.0};
  q.tMin = 0.0;
  q.tMax = 20.0;
  q.layerMask = Layer::kAll;

  std::vector<RayHit> hits;
  bvh.raycastAll(q, hits);
  // Each of the 3 boxes contributes 2 face crossings (front and back) along the ray.
  CHECK(hits.size() == 6u, "expected 6 crossings through 3 walls, got %zu", hits.size());
  for (std::size_t i = 1; i < hits.size(); ++i) {
    CHECK(hits[i].t >= hits[i - 1].t - 1e-12, "raycastAll hits sorted ascending by t");
  }
  CHECK(approxEqual(hits[0].t, 1.95, 1e-5), "first hit at z=-1.95 (t=%.6f)", hits[0].t);
  CHECK(approxEqual(hits[1].t, 2.05, 1e-5), "second hit at z=-2.05 (t=%.6f)", hits[1].t);
  CHECK(hits[0].objectId == 101u && hits[0].frontFace, "first hit is front face of wall 101");
  CHECK(!hits[1].frontFace, "second hit is back face of wall 101");
  CHECK(hits[4].objectId == 103u && hits[5].objectId == 103u, "penetrable wall 103 crossings at end");

  // Layer filtering: ignoring Penetrable leaves only 4 crossings (walls 101 and 102).
  q.layerMask = Layer::kWorldStatic;
  bvh.raycastAll(q, hits);
  CHECK(hits.size() == 4u, "filtered raycastAll expected 4 crossings, got %zu", hits.size());
  CHECK(bvh.anyHit(q), "anyHit LOS blocked by wall 101");

  // Short range LOS clear before first wall.
  RayQuery losShort = q;
  losShort.tMax = 1.5;
  CHECK(!bvh.anyHit(losShort), "anyHit LOS clear before wall 101");

  // Sideways offset ray clear of all walls.
  RayQuery losClear = q;
  losClear.origin = Vector3{5.0, 1.0, 0.0};
  CHECK(!bvh.anyHit(losClear), "anyHit LOS clear beside walls");

  // Penetrable-only query ignores world-static walls and hits wall 103.
  RayQuery losPen = q;
  losPen.layerMask = Layer::kPenetrable;
  CHECK(bvh.anyHit(losPen), "anyHit hits penetrable wall 103");
  const RayHit penHit = bvh.raycast(losPen);
  CHECK(penHit.hit && approxEqual(penHit.t, 7.95, 1e-5), "penetrable wall at z=-7.95");
}

void testSweepSphere() {
  std::vector<Triangle> tris;
  // Floor slab: top at y = 0.0 (thickness 0.2)
  appendBoxTriangles(tris, {0.0, -0.1, 0.0}, {10.0, 0.1, 10.0}, 1u, Layer::kWorldStatic, 1u, 0.2);
  // Wall at x = 3.0 (half-thickness 0.1)
  appendBoxTriangles(tris, {3.0, 2.0, 0.0}, {0.1, 2.0, 5.0}, 2u, Layer::kWorldStatic, 2u, 0.2);
  // Thin plate at z = -4.0 (half-thickness 0.01)
  appendBoxTriangles(tris, {0.0, 2.0, -4.0}, {2.0, 2.0, 0.01}, 3u, Layer::kWorldStatic, 3u, 0.02);

  Bvh3D bvh;
  bvh.build(tris);

  // 1. Drop onto floor: origin (5, 2, 5), delta (0, -4, 0), radius 0.5.
  // Floor top y = 0 => center stops at y = 0.5 => t = (2 - 0.5) / 4 = 0.375.
  const SphereSweepHit floorHit = bvh.sweepSphere(
      Vector3{5.0, 2.0, 5.0}, Vector3{0.0, -4.0, 0.0}, 0.5);
  CHECK(floorHit.hit, "sweepSphere hits floor");
  CHECK(approxEqual(floorHit.t, 0.375, 1e-5), "floor sweep t=%.6f", floorHit.t);
  CHECK(approxEqual(floorHit.normal.y, 1.0, 1e-5), "floor sweep normal points up (y=%.6f)", floorHit.normal.y);
  CHECK(approxEqual(floorHit.center.y, 0.5, 1e-5), "floor sweep center y=%.6f", floorHit.center.y);

  // 2. Sweep into wall at x=3: origin (0, 1, 0), delta (5, 0, 0), radius 0.5.
  // Wall face x = 2.9 => center stops at x = 2.4 => t = 2.4 / 5 = 0.48.
  const SphereSweepHit wallHit = bvh.sweepSphere(
      Vector3{0.0, 1.0, 0.0}, Vector3{5.0, 0.0, 0.0}, 0.5);
  CHECK(wallHit.hit, "sweepSphere hits wall");
  CHECK(approxEqual(wallHit.t, 0.48, 1e-5), "wall sweep t=%.6f", wallHit.t);
  CHECK(approxEqual(wallHit.normal.x, -1.0, 1e-5), "wall sweep normal points -x (x=%.6f)", wallHit.normal.x);
  CHECK(approxEqual(wallHit.center.x, 2.4, 1e-5), "wall sweep center x=%.6f", wallHit.center.x);

  // 3. Sweep into thin plate at z=-4: origin (0, 2, 0), delta (0, 0, -5), radius 0.25.
  // Plate front face z = -3.99 => center stops at z = -3.74 => t = 3.74 / 5 = 0.748.
  const SphereSweepHit plateHit = bvh.sweepSphere(
      Vector3{0.0, 2.0, 0.0}, Vector3{0.0, 0.0, -5.0}, 0.25);
  CHECK(plateHit.hit, "sweepSphere hits thin plate");
  CHECK(approxEqual(plateHit.t, 0.748, 1e-4), "plate sweep t=%.6f", plateHit.t);
  CHECK(approxEqual(plateHit.normal.z, 1.0, 1e-5), "plate sweep normal points +z (z=%.6f)", plateHit.normal.z);

  // 4. Sweep missing all obstacles.
  const SphereSweepHit miss = bvh.sweepSphere(
      Vector3{-5.0, 3.0, 5.0}, Vector3{0.0, 1.0, 0.0}, 0.3);
  CHECK(!miss.hit, "upward sweep in open space misses");
}

void testOverlapAabbLayerMasking() {
  std::vector<Triangle> tris;
  appendBoxTriangles(tris, {0.0, 1.0, 0.0}, {1.0, 1.0, 1.0}, 1u, Layer::kWorldStatic);
  appendBoxTriangles(tris, {0.5, 1.0, 0.0}, {1.0, 1.0, 1.0}, 2u, Layer::kDrivable);
  appendBoxTriangles(tris, {0.0, 1.0, 0.5}, {1.0, 1.0, 1.0}, 3u, Layer::kPenetrable);
  appendBoxTriangles(tris, {10.0, 1.0, 10.0}, {1.0, 1.0, 1.0}, 4u, Layer::kWorldStatic);

  Bvh3D bvh;
  bvh.build(tris);

  Box3 queryBox(Vector3{-1.5, -0.5, -1.5}, Vector3{1.5, 2.5, 1.5});
  std::vector<std::uint32_t> got;

  bvh.overlapAabb(queryBox, Layer::kWorldStatic, got);
  // Overlaps box 1 (world static); boxes 2 (drivable) and 3 (penetrable) are masked out.
  CHECK(got.size() == 12u, "world static overlap expected 12 triangles (1 box), got %zu", got.size());
  for (std::uint32_t idx : got) {
    CHECK(bvh.triangles()[idx].objectId == 1u, "only object 1 in kWorldStatic overlap");
  }

  bvh.overlapAabb(queryBox, Layer::kDrivable, got);
  CHECK(got.size() == 12u, "drivable overlap expected 12 triangles, got %zu", got.size());
  for (std::uint32_t idx : got) {
    CHECK(bvh.triangles()[idx].objectId == 2u, "only object 2 in kDrivable overlap");
  }

  bvh.overlapAabb(queryBox, Layer::kPenetrable, got);
  CHECK(got.size() == 12u, "penetrable overlap expected 12 triangles, got %zu", got.size());
  for (std::uint32_t idx : got) {
    CHECK(bvh.triangles()[idx].objectId == 3u, "only object 3 in kPenetrable overlap");
  }

  bvh.overlapAabb(queryBox, Layer::kWorldStatic | Layer::kDrivable | Layer::kPenetrable, got);
  CHECK(got.size() == 36u, "combined layer overlap expected 36 triangles, got %zu", got.size());

  Box3 farBox(Vector3{100.0, 100.0, 100.0}, Vector3{101.0, 101.0, 101.0});
  bvh.overlapAabb(farBox, Layer::kAll, got);
  CHECK(got.empty(), "far box overlaps nothing");
}

void testGeometryAndGltfAdapters() {
  // 1. BufferGeometry adapter via fs::boxGeometry(2, 2, 2).
  auto box = fs::boxGeometry(2.0, 2.0, 2.0);
  CHECK(box != nullptr, "boxGeometry created");

  std::vector<Triangle> geomTris;
  appendFromBufferGeometry(geomTris, *box, 42u, Layer::kWorldStatic, 7u, Vector3{1.0, 2.0, 3.0}, 0.25);
  CHECK(geomTris.size() == 12u, "boxGeometry produces 12 triangles, got %zu", geomTris.size());

  Bvh3D geomBvh;
  geomBvh.build(geomTris);
  RayQuery q{};
  q.origin = Vector3{10.0, 2.0, 3.0};
  q.dir = Vector3{-1.0, 0.0, 0.0};
  q.tMin = 0.0;
  q.tMax = 20.0;
  q.layerMask = Layer::kWorldStatic;
  const RayHit hit = geomBvh.raycast(q);
  CHECK(hit.hit, "ray hits offset boxGeometry");
  CHECK(approxEqual(hit.t, 8.0, 1e-4), "hit at +X face x=2.0 (t=%.6f)", hit.t);
  CHECK(hit.objectId == 42u && hit.materialTag == 7u, "adapter preserved objectId and materialTag");

  // 2. glTF Model adapter with colliderTag / drivableTag precedence.
  fs::gltf::Model model{};
  fs::gltf::Primitive renderOnly{};
  renderOnly.pos = {
      0.0f, 0.0f, 0.0f,
      1.0f, 0.0f, 0.0f,
      0.0f, 1.0f, 0.0f,
  };
  renderOnly.index = {0u, 1u, 2u};
  renderOnly.meshName = "VisualMesh";

  fs::gltf::Primitive colliderPrim{};
  colliderPrim.pos = {
      -2.0f, 0.0f, -2.0f,
       2.0f, 0.0f, -2.0f,
       2.0f, 0.0f,  2.0f,
      -2.0f, 0.0f, -2.0f,
       2.0f, 0.0f,  2.0f,
      -2.0f, 0.0f,  2.0f,
  };
  colliderPrim.index = {0u, 1u, 2u, 3u, 4u, 5u};
  colliderPrim.colliderTag = true;
  colliderPrim.meshName = "FS_COLLIDER_Road";

  fs::gltf::Primitive drivablePrim{};
  drivablePrim.pos = {
      5.0f, 0.0f, -2.0f,
      9.0f, 0.0f, -2.0f,
      9.0f, 0.0f,  2.0f,
      5.0f, 0.0f, -2.0f,
      9.0f, 0.0f,  2.0f,
      5.0f, 0.0f,  2.0f,
  };
  drivablePrim.index = {0u, 1u, 2u, 3u, 4u, 5u};
  drivablePrim.drivableTag = true;
  drivablePrim.meshName = "FS_DRIVABLE_Lane";

  model.prims.push_back(renderOnly);
  model.prims.push_back(colliderPrim);
  model.prims.push_back(drivablePrim);

  std::vector<Triangle> gltfTris;
  appendFromGltfModel(gltfTris, model, 77u, 5u, Vector3{0.0, 1.0, 0.0}, true);
  // Preferring tagged colliders skips renderOnly, retaining 2 + 2 triangles.
  CHECK(gltfTris.size() == 4u, "tagged glTF adapter expected 4 triangles, got %zu", gltfTris.size());

  Bvh3D gltfBvh;
  gltfBvh.build(gltfTris);

  RayQuery drivableRay{};
  drivableRay.origin = Vector3{7.0, 5.0, 0.0};
  drivableRay.dir = Vector3{0.0, -1.0, 0.0};
  drivableRay.layerMask = Layer::kDrivable;
  const RayHit dHit = gltfBvh.raycast(drivableRay);
  CHECK(dHit.hit && approxEqual(dHit.t, 4.0, 1e-4), "FS_DRIVABLE prim hit at y=1");
  CHECK((dHit.layerMask & Layer::kDrivable) != 0u, "FS_DRIVABLE sets kDrivable layer");

  RayQuery colliderRay{};
  colliderRay.origin = Vector3{0.0, 5.0, 0.0};
  colliderRay.dir = Vector3{0.0, -1.0, 0.0};
  colliderRay.layerMask = Layer::kDrivable;
  CHECK(!gltfBvh.raycast(colliderRay).hit, "collider prim is not on kDrivable layer");

  colliderRay.layerMask = Layer::kWorldStatic;
  const RayHit cHit = gltfBvh.raycast(colliderRay);
  CHECK(cHit.hit && approxEqual(cHit.t, 4.0, 1e-4), "FS_COLLIDER prim hit on kWorldStatic");
  CHECK((cHit.layerMask & Layer::kSoundOcclusion) != 0u, "FS_COLLIDER sets kSoundOcclusion");
}

}  // namespace

int main() {
  testEmptyAndBasicQueries();
  testRaycastAgainstBruteForce();
  testRaycastAllAndAnyHit();
  testSweepSphere();
  testOverlapAabbLayerMasking();
  testGeometryAndGltfAdapters();

  if (failures > 0) {
    std::printf("spatial_bvh_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("spatial_bvh_test: OK\n");
  return 0;
}
