// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file navmesh3d_test.cpp
 * @brief Unit tests for fs::spatial::NavMesh3D multi-floor navigation.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <vector>

#include "spatial/bvh3d.h"
#include "spatial/navmesh3d.h"

namespace {

using namespace fs::spatial;
using fs::Vector3;

inline constexpr double kEps = 1e-4;
inline constexpr double kPi = 3.14159265358979323846;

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

struct PillarAabb {
  Vector3 center;
  Vector3 halfExtents;
};

struct GarageScene {
  Bvh3D bvh;
  std::vector<PillarAabb> pillars;
};

void appendRampQuadUp(std::vector<Triangle>& out,
                      const Vector3& v0,
                      const Vector3& v1,
                      const Vector3& v2,
                      const Vector3& v3,
                      std::uint64_t objectId,
                      std::uint32_t layerMask) {
  // Ensure upward-facing winding (+Y normal) regardless of input vertex order.
  const Vector3 n1 = (v1 - v0).clone().cross(v2 - v0);
  if (n1.y >= 0.0) {
    out.push_back(Triangle{v0, v1, v2, objectId, layerMask, 0u, 0.20});
  } else {
    out.push_back(Triangle{v0, v2, v1, objectId, layerMask, 0u, 0.20});
  }
  const Vector3 n2 = (v2 - v0).clone().cross(v3 - v0);
  if (n2.y >= 0.0) {
    out.push_back(Triangle{v0, v2, v3, objectId, layerMask, 0u, 0.20});
  } else {
    out.push_back(Triangle{v0, v3, v2, objectId, layerMask, 0u, 0.20});
  }
}

GarageScene buildGarageScene() {
  std::vector<Triangle> tris;
  std::vector<PillarAabb> pillars;

  // Floor 0 slab: top at y = 0.0, thickness 0.30.
  appendBoxTriangles(tris, {0.0, -0.15, 0.0}, {12.0, 0.15, 12.0},
                     1u, Layer::kWorldStatic, 1u, 0.30);

  // Floor 1 slab: top at y = 3.2, thickness 0.30, with east cutout
  // x in [6, 12], z in [-8, 8].
  appendBoxTriangles(tris, {-3.0, 3.05, 0.0}, {9.0, 0.15, 12.0},
                     2u, Layer::kWorldStatic, 2u, 0.30);
  appendBoxTriangles(tris, {9.0, 3.05, -10.0}, {3.0, 0.15, 2.0},
                     3u, Layer::kWorldStatic, 2u, 0.30);
  appendBoxTriangles(tris, {9.0, 3.05, 10.0}, {3.0, 0.15, 2.0},
                     4u, Layer::kWorldStatic, 2u, 0.30);

  // Roof slab: bottom at y = 5.7, top at y = 6.0.
  appendBoxTriangles(tris, {0.0, 5.85, 0.0}, {12.0, 0.15, 12.0},
                     5u, Layer::kWorldStatic, 2u, 0.30);

  // Top ramp landing connecting ramp top (z = 7) to Floor 1 edge (z = 8).
  appendBoxTriangles(tris, {9.0, 3.05, 7.5}, {2.25, 0.15, 0.5},
                     6u, Layer::kWorldStatic, 3u, 0.30);

  // Inclined ramp from (x = 9, z = -7, y = 0.0) to (x = 9, z = 7, y = 3.2),
  // width 4.5 m (x in [6.75, 11.25]).
  const Vector3 rbl{6.75, 0.0, -7.0};
  const Vector3 rbr{11.25, 0.0, -7.0};
  const Vector3 rtr{11.25, 3.2, 7.0};
  const Vector3 rtl{6.75, 3.2, 7.0};
  appendRampQuadUp(tris, rbl, rbr, rtr, rtl, 7u, Layer::kWorldStatic);

  // Solid concrete pillar pairs on Floor 0 (y in [0, 2.9]) and Floor 1 (y in [3.2, 5.7]).
  const auto addPillarPair = [&](double px, double pz, double halfWidth, std::uint64_t baseId) {
    appendBoxTriangles(tris, {px, 1.45, pz}, {halfWidth, 1.45, halfWidth},
                       baseId, Layer::kWorldStatic, 4u, 0.25);
    pillars.push_back(PillarAabb{{px, 1.45, pz}, {halfWidth, 1.45, halfWidth}});
    appendBoxTriangles(tris, {px, 4.45, pz}, {halfWidth, 1.25, halfWidth},
                       baseId + 1u, Layer::kWorldStatic, 4u, 0.25);
    pillars.push_back(PillarAabb{{px, 4.45, pz}, {halfWidth, 1.25, halfWidth}});
  };
  addPillarPair(0.0, 0.0, 0.60, 10u);
  addPillarPair(4.8, -4.8, 0.50, 12u);
  addPillarPair(-4.8, 1.6, 0.50, 14u);

  // Sealed room on Floor 0: interior x in [-10.5, -7.0], z in [4.0, 7.5].
  // Walls span from Floor 0 (y = 0) to Floor 1 underside (y = 2.9).
  appendBoxTriangles(tris, {-8.75, 1.45, 3.85}, {1.90, 1.45, 0.15},
                     20u, Layer::kWorldStatic, 5u, 0.25);
  appendBoxTriangles(tris, {-8.75, 1.45, 7.65}, {1.90, 1.45, 0.15},
                     21u, Layer::kWorldStatic, 5u, 0.25);
  appendBoxTriangles(tris, {-10.65, 1.45, 5.75}, {0.15, 1.45, 2.05},
                     22u, Layer::kWorldStatic, 5u, 0.25);
  appendBoxTriangles(tris, {-6.85, 1.45, 5.75}, {0.15, 1.45, 2.05},
                     23u, Layer::kWorldStatic, 5u, 0.25);

  GarageScene scene{};
  scene.bvh.build(std::move(tris));
  scene.pillars = std::move(pillars);
  return scene;
}

void testMultiFloorDiscovery(const GarageScene& scene) {
  NavMesh3D nav;
  nav.buildFromBvh(scene.bvh, Vector3{-12.0, -0.5, -12.0}, Vector3{12.0, 6.5, 12.0});

  CHECK(!nav.empty(), "navmesh built nodes");
  CHECK(nav.stats().node_count == nav.nodes().size(), "stats node_count matches");
  CHECK(nav.stats().grid_x >= 1 && nav.stats().grid_z >= 1, "grid dims positive");
  CHECK(nav.stats().edge_count > 0u, "edges generated");
  CHECK(approxEqual(nav.stats().min_y, 0.0, 1e-3), "min_y ~ 0.0 (got %.4f)", nav.stats().min_y);
  CHECK(nav.stats().max_y >= 3.2 - 1e-3, "max_y >= 3.2 (got %.4f)", nav.stats().max_y);

  // Stacked nodes on Floor 0 (y ~ 0) and Floor 1 (y ~ 3.2) at the same (gx, gz).
  int stackedColumns = 0;
  for (const NavNode& base : nav.nodes()) {
    if (std::abs(base.position.y - 0.0) > 0.05) {
      continue;
    }
    for (const NavNode& other : nav.nodes()) {
      if (other.gx == base.gx && other.gz == base.gz &&
          std::abs(other.position.y - 3.2) <= 0.05) {
        ++stackedColumns;
        break;
      }
    }
  }
  CHECK(stackedColumns > 10, "expected many stacked Floor 0 / Floor 1 columns (got %d)",
        stackedColumns);

  // Check no nodes inside solid pillars, on ceiling undersides, or exceeding slope.
  const double minNormalY = std::cos(36.0 * kPi / 180.0) - 1e-6;
  int insidePillarCount = 0;
  int ceilingNodeCount = 0;
  int badNormalCount = 0;

  for (const NavNode& node : nav.nodes()) {
    if (node.normal.y + 1e-6 < minNormalY) {
      ++badNormalCount;
    }
    if (approxEqual(node.position.y, 2.9, 0.08) || approxEqual(node.position.y, 5.7, 0.08)) {
      ++ceilingNodeCount;
    }
    for (const PillarAabb& pillar : scene.pillars) {
      const bool insideX =
          std::abs(node.position.x - pillar.center.x) < pillar.halfExtents.x - 1e-4;
      const bool insideY =
          node.position.y >= pillar.center.y - pillar.halfExtents.y - 1e-3 &&
          node.position.y <= pillar.center.y + pillar.halfExtents.y + 1e-3;
      const bool insideZ =
          std::abs(node.position.z - pillar.center.z) < pillar.halfExtents.z - 1e-4;
      if (insideX && insideY && insideZ) {
        ++insidePillarCount;
      }
    }
  }
  CHECK(insidePillarCount == 0, "zero nodes inside solid pillars (got %d)", insidePillarCount);
  CHECK(ceilingNodeCount == 0, "zero nodes on ceiling undersides (got %d)", ceilingNodeCount);
  CHECK(badNormalCount == 0, "all nodes have walkable upward normals (got %d)", badNormalCount);

  // findNearestNode respects vertical floor selection.
  const std::uint32_t floor0Id = nav.findNearestNode(Vector3{-8.0, 0.0, -6.4});
  const std::uint32_t floor1Id = nav.findNearestNode(Vector3{-8.0, 3.2, -6.4});
  CHECK(floor0Id != std::numeric_limits<std::uint32_t>::max(), "floor 0 node found");
  CHECK(floor1Id != std::numeric_limits<std::uint32_t>::max(), "floor 1 node found");
  if (floor0Id != std::numeric_limits<std::uint32_t>::max() &&
      floor1Id != std::numeric_limits<std::uint32_t>::max()) {
    CHECK(approxEqual(nav.nodes()[floor0Id].position.y, 0.0, 0.05),
          "floor 0 query snapped to y=%.3f", nav.nodes()[floor0Id].position.y);
    CHECK(approxEqual(nav.nodes()[floor1Id].position.y, 3.2, 0.05),
          "floor 1 query snapped to y=%.3f", nav.nodes()[floor1Id].position.y);
  }
}

void testMultiFloorRampPathfinding(const GarageScene& scene) {
  NavMesh3D nav;
  nav.buildFromBvh(scene.bvh, Vector3{-12.0, -0.5, -12.0}, Vector3{12.0, 6.5, 12.0});

  std::vector<Vector3> path;
  const bool ok = nav.findPath(Vector3{-8.0, 0.0, -6.0}, Vector3{-8.0, 3.2, 6.0}, path, &scene.bvh);
  CHECK(ok, "multi-floor ramp path found");
  CHECK(!path.empty(), "path has waypoints");

  if (!ok || path.empty()) {
    return;
  }

  CHECK(approxEqual(path.back().y, 3.2, 0.08), "path ends on Floor 1 (y=%.3f)", path.back().y);
  CHECK(std::abs(path.back().x - (-8.0)) <= 1.6 && std::abs(path.back().z - 6.0) <= 1.6,
        "path ends near Floor 1 goal (%.2f, %.2f, %.2f)",
        path.back().x, path.back().y, path.back().z);

  // Verify smooth monotonic elevation climb via the east ramp and no pillars penetrated.
  double prevY = 0.0;
  bool usedRampMidElevation = false;
  int largeDrops = 0;
  int pillarHits = 0;

  for (const Vector3& wp : path) {
    if (wp.y < prevY - 0.05) {
      ++largeDrops;
    }
    prevY = std::max(prevY, wp.y);
    if (wp.y > 0.4 && wp.y < 2.8) {
      usedRampMidElevation = true;
      CHECK(wp.x > 5.0, "mid-elevation waypoint is on east ramp (x=%.2f)", wp.x);
    }
    for (const PillarAabb& pillar : scene.pillars) {
      const bool insideX = std::abs(wp.x - pillar.center.x) < pillar.halfExtents.x + 1e-3;
      const bool insideY = wp.y > pillar.center.y - pillar.halfExtents.y - 1e-3 &&
                           wp.y < pillar.center.y + pillar.halfExtents.y + 1e-3;
      const bool insideZ = std::abs(wp.z - pillar.center.z) < pillar.halfExtents.z + 1e-3;
      if (insideX && insideY && insideZ) {
        ++pillarHits;
      }
    }
  }
  CHECK(usedRampMidElevation, "path climbs through ramp mid-elevations");
  CHECK(largeDrops == 0, "path elevation never drops sharply (got %d)", largeDrops);
  CHECK(pillarHits == 0, "multi-floor path avoids all pillars (got %d)", pillarHits);

  // Also verify path works without string-pulling (bvh = nullptr).
  std::vector<Vector3> rawPath;
  CHECK(nav.findPath(Vector3{-8.0, 0.0, -6.0}, Vector3{-8.0, 3.2, 6.0}, rawPath, nullptr),
        "multi-floor path found without string pulling");
  CHECK(rawPath.size() >= path.size(),
        "string-pulled path is no longer than raw path (%zu vs %zu)",
        path.size(), rawPath.size());
}

void testFloor0ObstacleAvoidance(const GarageScene& scene) {
  NavMesh3D nav;
  nav.buildFromBvh(scene.bvh, Vector3{-12.0, -0.5, -12.0}, Vector3{12.0, 6.5, 12.0});

  std::vector<Vector3> path;
  const bool ok = nav.findPath(Vector3{-6.0, 0.0, 0.0}, Vector3{6.0, 0.0, 0.0}, path, &scene.bvh);
  CHECK(ok, "floor 0 pillar avoidance path found");
  CHECK(path.size() >= 2u, "floor 0 detour path has intermediate/bend waypoints (got %zu)",
        path.size());

  if (!ok) {
    return;
  }

  // Verify no waypoint inside any pillar AABB and path stays on Floor 0.
  int pillarHits = 0;
  int offFloorCount = 0;
  for (const Vector3& wp : path) {
    if (!approxEqual(wp.y, 0.0, 0.1)) {
      ++offFloorCount;
    }
    for (const PillarAabb& pillar : scene.pillars) {
      const bool insideX = std::abs(wp.x - pillar.center.x) < pillar.halfExtents.x + 1e-3;
      const bool insideY = wp.y > pillar.center.y - pillar.halfExtents.y - 1e-3 &&
                           wp.y < pillar.center.y + pillar.halfExtents.y + 1e-3;
      const bool insideZ = std::abs(wp.z - pillar.center.z) < pillar.halfExtents.z + 1e-3;
      if (insideX && insideY && insideZ) {
        ++pillarHits;
      }
    }
  }
  CHECK(pillarHits == 0, "no waypoint inside pillar AABB (got %d)", pillarHits);
  CHECK(offFloorCount == 0, "floor 0 path stays on y ~ 0 (got %d off-floor)", offFloorCount);

  // Also verify segments between consecutive waypoints do not clip obstacles.
  const Vector3 startWaist{-6.0, 0.85, 0.0};
  for (std::size_t i = 0; i < path.size(); ++i) {
    const Vector3 segStart = (i == 0) ? startWaist : (path[i - 1] + Vector3{0.0, 0.85, 0.0});
    const Vector3 segEnd = path[i] + Vector3{0.0, 0.85, 0.0};
    const SphereSweepHit hit =
        scene.bvh.sweepSphere(segStart, segEnd - segStart, 0.25, Layer::kWorldStatic);
    CHECK(!hit.hit || hit.t >= 0.98, "path segment %zu clear of obstacles", i);
  }
}

void testUnreachableSealedRoom(const GarageScene& scene) {
  NavMesh3D nav;
  nav.buildFromBvh(scene.bvh, Vector3{-12.0, -0.5, -12.0}, Vector3{12.0, 6.5, 12.0});

  // Confirm nodes were discovered inside the sealed room on Floor 0.
  int nodesInRoom = 0;
  for (const NavNode& node : nav.nodes()) {
    if (approxEqual(node.position.y, 0.0, 0.05) &&
        node.position.x > -10.5 && node.position.x < -7.0 &&
        node.position.z > 4.0 && node.position.z < 7.5) {
      ++nodesInRoom;
    }
  }
  CHECK(nodesInRoom > 0, "sealed room has Floor 0 nodes (got %d)", nodesInRoom);

  // Path from outside into the sealed room must fail.
  std::vector<Vector3> path;
  const bool reached =
      nav.findPath(Vector3{-6.0, 0.0, 0.0}, Vector3{-8.8, 0.0, 5.8}, path, &scene.bvh);
  CHECK(!reached, "sealed room is unreachable from Floor 0 outside");
  CHECK(path.empty(), "failed findPath leaves output empty");
}

void testEmptyBvhAndClear() {
  Bvh3D emptyBvh;
  NavMesh3D nav;
  nav.buildFromBvh(emptyBvh, Vector3{-10.0, -1.0, -10.0}, Vector3{10.0, 10.0, 10.0});

  CHECK(nav.empty(), "empty BVH produces empty navmesh");
  CHECK(nav.nodes().empty(), "nodes vector empty");
  CHECK(nav.stats().node_count == 0u, "node_count is 0");
  CHECK(nav.stats().edge_count == 0u, "edge_count is 0");
  CHECK(nav.findNearestNode(Vector3{0.0, 0.0, 0.0}) == std::numeric_limits<std::uint32_t>::max(),
        "findNearestNode returns UINT32_MAX on empty navmesh");

  std::vector<Vector3> path = {Vector3{1.0, 2.0, 3.0}};
  CHECK(!nav.findPath(Vector3{0.0, 0.0, 0.0}, Vector3{4.0, 0.0, 4.0}, path, &emptyBvh),
        "findPath returns false on empty navmesh");
  CHECK(path.empty(), "findPath clears output on empty navmesh");

  nav.buildFromBvh(emptyBvh, Vector3{0.0, 0.0, 0.0}, Vector3{0.0, 0.0, 0.0});
  CHECK(nav.empty() && nav.stats().grid_x == 1 && nav.stats().grid_z == 1,
        "degenerate bounds handled cleanly");

  nav.clear();
  CHECK(nav.empty() && nav.stats().grid_x == 0 && nav.stats().grid_z == 0,
        "clear resets state");
}

}  // namespace

int main() {
  const GarageScene scene = buildGarageScene();
  testMultiFloorDiscovery(scene);
  testMultiFloorRampPathfinding(scene);
  testFloor0ObstacleAvoidance(scene);
  testUnreachableSealedRoom(scene);
  testEmptyBvhAndClear();

  if (failures > 0) {
    std::printf("navmesh3d_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("navmesh3d_test: OK\n");
  return 0;
}
