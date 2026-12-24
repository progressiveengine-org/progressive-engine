// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file building_probe_test.cpp
 * @brief Unit tests for fs::spatial::analyzeBuildingFloors multi-story analyzer.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "spatial/building_probe.h"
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

struct ThreeStoryBuilding {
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

ThreeStoryBuilding buildThreeStoryBuilding() {
  std::vector<Triangle> tris;
  std::vector<PillarAabb> pillars;

  // Floor 0 slab: top at y = 0.0, thickness 0.30.
  appendBoxTriangles(tris, {0.0, -0.15, 0.0}, {12.0, 0.15, 12.0},
                     1u, Layer::kWorldStatic, 1u, 0.30);

  // Floor 1 slab: top at y = 3.2, thickness 0.30.
  // Main deck x in [-12, 6], z in [-12, 12]; east cutout x in [6, 12], z in [-8, 8].
  appendBoxTriangles(tris, {-3.0, 3.05, 0.0}, {9.0, 0.15, 12.0},
                     2u, Layer::kWorldStatic, 2u, 0.30);
  appendBoxTriangles(tris, {9.0, 3.05, -10.0}, {3.0, 0.15, 2.0},
                     3u, Layer::kWorldStatic, 2u, 0.30);
  appendBoxTriangles(tris, {9.0, 3.05, 10.0}, {3.0, 0.15, 2.0},
                     4u, Layer::kWorldStatic, 2u, 0.30);

  // Roof slab (Floor 2): top at y = 6.4, thickness 0.30.
  // Main deck x in [-8, 12], z in [-12, 12]; west cutout x in [-12, -8], z in [-8, 8].
  appendBoxTriangles(tris, {2.0, 6.25, 0.0}, {10.0, 0.15, 12.0},
                     5u, Layer::kWorldStatic, 3u, 0.30);
  appendBoxTriangles(tris, {-10.0, 6.25, -10.0}, {2.0, 0.15, 2.0},
                     6u, Layer::kWorldStatic, 3u, 0.30);
  appendBoxTriangles(tris, {-10.0, 6.25, 10.0}, {2.0, 0.15, 2.0},
                     7u, Layer::kWorldStatic, 3u, 0.30);

  // Top landing connecting Ramp 0->1 top (z = 7, y = 3.2) to Floor 1 east landing (z = 8).
  appendBoxTriangles(tris, {9.0, 3.05, 7.5}, {2.25, 0.15, 0.5},
                     8u, Layer::kWorldStatic, 4u, 0.30);

  // Ramp 0->1: from (x = 9, z = -7, y = 0.0) to (x = 9, z = 7, y = 3.2), width 4.5 m.
  {
    const Vector3 vbl{6.75, 0.0, -7.0};
    const Vector3 vbr{11.25, 0.0, -7.0};
    const Vector3 vtr{11.25, 3.2, 7.0};
    const Vector3 vtl{6.75, 3.2, 7.0};
    appendRampQuadUp(tris, vbl, vbr, vtr, vtl, 9u, Layer::kWorldStatic);
  }

  // Top landing connecting Ramp 1->2 top (z = -7, y = 6.4) to Roof west landing (z = -8).
  appendBoxTriangles(tris, {-10.0, 6.25, -7.5}, {1.75, 0.15, 0.5},
                     10u, Layer::kWorldStatic, 4u, 0.30);

  // Ramp 1->2: from (x = -10, z = 7, y = 3.2) to (x = -10, z = -7, y = 6.4), width 3.5 m.
  {
    const Vector3 vbl{-11.75, 3.2, 7.0};
    const Vector3 vbr{-8.25, 3.2, 7.0};
    const Vector3 vtr{-8.25, 6.4, -7.0};
    const Vector3 vtl{-11.75, 6.4, -7.0};
    appendRampQuadUp(tris, vbl, vbr, vtr, vtl, 11u, Layer::kWorldStatic);
  }

  // Interior concrete pillars spanning Floor 0 and Floor 1 stories.
  const auto addPillarStack = [&](double px, double pz, double halfWidth, std::uint64_t baseId) {
    appendBoxTriangles(tris, {px, 1.45, pz}, {halfWidth, 1.45, halfWidth},
                       baseId, Layer::kWorldStatic, 5u, 0.25);
    pillars.push_back(PillarAabb{{px, 1.45, pz}, {halfWidth, 1.45, halfWidth}});
    appendBoxTriangles(tris, {px, 4.65, pz}, {halfWidth, 1.45, halfWidth},
                       baseId + 1u, Layer::kWorldStatic, 5u, 0.25);
    pillars.push_back(PillarAabb{{px, 4.65, pz}, {halfWidth, 1.45, halfWidth}});
  };
  addPillarStack(0.0, 0.0, 0.60, 20u);
  addPillarStack(4.8, -4.8, 0.50, 22u);
  addPillarStack(-4.8, 1.6, 0.50, 24u);
  addPillarStack(1.6, 4.8, 0.50, 26u);

  ThreeStoryBuilding building{};
  building.bvh.build(std::move(tris));
  building.pillars = std::move(pillars);
  return building;
}

void testThreeStoryProbe(const ThreeStoryBuilding& building) {
  NavMesh3D nav;
  nav.buildFromBvh(building.bvh, Vector3{-12.0, -0.5, -12.0}, Vector3{12.0, 7.5, 12.0});
  CHECK(!nav.empty(), "navmesh built nodes for 3-story building");

  BuildingProbeConfig cfg{};
  const BuildingProbeResult res = analyzeBuildingFloors(building.bvh, nav, cfg);

  CHECK(res.valid, "probe result is valid");
  CHECK(res.floors.size() == 3u, "expected 3 floor bands (got %zu)", res.floors.size());
  CHECK(!res.world_bounds.isEmpty(), "world_bounds populated");

  if (res.floors.size() == 3u) {
    CHECK(approxEqual(res.floors[0].elevation_y, 0.0, 0.15),
          "floor 0 elevation ~ 0.0 (got %.4f)", res.floors[0].elevation_y);
    CHECK(approxEqual(res.floors[1].elevation_y, 3.2, 0.15),
          "floor 1 elevation ~ 3.2 (got %.4f)", res.floors[1].elevation_y);
    CHECK(approxEqual(res.floors[2].elevation_y, 6.4, 0.15),
          "floor 2 elevation ~ 6.4 (got %.4f)", res.floors[2].elevation_y);
    CHECK(res.floors[0].elevation_y < res.floors[1].elevation_y &&
              res.floors[1].elevation_y < res.floors[2].elevation_y,
          "floors sorted ascending by elevation_y");
    for (std::size_t i = 0u; i < res.floors.size(); ++i) {
      CHECK(res.floors[i].node_count >= cfg.min_nodes_per_floor,
            "floor %zu has enough nodes (%zu)", i, res.floors[i].node_count);
    }
  }

  // Primary spawn must be on lowest floor and outside all pillar AABBs.
  CHECK(approxEqual(res.primary_spawn.y, 0.0, 0.15),
        "primary_spawn.y near 0.0 (got %.4f)", res.primary_spawn.y);
  bool spawnInPillar = false;
  for (const PillarAabb& pillar : building.pillars) {
    const bool insideX = std::abs(res.primary_spawn.x - pillar.center.x) < pillar.halfExtents.x;
    const bool insideY = res.primary_spawn.y >= pillar.center.y - pillar.halfExtents.y - 1e-2 &&
                         res.primary_spawn.y <= pillar.center.y + pillar.halfExtents.y + 1e-2;
    const bool insideZ = std::abs(res.primary_spawn.z - pillar.center.z) < pillar.halfExtents.z;
    if (insideX && insideY && insideZ) {
      spawnInPillar = true;
    }
  }
  CHECK(!spawnInPillar, "primary_spawn (%.2f, %.2f, %.2f) is outside all pillars",
        res.primary_spawn.x, res.primary_spawn.y, res.primary_spawn.z);

  // Highest overlook must lie on the top deck.
  CHECK(approxEqual(res.highest_overlook.y, 6.4, 0.15),
        "highest_overlook.y near 6.4 (got %.4f)", res.highest_overlook.y);

  // Tactical spots: count, spacing, and floor coverage.
  CHECK(res.tactical_spots.size() >= 4u,
        "expected >= 4 tactical_spots (got %zu)", res.tactical_spots.size());
  CHECK(res.tactical_spots.size() <= cfg.max_tactical_spots,
        "tactical_spots <= max_tactical_spots (%zu)", res.tactical_spots.size());

  int floor0Spots = 0;
  int floor1Spots = 0;
  int floor2Spots = 0;
  for (std::size_t i = 0u; i < res.tactical_spots.size(); ++i) {
    const Vector3& p = res.tactical_spots[i];
    const double dSpawn = p.distanceTo(res.primary_spawn);
    CHECK(dSpawn >= cfg.min_spot_spacing_m - 0.1,
          "spot %zu distance to primary_spawn %.3f >= %.3f", i, dSpawn,
          cfg.min_spot_spacing_m - 0.1);
    for (std::size_t j = i + 1u; j < res.tactical_spots.size(); ++j) {
      const double dPair = p.distanceTo(res.tactical_spots[j]);
      CHECK(dPair >= cfg.min_spot_spacing_m - 0.1,
            "spots %zu and %zu spacing %.3f >= %.3f", i, j, dPair,
            cfg.min_spot_spacing_m - 0.1);
    }
    if (approxEqual(p.y, 0.0, 0.15)) {
      ++floor0Spots;
    } else if (approxEqual(p.y, 3.2, 0.15)) {
      ++floor1Spots;
    } else if (approxEqual(p.y, 6.4, 0.15)) {
      ++floor2Spots;
    }
  }
  const int representedFloors =
      (floor0Spots > 0 ? 1 : 0) + (floor1Spots > 0 ? 1 : 0) + (floor2Spots > 0 ? 1 : 0);
  CHECK(representedFloors >= 2,
        "tactical_spots span multiple floors (f0=%d f1=%d f2=%d)",
        floor0Spots, floor1Spots, floor2Spots);
  CHECK(floor1Spots > 0 && floor2Spots > 0,
        "middle and top floors both represented in tactical_spots (f1=%d f2=%d)",
        floor1Spots, floor2Spots);
}

void testEmptyInputs() {
  Bvh3D emptyBvh;
  NavMesh3D emptyNav;
  const BuildingProbeResult res1 = analyzeBuildingFloors(emptyBvh, emptyNav);
  CHECK(!res1.valid, "empty BVH and empty NavMesh returns valid == false");
  CHECK(res1.floors.empty(), "empty result has no floor bands");
  CHECK(res1.tactical_spots.empty(), "empty result has no tactical spots");

  const ThreeStoryBuilding building = buildThreeStoryBuilding();
  const BuildingProbeResult res2 = analyzeBuildingFloors(building.bvh, emptyNav);
  CHECK(!res2.valid, "non-empty BVH with empty NavMesh returns valid == false");

  NavMesh3D nav;
  nav.buildFromBvh(emptyBvh, Vector3{-10.0, -1.0, -10.0}, Vector3{10.0, 10.0, 10.0});
  const BuildingProbeResult res3 = analyzeBuildingFloors(emptyBvh, nav);
  CHECK(!res3.valid, "empty BVH with empty NavMesh built from it returns valid == false");
}

}  // namespace

int main() {
  const ThreeStoryBuilding building = buildThreeStoryBuilding();
  testThreeStoryProbe(building);
  testEmptyInputs();

  if (failures > 0) {
    std::printf("building_probe_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("building_probe_test: OK\n");
  return 0;
}
