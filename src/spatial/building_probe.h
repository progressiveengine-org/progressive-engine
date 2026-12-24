// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic multi-story 3D building geometry analyzer (`pe_spatial`) built on
 * `Bvh3D` and `NavMesh3D`. Automatically discovers walkable floor elevation
 * bands, headroom-verified clear spawn spots, and rooftop overlook zones for
 * any interior-modeled `.glb` building (e.g., DriveSim multi-deck parking
 * structures or procedural arenas).
 */
#pragma once

#include <cstddef>
#include <vector>

#include "spatial/bvh3d.h"
#include "spatial/navmesh3d.h"

namespace fs::spatial {

struct FloorBand {
  double elevation_y = 0.0;
  std::size_t node_count = 0;
  Vector3 centroid{};
  Vector3 min_pt{};
  Vector3 max_pt{};
};

struct BuildingProbeResult {
  Box3 world_bounds{};
  std::vector<FloorBand> floors;  // sorted ascending by elevation_y
  Vector3 primary_spawn{};        // open, headroom-verified spot on lowest floor
  Vector3 highest_overlook{};     // open spot on highest walkable deck
  std::vector<Vector3> tactical_spots;  // well-spaced clear positions across all floors
  bool valid = false;
};

struct BuildingProbeConfig {
  double floor_cluster_tolerance_m = 1.1;
  std::size_t min_nodes_per_floor = 4;
  double min_spot_spacing_m = 6.0;
  std::size_t max_tactical_spots = 16;
  double agent_radius_m = 0.42;
  double agent_height_m = 1.80;
};

/**
 * Analyzes a built `NavMesh3D` and its source `Bvh3D` to discover floor bands,
 * a verified open primary spawn point, a top-deck overlook/extraction spot,
 * and well-spaced tactical points across all stories.
 */
[[nodiscard]] BuildingProbeResult analyzeBuildingFloors(
    const Bvh3D& bvh,
    const NavMesh3D& navmesh,
    const BuildingProbeConfig& cfg = {});

}  // namespace fs::spatial
