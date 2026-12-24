// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Clean-room 3D Multi-Floor Navigation Graph / NavMesh (`pe_spatial`) built
 * directly from any `fs::spatial::Bvh3D` triangle soup (single-story or
 * multi-story buildings with ramps, pillars, and doorways).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "spatial/bvh3d.h"

namespace fs::spatial {

struct NavMeshConfig {
  double cell_size_m = 1.6;
  double agent_radius_m = 0.38;
  double agent_height_m = 1.75;
  double max_step_up_m = 0.75;
  double max_slope_deg = 36.0;
  double min_floor_separation_m = 1.85;
  std::uint32_t walkable_layer_mask = 0xFFFFFFFFu;
  std::uint32_t obstacle_layer_mask = 0xFFFFFFFFu;
  int max_layers_per_cell = 6;
};

struct NavNode {
  std::uint32_t id = 0;
  int gx = 0;
  int gz = 0;
  int layer = 0;
  Vector3 position{};
  Vector3 normal{0.0, 1.0, 0.0};
  std::vector<std::uint32_t> neighbors;
};

struct NavMeshStats {
  std::size_t node_count = 0;
  std::size_t edge_count = 0;
  int grid_x = 0;
  int grid_z = 0;
  double min_y = 0.0;
  double max_y = 0.0;
};

/**
 * Multi-floor 3D navigation mesh supporting automatic vertical surface
 * discovery from `Bvh3D`, ramp connectivity, pillar obstacle rejection,
 * A* pathfinding, and line-of-sight string-pull smoothing.
 */
class NavMesh3D {
 public:
  void clear();

  /**
   * Builds walkable multi-floor nodes & ramp/floor neighbor links over
   * `[min_bounds, max_bounds]` by vertical multi-hit raycasting against `bvh`.
   */
  void buildFromBvh(const Bvh3D& bvh,
                    const Vector3& min_bounds,
                    const Vector3& max_bounds,
                    const NavMeshConfig& cfg = {});

  /** Finds the nearest walkable `NavNode` ID to `pos` (or `UINT32_MAX` if empty). */
  [[nodiscard]] std::uint32_t findNearestNode(const Vector3& pos,
                                              double max_vertical_delta_m = 2.4) const noexcept;

  /**
   * Computes a smooth 3D waypoint path from `start` to `goal` using A* + optional
   * BVH string-pulling (pass `bvh != nullptr` to simplify straight segments).
   */
  [[nodiscard]] bool findPath(const Vector3& start,
                              const Vector3& goal,
                              std::vector<Vector3>& out_waypoints,
                              const Bvh3D* bvh = nullptr) const;

  [[nodiscard]] bool empty() const noexcept { return nodes_.empty(); }
  [[nodiscard]] const std::vector<NavNode>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const NavMeshStats& stats() const noexcept { return stats_; }

 private:
  NavMeshConfig cfg_{};
  Vector3 min_bounds_{};
  Vector3 max_bounds_{};
  std::vector<NavNode> nodes_;
  std::vector<std::vector<std::uint32_t>> cell_nodes_;  // indexed by gz * grid_x + gx
  NavMeshStats stats_{};

  [[nodiscard]] bool canConnect(const Bvh3D& bvh,
                                const NavNode& a,
                                const NavNode& b) const noexcept;
};

}  // namespace fs::spatial
