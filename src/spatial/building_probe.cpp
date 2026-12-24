// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file building_probe.cpp
 * @brief Generic multi-story 3D building geometry analyzer (`pe_spatial`).
 */

#include "spatial/building_probe.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace fs::spatial {

namespace {

inline constexpr double kFlatDeckNormalY = 0.94;
inline constexpr double kMaxDeckLocalSlope = 0.14;
inline constexpr double kHeadroomStartOffsetM = 0.15;
inline constexpr double kLateralStartOffsetM = 0.55;
inline constexpr double kLateralEndOffsetM = 1.30;
inline constexpr std::size_t kMinOpenNeighbors = 3u;
inline constexpr std::uint32_t kInvalidNode = std::numeric_limits<std::uint32_t>::max();

[[nodiscard]] inline bool isFiniteVec(const Vector3& v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline double horizontalDistance(const Vector3& a, const Vector3& b) noexcept {
  return std::hypot(a.x - b.x, a.z - b.z);
}

[[nodiscard]] bool isOpenClearNode(const Bvh3D& bvh,
                                   const NavNode& node,
                                   const BuildingProbeConfig& cfg) noexcept {
  if (node.neighbors.size() < kMinOpenNeighbors) {
    return false;
  }
  if (!isFiniteVec(node.position)) {
    return false;
  }

  const Vector3& pos = node.position;

  // Verify vertical headroom from just above the floor to agent height.
  const Vector3 rayOrigin{pos.x, pos.y + kHeadroomStartOffsetM, pos.z};
  const double raySpan = std::max(0.05, cfg.agent_height_m - kHeadroomStartOffsetM);
  RayQuery up{};
  up.origin = rayOrigin;
  up.dir = Vector3{0.0, 1.0, 0.0};
  up.tMin = 0.0;
  up.tMax = raySpan;
  up.layerMask = Layer::kWorldStatic;
  up.backfaceCull = false;
  if (bvh.anyHit(up)) {
    return false;
  }

  // Verify lateral body clearance along the torso column.
  const double radius = std::max(0.0, cfg.agent_radius_m);
  if (radius > 0.0) {
    const Vector3 sweepStart{pos.x, pos.y + kLateralStartOffsetM, pos.z};
    const Vector3 sweepEnd{pos.x, pos.y + kLateralEndOffsetM, pos.z};
    const SphereSweepHit bodyHit =
        bvh.sweepSphere(sweepStart, sweepEnd - sweepStart, radius, Layer::kWorldStatic);
    if (bodyHit.hit) {
      return false;
    }
  }

  return true;
}

[[nodiscard]] bool isFlatDeckNode(const NavNode& node,
                                  const std::vector<NavNode>& nodes) noexcept {
  if (!isFiniteVec(node.position) || !std::isfinite(node.normal.y)) {
    return false;
  }
  if (node.normal.y < kFlatDeckNormalY) {
    return false;
  }
  // Exclude sloped ramp nodes whose slope is gentle enough to pass the
  // global normal threshold but whose local grade is still elevated.
  double maxSlope = 0.0;
  for (std::uint32_t nbrId : node.neighbors) {
    if (nbrId >= nodes.size()) {
      continue;
    }
    const NavNode& nbr = nodes[nbrId];
    const double horiz = horizontalDistance(node.position, nbr.position);
    if (horiz <= 1e-6) {
      continue;
    }
    const double slope = std::abs(nbr.position.y - node.position.y) / horiz;
    if (slope > maxSlope) {
      maxSlope = slope;
    }
  }
  return maxSlope <= kMaxDeckLocalSlope;
}

struct RawCluster {
  std::vector<std::uint32_t> node_indices;
};

[[nodiscard]] std::vector<RawCluster> buildRawClusters(
    const std::vector<NavNode>& nodes,
    const std::vector<std::uint32_t>& candidate_indices,
    double tolerance_m) {
  std::vector<RawCluster> clusters;
  if (candidate_indices.empty()) {
    return clusters;
  }

  std::vector<std::uint32_t> sorted = candidate_indices;
  std::sort(sorted.begin(), sorted.end(), [&](std::uint32_t a, std::uint32_t b) {
    const double ya = nodes[a].position.y;
    const double yb = nodes[b].position.y;
    if (ya != yb) {
      return ya < yb;
    }
    return a < b;
  });

  const double tol = std::max(tolerance_m, 1e-3);
  std::size_t cluster_start = 0u;
  double anchor_y = nodes[sorted[0]].position.y;

  for (std::size_t i = 0u; i < sorted.size(); ++i) {
    const double y = nodes[sorted[i]].position.y;
    if (i == cluster_start) {
      anchor_y = y;
    } else if (y - anchor_y > tol) {
      RawCluster cluster{};
      cluster.node_indices.assign(sorted.begin() + static_cast<std::ptrdiff_t>(cluster_start),
                                  sorted.begin() + static_cast<std::ptrdiff_t>(i));
      clusters.push_back(std::move(cluster));
      cluster_start = i;
      anchor_y = y;
    }
  }

  RawCluster tail{};
  tail.node_indices.assign(sorted.begin() + static_cast<std::ptrdiff_t>(cluster_start),
                           sorted.end());
  clusters.push_back(std::move(tail));
  return clusters;
}

[[nodiscard]] std::vector<RawCluster> filterClusters(std::vector<RawCluster> raw_clusters,
                                                     std::size_t min_nodes_per_floor) {
  const std::size_t min_nodes = std::max<std::size_t>(min_nodes_per_floor, 1u);
  std::vector<RawCluster> kept;
  kept.reserve(raw_clusters.size());

  for (RawCluster& cluster : raw_clusters) {
    if (cluster.node_indices.size() >= min_nodes) {
      kept.push_back(std::move(cluster));
    }
  }

  if (kept.empty() && !raw_clusters.empty()) {
    std::size_t best_index = 0u;
    std::size_t best_count = raw_clusters[0].node_indices.size();
    for (std::size_t i = 1u; i < raw_clusters.size(); ++i) {
      if (raw_clusters[i].node_indices.size() > best_count) {
        best_count = raw_clusters[i].node_indices.size();
        best_index = i;
      }
    }
    kept.push_back(std::move(raw_clusters[best_index]));
  }

  return kept;
}

}  // namespace

BuildingProbeResult analyzeBuildingFloors(const Bvh3D& bvh,
                                          const NavMesh3D& navmesh,
                                          const BuildingProbeConfig& cfg) {
  BuildingProbeResult result{};
  result.world_bounds = bvh.worldBounds();

  if (bvh.empty() || navmesh.empty()) {
    return result;
  }

  const std::vector<NavNode>& nodes = navmesh.nodes();
  if (nodes.empty()) {
    return result;
  }

  std::vector<std::uint32_t> all_indices;
  all_indices.reserve(nodes.size());
  std::vector<std::uint32_t> flat_indices;
  flat_indices.reserve(nodes.size());

  for (std::size_t i = 0u; i < nodes.size(); ++i) {
    const std::uint32_t idx = static_cast<std::uint32_t>(i);
    if (!isFiniteVec(nodes[i].position)) {
      continue;
    }
    all_indices.push_back(idx);
    if (isFlatDeckNode(nodes[i], nodes)) {
      flat_indices.push_back(idx);
    }
  }

  if (all_indices.empty()) {
    return result;
  }

  const std::size_t min_flat_required =
      std::max<std::size_t>(std::max<std::size_t>(cfg.min_nodes_per_floor, 1u), 1u);
  const bool use_all_nodes =
      flat_indices.size() < min_flat_required ||
      flat_indices.size() * 5u < all_indices.size();
  const std::vector<std::uint32_t>& cluster_candidates =
      use_all_nodes ? all_indices : flat_indices;

  std::vector<RawCluster> raw_clusters =
      buildRawClusters(nodes, cluster_candidates, cfg.floor_cluster_tolerance_m);
  std::vector<RawCluster> clusters =
      filterClusters(std::move(raw_clusters), cfg.min_nodes_per_floor);

  if (clusters.empty()) {
    return result;
  }

  struct FloorEntry {
    FloorBand band{};
    std::vector<std::uint32_t> node_indices;
  };

  std::vector<FloorEntry> entries;
  entries.reserve(clusters.size());

  for (RawCluster& cluster : clusters) {
    const std::size_t count = cluster.node_indices.size();
    if (count == 0u) {
      continue;
    }

    Vector3 sum{};
    Vector3 mn{std::numeric_limits<double>::infinity(),
               std::numeric_limits<double>::infinity(),
               std::numeric_limits<double>::infinity()};
    Vector3 mx{-std::numeric_limits<double>::infinity(),
               -std::numeric_limits<double>::infinity(),
               -std::numeric_limits<double>::infinity()};

    for (std::uint32_t idx : cluster.node_indices) {
      const Vector3& p = nodes[idx].position;
      sum.add(p);
      mn.min(p);
      mx.max(p);
    }

    const double inv_count = 1.0 / static_cast<double>(count);
    FloorEntry entry{};
    entry.band.node_count = count;
    entry.band.elevation_y = sum.y * inv_count;
    entry.band.centroid = Vector3{sum.x * inv_count, sum.y * inv_count, sum.z * inv_count};
    entry.band.min_pt = mn;
    entry.band.max_pt = mx;
    entry.node_indices = std::move(cluster.node_indices);
    entries.push_back(std::move(entry));
  }

  std::sort(entries.begin(), entries.end(), [](const FloorEntry& a, const FloorEntry& b) {
    if (a.band.elevation_y != b.band.elevation_y) {
      return a.band.elevation_y < b.band.elevation_y;
    }
    if (a.band.centroid.x != b.band.centroid.x) {
      return a.band.centroid.x < b.band.centroid.x;
    }
    return a.band.centroid.z < b.band.centroid.z;
  });

  result.floors.reserve(entries.size());
  std::vector<std::vector<std::uint32_t>> floor_nodes;
  floor_nodes.reserve(entries.size());
  for (FloorEntry& entry : entries) {
    result.floors.push_back(entry.band);
    floor_nodes.push_back(std::move(entry.node_indices));
  }

  if (result.floors.empty()) {
    return result;
  }

  // Select primary_spawn on the lowest floor band.
  const FloorBand& lowest_band = result.floors.front();
  const std::vector<std::uint32_t>& lowest_nodes = floor_nodes.front();
  std::uint32_t spawn_idx = kInvalidNode;
  std::size_t spawn_degree = 0u;
  double spawn_centroid_dist = std::numeric_limits<double>::infinity();

  for (std::uint32_t idx : lowest_nodes) {
    const NavNode& node = nodes[idx];
    if (!isOpenClearNode(bvh, node, cfg)) {
      continue;
    }
    const std::size_t deg = node.neighbors.size();
    const double cd = horizontalDistance(node.position, lowest_band.centroid);
    if (spawn_idx == kInvalidNode || deg > spawn_degree ||
        (deg == spawn_degree && cd < spawn_centroid_dist - 1e-9)) {
      spawn_idx = idx;
      spawn_degree = deg;
      spawn_centroid_dist = cd;
    }
  }

  if (spawn_idx == kInvalidNode) {
    double best_dist = std::numeric_limits<double>::infinity();
    for (std::uint32_t idx : lowest_nodes) {
      const double cd = horizontalDistance(nodes[idx].position, lowest_band.centroid);
      if (spawn_idx == kInvalidNode || cd < best_dist) {
        spawn_idx = idx;
        best_dist = cd;
      }
    }
  }
  if (spawn_idx != kInvalidNode) {
    result.primary_spawn = nodes[spawn_idx].position;
  }

  // Select highest_overlook on the highest floor band.
  const std::vector<std::uint32_t>& highest_nodes = floor_nodes.back();
  std::uint32_t overlook_idx = kInvalidNode;

  if (result.floors.size() <= 1u) {
    std::size_t overlook_degree = 0u;
    double overlook_centroid_dist = std::numeric_limits<double>::infinity();
    const Vector3& top_centroid = result.floors.back().centroid;
    for (std::uint32_t idx : highest_nodes) {
      const NavNode& node = nodes[idx];
      if (!isOpenClearNode(bvh, node, cfg)) {
        continue;
      }
      const std::size_t deg = node.neighbors.size();
      const double cd = horizontalDistance(node.position, top_centroid);
      if (overlook_idx == kInvalidNode || deg > overlook_degree ||
          (deg == overlook_degree && cd < overlook_centroid_dist - 1e-9)) {
        overlook_idx = idx;
        overlook_degree = deg;
        overlook_centroid_dist = cd;
      }
    }
  } else {
    double overlook_dist = -1.0;
    std::size_t overlook_degree = 0u;
    for (std::uint32_t idx : highest_nodes) {
      const NavNode& node = nodes[idx];
      if (!isOpenClearNode(bvh, node, cfg)) {
        continue;
      }
      const double dist = node.position.distanceTo(result.primary_spawn);
      const std::size_t deg = node.neighbors.size();
      if (overlook_idx == kInvalidNode || dist > overlook_dist + 1e-9 ||
          (std::abs(dist - overlook_dist) <= 1e-9 && deg > overlook_degree)) {
        overlook_idx = idx;
        overlook_dist = dist;
        overlook_degree = deg;
      }
    }
  }

  if (overlook_idx == kInvalidNode) {
    std::size_t best_degree = 0u;
    for (std::uint32_t idx : highest_nodes) {
      const std::size_t deg = nodes[idx].neighbors.size();
      if (overlook_idx == kInvalidNode || deg > best_degree) {
        overlook_idx = idx;
        best_degree = deg;
      }
    }
  }
  if (overlook_idx != kInvalidNode) {
    result.highest_overlook = nodes[overlook_idx].position;
  }

  // Select well-spaced tactical_spots across all floors via round-robin greedy sampling.
  if (cfg.max_tactical_spots > 0u) {
    std::vector<std::vector<std::uint32_t>> floor_clear_nodes(floor_nodes.size());
    for (std::size_t f = 0u; f < floor_nodes.size(); ++f) {
      for (std::uint32_t idx : floor_nodes[f]) {
        if (isOpenClearNode(bvh, nodes[idx], cfg)) {
          floor_clear_nodes[f].push_back(idx);
        }
      }
    }

    const double min_spacing = std::max(0.0, cfg.min_spot_spacing_m);
    std::vector<Vector3> selected;
    selected.reserve(cfg.max_tactical_spots + 1u);
    selected.push_back(result.primary_spawn);

    bool made_progress = true;
    while (result.tactical_spots.size() < cfg.max_tactical_spots && made_progress) {
      made_progress = false;
      for (std::size_t f = 0u;
           f < floor_clear_nodes.size() && result.tactical_spots.size() < cfg.max_tactical_spots;
           ++f) {
        std::uint32_t best_idx = kInvalidNode;
        double best_min_dist = -1.0;
        std::size_t best_degree = 0u;

        for (std::uint32_t idx : floor_clear_nodes[f]) {
          const NavNode& node = nodes[idx];
          double min_dist = std::numeric_limits<double>::infinity();
          bool too_close = false;
          for (const Vector3& sp : selected) {
            const double d = node.position.distanceTo(sp);
            if (d < min_spacing - 1e-9) {
              too_close = true;
              break;
            }
            if (d < min_dist) {
              min_dist = d;
            }
          }
          if (too_close) {
            continue;
          }
          const std::size_t deg = node.neighbors.size();
          if (best_idx == kInvalidNode || min_dist > best_min_dist + 1e-9 ||
              (std::abs(min_dist - best_min_dist) <= 1e-9 && deg > best_degree)) {
            best_idx = idx;
            best_min_dist = min_dist;
            best_degree = deg;
          }
        }

        if (best_idx != kInvalidNode) {
          const Vector3& pos = nodes[best_idx].position;
          result.tactical_spots.push_back(pos);
          selected.push_back(pos);
          made_progress = true;
        }
      }
    }
  }

  result.valid = !result.floors.empty();
  return result;
}

}  // namespace fs::spatial
