// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file navmesh3d.cpp
 * @brief Clean-room 3D multi-floor navigation graph (`pe_spatial`).
 */

#include "spatial/navmesh3d.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace fs::spatial {

namespace {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kMinSlabDedupM = 0.35;
inline constexpr std::uint32_t kInvalidNode = std::numeric_limits<std::uint32_t>::max();

[[nodiscard]] NavMeshConfig sanitizeConfig(const NavMeshConfig& raw) noexcept {
  NavMeshConfig out = raw;
  out.cell_size_m = std::max(out.cell_size_m, 0.25);
  out.agent_radius_m = std::max(out.agent_radius_m, 0.05);
  out.agent_height_m = std::max(out.agent_height_m, 0.50);
  out.max_step_up_m = std::max(out.max_step_up_m, 0.0);
  out.max_slope_deg = std::clamp(out.max_slope_deg, 1.0, 89.0);
  out.min_floor_separation_m = std::max(out.min_floor_separation_m, 0.25);
  out.max_layers_per_cell = std::max(out.max_layers_per_cell, 1);
  return out;
}

[[nodiscard]] int computeGridDim(double span, double cellSize, double& outStep) noexcept {
  if (span <= 1e-9) {
    outStep = std::max(cellSize, 0.25);
    return 1;
  }
  const int raw = static_cast<int>(std::ceil(span / std::max(cellSize, 0.25)));
  const int dim = std::clamp(raw, 1, 512);
  outStep = span / static_cast<double>(dim);
  return dim;
}

[[nodiscard]] inline double nodeScore(const NavNode& node,
                                      const Vector3& pos,
                                      double& outVertDelta) noexcept {
  const double dx = node.position.x - pos.x;
  const double dy = std::abs(node.position.y - pos.y);
  const double dz = node.position.z - pos.z;
  outVertDelta = dy;
  const double horiz = std::hypot(dx, dz);
  return std::hypot(horiz, dy) + dy * 2.5;
}

struct SurfaceCandidate {
  Vector3 point{};
  Vector3 normal{0.0, 1.0, 0.0};
};

struct PathOpenEntry {
  double f = 0.0;
  double g = 0.0;
  std::uint32_t id = 0;
};

struct PathOpenCompare {
  bool operator()(const PathOpenEntry& a, const PathOpenEntry& b) const noexcept {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    if (a.g != b.g) {
      return a.g > b.g;
    }
    return a.id > b.id;
  }
};

}  // namespace

void NavMesh3D::clear() {
  nodes_.clear();
  cell_nodes_.clear();
  stats_ = NavMeshStats{};
}

void NavMesh3D::buildFromBvh(const Bvh3D& bvh,
                             const Vector3& min_bounds,
                             const Vector3& max_bounds,
                             const NavMeshConfig& cfg) {
  clear();
  cfg_ = sanitizeConfig(cfg);
  min_bounds_ = min_bounds;
  max_bounds_ = max_bounds;

  const double spanX = std::max(0.0, max_bounds_.x - min_bounds_.x);
  const double spanZ = std::max(0.0, max_bounds_.z - min_bounds_.z);
  double stepX = cfg_.cell_size_m;
  double stepZ = cfg_.cell_size_m;
  const int gridX = computeGridDim(spanX, cfg_.cell_size_m, stepX);
  const int gridZ = computeGridDim(spanZ, cfg_.cell_size_m, stepZ);

  stats_.grid_x = gridX;
  stats_.grid_z = gridZ;
  if (bvh.empty() || cfg_.walkable_layer_mask == Layer::kNone) {
    return;
  }

  cell_nodes_.resize(static_cast<std::size_t>(gridX) * static_cast<std::size_t>(gridZ));

  const double minNormalY = std::cos(cfg_.max_slope_deg * kPi / 180.0);
  const double rayTopY = max_bounds_.y + 1.0;
  const double rayBottomY = min_bounds_.y - 1.0;
  const double rayLen = std::max(1.0, rayTopY - rayBottomY);
  const double layerSep = std::max(kMinSlabDedupM, cfg_.min_floor_separation_m);

  std::vector<RayHit> hits;
  std::vector<SurfaceCandidate> candidates;

  double minNodeY = std::numeric_limits<double>::infinity();
  double maxNodeY = -std::numeric_limits<double>::infinity();

  for (int gz = 0; gz < gridZ; ++gz) {
    const double cz = min_bounds_.z + (static_cast<double>(gz) + 0.5) * stepZ;
    for (int gx = 0; gx < gridX; ++gx) {
      const double cx = min_bounds_.x + (static_cast<double>(gx) + 0.5) * stepX;

      RayQuery down{};
      down.origin = Vector3{cx, rayTopY, cz};
      down.dir = Vector3{0.0, -1.0, 0.0};
      down.tMin = 0.0;
      down.tMax = rayLen;
      down.layerMask = cfg_.walkable_layer_mask;
      down.backfaceCull = false;

      bvh.raycastAll(down, hits);
      if (hits.empty()) {
        continue;
      }

      std::sort(hits.begin(), hits.end(), [](const RayHit& a, const RayHit& b) {
        if (a.point.y != b.point.y) {
          return a.point.y > b.point.y;
        }
        return a.triIndex < b.triIndex;
      });

      candidates.clear();

      for (const RayHit& hit : hits) {
        if (!std::isfinite(hit.normal.y) || hit.normal.y <= 0.0) {
          continue;
        }
        if (hit.normal.y + 1e-9 < minNormalY) {
          continue;
        }
        if (static_cast<int>(candidates.size()) >= cfg_.max_layers_per_cell) {
          break;
        }

        bool tooClose = false;
        for (const SurfaceCandidate& existing : candidates) {
          if (std::abs(hit.point.y - existing.point.y) < layerSep) {
            tooClose = true;
            break;
          }
        }
        if (tooClose) {
          continue;
        }

        // Reject surfaces covered by a solid object resting on that elevation
        // (for example, a pillar bottom face coincident with the floor).
        bool coveredBySolid = false;
        for (const RayHit& other : hits) {
          if (other.normal.y <= 0.15 &&
              other.point.y >= hit.point.y - 0.005 &&
              other.point.y <= hit.point.y + 0.25) {
            coveredBySolid = true;
            break;
          }
        }
        if (coveredBySolid) {
          continue;
        }

        // Verify vertical headroom above the candidate surface.
        if (cfg_.obstacle_layer_mask != Layer::kNone) {
          RayQuery up{};
          up.origin = hit.point + Vector3{0.0, 0.15, 0.0};
          up.dir = Vector3{0.0, 1.0, 0.0};
          up.tMin = 0.0;
          up.tMax = std::max(0.10, cfg_.agent_height_m - 0.15);
          up.layerMask = cfg_.obstacle_layer_mask;
          up.backfaceCull = false;
          if (bvh.anyHit(up)) {
            continue;
          }
        }

        // Verify lateral body clearance so nodes embedded inside pillars or
        // narrow walls are rejected.
        if (cfg_.obstacle_layer_mask != Layer::kNone && cfg_.agent_radius_m > 0.0) {
          const Vector3 bodyStart = hit.point + Vector3{0.0, 0.50, 0.0};
          const Vector3 bodyEnd = hit.point + Vector3{0.0, 1.25, 0.0};
          const double clearance = cfg_.agent_radius_m * 0.85;
          const SphereSweepHit bodyHit = bvh.sweepSphere(
              bodyStart, bodyEnd - bodyStart, clearance, cfg_.obstacle_layer_mask);
          if (bodyHit.hit) {
            continue;
          }
        }

        SurfaceCandidate cand{};
        cand.point = hit.point;
        cand.normal = hit.normal;
        candidates.push_back(cand);
      }

      if (candidates.empty()) {
        continue;
      }

      // Order stacked layers from bottom to top in the cell.
      std::sort(candidates.begin(), candidates.end(),
                [](const SurfaceCandidate& a, const SurfaceCandidate& b) {
                  if (a.point.y != b.point.y) {
                    return a.point.y < b.point.y;
                  }
                  return a.point.x < b.point.x;
                });

      const std::size_t cellIndex =
          static_cast<std::size_t>(gz) * static_cast<std::size_t>(gridX) +
          static_cast<std::size_t>(gx);
      for (int layer = 0; layer < static_cast<int>(candidates.size()); ++layer) {
        NavNode node{};
        node.id = static_cast<std::uint32_t>(nodes_.size());
        node.gx = gx;
        node.gz = gz;
        node.layer = layer;
        node.position = candidates[static_cast<std::size_t>(layer)].point;
        node.normal = candidates[static_cast<std::size_t>(layer)].normal;
        minNodeY = std::min(minNodeY, node.position.y);
        maxNodeY = std::max(maxNodeY, node.position.y);
        cell_nodes_[cellIndex].push_back(node.id);
        nodes_.push_back(std::move(node));
      }
    }
  }

  if (!nodes_.empty()) {
    stats_.min_y = minNodeY;
    stats_.max_y = maxNodeY;
  }

  std::size_t directedEdges = 0;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    NavNode& nodeA = nodes_[i];
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dz == 0) {
          continue;
        }
        const int nx = nodeA.gx + dx;
        const int nz = nodeA.gz + dz;
        if (nx < 0 || nx >= gridX || nz < 0 || nz >= gridZ) {
          continue;
        }
        const std::size_t neighborCell =
            static_cast<std::size_t>(nz) * static_cast<std::size_t>(gridX) +
            static_cast<std::size_t>(nx);
        for (std::uint32_t otherId : cell_nodes_[neighborCell]) {
          if (otherId <= nodeA.id) {
            continue;
          }
          NavNode& nodeB = nodes_[otherId];
          if (canConnect(bvh, nodeA, nodeB) && canConnect(bvh, nodeB, nodeA)) {
            if (std::find(nodeA.neighbors.begin(), nodeA.neighbors.end(), otherId) ==
                nodeA.neighbors.end()) {
              nodeA.neighbors.push_back(otherId);
              directedEdges += 1u;
            }
            if (std::find(nodeB.neighbors.begin(), nodeB.neighbors.end(), nodeA.id) ==
                nodeB.neighbors.end()) {
              nodeB.neighbors.push_back(nodeA.id);
              directedEdges += 1u;
            }
          }
        }
      }
    }
  }

  stats_.node_count = nodes_.size();
  stats_.edge_count = directedEdges / 2u;
}

bool NavMesh3D::canConnect(const Bvh3D& bvh,
                           const NavNode& a,
                           const NavNode& b) const noexcept {
  const double dx = b.position.x - a.position.x;
  const double dz = b.position.z - a.position.z;
  const double horiz = std::hypot(dx, dz);
  if (horiz <= 1e-6) {
    return false;
  }

  const double dy = std::abs(b.position.y - a.position.y);
  const double maxSlopeRad = cfg_.max_slope_deg * kPi / 180.0;
  const double maxAllowedDy =
      std::max(cfg_.max_step_up_m, horiz * std::tan(maxSlopeRad) + 0.28);
  if (dy > maxAllowedDy) {
    return false;
  }

  if (cfg_.obstacle_layer_mask != Layer::kNone) {
    const Vector3 waistA{a.position.x, a.position.y + 0.85, a.position.z};
    const Vector3 waistB{b.position.x, b.position.y + 0.85, b.position.z};
    const Vector3 delta = waistB - waistA;
    const double sweepRadius = cfg_.agent_radius_m * 0.80;
    const SphereSweepHit hit =
        bvh.sweepSphere(waistA, delta, sweepRadius, cfg_.obstacle_layer_mask);
    if (hit.hit && hit.t < 0.98) {
      return false;
    }
  }

  return true;
}

std::uint32_t NavMesh3D::findNearestNode(const Vector3& pos,
                                         double max_vertical_delta_m) const noexcept {
  if (nodes_.empty() || stats_.grid_x <= 0 || stats_.grid_z <= 0) {
    return kInvalidNode;
  }

  const double spanX = std::max(0.0, max_bounds_.x - min_bounds_.x);
  const double spanZ = std::max(0.0, max_bounds_.z - min_bounds_.z);
  const double stepX = (spanX > 1e-9) ? (spanX / static_cast<double>(stats_.grid_x))
                                      : cfg_.cell_size_m;
  const double stepZ = (spanZ > 1e-9) ? (spanZ / static_cast<double>(stats_.grid_z))
                                      : cfg_.cell_size_m;
  const double safeStepX = std::max(stepX, 1e-6);
  const double safeStepZ = std::max(stepZ, 1e-6);

  const double rawGx = std::floor((pos.x - min_bounds_.x) / safeStepX);
  const double rawGz = std::floor((pos.z - min_bounds_.z) / safeStepZ);
  const int gx = static_cast<int>(std::clamp(
      rawGx, 0.0, static_cast<double>(std::max(0, stats_.grid_x - 1))));
  const int gz = static_cast<int>(std::clamp(
      rawGz, 0.0, static_cast<double>(std::max(0, stats_.grid_z - 1))));

  bool foundValid = false;
  double bestValidScore = std::numeric_limits<double>::infinity();
  std::uint32_t bestValidId = kInvalidNode;

  bool foundAny = false;
  double bestAnyScore = std::numeric_limits<double>::infinity();
  std::uint32_t bestAnyId = kInvalidNode;

  const auto considerId = [&](std::uint32_t id) {
    const NavNode& node = nodes_[id];
    double vertDelta = 0.0;
    const double score = nodeScore(node, pos, vertDelta);
    if (!foundAny || score < bestAnyScore - 1e-12 ||
        (std::abs(score - bestAnyScore) <= 1e-12 && id < bestAnyId)) {
      foundAny = true;
      bestAnyScore = score;
      bestAnyId = id;
    }
    if (vertDelta <= max_vertical_delta_m) {
      if (!foundValid || score < bestValidScore - 1e-12 ||
          (std::abs(score - bestValidScore) <= 1e-12 && id < bestValidId)) {
        foundValid = true;
        bestValidScore = score;
        bestValidId = id;
      }
    }
  };

  const int maxRing = std::min(3, std::max(stats_.grid_x, stats_.grid_z));
  const double minStep = std::min(safeStepX, safeStepZ);

  for (int r = 0; r <= maxRing; ++r) {
    if (r == 0) {
      const std::size_t cellIndex =
          static_cast<std::size_t>(gz) * static_cast<std::size_t>(stats_.grid_x) +
          static_cast<std::size_t>(gx);
      if (cellIndex < cell_nodes_.size()) {
        for (std::uint32_t id : cell_nodes_[cellIndex]) {
          considerId(id);
        }
      }
    } else {
      for (int dz = -r; dz <= r; ++dz) {
        for (int dx = -r; dx <= r; ++dx) {
          if (std::max(std::abs(dx), std::abs(dz)) != r) {
            continue;
          }
          const int cx = gx + dx;
          const int cz = gz + dz;
          if (cx < 0 || cx >= stats_.grid_x || cz < 0 || cz >= stats_.grid_z) {
            continue;
          }
          const std::size_t cellIndex =
              static_cast<std::size_t>(cz) * static_cast<std::size_t>(stats_.grid_x) +
              static_cast<std::size_t>(cx);
          if (cellIndex < cell_nodes_.size()) {
            for (std::uint32_t id : cell_nodes_[cellIndex]) {
              considerId(id);
            }
          }
        }
      }
    }

    if (foundValid && r < maxRing) {
      const double nextRingMinDist = (static_cast<double>(r) + 0.5) * minStep;
      if (nextRingMinDist > bestValidScore) {
        break;
      }
    }
  }

  if (foundValid) {
    return bestValidId;
  }
  if (foundAny) {
    return bestAnyId;
  }

  for (std::uint32_t id = 0; id < static_cast<std::uint32_t>(nodes_.size()); ++id) {
    considerId(id);
  }
  return foundAny ? bestAnyId : kInvalidNode;
}

bool NavMesh3D::findPath(const Vector3& start,
                         const Vector3& goal,
                         std::vector<Vector3>& out_waypoints,
                         const Bvh3D* bvh) const {
  out_waypoints.clear();
  if (nodes_.empty()) {
    return false;
  }

  const std::uint32_t startId = findNearestNode(start);
  const std::uint32_t goalId = findNearestNode(goal);
  if (startId == kInvalidNode || goalId == kInvalidNode) {
    return false;
  }

  if (startId == goalId) {
    out_waypoints.push_back(nodes_[goalId].position);
    return true;
  }

  const std::size_t nodeCount = nodes_.size();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> gScore(nodeCount, inf);
  std::vector<std::uint32_t> cameFrom(nodeCount, kInvalidNode);
  std::vector<std::uint8_t> closed(nodeCount, 0u);

  std::priority_queue<PathOpenEntry, std::vector<PathOpenEntry>, PathOpenCompare> open;

  gScore[startId] = 0.0;
  const double startH = nodes_[startId].position.distanceTo(nodes_[goalId].position);
  open.push(PathOpenEntry{startH, 0.0, startId});

  while (!open.empty()) {
    const PathOpenEntry current = open.top();
    open.pop();
    if (closed[current.id] != 0u) {
      continue;
    }
    closed[current.id] = 1u;
    if (current.id == goalId) {
      break;
    }

    const NavNode& curNode = nodes_[current.id];
    for (std::uint32_t nextId : curNode.neighbors) {
      if (closed[nextId] != 0u) {
        continue;
      }
      const NavNode& nextNode = nodes_[nextId];
      const double dist = curNode.position.distanceTo(nextNode.position);
      const double dy = std::abs(nextNode.position.y - curNode.position.y);
      const double stepCost = dist + 0.05 * dy;
      const double tentativeG = gScore[current.id] + stepCost;
      if (tentativeG + 1e-12 < gScore[nextId]) {
        gScore[nextId] = tentativeG;
        cameFrom[nextId] = current.id;
        const double h = nextNode.position.distanceTo(nodes_[goalId].position);
        open.push(PathOpenEntry{tentativeG + h, tentativeG, nextId});
      }
    }
  }

  if (closed[goalId] == 0u) {
    return false;
  }

  std::vector<std::uint32_t> chain;
  for (std::uint32_t cur = goalId; cur != kInvalidNode; cur = cameFrom[cur]) {
    chain.push_back(cur);
    if (cur == startId) {
      break;
    }
  }
  if (chain.empty() || chain.back() != startId) {
    return false;
  }
  std::reverse(chain.begin(), chain.end());

  std::vector<std::uint32_t> finalChain;
  if (bvh == nullptr || chain.size() <= 2u) {
    finalChain = std::move(chain);
  } else {
    const double minNormalY = std::cos(cfg_.max_slope_deg * kPi / 180.0);
    const auto canStringPull = [&](std::uint32_t fromId, std::uint32_t toId) -> bool {
      const NavNode& fromNode = nodes_[fromId];
      const NavNode& toNode = nodes_[toId];
      const double dy = std::abs(toNode.position.y - fromNode.position.y);
      if (dy > 0.45) {
        return false;
      }

      if (cfg_.obstacle_layer_mask != Layer::kNone) {
        const Vector3 sweepOrigin = fromNode.position + Vector3{0.0, 0.85, 0.0};
        const Vector3 delta = toNode.position - fromNode.position;
        const double radius = cfg_.agent_radius_m * 0.85;
        const SphereSweepHit hit =
            bvh->sweepSphere(sweepOrigin, delta, radius, cfg_.obstacle_layer_mask);
        if (hit.hit && hit.t < 0.98) {
          return false;
        }
      }

      // Require walkable floor support underneath the segment midpoint so
      // string-pulling never cuts across open floor cutouts or story gaps.
      if (cfg_.walkable_layer_mask != Layer::kNone) {
        const Vector3 mid = (fromNode.position + toNode.position) * 0.5;
        RayQuery down{};
        down.origin = Vector3{mid.x, mid.y + 0.75, mid.z};
        down.dir = Vector3{0.0, -1.0, 0.0};
        down.tMin = 0.0;
        down.tMax = 1.5;
        down.layerMask = cfg_.walkable_layer_mask;
        down.backfaceCull = false;
        const RayHit midHit = bvh->raycast(down);
        if (!midHit.hit || midHit.normal.y + 1e-9 < minNormalY) {
          return false;
        }
        if (std::abs(midHit.point.y - mid.y) > 0.50) {
          return false;
        }
      }

      return true;
    };

    finalChain.reserve(chain.size());
    finalChain.push_back(chain[0]);
    std::size_t idx = 0u;
    while (idx + 1u < chain.size()) {
      std::size_t nextIdx = idx + 1u;
      for (std::size_t candidate = chain.size(); candidate > idx + 2u; --candidate) {
        const std::size_t j = candidate - 1u;
        if (canStringPull(chain[idx], chain[j])) {
          nextIdx = j;
          break;
        }
      }
      idx = nextIdx;
      finalChain.push_back(chain[idx]);
    }
  }

  if (finalChain.size() <= 1u) {
    out_waypoints.push_back(nodes_[goalId].position);
    return true;
  }
  out_waypoints.reserve(finalChain.size() - 1u);
  for (std::size_t i = 1u; i < finalChain.size(); ++i) {
    out_waypoints.push_back(nodes_[finalChain[i]].position);
  }
  return true;
}

}  // namespace fs::spatial
