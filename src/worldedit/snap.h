// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file snap.h
 * @brief Generic 2D/3D placement snapping (nodes, corners, centerlines, edges, angles, grid),
 *        migrated from DriveSim (`src/editor/snap.h`) into Progressive Engine (`pe_worldedit`).
 */
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace fs::worldedit {

struct SnapSettings {
  /** Grid step in metres (`0` off, or `0.1` / `0.5` / `1.0`, or any positive custom step). */
  double grid = 0.5;
  /** Snap to host-provided centerlines (road axes, structural grid lines). */
  bool lines = false;
  /** Snap to host-provided offset edges (carriageway kerbs, wall faces). */
  bool edges = false;
  /** Snap to host-provided discrete nodes (junctions, structural joints). */
  bool nodes = true;
  /** Snap to provided outline corners. */
  bool corners = true;
  /** Angular step in degrees (`0` off, or `90` / `15` / `5`). */
  double angle = 0.0;

  [[nodiscard]] bool any() const noexcept {
    return grid > 0.0 || lines || edges || nodes || corners || angle > 0.0;
  }

  [[nodiscard]] std::string toText() const;
  [[nodiscard]] static SnapSettings fromText(const std::string& text);
};

struct SnapPoint {
  double x = 0.0;
  double z = 0.0;
};

struct SnapSegment {
  double ax = 0.0;
  double az = 0.0;
  double bx = 0.0;
  double bz = 0.0;
  /** Optional lateral half-width for offset edge snapping (e.g. road half-width or wall half-thickness). */
  double halfWidth = 0.0;
};

/** Optional host callbacks supplying domain-specific nodes and line segments (roads, walls, structural grids). */
struct SnapHooks {
  std::function<std::optional<SnapPoint>(double x, double z, double reach)> nearestNode;
  std::function<std::vector<SnapSegment>(double x, double z, double reach)> nearbySegments;
};

struct Snapped {
  double x = 0.0;
  double z = 0.0;
  /** What the point snapped to: `""`, `"node"`, `"corner"`, `"line"`, `"edge"`, `"angle"`, or `"grid"`. */
  const char* to = "";
};

/**
 * Snaps horizontal point `(x, z)` using priority order identical to DriveSim's editor:
 *   1. `node` (via `hooks.nearestNode`)
 *   2. `corner` (from flat `[x0, z0, x1, z1, ...]` `corners`)
 *   3. `line` / `edge` (via `hooks.nearbySegments`)
 *   4. `angle` step relative to previous polyline vertex (`before`)
 *   5. `grid` step
 */
[[nodiscard]] Snapped snapPlace(
    const SnapSettings& s,
    double x,
    double z,
    double reach,
    const std::vector<double>& corners = {},
    const std::vector<double>& before = {},
    const SnapHooks* hooks = nullptr);

/** Snaps an elevation scalar `y` to a vertical grid step when `step > 0`. */
[[nodiscard]] double snapElevation(double y, double step) noexcept;

}  // namespace fs::worldedit
