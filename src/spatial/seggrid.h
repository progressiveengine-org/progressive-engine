// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/seggrid.ts @ v1.7.7
/**
 * Uniform 2D spatial hash grid of road polyline segments used by `World` (`world/world.h`).
 *
 * Pipeline role & callers:
 * - Owned exclusively by `World` (with 40 m cell spacing) and queried on the hottest per-frame
 *   path in the simulator: `World::surfaceAt` (called every physics substep for every tyre and
 *   by `sim/ground.cpp`, `worldgen/elevation.cpp`, `worldgen/roadmesh.cpp`, and traffic/AI).
 *
 * Key design & performance invariants:
 * - Segment code packing: each entry stores `code = edgeId * 4096 + segIdx` (supporting up to
 *   4,096 polyline segments per road edge and full 64-bit pan-Eurasian edge IDs).
 * - Inline SoA bounding-box pre-filter: each `SegCell` stores a parallel `boxes` vector of
 *   4 doubles `[minX, minZ, maxX, maxZ]` per `code`. `World::surfaceAt` tests the query point
 *   against those contiguous 4-double AABBs before touching `World::edges[edgeId]` (`Sparse<Edge>`),
 *   rejecting ~90% of the ~20 segments in a 40 m cell in L1 cache without pointer chasing.
 * - Deterministic order preservation: `removeBox()` removes an entry via swap-with-last on
 *   both `codes` and its 4-double slice in `boxes`, matching `Grid2` (`core/geom.h`) exactly so
 *   tie-breaking order for overlapping surfaces stays identical across edits and builds.
 * - Cell hash key `(ix + 32768) * 65536 + (iz + 32768)` packs signed cell coordinates uniquely
 *   for `ix, iz` in `[-32768, 32767]` (over +/-1,310 km at 40 m cells; NaN/out-of-range inputs
 *   are rejected safely by `gridCell()`).
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "core/geom.h"

namespace fs {

/**
 * One occupied spatial grid cell holding parallel arrays:
 * - `codes[i]`: packed segment code (`edgeId * 4096 + segIdx`).
 * - `boxes[i*4 .. i*4+3]`: inflated segment AABB `[minX, minZ, maxX, maxZ]` in world metres
 *   used as a fast rejection filter before resolving `edgeId` in `World::edges`.
 */
struct SegCell {
  std::vector<int64_t> codes;
  std::vector<double> boxes;
};

/**
 * Uniform 2D spatial grid mapping world-space `(x, z)` cells of side `cell` metres to `SegCell`s.
 * Empty cells are erased from `map_` during `removeBox()` so chunk eviction frees memory.
 */
class SegGrid {
 public:
  /** Side length of one square grid cell in world metres (40 m in `World`). */
  double cell;

  explicit SegGrid(double cell_) : cell(cell_) {}

  /**
   * Insert segment `code` into every grid cell overlapped by the insertion box `(x0..x1, z0..z1)`,
   * storing the tighter per-segment AABB `(bx0, bz0, bx1, bz1)` alongside it in each cell.
   * Silently ignores non-finite or out-of-range coordinates rejected by `gridCell()`.
   */
  void insertBox(double x0, double z0, double x1, double z1, int64_t code, double bx0, double bz0, double bx1, double bz1) {
    const double c = cell;
    int64_t ix0, ix1, iz0, iz1;
    if (!gridCell(x0, c, ix0) || !gridCell(x1, c, ix1) || !gridCell(z0, c, iz0) || !gridCell(z1, c, iz1)) return;
    for (int64_t ix = ix0; ix <= ix1; ix++) {
      for (int64_t iz = iz0; iz <= iz1; iz++) {
        SegCell& cell_ = map_[key(ix, iz)];
        cell_.codes.push_back(code);
        cell_.boxes.push_back(bx0);
        cell_.boxes.push_back(bz0);
        cell_.boxes.push_back(bx1);
        cell_.boxes.push_back(bz1);
      }
    }
  }

  /**
   * Remove segment `code` from every grid cell overlapped by its original insertion box
   * `(x0..x1, z0..z1)`. Uses swap-with-last on both `codes` and `boxes` (4 doubles/entry)
   * and deletes the cell from `map_` when its last segment is removed.
   */
  void removeBox(double x0, double z0, double x1, double z1, int64_t code) {
    const double c = cell;
    int64_t ix0, ix1, iz0, iz1;
    if (!gridCell(x0, c, ix0) || !gridCell(x1, c, ix1) || !gridCell(z0, c, iz0) || !gridCell(z1, c, iz1)) return;
    for (int64_t ix = ix0; ix <= ix1; ix++) {
      for (int64_t iz = iz0; iz <= iz1; iz++) {
        auto it = map_.find(key(ix, iz));
        if (it == map_.end()) continue;
        std::vector<int64_t>& codes = it->second.codes;
        std::vector<double>& boxes = it->second.boxes;
        size_t i = 0;
        while (i < codes.size() && codes[i] != code) i++;
        if (i == codes.size()) continue;
        const size_t last = codes.size() - 1;
        codes[i] = codes[last];
        codes.pop_back();
        for (size_t j = 0; j < 4; j++) boxes[i * 4 + j] = boxes[last * 4 + j];
        boxes.resize(last * 4);
        if (last == 0) map_.erase(it);
      }
    }
  }

  /**
   * Return a pointer to the `SegCell` containing world point `(x, z)`, or `nullptr` if
   * the coordinate is non-finite or the cell is empty. Used directly by `World::surfaceAt`
   * to read both `codes` and inline `boxes`.
   */
  const SegCell* cellAt(double x, double z) const {
    int64_t ix, iz;
    if (!gridCell(x, cell, ix) || !gridCell(z, cell, iz)) return nullptr;
    auto it = map_.find(key(ix, iz));
    return it == map_.end() ? nullptr : &it->second;
  }

  /** Codes whose cells overlap the cell containing (x,z). */
  const std::vector<int64_t>& at(double x, double z) const {
    static const std::vector<int64_t> EMPTY_CODES;
    const SegCell* cell_ = cellAt(x, z);
    return cell_ ? cell_->codes : EMPTY_CODES;
  }

  /**
   * Visit every segment code stored in grid cells intersecting `[minX..maxX] x [minZ..maxZ]`.
   * Note: a segment spanning multiple cells will be visited once per overlapped cell; callers
   * that require uniqueness must deduplicate by `code` or `edgeId`.
   */
  template <class Visit>
  void queryBox(double minX, double minZ, double maxX, double maxZ, Visit&& visit) const {
    const double c = cell;
    int64_t x0, x1, z0, z1;
    if (!gridCell(minX, c, x0) || !gridCell(maxX, c, x1) || !gridCell(minZ, c, z0) || !gridCell(maxZ, c, z1)) return;
    for (int64_t ix = x0; ix <= x1; ix++) {
      for (int64_t iz = z0; iz <= z1; iz++) {
        auto it = map_.find(key(ix, iz));
        if (it == map_.end()) continue;
        const std::vector<int64_t>& codes = it->second.codes;
        for (size_t i = 0; i < codes.size(); i++) visit(codes[i]);
      }
    }
  }

 private:
  /** Sparse hash table from packed 2D cell coordinate `(ix, iz)` to `SegCell`. */
  std::unordered_map<int64_t, SegCell> map_;

  /** Pack signed cell indices `(ix, iz)` into a 64-bit key (collision-free for `|iz| < 32768`). */
  static int64_t key(int64_t ix, int64_t iz) { return (ix + 32768) * 65536 + (iz + 32768); }
};

}  // namespace fs
