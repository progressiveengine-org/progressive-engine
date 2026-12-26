// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/world/grid.ts @ v1.7.7
/**
 * Canonical 2D tiling grids and compact base64 occupancy bitsets shared between the
 * offline map build pipeline (`tools/`), editor/patch bakers (`src/editor/`, `src/patch/`),
 * and runtime streaming (`world/loader.h`, `world/macroworld.h`, `render/tiles_patch.cpp`).
 *
 * Grid coordinate system:
 * - Two nested square grids cover the world ground plane `(x = east, z = south)` in metres,
 *   both anchored at `(-GRID_OFFSET, -GRID_OFFSET)` = `(-200 km, -200 km)` so tile/chunk
 *   indices stay positive across Hesse and invariant as maps expand outward:
 *   - `TILE`  = `500 m`:  visual terrain/building/road/scenery `.fsb` tiles streamed around the camera.
 *   - `CHUNK` = `4000 m`: road-network graph chunks (`w/<cx>_<cz>.json.gz`, exactly 8x8 tiles each).
 * - Index mapping: `ix = floor((x + GRID_OFFSET) / size)`, `x_start = ix * size - GRID_OFFSET`.
 *
 * Bitfield wire layout (`GridBits` / `GridSet`):
 * - Rectangular occupancy window `[x0, x0 + w) x [z0, z0 + h)` serialized in `map.json`
 *   (`MapIndexJson::tiles` and `MapIndexJson::chunks`) as standard padded RFC 4648 base64.
 * - Row-major LSB-first packing: cell `(ix, iz)` maps to linear bit index
 *   `k = (iz - z0) * w + (ix - x0)`, stored at `bytes[k >> 3]` bit `(1 << (k & 7))`.
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace fs {

/** North-west grid origin offset in metres (`-200 km` in X and Z). */
constexpr double GRID_OFFSET = 200000;
/** Edge length of one render/terrain `.fsb` tile in metres (500 m x 500 m). */
constexpr double TILE = 500;
/** Edge length of one streamed road-network chunk in metres (4 km x 4 km = 8 x 8 tiles). */
constexpr double CHUNK = 4000;

/**
 * Compute the integer grid square index along one axis for world coordinate `v` (metres)
 * and cell size `size` (`TILE` or `CHUNK`).
 *
 * Edge-case invariant: NaN, infinity, or coordinates whose floored index exceeds `+/- 2e9`
 * return `INT_MIN`, a sentinel index that `GridSet::has()` always reports as absent.
 */
inline int gridIndex(double v, double size) {
  const double i = std::floor((v + GRID_OFFSET) / size);
  // (a place that is no number lies in no square: an index no grid has)
  if (!(i > -2e9 && i < 2e9)) return std::numeric_limits<int>::min();
  return static_cast<int>(i);
}

/** The lower corner (west, or north) of grid square `i`. */
inline double gridStart(int i, double size) { return i * size - GRID_OFFSET; }

/**
 * Compact JSON-serializable bitfield describing which squares of a 2D grid exist on disk.
 * Covers the inclusive rectangle `[x0 .. x0 + w - 1] x [z0 .. z0 + h - 1]` in row-major order.
 */
struct GridBits {
  int x0 = 0, z0 = 0, w = 0, h = 0;
  /** Standard padded base64 of the occupancy bytes; LSB-first within each byte. */
  std::string bits;
};

/** Encode raw bytes using the standard RFC 4648 base64 alphabet with `=` padding (JS `btoa` parity). */
std::string base64Encode(const std::vector<uint8_t>& bytes);

/**
 * Decode a standard padded base64 string (JS `atob` parity).
 * Returns an empty vector if length is not a multiple of 4 or any non-base64 character appears.
 */
std::vector<uint8_t> base64Decode(const std::string& text);

/**
 * Dense rectangular 2D bitset for O(1) tile/chunk existence queries (`WorldLoader`,
 * `MapCut`, `editor/bake.cpp`, `world/backbone.cpp`).
 *
 * Backed by `ceil(w * h / 8)` bytes in `bytes_`; bit `k = (iz - z0) * w + (ix - x0)` lives
 * at `bytes_[k >> 3] & (1 << (k & 7))`. Out-of-bounds reads return `false`; out-of-bounds
 * writes are ignored safely.
 */
class GridSet {
 public:
  int x0 = 0, z0 = 0, w = 0, h = 0;

  GridSet() = default;
  /** Allocate an empty `w x h` bitset anchored at `(x0, z0)`. */
  GridSet(int x0, int z0, int w, int h);
  /** Construct a bitset from pre-existing packed occupancy bytes. */
  GridSet(int x0, int z0, int w, int h, std::vector<uint8_t> bytes);

  /** Deserialize a `GridSet` from its `GridBits` JSON representation. */
  static GridSet from(const GridBits& json);

  /** Construct the tightest bounding `GridSet` containing all `(ix, iz)` pairs in `squares`. */
  static GridSet of(const std::vector<std::pair<int, int>>& squares);

  /** Mark grid square `(ix, iz)` as present (no-op if outside `[x0, x0+w) x [z0, z0+h)`). */
  void add(int ix, int iz);
  /** Test whether grid square `(ix, iz)` is present in this set. */
  bool has(int ix, int iz) const;
  /** Count the total number of present squares (Kernighan popcount across `bytes_`). */
  int count() const;

  /** Serialize this bitset back into its `GridBits` JSON form. */
  GridBits toJSON() const;

 private:
  std::vector<uint8_t> bytes_;
};

}  // namespace fs
