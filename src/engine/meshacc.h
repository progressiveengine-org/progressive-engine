// SPDX-License-Identifier: AGPL-3.0-only
// Origin: tools/mapgen/meshacc.ts @ v1.7.7 (+17: the map pipeline of the original's working tree)
/**
 * Per-tile indexed geometry accumulator (`MeshAcc`, `TileData`, `TileSet`), thread-local
 * Tile v3 triangle-ownership scoping (`OwnerScope`), and tile-sorted primitive builders
 * (`addBand`, `addQuad`, `addTriangles`) in `namespace fs::gen`.
 *
 * Pipeline role & callers (10 source files + 9 tests):
 * - Shared geometry backend for every procedural generator in `src/worldgen/` (`roadmesh`,
 *   `streetpaint`, `median`, `parking`, `roadside`, `tunnel`, `buildings`, `facadedetail`)
 *   and live editor tile regeneration (`editor/tools/roadregen.h`, `streetthings.cpp`).
 *
 * Winding, tiling & ownership invariants:
 * - `MeshAcc::tri()` computes the cross-product face normal, silently drops degenerate
 *   triangles (`|cross|^2 < 1e-12`), and automatically swaps `(b, c)` if `cross · (nx, ny, nz) < 0`
 *   so outward/upward winding is guaranteed regardless of input ribbon orientation.
 * - Each emitted triangle appends `currentOwner()` (set via RAII `OwnerScope` using `world/tileown.h`
 *   parity-encoded road/junction IDs or 64-bit OSM building IDs) to `MeshAcc::own`.
 * - `addBand()` / `addQuad()` / `addTriangles()` assign each primitive to the tile containing
 *   its XZ centroid (`TileSet::at`), sharing vertices along a ribbon inside a tile and breaking
 *   cleanly across 500 m tile boundaries.
 */
#pragma once

#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace fs::gen {

// --- 2.6.x maps lane: G6 – who owns a triangle (docs/EDITOR.md 7.3 "G6 – tile format v3", world/tileown.h) ---
/**
 * The owner of the triangles made now: 0 nobody (what the generators cannot say), 1 + 2·edge a road, 2 + 2·node a
 * junction – as world/tileown.h numbers them.  Set for a while by an OwnerScope (RoadMesher::build round each road and
 * junction); one per thread.
 */
uint64_t currentOwner();
class OwnerScope {
 public:
  explicit OwnerScope(uint64_t owner);
  ~OwnerScope();
  OwnerScope(const OwnerScope&) = delete;
  OwnerScope& operator=(const OwnerScope&) = delete;

 private:
  uint64_t was_;
};
// --- maps lane: end ---

/** Growable indexed triangle mesh with `stride` extra bytes/shorts per vertex. */
class MeshAcc {
 public:
  std::vector<double> pos;
  /** per-vertex byte attributes (material id, or r,g,b …) */
  std::vector<double> a8;
  /** per-vertex short attributes (uv, wall dimensions …) in metres */
  std::vector<double> a16;
  std::vector<uint32_t> idx;
  /** (2.6.x maps lane, G6) the owner of each triangle of `idx` (currentOwner() when it was made) – whoever empties idx empties this */
  std::vector<uint64_t> own;
  const int n8;
  const int n16;

  explicit MeshAcc(int n8_, int n16_ = 0) : n8(n8_), n16(n16_) {}

  size_t count() const { return pos.size() / 3; }

  /** (`attrs`: the n8 bytes, then the n16 shorts – what is not given is 0) */
  uint32_t vert(double x, double y, double z, const std::vector<double>& attrs);

  /** Add a triangle, flipped if necessary so that its normal has a positive dot with (nx,ny,nz). */
  void tri(uint32_t a, uint32_t b, uint32_t c, double nx = 0, double ny = 1, double nz = 0);

  void quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d, double nx = 0, double ny = 1, double nz = 0) {
    tri(a, b, c, nx, ny, nz);
    tri(a, c, d, nx, ny, nz);
  }
};

class TileData {
 public:
  const int ix;
  const int iz;
  /** road surfaces, sidewalks, kerbs, verges: 1 byte material */
  MeshAcc ground{1};
  /** paint: 1 byte material */
  MeshAcc mark{1};
  /** bridges, walls, fences, guard rails: r, g, b */
  MeshAcc struct_{3};
  /** 2.5.0 (lane z): what shines by itself – a tunnel's lamps: r, g, b (drawn unlit: the overlay "glow") */
  MeshAcc glow{3};
  /** collision segments x1,z1,x2,z2,baseY (walls, parapets, guard rails) */
  std::vector<double> collSeg;
  /** trees the mesher plants (build-outs, medians, bulbs, verges): x, y, z, height, kind – five numbers each */
  std::vector<double> trees;

  TileData(int ix_, int iz_) : ix(ix_), iz(iz_) {}
};

/** 'ground' | 'mark' | 'struct' */
enum class Layer { ground, mark, struct_ };

class TileSet {
 public:
  const double minX;
  const double minZ;
  const double size;
  const int nx;
  const int nz;
  /** (by "ix,iz" of the window, in the order they were first asked for – as the original's Map) */
  std::vector<std::unique_ptr<TileData>> tiles;

  TileSet(double minX, double minZ, double maxX, double maxZ, double size);

  TileData& at(double x, double z);
  /** the tile of the window's column ix and row iz, if anything was put into it */
  TileData* find(int ix, int iz);

 private:
  std::map<std::pair<int, int>, TileData*> byKey_;
};

MeshAcc& layerOf(TileData& t, Layer layer);

/**
 * A band between two stride-3 polylines with the same vertex count
 * (e.g. the two edges of a lane).  Quads are sorted into tiles by centroid;
 * vertices are shared along the band inside a tile.
 */
void addBand(TileSet& ts, Layer layer, const double* a, const double* b, size_t n, const std::vector<double>& attrs, double nx = 0, double ny = 1, double nz = 0);
inline void addBand(TileSet& ts, Layer layer, const std::vector<double>& a, const std::vector<double>& b, const std::vector<double>& attrs, double nx = 0, double ny = 1, double nz = 0) {
  addBand(ts, layer, a.data(), b.data(), a.size() / 3, attrs, nx, ny, nz);
}

/** A single convex quad given by four [x,y,z] corners (in order around the quad). */
void addQuad(TileSet& ts, Layer layer, const double* p, const std::vector<double>& attrs, double nx = 0, double ny = 1, double nz = 0);
inline void addQuad(TileSet& ts, Layer layer, const std::vector<double>& p, const std::vector<double>& attrs, double nx = 0, double ny = 1, double nz = 0) {
  addQuad(ts, layer, p.data(), attrs, nx, ny, nz);
}

/** Triangle soup (indices into stride-3 `p`, `n` points) placed into the tile of its centroid. */
void addTriangles(TileSet& ts, Layer layer, const double* p, size_t n, const std::vector<uint32_t>& tris, const std::vector<double>& attrs, double nx = 0, double ny = 1, double nz = 0);

}  // namespace fs::gen
