// SPDX-License-Identifier: AGPL-3.0-only
// Origin: tools/mapgen/meshacc.ts @ v1.7.7 (+17)
/**
 * Implementation of `MeshAcc`, thread-local `OwnerScope`, `TileSet` lazy tile bucketing,
 * and centroid-sorted ribbon/quad/triangle emission (`addBand`, `addQuad`, `addTriangles`,
 * `worldgen/meshacc.h`).
 */
#include "engine/meshacc.h"

#include <algorithm>
#include <cmath>

namespace fs::gen {

uint32_t MeshAcc::vert(double x, double y, double z, const std::vector<double>& attrs) {
  const uint32_t i = static_cast<uint32_t>(pos.size() / 3);
  pos.push_back(x);
  pos.push_back(y);
  pos.push_back(z);
  for (int k = 0; k < n8; k++) a8.push_back(static_cast<size_t>(k) < attrs.size() ? attrs[static_cast<size_t>(k)] : 0);
  for (int k = 0; k < n16; k++) a16.push_back(static_cast<size_t>(n8 + k) < attrs.size() ? attrs[static_cast<size_t>(n8 + k)] : 0);
  return i;
}

// --- 2.6.x maps lane: G6 ---
namespace {
thread_local uint64_t owner_ = 0;
}
uint64_t currentOwner() { return owner_; }
OwnerScope::OwnerScope(uint64_t owner) : was_(owner_) { owner_ = owner; }
OwnerScope::~OwnerScope() { owner_ = was_; }
// --- maps lane: end ---

void MeshAcc::tri(uint32_t a, uint32_t b, uint32_t c, double nx, double ny, double nz) {
  const std::vector<double>& p = pos;
  const double ax = p[a * 3];
  const double ay = p[a * 3 + 1];
  const double az = p[a * 3 + 2];
  const double ux = p[b * 3] - ax;
  const double uy = p[b * 3 + 1] - ay;
  const double uz = p[b * 3 + 2] - az;
  const double vx = p[c * 3] - ax;
  const double vy = p[c * 3 + 1] - ay;
  const double vz = p[c * 3 + 2] - az;
  const double cx = uy * vz - uz * vy;
  const double cy = uz * vx - ux * vz;
  const double cz = ux * vy - uy * vx;
  if (cx * cx + cy * cy + cz * cz < 1e-12) return;  // degenerate
  if (cx * nx + cy * ny + cz * nz >= 0) {
    idx.push_back(a);
    idx.push_back(b);
    idx.push_back(c);
  } else {
    idx.push_back(a);
    idx.push_back(c);
    idx.push_back(b);
  }
  own.push_back(currentOwner());  // (2.6.x maps lane, G6)
}

TileSet::TileSet(double minX_, double minZ_, double maxX, double maxZ, double size_)
    : minX(minX_), minZ(minZ_), size(size_), nx(static_cast<int>(std::round((maxX - minX_) / size_))), nz(static_cast<int>(std::round((maxZ - minZ_) / size_))) {}

TileData& TileSet::at(double x, double z) {
  const int ix = std::max(0, std::min(nx - 1, static_cast<int>(std::floor((x - minX) / size))));
  const int iz = std::max(0, std::min(nz - 1, static_cast<int>(std::floor((z - minZ) / size))));
  const auto key = std::make_pair(ix, iz);
  const auto it = byKey_.find(key);
  if (it != byKey_.end()) return *it->second;
  tiles.push_back(std::make_unique<TileData>(ix, iz));
  byKey_[key] = tiles.back().get();
  return *tiles.back();
}

TileData* TileSet::find(int ix, int iz) {
  const auto it = byKey_.find(std::make_pair(ix, iz));
  return it == byKey_.end() ? nullptr : it->second;
}

MeshAcc& layerOf(TileData& t, Layer layer) { return layer == Layer::ground ? t.ground : layer == Layer::mark ? t.mark : t.struct_; }

void addBand(TileSet& ts, Layer layer, const double* a, const double* b, size_t n, const std::vector<double>& attrs, double nx, double ny, double nz) {
  TileData* prevTile = nullptr;
  uint32_t pa = 0;
  uint32_t pb = 0;
  for (size_t i = 0; i + 1 < n; i++) {
    const size_t i3 = i * 3;
    const double cx = (a[i3] + a[i3 + 3] + b[i3] + b[i3 + 3]) / 4;
    const double cz = (a[i3 + 2] + a[i3 + 5] + b[i3 + 2] + b[i3 + 5]) / 4;
    TileData& tile = ts.at(cx, cz);
    MeshAcc& m = layerOf(tile, layer);
    if (&tile != prevTile) {
      pa = m.vert(a[i3], a[i3 + 1], a[i3 + 2], attrs);
      pb = m.vert(b[i3], b[i3 + 1], b[i3 + 2], attrs);
      prevTile = &tile;
    }
    const uint32_t na = m.vert(a[i3 + 3], a[i3 + 4], a[i3 + 5], attrs);
    const uint32_t nb = m.vert(b[i3 + 3], b[i3 + 4], b[i3 + 5], attrs);
    m.quad(pa, na, nb, pb, nx, ny, nz);
    pa = na;
    pb = nb;
  }
}

void addQuad(TileSet& ts, Layer layer, const double* p, const std::vector<double>& attrs, double nx, double ny, double nz) {
  TileData& tile = ts.at((p[0] + p[3] + p[6] + p[9]) / 4, (p[2] + p[5] + p[8] + p[11]) / 4);
  MeshAcc& m = layerOf(tile, layer);
  const uint32_t i0 = m.vert(p[0], p[1], p[2], attrs);
  const uint32_t i1 = m.vert(p[3], p[4], p[5], attrs);
  const uint32_t i2 = m.vert(p[6], p[7], p[8], attrs);
  const uint32_t i3 = m.vert(p[9], p[10], p[11], attrs);
  m.quad(i0, i1, i2, i3, nx, ny, nz);
}

void addTriangles(TileSet& ts, Layer layer, const double* p, size_t n, const std::vector<uint32_t>& tris, const std::vector<double>& attrs, double nx, double ny, double nz) {
  if (tris.empty()) return;
  double cx = 0;
  double cz = 0;
  for (size_t i = 0; i < n; i++) {
    cx += p[i * 3];
    cz += p[i * 3 + 2];
  }
  TileData& tile = ts.at(cx / static_cast<double>(n), cz / static_cast<double>(n));
  MeshAcc& m = layerOf(tile, layer);
  std::vector<int64_t> map(n, -1);
  const auto vi = [&](uint32_t i) {
    if (map[i] < 0) map[i] = m.vert(p[i * 3], p[i * 3 + 1], p[i * 3 + 2], attrs);
    return static_cast<uint32_t>(map[i]);
  };
  for (size_t t = 0; t + 2 < tris.size(); t += 3) {
    // (the corners in the order the original asks for them: vi is called left to right)
    const uint32_t a = vi(tris[t]);
    const uint32_t b = vi(tris[t + 1]);
    const uint32_t c = vi(tris[t + 2]);
    m.tri(a, b, c, nx, ny, nz);
  }
}

}  // namespace fs::gen
