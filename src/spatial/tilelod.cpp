// SPDX-License-Identifier: AGPL-3.0-only
// 2.6 lane perf (part B): the tile layers' level of detail by the thickness of their triangles (render/tilelod.h)
#include "spatial/tilelod.h"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <vector>

namespace fs {

bool tileLayerLod = true;
bool tileLodKeepOriginal = false;

namespace {
std::mutex& originalsMutex() {
  static auto* m = new std::mutex();
  return *m;
}
std::unordered_map<const BufferGeometry*, AttrPtr>& originals() {
  static auto* m = new std::unordered_map<const BufferGeometry*, AttrPtr>();
  return *m;
}
}  // namespace

AttrPtr originalIndex(const BufferGeometry& g) {
  std::lock_guard<std::mutex> lock(originalsMutex());
  const auto it = originals().find(&g);
  return it == originals().end() ? nullptr : it->second;
}

namespace {

double thickness(const BufferAttribute& pos, uint32_t a, uint32_t b, uint32_t c, double sx, double sy, double sz) {
  const double ax = pos.getX(a) * sx, ay = pos.getY(a) * sy, az = pos.getZ(a) * sz;
  const double bx = pos.getX(b) * sx - ax, by = pos.getY(b) * sy - ay, bz = pos.getZ(b) * sz - az;
  const double cx = pos.getX(c) * sx - ax, cy = pos.getY(c) * sy - ay, cz = pos.getZ(c) * sz - az;
  const double nx = by * cz - bz * cy, ny = bz * cx - bx * cz, nz = bx * cy - by * cx;
  const double area2 = std::sqrt(nx * nx + ny * ny + nz * nz);
  const double ab = bx * bx + by * by + bz * bz, ac = cx * cx + cy * cy + cz * cz;
  const double bc = (cx - bx) * (cx - bx) + (cy - by) * (cy - by) + (cz - bz) * (cz - bz);
  const double longest = std::sqrt(std::max({ab, ac, bc}));
  return longest > 0 ? area2 / longest : 0;
}

}  // namespace

void sortThickestFirst(BufferGeometry& g, double sx, double sy, double sz) {
  const AttrPtr index = g.index;
  const AttrPtr pos = g.position();
  if (!index || !pos) return;
  if (tileLodKeepOriginal) {
    std::lock_guard<std::mutex> lock(originalsMutex());
    originals()[&g] = index;
  }
  const size_t n = index->count() / 3;
  std::vector<float> thick(n);
  for (size_t t = 0; t < n; t++)
    thick[t] = static_cast<float>(thickness(*pos, static_cast<uint32_t>(index->getX(t * 3)), static_cast<uint32_t>(index->getX(t * 3 + 1)),
                                            static_cast<uint32_t>(index->getX(t * 3 + 2)), sx, sy, sz));
  std::vector<uint32_t> order(n);
  std::iota(order.begin(), order.end(), 0u);
  // (stable: triangles alike keep the order the map had)
  std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return thick[a] > thick[b]; });
  std::vector<uint32_t> out(n * 3);
  for (size_t t = 0; t < n; t++)
    for (size_t k = 0; k < 3; k++) out[t * 3 + k] = static_cast<uint32_t>(index->getX(order[t] * 3 + k));
  const bool wide = index->type == AttrType::U32;
  if (wide) g.setIndex(attr(std::move(out), 1));
  else {
    std::vector<uint16_t> narrow(out.begin(), out.end());
    g.setIndex(attr(std::move(narrow), 1));
  }
}

int indicesThicker(const BufferGeometry& g, double sx, double sy, double sz, double thin) {
  const AttrPtr index = g.index;
  const AttrPtr pos = g.position();
  if (!index || !pos) return 0;
  const size_t n = index->count() / 3;
  if (thin <= 0) return static_cast<int>(n * 3);
  // (the first triangle thinner than that: they are thickest first)
  size_t lo = 0, hi = n;
  while (lo < hi) {
    const size_t mid = (lo + hi) / 2;
    const double t = thickness(*pos, static_cast<uint32_t>(index->getX(mid * 3)), static_cast<uint32_t>(index->getX(mid * 3 + 1)), static_cast<uint32_t>(index->getX(mid * 3 + 2)), sx, sy, sz);
    if (t >= thin) lo = mid + 1;
    else hi = mid;
  }
  return static_cast<int>(lo * 3);
}

}  // namespace fs
