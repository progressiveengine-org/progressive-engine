// SPDX-License-Identifier: AGPL-3.0-only
#include "gi/bvh.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include "core/threadpool.h"

namespace fs::gi {

namespace {

inline void normalize3(float& x, float& y, float& z) noexcept {
  const float len = std::sqrt(x * x + y * y + z * z);
  if (len > 1e-8f) {
    const float inv = 1.0f / len;
    x *= inv;
    y *= inv;
    z *= inv;
  } else {
    x = 0.0f;
    y = 1.0f;
    z = 0.0f;
  }
}

inline Aabb triangleAabb(const GpuTriangle& t) noexcept {
  Aabb b;
  b.expand(t.v0[0], t.v0[1], t.v0[2]);
  b.expand(t.v1[0], t.v1[1], t.v1[2]);
  b.expand(t.v2[0], t.v2[1], t.v2[2]);
  return b;
}

inline std::array<float, 3> triangleCentroid(const GpuTriangle& t) noexcept {
  return {
      (t.v0[0] + t.v1[0] + t.v2[0]) * (1.0f / 3.0f),
      (t.v0[1] + t.v1[1] + t.v2[1]) * (1.0f / 3.0f),
      (t.v0[2] + t.v1[2] + t.v2[2]) * (1.0f / 3.0f),
  };
}

inline float triangleArea(const std::array<float, 3>& a, const std::array<float, 3>& b,
                          const std::array<float, 3>& c) noexcept {
  const float e1x = b[0] - a[0], e1y = b[1] - a[1], e1z = b[2] - a[2];
  const float e2x = c[0] - a[0], e2y = c[1] - a[1], e2z = c[2] - a[2];
  const float cx = e1y * e2z - e1z * e2y;
  const float cy = e1z * e2x - e1x * e2z;
  const float cz = e1x * e2y - e1y * e2x;
  return 0.5f * std::sqrt(cx * cx + cy * cy + cz * cz);
}

struct BuildPrim {
  uint32_t originalIdx = 0u;
  Aabb bounds{};
  std::array<float, 3> centroid{};
};

constexpr int kSahBins = 12;
constexpr uint32_t kMaxLeafPrims = 4u;

void buildBvhRecursive(
    uint32_t nodeIdx, uint32_t start, uint32_t count, std::vector<BuildPrim>& prims,
    std::vector<GpuBvhNode>& nodes) {
  Aabb nodeBounds;
  Aabb centroidBounds;
  for (uint32_t i = 0; i < count; ++i) {
    nodeBounds.expand(prims[start + i].bounds);
    const auto& c = prims[start + i].centroid;
    centroidBounds.expand(c[0], c[1], c[2]);
  }

  GpuBvhNode& node = nodes[nodeIdx];
  node.bmin[0] = nodeBounds.minX;
  node.bmin[1] = nodeBounds.minY;
  node.bmin[2] = nodeBounds.minZ;
  node.bmax[0] = nodeBounds.maxX;
  node.bmax[1] = nodeBounds.maxY;
  node.bmax[2] = nodeBounds.maxZ;

  if (count <= kMaxLeafPrims) {
    node.leftOrFirst = start;
    node.count = count;
    return;
  }

  // Evaluate binned SAH across all 3 axes.
  int bestAxis = -1;
  float bestSplitPos = 0.0f;
  float bestCost = static_cast<float>(count) * nodeBounds.surfaceArea();

  for (int axis = 0; axis < 3; ++axis) {
    const float cMin = (axis == 0) ? centroidBounds.minX : (axis == 1 ? centroidBounds.minY : centroidBounds.minZ);
    const float cMax = (axis == 0) ? centroidBounds.maxX : (axis == 1 ? centroidBounds.maxY : centroidBounds.maxZ);
    const float extent = cMax - cMin;
    if (extent < 1e-6f) continue;

    struct Bin {
      Aabb bounds{};
      uint32_t count = 0u;
    };
    Bin bins[kSahBins];
    const float scale = static_cast<float>(kSahBins) / extent;

    for (uint32_t i = 0; i < count; ++i) {
      const float cv = prims[start + i].centroid[axis];
      int bIdx = static_cast<int>((cv - cMin) * scale);
      bIdx = std::clamp(bIdx, 0, kSahBins - 1);
      bins[bIdx].count++;
      bins[bIdx].bounds.expand(prims[start + i].bounds);
    }

    float leftArea[kSahBins - 1]{};
    uint32_t leftCount[kSahBins - 1]{};
    Aabb leftBox;
    uint32_t leftSum = 0u;
    for (int i = 0; i < kSahBins - 1; ++i) {
      leftSum += bins[i].count;
      leftBox.expand(bins[i].bounds);
      leftCount[i] = leftSum;
      leftArea[i] = leftSum > 0u ? leftBox.surfaceArea() : 0.0f;
    }

    Aabb rightBox;
    uint32_t rightSum = 0u;
    for (int i = kSahBins - 1; i > 0; --i) {
      rightSum += bins[i].count;
      rightBox.expand(bins[i].bounds);
      const float rightArea = rightSum > 0u ? rightBox.surfaceArea() : 0.0f;
      const uint32_t lCount = leftCount[i - 1];
      if (lCount == 0u || rightSum == 0u) continue;
      const float cost = 0.25f * nodeBounds.surfaceArea() +
                         static_cast<float>(lCount) * leftArea[i - 1] +
                         static_cast<float>(rightSum) * rightArea;
      if (cost < bestCost) {
        bestCost = cost;
        bestAxis = axis;
        bestSplitPos = cMin + static_cast<float>(i) * (extent / static_cast<float>(kSahBins));
      }
    }
  }

  uint32_t mid = start + count / 2u;
  if (bestAxis >= 0) {
    auto it = std::partition(prims.begin() + start, prims.begin() + start + count,
                             [bestAxis, bestSplitPos](const BuildPrim& p) {
                               return p.centroid[bestAxis] < bestSplitPos;
                             });
    mid = static_cast<uint32_t>(it - prims.begin());
    if (mid == start || mid == start + count) {
      mid = start + count / 2u;
    }
  } else {
    // Fallback longest-axis median split if SAH finds no gain.
    const float dx = centroidBounds.maxX - centroidBounds.minX;
    const float dy = centroidBounds.maxY - centroidBounds.minY;
    const float dz = centroidBounds.maxZ - centroidBounds.minZ;
    int axis = (dx >= dy && dx >= dz) ? 0 : (dy >= dz ? 1 : 2);
    std::nth_element(prims.begin() + start, prims.begin() + mid, prims.begin() + start + count,
                     [axis](const BuildPrim& a, const BuildPrim& b) {
                       return a.centroid[axis] < b.centroid[axis];
                     });
  }

  const uint32_t leftIdx = static_cast<uint32_t>(nodes.size());
  nodes.emplace_back();
  nodes.emplace_back();
  nodes[nodeIdx].leftOrFirst = leftIdx;
  nodes[nodeIdx].count = 0u;

  buildBvhRecursive(leftIdx, start, mid - start, prims, nodes);
  buildBvhRecursive(leftIdx + 1u, mid, start + count - mid, prims, nodes);
}

inline bool intersectAabb(
    const float bmin[3], const float bmax[3], const std::array<float, 3>& o,
    const std::array<float, 3>& invD, float tMin, float tMax, float& tHitOut) noexcept {
  const float tx0 = (bmin[0] - o[0]) * invD[0];
  const float tx1 = (bmax[0] - o[0]) * invD[0];
  const float ty0 = (bmin[1] - o[1]) * invD[1];
  const float ty1 = (bmax[1] - o[1]) * invD[1];
  const float tz0 = (bmin[2] - o[2]) * invD[2];
  const float tz1 = (bmax[2] - o[2]) * invD[2];

  const float tEnter = std::max({tMin, std::min(tx0, tx1), std::min(ty0, ty1), std::min(tz0, tz1)});
  const float tExit = std::min({tMax, std::max(tx0, tx1), std::max(ty0, ty1), std::max(tz0, tz1)});
  tHitOut = tEnter;
  return tExit >= tEnter;
}

inline bool intersectTriMollerTrumbore(
    const GpuTriangle& tri, const std::array<float, 3>& o, const std::array<float, 3>& d,
    float tMin, float tMax, float& tOut, float& uOut, float& vOut) noexcept {
  const float e1x = tri.v1[0] - tri.v0[0], e1y = tri.v1[1] - tri.v0[1], e1z = tri.v1[2] - tri.v0[2];
  const float e2x = tri.v2[0] - tri.v0[0], e2y = tri.v2[1] - tri.v0[1], e2z = tri.v2[2] - tri.v0[2];
  const float px = d[1] * e2z - d[2] * e2y;
  const float py = d[2] * e2x - d[0] * e2z;
  const float pz = d[0] * e2y - d[1] * e2x;
  const float det = e1x * px + e1y * py + e1z * pz;
  if (std::fabs(det) < 1e-8f) return false;
  const float invDet = 1.0f / det;

  const float tx = o[0] - tri.v0[0], ty = o[1] - tri.v0[1], tz = o[2] - tri.v0[2];
  const float u = (tx * px + ty * py + tz * pz) * invDet;
  if (u < 0.0f || u > 1.0f) return false;

  const float qx = ty * e1z - tz * e1y;
  const float qy = tz * e1x - tx * e1z;
  const float qz = tx * e1y - ty * e1x;
  const float v = (d[0] * qx + d[1] * qy + d[2] * qz) * invDet;
  if (v < 0.0f || u + v > 1.0f) return false;

  const float t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
  if (t < tMin || t > tMax) return false;

  tOut = t;
  uOut = u;
  vOut = v;
  return true;
}

uint32_t xorshift32(uint32_t& state) noexcept {
  state ^= state << 13;
  state ^= state >> 17;
  state ^= state << 5;
  return state;
}

float rand01(uint32_t& state) noexcept {
  return static_cast<float>(xorshift32(state) & 0x00FFFFFFu) * (1.0f / 16777216.0f);
}

}  // namespace

void Aabb::expand(float x, float y, float z) noexcept {
  minX = std::min(minX, x);
  minY = std::min(minY, y);
  minZ = std::min(minZ, z);
  maxX = std::max(maxX, x);
  maxY = std::max(maxY, y);
  maxZ = std::max(maxZ, z);
}

void Aabb::expand(const Aabb& other) noexcept {
  if (!other.valid()) return;
  expand(other.minX, other.minY, other.minZ);
  expand(other.maxX, other.maxY, other.maxZ);
}

float Aabb::surfaceArea() const noexcept {
  if (!valid()) return 0.0f;
  const float dx = std::max(0.0f, maxX - minX);
  const float dy = std::max(0.0f, maxY - minY);
  const float dz = std::max(0.0f, maxZ - minZ);
  return 2.0f * (dx * dy + dy * dz + dz * dx);
}

std::array<float, 3> Aabb::center() const noexcept {
  return {0.5f * (minX + maxX), 0.5f * (minY + maxY), 0.5f * (minZ + maxZ)};
}

void Blas::buildSah() {
  nodes.clear();
  bounds = Aabb{};
  if (triangles.empty()) return;

  std::vector<BuildPrim> prims(triangles.size());
  for (size_t i = 0; i < triangles.size(); ++i) {
    prims[i].originalIdx = static_cast<uint32_t>(i);
    prims[i].bounds = triangleAabb(triangles[i]);
    prims[i].centroid = triangleCentroid(triangles[i]);
  }

  nodes.reserve(triangles.size() * 2u);
  nodes.emplace_back();
  buildBvhRecursive(0u, 0u, static_cast<uint32_t>(prims.size()), prims, nodes);

  // Reorder triangles to match leaf layout so GPU leaves are contiguous.
  std::vector<GpuTriangle> reordered(triangles.size());
  for (size_t i = 0; i < prims.size(); ++i) {
    reordered[i] = triangles[prims[i].originalIdx];
  }
  triangles.swap(reordered);

  bounds = Aabb{};
  bounds.minX = nodes[0].bmin[0];
  bounds.minY = nodes[0].bmin[1];
  bounds.minZ = nodes[0].bmin[2];
  bounds.maxX = nodes[0].bmax[0];
  bounds.maxY = nodes[0].bmax[1];
  bounds.maxZ = nodes[0].bmax[2];
}

void Blas::refit() {
  if (nodes.empty()) return;
  // Because children always have strictly larger indices than parents in our pre-order build,
  // a single reverse linear sweep refits the entire BLAS in O(N) with zero recursion.
  for (int idx = static_cast<int>(nodes.size()) - 1; idx >= 0; --idx) {
    GpuBvhNode& node = nodes[static_cast<size_t>(idx)];
    Aabb box;
    if (node.count > 0u) {
      for (uint32_t i = 0u; i < node.count; ++i) {
        box.expand(triangleAabb(triangles[node.leftOrFirst + i]));
      }
    } else {
      const GpuBvhNode& l = nodes[node.leftOrFirst];
      const GpuBvhNode& r = nodes[node.leftOrFirst + 1u];
      box.expand(l.bmin[0], l.bmin[1], l.bmin[2]);
      box.expand(l.bmax[0], l.bmax[1], l.bmax[2]);
      box.expand(r.bmin[0], r.bmin[1], r.bmin[2]);
      box.expand(r.bmax[0], r.bmax[1], r.bmax[2]);
    }
    node.bmin[0] = box.minX;
    node.bmin[1] = box.minY;
    node.bmin[2] = box.minZ;
    node.bmax[0] = box.maxX;
    node.bmax[1] = box.maxY;
    node.bmax[2] = box.maxZ;
  }
  bounds.minX = nodes[0].bmin[0];
  bounds.minY = nodes[0].bmin[1];
  bounds.minZ = nodes[0].bmin[2];
  bounds.maxX = nodes[0].bmax[0];
  bounds.maxY = nodes[0].bmax[1];
  bounds.maxZ = nodes[0].bmax[2];
}

void Blas::updateVerticesAndRefit(const std::vector<float>& flatCornerPositions) {
  if (flatCornerPositions.size() < triangles.size() * 9u) return;
  fs::parallelFor(triangles.size(), [&](size_t i) {
    auto& tri = triangles[i];
    const float* p = &flatCornerPositions[i * 9u];
    tri.v0[0] = p[0]; tri.v0[1] = p[1]; tri.v0[2] = p[2];
    tri.v1[0] = p[3]; tri.v1[1] = p[4]; tri.v1[2] = p[5];
    tri.v2[0] = p[6]; tri.v2[1] = p[7]; tri.v2[2] = p[8];
    // Recompute geometric normal if deformed.
    const float e1x = tri.v1[0] - tri.v0[0], e1y = tri.v1[1] - tri.v0[1], e1z = tri.v1[2] - tri.v0[2];
    const float e2x = tri.v2[0] - tri.v0[0], e2y = tri.v2[1] - tri.v0[1], e2z = tri.v2[2] - tri.v0[2];
    float nx = e1y * e2z - e1z * e2y;
    float ny = e1z * e2x - e1x * e2z;
    float nz = e1x * e2y - e1y * e2x;
    normalize3(nx, ny, nz);
    tri.n0[0] = tri.n1[0] = tri.n2[0] = nx;
    tri.n0[1] = tri.n1[1] = tri.n2[1] = ny;
    tri.n0[2] = tri.n1[2] = tri.n2[2] = nz;
  }, 512);
  refit();
}

std::array<float, 16> mat4Identity() {
  return {1, 0, 0, 0,
          0, 1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 1};
}

std::array<float, 16> mat4Translate(float x, float y, float z) {
  auto m = mat4Identity();
  m[12] = x;
  m[13] = y;
  m[14] = z;
  return m;
}

std::array<float, 16> mat4Scale(float sx, float sy, float sz) {
  return {sx, 0, 0, 0,
          0, sy, 0, 0,
          0, 0, sz, 0,
          0, 0, 0, 1};
}

std::array<float, 16> mat4RotateY(float r) {
  const float c = std::cos(r), s = std::sin(r);
  return { c, 0, -s, 0,
           0, 1,  0, 0,
           s, 0,  c, 0,
           0, 0,  0, 1};
}

std::array<float, 16> mat4RotateX(float r) {
  const float c = std::cos(r), s = std::sin(r);
  return {1,  0, 0, 0,
          0,  c, s, 0,
          0, -s, c, 0,
          0,  0, 0, 1};
}

std::array<float, 16> mat4RotateZ(float r) {
  const float c = std::cos(r), s = std::sin(r);
  return { c, s, 0, 0,
          -s, c, 0, 0,
           0, 0, 1, 0,
           0, 0, 0, 1};
}

std::array<float, 16> mat4Mul(const std::array<float, 16>& a, const std::array<float, 16>& b) {
  std::array<float, 16> out{};
  for (int col = 0; col < 4; ++col) {
    for (int row = 0; row < 4; ++row) {
      float sum = 0.0f;
      for (int k = 0; k < 4; ++k) {
        sum += a[k * 4 + row] * b[col * 4 + k];
      }
      out[col * 4 + row] = sum;
    }
  }
  return out;
}

std::array<float, 16> mat4Inverse(const std::array<float, 16>& m) {
  // General affine 4x4 inverse (handles arbitrary translation, rotation, non-uniform scale & shear).
  const float a00 = m[0], a01 = m[4], a02 = m[8];
  const float a10 = m[1], a11 = m[5], a12 = m[9];
  const float a20 = m[2], a21 = m[6], a22 = m[10];

  const float c00 = a11 * a22 - a12 * a21;
  const float c01 = -(a10 * a22 - a12 * a20);
  const float c02 = a10 * a21 - a11 * a20;

  const float c10 = -(a01 * a22 - a02 * a21);
  const float c11 = a00 * a22 - a02 * a20;
  const float c12 = -(a00 * a21 - a01 * a20);

  const float c20 = a01 * a12 - a02 * a11;
  const float c21 = -(a00 * a12 - a02 * a10);
  const float c22 = a00 * a11 - a01 * a10;

  const float det = a00 * c00 + a01 * c01 + a02 * c02;
  if (std::fabs(det) < 1e-12f) return mat4Identity();
  const float invDet = 1.0f / det;

  std::array<float, 16> inv{};
  inv[0] = c00 * invDet; inv[4] = c10 * invDet; inv[8]  = c20 * invDet;
  inv[1] = c01 * invDet; inv[5] = c11 * invDet; inv[9]  = c21 * invDet;
  inv[2] = c02 * invDet; inv[6] = c12 * invDet; inv[10] = c22 * invDet;
  inv[3] = 0.0f;         inv[7] = 0.0f;         inv[11] = 0.0f;
  inv[15] = 1.0f;

  const float tx = m[12], ty = m[13], tz = m[14];
  inv[12] = -(inv[0] * tx + inv[4] * ty + inv[8] * tz);
  inv[13] = -(inv[1] * tx + inv[5] * ty + inv[9] * tz);
  inv[14] = -(inv[2] * tx + inv[6] * ty + inv[10] * tz);
  return inv;
}

std::array<float, 3> transformPoint(const std::array<float, 16>& m, const std::array<float, 3>& p) {
  return {
      m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
      m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
      m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
  };
}

std::array<float, 3> transformNormal(const std::array<float, 16>& invM, const std::array<float, 3>& n) {
  // Normal transforms by transpose(inverse(M)).
  float x = invM[0] * n[0] + invM[1] * n[1] + invM[2] * n[2];
  float y = invM[4] * n[0] + invM[5] * n[1] + invM[6] * n[2];
  float z = invM[8] * n[0] + invM[9] * n[1] + invM[10] * n[2];
  normalize3(x, y, z);
  return {x, y, z};
}

PackedScene packTwoLevelScene(
    const std::vector<Blas>& blases, const std::vector<InstanceDesc>& instances,
    const std::vector<GpuMaterial>& materials) {
  PackedScene out;
  out.materials = materials;
  if (blases.empty() || instances.empty()) return out;

  // 1. Build GPU TLAS instances & world AABBs.
  std::vector<GpuTlasInstance> rawInstances;
  rawInstances.reserve(instances.size());
  std::vector<BuildPrim> tlasPrims;
  tlasPrims.reserve(instances.size());

  // Compute BLAS triangle offsets (node offsets will be shifted by tlasNodeCount once built).
  out.blasTriOffsets.resize(blases.size(), 0u);
  out.blasNodeOffsets.resize(blases.size(), 0u);
  uint32_t runningTri = 0u;
  for (size_t i = 0; i < blases.size(); ++i) {
    out.blasTriOffsets[i] = runningTri;
    runningTri += static_cast<uint32_t>(blases[i].triangles.size());
  }

  for (size_t i = 0; i < instances.size(); ++i) {
    const auto& desc = instances[i];
    if (desc.blasIndex >= blases.size() || blases[desc.blasIndex].nodes.empty()) continue;

    GpuTlasInstance inst{};
    std::copy(desc.model.begin(), desc.model.end(), inst.model);
    const auto inv = mat4Inverse(desc.model);
    std::copy(inv.begin(), inv.end(), inst.invModel);

    // Transform all 8 corners of BLAS local AABB to compute tight world AABB.
    const Aabb& lb = blases[desc.blasIndex].bounds;
    Aabb wb;
    for (int corner = 0; corner < 8; ++corner) {
      const std::array<float, 3> p{
          (corner & 1) ? lb.maxX : lb.minX,
          (corner & 2) ? lb.maxY : lb.minY,
          (corner & 4) ? lb.maxZ : lb.minZ,
      };
      const auto wp = transformPoint(desc.model, p);
      wb.expand(wp[0], wp[1], wp[2]);
    }
    inst.bmin[0] = wb.minX; inst.bmin[1] = wb.minY; inst.bmin[2] = wb.minZ; inst.bmin[3] = 0.0f;
    inst.bmax[0] = wb.maxX; inst.bmax[1] = wb.maxY; inst.bmax[2] = wb.maxZ; inst.bmax[3] = 0.0f;
    inst.blasNodeOffset = desc.blasIndex;  // Temporarily stores blasIndex until TLAS size is known.
    inst.blasTriOffset = out.blasTriOffsets[desc.blasIndex];
    inst.materialOverride = desc.materialOverride;
    inst.flags = desc.flags;

    BuildPrim bp{};
    bp.originalIdx = static_cast<uint32_t>(rawInstances.size());
    bp.bounds = wb;
    bp.centroid = wb.center();
    tlasPrims.push_back(bp);
    rawInstances.push_back(inst);
  }

  if (rawInstances.empty()) return out;

  // 2. Build TLAS BVH at the beginning of out.bvhNodes.
  out.bvhNodes.reserve(rawInstances.size() * 2u + 1024u);
  out.bvhNodes.emplace_back();
  buildBvhRecursive(0u, 0u, static_cast<uint32_t>(tlasPrims.size()), tlasPrims, out.bvhNodes);
  out.tlasNodeCount = static_cast<uint32_t>(out.bvhNodes.size());

  // 3. Append every BLAS's nodes (with internal child indices offset) and triangles.
  uint32_t runningNode = out.tlasNodeCount;
  for (size_t i = 0; i < blases.size(); ++i) {
    out.blasNodeOffsets[i] = runningNode;
    const uint32_t baseNode = runningNode;
    const uint32_t baseTri = out.blasTriOffsets[i];
    for (GpuBvhNode n : blases[i].nodes) {
      if (n.count == 0u) {
        n.leftOrFirst += baseNode;
      } else {
        n.leftOrFirst += baseTri;
      }
      out.bvhNodes.push_back(n);
    }
    runningNode += static_cast<uint32_t>(blases[i].nodes.size());
    out.triangles.insert(out.triangles.end(), blases[i].triangles.begin(), blases[i].triangles.end());
  }

  // 4. Reorder instances to match TLAS leaves and resolve blasNodeOffset.
  out.instances.resize(tlasPrims.size());
  for (size_t i = 0; i < tlasPrims.size(); ++i) {
    GpuTlasInstance inst = rawInstances[tlasPrims[i].originalIdx];
    const uint32_t blasIdx = inst.blasNodeOffset;
    inst.blasNodeOffset = out.blasNodeOffsets[blasIdx];
    out.instances[i] = inst;
  }

  return out;
}

void generateBarycentricSurfels(PackedScene& scene, uint32_t targetCount, uint32_t seed) {
  scene.surfels.clear();
  if (scene.instances.empty() || scene.triangles.empty() || targetCount == 0u) return;

  struct TriRef {
    uint32_t instId;
    uint32_t globalTriId;
    uint32_t matId;
    float cdf;
  };
  std::vector<TriRef> candidates;
  double totalArea = 0.0;

  for (uint32_t instIdx = 0; instIdx < scene.instances.size(); ++instIdx) {
    const auto& inst = scene.instances[instIdx];
    // Skip transparent dielectric glass surfaces for diffuse surfel placement.
    if (inst.flags & 2u) continue;

    // Determine triangle count belonging to this BLAS from the next BLAS offset.
    uint32_t triStart = inst.blasTriOffset;
    uint32_t triEnd = static_cast<uint32_t>(scene.triangles.size());
    for (uint32_t off : scene.blasTriOffsets) {
      if (off > triStart && off < triEnd) triEnd = off;
    }

    std::array<float, 16> model{};
    std::copy(inst.model, inst.model + 16, model.begin());

    for (uint32_t ti = triStart; ti < triEnd; ++ti) {
      const auto& tri = scene.triangles[ti];
      const uint32_t matId = (inst.materialOverride != kNoOverride) ? inst.materialOverride : tri.materialId;
      if (matId < scene.materials.size()) {
        const auto mtype = static_cast<uint32_t>(scene.materials[matId].absorption[3] + 0.5f);
        if (mtype == static_cast<uint32_t>(MaterialType::DielectricGlass)) continue;
      }
      const auto p0 = transformPoint(model, {tri.v0[0], tri.v0[1], tri.v0[2]});
      const auto p1 = transformPoint(model, {tri.v1[0], tri.v1[1], tri.v1[2]});
      const auto p2 = transformPoint(model, {tri.v2[0], tri.v2[1], tri.v2[2]});
      const float area = triangleArea(p0, p1, p2);
      if (area < 1e-8f) continue;
      totalArea += static_cast<double>(area);
      candidates.push_back(TriRef{instIdx, ti, matId, static_cast<float>(totalArea)});
    }
  }

  if (candidates.empty() || totalArea <= 1e-9) return;

  // Approximate surfel radius from total surface area and surfel count.
  const float avgAreaPerSurfel = static_cast<float>(totalArea / static_cast<double>(targetCount));
  const float baseRadius = std::clamp(std::sqrt(avgAreaPerSurfel / 3.14159265f) * 2.2f, 0.025f, 0.35f);

  uint32_t rng = seed ? seed : 1337u;
  scene.surfels.reserve(targetCount);
  for (uint32_t s = 0; s < targetCount; ++s) {
    // Stratified area sampling across the CDF for low-discrepancy uniform coverage.
    const float uSample = (static_cast<float>(s) + rand01(rng)) / static_cast<float>(targetCount);
    const float targetArea = uSample * static_cast<float>(totalArea);
    auto it = std::lower_bound(candidates.begin(), candidates.end(), targetArea,
                               [](const TriRef& r, float val) { return r.cdf < val; });
    if (it == candidates.end()) --it;

    // Uniform barycentric coordinates on the triangle.
    const float r1 = std::sqrt(rand01(rng));
    const float r2 = rand01(rng);
    const float b0 = 1.0f - r1;
    const float b1 = r1 * (1.0f - r2);
    const float b2 = r1 * r2;

    GpuSurfel sf{};
    sf.pos[3] = baseRadius;
    sf.normal[3] = 0.0f;
    sf.irradiance[0] = sf.irradiance[1] = sf.irradiance[2] = 0.0f;
    sf.irradiance[3] = 1.0f;
    sf.bary[0] = b1;  // weight for v1
    sf.bary[1] = b2;  // weight for v2
    sf.bary[2] = b0;  // weight for v0
    sf.bary[3] = avgAreaPerSurfel;
    sf.instanceId = it->instId;
    sf.triId = it->globalTriId;
    sf.materialId = it->matId;
    scene.surfels.push_back(sf);
  }

  syncBarycentricSurfels(scene);
}

void syncBarycentricSurfels(PackedScene& scene) {
  if (scene.surfels.empty()) return;
  fs::parallelFor(scene.surfels.size(), [&](size_t i) {
    auto& sf = scene.surfels[i];
    if (sf.instanceId >= scene.instances.size() || sf.triId >= scene.triangles.size()) return;
    const auto& inst = scene.instances[sf.instanceId];
    const auto& tri = scene.triangles[sf.triId];
    const float u = sf.bary[0];
    const float v = sf.bary[1];
    const float w = sf.bary[2];

    const std::array<float, 3> localPos{
        tri.v0[0] * w + tri.v1[0] * u + tri.v2[0] * v,
        tri.v0[1] * w + tri.v1[1] * u + tri.v2[1] * v,
        tri.v0[2] * w + tri.v1[2] * u + tri.v2[2] * v,
    };
    const std::array<float, 3> localNorm{
        tri.n0[0] * w + tri.n1[0] * u + tri.n2[0] * v,
        tri.n0[1] * w + tri.n1[1] * u + tri.n2[1] * v,
        tri.n0[2] * w + tri.n1[2] * u + tri.n2[2] * v,
    };

    std::array<float, 16> model{}, invModel{};
    std::copy(inst.model, inst.model + 16, model.begin());
    std::copy(inst.invModel, inst.invModel + 16, invModel.begin());

    const auto wp = transformPoint(model, localPos);
    const auto wn = transformNormal(invModel, localNorm);
    sf.pos[0] = wp[0]; sf.pos[1] = wp[1]; sf.pos[2] = wp[2];
    sf.normal[0] = wn[0]; sf.normal[1] = wn[1]; sf.normal[2] = wn[2];
  }, 256);
}

RayHit traceRayCpu(
    const PackedScene& scene, const std::array<float, 3>& origin, const std::array<float, 3>& dir,
    float tMin, float tMax) {
  RayHit best;
  best.t = tMax;
  if (scene.bvhNodes.empty() || scene.instances.empty()) return best;

  auto safeInv = [](float v) { return (std::fabs(v) > 1e-10f) ? (1.0f / v) : 1e10f; };
  const std::array<float, 3> invD{safeInv(dir[0]), safeInv(dir[1]), safeInv(dir[2])};

  uint32_t tlasStack[64];
  int tlasSp = 0;
  tlasStack[tlasSp++] = 0u;

  while (tlasSp > 0) {
    const uint32_t nodeIdx = tlasStack[--tlasSp];
    const auto& node = scene.bvhNodes[nodeIdx];
    float tBox = 0.0f;
    if (!intersectAabb(node.bmin, node.bmax, origin, invD, tMin, best.t, tBox)) continue;

    if (node.count > 0u) {
      for (uint32_t k = 0; k < node.count; ++k) {
        const uint32_t instIdx = node.leftOrFirst + k;
        const auto& inst = scene.instances[instIdx];
        std::array<float, 16> invM{};
        std::copy(inst.invModel, inst.invModel + 16, invM.begin());

        // Transform ray to BLAS local space (preserve parameter t by NOT normalizing localDir).
        const std::array<float, 3> lo = transformPoint(invM, origin);
        const std::array<float, 3> ld{
            invM[0] * dir[0] + invM[4] * dir[1] + invM[8] * dir[2],
            invM[1] * dir[0] + invM[5] * dir[1] + invM[9] * dir[2],
            invM[2] * dir[0] + invM[6] * dir[1] + invM[10] * dir[2],
        };
        const std::array<float, 3> lInvD{safeInv(ld[0]), safeInv(ld[1]), safeInv(ld[2])};

        uint32_t blasStack[64];
        int blasSp = 0;
        blasStack[blasSp++] = inst.blasNodeOffset;
        while (blasSp > 0) {
          const uint32_t bIdx = blasStack[--blasSp];
          const auto& bNode = scene.bvhNodes[bIdx];
          float tb = 0.0f;
          if (!intersectAabb(bNode.bmin, bNode.bmax, lo, lInvD, tMin, best.t, tb)) continue;
          if (bNode.count > 0u) {
            for (uint32_t ti = 0; ti < bNode.count; ++ti) {
              const uint32_t gTri = bNode.leftOrFirst + ti;
              float th = 0.0f, u = 0.0f, v = 0.0f;
              if (intersectTriMollerTrumbore(scene.triangles[gTri], lo, ld, tMin, best.t, th, u, v)) {
                best.hit = true;
                best.t = th;
                best.instanceIdx = instIdx;
                best.globalTriIdx = gTri;
                best.u = u;
                best.v = v;
              }
            }
          } else {
            blasStack[blasSp++] = bNode.leftOrFirst;
            blasStack[blasSp++] = bNode.leftOrFirst + 1u;
          }
        }
      }
    } else {
      tlasStack[tlasSp++] = node.leftOrFirst;
      tlasStack[tlasSp++] = node.leftOrFirst + 1u;
    }
  }

  if (best.hit) {
    best.pos = {origin[0] + dir[0] * best.t, origin[1] + dir[1] * best.t, origin[2] + dir[2] * best.t};
    const auto& tri = scene.triangles[best.globalTriIdx];
    const auto& inst = scene.instances[best.instanceIdx];
    const float w = 1.0f - best.u - best.v;
    const std::array<float, 3> ln{
        tri.n0[0] * w + tri.n1[0] * best.u + tri.n2[0] * best.v,
        tri.n0[1] * w + tri.n1[1] * best.u + tri.n2[1] * best.v,
        tri.n0[2] * w + tri.n1[2] * best.u + tri.n2[2] * best.v,
    };
    std::array<float, 16> invM{};
    std::copy(inst.invModel, inst.invModel + 16, invM.begin());
    best.normal = transformNormal(invM, ln);
  }
  return best;
}

}  // namespace fs::gi
