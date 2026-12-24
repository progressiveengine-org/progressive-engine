// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file bvh3d.cpp
 * @brief Clean-room 3D binned-SAH BVH (`pe_spatial`) for Progressive Engine.
 */

#include "spatial/bvh3d.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <utility>
#include <vector>

#include "engine/engine.h"
#include "engine/gltf.h"

namespace fs::spatial {

namespace {

inline constexpr std::uint32_t kLeafThreshold = 4;
inline constexpr int kSahBinCount = 12;
inline constexpr std::size_t kForceMedianDepth = 31;
inline constexpr std::size_t kTraversalStackSize = 64;

[[nodiscard]] inline Box3 triangleBounds(const Triangle& tri) {
  Box3 box;
  box.makeEmpty();
  box.expandByPoint(tri.v0);
  box.expandByPoint(tri.v1);
  box.expandByPoint(tri.v2);
  return box;
}

[[nodiscard]] inline Vector3 triangleCentroid(const Triangle& tri) {
  return (tri.v0 + tri.v1 + tri.v2) * (1.0 / 3.0);
}

[[nodiscard]] inline bool triangleDegenerate(const Vector3& v0,
                                             const Vector3& v1,
                                             const Vector3& v2) {
  const Vector3 e1 = v1 - v0;
  const Vector3 e2 = v2 - v0;
  const Vector3 c = e1.clone().cross(e2);
  return c.lengthSq() <= 1e-24;
}

[[nodiscard]] inline Vector3 faceNormal(const Vector3& v0,
                                        const Vector3& v1,
                                        const Vector3& v2) {
  const Vector3 e1 = v1 - v0;
  const Vector3 e2 = v2 - v0;
  const Vector3 n = e1.clone().cross(e2);
  const double len = n.length();
  if (len > 1e-12) {
    return n * (1.0 / len);
  }
  return Vector3{0.0, 1.0, 0.0};
}

[[nodiscard]] inline double boxSurfaceArea(const Box3& box) {
  if (box.isEmpty()) {
    return 0.0;
  }
  const double dx = std::max(0.0, box.max.x - box.min.x);
  const double dy = std::max(0.0, box.max.y - box.min.y);
  const double dz = std::max(0.0, box.max.z - box.min.z);
  return 2.0 * (dx * dy + dy * dz + dz * dx);
}

[[nodiscard]] inline double vecComponent(const Vector3& v, int axis) noexcept {
  if (axis == 0) return v.x;
  if (axis == 1) return v.y;
  return v.z;
}

[[nodiscard]] inline double boxMinComponent(const Box3& box, int axis) noexcept {
  if (axis == 0) return box.min.x;
  if (axis == 1) return box.min.y;
  return box.min.z;
}

[[nodiscard]] inline double boxMaxComponent(const Box3& box, int axis) noexcept {
  if (axis == 0) return box.max.x;
  if (axis == 1) return box.max.y;
  return box.max.z;
}

[[nodiscard]] inline bool intersectRayAabb(const Box3& box,
                                           const Vector3& origin,
                                           const Vector3& dir,
                                           double tMin,
                                           double tMax,
                                           double& outTNear) noexcept {
  double tmin = tMin;
  double tmax = tMax;
  const double o[3] = {origin.x, origin.y, origin.z};
  const double d[3] = {dir.x, dir.y, dir.z};
  const double bmin[3] = {box.min.x, box.min.y, box.min.z};
  const double bmax[3] = {box.max.x, box.max.y, box.max.z};

  for (int axis = 0; axis < 3; ++axis) {
    const double da = d[axis];
    const double oa = o[axis];
    if (da == 0.0) {
      if (oa < bmin[axis] || oa > bmax[axis]) {
        return false;
      }
    } else {
      const double invD = 1.0 / da;
      double t1 = (bmin[axis] - oa) * invD;
      double t2 = (bmax[axis] - oa) * invD;
      if (t1 > t2) {
        std::swap(t1, t2);
      }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) {
        return false;
      }
    }
  }
  outTNear = tmin;
  return true;
}

[[nodiscard]] inline bool intersectRayAabbExpanded(const Box3& box,
                                                   double radius,
                                                   const Vector3& origin,
                                                   const Vector3& delta,
                                                   double tMin,
                                                   double tMax,
                                                   double& outTNear) noexcept {
  double tmin = tMin;
  double tmax = tMax;
  const double o[3] = {origin.x, origin.y, origin.z};
  const double d[3] = {delta.x, delta.y, delta.z};
  const double bmin[3] = {box.min.x - radius, box.min.y - radius, box.min.z - radius};
  const double bmax[3] = {box.max.x + radius, box.max.y + radius, box.max.z + radius};

  for (int axis = 0; axis < 3; ++axis) {
    const double da = d[axis];
    const double oa = o[axis];
    if (da == 0.0) {
      if (oa < bmin[axis] || oa > bmax[axis]) {
        return false;
      }
    } else {
      const double invD = 1.0 / da;
      double t1 = (bmin[axis] - oa) * invD;
      double t2 = (bmax[axis] - oa) * invD;
      if (t1 > t2) {
        std::swap(t1, t2);
      }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) {
        return false;
      }
    }
  }
  outTNear = tmin;
  return true;
}

struct TriRayResult {
  bool hit = false;
  double t = 0.0;
  Vector3 normal{0.0, 1.0, 0.0};
  bool frontFace = true;
};

[[nodiscard]] inline TriRayResult intersectRayTriangle(const Triangle& tri,
                                                       const Vector3& origin,
                                                       const Vector3& dir,
                                                       double tMin,
                                                       double tMax,
                                                       bool backfaceCull) noexcept {
  TriRayResult res{};
  const Vector3 e1 = tri.v1 - tri.v0;
  const Vector3 e2 = tri.v2 - tri.v0;
  const Vector3 pvec = dir.clone().cross(e2);
  const double det = e1.dot(pvec);
  if (std::abs(det) <= 1e-12) {
    return res;
  }
  const bool front = det > 0.0;
  if (backfaceCull && !front) {
    return res;
  }
  const double invDet = 1.0 / det;
  const Vector3 tvec = origin - tri.v0;
  const double u = tvec.dot(pvec) * invDet;
  if (u < -1e-9 || u > 1.0 + 1e-9) {
    return res;
  }
  const Vector3 qvec = tvec.clone().cross(e1);
  const double v = dir.dot(qvec) * invDet;
  if (v < -1e-9 || u + v > 1.0 + 1e-9) {
    return res;
  }
  const double t = e2.dot(qvec) * invDet;
  if (t < tMin || t > tMax) {
    return res;
  }
  res.hit = true;
  res.t = t;
  res.normal = faceNormal(tri.v0, tri.v1, tri.v2);
  res.frontFace = front;
  return res;
}

[[nodiscard]] inline Vector3 closestPointOnSegment(const Vector3& p,
                                                   const Vector3& a,
                                                   const Vector3& b) {
  const Vector3 ab = b - a;
  const double lenSq = ab.lengthSq();
  if (lenSq <= 1e-24) {
    return a;
  }
  const double t = std::clamp((p - a).dot(ab) / lenSq, 0.0, 1.0);
  return a + ab * t;
}

[[nodiscard]] inline Vector3 closestPointOnTriangle(const Vector3& p,
                                                    const Vector3& a,
                                                    const Vector3& b,
                                                    const Vector3& c) {
  const Vector3 ab = b - a;
  const Vector3 ac = c - a;
  const Vector3 n = ab.clone().cross(ac);
  if (n.lengthSq() <= 1e-24) {
    const Vector3 pAb = closestPointOnSegment(p, a, b);
    const Vector3 pBc = closestPointOnSegment(p, b, c);
    const Vector3 pCa = closestPointOnSegment(p, c, a);
    const double dAb = (p - pAb).lengthSq();
    const double dBc = (p - pBc).lengthSq();
    const double dCa = (p - pCa).lengthSq();
    if (dAb <= dBc && dAb <= dCa) return pAb;
    if (dBc <= dCa) return pBc;
    return pCa;
  }

  const Vector3 ap = p - a;
  const double d1 = ab.dot(ap);
  const double d2 = ac.dot(ap);
  if (d1 <= 0.0 && d2 <= 0.0) {
    return a;
  }

  const Vector3 bp = p - b;
  const double d3 = ab.dot(bp);
  const double d4 = ac.dot(bp);
  if (d3 >= 0.0 && d4 <= d3) {
    return b;
  }

  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
    const double denom = d1 - d3;
    if (std::abs(denom) <= 1e-24) return a;
    const double v = d1 / denom;
    return a + ab * v;
  }

  const Vector3 cp = p - c;
  const double d5 = ab.dot(cp);
  const double d6 = ac.dot(cp);
  if (d6 >= 0.0 && d5 <= d6) {
    return c;
  }

  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
    const double denom = d2 - d6;
    if (std::abs(denom) <= 1e-24) return a;
    const double w = d2 / denom;
    return a + ac * w;
  }

  const double va = d3 * d6 - d5 * d4;
  if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
    const double denom = (d4 - d3) + (d5 - d6);
    if (std::abs(denom) <= 1e-24) return b;
    const double w = (d4 - d3) / denom;
    return b + (c - b) * w;
  }

  const double total = va + vb + vc;
  if (std::abs(total) <= 1e-24) {
    return a;
  }
  const double invTotal = 1.0 / total;
  const double v = vb * invTotal;
  const double w = vc * invTotal;
  return a + ab * v + ac * w;
}

struct TriSphereSweepResult {
  bool hit = false;
  double t = 1.0;
  Vector3 point{};
  Vector3 normal{0.0, 1.0, 0.0};
};

[[nodiscard]] inline TriSphereSweepResult sweepSphereAgainstTriangle(
    const Triangle& tri,
    const Vector3& origin,
    const Vector3& delta,
    double radius,
    double tMax) noexcept {
  TriSphereSweepResult result{};
  const double safeR = std::max(radius, 0.0);
  const double rSq = safeR * safeR;
  const double rTol = 1e-7 * std::max(1.0, safeR);

  const Vector3 e1 = tri.v1 - tri.v0;
  const Vector3 e2 = tri.v2 - tri.v0;
  const Vector3 nRaw = e1.clone().cross(e2);
  const double nLen = nRaw.length();
  Vector3 triN{0.0, 1.0, 0.0};
  if (nLen > 1e-12) {
    triN = nRaw * (1.0 / nLen);
  } else {
    const Vector3 rel = origin - tri.v0;
    const double relLen = rel.length();
    if (relLen > 1e-12) {
      triN = rel * (1.0 / relLen);
    }
  }

  const Vector3 c0 = closestPointOnTriangle(origin, tri.v0, tri.v1, tri.v2);
  const Vector3 diff0 = origin - c0;
  const double dist0 = diff0.length();

  if (dist0 < safeR - rTol) {
    result.hit = true;
    result.t = 0.0;
    result.point = c0;
    result.normal = (dist0 > 1e-12) ? (diff0 * (1.0 / dist0)) : triN;
    return result;
  }

  const double deltaLenSq = delta.lengthSq();
  const double deltaLen = std::sqrt(deltaLenSq);

  if (dist0 <= safeR + rTol) {
    const Vector3 n0 = (dist0 > 1e-12) ? (diff0 * (1.0 / dist0)) : triN;
    if (delta.dot(n0) < -1e-9 * std::max(1.0, deltaLen)) {
      result.hit = true;
      result.t = 0.0;
      result.point = c0;
      result.normal = n0;
      return result;
    }
  }

  if (deltaLenSq <= 1e-24) {
    return result;
  }

  bool found = false;
  double bestT = tMax;
  Vector3 bestPoint{};
  Vector3 bestNormal = triN;

  const auto consider = [&](double t, const Vector3& point, const Vector3& normal) {
    if (t < -1e-9 || t > bestT + 1e-9) {
      return;
    }
    const double tc = std::clamp(t, 0.0, bestT);
    const double approach = delta.dot(normal);
    if (tc > 1e-12) {
      if (approach > 1e-8 * deltaLen) {
        return;
      }
    } else {
      if (approach >= 0.0) {
        return;
      }
    }
    if (!found || tc < bestT - 1e-12) {
      found = true;
      bestT = tc;
      bestPoint = point;
      bestNormal = normal;
    }
  };

  const double d0Plane = triN.dot(tri.v0);
  const double triScale = 1.0 + e1.lengthSq() + e2.lengthSq();
  const double faceErrTol = 1e-9 * triScale;

  const double planeDenom = triN.dot(delta);
  if (std::abs(planeDenom) > 1e-12) {
    const double sides[2] = {1.0, -1.0};
    for (double side : sides) {
      const double t = (d0Plane + side * safeR - triN.dot(origin)) / planeDenom;
      if (t < -1e-9 || t > bestT + 1e-9) {
        continue;
      }
      const double tc = std::clamp(t, 0.0, bestT);
      const Vector3 center = origin + delta * tc;
      const double signedDist = triN.dot(center) - d0Plane;
      const Vector3 proj = center - triN * signedDist;
      const Vector3 cp = closestPointOnTriangle(proj, tri.v0, tri.v1, tri.v2);
      if ((proj - cp).lengthSq() <= faceErrTol) {
        const Vector3 contactNormal = (signedDist >= 0.0) ? triN : (triN * -1.0);
        consider(t, proj, contactNormal);
      }
    }
  }

  const std::array<std::pair<Vector3, Vector3>, 3> edges = {{
      {tri.v0, tri.v1},
      {tri.v1, tri.v2},
      {tri.v2, tri.v0},
  }};
  const double distTol = 1e-4 * std::max(1.0, safeR);

  for (const auto& edgePair : edges) {
    const Vector3& edgeA = edgePair.first;
    const Vector3& edgeB = edgePair.second;
    const Vector3 edge = edgeB - edgeA;
    const double lenSq = edge.lengthSq();
    if (lenSq <= 1e-24) {
      continue;
    }
    const Vector3 eHat = edge * (1.0 / std::sqrt(lenSq));
    const Vector3 originRel = origin - edgeA;
    const Vector3 v0 = originRel - eHat * originRel.dot(eHat);
    const Vector3 vd = delta - eHat * delta.dot(eHat);
    const double a = vd.lengthSq();
    if (a <= 1e-24) {
      continue;
    }
    const double b = 2.0 * v0.dot(vd);
    const double c = v0.lengthSq() - rSq;
    const double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) {
      continue;
    }
    const double sqrtDisc = std::sqrt(disc);
    const double inv2a = 0.5 / a;
    const std::array<double, 2> roots = {
        (-b - sqrtDisc) * inv2a,
        (-b + sqrtDisc) * inv2a,
    };
    for (double t : roots) {
      if (t < -1e-9 || t > bestT + 1e-9) {
        continue;
      }
      const double tc = std::clamp(t, 0.0, bestT);
      const Vector3 center = origin + delta * tc;
      const double s = (center - edgeA).dot(edge) / lenSq;
      if (s < 0.0 || s > 1.0) {
        continue;
      }
      const Vector3 cEdge = edgeA + edge * s;
      const Vector3 diff = center - cEdge;
      const double dLen = diff.length();
      if (dLen <= 1e-12) {
        continue;
      }
      const Vector3 contactNormal = diff * (1.0 / dLen);
      const Vector3 cpTri = closestPointOnTriangle(center, tri.v0, tri.v1, tri.v2);
      if ((center - cpTri).length() <= safeR + distTol) {
        consider(t, cpTri, contactNormal);
      }
    }
  }

  const std::array<Vector3, 3> vertices = {tri.v0, tri.v1, tri.v2};
  const double inv2a = 0.5 / deltaLenSq;
  for (const Vector3& vert : vertices) {
    const Vector3 originRel = origin - vert;
    const double b = 2.0 * originRel.dot(delta);
    const double c = originRel.lengthSq() - rSq;
    const double disc = b * b - 4.0 * deltaLenSq * c;
    if (disc < 0.0) {
      continue;
    }
    const double sqrtDisc = std::sqrt(disc);
    const std::array<double, 2> roots = {
        (-b - sqrtDisc) * inv2a,
        (-b + sqrtDisc) * inv2a,
    };
    for (double t : roots) {
      if (t < -1e-9 || t > bestT + 1e-9) {
        continue;
      }
      const double tc = std::clamp(t, 0.0, bestT);
      const Vector3 center = origin + delta * tc;
      const Vector3 diff = center - vert;
      const double dLen = diff.length();
      if (dLen <= 1e-12) {
        continue;
      }
      const Vector3 contactNormal = diff * (1.0 / dLen);
      const Vector3 cpTri = closestPointOnTriangle(center, tri.v0, tri.v1, tri.v2);
      if ((center - cpTri).length() <= safeR + distTol) {
        consider(t, cpTri, contactNormal);
      }
    }
  }

  if (!found) {
    return result;
  }

  const Vector3 finalCenter = origin + delta * bestT;
  const Vector3 finalCp = closestPointOnTriangle(finalCenter, tri.v0, tri.v1, tri.v2);
  const Vector3 finalDiff = finalCenter - finalCp;
  const double finalDist = finalDiff.length();
  result.hit = true;
  result.t = bestT;
  result.point = finalCp;
  result.normal = (finalDist > 1e-12) ? (finalDiff * (1.0 / finalDist)) : bestNormal;
  return result;
}

[[nodiscard]] inline bool isCloserCandidate(double t,
                                            std::uint32_t triIndex,
                                            double bestT,
                                            std::uint32_t bestTri,
                                            bool hasBest) noexcept {
  if (!hasBest) {
    return true;
  }
  if (t < bestT - 1e-12) {
    return true;
  }
  if (std::abs(t - bestT) <= 1e-12 && triIndex < bestTri) {
    return true;
  }
  return false;
}

inline void appendTriangleWithMeta(std::vector<Triangle>& out,
                                   const Vector3& v0,
                                   const Vector3& v1,
                                   const Vector3& v2,
                                   std::uint64_t objectId,
                                   std::uint32_t layerMask,
                                   std::uint16_t materialTag,
                                   double thicknessHint) {
  Triangle tri;
  tri.v0 = v0;
  tri.v1 = v1;
  tri.v2 = v2;
  tri.objectId = objectId;
  tri.layerMask = layerMask;
  tri.materialTag = materialTag;
  tri.thicknessHint = thicknessHint;
  out.push_back(tri);
}

inline void appendQuad(std::vector<Triangle>& out,
                       const Vector3& a,
                       const Vector3& b,
                       const Vector3& c,
                       const Vector3& d,
                       std::uint64_t objectId,
                       std::uint32_t layerMask,
                       std::uint16_t materialTag,
                       double thicknessHint) {
  appendTriangleWithMeta(out, a, b, c, objectId, layerMask, materialTag, thicknessHint);
  appendTriangleWithMeta(out, a, c, d, objectId, layerMask, materialTag, thicknessHint);
}

[[nodiscard]] inline Vector3 readBufferPosition(const BufferAttribute& attr,
                                                std::size_t vertexIndex,
                                                const Vector3& offset) noexcept {
  const std::size_t stride = attr.itemSize > 0 ? static_cast<std::size_t>(attr.itemSize) : 3u;
  const std::size_t base = vertexIndex * stride;
  if (attr.type == AttrType::F32 && stride == 3u && base + 2 < attr.f32.size()) {
    return Vector3{
        static_cast<double>(attr.f32[base + 0]) + offset.x,
        static_cast<double>(attr.f32[base + 1]) + offset.y,
        static_cast<double>(attr.f32[base + 2]) + offset.z,
    };
  }
  return Vector3{
      attr.getX(vertexIndex) + offset.x,
      attr.getY(vertexIndex) + offset.y,
      attr.getZ(vertexIndex) + offset.z,
  };
}

[[nodiscard]] inline std::uint32_t readBufferIndex(const BufferAttribute& idxAttr,
                                                   std::size_t indexPos) noexcept {
  if (idxAttr.type == AttrType::U16 && idxAttr.itemSize == 1 && indexPos < idxAttr.u16.size()) {
    return static_cast<std::uint32_t>(idxAttr.u16[indexPos]);
  }
  if (idxAttr.type == AttrType::U32 && idxAttr.itemSize == 1 && indexPos < idxAttr.u32.size()) {
    return idxAttr.u32[indexPos];
  }
  if (idxAttr.type == AttrType::U8 && idxAttr.itemSize == 1 && indexPos < idxAttr.u8.size()) {
    return static_cast<std::uint32_t>(idxAttr.u8[indexPos]);
  }
  return static_cast<std::uint32_t>(idxAttr.at(indexPos));
}

}  // namespace

void Bvh3D::clear() noexcept {
  triangles_.clear();
  triIndices_.clear();
  nodes_.clear();
  stats_ = BvhStats{};
}

void Bvh3D::build(std::vector<Triangle> triangles) {
  triangles_ = std::move(triangles);
  triIndices_.clear();
  nodes_.clear();
  stats_ = BvhStats{};

  const std::size_t count = triangles_.size();
  stats_.triangleCount = count;
  if (count == 0u) {
    return;
  }

  triIndices_.resize(count);
  std::iota(triIndices_.begin(), triIndices_.end(), 0u);
  nodes_.reserve(count * 2u);
  buildRecursive(0u, static_cast<std::uint32_t>(count), 0u);
  stats_.nodeCount = nodes_.size();
}

Box3 Bvh3D::worldBounds() const noexcept {
  if (nodes_.empty()) {
    return Box3{};
  }
  return nodes_[0].bounds;
}

std::uint32_t Bvh3D::buildRecursive(std::uint32_t first,
                                    std::uint32_t count,
                                    std::size_t depth) {
  const std::uint32_t nodeIndex = static_cast<std::uint32_t>(nodes_.size());
  nodes_.emplace_back();
  stats_.maxDepth = std::max(stats_.maxDepth, depth);

  Box3 bounds;
  bounds.makeEmpty();
  Box3 centroidBounds;
  centroidBounds.makeEmpty();
  for (std::uint32_t i = 0; i < count; ++i) {
    const Triangle& tri = triangles_[triIndices_[first + i]];
    bounds.expandByPoint(tri.v0);
    bounds.expandByPoint(tri.v1);
    bounds.expandByPoint(tri.v2);
    centroidBounds.expandByPoint(triangleCentroid(tri));
  }

  if (count <= kLeafThreshold) {
    std::uint32_t layerUnion = Layer::kNone;
    for (std::uint32_t i = 0; i < count; ++i) {
      layerUnion |= triangles_[triIndices_[first + i]].layerMask;
    }
    Node& node = nodes_[nodeIndex];
    node.bounds = bounds;
    node.leftOrFirst = first;
    node.count = count;
    node.layerUnion = layerUnion;
    ++stats_.leafCount;
    return nodeIndex;
  }

  const double cExtentX = centroidBounds.max.x - centroidBounds.min.x;
  const double cExtentY = centroidBounds.max.y - centroidBounds.min.y;
  const double cExtentZ = centroidBounds.max.z - centroidBounds.min.z;
  int splitAxis = 0;
  double axisExtent = cExtentX;
  if (cExtentY > cExtentX && cExtentY >= cExtentZ) {
    splitAxis = 1;
    axisExtent = cExtentY;
  } else if (cExtentZ > cExtentX && cExtentZ > cExtentY) {
    splitAxis = 2;
    axisExtent = cExtentZ;
  }

  std::uint32_t mid = first + count / 2u;
  bool useMedian = (depth >= kForceMedianDepth) || (axisExtent <= 1e-12);

  if (!useMedian) {
    const double cMin = boxMinComponent(centroidBounds, splitAxis);
    const double scale = static_cast<double>(kSahBinCount) / axisExtent;

    std::array<Box3, kSahBinCount> binBounds{};
    for (Box3& b : binBounds) {
      b.makeEmpty();
    }
    std::array<std::uint32_t, kSahBinCount> binCounts{};

    for (std::uint32_t i = 0; i < count; ++i) {
      const Triangle& tri = triangles_[triIndices_[first + i]];
      const Vector3 centroid = triangleCentroid(tri);
      const int bin = std::clamp(
          static_cast<int>((vecComponent(centroid, splitAxis) - cMin) * scale),
          0, kSahBinCount - 1);
      binCounts[bin] += 1u;
      binBounds[bin].expandByPoint(tri.v0);
      binBounds[bin].expandByPoint(tri.v1);
      binBounds[bin].expandByPoint(tri.v2);
    }

    std::array<double, kSahBinCount - 1> leftAreas{};
    std::array<std::uint32_t, kSahBinCount - 1> leftCounts{};
    Box3 accumLeft;
    accumLeft.makeEmpty();
    std::uint32_t accumCount = 0u;
    for (int b = 0; b < kSahBinCount - 1; ++b) {
      if (binCounts[b] > 0u) {
        accumLeft.expandByPoint(binBounds[b].min);
        accumLeft.expandByPoint(binBounds[b].max);
        accumCount += binCounts[b];
      }
      leftAreas[b] = boxSurfaceArea(accumLeft);
      leftCounts[b] = accumCount;
    }

    int bestBin = -1;
    double bestCost = std::numeric_limits<double>::infinity();
    Box3 accumRight;
    accumRight.makeEmpty();
    std::uint32_t rightCount = 0u;
    for (int b = kSahBinCount - 1; b >= 1; --b) {
      if (binCounts[b] > 0u) {
        accumRight.expandByPoint(binBounds[b].min);
        accumRight.expandByPoint(binBounds[b].max);
        rightCount += binCounts[b];
      }
      const int splitB = b - 1;
      const std::uint32_t lc = leftCounts[splitB];
      const std::uint32_t rc = count - lc;
      if (lc == 0u || rc == 0u) {
        continue;
      }
      const double cost = static_cast<double>(lc) * leftAreas[splitB] +
                          static_cast<double>(rc) * boxSurfaceArea(accumRight);
      if (cost < bestCost) {
        bestCost = cost;
        bestBin = splitB;
      }
    }

    if (bestBin >= 0) {
      const double splitPos =
          cMin + (static_cast<double>(bestBin + 1) / static_cast<double>(kSahBinCount)) * axisExtent;
      const auto beginIt = triIndices_.begin() + first;
      const auto endIt = beginIt + count;
      const auto midIt = std::partition(
          beginIt, endIt, [&](std::uint32_t triIdx) {
            return vecComponent(triangleCentroid(triangles_[triIdx]), splitAxis) < splitPos;
          });
      const auto leftCount = static_cast<std::uint32_t>(midIt - beginIt);
      if (leftCount > 0u && leftCount < count) {
        mid = first + leftCount;
      } else {
        useMedian = true;
      }
    } else {
      useMedian = true;
    }
  }

  if (useMedian || mid <= first || mid >= first + count) {
    mid = first + count / 2u;
    const auto beginIt = triIndices_.begin() + first;
    const auto midIt = beginIt + (count / 2u);
    const auto endIt = beginIt + count;
    std::nth_element(
        beginIt, midIt, endIt, [&](std::uint32_t a, std::uint32_t b) {
          return vecComponent(triangleCentroid(triangles_[a]), splitAxis) <
                 vecComponent(triangleCentroid(triangles_[b]), splitAxis);
        });
  }

  const std::uint32_t leftCount = mid - first;
  const std::uint32_t rightCount = count - leftCount;

  const std::uint32_t leftChild = buildRecursive(first, leftCount, depth + 1u);
  const std::uint32_t rightChild = buildRecursive(mid, rightCount, depth + 1u);

  Node& node = nodes_[nodeIndex];
  node.bounds = bounds;
  node.leftOrFirst = rightChild;
  node.count = 0u;
  node.layerUnion = nodes_[leftChild].layerUnion | nodes_[rightChild].layerUnion;
  return nodeIndex;
}

RayHit Bvh3D::raycast(const RayQuery& query) const noexcept {
  RayHit best{};
  if (nodes_.empty() || query.layerMask == Layer::kNone) {
    return best;
  }

  const Node& root = nodes_[0];
  if ((root.layerUnion & query.layerMask) == 0u) {
    return best;
  }

  double rootTNear = 0.0;
  if (!intersectRayAabb(root.bounds, query.origin, query.dir,
                        query.tMin, query.tMax, rootTNear)) {
    return best;
  }

  std::array<std::uint32_t, kTraversalStackSize> stack{};
  std::size_t sp = 0;
  stack[sp++] = 0u;

  double closestT = query.tMax;
  bool hasBest = false;

  while (sp > 0u) {
    const std::uint32_t nodeIdx = stack[--sp];
    const Node& node = nodes_[nodeIdx];
    if ((node.layerUnion & query.layerMask) == 0u) {
      continue;
    }

    if (node.count > 0u) {
      const std::uint32_t end = node.leftOrFirst + node.count;
      for (std::uint32_t i = node.leftOrFirst; i < end; ++i) {
        const std::uint32_t triIdx = triIndices_[i];
        const Triangle& tri = triangles_[triIdx];
        if ((tri.layerMask & query.layerMask) == 0u) {
          continue;
        }
        const TriRayResult hit = intersectRayTriangle(
            tri, query.origin, query.dir, query.tMin, closestT, query.backfaceCull);
        if (hit.hit && isCloserCandidate(hit.t, triIdx, closestT, best.triIndex, hasBest)) {
          closestT = hit.t;
          hasBest = true;
          best.hit = true;
          best.t = hit.t;
          best.point = query.origin + query.dir * hit.t;
          best.normal = hit.normal;
          best.triIndex = triIdx;
          best.objectId = tri.objectId;
          best.layerMask = tri.layerMask;
          best.materialTag = tri.materialTag;
          best.frontFace = hit.frontFace;
        }
      }
    } else {
      const std::uint32_t leftIdx = nodeIdx + 1u;
      const std::uint32_t rightIdx = node.leftOrFirst;

      const bool leftLayer = (nodes_[leftIdx].layerUnion & query.layerMask) != 0u;
      const bool rightLayer = (nodes_[rightIdx].layerUnion & query.layerMask) != 0u;

      double leftT = 0.0;
      double rightT = 0.0;
      const bool leftHit = leftLayer &&
                           intersectRayAabb(nodes_[leftIdx].bounds, query.origin, query.dir,
                                            query.tMin, closestT, leftT);
      const bool rightHit = rightLayer &&
                            intersectRayAabb(nodes_[rightIdx].bounds, query.origin, query.dir,
                                             query.tMin, closestT, rightT);

      if (leftHit && rightHit) {
        if (leftT <= rightT) {
          if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
          if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
        } else {
          if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
          if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
        }
      } else if (leftHit) {
        if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
      } else if (rightHit) {
        if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
      }
    }
  }

  return best;
}

void Bvh3D::raycastAll(const RayQuery& query, std::vector<RayHit>& outHits) const {
  outHits.clear();
  if (nodes_.empty() || query.layerMask == Layer::kNone) {
    return;
  }

  const Node& root = nodes_[0];
  if ((root.layerUnion & query.layerMask) == 0u) {
    return;
  }

  double rootTNear = 0.0;
  if (!intersectRayAabb(root.bounds, query.origin, query.dir,
                        query.tMin, query.tMax, rootTNear)) {
    return;
  }

  std::array<std::uint32_t, kTraversalStackSize> stack{};
  std::size_t sp = 0;
  stack[sp++] = 0u;

  while (sp > 0u) {
    const std::uint32_t nodeIdx = stack[--sp];
    const Node& node = nodes_[nodeIdx];
    if ((node.layerUnion & query.layerMask) == 0u) {
      continue;
    }

    if (node.count > 0u) {
      const std::uint32_t end = node.leftOrFirst + node.count;
      for (std::uint32_t i = node.leftOrFirst; i < end; ++i) {
        const std::uint32_t triIdx = triIndices_[i];
        const Triangle& tri = triangles_[triIdx];
        if ((tri.layerMask & query.layerMask) == 0u) {
          continue;
        }
        const TriRayResult hit = intersectRayTriangle(
            tri, query.origin, query.dir, query.tMin, query.tMax, query.backfaceCull);
        if (hit.hit) {
          RayHit out{};
          out.hit = true;
          out.t = hit.t;
          out.point = query.origin + query.dir * hit.t;
          out.normal = hit.normal;
          out.triIndex = triIdx;
          out.objectId = tri.objectId;
          out.layerMask = tri.layerMask;
          out.materialTag = tri.materialTag;
          out.frontFace = hit.frontFace;
          outHits.push_back(out);
        }
      }
    } else {
      const std::uint32_t leftIdx = nodeIdx + 1u;
      const std::uint32_t rightIdx = node.leftOrFirst;
      double dummyT = 0.0;
      if ((nodes_[rightIdx].layerUnion & query.layerMask) != 0u &&
          intersectRayAabb(nodes_[rightIdx].bounds, query.origin, query.dir,
                           query.tMin, query.tMax, dummyT)) {
        if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
      }
      if ((nodes_[leftIdx].layerUnion & query.layerMask) != 0u &&
          intersectRayAabb(nodes_[leftIdx].bounds, query.origin, query.dir,
                           query.tMin, query.tMax, dummyT)) {
        if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
      }
    }
  }

  std::sort(outHits.begin(), outHits.end(), [](const RayHit& a, const RayHit& b) {
    if (a.t != b.t) {
      return a.t < b.t;
    }
    return a.triIndex < b.triIndex;
  });
}

bool Bvh3D::anyHit(const RayQuery& query) const noexcept {
  if (nodes_.empty() || query.layerMask == Layer::kNone) {
    return false;
  }

  const Node& root = nodes_[0];
  if ((root.layerUnion & query.layerMask) == 0u) {
    return false;
  }

  double rootTNear = 0.0;
  if (!intersectRayAabb(root.bounds, query.origin, query.dir,
                        query.tMin, query.tMax, rootTNear)) {
    return false;
  }

  std::array<std::uint32_t, kTraversalStackSize> stack{};
  std::size_t sp = 0;
  stack[sp++] = 0u;

  while (sp > 0u) {
    const std::uint32_t nodeIdx = stack[--sp];
    const Node& node = nodes_[nodeIdx];
    if ((node.layerUnion & query.layerMask) == 0u) {
      continue;
    }

    if (node.count > 0u) {
      const std::uint32_t end = node.leftOrFirst + node.count;
      for (std::uint32_t i = node.leftOrFirst; i < end; ++i) {
        const std::uint32_t triIdx = triIndices_[i];
        const Triangle& tri = triangles_[triIdx];
        if ((tri.layerMask & query.layerMask) == 0u) {
          continue;
        }
        const TriRayResult hit = intersectRayTriangle(
            tri, query.origin, query.dir, query.tMin, query.tMax, query.backfaceCull);
        if (hit.hit) {
          return true;
        }
      }
    } else {
      const std::uint32_t leftIdx = nodeIdx + 1u;
      const std::uint32_t rightIdx = node.leftOrFirst;
      double dummyT = 0.0;
      if ((nodes_[leftIdx].layerUnion & query.layerMask) != 0u &&
          intersectRayAabb(nodes_[leftIdx].bounds, query.origin, query.dir,
                           query.tMin, query.tMax, dummyT)) {
        if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
      }
      if ((nodes_[rightIdx].layerUnion & query.layerMask) != 0u &&
          intersectRayAabb(nodes_[rightIdx].bounds, query.origin, query.dir,
                           query.tMin, query.tMax, dummyT)) {
        if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
      }
    }
  }

  return false;
}

SphereSweepHit Bvh3D::sweepSphere(const Vector3& origin,
                                  const Vector3& delta,
                                  double radius,
                                  std::uint32_t layerMask) const noexcept {
  SphereSweepHit best{};
  if (nodes_.empty() || layerMask == Layer::kNone) {
    return best;
  }

  const double safeR = std::max(radius, 0.0);
  const Node& root = nodes_[0];
  if ((root.layerUnion & layerMask) == 0u) {
    return best;
  }

  double rootTNear = 0.0;
  if (!intersectRayAabbExpanded(root.bounds, safeR, origin, delta,
                                0.0, 1.0, rootTNear)) {
    return best;
  }

  std::array<std::uint32_t, kTraversalStackSize> stack{};
  std::size_t sp = 0;
  stack[sp++] = 0u;

  double closestT = 1.0;
  bool hasBest = false;

  while (sp > 0u) {
    const std::uint32_t nodeIdx = stack[--sp];
    const Node& node = nodes_[nodeIdx];
    if ((node.layerUnion & layerMask) == 0u) {
      continue;
    }

    if (node.count > 0u) {
      const std::uint32_t end = node.leftOrFirst + node.count;
      for (std::uint32_t i = node.leftOrFirst; i < end; ++i) {
        const std::uint32_t triIdx = triIndices_[i];
        const Triangle& tri = triangles_[triIdx];
        if ((tri.layerMask & layerMask) == 0u) {
          continue;
        }
        const TriSphereSweepResult hit = sweepSphereAgainstTriangle(
            tri, origin, delta, safeR, closestT);
        if (hit.hit && isCloserCandidate(hit.t, triIdx, closestT, best.triIndex, hasBest)) {
          closestT = hit.t;
          hasBest = true;
          best.hit = true;
          best.t = hit.t;
          best.center = origin + delta * hit.t;
          best.point = hit.point;
          best.normal = hit.normal;
          best.triIndex = triIdx;
          best.objectId = tri.objectId;
          best.layerMask = tri.layerMask;
          best.materialTag = tri.materialTag;
        }
      }
    } else {
      const std::uint32_t leftIdx = nodeIdx + 1u;
      const std::uint32_t rightIdx = node.leftOrFirst;

      double leftT = 0.0;
      double rightT = 0.0;
      const bool leftHit =
          ((nodes_[leftIdx].layerUnion & layerMask) != 0u) &&
          intersectRayAabbExpanded(nodes_[leftIdx].bounds, safeR, origin, delta,
                                   0.0, closestT, leftT);
      const bool rightHit =
          ((nodes_[rightIdx].layerUnion & layerMask) != 0u) &&
          intersectRayAabbExpanded(nodes_[rightIdx].bounds, safeR, origin, delta,
                                   0.0, closestT, rightT);

      if (leftHit && rightHit) {
        if (leftT <= rightT) {
          if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
          if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
        } else {
          if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
          if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
        }
      } else if (leftHit) {
        if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
      } else if (rightHit) {
        if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
      }
    }
  }

  return best;
}

void Bvh3D::overlapAabb(const Box3& box,
                        std::uint32_t layerMask,
                        std::vector<std::uint32_t>& outTriIndices) const {
  outTriIndices.clear();
  if (nodes_.empty() || layerMask == Layer::kNone || box.isEmpty()) {
    return;
  }

  const Node& root = nodes_[0];
  if ((root.layerUnion & layerMask) == 0u || !root.bounds.intersectsBox(box)) {
    return;
  }

  std::array<std::uint32_t, kTraversalStackSize> stack{};
  std::size_t sp = 0;
  stack[sp++] = 0u;

  while (sp > 0u) {
    const std::uint32_t nodeIdx = stack[--sp];
    const Node& node = nodes_[nodeIdx];
    if ((node.layerUnion & layerMask) == 0u || !node.bounds.intersectsBox(box)) {
      continue;
    }

    if (node.count > 0u) {
      const std::uint32_t end = node.leftOrFirst + node.count;
      for (std::uint32_t i = node.leftOrFirst; i < end; ++i) {
        const std::uint32_t triIdx = triIndices_[i];
        const Triangle& tri = triangles_[triIdx];
        if ((tri.layerMask & layerMask) == 0u) {
          continue;
        }
        const Box3 triBox = triangleBounds(tri);
        if (triBox.intersectsBox(box)) {
          outTriIndices.push_back(triIdx);
        }
      }
    } else {
      const std::uint32_t leftIdx = nodeIdx + 1u;
      const std::uint32_t rightIdx = node.leftOrFirst;
      if ((nodes_[rightIdx].layerUnion & layerMask) != 0u &&
          nodes_[rightIdx].bounds.intersectsBox(box)) {
        if (sp < kTraversalStackSize) stack[sp++] = rightIdx;
      }
      if ((nodes_[leftIdx].layerUnion & layerMask) != 0u &&
          nodes_[leftIdx].bounds.intersectsBox(box)) {
        if (sp < kTraversalStackSize) stack[sp++] = leftIdx;
      }
    }
  }

  std::sort(outTriIndices.begin(), outTriIndices.end());
}

void appendBoxTriangles(std::vector<Triangle>& out,
                        const Vector3& center,
                        const Vector3& halfExtents,
                        std::uint64_t objectId,
                        std::uint32_t layerMask,
                        std::uint16_t materialTag,
                        double thicknessHint) {
  const double x0 = center.x - halfExtents.x;
  const double x1 = center.x + halfExtents.x;
  const double y0 = center.y - halfExtents.y;
  const double y1 = center.y + halfExtents.y;
  const double z0 = center.z - halfExtents.z;
  const double z1 = center.z + halfExtents.z;

  // +X face
  appendQuad(out, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1},
             objectId, layerMask, materialTag, thicknessHint);
  // -X face
  appendQuad(out, {x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0},
             objectId, layerMask, materialTag, thicknessHint);
  // +Y face
  appendQuad(out, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0},
             objectId, layerMask, materialTag, thicknessHint);
  // -Y face
  appendQuad(out, {x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1},
             objectId, layerMask, materialTag, thicknessHint);
  // +Z face
  appendQuad(out, {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1},
             objectId, layerMask, materialTag, thicknessHint);
  // -Z face
  appendQuad(out, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}, {x1, y0, z0},
             objectId, layerMask, materialTag, thicknessHint);
}

void appendFromBufferGeometry(std::vector<Triangle>& out,
                              const BufferGeometry& geom,
                              std::uint64_t objectId,
                              std::uint32_t layerMask,
                              std::uint16_t materialTag,
                              const Vector3& offset,
                              double thicknessHint) {
  const BufferAttribute* posAttr = geom.positionRaw();
  if (posAttr == nullptr) {
    return;
  }
  const std::size_t vcount = posAttr->count();
  if (vcount == 0u) {
    return;
  }

  if (geom.index) {
    const std::size_t icount = geom.index->count();
    for (std::size_t i = 0u; i + 2u < icount; i += 3u) {
      const std::uint32_t i0 = readBufferIndex(*geom.index, i + 0u);
      const std::uint32_t i1 = readBufferIndex(*geom.index, i + 1u);
      const std::uint32_t i2 = readBufferIndex(*geom.index, i + 2u);
      if (i0 >= vcount || i1 >= vcount || i2 >= vcount) {
        continue;
      }
      const Vector3 v0 = readBufferPosition(*posAttr, i0, offset);
      const Vector3 v1 = readBufferPosition(*posAttr, i1, offset);
      const Vector3 v2 = readBufferPosition(*posAttr, i2, offset);
      if (triangleDegenerate(v0, v1, v2)) {
        continue;
      }
      appendTriangleWithMeta(out, v0, v1, v2, objectId, layerMask, materialTag, thicknessHint);
    }
  } else {
    for (std::size_t i = 0u; i + 2u < vcount; i += 3u) {
      const Vector3 v0 = readBufferPosition(*posAttr, i + 0u, offset);
      const Vector3 v1 = readBufferPosition(*posAttr, i + 1u, offset);
      const Vector3 v2 = readBufferPosition(*posAttr, i + 2u, offset);
      if (triangleDegenerate(v0, v1, v2)) {
        continue;
      }
      appendTriangleWithMeta(out, v0, v1, v2, objectId, layerMask, materialTag, thicknessHint);
    }
  }
}

void appendFromGltfModel(std::vector<Triangle>& out,
                         const gltf::Model& model,
                         std::uint64_t objectId,
                         std::uint16_t defaultMaterialTag,
                         const Vector3& offset,
                         bool preferTaggedColliders) {
  bool hasTagged = false;
  if (preferTaggedColliders) {
    for (const gltf::Primitive& prim : model.prims) {
      if (prim.colliderTag || prim.drivableTag) {
        hasTagged = true;
        break;
      }
    }
  }

  constexpr double kDefaultGltfThickness = 0.20;

  for (const gltf::Primitive& prim : model.prims) {
    const bool isTagged = prim.colliderTag || prim.drivableTag;
    if (preferTaggedColliders && hasTagged && !isTagged) {
      continue;
    }

    std::uint32_t layerMask = Layer::kWorldStatic | Layer::kSoundOcclusion;
    if (prim.drivableTag) {
      layerMask = Layer::kWorldStatic | Layer::kDrivable;
      if (prim.colliderTag) {
        layerMask |= Layer::kSoundOcclusion;
      }
    } else if (prim.colliderTag) {
      layerMask = Layer::kWorldStatic | Layer::kSoundOcclusion;
    }

    const std::size_t vcount = prim.pos.size() / 3u;
    if (vcount == 0u) {
      continue;
    }

    const auto vertexAt = [&](std::uint32_t idx) -> Vector3 {
      const std::size_t base = static_cast<std::size_t>(idx) * 3u;
      return Vector3{
          static_cast<double>(prim.pos[base + 0u]) + offset.x,
          static_cast<double>(prim.pos[base + 1u]) + offset.y,
          static_cast<double>(prim.pos[base + 2u]) + offset.z,
      };
    };

    if (!prim.index.empty()) {
      for (std::size_t i = 0u; i + 2u < prim.index.size(); i += 3u) {
        const std::uint32_t i0 = prim.index[i + 0u];
        const std::uint32_t i1 = prim.index[i + 1u];
        const std::uint32_t i2 = prim.index[i + 2u];
        if (i0 >= vcount || i1 >= vcount || i2 >= vcount) {
          continue;
        }
        const Vector3 v0 = vertexAt(i0);
        const Vector3 v1 = vertexAt(i1);
        const Vector3 v2 = vertexAt(i2);
        if (triangleDegenerate(v0, v1, v2)) {
          continue;
        }
        appendTriangleWithMeta(out, v0, v1, v2, objectId, layerMask,
                               defaultMaterialTag, kDefaultGltfThickness);
      }
    } else {
      for (std::size_t i = 0u; i + 2u < vcount; i += 3u) {
        const Vector3 v0 = vertexAt(static_cast<std::uint32_t>(i + 0u));
        const Vector3 v1 = vertexAt(static_cast<std::uint32_t>(i + 1u));
        const Vector3 v2 = vertexAt(static_cast<std::uint32_t>(i + 2u));
        if (triangleDegenerate(v0, v1, v2)) {
          continue;
        }
        appendTriangleWithMeta(out, v0, v1, v2, objectId, layerMask,
                               defaultMaterialTag, kDefaultGltfThickness);
      }
    }
  }
}

}  // namespace fs::spatial
