// SPDX-License-Identifier: AGPL-3.0-only
// Origin: earcut 3.2.4 (mapbox/earcut, ISC), src/earcut.js – without holes
/**
 * Implementation of Mapbox Earcut 3.2.4 polygon ear-clipping (`worldgen/earcut.h`).
 *
 * Algorithm stages inside `earcutLinked()`:
 * 1. Normalizes input ring to clockwise winding in a circular doubly-linked `std::deque<Node>`.
 * 2. When `vertices > 80`, indexes vertices along a 30-bit Morton Z-order curve (`zOrder()`,
 *    `indexCurve()`) so `isEarHashed()` tests only reflex vertices inside the triangle's Z-range.
 * 3. If slicing stalls, applies 3-tier recovery: `filterPoints()` (collinear/duplicate removal)
 *    -> `cureLocalIntersections()` (self-crossing edge snipping) -> `splitEarcut()` (valid
 *    internal diagonal split + recursive earcut).
 */
#include "engine/earcut.h"

#include <algorithm>
#include <cmath>
#include <deque>

namespace fs::gen {

namespace {

/** A vertex in a circular doubly linked list representing a polygon ring. */
struct Node {
  uint32_t i = 0;
  double x = 0;
  double y = 0;
  Node* prev = nullptr;
  Node* next = nullptr;
  int32_t z = 0;
  Node* prevZ = nullptr;
  Node* nextZ = nullptr;
};

struct Cut {
  std::deque<Node> nodes;
  std::vector<uint32_t> triangles;
  /** set by filterPoints whenever it removes at least one node */
  bool filteredOut = false;

  Node* createNode(uint32_t i, double x, double y) {
    nodes.emplace_back();
    Node& n = nodes.back();
    n.i = i;
    n.x = x;
    n.y = y;
    return &n;
  }

  Node* insertNode(uint32_t i, double x, double y, Node* last) {
    Node* p = createNode(i, x, y);
    if (!last) {
      p->prev = p;
      p->next = p;
    } else {
      p->next = last->next;
      p->prev = last;
      last->next->prev = p;
      last->next = p;
    }
    return p;
  }

  static void removeNode(Node* p) {
    p->next->prev = p->prev;
    p->prev->next = p->next;
    if (p->prevZ) p->prevZ->nextZ = p->nextZ;
    if (p->nextZ) p->nextZ->prevZ = p->prevZ;
  }

  static double area(const Node* p, const Node* q, const Node* r) { return (q->y - p->y) * (r->x - q->x) - (q->x - p->x) * (r->y - q->y); }
  static bool equals(const Node* p1, const Node* p2) { return p1->x == p2->x && p1->y == p2->y; }

  static double signedArea(const std::vector<double>& data, size_t start, size_t end, size_t dim) {
    double sum = 0;
    for (size_t i = start, j = end - dim; i < end; i += dim) {
      sum += (data[j] - data[i]) * (data[i + 1] + data[j + 1]);
      j = i;
    }
    return sum;
  }

  Node* linkedList(const std::vector<double>& data, size_t start, size_t end, size_t dim, bool clockwise) {
    Node* last = nullptr;
    if (end < start + dim) return nullptr;
    if (clockwise == (signedArea(data, start, end, dim) > 0)) {
      for (size_t i = start; i < end; i += dim) last = insertNode(static_cast<uint32_t>(i / dim), data[i], data[i + 1], last);
    } else {
      for (size_t i = end - dim;; i -= dim) {
        last = insertNode(static_cast<uint32_t>(i / dim), data[i], data[i + 1], last);
        if (i < start + dim) break;
      }
    }
    if (last && equals(last, last->next)) {
      removeNode(last);
      last = last->next;
    }
    return last;
  }

  // Remove collinear or coincident points; with no `end` the whole ring is swept until nothing is removable,
  // with an explicit `end` only the window around a cut is healed.
  Node* filterPoints(Node* start, Node* end = nullptr) {
    if (!end) end = start;
    const bool full = end == start;
    Node* p = start;
    bool again;
    do {
      again = false;
      if (p != p->next && (equals(p, p->next) || area(p->prev, p, p->next) == 0)) {
        if (full || p == end) end = p->prev;  // pull the stop bound back past the removal
        filteredOut = true;
        removeNode(p);
        p = p->prev;  // re-check the predecessor
        again = true;
      } else if (full || p != end) {
        p = p->next;
        again = !full;  // local heal: keep looping until the sweep reaches end
      }
    } while (again || p != end);
    return end;
  }

  static int32_t zOrder(double x0, double y0, double minX, double minY, double invSize) {
    uint32_t x = static_cast<uint32_t>(static_cast<int32_t>((x0 - minX) * invSize));
    uint32_t y = static_cast<uint32_t>(static_cast<int32_t>((y0 - minY) * invSize));
    x = (x | (x << 8)) & 0x00FF00FF;
    x = (x | (x << 4)) & 0x0F0F0F0F;
    x = (x | (x << 2)) & 0x33333333;
    x = (x | (x << 1)) & 0x55555555;
    y = (y | (y << 8)) & 0x00FF00FF;
    y = (y | (y << 4)) & 0x0F0F0F0F;
    y = (y | (y << 2)) & 0x33333333;
    y = (y | (y << 1)) & 0x55555555;
    return static_cast<int32_t>(x | (y << 1));
  }

  void indexCurve(Node* start, double minX, double minY, double invSize) {
    std::vector<Node*> sorted;
    Node* p = start;
    do {
      p->z = zOrder(p->x, p->y, minX, minY, invSize);
      sorted.push_back(p);
      p = p->next;
    } while (p != start);
    // (the original sorts by insertion, or by radix: both keep the order of equal values)
    std::stable_sort(sorted.begin(), sorted.end(), [](const Node* a, const Node* b) { return static_cast<uint32_t>(a->z) < static_cast<uint32_t>(b->z); });
    Node* prev = nullptr;
    for (Node* node : sorted) {
      node->prevZ = prev;
      // (a node's nextZ of an earlier pass is not cleared by the original either – the last one's stays what it was)
      if (prev) prev->nextZ = node;
      prev = node;
    }
  }

  static bool pointInTriangle(double ax, double ay, double bx, double by, double cx, double cy, double px, double py) {
    return (cx - px) * (ay - py) >= (ax - px) * (cy - py) && (ax - px) * (by - py) >= (bx - px) * (ay - py) && (bx - px) * (cy - py) >= (cx - px) * (by - py);
  }

  static bool isEar(const Node* ear) {
    const Node* a = ear->prev;
    const Node* b = ear;
    const Node* c = ear->next;
    const double ax = a->x, bx = b->x, cx = c->x, ay = a->y, by = b->y, cy = c->y;
    const double x0 = std::min({ax, bx, cx}), y0 = std::min({ay, by, cy}), x1 = std::max({ax, bx, cx}), y1 = std::max({ay, by, cy});
    const Node* p = c->next;
    while (p != a) {
      if (p->x >= x0 && p->x <= x1 && p->y >= y0 && p->y <= y1 && !(ax == p->x && ay == p->y) && pointInTriangle(ax, ay, bx, by, cx, cy, p->x, p->y) && area(p->prev, p, p->next) >= 0) return false;
      p = p->next;
    }
    return true;
  }

  static bool isEarHashed(const Node* ear, double minX, double minY, double invSize) {
    const Node* a = ear->prev;
    const Node* b = ear;
    const Node* c = ear->next;
    const double ax = a->x, bx = b->x, cx = c->x, ay = a->y, by = b->y, cy = c->y;
    const double x0 = std::min({ax, bx, cx}), y0 = std::min({ay, by, cy}), x1 = std::max({ax, bx, cx}), y1 = std::max({ay, by, cy});
    // z-order range for the current triangle bbox
    const int32_t minZ = zOrder(x0, y0, minX, minY, invSize);
    const int32_t maxZ = zOrder(x1, y1, minX, minY, invSize);
    const Node* p = ear->prevZ;
    while (p && p->z >= minZ) {  // look for points inside the triangle in decreasing z-order
      if (p->x >= x0 && p->x <= x1 && p->y >= y0 && p->y <= y1 && p != c && !(ax == p->x && ay == p->y) && pointInTriangle(ax, ay, bx, by, cx, cy, p->x, p->y) && area(p->prev, p, p->next) >= 0)
        return false;
      p = p->prevZ;
    }
    const Node* n = ear->nextZ;
    while (n && n->z <= maxZ) {  // look for points in increasing z-order
      if (n->x >= x0 && n->x <= x1 && n->y >= y0 && n->y <= y1 && n != c && !(ax == n->x && ay == n->y) && pointInTriangle(ax, ay, bx, by, cx, cy, n->x, n->y) && area(n->prev, n, n->next) >= 0)
        return false;
      n = n->nextZ;
    }
    return true;
  }

  static bool onSegment(const Node* p, const Node* q, const Node* r) {
    return q->x <= std::max(p->x, r->x) && q->x >= std::min(p->x, r->x) && q->y <= std::max(p->y, r->y) && q->y >= std::min(p->y, r->y);
  }

  static bool intersects(const Node* p1, const Node* q1, const Node* p2, const Node* q2, bool includeBoundary = true) {
    const double o1 = area(p1, q1, p2);
    const double o2 = area(p1, q1, q2);
    const double o3 = area(p2, q2, p1);
    const double o4 = area(p2, q2, q1);
    if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0))) return true;
    if (!includeBoundary) return false;
    if (o1 == 0 && onSegment(p1, p2, q1)) return true;
    if (o2 == 0 && onSegment(p1, q2, q1)) return true;
    if (o3 == 0 && onSegment(p2, p1, q2)) return true;
    if (o4 == 0 && onSegment(p2, q1, q2)) return true;
    return false;
  }

  static bool locallyInside(const Node* a, const Node* b) {
    return area(a->prev, a, a->next) < 0 ? area(a, b, a->next) >= 0 && area(a, a->prev, b) >= 0 : area(a, b, a->prev) < 0 || area(a, a->next, b) < 0;
  }

  static bool intersectsPolygon(const Node* a, const Node* b) {
    const double minX = std::min(a->x, b->x), maxX = std::max(a->x, b->x), minY = std::min(a->y, b->y), maxY = std::max(a->y, b->y);
    const Node* p = a;
    do {
      const Node* n = p->next;
      if ((p->x > maxX && n->x > maxX) || (p->x < minX && n->x < minX) || (p->y > maxY && n->y > maxY) || (p->y < minY && n->y < minY)) {
        p = n;
        continue;
      }
      if (p->i != a->i && n->i != a->i && p->i != b->i && n->i != b->i && intersects(p, n, a, b)) return true;
      p = n;
    } while (p != a);
    return false;
  }

  static bool middleInside(const Node* a, const Node* b) {
    const Node* p = a;
    bool inside = false;
    const double px = (a->x + b->x) / 2;
    const double py = (a->y + b->y) / 2;
    do {
      const Node* n = p->next;
      if (((p->y > py) != (n->y > py)) && (px < (n->x - p->x) * (py - p->y) / (n->y - p->y) + p->x)) inside = !inside;
      p = n;
    } while (p != a);
    return inside;
  }

  static bool isValidDiagonal(const Node* a, const Node* b) {
    const bool zeroLength = equals(a, b) && area(a->prev, a, a->next) > 0 && area(b->prev, b, b->next) > 0;  // degenerate case
    return a->next->i != b->i && (zeroLength || (locallyInside(a, b) && locallyInside(b, a) && (area(a->prev, a, b->prev) != 0 || area(a, b->prev, b) != 0))) && !intersectsPolygon(a, b) &&
           (zeroLength || middleInside(a, b));
  }

  Node* splitPolygon(Node* a, Node* b) {
    Node* a2 = createNode(a->i, a->x, a->y);
    Node* b2 = createNode(b->i, b->x, b->y);
    Node* an = a->next;
    Node* bp = b->prev;
    a->next = b;
    b->prev = a;
    a2->next = an;
    an->prev = a2;
    b2->next = a2;
    a2->prev = b2;
    bp->next = b2;
    b2->prev = bp;
    return b2;
  }

  Node* cureLocalIntersections(Node* start) {
    Node* p = start;
    bool cured = false;
    do {
      Node* a = p->prev;
      Node* b = p->next->next;
      if (intersects(a, p, p->next, b, false) && locallyInside(a, b) && locallyInside(b, a)) {
        triangles.insert(triangles.end(), {a->i, p->i, b->i});
        removeNode(p);
        removeNode(p->next);
        p = start = b;
        cured = true;
      }
      p = p->next;
    } while (p != start);
    return cured ? filterPoints(p) : p;
  }

  void splitEarcut(Node* start, double minX, double minY, double invSize) {
    Node* a = start;
    do {
      Node* b = a->next->next;
      while (b != a->prev) {
        if (a->i != b->i && isValidDiagonal(a, b)) {
          Node* c = splitPolygon(a, b);
          a = filterPoints(a, a->next);
          c = filterPoints(c, c->next);
          earcutLinked(a, minX, minY, invSize);
          earcutLinked(c, minX, minY, invSize);
          return;
        }
        b = b->next;
      }
      a = a->next;
    } while (a != start);
  }

  void earcutLinked(Node* ear, double minX, double minY, double invSize) {
    if (invSize != 0) indexCurve(ear, minX, minY, invSize);
    Node* stop = ear;
    bool cured = false;
    while (ear->prev != ear->next) {
      Node* prev = ear->prev;
      Node* next = ear->next;
      if (area(prev, ear, next) < 0 && (invSize != 0 ? isEarHashed(ear, minX, minY, invSize) : isEar(ear))) {
        triangles.insert(triangles.end(), {prev->i, ear->i, next->i});  // cut off the triangle
        removeNode(ear);
        ear = next;
        stop = next;
        continue;
      }
      ear = next;
      if (ear == stop) {
        // try filtering collinear/coincident points and slicing again – as long as filtering removes nodes
        filteredOut = false;
        ear = filterPoints(ear);
        if (filteredOut) {
          stop = ear;
          continue;
        }
        // filtering is exhausted: cure small local self-intersections once, then retry
        if (!cured) {
          ear = cureLocalIntersections(ear);
          stop = ear;
          cured = true;
          continue;
        }
        // as a last resort, split the remaining polygon into two
        splitEarcut(ear, minX, minY, invSize);
        break;
      }
    }
  }
};

}  // namespace

std::vector<uint32_t> earcut(const std::vector<double>& data, int dimIn) {
  const size_t dim = static_cast<size_t>(dimIn);
  const size_t outerLen = data.size();
  Cut cut;
  Node* outerNode = cut.linkedList(data, 0, outerLen, dim, true);
  if (!outerNode || outerNode->next == outerNode->prev) return {};
  double minX = 0, minY = 0, invSize = 0;
  // if the shape is not too simple, a z-order curve hash is used later; the bbox is worked out
  if (data.size() > 80 * dim) {
    minX = data[0];
    minY = data[1];
    double maxX = minX;
    double maxY = minY;
    for (size_t i = dim; i < outerLen; i += dim) {
      const double x = data[i];
      const double y = data[i + 1];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
    invSize = std::max(maxX - minX, maxY - minY);
    invSize = invSize != 0 ? 32767 / invSize : 0;
  }
  cut.earcutLinked(outerNode, minX, minY, invSize);
  return std::move(cut.triangles);
}

}  // namespace fs::gen
