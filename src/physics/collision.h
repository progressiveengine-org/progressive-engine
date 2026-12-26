// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/sim/collision.ts @ v1.7.7
/**
 * Collisions of the player's car with scenery: buildings, walls, guard
 * rails, trees, lamp and sign posts.  The car is approximated by three
 * circles along its axis, the scenery by line segments and discs in a
 * uniform grid that follows the loaded map tiles.
 */
#pragma once

#include <array>
#include <cstdint>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "physics/vehicle/vehicle.h"

namespace fs {

/** 3.0.0: Exact world-space contact record from SceneryCollider::resolve() for localized soft-body destruction. */
struct CollisionHit {
  double wx = 0, wy = 0, wz = 0;
  double nx = 0, ny = 0, nz = 0;  // normal pointing into the vehicle
  double speed = 0;               // closing impact speed (m/s)
  double impulse = 0;             // normal impulse (N·s)
  bool building = false;
  bool pole = false;
};

struct CollisionSource {
  std::string key;
  /** building footprints: flat x,z rings and their vertex counts */
  const std::vector<float>* rings = nullptr;
  const std::vector<uint16_t>* ringCounts = nullptr;
  /** sides of the footprints that do not count (they would stand in a lane): one bit per side, in the order of `rings` */
  const std::vector<uint8_t>* ringSkip = nullptr;
  /** x1,z1,x2,z2,y per segment */
  const std::vector<float>* segments = nullptr;
  /** x,y,z,radius per post / trunk */
  std::vector<double> discs;
  /**
   * 2.6 (the world editor's own shapes, lane s): walls and posts that have a height – x1, z1, x2, z2, y0, y1 per wall and
   * x, z, r, y0, y1 per post.  They stand from y0 up to y1 and stop only what reaches into that: a car goes under a
   * beam that begins above its roof and over nothing; somebody on foot goes under what begins above their head.
   */
  std::vector<double> tallWalls = {};
  std::vector<double> tallPosts = {};
};

class SceneryCollider {
 public:
  /** Another vehicle: circle centres along its axis (metres from the model origin; - = front) and their radius. */
  void setShape(const std::vector<double>& offsets, double radius);

  void add(const CollisionSource& src);

  void remove(const std::string& key);

  /**
   * Would the vehicle touch anything standing at (x, z) on the ground at
   * height y, heading `yaw`?  `margin` metres of air are asked for on top.
   * For putting the vehicle somewhere: not into a wall or onto a post.
   */
  bool blocked(double x, double y, double z, double yaw, double margin = 0.1) const;

  /** Does a circle of radius `r` at (x, z), on the ground at height y, touch anything?  (Somebody on foot.) */
  bool circleBlocked(double x, double y, double z, double r) const;

  /** 2.6: how high the vehicle is (m) and somebody on foot – what a shape with a height must reach into to stop them */
  double bodyHeight = 1.6;
  static constexpr double PERSON_HEIGHT = 1.8;
  /** Optional predicate suppressing stock unbounded (y = NaN) building-ring primitives at `(x, z)` when a landmark replaces their collision. */
  std::function<bool(double x, double z)> buildingRingSuppressed = nullptr;
  /** Optional predicate suppressing disc primitives (sign posts, lamps, bollards, signal poles, trees) during `resolve()`
   *  when `DestructibleWorldSystem` simulates them as 3D breakaway/bendable structures. Not applied in `blocked()`/`circleBlocked()`. */
  std::function<bool(double x, double z, double r)> discSuppressed = nullptr;

  /** collect nearby collision primitives (segments, discs and tall walls/posts) for 3D debug visualization */
  void collectNear(double cx, double cz, double radius, std::vector<std::array<double, 10>>& out) const;

  /** the largest impact speed (m/s) into the wall of a building in the last `resolve` */
  double lastBuilding = 0;

  /**
   * Push the car out of anything it penetrates and take the velocity into
   * the obstacle away.  Returns the largest impact speed (m/s) of this call.
   * Optional `outHits` collects every contact point/normal/impulse for localized damage.
   */
  double resolve(Vehicle& v, std::vector<CollisionHit>* outHits = nullptr);

 private:
  struct Prim {
    /** 0 = segment (x1,z1,x2,z2), 1 = disc (x1,z1,r) */
    int kind;
    double x1;
    double z1;
    double x2;
    double z2;
    double r;
    /** base height; NaN = applies at any height */
    double y;
    /** 2.6: its top (a shape with a height); NaN: within 2.6 m of its base, as ever */
    double top = std::numeric_limits<double>::quiet_NaN();
  };
  /** Is a primitive out of reach in height of a body standing at `y`, `height` tall? */
  static bool clearOf(const Prim& p, double y, double height) {
    if (p.y != p.y) return false;
    if (p.top != p.top) return std::abs(y - p.y) > 2.6;
    return y + height <= p.y + 0.02 || y >= p.top - 0.02;
  }
  /** True when primitive `p` is a stock unbounded wall/ring replaced by an active landmark's own colliders. */
  bool suppressed(const Prim& p) const {
    if (!buildingRingSuppressed || p.y == p.y || p.top == p.top) return false;
    return buildingRingSuppressed((p.x1 + p.x2) * 0.5, (p.z1 + p.z2) * 0.5);
  }
  /** what one tile brought: its primitives, and the cells each lies in */
  struct Tile {
    std::deque<Prim> prims;
    std::vector<std::pair<int64_t, Prim*>> cells;
  };

  std::unordered_map<int64_t, std::vector<Prim*>> grid;
  std::unordered_map<std::string, Tile> byTile;
  /** circle centres along the car axis (model frame, metres from the wheelbase centre; - = front) */
  std::vector<double> offsets{-1.28, -0.05, 1.18};
  double radius = 0.93;
  std::array<double, 3> tmp{0, 0, 0};

  static int64_t key(int64_t ix, int64_t iz);
  void insert(Tile& tile, const Prim& p);
  const std::vector<Prim*>* cell(int64_t ix, int64_t iz) const;
};

}  // namespace fs
