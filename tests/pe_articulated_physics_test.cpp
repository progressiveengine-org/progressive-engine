// SPDX-License-Identifier: AGPL-3.0-only
// LINK: physics core platform
/**
 * Standalone Progressive Engine unit tests for Wave 3 physics & core additions:
 *  - `core/insertion_map.h`: `InsertionMap` / `InsertionSet`
 *  - `physics/collision.h`: `SceneryCollider` wall/pole resolution
 *  - `physics/trailer.h` & `physics/semitrailer.h`: drawbar & fifth-wheel articulated trailers
 *  - `physics/smoothpose.h`: chord heading & pose easing
 *  - `physics/forklift.h`: counterbalance forklift hydraulics, stability, and euro-pallet math
 *  - `physics/crane.h`: tower, mobile, and loader crane kinematics & specs
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "core/insertion_map.h"
#include "physics/collision.h"
#include "physics/crane.h"
#include "physics/forklift.h"
#include "physics/semitrailer.h"
#include "physics/smoothpose.h"
#include "physics/trailer.h"

using namespace fs;

namespace {

bool near(double a, double b, double eps = 1e-6) { return std::fabs(a - b) <= eps; }

class FlatGround final : public Ground {
 public:
  void sample(double, double, double, GroundSample& out) override {
    out.y = 0.0;
    out.nx = 0.0;
    out.ny = 1.0;
    out.nz = 0.0;
    out.grip = 1.0;
    out.rolling = 1.0;
    out.surface = 0;
  }
};

void testInsertionMap() {
  InsertionMap<std::string, int> m;
  m.set("b", 2);
  m.set("a", 1);
  m.set("c", 3);
  m.set("a", 10);  // keeps original insertion slot
  std::vector<std::string> order;
  for (const auto& [k, v] : m) order.push_back(k);
  assert(order.size() == 3u && order[0] == "b" && order[1] == "a" && order[2] == "c");
  assert(*m.get("a") == 10);
  assert(m.erase("a") && m.size() == 2u);

  InsertionSet<int> s;
  s.add(5);
  s.add(2);
  s.add(5);
  assert(s.size() == 2u && s.has(2) && s.has(5));
}

void testCollisionAndSmoothPose() {
  FlatGround ground;
  Vehicle v(COMPACT_CAR_AUTOMATIC, ground);
  v.teleport(0.0, 0.0, 0.0, 0.0);

  SceneryCollider col;
  CollisionSource src;
  src.key = "wall0";
  src.tallWalls = {-5.0, -3.0, 5.0, -3.0, 0.0, 4.0};
  src.discs = {3.0, 0.0, -6.0, 0.4};
  col.add(src);
  assert(col.blocked(0.0, 0.0, -3.0, 0.0));
  assert(!col.blocked(0.0, 0.0, 10.0, 0.0));
  assert(col.circleBlocked(3.0, 0.0, -6.0, 0.3));

  std::vector<std::array<double, 10>> nearby;
  col.collectNear(0.0, -3.0, 20.0, nearby);
  assert(!nearby.empty());

  EasedPose pose{0.0, 0.0, 0.0};
  easePose(pose, 0.0, -1.0, 0.1, 0.05, 1.0, 0.1, 2.6);
  assert(std::isfinite(pose.x) && std::isfinite(pose.z) && std::isfinite(pose.yaw));
  assert(near(chordYaw(0.0, 0.0, 0.0, -10.0), 0.0, 1e-6));
}

void testTrailers() {
  FlatGround ground;
  Vehicle truck(TRUCK, ground);
  truck.teleport(0.0, 0.0, 0.0, 0.0);
  truck.resetDrivetrain(true);

  Trailer trailer(TANDEM_TRAILER, ground);
  trailer.coupleBehind(truck);
  assert(trailer.coupled);
  assert(near(trailer.articulation, 0.0, 1e-5));
  const double startTrailerZ = trailer.z;

  DriverInput in;
  in.ignition = true;
  in.gear = 1;
  in.throttle = 0.7;
  for (int i = 0; i < 120; ++i) {
    truck.step(1.0 / 60.0, in);
    trailer.step(1.0 / 60.0, truck, in);
  }
  assert(truck.speed > 3.0);
  assert(trailer.z < startTrailerZ - 1.0);

  SemiTrailer semi(SEMI_TRAILER, ground);
  semi.coupleBehind(truck);
  assert(semi.coupled && semi.kingpinLoad() > 0.0);
  assert(isSemiSpec(&SEMI_TRAILER) != nullptr);
  assert(isSemiSpec(&TANDEM_TRAILER) == nullptr);
}

void testForkliftAndCrane() {
  assert(capacityAt(0.5) >= 2400.0);
  assert(capacityAt(1.0) < capacityAt(0.5));
  const PalletDef ep = euroPallet(0.8, 600.0, 0);
  assert(near(ep.len, 1.2) && near(ep.wid, 0.8));

  Forklift fl;
  fl.place(0.0, 0.0, 0.0, 0.0);
  ForkWorld fw;
  ForkCommand cmd;
  cmd.lift = 1.0;
  for (int i = 0; i < 60; ++i) fl.step(1.0 / 60.0, cmd, fw);
  assert(fl.lift > 0.2);
  assert(fl.tipped.empty());

  assert(MOBILE_CRANE_SPEC.mass == 37000.0);
  assert(LOADER_TRUCK_SPEC.mass == 13000.0);
  Crane crane("tower");
  CraneWorld cw;
  crane.place(0.0, 0.0, 0.0, 0.0);
  assert(crane.mayWork(cw));
  assert(crane.radius() > 1.0);
}

}  // namespace

int main() {
  testInsertionMap();
  testCollisionAndSmoothPose();
  testTrailers();
  testForkliftAndCrane();
  std::printf("pe_articulated_physics_test: all checks passed\n");
  return 0;
}
