// SPDX-License-Identifier: AGPL-3.0-only
// LINK: physics core platform
/**
 * Standalone unit tests for Progressive Engine's JBeam-Lite 44-node elastoplastic
 * buckling structural chassis cage (`physics/pe_jbeam.h`).
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "physics/pe_jbeam.h"

using namespace fs;

namespace {

int gChecks = 0;

void check(bool ok, const char* msg) {
  ++gChecks;
  if (!ok) {
    std::fprintf(stderr, "pe_jbeam_test FAIL: %s\n", msg);
    std::abort();
  }
}

void stepToSettle(JBeamChassis& jb, double totalSec = 0.60, double dt = 1.0 / 60.0) {
  double t = 0.0;
  while (t < totalSec) {
    jb.step(dt, t);
    t += dt;
  }
}

}  // namespace

int main() {
  // 1. Construction & dimension fitting
  JBeamChassis jb;
  jb.initDimensions(4.68, 1.76, 1.46, 1520.0);
  check(jb.nodes().size() == JB_NODE_COUNT, "44-node cage initialized");
  check(jb.beams().size() >= 120u, "structural beam network created");
  check(!jb.isActive() && jb.cascade().maxCrushCm == 0.0, "factory cage starts asleep and undamaged");

  // 2. Full-width frontal FlatWall impact (64 km/h) -> symmetric front crush, hood tenting, radiator damage
  LocalImpact wall;
  wall.lx = 0.0;
  wall.ly = 0.55;
  wall.lz = jb.zFront();
  wall.nx = 0.0;
  wall.ny = 0.0;
  wall.nz = 1.0;
  wall.speed = 64.0 / 3.6;
  wall.impulse = 1520.0 * wall.speed;
  wall.geometry = ImpactGeometry::FlatWall;
  jb.injectImpact(wall);
  check(jb.isActive(), "impact wakes progressive crumple solver");

  // Verify progressive slow-motion wave (not a single-frame snap)
  jb.step(0.016, 0.016);
  const double earlyCrush = jb.cascade().maxCrushCm;
  stepToSettle(jb, 0.55);
  const double finalCrush = jb.cascade().maxCrushCm;
  check(earlyCrush > 0.5 && finalCrush > earlyCrush * 1.4, "progressive crumple advances smoothly over wave duration");
  check(finalCrush >= 18.0, "64 km/h flat wall produces substantial frontal crush");
  check(jb.nodeDisplacement(JB_F_BUMP_L).z > 0.10 && jb.nodeDisplacement(JB_F_BUMP_R).z > 0.10,
        "flat wall crushes both left and right front bumper corners");
  check(jb.cascade().radiatorDamage > 0.25, "front core crush damages radiator");

  // 3. Reset restores exact factory rest state
  jb.reset();
  check(jb.cascade().maxCrushCm == 0.0 && jb.cascade().maxNodeDisp == 0.0 && !jb.poleEnvelope().active,
        "reset restores factory geometry and cascade state");

  // 4. 40% Small-Overlap OffsetBarrier (driver/left side) -> asymmetric crush preserving opposite corner
  LocalImpact offset = wall;
  offset.lx = -0.65;
  offset.geometry = ImpactGeometry::OffsetBarrier;
  jb.injectImpact(offset);
  stepToSettle(jb, 0.55);
  const double leftCrush = jb.nodeDisplacement(JB_F_BUMP_L).z;
  const double rightCrush = jb.nodeDisplacement(JB_F_BUMP_R).z;
  check(leftCrush > rightCrush + 0.10, "left offset barrier crushes left bumper significantly more than right");
  check(jb.cascade().lampState[0] != LampDamageState::Intact, "impacted left headlamp damaged");
  check(jb.cascade().lampState[1] == LampDamageState::Intact, "opposite right headlamp preserved on 40% offset hit");

  // 5. RigidPole impact -> deep center V-wrap & active pole envelope
  jb.reset();
  LocalImpact pole = wall;
  pole.pole = true;
  pole.geometry = ImpactGeometry::RigidPole;
  pole.speed = 72.0 / 3.6;
  pole.impulse = 1520.0 * pole.speed;
  jb.injectImpact(pole);
  stepToSettle(jb, 0.55);
  check(jb.poleEnvelope().active && jb.poleEnvelope().depth > 0.15, "rigid pole activates wrap envelope");
  check(jb.nodeDisplacement(JB_F_BUMP_C).z > jb.nodeDisplacement(JB_F_BUMP_L).z,
        "rigid pole indents center nose deeper than outer bumper corners");

  // 6. SideTBone, RearEnd, RolloverRoof, and LocalContact geometries
  jb.reset();
  LocalImpact side;
  side.lx = jb.xMin();
  side.ly = 0.65;
  side.lz = 0.0;
  side.nx = 1.0;
  side.ny = 0.0;
  side.nz = 0.0;
  side.speed = 50.0 / 3.6;
  side.impulse = 1520.0 * side.speed;
  side.geometry = ImpactGeometry::SideTBone;
  jb.injectImpact(side);
  stepToSettle(jb, 0.55);
  check(jb.nodeDisplacement(JB_MID_BELT_L).x > 0.08, "left side T-bone pushes left beltline inward (+X)");

  jb.reset();
  LocalImpact rear;
  rear.lx = 0.0;
  rear.ly = 0.6;
  rear.lz = jb.zRear();
  rear.nx = 0.0;
  rear.ny = 0.0;
  rear.nz = -1.0;
  rear.speed = 55.0 / 3.6;
  rear.impulse = 1520.0 * rear.speed;
  rear.geometry = ImpactGeometry::RearEnd;
  jb.injectImpact(rear);
  stepToSettle(jb, 0.55);
  check(jb.nodeDisplacement(JB_R_BUMP_C).z < -0.10, "rear-end collision pushes rear bumper forward (-Z)");

  jb.reset();
  LocalImpact roof;
  roof.lx = -0.3;
  roof.ly = jb.yMax();
  roof.lz = 0.0;
  roof.nx = 0.2;
  roof.ny = -1.0;
  roof.nz = 0.0;
  roof.roof = true;
  roof.speed = 35.0 / 3.6;
  roof.impulse = 1520.0 * roof.speed;
  roof.geometry = ImpactGeometry::RolloverRoof;
  jb.injectImpact(roof);
  stepToSettle(jb, 0.55);
  check(jb.nodeDisplacement(JB_ROOF_A_L).y < -0.04 || jb.nodeDisplacement(JB_ROOF_B_L).y < -0.04,
        "rollover collapses roof nodes downward (-Y)");

  std::printf("pe_jbeam_test: ok (%d checks)\n", gChecks);
  return 0;
}
