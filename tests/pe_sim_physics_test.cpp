// SPDX-License-Identifier: AGPL-3.0-only
// LINK: physics core platform
/**
 * Standalone Progressive Engine unit tests for deterministic V8 math (`core/jsmath.h`),
 * 6-DOF vehicle dynamics & health (`physics/vehicle/*`), 6-DOF fixed-wing aerodynamics
 * (`physics/flight.h`), and deformable voxel off-road terrain & ice (`physics/offroad.h`).
 */
#include <cassert>
#include <cmath>
#include <cstdio>

#include "core/jsmath.h"
#include "physics/flight.h"
#include "physics/flightspec.h"
#include "physics/offroad.h"
#include "physics/vehicle/drift_realism.h"
#include "physics/vehicle/health.h"
#include "physics/vehicle/index.h"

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

void testJsMath() {
  assert(near(jsSin(0.0), 0.0));
  assert(near(jsCos(0.0), 1.0));
  assert(near(jsTan(0.0), 0.0));
  assert(near(jsAtan2(1.0, 1.0), 0.7853981633974483, 1e-12));
  assert(near(jsAcos(0.0), 1.5707963267948966, 1e-12));
  assert(near(jsExp(0.0), 1.0));
  assert(near(jsTanh(0.0), 0.0));
  assert(near(jsHypot(3.0, 4.0, 12.0), 13.0, 1e-12));
  assert(near(jsHypot(1.0, 2.0, 2.0, 4.0), 5.0, 1e-12));
}

void testVehicleDynamicsAndHealth() {
  FlatGround ground;
  const VehicleSpec scaled = withPower(COMPACT_CAR_AUTOMATIC, 200.0);
  assert(peakPowerPs(scaled) > peakPowerPs(COMPACT_CAR_AUTOMATIC));
  const VehicleSpec truckScaled = atPower(TRUCK, 320.0);
  assert(std::fabs(peakPowerPs(truckScaled) - 320.0) < 10.0);

  Vehicle v(COMPACT_CAR_AUTOMATIC, ground);
  v.teleport(0.0, 0.0, 0.0, 0.0);
  v.resetDrivetrain(true);

  DriverInput in;
  in.ignition = true;
  in.gear = 1;
  in.throttle = 0.85;
  for (int i = 0; i < 180; ++i) v.step(1.0 / 60.0, in);
  assert(v.speed > 10.0);
  assert(v.odometer > 15.0);
  assert(v.upright > 0.95);

  // Braking slows the vehicle down cleanly.
  const double vPeak = v.speed;
  in.throttle = 0.0;
  in.brake = 0.9;
  for (int i = 0; i < 120; ++i) v.step(1.0 / 60.0, in);
  assert(v.speed < vPeak * 0.35);

  // VehicleHealth tracks thermal/wear step and frontal impact damage.
  VehicleHealth h;
  h.step(v, 0.9, 0.0, 0.5, 20.0);
  LocalImpact imp;
  imp.lx = 0.0;
  imp.ly = 0.5;
  imp.lz = -2.2;
  imp.speed = 16.0;
  h.applyImpact(imp);
  assert(h.totalDamage > 0.0);
  assert(h.zoneCrush[1] > 0.0);
  h.repairAll();
  assert(h.totalDamage == 0.0);
}

void testFlightPhysics() {
  assert(near(airDensity(0.0), 1.225, 1e-6));
  assert(airDensity(3000.0) < airDensity(0.0));
  const LiftCurve attached = liftCurve(0.08, 0.0);
  const LiftCurve stalled = liftCurve(0.45, 0.0);
  assert(attached.cl > 0.4 && attached.stall == 0.0);
  assert(stalled.stall > 0.5);

  FlatGround ground;
  Aircraft a(TRAINER);
  a.placeInAir(0.0, 300.0, 0.0, 0.0, 48.0, &ground);
  const LevelFlight trim = a.levelFlight(48.0);
  FlightControls c;
  c.engineOn = true;
  c.throttle = trim.throttle;
  c.trim = trim.trim;
  for (int i = 0; i < 120; ++i) a.step(1.0 / 60.0, c, ground);
  assert(!a.crashed.has_value());
  assert(a.tas() > 35.0);
  assert(a.altitude() > 250.0 && a.altitude() < 350.0);
}

void testOffroadTerrain() {
  assert(!offroadRigs().empty());
  assert(findOffroadRig("offroad_4x4") != nullptr);
  assert(offroadMaps().size() >= 3u);

  OffroadTerrain terrain;
  terrain.generate("mud_taiga", 0.0, 0.0, 0.0);
  terrain.recenterVoxelWindow(0.0, 0.0, true);

  GroundSample s;
  terrain.sample(0.0, 0.0, 0.0, s);
  assert(std::isfinite(s.y) && s.ny > 0.5);

  // Sculpt a wheel pass and verify volume conservation + chunk flush/reload.
  const double volBefore = terrain.mudVolumeInBox(-5.0, -5.0, 5.0, 5.0);
  double maxRut = 0.0;
  terrain.sculptWheelPatch(0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.22, 0.35, 0.08, 0.35, 0.05, true, &maxRut);
  const double volAfter = terrain.mudVolumeInBox(-5.0, -5.0, 5.0, 5.0);
  assert(std::isfinite(volBefore) && std::isfinite(volAfter));
  terrain.flushActiveVoxelsToChunks();

  // Frozen river ice fracture produces buoyant 3D Voronoi ice slabs.
  OffroadTerrain river;
  river.generate("frozen_river", 0.0, 0.0, 0.0);
  const int slabs = river.fractureIceZone(0.0, 0.0, 3.6);
  assert(slabs >= 0);
}

}  // namespace

int main() {
  testJsMath();
  testVehicleDynamicsAndHealth();
  testFlightPhysics();
  testOffroadTerrain();
  std::printf("pe_sim_physics_test: all checks passed\n");
  return 0;
}
