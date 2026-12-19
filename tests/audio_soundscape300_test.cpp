// SPDX-License-Identifier: AGPL-3.0-only
// LINK: audio platform core
/**
 * Unit tests for DriveSim 3.0.0 Enhanced Procedural Audio Suite (`Soundscape300`).
 *
 * Verifies:
 *  - Lazy DSP graph construction & zero per-frame allocations in steady-state driving
 *  - VW Passat B5 GP W8 4.0L / W8 Bi-Turbo & sport exhaust voice modulation + overrun burble + turbo BOV
 *  - Mechanical Category B foley (gear shifts, handbrake ratchet, seatbelt, multi-layer doors)
 *  - Thermal/wear layers (hot/worn brake squeal, radiator fan, coolant steam) + rain/wiper sweeps
 *  - Dedicated Mobile, Loader & Tower crane audio (hydraulic pump, valve hiss, telescoping groan,
 *    winch whine, slew rumble, tower 3-phase inverter, steel chain hook, cargo hit, outrigger pads, LMI alarm)
 *  - Velocity-scaled multi-layer crash impact foley (light bump up to 250 km/h concrete wall + glass + debris)
 *  - Off-road mud squelch, water wading, snow crunch, river ice fracture cracks, winch ratchet & diff-lock
 *  - 3D stereo Doppler AI traffic pass-by (3 nearest vehicles), real stereo PCM mixing & NaN resilience
 */
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <vector>

#include "audio/audio.h"
#include "audio/soundscape300.h"
#include "platform/native/audio_native.h"
#include "platform/native/native.h"

using namespace fs;

namespace {

struct MockCar {
  int64_t id = 1;
  double x = 0, z = 0, yaw = 0, v = 0, length = 4.5;
};

struct MockEar {
  struct Pos {
    double x = 0, y = 0, z = 0;
  } position;
  struct Mat {
    std::array<double, 16> elements{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  } matrixWorld;
};

double renderAndCheckRms(int frames = 1024) {
  std::vector<float> pcm(static_cast<size_t>(frames) * 2, 0.0f);
  audioNative::mix(pcm.data(), frames, 48000.0);
  double sumSq = 0.0;
  for (float s : pcm) {
    assert(std::isfinite(s));
    assert(s >= -1.05f && s <= 1.05f);
    sumSq += static_cast<double>(s) * static_cast<double>(s);
  }
  return std::sqrt(sumSq / static_cast<double>(pcm.size()));
}

void testVehicleW8ExhaustAndWear() {
  GameAudio ga;
  ga.start();
  Soundscape300 sc;
  const AudioContext ctx = ga.context();
  const GainNode master = ga.masterGain();

  VehicleAudio300 va;
  va.rpm = 3800;
  va.maxRpm = 6500;
  va.load = 0.85;
  va.speed = 28.0;
  va.gear = 3;
  va.engineRunning = true;
  va.isCar = true;
  va.turboCapable = true;
  va.tuningEngine = "w8_biturbo";
  va.tuningExhaust = "quad_w8";
  va.rain = 0.7;
  va.wiperLevel = 2;
  va.maxBrakeTemp = 260.0;
  va.minBrakePad = 0.25;
  va.braking = 0.6;
  va.coolantTemp = 112.0;
  va.fanHealth = 1.0;

  // First call creates the entire continuous DSP graph
  sc.updateVehicle(ctx, master, va, 0.016);
  assert(sc.ready());
  const int nodesAfterInit = audioNative::created(ctx);
  assert(nodesAfterInit > 45);

  // Render real stereo PCM through native WebAudio mixer and verify non-zero audible W8 output
  const double rms = renderAndCheckRms(2048);
  assert(rms > 0.0005);

  // Steady-state frames with no transient events create ZERO new WebAudio nodes
  va.wiperLevel = 0;
  for (int i = 0; i < 30; i++) {
    plat::native::advance(16);
    sc.updateVehicle(ctx, master, va, 0.016);
  }
  assert(audioNative::created(ctx) == nodesAfterInit);

  // Gear shift + handbrake + seatbelt + sharp throttle lift (burble + turbo BOV) spawn one-shot foley cleanly
  va.gear = 4;
  va.handbrake = true;
  va.seatbelt = true;
  va.load = 0.02;
  plat::native::advance(50);
  sc.updateVehicle(ctx, master, va, 0.05);
  assert(audioNative::created(ctx) > nodesAfterInit);

  // Door foley & PCM sanity
  const int beforeDoor = audioNative::created(ctx);
  sc.playDoor(true, false);
  sc.playDoor(false, true);
  assert(audioNative::created(ctx) > beforeDoor);
  renderAndCheckRms(1024);
}

void testCraneHydraulicAndTowerElectric() {
  GameAudio ga;
  ga.start();
  Soundscape300 sc;
  const AudioContext ctx = ga.context();
  const GainNode master = ga.masterGain();

  // Mobile crane hydraulic pumping, boom luffing, telescoping, hoisting & slewing
  CraneAudio300 ca;
  ca.active = true;
  ca.isTower = false;
  ca.inside = true;
  ca.slewCmd = 0.7;
  ca.hoistCmd = 0.8;
  ca.boomCmd = 0.6;
  ca.teleCmd = 0.5;
  ca.outriggerAct = 0.8;
  ca.loadTensionKn = 95.0;
  ca.lmiRatio = 0.88;
  ca.padsDown = false;
  sc.updateCrane(ctx, master, ca, 0.016);
  const int baseNodes = audioNative::created(ctx);

  // Steady operation creates zero nodes & outputs real hydraulic PCM
  for (int i = 0; i < 15; i++) {
    plat::native::advance(16);
    sc.updateCrane(ctx, master, ca, 0.016);
  }
  assert(audioNative::created(ctx) == baseNodes);
  assert(renderAndCheckRms(1024) > 0.0002);

  // Outrigger touchdown + winch stop brake clunk + rigging hook + cargo hit + LMI alarm
  ca.padsDown = true;
  ca.hoistCmd = 0.0;
  plat::native::advance(50);
  sc.updateCrane(ctx, master, ca, 0.05);
  const int afterTouchdown = audioNative::created(ctx);
  assert(afterTouchdown > baseNodes);

  sc.playCraneHook(true);
  sc.playCraneHook(false);
  sc.playCraneCargoHit(1.1);
  sc.playCraneLmiAlarm(false);
  sc.playCraneLmiAlarm(true);
  assert(audioNative::created(ctx) > afterTouchdown + 15);
  renderAndCheckRms(1024);

  // Tower crane 3-phase electric drive + contactor snap
  CraneAudio300 tc;
  tc.active = true;
  tc.isTower = true;
  tc.hoistCmd = 0.0;
  sc.updateCrane(ctx, master, tc, 0.016);
  const int beforeContactor = audioNative::created(ctx);
  tc.hoistCmd = 0.9;
  tc.teleCmd = 0.6;
  plat::native::advance(50);
  sc.updateCrane(ctx, master, tc, 0.05);
  assert(audioNative::created(ctx) > beforeContactor);

  tc.active = false;
  sc.updateCrane(ctx, master, tc, 0.016);
}

void testDestructionOffroadAndTraffic() {
  GameAudio ga;
  ga.start();
  Soundscape300 sc;
  const AudioContext ctx = ga.context();
  const GainNode master = ga.masterGain();
  sc.ensureReady(ctx, master);

  // 250 km/h (~69.4 m/s) multi-layer impact with shattering glass + debris + coolant burst
  const int beforeCrash = audioNative::created(ctx);
  sc.playImpact(69.4, true, true, -0.4);
  assert(audioNative::created(ctx) > beforeCrash + 25);
  assert(renderAndCheckRms(2048) > 0.001);

  // Off-road mud, water wading, snow, river ice crack, winch ratchet & diff-lock
  OffroadAudio300 oa;
  oa.active = true;
  oa.surface = 1;  // Mud
  oa.speed = 4.5;
  oa.wheelSlip = 0.7;
  oa.rutDepth = 0.28;
  oa.waterDepth = 0.45;
  oa.winchAttached = true;
  oa.winchTensionN = 22000.0;
  oa.diffLock = false;
  sc.updateOffroad(ctx, master, oa, 0.016);
  const int beforeOffEvents = audioNative::created(ctx);
  oa.diffLock = true;
  oa.lowRange = true;
  sc.updateOffroad(ctx, master, oa, 0.25);  // triggers diff-lock + low-range + winch ratchet click
  sc.playIceCrack(1.0);
  assert(audioNative::created(ctx) > beforeOffEvents + 10);

  // 3D stereo Doppler AI traffic pass-by (steady state = zero allocations!)
  std::vector<MockCar> cars = {
      {1, 10.0, -5.0, 0.0, 18.0, 4.5},
      {2, -12.0, 8.0, 3.14, 24.0, 12.0},
      {3, 4.0, 22.0, 1.57, 14.0, 4.6},
      {4, 40.0, 35.0, 0.5, 20.0, 4.5},
  };
  MockEar ear;
  sc.updateTraffic(ctx, master, cars, ear, false, 0.0, -10.0);
  const int beforeTraffic = audioNative::created(ctx);
  for (int i = 0; i < 10; i++) {
    plat::native::advance(16);
    sc.updateTraffic(ctx, master, cars, ear, true, 0.0, -10.0);
  }
  assert(audioNative::created(ctx) == beforeTraffic);
  renderAndCheckRms(1024);

  // NaN resilience & silence()
  const double nan = std::numeric_limits<double>::quiet_NaN();
  VehicleAudio300 badV;
  badV.rpm = nan;
  badV.load = nan;
  badV.speed = nan;
  badV.maxBrakeTemp = nan;
  badV.coolantTemp = nan;
  badV.rain = nan;
  sc.updateVehicle(ctx, master, badV, 0.016);
  sc.playImpact(nan, false, false, nan);
  sc.silence();
}

}  // namespace

int main() {
  testVehicleW8ExhaustAndWear();
  testCraneHydraulicAndTowerElectric();
  testDestructionOffroadAndTraffic();
  std::printf("audio_soundscape300_test: ok\n");
  return 0;
}
