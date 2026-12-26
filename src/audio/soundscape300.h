// SPDX-License-Identifier: AGPL-3.0-only
/**
 * DriveSim 3.0.0 Enhanced Procedural Audio Suite (`Soundscape300`).
 *
 * Plugs cleanly into GameAudio's AudioContext & masterGain (leaving the legacy v1.7.7
 * GameAudio voice graph intact so all baseline audio tests remain unchanged) and adds
 * rich, physically driven WebAudio DSP synthesis across every major 3.0.0 pillar:
 *
 *  - Category B & Tuning realism:
 *      * Authentic 8-cylinder VW Passat B5 GP W8 4.0L (72-degree uneven bank firing) &
 *        W8 Bi-Turbo PeriodicWave harmonic voice + sport/dual/quad exhaust resonator
 *      * Overrun deceleration exhaust burble/pops & turbo blow-off valve (BOV) flutter
 *      * Mechanical gearbox shift snick, parking-brake ratchet, seatbelt buckle click,
 *        multi-layer damped door latch/slam, and cabin-vs-exterior acoustic envelope
 *      * Component wear & thermal audio: hot/worn brake squeal, electric cooling fan hum,
 *        pressurized radiator steam hiss
 *      * Weather rainfall patter (muffled inside cabin) & synchronised wiper sweeps
 *  - Dedicated Crane Audio Engine (mobile, loader & tower cranes):
 *      * Load-sensitive hydraulic axial-piston pump whine & high-pressure valve hiss
 *      * Boom telescoping / outrigger beam sliding groan & pad ground-contact thuds
 *      * Winch planetary motor whine, wire-rope tension hum & electromagnetic drum brake
 *      * Turntable slewing-ring planetary rumble
 *      * Dedicated 3-phase electric inverter & contactor audio for the tower crane
 *      * Steel chain/shackle rigging hook SFX, cargo impacts & dual-tone LMI cab buzzer
 *  - Super-Realistic Destruction & Collision Foley:
 *      * Velocity-scaled multi-layer impacts (sub-bass chassis punch, crumpling sheet-metal
 *        modal cluster, shattering automotive safety glass, bouncing debris & coolant steam)
 *  - Off-Road Voxel Mud, Water, Snow, River Ice & Winch Foley:
 *      * Wet mud squelch, wading bow-wave splash, deep snow crunch, brittle river-ice
 *        fracture cracks, loaded winch motor + steel cable ratchet & diff-lock clunk
 *  - 3D Stereo Doppler AI Traffic Pass-By (up to 3 nearest moving vehicles) & outdoor air.
 *
 * Continuous voices are constructed once on init() and modulated via setTargetAtTime()
 * with zero per-frame allocations. 100% compatible with Web/Emscripten and Native SDL.
 */
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "audio/doppler.h"
#include "platform/audio.h"

namespace fs {

/** Per-frame telemetry for Category B / road vehicles, tuning, wear, weather & cabin acoustics. */
struct VehicleAudio300 {
  double rpm = 0;
  double maxRpm = 6500;
  double load = 0;          // 0..1 throttle / engine load
  double speed = 0;         // m/s (signed or abs)
  double braking = 0;       // 0..1 brake pedal
  int gear = 0;             // -1 reverse, 0 neutral, 1..N forward
  bool automatic = false;
  bool engineRunning = false;
  bool starter = false;
  bool inside = false;      // cockpit camera
  bool doorOpen = false;    // any vehicle door open (opens cabin acoustic seal)
  bool handbrake = false;
  bool seatbelt = false;
  bool isCar = true;        // true for Category B passenger cars
  bool isHeavy = false;     // true for trucks / buses / mobile cranes
  bool onFoot = false;
  bool turboCapable = false;

  // Tuning / engine character (Pillar 10)
  std::string tuningEngine = "stock";   // 'stock'|'w8_40'|'stage1'|'stage2'|'stage3'|'w8_biturbo'
  std::string tuningExhaust = "stock";  // 'stock'|'big_single'|'dual_sport'|'quad_w8'

  // Component wear & thermal telemetry (Pillar 7)
  double maxBrakeTemp = 35.0;     // deg C
  double minBrakePad = 1.0;       // 0..1
  double coolantTemp = 86.0;      // deg C
  double fanHealth = 1.0;         // 0..1
  bool fluidLeakCoolant = false;
  double clutchSlip = 0.0;        // 0..1

  // Weather & wipers
  double rain = 0.0;              // 0..1 rain intensity
  int wiperLevel = 0;             // 0 off, 1 intermittent, 2 normal, 3 fast
};

/** Per-frame telemetry for Mobile, Loader & Tower cranes. */
struct CraneAudio300 {
  bool active = false;            // true while operating a crane
  bool isTower = false;           // true = 3-phase electric tower crane; false = diesel-hydraulic
  bool inside = false;            // operator cab camera
  double slewCmd = 0.0;           // -1..1 turntable rotation command
  double hoistCmd = 0.0;          // -1..1 winch hoist/lower command
  double boomCmd = 0.0;           // -1..1 main boom luff / inner knuckle command
  double teleCmd = 0.0;           // -1..1 telescope / trolley command
  double outriggerAct = 0.0;      // 0..1 outrigger beams / jacks / auto-level activity
  double loadTensionKn = 0.0;     // suspended rope tension in kN
  double lmiRatio = 0.0;          // 0..1.2 load moment limiter utilisation
  bool padsDown = false;          // true when outrigger pads are planted on ground
};

/** Per-frame telemetry for Mud/SnowRunner off-road mode (Pillar 8). */
struct OffroadAudio300 {
  bool active = false;
  int surface = 0;                // matches OffroadSurface enum (0=Dirt,1=Mud,2=DeepSwamp,3=DeepSnow,4=RiverBed,5=ThinIce,6=ThickIce,7=LogBridge)
  double speed = 0.0;             // m/s
  double wheelSlip = 0.0;         // 0..1 aggregate wheel slip/spin
  double rutDepth = 0.0;          // m carved rut depth
  double waterDepth = 0.0;        // m wading water depth
  bool winchAttached = false;
  double winchTensionN = 0.0;     // N active cable tension
  bool diffLock = false;
  bool lowRange = false;
  bool inside = false;
};

class Soundscape300 {
 public:
  Soundscape300();
  ~Soundscape300();
  Soundscape300(const Soundscape300&) = delete;
  Soundscape300& operator=(const Soundscape300&) = delete;

  /** Lazily attach continuous DSP graph to ctx/master (safe to call repeatedly). */
  void ensureReady(const AudioContext& ctx, const AudioNode& master);

  /** True once continuous DSP nodes have been created on a live AudioContext. */
  bool ready() const { return n_ != nullptr; }

  /** Update Category B / tuning / thermal / weather / mechanical state once per frame. */
  void updateVehicle(const AudioContext& ctx, const AudioNode& master, const VehicleAudio300& s, double dt);

  /** Update dedicated crane hydraulic / winch / slew / electric drives once per frame. */
  void updateCrane(const AudioContext& ctx, const AudioNode& master, const CraneAudio300& s, double dt);

  /** Update off-road mud / wading / snow / winch / ice state once per frame. */
  void updateOffroad(const AudioContext& ctx, const AudioNode& master, const OffroadAudio300& s, double dt);

  /** Update stereo Doppler pass-by whoosh & hum for up to 3 nearest moving AI vehicles. */
  template <class Cars, SirenEar Ear>
  void updateTraffic(const AudioContext& ctx, const AudioNode& master, const Cars& cars, const Ear& ear, bool inside, double vx = 0, double vz = 0) {
    if (!ctx || !master || ctx.state() != "running") return;
    ensureReady(ctx, master);
    if (!n_) return;
    const double ex = ear.position.x;
    const double ez = ear.position.z;
    nearTraffic_.clear();
    for (const auto& item : cars) {
      const auto& car = sirenDetail::carOf(item);
      const double spd = std::abs(car.v);
      if (spd < 1.8) continue;
      const double d = std::hypot(car.x - ex, car.z - ez);
      if (d < 68.0) {
        nearTraffic_.push_back(TrafficSample{car.x, car.z, car.yaw, car.v, car.length, d});
      }
    }
    const auto& m = ear.matrixWorld.elements;
    stepTraffic(ex, ez, m[0], m[2], inside, vx, vz);
  }

  /** Silence all continuous 3.0.0 layers immediately (when pausing / leaving drive). */
  void silence();

  // --- Rich one-shot procedural foley events ---

  /** Velocity-scaled multi-layer crash impact (chassis thump + crumpling metal + glass + debris + steam). */
  void playImpact(double speedMps, bool glassShatter = false, bool fluidRupture = false, double panX = 0.0);

  /** Mechanical gear shift snick / thud (manual H-gate clack, auto click, reverse engagement). */
  void playGearShift(int newGear, int prevGear, bool automatic);

  /** Multi-layer door latch click + heavy damped sheet-metal slam + cabin pressure thud. */
  void playDoor(bool opening, bool heavy = false);

  /** Mechanical parking brake ratchet teeth (pulling up) or release clunk (releasing). */
  void playHandbrake(bool engaged);

  /** Metallic seatbelt tongue-into-buckle double click. */
  void playSeatbelt(bool buckled);

  /** Heavy transfer-case / differential lock pneumatic-mechanical engagement clunk. */
  void playDiffLock(bool engaged);

  /** Exhaust overrun burble/pop burst (sport exhaust & W8 throttle lift). */
  void playExhaustBurble(int pops = 3, double intensity = 0.7);

  /** Turbocharger blow-off valve (BOV) / wastegate flutter. */
  void playTurboBov(double boost = 0.8);

  /** Authentic steel chain & clevis shackle hook attach/release for cranes. */
  void playCraneHook(bool attached);

  /** Heavy crane cargo touchdown / boom strike scaled by intensity (0..1.5). */
  void playCraneCargoHit(double intensity);

  /** Crane outrigger steel pad planting on asphalt or lifting off. */
  void playOutriggerPad(bool down);

  /** Electromagnetic winch drum brake clunk or electric tower-crane contactor clack. */
  void playCraneBrakeClunk(bool electricContactor = false);

  /** German crane cab LMI overload piezo alarm (warning pulse vs critical cutoff warble). */
  void playCraneLmiAlarm(bool critical);

  /** Brittle frozen-river ice fracture crack + underwater resonant groan. */
  void playIceCrack(double severity = 0.8);

 private:
  struct Nodes;
  struct TrafficSample {
    double x = 0, z = 0, yaw = 0, v = 0, length = 4.5, d = 0;
  };

  std::unique_ptr<Nodes> n_;
  std::vector<TrafficSample> nearTraffic_;

  // Stateful transition trackers (avoid spurious SFX on spawn)
  bool vehPrimed_ = false;
  int lastGear_ = 0;
  bool lastHandbrake_ = false;
  bool lastSeatbelt_ = false;
  double prevLoad_ = 0.0;
  double peakBoost_ = 0.0;
  double nextBurbleAt_ = 0.0;
  double nextBovAt_ = 0.0;
  double wiperTimer_ = 0.0;

  bool cranePrimed_ = false;
  bool lastPadsDown_ = false;
  double prevHoistAbs_ = 0.0;
  double prevCraneAct_ = 0.0;

  bool offroadPrimed_ = false;
  bool lastDiffLock_ = false;
  bool lastLowRange_ = false;
  double winchClickTimer_ = 0.0;

  uint32_t rngState_ = 0x300a0d10u;
  double rand01();

  void stepTraffic(double ex, double ez, double rxRaw, double rzRaw, bool inside, double vx, double vz);
  void playWiperSweep(bool inside);
  void burstNoise(double t, const char* filterType, double freq, double q, double level, double dur, double pan = 0.0);
  void burstTone(double t, const char* wave, double f0, double f1, double level, double dur, double pan = 0.0);
};

}  // namespace fs
