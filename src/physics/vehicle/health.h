// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 3.0.0 (Pillar 7 & User Roadmap): Mechanical component wear, health, thermal simulation,
 * and structural collision damage zones.
 *
 * Simulates:
 *  - Tyres (4 corners): tread wear, carcass temperature, punctures / blowouts
 *  - Engine oil: oil level (leaks on sump/front impact), oil degradation, temperature, pressure
 *  - Clutch: friction-disc wear, thermal fade on sustained slipping / launches
 *  - Brakes (4 corners): pad wear, rotor temperature, thermal brake fade
 *  - Cooling system: radiator integrity, electric cooling fan integrity (damaged fan ->
 *    insufficient low-speed cooling -> coolant overheat -> steam -> limp mode -> thermal stall)
 *  - Structural & suspension damage: 9 body crush zones (FL/FC/FR/L/R/RL/RC/RR/Roof),
 *    per-corner control-arm bend (camber/toe + steering pull) & detached wheels, cracked glass,
 *    and ruptured fluid reservoirs (coolant / oil puddles).
 */
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "physics/pe_jbeam.h"

namespace fs {

class Vehicle;

/** Live physics modifiers fed from VehicleHealth into Vehicle::step() (inert when undamaged). */
struct VehicleHealthModifiers {
  std::array<double, 4> tyreGripMul{1, 1, 1, 1};
  std::array<double, 4> tyreRollingMul{1, 1, 1, 1};
  std::array<double, 4> brakeMul{1, 1, 1, 1};
  std::array<double, 4> springMul{1, 1, 1, 1};
  std::array<bool, 4> wheelDetached{false, false, false, false};
  double steerPull = 0.0;       // rad permanent pull from bent front control arm / flat tyre
  double engineTorqueMul = 1.0; // drops in thermal limp / oil starvation / severe engine damage
  double clutchMul = 1.0;       // drops with clutch wear or thermal fade
  bool forceStall = false;      // seized / thermally shut down engine
};

struct VehicleHealth {
  // --- 4-corner tyres ---
  std::array<double, 4> tyreWear{0, 0, 0, 0};     // 0 = fresh, 1 = bald/destroyed
  std::array<double, 4> tyreTemp{32, 32, 32, 32}; // °C (optimal ~45..85, overheat >115)
  std::array<bool, 4> tyreBlown{false, false, false, false};

  // --- Engine oil ---
  double oilLevel = 1.0;        // 0..1 (leaks when oilPanHealth < 0.6)
  double oilHealth = 1.0;       // 0..1 (degrades with mileage & overheat)
  double oilTemp = 82.0;        // °C (normal 85..105, danger >130)
  double oilPanHealth = 1.0;    // 0..1

  // --- Clutch ---
  double clutchWear = 0.0;      // 0 = new, 1 = worn out
  double clutchTemp = 45.0;     // °C (>240 °C causes fade/slip)

  // --- Brakes (4 corners) ---
  std::array<double, 4> brakePad{1, 1, 1, 1};        // 1 = full pad, 0 = metal-on-metal
  std::array<double, 4> brakeTemp{35, 35, 35, 35};   // °C (>380 °C causes fade)

  // --- Cooling system & engine ---
  double radiatorHealth = 1.0;  // 0..1 (damaged on front impact -> coolant leak + reduced heat rejection)
  double fanHealth = 1.0;       // 0..1 (damaged fan -> collapses low-speed/idle cooling -> overheat!)
  double coolantLevel = 1.0;    // 0..1
  double coolantTemp = 86.0;    // °C (normal ~90, warn >105, steam >108, limp >115, stall >126)
  double engineHealth = 1.0;    // 0..1
  double fanAngle = 0.0;        // rad (spinning radiator fan angle for visuals)

  // --- Structural body crush zones (0 = intact, 1 = severely crushed) ---
  // Order: 0=FL, 1=FC, 2=FR, 3=Left, 4=Right, 5=RL, 6=RC, 7=RR, 8=Roof
  std::array<double, 9> zoneCrush{0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::array<double, 4> suspBend{0, 0, 0, 0};        // 0..1 bent control arm / strut per corner
  std::array<double, 4> wheelCamberRad{0, 0, 0, 0};  // rad bent wheel camber from JBeam strut/rail displacement
  std::array<double, 4> wheelToeRad{0, 0, 0, 0};     // rad bent wheel toe from JBeam rail pushback
  std::array<double, 4> wheelDamage{0, 0, 0, 0};     // 0..1 combined corner wheel/suspension damage
  std::array<bool, 4> wheelDetached{false, false, false, false};
  std::array<bool, 4> lampKilled{false, false, false, false};  // 0=FL, 1=FR, 2=RL, 3=RR broken corner lamp
  double wheelWobblePhase = 0.0;                     // rad wheel-rotation phase driving bent-wheel steer wobble
  double windscreenCrack = 0.0;                      // 0..1
  bool airbagDeployed = false;                       // deployed driver steering-wheel SRS airbag (>35 km/h frontal)
  bool fluidLeakCoolant = false;
  bool fluidLeakOil = false;

  // --- Crash telemetry (useful for Crash-Test mode & HUD) ---
  double peakG = 0.0;
  double maxCrushCm = 0.0;
  double lastImpactKmh = 0.0;
  double totalDamage = 0.0;     // 0..1 aggregate vehicle integrity loss
  bool engineOverheatWarn = false;
  bool brakeFadeWarn = false;
  bool oilWarn = false;

  /** Restore every component, temperature, fluid level, suspension corner, and body zone to factory new. */
  void repairAll();
  /** Alias for `repairAll()` used when switching `damageMode` to `"off"`. */
  void reset() { repairAll(); }

  /** Subsystem workshop repairs (3.0.0 Vehicle Health & Diagnostics GUI). */
  void repairTyres();
  void repairBrakes();
  void repairClutch();
  void repairCoolingAndOil();
  void repairBodyAndSuspension();

  /** Recompute aggregate damage and warning flags after partial repairs or state mutations. */
  void recomputeSummary();

  /** Apply a localized impact (from scenery, traffic, oncoming obstacle, or rollover) and update damage/broken parts. */
  void applyImpact(const LocalImpact& imp, double vehicleLength = 4.6, double vehicleWidth = 1.78, double vehicleHeight = 1.46);

  /** Advance thermal simulation (coolant/fan/radiator, oil, brakes, clutch, tyres) and mechanical wear by `dt` seconds. */
  void step(const Vehicle& v, double brakePedal, double throttlePedal, double dt, double ambientC = 20.0);

  /** Compute live physics modifiers for `Vehicle::step()`. */
  VehicleHealthModifiers modifiers() const;

  /** Concise human-readable list of active warnings / broken components (for HUD & crash-test telemetry). */
  std::vector<std::string> activeAlerts() const;
};

}  // namespace fs
