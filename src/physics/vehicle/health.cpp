// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/vehicle/health.h"

#include <algorithm>
#include <cmath>

#include "physics/vehicle/vehicle.h"

namespace fs {

namespace {

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

}  // namespace

void VehicleHealth::recomputeSummary() {
  double maxZ = 0.0;
  double sumZ = 0.0;
  for (double z : zoneCrush) {
    maxZ = std::max(maxZ, z);
    sumZ += z;
  }
  maxCrushCm = maxZ * 68.0;
  totalDamage = clamp01((sumZ / 4.2) + (1.0 - engineHealth) * 0.35);
  engineOverheatWarn = coolantTemp > 106.0;
  bool anyFade = false;
  for (double bt : brakeTemp) {
    if (bt > 380.0) anyFade = true;
  }
  brakeFadeWarn = anyFade;
  oilWarn = oilLevel < 0.35 || oilTemp > 128.0 || oilHealth < 0.25;
}

void VehicleHealth::repairTyres() {
  tyreWear = {0, 0, 0, 0};
  tyreTemp = {34, 34, 34, 34};
  tyreBlown = {false, false, false, false};
  wheelDetached = {false, false, false, false};
  recomputeSummary();
}

void VehicleHealth::repairBrakes() {
  brakePad = {1, 1, 1, 1};
  brakeTemp = {38, 38, 38, 38};
  brakeFadeWarn = false;
  recomputeSummary();
}

void VehicleHealth::repairClutch() {
  clutchWear = 0.0;
  clutchTemp = 45.0;
  recomputeSummary();
}

void VehicleHealth::repairCoolingAndOil() {
  oilLevel = 1.0;
  oilHealth = 1.0;
  oilTemp = 84.0;
  oilPanHealth = 1.0;
  radiatorHealth = 1.0;
  fanHealth = 1.0;
  coolantLevel = 1.0;
  coolantTemp = 88.0;
  engineHealth = 1.0;
  fluidLeakCoolant = false;
  fluidLeakOil = false;
  engineOverheatWarn = false;
  oilWarn = false;
  recomputeSummary();
}

void VehicleHealth::repairBodyAndSuspension() {
  zoneCrush = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  suspBend = {0, 0, 0, 0};
  wheelCamberRad = {0, 0, 0, 0};
  wheelToeRad = {0, 0, 0, 0};
  wheelDamage = {0, 0, 0, 0};
  wheelDetached = {false, false, false, false};
  lampKilled = {false, false, false, false};
  wheelWobblePhase = 0.0;
  windscreenCrack = 0.0;
  airbagDeployed = false;
  peakG = 0.0;
  maxCrushCm = 0.0;
  lastImpactKmh = 0.0;
  recomputeSummary();
}

void VehicleHealth::repairAll() {
  tyreWear = {0, 0, 0, 0};
  tyreTemp = {34, 34, 34, 34};
  tyreBlown = {false, false, false, false};
  oilLevel = 1.0;
  oilHealth = 1.0;
  oilTemp = 84.0;
  oilPanHealth = 1.0;
  clutchWear = 0.0;
  clutchTemp = 45.0;
  brakePad = {1, 1, 1, 1};
  brakeTemp = {38, 38, 38, 38};
  radiatorHealth = 1.0;
  fanHealth = 1.0;
  coolantLevel = 1.0;
  coolantTemp = 88.0;
  engineHealth = 1.0;
  zoneCrush = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  suspBend = {0, 0, 0, 0};
  wheelCamberRad = {0, 0, 0, 0};
  wheelToeRad = {0, 0, 0, 0};
  wheelDamage = {0, 0, 0, 0};
  wheelDetached = {false, false, false, false};
  lampKilled = {false, false, false, false};
  wheelWobblePhase = 0.0;
  windscreenCrack = 0.0;
  airbagDeployed = false;
  fluidLeakCoolant = false;
  fluidLeakOil = false;
  peakG = 0.0;
  maxCrushCm = 0.0;
  lastImpactKmh = 0.0;
  totalDamage = 0.0;
  engineOverheatWarn = false;
  brakeFadeWarn = false;
  oilWarn = false;
}

void VehicleHealth::applyImpact(const LocalImpact& imp, double vehicleLength, double vehicleWidth, double vehicleHeight) {
  if (!(imp.speed > 1.8)) return;
  const double kmh = imp.speed * 3.6;
  lastImpactKmh = std::max(lastImpactKmh, kmh);
  // Estimate peak crash deceleration (G) from closing speed over crush pulse (shorter pulse at hyper-velocity)
  const double hyperFrac = clamp01((imp.speed - 28.0) / 55.0);
  const double pulseSec = std::clamp(0.085 - hyperFrac * 0.032, 0.052, 0.085);
  const double estG = (imp.speed / pulseSec) / 9.81;
  peakG = std::max(peakG, estG);

  const double hl = std::max(1.4, vehicleLength * 0.5);
  const double hw = std::max(0.6, vehicleWidth * 0.5);
  const double sevBase = clamp01((imp.speed - 2.0) / 24.0) * (imp.pole ? 1.35 : 1.0);
  const double sev = clamp01(sevBase);

  // Classify structural zone from local contact coordinates (+X right, +Y up, -Z forward)
  const bool front = imp.lz < -hl * 0.35;
  const bool rear = imp.lz > hl * 0.35;
  const bool left = imp.lx < -hw * 0.32;
  const bool right = imp.lx > hw * 0.32;
  const bool roof = imp.roof || imp.ly > vehicleHeight * 0.78;

  if (roof) {
    zoneCrush[8] = clamp01(zoneCrush[8] + sev * 0.85);
    windscreenCrack = clamp01(windscreenCrack + sev * 0.90);
  } else if (front) {
    if (left) zoneCrush[0] = clamp01(zoneCrush[0] + sev);
    else if (right) zoneCrush[2] = clamp01(zoneCrush[2] + sev);
    else {
      zoneCrush[1] = clamp01(zoneCrush[1] + sev);
      zoneCrush[0] = clamp01(zoneCrush[0] + sev * 0.45);
      zoneCrush[2] = clamp01(zoneCrush[2] + sev * 0.45);
    }
    // Front impacts damage radiator, electric cooling fan, oil pan & windscreen!
    const double frontFactor = (left || right) ? 0.65 : 1.0;
    if (imp.speed > 4.2) {
      fanHealth = clamp01(fanHealth - sev * 1.15 * frontFactor);
      radiatorHealth = clamp01(radiatorHealth - sev * 0.95 * frontFactor);
      if (radiatorHealth < 0.60) fluidLeakCoolant = true;
    }
    if (imp.speed > 7.5) {
      oilPanHealth = clamp01(oilPanHealth - sev * 0.75 * frontFactor);
      if (oilPanHealth < 0.65) fluidLeakOil = true;
      engineHealth = clamp01(engineHealth - sev * 0.62 * frontFactor);
      windscreenCrack = clamp01(windscreenCrack + sev * 0.72);
    }
    if (imp.speed > 9.72) {  // > 35 km/h frontal crash triggers driver SRS steering-wheel airbag
      airbagDeployed = true;
    }
  } else if (rear) {
    if (left) zoneCrush[5] = clamp01(zoneCrush[5] + sev);
    else if (right) zoneCrush[7] = clamp01(zoneCrush[7] + sev);
    else {
      zoneCrush[6] = clamp01(zoneCrush[6] + sev);
      zoneCrush[5] = clamp01(zoneCrush[5] + sev * 0.4);
      zoneCrush[7] = clamp01(zoneCrush[7] + sev * 0.4);
    }
  } else {
    // Side impact
    if (imp.lx < 0) zoneCrush[3] = clamp01(zoneCrush[3] + sev);
    else zoneCrush[4] = clamp01(zoneCrush[4] + sev);
    if (imp.speed > 7.0) windscreenCrack = clamp01(windscreenCrack + sev * 0.48);
  }

  // Per-corner wheel & suspension arm damage (FL=0, FR=1, RL=2, RR=3)
  const std::array<std::array<double, 2>, 4> cornerXZ = {{
      {-hw * 0.85, -hl * 0.58},
      {hw * 0.85, -hl * 0.58},
      {-hw * 0.85, hl * 0.58},
      {hw * 0.85, hl * 0.58},
  }};
  const double reach = 1.15 + hyperFrac * 2.40;
  for (int i = 0; i < 4; i++) {
    const double d = std::hypot(imp.lx - cornerXZ[static_cast<size_t>(i)][0], imp.lz - cornerXZ[static_cast<size_t>(i)][1]);
    if (d < reach && !roof) {
      const double prox = clamp01(1.0 - d / reach);
      const double cSev = sev * (0.45 + 0.55 * prox);
      if (imp.speed > 5.0) suspBend[static_cast<size_t>(i)] = clamp01(suspBend[static_cast<size_t>(i)] + cSev * 0.85);
      if (imp.speed > 16.5 && prox > 0.45) tyreBlown[static_cast<size_t>(i)] = true;
      if ((imp.speed > 18.0 && suspBend[static_cast<size_t>(i)] > 0.72 && d < 1.15) ||
          (imp.speed >= 36.0 && i < 2 && front) ||
          (imp.speed >= 36.0 && i >= 2 && rear)) {
        wheelDetached[static_cast<size_t>(i)] = true;
        tyreBlown[static_cast<size_t>(i)] = true;
      }
    }
  }

  // Aggregate crush & integrity metrics
  double maxZ = 0.0, sumZ = 0.0;
  for (double z : zoneCrush) {
    maxZ = std::max(maxZ, z);
    sumZ += z;
  }
  maxCrushCm = std::max(maxCrushCm, maxZ * 68.0);
  totalDamage = clamp01((sumZ / 4.2) + (1.0 - engineHealth) * 0.35);
}

void VehicleHealth::step(const Vehicle& v, double brakePedal, double throttlePedal, double dt, double ambientC) {
  const double h = std::clamp(dt, 0.0, 0.1);
  if (h <= 0.0) return;
  const double spd = std::abs(v.speed);
  const double rpmNorm = clamp01(v.rpm / std::max(1000.0, v.spec.limiterRpm));

  // --- 1. Tyres (wear + heat + blowout) & bent-wheel wobble phase ---
  const double frontOmega = 0.5 * (std::abs(v.wheels[0].omega) + std::abs(v.wheels[1].omega));
  if (frontOmega > 0.05) wheelWobblePhase += frontOmega * h;
  for (int i = 0; i < 4; i++) {
    const WheelState& wh = v.wheels[static_cast<size_t>(i)];
    if (wheelDetached[static_cast<size_t>(i)]) continue;
    const double slip = wh.contact ? (wh.skid + std::abs(wh.slipRatio) * 0.35 + std::abs(wh.slipAngle) * 0.25) : 0.0;
    const double heatIn = (slip * 18.0 + spd * 0.08) * (wh.contact ? 1.0 : 0.0);
    const double coolOut = (tyreTemp[static_cast<size_t>(i)] - ambientC) * (0.04 + spd * 0.008);
    tyreTemp[static_cast<size_t>(i)] = std::clamp(tyreTemp[static_cast<size_t>(i)] + (heatIn - coolOut) * h, ambientC, 165.0);
    // Wear grows slowly in normal driving, rapidly during burnouts / drifts / locking
    const double wearRate = (spd * 1.4e-6) + (slip * slip * 0.0042) * (tyreTemp[static_cast<size_t>(i)] > 105.0 ? 2.2 : 1.0);
    tyreWear[static_cast<size_t>(i)] = clamp01(tyreWear[static_cast<size_t>(i)] + wearRate * h);
    if (tyreWear[static_cast<size_t>(i)] >= 0.995) tyreBlown[static_cast<size_t>(i)] = true;
  }

  // --- 2. Brakes (pad wear + rotor heat + airflow cooling -> fade above 380 °C) ---
  bool anyFade = false;
  for (int i = 0; i < 4; i++) {
    const WheelState& wh = v.wheels[static_cast<size_t>(i)];
    const double bias = (i < 2) ? v.spec.brakeBiasFront : (1.0 - v.spec.brakeBiasFront);
    const double wheelSpd = std::abs(wh.omega) * v.spec.wheelRadius;
    const double brkPower = clamp01(brakePedal) * bias * wheelSpd * 3.8;
    const double coolRate = (brakeTemp[static_cast<size_t>(i)] - ambientC) * (0.025 + spd * 0.011);
    brakeTemp[static_cast<size_t>(i)] = std::clamp(brakeTemp[static_cast<size_t>(i)] + (brkPower - coolRate) * h, ambientC, 760.0);
    brakePad[static_cast<size_t>(i)] = clamp01(brakePad[static_cast<size_t>(i)] - brkPower * 2.4e-5 * h);
    if (brakeTemp[static_cast<size_t>(i)] > 380.0) anyFade = true;
  }
  brakeFadeWarn = anyFade;

  // --- 3. Clutch (slip heating & disc wear) ---
  const bool manual = v.spec.transmission != "automatic";
  const bool slipping = manual && v.engineRunning && v.gear != 0 && v.clutchLock > 0.1 && v.clutchLock < 0.95;
  const double clutchHeatIn = slipping ? (22.0 + 38.0 * clamp01(throttlePedal) * rpmNorm) : 0.0;
  const double clutchCool = (clutchTemp - ambientC) * (0.035 + spd * 0.004);
  clutchTemp = std::clamp(clutchTemp + (clutchHeatIn - clutchCool) * h, ambientC, 420.0);
  if (slipping) {
    const double wearScale = clutchTemp > 220.0 ? 2.8 : 1.0;
    clutchWear = clamp01(clutchWear + (0.0018 + 0.0045 * clamp01(throttlePedal)) * wearScale * h);
  }

  // --- 4. Cooling System (Radiator + Cooling Fan + Coolant Leak) & Engine Oil ---
  if (fluidLeakCoolant || radiatorHealth < 0.58) {
    const double leakRate = (1.0 - radiatorHealth) * 0.032;
    coolantLevel = clamp01(coolantLevel - leakRate * h);
  }
  if (fluidLeakOil || oilPanHealth < 0.62) {
    const double leakRate = (1.0 - oilPanHealth) * 0.028;
    oilLevel = clamp01(oilLevel - leakRate * h);
  }

  // Engine thermal generation (idle + load + RPM + extra friction when oil is low).
  // Calibrated to realistic coolant thermal inertia so a healthy cooling system
  // holds ~89-96 C even under sustained full throttle, while a damaged fan / radiator
  // or coolant leak steadily overheats into limp mode (>115 C) and stall (127 C).
  const double oilStarve = oilLevel < 0.30 ? (1.0 + (0.30 - oilLevel) * 6.0) : 1.0;
  const double heatGen = v.engineRunning ? ((1.35 + 2.20 * v.engineLoad + 1.05 * rpmNorm) * oilStarve) : 0.0;

  // Cooling capacity:
  //  - Thermostat opens smoothly across 85..96 C
  //  - Airflow (ram air) scales with forward speed (cools on open road even if fan died)
  //  - Electric radiator fan ramps in smoothly above 90 C when healthy
  //  - If fanHealth is damaged on collision, idling or slow driving causes steady overheating!
  const double thermoOpen = clamp01((coolantTemp - 85.0) / 11.0);
  const double ramAir = std::min(1.0, spd / 20.0);  // full ram air by ~72 km/h
  const double fanDemand = clamp01((coolantTemp - 90.0) / 7.0);
  const double fanActive = v.engineRunning ? (fanDemand * fanHealth) : 0.0;
  if (fanActive > 0.05) fanAngle += h * (28.0 * fanActive);

  // Total heat rejection scales with radiator integrity & remaining coolant volume
  const double coolEff =
      (0.14 + 0.86 * thermoOpen * (0.10 + ramAir * 0.78 + fanActive * 0.90)) * (0.12 + 0.88 * radiatorHealth) * (0.10 + 0.90 * coolantLevel);
  const double heatReject = (coolantTemp - ambientC) * coolEff * 0.068;
  coolantTemp = std::clamp(coolantTemp + (heatGen - heatReject) * h, ambientC, 142.0);

  // Oil temperature tracks coolant + high-RPM load + low-oil friction spike
  const double oilTarget = v.engineRunning ? (coolantTemp + 6.0 + 18.0 * v.engineLoad * rpmNorm + (1.0 - oilLevel) * 32.0) : ambientC;
  oilTemp += (oilTarget - oilTemp) * std::min(1.0, h * (v.engineRunning ? 0.14 : 0.04));

  // Chronic overheat or oil starvation degrades engine & oil health
  if (v.engineRunning) {
    if (coolantTemp > 112.0) {
      const double excess = (coolantTemp - 112.0) / 20.0;
      engineHealth = clamp01(engineHealth - excess * 0.018 * h);
      oilHealth = clamp01(oilHealth - excess * 0.012 * h);
    }
    if (oilLevel < 0.22) {
      engineHealth = clamp01(engineHealth - (0.22 - oilLevel) * 0.14 * h);
    }
  }

  engineOverheatWarn = coolantTemp > 106.0;
  oilWarn = oilLevel < 0.35 || oilTemp > 128.0 || oilHealth < 0.25;
}

VehicleHealthModifiers VehicleHealth::modifiers() const {
  VehicleHealthModifiers m;
  double pull = 0.0;
  for (int i = 0; i < 4; i++) {
    const size_t idx = static_cast<size_t>(i);
    m.wheelDetached[idx] = wheelDetached[idx];
    // Tyre grip: fresh = 1.0, worn -> 0.72, overheated -> 0.82, blown -> 0.32
    double grip = 1.0 - tyreWear[idx] * 0.28;
    if (tyreTemp[idx] > 110.0) grip *= std::max(0.76, 1.0 - (tyreTemp[idx] - 110.0) * 0.005);
    if (tyreBlown[idx]) {
      grip = 0.36;
      m.tyreRollingMul[idx] = 2.8;
    }
    m.tyreGripMul[idx] = std::clamp(grip, 0.25, 1.05);

    // Brake fade above 380 °C & worn pads
    double brk = 0.45 + 0.55 * brakePad[idx];
    if (brakeTemp[idx] > 380.0) brk *= std::max(0.38, 1.0 - (brakeTemp[idx] - 380.0) / 480.0);
    m.brakeMul[idx] = std::clamp(brk, 0.25, 1.0);

    // Bent control arm weakens corner spring & induces steering pull + wheel-rotation wobble
    const double bend = std::max(suspBend[idx], wheelDamage[idx]);
    m.springMul[idx] = std::max(0.35, 1.0 - bend * 0.55);
    const double sideSign = (i % 2 == 0) ? -1.0 : 1.0;
    if (i < 2) {
      pull += sideSign * bend * 0.12 + wheelToeRad[idx] * 0.35;
      if (bend > 0.15) {
        pull += std::sin(wheelWobblePhase + i * 1.1) * bend * 0.045;
      }
      if (tyreBlown[idx]) pull += sideSign * 0.08;
    }
  }
  m.steerPull = std::clamp(pull, -0.24, 0.24);

  // Clutch wear & thermal fade above 240 °C
  double cl = 1.0 - clutchWear * 0.65;
  if (clutchTemp > 240.0) cl *= std::max(0.35, 1.0 - (clutchTemp - 240.0) / 220.0);
  m.clutchMul = std::clamp(cl, 0.20, 1.0);

  // Engine health + thermal limp mode (> 115 °C) + thermal/mechanical shutdown
  double eng = 0.20 + 0.80 * engineHealth;
  if (coolantTemp > 115.0) eng *= std::max(0.28, 1.0 - (coolantTemp - 115.0) / 16.0);
  if (oilLevel < 0.20) eng *= 0.45;
  m.engineTorqueMul = std::clamp(eng, 0.0, 1.0);
  m.forceStall = (engineHealth < 0.08) || (coolantTemp >= 127.0) || (oilLevel < 0.04);
  return m;
}

std::vector<std::string> VehicleHealth::activeAlerts() const {
  std::vector<std::string> out;
  if (fanHealth < 0.45) out.push_back("Radiator fan damaged");
  if (radiatorHealth < 0.55) out.push_back("Radiator leaking");
  if (coolantTemp >= 126.0) out.push_back("ENGINE OVERHEATED (STALL)");
  else if (coolantTemp > 106.0) out.push_back("Coolant overheating");
  if (oilWarn) out.push_back(oilLevel < 0.35 ? "Low oil pressure / leak" : "Oil overheating");
  if (brakeFadeWarn) out.push_back("Brake fade (overheated)");
  if (clutchTemp > 240.0 || clutchWear > 0.75) out.push_back("Clutch slipping / hot");
  for (int i = 0; i < 4; i++) {
    if (wheelDetached[static_cast<size_t>(i)]) { out.push_back("Wheel detached"); break; }
    if (tyreBlown[static_cast<size_t>(i)]) { out.push_back("Tyre blowout"); break; }
  }
  for (int i = 0; i < 4; i++) {
    if (suspBend[static_cast<size_t>(i)] > 0.30 || wheelDamage[static_cast<size_t>(i)] > 0.30) {
      out.push_back("Suspension bent");
      break;
    }
  }
  if (lampKilled[0] || lampKilled[1] || lampKilled[2] || lampKilled[3]) {
    out.push_back("Exterior lamp damaged");
  }
  if (airbagDeployed) out.push_back("SRS Airbag deployed");
  if (engineHealth < 0.25) out.push_back("Engine critical");
  return out;
}

}  // namespace fs
