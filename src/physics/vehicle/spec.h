// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/sim/vehicle/spec.ts @ v1.7.7
/**
 * @file src/sim/vehicle/spec.h
 * @brief Baseline road-vehicle physics specifications (`COMPACT_CAR`, `TRUCK`)
 *        and engine power-scaling utilities.
 *
 * Serves as the foundation for all other road-vehicle presets:
 *  - `sim/vehicle/fleet.h` derives `BUS`, `LIGHT_TRUCK`, `MINIBUS`, `TRACTOR`,
 *    and `MOTORCYCLE` from `TRUCK` and `COMPACT_CAR`.
 *  - `sim/vehicle/carmodels.cpp` scales `COMPACT_CAR` suspension, brake, and
 *    inertia baselines to 1990s European passenger car data sheets.
 *  - `src/game/vehicles.cpp` invokes `withPower()`, `atPower()`, and
 *    `peakPowerPs()` when constructing player vehicle specs from user settings.
 */
#pragma once

#include "physics/vehicle/types.h"

namespace fs {

/**
 * A typical driving-school compact hatchback: front-wheel drive, 1.5 l turbo
 * petrol (~110 kW, 250 N·m), 6-speed manual, ~1.3 t.  Generic on purpose –
 * no real model is reproduced.
 */
inline const VehicleSpec COMPACT_CAR = {
    .name = "Kompaktwagen 1.5 Benzin, 6-Gang",
    .mass = 1375,
    .inertia = {1900, 2000, 500},
    .wheelbase = 2.63,
    .track = 1.54,
    .cgHeight = 0.54,
    .cgToFront = 1.052,  // 60 % of the weight on the front axle
    .wheelRadius = 0.316,
    .wheelInertia = 1.1,

    // ride frequencies ≈ 1.35 Hz front / 1.5 Hz rear, damping ratio ≈ 0.33
    .springRate = {29600, 24400},
    .damperBump = {1700, 1250},
    .damperRebound = {3000, 2250},
    .antiRoll = {14000, 7000},
    .travel = 0.24,

    .muPeak = 1.05,
    .slipRatioPeak = 0.11,
    .slipAnglePeak = 0.13,
    .loadSensitivity = 0.1,
    .relaxLong = 0.15,
    .relaxLat = 0.32,
    .rollingResistance = 0.011,

    .torqueCurve =
        {
            {0, 60},
            {500, 110},
            {800, 145},
            {1000, 172},
            {1300, 216},
            {1500, 250},
            {3500, 250},
            {4500, 236},
            {5000, 216},
            {5500, 195},
            {6000, 176},
            {6500, 150},
            {7000, 90},
            {7500, 0},
        },
    .idleRpm = 800,
    .limiterRpm = 6500,
    .stallRpm = 400,
    .engineInertia = 0.16,
    .engineFriction = {14, 0.0085},

    .transmission = "manual",
    .gearRatios = {3.77, 2.09, 1.32, 0.98, 0.78, 0.64},
    .reverseRatio = 3.6,
    .finalDrive = 3.65,
    .clutchTorque = 420,
    .drivelineEfficiency = 0.92,
    .autoClutch = false,

    .brakeTorque = 5200,
    .brakeBiasFront = 0.68,
    .handbrakeTorque = 2800,
    .abs = true,

    .steeringRatio = 14.5,
    .maxWheelAngle = 0.576,

    .dragArea = 0.65,
};

/** Same car with the clutch operated automatically (keyboard-friendly). */
inline const VehicleSpec COMPACT_CAR_AUTOCLUTCH = [] {
  VehicleSpec s = COMPACT_CAR;
  s.name = "Kompaktwagen, Kupplungshilfe";
  s.autoClutch = true;
  return s;
}();

/** Same car with an automatic gearbox (licence code B197 / automatic training). */
inline const VehicleSpec COMPACT_CAR_AUTOMATIC = [] {
  VehicleSpec s = COMPACT_CAR;
  s.name = "Kompaktwagen 1.5 Benzin, Automatik";
  s.transmission = "automatic";
  s.gearRatios = {3.9, 2.3, 1.45, 1.05, 0.82, 0.66};
  // torque converter, pump and planetary sets cost a little more
  s.drivelineEfficiency = 0.87;
  return s;
}();

/**
 * Rated peak power of the baseline `COMPACT_CAR` engine in metric horsepower
 * (PS; `150 PS ≈ 110.3 kW`, `1 PS = 735.5 W`).
 */
inline constexpr double BASE_POWER_PS = 150;

/**
 * Scales a `COMPACT_CAR`-derived specification to a target engine power (`ps`).
 *
 * Uses `k = ps / BASE_POWER_PS` relative to the 150 PS baseline. Below 1900 rpm,
 * downsized engines retain a minimum low-end torque floor
 * (`low = max(k, min(1, 0.45 + 0.55 * k))`) blended linearly across
 * `1000..1900 rpm` to mimic small-turbo off-idle drivability during clutch
 * launch. Upsizes `clutchTorque` to at least `1.1 * k * base` so stronger
 * tunes do not slip the clutch.
 *
 * Callers: `src/game/vehicles.cpp` (class-B compact car).
 */
VehicleSpec withPower(const VehicleSpec& spec, double ps);

/**
 * Computes the peak mechanical power along `spec.torqueCurve` in metric
 * horsepower (PS): `max_i (T_i * rpm_i * pi / 30) / 735.5`.
 *
 * Callers: `atPower()`, `src/game/vehicles.cpp`, `src/game/game_drive.cpp`.
 */
double peakPowerPs(const VehicleSpec& spec);

/**
 * Scales any `VehicleSpec`'s engine curve to a requested rated power (`ps`),
 * normalized against its own `peakPowerPs(spec)`.
 *
 * - For stronger engines (`k > 1`), torque stays unchanged at idle (`<= 1.3 * idleRpm`)
 *   and ramps to `k` by `2.0 * idleRpm`, keeping automatic idle creep bounded so
 *   service brakes still hold the vehicle cleanly at traffic lights.
 * - Upsizes `clutchTorque` to `max(base, base * k * 1.1)`.
 * - For automatic gearboxes, scales the hydrodynamic converter capacity factor
 *   down by `min(1.0, k)` so downsized engines are not bogged down and stalled
 *   at idle, while keeping the original converter for higher-power engines.
 *
 * Callers: `carModelSpec()`, `src/game/vehicles.cpp` (trucks, buses, tractors).
 */
VehicleSpec atPower(const VehicleSpec& spec, double ps);

/**
 * A two-axle distribution truck as driving schools use it for the classes C
 * and CE: 12 t gross, 9.5 t as driven, 180 kW diesel, automated gearbox,
 * rear-wheel drive, box body.  With the centre-axle trailer of
 * src/sim/trailer.ts it is a combination of 15.7 m and 15.5 t – what the
 * regulations ask of a test vehicle for class CE (Anlage 7 FeV, 2.2.7 a).
 * Generic on purpose – no real model is reproduced.
 */
inline const VehicleSpec TRUCK = {
    .name = "Lkw 12 t mit Kofferaufbau, 180 kW, automatisiertes Getriebe",
    .mass = 9500,
    .inertia = {61000, 58000, 13000},
    .wheelbase = 4.7,
    .track = 2.04,
    .cgHeight = 1.25,
    .cgToFront = 2.82,  // 40 % of the weight on the front axle
    .wheelRadius = 0.49,
    .wheelInertia = 16,

    // ride frequencies ≈ 1.5 Hz front / 1.6 Hz rear
    .springRate = {168000, 288000},
    .damperBump = {9000, 14000},
    .damperRebound = {16000, 24000},
    .antiRoll = {120000, 90000},
    .travel = 0.26,

    .muPeak = 0.78,
    .slipRatioPeak = 0.12,
    .slipAnglePeak = 0.12,
    .loadSensitivity = 0.08,
    .relaxLong = 0.3,
    .relaxLat = 0.6,
    .rollingResistance = 0.008,

    // a diesel: all its torque between 1100 and 1600 rpm, nothing above 2600
    .torqueCurve =
        {
            {0, 300},
            {500, 620},
            {600, 760},
            {900, 960},
            {1100, 1050},
            {1600, 1050},
            {1900, 950},
            {2200, 800},
            {2400, 600},
            {2600, 0},
        },
    .idleRpm = 600,
    .limiterRpm = 2400,
    .stallRpm = 300,
    .engineInertia = 1.3,
    .engineFriction = {70, 0.07},

    .transmission = "automatic",
    .gearRatios = {9.3, 6.5, 4.6, 3.3, 2.3, 1.6, 1.15, 0.8},
    .reverseRatio = 8.9,
    .finalDrive = 3.7,
    .clutchTorque = 2600,
    .drivelineEfficiency = 0.9,
    .autoClutch = false,

    .brakeTorque = 40000,
    .brakeBiasFront = 0.55,
    .handbrakeTorque = 36000,
    .abs = true,

    .steeringRatio = 20,
    .maxWheelAngle = 0.72,

    .dragArea = 5.8,

    .rearDrive = true,
    .length = 8.2,
    .width = 2.5,
    .bodyPoints = std::vector<std::array<double, 3>>{
        {-1.25, 0.6, -3.75},
        {1.25, 0.6, -3.75},
        {-1.25, 0.6, 4.45},
        {1.25, 0.6, 4.45},
        {-1.2, 3.0, -3.7},
        {1.2, 3.0, -3.7},
        {-1.25, 3.6, -1.7},
        {1.25, 3.6, -1.7},
        {-1.25, 3.6, 4.45},
        {1.25, 3.6, 4.45},
    },
    // (the kick-down limit lies below the full-throttle shift point, or the gearbox would hunt)
    .auto_ = VehicleSpec::Auto{.up = {1250, 2000}, .down = {850, 1250}, .kickdownRpm = 1750, .lockOmega = 85, .converter = 0.05},
};

/**
 * Geometry of a tow vehicle's trailer drawbar coupling point relative to the
 * rear axle and ground plane (m).
 *
 * Consumed by `Trailer::hitchWorld()` (`src/sim/trailer.cpp`) to place the
 * drawbar joint in world space and by `src/render/truck.cpp` to position the
 * physical coupling jaw and trailer drawbar beam.
 */
struct TruckHitch {
  /** Longitudinal overhang rearward from the rear axle centreline (m, +Z body). */
  double behindRearAxle;
  /** Vertical elevation of the coupling pin above the rest ground plane (m, +Y). */
  double height;
};
/** Standard Class-CE 12 t distribution truck hitch geometry (1.70 m aft, 0.85 m high). */
inline constexpr TruckHitch TRUCK_HITCH = {.behindRearAxle = 1.7, .height = 0.85};

}  // namespace fs
