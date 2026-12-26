// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_jbeam.h"

#include <algorithm>
#include <cmath>

namespace fs {

namespace {

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

double smoothstep(double edge0, double edge1, double x) {
  if (std::abs(edge1 - edge0) < 1e-9) return x >= edge1 ? 1.0 : 0.0;
  const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

/** Deterministic high-frequency electrical short flicker waveform in [0..1]. */
double electricalFlicker(double nowSec, int corner, double dmg) {
  const double phase = nowSec * (11.5 + corner * 3.7);
  const double wave = std::sin(phase) * std::sin(phase * 2.73 + corner * 1.9) + 0.45 * std::cos(phase * 5.31);
  // Higher damage means longer dark dropouts
  const double thresh = (dmg - 0.28) * 1.4;
  return (wave > thresh) ? std::clamp(0.45 + 0.55 * (1.0 - dmg * 0.5), 0.2, 1.0) : 0.0;
}

}  // namespace

JBeamChassis::JBeamChassis() {
  initDimensions(4.68, 1.76, 1.46);
}

void JBeamChassis::initDimensions(double length, double width, double height, double massKg) {
  const double len = std::clamp(length, 2.6, 13.5);
  const double wid = std::clamp(width, 1.25, 2.75);
  const double hgt = std::clamp(height, 1.05, 4.10);
  initBounds(-wid * 0.5, wid * 0.5, 0.0, hgt, -len * 0.5, len * 0.5, massKg);
}

void JBeamChassis::initBounds(double xMin, double xMax, double yMin, double yMax, double zFront, double zRear,
                              double massKg) {
  xMin_ = std::min(xMin, xMax - 1.1);
  xMax_ = std::max(xMax, xMin + 1.1);
  yMin_ = std::max(0.0, yMin);
  yMax_ = std::max(yMin_ + 1.05, yMax);
  zFront_ = std::min(zFront, zRear - 2.2);
  zRear_ = std::max(zRear, zFront + 2.2);

  vehicleMassKg_ = std::clamp(massKg, 650.0, 26000.0);
  massScale_ = std::clamp(vehicleMassKg_ / 1520.0, 0.55, 10.0);
  // Structural stiffness scales sub-linearly with vehicle mass so Polo/Passat/Sprinter/Citaro/Actros stay rock-stable!
  stiffScale_ = (std::abs(vehicleMassKg_ - 1520.0) < 1e-3) ? 1.0 : std::clamp(std::pow(massScale_, 0.56), 0.72, 3.6);

  const double cx = 0.5 * (xMin_ + xMax_);
  const double hw = 0.5 * (xMax_ - xMin_);
  const double y0 = yMin_;
  const double H = yMax_ - yMin_;
  const double len = zRear_ - zFront_;
  cabOver_ = (H > 2.35 && len > 6.1);
  const auto zAt = [&](double u) { return zFront_ + u * len; };
  const auto yAt = [&](double v) { return y0 + v * H; };

  auto setN = [&](int id, double x, double y, double z, double mass, JBeamZone zone, double anchorK = 0.0) {
    JBeamNode& nd = nodes_[static_cast<size_t>(id)];
    nd.restPos.set(x, y, z);
    nd.anchorPos.copy(nd.restPos);
    nd.pos.copy(nd.restPos);
    nd.vel.set(0, 0, 0);
    nd.force.set(0, 0, 0);
    nd.mass = mass * massScale_;
    nd.invMass = 1.0 / std::max(1.0, nd.mass);
    nd.anchorK = anchorK * stiffScale_;
    nd.strain = 0.0;
    nd.zone = zone;
  };

  // Cab-over buses/trucks (Citaro/Actros) have steeper flat front stations; sedans/vans keep classic crumple nose
  const double uCore = cabOver_ ? 0.045 : 0.085;
  const double uRail = cabOver_ ? 0.105 : 0.205;
  const double uFw = cabOver_ ? 0.185 : 0.34;
  const double uRoofA = cabOver_ ? 0.11 : 0.44;

  // Station 0: Front bumper & crash boxes (Pralldaempfer)
  setN(JB_F_BUMP_L, cx - hw * 0.86, yAt(0.26), zAt(0.035), 14.0, JBeamZone::FrontBumper);
  setN(JB_F_BUMP_CL, cx - hw * 0.42, yAt(0.27), zAt(0.015), 18.0, JBeamZone::FrontBumper);
  setN(JB_F_BUMP_C, cx, yAt(0.28), zAt(0.008), 16.0, JBeamZone::FrontBumper);
  setN(JB_F_BUMP_CR, cx + hw * 0.42, yAt(0.27), zAt(0.015), 18.0, JBeamZone::FrontBumper);
  setN(JB_F_BUMP_R, cx + hw * 0.86, yAt(0.26), zAt(0.035), 14.0, JBeamZone::FrontBumper);

  // Station 1: Front core support / radiator crossmember & upper nose
  setN(JB_F_CORE_L, cx - hw * 0.80, yAt(0.47), zAt(uCore), 18.0, JBeamZone::FrontStructure);
  setN(JB_F_CORE_C, cx, yAt(0.47), zAt(uCore - 0.01), 22.0, JBeamZone::FrontStructure);
  setN(JB_F_CORE_R, cx + hw * 0.80, yAt(0.47), zAt(uCore), 18.0, JBeamZone::FrontStructure);

  // Station 2: Front longitudinal frame rails (Laengstraeger), engine cradle, shock towers, hood mid rib
  setN(JB_F_RAIL_L, cx - hw * 0.46, yAt(0.22), zAt(uRail), 32.0, JBeamZone::FrontStructure);
  setN(JB_F_ENG_C, cx, yAt(0.32), zAt(uRail - 0.01), 135.0, JBeamZone::FrontStructure);
  setN(JB_F_RAIL_R, cx + hw * 0.46, yAt(0.22), zAt(uRail), 32.0, JBeamZone::FrontStructure);
  setN(JB_F_STRUT_L, cx - hw * 0.78, yAt(0.54), zAt(uRail + 0.01), 28.0, JBeamZone::FrontStructure);
  setN(JB_HOOD_MID, cx, yAt(0.58), zAt(uRail - 0.02), 12.0, JBeamZone::Hood);
  setN(JB_F_STRUT_R, cx + hw * 0.78, yAt(0.54), zAt(uRail + 0.01), 28.0, JBeamZone::FrontStructure);

  // Station 3: Firewall bulkhead, A-pillar cowls, front floorpan sills
  setN(JB_FW_SILL_L, cx - hw * 0.84, yAt(0.18), zAt(uFw), 38.0, JBeamZone::Cabin, 3200.0);
  setN(JB_FW_TUNNEL, cx, yAt(0.24), zAt(uFw), 95.0, JBeamZone::Cabin, 58000.0);
  setN(JB_FW_SILL_R, cx + hw * 0.84, yAt(0.18), zAt(uFw), 38.0, JBeamZone::Cabin, 3200.0);
  setN(JB_COWL_L, cx - hw * 0.84, yAt(0.62), zAt(uFw), 26.0, JBeamZone::Cabin, 0.0);
  setN(JB_COWL_C, cx, yAt(0.64), zAt(uFw - 0.01), 32.0, JBeamZone::Cabin, 16000.0);
  setN(JB_COWL_R, cx + hw * 0.84, yAt(0.62), zAt(uFw), 26.0, JBeamZone::Cabin, 0.0);

  // Station 4: B-pillar / mid-cabin floorpan sills & beltline
  setN(JB_MID_SILL_L, cx - hw * 0.86, yAt(0.17), zAt(0.54), 36.0, JBeamZone::Cabin, 3500.0);
  setN(JB_MID_FLOOR_C, cx, yAt(0.20), zAt(0.54), 110.0, JBeamZone::Cabin, 72000.0);
  setN(JB_MID_SILL_R, cx + hw * 0.86, yAt(0.17), zAt(0.54), 36.0, JBeamZone::Cabin, 3500.0);
  setN(JB_MID_BELT_L, cx - hw * 0.88, yAt(0.63), zAt(0.54), 24.0, JBeamZone::Cabin, 2600.0);
  setN(JB_MID_BELT_R, cx + hw * 0.88, yAt(0.63), zAt(0.54), 24.0, JBeamZone::Cabin, 2600.0);

  // Station 5: Rear longitudinal rails, rear shock towers, C-pillar base
  setN(JB_R_RAIL_L, cx - hw * 0.52, yAt(0.21), zAt(0.76), 34.0, JBeamZone::RearStructure, 3800.0);
  setN(JB_R_FLOOR_C, cx, yAt(0.24), zAt(0.76), 85.0, JBeamZone::Cabin, 58000.0);
  setN(JB_R_RAIL_R, cx + hw * 0.52, yAt(0.21), zAt(0.76), 34.0, JBeamZone::RearStructure, 3800.0);
  setN(JB_R_STRUT_L, cx - hw * 0.84, yAt(0.58), zAt(0.76), 26.0, JBeamZone::RearStructure, 3000.0);
  setN(JB_R_DECK_C, cx, yAt(0.64), zAt(0.78), 28.0, JBeamZone::RearStructure, 12000.0);
  setN(JB_R_STRUT_R, cx + hw * 0.84, yAt(0.58), zAt(0.76), 26.0, JBeamZone::RearStructure, 3000.0);

  // Station 6: Rear bumper, rear crash boxes & trunk deck
  setN(JB_R_BUMP_L, cx - hw * 0.84, yAt(0.28), zAt(0.955), 14.0, JBeamZone::RearBumper);
  setN(JB_R_BUMP_C, cx, yAt(0.30), zAt(0.985), 16.0, JBeamZone::RearBumper);
  setN(JB_R_BUMP_R, cx + hw * 0.84, yAt(0.28), zAt(0.955), 14.0, JBeamZone::RearBumper);
  setN(JB_TRUNK_L, cx - hw * 0.78, yAt(0.57), zAt(0.95), 16.0, JBeamZone::RearStructure);
  setN(JB_TRUNK_C, cx, yAt(0.61), zAt(0.94), 12.0, JBeamZone::RearStructure);
  setN(JB_TRUNK_R, cx + hw * 0.78, yAt(0.57), zAt(0.95), 16.0, JBeamZone::RearStructure);

  // Roof structure: A/B/C pillars, cant rails & cross-bows
  setN(JB_ROOF_A_L, cx - hw * (cabOver_ ? 0.82 : 0.66), yAt(0.95), zAt(uRoofA), 18.0, JBeamZone::Roof);
  setN(JB_ROOF_A_C, cx, yAt(0.97), zAt(uRoofA - 0.01), 16.0, JBeamZone::Roof);
  setN(JB_ROOF_A_R, cx + hw * (cabOver_ ? 0.82 : 0.66), yAt(0.95), zAt(uRoofA), 18.0, JBeamZone::Roof);
  setN(JB_ROOF_B_L, cx - hw * (cabOver_ ? 0.82 : 0.66), yAt(0.99), zAt(0.58), 18.0, JBeamZone::Roof);
  setN(JB_ROOF_B_R, cx + hw * (cabOver_ ? 0.82 : 0.66), yAt(0.99), zAt(0.58), 18.0, JBeamZone::Roof);
  setN(JB_ROOF_C_L, cx - hw * (cabOver_ ? 0.82 : 0.66), yAt(0.93), zAt(cabOver_ ? 0.88 : 0.72), 18.0, JBeamZone::Roof);
  setN(JB_ROOF_C_R, cx + hw * (cabOver_ ? 0.82 : 0.66), yAt(0.93), zAt(cabOver_ ? 0.88 : 0.72), 18.0, JBeamZone::Roof);

  // Build ~152 structural beams connecting every load path in 3D
  beams_.clear();
  beams_.reserve(164);

  // 1. Front bumper bar & crash boxes (Pralldaempfer)
  addBeam(JB_F_BUMP_L, JB_F_BUMP_CL, 15000, 0.035, 0.06, 0.32, Vector3(0, 0, 1), 0.15, 0.50);
  addBeam(JB_F_BUMP_CL, JB_F_BUMP_C, 16000, 0.035, 0.06, 0.32, Vector3(0, 0, 1), 0.15, 0.50);
  addBeam(JB_F_BUMP_C, JB_F_BUMP_CR, 16000, 0.035, 0.06, 0.32, Vector3(0, 0, 1), 0.15, 0.50);
  addBeam(JB_F_BUMP_CR, JB_F_BUMP_R, 15000, 0.035, 0.06, 0.32, Vector3(0, 0, 1), 0.15, 0.50);
  // Bending continuity along bumper bar (pulls outer fenders inward on pole V-wrap!)
  addBeam(JB_F_BUMP_L, JB_F_BUMP_C, 8500, 0.04, 0.08, 0.45, Vector3(0, 0, 1), 0.10, 0.48);
  addBeam(JB_F_BUMP_C, JB_F_BUMP_R, 8500, 0.04, 0.08, 0.45, Vector3(0, 0, 1), 0.10, 0.48);
  addBeam(JB_F_BUMP_CL, JB_F_BUMP_CR, 11000, 0.04, 0.08, 0.40, Vector3(0, 0, 1), 0.10, 0.52);

  // Crash box tubes (Pralldaempfer) bottom out at 52% length -> transfer heavy load into rails & shock towers!
  addBeam(JB_F_BUMP_CL, JB_F_RAIL_L, 21000, 0.036, 0.060, 0.52, Vector3(-0.60, 0.80, 0), 0.45, 0.58);
  addBeam(JB_F_BUMP_CR, JB_F_RAIL_R, 21000, 0.036, 0.060, 0.52, Vector3(0.60, 0.80, 0), 0.45, 0.58);
  addBeam(JB_F_BUMP_C, JB_F_ENG_C, 16000, 0.032, 0.052, 0.42, Vector3(0, 0.65, 0), 0.25, 0.55);
  addBeam(JB_F_BUMP_L, JB_F_RAIL_L, 15000, 0.040, 0.070, 0.56, Vector3(-0.75, 0.50, 0), 0.35, 0.55);
  addBeam(JB_F_BUMP_R, JB_F_RAIL_R, 15000, 0.040, 0.070, 0.56, Vector3(0.75, 0.50, 0), 0.35, 0.55);

  // Vertical & diagonal ties from bumper to front core support / radiator crossmember
  addBeam(JB_F_BUMP_L, JB_F_CORE_L, 16000, 0.040, 0.065, 0.56);
  addBeam(JB_F_BUMP_C, JB_F_CORE_C, 16000, 0.040, 0.065, 0.56);
  addBeam(JB_F_BUMP_R, JB_F_CORE_R, 16000, 0.040, 0.065, 0.56);
  addBeam(JB_F_BUMP_CL, JB_F_CORE_L, 13000, 0.045, 0.075, 0.56);
  addBeam(JB_F_BUMP_CR, JB_F_CORE_R, 13000, 0.045, 0.075, 0.56);

  // 2. Front core support / radiator crossmember
  addBeam(JB_F_CORE_L, JB_F_CORE_C, 16000, 0.035, 0.06, 0.40, Vector3(0, 0.3, 0.9), 0.15, 0.52);
  addBeam(JB_F_CORE_C, JB_F_CORE_R, 16000, 0.035, 0.06, 0.40, Vector3(0, 0.3, 0.9), 0.15, 0.52);
  // Core support to rails, engine cradle & shock towers
  addBeam(JB_F_CORE_L, JB_F_RAIL_L, 17000, 0.045, 0.075, 0.56);
  addBeam(JB_F_CORE_R, JB_F_RAIL_R, 17000, 0.045, 0.075, 0.56);
  addBeam(JB_F_CORE_C, JB_F_ENG_C, 15000, 0.038, 0.065, 0.42);
  addBeam(JB_F_CORE_L, JB_F_STRUT_L, 19000, 0.045, 0.075, 0.58, Vector3(-0.45, 0.85, 0), 0.45, 0.58);
  addBeam(JB_F_CORE_R, JB_F_STRUT_R, 19000, 0.045, 0.075, 0.58, Vector3(0.45, 0.85, 0), 0.45, 0.58);

  // 3. Front longitudinal frame rails (Laengstraeger), shock towers & engine/subframe cradle
  addBeam(JB_F_RAIL_L, JB_FW_SILL_L, 26000, 0.045, 0.075, 0.45, Vector3(-0.62, 0.78, 0), 0.55, 0.65);
  addBeam(JB_F_RAIL_R, JB_FW_SILL_R, 26000, 0.045, 0.075, 0.45, Vector3(0.62, 0.78, 0), 0.55, 0.65);
  addBeam(JB_F_RAIL_L, JB_FW_TUNNEL, 22000, 0.050, 0.085, 0.48, Vector3(-0.4, 0.8, 0), 0.35, 0.65);
  addBeam(JB_F_RAIL_R, JB_FW_TUNNEL, 22000, 0.050, 0.085, 0.48, Vector3(0.4, 0.8, 0), 0.35, 0.65);
  addBeam(JB_F_ENG_C, JB_FW_TUNNEL, 30000, 0.060, 0.11, 0.55);
  // Subframe crossmember & engine mounts
  addBeam(JB_F_RAIL_L, JB_F_ENG_C, 22000, 0.050, 0.09, 0.52);
  addBeam(JB_F_ENG_C, JB_F_RAIL_R, 22000, 0.050, 0.09, 0.52);
  addBeam(JB_F_RAIL_L, JB_F_RAIL_R, 14000, 0.055, 0.10, 0.52);
  // Shock towers (McPherson strut domes) & upper fender aprons
  addBeam(JB_F_RAIL_L, JB_F_STRUT_L, 25000, 0.045, 0.08, 0.56, Vector3(0.8, 0.2, 0), 0.30, 0.62);
  addBeam(JB_F_RAIL_R, JB_F_STRUT_R, 25000, 0.045, 0.08, 0.56, Vector3(-0.8, 0.2, 0), 0.30, 0.62);
  addBeam(JB_F_ENG_C, JB_F_STRUT_L, 14000, 0.05, 0.09, 0.52);
  addBeam(JB_F_ENG_C, JB_F_STRUT_R, 14000, 0.05, 0.09, 0.52);
  // Fender apron pushes back A-pillar cowl cleanly on 40% offset bottom-out!
  addBeam(JB_F_STRUT_L, JB_COWL_L, 24000, 0.050, 0.085, 0.68, Vector3(-0.35, 0.92, 0), 0.45, 0.62);
  addBeam(JB_F_STRUT_R, JB_COWL_R, 24000, 0.050, 0.085, 0.68, Vector3(0.35, 0.92, 0), 0.45, 0.62);
  addBeam(JB_F_STRUT_L, JB_FW_SILL_L, 18000, 0.05, 0.09, 0.54);
  addBeam(JB_F_STRUT_R, JB_FW_SILL_R, 18000, 0.05, 0.09, 0.54);
  addBeam(JB_F_RAIL_L, JB_COWL_L, 18000, 0.05, 0.09, 0.60);
  addBeam(JB_F_RAIL_R, JB_COWL_R, 18000, 0.05, 0.09, 0.60);
  addBeam(JB_F_ENG_C, JB_COWL_C, 16000, 0.055, 0.10, 0.55);

  // 4. Hood structural ribs: nearly inextensible sheet-metal folding -> dramatic geometric upward V-tent!
  addBeam(JB_F_CORE_C, JB_HOOD_MID, 15000, 0.075, 0.028, 0.84, Vector3(0, 1.0, 0), 1.65, 0.55);
  addBeam(JB_HOOD_MID, JB_COWL_C, 15000, 0.075, 0.028, 0.84, Vector3(0, 1.0, 0), 1.65, 0.55);
  addBeam(JB_F_CORE_L, JB_HOOD_MID, 9500, 0.055, 0.035, 0.78, Vector3(0, 1.0, 0), 1.15, 0.52);
  addBeam(JB_F_CORE_R, JB_HOOD_MID, 9500, 0.055, 0.035, 0.78, Vector3(0, 1.0, 0), 1.15, 0.52);
  addBeam(JB_F_STRUT_L, JB_HOOD_MID, 5000, 0.035, 0.055, 0.48, Vector3(0, 1.0, 0), 0.45, 0.52);
  addBeam(JB_F_STRUT_R, JB_HOOD_MID, 5000, 0.035, 0.055, 0.48, Vector3(0, 1.0, 0), 0.45, 0.52);
  addBeam(JB_HOOD_MID, JB_COWL_L, 8500, 0.055, 0.035, 0.78, Vector3(0, 1.0, 0), 1.05, 0.52);
  addBeam(JB_HOOD_MID, JB_COWL_R, 8500, 0.055, 0.035, 0.78, Vector3(0, 1.0, 0), 1.05, 0.52);

  // 5. Firewall bulkhead & safety-cell floorpan sills
  addBeam(JB_FW_SILL_L, JB_FW_TUNNEL, 32000, 0.085, 0.15, 0.66);
  addBeam(JB_FW_TUNNEL, JB_FW_SILL_R, 32000, 0.085, 0.15, 0.66);
  addBeam(JB_FW_SILL_L, JB_COWL_L, 26000, 0.065, 0.12, 0.60);
  addBeam(JB_FW_TUNNEL, JB_COWL_C, 34000, 0.09, 0.16, 0.68);
  addBeam(JB_FW_SILL_R, JB_COWL_R, 26000, 0.065, 0.12, 0.60);
  addBeam(JB_COWL_L, JB_COWL_C, 22000, 0.065, 0.12, 0.62);
  addBeam(JB_COWL_C, JB_COWL_R, 22000, 0.065, 0.12, 0.62);
  addBeam(JB_FW_TUNNEL, JB_COWL_L, 20000, 0.075, 0.14, 0.62);
  addBeam(JB_FW_TUNNEL, JB_COWL_R, 20000, 0.075, 0.14, 0.62);

  // Floorpan rocker sills & central tunnel
  addBeam(JB_FW_SILL_L, JB_MID_SILL_L, 32000, 0.075, 0.14, 0.62);
  addBeam(JB_FW_TUNNEL, JB_MID_FLOOR_C, 42000, 0.11, 0.20, 0.72);
  addBeam(JB_FW_SILL_R, JB_MID_SILL_R, 32000, 0.075, 0.14, 0.62);
  addBeam(JB_MID_SILL_L, JB_MID_FLOOR_C, 24000, 0.065, 0.12, 0.56);
  addBeam(JB_MID_FLOOR_C, JB_MID_SILL_R, 24000, 0.065, 0.12, 0.56);
  addBeam(JB_FW_TUNNEL, JB_MID_SILL_L, 20000, 0.075, 0.14, 0.60);
  addBeam(JB_FW_TUNNEL, JB_MID_SILL_R, 20000, 0.075, 0.14, 0.60);

  // Rear floorpan & longitudinal sills
  addBeam(JB_MID_SILL_L, JB_R_RAIL_L, 30000, 0.075, 0.14, 0.62);
  addBeam(JB_MID_FLOOR_C, JB_R_FLOOR_C, 40000, 0.11, 0.20, 0.72);
  addBeam(JB_MID_SILL_R, JB_R_RAIL_R, 30000, 0.075, 0.14, 0.62);
  addBeam(JB_R_RAIL_L, JB_R_FLOOR_C, 28000, 0.08, 0.15, 0.65);
  addBeam(JB_R_FLOOR_C, JB_R_RAIL_R, 28000, 0.08, 0.15, 0.65);
  addBeam(JB_MID_FLOOR_C, JB_R_RAIL_L, 22000, 0.085, 0.16, 0.66);
  addBeam(JB_MID_FLOOR_C, JB_R_RAIL_R, 22000, 0.085, 0.16, 0.66);

  // 6. Door intrusion beams, B-pillars & beltline
  addBeam(JB_MID_SILL_L, JB_MID_BELT_L, 20000, 0.050, 0.095, 0.50);
  addBeam(JB_MID_SILL_R, JB_MID_BELT_R, 20000, 0.050, 0.095, 0.50);
  addBeam(JB_COWL_L, JB_MID_BELT_L, 18000, 0.048, 0.090, 0.50);
  addBeam(JB_COWL_R, JB_MID_BELT_R, 18000, 0.048, 0.090, 0.50);
  addBeam(JB_MID_BELT_L, JB_R_STRUT_L, 18000, 0.048, 0.090, 0.50);
  addBeam(JB_MID_BELT_R, JB_R_STRUT_R, 18000, 0.048, 0.090, 0.50);
  addBeam(JB_FW_SILL_L, JB_MID_BELT_L, 15000, 0.055, 0.10, 0.52);
  addBeam(JB_COWL_L, JB_MID_SILL_L, 15000, 0.055, 0.10, 0.52);
  addBeam(JB_FW_SILL_R, JB_MID_BELT_R, 15000, 0.055, 0.10, 0.52);
  addBeam(JB_COWL_R, JB_MID_SILL_R, 15000, 0.055, 0.10, 0.52);
  addBeam(JB_MID_BELT_L, JB_R_RAIL_L, 14000, 0.055, 0.10, 0.52);
  addBeam(JB_MID_BELT_R, JB_R_RAIL_R, 14000, 0.055, 0.10, 0.52);
  addBeam(JB_MID_FLOOR_C, JB_MID_BELT_L, 11000, 0.048, 0.088, 0.46);
  addBeam(JB_MID_FLOOR_C, JB_MID_BELT_R, 11000, 0.048, 0.088, 0.46);

  // 7. Rear shock towers & C-pillar base
  addBeam(JB_R_RAIL_L, JB_R_STRUT_L, 24000, 0.05, 0.09, 0.52);
  addBeam(JB_R_FLOOR_C, JB_R_DECK_C, 26000, 0.07, 0.13, 0.62);
  addBeam(JB_R_RAIL_R, JB_R_STRUT_R, 24000, 0.05, 0.09, 0.52);
  addBeam(JB_R_STRUT_L, JB_R_DECK_C, 20000, 0.06, 0.11, 0.56);
  addBeam(JB_R_DECK_C, JB_R_STRUT_R, 20000, 0.06, 0.11, 0.56);
  addBeam(JB_R_FLOOR_C, JB_R_STRUT_L, 18000, 0.06, 0.11, 0.56);
  addBeam(JB_R_FLOOR_C, JB_R_STRUT_R, 18000, 0.06, 0.11, 0.56);

  // 8. Rear longitudinal rails, rear crash boxes & trunk ribs
  // (these beams are a metre long: they yield at a third of the strain of the nose's short ones, or a crushed
  // tail would spring most of the way back)
  addBeam(JB_R_RAIL_L, JB_R_BUMP_L, 18000, 0.012, 0.06, 0.36, Vector3(-0.5, 0.85, 0), 0.40, 0.55);
  addBeam(JB_R_FLOOR_C, JB_R_BUMP_C, 16000, 0.012, 0.06, 0.34, Vector3(0, 0.8, 0), 0.30, 0.55);
  addBeam(JB_R_RAIL_R, JB_R_BUMP_R, 18000, 0.012, 0.06, 0.36, Vector3(0.5, 0.85, 0), 0.40, 0.55);
  addBeam(JB_R_RAIL_L, JB_R_BUMP_C, 12000, 0.014, 0.07, 0.38);
  addBeam(JB_R_RAIL_R, JB_R_BUMP_C, 12000, 0.014, 0.07, 0.38);
  // Rear bumper beam
  addBeam(JB_R_BUMP_L, JB_R_BUMP_C, 15000, 0.035, 0.06, 0.36);
  addBeam(JB_R_BUMP_C, JB_R_BUMP_R, 15000, 0.035, 0.06, 0.36);
  // Trunk deck & rear quarters
  addBeam(JB_R_BUMP_L, JB_TRUNK_L, 13000, 0.04, 0.07, 0.42);
  addBeam(JB_R_BUMP_C, JB_TRUNK_C, 13000, 0.055, 0.035, 0.78, Vector3(0, 1, 0), 0.90, 0.52);
  addBeam(JB_R_BUMP_R, JB_TRUNK_R, 13000, 0.04, 0.07, 0.42);
  addBeam(JB_TRUNK_L, JB_TRUNK_C, 11000, 0.035, 0.06, 0.42);
  addBeam(JB_TRUNK_C, JB_TRUNK_R, 11000, 0.035, 0.06, 0.42);
  addBeam(JB_R_STRUT_L, JB_TRUNK_L, 14000, 0.014, 0.07, 0.44, Vector3(-0.3, 0.9, 0), 0.35, 0.55);
  addBeam(JB_R_DECK_C, JB_TRUNK_C, 13000, 0.055, 0.035, 0.78, Vector3(0, 1.0, 0), 1.15, 0.52);
  addBeam(JB_R_STRUT_R, JB_TRUNK_R, 14000, 0.014, 0.07, 0.44, Vector3(0.3, 0.9, 0), 0.35, 0.55);
  addBeam(JB_R_STRUT_L, JB_R_BUMP_L, 12000, 0.014, 0.07, 0.42);
  addBeam(JB_R_STRUT_R, JB_R_BUMP_R, 12000, 0.014, 0.07, 0.42);
  addBeam(JB_R_STRUT_L, JB_TRUNK_C, 8000, 0.014, 0.07, 0.42);
  addBeam(JB_R_STRUT_R, JB_TRUNK_C, 8000, 0.014, 0.07, 0.42);

  // 9. Roof A/B/C pillars, cant rails & cross-bows
  addBeam(JB_COWL_L, JB_ROOF_A_L, 18000, 0.040, 0.065, 0.42, Vector3(0.55, -0.35, 0.55), 0.45, 0.58);
  addBeam(JB_COWL_R, JB_ROOF_A_R, 18000, 0.040, 0.065, 0.42, Vector3(-0.55, -0.35, 0.55), 0.45, 0.58);
  // Windshield header diagonals
  addBeam(JB_COWL_L, JB_ROOF_A_C, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_COWL_R, JB_ROOF_A_C, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_COWL_C, JB_ROOF_A_C, 12000, 0.040, 0.068, 0.44);
  // B-pillars upper
  addBeam(JB_MID_BELT_L, JB_ROOF_B_L, 18000, 0.040, 0.065, 0.42, Vector3(0.75, -0.35, 0), 0.45, 0.60);
  addBeam(JB_MID_BELT_R, JB_ROOF_B_R, 18000, 0.040, 0.065, 0.42, Vector3(-0.75, -0.35, 0), 0.45, 0.60);
  addBeam(JB_MID_BELT_L, JB_ROOF_A_L, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_MID_BELT_R, JB_ROOF_A_R, 11000, 0.045, 0.075, 0.45);
  // C-pillars upper
  addBeam(JB_R_STRUT_L, JB_ROOF_C_L, 18000, 0.040, 0.065, 0.42, Vector3(0.55, -0.35, -0.45), 0.45, 0.58);
  addBeam(JB_R_STRUT_R, JB_ROOF_C_R, 18000, 0.040, 0.065, 0.42, Vector3(-0.55, -0.35, -0.45), 0.45, 0.58);
  addBeam(JB_R_STRUT_L, JB_ROOF_B_L, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_R_STRUT_R, JB_ROOF_B_R, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_R_DECK_C, JB_ROOF_C_L, 11000, 0.045, 0.075, 0.45);
  addBeam(JB_R_DECK_C, JB_ROOF_C_R, 11000, 0.045, 0.075, 0.45);
  // Roof cant rails & cross-bows
  addBeam(JB_ROOF_A_L, JB_ROOF_A_C, 17000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_A_C, JB_ROOF_A_R, 17000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_A_L, JB_ROOF_B_L, 19000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_A_R, JB_ROOF_B_R, 19000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_B_L, JB_ROOF_B_R, 17000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_B_L, JB_ROOF_C_L, 19000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_B_R, JB_ROOF_C_R, 19000, 0.045, 0.08, 0.50);
  addBeam(JB_ROOF_C_L, JB_ROOF_C_R, 17000, 0.045, 0.08, 0.50);
  // Roof panel X-braces
  addBeam(JB_ROOF_A_L, JB_ROOF_B_R, 11000, 0.05, 0.09, 0.52);
  addBeam(JB_ROOF_A_R, JB_ROOF_B_L, 11000, 0.05, 0.09, 0.52);
  addBeam(JB_ROOF_B_L, JB_ROOF_C_R, 11000, 0.05, 0.09, 0.52);
  addBeam(JB_ROOF_B_R, JB_ROOF_C_L, 11000, 0.05, 0.09, 0.52);

  waves_.clear();
  cascade_ = JBeamCascade{};
  poleEnv_ = PoleEnvelope{};
  subAcc_ = 0.0;
  settleTimer_ = 0.0;
  peakHyperLevel_ = 0.0;
  sleeping_ = true;
  dirty_ = false;
}

void JBeamChassis::addBeam(int a, int b, double stiffness, double yieldStrain, double buckleStrain, double minRestRatio,
                           const Vector3& buckleDir, double buckleScale, double fractureStrain) {
  if (a < 0 || a >= JB_NODE_COUNT || b < 0 || b >= JB_NODE_COUNT || a == b) return;
  const JBeamNode& na = nodes_[static_cast<size_t>(a)];
  const JBeamNode& nb = nodes_[static_cast<size_t>(b)];
  const double d = na.restPos.distanceTo(nb.restPos);
  if (d < 1e-4) return;

  const double kScaled = stiffness * stiffScale_;
  const double mEff = (na.mass * nb.mass) / std::max(1.0, na.mass + nb.mass);
  const double cCrit = 2.0 * std::sqrt(kScaled * mEff);

  JBeamBeam bm;
  bm.a = a;
  bm.b = b;
  bm.restLen = d;
  bm.curRestLen = d;
  bm.stiffness = kScaled;
  bm.damping = cCrit * 0.44;
  bm.yieldForce = kScaled * d * yieldStrain;
  bm.buckleForce = kScaled * d * buckleStrain;
  bm.minRestRatio = minRestRatio;
  bm.maxRestRatio = 1.28;
  bm.fractureStrain = fractureStrain;
  bm.buckleDir = buckleDir;
  if (bm.buckleDir.lengthSq() > 1e-6) bm.buckleDir.normalize();
  bm.buckleScale = buckleScale;
  beams_.push_back(bm);
}

void JBeamChassis::reset() {
  for (JBeamNode& nd : nodes_) {
    nd.anchorPos.copy(nd.restPos);
    nd.pos.copy(nd.restPos);
    nd.vel.set(0, 0, 0);
    nd.force.set(0, 0, 0);
    nd.strain = 0.0;
  }
  for (JBeamBeam& bm : beams_) {
    bm.curRestLen = bm.restLen;
    bm.plasticStrain = 0.0;
    bm.buckled = false;
    bm.broken = false;
  }
  waves_.clear();
  cascade_ = JBeamCascade{};
  poleEnv_ = PoleEnvelope{};
  subAcc_ = 0.0;
  settleTimer_ = 0.0;
  peakHyperLevel_ = 0.0;
  sleeping_ = true;
  dirty_ = false;
}

ImpactGeometry JBeamChassis::resolveGeometry(const LocalImpact& imp) const {
  if (imp.geometry != ImpactGeometry::Auto) return imp.geometry;
  if (imp.roof) return ImpactGeometry::RolloverRoof;
  const double hl = 0.5 * length();
  const double hw = 0.5 * width();
  const double zMid = 0.5 * (zFront_ + zRear_);
  const double cx = 0.5 * (xMin_ + xMax_);
  const double relZ = imp.lz - zMid;
  const double relX = imp.lx - cx;

  // The face that was struck: where the contact normal points, and where on the body the contact is.
  // Without a usable normal the place alone decides.
  double nx = imp.nx, nz = imp.nz;
  const double nLen = std::hypot(nx, nz);
  if (nLen < 1e-3) {
    if (std::abs(relZ) > hl * 0.65) {
      nx = 0.0;
      nz = relZ < 0.0 ? 1.0 : -1.0;
    } else {
      nx = relX < 0.0 ? 1.0 : -1.0;
      nz = 0.0;
    }
  } else {
    nx /= nLen;
    nz /= nLen;
  }

  const bool squareOn = std::abs(nz) > 0.80;  // within ~37 degrees of the car's axis
  const bool broadside = std::abs(nx) > 0.80;
  if (squareOn && nz > 0.0 && relZ < -hl * 0.35) {
    if (imp.pole) return ImpactGeometry::RigidPole;
    return std::abs(relX) > hw * 0.32 ? ImpactGeometry::OffsetBarrier : ImpactGeometry::FlatWall;
  }
  if (squareOn && nz < 0.0 && relZ > hl * 0.35 && !imp.pole && std::abs(relX) <= hw * 0.32) return ImpactGeometry::RearEnd;
  if (broadside && !imp.pole && std::abs(relZ) < hl * 0.65 && nx * relX < 0.0) return ImpactGeometry::SideTBone;
  // Everything else (a corner, a glancing hit, a post from the side or from behind) dents where it was hit.
  return ImpactGeometry::LocalContact;
}

void JBeamChassis::injectImpact(const LocalImpact& imp) {
  if (imp.speed < 1.8) return;
  if (waves_.size() >= 8) waves_.erase(waves_.begin());

  const ImpactGeometry geom = resolveGeometry(imp);
  // Keep <= 100 km/h (speed <= 28 m/s) calibrated identically to Euro NCAP v2!
  const double speedClamped = std::clamp(imp.speed, 0.0, 90.0);
  const double normV = std::clamp((std::min(speedClamped, 28.0) - 1.8) / 22.0, 0.0, 1.45);
  // Continuous hyper-velocity regime: 28 m/s (100 km/h) -> 83.33 m/s (300 km/h)
  const double hyperT = clamp01((speedClamped - 28.0) / (83.333333 - 28.0));
  const double hCurve = (hyperT > 0.0) ? clamp01(std::pow(hyperT, 0.92)) : 0.0;
  const double lenScale = std::clamp(length() / 4.68, 0.72, 1.55);

  ActiveImpactWave w;
  w.geometry = geom;
  w.impact = imp;
  w.hyperLevel = hyperT;
  w.duration = (imp.durationSec > 0.05)
                   ? std::clamp(imp.durationSec, 0.08, 0.30)
                   : (hyperT > 0.0 ? std::clamp(0.18 + 0.03 * hyperT, 0.14, 0.22)
                                   : std::clamp(0.13 + 0.042 * normV, 0.12, 0.20));
  w.elapsed = 0.0;
  w.prevProg = 0.0;
  w.sideSign = (imp.lx <= 0.0) ? -1.0 : 1.0;

  Vector3 dir(imp.nx, imp.ny, imp.nz);
  if (dir.lengthSq() < 1e-6) {
    const double zMid = 0.5 * (zFront_ + zRear_);
    dir.set(0, 0, imp.lz < zMid ? 1.0 : -1.0);
  }
  dir.normalize();

  auto scaleHyperDepth = [&](double baseDepth, double maxHyperDepth) {
    return (hCurve > 0.0) ? (baseDepth + (maxHyperDepth - baseDepth) * hCurve) : baseDepth;
  };

  switch (geom) {
    case ImpactGeometry::FlatWall:
      w.inwardDir.set(0, 0, 1);
      w.maxDepth = scaleHyperDepth(std::clamp((0.12 + 0.52 * std::pow(normV, 1.04)) * lenScale, 0.08, 0.76 * lenScale),
                                   2.55 * lenScale);
      w.contactHalfW = width() * 0.75;
      break;
    case ImpactGeometry::OffsetBarrier:
      w.inwardDir.set(0, 0, 1);
      w.maxDepth = scaleHyperDepth(std::clamp((0.14 + 0.66 * std::pow(normV, 1.04)) * lenScale, 0.10, 0.88 * lenScale),
                                   2.25 * lenScale);
      w.contactHalfW = (imp.contactWidth > 0.15) ? imp.contactWidth : (width() * 0.42);
      break;
    case ImpactGeometry::RigidPole:
      w.inwardDir.set(0, 0, 1);
      w.maxDepth = scaleHyperDepth(std::clamp((0.16 + 0.76 * std::pow(normV, 1.04)) * lenScale, 0.12, 0.96 * lenScale),
                                   2.56 * lenScale);
      w.contactHalfW = (imp.contactWidth > 0.05) ? std::clamp(imp.contactWidth, 0.10, 0.24) : 0.145;
      break;
    case ImpactGeometry::SideTBone: {
      w.inwardDir.set(imp.lx <= 0.0 ? 1.0 : -1.0, 0.0, 0.0);
      const double widScale = std::clamp(width() / 1.76, 0.85, 1.45);
      w.maxDepth = scaleHyperDepth(std::clamp((0.10 + 0.42 * normV) * widScale, 0.07, 0.56 * widScale),
                                   1.15 * widScale);
      w.contactHalfW = (imp.contactWidth > 0.2) ? imp.contactWidth : std::max(0.85, length() * 0.24);
      break;
    }
    case ImpactGeometry::RearEnd:
      w.inwardDir.set(0, 0, -1);
      w.maxDepth = scaleHyperDepth(std::clamp((0.11 + 0.50 * std::pow(normV, 1.04)) * lenScale, 0.07, 0.70 * lenScale),
                                   2.00 * lenScale);
      w.contactHalfW = width() * 0.70;
      break;
    case ImpactGeometry::RolloverRoof:
      w.inwardDir.set(0, -1, 0);
      w.maxDepth = scaleHyperDepth(std::clamp(0.08 + 0.34 * normV, 0.06, 0.42), 0.72);
      w.contactHalfW = width() * 0.70;
      break;
    case ImpactGeometry::LocalContact: {
      // The dent goes where the contact normal points; ground contacts and walls are upright, so it stays level.
      Vector3 flat(dir.x, 0.0, dir.z);
      if (flat.lengthSq() < 1e-6) {
        const double zMidL = 0.5 * (zFront_ + zRear_);
        flat.set(0.0, 0.0, imp.lz < zMidL ? 1.0 : -1.0);
      }
      flat.normalize();
      // A glancing blow scrapes along the panel more than it pushes it in: what dents is the part of the push
      // square to the face that was touched (a flank or an end; at a corner the push is taken as it comes).
      double square = 1.0;
      {
        const double hlL = 0.5 * length(), hwL = 0.5 * width();
        const double relZ = imp.lz - 0.5 * (zFront_ + zRear_);
        const double relX = imp.lx - 0.5 * (xMin_ + xMax_);
        const bool onFlank = std::abs(relZ) < hlL * 0.80 && std::abs(relX) > hwL * 0.55;
        const bool onEnd = std::abs(relZ) >= hlL * 0.80 && std::abs(relX) < hwL * 0.55;
        Vector3 face(0, 0, 0);
        if (onFlank) face.set(relX < 0.0 ? 1.0 : -1.0, 0.0, 0.0);
        else if (onEnd) face.set(0.0, 0.0, relZ < 0.0 ? 1.0 : -1.0);
        if (face.lengthSq() > 0.5) {
          const double cosA = flat.x * face.x + flat.z * face.z;
          if (cosA > 0.05) {
            square = std::max(0.40, cosA);
            flat.set(flat.x + face.x * 1.5, 0.0, flat.z + face.z * 1.5).normalize();
          }
        }
      }
      w.inwardDir = flat;
      // A body is far shorter across than along: how deep a dent may go depends on its direction.
      const double across = flat.x * flat.x;
      const double widScale = std::clamp(width() / 1.76, 0.85, 1.45);
      const double poleGain = imp.pole ? 1.25 : 1.0;
      const double depthLong = std::clamp((0.12 + 0.56 * std::pow(normV, 1.04)) * lenScale, 0.08, 0.78 * lenScale);
      const double depthLat = std::clamp((0.10 + 0.42 * normV) * widScale, 0.07, 0.56 * widScale);
      const double base = (depthLong + (depthLat - depthLong) * across) * poleGain * square;
      const double hyperMax = (2.30 * lenScale + (1.15 * widScale - 2.30 * lenScale) * across);
      w.maxDepth = scaleHyperDepth(base, std::max(base, hyperMax));
      w.contactHalfW = imp.pole ? std::clamp(imp.contactWidth > 0.05 ? imp.contactWidth : 0.16, 0.10, 0.30)
                                : ((imp.contactWidth > 0.2) ? imp.contactWidth : (width() * 0.50));
      break;
    }
    case ImpactGeometry::VehicleHit:
    case ImpactGeometry::Auto:
    default:
      w.inwardDir = dir;
      w.maxDepth = scaleHyperDepth(std::clamp((0.12 + 0.56 * std::pow(normV, 1.04)) * lenScale, 0.08, 0.78 * lenScale),
                                   2.30 * lenScale);
      w.contactHalfW = (imp.contactWidth > 0.2) ? imp.contactWidth : (width() * 0.55);
      break;
  }

  peakHyperLevel_ = std::max(peakHyperLevel_, hyperT);
  waves_.push_back(w);
  sleeping_ = false;
  settleTimer_ = 0.0;
  // Note: intentionally zero displacement at t=0 (zero 1-frame snap!); wave advances smoothly in step().
}

void JBeamChassis::applyWaveConstraint(ActiveImpactWave& w, double subDt) {
  const double u = std::clamp(w.elapsed / std::max(0.02, w.duration), 0.0, 1.0);
  // Kinematic deceleration progression: v(t) = v0 * (1 - u) -> s(t) = S_max * (2u - u^2)
  const double prog = 2.0 * u - u * u;
  const double dProg = std::max(0.0, prog - w.prevProg);
  w.prevProg = prog;
  const double vSurface = (dProg * w.maxDepth) / std::max(1e-5, subDt);

  const double cx = 0.5 * (xMin_ + xMax_);
  const double hw = 0.5 * (xMax_ - xMin_);
  const double len = length();

  // Safety-cell floorpan spine yielding: locked for Euro NCAP (<= 1.05 m), progressively yields above 125 km/h
  // while keeping the opposite-end floor anchor intact so the chassis never turns inside-out!
  auto isProtectedSpine = [&](int id, bool rearHit) {
    if (rearHit) {
      if (id == JB_FW_TUNNEL) return true;
      if (id == JB_MID_FLOOR_C && w.maxDepth <= 1.65) return true;
      if (id == JB_R_FLOOR_C && w.maxDepth <= 1.05) return true;
      return false;
    }
    if (id == JB_R_FLOOR_C) return true;
    if (id == JB_MID_FLOOR_C && w.maxDepth <= 1.65) return true;
    if (id == JB_FW_TUNNEL && w.maxDepth <= 1.05) return true;
    return false;
  };

  // Bent steel stays bent: a node of the safety cell that was pushed further than its mounting gives elastically
  // takes its grounding along, so the frame does not spring back to the factory shape after the hit.
  auto yieldAnchor = [](JBeamNode& nd, double elastic) {
    if (nd.anchorK <= 0.0) return;
    const double dAnch = nd.pos.distanceTo(nd.anchorPos);
    if (dAnch > elastic) nd.anchorPos.lerp(nd.pos, 1.0 - elastic / dAnch);
  };

  if (w.geometry == ImpactGeometry::FlatWall) {
    // Full-width flat rigid barrier advancing from zFront_ along +Z
    const double zWall = zFront_ + prog * w.maxDepth;
    const double posGain = 0.62 + 0.12 * w.hyperLevel;
    const double forceGain = (62000.0 + 18000.0 * w.hyperLevel) * stiffScale_;
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, false)) continue;
      if (nd.pos.z < zWall) {
        const double pen = zWall - nd.pos.z;
        nd.pos.z += pen * posGain;
        if (nd.vel.z < vSurface) nd.vel.z += (vSurface - nd.vel.z) * 0.60;
        else if (w.hyperLevel > 0.0 && nd.vel.z > vSurface * 1.12) nd.vel.z = vSurface * 1.12;
        nd.force.z += std::min(pen, 0.35) * forceGain;
        // Subtle natural upward crumple kick on upper nose / core support -> initiates hood V-tent cleanly
        if (i == JB_F_CORE_C || i == JB_F_CORE_L || i == JB_F_CORE_R) {
          nd.force.y += pen * 9500.0;
        }
        // Hyper-velocity compression flares front fenders/rails slightly outward while compacting engine bay
        if (w.hyperLevel > 0.10 && (i == JB_F_STRUT_L || i == JB_F_STRUT_R)) {
          const double sgn = (i == JB_F_STRUT_L) ? -1.0 : 1.0;
          nd.force.x += sgn * pen * 6500.0 * w.hyperLevel;
          nd.force.y += pen * 7500.0 * w.hyperLevel;
        }
        nd.strain = std::max(nd.strain, clamp01(pen * 2.4 + prog * (0.45 + 0.45 * w.hyperLevel)));
      }
    }
  } else if (w.geometry == ImpactGeometry::OffsetBarrier) {
    // 40% small-overlap / ODB barrier on struck side (w.sideSign = -1 left, +1 right)
    const double posGain = 0.64 + 0.10 * w.hyperLevel;
    const double forceGain = (64000.0 + 18000.0 * w.hyperLevel) * stiffScale_;
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, false)) continue;
      const double xStruck = (nd.restPos.x - cx) * w.sideSign;
      const double overlap = smoothstep(-0.14 * hw, 0.16 * hw, xStruck);
      if (overlap <= 1e-4) continue;
      const double localZWall = zFront_ + prog * w.maxDepth * (0.28 + 0.72 * overlap);
      if (nd.pos.z < localZWall) {
        const double pen = localZWall - nd.pos.z;
        nd.pos.z += pen * (posGain * overlap);
        if (nd.vel.z < vSurface * overlap) {
          nd.vel.z += (vSurface * overlap - nd.vel.z) * 0.58;
        } else if (w.hyperLevel > 0.0 && nd.vel.z > vSurface * overlap * 1.12) {
          nd.vel.z = vSurface * overlap * 1.12;
        }
        nd.force.z += std::min(pen, 0.35) * forceGain * overlap;
        // Asymmetric nose twist & hyper-velocity firewall yaw-shear
        nd.force.x += -w.sideSign * pen * (16500.0 + 18000.0 * w.hyperLevel) * overlap;
        if (i == JB_F_STRUT_L || i == JB_F_STRUT_R || i == JB_F_CORE_L || i == JB_F_CORE_R ||
            (w.hyperLevel > 0.15 && (i == JB_COWL_L || i == JB_COWL_R))) {
          nd.force.y += pen * (12000.0 + 6000.0 * w.hyperLevel) * overlap;
        }
        nd.strain = std::max(nd.strain, clamp01((pen * 2.5 + prog * (0.55 + 0.40 * w.hyperLevel)) * overlap));
      }
    }
  } else if (w.geometry == ImpactGeometry::RigidPole) {
    // Narrow 254 mm rigid cylindrical pole at x = impact.lx penetrating along +Z!
    const double xPole = std::clamp(w.impact.lx, xMin_ + 0.15, xMax_ - 0.15);
    const double rPole = std::clamp(w.contactHalfW, 0.11, 0.24);
    const double zPoleBack = zFront_ + prog * w.maxDepth;
    const double zPoleCenter = zPoleBack - rPole;

    // Update live pole envelope for smooth high-res vertex wrapping (zero pole clipping!)
    if (!poleEnv_.active) {
      poleEnv_.active = true;
      poleEnv_.z = zPoleCenter;
    } else {
      poleEnv_.z = std::max(poleEnv_.z, zPoleCenter);
    }
    poleEnv_.x = xPole;
    poleEnv_.radius = rPole;
    poleEnv_.depth = std::max(poleEnv_.depth, prog * w.maxDepth);

    const double maxPoleReach = zFront_ + std::max(len * 0.42, w.maxDepth + 0.45);
    const double wrapZLim = zFront_ + len * (0.25 + 0.22 * w.hyperLevel);
    const double posGain = 0.68 + 0.10 * w.hyperLevel;
    const double forceGain = (68000.0 + 20000.0 * w.hyperLevel) * stiffScale_;

    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, false)) continue;
      if (nd.restPos.z > maxPoleReach) continue;

      const double dx = nd.pos.x - xPole;
      const double absDx = std::abs(dx);
      const double contactR = std::max(rPole * (2.45 + 0.55 * w.hyperLevel), hw * 0.52);
      if (absDx < contactR) {
        const double t = absDx / contactR;
        const double profile = std::cos(t * 1.57079632679);
        const double localZ = zFront_ + prog * w.maxDepth * (0.24 + 0.76 * profile);
        if (nd.pos.z < localZ) {
          const double pen = localZ - nd.pos.z;
          nd.pos.z += pen * posGain;
          if (nd.vel.z < vSurface * profile) nd.vel.z += (vSurface * profile - nd.vel.z) * 0.62;
          else if (w.hyperLevel > 0.0 && nd.vel.z > vSurface * profile * 1.12) nd.vel.z = vSurface * profile * 1.12;
          nd.force.z += std::min(pen, 0.35) * forceGain;
          if (absDx > 0.04 && absDx < rPole * 1.45) {
            nd.force.x += (dx > 0 ? 1.0 : -1.0) * pen * (9000.0 + 7000.0 * w.hyperLevel);
          }
          nd.strain = std::max(nd.strain, clamp01(pen * 2.8 + prog * (0.65 + 0.35 * w.hyperLevel) * profile));
        }
      } else {
        // Outer front corners & fenders wrap dramatically inward around the pole shaft!
        if (nd.restPos.z < wrapZLim) {
          const double frontWeight = clamp01(1.0 - (nd.restPos.z - zFront_) / std::max(0.5, wrapZLim - zFront_));
          const double pullFrac = 0.26 + 0.08 * w.hyperLevel;
          const double inwardPull = std::min(hw * 0.52, prog * w.maxDepth * pullFrac * frontWeight);
          const double sgn = (dx > 0.0) ? 1.0 : -1.0;
          double targetX = nd.restPos.x - sgn * inwardPull;
          // Keep wrapped fenders cleanly outside the pole shaft (never cross centerline!)
          if (sgn > 0.0) targetX = std::max(xPole + rPole + 0.16, targetX);
          else targetX = std::min(xPole - rPole - 0.16, targetX);
          nd.force.x += (targetX - nd.pos.x) * (18000.0 + 14000.0 * w.hyperLevel);
          // Rearward wrap follow-through (stronger on hyper-velocity U-wrap!)
          const double wrapZ = zFront_ + prog * w.maxDepth * (0.24 + 0.16 * w.hyperLevel) * frontWeight;
          if (nd.pos.z < wrapZ) {
            nd.force.z += (wrapZ - nd.pos.z) * (14000.0 + 14000.0 * w.hyperLevel);
          }
        }
      }
    }
  } else if (w.geometry == ImpactGeometry::SideTBone) {
    // Broadside barrier moving inward from xMin_ (sideSign = -1) or xMax_ (sideSign = +1)
    const double zHit = w.impact.lz;
    const double halfZ = std::max(0.75, w.contactHalfW);
    const double xWall = (w.sideSign < 0.0) ? (xMin_ + prog * w.maxDepth) : (xMax_ - prog * w.maxDepth);
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, false)) continue;
      const double zEnv = smoothstep(halfZ * 1.45, halfZ * 0.45, std::abs(nd.restPos.z - zHit));
      if (zEnv <= 1e-4) continue;
      const double pen = (w.sideSign < 0.0) ? (xWall - nd.pos.x) : (nd.pos.x - xWall);
      if (pen > 0.0) {
        const double push = pen * (0.72 + 0.08 * w.hyperLevel) * zEnv;
        nd.pos.x += (w.sideSign < 0.0 ? 1.0 : -1.0) * push;
        nd.force.x += (w.sideSign < 0.0 ? 1.0 : -1.0) * pen * (76000.0 + 44000.0 * w.hyperLevel) * stiffScale_ * zEnv;
        // Struck roof cant rail tilts inward and downward on heavy broadside intrusion (especially visible on tall vans!)
        if (nd.zone == JBeamZone::Roof && (w.hyperLevel > 0.10 || w.maxDepth > 0.34)) {
          nd.force.y -= pen * (16000.0 + 24000.0 * w.hyperLevel) * stiffScale_ * zEnv;
        }
        nd.strain = std::max(nd.strain, clamp01((pen * 2.8 + prog * (0.55 + 0.40 * w.hyperLevel)) * zEnv));
        yieldAnchor(nd, 0.03);
      }
    }
  } else if (w.geometry == ImpactGeometry::RearEnd) {
    // Rear impact plane moving forward (-Z) from zRear_
    const double zWall = zRear_ - prog * w.maxDepth;
    const double posGain = 0.62 + 0.14 * w.hyperLevel;
    const double forceGain = (58000.0 + 44000.0 * w.hyperLevel) * stiffScale_;
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, true)) continue;
      if (nd.pos.z > zWall) {
        const double pen = nd.pos.z - zWall;
        nd.pos.z -= pen * posGain;
        if (nd.vel.z > -vSurface) nd.vel.z += (-vSurface - nd.vel.z) * 0.58;
        nd.force.z -= pen * forceGain;
        if (i == JB_TRUNK_C || i == JB_TRUNK_L || i == JB_TRUNK_R) {
          nd.force.y += pen * 8500.0;
        }
        nd.strain = std::max(nd.strain, clamp01(pen * 2.4 + prog * (0.45 + 0.45 * w.hyperLevel)));
      }
    }
  } else if (w.geometry == ImpactGeometry::RolloverRoof) {
    // Asymmetric roof pillar crush (tilted ground plane crushing struck roof side deeper!)
    for (int i = JB_ROOF_A_L; i <= JB_ROOF_C_R; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      const double sideBias = smoothstep(-0.75 * hw, 0.65 * hw, (nd.restPos.x - cx) * w.sideSign);
      const double localY = yMax_ - prog * w.maxDepth * (0.28 + 0.72 * sideBias);
      if (nd.pos.y > localY) {
        const double pen = nd.pos.y - localY;
        nd.pos.y -= pen * 0.74;
        nd.force.y -= pen * (68000.0 + 42000.0 * w.hyperLevel);
        nd.force.x += -w.sideSign * pen * 22000.0 * (0.4 + 0.6 * sideBias);
        nd.strain = std::max(nd.strain, clamp01((pen * 3.2 + prog * (0.60 + 0.35 * w.hyperLevel)) * (0.4 + 0.6 * sideBias)));
      }
    }
  } else if (w.geometry == ImpactGeometry::LocalContact) {
    // A dent at the contact point along the contact normal.  What stands in the world is upright (a wall's
    // corner, a post, another vehicle's body), so the distance counts in the ground plane; the roof takes less.
    const bool narrow = w.impact.pole;
    const double rad = narrow ? std::max(1.00, hw * 1.12) : std::max(0.85, w.contactHalfW * (1.25 + 0.85 * w.hyperLevel));
    const double roofY = yMin_ + height() * 0.80;
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, w.inwardDir.z < -0.5)) continue;
      const double ddx = nd.restPos.x - w.impact.lx;
      const double ddz = nd.restPos.z - w.impact.lz;
      // (what lies behind the contact, seen along the push, is reached later than what lies beside it)
      const double along = ddx * w.inwardDir.x + ddz * w.inwardDir.z;
      const double side = ddx * w.inwardDir.z - ddz * w.inwardDir.x;
      const double d = std::sqrt(side * side * (narrow ? 1.25 : 1.0) + along * along * 0.72);
      if (d >= rad) continue;
      double falloff = smoothstep(rad, 0.0, d);
      if (nd.restPos.y > roofY) falloff *= 0.40;
      const double targetDisp = prog * w.maxDepth * falloff;
      const double curProj = (nd.pos.x - nd.restPos.x) * w.inwardDir.x + (nd.pos.z - nd.restPos.z) * w.inwardDir.z;
      if (curProj < targetDisp) {
        const double pen = targetDisp - curProj;
        nd.pos.addScaledVector(w.inwardDir, pen * (0.60 + 0.12 * w.hyperLevel));
        const double vAlong = nd.vel.x * w.inwardDir.x + nd.vel.z * w.inwardDir.z;
        if (vAlong < vSurface * falloff) nd.vel.addScaledVector(w.inwardDir, (vSurface * falloff - vAlong) * 0.55);
        nd.force.addScaledVector(w.inwardDir, std::min(pen, 0.35) * (56000.0 + 44000.0 * w.hyperLevel) * stiffScale_);
        nd.strain = std::max(nd.strain, clamp01((pen * 2.6 + prog * (0.50 + 0.45 * w.hyperLevel)) * falloff));
        yieldAnchor(nd, 0.03);
      }
    }
    // Corner-to-fender load path: corner hits (especially rear corners or wheel-arch post strikes)
    // reach past the 1.0 m contact radius to the adjacent strut tower & rail so the steel wing and
    // aftermarket fender flare / arch extension crush with their parent corner impact zone.
    if (len > 0.5) {
      const bool nearEnd = (std::abs(w.impact.lz - zFront_) < len * 0.40 || std::abs(w.impact.lz - zRear_) < len * 0.40);
      const bool nearSide = std::abs(w.impact.lx - cx) > hw * 0.30;
      if (nearEnd && nearSide) {
        const bool frontCorner = (w.impact.lz - zFront_) < (zRear_ - w.impact.lz);
        const bool leftCorner = (w.impact.lx <= cx);
        const int cornerStrut = frontCorner ? (leftCorner ? JB_F_STRUT_L : JB_F_STRUT_R)
                                            : (leftCorner ? JB_R_STRUT_L : JB_R_STRUT_R);
        const int cornerRail = frontCorner ? (leftCorner ? JB_F_RAIL_L : JB_F_RAIL_R)
                                           : (leftCorner ? JB_R_RAIL_L : JB_R_RAIL_R);
        const double reach = std::max(2.10, hw * 2.25);
        for (const int nodeId : {cornerStrut, cornerRail}) {
          JBeamNode& nd = nodes_[static_cast<size_t>(nodeId)];
          if (isProtectedSpine(nodeId, false)) continue;
          const double dxR = nd.restPos.x - w.impact.lx;
          const double dzR = nd.restPos.z - w.impact.lz;
          const double d = std::sqrt(dxR * dxR + dzR * dzR);
          if (d < rad * 0.85 || d >= reach) continue;
          const double falloff = smoothstep(reach, 0.45 * std::max(1.2, hw * 1.3), d);
          if (falloff <= 1e-4) continue;
          const double target = prog * w.maxDepth * falloff * (narrow ? 0.55 : 0.42);
          const double cur = (nd.pos.x - nd.restPos.x) * w.inwardDir.x + (nd.pos.z - nd.restPos.z) * w.inwardDir.z;
          if (cur < target) {
            const double pen = target - cur;
            nd.pos.addScaledVector(w.inwardDir, pen * 0.58);
            nd.strain = std::max(nd.strain, clamp01((pen * 2.4 + prog * (0.45 + 0.35 * w.hyperLevel)) * falloff));
          }
        }
      }
    }
  } else {
    // VehicleHit / general localized collision
    const Vector3 hitPt(w.impact.lx, w.impact.ly, w.impact.lz);
    const double rad = std::max(0.75, w.contactHalfW * (1.15 + 0.85 * w.hyperLevel));
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      if (isProtectedSpine(i, false)) continue;
      const double d = nd.restPos.distanceTo(hitPt);
      if (d >= rad) continue;
      const double falloff = smoothstep(rad, 0.0, d);
      const double targetDisp = prog * w.maxDepth * falloff;
      const double curProj = (nd.pos.x - nd.restPos.x) * w.inwardDir.x +
                             (nd.pos.y - nd.restPos.y) * w.inwardDir.y +
                             (nd.pos.z - nd.restPos.z) * w.inwardDir.z;
      if (curProj < targetDisp) {
        const double pen = targetDisp - curProj;
        nd.pos.addScaledVector(w.inwardDir, pen * (0.58 + 0.14 * w.hyperLevel));
        nd.force.addScaledVector(w.inwardDir, pen * (56000.0 + 44000.0 * w.hyperLevel));
        nd.strain = std::max(nd.strain, clamp01((pen * 2.4 + prog * (0.45 + 0.45 * w.hyperLevel)) * falloff));
      }
    }
  }

  // The load path behind the crush zone.  Once the crash boxes have bottomed out, what is left of the push goes
  // on into the rails and suspension towers, then into the firewall, the sills and the pillars: the frame gives
  // way a little at town speeds and a lot on the motorway, instead of standing untouched behind a flattened nose.
  const bool frontal = (w.geometry == ImpactGeometry::FlatWall || w.geometry == ImpactGeometry::OffsetBarrier ||
                        w.geometry == ImpactGeometry::RigidPole ||
                        (w.geometry == ImpactGeometry::VehicleHit && w.inwardDir.z > 0.8));
  const bool rearward = (w.geometry == ImpactGeometry::RearEnd);
  if (frontal || rearward) {
    const double lenScale = std::clamp(len / 4.68, 0.72, 1.55);
    const double crush = prog * w.maxDepth;
    const double zSign = frontal ? 1.0 : -1.0;
    // (how much of the push a node sees: all of it behind a wall, the struck side behind an offset barrier,
    // what lies behind the post – and a little beside it – at a post)
    auto share = [&](const JBeamNode& nd) {
      if (w.geometry == ImpactGeometry::OffsetBarrier) return smoothstep(-0.14 * hw, 0.16 * hw, (nd.restPos.x - cx) * w.sideSign);
      if (w.geometry == ImpactGeometry::RigidPole) {
        const double xPole = std::clamp(w.impact.lx, xMin_ + 0.15, xMax_ - 0.15);
        return 0.35 + 0.65 * smoothstep(hw * 1.1, hw * 0.25, std::abs(nd.restPos.x - xPole));
      }
      if (w.geometry == ImpactGeometry::VehicleHit) {
        return 0.30 + 0.70 * smoothstep(hw * 1.6, hw * 0.4, std::abs(nd.restPos.x - w.impact.lx));
      }
      return 1.0;
    };
    auto carry = [&](int id, double freeTravel, double frac, double lift = 0.0) {
      JBeamNode& nd = nodes_[static_cast<size_t>(id)];
      const double target = std::max(0.0, crush - freeTravel * lenScale) * frac * share(nd);
      if (target <= 1e-4) return;
      const double cur = (nd.pos.z - nd.restPos.z) * zSign;
      if (cur < target) {
        const double pen = target - cur;
        nd.pos.z += zSign * pen * 0.55;
        const double vz = nd.vel.z * zSign;
        if (vz < vSurface * frac) nd.vel.z += zSign * (vSurface * frac - vz) * 0.5;
        if (lift != 0.0) nd.pos.y += pen * 0.55 * lift;
      }
      nd.strain = std::max(nd.strain, clamp01(target * 2.6));
      // (its mounting goes along by what was carried, no further: the cowl stays what the bonnet folds against)
      if (nd.anchorK > 0.0) {
        const double held = (nd.anchorPos.z - nd.restPos.z) * zSign;
        if (held < target * 0.9) nd.anchorPos.z = nd.restPos.z + zSign * target * 0.9;
      }
    };
    if (frontal) {
      // station 2: longitudinal rails, engine cradle, suspension towers
      carry(JB_F_RAIL_L, 0.14, 0.45);
      carry(JB_F_RAIL_R, 0.14, 0.45);
      carry(JB_F_ENG_C, 0.22, 0.28);
      carry(JB_F_STRUT_L, 0.15, 0.36, 0.10);
      carry(JB_F_STRUT_R, 0.15, 0.36, 0.10);
      // station 3: firewall, footwell sills, A-pillar bases – and the A-pillars' tops with them
      carry(JB_FW_SILL_L, 0.22, 0.26);
      carry(JB_FW_SILL_R, 0.22, 0.26);
      carry(JB_COWL_L, 0.22, 0.27, 0.12);
      carry(JB_COWL_R, 0.22, 0.27, 0.12);
      carry(JB_COWL_C, 0.26, 0.15);
      carry(JB_FW_TUNNEL, 0.30, 0.09);
      carry(JB_ROOF_A_L, 0.25, 0.19, 0.10);
      carry(JB_ROOF_A_R, 0.25, 0.19, 0.10);
      carry(JB_ROOF_A_C, 0.29, 0.11, 0.10);
      // station 4: B-pillars and the middle of the sills
      carry(JB_MID_SILL_L, 0.55, 0.10);
      carry(JB_MID_SILL_R, 0.55, 0.10);
      carry(JB_MID_BELT_L, 0.55, 0.10);
      carry(JB_MID_BELT_R, 0.55, 0.10);
      carry(JB_ROOF_B_L, 0.58, 0.06);
      carry(JB_ROOF_B_R, 0.58, 0.06);
    } else {
      // rear rails and suspension towers, the parcel shelf and C-pillars, then the B-pillars
      carry(JB_R_RAIL_L, 0.28, 0.42);
      carry(JB_R_RAIL_R, 0.28, 0.42);
      carry(JB_R_STRUT_L, 0.29, 0.36, 0.08);
      carry(JB_R_STRUT_R, 0.29, 0.36, 0.08);
      carry(JB_R_DECK_C, 0.32, 0.26, 0.10);
      carry(JB_ROOF_C_L, 0.34, 0.18, 0.08);
      carry(JB_ROOF_C_R, 0.34, 0.18, 0.08);
      carry(JB_MID_SILL_L, 0.55, 0.10);
      carry(JB_MID_SILL_R, 0.55, 0.10);
      carry(JB_MID_BELT_L, 0.55, 0.10);
      carry(JB_MID_BELT_R, 0.55, 0.10);
      carry(JB_ROOF_B_L, 0.58, 0.06);
      carry(JB_ROOF_B_R, 0.58, 0.06);
    }
  }
}

bool JBeamChassis::step(double dt, double nowSec) {
  const double h = std::clamp(dt, 0.0, 0.1);
  if (h <= 0.0) return false;
  if (sleeping_ && waves_.empty()) {
    // Still refresh lamp flicker when damaged even if geometry is settled
    bool anyFlicker = false;
    for (int c = 0; c < 4; c++) {
      if (cascade_.lampState[static_cast<size_t>(c)] == LampDamageState::Flickering) {
        cascade_.lampIntensity[static_cast<size_t>(c)] =
            electricalFlicker(nowSec, c, cascade_.lampDamage[static_cast<size_t>(c)]);
        anyFlicker = true;
      }
    }
    (void)anyFlicker;
    return false;
  }

  subAcc_ += h;
  // Cap maximum substeps per call so slow frames never spiral
  int subSteps = 0;
  constexpr int MAX_SUBSTEPS = 32;
  double maxFrameMove = 0.0;

  // Check active wave regimes so we relax struck safety-cell grounding cleanly during extreme impact waves
  bool sideWaveL = false, sideWaveR = false;
  bool frontalHyperWave = false, rearHyperWave = false;
  double activeMaxDepth = 0.0;
  for (const ActiveImpactWave& w : waves_) {
    activeMaxDepth = std::max(activeMaxDepth, w.maxDepth);
    if (w.geometry == ImpactGeometry::SideTBone) {
      if (w.sideSign < 0.0) sideWaveL = true;
      else sideWaveR = true;
    } else if (w.geometry == ImpactGeometry::RearEnd && w.maxDepth > 1.0) {
      rearHyperWave = true;
    } else if (w.maxDepth > 1.0 && w.geometry != ImpactGeometry::RolloverRoof) {
      frontalHyperWave = true;
    }
  }

  while (subAcc_ >= SUB_DT && subSteps < MAX_SUBSTEPS) {
    subAcc_ -= SUB_DT;
    subSteps++;

    // 1. Clear node forces and apply safety-cell core frame grounding springs (with plastic yield in hyper-velocity)
    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      nd.force.set(0, 0, 0);
      double ak = nd.anchorK;
      if (ak > 0.0) {
        bool relaxCell = false;
        if ((sideWaveL && (i == JB_MID_SILL_L || i == JB_MID_BELT_L || i == JB_FW_SILL_L)) ||
            (sideWaveR && (i == JB_MID_SILL_R || i == JB_MID_BELT_R || i == JB_FW_SILL_R))) {
          ak *= 0.08;
          relaxCell = (activeMaxDepth > 0.60);
        }
        if (frontalHyperWave) {
          if (i == JB_FW_SILL_L || i == JB_FW_SILL_R || i == JB_COWL_C) {
            ak *= 0.05;
            relaxCell = true;
          } else if (i == JB_FW_TUNNEL && activeMaxDepth > 1.05) {
            const double t = clamp01((activeMaxDepth - 1.05) / 0.80);
            ak *= (1.0 - 0.96 * t);
            relaxCell = true;
          } else if ((i == JB_MID_SILL_L || i == JB_MID_SILL_R) && activeMaxDepth > 1.45) {
            ak *= 0.08;
            relaxCell = true;
          } else if (i == JB_MID_FLOOR_C && activeMaxDepth > 1.65) {
            const double t = clamp01((activeMaxDepth - 1.65) / 0.70);
            ak *= (1.0 - 0.92 * t);
            relaxCell = true;
          }
        }
        if (rearHyperWave) {
          if (i == JB_R_RAIL_L || i == JB_R_RAIL_R || i == JB_R_DECK_C) {
            ak *= 0.05;
            relaxCell = true;
          } else if (i == JB_R_FLOOR_C && activeMaxDepth > 1.05) {
            const double t = clamp01((activeMaxDepth - 1.05) / 0.80);
            ak *= (1.0 - 0.95 * t);
            relaxCell = true;
          } else if (i == JB_MID_FLOOR_C && activeMaxDepth > 1.65) {
            const double t = clamp01((activeMaxDepth - 1.65) / 0.70);
            ak *= (1.0 - 0.90 * t);
            relaxCell = true;
          }
        }
        // Plastic yielding of crushed safety-cell floor/firewall anchor so collapsed cabin never springs back!
        if (relaxCell && peakHyperLevel_ > 0.05) {
          const double dAnch = nd.pos.distanceTo(nd.anchorPos);
          if (dAnch > 0.06) {
            nd.anchorPos.lerp(nd.pos, 0.22);
          }
        }
        // Sills, rails and pillar bases that a hit has bent out of place stay there (the floor's spine does not
        // take part, it is what keeps the cage from folding through itself; nor do the cowl and the parcel shelf,
        // which the bonnet and the boot lid fold against).
        if (!waves_.empty() && nd.strain > 0.08 && i != JB_FW_TUNNEL && i != JB_MID_FLOOR_C && i != JB_R_FLOOR_C && i != JB_COWL_C &&
            i != JB_R_DECK_C) {
          const double dAnch = nd.pos.distanceTo(nd.anchorPos);
          if (dAnch > 0.02) nd.anchorPos.lerp(nd.pos, 1.0 - 0.02 / dAnch);
        }
        nd.force.x += (nd.anchorPos.x - nd.pos.x) * ak - nd.vel.x * (0.14 * std::sqrt(ak * nd.mass));
        nd.force.y += (nd.anchorPos.y - nd.pos.y) * ak - nd.vel.y * (0.14 * std::sqrt(ak * nd.mass));
        nd.force.z += (nd.anchorPos.z - nd.pos.z) * ak - nd.vel.z * (0.14 * std::sqrt(ak * nd.mass));
      }
    }

    // 2. Advance active progressive impact waves (120..220 ms contact intrusion)
    for (ActiveImpactWave& w : waves_) {
      w.elapsed += SUB_DT;
      if (w.elapsed <= w.duration) {
        applyWaveConstraint(w, SUB_DT);
      } else {
        w.active = false;
      }
    }
    const size_t wavesBefore = waves_.size();
    waves_.erase(std::remove_if(waves_.begin(), waves_.end(), [](const ActiveImpactWave& w) { return !w.active; }),
                 waves_.end());
    // The hit is over.  Steel that was bent stays bent: what the members and mountings near the damage still hold
    // as elastic strain is all but given up, so the rails, sills and pillars that were carried along do not creep
    // back to the factory shape behind a crushed nose or tail.
    if (waves_.size() < wavesBefore) {
      constexpr double KEEP = 0.82;
      for (JBeamBeam& bm : beams_) {
        if (bm.broken) continue;
        const JBeamNode& na = nodes_[static_cast<size_t>(bm.a)];
        const JBeamNode& nb = nodes_[static_cast<size_t>(bm.b)];
        if (std::max(na.strain, nb.strain) < 0.05) continue;
        const double dist = na.pos.distanceTo(nb.pos);
        const double set = bm.curRestLen + (dist - bm.curRestLen) * KEEP;
        bm.curRestLen = std::clamp(set, bm.restLen * std::min(bm.minRestRatio, 0.18), bm.restLen * bm.maxRestRatio);
        bm.plasticStrain = std::max(bm.plasticStrain, std::abs(bm.curRestLen - bm.restLen) / bm.restLen);
      }
      for (int i = 0; i < JB_NODE_COUNT; i++) {
        JBeamNode& nd = nodes_[static_cast<size_t>(i)];
        if (nd.anchorK <= 0.0 || nd.strain < 0.05) continue;
        if (i == JB_FW_TUNNEL || i == JB_MID_FLOOR_C || i == JB_R_FLOOR_C) continue;
        nd.anchorPos.lerp(nd.pos, KEEP);
      }
    }

    // 2b. Catastrophic A-pillar & B-pillar buckling + roof collapse/accordion fold on deep cowl/firewall intrusion!
    if (peakHyperLevel_ > 0.05) {
      const double cowlPushL = std::max(0.0, nodes_[JB_COWL_L].pos.z - nodes_[JB_COWL_L].restPos.z);
      const double cowlPushC = std::max(0.0, nodes_[JB_COWL_C].pos.z - nodes_[JB_COWL_C].restPos.z);
      const double cowlPushR = std::max(0.0, nodes_[JB_COWL_R].pos.z - nodes_[JB_COWL_R].restPos.z);
      const double cowlAvg = (cowlPushL + cowlPushC + cowlPushR) / 3.0;
      const double minRoofY = yMin_ + height() * 0.62;

      auto driveRoofA = [&](int roofIdx, double push, double sideInSign) {
        if (push <= 0.32) return;
        const double excess = push - 0.32;
        JBeamNode& rn = nodes_[static_cast<size_t>(roofIdx)];
        const double targetDrop = std::min(height() * 0.34, excess * 0.48);
        const double targetPushZ = std::min(length() * 0.16, excess * 0.56);
        const double targetY = std::max(minRoofY, rn.restPos.y - targetDrop);
        const double targetZ = rn.restPos.z + targetPushZ;
        const double targetX = rn.restPos.x + sideInSign * std::min(0.11, excess * 0.12);
        if (rn.pos.y > targetY) {
          const double dy = rn.pos.y - targetY;
          rn.pos.y -= dy * 0.18;
          rn.force.y -= dy * 28000.0;
        }
        if (rn.pos.z < targetZ) {
          const double dz = targetZ - rn.pos.z;
          rn.pos.z += dz * 0.18;
          rn.force.z += dz * 28000.0;
        }
        rn.force.x += (targetX - rn.pos.x) * 14000.0;
        rn.strain = std::max(rn.strain, clamp01(excess * 1.15));
      };
      driveRoofA(JB_ROOF_A_L, cowlPushL, +1.0);
      driveRoofA(JB_ROOF_A_C, std::max(cowlPushC, 0.5 * (cowlPushL + cowlPushR)), 0.0);
      driveRoofA(JB_ROOF_A_R, cowlPushR, -1.0);

      // Asymmetric B-pillar accordion fold / roof collapse under extreme firewall shear
      if (cowlAvg > 0.42) {
        const double bExc = cowlAvg - 0.42;
        const double asym = std::clamp((cowlPushL - cowlPushR) * 0.65, -0.18, 0.18);
        auto driveRoofB = [&](int roofIdx, double sideSkew) {
          JBeamNode& rn = nodes_[static_cast<size_t>(roofIdx)];
          // Moderate hyper-velocity creases roof upward/skewed; extreme (>200 km/h) collapses B-bow downward asymmetrically!
          const double targetY = (bExc < 0.28)
                                     ? (rn.restPos.y + bExc * 0.26 + sideSkew * 0.04)
                                     : std::max(minRoofY + 0.06,
                                                rn.restPos.y - std::min(height() * 0.22, (bExc - 0.22) * 0.34 + sideSkew * 0.06));
          const double targetZ = rn.restPos.z + std::min(length() * 0.10, bExc * 0.30);
          rn.pos.y += (targetY - rn.pos.y) * 0.12;
          rn.force.y += (targetY - rn.pos.y) * 20000.0;
          if (rn.pos.z < targetZ) {
            rn.pos.z += (targetZ - rn.pos.z) * 0.14;
            rn.force.z += (targetZ - rn.pos.z) * 20000.0;
          }
          rn.strain = std::max(rn.strain, clamp01(bExc * 1.05));
        };
        driveRoofB(JB_ROOF_B_L, 0.65 + asym);
        driveRoofB(JB_ROOF_B_R, 0.20 - asym);
      }
    }

    // 2c. Broadside B-pillar bowing pulls the struck roof cant-rail inward & downward
    // (prevents diagonal B-pillar compression from popping the roof upward during SideTBone!).
    {
      auto pullSideRoofRail = [&](int beltIdx, int roofBIdx, int roofAIdx, int roofCIdx, double inSign) {
        const double beltIntrude = (nodes_[static_cast<size_t>(beltIdx)].pos.x -
                                    nodes_[static_cast<size_t>(beltIdx)].restPos.x) *
                                   inSign;
        if (beltIntrude <= 0.16) return;
        const double exc = beltIntrude - 0.16;
        const double minRoofY = yMin_ + height() * 0.72;
        auto pullNode = [&](int idx, double weight) {
          JBeamNode& rn = nodes_[static_cast<size_t>(idx)];
          const double targetY = std::max(minRoofY, rn.restPos.y - std::min(height() * 0.14, exc * 0.36 * weight));
          const double targetX = rn.restPos.x + inSign * std::min(width() * 0.22, exc * 0.48 * weight);
          if (rn.pos.y > targetY) {
            const double dy = rn.pos.y - targetY;
            rn.pos.y -= dy * 0.20;
            rn.force.y -= dy * 28000.0 * stiffScale_;
          }
          const double dx = (targetX - rn.pos.x) * inSign;
          if (dx > 0.0) {
            rn.pos.x += inSign * dx * 0.18;
            rn.force.x += inSign * dx * 22000.0 * stiffScale_;
          }
          rn.strain = std::max(rn.strain, clamp01(exc * 1.1 * weight));
        };
        pullNode(roofBIdx, 1.0);
        pullNode(roofAIdx, 0.42);
        pullNode(roofCIdx, 0.42);
      };
      pullSideRoofRail(JB_MID_BELT_L, JB_ROOF_B_L, JB_ROOF_A_L, JB_ROOF_C_L, +1.0);
      pullSideRoofRail(JB_MID_BELT_R, JB_ROOF_B_R, JB_ROOF_A_R, JB_ROOF_C_R, -1.0);
    }

    // 2d. Longitudinal frame rail (Laengstraeger) Euler knee-buckling under heavy axial compression!
    // Real hollow steel rails fold upward (+Y) and outward (+/-X) into a plastic Z/V-knee once crushed past yield.
    {
      auto buckleFrontRail = [&](int bumpIdx, int railIdx, int fwIdx, double outSign) {
        const JBeamNode& bn = nodes_[static_cast<size_t>(bumpIdx)];
        JBeamNode& rn = nodes_[static_cast<size_t>(railIdx)];
        JBeamNode& fn = nodes_[static_cast<size_t>(fwIdx)];
        const double restSpan = std::max(0.20, fn.restPos.z - rn.restPos.z);
        const double curSpan = std::max(0.05, fn.pos.z - rn.pos.z);
        const double railComp = clamp01(1.0 - curSpan / restSpan);
        const double frontPush = std::max(0.0, (bn.pos.z - bn.restPos.z) / std::max(0.40, length() * 0.42));
        const double fold = clamp01((railComp - 0.14) / 0.58 + std::max(0.0, frontPush - 0.35) * 0.45 * peakHyperLevel_);
        if (fold <= 1e-4) return;

        const double maxLift = height() * (0.14 + 0.08 * peakHyperLevel_);
        const double targetY = std::min(yMin_ + height() * 0.48, rn.restPos.y + maxLift * fold);
        const double outAmp = width() * (0.045 + 0.055 * peakHyperLevel_) * fold;
        double targetX = rn.restPos.x + outSign * outAmp;
        if (poleEnv_.active) {
          // On narrow rigid-pole hits, rails bend cleanly outside the pole shaft without flaring too wide.
          const double poleDir = (rn.restPos.x >= poleEnv_.x) ? 1.0 : -1.0;
          targetX = rn.restPos.x + poleDir * std::min(outAmp * 0.55, 0.08);
        }
        targetX = std::clamp(targetX, xMin_ + 0.14, xMax_ - 0.14);

        if (rn.pos.y < targetY) {
          const double dy = targetY - rn.pos.y;
          rn.pos.y += dy * 0.16;
          rn.force.y += dy * 26000.0 * stiffScale_;
        }
        const double dx = targetX - rn.pos.x;
        rn.pos.x += dx * 0.12;
        rn.force.x += dx * 18000.0 * stiffScale_;
        rn.strain = std::max(rn.strain, clamp01(fold * 1.15));

        // Under hyper-velocity firewall intrusion (>150 km/h), firewall sill joint kinks downward into an S-bend.
        if (peakHyperLevel_ > 0.18 && fold > 0.45) {
          const double fwExc = (fold - 0.45) / 0.55;
          const double fwTargetY =
              std::max(yMin_ + 0.10, fn.restPos.y - std::min(0.075, height() * 0.05 * fwExc * peakHyperLevel_));
          if (fn.pos.y > fwTargetY) {
            const double dyFw = fn.pos.y - fwTargetY;
            fn.pos.y -= dyFw * 0.10;
            fn.force.y -= dyFw * 14000.0 * stiffScale_;
          }
        }
      };
      buckleFrontRail(JB_F_BUMP_CL, JB_F_RAIL_L, JB_FW_SILL_L, -1.0);
      buckleFrontRail(JB_F_BUMP_CR, JB_F_RAIL_R, JB_FW_SILL_R, +1.0);

      // Rear longitudinal rails buckle upward (+Y) and outward on severe rear-end impacts.
      auto buckleRearRail = [&](int bumpIdx, int railIdx, double outSign) {
        const JBeamNode& bn = nodes_[static_cast<size_t>(bumpIdx)];
        JBeamNode& rn = nodes_[static_cast<size_t>(railIdx)];
        const double restSpan = std::max(0.20, bn.restPos.z - rn.restPos.z);
        const double curSpan = std::max(0.05, bn.pos.z - rn.pos.z);
        const double comp = clamp01(1.0 - curSpan / restSpan);
        const double fold = clamp01((comp - 0.16) / 0.55);
        if (fold <= 1e-4) return;
        const double targetY =
            std::min(yMin_ + height() * 0.44, rn.restPos.y + height() * (0.11 + 0.06 * peakHyperLevel_) * fold);
        if (rn.pos.y < targetY) {
          const double dy = targetY - rn.pos.y;
          rn.pos.y += dy * 0.15;
          rn.force.y += dy * 22000.0 * stiffScale_;
        }
        const double targetX = std::clamp(rn.restPos.x + outSign * width() * 0.05 * fold, xMin_ + 0.14, xMax_ - 0.14);
        rn.pos.x += (targetX - rn.pos.x) * 0.10;
        rn.strain = std::max(rn.strain, clamp01(fold * 1.1));
      };
      buckleRearRail(JB_R_BUMP_L, JB_R_RAIL_L, -1.0);
      buckleRearRail(JB_R_BUMP_R, JB_R_RAIL_R, +1.0);
    }

    // 3. Evaluate all ~141 elastoplastic buckling structural beams
    const double forceClamp = (85000.0 + 145000.0 * peakHyperLevel_) * stiffScale_;
    for (JBeamBeam& bm : beams_) {
      if (bm.broken) continue;
      JBeamNode& na = nodes_[static_cast<size_t>(bm.a)];
      JBeamNode& nb = nodes_[static_cast<size_t>(bm.b)];

      const double dx = nb.pos.x - na.pos.x;
      const double dy = nb.pos.y - na.pos.y;
      const double dz = nb.pos.z - na.pos.z;
      const double distSq = dx * dx + dy * dy + dz * dz;
      const double dist = std::sqrt(std::max(1e-8, distSq));
      const double invD = 1.0 / dist;
      const double ux = dx * invD;
      const double uy = dy * invD;
      const double uz = dz * invD;

      const double stretch = dist - bm.curRestLen;
      const double totalStrain = (dist - bm.restLen) / std::max(1e-4, bm.restLen);

      // Under hyper-velocity energy, front crash boxes & longitudinal rails compact down to 0.18 and overloaded mounts fracture cleanly!
      const bool isFrontRail =
          (bm.a == JB_F_RAIL_L && (bm.b == JB_FW_SILL_L || bm.b == JB_FW_TUNNEL)) ||
          (bm.a == JB_F_RAIL_R && (bm.b == JB_FW_SILL_R || bm.b == JB_FW_TUNNEL));
      const bool isFrontBeam = (bm.a <= JB_F_STRUT_R && bm.b <= JB_F_STRUT_R) || isFrontRail;
      const bool isFloorSpine = (bm.a == JB_MID_FLOOR_C || bm.b == JB_MID_FLOOR_C ||
                                 bm.a == JB_R_FLOOR_C || bm.b == JB_R_FLOOR_C);
      const double effMinRatio =
          (peakHyperLevel_ > 0.05)
              ? std::min(bm.minRestRatio,
                         isFrontBeam ? std::max(0.18, bm.minRestRatio * (1.0 - 0.72 * peakHyperLevel_))
                                     : std::max(0.28, bm.minRestRatio * (1.0 - 0.48 * peakHyperLevel_)))
              : bm.minRestRatio;
      const double effFracture =
          (peakHyperLevel_ > 0.05) ? bm.fractureStrain * (1.0 - 0.30 * peakHyperLevel_) : bm.fractureStrain;

      // Tensile fracture limit (plus compressive/shear fracture on extreme hyper-velocity impacts;
      // longitudinal rails remain in plastic Euler buckling instead of disappearing mid-fold)
      const bool hyperShearBreak =
          (peakHyperLevel_ > 0.22 && !isFloorSpine && !isFrontRail &&
           (bm.a <= JB_COWL_R || bm.b <= JB_COWL_R || bm.a >= JB_ROOF_A_L || bm.b >= JB_ROOF_A_L) &&
           bm.buckled && bm.plasticStrain > (0.58 - 0.22 * peakHyperLevel_) &&
           dist < bm.restLen * std::max(0.24, effMinRatio * 1.18));
      if (totalStrain > effFracture || hyperShearBreak) {
        bm.broken = true;
        na.strain = std::max(na.strain, 1.0);
        nb.strain = std::max(nb.strain, 1.0);
        continue;
      }

      // Relative velocity along beam axis for viscous damping
      const double rvx = nb.vel.x - na.vel.x;
      const double rvy = nb.vel.y - na.vel.y;
      const double rvz = nb.vel.z - na.vel.z;
      const double vRel = rvx * ux + rvy * uy + rvz * uz;

      double fSpring = bm.stiffness * stretch;

      // Euler compression buckling: post-buckling axial softening + transverse kink force!
      if (stretch < 0.0 && (-fSpring > bm.buckleForce || bm.buckled)) {
        if (-fSpring > bm.buckleForce) bm.buckled = true;
        if (bm.buckled && stretch < 0.0) {
          fSpring *= 0.52;
          if (bm.buckleScale > 1e-4) {
            const double dotU = bm.buckleDir.x * ux + bm.buckleDir.y * uy + bm.buckleDir.z * uz;
            double bx = bm.buckleDir.x - ux * dotU;
            double by = bm.buckleDir.y - uy * dotU;
            double bz = bm.buckleDir.z - uz * dotU;
            const double bLen = std::sqrt(bx * bx + by * by + bz * bz);
            if (bLen > 1e-4) {
              const double invB = 1.0 / bLen;
              bx *= invB;
              by *= invB;
              bz *= invB;
              const double compMag = std::min(std::abs(fSpring) * bm.buckleScale, bm.stiffness * bm.restLen * 0.16);
              const bool pushB = (bm.b == JB_HOOD_MID || bm.b == JB_TRUNK_C ||
                                  (bm.a != JB_HOOD_MID && bm.a != JB_TRUNK_C && nb.mass <= na.mass));
              if (pushB) {
                nb.force.x += bx * compMag;
                nb.force.y += by * compMag;
                nb.force.z += bz * compMag;
                na.force.x -= bx * compMag * 0.35;
                na.force.y -= by * compMag * 0.35;
                na.force.z -= bz * compMag * 0.35;
              } else {
                na.force.x += bx * compMag;
                na.force.y += by * compMag;
                na.force.z += bz * compMag;
                nb.force.x -= bx * compMag * 0.35;
                nb.force.y -= by * compMag * 0.35;
                nb.force.z -= bz * compMag * 0.35;
              }
            }
          }
        }
      }

      // Elastoplastic return mapping + progressive bottom-out compaction stiffening!
      const double minLen = bm.restLen * effMinRatio;
      const bool bottomedOut = (stretch < 0.0 && dist < minLen);
      if (bottomedOut) {
        bm.curRestLen = minLen;
        bm.plasticStrain = std::max(bm.plasticStrain, 1.0 - effMinRatio);
        na.strain = std::max(na.strain, clamp01(bm.plasticStrain * 2.2));
        nb.strain = std::max(nb.strain, clamp01(bm.plasticStrain * 2.2));
        fSpring = bm.stiffness * 2.2 * (dist - minLen);
      } else if (std::abs(fSpring) > bm.yieldForce) {
        const double sign = fSpring > 0.0 ? 1.0 : -1.0;
        const double excess = (std::abs(fSpring) - bm.yieldForce) / std::max(1.0, bm.stiffness);
        const double nextRest = bm.curRestLen + sign * excess * 0.72;
        bm.curRestLen = std::clamp(nextRest, minLen, bm.restLen * bm.maxRestRatio);
        bm.plasticStrain = std::max(bm.plasticStrain, std::abs(bm.curRestLen - bm.restLen) / bm.restLen);
        na.strain = std::max(na.strain, clamp01(bm.plasticStrain * 2.2));
        nb.strain = std::max(nb.strain, clamp01(bm.plasticStrain * 2.2));
        fSpring = sign * (bm.yieldForce + 0.18 * (std::abs(fSpring) - bm.yieldForce));
      }

      const double fTotal = std::clamp(fSpring + bm.damping * vRel, -forceClamp, forceClamp);
      const double fx = fTotal * ux;
      const double fy = fTotal * uy;
      const double fz = fTotal * uz;
      na.force.x += fx;
      na.force.y += fy;
      na.force.z += fz;
      nb.force.x -= fx;
      nb.force.y -= fy;
      nb.force.z -= fz;
    }

    // 4. Semi-implicit Euler integration with structural energy dissipation & safety bounds
    const double velDrag = waves_.empty() ? std::exp(-12.0 * SUB_DT) : std::exp(-5.5 * SUB_DT);
    const double hw = 0.5 * (xMax_ - xMin_);
    const double maxDisp = std::max(1.25, length() * 0.58);
    const double accelLim = 420.0 + 780.0 * peakHyperLevel_;
    const double velLim = 28.0 + 42.0 * peakHyperLevel_;
    double maxStepVel = 0.0;

    for (int i = 0; i < JB_NODE_COUNT; i++) {
      JBeamNode& nd = nodes_[static_cast<size_t>(i)];
      const double ax = std::clamp(nd.force.x * nd.invMass, -accelLim, accelLim);
      const double ay = std::clamp(nd.force.y * nd.invMass, -accelLim, accelLim);
      const double az = std::clamp(nd.force.z * nd.invMass, -accelLim, accelLim);

      nd.vel.x = (nd.vel.x + ax * SUB_DT) * velDrag;
      nd.vel.y = (nd.vel.y + ay * SUB_DT) * velDrag;
      nd.vel.z = (nd.vel.z + az * SUB_DT) * velDrag;

      const double vMag = nd.vel.length();
      if (vMag > velLim) nd.vel.multiplyScalar(velLim / vMag);

      const double dx = nd.vel.x * SUB_DT;
      const double dy = nd.vel.y * SUB_DT;
      const double dz = nd.vel.z * SUB_DT;
      nd.pos.x += dx;
      nd.pos.y += dy;
      nd.pos.z += dz;

      if (!std::isfinite(nd.pos.x) || !std::isfinite(nd.pos.y) || !std::isfinite(nd.pos.z)) {
        nd.pos.copy(nd.restPos);
        nd.vel.set(0, 0, 0);
      }

      // Safety envelope: never drop below road, never invert past vehicle bounds, never explode
      const double rx = nd.pos.x - nd.restPos.x;
      const double ry = nd.pos.y - nd.restPos.y;
      const double rz = nd.pos.z - nd.restPos.z;
      const double rMag = std::sqrt(rx * rx + ry * ry + rz * rz);
      if (rMag > maxDisp) {
        const double s = maxDisp / rMag;
        nd.pos.set(nd.restPos.x + rx * s, nd.restPos.y + ry * s, nd.restPos.z + rz * s);
      }
      // The rear has one station where the nose has three: its long beams buckle hard and would throw the light
      // bumper bar and the boot lid's edge up into the air.  A bumper rises only as far as it is pushed in, a lid
      // tents – it does not fly.
      if (nd.zone == JBeamZone::RearBumper || i == JB_TRUNK_L || i == JB_TRUNK_C || i == JB_TRUNK_R) {
        const double pushed = std::sqrt(rx * rx + rz * rz);
        const double maxLift = (nd.zone == JBeamZone::RearBumper) ? (0.03 + 0.30 * pushed)
                                                                  : std::min(0.05 + 0.90 * pushed, 0.30 * std::max(1.0, length() / 4.68));
        if (nd.pos.y - nd.restPos.y > maxLift) {
          nd.pos.y = nd.restPos.y + maxLift;
          if (nd.vel.y > 0.0) nd.vel.y = 0.0;
        }
      }
      nd.pos.x = std::clamp(nd.pos.x, xMin_ - hw * 0.25, xMax_ + hw * 0.25);
      nd.pos.y = std::clamp(nd.pos.y, yMin_ + 0.08, yMax_ + 0.72);
      nd.pos.z = std::clamp(nd.pos.z, zFront_ - 0.18, zRear_ + 0.18);

      maxStepVel = std::max(maxStepVel, vMag);
      maxFrameMove = std::max(maxFrameMove, std::sqrt(dx * dx + dy * dy + dz * dz));
    }

    // 4b. Monotonic longitudinal bulkhead stacking (non-interpenetration) in hyper-velocity regime!
    // Prevents front bumper/core/fender nodes from ever passing behind the firewall or turning meshes inside-out,
    // creating an authentic dense accordion metal pile even at 250-300 km/h!
    if (peakHyperLevel_ > 0.02) {
      auto enforceOrderZ = [&](int frontId, int backId, double minGap) {
        JBeamNode& nf = nodes_[static_cast<size_t>(frontId)];
        JBeamNode& nb = nodes_[static_cast<size_t>(backId)];
        const double overlap = (nf.pos.z + minGap) - nb.pos.z;
        if (overlap <= 0.0) return;
        const bool backLocked = (backId == JB_R_FLOOR_C);
        if (backLocked) {
          nf.pos.z = nb.pos.z - minGap;
          if (nf.vel.z > 0.0) nf.vel.z *= 0.25;
        } else {
          const double wSum = nf.invMass + nb.invMass;
          const double fShare = (wSum > 1e-6) ? (nf.invMass / wSum) : 0.5;
          const double bShare = 1.0 - fShare;
          nf.pos.z -= overlap * fShare;
          nb.pos.z += overlap * bShare;
          if (nb.anchorK > 0.0 && nb.pos.z > nb.anchorPos.z + 0.04) {
            nb.anchorPos.z += (nb.pos.z - nb.anchorPos.z) * 0.25;
          }
          if (nf.vel.z > nb.vel.z) {
            const double vAvg = (nf.vel.z * nf.mass + nb.vel.z * nb.mass) / std::max(1.0, nf.mass + nb.mass);
            nf.vel.z = vAvg;
            nb.vel.z = vAvg;
          }
        }
      };

      for (int pass = 0; pass < 2; pass++) {
        // Station 0 (bumper) stays strictly ahead of Station 1 (core support) and Station 2 (rails/engine)
        enforceOrderZ(JB_F_BUMP_L, JB_F_CORE_L, 0.06);
        enforceOrderZ(JB_F_BUMP_CL, JB_F_RAIL_L, 0.08);
        enforceOrderZ(JB_F_BUMP_C, JB_F_CORE_C, 0.06);
        enforceOrderZ(JB_F_BUMP_CR, JB_F_RAIL_R, 0.08);
        enforceOrderZ(JB_F_BUMP_R, JB_F_CORE_R, 0.06);
        // Station 1 (core support) stays ahead of Station 2 (struts/engine/hood)
        enforceOrderZ(JB_F_CORE_L, JB_F_STRUT_L, 0.08);
        enforceOrderZ(JB_F_CORE_C, JB_F_ENG_C, 0.08);
        enforceOrderZ(JB_F_CORE_C, JB_HOOD_MID, 0.07);
        enforceOrderZ(JB_F_CORE_R, JB_F_STRUT_R, 0.08);
        // Station 2 (engine bay / shock towers / rails) stacks cleanly ahead of Station 3 (firewall / A-pillar cowl)
        enforceOrderZ(JB_F_RAIL_L, JB_FW_SILL_L, 0.12);
        enforceOrderZ(JB_F_ENG_C, JB_FW_TUNNEL, 0.14);
        enforceOrderZ(JB_F_RAIL_R, JB_FW_SILL_R, 0.12);
        enforceOrderZ(JB_F_STRUT_L, JB_COWL_L, 0.12);
        enforceOrderZ(JB_HOOD_MID, JB_COWL_C, 0.10);
        enforceOrderZ(JB_F_STRUT_R, JB_COWL_R, 0.12);
        // Station 3 (firewall / cowl) stays ahead of Station 4 (B-pillar / mid-cabin)
        enforceOrderZ(JB_FW_SILL_L, JB_MID_SILL_L, 0.24);
        enforceOrderZ(JB_FW_TUNNEL, JB_MID_FLOOR_C, 0.26);
        enforceOrderZ(JB_FW_SILL_R, JB_MID_SILL_R, 0.24);
        enforceOrderZ(JB_COWL_L, JB_MID_BELT_L, 0.24);
        enforceOrderZ(JB_COWL_R, JB_MID_BELT_R, 0.24);
        // Station 4 (mid-cabin) stays ahead of Station 5 (rear floorpan / struts)
        enforceOrderZ(JB_MID_SILL_L, JB_R_RAIL_L, 0.32);
        enforceOrderZ(JB_MID_FLOOR_C, JB_R_FLOOR_C, 0.34);
        enforceOrderZ(JB_MID_SILL_R, JB_R_RAIL_R, 0.32);
        enforceOrderZ(JB_MID_BELT_L, JB_R_STRUT_L, 0.30);
        enforceOrderZ(JB_MID_BELT_R, JB_R_STRUT_R, 0.30);
      }
    }

    if (waves_.empty()) {
      if (maxStepVel < 0.025) {
        settleTimer_ += SUB_DT;
        if (settleTimer_ > 0.08) {
          for (JBeamNode& nd : nodes_) nd.vel.set(0, 0, 0);
          sleeping_ = true;
          break;
        }
      } else {
        settleTimer_ = 0.0;
      }
    }
  }

  updateCascade(nowSec);
  if (maxFrameMove > 1e-5 || !waves_.empty()) {
    dirty_ = true;
    return true;
  }
  return false;
}

void JBeamChassis::updateCascade(double nowSec) {
  JBeamCascade c;

  // 1. Structural totals & hood tent height
  for (int i = 0; i < JB_NODE_COUNT; i++) {
    const double d = nodes_[static_cast<size_t>(i)].pos.distanceTo(nodes_[static_cast<size_t>(i)].restPos);
    c.maxNodeDisp = std::max(c.maxNodeDisp, d);
    c.totalNodeDisp += d;
  }
  c.maxCrushCm = c.maxNodeDisp * 100.0;
  c.hoodTentLift = std::max(0.0, nodes_[JB_HOOD_MID].pos.y - nodes_[JB_HOOD_MID].restPos.y);

  for (const JBeamBeam& bm : beams_) {
    if (bm.buckled) c.buckledBeams++;
    if (bm.broken) c.brokenBeams++;
  }

  // 2. Per-wheel camber, toe, vertical offset & damage directly from shock-tower + rail plastic displacements!
  // Corners: 0=FL, 1=FR, 2=RL, 3=RR
  struct CornerNodes {
    int rail;
    int strut;
    int bumper;
    double sideSign;  // -1 left, +1 right
    double zSign;     // -1 front, +1 rear
  };
  const CornerNodes corners[4] = {
      {JB_F_RAIL_L, JB_F_STRUT_L, JB_F_BUMP_L, -1.0, -1.0},
      {JB_F_RAIL_R, JB_F_STRUT_R, JB_F_BUMP_R, +1.0, -1.0},
      {JB_R_RAIL_L, JB_R_STRUT_L, JB_R_BUMP_L, -1.0, +1.0},
      {JB_R_RAIL_R, JB_R_STRUT_R, JB_R_BUMP_R, +1.0, +1.0},
  };
  for (int i = 0; i < 4; i++) {
    const CornerNodes& cn = corners[i];
    const Vector3 dRail = nodeDisplacement(cn.rail);
    const Vector3 dStrut = nodeDisplacement(cn.strut);
    const Vector3 dBump = nodeDisplacement(cn.bumper);

    const double inwardZ = (cn.zSign < 0.0) ? std::max(0.0, dRail.z * 0.55 + dStrut.z * 0.45)
                                            : std::max(0.0, -(dRail.z * 0.55 + dStrut.z * 0.45));
    const double inwardX = -(dStrut.x * 0.65 + dRail.x * 0.35) * cn.sideSign;
    const double strutDrop = (dStrut.y - dRail.y);
    const double bumpCrush = dBump.length();

    const double dmg = clamp01((inwardZ * 2.15 + std::abs(inwardX) * 1.85 + bumpCrush * 0.45));
    c.wheelDamage[static_cast<size_t>(i)] = dmg;

    // Camber: top of wheel tilts inward/splayed (negative camber or dramatic splay on severe rail/strut pushback)
    const double rawCamber = cn.sideSign * (inwardZ * 1.45 + std::max(0.0, inwardX) * 1.35 + std::abs(strutDrop) * 0.85 + bumpCrush * 0.35);
    c.wheelCamberRad[static_cast<size_t>(i)] = std::clamp(rawCamber, -0.58, 0.58);

    // Toe: front rail pushed back bends tie-rod & control arm causing asymmetric toe-in/toe-out
    const double rawToe = cn.sideSign * (inwardZ * 0.92 + inwardX * 0.65 + bumpCrush * 0.18);
    c.wheelToeRad[static_cast<size_t>(i)] = std::clamp(rawToe, -0.42, 0.42);

    // Hub vertical displacement in wheel arch
    c.wheelOffsetY[static_cast<size_t>(i)] = std::clamp(-dRail.y * 0.35 + inwardZ * 0.14, -0.10, 0.14);

    // Catastrophic hyper-velocity strut/hub shear tears wheels cleanly off their bent mounts!
    if (i < 2) {
      c.wheelSheared[static_cast<size_t>(i)] =
          (peakHyperLevel_ > 0.12 && (inwardZ > 0.48 || dStrut.length() > 0.58 || dmg >= 0.96));
    } else {
      c.wheelSheared[static_cast<size_t>(i)] =
          (peakHyperLevel_ > 0.58 &&
           (inwardZ > 0.45 || dmg >= 0.92 ||
            (i == 2 && c.maxNodeDisp > 1.95) ||
            (i == 3 && peakHyperLevel_ > 0.88 && c.maxNodeDisp > 2.35)));
    }
  }

  // 3. Individual corner light bulb kill & flicker mapped directly to corner JBeam nodes!
  // 0=FL headlight/turn, 1=FR headlight/turn, 2=RL taillight/turn, 3=RR taillight/turn
  const int lampPrimary[4] = {JB_F_CORE_L, JB_F_CORE_R, JB_TRUNK_L, JB_TRUNK_R};
  const int lampSecondary[4] = {JB_F_BUMP_L, JB_F_BUMP_R, JB_R_BUMP_L, JB_R_BUMP_R};
  const int lampInner[4] = {JB_F_BUMP_CL, JB_F_BUMP_CR, JB_R_BUMP_C, JB_R_BUMP_C};
  const double frontCenterCrush = std::max(0.0, nodeDisplacement(JB_F_BUMP_C).z);
  for (int i = 0; i < 4; i++) {
    const Vector3 v1 = nodeDisplacement(lampPrimary[i]);
    const Vector3 v2 = nodeDisplacement(lampSecondary[i]);
    const Vector3 v3 = nodeDisplacement(lampInner[i]);
    const double sideSign = (i % 2 == 0) ? -1.0 : 1.0;
    const double zInSign = (i < 2) ? 1.0 : -1.0;
    // Measure direct inward crush into this corner's lamp housing (ignores benign tensile tug on intact offset corner!)
    const double c1 = std::max(0.0, v1.z * zInSign) + std::max(0.0, -v1.x * sideSign) * 0.55 + std::abs(v1.y) * 0.25;
    const double c2 = std::max(0.0, v2.z * zInSign) + std::max(0.0, -v2.x * sideSign) * 0.55 + std::abs(v2.y) * 0.25;
    const double outerCorner = std::max(c1, c2);
    // Only propagate inner bumper crush into a corner headlamp on center pole/wall hits or when that corner itself deforms
    // (preserves an intact opposite-side headlamp on 40% small-overlap offset impacts!).
    const double c3 = (i < 2 && (poleEnv_.active || outerCorner >= 0.07))
                          ? (std::max(0.0, v3.z) * 0.65 + std::max(0.0, -v3.x * sideSign) * 0.35)
                          : 0.0;
    const double localCrush = std::max({c1, c2, c3});
    // Heavy center pole/wall smash shatters adjacent front headlamp housings & wiring harness when corner pulls/crushes
    const double poleWrapBonus = (i < 2 && poleEnv_.active && frontCenterCrush > 0.32 && localCrush > 0.055) ? 0.38 : 0.0;
    const double lDmg = clamp01(c1 * 2.15 + c2 * 1.65 + c3 * 0.85 + poleWrapBonus);
    c.lampDamage[static_cast<size_t>(i)] = lDmg;
    if ((lDmg >= 0.46 && localCrush >= 0.14) || (poleWrapBonus > 0.0 && lDmg >= 0.42)) {
      c.lampState[static_cast<size_t>(i)] = LampDamageState::Killed;
      c.lampIntensity[static_cast<size_t>(i)] = 0.0;
    } else if (lDmg >= 0.20 && localCrush >= 0.055) {
      c.lampState[static_cast<size_t>(i)] = LampDamageState::Flickering;
      c.lampIntensity[static_cast<size_t>(i)] = electricalFlicker(nowSec, i, lDmg);
    } else {
      c.lampState[static_cast<size_t>(i)] = LampDamageState::Intact;
      c.lampIntensity[static_cast<size_t>(i)] = 1.0;
    }
  }

  // 4. Radiator & oil pan rupture driven directly by front core support & engine cradle crush!
  const double coreCrush = std::max(0.0, nodeDisplacement(JB_F_CORE_C).z);
  const double bumpCCrush = std::max(0.0, nodeDisplacement(JB_F_BUMP_C).z);
  const double engCrush = std::max(0.0, nodeDisplacement(JB_F_ENG_C).z);
  const double railMax = std::max(std::max(0.0, nodeDisplacement(JB_F_RAIL_L).z),
                                  std::max(0.0, nodeDisplacement(JB_F_RAIL_R).z));
  c.radiatorDamage = clamp01(coreCrush * 2.25 + bumpCCrush * 1.15 + railMax * 0.65);
  c.oilPanDamage = clamp01(engCrush * 2.45 + coreCrush * 0.90 + railMax * 0.70);
  c.radiatorRuptured = (c.radiatorDamage >= 0.36);
  c.oilPanRuptured = (c.oilPanDamage >= 0.44);

  cascade_ = c;
}

Vector3 JBeamChassis::nodeDisplacement(int id) const {
  if (id < 0 || id >= JB_NODE_COUNT) return Vector3(0, 0, 0);
  const JBeamNode& nd = nodes_[static_cast<size_t>(id)];
  return Vector3(nd.pos.x - nd.restPos.x, nd.pos.y - nd.restPos.y, nd.pos.z - nd.restPos.z);
}

double JBeamChassis::nodeCrushAlong(int id, const Vector3& inwardDir) const {
  const Vector3 d = nodeDisplacement(id);
  return d.x * inwardDir.x + d.y * inwardDir.y + d.z * inwardDir.z;
}

}  // namespace fs
