// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_destructible_world.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] pe_destructible_world_test: %s\n", msg);
    std::exit(1);
  }
}

bool finite3(double x, double y, double z) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

}  // namespace

int main() {
  using namespace pe::physics;

  // 1. Spatial Hash Grid Sleep & Tile Streaming Benchmark (0.00 ms idle CPU!)
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::OpenWorldSleepBenchmark;
    cfg.vehicle_kind = 2;
    cfg.speed_kmh = 64.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    check(sim.world().stats().objects_total >= 90,
          "Open-world sleep benchmark must spawn >= 90 streamable destructible props");
    check(sim.world().stats().objects_sleeping_intact == sim.world().stats().objects_total,
          "All intact props must start in SleepingIntact (0.00 ms CPU)");

    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 65; ++i) s = sim.step(0.016);
    check(s.world_stats.objects_sleeping_intact >= 70,
          "Distant open-world props (>80%) must remain SleepingIntact while vehicle drives");
    check(s.world_stats.signs_ampels_broken >= 1,
          "Nearby struck street props must wake and deform smoothly");

    // Verify O(1) user_tag & newlyStruckObjectIds() + streaming removeTile()
    DestructibleWorld3D w(4.0);
    const int sign_id = w.addStvoRoadSign("tile_A", 0.0, 0.0, 0.0, 0.0, SignPlateStyle::YieldTriangle205);
    const int tree_id = w.addRoadsideTree("tile_B", 20.0, 0.0, 0.0, 0.36, 5.4);
    w.setObjectUserTag(sign_id, 0xCAFEBABE1234ULL);
    w.setObjectUserTag(tree_id, 0xDEADBEEF5678ULL);
    check(w.objects()[static_cast<std::size_t>(sign_id)].user_tag == 0xCAFEBABE1234ULL,
          "setObjectUserTag must persist caller instance key");

    VehicleRigidState veh{};
    veh.x = -2.4; veh.y = 0.0; veh.z = 0.0;
    veh.vx = 14.0; veh.vz = 0.0;
    veh.heading_rad = 0.0;
    veh.mass_kg = 1550.0; veh.half_w = 0.94; veh.half_l = 2.35; veh.height = 1.5;
    std::vector<VehicleRigidState> vs = {veh};
    std::vector<VehicleImpactFeedback> fbs;
    std::vector<DestructibleContactHit> hits;
    std::vector<DestructibleAudioEvent> audio;
    bool caught_just_struck = false;
    for (int i = 0; i < 15; ++i) {
      vs[0].x += vs[0].vx * 0.016;
      w.step(0.016, vs, fbs, hits, audio);
      for (int nid : w.newlyStruckObjectIds()) {
        if (nid == sign_id && w.objects()[static_cast<std::size_t>(nid)].just_struck &&
            w.objects()[static_cast<std::size_t>(nid)].user_tag == 0xCAFEBABE1234ULL) {
          caught_just_struck = true;
        }
      }
    }
    check(caught_just_struck, "newlyStruckObjectIds() must report exact first-strike frame with user_tag");
    w.removeTile("tile_B");
    check(w.stats().objects_total == 1, "removeTile('tile_B') must cleanly unload streamed tile props");
  }

  // 2. Comfort Sign Gauntlet: Breakaway StVO Signs & Ampel Yield Smoothly
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::ComfortSignGauntlet;
    cfg.vehicle_kind = 0;
    cfg.speed_kmh = 54.0;
    cfg.breakaway_signs = true;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 110; ++i) s = sim.step(0.016);
    check(s.impacted && s.world_stats.signs_ampels_broken >= 2,
          "Comfort gauntlet must break through StVO signs & Ampel");
    check(s.veh_speed_kmh > 25.0,
          "Breakaway StVO signs must preserve comfortable driving speed instead of dead-stopping car");
    check(s.world_stats.total_jbeam_hits > 0 && s.world_stats.total_audio_events > 0,
          "DestructibleWorld3D must emit DriveSim JBeam hits and spatial audio events");
  }

  // 3. DIN EN 1317 Highway W-Beam Guardrail Oblique Redirection
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::WBeamGuardrailRedirect;
    cfg.vehicle_kind = 0;
    cfg.speed_kmh = 72.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 115; ++i) s = sim.step(0.016);
    check(s.impacted && s.world_stats.railings_guardrails_bent >= 1,
          "Oblique 72 km/h Passat must engage & deform W-beam guardrail");
    check(s.veh_z > -4.6, "EN 1317 W-beam guardrail must contain & redirect vehicle instead of tunneling");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Vehicle state after W-beam redirect must stay finite");
  }

  // 4. 12.2t Citaro Bus Full Boulevard: ZOB Canopy Pillar Bend, ESG Shatter & Zero-Clip Roof Support
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::CitaroFullBoulevard;
    cfg.vehicle_kind = 1;
    cfg.speed_kmh = 52.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 165; ++i) s = sim.step(0.016);
    check(s.world_stats.canopies_damaged >= 1 && s.world_stats.glass_panels_shattered >= 1,
          "12.2t Citaro Bus must damage ZOB DB703 canopy and shatter ESG glass");
    check(s.world_stats.max_pillar_bend_deg > 20.0 && s.world_stats.max_canopy_sag_m > 0.15,
          "ZOB canopy DB703 pillar must visibly bend and roof must sag onto bus roof");
    check(s.world_stats.max_canopy_sag_m < 1.25,
          "Canopy roof must rest on top of 3.06 m Citaro roof instead of clipping through cabin");
  }

  // 5. Upright Mature Roadside Tree Impact -> Trunk Arrest, 5 Falling Leafy Branches & PVB Windshield
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::TreeImpactBranchDrop;
    cfg.vehicle_kind = 0;
    cfg.speed_kmh = 48.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 115; ++i) s = sim.step(0.016);
    check(s.impacted && s.world_stats.trees_struck >= 1,
          "Passat 3BG @ 48 km/h must impact roadside deciduous tree");
    check(s.world_stats.branches_dropped >= 3,
          "Tree trunk impact shockwave must snap & drop >= 3 leafy branches");
    check(s.windshield_crack_01 > 0.55 && !s.side_glass_shattered,
          "48 km/h frontal tree crash must crack PVB windshield while keeping side ESG intact");
    check(s.veh_speed_kmh < 6.0 && s.veh_x < -7.4,
          "Mature 36 cm roadside tree must stop passenger car cleanly in front of upright trunk without tunneling");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Car state after upright tree arrest must stay finite");
  }

  // 6. Automatic GLB Bounding-Box Prop Classifier
  {
    DestructibleWorld3D w(4.0);
    GlbPropDescriptor shelter{};
    shelter.tile_key = "baunatal_zob";
    shelter.cx = 10.0; shelter.cz = 4.0;
    shelter.size_x = 4.8; shelter.size_y = 2.9; shelter.size_z = 2.0;
    shelter.has_glass_material = true;
    const int sid = w.addFromGlbDescriptor(shelter);
    check(w.objects()[static_cast<std::size_t>(sid)].kind == DestructibleKind::ZobCanopyShelter,
          "Wide glass GLB must auto-classify as ZobCanopyShelter");

    GlbPropDescriptor railing{};
    railing.tile_key = "baunatal_zob";
    railing.cx = 2.0; railing.cz = 2.0;
    railing.size_x = 2.4; railing.size_y = 1.05; railing.size_z = 0.12;
    railing.has_red_white_stripes = true;
    const int rid = w.addFromGlbDescriptor(railing);
    check(w.objects()[static_cast<std::size_t>(rid)].kind == DestructibleKind::ZobUmlaufsperreRailing,
          "Red/white barrier GLB must auto-classify as ZobUmlaufsperreRailing");
  }

  std::printf("[PASS] pe_destructible_world_test: PE 0.3.0 Unified DestructibleWorld3D verified!\n");
  return 0;
}
