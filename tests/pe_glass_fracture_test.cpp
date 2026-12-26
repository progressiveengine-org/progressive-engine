// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_glass_fracture.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] pe_glass_fracture_test: %s\n", msg);
    std::exit(1);
  }
}

}  // namespace

int main() {
  using namespace pe::physics;

  // 1. LaminatedPVB Windshield: Dynamic UV Spiderweb RGBA8, 3D PVB Bow, Punch-Through & Reset
  {
    GlassPaneConfig cfg{};
    cfg.regime = GlassRegime::LaminatedPVB;
    cfg.width_m = 1.46;
    cfg.height_m = 0.84;
    cfg.tex_width = 256;
    cfg.tex_height = 128;
    GlassFractureMesh ws(cfg);

    check(ws.intact() && !ws.cracked() && !ws.pvbPerforated(), "New PVB windshield must start intact");
    check(ws.texWidth() == 256 && ws.texHeight() == 128, "RGBA8 buffer dimensions must match config");
    check(ws.rgba8Texture().size() == 256u * 128u * 4u, "RGBA8 buffer byte count must be W*H*4");
    check(ws.textureDirty(), "Freshly initialized texture must start dirty for initial upload");
    ws.clearTextureDirty();
    check(!ws.textureDirty(), "clearTextureDirty() must clear dirty flag");

    // Strike off-center at (u=0.35, v=0.45) with moderate energy (180 J -> spiderweb + bow, NO tear)
    std::vector<GlassAudioEvent> audio;
    const bool hit1 = ws.strikeUv(0.35, 0.45, 180.0, 0.06, 0.0, 0.0, 10.0, &audio, 0);
    check(hit1 && ws.cracked() && !ws.pvbPerforated(),
          "180 J windshield impact must initiate spiderweb without tearing PVB membrane");
    check(ws.textureDirty(), "Strike must set textureDirty() for GPU upload");
    check(ws.crackSegments().size() >= 30u, "Spiderweb must generate radial + concentric crack segments");
    check(ws.displacePoint(0.35, 0.45) > 0.015 && ws.displacePoint(0.35, 0.45) > ws.displacePoint(0.90, 0.90),
          "3D PVB membrane bow must peak cleanly at the strike point (u=0.35, v=0.45)");
    check(ws.driverViewObscuration01() > 0.08, "Driver sight-zone obscuration must rise after spiderweb");
    check(!audio.empty() && audio[0].kind == GlassAudioKind::WindshieldSpiderweb,
          "Moderate laminated impact must emit WindshieldSpiderweb audio cue");

    // Verify RGBA8 texture actually wrote non-zero crack alpha (R) and perturbed normals (G/B) while A stays 255
    int cracked_px = 0;
    int normal_perturbed_px = 0;
    int hole_px_before = 0;
    const auto& buf = ws.rgba8Texture();
    for (std::size_t i = 0; i < buf.size(); i += 4u) {
      if (buf[i + 0u] > 40u) cracked_px += 1;
      if (buf[i + 1u] != 128u || buf[i + 2u] != 128u) normal_perturbed_px += 1;
      if (buf[i + 3u] < 128u) hole_px_before += 1;
    }
    check(cracked_px > 400 && normal_perturbed_px > 400,
          "RGBA8 texture must contain rasterized crack alpha & tangent-space crack bevel normals");
    check(hole_px_before == 0, "Unperforated PVB must keep cutout alpha A=255 everywhere");

    // Second severe strike (520 J) at (u=0.62, v=0.52) -> tears PVB membrane and cuts alpha hole!
    ws.clearTextureDirty();
    const bool hit2 = ws.strikeUv(0.62, 0.52, 520.0, 0.08, 0.0, 0.0, 16.0, &audio, 0);
    check(hit2 && ws.pvbPerforated() && ws.textureDirty(),
          "520 J strike must tear PVB interlayer and mark RGBA8 dirty");
    int hole_px_after = 0;
    for (std::size_t i = 0; i < buf.size(); i += 4u) {
      if (buf[i + 3u] < 128u) hole_px_after += 1;
    }
    check(hole_px_after > 20, "PVB perforation must punch a transparent cutout hole (A < 128)");

    // Reset (DriveSim KeyT repair) restores crystal-clear buffer & intact state
    ws.reset();
    check(ws.intact() && !ws.pvbPerforated() && ws.textureDirty(),
          "reset() must restore intact PVB windshield and mark texture dirty");
    check(ws.rgba8Texture()[0] == 0u && ws.rgba8Texture()[3] == 255u,
          "reset() must clear RGBA8 pixels back to transparent solid glass");
  }

  // 2. TemperedESG Side Door / Bus Shelter: Instant Whole-Pane Shatter + 180 Cubes + Crumbs + Bounce
  {
    GlassPaneConfig cfg{};
    cfg.regime = GlassRegime::TemperedESG;
    cfg.width_m = 0.80;
    cfg.height_m = 0.48;
    cfg.esg_cube_count = 180;
    cfg.transform.ox = 0.90; cfg.transform.oy = 1.15; cfg.transform.oz = 0.0;
    cfg.transform.rx = 0.0; cfg.transform.ry = 0.0; cfg.transform.rz = 1.0;
    cfg.transform.ux = 0.0; cfg.transform.uy = 1.0; cfg.transform.uz = 0.0;
    cfg.transform.nx = 1.0; cfg.transform.ny = 0.0; cfg.transform.nz = 0.0;
    GlassFractureMesh door(cfg);

    std::vector<GlassAudioEvent> audio;
    const bool sh = door.applyFrameRacking(22.0, 4.0, 0.0, 0.0, &audio, 2);
    check(sh && door.shattered(), "22 mm door frame crush must instantaneously shatter TemperedESG");
    check(door.cubes().size() == 180u, "TemperedESG must spawn 180 tumbling safety-glass dice");
    check(door.perimeterCrumbs().size() >= 24u, "TemperedESG must leave jagged weatherstrip perimeter crumbs");
    check(!audio.empty() && audio[0].kind == GlassAudioKind::TemperedEsgShatter,
          "TemperedESG shatter must emit TemperedEsgShatter audio cue");

    // Step ballistics with ground collision until cubes fall and settle
    std::vector<GlassBounceBox> boxes = {{-0.8, 0.8, 0.0, 0.95, -2.2, -1.0}};
    for (int i = 0; i < 140; ++i) door.step(0.016, 0.0, &boxes);
    int settled = 0;
    for (const auto& c : door.cubes()) {
      check(std::isfinite(c.px) && std::isfinite(c.py) && std::isfinite(c.pz), "ESG cube position must be finite");
      check(c.py >= 0.0, "ESG cubes must never fall below ground plane");
      if (c.settled) settled += 1;
    }
    check(settled > 100, "Majority of tempered ESG cubes must settle cleanly on ground");
  }

  // 3. AnnealedFloat Architectural Window: Large Sharp Voronoi Daggers (Wedged vs Detached)
  {
    GlassPaneConfig cfg{};
    cfg.regime = GlassRegime::AnnealedFloat;
    cfg.width_m = 2.0;
    cfg.height_m = 1.6;
    cfg.float_shard_count = 24;
    GlassFractureMesh win(cfg);

    std::vector<GlassAudioEvent> audio;
    check(win.strikeUv(0.5, 0.5, 45.0, 0.08, 0.0, 0.0, 3.0, &audio, 10),
          "45 J strike must break AnnealedFloat storefront window");
    check(win.stats().detached_shards > 0 && win.stats().wedged_shards > 0,
          "AnnealedFloat must leave outer border daggers wedged in frame while inner daggers fall out");
    const int wedged_before = win.stats().wedged_shards;
    check(win.strikeUv(0.5, 0.5, 90.0, 0.12, 0.0, 0.0, 5.0, &audio, 10),
          "Secondary shock must dislodge remaining frame-wedged daggers");
    check(win.stats().wedged_shards < wedged_before, "Secondary strike must reduce wedged dagger count");
  }

  // 4. 6-Pane Automotive VehicleGlassRig (DriveSim LocalImpact & JBeam Displacements)
  {
    VehicleGlassRig rig;
    rig.configureVehicle(false, 0.94, 2.35, 1.48, 256, 128);
    std::vector<GlassAudioEvent> audio;

    // Frontal pole strike -> cracks PVB windshield, keeps doors intact
    rig.applyVehicleImpact(-0.15, 0.92, -2.20, 0.0, 0.0, 1.0, 13.5, 14500.0,
                           true, false, 0.0, 0.0, -13.5, audio);
    auto s1 = rig.summary();
    check(s1.windshield_crack_01 > 0.35 && s1.shattered_esg_panes == 0,
          "Moderate frontal crash must spiderweb PVB windshield while leaving side ESG intact");

    // Severe right-door JBeam crush (24 mm) -> shatters DoorFR into 150 cubes
    rig.applyJBeamDisplacements(0.012, 0.015, 0.0, 0.0, 0.024, 0.0, 0.0, 0.0,
                                0.0, 0.0, 0.0, audio);
    auto s2 = rig.summary();
    check(s2.door_fr_shattered && !s2.door_fl_shattered && s2.shattered_esg_panes == 1,
          "24 mm right-front door JBeam crush must shatter DoorFR only");
    check(s2.total_active_cubes >= 150, "DoorFR shatter must spawn >= 150 active ESG cubes");

    // Vehicle repair / respawn reset
    rig.reset();
    auto s3 = rig.summary();
    check(s3.windshield_crack_01 == 0.0 && s3.shattered_esg_panes == 0 && s3.total_active_cubes == 0,
          "VehicleGlassRig::reset() must restore all 6 panes cleanly");
  }

  std::printf("[PASS] pe_glass_fracture_test: PE 0.3.0 3-Regime GlassFractureMesh & VehicleGlassRig verified!\n");
  return 0;
}
