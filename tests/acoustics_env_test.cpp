// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit tests for the Acoustic Environment & Combat Audio 2.0 extension (`acoustics_env.h`):
 * zone presets, live environment classification, door occlusion, and the procedural
 * footstep / radio / alert / turret clips driven through a live `SpatialAudioEngine`.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "audio/acoustics_env.h"
#include "audio/spatial3d.h"
#include "platform/audio.h"
#include "platform/native/audio_native.h"
#include "platform/native/native.h"

using namespace fs;
using namespace fs::audio;

namespace {

void check(bool ok, const char* what) {
  if (ok) return;
  std::fprintf(stderr, "acoustics_env_test: FAIL: %s\n", what);
  std::abort();
}

void checkNear(double actual, double expected, double tol, const char* what) {
  if (std::fabs(actual - expected) <= tol) return;
  std::fprintf(stderr, "acoustics_env_test: FAIL: %s (actual=%.6f, expected=%.6f, tol=%.6f)\n",
               what, actual, expected, tol);
  std::abort();
}

bool sameText(const char* a, const char* b) {
  return a != nullptr && b != nullptr && std::string(a) == std::string(b);
}

// ---------------------------------------------------------------------------
// Zone presets
// ---------------------------------------------------------------------------

void testPresetAcousticZone() {
  const AcousticZoneProfile openAir = presetAcousticZone(AcousticZoneKind::OpenAir);
  check(openAir.kind == AcousticZoneKind::OpenAir, "open air keeps its kind");
  check(sameText(openAir.label, "OPEN ROOFTOP"), "open air label");
  checkNear(openAir.indoor_factor, 0.08, 1e-12, "open air indoor factor");
  checkNear(openAir.delay_left_s, 0.014, 1e-12, "open air left delay");
  checkNear(openAir.delay_right_s, 0.022, 1e-12, "open air right delay");
  checkNear(openAir.filter_hz, 1900.0, 1e-12, "open air filter");
  checkNear(openAir.return_gain, 0.10, 1e-12, "open air return gain");

  const AcousticZoneProfile garage = presetAcousticZone(AcousticZoneKind::ConcreteGarage);
  check(garage.kind == AcousticZoneKind::ConcreteGarage, "garage keeps its kind");
  check(sameText(garage.label, "CONCRETE GARAGE"), "garage label");
  checkNear(garage.indoor_factor, 0.82, 1e-12, "garage indoor factor");
  checkNear(garage.delay_left_s, 0.044, 1e-12, "garage left delay");
  checkNear(garage.delay_right_s, 0.069, 1e-12, "garage right delay");
  checkNear(garage.filter_hz, 3800.0, 1e-12, "garage filter");
  checkNear(garage.return_gain, 0.68, 1e-12, "garage return gain");

  const AcousticZoneProfile corridor = presetAcousticZone(AcousticZoneKind::SteelCorridor);
  check(corridor.kind == AcousticZoneKind::SteelCorridor, "corridor keeps its kind");
  check(sameText(corridor.label, "STEEL CORRIDOR"), "corridor label");
  checkNear(corridor.indoor_factor, 0.72, 1e-12, "corridor indoor factor");
  checkNear(corridor.delay_left_s, 0.028, 1e-12, "corridor left delay");
  checkNear(corridor.delay_right_s, 0.047, 1e-12, "corridor right delay");
  checkNear(corridor.filter_hz, 4600.0, 1e-12, "corridor filter");
  checkNear(corridor.return_gain, 0.58, 1e-12, "corridor return gain");

  const AcousticZoneProfile room = presetAcousticZone(AcousticZoneKind::TightRoom);
  check(room.kind == AcousticZoneKind::TightRoom, "tight room keeps its kind");
  check(sameText(room.label, "ENCLOSED ROOM"), "tight room label");
  checkNear(room.indoor_factor, 0.55, 1e-12, "tight room indoor factor");
  checkNear(room.delay_left_s, 0.017, 1e-12, "tight room left delay");
  checkNear(room.delay_right_s, 0.027, 1e-12, "tight room right delay");
  checkNear(room.filter_hz, 2400.0, 1e-12, "tight room filter");
  checkNear(room.return_gain, 0.42, 1e-12, "tight room return gain");

  // Heavier spaces always sound wetter and darker-to-brighter than the open rooftop.
  check(garage.indoor_factor > corridor.indoor_factor, "garage is wetter than corridor");
  check(corridor.indoor_factor > room.indoor_factor, "corridor is wetter than tight room");
  check(room.indoor_factor > openAir.indoor_factor, "tight room is wetter than open air");
  check(garage.return_gain > openAir.return_gain, "garage returns more than open air");
  check(garage.delay_left_s > openAir.delay_left_s, "garage delays longer than open air");
  check(garage.delay_left_s < garage.delay_right_s, "left delay leads the right delay");

  // Every preset must stay inside the range the reverb bus can actually render.
  const std::array<AcousticZoneProfile, 4> presets = {openAir, garage, corridor, room};
  for (const AcousticZoneProfile& p : presets) {
    check(p.indoor_factor >= 0.0 && p.indoor_factor <= 1.0, "preset indoor factor in range");
    check(p.delay_left_s >= 0.005 && p.delay_left_s <= 0.24, "preset left delay in range");
    check(p.delay_right_s >= 0.005 && p.delay_right_s <= 0.24, "preset right delay in range");
    check(p.filter_hz >= 400.0 && p.filter_hz <= 14000.0, "preset filter in range");
    check(p.return_gain >= 0.0 && p.return_gain <= 1.0, "preset return gain in range");
  }
}

// ---------------------------------------------------------------------------
// Environment classification
// ---------------------------------------------------------------------------

void testClassifyAcousticEnvironment() {
  // No ceiling at all: the open rooftop, whatever the walls and clearance say.
  {
    const AcousticZoneProfile p = classifyAcousticEnvironment(false, 0.0, 4);
    check(p.kind == AcousticZoneKind::OpenAir, "no roof classifies as open air");
    check(sameText(p.label, "OPEN ROOFTOP"), "no roof uses the rooftop label");
    checkNear(p.indoor_factor, 0.08, 1e-12, "no roof indoor factor");
  }

  // Low concrete ceiling hemmed in by walls: an enclosed room.
  {
    const AcousticZoneProfile p = classifyAcousticEnvironment(true, 2.6, 3);
    check(p.kind == AcousticZoneKind::TightRoom, "low ceiling with 3 walls is a tight room");
    check(sameText(p.label, "ENCLOSED ROOM"), "tight room label from classification");
    checkNear(p.indoor_factor, 0.55, 1e-12, "tight room indoor factor from classification");
    checkNear(p.delay_left_s, 0.017, 1e-12, "tight room left delay from classification");

    const AcousticZoneProfile edges = classifyAcousticEnvironment(true, 2.9, 4);
    check(edges.kind == AcousticZoneKind::TightRoom, "clearance boundary 2.9 m is a tight room");
  }

  // A low ceiling with too few walls is not yet a tight room; it falls through to the garage.
  {
    const AcousticZoneProfile p = classifyAcousticEnvironment(true, 2.6, 2);
    check(p.kind == AcousticZoneKind::ConcreteGarage, "low ceiling with 2 walls is a garage");
    checkNear(p.indoor_factor, 0.82, 1e-12, "two-wall low ceiling keeps full garage factor");
  }

  // Parking deck: ceiling under 5.5 m with walls around it.
  {
    const AcousticZoneProfile p = classifyAcousticEnvironment(true, 4.2, 2);
    check(p.kind == AcousticZoneKind::ConcreteGarage, "low deck with 2 walls is a garage");
    check(sameText(p.label, "CONCRETE GARAGE"), "garage label from classification");
    checkNear(p.indoor_factor, 0.82, 1e-12, "garage indoor factor from classification");
    checkNear(p.delay_left_s, 0.044, 1e-12, "garage left delay from classification");
    checkNear(p.filter_hz, 3800.0, 1e-12, "garage filter from classification");

    const AcousticZoneProfile boundary = classifyAcousticEnvironment(true, 5.5, 3);
    check(boundary.kind == AcousticZoneKind::ConcreteGarage, "clearance boundary 5.5 m is a garage");
  }

  // A tall roofed hall with all four walls still reads indoors, and wider walls soften it.
  {
    const AcousticZoneProfile wideOpen = classifyAcousticEnvironment(true, 12.0, 0);
    check(wideOpen.kind == AcousticZoneKind::ConcreteGarage, "tall roofed hall stays indoors");
    check(wideOpen.indoor_factor >= 0.62 && wideOpen.indoor_factor <= 0.85,
          "tall hall factor stays in the garage band");
    checkNear(wideOpen.indoor_factor, 0.62, 1e-12, "no nearby walls gives the driest hall");

    const AcousticZoneProfile wrapped = classifyAcousticEnvironment(true, 12.0, 4);
    checkNear(wrapped.indoor_factor, 0.85, 1e-12, "four nearby walls gives the wettest hall");

    const AcousticZoneProfile half = classifyAcousticEnvironment(true, 12.0, 2);
    check(half.indoor_factor > wideOpen.indoor_factor, "more walls mean more reflection");
    check(half.indoor_factor < wrapped.indoor_factor, "fewer walls mean less reflection");

    const AcousticZoneProfile clampedHigh = classifyAcousticEnvironment(true, 12.0, 9);
    checkNear(clampedHigh.indoor_factor, 0.85, 1e-12, "wall count clamps to four");

    const AcousticZoneProfile clampedLow = classifyAcousticEnvironment(true, 12.0, -3);
    checkNear(clampedLow.indoor_factor, 0.62, 1e-12, "negative wall count clamps to zero");
  }

  // Non-finite clearance never turns into a surprise interior.
  {
    const AcousticZoneProfile nan = classifyAcousticEnvironment(true, std::nan(""), 4);
    check(nan.kind == AcousticZoneKind::ConcreteGarage, "NaN clearance stays a garage");
    check(std::isfinite(nan.indoor_factor), "NaN clearance yields a finite factor");
    const AcousticZoneProfile inf = classifyAcousticEnvironment(true, 1e9, 4);
    check(inf.kind == AcousticZoneKind::ConcreteGarage, "huge clearance stays a garage");
  }
}

// ---------------------------------------------------------------------------
// Door occlusion
// ---------------------------------------------------------------------------

AcousticDoorObstacle makeDoor(double x, double z, double yaw, double openRatio) {
  AcousticDoorObstacle door;
  door.hinge_pos = Vector3(x, 0.0, z);
  door.half_extents = Vector3(0.62, 1.15, 0.08);
  door.yaw_rad = yaw;
  door.open_ratio = openRatio;
  return door;
}

void testDoorOcclusion() {
  // A closed door squarely between the source and the listener.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0)};
    const Vector3 source(0.6, 1.0, -3.0);
    const Vector3 listener(0.6, 1.0, 3.0);
    const double occlusion = evaluateDoorAcousticOcclusion(source, listener, doors);
    checkNear(occlusion, 0.58, 1e-9, "a fully closed door occludes 0.58");
    check(occlusion > 0.45, "a closed blocking door is a strong occluder");
  }

  // A fully open door lets the sound straight through.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 1.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), doors),
              0.0, 1e-12, "a fully open door occludes nothing");
  }

  // Half open: exactly half of the closed amount.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.5)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), doors),
              0.29, 1e-9, "a half open door halves the occlusion");
  }

  // Open ratios outside [0, 1] are clamped before they are used.
  {
    const std::vector<AcousticDoorObstacle> wide = {makeDoor(0.0, 0.0, 0.0, 4.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), wide),
              0.0, 1e-12, "an over-open ratio clamps to fully open");
    const std::vector<AcousticDoorObstacle> shut = {makeDoor(0.0, 0.0, 0.0, -2.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), shut),
              0.58, 1e-9, "a negative open ratio clamps to fully closed");
  }

  // The segment passes well beside the door.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0)};
    const Vector3 source(3.0, 1.0, -3.0);
    const Vector3 listener(3.0, 1.0, 3.0);
    checkNear(evaluateDoorAcousticOcclusion(source, listener, doors), 0.0, 1e-12,
              "a segment beside the door is not occluded");
  }

  // The segment passes through the doorway but above the slab's head.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 4.0, -3.0), Vector3(0.6, 4.0, 3.0), doors),
              0.0, 1e-12, "a segment over the lintel is not occluded");
  }

  // The segment passes through the doorway but under the floor line.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, -1.0, -3.0), Vector3(0.6, -1.0, 3.0), doors),
              0.0, 1e-12, "a segment under the threshold is not occluded");
  }

  // The segment stops short of the door.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0)};
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, -1.0), doors),
              0.0, 1e-12, "a segment ending before the door is not occluded");
  }

  // An empty door list, and a door with no usable slab, occlude nothing.
  {
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), {}),
              0.0, 1e-12, "no doors means no occlusion");
    AcousticDoorObstacle flat = makeDoor(0.0, 0.0, 0.0, 0.0);
    flat.half_extents = Vector3(0.0, 0.0, 0.0);
    checkNear(evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), {flat}),
              0.0, 1e-12, "a degenerate door occludes nothing");
  }

  // A rotated (90-degree) door: its slab now runs along the world -Z axis, so a segment along
  // world X crosses its thickness.
  {
    constexpr double kQuarterTurn = 1.57079632679489661923;
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, kQuarterTurn, 0.0)};
    check(evaluateDoorAcousticOcclusion(Vector3(-3.0, 1.0, -0.6), Vector3(3.0, 1.0, -0.6), doors) > 0.45,
          "a rotated door blocks a segment through its slab");
    checkNear(evaluateDoorAcousticOcclusion(Vector3(-3.0, 1.0, -3.0), Vector3(3.0, 1.0, -3.0), doors),
              0.0, 1e-12, "a rotated door is missed beyond its far edge");
    checkNear(evaluateDoorAcousticOcclusion(Vector3(-3.0, 1.0, 0.6), Vector3(3.0, 1.0, 0.6), doors),
              0.0, 1e-12, "a rotated door is missed on its hinge side");
  }

  // Two closed doors in the same path accumulate, then stop at the 0.78 ceiling.
  {
    std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, -1.5, 0.0, 0.0), makeDoor(0.0, 1.5, 0.0, 0.0)};
    const Vector3 source(0.6, 1.0, -3.0);
    const Vector3 listener(0.6, 1.0, 3.0);
    const double two = evaluateDoorAcousticOcclusion(source, listener, doors);
    checkNear(two, 0.78, 1e-9, "two closed doors cap at 0.78");
    check(two <= 0.78 + 1e-12, "door occlusion never exceeds 0.78");
    check(two > 0.45, "two closed doors are strongly occluding");

    doors.push_back(makeDoor(0.0, 0.0, 0.0, 0.0));
    const double three = evaluateDoorAcousticOcclusion(source, listener, doors);
    checkNear(three, 0.78, 1e-9, "three closed doors still cap at 0.78");

    // A second door off the path contributes nothing on its own.
    const std::vector<AcousticDoorObstacle> mixed = {makeDoor(0.0, 0.0, 0.0, 0.0),
                                                     makeDoor(9.0, 0.0, 0.0, 0.0)};
    checkNear(evaluateDoorAcousticOcclusion(source, listener, mixed), 0.58, 1e-9,
              "only doors on the segment contribute");
  }

  // Non-finite geometry is ignored instead of poisoning the result.
  {
    const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, std::nan(""), 0.0)};
    const double occlusion =
        evaluateDoorAcousticOcclusion(Vector3(0.6, 1.0, -3.0), Vector3(0.6, 1.0, 3.0), doors);
    check(std::isfinite(occlusion), "a NaN yaw yields a finite occlusion");
    checkNear(occlusion, 0.0, 1e-12, "a NaN yaw is skipped");
  }
}

// ---------------------------------------------------------------------------
// Clip names
// ---------------------------------------------------------------------------

void testFootstepClipNames() {
  check(sameText(footstepClipName(FootstepSurface::Concrete), "footstep_concrete"),
        "concrete footstep name");
  check(sameText(footstepClipName(FootstepSurface::Metal), "footstep_metal"),
        "metal footstep name");
  check(sameText(footstepClipName(FootstepSurface::Glass), "footstep_glass"),
        "glass footstep name");
  check(sameText(footstepClipName(FootstepSurface::WetPuddle), "footstep_wet"),
        "wet footstep name");
  check(sameText(footstepClipName(FootstepSurface::Wood), "footstep_wood"),
        "wood footstep name");

  // Every surface maps to a distinct clip name.
  const std::array<FootstepSurface, 5> surfaces = {
      FootstepSurface::Concrete, FootstepSurface::Metal, FootstepSurface::Glass,
      FootstepSurface::WetPuddle, FootstepSurface::Wood};
  for (std::size_t a = 0; a < surfaces.size(); ++a) {
    check(footstepClipName(surfaces[a]) != nullptr, "footstep name is never null");
    for (std::size_t b = a + 1; b < surfaces.size(); ++b) {
      check(!sameText(footstepClipName(surfaces[a]), footstepClipName(surfaces[b])),
            "footstep names are distinct");
    }
  }
}

// ---------------------------------------------------------------------------
// Live engine: reverb bus tuning, clip registration, playback
// ---------------------------------------------------------------------------

void mixStereo(std::vector<float>& out, int frames, double sampleRate = 48000.0) {
  out.assign(static_cast<std::size_t>(frames) * 2, 0.0f);
  audioNative::mix(out.data(), frames, sampleRate);
}

/**
 * Context time to hand out for one 4096-frame mix (4096 / 48000 s = 85.3 ms, plus slack) so the
 * host's mix head never runs ahead of the context clock.
 */
constexpr double kMixAdvanceMs = 90.0;

/** The two delay nodes of the shared reverb bus, left first. */
std::array<const audioNative::NodeInfo*, 2> reverbDelays(const AudioContext& ctx) {
  std::array<const audioNative::NodeInfo*, 2> out = {nullptr, nullptr};
  int found = 0;
  for (const audioNative::NodeInfo* node : audioNative::nodes(ctx)) {
    if (node->kind != "delay" || found >= 2) continue;
    out[static_cast<std::size_t>(found)] = node;
    ++found;
  }
  return out;
}

const audioNative::NodeInfo* firstNodeOfKind(const AudioContext& ctx, const std::string& kind) {
  for (const audioNative::NodeInfo* node : audioNative::nodes(ctx)) {
    if (node->kind == kind) return node;
  }
  return nullptr;
}

/**
 * The gain node that feeds `targetId` and nothing else is the next one up that chain: walking it
 * back from the loudspeakers reaches master gain, then the reverb return, without depending on
 * the order nodes were created in.
 */
const audioNative::NodeInfo* gainFeeding(const AudioContext& ctx, int targetId) {
  for (const audioNative::NodeInfo* node : audioNative::nodes(ctx)) {
    if (node->kind == "gain" && node->feeds(targetId)) return node;
  }
  return nullptr;
}

/** The reverb return gain: the gain stage that feeds the master gain. */
const audioNative::NodeInfo* reverbReturnGain(const AudioContext& ctx) {
  for (const audioNative::NodeInfo* node : audioNative::nodes(ctx)) {
    if (node->kind != "destination") continue;
    const audioNative::NodeInfo* master = gainFeeding(ctx, node->id);
    if (master == nullptr) continue;
    return gainFeeding(ctx, master->id);
  }
  return nullptr;
}

void testReverbProfileTuning() {
  plat::native::manualClock(true);
  audioNative::setAutoplayAllowed(true);
  audioNative::setStereoPanner(true);

  SpatialAudioEngine engine;
  check(engine.init(), "init engine for reverb profiling");
  AudioContext& ctx = engine.context();

  // The engine starts on its own default tuning: 19 ms / 31 ms, 2600 Hz, 0.45 return.
  {
    const auto delays = reverbDelays(ctx);
    check(delays[0] != nullptr && delays[1] != nullptr, "engine builds two reverb delay nodes");
    checkNear(delays[0]->param("delayTime").value, 0.019, 1e-9, "default left delay");
    checkNear(delays[1]->param("delayTime").value, 0.031, 1e-9, "default right delay");
    const audioNative::NodeInfo* filter = firstNodeOfKind(ctx, "biquad");
    check(filter != nullptr, "engine builds the reverb low-pass");
    checkNear(filter->param("frequency").value, 2600.0, 1e-9, "default reverb cutoff");
    const audioNative::NodeInfo* ret = reverbReturnGain(ctx);
    check(ret != nullptr, "engine builds the reverb return stage");
    checkNear(ret->param("gain").value, 0.45, 1e-9, "default reverb return gain");
  }

  // A concrete garage profile drives every part of the bus.
  {
    applyAcousticZoneToEngine(engine, presetAcousticZone(AcousticZoneKind::ConcreteGarage));
    const auto delays = reverbDelays(ctx);
    checkNear(delays[0]->param("delayTime").value, 0.044, 1e-9, "garage left delay applied");
    checkNear(delays[1]->param("delayTime").value, 0.069, 1e-9, "garage right delay applied");
    const audioNative::NodeInfo* filter = firstNodeOfKind(ctx, "biquad");
    checkNear(filter->param("frequency").value, 3800.0, 1e-9, "garage cutoff applied");
    checkNear(reverbReturnGain(ctx)->param("gain").value, 0.68, 1e-9,
              "garage return gain applied");
  }

  // An open rooftop profile moves the same nodes the other way.
  {
    applyAcousticZoneToEngine(engine, presetAcousticZone(AcousticZoneKind::OpenAir));
    const auto delays = reverbDelays(ctx);
    checkNear(delays[0]->param("delayTime").value, 0.014, 1e-9, "open air left delay applied");
    checkNear(delays[1]->param("delayTime").value, 0.022, 1e-9, "open air right delay applied");
    const audioNative::NodeInfo* filter = firstNodeOfKind(ctx, "biquad");
    checkNear(filter->param("frequency").value, 1900.0, 1e-9, "open air cutoff applied");
    checkNear(reverbReturnGain(ctx)->param("gain").value, 0.10, 1e-9,
              "open air return gain applied");
  }

  // Out-of-range requests clamp instead of reaching the graph raw.
  {
    engine.setReverbProfile(-5.0, 40.0, 20.0, 9.0);
    const auto delays = reverbDelays(ctx);
    checkNear(delays[0]->param("delayTime").value, 0.005, 1e-9, "left delay clamps at 5 ms");
    checkNear(delays[1]->param("delayTime").value, 0.24, 1e-9, "right delay clamps at 240 ms");
    const audioNative::NodeInfo* filter = firstNodeOfKind(ctx, "biquad");
    checkNear(filter->param("frequency").value, 400.0, 1e-9, "cutoff clamps at 400 Hz");
    checkNear(reverbReturnGain(ctx)->param("gain").value, 1.0, 1e-9,
              "return gain clamps at 1.0");

    engine.setReverbProfile(100.0, 0.0, 40000.0, -3.0);
    checkNear(reverbDelays(ctx)[0]->param("delayTime").value, 0.24, 1e-9,
              "left delay clamps at 240 ms");
    checkNear(reverbDelays(ctx)[1]->param("delayTime").value, 0.005, 1e-9,
              "right delay clamps at 5 ms");
    checkNear(firstNodeOfKind(ctx, "biquad")->param("frequency").value, 14000.0, 1e-9,
              "cutoff clamps at 14 kHz");
    checkNear(reverbReturnGain(ctx)->param("gain").value, 0.0, 1e-9,
              "return gain clamps at 0.0");
  }

  // Non-finite requests land on the safe low end and never break the graph.
  {
    engine.setReverbProfile(std::nan(""), std::nan(""), std::nan(""), std::nan(""));
    const auto delays = reverbDelays(ctx);
    check(std::isfinite(delays[0]->param("delayTime").value), "NaN leaves a finite left delay");
    check(std::isfinite(delays[1]->param("delayTime").value), "NaN leaves a finite right delay");
    check(std::isfinite(firstNodeOfKind(ctx, "biquad")->param("frequency").value),
          "NaN leaves a finite cutoff");
    check(std::isfinite(reverbReturnGain(ctx)->param("gain").value),
          "NaN leaves a finite return gain");

    engine.setReverbProfile(std::numeric_limits<double>::infinity(),
                            -std::numeric_limits<double>::infinity(),
                            std::numeric_limits<double>::infinity(), 0.5);
    checkNear(reverbDelays(ctx)[0]->param("delayTime").value, 0.24, 1e-9,
              "+inf delay clamps high");
    checkNear(reverbDelays(ctx)[1]->param("delayTime").value, 0.005, 1e-9,
              "-inf delay clamps low");
    checkNear(firstNodeOfKind(ctx, "biquad")->param("frequency").value, 14000.0, 1e-9,
              "+inf cutoff clamps high");
  }

  engine.shutdown();
}

void testExtendedClipsAndPlayback() {
  plat::native::manualClock(true);
  audioNative::setAutoplayAllowed(true);
  audioNative::setStereoPanner(true);

  // An uninitialized engine must ignore registration instead of crashing.
  {
    SpatialAudioEngine idle;
    check(!idle.initialized(), "engine starts uninitialized");
    registerExtendedCombatClips(idle);
    check(!idle.hasClip("footstep_concrete"), "no clips register on an idle engine");
    applyAcousticZoneToEngine(idle, presetAcousticZone(AcousticZoneKind::SteelCorridor));
  }

  std::size_t probeAlive = 0;
  {
    SpatialAudioEngine engine;
    check(engine.init(), "init engine for extended combat clips");
    AudioContext& ctx = engine.context();

    const std::array<const char*, 9> names = {
        "footstep_concrete", "footstep_metal", "footstep_glass", "footstep_wet",
        "footstep_wood",     "radio_ptt_open", "radio_ptt_close", "camera_alert",
        "turret_fire"};

    // Before registration only the zones are available.
    for (const char* name : names) {
      check(!engine.hasClip(name), "extended clip is absent before registration");
    }

    registerExtendedCombatClips(engine);

    for (const char* name : names) {
      check(engine.hasClip(name), "extended clip is registered");
      const AudioBuffer buf = engine.getClip(name);
      check(static_cast<bool>(buf), "extended clip buffer is valid");
      check(buf.numberOfChannels() == 1, "extended clip is mono");
      check(buf.length() > 256, "extended clip has a meaningful duration");
      check(buf.duration() > 0.0, "extended clip has non-zero duration");
      check(std::isfinite(buf.duration()), "extended clip duration is finite");

      // Every synthesized sample stays finite and inside the normaliser's headroom.
      const std::vector<float> data = buf.getChannelData(0);
      check(!data.empty(), "extended clip channel is not empty");
      float peak = 0.0f;
      double sumSq = 0.0;
      for (float s : data) {
        check(std::isfinite(s), "extended clip sample is finite");
        check(s >= -0.951f && s <= 0.951f, "extended clip sample stays inside headroom");
        peak = std::max(peak, std::fabs(s));
        sumSq += static_cast<double>(s) * s;
      }
      check(peak > 0.2f, "extended clip is not silent");
      check(std::sqrt(sumSq / static_cast<double>(data.size())) > 0.001,
            "extended clip has audible RMS");
    }

    // The expected clip lengths, as the module documents them.
    check(engine.getClip("camera_alert").duration() > 0.24 &&
              engine.getClip("camera_alert").duration() < 0.30,
          "camera alert lasts about a quarter second");
    check(engine.getClip("radio_ptt_open").duration() >= 0.10 &&
              engine.getClip("radio_ptt_open").duration() <= 0.14,
          "radio click lasts 0.10-0.14 s");
    check(engine.getClip("turret_fire").duration() > 0.15 &&
              engine.getClip("turret_fire").duration() < 0.22,
          "turret shot lasts about 0.18 s");
    for (FootstepSurface surface : {FootstepSurface::Concrete, FootstepSurface::Metal,
                                    FootstepSurface::Glass, FootstepSurface::WetPuddle,
                                    FootstepSurface::Wood}) {
      const double seconds = engine.getClip(footstepClipName(surface)).duration();
      check(seconds >= 0.16 && seconds <= 0.22, "footstep lasts 0.16-0.22 s");
    }

    // Registration is idempotent: a second pass replaces clips cleanly.
    registerExtendedCombatClips(engine);
    for (const char* name : names) {
      check(engine.hasClip(name), "extended clip survives re-registration");
    }

    // Every zone profile can be pushed onto a live bus.
    for (AcousticZoneKind kind : {AcousticZoneKind::OpenAir, AcousticZoneKind::ConcreteGarage,
                                  AcousticZoneKind::SteelCorridor, AcousticZoneKind::TightRoom}) {
      applyAcousticZoneToEngine(engine, presetAcousticZone(kind));
      const auto delays = reverbDelays(ctx);
      check(std::isfinite(delays[0]->param("delayTime").value), "live left delay is finite");
      check(std::isfinite(delays[1]->param("delayTime").value), "live right delay is finite");
    }

    // Each clip plays through the spatial engine and reaches the loudspeakers.  The manual clock
    // only ever moves forward: the host mixer keeps its own play head near the context clock, so
    // rewinding the clock while the mix head is ahead would leave a clip sounding in the past.
    for (const char* name : names) {
      engine.stopAll();

      SpatialSourceParams params;
      params.position = Vector3(-2.5, 0.0, -2.0);
      params.refDistance = 2.0;
      params.enableDoppler = false;
      params.indoorFactor = presetAcousticZone(AcousticZoneKind::ConcreteGarage).indoor_factor;

      const VoiceHandle handle = engine.playClip3D(name, params);
      check(handle != kInvalidVoice, "extended clip starts a voice");
      check(engine.activeVoiceCount() == 1, "extended clip voice is tracked");

      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      double energy = 0.0;
      for (float s : pcm) {
        check(std::isfinite(s), "extended clip mix stays finite");
        check(s >= -1.001f && s <= 1.001f, "extended clip mix stays inside [-1, 1]");
        energy += static_cast<double>(s) * s;
      }
      check(energy > 0.0, "extended clip mix is audible");

      check(engine.updateVoice(handle, params), "extended clip voice updates");
      engine.stopAll();
      check(engine.activeVoiceCount() == 0, "extended clip voice stops");

      // Keep the context clock just ahead of the mixed audio before the next clip starts.
      plat::native::advance(kMixAdvanceMs);
    }

    // Door occlusion feeds straight into the source params without breaking the mix.
    {
      engine.stopAll();
      plat::native::advance(kMixAdvanceMs);
      const AcousticZoneProfile garage = presetAcousticZone(AcousticZoneKind::ConcreteGarage);
      applyAcousticZoneToEngine(engine, garage);

      const std::vector<AcousticDoorObstacle> doors = {makeDoor(0.0, 0.0, 0.0, 0.0),
                                                       makeDoor(0.0, 1.0, 0.0, 0.25)};
      const Vector3 source(0.6, 1.0, -3.0);
      const Vector3 listener(0.6, 1.0, 3.0);

      SpatialSourceParams params;
      params.position = source;
      params.refDistance = 2.0;
      params.enableDoppler = false;
      params.indoorFactor = garage.indoor_factor;
      params.occlusion = evaluateDoorAcousticOcclusion(source, listener, doors);
      check(params.occlusion > 0.78 - 1e-9, "stacked doors saturate the occlusion send");
      check(params.occlusion <= 0.78 + 1e-12, "stacked doors respect the occlusion ceiling");

      engine.setListener(Listener3D{listener, Vector3(0.0, 0.0, -1.0), Vector3(0.0, 1.0, 0.0),
                                    Vector3(0.0, 0.0, 0.0)});
      check(engine.playClip3D("footstep_concrete", params) != kInvalidVoice,
            "footstep through a closed door still starts");

      std::vector<float> pcm;
      mixStereo(pcm, 4096);
      for (float s : pcm) {
        check(std::isfinite(s), "occluded footstep mix stays finite");
        check(s >= -1.001f && s <= 1.001f, "occluded footstep mix stays inside [-1, 1]");
      }
      engine.stopAll();
    }

    // Voice pruning still works for the extended clips.
    {
      plat::native::advance(kMixAdvanceMs);
      SpatialSourceParams params;
      params.position = Vector3(0.0, 0.0, -2.0);
      params.enableDoppler = false;
      check(engine.playClip3D("turret_fire", params) != kInvalidVoice, "play turret fire");
      check(engine.activeVoiceCount() == 1, "turret voice active");
      plat::native::advance(600.0);
      engine.updateAll();
      check(engine.activeVoiceCount() == 0, "finished turret voice is pruned");
    }

    engine.shutdown();
    check(!engine.initialized(), "engine reports uninitialized after shutdown");
    probeAlive = static_cast<std::size_t>(audioNative::alive());
  }

  check(audioDetail::endedCount() == 0, "no leaked ended handlers");
  check(probeAlive == 0, "no leaked audio host objects after engine shutdown");
}

// ---------------------------------------------------------------------------
// Direct synthesizer use outside an engine
// ---------------------------------------------------------------------------

void testDirectSynthesizers() {
  plat::native::manualClock(true);
  audioNative::setAutoplayAllowed(true);

  AudioContext ctx = AudioContext::create();
  check(static_cast<bool>(ctx), "create a bare context for the synthesizers");

  const std::array<AudioBuffer, 5> footsteps = {
      synthesizeFootstepClip(ctx, FootstepSurface::Concrete),
      synthesizeFootstepClip(ctx, FootstepSurface::Metal),
      synthesizeFootstepClip(ctx, FootstepSurface::Glass),
      synthesizeFootstepClip(ctx, FootstepSurface::WetPuddle),
      synthesizeFootstepClip(ctx, FootstepSurface::Wood)};

  const std::array<AudioBuffer, 4> others = {
      synthesizeRadioClickClip(ctx, false), synthesizeRadioClickClip(ctx, true),
      synthesizeAlertChirpClip(ctx), synthesizeTurretShotClip(ctx)};

  for (const AudioBuffer& buf : footsteps) {
    check(static_cast<bool>(buf), "direct footstep buffer is valid");
    check(buf.length() > 0, "direct footstep buffer has samples");
    const std::vector<float> data = buf.getChannelData(0);
    float peak = 0.0f;
    for (float s : data) {
      check(std::isfinite(s), "direct footstep sample is finite");
      peak = std::max(peak, std::fabs(s));
    }
    check(peak > 0.2f, "direct footstep is not silent");
  }

  for (const AudioBuffer& buf : others) {
    check(static_cast<bool>(buf), "direct effect buffer is valid");
    check(buf.length() > 0, "direct effect buffer has samples");
    const std::vector<float> data = buf.getChannelData(0);
    float peak = 0.0f;
    for (float s : data) {
      check(std::isfinite(s), "direct effect sample is finite");
      peak = std::max(peak, std::fabs(s));
    }
    check(peak > 0.2f, "direct effect is not silent");
  }

  // Opening and closing the PTT must not be the same sound.
  {
    const std::vector<float> open = synthesizeRadioClickClip(ctx, false).getChannelData(0);
    const std::vector<float> close = synthesizeRadioClickClip(ctx, true).getChannelData(0);
    check(open.size() != close.size(), "opening and closing PTT differ in length");
    double diff = 0.0;
    const std::size_t n = std::min(open.size(), close.size());
    for (std::size_t i = 0; i < n; ++i) {
      diff += std::fabs(static_cast<double>(open[i]) - static_cast<double>(close[i]));
    }
    check(diff / static_cast<double>(n) > 1e-4, "opening and closing PTT differ in timbre");
  }

  // Determinism: the same surface twice yields bit-identical PCM.
  {
    const std::vector<float> a = synthesizeFootstepClip(ctx, FootstepSurface::Metal).getChannelData(0);
    const std::vector<float> b = synthesizeFootstepClip(ctx, FootstepSurface::Metal).getChannelData(0);
    check(a.size() == b.size(), "deterministic footstep length");
    for (std::size_t i = 0; i < a.size(); ++i) {
      check(a[i] == b[i], "deterministic footstep samples");
    }
  }

  // A dead context yields an empty buffer instead of crashing.
  {
    AudioContext dead;
    check(!static_cast<bool>(dead), "empty context is falsy");
    check(!static_cast<bool>(synthesizeFootstepClip(dead, FootstepSurface::Wood)),
          "no footstep without a context");
    check(!static_cast<bool>(synthesizeRadioClickClip(dead, true)), "no radio click without a context");
    check(!static_cast<bool>(synthesizeAlertChirpClip(dead)), "no alert chirp without a context");
    check(!static_cast<bool>(synthesizeTurretShotClip(dead)), "no turret shot without a context");
  }
}

}  // namespace

int main() {
  testPresetAcousticZone();
  testClassifyAcousticEnvironment();
  testDoorOcclusion();
  testFootstepClipNames();
  testReverbProfileTuning();
  testExtendedClipsAndPlayback();
  testDirectSynthesizers();
  std::printf("acoustics_env_test: ALL PASSED\n");
  return 0;
}
