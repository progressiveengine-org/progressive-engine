// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file vertical_traversal_test.cpp
 * @brief Unit tests for fs::spatial ladders, ziplines, and the traversal graph.
 */

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "spatial/vertical_traversal.h"

namespace {

using fs::Vector3;
using fs::spatial::LadderVolume;
using fs::spatial::stepLadderClimb;
using fs::spatial::stepZiplineRide;
using fs::spatial::VerticalTraversalGraph;
using fs::spatial::ZiplineTrack;

inline constexpr double kEps = 1e-6;
inline constexpr double kLooseEps = 1e-4;

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      ++failures;                                              \
    }                                                          \
  } while (0)

[[nodiscard]] inline bool approxEqual(double a, double b, double eps = kEps) noexcept {
  return std::abs(a - b) <= eps;
}

[[nodiscard]] inline bool approxVec(const Vector3& a, const Vector3& b,
                                    double eps = kEps) noexcept {
  return approxEqual(a.x, b.x, eps) && approxEqual(a.y, b.y, eps) && approxEqual(a.z, b.z, eps);
}

/** A 4.5 m fire-escape ladder against a wall whose normal points toward +Z. */
[[nodiscard]] LadderVolume makeLadder() {
  LadderVolume ladder{};
  ladder.id = 0;
  ladder.bottom_pos = Vector3{10.0, 2.0, -4.0};
  ladder.height_m = 4.5;
  ladder.facing_normal = Vector3{0.0, 0.0, 1.0};
  ladder.climb_speed_mps = 3.0;
  ladder.attach_radius_m = 1.45;
  return ladder;
}

/** A 20 m level zipline from a rooftop anchor down to a lower landing. */
[[nodiscard]] ZiplineTrack makeZipline() {
  ZiplineTrack zip{};
  zip.id = 0;
  zip.start_pos = Vector3{0.0, 18.0, 0.0};
  zip.end_pos = Vector3{20.0, 12.0, 0.0};
  zip.speed_mps = 10.0;
  zip.sag_m = 0.6;
  zip.attach_radius_m = 2.0;
  return zip;
}

// ---------------------------------------------------------------------------
// Ladder attach and climb
// ---------------------------------------------------------------------------

void testLadderSampleClimberPos() {
  const LadderVolume ladder = makeLadder();

  const Vector3 bottom = ladder.sampleClimberPos(0.0, 0.5);
  CHECK(approxVec(bottom, Vector3{10.0, 2.0, -3.5}),
        "the bottom sample stands 0.5 m out on +Z (got %.3f %.3f %.3f)", bottom.x, bottom.y,
        bottom.z);

  const Vector3 middle = ladder.sampleClimberPos(0.5, 0.5);
  CHECK(approxEqual(middle.y, 2.0 + 0.5 * 4.5), "the mid sample sits half way up (got %.3f)",
        middle.y);

  const Vector3 top = ladder.sampleClimberPos(1.0, 0.5);
  CHECK(approxEqual(top.y, ladder.topPos().y), "the top sample reaches the top lip (got %.3f)",
        top.y);

  // `t` is clamped on both sides.
  const Vector3 below = ladder.sampleClimberPos(-3.0, 0.5);
  CHECK(approxVec(below, bottom), "a negative t clamps to the bottom sample");
  const Vector3 above = ladder.sampleClimberPos(7.5, 0.5);
  CHECK(approxVec(above, top), "a t above one clamps to the top sample");

  // The default standoff matches the documented 0.42 m body offset.
  const Vector3 with_default = ladder.sampleClimberPos(0.0);
  CHECK(approxEqual(with_default.z, -4.0 + 0.42), "the default standoff is 0.42 m (got %.3f)",
        with_default.z);

  // The facing normal is unitized, so a scaled normal still yields the same offset.
  LadderVolume scaled = ladder;
  scaled.facing_normal = Vector3{0.0, 0.0, 7.0};
  const Vector3 scaled_pos = scaled.sampleClimberPos(0.0, 0.5);
  CHECK(approxVec(scaled_pos, bottom), "a non-unit facing normal is normalized");

  // A degenerate normal falls back to +Z.
  LadderVolume degenerate = ladder;
  degenerate.facing_normal = Vector3{0.0, 0.0, 0.0};
  const Vector3 fallback = degenerate.sampleClimberPos(0.0, 0.5);
  CHECK(approxVec(fallback, bottom), "a zero facing normal falls back to +Z");

  // A tilted horizontal normal keeps its horizontal component only.
  LadderVolume tilted = ladder;
  tilted.facing_normal = Vector3{0.0, 9.0, 2.0};
  const Vector3 tilted_pos = tilted.sampleClimberPos(0.0, 0.5);
  CHECK(approxEqual(tilted_pos.y, 2.0, kEps), "the standoff never lifts the climber (got %.3f)",
        tilted_pos.y);
  CHECK(approxEqual(tilted_pos.z, -3.5), "the horizontal part is unitized (got %.3f)",
        tilted_pos.z);
}

void testLadderAttach() {
  const LadderVolume ladder = makeLadder();

  double t = -1.0;
  // Standing at the bottom of the ladder, 0.3 m off the rails.
  CHECK(ladder.canAttach(Vector3{10.0, 2.0, -4.3}, &t), "the foot of the ladder is attachable");
  CHECK(approxEqual(t, 0.0, kLooseEps), "attaching at the foot starts at t = 0 (got %.3f)", t);

  // Mid climb: 2.25 m up the rails.
  t = -1.0;
  CHECK(ladder.canAttach(Vector3{10.2, 4.25, -4.1}, &t), "the middle of the ladder is attachable");
  CHECK(approxEqual(t, 0.5, kLooseEps), "attaching half way up starts at t = 0.5 (got %.3f)", t);

  // Grabbing the top lip from above the ladder.
  t = -1.0;
  CHECK(ladder.canAttach(Vector3{10.0, 6.9, -4.0}, &t),
        "the top lip stays grabbable inside the vertical slack");
  CHECK(approxEqual(t, 1.0, kLooseEps), "an over-top grab clamps to t = 1 (got %.3f)", t);

  // Too far to the side.
  t = -1.0;
  CHECK(!ladder.canAttach(Vector3{12.6, 4.25, -4.0}, &t), "a body 2.6 m to the side cannot attach");
  CHECK(approxEqual(t, 0.0, kEps), "a rejected attach leaves t untouched (got %.3f)", t);

  // Too high above the top lip.
  CHECK(!ladder.canAttach(Vector3{10.0, 7.6, -4.0}), "the band above the slack is out of reach");

  // Too far below the base.
  CHECK(!ladder.canAttach(Vector3{10.0, 1.0, -4.0}), "the band below the slack is out of reach");

  // Behind the ladder plane, past the attach radius.
  CHECK(!ladder.canAttach(Vector3{10.0, 4.25, -6.0}), "a body behind the ladder cannot attach");

  // The optional out parameter is allowed to be absent.
  CHECK(ladder.canAttach(Vector3{10.0, 3.0, -4.2}), "canAttach works without an out parameter");
}

void testLadderClimb() {
  const LadderVolume ladder = makeLadder();

  // 3 m/s over a 4.5 m ladder: one second covers 2/3 of the rungs.
  const auto rising = stepLadderClimb(ladder, 0.0, 1.0, 1.0);
  CHECK(approxEqual(rising.progress_t, 2.0 / 3.0, kLooseEps), "one second climbs 2/3 (got %.4f)",
        rising.progress_t);
  CHECK(!rising.reached_top, "the climber is not at the top yet");
  CHECK(!rising.reached_bottom, "the climber is not at the bottom");
  CHECK(approxVec(rising.position, ladder.sampleClimberPos(rising.progress_t)),
        "the step position matches the sampled climb pose");

  // Holding still keeps the progress.
  const auto idle = stepLadderClimb(ladder, 0.4, 0.0, 0.5);
  CHECK(approxEqual(idle.progress_t, 0.4, kLooseEps), "no input holds the progress (got %.4f)",
        idle.progress_t);
  CHECK(!idle.reached_top && !idle.reached_bottom, "idling at mid height reaches no end");

  // Reaching the top lip.
  const auto top = stepLadderClimb(ladder, 0.95, 1.0, 1.0);
  CHECK(top.reached_top, "climbing past the top sets reached_top");
  CHECK(approxEqual(top.progress_t, 1.0, kEps), "the climb clamps at t = 1 (got %.4f)",
        top.progress_t);
  CHECK(approxVec(top.position, ladder.sampleClimberPos(1.0)),
        "the top pose sits on the sampled lip");

  // Inside the end tolerance, a held upward input already counts as the top.
  const auto near_top = stepLadderClimb(ladder, 0.99999, 1.0, 0.0);
  CHECK(near_top.reached_top, "a hold within the end tolerance reports the top");
  CHECK(!near_top.reached_bottom, "the top is never reported as the bottom");

  // Climbing down to the foot.
  const auto bottom = stepLadderClimb(ladder, 0.05, -1.0, 1.0);
  CHECK(bottom.reached_bottom, "climbing down past the foot sets reached_bottom");
  CHECK(approxEqual(bottom.progress_t, 0.0, kEps), "the descent clamps at t = 0 (got %.4f)",
        bottom.progress_t);

  // Downward input at the foot is a no-op.
  const auto held = stepLadderClimb(ladder, 0.0, -1.0, 1.0);
  CHECK(held.reached_bottom, "pushing down at the foot keeps reached_bottom");
  CHECK(approxEqual(held.progress_t, 0.0, kEps), "the foot does not sink below t = 0");

  // A non-positive frame time does not move the climber.
  const auto frozen = stepLadderClimb(ladder, 0.3, 1.0, 0.0);
  CHECK(approxEqual(frozen.progress_t, 0.3, kEps), "a zero dt holds the progress");

  // A zero-height ladder must not divide by zero.
  LadderVolume flat = ladder;
  flat.height_m = 0.0;
  const auto degenerate = stepLadderClimb(flat, 0.0, 1.0, 1.0);
  CHECK(std::isfinite(degenerate.progress_t), "a zero-height ladder keeps a finite progress");
  CHECK(approxEqual(degenerate.progress_t, 1.0, kLooseEps),
        "a zero-height ladder is climbed at once (got %.4f)", degenerate.progress_t);
}

// ---------------------------------------------------------------------------
// Zipline geometry and ride
// ---------------------------------------------------------------------------

void testZiplineLengths() {
  ZiplineTrack zip = makeZipline();
  CHECK(approxEqual(zip.horizontalLength(), 20.0), "the horizontal span is 20 m (got %.4f)",
        zip.horizontalLength());
  CHECK(approxEqual(zip.chordLength(), std::sqrt(400.0 + 36.0)),
        "the 20 x 6 m chord is its euclidean length (got %.4f)", zip.chordLength());

  // A vertical drop has no horizontal extent.
  ZiplineTrack drop{};
  drop.start_pos = Vector3{0.0, 10.0, 0.0};
  drop.end_pos = Vector3{0.0, 2.0, 0.0};
  CHECK(approxEqual(drop.horizontalLength(), 0.0), "a vertical drop has a zero horizontal span");
  CHECK(approxEqual(drop.chordLength(), 8.0), "a vertical drop is 8 m long (got %.4f)",
        drop.chordLength());
}

void testZiplineSagAndTangent() {
  const ZiplineTrack zip = makeZipline();

  // The anchors are exact: no sag at either end.
  CHECK(approxVec(zip.samplePoint(0.0), zip.start_pos), "t = 0 samples the start anchor");
  CHECK(approxVec(zip.samplePoint(1.0), zip.end_pos), "t = 1 samples the end anchor");

  // The midpoint dips by exactly `sag_m` below the straight chord.
  const Vector3 mid = zip.samplePoint(0.5);
  const double chord_y = 0.5 * (zip.start_pos.y + zip.end_pos.y);
  CHECK(approxEqual(mid.x, 10.0), "the mid sample is half way across (got %.3f)", mid.x);
  CHECK(approxEqual(mid.y, chord_y - zip.sag_m), "the mid sample sags 0.60 m (got %.4f)", mid.y);

  // A quarter of the way the sag is only 3/4 of its full depth.
  const Vector3 quarter = zip.samplePoint(0.25);
  const double quarter_chord_y = zip.start_pos.y + (zip.end_pos.y - zip.start_pos.y) * 0.25;
  CHECK(approxEqual(quarter.y, quarter_chord_y - 0.75 * zip.sag_m),
        "the quarter sample sags 3/4 of the depth (got %.4f)", quarter.y);

  // `t` is clamped on both sides.
  CHECK(approxVec(zip.samplePoint(-2.0), zip.start_pos), "a negative t clamps to the start");
  CHECK(approxVec(zip.samplePoint(4.0), zip.end_pos), "a t above one clamps to the end");

  // Tangents are unit length everywhere and point start -> end horizontally.
  for (double t = 0.0; t <= 1.0 + 1e-9; t += 0.125) {
    const Vector3 tangent = zip.tangent(t);
    CHECK(approxEqual(tangent.length(), 1.0, kLooseEps), "the tangent is unit at t = %.3f (got %.5f)",
          t, tangent.length());
    CHECK(tangent.x > 0.0, "the tangent points toward +X at t = %.3f (got %.4f)", t, tangent.x);
  }

  // At mid span the sag bottoms out, so the tangent is the shallowest one.
  const Vector3 tangent_mid = zip.tangent(0.5);
  CHECK(approxEqual(tangent_mid.y, -0.3 / std::sqrt(1.0 + 0.09)),
        "the mid tangent follows the underlying chord slope (got %.5f)", tangent_mid.y);

  // Before the midpoint the cable still falls faster than the chord.
  const Vector3 tangent_start = zip.tangent(0.0);
  CHECK(tangent_start.y < tangent_mid.y, "the start tangent dives steeper than the mid (%.4f < %.4f)",
        tangent_start.y, tangent_mid.y);

  // The end tangent climbs back up relative to the mid.
  const Vector3 tangent_end = zip.tangent(1.0);
  CHECK(tangent_end.y > tangent_mid.y, "the end tangent rises back up (%.4f > %.4f)",
        tangent_end.y, tangent_mid.y);

  // A sag-free track has a constant tangent equal to the chord direction.
  ZiplineTrack taut = makeZipline();
  taut.sag_m = 0.0;
  const Vector3 taut_dir{20.0 / taut.chordLength(), -6.0 / taut.chordLength(), 0.0};
  CHECK(approxVec(taut.tangent(0.0), taut_dir, kLooseEps), "a taut cable keeps the chord tangent");
  CHECK(approxVec(taut.tangent(0.5), taut_dir, kLooseEps), "a taut cable never changes tangent");
}

void testZiplineAttach() {
  const ZiplineTrack zip = makeZipline();

  // Only the start anchor by default.
  bool reverse = true;
  CHECK(zip.canAttach(Vector3{0.5, 18.2, 0.4}, false, &reverse),
        "the start anchor is attachable");
  CHECK(!reverse, "a start grab is a forward ride");
  CHECK(!zip.canAttach(Vector3{19.6, 12.1, 0.0}, false, &reverse),
        "the end anchor is closed to a one-way track");

  // A bidirectional track opens the far anchor and reports the reverse ride.
  reverse = false;
  CHECK(zip.canAttach(Vector3{19.6, 12.1, 0.0}, true, &reverse),
        "the end anchor opens on a bidirectional track");
  CHECK(reverse, "an end grab is a reverse ride");

  // Out of reach of both anchors.
  reverse = true;
  CHECK(!zip.canAttach(Vector3{10.0, 15.0, 0.0}, true, &reverse),
        "mid span is not an attach point");
  CHECK(!reverse, "a rejected attach leaves the reverse flag cleared");

  // The optional out parameter is allowed to be absent.
  CHECK(zip.canAttach(Vector3{0.2, 18.0, 0.2}, true), "canAttach works without an out parameter");
}

void testZiplineRide() {
  const ZiplineTrack zip = makeZipline();
  const double chord = zip.chordLength();

  // 10 m/s over the chord for one second.
  const auto forward = stepZiplineRide(zip, 0.0, false, 1.0);
  CHECK(approxEqual(forward.progress_t, 10.0 / chord, kLooseEps),
        "one second covers 10 m of chord (got %.5f)", forward.progress_t);
  CHECK(!forward.finished, "a first second does not finish the ride");
  CHECK(forward.velocity.x > 0.0, "a forward ride moves toward +X (got %.4f)", forward.velocity.x);
  CHECK(approxEqual(forward.velocity.length(), zip.speed_mps, kLooseEps),
        "the ride speed matches the track speed (got %.4f)", forward.velocity.length());

  // The rider hangs below the cable.
  const Vector3 cable = zip.samplePoint(forward.progress_t);
  CHECK(approxEqual(forward.position.y, cable.y - 1.68, kLooseEps),
        "the rider hangs 1.68 m under the cable (got %.4f)", forward.position.y);
  CHECK(approxEqual(forward.position.x, cable.x), "the hang offset never moves the rider sideways");
  CHECK(approxEqual(forward.position.z, cable.z), "the hang offset never moves the rider sideways");

  // A custom hang offset is honoured.
  const auto low = stepZiplineRide(zip, 0.0, false, 1.0, 2.5);
  CHECK(approxEqual(low.position.y, cable.y - 2.5, kLooseEps),
        "the custom hang offset is applied (got %.4f)", low.position.y);

  // Riding all the way to the end anchor.
  const auto arrived = stepZiplineRide(zip, 0.9, false, 5.0);
  CHECK(arrived.finished, "overshooting the far anchor finishes the ride");
  CHECK(approxEqual(arrived.progress_t, 1.0, kEps), "the ride clamps at t = 1 (got %.5f)",
        arrived.progress_t);
  CHECK(approxVec(arrived.position, zip.samplePoint(1.0) - Vector3{0.0, 1.68, 0.0}),
        "the finished pose hangs under the far anchor");

  // Reversing from the end anchor.
  const auto backward = stepZiplineRide(zip, 1.0, true, 1.0);
  CHECK(approxEqual(backward.progress_t, 1.0 - 10.0 / chord, kLooseEps),
        "a reverse ride walks back along the chord (got %.5f)", backward.progress_t);
  CHECK(!backward.finished, "a first reverse second does not finish the ride");
  CHECK(backward.velocity.x < 0.0, "a reverse ride moves toward -X (got %.4f)", backward.velocity.x);
  CHECK(approxEqual(backward.velocity.length(), zip.speed_mps, kLooseEps),
        "a reverse ride keeps the track speed (got %.4f)", backward.velocity.length());

  // Riding all the way back to the start anchor.
  const auto returned = stepZiplineRide(zip, 0.05, true, 5.0);
  CHECK(returned.finished, "overshooting the start anchor finishes the reverse ride");
  CHECK(approxEqual(returned.progress_t, 0.0, kEps), "the reverse ride clamps at t = 0 (got %.5f)",
        returned.progress_t);
  CHECK(approxVec(returned.position, zip.samplePoint(0.0) - Vector3{0.0, 1.68, 0.0}),
        "the finished reverse pose hangs under the start anchor");

  // A zero frame time holds the rider still.
  const auto frozen = stepZiplineRide(zip, 0.4, false, 0.0);
  CHECK(approxEqual(frozen.progress_t, 0.4, kEps), "a zero dt holds the progress");
  CHECK(!frozen.finished, "a zero dt does not finish the ride");

  // A zero-length track must not divide by zero.
  ZiplineTrack stub{};
  stub.start_pos = Vector3{3.0, 9.0, 3.0};
  stub.end_pos = Vector3{3.0, 9.0, 3.0};
  const auto degenerate = stepZiplineRide(stub, 0.0, false, 1.0);
  CHECK(std::isfinite(degenerate.progress_t), "a zero-length track keeps a finite progress");
  CHECK(degenerate.finished, "a zero-length track finishes at once");
}

// ---------------------------------------------------------------------------
// VerticalTraversalGraph
// ---------------------------------------------------------------------------

void testGraphRegistration() {
  VerticalTraversalGraph graph;
  CHECK(graph.ladders().empty(), "a fresh graph has no ladders");
  CHECK(graph.ziplines().empty(), "a fresh graph has no ziplines");
  CHECK(graph.findLadder(1) == nullptr, "an empty graph finds no ladder");
  CHECK(graph.findZipline(1) == nullptr, "an empty graph finds no zipline");

  const LadderVolume ladder = makeLadder();
  const std::uint32_t ladder_id = graph.addLadder(ladder);
  const std::uint32_t zipline_id = graph.addZipline(makeZipline());
  CHECK(ladder_id != 0, "a registered ladder gets a non-zero id");
  CHECK(zipline_id != 0, "a registered zipline gets a non-zero id");
  CHECK(graph.ladders().size() == 1, "one ladder is registered");
  CHECK(graph.ziplines().size() == 1, "one zipline is registered");

  const LadderVolume* found_ladder = graph.findLadder(ladder_id);
  CHECK(found_ladder != nullptr, "the registered ladder is found by id");
  if (found_ladder != nullptr) {
    CHECK(approxVec(found_ladder->bottom_pos, ladder.bottom_pos), "the ladder keeps its base");
    CHECK(approxEqual(found_ladder->height_m, ladder.height_m), "the ladder keeps its height");
  }
  const ZiplineTrack* found_zip = graph.findZipline(zipline_id);
  CHECK(found_zip != nullptr, "the registered zipline is found by id");
  if (found_zip != nullptr) {
    CHECK(approxVec(found_zip->end_pos, makeZipline().end_pos), "the zipline keeps its far anchor");
  }
  CHECK(graph.findLadder(zipline_id + 1000) == nullptr, "an unknown ladder id finds nothing");
  CHECK(graph.findZipline(ladder_id + 1000) == nullptr, "an unknown zipline id finds nothing");

  // Two registrations produce two distinct ids.
  const std::uint32_t second = graph.addLadder(ladder);
  CHECK(second != ladder_id, "a second ladder gets its own id (%u vs %u)", second, ladder_id);
  CHECK(graph.findLadder(second) != nullptr, "the second ladder is found by id");
  CHECK(graph.ladders().size() == 2, "both ladders are registered");

  graph.clear();
  CHECK(graph.ladders().empty(), "clear drops every ladder");
  CHECK(graph.ziplines().empty(), "clear drops every zipline");
  CHECK(graph.findNearestAttachableLadder(Vector3{10.0, 2.0, -4.0}) == nullptr,
        "a cleared graph has no attachable ladder");
}

void testGraphNearestLadder() {
  VerticalTraversalGraph graph;

  LadderVolume low = makeLadder();
  low.bottom_pos = Vector3{10.0, 0.0, -4.0};
  low.height_m = 3.0;

  LadderVolume high = makeLadder();
  high.bottom_pos = Vector3{10.0, 9.0, -4.0};
  high.height_m = 3.0;

  graph.addLadder(low);
  graph.addLadder(high);

  double t = -1.0;
  const LadderVolume* near_low = graph.findNearestAttachableLadder(Vector3{10.0, 1.5, -4.3}, &t);
  CHECK(near_low != nullptr, "the ground-floor ladder is attachable");
  if (near_low != nullptr) {
    CHECK(approxVec(near_low->bottom_pos, low.bottom_pos), "the ground-floor ladder wins");
    CHECK(approxEqual(t, 0.5, kLooseEps), "the mid grab starts at t = 0.5 (got %.3f)", t);
  }

  t = -1.0;
  const LadderVolume* near_high = graph.findNearestAttachableLadder(Vector3{10.0, 10.5, -4.3}, &t);
  CHECK(near_high != nullptr, "the upper ladder is attachable");
  if (near_high != nullptr) {
    CHECK(approxVec(near_high->bottom_pos, high.bottom_pos), "the upper ladder wins");
    CHECK(approxEqual(t, 0.5, kLooseEps), "the upper mid grab starts at t = 0.5 (got %.3f)", t);
  }

  // Nothing in reach anywhere near either ladder.
  t = -1.0;
  CHECK(graph.findNearestAttachableLadder(Vector3{40.0, 4.0, 40.0}, &t) == nullptr,
        "a distant query attaches to nothing");
  CHECK(approxEqual(t, 0.0, kEps), "a failed query leaves t cleared (got %.3f)", t);

  // Two ladders in reach at once: the closer attach pose wins.
  VerticalTraversalGraph pair;
  LadderVolume left = makeLadder();
  left.bottom_pos = Vector3{0.0, 0.0, 0.0};
  left.height_m = 4.0;
  LadderVolume right = left;
  right.bottom_pos = Vector3{0.0, 0.0, 1.0};
  pair.addLadder(left);
  pair.addLadder(right);

  const LadderVolume* closest = pair.findNearestAttachableLadder(Vector3{0.0, 0.5, 1.4}, &t);
  CHECK(closest != nullptr, "one of the two stacked ladders is attachable");
  if (closest != nullptr) {
    CHECK(approxEqual(closest->bottom_pos.z, 1.0, kLooseEps),
          "the nearer ladder wins (got z = %.3f)", closest->bottom_pos.z);
  }
}

void testGraphNearestZipline() {
  VerticalTraversalGraph graph;

  ZiplineTrack first = makeZipline();
  ZiplineTrack second = makeZipline();
  second.start_pos = Vector3{0.0, 30.0, 40.0};
  second.end_pos = Vector3{20.0, 24.0, 40.0};

  graph.addZipline(first);
  graph.addZipline(second);

  bool reverse = true;
  const ZiplineTrack* near_first =
      graph.findNearestAttachableZipline(Vector3{0.4, 18.1, 0.2}, false, &reverse);
  CHECK(near_first != nullptr, "the first zipline anchor is attachable");
  if (near_first != nullptr) {
    CHECK(approxVec(near_first->start_pos, first.start_pos), "the first zipline wins");
    CHECK(!reverse, "a start grab is a forward ride");
  }

  reverse = true;
  const ZiplineTrack* near_second =
      graph.findNearestAttachableZipline(Vector3{0.2, 30.2, 40.3}, false, &reverse);
  CHECK(near_second != nullptr, "the second zipline anchor is attachable");
  if (near_second != nullptr) {
    CHECK(approxVec(near_second->start_pos, second.start_pos), "the second zipline wins");
  }

  // The far anchors stay closed unless the query asks for both directions.
  reverse = false;
  CHECK(graph.findNearestAttachableZipline(Vector3{19.8, 12.1, 0.1}, false, &reverse) == nullptr,
        "a far anchor is closed to a one-way query");
  const ZiplineTrack* reversed =
      graph.findNearestAttachableZipline(Vector3{19.8, 12.1, 0.1}, true, &reverse);
  CHECK(reversed != nullptr, "a far anchor opens to a bidirectional query");
  if (reversed != nullptr) {
    CHECK(approxVec(reversed->end_pos, first.end_pos), "the reversed query picks the first track");
    CHECK(reverse, "the reversed query reports a reverse ride");
  }

  // Nothing in reach.
  reverse = true;
  CHECK(graph.findNearestAttachableZipline(Vector3{-50.0, 0.0, -50.0}, true, &reverse) == nullptr,
        "a distant query attaches to nothing");
  CHECK(!reverse, "a failed query leaves the reverse flag cleared");
}

}  // namespace

int main() {
  testLadderSampleClimberPos();
  testLadderAttach();
  testLadderClimb();
  testZiplineLengths();
  testZiplineSagAndTangent();
  testZiplineAttach();
  testZiplineRide();
  testGraphRegistration();
  testGraphNearestLadder();
  testGraphNearestZipline();

  if (failures > 0) {
    std::printf("vertical_traversal_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("vertical_traversal_test: OK\n");
  return 0;
}
