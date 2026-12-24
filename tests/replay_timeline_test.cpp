// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file replay_timeline_test.cpp
 * @brief Unit tests for fs::replay: VisualPacker, ReplayCadence, ReplayTimeline
 *        and ReplayPlayback.
 */

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "core/replay_timeline.h"

namespace {

using namespace fs::replay;

int failures = 0;

#define CHECK(cond, ...)                                 \
  do {                                                   \
    if (!(cond)) {                                       \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);                          \
      std::printf("\n");                                 \
      ++failures;                                        \
    }                                                    \
  } while (0)

bool near(double a, double b, double eps = 1e-6) { return std::fabs(a - b) <= eps; }

/** The visual state a host would record: numbers, ints, bools, a text and an array. */
struct VisualState {
  double speed = 0.0;
  int gear = 1;
  bool braking = false;
  std::string label;
  std::vector<double> wheel_offsets = {0.0, 0.0, 0.0, 0.0};
};

PackedFields fieldsOf(VisualState& s) {
  return {
      {"speed", &s.speed},
      {"gear", &s.gear},
      {"braking", &s.braking},
      {"label", &s.label},
      {"wheels", &s.wheel_offsets},
  };
}

/** A quaternion from an axis and an angle, the usual right-handed convention. */
Pose7 poseFromAxisAngle(double ax, double ay, double az, double angle, double px, double py,
                        double pz) {
  const double len = std::sqrt(ax * ax + ay * ay + az * az);
  const double s = std::sin(angle * 0.5) / (len > 1e-12 ? len : 1.0);
  return Pose7{static_cast<float>(px),
               static_cast<float>(py),
               static_cast<float>(pz),
               static_cast<float>(ax * s),
               static_cast<float>(ay * s),
               static_cast<float>(az * s),
               static_cast<float>(std::cos(angle * 0.5))};
}

double quatLength(const Pose7& p) {
  return std::sqrt(static_cast<double>(p[3]) * p[3] + static_cast<double>(p[4]) * p[4] +
                   static_cast<double>(p[5]) * p[5] + static_cast<double>(p[6]) * p[6]);
}

// ------------------------------------------------------------------ VisualPacker

void testVisualPackerRoundTrip() {
  VisualPacker packer;
  VisualState a;
  a.speed = 12.5;
  a.gear = 3;
  a.braking = true;
  a.label = "hud-main";
  a.wheel_offsets = {0.25, -0.5, 1.75, 2.0};

  const std::vector<float> packed = packer.pack(fieldsOf(a));
  CHECK(packed.size() == 8, "packed size %zu (expected 8)", packed.size());
  CHECK(packer.packedFloatCount() == 8, "packedFloatCount %zu", packer.packedFloatCount());

  VisualState b;
  packer.unpack(packed, fieldsOf(b));
  CHECK(near(b.speed, 12.5, 1e-5), "speed %f", b.speed);
  CHECK(b.gear == 3, "gear %d", b.gear);
  CHECK(b.braking, "braking should round-trip true");
  CHECK(b.label == "hud-main", "label '%s'", b.label.c_str());
  CHECK(b.wheel_offsets.size() == 4, "array size %zu", b.wheel_offsets.size());
  CHECK(near(b.wheel_offsets[2], 1.75, 1e-5), "array[2] %f", b.wheel_offsets[2]);

  // The layout is fixed by the first pack: a later frame with the same keys
  // decodes with the same offsets even when the fields arrive reordered.
  VisualState c;
  c.speed = 40.0;
  c.gear = 6;
  c.braking = false;
  c.label = "hud-alt";
  c.wheel_offsets = {9.0, 8.0, 7.0, 6.0};
  PackedFields shuffled = fieldsOf(c);
  std::swap(shuffled[0], shuffled[1]);
  const std::vector<float> packed_c = packer.pack(shuffled);
  VisualState d;
  packer.unpack(packed_c, fieldsOf(d));
  CHECK(near(d.speed, 40.0, 1e-5), "reordered speed %f", d.speed);
  CHECK(d.gear == 6, "reordered gear %d", d.gear);
  CHECK(d.label == "hud-alt", "reordered label '%s'", d.label.c_str());

  // An unknown text decodes to an empty string rather than junk.
  std::vector<float> bogus = packed;
  bogus[3] = 999.0F;
  VisualState e;
  packer.unpack(bogus, fieldsOf(e));
  CHECK(e.label.empty(), "out-of-range text id should decode empty, got '%s'", e.label.c_str());

  // A short buffer decodes as zeros, never out of bounds.
  VisualState f;
  f.label = "keep";
  packer.unpack(std::vector<float>{}, fieldsOf(f));
  CHECK(near(f.speed, 0.0), "empty buffer speed %f", f.speed);
  CHECK(f.gear == 0, "empty buffer gear %d", f.gear);

  // reset() forgets the layout and the text table.
  packer.reset();
  CHECK(packer.packedFloatCount() == 0, "reset should clear measured size");
  packer.unpack(packed, fieldsOf(f));
  CHECK(near(f.speed, 0.0), "unpack before pack must be a no-op");

  VisualState g;
  g.label = "fresh";
  const std::vector<float> relaid = packer.pack(fieldsOf(g));
  CHECK(relaid.size() == 8, "re-packed size %zu", relaid.size());
  CHECK(near(relaid[3], 0.0), "the text table restarts at id 0, got %f", relaid[3]);
}

void testVisualPackerMix() {
  VisualPacker packer;
  VisualState a;
  a.speed = 10.0;
  a.gear = 1;
  a.braking = true;
  a.label = "on";
  a.wheel_offsets = {0.0, 0.0, 0.0, 0.0};

  VisualState b;
  b.speed = 20.0;
  b.gear = 4;
  b.braking = false;
  b.label = "off";
  b.wheel_offsets = {1.0, 2.0, 3.0, 4.0};

  const std::vector<float> pa = packer.pack(fieldsOf(a));
  const std::vector<float> pb = packer.pack(fieldsOf(b));

  // Only the listed keys move; everything else keeps the value of `a`.
  const std::vector<float> mixed = packer.mix(pa, pb, 0.25, {"speed", "wheels"});
  VisualState m;
  packer.unpack(mixed, fieldsOf(m));
  CHECK(near(m.speed, 12.5, 1e-5), "mixed speed %f", m.speed);
  CHECK(m.gear == 1, "unlisted int must keep a: %d", m.gear);
  CHECK(m.braking, "bools never smooth: expected true");
  CHECK(m.label == "on", "texts never smooth: '%s'", m.label.c_str());
  CHECK(near(m.wheel_offsets[3], 1.0, 1e-5), "array[3] %f", m.wheel_offsets[3]);

  // u == 0 and u == 1 are the endpoints.
  VisualState lo;
  packer.unpack(packer.mix(pa, pb, 0.0, {"speed", "wheels"}), fieldsOf(lo));
  CHECK(near(lo.speed, 10.0, 1e-5) && near(lo.wheel_offsets[1], 0.0, 1e-5), "u=0 should be a");
  VisualState hi;
  packer.unpack(packer.mix(pa, pb, 1.0, {"speed", "wheels"}), fieldsOf(hi));
  CHECK(near(hi.speed, 20.0, 1e-5) && near(hi.wheel_offsets[1], 2.0, 1e-5), "u=1 should be b");

  // Nothing listed: the result is `a` unchanged.
  VisualState still;
  packer.unpack(packer.mix(pa, pb, 0.75, {}), fieldsOf(still));
  CHECK(near(still.speed, 10.0, 1e-5), "no smooth keys should return a: %f", still.speed);

  // Mismatched buffers and a fresh packer both fall back to `a`.
  const std::vector<float> ragged = packer.mix(pa, std::vector<float>{1.0F}, 0.5, {"speed"});
  CHECK(ragged == pa, "mismatched sizes must return a");
  VisualPacker fresh;
  CHECK(fresh.mix(pa, pb, 0.5, {"speed"}) == pa, "unpacked layout must return a");

  // u beyond [0, 1] clamps instead of overshooting.
  VisualState over;
  packer.unpack(packer.mix(pa, pb, 4.0, {"speed"}), fieldsOf(over));
  CHECK(near(over.speed, 20.0, 1e-5), "u>1 should clamp to b: %f", over.speed);

  // A field a frame does not carry stays zero for that slot.
  VisualState sparse;
  sparse.speed = 5.0;
  const std::vector<float> partial = packer.pack(PackedFields{{"speed", &sparse.speed}});
  CHECK(partial.size() == 8, "a sparse frame keeps the layout width: %zu", partial.size());
  CHECK(near(partial[2], 0.0) && near(partial[4], 0.0), "missing fields pack as zero");
}

// --------------------------------------------------------------- interpolation

void testLerpAngles() {
  constexpr double kPi = std::numbers::pi;

  CHECK(near(lerpAngle(0.0, 1.0, 0.5), 0.5), "plain lerp %f", lerpAngle(0.0, 1.0, 0.5));

  // Across the +/-pi seam the short way round wins: 3.0 -> -3.0 goes forward
  // through pi, not back through zero.
  const double crossed = lerpAngle(3.0, -3.0, 0.5);
  CHECK(std::fabs(crossed) > 3.0, "seam crossing should stay near +/-pi, got %f", crossed);
  CHECK(near(std::remainder(crossed, 2.0 * kPi), kPi, 1e-6) ||
            near(std::remainder(crossed, 2.0 * kPi), -kPi, 1e-6),
        "midpoint of 3.0 -> -3.0 should be +/-pi, got %f", crossed);

  // Symmetry of the seam: the reverse crossing mirrors it.
  const double back = lerpAngle(-3.0, 3.0, 0.5);
  CHECK(near(crossed, -back, 1e-6), "seam crossings should mirror: %f vs %f", crossed, back);

  // -pi to +pi is the same angle: the delta is zero, so nothing moves.
  CHECK(near(lerpAngle(-kPi, kPi, 0.5), -kPi, 1e-6), "antipodal wrap %f",
        lerpAngle(-kPi, kPi, 0.5));

  // u clamps to [0, 1] on both ends.
  CHECK(near(lerpAngle(0.5, 1.0, -2.0), 0.5), "u<0 clamps to a: %f", lerpAngle(0.5, 1.0, -2.0));
  CHECK(near(lerpAngle(0.5, 1.0, 3.0), 1.0), "u>1 clamps to b: %f", lerpAngle(0.5, 1.0, 3.0));

  // A big wrap (+7 rad) folds into the short arc before the blend.
  const double wrapped = lerpAngle(0.0, 7.0, 0.5);
  CHECK(near(wrapped, (7.0 - 2.0 * kPi) * 0.5, 1e-6), "large delta should wrap: %f", wrapped);

  // Many turns round still resolve to the short arc.
  CHECK(near(lerpAngle(0.1, 0.1 + 6.0 * kPi, 1.0), 0.1, 1e-6), "full turns are a no-op");

  // NaN in the far end leaves the near end untouched.
  CHECK(near(lerpAngle(0.3, std::nan(""), 0.5), 0.3), "NaN target keeps a");
}

void testInterpolatePose7() {
  // Positions are plain linear lerp.
  const Pose7 a = poseFromAxisAngle(0, 1, 0, 0.0, 0.0, 0.0, 0.0);
  const Pose7 b = poseFromAxisAngle(0, 1, 0, 0.0, 10.0, 20.0, 30.0);
  const Pose7 mid = interpolatePose7(a, b, 0.5);
  CHECK(near(mid[0], 5.0, 1e-5) && near(mid[1], 10.0, 1e-5) && near(mid[2], 15.0, 1e-5),
        "position lerp %f %f %f", mid[0], mid[1], mid[2]);

  // A 90 degree turn about +Y, halfway. The blend is a normalized lerp of the
  // two unit quaternions, so both halves are averaged and then renormalized.
  const Pose7 q90 = poseFromAxisAngle(0, 1, 0, std::numbers::pi / 2.0, 0, 0, 0);
  const Pose7 half = interpolatePose7(Pose7{0, 0, 0, 0, 0, 0, 1}, q90, 0.5);
  CHECK(near(quatLength(half), 1.0, 1e-5), "blended quaternion must be normalized: %f",
        quatLength(half));
  const double mean_y = static_cast<double>(q90[4]) * 0.5;
  const double mean_w = (1.0 + static_cast<double>(q90[6])) * 0.5;
  const double mean_len = std::sqrt(mean_y * mean_y + mean_w * mean_w);
  CHECK(near(half[4], mean_y / mean_len, 1e-5), "half-turn qy %f", half[4]);
  CHECK(near(half[6], mean_w / mean_len, 1e-5), "half-turn qw %f", half[6]);
  CHECK(half[6] > half[4], "a 90 degree blend stays nearer identity than to b");

  // Shortest arc: q and -q are the same rotation, so the blend must take the
  // sign that keeps the path short instead of spinning the long way round.
  const Pose7 reverse{-std::pow(2.0F, -0.5F), 0, 0, 0, 0, 0, -std::pow(2.0F, -0.5F)};
  const Pose7 flipped = interpolatePose7(Pose7{0, 0, 0, 0, 0, 0, 1}, reverse, 0.5);
  const Pose7 direct = interpolatePose7(Pose7{0, 0, 0, 0, 0, 0, 1},
                                        Pose7{std::pow(2.0F, -0.5F), 0, 0, 0, 0, 0,
                                              std::pow(2.0F, -0.5F)},
                                        0.5);
  CHECK(near(flipped[3], direct[3], 1e-5) && near(flipped[6], direct[6], 1e-5),
        "sign flip should match the direct blend: (%f,%f) vs (%f,%f)", flipped[3], flipped[6],
        direct[3], direct[6]);
  CHECK(flipped[6] > 0.0F, "shortest-arc blend should keep w positive here: %f", flipped[6]);

  // Endpoints pass through unchanged (up to the normalization of a unit input).
  const Pose7 at_zero = interpolatePose7(q90, a, 0.0);
  CHECK(near(at_zero[4], q90[4], 1e-5) && near(at_zero[6], q90[6], 1e-5), "u=0 returns a");
  const Pose7 at_one = interpolatePose7(a, q90, 1.0);
  CHECK(near(at_one[4], q90[4], 1e-5) && near(at_one[6], q90[6], 1e-5), "u=1 returns b");

  // Degenerate input falls back to the identity rotation.
  const Pose7 zero_q{1.0F, 2.0F, 3.0F, 0.0F, 0.0F, 0.0F, 0.0F};
  const Pose7 degenerate = interpolatePose7(zero_q, zero_q, 0.5);
  CHECK(near(degenerate[3], 0.0) && near(degenerate[4], 0.0) && near(degenerate[5], 0.0) &&
            near(degenerate[6], 1.0),
        "zero quaternion should fall back to identity, got (%f,%f,%f,%f)", degenerate[3],
        degenerate[4], degenerate[5], degenerate[6]);
  CHECK(near(degenerate[0], 1.0, 1e-5), "positions still interpolate on a degenerate quat");

  // u clamps at both ends.
  const Pose7 clamped = interpolatePose7(a, b, -1.0);
  CHECK(near(clamped[0], 0.0, 1e-5), "u<0 clamps: %f", clamped[0]);
  const Pose7 clamped_hi = interpolatePose7(a, b, 2.0);
  CHECK(near(clamped_hi[0], 10.0, 1e-5), "u>1 clamps: %f", clamped_hi[0]);
}

// ----------------------------------------------------------------- ReplayCadence

void testReplayCadence() {
  ReplayCadence cadence;
  CHECK(cadence.primary_step_s == 0.1 && cadence.secondary_step_s == 0.2 &&
            cadence.tertiary_step_s == 0.5,
        "default cadence should be 0.1/0.2/0.5");

  int primary = 0;
  int secondary = 0;
  int tertiary = 0;
  for (int tick = 0; tick <= 10; ++tick) {
    const double t = static_cast<double>(tick) * 0.1;
    if (const std::optional<ReplayCadence::Due> due = cadence.due(t)) {
      ++primary;
      if (due->secondary) ++secondary;
      if (due->tertiary) ++tertiary;
    }
  }
  CHECK(primary == 11, "primary fires every 0.1 s: %d", primary);
  CHECK(secondary == 6, "secondary fires every 0.2 s: %d", secondary);
  CHECK(tertiary == 3, "tertiary fires every 0.5 s: %d", tertiary);

  // Nothing is due between the primary steps.
  ReplayCadence gate;
  CHECK(gate.due(0.0).has_value(), "t = 0 is due");
  CHECK(!gate.due(0.05).has_value(), "0.05 s is not due");
  CHECK(gate.due(0.1).has_value(), "0.1 s is due");
  const std::optional<ReplayCadence::Due> at_point_two = gate.due(0.2);
  CHECK(at_point_two.has_value() && at_point_two->secondary, "0.2 s is a secondary step");
  CHECK(!at_point_two->tertiary, "0.2 s is not a tertiary step");

  // A late tick does not burst: the next step is one cadence forward at most.
  ReplayCadence stalled;
  CHECK(stalled.due(0.0).has_value(), "stalled start");
  CHECK(stalled.due(0.35).has_value(), "a late tick is due");
  CHECK(stalled.due(0.36).has_value(), "the cadence re-arms just behind the late tick");

  // Broken steps fall back to the floor and still terminate.
  ReplayCadence broken;
  broken.primary_step_s = 0.0;
  broken.secondary_step_s = -1.0;
  broken.tertiary_step_s = std::nan("");
  // Ten ticks per floor step, so only every tenth one is due.
  int fired = 0;
  for (int i = 0; i < 100; ++i)
    if (broken.due(static_cast<double>(i) * 1e-5).has_value()) ++fired;
  CHECK(fired > 0 && fired <= 12, "degenerate steps should still gate, fired %d", fired);
  CHECK(fired >= 9, "the floor should fire about every tenth tick, fired %d", fired);

  // A 60 Hz cadence works the same way.
  ReplayCadence fast;
  fast.primary_step_s = 1.0 / 60.0;
  fast.secondary_step_s = 1.0 / 30.0;
  fast.tertiary_step_s = 1.0 / 10.0;
  int fast_primary = 0;
  for (int i = 0; i < 60; ++i)
    if (fast.due(static_cast<double>(i) / 60.0).has_value()) ++fast_primary;
  CHECK(fast_primary >= 58 && fast_primary <= 60, "60 Hz fires nearly every tick: %d",
        fast_primary);

  // reset() re-arms from zero.
  cadence.reset();
  CHECK(cadence.due(0.0).has_value(), "reset re-arms the cadence");
}

// ---------------------------------------------------------------- ReplayTimeline

ReplayKeyFrame makeFrame(double t, float x) {
  ReplayKeyFrame frame;
  frame.t = t;
  frame.subject_pose = Pose7{x, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  return frame;
}

void testReplayTimeline() {
  ReplayTimeline timeline(180.0);
  CHECK(timeline.empty() && timeline.frameCount() == 0, "a new timeline is empty");
  CHECK(near(timeline.start(), 0.0) && near(timeline.end(), 0.0) && near(timeline.duration(), 0.0),
        "an empty timeline has a zero window");
  const FrameBracket none = timeline.findBracket(1.0);
  CHECK(!none.valid && none.index_a == 0 && none.index_b == 0 && near(none.u, 0.0),
        "an empty timeline has no bracket");
  CHECK(timeline.recentMarkerAt(0.0) == nullptr, "no markers yet");

  timeline.clear("subject-7");
  CHECK(timeline.subjectTag() == "subject-7", "subject tag '%s'", timeline.subjectTag().c_str());

  for (int i = 0; i <= 20; ++i) timeline.pushFrame(makeFrame(static_cast<double>(i) * 0.1, static_cast<float>(i)));
  CHECK(timeline.frameCount() == 21, "frame count %zu", timeline.frameCount());
  CHECK(near(timeline.start(), 0.0) && near(timeline.end(), 2.0) && near(timeline.duration(), 2.0),
        "window %.3f .. %.3f", timeline.start(), timeline.end());

  // Bracketing: exact hits land on a frame, in-betweens interpolate.
  const FrameBracket exact = timeline.findBracket(0.5);
  CHECK(exact.valid && exact.index_a == 5 && exact.index_b == 5 && near(exact.u, 0.0),
        "exact hit at 0.5 s: a=%zu b=%zu u=%f", exact.index_a, exact.index_b, exact.u);

  const FrameBracket mid = timeline.findBracket(0.53);
  CHECK(mid.valid && mid.index_a == 5 && mid.index_b == 6, "bracket indices a=%zu b=%zu",
        mid.index_a, mid.index_b);
  CHECK(mid.u > 0.25 && mid.u < 0.35, "bracket u %f should be about 0.3", mid.u);

  // Out-of-range times clamp to the window ends.
  const FrameBracket before = timeline.findBracket(-100.0);
  CHECK(before.valid && before.index_a == 0 && before.index_b == 0, "before start clamps to front");
  const FrameBracket after = timeline.findBracket(999.0);
  CHECK(after.valid && after.index_a == 20 && after.index_b == 20, "after end clamps to back");
  const FrameBracket nan_bracket = timeline.findBracket(std::nan(""));
  CHECK(nan_bracket.valid && nan_bracket.index_a == 0, "NaN time clamps to the front");

  // Markers stay ordered however they arrive.
  timeline.addMarker(ReplayMarker{.t = 1.5, .category = "kill", .label = "late", .severity = 3});
  timeline.addMarker(ReplayMarker{.t = 0.4, .category = "violation", .label = "early", .severity = 1});
  timeline.addMarker(ReplayMarker{.t = 1.5, .category = "headshot", .label = "same-time", .severity = 3});
  CHECK(timeline.markers().size() == 3, "marker count %zu", timeline.markers().size());
  CHECK(timeline.markers()[0].label == "early" && near(timeline.markers()[0].t, 0.4),
        "markers should be sorted by time");
  CHECK(timeline.markers()[1].label == "late" && timeline.markers()[2].label == "same-time",
        "equal times keep insertion order");

  // recentMarkerAt: the newest marker inside [t - lookback, t + 0.2].
  CHECK(timeline.recentMarkerAt(0.4) != nullptr, "a marker exactly at t is recent");
  CHECK(timeline.recentMarkerAt(0.5) != nullptr && timeline.recentMarkerAt(0.5)->label == "early",
        "lookback reaches back");
  CHECK(timeline.recentMarkerAt(0.2) != nullptr, "the 0.2 s look-ahead includes the boundary");
  CHECK(timeline.recentMarkerAt(0.1) == nullptr, "a marker 0.3 s ahead is not recent");
  const ReplayMarker* newest = timeline.recentMarkerAt(1.6, 4.0);
  CHECK(newest != nullptr && newest->label == "same-time", "the newest marker wins: '%s'",
        newest != nullptr ? newest->label.c_str() : "null");
  CHECK(timeline.recentMarkerAt(1.6, 0.05) == nullptr, "a short lookback misses the marker");
  CHECK(timeline.recentMarkerAt(10.0, 1.0) == nullptr, "far in the future there is nothing");
}

void testReplayTimelineTrim() {
  ReplayTimeline timeline(2.0);
  CHECK(near(timeline.start(), 0.0) && near(timeline.end(), 0.0), "empty window");

  // 100 frames at 0.1 s = a 9.9 s recording in a 2 s window. Trimming only
  // happens in batches, so the deque stays a little longer than the window.
  for (int i = 0; i < 100; ++i) {
    ReplayKeyFrame frame = makeFrame(static_cast<double>(i) * 0.1, static_cast<float>(i));
    timeline.pushFrame(std::move(frame));
    if (i % 10 == 0)
      timeline.addMarker(ReplayMarker{.t = static_cast<double>(i) * 0.1,
                                      .category = "tick",
                                      .label = "tick",
                                      .severity = 0});
  }
  CHECK(timeline.frameCount() < 100, "the ring buffer should have trimmed: %zu",
        timeline.frameCount());
  CHECK(timeline.frameCount() > 0, "the ring buffer kept nothing");
  CHECK(timeline.start() > 1.0, "the window should start well past zero: %f", timeline.start());
  CHECK(near(timeline.end(), 9.9), "the newest frame is kept: %f", timeline.end());
  CHECK(timeline.end() - timeline.start() >= 2.0,
        "the kept span should cover the window: %f", timeline.end() - timeline.start());

  // Markers older than the kept front are pruned with the frames.
  for (const ReplayMarker& marker : timeline.markers())
    CHECK(marker.t >= timeline.start(), "marker at %f survived before the front %f", marker.t,
          timeline.start());
  CHECK(!timeline.markers().empty(), "recent markers should survive the trim");

  // The physical front frame always carries the visual state forward.
  for (const ReplayKeyFrame& frame : timeline.frames())
    CHECK(std::isfinite(frame.t), "frame times stay finite");

  // A longer keep window trims less.
  ReplayTimeline generous(60.0);
  for (int i = 0; i < 100; ++i) generous.pushFrame(makeFrame(static_cast<double>(i) * 0.1, 0.0F));
  CHECK(generous.frameCount() == 100, "a 60 s window keeps everything: %zu",
        generous.frameCount());

  // setMaxKeepSeconds accepts nonsense without breaking the window.
  generous.setMaxKeepSeconds(std::nan(""));
  CHECK(generous.frameCount() == 100, "a bad keep window must not drop frames");

  // clear() empties both frames and markers.
  generous.clear();
  CHECK(generous.empty() && generous.markers().empty(), "clear should drop frames and markers");
  CHECK(generous.subjectTag().empty(), "clear without a tag resets it");
}

void testReplayTimelineCarriesVisualState() {
  ReplayTimeline timeline(1.0);
  auto part = std::make_shared<const std::vector<float>>(std::vector<float>{1.0F, 2.0F});

  // Only every fifth frame carries the packed visual state, the way a host
  // records cheap fields less often. Once the front is trimmed away, the first
  // frame that stays must inherit the last part it does not have.
  for (int i = 0; i < 200; ++i) {
    ReplayKeyFrame frame = makeFrame(static_cast<double>(i) * 0.05, static_cast<float>(i));
    if (i % 5 == 0) frame.packed_visual = part;
    timeline.pushFrame(std::move(frame));
  }
  CHECK(timeline.frameCount() < 200, "the 1 s window should trim: %zu", timeline.frameCount());
  CHECK(timeline.frames().front().packed_visual != nullptr,
        "the kept front frame must inherit the packed visual state");
  CHECK(timeline.frames().front().packed_visual->size() == 2, "the carried part is the same one");
}

// ---------------------------------------------------------------- ReplayPlayback

void testReplayPlaybackClock() {
  ReplayTimeline timeline;
  for (int i = 0; i <= 100; ++i)
    timeline.pushFrame(makeFrame(static_cast<double>(i) * 0.1, static_cast<float>(i)));
  CHECK(near(timeline.start(), 0.0) && near(timeline.end(), 10.0), "10 s of frames");

  ReplayPlayback playback;
  CHECK(!playback.active(), "unbound playback is inactive");
  CHECK(near(playback.currentTime(), 0.0) && near(playback.normalizedProgress(), 0.0),
        "unbound playback sits at zero");

  playback.bind(&timeline);
  CHECK(playback.active() && playback.playing(), "bind starts playing");
  CHECK(near(playback.currentTime(), 0.0), "bind starts at the front: %f", playback.currentTime());
  CHECK(playback.seekCount() == 0, "bind resets the seek counter");

  // Real-time playback advances by dt * speed.
  playback.advance(1.0);
  CHECK(near(playback.currentTime(), 1.0), "advance 1 s at 1x: %f", playback.currentTime());
  CHECK(near(playback.normalizedProgress(), 0.1), "progress %f", playback.normalizedProgress());

  playback.setSpeed(4.0);
  playback.advance(0.5);
  CHECK(near(playback.currentTime(), 3.0), "advance 0.5 s at 4x: %f", playback.currentTime());

  // Paused playback does not move.
  playback.setPlaying(false);
  CHECK(!playback.playing(), "paused");
  playback.advance(1.0);
  CHECK(near(playback.currentTime(), 3.0), "a paused clock must not advance: %f",
        playback.currentTime());
  playback.togglePlaying();
  CHECK(playback.playing(), "toggle resumes");

  // Speed is clamped and never breaks on nonsense.
  playback.setSpeed(100.0);
  CHECK(near(playback.speed(), 8.0), "speed clamps at 8x: %f", playback.speed());
  playback.setSpeed(-3.0);
  CHECK(near(playback.speed(), 0.1), "speed clamps at 0.1x: %f", playback.speed());
  playback.setSpeed(std::nan(""));
  CHECK(near(playback.speed(), 0.1), "a NaN speed is ignored: %f", playback.speed());

  // The preset ladder cycles in order and wraps.
  playback.setSpeed(1.0);
  playback.cycleSpeed();
  CHECK(near(playback.speed(), 2.0), "1x -> 2x: %f", playback.speed());
  playback.cycleSpeed();
  CHECK(near(playback.speed(), 4.0), "2x -> 4x: %f", playback.speed());
  playback.cycleSpeed();
  CHECK(near(playback.speed(), 0.25), "4x -> 0.25x: %f", playback.speed());
  playback.cycleSpeed();
  CHECK(near(playback.speed(), 0.5), "0.25x -> 0.5x: %f", playback.speed());
  playback.cycleSpeed();
  CHECK(near(playback.speed(), 1.0), "0.5x -> 1x: %f", playback.speed());

  // Running off the end clamps and stops.
  playback.setSpeed(1.0);
  playback.seek(9.5);
  playback.advance(5.0);
  CHECK(near(playback.currentTime(), 10.0), "advance clamps to end: %f", playback.currentTime());
  CHECK(!playback.playing(), "reaching the end pauses playback");
  CHECK(near(playback.normalizedProgress(), 1.0), "progress at end %f",
        playback.normalizedProgress());

  // Seeking clamps into the window and counts generations.
  const std::uint32_t before = playback.seekCount();
  playback.seek(-50.0);
  CHECK(near(playback.currentTime(), 0.0) && playback.seekCount() == before + 1,
        "seek clamps to start and counts: %f", playback.currentTime());
  playback.seek(500.0);
  CHECK(near(playback.currentTime(), 10.0) && playback.seekCount() == before + 2,
        "seek clamps to end and counts: %f", playback.currentTime());
  playback.stepSeconds(-2.0);
  CHECK(near(playback.currentTime(), 8.0) && playback.seekCount() == before + 3,
        "stepSeconds routes through seek: %f", playback.currentTime());
  playback.seek(std::nan(""));
  CHECK(playback.seekCount() == before + 3, "a NaN seek is ignored");

  // Rebinding with a start offset honours the offset and clamps it.
  playback.bind(&timeline, 4.0);
  CHECK(near(playback.currentTime(), 4.0) && playback.seekCount() == 0,
        "bind honours start_at: %f", playback.currentTime());
  playback.bind(&timeline, 99.0);
  CHECK(near(playback.currentTime(), 10.0), "bind clamps start_at: %f", playback.currentTime());

  // An empty timeline deactivates; unbind drops the pointer.
  ReplayTimeline empty;
  playback.bind(&empty);
  CHECK(!playback.active(), "binding an empty timeline is inactive");
  playback.advance(1.0);
  CHECK(near(playback.currentTime(), 0.0), "no timeline, no advance: %f", playback.currentTime());
  playback.bind(&timeline, 2.0);
  playback.unbind();
  CHECK(!playback.active() && !playback.playing(), "unbind stops playback");
  playback.advance(1.0);
  CHECK(near(playback.currentTime(), 2.0), "an unbound clock does not move: %f",
        playback.currentTime());
}

void testReplayPlaybackMarkers() {
  ReplayTimeline timeline;
  for (int i = 0; i <= 100; ++i)
    timeline.pushFrame(makeFrame(static_cast<double>(i) * 0.1, static_cast<float>(i)));
  timeline.addMarker(ReplayMarker{.t = 1.0, .category = "violation", .label = "first",
                                  .severity = 1});
  timeline.addMarker(ReplayMarker{.t = 5.0, .category = "kill", .label = "second", .severity = 3});
  timeline.addMarker(ReplayMarker{.t = 9.0, .category = "objective", .label = "third",
                                  .severity = 2});

  ReplayPlayback playback;
  playback.bind(&timeline);
  const std::uint32_t before = playback.seekCount();

  CHECK(playback.seekToMarker(1), "marker 1 exists");
  CHECK(near(playback.currentTime(), 1.5), "lead-in of 3.5 s lands 1.5 s early: %f",
        playback.currentTime());
  CHECK(playback.seekCount() == before + 1, "seekToMarker routes through seek");

  CHECK(playback.seekToMarker(1, 0.0), "a zero lead-in lands on the marker");
  CHECK(near(playback.currentTime(), 5.0), "on the marker: %f", playback.currentTime());

  CHECK(playback.seekToMarker(2, 10.0), "a lead-in past the start clamps");
  CHECK(near(playback.currentTime(), 0.0), "clamped to the start: %f", playback.currentTime());

  CHECK(!playback.seekToMarker(3), "marker 3 is out of range");
  CHECK(!playback.seekToMarker(999), "a huge marker index is rejected");
  CHECK(playback.seekCount() == before + 3, "rejected markers do not seek");

  ReplayPlayback orphan;
  CHECK(!orphan.seekToMarker(0), "an unbound playback has no markers");

  // The camera mode names and the Follow -> FirstPerson -> FreeCam cycle.
  CHECK(std::string(replayCameraModeName(ReplayCameraMode::FollowBehind)) == "FOLLOW", "FOLLOW");
  CHECK(std::string(replayCameraModeName(ReplayCameraMode::FirstPerson)) == "FIRST PERSON",
        "FIRST PERSON");
  CHECK(std::string(replayCameraModeName(ReplayCameraMode::FreeCam)) == "FREE CAM", "FREE CAM");
  CHECK(std::string(replayCameraModeName(static_cast<ReplayCameraMode>(42))) == "FOLLOW",
        "an unknown mode names as FOLLOW");

  playback.setCameraMode(ReplayCameraMode::FollowBehind);
  CHECK(playback.cameraMode() == ReplayCameraMode::FollowBehind, "follow behind");
  playback.cycleCameraMode();
  CHECK(playback.cameraMode() == ReplayCameraMode::FirstPerson, "follow -> first person");
  playback.cycleCameraMode();
  CHECK(playback.cameraMode() == ReplayCameraMode::FreeCam, "first person -> free cam");
  playback.cycleCameraMode();
  CHECK(playback.cameraMode() == ReplayCameraMode::FollowBehind, "free cam -> follow");

  // The killcam tail rewinds into the last window and plays slowly.
  playback.setSpeed(2.0);
  playback.setPlaying(false);
  playback.startKillcamTail(3.0, 0.5);
  CHECK(near(playback.currentTime(), 7.0), "killcam tail from 10 s - 3 s: %f",
        playback.currentTime());
  CHECK(near(playback.speed(), 0.5) && playback.playing(), "killcam sets 0.5x and plays: %f",
        playback.speed());
  playback.advance(1.0);
  CHECK(near(playback.currentTime(), 7.5), "killcam advances at 0.5x: %f",
        playback.currentTime());
  playback.startKillcamTail(50.0, 1.0);
  CHECK(near(playback.currentTime(), 0.0), "an oversized window clamps to the start: %f",
        playback.currentTime());

  ReplayPlayback orphan_cam;
  orphan_cam.startKillcamTail();
  CHECK(near(orphan_cam.currentTime(), 0.0), "killcam without a timeline is a no-op");
}

void testReplayPlaybackSampling() {
  ReplayTimeline timeline;
  ReplayKeyFrame a = makeFrame(0.0, 0.0F);
  a.subject_pose = Pose7{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  ReplayEntitySample subject_a;
  subject_a.entity_id = 1;
  subject_a.kind = 2;
  subject_a.team_id = 1;
  subject_a.pose = Pose7{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  subject_a.yaw_rad = 3.0F;
  subject_a.pitch_rad = 0.0F;
  subject_a.health = 100.0F;
  subject_a.armor = 50.0F;
  ReplayEntitySample stale;
  stale.entity_id = 2;
  stale.pose = Pose7{1.0F, 1.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  stale.yaw_rad = 0.0F;
  a.entities = {subject_a, stale};
  ReplayTracerSample tracer_a;
  tracer_a.x0 = 1.0F;
  tracer_a.x1 = 2.0F;
  tracer_a.color_hex = 0xff0000u;
  a.tracers = {tracer_a};

  ReplayKeyFrame b = makeFrame(1.0, 10.0F);
  b.subject_pose = Pose7{10.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  ReplayEntitySample subject_b = subject_a;
  subject_b.pose = Pose7{10.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  subject_b.yaw_rad = -3.0F;  // the short way across +/-pi
  subject_b.pitch_rad = 0.4F;
  subject_b.health = 40.0F;
  subject_b.armor = 10.0F;
  ReplayEntitySample newborn;
  newborn.entity_id = 3;
  newborn.pose = Pose7{4.0F, 4.0F, 4.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  b.entities = {subject_b, newborn};
  ReplayTracerSample tracer_b;
  tracer_b.x0 = 3.0F;
  tracer_b.x1 = 4.0F;
  b.tracers = {tracer_b};

  timeline.pushFrame(std::move(a));
  timeline.pushFrame(std::move(b));

  ReplayPlayback playback;
  playback.bind(&timeline);
  playback.setPlaying(false);

  // The subject pose interpolates between the two keyframes.
  playback.seek(0.25);
  const Pose7 quarter = playback.sampleSubjectPose();
  CHECK(near(quarter[0], 2.5, 1e-5), "subject x at u=0.25: %f", quarter[0]);
  playback.seek(0.5);
  CHECK(near(playback.sampleSubjectPose()[0], 5.0, 1e-5), "subject x at u=0.5");
  playback.seek(0.0);
  CHECK(near(playback.sampleSubjectPose()[0], 0.0, 1e-5), "subject x at the front");
  playback.seek(1.0);
  CHECK(near(playback.sampleSubjectPose()[0], 10.0, 1e-5), "subject x at the back");

  // Entities are matched by id: the one only the newer frame has does not
  // appear early, and the one only the older frame has stays put.
  playback.seek(0.5);
  const std::vector<ReplayEntitySample> mid = playback.sampleEntities();
  CHECK(mid.size() == 2, "entity count at u=0.5: %zu", mid.size());
  CHECK(mid[0].entity_id == 1 && near(mid[0].pose[0], 5.0, 1e-5), "entity 1 x: %f", mid[0].pose[0]);
  CHECK(near(mid[0].health, 70.0, 1e-4), "entity 1 health: %f", mid[0].health);
  CHECK(near(mid[0].armor, 30.0, 1e-4), "entity 1 armor: %f", mid[0].armor);
  CHECK(near(mid[0].pitch_rad, 0.2, 1e-4), "entity 1 pitch: %f", mid[0].pitch_rad);
  CHECK(near(quatLength(mid[0].pose), 1.0, 1e-5), "entity 1 quaternion stays normalized");
  CHECK(mid[0].yaw_rad == 3.0F || mid[0].yaw_rad == -3.0F || std::fabs(mid[0].yaw_rad) > 3.0F,
        "the yaw blend crosses the seam: %f", mid[0].yaw_rad);
  CHECK(mid[1].entity_id == 2 && near(mid[1].pose[0], 1.0, 1e-5),
        "an entity missing from the newer frame holds still");

  playback.seek(1.0);
  const std::vector<ReplayEntitySample> done = playback.sampleEntities();
  CHECK(done.size() == 2 && done[0].entity_id == 1 && done[1].entity_id == 3,
        "at the back the newer entity replaces the stale one");
  CHECK(near(done[0].health, 40.0, 1e-4), "entity 1 health at the back: %f", done[0].health);

  // Tracers are gathered from the frames inside the trailing window.
  playback.seek(1.0);
  const std::vector<ReplayTracerSample> recent = playback.sampleRecentTracers(0.35);
  CHECK(recent.size() == 1 && near(recent[0].x0, 3.0, 1e-5),
        "the 0.35 s window sees only the newest tracer: %zu", recent.size());
  const std::vector<ReplayTracerSample> wide = playback.sampleRecentTracers(2.0);
  CHECK(wide.size() == 2 && near(wide[0].x0, 1.0, 1e-5) && near(wide[1].x0, 3.0, 1e-5),
        "a wide window sees both, oldest first: %zu", wide.size());
  playback.seek(0.2);
  const std::vector<ReplayTracerSample> early = playback.sampleRecentTracers(5.0);
  CHECK(early.size() == 1 && near(early[0].x0, 1.0, 1e-5),
        "nothing after the playhead is shown: %zu", early.size());

  // A window narrower than one frame interval still shows the frame at t_, and
  // a negative window clamps to zero rather than asking for the future.
  playback.seek(1.0);
  const std::vector<ReplayTracerSample> point = playback.sampleRecentTracers(0.0);
  CHECK(point.size() == 1 && near(point[0].x0, 3.0, 1e-5),
        "a zero window keeps the frame at the playhead: %zu", point.size());
  const std::vector<ReplayTracerSample> negative = playback.sampleRecentTracers(-5.0);
  CHECK(negative.size() == point.size(), "a negative window behaves like zero: %zu",
        negative.size());
  ReplayPlayback orphan;
  CHECK(orphan.sampleEntities().empty(), "unbound entities are empty");
  CHECK(orphan.sampleRecentTracers().empty(), "unbound tracers are empty");
  CHECK(near(orphan.sampleSubjectPose()[6], 1.0), "an unbound subject is the identity pose");
}

void testReplayPlaybackFreeCam() {
  ReplayTimeline timeline;
  ReplayKeyFrame frame = makeFrame(0.0, 0.0F);
  frame.subject_pose = Pose7{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  timeline.pushFrame(std::move(frame));
  ReplayKeyFrame later = makeFrame(2.0, 0.0F);
  later.subject_pose = Pose7{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  timeline.pushFrame(std::move(later));

  ReplayPlayback playback;
  playback.bind(&timeline);

  // Yaw 0 looks down -Z: forward moves the camera that way.
  playback.free_cam_pos = {0.0, 3.0, 6.0};
  playback.free_cam_yaw_rad = 0.0;
  playback.free_cam_pitch_rad = 0.0;
  playback.moveFreeCam(1.0, 0.0, 0.0, 0.5, 4.0);
  CHECK(near(playback.free_cam_pos[0], 0.0, 1e-6), "yaw 0 forward keeps x: %f",
        playback.free_cam_pos[0]);
  CHECK(near(playback.free_cam_pos[2], 4.0, 1e-6), "yaw 0 forward moves -Z: %f",
        playback.free_cam_pos[2]);

  // Strafe right is +X at yaw 0.
  playback.free_cam_pos = {0.0, 3.0, 6.0};
  playback.moveFreeCam(0.0, 1.0, 0.0, 0.5, 4.0);
  CHECK(near(playback.free_cam_pos[0], 2.0, 1e-6) && near(playback.free_cam_pos[2], 6.0, 1e-6),
        "strafe right moves +X: %f %f", playback.free_cam_pos[0], playback.free_cam_pos[2]);

  // Up moves along +Y only.
  playback.free_cam_pos = {0.0, 3.0, 6.0};
  playback.moveFreeCam(0.0, 0.0, 1.0, 0.5, 4.0);
  CHECK(near(playback.free_cam_pos[1], 5.0, 1e-6) && near(playback.free_cam_pos[0], 0.0, 1e-6),
        "up moves +Y: %f", playback.free_cam_pos[1]);

  // Yaw 90 degrees turns the camera to look down -X, so forward is -X.
  playback.free_cam_pos = {0.0, 3.0, 6.0};
  playback.free_cam_yaw_rad = std::numbers::pi / 2.0;
  playback.free_cam_pitch_rad = 0.0;
  playback.moveFreeCam(1.0, 0.0, 0.0, 1.0, 2.0);
  CHECK(near(playback.free_cam_pos[0], -2.0, 1e-6) && near(playback.free_cam_pos[2], 6.0, 1e-6),
        "yaw 90 forward moves -X: %f %f", playback.free_cam_pos[0], playback.free_cam_pos[2]);

  // Pitch lifts: 45 degrees up from level moves +Y and shrinks the ground step.
  playback.free_cam_pos = {0.0, 0.0, 0.0};
  playback.free_cam_yaw_rad = 0.0;
  playback.free_cam_pitch_rad = std::numbers::pi / 4.0;
  playback.moveFreeCam(1.0, 0.0, 0.0, 1.0, 1.0);
  CHECK(playback.free_cam_pos[1] > 0.6 && playback.free_cam_pos[2] < -0.6,
        "pitch up moves +Y and -Z: %f %f", playback.free_cam_pos[1], playback.free_cam_pos[2]);

  // Rotation clamps the pitch and wraps the yaw.
  playback.free_cam_pitch_rad = 0.0;
  playback.rotateFreeCam(0.0, 10.0);
  CHECK(near(playback.free_cam_pitch_rad, 1.48, 1e-9), "pitch clamps up: %f",
        playback.free_cam_pitch_rad);
  playback.rotateFreeCam(0.0, -10.0);
  CHECK(near(playback.free_cam_pitch_rad, -1.48, 1e-9), "pitch clamps down: %f",
        playback.free_cam_pitch_rad);
  playback.free_cam_yaw_rad = 0.0;
  playback.rotateFreeCam(std::numbers::pi * 2.0, 0.0);
  CHECK(near(playback.free_cam_yaw_rad, 0.0, 1e-6), "a full turn wraps to zero: %f",
        playback.free_cam_yaw_rad);
  playback.rotateFreeCam(std::numbers::pi, 0.0);
  CHECK(near(std::fabs(playback.free_cam_yaw_rad), std::numbers::pi, 1e-6),
        "half a turn lands on +/-pi: %f", playback.free_cam_yaw_rad);

  // Snapping puts the camera behind and above the subject, aimed at it.
  playback.free_cam_pos = {99.0, 99.0, 99.0};
  playback.free_cam_yaw_rad = 1.0;
  playback.free_cam_pitch_rad = 0.5;
  playback.snapFreeCamToSubject(4.0, 2.2);
  CHECK(near(playback.free_cam_pos[1], 2.2, 1e-5), "snap lifts the camera: %f",
        playback.free_cam_pos[1]);
  CHECK(near(playback.free_cam_pos[2], 4.0, 1e-5), "an identity subject looks down -Z, so the "
                                                  "camera sits at +Z: %f",
        playback.free_cam_pos[2]);
  CHECK(near(playback.free_cam_yaw_rad, 0.0, 1e-5), "snap takes the subject yaw: %f",
        playback.free_cam_yaw_rad);
  CHECK(playback.free_cam_pitch_rad < 0.0, "snap looks down at the subject: %f",
        playback.free_cam_pitch_rad);
  CHECK(playback.free_cam_pos[0] < 1e-5 && playback.free_cam_pos[0] > -1e-5,
        "the camera stays on the subject's axis: %f", playback.free_cam_pos[0]);

  // A subject turned 90 degrees about +Y turns the snap with it.
  ReplayTimeline turned;
  ReplayKeyFrame yawed = makeFrame(0.0, 0.0F);
  yawed.subject_pose = poseFromAxisAngle(0, 1, 0, std::numbers::pi / 2.0, 0, 0, 0);
  turned.pushFrame(std::move(yawed));
  ReplayPlayback turned_playback;
  turned_playback.bind(&turned);
  turned_playback.snapFreeCamToSubject(4.0, 2.0);
  CHECK(near(std::fabs(turned_playback.free_cam_pos[0]), 4.0, 1e-4),
        "a 90 degree subject puts the camera on X: %f", turned_playback.free_cam_pos[0]);
  CHECK(near(turned_playback.free_cam_pos[2], 0.0, 1e-4), "and not on Z: %f",
        turned_playback.free_cam_pos[2]);

  // An unbound playback snaps around the identity pose at the origin.
  ReplayPlayback orphan;
  orphan.snapFreeCamToSubject(3.0, 1.0);
  CHECK(near(orphan.free_cam_pos[2], 3.0, 1e-6) && near(orphan.free_cam_pos[1], 1.0, 1e-6),
        "an unbound snap uses the identity pose: %f %f", orphan.free_cam_pos[1],
        orphan.free_cam_pos[2]);
}

}  // namespace

int main() {
  testVisualPackerRoundTrip();
  testVisualPackerMix();
  testLerpAngles();
  testInterpolatePose7();
  testReplayCadence();
  testReplayTimeline();
  testReplayTimelineTrim();
  testReplayTimelineCarriesVisualState();
  testReplayPlaybackClock();
  testReplayPlaybackMarkers();
  testReplayPlaybackSampling();
  testReplayPlaybackFreeCam();

  if (failures != 0) {
    std::printf("replay_timeline_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("replay_timeline_test: all checks passed\n");
  return 0;
}
