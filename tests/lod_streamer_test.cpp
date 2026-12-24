// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file lod_streamer_test.cpp
 * @brief Unit tests for fs::spatial::LodChunkStreamer distance LOD and streaming budgets.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "spatial/lod_streamer.h"

namespace {

using fs::ObjectPtr;
using fs::Vector3;
using fs::spatial::LodChunkDesc;
using fs::spatial::LodChunkState;
using fs::spatial::LodChunkStreamer;
using fs::spatial::LodLevel;
using fs::spatial::LodStreamerConfig;
using fs::spatial::LodStreamStepResult;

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

constexpr double kHalfExtent = 4.0;
/** half diagonal of a cube with that half extent: the chunk's bounding-sphere radius */
constexpr double kRadiusM = kHalfExtent * 1.7320508075688772;

/** Surface distance of a viewer sitting at (x, 0, 0) from a chunk centered on the origin. */
[[nodiscard]] LodChunkDesc makeChunkDesc(const std::string& name, const Vector3& center,
                                         double high_dist_m, double med_dist_m,
                                         double cull_dist_m) {
  LodChunkDesc desc{};
  desc.name = name;
  desc.bounds.set(Vector3{center.x - kHalfExtent, center.y - kHalfExtent, center.z - kHalfExtent},
                  Vector3{center.x + kHalfExtent, center.y + kHalfExtent, center.z + kHalfExtent});
  desc.high_dist_m = high_dist_m;
  desc.med_dist_m = med_dist_m;
  desc.cull_dist_m = cull_dist_m;
  return desc;
}

/** A viewer position on +X whose surface distance to an origin-centered chunk is `surface_dist_m`. */
[[nodiscard]] Vector3 viewerAtSurfaceDistance(double surface_dist_m) {
  return Vector3{surface_dist_m + kRadiusM, 0.0, 0.0};
}

[[nodiscard]] LodLevel lodAt(LodChunkStreamer& streamer, std::uint32_t chunk_id,
                             double surface_dist_m, double now_s) {
  streamer.update(viewerAtSurfaceDistance(surface_dist_m), now_s);
  const LodChunkState* chunk = streamer.findChunk(chunk_id);
  return chunk != nullptr ? chunk->lod : LodLevel::Culled;
}

// ---------------------------------------------------------------------------
// LOD naming
// ---------------------------------------------------------------------------

void testLodLevelNames() {
  CHECK(std::string(fs::spatial::lodLevelName(LodLevel::High)) == "HIGH", "High is HIGH");
  CHECK(std::string(fs::spatial::lodLevelName(LodLevel::Medium)) == "MEDIUM",
        "Medium is MEDIUM");
  CHECK(std::string(fs::spatial::lodLevelName(LodLevel::Low)) == "LOW", "Low is LOW");
  CHECK(std::string(fs::spatial::lodLevelName(LodLevel::Culled)) == "CULLED", "Culled is CULLED");
}

// ---------------------------------------------------------------------------
// Registration
// ---------------------------------------------------------------------------

void testRegistrationGeometryAndIds() {
  LodChunkStreamer streamer;

  LodChunkDesc desc{};
  desc.name = "building_1";
  desc.bounds.set(Vector3{-10.0, 0.0, -10.0}, Vector3{10.0, 6.0, 10.0});
  desc.high_dist_m = 40.0;
  desc.med_dist_m = 90.0;
  desc.cull_dist_m = 180.0;

  const std::uint32_t first_id = streamer.registerChunk(desc);
  const std::uint32_t second_id = streamer.registerChunk(desc);
  CHECK(first_id == 1u, "first chunk id is 1 (got %u)", first_id);
  CHECK(second_id == 2u, "ids are incremental (got %u)", second_id);
  CHECK(streamer.chunkCount() == 2u, "two chunks registered");

  const LodChunkState* chunk = streamer.findChunk(first_id);
  CHECK(chunk != nullptr, "findChunk returns the registered chunk");
  if (chunk != nullptr) {
    CHECK(chunk->center.x == 0.0 && chunk->center.y == 3.0 && chunk->center.z == 0.0,
          "center is the box midpoint (got %.3f %.3f %.3f)", chunk->center.x, chunk->center.y,
          chunk->center.z);
    const double expected_radius_m = 0.5 * Vector3{20.0, 6.0, 20.0}.length();
    CHECK(std::abs(chunk->radius_m - expected_radius_m) < 1e-9,
          "radius is half the box diagonal (got %.4f, expected %.4f)", chunk->radius_m,
          expected_radius_m);
    CHECK(!chunk->loaded, "chunk without attached meshes starts unloaded");
    CHECK(chunk->lod == LodLevel::Culled, "chunk starts culled before the first update");
  }

  // A tiny box keeps the 0.5 m floor.
  LodChunkDesc tiny{};
  tiny.bounds.set(Vector3{1.0, 1.0, 1.0}, Vector3{1.1, 1.1, 1.1});
  const std::uint32_t tiny_id = streamer.registerChunk(tiny);
  const LodChunkState* tiny_state = streamer.findChunk(tiny_id);
  CHECK(tiny_state != nullptr, "tiny chunk registered");
  if (tiny_state != nullptr) {
    CHECK(std::abs(tiny_state->radius_m - 0.5) < 1e-12,
          "degenerate chunks clamp to a 0.5 m radius (got %.4f)", tiny_state->radius_m);
  }
}

void testThresholdSanitizing() {
  LodChunkStreamer streamer;
  const std::uint32_t id =
      streamer.registerChunk(makeChunkDesc("bad", Vector3{0.0, 0.0, 0.0}, 100.0, 50.0, 10.0));

  const LodChunkState* chunk = streamer.findChunk(id);
  CHECK(chunk != nullptr, "chunk with reversed thresholds registered");
  if (chunk != nullptr) {
    CHECK(chunk->high_dist_m < chunk->med_dist_m, "high %.3f < med %.3f", chunk->high_dist_m,
          chunk->med_dist_m);
    CHECK(chunk->med_dist_m < chunk->cull_dist_m, "med %.3f < cull %.3f", chunk->med_dist_m,
          chunk->cull_dist_m);
    CHECK(chunk->high_dist_m == 100.0, "the first threshold is preserved (got %.3f)",
          chunk->high_dist_m);
  }
}

void testLookupAndUnregister() {
  LodChunkStreamer streamer;
  const std::uint32_t a =
      streamer.registerChunk(makeChunkDesc("a", Vector3{0.0, 0.0, 0.0}, 45.0, 110.0, 220.0));
  const std::uint32_t b =
      streamer.registerChunk(makeChunkDesc("b", Vector3{50.0, 0.0, 0.0}, 45.0, 110.0, 220.0));

  CHECK(streamer.findChunk(a) != nullptr, "chunk a is found");
  CHECK(streamer.findChunk(9999u) == nullptr, "unknown chunk is not found");
  CHECK(!streamer.markChunkLoaded(9999u, true), "marking an unknown chunk fails");
  CHECK(!streamer.unregisterChunk(9999u), "unregistering an unknown chunk fails");

  CHECK(streamer.markChunkLoaded(b, true), "marking a known chunk succeeds");
  CHECK(streamer.findChunk(b) != nullptr && streamer.findChunk(b)->loaded,
        "marked chunk reports loaded");
  CHECK(streamer.unregisterChunk(b), "unregistering a known chunk succeeds");
  CHECK(streamer.findChunk(b) == nullptr, "unregistered chunk is gone");
  CHECK(streamer.chunkCount() == 1u, "one chunk remains");

  streamer.clear();
  CHECK(streamer.chunkCount() == 0u, "clear removes every chunk");
  const std::uint32_t fresh =
      streamer.registerChunk(makeChunkDesc("fresh", Vector3{0.0, 0.0, 0.0}, 45.0, 110.0, 220.0));
  CHECK(fresh == 1u, "clear resets the id counter (got %u)", fresh);
}

// ---------------------------------------------------------------------------
// 4-tier selection and mesh visibility
// ---------------------------------------------------------------------------

void testFourTierSelectionAndVisibility() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  cfg.unload_grace_s = 0.0;
  cfg.max_loads_per_frame = 8;
  cfg.max_unloads_per_frame = 8;
  LodChunkStreamer streamer(cfg);

  LodChunkDesc desc = makeChunkDesc("lod_chain", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  desc.high_obj = fs::make<fs::Group>();
  desc.med_obj = fs::make<fs::Group>();
  desc.low_obj = fs::make<fs::Group>();
  const std::uint32_t id = streamer.registerChunk(desc);

  const ObjectPtr& high = desc.high_obj;
  const ObjectPtr& med = desc.med_obj;
  const ObjectPtr& low = desc.low_obj;

  CHECK(streamer.findChunk(id) != nullptr && streamer.findChunk(id)->loaded,
        "a chunk with attached meshes registers as loaded");

  // High: only the high-detail mesh is visible.
  CHECK(lodAt(streamer, id, 10.0, 0.0) == LodLevel::High, "10 m surface distance is High");
  CHECK(high->visible, "High shows high_obj");
  CHECK(!med->visible, "High hides med_obj");
  CHECK(!low->visible, "High hides low_obj");

  // Medium.
  CHECK(lodAt(streamer, id, 75.0, 1.0) == LodLevel::Medium, "75 m surface distance is Medium");
  CHECK(!high->visible, "Medium hides high_obj");
  CHECK(med->visible, "Medium shows med_obj");
  CHECK(!low->visible, "Medium hides low_obj");

  // Low.
  CHECK(lodAt(streamer, id, 130.0, 2.0) == LodLevel::Low, "130 m surface distance is Low");
  CHECK(!high->visible, "Low hides high_obj");
  CHECK(!med->visible, "Low hides med_obj");
  CHECK(low->visible, "Low shows low_obj");

  // Culled.
  CHECK(lodAt(streamer, id, 400.0, 3.0) == LodLevel::Culled, "400 m surface distance is Culled");
  CHECK(!high->visible, "Culled hides high_obj");
  CHECK(!med->visible, "Culled hides med_obj");
  CHECK(!low->visible, "Culled hides low_obj");

  // Walking back in re-enters the finest tier directly from Culled.
  CHECK(lodAt(streamer, id, 0.0, 4.0) == LodLevel::High, "back at the chunk is High again");
  CHECK(high->visible, "High shows high_obj again");

  // A viewer standing inside the bounds has a zero surface distance.
  const LodChunkState* chunk = streamer.findChunk(id);
  CHECK(chunk != nullptr, "chunk still present");
  if (chunk != nullptr) {
    CHECK(chunk->radius_m > 0.0, "radius is positive");
  }
}

void testMediumFallbackToHighMesh() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  LodChunkStreamer streamer(cfg);

  // No med_obj: the high mesh must keep standing in for the medium tier.
  LodChunkDesc desc = makeChunkDesc("partial", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  desc.high_obj = fs::make<fs::Group>();
  desc.low_obj = fs::make<fs::Group>();
  const std::uint32_t id = streamer.registerChunk(desc);

  const ObjectPtr& high = desc.high_obj;
  const ObjectPtr& low = desc.low_obj;

  CHECK(lodAt(streamer, id, 75.0, 0.0) == LodLevel::Medium, "medium band reached");
  CHECK(high->visible, "medium tier falls back to high_obj when med_obj is null");
  CHECK(!low->visible, "the fallback keeps low_obj off");

  CHECK(lodAt(streamer, id, 130.0, 1.0) == LodLevel::Low, "low band reached");
  CHECK(!high->visible, "low tier hides the fallback high mesh");
  CHECK(low->visible, "low tier shows low_obj");

  // Only the coarse mesh exists: it must survive the finest tier too.
  LodChunkDesc only_low = makeChunkDesc("only_low", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  only_low.low_obj = fs::make<fs::Group>();
  const std::uint32_t low_id = streamer.registerChunk(only_low);

  CHECK(lodAt(streamer, low_id, 0.0, 2.0) == LodLevel::High, "only_low chunk reaches High");
  CHECK(only_low.low_obj->visible, "High falls back to low_obj when it is all there is");
}

void testSingleObjectAliasedAcrossTiers() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  LodChunkStreamer streamer(cfg);

  const ObjectPtr shared = fs::make<fs::Group>();
  LodChunkDesc desc = makeChunkDesc("aliased", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  desc.high_obj = shared;
  desc.med_obj = shared;
  desc.low_obj = shared;
  const std::uint32_t id = streamer.registerChunk(desc);

  CHECK(lodAt(streamer, id, 10.0, 0.0) == LodLevel::High, "aliased chunk High");
  CHECK(shared->visible, "aliased mesh visible in High");

  CHECK(lodAt(streamer, id, 400.0, 1.0) == LodLevel::Culled, "aliased chunk Culled");
  CHECK(!shared->visible, "aliased mesh hidden when Culled");

  CHECK(lodAt(streamer, id, 130.0, 2.0) == LodLevel::Low, "aliased chunk Low");
  CHECK(shared->visible, "aliased mesh visible in Low");
}

void testUnloadedChunkHidesEverything() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  LodChunkStreamer streamer(cfg);

  LodChunkDesc desc = makeChunkDesc("unloaded", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  desc.high_obj = fs::make<fs::Group>();
  const std::uint32_t id = streamer.registerChunk(desc);
  const ObjectPtr& high = desc.high_obj;

  CHECK(streamer.markChunkLoaded(id, false), "unloading the chunk succeeds");
  const LodStreamStepResult step = streamer.update(viewerAtSurfaceDistance(10.0), 0.0);
  CHECK(step.load_requests.size() == 1u, "the nearby unloaded chunk is requested (got %zu)",
        step.load_requests.size());
  CHECK(!step.load_requests.empty() && step.load_requests.front() == id,
        "the requested chunk is the unloaded nearby one");
  CHECK(!high->visible, "an unloaded chunk keeps its meshes hidden");

  CHECK(streamer.markChunkLoaded(id, true), "loading the chunk succeeds");
  streamer.update(viewerAtSurfaceDistance(10.0), 1.0);
  CHECK(high->visible, "a loaded nearby chunk becomes visible");
}

// ---------------------------------------------------------------------------
// Hysteresis
// ---------------------------------------------------------------------------

void testHysteresisAroundHighThreshold() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 6.0;
  cfg.max_loads_per_frame = 8;
  LodChunkStreamer streamer(cfg);

  const std::uint32_t id =
      streamer.registerChunk(makeChunkDesc("hover", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0));

  // Settle into High just inside the threshold.
  CHECK(lodAt(streamer, id, 48.0, 0.0) == LodLevel::High, "settles into High at high - 2 m");

  std::size_t transitions = 0;
  LodLevel last = LodLevel::High;
  double now_s = 0.5;
  for (int i = 0; i < 200; ++i) {
    // Alternate high - 2 m and high + 2 m: still inside the +h band, so no popping.
    const double surface_dist_m = (i % 2 == 0) ? 52.0 : 48.0;
    const LodStreamStepResult step =
        streamer.update(viewerAtSurfaceDistance(surface_dist_m), now_s);
    now_s += 0.016;
    transitions += step.lod_changes.size();
    const LodChunkState* chunk = streamer.findChunk(id);
    CHECK(chunk != nullptr, "chunk present while hovering");
    if (chunk != nullptr) {
      last = chunk->lod;
      if (chunk->lod != LodLevel::High) {
        CHECK(false, "hovering at %.1f m dropped out of High at step %d", surface_dist_m, i);
        break;
      }
    }
  }
  CHECK(last == LodLevel::High, "hovering around the high threshold stays High");
  CHECK(transitions == 0u, "hovering around the high threshold causes zero LOD changes (got %zu)",
        transitions);

  // Beyond the widened band the chunk must finally drop.
  CHECK(lodAt(streamer, id, 57.0, now_s) == LodLevel::Medium,
        "high + h + 1 m drops to Medium");
  // And it does not climb back until it is strictly inside the exact threshold.
  CHECK(lodAt(streamer, id, 54.0, now_s + 1.0) == LodLevel::Medium,
        "54 m stays Medium while it is inside the med band");
  CHECK(lodAt(streamer, id, 49.0, now_s + 2.0) == LodLevel::High,
        "49 m upgrades back to High");
}

void testHysteresisAroundMediumAndCullThresholds() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 6.0;
  LodChunkStreamer streamer(cfg);

  const std::uint32_t id =
      streamer.registerChunk(makeChunkDesc("hover2", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0));

  // Medium band hover: med - 2 m / med + 2 m.
  CHECK(lodAt(streamer, id, 98.0, 0.0) == LodLevel::Medium, "settles into Medium at 98 m");
  std::size_t transitions = 0;
  double now_s = 1.0;
  for (int i = 0; i < 100; ++i) {
    const double surface_dist_m = (i % 2 == 0) ? 102.0 : 98.0;
    const LodStreamStepResult step =
        streamer.update(viewerAtSurfaceDistance(surface_dist_m), now_s);
    now_s += 0.016;
    transitions += step.lod_changes.size();
    const LodChunkState* chunk = streamer.findChunk(id);
    CHECK(chunk != nullptr && chunk->lod == LodLevel::Medium,
          "hovering at %.1f m stays Medium (step %d)", surface_dist_m, i);
  }
  CHECK(transitions == 0u, "hovering around the med threshold causes zero changes (got %zu)",
        transitions);

  // Low band hover: cull - 2 m / cull + 2 m.
  CHECK(lodAt(streamer, id, 148.0, now_s) == LodLevel::Low, "settles into Low at 148 m");
  transitions = 0;
  now_s += 1.0;
  for (int i = 0; i < 100; ++i) {
    const double surface_dist_m = (i % 2 == 0) ? 152.0 : 148.0;
    const LodStreamStepResult step =
        streamer.update(viewerAtSurfaceDistance(surface_dist_m), now_s);
    now_s += 0.016;
    transitions += step.lod_changes.size();
    const LodChunkState* chunk = streamer.findChunk(id);
    CHECK(chunk != nullptr && chunk->lod == LodLevel::Low,
          "hovering at %.1f m stays Low (step %d)", surface_dist_m, i);
  }
  CHECK(transitions == 0u, "hovering around the cull threshold causes zero changes (got %zu)",
        transitions);

  CHECK(lodAt(streamer, id, 157.0, now_s) == LodLevel::Culled, "cull + h + 1 m is Culled");
  CHECK(lodAt(streamer, id, 149.0, now_s + 1.0) == LodLevel::Low,
        "149 m re-enters Low from Culled");
}

// ---------------------------------------------------------------------------
// Per-frame load budget
// ---------------------------------------------------------------------------

void testPerFrameLoadBudget() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 2.0;
  cfg.max_loads_per_frame = 2;
  cfg.max_unloads_per_frame = 2;
  LodChunkStreamer streamer(cfg);

  // Five chunks in a row on +X, all inside the High band, nearest first.
  std::vector<std::uint32_t> ids;
  for (int i = 0; i < 5; ++i) {
    const double x = 12.0 + 6.0 * static_cast<double>(i);
    ids.push_back(streamer.registerChunk(
        makeChunkDesc("chunk_" + std::to_string(i), Vector3{x, 0.0, 0.0}, 500.0, 800.0, 1200.0)));
  }

  const Vector3 viewer{0.0, 0.0, 0.0};
  const LodStreamStepResult frame0 = streamer.update(viewer, 0.0);
  CHECK(frame0.load_requests.size() == 2u, "the load budget caps the first frame at 2 (got %zu)",
        frame0.load_requests.size());
  CHECK(frame0.load_requests == std::vector<std::uint32_t>({ids[0], ids[1]}),
        "the two nearest chunks are requested first");
  CHECK(frame0.loaded_count == 0u, "nothing is loaded yet");
  CHECK(frame0.high_count == 5u, "all five chunks sit in the High tier (got %zu)",
        frame0.high_count);

  CHECK(streamer.markChunkLoaded(frame0.load_requests[0], true), "load nearest chunk");
  CHECK(streamer.markChunkLoaded(frame0.load_requests[1], true), "load second chunk");

  const LodStreamStepResult frame1 = streamer.update(viewer, 0.016);
  CHECK(frame1.load_requests == std::vector<std::uint32_t>({ids[2], ids[3]}),
        "the next two chunks are requested once the first two are resident");
  CHECK(frame1.loaded_count == 2u, "two chunks are resident (got %zu)", frame1.loaded_count);

  CHECK(streamer.markChunkLoaded(ids[2], true), "load third chunk");
  CHECK(streamer.markChunkLoaded(ids[3], true), "load fourth chunk");

  const LodStreamStepResult frame2 = streamer.update(viewer, 0.032);
  CHECK(frame2.load_requests == std::vector<std::uint32_t>({ids[4]}),
        "the last chunk is requested on the third frame");
  CHECK(frame2.loaded_count == 4u, "four chunks are resident (got %zu)", frame2.loaded_count);

  CHECK(streamer.markChunkLoaded(ids[4], true), "load fifth chunk");
  const LodStreamStepResult frame3 = streamer.update(viewer, 0.048);
  CHECK(frame3.load_requests.empty(), "no further loads once everything is resident");
  CHECK(frame3.loaded_count == 5u, "all five chunks are resident (got %zu)", frame3.loaded_count);
  CHECK(frame3.high_count == 5u, "all five chunks are High (got %zu)", frame3.high_count);
  CHECK(frame3.culled_count == 0u, "nothing is culled");
}

void testCulledChunksAreNotRequested() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  cfg.max_loads_per_frame = 4;
  LodChunkStreamer streamer(cfg);

  const std::uint32_t near_id = streamer.registerChunk(
      makeChunkDesc("near", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0));
  const std::uint32_t far_id = streamer.registerChunk(
      makeChunkDesc("far", Vector3{2000.0, 0.0, 0.0}, 50.0, 100.0, 150.0));

  const LodStreamStepResult step = streamer.update(Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(step.load_requests.size() == 1u, "only the in-range chunk is requested (got %zu)",
        step.load_requests.size());
  CHECK(!step.load_requests.empty() && step.load_requests.front() == near_id,
        "the near chunk is the requested one");
  CHECK(step.culled_count == 1u, "the far chunk is culled (got %zu)", step.culled_count);
  CHECK(step.high_count == 1u, "the near chunk is High (got %zu)", step.high_count);
  CHECK(streamer.findChunk(far_id) != nullptr && streamer.findChunk(far_id)->lod == LodLevel::Culled,
        "the far chunk state is Culled");
}

// ---------------------------------------------------------------------------
// LRU unload grace period
// ---------------------------------------------------------------------------

void testUnloadGracePeriodAndFarthestFirst() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 6.0;
  cfg.unload_grace_s = 8.0;
  cfg.max_loads_per_frame = 8;
  cfg.max_unloads_per_frame = 1;  // one eviction per frame, so the order is observable
  LodChunkStreamer streamer(cfg);

  LodChunkDesc near_desc = makeChunkDesc("near", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  near_desc.high_obj = fs::make<fs::Group>();
  LodChunkDesc far_desc = makeChunkDesc("far", Vector3{40.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  far_desc.high_obj = fs::make<fs::Group>();

  const std::uint32_t near_id = streamer.registerChunk(near_desc);
  const std::uint32_t far_id = streamer.registerChunk(far_desc);

  // Both chunks are resident and needed at t = 0.
  const LodStreamStepResult warmup = streamer.update(Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(warmup.loaded_count == 2u, "both chunks start resident (got %zu)", warmup.loaded_count);
  CHECK(warmup.unload_requests.empty(), "nothing is unloaded while the chunks are needed");
  CHECK(streamer.findChunk(near_id) != nullptr && streamer.findChunk(near_id)->high_obj->visible,
        "the near chunk is visible while nearby");

  // Teleport far away: both chunks are now culled but still resident.
  const Vector3 away{-800.0, 0.0, 0.0};
  const LodStreamStepResult left = streamer.update(away, 0.5);
  CHECK(left.culled_count == 2u, "both chunks are culled after the teleport (got %zu)",
        left.culled_count);
  CHECK(left.unload_requests.empty(), "a fresh cull does not unload instantly");
  CHECK(left.lod_changes.size() == 2u, "both chunks report one transition each (got %zu)",
        left.lod_changes.size());

  // t + 5 s: still inside the 8 s grace window.
  const LodStreamStepResult grace = streamer.update(away, 0.5 + 5.0);
  CHECK(grace.unload_requests.empty(), "t + 5 s is inside the 8 s grace period (got %zu unloads)",
        grace.unload_requests.size());
  CHECK(grace.loaded_count == 2u, "both chunks are still resident (got %zu)", grace.loaded_count);

  // t + 9 s: past the grace window, farthest first.
  const LodStreamStepResult expired = streamer.update(away, 0.5 + 9.0);
  CHECK(expired.unload_requests.size() == 1u, "the per-frame unload budget emits one request");
  CHECK(!expired.unload_requests.empty() && expired.unload_requests.front() == far_id,
        "the farthest chunk is unloaded first");

  CHECK(streamer.markChunkLoaded(far_id, false), "apply the unload");
  const LodStreamStepResult after = streamer.update(away, 0.5 + 9.016);
  CHECK(after.unload_requests.size() == 1u, "the second eviction is emitted next frame");
  CHECK(!after.unload_requests.empty() && after.unload_requests.front() == near_id,
        "the remaining chunk follows");
  CHECK(after.loaded_count == 1u, "only the near chunk is left resident before the eviction lands");
}

void testNeededChunkIsNotUnloaded() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  cfg.unload_grace_s = 2.0;
  LodChunkStreamer streamer(cfg);

  LodChunkDesc desc = makeChunkDesc("resident", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  desc.high_obj = fs::make<fs::Group>();
  const std::uint32_t id = streamer.registerChunk(desc);

  for (int i = 0; i < 50; ++i) {
    const LodStreamStepResult step =
        streamer.update(viewerAtSurfaceDistance(20.0), 10.0 + static_cast<double>(i));
    CHECK(step.unload_requests.empty(), "a needed chunk is never unloaded (step %d)", i);
  }
  CHECK(streamer.findChunk(id) != nullptr && streamer.findChunk(id)->loaded,
        "the needed chunk is still resident");
}

// ---------------------------------------------------------------------------
// Statistics
// ---------------------------------------------------------------------------

void testCounters() {
  LodStreamerConfig cfg{};
  cfg.hysteresis_m = 0.0;
  cfg.max_loads_per_frame = 8;
  LodChunkStreamer streamer(cfg);

  // One chunk per tier, all centered on a line along +X with the viewer at the origin.
  LodChunkDesc high_desc = makeChunkDesc("high", Vector3{0.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  high_desc.high_obj = fs::make<fs::Group>();
  LodChunkDesc med_desc = makeChunkDesc("med", Vector3{kRadiusM + 75.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  LodChunkDesc low_desc = makeChunkDesc("low", Vector3{kRadiusM + 130.0, 0.0, 0.0}, 50.0, 100.0, 150.0);
  LodChunkDesc culled_desc =
      makeChunkDesc("culled", Vector3{kRadiusM + 400.0, 0.0, 0.0}, 50.0, 100.0, 150.0);

  streamer.registerChunk(high_desc);
  streamer.registerChunk(med_desc);
  streamer.registerChunk(low_desc);
  streamer.registerChunk(culled_desc);

  const LodStreamStepResult step = streamer.update(Vector3{0.0, 0.0, 0.0}, 0.0);
  CHECK(step.high_count == 1u, "one High chunk (got %zu)", step.high_count);
  CHECK(step.med_count == 1u, "one Medium chunk (got %zu)", step.med_count);
  CHECK(step.low_count == 1u, "one Low chunk (got %zu)", step.low_count);
  CHECK(step.culled_count == 1u, "one Culled chunk (got %zu)", step.culled_count);
  CHECK(step.loaded_count == 1u, "only the chunk with an attached mesh counts as loaded (got %zu)",
        step.loaded_count);
  CHECK(step.load_requests.size() == 2u, "the med and low chunks are requested (got %zu)",
        step.load_requests.size());
  CHECK(step.lod_changes.size() == 3u,
        "the three in-range chunks report their initial transition (got %zu)",
        step.lod_changes.size());

  // Every chunk enters the tiers it is supposed to; the counters follow.
  const LodStreamStepResult far = streamer.update(Vector3{0.0, 0.0, 0.0}, 0.016);
  CHECK(far.lod_changes.empty(), "a second identical update changes nothing (got %zu)",
        far.lod_changes.size());
}

}  // namespace

int main() {
  testLodLevelNames();
  testRegistrationGeometryAndIds();
  testThresholdSanitizing();
  testLookupAndUnregister();
  testFourTierSelectionAndVisibility();
  testMediumFallbackToHighMesh();
  testSingleObjectAliasedAcrossTiers();
  testUnloadedChunkHidesEverything();
  testHysteresisAroundHighThreshold();
  testHysteresisAroundMediumAndCullThresholds();
  testPerFrameLoadBudget();
  testCulledChunksAreNotRequested();
  testUnloadGracePeriodAndFarthestFirst();
  testNeededChunkIsNotUnloaded();
  testCounters();

  if (failures > 0) {
    std::printf("lod_streamer_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("lod_streamer_test: OK\n");
  return 0;
}
