// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file lod_streamer.cpp
 * @brief Hysteresis-stabilized 4-tier LOD selection with budgeted chunk streaming.
 */

#include "spatial/lod_streamer.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {

using fs::ObjectPtr;
using fs::Vector3;
using fs::spatial::LodChunkState;
using fs::spatial::LodLevel;

/** Thresholds used when a descriptor carries a non-finite distance. */
inline constexpr double kDefaultHighDistM = 45.0;
inline constexpr double kDefaultMedDistM = 110.0;
inline constexpr double kDefaultCullDistM = 220.0;

/** A chunk is treated as at least this large so that tiny props still get a sane surface band. */
inline constexpr double kMinChunkRadiusM = 0.5;

/** Smallest allowed separation between two consecutive tier thresholds. */
inline constexpr double kMinTierGapM = 1.0e-3;

/** Matches the `LodChunkState` default: the chunk has never been inside the streaming range. */
inline constexpr double kNeverNeededTimeS = -1e9;

[[nodiscard]] double finiteOr(double value, double fallback) noexcept {
  return std::isfinite(value) ? value : fallback;
}

void setVisible(const ObjectPtr& object, bool visible) noexcept {
  if (object) {
    object->visible = visible;
  }
}

/**
 * The finest tier whose *exact* threshold still covers `distance_m`, with no
 * hysteresis.  Used for every transition that moves towards a coarser tier (so
 * that a downgrade is not immediately undone) and for entering from `Culled`
 * (which must pick the best tier the current distance allows).
 */
[[nodiscard]] LodLevel finestTierFor(const LodChunkState& chunk, double distance_m) noexcept {
  if (distance_m < chunk.high_dist_m) {
    return LodLevel::High;
  }
  if (distance_m < chunk.med_dist_m) {
    return LodLevel::Medium;
  }
  if (distance_m <= chunk.cull_dist_m) {
    return LodLevel::Low;
  }
  return LodLevel::Culled;
}

/** Distance from `viewer` to the chunk's bounding sphere, clamped to zero when inside it. */
[[nodiscard]] double surfaceDistance(const Vector3& viewer, const LodChunkState& chunk) noexcept {
  const double center_dist_m = viewer.distanceTo(chunk.center);
  return std::max(0.0, center_dist_m - chunk.radius_m);
}

}  // namespace

namespace fs::spatial {

const char* lodLevelName(LodLevel level) noexcept {
  switch (level) {
    case LodLevel::High:
      return "HIGH";
    case LodLevel::Medium:
      return "MEDIUM";
    case LodLevel::Low:
      return "LOW";
    case LodLevel::Culled:
      return "CULLED";
  }
  return "CULLED";
}

LodChunkStreamer::LodChunkStreamer(const LodStreamerConfig& cfg) : cfg_(cfg) {}

void LodChunkStreamer::clear() {
  chunks_.clear();
  next_id_ = 1;
}

std::uint32_t LodChunkStreamer::registerChunk(const LodChunkDesc& desc) {
  LodChunkState chunk;
  chunk.chunk_id = next_id_++;
  chunk.name = desc.name;
  chunk.bounds = desc.bounds;

  // An empty box collapses to the origin so that distance queries stay finite.
  chunk.center = desc.bounds.getCenter();

  double radius_m = kMinChunkRadiusM;
  if (!desc.bounds.isEmpty()) {
    const Vector3 size = desc.bounds.getSize();
    const double half_diagonal_m = 0.5 * size.length();
    if (std::isfinite(half_diagonal_m)) {
      radius_m = std::max(kMinChunkRadiusM, half_diagonal_m);
    }
  }
  chunk.radius_m = radius_m;

  // Sanitize the band so that high < med < cull always holds, which keeps the
  // hysteresis state machine total and monotonic.
  chunk.high_dist_m = std::max(0.0, finiteOr(desc.high_dist_m, kDefaultHighDistM));
  chunk.med_dist_m =
      std::max(chunk.high_dist_m + kMinTierGapM, finiteOr(desc.med_dist_m, kDefaultMedDistM));
  chunk.cull_dist_m =
      std::max(chunk.med_dist_m + kMinTierGapM, finiteOr(desc.cull_dist_m, kDefaultCullDistM));

  chunk.high_obj = desc.high_obj;
  chunk.med_obj = desc.med_obj;
  chunk.low_obj = desc.low_obj;

  // Chunks whose meshes are already attached count as resident from the start.
  chunk.loaded = static_cast<bool>(desc.high_obj) || static_cast<bool>(desc.med_obj) ||
                 static_cast<bool>(desc.low_obj);
  chunk.lod = LodLevel::Culled;
  chunk.last_needed_time_s = kNeverNeededTimeS;

  syncChunkObjects(chunk);

  const std::uint32_t id = chunk.chunk_id;
  chunks_.push_back(std::move(chunk));
  return id;
}

bool LodChunkStreamer::unregisterChunk(std::uint32_t chunk_id) {
  for (auto it = chunks_.begin(); it != chunks_.end(); ++it) {
    if (it->chunk_id == chunk_id) {
      chunks_.erase(it);
      return true;
    }
  }
  return false;
}

bool LodChunkStreamer::markChunkLoaded(std::uint32_t chunk_id, bool loaded) {
  for (LodChunkState& chunk : chunks_) {
    if (chunk.chunk_id == chunk_id) {
      chunk.loaded = loaded;
      syncChunkObjects(chunk);
      return true;
    }
  }
  return false;
}

const LodChunkState* LodChunkStreamer::findChunk(std::uint32_t chunk_id) const noexcept {
  for (const LodChunkState& chunk : chunks_) {
    if (chunk.chunk_id == chunk_id) {
      return &chunk;
    }
  }
  return nullptr;
}

LodLevel LodChunkStreamer::evaluateLodWithHysteresis(const LodChunkState& chunk,
                                                     double surface_dist_m) const noexcept {
  const double distance_m = std::isfinite(surface_dist_m) ? std::max(0.0, surface_dist_m) : 0.0;
  const double h = std::max(0.0, finiteOr(cfg_.hysteresis_m, 0.0));
  const double high_with_band_m = chunk.high_dist_m + h;
  const double med_with_band_m = chunk.med_dist_m + h;
  const double cull_with_band_m = chunk.cull_dist_m + h;

  switch (chunk.lod) {
    case LodLevel::High:
      // Stay coarse-safe: keep the finest mesh while inside the widened band.
      if (distance_m <= high_with_band_m) {
        return LodLevel::High;
      }
      return finestTierFor(chunk, distance_m);

    case LodLevel::Medium:
      // Upgrades use the exact threshold, downgrades use the widened one.
      if (distance_m < chunk.high_dist_m) {
        return LodLevel::High;
      }
      if (distance_m <= med_with_band_m) {
        return LodLevel::Medium;
      }
      return finestTierFor(chunk, distance_m);

    case LodLevel::Low:
      if (distance_m < chunk.high_dist_m) {
        return LodLevel::High;
      }
      if (distance_m < chunk.med_dist_m) {
        return LodLevel::Medium;
      }
      if (distance_m <= cull_with_band_m) {
        return LodLevel::Low;
      }
      return LodLevel::Culled;

    case LodLevel::Culled:
      // Entering from Culled must not depend on a stale band: pick the finest
      // tier the exact thresholds allow.
      return finestTierFor(chunk, distance_m);
  }
  return LodLevel::Culled;
}

void LodChunkStreamer::syncChunkObjects(LodChunkState& chunk) noexcept {
  // Everything hidden first: aliased pointers (the same mesh registered for two
  // tiers) must not end up leaving more than one LOD mesh visible.
  setVisible(chunk.high_obj, false);
  setVisible(chunk.med_obj, false);
  setVisible(chunk.low_obj, false);

  if (!chunk.loaded || chunk.lod == LodLevel::Culled) {
    return;
  }

  ObjectPtr chosen;
  switch (chunk.lod) {
    case LodLevel::High:
      chosen = chunk.high_obj ? chunk.high_obj : (chunk.med_obj ? chunk.med_obj : chunk.low_obj);
      break;
    case LodLevel::Medium:
      // Partial content: prefer the finer mesh, then the coarser one, so a chunk
      // that only ever built a high-detail mesh never disappears in the mid band.
      chosen = chunk.med_obj ? chunk.med_obj : (chunk.high_obj ? chunk.high_obj : chunk.low_obj);
      break;
    case LodLevel::Low:
      chosen = chunk.low_obj ? chunk.low_obj : (chunk.med_obj ? chunk.med_obj : chunk.high_obj);
      break;
    case LodLevel::Culled:
      break;
  }

  if (chosen) {
    chosen->visible = true;
  }
}

LodStreamStepResult LodChunkStreamer::update(const Vector3& viewer_pos, double now_s) {
  LodStreamStepResult result;
  result.load_requests.reserve(4);
  result.unload_requests.reserve(4);
  result.lod_changes.reserve(4);

  struct Candidate {
    double surface_dist_m = 0.0;
    std::uint32_t chunk_id = 0;
  };
  std::vector<Candidate> load_candidates;
  std::vector<Candidate> unload_candidates;
  load_candidates.reserve(chunks_.size());
  unload_candidates.reserve(chunks_.size());

  const double now = std::isfinite(now_s) ? now_s : 0.0;
  const double grace_s = finiteOr(cfg_.unload_grace_s, 0.0);

  for (LodChunkState& chunk : chunks_) {
    const double surface_dist_m = surfaceDistance(viewer_pos, chunk);

    const LodLevel desired = evaluateLodWithHysteresis(chunk, surface_dist_m);
    if (desired != chunk.lod) {
      chunk.lod = desired;
      result.lod_changes.emplace_back(chunk.chunk_id, desired);
    }

    syncChunkObjects(chunk);
    if (chunk.lod != LodLevel::Culled) {
      chunk.last_needed_time_s = now;
    }

    if (!chunk.loaded && chunk.lod != LodLevel::Culled) {
      load_candidates.push_back({surface_dist_m, chunk.chunk_id});
    } else if (chunk.loaded && chunk.lod == LodLevel::Culled &&
               (now - chunk.last_needed_time_s) >= grace_s) {
      unload_candidates.push_back({surface_dist_m, chunk.chunk_id});
    }
  }

  // Nearest first: the closest chunks get the frame's load budget.
  std::sort(load_candidates.begin(), load_candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.surface_dist_m != b.surface_dist_m) {
                return a.surface_dist_m < b.surface_dist_m;
              }
              return a.chunk_id < b.chunk_id;
            });

  // Farthest first: a bounded unload budget should reclaim the least useful memory.
  std::sort(unload_candidates.begin(), unload_candidates.end(),
            [](const Candidate& a, const Candidate& b) {
              if (a.surface_dist_m != b.surface_dist_m) {
                return a.surface_dist_m > b.surface_dist_m;
              }
              return a.chunk_id < b.chunk_id;
            });

  const std::size_t load_budget = cfg_.max_loads_per_frame;
  const std::size_t unload_budget = cfg_.max_unloads_per_frame;
  const std::size_t load_count = std::min(load_budget, load_candidates.size());
  const std::size_t unload_count = std::min(unload_budget, unload_candidates.size());

  result.load_requests.reserve(load_count);
  for (std::size_t i = 0; i < load_count; ++i) {
    result.load_requests.push_back(load_candidates[i].chunk_id);
  }
  result.unload_requests.reserve(unload_count);
  for (std::size_t i = 0; i < unload_count; ++i) {
    result.unload_requests.push_back(unload_candidates[i].chunk_id);
  }

  for (const LodChunkState& chunk : chunks_) {
    if (chunk.loaded) {
      ++result.loaded_count;
    }
    switch (chunk.lod) {
      case LodLevel::High:
        ++result.high_count;
        break;
      case LodLevel::Medium:
        ++result.med_count;
        break;
      case LodLevel::Low:
        ++result.low_count;
        break;
      case LodLevel::Culled:
        ++result.culled_count;
        break;
    }
  }

  return result;
}

}  // namespace fs::spatial
