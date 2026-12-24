// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Distance-Based LOD & Budgeted Chunk Streamer (`pe_spatial`).
 *
 * Designed for seamless large-world multi-building scenes shared by DriveSim
 * and open-world shooters:
 * - Hysteresis-stabilized 4-tier LOD selection (`High / Medium / Low / Culled`)
 *   to eliminate boundary popping when moving near threshold radii
 * - Frame-budgeted chunk load/unload queues (`max_loads_per_frame`,
 *   `max_unloads_per_frame`) with LRU unload grace period
 * - Optional direct binding to `fs::ObjectPtr` LOD meshes so scene visibility
 *   switches automatically on each `update()` call
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "engine/engine.h"

namespace fs::spatial {

enum class LodLevel : std::uint8_t {
  High = 0,
  Medium = 1,
  Low = 2,
  Culled = 3,
};

[[nodiscard]] const char* lodLevelName(LodLevel level) noexcept;

struct LodChunkDesc {
  std::string name;
  Box3 bounds{};
  double high_dist_m = 45.0;
  double med_dist_m = 110.0;
  double cull_dist_m = 220.0;
  ObjectPtr high_obj;
  ObjectPtr med_obj;
  ObjectPtr low_obj;
};

struct LodChunkState {
  std::uint32_t chunk_id = 0;
  std::string name;
  Box3 bounds{};
  Vector3 center{};
  double radius_m = 1.0;
  double high_dist_m = 45.0;
  double med_dist_m = 110.0;
  double cull_dist_m = 220.0;
  bool loaded = false;
  LodLevel lod = LodLevel::Culled;
  double last_needed_time_s = -1e9;
  ObjectPtr high_obj;
  ObjectPtr med_obj;
  ObjectPtr low_obj;
};

struct LodStreamerConfig {
  double hysteresis_m = 6.0;
  double unload_grace_s = 8.0;
  std::size_t max_loads_per_frame = 2;
  std::size_t max_unloads_per_frame = 2;
};

struct LodStreamStepResult {
  std::vector<std::uint32_t> load_requests;
  std::vector<std::uint32_t> unload_requests;
  std::vector<std::pair<std::uint32_t, LodLevel>> lod_changes;
  std::size_t loaded_count = 0;
  std::size_t high_count = 0;
  std::size_t med_count = 0;
  std::size_t low_count = 0;
  std::size_t culled_count = 0;
};

class LodChunkStreamer {
 public:
  explicit LodChunkStreamer(const LodStreamerConfig& cfg = {});

  void clear();
  void setConfig(const LodStreamerConfig& cfg) noexcept { cfg_ = cfg; }
  [[nodiscard]] const LodStreamerConfig& config() const noexcept { return cfg_; }

  std::uint32_t registerChunk(const LodChunkDesc& desc);
  bool unregisterChunk(std::uint32_t chunk_id);

  /** Marks a chunk as loaded or unloaded after async I/O or procedural build completes. */
  bool markChunkLoaded(std::uint32_t chunk_id, bool loaded);

  /**
   * Evaluates viewer distance against every registered chunk with hysteresis,
   * emits prioritized (nearest-first) load/unload queues bounded by per-frame
   * budgets, and toggles attached `high_obj / med_obj / low_obj` visibility.
   */
  LodStreamStepResult update(const Vector3& viewer_pos, double now_s);

  [[nodiscard]] const std::vector<LodChunkState>& chunks() const noexcept { return chunks_; }
  [[nodiscard]] const LodChunkState* findChunk(std::uint32_t chunk_id) const noexcept;
  [[nodiscard]] std::size_t chunkCount() const noexcept { return chunks_.size(); }

 private:
  LodStreamerConfig cfg_{};
  std::uint32_t next_id_ = 1;
  std::vector<LodChunkState> chunks_;

  [[nodiscard]] LodLevel evaluateLodWithHysteresis(const LodChunkState& chunk,
                                                   double surface_dist_m) const noexcept;
  static void syncChunkObjects(LodChunkState& chunk) noexcept;
};

}  // namespace fs::spatial
