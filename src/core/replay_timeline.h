// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic Replay Timeline, Visual State Packer, and Playback Controller (`pe_core`).
 *
 * Graduated from DriveSim's replay foundation (`src/game/replay.{h,cpp}`) into a
 * game-agnostic Progressive Engine core module shared by DriveSim, shooters, and
 * physics sandboxes (Native + WebAssembly).
 *
 * Features:
 * - `VisualPacker`: packs/unpacks/interpolates arbitrary visual state structs
 *   (numbers, ints, bools, string tables, double arrays) into compact float arrays
 * - `ReplayCadence`: multi-rate capture scheduler (primary / secondary / tertiary)
 * - `ReplayTimeline`: bounded time-window ring buffer with event markers (violations,
 *   kills, deaths, objectives) and O(log N) binary-search frame bracketing
 * - `ReplayPlayback`: play/pause, slow-mo/fast-forward speed presets (0.25x..4x),
 *   scrubbing with seek-generation counter, jump-to-marker with lead-in, pose &
 *   entity interpolation, and Follow / FirstPerson / FreeCam camera modes
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace fs::replay {

using Pose7 = std::array<float, 7>;  // x, y, z, qx, qy, qz, qw
using PackedPart = std::shared_ptr<const std::vector<float>>;
using PackedRef = std::variant<double*, int*, bool*, std::string*, std::vector<double>*>;
using PackedFields = std::vector<std::pair<std::string, PackedRef>>;

/** Shortest-arc angular interpolation in radians. */
[[nodiscard]] double lerpAngle(double a_rad, double b_rad, double u) noexcept;

/** Linear position + shortest-arc normalized quaternion interpolation for Pose7. */
[[nodiscard]] Pose7 interpolatePose7(const Pose7& a, const Pose7& b, double u) noexcept;

/**
 * Packs an arbitrary flat list of named fields into a compact float vector and
 * unpacks or smoothly interpolates selected numeric/array keys between frames.
 */
class VisualPacker {
 public:
  void reset();

  std::vector<float> pack(const PackedFields& fields);
  void unpack(const std::vector<float>& packed, const PackedFields& fields) const;

  [[nodiscard]] std::vector<float> mix(const std::vector<float>& a,
                                       const std::vector<float>& b,
                                       double u,
                                       const std::vector<std::string>& smooth_keys) const;

  [[nodiscard]] std::size_t packedFloatCount() const noexcept {
    return size_ > 0 ? static_cast<std::size_t>(size_) : 0u;
  }

 private:
  std::optional<std::vector<std::string>> keys_;
  std::vector<int> sizes_;
  std::vector<char> kinds_;  // 'n' | 'b' | 's' | 'a'
  int size_ = 0;
  std::vector<std::string> texts_;
};

/** Multi-rate capture cadence gate (matches DriveSim 0.1s/0.2s/0.5s or 60 Hz modes). */
class ReplayCadence {
 public:
  struct Due {
    bool secondary = false;
    bool tertiary = false;
  };

  double primary_step_s = 0.1;
  double secondary_step_s = 0.2;
  double tertiary_step_s = 0.5;

  void reset() noexcept {
    next_primary_ = 0.0;
    next_secondary_ = 0.0;
    next_tertiary_ = 0.0;
  }

  std::optional<Due> due(double t) noexcept;

 private:
  double next_primary_ = 0.0;
  double next_secondary_ = 0.0;
  double next_tertiary_ = 0.0;
};

struct ReplayMarker {
  double t = 0.0;
  std::string category;  // e.g. "kill", "headshot", "death", "c4", "violation"
  std::string label;
  int severity = 0;      // 0=info/hint, 1=minor, 2=major, 3=critical/kill/fail
};

struct ReplayEntitySample {
  std::uint64_t entity_id = 0;
  std::uint16_t kind = 0;
  std::uint8_t team_id = 0;
  Pose7 pose{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  float yaw_rad = 0.0f;
  float pitch_rad = 0.0f;
  float health = 100.0f;
  float armor = 0.0f;
  std::uint8_t stance = 0;
  bool alive = true;
};

struct ReplayTracerSample {
  float x0 = 0.0f, y0 = 0.0f, z0 = 0.0f;
  float x1 = 0.0f, y1 = 0.0f, z1 = 0.0f;
  std::uint32_t color_hex = 0xffdd66u;
};

struct ReplayKeyFrame {
  double t = 0.0;
  Pose7 subject_pose{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  PackedPart packed_visual;
  std::vector<ReplayEntitySample> entities;
  std::vector<ReplayTracerSample> tracers;
};

struct FrameBracket {
  std::size_t index_a = 0;
  std::size_t index_b = 0;
  double u = 0.0;
  bool valid = false;
};

/** Bounded time-window replay recording timeline with markers and O(log N) lookup. */
class ReplayTimeline {
 public:
  explicit ReplayTimeline(double max_keep_seconds = 180.0);

  void clear(const std::string& subject_tag = "");
  void setMaxKeepSeconds(double seconds) noexcept;

  void pushFrame(ReplayKeyFrame frame);
  void addMarker(ReplayMarker marker);

  [[nodiscard]] double start() const noexcept;
  [[nodiscard]] double end() const noexcept;
  [[nodiscard]] double duration() const noexcept;
  [[nodiscard]] std::size_t frameCount() const noexcept { return frames_.size(); }
  [[nodiscard]] bool empty() const noexcept { return frames_.empty(); }
  [[nodiscard]] const std::string& subjectTag() const noexcept { return subject_tag_; }

  [[nodiscard]] const std::deque<ReplayKeyFrame>& frames() const noexcept { return frames_; }
  [[nodiscard]] const std::vector<ReplayMarker>& markers() const noexcept { return markers_; }

  /** Binary search returning surrounding keyframe indices and interpolation weight `u` in [0, 1]. */
  [[nodiscard]] FrameBracket findBracket(double t) const noexcept;

  /** Finds the most recent marker within `[t - lookback_s, t + 0.2]`, if any. */
  [[nodiscard]] const ReplayMarker* recentMarkerAt(double t, double lookback_s = 4.0) const noexcept;

 private:
  double max_keep_s_ = 180.0;
  std::string subject_tag_;
  std::deque<ReplayKeyFrame> frames_;
  std::vector<ReplayMarker> markers_;
};

enum class ReplayCameraMode : std::uint8_t {
  FollowBehind = 0,
  FirstPerson = 1,
  FreeCam = 2,
};

[[nodiscard]] const char* replayCameraModeName(ReplayCameraMode mode) noexcept;

/**
 * Interactive playback clock, scrubber, camera mode controller, and entity
 * interpolator operating over a `ReplayTimeline`.
 */
class ReplayPlayback {
 public:
  void bind(const ReplayTimeline* timeline, std::optional<double> start_at = std::nullopt);
  void unbind() noexcept;

  [[nodiscard]] bool active() const noexcept { return timeline_ != nullptr && !timeline_->empty(); }

  void setPlaying(bool play) noexcept { playing_ = play; }
  void togglePlaying() noexcept { playing_ = !playing_; }
  [[nodiscard]] bool playing() const noexcept { return playing_; }

  void setSpeed(double s) noexcept;
  void cycleSpeed() noexcept;
  [[nodiscard]] double speed() const noexcept { return speed_; }

  void setCameraMode(ReplayCameraMode mode) noexcept { camera_mode_ = mode; }
  void cycleCameraMode() noexcept;
  [[nodiscard]] ReplayCameraMode cameraMode() const noexcept { return camera_mode_; }

  void advance(double dt_s) noexcept;
  void seek(double target_t) noexcept;
  void stepSeconds(double delta_s) noexcept;
  bool seekToMarker(std::size_t marker_index, double lead_in_s = 3.5) noexcept;

  /** Jumps to the tail window `[end - window_s, end]` for an instant Killcam clip. */
  void startKillcamTail(double window_s = 8.0, double playback_speed = 0.5) noexcept;

  /** Updates the replay FreeCam spectator position from normalized forward/right/up inputs. */
  void moveFreeCam(double forward, double right, double up, double dt_s, double speed_mps = 12.0) noexcept;
  void rotateFreeCam(double dyaw_rad, double dpitch_rad) noexcept;
  void snapFreeCamToSubject(double back_m = 4.0, double up_m = 2.2) noexcept;

  [[nodiscard]] double currentTime() const noexcept { return t_; }
  [[nodiscard]] double normalizedProgress() const noexcept;
  [[nodiscard]] std::uint32_t seekCount() const noexcept { return seeks_; }

  [[nodiscard]] Pose7 sampleSubjectPose() const noexcept;
  [[nodiscard]] std::vector<ReplayEntitySample> sampleEntities() const;
  [[nodiscard]] std::vector<ReplayTracerSample> sampleRecentTracers(double window_s = 0.35) const;

  std::array<double, 3> free_cam_pos{0.0, 3.0, 6.0};
  double free_cam_yaw_rad = 0.0;
  double free_cam_pitch_rad = -0.15;

 private:
  const ReplayTimeline* timeline_ = nullptr;
  double t_ = 0.0;
  double speed_ = 1.0;
  bool playing_ = true;
  std::uint32_t seeks_ = 0;
  ReplayCameraMode camera_mode_ = ReplayCameraMode::FollowBehind;
};

}  // namespace fs::replay
