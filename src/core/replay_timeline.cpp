// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic replay timeline, visual-state packer, and playback controller.
 *
 * The module is game-agnostic: a host pushes keyframes of whatever it draws
 * (a subject pose, packed visual fields, entity samples, tracers), tags events
 * as markers, and then plays the window back at any speed from any camera mode.
 *
 * Everything here is a pure function of the recorded data, so the same window
 * replays identically on every frame and the sampled values never drift.
 */
#include "core/replay_timeline.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>

namespace fs::replay {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kTwoPi = 2.0 * kPi;

/** A cadence step below this would busy-loop the recorder, so it is the floor. */
constexpr double kMinStep = 1e-4;

/** Frames older than this many are dropped in one batch, never one at a time. */
constexpr std::size_t kTrimBatch = 32;

constexpr double kMaxPitchRad = 1.48;

double clampUnit(double u) noexcept { return std::clamp(u, 0.0, 1.0); }

/** A positive, finite capture step (a broken value falls back to the floor). */
double positiveStep(double step) noexcept {
  return std::isfinite(step) ? std::max(kMinStep, step) : kMinStep;
}

/** A finite keep window of at least one second. */
double sanitizeKeep(double seconds) noexcept {
  return std::isfinite(seconds) ? std::max(1.0, seconds) : 180.0;
}

/** The field named `key` in `fields`, or null when the frame does not carry it. */
const PackedRef* findField(const PackedFields& fields, const std::string& key) noexcept {
  for (const auto& entry : fields)
    if (entry.first == key) return &entry.second;
  return nullptr;
}

bool isSmoothKey(const std::vector<std::string>& keys, const std::string& key) noexcept {
  return std::find(keys.begin(), keys.end(), key) != keys.end();
}

/** A packed float as an int without undefined behaviour on garbage input. */
int floatToInt(float v) noexcept {
  if (!std::isfinite(v)) return 0;
  return static_cast<int>(std::clamp(v, -2.0e9F, 2.0e9F));
}

/** The yaw (rad) that `rotation` turns the -Z axis to, on the ground plane. */
double yawFromQuat(double x, double y, double z, double w) noexcept {
  const double forward_x = -2.0 * (w * y + z * x);
  const double forward_z = -1.0 + 2.0 * (x * x + y * y);
  if (!std::isfinite(forward_x) || !std::isfinite(forward_z)) return 0.0;
  if (forward_x * forward_x + forward_z * forward_z < 1e-12) return 0.0;
  return std::atan2(-forward_x, -forward_z);
}

}  // namespace

// ---------------------------------------------------------------- interpolation

double lerpAngle(double a_rad, double b_rad, double u) noexcept {
  const double weight = clampUnit(u);
  const double delta = b_rad - a_rad;
  if (!std::isfinite(delta)) return a_rad;
  // The short way round: the delta folded into [-pi, +pi].
  const double wrapped = std::remainder(delta, kTwoPi);
  return a_rad + wrapped * weight;
}

Pose7 interpolatePose7(const Pose7& a, const Pose7& b, double u) noexcept {
  const double weight = clampUnit(u);
  Pose7 out{};
  for (std::size_t i = 0; i < 3; ++i)
    out[i] = static_cast<float>(static_cast<double>(a[i]) +
                               (static_cast<double>(b[i]) - static_cast<double>(a[i])) * weight);

  double from[4] = {a[3], a[4], a[5], a[6]};
  double to[4] = {b[3], b[4], b[5], b[6]};
  const double dot =
      from[0] * to[0] + from[1] * to[1] + from[2] * to[2] + from[3] * to[3];
  // Both signs describe the same rotation; pick the one that keeps the arc short.
  if (dot < 0.0)
    for (double& v : to) v = -v;

  double mixed[4];
  double length_sq = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    mixed[i] = from[i] + (to[i] - from[i]) * weight;
    length_sq += mixed[i] * mixed[i];
  }
  if (!std::isfinite(length_sq) || length_sq < 1e-12) {
    out[3] = 0.0F;
    out[4] = 0.0F;
    out[5] = 0.0F;
    out[6] = 1.0F;
    return out;
  }
  const double inv_length = 1.0 / std::sqrt(length_sq);
  for (std::size_t i = 0; i < 4; ++i)
    out[3 + i] = static_cast<float>(mixed[i] * inv_length);
  return out;
}

// ------------------------------------------------------------------ VisualPacker

void VisualPacker::reset() {
  keys_.reset();
  sizes_.clear();
  kinds_.clear();
  texts_.clear();
  size_ = 0;
}

std::vector<float> VisualPacker::pack(const PackedFields& fields) {
  if (!keys_) {
    // The first pack fixes the layout: keys, kinds and widths never change after
    // this, so every frame of a replay decodes with the same offsets.
    keys_.emplace();
    for (const auto& entry : fields) {
      const PackedRef& ref = entry.second;
      const bool numeric =
          std::holds_alternative<double*>(ref) || std::holds_alternative<int*>(ref);
      const bool boolean = std::holds_alternative<bool*>(ref);
      const bool text = std::holds_alternative<std::string*>(ref);
      const char kind = numeric ? 'n' : boolean ? 'b' : text ? 's' : 'a';
      int width = 1;
      if (kind == 'a' && std::holds_alternative<std::vector<double>*>(ref)) {
        const std::vector<double>* array = std::get<std::vector<double>*>(ref);
        if (array != nullptr) width = static_cast<int>(array->size());
      }
      keys_->push_back(entry.first);
      kinds_.push_back(kind);
      sizes_.push_back(std::max(0, width));
      size_ += std::max(0, width);
    }
  }

  std::vector<float> out(static_cast<std::size_t>(std::max(0, size_)), 0.0F);
  std::size_t at = 0;
  for (std::size_t i = 0; i < keys_->size(); ++i) {
    const std::size_t width = static_cast<std::size_t>(sizes_[i]);
    const PackedRef* ref = findField(fields, (*keys_)[i]);
    const char kind = kinds_[i];
    if (ref != nullptr && at < out.size()) {
      if (kind == 'n') {
        if (std::holds_alternative<int*>(*ref)) {
          const int* v = std::get<int*>(*ref);
          out[at] = v != nullptr ? static_cast<float>(*v) : 0.0F;
        } else if (std::holds_alternative<double*>(*ref)) {
          const double* v = std::get<double*>(*ref);
          out[at] = v != nullptr ? static_cast<float>(*v) : 0.0F;
        }
      } else if (kind == 'b') {
        const bool* v = std::holds_alternative<bool*>(*ref) ? std::get<bool*>(*ref) : nullptr;
        out[at] = v != nullptr && *v ? 1.0F : 0.0F;
      } else if (kind == 's') {
        std::string text;
        const std::string* v = std::holds_alternative<std::string*>(*ref)
                                   ? std::get<std::string*>(*ref)
                                   : nullptr;
        if (v != nullptr) text = *v;
        // One table for the whole replay: the packed value is the text's index.
        auto found = std::find(texts_.begin(), texts_.end(), text);
        std::size_t id = static_cast<std::size_t>(found - texts_.begin());
        if (found == texts_.end()) {
          texts_.push_back(text);
          id = texts_.size() - 1;
        }
        out[at] = static_cast<float>(id);
      } else if (std::holds_alternative<std::vector<double>*>(*ref)) {
        const std::vector<double>* v = std::get<std::vector<double>*>(*ref);
        if (v != nullptr) {
          for (std::size_t j = 0; j < width && at + j < out.size(); ++j)
            out[at + j] = j < v->size() ? static_cast<float>((*v)[j]) : 0.0F;
        }
      }
    }
    at += width;
  }
  return out;
}

void VisualPacker::unpack(const std::vector<float>& packed, const PackedFields& fields) const {
  if (!keys_) return;
  std::size_t at = 0;
  for (std::size_t i = 0; i < keys_->size(); ++i) {
    const std::size_t width = static_cast<std::size_t>(sizes_[i]);
    const PackedRef* ref = findField(fields, (*keys_)[i]);
    const char kind = kinds_[i];
    const float head = at < packed.size() ? packed[at] : 0.0F;
    if (ref != nullptr) {
      if (kind == 'n') {
        if (std::holds_alternative<double*>(*ref)) {
          double* v = std::get<double*>(*ref);
          if (v != nullptr) *v = static_cast<double>(head);
        } else if (std::holds_alternative<int*>(*ref)) {
          int* v = std::get<int*>(*ref);
          if (v != nullptr) *v = floatToInt(head);
        }
      } else if (kind == 'b') {
        bool* v = std::holds_alternative<bool*>(*ref) ? std::get<bool*>(*ref) : nullptr;
        if (v != nullptr) *v = head != 0.0F;
      } else if (kind == 's') {
        std::string* v = std::holds_alternative<std::string*>(*ref)
                             ? std::get<std::string*>(*ref)
                             : nullptr;
        if (v != nullptr) {
          const std::size_t id =
              std::isfinite(head) && head >= 0.0F ? static_cast<std::size_t>(head) : texts_.size();
          *v = id < texts_.size() ? texts_[id] : std::string();
        }
      } else if (std::holds_alternative<std::vector<double>*>(*ref)) {
        std::vector<double>* v = std::get<std::vector<double>*>(*ref);
        if (v != nullptr) {
          if (v->size() < width) v->resize(width, 0.0);
          for (std::size_t j = 0; j < width; ++j) {
            const std::size_t k = at + j;
            (*v)[j] = k < packed.size() ? static_cast<double>(packed[k]) : 0.0;
          }
        }
      }
    }
    at += width;
  }
}

std::vector<float> VisualPacker::mix(const std::vector<float>& a,
                                     const std::vector<float>& b,
                                     double u,
                                     const std::vector<std::string>& smooth_keys) const {
  std::vector<float> out = a;
  if (!keys_ || a.size() != b.size() || !(u > 0.0) || out.empty()) return out;
  const double weight = clampUnit(u);
  std::size_t at = 0;
  for (std::size_t i = 0; i < keys_->size(); ++i) {
    const std::size_t width = static_cast<std::size_t>(sizes_[i]);
    const bool smoothable = kinds_[i] == 'n' || kinds_[i] == 'a';
    if (smoothable && isSmoothKey(smooth_keys, (*keys_)[i])) {
      const std::size_t end = at + width;
      for (std::size_t j = at; j < end && j < out.size(); ++j)
        out[j] = static_cast<float>(static_cast<double>(a[j]) +
                                    (static_cast<double>(b[j]) - static_cast<double>(a[j])) * weight);
    }
    // Bools, texts and unlisted fields keep the value of `a`: a lamp that was on
    // stays on until the frame that turns it off.
    at += width;
  }
  return out;
}

// ------------------------------------------------------------------ ReplayCadence

std::optional<ReplayCadence::Due> ReplayCadence::due(double t) noexcept {
  if (!std::isfinite(t)) return std::nullopt;
  const double primary_step = positiveStep(primary_step_s);
  if (t < next_primary_) return std::nullopt;
  // Catch up at most one step: a stalled ticker never fires a burst of frames.
  next_primary_ = std::max(next_primary_ + primary_step, t - primary_step);

  Due out;
  const double secondary_step = positiveStep(secondary_step_s);
  if (t >= next_secondary_) {
    out.secondary = true;
    next_secondary_ = std::max(next_secondary_ + secondary_step, t - secondary_step);
  }
  const double tertiary_step = positiveStep(tertiary_step_s);
  if (t >= next_tertiary_) {
    out.tertiary = true;
    next_tertiary_ = std::max(next_tertiary_ + tertiary_step, t - tertiary_step);
  }
  return out;
}

// ----------------------------------------------------------------- ReplayTimeline

ReplayTimeline::ReplayTimeline(double max_keep_seconds)
    : max_keep_s_(sanitizeKeep(max_keep_seconds)) {}

void ReplayTimeline::clear(const std::string& subject_tag) {
  frames_.clear();
  markers_.clear();
  subject_tag_ = subject_tag;
}

void ReplayTimeline::setMaxKeepSeconds(double seconds) noexcept {
  max_keep_s_ = sanitizeKeep(seconds);
}

void ReplayTimeline::pushFrame(ReplayKeyFrame frame) {
  frames_.push_back(std::move(frame));
  const double from = frames_.back().t - max_keep_s_;

  std::size_t drop = 0;
  while (drop + 1 < frames_.size() && frames_[drop].t < from) ++drop;
  if (drop <= kTrimBatch) return;

  // The first frame that stays must still describe the visual state: a part a
  // frame does not carry means "as in the last frame that had it".
  ReplayKeyFrame& keep = frames_[drop];
  for (std::size_t i = drop; i-- > 0 && !keep.packed_visual;)
    if (frames_[i].packed_visual) keep.packed_visual = frames_[i].packed_visual;

  frames_.erase(frames_.begin(), frames_.begin() + static_cast<std::ptrdiff_t>(drop));

  const double front = frames_.front().t;
  std::size_t gone = 0;
  while (gone < markers_.size() && markers_[gone].t < front) ++gone;
  if (gone > 0) markers_.erase(markers_.begin(), markers_.begin() + static_cast<std::ptrdiff_t>(gone));
}

void ReplayTimeline::addMarker(ReplayMarker marker) {
  // Markers stay ordered by time, which is what both the scrubber and
  // recentMarkerAt() rely on.
  const auto at = std::upper_bound(markers_.begin(), markers_.end(), marker.t,
                                   [](double t, const ReplayMarker& m) { return t < m.t; });
  markers_.insert(at, std::move(marker));
}

double ReplayTimeline::start() const noexcept { return frames_.empty() ? 0.0 : frames_.front().t; }

double ReplayTimeline::end() const noexcept { return frames_.empty() ? 0.0 : frames_.back().t; }

double ReplayTimeline::duration() const noexcept { return end() - start(); }

FrameBracket ReplayTimeline::findBracket(double t) const noexcept {
  FrameBracket bracket;
  if (frames_.empty()) return bracket;

  double target = t;
  if (!std::isfinite(target)) target = start();
  target = std::clamp(target, start(), end());

  const auto it = std::lower_bound(frames_.begin(), frames_.end(), target,
                                   [](const ReplayKeyFrame& f, double v) { return f.t < v; });
  if (it == frames_.begin()) {
    bracket.valid = true;
    return bracket;
  }
  if (it == frames_.end()) {
    bracket.index_a = bracket.index_b = frames_.size() - 1;
    bracket.valid = true;
    return bracket;
  }

  const std::size_t index_b = static_cast<std::size_t>(it - frames_.begin());
  if (frames_[index_b].t == target) {
    // An exact hit names its own frame: bracketing it as "the end of the
    // previous span" would interpolate with u == 1 and hide entities that
    // only the newer frame has.
    bracket.index_a = index_b;
    bracket.index_b = index_b;
    bracket.valid = true;
    return bracket;
  }
  const std::size_t index_a = index_b - 1;
  const double ta = frames_[index_a].t;
  const double tb = frames_[index_b].t;
  bracket.index_a = index_a;
  bracket.index_b = index_b;
  bracket.u = tb > ta ? clampUnit((target - ta) / (tb - ta)) : 0.0;
  bracket.valid = true;
  return bracket;
}

const ReplayMarker* ReplayTimeline::recentMarkerAt(double t, double lookback_s) const noexcept {
  if (markers_.empty() || !std::isfinite(t)) return nullptr;
  const double latest = t + 0.2;
  const auto it = std::upper_bound(markers_.begin(), markers_.end(), latest,
                                   [](double v, const ReplayMarker& m) { return v < m.t; });
  if (it == markers_.begin()) return nullptr;
  const ReplayMarker& newest = *(it - 1);
  const double lookback = std::isfinite(lookback_s) ? std::max(0.0, lookback_s) : 0.0;
  if (newest.t < t - lookback) return nullptr;
  return &newest;
}

const char* replayCameraModeName(ReplayCameraMode mode) noexcept {
  switch (mode) {
    case ReplayCameraMode::FollowBehind:
      return "FOLLOW";
    case ReplayCameraMode::FirstPerson:
      return "FIRST PERSON";
    case ReplayCameraMode::FreeCam:
      return "FREE CAM";
  }
  return "FOLLOW";
}

// ----------------------------------------------------------------- ReplayPlayback

void ReplayPlayback::bind(const ReplayTimeline* timeline, std::optional<double> start_at) {
  timeline_ = timeline;
  seeks_ = 0;
  playing_ = true;
  const double lo = timeline_ != nullptr ? timeline_->start() : 0.0;
  const double hi = timeline_ != nullptr ? timeline_->end() : 0.0;
  double target = start_at.value_or(lo);
  if (!std::isfinite(target)) target = lo;
  t_ = std::clamp(target, lo, hi);
}

void ReplayPlayback::unbind() noexcept {
  timeline_ = nullptr;
  playing_ = false;
}

void ReplayPlayback::setSpeed(double s) noexcept {
  if (!std::isfinite(s)) return;
  speed_ = std::clamp(s, 0.1, 8.0);
}

void ReplayPlayback::cycleSpeed() noexcept {
  // The preset ladder: slow motion up to the fastest playback, then round again.
  static constexpr double kPresets[] = {0.25, 0.5, 1.0, 2.0, 4.0};
  for (const double preset : kPresets) {
    if (preset > speed_ + 1e-6) {
      speed_ = preset;
      return;
    }
  }
  speed_ = kPresets[0];
}

void ReplayPlayback::cycleCameraMode() noexcept {
  switch (camera_mode_) {
    case ReplayCameraMode::FollowBehind:
      camera_mode_ = ReplayCameraMode::FirstPerson;
      break;
    case ReplayCameraMode::FirstPerson:
      camera_mode_ = ReplayCameraMode::FreeCam;
      break;
    case ReplayCameraMode::FreeCam:
      camera_mode_ = ReplayCameraMode::FollowBehind;
      break;
  }
}

void ReplayPlayback::advance(double dt_s) noexcept {
  if (!playing_ || !active() || !std::isfinite(dt_s) || dt_s == 0.0) return;
  const double lo = timeline_->start();
  const double hi = timeline_->end();
  t_ += dt_s * speed_;
  if (t_ >= hi) {
    t_ = hi;
    playing_ = false;
    return;
  }
  if (t_ < lo) t_ = lo;
}

void ReplayPlayback::seek(double target_t) noexcept {
  if (!std::isfinite(target_t)) return;
  ++seeks_;
  const double lo = timeline_ != nullptr ? timeline_->start() : 0.0;
  const double hi = timeline_ != nullptr ? timeline_->end() : 0.0;
  t_ = std::clamp(target_t, lo, hi);
}

void ReplayPlayback::stepSeconds(double delta_s) noexcept {
  if (!std::isfinite(delta_s)) return;
  seek(t_ + delta_s);
}

bool ReplayPlayback::seekToMarker(std::size_t marker_index, double lead_in_s) noexcept {
  if (timeline_ == nullptr) return false;
  const std::vector<ReplayMarker>& marks = timeline_->markers();
  if (marker_index >= marks.size()) return false;
  const double lead_in = std::isfinite(lead_in_s) ? lead_in_s : 0.0;
  seek(marks[marker_index].t - lead_in);
  return true;
}

void ReplayPlayback::startKillcamTail(double window_s, double playback_speed) noexcept {
  if (timeline_ == nullptr) return;
  setSpeed(playback_speed);
  const double window = std::isfinite(window_s) ? std::max(0.0, window_s) : 0.0;
  seek(timeline_->end() - window);
  playing_ = true;
}

void ReplayPlayback::moveFreeCam(double forward,
                                 double right,
                                 double up,
                                 double dt_s,
                                 double speed_mps) noexcept {
  if (!std::isfinite(forward) || !std::isfinite(right) || !std::isfinite(up) ||
      !std::isfinite(dt_s) || !std::isfinite(speed_mps))
    return;
  const double yaw = free_cam_yaw_rad;
  const double pitch = std::clamp(free_cam_pitch_rad, -kMaxPitchRad, kMaxPitchRad);
  const double cos_pitch = std::cos(pitch);
  // Right-handed, Y up: yaw turns around +Y, pitch lifts the view.
  const std::array<double, 3> fwd{-std::sin(yaw) * cos_pitch, std::sin(pitch), -std::cos(yaw) * cos_pitch};
  const std::array<double, 3> side{std::cos(yaw), 0.0, -std::sin(yaw)};
  const double distance = dt_s * std::max(0.0, speed_mps);
  for (std::size_t i = 0; i < 3; ++i) {
    const double lift = i == 1 ? up : 0.0;
    free_cam_pos[i] += (fwd[i] * forward + side[i] * right + lift) * distance;
  }
}

void ReplayPlayback::rotateFreeCam(double dyaw_rad, double dpitch_rad) noexcept {
  if (std::isfinite(dyaw_rad)) {
    free_cam_yaw_rad = std::remainder(free_cam_yaw_rad + dyaw_rad, kTwoPi);
  }
  if (std::isfinite(dpitch_rad)) {
    free_cam_pitch_rad = std::clamp(free_cam_pitch_rad + dpitch_rad, -kMaxPitchRad, kMaxPitchRad);
  }
}

void ReplayPlayback::snapFreeCamToSubject(double back_m, double up_m) noexcept {
  const double back = std::isfinite(back_m) ? std::max(0.0, back_m) : 0.0;
  const double up = std::isfinite(up_m) ? up_m : 0.0;
  const Pose7 pose = sampleSubjectPose();

  double qx = pose[3];
  double qy = pose[4];
  double qz = pose[5];
  double qw = pose[6];
  const double length = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (!(length > 1e-8) || !std::isfinite(length)) {
    qx = 0.0;
    qy = 0.0;
    qz = 0.0;
    qw = 1.0;
  } else {
    qx /= length;
    qy /= length;
    qz /= length;
    qw /= length;
  }

  const double yaw = yawFromQuat(qx, qy, qz, qw);
  // The subject's own forward on the ground plane, then the camera set back
  // along it and lifted by up_m, aimed down at the subject.
  const std::array<double, 3> subject_forward{-std::sin(yaw), 0.0, -std::cos(yaw)};
  free_cam_pos[0] = static_cast<double>(pose[0]) - subject_forward[0] * back;
  free_cam_pos[1] = static_cast<double>(pose[1]) + up;
  free_cam_pos[2] = static_cast<double>(pose[2]) - subject_forward[2] * back;
  free_cam_yaw_rad = yaw;
  free_cam_pitch_rad = std::clamp(-std::atan2(up, back), -kMaxPitchRad, kMaxPitchRad);
}

double ReplayPlayback::normalizedProgress() const noexcept {
  if (timeline_ == nullptr) return 0.0;
  const double span = timeline_->duration();
  if (!(span > 0.0)) return 0.0;
  return clampUnit((t_ - timeline_->start()) / span);
}

Pose7 ReplayPlayback::sampleSubjectPose() const noexcept {
  if (timeline_ == nullptr || timeline_->empty()) return Pose7{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F};
  const FrameBracket bracket = timeline_->findBracket(t_);
  const std::deque<ReplayKeyFrame>& frames = timeline_->frames();
  const Pose7& a = frames[bracket.index_a].subject_pose;
  if (!bracket.valid || bracket.index_b == bracket.index_a || !(bracket.u > 0.0)) return a;
  return interpolatePose7(a, frames[bracket.index_b].subject_pose, bracket.u);
}

std::vector<ReplayEntitySample> ReplayPlayback::sampleEntities() const {
  std::vector<ReplayEntitySample> out;
  if (timeline_ == nullptr || timeline_->empty()) return out;
  const FrameBracket bracket = timeline_->findBracket(t_);
  const std::deque<ReplayKeyFrame>& frames = timeline_->frames();
  out = frames[bracket.index_a].entities;
  if (!bracket.valid || bracket.index_b == bracket.index_a || !(bracket.u > 0.0)) return out;

  // Entities are matched by id across the two frames; one that only the newer
  // frame has waits for the next frame boundary instead of popping in.
  const std::vector<ReplayEntitySample>& next = frames[bracket.index_b].entities;
  for (ReplayEntitySample& sample : out) {
    for (const ReplayEntitySample& other : next) {
      if (other.entity_id != sample.entity_id) continue;
      sample.pose = interpolatePose7(sample.pose, other.pose, bracket.u);
      sample.yaw_rad = static_cast<float>(lerpAngle(sample.yaw_rad, other.yaw_rad, bracket.u));
      sample.pitch_rad = static_cast<float>(static_cast<double>(sample.pitch_rad) +
                                            (static_cast<double>(other.pitch_rad) - sample.pitch_rad) *
                                                bracket.u);
      sample.health = static_cast<float>(static_cast<double>(sample.health) +
                                         (static_cast<double>(other.health) - sample.health) *
                                             bracket.u);
      sample.armor = static_cast<float>(static_cast<double>(sample.armor) +
                                        (static_cast<double>(other.armor) - sample.armor) *
                                            bracket.u);
      break;
    }
  }
  return out;
}

std::vector<ReplayTracerSample> ReplayPlayback::sampleRecentTracers(double window_s) const {
  std::vector<ReplayTracerSample> out;
  if (timeline_ == nullptr || timeline_->empty()) return out;
  const std::deque<ReplayKeyFrame>& frames = timeline_->frames();
  const double window = std::isfinite(window_s) ? std::max(0.0, window_s) : 0.0;
  const double from = t_ - window;

  std::size_t i = timeline_->findBracket(from).index_a;
  while (i < frames.size() && frames[i].t < from) ++i;
  for (; i < frames.size(); ++i) {
    const ReplayKeyFrame& frame = frames[i];
    if (frame.t > t_) break;
    out.insert(out.end(), frame.tracers.begin(), frame.tracers.end());
  }
  return out;
}

}  // namespace fs::replay
