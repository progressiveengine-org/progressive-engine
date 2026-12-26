// SPDX-License-Identifier: AGPL-3.0-only
// 2.2.3, issue #6 item 10 (not in 1.7.7): skid marks on the asphalt – see skidmarks.h
#include "engine/skidmarks.h"

#include <algorithm>
#include <cmath>

/**
 * @file skidmarks.cpp
 * Ring-buffer ribbon geometry extrusion, depth-offset material setup, and
 * 2 Hz alpha aging for `SkidMarks`.
 */
namespace fs {

namespace {

/** Vertical clearance (m) above tyre ground contact, combined with `polygonOffset` to prevent road z-fighting. */
constexpr double LIFT = 0.025;
/** Minimum horizontal travel distance (m) between successive vertices of a tyre ribbon (balances curve smoothness vs. ring span). */
constexpr double STEP = 0.35;
/** Distance discontinuity threshold (m) breaking the trail on teleports, respawns, or replay seeks. */
constexpr double JUMP = 3;
/** Minimum `strength()` required to start or continue depositing visible rubber. */
constexpr double THRESHOLD = 0.12;
/** Base albedo for worn asphalt rubber (near-black, modulated by vertex alpha and scene lighting/shadows). */
constexpr uint32_t RUBBER = 0x141414;

}  // namespace

/**
 * Allocate the fixed-size ring-buffer mesh (`CAPACITY` quads, static `+Y` normals
 * and 16-bit triangle indices, dynamic `position` and RGBA `color` buffers).
 *
 * Depth/layering setup:
 *  - `polygonOffsetFactor = -3`, `polygonOffsetUnits = -6` pulls fragments toward
 *    the camera in depth-buffer space so decals never z-fight with crowned asphalt
 *    even at shallow forward viewing angles;
 *  - `depthWrite = false` prevents semi-transparent overlapping skid marks from
 *    occluding each other or later particles;
 *  - `renderOrder = 2` orders skid marks cleanly above road surfaces (`0`) and
 *    lane markings (`1`), and beneath wheel smoke/spray (`3`) and rain (`10`).
 */
SkidMarks::SkidMarks() : born_(CAPACITY, -1e9), alpha_(static_cast<size_t>(CAPACITY) * 4, 0) {
  const size_t verts = static_cast<size_t>(CAPACITY) * 4;
  pos_ = attr(std::vector<float>(verts * 3), 3);
  col_ = attr(std::vector<float>(verts * 4), 4);
  pos_->setDynamic();
  col_->setDynamic();
  std::vector<float> normal(verts * 3);
  for (size_t i = 0; i < verts; i++) normal[i * 3 + 1] = 1;
  std::vector<uint16_t> idx;
  idx.reserve(static_cast<size_t>(CAPACITY) * 6);
  for (int q = 0; q < CAPACITY; q++) {
    const uint16_t a = static_cast<uint16_t>(q * 4);
    // (0, 1: the start of the piece, left and right; 2, 3: its end – wound to face up)
    idx.insert(idx.end(), {a, static_cast<uint16_t>(a + 1), static_cast<uint16_t>(a + 2), static_cast<uint16_t>(a + 1), static_cast<uint16_t>(a + 3), static_cast<uint16_t>(a + 2)});
  }
  auto g = make<BufferGeometry>();
  g->setAttribute("position", pos_);
  g->setAttribute("normal", attr(std::move(normal), 3));
  g->setAttribute("color", col_);
  g->setIndex(attr(std::move(idx), 1));
  g->setDrawRange(0, 0);
  MaterialPtr material = lambert({
      .color = Color(RUBBER),
      // (the vertex colours carry the alpha: how dark the rubber is, and how far it has faded)
      .vertexColors = true,
      .transparent = true,
      .depthWrite = false,
      .polygonOffset = true,
      .polygonOffsetFactor = -3,
      .polygonOffsetUnits = -6,
  });
  mesh = make<Mesh>(g, material);
  mesh->name = "skid marks";
  // (after the road (0) and its markings (1), with the snow tracks)
  mesh->renderOrder = 2;
  mesh->receiveShadow = true;
  mesh->frustumCulled = false;
  mesh->visible = false;
}

/**
 * Evaluate rubber-deposition intensity `[0, 1]` from wheel contact state.
 * Combines `wh.skid` (lateral drift or throttle wheelspin) with longitudinal
 * braking lockup once negative `slipRatio` exceeds 90% of `slipRatioPeak` at
 * speeds above `2 m/s`, ramping linearly up to `0.7`.
 */
double SkidMarks::strength(const WheelState& wh, double slipRatioPeak, double speed) {
  if (!wh.contact) return 0;
  // sliding sideways or spinning (the tyre beyond its grip) – or braking hard, the wheel past its peak slip
  const double peak = std::max(0.02, std::abs(slipRatioPeak));
  const double braking = std::abs(speed) > 2 && wh.slipRatio < 0 ? std::clamp((-wh.slipRatio / peak - 0.9) / 1.5, 0.0, 0.7) : 0;
  return std::max(wh.skid, braking);
}

/**
 * Poll all four wheels, maintain per-wheel continuity anchors in `trail_`, emit
 * ribbon quads on paved surfaces whenever travel >= `STEP`, and trigger `refade()`
 * every `0.5 s` while any quads are active.
 */
void SkidMarks::update(double time, const Wheels& w, const std::function<bool(double x, double y, double z)>& paved) {
  if (w.wheels) {
    for (int i = 0; i < 4; i++) {
      const WheelState& wh = (*w.wheels)[static_cast<size_t>(i)];
      Trail& t = trail_[static_cast<size_t>(i)];
      const double a = strength(wh, w.slipRatioPeak, w.speed);
      const double x = wh.hx, z = wh.hz, y = wh.hy - w.wheelRadius;
      if (a < THRESHOLD || !(paved == nullptr || paved(x, y, z))) {
        t.on = false;
        t.tip = -1;
        continue;
      }
      const double d = std::hypot(x - t.x, z - t.z);
      if (!t.on || d > JUMP) {
        t = Trail{true, x, y, z, a};
        continue;
      }
      // (the piece being laid reaches the wheel every frame; it is done, and the next begun, once it is a STEP long)
      if (d < 0.03) continue;
      lay(i, x, y, z, a, w.width, time, d >= STEP);
    }
  } else
    for (Trail& t : trail_) t.on = false;
  if (used_ > 0 && time - fadedAt_ >= 0.5) refade(time);
}

/**
 * Extrude one quad segment between the previous wheel contact `trail_[wheel]`
 * and the current contact `(x, y, z)` into ring slot `next_`.
 *
 * Cross-section & shading:
 *  - Computes the horizontal left-hand perpendicular `(-dz/l, dx/l) * width / 2`
 *    to lay two vertices at the previous anchor (`v, v+1`) and two at the new
 *    contact (`v+2, v+3`), raised vertically by `LIFT`.
 *  - Maps slide strength `s` to opacity `0.25 + 0.6 * clamp(s, 0, 1)` (max 0.85
 *    so rubber stays translucent like burnt rubber rather than opaque black paint),
 *    interpolating smoothly between `t.a` (start edge) and `a` (end edge).
 */
void SkidMarks::lay(int wheel, double x, double y, double z, double a, double width, double time, bool done) {
  Trail& t = trail_[static_cast<size_t>(wheel)];
  const double dx = x - t.x, dz = z - t.z;
  const double l = std::hypot(dx, dz);
  // across the piece, half the tyre's width
  const double nx = (-dz / l) * width / 2, nz = (dx / l) * width / 2;
  if (t.tip < 0) {
    t.tip = next_;
    next_ = (next_ + 1) % CAPACITY;
    used_ = std::min(CAPACITY, used_ + 1);
  }
  const int q = t.tip;
  std::vector<float>& p = pos_->f32;
  const size_t v = static_cast<size_t>(q) * 4;
  const auto put = [&p](size_t k, double px, double py, double pz) {
    p[k * 3] = static_cast<float>(px);
    p[k * 3 + 1] = static_cast<float>(py + LIFT);
    p[k * 3 + 2] = static_cast<float>(pz);
  };
  put(v, t.x - nx, t.y, t.z - nz);
  put(v + 1, t.x + nx, t.y, t.z + nz);
  put(v + 2, x - nx, y, z - nz);
  put(v + 3, x + nx, y, z + nz);
  // (the alpha: a little under the slide's strength – rubber, not paint)
  const auto dark = [](double s) { return static_cast<float>(0.25 + 0.6 * std::clamp(s, 0.0, 1.0)); };
  alpha_[v] = alpha_[v + 1] = dark(t.a);
  alpha_[v + 2] = alpha_[v + 3] = dark(a);
  born_[static_cast<size_t>(q)] = time;
  std::vector<float>& c = col_->f32;
  for (size_t k = v; k < v + 4; k++) {
    c[k * 4] = c[k * 4 + 1] = c[k * 4 + 2] = 1;
    c[k * 4 + 3] = alpha_[k];
  }
  // (the renderer sends the whole of an attribute that changed: 270 kB at most, only while a tyre slides)
  pos_->needsUpdate();
  col_->needsUpdate();
  if (done) t = Trail{true, x, y, z, a};
  mesh->geometry->setDrawRange(0, used_ * 6);
  mesh->visible = true;
}

/**
 * Age all `used_` quads against `time`: holds initial vertex alpha for `hold`
 * seconds, then decays linearly over `fade` seconds. Marks `col_` dirty only if
 * at least one alpha value changed, and calls `clear()` once zero quads remain alive.
 */
void SkidMarks::refade(double time) {
  fadedAt_ = time;
  std::vector<float>& c = col_->f32;
  bool changed = false;
  int alive = 0;
  for (int q = 0; q < used_; q++) {
    const double age = time - born_[static_cast<size_t>(q)];
    if (age < hold) {
      alive++;
      continue;
    }
    const float k = static_cast<float>(std::clamp(1 - (age - hold) / fade, 0.0, 1.0));
    if (k > 0) alive++;
    const size_t v = static_cast<size_t>(q) * 4;
    for (size_t j = v; j < v + 4; j++) {
      const float aNow = alpha_[j] * k;
      if (c[j * 4 + 3] != aNow) {
        c[j * 4 + 3] = aNow;
        changed = true;
      }
    }
  }
  if (changed) col_->needsUpdate();
  // (all faded: nothing to draw until the next slide)
  if (alive == 0) clear();
}

/** Clear all segments, reset ring pointers and trail continuity, and hide the mesh. */
void SkidMarks::clear() {
  used_ = 0;
  next_ = 0;
  std::fill(born_.begin(), born_.end(), -1e9);
  for (Trail& t : trail_) t.on = false;
  mesh->geometry->setDrawRange(0, 0);
  mesh->visible = false;
}

/** Count quads whose start or end edge still has non-zero alpha (checking vertex 0 and vertex 2 alpha). */
int SkidMarks::count() const {
  int n = 0;
  for (int q = 0; q < used_; q++)
    if (col_->f32[static_cast<size_t>(q) * 16 + 3] > 0 || col_->f32[static_cast<size_t>(q) * 16 + 11] > 0) n++;
  return n;
}

}  // namespace fs
