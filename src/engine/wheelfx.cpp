// SPDX-License-Identifier: AGPL-3.0-only
// 2.6.0 (lane c): tyre smoke, dust and road spray – see wheelfx.h
#include "engine/wheelfx.h"

#include <algorithm>
#include <cmath>

#include "engine/renderer.h"

/**
 * @file wheelfx.cpp
 * Implementation of `WheelFx` (point-sprite shaders, emission rate laws,
 * deterministic mulberry32 spawning, kinematic drag/gravity, and active-prefix
 * GPU buffer compaction).
 */
namespace fs {

namespace {

/**
 * Perspective point-sprite vertex shader for wheel smoke, dust, and road spray.
 * Scales world diameter `aSize` into pixels via `projectionMatrix[1][1] * 0.5 * uViewH
 * / max(-mvPosition.z, 0.1)`, clamped to `160 px` (larger than `WaterSpray`'s 96 px
 * cap so billowing tyre smoke and dust clouds stay volumetrically soft up close).
 */
const char* const FX_VERT = R"GLSL(
attribute float aSize;
attribute vec4 aTint;
uniform float uViewH;
varying vec4 vTint;
#include <fog_pars_vertex>
void main() {
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  gl_PointSize = clamp(aSize * projectionMatrix[1][1] * 0.5 * uViewH / max(-mvPosition.z, 0.1), 0.0, 160.0);
  vTint = aTint;
  #include <fog_vertex>
})GLSL";

/**
 * Soft-cloud fragment shader for wheel plumes.
 * Discards outside the unit disc (`r = dot(d, d) > 1`), applies quartic radial
 * falloff `(1 - r)^2` for smooth billowing puff edges without a sprite texture,
 * tints RGB by ambient `uLight`, and applies tone mapping, sRGB encoding, and fog.
 */
const char* const FX_FRAG = R"GLSL(
uniform float uLight;
varying vec4 vTint;
#include <fog_pars_fragment>
void main() {
  vec2 d = gl_PointCoord * 2.0 - 1.0;
  float r = dot(d, d);
  if (r > 1.0 || vTint.a <= 0.0) discard;
  gl_FragColor = vec4(vTint.rgb * uLight, vTint.a * (1.0 - r) * (1.0 - r));
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <fog_fragment>
})GLSL";

/** the colours: burnt rubber's pale smoke, dry earth, water mist */
constexpr double TINT[3][3] = {{0.86, 0.86, 0.88}, {0.66, 0.56, 0.42}, {0.82, 0.87, 0.92}};
/** how thick a puff is at its thickest */
constexpr double THICK[3] = {0.34, 0.3, 0.2};

}  // namespace

/**
 * Allocate dynamic GPU buffers (`position`, `aSize`, `aTint`) and configure the
 * transparent, depth-test-only (`depthWrite = false`), fogged `Points` mesh at
 * `renderOrder = 3` (drawn after `SkidMarks` and `WaterSpray` at order `2`, before
 * vehicle glass at `5` and rain at `10`). An `onBeforeRender` callback keeps
 * `uViewH` aligned with the active render-target height on every pass.
 */
WheelFx::WheelFx(int capacityIn) : capacity(capacityIn) {
  pool_.resize(static_cast<size_t>(capacity));
  pos_ = attr(std::vector<float>(static_cast<size_t>(capacity) * 3, 0.0f), 3);
  size_ = attr(std::vector<float>(static_cast<size_t>(capacity), 0.0f), 1);
  tint_ = attr(std::vector<float>(static_cast<size_t>(capacity) * 4, 0.0f), 4);
  pos_->setDynamic();
  size_->setDynamic();
  tint_->setDynamic();
  geo_ = make<BufferGeometry>();
  geo_->setAttribute("position", pos_);
  geo_->setAttribute("aSize", size_);
  geo_->setAttribute("aTint", tint_);
  geo_->setDrawRange(0, 0);
  mat_ = shaderMaterial(FX_VERT, FX_FRAG, {{"uViewH", uViewH_}, {"uLight", uLight_}}, {.transparent = true, .depthWrite = false, .fog = true});
  points = make<Points>(geo_, mat_);
  points->name = "wheel effects";
  points->frustumCulled = false;
  points->renderOrder = 3;
  points->visible = false;
  UniformPtr viewH = uViewH_;
  points->onBeforeRender = [viewH](Renderer& renderer, Scene&, Camera&) { viewH->value = static_cast<double>(renderer.bufferHeight()); };
}

/** Advance private mulberry32 PRNG and return a deterministic value in `[0, 1)`. */
double WheelFx::draw() {
  // (mulberry32)
  seed_ += 0x6D2B79F5u;
  uint32_t t = seed_;
  t = (t ^ (t >> 15)) * (t | 1u);
  t ^= t + (t ^ (t >> 7)) * (t | 61u);
  return static_cast<double>((t ^ (t >> 14)) >> 8) / 16777216.0;
}

double WheelFx::smokeRate(double slide, double wet) {
  if (slide < 0.45 || wet > 0.6) return 0;
  return (slide - 0.45) / 0.55 * 46 * (1 - wet / 0.6);
}

double WheelFx::dustRate(double speed, double slip, double wet, double snow) {
  const double v = std::abs(speed);
  if (wet > 0.2 || snow > 0.08) return 0;
  const double roll = v > 3 ? std::min(1.0, (v - 3) / 14) : 0;
  const double dig = std::min(1.0, std::abs(slip) * 3);
  if (roll <= 0 && dig < 0.15) return 0;
  return (roll * 16 + dig * 26) * (1 - wet / 0.2);
}

double WheelFx::sprayRate(double speed, double wet) {
  const double v = std::abs(speed);
  if (wet < 0.25 || v < 8) return 0;
  return std::min(1.0, (v - 8) / 18) * std::min(1.0, (wet - 0.25) / 0.5) * 34;
}

void WheelFx::emit(const Particle& p) {
  Particle* slot;
  if (live_ < capacity) slot = &pool_[static_cast<size_t>(live_++)];
  else {
    slot = &pool_[static_cast<size_t>(next_)];
    next_ = (next_ + 1) % capacity;
  }
  *slot = p;
}

/**
 * Step wheel particle emission, advection, active-prefix compaction, and partial
 * GPU buffer uploads for one frame (`h = clamp(dt, 0, 0.1) s`).
 *
 * Emission kinematics (vehicle forward direction is `(-sin yaw, -cos yaw)`):
 *  - Each puff inherits a kind-specific fraction `keep` of vehicle velocity
 *    (`0.45` road spray, `0.20` dust, `0.12` tyre smoke) plus lateral turbulence `side`.
 *  - `kind = 0` (smoke): buoyant upward drift (`vy 0.5..1.4`), long life (`1.3..2.4 s`),
 *    expands from `0.3..0.45 m` to `1.7..2.9 m`, slows gently in air (`drag = exp(-2.2*h)`,
 *    vertical damping `exp(-0.9*h)`).
 *  - `kind = 1` (dust): speed-scaled rise and widest expansion (`size1` up to `4.9 m`
 *    at 40 m/s), lingers (`1.5..2.9 s`) with the same air suspension as smoke.
 *  - `kind = 2` (spray mist): short-lived (`0.5..1.0 s`), finer puffs (`0.2..0.9+ m`),
 *    lighter drag (`exp(-1.6*h)`) and downward settling gravity (`-4.5 m/s^2`).
 *
 * Alpha envelope: fast fade-in `min(1, t * 6)` multiplied by linear fade-out `(1 - t)`.
 * Fast-path: returns immediately without touching GPU buffers when `live_ == 0`.
 */
void WheelFx::update(double dt, const Input* in) {
  const double h = std::isfinite(dt) && dt > 0 ? std::min(dt, 0.1) : 0;
  if (in && h > 0) {
    const double sy = std::sin(in->yaw), cy = std::cos(in->yaw);
    const double v = in->speed;
    const double sp = std::min(std::abs(v), 40.0);
    for (size_t i = 0; i < 4; i++) {
      const Wheel& w = in->wheels[i];
      const double slipSpeed = std::isfinite(w.slipSpeed) ? std::max(0.0, w.slipSpeed) : 0.0;
      // High wheel slip speed (standing burnouts / donuts) produces extra thick, billowing plumes.
      const double slipBoost = std::min(1.0, std::max(0.0, (slipSpeed - 1.5) / 10.5));
      const double rate[3] = {
          w.contact && w.hard && w.water <= 0.01 ? smokeRate(w.slide, in->wet) * (1.0 + 0.95 * slipBoost) : 0,
          w.contact && !w.hard && w.water <= 0.01 ? dustRate(v, w.slip, in->wet, in->snow) : 0,
          w.contact && w.hard && w.water <= 0.01 ? sprayRate(v, in->wet) : 0,
      };
      for (int k = 0; k < 3; k++) {
        double& carry = carry_[i][static_cast<size_t>(k)];
        if (rate[k] <= 0) {
          carry = 0;
          continue;
        }
        carry += rate[k] * h;
        while (carry >= 1) {
          carry -= 1;
          Particle p;
          p.kind = k;
          p.age = 0;
          p.x = w.x + (draw() - 0.5) * 0.3;
          p.z = w.z + (draw() - 0.5) * 0.3;
          p.y = w.y + 0.05 + draw() * 0.1;
          // (forward is (−sin yaw, −cos yaw): the cloud keeps a little of the vehicle's way and is thrown backwards)
          const double keep = k == 2 ? 0.45 : k == 1 ? 0.2 : 0.12;
          const double side = (draw() - 0.5) * (k == 2 ? 1.6 : 0.9);
          // Standing burnouts/donuts: spinning tyres throw smoke rearward even when v ~ 0.
          const double jet = k == 0 ? 0.20 * slipBoost * std::min(slipSpeed, 22.0) : 0.0;
          p.vx = -sy * v * keep + cy * side + sy * jet;
          p.vz = -cy * v * keep - sy * side + cy * jet;
          if (k == 0) {
            p.vy = 0.5 + draw() * 0.9 + 0.45 * slipBoost;
            p.life = 1.3 + draw() * 1.1 + 0.5 * slipBoost;
            p.size0 = 0.3 + draw() * 0.15 + 0.15 * slipBoost;
            p.size1 = 1.7 + draw() * 1.2 + 1.6 * slipBoost;
            p.alpha = (THICK[0] + 0.20 * slipBoost) * std::min(1.0, 0.5 + w.slide * 0.6 + 0.38 * slipBoost);
          } else if (k == 1) {
            p.vy = 0.3 + draw() * 0.7 + sp * 0.02;
            p.life = 1.5 + draw() * 1.4;
            p.size0 = 0.35 + draw() * 0.2;
            p.size1 = 1.9 + sp * 0.05 + draw();
            p.alpha = THICK[1] * std::min(1.0, 0.45 + sp / 30);
          } else {
            p.vy = 0.6 + draw() * 0.8 + sp * 0.03;
            p.life = 0.5 + draw() * 0.5;
            p.size0 = 0.2 + draw() * 0.1;
            p.size1 = 0.9 + sp * 0.03;
            p.alpha = THICK[2] * std::min(1.0, 0.4 + in->wet * 0.6);
          }
          emit(p);
        }
      }
    }
  } else if (!in)
    for (auto& c : carry_) c = {0, 0, 0};
  if (live_ == 0) {
    if (points->visible) {
      geo_->setDrawRange(0, 0);
      points->visible = false;
    }
    return;
  }
  int n = 0;
  for (int i = 0; i < live_; i++) {
    Particle& p = pool_[static_cast<size_t>(i)];
    p.age += h;
    if (p.age >= p.life) continue;
    // (smoke and dust hang in the air and slow down; mist falls back)
    const double drag = std::exp(-h * (p.kind == 2 ? 1.6 : 2.2));
    p.vx *= drag;
    p.vz *= drag;
    p.vy = p.kind == 2 ? p.vy * drag - 4.5 * h : p.vy * std::exp(-h * 0.9);
    p.x += p.vx * h;
    p.y += p.vy * h;
    p.z += p.vz * h;
    if (n != i) std::swap(pool_[static_cast<size_t>(i)], pool_[static_cast<size_t>(n)]);
    n++;
  }
  live_ = n;
  if (next_ >= n) next_ = 0;
  std::vector<float>& pos = pos_->f32;
  std::vector<float>& size = size_->f32;
  std::vector<float>& tint = tint_->f32;
  for (size_t i = 0; i < static_cast<size_t>(n); i++) {
    const Particle& p = pool_[i];
    const double t = p.age / p.life;
    pos[i * 3] = static_cast<float>(p.x);
    pos[i * 3 + 1] = static_cast<float>(p.y);
    pos[i * 3 + 2] = static_cast<float>(p.z);
    size[i] = static_cast<float>(p.size0 + (p.size1 - p.size0) * t);
    const double* c = TINT[p.kind];
    tint[i * 4] = static_cast<float>(c[0]);
    tint[i * 4 + 1] = static_cast<float>(c[1]);
    tint[i * 4 + 2] = static_cast<float>(c[2]);
    tint[i * 4 + 3] = static_cast<float>(p.alpha * std::min(1.0, t * 6) * (1 - t));
  }
  uLight_->value = std::max(0.08, std::min(1.2, light));
  geo_->setDrawRange(0, n);
  for (const AttrPtr& a : {pos_, size_, tint_}) {
    a->clearUpdateRanges();
    a->addUpdateRange(0, n * a->itemSize);
    a->needsUpdate();
  }
  points->visible = n > 0;
}

/** Reset particle pool, deterministic PRNG seed (`0x2600c`), emission carries, and hide `points`. */
void WheelFx::clear() {
  live_ = 0;
  next_ = 0;
  seed_ = 0x2600c;
  for (auto& c : carry_) c = {0, 0, 0};
  geo_->setDrawRange(0, 0);
  points->visible = false;
}

int WheelFx::count(int kind) const {
  int n = 0;
  for (int i = 0; i < live_; i++)
    if (pool_[static_cast<size_t>(i)].kind == kind) n++;
  return n;
}

}  // namespace fs
