// SPDX-License-Identifier: AGPL-3.0-only
#include "water/sierra_water_targets.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fs {

namespace {

constexpr double kInvalidClipY = std::numeric_limits<double>::quiet_NaN();

/** Resolution helper per quality tier. */
void tierSize(SierraPlanarReflection::Tier t, int& w, int& h) {
  switch (t) {
    case SierraPlanarReflection::Tier::Low:    w = 256; h = 160; break;
    case SierraPlanarReflection::Tier::Medium: w = 384; h = 240; break;
    case SierraPlanarReflection::Tier::High:   w = 512; h = 320; break;
    case SierraPlanarReflection::Tier::Ultra:  w = 768; h = 480; break;
  }
}

/** Camera forward direction (-Z axis in world space) from `matrixWorld` without mutating const camera. */
Vector3 cameraForward(const Camera& cam) {
  const double* e = cam.matrixWorld.elements;
  Vector3 f(-e[8], -e[9], -e[10]);
  if (f.lengthSq() > 1.0e-12) f.normalize();
  else f.set(0.0, 0.0, -1.0);
  return f;
}

}  // namespace

SierraPlanarReflection::SierraPlanarReflection() : SierraPlanarReflection(512, 320) {}

SierraPlanarReflection::SierraPlanarReflection(int width, int height)
    : width_(std::max(2, width)), height_(std::max(2, height)) {
  target_ = make<RenderTarget>(width_, height_, true);
  target_->generateMipmaps = generateMipmaps;
  target_->depthTexture = useDepthTexture;
  target_->halfFloat = halfFloat;
  if (target_->texture) {
    target_->texture->generateMipmaps = generateMipmaps;
    target_->texture->minFilter = generateMipmaps ? Filter::LinearMipmapLinear : Filter::Linear;
    target_->texture->magFilter = Filter::Linear;
    target_->texture->wrapS = Wrapping::ClampToEdge;
    target_->texture->wrapT = Wrapping::ClampToEdge;
    target_->texture->type = halfFloat ? PixelType::HalfFloat : PixelType::UnsignedByte;
  }
  reflectionMatrix_.identity();
  fromTextureMatrix_.identity();
}

SierraPlanarReflection::~SierraPlanarReflection() = default;

void SierraPlanarReflection::resize(int w, int h) {
  w = std::max(2, w);
  h = std::max(2, h);
  if (w == width_ && h == height_) return;
  width_ = w;
  height_ = h;
  if (target_) {
    target_->setSize(w, h);
  } else {
    target_ = make<RenderTarget>(w, h, true);
  }
  ready_ = false;
  dirty_ = true;
}

void SierraPlanarReflection::setTier(Tier tier) {
  tier_ = tier;
  int w = width_;
  int h = height_;
  tierSize(tier, w, h);
  resize(w, h);
}

void SierraPlanarReflection::dispose() {
  if (target_) {
    target_->dispose();
    target_.reset();
  }
  ready_ = false;
  dirty_ = true;
}

double SierraPlanarReflection::reflectCamera(const Camera& mainCam, double waterY, Camera& mirrorCam, Matrix4& reflMatrix, bool below, double maxFar) {
  // Mirror the camera position and orientation across the horizontal water plane y = waterY.
  Vector3 camPos;
  camPos.setFromMatrixPosition(mainCam.matrixWorld);
  Vector3 worldDir = cameraForward(mainCam);
  Vector3 worldUp = Vector3(0.0, 1.0, 0.0).applyQuaternion(mainCam.quaternion);

  const Vector3 planeNormal(0.0, 1.0, 0.0);
  mirrorCam.position.set(camPos.x, 2.0 * waterY - camPos.y, camPos.z);
  // Reflect world direction and up vector across horizontal plane normal (+Y).
  Vector3 reflectedDir = worldDir.clone().reflect(planeNormal);
  if (reflectedDir.lengthSq() < 1.0e-12) reflectedDir.set(0.0, 0.0, -1.0);
  Vector3 reflectedUp = worldUp.clone().reflect(planeNormal);
  if (reflectedUp.lengthSq() < 1.0e-12) reflectedUp.set(0.0, 1.0, 0.0);
  mirrorCam.up.copy(reflectedUp);
  mirrorCam.lookAt(mirrorCam.position + reflectedDir);
  mirrorCam.matrixAutoUpdate = true;
  mirrorCam.updateMatrixWorld(true);

  // Copy projection parameters (fov/aspect/near/far/zoom/view offset) and build base projection.
  mirrorCam.isPerspective = mainCam.isPerspective;
  mirrorCam.fov = mainCam.fov;
  mirrorCam.aspect = mainCam.aspect;
  mirrorCam.near = mainCam.near;
  mirrorCam.far = (maxFar > 0.0 && mainCam.isPerspective && mainCam.far > maxFar) ? maxFar : mainCam.far;
  mirrorCam.zoom = mainCam.zoom;
  mirrorCam.left = mainCam.left;
  mirrorCam.right = mainCam.right;
  mirrorCam.top = mainCam.top;
  mirrorCam.bottom = mainCam.bottom;
  mirrorCam.view = mainCam.view;
  mirrorCam.updateProjectionMatrix();

  // Sierra Water stage.js: widen horizontal/vertical projection slightly so offscreen
  // shoreline stays visible in the mirror when wave normals perturb reflection rays.
  Matrix4& P = mirrorCam.projectionMatrix;
  P.e[0] *= 0.805;
  P.e[5] *= 0.72;

  // Texture projection matrix: bias * P * V_mirror  (maps clip [-1, 1] -> UV [0, 1]).
  Matrix4 bias;
  bias.set(0.5, 0.0, 0.0, 0.5,
           0.0, 0.5, 0.0, 0.5,
           0.0, 0.0, 0.5, 0.5,
           0.0, 0.0, 0.0, 1.0);
  reflMatrix.multiplyMatrices(bias, P).multiply(mirrorCam.matrixWorldInverse);

  // Eric Lengyel's oblique near-plane clipping matrix (OpenGL NDC depth [-1, +1]).
  // Keeps the half-space above y = waterY - margin in air (or below waterY + margin if submerged).
  const double margin = 0.05;
  Vector3 n = below ? planeNormal.clone().negate() : planeNormal;
  Plane plane(n, (below ? waterY : -waterY) + margin);
  plane.applyMatrix4(mirrorCam.matrixWorldInverse);
  Vector4 clip(plane.normal.x, plane.normal.y, plane.normal.z, plane.constant);

  // Guard against degenerate plane dot product.
  const double ex0 = P.e[0];
  const double ex5 = P.e[5];
  const double ex10 = P.e[10];
  const double ex14 = P.e[14];
  if (std::fabs(ex0) < 1.0e-9 || std::fabs(ex5) < 1.0e-9 || std::fabs(ex14) < 1.0e-12) {
    mirrorCam.projectionMatrixInverse.copy(P).invert();
    return kInvalidClipY;
  }
  const auto sgn = [](double v) -> double { return v > 0.0 ? 1.0 : (v < 0.0 ? -1.0 : 0.0); };
  Vector4 q(sgn(clip.x) / ex0, sgn(clip.y) / ex5, -1.0, (1.0 + ex10) / ex14);
  const double denom = clip.dot(q);
  if (std::fabs(denom) < 1.0e-9) {
    mirrorCam.projectionMatrixInverse.copy(P).invert();
    return kInvalidClipY;
  }
  const double scale = 2.0 / denom;
  clip.multiplyScalar(scale);
  P.e[2] = clip.x;
  P.e[6] = clip.y;
  P.e[10] = clip.z + 1.0;
  P.e[14] = clip.w;
  mirrorCam.projectionMatrixInverse.copy(P).invert();

  if (!below && std::isfinite(scale) && scale > 0.0) {
    return waterY - margin;
  }
  return kInvalidClipY;
}

bool SierraPlanarReflection::shouldRender(const Vector3& camPos, const Vector3& camDir, double waterY, const Vector3& sunDir, bool force) const {
  if (force || dirty_ || !ready_ || !target_) return true;
  if (std::fabs(waterY - lastWaterY_) > 0.002) return true;
  if (camPos.distanceToSquared(lastCamPos_) > positionEpsilon * positionEpsilon) return true;
  if (camDir.dot(lastCamDir_) < 1.0 - 1.0e-6) return true;
  if (sunDir.dot(lastSunDir_) < 1.0 - sunDirEpsilon) return true;
  const double elapsed = nowSeconds_ - lastRenderTime_;
  if (stationaryRefreshSeconds > 0.0 && elapsed >= stationaryRefreshSeconds) return true;
  return false;
}

bool SierraPlanarReflection::update(Renderer& r, Scene& s, const Camera& mainCam, double waterY, const Vector3& sunDir, bool force, bool below) {
  if (!target_) {
    target_ = make<RenderTarget>(width_, height_, true);
  }
  // Keep target options synchronized with fields.
  target_->generateMipmaps = generateMipmaps;
  target_->depthTexture = useDepthTexture;
  target_->halfFloat = halfFloat;
  if (target_->texture) {
    target_->texture->generateMipmaps = generateMipmaps;
    target_->texture->minFilter = generateMipmaps ? Filter::LinearMipmapLinear : Filter::Linear;
    target_->texture->type = halfFloat ? PixelType::HalfFloat : PixelType::UnsignedByte;
  }

  // Ensure main camera matrices are current for mirroring.
  if (!mainCam.parent && mainCam.matrixWorldAutoUpdate) {
    const_cast<Camera&>(mainCam).updateMatrixWorld();
  }

  Vector3 camPos;
  camPos.setFromMatrixPosition(mainCam.matrixWorld);
  Vector3 camDir = cameraForward(mainCam);
  Vector3 unitSun = sunDir;
  if (unitSun.lengthSq() > 1.0e-12) unitSun.normalize();
  else unitSun.set(0.0, 1.0, 0.0);

  if (!shouldRender(camPos, camDir, waterY, unitSun, force)) {
    return false;
  }

  // Throttle on lower tiers when moving continuously.
  if (!force && !dirty_ && ready_ && minIntervalSeconds > 0.0) {
    if (nowSeconds_ - lastRenderTime_ < minIntervalSeconds) {
      return false;
    }
  }

  const double clipY = reflectCamera(mainCam, waterY, mirrorCam_, reflectionMatrix_, below, maxFar);

  // Save render target state, clear color, and autoClear/tone mapping settings.
  RenderTargetPtr prevTarget = r.getRenderTarget();
  const Color prevClearColor = r.getClearColor();
  const double prevClearAlpha = r.getClearAlpha();
  const bool prevAutoClear = r.autoClear;
  const bool prevToneMapping = r.toneMapping;
  const double prevExposure = r.toneMappingExposure;
  const bool prevSkipMatrix = r.skipMatrixUpdate;
  const double prevSmallCull = r.smallCull;

  // Extract scene clear / background color if configured.
  Color reflClear = prevClearColor;
  double reflAlpha = prevClearAlpha;
  if (s.background) {
    reflClear = *s.background;
    reflAlpha = 1.0;
  }

  if (visibilityHook) visibilityHook(true);

  // Ensure scene world matrices match the current frame before the mirror pass
  // (callers such as App::render run us after the main pass, when matrices are
  // already fresh; mirror/HUD paths may arrive with skipMatrixUpdate set).
  if (!r.skipMatrixUpdate && s.matrixWorldAutoUpdate) s.updateMatrixWorld();

  r.autoClear = true;
  r.setClearColor(reflClear, reflAlpha);
  // Render linear HDR/reflection without ACES OETF duplication (matches main pass target behavior).
  r.toneMapping = prevToneMapping;
  r.toneMappingExposure = prevExposure;
  r.skipMatrixUpdate = true;  // scene matrices were already updated for the main frame
  if (smallCull > 0.0) r.smallCull = std::max(prevSmallCull, smallCull);

  r.setRenderTarget(target_);
  r.render(s, mirrorCam_);

  // Restore renderer state cleanly.
  r.smallCull = prevSmallCull;
  r.skipMatrixUpdate = prevSkipMatrix;
  r.toneMapping = prevToneMapping;
  r.toneMappingExposure = prevExposure;
  r.autoClear = prevAutoClear;
  r.setClearColor(prevClearColor, prevClearAlpha);
  r.setRenderTarget(prevTarget);

  if (visibilityHook) visibilityHook(false);

  // Inverse projection-view for depth reconstruction (reconstructed from the EXPANDED oblique projection).
  Matrix4 bias;
  bias.set(0.5, 0.0, 0.0, 0.5,
           0.0, 0.5, 0.0, 0.5,
           0.0, 0.0, 0.5, 0.5,
           0.0, 0.0, 0.0, 1.0);
  fromTextureMatrix_.multiplyMatrices(bias, mirrorCam_.projectionMatrix).multiply(mirrorCam_.matrixWorldInverse).invert();

  ready_ = true;
  dirty_ = false;
  renderCount_++;
  lastRenderFrame_ = r.info.frameCalls() + 1;
  lastWaterY_ = waterY;
  lastRenderTime_ = nowSeconds_;
  lastCamPos_ = camPos;
  lastCamDir_ = camDir;
  lastSunDir_ = unitSun;
  (void)clipY;
  return true;
}

}  // namespace fs
