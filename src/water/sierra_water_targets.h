// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

/**
 * @file sierra_water_targets.h
 * @brief Offscreen GPU render target and planar water reflection manager
 *        for the Sierra Water 3.0.0 pipeline.
 *
 * Ported and adapted from Sierra Water `stage.js` (`reflectedCamera`,
 * `reflection` render target) and `targets.js`.
 *
 * ### Planar Reflection Geometry & Oblique Clipping
 * - The water surface is treated as the horizontal plane `y = waterY`.
 * - The virtual mirror camera is the main camera reflected across `y = waterY`:
 *   - position: `(cam.x, 2 * waterY - cam.y, cam.z)`
 *   - up:       `(camUp.x, -camUp.y, camUp.z)`
 *   - forward:  reflected view direction across the plane normal `(0, 1, 0)`
 * - Eric Lengyel's oblique near-plane clipping construction is applied directly
 *   to the mirrored projection matrix so geometry below `y = waterY - clipMargin`
 *   (default `0.05 m`) is clipped in hardware without `gl_ClipDistance`
 *   (100% portable across OpenGL ES 3.2, desktop GL and WebGL2).
 * - The reflection sampling matrix returned by `reflectionMatrix()` maps world
 *   positions into projective texture coordinates `[0, 1]^2`:
 *     `bias * P_oblique * V_mirror`
 *   where `bias` shifts clip coordinates `[-1, 1]` to `[0, 1]`.
 */

#include <cstdint>
#include <functional>
#include <memory>

#include "engine/engine.h"
#include "engine/math.h"
#include "engine/renderer.h"

namespace fs {

/**
 * @brief Planar reflection render-target manager for horizontal water surfaces.
 *
 * Typical frame usage (when tier >= High and water is enabled):
 * ```cpp
 * reflection.update(renderer, scene, camera, waterY, sunDir);
 * if (reflection.ready()) {
 *   water.uniforms.uFsWtrReflMatrix->value = reflection.reflectionMatrix();
 *   water.uniforms.uFsWtrReflMap->value = reflection.texture();
 * }
 * ```
 */
class SierraPlanarReflection {
 public:
  /** Quality tier controlling default target resolution. */
  enum class Tier {
    Low,     // 256x160
    Medium,  // 384x240
    High,    // 512x320
    Ultra,   // 768x480
  };

  /** Callback invoked before and after rendering the reflected scene (e.g. to hide water/spray). */
  using VisibilityHook = std::function<void(bool reflectionPass)>;

  SierraPlanarReflection();
  explicit SierraPlanarReflection(int width, int height);
  ~SierraPlanarReflection();

  SierraPlanarReflection(const SierraPlanarReflection&) = delete;
  SierraPlanarReflection& operator=(const SierraPlanarReflection&) = delete;

  /** Resize the reflection render target (no-op if unchanged; disposes stale GPU FBO). */
  void resize(int w, int h);

  /** Select resolution according to graphics quality tier (`High` -> 512x320, `Ultra` -> 768x480). */
  void setTier(Tier tier);

  /** Current target resolution. */
  int width() const { return width_; }
  int height() const { return height_; }
  Tier tier() const { return tier_; }

  /** Off-screen color reflection texture (mipmapped when `generateMipmaps` is enabled). */
  TexturePtr texture() const { return target_ ? target_->texture : nullptr; }

  /** Optional depth texture attachment when `useDepthTexture` is enabled. */
  TexturePtr depthTexture() const { return target_ ? target_->depthMap : nullptr; }

  /** Underlying off-screen RenderTarget. */
  const RenderTargetPtr& target() const { return target_; }

  /**
   * @brief Projective reflection texture matrix (`bias * P_oblique * V_mirror`).
   *
   * Multiply world coordinates `vec4(worldPos, 1.0)` by this matrix and divide
   * by `w` to obtain `(u, v, depth_ndc_01)` in the reflection texture.
   */
  Matrix4 reflectionMatrix() const { return reflectionMatrix_; }

  /** Inverse of the oblique reflection view-projection (for world reconstruction from depth). */
  Matrix4 reflectionFromTextureMatrix() const { return fromTextureMatrix_; }

  /** World Y elevation of the water plane used by the most recent render. */
  double waterY() const { return lastWaterY_; }

  /** True once at least one reflection pass has been rendered successfully. */
  bool ready() const { return ready_; }

  /** Number of reflection passes actually executed (useful for QA / perf verification). */
  uint64_t renderCount() const { return renderCount_; }

  /** Frame index (from `Renderer::render` calls) when the target was last rendered. */
  uint64_t lastRenderFrame() const { return lastRenderFrame_; }

  /** Enable/disable post-render mipmap generation (default: true, LinearMipmapLinear). */
  bool generateMipmaps = true;

  /** Use half-float RGBA16F color storage with graceful GL_RGBA8 fallback (default: true). */
  bool halfFloat = true;

  /** Attach a sampleable GL_DEPTH_COMPONENT24 texture instead of a depth renderbuffer (default: true). */
  bool useDepthTexture = true;

  /** Horizontal clip plane offset below `waterY` in metres (default: 0.05 m). */
  double clipMargin = 0.05;

  /**
   * Sierra Water `stage.js` horizontal/vertical projection expansion so shore
   * geometry stays inside the mirror when wave perturbations tilt reflection rays.
   * Set to 1.0 / 1.0 to disable.
   */
  double horizontalFovExpand = 0.805;
  double verticalFovExpand = 0.72;

  /** Minimum camera movement (metres) before re-rendering; 0 forces re-render whenever direction changes. */
  double positionEpsilon = 0.015;
  /** Minimum sun direction dot-product cosine change before re-rendering (1 - dot > threshold). */
  double sunDirEpsilon = 1.0e-4;
  /** Throttle interval in seconds for moving cameras on lower tiers (0 = unthrottled). */
  double minIntervalSeconds = 0.0;
  /** Refresh interval in seconds for stationary cameras (0 = keep cached indefinitely). */
  double stationaryRefreshSeconds = 0.0;
  /** Optional far-plane cap in metres for the reflection camera (0 = inherit mainCam.far). */
  double maxFar = 0.0;
  /** Optional angular small-object culling threshold applied during the reflection pass (0 = inherit). */
  double smallCull = 0.0;

  /** Optional hook to hide/show water & spray objects during the reflection pass. */
  VisibilityHook visibilityHook;

  /** Force the next `update()` call to re-render regardless of cache state. */
  void invalidate() {
    dirty_ = true;
    ready_ = false;
  }

  /** Release GPU resources. */
  void dispose();

  /**
   * @brief Build a mirrored camera and Lengyel oblique projection for water plane `y = waterY`.
   *
   * @param mainCam    Main view camera (typically perspective).
   * @param waterY     World-space Y elevation of the water surface plane.
   * @param mirrorCam  Output mirrored virtual camera (projection + view updated).
   * @param reflMatrix Output projective UV matrix `bias * P_oblique * V_mirror`.
   * @param below      True if camera is submerged (mirrors plane orientation).
   * @return Effective near-clip plane world Y (`waterY - clipMargin`) when valid, or NaN if degenerate.
   */
  static double reflectCamera(const Camera& mainCam, double waterY, Camera& mirrorCam, Matrix4& reflMatrix, bool below = false, double maxFar = 0.0);

  /**
   * @brief Render the reflected scene into the off-screen planar reflection target.
   *
   * Tracks `(camPos, camDir, waterY, sunDir)` and skips rendering when stationary
   * unless `force` is true or `invalidate()` was called.
   *
   * @param r        Active DriveSim renderer.
   * @param s        Scene to render reflected.
   * @param mainCam  Main camera.
   * @param waterY   Water plane elevation (world Y).
   * @param sunDir   Unit vector toward the sun (invalidates reflection if direction changes).
   * @param force    If true, bypass frame cache and render immediately.
   * @param below    True if camera is submerged.
   * @return True if a reflection pass was rendered on this call, false if cached/skipped.
   */
  bool update(Renderer& r, Scene& s, const Camera& mainCam, double waterY, const Vector3& sunDir, bool force = false, bool below = false);

  /** Override/query the internal test clock (seconds) used for throttle/refresh timing. */
  void setTimeSeconds(double t) { nowSeconds_ = t; }
  double timeSeconds() const { return nowSeconds_; }

 private:
  bool shouldRender(const Vector3& camPos, const Vector3& camDir, double waterY, const Vector3& sunDir, bool force) const;

  int width_ = 512;
  int height_ = 320;
  Tier tier_ = Tier::High;
  RenderTargetPtr target_;

  Camera mirrorCam_;
  Matrix4 reflectionMatrix_;
  Matrix4 fromTextureMatrix_;

  bool ready_ = false;
  bool dirty_ = true;
  uint64_t renderCount_ = 0;
  uint64_t lastRenderFrame_ = 0;

  double lastWaterY_ = 0.0;
  double nowSeconds_ = 0.0;
  double lastRenderTime_ = -1.0e9;
  Vector3 lastCamPos_{1.0e30, 1.0e30, 1.0e30};
  Vector3 lastCamDir_{0.0, 0.0, -1.0};
  Vector3 lastSunDir_{0.0, 1.0, 0.0};
};

}  // namespace fs
