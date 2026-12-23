// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine 0.2.0 Real-Time Global Illumination & Lighting Pipeline (`fs::LightingGiPipeline`).
 *
 * Cross-platform OpenGL ES 3.00 / WebGL 2 real-time lighting companion to QuasiRay++ (`pe_gi`),
 * combining:
 *   - Linear HDR scene rendering (`RGBA16F` with automatic `RGBA8` fallback + 24-bit hardware depth)
 *   - Half-resolution Ground-Truth Ambient Occlusion (GTAO) + Screen-Space Multi-Bounce GI (SSGI)
 *   - Screen-space sun contact shadows for fine wheel/curb/trim grounding
 *   - Edge-preserving depth-aware bilateral denoising
 *   - Quarter-resolution physical HDR highlight & headlight bloom
 *   - Final composite with optional FXAA (Ultra), ACES Filmic tone mapping, and sRGB OETF
 *
 * When `renderer.lighting.enabled()` is false (`LightingTier::Classic`), `render()` executes
 * `renderer.render(scene, camera)` directly with zero extra passes and zero offscreen allocations.
 */
#pragma once

#include <memory>
#include <string>

#include "engine/engine.h"
#include "engine/renderer.h"

namespace fs {

class LightingGiPipeline {
 public:
  LightingGiPipeline() = default;
  ~LightingGiPipeline();
  LightingGiPipeline(const LightingGiPipeline&) = delete;
  LightingGiPipeline& operator=(const LightingGiPipeline&) = delete;

  /**
   * Renders `scene` from `camera` through the PE 0.2.0 HDR GI pipeline into the currently
   * active render target (`nullptr` = screen). Falls back directly to `renderer.render()`
   * when `renderer.lighting.enabled()` is false or when the renderer has no active GL context.
   *
   * `sunWorldDir` should point from the scene toward the sun (unit vector in world space).
   */
  void render(Renderer& renderer, Scene& scene, Camera& camera,
              const Vector3& sunWorldDir, const Color& sunLinearColor, double sunIntensity);

  /** Releases all GPU render targets and shader materials (safe to call repeatedly). */
  void dispose();

  /** True if offscreen HDR/GI targets are currently allocated. */
  bool allocated() const { return sceneRt_ != nullptr; }

  /** Shader source builders exposed for unit/shader verification tests. */
  static std::string giPassFragmentSource(LightingTier tier);
  static std::string blurPassFragmentSource();
  static std::string bloomPassFragmentSource(bool vertical);
  static std::string compositePassFragmentSource(bool fxaa);

 private:
  void ensureTargets(int width, int height);
  void ensureMaterials();

  int curW_ = 0;
  int curH_ = 0;
  RenderTargetPtr sceneRt_;
  RenderTargetPtr giRawRt_;
  RenderTargetPtr giBlurRt_;
  RenderTargetPtr bloomARt_;
  RenderTargetPtr bloomBRt_;

  MaterialPtr matGiHigh_;
  MaterialPtr matGiUltra_;
  MaterialPtr matBlur_;
  MaterialPtr matBloomH_;
  MaterialPtr matBloomV_;
  MaterialPtr matCompPlain_;
  MaterialPtr matCompFxaa_;

  // Shared uniforms updated per frame
  UniformPtr uSceneColor_;
  UniformPtr uSceneDepth_;
  UniformPtr uGiRaw_;
  UniformPtr uGiBlur_;
  UniformPtr uBloomA_;
  UniformPtr uBloomB_;
  UniformPtr uInvProj_;
  UniformPtr uProj_;
  UniformPtr uSunDirView_;
  UniformPtr uSunColorElev_;
  UniformPtr uHalfTexel_;
  UniformPtr uFullSize_;
  UniformPtr uFullTexel_;
  UniformPtr uBloomTexel_;
  UniformPtr uNearFar_;
  UniformPtr uGiParams_;
  UniformPtr uBloomParams_;
  UniformPtr uCompParams_;
};

}  // namespace fs
