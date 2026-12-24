// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic PBR Surface Wetness, Procedural Micro-Relief Normal Patch, and
 * Real-Time Post-FX Controller (`pe_engine`) for shared reuse across DriveSim,
 * tactical shooters, and open-world apps (Native GLES 3.00 + WebGL 2).
 *
 * Features:
 * - `SurfaceWetnessSystem`: tracks outdoor surface materials and smoothly
 *   modulates porous concrete/asphalt darkening, specular reflectance, and
 *   specular shininess from `DynamicWeather::rainIntensity()` (wetting fast
 *   during rain/storm and drying gradually after precipitation ends).
 * - `createMicroReliefNormalPatch()`: reusable WebGL 2 / GLES 3.00 `ShaderPatch`
 *   adding derivative-based (`dFdx`/`dFdy`) procedural concrete/asphalt surface
 *   micro-relief and dynamic rain-wetness puddle sheen without extra textures.
 * - `PostFxController`: drives `Renderer::lighting` (`LightingGiPipeline`
 *   GTAO + SSGI + HDR bloom + FXAA) and ACES exposure with smooth combat/weather
 *   suppression, concussion, and lightning-flash modulation.
 */
#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"
#include "engine/renderer.h"
#include "engine/shaders.h"

namespace fs::env {

struct WetnessUniforms {
  UniformPtr wetness;
  UniformPtr relief_strength;
  UniformPtr time_s;
};

/**
 * Creates a reusable GLES 3.00 / WebGL 2 `ShaderPatch` that injects procedural
 * concrete/asphalt micro-bump normal perturbation and wet-surface puddle sheen
 * into `MeshPhongMaterial` / `MeshLambertMaterial` shaders.
 */
[[nodiscard]] ShaderPatchPtr createMicroReliefNormalPatch(
    WetnessUniforms* out_uniforms = nullptr,
    const std::string& cache_key = "pe_micro_relief_wet_v1");

struct WettableMaterialEntry {
  MaterialPtr material;
  Color base_color{1, 1, 1};
  Color base_specular{0.07, 0.07, 0.07};
  double base_shininess = 30.0;
  double porosity = 0.85;       // [0..1] higher = darker when wet (concrete/asphalt)
  double max_shininess = 145.0; // peak wet specular tightness
};

class SurfaceWetnessSystem {
 public:
  /** Registers a material to respond dynamically to weather wetness (safe no-op if null). */
  void registerMaterial(const MaterialPtr& material,
                        double porosity = 0.85,
                        double max_shininess = 145.0,
                        bool attach_micro_relief_patch = false);

  /** Traverses `root` and registers all non-transparent Phong/Lambert world surfaces. */
  std::size_t registerSceneSurfaces(const ObjectPtr& root,
                                    double porosity = 0.80,
                                    bool attach_micro_relief_patch = false);

  void clear();

  /**
   * Advances wetness accumulation/drying from `rain_intensity` [0..1] and updates
   * all tracked materials and shared micro-relief shader uniforms.
   */
  void update(double dt_s, double rain_intensity);

  /** Immediately sets current wetness [0..1] and applies it to all tracked materials. */
  void setWetnessImmediate(double wetness);

  [[nodiscard]] double wetness() const noexcept { return wetness_; }
  [[nodiscard]] double elapsedTimeSec() const noexcept { return elapsed_s_; }
  [[nodiscard]] std::size_t trackedMaterialCount() const noexcept { return entries_.size(); }

 private:
  double wetness_ = 0.0;
  double elapsed_s_ = 0.0;
  ShaderPatchPtr shared_patch_;
  WetnessUniforms uniforms_{};
  std::vector<WettableMaterialEntry> entries_;

  void applyToMaterials();
};

enum class PostFxPreset : int {
  Classic = 0,  // Stock direct render (zero offscreen passes, bit-identical)
  High = 1,     // Half-res GTAO + SSGI + sun contact shadows + HDR bloom
  Ultra = 2,    // Full GTAO + SSGI + HDR bloom + FXAA composite
};

struct PostFxFrameParams {
  double dt_s = 1.0 / 60.0;
  double base_exposure = 0.85;
  double suppression_alpha = 0.0;   // [0..1] darkens periphery / boosts contrast slightly
  double concussion_alpha = 0.0;    // [0..1] boosts HDR bloom halo on blast shock
  double lightning_flash = 0.0;     // [0..1] brief exposure spike during storm lightning
  double rain_wetness = 0.0;        // [0..1] slightly lifts bloom on wet specular glints
  bool nvg_active = false;
};

class PostFxController {
 public:
  void setPreset(PostFxPreset preset) noexcept { preset_ = preset; }
  void cyclePreset() noexcept;

  [[nodiscard]] PostFxPreset preset() const noexcept { return preset_; }
  [[nodiscard]] const char* presetName() const noexcept;
  [[nodiscard]] bool giPipelineEnabled() const noexcept { return preset_ != PostFxPreset::Classic; }

  /** Updates smoothed combat/weather FX channels and writes them into `renderer.lighting` & exposure. */
  void applyToRenderer(Renderer& renderer, const PostFxFrameParams& params) noexcept;

  [[nodiscard]] double effectiveExposure() const noexcept { return effective_exposure_; }
  [[nodiscard]] double effectiveBloom() const noexcept { return effective_bloom_; }
  [[nodiscard]] double effectiveAo() const noexcept { return effective_ao_; }

 private:
  PostFxPreset preset_ = PostFxPreset::Classic;
  double smooth_concussion_ = 0.0;
  double smooth_suppression_ = 0.0;
  double effective_exposure_ = 0.85;
  double effective_bloom_ = 0.26;
  double effective_ao_ = 1.0;
};

}  // namespace fs::env
