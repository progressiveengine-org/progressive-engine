// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic PBR Surface Wetness, Procedural Micro-Relief Normal Patch, and
 * Real-Time Post-FX Controller (`pe_engine`).
 */
#include "engine/surface_fx.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_set>

namespace fs::env {

namespace {

constexpr double kDefaultReliefStrength = 0.35;
constexpr double kSkySpecR = 0.48;
constexpr double kSkySpecG = 0.54;
constexpr double kSkySpecB = 0.62;

constexpr double clamp01(double v) noexcept {
  if (!std::isfinite(v) || v <= 0.0) return 0.0;
  if (v >= 1.0) return 1.0;
  return v;
}

constexpr double clampRange(double v, double lo, double hi, double fallback) noexcept {
  if (!std::isfinite(v)) return fallback;
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

constexpr double sanitizeDt(double dt_s) noexcept {
  if (!std::isfinite(dt_s) || dt_s <= 0.0) return 0.0;
  if (dt_s > 0.5) return 0.5;
  return dt_s;
}

bool isWettableMaterial(const MaterialPtr& mat) noexcept {
  if (!mat) return false;
  if (mat->transparent) return false;
  return mat->type == MaterialType::Lambert || mat->type == MaterialType::Phong;
}

}  // namespace

ShaderPatchPtr createMicroReliefNormalPatch(WetnessUniforms* out_uniforms,
                                            const std::string& cache_key) {
  auto patch = std::make_shared<ShaderPatch>();
  patch->key = cache_key;

  auto u_wetness = uniform(0.0);
  auto u_relief = uniform(kDefaultReliefStrength);
  auto u_time = uniform(0.0);

  patch->uniform("uPeWetness", u_wetness)
      .uniform("uPeReliefStrength", u_relief)
      .uniform("uPeWetTime", u_time);

  if (out_uniforms != nullptr) {
    out_uniforms->wetness = u_wetness;
    out_uniforms->relief_strength = u_relief;
    out_uniforms->time_s = u_time;
  }

  // Vertex stage: pass world-space fragment position to the fragment shader.
  patch->before(ShaderPatch::Vertex, "common", "varying vec3 vPeWorldPos;");

  patch->after(ShaderPatch::Vertex,
               "worldpos_vertex",
               "{\n"
               "  vec4 peWorldPos4 = vec4( transformed, 1.0 );\n"
               "  #ifdef USE_BATCHING\n"
               "    peWorldPos4 = batchingMatrix * peWorldPos4;\n"
               "  #endif\n"
               "  #ifdef USE_INSTANCING\n"
               "    peWorldPos4 = instanceMatrix * peWorldPos4;\n"
               "  #endif\n"
               "  vPeWorldPos = ( modelMatrix * peWorldPos4 ).xyz;\n"
               "}");

  // Fragment stage: procedural concrete/asphalt micro-relief height + wet puddle sheen.
  patch->before(ShaderPatch::Fragment,
                "common",
                "uniform float uPeWetness;\n"
                "uniform float uPeReliefStrength;\n"
                "uniform float uPeWetTime;\n"
                "varying vec3 vPeWorldPos;\n"
                "float peHash21( vec2 p ) {\n"
                "  p = fract( p * vec2( 123.34, 456.21 ) );\n"
                "  p += dot( p, p + 45.32 );\n"
                "  return fract( p.x * p.y );\n"
                "}\n"
                "float peValueNoise( vec2 p ) {\n"
                "  vec2 i = floor( p );\n"
                "  vec2 f = fract( p );\n"
                "  vec2 u = f * f * ( 3.0 - 2.0 * f );\n"
                "  float a = peHash21( i );\n"
                "  float b = peHash21( i + vec2( 1.0, 0.0 ) );\n"
                "  float c = peHash21( i + vec2( 0.0, 1.0 ) );\n"
                "  float d = peHash21( i + vec2( 1.0, 1.0 ) );\n"
                "  return mix( mix( a, b, u.x ), mix( c, d, u.x ), u.y );\n"
                "}\n"
                "float peConcreteHeight( vec2 p ) {\n"
                "  float h = 0.0;\n"
                "  h += 0.55 * peValueNoise( p * 4.5 );\n"
                "  h += 0.30 * peValueNoise( p * 11.0 + vec2( 7.3, 2.1 ) );\n"
                "  h += 0.15 * peValueNoise( p * 24.0 + vec2( 1.7, 9.4 ) );\n"
                "  if ( uPeWetness > 0.05 ) {\n"
                "    vec2 cell = floor( p * 1.6 );\n"
                "    vec2 lp = fract( p * 1.6 ) - 0.5;\n"
                "    float phase = peHash21( cell ) * 6.2831853 - uPeWetTime * 4.2;\n"
                "    float r = length( lp );\n"
                "    float ripple = sin( r * 26.0 - phase ) * exp( -r * 4.5 );\n"
                "    h += ripple * 0.22 * smoothstep( 0.05, 0.55, uPeWetness );\n"
                "  }\n"
                "  return h;\n"
                "}");

  // Derivative-based micro-relief normal perturbation (flattens as surfaces wet up).
  patch->after(ShaderPatch::Fragment,
               "normal_fragment_maps",
               "{\n"
               "  float peRelief = uPeReliefStrength * ( 1.0 - 0.55 * clamp( uPeWetness, 0.0, 1.0 ) );\n"
               "  if ( peRelief > 0.001 ) {\n"
               "    float peH = peConcreteHeight( vPeWorldPos.xz );\n"
               "    float peDhx = dFdx( peH );\n"
               "    float peDhy = dFdy( peH );\n"
               "    vec3 peSurfPos = -vViewPosition;\n"
               "    vec3 peVdx = dFdx( peSurfPos );\n"
               "    vec3 peVdy = dFdy( peSurfPos );\n"
               "    vec3 peR1 = cross( peVdy, normal );\n"
               "    vec3 peR2 = cross( normal, peVdx );\n"
               "    float peDet = dot( peVdx, peR1 ) * faceDirection;\n"
               "    if ( abs( peDet ) > 1e-6 ) {\n"
               "      vec3 pePerturb = sign( peDet ) * ( peDhx * peR1 + peDhy * peR2 );\n"
               "      normal = normalize( normal - pePerturb * ( 0.45 * peRelief ) );\n"
               "    }\n"
               "  }\n"
               "}");

  // Wet-surface Fresnel sky reflection glint on upward-facing surfaces before tone mapping.
  patch->after(ShaderPatch::Fragment,
               "lights_fragment_end",
               "if ( uPeWetness > 0.02 ) {\n"
               "  vec3 peViewDir = normalize( vViewPosition );\n"
               "  float peFresnel = pow( 1.0 - clamp( dot( normal, peViewDir ), 0.0, 1.0 ), 3.5 );\n"
               "  vec3 peWorldN = normalize( ( vec4( normal, 0.0 ) * viewMatrix ).xyz );\n"
               "  float peUpFacing = smoothstep( 0.45, 0.92, peWorldN.y );\n"
               "  float peWetFactor = clamp( uPeWetness, 0.0, 1.0 ) * peUpFacing;\n"
               "  reflectedLight.indirectDiffuse += vec3( 0.48, 0.54, 0.62 ) * ( peWetFactor * ( 0.05 + 0.22 * peFresnel ) );\n"
               "}");

  return patch;
}

void SurfaceWetnessSystem::registerMaterial(const MaterialPtr& material,
                                            double porosity,
                                            double max_shininess,
                                            bool attach_micro_relief_patch) {
  if (!material) return;
  for (const WettableMaterialEntry& entry : entries_) {
    if (entry.material && entry.material->id == material->id) return;
  }

  WettableMaterialEntry entry;
  entry.material = material;
  entry.base_color = material->color;
  entry.base_specular = material->specular;
  entry.base_shininess = material->shininess;
  entry.porosity = clampRange(porosity, 0.0, 1.0, 0.85);
  entry.max_shininess = clampRange(max_shininess, 10.0, 300.0, 145.0);

  if (attach_micro_relief_patch && !material->patch && isWettableMaterial(material)) {
    if (!shared_patch_) {
      shared_patch_ = createMicroReliefNormalPatch(&uniforms_);
    }
    material->patch = shared_patch_;
    material->needsUpdate();
  }

  entries_.push_back(std::move(entry));
}

std::size_t SurfaceWetnessSystem::registerSceneSurfaces(const ObjectPtr& root,
                                                        double porosity,
                                                        bool attach_micro_relief_patch) {
  if (!root) return 0;

  std::size_t newly_registered = 0;
  auto try_register = [&](const MaterialPtr& mat) {
    if (!isWettableMaterial(mat)) return;
    for (const WettableMaterialEntry& entry : entries_) {
      if (entry.material && entry.material->id == mat->id) return;
    }
    registerMaterial(mat, porosity, 145.0, attach_micro_relief_patch);
    ++newly_registered;
  };

  root->traverse([&](Object3D& obj) {
    if (obj.type != ObjectType::Mesh) return;
    auto& mesh = static_cast<Mesh&>(obj);
    if (mesh.material) {
      try_register(mesh.material);
    }
    for (const MaterialPtr& mat : mesh.materials) {
      try_register(mat);
    }
  });

  return newly_registered;
}

void SurfaceWetnessSystem::clear() {
  entries_.clear();
  shared_patch_.reset();
  uniforms_ = WetnessUniforms{};
  wetness_ = 0.0;
  elapsed_s_ = 0.0;
}

void SurfaceWetnessSystem::update(double dt_s, double rain_intensity) {
  const double dt = sanitizeDt(dt_s);
  const double rain = clamp01(rain_intensity);
  elapsed_s_ += dt;

  if (rain > wetness_) {
    const double wet_rate = 0.28 * dt * (0.35 + rain);
    wetness_ = std::min(rain, wetness_ + wet_rate);
  } else {
    const double dry_rate = 0.06 * dt;
    wetness_ = std::max(rain, wetness_ - dry_rate);
  }

  applyToMaterials();
}

void SurfaceWetnessSystem::setWetnessImmediate(double wetness) {
  wetness_ = clamp01(wetness);
  applyToMaterials();
}

void SurfaceWetnessSystem::applyToMaterials() {
  const double wet = clamp01(wetness_);
  for (WettableMaterialEntry& entry : entries_) {
    if (!entry.material) continue;

    const double dark = 1.0 - wet * entry.porosity * 0.34;
    entry.material->color.set(entry.base_color.r * dark,
                              entry.base_color.g * dark,
                              entry.base_color.b * dark);

    entry.material->shininess =
        entry.base_shininess + (entry.max_shininess - entry.base_shininess) * wet;

    const double spec_t = wet * 0.85;
    const double inv_t = 1.0 - spec_t;
    entry.material->specular.set(entry.base_specular.r * inv_t + kSkySpecR * spec_t,
                                 entry.base_specular.g * inv_t + kSkySpecG * spec_t,
                                 entry.base_specular.b * inv_t + kSkySpecB * spec_t);
  }

  if (uniforms_.wetness) {
    uniforms_.wetness->value = wet;
  }
  if (uniforms_.time_s) {
    uniforms_.time_s->value = elapsed_s_;
  }
}

void PostFxController::cyclePreset() noexcept {
  const int next = (static_cast<int>(preset_) + 1) % 3;
  preset_ = static_cast<PostFxPreset>(next);
}

const char* PostFxController::presetName() const noexcept {
  switch (preset_) {
    case PostFxPreset::Classic:
      return "CLASSIC";
    case PostFxPreset::High:
      return "GI+BLOOM";
    case PostFxPreset::Ultra:
      return "ULTRA+FXAA";
  }
  return "CLASSIC";
}

void PostFxController::applyToRenderer(Renderer& renderer,
                                       const PostFxFrameParams& params) noexcept {
  const double dt = sanitizeDt(params.dt_s);
  const double blend = 1.0 - std::exp(-dt * 8.0);
  const double target_concussion = clamp01(params.concussion_alpha);
  const double target_suppression = clamp01(params.suppression_alpha);

  smooth_concussion_ += (target_concussion - smooth_concussion_) * blend;
  smooth_suppression_ += (target_suppression - smooth_suppression_) * blend;
  smooth_concussion_ = clamp01(smooth_concussion_);
  smooth_suppression_ = clamp01(smooth_suppression_);

  renderer.toneMapping = true;
  switch (preset_) {
    case PostFxPreset::Classic:
      renderer.lighting.tier = LightingTier::Classic;
      break;
    case PostFxPreset::High:
      renderer.lighting.tier = LightingTier::High;
      break;
    case PostFxPreset::Ultra:
      renderer.lighting.tier = LightingTier::Ultra;
      break;
  }

  const double lightning = clamp01(params.lightning_flash);
  const double rain = clamp01(params.rain_wetness);
  const double base_exposure =
      (std::isfinite(params.base_exposure) && params.base_exposure > 0.0)
          ? params.base_exposure
          : 0.85;

  effective_bloom_ =
      clampRange(0.24 + 0.14 * rain + 0.45 * smooth_concussion_ + 0.18 * lightning, 0.0, 1.0, 0.24);
  effective_ao_ = clampRange(1.0 + 0.35 * smooth_suppression_, 0.5, 1.8, 1.0);
  effective_exposure_ =
      clampRange(base_exposure + 0.35 * lightning + (params.nvg_active ? 0.25 : 0.0) -
                     0.12 * smooth_suppression_,
                 0.35,
                 1.85,
                 0.85);

  renderer.lighting.bloomStrength = static_cast<float>(effective_bloom_);
  renderer.lighting.aoStrength = static_cast<float>(effective_ao_);
  renderer.lighting.giStrength = 1.0f;
  renderer.lighting.contactShadows = 0.85f;
  renderer.toneMappingExposure = effective_exposure_;
}

}  // namespace fs::env
