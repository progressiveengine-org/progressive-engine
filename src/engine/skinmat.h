// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file skinmat.h
 * On-demand PBR-like material upgrade (`fs::skinmat`) for imported Poly Haven
 * textures, glTF assets, landmarks, vehicles, and detailed procedural parts.
 *
 * Architectural role and caller integration:
 *  - Engine core renders standard scene geometry using `Lambert` and `Phong`
 *    materials (`engine/engine.h`). Callers (`engine/gltf.cpp`, `render/assetmodels.cpp`,
 *    `render/vehiclestream.cpp`, `render/landmarks.cpp`, `render/damage.cpp`,
 *    `render/offroad.cpp`, `render/tuningkit.cpp`, and `ui/editor/`) construct
 *    materials through `skinmat::make(plain, mapsFactory)`.
 *  - When detailed materials are OFF (default on mobile/phone devices, or disabled
 *    by the player), `make()` returns a plain `Lambert` material and never invokes
 *    `mapsFactory`, so secondary normal/ARM textures are neither fetched nor decoded.
 *  - When detailed materials are ON (default on desktop), the material is upgraded
 *    in place to `MaterialType::Phong` with an `fspbr*` `ShaderPatch` injecting:
 *      1. Tangent-free screen-space normal mapping (`dFdx`/`dFdy` cotangent frame
 *         `fsTangentFrame`, since imported/procedural meshes carry no vertex tangents);
 *      2. Channel-packed ARM sampling (R = ambient occlusion, G = roughness,
 *         B = metalness) multiplied by scalar factors (`fsPbr`);
 *      3. Direct Trowbridge-Reitz GGX + Smith-Schlick visibility + Kulla-Conty
 *         multi-scattering (`RE_Direct_FsSkin`, overriding Three.js `RE_Direct`);
 *      4. Analytical cubemap-free IBL indirect specular from the scene's hemisphere
 *         and directional lights (preventing metallic surfaces from turning black
 *         without an environment map — issue #10) plus subtle clearcoat grazing
 *         sheen on smooth non-metallic paint (`allowNoMap = true`).
 *  - Toggling `setDetailed()` / `setPhone()` / `forgetDetailed()` mutates every
 *    live material tracked in the internal weak-pointer registry in place so
 *    existing scene meshes switch immediately without rebuilding geometry.
 *
 * (New in 2.6: no TypeScript original.)
 */
#pragma once

#include <functional>

#include "engine/engine.h"

namespace fs::skinmat {

/**
 * Secondary PBR map bindings and scalar factors returned lazily by the
 * `maps` callback passed to `skinmat::make()`.
 */
struct Maps {
  /** Tangent-space normal map in linear data space (Poly Haven `nor_gl` or glTF normalTexture; null if none). */
  TexturePtr normal;
  /**
   * Channel-packed PBR texture: R = ambient occlusion, G = roughness, B = metalness
   * (matches both Poly Haven `arm` and glTF `metallicRoughness` / packed occlusion layout;
   * null to drive shading solely from scalar `roughness` and `metallic`).
   */
  TexturePtr arm;
  /** True if `arm`'s red channel carries valid ambient occlusion (glTF sets this when occlusionTexture shares the map). */
  bool occlusion = false;
  /**
   * True for glTF textures whose image origin has row 0 at `v = 0` (top-down UV
   * convention): sets `fsNormalScale.y = -1` to flip the tangent-space normal green channel.
   */
  bool gltf = false;
  /** Scalar roughness multiplier in [0, 1] (multiplied with `arm.g`, clamped to >= 0.045 in GLSL). */
  double roughness = 1;
  /** Scalar metalness multiplier in [0, 1] (multiplied with `arm.b`). */
  double metallic = 0;
  /**
   * Allow upgrading to the PBR shader even when `Material::map` is null (used for
   * untextured glossy car paint, chrome trim, and bare metal parts in `vehiclestream.cpp`,
   * `damage.cpp`, and `tuningkit.cpp`). Texture-dependent normal/ARM lookups are still
   * disabled automatically when `Material::map` is absent because `vMapUv` is unavailable.
   */
  bool allowNoMap = false;
};

/** `localStorage` persistence key for the player's explicit detailed-materials toggle (`"1"` / `"0"`). */
inline constexpr const char* DETAIL_KEY = "fahrsim2.editor.detail";

/** Return whether detailed PBR materials are currently active (explicit player choice, else `!phone`). */
bool detailed();
/** Return true if the player has explicitly saved a choice in `localStorage` (false = device default active). */
bool detailedChosen();
/** Inform `skinmat` whether the host is a mobile/phone device (defaults detailed materials OFF unless overridden). */
void setPhone(bool phone);
/** Persist the player's detailed-materials preference (`"1"`/`"0"`) and immediately upgrade/downgrade all live materials. */
void setDetailed(bool on);
/** Clear the saved preference in `localStorage` and revert live materials to the device default (`!phone`). */
void forgetDetailed();

/**
 * Create a material that starts as plain `Lambert(plain)` and transparently
 * upgrades to GGX PBR `Phong + ShaderPatch` whenever `detailed()` is true.
 *
 * @param plain  Base `MaterialParams` (colour, diffuse `map`, opacity, side, etc.).
 * @param maps   Lazy factory queried only while `detailed()` is true. Returning a
 *               `Maps` with no normal map, no ARM map, and matte dielectric factors
 *               (`roughness >= 0.999 && metallic <= 0.001`) leaves the material plain
 *               Lambert. Also stays plain if `plain.map == nullptr` and `!maps.allowNoMap`.
 * @return Shared `MaterialPtr` tracked weakly so runtime toggles update it in place.
 */
MaterialPtr make(const MaterialParams& plain, std::function<Maps()> maps);
/** Diagnostic/test helper: true if `m` currently carries an active `fspbr*` Phong shader patch. */
bool isDetailed(const Material& m);
/** Diagnostic/test helper: count of non-expired materials currently registered with `skinmat`. */
size_t alive();

}  // namespace fs::skinmat
