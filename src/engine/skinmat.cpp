// SPDX-License-Identifier: AGPL-3.0-only
#include "engine/skinmat.h"

#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "platform/plat.h"

/**
 * @file skinmat.cpp
 * GLSL ShaderPatch synthesis and live material registry for `fs::skinmat`.
 *
 * ShaderPatch architecture (injected into Three.js-derived `MeshPhongMaterial`
 * fragment shader from `src/engine/three_glsl.cpp`):
 *  1. `after("lights_phong_pars_fragment", PARS)`:
 *     Declares PBR uniforms (`fsNormalMap`, `fsArmMap`, `fsNormalScale`, `fsPbr`),
 *     per-fragment scratch variables, the tangent-free cotangent-frame builder
 *     `fsTangentFrame`, the Karis polynomial GGX BRDF LUT approximation
 *     `fsSkinDfg`, and `RE_Direct_FsSkin` — then redefines `#define RE_Direct`
 *     so the engine's standard `#include <lights_fragment_begin>` loop evaluates
 *     GGX + Kulla-Conty direct lighting instead of Blinn-Phong for every light.
 *  2. `after("normal_fragment_maps", NORMAL)` (when `useNormal` is true):
 *     Reconstructs view-space tangent/bitangent vectors on the fly from `dFdx` /
 *     `dFdy` of `-vViewPosition` and `vMapUv` (Christian Schuler / Three.js
 *     `getTangentFrame`), eliminating the need for precomputed vertex tangents.
 *  3. `after("lights_phong_fragment", LIGHTS_ARM|LIGHTS_PLAIN + LIGHTS)`:
 *     Samples the ARM texture (if bound), combines with `fsPbr` factors, computes
 *     dielectric/metallic `F0 = mix(0.04, albedo, metal)`, and attenuates
 *     `material.diffuseColor` by `(1 - metal)` for energy conservation.
 *  4. `after("lights_fragment_end", OCCLUSION + REFLECTION)`:
 *     Applies ambient occlusion to `indirectDiffuse` and synthesizes cubemap-free
 *     analytical IBL specular from the scene's ambient, hemisphere, and primary
 *     directional lights.
 */
namespace fs::skinmat {

namespace {

/** Weakly tracked material paired with its lazy secondary-map factory for runtime toggle updates. */
struct Made {
  std::weak_ptr<Material> material;
  std::function<Maps()> maps;
};

/**
 * Process-wide singleton state (intentionally heap-leaked via `new State()` to
 * avoid static-destruction-order hazards when global materials outlive main).
 */
struct State {
  bool read = false;
  std::optional<bool> chosen;
  bool phone = false;
  std::vector<Made> made;
};
/** Lazily initialize state and read any persisted `DETAIL_KEY` choice from `localStorage`. */
State& state() {
  static auto* s = new State();
  if (!s->read) {
    s->read = true;
    const std::optional<std::string> v = plat::localStorage().getItem(DETAIL_KEY);
    if (v && (*v == "1" || *v == "0")) s->chosen = *v == "1";
  }
  return *s;
}

/**
 * Fragment declarations and direct-lighting override injected after
 * `lights_phong_pars_fragment`:
 *  - `fsTangentFrame(eye_pos, surf_norm, uv)`:
 *    Computes screen-space derivatives `q0 = dFdx(eye_pos)`, `q1 = dFdy(eye_pos)`,
 *    `st0 = dFdx(uv)`, `st1 = dFdy(uv)`, constructs perpendicular plane vectors
 *    `q1perp = q1 x N` and `q0perp = N x q0`, projects UV gradients to get
 *    `T = q1perp * st0.x + q0perp * st1.x` and `B = q1perp * st0.y + q0perp * st1.y`,
 *    and normalizes both by the shared scale `inversesqrt(max(|T|^2, |B|^2))`.
 *    Using a shared scale preserves relative UV stretch while guarding `det == 0`
 *    (degenerate or constant UVs) against division-by-zero NaNs.
 *  - `fsSkinDfg(rough, nv)`:
 *    Brian Karis's analytical polynomial fit to the split-sum GGX environment BRDF
 *    integral `(scale, bias)`, eliminating a 2D LUT texture lookup.
 *  - `RE_Direct_FsSkin(...)`:
 *    Replaces `#define RE_Direct` with Trowbridge-Reitz GGX NDF (`a = max(r^2, 0.0025)`),
 *    Schlick-GGX visibility (`k = a * 0.5`), Schlick Fresnel, clamped peak
 *    `min(D * vis, 64.0)` to suppress sub-pixel specular fireflies, plus Kulla-Conty
 *    multi-scattering energy compensation (`fms`) and an off-angle rough-metal bounce
 *    term (`rough^2 * 0.58`) so galvanised/brushed Poly Haven metals stay bright.
 */
const char* const PARS = R"GLSL(
uniform sampler2D fsNormalMap;
uniform sampler2D fsArmMap;
uniform vec2 fsNormalScale;
uniform vec3 fsPbr;
float fsSkinRough = 1.0;
float fsSkinMetal = 0.0;
float fsSkinAo = 1.0;
vec3 fsSkinF0 = vec3( 0.04 );
vec3 fsSkinAlbedo = vec3( 1.0 );

mat3 fsTangentFrame( vec3 eye_pos, vec3 surf_norm, vec2 uv ) {
	vec3 q0 = dFdx( eye_pos.xyz );
	vec3 q1 = dFdy( eye_pos.xyz );
	vec2 st0 = dFdx( uv.st );
	vec2 st1 = dFdy( uv.st );
	vec3 N = surf_norm;
	vec3 q1perp = cross( q1, N );
	vec3 q0perp = cross( N, q0 );
	vec3 T = q1perp * st0.x + q0perp * st1.x;
	vec3 B = q1perp * st0.y + q0perp * st1.y;
	float det = max( dot( T, T ), dot( B, B ) );
	float scale = ( det == 0.0 ) ? 0.0 : inversesqrt( det );
	return mat3( T * scale, B * scale, N );
}

// Karis polynomial approximation of split-sum GGX BRDF lookup (no LUT texture needed)
vec2 fsSkinDfg( float rough, float nv ) {
	vec4 q = rough * vec4( - 1.0, - 0.0275, - 0.572, 0.022 ) + vec4( 1.0, 0.0425, 1.04, - 0.04 );
	float a004 = min( q.x * q.x, exp2( - 9.28 * nv ) ) * q.x + q.y;
	return vec2( - 1.04, 1.04 ) * a004 + q.zw;
}

// Physically based GGX direct lighting + Kulla-Conty multi-scattering for rough metals
void RE_Direct_FsSkin( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );

	vec3 h = normalize( directLight.direction + geometryViewDir );
	float dotNH = saturate( dot( geometryNormal, h ) );
	float dotNV = saturate( dot( geometryNormal, geometryViewDir ) ) + 1e-4;
	float dotVH = saturate( dot( geometryViewDir, h ) );

	float a = max( fsSkinRough * fsSkinRough, 0.0025 );
	float a2 = a * a;
	float dDen = dotNH * dotNH * ( a2 - 1.0 ) + 1.0;
	float D = a2 / ( PI * dDen * dDen );
	float k = a * 0.5;
	float vis = 0.25 / ( ( dotNL * ( 1.0 - k ) + k ) * ( dotNV * ( 1.0 - k ) + k ) );
	vec3 F = fsSkinF0 + ( vec3( 1.0 ) - fsSkinF0 ) * pow( 1.0 - dotVH, 5.0 );
	vec3 specSingle = min( D * vis, 64.0 ) * F;

	// Multi-scattering energy recovery on rough metals (prevents brushed/galvanised metals like Poly Haven shutters from collapsing in direct sunlight off-angle)
	vec2 dfg = fsSkinDfg( fsSkinRough, dotNV );
	float ems = max( 1.0 - ( dfg.x + dfg.y ), 0.0 );
	vec3 fAvg = fsSkinF0 + ( vec3( 1.0 ) - fsSkinF0 ) / 21.0;
	vec3 fms = ems * fAvg * fAvg / max( vec3( 1.0 ) - fAvg * ems, vec3( 0.001 ) );
	vec3 roughMetalBounce = fsSkinMetal * ( fms + fsSkinF0 * ( fsSkinRough * fsSkinRough * 0.58 ) );

	reflectedLight.directSpecular += irradiance * ( specSingle + BRDF_Lambert( roughMetalBounce ) );
}
#undef RE_Direct
#define RE_Direct RE_Direct_FsSkin
)GLSL";

/**
 * Normal perturbation snippet injected after `normal_fragment_maps` (only when
 * both `fsNormalMap` and diffuse `map`/`vMapUv` exist).
 *
 * Unpacks tangent-space normal from `[0, 1]` to `[-1, 1]`, applies `fsNormalScale`
 * (`y = -1` for top-down glTF textures, `+1` for OpenGL `nor_gl` Poly Haven maps),
 * builds the view-space TBN matrix via `fsTangentFrame(-vViewPosition, normal, vMapUv)`,
 * flips `T`/`B` by `faceDirection` on `DOUBLE_SIDED` back-faces, and replaces `normal`.
 */
const char* const NORMAL = R"GLSL(
#ifdef USE_MAP
{
	vec3 fsMapN = texture2D( fsNormalMap, vMapUv ).xyz * 2.0 - 1.0;
	fsMapN.xy *= fsNormalScale;
	mat3 fsTbn = fsTangentFrame( - vViewPosition, normal, vMapUv );
	#ifdef DOUBLE_SIDED
		fsTbn[0] *= faceDirection;
		fsTbn[1] *= faceDirection;
	#endif
	normal = normalize( fsTbn * fsMapN );
}
#endif
)GLSL";

/**
 * ARM texture sampling prefix vs constant-white fallback, paired with `LIGHTS`
 * and injected right after `lights_phong_fragment` (before `lights_fragment_begin`
 * executes the direct/indirect light loops).
 *
 * `fsPbr` packs `(roughnessFactor, metallicFactor, useOcclusionFlag)`:
 *  - `fsSkinRough` is clamped to `[0.045, 1.0]` so `a = r^2 >= 0.002025` never
 *    collapses the GGX normal distribution to a singular spike.
 *  - `fsSkinF0 = mix(vec3(0.04), albedo, metal)` sets standard dielectric 4%
 *    normal-incidence reflectance vs metallic tinted reflectance.
 *  - `material.specularShininess = clamp(2 / alpha^2 - 2, 1, 4096)` keeps the
 *    legacy Phong struct field consistent if any downstream chunk inspects it.
 *  - `material.diffuseColor = albedo * (1 - metal)` enforces metallic energy conservation.
 */
const char* const LIGHTS_ARM = R"GLSL(
#ifdef USE_MAP
	vec3 fsArm = texture2D( fsArmMap, vMapUv ).rgb;
#else
	vec3 fsArm = vec3( 1.0 );
#endif
)GLSL";
const char* const LIGHTS_PLAIN = R"GLSL(
	vec3 fsArm = vec3( 1.0 );
)GLSL";
const char* const LIGHTS = R"GLSL(
	fsSkinRough = clamp( fsArm.g * fsPbr.x, 0.045, 1.0 );
	fsSkinMetal = clamp( fsArm.b * fsPbr.y, 0.0, 1.0 );
	fsSkinAo = mix( 1.0, fsArm.r, fsPbr.z );
	fsSkinAlbedo = diffuseColor.rgb;
	fsSkinF0 = mix( vec3( 0.04 ), fsSkinAlbedo, fsSkinMetal );
	float fsAlpha = fsSkinRough * fsSkinRough;
	material.specularShininess = clamp( 2.0 / ( fsAlpha * fsAlpha ) - 2.0, 1.0, 4096.0 );
	material.specularColor = fsSkinF0;
	material.specularStrength = 1.0;
	material.diffuseColor = fsSkinAlbedo * ( 1.0 - fsSkinMetal );
)GLSL";

/**
 * Ambient occlusion modulation injected at the start of `lights_fragment_end`:
 * darkens hemisphere/ambient `indirectDiffuse` by the red ARM channel (`fsSkinAo`),
 * leaving direct sunlight unaffected.
 */
const char* const OCCLUSION = R"GLSL(
	reflectedLight.indirectDiffuse *= fsSkinAo;
)GLSL";

/**
 * Analytical environment / IBL reflection for metallic and glossy imported surfaces (fixes issue #10 and
 * the 2.6.4 dark-metal regression on Poly Haven shutters & metallic assets without needing a cubemap):
 * samples the scene's hemisphere sky/ground gradient along R = reflect(-V, N) with urban ground bounce,
 * softens downward slat darkening, adds subtle sky-sun dome reflection, and applies Karis split-sum +
 * Kulla-Conty multi-scattering energy conservation.
 */
const char* const REFLECTION = R"GLSL(
#if defined( RE_IndirectDiffuse )
{
	float fsRawNV = dot( geometryNormal, geometryViewDir );
	float fsNV = abs( fsRawNV );
	float fsFacing = smoothstep( 0.0, 0.12, fsRawNV );
	vec3 fsR = reflect( - geometryViewDir, geometryNormal );
	vec2 fsDfg = fsSkinDfg( fsSkinRough, fsNV );
	float fsEms = max( 1.0 - ( fsDfg.x + fsDfg.y ), 0.0 );
	vec3 fsFAvg = fsSkinF0 + ( vec3( 1.0 ) - fsSkinF0 ) / 21.0;
	vec3 fsFms = fsEms * fsFAvg * fsFAvg / max( vec3( 1.0 ) - fsFAvg * fsEms, vec3( 0.001 ) );

	vec3 fsEnv = ambientLightColor;
	#if NUM_HEMI_LIGHTS > 0
	{
		vec3 skyC = hemisphereLights[ 0 ].skyColor;
		// Urban ground/facade bounce so downward-tilted metal slats do not collapse into dark mud
		vec3 gndC = max( hemisphereLights[ 0 ].groundColor, skyC * 0.45 );
		float rUp = dot( fsR, hemisphereLights[ 0 ].direction ) * 0.5 + 0.5;
		// Crisp horizon contrast on smooth chrome and glossy automotive clearcoat
		float horzLo = mix( 0.36, 0.12, fsSkinRough );
		float horzHi = mix( 0.62, 0.85, fsSkinRough );
		vec3 sharpHemi = mix( gndC, skyC, smoothstep( horzLo, horzHi, rUp ) );
		vec3 roughHemi = mix( gndC, skyC, 0.56 );
		fsEnv += mix( sharpHemi, roughHemi, fsSkinRough * fsSkinRough );
	}
	#endif
	#if NUM_DIR_LIGHTS > 0
	{
		// Soft sky-dome sun glow reflected along R (metals + glossy automotive clearcoat)
		float rSun = saturate( dot( fsR, directionalLights[ 0 ].direction ) );
		float sunExp = mix( 26.0, 2.5, fsSkinRough );
		float sunWeight = mix( 0.24, 0.12, fsSkinRough );
		float clearcoatSun = ( 1.0 - fsSkinMetal ) * smoothstep( 0.38, 0.08, fsSkinRough ) * 0.65;
		fsEnv += directionalLights[ 0 ].color * pow( rSun, sunExp ) * sunWeight * max( fsSkinMetal, clearcoatSun );
	}
	#endif

	// Metals keep inter-reflected light inside grooves slightly better than matte diffuse cavities
	float fsSpecAo = mix( 1.0, fsArm.r, fsPbr.z * ( 1.0 - 0.35 * fsSkinMetal ) );
	// Matte dielectrics keep zero extra env specular so plain vs detailed matte matches closely
	float fsEnvVis = mix( smoothstep( 0.85, 0.15, fsSkinRough ), 1.0, fsSkinMetal );
	vec3 fsBrdf = fsSkinF0 * fsDfg.x + vec3( fsDfg.y ) + fsFms;
	// Subtle clearcoat grazing sheen on smooth painted bodywork (roughness < 0.35), faded to 0 on back-facing normals
	float fsClearcoat = ( 1.0 - fsSkinMetal ) * smoothstep( 0.35, 0.08, fsSkinRough ) * ( 0.04 + 0.22 * pow( 1.0 - fsNV, 4.0 ) ) * fsFacing;
	fsBrdf += vec3( fsClearcoat );
	reflectedLight.indirectSpecular += ( fsEnv * RECIPROCAL_PI ) * fsBrdf * fsSpecAo * fsEnvVis * mix( fsFacing, 1.0, fsSkinMetal );
}
#endif
)GLSL";

/**
 * Revert a `skinmat`-managed material back to plain `MaterialType::Lambert` by
 * detaching its `fspbr*` `ShaderPatch` and flagging a GPU program rebind.
 * Leaves non-`skinmat` Phong materials untouched (checked via `"fspbr"` key prefix).
 */
void plain(Material& m) {
  if (m.type != MaterialType::Phong || !m.patch || m.patch->key.rfind("fspbr", 0) != 0) return;
  m.type = MaterialType::Lambert;
  m.patch = nullptr;
  m.needsUpdate();
}

/**
 * Upgrade `m` in place from `Lambert` to `Phong` with the minimal `fspbr*`
 * `ShaderPatch` variant needed by `maps`.
 *
 * Key / variant strategy:
 *  - `patch->key` is one of `"fspbr"`, `"fspbrn"`, `"fspbra"`, `"fspbrna"`
 *    (at most 4 GLSL programs across all imported assets and vehicles).
 *  - `useNormal` and `useArm` both require `m.map` to be bound because `vMapUv`
 *    is only emitted by the base Three.js vertex/fragment shader under `USE_MAP`.
 *  - `fsNormalScale = (1, maps.gltf ? -1 : 1)` reconciles OpenGL (`nor_gl`) vs
 *    glTF top-down texture row orientation.
 *  - `fsPbr = (roughness, metallic, useArm && maps.occlusion ? 1 : 0)`.
 */
void detail(Material& m, const Maps& maps) {
  if (!m.map && !maps.allowNoMap) return;
  const bool useNormal = maps.normal && m.map;
  const bool useArm = maps.arm && m.map;
  const bool factors = maps.roughness < 0.999 || maps.metallic > 0.001;
  if (!useNormal && !useArm && !factors) return;
  auto patch = std::make_shared<ShaderPatch>();
  patch->key = std::string("fspbr") + (useNormal ? "n" : "") + (useArm ? "a" : "");
  patch->after(ShaderPatch::Fragment, "lights_phong_pars_fragment", PARS);
  if (useNormal) patch->after(ShaderPatch::Fragment, "normal_fragment_maps", NORMAL);
  patch->after(ShaderPatch::Fragment, "lights_phong_fragment", std::string(useArm ? LIGHTS_ARM : LIGHTS_PLAIN) + LIGHTS);
  patch->after(ShaderPatch::Fragment, "lights_fragment_end", std::string(OCCLUSION) + REFLECTION);
  if (useNormal) patch->uniform("fsNormalMap", uniform(maps.normal));
  if (useArm) patch->uniform("fsArmMap", uniform(maps.arm));
  patch->uniform("fsNormalScale", uniform(Vector2(1, maps.gltf ? -1 : 1)));
  patch->uniform("fsPbr", uniform(Vector3(std::clamp(maps.roughness, 0.0, 1.0), std::clamp(maps.metallic, 0.0, 1.0), useArm && maps.occlusion ? 1.0 : 0.0)));
  m.type = MaterialType::Phong;
  m.specular = Color(0.04, 0.04, 0.04);
  m.shininess = 30;
  m.patch = patch;
  m.needsUpdate();
}

/**
 * Synchronize every live registered material with the current `detailed()` mode,
 * pruning expired weak references in the same pass. Called whenever `setDetailed`,
 * `setPhone`, or `forgetDetailed` flips the effective state.
 */
void follow() {
  State& s = state();
  std::erase_if(s.made, [](const Made& e) { return e.material.expired(); });
  const bool on = detailed();
  for (const Made& e : s.made) {
    const MaterialPtr m = e.material.lock();
    if (!m) continue;
    if (on && e.maps) detail(*m, e.maps());
    else plain(*m);
  }
}

}  // namespace

bool detailed() {
  const State& s = state();
  return s.chosen ? *s.chosen : !s.phone;
}

bool detailedChosen() { return state().chosen.has_value(); }

void setPhone(bool phone) {
  State& s = state();
  if (s.phone == phone) return;
  const bool was = detailed();
  s.phone = phone;
  if (detailed() != was) follow();
}

void setDetailed(bool on) {
  State& s = state();
  const bool was = detailed();
  s.chosen = on;
  plat::localStorage().setItem(DETAIL_KEY, on ? "1" : "0");
  if (on != was) follow();
}

void forgetDetailed() {
  State& s = state();
  const bool was = detailed();
  s.chosen.reset();
  plat::localStorage().removeItem(DETAIL_KEY);
  if (detailed() != was) follow();
}

MaterialPtr make(const MaterialParams& params, std::function<Maps()> maps) {
  MaterialPtr m = lambert(params);
  if (!maps) return m;
  State& s = state();
  if (s.made.size() % 64 == 63) std::erase_if(s.made, [](const Made& e) { return e.material.expired(); });
  if (detailed()) detail(*m, maps());
  s.made.push_back(Made{m, std::move(maps)});
  return m;
}

bool isDetailed(const Material& m) { return m.type == MaterialType::Phong && m.patch && m.patch->key.rfind("fspbr", 0) == 0; }

size_t alive() {
  size_t n = 0;
  for (const Made& e : state().made) n += e.material.expired() ? 0 : 1;
  return n;
}

}  // namespace fs::skinmat
