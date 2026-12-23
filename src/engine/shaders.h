// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file shaders.h
 * @brief GLSL ES 3.00 shader program synthesis, variant keying, and vertex-attribute layout.
 *
 * Synthesizes vertex and fragment shaders in the style of three.js r187
 * (`renderers/webgl/WebGLProgram.js`) targeting WebGL 2 / OpenGL ES 3.00
 * (`#version 300 es`) while keeping full visual parity with the upstream
 * three.js shader library stored in `engine/three_glsl.cpp`.
 *
 * ### Compilation Pipeline
 *
 *     Material + Object3D + BufferGeometry + Scene Lights
 *            │
 *            ▼  (Renderer::Impl::programFor in engine/renderer.cpp)
 *     ShaderParams ──► shaderKey(p) ──► Program Cache Hit? ──► Reuse GLuint
 *            │
 *            │ Cache Miss
 *            ▼
 *     buildShader(p, vs, fs)
 *       1. Select base template: custom ShaderMaterial -> ShaderPatch full source -> three::LIBS[type]
 *       2. Apply ShaderPatch::edits (Before / After / Replace / replaceText) on unexpanded hooks
 *       3. Prepend GLES 3.00 compatibility prefix, precision qualifiers, #define flags, uniforms,
 *          optional ACES Filmic tone mapping, and linearToOutputTexel() transfer function
 *       4. shaderText::resolveIncludes()  (recursive #include <chunk> expansion)
 *       5. replaceLightNums()             (inject active directional/hemi/spot/point/shadow counts)
 *       6. shaderText::unrollLoops()      (expand #pragma unroll_loop_start..end for constant indexing)
 *            │
 *            ▼  (Renderer::Impl::linkProgram in engine/renderer.cpp)
 *     glBindAttribLocation(0..8 built-ins via attributeLocations(),
 *                          9..15 custom via customAttributes(vs))
 *
 * ### Consumers Across the Codebase
 * - **Direct C++ callers**: `src/engine/renderer.cpp` (`programFor`, `depthProgram`, `linkProgram`,
 *   `useGeometry`).
 * - **Upstream `ShaderPatch` authors (`src/render/`)**: `skinmat.cpp` (GGX PBR + normal/ARM maps),
 *   `tiles_patch.cpp` (city buildings/roads/terrain with `astyle`, `auvd`, `amat`, `aKerbAo`,
 *   `aCourtyard`, `aBldgHash`), `far.cpp`, `water.cpp`, `weather.cpp`, `season.cpp`, `dirt.cpp`,
 *   `racetrack.cpp`, `offroad.cpp`, `treemodels.cpp`, `landmarks.cpp`, and pre-captured game shaders
 *   from `src/render/glsl_gen.h`.
 *
 * ### Key Invariants
 * - Built-in attribute locations `0..8` are globally fixed across every linked program so VAOs
 *   sharing standard geometry buffers never require re-binding on program switches (`instanceMatrix`
 *   occupies 4 consecutive `vec4` slots `4..7`).
 * - Custom per-shader vertex attributes occupy slots `[FIRST_CUSTOM_ATTRIBUTE, END_CUSTOM_ATTRIBUTES)`
 *   (`9..15`), fitting within the guaranteed WebGL 2 / OpenGL ES 3.00 minimum of 16 vertex attributes.
 * - `shaderKey(p)` must uniquely encode every field of `ShaderParams` that changes generated GLSL
 *   source; omitting a flag from `shaderKey` causes silent program aliasing across distinct materials.
 * - All lighting and color arithmetic executes in linear-sRGB; conversion to sRGB happens exclusively
 *   at the end of the fragment shader via `linearToOutputTexel()` when `srgbOutput` is true.
 */
#pragma once

#include <cstdint>
#include <string>

#include "engine/engine.h"

namespace fs {

/** Progressive Engine 0.2.0 real-time Global Illumination lighting tier (Classic = stock 0.1.x bit-identical). */
enum class LightingTier : uint8_t {
  Classic = 0,
  High = 1,
  Ultra = 2,
};

/** Progressive Engine 0.2.0 real-time GI, GTAO, screen-space contact shadows, and physical HDR bloom settings. */
struct LightingConfig {
  LightingTier tier = LightingTier::Classic;
  /** Shader multi-bounce sun/sky/facade irradiance + screen-space GI color bleeding strength (0..2). */
  float giStrength = 1.0f;
  /** Screen-space Ground-Truth Ambient Occlusion (GTAO) strength (0..2). */
  float aoStrength = 1.0f;
  /** Screen-space sun contact shadow strength (0..1). */
  float contactShadows = 1.0f;
  /** Physical HDR highlight & headlight bloom strength (0..1). */
  float bloomStrength = 0.26f;
  /** Soft shadow penumbra & frustum edge fade multiplier (0..2). */
  float shadowSoftness = 1.0f;

  bool enabled() const { return tier != LightingTier::Classic; }
  uint32_t variantBits() const { return static_cast<uint32_t>(tier) & 3u; }
};

/** Engine developer debug visualization modes (GLES3 / WebGL2 compatible; Off = normal rendering). */
enum class RenderDebugMode : uint8_t {
  Off = 0,
  Wireframe = 1,
  UnlitAlbedo = 2,
  Normals = 3,
  RoughnessMetal = 4,
  Depth = 5,
  Overdraw = 6,
};

/** Shader, lighting and debug-visualization flags on Renderer (all default off). */
struct RenderDebugFlags {
  RenderDebugMode mode = RenderDebugMode::Off;
  bool disableNormalMaps = false;
  bool disableFog = false;
  bool disableShadows = false;
  bool flatLighting = false;

  bool anyActive() const {
    return mode != RenderDebugMode::Off || disableNormalMaps || disableFog || disableShadows || flatLighting;
  }

  /** Compact bitmask unique to every active debug configuration (0 when all off). */
  uint32_t variantBits() const {
    if (!anyActive()) return 0u;
    uint32_t bits = static_cast<uint32_t>(mode) & 7u;
    if (disableNormalMaps) bits |= 8u;
    if (disableFog) bits |= 16u;
    if (disableShadows) bits |= 32u;
    if (flatLighting) bits |= 64u;
    return bits;
  }
};

/**
 * @brief Complete shader specialization parameters for a single draw variant.
 *
 * Mirrors the parameter bundle built by three.js `WebGLPrograms.getParameters()`.
 * Populated per-draw by `Renderer::Impl::programFor()` in `src/engine/renderer.cpp`
 * from the combination of `Material` state, `Object3D` type (`InstancedMesh`),
 * `BufferGeometry` attribute presence (`normal`, 4-component `color`), active
 * `Scene` fog/lights, and render target mode (default screen framebuffer vs.
 * off-screen `RenderTarget`).
 *
 * Every member participates in `shaderKey()` so two parameter sets map to the
 * same compiled OpenGL program if and only if they produce identical GLSL.
 */
struct ShaderParams {
  /** Base shading model selecting the three.js template in `three::LIBS` (or `Shader` for custom GLSL). */
  MaterialType type = MaterialType::Lambert;
  /** Emits `#define USE_MAP` and `#define MAP_UV uv` when `Material::map` is bound. */
  bool map = false;
  /** Emits `#define USE_ALPHAMAP` and `#define ALPHAMAP_UV uv`; its green channel scales opacity (`MeshBasic`/`Lambert`/`Phong`). */
  bool alphaMap = false;
  /** Emits `#define USE_EMISSIVEMAP` and `#define EMISSIVEMAP_UV uv` (`MeshLambert`/`Phong`). */
  bool emissiveMap = false;
  /** Emits `#define USE_COLOR` for per-vertex RGB tinting (`attribute vec3 color`). */
  bool vertexColors = false;
  /** Emits `#define USE_COLOR_ALPHA` when `color` has `itemSize == 4` (three.js `vertexAlphas`, e.g., transit shelter glass). */
  bool vertexAlphas = false;
  /** Emits `#define USE_INSTANCING` and declares `attribute mat4 instanceMatrix` (slots 4..7). */
  bool instancing = false;
  /** Emits `#define USE_INSTANCING_COLOR` in vertex and `#define USE_COLOR` in fragment (`attribute vec3 instanceColor`, slot 8). */
  bool instancingColor = false;
  /** Emits `#define USE_SKINNING` and declares `skinIndex` / `skinWeight` vertex attributes (slots 9..10). */
  bool skinning = false;
  /** Emits `#define USE_FOG` when the active `Scene` has a `Fog` and `Material::fog` is enabled. */
  bool fog = false;
  /** Emits `#define USE_SHADOWMAP` and `#define SHADOWMAP_TYPE_PCF` (further gated inside `buildShader()` by `lit && numDirLightShadows > 0`). */
  bool shadowMap = false;
  /** Emits `#define DOUBLE_SIDED` (`Material::side == Side::Double`) to flip normals on back-facing fragments via `gl_FrontFacing`. */
  bool doubleSided = false;
  /** Emits `#define FLIP_SIDED` (`Material::side == Side::Back`) to invert face orientation when rendering inside-out hulls. */
  bool flipSided = false;
  /** Emits `#define FLAT_SHADED` to compute geometric face normals from screen-space derivatives `dFdx`/`dFdy`. */
  bool flatShading = false;
  /** Emits `#define USE_ALPHATEST` when `Material::alphaTest > 0` to discard fragments below threshold. */
  bool alphaTest = false;
  /** Emits `#define OPAQUE` when `!transparent && blending == Blending::Normal`, forcing output alpha to `1.0`. */
  bool opaque = true;
  /** Emits `#define TONE_MAPPING` and injects `ACESFilmicToneMapping()` (enabled only on the screen framebuffer when `toneMapped` is true). */
  bool toneMapping = false;
  /** Selects `sRGBTransferOETF` (screen output) vs. `LinearTransferOETF` (off-screen `RenderTarget` output) in `linearToOutputTexel()`. */
  bool srgbOutput = true;
  /** Emits `#define HAS_NORMAL` when the bound `BufferGeometry` supplies a `"normal"` attribute. */
  bool vertexNormals = true;
  /** Emits `#define USE_SIZEATTENUATION` for perspective-scaled `Points` and `Sprite` draws. */
  bool sizeAttenuation = false;
  /** Active directional light count substituted into `NUM_DIR_LIGHTS` (0 for unlit materials). */
  int numDirLights = 0;
  /** Active hemisphere light count substituted into `NUM_HEMI_LIGHTS` (0 for unlit materials). */
  int numHemiLights = 0;
  /** Active spot light count substituted into `NUM_SPOT_LIGHTS` (0 for unlit materials). */
  int numSpotLights = 0;
  /** Active point light count substituted into `NUM_POINT_LIGHTS` (0 for unlit materials). */
  int numPointLights = 0;
  /** Active shadow-casting directional light count substituted into `NUM_DIR_LIGHT_SHADOWS` (0 when shadows are disabled or unlit). */
  int numDirLightShadows = 0;
  /** Non-owning pointer to the material's `ShaderPatch` (`onBeforeCompile` edits or full source override), or `nullptr`. */
  const ShaderPatch* patch = nullptr;
  /** Non-owning pointer to a `MaterialType::Shader` material supplying raw `vertexShader`, `fragmentShader`, and `defines`, or `nullptr`. */
  const Material* custom = nullptr;
  /** Debug visualization mode & shader override flags (all off by default). */
  RenderDebugFlags debug{};
  /** Progressive Engine 0.2.0 real-time lighting tier (Classic = stock 0.1.x GLSL). */
  LightingTier lightingTier = LightingTier::Classic;
};

/**
 * @brief Computes a deterministic program cache key for `ShaderParams`.
 *
 * Encodes the material type, a bitmask of all 18 boolean flags, all 5 light/shadow
 * counts, the optional `ShaderPatch::key`, and (for `MaterialType::Shader`) hashes of
 * the custom vertex/fragment source strings plus custom `#define` entries.
 *
 * Used by `Renderer::Impl::programFor()` as the lookup key in the global compiled
 * program map so materials with identical generated GLSL share a single `GLuint` program.
 *
 * @param p Complete shader specialization parameters.
 * @return Canonical cache key string unique to the resulting GLSL program variant.
 */
std::string shaderKey(const ShaderParams& p);

/**
 * @brief Synthesizes complete GLSL ES 3.00 vertex and fragment shader source strings.
 *
 * Selects the base shader template, applies any `ShaderPatch` hook edits, prepends
 * the WebGL 2 / GLES 3.00 compatibility preamble (precision qualifiers, feature `#define`s,
 * built-in uniforms/attributes, tone mapping, and output color-space transfer), then
 * runs `#include` expansion, light-count substitution, and `#pragma unroll_loop` expansion.
 *
 * @param p        Shader specialization parameters.
 * @param vertex   Output buffer receiving the complete vertex shader source for `glShaderSource`.
 * @param fragment Output buffer receiving the complete fragment shader source for `glShaderSource`.
 */
void buildShader(const ShaderParams& p, std::string& vertex, std::string& fragment);

/**
 * @brief Builds the minimal directional shadow-map depth pass shaders.
 *
 * Produces one of four compact `#version 300 es` programs indexed by
 * `(instancing, alphaTestedMap)` for `Renderer::Impl::depthProgram()`. The vertex
 * shader transforms positions directly into light clip space via
 * `lightMatrix * (modelMatrix * [instanceMatrix *] position)`; when `alphaTestedMap`
 * is true, the fragment shader samples `map` and discards fragments with
 * `alpha < alphaTest` (used for alpha-cutout foliage and road signs).
 *
 * @param instancing     True to apply per-instance `instanceMatrix` before `modelMatrix`.
 * @param alphaTestedMap True to pass `uv` and discard transparent texels against `alphaTest`.
 * @param vertex         Output buffer receiving the vertex shader source.
 * @param fragment       Output buffer receiving the fragment shader source.
 */
void buildDepthShader(bool instancing, bool alphaTestedMap, std::string& vertex, std::string& fragment, bool skinning = false);

/**
 * @brief Returns the fixed OpenGL attribute location for a built-in attribute name.
 *
 * Canonical global slot assignment shared across all programs and VAOs:
 * - `0`: `"position"` (`vec3`)
 * - `1`: `"normal"` (`vec3`)
 * - `2`: `"uv"` (`vec2`)
 * - `3`: `"color"` (`vec3` or `vec4`)
 * - `4..7`: `"instanceMatrix"` (`mat4`, occupying 4 consecutive `vec4` columns)
 * - `8`: `"instanceColor"` (`vec3`)
 *
 * Custom game attributes (e.g., `"amat"`, `"astyle"`, `"auvd"`, `"aSplat"`, `"aSize"`)
 * are not in this table and instead receive per-program slots starting at
 * `FIRST_CUSTOM_ATTRIBUTE` (9) via `customAttributes()`.
 *
 * @param name GLSL attribute identifier.
 * @return Fixed location in `[0, 8]`, or `-1` if `name` is not a built-in attribute.
 */
int attributeLocation(const std::string& name);

/**
 * @brief Returns the table of all built-in attribute `(name, location)` pairs.
 *
 * Iterated by `Renderer::Impl::linkProgram()` before `glLinkProgram()` to lock every
 * built-in attribute to its canonical slot via `glBindAttribLocation()`.
 */
const std::vector<std::pair<std::string, int>>& attributeLocations();

/** First vertex attribute location reserved for program-specific custom attributes (immediately after `instanceColor` at 8). */
inline constexpr int FIRST_CUSTOM_ATTRIBUTE = 9;
/** Exclusive upper bound of custom attribute locations, matching the guaranteed WebGL 2 / GLES 3.00 minimum of 16 vertex attributes. */
inline constexpr int END_CUSTOM_ATTRIBUTES = 16;

/**
 * @brief Extracts non-built-in vertex attribute names declared in a vertex shader.
 *
 * Scans top-level lines matching `attribute <type> <name>;` (three.js GLSL 1.00 style)
 * or `in <type> <name>;` (GLSL ES 3.00 style), skipping built-in attributes (`0..8`)
 * and deduplicating while preserving declaration order. `Renderer::Impl::linkProgram()`
 * binds the returned names sequentially to slots `9, 10, ...` (up to `15`) and hashes
 * them into `Program::attribKey` so `useGeometry()` rebuilds VAOs when custom layouts differ.
 *
 * @param vertexSource Assembled vertex shader source (after prefix and `#include` expansion).
 * @return Ordered, deduplicated list of custom attribute identifiers.
 */
std::vector<std::string> customAttributes(const std::string& vertexSource);

/**
 * @brief Low-level GLSL text preprocessing primitives used during shader assembly.
 *
 * Exposed in a dedicated sub-namespace so both `buildShader()` and unit tests can
 * invoke `#include` resolution, loop unrolling, and whole-word substitution directly.
 */
namespace shaderText {
/**
 * @brief Recursively expands `#include <chunk>` directives using `three::CHUNKS`.
 *
 * Matches leading horizontal whitespace followed by `#include` + spaces + `<name>`,
 * preserving any trailing characters on the same line (such as inline comments).
 * Unknown chunk names log a warning to `stderr` and remain verbatim in the output.
 */
std::string resolveIncludes(const std::string& source);

/**
 * @brief Unrolls `#pragma unroll_loop_start` ... `#pragma unroll_loop_end` blocks.
 *
 * Matches canonical three.js loops of the form `for ( int i = A; i < B; i ++ ) { ... }`
 * and emits `max(0, B - A)` copies of the body with `[ i ]` and `UNROLLED_LOOP_INDEX`
 * replaced by the literal integer index. Required in GLSL ES 3.00 because dynamic
 * indexing of sampler arrays (such as `directionalShadowMap[i]`) is forbidden.
 */
std::string unrollLoops(const std::string& source);

/**
 * @brief Replaces every whole-identifier occurrence of `word` with `by`.
 *
 * Only replaces matches whose immediately preceding and following characters (if any)
 * are outside `[A-Za-z0-9_]`, preventing partial substitution inside longer identifiers.
 */
std::string replaceWord(const std::string& source, const std::string& word, const std::string& by);
}  // namespace shaderText

}  // namespace fs
