// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file material.cpp
 * @brief Lifecycle, factories, and cloning for `Texture`, `RenderTarget`, and `Material`.
 *
 * Implements the three.js r187 texture, render-target, and material types declared in
 * `engine/engine.h`:
 * - Origin: `src/textures/{Texture,CanvasTexture,DataTexture}.js`,
 *   `src/core/RenderTarget.js`, and `src/materials/{Material,MeshBasicMaterial,
 *   MeshLambertMaterial,MeshPhongMaterial,LineBasicMaterial,SpriteMaterial,
 *   PointsMaterial,ShaderMaterial}.js`.
 *
 * ### Deferred GPU Resource Management
 *
 *     Texture / RenderTarget / Material dtor or dispose()
 *       │
 *       ├──► CPU host image cleanup (freeImage if Texture::ownsImage && image > 0)
 *       └──► fs::gpu::release(...) / fs::gpu::releasePrograms(...)   [engine/gpu.h]
 *                │
 *                ▼  (drained at frame start by Renderer::Impl in engine/renderer.cpp,
 *                    or discarded wholesale on context loss via gpu::forgetContext())
 *            glDeleteTextures / glDeleteFramebuffers / glDeleteRenderbuffers / delete MaterialPrograms
 *
 * Destructors NEVER call OpenGL functions directly because static geometry/material caches
 * and async teardowns frequently run without an active GL context.
 *
 * ### Consumers Across the Codebase
 * - **`canvasTexture()`**: `src/render/car.h` (live cockpit nav screen), `src/render/signart.cpp`,
 *   `src/game/game_scene.cpp`, `src/game/game_show.cpp`, `src/game/crashtest.cpp`,
 *   `src/game/game_placedvehs.cpp`.
 * - **`dataTexture()`**: `src/render/tiles.cpp`, `src/render/tiles_patch.cpp` (land-cover & AO),
 *   `src/render/windscreen.cpp` (raindrop state/gen), `src/render/dirt.cpp`, `src/render/damage.cpp`,
 *   `src/render/racetrack.cpp`, `src/render/offroad.cpp`, `src/render/treemodels.cpp` (billboard
 *   atlases), `src/render/landmarks.cpp`, `src/render/expvehicle.cpp`, `src/render/tuningkit.cpp`.
 * - **`RenderTarget`**: `src/engine/renderer.cpp` (directional sun shadow-map FBO),
 *   `src/render/mirrors.cpp` (wing & cabin mirrors), `src/render/mirrorzoom.cpp` (zoomed HUD mirror),
 *   `src/render/windscreen.cpp` (off-screen scene capture for refractive raindrops),
 *   `src/render/treemodels.cpp` (off-screen orthographic billboard baker).
 * - **`Material` factories (`lambert`, `basic`, `phong`, `lineBasic`, `spriteMaterial`,
 *   `pointsMaterial`, `shaderMaterial`)**: used throughout `src/render/` and `src/game/`.
 */
#include "engine/engine.h"
#include "engine/gpu.h"
#include "platform/canvas.h"

namespace fs {

// ---------------------------------------------------------------------------
// Texture
// ---------------------------------------------------------------------------

/** @brief Constructs an empty `Texture` with a monotonic unique `id` (`gpu::nextId()`). */
Texture::Texture() : id(gpu::nextId()) {}

/**
 * @brief Releases any owned host-decoded `Image` handle and defers deletion of the GL texture handle.
 *
 * If `releaseSourceAfterUpload` was set (e.g., glTF textures), `Renderer::Impl::useTexture()`
 * may already have freed `image` and zeroed `image = 0` immediately after GPU upload; the
 * `ownsImage && image > 0` guard ensures double-free never occurs.
 */
Texture::~Texture() {
  if (ownsImage && image > 0) {
    Image tmp;
    tmp.handle = image;
    freeImage(tmp);
    image = 0;
  }
  gpu::release(gpu::Kind::Texture, gpu);
}

/**
 * @brief Explicitly releases the host image handle (if owned) and GPU texture object, resetting upload state.
 *
 * Resets `gpu = 0` and `gpuVersion = 0xffffffffu` so re-binding this `Texture` later cleanly
 * allocates a fresh GL texture name and re-uploads any surviving CPU source (`data`/`canvas`).
 */
void Texture::dispose() {
  if (ownsImage && image > 0) {
    Image tmp;
    tmp.handle = image;
    freeImage(tmp);
    image = 0;
  }
  gpu::release(gpu::Kind::Texture, gpu);
  gpu = 0;
  gpuVersion = 0xffffffffu;
  gpuW = 0;
  gpuH = 0;
  gpuInternalFormat = 0;
  gpuParamsSet = false;
  gpuParamsHash = 0;
}

/**
 * @brief Wraps a 2D `Canvas` as a mipmapped, linearly filtered, top-down (`flipY = true`) `Texture`.
 *
 * Immediately calls `needsUpdate()` so the canvas pixels upload on the next render pass.
 * Leaves `srgb = false` for the caller to opt in (matching three.js `CanvasTexture`, where
 * callers explicitly set `colorSpace = THREE.SRGBColorSpace` for color art).
 */
TexturePtr canvasTexture(const Canvas& canvas) {
  auto texture = std::make_shared<Texture>();
  texture->canvas = canvas;
  if (canvas) {
    texture->width = canvas.width();
    texture->height = canvas.height();
  }
  // (Texture's defaults: mipmaps, linear filters, the first row the top of the picture)
  texture->needsUpdate();
  return texture;
}

/**
 * @brief Wraps raw tightly packed pixel bytes as an un-mipmapped, nearest-filtered data `Texture`.
 *
 * Defaults to `Filter::Nearest`, `generateMipmaps = false`, `flipY = false`, and `srgb = false`
 * (matching three.js `DataTexture` so numeric lookup tables, AO maps, raindrop grids, and splat
 * masks are read verbatim without filtering or gamma conversion). Note that `gpuVersion` starts
 * at `0xffffffffu` while `version` starts at `0`, so the initial upload still triggers on first use.
 */
TexturePtr dataTexture(std::vector<uint8_t> data, int width, int height, PixelFormat format) {
  auto texture = std::make_shared<Texture>();
  texture->data = std::make_shared<std::vector<uint8_t>>(std::move(data));
  texture->width = width;
  texture->height = height;
  texture->format = format;
  texture->magFilter = Filter::Nearest;
  texture->minFilter = Filter::Nearest;
  texture->generateMipmaps = false;
  texture->flipY = false;
  // (as in three.js the caller says `needsUpdate()` when the pixels are ready)
  return texture;
}

TexturePtr dataTextureFloat(std::vector<float> data, int width, int height, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->floatData = std::make_shared<std::vector<float>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = 1;
  t->target = TextureTarget::Tex2D;
  t->format = format;
  t->type = PixelType::Float;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

TexturePtr dataTextureHalf(std::vector<uint16_t> data, int width, int height, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->halfData = std::make_shared<std::vector<uint16_t>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = 1;
  t->target = TextureTarget::Tex2D;
  t->format = format;
  t->type = PixelType::HalfFloat;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

TexturePtr dataTexture2DArray(std::vector<uint16_t> data, int width, int height, int layers, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->halfData = std::make_shared<std::vector<uint16_t>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = std::max(1, layers);
  t->target = TextureTarget::Tex2DArray;
  t->format = format;
  t->type = PixelType::HalfFloat;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

TexturePtr dataTexture2DArrayFloat(std::vector<float> data, int width, int height, int layers, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->floatData = std::make_shared<std::vector<float>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = std::max(1, layers);
  t->target = TextureTarget::Tex2DArray;
  t->format = format;
  t->type = PixelType::Float;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

TexturePtr dataTexture3D(std::vector<uint8_t> data, int width, int height, int depth, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->data = std::make_shared<std::vector<uint8_t>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = std::max(1, depth);
  t->target = TextureTarget::Tex3D;
  t->wrapR = Wrapping::Repeat;
  t->format = format;
  t->type = PixelType::UnsignedByte;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

TexturePtr dataTexture3DHalf(std::vector<uint16_t> data, int width, int height, int depth, PixelFormat format) {
  auto t = std::make_shared<Texture>();
  t->halfData = std::make_shared<std::vector<uint16_t>>(std::move(data));
  t->width = width;
  t->height = height;
  t->depth = std::max(1, depth);
  t->target = TextureTarget::Tex3D;
  t->wrapR = Wrapping::Repeat;
  t->format = format;
  t->type = PixelType::HalfFloat;
  t->magFilter = Filter::Linear;
  t->minFilter = Filter::Linear;
  t->generateMipmaps = false;
  t->flipY = false;
  return t;
}

// ---------------------------------------------------------------------------
// RenderTarget
// ---------------------------------------------------------------------------

/**
 * @brief Creates an off-screen `RenderTarget` of size `(w, h)` with 1..4 linear, non-mipmapped color textures.
 *
 * Actual OpenGL FBO, color/depth texture, and depth renderbuffer allocation is deferred until
 * `Renderer::Impl::setupTarget()` first binds this target (allowing `RenderTarget`s to be
 * constructed before a GL context exists or resized cheaply before first render).
 */
RenderTarget::RenderTarget(int w, int h, bool depth, int colorAttachments)
    : width(w), height(h), depthBuffer(depth), colorCount(std::clamp(colorAttachments, 1, 4)) {
  textures.reserve(static_cast<size_t>(colorCount));
  for (int i = 0; i < colorCount; i++) {
    auto tex = std::make_shared<Texture>();
    tex->width = w;
    tex->height = h;
    tex->isRenderTarget = true;
    tex->minFilter = Filter::Linear;
    tex->generateMipmaps = false;
    tex->flipY = false;
    textures.push_back(std::move(tex));
  }
  texture = textures[0];
}

/** @brief Defers deletion of all associated GL framebuffer and renderbuffer handles (`texture` frees itself via `~Texture()`). */
RenderTarget::~RenderTarget() {
  gpu::release(gpu::Kind::Framebuffer, gpuFbo);
  gpu::release(gpu::Kind::Framebuffer, gpuMsFbo);
  gpu::release(gpu::Kind::Renderbuffer, gpuDepth);
  gpu::release(gpu::Kind::Renderbuffer, gpuMsColor);
}

/**
 * @brief Resizes the render target if `(w, h)` differs from its current dimensions, disposing stale GPU attachments.
 */
void RenderTarget::setSize(int w, int h) {
  if (width != w || height != h) {
    width = w;
    height = h;
    for (auto& t : textures) {
      if (t) {
        t->width = w;
        t->height = h;
      }
    }
    if (texture) {
      texture->width = w;
      texture->height = h;
    }
    if (depthMap) {
      depthMap->width = w;
      depthMap->height = h;
    }
    dispose();
  }
}

/**
 * @brief Defers deletion of all FBOs, renderbuffers, and the target color/depth textures, resetting GPU state to `0`.
 */
void RenderTarget::dispose() {
  gpu::release(gpu::Kind::Framebuffer, gpuFbo);
  gpu::release(gpu::Kind::Framebuffer, gpuMsFbo);
  gpu::release(gpu::Kind::Renderbuffer, gpuDepth);
  gpu::release(gpu::Kind::Renderbuffer, gpuMsColor);
  gpuFbo = gpuMsFbo = gpuDepth = gpuMsColor = 0;
  gpuW = gpuH = 0;
  for (auto& t : textures)
    if (t) t->dispose();
  if (texture && (textures.empty() || textures[0] != texture)) texture->dispose();
  if (depthMap) depthMap->dispose();
}

// ---------------------------------------------------------------------------
// Material
// ---------------------------------------------------------------------------

/**
 * @brief Constructs a `Material` of kind `t` initialized with three.js per-subclass defaults.
 *
 * Applies subclass-specific defaults matching three.js r187:
 * - `specular = Color(0x111111)` (sRGB hex converted to linear-sRGB for `MeshPhongMaterial`).
 * - `MaterialType::Sprite`: `transparent = true`.
 * - `MaterialType::Shader` and `MaterialType::Depth`: `fog = false` (all other types default `fog = true`).
 */
Material::Material(MaterialType t) : id(gpu::nextId()), type(t) {
  // what the classes of three.js set in their constructors
  specular.setHex(0x111111);
  switch (t) {
    case MaterialType::Sprite:
      transparent = true;
      break;
    case MaterialType::Shader:
    case MaterialType::Depth:
      fog = false;
      break;
    default:
      break;
  }
}

/**
 * @brief Constructs a `Material` of kind `t` and overlays all fields specified in `MaterialParams`.
 *
 * Optional parameters (`color`, `transparent`, `fog`, `emissive`, `specular`) override the
 * subclass defaults only when populated, allowing designated initializers like
 * `spriteMaterial({.map = tex})` to preserve `transparent = true` without spelling it out.
 */
Material::Material(MaterialType t, const MaterialParams& p) : Material(t) {
  // setValues
  if (p.color) color.copy(*p.color);
  map = p.map;
  alphaMap = p.alphaMap;
  emissiveMap = p.emissiveMap;
  vertexColors = p.vertexColors;
  if (p.transparent) transparent = *p.transparent;
  opacity = p.opacity;
  side = p.side;
  depthWrite = p.depthWrite;
  depthTest = p.depthTest;
  if (p.fog) fog = *p.fog;
  toneMapped = p.toneMapped;
  flatShading = p.flatShading;
  alphaTest = p.alphaTest;
  blending = p.blending;
  polygonOffset = p.polygonOffset;
  polygonOffsetFactor = p.polygonOffsetFactor;
  polygonOffsetUnits = p.polygonOffsetUnits;
  if (p.emissive) emissive.copy(*p.emissive);
  emissiveIntensity = p.emissiveIntensity;
  if (p.specular) specular.copy(*p.specular);
  shininess = p.shininess;
  colorWrite = p.colorWrite;
  name = p.name;
}

/**
 * @brief Schedules deletion of the renderer's per-material compiled-variant cache (`gpuPrograms`).
 *
 * Note: actual compiled `GLuint` programs live in `Renderer::Impl::programs` (shared across
 * materials); `gpuPrograms` only holds this material's small `MaterialPrograms` variant lookup vector.
 */
Material::~Material() { gpu::releasePrograms(gpuPrograms); }

/**
 * @brief Creates a deep-ish copy of this material (`new this.constructor().copy(this)`).
 *
 * Copies every scalar, color, shader source, and `defines` entry; allocates fresh `Uniform`
 * wrappers (so mutating uniform values on the clone does not mutate the source) while keeping
 * `TexturePtr`s shared by reference.
 *
 * @note Intentionally does **not** copy `patch` (matching three.js `Material.clone()`, which
 *       does not copy `onBeforeCompile`). Callers that need per-instance recoloring while
 *       retaining PBR shader patches (such as `gltf::cloneHierarchy()` in `engine/gltf.cpp`)
 *       explicitly copy `cloned->patch = src->patch` afterward.
 */
std::shared_ptr<Material> Material::clone() const {
  auto m = std::make_shared<Material>(type);
  m->name = name;
  m->color.copy(color);
  m->map = map;
  m->alphaMap = alphaMap;
  m->vertexColors = vertexColors;
  m->transparent = transparent;
  m->opacity = opacity;
  m->side = side;
  m->shadowSide = shadowSide;
  m->depthWrite = depthWrite;
  m->depthTest = depthTest;
  m->fog = fog;
  m->toneMapped = toneMapped;
  m->flatShading = flatShading;
  m->visible = visible;
  m->colorWrite = colorWrite;
  m->alphaTest = alphaTest;
  m->blending = blending;
  m->polygonOffset = polygonOffset;
  m->polygonOffsetFactor = polygonOffsetFactor;
  m->polygonOffsetUnits = polygonOffsetUnits;
  m->emissive.copy(emissive);
  m->emissiveMap = emissiveMap;
  m->emissiveIntensity = emissiveIntensity;
  m->specular.copy(specular);
  m->shininess = shininess;
  m->size = size;
  m->sizeAttenuation = sizeAttenuation;
  m->rotation = rotation;
  m->vertexShader = vertexShader;
  m->fragmentShader = fragmentShader;
  // cloneUniforms
  for (const auto& entry : uniforms) {
    m->uniforms[entry.first] = entry.second ? std::make_shared<Uniform>(*entry.second) : nullptr;
  }
  m->defines = defines;
  return m;
}

/** @brief Convenience factories mirroring `new THREE.MeshLambert/Basic/Phong/LineBasic/Sprite/PointsMaterial(p)`. */
MaterialPtr lambert(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Lambert, p); }
MaterialPtr basic(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Basic, p); }
MaterialPtr phong(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Phong, p); }
MaterialPtr lineBasic(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Line, p); }
MaterialPtr spriteMaterial(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Sprite, p); }
MaterialPtr pointsMaterial(const MaterialParams& p) { return std::make_shared<Material>(MaterialType::Points, p); }

/**
 * @brief Creates a custom `MaterialType::Shader` (`new THREE.ShaderMaterial(...)`) with raw GLSL and uniforms.
 *
 * Defaults `fog = false` unless overridden in `p.fog`; built-in uniforms (`modelViewMatrix`,
 * `projectionMatrix`, `viewMatrix`, `cameraPosition`, etc.) are injected automatically by
 * `buildShader()` in `engine/shaders.cpp`.
 */
MaterialPtr shaderMaterial(const std::string& vertexShader, const std::string& fragmentShader, std::map<std::string, UniformPtr> uniforms,
                           const MaterialParams& p) {
  auto m = std::make_shared<Material>(MaterialType::Shader, p);
  m->vertexShader = vertexShader;
  m->fragmentShader = fragmentShader;
  m->uniforms = std::move(uniforms);
  return m;
}

}  // namespace fs
