// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The renderer (see renderer.h).
 *
 * What is drawn and how it looks follows three.js r187 (renderers/WebGLRenderer.js,
 * webgl/WebGLLights.js, WebGLShadowMap.js, WebGLMaterials.js, WebGLState.js – MIT
 * licence): the same sorting, the same light numbers, the same shadow matrices,
 * the same blending.  How it gets there is this file's own.
 */
/*
 * Architectural Overview (WebGL 2 / OpenGL ES 3.00 Renderer)
 * ==========================================================
 *
 * Pipeline Role & Callers:
 *   Concrete GL backend for `fs::Renderer` (`renderer.h`). Links GLSL ES 3.00 shaders
 *   (`engine/shaders.h`), drains deferred deletes and context generations (`engine/gpu.h`),
 *   and bridges host contexts/canvas/image uploads (`platform/glhost.h`, `library_fahrsim.js`
 *   on WebGL 2, EGL/GLES3 natively). Driven per frame by `game/game_frame.cpp` and
 *   `game/app.cpp` (`App::render`) over `world` and `render` scenes: off-screen mirrors
 *   (`render/mirrors.cpp`, `render/mirrorzoom.cpp` with `skipMatrixUpdate` + `smallCull`),
 *   main screen pass, windscreen capture (`render/windscreen.cpp`), PiP cutaway
 *   (`render/drivetrainview.cpp`), and modal panoramas (`render/panorama.cpp`).
 *
 * Render-Pass Structure (`Renderer::render`):
 *   1. Context sync (`ensureContext`, `freeReleased`, `resetState`), optional
 *      `scene.updateMatrixWorld()`, and 500 m floating-origin + frustum setup.
 *   2. `project()`: visibility/layer filter, `LOD::update`, light gathering, sphere
 *      frustum + `smallCull`, `drawRange`/`renderCount` clamp -> `casters`, `opaque`, `transparent`.
 *   3. Shadow pass (`renderShadow`): single sun `GL_DEPTH_COMPONENT24` PCF map via 4
 *      `depthPrograms[instancing | (alphaMap << 1)]`. `ShadowCache` reuses map/matrix for
 *      `targetsReuse` (mirrors) and `shadowMap.every` skipped frames (invalid on >12 m
 *      jump, light turn, ortho-span change, or scene switch); culls tiny/distant casters >=60 m.
 *   4. Target bind/clear and `prepareFrameLights()` view-space precomputation.
 *   5. Opaque pass (`drawItems(opaque)`): non-alpha-tested first, then cutouts; sky dome
 *      (`renderOrder = 1000`, `depthWrite = false`) runs last for early-Z sky rejection.
 *   6. Transparent pass (`drawItems(transparent)`): back-to-front by `(renderOrder, -z)` for
 *      decals, smoke, glass, rain, and windscreen (`renderOrder` 2..20), then target mipmaps
 *      and caller-driven off-screen/PiP post passes.
 *
 * Coordinates, Floating Origin, Instancing & VAO Lifetime:
 *   Right-handed Y-up metres (`double` CPU -> `float32` GPU); linear-sRGB shading with ACES
 *   Filmic + sRGB OETF only on screen (`!target_`). `(originX, 0, originZ)` snaps to 500 m
 *   multiples (`setWorldOrigin` or camera floor) shifting `viewRel`, `cameraPositionRel`,
 *   `modelRel`, `shadow.matrix`, and `uOrigin`. Custom world-space uniforms (`uCam`,
 *   `fsPhPlayerPos`, `fsPhAoAt`, `uDirtFrame`, `uFsGlint`) are pre-classified into
 *   `OriginShift` at `linkProgram()` for O(1) upload shifting. Built-in attrs lock slots
 *   0..8 (`instanceMatrix` 4..7, `instanceColor` 8); custom attrs use 9..15 (`attribKey`).
 *   `BufferGeometry` caches `cachedLayoutKey_`/`layoutDirty_`; each `InstancedMesh` owns its
 *   own VAO and checks `BufferAttribute::gpuGen` to detect recycled GL buffer IDs.
 *
 * Firefox / WebGL 2 Performance Invariants & External GL Safety:
 *   - VBOs update in-place via `glBufferSubData` (`updateRanges`) with 1.5x (256 B aligned)
 *     growth headroom; textures reuse storage via `glTexSubImage2D` / `glCopyTexSubImage2D`
 *     (`FSD.texMeta` WeakMap + Firefox canvas pre-flip) and deduplicate `glTexParameter`.
 *   - GL mirrors (`curProgram`, `curVao`, `curTex[32]`, FBO/blend/depth/cull/vp),
 *     `FrameLightCache`, `frameStamp`/`materialStamp`, and per-`Slot` caches cut WebGLParent
 *     IPC; opaque sort key `(renderOrder, alphaTest, programId, baseTextureId, materialId,
 *     z, objectId, seq)` maximizes batching and unlocks `sameMatConsecutive`.
 *   - `resetState()` runs on `render()` entry, `setRenderTarget()`, resize, and context
 *     change; in `drawItems()`, `onBeforeRender` bypasses `sameMatConsecutive` and
 *     `onAfterRender` clears `materialId`/`lastProg`/`lastMat` (avoid raw GL in callbacks).
 */
#include "core/config.h"
#include "engine/renderer.h"
#include "platform/plat.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <unordered_map>

#include "engine/gpu.h"
#include "engine/shaders.h"
#include "engine/skinning.h"
#include "platform/glhost.h"

#if defined(__EMSCRIPTEN__) || defined(FS_NATIVE_GL)
#define FS_GL 1
#include <GLES3/gl3.h>
#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
#define GL_TEXTURE_MAX_ANISOTROPY_EXT 0x84FE
#define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
#endif
#endif

namespace fs {

#ifdef FS_GL

namespace {

// ---------------------------------------------------------------------------
// Programs and their uniforms
// ---------------------------------------------------------------------------

/** What a uniform of a program is fed from. */
enum class U : uint8_t {
  Custom,
  // once per object
  ModelMatrix, ModelViewMatrix, NormalMatrix, ReceiveShadow, Center, BindMatrix, BindMatrixInverse,
  // once per material
  Diffuse, Opacity, Emissive, Map, MapTransform, AlphaMap, AlphaMapTransform, EmissiveMap, EmissiveMapTransform, UvTransform, AlphaTest, Specular, Shininess, Size, Scale, Rotation, BoneTexture,
  // once per frame
  ProjectionMatrix, ViewMatrix, CameraPosition, Origin, IsOrthographic, FogColor, FogNear, FogFar, ToneMappingExposure, AmbientLightColor, LightProbe,
  DirDirection, DirColor, HemiDirection, HemiSky, HemiGround,
  SpotPosition, SpotDirection, SpotColor, SpotDistance, SpotDecay, SpotConeCos, SpotPenumbraCos,
  PointPosition, PointColor, PointDistance, PointDecay,
  ShadowMap, ShadowMatrix, ShadowIntensity, ShadowBias, ShadowNormalBias, ShadowRadius, ShadowMapSize,
  LightMatrix, DebugNear, DebugFar, PeLightingParams,
};

enum class OriginShift : uint8_t { None, Cam2, PlayerPos3, AoAt4, DirtFrame4, Glint4v };

struct Slot {
  U kind = U::Custom;
  OriginShift originShift = OriginShift::None;
  GLint loc = -1;
  GLenum type = 0;
  int size = 1;
  /** which light of an array (directionalLights[ index ]) */
  int index = 0;
  /** a sampler's texture unit */
  int unit = -1;
  std::string name;
  /** cached last-uploaded value on this GL program (eliminates redundant WebGLParent IPC) */
  bool cachedValid = false;
  int cachedInt = 0;
  float cachedF[16] = {};
  std::vector<float> cachedVec;
};

struct Program {
  GLuint id = 0;
  bool ok = false;
  /** the game's own attributes of this program and their locations (FIRST_CUSTOM_ATTRIBUTE on), and a key of them (0: none) */
  std::vector<std::pair<std::string, int>> attribs;
  uint64_t attribKey = 0;
  std::vector<Slot> frame, material, object, custom, customSamplers;
  /** the frame (camera, target) its frame uniforms were last set for, and the material after that */
  uint32_t frameStamp = 0;
  uint32_t materialId = 0;
  uint32_t materialStamp = 0;
  int nextUnit = 2;
  /** the unit of the material's alpha map (-1: the program has none) */
  int alphaMapUnit = -1;
  /** the unit of the material's emissive map (-1: the program has none) */
  int emissiveMapUnit = -1;
  /** dedicated texture unit for skinned skeleton boneTexture (-1: no skinning in this program) */
  int boneTextureUnit = -1;
};

/** The programs of one material: one per combination of what the object and the frame add. */
struct MaterialPrograms {
  struct Entry {
    uint64_t variant;
    Program* program;
  };
  std::vector<Entry> list;
};

struct NameKind {
  const char* name;
  U kind;
  int group;   // 0 object, 1 material, 2 frame
};

const NameKind PLAIN[] = {
    {"modelMatrix", U::ModelMatrix, 0},
    {"modelViewMatrix", U::ModelViewMatrix, 0},
    {"normalMatrix", U::NormalMatrix, 0},
    {"receiveShadow", U::ReceiveShadow, 0},
    {"center", U::Center, 0},
    {"bindMatrix", U::BindMatrix, 0},
    {"bindMatrixInverse", U::BindMatrixInverse, 0},
    {"boneTexture", U::BoneTexture, 1},
    {"diffuse", U::Diffuse, 1},
    {"opacity", U::Opacity, 1},
    {"emissive", U::Emissive, 1},
    {"map", U::Map, 1},
    {"mapTransform", U::MapTransform, 1},
    {"alphaMap", U::AlphaMap, 1},
    {"alphaMapTransform", U::AlphaMapTransform, 1},
    {"emissiveMap", U::EmissiveMap, 1},
    {"emissiveMapTransform", U::EmissiveMapTransform, 1},
    {"uvTransform", U::UvTransform, 1},
    {"alphaTest", U::AlphaTest, 1},
    {"specular", U::Specular, 1},
    {"shininess", U::Shininess, 1},
    {"size", U::Size, 1},
    {"scale", U::Scale, 1},
    {"rotation", U::Rotation, 1},
    {"projectionMatrix", U::ProjectionMatrix, 2},
    {"viewMatrix", U::ViewMatrix, 2},
    {"cameraPosition", U::CameraPosition, 2},
    {"uOrigin", U::Origin, 2},
    {"isOrthographic", U::IsOrthographic, 2},
    {"fogColor", U::FogColor, 2},
    {"fogNear", U::FogNear, 2},
    {"fogFar", U::FogFar, 2},
    {"toneMappingExposure", U::ToneMappingExposure, 2},
    {"ambientLightColor", U::AmbientLightColor, 2},
    {"lightProbe[0]", U::LightProbe, 2},
    {"lightMatrix", U::LightMatrix, 2},
    {"fsDebugNear", U::DebugNear, 2},
    {"fsDebugFar", U::DebugFar, 2},
    {"peLightingParams", U::PeLightingParams, 2},
};

struct ArrayKind {
  const char* array;
  const char* field;   // "" for an array of plain values
  U kind;
};

const ArrayKind ARRAYS[] = {
    {"directionalLights", "direction", U::DirDirection},
    {"directionalLights", "color", U::DirColor},
    {"hemisphereLights", "direction", U::HemiDirection},
    {"hemisphereLights", "skyColor", U::HemiSky},
    {"hemisphereLights", "groundColor", U::HemiGround},
    {"spotLights", "position", U::SpotPosition},
    {"spotLights", "direction", U::SpotDirection},
    {"spotLights", "color", U::SpotColor},
    {"spotLights", "distance", U::SpotDistance},
    {"spotLights", "decay", U::SpotDecay},
    {"spotLights", "coneCos", U::SpotConeCos},
    {"spotLights", "penumbraCos", U::SpotPenumbraCos},
    {"pointLights", "position", U::PointPosition},
    {"pointLights", "color", U::PointColor},
    {"pointLights", "distance", U::PointDistance},
    {"pointLights", "decay", U::PointDecay},
    {"directionalShadowMap", "", U::ShadowMap},
    {"directionalShadowMatrix", "", U::ShadowMatrix},
    {"directionalLightShadows", "shadowIntensity", U::ShadowIntensity},
    {"directionalLightShadows", "shadowBias", U::ShadowBias},
    {"directionalLightShadows", "shadowNormalBias", U::ShadowNormalBias},
    {"directionalLightShadows", "shadowRadius", U::ShadowRadius},
    {"directionalLightShadows", "shadowMapSize", U::ShadowMapSize},
};

bool isSampler(GLenum t) { return t == GL_SAMPLER_2D || t == GL_SAMPLER_2D_SHADOW || t == GL_SAMPLER_CUBE || t == GL_SAMPLER_3D || t == GL_SAMPLER_2D_ARRAY; }

/** What a uniform's name says it is: fills kind, index and the group it belongs to. */
int classify(const std::string& name, Slot& s) {
  for (const NameKind& n : PLAIN)
    if (name == n.name) {
      s.kind = n.kind;
      return n.group;
    }
  // lights[ i ].field  /  array[ i ]
  size_t open = name.find('[');
  if (open != std::string::npos) {
    size_t close = name.find(']', open);
    std::string array = name.substr(0, open);
    int index = std::atoi(name.c_str() + open + 1);
    std::string field = close != std::string::npos && close + 1 < name.size() && name[close + 1] == '.' ? name.substr(close + 2) : "";
    for (const ArrayKind& a : ARRAYS)
      if (array == a.array && field == a.field) {
        s.kind = a.kind;
        s.index = index;
        return 2;
      }
  }
  s.kind = U::Custom;
  return 3;
}

GLuint compileStage(GLenum type, const std::string& source, const std::string& what) {
  GLuint sh = glCreateShader(type);
  const char* src = source.c_str();
  glShaderSource(sh, 1, &src, nullptr);
  glCompileShader(sh);
  GLint ok = GL_FALSE;
  glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    GLint len = 0;
    glGetShaderiv(sh, GL_INFO_LOG_LENGTH, &len);
    std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
    glGetShaderInfoLog(sh, len, nullptr, log.data());
    std::fprintf(stderr, "%s: the %s shader of %s does not compile:\n%s\n", PE_LOG_TAG, type == GL_VERTEX_SHADER ? "vertex" : "fragment", what.c_str(), log.c_str());
    // the lines around the first error, numbered
    int errLine = 0;
    size_t e = log.find("0:");
    if (e != std::string::npos) errLine = std::atoi(log.c_str() + e + 2);
    int ln = 1;
    size_t at = 0;
    while (at < source.size()) {
      size_t end = source.find('\n', at);
      if (end == std::string::npos) end = source.size();
      if (errLine > 0 && ln >= errLine - 4 && ln <= errLine + 4) std::fprintf(stderr, "%5d: %.*s\n", ln, static_cast<int>(end - at), source.c_str() + at);
      at = end + 1;
      ln++;
    }
    glDeleteShader(sh);
    return 0;
  }
  return sh;
}

Program* linkProgram(const std::string& vs, const std::string& fs, const std::string& what) {
  auto* p = new Program();
  GLuint v = compileStage(GL_VERTEX_SHADER, vs, what);
  GLuint f = compileStage(GL_FRAGMENT_SHADER, fs, what);
  if (!v || !f) {
    if (v) glDeleteShader(v);
    if (f) glDeleteShader(f);
    return p;
  }
  p->id = glCreateProgram();
  glAttachShader(p->id, v);
  glAttachShader(p->id, f);
  // (the game's own attributes: those this vertex shader declares, from FIRST_CUSTOM_ATTRIBUTE on, in their order)
  {
    int next = FIRST_CUSTOM_ATTRIBUTE;
    uint64_t key = 1469598103934665603ull;
    for (const std::string& name : customAttributes(vs)) {
      if (next >= END_CUSTOM_ATTRIBUTES) {
        plat::warn("[renderer] a vertex shader declares more attributes of its own than there are locations: " + name + " is not fed");
        break;
      }
      p->attribs.emplace_back(name, next);
      key = (key ^ std::hash<std::string>()(name) ^ static_cast<uint64_t>(next)) * 1099511628211ull;
      glBindAttribLocation(p->id, static_cast<GLuint>(next), name.c_str());
      next++;
    }
    p->attribKey = p->attribs.empty() ? 0 : (key ? key : 1);
  }
  for (const auto& a : attributeLocations()) glBindAttribLocation(p->id, static_cast<GLuint>(a.second), a.first.c_str());
  glLinkProgram(p->id);
  glDeleteShader(v);
  glDeleteShader(f);
  GLint linked = GL_FALSE;
  glGetProgramiv(p->id, GL_LINK_STATUS, &linked);
  if (!linked) {
    GLint len = 0;
    glGetProgramiv(p->id, GL_INFO_LOG_LENGTH, &len);
    std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
    glGetProgramInfoLog(p->id, len, nullptr, log.data());
    std::fprintf(stderr, "%s: the program of %s does not link:\n%s\n", PE_LOG_TAG, what.c_str(), log.c_str());
    return p;
  }
  p->ok = true;
  // what the program asks for, sorted by how often it is set
  GLint count = 0;
  glGetProgramiv(p->id, GL_ACTIVE_UNIFORMS, &count);
  glUseProgram(p->id);
  for (GLint i = 0; i < count; i++) {
    char name[256];
    GLsizei len = 0;
    GLint size = 0;
    GLenum type = 0;
    glGetActiveUniform(p->id, static_cast<GLuint>(i), sizeof name, &len, &size, &type, name);
    Slot s;
    s.name.assign(name, static_cast<size_t>(len));
    s.type = type;
    s.size = size;
    s.loc = glGetUniformLocation(p->id, name);
    if (s.loc < 0) continue;
    int group = classify(s.name, s);
    if (isSampler(type)) {
      // (the diffuse map is unit 0, the shadow map unit 1, boneTexture unit 11, the game's own from 2 on)
      s.unit = s.kind == U::Map ? 0 : s.kind == U::ShadowMap ? 1 : s.kind == U::BoneTexture ? 11 : p->nextUnit++;
      if (s.kind == U::AlphaMap) p->alphaMapUnit = s.unit;
      if (s.kind == U::EmissiveMap) p->emissiveMapUnit = s.unit;
      if (s.kind == U::BoneTexture) p->boneTextureUnit = s.unit;
      glUniform1i(s.loc, s.unit);
    }
    if (s.kind == U::Custom && s.name.size() > 3 && s.name.compare(s.name.size() - 3, 3, "[0]") == 0) s.name.resize(s.name.size() - 3);
    if (group == 3) {
      if (s.unit >= 0) {
        p->customSamplers.push_back(std::move(s));
      } else {
        if (s.name == "uCam") s.originShift = OriginShift::Cam2;
        else if (s.name == "fsPhPlayerPos") s.originShift = OriginShift::PlayerPos3;
        else if (s.name == "fsPhAoAt") s.originShift = OriginShift::AoAt4;
        else if (s.name == "uDirtFrame") s.originShift = OriginShift::DirtFrame4;
        else if (s.name == "uFsGlint") s.originShift = OriginShift::Glint4v;
        p->custom.push_back(std::move(s));
      }
    } else {
      (group == 0 ? p->object : group == 1 ? p->material : p->frame).push_back(std::move(s));
    }
  }
  return p;
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

inline void toFloat(const Matrix4& m, float* out) {
  for (int i = 0; i < 16; i++) out[i] = static_cast<float>(m.e[i]);
}

inline double linearToSrgb(double c) { return c < 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 0.41666) - 0.055; }

GLenum glType(AttrType t) {
  switch (t) {
    case AttrType::F32: return GL_FLOAT;
    case AttrType::U8: return GL_UNSIGNED_BYTE;
    case AttrType::I8: return GL_BYTE;
    case AttrType::U16: return GL_UNSIGNED_SHORT;
    case AttrType::I16: return GL_SHORT;
    case AttrType::U32: return GL_UNSIGNED_INT;
    case AttrType::I32: return GL_INT;
  }
  return GL_FLOAT;
}

GLenum glTexTarget(TextureTarget t) {
  switch (t) {
    case TextureTarget::Tex2DArray: return GL_TEXTURE_2D_ARRAY;
    case TextureTarget::Tex3D: return GL_TEXTURE_3D;
    case TextureTarget::Tex2D:
    default: return GL_TEXTURE_2D;
  }
}

struct GlPixelDesc {
  GLenum internal = GL_RGBA8;
  GLenum format = GL_RGBA;
  GLenum type = GL_UNSIGNED_BYTE;
  int channels = 4;
  int elemBytes = 1;
};

GlPixelDesc glPixelDesc(PixelFormat fmt, PixelType type, bool srgb) {
  GlPixelDesc d;
  const bool isFloat = (type == PixelType::Float);
  const bool isHalf = (type == PixelType::HalfFloat);
  d.type = isFloat ? GL_FLOAT : (isHalf ? GL_HALF_FLOAT : GL_UNSIGNED_BYTE);
  d.elemBytes = isFloat ? 4 : (isHalf ? 2 : 1);
  switch (fmt) {
    case PixelFormat::Red:
      d.format = GL_RED;
      d.channels = 1;
      d.internal = isFloat ? GL_R32F : (isHalf ? GL_R16F : GL_R8);
      break;
    case PixelFormat::RG:
      d.format = GL_RG;
      d.channels = 2;
      d.internal = isFloat ? GL_RG32F : (isHalf ? GL_RG16F : GL_RG8);
      break;
    case PixelFormat::RGB:
      d.format = GL_RGB;
      d.channels = 3;
      d.internal = isFloat ? GL_RGB32F : (isHalf ? GL_RGB16F : (srgb ? GL_SRGB8 : GL_RGB8));
      break;
    case PixelFormat::RGBA:
    default:
      d.format = GL_RGBA;
      d.channels = 4;
      d.internal = isFloat ? GL_RGBA32F : (isHalf ? GL_RGBA16F : (srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8));
      break;
  }
  return d;
}

GLenum glWrap(Wrapping w) { return w == Wrapping::Repeat ? GL_REPEAT : w == Wrapping::MirroredRepeat ? GL_MIRRORED_REPEAT : GL_CLAMP_TO_EDGE; }
GLenum glFilter(Filter f) {
  switch (f) {
    case Filter::Nearest: return GL_NEAREST;
    case Filter::Linear: return GL_LINEAR;
    case Filter::NearestMipmapNearest: return GL_NEAREST_MIPMAP_NEAREST;
    case Filter::LinearMipmapNearest: return GL_LINEAR_MIPMAP_NEAREST;
    case Filter::NearestMipmapLinear: return GL_NEAREST_MIPMAP_LINEAR;
    case Filter::LinearMipmapLinear: return GL_LINEAR_MIPMAP_LINEAR;
  }
  return GL_LINEAR;
}
bool usesMipmaps(Filter f) { return f != Filter::Nearest && f != Filter::Linear; }

/** One thing to draw: an object, the part of its geometry, the material for it. */
struct Item {
  Object3D* object;
  BufferGeometry* geometry;
  Material* material;
  int start, count;
  int renderOrder;
  double z;
  Program* program;
  uint32_t seq;
};

struct LightState {
  Color ambient{0, 0, 0};
  std::vector<Light*> dir, hemi, spot, point;
  /** the directional lights that cast a shadow come first in `dir`: how many */
  int dirShadows = 0;
  void clear() {
    ambient = Color(0, 0, 0);
    dir.clear();
    hemi.clear();
    spot.clear();
    point.clear();
    dirShadows = 0;
  }
};

}  // namespace

// ---------------------------------------------------------------------------
// The renderer's state
// ---------------------------------------------------------------------------

struct Renderer::Impl {
  Renderer& r;
  explicit Impl(Renderer& owner) : r(owner) {}

  std::unordered_map<std::string, Program*> programs;
  Program* depthPrograms[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
  uint32_t implContextGen = 0;
  uint32_t nextBufferGen = 0;
  uint32_t frameStamp = 0;
  uint32_t itemSeq = 0;
  std::vector<Item> opaque, transparent, casters, shadowDraw;
  std::vector<float> glintScratch;
  std::vector<uint8_t> flipScratch;
  /** Per-frame precomputed view-space light & fog uniforms (reused across all shader programs). */
  struct FrameLightCache {
    Color fogColor;
    struct Dir {
      Vector3 dir;
      Color color;
    };
    struct Hemi {
      Vector3 dir;
      Color sky, ground;
    };
    struct Spot {
      Vector3 pos, dir;
      Color color;
      float dist = 0, decay = 0, coneCos = 0, penumbraCos = 0;
    };
    struct Point {
      Vector3 pos;
      Color color;
      float dist = 0, decay = 0;
    };
    std::vector<Dir> dir;
    std::vector<Hemi> hemi;
    std::vector<Spot> spot;
    std::vector<Point> point;
  } frameLights;
  // (2.6 lane perf: the pass the draws are counted for, and what went into targets since the last screen picture)
  Renderer::Info::Pass* pass = nullptr;
  Renderer::Info::Pass offscreen;
  // (2.6 lane perf / 3.0.0: cache the last shadow pass to reuse the map and matrix on skipped frames)
  struct ShadowCache {
    Matrix4 lastWorldShadowMatrix;
    Vector3 lastTarget;
    Vector3 lastCamPos;
    Vector3 lastLightDir;
    double lastOrthoSpan = 0;
    const Scene* lastScene = nullptr;
    int skipped = 0;
    uint32_t contextGen = 0;
  };
  std::unordered_map<const Light*, ShadowCache> shadowDrawnOnce;
  LightState lights;
  Frustum frustum;
  Matrix4 projScreen, viewMatrix, viewRel, projectionMatrix;
  Vector3 cameraPosition, cameraPositionRel;
  double originX = 0.0, originZ = 0.0;
  double explicitOriginX = 0.0, explicitOriginZ = 0.0;
  bool hasExplicitOrigin = false;
  bool cameraOrtho = false;
  double debugNear = 0.1, debugFar = 2000.0;
  Scene* scene = nullptr;
  /** Per-frame deferred texture upload budget (reset on screen pass when !target). */
  int texUploadsThisFrame = 0;
  size_t texUploadBytesThisFrame = 0;
  Color clearColor{0, 0, 0};
  double clearAlpha = 1;
  bool viewportSet = false;
  int vp[4] = {0, 0, 1, 1};
  bool scissorTest = false;
  int scissor[4] = {0, 0, 1, 1};
  int maxAnisotropy = -1;
  int maxTextureSizeCached = -1;
  uint32_t maxTextureSizeCtx = 0;
  GeometryPtr spriteQuad;
  GLuint fullscreenVao = 0;
  GLuint fullscreenVbo = 0;

  int cachedMaxTextureSize() {
    const uint32_t gen = gpu::contextGeneration();
    if (maxTextureSizeCached < 0 || maxTextureSizeCtx != gen) {
      GLint v = 4096;
      glGetIntegerv(GL_MAX_TEXTURE_SIZE, &v);
      maxTextureSizeCached = std::max(16, static_cast<int>(v));
      maxTextureSizeCtx = gen;
    }
    return maxTextureSizeCached;
  }

  // what OpenGL is set to (so that nothing is set twice; reset cleanly on frame start / target switch)
  GLuint curProgram = 0, curVao = 0;
  int curCull = -1;        // 0 off, 1 back, 2 front
  int curCullFace = -1;
  int curFrontCw = -1;
  int curBlend = -1;
  int curBlendEq = -1;
  int curDepthTest = -1, curDepthWrite = -1, curColorWrite = -1, curDepthFunc = -1;
  int curPolyOffset = -1;
  double curPolyFactor = 0, curPolyUnits = 0;
  GLuint curTex[32] = {0};
  GLenum curTexTarget[32] = {
      GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D,
      GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D,
      GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D,
      GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D, GL_TEXTURE_2D,
  };
  int curUnit = -1;
  GLint curFbo = -1;
  bool curVpValid = false;
  int curVp[4] = {0, 0, 0, 0};
  int curScissorTest = -1;
  bool curScissorValid = false;
  int curScissor[4] = {0, 0, 0, 0};
  bool curClearValid = false;
  float curClear[4] = {0, 0, 0, 0};
  int curUnpackAlignment = -1;
  int curUnpackFlipY = -1;

  void resetState() {
    curProgram = curVao = 0;
    curCull = curCullFace = curFrontCw = curBlend = curBlendEq = curDepthTest = curDepthWrite = curColorWrite = curDepthFunc = curPolyOffset = -1;
    for (int i = 0; i < 32; i++) {
      curTex[i] = 0;
      curTexTarget[i] = GL_TEXTURE_2D;
    }
    curUnit = -1;
    curFbo = -1;
    curVpValid = false;
    curScissorTest = -1;
    curScissorValid = false;
    curClearValid = false;
    curUnpackAlignment = -1;
    curUnpackFlipY = -1;
  }

  void ensureContext() {
    const uint32_t gen = gpu::contextGeneration();
    if (implContextGen == gen) return;
    if (implContextGen != 0) {
      for (auto& kv : programs) delete kv.second;
      programs.clear();
      for (Program*& p : depthPrograms) {
        delete p;
        p = nullptr;
      }
      shadowDrawnOnce.clear();
      fullscreenVao = 0;
      fullscreenVbo = 0;
      maxAnisotropy = -1;
      maxTextureSizeCached = -1;
      resetState();
    }
    implContextGen = gen;
  }

  // --- handles of a context that is gone (2.2.3: gpu::contextGeneration) ------------------
  // (forgotten, not freed: with the context they were freed already, and the numbers name other things now)
  static void current(const BufferAttribute& a) {
    if (a.gpuContext == gpu::contextGeneration()) return;
    a.gpu = 0;
    a.gpuVersion = 0;
    a.gpuAllocatedBytes = 0;
    a.gpuAllocatedDynamic = false;
    a.gpuGen = 0;
    a.gpuContext = gpu::contextGeneration();
  }
  static void current(const Texture& t) {
    if (t.gpuContext == gpu::contextGeneration()) return;
    t.gpu = 0;
    t.gpuVersion = 0xffffffffu;
    t.gpuW = 0;
    t.gpuH = 0;
    t.gpuD = 0;
    t.gpuInternalFormat = 0;
    t.gpuParamsSet = false;
    t.gpuParamsHash = 0;
    t.gpuContext = gpu::contextGeneration();
  }
  static void current(const RenderTarget& t) {
    if (t.gpuContext == gpu::contextGeneration()) return;
    t.gpuFbo = t.gpuDepth = t.gpuMsFbo = t.gpuMsColor = 0;
    t.gpuW = t.gpuH = 0;
    t.gpuContext = gpu::contextGeneration();
  }
  static void current(const Material& m) {
    if (m.gpuContext == gpu::contextGeneration()) return;
    m.gpuPrograms = nullptr;   // (the old list is let be: its programs were the old context's)
    m.gpuVersion = 0xffffffffu;
    m.gpuContext = gpu::contextGeneration();
  }
  static void currentVao(uint32_t& vao, uint64_t& layout, uint64_t& attribKey, uint32_t& context) {
    if (context == gpu::contextGeneration()) return;
    vao = 0;
    layout = 0;
    attribKey = 0;
    context = gpu::contextGeneration();
  }

  // --- handles handed back ---------------------------------------------------
  void freeReleased() {
    std::vector<gpu::Freed> list;
    {
      std::lock_guard<std::mutex> lock(gpu::gpuMutex());
      if (gpu::freed().empty()) return;
      list.swap(gpu::freed());
    }
    for (const gpu::Freed& f : list) {
      GLuint h = f.handle;
      switch (f.kind) {
        case gpu::Kind::Buffer: glDeleteBuffers(1, &h); break;
        case gpu::Kind::VertexArray:
          if (curVao == h) curVao = 0;
          glDeleteVertexArrays(1, &h);
          break;
        case gpu::Kind::Texture:
          for (int i = 0; i < 32; i++)
            if (curTex[i] == h) {
              curTex[i] = 0;
              curTexTarget[i] = GL_TEXTURE_2D;
            }
          glDeleteTextures(1, &h);
          if (r.info.textures > 0) r.info.textures--;
          break;
        case gpu::Kind::Framebuffer:
          if (curFbo == static_cast<GLint>(h)) curFbo = -1;
          glDeleteFramebuffers(1, &h);
          break;
        case gpu::Kind::Renderbuffer: glDeleteRenderbuffers(1, &h); break;
        case gpu::Kind::Programs: delete static_cast<MaterialPrograms*>(f.pointer); break;
      }
    }
  }

  void bindFramebuffer(GLuint fbo) {
    if (curFbo == static_cast<GLint>(fbo)) {
      r.perfStats.stateSkips++;
      return;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    curFbo = static_cast<GLint>(fbo);
    r.perfStats.stateCalls++;
  }

  void setViewportGl(int x, int y, int w, int h) {
    if (curVpValid && curVp[0] == x && curVp[1] == y && curVp[2] == w && curVp[3] == h) {
      r.perfStats.stateSkips++;
      return;
    }
    glViewport(x, y, w, h);
    curVp[0] = x;
    curVp[1] = y;
    curVp[2] = w;
    curVp[3] = h;
    curVpValid = true;
    r.perfStats.stateCalls++;
  }

  void setScissorGl(bool on, int x, int y, int w, int h) {
    const int want = on ? 1 : 0;
    if (curScissorTest != want) {
      if (on) glEnable(GL_SCISSOR_TEST);
      else glDisable(GL_SCISSOR_TEST);
      curScissorTest = want;
      r.perfStats.stateCalls++;
    } else {
      r.perfStats.stateSkips++;
    }
    if (on) {
      if (!curScissorValid || curScissor[0] != x || curScissor[1] != y || curScissor[2] != w || curScissor[3] != h) {
        glScissor(x, y, w, h);
        curScissor[0] = x;
        curScissor[1] = y;
        curScissor[2] = w;
        curScissor[3] = h;
        curScissorValid = true;
        r.perfStats.stateCalls++;
      } else {
        r.perfStats.stateSkips++;
      }
    }
  }

  void setClearColorGl(float r_, float g_, float b_, float a_) {
    if (curClearValid && curClear[0] == r_ && curClear[1] == g_ && curClear[2] == b_ && curClear[3] == a_) {
      r.perfStats.stateSkips++;
      return;
    }
    glClearColor(r_, g_, b_, a_);
    curClear[0] = r_;
    curClear[1] = g_;
    curClear[2] = b_;
    curClear[3] = a_;
    curClearValid = true;
    r.perfStats.stateCalls++;
  }

  void setUnpackAlignment(int align) {
    if (curUnpackAlignment == align) {
      r.perfStats.stateSkips++;
      return;
    }
    glPixelStorei(GL_UNPACK_ALIGNMENT, align);
    curUnpackAlignment = align;
    r.perfStats.stateCalls++;
  }

  void ensureUnpackFlipYFalse() {
    if (curUnpackFlipY != 0) {
      plat::gl::setUnpackFlipY(false);
      curUnpackFlipY = 0;
    }
  }

  // --- textures ----------------------------------------------------------------
  void bindTexture(int unit, GLuint tex, GLenum target = GL_TEXTURE_2D, bool needActive = false) {
    const bool tracked = (unit >= 0 && unit < 32);
    if (!needActive && tracked && curTex[unit] == tex && curTexTarget[unit] == target) {
      r.perfStats.textureSkips++;
      return;
    }
    if (curUnit != unit) {
      glActiveTexture(static_cast<GLenum>(GL_TEXTURE0 + unit));
      curUnit = unit;
      r.perfStats.activeTextureCalls++;
    }
    if (tracked && curTex[unit] == tex && curTexTarget[unit] == target) {
      r.perfStats.textureSkips++;
      return;
    }
    glBindTexture(target, tex);
    if (tracked) {
      curTex[unit] = tex;
      curTexTarget[unit] = target;
    }
    r.perfStats.textureBinds++;
  }

  /** the texture's handle, its pixels uploaded if they changed; bound to `unit` */
  void useTexture(int unit, Texture& t) {
    current(t);
    const bool fresh = !t.gpu;
    if (fresh) {
      GLuint id = 0;
      glGenTextures(1, &id);
      t.gpu = id;
      t.gpuVersion = 0xffffffffu;
      t.gpuW = 0;
      t.gpuH = 0;
      t.gpuD = 0;
      t.gpuInternalFormat = 0;
      t.gpuParamsSet = false;
      t.gpuParamsHash = 0;
      r.info.textures++;
    }
    const GLenum target = glTexTarget(t.target);
    const bool is3d = (target == GL_TEXTURE_2D_ARRAY || target == GL_TEXTURE_3D);
    const bool needUpload = !t.isRenderTarget && (t.gpuVersion != t.version);
    bindTexture(unit, t.gpu, target, needUpload);
    if (!needUpload) return;
    const bool hasPayload = (t.width > 0 && t.height > 0 && (t.data || t.floatData || t.halfData)) ||
                            (!is3d && t.canvas && t.image == 0) || (!is3d && t.image != 0);
    const size_t estBytes = (t.width > 0 && t.height > 0)
                                ? static_cast<size_t>(t.width) * static_cast<size_t>(t.height) * 4u * 4u / 3u
                                : 512u * 512u * 4u;
    if (!is3d && t.allowDeferredUpload && hasPayload && r.maxTextureUploadsPerFrame > 0) {
      const bool overCount = texUploadsThisFrame >= r.maxTextureUploadsPerFrame;
      const bool overBytes = r.maxTextureUploadBytesPerFrame > 0 && texUploadsThisFrame > 0 &&
                             texUploadBytesThisFrame + estBytes > r.maxTextureUploadBytesPerFrame;
      if (overCount || overBytes) {
        // Defer the decode->GPU upload to a later frame; keep a placeholder white pixel if never uploaded.
        if (t.gpuW != 1 || t.gpuH != 1 || t.gpuD != 1 || t.gpuInternalFormat != GL_RGBA8) {
          ensureUnpackFlipYFalse();
          setUnpackAlignment(1);
          const uint8_t white[4] = {255, 255, 255, 255};
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
          t.gpuW = 1;
          t.gpuH = 1;
          t.gpuD = 1;
          t.gpuInternalFormat = GL_RGBA8;
          r.perfStats.texAllocations++;
        }
        return;
      }
      texUploadsThisFrame++;
      texUploadBytesThisFrame += estBytes;
    }
    t.gpuVersion = t.version;
    bool uploaded = false;
    const int depth = std::max(1, t.depth);
    if (t.width > 0 && t.height > 0 && (t.data || t.floatData || t.halfData)) {
      const GlPixelDesc pd = glPixelDesc(t.format, t.type, t.srgb);
      const size_t totalComps = static_cast<size_t>(t.width) * static_cast<size_t>(t.height) *
                                static_cast<size_t>(is3d ? depth : 1) * static_cast<size_t>(pd.channels);
      const void* uploadPtr = nullptr;
      if (t.type == PixelType::Float && t.floatData && t.floatData->size() >= totalComps) {
        uploadPtr = t.floatData->data();
      } else if (t.type == PixelType::HalfFloat && t.halfData && t.halfData->size() >= totalComps) {
        uploadPtr = t.halfData->data();
      } else if (t.type == PixelType::UnsignedByte && t.data && t.data->size() >= totalComps) {
        const std::vector<uint8_t>& px = *t.data;
        const uint8_t* ptr = px.data();
        if (t.flipY && !is3d) {
          const size_t row = static_cast<size_t>(t.width) * static_cast<size_t>(pd.channels);
          flipScratch.resize(totalComps);
          for (int y = 0; y < t.height; y++)
            std::memcpy(flipScratch.data() + static_cast<size_t>(y) * row, px.data() + static_cast<size_t>(t.height - 1 - y) * row, row);
          ptr = flipScratch.data();
        }
        uploadPtr = ptr;
      }
      if (uploadPtr) {
        ensureUnpackFlipYFalse();
        setUnpackAlignment(1);
        if (is3d) {
          const bool canSub = (t.gpuW == t.width && t.gpuH == t.height && t.gpuD == depth && t.gpuInternalFormat == pd.internal);
          if (canSub) {
            glTexSubImage3D(target, 0, 0, 0, 0, t.width, t.height, depth, pd.format, pd.type, uploadPtr);
            r.perfStats.texSubImageUploads++;
          } else {
            glTexImage3D(target, 0, static_cast<GLint>(pd.internal), t.width, t.height, depth, 0, pd.format, pd.type, uploadPtr);
            t.gpuW = t.width;
            t.gpuH = t.height;
            t.gpuD = depth;
            t.gpuInternalFormat = pd.internal;
            r.perfStats.texAllocations++;
          }
        } else {
          const bool canSub = (t.gpuW == t.width && t.gpuH == t.height && t.gpuInternalFormat == pd.internal);
          if (canSub) {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, t.width, t.height, pd.format, pd.type, uploadPtr);
            r.perfStats.texSubImageUploads++;
          } else {
            glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(pd.internal), t.width, t.height, 0, pd.format, pd.type, uploadPtr);
            t.gpuW = t.width;
            t.gpuH = t.height;
            t.gpuD = 1;
            t.gpuInternalFormat = pd.internal;
            r.perfStats.texAllocations++;
          }
        }
        uploaded = true;
      }
    } else if (!is3d && t.canvas) {
      const GLenum wantInternal = t.srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;
      const bool canSub = (t.gpuW > 0 && t.gpuH > 0 && t.gpuInternalFormat == wantInternal);
      int upW = t.gpuW, upH = t.gpuH;
      uploaded = plat::gl::texImageCanvas(t.canvas.el().handle(), t.flipY, t.srgb, upW, upH, t.gpu, canSub);
      if (t.flipY) curUnpackFlipY = -1;
      if (uploaded) {
        if (canSub && upW == t.gpuW && upH == t.gpuH) r.perfStats.texSubImageUploads++;
        else r.perfStats.texAllocations++;
        t.width = upW;
        t.height = upH;
        t.gpuW = upW;
        t.gpuH = upH;
        t.gpuD = 1;
        t.gpuInternalFormat = wantInternal;
      }
    } else if (!is3d && t.image) {
      const GLenum wantInternal = t.srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;
      const bool canSub = (t.gpuW > 0 && t.gpuH > 0 && t.gpuInternalFormat == wantInternal);
      int upW = t.gpuW, upH = t.gpuH;
      uploaded = plat::gl::texImageImage(t.image, t.flipY, t.srgb, upW, upH, t.gpu, canSub);
      if (t.flipY) curUnpackFlipY = -1;
      if (uploaded) {
        if (canSub && upW == t.gpuW && upH == t.gpuH) r.perfStats.texSubImageUploads++;
        else r.perfStats.texAllocations++;
        t.width = upW;
        t.height = upH;
        t.gpuW = upW;
        t.gpuH = upH;
        t.gpuD = 1;
        t.gpuInternalFormat = wantInternal;
      }
    }
    if (!uploaded) {
      // nothing to show (yet): one white texel, so that the material still draws
      if (t.gpuW != 1 || t.gpuH != 1 || t.gpuD != 1 || t.gpuInternalFormat != GL_RGBA8) {
        ensureUnpackFlipYFalse();
        setUnpackAlignment(1);
        const uint8_t white[4] = {255, 255, 255, 255};
        if (is3d) glTexImage3D(target, 0, GL_RGBA8, 1, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
        else glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
        t.gpuW = 1;
        t.gpuH = 1;
        t.gpuD = 1;
        t.gpuInternalFormat = GL_RGBA8;
        r.perfStats.texAllocations++;
      }
    }
    const bool mips = uploaded && t.generateMipmaps && usesMipmaps(t.minFilter) && (t.type != PixelType::Float);
    Filter mn = t.minFilter;
    if (!mips && usesMipmaps(mn)) mn = (mn == Filter::NearestMipmapNearest || mn == Filter::NearestMipmapLinear) ? Filter::Nearest : Filter::Linear;
    const int effAniso = (!is3d && t.anisotropy > 1 && r.getMaxAnisotropy() > 1) ? std::min(t.anisotropy, r.getMaxAnisotropy()) : 1;
    const uint32_t paramsHash = (static_cast<uint32_t>(t.wrapS) & 3u) | ((static_cast<uint32_t>(t.wrapT) & 3u) << 2) |
                                ((static_cast<uint32_t>(t.wrapR) & 3u) << 16) |
                                ((t.magFilter == Filter::Nearest ? 1u : 0u) << 4) | ((static_cast<uint32_t>(mn) & 7u) << 5) |
                                (static_cast<uint32_t>(effAniso) << 8);
    if (!t.gpuParamsSet || t.gpuParamsHash != paramsHash) {
      glTexParameteri(target, GL_TEXTURE_WRAP_S, static_cast<GLint>(glWrap(t.wrapS)));
      glTexParameteri(target, GL_TEXTURE_WRAP_T, static_cast<GLint>(glWrap(t.wrapT)));
      if (target == GL_TEXTURE_3D) glTexParameteri(target, GL_TEXTURE_WRAP_R, static_cast<GLint>(glWrap(t.wrapR)));
      glTexParameteri(target, GL_TEXTURE_MAG_FILTER, static_cast<GLint>(t.magFilter == Filter::Nearest ? GL_NEAREST : GL_LINEAR));
      glTexParameteri(target, GL_TEXTURE_MIN_FILTER, static_cast<GLint>(glFilter(mn)));
      if (effAniso > 1) glTexParameterf(target, GL_TEXTURE_MAX_ANISOTROPY_EXT, static_cast<GLfloat>(effAniso));
      t.gpuParamsSet = true;
      t.gpuParamsHash = paramsHash;
    }
    if (mips) glGenerateMipmap(target);
    // (2.8.0 / 3.0.0) Release CPU resources (ImageBitmap, pixel buffer, 2D Canvas) right after GPU upload
    if (uploaded && t.releaseSourceAfterUpload) {
      if (t.ownsImage && t.image > 0) {
        Image tmp;
        tmp.handle = t.image;
        freeImage(tmp);
        t.image = 0;
      }
      if (t.canvas) {
        t.canvas.width(0);
        t.canvas.height(0);
        t.canvas = Canvas{};
      }
      if (t.data) t.data.reset();
      if (t.floatData) t.floatData.reset();
      if (t.halfData) t.halfData.reset();
    }
  }

  // --- render targets -----------------------------------------------------------
  void setupTarget(RenderTarget& t, bool depthTexture) {
    current(t);
    const int nColors = depthTexture ? 1 : std::clamp(t.colorCount, 1, 4);
    if (t.textures.size() < static_cast<size_t>(nColors)) {
      if (t.textures.empty() && t.texture) t.textures.push_back(t.texture);
      while (t.textures.size() < static_cast<size_t>(nColors)) {
        auto extra = std::make_shared<Texture>();
        extra->isRenderTarget = true;
        extra->flipY = false;
        extra->generateMipmaps = false;
        extra->minFilter = t.texture ? t.texture->minFilter : Filter::Linear;
        extra->magFilter = t.texture ? t.texture->magFilter : Filter::Linear;
        extra->wrapS = t.texture ? t.texture->wrapS : Wrapping::ClampToEdge;
        extra->wrapT = t.texture ? t.texture->wrapT : Wrapping::ClampToEdge;
        t.textures.push_back(std::move(extra));
      }
    }
    if (!t.texture && !t.textures.empty()) t.texture = t.textures[0];
    for (int i = 0; i < nColors; i++)
      if (t.textures[static_cast<size_t>(i)]) current(*t.textures[static_cast<size_t>(i)]);
    const bool depthTexMissing = (!depthTexture && t.depthTexture && (!t.depthMap || !t.depthMap->gpu));
    if (t.gpuFbo && t.gpuW == t.width && t.gpuH == t.height && !depthTexMissing) return;
    if (!t.gpuFbo) {
      GLuint fbo = 0;
      glGenFramebuffers(1, &fbo);
      t.gpuFbo = fbo;
    }
    bindFramebuffer(t.gpuFbo);
    bool usedFloatLike = false;
    if (depthTexture) {
      Texture& tex = *t.texture;
      if (!tex.gpu) {
        GLuint id = 0;
        glGenTextures(1, &id);
        tex.gpu = id;
        r.info.textures++;
      }
      tex.isRenderTarget = true;
      tex.width = t.width;
      tex.height = t.height;
      bindTexture(0, tex.gpu, GL_TEXTURE_2D, true);
      // the shadow map: only depth, read with a comparison (sampler2DShadow), four taps blended
      glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, t.width, t.height, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
      glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex.gpu, 0);
      const GLenum none = GL_NONE;
      glDrawBuffers(1, &none);
      glReadBuffer(GL_NONE);
    } else {
      // Color attachment format dispatch supporting RGBA/RG/Red x UnsignedByte/HalfFloat/Float & MRT 1..4.
      const PixelType effType = (t.colorType != PixelType::UnsignedByte)
                                    ? t.colorType
                                    : (t.halfFloat ? PixelType::HalfFloat : PixelType::UnsignedByte);
      usedFloatLike = (effType == PixelType::HalfFloat || effType == PixelType::Float);
      if (usedFloatLike) {
        while (glGetError() != GL_NO_ERROR) {}
      }
      GLenum drawBufs[4] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2, GL_COLOR_ATTACHMENT3};
      for (int i = 0; i < nColors; i++) {
        Texture& tex = *t.textures[static_cast<size_t>(i)];
        if (!tex.gpu) {
          GLuint id = 0;
          glGenTextures(1, &id);
          tex.gpu = id;
          r.info.textures++;
        }
        tex.isRenderTarget = true;
        tex.width = t.width;
        tex.height = t.height;
        const PixelFormat fmt = (t.colorFormat != PixelFormat::RGBA) ? t.colorFormat : tex.format;
        const GlPixelDesc pd = glPixelDesc(fmt, effType, false);
        bindTexture(0, tex.gpu, GL_TEXTURE_2D, true);
        glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(pd.internal), t.width, t.height, 0, pd.format, pd.type, nullptr);
        tex.gpuW = t.width;
        tex.gpuH = t.height;
        tex.gpuD = 1;
        tex.gpuInternalFormat = pd.internal;
        bool mips = (t.generateMipmaps || tex.generateMipmaps) && usesMipmaps(tex.minFilter) && (effType != PixelType::Float);
        if (t.generateMipmaps && !usesMipmaps(tex.minFilter) && (effType != PixelType::Float)) {
          tex.generateMipmaps = true;
          tex.minFilter = Filter::LinearMipmapLinear;
          mips = true;
        }
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                        static_cast<GLint>(mips ? glFilter(tex.minFilter) : (tex.minFilter == Filter::Nearest ? GL_NEAREST : GL_LINEAR)));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, static_cast<GLint>(tex.magFilter == Filter::Nearest ? GL_NEAREST : GL_LINEAR));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(glWrap(tex.wrapS)));
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(glWrap(tex.wrapT)));
        glFramebufferTexture2D(GL_FRAMEBUFFER, static_cast<GLenum>(GL_COLOR_ATTACHMENT0 + i), GL_TEXTURE_2D, tex.gpu, 0);
      }
      glDrawBuffers(nColors, drawBufs);
      glReadBuffer(GL_COLOR_ATTACHMENT0);
      if (t.depthTexture) {
        if (!t.depthMap) {
          t.depthMap = std::make_shared<Texture>();
          t.depthMap->isRenderTarget = true;
          t.depthMap->flipY = false;
          t.depthMap->generateMipmaps = false;
          t.depthMap->minFilter = Filter::Nearest;
          t.depthMap->magFilter = Filter::Nearest;
          t.depthMap->wrapS = Wrapping::ClampToEdge;
          t.depthMap->wrapT = Wrapping::ClampToEdge;
        }
        Texture& dtex = *t.depthMap;
        current(dtex);
        if (!dtex.gpu) {
          GLuint did = 0;
          glGenTextures(1, &did);
          dtex.gpu = did;
          r.info.textures++;
        }
        dtex.isRenderTarget = true;
        dtex.width = t.width;
        dtex.height = t.height;
        bindTexture(0, dtex.gpu, GL_TEXTURE_2D, true);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, t.width, t.height, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
        dtex.gpuW = t.width;
        dtex.gpuH = t.height;
        dtex.gpuD = 1;
        dtex.gpuInternalFormat = GL_DEPTH_COMPONENT24;
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, dtex.gpu, 0);
      } else if (t.depthBuffer) {
        if (!t.gpuDepth) {
          GLuint rb = 0;
          glGenRenderbuffers(1, &rb);
          t.gpuDepth = rb;
        }
        glBindRenderbuffer(GL_RENDERBUFFER, t.gpuDepth);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, t.width, t.height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, t.gpuDepth);
      }
    }
    t.gpuW = t.width;
    t.gpuH = t.height;
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
      if (!depthTexture && usedFloatLike) {
        // Graceful fallback to GL_RGBA8 across all MRT attachments when float/half-float render targets are unsupported.
        while (glGetError() != GL_NO_ERROR) {}
        for (int i = 0; i < nColors; i++) {
          Texture& tex = *t.textures[static_cast<size_t>(i)];
          bindTexture(0, tex.gpu, GL_TEXTURE_2D, true);
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, t.width, t.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER,
                          static_cast<GLint>((t.generateMipmaps || tex.generateMipmaps) ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR));
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, static_cast<GLint>(glWrap(tex.wrapS)));
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, static_cast<GLint>(glWrap(tex.wrapT)));
          glFramebufferTexture2D(GL_FRAMEBUFFER, static_cast<GLenum>(GL_COLOR_ATTACHMENT0 + i), GL_TEXTURE_2D, tex.gpu, 0);
          tex.gpuInternalFormat = GL_RGBA8;
        }
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) return;
      }
      std::fprintf(stderr, "%s: a render target of %d×%d is not complete\n", PE_LOG_TAG, t.width, t.height);
    }
  }

  void bindTarget(int& w, int& h) {
    if (r.target_) {
      setupTarget(*r.target_, false);
      bindFramebuffer(r.target_->gpuFbo);
      w = r.target_->width;
      h = r.target_->height;
    } else {
      bindFramebuffer(plat::gl::screenFramebuffer());
      w = r.bufferWidth();
      h = r.bufferHeight();
    }
  }

  // --- geometry -------------------------------------------------------------------
  static size_t attrElementBytes(AttrType t) {
    switch (t) {
      case AttrType::F32:
      case AttrType::U32:
      case AttrType::I32: return 4;
      case AttrType::U16:
      case AttrType::I16: return 2;
      case AttrType::U8:
      case AttrType::I8: return 1;
    }
    return 4;
  }

  bool uploadAttribute(const BufferAttribute& a, GLenum target) {
    current(a);
    if (a.gpu && a.gpuVersion == a.version) return false;
    const bool fresh = !a.gpu;
    if (fresh) {
      GLuint id = 0;
      glGenBuffers(1, &id);
      a.gpu = id;
      a.gpuAllocatedBytes = 0;
      a.gpuAllocatedDynamic = false;
      a.gpuGen = ++nextBufferGen;
    }
    glBindBuffer(target, a.gpu);
    const size_t newBytes = a.byteLength();
    const bool wantDynamic = a.dynamic || !fresh;
    const GLenum usage = wantDynamic ? GL_DYNAMIC_DRAW : GL_STATIC_DRAW;
    if (!fresh && a.gpuAllocatedBytes > 0 && newBytes <= a.gpuAllocatedBytes) {
      if (newBytes > 0) {
        if (!a.updateRanges.empty()) {
          const size_t elemBytes = attrElementBytes(a.type);
          const size_t totalLen = a.length();
          const uint8_t* base = static_cast<const uint8_t*>(a.data());
          for (const BufferAttribute::UpdateRange& rg : a.updateRanges) {
            const size_t s = rg.start > 0 ? static_cast<size_t>(rg.start) : 0u;
            if (s >= totalLen) continue;
            const size_t maxCount = totalLen - s;
            const size_t c = rg.count < 0 ? maxCount : std::min(static_cast<size_t>(rg.count), maxCount);
            if (c == 0) continue;
            glBufferSubData(target, static_cast<GLintptr>(s * elemBytes), static_cast<GLsizeiptr>(c * elemBytes), base + s * elemBytes);
            r.perfStats.bufferSubDataUploads++;
          }
          a.updateRanges.clear();
        } else {
          glBufferSubData(target, 0, static_cast<GLsizeiptr>(newBytes), a.data());
          r.perfStats.bufferSubDataUploads++;
        }
      } else {
        a.updateRanges.clear();
      }
    } else if (wantDynamic && newBytes > 0) {
      size_t allocBytes = newBytes;
      if (!fresh && a.gpuAllocatedBytes > 0) {
        // 1.5x growth headroom aligned to 256 bytes stops repeated reallocations on growing dynamic buffers.
        allocBytes = std::max(newBytes, a.gpuAllocatedBytes + (a.gpuAllocatedBytes >> 1));
        allocBytes = (allocBytes + 255u) & ~size_t(255u);
      }
      if (allocBytes == newBytes) {
        glBufferData(target, static_cast<GLsizeiptr>(newBytes), a.data(), usage);
      } else {
        glBufferData(target, static_cast<GLsizeiptr>(allocBytes), nullptr, usage);
        glBufferSubData(target, 0, static_cast<GLsizeiptr>(newBytes), a.data());
        r.perfStats.bufferSubDataUploads++;
      }
      a.gpuAllocatedBytes = allocBytes;
      a.gpuAllocatedDynamic = true;
      a.updateRanges.clear();
      r.perfStats.bufferAllocations++;
    } else {
      glBufferData(target, static_cast<GLsizeiptr>(newBytes), newBytes > 0 ? a.data() : nullptr, usage);
      a.gpuAllocatedBytes = newBytes;
      a.gpuAllocatedDynamic = wantDynamic;
      a.updateRanges.clear();
      r.perfStats.bufferAllocations++;
    }
    a.gpuVersion = a.version;
    return true;
  }

  /*
   * VAO Layout-Cache & Instancing Binding Invariants (`layoutOf`, `useGeometry`, `useInstances`):
   * - `layoutOf(g)` caches an FNV-1a signature of `(name, attrPtr, itemSize, type)` plus `indexPtr`
   *   in `g.cachedLayoutKey_`, guarded by `g.layoutDirty_`, `cachedLayoutIndex_`, and
   *   `cachedLayoutAttrCount_` (invalidated in `BufferGeometry::invalidateLayout()`).
   * - Built-in attributes occupy globally fixed slots 0..8 (`position`, `normal`, `uv`, `color`,
   *   `instanceMatrix` 4..7, `instanceColor` 8), so VAOs never rebuild across standard or depth
   *   programs (`prog.attribKey == 0`). Only a custom-attribute mismatch (`prog.attribKey != 0 &&
   *   attribKeyStored != prog.attribKey`) triggers a rebuild, first disabling slots 9..15 so
   *   unused enabled arrays cannot read past stale VBO bounds.
   * - Each `InstancedMesh` owns its own VAO (`inst->gpuVao`) rather than sharing `g.gpuVao`,
   *   preventing shared-geometry meshes (e.g. traffic) from thrashing instance pointers.
   * - `useInstances()` keys bindings on `(gpu, gpuGen)` (monotonic per-`glGenBuffers` generation)
   *   so driver reuse of a freed GL buffer ID never masks a stale VAO pointer; rebuilding a VAO
   *   or changing `gpu::contextGeneration()` zeroes cached instance buffer/gen stamps. Note also
   *   that uploading `instanceColor` rebinds `GL_ARRAY_BUFFER`, so `instanceMatrix` must rebind.
   */
  /** Cached layout signature for `g` (recomputed only when attributes or index change). */
  uint64_t layoutOf(const BufferGeometry& g) {
    if (!g.layoutDirty_ && g.cachedLayoutKey_ != 0 &&
        g.cachedLayoutIndex_ == g.index.get() &&
        g.cachedLayoutAttrCount_ == g.attributes.size()) {
      r.perfStats.layoutHits++;
      return g.cachedLayoutKey_;
    }
    r.perfStats.layoutRecomputes++;
    uint64_t h = 1469598103934665603ull;
    auto mix = [&](uint64_t v) {
      h ^= v;
      h *= 1099511628211ull;
    };
    for (const auto& kv : g.attributes) {
      mix(std::hash<std::string>()(kv.first));
      mix(reinterpret_cast<uintptr_t>(kv.second.get()));
      mix(static_cast<uint64_t>(kv.second->itemSize) * 8 + static_cast<uint64_t>(kv.second->type));
    }
    mix(reinterpret_cast<uintptr_t>(g.index.get()));
    const uint64_t key = h ? h : 1;
    g.cachedLayoutKey_ = key;
    g.cachedLayoutIndex_ = g.index.get();
    g.cachedLayoutAttrCount_ = g.attributes.size();
    g.layoutDirty_ = false;
    return key;
  }

  void bindVao(GLuint vao) {
    if (curVao == vao) {
      r.perfStats.vaoSkips++;
      return;
    }
    glBindVertexArray(vao);
    curVao = vao;
    r.perfStats.vaoBinds++;
  }

  /**
   * The geometry's vertex array, its arrays uploaded; bound.  An InstancedMesh has a vertex array of its
   * own (its geometry's arrays and its instance arrays): several of them often share one geometry – the
   * cars of the traffic – and one array for all would be pointed anew at every switch.
   */
  void useGeometry(BufferGeometry& g, Object3D* object, const Program& prog) {
    InstancedMesh* inst = object && object->type == ObjectType::InstancedMesh ? static_cast<InstancedMesh*>(object) : nullptr;
    uint32_t& vaoOf = inst ? inst->gpuVao : g.gpuVao;
    uint64_t& layoutStored = inst ? inst->gpuLayout : g.gpuLayout;
    uint64_t& attribKeyStored = inst ? inst->gpuAttribKey : g.gpuAttribKey;
    uint32_t& ctxStored = inst ? inst->gpuContext : g.gpuContext;
    if (ctxStored != gpu::contextGeneration()) {
      currentVao(vaoOf, layoutStored, attribKeyStored, ctxStored);
      if (inst) inst->gpuInstMatBuf = inst->gpuInstMatGen = inst->gpuInstColBuf = inst->gpuInstColGen = 0;
    }
    for (const auto& kv : g.attributes) current(*kv.second);
    if (g.index) current(*g.index);
    const uint64_t layout = layoutOf(g);
    bool rebuild = !vaoOf || layoutStored != layout;
    // (a program with attributes of its own needs them where it has them; one without – the shadow map's – takes the array as it is)
    if (!rebuild && prog.attribKey != 0) {
      rebuild = (attribKeyStored != prog.attribKey);
    }
    if (!vaoOf) {
      GLuint vao = 0;
      glGenVertexArrays(1, &vao);
      vaoOf = vao;
      r.info.geometries++;
    }
    // (a vertex array made anew, or with other arrays: the instance arrays it held are gone)
    if (rebuild && inst) {
      inst->gpuInstMatBuf = inst->gpuInstMatGen = inst->gpuInstColBuf = inst->gpuInstColGen = 0;
    }
    bindVao(vaoOf);
    if (rebuild) {
      // (what another program's own attributes left switched on would be read past its buffer's end)
      for (int loc = FIRST_CUSTOM_ATTRIBUTE; loc < END_CUSTOM_ATTRIBUTES; loc++) glDisableVertexAttribArray(static_cast<GLuint>(loc));
      attribKeyStored = prog.attribKey;
    }
    for (const auto& kv : g.attributes) {
      const BufferAttribute& a = *kv.second;
      const bool changed = !a.gpu || a.gpuVersion != a.version;
      if (!changed && !rebuild) continue;
      const bool bound = uploadAttribute(a, GL_ARRAY_BUFFER);
      if (!rebuild) continue;
      int loc = attributeLocation(kv.first);
      if (loc < 0)
        for (const auto& [name, at] : prog.attribs)
          if (name == kv.first) loc = at;
      if (loc < 0) continue;
      if (!bound) glBindBuffer(GL_ARRAY_BUFFER, a.gpu);
      glEnableVertexAttribArray(static_cast<GLuint>(loc));
      // (whole numbers that are not normalised are still read as floats by the shaders: as three.js does)
      glVertexAttribPointer(static_cast<GLuint>(loc), a.itemSize, glType(a.type), a.normalized ? GL_TRUE : GL_FALSE, 0, nullptr);
      glVertexAttribDivisor(static_cast<GLuint>(loc), static_cast<GLuint>(a.divisor));
    }
    if (g.index) {
      const BufferAttribute& ix = *g.index;
      const bool changed = !ix.gpu || ix.gpuVersion != ix.version;
      if (changed || rebuild) {
        const bool bound = uploadAttribute(ix, GL_ELEMENT_ARRAY_BUFFER);
        if (!bound) glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ix.gpu);
      }
    }
    layoutStored = layout;
  }

  /** the arrays of an InstancedMesh, on the bound vertex array */
  void useInstances(InstancedMesh& m) {
    bool matBound = false;
    bool colBound = false;
    if (m.instanceMatrix) matBound = uploadAttribute(*m.instanceMatrix, GL_ARRAY_BUFFER);
    if (m.instanceColor) colBound = uploadAttribute(*m.instanceColor, GL_ARRAY_BUFFER);
    const uint32_t wantMatBuf = m.instanceMatrix ? m.instanceMatrix->gpu : 0u;
    const uint32_t wantMatGen = m.instanceMatrix ? m.instanceMatrix->gpuGen : 0u;
    const uint32_t wantColBuf = m.instanceColor ? m.instanceColor->gpu : 0u;
    const uint32_t wantColGen = m.instanceColor ? m.instanceColor->gpuGen : 0u;
    if (m.gpuInstMatBuf == wantMatBuf && m.gpuInstMatGen == wantMatGen &&
        m.gpuInstColBuf == wantColBuf && m.gpuInstColGen == wantColGen)
      return;
    m.gpuInstMatBuf = wantMatBuf;
    m.gpuInstMatGen = wantMatGen;
    m.gpuInstColBuf = wantColBuf;
    m.gpuInstColGen = wantColGen;
    if (m.instanceMatrix) {
      // Note: if instanceColor also uploaded right after instanceMatrix, GL_ARRAY_BUFFER now holds instanceColor.
      if (!matBound || colBound) glBindBuffer(GL_ARRAY_BUFFER, m.instanceMatrix->gpu);
      for (int c = 0; c < 4; c++) {
        GLuint loc = static_cast<GLuint>(4 + c);
        glEnableVertexAttribArray(loc);
        glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, 16 * sizeof(float), reinterpret_cast<const void*>(static_cast<uintptr_t>(c) * 4 * sizeof(float)));
        glVertexAttribDivisor(loc, 1);
      }
    }
    if (m.instanceColor) {
      if (!colBound || m.instanceMatrix) glBindBuffer(GL_ARRAY_BUFFER, m.instanceColor->gpu);
      glEnableVertexAttribArray(8);
      glVertexAttribPointer(8, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
      glVertexAttribDivisor(8, 1);
    }
  }

  // --- OpenGL state -----------------------------------------------------------------
  void useProgram(Program& p) {
    if (curProgram == p.id) {
      r.perfStats.programSkips++;
      return;
    }
    glUseProgram(p.id);
    curProgram = p.id;
    r.perfStats.programBinds++;
  }

  void setSide(Side side, bool mirrored) {
    // three.js: a mirrored object (negative determinant) is wound the other way round
    const int cull = side == Side::Double ? 0 : 1;
    const bool flip = side == Side::Back;
    const int cw = (flip != mirrored) ? 1 : 0;
    if (curCull != cull) {
      if (cull) {
        glEnable(GL_CULL_FACE);
        r.perfStats.stateCalls++;
        if (curCullFace != GL_BACK) {
          glCullFace(GL_BACK);
          curCullFace = GL_BACK;
          r.perfStats.stateCalls++;
        }
      } else {
        glDisable(GL_CULL_FACE);
        r.perfStats.stateCalls++;
      }
      curCull = cull;
    } else {
      r.perfStats.stateSkips++;
    }
    if (curFrontCw != cw) {
      glFrontFace(cw ? GL_CW : GL_CCW);
      curFrontCw = cw;
      r.perfStats.stateCalls++;
    } else {
      r.perfStats.stateSkips++;
    }
  }

  void setBlend(Blending b, bool transparent) {
    const int mode = (b == Blending::Normal && !transparent) || b == Blending::None ? 0 : static_cast<int>(b);
    if (curBlend == mode) {
      r.perfStats.stateSkips++;
      return;
    }
    const int prev = curBlend;
    curBlend = mode;
    if (mode == 0) {
      glDisable(GL_BLEND);
      r.perfStats.stateCalls++;
      return;
    }
    if (prev <= 0) {
      glEnable(GL_BLEND);
      r.perfStats.stateCalls++;
    }
    if (curBlendEq != GL_FUNC_ADD) {
      glBlendEquation(GL_FUNC_ADD);
      curBlendEq = GL_FUNC_ADD;
      r.perfStats.stateCalls++;
    }
    if (b == Blending::Additive) glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE, GL_ONE, GL_ONE);
    else if (b == Blending::Multiply) glBlendFuncSeparate(GL_DST_COLOR, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    else glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    r.perfStats.stateCalls++;
  }

  void setDepth(bool test, bool write) {
    const int t = test ? 1 : 0;
    const int w = write ? 1 : 0;
    if (curDepthTest != t) {
      if (test) glEnable(GL_DEPTH_TEST);
      else glDisable(GL_DEPTH_TEST);
      curDepthTest = t;
      r.perfStats.stateCalls++;
    } else {
      r.perfStats.stateSkips++;
    }
    if (curDepthWrite != w) {
      glDepthMask(write ? GL_TRUE : GL_FALSE);
      curDepthWrite = w;
      r.perfStats.stateCalls++;
    } else {
      r.perfStats.stateSkips++;
    }
  }

  void setDepthFunc(GLenum fn) {
    if (curDepthFunc == static_cast<int>(fn)) {
      r.perfStats.stateSkips++;
      return;
    }
    glDepthFunc(fn);
    curDepthFunc = static_cast<int>(fn);
    r.perfStats.stateCalls++;
  }

  void setColorWrite(bool on) {
    const int w = on ? 1 : 0;
    if (curColorWrite == w) {
      r.perfStats.stateSkips++;
      return;
    }
    glColorMask(on, on, on, on);
    curColorWrite = w;
    r.perfStats.stateCalls++;
  }

  void setPolygonOffset(bool on, double factor, double units) {
    if (!on) {
      if (curPolyOffset != 0) {
        glDisable(GL_POLYGON_OFFSET_FILL);
        curPolyOffset = 0;
        r.perfStats.stateCalls++;
      } else {
        r.perfStats.stateSkips++;
      }
      return;
    }
    if (curPolyOffset != 1) {
      glEnable(GL_POLYGON_OFFSET_FILL);
      curPolyOffset = 1;
      curPolyFactor = 1e300;
      r.perfStats.stateCalls++;
    }
    if (curPolyFactor != factor || curPolyUnits != units) {
      glPolygonOffset(static_cast<GLfloat>(factor), static_cast<GLfloat>(units));
      curPolyFactor = factor;
      curPolyUnits = units;
      r.perfStats.stateCalls++;
    } else {
      r.perfStats.stateSkips++;
    }
  }

  // --- which program -----------------------------------------------------------------
  Program* programFor(Material& m, Object3D& o, BufferGeometry& g) {
    const bool screen = !r.target_;
    const bool instanced = o.type == ObjectType::InstancedMesh;
    const bool instColor = instanced && static_cast<InstancedMesh&>(o).instanceColor != nullptr;
    const bool skinned = o.type == ObjectType::SkinnedMesh && static_cast<SkinnedMesh&>(o).skeleton != nullptr &&
                         static_cast<SkinnedMesh&>(o).skeleton->boneTexture != nullptr &&
                         g.getAttribute("skinIndex") != nullptr && g.getAttribute("skinWeight") != nullptr;
    const bool lit = m.type == MaterialType::Lambert || m.type == MaterialType::Phong || m.type == MaterialType::Shader;
    const RenderDebugFlags dbg = r.debug;
    const bool fog = scene && scene->fog && m.fog && !dbg.disableFog && dbg.mode == RenderDebugMode::Off;
    const bool shadows = r.shadowMap.enabled && !dbg.disableShadows && lights.dirShadows > 0 && lit && dbg.mode == RenderDebugMode::Off;
    const bool tone = r.toneMapping && screen && m.toneMapped && dbg.mode == RenderDebugMode::Off;
    const bool normals = g.normalRaw() != nullptr;
    // (three.js: vertexAlphas – vertex colours with an alpha)
    const BufferAttribute* colAttr = m.vertexColors ? g.colorRaw() : nullptr;
    const bool alphas = colAttr && colAttr->itemSize == 4;
    const LightingTier ltier = (dbg.mode == RenderDebugMode::Off && lit && m.type != MaterialType::Shader)
                                   ? r.lighting.tier
                                   : LightingTier::Classic;
    const uint64_t variant = (instanced ? 1ull : 0ull) | (instColor ? 2ull : 0ull) | (fog ? 4ull : 0ull) | (shadows ? 8ull : 0ull) | (tone ? 16ull : 0ull) | (screen ? 32ull : 0ull) | (normals ? 64ull : 0ull) |
                             (alphas ? 128ull : 0ull) | (skinned ? (1ull << 44) : 0ull) |
                             (static_cast<uint64_t>(lights.dir.size()) << 8) | (static_cast<uint64_t>(lights.hemi.size()) << 12) |
                             (static_cast<uint64_t>(lights.spot.size()) << 16) | (static_cast<uint64_t>(lights.point.size()) << 20) |
                             (static_cast<uint64_t>(lights.dirShadows) << 24) | (static_cast<uint64_t>(dbg.variantBits()) << 32) |
                             (static_cast<uint64_t>(static_cast<uint8_t>(ltier)) << 40);
    current(m);
    if (m.gpuVersion != m.version) {
      // the material changed in a way that needs other programs: forget the ones it had
      if (m.gpuPrograms) static_cast<MaterialPrograms*>(m.gpuPrograms)->list.clear();
      m.gpuVersion = m.version;
    }
    if (!m.gpuPrograms) m.gpuPrograms = new MaterialPrograms();
    auto* mp = static_cast<MaterialPrograms*>(m.gpuPrograms);
    for (const auto& e : mp->list)
      if (e.variant == variant) return e.program;

    ShaderParams p;
    p.type = m.type;
    p.map = m.map != nullptr;
    p.alphaMap = m.alphaMap != nullptr;
    p.emissiveMap = m.emissiveMap != nullptr && (m.type == MaterialType::Lambert || m.type == MaterialType::Phong);
    p.vertexColors = m.vertexColors;
    p.vertexAlphas = alphas;
    p.instancing = instanced;
    p.instancingColor = instColor;
    p.skinning = skinned;
    p.fog = fog;
    p.shadowMap = shadows;
    p.doubleSided = m.side == Side::Double;
    p.flipSided = m.side == Side::Back;
    p.flatShading = m.flatShading;
    p.alphaTest = m.alphaTest > 0;
    p.opaque = !m.transparent && m.blending == Blending::Normal;
    p.toneMapping = tone;
    p.srgbOutput = screen;
    p.vertexNormals = normals;
    p.sizeAttenuation = m.sizeAttenuation && (m.type == MaterialType::Points || m.type == MaterialType::Sprite);
    if (lit) {
      p.numDirLights = static_cast<int>(lights.dir.size());
      p.numHemiLights = static_cast<int>(lights.hemi.size());
      p.numSpotLights = static_cast<int>(lights.spot.size());
      p.numPointLights = static_cast<int>(lights.point.size());
      p.numDirLightShadows = shadows ? lights.dirShadows : 0;
    }
    p.patch = m.patch.get();
    p.custom = m.type == MaterialType::Shader ? &m : nullptr;
    p.debug = dbg;
    p.lightingTier = ltier;
    std::string key = shaderKey(p);
    Program* prog;
    auto it = programs.find(key);
    if (it != programs.end()) prog = it->second;
    else {
      std::string vs, fsrc;
      buildShader(p, vs, fsrc);
      prog = linkProgram(vs, fsrc, m.name.empty() ? key : m.name + " (" + key + ")");
      programs.emplace(key, prog);
      r.info.programs++;
      curProgram = prog->id;   // (linkProgram used it to set the samplers)
    }
    mp->list.push_back({variant, prog});
    return prog;
  }

  void ensureFullscreenTri() {
    if (fullscreenVao) return;
    static const float verts[9] = {-1.0f, -1.0f, 0.0f, 3.0f, -1.0f, 0.0f, -1.0f, 3.0f, 0.0f};
    glGenVertexArrays(1, &fullscreenVao);
    glGenBuffers(1, &fullscreenVbo);
    bindVao(fullscreenVao);
    glBindBuffer(GL_ARRAY_BUFFER, fullscreenVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    bindVao(0);
  }

  Program* fullscreenProgramFor(const Material& m) {
    static const char* DEFAULT_FS_VS =
        "#version 300 es\n"
        "precision highp float;\n"
        "in vec3 position;\n"
        "out vec2 vUv;\n"
        "void main() {\n"
        "  vUv = position.xy * 0.5 + 0.5;\n"
        "  gl_Position = vec4(position.xy, 0.0, 1.0);\n"
        "}\n";
    static const char* FS_PRECISION =
        "precision highp float;\n"
        "precision highp int;\n"
        "precision highp sampler2D;\n"
        "precision highp sampler2DArray;\n"
        "precision highp sampler3D;\n"
        "precision highp samplerCube;\n";
    std::string key = "fullscreen:" + m.name + "|";
    for (const auto& d : m.defines) key += d.first + "=" + d.second + ";";
    const size_t h1 = std::hash<std::string>()(m.vertexShader);
    const size_t h2 = std::hash<std::string>()(m.fragmentShader);
    key += std::to_string(h1) + ":" + std::to_string(h2);
    auto it = programs.find(key);
    if (it != programs.end()) return it->second;

    std::string defines;
    for (const auto& d : m.defines) defines += "#define " + d.first + " " + d.second + "\n";

    std::string vs;
    if (m.vertexShader.empty()) {
      vs = DEFAULT_FS_VS;
    } else if (m.vertexShader.find("#version") != std::string::npos) {
      vs = m.vertexShader;
    } else {
      vs = std::string("#version 300 es\n") + FS_PRECISION + defines + m.vertexShader;
    }

    std::string fs;
    if (m.fragmentShader.find("#version") != std::string::npos) {
      fs = m.fragmentShader;
    } else {
      const bool hasExplicitOut = (m.fragmentShader.find("layout(") != std::string::npos || m.fragmentShader.find("layout (") != std::string::npos);
      fs = "#version 300 es\n";
      if (!hasExplicitOut) {
        fs += "layout(location = 0) out highp vec4 pc_fragColor;\n#define gl_FragColor pc_fragColor\n";
      }
      fs += "#define texture2D texture\n";
      fs += FS_PRECISION;
      fs += defines;
      fs += m.fragmentShader;
    }
    Program* prog = linkProgram(vs, fs, m.name.empty() ? "fullscreen" : m.name);
    programs.emplace(key, prog);
    r.info.programs++;
    curProgram = prog->id;
    return prog;
  }

  void generateTargetMipmaps(RenderTarget& t) {
    const int n = std::max(1, static_cast<int>(t.textures.size()));
    for (int i = 0; i < n; i++) {
      const TexturePtr& tp = t.textures[static_cast<size_t>(i)];
      if (!tp || !tp->gpu) continue;
      if ((t.generateMipmaps || tp->generateMipmaps) && usesMipmaps(tp->minFilter) &&
          tp->gpuInternalFormat != GL_RGBA32F && tp->gpuInternalFormat != GL_RG32F && tp->gpuInternalFormat != GL_R32F) {
        bindTexture(0, tp->gpu, GL_TEXTURE_2D, true);
        glGenerateMipmap(GL_TEXTURE_2D);
      }
    }
  }

  Program* depthProgram(bool instancing, bool map, bool skinning = false) {
    int i = (instancing ? 1 : 0) | (map ? 2 : 0) | (skinning ? 4 : 0);
    if (!depthPrograms[i]) {
      std::string vs, fsrc;
      buildDepthShader(instancing, map, vs, fsrc, skinning);
      depthPrograms[i] = linkProgram(vs, fsrc, "the shadow map");
      curProgram = depthPrograms[i]->id;
    }
    return depthPrograms[i];
  }

  // --- uniforms (cached per Program::Slot to avoid redundant WebGLParent IPC) -------------
  void setUniform1i(Slot& s, GLint v) {
    if (s.cachedValid && s.cachedInt == v) {
      r.perfStats.uniformSkips++;
      return;
    }
    s.cachedInt = v;
    s.cachedValid = true;
    glUniform1i(s.loc, v);
    r.perfStats.uniformCalls++;
  }
  void setUniform1f(Slot& s, GLfloat v) {
    if (s.cachedValid && std::memcmp(s.cachedF, &v, sizeof(GLfloat)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    s.cachedF[0] = v;
    s.cachedValid = true;
    glUniform1f(s.loc, v);
    r.perfStats.uniformCalls++;
  }
  void setUniform2f(Slot& s, GLfloat x, GLfloat y) {
    const float f[2] = {x, y};
    if (s.cachedValid && std::memcmp(s.cachedF, f, sizeof(f)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    std::memcpy(s.cachedF, f, sizeof(f));
    s.cachedValid = true;
    glUniform2f(s.loc, x, y);
    r.perfStats.uniformCalls++;
  }
  void setUniform3f(Slot& s, GLfloat x, GLfloat y, GLfloat z) {
    const float f[3] = {x, y, z};
    if (s.cachedValid && std::memcmp(s.cachedF, f, sizeof(f)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    std::memcpy(s.cachedF, f, sizeof(f));
    s.cachedValid = true;
    glUniform3f(s.loc, x, y, z);
    r.perfStats.uniformCalls++;
  }
  void setUniform4f(Slot& s, GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    const float f[4] = {x, y, z, w};
    if (s.cachedValid && std::memcmp(s.cachedF, f, sizeof(f)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    std::memcpy(s.cachedF, f, sizeof(f));
    s.cachedValid = true;
    glUniform4f(s.loc, x, y, z, w);
    r.perfStats.uniformCalls++;
  }
  void set3(Slot& s, const Vector3& v) { setUniform3f(s, static_cast<GLfloat>(v.x), static_cast<GLfloat>(v.y), static_cast<GLfloat>(v.z)); }
  void setColor(Slot& s, const Color& c, double k = 1) {
    setUniform3f(s, static_cast<GLfloat>(c.r * k), static_cast<GLfloat>(c.g * k), static_cast<GLfloat>(c.b * k));
  }
  void setMat4(Slot& s, const Matrix4& m) {
    float f[16];
    toFloat(m, f);
    if (s.cachedValid && std::memcmp(s.cachedF, f, sizeof(f)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    std::memcpy(s.cachedF, f, sizeof(f));
    s.cachedValid = true;
    glUniformMatrix4fv(s.loc, 1, GL_FALSE, f);
    r.perfStats.uniformCalls++;
  }
  void setMat3(Slot& s, const Matrix3& m) {
    float f[9];
    for (int i = 0; i < 9; i++) f[i] = static_cast<float>(m.e[i]);
    if (s.cachedValid && std::memcmp(s.cachedF, f, sizeof(f)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    std::memcpy(s.cachedF, f, sizeof(f));
    s.cachedValid = true;
    glUniformMatrix3fv(s.loc, 1, GL_FALSE, f);
    r.perfStats.uniformCalls++;
  }
  void setFloatArray(Slot& s, const float* data, size_t nFloats, int count) {
    if (count <= 0) return;
    if (s.cachedValid && s.cachedVec.size() == nFloats &&
        std::memcmp(s.cachedVec.data(), data, nFloats * sizeof(float)) == 0) {
      r.perfStats.uniformSkips++;
      return;
    }
    s.cachedVec.assign(data, data + nFloats);
    s.cachedValid = true;
    switch (s.type) {
      case GL_FLOAT: glUniform1fv(s.loc, count, data); break;
      case GL_FLOAT_VEC2: glUniform2fv(s.loc, count, data); break;
      case GL_FLOAT_VEC3: glUniform3fv(s.loc, count, data); break;
      case GL_FLOAT_VEC4: glUniform4fv(s.loc, count, data); break;
      case GL_FLOAT_MAT4: glUniformMatrix4fv(s.loc, count, GL_FALSE, data); break;
      default: return;
    }
    r.perfStats.uniformCalls++;
  }

  Vector3 viewDirection(const Vector3& worldDir) {
    Vector3 d = worldDir;
    d.transformDirection(viewMatrix);
    return d;
  }
  Vector3 worldPositionOf(Object3D& o) {
    Vector3 p;
    p.setFromMatrixPosition(o.matrixWorld);
    return p;
  }

  Matrix4 relativeModel(const Matrix4& world) const {
    Matrix4 m = world;
    m.e[12] -= originX;
    m.e[14] -= originZ;
    return m;
  }
  Matrix4 shiftOriginMatrix(const Matrix4& m) const {
    if (originX == 0.0 && originZ == 0.0) return m;
    Matrix4 shift, out;
    shift.makeTranslation(originX, 0.0, originZ);
    out.multiplyMatrices(m, shift);
    return out;
  }
  void syncCachedShadowMatrix(Light& light) {
    const uint32_t ctxGen = gpu::contextGeneration();
    auto it = shadowDrawnOnce.find(&light);
    if (it != shadowDrawnOnce.end() && it->second.contextGen == ctxGen) {
      light.shadow.matrix.copy(shiftOriginMatrix(it->second.lastWorldShadowMatrix));
    }
  }

  /** Precompute view-space light vectors, trig cones, and fog color once per render() pass. */
  void prepareFrameLights() {
    if (scene && scene->fog) {
      const Color& c = scene->fog->color;
      if (!r.target_) frameLights.fogColor.setRGB(linearToSrgb(c.r), linearToSrgb(c.g), linearToSrgb(c.b));
      else frameLights.fogColor = c;
    }
    frameLights.dir.resize(lights.dir.size());
    for (size_t i = 0; i < lights.dir.size(); i++) {
      Light& l = *lights.dir[i];
      Vector3 d = worldPositionOf(l);
      if (l.target) d.sub(worldPositionOf(*l.target));
      frameLights.dir[i].dir = viewDirection(d);
      frameLights.dir[i].color.setRGB(l.color.r * l.intensity, l.color.g * l.intensity, l.color.b * l.intensity);
    }
    frameLights.hemi.resize(lights.hemi.size());
    for (size_t i = 0; i < lights.hemi.size(); i++) {
      Light& l = *lights.hemi[i];
      frameLights.hemi[i].dir = viewDirection(worldPositionOf(l));
      frameLights.hemi[i].sky.setRGB(l.color.r * l.intensity, l.color.g * l.intensity, l.color.b * l.intensity);
      frameLights.hemi[i].ground.setRGB(l.groundColor.r * l.intensity, l.groundColor.g * l.intensity, l.groundColor.b * l.intensity);
    }
    frameLights.spot.resize(lights.spot.size());
    for (size_t i = 0; i < lights.spot.size(); i++) {
      Light& l = *lights.spot[i];
      Vector3 pos = worldPositionOf(l);
      pos.x -= originX;
      pos.z -= originZ;
      pos.applyMatrix4(viewRel);
      Vector3 d = worldPositionOf(l);
      if (l.target) d.sub(worldPositionOf(*l.target));
      auto& dst = frameLights.spot[i];
      dst.pos = pos;
      dst.dir = viewDirection(d);
      dst.color.setRGB(l.color.r * l.intensity, l.color.g * l.intensity, l.color.b * l.intensity);
      dst.dist = static_cast<float>(l.distance);
      dst.decay = static_cast<float>(l.decay);
      dst.coneCos = static_cast<float>(std::cos(l.angle));
      dst.penumbraCos = static_cast<float>(std::cos(l.angle * (1 - l.penumbra)));
    }
    frameLights.point.resize(lights.point.size());
    for (size_t i = 0; i < lights.point.size(); i++) {
      Light& l = *lights.point[i];
      Vector3 pos = worldPositionOf(l);
      pos.x -= originX;
      pos.z -= originZ;
      pos.applyMatrix4(viewRel);
      auto& dst = frameLights.point[i];
      dst.pos = pos;
      dst.color.setRGB(l.color.r * l.intensity, l.color.g * l.intensity, l.color.b * l.intensity);
      dst.dist = static_cast<float>(l.distance);
      dst.decay = static_cast<float>(l.decay);
    }
  }

  void setFrameUniforms(Program& p) {
    for (Slot& s : p.frame) {
      switch (s.kind) {
        case U::ProjectionMatrix: setMat4(s, projectionMatrix); break;
        case U::ViewMatrix: setMat4(s, viewRel); break;
        case U::CameraPosition: set3(s, cameraPositionRel); break;
        case U::Origin: set3(s, Vector3(originX, 0.0, originZ)); break;
        case U::IsOrthographic: setUniform1i(s, cameraOrtho ? 1 : 0); break;
        case U::FogColor:
          if (scene && scene->fog) setColor(s, frameLights.fogColor);
          break;
        case U::FogNear:
          if (scene && scene->fog) setUniform1f(s, static_cast<GLfloat>(scene->fog->near));
          break;
        case U::FogFar:
          if (scene && scene->fog) setUniform1f(s, static_cast<GLfloat>(scene->fog->far));
          break;
        case U::ToneMappingExposure: setUniform1f(s, static_cast<GLfloat>(r.toneMappingExposure)); break;
        case U::AmbientLightColor: setColor(s, lights.ambient); break;
        case U::LightProbe:
          if (!s.cachedValid) {
            const float zero[27] = {0};
            glUniform3fv(s.loc, std::min(s.size, 9), zero);
            s.cachedValid = true;
            r.perfStats.uniformCalls++;
          } else {
            r.perfStats.uniformSkips++;
          }
          break;
        case U::DirDirection:
          if (s.index < static_cast<int>(frameLights.dir.size())) set3(s, frameLights.dir[static_cast<size_t>(s.index)].dir);
          break;
        case U::DirColor:
          if (s.index < static_cast<int>(frameLights.dir.size())) setColor(s, frameLights.dir[static_cast<size_t>(s.index)].color);
          break;
        case U::HemiDirection:
          if (s.index < static_cast<int>(frameLights.hemi.size())) set3(s, frameLights.hemi[static_cast<size_t>(s.index)].dir);
          break;
        case U::HemiSky:
          if (s.index < static_cast<int>(frameLights.hemi.size())) setColor(s, frameLights.hemi[static_cast<size_t>(s.index)].sky);
          break;
        case U::HemiGround:
          if (s.index < static_cast<int>(frameLights.hemi.size())) setColor(s, frameLights.hemi[static_cast<size_t>(s.index)].ground);
          break;
        case U::SpotPosition:
        case U::SpotDirection:
        case U::SpotColor:
        case U::SpotDistance:
        case U::SpotDecay:
        case U::SpotConeCos:
        case U::SpotPenumbraCos:
          if (s.index < static_cast<int>(frameLights.spot.size())) {
            const auto& sp = frameLights.spot[static_cast<size_t>(s.index)];
            if (s.kind == U::SpotPosition) set3(s, sp.pos);
            else if (s.kind == U::SpotDirection) set3(s, sp.dir);
            else if (s.kind == U::SpotColor) setColor(s, sp.color);
            else if (s.kind == U::SpotDistance) setUniform1f(s, sp.dist);
            else if (s.kind == U::SpotDecay) setUniform1f(s, sp.decay);
            else if (s.kind == U::SpotConeCos) setUniform1f(s, sp.coneCos);
            else setUniform1f(s, sp.penumbraCos);
          }
          break;
        case U::PointPosition:
        case U::PointColor:
        case U::PointDistance:
        case U::PointDecay:
          if (s.index < static_cast<int>(frameLights.point.size())) {
            const auto& pt = frameLights.point[static_cast<size_t>(s.index)];
            if (s.kind == U::PointPosition) set3(s, pt.pos);
            else if (s.kind == U::PointColor) setColor(s, pt.color);
            else if (s.kind == U::PointDistance) setUniform1f(s, pt.dist);
            else setUniform1f(s, pt.decay);
          }
          break;
        case U::ShadowMap:
          if (lights.dirShadows > 0 && lights.dir[0]->shadow.map) bindTexture(1, lights.dir[0]->shadow.map->texture->gpu, GL_TEXTURE_2D, false);
          break;
        case U::ShadowMatrix:
          if (lights.dirShadows > 0) setMat4(s, lights.dir[0]->shadow.matrix);
          break;
        case U::ShadowIntensity:
          if (s.index < lights.dirShadows) setUniform1f(s, static_cast<GLfloat>(lights.dir[static_cast<size_t>(s.index)]->shadow.intensity));
          break;
        case U::ShadowBias:
          if (s.index < lights.dirShadows) setUniform1f(s, static_cast<GLfloat>(lights.dir[static_cast<size_t>(s.index)]->shadow.bias));
          break;
        case U::ShadowNormalBias:
          if (s.index < lights.dirShadows) setUniform1f(s, static_cast<GLfloat>(lights.dir[static_cast<size_t>(s.index)]->shadow.normalBias));
          break;
        case U::ShadowRadius:
          if (s.index < lights.dirShadows) setUniform1f(s, static_cast<GLfloat>(lights.dir[static_cast<size_t>(s.index)]->shadow.radius));
          break;
        case U::ShadowMapSize:
          if (s.index < lights.dirShadows) {
            const Vector2& ms = lights.dir[static_cast<size_t>(s.index)]->shadow.mapSize;
            setUniform2f(s, static_cast<GLfloat>(ms.x), static_cast<GLfloat>(ms.y));
          }
          break;
        case U::DebugNear: setUniform1f(s, static_cast<GLfloat>(debugNear)); break;
        case U::DebugFar: setUniform1f(s, static_cast<GLfloat>(debugFar)); break;
        case U::PeLightingParams:
          setUniform4f(s, static_cast<GLfloat>(r.lighting.giStrength),
                       static_cast<GLfloat>(r.lighting.tier == LightingTier::Ultra ? 1.15f : 0.85f),
                       static_cast<GLfloat>(r.lighting.shadowSoftness),
                       static_cast<GLfloat>(static_cast<int>(r.lighting.tier)));
          break;
        default: break;
      }
    }
  }

  void setCustom(Program& p, Slot& s, const Uniform& u) {
    (void)p;
    const Uniform::Value& v = u.value;
    const bool shifted = (originX != 0.0 || originZ != 0.0);
    if (const double* d = std::get_if<double>(&v)) {
      if (s.type == GL_INT || s.type == GL_BOOL) setUniform1i(s, static_cast<GLint>(*d));
      else setUniform1f(s, static_cast<GLfloat>(*d));
    } else if (const int* i = std::get_if<int>(&v)) {
      if (s.type == GL_FLOAT) setUniform1f(s, static_cast<GLfloat>(*i));
      else setUniform1i(s, *i);
    } else if (const bool* b = std::get_if<bool>(&v)) {
      setUniform1i(s, *b ? 1 : 0);
    } else if (const Vector2* v2 = std::get_if<Vector2>(&v)) {
      if (shifted && s.originShift == OriginShift::Cam2)
        setUniform2f(s, static_cast<GLfloat>(v2->x - originX), static_cast<GLfloat>(v2->y - originZ));
      else
        setUniform2f(s, static_cast<GLfloat>(v2->x), static_cast<GLfloat>(v2->y));
    } else if (const Vector3* v3 = std::get_if<Vector3>(&v)) {
      if (shifted && s.originShift == OriginShift::PlayerPos3)
        set3(s, Vector3(v3->x - originX, v3->y, v3->z - originZ));
      else
        set3(s, *v3);
    } else if (const Vector4* v4 = std::get_if<Vector4>(&v)) {
      if (shifted && s.originShift == OriginShift::AoAt4)
        setUniform4f(s, static_cast<GLfloat>(v4->x - originX), static_cast<GLfloat>(v4->y - originZ), static_cast<GLfloat>(v4->z), static_cast<GLfloat>(v4->w));
      else
        setUniform4f(s, static_cast<GLfloat>(v4->x), static_cast<GLfloat>(v4->y), static_cast<GLfloat>(v4->z), static_cast<GLfloat>(v4->w));
    } else if (const Color* c = std::get_if<Color>(&v)) {
      setColor(s, *c);
    } else if (const Matrix3* m3 = std::get_if<Matrix3>(&v)) {
      setMat3(s, *m3);
    } else if (const Matrix4* m4 = std::get_if<Matrix4>(&v)) {
      if (shifted && s.originShift == OriginShift::DirtFrame4) setMat4(s, shiftOriginMatrix(*m4));
      else setMat4(s, *m4);
    } else if (std::get_if<TexturePtr>(&v)) {
      // (a picture: bound in bindMaterialTextures)
    } else if (const std::vector<float>* a = std::get_if<std::vector<float>>(&v)) {
      const int n = static_cast<int>(a->size());
      if (n == 0) return;
      if (shifted && s.type == GL_FLOAT_VEC4 && s.originShift == OriginShift::Glint4v) {
        glintScratch.assign(a->begin(), a->end());
        for (size_t gi = 0; gi + 3 < glintScratch.size(); gi += 4) {
          if (glintScratch[gi + 3] > 0.0f) {
            glintScratch[gi] = static_cast<float>(static_cast<double>(glintScratch[gi]) - originX);
            glintScratch[gi + 2] = static_cast<float>(static_cast<double>(glintScratch[gi + 2]) - originZ);
          }
        }
        const int cnt = std::min(n / 4, s.size);
        setFloatArray(s, glintScratch.data(), static_cast<size_t>(cnt) * 4u, cnt);
        return;
      }
      int comps = 0;
      switch (s.type) {
        case GL_FLOAT: comps = 1; break;
        case GL_FLOAT_VEC2: comps = 2; break;
        case GL_FLOAT_VEC3: comps = 3; break;
        case GL_FLOAT_VEC4: comps = 4; break;
        case GL_FLOAT_MAT4: comps = 16; break;
        default: return;
      }
      const int cnt = std::min(n / comps, s.size);
      setFloatArray(s, a->data(), static_cast<size_t>(cnt) * static_cast<size_t>(comps), cnt);
    }
  }

  void setUvTransformSlot(Slot& s, const Texture& tex) {
    if (tex.offset.x == 0.0 && tex.offset.y == 0.0 && tex.repeat.x == 1.0 && tex.repeat.y == 1.0) {
      static const Matrix3 IDENTITY_M3;
      setMat3(s, IDENTITY_M3);
    } else {
      Matrix3 t;
      t.setUvTransform(tex.offset.x, tex.offset.y, tex.repeat.x, tex.repeat.y, 0, 0, 0);
      setMat3(s, t);
    }
  }

  void setMaterialUniforms(Program& p, Material& m, int targetHeight) {
    for (Slot& s : p.material) {
      switch (s.kind) {
        case U::Diffuse: setColor(s, m.color); break;
        case U::Opacity: setUniform1f(s, static_cast<GLfloat>(m.opacity)); break;
        case U::Emissive: setColor(s, m.emissive, m.emissiveIntensity); break;
        case U::Map: break;   // (bound in bindMaterialTextures)
        case U::AlphaMap: break;
        case U::EmissiveMap: break;
        case U::EmissiveMapTransform:
          if (m.emissiveMap) setUvTransformSlot(s, *m.emissiveMap);
          break;
        case U::AlphaMapTransform:
          if (m.alphaMap) setUvTransformSlot(s, *m.alphaMap);
          break;
        case U::MapTransform:
        case U::UvTransform:
          if (m.map) setUvTransformSlot(s, *m.map);
          break;
        case U::AlphaTest: setUniform1f(s, static_cast<GLfloat>(m.alphaTest)); break;
        case U::Specular: setColor(s, m.specular); break;
        case U::Shininess: setUniform1f(s, static_cast<GLfloat>(std::max(m.shininess, 1e-4))); break;
        case U::Size: setUniform1f(s, static_cast<GLfloat>(m.size * r.pixelRatio_)); break;
        case U::Scale: setUniform1f(s, static_cast<GLfloat>(targetHeight * 0.5)); break;
        case U::Rotation: setUniform1f(s, static_cast<GLfloat>(m.rotation)); break;
        default: break;
      }
    }
    for (Slot& s : p.custom) {
      const Uniform* u = nullptr;
      auto it = m.uniforms.find(s.name);
      if (it != m.uniforms.end()) u = it->second.get();
      else if (m.patch) {
        auto pt = m.patch->uniforms.find(s.name);
        if (pt != m.patch->uniforms.end()) u = pt->second.get();
      }
      if (u) setCustom(p, s, *u);
    }
  }

  /**
   * The material's pictures on their units. Skips custom-sampler map lookups completely when a
   * program has no custom samplers, and skips consecutive draws sharing the same (program, material).
   */
  void bindMaterialTextures(Program& p, Material& m) {
    if (m.map) useTexture(0, *m.map);
    if (m.alphaMap && p.alphaMapUnit >= 0) useTexture(p.alphaMapUnit, *m.alphaMap);
    if (m.emissiveMap && p.emissiveMapUnit >= 0) useTexture(p.emissiveMapUnit, *m.emissiveMap);
    for (const Slot& s : p.customSamplers) {
      const Uniform* u = nullptr;
      auto it = m.uniforms.find(s.name);
      if (it != m.uniforms.end()) u = it->second.get();
      else if (m.patch) {
        auto pt = m.patch->uniforms.find(s.name);
        if (pt != m.patch->uniforms.end()) u = pt->second.get();
      }
      if (!u) continue;
      if (const TexturePtr* t = std::get_if<TexturePtr>(&u->value))
        if (*t) useTexture(s.unit, **t);
    }
  }

  void setObjectUniforms(Program& p, Object3D& o) {
    const Matrix4 modelRel = (originX != 0.0 || originZ != 0.0) ? relativeModel(o.matrixWorld) : o.matrixWorld;
    Matrix4 mv;
    bool haveMv = false;
    for (Slot& s : p.object) {
      if ((s.kind == U::ModelViewMatrix || s.kind == U::NormalMatrix) && !haveMv) {
        mv.multiplyMatrices(viewRel, modelRel);
        haveMv = true;
      }
      switch (s.kind) {
        case U::ModelMatrix: setMat4(s, modelRel); break;
        case U::ModelViewMatrix: setMat4(s, mv); break;
        case U::NormalMatrix: {
          Matrix3 n;
          n.getNormalMatrix(mv);
          setMat3(s, n);
          break;
        }
        case U::ReceiveShadow: setUniform1i(s, o.receiveShadow ? 1 : 0); break;
        case U::BindMatrix:
          if (o.type == ObjectType::SkinnedMesh) setMat4(s, static_cast<SkinnedMesh&>(o).bindMatrix);
          break;
        case U::BindMatrixInverse:
          if (o.type == ObjectType::SkinnedMesh) setMat4(s, static_cast<SkinnedMesh&>(o).bindMatrixInverse);
          break;
        case U::Center:
          if (o.type == ObjectType::Sprite) {
            const Vector2& c = static_cast<Sprite&>(o).center;
            setUniform2f(s, static_cast<GLfloat>(c.x), static_cast<GLfloat>(c.y));
          }
          break;
        default: break;
      }
    }
  }

  /** Fast upper-3x3 determinant sign test for reflection/mirror winding check (avoids full 4x4 cofactor cost). */
  static bool isMirrored3x3(const Matrix4& m) {
    const double* e = m.e;
    const double det = e[0] * (e[5] * e[10] - e[6] * e[9]) - e[4] * (e[1] * e[10] - e[2] * e[9]) + e[8] * (e[1] * e[6] - e[2] * e[5]);
    return det < 0.0;
  }

  /** Compute world-space bounding sphere of a mesh/instanced mesh (returns false if empty). */
  bool worldSphere(Object3D& o, BufferGeometry& g, Sphere& s, bool& hasInstSphere) {
    hasInstSphere = false;
    if (o.type == ObjectType::InstancedMesh) {
      auto& im = static_cast<InstancedMesh&>(o);
      if (im.count <= 0) return false;
      if (!im.boundingSphere) im.computeBoundingSphere();
      s = *im.boundingSphere;
      hasInstSphere = s.radius >= 0.0;
    } else if (o.type == ObjectType::Sprite) {
      s.center.set(0, 0, 0);
      s.radius = 0.7071067811865476;
    } else {
      if (!g.boundingSphere) g.computeBoundingSphere();
      s = *g.boundingSphere;
    }
    if (s.radius < 0.0) return false;
    s.applyMatrix4(o.matrixWorld);
    return true;
  }

  // --- what is in the picture ---------------------------------------------------------
  bool inFrustum(Object3D& o, BufferGeometry& g, const Frustum& f, bool small = false) {
    if (!o.frustumCulled) return true;
    Sphere s;
    bool hasInstSphere = false;
    if (!worldSphere(o, g, s, hasInstSphere)) return false;
    // (2.6 lane perf / 3.0.0: cull overly small objects, including InstancedMesh with a computed boundingSphere)
    if (small && r.smallCull > 0 && (o.type != ObjectType::InstancedMesh || hasInstSphere) &&
        s.radius < r.smallCull * s.center.distanceTo(cameraPosition))
      return false;
    return f.intersectsSphere(s);
  }

  void project(Object3D& o, const Camera& camera, bool collectCasters) {
    if (!o.visible) return;
    bool seen = (o.layers & camera.layers) != 0;
    switch (o.type) {
      case ObjectType::Light:
        if (seen) {
          Light& l = static_cast<Light&>(o);
          switch (l.lightType) {
            case LightType::Ambient:
              lights.ambient.r += l.color.r * l.intensity;
              lights.ambient.g += l.color.g * l.intensity;
              lights.ambient.b += l.color.b * l.intensity;
              break;
            case LightType::Hemisphere: lights.hemi.push_back(&l); break;
            case LightType::Directional: lights.dir.push_back(&l); break;
            case LightType::Spot: lights.spot.push_back(&l); break;
            case LightType::Point: lights.point.push_back(&l); break;
          }
        }
        break;
      case ObjectType::LOD: {
        LOD& lod = static_cast<LOD&>(o);
        if (lod.autoUpdate) lod.update(camera);
        break;
      }
      case ObjectType::Sprite:
        if (seen) {
          Sprite& s = static_cast<Sprite&>(o);
          if (s.material && s.material->visible && inFrustum(o, *spriteQuad, frustum)) push(o, *spriteQuad, *s.material, 0, 6);
          else if (s.material && s.material->visible) r.info.culled++;
        }
        break;
      case ObjectType::Mesh:
      case ObjectType::SkinnedMesh:
      case ObjectType::InstancedMesh:
      case ObjectType::Points:
      case ObjectType::Line:
      case ObjectType::LineSegments:
        if (seen) {
          Mesh& m = static_cast<Mesh&>(o);
          if (!m.geometry) break;
          BufferGeometry& g = *m.geometry;
          if (collectCasters && o.castShadow && (o.type == ObjectType::Mesh || o.type == ObjectType::SkinnedMesh || o.type == ObjectType::InstancedMesh)) {
            Material* cm = m.material ? m.material.get() : (!m.materials.empty() ? m.materials[0].get() : nullptr);
            // Transparent non-alphaTest overlays (glass, decals, lamp quads) should not cast opaque depth shadows.
            if (cm && cm->visible && (!cm->transparent || cm->alphaTest > 0.0)) casters.push_back(Item{&o, &g, cm, 0, 0, 0, 0, nullptr, 0});
          }
          if (!inFrustum(o, g, frustum, true)) {
            r.info.culled++;
            break;
          }
          const BufferAttribute* posRaw = g.index ? nullptr : g.positionRaw();
          int total = g.index ? static_cast<int>(g.index->count()) : (posRaw ? static_cast<int>(posRaw->count()) : 0);
          int ds = std::max(0, g.drawRange.start);
          int de = g.drawRange.count == INT_MAX ? total : std::min(total, g.drawRange.start + g.drawRange.count);
          if (g.renderCount != INT_MAX) de = std::min(de, ds + std::max(0, g.renderCount));   // (2.6 lane perf: a level of detail)
          if (!m.materials.empty()) {
            for (const BufferGeometry::Group& grp : g.groups) {
              if (grp.materialIndex < 0 || grp.materialIndex >= static_cast<int>(m.materials.size())) continue;
              Material* gm = m.materials[static_cast<size_t>(grp.materialIndex)].get();
              if (!gm || !gm->visible) continue;
              int s = std::max(ds, grp.start), e = std::min(de, grp.start + grp.count);
              if (e > s) push(o, g, *gm, s, e - s);
            }
          } else if (m.material && m.material->visible && de > ds) push(o, g, *m.material, ds, de - ds);
        }
        break;
      default: break;
    }
    for (const ObjectPtr& c : o.children) project(*c, camera, collectCasters);
  }

  void push(Object3D& o, BufferGeometry& g, Material& m, int start, int count) {
    // three.js sorts by the depth of the object's origin in the picture
    const double* e = o.matrixWorld.e;
    const double* ps = projScreen.e;
    double x = e[12], y = e[13], zz = e[14];
    double w = ps[3] * x + ps[7] * y + ps[11] * zz + ps[15];
    double z = (ps[2] * x + ps[6] * y + ps[10] * zz + ps[14]) / (w != 0 ? w : 1);
    (m.transparent ? transparent : opaque).push_back(Item{&o, &g, &m, start, count, o.renderOrder, z, nullptr, ++itemSeq});
  }

  // --- drawing ---------------------------------------------------------------------------
  void drawCall(Item& it, GLenum mode) {
    BufferGeometry& g = *it.geometry;
    const bool instanced = it.object->type == ObjectType::InstancedMesh;
    int instances = 1;
    if (instanced) {
      auto& im = static_cast<InstancedMesh&>(*it.object);
      useInstances(im);
      instances = im.count;
      if (instances <= 0) return;
    } else if (g.instanceCount >= 0) instances = g.instanceCount;
    const bool geoInstanced = !instanced && g.instanceCount >= 0;
    if (g.index) {
      GLenum type = g.index->type == AttrType::U32 ? GL_UNSIGNED_INT : g.index->type == AttrType::U8 ? GL_UNSIGNED_BYTE : GL_UNSIGNED_SHORT;
      size_t bytes = g.index->type == AttrType::U32 ? 4 : g.index->type == AttrType::U8 ? 1 : 2;
      const void* offset = reinterpret_cast<const void*>(static_cast<uintptr_t>(it.start) * bytes);
      if (instanced || geoInstanced) glDrawElementsInstanced(mode, it.count, type, offset, instances);
      else glDrawElements(mode, it.count, type, offset);
    } else {
      if (instanced || geoInstanced) glDrawArraysInstanced(mode, it.start, it.count, instances);
      else glDrawArrays(mode, it.start, it.count);
    }
    r.info.calls++;
    if (pass) {
      pass->calls++;
      if (mode == GL_TRIANGLES) pass->triangles += it.count / 3 * instances;
      if (r.info.byName) {
        const Object3D* o = it.object;
        while (o && o->name.empty()) o = o->parent;
        const char* which = pass == &r.info.main ? "main:" : pass == &r.info.shadow ? "shadow:" : "offscreen:";
        // (the kind, not the one: "tile 12_34" → "tile", "skin:brick" → "skin")
        const std::string name = o ? o->name.substr(0, o->name.find_first_of(" :")) : std::string("(unnamed)");
        auto& e = (*r.info.byName)[which + name];
        e.first++;
        if (mode == GL_TRIANGLES) e.second += it.count / 3 * instances;
      }
    }
    if (mode == GL_TRIANGLES) r.info.triangles += it.count / 3 * instances;
    else if (mode == GL_POINTS) r.info.points += it.count * instances;
    else r.info.lines += (mode == GL_LINES ? it.count / 2 : std::max(0, it.count - 1)) * instances;
  }

  /*
   * Sorted Draw Loop, Consecutive-Material Fast Path & Callback Safety (`drawItems`):
   * - `Renderer::render()` pre-resolves `it.program` and sorts `opaque` by
   *   `(renderOrder, alphaTest, program->id, baseTextureId, material->id, z, object->id, seq)`
   *   (and `transparent` back-to-front by `(renderOrder, -z, object->id, seq)`).
   * - Uniform and GL-state deduplication cascades across three scopes:
   *   1. Per-pass program stamp (`p.frameStamp != frameStamp`): uploads frame/light/shadow
   *      uniforms once per program per `render()` pass and clears `p.materialId = 0`.
   *   2. Per-material stamp (`p.materialId != m.id || p.materialStamp != frameStamp`): uploads
   *      material and custom uniforms (each `Slot` further deduplicates via `memcmp`).
   *   3. Consecutive-material fast path (`sameMatConsecutive`): when `!hasBefore` and both
   *      `lastProg == &p` and `lastMat == &m` match, skips `bindMaterialTextures()` and all
   *      four material state setters (`setBlend`, `setDepth`, `setColorWrite`, `setPolygonOffset`).
   * - Callback contract: `onBeforeRender` sets `hasBefore = true` to force full material/texture/
   *   state re-upload after hook mutations (e.g. dynamic opacity or viewport height); `onAfterRender`
   *   clears `p.materialId`, `lastProg`, and `lastMat` so restored state never leaks forward.
   *   Raw GL calls inside callbacks are not auto-reset; use `Renderer` APIs if changing targets.
   */
  void drawItems(std::vector<Item>& items, Camera& camera, int targetHeight) {
    const bool overdraw = r.debug.mode == RenderDebugMode::Overdraw;
    const Program* lastProg = nullptr;
    const Material* lastMat = nullptr;
    for (Item& it : items) {
      Object3D& o = *it.object;
      Material& m = *it.material;
      Program& p = *it.program;
      if (!p.ok) continue;
      const bool hasBefore = static_cast<bool>(o.onBeforeRender) || static_cast<bool>(m.onBeforeRender);
      if (o.onBeforeRender) o.onBeforeRender(r, *scene, camera);
      if (m.onBeforeRender) m.onBeforeRender(r, *scene, camera);
      useProgram(p);
      if (p.frameStamp != frameStamp) {
        p.frameStamp = frameStamp;
        p.materialId = 0;
        setFrameUniforms(p);
        r.perfStats.frameUniformPasses++;
      } else {
        r.perfStats.frameUniformSkips++;
      }
      const bool sameMatConsecutive = (!hasBefore && lastProg == &p && lastMat == &m && p.materialId == m.id && p.materialStamp == frameStamp);
      if (hasBefore || p.materialId != m.id || p.materialStamp != frameStamp) {
        p.materialId = m.id;
        p.materialStamp = frameStamp;
        setMaterialUniforms(p, m, targetHeight);
        r.perfStats.materialUniformPasses++;
      } else {
        r.perfStats.materialUniformSkips++;
      }
      if (!sameMatConsecutive) {
        bindMaterialTextures(p, m);
        if (!overdraw) {
          setBlend(m.blending, m.transparent);
          setDepth(m.depthTest, m.depthWrite);
          setColorWrite(m.colorWrite);
          setPolygonOffset(m.polygonOffset, m.polygonOffsetFactor, m.polygonOffsetUnits);
        }
      } else if (!overdraw) {
        r.perfStats.stateSkips += 4;
      }
      setObjectUniforms(p, o);
      const bool mirrored = (o.type == ObjectType::Mesh || o.type == ObjectType::SkinnedMesh || o.type == ObjectType::InstancedMesh) && isMirrored3x3(o.matrixWorld);
      if (!overdraw) setSide(m.side, mirrored);
      if (p.boneTextureUnit >= 0 && o.type == ObjectType::SkinnedMesh) {
        auto& sm = static_cast<SkinnedMesh&>(o);
        if (sm.skeleton && sm.skeleton->boneTexture) useTexture(p.boneTextureUnit, *sm.skeleton->boneTexture);
      }
      useGeometry(*it.geometry, it.object, p);
      GLenum mode = o.type == ObjectType::Points ? GL_POINTS : o.type == ObjectType::LineSegments ? GL_LINES : o.type == ObjectType::Line ? GL_LINE_STRIP : GL_TRIANGLES;
      drawCall(it, mode);
      if (o.onAfterRender) {
        o.onAfterRender(r, *scene, camera);
        p.materialId = 0;
        lastProg = nullptr;
        lastMat = nullptr;
      } else {
        lastProg = &p;
        lastMat = &m;
      }
    }
  }

  // --- the shadow map ------------------------------------------------------------------------
  void renderShadow(Light& light, const Camera& viewCamera) {
    (void)viewCamera;
    Light::Shadow& sh = light.shadow;
    if (!sh.camera) return;
    // Cache GL_MAX_TEXTURE_SIZE once per GL context (avoid synchronous glGetIntegerv every frame)
    int size = std::min(std::max(16, static_cast<int>(sh.mapSize.x)), cachedMaxTextureSize());
    if (!sh.map) {
      sh.map = std::make_shared<RenderTarget>(size, size, false);
      sh.needsUpdate = true;
    } else if (sh.map->width != size) {
      sh.map->setSize(size, size);
      sh.needsUpdate = true;
    }
    // three.js LightShadow.updateMatrices: the shadow camera stands at the light and looks at its target
    Camera& cam = *sh.camera;
    Vector3 lp = worldPositionOf(light);
    Vector3 tp = light.target ? worldPositionOf(*light.target) : Vector3(0, 0, 0);
    Vector3 lightDir = lp.clone().sub(tp);
    if (lightDir.lengthSq() > 1e-12) lightDir.normalize();
    else lightDir.set(0, 1, 0);
    const double orthoSpan = std::abs(cam.right - cam.left);

    const uint32_t ctxGen = gpu::contextGeneration();
    auto cacheIt = shadowDrawnOnce.find(&light);
    const bool hasValidCache = (sh.map && sh.map->texture && cacheIt != shadowDrawnOnce.end() && cacheIt->second.contextGen == ctxGen);

    if (!sh.autoUpdate && !sh.needsUpdate) {
      if (hasValidCache) sh.matrix.copy(shiftOriginMatrix(cacheIt->second.lastWorldShadowMatrix));
      return;
    }

    // --- 2.6 lane perf / 3.0.0: mirrors and skipped shadowMap.every frames reuse the previous map
    //     and frozen lastWorldShadowMatrix even while moving (except jump > 12 m / scene change / needsUpdate) ---
    const bool isPrimary = !r.getRenderTarget() || r.primaryPassTarget;
    if (!sh.needsUpdate && hasValidCache) {
      ShadowCache& last = cacheIt->second;
      if (!isPrimary && r.shadowMap.targetsReuse) {
        sh.matrix.copy(shiftOriginMatrix(last.lastWorldShadowMatrix));
        return;
      }
      if (isPrimary && r.shadowMap.every > 1 && last.skipped + 1 < r.shadowMap.every) {
        const bool jumped = (tp.distanceTo(last.lastTarget) > 12.0) ||
                            (cameraPosition.distanceTo(last.lastCamPos) > 12.0) ||
                            (lightDir.dot(last.lastLightDir) < 0.999) ||
                            (std::abs(orthoSpan - last.lastOrthoSpan) > 0.5) ||
                            (last.lastScene != scene);
        if (!jumped) {
          last.skipped++;
          sh.matrix.copy(shiftOriginMatrix(last.lastWorldShadowMatrix));
          return;
        }
      }
    }

    cam.position.copy(lp);
    cam.lookAt(tp);
    cam.updateMatrixWorld();
    Matrix4 psWorld;
    psWorld.multiplyMatrices(cam.projectionMatrix, cam.matrixWorldInverse);
    Matrix4 psRel = shiftOriginMatrix(psWorld);
    Matrix4 bias;
    bias.set(0.5, 0, 0, 0.5, 0, 0.5, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0, 1);
    Matrix4 worldShadowMatrix;
    worldShadowMatrix.multiplyMatrices(bias, psWorld);
    sh.matrix.multiplyMatrices(bias, psRel);
    if (isPrimary) {
      shadowDrawnOnce[&light] = ShadowCache{worldShadowMatrix, tp, cameraPosition, lightDir, orthoSpan, scene, 0, ctxGen};
      r.info.shadowDrawn = true;
    }
    // --- lane perf: end ---
    sh.needsUpdate = false;

    Frustum sf;
    sf.setFromProjectionMatrix(psWorld);
    // On outdoor world directional shadow maps (orthoSpan >= 60 m), cull sub-texel (<0.35 m) and
    // distant small (<2.2 m beyond 68 m) non-instanced casters to slash city shadow-pass overhead.
    const bool worldShadowCull = orthoSpan >= 60.0;
    // Collect casters visible in the shadow frustum and sort by (program/alphaTest, material->id) to minimize shader switches
    shadowDraw.clear();
    for (const Item& it : casters) {
      Object3D& o = *it.object;
      const bool instanced = o.type == ObjectType::InstancedMesh;
      if (o.frustumCulled || (worldShadowCull && !instanced)) {
        Sphere s;
        bool hasInstSphere = false;
        if (!worldSphere(o, *it.geometry, s, hasInstSphere)) continue;
        if (o.frustumCulled && !sf.intersectsSphere(s)) continue;
        if (worldShadowCull && !instanced) {
          if (s.radius < 0.35) continue;
          if (s.radius < 2.2) {
            const double dx = s.center.x - cameraPosition.x;
            const double dz = s.center.z - cameraPosition.z;
            if (dx * dx + dz * dz > 68.0 * 68.0) continue;
          }
        }
      }
      Material& m = *it.material;
      const bool alphaMap = m.map != nullptr && m.alphaTest > 0 && it.geometry->uvRaw() != nullptr;
      const bool skinned = o.type == ObjectType::SkinnedMesh && static_cast<SkinnedMesh&>(o).skeleton != nullptr &&
                           static_cast<SkinnedMesh&>(o).skeleton->boneTexture != nullptr &&
                           it.geometry->getAttribute("skinIndex") != nullptr && it.geometry->getAttribute("skinWeight") != nullptr;
      Item entry = it;
      entry.renderOrder = (alphaMap ? 2 : 0) | (instanced ? 1 : 0) | (skinned ? 4 : 0);
      shadowDraw.push_back(entry);
    }
    std::sort(shadowDraw.begin(), shadowDraw.end(), [](const Item& a, const Item& b) {
      if (a.renderOrder != b.renderOrder) return a.renderOrder < b.renderOrder;
      if (a.material->id != b.material->id) return a.material->id < b.material->id;
      return a.object->id < b.object->id;
    });

    setupTarget(*sh.map, true);
    bindFramebuffer(sh.map->gpuFbo);
    setViewportGl(0, 0, size, size);
    setScissorGl(false, 0, 0, 0, 0);
    setDepth(true, true);
    setColorWrite(false);
    setBlend(Blending::None, false);
    setPolygonOffset(false, 0, 0);
    glClear(GL_DEPTH_BUFFER_BIT);
    Program* lastDepthProg = nullptr;
    uint32_t lastAlphaMatId = 0;
    uint32_t lightUploadedMask = 0;
    for (Item& it : shadowDraw) {
      Object3D& o = *it.object;
      Material& m = *it.material;
      const bool instanced = (it.renderOrder & 1) != 0;
      const bool map = (it.renderOrder & 2) != 0;
      const bool skin = (it.renderOrder & 4) != 0;
      Program& p = *depthProgram(instanced, map, skin);
      if (!p.ok) continue;
      useProgram(p);
      const uint32_t pbit = 1u << static_cast<uint32_t>(it.renderOrder);
      if ((lightUploadedMask & pbit) == 0 || lastDepthProg != &p) {
        if ((lightUploadedMask & pbit) == 0) {
          for (Slot& s : p.frame)
            if (s.kind == U::LightMatrix) setMat4(s, psRel);
          lightUploadedMask |= pbit;
        }
        lastDepthProg = &p;
        lastAlphaMatId = 0;
      }
      for (Slot& s : p.object) {
        if (s.kind == U::ModelMatrix) setMat4(s, (originX != 0.0 || originZ != 0.0) ? relativeModel(o.matrixWorld) : o.matrixWorld);
        else if (skin && s.kind == U::BindMatrix) setMat4(s, static_cast<SkinnedMesh&>(o).bindMatrix);
        else if (skin && s.kind == U::BindMatrixInverse) setMat4(s, static_cast<SkinnedMesh&>(o).bindMatrixInverse);
      }
      if (skin && p.boneTextureUnit >= 0) {
        auto& sm = static_cast<SkinnedMesh&>(o);
        if (sm.skeleton && sm.skeleton->boneTexture) useTexture(p.boneTextureUnit, *sm.skeleton->boneTexture);
      }
      if (map && lastAlphaMatId != m.id) {
        lastAlphaMatId = m.id;
        for (Slot& s : p.material) {
          if (s.kind == U::Map) useTexture(0, *m.map);
          else if (s.kind == U::AlphaTest) setUniform1f(s, static_cast<GLfloat>(m.alphaTest));
        }
      }
      // three.js: the back of a front-sided material is what is drawn into the shadow map
      Side side = m.shadowSide ? *m.shadowSide : (m.side == Side::Front ? Side::Back : m.side == Side::Back ? Side::Front : Side::Double);
      setSide(side, isMirrored3x3(o.matrixWorld));
      useGeometry(*it.geometry, it.object, p);
      BufferGeometry& g = *it.geometry;
      const BufferAttribute* posRaw = g.index ? nullptr : g.positionRaw();
      int total = g.index ? static_cast<int>(g.index->count()) : (posRaw ? static_cast<int>(posRaw->count()) : 0);
      it.start = std::max(0, g.drawRange.start);
      it.count = (g.drawRange.count == INT_MAX ? total : std::min(total, g.drawRange.start + g.drawRange.count)) - it.start;
      if (g.renderCount != INT_MAX) it.count = std::min(it.count, std::max(0, g.renderCount));   // (2.6 lane perf)
      if (it.count > 0) drawCall(it, GL_TRIANGLES);
    }
    setColorWrite(true);
  }
};

// ---------------------------------------------------------------------------
// The renderer
// ---------------------------------------------------------------------------

Renderer::Renderer() : d_(std::make_unique<Impl>(*this)) {}
Renderer::~Renderer() = default;

bool Renderer::init() {
  available_ = plat::gl::hasContext();
  if (!available_) return false;
  d_->ensureContext();
  d_->resetState();
  d_->setDepth(true, true);
  d_->setDepthFunc(GL_LEQUAL);
  d_->setUnpackAlignment(1);
  // the quad every sprite is drawn with (three.js Sprite: -0.5 … 0.5, two triangles)
  auto quad = std::make_shared<BufferGeometry>();
  quad->setAttribute("position", attr(std::vector<float>{-0.5f, -0.5f, 0, 0.5f, -0.5f, 0, 0.5f, 0.5f, 0, -0.5f, 0.5f, 0}, 3));
  quad->setAttribute("uv", attr(std::vector<float>{0, 0, 1, 0, 1, 1, 0, 1}, 2));
  quad->setIndex(std::vector<uint32_t>{0, 1, 2, 0, 2, 3});
  d_->spriteQuad = quad;
  return true;
}

void Renderer::setSize(int width, int height) {
  width_ = std::max(1, width);
  height_ = std::max(1, height);
  // (as three.js: a new size is a new viewport – one set before, "the whole picture" of a mirror's or panorama's
  //  restoring, is in the old size's pixels and would leave the picture in a corner of the new one)
  d_->viewportSet = false;
  if (available_) {
    plat::gl::resizeDrawingBuffer(bufferWidth(), bufferHeight());
    d_->resetState();   // (the host may have bound things of its own meanwhile)
  }
}

void Renderer::setPixelRatio(double ratio) {
  pixelRatio_ = ratio > 0 ? ratio : 1;
  d_->viewportSet = false;
  if (available_) {
    plat::gl::resizeDrawingBuffer(bufferWidth(), bufferHeight());
    d_->resetState();
  }
}

int Renderer::bufferWidth() const { return std::max(1, static_cast<int>(std::floor(width_ * pixelRatio_))); }
int Renderer::bufferHeight() const { return std::max(1, static_cast<int>(std::floor(height_ * pixelRatio_))); }

void Renderer::setRenderTarget(const RenderTargetPtr& target) {
  if (target_ != target) {
    target_ = target;
    if (available_) d_->resetState();
  }
}

// (in CSS pixels, as three.js: multiplied by the pixel ratio and rounded for the drawing buffer)
void Renderer::setViewport(int x, int y, int width, int height) {
  d_->viewportSet = true;
  d_->vp[0] = static_cast<int>(std::lround(x * pixelRatio_));
  d_->vp[1] = static_cast<int>(std::lround(y * pixelRatio_));
  d_->vp[2] = static_cast<int>(std::lround(width * pixelRatio_));
  d_->vp[3] = static_cast<int>(std::lround(height * pixelRatio_));
}
void Renderer::resetViewport() { d_->viewportSet = false; }
Vector4& Renderer::getCurrentViewport(Vector4& target) const {
  if (target_) target.set(0, 0, target_->width, target_->height);
  else if (d_->viewportSet) target.set(d_->vp[0], d_->vp[1], d_->vp[2], d_->vp[3]);
  else target.set(0, 0, bufferWidth(), bufferHeight());
  return target;
}
void Renderer::setScissor(int x, int y, int width, int height) {
  d_->scissor[0] = static_cast<int>(std::lround(x * pixelRatio_));
  d_->scissor[1] = static_cast<int>(std::lround(y * pixelRatio_));
  d_->scissor[2] = static_cast<int>(std::lround(width * pixelRatio_));
  d_->scissor[3] = static_cast<int>(std::lround(height * pixelRatio_));
}
void Renderer::setScissorTest(bool on) { d_->scissorTest = on; }

void Renderer::setClearColor(const Color& color, double alpha) {
  d_->clearColor = color;
  d_->clearAlpha = alpha;
}

void Renderer::setWorldOrigin(double x, double z) {
  const double ox = std::isfinite(x) ? std::floor(x / 500.0) * 500.0 : 0.0;
  const double oz = std::isfinite(z) ? std::floor(z / 500.0) * 500.0 : 0.0;
  d_->explicitOriginX = ox;
  d_->explicitOriginZ = oz;
  d_->originX = ox;
  d_->originZ = oz;
  d_->hasExplicitOrigin = true;
}

void Renderer::clearWorldOrigin() {
  d_->hasExplicitOrigin = false;
}

std::pair<double, double> Renderer::worldOrigin() const {
  return {d_->originX, d_->originZ};
}
Color Renderer::getClearColor() const { return d_->clearColor; }
double Renderer::getClearAlpha() const { return d_->clearAlpha; }
int Renderer::maxTextureSize() {
  if (!available_) return 4096;
  return d_->cachedMaxTextureSize();
}

void Renderer::clear(bool color, bool depth) {
  if (!available_) return;
  int w = 0, h = 0;
  d_->bindTarget(w, h);
  d_->setScissorGl(d_->scissorTest, d_->scissor[0], d_->scissor[1], d_->scissor[2], d_->scissor[3]);
  const Color& c = d_->scene && d_->scene->background ? *d_->scene->background : d_->clearColor;
  // (as three.js: the colour is given in the output's colour space)
  if (!target_)
    d_->setClearColorGl(static_cast<GLfloat>(linearToSrgb(c.r)), static_cast<GLfloat>(linearToSrgb(c.g)), static_cast<GLfloat>(linearToSrgb(c.b)),
                        static_cast<GLfloat>(d_->clearAlpha));
  else
    d_->setClearColorGl(static_cast<GLfloat>(c.r), static_cast<GLfloat>(c.g), static_cast<GLfloat>(c.b), static_cast<GLfloat>(d_->clearAlpha));
  d_->setDepth(true, true);
  d_->setColorWrite(true);
  glClear((color ? GL_COLOR_BUFFER_BIT : 0u) | (depth ? GL_DEPTH_BUFFER_BIT : 0u));
}

void Renderer::render(Scene& scene, Camera& camera) {
  if (!available_) return;
  Impl& d = *d_;
  d.ensureContext();
  d.freeReleased();
  // Reset renderer-side GL state cache cleanly at pass start so external GL calls never desync.
  d.resetState();
  const bool isPrimary = !target_ || primaryPassTarget;
  if (info.autoReset && isPrimary) {
    info.reset();
    // (2.6 lane perf: what the mirrors and other targets took for this picture)
    info.offscreen = d.offscreen;
    d.offscreen = Info::Pass{};
  }
  d.scene = &scene;
  d.frameStamp++;
  d.itemSeq = 0;
  if (isPrimary) {
    d.texUploadsThisFrame = 0;
    d.texUploadBytesThisFrame = 0;
  }

  const auto clock = [] { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
  const double tWalk = clock();
  if (!skipMatrixUpdate && scene.matrixWorldAutoUpdate) scene.updateMatrixWorld();
  if (!camera.parent && camera.matrixWorldAutoUpdate) camera.updateMatrixWorld();
  if (isPrimary) info.matricesMs = clock() - tWalk;   // (2.6 lane perf)
  d.viewMatrix = camera.matrixWorldInverse;
  d.projectionMatrix = camera.projectionMatrix;
  d.cameraPosition.setFromMatrixPosition(camera.matrixWorld);
  // 500 m-snapped camera-relative floating origin keeps GPU float32 precision crisp across all of Germany (±442 km).
  if (d.hasExplicitOrigin && std::isfinite(d.cameraPosition.x) && std::isfinite(d.cameraPosition.z) &&
      std::abs(d.cameraPosition.x - d.explicitOriginX) <= 1000.0 &&
      std::abs(d.cameraPosition.z - d.explicitOriginZ) <= 1000.0) {
    d.originX = d.explicitOriginX;
    d.originZ = d.explicitOriginZ;
  } else {
    d.originX = std::isfinite(d.cameraPosition.x) ? std::floor(d.cameraPosition.x / 500.0) * 500.0 : 0.0;
    d.originZ = std::isfinite(d.cameraPosition.z) ? std::floor(d.cameraPosition.z / 500.0) * 500.0 : 0.0;
  }
  d.cameraPositionRel.set(d.cameraPosition.x - d.originX, d.cameraPosition.y, d.cameraPosition.z - d.originZ);
  d.viewRel = d.shiftOriginMatrix(d.viewMatrix);
  d.cameraOrtho = !camera.isPerspective;
  d.debugNear = camera.isPerspective ? std::max(camera.near, 0.01) : 0.1;
  d.debugFar = camera.isPerspective ? std::max(camera.far, d.debugNear + 0.1) : 2000.0;
  d.projScreen.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  d.frustum.setFromProjectionMatrix(d.projScreen);

  // what there is to draw, and by which lights
  d.opaque.clear();
  d.transparent.clear();
  d.casters.clear();
  d.lights.clear();
  const double tProject = clock();
  const bool needCasters = shadowMap.enabled && !debug.disableShadows && (isPrimary || !shadowMap.targetsReuse);
  d.project(scene, camera, needCasters);
  if (isPrimary) info.projectMs = clock() - tProject;   // (2.6 lane perf)
  // (the lights that cast a shadow come first, as three.js sorts them)
  std::stable_sort(d.lights.dir.begin(), d.lights.dir.end(), [](const Light* a, const Light* b) { return a->castShadow && !b->castShadow; });
  d.lights.dirShadows = 0;
  if (shadowMap.enabled && !debug.disableShadows)
    for (Light* l : d.lights.dir)
      if (l->castShadow && l->shadow.camera) d.lights.dirShadows++;
  // (one shadow map is drawn: the sun's)
  if (d.lights.dirShadows > 1) d.lights.dirShadows = 1;

  // (shadowMap.autoUpdate false: the map of the last picture is used again – a second view of the same frame)
  d.pass = isPrimary ? &info.shadow : &d.offscreen;
  if (d.lights.dirShadows > 0) {
    if (shadowMap.autoUpdate || !d.lights.dir[0]->shadow.map) d.renderShadow(*d.lights.dir[0], camera);
    else d.syncCachedShadowMatrix(*d.lights.dir[0]);
  }
  d.pass = isPrimary ? &info.main : &d.offscreen;

  int w = 0, h = 0;
  d.bindTarget(w, h);
  if (d.viewportSet && !target_) d.setViewportGl(d.vp[0], d.vp[1], d.vp[2], d.vp[3]);
  else d.setViewportGl(0, 0, w, h);
  if (autoClear) clear(true, true);
  else d.setScissorGl(d.scissorTest, d.scissor[0], d.scissor[1], d.scissor[2], d.scissor[3]);

  d.prepareFrameLights();

  // Resolve each item's shader program, then sort opaque draws by (programId, baseTextureId, materialId)
  // to maximize GL state/texture/uniform cache hits while preserving front-to-back order within each material.
  for (Item& it : d.opaque) it.program = d.programFor(*it.material, *it.object, *it.geometry);
  for (Item& it : d.transparent) it.program = d.programFor(*it.material, *it.object, *it.geometry);
  if (opaqueFrontToBack)
    std::sort(d.opaque.begin(), d.opaque.end(), [](const Item& a, const Item& b) {
      if (a.renderOrder != b.renderOrder) return a.renderOrder < b.renderOrder;
      const bool aa = a.material->alphaTest > 0;
      const bool ba = b.material->alphaTest > 0;
      if (aa != ba) return !aa;
      if (a.program->id != b.program->id) return a.program->id < b.program->id;
      const uint32_t atex = a.material->map ? a.material->map->id : 0u;
      const uint32_t btex = b.material->map ? b.material->map->id : 0u;
      if (atex != btex) return atex < btex;
      if (a.material->id != b.material->id) return a.material->id < b.material->id;
      if (a.z != b.z) return a.z < b.z;
      if (a.object->id != b.object->id) return a.object->id < b.object->id;
      return a.seq < b.seq;
    });
  else
    std::sort(d.opaque.begin(), d.opaque.end(), [](const Item& a, const Item& b) {
      if (a.renderOrder != b.renderOrder) return a.renderOrder < b.renderOrder;
      if (a.program->id != b.program->id) return a.program->id < b.program->id;
      const uint32_t atex = a.material->map ? a.material->map->id : 0u;
      const uint32_t btex = b.material->map ? b.material->map->id : 0u;
      if (atex != btex) return atex < btex;
      if (a.material->id != b.material->id) return a.material->id < b.material->id;
      if (a.z != b.z) return a.z < b.z;
      if (a.object->id != b.object->id) return a.object->id < b.object->id;
      return a.seq < b.seq;
    });
  std::sort(d.transparent.begin(), d.transparent.end(), [](const Item& a, const Item& b) {
    if (a.renderOrder != b.renderOrder) return a.renderOrder < b.renderOrder;
    if (a.z != b.z) return a.z > b.z;
    if (a.object->id != b.object->id) return a.object->id < b.object->id;
    return a.seq < b.seq;
  });

  // (what a PointsMaterial's size is measured against: the picture's height as three.js takes it)
  int th = target_ ? h : height_;
  if (debug.mode == RenderDebugMode::Overdraw) {
    glEnable(GL_BLEND);
    glBlendEquation(GL_FUNC_ADD);
    glBlendFunc(GL_ONE, GL_ONE);
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDisable(GL_CULL_FACE);
    d.curBlend = static_cast<int>(Blending::Additive);
    d.curBlendEq = GL_FUNC_ADD;
    d.curDepthTest = 0;
    d.curDepthWrite = 0;
    d.curCull = 0;
  }
  d.drawItems(d.opaque, camera, th);
  d.drawItems(d.transparent, camera, th);
  if (debug.mode == RenderDebugMode::Overdraw) {
    glDisable(GL_BLEND);
    d.resetState();
  }
  d.pass = nullptr;

  // (leave the state as the next clear expects it)
  d.setDepth(true, true);
  d.setColorWrite(true);
  if (target_) d.generateTargetMipmaps(*target_);
}

void Renderer::renderFullscreen(const MaterialPtr& material, const RenderTargetPtr& target) {
  if (!available_ || !material) return;
  Impl& d = *d_;
  d.ensureContext();
  d.freeReleased();
  d.resetState();

  const RenderTargetPtr prevTarget = target_;
  target_ = target;
  int w = 0, h = 0;
  d.bindTarget(w, h);
  d.setViewportGl(0, 0, w, h);
  d.setScissorGl(false, 0, 0, 0, 0);
  d.setDepth(false, false);
  d.setColorWrite(material->colorWrite);
  d.setSide(Side::Double, false);
  d.setBlend(material->blending, material->transparent);
  d.setPolygonOffset(false, 0, 0);

  Program* prog = d.fullscreenProgramFor(*material);
  if (prog && prog->ok) {
    d.useProgram(*prog);
    d.frameStamp++;
    d.setFrameUniforms(*prog);
    d.setMaterialUniforms(*prog, *material, h);
    d.bindMaterialTextures(*prog, *material);
    d.ensureFullscreenTri();
    d.bindVao(d.fullscreenVao);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    if (!target_ || primaryPassTarget) {
      info.calls++;
      info.triangles++;
      info.main.calls++;
      info.main.triangles++;
    } else {
      d.offscreen.calls++;
      d.offscreen.triangles++;
    }
  }
  if (target_) d.generateTargetMipmaps(*target_);
  target_ = prevTarget;
  d.setDepth(true, true);
  d.setColorWrite(true);
  d.resetState();
}

bool Renderer::copyColorDepth(const RenderTargetPtr& dst, const RenderTargetPtr& src) {
  if (!available_ || !dst) return false;
  Impl& d = *d_;
  d.ensureContext();
  d.freeReleased();
  dst->depthTexture = true;
  d.setupTarget(*dst, false);
  if (!dst->gpuFbo) return false;

  GLuint srcFbo = 0;
  int srcW = 0, srcH = 0;
  if (src) {
    d.setupTarget(*src, false);
    srcFbo = src->gpuFbo;
    srcW = src->width;
    srcH = src->height;
  } else {
    srcFbo = plat::gl::screenFramebuffer();
    srcW = bufferWidth();
    srcH = bufferHeight();
  }
  if (srcW <= 0 || srcH <= 0 || dst->width <= 0 || dst->height <= 0) return false;

  while (glGetError() != GL_NO_ERROR) {}
  glDisable(GL_SCISSOR_TEST);
  d.curScissorTest = 0;
  glBindFramebuffer(GL_READ_FRAMEBUFFER, srcFbo);
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, dst->gpuFbo);
  glReadBuffer(srcFbo == 0 ? GL_BACK : GL_COLOR_ATTACHMENT0);
  const GLenum drawAtt = GL_COLOR_ATTACHMENT0;
  glDrawBuffers(1, &drawAtt);
  glBlitFramebuffer(0, 0, srcW, srcH, 0, 0, dst->width, dst->height, GL_COLOR_BUFFER_BIT, GL_LINEAR);
  const GLenum colorErr = glGetError();
  glBlitFramebuffer(0, 0, srcW, srcH, 0, 0, dst->width, dst->height, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
  while (glGetError() != GL_NO_ERROR) {}
  if (dst->generateMipmaps) d.generateTargetMipmaps(*dst);
  glBindFramebuffer(GL_FRAMEBUFFER, target_ ? target_->gpuFbo : plat::gl::screenFramebuffer());
  d.resetState();
  return colorErr == GL_NO_ERROR;
}

void Renderer::compile(Scene& scene, Camera& camera) {
  if (!available_) return;
  Impl& d = *d_;
  d.scene = &scene;
  if (scene.matrixWorldAutoUpdate) scene.updateMatrixWorld();
  if (!camera.parent) camera.updateMatrixWorld();
  d.projScreen.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  d.frustum.setFromProjectionMatrix(d.projScreen);
  d.opaque.clear();
  d.transparent.clear();
  d.casters.clear();
  d.lights.clear();
  d.project(scene, camera, false);
  d.lights.dirShadows = 0;
  if (shadowMap.enabled && !debug.disableShadows)
    for (Light* l : d.lights.dir)
      if (l->castShadow && l->shadow.camera) d.lights.dirShadows = 1;
  for (Item& it : d.opaque) d.programFor(*it.material, *it.object, *it.geometry);
  for (Item& it : d.transparent) d.programFor(*it.material, *it.object, *it.geometry);
}

void Renderer::initTexture(Texture& texture) {
  if (available_) d_->useTexture(0, texture);
}

int Renderer::getMaxAnisotropy() {
  if (!available_) return 1;
  if (d_->maxAnisotropy < 0) {
    d_->maxAnisotropy = 1;
    const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
    if (ext && std::strstr(ext, "texture_filter_anisotropic")) {
      GLfloat v = 1;
      glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &v);
      d_->maxAnisotropy = static_cast<int>(v);
    }
  }
  return d_->maxAnisotropy;
}

void Renderer::readPixels(int x, int y, int width, int height, uint8_t* out) {
  if (!available_) return;
  int w = 0, h = 0;
  d_->bindTarget(w, h);
  // Ensure all prior FBO passes and driver aux/CCS resolves (e.g. Mesa Intel iris on large
  // surfaceless-EGL FBOs) are completely retired before CPU readback to prevent stale-tile glitches.
  glFinish();
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(x, y, width, height, GL_RGBA, GL_UNSIGNED_BYTE, out);
}

void Renderer::copyFramebufferToTexture(Texture& texture, int x, int y) {
  if (!available_) return;
  int w = 0, h = 0;
  d_->bindTarget(w, h);
  Impl::current(texture);
  if (!texture.gpu) {
    GLuint id = 0;
    glGenTextures(1, &id);
    texture.gpu = id;
    texture.gpuW = 0;
    texture.gpuH = 0;
    texture.gpuInternalFormat = 0;
    texture.gpuParamsSet = false;
    texture.gpuParamsHash = 0;
    info.textures++;
  }
  d_->bindTexture(0, texture.gpu, GL_TEXTURE_2D, true);
  int tw = texture.width > 0 ? texture.width : w, th = texture.height > 0 ? texture.height : h;
  if (texture.gpuW == tw && texture.gpuH == th && texture.gpuInternalFormat == GL_RGBA8) {
    glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, x, y, tw, th);
    perfStats.texSubImageUploads++;
  } else {
    glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, x, y, tw, th, 0);
    texture.gpuW = tw;
    texture.gpuH = th;
    texture.gpuInternalFormat = GL_RGBA8;
    perfStats.texAllocations++;
  }
  texture.width = tw;
  texture.height = th;
  texture.isRenderTarget = true;
  const bool mips = texture.generateMipmaps && usesMipmaps(texture.minFilter);
  const Filter mn = mips ? texture.minFilter : Filter::Linear;
  const uint32_t paramsHash = 0x80000000u | (static_cast<uint32_t>(mn) & 7u);
  if (!texture.gpuParamsSet || texture.gpuParamsHash != paramsHash) {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, static_cast<GLint>(glFilter(mn)));
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    texture.gpuParamsSet = true;
    texture.gpuParamsHash = paramsHash;
  }
  if (mips) glGenerateMipmap(GL_TEXTURE_2D);
}

#else  // no OpenGL in this build: the renderer is there and draws nothing

struct Renderer::Impl {};
Renderer::Renderer() = default;
Renderer::~Renderer() = default;
bool Renderer::init() { return false; }
void Renderer::setSize(int width, int height) {
  width_ = width;
  height_ = height;
}
void Renderer::setPixelRatio(double ratio) { pixelRatio_ = ratio; }
int Renderer::bufferWidth() const { return static_cast<int>(width_ * pixelRatio_); }
int Renderer::bufferHeight() const { return static_cast<int>(height_ * pixelRatio_); }
void Renderer::render(Scene&, Camera&) {}
void Renderer::setRenderTarget(const RenderTargetPtr& target) {
  if (target_ != target) {
    target_ = target;
    if (available_) d_->resetState();
  }
}
void Renderer::setViewport(int, int, int, int) {}
void Renderer::resetViewport() {}
Vector4& Renderer::getCurrentViewport(Vector4& target) const {
  target.set(0, 0, bufferWidth(), bufferHeight());
  return target;
}
void Renderer::setScissor(int, int, int, int) {}
void Renderer::setScissorTest(bool) {}
void Renderer::clear(bool, bool) {}
void Renderer::setClearColor(const Color&, double) {}
Color Renderer::getClearColor() const { return Color(0, 0, 0); }
double Renderer::getClearAlpha() const { return 1; }
int Renderer::maxTextureSize() { return 4096; }
int Renderer::getMaxAnisotropy() { return 1; }
void Renderer::compile(Scene&, Camera&) {}
void Renderer::initTexture(Texture&) {}
void Renderer::readPixels(int, int, int, int, uint8_t*) {}
void Renderer::copyFramebufferToTexture(Texture&, int, int) {}
void Renderer::renderFullscreen(const MaterialPtr&, const RenderTargetPtr&) {}
bool Renderer::copyColorDepth(const RenderTargetPtr&, const RenderTargetPtr&) { return false; }

#endif

}  // namespace fs
