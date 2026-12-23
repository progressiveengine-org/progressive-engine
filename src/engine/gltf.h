// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file gltf.h
 * @brief Standalone glTF 2.0 / GLB 2.0 parser, packer, rebuilder, decimator, and scene-graph builder.
 *
 * Implements two complementary asset pipelines against the Khronos glTF 2.0 specification
 * (https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html):
 *
 * ### 1. Static Flattened Pipeline (Editor Imports, Landmarks, Props, Poly Haven)
 *
 *     .gltf + .bin + images ──► packGlb() ──► self-contained .glb
 *     .glb ──► rebuildGlb() (texture downscale) / decimateGlb() (triangle reduction)
 *     .glb / .gltf ──► parseGlb() / parseGltf() ──► gltf::Model (node transforms baked)
 *     gltf::Model ──► buildObject(model, maker) ──► Group of Meshes + async Texture decode
 *
 * ### 2. Articulated Hierarchical Pipeline (Vehicles, Cranes, Humans, Cutaways)
 *
 *     .glb ──► parseGlbHierarchy() ──► gltf::HierarchyModel (mesh-local prims + Node tree)
 *     HierarchyModel ──► buildHierarchy(model, maker) ──► BuiltHierarchy (root, O(1) nodes map)
 *     BuiltHierarchy ──► cloneHierarchy(src, cloneMat) ──► per-instance clone sharing GPU buffers
 *
 * ### Consumers Across the Codebase
 * - **Articulated 3D streaming (`src/render/`)**: `vehiclestream.cpp` / `vehiclestream.h`
 *   (`parseGlbHierarchy`, `buildHierarchy`, `cloneHierarchy`, `mapTexture`), `expvehicle.h`,
 *   `people.cpp`, `cabincrew.h`, `drivetrainview.h`.
 * - **Static 3D world assets (`src/render/`)**: `assetmodels.cpp`, `landmarks.cpp`,
 *   `racetrack.cpp`, `offroad.cpp` (`parseGlb`, `buildObject`, `mapTexture`).
 * - **World Editor import & reduction (`src/editor/tools/`)**: `asset_import.cpp`,
 *   `polyhaven.cpp`, `phworld.cpp`, `surface.cpp` (`packGlb`, `rebuildGlb`, `decimateGlb`,
 *   `picturePixels`, `imageSize`, `imageMime`).
 *
 * ### Coordinate, Color & Limitation Notes
 * - **Coordinates**: glTF 2.0 is right-handed Y-up, matching DriveSim's Y-up engine space
 *   directly. UV `(0, 0)` is top-left, so all textures created here set `flipY = false`.
 * - **Color space**: `baseColorFactor` and `emissiveFactor` are linear-sRGB (matching
 *   `fs::Color(r, g, b)`). Color/emissive maps decode with `srgb = true`; data maps
 *   (`mapTexture`: normal, metallic-roughness, occlusion) decode with `srgb = false`.
 * - **Unsupported features**: `KHR_draco_mesh_compression`, other unrecognized
 *   `extensionsRequired`, and `sparse` accessors fail cleanly with an English diagnostic in
 *   `why`. `skins`, `animations`, morph targets, and non-triangle primitives (`mode != 4`)
 *   are skipped (recorded in `Model::ignored` for the static import sheet).
 */
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "core/task.h"
#include "engine/engine.h"
#include "engine/skinning.h"
#include "platform/plat.h"

namespace fs::gltf {

/**
 * @brief Raw encoded image payload extracted from a glTF `images[]` entry.
 *
 * Bytes remain compressed (PNG, JPEG, or WebP) until `buildObject()`, `buildHierarchy()`,
 * or `mapTexture()` dispatches them asynchronously to `decodeImage()`.
 */
struct Image {
  /** Detected or declared MIME type (`"image/png"`, `"image/jpeg"`, `"image/webp"`, or empty). */
  std::string mime;
  /** Encoded image bytes (empty if the referenced URI/bufferView was missing or stripped by `packGlb`). */
  Bytes bytes;
  /** Optional `images[i].name` or fallback non-data URI string. */
  std::string name;
};

/**
 * @brief Parsed glTF 2.0 metallic-roughness PBR material description.
 *
 * Texture indices refer directly into `Model::images` or `HierarchyModel::images`
 * (the indirection through glTF `textures[]`, including `EXT_texture_webp`, is already
 * resolved during parsing; `-1` denotes no bound image or an empty image payload).
 */
struct Material {
  /** glTF `materials[i].name` (propagated to `fs::Material::name` for per-instance recoloring filters). */
  std::string name;
  /** Linear-sRGB RGBA `pbrMetallicRoughness.baseColorFactor` (default white opaque `[1, 1, 1, 1]`). */
  std::array<double, 4> base{1, 1, 1, 1};
  /** Index into `images` for sRGB base-color albedo texture (`-1` if none). */
  int baseTex = -1;
  /** Index into `images` for linear tangent-space normal map (`-1` if none). */
  int normalTex = -1;
  /** Index into `images` for linear metallic-roughness texture (G=roughness, B=metallic; `-1` if none). */
  int roughTex = -1;
  /** Index into `images` for linear ambient occlusion map (R channel; often equals `roughTex` in ORM/ARM packing; `-1` if none). */
  int occlusionTex = -1;
  /** Linear-RGB `emissiveFactor` (default `[0, 0, 0]`). */
  std::array<double, 3> emissive{0, 0, 0};
  /** Index into `images` for optional sRGB emissive texture (`-1` if none). */
  int emissiveTex = -1;
  /** Scalar `pbrMetallicRoughness.metallicFactor` in `[0, 1]` (glTF spec default `1.0`). */
  double metallic = 1;
  /** Scalar `pbrMetallicRoughness.roughnessFactor` in `[0, 1]` (glTF spec default `1.0`). */
  double roughness = 1;
  /** glTF alpha rendering mode: `"OPAQUE"`, `"MASK"` (alpha-tested), or `"BLEND"` (alpha-blended). */
  std::string alphaMode = "OPAQUE";
  /** Alpha discard threshold used only when `alphaMode == "MASK"` (glTF spec default `0.5`). */
  double alphaCutoff = 0.5;
  /** True when back-face culling should be disabled (`Side::Double`). */
  bool doubleSided = false;
};

/**
 * @brief Single indexed triangle list extracted from a glTF mesh primitive (`mode == 4`).
 *
 * In `Model`, vertex positions and normals already have the owning node's accumulated
 * world transform baked in (with triangle winding flipped and normals negated when
 * `det(world_3x3) < 0`). In `HierarchyModel`, positions and normals stay in mesh-local
 * space because transforms are preserved on the `Node` tree.
 */
struct Primitive {
  /** Tightly packed XYZ vertex positions (`3 * numVertices` floats). */
  std::vector<float> pos;
  /** Tightly packed unit XYZ vertex normals (`3 * numVertices` floats, or empty if absent in source). */
  std::vector<float> normal;
  /** Tightly packed `TEXCOORD_0` UV coordinates (`2 * numVertices` floats, top-left origin, or empty). */
  std::vector<float> uv;
  /** Tightly packed `JOINTS_0` skin joint indices (`4 * numVertices` floats, or empty if absent). */
  std::vector<float> skinIndex;
  /** Tightly packed `WEIGHTS_0` skin weights (`4 * numVertices` floats, or empty if absent). */
  std::vector<float> skinWeight;
  /** Triangle vertex indices (`3 * numTriangles` entries, truncated to a multiple of 3). */
  std::vector<uint32_t> index;
  /** Index into `materials` (`-1` selects the default light-gray Lambert material). */
  int material = -1;
  /** Source glTF node name (flattened pipeline only; empty for hierarchy mesh-local primitives). */
  std::string nodeName;
  /** Source glTF mesh name (flattened pipeline only). */
  std::string meshName;
  /** True when the source node or mesh name starts with FS_DRIVABLE (case-insensitive). */
  bool drivableTag = false;
  /** True when the source node or mesh name starts with FS_COLLIDER (case-insensitive). */
  bool colliderTag = false;
};

/**
 * @brief Flattened static glTF 2.0 model produced by `parseGlb()` or `parseGltf()`.
 *
 * Every mesh reachable from the active scene roots has its node hierarchy baked into
 * flat `Primitive` entries, suitable for static props, landmarks, trees, and editor assets.
 */
struct Model {
  std::vector<Primitive> prims;
  std::vector<Material> materials;
  std::vector<Image> images;
  /** Model-space axis-aligned bounding box `[minX, minY, minZ, maxX, maxY, maxZ]` across all vertices. */
  std::array<double, 6> box{0, 0, 0, 0, 0, 0};
  /** Total triangle count summed over all primitives. */
  size_t triangles = 0;
  /** Total vertex count summed over all primitives. */
  size_t vertices = 0;
  /** `asset.generator` metadata string and skipped feature names (`"animations"`, `"skins"`, `"points and lines"`). */
  std::string generator;
  std::vector<std::string> ignored;
};

/**
 * @brief Checks whether `bytes` begins with a valid GLB 2.0 header (`"glTF"` magic + version 2).
 *
 * Requires at least 20 bytes (12-byte GLB header + 8-byte first chunk header).
 */
bool isGlb(const Bytes& bytes);

/**
 * @brief Parses a self-contained binary `.glb` buffer into a flattened static `Model`.
 *
 * @param bytes Complete GLB 2.0 file bytes.
 * @param out   Reset and populated on success.
 * @param why   Optional English diagnostic string populated on failure.
 * @return True on success; false if container, JSON, accessors, or required extensions are invalid/unsupported.
 */
bool parseGlb(const Bytes& bytes, Model& out, std::string* why = nullptr);

/**
 * @brief Parses a JSON `.gltf` document and resolves external `.bin`/image URIs via `file`.
 *
 * Inline `data:...;base64,...` URIs are decoded directly without calling `file`. Relative
 * URIs are percent-unescaped (`%20` etc.) before invoking `file(uri)`, which should return
 * `nullptr` if the referenced companion file is absent.
 *
 * @param json Raw UTF-8 `.gltf` JSON document text.
 * @param file Callback resolving relative companion file paths to byte buffers (may be null).
 * @param out  Reset and populated on success.
 * @param why  Optional English diagnostic string populated on failure.
 * @return True on success; false on parse, missing-buffer, or unsupported-extension errors.
 */
bool parseGltf(std::string_view json, const std::function<const Bytes*(const std::string& uri)>& file, Model& out, std::string* why = nullptr);

/**
 * @brief Packs a `.gltf` JSON document and its external buffers/images into one `.glb` binary.
 *
 * Concatenates all buffers and image payloads into a single 4-byte-aligned BIN chunk,
 * rewrites every `bufferView` offset to reference `buffer 0`, and converts image `uri`
 * references into embedded `bufferView` entries with detected `mimeType`s. Used by the
 * world editor (`asset_import.cpp`, `polyhaven.cpp`) so imported models hash and store
 * as a single immutable patch blob.
 *
 * @param json Raw `.gltf` JSON text.
 * @param file Resolver for external `.bin` and image files (may be null for self-contained `data:` glTFs).
 * @param why  Optional English error string on failure.
 * @param keep Optional predicate returning false to omit an image (writes a 0-byte placeholder
 *             `bufferView` so material/image indices remain valid; null keeps all images).
 * @return Complete GLB 2.0 byte stream, or empty `Bytes` on failure.
 */
Bytes packGlb(std::string_view json, const std::function<const Bytes*(const std::string& uri)>& file, std::string* why = nullptr,
              const std::function<bool(const std::string& uri)>& keep = nullptr);

/**
 * @brief Sniffs image MIME type from magic header bytes (`"image/png"`, `"image/jpeg"`, `"image/webp"`, or `""`).
 */
std::string imageMime(const Bytes& bytes);

/**
 * @brief Builds a `Group` of engine `Mesh` objects from a flattened `Model` using plain Lambert materials.
 *
 * Convenience overload forwarding to `buildObject(model, nullptr)`. Image decoding runs
 * asynchronously via detached coroutines (`decodeImage()`), so the scene graph is usable
 * immediately and textures appear automatically once decoded (rendering white until ready).
 */
ObjectPtr buildObject(const Model& model);

// --- 2.6 lane t ---
/**
 * @brief Factory hook customizing how each parsed glTF `Material` becomes an engine `MaterialPtr`.
 *
 * Receives the base `MaterialParams` (`color`, `map`, `emissive`, `emissiveMap`, alpha mode,
 * `side`, `name`) plus the parsed `gltf::Material` (exposing `normalTex`, `roughTex`,
 * `occlusionTex`, `metallic`, `roughness`). Returning `nullptr` falls back to `lambert(plain)`.
 * Used by `render/assetmodels.cpp`, `render/landmarks.cpp`, and `render/vehiclestream.cpp`
 * to attach GGX PBR shader patches via `render/skinmat.h`.
 */
using MaterialMaker = std::function<MaterialPtr(const MaterialParams& plain, const Material& of)>;

/**
 * @brief Creates a linear-data (`srgb = false`, `flipY = false`, `Repeat`) texture from a glTF `Image`.
 *
 * Dispatches asynchronous host decoding immediately and marks `releaseSourceAfterUpload = true`
 * so decoded CPU pixel buffers are reclaimed right after GPU upload. Intended for normal,
 * metallic-roughness, and ambient-occlusion maps consumed by `MaterialMaker` callbacks.
 */
TexturePtr mapTexture(const Image& image);

/**
 * @brief Builds a `Group` of engine `Mesh` objects from a flattened `Model` with optional PBR material factory.
 *
 * Deduplicates sRGB color/emissive textures by image index and materials by material index,
 * generates vertex normals for primitives lacking `NORMAL`, precomputes bounding spheres,
 * and enables `castShadow = true` on every mesh.
 */
ObjectPtr buildObject(const Model& model, const MaterialMaker& maker);

/**
 * Builds pure-CPU geometry buffers (positions, normals, UVs, indices, bounding spheres) for every
 * primitive in `model`. Thread-safe: creates no textures or materials and touches neither GL nor
 * coroutines, so it may run on a ThreadPool worker before calling `buildObject(model, geos, maker)`.
 */
std::vector<GeometryPtr> buildGeometries(const Model& model);

/**
 * Builds a scene `Group` from `model` reusing prebuilt `BufferGeometry` instances (e.g. produced
 * on a worker thread) while creating textures and materials on the main thread.
 */
ObjectPtr buildObject(const Model& model, const std::vector<GeometryPtr>& prebuiltGeos, const MaterialMaker& maker);

/**
 * @brief Estimates total decoded texel count summed across all non-empty images in `model`.
 *
 * Parses width and height from each image's compressed header via `imageSize()` (falling
 * back to `1024 * 1024` for unrecognized headers). Used by `editor/tools/asset_import.cpp`
 * and `world/assets.cpp` (`modelMemory()`) to estimate VRAM consumption during import.
 */
double picturePixels(const Model& model);

/**
 * @brief Reads pixel dimensions `(w, h)` from compressed PNG, JPEG, or WebP header bytes without full decoding.
 *
 * Supports PNG `IHDR`, JPEG `SOF0..SOF15` segments, and WebP `VP8X` / lossy `VP8 ` /
 * lossless `VP8L` chunks.
 *
 * @return True if valid positive dimensions were parsed; false otherwise.
 */
bool imageSize(const Bytes& bytes, int& w, int& h);

/**
 * @brief Rewrites a single-buffer `.glb` replacing selected embedded image payloads.
 *
 * Repacks all `bufferView`s with 4-byte alignment into a fresh BIN chunk, substituting
 * any image `i` for which `with(i)` returns non-null bytes (and updating its `mimeType`
 * via `imageMime()`). Used by the editor import "Reduce" action (`asset_import.cpp`)
 * after downscaling oversized textures.
 *
 * @param glb  Original GLB 2.0 bytes (must have a single embedded buffer without external `uri`).
 * @param with Callback receiving image index `i`, returning replacement bytes or `nullptr` to keep original.
 * @param why  Optional English diagnostic on failure.
 * @return Rebuilt GLB 2.0 byte stream, or empty `Bytes` on failure.
 */
Bytes rebuildGlb(const Bytes& glb, const std::function<const Bytes*(size_t image)>& with, std::string* why = nullptr);

/**
 * @brief Reduces a `.glb` model's triangle count to at most `maxTriangles` while preserving materials and images.
 *
 * Applies two domain-specific decimation algorithms depending on material alpha mode:
 * - **Non-opaque foliage (`alphaMode != "OPAQUE"`)**: quad-preserving probabilistic leaf
 *   thinning that scales surviving leaf quads/triangles outward from their centroids by
 *   `min(2.2, 1 / sqrt(keep))` to preserve canopy visual fullness.
 * - **Heavy opaque geometry**: adaptive Rossignac-Borrel 3D spatial vertex-grid clustering
 *   with up to 3 resolution-refinement iterations so trunks, walls, and solid surfaces keep
 *   watertight silhouettes without holes.
 *
 * Small opaque primitives (`<= 35%` of `maxTriangles` or `< 12%` of total triangles) are
 * kept intact. Repacks the decimated primitives (U16 indices when `<= 65535` vertices,
 * U32 otherwise) with all original materials and images into a fresh GLB 2.0 container.
 *
 * @return Decimated GLB 2.0 bytes, or empty `Bytes` if `maxTriangles == 0`, the model is
 *         already within budget, or parsing fails (`why`).
 */
Bytes decimateGlb(const Bytes& glb, size_t maxTriangles, std::string* why = nullptr);
// --- lane t: end ---

// --- 2.7.0: hierarchical glTF 2.0 loading for articulated vehicles, cranes, humans and drivetrain cutaways ---

/**
 * @brief Single node in a preserved glTF 2.0 scene hierarchy (`HierarchyModel::nodes`).
 *
 * Stores either a raw column-major 4x4 `matrix` (`hasMatrix == true`) or separate
 * `translation`, quaternion `rotation` `[x, y, z, w]`, and `scale`, plus an optional
 * mesh reference (`mesh >= 0`) and child node indices.
 */
struct Node {
  std::string name;
  std::array<double, 3> translation{0, 0, 0};
  std::array<double, 4> rotation{0, 0, 0, 1};
  std::array<double, 3> scale{1, 1, 1};
  bool hasMatrix = false;
  std::array<double, 16> matrix{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  /** Index into `HierarchyModel::meshes`, or `-1` for transform-only pivot/group nodes. */
  int mesh = -1;
  /** Index into `HierarchyModel::skins`, or `-1` for non-skinned nodes. */
  int skin = -1;
  /** Indices of direct child nodes in `HierarchyModel::nodes`. */
  std::vector<int> children;
};

/**
 * @brief Parsed glTF 2.0 skin definition (`skins[]` entry).
 */
struct SkinData {
  std::string name;
  /** Indices into `HierarchyModel::nodes` for each joint. */
  std::vector<int> joints;
  /** Per-joint inverse bind matrices (column-major, identity-filled if omitted in source). */
  std::vector<Matrix4> inverseBindMatrices;
};

/**
 * @brief Named glTF mesh holding mesh-local `Primitive` lists before node instantiation.
 */
struct MeshData {
  std::string name;
  std::vector<Primitive> prims;
};

/**
 * @brief Parsed glTF 2.0 asset retaining its full node hierarchy and mesh-local geometry.
 *
 * Produced by `parseGlbHierarchy()` and consumed by `buildHierarchy()` for articulated
 * vehicles (`ExpVehicleRig`), traffic/parked cars (`VehicleStream`), animated humans
 * (`PeopleRenderer`, `CabinCrew`), and mechanical cutaways (`DrivetrainView`).
 */
struct HierarchyModel {
  std::vector<MeshData> meshes;
  std::vector<Node> nodes;
  /** Root node indices from the default scene (or all unparented nodes when `scenes` is absent). */
  std::vector<int> roots;
  std::vector<Material> materials;
  std::vector<Image> images;
  /** Parsed glTF `skins[]` entries. */
  std::vector<SkinData> skins;
  /** Parsed glTF `animations[]` clips. */
  std::vector<AnimationClip> animations;
  /** World-space bounding box `[minX, minY, minZ, maxX, maxY, maxZ]` evaluated across the rest-pose tree. */
  std::array<double, 6> box{0, 0, 0, 0, 0, 0};
  size_t triangles = 0;
  size_t vertices = 0;
  std::string generator;
};

/**
 * @brief Instantiated engine scene graph returned by `buildHierarchy()` and `cloneHierarchy()`.
 *
 * Provides both the renderable root `Group` and fast flat lookups for articulated joints
 * and material slots without requiring recursive `getObjectByName()` tree scans at runtime.
 */
struct BuiltHierarchy {
  std::shared_ptr<Group> root;
  /** Named glTF nodes mapped to their `Group` pivot for O(1) runtime animation (doors, wheels, cranes, limbs, shafts). */
  std::unordered_map<std::string, std::shared_ptr<Group>> nodes;
  /** Built engine materials indexed by glTF material index (`material->name` holds the glTF material name). */
  std::vector<MaterialPtr> materials;
  /** Built skinned meshes created from glTF skinned nodes. */
  std::vector<SkinnedMeshPtr> skinnedMeshes;
  /** Built skeletons corresponding to glTF `skins[]`. */
  std::vector<SkeletonPtr> skeletons;
  /** Parsed animation clips copied from the glTF `animations[]`. */
  std::vector<AnimationClip> animations;
};

/**
 * @brief Parses a `.glb` file while preserving its named node hierarchy and mesh-local primitives.
 *
 * Unlike `parseGlb()`, node transforms are kept on `HierarchyModel::nodes` rather than baked
 * into vertex buffers, enabling runtime articulation of wheels, doors, booms, and limbs.
 * Still walks the hierarchy once (`walkBounds`) to compute rest-pose `box`, `triangles`, and
 * `vertices`, rejecting cyclic or >64-deep node graphs.
 */
bool parseGlbHierarchy(const Bytes& bytes, HierarchyModel& out, std::string* why = nullptr);

/**
 * @brief Instantiates a `HierarchyModel` into nested engine `Group` and `Mesh` objects.
 *
 * Pre-builds one `BufferGeometry` per `(mesh, primitive)` so multiple nodes referencing
 * the same glTF mesh share GPU VBOs/VAOs. Textures are configured with `anisotropy = 4`
 * and async decoding. Transparent meshes do not cast or receive shadows, and double-sided
 * meshes disable `receiveShadow` to avoid self-shadowing acne on curved panels and interiors.
 */
BuiltHierarchy buildHierarchy(const HierarchyModel& model, const MaterialMaker& maker = nullptr);

/**
 * @brief Shallow-clones a `BuiltHierarchy` for cheap multi-instance spawning with selective material cloning.
 *
 * Reconstructs the `Group`/`Mesh` scene-graph nodes and `nodes` lookup table while sharing
 * all `BufferGeometry` and `Texture` GPU resources with `src`. Only materials where
 * `cloneMaterial(mat->name)` returns true are cloned (e.g., `"Paint"`, `"Top"`, `"Bottom"`,
 * `"Hair"`, `"Skin"` for per-car/per-pedestrian recoloring), and each cloned material
 * explicitly preserves `Material::patch` so `skinmat` PBR shading stays active.
 */
BuiltHierarchy cloneHierarchy(const BuiltHierarchy& src, const std::function<bool(const std::string& matName)>& cloneMaterial = nullptr);

}  // namespace fs::gltf
