// SPDX-License-Identifier: AGPL-3.0-only
/**
 * @file gltf.cpp
 * @brief Implementation of glTF 2.0 / GLB 2.0 binary parsing, repacking, decimation, and scene building.
 *
 * ### GLB 2.0 Binary Container Layout
 *
 *     +------------------------+------------------------------------+
 *     | 12-byte Header         | magic="glTF" | version=2 | length  |
 *     +------------------------+------------------------------------+
 *     | Chunk 0 (JSON)         | chunkLen | 0x4E4F534A | UTF-8 JSON |  (4-byte padded with 0x20)
 *     +------------------------+------------------------------------+
 *     | Chunk 1 (BIN, optional)| chunkLen | 0x004E4942 | raw bytes  |  (4-byte padded with 0x00)
 *     +------------------------+------------------------------------+
 *
 * ### Architectural Highlights
 * - **Unified `Reader`**: Both `parseGlb()` / `parseGltf()` (flattened static meshes with
 *   baked transforms) and `parseGlbHierarchy()` (preserved named node trees) share
 *   `Reader::floats()`, `Reader::readResources()`, and `Reader::sceneRoots()`.
 * - **Non-blocking VRAM-conscious textures**: `decodeInto()` is a detached coroutine that
 *   awaits `decodeImage()`, sets `ownsImage = true` and `releaseSourceAfterUpload = true`
 *   (so `Renderer::Impl::useTexture()` frees the CPU `ImageBitmap`/pixel buffer right after
 *   `glTexImage2D`), and bumps `Texture::version` via `needsUpdate()`.
 * - **Zero-decode image header inspection**: `imageMime()` and `imageSize()` parse PNG,
 *   JPEG, and WebP headers directly for VRAM estimation (`picturePixels()`) and texture
 *   rebuilding (`rebuildGlb()`).
 * - **Dual-mode mesh decimation**: `decimateGlb()` separates alpha-tested/blended foliage
 *   (quad-preserving thinning + centroid scaling) from heavy opaque geometry (adaptive 3D
 *   vertex-grid clustering) and writes a clean single-node GLB 2.0 output.
 */
#include "core/config.h"
#include "engine/gltf.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <unordered_map>

#include "platform/canvas.h"
#include "platform/json.h"

namespace fs::gltf {

namespace {

/**
 * @brief Extracts a finite numeric value from a `Json` node, returning `none` if absent, non-numeric, or NaN.
 *
 * Guarding against NaN (`j.number == j.number`) prevents undefined behavior when results
 * are cast to unsigned offsets or container sizes.
 */
double num(const Json& j, double none = 0) { return j.isNumber() && j.number == j.number ? j.number : none; }

/** @brief Reads an unaligned 32-bit little-endian unsigned integer from `p[0..3]`. */
uint32_t le32(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }

/** @brief Appends a 32-bit unsigned integer in little-endian byte order to `b`. */
void put32(Bytes& b, uint32_t v) {
  for (int i = 0; i < 4; i++) b.push_back(static_cast<uint8_t>(v >> (8 * i)));
}

/** @brief Records an English error message into `*why` (if non-null) and returns `false`. */
bool fail(std::string* why, const std::string& text) {
  if (why) *why = text;
  return false;
}

/**
 * @brief Decodes a base64 `data:` URI (RFC 2397) into raw bytes.
 *
 * Accepts both standard (`+`/`/`) and URL-safe (`-`/`_`) base64 alphabets while ignoring
 * padding (`=`) and embedded whitespace. Returns `std::nullopt` if `uri` does not start
 * with `"data:"` or lacks a `";base64"` parameter before the payload comma.
 */
std::optional<Bytes> dataUri(const std::string& uri) {
  if (uri.rfind("data:", 0) != 0) return std::nullopt;
  const size_t comma = uri.find(',');
  if (comma == std::string::npos || uri.substr(0, comma).find(";base64") == std::string::npos) return std::nullopt;
  static const auto value = [](char c) -> int {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+' || c == '-') return 62;
    if (c == '/' || c == '_') return 63;
    return -1;
  };
  Bytes out;
  uint32_t acc = 0;
  int bits = 0;
  for (size_t i = comma + 1; i < uri.size(); i++) {
    const int v = value(uri[i]);
    if (v < 0) continue;
    acc = (acc << 6) | static_cast<uint32_t>(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<uint8_t>(acc >> bits));
    }
  }
  return out;
}

/**
 * @brief Decodes percent-encoded byte sequences (`%XX`, e.g., `%20` -> space) in relative glTF URIs.
 *
 * Malformed `%` escapes without two valid hexadecimal digits are copied verbatim.
 */
std::string unescape(const std::string& s) {
  std::string out;
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '%' && i + 2 < s.size()) {
      const std::string hex = s.substr(i + 1, 2);
      char* end = nullptr;
      const long v = std::strtol(hex.c_str(), &end, 16);
      if (end == hex.c_str() + 2) {
        out += static_cast<char>(v);
        i += 2;
        continue;
      }
    }
    out += s[i];
  }
  return out;
}

/** @brief Column-major 4x4 affine transform (`m[col * 4 + row]`), matching glTF 2.0 and OpenGL storage. */
using Mat = std::array<double, 16>;
const Mat IDENTITY{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

/** @brief Multiplies two column-major 4x4 matrices (`r = a * b`). */
Mat mul(const Mat& a, const Mat& b) {
  Mat r{};
  for (int c = 0; c < 4; c++)
    for (int rr = 0; rr < 4; rr++) {
      double s = 0;
      for (int k = 0; k < 4; k++) s += a[k * 4 + rr] * b[c * 4 + k];
      r[c * 4 + rr] = s;
    }
  return r;
}

/**
 * @brief Computes a glTF node's local column-major 4x4 transform matrix.
 *
 * Per glTF 2.0 §5.22, if `matrix` (16 floats) is present it is used directly; otherwise
 * the local matrix is composed as `M = T * R * S` from optional `translation` `[0,0,0]`,
 * unit quaternion `rotation` `[0,0,0,1]` (`x, y, z, w`), and `scale` `[1,1,1]`.
 */
Mat nodeMatrix(const Json& n) {
  if (n.at("matrix").isArray() && n.at("matrix").array.size() == 16) {
    Mat m{};
    for (int i = 0; i < 16; i++) m[i] = num(n.at("matrix").array[i]);
    return m;
  }
  double t[3] = {0, 0, 0}, q[4] = {0, 0, 0, 1}, s[3] = {1, 1, 1};
  if (n.at("translation").isArray() && n.at("translation").array.size() == 3)
    for (int i = 0; i < 3; i++) t[i] = num(n.at("translation").array[i]);
  if (n.at("rotation").isArray() && n.at("rotation").array.size() == 4)
    for (int i = 0; i < 4; i++) q[i] = num(n.at("rotation").array[i]);
  if (n.at("scale").isArray() && n.at("scale").array.size() == 3)
    for (int i = 0; i < 3; i++) s[i] = num(n.at("scale").array[i]);
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double x2 = x + x, y2 = y + y, z2 = z + z;
  const double xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2, wx = w * x2, wy = w * y2, wz = w * z2;
  return Mat{(1 - (yy + zz)) * s[0], (xy + wz) * s[0], (xz - wy) * s[0], 0, (xy - wz) * s[1], (1 - (xx + zz)) * s[1], (yz + wx) * s[1], 0,
             (xz + wy) * s[2], (yz - wx) * s[2], (1 - (xx + yy)) * s[2], 0, t[0], t[1], t[2], 1};
}

/**
 * @brief Stateful glTF 2.0 document parser owning the parsed JSON tree and loaded raw buffers.
 *
 * Shared by both static flattened loading (`read()`) and articulated hierarchical loading
 * (`readHierarchy()`). All accessor, image, texture, and material validation flows through
 * this struct so error reporting and security bounds checks remain identical across modes.
 */
struct Reader {
  Json doc;
  std::vector<Bytes> buffers;
  std::string* why = nullptr;

  /**
   * @brief Decodes a glTF accessor into tightly packed 32-bit floats.
   *
   * Supports all standard glTF 2.0 accessor types (`SCALAR`=1, `VEC2`=2, `VEC3`=3, `VEC4`=4,
   * `MAT4`=16) and GL component types (`5126`=FLOAT, `5125`=UINT32, `5123`=UINT16,
   * `5122`=INT16, `5121`=UINT8, `5120`=INT8), including interleaved `bufferView.byteStride`
   * layouts and `normalized` integer dequantization per glTF 2.0 §3.11 (clamping signed
   * normalized values to `>= -1.0` so `-128 / 127` and `-32768 / 32767` stay in `[-1, 1]`).
   *
   * Edge cases & guards:
   * - Rejects `sparse` accessors with a clear error message.
   * - An accessor omitting `bufferView` returns zero-filled data of size `count * comps`
   *   as mandated by glTF 2.0 §3.6.2.2.
   * - Validates `start + stride * (count - 1) + elem <= buf.size()` before any pointer
   *   arithmetic to prevent out-of-bounds reads on truncated or malformed assets.
   */
  bool floats(int index, std::vector<float>& out, int& comps) {
    const Json& a = doc.at("accessors").isArray() && index >= 0 && static_cast<size_t>(index) < doc.at("accessors").array.size() ? doc.at("accessors").array[index] : Json();
    if (!a.isObject()) return fail(why, "an accessor that is not there");
    if (a.has("sparse")) return fail(why, "sparse accessors are not read");
    const std::string type = a.at("type").asStr();
    comps = type == "SCALAR" ? 1 : type == "VEC2" ? 2 : type == "VEC3" ? 3 : type == "VEC4" ? 4 : type == "MAT4" ? 16 : 0;
    if (!comps) return fail(why, "an accessor of type " + type);
    const int ct = static_cast<int>(num(a.at("componentType")));
    const size_t size = ct == 5126 || ct == 5125 ? 4 : ct == 5123 || ct == 5122 ? 2 : ct == 5121 || ct == 5120 ? 1 : 0;
    if (!size) return fail(why, "an accessor of component type " + std::to_string(ct));
    const size_t count = static_cast<size_t>(std::max(0.0, num(a.at("count"))));
    const bool norm = a.at("normalized").isBool() && a.at("normalized").boolean;
    out.assign(count * static_cast<size_t>(comps), 0);
    if (!a.has("bufferView")) return true;  // (all zero, as the format says)
    const int vi = static_cast<int>(num(a.at("bufferView")));
    const Json& views = doc.at("bufferViews");
    if (!views.isArray() || vi < 0 || static_cast<size_t>(vi) >= views.array.size()) return fail(why, "a buffer view that is not there");
    const Json& v = views.array[vi];
    const int bi = static_cast<int>(num(v.at("buffer")));
    if (bi < 0 || static_cast<size_t>(bi) >= buffers.size()) return fail(why, "a buffer that is not there");
    const Bytes& buf = buffers[bi];
    const size_t start = static_cast<size_t>(std::max(0.0, num(v.at("byteOffset")))) + static_cast<size_t>(std::max(0.0, num(a.at("byteOffset"))));
    const size_t elem = size * static_cast<size_t>(comps);
    const size_t stride = v.at("byteStride").isNumber() && v.at("byteStride").number > 0 ? static_cast<size_t>(v.at("byteStride").number) : elem;
    if (count && start + stride * (count - 1) + elem > buf.size()) return fail(why, "an accessor reaches past its buffer");
    for (size_t i = 0; i < count; i++) {
      const uint8_t* p = buf.data() + start + stride * i;
      for (int c = 0; c < comps; c++) {
        const uint8_t* q = p + size * static_cast<size_t>(c);
        double x = 0;
        switch (ct) {
          case 5126: {
            float f;
            std::memcpy(&f, q, 4);
            x = f;
            break;
          }
          case 5125: x = le32(q); break;
          case 5123: x = static_cast<double>(uint16_t(q[0] | (q[1] << 8))) / (norm ? 65535.0 : 1.0); break;
          case 5122: x = norm ? std::max(static_cast<double>(int16_t(q[0] | (q[1] << 8))) / 32767.0, -1.0) : static_cast<double>(int16_t(q[0] | (q[1] << 8))); break;
          case 5121: x = static_cast<double>(q[0]) / (norm ? 255.0 : 1.0); break;
          case 5120: x = norm ? std::max(static_cast<double>(static_cast<int8_t>(q[0])) / 127.0, -1.0) : static_cast<double>(static_cast<int8_t>(q[0])); break;
        }
        out[i * static_cast<size_t>(comps) + static_cast<size_t>(c)] = static_cast<float>(x);
      }
    }
    return true;
  }

  /**
   * @brief Validates glTF 2.0 header/extensions and extracts all images, textures, and PBR materials.
   *
   * Checks `extensionsRequired` (permitting only `KHR_materials_unlit` and
   * `KHR_texture_transform`; rejecting Draco/meshopt/etc.) and `asset.version` starting
   * with `"2"`. Resolves images from embedded `bufferView` slices, inline `data:` URIs,
   * or external companion files via `file`, sniffing MIME types from magic bytes with
   * fallback to `images[i].mimeType`. Maps `textures[]` (with `EXT_texture_webp` fallback)
   * directly onto image indices and populates `materials` with baseColor, metallic-roughness,
   * normal, occlusion, emissive, alphaMode/alphaCutoff, and doubleSided fields.
   */
  bool readResources(const std::function<const Bytes*(const std::string&)>& file, std::vector<Image>& images, std::vector<Material>& materials,
                     std::string& generator, std::vector<std::string>* ignored = nullptr) {
    if (doc.at("extensionsRequired").isArray())
      for (const Json& e : doc.at("extensionsRequired").array) {
        const std::string name = e.asStr();
        if (name != "KHR_materials_unlit" && name != "KHR_texture_transform") return fail(why, "the model needs " + name + " (export it without compression)");
      }
    if (doc.at("asset").at("version").asStr().rfind("2", 0) != 0) return fail(why, "not glTF 2");
    generator = doc.at("asset").at("generator").asStr();
    if (ignored) {
      for (const char* passed : {"animations", "skins"})
        if (doc.at(passed).isArray() && !doc.at(passed).array.empty()) ignored->push_back(passed);
    }
    if (doc.at("images").isArray())
      for (const Json& im : doc.at("images").array) {
        Image img;
        img.name = im.at("name").asStr();
        if (im.has("bufferView")) {
          const int vi = static_cast<int>(num(im.at("bufferView")));
          const Json& views = doc.at("bufferViews");
          if (views.isArray() && vi >= 0 && static_cast<size_t>(vi) < views.array.size()) {
            const Json& v = views.array[vi];
            const int bi = static_cast<int>(num(v.at("buffer")));
            const size_t off = static_cast<size_t>(std::max(0.0, num(v.at("byteOffset")))), len = static_cast<size_t>(std::max(0.0, num(v.at("byteLength"))));
            if (bi >= 0 && static_cast<size_t>(bi) < buffers.size() && off + len <= buffers[bi].size())
              img.bytes.assign(buffers[bi].begin() + static_cast<long>(off), buffers[bi].begin() + static_cast<long>(off + len));
          }
        } else if (im.at("uri").isString()) {
          const std::string uri = im.at("uri").str;
          if (std::optional<Bytes> d = dataUri(uri)) img.bytes = std::move(*d);
          else if (file) {
            if (const Bytes* b = file(unescape(uri))) img.bytes = *b;
          }
          if (img.name.empty()) img.name = uri.rfind("data:", 0) == 0 ? std::string() : uri;
        }
        img.mime = imageMime(img.bytes);
        if (img.mime.empty() && !img.bytes.empty()) img.mime = im.at("mimeType").asStr();
        images.push_back(std::move(img));
      }
    std::vector<int> texImage;
    if (doc.at("textures").isArray())
      for (const Json& t : doc.at("textures").array) {
        int src = t.at("source").isNumber() ? static_cast<int>(t.at("source").number) : -1;
        if (src < 0 && t.at("extensions").at("EXT_texture_webp").at("source").isNumber()) src = static_cast<int>(t.at("extensions").at("EXT_texture_webp").at("source").number);
        texImage.push_back(src >= 0 && static_cast<size_t>(src) < images.size() && !images[src].bytes.empty() ? src : -1);
      }
    const auto tex = [&](const Json& info) {
      if (!info.isObject() || !info.at("index").isNumber()) return -1;
      const int i = static_cast<int>(info.at("index").number);
      return i >= 0 && static_cast<size_t>(i) < texImage.size() ? texImage[i] : -1;
    };
    if (doc.at("materials").isArray())
      for (const Json& mj : doc.at("materials").array) {
        Material mat;
        mat.name = mj.at("name").asStr();
        const Json& pbr = mj.at("pbrMetallicRoughness");
        if (pbr.at("baseColorFactor").isArray() && pbr.at("baseColorFactor").array.size() == 4)
          for (int i = 0; i < 4; i++) mat.base[i] = num(pbr.at("baseColorFactor").array[i]);
        mat.baseTex = tex(pbr.at("baseColorTexture"));
        mat.roughTex = tex(pbr.at("metallicRoughnessTexture"));
        mat.normalTex = tex(mj.at("normalTexture"));
        mat.occlusionTex = tex(mj.at("occlusionTexture"));  // (2.6, lane t)
        if (mj.at("emissiveFactor").isArray() && mj.at("emissiveFactor").array.size() == 3)
          for (int i = 0; i < 3; i++) mat.emissive[i] = num(mj.at("emissiveFactor").array[i]);
        mat.emissiveTex = tex(mj.at("emissiveTexture"));
        if (pbr.at("metallicFactor").isNumber()) mat.metallic = pbr.at("metallicFactor").number;
        if (pbr.at("roughnessFactor").isNumber()) mat.roughness = pbr.at("roughnessFactor").number;
        if (mj.at("alphaMode").isString()) mat.alphaMode = mj.at("alphaMode").str;
        if (mj.at("alphaCutoff").isNumber()) mat.alphaCutoff = mj.at("alphaCutoff").number;
        mat.doubleSided = mj.at("doubleSided").isBool() && mj.at("doubleSided").boolean;
        materials.push_back(std::move(mat));
      }
    return true;
  }

  /**
   * @brief Resolves the root node indices of the default scene.
   *
   * Reads `scenes[doc.scene].nodes` (defaulting `scene` to 0). If the document omits
   * `scenes`, falls back to discovering all top-level nodes that are not listed in any
   * other node's `children` array.
   */
  std::vector<int> sceneRoots() const {
    const Json& nodes = doc.at("nodes");
    std::vector<int> roots;
    const int scene = doc.at("scene").isNumber() ? static_cast<int>(doc.at("scene").number) : 0;
    if (doc.at("scenes").isArray() && static_cast<size_t>(scene) < doc.at("scenes").array.size() && doc.at("scenes").array[scene].at("nodes").isArray()) {
      for (const Json& n : doc.at("scenes").array[scene].at("nodes").array) roots.push_back(static_cast<int>(num(n, -1)));
    } else if (nodes.isArray()) {
      std::vector<bool> child(nodes.array.size(), false);
      for (const Json& n : nodes.array)
        if (n.at("children").isArray())
          for (const Json& c : n.at("children").array)
            if (static_cast<size_t>(std::max(0.0, num(c, 1e9))) < child.size()) child[static_cast<size_t>(std::max(0.0, num(c, 1e9)))] = true;
      for (size_t i = 0; i < child.size(); i++)
        if (!child[i]) roots.push_back(static_cast<int>(i));
    }
    return roots;
  }

  /**
   * @brief Traverses the scene graph and bakes all triangle meshes into flattened `Model::prims`.
   *
   * Accumulates each node's world transform (`world = parent * nodeMatrix(n)`) recursively
   * up to a maximum nesting depth of 64 (guarding against cyclic node references). For each
   * triangle primitive (`mode == 4`):
   * - Reads `POSITION`, optional `NORMAL`, optional `TEXCOORD_0`, and optional `indices`
   *   (synthesizing sequential `0..nv-1` indices when unindexed, truncating trailing vertices
   *   to a multiple of 3).
   * - Computes the exact 3x3 cofactor matrix `(c00..c22)` of `world`'s linear upper-left 3x3
   *   and its determinant `det`. Multiplying normals by `cofactor(M) * sign(det)` equals
   *   `det(M) * (M^-1)^T * sign(det) = |det(M)| * (M^-1)^T`, which after re-normalization
   *   produces the exact inverse-transpose normal transform for arbitrary non-uniform scale
   *   and mirrored transforms (`det < 0`) without dividing by `det`!
   * - When `det < 0` (odd negative scale / reflection), flips triangle index winding
   *   `(i+1 <-> i+2)` so front-face orientation stays outward-facing after baking.
   * - Updates `m.box`, `m.triangles`, and `m.vertices`; fails if the model yields zero triangles.
   */
  bool read(const std::function<const Bytes*(const std::string&)>& file, Model& m) {
    if (!readResources(file, m.images, m.materials, m.generator, &m.ignored)) return false;
    // the meshes, through the nodes of the scene (or every root node when there is no scene)
    const Json& nodes = doc.at("nodes");
    const Json& meshes = doc.at("meshes");
    const std::vector<int> roots = sceneRoots();
    auto hasPrefixCi = [](const std::string& name, const char* prefix) -> bool {
      const size_t len = std::strlen(prefix);
      if (name.size() < len) return false;
      for (size_t i = 0; i < len; i++) {
        const unsigned char c = static_cast<unsigned char>(name[i]);
        char lo = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : static_cast<char>(c);
        if (lo != prefix[i]) return false;
      }
      return true;
    };
    auto isDrivableName = [&](const std::string& name) -> bool { return hasPrefixCi(name, "fs_drivable"); };
    auto isColliderName = [&](const std::string& name) -> bool { return hasPrefixCi(name, "fs_collider"); };
    bool first = true;
    int depth = 0;
    std::function<bool(int, const Mat&, bool, bool)> walk = [&](int ni, const Mat& parent, bool parentDrivable, bool parentCollider) -> bool {
      if (!nodes.isArray() || ni < 0 || static_cast<size_t>(ni) >= nodes.array.size()) return fail(why, "a node that is not there");
      if (++depth > 64) return fail(why, "nodes nested too deep (or in a ring)");
      const Json& n = nodes.array[ni];
      const Mat world = mul(parent, nodeMatrix(n));
      const std::string nodeName = n.at("name").isString() ? n.at("name").str : std::string();
      const bool nodeDrivable = parentDrivable || isDrivableName(nodeName);
      const bool nodeCollider = parentCollider || isColliderName(nodeName);
      if (n.at("mesh").isNumber()) {
        const int mi = static_cast<int>(n.at("mesh").number);
        if (!meshes.isArray() || mi < 0 || static_cast<size_t>(mi) >= meshes.array.size()) return fail(why, "a mesh that is not there");
        const std::string meshName = meshes.array[mi].at("name").isString() ? meshes.array[mi].at("name").str : std::string();
        const bool primDrivable = nodeDrivable || isDrivableName(meshName);
        const bool primCollider = nodeCollider || isColliderName(meshName);
        // True inverse-transpose 3x3 normal matrix so non-uniform scale and mirrored nodes (det < 0) preserve outward normals
        const double m00 = world[0], m01 = world[4], m02 = world[8];
        const double m10 = world[1], m11 = world[5], m12 = world[9];
        const double m20 = world[2], m21 = world[6], m22 = world[10];
        const double c00 = m11 * m22 - m12 * m21;
        const double c01 = -(m10 * m22 - m12 * m20);
        const double c02 = m10 * m21 - m11 * m20;
        const double c10 = -(m01 * m22 - m02 * m21);
        const double c11 = m00 * m22 - m02 * m20;
        const double c12 = -(m00 * m21 - m01 * m20);
        const double c20 = m01 * m12 - m02 * m11;
        const double c21 = -(m00 * m12 - m02 * m10);
        const double c22 = m00 * m11 - m01 * m10;
        const double det = m00 * c00 + m01 * c01 + m02 * c02;
        const double nSign = det < 0 ? -1.0 : 1.0;
        for (const Json& pj : meshes.array[mi].at("primitives").array) {
          const int mode = pj.at("mode").isNumber() ? static_cast<int>(pj.at("mode").number) : 4;
          if (mode != 4) {
            if (std::find(m.ignored.begin(), m.ignored.end(), "points and lines") == m.ignored.end()) m.ignored.push_back("points and lines");
            continue;
          }
          if (pj.at("extensions").has("KHR_draco_mesh_compression")) return fail(why, "the model needs KHR_draco_mesh_compression (export it without compression)");
          const Json& at = pj.at("attributes");
          if (!at.at("POSITION").isNumber()) continue;
          Primitive p;
          p.nodeName = nodeName;
          p.meshName = meshName;
          p.drivableTag = primDrivable;
          p.colliderTag = primCollider;
          int c = 0;
          std::vector<float> pos;
          if (!floats(static_cast<int>(at.at("POSITION").number), pos, c) || c != 3) return fail(why, why && !why->empty() ? *why : "positions that are not x, y, z");
          if (at.at("NORMAL").isNumber()) {
            std::vector<float> nor;
            if (floats(static_cast<int>(at.at("NORMAL").number), nor, c) && c == 3 && nor.size() == pos.size()) p.normal = std::move(nor);
          }
          if (at.at("TEXCOORD_0").isNumber()) {
            std::vector<float> uv;
            if (floats(static_cast<int>(at.at("TEXCOORD_0").number), uv, c) && c == 2 && uv.size() / 2 == pos.size() / 3) p.uv = std::move(uv);
          }
          const size_t nv = pos.size() / 3;
          if (pj.at("indices").isNumber()) {
            std::vector<float> idx;
            if (!floats(static_cast<int>(pj.at("indices").number), idx, c) || c != 1) return fail(why, "indices that cannot be read");
            p.index.reserve(idx.size());
            for (float f : idx) {
              const uint32_t i = static_cast<uint32_t>(f);
              if (i >= nv) return fail(why, "an index past the vertices");
              p.index.push_back(i);
            }
          } else {
            for (uint32_t i = 0; i < nv; i++) p.index.push_back(i);
          }
          p.index.resize(p.index.size() / 3 * 3);
          if (det < 0)
            for (size_t i = 0; i + 2 < p.index.size(); i += 3) std::swap(p.index[i + 1], p.index[i + 2]);
          p.pos.resize(pos.size());
          for (size_t i = 0; i < nv; i++) {
            const double x = pos[i * 3], y = pos[i * 3 + 1], z = pos[i * 3 + 2];
            for (int k = 0; k < 3; k++) {
              const double v = world[k] * x + world[4 + k] * y + world[8 + k] * z + world[12 + k];
              p.pos[i * 3 + static_cast<size_t>(k)] = static_cast<float>(v);
              if (first) m.box[k] = m.box[3 + k] = v;
              m.box[k] = std::min(m.box[k], v);
              m.box[3 + k] = std::max(m.box[3 + k], v);
            }
            first = false;
            if (!p.normal.empty()) {
              const double nx = p.normal[i * 3], ny = p.normal[i * 3 + 1], nz = p.normal[i * 3 + 2];
              const double ox = (c00 * nx + c01 * ny + c02 * nz) * nSign;
              const double oy = (c10 * nx + c11 * ny + c12 * nz) * nSign;
              const double oz = (c20 * nx + c21 * ny + c22 * nz) * nSign;
              const double len = std::hypot(ox, oy, oz);
              p.normal[i * 3] = static_cast<float>(len > 0 ? ox / len : 0);
              p.normal[i * 3 + 1] = static_cast<float>(len > 0 ? oy / len : 0);
              p.normal[i * 3 + 2] = static_cast<float>(len > 0 ? oz / len : 0);
            }
          }
          p.material = pj.at("material").isNumber() && static_cast<size_t>(pj.at("material").number) < m.materials.size() ? static_cast<int>(pj.at("material").number) : -1;
          if (p.material >= 0) {
            const std::string& matName = m.materials[static_cast<size_t>(p.material)].name;
            if (isDrivableName(matName)) p.drivableTag = true;
            if (isColliderName(matName)) p.colliderTag = true;
          }
          m.triangles += p.index.size() / 3;
          m.vertices += nv;
          if (!p.index.empty()) m.prims.push_back(std::move(p));
        }
      }
      if (n.at("children").isArray())
        for (const Json& ch : n.at("children").array)
          if (!walk(static_cast<int>(num(ch, -1)), world, nodeDrivable, nodeCollider)) return false;
      depth--;
      return true;
    };
    for (int r : roots)
      if (!walk(r, IDENTITY, false, false)) return false;
    if (m.prims.empty()) return fail(why, "the model has no triangles");
    return true;
  }

  /**
   * @brief Parses meshes, nodes, and scene roots into a transform-preserving `HierarchyModel`.
   *
   * Unlike `read()`, mesh primitives keep their raw mesh-local vertex coordinates and normals
   * so multiple nodes can instantiate the same mesh and runtime controllers (`ExpVehicleRig`,
   * `PeopleRenderer`, `DrivetrainView`) can articulate doors, wheels, cranes, and limbs by
   * mutating the corresponding `Group` transforms.
   *
   * After extracting all `meshes[]` and `nodes[]`, performs a validation and bounds pass
   * (`walkBounds`, guarded to depth <= 64 against rings) to compute rest-pose world AABB
   * `m.box`, `m.triangles`, and `m.vertices`.
   */
  bool readHierarchy(const std::function<const Bytes*(const std::string&)>& file, HierarchyModel& m) {
    if (!readResources(file, m.images, m.materials, m.generator, nullptr)) return false;
    const Json& meshes = doc.at("meshes");
    if (meshes.isArray()) {
      m.meshes.reserve(meshes.array.size());
      for (const Json& mj : meshes.array) {
        MeshData md;
        md.name = mj.at("name").asStr();
        if (mj.at("primitives").isArray()) {
          for (const Json& pj : mj.at("primitives").array) {
            const int mode = pj.at("mode").isNumber() ? static_cast<int>(pj.at("mode").number) : 4;
            if (mode != 4) continue;
            if (pj.at("extensions").has("KHR_draco_mesh_compression")) return fail(why, "the model needs KHR_draco_mesh_compression (export it without compression)");
            const Json& at = pj.at("attributes");
            if (!at.at("POSITION").isNumber()) continue;
            Primitive p;
            int c = 0;
            if (!floats(static_cast<int>(at.at("POSITION").number), p.pos, c) || c != 3) return fail(why, why && !why->empty() ? *why : "positions that are not x, y, z");
            if (at.at("NORMAL").isNumber()) {
              std::vector<float> nor;
              if (floats(static_cast<int>(at.at("NORMAL").number), nor, c) && c == 3 && nor.size() == p.pos.size()) p.normal = std::move(nor);
            }
            if (at.at("TEXCOORD_0").isNumber()) {
              std::vector<float> uv;
              if (floats(static_cast<int>(at.at("TEXCOORD_0").number), uv, c) && c == 2 && uv.size() / 2 == p.pos.size() / 3) p.uv = std::move(uv);
            }
            if (at.at("JOINTS_0").isNumber()) {
              std::vector<float> ji;
              if (floats(static_cast<int>(at.at("JOINTS_0").number), ji, c) && c == 4 && ji.size() / 4 == p.pos.size() / 3) p.skinIndex = std::move(ji);
            }
            if (at.at("WEIGHTS_0").isNumber()) {
              std::vector<float> wt;
              if (floats(static_cast<int>(at.at("WEIGHTS_0").number), wt, c) && c == 4 && wt.size() / 4 == p.pos.size() / 3) p.skinWeight = std::move(wt);
            }
            const size_t nv = p.pos.size() / 3;
            if (pj.at("indices").isNumber()) {
              std::vector<float> idx;
              if (!floats(static_cast<int>(pj.at("indices").number), idx, c) || c != 1) return fail(why, "indices that cannot be read");
              p.index.reserve(idx.size());
              for (float f : idx) {
                const uint32_t i = static_cast<uint32_t>(f);
                if (i >= nv) return fail(why, "an index past the vertices");
                p.index.push_back(i);
              }
            } else {
              p.index.reserve(nv);
              for (uint32_t i = 0; i < nv; i++) p.index.push_back(i);
            }
            p.index.resize(p.index.size() / 3 * 3);
            p.material = pj.at("material").isNumber() && static_cast<size_t>(pj.at("material").number) < m.materials.size() ? static_cast<int>(pj.at("material").number) : -1;
            if (!p.index.empty()) md.prims.push_back(std::move(p));
          }
        }
        m.meshes.push_back(std::move(md));
      }
    }
    const Json& nodes = doc.at("nodes");
    if (!nodes.isArray()) return fail(why, "the model has no nodes");
    const Json& skins = doc.at("skins");
    if (skins.isArray()) {
      m.skins.reserve(skins.array.size());
      for (const Json& sj : skins.array) {
        SkinData sd;
        sd.name = sj.at("name").asStr();
        if (sj.at("joints").isArray()) {
          sd.joints.reserve(sj.at("joints").array.size());
          for (const Json& j : sj.at("joints").array) {
            const int ni = static_cast<int>(num(j, -1));
            if (ni >= 0 && static_cast<size_t>(ni) < nodes.array.size()) sd.joints.push_back(ni);
          }
        }
        if (sj.at("inverseBindMatrices").isNumber()) {
          std::vector<float> ibm;
          int c = 0;
          if (floats(static_cast<int>(sj.at("inverseBindMatrices").number), ibm, c) && c == 16) {
            const size_t count = ibm.size() / 16;
            sd.inverseBindMatrices.resize(count);
            for (size_t i = 0; i < count; i++) {
              for (int k = 0; k < 16; k++) {
                sd.inverseBindMatrices[i].elements[k] = static_cast<double>(ibm[i * 16u + static_cast<size_t>(k)]);
              }
            }
          }
        }
        if (sd.inverseBindMatrices.size() < sd.joints.size()) {
          sd.inverseBindMatrices.resize(sd.joints.size());
        }
        m.skins.push_back(std::move(sd));
      }
    }
    m.nodes.reserve(nodes.array.size());
    for (const Json& n : nodes.array) {
      Node nd;
      nd.name = n.at("name").asStr();
      if (n.at("matrix").isArray() && n.at("matrix").array.size() == 16) {
        nd.hasMatrix = true;
        for (int i = 0; i < 16; i++) nd.matrix[static_cast<size_t>(i)] = num(n.at("matrix").array[static_cast<size_t>(i)]);
      } else {
        if (n.at("translation").isArray() && n.at("translation").array.size() == 3)
          for (int i = 0; i < 3; i++) nd.translation[static_cast<size_t>(i)] = num(n.at("translation").array[static_cast<size_t>(i)]);
        if (n.at("rotation").isArray() && n.at("rotation").array.size() == 4)
          for (int i = 0; i < 4; i++) nd.rotation[static_cast<size_t>(i)] = num(n.at("rotation").array[static_cast<size_t>(i)]);
        if (n.at("scale").isArray() && n.at("scale").array.size() == 3)
          for (int i = 0; i < 3; i++) nd.scale[static_cast<size_t>(i)] = num(n.at("scale").array[static_cast<size_t>(i)]);
      }
      if (n.at("mesh").isNumber()) {
        const int mi = static_cast<int>(n.at("mesh").number);
        if (mi < 0 || static_cast<size_t>(mi) >= m.meshes.size()) return fail(why, "a mesh that is not there");
        nd.mesh = mi;
      }
      if (n.at("skin").isNumber()) {
        const int si = static_cast<int>(n.at("skin").number);
        if (si >= 0 && static_cast<size_t>(si) < m.skins.size()) nd.skin = si;
      }
      if (n.at("children").isArray()) {
        for (const Json& ch : n.at("children").array) {
          const int ci = static_cast<int>(num(ch, -1));
          if (ci < 0 || static_cast<size_t>(ci) >= nodes.array.size()) return fail(why, "a child node that is not there");
          nd.children.push_back(ci);
        }
      }
      m.nodes.push_back(std::move(nd));
    }
    const Json& anims = doc.at("animations");
    if (anims.isArray()) {
      m.animations.reserve(anims.array.size());
      for (const Json& aj : anims.array) {
        AnimationClip clip;
        clip.name = aj.at("name").asStr();
        const Json& samplers = aj.at("samplers");
        if (aj.at("channels").isArray() && samplers.isArray()) {
          for (const Json& ch : aj.at("channels").array) {
            const Json& tgt = ch.at("target");
            if (!tgt.isObject()) continue;
            const std::string pathStr = tgt.at("path").asStr();
            AnimationTrack tr;
            if (pathStr == "translation") tr.path = AnimPath::Translation;
            else if (pathStr == "rotation") tr.path = AnimPath::Rotation;
            else if (pathStr == "scale") tr.path = AnimPath::Scale;
            else continue;
            if (tgt.at("node").isNumber()) tr.targetNodeIndex = static_cast<int>(tgt.at("node").number);
            if (tr.targetNodeIndex >= 0 && static_cast<size_t>(tr.targetNodeIndex) < m.nodes.size()) {
              tr.targetNodeName = m.nodes[static_cast<size_t>(tr.targetNodeIndex)].name;
            }
            const int si = ch.at("sampler").isNumber() ? static_cast<int>(ch.at("sampler").number) : -1;
            if (si < 0 || static_cast<size_t>(si) >= samplers.array.size()) continue;
            const Json& sm = samplers.array[static_cast<size_t>(si)];
            const std::string interp = sm.at("interpolation").asStr();
            if (interp == "STEP") tr.interpolation = AnimInterpolation::Step;
            else if (interp == "CUBICSPLINE") tr.interpolation = AnimInterpolation::CubicSpline;
            else tr.interpolation = AnimInterpolation::Linear;
            std::vector<float> times;
            int c = 0;
            if (sm.at("input").isNumber()) {
              if (!floats(static_cast<int>(sm.at("input").number), times, c) || c != 1) continue;
            }
            std::vector<float> values;
            if (sm.at("output").isNumber()) {
              if (!floats(static_cast<int>(sm.at("output").number), values, c)) continue;
            }
            if (times.empty() || values.empty()) continue;
            tr.times = std::move(times);
            tr.values = std::move(values);
            clip.duration = std::max(clip.duration, static_cast<double>(tr.times.back()));
            clip.tracks.push_back(std::move(tr));
          }
        }
        if (!clip.tracks.empty()) m.animations.push_back(std::move(clip));
      }
    }
    m.roots = sceneRoots();
    bool first = true;
    int depth = 0;
    std::function<bool(int, const Mat&)> walkBounds = [&](int ni, const Mat& parent) -> bool {
      if (ni < 0 || static_cast<size_t>(ni) >= m.nodes.size()) return fail(why, "a node that is not there");
      if (++depth > 64) return fail(why, "nodes nested too deep (or in a ring)");
      const Json& nj = nodes.array[static_cast<size_t>(ni)];
      const Mat world = mul(parent, nodeMatrix(nj));
      const Node& nd = m.nodes[static_cast<size_t>(ni)];
      if (nd.mesh >= 0) {
        for (const Primitive& p : m.meshes[static_cast<size_t>(nd.mesh)].prims) {
          const size_t nv = p.pos.size() / 3;
          m.triangles += p.index.size() / 3;
          m.vertices += nv;
          for (size_t i = 0; i < nv; i++) {
            const double x = p.pos[i * 3], y = p.pos[i * 3 + 1], z = p.pos[i * 3 + 2];
            for (int k = 0; k < 3; k++) {
              const double v = world[k] * x + world[4 + k] * y + world[8 + k] * z + world[12 + k];
              if (first) m.box[k] = m.box[3 + k] = v;
              m.box[k] = std::min(m.box[k], v);
              m.box[3 + k] = std::max(m.box[3 + k], v);
            }
            first = false;
          }
        }
      }
      for (int ch : nd.children)
        if (!walkBounds(ch, world)) return false;
      depth--;
      return true;
    };
    for (int r : m.roots)
      if (!walkBounds(r, IDENTITY)) return false;
    if (m.triangles == 0) return fail(why, "the model has no triangles");
    return true;
  }
};

/**
 * @brief Populates `r.buffers` from the document's `buffers[]` entries.
 *
 * Resolution order per buffer `i`:
 * 1. No `uri` property: binds `glbChunk` for buffer index 0 (GLB BIN chunk); fails for `i > 0`
 *    or when no BIN chunk is present.
 * 2. `data:` base64 URI: decoded inline via `dataUri()`.
 * 3. External relative URI: percent-unescaped and fetched through `file(uri)`; fails with a
 *    user-facing message if the `.bin` file is missing.
 */
bool loadBuffers(Reader& r, const std::function<const Bytes*(const std::string&)>& file, const Bytes* glbChunk) {
  if (!r.doc.at("buffers").isArray()) return true;
  for (size_t i = 0; i < r.doc.at("buffers").array.size(); i++) {
    const Json& b = r.doc.at("buffers").array[i];
    if (!b.at("uri").isString()) {
      if (i == 0 && glbChunk) {
        r.buffers.push_back(*glbChunk);
        continue;
      }
      return fail(r.why, "a buffer without its bytes");
    }
    if (std::optional<Bytes> d = dataUri(b.at("uri").str)) {
      r.buffers.push_back(std::move(*d));
      continue;
    }
    const Bytes* f = file ? file(unescape(b.at("uri").str)) : nullptr;
    if (!f) return fail(r.why, "the file " + b.at("uri").str + " is missing (pick the .gltf with its .bin, or a .glb)");
    r.buffers.push_back(*f);
  }
  return true;
}

/**
 * @brief Demultiplexes a GLB 2.0 byte stream into its JSON chunk view and optional BIN chunk copy.
 *
 * Validates the 12-byte GLB header via `isGlb()`, clamps `total` to `min(headerLength, bytes.size())`,
 * and iterates 4-byte-aligned chunks (`at += 8 + ((len + 3) & ~3u)`), capturing the first
 * JSON chunk (`type == 0x4E4F534A`, `"JSON"`) as a zero-copy `std::string_view` and the
 * first binary chunk (`type == 0x004E4942`, `"BIN\0"`) into `bin`. Rejects truncated chunks
 * extending beyond `total` and containers missing a JSON chunk.
 */
bool splitGlb(const Bytes& bytes, std::string_view& json, Bytes& bin, std::string* why) {
  if (!isGlb(bytes)) return fail(why, "not a glTF binary (.glb)");
  const size_t total = std::min<size_t>(le32(bytes.data() + 8), bytes.size());
  size_t at = 12;
  bool haveJson = false;
  while (at + 8 <= total) {
    const uint32_t len = le32(bytes.data() + at), type = le32(bytes.data() + at + 4);
    if (at + 8 + len > total) return fail(why, "a chunk reaches past the end of the file");
    if (type == 0x4E4F534A && !haveJson) {
      json = std::string_view(reinterpret_cast<const char*>(bytes.data() + at + 8), len);
      haveJson = true;
    } else if (type == 0x004E4942 && bin.empty()) {
      bin.assign(bytes.begin() + static_cast<long>(at + 8), bytes.begin() + static_cast<long>(at + 8 + len));
    }
    at += 8 + ((len + 3) & ~3u);
  }
  return haveJson ? true : fail(why, "a .glb without its JSON");
}

/**
 * @brief Detached coroutine decoding compressed image bytes into an existing engine `Texture`.
 *
 * Awaits `decodeImage()` on the platform host (Web `createImageBitmap` / native libpng+stb),
 * swaps the decoded handle into `t`, frees any previous owned handle to prevent leaks, sets
 * `ownsImage = true` and `releaseSourceAfterUpload = true` (instructing
 * `Renderer::Impl::useTexture()` to release the CPU image handle immediately after GPU upload,
 * halving browser RAM/VRAM residency), updates `(width, height)`, and increments `t->version`
 * via `t->needsUpdate()` so the next render frame uploads the newly decoded texture.
 */
/** Global decode throttle: prevents a single multi-texture GLB from launching
 *  dozens of concurrent createImageBitmap decompressions on the main thread. */
struct DecodeThrottle {
  int active = 0;
  int maxConcurrent = 2;
  std::deque<Resolver<void>> waiters;
};
DecodeThrottle& decodeThrottle() {
  static DecodeThrottle* q = new DecodeThrottle();
  return *q;
}

Task<void> acquireDecodeSlot() {
  DecodeThrottle& q = decodeThrottle();
  if (q.active < q.maxConcurrent) {
    q.active++;
    co_return;
  }
  Resolver<void> r;
  q.waiters.push_back(r);
  co_await r.task();
  // The releaser hands its slot directly to this waiter (active stays unchanged).
}

void releaseDecodeSlot() {
  DecodeThrottle& q = decodeThrottle();
  if (!q.waiters.empty()) {
    Resolver<void> next = q.waiters.front();
    q.waiters.pop_front();
    next.resolve();
  } else if (q.active > 0) {
    q.active--;
  }
}

Task<void> decodeInto(TexturePtr t, Bytes bytes, std::string mime) {
  if (!t) co_return;
  co_await acquireDecodeSlot();
  fs::Image img;
  try {
    img = co_await decodeImage(std::move(bytes), mime.empty() ? "image/png" : mime);
  } catch (...) {
    releaseDecodeSlot();
    throw;
  }
  if (img) {
    if (t->ownsImage && t->image > 0) {
      fs::Image old;
      old.handle = t->image;
      freeImage(old);
    }
    t->image = img.handle;
    t->ownsImage = true;
    t->releaseSourceAfterUpload = true;
    t->width = img.width;
    t->height = img.height;
    t->needsUpdate();
  }
  releaseDecodeSlot();
}

}  // namespace

/** @brief Returns true if `b` is at least 20 bytes and starts with `"glTF"` + little-endian version `2`. */
bool isGlb(const Bytes& b) { return b.size() >= 20 && b[0] == 'g' && b[1] == 'l' && b[2] == 'T' && b[3] == 'F' && le32(b.data() + 4) == 2; }

/**
 * @brief Detects PNG (`89 50 4E 47`), JPEG (`FF D8 FF`), or WebP (`RIFF....WEBP`) from magic bytes.
 *
 * Returns `""` if the buffer is too short or matches none of the three supported formats.
 */
std::string imageMime(const Bytes& b) {
  if (b.size() >= 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') return "image/png";
  if (b.size() >= 3 && b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF) return "image/jpeg";
  if (b.size() >= 12 && std::memcmp(b.data(), "RIFF", 4) == 0 && std::memcmp(b.data() + 8, "WEBP", 4) == 0) return "image/webp";
  return "";
}

/** @brief Splits a GLB container, parses its JSON and BIN chunk, and flattens geometry into `out`. */
bool parseGlb(const Bytes& bytes, Model& out, std::string* why) {
  std::string_view json;
  Bytes bin;
  if (!splitGlb(bytes, json, bin, why)) return false;
  Reader r;
  r.why = why;
  if (!Json::parse(json, r.doc) || !r.doc.isObject()) return fail(why, "its JSON cannot be read");
  if (!loadBuffers(r, nullptr, &bin)) return false;
  out = Model();
  return r.read(nullptr, out);
}

/** @brief Parses standalone `.gltf` JSON text, resolves external buffers/images via `file`, and flattens into `out`. */
bool parseGltf(std::string_view json, const std::function<const Bytes*(const std::string&)>& file, Model& out, std::string* why) {
  Reader r;
  r.why = why;
  if (!Json::parse(json, r.doc) || !r.doc.isObject()) return fail(why, "its JSON cannot be read");
  if (!loadBuffers(r, file, nullptr)) return false;
  out = Model();
  return r.read(file, out);
}

/**
 * @brief Consolidates a `.gltf` JSON document and all referenced buffers/images into a single GLB 2.0 file.
 *
 * Algorithm:
 * 1. Loads all referenced buffers via `loadBuffers()` and concatenates them into one
 *    contiguous `bin` vector, padding each buffer start to a 4-byte boundary (`0x00`).
 * 2. Rebases every existing `bufferView` onto `buffer: 0` with `byteOffset += base[oldBuf]`.
 * 3. For each `images[]` entry carrying a `uri`, decodes inline `data:` bytes or loads the
 *    external file (subject to optional `keep(uri)`). Missing or filtered-out images receive
 *    a zero-length `bufferView` placeholder so existing `textures[].source` indices remain
 *    valid; kept images are appended at a 4-byte boundary with sniffed `mimeType`.
 * 4. Replaces `buffers` with a single `{ byteLength }` entry, stringifies the rewritten JSON
 *    (space-padded to a 4-byte boundary per GLB 2.0 §4.4.1), and emits the 12-byte GLB header,
 *    JSON chunk (`0x4E4F534A`), and BIN chunk (`0x004E4942`).
 */
Bytes packGlb(std::string_view json, const std::function<const Bytes*(const std::string&)>& file, std::string* why, const std::function<bool(const std::string&)>& keep) {
  Reader r;
  r.why = why;
  if (!Json::parse(json, r.doc) || !r.doc.isObject()) {
    fail(why, "its JSON cannot be read");
    return {};
  }
  if (!loadBuffers(r, file, nullptr)) return {};
  Json doc = r.doc;
  // one buffer: the old ones one after the other (each at a multiple of 4), the pictures after them
  Bytes bin;
  std::vector<size_t> base;
  for (const Bytes& b : r.buffers) {
    while (bin.size() % 4) bin.push_back(0);
    base.push_back(bin.size());
    bin.insert(bin.end(), b.begin(), b.end());
  }
  if (doc.at("bufferViews").isArray())
    for (Json& v : doc.object["bufferViews"].array) {
      const size_t bi = static_cast<size_t>(std::max(0.0, num(v.at("buffer"))));
      v.set("buffer", Json(0));
      v.set("byteOffset", Json(static_cast<double>((bi < base.size() ? base[bi] : 0) + static_cast<size_t>(std::max(0.0, num(v.at("byteOffset")))))));
    }
  if (!doc.at("bufferViews").isArray()) doc.set("bufferViews", Json::makeArray());
  if (doc.at("images").isArray())
    for (Json& im : doc.object["images"].array) {
      if (!im.at("uri").isString()) continue;
      const std::string uri = im.at("uri").str;
      Bytes bytes;
      if (std::optional<Bytes> d = dataUri(uri)) bytes = std::move(*d);
      else if (!keep || keep(unescape(uri))) {
        const Bytes* f = file ? file(unescape(uri)) : nullptr;
        if (f) bytes = *f;
      }
      if (bytes.empty()) {
        // (left out, or not there: a picture without bytes – the textures naming it draw nothing)
        im.object.erase("uri");
        im.set("bufferView", Json(static_cast<double>(doc.at("bufferViews").array.size())));
        Json v = Json::makeObject();
        v.set("buffer", Json(0));
        v.set("byteOffset", Json(static_cast<double>(bin.size())));
        v.set("byteLength", Json(0));
        doc.object["bufferViews"].push(std::move(v));
        im.set("mimeType", Json("image/png"));
        continue;
      }
      while (bin.size() % 4) bin.push_back(0);
      Json v = Json::makeObject();
      v.set("buffer", Json(0));
      v.set("byteOffset", Json(static_cast<double>(bin.size())));
      v.set("byteLength", Json(static_cast<double>(bytes.size())));
      bin.insert(bin.end(), bytes.begin(), bytes.end());
      im.object.erase("uri");
      if (im.at("name").isNull()) im.set("name", Json(uri.rfind("data:", 0) == 0 ? std::string() : uri));
      im.set("bufferView", Json(static_cast<double>(doc.at("bufferViews").array.size())));
      const std::string mime = imageMime(bytes);
      im.set("mimeType", Json(mime.empty() ? std::string("image/png") : mime));
      doc.object["bufferViews"].push(std::move(v));
    }
  while (bin.size() % 4) bin.push_back(0);
  Json buffers = Json::makeArray();
  Json b0 = Json::makeObject();
  b0.set("byteLength", Json(static_cast<double>(bin.size())));
  buffers.push(std::move(b0));
  doc.set("buffers", std::move(buffers));
  std::string text = doc.stringify();
  while (text.size() % 4) text += ' ';
  Bytes out;
  out.insert(out.end(), {'g', 'l', 'T', 'F'});
  put32(out, 2);
  put32(out, static_cast<uint32_t>(12 + 8 + text.size() + 8 + bin.size()));
  put32(out, static_cast<uint32_t>(text.size()));
  put32(out, 0x4E4F534A);
  out.insert(out.end(), text.begin(), text.end());
  put32(out, static_cast<uint32_t>(bin.size()));
  put32(out, 0x004E4942);
  out.insert(out.end(), bin.begin(), bin.end());
  return out;
}

/** @brief Builds an engine `Group` from `model` using default Lambert materials (no custom `MaterialMaker`). */
ObjectPtr buildObject(const Model& model) { return buildObject(model, nullptr); }

/**
 * @brief Converts a flattened `Model` into an engine `Group("model")` of `Mesh` children.
 *
 * - **Textures**: Lazily creates one `Texture` per referenced `model.images[i]` with
 *   `srgb = true`, `flipY = false` (glTF top-left UV origin), and `Wrapping::Repeat`,
 *   immediately detaching `decodeInto()` so meshes render immediately (with a 1x1 white
 *   fallback pixel inside `Renderer::Impl::useTexture()`) and swap in the decoded image
 *   asynchronously.
 * - **Materials**: Deduplicates per `model.materials` index (plus one fallback slot for
 *   `pr.material < 0`, defaulting to linear gray `(0.8, 0.8, 0.8)`). Maps glTF `alphaMode`
 *   `"BLEND"` -> `transparent=true, depthWrite=false, opacity=base[3]`, `"MASK"` ->
 *   `alphaTest=alphaCutoff`, and `doubleSided` -> `Side::Double`. Invokes `maker(plain, m)`
 *   when provided (e.g., `skinmat::make` in `render/assetmodels.cpp` and `landmarks.cpp`),
 *   falling back to `lambert(plain)`.
 * - **Geometry**: Builds one `BufferGeometry` per `Primitive`, computing smooth vertex
 *   normals if `pr.normal` is empty, precomputing `boundingSphere` for frustum culling,
 *   and marking `mesh->castShadow = true`.
 */
std::vector<GeometryPtr> buildGeometries(const Model& model) {
  std::vector<GeometryPtr> geos;
  geos.reserve(model.prims.size());
  for (const Primitive& pr : model.prims) {
    auto geo = make<BufferGeometry>();
    geo->setAttribute("position", attr(pr.pos, 3));
    if (!pr.uv.empty()) geo->setAttribute("uv", attr(pr.uv, 2));
    geo->setIndex(pr.index);
    if (!pr.normal.empty()) geo->setAttribute("normal", attr(pr.normal, 3));
    else geo->computeVertexNormals();
    geo->computeBoundingSphere();
    geos.push_back(std::move(geo));
  }
  return geos;
}

// --- 2.6 lane t: each material through a maker (the detailed materials: render/skinmat.h) ---
ObjectPtr buildObject(const Model& model, const std::vector<GeometryPtr>& prebuiltGeos, const MaterialMaker& maker) {
  auto group = make<Group>();
  group->name = "model";
  // the pictures, each one texture shared by the materials that use it (decoded when the host has done so)
  std::vector<TexturePtr> textures(model.images.size());
  const auto texture = [&](int i) -> TexturePtr {
    if (i < 0 || static_cast<size_t>(i) >= model.images.size() || model.images[i].bytes.empty()) return nullptr;
    if (!textures[i]) {
      auto t = std::make_shared<Texture>();
      t->srgb = true;
      t->flipY = false;  // (glTF's uv start at the top left)
      t->wrapS = t->wrapT = Wrapping::Repeat;
      decodeInto(t, model.images[i].bytes, model.images[i].mime).detach();
      textures[i] = t;
    }
    return textures[i];
  };
  std::vector<MaterialPtr> mats(model.materials.size() + 1);
  const auto material = [&](int i) -> MaterialPtr {
    const size_t k = i < 0 ? model.materials.size() : static_cast<size_t>(i);
    if (mats[k]) return mats[k];
    MaterialParams p;
    if (i < 0) {
      p.color = Color(0.8, 0.8, 0.8);
    } else {
      const Material& m = model.materials[i];
      // glTF baseColorFactor is linear sRGB, which matches Color(r, g, b) working space directly
      p.color = Color(m.base[0], m.base[1], m.base[2]);
      p.map = texture(m.baseTex);
      if (m.emissive[0] > 0 || m.emissive[1] > 0 || m.emissive[2] > 0 || m.emissiveTex >= 0) {
        p.emissive = Color(m.emissive[0], m.emissive[1], m.emissive[2]);
        p.emissiveMap = texture(m.emissiveTex);
      }
      if (m.alphaMode == "BLEND") {
        p.transparent = true;
        p.opacity = m.base[3];
        p.depthWrite = false;
      } else if (m.alphaMode == "MASK") {
        p.alphaTest = m.alphaCutoff;
      }
      p.side = m.doubleSided ? Side::Double : Side::Front;
      p.name = m.name;
    }
    if (maker && i >= 0) mats[k] = maker(p, model.materials[i]);
    if (!mats[k]) mats[k] = lambert(p);
    return mats[k];
  };
  const bool reusePrebuilt = prebuiltGeos.size() == model.prims.size();
  for (size_t pi = 0; pi < model.prims.size(); pi++) {
    const Primitive& pr = model.prims[pi];
    GeometryPtr geo = reusePrebuilt ? prebuiltGeos[pi] : nullptr;
    if (!geo) {
      geo = make<BufferGeometry>();
      geo->setAttribute("position", attr(pr.pos, 3));
      if (!pr.uv.empty()) geo->setAttribute("uv", attr(pr.uv, 2));
      geo->setIndex(pr.index);
      if (!pr.normal.empty()) geo->setAttribute("normal", attr(pr.normal, 3));
      else geo->computeVertexNormals();
      geo->computeBoundingSphere();
    }
    auto mesh = make<Mesh>(geo, material(pr.material));
    mesh->castShadow = true;
    group->add(mesh);
  }
  return group;
}

ObjectPtr buildObject(const Model& model, const MaterialMaker& maker) {
  return buildObject(model, buildGeometries(model), maker);
}


/**
 * @brief Creates a linear-space (`srgb = false`, `flipY = false`, `Wrapping::Repeat`) data texture.
 *
 * Used by PBR material makers (`render/vehiclestream.cpp`, `render/assetmodels.cpp`,
 * `render/landmarks.cpp`, `render/racetrack.cpp`, `render/offroad.cpp`) for tangent-space
 * normal maps, metallic-roughness maps, and ambient occlusion maps where sRGB gamma
 * decoding would corrupt numeric channel values.
 */
TexturePtr mapTexture(const Image& image) {
  if (image.bytes.empty()) return nullptr;
  auto t = std::make_shared<Texture>();
  t->srgb = false;
  t->flipY = false;
  t->wrapS = t->wrapT = Wrapping::Repeat;
  decodeInto(t, image.bytes, image.mime).detach();
  return t;
}

/**
 * @brief Extracts pixel `(w, h)` from PNG, JPEG, or WebP headers without decompressing image data.
 *
 * Format layouts parsed:
 * - **PNG** (`>= 24` bytes): big-endian 32-bit width/height at offsets `16..19` and `20..23`
 *   inside the mandatory leading `IHDR` chunk.
 * - **JPEG** (`FF D8`): walks marker segments skipping `0xFF` fill bytes and standalone
 *   markers (`SOI`/`RST0..7`/`TEM`), returning big-endian height/width at `at + 5`/`at + 7`
 *   on the first Start-Of-Frame marker (`0xC0..0xCF` excluding `0xC4` DHT, `0xC8` JPG, `0xCC` DAC).
 * - **WebP** (`RIFF....WEBP`, `>= 30` bytes):
 *   - `VP8X` extended header: 24-bit little-endian `(width - 1)` at `24..26`, `(height - 1)` at `27..29`.
 *   - `VP8 ` lossy keyframe: 14-bit little-endian width/height at `26..27` and `28..29`.
 *   - `VP8L` lossless stream: 14-bit `(width - 1)` in bits `0..13` and `(height - 1)` in bits `14..27` at offset `21`.
 */
bool imageSize(const Bytes& b, int& w, int& h) {
  const auto be16 = [&](size_t i) { return (static_cast<int>(b[i]) << 8) | b[i + 1]; };
  if (b.size() >= 24 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') {
    w = (be16(16) << 16) | be16(18);
    h = (be16(20) << 16) | be16(22);
    return w > 0 && h > 0;
  }
  if (b.size() >= 4 && b[0] == 0xFF && b[1] == 0xD8) {
    // the frame's head (SOF0 … SOF15, but the tables DHT, JPG, DAC) among the segments
    size_t at = 2;
    while (at + 9 < b.size()) {
      if (b[at] != 0xFF) return false;
      const uint8_t marker = b[at + 1];
      if (marker == 0xFF) {
        at++;
        continue;
      }
      if (marker >= 0xC0 && marker <= 0xCF && marker != 0xC4 && marker != 0xC8 && marker != 0xCC) {
        h = be16(at + 5);
        w = be16(at + 7);
        return w > 0 && h > 0;
      }
      if (marker == 0xD8 || (marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) {
        at += 2;
        continue;
      }
      at += 2 + static_cast<size_t>(be16(at + 2));
    }
    return false;
  }
  if (b.size() >= 30 && std::memcmp(b.data(), "RIFF", 4) == 0 && std::memcmp(b.data() + 8, "WEBP", 4) == 0) {
    if (std::memcmp(b.data() + 12, "VP8X", 4) == 0) {
      w = 1 + (b[24] | (b[25] << 8) | (b[26] << 16));
      h = 1 + (b[27] | (b[28] << 8) | (b[29] << 16));
      return true;
    }
    if (std::memcmp(b.data() + 12, "VP8 ", 4) == 0) {
      w = (b[26] | (b[27] << 8)) & 0x3fff;
      h = (b[28] | (b[29] << 8)) & 0x3fff;
      return w > 0 && h > 0;
    }
    if (std::memcmp(b.data() + 12, "VP8L", 4) == 0) {
      const uint32_t bits = le32(b.data() + 21);
      w = 1 + static_cast<int>(bits & 0x3fff);
      h = 1 + static_cast<int>((bits >> 14) & 0x3fff);
      return true;
    }
  }
  return false;
}

/**
 * @brief Sums estimated decoded texel counts (`width * height`) across all non-empty model images.
 *
 * Any non-empty image whose header `imageSize()` cannot parse conservatively counts as
 * `1024 * 1024` pixels so VRAM budgeting never underestimates unknown formats.
 */
double picturePixels(const Model& model) {
  double n = 0;
  for (const Image& im : model.images) {
    if (im.bytes.empty()) continue;
    int w = 0, h = 0;
    n += imageSize(im.bytes, w, h) ? static_cast<double>(w) * h : 1024.0 * 1024.0;
  }
  return n;
}

/**
 * @brief Repacks an existing single-buffer GLB 2.0 file with replacement bytes for selected images.
 *
 * Requires `buffers.size() == 1` with no external `uri` (all data embedded in the BIN chunk).
 * Builds an inverse table `imageOf[bufferViewIndex]` mapping image buffer views back to their
 * `images[]` index, streams every `bufferView` into a new 4-byte-aligned BIN payload (copying
 * untouched geometry views verbatim and splicing replacement image bytes from `with(imgIdx)`
 * while updating `byteOffset`, `byteLength`, and `mimeType`), and emits a freshly framed GLB.
 */
Bytes rebuildGlb(const Bytes& glb, const std::function<const Bytes*(size_t)>& with, std::string* why) {
  std::string_view json;
  Bytes bin;
  if (!splitGlb(glb, json, bin, why)) return {};
  Json doc;
  if (!Json::parse(json, doc) || !doc.isObject()) {
    fail(why, "its JSON cannot be read");
    return {};
  }
  if (!doc.at("bufferViews").isArray() || !doc.at("buffers").isArray() || doc.at("buffers").array.size() != 1 || doc.at("buffers").array[0].at("uri").isString()) {
    fail(why, "its pictures are not inside the file");
    return {};
  }
  // which view is which picture's
  const size_t views = doc.at("bufferViews").array.size();
  std::vector<long> imageOf(views, -1);
  if (doc.at("images").isArray())
    for (size_t i = 0; i < doc.at("images").array.size(); i++) {
      const Json& v = doc.at("images").array[i].at("bufferView");
      if (v.isNumber() && v.number >= 0 && static_cast<size_t>(v.number) < views) imageOf[static_cast<size_t>(v.number)] = static_cast<long>(i);
    }
  Bytes out;
  for (size_t k = 0; k < views; k++) {
    Json& v = doc.object["bufferViews"].array[k];
    const size_t off = static_cast<size_t>(std::max(0.0, num(v.at("byteOffset")))), len = static_cast<size_t>(std::max(0.0, num(v.at("byteLength"))));
    if (off + len > bin.size()) {
      fail(why, "a buffer view reaches past the end of the file");
      return {};
    }
    const Bytes* other = imageOf[k] >= 0 && with ? with(static_cast<size_t>(imageOf[k])) : nullptr;
    while (out.size() % 4) out.push_back(0);
    v.set("byteOffset", Json(static_cast<double>(out.size())));
    if (other) {
      v.set("byteLength", Json(static_cast<double>(other->size())));
      out.insert(out.end(), other->begin(), other->end());
      const std::string mime = imageMime(*other);
      if (!mime.empty()) doc.object["images"].array[static_cast<size_t>(imageOf[k])].set("mimeType", Json(mime));
    } else {
      out.insert(out.end(), bin.begin() + static_cast<long>(off), bin.begin() + static_cast<long>(off + len));
    }
  }
  while (out.size() % 4) out.push_back(0);
  doc.object["buffers"].array[0].set("byteLength", Json(static_cast<double>(out.size())));
  std::string text = doc.stringify();
  while (text.size() % 4) text += ' ';
  Bytes file;
  file.insert(file.end(), {'g', 'l', 'T', 'F'});
  put32(file, 2);
  put32(file, static_cast<uint32_t>(12 + 8 + text.size() + 8 + out.size()));
  put32(file, static_cast<uint32_t>(text.size()));
  put32(file, 0x4E4F534A);
  file.insert(file.end(), text.begin(), text.end());
  put32(file, static_cast<uint32_t>(out.size()));
  put32(file, 0x004E4942);
  file.insert(file.end(), out.begin(), out.end());
  return file;
}

/**
 * @brief Decimates a GLB 2.0 model to fit within `maxTriangles` and writes a clean GLB 2.0 file.
 *
 * Invoked by `editor/tools/phworld.cpp` and `editor/tools/asset_import.cpp` when imported
 * assets exceed triangle budgets.
 *
 * ### Algorithm Breakdown
 * 1. **Budget partitioning**: Classifies primitives with `alphaMode != "OPAQUE"` as foliage.
 *    Small opaque primitives (`<= 35%` of `maxTriangles` or `< 12%` of total triangles, such as
 *    tree trunks or small hardware parts) are preserved untouched; the remaining budget
 *    determines a shared retention ratio `keep` clamped to `[0.03, 0.98]`.
 * 2. **Foliage thinning (`decimateFoliage`)**: Detects consecutive triangle pairs sharing at
 *    least 2 vertex positions within `1e-6` squared distance (standard two-triangle leaf cards).
 *    Deterministically keeps or drops each quad/triangle via a 32-bit avalanche hash
 *    (`hash01Local`) and scales surviving vertices outward from their quad/triangle centroid
 *    by `f = min(2.2, 1 / sqrt(keep))` so total projected leaf area stays approximately
 *    constant (`keep * f^2 ~= 1`) without thinning the tree crown into bare branches.
 * 3. **Opaque clustering (`decimateOpaque`)**: Applies Rossignac-Borrel spatial vertex-grid
 *    clustering over the primitive's bounding box (`span`), quantizing each vertex into a
 *    20-bit-per-axis 60-bit cell key `(gx << 40) | (gy << 20) | gz`. Runs up to 3 adaptive
 *    resolution steps (`res` in `[3, 512]`) using `sqrt(want / kept)` feedback until the
 *    non-degenerate triangle count lands within `[0.7, 1.4] * want`. Merged vertices average
 *    positions and UVs and re-normalize summed normals (falling back to `(0, 1, 0)` on zero
 *    length). Falls back to `src` if clustering collapses all triangles.
 * 4. **Fresh GLB serialization**: Packs all original images, materials, and reduced primitives
 *    (emitting `UINT16` indices when `nVerts <= 65535`, `UINT32` otherwise, plus mandatory
 *    `POSITION` `min`/`max` bounds per glTF 2.0 §3.7.2.1) into a single-node GLB 2.0 binary.
 */
Bytes decimateGlb(const Bytes& glb, size_t maxTriangles, std::string* why) {
  if (maxTriangles == 0) return {};
  Model m;
  if (!parseGlb(glb, m, why)) return {};
  if (m.triangles <= maxTriangles || m.prims.empty()) return {};

  const auto isFoliage = [&](const Primitive& p) {
    if (p.material < 0 || static_cast<size_t>(p.material) >= m.materials.size()) return false;
    const Material& mat = m.materials[static_cast<size_t>(p.material)];
    return mat.alphaMode != "OPAQUE";
  };

  size_t opaqueSmall = 0, reducible = 0;
  for (const Primitive& p : m.prims) {
    const size_t t = p.index.size() / 3;
    const bool keepWhole = !isFoliage(p) && (t <= maxTriangles * 35 / 100 || t < m.triangles * 12 / 100);
    (keepWhole ? opaqueSmall : reducible) += t;
  }
  const double keep = std::clamp((static_cast<double>(maxTriangles) - static_cast<double>(std::min(opaqueSmall, maxTriangles / 2))) /
                                     std::max(1.0, static_cast<double>(reducible)),
                                 0.03, 0.98);

  const auto hash01Local = [](uint32_t n) -> double {
    n = (n ^ 61u) ^ (n >> 16);
    n *= 9u;
    n ^= (n >> 4);
    n *= 0x27d4eb2du;
    n ^= (n >> 15);
    return static_cast<double>(n & 0x00ffffffu) / static_cast<double>(0x01000000u);
  };

  auto decimateFoliage = [&](const Primitive& src, double k) -> Primitive {
    Primitive dst;
    dst.material = src.material;
    const size_t tris = src.index.size() / 3;
    const size_t nVerts = src.pos.size() / 3;
    const bool hasNor = src.normal.size() >= nVerts * 3;
    const bool hasUv = src.uv.size() >= nVerts * 2;
    const double f = std::min(2.2, 1.0 / std::sqrt(std::max(0.01, k)));

    auto sharesEdge = [&](uint32_t a0, uint32_t a1, uint32_t a2, uint32_t b0, uint32_t b1, uint32_t b2) {
      const uint32_t a[3] = {a0, a1, a2}, b[3] = {b0, b1, b2};
      int shared = 0;
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
          const float dx = src.pos[a[i] * 3] - src.pos[b[j] * 3];
          const float dy = src.pos[a[i] * 3 + 1] - src.pos[b[j] * 3 + 1];
          const float dz = src.pos[a[i] * 3 + 2] - src.pos[b[j] * 3 + 2];
          if (dx * dx + dy * dy + dz * dz < 1e-6f) {
            shared++;
            break;
          }
        }
      }
      return shared >= 2;
    };

    auto emit = [&](size_t first, size_t last) {
      double cx = 0, cy = 0, cz = 0;
      int nc = 0;
      for (size_t tr = first; tr < last; tr++)
        for (size_t c = 0; c < 3; c++) {
          const uint32_t v = src.index[tr * 3 + c];
          cx += src.pos[v * 3], cy += src.pos[v * 3 + 1], cz += src.pos[v * 3 + 2];
          nc++;
        }
      if (!nc) return;
      cx /= nc, cy /= nc, cz /= nc;
      for (size_t tr = first; tr < last; tr++) {
        for (size_t c = 0; c < 3; c++) {
          const uint32_t v = src.index[tr * 3 + c];
          const uint32_t nv = static_cast<uint32_t>(dst.pos.size() / 3);
          dst.pos.push_back(static_cast<float>(cx + (src.pos[v * 3] - cx) * f));
          dst.pos.push_back(static_cast<float>(cy + (src.pos[v * 3 + 1] - cy) * f));
          dst.pos.push_back(static_cast<float>(cz + (src.pos[v * 3 + 2] - cz) * f));
          if (hasNor) {
            dst.normal.push_back(src.normal[v * 3]);
            dst.normal.push_back(src.normal[v * 3 + 1]);
            dst.normal.push_back(src.normal[v * 3 + 2]);
          }
          if (hasUv) {
            dst.uv.push_back(src.uv[v * 2]);
            dst.uv.push_back(src.uv[v * 2 + 1]);
          }
          dst.index.push_back(nv);
        }
      }
    };

    for (size_t first = 0; first < tris;) {
      bool quad = false;
      if (first + 1 < tris)
        quad = sharesEdge(src.index[first * 3], src.index[first * 3 + 1], src.index[first * 3 + 2], src.index[(first + 1) * 3],
                          src.index[(first + 1) * 3 + 1], src.index[(first + 1) * 3 + 2]);
      if (quad) {
        if (hash01Local(static_cast<uint32_t>(first / 2) * 7u + 3u) < k) emit(first, first + 2);
        first += 2;
      } else {
        if (hash01Local(static_cast<uint32_t>(first) * 7u + 3u) < k) emit(first, first + 1);
        first += 1;
      }
    }
    return dst.index.empty() ? src : dst;
  };

  auto decimateOpaque = [&](const Primitive& src, double k) -> Primitive {
    const size_t tris = src.index.size() / 3;
    const size_t nVerts = src.pos.size() / 3;
    if (tris < 32 || k >= 0.99 || nVerts == 0) return src;
    const bool hasNor = src.normal.size() >= nVerts * 3;
    const bool hasUv = src.uv.size() >= nVerts * 2;
    double x0 = 1e18, y0 = 1e18, z0 = 1e18, x1 = -1e18, y1 = -1e18, z1 = -1e18;
    for (size_t i = 0; i < nVerts; i++) {
      x0 = std::min<double>(x0, src.pos[i * 3]), x1 = std::max<double>(x1, src.pos[i * 3]);
      y0 = std::min<double>(y0, src.pos[i * 3 + 1]), y1 = std::max<double>(y1, src.pos[i * 3 + 1]);
      z0 = std::min<double>(z0, src.pos[i * 3 + 2]), z1 = std::max<double>(z1, src.pos[i * 3 + 2]);
    }
    const double span = std::max({x1 - x0, y1 - y0, z1 - z0, 1e-4});
    const size_t want = std::max<size_t>(12, static_cast<size_t>(std::round(static_cast<double>(tris) * k)));
    double res = std::clamp(std::sqrt(static_cast<double>(want)) * 0.85, 4.0, 256.0);
    struct Cell {
      double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 0, u = 0, v = 0;
      uint32_t count = 0;
    };
    auto runAt = [&](double r, std::vector<uint32_t>& vc, std::vector<Cell>& cells) -> size_t {
      const double inv = r / span;
      std::unordered_map<uint64_t, uint32_t> table;
      cells.clear();
      vc.assign(nVerts, 0);
      for (size_t i = 0; i < nVerts; i++) {
        const uint64_t gx = static_cast<uint64_t>(std::clamp(static_cast<int64_t>(std::floor((src.pos[i * 3] - x0) * inv)), int64_t{0}, int64_t{1048575}));
        const uint64_t gy = static_cast<uint64_t>(std::clamp(static_cast<int64_t>(std::floor((src.pos[i * 3 + 1] - y0) * inv)), int64_t{0}, int64_t{1048575}));
        const uint64_t gz = static_cast<uint64_t>(std::clamp(static_cast<int64_t>(std::floor((src.pos[i * 3 + 2] - z0) * inv)), int64_t{0}, int64_t{1048575}));
        const uint64_t key = (gx << 40) | (gy << 20) | gz;
        auto [it, ins] = table.emplace(key, static_cast<uint32_t>(cells.size()));
        if (ins) cells.emplace_back();
        vc[i] = it->second;
        Cell& c = cells[it->second];
        c.px += src.pos[i * 3], c.py += src.pos[i * 3 + 1], c.pz += src.pos[i * 3 + 2];
        if (hasNor) c.nx += src.normal[i * 3], c.ny += src.normal[i * 3 + 1], c.nz += src.normal[i * 3 + 2];
        if (hasUv) c.u += src.uv[i * 2], c.v += src.uv[i * 2 + 1];
        c.count++;
      }
      size_t kept = 0;
      for (size_t tr = 0; tr < tris; tr++) {
        const uint32_t c0 = vc[src.index[tr * 3]], c1 = vc[src.index[tr * 3 + 1]], c2 = vc[src.index[tr * 3 + 2]];
        if (c0 != c1 && c1 != c2 && c2 != c0) kept++;
      }
      return kept;
    };
    std::vector<uint32_t> vc;
    std::vector<Cell> cells;
    size_t kept = runAt(res, vc, cells);
    for (int iter = 0; iter < 3; iter++) {
      if (kept >= want * 7 / 10 && kept <= want * 14 / 10) break;
      const double ratio = std::sqrt(static_cast<double>(want) / std::max<double>(1.0, static_cast<double>(kept)));
      const double next = std::clamp(res * std::clamp(ratio, 0.45, 2.2), 3.0, 512.0);
      if (std::abs(next - res) < 0.25) break;
      res = next;
      kept = runAt(res, vc, cells);
    }
    if (kept == 0) return src;
    Primitive dst;
    dst.material = src.material;
    std::vector<uint32_t> remap(cells.size(), UINT32_MAX);
    auto emitCell = [&](uint32_t cid) -> uint32_t {
      if (remap[cid] != UINT32_MAX) return remap[cid];
      const uint32_t id = static_cast<uint32_t>(dst.pos.size() / 3);
      remap[cid] = id;
      const Cell& c = cells[cid];
      const double inv = 1.0 / std::max<uint32_t>(1, c.count);
      dst.pos.push_back(static_cast<float>(c.px * inv));
      dst.pos.push_back(static_cast<float>(c.py * inv));
      dst.pos.push_back(static_cast<float>(c.pz * inv));
      if (hasNor) {
        const double nl = std::hypot(c.nx, c.ny, c.nz);
        if (nl > 1e-6) dst.normal.insert(dst.normal.end(), {static_cast<float>(c.nx / nl), static_cast<float>(c.ny / nl), static_cast<float>(c.nz / nl)});
        else dst.normal.insert(dst.normal.end(), {0.f, 1.f, 0.f});
      }
      if (hasUv) {
        dst.uv.push_back(static_cast<float>(c.u * inv));
        dst.uv.push_back(static_cast<float>(c.v * inv));
      }
      return id;
    };
    for (size_t tr = 0; tr < tris; tr++) {
      const uint32_t c0 = vc[src.index[tr * 3]], c1 = vc[src.index[tr * 3 + 1]], c2 = vc[src.index[tr * 3 + 2]];
      if (c0 == c1 || c1 == c2 || c2 == c0) continue;
      dst.index.push_back(emitCell(c0));
      dst.index.push_back(emitCell(c1));
      dst.index.push_back(emitCell(c2));
    }
    return dst.index.empty() ? src : dst;
  };

  std::vector<Primitive> reduced;
  reduced.reserve(m.prims.size());
  for (const Primitive& p : m.prims) {
    const size_t t = p.index.size() / 3;
    const bool foliage = isFoliage(p);
    const bool keepWhole = !foliage && (t <= maxTriangles * 35 / 100 || t < m.triangles * 12 / 100);
    if (keepWhole) reduced.push_back(p);
    else reduced.push_back(foliage ? decimateFoliage(p, keep) : decimateOpaque(p, keep));
  }

  // Pack the reduced primitives, materials, and original images into a fresh GLB 2.0 binary container.
  Bytes bin;
  Json bufferViews = Json::makeArray();
  Json accessors = Json::makeArray();
  auto appendView = [&](const void* data, size_t byteLen, int target = 0) -> int {
    while (bin.size() % 4) bin.push_back(0);
    const size_t off = bin.size();
    const auto* ptr = static_cast<const uint8_t*>(data);
    bin.insert(bin.end(), ptr, ptr + byteLen);
    Json bv = Json::makeObject();
    bv.set("buffer", Json(0));
    bv.set("byteOffset", Json(static_cast<double>(off)));
    bv.set("byteLength", Json(static_cast<double>(byteLen)));
    if (target) bv.set("target", Json(target));
    const int idx = static_cast<int>(bufferViews.array.size());
    bufferViews.push(std::move(bv));
    return idx;
  };
  auto appendAccessor = [&](int bv, int componentType, size_t count, const char* type, const std::array<double, 3>* mn = nullptr,
                            const std::array<double, 3>* mx = nullptr) -> int {
    Json a = Json::makeObject();
    a.set("bufferView", Json(bv));
    a.set("componentType", Json(componentType));
    a.set("count", Json(static_cast<double>(count)));
    a.set("type", Json(type));
    if (mn && mx) {
      Json jmin = Json::makeArray(), jmax = Json::makeArray();
      for (int i = 0; i < 3; i++) jmin.push(Json((*mn)[static_cast<size_t>(i)])), jmax.push(Json((*mx)[static_cast<size_t>(i)]));
      a.set("min", std::move(jmin));
      a.set("max", std::move(jmax));
    }
    const int idx = static_cast<int>(accessors.array.size());
    accessors.push(std::move(a));
    return idx;
  };

  Json jImages = Json::makeArray();
  Json jTextures = Json::makeArray();
  for (size_t i = 0; i < m.images.size(); i++) {
    const Image& im = m.images[i];
    const int bv = appendView(im.bytes.data(), im.bytes.size());
    Json ji = Json::makeObject();
    ji.set("bufferView", Json(bv));
    ji.set("mimeType", Json(im.mime.empty() ? std::string("image/png") : im.mime));
    if (!im.name.empty()) ji.set("name", Json(im.name));
    jImages.push(std::move(ji));
    Json jt = Json::makeObject();
    jt.set("source", Json(static_cast<double>(i)));
    jTextures.push(std::move(jt));
  }

  Json jMats = Json::makeArray();
  for (const Material& mat : m.materials) {
    Json jm = Json::makeObject();
    if (!mat.name.empty()) jm.set("name", Json(mat.name));
    Json pbr = Json::makeObject();
    Json bc = Json::makeArray();
    for (double v : mat.base) bc.push(Json(v));
    pbr.set("baseColorFactor", std::move(bc));
    pbr.set("metallicFactor", Json(mat.metallic));
    pbr.set("roughnessFactor", Json(mat.roughness));
    if (mat.baseTex >= 0) {
      Json ti = Json::makeObject();
      ti.set("index", Json(mat.baseTex));
      pbr.set("baseColorTexture", std::move(ti));
    }
    if (mat.roughTex >= 0) {
      Json ti = Json::makeObject();
      ti.set("index", Json(mat.roughTex));
      pbr.set("metallicRoughnessTexture", std::move(ti));
    }
    jm.set("pbrMetallicRoughness", std::move(pbr));
    if (mat.normalTex >= 0) {
      Json ti = Json::makeObject();
      ti.set("index", Json(mat.normalTex));
      jm.set("normalTexture", std::move(ti));
    }
    if (mat.occlusionTex >= 0) {
      Json ti = Json::makeObject();
      ti.set("index", Json(mat.occlusionTex));
      jm.set("occlusionTexture", std::move(ti));
    }
    if (mat.emissive[0] > 0 || mat.emissive[1] > 0 || mat.emissive[2] > 0) {
      Json em = Json::makeArray();
      for (double v : mat.emissive) em.push(Json(v));
      jm.set("emissiveFactor", std::move(em));
    }
    if (mat.emissiveTex >= 0) {
      Json ti = Json::makeObject();
      ti.set("index", Json(mat.emissiveTex));
      jm.set("emissiveTexture", std::move(ti));
    }
    if (mat.alphaMode != "OPAQUE") jm.set("alphaMode", Json(mat.alphaMode));
    if (mat.alphaMode == "MASK") jm.set("alphaCutoff", Json(mat.alphaCutoff));
    if (mat.doubleSided) jm.set("doubleSided", Json(true));
    jMats.push(std::move(jm));
  }

  Json jPrims = Json::makeArray();
  for (const Primitive& p : reduced) {
    if (p.pos.empty() || p.index.empty()) continue;
    const size_t nVerts = p.pos.size() / 3;
    std::array<double, 3> mn{1e30, 1e30, 1e30}, mx{-1e30, -1e30, -1e30};
    for (size_t i = 0; i < nVerts; i++)
      for (int c = 0; c < 3; c++) {
        mn[static_cast<size_t>(c)] = std::min<double>(mn[static_cast<size_t>(c)], p.pos[i * 3 + static_cast<size_t>(c)]);
        mx[static_cast<size_t>(c)] = std::max<double>(mx[static_cast<size_t>(c)], p.pos[i * 3 + static_cast<size_t>(c)]);
      }
    Json attrs = Json::makeObject();
    const int posBv = appendView(p.pos.data(), p.pos.size() * sizeof(float), 34962);
    attrs.set("POSITION", Json(appendAccessor(posBv, 5126, nVerts, "VEC3", &mn, &mx)));
    if (p.normal.size() >= nVerts * 3) {
      const int norBv = appendView(p.normal.data(), nVerts * 3 * sizeof(float), 34962);
      attrs.set("NORMAL", Json(appendAccessor(norBv, 5126, nVerts, "VEC3")));
    }
    if (p.uv.size() >= nVerts * 2) {
      const int uvBv = appendView(p.uv.data(), nVerts * 2 * sizeof(float), 34962);
      attrs.set("TEXCOORD_0", Json(appendAccessor(uvBv, 5126, nVerts, "VEC2")));
    }
    int idxAcc = -1;
    if (nVerts <= 65535) {
      std::vector<uint16_t> idx16(p.index.size());
      for (size_t i = 0; i < p.index.size(); i++) idx16[i] = static_cast<uint16_t>(p.index[i]);
      const int idxBv = appendView(idx16.data(), idx16.size() * sizeof(uint16_t), 34963);
      idxAcc = appendAccessor(idxBv, 5123, idx16.size(), "SCALAR");
    } else {
      const int idxBv = appendView(p.index.data(), p.index.size() * sizeof(uint32_t), 34963);
      idxAcc = appendAccessor(idxBv, 5125, p.index.size(), "SCALAR");
    }
    Json jp = Json::makeObject();
    jp.set("attributes", std::move(attrs));
    jp.set("indices", Json(idxAcc));
    if (p.material >= 0) jp.set("material", Json(p.material));
    jPrims.push(std::move(jp));
  }

  while (bin.size() % 4) bin.push_back(0);
  Json doc = Json::makeObject();
  Json asset = Json::makeObject();
  asset.set("version", Json("2.0"));
  asset.set("generator", Json(std::string(PE_GAME_NAME) + " decimateGlb"));
  doc.set("asset", std::move(asset));
  doc.set("scene", Json(0));
  Json scenes = Json::makeArray(), sc = Json::makeObject(), scNodes = Json::makeArray();
  scNodes.push(Json(0));
  sc.set("nodes", std::move(scNodes));
  scenes.push(std::move(sc));
  doc.set("scenes", std::move(scenes));
  Json nodes = Json::makeArray(), nd = Json::makeObject();
  nd.set("mesh", Json(0));
  nodes.push(std::move(nd));
  doc.set("nodes", std::move(nodes));
  Json meshes = Json::makeArray(), jm0 = Json::makeObject();
  jm0.set("primitives", std::move(jPrims));
  meshes.push(std::move(jm0));
  doc.set("meshes", std::move(meshes));
  if (!jMats.array.empty()) doc.set("materials", std::move(jMats));
  if (!jTextures.array.empty()) doc.set("textures", std::move(jTextures));
  if (!jImages.array.empty()) doc.set("images", std::move(jImages));
  doc.set("accessors", std::move(accessors));
  doc.set("bufferViews", std::move(bufferViews));
  Json bufs = Json::makeArray(), b0 = Json::makeObject();
  b0.set("byteLength", Json(static_cast<double>(bin.size())));
  bufs.push(std::move(b0));
  doc.set("buffers", std::move(bufs));

  std::string text = doc.stringify();
  while (text.size() % 4) text += ' ';
  Bytes file;
  file.insert(file.end(), {'g', 'l', 'T', 'F'});
  put32(file, 2);
  put32(file, static_cast<uint32_t>(12 + 8 + text.size() + 8 + bin.size()));
  put32(file, static_cast<uint32_t>(text.size()));
  put32(file, 0x4E4F534A);
  file.insert(file.end(), text.begin(), text.end());
  put32(file, static_cast<uint32_t>(bin.size()));
  put32(file, 0x004E4942);
  file.insert(file.end(), bin.begin(), bin.end());
  return file;
}
// --- lane t: end ---

// --- 2.7.0: hierarchical glTF 2.0 loading ---

/** @brief Splits a GLB container, loads its JSON and BIN chunk, and populates `HierarchyModel` without baking node transforms. */
bool parseGlbHierarchy(const Bytes& bytes, HierarchyModel& out, std::string* why) {
  std::string_view json;
  Bytes bin;
  if (!splitGlb(bytes, json, bin, why)) return false;
  Reader r;
  r.why = why;
  if (!Json::parse(json, r.doc) || !r.doc.isObject()) return fail(why, "its JSON cannot be read");
  if (!loadBuffers(r, nullptr, &bin)) return false;
  out = HierarchyModel();
  return r.readHierarchy(nullptr, out);
}

/**
 * @brief Instantiates a parsed `HierarchyModel` into engine `Group`/`Mesh` objects and O(1) lookup tables.
 *
 * Key behaviors:
 * - **Geometry sharing**: Builds one `BufferGeometry` per `(mesh, primitive)` pair upfront so
 *   repeated node references to the same glTF mesh share a single VBO/VAO on the GPU.
 * - **Textures**: Configures sRGB color/emissive textures with `flipY = false`, `Repeat`,
 *   `anisotropy = 4` (sharper oblique decals/wheels/interiors), and detached `decodeInto()`.
 * - **Node transforms**: Matrix nodes (`hasMatrix == true`) are decomposed into
 *   `(position, quaternion, scale)` via `Matrix4::decompose()` so runtime animation scripts
 *   can directly adjust `group->rotation` or `group->position` on named pivots.
 * - **Shadow flags**: Transparent meshes (`BLEND`) disable both `castShadow` and
 *   `receiveShadow`; double-sided meshes disable `receiveShadow` to eliminate curved-panel
 *   and interior self-shadowing artifacts.
 * - **Node registry**: Records the first `Group` encountered for each non-empty `nd.name`
 *   in `out.nodes[nd.name]` for O(1) lookup by vehicle/character/drivetrain rigs.
 */
BuiltHierarchy buildHierarchy(const HierarchyModel& model, const MaterialMaker& maker) {
  BuiltHierarchy out;
  out.root = make<Group>();
  out.root->name = "model";

  std::vector<TexturePtr> textures(model.images.size());
  const auto texture = [&](int i) -> TexturePtr {
    if (i < 0 || static_cast<size_t>(i) >= model.images.size() || model.images[static_cast<size_t>(i)].bytes.empty()) return nullptr;
    if (!textures[static_cast<size_t>(i)]) {
      auto t = std::make_shared<Texture>();
      t->srgb = true;
      t->flipY = false;
      t->wrapS = t->wrapT = Wrapping::Repeat;
      t->anisotropy = 4;
      decodeInto(t, model.images[static_cast<size_t>(i)].bytes, model.images[static_cast<size_t>(i)].mime).detach();
      textures[static_cast<size_t>(i)] = t;
    }
    return textures[static_cast<size_t>(i)];
  };

  out.materials.resize(model.materials.size());
  MaterialPtr defaultMat;
  const auto material = [&](int i) -> MaterialPtr {
    if (i < 0 || static_cast<size_t>(i) >= model.materials.size()) {
      if (!defaultMat) defaultMat = lambert({.color = Color(0.8, 0.8, 0.8)});
      return defaultMat;
    }
    MaterialPtr& slot = out.materials[static_cast<size_t>(i)];
    if (slot) return slot;
    const Material& m = model.materials[static_cast<size_t>(i)];
    MaterialParams p;
    p.color = Color(m.base[0], m.base[1], m.base[2]);
    p.map = texture(m.baseTex);
    if (m.emissive[0] > 0 || m.emissive[1] > 0 || m.emissive[2] > 0 || m.emissiveTex >= 0) {
      p.emissive = Color(m.emissive[0], m.emissive[1], m.emissive[2]);
      p.emissiveMap = texture(m.emissiveTex);
    }
    if (m.alphaMode == "BLEND") {
      p.transparent = true;
      p.opacity = m.base[3];
      p.depthWrite = false;
    } else if (m.alphaMode == "MASK") {
      p.alphaTest = m.alphaCutoff;
    }
    p.side = m.doubleSided ? Side::Double : Side::Front;
    p.name = m.name;
    if (maker) slot = maker(p, m);
    if (!slot) slot = lambert(p);
    if (slot->name.empty()) slot->name = m.name;
    return slot;
  };

  // Pre-build BufferGeometry per mesh primitive so shared meshes share GPU VBOs/VAOs
  std::vector<std::vector<std::pair<GeometryPtr, MaterialPtr>>> builtMeshes(model.meshes.size());
  for (size_t mi = 0; mi < model.meshes.size(); mi++) {
    auto& dst = builtMeshes[mi];
    dst.reserve(model.meshes[mi].prims.size());
    for (const Primitive& pr : model.meshes[mi].prims) {
      auto geo = make<BufferGeometry>();
      geo->setAttribute("position", attr(pr.pos, 3));
      if (!pr.uv.empty()) geo->setAttribute("uv", attr(pr.uv, 2));
      if (!pr.skinIndex.empty()) geo->setAttribute("skinIndex", attr(pr.skinIndex, 4));
      if (!pr.skinWeight.empty()) geo->setAttribute("skinWeight", attr(pr.skinWeight, 4));
      geo->setIndex(pr.index);
      if (!pr.normal.empty()) geo->setAttribute("normal", attr(pr.normal, 3));
      else geo->computeVertexNormals();
      geo->computeBoundingSphere();
      dst.emplace_back(std::move(geo), material(pr.material));
    }
  }

  out.skeletons.resize(model.skins.size());
  out.animations = model.animations;
  std::vector<std::shared_ptr<Group>> builtNodes(model.nodes.size());
  struct PendingSkin {
    SkinnedMeshPtr mesh;
    int skinIndex = -1;
  };
  std::vector<PendingSkin> pendingSkins;

  std::function<std::shared_ptr<Group>(int)> buildNode = [&](int ni) -> std::shared_ptr<Group> {
    if (ni < 0 || static_cast<size_t>(ni) >= model.nodes.size()) return nullptr;
    const Node& nd = model.nodes[static_cast<size_t>(ni)];
    auto g = make<Group>();
    g->name = nd.name;
    if (nd.hasMatrix) {
      Matrix4 m4;
      for (int k = 0; k < 16; k++) m4.elements[k] = nd.matrix[static_cast<size_t>(k)];
      m4.decompose(g->position, g->quaternion, g->scale);
    } else {
      g->position.set(nd.translation[0], nd.translation[1], nd.translation[2]);
      g->quaternion.set(nd.rotation[0], nd.rotation[1], nd.rotation[2], nd.rotation[3]);
      g->scale.set(nd.scale[0], nd.scale[1], nd.scale[2]);
    }
    builtNodes[static_cast<size_t>(ni)] = g;
    if (nd.mesh >= 0 && static_cast<size_t>(nd.mesh) < builtMeshes.size()) {
      for (const auto& [geo, mat] : builtMeshes[static_cast<size_t>(nd.mesh)]) {
        const bool canSkin = nd.skin >= 0 && static_cast<size_t>(nd.skin) < model.skins.size() &&
                             geo->getAttribute("skinIndex") != nullptr && geo->getAttribute("skinWeight") != nullptr;
        if (canSkin) {
          auto sm = make<SkinnedMesh>(geo, mat);
          sm->castShadow = !mat->transparent;
          sm->receiveShadow = !mat->transparent && mat->side != Side::Double;
          sm->normalizeSkinWeights();
          g->add(sm);
          out.skinnedMeshes.push_back(sm);
          pendingSkins.push_back(PendingSkin{sm, nd.skin});
        } else {
          auto mesh = make<Mesh>(geo, mat);
          mesh->castShadow = !mat->transparent;
          // Double-sided GLB meshes do not receive shadows to avoid self-shadowing artifacts on curved panels and interiors.
          mesh->receiveShadow = !mat->transparent && mat->side != Side::Double;
          g->add(mesh);
        }
      }
    }
    if (!nd.name.empty() && out.nodes.find(nd.name) == out.nodes.end()) out.nodes[nd.name] = g;
    for (int ch : nd.children) {
      if (auto cg = buildNode(ch)) g->add(cg);
    }
    return g;
  };

  for (int r : model.roots) {
    if (auto rg = buildNode(r)) out.root->add(rg);
  }

  // Build skeletons pointing at the already-instantiated joint nodes.
  for (size_t si = 0; si < model.skins.size(); si++) {
    const SkinData& sd = model.skins[si];
    std::vector<ObjectPtr> bones;
    bones.reserve(sd.joints.size());
    for (int ji : sd.joints) {
      if (ji >= 0 && static_cast<size_t>(ji) < builtNodes.size() && builtNodes[static_cast<size_t>(ji)]) {
        bones.push_back(builtNodes[static_cast<size_t>(ji)]);
      } else {
        bones.push_back(nullptr);
      }
    }
    std::vector<Matrix4> inverses;
    if (sd.inverseBindMatrices.size() == bones.size()) inverses = sd.inverseBindMatrices;
    out.skeletons[si] = std::make_shared<Skeleton>(std::move(bones), std::move(inverses));
  }

  // Bind skinned meshes after world matrices are resolvable so bindMatrix matches the mesh world transform.
  if (!pendingSkins.empty()) {
    out.root->updateMatrixWorld(true);
    for (const PendingSkin& ps : pendingSkins) {
      if (ps.skinIndex >= 0 && static_cast<size_t>(ps.skinIndex) < out.skeletons.size()) {
        ps.mesh->bind(out.skeletons[static_cast<size_t>(ps.skinIndex)]);
      }
    }
    for (const SkeletonPtr& skel : out.skeletons) {
      if (skel) skel->update();
    }
  }
  return out;
}

/**
 * @brief Shallow-clones a `BuiltHierarchy` template so many instances share GPU geometries and textures.
 *
 * Called by `VehicleStream::instantiate()` (`render/vehiclestream.cpp`) when spawning traffic,
 * parked vehicles, AI race rivals, and pedestrians from cached LOD templates.
 *
 * Material cloning rules:
 * - Only materials for which `cloneMaterial(mat->name)` returns true are cloned via
 *   `Material::clone()`, deduplicated per unique source `Material*` in `matMap` so multiple
 *   meshes sharing e.g. `"Paint"` on one car still share a single cloned material instance.
 * - Explicitly copies `c->patch = m->patch` after `m->clone()` because `Material::clone()`
 *   intentionally omits `patch` (matching three.js `onBeforeCompile` semantics), whereas
 *   recolored glTF vehicles/characters must retain their `skinmat` GGX PBR shader patch.
 * - Copies all mesh transform/visibility/shadow/renderOrder flags and rebuilds `dst.nodes`
 *   (excluding the synthetic `"model"` root) and `dst.materials` in matching order.
 */
BuiltHierarchy cloneHierarchy(const BuiltHierarchy& src, const std::function<bool(const std::string& matName)>& cloneMaterial) {
  BuiltHierarchy dst;
  if (!src.root) return dst;
  std::unordered_map<const fs::Material*, MaterialPtr> matMap;
  const auto mapMat = [&](const MaterialPtr& m) -> MaterialPtr {
    if (!m) return nullptr;
    if (!cloneMaterial || !cloneMaterial(m->name)) return m;
    auto it = matMap.find(m.get());
    if (it != matMap.end()) return it->second;
    MaterialPtr c = m->clone();
    // Preserve PBR skinmat shader patch when cloning glTF materials for per-instance recoloring.
    c->patch = m->patch;
    matMap.emplace(m.get(), c);
    return c;
  };

  std::function<ObjectPtr(const Object3D&)> cloneObj = [&](const Object3D& o) -> ObjectPtr {
    if (o.type == ObjectType::SkinnedMesh) {
      const auto& sm = static_cast<const SkinnedMesh&>(o);
      auto nm = make<SkinnedMesh>(sm.geometry, mapMat(sm.material));
      nm->bindMatrix.copy(sm.bindMatrix);
      nm->bindMatrixInverse.copy(sm.bindMatrixInverse);
      nm->skeleton = sm.skeleton;
      nm->name = sm.name;
      nm->position.copy(sm.position);
      nm->quaternion.copy(sm.quaternion);
      nm->scale.copy(sm.scale);
      nm->visible = sm.visible;
      nm->castShadow = sm.castShadow;
      nm->receiveShadow = sm.receiveShadow;
      nm->renderOrder = sm.renderOrder;
      return nm;
    }
    if (o.type == ObjectType::Mesh) {
      const auto& sm = static_cast<const Mesh&>(o);
      auto nm = make<Mesh>(sm.geometry, mapMat(sm.material));
      nm->name = sm.name;
      nm->position.copy(sm.position);
      nm->quaternion.copy(sm.quaternion);
      nm->scale.copy(sm.scale);
      nm->visible = sm.visible;
      nm->castShadow = sm.castShadow;
      nm->receiveShadow = sm.receiveShadow;
      nm->renderOrder = sm.renderOrder;
      return nm;
    }
    auto g = make<Group>();
    g->name = o.name;
    g->position.copy(o.position);
    g->quaternion.copy(o.quaternion);
    g->scale.copy(o.scale);
    g->visible = o.visible;
    if (!g->name.empty() && g->name != "model" && dst.nodes.find(g->name) == dst.nodes.end()) dst.nodes[g->name] = g;
    for (const ObjectPtr& ch : o.children) {
      if (ch) g->add(cloneObj(*ch));
    }
    return g;
  };

  dst.root = std::static_pointer_cast<Group>(cloneObj(*src.root));
  dst.materials.reserve(src.materials.size());
  for (const MaterialPtr& m : src.materials) dst.materials.push_back(mapMat(m));
  dst.skeletons = src.skeletons;
  dst.animations = src.animations;
  return dst;
}

}  // namespace fs::gltf
