// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Progressive Engine Showcase Demo: Poly Haven CC0 Kitchen & Variable-Viscosity Glass of Fluid.
 *
 * Demonstrates:
 *   - `pe_webgpu`: Native WebGPU (wgpu-native Vulkan/Metal/D3D12) hardware compute backend
 *   - `pe_gi`: C++26 QuasiRay++ hybrid GI (Two-Level TLAS/BLAS, barycentric surfels, 3-layer
 *              nested dielectrics + Beer-Lambert, refracted photon caustics, separable 3D dipole SSS)
 *   - `pe_fluids`: Real-time 3D GPU Position-Based Fluids with Carreau-Yasuda non-Newtonian
 *              viscosity (Water, Whole Blood, Honey, Mucus/Gel, and 0-G Microgravity Orb)
 *   - Real Poly Haven CC0 1K glTF 3D models (`food_apple_01`, `food_lime_01`, `wooden_cutting_board`,
 *     `jug_01`, `ceramic_vase_01`), PBR textures (`kitchen_wood`, `interior_tiles`), and HDRI.
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

#include "engine/gltf.h"
#include "fluids/fluid_sim.h"
#include "gi/bvh.h"
#include "gi/quasiray_gi.h"
#include "platform/jpegdec.h"
#include "platform/pngwrite.h"
#include "webgpu/wgpu_context.h"

namespace fs_std = std::filesystem;

namespace {

constexpr float kPi = 3.14159265359f;

bool readBinaryFile(const fs_std::path& path, std::vector<uint8_t>& out) {
  std::ifstream f(path, std::ios::in | std::ios::binary | std::ios::ate);
  if (!f) return false;
  const auto sz = f.tellg();
  if (sz <= 0) return false;
  out.resize(static_cast<size_t>(sz));
  f.seekg(0);
  return static_cast<bool>(f.read(reinterpret_cast<char*>(out.data()), sz));
}

bool writeBinaryFile(const fs_std::path& path, const std::vector<uint8_t>& data) {
  if (path.has_parent_path()) {
    std::error_code ec;
    fs_std::create_directories(path.parent_path(), ec);
  }
  std::ofstream f(path, std::ios::out | std::ios::binary);
  if (!f) return false;
  f.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
  return static_cast<bool>(f);
}

uint32_t loadJpegLayer(const fs_std::path& path, std::vector<fs::gi::TextureLayer>& atlas) {
  std::vector<uint8_t> encoded;
  if (!readBinaryFile(path, encoded)) return fs::gi::kNoTexture;
  fs::gi::TextureLayer layer{};
  int w = 0, h = 0;
  if (!fs::decodeJpeg(encoded, layer.rgba, w, h) || w <= 0 || h <= 0) {
    std::fprintf(stderr, "[demo] Warning: failed to decode JPEG %s\n", path.c_str());
    return fs::gi::kNoTexture;
  }
  layer.width = static_cast<uint32_t>(w);
  layer.height = static_cast<uint32_t>(h);
  const uint32_t idx = static_cast<uint32_t>(atlas.size());
  atlas.push_back(std::move(layer));
  return idx;
}

uint32_t decodeJpegBytesLayer(const std::vector<uint8_t>& bytes, std::vector<fs::gi::TextureLayer>& atlas) {
  if (bytes.empty()) return fs::gi::kNoTexture;
  fs::gi::TextureLayer layer{};
  int w = 0, h = 0;
  if (!fs::decodeJpeg(bytes, layer.rgba, w, h) || w <= 0 || h <= 0) return fs::gi::kNoTexture;
  layer.width = static_cast<uint32_t>(w);
  layer.height = static_cast<uint32_t>(h);
  const uint32_t idx = static_cast<uint32_t>(atlas.size());
  atlas.push_back(std::move(layer));
  return idx;
}

void pushTri(
    fs::gi::Blas& blas, const std::array<float, 3>& p0, const std::array<float, 3>& p1,
    const std::array<float, 3>& p2, const std::array<float, 3>& n0, const std::array<float, 3>& n1,
    const std::array<float, 3>& n2, const std::array<float, 2>& uv0, const std::array<float, 2>& uv1,
    const std::array<float, 2>& uv2, uint32_t matId) {
  fs::gi::GpuTriangle t{};
  t.v0[0] = p0[0]; t.v0[1] = p0[1]; t.v0[2] = p0[2]; t.v0[3] = uv0[0];
  t.v1[0] = p1[0]; t.v1[1] = p1[1]; t.v1[2] = p1[2]; t.v1[3] = uv0[1];
  t.v2[0] = p2[0]; t.v2[1] = p2[1]; t.v2[2] = p2[2]; t.v2[3] = uv1[0];
  t.n0[0] = n0[0]; t.n0[1] = n0[1]; t.n0[2] = n0[2]; t.n0[3] = uv1[1];
  t.n1[0] = n1[0]; t.n1[1] = n1[1]; t.n1[2] = n1[2]; t.n1[3] = uv2[0];
  t.n2[0] = n2[0]; t.n2[1] = n2[1]; t.n2[2] = n2[2]; t.n2[3] = uv2[1];
  t.materialId = matId;
  t.localTriId = static_cast<uint32_t>(blas.triangles.size());
  blas.triangles.push_back(t);
}

fs::gi::Blas makeBoxBlas(const std::string& name, float sx, float sy, float sz, uint32_t matId) {
  const float hx = sx * 0.5f, hy = sy * 0.5f, hz = sz * 0.5f;
  const std::array<float, 3> v[8] = {
      {-hx, -hy, -hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, {-hx,  hy, -hz},
      {-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz},
  };
  const int faces[6][4] = {
      {4, 5, 6, 7}, {1, 0, 3, 2}, {0, 4, 7, 3}, {5, 1, 2, 6}, {3, 7, 6, 2}, {0, 1, 5, 4},
  };
  const std::array<float, 3> norms[6] = {
      {0, 0, 1}, {0, 0, -1}, {-1, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, -1, 0},
  };
  const std::array<float, 2> uvs[4] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};

  fs::gi::Blas blas;
  blas.name = name;
  for (int f = 0; f < 6; ++f) {
    const auto& n = norms[f];
    pushTri(blas, v[faces[f][0]], v[faces[f][1]], v[faces[f][2]], n, n, n, uvs[0], uvs[1], uvs[2], matId);
    pushTri(blas, v[faces[f][0]], v[faces[f][2]], v[faces[f][3]], n, n, n, uvs[0], uvs[2], uvs[3], matId);
  }
  blas.buildSah();
  return blas;
}

/// Builds a watertight, thick-bottom optical borosilicate glass tumbler lathe mesh
/// whose inner cavity matches `FluidVesselSpec` to sub-millimeter precision.
/// Normals point strictly OUTWARD from the solid glass shell everywhere.
fs::gi::Blas makeGlassTumblerBlas(const fs::fluids::FluidVesselSpec& v, uint32_t matId, int segs = 72) {
  struct Pt { float r, y; };
  const float wall = 0.0046f;
  const float botOuterR = v.innerBottomR + wall;
  const float topOuterR = v.innerTopR + wall;
  const float yBase = 0.0005f;
  const float yTop = v.innerTopY;
  const float rimMidR = 0.5f * (v.innerTopR + topOuterR);
  const float rimHalf = 0.5f * wall;

  // Closed CCW profile in (r, y) going:
  // bottom center -> outer base bevel -> outer wall -> rounded top lip -> inner wall -> inner floor -> inner center.
  // With revolution around +Y, outward normal of a profile segment (dr, dy) is (+dy, -dr) rotated by theta!
  std::vector<Pt> prof = {
      {0.0002f, yBase},
      {botOuterR - 0.0030f, yBase},
      {botOuterR - 0.0008f, yBase + 0.0012f},
      {botOuterR, yBase + 0.0045f},
      {botOuterR + (topOuterR - botOuterR) * 0.25f, yBase + (yTop - yBase) * 0.25f},
      {botOuterR + (topOuterR - botOuterR) * 0.55f, yBase + (yTop - yBase) * 0.55f},
      {botOuterR + (topOuterR - botOuterR) * 0.85f, yBase + (yTop - yBase) * 0.85f},
      {topOuterR, yTop - rimHalf},
      {rimMidR + rimHalf * 0.72f, yTop + rimHalf * 0.68f},
      {rimMidR, yTop + rimHalf},
      {rimMidR - rimHalf * 0.72f, yTop + rimHalf * 0.68f},
      {v.innerTopR, yTop - rimHalf},
      {v.innerBottomR + (v.innerTopR - v.innerBottomR) * 0.72f, v.innerBottomY + (yTop - v.innerBottomY) * 0.72f},
      {v.innerBottomR + (v.innerTopR - v.innerBottomR) * 0.36f, v.innerBottomY + (yTop - v.innerBottomY) * 0.36f},
      {v.innerBottomR, v.innerBottomY + 0.0040f},
      {v.innerBottomR - 0.0018f, v.innerBottomY + 0.0010f},
      {v.innerBottomR - 0.0055f, v.innerBottomY},
      {0.0002f, v.innerBottomY},
  };

  // Compute smooth per-profile-vertex 2D outward normals (nr, ny)
  const size_t P = prof.size();
  std::vector<Pt> pNorm(P);
  for (size_t i = 0; i < P; ++i) {
    float nr = 0.0f, ny = 0.0f;
    if (i + 1 < P) {
      const float dr = prof[i + 1].r - prof[i].r;
      const float dy = prof[i + 1].y - prof[i].y;
      const float len = std::sqrt(dr * dr + dy * dy);
      if (len > 1e-7f) {
        nr += dy / len;
        ny += -dr / len;
      }
    }
    if (i > 0) {
      const float dr = prof[i].r - prof[i - 1].r;
      const float dy = prof[i].y - prof[i - 1].y;
      const float len = std::sqrt(dr * dr + dy * dy);
      if (len > 1e-7f) {
        nr += dy / len;
        ny += -dr / len;
      }
    }
    const float l = std::sqrt(nr * nr + ny * ny);
    if (l > 1e-7f) {
      pNorm[i] = {nr / l, ny / l};
    } else {
      pNorm[i] = {0.0f, (i == 0 ? -1.0f : 1.0f)};
    }
  }
  pNorm.front() = {0.0f, -1.0f};
  pNorm.back() = {0.0f, 1.0f};

  fs::gi::Blas blas;
  blas.name = "glass_tumbler";
  for (int s = 0; s < segs; ++s) {
    const float a0 = (static_cast<float>(s) / static_cast<float>(segs)) * 2.0f * kPi;
    const float a1 = (static_cast<float>(s + 1) / static_cast<float>(segs)) * 2.0f * kPi;
    const float c0 = std::cos(a0), s0 = std::sin(a0);
    const float c1 = std::cos(a1), s1 = std::sin(a1);
    const float u0 = static_cast<float>(s) / static_cast<float>(segs);
    const float u1 = static_cast<float>(s + 1) / static_cast<float>(segs);

    for (size_t i = 0; i + 1 < P; ++i) {
      const auto& q0 = prof[i];
      const auto& q1 = prof[i + 1];
      const auto& nq0 = pNorm[i];
      const auto& nq1 = pNorm[i + 1];
      const float v0 = static_cast<float>(i) / static_cast<float>(P - 1);
      const float v1 = static_cast<float>(i + 1) / static_cast<float>(P - 1);

      const std::array<float, 3> p00{q0.r * c0, q0.y, q0.r * s0};
      const std::array<float, 3> p10{q0.r * c1, q0.y, q0.r * s1};
      const std::array<float, 3> p01{q1.r * c0, q1.y, q1.r * s0};
      const std::array<float, 3> p11{q1.r * c1, q1.y, q1.r * s1};

      const std::array<float, 3> n00{nq0.r * c0, nq0.y, nq0.r * s0};
      const std::array<float, 3> n10{nq0.r * c1, nq0.y, nq0.r * s1};
      const std::array<float, 3> n01{nq1.r * c0, nq1.y, nq1.r * s0};
      const std::array<float, 3> n11{nq1.r * c1, nq1.y, nq1.r * s1};

      pushTri(blas, p00, p01, p11, n00, n01, n11, {u0, v0}, {u0, v1}, {u1, v1}, matId);
      pushTri(blas, p00, p11, p10, n00, n11, n10, {u0, v0}, {u1, v1}, {u1, v0}, matId);
    }
  }
  blas.buildSah();
  return blas;
}

/// Builds a sleek brushed stainless-steel tasting spoon resting on the countertop.
fs::gi::Blas makeSpoonBlas(uint32_t matId) {
  fs::gi::Blas blas;
  blas.name = "steel_spoon";
  // Elongated shallow oval bowl + tapered handle along +X
  const int rings = 20, segs = 20;
  for (int i = 0; i < rings; ++i) {
    const float t0 = static_cast<float>(i) / static_cast<float>(rings);
    const float t1 = static_cast<float>(i + 1) / static_cast<float>(rings);
    auto eval = [](float t, float phi) -> std::array<float, 3> {
      const float x = (t - 0.5f) * 0.145f;
      // Bowl occupies t in [0.0, 0.34], thin curved handle in [0.34, 1.0]
      float rx = 0.0045f, ry = 0.0014f, yOff = 0.006f;
      if (t < 0.34f) {
        const float u = t / 0.34f;
        const float bowl = std::sin(u * kPi);
        rx = 0.004f + 0.0135f * bowl;
        ry = 0.0016f + 0.0024f * bowl;
        yOff = 0.0038f + 0.0032f * (1.0f - bowl);
      } else {
        const float u = (t - 0.34f) / 0.66f;
        rx = 0.0032f + 0.0042f * u;
        ry = 0.0012f;
        yOff = 0.0065f + 0.0085f * std::sin(u * 0.75f * kPi);
      }
      const float z = std::cos(phi) * rx;
      const float y = yOff + std::sin(phi) * ry;
      return {x, y, z};
    };
    for (int j = 0; j < segs; ++j) {
      const float p0 = (static_cast<float>(j) / static_cast<float>(segs)) * 2.0f * kPi;
      const float p1 = (static_cast<float>(j + 1) / static_cast<float>(segs)) * 2.0f * kPi;
      auto a = eval(t0, p0), b = eval(t1, p0), c = eval(t1, p1), d = eval(t0, p1);
      auto faceNorm = [](const std::array<float, 3>& p, const std::array<float, 3>& q, const std::array<float, 3>& r) {
        const float e1x = q[0] - p[0], e1y = q[1] - p[1], e1z = q[2] - p[2];
        const float e2x = r[0] - p[0], e2y = r[1] - p[1], e2z = r[2] - p[2];
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float l = std::sqrt(nx * nx + ny * ny + nz * nz);
        return (l > 1e-7f) ? std::array<float, 3>{nx / l, ny / l, nz / l} : std::array<float, 3>{0, 1, 0};
      };
      const auto n1 = faceNorm(a, b, c);
      const auto n2 = faceNorm(a, c, d);
      pushTri(blas, a, b, c, n1, n1, n1, {0, 0}, {1, 0}, {1, 1}, matId);
      pushTri(blas, a, c, d, n2, n2, n2, {0, 0}, {1, 1}, {0, 1}, matId);
    }
  }
  blas.buildSah();
  return blas;
}

struct LoadedGltfAsset {
  uint32_t blasIndex = 0u;
  std::array<double, 6> box{0, 0, 0, 0, 0, 0};
  bool loaded = false;
};

/// Loads a real Poly Haven 1K `.gltf` model via `fs::gltf::parseGltf`, decodes its PBR JPEG maps
/// into the unified texture atlas, creates `GpuMaterial`s (with optional QuasiRay SSS override),
/// and appends its built SAH BLAS.
LoadedGltfAsset loadPolyHavenGltf(
    const fs_std::path& gltfPath, std::vector<fs::gi::Blas>& blases,
    std::vector<fs::gi::GpuMaterial>& materials, std::vector<fs::gi::TextureLayer>& atlas,
    bool enableSss = false, float sssRadius = 0.018f, float sssStrength = 0.85f, float clearcoat = 0.0f,
    bool forceDielectric = false) {
  LoadedGltfAsset res{};
  std::vector<uint8_t> jsonBytes;
  if (!readBinaryFile(gltfPath, jsonBytes)) {
    std::fprintf(stderr, "[demo] Info: glTF not found at %s (skipping)\n", gltfPath.c_str());
    return res;
  }

  const fs_std::path baseDir = gltfPath.parent_path();
  std::unordered_map<std::string, fs::Bytes> cache;
  auto resolver = [&](const std::string& uri) -> const fs::Bytes* {
    auto it = cache.find(uri);
    if (it != cache.end()) return &it->second;
    fs::Bytes buf;
    if (!readBinaryFile(baseDir / uri, buf)) return nullptr;
    auto [ins, ok] = cache.emplace(uri, std::move(buf));
    return &ins->second;
  };

  fs::gltf::Model model;
  std::string why;
  std::string_view jsonSv(reinterpret_cast<const char*>(jsonBytes.data()), jsonBytes.size());
  if (!fs::gltf::parseGltf(jsonSv, resolver, model, &why)) {
    std::fprintf(stderr, "[demo] Warning: parseGltf failed for %s: %s\n", gltfPath.c_str(), why.c_str());
    return res;
  }

  // Decode all embedded/external images into our unified texture array
  std::vector<uint32_t> imgLayer(model.images.size(), fs::gi::kNoTexture);
  for (size_t i = 0; i < model.images.size(); ++i) {
    imgLayer[i] = decodeJpegBytesLayer(model.images[i].bytes, atlas);
  }

  const uint32_t matBase = static_cast<uint32_t>(materials.size());
  for (const auto& m : model.materials) {
    fs::gi::GpuMaterial gm{};
    gm.albedo[0] = static_cast<float>(m.base[0]);
    gm.albedo[1] = static_cast<float>(m.base[1]);
    gm.albedo[2] = static_cast<float>(m.base[2]);
    gm.albedo[3] = static_cast<float>(m.base[3]);
    gm.pbr[0] = static_cast<float>(std::clamp(m.roughness, 0.14, 0.95));
    gm.pbr[1] = forceDielectric ? 0.0f : static_cast<float>(std::clamp(m.metallic, 0.0, 1.0));
    gm.pbr[2] = 1.5f;
    gm.pbr[3] = clearcoat;
    if (m.baseTex >= 0 && static_cast<size_t>(m.baseTex) < imgLayer.size()) gm.albedoTex = imgLayer[m.baseTex];
    if (m.normalTex >= 0 && static_cast<size_t>(m.normalTex) < imgLayer.size()) gm.normalTex = imgLayer[m.normalTex];
    if (m.roughTex >= 0 && static_cast<size_t>(m.roughTex) < imgLayer.size()) {
      gm.roughTex = imgLayer[m.roughTex];
      // Poly Haven glTF models pack AO/Roughness/Metallic into ARM (G=rough, B=metal)
      gm.flags |= 1u;
    }
    if (enableSss) {
      gm.absorption[3] = static_cast<float>(fs::gi::MaterialType::SubsurfaceOrganic);
      gm.sssRadius[0] = sssRadius;
      gm.sssRadius[1] = sssRadius * 0.48f;
      gm.sssRadius[2] = sssRadius * 0.22f;
      gm.sssRadius[3] = sssStrength;
    }
    materials.push_back(gm);
  }
  if (model.materials.empty()) {
    materials.emplace_back();
  }

  fs::gi::Blas blas;
  blas.name = gltfPath.stem().string();
  for (const auto& prim : model.prims) {
    const uint32_t matId =
        (prim.material >= 0 && static_cast<size_t>(prim.material) < model.materials.size())
            ? (matBase + static_cast<uint32_t>(prim.material))
            : matBase;
    const size_t nVerts = prim.pos.size() / 3u;
    const bool hasNorm = prim.normal.size() >= nVerts * 3u;
    const bool hasUv = prim.uv.size() >= nVerts * 2u;

    auto getP = [&](uint32_t idx) -> std::array<float, 3> {
      return {prim.pos[idx * 3u], prim.pos[idx * 3u + 1u], prim.pos[idx * 3u + 2u]};
    };
    auto getN = [&](uint32_t idx) -> std::array<float, 3> {
      if (!hasNorm) return {0.0f, 1.0f, 0.0f};
      return {prim.normal[idx * 3u], prim.normal[idx * 3u + 1u], prim.normal[idx * 3u + 2u]};
    };
    auto getUv = [&](uint32_t idx) -> std::array<float, 2> {
      if (!hasUv) return {0.0f, 0.0f};
      return {prim.uv[idx * 2u], prim.uv[idx * 2u + 1u]};
    };

    const size_t triCount = prim.index.empty() ? (nVerts / 3u) : (prim.index.size() / 3u);
    for (size_t ti = 0; ti < triCount; ++ti) {
      const uint32_t i0 = prim.index.empty() ? static_cast<uint32_t>(ti * 3u) : prim.index[ti * 3u];
      const uint32_t i1 = prim.index.empty() ? static_cast<uint32_t>(ti * 3u + 1u) : prim.index[ti * 3u + 1u];
      const uint32_t i2 = prim.index.empty() ? static_cast<uint32_t>(ti * 3u + 2u) : prim.index[ti * 3u + 2u];
      if (i0 >= nVerts || i1 >= nVerts || i2 >= nVerts) continue;
      const auto p0 = getP(i0), p1 = getP(i1), p2 = getP(i2);
      auto n0 = getN(i0), n1 = getN(i1), n2 = getN(i2);
      if (!hasNorm) {
        const float e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
        const float e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        const float l = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (l > 1e-7f) {
          n0 = n1 = n2 = {nx / l, ny / l, nz / l};
        }
      }
      pushTri(blas, p0, p1, p2, n0, n1, n2, getUv(i0), getUv(i1), getUv(i2), matId);
    }
  }

  if (blas.triangles.empty()) return res;
  blas.buildSah();
  res.blasIndex = static_cast<uint32_t>(blases.size());
  res.box = model.box;
  res.loaded = true;
  std::printf("[demo] Loaded Poly Haven glTF %-22s: %6zu tris | box Y=[%.3f, %.3f] W=%.3f\n",
              blas.name.c_str(), blas.triangles.size(), model.box[1], model.box[4],
              model.box[3] - model.box[0]);
  blases.push_back(std::move(blas));
  return res;
}

/// Computes a model matrix placing a glTF asset at `(x, groundY, z)` scaled uniformly to `targetHeight`
/// (or natural metric scale if `targetHeight <= 0`) with its bounding box minY flush on `groundY`.
std::array<float, 16> placeAssetOnSurface(
    const LoadedGltfAsset& asset, float x, float groundY, float z, float rotYDeg,
    float scaleOverride = 1.0f, float tiltZDeg = 0.0f) {
  const float cx = static_cast<float>(0.5 * (asset.box[0] + asset.box[3]));
  const float minY = static_cast<float>(asset.box[1]);
  const float cz = static_cast<float>(0.5 * (asset.box[2] + asset.box[5]));
  using namespace fs::gi;
  auto m = mat4Translate(-cx, -minY, -cz);
  m = mat4Mul(mat4Scale(scaleOverride, scaleOverride, scaleOverride), m);
  if (std::fabs(tiltZDeg) > 1e-3f) {
    m = mat4Mul(mat4RotateZ(tiltZDeg * (kPi / 180.0f)), m);
  }
  m = mat4Mul(mat4RotateY(rotYDeg * (kPi / 180.0f)), m);
  m = mat4Mul(mat4Translate(x, groundY, z), m);
  return m;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace fs::gi;
  using namespace fs::fluids;

  std::string presetArg = "all";
  uint32_t width = 960u;
  uint32_t height = 540u;
  uint32_t spp = 16u;
  uint32_t simSteps = 105u;
  fs_std::path assetDir = fs_std::path(PE_DEMO_ROOT_DIR) / "demos/kitchen_fluids/assets";
  fs_std::path outDir = fs_std::path(PE_DEMO_ROOT_DIR) / "demos/kitchen_fluids/out";

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto nextVal = [&]() -> std::string { return (i + 1 < argc) ? std::string(argv[++i]) : std::string{}; };
    if (a == "--preset") presetArg = nextVal();
    else if (a == "--width") width = static_cast<uint32_t>(std::stoi(nextVal()));
    else if (a == "--height") height = static_cast<uint32_t>(std::stoi(nextVal()));
    else if (a == "--spp") spp = static_cast<uint32_t>(std::stoi(nextVal()));
    else if (a == "--steps") simSteps = static_cast<uint32_t>(std::stoi(nextVal()));
    else if (a == "--assets") assetDir = nextVal();
    else if (a == "--out") outDir = nextVal();
  }

  // 1. Initialize hardware WebGPU context
  fs::wgpu::Context ctx;
  if (!ctx.init(true)) {
    std::fprintf(stderr, "[demo] WebGPU initialization failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  std::printf("[demo] WebGPU Adapter: %s (%s)\n",
              ctx.adapterInfo().device.c_str(), ctx.adapterInfo().description.c_str());

  // 2. Load Poly Haven CC0 HDRI + PBR textures + 3D glTF models
  HdriImage hdri;
  const fs_std::path hdriPath = assetDir / "hdri/brown_photostudio_02_1k.hdr";
  if (loadRadianceHdr(hdriPath.string(), hdri)) {
    std::printf("[demo] Loaded Poly Haven HDRI: %s (%ux%u)\n", hdriPath.c_str(), hdri.width, hdri.height);
  } else {
    std::printf("[demo] Using procedural sunlit kitchen studio HDRI fallback.\n");
    hdri = makeProceduralKitchenHdri(512u, 256u);
  }

  std::vector<TextureLayer> atlas;
  // Layer 0: default white fallback
  {
    TextureLayer white{};
    white.width = 4u; white.height = 4u;
    white.rgba.assign(4u * 4u * 4u, 255u);
    atlas.push_back(std::move(white));
  }

  const uint32_t woodDiff = loadJpegLayer(assetDir / "textures/kitchen_wood_diff_1k.jpg", atlas);
  const uint32_t woodRough = loadJpegLayer(assetDir / "textures/kitchen_wood_rough_1k.jpg", atlas);
  const uint32_t woodNorm = loadJpegLayer(assetDir / "textures/kitchen_wood_nor_gl_1k.jpg", atlas);

  const uint32_t tileDiff = loadJpegLayer(assetDir / "textures/interior_tiles_diff_1k.jpg", atlas);
  const uint32_t tileRough = loadJpegLayer(assetDir / "textures/interior_tiles_rough_1k.jpg", atlas);
  const uint32_t tileNorm = loadJpegLayer(assetDir / "textures/interior_tiles_nor_gl_1k.jpg", atlas);

  std::vector<GpuMaterial> materials;
  // Material 0: Butcher-block kitchen wood countertop (satin oil varnish)
  {
    GpuMaterial m{};
    m.albedo[0] = 0.92f; m.albedo[1] = 0.88f; m.albedo[2] = 0.84f;
    m.pbr[0] = 0.42f; m.pbr[1] = 0.0f; m.pbr[2] = 1.5f; m.pbr[3] = 0.14f;
    m.albedoTex = woodDiff; m.roughTex = woodRough; m.normalTex = woodNorm;
    m.flags = 2u;  // 2.5x UV repeat across countertop
    materials.push_back(m);
  }
  // Material 1: Ceramic tile backsplash (subtle specular glaze)
  {
    GpuMaterial m{};
    m.albedo[0] = 0.94f; m.albedo[1] = 0.93f; m.albedo[2] = 0.90f;
    m.pbr[0] = 0.34f; m.pbr[1] = 0.0f; m.pbr[2] = 1.5f; m.pbr[3] = 0.22f;
    m.albedoTex = tileDiff; m.roughTex = tileRough; m.normalTex = tileNorm;
    m.flags = 2u;
    materials.push_back(m);
  }
  // Material 2: Optical borosilicate glass tumbler
  {
    GpuMaterial m{};
    m.albedo[0] = 0.98f; m.albedo[1] = 0.99f; m.albedo[2] = 0.99f; m.albedo[3] = 0.0f;
    m.pbr[0] = 0.02f; m.pbr[1] = 0.0f; m.pbr[2] = 1.52f; m.pbr[3] = 0.0f;
    m.absorption[0] = 0.32f; m.absorption[1] = 0.08f; m.absorption[2] = 0.12f;
    m.absorption[3] = static_cast<float>(MaterialType::DielectricGlass);
    materials.push_back(m);
  }
  // Material 3: Brushed stainless steel spoon
  {
    GpuMaterial m{};
    m.albedo[0] = 0.82f; m.albedo[1] = 0.83f; m.albedo[2] = 0.86f;
    m.pbr[0] = 0.18f; m.pbr[1] = 0.96f; m.pbr[2] = 1.5f; m.pbr[3] = 0.0f;
    materials.push_back(m);
  }
  // Material 4: Warm matte kitchen plaster side wall / shelf wood
  {
    GpuMaterial m{};
    m.albedo[0] = 0.82f; m.albedo[1] = 0.77f; m.albedo[2] = 0.70f;
    m.pbr[0] = 0.82f; m.pbr[1] = 0.0f; m.pbr[2] = 1.5f;
    materials.push_back(m);
  }
  // Material 5: Warm under-cabinet LED accent strip
  {
    GpuMaterial m{};
    m.albedo[0] = 1.0f; m.albedo[1] = 0.92f; m.albedo[2] = 0.78f;
    m.emissive[0] = 1.0f; m.emissive[1] = 0.86f; m.emissive[2] = 0.65f; m.emissive[3] = 4.2f;
    m.pbr[0] = 0.5f;
    materials.push_back(m);
  }

  // 3. Build procedural kitchen geometry & load Poly Haven 3D glTF models
  FluidVesselSpec vessel{};
  vessel.centerX = 0.0f;
  vessel.centerZ = 0.02f;
  vessel.innerBottomY = 0.016f;
  vessel.innerTopY = 0.128f;
  vessel.innerBottomR = 0.032f;
  vessel.innerTopR = 0.040f;
  vessel.counterY = 0.0f;
  vessel.spoutPos = {0.014f, 0.252f, 0.020f};
  vessel.spoutVel = {-0.045f, -0.56f, 0.0f};
  vessel.pourRadius = 0.0040f;

  std::vector<Blas> blases;
  const uint32_t counterBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeBoxBlas("countertop", 1.65f, 0.05f, 0.88f, 0u));

  const uint32_t wallBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeBoxBlas("backsplash", 1.65f, 0.82f, 0.04f, 1u));

  const uint32_t sideWallBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeBoxBlas("side_wall", 0.04f, 0.82f, 0.92f, 4u));

  const uint32_t shelfBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeBoxBlas("overhead_shelf", 1.50f, 0.028f, 0.24f, 0u));

  const uint32_t ledBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeBoxBlas("led_strip", 1.25f, 0.008f, 0.018f, 5u));

  const uint32_t glassBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeGlassTumblerBlas(vessel, 2u, 72));

  const uint32_t spoonBlas = static_cast<uint32_t>(blases.size());
  blases.push_back(makeSpoonBlas(3u));

  // Real Poly Haven CC0 glTF props!
  const auto cuttingBoard = loadPolyHavenGltf(
      assetDir / "models/wooden_cutting_board/wooden_cutting_board_1k.gltf", blases, materials, atlas,
      false, 0.0f, 0.0f, 0.08f);
  const auto apple = loadPolyHavenGltf(
      assetDir / "models/food_apple_01/food_apple_01_1k.gltf", blases, materials, atlas,
      /*enableSss=*/true, /*sssRadius=*/0.022f, /*sssStrength=*/0.88f, /*clearcoat=*/0.38f);
  const auto lime = loadPolyHavenGltf(
      assetDir / "models/food_lime_01/food_lime_01_1k.gltf", blases, materials, atlas,
      /*enableSss=*/true, /*sssRadius=*/0.018f, /*sssStrength=*/0.82f, /*clearcoat=*/0.26f);
  const auto jug = loadPolyHavenGltf(
      assetDir / "models/jug_01/jug_01_1k.gltf", blases, materials, atlas,
      false, 0.0f, 0.0f, 0.30f, /*forceDielectric=*/true);
  const auto vase = loadPolyHavenGltf(
      assetDir / "models/ceramic_vase_01/ceramic_vase_01_1k.gltf", blases, materials, atlas,
      false, 0.0f, 0.0f, 0.32f, /*forceDielectric=*/true);

  // 4. Assemble Two-Level TLAS Scene Instances
  std::vector<InstanceDesc> instances;
  instances.push_back({counterBlas, mat4Translate(0.0f, -0.025f, 0.02f), kNoOverride, 0u});
  instances.push_back({wallBlas, mat4Translate(0.0f, 0.41f, -0.34f), kNoOverride, 0u});
  instances.push_back({sideWallBlas, mat4Translate(-0.68f, 0.41f, 0.02f), kNoOverride, 0u});
  instances.push_back({shelfBlas, mat4Translate(0.0f, 0.44f, -0.22f), kNoOverride, 0u});
  instances.push_back({ledBlas, mat4Translate(0.0f, 0.422f, -0.25f), kNoOverride, 0u});

  // Hero glass tumbler (flag bit 1 = dielectric glass)
  instances.push_back({glassBlas, mat4Translate(vessel.centerX, 0.0f, vessel.centerZ), kNoOverride, 3u});

  // Brushed stainless steel spoon in front-right foreground
  {
    auto m = mat4Mul(mat4RotateY(-28.0f * (kPi / 180.0f)), mat4Identity());
    m = mat4Mul(mat4Translate(0.115f, 0.001f, 0.135f), m);
    instances.push_back({spoonBlas, m, kNoOverride, 0u});
  }

  float boardTopY = 0.0f;
  if (cuttingBoard.loaded) {
    const float boardScale = 0.72f;
    boardTopY = static_cast<float>(cuttingBoard.box[4] - cuttingBoard.box[1]) * boardScale;
    instances.push_back({
        cuttingBoard.blasIndex,
        placeAssetOnSurface(cuttingBoard, -0.235f, 0.0f, -0.035f, 18.0f, boardScale),
        kNoOverride, 0u});
  }
  if (apple.loaded) {
    // Red apple resting on the cutting board with QuasiRay SSS!
    instances.push_back({
        apple.blasIndex,
        placeAssetOnSurface(apple, -0.195f, boardTopY - 0.001f, -0.025f, -35.0f, 1.05f),
        kNoOverride, 0u});
  }
  if (lime.loaded) {
    // Fresh green lime beside the apple with QuasiRay SSS!
    instances.push_back({
        lime.blasIndex,
        placeAssetOnSurface(lime, -0.265f, boardTopY - 0.001f, 0.055f, 48.0f, 1.15f),
        kNoOverride, 0u});
  }
  if (jug.loaded) {
    // Poly Haven floral ceramic kitchen jug facing front-left with handle on right
    instances.push_back({
        jug.blasIndex,
        placeAssetOnSurface(jug, 0.235f, 0.0f, -0.075f, 32.0f, 0.85f),
        kNoOverride, 0u});
  }
  if (vase.loaded) {
    // Poly Haven ceramic vase in the left-back midground for architectural depth
    instances.push_back({
        vase.blasIndex,
        placeAssetOnSurface(vase, -0.155f, 0.0f, -0.225f, 25.0f, 0.82f),
        kNoOverride, 0u});
  }

  auto scene = packTwoLevelScene(blases, instances, materials);
  generateBarycentricSurfels(scene, 2048u, 2026u);
  std::printf("[demo] Packed TLAS/BLAS scene: %zu instances, %zu tris, %zu BVH nodes, %zu surfels, %zu atlas layers.\n",
              scene.instances.size(), scene.triangles.size(), scene.bvhNodes.size(),
              scene.surfels.size(), atlas.size());

  // 5. Initialize QuasiRay++ Renderer & 3D Fluid Simulator on the shared WebGPU device
  QuasiRayRenderer renderer;
  if (!renderer.init(ctx, width, height)) {
    std::fprintf(stderr, "[demo] QuasiRayRenderer::init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  renderer.uploadHdri(hdri);
  renderer.uploadTextureAtlas(atlas, 512u);
  renderer.uploadScene(scene);

  FluidSimulator fluidSim;
  if (!fluidSim.init(ctx, 6144u, 64u)) {
    std::fprintf(stderr, "[demo] FluidSimulator::init failed: %s\n", ctx.lastError().c_str());
    return 1;
  }
  renderer.setFluidFieldBuffer(fluidSim.densityFieldBuffer(), fluidSim.densityRes());

  // Determine which presets to render
  std::vector<FluidPreset> presets;
  if (presetArg == "all") {
    presets = {FluidPreset::Water, FluidPreset::WholeBlood, FluidPreset::Honey,
               FluidPreset::MucusGel, FluidPreset::ZeroGWater};
  } else if (presetArg == "water") presets = {FluidPreset::Water};
  else if (presetArg == "blood") presets = {FluidPreset::WholeBlood};
  else if (presetArg == "honey") presets = {FluidPreset::Honey};
  else if (presetArg == "mucus") presets = {FluidPreset::MucusGel};
  else if (presetArg == "zero_g") presets = {FluidPreset::ZeroGWater};
  else {
    std::fprintf(stderr, "[demo] Unknown preset '%s'. Use water|blood|honey|mucus|zero_g|all\n", presetArg.c_str());
    return 1;
  }

  // Camera framing: hero thick-walled glass + pouring liquid + wooden caustic pool in front-left +
  // Poly Haven cutting board / apple / lime (left) + ceramic vase (back) + floral jug & steel spoon (right).
  CameraSpec cam{};
  cam.eye = {-0.028f, 0.258f, 0.515f};
  cam.target = {-0.018f, 0.095f, -0.005f};
  cam.up = {0.0f, 1.0f, 0.0f};
  cam.fovYDeg = 37.5f;
  cam.aperture = 0.0014f;  // Subtle natural lens micro-DOF focused on the glass

  for (FluidPreset preset : presets) {
    const auto t0 = std::chrono::steady_clock::now();
    fluidSim.reset(preset, vessel);
    // Run preset-appropriate steps to capture dramatic mid-pour or floating 0-G orb!
    const uint32_t stepsToRun = (preset == FluidPreset::ZeroGWater) ? 85u : simSteps;
    if (!fluidSim.step(stepsToRun, 4u)) {
      std::fprintf(stderr, "[demo] Fluid sim step failed for %s: %s\n", presetName(preset), ctx.lastError().c_str());
      return 1;
    }
    const auto tSim = std::chrono::steady_clock::now();

    const auto opt = presetOpticalProps(preset);
    const auto& fp = fluidSim.params();

    RenderParams rp{};
    // Three-quarter warm sunlit kitchen window from upper-right-back:
    // backlights the liquid inside the glass, illuminates SSS fruit edges, and throws
    // sparkling refracted caustics onto the open wooden countertop front-left of the glass!
    const float sx = 0.68f, sy = 0.56f, sz = -0.47f;
    const float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
    rp.sunDir[0] = sx / sl; rp.sunDir[1] = sy / sl; rp.sunDir[2] = sz / sl;
    rp.sunDir[3] = 0.028f;  // Soft window penumbra
    rp.sunColor[0] = 6.2f; rp.sunColor[1] = 5.5f; rp.sunColor[2] = 4.6f;
    rp.sunColor[3] = 1.05f;  // Poly Haven HDRI intensity

    rp.fluidMin[0] = fp.domainMin[0]; rp.fluidMin[1] = fp.domainMin[1]; rp.fluidMin[2] = fp.domainMin[2];
    rp.fluidMin[3] = opt.isoThreshold;
    rp.fluidMax[0] = fp.domainMax[0]; rp.fluidMax[1] = fp.domainMax[1]; rp.fluidMax[2] = fp.domainMax[2];
    rp.fluidMax[3] = opt.ior;

    rp.fluidAbsorption[0] = opt.absorption[0];
    rp.fluidAbsorption[1] = opt.absorption[1];
    rp.fluidAbsorption[2] = opt.absorption[2];
    rp.fluidAbsorption[3] = opt.scatterStrength;

    rp.fluidScatterColor[0] = opt.scatterColor[0];
    rp.fluidScatterColor[1] = opt.scatterColor[1];
    rp.fluidScatterColor[2] = opt.scatterColor[2];
    rp.fluidScatterColor[3] = opt.roughness;

    // Caustic map covers countertop region around & front-left of the glass tumbler
    rp.causticBounds[0] = -0.36f; rp.causticBounds[1] = -0.26f;
    rp.causticBounds[2] = 0.72f;  rp.causticBounds[3] = 0.72f;
    rp.causticYAndMeta[0] = 0.0f;   // Countertop surface Y
    rp.causticYAndMeta[1] = 2.65f;  // Crisp countertop caustic multiplier
    rp.causticYAndMeta[2] = 1.08f;  // Filmic exposure
    rp.causticYAndMeta[3] = 1.0f;   // SSS radius scale

    // Tight caustic emitter bounds covering glass + fluid stream / 0-G orb
    rp.glassBoundsMin[0] = vessel.centerX - 0.056f;
    rp.glassBoundsMin[1] = 0.0f;
    rp.glassBoundsMin[2] = vessel.centerZ - 0.056f;
    rp.glassBoundsMin[3] = 262144.0f;  // 256K refracted caustic photons!
    rp.glassBoundsMax[0] = vessel.centerX + 0.056f;
    rp.glassBoundsMax[1] = 0.258f;
    rp.glassBoundsMax[2] = vessel.centerZ + 0.056f;
    rp.glassBoundsMax[3] = 1.0f;  // Enable 3D fluid volume

    CameraSpec presetCam = cam;
    if (preset == FluidPreset::ZeroGWater) {
      // Slightly lift target to frame both the glass below and the hovering 0-G crystal orb above
      presetCam.eye = {-0.030f, 0.270f, 0.485f};
      presetCam.target = {-0.015f, 0.118f, -0.005f};
    }

    if (!renderer.renderFrame(presetCam, rp, /*surfelPasses=*/6u, /*samplesPerPixel=*/spp)) {
      std::fprintf(stderr, "[demo] Render failed for %s: %s\n", presetName(preset), ctx.lastError().c_str());
      return 1;
    }

    std::vector<uint8_t> rgba;
    if (!renderer.readbackRgba8(rgba)) {
      std::fprintf(stderr, "[demo] Readback failed for %s\n", presetName(preset));
      return 1;
    }
    const auto pngBytes = fs::encodePng(rgba.data(), static_cast<int>(width), static_cast<int>(height), false, 4);
    const fs_std::path outPath = outDir / (std::string("kitchen_") + presetName(preset) + ".png");
    if (!writeBinaryFile(outPath, pngBytes)) {
      std::fprintf(stderr, "[demo] Failed to write %s\n", outPath.c_str());
      return 1;
    }

    const auto tEnd = std::chrono::steady_clock::now();
    const double simMs = std::chrono::duration<double, std::milli>(tSim - t0).count();
    const double renMs = std::chrono::duration<double, std::milli>(tEnd - tSim).count();
    std::printf("[demo] Rendered %-6s -> %s (%ux%u, %u spp | sim=%.0f ms, gi+caustics+sss=%.0f ms)\n",
                presetName(preset), outPath.c_str(), width, height, spp, simMs, renMs);
  }

  return 0;
}
