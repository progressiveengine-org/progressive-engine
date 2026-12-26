// SPDX-License-Identifier: AGPL-3.0-only
// LINK: geo reality engine spatial net core platform i18n
/**
 * Standalone unit tests for Progressive Engine's migrated geodetic (`pe_geo`),
 * procedural geometry (`engine/earcut.h`, `engine/meshacc.h`), streaming archive
 * (`core/tarindex.h`), and 64-bit spatial containers (`spatial/sparse.h`, `spatial/seggrid.h`).
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "core/tarindex.h"
#include "engine/earcut.h"
#include "engine/meshacc.h"
#include "geo/proj.h"
#include "geo/utm.h"
#include "net/client.h"
#include "spatial/seggrid.h"
#include "spatial/sparse.h"

using namespace fs;

namespace {

int gChecks = 0;

void check(bool ok, const char* msg) {
  ++gChecks;
  if (!ok) {
    std::fprintf(stderr, "pe_geo_mesh_test FAIL: %s\n", msg);
    std::abort();
  }
}

void writeOctal(uint8_t* dst, size_t len, uint64_t val) {
  std::memset(dst, '0', len - 1);
  dst[len - 1] = 0;
  size_t i = len - 1;
  while (i > 0 && val > 0) {
    dst[--i] = static_cast<uint8_t>('0' + (val & 7u));
    val >>= 3;
  }
}

std::vector<uint8_t> makeUstarFile(const std::string& path, const std::string& payload) {
  std::vector<uint8_t> out(512, 0);
  std::memcpy(out.data(), path.data(), std::min(path.size(), size_t{99}));
  writeOctal(out.data() + 100, 8, 0644);
  writeOctal(out.data() + 124, 12, payload.size());
  out[156] = '0';
  std::memcpy(out.data() + 257, "ustar", 5);
  std::memset(out.data() + 148, ' ', 8);
  uint32_t sum = 0;
  for (uint8_t b : out) sum += b;
  writeOctal(out.data() + 148, 7, sum);
  out[155] = ' ';

  out.insert(out.end(), payload.begin(), payload.end());
  const size_t rem = payload.size() % 512;
  if (rem != 0) out.resize(out.size() + (512 - rem), 0);
  out.resize(out.size() + 1024, 0);
  return out;
}

}  // namespace

int main() {
  // 1. Geodetic projections: UTM 32N + LCC-Eurasia round-trips
  {
    const auto [e, n] = latLonToUtm32(51.2535, 9.4000);
    const auto [lat, lon] = utm32ToLatLon(e, n);
    check(std::fabs(lat - 51.2535) < 1e-6 && std::fabs(lon - 9.4000) < 1e-6, "UTM32N forward/inverse round-trip");

    const auto [lx, lz] = lccEurasiaLatLonToWorld(55.7558, 37.6173);  // Moscow
    const auto [mlat, mlon] = lccEurasiaWorldToLatLon(lx, lz);
    check(std::fabs(mlat - 55.7558) < 1e-6 && std::fabs(mlon - 37.6173) < 1e-6, "LCC-Eurasia Moscow round-trip");
    check(std::fabs(lccEurasiaScaleFactor(47.0) - 1.0) < 1e-4 && std::fabs(lccEurasiaScaleFactor(60.0) - 1.0) < 1e-4,
          "LCC-Eurasia standard parallels have unit scale factor");
    check(parseProjection("lcc_eurasia") == ProjectionKind::LccEurasia &&
              parseProjection("utm32n") == ProjectionKind::Utm32N,
          "parseProjection identifies utm32n and lcc_eurasia");
  }

  // 2. Earcut 3.2.4 triangulation (quad + >80-vertex concave circle triggering Morton Z-order)
  {
    const std::vector<double> quad = {0, 0, 10, 0, 10, 10, 0, 10};
    const std::vector<uint32_t> qIdx = gen::earcut(quad, 2);
    check(qIdx.size() == 6u, "earcut triangulates quad into 2 triangles");

    std::vector<double> ring;
    constexpr int kN = 96;
    ring.reserve(kN * 2);
    for (int i = 0; i < kN; ++i) {
      const double a = (2.0 * 3.14159265358979323846 * i) / kN;
      const double r = (i % 4 == 0) ? 8.0 : 12.0;
      ring.push_back(std::cos(a) * r);
      ring.push_back(std::sin(a) * r);
    }
    const std::vector<uint32_t> rIdx = gen::earcut(ring, 2);
    check(rIdx.size() == static_cast<size_t>((kN - 2) * 3), "earcut Z-order triangulates 96-vertex star polygon");
  }

  // 3. MeshAcc winding normalization & RAII OwnerScope
  {
    gen::MeshAcc acc(1, 0);
    const uint32_t a = acc.vert(0, 0, 0, {1});
    const uint32_t b = acc.vert(0, 0, 4, {1});
    const uint32_t c = acc.vert(4, 0, 0, {1});
    {
      gen::OwnerScope scope(42u);
      check(gen::currentOwner() == 42u, "OwnerScope sets thread-local owner");
      acc.tri(a, c, b, 0, 1, 0);  // deliberately inverted -> auto-flipped to +Y normal
    }
    check(gen::currentOwner() == 0u, "OwnerScope restores previous owner");
    check(acc.idx.size() == 3u && acc.own.size() == 1u && acc.own[0] == 42u, "MeshAcc records triangle and owner");
  }

  // 4. TarIndexer O(1)-memory streaming archive scan & path normalization
  {
    check(mapPath("./map/tiles/10_20.fsb") == "tiles/10_20.fsb", "mapPath normalizes ./map/ prefix");
    const std::string body = "progressive-engine-tar-payload";
    const std::vector<uint8_t> tar = makeUstarFile("./map/tiles/hello.bin", body);
    std::vector<TarIndexEntry> entries;
    TarIndexer idx([&](const TarIndexEntry& e) { entries.push_back(e); });
    // Feed in odd 73-byte chunks to verify streaming boundary handling
    for (size_t off = 0; off < tar.size(); off += 73) {
      const size_t n = std::min(size_t{73}, tar.size() - off);
      idx.push(tar.data() + off, n);
    }
    idx.finish();
    check(entries.size() == 1u && entries[0].path == "tiles/hello.bin" &&
              entries[0].offset == 512.0 && entries[0].size == static_cast<double>(body.size()),
          "TarIndexer locates streamed ustar entry accurately");
  }

  // 5. Sparse<T> 64-bit paged container + SegGrid 2D AABB spatial hash
  {
    Sparse<int> sp;
    constexpr int64_t kHighId = (int64_t{1} << 40) + 17;
    sp.set(5, std::make_unique<int>(50));
    sp.set(kHighId, std::make_unique<int>(99));
    check(sp[5] != nullptr && *sp[5] == 50 && sp[kHighId] != nullptr && *sp[kHighId] == 99,
          "Sparse<T> handles low and 64-bit high keys");
    sp.set(kHighId, nullptr);
    check(sp[kHighId] == nullptr && sp.count() == 1u, "Sparse<T> reclaims emptied pages cleanly");

    SegGrid sg(40.0);
    sg.insertBox(0.0, 0.0, 50.0, 10.0, 12345, 0.0, 0.0, 50.0, 10.0);
    const SegCell* cell = sg.cellAt(10.0, 5.0);
    check(cell != nullptr && cell->codes.size() == 1u && cell->codes[0] == 12345, "SegGrid inserts and queries cell");
    sg.removeBox(0.0, 0.0, 50.0, 10.0, 12345);
    check(sg.cellAt(10.0, 5.0) == nullptr, "SegGrid erases emptied cells on removeBox");
  }

  // 6. net/client URL normalisation & token validation
  {
    check(net::validToken("abc12345_token-01") && !net::validToken("short") && !net::validToken("bad space token"),
          "net::validToken validates token format");
    const auto u1 = net::normaliseServerUrl("https://example.org/");
    const auto u2 = net::normaliseServerUrl("localhost:8080");
    check(u1.has_value() && *u1 == "https://example.org" && u2.has_value() && *u2 == "http://localhost:8080",
          "net::normaliseServerUrl normalizes HTTPS and localhost addresses");
  }

  std::printf("pe_geo_mesh_test: ok (%d checks)\n", gChecks);
  return 0;
}
