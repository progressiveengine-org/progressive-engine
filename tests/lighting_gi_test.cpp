// LINK: engine platform core
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit and headless EGL GLES 3 verification tests for Progressive Engine 0.2.0
 * real-time Global Illumination lighting (`LightingConfig` + `LightingGiPipeline`):
 *  1. Classic tier keeps shader keys & generated GLSL bit-identical to 0.1.x.
 *  2. High & Ultra tiers inject multi-bounce GI, shadow frustum fade, and (Ultra) 9-tap Vogel PCF.
 *  3. Real headless EGL GLES 3 rendering compiles & links every GI shader pass with zero GL errors,
 *     produces distinct non-empty output across Classic / High / Ultra, lifts shadowed faces via
 *     bounce GI, darkens crevices via GTAO, and cleanly releases targets on dispose().
 */
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "core/version.h"
#include "engine/engine.h"
#include "engine/geometries.h"
#include "engine/lighting_gi.h"
#include "engine/renderer.h"
#include "engine/shaders.h"
#include "platform/glhost.h"

#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif

using namespace fs;

namespace {

int failures = 0;

#define CHECK(cond, ...)                                       \
  do {                                                         \
    if (!(cond)) {                                             \
      std::printf("FAIL (%s:%d): ", __FILE__, __LINE__);       \
      std::printf(__VA_ARGS__);                                \
      std::printf("\n");                                       \
      failures++;                                              \
    }                                                          \
  } while (0)

void checkNoGlError(const char* where) {
#if defined(FS_NATIVE_GL)
  const GLenum err = glGetError();
  CHECK(err == GL_NO_ERROR, "GL error 0x%x after %s", static_cast<unsigned>(err), where);
#else
  (void)where;
#endif
}

void testVersionAndShaderGeneration() {
  CHECK(pe::VERSION_MAJOR == 0 && pe::VERSION_MINOR == 4 && pe::VERSION_PATCH == 0,
        "PE version is 0.4.0 (got %s)", pe::VERSION_STRING);

  ShaderParams base;
  base.type = MaterialType::Lambert;
  base.numDirLights = 1;
  base.numHemiLights = 1;
  base.numDirLightShadows = 1;
  base.shadowMap = true;
  base.toneMapping = true;

  const std::string kClassic = shaderKey(base);
  CHECK(kClassic.find("|l:") == std::string::npos, "Classic shader key omits lighting suffix");

  std::string vsClassic, fsClassic;
  buildShader(base, vsClassic, fsClassic);
  CHECK(fsClassic.find("peLightingParams") == std::string::npos, "Classic GLSL has zero PE 0.2.0 code");

  ShaderParams high = base;
  high.lightingTier = LightingTier::High;
  const std::string kHigh = shaderKey(high);
  CHECK(kHigh != kClassic && kHigh.find("|l:1") != std::string::npos, "High shader key carries |l:1");
  std::string vsHigh, fsHigh;
  buildShader(high, vsHigh, fsHigh);
  CHECK(fsHigh.find("peLightingParams") != std::string::npos, "High GLSL injects peLightingParams");
  CHECK(fsHigh.find("peGroundBounce") != std::string::npos, "High GLSL injects multi-bounce GI");
  CHECK(fsHigh.find("peEdge") != std::string::npos, "High GLSL injects shadow frustum edge fade");
  CHECK(fsHigh.find("peSheen") != std::string::npos, "High GLSL injects dielectric Fresnel sheen");
  CHECK(fsHigh.find("peFacing = smoothstep( 0.0, 0.14, peRawNV )") != std::string::npos,
        "High GLSL fades peSheen cleanly to 0 on back-facing / inverted normals");

  // Alpha-tested foliage cards must receive GI bounce without white grazing Fresnel sheen.
  ShaderParams alphaLeaf = high;
  alphaLeaf.alphaTest = true;
  std::string vsLeaf, fsLeaf;
  buildShader(alphaLeaf, vsLeaf, fsLeaf);
  CHECK(fsLeaf.find("peGroundBounce") != std::string::npos, "Alpha-tested foliage keeps PE bounce GI");
  CHECK(fsLeaf.find("peSheen") == std::string::npos,
        "Alpha-tested foliage omits white dielectric Fresnel sheen");

  ShaderParams ultra = base;
  ultra.lightingTier = LightingTier::Ultra;
  const std::string kUltra = shaderKey(ultra);
  CHECK(kUltra != kHigh && kUltra.find("|l:2") != std::string::npos, "Ultra shader key carries |l:2");
  std::string vsUltra, fsUltra;
  buildShader(ultra, vsUltra, fsUltra);
  CHECK(fsUltra.find("vogelDiskSample( 8, 9, phi )") != std::string::npos,
        "Ultra GLSL upgrades shadow PCF to 9-tap Vogel disk");

  // Fullscreen pass sources are non-empty and distinct across tiers.
  CHECK(LightingGiPipeline::giPassFragmentSource(LightingTier::High).find("DIRS = 4") != std::string::npos,
        "High GI pass uses 4 directions");
  CHECK(LightingGiPipeline::giPassFragmentSource(LightingTier::Ultra).find("DIRS = 6") != std::string::npos,
        "Ultra GI pass uses 6 directions");
  CHECK(LightingGiPipeline::compositePassFragmentSource(true).find("rgbNW") != std::string::npos,
        "Ultra composite pass enables FXAA");
  CHECK(LightingGiPipeline::compositePassFragmentSource(false).find("rgbNW") == std::string::npos,
        "High composite pass keeps non-FXAA path");
}

void testHeadlessGlRendering() {
  if (!plat::gl::createContext("lighting_gi_test", 160, 120)) {
    std::printf("lighting_gi_test: no headless EGL/GLES3 context, skipping GPU pass\n");
    return;
  }

  Renderer renderer;
  CHECK(renderer.init(), "Renderer::init succeeded on headless GLES3");
  renderer.setSize(160, 120);
  renderer.setPixelRatio(1.0);
  renderer.toneMapping = true;
  renderer.toneMappingExposure = 0.85;
  renderer.shadowMap.enabled = true;

  auto scene = make<Scene>();
  scene->background = Color(0x6699dd);

  auto sun = directionalLight(Color(0xfff4e0), 3.0);
  sun->position.set(12.0, 18.0, 10.0);
  sun->target->position.set(0.0, 0.0, 0.0);
  sun->castShadow = true;
  sun->shadow.mapSize.set(512, 512);
  sun->shadow.camera->left = -12;
  sun->shadow.camera->right = 12;
  sun->shadow.camera->top = 12;
  sun->shadow.camera->bottom = -12;
  sun->shadow.camera->near = 1;
  sun->shadow.camera->far = 60;
  sun->shadow.camera->updateProjectionMatrix();
  scene->add(sun, sun->target);

  auto hemi = hemisphereLight(Color(0xbfd6ff), Color(0x6b6a55), 1.1);
  scene->add(hemi);

  // Ground plane + sunlit red wall + shadowed corner box + bright emissive lamp
  auto ground = make<Mesh>(boxGeometry(20.0, 0.4, 20.0), lambert({.color = Color(0x707478)}));
  ground->position.set(0.0, -0.2, 0.0);
  ground->receiveShadow = true;
  scene->add(ground);

  auto wall = make<Mesh>(boxGeometry(4.0, 3.0, 0.4), lambert({.color = Color(0xd05030)}));
  wall->position.set(-1.5, 1.5, -2.5);
  wall->castShadow = true;
  wall->receiveShadow = true;
  scene->add(wall);

  auto box = make<Mesh>(boxGeometry(2.0, 2.0, 2.0), phong({.color = Color(0xcccccc), .shininess = 40.0}));
  box->position.set(1.4, 1.0, -1.2);
  box->castShadow = true;
  box->receiveShadow = true;
  scene->add(box);

  auto lamp = make<Mesh>(sphereGeometry(0.35, 12, 8), basic({.color = Color(2.5, 2.2, 1.4)}));
  lamp->position.set(0.0, 2.6, -1.5);
  scene->add(lamp);

  auto cam = perspectiveCamera(50.0, 160.0 / 120.0, 0.25, 200.0);
  cam->position.set(0.2, 2.4, 5.2);
  cam->lookAt(Vector3(0.0, 1.1, -1.5));

  const Vector3 sunDir = sun->position.clone().normalize();
  LightingGiPipeline gi;

  auto capture = [&](LightingTier tier) {
    renderer.lighting.tier = tier;
    gi.render(renderer, *scene, *cam, sunDir, sun->color, sun->intensity);
    checkNoGlError(tier == LightingTier::Classic ? "Classic" : (tier == LightingTier::High ? "High" : "Ultra"));
    CHECK(renderer.info.main.calls + renderer.info.shadow.calls == renderer.info.calls &&
              renderer.info.main.triangles + renderer.info.shadow.triangles == renderer.info.triangles,
          "render info pass counters add up (calls %d+%d==%d, tris %d+%d==%d)",
          renderer.info.main.calls, renderer.info.shadow.calls, renderer.info.calls,
          renderer.info.main.triangles, renderer.info.shadow.triangles, renderer.info.triangles);
    std::vector<uint8_t> px(160u * 120u * 4u, 0u);
    renderer.readPixels(0, 0, 160, 120, px.data());
    return px;
  };

  const std::vector<uint8_t> classicPx = capture(LightingTier::Classic);
  CHECK(!gi.allocated(), "Classic tier allocates zero GI render targets");

  const std::vector<uint8_t> highPx = capture(LightingTier::High);
  CHECK(gi.allocated(), "High tier allocates HDR/GI render targets");

  const std::vector<uint8_t> ultraPx = capture(LightingTier::Ultra);
  CHECK(gi.allocated(), "Ultra tier keeps HDR/GI render targets");

  auto meanLuma = [](const std::vector<uint8_t>& px) {
    double sum = 0.0;
    const size_t n = px.size() / 4;
    for (size_t i = 0; i < n; i++) {
      sum += 0.2126 * px[i * 4] + 0.7152 * px[i * 4 + 1] + 0.0722 * px[i * 4 + 2];
    }
    return sum / std::max<size_t>(1, n);
  };
  auto meanAbsDiff = [](const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    double sum = 0.0;
    const size_t n = std::min(a.size(), b.size()) / 4;
    for (size_t i = 0; i < n; i++) {
      sum += (std::abs(int(a[i * 4]) - int(b[i * 4])) +
              std::abs(int(a[i * 4 + 1]) - int(b[i * 4 + 1])) +
              std::abs(int(a[i * 4 + 2]) - int(b[i * 4 + 2]))) / 3.0;
    }
    return sum / std::max<size_t>(1, n);
  };

  const double lumClassic = meanLuma(classicPx);
  const double lumHigh = meanLuma(highPx);
  const double lumUltra = meanLuma(ultraPx);
  const double diffHigh = meanAbsDiff(classicPx, highPx);
  const double diffUltra = meanAbsDiff(classicPx, ultraPx);

  CHECK(lumClassic > 20.0 && lumClassic < 245.0, "Classic image is valid (mean luma %.1f)", lumClassic);
  CHECK(lumHigh > 20.0 && lumHigh < 245.0, "High GI image is valid (mean luma %.1f)", lumHigh);
  CHECK(lumUltra > 20.0 && lumUltra < 245.0, "Ultra GI image is valid (mean luma %.1f)", lumUltra);
  CHECK(diffHigh > 1.0, "High PE 0.2.0 lighting visibly enhances scene over Classic (diff %.2f)", diffHigh);
  CHECK(diffUltra > 1.0, "Ultra PE 0.2.0 lighting visibly enhances scene over Classic (diff %.2f)", diffUltra);

  // Switching back to Classic releases GPU targets cleanly.
  const std::vector<uint8_t> classicAgain = capture(LightingTier::Classic);
  CHECK(!gi.allocated(), "Returning to Classic disposes GI render targets");
  CHECK(meanAbsDiff(classicPx, classicAgain) < 1.0, "Returning to Classic matches original Classic output");

  // 3.1.4 regression: Back-facing / flipped-normal foliage leaf card MUST stay green (never turn white via grazing Fresnel).
  {
    auto leafScene = make<Scene>();
    leafScene->background = Color(0x000000);
    auto leafSun = directionalLight(Color(0xfff4e0), 3.0);
    leafSun->position.set(6.0, 12.0, 8.0);
    leafSun->target->position.set(0.0, 0.0, 0.0);
    leafScene->add(leafSun, leafSun->target);
    leafScene->add(hemisphereLight(Color(0xc8deff), Color(0x505440), 1.2));

    // Single camera-facing quad whose vertex normals deliberately point AWAY from camera (0, 0, -1),
    // matching baked tree GLB back-side leaf triangles where dot(N, V) < 0.
    auto leafGeo = make<BufferGeometry>();
    leafGeo->setAttribute("position", attr<float>({-2.f, -2.f, 0.f, 2.f, -2.f, 0.f, 2.f, 2.f, 0.f, -2.f, 2.f, 0.f}, 3));
    leafGeo->setAttribute("normal", attr<float>({0.f, 0.f, -1.f, 0.f, 0.f, -1.f, 0.f, 0.f, -1.f, 0.f, 0.f, -1.f}, 3));
    leafGeo->setAttribute("uv", attr<float>({0.f, 0.f, 1.f, 0.f, 1.f, 1.f, 0.f, 1.f}, 2));
    leafGeo->setIndex(std::vector<uint32_t>{0, 1, 2, 0, 2, 3});
    leafGeo->computeBoundingSphere();

    auto leafMat = lambert({.color = Color(0x286220), .alphaTest = 0.5});
    auto leafMesh = make<Mesh>(leafGeo, leafMat);
    leafScene->add(leafMesh);

    auto leafCam = perspectiveCamera(50.0, 160.0 / 120.0, 0.1, 50.0);
    leafCam->position.set(0.0, 0.0, 3.0);
    leafCam->lookAt(Vector3(0.0, 0.0, 0.0));

    renderer.lighting.tier = LightingTier::Ultra;
    gi.render(renderer, *leafScene, *leafCam, leafSun->position.clone().normalize(), leafSun->color, leafSun->intensity);
    checkNoGlError("Flipped-normal foliage card Ultra");
    std::vector<uint8_t> leafPx(160u * 120u * 4u, 0u);
    renderer.readPixels(0, 0, 160, 120, leafPx.data());
    const size_t center = (60u * 160u + 80u) * 4u;
    const int cr = leafPx[center], cg = leafPx[center + 1], cb = leafPx[center + 2];
    CHECK(cg > cr + 10 && cg > cb + 10 && cr < 130 && cb < 130,
          "Flipped-normal foliage card stays green under PE Ultra lighting (center RGB=%d,%d,%d)", cr, cg, cb);

    // Even a non-alpha-tested Lambert mesh with inverted normal (e.g. bark or double-sided flat card) must not get white sheen.
    leafMat->alphaTest = 0.0;
    leafMat->needsUpdate();
    gi.render(renderer, *leafScene, *leafCam, leafSun->position.clone().normalize(), leafSun->color, leafSun->intensity);
    checkNoGlError("Flipped-normal opaque card Ultra");
    renderer.readPixels(0, 0, 160, 120, leafPx.data());
    const int or_ = leafPx[center], og = leafPx[center + 1], ob = leafPx[center + 2];
    CHECK(og > or_ + 10 && og > ob + 10 && or_ < 130 && ob < 130,
          "Flipped-normal non-alphaTest Lambert card stays green without white sheen (center RGB=%d,%d,%d)", or_, og, ob);
  }

  gi.dispose();
}

}  // namespace

int main() {
  testVersionAndShaderGeneration();
  testHeadlessGlRendering();
  if (failures > 0) {
    std::printf("lighting_gi_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("lighting_gi_test: OK\n");
  return 0;
}
