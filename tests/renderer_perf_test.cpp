// LINK: engine platform core
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit and regression tests for Firefox WebGL2 & main-thread renderer optimizations:
 *  1. BufferGeometry layout hash caching and invalidation on attribute/index mutations.
 *  2. Dynamic BufferAttribute in-place glBufferSubData reuse and 1.5x growth headroom.
 *  3. DataTexture & CanvasTexture in-place glTexSubImage2D reuse + UV orientation parity.
 *  4. Program/VAO/texture/GL-state/per-frame-uniform deduplication + opaque batch sorting
 *     while preserving strict transparent back-to-front blending order.
 */
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include "engine/engine.h"
#include "engine/geometries.h"
#include "engine/renderer.h"
#include "platform/canvas.h"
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

TexturePtr makeSolidDataTex(int w, int h, uint8_t r, uint8_t g, uint8_t b, bool flipY = false) {
  std::vector<uint8_t> px(static_cast<size_t>(w) * static_cast<size_t>(h) * 4);
  for (size_t i = 0; i < px.size(); i += 4) {
    px[i] = r;
    px[i + 1] = g;
    px[i + 2] = b;
    px[i + 3] = 255;
  }
  auto tex = dataTexture(std::move(px), w, h, PixelFormat::RGBA);
  tex->flipY = flipY;
  tex->needsUpdate();
  return tex;
}

void testLayoutCacheAndRawAccessors(Renderer& renderer) {
  auto geo = boxGeometry(1.0, 1.0, 1.0);
  CHECK(geo->positionRaw() == geo->position().get(), "positionRaw matches position()");
  CHECK(geo->normalRaw() == geo->normal().get(), "normalRaw matches normal()");
  CHECK(geo->uvRaw() == geo->uv().get(), "uvRaw matches uv()");
  CHECK(geo->colorRaw() == nullptr, "colorRaw starts null");

  const size_t vCount = geo->positionRaw()->count();
  auto colAttr = attr(std::vector<float>(vCount * 3, 1.0f), 3);
  geo->setAttribute("color", colAttr);
  CHECK(geo->colorRaw() == colAttr.get(), "colorRaw updates on setAttribute");

  auto mat = lambert({.color = Color(0x4488cc), .vertexColors = true});
  auto scene = make<Scene>();
  scene->add(ambientLight(Color(0xffffff), 1.0));
  for (int i = 0; i < 20; i++) {
    auto m = make<Mesh>(geo, mat);
    m->position.set((i % 5 - 2) * 1.5, (i / 5 - 2) * 1.5, -10.0);
    scene->add(m);
  }
  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 100.0);
  cam->position.set(0, 0, 0);

  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.layoutRecomputes == 1, "first frame computes layout once (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutRecomputes));
  CHECK(renderer.perfStats.layoutHits == 19, "first frame reuses cached layout for remaining 19 draws (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutHits));

  // Second frame with zero geometry mutation: zero recomputations.
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.layoutRecomputes == 0, "steady-state frame has 0 layout recomputations (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutRecomputes));
  CHECK(renderer.perfStats.layoutHits == 20, "steady-state frame hits layout cache 20 times (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutHits));

  // Replace an attribute -> must invalidate layout cache and recompute exactly once.
  auto newUv = attr(std::vector<float>(vCount * 2, 0.5f), 2);
  geo->setAttribute("uv", newUv);
  CHECK(geo->uvRaw() == newUv.get(), "uvRaw updates on setAttribute replacement");
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.layoutRecomputes == 1, "setAttribute invalidates layout cache (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutRecomputes));

  // Delete an attribute -> must invalidate layout cache and clear raw pointer.
  geo->deleteAttribute("color");
  CHECK(geo->colorRaw() == nullptr, "deleteAttribute clears colorRaw");
  mat->vertexColors = false;
  mat->needsUpdate();
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.layoutRecomputes == 1, "deleteAttribute invalidates layout cache (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutRecomputes));

  // Direct index mutation (matching offroad.cpp direct assignment) -> must also trigger recompute.
  auto altIdx = geo->index->clone();
  geo->index = altIdx;
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.layoutRecomputes == 1, "direct index replacement invalidates layout cache (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.layoutRecomputes));

  // Geometry copy keeps raw pointers synced.
  auto copied = geo->clone();
  CHECK(copied->positionRaw() == copied->position().get() && copied->positionRaw() != geo->positionRaw(),
        "clone/copy syncs cached raw attribute pointers");
  checkNoGlError("testLayoutCacheAndRawAccessors");
}

void testDynamicBufferSubDataAndGrowth(Renderer& renderer) {
  auto geo = make<BufferGeometry>();
  auto pos = attr(std::vector<float>{
                      -0.5f, -0.5f, 0.0f,
                      0.5f, -0.5f, 0.0f,
                      0.0f, 0.5f, 0.0f,
                  },
                  3);
  pos->setDynamic();
  geo->setAttribute("position", pos);

  auto mat = basic({.color = Color(0x00ff00), .side = Side::Double});
  auto mesh = make<Mesh>(geo, mat);
  mesh->position.set(0, 0, -2.0);
  mesh->frustumCulled = false;

  auto instGeo = boxGeometry(0.2, 0.2, 0.2);
  auto instMesh = make<InstancedMesh>(instGeo, mat, 8);
  instMesh->instanceMatrix->setDynamic();
  instMesh->frustumCulled = false;
  for (int i = 0; i < 8; i++) {
    Matrix4 m;
    m.makeTranslation(-0.8 + i * 0.2, -0.6, -2.5);
    instMesh->setMatrixAt(i, m);
  }
  instMesh->instanceMatrix->needsUpdate();

  auto scene = make<Scene>();
  scene->add(mesh, instMesh);
  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 100.0);

  // Frame 1: initial allocations.
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.bufferAllocations >= 2, "initial upload allocates GPU buffers (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferAllocations));
  CHECK(pos->gpuAllocatedBytes == pos->byteLength(), "initial allocated byte size tracked");

  // Frames 2..11: update both dynamic buffers in-place (zero reallocations!).
  renderer.perfStats.reset();
  for (int f = 0; f < 10; f++) {
    pos->f32[7] = 0.45f + 0.01f * static_cast<float>(f);
    pos->clearUpdateRanges();
    pos->addUpdateRange(0, 9);
    pos->needsUpdate();
    Matrix4 m;
    m.makeTranslation(-0.8 + 0.02 * f, -0.6, -2.5);
    instMesh->setMatrixAt(0, m);
    instMesh->instanceMatrix->needsUpdate();
    renderer.render(*scene, *cam);
  }
  CHECK(renderer.perfStats.bufferAllocations == 0, "in-place dynamic updates do 0 glBufferData reallocations (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferAllocations));
  CHECK(renderer.perfStats.bufferSubDataUploads == 20, "10 frames x 2 dynamic buffers = 20 glBufferSubData uploads (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferSubDataUploads));

  // Growing dynamic buffer: first growth allocates with >=1.5x headroom (aligned to 256 bytes);
  // subsequent small growths fit without reallocating.
  renderer.perfStats.reset();
  pos->f32.resize(300, 0.0f);  // 1200 bytes > 36 bytes
  pos->needsUpdate();
  renderer.render(*scene, *cam);
  const size_t capAfterFirstGrow = pos->gpuAllocatedBytes;
  CHECK(renderer.perfStats.bufferAllocations == 1, "first buffer growth triggers 1 reallocation (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferAllocations));
  CHECK(capAfterFirstGrow >= 1200 && (capAfterFirstGrow % 256) == 0, "growth capacity aligned to 256 bytes (got %zu)", capAfterFirstGrow);

  // Grow again past 1280 to verify 1.5x headroom (~1920+ bytes) absorbs multiple further growths.
  renderer.perfStats.reset();
  pos->f32.resize(360, 0.0f);  // 1440 bytes > 1280 -> allocates >= 2048 bytes
  pos->needsUpdate();
  renderer.render(*scene, *cam);
  const size_t capAfterSecondGrow = pos->gpuAllocatedBytes;
  CHECK(capAfterSecondGrow >= 1920, "1.5x headroom applied on dynamic growth (got %zu)", capAfterSecondGrow);

  renderer.perfStats.reset();
  for (int step = 1; step <= 4; step++) {
    pos->f32.resize(static_cast<size_t>(360 + step * 24), 0.0f);  // up to 1824 bytes <= capAfterSecondGrow
    pos->needsUpdate();
    renderer.render(*scene, *cam);
  }
  CHECK(renderer.perfStats.bufferAllocations == 0, "subsequent growths within 1.5x headroom do 0 reallocations (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferAllocations));
  CHECK(renderer.perfStats.bufferSubDataUploads == 4, "all 4 growths within headroom use glBufferSubData (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.bufferSubDataUploads));

  checkNoGlError("testDynamicBufferSubDataAndGrowth");
}

void testTextureSubImageAndOrientation(Renderer& renderer) {
  auto dataTex = makeSolidDataTex(32, 32, 40, 120, 220, true);
  Canvas cv(64, 64);
  Ctx2D ctx = cv.getContext2D();
  // Paint top half red, bottom half blue to verify flipY orientation parity.
  ctx.fillStyle("#e02020");
  ctx.fillRect(0, 0, 64, 32);
  ctx.fillStyle("#2040e0");
  ctx.fillRect(0, 32, 64, 32);
  auto cvTex = canvasTexture(cv);
  cvTex->srgb = true;
  cvTex->generateMipmaps = false;
  cvTex->minFilter = Filter::Linear;
  cvTex->magFilter = Filter::Linear;

  auto quad = planeGeometry(2.0, 2.0);
  auto matCanvas = basic({.map = cvTex, .toneMapped = false});
  auto matData = basic({.map = dataTex, .toneMapped = false});
  auto meshCanvas = make<Mesh>(quad, matCanvas);
  meshCanvas->position.set(0, 0, -1.5);
  auto meshData = make<Mesh>(quad, matData);
  meshData->position.set(0, 0, -2.5);

  auto scene = make<Scene>();
  scene->add(meshCanvas, meshData);
  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 100.0);

  // Frame 1: both textures allocate storage once.
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.texAllocations == 2, "initial texture uploads allocate 2 textures (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.texAllocations));
  CHECK(renderer.perfStats.texSubImageUploads == 0, "initial uploads do 0 texSubImage2D (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.texSubImageUploads));

  // Verify CanvasTexture flipY orientation via framebuffer readback (top row in OpenGL is y = H-1).
  std::vector<uint8_t> fb(256 * 256 * 4);
  renderer.readPixels(0, 0, 256, 256, fb.data());
  const size_t topIdx = (static_cast<size_t>(180) * 256 + 128) * 4;
  const size_t botIdx = (static_cast<size_t>(76) * 256 + 128) * 4;
  CHECK(fb[topIdx] > 180 && fb[topIdx + 2] < 80, "CanvasTexture top half renders red (got RGB=%u,%u,%u)",
        fb[topIdx], fb[topIdx + 1], fb[topIdx + 2]);
  CHECK(fb[botIdx + 2] > 180 && fb[botIdx] < 80, "CanvasTexture bottom half renders blue (got RGB=%u,%u,%u)",
        fb[botIdx], fb[botIdx + 1], fb[botIdx + 2]);

  // Frame 2: unchanged textures do zero uploads.
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.texAllocations == 0 && renderer.perfStats.texSubImageUploads == 0,
        "unchanged textures trigger 0 uploads (alloc=%llu, sub=%llu)",
        static_cast<unsigned long long>(renderer.perfStats.texAllocations),
        static_cast<unsigned long long>(renderer.perfStats.texSubImageUploads));

  // Frames 3..7: repeated updates at same dimensions use glTexSubImage2D exclusively.
  renderer.perfStats.reset();
  for (int i = 0; i < 5; i++) {
    ctx.fillStyle("#20d040");
    ctx.fillRect(0, 0, 64, 64);
    cvTex->needsUpdate();
    (*dataTex->data)[0] = static_cast<uint8_t>(50 + i * 20);
    dataTex->needsUpdate();
    renderer.render(*scene, *cam);
  }
  CHECK(renderer.perfStats.texAllocations == 0, "same-size texture updates do 0 reallocations (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.texAllocations));
  CHECK(renderer.perfStats.texSubImageUploads == 10, "5 updates x 2 textures = 10 glTexSubImage2D calls (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.texSubImageUploads));

  // Verify updated green canvas color actually reached GPU pixels via texSubImage2D.
  renderer.readPixels(0, 0, 256, 256, fb.data());
  CHECK(fb[topIdx + 1] > 170 && fb[topIdx] < 80, "texSubImage2D updated CanvasTexture pixels to green (got RGB=%u,%u,%u)",
        fb[topIdx], fb[topIdx + 1], fb[topIdx + 2]);

  // Resize DataTexture -> cleanly reallocates once.
  dataTex->width = 64;
  dataTex->height = 64;
  dataTex->data->assign(64 * 64 * 4, 200);
  dataTex->needsUpdate();
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  CHECK(renderer.perfStats.texAllocations == 1, "resized texture reallocates once (got %llu)",
        static_cast<unsigned long long>(renderer.perfStats.texAllocations));

  checkNoGlError("testTextureSubImageAndOrientation");
}

void testStateUniformDeduplicationAndSortParity(Renderer& renderer) {
  auto scene = make<Scene>();
  scene->fog = std::make_shared<Fog>(Color(0x90a8c0), 20.0, 200.0);
  scene->add(ambientLight(Color(0x404050), 0.6));
  scene->add(hemisphereLight(Color(0x88bbff), Color(0x443322), 0.7));
  auto sun = directionalLight(Color(0xffffff), 1.0);
  sun->position.set(10, 20, 10);
  scene->add(sun);

  auto texA = makeSolidDataTex(16, 16, 200, 100, 80);
  auto texB = makeSolidDataTex(16, 16, 80, 140, 220);
  auto mat0 = lambert({.color = Color(0xffffff), .map = texA});
  auto mat1 = lambert({.color = Color(0xeeddaa), .map = texB});
  auto mat2 = phong({.color = Color(0xdddddd), .map = texA, .shininess = 40});
  auto mat3 = phong({.color = Color(0xaaccff), .map = texB, .shininess = 20});
  std::vector<MaterialPtr> mats = {mat0, mat1, mat2, mat3};

  auto geoA = boxGeometry(0.4, 0.4, 0.4);
  auto geoB = sphereGeometry(0.25, 10, 8);

  // Add 160 opaque meshes with interleaved materials & depths to stress sorting and state deduplication.
  for (int i = 0; i < 160; i++) {
    auto m = make<Mesh>((i & 1) ? geoA : geoB, mats[static_cast<size_t>(i % 4)]);
    const double x = ((i % 16) - 7.5) * 0.6;
    const double y = ((i / 16) - 4.5) * 0.6;
    const double z = -8.0 - static_cast<double>((i * 7) % 13) * 0.5;
    m->position.set(x, y, z);
    m->frustumCulled = false;
    scene->add(m);
  }

  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 200.0);
  cam->position.set(0, 0, 2.0);
  renderer.setClearColor(Color(0x000000), 1.0);

  // Warmup frame (compiles programs, uploads static geometry & textures).
  renderer.render(*scene, *cam);

  // Measure steady-state frame.
  renderer.perfStats.reset();
  renderer.render(*scene, *cam);
  const auto st = renderer.perfStats;
  std::printf("  Multi-mesh (160 draws, 4 mats, 2 progs): progBinds=%llu (skips=%llu), matPasses=%llu (skips=%llu), "
              "frameUniPasses=%llu (skips=%llu), texBinds=%llu (activeTex=%llu, skips=%llu), "
              "uniformCalls=%llu (skips=%llu), stateCalls=%llu (skips=%llu)\n",
              static_cast<unsigned long long>(st.programBinds), static_cast<unsigned long long>(st.programSkips),
              static_cast<unsigned long long>(st.materialUniformPasses), static_cast<unsigned long long>(st.materialUniformSkips),
              static_cast<unsigned long long>(st.frameUniformPasses), static_cast<unsigned long long>(st.frameUniformSkips),
              static_cast<unsigned long long>(st.textureBinds), static_cast<unsigned long long>(st.activeTextureCalls),
              static_cast<unsigned long long>(st.textureSkips),
              static_cast<unsigned long long>(st.uniformCalls), static_cast<unsigned long long>(st.uniformSkips),
              static_cast<unsigned long long>(st.stateCalls), static_cast<unsigned long long>(st.stateSkips));

  CHECK(st.programBinds == 2, "opaque sort batches 160 draws into exactly 2 glUseProgram calls (got %llu)",
        static_cast<unsigned long long>(st.programBinds));
  CHECK(st.programSkips == 158, "158 redundant glUseProgram calls skipped (got %llu)",
        static_cast<unsigned long long>(st.programSkips));
  CHECK(st.frameUniformPasses == 2, "frame uniforms uploaded once per program = 2 passes (got %llu)",
        static_cast<unsigned long long>(st.frameUniformPasses));
  CHECK(st.frameUniformSkips == 158, "158 redundant frame uniform passes skipped (got %llu)",
        static_cast<unsigned long long>(st.frameUniformSkips));
  CHECK(st.materialUniformPasses == 4, "material uniforms uploaded once per material = 4 passes (got %llu)",
        static_cast<unsigned long long>(st.materialUniformPasses));
  CHECK(st.materialUniformSkips == 156, "156 redundant material uniform passes skipped (got %llu)",
        static_cast<unsigned long long>(st.materialUniformSkips));
  CHECK(st.textureBinds <= 4 && st.activeTextureCalls <= 4,
        "minimal texture binds/activeTexture calls (binds=%llu, active=%llu)",
        static_cast<unsigned long long>(st.textureBinds), static_cast<unsigned long long>(st.activeTextureCalls));
  CHECK(st.uniformSkips > 150, "per-slot uniform cache skips >150 redundant glUniform* calls (got %llu)",
        static_cast<unsigned long long>(st.uniformSkips));
  CHECK(st.stateSkips > st.stateCalls * 10, "GL state cache skips >10x more state calls than it issues (calls=%llu, skips=%llu)",
        static_cast<unsigned long long>(st.stateCalls), static_cast<unsigned long long>(st.stateSkips));

  // Verify strict transparent back-to-front ordering is NEVER broken by opaque sort changes.
  auto tScene = make<Scene>();
  auto quad = planeGeometry(2.0, 2.0);
  auto nearRedMat = basic({.color = Color(0xff0000), .transparent = true, .opacity = 0.5, .depthWrite = false, .toneMapped = false});
  auto farBlueMat = basic({.color = Color(0x0000ff), .transparent = true, .opacity = 0.5, .depthWrite = false, .toneMapped = false});
  // Insert near quad BEFORE far quad (worst-case insertion order).
  auto nearRed = make<Mesh>(quad, nearRedMat);
  nearRed->position.set(0, 0, -2.0);
  auto farBlue = make<Mesh>(quad, farBlueMat);
  farBlue->position.set(0, 0, -4.0);
  tScene->add(nearRed, farBlue);

  auto tCam = perspectiveCamera(60.0, 1.0, 0.1, 50.0);
  renderer.setClearColor(Color(0x000000), 1.0);
  renderer.render(*tScene, *tCam);
  std::vector<uint8_t> fb(256 * 256 * 4);
  renderer.readPixels(0, 0, 256, 256, fb.data());
  const size_t cIdx = (128u * 256u + 128u) * 4u;
  // Back-to-front: black -> +50% blue (0,0,0.5) -> +50% red (0.5, 0, 0.25) -> in sRGB R ~= 188, B ~= 137 => R > B + 30.
  // If broken (front-to-back), blue would be on top and B > R!
  CHECK(fb[cIdx] > fb[cIdx + 2] + 25, "transparent back-to-front blend preserves near-red over far-blue (got RGB=%u,%u,%u)",
        fb[cIdx], fb[cIdx + 1], fb[cIdx + 2]);

  checkNoGlError("testStateUniformDeduplicationAndSortParity");
}

void testHighDrawCountFirefoxStress(Renderer& renderer) {
  auto scene = make<Scene>();
  scene->fog = std::make_shared<Fog>(Color(0x90a8c0), 25.0, 300.0);
  scene->add(ambientLight(Color(0x404050), 0.5));
  scene->add(hemisphereLight(Color(0x88bbff), Color(0x443322), 0.7));
  auto sun = directionalLight(Color(0xffffff), 1.0);
  sun->position.set(15, 30, 15);
  scene->add(sun);

  std::vector<TexturePtr> textures;
  for (int t = 0; t < 4; t++) {
    textures.push_back(makeSolidDataTex(32, 32, static_cast<uint8_t>(60 + t * 45), static_cast<uint8_t>(100 + t * 30), static_cast<uint8_t>(180 - t * 30)));
  }
  std::vector<MaterialPtr> mats;
  for (int i = 0; i < 8; i++) {
    if (i < 4) mats.push_back(lambert({.color = Color(0xdddddd), .map = textures[static_cast<size_t>(i % 4)]}));
    else mats.push_back(phong({.color = Color(0xc8d8e8), .map = textures[static_cast<size_t>(i % 4)], .shininess = 25.0 + i * 5.0}));
  }

  std::vector<GeometryPtr> geos = {
      boxGeometry(0.3, 0.3, 0.3),
      sphereGeometry(0.2, 8, 6),
      cylinderGeometry(0.15, 0.15, 0.4, 8),
  };

  constexpr int N = 1200;
  for (int i = 0; i < N; i++) {
    auto m = make<Mesh>(geos[static_cast<size_t>(i % geos.size())], mats[static_cast<size_t>(i % mats.size())]);
    m->position.set(((i % 40) - 20) * 0.5, ((i / 40) - 15) * 0.5, -18.0 - static_cast<double>((i * 13) % 19) * 0.4);
    m->frustumCulled = false;
    scene->add(m);
  }

  auto cam = perspectiveCamera(60.0, 1.0, 0.1, 250.0);
  cam->position.set(0, 0, 5.0);

  // Warmup frame
  renderer.render(*scene, *cam);

  // Measure 10 steady-state frames (1200 draws/frame)
  constexpr int FRAMES = 10;
  renderer.perfStats.reset();
  const auto t0 = std::chrono::steady_clock::now();
  for (int f = 0; f < FRAMES; f++) {
    renderer.render(*scene, *cam);
  }
  const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const auto st = renderer.perfStats;
  const double msPerFrame = elapsedMs / FRAMES;
  std::printf("  Stress (1200 draws x %d frames): %.2f ms/frame | layoutHits=%llu (recomp=%llu) | "
              "progBinds=%llu/%d | matPasses=%llu/%d | activeTex=%llu | texBinds=%llu | "
              "uniformCalls=%llu (skips=%llu) | stateCalls=%llu (skips=%llu)\n",
              FRAMES, msPerFrame,
              static_cast<unsigned long long>(st.layoutHits), static_cast<unsigned long long>(st.layoutRecomputes),
              static_cast<unsigned long long>(st.programBinds), N * FRAMES,
              static_cast<unsigned long long>(st.materialUniformPasses), N * FRAMES,
              static_cast<unsigned long long>(st.activeTextureCalls), static_cast<unsigned long long>(st.textureBinds),
              static_cast<unsigned long long>(st.uniformCalls), static_cast<unsigned long long>(st.uniformSkips),
              static_cast<unsigned long long>(st.stateCalls), static_cast<unsigned long long>(st.stateSkips));

  CHECK(st.layoutRecomputes == 0, "1200-draw stress has 0 layout recomputations (got %llu)",
        static_cast<unsigned long long>(st.layoutRecomputes));
  CHECK(st.layoutHits == static_cast<uint64_t>(N * FRAMES), "1200-draw stress hits layout cache on every draw");
  CHECK(st.programBinds == static_cast<uint64_t>(2 * FRAMES), "1200 draws/frame sorted into 2 program binds/frame (got %llu)",
        static_cast<unsigned long long>(st.programBinds));
  CHECK(st.materialUniformPasses == static_cast<uint64_t>(8 * FRAMES), "1200 draws/frame sorted into 8 material passes/frame (got %llu)",
        static_cast<unsigned long long>(st.materialUniformPasses));
  CHECK(st.activeTextureCalls == static_cast<uint64_t>(FRAMES), "only 1 glActiveTexture call per frame (got %llu)",
        static_cast<unsigned long long>(st.activeTextureCalls));
  checkNoGlError("testHighDrawCountFirefoxStress");
}

}  // namespace

int main() {
  if (!plat::gl::createContext("renderer_perf_test", 256, 256)) {
    std::printf("SKIP: no native OpenGL ES 3 context\n");
    return 0;
  }
  Renderer renderer;
  if (!renderer.init()) {
    std::printf("SKIP: Renderer::init() failed\n");
    return 0;
  }
  renderer.setSize(256, 256);

  testLayoutCacheAndRawAccessors(renderer);
  testDynamicBufferSubDataAndGrowth(renderer);
  testTextureSubImageAndOrientation(renderer);
  testStateUniformDeduplicationAndSortParity(renderer);
  testHighDrawCountFirefoxStress(renderer);

  if (failures > 0) {
    std::printf("renderer_perf_test: FAILED (%d failure(s))\n", failures);
    return 1;
  }
  std::printf("renderer_perf_test: PASS (all layout/buffer/texture/state/uniform/transparency checks passed)\n");
  return 0;
}
