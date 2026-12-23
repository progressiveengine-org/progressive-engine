// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The renderer: draws a Scene as seen by a Camera with WebGL 2 (in the browser) or
 * OpenGL ES 3 (natively) – what THREE.WebGLRenderer does for the game, written for
 * this game:
 *
 *  - every array is uploaded once and again only when its version changed; a
 *    geometry has one vertex array object;
 *  - objects outside the picture are left out by their bounding spheres, before
 *    anything is sent to the graphics card;
 *  - draws are sorted so that the program and the material change as rarely as
 *    possible; what a program needs once a frame (camera, lights, fog) is set once;
 *  - one sun's shadow map, drawn with a small shader of its own;
 *  - the shaders are three.js's (engine/shaders.h), so the picture is the original's.
 *
 * The host makes the context (platform/glhost.h) before init() is called.
 */
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"
#include "engine/shaders.h"

namespace fs {

class Renderer {
 public:
  Renderer();
  ~Renderer();
  Renderer(const Renderer&) = delete;
  Renderer& operator=(const Renderer&) = delete;

  /** take the host's context into use; false: there is none (nothing is drawn then) */
  bool init();
  bool available() const { return available_; }

  /** the size of the picture in CSS pixels, and how many real pixels one of them is */
  void setSize(int width, int height);
  void setPixelRatio(double ratio);
  double getPixelRatio() const { return pixelRatio_; }
  /** the size of the drawing buffer in real pixels */
  /** `renderer.getSize(v)`: the size of the picture in CSS pixels */
  Vector2& getSize(Vector2& target) const {
    target.set(width_, height_);
    return target;
  }
  int bufferWidth() const;
  int bufferHeight() const;

  /** draw the scene (to the screen, or to the target set) */
  void render(Scene& scene, Camera& camera);
  /** run a fullscreen GPU shader pass (e.g. ping-pong wave/wake/foam PDE or meniscus post-pass) into `target` (null = screen) */
  void renderFullscreen(const MaterialPtr& material, const RenderTargetPtr& target = nullptr);
  /** blit current framebuffer color + depth into `dst` (which must have depthTexture = true) for scene refraction/underwater depth */
  bool copyColorDepth(const RenderTargetPtr& dst, const RenderTargetPtr& src = nullptr);
  /** draw to this target from now on (null: the screen) */
  void setRenderTarget(const RenderTargetPtr& target);
  const RenderTargetPtr& getRenderTarget() const { return target_; }
  /** the part of the target that is drawn to, in CSS pixels as three.js (× the pixel ratio for the buffer; unset: all of it) */
  void setViewport(int x, int y, int width, int height);
  void resetViewport();
  /** `renderer.getCurrentViewport(v)`: the part of the current target drawn to, in its real pixels (x, y, width, height) */
  Vector4& getCurrentViewport(Vector4& target) const;
  void setScissor(int x, int y, int width, int height);
  void setScissorTest(bool on);
  /** render() clears colour and depth first */
  bool autoClear = true;
  void clear(bool color = true, bool depth = true);
  /** the colour cleared to where the scene has no background */
  void setClearColor(const Color& color, double alpha = 1);
  /** 2.4 (the reality view's panorama, render/panorama.h): `renderer.getClearColor(c)`, `getClearAlpha()` */
  Color getClearColor() const;
  double getClearAlpha() const;

  /** `renderer.shadowMap` */
  struct ShadowMap {
    bool enabled = false;
    /** false: the shadow map is not drawn anew (the one of the last picture is used) */
    bool autoUpdate = true;
    // --- 2.6 lane perf (part C, docs/PERF-RESEARCH.md §B.2) ---
    /**
     * the screen's picture draws the map anew only every `every`th time while the sun's shadow camera stays within
     * 12 m and keeps its direction: on skipped frames the previous shadow map and frozen shadow matrix are reused.
     * 1: every picture (as up to 2.6.0).
     */
    int every = 1;
    /** a picture into a target (a mirror) uses the screen's map instead of drawing its own (the sun's map is the same for every view) */
    bool targetsReuse = true;
    // --- lane perf: end ---
  } shadowMap;
  /** `renderer.toneMapping = THREE.ACESFilmicToneMapping` (false: none) and its exposure */
  bool toneMapping = false;
  double toneMappingExposure = 1;

  /** `renderer.info.render`: what the last frame took (every render() of it, the shadow map included) */
  struct Info {
    int calls = 0;
    int triangles = 0;
    int points = 0;
    int lines = 0;
    int programs = 0;
    int geometries = 0;
    int textures = 0;
    /** objects that were left out because they are outside the picture */
    int culled = 0;
    bool autoReset = true;
    // --- 2.6 lane perf: what each pass of the picture took (docs/PERF-RESEARCH.md §5, "per-pass counters") ---
    struct Pass {
      int calls = 0;
      int triangles = 0;
    };
    /** the screen's own draws (opaque and transparent) */
    Pass main;
    /** the sun's shadow map drawn for the screen's picture */
    Pass shadow;
    /**
     * everything drawn into targets since the screen's picture before this one – the mirrors (their shadow maps
     * included), the inside mirror on the HUD, a zoomed mirror: the work `calls` / `triangles` do not show, because
     * they are counted anew with each screen picture and the mirrors are drawn before it
     */
    Pass offscreen;
    /**
     * (2.6 lane perf, for measuring) when set: draw calls and triangles by what was drawn – "<pass>:<name>", the pass
     * `main`, `shadow` or `offscreen`, the name the object's or its nearest named ancestor's
     */
    std::map<std::string, std::pair<int, int>>* byName = nullptr;
    /** (2.6 lane perf) the shadow map of the screen's picture was drawn anew (false: the last one was used) */
    bool shadowDrawn = false;
    /** (2.6 lane perf) milliseconds of the screen's picture spent on the scene's matrices and on finding what to draw */
    double matricesMs = 0, projectMs = 0;
    /** the whole frame: the screen's picture, its shadow map and what was drawn into targets for it */
    int frameCalls() const { return calls + offscreen.calls; }
    int frameTriangles() const { return triangles + offscreen.triangles; }
    // --- lane perf: end ---
    void reset() {
      calls = triangles = points = lines = culled = 0;
      main = shadow = offscreen = Pass{};
      shadowDrawn = false;
    }
  } info;
  /** Lightweight GL state, layout-cache, buffer, texture, and uniform deduplication counters. */
  struct PerfStats {
    uint64_t layoutHits = 0;
    uint64_t layoutRecomputes = 0;
    uint64_t bufferAllocations = 0;
    uint64_t bufferSubDataUploads = 0;
    uint64_t texAllocations = 0;
    uint64_t texSubImageUploads = 0;
    uint64_t programBinds = 0;
    uint64_t programSkips = 0;
    uint64_t vaoBinds = 0;
    uint64_t vaoSkips = 0;
    uint64_t textureBinds = 0;
    uint64_t textureSkips = 0;
    uint64_t activeTextureCalls = 0;
    uint64_t frameUniformPasses = 0;
    uint64_t frameUniformSkips = 0;
    uint64_t materialUniformPasses = 0;
    uint64_t materialUniformSkips = 0;
    uint64_t uniformCalls = 0;
    uint64_t uniformSkips = 0;
    uint64_t stateCalls = 0;
    uint64_t stateSkips = 0;
    void reset() { *this = PerfStats{}; }
  } perfStats;
  // --- 2.6 lane perf ---
  /**
   * opaque draws in the order front to back within each program (true), so that the depth test throws away what a
   * nearer surface hides before it is shaded; false: three.js's order (program, material, depth).  The opaque
   * picture is the same either way (tests/perf_bench_realmap_test.cpp compares them).
   */
  bool opaqueFrontToBack = true;
  /**
   * (2.6 lane perf, part C / 3.0.0) a mesh (including InstancedMesh when boundingSphere is available) whose bounding
   * sphere's radius is less than this share of its distance is left out (too small to be seen: 0.004 – a sphere a
   * quarter of a degree across); 0: none (the screen's picture).  The game sets it for the mirrors.
   */
  double smallCull = 0;
  /**
   * 3.0.0: skip the scene.updateMatrixWorld() traversal inside render() when scene matrices were already updated
   * in the current frame (used for mirror passes without re-traversing the scene graph).
   */
  bool skipMatrixUpdate = false;
  /**
   * Engine developer debug visualization & shader/lighting override flags (all off by default).
   * When Off with all override flags false, program keys, variants, and generated GLSL are
   * bit-for-bit identical to stock rendering.
   */
  RenderDebugFlags debug{};
  /**
   * Progressive Engine 0.2.0 real-time Global Illumination & lighting settings (Classic = off by default).
   * When tier == LightingTier::Classic, generated GLSL, program keys, and rendering remain bit-for-bit identical to 0.1.x.
   */
  LightingConfig lighting{};
  /** True while an engine post-processing pipeline redirects the primary screen pass into an offscreen HDR target. */
  bool primaryPassTarget = false;
  // --- lane perf: end ---

  /** `renderer.capabilities.getMaxAnisotropy()` */
  int getMaxAnisotropy();
  /** 2.4: `renderer.capabilities.maxTextureSize` (4096 without a context) */
  int maxTextureSize();
  /** Snap the 500 m camera-relative floating origin to world coordinates (x, z). */
  void setWorldOrigin(double x, double z);
  /** Clear any explicit floating-origin hint (fall back to camera-snapped origin per render). */
  void clearWorldOrigin();
  /** Current 500 m-snapped floating origin (originX, originZ) in world metres. */
  std::pair<double, double> worldOrigin() const;
  /** make the programs the scene needs now, so that the first frame does not stall (`renderer.compile`) */
  void compile(Scene& scene, Camera& camera);
  /** upload a texture now (`renderer.initTexture`) */
  void initTexture(Texture& texture);
  /** Per-frame GPU texture upload budget for textures with `allowDeferredUpload` (0 = unlimited). */
  int maxTextureUploadsPerFrame = 0;
  size_t maxTextureUploadBytesPerFrame = 0;
  /** the pixels of the current target (RGBA, the bottom row first) */
  void readPixels(int x, int y, int width, int height, uint8_t* out);
  /** copy the picture drawn so far into a texture (`copyFramebufferToTexture`) */
  void copyFramebufferToTexture(Texture& texture, int x = 0, int y = 0);

 private:
  struct Impl;
  std::unique_ptr<Impl> d_;
  bool available_ = false;
  int width_ = 1, height_ = 1;
  double pixelRatio_ = 1;
  RenderTargetPtr target_;
};

}  // namespace fs
