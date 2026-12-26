// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (spectrum.js, wake.js, wake-bed.js, foam.js, flow-map.js,
//         water.js, optics.js, lake-optics.js, caustics.js, shingle.js, snell.js,
//         waterline.js, dive.js, rain.js, stage.js)
/**
 * @file sierra_water_gpu.h
 * 100% same-technology C++20 / OpenGL ES 3.00 GPU Sierra Water engine for DriveSim 3.0.0:
 *  - SpectralWaveSim: 128x128 (or 64x64) GPU Stockham mixed-radix-4 dual-band FFT wave
 *    synthesis (RG32F butterflies -> RG16F height + mipmapped RGBA16F slope windMap) +
 *    exact matching ~896-mode CPU buoyancy probe (zero GPU readback).
 *  - WakeSolver: 60 Hz MRT (RGBA16F state + RG16F material drift) dispersive PDE wake
 *    solver with rolling 64x64 bathymetry tile & post-step slope resolve pass. Supports
 *    both motor launch (384x384, 38.4 m) and kayak (256x256, 22.5 m) simultaneously.
 *  - FoamSolver: 60 Hz MRT (RGBA16F foam/air/relief + RG16F eddy memory) persistent foam
 *    advection solver with filmRestore = 0.44 variance restoration.
 *  - FlowMap2DArray: 128x128x4 GL_TEXTURE_2D_ARRAY hydraulic current & depth/turbidity map.
 *  - RainRippleMap: 256x256 mipmapped capillary-gravity raindrop normal map (storm > 0).
 *  - SkylineSnell: 128-bin azimuth skyline packed as vec4 skyline[64] for Snell's Window.
 *  - SierraBasinWater: Pebbled/cobblestone shallow lake bed (shingle.js + live caustics) +
 *    double-sided 3D vertex-displaced water surface (above-water true depth-guided refraction
 *    + optics + planar reflections + GGX + hull/prop wash; below-water Snell's Window + TIR) +
 *    SceneRefractionCapture + DiveMeniscusPass (god rays + 3D flecks + 13-tap meniscus lens).
 */
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "engine/engine.h"
#include "engine/math.h"
#include "engine/renderer.h"
#include "water/sierra_boats.h"
#include "water/sierra_water.h"

namespace fs::sierra::gpu {

/** Bathymetric water depth query callback at world (x, z): returns signed depth in metres (> 0 = wet). */
using DepthCallback = std::function<double(double worldX, double worldZ)>;

/** Horizontal ambient water current query callback at world (x, z): returns (vx, vz) in m/s. */
using CurrentCallback = std::function<Vector2(double worldX, double worldZ)>;

// ---------------------------------------------------------------------------
// 1. SpectralWaveSim — GPU Stockham Radix-4 FFT + Matching CPU Buoyancy Probe
// ---------------------------------------------------------------------------

struct SpectrumInspect {
  int size = 0;
  std::array<double, 2> maxDftError = {0.0, 0.0};
  std::array<double, 2> rmsHeight = {0.0, 0.0};
  double buoyancyRmse = 0.0;
  double buoyancyMax = 0.0;
  uint32_t glError = 0;
};

class SpectralWaveSim {
 public:
  explicit SpectralWaveSim(int size = 128);
  ~SpectralWaveSim();
  SpectralWaveSim(const SpectralWaveSim&) = delete;
  SpectralWaveSim& operator=(const SpectralWaveSim&) = delete;

  int size() const { return size_; }
  double lastTime() const { return lastTime_; }
  double lastBack() const { return lastBack_; }

  /** Advance GPU Stockham FFT to `time` (seconds) and directional reverse blend `back` in [0, 1]. */
  void update(Renderer& renderer, double time, double back = 0.0);

  /** Force recomputation on the next update(). */
  void invalidate() { dirty_ = true; }

  /** RG16F bilinear-filtered wave height texture (R = 26.4 m band, G = 5.82 m band). */
  TexturePtr heightTexture() const { return result_ ? result_->texture : nullptr; }

  /** Mipmapped RGBA16F dual-band surface slope texture (RG = band0, BA = band1, biased +0.5). */
  TexturePtr gradientTexture() const { return gradients_ ? gradients_->texture : nullptr; }

  /**
   * Exact CPU Fourier sum over the dominant energetic modes of Band 0 (`26.4 m`),
   * matching the GPU Stockham FFT phase with zero framebuffer readback.
   */
  double heightAt(double x, double z, double lead = 0.0, double time = -1.0,
                  double back = -1.0, Vector2* slopeOut = nullptr) const;

  /** Read back GPU height field and verify against direct 2D DFT & CPU probe (for unit tests). */
  SpectrumInspect inspect(Renderer& renderer) const;

  void dispose();

 private:
  struct BuoyancyProbe {
    struct Shell {
      int r = 0;
      double omega = 0.0;
      size_t end = 0;
    };
    int size = 128;
    int limit = 1;
    std::vector<Shell> shells;
    std::vector<double> coeff;       // 4 * numModes
    std::vector<uint16_t> coords;    // 2 * numModes
    std::vector<double> filter;      // limit + 1
    std::vector<double> derivative;  // 4 * limit + 2
    mutable double prevTime = -1e9;
    mutable std::vector<double> rotated;  // 2 * numModes
    mutable std::vector<double> ex;
    mutable std::vector<double> ez;

    void init(const std::vector<float>& seeds, int n);
    double eval(double x, double z, double time, Vector2* slopeOut) const;
  };

  int size_ = 128;
  bool dirty_ = true;
  double lastTime_ = -1.0;
  double lastBack_ = 0.0;
  std::array<double, 2> rho_ = {0.0, 0.0};

  std::vector<float> seedsForward_;
  std::vector<float> seedsReverse_;
  BuoyancyProbe probeForward_;
  BuoyancyProbe probeReverse_;

  TexturePtr initTex_;
  TexturePtr reverseTex_;
  RenderTargetPtr scratchA_;
  RenderTargetPtr scratchB_;
  RenderTargetPtr result_;
  RenderTargetPtr gradients_;

  MaterialPtr matAdvance_;
  MaterialPtr matButterfly_;
  MaterialPtr matDerivatives_;

  UniformPtr uSeed_;
  UniformPtr uLake_;
  UniformPtr uBlend_;
  UniformPtr uClock_;
  UniformPtr uInputMap_;
  UniformPtr uVertical_;
  UniformPtr uLengthPair_;
  UniformPtr uSubsize_;
};

// ---------------------------------------------------------------------------
// 2. WakeSolver — 60 Hz MRT Ping-Pong Dispersive PDE Wake + Rolling Bathymetry
// ---------------------------------------------------------------------------

struct WakeInspect {
  int dimension = 0;
  double extent = 0.0;
  double minH = 0.0;
  double maxH = 0.0;
  int wetCells = 0;
  int foamCells = 0;
  int badNaNs = 0;
};

class WakeSolver {
 public:
  explicit WakeSolver(bool motorCraft, int resolution = 384);
  ~WakeSolver();
  WakeSolver(const WakeSolver&) = delete;
  WakeSolver& operator=(const WakeSolver&) = delete;

  bool isMotor() const { return motor_; }
  int resolution() const { return n_; }
  double extent() const { return extent_; }
  bool active() const { return active_; }

  void reset();

  /**
   * Advance the 60 Hz dispersive wake PDE for one frame using `craft` state and live bathymetry/current.
   * Safe to step deterministically with dt = 1/60 in pre-roll loops.
   */
  void update(Renderer& renderer, double dt, const boats::WakeCraftState& craft,
              const DepthCallback& depthFn, const CurrentCallback& currentFn);

  /**
   * Resolve centered finite-difference wake slopes into scratch attachment 0 (`vec4(hx, hz, foam, energy)`).
   * Cached per step so repeated calls within a frame cost zero extra GPU passes.
   */
  TexturePtr resolvedSurface(Renderer& renderer);

  /** Raw PDE state texture (`vec4(height, velocity, foam, energy)`). */
  TexturePtr stateTexture() const { return targetA_ ? targetA_->texture : nullptr; }

  /** Material-coordinate drift texture (`vec2(originOffsetX, originOffsetZ)`). */
  TexturePtr driftTexture() const { return (targetA_ && targetA_->textures.size() > 1) ? targetA_->textures[1] : nullptr; }

  /** `(originX, originZ, 1/extent, cellMeters)` */
  Vector4 region() const { return region_; }
  /** Sub-step pose residual `(dx, dz, cos(dYaw), sin(dYaw))` */
  Vector4 residual() const { return residual_; }
  /** Repeating froth advection UV phases */
  Vector4 advection() const { return advection_; }
  /** Latest rendered hull pose `(x, z, sin(yaw), cos(yaw))` */
  Vector4 hullPose() const { return hullPose_; }

  /** Read back GPU state and verify non-zero waves/foam and zero NaNs (for unit tests). */
  WakeInspect inspect(Renderer& renderer) const;

  void dispose();

 private:
  void updateBedTile(double x, double z, const DepthCallback& depthFn);
  void alignResidual(double x, double z, double yaw);

  bool motor_ = true;
  int n_ = 384;
  double extent_ = 38.4;
  double cell_ = 0.1;
  bool active_ = false;
  bool fresh_ = true;
  bool resolved_ = false;

  double balance_ = 0.0;
  double lastX_ = 0.0, lastZ_ = 0.0, lastYaw_ = 0.0;
  double ox_ = 0.0, oz_ = 0.0;
  int lastSide_ = 0;
  double lastWet_ = 0.0;
  int band_ = 0;

  boats::WakeCraftState prior_{};
  bool havePrior_ = false;

  // Rolling 64x64 bathymetry tile (wake-bed.js)
  static constexpr int kBedSize = 64;
  int bedX_ = 0, bedZ_ = 0;
  bool bedValid_ = false;
  std::vector<uint8_t> bedData_;
  std::vector<uint8_t> wideBedData_;
  TexturePtr bedTex_;
  TexturePtr wideBedTex_;

  RenderTargetPtr targetA_;
  RenderTargetPtr targetB_;
  MaterialPtr matStep_;
  MaterialPtr matSlopes_;

  UniformPtr uPrior_, uPriorDrift_, uShift_, uPose_, uStroke_, uRelease_, uFresh_;
  UniformPtr uDx_, uSpan_, uC2_, uMotor_, uDrive_, uFans_;
  UniformPtr uBathymetry_, uWideBed_, uOrigin_, uDispersion_, uSpeedHead_, uBoil_, uWeight_, uLongHop_, uTipTransfer_;
  UniformPtr uSlopeStateMap_;

  Vector4 region_{1e5, 1e5, 0.0, 0.0};
  Vector4 residual_{0.0, 0.0, 1.0, 0.0};
  Vector4 advection_{0.0, 0.0, 0.0, 0.0};
  Vector4 hullPose_{1e5, 1e5, 0.0, 1.0};
};

// ---------------------------------------------------------------------------
// 3. FoamSolver — 60 Hz MRT Persistent Advected Foam (`foam.js`, filmRestore = 0.44)
// ---------------------------------------------------------------------------

class FoamSolver {
 public:
  explicit FoamSolver(int resolution = 256, double spanMeters = 96.0);
  ~FoamSolver();
  FoamSolver(const FoamSolver&) = delete;
  FoamSolver& operator=(const FoamSolver&) = delete;

  void reset();

  /**
   * Step persistent foam transport at 60 Hz centered around `(focusX, focusZ)`,
   * advecting by `flowArray` + injecting wake foam from launch & kayak PDEs + wind crests.
   */
  void update(Renderer& renderer, double dt, double clockSec, double focusX, double focusZ,
              double windForce, TexturePtr flowArray, const Vector4& flowBounds,
              const WakeSolver* launchWake, const WakeSolver* kayakWake,
              TexturePtr surfAtlas, TexturePtr foamAtlas);

  /** RGBA16F persistent foam field `(surfaceFilm, entrainedAir, microRelief, crestSpill)`. */
  TexturePtr texture() const { return targetA_ ? targetA_->texture : nullptr; }

  /** `(originX, originZ, 1/span, span/res)` */
  Vector4 region() const { return region_; }

  void dispose();

 private:
  int n_ = 256;
  double span_ = 96.0;
  double cell_ = 96.0 / 256.0;
  bool fresh_ = true;
  double ox_ = 0.0, oz_ = 0.0;
  double balance_ = 0.0;

  RenderTargetPtr targetA_;
  RenderTargetPtr targetB_;
  MaterialPtr matStep_;

  UniformPtr uPrevFoam_, uPrevEddy_, uShift_, uOrigin_, uSpan_, uDt_, uClock_, uReset_, uWindForce_;
  UniformPtr uFlowArray_, uFlowBounds_, uAtlas_, uFroth_;
  UniformPtr uWake1Map_, uWake1Reg_, uWake2Map_, uWake2Reg_;

  Vector4 region_{1e5, 1e5, 0.0, 0.0};
};

// ---------------------------------------------------------------------------
// 4. FlowMap2DArray — 128x128 x 4 GL_TEXTURE_2D_ARRAY Hydraulic Flow Field
// ---------------------------------------------------------------------------

class FlowMap2DArray {
 public:
  FlowMap2DArray(int nx = 128, int nz = 128);
  ~FlowMap2DArray();

  /**
   * Build the 4-layer GL_TEXTURE_2D_ARRAY across world rectangle `[minX, maxX] x [minZ, maxZ]`
   * from live depth & current callbacks (matching `flow-map.js` 4-layer layout).
   */
  void build(double minX, double maxX, double minZ, double maxZ,
             const DepthCallback& depthFn, const CurrentCallback& currentFn);

  TexturePtr texture() const { return tex_; }
  /** `(minX, minZ, 1/(maxX-minX), 1/(maxZ-minZ))` */
  Vector4 bounds() const { return bounds_; }

  void dispose();

 private:
  int nx_ = 128;
  int nz_ = 128;
  TexturePtr tex_;
  Vector4 bounds_{0.0, 0.0, 0.0, 0.0};
};

// ---------------------------------------------------------------------------
// 5. RainRippleMap — GPU Capillary-Gravity Raindrop Normal Map (`rain.js`)
// ---------------------------------------------------------------------------

class RainRippleMap {
 public:
  explicit RainRippleMap(int resolution = 256, double spanMeters = 5.12);
  ~RainRippleMap();

  /** Update raindrop normal map centered at `(focusX, focusZ)` when `strength > 0.005`. */
  void update(Renderer& renderer, double clockSec, double focusX, double focusZ, double strength);

  TexturePtr texture() const { return target_ ? target_->texture : nullptr; }
  /** `(originX, originZ, 1/span, strength)` */
  Vector4 area() const { return area_; }

  void dispose();

 private:
  int n_ = 256;
  double span_ = 5.12;
  RenderTargetPtr target_;
  MaterialPtr mat_;
  UniformPtr uClock_, uOrigin_, uSpan_, uStrength_;
  Vector4 area_{0.0, 0.0, 1.0 / 5.12, 0.0};
};

// ---------------------------------------------------------------------------
// 6. SkylineSnell — 128-Bin Azimuth Horizon Profile for Underwater Snell's Window
// ---------------------------------------------------------------------------

class SkylineSnell {
 public:
  static constexpr int kBins = 128;

  struct Crown {
    double x = 0.0, y = 0.0, z = 0.0, radius = 4.0;
  };

  SkylineSnell();

  /** Set tree crown spheres `(x, yTop, z, radius)` around the lake shoreline. */
  void setCrowns(std::vector<Crown> crowns);

  /** Update 128-bin horizon profile from camera position `(x, y, z)` and optional terrain height callback. */
  void update(double x, double y, double z, const std::function<double(double, double)>& bankHeightFn = nullptr);

  /** 256 floats packed as `vec4 skyline[64]` uniform. */
  const std::vector<float>& packed() const { return data_; }

 private:
  std::vector<Crown> crowns_;
  std::vector<float> data_;
  std::array<double, kBins> ux_{};
  std::array<double, kBins> uz_{};
  double px_ = 1e12, py_ = 1e12, pz_ = 1e12;
};

// ---------------------------------------------------------------------------
// 7. SierraWaterGPU — Complete Unified GPU Water + Basin + Refraction + Dive/Meniscus Stack
// ---------------------------------------------------------------------------

struct SierraWaterEnv {
  double clock = 0.0;
  double windForce = 1.0;
  Vector2 windDir{0.72, -0.69};
  double clarity = 1.18;
  double warm = 0.0;       // [0..1] golden-hour warmth
  double storm = 0.0;      // [0..1] overcast / rain intensity
  double haze = 0.35;      // [0..1] atmospheric haze
  double backSwell = 0.0;  // [0..1] reverse wave blend
  Vector3 sunDir{0.35, 0.55, 0.75};
  Color sunColor{0xfff2d0};
  Color skyZenith{0x3a74c6};
  Color skyHorizon{0xc2d3e4};
};

struct BasinConfig {
  double centerX = 7010.0;
  double centerZ = -4590.0;
  double waterY = 136.63;
  double radiusX = 320.0;
  double radiusZ = 340.0;
  double maxDepth = 4.2;
  /** Optional polygonal/real-world depth override; if empty, uses smooth natural Bugasee cove basin. */
  DepthCallback depthFn;
  CurrentCallback currentFn;
};

/**
 * Unified 100% GPU Sierra Water engine managing:
 *  - SpectralWaveSim (128x128 GPU Stockham FFT + CPU buoyancy probe)
 *  - Dual WakeSolvers (384x384 Launch + 256x256 Kayak)
 *  - FoamSolver (256x256 MRT persistent advected foam)
 *  - FlowMap2DArray (128x128x4 2D array hydraulic map)
 *  - RainRippleMap (256x256 capillary-gravity rain normal map)
 *  - SkylineSnell (128-bin Snell's Window skyline)
 *  - Optional SierraBasinWater: pebbled/cobblestone lake bed mesh + double-sided 3D vertex-displaced
 *    water mesh + SceneRefractionCapture + DiveMeniscusPass (underwater scattering, volumetric
 *    caustic god rays, 3D flecks, and 13-tap split-waterline meniscus lens!).
 */
class SierraWaterGPU {
 public:
  explicit SierraWaterGPU(int spectrumSize = 128, int launchWakeRes = 384,
                          int kayakWakeRes = 256, int foamRes = 256);
  ~SierraWaterGPU();
  SierraWaterGPU(const SierraWaterGPU&) = delete;
  SierraWaterGPU& operator=(const SierraWaterGPU&) = delete;

  SpectralWaveSim spectrum;
  WakeSolver launchWake;
  WakeSolver kayakWake;
  FoamSolver foam;
  FlowMap2DArray flowMap;
  RainRippleMap rain;
  SkylineSnell skyline;

  /** Shared procedural atlases (256x256 RGBA8 mipmapped). */
  TexturePtr surfAtlas() const { return surfAtlas_; }
  TexturePtr foamAtlas() const { return foamAtlas_; }
  TexturePtr causticAtlas() const { return causticAtlas_; }

  /** Configure lake basin bathymetry, flow map, pebbled shallow bed mesh, and 3D displaced water mesh. */
  void initBasin(const BasinConfig& cfg);

  /** Scene objects created by `initBasin()`:
   *  - `bedMesh`: pebbled/cobblestone shallow lake bed with receiver-space dancing caustics (render in opaque pass!)
   *  - `waterMesh`: double-sided 3D displaced water surface (hide during opaque/refraction pass, show in water pass!) */
  std::shared_ptr<Mesh> bedMesh;
  std::shared_ptr<Mesh> waterMesh;

  /** Evaluate exact water depth at `(worldX, worldZ)` using basin config. */
  double depthAt(double worldX, double worldZ) const;

  /** Evaluate exact ambient horizontal current at `(worldX, worldZ)`. */
  Vector2 currentAt(double worldX, double worldZ) const;

  /**
   * Evaluate exact live water surface elevation `(waterY + spectrum + swell)` for boat buoyancy & camera port,
   * matching the GPU vertex displacement with zero framebuffer readback.
   */
  double surfaceHeightAt(double worldX, double worldZ, double leadSec = 0.0) const;

  /** Advance all GPU simulation passes (FFT spectrum, launch PDE wake, kayak PDE wake, persistent foam, rain). */
  void step(Renderer& renderer, double dt, const SierraWaterEnv& env,
            double focusX, double focusZ,
            const boats::WakeCraftState* launchState = nullptr,
            const boats::WakeCraftState* kayakState = nullptr);

  /** Update planar reflection texture & matrix shared by the 3D basin water surface. */
  void setReflection(TexturePtr reflMap, const Matrix4& reflVP, bool ready,
                     TexturePtr reflDepth = nullptr, const Matrix4& reflInvVP = Matrix4());

  /**
   * Execute the full 2-pass refraction + 3D displaced water + underwater/meniscus lens render:
   *  1. Copies current opaque framebuffer (color + depth) OR renders opaque pass into `sceneCopy_`
   *     so `waterMesh` has exact live `sceneColor` and `sceneDepth` for Snell refraction!
   *  2. Positions & shades `waterMesh` (above-water optics/refraction/reflections/wakes/foam OR
   *     below-water Snell's Window + TIR + prop-wash underside).
   *  3. Renders `DiveMeniscusPass` fullscreen when camera is underwater or straddling the waterline
   *     (`|eyeY - surfaceY| < 0.42 m`): volumetric caustic god rays, Beer-Lambert underwater haze,
   *     3D bokeh flecks, and 13-tap directional tent split-waterline meniscus lens!
   *
   * Returns `true` if the camera is currently underwater (`submerged`) or crossing the meniscus (`waterline`).
   */
  struct RenderState {
    bool submerged = false;
    bool waterline = false;
    double eyeClearance = 10.0;
  };

  /**
   * Capture opaque scene color + depth from `opaqueSource` (or currently bound target if null)
   * and update all `waterMesh` & `bedMesh` uniforms for the upcoming water draw.
   */
  RenderState prepareWaterPass(Renderer& renderer, Camera& camera, const SierraWaterEnv& env,
                               const RenderTargetPtr& opaqueSource = nullptr,
                               const boats::WakeCraftState* launchState = nullptr,
                               const boats::WakeCraftState* kayakState = nullptr);

  /**
   * Apply underwater scattering, volumetric caustic god rays, 3D drifting flecks, and
   * 13-tap split-waterline meniscus post-processing from `beautySource` into `finalDest` (nullptr = default FB).
   * When above water and clear of the meniscus (`!submerged && !waterline`), copies cleanly with zero alteration.
   */
  void renderDiveAndMeniscus(Renderer& renderer, Camera& camera, const SierraWaterEnv& env,
                             const RenderTargetPtr& beautySource,
                             const RenderTargetPtr& finalDest = nullptr);

  /** Offscreen scene refraction capture target (`RGBA16F` + `GL_DEPTH_COMPONENT24` depthMap). */
  RenderTargetPtr sceneCopyTarget() const { return sceneCopy_; }

  void dispose();

 private:
  void ensureAtlases();
  void buildBasinMeshes();
  void ensureSceneCopy(int w, int h);
  void updateCameraWaterUniforms(Camera& camera, const SierraWaterEnv& env,
                                 const boats::WakeCraftState* launchState,
                                 const boats::WakeCraftState* kayakState,
                                 const RenderState& rs);

  BasinConfig basin_;
  bool basinReady_ = false;
  SierraWaterEnv lastEnv_{};

  TexturePtr surfAtlas_;
  TexturePtr foamAtlas_;
  TexturePtr causticAtlas_;

  RenderTargetPtr sceneCopy_;
  MaterialPtr matBed_;
  MaterialPtr matWater_;
  MaterialPtr matDive_;

  // Shared uniforms for bed, water, and dive/meniscus passes
  UniformPtr uClock_, uWaterY_, uClimate_, uWindForce_, uWindDir_;
  UniformPtr uSunDir_, uSunColor_, uSkyZenith_, uSkyHorizon_;
  UniformPtr uSurfAtlas_, uFoamAtlas_, uCausticAtlas_;
  UniformPtr uWindHeight_, uWindMap_, uFlowArray_, uFlowBounds_;
  UniformPtr uWake1Map_, uWake1State_, uWake1Drift_, uWake1Region_, uWake1Residual_, uWake1Advect_, uWake1Pose_;
  UniformPtr uWake2Map_, uWake2State_, uWake2Region_, uWake2Residual_, uWake2Pose_;
  UniformPtr uFoamMap_, uFoamRegion_;
  UniformPtr uRainMap_, uRainArea_;
  UniformPtr uReflMap_, uReflDepth_, uReflVP_, uReflInvVP_, uReflReady_;
  UniformPtr uSceneColor_, uSceneDepth_, uClipPlanes_, uViewportSize_, uProjMatrix_;
  UniformPtr uFocusCenter_, uBasinParams_;
  UniformPtr uSubmerged_, uWaterline_, uSkyline_;
  // Dive / meniscus post-pass uniforms
  UniformPtr uDiveBeauty_, uDiveDepth_, uDiveInvVP_, uDiveCamPos_, uDivePx_, uDiveClearance_;
  UniformPtr uDiveSunDir_, uDiveSunColor_, uDiveClimate_, uDiveClock_, uDiveWaterY_;
  UniformPtr uDiveWindMap_, uDiveSubmerged_, uDiveWaterline_, uDiveClipPlanes_;
  UniformPtr uDiveExposure_, uDiveToSrgb_;
};

}  // namespace fs::sierra::gpu
