// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (lake-optics.js, sun.js, optics.js, caustics.js, spectrum.js,
// lake-swell.js, swash.js, runup.js, breaking.js, wake.js, wake-bed.js, wake-detail.js,
// spray-bow.js, flow-map.js, hydro.js, vortex-flow.js, vortex-shader.js, snell.js,
// waterline.js, water.js surfaceAtlas)
/**
 * @file sierra_water.h
 * Pure C++20 physical, optical, wave, wake, hydro, vortex and procedural texture math
 * ported faithfully from Sierra Water for DriveSim 3.0.0.
 *
 * Zero OpenGL dependencies: all functions are header-declared and CPU-testable anywhere,
 * shared by renderer shaders, game/wading physics, and unit tests. The only engine type
 * used is `fs::TexturePtr` in `makeDataTextureRGBA8()` (pure CPU texture metadata).
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <vector>

#include "engine/engine.h"

namespace fs::sierra {

// ---------------------------------------------------------------------------
// Core Constants & Math Utilities
// ---------------------------------------------------------------------------

inline constexpr double kPi = 3.1415926535897932384626433832795;
inline constexpr double kTau = 6.283185307179586476925286766559;
inline constexpr double kGravity = 9.81;
inline constexpr double kSurfTensionTerm = 0.000074;  // sigma/rho (m^3/s^2)
inline constexpr double kWaterIor = 1.333;
inline constexpr double kWaterDrop = 0.15;

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct RGB {
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;
};

double clampd(double x, double lo, double hi);
double saturate(double x);
double smooth(double a, double b, double x);
double smoothstep(double e0, double e1, double x);
double jsSign(double x);
double ease(double x);

inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline Vec2 operator*(double s, Vec2 a) { return {a.x * s, a.y * s}; }
inline double dot2(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double length2(Vec2 a) { return std::hypot(a.x, a.y); }

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(double s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross3(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length3(Vec3 a) { return std::sqrt(dot3(a, a)); }
inline Vec3 normalize3(Vec3 a) {
  const double len = length3(a);
  return len > 1e-12 ? Vec3{a.x / len, a.y / len, a.z / len} : Vec3{0.0, 0.0, 0.0};
}

inline RGB operator+(RGB a, RGB b) { return {a.r + b.r, a.g + b.g, a.b + b.b}; }
inline RGB operator-(RGB a, RGB b) { return {a.r - b.r, a.g - b.g, a.b - b.b}; }
inline RGB operator*(RGB a, double s) { return {a.r * s, a.g * s, a.b * s}; }
inline RGB operator*(double s, RGB a) { return {a.r * s, a.g * s, a.b * s}; }
inline RGB operator*(RGB a, RGB b) { return {a.r * b.r, a.g * b.g, a.b * b.b}; }
inline RGB mixRGB(RGB a, RGB b, double t) {
  return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t};
}

// ---------------------------------------------------------------------------
// 1. Lake Optics (lake-optics.js, sun.js, optics.js, caustics.js)
// ---------------------------------------------------------------------------

inline constexpr std::array<double, 3> kAbsorption = {0.298, 0.058, 0.044};
inline constexpr double kBeamLoss = 0.22;
inline constexpr double kDiffuseLoss = 0.03;
inline constexpr std::array<double, 4> kReturnFit = {0.47459, 5.8254, 2.6168, 29.6214};
inline constexpr double kDiffuseSkyTransmission = 0.93359;
inline constexpr double kDiffuseMeanPath = 1.193;
inline constexpr double kMinClarity = 0.4;
inline constexpr double kMaxClarity = 1.6;

/** Clamp optical clarity scalar (climate.z) to Sierra Water's [0.4, 1.6] range. */
double clampClarity(double clarity);

/** Lake water spectral absorption coefficients (m^-1), linear RGB. */
constexpr std::array<double, 3> absorption() { return kAbsorption; }
/** Lake water extinction = absorption + beamLoss (m^-1). */
std::array<double, 3> lakeExtinction();

struct RefractedSun {
  double x = 0.0;
  double y = 1.0;
  double z = 0.0;
  double w = 1.0;  // cos_air / cos_water (horizontal flux-area ratio)
};

/**
 * Immersed collimated solar ray (`refractedSun` in lake-optics.js):
 *   n = 1.333, y = sqrt(1 - (1 - L.y^2)/n^2)
 *   out = (L.x/n, y, L.z/n, L.y/y)
 */
RefractedSun refractedSun(Vec3 light);

struct AirWaterSun {
  double invTransmit = 1.0;  // 1 / cos_theta_water
  double fresnel = 0.0;      // unpolarized Fresnel reflectance
  double morning = 0.0;      // morning veil gate
  double clearSky = 1.0;     // 1 - storm
};

/**
 * Direct solar flux across flat air-water interface (`airWaterSun` in sun.js):
 *   v = clamp(sunY, 0, 1), n = 1.333, t = sqrt(1 - (1 - v^2)/n^2)
 *   s = (v - n*t)/(v + n*t), p = (t - n*v)/(t + n*v)
 *   F = 0.5*(s^2 + p^2)
 *   morning = (1 - smooth(0.27, 0.45, v)) * (1 - 0.82*warm) * (1 - storm) * clamp(haze, 0, 1)
 */
AirWaterSun airWaterSun(double sunY, double warm = 0.0, double storm = 0.0, double haze = 1.0);

/**
 * Diffuse upwelling bed-return fraction through the water column (`returnFit`):
 *   returned = r / (1 + tau * (a + tau * (b + c*tau)))
 */
double bedReturn(double tau);

/**
 * Diffuse bed return through water-air interface (`bedReturnGLSL` in lake-optics.js):
 *   tau = (-height * turbidity) * (absorption + diffuseLoss)
 *   poly = 1 + tau*(a + tau*(b + c*tau))
 *   color *= poly / (poly - r * lakeWeight * min(color, 0.81))
 */
RGB bedReturnColor(RGB color, double height, double bedTurbidity, double lakeWeight = 1.0);

/**
 * Lake optical depth (`lakeOpticalDepth` in lake-optics.js):
 *   tau = absorption * (path + incoming) + beamLoss * path + diffuseLoss * drop
 */
std::array<double, 3> lakeOpticalDepth(double path, double incoming, double drop);

/** Spectral transmittance exp(-lakeOpticalDepth / clampClarity(clarity)). */
std::array<double, 3> lakeTransmission(double path, double incoming, double drop, double clarity = 1.0);

/**
 * Exact dielectric air-water film Fresnel (`filmFresnel` in optics.js), IOR 1.333:
 *   v = saturate(dot(V,N)), t = sqrt(0.43722 + 0.56278*v^2)
 *   rs = (v - 1.333*t)/(v + 1.333*t), rp = (t - 1.333*v)/(t + 1.333*v)
 *   f = 0.5*(rs^2 + rp^2) * (0.43 + 0.57 * smoothstep(0.0, 0.13, path))
 */
double filmFresnel(double vDotN, double path);

struct SnellResult {
  bool totalInternal = false;
  Vec3 dir{0.0, -1.0, 0.0};
  double cosI = 1.0;
  double cosT = 1.0;
};

/** Vector Snell refraction with critical-angle / total-internal-reflection detection. */
SnellResult snellRefract(Vec3 incident, Vec3 normal, double eta = 1.0 / kWaterIor);

/** Snell critical angle (radians) for water->air: asin(1/1.333). */
double snellCriticalAngle(double n = kWaterIor);

struct DirectSunGGXInput {
  Vec3 V{0.0, 1.0, 0.0};
  Vec3 N{0.0, 1.0, 0.0};
  Vec3 sunDir{0.0, 1.0, 0.0};
  Vec2 longSlope{0.0, 0.0};
  double rough = 0.0;
  double windForce = 1.0;
  double lake = 0.0;
  double sunRange = 80.0;
  double arcFresnel = 0.05;
  double vis = 1.0;
  double warm = 0.0;
  double normalVariance = 0.0;
};

struct DirectSunGGXResult {
  double disk = 0.0;         // GGX solar disk + shoulder reflection
  double haze = 0.0;         // low-sun horizon arc / atmospheric halo
  double fresnel = 0.0;
  double reflection = 0.0;   // raw anisotropic GGX reflection term
  double shoulder = 0.0;     // broad nh^320 specular shoulder
  double spread = 0.0;       // low-sun arc envelope
  RGB warmth{1.0, 1.0, 1.0};
  RGB combined{0.0, 0.0, 0.0};
};

/**
 * Anisotropic GGX direct sun reflection + low-sun solar arc (`directSun` in optics.js).
 * Area-preserving anisotropic GGX with ratio = 1 + 0.208*lake*min(1,windForce)*(1-rough),
 * a = 0.009 + 0.014*rough + 0.028*smoothstep(8, 50, sunRange).
 */
DirectSunGGXResult directSunGGX(const DirectSunGGXInput& in);

/** `focusProjection(n, r) = n + r * dot(n, r)` from caustics.js. */
Vec2 causticFocusProjection(Vec2 n, Vec2 r);

struct CausticBedFocusInput {
  Vec2 m{0.0, 0.0};     // long-band surface slope
  Vec2 n0{0.0, 0.0};    // short-band surface slope
  Vec2 diffX{0.0, 0.0}; // centred slope difference along x
  Vec2 diffZ{0.0, 0.0}; // centred slope difference along z
  double h = 0.5;       // water depth (m)
  double force = 1.0;   // wind force
  Vec3 L{0.0, 0.8, -0.6};
  double lod = 0.0;
  double cosine = 1.0;
  double direct = 1.0;
};

struct CausticBedFocusResult {
  double factor = 1.0;
  double visible = 0.0;
  double flux = 1.0;
  double fold = 0.0;
  double diffuse = 0.0;
  double trace = 0.0;
  double jacobian = 1.0;
  Vec2 entry{0.0, 0.0};
};

/** Exact receiver-space underwater caustic focusing (`bedFocus` in caustics.js). */
CausticBedFocusResult causticBedFocus(const CausticBedFocusInput& in);

// ---------------------------------------------------------------------------
// 2. Multi-Scale Wave Spectrum, Lake Swell, Capillary & Breaking
//    (spectrum.js, lake-swell.js, capillary.js, breaking.js)
// ---------------------------------------------------------------------------

struct WaveBand {
  double length;   // world wavelength (m)
  double peak;     // spectral peak wavelength (m)
  double heading;  // radians
  double spread;
  double rms;      // RMS surface slope
};

inline constexpr std::array<WaveBand, 2> kWaveBands = {{
    {26.4, 4.6, 0.48, 3.9, 0.081},
    {5.82, 0.96, 0.26, 2.25, 0.051},
}};
inline constexpr double kWaveCutoff = 0.45;

/** Dual-band gravity-capillary dispersion: omega(k) = sqrt(9.81*k + 7.4e-5*k^3). */
double dispersion(double k);

/** Centered FFT spatial frequency index (i < n/2 ? i : i - n). */
int spatialFrequency(int i, int n);

/** Grainger et al. (2023) wrapped twin-lobe directional wind spread. */
double windSpread(double ca, double k, int band);

/** Wind capillary energy scaling from optics.js surfaceWind. */
double capillaryEnergy(double heightAboveWater, double facing, double gust, double reach, double windForce,
                       double nearWater = 0.0, double exposure = 1.0);

struct LakeMode {
  double x, z, a, f, r, omega;
};

/** Four incommensurate gravity modes across the main fetch (lake-swell.js). */
const std::array<LakeMode, 4>& lakeModes();

struct LakeSwellPhases {
  double phase[4] = {0, 0, 0, 0};
  double weight[2] = {1.0, 0.0};
};

/** Compute blended forward/backward phases & weights from lake-swell.js. */
LakeSwellPhases lakeSwellPhases(double time, double back);

/** Lake swell height at world (x, z) for station coordinate (activates for station > 160). */
double lakeSwellHeightAt(double x, double z, double station, double time, double back,
                         const double* shift = nullptr);

struct LakeSwellSample {
  double height = 0.0;
  double dx = 0.0;
  double dz = 0.0;
};

/** Lake swell height and analytical slopes at (x, z). */
LakeSwellSample lakeSwellPacket(double x, double z, double station, double time, double back,
                                const double* shift = nullptr);

/** Crest spilling threshold (`spilling` in breaking.js). */
double spilling(double downslope, double rate, double gust);

struct WaveProbeResult {
  double height = 0.0;
  double dx = 0.0;  // d(height)/dx
  double dz = 0.0;  // d(height)/dz
};

/**
 * CPU surface height & slope probe matching the GPU dual-band spectrum + lake swell +
 * surface atlas + shoal dispersion. Drives vehicle buoyancy and buoy probes.
 */
WaveProbeResult surfaceHeightAndSlope(double x, double z, double t, double wind, double depth,
                                      double shoreGainVal = 1.0);

/** Finite-depth fixed-frequency wavenumber & shoaling gain solver (`fixedFrequency` in shoal.js). */
struct FixedFrequencyResult {
  double k = 0.0;
  double gain = 1.0;
};

FixedFrequencyResult fixedFrequency(double h, double reference = kTau / 4.6);

// ---------------------------------------------------------------------------
// 3. Shore Attenuation, Swash & Waterline (swash.js, runup.js, waterline.js)
// ---------------------------------------------------------------------------

/** Shore wave attenuation gain `shoreGain(offset, half, z)` from swash.js. */
double shoreGain(double offset, double half, double z);

/** Redistributed lateral column coordinate `waterColumn(i, n, w, z)` from swash.js. */
double waterColumn(int i, int n, double w, double z);

/** Bank slope pitch `bankPitch(z, side)` from runup.js. */
double bankPitch(double z, double side);

struct SwashResult {
  double height = 0.0;
  double dx = 0.0;
  double dz = 0.0;
};

/**
 * Rhythmic shore swash run-up & draw-down (`swashHeight` in runup.js):
 * `shoreDist` is the perpendicular distance from the mean waterline to the sample.
 */
SwashResult swashState(double t, double shoreDist, double waveEnergy, double z = 180.0, double side = 1.0);

/** Waterline contact darkening (`contactShade` in water.js). */
double contactShade(double basePath, double rimDepth);

/** Meniscus tent-filter helpers (`meniscus` in waterline.js, 10.28-weight kernel). */
struct MeniscusResult {
  double wetCoverage = 0.0;
  double transition = 0.0;
  double dark = 0.0;
  double silver = 0.0;
  double blend = 0.0;
};

MeniscusResult meniscusState(const std::array<double, 13>& tapAlpha);
RGB applyMeniscus(RGB base, RGB film, RGB sky, const MeniscusResult& m);

/** Spherical camera port radius & speed cap from waterline.js. */
inline constexpr double kPortRadius = 0.204;
inline constexpr double kPortSpeed = 2.14;
double throughPort(double previous, double target, double towards, double dt, double radius = kPortRadius);
double glideThroughPort(double previous, double target, double orientation, double dt, bool autoMode);

/** Cellular froth intensity from surface atlas alpha & slope fields (water.js). */
double cellularFrothIntensity(double atlasAlpha, double capB, double gainFine, double slopeProjection);

// ---------------------------------------------------------------------------
// 4. Dynamic Vehicle / Hull Kelvin Wake, Bow Wave & Spray
//    (wake.js, wake-bed.js, wake-detail.js, spray-bow.js)
// ---------------------------------------------------------------------------

inline constexpr int kWakeBedSize = 64;
inline constexpr int kWakeBedWetThreshold = 34;
inline constexpr double kWakeLead = 1.52;
inline constexpr double kWakeStep = 1.0 / 60.0;

struct WakeConfig {
  bool low = false;
  bool motor = false;
  int gridSize = 384;
  double extent = 38.4;
  double cell = 0.1;
  double step = kWakeStep;
  double cInf = 2.49;
  double k = 1.5818;
  double dispersionNorm = 1.0;
  double courant = 0.0;
  double c2 = 0.0;
};

/**
 * Construct validated wake grid configuration (wake.js).
 * Throws std::runtime_error if Courant limit (>= 1/sqrt(2)) is exceeded.
 */
WakeConfig makeWakeConfig(bool low, bool motor);

/** Relative wake speed head: speedHead = (speed - current)^2 / 9.81. */
double wakeSpeedHead(double speed, double current = 0.0);

/** Depth-coupled Froude number Fr = speed / sqrt(g * depth). */
double wakeFroudeNumber(double speed, double depth);

/**
 * Depth-coupled Kelvin half-wedge angle (radians):
 *  - subcritical (Fr < 0.85): classic Kelvin arcsin(1/3) ~= 0.3398 rad
 *  - transcritical (0.85 <= Fr <= 1.15): widens smoothly toward pi/2 (maximal wake)
 *  - supercritical (Fr > 1.15): Mach-like narrowing arcsin(1/Fr)
 */
double wakeKelvinHalfAngle(double speed, double depth);

/** Depth-coupled wake wave amplitude / critical boost factor. */
double wakeWaveAmplitude(double speed, double depth, double windForce = 1.0);

/** Bow pressure wave profile `pressure(q) = (r - 1) * exp(-r)` with r = dot(q, q). */
double wakeBowPressure(Vec2 q);

/** Bathymetry encoding: clamp(round(64*h) + 32, 0, 255) (-0.50 .. 3.48 m). */
uint8_t wakeBathymetryEncode(double h);
/** Raw signed depth decode: (byte - 32) / 64. */
double wakeBathymetryDecode(double byteVal);
/** Shader depth decode: max(0, (255*d - 32) / 64). */
double wakeDepthDecodeNormalized(double normalizedByte);

/** Conservative 1-cell Chebyshev wet clearance mask (wake-bed.js wideBed). */
std::vector<uint8_t> wakeClearanceMask(const uint8_t* data, int n = kWakeBedSize);

/**
 * Wake drive boil demand & excess (wake.js / wake-boil.test.js):
 *   demand = 0.11 + 11.03 * drive^0.96
 *   excess = smoothstep(demand - axial, 0.12, 3.12)
 */
double wakeBoilDemand(double drive);
double wakeBoilExcess(double drive, double axialInflow);

/** Antisymmetric transom sweep `boil.y = -0.22 * kick`. */
double wakeBoilSweep(double kick);

/** Fixed 60 Hz wake clock accumulator for frame-rate independent wake ticks. */
class WakeClock {
 public:
  double accumulate(double dt);
  int consumeTicks(double dt);
  void reset() { balance_ = 0.0; }
  double balance() const { return balance_; }

 private:
  double balance_ = 0.0;
};

struct WakeStamp {
  double x = 0.0;
  double z = 0.0;
  double yaw = 0.0;
  double time = 0.0;
  double speed = 0.0;
  double depth = 0.0;
  double throttle = 0.0;
  double foam = 0.0;
  double energy = 0.0;
  double bowPressure = 0.0;
  double sternBoil = 0.0;
};

/** Ring buffer of up to 32 recent wake stamps for GPU uniform packing into WaterLook. */
class WakeEmitter {
 public:
  static constexpr int kMaxStamps = 32;

  void push(const WakeStamp& s);
  void clear();
  int count() const { return count_; }
  constexpr int capacity() const { return kMaxStamps; }
  const WakeStamp* stamps() const { return stamps_.data(); }
  const WakeStamp& newest() const;
  const WakeStamp& oldest() const;

 private:
  std::array<WakeStamp, kMaxStamps> stamps_{};
  int head_ = 0;
  int count_ = 0;
};

/** Primary Airy spray bow (`primaryBow` in spray-bow.js). */
RGB primaryBow(double mu, double scatter, RGB bowFlux, double sprayLight = 1.0);

/** Bow / wheel spray burst emitter parameters. */
struct SprayEmitterParams {
  double dropRate = 0.0;    // droplets / s
  double foamRate = 0.0;    // foam sprites / s
  double launchVy = 0.0;    // upward rooster-tail speed (m/s)
  double lateralVx = 0.0;   // outward lateral spread (m/s)
  double dropletSize = 0.08;
  double foamSize = 0.35;
  double foamLife = 2.2;
};

SprayEmitterParams sprayEmitterParams(double speed, double depth, double throttle, double bowPressure = 0.0);

// ---------------------------------------------------------------------------
// 5. River Hydro & Plunge Vortex (hydro.js, flow-map.js, vortex-flow.js)
// ---------------------------------------------------------------------------

inline constexpr double kEyeX = 23.25;
inline constexpr double kEyeZ = 218.25;
inline constexpr double kCore = 4.35;
inline constexpr double kSpin = 27.4;
inline constexpr double kDraw = 8.3;
inline constexpr double kDrawSpanStart = 1.0;
inline constexpr double kDrawSpanEnd = 12.0;
inline constexpr double kCycleLength = 23.0;

/** Smooth gate `vortexStrength(t)` from vortex-flow.js. */
double vortexStrength(double t);

/** Smooth-gate integral advection clock `vortexClock(t)`. */
double vortexClock(double t);

struct VortexState {
  double strength = 0.0;
  double clock = 0.0;
  double x = kEyeX;
  double z = kEyeZ;
  double radius = 0.47;
  double depth = 0.0;
  double time = 0.0;
};

VortexState vortexState(double t, double drop);

/** Finite-core pressure profile `vortexDraw(r)`. */
double vortexDraw(double r);

/** Surface funnel depression `sinkHeight(x, z, s)` (down to <= 10.4 m core depression). */
double sinkHeight(double x, double z, const VortexState& s);

struct VortexSlope {
  double dx = 0.0;
  double dz = 0.0;
};

/** Analytical central-difference slope of `sinkHeight` for vertex/surface deformation. */
VortexSlope vortexSlope(double x, double z, const VortexState& s, double eps = 0.02);

/** Advection potential `potential(r) = 0.5*r^2 + CORE*log(r)`. */
double potential(double r);

/** Inverse potential radius `parcelRadius(q)` via 4 Newton steps. */
double parcelRadius(double q);

struct VortexVelocity {
  double vx = 0.0;
  double vz = 0.0;
};

/** Inward drawdown + tangential spin velocity field `velocityAt(x, z, s)`. */
VortexVelocity velocityAt(double x, double z, const VortexState& s);

/** Manning cell conductance from hydro.js:
 *  0.0004 + film^(5/3) * crossBias / (1 + 0.42*gravel + 0.68*wake + 0.95*cover),
 *  where film = max(0, depth) * (1 - 0.87*fall).
 */
double hydroConveyance(double depth, double crossBias = 1.0, double gravel = 0.0, double wake = 0.0,
                       double cover = 0.0, double fall = 0.0);

/** Compute normalized cumulative streamfunction psi[0..nx] for one cross-section row. */
void computeConveyanceRow(const double* depth, const double* crossBias, const double* gravel,
                          const double* wake, const double* cover, int nx, double fall,
                          double* psiOut, double* conductanceOut = nullptr);

struct RiverSample {
  double depth = 0.0;
  double discharge = 0.0;
  double vx = 0.0;
  double vz = 0.0;
  double speed = 0.0;
};

/** Sample flow velocity from neighbouring streamfunction faces & local cross-section geometry. */
RiverSample sampleConveyanceVelocity(double psiLeft, double psiRight, double totalQ, double depth,
                                     double fall, double bankSlope, double lateralGrad,
                                     double cellWidth, double dx = 1.0);

/** Bit-exact IEEE-754 truncation half-float writer matching flow-map.js `halfWriter`. */
class HalfWriter {
 public:
  HalfWriter();
  uint16_t encode(float value) const;
  void writeRange(const float* src, uint16_t* dst, size_t start, size_t end) const;

 private:
  std::array<uint16_t, 512> base_{};
  std::array<uint8_t, 512> shift_{};
};

uint16_t halfWriterEncode(float value);

/** Flow map packing helpers (`flowAt`, `loadAt`, `flowSlope` from flow-map.js). */
struct FlowTexel {
  double vx = 0.0;
  double vz = 0.0;
  double wave = 0.0;
  double turbulence = 0.0;
};

FlowTexel flowAt(const FlowTexel& velocity, const FlowTexel& surface, double flowTime);
void packFlowSurface(double baseWave, double impact, double priorTurbulence, double wave,
                     double turbulence, std::array<float, 4>& out);

// ---------------------------------------------------------------------------
// 6. Deterministic Procedural GPU Textures & Engine Helper
// ---------------------------------------------------------------------------

/**
 * Deterministic tileable 256x256 RGBA8 surface atlas (exact port of water.js `surfaceAtlas()`):
 *  - LCG seed 0x719cada
 *  - R,G: centered slopes 0.5 - dH/dx*3.6, 0.5 - dH/dz*3.6
 *  - B: 5-octave domain-warped FBM height intensity
 *  - A: 16x16 Worley cellular foam edge distance (F2 - F1) * 1.64
 */
std::vector<uint8_t> generateSurfaceAtlas(int size = 256);

/**
 * Deterministic tileable 256x256 RGBA8 lacy cellular foam froth atlas:
 *  - R: fine lace (high-freq Worley F2-F1 cellular web)
 *  - G: medium cellular web (mid-freq Worley cells)
 *  - B: broad wind streaks (anisotropic stretched FBM)
 *  - A: breakup mask
 */
std::vector<uint8_t> generateFoamAtlas(int size = 256);

/**
 * Deterministic tileable 256x256 RGBA8 optical-focusing caustic network atlas:
 *  - Voronoi F2-F1 caustic filaments + regularized focal fold modulation.
 */
std::vector<uint8_t> generateCausticAtlas(int size = 256);

/** Wrap raw RGBA8 procedural pixels into a DriveSim DataTexture (Repeat, optional mipmaps). */
TexturePtr makeDataTextureRGBA8(const std::vector<uint8_t>& rgba, int size, bool linear = true);

// ---------------------------------------------------------------------------
// 7. Snell Window Skyline (snell.js) & Hydro Cross-Section Helper (hydro.test.js)
// ---------------------------------------------------------------------------

struct Crown {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float radius = 0.0f;
};

/** 128-bin azimuth skyline profile (256 floats = 1024 bytes) for Snell's window. */
class SnellSkyline {
 public:
  static constexpr int kBins = 128;

  void update(float x, float y, float z, const Crown* crowns, int crownCount,
              const std::function<float(float, float)>& ledgeAt = nullptr);
  void reset();
  const std::array<float, 2 * kBins>& data() const { return data_; }
  int updateCount() const { return updateCount_; }

 private:
  std::array<float, 2 * kBins> data_{};
  float px_ = 1e30f;
  float py_ = 0.0f;
  float pz_ = 0.0f;
  bool initialized_ = false;
  int updateCount_ = 0;
};

}  // namespace fs::sierra
