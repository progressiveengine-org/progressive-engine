// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (paddler.js, launch.js, instruments.js, kayak.js, chine.js, propeller-air.js)
#include "water/sierra_boats.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "engine/curves.h"
#include "water/sierra_water.h"

namespace fs::sierra::boats {

namespace {

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kTau = 6.283185307179586476925286766559;
constexpr double kRad = kPi / 180.0;

inline double clampv(double x, double lo, double hi) { return std::clamp(x, lo, hi); }
inline double smoothv(double a, double b, double x) {
  const double t = clampv((x - a) / (b - a), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}
inline double dampv(double a, double b, double lambda, double dt) {
  if (dt <= 0.0) return a;
  return a + (b - a) * (1.0 - std::exp(-lambda * dt));
}
inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double sgnv(double x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }
inline double curvePow(double x, double e) { return sgnv(x) * std::pow(std::abs(x), e); }

/** Deterministic PRNG matching `rand(seed)` in Sierra Water `world.js`. */
struct MulberryRng {
  uint32_t s = 1u;
  explicit MulberryRng(uint32_t seed) : s(seed ? seed : 1u) {}
  double next() {
    s += 0x6d2b79f5u;
    uint32_t t = s;
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return static_cast<double>(t ^ (t >> 14)) / 4294967296.0;
  }
};

/** Build a Quaternion from right-handed orthonormal columns (xAxis, yAxis, zAxis). */
Quaternion quatFromBasis(const Vector3& xAxis, const Vector3& yAxis, const Vector3& zAxis) {
  Matrix4 m;
  m.set(xAxis.x, yAxis.x, zAxis.x, 0.0,
        xAxis.y, yAxis.y, zAxis.y, 0.0,
        xAxis.z, yAxis.z, zAxis.z, 0.0,
        0.0, 0.0, 0.0, 1.0);
  Quaternion q;
  q.setFromRotationMatrix(m);
  return q;
}

/** Shortest-arc Quaternion rotating unit vector `from` to unit vector `to`. */
Quaternion quatFromUnitVectors(const Vector3& from, const Vector3& to) {
  double r = from.dot(to) + 1.0;
  Quaternion q;
  if (r < 1e-6) {
    r = 0.0;
    if (std::abs(from.x) > std::abs(from.z)) q.set(-from.y, from.x, 0.0, r);
    else q.set(0.0, -from.z, from.y, r);
  } else {
    q.set(from.y * to.z - from.z * to.y,
          from.z * to.x - from.x * to.z,
          from.x * to.y - from.y * to.x,
          r);
  }
  q.normalize();
  return q;
}

// ---------------------------------------------------------------------------
// SurfaceBuilder (exact C++ port of `Surface` in paddler.js:112-187)
// ---------------------------------------------------------------------------

struct SurfaceVertex {
  double x = 0.0, y = 0.0, z = 0.0;
  uint32_t paint = 0xffffff;
  double rough = 0.5;
  double shade = 1.0;
};

struct RingRow {
  double y = 0.0, rx = 0.0, rz = 0.0, z = 0.0, shade = 1.0, x = 0.0;
};

class SurfaceBuilder {
 public:
  std::vector<float> pos;
  std::vector<float> col;
  std::vector<float> rough;
  std::vector<uint32_t> index;

  void vertex(double x, double y, double z, uint32_t paint, double r, double shade = 1.0) {
    pos.push_back(static_cast<float>(x));
    pos.push_back(static_cast<float>(y));
    pos.push_back(static_cast<float>(z));
    Color c;
    c.setHex(paint);
    col.push_back(static_cast<float>(c.r * shade));
    col.push_back(static_cast<float>(c.g * shade));
    col.push_back(static_cast<float>(c.b * shade));
    rough.push_back(static_cast<float>(r));
  }

  template <class Fn>
  void grid(int sides, int steps, Fn&& point, bool closed = true, bool reverse = false) {
    const uint32_t offset = static_cast<uint32_t>(pos.size() / 3);
    const int cols = closed ? sides : sides + 1;
    for (int j = 0; j <= steps; j++) {
      for (int i = 0; i < cols; i++) {
        const SurfaceVertex sv = point(static_cast<double>(i) / sides, static_cast<double>(j) / steps, j);
        vertex(sv.x, sv.y, sv.z, sv.paint, sv.rough, sv.shade);
        if (i == sides || j == steps) continue;
        const uint32_t a = offset + static_cast<uint32_t>(j * cols + i);
        const uint32_t b = offset + static_cast<uint32_t>(j * cols + ((i + 1) % cols));
        if (reverse) {
          index.push_back(a); index.push_back(a + static_cast<uint32_t>(cols)); index.push_back(b);
          index.push_back(b); index.push_back(a + static_cast<uint32_t>(cols)); index.push_back(b + static_cast<uint32_t>(cols));
        } else {
          index.push_back(a); index.push_back(b); index.push_back(a + static_cast<uint32_t>(cols));
          index.push_back(b); index.push_back(b + static_cast<uint32_t>(cols)); index.push_back(a + static_cast<uint32_t>(cols));
        }
      }
    }
  }

  void rings(uint32_t paint, const std::vector<RingRow>& profile, double r = 0.63,
             double round = 1.0, int sides = 24,
             const std::function<double(double, double, int)>& fold = nullptr) {
    if (profile.size() < 2) return;
    grid(sides, static_cast<int>(profile.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const RingRow& row = profile[static_cast<size_t>(j)];
      const double a = u * kTau;
      const double dr = fold ? fold(a, t, j) : 0.0;
      return {row.x + (row.rx + dr) * curvePow(std::sin(a), round), row.y,
              row.z + (row.rz + dr) * curvePow(std::cos(a), round),
              paint, r, row.shade * clampv(1.0 + dr * 14.0, 0.68, 1.13)};
    });
  }

  void oval(uint32_t paint, double x, double y, double z, double rx, double ry, double rz,
            double r = 0.63, int segments = 12) {
    const int steps = std::max(2, static_cast<int>(std::ceil(segments * 0.54)));
    grid(segments, steps, [&](double u, double t, int) -> SurfaceVertex {
      const double a = kTau * u;
      const double b = (t - 0.5) * kPi;
      const double cr = std::cos(b);
      return {x + rx * std::sin(a) * cr, y + ry * std::sin(b), z + rz * std::cos(a) * cr,
              paint, r, 0.68 + 0.32 * t};
    });
  }

  void pad(uint32_t paint, double x, double y, double z, double w, double h, double d,
           double r = 0.63, double angle = 0.0) {
    const double end = std::min(0.012, h * 0.21);
    const size_t first = pos.size();
    rings(paint, {
        {y - h * 0.5, 0.0001, 0.0001, z, 0.55, x},
        {y - h * 0.5, 0.43 * w, 0.44 * d, z, 0.8, x},
        {y - h * 0.5 + end, w * 0.5, d * 0.5, z, 0.89, x},
        {y + h * 0.5 - end, w * 0.5, d * 0.5, z, 1.0, x},
        {y + h * 0.5, 0.45 * w, 0.44 * d, z, 1.0, x},
        {y + h * 0.5, 0.0001, 0.0001, z, 1.0, x},
    }, r, 0.38, 12);
    if (std::abs(angle) > 1e-9) {
      const double ca = std::cos(angle), sa = std::sin(angle);
      for (size_t i = first; i + 2 < pos.size(); i += 3) {
        const double px = pos[i] - x;
        const double py = pos[i + 1] - y;
        pos[i] = static_cast<float>(x + px * ca - py * sa);
        pos[i + 1] = static_cast<float>(y + py * ca + px * sa);
      }
    }
  }

  void tube(uint32_t paint, double radius, const std::vector<Vector3>& knots, double r = 0.55,
            bool closed = false, int steps = -1) {
    if (knots.size() < 2) return;
    if (steps <= 0) steps = static_cast<int>(knots.size()) * 2;
    steps = std::max(1, steps);
    std::vector<Vector3> pts;
    FrenetFrames frames;
    if (knots.size() == 2) {
      LineCurve3 line(knots[0], knots[1]);
      pts = line.getSpacedPoints(steps);
      frames = line.computeFrenetFrames(steps, false);
    } else {
      CatmullRomCurve3 curve(knots, closed, CatmullRomCurve3::Centripetal);
      curve.arcLengthDivisions = std::max(12, steps * 3);
      pts = curve.getSpacedPoints(steps);
      frames = curve.computeFrenetFrames(steps, closed);
    }
    grid(6, steps, [&](double u, double, int j) -> SurfaceVertex {
      const Vector3& n = frames.normals[static_cast<size_t>(j)];
      const Vector3& b = frames.binormals[static_cast<size_t>(j)];
      const Vector3& p = pts[static_cast<size_t>(j)];
      const double a = u * kTau;
      const double ca = std::cos(a), sa = std::sin(a);
      return {p.x + radius * (n.x * ca + b.x * sa),
              p.y + radius * (n.y * ca + b.y * sa),
              p.z + radius * (n.z * ca + b.z * sa),
              paint, r, 1.0};
    });
  }

  std::shared_ptr<Mesh> buildMesh(const std::shared_ptr<Object3D>& parent, const MaterialPtr& mat,
                                  const std::string& name, bool negFinish = false) {
    auto geo = make<BufferGeometry>();
    geo->setAttribute("position", attr(pos, 3));
    geo->setAttribute("color", attr(col, 3));
    std::vector<float> fin = rough;
    if (negFinish) {
      for (float& v : fin) v = -v;
    }
    geo->setAttribute("aFinish", attr(std::move(fin), 1));
    geo->setIndex(index);
    geo->computeVertexNormals();
    geo->computeBoundingSphere();
    auto m = make<Mesh>(geo, mat);
    m->name = name;
    m->castShadow = true;
    m->receiveShadow = true;
    if (parent) parent->add(m);
    return m;
  }
};

// ---------------------------------------------------------------------------
// Palette Constants (exact hex values from paddler.js & launch.js)
// ---------------------------------------------------------------------------

constexpr uint32_t kRubber = 0x181e22;
constexpr uint32_t kBlack = 0x0e1318;
constexpr uint32_t kWebbing = 0x2d3436;
constexpr uint32_t kLight = 0xd9e4da;
constexpr uint32_t kCoat = 0x186e87;
constexpr uint32_t kSleeve = 0x195675;
constexpr uint32_t kSeam = 0x123748;
constexpr uint32_t kDark = 0x183040;
constexpr uint32_t kRed = 0xd34226;
constexpr uint32_t kTrim = 0x92231c;
constexpr uint32_t kGold = 0xf4ae31;

constexpr uint32_t kMahogany = 0x9f5033;
constexpr uint32_t kCedar = 0xbd7141;
constexpr uint32_t kWalnut = 0x743d27;
constexpr uint32_t kIvory = 0xf6ebc2;
constexpr uint32_t kNavy = 0x10283a;
constexpr uint32_t kHide = 0xdab48c;
constexpr uint32_t kLaunchDark = 0x141c23;
constexpr uint32_t kSilver = 0xd9e0e1;

constexpr double kHullFinish = 2.33;
constexpr double kTransomFinish = 3.32;
constexpr double kChromeFinish = 4.32;

constexpr double kDriverX = -0.274;
constexpr double kHipY = 0.267;
constexpr double kHipZ = -0.36;
constexpr double kShoulderY = 0.448;
constexpr double kHeadY = 0.627;
constexpr double kWheelY = 0.467;
constexpr double kWheelZ = 0.157;
constexpr double kHoopRadius = 0.147;
constexpr double kGripAngle = 0.643;
constexpr double kCockpitBack = -0.792;
constexpr double kCockpitFront = 0.618;

// Kayak dimensions (paddler.js)
constexpr double kPaddleHalf = 1.045;
constexpr double kPaddleGrip = 0.37;
constexpr double kKayakUpperArm = 0.307;
constexpr double kKayakForeArm = 0.336;

// Launch hull station curves (launch.js:389-398)
inline double launchBeam(double z) {
  return z < 0.0 ? 0.76 - 0.096 * std::pow(z / 2.05, 2.0)
                 : 0.76 * std::pow(std::max(0.00001, 1.0 - std::pow(z / 2.05, 2.1)), 0.79);
}
inline double launchRail(double z) { return 0.30 + 0.017 * z + 0.021 * z * z; }
inline double launchStern(double x) { return -2.05 + 0.069 * std::pow(x / 0.668, 2.0); }
inline double launchDeck(double x, double z) {
  const double b = launchBeam(z);
  return launchRail(z) + 0.046 * (1.0 - std::pow(x / std::max(0.01, b), 2.0));
}
inline double launchOpening(double z) {
  const double reach = std::min(z - kCockpitBack, kCockpitFront - z);
  const double d = std::max(0.0, 1.0 - reach / 0.124);
  return 0.467 + 0.124 * std::sqrt(std::max(0.0, 1.0 - d * d));
}

// ---------------------------------------------------------------------------
// Custom PBR/Finish Shaders (ported 1:1 from paddler.js & launch.js)
// ---------------------------------------------------------------------------

/** Shared GGX direct lighting override for Phong materials (matches skinmat.cpp). */
const char* const kBoatGgxPars = R"GLSL(
float fsBoatRough = 0.5;
float fsBoatMetal = 0.0;
vec3 fsBoatF0 = vec3(0.04);

void RE_Direct_FsBoat(const in IncidentLight directLight, const in vec3 geometryPosition,
                      const in vec3 geometryNormal, const in vec3 geometryViewDir,
                      const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material,
                      inout ReflectedLight reflectedLight) {
  float dotNL = saturate(dot(geometryNormal, directLight.direction));
  vec3 irradiance = dotNL * directLight.color;
  reflectedLight.directDiffuse += irradiance * BRDF_Lambert(material.diffuseColor);
  vec3 h = normalize(directLight.direction + geometryViewDir);
  float dotNH = saturate(dot(geometryNormal, h));
  float dotNV = saturate(dot(geometryNormal, geometryViewDir)) + 1e-4;
  float dotVH = saturate(dot(geometryViewDir, h));
  float a = max(fsBoatRough * fsBoatRough, 0.0025);
  float a2 = a * a;
  float dDen = dotNH * dotNH * (a2 - 1.0) + 1.0;
  float D = a2 / (PI * dDen * dDen);
  float k = a * 0.5;
  float vis = 0.25 / ((dotNL * (1.0 - k) + k) * (dotNV * (1.0 - k) + k));
  vec3 F = fsBoatF0 + (vec3(1.0) - fsBoatF0) * pow(1.0 - dotVH, 5.0);
  reflectedLight.directSpecular += irradiance * min(D * vis, 64.0) * F;
}
#undef RE_Direct
#define RE_Direct RE_Direct_FsBoat
)GLSL";

MaterialPtr makePaddlerMaterial(const UniformPtr& sunDir) {
  MaterialPtr mat = phong({.color = 0xffffff, .vertexColors = true,
                           .specular = Color(0x444444), .shininess = 64.0,
                           .name = "sierra:paddler_finish"});
  auto patch = std::make_shared<ShaderPatch>();
  patch->key = "sierra-paddler-finish-v1";
  patch->uniforms["uBoatSunDir"] = sunDir ? sunDir : uniform(Vector3(0.33, 0.48, 0.81).normalize());
  patch->after(ShaderPatch::Vertex, "common", R"GLSL(
attribute float aFinish;
uniform vec3 uBoatSunDir;
varying float vBoatGloss;
varying vec3 vBoatLocalP;
varying vec3 vBoatDeckRay;
)GLSL");
  patch->after(ShaderPatch::Vertex, "begin_vertex", R"GLSL(
vBoatGloss = abs(aFinish);
vBoatLocalP = position;
vBoatDeckRay = aFinish < 0.0 ? inverseTransformDirection(uBoatSunDir, modelMatrix) : vec3(0.0);
)GLSL");
  patch->after(ShaderPatch::Fragment, "lights_phong_pars_fragment",
               std::string(R"GLSL(
varying float vBoatGloss;
varying vec3 vBoatLocalP;
varying vec3 vBoatDeckRay;
float vBoatGlisten = 0.0;
)GLSL") + kBoatGgxPars);
  patch->after(ShaderPatch::Fragment, "lights_phong_fragment", R"GLSL(
{
  float kind = floor(vBoatGloss);
  float px = length(fwidth(vBoatLocalP));
  float close = 1.0 - smoothstep(1.18, 1.84, length(vViewPosition));
  float resolved = close * (1.0 - smoothstep(0.0011, 0.0036, px));
  vec3 p = fract(floor(vBoatLocalP * 215.0) * 0.1031);
  p += dot(p, p.yzx + 33.33);
  float grain = fract((p.x + p.y) * p.z) - 0.5;
  float fine = (1.0 - smoothstep(0.003, 0.016, px)) * (1.0 - 0.71 * close);
  fsBoatRough = clamp(fract(vBoatGloss) + grain * 0.16 * fine, 0.19, 0.99);
  diffuseColor.rgb *= 1.0 + fine * grain * 0.17;
  vBoatGlisten = 0.0;
  if (close > 0.0 && kind > 0.0) {
    if (kind == 1.0) {
      float a = atan(vBoatLocalP.x, vBoatLocalP.z) * 32.0;
      float r = 2000.0 * vBoatLocalP.y;
      float tow = mix(cos(a + r), cos(a - r), 0.5 + 0.5 * sin(0.5 * a)) * resolved;
      diffuseColor.rgb *= 1.0 + 0.36 * tow;
      fsBoatRough = clamp(fsBoatRough + 0.061 * tow, 0.15, 0.99);
      vBoatGlisten = resolved * (0.006 + 0.006 * tow);
    } else if (kind == 2.0 || kind == 3.0) {
      float slv = step(2.5, kind);
      float path = mix(abs(vBoatLocalP.y) - 0.37, vBoatLocalP.y, slv);
      float course = mix(vBoatLocalP.x + 0.029,
                         vBoatLocalP.z - 0.011 + 0.011 * smoothstep(0.094, 0.194, vBoatLocalP.y), slv);
      float thread = 1.0 - smoothstep(0.00012, 0.00092, abs(abs(course) - 0.0022));
      float stitch = thread * smoothstep(-0.37, 0.2, cos(path * 1510.0));
      float tape = 1.0 - smoothstep(0.003, 0.005, abs(course));
      float weft = cos(path * 1160.0);
      float warp = cos(atan(vBoatLocalP.x, vBoatLocalP.z) * 68.0);
      float yarn = smoothstep(0.69, 0.98, max(weft, warp));
      diffuseColor.rgb *= 1.0 + resolved * (0.149 * yarn - 0.44 * tape);
      diffuseColor.rgb += vec3(0.094, 0.133, 0.138) * resolved * stitch;
    } else if (kind == 4.0) {
      vec2 uv = vec2(vBoatLocalP.x, dot(vBoatDeckRay, vBoatDeckRay) > 0.01 ? vBoatLocalP.z : vBoatLocalP.y) * 58.0;
      vec3 seed = fract(floor(uv).xyx * vec3(0.1031, 0.1137, 0.0973));
      seed += dot(seed, seed.yzx + 31.32);
      vec3 rnd = fract((seed.xxy + seed.yzz) * seed.zyx);
      vec2 d = fract(uv) - 0.5 - 0.54 * (rnd.xy - 0.5);
      float radius = 0.075 + 0.132 * rnd.z * rnd.z;
      float r2 = dot(d, d) / (radius * radius);
      float sz = close * (1.0 - smoothstep(0.0016, 0.0078, px));
      float bead = sz * smoothstep(0.21, 0.57, rnd.z) * (1.0 - smoothstep(0.31, 1.15, r2));
      vec2 lightSpot = d / radius - vec2(0.26, 0.24);
      vBoatGlisten = bead * (0.013 + 0.198 * (1.0 - smoothstep(0.044, 0.36, dot(lightSpot, lightSpot))));
      diffuseColor.rgb *= 1.0 - 0.34 * bead;
      fsBoatRough = mix(fsBoatRough, 0.184, bead);
    }
  }
  fsBoatMetal = 0.0;
  fsBoatF0 = vec3(0.04);
  material.diffuseColor = diffuseColor.rgb;
  material.specularColor = fsBoatF0;
  material.specularStrength = 1.0;
}
)GLSL");
  patch->after(ShaderPatch::Fragment, "lights_fragment_end", R"GLSL(
if (dot(vBoatDeckRay, vBoatDeckRay) > 0.01) {
  vec3 scaleInv = vec3(4.25, 2.7, 5.6);
  vec3 rel = (vBoatLocalP - vec3(0.0, 0.49, -0.116)) * scaleInv;
  vec3 ray = normalize(vBoatDeckRay * scaleInv);
  float d = length(rel + ray * max(0.0, -dot(rel, ray)));
  float lit = mix(0.09, 1.0, smoothstep(0.8, 1.17, d));
  reflectedLight.directDiffuse *= lit;
  reflectedLight.directSpecular *= lit;
}
)GLSL");
  patch->before(ShaderPatch::Fragment, "opaque_fragment", R"GLSL(
{
  vec3 nV = normalize(vViewPosition);
  vec3 wr = inverseTransformDirection(reflect(-nV, normal), viewMatrix);
  float grazing = pow(1.0 - max(dot(normal, nV), 0.0), 4.0);
  vec3 fill = mix(vec3(0.024, 0.073, 0.069), vec3(0.46, 0.61, 0.79), smoothstep(0.01, 0.53, wr.y));
  outgoingLight += fill * (0.044 + grazing * 0.6) * pow(1.0 - fsBoatRough, 1.35);
  outgoingLight += diffuseColor.rgb * vec3(0.045, 0.073, 0.077);
  outgoingLight += vec3(0.79, 0.91, 1.0) * vBoatGlisten;
}
)GLSL");
  mat->patch = patch;
  return mat;
}

const char* const kLakeRadianceGlsl = R"GLSL(
uniform sampler2D uLaunchReflMap;
uniform mat4 uLaunchReflVP;
uniform float uLaunchReflReady;

vec3 fsLaunchLakeRadiance(vec3 ray, float spread) {
  vec3 reflected = vec3(0.0);
  float seen = 0.0;
  if (uLaunchReflReady > 0.5) {
    vec4 clip = uLaunchReflVP * vec4(ray, 0.0);
    if (clip.w > 0.2) {
      vec2 uv = clip.xy / clip.w;
      vec2 edge = abs(uv - 0.5);
      seen = (1.0 - smoothstep(0.37, 0.498, max(edge.x, edge.y))) *
             smoothstep(0.2, 0.45, clip.w) * smoothstep(-0.015, 0.037, ray.y);
      if (seen > 0.001) {
        float w = 0.69 * float(textureSize(uLaunchReflMap, 0).y) * spread / clip.w;
        reflected = textureLod(uLaunchReflMap, clamp(uv, vec2(0.002), vec2(0.998)), log2(max(1.0, w))).rgb;
        if (seen >= 0.999) return reflected;
      }
    }
  }
  vec3 sky = vec3(0.26, 0.44, 0.72);
  vec3 haze = vec3(0.62, 0.74, 0.86);
  #if NUM_HEMI_LIGHTS > 0
    sky = hemisphereLights[0].skyColor;
    haze = sky;
  #endif
  #ifdef USE_FOG
    haze = fogColor;
  #endif
  float ridge = 0.135 + 0.053 * sin(8.0 * ray.x - 7.0 * ray.z) + 0.017 * sin(31.0 * ray.z + 11.0 * ray.x);
  float penumbra = 0.052 + 2.9 * spread;
  float openSky = smoothstep(ridge - penumbra, ridge + penumbra, ray.y);
  vec3 low = sky * mix(vec3(0.032, 0.083, 0.076), vec3(0.059, 0.077, 0.041), smoothstep(-0.32, 0.035, ray.y));
  vec3 high = mix(haze * 0.96, sky * 0.49, smoothstep(0.13, 0.76, ray.y));
  #if NUM_DIR_LIGHTS > 0
    float facing = saturate(dot(mat3(viewMatrix) * ray, directionalLights[0].direction));
    high += directionalLights[0].color * (0.38 * pow(facing, 12.0) + 1.91 * pow(facing, 96.0));
  #endif
  vec3 light = mix(low, high, openSky);
  return mix(light, reflected, seen);
}
)GLSL";

MaterialPtr makeLaunchVarnishMaterial(const UniformPtr& sunDir, const UniformPtr& skipperHead,
                                      const UniformPtr& reflMap, const UniformPtr& reflVP,
                                      const UniformPtr& reflReady, const UniformPtr& lakeState) {
  MaterialPtr mat = phong({.color = 0xffffff, .vertexColors = true,
                           .specular = Color(0x666666), .shininess = 96.0,
                           .name = "sierra:launch_varnish"});
  auto patch = std::make_shared<ShaderPatch>();
  patch->key = "sierra-launch-varnish-v1";
  patch->uniforms["uLaunchSun"] = sunDir;
  patch->uniforms["uSkipperHead"] = skipperHead;
  patch->uniforms["uLaunchReflMap"] = reflMap;
  patch->uniforms["uLaunchReflVP"] = reflVP;
  patch->uniforms["uLaunchReflReady"] = reflReady;
  patch->uniforms["uLakeState"] = lakeState;

  patch->after(ShaderPatch::Vertex, "common", R"GLSL(
attribute float aFinish;
uniform vec3 uLaunchSun;
varying vec3 vWoodPoint;
varying vec3 vLightRay;
varying vec3 vGlossRay;
varying float vCoat;
)GLSL");
  patch->after(ShaderPatch::Vertex, "begin_vertex", R"GLSL(
vWoodPoint = position;
vCoat = aFinish;
vLightRay = vec3(0.0);
vGlossRay = vec3(0.0);
if (aFinish < 0.0) vLightRay = inverseTransformDirection(uLaunchSun, modelMatrix);
if (aFinish < -1.0 && aFinish > -2.0) {
  vec3 eyeL = (cameraPosition - modelMatrix[3].xyz) * mat3(modelMatrix);
  vGlossRay = reflect(normalize(position - eyeL), normal);
}
)GLSL");

  patch->after(ShaderPatch::Fragment, "lights_pars_begin",
               std::string(kLakeRadianceGlsl) + R"GLSL(
uniform vec3 uSkipperHead;
uniform vec2 uLakeState;
varying vec3 vWoodPoint;
varying vec3 vLightRay;
varying vec3 vGlossRay;
varying float vCoat;

float fsInlay(float offset, float radius) {
  float w = max(0.00001, fwidth(offset));
  return clamp((radius + 0.5 * w - abs(offset)) / w, 0.0, min(1.0, 2.0 * radius / w));
}
float fsOccluder(vec3 p, vec3 ray, vec3 scaleInv) {
  vec3 q = p * scaleInv;
  vec3 v = ray * scaleInv;
  float t = max(0.0, -dot(q, v) / max(0.001, dot(v, v)));
  vec3 r = q + v * t;
  return smoothstep(0.01, 0.09, t) * (1.0 - smoothstep(0.67, 1.54, dot(r, r)));
}
float fsCockpitShadow(vec3 p, vec3 ray) {
  vec3 chest = mix(vec3(-0.274, 0.267, -0.36), uSkipperHead, 0.56);
  float body = fsOccluder(p - chest, ray, vec3(4.1, 3.22, 5.88));
  float cap = fsOccluder(p - uSkipperHead, ray, vec3(8.3, 7.3, 7.15));
  float bench = 0.0;
  if (abs(ray.z) > 0.018) {
    float t = (-0.62 - p.z) / ray.z;
    vec2 delta = abs(p.xy + t * ray.xy - vec2(0.0, 0.396)) - vec2(0.54, 0.164);
    float edge = max(delta.x, delta.y);
    float blur = 0.02 + 0.032 * clamp(t, 0.0, 3.0);
    bench = smoothstep(0.08, 0.16, t) * (1.0 - smoothstep(-blur, blur, edge));
  }
  return max(max(body, cap), bench);
}
)GLSL");

  patch->after(ShaderPatch::Fragment, "lights_phong_pars_fragment",
               std::string(R"GLSL(
float vLaunchKind = 0.0;
bool vLaunchOutside = false;
float vLaunchCaulking = 0.0;
float vLaunchOcclusion = 1.0;
vec2 vLaunchSlope = vec2(0.0);
)GLSL") + kBoatGgxPars);

  patch->after(ShaderPatch::Fragment, "normal_fragment_maps", R"GLSL(
{
  float kind = floor(abs(vCoat));
  float rough = fract(abs(vCoat));
  vec3 q = vWoodPoint;
  bool outside = (kind == 2.0) || (kind == 3.0 && q.z < -1.96);
  vec2 slope = vec2(0.0);
  float caulking = 0.0;
  if (kind == 5.0 || kind == 6.0) {
    float resolved = 1.0 - smoothstep(0.0007, 0.004, length(fwidth(q)));
    vec3 cell = fract(floor(q * (kind == 5.0 ? 624.0 : 810.0)) * 0.1031);
    cell += dot(cell, cell.yzx + 33.33);
    float speck = fract((cell.x + cell.y) * cell.z) - 0.5;
    rough += 0.146 * speck * resolved;
    diffuseColor.rgb *= 1.0 + (kind == 5.0 ? 0.115 : 0.39) * speck * resolved;
    if (kind == 5.0) diffuseColor.rgb *= 1.0 + 0.042 * sin(232.0 * q.x + 39.0 * q.y + sin(q.z * 53.0));
  } else if (kind == 7.0) {
    float grain = sin(atan(q.x, q.y) * 6.0 + 820.0 * length(q.xy) + 2.8 * sin(203.0 * q.z));
    diffuseColor.rgb *= 0.97 + 0.14 * grain;
    rough -= 0.043 * grain;
  } else if (kind >= 1.0 && kind < 4.0) {
    vec2 uv = kind < 1.5 ? q.xz : (kind < 2.5 ? vec2(q.y - 0.057 * q.z * q.z, q.z) : q.yx);
    uv.x *= kind < 1.5 ? 12.4 : 10.7;
    float id = floor(uv.x + 0.5);
    float seed = fract(sin(id * 873.31 + 10.13) * 437.03);
    float u = uv.y + 3.7 * seed;
    float strip = uv.x + 0.062 * sin(u * 5.02 + uv.x * 1.7) + 0.039 * sin(u * 9.77 + 7.0 * seed);
    float ring = sin(21.0 * strip + 7.92 * seed + sin(5.14 * strip - 4.0 * u));
    float fiber = sin(72.0 * strip + ring * 2.2 + sin(7.7 * u + 17.0 * strip));
    float resolution = max(0.001, fwidth(uv.x));
    float edge = abs(fract(uv.x) - 0.5);
    float caulk = clamp((0.024 + resolution * 0.5 - edge) / resolution, 0.0, min(0.048 / resolution, 1.0));
    caulk *= 1.0 - smoothstep(0.21, 0.74, resolution);
    ring *= 1.0 - smoothstep(0.06, 0.25, resolution);
    float grain = 1.0 + 0.088 * ring + 0.094 * fiber * (1.0 - smoothstep(0.02, 0.09, resolution));
    grain *= 0.855 + 0.29 * seed + 0.056 * sin(7.71 * strip + seed);
    diffuseColor.rgb *= grain;
    vec3 ivory = vec3(0.92, 0.83, 0.54);
    if (kind == 1.0) {
      float bm = (fract(abs(vCoat)) - 0.1) * 1.25;
      float trim = fsInlay(bm - 0.804, 0.008) + fsInlay(bm - 0.9665, 0.0065);
      float border = fsInlay(bm - 0.885, 0.081);
      vec2 hatch = abs(q.xz + vec2(0.0, 1.388)) - vec2(0.4575, 0.455);
      caulking = fsInlay(max(hatch.x, hatch.y), 0.0058);
      diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.77, 0.61, 0.39), caulk * 0.67);
      diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.175, 0.046, 0.020) * grain, border);
      diffuseColor.rgb = mix(diffuseColor.rgb, ivory, trim);
      rough = 0.255 + 0.047 * trim + 0.26 * caulking;
      float dip = sin(6.283 * uv.x) * (0.0034 + 0.0041 * seed);
      slope = vec2(dip + 0.003 * (seed - 0.5) + 0.0016 * ring,
                   0.0024 * sin(21.0 * q.z + 5.0 * q.x + 2.0 * seed));
      slope *= 1.0 - smoothstep(0.13, 0.52, resolution);
    } else {
      diffuseColor.rgb *= 1.0 - caulk * 0.61;
      if (kind == 2.0) {
        float stripe = fsInlay(q.y - (0.242 + 0.017 * q.z + 0.021 * q.z * q.z), 0.0048);
        diffuseColor.rgb = mix(diffuseColor.rgb, ivory, stripe);
      }
    }
    rough += 0.017 * ring - 0.047;
    if (outside) {
      float wet = 1.0 - smoothstep(0.04, 0.194, q.y);
      diffuseColor.rgb *= 1.0 - 0.31 * wet;
      rough -= 0.028 * wet;
    }
  }
  if (kind == 1.0) {
    vec3 dx = -dFdx(vViewPosition);
    vec3 dy = -dFdy(vViewPosition);
    vec3 rise = dy * dot(dFdx(q.xz), slope) - dx * dot(dFdy(q.xz), slope);
    float area = max(1e-8, dot(normal, cross(dx, dy)));
    normal = normalize(normal + cross(rise, normal) / area);
  }
  vLaunchKind = kind;
  vLaunchOutside = outside;
  vLaunchCaulking = caulking;
  vLaunchSlope = slope;
  fsBoatRough = clamp(rough, 0.08, 0.98);
  fsBoatMetal = (kind == 4.0) ? 0.81 : 0.0;
  fsBoatF0 = mix(vec3(0.04), diffuseColor.rgb, fsBoatMetal);
}
)GLSL");

  patch->after(ShaderPatch::Fragment, "lights_phong_fragment", R"GLSL(
material.diffuseColor = diffuseColor.rgb * (1.0 - fsBoatMetal);
material.specularColor = fsBoatF0;
material.specularStrength = 1.0;
)GLSL");

  patch->after(ShaderPatch::Fragment, "lights_fragment_end", R"GLSL(
vLaunchOcclusion = 1.0;
if (vCoat < 0.0) {
  vec3 q = vWoodPoint;
  float lit = 1.0 - 0.92 * fsCockpitShadow(q, vLightRay);
  float opening = 1.0 - smoothstep(0.56, 0.68, abs(q.x));
  opening *= 1.0 - smoothstep(0.703, 0.82, abs(q.z + 0.087));
  float occ = mix(1.0, 0.27 + 0.73 * smoothstep(0.12, 0.48, q.y), opening);
  if (vLaunchKind == 1.0) {
    if (q.z < -0.8) {
      vec2 vent = max(abs(vec2(abs(q.x) - 0.551, q.z + 1.353)) - vec2(0.057, 0.156), 0.0);
      vec2 hinge = max(abs(vec2(abs(q.x) - 0.302, q.z + 0.94)) - vec2(0.036, 0.031), 0.0);
      float d = min(dot(vent, vent), dot(hinge, hinge));
      occ *= 0.5 + 0.5 * smoothstep(0.0, 0.001, d);
    } else if (q.z > 1.6) {
      vec2 bow = q.xz - vec2(0.0, 1.79);
      occ *= 0.47 + 0.53 * smoothstep(0.0006, 0.0095, dot(bow, bow));
    } else if (q.z > 0.17 && q.z < 0.73) {
      float mount = q.z + 0.38 * pow(abs(q.x) / 0.624, 2.64) - 0.65;
      occ *= 0.47 + 0.53 * smoothstep(0.008, 0.067, abs(mount));
    }
  }
  vec2 foot = (q.yz - vec2(0.342, -0.739)) * vec2(7.2, 5.4);
  occ *= mix(0.28, 1.0, smoothstep(0.026, 1.62, dot(foot, foot)));
  vec3 torsoP = q - vec3(-0.274, 0.40, -0.36);
  occ *= 0.39 + 0.61 * smoothstep(0.028, 0.146, dot(torsoP, torsoP));
  vLaunchOcclusion = occ;
  reflectedLight.indirectDiffuse *= occ;
  lit *= occ;
  reflectedLight.directDiffuse *= lit;
  reflectedLight.directSpecular *= lit;
}
)GLSL");

  patch->before(ShaderPatch::Fragment, "opaque_fragment", R"GLSL(
{
  vec3 viewDir = normalize(vViewPosition);
  vec3 wr = inverseTransformDirection(reflect(-viewDir, normal), viewMatrix);
  float grazing = 1.0 - saturate(dot(viewDir, normal));
  vec3 q = vWoodPoint;
  float kind = vLaunchKind;
  float occ = vLaunchOcclusion;
  if (kind == 5.0 || kind == 6.0) {
    vec3 fill = (kind == 5.0 ? vec3(0.32, 0.17, 0.096) : vec3(0.075, 0.095, 0.11));
    outgoingLight += fill * (0.084 + 0.44 * pow(grazing, 3.0));
    outgoingLight += vec3(0.19, 0.22, 0.26) * diffuseColor.rgb;
  } else if (kind > 0.0) {
    float spread = kind == 4.0 ? 0.037 : (kind == 1.0 ? 0.011 : 0.024);
    vec4 waterRet = vec4(0.0, 0.0, 0.0, 1.0);
    if (vLaunchOutside && wr.y < 0.0) {
      float mu = saturate(-wr.y);
      float fW = (0.0204 + 0.9796 * pow(1.0 - mu, 5.0)) * smoothstep(0.0, 0.084, -wr.y);
      wr.y = -wr.y;
      waterRet = vec4(vec3(0.014, 0.051, 0.047), fW);
      spread = 0.068;
    }
    vec3 env = mix(waterRet.rgb, fsLaunchLakeRadiance(wr, spread), waterRet.a) * occ;
    float rim = pow(grazing, 5.0);
    if (kind == 4.0) {
      float blur = smoothstep(0.21, 1.43, length(fwidth(normal)));
      #if NUM_HEMI_LIGHTS > 0
        vec3 skylight = hemisphereLights[0].skyColor;
        if (vCoat < 0.0 && q.y > 0.275) {
          float cover = smoothstep(0.03, 0.63, -wr.y);
          vec3 wood = vec3(0.23, 0.079, 0.032) * skylight * occ;
          env = mix(env, wood, 0.58 * cover);
          env += 0.13 * skylight * exp(-72.0 * (wr.y + 0.081) * (wr.y + 0.081));
        }
        env = mix(env, skylight * 0.48 * occ, 0.54 * blur);
      #endif
      outgoingLight += env * mix(diffuseColor.rgb, vec3(1.0), rim) * 0.96;
      #if NUM_DIR_LIGHTS > 0
        float edge = smoothstep(-0.31, 0.68, dot(normal, directionalLights[0].direction));
        outgoingLight += directionalLights[0].color * edge * (0.047 + 0.11 * grazing) * occ;
      #endif
    } else {
      if (kind == 1.0) env *= 1.0 - 0.82 * fsCockpitShadow(q, vGlossRay);
      float fresnel = 0.047 + 0.76 * rim;
      outgoingLight += fresnel * (env - 0.79 * (reflectedLight.directDiffuse + reflectedLight.indirectDiffuse));
      outgoingLight *= 1.0 - 0.88 * vLaunchCaulking;
    }
  } else if (vCoat > 0.44) {
    #if NUM_DIR_LIGHTS > 0
      float facing = smoothstep(-0.34, 0.46, dot(normal, directionalLights[0].direction));
      float back = smoothstep(0.06, 0.93, dot(-viewDir, directionalLights[0].direction));
      float velvet = pow(grazing, 2.6);
      outgoingLight += 0.47 * facing * back * velvet * directionalLights[0].color * (0.27 + sqrt(max(diffuseColor.rgb, vec3(0.0))));
    #endif
  }
}
)GLSL");
  mat->patch = patch;
  return mat;
}

MaterialPtr makeWindshieldMaterial(const UniformPtr& reflMap, const UniformPtr& reflVP,
                                   const UniformPtr& reflReady) {
  MaterialPtr mat = phong({.color = 0xffffff, .vertexColors = true,
                           .transparent = true, .opacity = 0.17, .side = Side::Double,
                           .depthWrite = false, .specular = Color(0xffffff), .shininess = 180.0,
                           .name = "sierra:launch_windshield"});
  auto patch = std::make_shared<ShaderPatch>();
  patch->key = "sierra-launch-windshield-v1";
  patch->uniforms["uLaunchReflMap"] = reflMap;
  patch->uniforms["uLaunchReflVP"] = reflVP;
  patch->uniforms["uLaunchReflReady"] = reflReady;
  patch->after(ShaderPatch::Vertex, "common", "varying vec3 vOnGlass;\n");
  patch->after(ShaderPatch::Vertex, "begin_vertex", "vOnGlass = position;\n");
  patch->after(ShaderPatch::Fragment, "lights_pars_begin",
               std::string("varying vec3 vOnGlass;\n") + kLakeRadianceGlsl);
  patch->before(ShaderPatch::Fragment, "opaque_fragment", R"GLSL(
{
  vec3 viewDir = normalize(vViewPosition);
  vec3 reflected = inverseTransformDirection(reflect(-viewDir, normal), viewMatrix);
  float grazing = pow(1.0 - saturate(dot(normal, viewDir)), 4.0);
  float reflectance = 0.047 + 0.67 * grazing;
  vec3 through = (reflectedLight.directDiffuse + reflectedLight.indirectDiffuse) * diffuseColor.a;
  vec3 glare = reflectance * fsLaunchLakeRadiance(reflected, 0.008) + min(0.38 * reflectedLight.directSpecular, vec3(0.81));
  diffuseColor.a += reflectance * (1.0 - diffuseColor.a);
  outgoingLight = (through * (1.0 - reflectance) + glare) / max(diffuseColor.a, 0.001);
  vec2 st = vOnGlass.xy * 41.0;
  float fine = 1.0 - smoothstep(0.076, 0.24, length(fwidth(st)));
  float margin = smoothstep(0.31, 0.575, abs(vOnGlass.x));
  if (fine * margin > 0.0) {
    vec3 seed = fract(floor(st).xyx * vec3(0.1031, 0.1137, 0.0973));
    seed += dot(seed, seed.yzx + 31.32);
    vec3 rnd = fract((seed.xxy + seed.yzz) * seed.zyx);
    vec2 d = (fract(st) - 0.5 - 0.62 * (rnd.xy - 0.5)) / (0.048 + 0.104 * rnd.z);
    float body = fine * margin * smoothstep(0.57, 0.71, rnd.z) * (1.0 - smoothstep(0.66, 1.13, dot(d, d)));
    float spot = 1.0 - smoothstep(0.0, 0.64, dot(d - vec2(0.04, 0.39), d - vec2(0.04, 0.39)));
    outgoingLight = mix(outgoingLight, vec3(0.08, 0.14, 0.13) + 0.85 * spot, 0.72 * body);
    diffuseColor.a = mix(diffuseColor.a, 0.68, body);
  }
}
)GLSL");
  mat->patch = patch;
  return mat;
}

// ---------------------------------------------------------------------------
// Marine Instrument Atlas Generator (exact port of `instruments.js`)
// ---------------------------------------------------------------------------

TexturePtr printInstrumentFaces() {
  constexpr int n = 384;
  constexpr int b = n / 2;
  constexpr double r = 83.0;
  std::vector<uint8_t> ink(static_cast<size_t>(n) * static_cast<size_t>(n) * 4u, 255);
  const std::array<double, 3> cream = {249, 232, 182};
  const std::array<double, 3> copper = {222, 166, 92};
  const std::array<double, 3> hot = {248, 87, 46};
  const std::array<double, 3> green = {86, 196, 153};

  for (int j = -90; j <= 90; j++) {
    const size_t row = static_cast<size_t>(4 * n * (b / 2 + j));
    for (int i = -90; i <= 90; i++) {
      const double d = std::hypot(i, j) / r;
      const size_t p = row + static_cast<size_t>(4 * (b / 2 + i));
      const double glint = 1.0 + 0.32 * j / r + 0.24 * std::max(0.0, 1.0 - d) +
                           0.66 * std::max(0.0, 1.0 - std::abs(j - 0.23 * i - 53.0) / 28.0);
      const double k = glint * (d > 0.95 ? 0.54 : (d > 0.93 ? 1.89 : 1.0));
      ink[p + 0] = static_cast<uint8_t>(clampv(std::round(k * 14.0), 0.0, 255.0));
      ink[p + 1] = static_cast<uint8_t>(clampv(std::round(k * 27.0), 0.0, 255.0));
      ink[p + 2] = static_cast<uint8_t>(clampv(std::round(k * 35.0), 0.0, 255.0));
      ink[p + 3] = 255;
    }
    std::memcpy(ink.data() + row + 4 * b, ink.data() + row, static_cast<size_t>(4 * b));
  }
  std::memcpy(ink.data() + 4 * n * b, ink.data(), static_cast<size_t>(4 * n * b));

  double x0 = 0.0, y0 = 0.0;
  auto stroke = [&](double x, double y, double X, double Y, double w, const std::array<double, 3>& col) {
    const double a = X - x, h = Y - y;
    const double q = 1.0 / (a * a + h * h > 1e-9 ? a * a + h * h : 1.0);
    const double m = w * 0.5 + 1.0;
    const int v0 = static_cast<int>(std::floor(std::min(y, Y) - m));
    const int v1 = static_cast<int>(std::ceil(std::max(y, Y) + m));
    const int u0 = static_cast<int>(std::floor(std::min(x, X) - m));
    const int u1 = static_cast<int>(std::ceil(std::max(x, X) + m));
    for (int v = v0; v <= v1; v++) {
      for (int u = u0; u <= u1; u++) {
        const double t = clampv(((u - x) * a + (v - y) * h) * q, 0.0, 1.0);
        const double dx = u - x - a * t, dy = v - y - h * t;
        const double f = clampv(m - 0.5 - std::hypot(dx, dy), 0.0, 1.0);
        if (f <= 0.0) continue;
        const int px = static_cast<int>(std::lround(x0)) + u;
        const int py = static_cast<int>(std::lround(y0)) + v;
        if (px < 0 || py < 0 || px >= n || py >= n) continue;
        const size_t p = static_cast<size_t>(4 * (px + n * py));
        for (int k = 0; k < 3; k++) {
          ink[p + k] = static_cast<uint8_t>(clampv(std::round(ink[p + k] + f * (col[k] - ink[p + k])), 0.0, 255.0));
        }
      }
    }
  };
  auto idxLine = [&](double a, double inner, double outer, double w, const std::array<double, 3>& col) {
    stroke(std::sin(a) * inner, std::cos(a) * inner, std::sin(a) * outer, std::cos(a) * outer, w, col);
  };
  for (int g = 0; g < 4; g++) {
    x0 = ((g % 2) + 0.5) * b;
    y0 = ((g >> 1) + 0.5) * b;
    if (g == 0) {
      for (int i = 0; i <= 25; i++) {
        const double a = (-125.0 + 10.0 * i) * kRad;
        idxLine(a, (i % 5) ? 68.0 : 60.0, 76.0, (i % 5) ? 2.1 : 4.2, i > 21 ? hot : cream);
      }
      idxLine(kPi, 61.0, 70.0, 2.3, copper);
    } else if (g < 3) {
      for (int i = -6; i <= 6; i++) {
        const double a = i * 15.0 * kRad;
        idxLine(a, (i % 3) ? 64.0 : 55.0, 75.0, (i % 3) ? 2.6 : 5.0, i == 0 ? cream : (i < 0 ? hot : green));
      }
    } else {
      for (int i = 0; i < 60; i++) idxLine(i * kPi / 30.0, (i % 5) ? 70.0 : 54.0, 77.0, (i % 5) ? 1.9 : 6.0, cream);
    }
  }
  TexturePtr tex = dataTexture(std::move(ink), n, n, PixelFormat::RGBA);
  tex->srgb = true;
  tex->generateMipmaps = true;
  tex->minFilter = Filter::LinearMipmapLinear;
  tex->magFilter = Filter::Linear;
  tex->needsUpdate();
  return tex;
}

/** Waypoint pursuit helper: returns (steer in [-1, 1], desiredSpeed). */
std::pair<double, double> followWaypoints(const std::vector<Waypoint>& wps, bool loop, size_t& idx,
                                          double x, double z, double yaw, double lookaheadM,
                                          double steerGain) {
  if (wps.empty()) return {0.0, 0.0};
  if (idx >= wps.size()) idx = loop ? (idx % wps.size()) : (wps.size() - 1);
  // Advance waypoint when within lookahead radius
  for (int guard = 0; guard < 4; guard++) {
    const Waypoint& cur = wps[idx];
    if (std::hypot(cur.x - x, cur.z - z) < lookaheadM) {
      if (idx + 1 < wps.size()) idx++;
      else if (loop) idx = 0;
      else break;
    } else {
      break;
    }
  }
  const Waypoint& tgt = wps[idx];
  const double desiredYaw = std::atan2(tgt.x - x, tgt.z - z);
  const double err = wrapAngle(desiredYaw - yaw);
  // In kayak.js: rudder = -steer * helm => positive yaw turn requires negative steer.
  const double steer = clampv(-err * steerGain, -1.0, 1.0);
  return {steer, tgt.targetSpeed};
}

}  // namespace

// ---------------------------------------------------------------------------
// HullSpring
// ---------------------------------------------------------------------------

HullSpring::HullSpring(double omega, double damping)
    : k_(omega * omega), d_(damping), f_(std::sqrt(std::max(1e-6, omega * omega - damping * damping))) {}

void HullSpring::reset(double value) {
  previous_ = value;
  velocity_ = 0.0;
  initialized_ = true;
}

double HullSpring::step(double position, double target, double dt) {
  if (!initialized_ || dt <= 1e-9) {
    previous_ = target;
    velocity_ = 0.0;
    initialized_ = true;
    return target;
  }
  const double rate = (target - previous_) / dt;
  const double lag = 2.0 * d_ * rate / k_;
  const double q = position - previous_ + lag;
  const double v = velocity_ - rate;
  const double decay = std::exp(-d_ * dt);
  const double s = decay * std::sin(f_ * dt) / f_;
  const double c = decay * std::cos(f_ * dt);
  previous_ = target;
  velocity_ = rate + (c - d_ * s) * v - k_ * s * q;
  return target - lag + (c + d_ * s) * q + s * v;
}

// ---------------------------------------------------------------------------
// Analytical 2-Bone Arm IK
// ---------------------------------------------------------------------------

TwoBoneIKResult solveTwoBoneIK(const Vector3& shoulderIn, const Vector3& targetHand,
                               double upperLen, double lowerLen, const Vector3& bendPref,
                               double side, bool withScapularSlide) {
  TwoBoneIKResult out;
  out.shoulder = shoulderIn;
  out.hand = targetHand;
  Vector3 axis;
  axis.subVectors(targetHand, out.shoulder);
  const double reach = std::max(1e-5, axis.length());
  axis.multiplyScalar(1.0 / reach);

  if (withScapularSlide) {
    const double slide = 0.035 * smoothv(0.545, 0.663, reach);
    out.shoulder.addScaledVector(axis, slide);
  }
  const double maxReach = std::max(1e-4, upperLen + lowerLen - 1e-4);
  const double minReach = std::max(1e-4, std::abs(upperLen - lowerLen) + 1e-4);
  const double rawDist = out.shoulder.distanceTo(targetHand);
  const double d = clampv(rawDist, minReach, maxReach);

  const double offset = (upperLen * upperLen - lowerLen * lowerLen + d * d) / (2.0 * d);
  const double perp = std::sqrt(std::max(0.0, upperLen * upperLen - offset * offset));

  Vector3 bend = bendPref;
  bend.addScaledVector(axis, -bend.dot(axis));
  if (bend.lengthSq() < 1e-10) {
    bend.set(side, -1.0, 0.0);
    bend.addScaledVector(axis, -bend.dot(axis));
  }
  bend.normalize();

  out.elbow.copy(out.shoulder).addScaledVector(axis, offset).addScaledVector(bend, perp);

  Vector3 n;
  n.crossVectors(axis, bend).normalize().multiplyScalar(side);

  auto alignBasis = [&](const Vector3& from, const Vector3& to) -> Quaternion {
    Vector3 along;
    along.subVectors(to, from).normalize();
    Vector3 sideways;
    sideways.crossVectors(along, n);
    if (sideways.lengthSq() < 1e-10) sideways.set(1.0, 0.0, 0.0);
    else sideways.normalize();
    Vector3 orthoN;
    orthoN.crossVectors(sideways, along).normalize();
    return quatFromBasis(sideways, along, orthoN);
  };

  out.upperQuat = alignBasis(out.shoulder, out.elbow);
  out.lowerQuat = alignBasis(out.elbow, targetHand);

  Vector3 actualEnd = Vector3(0.0, lowerLen, 0.0).applyQuaternion(out.lowerQuat).add(out.elbow);
  out.gripError = actualEnd.distanceTo(targetHand);
  return out;
}

// ---------------------------------------------------------------------------
// ChineSprayMesh (exact port of `chine.js`)
// ---------------------------------------------------------------------------

namespace {

const char* const kChineVert = R"GLSL(
uniform vec4 contact[30];
uniform vec4 drive[30];
uniform vec4 water[30];
uniform vec4 starboardLine[16];
uniform vec4 portLine[16];
uniform vec4 trim[16];
uniform sampler2D atlas;
uniform float clock;
varying vec4 materialUV;
varying vec4 jet;
varying vec3 world;
varying vec2 parcel;
#include <fog_pars_vertex>

void main() {
  int i = int(position.y + 0.5);
  vec4 p = contact[i];
  vec4 load = drive[i];
  vec4 flow = water[i];
  float side = position.z;
  vec2 forward = load.xy;
  vec2 across = vec2(load.y, -load.x);
  float age = p.w;
  float t = clock - age;
  float u = position.x;
  float v = 2.0 * u - 1.0;
  float speed = load.z;
  float outside = -side * load.w;
  float way = smoothstep(1.04, 4.76, speed);
  bool prop = abs(side) < 0.5;
  vec2 id = vec2(1.37 * u + 0.316 * side, -3.62 * t + 0.431 * side);
  vec3 grain = texture2D(atlas, 0.33 * id).rgb - 0.5;
  float pulse = sin(13.76 * t + 12.9 * u + 2.59 * side) + 0.53 * sin(31.4 * t - 7.7 * u + side * 2.0);
  float along, lateral, lift, ahead, spread, alpha;
  float survival = 0.0, carry = 0.0;
  if (!prop) {
    int si = min(i, 15);
    vec4 line = side < 0.0 ? starboardLine[si] : portLine[si];
    vec4 hull = trim[si];
    along = mix(-1.57, 1.38, u);
    float d = clamp(along + 0.2, -1.0, 1.0);
    float offset = line.y + max(0.0, -d) * (line.x - line.y) + max(0.0, d) * (line.z - line.y);
    p.y += offset;
    float bm = 0.76 - along * along * (along < 0.0 ? 0.02284 : 0.1134 + 0.023 * along);
    float stem = smoothstep(0.64, 2.06, along);
    float down = 0.093 - 0.079 * stem;
    float head = offset - hull.x + hull.y * along;
    float heel = side * bm * hull.z;
    float chine = head + down * hull.w - 0.86 * heel;
    float inner = head + (0.17 - 0.154 * stem) * hull.w - 0.63 * heel;
    int i2 = min(i + 2, 29);
    vec4 old = contact[i2];
    vec2 travel = p.xz - old.xz + (forward - drive[i2].xy) * along;
    float slip = dot(travel / max(0.008, old.w - age) - flow.xy, across);
    float entry = clamp(side * slip, 0.0, 2.75);
    float keel = head + (0.276 - 0.26 * stem) * hull.w;
    float slope = max(0.0, (keel - inner) / (0.63 * bm));
    float projected = entry / (1.0 + slope * slope);
    float supply = way * smoothstep(0.035, 0.156, side * hull.z) * smoothstep(0.044, 0.172, keel);
    float climb = supply * entry * projected / 19.62;
    float wet = smoothstep(-0.017, 0.103, inner + climb);
    carry = side * supply * entry;
    float dip = clamp(-chine / max(0.016, inner - chine), 0.0, 1.0);
    float gap = 0.23 * bm * dip;
    float rim = 0.057 * bm * clamp(chine / max(0.014, (down - 0.018) * hull.w + 0.057 * heel), 0.0, 1.0);
    lateral = side * (0.86 * bm - gap + rim + 0.021) + down * hull.z;
    float impact = mix(flow.z, line.w, smoothstep(0.06, 0.81, u)) * (0.69 + 0.43 * u);
    float pressure = 0.946 + 0.38 * grain.r + 0.16 * pulse + 0.33 * impact;
    float intercept = 1.0 - 0.295 * v * v + 0.072 * v;
    float power = way * (0.65 + 0.35 * smoothstep(2.7, 10.2, speed));
    float loadUp = 0.63 * smoothstep(-0.057, 0.096, chine) + 0.37 * impact;
    float fin = sin(31.64 * u + 2.39 * side + 9.43 * t + 0.87 * pulse);
    survival = smoothstep(-0.76, 0.78, 0.62 * fin + 0.47 * pulse + 1.51 * grain.g + 0.94 * grain.b);
    lift = (1.08 + 0.086 * speed) * pressure * intercept * (1.0 + 0.10 * outside);
    lift *= (0.927 + 0.13 * wet + 0.127 * loadUp) * (0.84 + 0.359 * survival);
    spread = side * power * (1.49 + 0.197 * speed) * (1.0 + 0.31 * outside) * (0.91 + 0.16 * u + 0.26 * grain.b + 0.12 * pulse);
    spread = (spread + side * 2.8 * gap) * (1.02 + 0.19 * loadUp + 0.338 * survival);
    float ramp = max(0.0, (inner - chine) / (0.23 * bm));
    float follow = supply * smoothstep(0.018, 0.089, gap) * smoothstep(0.19, 1.21, entry);
    float redirect = follow * max(0.0, ramp * abs(spread) - lift) / (1.0 + ramp * ramp);
    lift += redirect;
    spread -= side * ramp * redirect;
    ahead = (0.127 + 0.106 * u) * speed + 0.15 * pulse;
    alpha = power * wet * (0.504 + 0.022 * speed) * (1.0 + 0.21 * outside + 0.36 * impact);
    alpha *= (1.2 + 0.32 * loadUp) * (0.685 + 0.62 * survival);
  } else {
    float thr = flow.w;
    float vent = 0.50 + 0.32 * sin(7.9 * t) + 0.18 * sin(13.1 * t + v * 0.43);
    float hump = 1.0 - 0.74 * smoothstep(6.0, 10.0, speed);
    along = -1.99 + 0.061 * v * v + 0.041 * pulse + 0.078 * grain.r;
    lateral = 0.315 * v - 0.075 * load.w + 0.087 * grain.g + 0.046 * sin(t * 11.7);
    lift = (0.48 + 0.69 * vent + 0.36 * thr + 0.42 * grain.b + 0.144 * pulse) * (1.0 - 0.54 * v * v) * (0.73 + 0.27 * hump);
    spread = 0.91 * v + 0.73 * grain.g - 0.37 * load.w + 0.15 * pulse;
    ahead = 0.27 * speed - 0.27 * thr + 0.72 * grain.r;
    alpha = (0.071 + 0.286 * hump) * (0.45 + 0.63 * vent) * smoothstep(0.10, 0.46, thr);
  }
  float height = age * (lift - 4.905 * age);
  float life = 4.905 * age / max(0.001, lift);
  if (!prop) life = max(life, age * max(4.1, (1.58 + 0.232 * speed + 0.76 * abs(spread)) * (1.0 - 0.35 * survival)));
  vec2 xz = p.xz + forward * (along + ahead * age) + across * (lateral + (spread + carry) * age) + flow.xy * age;
  float y = p.y + height - (prop ? 0.034 : 0.013) - 0.014 * v * v;
  world = vec3(xz.x, y, xz.y);
  vec2 release = p.xz + forward * along + across * lateral;
  parcel = mix(release, xz, 0.62) + 0.54 * height * across * side;
  materialUV = vec4(id, v, life);
  jet = vec4(alpha, (lift - age * 9.81), height, side);
  vec4 mvPosition = viewMatrix * modelMatrix * vec4(world, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  #include <fog_vertex>
}
)GLSL";

const char* const kChineFrag = R"GLSL(
uniform sampler2D density;
uniform sampler2D atlas;
uniform vec3 sunDir;
uniform vec2 climate;
varying vec4 materialUV;
varying vec4 jet;
varying vec3 world;
varying vec2 parcel;
#include <fog_pars_fragment>

void main() {
  vec2 uv = materialUV.xy;
  float t = materialUV.w;
  float edge = abs(materialUV.z);
  float back = 0.5 - 0.5 * dot(normalize(cameraPosition - world), sunDir);
  float sheet = abs(jet.w);
  vec2 crest = mix(0.67 * uv, 0.73 * parcel + 0.077 * uv, sheet);
  vec4 bubbles = texture2D(atlas, crest, -0.54 * sheet);
  float mist = texture2D(density, uv * vec2(0.66 + 0.52 * sheet, 0.338 - 0.072 * sheet) + 0.08 * bubbles.rg, -0.62 * sheet).r;
  vec2 fine = mix(uv * vec2(3.36, 1.28), parcel * 3.36 + 0.084 * bubbles.rg, sheet);
  float beads = texture2D(density, fine, -0.49 * sheet).r;
  float body = 1.0 - smoothstep(0.55, 0.99, edge);
  float billow = 0.48 * bubbles.g + 0.24 * bubbles.r + 0.18 * mist + 0.10 * beads;
  float foam = smoothstep(0.16, 0.75, billow);
  float broken = smoothstep(0.05, 0.56, 1.36 * billow + 0.12 * beads - 0.24 - 0.21 * t + 0.16 * body);
  float coverage = (1.0 - smoothstep(0.41 + 0.096 * sheet, 0.96 + 0.017 * sheet, edge)) *
                   smoothstep(0.006 - 0.003 * sheet, 0.047 - 0.028 * sheet, jet.z);
  coverage *= 1.0 - smoothstep(0.39, 0.94, t);
  coverage *= 1.0 - smoothstep(0.95, 2.57, gl_FragCoord.w);
  float opacity = clamp(jet.x * coverage * broken * (0.19 + 0.614 * foam), 0.0, 0.86);
  vec3 base = mix(vec3(0.074, 0.16, 0.183), vec3(0.56, 0.67, 0.7), foam);
  float exposure = 0.36 + 0.17 * jet.y + 0.51 * back * back;
  vec3 color = base * (exposure + 0.5 * beads + 0.25 * mist) + 0.37 * foam * back;
  vec2 dx = dFdx(uv), dy = dFdy(uv);
  vec3 area = cross(dFdx(world), dFdy(world));
  float source = abs(dx.x * dy.y - dx.y * dy.x);
  if (abs(jet.w) < 0.5) {
    float froth = 0.44 * mist + 0.41 * bubbles.b + 0.40 * beads + 0.14 * (1.0 - bubbles.a);
    opacity *= smoothstep(0.587, 0.856, froth + 0.062 * body - 0.195 * t);
    color *= 0.43 + 0.49 * (1.0 - back);
  } else {
    float layer = smoothstep(0.083, 0.48, source * inversesqrt(max(1e-16, dot(area, area))));
    float thin = smoothstep(0.068, 0.72, t + 0.144 * edge);
    float pores = 0.38 * bubbles.r + 0.21 * mist + 0.41 * beads + 0.201 * (1.0 - bubbles.a);
    float fragments = smoothstep(0.29, 0.67, pores + 0.08 * body - 0.33 * thin);
    float torn = smoothstep(0.31, 0.66, 0.43 * bubbles.g + 0.44 * mist + 0.34 * beads - 0.17 * thin + 0.084 * (0.5 - bubbles.a));
    float breaking = smoothstep(0.235, 0.722, t + 0.143 * edge + 0.339 * (0.51 - mist) + 0.19 * (0.5 - beads));
    opacity *= mix(0.17 + 0.99 * torn, 1.0, 0.33 * body * (1.0 - thin));
    float tau = opacity * fragments * (1.0 - breaking) * (0.48 + 0.95 * layer);
    opacity = tau / (1.0 + 0.38 * tau);
    color *= (0.78 + 0.27 * foam) * (0.5 + 1.024 * beads);
  }
  color *= mix(vec3(1.0), vec3(1.18, 0.84, 0.68), climate.x) * (1.0 - 0.4 * climate.y);
  if (opacity < 0.004) discard;
  gl_FragColor = vec4(color, opacity);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <fog_fragment>
}
)GLSL";

}  // namespace

ChineSprayMesh::ChineSprayMesh(const UniformPtr& sunDir, const TexturePtr& surfAtlas, const TexturePtr& foamAtlas) {
  std::vector<float> pos;
  std::vector<uint32_t> idx;
  for (int side : {-1, 1, 0}) {
    const int n = side ? kCols : static_cast<int>(std::ceil(kCols * 0.57));
    const int limit = side ? kSideRows : kRows;
    for (int i = 0; i < limit; i++) {
      for (int k = 0; k <= n; k++) {
        const uint32_t j = static_cast<uint32_t>(pos.size() / 3);
        pos.push_back(static_cast<float>(k) / static_cast<float>(n));
        pos.push_back(static_cast<float>(i));
        pos.push_back(static_cast<float>(side));
        if (i + 1 < limit && k < n) {
          idx.push_back(j); idx.push_back(j + 1); idx.push_back(j + static_cast<uint32_t>(n + 2));
          idx.push_back(j); idx.push_back(j + static_cast<uint32_t>(n + 2)); idx.push_back(j + static_cast<uint32_t>(n + 1));
        }
      }
    }
  }
  auto geo = make<BufferGeometry>();
  geo->setAttribute("position", attr(std::move(pos), 3));
  geo->setIndex(idx);

  uContact_ = uniform(std::vector<float>(kRows * 4, 0.0f));
  uDrive_ = uniform(std::vector<float>(kRows * 4, 0.0f));
  uWater_ = uniform(std::vector<float>(kRows * 4, 0.0f));
  uStarboardLine_ = uniform(std::vector<float>(kSideRows * 4, 0.0f));
  uPortLine_ = uniform(std::vector<float>(kSideRows * 4, 0.0f));
  uTrim_ = uniform(std::vector<float>(kSideRows * 4, 0.0f));
  uAtlas_ = uniform(surfAtlas ? surfAtlas : makeDataTextureRGBA8(generateSurfaceAtlas(128), 128, true));
  uDensity_ = uniform(foamAtlas ? foamAtlas : makeDataTextureRGBA8(generateFoamAtlas(128), 128, true));
  uClock_ = uniform(0.0);
  uClimate_ = uniform(Vector2(0.0, 0.0));
  uSunDir_ = sunDir ? sunDir : uniform(Vector3(0.33, 0.48, 0.81).normalize());

  MaterialPtr mat = shaderMaterial(kChineVert, kChineFrag, {
      {"contact", uContact_}, {"drive", uDrive_}, {"water", uWater_},
      {"starboardLine", uStarboardLine_}, {"portLine", uPortLine_}, {"trim", uTrim_},
      {"atlas", uAtlas_}, {"density", uDensity_}, {"clock", uClock_},
      {"climate", uClimate_}, {"sunDir", uSunDir_},
  }, {.transparent = true, .side = Side::Double, .depthWrite = false, .fog = true, .name = "sierra:chine_spray"});
  mesh = make<Mesh>(geo, mat);
  mesh->name = "Planing spray";
  mesh->frustumCulled = false;
  mesh->renderOrder = 12;
  mesh->visible = false;
}

void ChineSprayMesh::reset() {
  latest_ = -1;
  previous_ = -1.0;
  previousHullY_ = 0.0;
  now_.fill(0.0);
  prior_.fill(0.0);
  if (mesh) mesh->visible = false;
}

void ChineSprayMesh::writeRow(int i, double t, double f, double back) {
  auto& contact = std::get<std::vector<float>>(uContact_->value);
  auto& drive = std::get<std::vector<float>>(uDrive_->value);
  auto& water = std::get<std::vector<float>>(uWater_->value);
  auto& stbd = std::get<std::vector<float>>(uStarboardLine_->value);
  auto& port = std::get<std::vector<float>>(uPortLine_->value);
  auto& trim = std::get<std::vector<float>>(uTrim_->value);
  for (int j = 0; j < 4; j++) {
    const size_t k = static_cast<size_t>(i * 4 + j);
    contact[k] = static_cast<float>(prior_[j] + f * (now_[j] - prior_[j]));
    drive[k] = static_cast<float>(prior_[j + 4] + f * (now_[j + 4] - prior_[j + 4]));
    water[k] = static_cast<float>(prior_[j + 8] + f * (now_[j + 8] - prior_[j + 8]));
    if (i < kSideRows) {
      stbd[k] = static_cast<float>(prior_[j + 14] + f * (now_[j + 14] - prior_[j + 14]));
      port[k] = static_cast<float>(prior_[j + 18] + f * (now_[j + 18] - prior_[j + 18]));
      trim[k] = static_cast<float>(prior_[j + 22] + f * (now_[j + 22] - prior_[j + 22]));
    }
  }
  const size_t j0 = static_cast<size_t>(i * 4);
  contact[j0 + 0] -= drive[j0 + 0] * static_cast<float>(back);
  contact[j0 + 2] -= drive[j0 + 1] * static_cast<float>(back);
  contact[j0 + 3] = static_cast<float>(t);
}

double ChineSprayMesh::sampleStation(double side, double along, double bm, const SurfaceSampler& surface) const {
  const double x = now_[0] + now_[4] * along + now_[5] * side * bm;
  const double z = now_[2] + now_[5] * along - now_[4] * side * bm;
  return (surface ? surface(x, z, 0.0) : now_[1]) - now_[1];
}

void ChineSprayMesh::updateContactLine(double side, int k, bool fresh, double dt, const SurfaceSampler& surface) {
  now_[k] = sampleStation(side, -1.2, 0.625, surface);
  now_[k + 1] = sampleStation(side, -0.2, 0.653, surface);
  now_[k + 2] = sampleStation(side, 0.8, 0.58, surface);
  const double dz = now_[k + 2] - prior_[k + 2] - (now_[22] - prior_[22]) + 0.8 * (now_[23] - prior_[23]) -
                    0.58 * side * (now_[24] - prior_[24]) + 0.09 * (now_[25] - prior_[25]);
  const double impulse = (fresh || dt <= 1e-6) ? 0.0 : smoothv(0.12, 1.08, dz / dt);
  const double resp = fresh ? 1.0 : (1.0 - std::exp(-dt * (impulse > prior_[k + 3] ? 26.0 : 12.0)));
  now_[k + 3] = prior_[k + 3] + (impulse - prior_[k + 3]) * resp;
}

void ChineSprayMesh::update(const WakeCraftState& craft, double waterY, const SurfaceSampler& surface,
                            const FlowSampler& flow, double warm, double storm, bool visible) {
  if (!mesh) return;
  if (!craft.active || !craft.motor || !visible) {
    mesh->visible = false;
    return;
  }
  const double t = craft.elapsed;
  const double dt = t - previous_;
  const double s = std::sin(craft.yaw), c = std::cos(craft.yaw);
  const bool fresh = previous_ < 0.0 || dt < 0.0 || dt > 0.24 ||
                     std::hypot(craft.x - prior_[0], craft.z - prior_[2]) > 3.0;
  if (dt > 1e-9 || fresh) {
    const FlowSample fl = flow ? flow(craft.x, craft.z) : FlowSample{};
    now_[0] = craft.x;
    now_[2] = craft.z;
    now_[1] = surface ? surface(craft.x, craft.z, 0.0) : waterY;
    now_[3] = t;
    now_[4] = s;
    now_[5] = c;
    now_[6] = std::max(0.0, craft.speed - s * fl.vx - c * fl.vz);
    const double turn = (fresh || dt <= 1e-6) ? 0.0 : (s * prior_[5] - c * prior_[4]) / dt;
    now_[7] = clampv(0.161 * turn * craft.speed - 1.21 * craft.roll, -1.0, 1.0);
    now_[8] = fl.vx;
    now_[9] = fl.vz;
    const double closing = (fresh || dt <= 1e-6) ? 0.0 : ((now_[1] - prior_[1]) - (craft.y - previousHullY_)) / dt;
    const double pressure = smoothv(0.09, 0.91, closing);
    const double resp = fresh ? 0.0 : (1.0 - std::exp(-dt * (pressure > prior_[10] ? 31.0 : 10.0)));
    now_[10] = fresh ? 0.0 : (prior_[10] + (pressure - prior_[10]) * resp);
    now_[11] = craft.throttle;
    now_[22] = craft.y - now_[1];
    now_[23] = std::sin(craft.pitch);
    const double cp = std::cos(craft.pitch);
    now_[24] = cp * std::sin(craft.roll);
    now_[25] = cp * std::cos(craft.roll);
    updateContactLine(-1.0, 14, fresh, dt, surface);
    updateContactLine(1.0, 18, fresh, dt, surface);
    previousHullY_ = craft.y;

    const int last = static_cast<int>(std::floor(t * kHz + 1e-7));
    if (fresh) {
      prior_ = now_;
      latest_ = last;
      for (int i = 1; i < kRows; i++) {
        const double age = std::max(0.0, t - static_cast<double>(last + 1 - i) / kHz);
        writeRow(i, age, 1.0, age * craft.speed);
      }
    } else {
      const int add = last - latest_;
      if (add > 0) {
        auto shiftBuf = [](std::vector<float>& buf, int maxRows, int shiftRows) {
          const int count = std::min(shiftRows, maxRows - 1);
          for (int row = maxRows - 1; row >= 1 + count; row--) {
            std::memcpy(&buf[static_cast<size_t>(row * 4)],
                        &buf[static_cast<size_t>((row - count) * 4)], 4 * sizeof(float));
          }
        };
        shiftBuf(std::get<std::vector<float>>(uContact_->value), kRows, add);
        shiftBuf(std::get<std::vector<float>>(uDrive_->value), kRows, add);
        shiftBuf(std::get<std::vector<float>>(uWater_->value), kRows, add);
        shiftBuf(std::get<std::vector<float>>(uStarboardLine_->value), kSideRows, add);
        shiftBuf(std::get<std::vector<float>>(uPortLine_->value), kSideRows, add);
        shiftBuf(std::get<std::vector<float>>(uTrim_->value), kSideRows, add);
        const int fillN = std::min(add, kRows - 1);
        for (int i = 1; i <= fillN; i++) {
          const double when = static_cast<double>(last + 1 - i) / kHz;
          writeRow(i, t - when, clampv((when - previous_) / std::max(1e-6, dt), 0.0, 1.0));
        }
      }
      latest_ = last;
    }
    writeRow(0, 0.0, 1.0);
    auto& contact = std::get<std::vector<float>>(uContact_->value);
    for (int i = 1; i < kRows; i++) {
      contact[static_cast<size_t>(i * 4 + 3)] = static_cast<float>(std::max(0.0, t - static_cast<double>(last + 1 - i) / kHz));
    }
    previous_ = t;
    prior_ = now_;
  }
  uClock_->value = t;
  uClimate_->value = Vector2(warm, storm);
  mesh->visible = craft.speed > 0.55;
}

// ---------------------------------------------------------------------------
// PropellerPlumeMesh (exact port of `propeller-air.js`)
// ---------------------------------------------------------------------------

namespace {

const char* const kPropPlumeVert = R"GLSL(
attribute vec4 aPattern;
attribute vec4 aOrigin;
attribute vec4 aTravel;
attribute vec4 aJet;
attribute vec4 aWater;
uniform float clock;
uniform float viewportHeight;
uniform float light;
uniform float coverage;
uniform vec3 sunDir;
varying vec3 halfVector;
varying vec3 radiance;
varying vec3 film;

void main() {
  float delay = position.x / 32.0;
  float age = clock - aOrigin.w - delay;
  vec4 seed = fract(aPattern + aOrigin.w * vec4(21.73, 38.57, 13.79, 24.28));
  float life = 0.81 + 1.31 * seed.y;
  if (age < 0.0 || age >= life || aJet.w < 0.004) {
    gl_PointSize = 1.0;
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  vec3 p = aOrigin.xyz + aTravel.xyz * delay;
  float speed = length(aTravel.xz - aWater.xy);
  float fast = smoothstep(2.5, 9.5, speed);
  float spin = 1.0 - exp(-5.4 * age);
  bool veil = (gl_VertexID & 3) == 0;
  bool upper = seed.z < 0.19 * fast;
  float blade = floor(position.z * 3.0);
  float theta = aTravel.w + 2.094395 * blade + 0.407 - (3.0 + 1.86 * speed) * delay;
  float fuzz = fract(position.z * 3.0) - 0.5;
  float a = theta - (2.64 + 4.3 * aJet.w) * spin;
  a += fuzz * (0.27 + 0.49 * spin) + (0.68 * spin + 0.025) * sin(13.0 * seed.x + seed.w);
  a += spin * spin * 2.37 * (seed.y - 0.5);
  float filaments = 0.5 + 0.5 * cos(a * 2.0 + aOrigin.w * 6.2 + position.x * 0.19);
  float grp = sin(15.26 * aOrigin.w + blade * 2.67 + position.x * 0.51);
  float distanceAft = (0.35 + 1.41 * aJet.w) * (0.90 + 0.23 * seed.w + 0.082 * grp) * (1.0 - exp(-3.35 * age));
  float radius = 0.084 + 0.054 * position.y + (0.014 + 0.18 * seed.y + 0.025 * grp) * spin;
  float outward = cos(a) * radius - 0.23 * aJet.z * distanceAft + 0.062 * sin(7.0 * age + 32.0 * seed.w) * spin;
  if (upper) {
    outward = 0.56 * sign(0.5 - position.z) + 0.19 * seed.x * cos(a) + 0.18 * spin * cos(10.0 * seed.z + a);
    p.y = aWater.z - 0.045 - 0.053 * position.y;
    distanceAft *= 0.51;
  }
  p.xz += aWater.xy * age - distanceAft * aJet.xy + outward * vec2(aJet.y, -aJet.x);
  float sz = seed.x * seed.x * seed.x;
  float rise = (0.125 + 0.154 * sz + 0.091 * seed.w) * (age - 0.105 * spin);
  if (upper) {
    p.y += rise * 0.45 - 0.064 * spin + 0.035 * spin * sin(7.0 * age + 4.0 * seed.y);
  } else {
    p.y += 0.97 * radius * sin(a) + rise - 0.11 * distanceAft + 0.067 * spin * sin(10.0 * age + 18.0 * seed.z);
    p.xz -= 0.22 * radius * sin(a) * aJet.xy;
  }
  vec4 eye = viewMatrix * modelMatrix * vec4(p, 1.0);
  float depth = -eye.z;
  float fade = smoothstep(0.002, 0.027, age) * (1.0 - smoothstep(0.47 * life, life, age));
  fade *= smoothstep(0.045, 0.165, aWater.z - p.y) * smoothstep(0.015, 0.152, p.y - aWater.w);
  fade *= smoothstep(0.24, 0.83, depth) * (1.0 - smoothstep(7.0, 14.0, depth));
  float mag = 0.5 * viewportHeight * projectionMatrix[1][1] / max(0.24, depth);
  float pixels = (0.0029 + 0.012 * sz) * mag * sqrt(coverage);
  float cloud = (0.013 + (0.036 + 0.158 * spin) * (0.82 + 0.33 * seed.x)) * 1.39 * mag;
  gl_PointSize = veil ? clamp(cloud, 1.6, 58.0) : clamp(pixels + 1.0, 1.8, 13.0);
  gl_Position = projectionMatrix * eye;
  vec3 towardSun = -refract(-sunDir, vec3(0.0, 1.0, 0.0), 0.7502);
  vec3 L = mat3(viewMatrix) * towardSun;
  vec3 V = normalize(-eye.xyz);
  halfVector = normalize(L + V + vec3(0.0001));
  float catchLight = 0.5 + 0.5 * sin(18.0 * seed.z + age * (6.0 + 9.0 * seed.y));
  float glint = catchLight * catchLight * (0.67 + 0.33 * cos(a));
  float forward = pow(max(0.0, dot(-V, L)), 4.0);
  radiance = vec3(0.743, 0.819, 0.854) * (0.64 + light * (0.43 + 1.26 * glint + 0.55 * forward));
  film.x = fade * aJet.w * min(0.83, 0.62 * pixels) * 1.13;
  if (veil) {
    float packet = coverage * (0.53 + 0.18 * filaments + 0.42 * grp) * (0.38 + 0.74 * fast);
    film.x = fade * aJet.w * 0.111 * packet * exp(-2.78 * age);
    radiance = vec3(0.66, 0.755, 0.76) * (0.56 + light * (0.59 + 0.71 * glint + 0.44 * forward)) * 1.43;
  }
  film.z = veil ? 1.0 : 0.0;
  film.x = min(0.94, film.x * (0.9 + 0.47 * grp));
  film.y = smoothstep(0.89, 3.8, pixels);
}
)GLSL";

const char* const kPropPlumeFrag = R"GLSL(
varying vec3 halfVector;
varying vec3 radiance;
varying vec3 film;
void main() {
  vec2 q = vec2(gl_PointCoord.x, 1.0 - gl_PointCoord.y) * 2.0 - 1.0;
  float r = dot(q, q);
  if (r > 1.0) discard;
  float edge = 1.0 - smoothstep(0.19, 1.0, r);
  if (film.z > 0.5) {
    float falloff = max(0.0, 1.0 - r);
    gl_FragColor = vec4(radiance, film.x * falloff * falloff);
  } else {
    vec3 normal = vec3(q, sqrt(max(0.0, 1.0 - r)));
    float spark = pow(max(0.0, dot(normal, halfVector)), 22.0);
    float rim = smoothstep(0.12, 0.59, r);
    vec3 color = radiance * mix(1.0, 0.21 + 0.94 * rim, film.y) + film.y * spark * vec3(1.78, 1.82, 1.67);
    gl_FragColor = vec4(color, film.x * edge);
  }
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
}
)GLSL";

}  // namespace

PropellerPlumeMesh::PropellerPlumeMesh(const UniformPtr& sunDir) {
  group = make<Group>();
  group->name = "Air in the propeller slipstream";
  group->visible = false;

  MulberryRng rng(376216u);
  std::vector<float> pts(kCount * 3, 0.0f);
  std::vector<float> pat(kCount * 4, 0.0f);
  for (int i = 0; i < kCount; i++) {
    pts[static_cast<size_t>(3 * i + 0)] = static_cast<float>((i + rng.next()) / kCount);
    pts[static_cast<size_t>(3 * i + 1)] = static_cast<float>(std::sqrt(rng.next()));
    pts[static_cast<size_t>(3 * i + 2)] = static_cast<float>(rng.next());
    for (int k = 0; k < 4; k++) pat[static_cast<size_t>(4 * i + k)] = static_cast<float>(rng.next());
  }
  originAttr_ = attr(std::vector<float>(kSections * 4, 0.0f), 4);
  travelAttr_ = attr(std::vector<float>(kSections * 4, 0.0f), 4);
  jetAttr_ = attr(std::vector<float>(kSections * 4, 0.0f), 4);
  waterAttr_ = attr(std::vector<float>(kSections * 4, 0.0f), 4);
  for (AttrPtr* a : {&originAttr_, &travelAttr_, &jetAttr_, &waterAttr_}) {
    (*a)->divisor = 1;
    (*a)->setDynamic();
  }
  geo_ = make<BufferGeometry>();
  geo_->setAttribute("position", attr(std::move(pts), 3));
  geo_->setAttribute("aPattern", attr(std::move(pat), 4));
  geo_->setAttribute("aOrigin", originAttr_);
  geo_->setAttribute("aTravel", travelAttr_);
  geo_->setAttribute("aJet", jetAttr_);
  geo_->setAttribute("aWater", waterAttr_);
  geo_->instanceCount = kSections;

  uCoverage_ = uniform(1.0);
  uSunDir_ = sunDir ? sunDir : uniform(Vector3(0.33, 0.48, 0.81).normalize());
  uClock_ = uniform(0.0);
  uViewportH_ = uniform(1080.0);
  uLight_ = uniform(1.0);

  MaterialPtr mat = shaderMaterial(kPropPlumeVert, kPropPlumeFrag, {
      {"coverage", uCoverage_}, {"sunDir", uSunDir_}, {"clock", uClock_},
      {"viewportHeight", uViewportH_}, {"light", uLight_},
  }, {.transparent = true, .depthWrite = false, .fog = false, .name = "sierra:propeller_plume"});

  points_ = make<Points>(geo_, mat);
  points_->frustumCulled = false;
  points_->renderOrder = 22;
  group->add(points_);
}

void PropellerPlumeMesh::reset() {
  previous_ = -1.0;
  lastAir_ = -10.0;
  std::fill(originAttr_->f32.begin(), originAttr_->f32.end(), 0.0f);
  std::fill(travelAttr_->f32.begin(), travelAttr_->f32.end(), 0.0f);
  std::fill(jetAttr_->f32.begin(), jetAttr_->f32.end(), 0.0f);
  std::fill(waterAttr_->f32.begin(), waterAttr_->f32.end(), 0.0f);
  originAttr_->needsUpdate();
  travelAttr_->needsUpdate();
  jetAttr_->needsUpdate();
  waterAttr_->needsUpdate();
  group->visible = false;
}

void PropellerPlumeMesh::update(const WakeCraftState& craft, const Quaternion& boatQuat,
                                const Vector3& boatPos, double waterY, const FlowSampler& flow,
                                int viewportHeight, double light, bool showUnderwater) {
  if (!craft.active || !craft.motor) {
    previous_ = -1.0;
    group->visible = false;
    return;
  }
  const Vector3 hub = Vector3(0.0, -0.48, -1.69).applyQuaternion(boatQuat).add(boatPos);
  const double span = craft.elapsed - previous_;
  double turn = 0.0;
  bool dirty = false;
  if (previous_ < 0.0 || span < 0.0 || span > 0.25 || lastHub_.distanceToSquared(hub) > 9.0) {
    std::fill(originAttr_->f32.begin(), originAttr_->f32.end(), 0.0f);
    std::fill(jetAttr_->f32.begin(), jetAttr_->f32.end(), 0.0f);
    previous_ = craft.elapsed - 0.04 - 1e-7;
    lastAir_ = -10.0;
    velocity_.set(craft.speed * std::sin(craft.yaw), 0.0, craft.speed * std::cos(craft.yaw));
    dirty = true;
  } else if (span > 1e-6) {
    velocity_.subVectors(hub, lastHub_).multiplyScalar(1.0 / span);
    turn = clampv(std::sin(craft.yaw - lastYaw_) / span, -1.0, 1.0);
  }
  const int j0 = static_cast<int>(std::floor(previous_ * kHz + 1e-9)) + 1;
  const int j1 = static_cast<int>(std::floor(craft.elapsed * kHz + 1e-9));
  for (int j = j0; j <= j1; j++) {
    if (j < 0) continue;
    const double born = static_cast<double>(j) / kHz;
    const double lag = craft.elapsed - born;
    const double angle = craft.yaw - turn * lag;
    const double px = hub.x - velocity_.x * lag;
    const double py = hub.y - velocity_.y * lag;
    const double pz = hub.z - velocity_.z * lag;
    const FlowSample fl = flow ? flow(px, pz) : FlowSample{};
    const double pulse = 0.86 + 0.13 * std::sin(7.9 * born) + 0.078 * std::sin(13.1 * born);
    const double thrust = std::sqrt(std::max(0.0, craft.throttle)) * pulse * smoothv(0.23, 0.65, fl.depth);
    const int slot = j % kSections;
    originAttr_->setXYZW(slot, px, py, pz, born);
    travelAttr_->setXYZW(slot, velocity_.x, velocity_.y, velocity_.z,
                         craft.propellerPhase + (3.0 + 1.86 * craft.speed) * lag);
    jetAttr_->setXYZW(slot, std::sin(angle), std::cos(angle), turn, thrust);
    waterAttr_->setXYZW(slot, fl.vx, fl.vz, waterY, waterY - fl.depth);
    if (thrust > 0.004) lastAir_ = born;
    dirty = true;
  }
  previous_ = craft.elapsed;
  lastYaw_ = craft.yaw;
  lastHub_.copy(hub);
  if (dirty) {
    originAttr_->needsUpdate();
    travelAttr_->needsUpdate();
    jetAttr_->needsUpdate();
    waterAttr_->needsUpdate();
  }
  group->visible = showUnderwater && (craft.elapsed - lastAir_ <= 2.12);
  uClock_->value = craft.elapsed;
  uLight_->value = light;
  uViewportH_->value = static_cast<double>(std::max(1, viewportHeight));
}

// ---------------------------------------------------------------------------
// LaunchSim (`launch.js` + `instruments.js` + `kayak.js` hydrodynamics)
// ---------------------------------------------------------------------------

LaunchSim::LaunchSim(const UniformPtr& sunDir, const TexturePtr& surfAtlas, const TexturePtr& foamAtlas) {
  boat = make<Group>();
  boat->name = "Alpine cedar runabout";
  fxGroup = make<Group>();
  fxGroup->name = "Alpine fx";

  uSunDir_ = sunDir ? sunDir : uniform(Vector3(0.33, 0.48, 0.81).normalize());
  uSkipperHead_ = uniform(Vector3(kDriverX, 0.84, -0.24));
  uReflMap_ = uniform(TexturePtr(nullptr));
  uReflVP_ = uniform(Matrix4());
  uReflReady_ = uniform(0.0);
  uLakeState_ = uniform(Vector2(1.0, 136.63));

  varnishMat_ = makeLaunchVarnishMaterial(uSunDir_, uSkipperHead_, uReflMap_, uReflVP_, uReflReady_, uLakeState_);
  glassMat_ = makeWindshieldMaterial(uReflMap_, uReflVP_, uReflReady_);

  buildGeometry();
  buildInstruments();

  chine_ = std::make_unique<ChineSprayMesh>(uSunDir_, surfAtlas, foamAtlas);
  fxGroup->add(chine_->mesh);
  plume_ = std::make_unique<PropellerPlumeMesh>(uSunDir_);
  fxGroup->add(plume_->group);
}

void LaunchSim::setReflection(const TexturePtr& reflTex, const Matrix4& reflVP, bool ready) {
  uReflMap_->value = reflTex;
  uReflVP_->value = reflVP;
  uReflReady_->value = ready ? 1.0 : 0.0;
}

void LaunchSim::buildGeometry() {
  SurfaceBuilder shell;
  auto hullProfile = [](double z) -> std::array<std::pair<double, double>, 11> {
    const double r = launchRail(z);
    const double turn = smoothv(0.64, 2.06, z);
    const double b = launchBeam(z);
    return {{
        {0.0 * b, -0.276 + 0.26 * turn},
        {0.63 * b, -0.17 + 0.154 * turn},
        {0.86 * b, -0.093 + 0.079 * turn},
        {0.917 * b, -0.018},
        {0.941 * b, 0.003},
        {0.948 * b, 0.029},
        {0.974 * b, 0.097},
        {1.0 * b, r - 0.068},
        {1.0 * b, r - 0.026},
        {0.995 * b, r},
        {0.978 * b, r + 0.005},
    }};
  };
  auto hullSection = [&](double z, int j, double s) -> Vector3 {
    const auto p = hullProfile(z)[static_cast<size_t>(j)];
    const double a = p.first, y = p.second;
    const double w = z + (launchStern(a) + 2.05) * (1.0 - smoothv(-2.05, -1.15, z));
    return {a * s, y, w};
  };

  struct BandSpec { int j0, j1; uint32_t paint; double fin; };
  const std::array<BandSpec, 4> sideBands = {{
      {0, 4, kNavy, 0.39}, {4, 5, kIvory, 0.39}, {5, 9, kMahogany, kHullFinish}, {9, 10, kWalnut, 0.33},
  }};
  const std::array<BandSpec, 3> sternBands = {{
      {1, 4, kNavy, 0.39}, {4, 5, kIvory, 0.39}, {5, 10, kMahogany, kTransomFinish},
  }};

  for (double side : {-1.0, 1.0}) {
    for (const auto& bs : sideBands) {
      shell.grid(bs.j1 - bs.j0, 76, [&](double u, double t, int) -> SurfaceVertex {
        const double z = -2.05 + 4.1 * t;
        const int j = bs.j0 + static_cast<int>(std::lround(u * (bs.j1 - bs.j0)));
        const Vector3 v = hullSection(z, j, side);
        return {v.x, v.y, v.z, bs.paint, bs.fin, 0.78 + 0.22 * j / 10.0};
      }, false, side < 0.0);
    }
    const uint32_t keel = static_cast<uint32_t>(shell.pos.size() / 3);
    const int spans = 14;
    const Vector3 kv = hullSection(-2.05, 0, side);
    shell.vertex(kv.x, kv.y, kv.z, kNavy, 0.39, 0.93);
    for (int i = 1; i <= spans; i++) {
      const uint32_t a = keel + static_cast<uint32_t>(i);
      if (side > 0.0) { shell.index.push_back(keel); shell.index.push_back(a); shell.index.push_back(a + 1); }
      else { shell.index.push_back(keel); shell.index.push_back(a + 1); shell.index.push_back(a); }
    }
    for (const auto& bs : sternBands) {
      shell.grid(spans, bs.j1 - bs.j0, [&](double u, double, int j) -> SurfaceVertex {
        const Vector3 sv = hullSection(-2.05, j + bs.j0, side);
        return {sv.x * u, sv.y, launchStern(sv.x * u), bs.paint, bs.fin, 0.93};
      }, false, side > 0.0);
    }
    std::vector<Vector3> rub, rubChrome;
    for (int j = 0; j <= 42; j++) {
      const double z = -2.05 + 4.10 * j / 42.0;
      const Vector3 v = hullSection(z, 9, side);
      rub.emplace_back(v.x, v.y - 0.01, v.z);
      rubChrome.emplace_back(v.x + side * 0.013, v.y - 0.007, v.z);
    }
    shell.tube(kLaunchDark, 0.021, rub, 0.47);
    shell.tube(kSilver, 0.014, rubChrome, kChromeFinish);
  }

  // Deck crown in 3 sections surrounding the oval cockpit
  const std::array<std::pair<double, double>, 3> deckSecs = {{{-2.05, kCockpitBack}, {kCockpitBack, kCockpitFront}, {kCockpitFront, 2.05}}};
  for (const auto& [z0, z1] : deckSecs) {
    const bool open = (z0 == kCockpitBack);
    for (double side : {-1.0, 1.0}) {
      shell.grid(open ? 3 : 12, 36, [&](double u, double t, int) -> SurfaceVertex {
        const double z = z0 + (z1 - z0) * t;
        const double half = launchBeam(z);
        const double start = open ? launchOpening(z) : 0.0;
        const double x = side * (start + u * (half - start));
        const double w = z + (launchStern(x) + 2.05) * (1.0 - smoothv(-2.05, -1.15, z));
        return {x, launchDeck(x, z), w, open ? kMahogany : kCedar, 1.1 + 0.8 * std::abs(x) / half, 0.91 + 0.09 * (1.0 - u)};
      }, false, side > 0.0);
    }
  }

  // ---- Fittings (twin chrome exhausts, transom ALPINE nameplate, cleats, louvers, bow light) ----
  auto chromeTube = [&](double r, const std::vector<Vector3>& pts, bool loop = false) {
    const int st = (pts.size() == 2) ? 1 : static_cast<int>(pts.size()) * 2;
    shell.tube(kSilver, r, pts, kChromeFinish, loop, st);
  };
  auto outlet = [&](double x, double y, double r) {
    const double z = launchStern(x);
    shell.oval(kLaunchDark, x, y, z - 0.018, r * 0.94, r * 0.94, 0.009, 0.75);
    for (const auto& [sz, thick, d] : std::array<std::array<double, 3>, 2>{{{1.12, 0.008, 0.011}, {0.91, 0.008, 0.036}}}) {
      std::vector<Vector3> ring;
      for (int i = 0; i < 16; i++) {
        const double a = kTau * i / 16.0;
        ring.emplace_back(x + sz * r * std::cos(a), y + sz * r * std::sin(a), z - d);
      }
      chromeTube(thick, ring, true);
    }
    shell.grid(18, 1, [&](double u, double t, int) -> SurfaceVertex {
      return {x + r * std::cos(kTau * u), y + r * std::sin(kTau * u), z - 0.041 + 0.04 * t, kSilver, kChromeFinish, 1.0};
    });
  };
  for (double s : {-1.0, 1.0}) {
    outlet(s * 0.432, 0.147, 0.048);
    const double x = s * 0.56, z = launchStern(x);
    chromeTube(0.009, {{x - 0.032, 0.252, z}, {x - 0.018, 0.21, z - 0.038}, {x + 0.018, 0.21, z - 0.038}, {x + 0.032, 0.252, z}});
  }
  std::vector<Vector3> transomRim;
  for (int i = 0; i <= 20; i++) {
    const double x = (i - 10) * 0.066;
    transomRim.emplace_back(x, launchDeck(x, -2.05) - 0.009, launchStern(x) - 0.008);
  }
  chromeTube(0.013, transomRim);

  // Cast chrome "ALPINE" transom lettering (reads left-to-right from astern!)
  const std::vector<std::vector<std::pair<double, double>>> alpineWord = {
      {{0, 0}, {0.39, 1}, {0.56, 1}, {0.96, 0}, {-1, -1}, {0.18, 0.36}, {0.77, 0.36}},
      {{0.05, 1}, {0.05, 0}, {0.86, 0}},
      {{0.05, 0}, {0.05, 1}, {0.73, 1}, {0.87, 0.86}, {0.87, 0.63}, {0.75, 0.5}, {0.07, 0.5}},
      {{0.36, 0}, {0.36, 1}},
      {{0.04, 0}, {0.04, 1}, {0.91, 0}, {0.91, 1}},
      {{0.89, 1}, {0.06, 1}, {0.06, 0}, {0.89, 0}, {-1, -1}, {0.05, 0.51}, {0.71, 0.51}},
  };
  for (size_t j = 0; j < alpineWord.size(); j++) {
    bool hasPrev = false;
    Vector3 prev;
    for (const auto& pt : alpineWord[j]) {
      if (pt.first < -0.5) { hasPrev = false; continue; }
      const double x = (2.5 - static_cast<double>(j)) * 0.094 + (0.47 - pt.first) * 0.057;
      const Vector3 next(x, 0.186 + pt.second * 0.067, launchStern(x) - 0.013);
      if (hasPrev) chromeTube(0.006, {prev, next});
      prev = next;
      hasPrev = true;
    }
  }

  auto hatchPt = [](double u, double t) -> Vector3 {
    const double z = -1.843 + 0.91 * t, x = (u - 0.5) * 0.915;
    return {x, launchDeck(x, z) + 0.006, z};
  };
  chromeTube(0.009, {hatchPt(0.41, 0.135), hatchPt(0.43, 0.12), hatchPt(0.57, 0.12), hatchPt(0.59, 0.135)});
  for (double s : {-1.0, 1.0}) {
    const Vector3 hp = hatchPt(0.5 + 0.33 * s, 0.992);
    shell.pad(kSilver, hp.x, hp.y, hp.z, 0.071, 0.012, 0.061, kChromeFinish);
    for (double z : {-1.79, -0.95, 1.22}) {
      const double x = s * launchBeam(z) * 0.875, y = launchDeck(x, z);
      shell.oval(kSilver, x, y + 0.003, z, 0.034, 0.013, 0.091, kChromeFinish);
      for (double o : {-1.0, 1.0}) chromeTube(0.013, {{x, y, z + 0.033 * o}, {x, y + 0.044, z + 0.039 * o}});
      chromeTube(0.014, {{x, y + 0.057, z - 0.094}, {x, y + 0.047, z}, {x, y + 0.057, z + 0.094}});
    }
    // Louvered cooling vents
    const double vx = s * 0.551, vz = -1.353, vy = launchDeck(vx, vz);
    shell.pad(kSilver, vx, vy + 0.006, vz, 0.114, 0.029, 0.316, kChromeFinish);
    shell.pad(kLaunchDark, vx, vy + 0.022, vz, 0.089, 0.014, 0.29, 0.51);
    for (int k = -3; k <= 3; k++) shell.pad(kSilver, vx, vy + 0.029, vz + k * 0.039, 0.091, 0.01, 0.014, kChromeFinish);
    // Deck spear + red/green bow nav light
    std::vector<Vector3> spear;
    for (int i = 0; i < 19; i++) {
      const double z = 0.692 + 1.21 * i / 18.0;
      const double x = s * (0.016 + 0.032 * (1.0 - i / 18.0));
      spear.emplace_back(x, launchDeck(x, z) + 0.003, z);
    }
    chromeTube(0.006, spear);
    shell.oval(s > 0.0 ? 0xef4032 : 0x119462, s * 0.043, launchDeck(0, 1.79) + 0.036, 1.79, 0.02, 0.026, 0.05, 0.2);
  }
  shell.oval(kSilver, 0, launchDeck(0, 1.79) + 0.016, 1.79, 0.061, 0.029, 0.087, kChromeFinish);
  shell.oval(kSilver, 0, launchDeck(0, 1.79) + 0.061, 1.79, 0.055, 0.02, 0.075, kChromeFinish);
  chromeTube(0.012, {{0, -0.046, 2.05}, {0, 0.089, 2.059}, {0, launchRail(2.05) - 0.02, 2.056}, {0, launchRail(2.05) + 0.015, 2.018}});

  // ---- Cockpit, ribbed tan leather bench, dashboard & gauge bezels ----
  std::vector<std::pair<double, double>> lip;
  for (int i = 0; i < 16; i++) lip.emplace_back(-0.467 + 0.934 * i / 16.0, kCockpitBack);
  for (int i = 0; i < 26; i++) {
    const double z = kCockpitBack + (kCockpitFront - kCockpitBack) * i / 26.0;
    lip.emplace_back(launchOpening(z), z);
  }
  for (int i = 0; i < 16; i++) lip.emplace_back(0.467 - 0.934 * i / 16.0, kCockpitFront);
  for (int i = 0; i < 26; i++) {
    const double z = kCockpitFront - (kCockpitFront - kCockpitBack) * i / 26.0;
    lip.emplace_back(-launchOpening(z), z);
  }
  shell.grid(static_cast<int>(lip.size()), 2, [&](double u, double t, int) -> SurfaceVertex {
    const size_t idx = static_cast<size_t>(std::lround(u * static_cast<double>(lip.size()))) % lip.size();
    const auto [x, z] = lip[idx];
    return {x, -0.077 + t * (launchDeck(x, z) + 0.084), z, kMahogany, kTransomFinish, 0.22 + 0.6 * t};
  });
  std::vector<Vector3> piping, pipingIvory;
  for (const auto& [x, z] : lip) {
    const double y = launchDeck(x, z) + 0.009;
    piping.emplace_back(x, y, z);
    pipingIvory.emplace_back(x, y + 0.019, z);
  }
  shell.tube(kWalnut, 0.022, piping, 0.36, true, static_cast<int>(lip.size()));
  shell.tube(kIvory, 0.006, pipingIvory, 0.37, true, static_cast<int>(lip.size()));
  shell.pad(kLaunchDark, 0, 0.071, -0.1, 1.28, 0.07, 1.43, 0.83);
  shell.pad(kWalnut, 0, 0.052, -0.328, 1.11, 0.217, 0.524, kTransomFinish);
  shell.pad(kHide, 0, 0.152, -0.322, 1.094, 0.126, 0.498, 0.68);

  const uint32_t leather = 0xe2d2b3;
  auto bolster = [](double x) { return std::pow(x / 0.55, 4.0); };
  const size_t benchFirst = shell.pos.size();
  shell.rings(leather, {
      {0.181, 0.512, 0.042, -0.553, 0.37}, {0.225, 0.555, 0.085, -0.578, 0.47},
      {0.35, 0.561, 0.112, -0.609, 0.68}, {0.417, 0.56, 0.108, -0.621, 0.87},
      {0.481, 0.555, 0.107, -0.624, 0.97}, {0.49, 0.557, 0.096, -0.622, 0.58},
      {0.501, 0.557, 0.105, -0.625, 0.97}, {0.535, 0.552, 0.089, -0.627, 1.0},
      {0.555, 0.532, 0.062, -0.628, 1.0}, {0.562, 0.505, 0.024, -0.628, 1.0},
      {0.56, 0.001, 0.001, -0.628, 1.0},
  }, 0.62, 0.35, 32);
  for (size_t k = benchFirst; k + 2 < shell.pos.size(); k += 3) {
    const double wrap = bolster(shell.pos[k]);
    shell.pos[k + 1] -= static_cast<float>(0.025 * wrap);
    shell.pos[k + 2] += static_cast<float>(0.068 * wrap);
  }
  shell.grid(44, 9, [&](double u, double t, int) -> SurfaceVertex {
    const double x = 1.08 * (u - 0.5), z = -0.539 + 0.462 * t;
    const double crown = std::abs(std::sin(11.0 * kPi * u));
    const double roll = std::pow(std::max(0.0, std::sin(kPi * t)), 0.38);
    const double dent = 1.0 - smoothv(0.088, 0.249, std::hypot(x - kDriverX, z + 0.324));
    return {x, 0.203 + roll * (0.054 + 0.008 * crown - 0.035 * dent), z, leather, 0.58, 0.68 + 0.32 * crown};
  }, false, true);
  shell.grid(44, 8, [&](double u, double t, int) -> SurfaceVertex {
    const double x = 1.057 * (u - 0.5), wrap = bolster(x), crown = std::abs(std::sin(11.0 * kPi * u));
    const double y = 0.216 + 0.334 * t - 0.025 * wrap;
    const double z = -0.479 - 0.048 * t - 0.059 * std::pow(t, 8.0) + 0.012 * crown + 0.068 * wrap;
    return {x, y, z, leather, 0.62, 0.63 + 0.37 * crown};
  }, false, false);
  for (double s : {-1.0, 1.0}) {
    shell.pad(leather, s * 0.518, 0.397, -0.529, 0.081, 0.254, 0.192, 0.55);
    shell.pad(kIvory, s * 0.555, 0.238, -0.056, 0.073, 0.115, 0.834, 0.58);
    chromeTube(0.009, {{s * 0.555, 0.209, 0.10}, {s * 0.513, 0.209, 0.13}, {s * 0.515, 0.209, 0.296}, {s * 0.55, 0.21, 0.316}});
  }
  std::vector<Vector3> weltA, weltB;
  for (int k = -10; k <= 10; k++) {
    const double x = k * 0.053, w = bolster(x);
    weltA.emplace_back(x, 0.49 - 0.025 * w, -0.726 + 0.072 * w);
    weltB.emplace_back(x, 0.501 - 0.025 * w, -0.729 + 0.072 * w);
  }
  shell.tube(0x8b6746, 0.005, weltA, 0.58, false, 24);
  shell.tube(kIvory, 0.008, weltB, 0.57, false, 24);
  shell.oval(0xb59661, 0, 0.432, -0.73, 0.068, 0.022, 0.009, kChromeFinish);
  shell.oval(kNavy, 0, 0.432, -0.736, 0.055, 0.015, 0.005, 0.47);

  // Dashboard + instrument bezels + throttle lever
  shell.pad(kWalnut, 0, 0.24, 0.473, 1.194, 0.263, 0.219, kTransomFinish);
  shell.pad(kCedar, 0, 0.279, 0.365, 1.118, 0.175, 0.021, kTransomFinish);
  const std::array<std::array<double, 5>, 3> dials = {{
      {-0.274, 0.424, 0.344, 0.065, 34.0},
      {0.056, 0.339, 0.314, 0.054, 38.0},
      {0.191, 0.339, 0.314, 0.054, 38.0},
  }};
  auto dialPt = [](const std::array<double, 5>& d, double u, double v, double h) -> Vector3 {
    const double c = std::cos(d[4] * kRad), s = std::sin(d[4] * kRad);
    return {d[0] - d[3] * u, d[1] + d[3] * (v * c + h * s), d[2] + d[3] * (v * s - h * c)};
  };
  for (int i = 0; i < 3; i++) {
    auto addBand = [&](uint32_t paint, double fin, const std::vector<std::array<double, 3>>& rows) {
      shell.grid(i ? 32 : 44, static_cast<int>(rows.size()) - 1, [&](double u, double, int j) -> SurfaceVertex {
        const auto& rw = rows[static_cast<size_t>(j)];
        const Vector3 p = dialPt(dials[static_cast<size_t>(i)], std::sin(u * kTau) * rw[0], std::cos(u * kTau) * rw[0], rw[1]);
        return {p.x, p.y, p.z, paint, fin, rw[2]};
      });
    };
    addBand(i ? 0x342721 : 0x563632, 0.52, {{0.93, -0.025, 0.51}, {1.01, -0.024, 0.83}, {1.12, -0.14, 1.0}, {1.145, -0.32, 1.0}, {1.10, -0.71, 0.85}, {0.82, -1.45, 0.6}, {0.01, -1.95, 0.52}});
    addBand(0xdee3df, kChromeFinish, {{0.82, 0.008, 0.29}, {0.85, 0.079, 0.64}, {0.9, 0.111, 1.0}, {0.98, 0.091, 1.0}, {1.03, 0.02, 0.76}, {1.02, -0.074, 0.6}});
    addBand(0xc0985c, kChromeFinish, {{0.806, -0.018, 0.28}, {0.818, 0.025, 1.0}, {0.857, 0.042, 1.0}, {0.873, 0.032, 0.6}});
  }
  shell.tube(kSilver, 0.029, {{kDriverX, 0.233, 0.409}, {kDriverX, 0.412, 0.204}, {kDriverX, kWheelY, kWheelZ}}, kChromeFinish);
  shell.pad(kNavy, 0.026, 0.116, 0.013, 0.082, 0.054, 0.117, 0.5);
  chromeTube(0.01, {{0.026, 0.135, 0.013}, {0.051, 0.283, 0.138}});
  shell.oval(kWalnut, 0.051, 0.283, 0.138, 0.031, 0.031, 0.031, 0.32);
  shell.pad(kSilver, 0.329, 0.27, 0.347, 0.081, 0.016, 0.021, kChromeFinish);

  // ---- Curved wraparound tinted windshield + frame + parked wiper ----
  SurfaceBuilder glass;
  auto panelPt = [](double u, double t) -> Vector3 {
    return {u * (0.624 - 0.026 * t),
            launchDeck(0.59 * u, 0.625) + 0.03 + 0.337 * t - 0.034 * u * u * t,
            0.65 - 0.176 * t - 0.38 * std::pow(std::abs(u), 2.64)};
  };
  glass.grid(72, 6, [&](double u, double t, int) -> SurfaceVertex {
    const Vector3 p = panelPt(2.0 * u - 1.0, t);
    return {p.x, p.y, p.z, 0x8aa9a9, 0.21, 1.0};
  }, false, true);
  auto glassRail = [&](double v) {
    std::vector<Vector3> pts;
    for (int k = 0; k < 47; k++) pts.push_back(panelPt(k / 23.0 - 1.0, v));
    return pts;
  };
  shell.tube(0x171920, 0.020, glassRail(0.027), 0.52, false, 60);
  shell.tube(kSilver, 0.016, glassRail(0.0), kChromeFinish, false, 60);
  shell.tube(0x212424, 0.0108, glassRail(0.979), 0.48, false, 60);
  shell.tube(kSilver, 0.0118, glassRail(1.0), kChromeFinish, false, 60);
  for (double u : {-1.0, 0.0, 1.0}) {
    const Vector3 a = panelPt(u, 0.0), top = panelPt(u, 1.0);
    shell.tube(kSilver, u != 0.0 ? 0.012 : 0.009, {a, top}, kChromeFinish);
    shell.pad(kLaunchDark, a.x, a.y - 0.014, a.z, 0.056, 0.047, 0.082, 0.42);
    shell.pad(kSilver, a.x, a.y, a.z, 0.044, 0.06, 0.06, kChromeFinish);
    shell.oval(kSilver, top.x, top.y, top.z, 0.013, 0.012, 0.012, kChromeFinish, 10);
  }
  auto wiperPt = [&](double u, double v, double sp) {
    Vector3 p = panelPt(u, v);
    p.z += sp;
    return p;
  };
  std::vector<Vector3> bladePts, bladeChrome;
  for (int k = 0; k < 16; k++) {
    const Vector3 p = wiperPt(-0.719 + 0.552 * k / 15.0, 0.119 + 0.023 * k / 15.0, 0.007);
    bladePts.push_back(p);
    bladeChrome.emplace_back(p.x, p.y + 0.002, p.z + 0.004);
  }
  shell.tube(0x242528, 0.0055, bladePts, 0.53, false, 17);
  shell.tube(0x757879, 0.0026, bladeChrome, kChromeFinish, false, 17);
  shell.tube(0x313339, 0.004, {wiperPt(-0.665, 0.069, 0.009), wiperPt(-0.55, 0.115, 0.018), wiperPt(-0.45, 0.129, 0.017)}, 0.38);
  auto glassMesh = glass.buildMesh(boat, glassMat_, "Tinted windscreen", false);
  glassMesh->castShadow = false;
  glassMesh->renderOrder = 6;

  // ---- Underwater Running Gear: Keel Band, Inclined Shaft, V-Strut, 3-Blade Bronze Propeller, Spade Rudder ----
  const uint32_t bronze = 0xb87a3e, polished = 0xe2a457;
  const double alloy = 5.36, hubZ = -1.61, rake = 0.224, stockZ = -1.87;
  auto shaftAxis = [&](double z) -> Vector3 { return {0.0, -0.462 + rake * (z - hubZ), z}; };
  std::vector<Vector3> keelBand;
  for (int i = 0; i < 29; i++) {
    const double z = -0.802 + 0.092 * i;
    keelBand.emplace_back(0.0, -0.273 + 0.26 * smoothv(0.64, 2.06, z), z);
  }
  shell.tube(bronze, 0.011, keelBand, alloy, false, 30);
  shell.oval(bronze, 0.0, -0.272, -0.802, 0.049, 0.038, 0.146, alloy);
  shell.tube(kSilver, 0.013, {shaftAxis(hubZ), shaftAxis(-0.672)}, kChromeFinish);
  shell.tube(bronze, 0.03, {shaftAxis(-1.459), shaftAxis(-1.285)}, alloy);
  for (double z : {-1.459, -1.285}) shell.oval(bronze, 0.0, shaftAxis(z).y, z, 0.031, 0.031, 0.018, alloy);
  for (double s : {-1.0, 1.0}) {
    shell.pad(bronze, s * 0.074, -0.256, -1.235, 0.065, 0.018, 0.142, alloy, s * 0.23);
    shell.tube(bronze, 0.015, {{s * 0.074, -0.25, -1.235}, {s * 0.01, -0.405, -1.375}}, alloy);
  }
  shell.oval(bronze, 0.0, -0.274, stockZ, 0.055, 0.023, 0.078, alloy);
  shell.tube(kSilver, 0.015, {{0.0, -0.285, stockZ}, {0.0, -0.378, stockZ}}, kChromeFinish);

  // Commit main hull + deck + fittings + cockpit batch
  shell.buildMesh(boat, varnishMat_, "Cedar planking, cockpit and brightwork", true);

  // 3-blade cupped bronze propeller
  SurfaceBuilder screw;
  screw.oval(bronze, 0, 0, 0, 0.035, 0.035, 0.075, alloy, 16);
  screw.oval(kSilver, 0, 0, -0.071, 0.019, 0.019, 0.022, kChromeFinish, 8);
  for (int i = 0; i < 3; i++) {
    screw.grid(12, 12, [&](double u, double t, int) -> SurfaceVertex {
      const double a = kTau * u, theta = kTau * i / 3.0 + 0.48 * t * t;
      const double r = 0.015 + 0.128 * t, pitch = -0.95 + 0.57 * t;
      const double taper = std::sqrt(std::max(0.0, 1.0 - std::pow(t, 5.0)));
      const double chord = (0.014 + 0.044 * t) * std::cos(a) * taper;
      const double camber = (0.0045 - 0.002 * t) * std::sin(a) * taper + 0.004 * std::pow(std::cos(a), 2.0) * taper;
      const double tang = chord * std::cos(pitch) - camber * std::sin(pitch);
      const double z = chord * std::sin(pitch) + camber * std::cos(pitch) - 0.012 * t * t;
      return {r * std::cos(theta) - tang * std::sin(theta),
              r * std::sin(theta) + tang * std::cos(theta), z, polished, alloy, 0.66 + 0.34 * t};
    });
  }
  prop_ = screw.buildMesh(boat, varnishMat_, "Three-blade bronze propeller", false);
  prop_->position.copy(shaftAxis(hubZ));
  prop_->rotation.x = -std::atan(rake);

  // Balanced spade rudder
  SurfaceBuilder foil;
  foil.rings(bronze, {
      {-0.583, 0.001, 0.001, -0.08}, {-0.578, 0.009, 0.071, -0.08}, {-0.553, 0.012, 0.091, -0.076},
      {-0.39, 0.015, 0.103, -0.058}, {-0.348, 0.014, 0.093, -0.057}, {-0.342, 0.001, 0.001, -0.055},
  }, alloy, 0.64, 16);
  rudder_ = foil.buildMesh(boat, varnishMat_, "Balanced spade rudder", false);
  rudder_->position.z = stockZ;

  // ---- Three-spoke bentwood steering wheel ----
  SurfaceBuilder wheelS;
  auto hoop = [&](double radius, double tubeR, double z, double coat, uint32_t paint, int n = 76) {
    wheelS.grid(12, n, [&](double u, double t, int) -> SurfaceVertex {
      const double a = t * kTau, b = u * kTau, r = radius + tubeR * std::cos(b);
      return {r * std::sin(a), r * std::cos(a), z + tubeR * std::sin(b), paint, coat, 0.82 - 0.17 * std::sin(b)};
    });
  };
  hoop(kHoopRadius, 0.015, 0.0, 7.265, 0x9f4f2b);
  hoop(0.145, 0.0016, -0.0144, kChromeFinish, 0xba946a);
  for (int s : {-1, 0, 1}) {
    const double a = s * 1.881;
    for (int offset : {-1, 1}) {
      auto pt = [&](double r, double d, double z) -> Vector3 {
        return {r * std::sin(a) + d * offset * std::cos(a), -r * std::cos(a) + d * offset * std::sin(a), z};
      };
      wheelS.tube(0xd2d4d2, 0.0045, {pt(0.027, 0.015, -0.003), pt(0.068, 0.007, 0.0), pt(0.119, 0.004, 0.0), pt(0.143, 0.009, 0.0)}, kChromeFinish);
    }
  }
  wheelS.oval(kSilver, 0, 0, -0.008, 0.04, 0.04, 0.021, kChromeFinish, 22);
  wheelS.oval(kNavy, 0, 0, -0.024, 0.029, 0.029, 0.013, 0.37, 22);
  hoop(0.027, 0.0017, -0.03, kChromeFinish, 0xe6ba83, 32);
  wheel_ = wheelS.buildMesh(boat, varnishMat_, "Three-spoke helm", false);
  wheel_->position.set(kDriverX, kWheelY, kWheelZ);
  wheel_->rotation.x = 0.31;

  // ---- Skipper (seated chinos + denim flotation vest over chambray + cap/sunglasses + 2-bone IK arms + helm gloves) ----
  SurfaceBuilder chinos, coat;
  const uint32_t linen = 0x748998, denim = 0x344855, vestNavy = 0x172b35, vestTrim = 0xad603c;
  chinos.oval(0x79593f, kDriverX, 0.287, -0.323, 0.176, 0.079, 0.149, 0.79, 14);
  const std::vector<std::array<double, 5>> legFold = {
      {0.353, -0.368, 0.24, -0.368, 0.081}, {0.383, -0.286, 0.232, -0.286, 0.094},
      {0.382, -0.177, 0.23, -0.177, 0.092}, {0.375, -0.114, 0.23, -0.114, 0.091},
      {0.379, -0.092, 0.234, -0.092, 0.086}, {0.373, -0.073, 0.232, -0.073, 0.085},
      {0.382, -0.046, 0.229, -0.047, 0.088}, {0.379, -0.018, 0.222, -0.021, 0.086},
      {0.372, 0.012, 0.212, 0.004, 0.083}, {0.357, 0.048, 0.204, 0.02, 0.08},
      {0.338, 0.101, 0.196, 0.04, 0.078}, {0.317, 0.131, 0.183, 0.052, 0.077},
      {0.28, 0.163, 0.16, 0.072, 0.074}, {0.246, 0.178, 0.14, 0.094, 0.069},
      {0.209, 0.19, 0.115, 0.119, 0.067}, {0.174, 0.213, 0.102, 0.161, 0.059},
      {0.143, 0.241, 0.092, 0.194, 0.056},
  };
  for (double s : {-1.0, 1.0}) {
    chinos.grid(18, static_cast<int>(legFold.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const auto& lf = legFold[static_cast<size_t>(j)];
      const double angle = u * kTau, k = 0.5 + 0.5 * std::cos(angle), p = std::sin(angle);
      const double rise = smoothv(0.06, 0.4, t);
      const double gather = 0.004 * std::sin(5.0 * angle + 21.0 * t + 1.2 * s) * rise;
      return {kDriverX + s * (0.098 + 0.019 * t) + p * (lf[4] + gather),
              lf[2] + (lf[0] - lf[2]) * k + k * gather,
              lf[3] + (lf[1] - lf[3]) * k + 0.008 * std::sin(angle + 0.6 * s) * rise,
              0x967053, 0.78, (0.58 + 0.42 * k) * (0.93 + 0.07 * std::sin(angle * 4.0 + 19.0 * t)) * (1.0 - 0.26 * smoothv(0.34, 0.98, t))};
    }, true, true);
    chinos.oval(kNavy, kDriverX + 0.118 * s, 0.135, 0.237, 0.057, 0.05, 0.124, 0.56);
  }
  chinos.buildMesh(boat, varnishMat_, "Seat and lap", true);

  auto crinkle = [](double a, double t, int) { return 0.0027 * std::sin(7.0 * a + 14.0 * t) + 0.003 * std::cos(31.0 * t - 2.0 * a + std::sin(4.0 * a)); };
  coat.rings(linen, {
      {0.002, 0.134, 0.107}, {0.055, 0.149, 0.115}, {0.10, 0.141, 0.101}, {0.192, 0.135, 0.102},
      {0.325, 0.15, 0.095}, {0.392, 0.16, 0.088, 0.002}, {0.427, 0.178, 0.075, 0.005},
      {0.45, 0.17, 0.067, 0.005}, {0.47, 0.121, 0.060, 0.006}, {0.479, 0.069, 0.056, 0.005},
  }, 0.79, 0.91, 24, crinkle);

  struct SeamRow { double y, w, d; uint32_t paint; double occ; };
  const std::vector<SeamRow> seams = {
      {0.078, 0.133, 0.104, vestNavy, 0.58}, {0.097, 0.16, 0.125, denim, 0.74}, {0.119, 0.167, 0.134, denim, 0.84},
      {0.127, 0.167, 0.135, vestNavy, 0.59}, {0.131, 0.172, 0.142, vestNavy, 0.94}, {0.156, 0.173, 0.143, vestNavy, 1.0},
      {0.16, 0.169, 0.137, vestNavy, 0.71}, {0.166, 0.166, 0.135, denim, 0.69}, {0.195, 0.166, 0.137, denim, 0.94},
      {0.212, 0.166, 0.137, denim, 0.69}, {0.216, 0.169, 0.141, vestNavy, 0.63}, {0.22, 0.173, 0.145, vestNavy, 0.94},
      {0.243, 0.175, 0.146, vestNavy, 1.0}, {0.247, 0.171, 0.143, vestNavy, 0.71}, {0.252, 0.170, 0.138, denim, 0.69},
      {0.277, 0.174, 0.143, denim, 0.98}, {0.314, 0.176, 0.147, denim, 1.0}, {0.342, 0.166, 0.143, denim, 0.97},
      {0.363, 0.154, 0.139, denim, 0.86}, {0.369, 0.154, 0.14, vestTrim, 0.99}, {0.382, 0.15, 0.137, vestTrim, 1.0},
      {0.388, 0.148, 0.134, denim, 0.86}, {0.42, 0.142, 0.127, denim, 0.94}, {0.446, 0.139, 0.112, denim, 1.0},
      {0.47, 0.137, 0.097, denim, 0.94}, {0.482, 0.106, 0.081, vestNavy, 0.79}, {0.472, 0.085, 0.068, vestNavy, 0.62},
      {0.459, 0.056, 0.046, vestNavy, 0.47},
  };
  auto vestPanel = [&](double a, int j, double raise = 0.0) -> Vector3 {
    const auto& sr = seams[static_cast<size_t>(j)];
    const double side = std::sin(a), front = std::cos(a), x = side * (sr.w + raise);
    const double middle = 1.0 - smoothv(0.003, 0.115, std::abs(x));
    const double throat = middle * smoothv(0.331, 0.467, sr.y) * smoothv(0.22, 0.82, front);
    const double back = middle * smoothv(0.25, 0.83, -front);
    const double slope = smoothv(0.261, 0.46, sr.y);
    const double foam = 0.004 * std::sin(8.0 * a - 2.0 * sr.y) * smoothv(0.25, 0.32, sr.y);
    const double pleat = 0.007 * smoothv(0.11, 0.32, sr.y) * (1.0 - smoothv(0.001, 0.034, std::abs(x))) * smoothv(0.5, 0.9, front);
    const double z = sgnv(front) * std::pow(std::abs(front), 0.80) * (sr.d + raise + foam) - pleat;
    return {x, sr.y - 0.031 * throat - 0.028 * back * std::sin(kPi * smoothv(0.27, 0.46, sr.y)) - 0.016 * side * side * slope,
            z - 0.009 * throat + 0.008 * slope};
  };
  coat.grid(40, static_cast<int>(seams.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
    const double a = kTau * u;
    const auto& sr = seams[static_cast<size_t>(j)];
    const double channel = 1.0 - 0.22 * smoothv(0.264, 0.31, sr.y) * std::pow(std::abs(std::cos(5.0 * a)), 12.0);
    const Vector3 p = vestPanel(a, j);
    return {p.x, p.y, p.z, sr.paint, 0.78, sr.occ * channel * (0.95 + 0.049 * std::cos(13.0 * a + 5.0 * t))};
  });
  std::vector<Vector3> zipper;
  for (int i = 2; i < 25; i++) zipper.push_back(vestPanel(0.0, i, 0.005));
  coat.tube(0x13222d, 0.006, zipper, 0.69, false, 22);
  for (int j : {4, 11}) {
    const Vector3 p = vestPanel(0.0, j, 0.006);
    coat.pad(kLaunchDark, p.x, p.y + 0.012, p.z, 0.052, 0.033, 0.01, 0.58);
  }
  coat.rings(0x99654b, {
      {0.446, 0.062, 0.054, 0.016, 0.41}, {0.476, 0.056, 0.058, 0.017, 0.54},
      {0.54, 0.052, 0.061, 0.018, 0.74}, {0.59, 0.065, 0.068, 0.017, 0.64}, {0.61, 0.072, 0.065, 0.018, 0.59},
  }, 0.73, 0.96, 18);
  for (size_t i = 0; i + 2 < coat.pos.size(); i += 3) {
    const double x = std::abs(coat.pos[i]), y = coat.pos[i + 1], z = coat.pos[i + 2];
    const double seat = smoothv(0.11, 0.29, y);
    const double collar = smoothv(0.385, 0.489, y) * (1.0 - smoothv(0.06, 0.127, x));
    const double shade = (0.36 + 0.64 * seat) * (1.0 - 0.41 * collar) *
                         (1.0 - 0.44 * smoothv(0.121, 0.167, x) * (1.0 - smoothv(0.043, 0.117, std::abs(z))));
    for (int c = 0; c < 3; c++) coat.col[i + c] *= static_cast<float>(shade);
    coat.pos[i + 1] *= static_cast<float>(kShoulderY / 0.424);
  }
  torso_ = coat.buildMesh(boat, varnishMat_, "Flotation vest over chambray", false);
  torso_->position.set(kDriverX, kHipY, kHipZ);

  // Skipper head + canvas baseball cap + smoked sunglasses (`skipperHead` in launch.js:806-931)
  SurfaceBuilder face;
  const double cloth = 0.81;
  const uint32_t capShell = 0xa38b6c, capBand = 0x634835;
  const std::vector<std::array<double, 5>> jaw = {
      {-0.107, 0.005, 0.074, 0.064, 0.48}, {-0.104, 0.023, 0.088, 0.048, 0.66},
      {-0.099, 0.035, 0.096, 0.024, 0.76}, {-0.090, 0.047, 0.100, -0.007, 0.85},
      {-0.079, 0.055, 0.100, -0.026, 0.81}, {-0.074, 0.058, 0.102, -0.034, 0.87},
      {-0.070, 0.060, 0.105, -0.04, 0.98}, {-0.066, 0.061, 0.103, -0.046, 0.78},
      {-0.064, 0.062, 0.106, -0.048, 0.92}, {-0.061, 0.063, 0.105, -0.053, 0.97},
      {-0.055, 0.065, 0.102, -0.059, 0.96}, {-0.046, 0.068, 0.102, -0.066, 0.86},
      {-0.038, 0.069, 0.103, -0.073, 0.99}, {-0.029, 0.072, 0.102, -0.083, 1.0},
      {-0.019, 0.075, 0.101, -0.088, 0.96}, {-0.008, 0.076, 0.099, -0.094, 0.79},
      {0.005, 0.075, 0.098, -0.098, 0.67}, {0.025, 0.076, 0.094, -0.094, 0.54},
      {0.057, 0.071, 0.091, -0.085, 0.59}, {0.082, 0.060, 0.084, -0.066, 0.53},
  };
  auto gaussFade = [](double x, double w) { return std::exp(-(x * x) / (w * w)); };
  face.grid(40, static_cast<int>(jaw.size()) - 1, [&](double u, double, int i) -> SurfaceVertex {
    double a = u * kTau;
    a -= 0.54 * std::sin(a);
    const auto& jw = jaw[static_cast<size_t>(i)];
    const double y = jw[0], w = jw[1], front = jw[2], back = jw[3], light = jw[4];
    const double c = std::cos(a), f = smoothv(0.18, 0.73, c);
    const bool fold = (y >= -0.079 && y <= -0.055);
    const double jawW = fold ? 0.055 + 0.010 * (y + 0.079) / 0.024 : w;
    const double x = jawW * std::sin(a), h = std::abs(x);
    const double mouth = f * (1.0 - smoothv(0.011, 0.032, h));
    const double lip = mouth * smoothv(-0.079, -0.070, y) * (1.0 - smoothv(-0.061, -0.054, y));
    const double cheek = gaussFade(h - 0.041, 0.023) * gaussFade(y + 0.027, 0.024) * f;
    const double ridge = fold ? 0.10 + 0.002 * (y + 0.079) / 0.024 : front;
    const double base = fold ? -0.026 - 0.033 * (y + 0.079) / 0.024 : back;
    const double z = (base + ridge) * 0.5 + (ridge - base) * 0.5 * c + 0.008 * cheek + 0.67 * (front - ridge) * mouth;
    const uint32_t colHex = lip > 0.46 ? (i == 7 ? 0x532d26 : 0x895342) : (cheek > 0.36 ? 0xa97155 : 0xa66f50);
    const double shade = (0.9 + (light - 0.84) * (0.51 + 0.49 * f)) * (0.52 + 0.48 * smoothv(-0.111, -0.039, y)) * (0.68 + 0.32 * f);
    return {x, y + 0.004 * smoothv(-0.071, -0.108, y), z, colHex, 0.71, shade};
  });
  face.rings(0xb57252, {
      {-0.048, 0.004, 0.005, 0.106, 0.45}, {-0.042, 0.012, 0.015, 0.111, 0.82},
      {-0.032, 0.011, 0.015, 0.111, 1.0}, {-0.013, 0.009, 0.015, 0.105, 0.74}, {0.01, 0.011, 0.013, 0.098, 0.54},
  }, 0.61, 0.88, 12);
  // Smoked sunglasses
  const uint32_t frame = 0x211f1c;
  for (double s : {-1.0, 1.0}) {
    face.oval(0xad684e, s * 0.079, -0.017, 0.003, 0.012, 0.028, 0.016, 0.68, 10);
    face.grid(20, 4, [&](double u, double t, int) -> SurfaceVertex {
      const double a = u * kTau, r = 0.001 + 0.906 * t;
      const double h = curvePow(std::cos(a), 0.79) * r, b = curvePow(std::sin(a), 0.73) * r;
      const double x = 0.043 + 0.0355 * h + 0.002 * b;
      const double y = 0.006 + 0.025 * b + 0.003 * h + 0.003 * h * h;
      const double z = 0.1185 - 0.031 * std::pow(x / 0.079, 2.22) - 0.0038 * b * b - 0.0032 * b;
      return {s * x, y, z, b > 0.06 ? 0x638f9du : 0x233a41u, 8.24, 0.75 + 0.24 * b};
    }, true, s > 0.0);
    face.tube(frame, 0.0043, {{s * 0.075, 0.021, 0.086}, {s * 0.081, 0.015, 0.029}, {s * 0.079, 0.003, -0.013}}, 0.38, false, 7);
  }
  face.tube(frame, 0.0035, {{-0.012, 0.013, 0.117}, {0.0, 0.017, 0.117}, {0.012, 0.013, 0.117}}, 0.4);
  // Canvas baseball cap crown + curved visor
  const std::vector<std::array<double, 4>> capCrown = {
      {0.017, 0.083, 0.102, 0.54}, {0.024, 0.086, 0.105, 0.78}, {0.037, 0.087, 0.108, 0.94},
      {0.062, 0.086, 0.105, 1.0}, {0.087, 0.078, 0.092, 0.95}, {0.106, 0.060, 0.069, 0.95},
      {0.12, 0.033, 0.039, 0.92}, {0.125, 0.001, 0.001, 0.86},
  };
  face.grid(32, static_cast<int>(capCrown.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
    const auto& cr = capCrown[static_cast<size_t>(j)];
    const double a = u * kTau, seam = std::cos(6.0 * a + kPi);
    const double pinch = std::sin(t * kPi) * (0.0018 * seam + 0.0012 * std::sin(13.0 * a + 0.5 * t));
    return {(cr[1] + pinch) * std::sin(a), cr[0] + 0.010 * std::cos(a) * (1.0 - t),
            (cr[2] + pinch) * std::cos(a) - 0.006, capShell, cloth, cr[3] * (0.96 + 0.085 * seam)};
  });
  face.oval(capBand, 0, 0.126, -0.006, 0.008, 0.004, 0.009, cloth, 8);
  const std::vector<std::pair<double, double>> visorRim = {
      {0.01, 0.0}, {0.28, 0.0}, {0.76, 0.0}, {0.95, 0.0}, {1.0, -0.001}, {1.0, -0.003}, {0.93, -0.004}, {0.1, -0.0044},
  };
  face.grid(26, static_cast<int>(visorRim.size()) - 1, [&](double u, double, int j) -> SurfaceVertex {
    const auto [r, dy] = visorRim[static_cast<size_t>(j)];
    const double a = u * kTau, x = 0.087 * r * std::sin(a), z = 0.106 + 0.065 * r * std::cos(a);
    return {x, 0.043 - 0.023 * std::pow(x / 0.087, 2.0) - 0.18 * (z - 0.108) + dy, z,
            j > 4 ? kNavy : capShell, cloth, j > 3 ? 0.72 : 0.91};
  }, true, true);
  head_ = face.buildMesh(boat, varnishMat_, "Canvas cap and sunglasses", false);

  // ---- Skipper 2-bone IK arms + leather sailing gloves pinned directly onto the rotating helm hoop ----
  const double sidesArr[2] = {-1.0, 1.0};
  for (int idx = 0; idx < 2; idx++) {
    const double side = sidesArr[idx];
    SurfaceBuilder cotton, skin, palm;
    const std::vector<std::array<double, 3>> sleeveProf = {
        {-0.064, 0.004, 0.004}, {-0.057, 0.031, 0.033}, {-0.042, 0.056, 0.057}, {-0.017, 0.067, 0.068},
        {0.022, 0.071, 0.073}, {0.067, 0.068, 0.071}, {0.094, 0.063, 0.07}, {0.118, 0.067, 0.071},
        {0.146, 0.061, 0.063}, {0.181, 0.055, 0.06}, {0.213, 0.056, 0.058}, {0.245, 0.053, 0.053},
        {0.268, 0.042, 0.042}, {0.279, 0.018, 0.019},
    };
    cotton.grid(18, static_cast<int>(sleeveProf.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const auto& sp = sleeveProf[static_cast<size_t>(j)];
      const double a = u * kTau, fold = smoothv(0.11, 0.5, t);
      const double crease = std::sin(a * 4.0 + 14.0 * t + side) + 0.59 * std::sin(7.0 * a + 32.0 * t + side);
      const double r = fold * (0.0036 * crease + 0.0023 * std::cos(3.0 * a - 47.0 * t));
      const double shade = (0.7 + 0.14 * std::cos(kPi * (t - 0.28)) + 0.14 * crease * fold) * (0.62 + 0.38 * smoothv(-0.7, 0.12, std::sin(a) * side));
      return {std::sin(a) * (sp[1] + r), sp[0] + 0.006 * fold * std::sin(3.0 * a + 1.8 * t), std::cos(a) * (sp[2] + r), linen, 6.77, shade};
    });

    const double hideFin = 6.63, clothFin = 6.78, tanFin = 5.68;
    const uint32_t outerCol = 0x253037, leatherCol = 0x734932;
    skin.rings(0xb37452, {
        {-0.046, 0.008, 0.009, 0, 0.43}, {-0.031, 0.033, 0.033, 0, 0.52}, {0.023, 0.049, 0.045, 0.002, 0.68},
        {0.082, 0.050, 0.046, 0.003, 0.94}, {0.151, 0.039, 0.037, -0.002, 0.97}, {0.217, 0.032, 0.031, 0, side > 0 ? 0.54 : 0.84},
        {0.248, 0.031, 0.029, 0, 0.68}, {0.274, 0.027, 0.027, 0, 0.43},
    }, tanFin, 0.97, 18);
    if (side > 0.0) {
      skin.rings(0x4d3425, {{0.221, 0.0325, 0.033}, {0.223, 0.035, 0.036}, {0.243, 0.034, 0.035}, {0.246, 0.031, 0.032}}, hideFin, 0.95, 16);
      skin.oval(kSilver, 0, 0.233, -0.038, 0.019, 0.02, 0.006, kChromeFinish);
    }
    skin.rings(outerCol, {{0.249, 0.029, 0.031, 0, 0.49}, {0.256, 0.035, 0.035, 0, 1.0}, {0.275, 0.035, 0.035, 0, 1.0}, {0.295, 0.022, 0.023, 0, 0.8}}, clothFin, 0.91, 16);

    auto arcX = [&](double x, double y) { return side * (std::sqrt(std::max(1e-6, std::pow(kHoopRadius + x, 2.0) - y * y)) - kHoopRadius); };
    const std::vector<std::array<double, 6>> palmProf = {
        {-0.043, 0.006, 0.005, -0.032, 0.009, 0.64}, {-0.031, 0.027, 0.019, -0.038, 0.008, 0.89},
        {0.0, 0.034, 0.024, -0.04, 0.007, 1.0}, {0.032, 0.028, 0.018, -0.034, 0.009, 0.93},
        {0.042, 0.008, 0.005, -0.029, 0.007, 0.63},
    };
    palm.grid(16, static_cast<int>(palmProf.size()) - 1, [&](double u, double, int j) -> SurfaceVertex {
      const auto& pp = palmProf[static_cast<size_t>(j)];
      const double a = u * kTau;
      return {arcX(pp[4] + pp[1] * std::sin(a), pp[0]), pp[0], pp[3] + pp[2] * std::cos(a), outerCol, clothFin, pp[5]};
    }, true, side < 0.0);
    const std::vector<std::array<double, 4>> fJoints = {
        {-1.05, 0.76, 0.013, 0}, {-0.59, 1.04, 0.006, 0}, {-0.13, 0.98, 0.001, 0},
        {0.047, 0.94, 0, 1}, {0.61, 1.0, 0, 1}, {1.08, 1.0, 0, 1},
        {1.72, 0.91, 0, 1}, {2.29, 0.82, 0, 1}, {2.59, 0.13, 0, 1},
    };
    const double fingerY[4] = {-0.029, -0.011, 0.008, 0.027};
    const double fingerR[4] = {0.0082, 0.0091, 0.00955, 0.00925};
    for (int fi = 0; fi < 4; fi++) {
      palm.grid(8, static_cast<int>(fJoints.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
        const auto& fj = fJoints[static_cast<size_t>(j)];
        const double b = u * kTau;
        const double y = fingerY[fi] + fingerR[fi] * fj[1] * std::sin(b);
        const double a = fj[0] - (fi == 0 ? 0.27 : (fi == 3 ? 0.075 : 0.0)) * smoothv(0.48, 1.0, t);
        const double rad = 0.0144 + fj[2] + fingerR[fi] * fj[1] * (1.0 + std::cos(b));
        const uint32_t colHex = fj[3] > 0.5 ? 0xa66c4d : (j >= 1 ? leatherCol : outerCol);
        return {arcX(rad * std::cos(a), y), y, rad * std::sin(a), colHex, tanFin, 0.69 + 0.23 * std::cos(b)};
      }, true, side < 0.0);
    }
    palm.tube(0xb67957, 0.0108, {
        {arcX(-0.002, 0.01), 0.01, -0.041}, {arcX(-0.019, 0.036), 0.036, -0.023},
        {arcX(-0.026, 0.047), 0.047, 0.0}, {arcX(-0.024, 0.048), 0.048, 0.009},
    }, tanFin, false, 7);

    ArmRig& rig = arms_[static_cast<size_t>(idx)];
    rig.side = side;
    rig.hand = palm.buildMesh(wheel_, varnishMat_, "Helm grip", false);
    rig.hand->position.set(kHoopRadius * std::cos(kGripAngle) * side, kHoopRadius * std::sin(kGripAngle), 0.0);
    rig.hand->rotation.z = kGripAngle * side;
    rig.wristLocal = Vector3(0.009 * side, -0.012, -0.058).applyQuaternion(rig.hand->quaternion).add(rig.hand->position);
    rig.upper = cotton.buildMesh(boat, varnishMat_, "Rolled sleeve", false);
    rig.lower = skin.buildMesh(boat, varnishMat_, "Forearm", false);
  }
}

void LaunchSim::buildInstruments() {
  const std::array<std::array<double, 5>, 4> allDials = {{
      {-0.274, 0.424, 0.344, 0.065, 34.0},
      {0.056, 0.339, 0.314, 0.054, 38.0},
      {0.191, 0.339, 0.314, 0.054, 38.0},
      {0.0, 0.233, -0.0445, 0.0187, 0.0},
  }};
  auto dialPt = [](const std::array<double, 5>& d, double u, double v, double h) -> Vector3 {
    const double c = std::cos(d[4] * kRad), s = std::sin(d[4] * kRad);
    return {d[0] - d[3] * u, d[1] + d[3] * (v * c + h * s), d[2] + d[3] * (v * s - h * c)};
  };
  std::vector<float> verts, uvs, cols;
  std::vector<uint32_t> indices;
  instHands_.clear();
  for (int i = 0; i < 4; i++) {
    if (i == 3) watchVertStart_ = static_cast<int>(verts.size());
    const auto& d = allDials[static_cast<size_t>(i)];
    auto addV = [&](double u, double v, double h, int paintHex) -> uint32_t {
      const uint32_t k = static_cast<uint32_t>(verts.size() / 3);
      const Vector3 p = dialPt(d, u, v, h);
      verts.push_back(static_cast<float>(p.x));
      verts.push_back(static_cast<float>(p.y));
      verts.push_back(static_cast<float>(p.z));
      Color c;
      c.setHex(paintHex >= 0 ? static_cast<uint32_t>(paintHex) : 0xffffffu);
      cols.push_back(static_cast<float>(c.r));
      cols.push_back(static_cast<float>(c.g));
      cols.push_back(static_cast<float>(c.b));
      if (paintHex >= 0) {
        uvs.push_back(0.005f);
        uvs.push_back(0.005f);
      } else {
        uvs.push_back(static_cast<float>((((i % 2) + 0.5) * 192.0 + u * 100.0 + 0.5) / 384.0));
        uvs.push_back(static_cast<float>((((i >> 1) + 0.5) * 192.0 + v * 100.0 + 0.5) / 384.0));
      }
      return k;
    };
    auto addDisc = [&](double radius, double h, int paintHex, int count) {
      const uint32_t k = addV(0.0, 0.0, h, paintHex);
      for (int j = 0; j < count; j++) {
        const double a = kTau * j / count;
        addV(radius * std::cos(a), radius * std::sin(a), h, paintHex);
        indices.push_back(k);
        indices.push_back(k + 1 + static_cast<uint32_t>(j));
        indices.push_back(k + 1 + static_cast<uint32_t>((j + 1) % count));
      }
    };
    auto addPointer = [&](double len, double w, double h, int paintHex, double tail = 0.0) {
      const uint32_t k = static_cast<uint32_t>(verts.size() / 3);
      instHands_.push_back({static_cast<int>(k * 3), d, std::sin(d[4] * kRad), std::cos(d[4] * kRad)});
      addV(-w, -tail, h, paintHex);
      addV(w, -tail, h, paintHex);
      addV(w * 0.42, len, h, paintHex);
      addV(-w * 0.42, len, h, paintHex);
      indices.push_back(k); indices.push_back(k + 1); indices.push_back(k + 2);
      indices.push_back(k); indices.push_back(k + 2); indices.push_back(k + 3);
    };
    addDisc(0.84, 0.0, -1, 32);
    if (i == 3) {
      addPointer(0.43, 0.058, 0.014, 0xffe9b9);
      addPointer(0.61, 0.049, 0.027, 0xffe9b9);
      addPointer(0.73, 0.035, 0.04, 0xff6528, 0.17);
    } else {
      addPointer(0.71, 0.053, 0.025, 0xff5428, 0.185);
    }
    addDisc(0.101, 0.052, 0xd0a96b, 12);
    addDisc(0.061, 0.062, 0x343537, 10);
  }
  instBasePos_ = verts;
  auto geo = make<BufferGeometry>();
  auto posAttr = attr(std::move(verts), 3);
  posAttr->setDynamic();
  geo->setAttribute("position", posAttr);
  geo->setAttribute("uv", attr(std::move(uvs), 2));
  geo->setAttribute("color", attr(std::move(cols), 3));
  geo->setIndex(indices);
  geo->boundingSphere = Sphere(Vector3(-0.05, 0.42, 0.24), 0.79);
  MaterialPtr mat = basic({.map = printInstrumentFaces(), .vertexColors = true, .name = "sierra:instruments"});
  instrumentsMesh_ = make<Mesh>(geo, mat);
  instrumentsMesh_->name = "Alpine instruments";
  boat->add(instrumentsMesh_);
}

void LaunchSim::reset(double x, double z, double yawRad, double speedMps, double waterY) {
  x_ = x;
  z_ = z;
  yaw_ = yawRad;
  speed_ = speedMps;
  throttle_ = clampv(speedMps / 11.1, 0.0, 1.0);
  steer_ = 0.0;
  turn_ = 0.0;
  heave_ = 0.0;
  elapsed_ = 0.0;
  propAngle_ = 0.0;
  wpIndex_ = 0;
  heaveSpring_.reset(0.0);
  pitchSpring_.reset(0.0);
  rollSpring_.reset(0.0);
  boat->position.set(x_, waterY, z_);
  boat->rotation.set(0.0, yaw_, 0.0, Euler::YXZ);
  boat->updateMatrixWorld(true);
  if (chine_) chine_->reset();
  if (plume_) plume_->reset();
  animateRig(0.0);
}

void LaunchSim::setWaypoints(std::vector<Waypoint> waypoints, bool loop) {
  waypoints_ = std::move(waypoints);
  loopWaypoints_ = loop;
  wpIndex_ = 0;
}

void LaunchSim::setControls(double steer, double throttleTarget) {
  manualSteer_ = clampv(steer, -1.0, 1.0);
  manualThrottle_ = clampv(throttleTarget, 0.0, 1.0);
}

void LaunchSim::step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow,
                     int viewportHeight, double warm, double storm, bool underwaterCamera) {
  dt = clampv(dt, 0.0, 0.08);
  const double oldX = x_, oldZ = z_, oldSpeed = speed_;
  const FlowSample fl = flow ? flow(x_, z_) : FlowSample{};

  double cmdSteer = manualSteer_;
  double cmdThrottle = manualThrottle_;
  if (!waypoints_.empty()) {
    const auto [st, tgtSpd] = followWaypoints(waypoints_, loopWaypoints_, wpIndex_, x_, z_, yaw_, 11.5, 0.95);
    cmdSteer = st;
    cmdThrottle = clampv(tgtSpd / 11.03, 0.12, 1.0);
  }
  steer_ = dampv(steer_, cmdSteer, 7.5, dt);

  // Exact `motorLake` propulsion, drag & stern-swing slip (`kayak.js:350-377`)
  throttle_ = dampv(throttle_, cmdThrottle, 2.55, dt);
  const double targetSpeed = 0.11 + 11.03 * std::pow(std::max(0.0, throttle_), 0.96);
  speed_ += clampv((targetSpeed - speed_) * 1.33 - 0.39 * speed_ * turn_ * turn_, -4.6, 3.6) * dt;
  speed_ = std::max(0.0, speed_);
  const double helm = 0.37 + 0.58 * smoothv(0.0, 2.5, speed_) - 0.023 * speed_;
  const double rudder = -steer_ * helm;
  turn_ = dampv(turn_, rudder, 3.8, dt);
  yaw_ = wrapAngle(yaw_ + turn_ * dt);

  const double course = yaw_ - turn_ * clampv(0.024 * speed_, 0.0, 0.19);
  x_ += dt * (speed_ * std::sin(course) + fl.vx * 0.23);
  z_ += dt * (speed_ * std::cos(course) + fl.vz * 0.23);
  elapsed_ += dt;

  // 7-station multi-probe wave sampling (`kayak.js:788-825`)
  const double ahead = dt > 0.0 ? 0.137 : 0.0;
  const double lead = dt + ahead;
  const double predYaw = yaw_ + turn_ * ahead;
  const double s = std::sin(predYaw), c = std::cos(predYaw);
  const double vx = dt > 1e-6 ? (x_ - oldX) / dt : 0.0;
  const double vz = dt > 1e-6 ? (z_ - oldZ) / dt : 0.0;
  const double px = x_ + vx * ahead, pz = z_ + vz * ahead;
  auto surf = [&](double wx, double wz) { return surface ? surface(wx, wz, lead) : datumY; };
  const double a = 1.43, b = 0.71, r = 0.69;
  const double bow = surf(px + a * s, pz + a * c);
  const double stern = surf(px - a * s, pz - a * c);
  const double port = surf(px + r * c, pz - r * s);
  const double stbd = surf(px - r * c, pz + r * s);
  const double fore = surf(px + b * s, pz + b * c);
  const double aft = surf(px - b * s, pz - b * c);
  const double mid = surf(px, pz);

  const double mean = 0.24 * mid + 0.095 * (bow + stern) + 0.16 * (fore + aft) + 0.125 * (port + stbd);
  const double pitchWave = clampv(std::atan((stern - bow) * 0.354 / a + (aft - fore) * 0.143 / b), -0.136, 0.185);
  const double high = std::max({stern - a * pitchWave, bow + a * pitchWave, aft - b * pitchWave, fore + b * pitchWave, mid});
  const double lift = (mean - datumY) + 0.39 * clampv(high - mean - 0.011, 0.0, 0.156);
  heave_ = heaveSpring_.step(heave_, lift, dt);

  const double waveRoll = 0.61 * std::atan((port - stbd) / (2.0 * r));
  const double plane = smoothv(3.7, 10.6, speed_);
  const double driveAcc = dt > 1e-6 ? clampv((speed_ - oldSpeed) / dt, -4.6, 3.6) : 0.0;
  const double trimTarget = 0.78 * pitchWave - 0.068 * smoothv(1.0, 6.0, speed_) + 0.026 * plane - 0.0036 * driveAcc;
  const double rollTarget = clampv(0.78 * waveRoll - 0.024 * turn_ * speed_, -0.2, 0.2);

  const double nextPitch = pitchSpring_.step(boat->rotation.x, trimTarget, dt);
  const double nextRoll = rollSpring_.step(boat->rotation.z, rollTarget, dt);
  const double planingLift = 0.049 * plane + 0.023 * smoothv(2.0, 6.0, speed_);

  boat->position.set(x_, datumY + heave_ + planingLift, z_);
  boat->rotation.set(nextPitch, yaw_, nextRoll, Euler::YXZ);

  uLakeState_->value = Vector2(1.0, datumY);
  animateRig(dt);
  boat->updateMatrixWorld(true);

  state_.active = true;
  state_.motor = true;
  state_.x = boat->position.x;
  state_.y = boat->position.y;
  state_.z = boat->position.z;
  state_.yaw = yaw_;
  state_.pitch = nextPitch;
  state_.roll = nextRoll;
  state_.speed = speed_;
  state_.throttle = throttle_;
  state_.turnRate = turn_;
  state_.planingLift = planingLift;
  state_.elapsed = elapsed_;
  state_.propellerPhase = propAngle_;

  if (chine_) chine_->update(state_, datumY, surface, flow, warm, storm, !underwaterCamera);
  if (plume_) plume_->update(state_, boat->quaternion, boat->position, datumY, flow, viewportHeight, 1.0 - 0.73 * storm - 0.18 * warm, underwaterCamera);
}

void LaunchSim::animateRig(double dt) {
  // Helm wheel, skipper torso, skipper head, 2-bone IK arms gripping helm (`launch.js:1158-1184`)
  wheel_->rotation.z = clampv(-turn_ * 0.68 + steer_ * 0.12, -0.62, 0.62);
  const double bank = boat->rotation.z;
  torso_->rotation.set(0.062 + 0.053 * smoothv(2.0, 11.0, speed_) - 0.48 * boat->rotation.x,
                       0.057 * turn_, -0.09 * turn_ - 0.51 * bank, Euler::YXZ);
  const Vector3 headPos = Vector3(0.0, kHeadY, 0.038).applyQuaternion(torso_->quaternion).add(torso_->position);
  head_->position.copy(headPos);
  uSkipperHead_->value = headPos;
  head_->rotation.set(0.042 - 0.8 * boat->rotation.x,
                      0.276 * turn_ + 0.028 * std::sin(0.94 * elapsed_) - 0.118 * steer_,
                      -0.065 * turn_ - 0.76 * bank, Euler::YXZ);

  // Solve 2-bone arm IK for both port and starboard skipper arms (upper = 0.293 m, lower = 0.276 m)
  constexpr double kUpperL = 0.293, kLowerL = 0.276;
  maxHandIkError_ = 0.0;
  for (ArmRig& rig : arms_) {
    const Vector3 reach = rig.wristLocal.clone().applyQuaternion(wheel_->quaternion).add(wheel_->position);
    const Vector3 shoulder = Vector3(rig.side * 0.164, kShoulderY - 0.022, 0.015)
                                 .applyQuaternion(torso_->quaternion)
                                 .add(torso_->position);
    const TwoBoneIKResult ik = solveTwoBoneIK(shoulder, reach, kUpperL, kLowerL,
                                              Vector3(rig.side * 0.47, -0.92, -0.34), rig.side, false);
    rig.upper->position.copy(ik.shoulder);
    rig.upper->quaternion.copy(quatFromUnitVectors(Vector3(0.0, 1.0, 0.0), Vector3().subVectors(ik.elbow, ik.shoulder).normalize()));
    rig.lower->position.copy(ik.elbow);
    rig.lower->quaternion.copy(quatFromUnitVectors(Vector3(0.0, 1.0, 0.0), Vector3().subVectors(reach, ik.elbow).normalize()));
    maxHandIkError_ = std::max(maxHandIkError_, ik.gripError);
  }

  // Spinning bronze propeller & balanced spade rudder (`launch.js:525-531`)
  propAngle_ = std::fmod(propAngle_ - (3.0 + 1.86 * speed_) * dt, kTau);
  prop_->rotation.z = propAngle_;
  rudder_->rotation.y = 0.79 * wheel_->rotation.z;

  // Dynamic instrument needles + port-wrist watch
  if (instrumentsMesh_ && instrumentsMesh_->geometry) {
    auto posAttr = instrumentsMesh_->geometry->position();
    if (posAttr && posAttr->f32.size() == instBasePos_.size() && instHands_.size() >= 6) {
      auto rotateHand = [&](size_t idx, double angle) {
        const auto& h = instHands_[idx];
        const double sa = std::sin(angle), ca = std::cos(angle);
        for (int k = h.start; k < h.start + 12; k += 3) {
          const double x = instBasePos_[static_cast<size_t>(k)] - h.dial[0];
          const double y = instBasePos_[static_cast<size_t>(k + 1)] - h.dial[1];
          const double z = instBasePos_[static_cast<size_t>(k + 2)] - h.dial[2];
          const double v = y * h.cosTilt + z * h.sinTilt;
          const double hVal = y * h.sinTilt - z * h.cosTilt;
          const double top = x * sa + v * ca;
          posAttr->f32[static_cast<size_t>(k + 0)] = static_cast<float>(h.dial[0] + x * ca - v * sa);
          posAttr->f32[static_cast<size_t>(k + 1)] = static_cast<float>(h.dial[1] + top * h.cosTilt + hVal * h.sinTilt);
          posAttr->f32[static_cast<size_t>(k + 2)] = static_cast<float>(h.dial[2] + top * h.sinTilt - hVal * h.cosTilt);
        }
      };
      rotateHand(0, (-125.0 + 10.0 * clampv(speed_ * 3600.0 / 1852.0, 0.0, 25.0)) * kRad);
      rotateHand(1, clampv(0.79 * wheel_->rotation.z * 3.0, -kPi * 0.5, kPi * 0.5));
      rotateHand(2, clampv(9.0 * boat->rotation.z, -kPi * 0.5, kPi * 0.5));
      rotateHand(3, -55.0 * kRad + elapsed_ * kPi / 21600.0);
      rotateHand(4, 60.0 * kRad + elapsed_ * kPi / 1800.0);
      rotateHand(5, elapsed_ * kPi / 30.0);
      const auto& portForearm = arms_[1].lower;
      for (size_t j = static_cast<size_t>(watchVertStart_); j + 2 < instBasePos_.size(); j += 3) {
        const bool isHand = (static_cast<int>(j) >= instHands_[3].start && static_cast<int>(j) < instHands_[5].start + 12);
        const float* src = isHand ? posAttr->f32.data() : instBasePos_.data();
        Vector3 p(src[j], src[j + 1], src[j + 2]);
        p.applyQuaternion(portForearm->quaternion).add(portForearm->position);
        posAttr->f32[j + 0] = static_cast<float>(p.x);
        posAttr->f32[j + 1] = static_cast<float>(p.y);
        posAttr->f32[j + 2] = static_cast<float>(p.z);
      }
      posAttr->needsUpdate();
    }
  }
}

Vector3 LaunchSim::skipperHeadWorld() const {
  return head_->position.clone().applyQuaternion(boat->quaternion).add(boat->position);
}

Vector3 LaunchSim::propellerHubWorld() const {
  return prop_->position.clone().applyQuaternion(boat->quaternion).add(boat->position);
}

// ---------------------------------------------------------------------------
// KayakSim (`paddler.js` + `kayak.js` hydrodynamics & exact 2-bone arm IK)
// ---------------------------------------------------------------------------

KayakSim::KayakSim(const UniformPtr& sunDir) {
  boat = make<Group>();
  boat->name = "Sierra creek kayak";
  uSunDir_ = sunDir ? sunDir : uniform(Vector3(0.33, 0.48, 0.81).normalize());
  mat_ = makePaddlerMaterial(uSunDir_);
  buildGeometry();
}

void KayakSim::buildGeometry() {
  // ---- 2.76 m orange Sierra creek/touring kayak (`creekBoat` in paddler.js:191-289) ----
  SurfaceBuilder shell;
  auto kBeam = [](double z) { return 0.342 * std::pow(std::max(0.00008, 1.0 - std::pow(z / 1.38, 2.0)), 0.72) * (1.0 - 0.045 * z); };
  auto kRail = [](double z) { return 0.064 + 0.033 * z + 0.127 * std::pow(std::abs(z / 1.38), 3.75); };
  auto kCap = [](double z) { return 0.057 + 0.071 * std::exp(-std::pow(z - 0.325, 2.0) * 3.5); };
  auto kDeck = [&](double x, double z) {
    const double u = std::abs(x) / kBeam(z);
    const double channel = 0.011 * std::exp(-std::pow(u - 0.61, 2.0) * 124.0) * smoothv(0.45, 0.74, std::abs(z));
    return kRail(z) + kCap(z) * std::sqrt(std::max(0.0, 1.0 - std::pow(u, 2.55))) - channel;
  };

  shell.grid(52, 80, [&](double u, double t, int) -> SurfaceVertex {
    const double z = (t * 2.0 - 1.0) * 1.38, a = kTau * u;
    const double x = -kBeam(z) * curvePow(std::sin(a), 0.91), up = std::cos(a);
    const double y = up >= 0.0 ? kDeck(x, z)
                               : kRail(z) - (0.109 + 0.104 * std::sqrt(std::max(0.0, 1.0 - std::pow(z / 1.38, 2.0)))) * std::pow(-up, 0.61);
    const double k = clampv((std::abs(z + 0.10) - 0.32) * 4.0 + 0.36 + std::abs(x), 0.4, 1.0);
    const uint32_t stripe = up < -0.17 ? 0xab2f12 : (up < -0.04 ? 0x472725 : (up < 0.09 ? 0xffa02b : 0xf36218));
    return {x, y, z, stripe, 4.382, 0.94 * k * (0.93 + 0.052 * std::cos(28.0 * z - 5.0 * x) + 0.045 * std::sin(42.0 * x + 35.0 * z))};
  });
  for (double end : {-1.0, 1.0}) {
    const double z = end * 1.37;
    shell.oval(0xd9400e, 0, kRail(z) - 0.019, z, 0.048, 0.089, 0.024, 0.42);
    shell.oval(0x52291e, 0, kRail(z) - 0.024, z, 0.049, 0.025, 0.031, 0.43);
  }
  auto addDecal = [&](double z0, double z1, double x0, double x1, double w, uint32_t paint) {
    shell.grid(1, 8, [&](double u, double t, int) -> SurfaceVertex {
      const double x = x0 + (x1 - x0) * t + (u - 0.5) * w, z = z0 + (z1 - z0) * t;
      return {x, kDeck(x, z) + 0.003, z, paint, 0.36, 1.0};
    }, false, z1 > z0);
  };
  for (double side : {-1.0, 1.0}) {
    for (double end : {-1.0, 1.0}) {
      const double start = end > 0.0 ? 0.55 : 0.61;
      for (const auto& [off, paint, w] : std::array<std::tuple<double, uint32_t, double>, 3>{{{0.0, 0xc93010, 0.031}, {0.043, 0xff9b32, 0.016}, {0.063, 0xfbc969, 0.006}}}) {
        shell.grid(1, 20, [&](double u, double t, int) -> SurfaceVertex {
          const double z = end * (start + 0.705 * t);
          const double x = side * (kBeam(z) * (0.82 - 0.17 * t) - off * (1.0 - 0.55 * t) + w * (u - 0.5));
          return {x, kDeck(x, z) + 0.004, z, paint, 0.35, 1.0};
        }, false, end == side);
      }
      std::vector<Vector3> line;
      for (int i = 0; i <= 9; i++) {
        const double z = end * (0.65 + i * 0.066), x = side * kBeam(z) * 0.87;
        line.emplace_back(x, kDeck(x, z) + 0.003, z);
      }
      shell.tube(0xa52a0b, 0.006, line, 0.33);
      std::vector<Vector3> grip;
      const double gx[4] = {0.094, 0.065, 0.036, 0.0};
      for (int i = 0; i < 4; i++) {
        const double z = end * (1.115 + 0.024 * i);
        grip.emplace_back(side * gx[i], kDeck(gx[i], z) + (i == 0 ? 0.01 : 0.04), z);
      }
      shell.tube(kBlack, 0.0145, grip, 0.41);
    }
    std::vector<Vector3> cord;
    for (int j = 0; j <= 12; j++) {
      const double z = -0.64 - 0.38 * j / 12.0, x = side * (0.162 - 0.286 * j / 12.0);
      const double lift = smoothv(0.218, 0.119, std::hypot(x, z + 0.84));
      const double y = kDeck(x, z) + 0.012;
      cord.emplace_back(x, y + (0.177 - y) * lift + (side > 0.0 ? 0.009 : 0.0), z);
    }
    shell.tube(kRubber, 0.0054, cord, 0.5);
    addDecal(0.81, 0.925, 0.094 * side, 0.008 * side, 0.021, kLight);
    addDecal(0.814, 0.88, 0.054 * side, 0.007 * side, 0.018, kRubber);
  }
  // Dry storage hatch + raised cockpit coaming + wrinkled neoprene spray skirt
  const double hatch = -0.84;
  shell.rings(kRubber, {{0.092, 0.12, 0.122, hatch}, {0.153, 0.125, 0.124, hatch}, {0.164, 0.111, 0.112, hatch}, {0.158, 0.098, 0.098, hatch}, {0.158, 0.001, 0.001, hatch}}, 0.59, 0.98, 28);
  shell.oval(0x374247, 0, 0.158, hatch, 0.091, 0.009, 0.091);
  auto rimPt = [](double a, double r = 1.0) -> Vector3 { return {0.273 * std::sin(a) * r, 0.213 + 0.019 * std::cos(a), -0.082 + 0.47 * std::cos(a) * r}; };
  std::vector<Vector3> edge;
  for (int i = 0; i < 32; i++) edge.push_back(rimPt(i * kTau / 32.0));
  shell.grid(44, 4, [&](double u, double t, int) -> SurfaceVertex {
    const Vector3 p = rimPt(u * kTau, 1.0 + 0.069 * std::pow(1.0 - t, 2.0));
    const double base = kDeck(p.x, p.z) - 0.009;
    return {p.x, base + (p.y - base) * t, p.z, t > 0.7 ? kBlack : 0xb43514, 0.39, 0.9 - t * 0.48};
  });
  shell.tube(kBlack, 0.024, edge, 0.55, true);
  shell.grid(48, 11, [&](double u, double t, int) -> SurfaceVertex {
    const double a = kTau * u;
    const Vector3 p = rimPt(a, 1.0 - t);
    const double wrinkle = (std::sin(a * 28.0 + t * 1.5) + 0.6 * std::sin(a * 17.0 - 3.0 * t)) * std::sin(kPi * t);
    return {p.x + 0.148 * std::sin(a) * t, p.y + 0.015 + 0.013 * t + 0.087 * std::pow(t, 4.0) + 0.007 * wrinkle,
            p.z + (0.113 * std::cos(a) - 0.087) * t, 0x272e31, 0.71, 0.71 + 0.18 * wrinkle};
  });
  shell.tube(kRed, 0.011, {{-0.041, 0.231, 0.361}, {-0.03, 0.246, 0.451}, {0.028, 0.246, 0.451}, {0.04, 0.23, 0.37}});
  shell.buildMesh(boat, mat_, "Sierra 2.76 molded shell and rigging", true);

  // ---- Torso: teal dry top + red sculpted rescue PFD + belts + straps + collar (`paddler.js:293-368`) ----
  SurfaceBuilder coat;
  auto cuff = [](double a, double t, int) { return 0.004 * std::cos(16.0 * a + 0.5 * std::sin(23.0 * t)) * std::sin(kPi * t) + 0.003 * std::cos(34.0 * t + 5.0 * a); };
  coat.rings(kCoat, {
      {0.016, 0.108, 0.12, 0, 0.42}, {0.058, 0.148, 0.115, 0, 0.54}, {0.088, 0.164, 0.118, 0, 0.82},
      {0.104, 0.152, 0.11, 0, 0.65}, {0.148, 0.167, 0.104}, {0.202, 0.15, 0.111},
      {0.301, 0.165, 0.125}, {0.37, 0.19, 0.125}, {0.407, 0.213, 0.119}, {0.449, 0.221, 0.1},
      {0.468, 0.209, 0.085}, {0.483, 0.162, 0.072}, {0.501, 0.106, 0.064}, {0.513, 0.065, 0.052},
  }, 0.72, 0.86, 28, cuff);
  const std::vector<std::array<double, 3>> pfd = {
      {0.142, 0.129, 0.107}, {0.157, 0.164, 0.132}, {0.182, 0.171, 0.141}, {0.248, 0.179, 0.154},
      {0.321, 0.166, 0.162}, {0.378, 0.139, 0.158}, {0.414, 0.133, 0.151}, {0.447, 0.12, 0.134},
      {0.464, 0.105, 0.096}, {0.468, 0.065, 0.078},
  };
  std::vector<RingRow> pfdBase;
  for (const auto& pr : pfd) pfdBase.push_back({pr[0], pr[1] + 0.009, pr[2] + 0.006, 0, 0.78});
  coat.rings(kRubber, pfdBase, 0.72, 0.72);
  for (double dir : {-1.0, 1.0}) {
    coat.grid(26, static_cast<int>(pfd.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const auto& pr = pfd[static_cast<size_t>(j)];
      const double a = (u - 0.5) * 2.31, b = std::pow(std::max(0.0, std::cos(a)), 0.74);
      const double shade = 0.91 + 0.11 * b - 0.22 * std::pow(std::abs(2.0 * t - 1.0), 6.0);
      const double groove = 0.007 * std::cos(a * 8.0 - 1.2 * t) * std::sin(kPi * t);
      return {curvePow(std::sin(a), 0.81) * (pr[1] + 0.013), pr[0], dir * (pr[2] + 0.015 + groove) * b,
              (t < 0.14 || t > 0.84) ? kTrim : kRed, 0.67, shade};
    }, false, dir < 0.0);
  }
  for (const auto& [y, w] : std::array<std::pair<double, double>, 2>{{{0.171, 0.041}, {0.235, 0.027}}}) {
    const double a = y > 0.2 ? 0.198 : 0.192, b = y > 0.2 ? 0.182 : 0.169;
    coat.rings(kWebbing, {{y - w * 0.53, a - 0.016, b - 0.011}, {y - w * 0.43, a, b}, {y + w * 0.4, a + 0.002, b + 0.003}, {y + w * 0.53, a - 0.008, b - 0.004}}, 0.65, 0.74);
    coat.pad(kBlack, 0, y, b + 0.002, 0.095, w + 0.014, 0.022);
  }
  for (double s : {-1.0, 1.0}) {
    coat.tube(kBlack, 0.011, {{s * 0.082, 0.369, -0.162}, {s * 0.103, 0.458, -0.128}, {s * 0.108, 0.499, -0.02}, {s * 0.11, 0.488, 0.082}, {s * 0.102, 0.406, 0.156}, {s * 0.082, 0.35, 0.174}});
    coat.pad(kLight, s * 0.021, 0.321, -0.197, 0.058, 0.011, 0.005, 0.4, s * 0.57);
  }
  coat.pad(kTrim, 0, 0.316, -0.163, 0.164, 0.15, 0.047, 0.8);
  coat.pad(kGold, 0.028, 0.381, 0.179, 0.019, 0.064, 0.018, 0.43, -0.2);
  coat.rings(kDark, {{0.45, 0.098, 0.091}, {0.49, 0.091, 0.083}, {0.511, 0.097, 0.092}, {0.519, 0.085, 0.08}}, 0.6);
  coat.rings(0x986042, {{0.488, 0.066, 0.066}, {0.56, 0.062, 0.068}, {0.634, 0.078, 0.078}}, 0.58);
  body_ = coat.buildMesh(boat, mat_, "Dry top and rescue vest", false);
  body_->position.set(0.0, 0.162, -0.177);

  // ---- Head, polarized eyewear & gold river helmet (`paddler.js:370-442`) ----
  SurfaceBuilder face;
  face.rings(0xb27654, {
      {-0.095, 0.013, 0.021, 0.07, 0.27}, {-0.089, 0.036, 0.047, 0.058, 0.35}, {-0.076, 0.058, 0.069, 0.04, 0.46},
      {-0.064, 0.068, 0.076, 0.033, 0.57}, {-0.052, 0.071, 0.084, 0.026, 0.69}, {-0.032, 0.077, 0.086, 0.022, 0.89},
      {-0.017, 0.083, 0.094, 0.015, 0.97}, {0.003, 0.083, 0.094, 0.014}, {0.046, 0.084, 0.096, 0.01},
      {0.085, 0.081, 0.087}, {0.112, 0.055, 0.079}, {0.122, 0.01, 0.025},
  }, 0.57, 0.87, 22);
  face.rings(0xb67955, {{-0.039, 0.004, 0.005, 0.111, 0.62}, {-0.027, 0.013, 0.014, 0.117}, {0.008, 0.009, 0.009, 0.107}}, 0.53);
  for (double side : {-1.0, 1.0}) {
    face.oval(0x9f6147, side * 0.083, -0.013, 0.005, 0.014, 0.031, 0.021);
    face.tube(kBlack, 0.008, {{0.091 * side, 0.022, 0.051}, {0.085 * side, -0.032, 0.042}, {0.064 * side, -0.081, 0.034}, {0.0, -0.097, 0.033}});
    face.grid(14, 6, [&](double u, double v, int) -> SurfaceVertex {
      const double x = 0.008 + 0.081 * u - 0.004 * std::sin(kPi * v);
      const double y = 0.013 + 0.007 * u + (v - 0.5) * (0.055 - 0.013 * u) * (0.84 + 0.16 * std::sin(kPi * u));
      const double z = 0.124 - 0.045 * std::pow(u, 2.2) - 0.006 * std::pow(2.0 * v - 1.0, 2.0);
      const bool frame = (u < 0.09 || u > 0.9 || v < 0.2 || v > 0.88);
      return {side * x, y, z, frame ? kBlack : (v < 0.55 ? 0x204a51 : 0x3a7590), frame ? 0.37 : 0.2, 1.0};
    }, false, side < 0.0);
  }
  face.rings(kBlack, {{0.001, 0.088, 0.108, -0.013}, {0.023, 0.099, 0.116, -0.012}, {0.057, 0.097, 0.103, -0.009}, {0.112, 0.06, 0.067, -0.003}, {0.139, 0.023, 0.025}}, 0.56);
  auto hardShell = [](double a, double t, double offset = 0.0) -> Vector3 {
    const double b = t * kPi * 0.5;
    const double visor = std::pow(std::max(0.0, std::cos(a)), 4.0) * std::pow(1.0 - t, 12.0);
    const double ridge = 0.005 * std::cos(6.0 * a) * std::sin(2.0 * b);
    const double r = std::pow(std::max(0.0, 1.0 - std::pow(std::sin(b), 2.64)), 1.0 / 2.32);
    const double y = 0.016 + 0.126 * std::sin(b) + 0.026 * std::pow(1.0 - t, 1.5) * std::cos(a) - 0.008 * visor;
    return {std::sin(a) * r * (0.108 + offset + ridge), y + offset * std::sin(b),
            std::cos(a) * r * (0.128 + offset + ridge) - 0.007 + 0.047 * visor};
  };
  face.grid(44, 14, [&](double u, double t, int j) -> SurfaceVertex {
    const double a = u * kTau;
    const Vector3 p = hardShell(a, t);
    return {p.x, p.y, p.z, j == 0 ? 0xc27e1a : kGold, 0.34, 0.94 + 0.06 * std::sin(5.0 * a) * std::sin(4.0 * t)};
  });
  std::vector<Vector3> hLip;
  for (int i = 0; i < 32; i++) hLip.push_back(hardShell(kTau * i / 32.0, 0.0));
  face.tube(kBlack, 0.0046, hLip, 0.43, true);
  head_ = face.buildMesh(boat, mat_, "Short-brim river helmet", false);

  // ---- Feathered Carbon-Weave Paddle + Gloved Hands (`paddler.js:476-529`) ----
  SurfaceBuilder pad;
  pad.rings(kWebbing, {{-0.652, 0.009, 0.009}, {-0.535, 0.014, 0.014}, {-0.513, 0.016, 0.016},
                       {0.513, 0.016, 0.016}, {0.535, 0.014, 0.014}, {0.652, 0.009, 0.009}}, 1.34, 1.0, 16);
  const std::vector<std::pair<double, double>> bladeShape = {
      {0.528, 0.009}, {0.569, 0.019}, {0.633, 0.05}, {0.707, 0.075}, {0.815, 0.086}, {0.91, 0.094},
      {0.986, 0.093}, {1.016, 0.088}, {1.034, 0.068}, {kPaddleHalf, 0.045}, {kPaddleHalf + 0.003, 0.001},
  };
  for (double side : {-1.0, 1.0}) {
    pad.grid(20, static_cast<int>(bladeShape.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const auto [d, w] = bladeShape[static_cast<size_t>(j)];
      const double a = u * kTau;
      const double x = std::sin(a) * w + 0.021 * std::sin(kPi * t);
      const double z = std::cos(a) * (0.0055 + 0.009 * (1.0 - t) + 0.006 * std::exp(-1400.0 * x * x)) +
                       0.012 * t * t - 0.014 * std::pow(x / 0.1, 2.0);
      const double th = side * 0.205;
      const uint32_t colHex = (j >= 9 || j < 2) ? 0x15242a : ((j == 8 || j == 3) ? 0xfbaa31 : 0xe27421);
      return {x * std::cos(th) + z * std::sin(th), side * d, z * std::cos(th) - x * std::sin(th), colHex, 4.27, 1.0 - 0.23 * t};
    }, true, side < 0.0);
    for (double y : {0.48, 0.509}) pad.rings(kLight, {{y * side - 0.004, 0.017, 0.017}, {y * side + 0.004, 0.017, 0.017}}, 0.46, 1.0, 12);
    // Neoprene gloved palm, curled fingers & thumb wrapped right around the shaft at ±grip
    const double gy = side * kPaddleGrip;
    pad.oval(kDark, -0.012, gy, -0.018, 0.043, 0.057, 0.036, 0.54);
    for (int i = 0; i < 4; i++) {
      const double k = gy + (i - 1.5) * 0.021;
      pad.tube(kBlack, 0.011, {{0.017, k, -0.03}, {0.028, k, -0.002}, {0.015, k, 0.021}, {-0.01, k, 0.023}, {-0.023, k, 0.006}}, 0.5);
    }
    pad.tube(kWebbing, 0.015, {{-0.022, gy - 0.041 * side, -0.026}, {-0.034, gy - 0.032 * side, 0.012},
                               {-0.01, gy - 0.02 * side, 0.032}, {0.023, gy + 0.01 * side, 0.007}}, 0.42, false, 7);
  }
  paddle_ = pad.buildMesh(boat, mat_, "Feathered carbon paddle and gloves", false);

  // ---- Ripstop Upper & Forearm Sleeves for 2-Bone Arm IK (`paddler.js:444-474`) ----
  auto buildSleeve = [&](bool upper) -> std::shared_ptr<Mesh> {
    SurfaceBuilder cloth;
    const std::vector<std::pair<double, double>> shape = upper
        ? std::vector<std::pair<double, double>>{
              {-0.079, 0.009}, {-0.064, 0.047}, {-0.043, 0.067}, {0.007, 0.081}, {0.055, 0.084}, {0.09, 0.084},
              {0.123, 0.081}, {0.145, 0.077}, {0.178, 0.076}, {0.218, 0.069}, {0.26, 0.068},
              {0.302, 0.063}, {0.327, 0.056}, {0.343, 0.043}, {0.353, 0.018}}
        : std::vector<std::pair<double, double>>{
              {-0.042, 0.016}, {-0.031, 0.044}, {0.0, 0.064}, {0.041, 0.067}, {0.084, 0.068},
              {0.129, 0.061}, {0.17, 0.06}, {0.208, 0.055}, {0.238, 0.053}, {0.249, 0.037}};
    cloth.grid(18, static_cast<int>(shape.size()) - 1, [&](double u, double t, int j) -> SurfaceVertex {
      const auto [y, r] = shape[static_cast<size_t>(j)];
      const double a = kTau * u;
      const double rib = 0.0023 * std::cos(7.0 * a - 6.0 * t) + 0.0021 * std::cos(39.0 * t + 2.0 * std::sin(a * 3.0));
      const double fold = 0.007 * std::sin(3.0 * a - 8.0 * t) * std::sin(t * kPi) + 0.004 * std::cos(2.0 * a + 14.0 * t);
      const bool panel = upper ? (y > 0.235 || std::cos(a) < -0.64) : (y < 0.067 || std::cos(a) < -0.21);
      uint32_t paint = panel ? kSeam : (upper ? kCoat : kSleeve);
      if (upper && y >= 0.138 && y <= 0.153) paint = (y <= 0.145) ? 0x9ab8b3 : kDark;
      return {std::sin(a) * (r + rib), y + fold, std::cos(a) * (r * 0.95 + rib), paint, upper ? 0.75 : 3.75, 0.94 + rib * 22.0 + 0.062 * std::cos(44.0 * t)};
    });
    if (!upper) {
      cloth.rings(kBlack, {{0.229, 0.046, 0.044}, {0.256, 0.042, 0.041}, {0.304, 0.039, 0.04}, {0.329, 0.032, 0.029}}, 0.48);
      cloth.rings(0x9e3f24, {{0.252, 0.045, 0.044}, {0.259, 0.044, 0.043}}, 0.47);
    }
    return cloth.buildMesh(boat, mat_, upper ? "Ripstop shoulder" : "Forearm and dry cuff", false);
  };
  arms_[0] = {buildSleeve(true), buildSleeve(false), 1.0};
  arms_[1] = {buildSleeve(true), buildSleeve(false), -1.0};
}

void KayakSim::reset(double x, double z, double yawRad, double speedMps, double waterY) {
  x_ = x;
  z_ = z;
  yaw_ = yawRad;
  speed_ = speedMps;
  steer_ = 0.0;
  turn_ = 0.0;
  heave_ = 0.0;
  phase_ = 0.83;
  elapsed_ = 0.0;
  wpIndex_ = 0;
  heaveSpring_.reset(0.0);
  pitchSpring_.reset(0.0);
  rollSpring_.reset(0.0);
  boat->position.set(x_, waterY - 0.016, z_);
  boat->rotation.set(0.0, yaw_, 0.0, Euler::YXZ);
  animatePaddler(0.0, nullptr);
  boat->updateMatrixWorld(true);
}

void KayakSim::setWaypoints(std::vector<Waypoint> waypoints, bool loop) {
  waypoints_ = std::move(waypoints);
  loopWaypoints_ = loop;
  wpIndex_ = 0;
}

void KayakSim::setControls(double steer, double effort) {
  manualSteer_ = clampv(steer, -1.0, 1.0);
  manualEffort_ = clampv(effort, -1.0, 1.0);
}

void KayakSim::step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow) {
  dt = clampv(dt, 0.0, 0.08);
  const double oldX = x_, oldZ = z_;
  const FlowSample fl = flow ? flow(x_, z_) : FlowSample{};

  double cmdSteer = manualSteer_;
  double effort = manualEffort_;
  if (!waypoints_.empty()) {
    const auto [st, tgtSpd] = followWaypoints(waypoints_, loopWaypoints_, wpIndex_, x_, z_, yaw_, 5.5, 1.15);
    cmdSteer = st;
    // Target cruise speed ~2.4–3.6 m/s (calm touring cadence ~0.48 Hz!)
    effort = clampv((tgtSpd - 2.6) / 2.2, -0.35, 0.55);
  }
  steer_ = dampv(steer_, cmdSteer, 8.0, dt);

  // Real stroke-driven kayak forward surge (`kayak.js:328-348, 769, 779-781`)
  const double stroke = -std::cos(phase_ * 2.0);
  const double targetSpeed = effort < -0.5 ? 0.15 : (2.65 + 1.45 * effort);
  speed_ = dampv(speed_, targetSpeed, effort < -0.5 ? 3.4 : 1.85, dt) + dt * stroke * std::min(1.0, speed_ * 0.32) * 0.42;
  speed_ = std::max(0.0, speed_);

  const double rudder = -steer_ * (1.05 + 0.055 * speed_);
  turn_ = dampv(turn_, rudder, 6.4, dt);
  yaw_ = wrapAngle(yaw_ + turn_ * dt);

  const double drift = effort < -0.5 ? 0.22 : 0.65;
  x_ += dt * (speed_ * std::sin(yaw_) + drift * fl.vx);
  z_ += dt * (speed_ * std::cos(yaw_) + drift * fl.vz);

  // Authentic calm lake touring cadence (`kayak.js:779`: ~3.0 rad/s = 0.48 Hz = ~1 gentle dip/sec!)
  const double paceRadS = (2.82 + 0.115 * speed_ + 0.30 * effort) * clampv(0.24 + 0.31 * speed_, 0.30, 1.0);
  cadenceHz_ = paceRadS / kTau;
  phase_ += dt * paceRadS * (1.0 - 0.033 * std::cos(2.0 * phase_ + 0.42));
  elapsed_ += dt;

  // 7-station multi-probe kayak buoyancy (`kayak.js:788-832`)
  const double ahead = dt > 0.0 ? 0.13 : 0.0;
  const double lead = dt + ahead;
  const double predYaw = yaw_ + turn_ * ahead;
  const double s = std::sin(predYaw), c = std::cos(predYaw);
  const double vx = dt > 1e-6 ? (x_ - oldX) / dt : 0.0;
  const double vz = dt > 1e-6 ? (z_ - oldZ) / dt : 0.0;
  const double px = x_ + vx * ahead, pz = z_ + vz * ahead;
  auto surf = [&](double wx, double wz) { return surface ? surface(wx, wz, lead) : datumY; };
  const double a = 0.93, b = 0.46, r = 0.34;
  const double bow = surf(px + a * s, pz + a * c);
  const double stern = surf(px - a * s, pz - a * c);
  const double port = surf(px + r * c, pz - r * s);
  const double stbd = surf(px - r * c, pz + r * s);
  const double fore = surf(px + b * s, pz + b * c);
  const double aft = surf(px - b * s, pz - b * c);
  const double mid = surf(px, pz);

  const double mean = 0.24 * mid + 0.095 * (bow + stern) + 0.16 * (fore + aft) + 0.125 * (port + stbd);
  const double pitchTarget = clampv(std::atan((stern - bow) * 0.354 / a + (aft - fore) * 0.143 / b), -0.136, 0.185);
  const double high = std::max({stern - a * pitchTarget, bow + a * pitchTarget, aft - b * pitchTarget, fore + b * pitchTarget, mid});
  const double lift = (mean - datumY) + 0.39 * clampv(high - mean - 0.011, 0.0, 0.156);
  heave_ = heaveSpring_.step(heave_, lift, dt);

  const double waveRoll = 0.61 * std::atan((port - stbd) / (2.0 * r));
  const double rollTarget = clampv(waveRoll + 0.113 * steer_ + 0.017 * std::sin(phase_), -0.23, 0.23);

  const double nextPitch = pitchSpring_.step(boat->rotation.x, pitchTarget, dt);
  const double nextRoll = rollSpring_.step(boat->rotation.z, rollTarget, dt);
  boat->position.set(x_, datumY + heave_ - 0.016, z_);
  boat->rotation.set(nextPitch, yaw_, nextRoll, Euler::YXZ);

  animatePaddler(dt, surface);
  boat->updateMatrixWorld(true);

  state_.active = true;
  state_.motor = false;
  state_.x = boat->position.x;
  state_.y = boat->position.y;
  state_.z = boat->position.z;
  state_.yaw = yaw_;
  state_.pitch = nextPitch;
  state_.roll = nextRoll;
  state_.speed = speed_;
  state_.throttle = 0.0;
  state_.turnRate = turn_;
  state_.planingLift = 0.0;
  state_.elapsed = elapsed_;
}

void KayakSim::animatePaddler(double dt, const SurfaceSampler& surface) {
  // Exact upstream torso, head, shaft pose, 2-bone analytical arm IK & blade-water intersection (`paddler.js:581-671`)
  const double s = std::sin(phase_), c = std::cos(phase_), drive = s * s;
  body_->rotation.set(0.209 + 0.035 * std::cos(2.0 * phase_ - 0.36) - 0.38 * boat->rotation.x,
                      0.377 * std::cos(phase_ - 0.16),
                      0.086 * s + 0.058 * steer_ - 0.56 * boat->rotation.z, Euler::YXZ);
  head_->position.copy(Vector3(0.0, 0.596, 0.035).applyQuaternion(body_->quaternion).add(body_->position));
  head_->rotation.set(0.051 + 0.019 * c - 0.72 * boat->rotation.x,
                      0.064 * std::cos(phase_ - 0.39) - 0.22 * steer_,
                      0.021 * s - 0.81 * boat->rotation.z, Euler::YXZ);

  const double reach = 2.0 * s * c;
  paddle_->position.set(-s * (0.167 - 0.25 * c * c - 0.051 * reach),
                        0.554 - 0.062 * drive,
                        0.283 + 0.034 * c * c + 0.054 * reach);
  const double dy = 0.813 * s * (1.0 + 0.17 * c * c);
  const double dz = -c * (0.539 - 0.143 * drive + 0.394 * std::pow(drive, 4.0));
  const double dx = std::sqrt(std::max(1e-6, 1.0 - dy * dy - dz * dz));
  const Vector3 ay(dx, dy, dz);
  const Vector3 forward(0.0, 0.0, 1.0);
  Vector3 ax;
  ax.crossVectors(ay, forward).normalize();
  Vector3 az;
  az.crossVectors(ax, ay);
  paddle_->quaternion.copy(quatFromBasis(ax, ay, az));

  // Solve exact 2-bone arm IK onto the left (+0.37 m) and right (-0.37 m) paddle shaft grips!
  maxHandIkError_ = 0.0;
  for (ArmRig& rig : arms_) {
    const Vector3 handTarget = paddle_->position.clone().addScaledVector(ay, rig.side * kPaddleGrip);
    const Vector3 shoulder = Vector3(rig.side * 0.199, 0.43, 0.003).applyQuaternion(body_->quaternion).add(body_->position);
    Vector3 axisDir;
    axisDir.subVectors(handTarget, shoulder).normalize();
    const Vector3 bendPref(rig.side * 0.92, -0.94 + 0.08 * axisDir.y, -0.58);
    const TwoBoneIKResult ik = solveTwoBoneIK(shoulder, handTarget, kKayakUpperArm, kKayakForeArm, bendPref, rig.side, true);
    rig.upper->position.copy(ik.shoulder);
    rig.upper->quaternion.copy(ik.upperQuat);
    rig.fore->position.copy(ik.elbow);
    rig.fore->quaternion.copy(ik.lowerQuat);
    maxHandIkError_ = std::max(maxHandIkError_, ik.gripError);
  }

  // Exact intersection of working blade with live water surface -> feeds PDE wake impulses
  const int bSide = (ay.y > 0.0) ? -1 : 1;
  const Vector3 tip = paddle_->position.clone().addScaledVector(ay, kPaddleHalf * bSide)
                          .applyQuaternion(boat->quaternion)
                          .add(boat->position);
  const Vector3 center = paddle_->position.clone().applyQuaternion(boat->quaternion).add(boat->position);
  double bx = tip.x, bz = tip.z;
  double wy = surface ? surface(tip.x, tip.z, dt) : boat->position.y;
  for (int k = 0; k < 2; k++) {
    const double f = clampv((wy - tip.y) / std::max(0.01, center.y - tip.y), 0.0, 0.46);
    bx = tip.x + (center.x - tip.x) * f;
    bz = tip.z + (center.z - tip.z) * f;
    wy = surface ? surface(bx, bz, dt) : boat->position.y;
  }
  state_.bladeX = bx;
  state_.bladeY = wy;
  state_.bladeZ = bz;
  state_.bladeSide = bSide;
  state_.bladeWet = smoothv(0.002, 0.24, wy - tip.y);
}

// ---------------------------------------------------------------------------
// SailboatSim (Companion Classic Sailing Yacht)
// ---------------------------------------------------------------------------

SailboatSim::SailboatSim(const UniformPtr& sunDir, uint32_t hullHex, uint32_t stripeHex) {
  boat = make<Group>();
  boat->name = "Bugasee classic sailboat";
  MaterialPtr mat = makePaddlerMaterial(sunDir);

  SurfaceBuilder hull;
  auto sBeam = [](double z) {
    const double u = clampv(z / 3.25, -1.0, 1.0);
    return 1.15 * std::pow(std::max(0.0001, 1.0 - u * u), 0.62) * (1.0 - 0.14 * u);
  };
  hull.grid(36, 48, [&](double u, double t, int) -> SurfaceVertex {
    const double z = -3.25 + 6.5 * t;
    const double a = kTau * u;
    const double b = sBeam(z);
    const double sheer = 0.56 + 0.06 * z + 0.03 * z * z;
    const double x = -b * std::sin(a);
    const double up = std::cos(a);
    const double y = up >= 0.0 ? sheer + 0.08 * up : sheer - (0.98 + 0.15 * std::cos(z * 0.6)) * std::pow(-up, 0.68);
    const uint32_t colHex = up > 0.25 ? 0xc29864 : (up > -0.10 ? hullHex : (up > -0.22 ? stripeHex : 0x162635));
    return {x, y, z, colHex, up > 0.25 ? 0.58 : 0.28, 0.85 + 0.15 * std::max(0.0, up)};
  });
  // Cabin house + cockpit coaming + fin keel + aluminum mast
  hull.pad(0xf4f1e8, 0, 0.72, 0.35, 1.24, 0.42, 2.35, 0.35);
  hull.pad(0x283640, 0, 0.76, 0.38, 1.28, 0.16, 1.42, 0.22);
  hull.pad(0x6e3a21, 0, 0.62, -1.55, 1.18, 0.18, 1.65, 0.45);
  hull.rings(0xd4d9dc, {{0.88, 0.055, 0.055, 0.42}, {4.2, 0.048, 0.048, 0.42}, {7.4, 0.036, 0.036, 0.42}}, 0.32, 1.0, 14);
  hull.tube(0x889098, 0.006, {{0, 7.35, 0.42}, {0, 0.78, 3.15}}, 0.4);
  hull.tube(0x889098, 0.006, {{0, 7.35, 0.42}, {0, 0.65, -3.10}}, 0.4);
  // Jib sail
  hull.grid(1, 14, [&](double u, double t, int) -> SurfaceVertex {
    const double y = 0.92 + 5.95 * t;
    const double zLead = 3.05 - 2.60 * t;
    const double zTrail = 0.55 - 0.12 * t;
    const double z = zLead + (zTrail - zLead) * u;
    const double belly = std::sin(kPi * u) * std::sin(kPi * t) * 0.26 * (1.0 - 0.35 * t);
    return {belly, y, z, 0xf8f6ef, 0.78, 0.92 + 0.08 * t};
  }, false, false);
  hull.buildMesh(boat, mat, "Sailboat hull and mast", false);

  boomGroup_ = make<Group>();
  boomGroup_->position.set(0.0, 1.48, 0.42);
  boat->add(boomGroup_);

  SurfaceBuilder mainSail;
  mainSail.rings(0xd4d9dc, {{0.0, 0.04, 0.04, 0.0}, {0.0, 0.035, 0.035, -2.55}}, 0.34, 1.0, 10);
  mainSail.grid(10, 16, [&](double u, double t, int) -> SurfaceVertex {
    const double len = 2.48 * (1.0 - 0.88 * t);
    const double y = 0.04 + 5.75 * t;
    const double z = -u * len;
    const double belly = std::sin(kPi * u) * std::sin(kPi * t) * 0.34;
    return {belly, y, z, 0xfaf8f2, 0.78, 0.90 + 0.10 * t};
  }, false, false);
  mainSail.buildMesh(boomGroup_, mat, "Sailboat mainsail", false);

  SurfaceBuilder rud;
  rud.pad(0x743d27, 0.0, -0.45, -3.05, 0.06, 0.95, 0.42, 0.45);
  rudder_ = rud.buildMesh(boat, mat, "Sailboat rudder", false);
}

void SailboatSim::reset(double x, double z, double yawRad, double speedMps, double waterY) {
  x_ = x;
  z_ = z;
  yaw_ = yawRad;
  speed_ = speedMps;
  turn_ = 0.0;
  heave_ = 0.0;
  elapsed_ = 0.0;
  wpIndex_ = 0;
  heaveSpring_.reset(0.0);
  pitchSpring_.reset(0.0);
  rollSpring_.reset(0.0);
  boat->position.set(x_, waterY, z_);
  boat->rotation.set(0.0, yaw_, 0.0, Euler::YXZ);
  boat->updateMatrixWorld(true);
}

void SailboatSim::setWaypoints(std::vector<Waypoint> waypoints, bool loop) {
  waypoints_ = std::move(waypoints);
  loopWaypoints_ = loop;
  wpIndex_ = 0;
}

void SailboatSim::step(double dt, double datumY, const SurfaceSampler& surface, const FlowSampler& flow,
                       double windForce, double windDirX, double windDirZ) {
  dt = clampv(dt, 0.0, 0.08);
  const FlowSample fl = flow ? flow(x_, z_) : FlowSample{};
  double cmdSteer = 0.0, tgtSpd = speed_;
  if (!waypoints_.empty()) {
    const auto [st, sp] = followWaypoints(waypoints_, loopWaypoints_, wpIndex_, x_, z_, yaw_, 12.0, 0.75);
    cmdSteer = st;
    tgtSpd = sp;
  }
  speed_ = dampv(speed_, tgtSpd, 1.2, dt);
  turn_ = dampv(turn_, -cmdSteer * 0.35, 2.5, dt);
  yaw_ = wrapAngle(yaw_ + turn_ * dt);
  x_ += dt * (speed_ * std::sin(yaw_) + fl.vx * 0.25);
  z_ += dt * (speed_ * std::cos(yaw_) + fl.vz * 0.25);
  elapsed_ += dt;

  const double s = std::sin(yaw_), c = std::cos(yaw_);
  auto surf = [&](double wx, double wz) { return surface ? surface(wx, wz, dt) : datumY; };
  const double a = 2.4, r = 0.95;
  const double bow = surf(x_ + a * s, z_ + a * c), stern = surf(x_ - a * s, z_ - a * c);
  const double port = surf(x_ + r * c, z_ - r * s), stbd = surf(x_ - r * c, z_ + r * s);
  const double mid = surf(x_, z_);
  const double mean = 0.4 * mid + 0.15 * (bow + stern + port + stbd);
  heave_ = heaveSpring_.step(heave_, mean - datumY, dt);
  const double pitchTarget = clampv(std::atan((stern - bow) / (2.0 * a)) * 0.75, -0.12, 0.14);
  const double wLen = std::max(1e-4, std::hypot(windDirX, windDirZ));
  const double crossWind = (windDirX / wLen) * c - (windDirZ / wLen) * s;
  const double heelWind = clampv(crossWind * windForce * 0.16, -0.22, 0.22);
  const double rollTarget = clampv(0.55 * std::atan((port - stbd) / (2.0 * r)) + heelWind, -0.26, 0.26);

  boat->position.set(x_, datumY + heave_ - 0.08, z_);
  boat->rotation.set(pitchSpring_.step(boat->rotation.x, pitchTarget, dt), yaw_,
                     rollSpring_.step(boat->rotation.z, rollTarget, dt), Euler::YXZ);
  if (boomGroup_) boomGroup_->rotation.y = clampv(0.24 * sgnv(crossWind == 0.0 ? 1.0 : crossWind) + 0.04 * std::sin(elapsed_ * 0.9), -0.65, 0.65);
  if (rudder_) rudder_->rotation.y = clampv(-turn_ * 1.1, -0.45, 0.45);
  boat->updateMatrixWorld(true);

  state_.active = true;
  state_.motor = false;
  state_.x = boat->position.x;
  state_.y = boat->position.y;
  state_.z = boat->position.z;
  state_.yaw = yaw_;
  state_.pitch = boat->rotation.x;
  state_.roll = boat->rotation.z;
  state_.speed = speed_;
  state_.elapsed = elapsed_;
}

}  // namespace fs::sierra::boats
