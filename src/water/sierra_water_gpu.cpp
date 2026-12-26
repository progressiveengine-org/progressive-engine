// SPDX-License-Identifier: AGPL-3.0-only
// Origin: Sierra Water (spectrum.js, wake.js, wake-bed.js, foam.js, flow-map.js,
//         water.js, optics.js, lake-optics.js, caustics.js, shingle.js, snell.js,
//         waterline.js, dive.js, rain.js, stage.js)
#include "water/sierra_water_gpu.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <numeric>
#include <string>

#include "platform/glhost.h"
#include "platform/plat.h"

#if defined(__EMSCRIPTEN__) || defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif

namespace fs::sierra::gpu {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 6.28318530717958647692;
constexpr double kCutoff = 0.45;
constexpr double kPeriods[2] = {26.4, 5.82};

// Exact LCG matching world.js rand(seed)
struct SierraRng {
  uint32_t s = 1u;
  explicit SierraRng(uint32_t seed) : s(seed) {}
  double next() {
    s = (s * 1664525u + 1013904223u);
    return static_cast<double>(s) / 4294967296.0;
  }
};

double clamp01(double x) { return std::clamp(x, 0.0, 1.0); }

double smoothRange(double a, double b, double x) {
  const double t = clamp01((x - a) / std::max(1e-9, b - a));
  return t * t * (3.0 - 2.0 * t);
}

// Generate exact dual-band wave seeds (spectrum.js waveSeeds)
std::vector<float> buildWaveSeeds(int n, bool fromLake) {
  std::vector<float> data(static_cast<size_t>(n) * static_cast<size_t>(n) * 4u, 0.0f);
  SierraRng rng(3847103u);
  const double sign = fromLake ? -1.0 : 1.0;

  for (int band = 0; band < 2; band++) {
    const WaveBand& wb = kWaveBands[static_cast<size_t>(band)];
    const double step = wb.length / static_cast<double>(n);
    const double frequency = kTau / wb.length;
    const double kp = kTau / wb.peak;
    double slopeVariance = 0.0;

    for (int j = 0; j < n; j++) {
      for (int i = 0; i < n; i++) {
        const int x = spatialFrequency(i, n);
        const int z = spatialFrequency(j, n);
        const double m = std::hypot(static_cast<double>(x), static_cast<double>(z));
        if (m == 0.0 || m >= static_cast<double>(n) * kCutoff) continue;
        const double k = frequency * m;
        const double ca = sign * (std::cos(wb.heading) * static_cast<double>(z) +
                                  std::sin(wb.heading) * static_cast<double>(x)) / m;
        const double directional = windSpread(ca, k, band);
        const double taper = 1.0 - smoothRange(0.24, kCutoff, m / static_cast<double>(n));
        const double density = directional * taper * taper * std::exp(-1.28 * (kp / k) * (kp / k)) /
                               (k * k * k * k);
        const double u1 = std::max(1e-7, rng.next());
        const double amp = std::sqrt(-2.0 * std::log(u1) * density);
        const double phase = kTau * rng.next();
        const size_t idx = static_cast<size_t>(4 * (i + j * n) + 2 * band);
        data[idx] = static_cast<float>(amp * std::cos(phase));
        data[idx + 1] = static_cast<float>(amp * std::sin(phase));
        const double dx = std::sin(kTau * static_cast<double>(x) / static_cast<double>(n)) / step;
        const double dz = std::sin(kTau * static_cast<double>(z) / static_cast<double>(n)) / step;
        slopeVariance += 0.5 * amp * amp * (dx * dx + dz * dz);
      }
    }
    const double factor = (slopeVariance > 1e-12) ? (wb.rms / std::sqrt(slopeVariance)) : 0.0;
    for (size_t idx = static_cast<size_t>(band * 2); idx < data.size(); idx += 4u) {
      data[idx] = static_cast<float>(static_cast<double>(data[idx]) * factor);
      data[idx + 1] = static_cast<float>(static_cast<double>(data[idx + 1]) * factor);
    }
  }
  return data;
}

double computeSlopeCorrelation(const std::vector<float>& a, const std::vector<float>& b, int n, int band) {
  std::vector<double> d(static_cast<size_t>(n), 0.0);
  for (int i = 0; i < n; i++) {
    const double s = std::sin(kTau * static_cast<double>(spatialFrequency(i, n)) / static_cast<double>(n));
    d[static_cast<size_t>(i)] = s * s;
  }
  double aa = 0.0, ab = 0.0, bb = 0.0;
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const double w = d[static_cast<size_t>(i)] + d[static_cast<size_t>(j)];
      const size_t k = static_cast<size_t>(4 * (i + j * n) + 2 * band);
      const double ar = a[k], ai = a[k + 1];
      const double br = b[k], bi = b[k + 1];
      aa += w * (ar * ar + ai * ai);
      bb += w * (br * br + bi * bi);
      ab += w * (ar * br + ai * bi);
    }
  }
  return (aa * bb > 1e-24) ? ab / std::sqrt(aa * bb) : 0.0;
}

double spectrumGain(double back, double rho) {
  const double v = (1.0 - back) * (1.0 - back) + back * back + 2.0 * back * (1.0 - back) * rho;
  return 1.0 / std::sqrt(std::max(1e-6, v));
}

// Helper: create float or half-float render target for GPU simulation passes
RenderTargetPtr makeSimTarget(int w, int h, PixelFormat fmt, PixelType type,
                              Filter minF, Filter magF, Wrapping wrap,
                              bool generateMips = false, int colorCount = 1) {
  auto rt = std::make_shared<RenderTarget>(w, h, false, colorCount);
  rt->colorFormat = fmt;
  rt->colorType = type;
  rt->halfFloat = (type == PixelType::HalfFloat);
  rt->generateMipmaps = generateMips;
  for (int i = 0; i < colorCount; i++) {
    TexturePtr& tp = rt->textures[static_cast<size_t>(i)];
    tp->format = fmt;
    tp->type = type;
    tp->minFilter = minF;
    tp->magFilter = magF;
    tp->wrapS = wrap;
    tp->wrapT = wrap;
    tp->generateMipmaps = generateMips;
    tp->flipY = false;
  }
  return rt;
}

}  // namespace

// ===========================================================================
// 1. SpectralWaveSim (exact port of spectrum.js)
// ===========================================================================

void SpectralWaveSim::BuoyancyProbe::init(const std::vector<float>& seeds, int n) {
  size = n;
  // Select top ~896 energetic Band-0 modes (exact spectrum.js buoyancy() logic)
  struct Cand {
    size_t idx;
    double power;
  };
  std::vector<Cand> cands;
  cands.reserve(static_cast<size_t>(n) * static_cast<size_t>(n));
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const size_t idx = static_cast<size_t>(4 * (i + j * n));
      const double re = seeds[idx], im = seeds[idx + 1];
      const double p = re * re + im * im;
      if (p > 1e-12) cands.push_back({idx, p});
    }
  }
  const size_t keep = std::min<size_t>(896u, cands.size());
  std::partial_sort(cands.begin(), cands.begin() + static_cast<std::ptrdiff_t>(keep), cands.end(),
                    [](const Cand& a, const Cand& b) { return a.power > b.power; });
  cands.resize(keep);

  struct Mode {
    int x = 0, z = 0, r = 0;
    double a = 0.0, b = 0.0, c = 0.0, d = 0.0;
  };
  std::map<int, Mode> pairs;
  for (const Cand& cand : cands) {
    const int k = static_cast<int>(cand.idx / 4u);
    const int u = spatialFrequency(k % n, n);
    const int v = spatialFrequency(k / n, n);
    const int sgn = (v < 0 || (v == 0 && u < 0)) ? -1 : 1;
    const int x = sgn * u;
    const int z = sgn * v;
    const int key = z * (n + 1) + x;
    Mode& m = pairs[key];
    if (m.r == 0) {
      m.x = x;
      m.z = z;
      m.r = x * x + z * z;
    }
    const double re = seeds[cand.idx];
    const double im = seeds[cand.idx + 1];
    m.a += re;
    m.b += im;
    m.c += static_cast<double>(sgn) * im;
    m.d -= static_cast<double>(sgn) * re;
  }

  std::vector<Mode> modes;
  modes.reserve(pairs.size());
  limit = 1;
  for (const auto& kv : pairs) {
    modes.push_back(kv.second);
    limit = std::max(limit, std::max(std::abs(kv.second.x), std::abs(kv.second.z)));
  }
  std::sort(modes.begin(), modes.end(), [](const Mode& a, const Mode& b) { return a.r < b.r; });

  shells.clear();
  coeff.assign(modes.size() * 4u, 0.0);
  rotated.assign(modes.size() * 2u, 0.0);
  coords.assign(modes.size() * 2u, 0u);
  for (size_t j = 0; j < modes.size(); j++) {
    const Mode& m = modes[j];
    if (shells.empty() || shells.back().r != m.r) {
      shells.push_back({m.r, dispersion(std::sqrt(static_cast<double>(m.r)) * kTau / kPeriods[0]), 0});
    }
    shells.back().end = 2u * j + 2u;
    coeff[4u * j + 0] = m.a;
    coeff[4u * j + 1] = m.b;
    coeff[4u * j + 2] = m.c;
    coeff[4u * j + 3] = m.d;
    coords[2u * j + 0] = static_cast<uint16_t>(2 * (m.x + limit));
    coords[2u * j + 1] = static_cast<uint16_t>(2 * (m.z + limit));
  }

  ex.assign(static_cast<size_t>(4 * limit + 2), 0.0);
  ez.assign(static_cast<size_t>(4 * limit + 2), 0.0);
  filter.assign(static_cast<size_t>(limit + 1), 1.0);
  derivative.assign(static_cast<size_t>(4 * limit + 2), 0.0);
  for (int j = 1; j <= limit; j++) {
    const double a = kPi * static_cast<double>(j) / static_cast<double>(n);
    const double s = std::sin(a) / a;
    filter[static_cast<size_t>(j)] = s * s;
    const double d = std::sin(2.0 * a) * static_cast<double>(n) / kPeriods[0];
    derivative[static_cast<size_t>(2 * (limit + j))] = d;
    derivative[static_cast<size_t>(2 * (limit - j))] = -d;
  }
  prevTime = -1e9;
}

double SpectralWaveSim::BuoyancyProbe::eval(double x, double z, double time, Vector2* slopeOut) const {
  if (rotated.empty()) {
    if (slopeOut) slopeOut->set(0.0, 0.0);
    return 0.0;
  }
  if (prevTime != time) {
    prevTime = time;
    size_t i = 0;
    for (const Shell& sh : shells) {
      const double c = std::cos(sh.omega * time);
      const double s = std::sin(sh.omega * time);
      for (; i < sh.end; i += 2u) {
        rotated[i] = coeff[2u * i] * c + coeff[2u * i + 1u] * s;
        rotated[i + 1u] = coeff[2u * i + 2u] * c + coeff[2u * i + 3u] * s;
      }
    }
  }
  auto fillAxis = [&](std::vector<double>& out, double pos, bool filtered) {
    const double theta = kTau * (pos / kPeriods[0] - 0.5 / static_cast<double>(size));
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    const int mid = 2 * limit;
    double re = 1.0, im = 0.0;
    out[static_cast<size_t>(mid)] = 1.0;
    out[static_cast<size_t>(mid + 1)] = 0.0;
    for (int i = 2; i <= mid; i += 2) {
      const double nr = re * c - im * s;
      im = re * s + im * c;
      re = nr;
      const double scale = filtered ? filter[static_cast<size_t>(i >> 1)] : 1.0;
      out[static_cast<size_t>(mid + i)] = re * scale;
      out[static_cast<size_t>(mid - i)] = re * scale;
      out[static_cast<size_t>(mid + i + 1)] = im * scale;
      out[static_cast<size_t>(mid - i + 1)] = -im * scale;
    }
  };
  const bool wantSlope = (slopeOut != nullptr);
  fillAxis(ex, x, wantSlope);
  fillAxis(ez, z, wantSlope);

  double sum = 0.0;
  if (wantSlope) {
    double dx = 0.0, dz = 0.0;
    for (size_t i = 0; i < rotated.size(); i += 2u) {
      const size_t j = coords[i];
      const size_t k = coords[i + 1u];
      const double a = ex[j], b = ex[j + 1u];
      const double c = ez[k], d = ez[k + 1u];
      const double re = a * c - b * d;
      const double im = a * d + b * c;
      sum += rotated[i] * re - rotated[i + 1u] * im;
      const double dh = -rotated[i] * im - rotated[i + 1u] * re;
      dx += dh * derivative[j];
      dz += dh * derivative[k];
    }
    slopeOut->set(dx, dz);
    return sum;
  }
  for (size_t i = 0; i < rotated.size(); i += 2u) {
    const size_t j = coords[i];
    const size_t k = coords[i + 1u];
    const double a = ex[j], b = ex[j + 1u];
    const double c = ez[k], d = ez[k + 1u];
    sum += rotated[i] * (a * c - b * d) - rotated[i + 1u] * (a * d + b * c);
  }
  return sum;
}

SpectralWaveSim::SpectralWaveSim(int size) : size_(size == 64 ? 64 : 128) {
  seedsForward_ = buildWaveSeeds(size_, false);
  seedsReverse_ = buildWaveSeeds(size_, true);
  rho_[0] = computeSlopeCorrelation(seedsForward_, seedsReverse_, size_, 0);
  rho_[1] = computeSlopeCorrelation(seedsForward_, seedsReverse_, size_, 1);
  probeForward_.init(seedsForward_, size_);
  probeReverse_.init(seedsReverse_, size_);

  initTex_ = dataTextureFloat(seedsForward_, size_, size_, PixelFormat::RGBA);
  initTex_->minFilter = Filter::Nearest;
  initTex_->magFilter = Filter::Nearest;
  initTex_->wrapS = Wrapping::Repeat;
  initTex_->wrapT = Wrapping::Repeat;
  initTex_->generateMipmaps = false;

  reverseTex_ = dataTextureFloat(seedsReverse_, size_, size_, PixelFormat::RGBA);
  reverseTex_->minFilter = Filter::Nearest;
  reverseTex_->magFilter = Filter::Nearest;
  reverseTex_->wrapS = Wrapping::Repeat;
  reverseTex_->wrapT = Wrapping::Repeat;
  reverseTex_->generateMipmaps = false;

  // Scratch targets stay in RG32F so butterflies lose zero precision;
  // result rounds once to linear-filterable RG16F; gradients are mipmapped RGBA16F.
  scratchA_ = makeSimTarget(size_, size_, PixelFormat::RG, PixelType::Float,
                            Filter::Nearest, Filter::Nearest, Wrapping::Repeat, false, 1);
  scratchB_ = makeSimTarget(size_, size_, PixelFormat::RG, PixelType::Float,
                            Filter::Nearest, Filter::Nearest, Wrapping::Repeat, false, 1);
  result_ = makeSimTarget(size_, size_, PixelFormat::RG, PixelType::HalfFloat,
                          Filter::Linear, Filter::Linear, Wrapping::Repeat, false, 1);
  gradients_ = makeSimTarget(size_, size_, PixelFormat::RGBA, PixelType::HalfFloat,
                             Filter::LinearMipmapLinear, Filter::Linear, Wrapping::Repeat, true, 1);
  gradients_->texture->anisotropy = 4;

  uSeed_ = uniform(initTex_);
  uLake_ = uniform(reverseTex_);
  uBlend_ = uniform(Vector3(0.0, 1.0, 1.0));
  uClock_ = uniform(0.0);
  uInputMap_ = uniform(TexturePtr(nullptr));
  uVertical_ = uniform(false);
  uLengthPair_ = uniform(Vector2(kPeriods[0], kPeriods[1]));
  uSubsize_ = uniform(2);

  const std::string header =
      "const int n = " + std::to_string(size_) + ";\n"
      "const float tau = 6.283185307179586;\n"
      "uniform highp sampler2D seed;\n"
      "uniform highp sampler2D inputMap;\n"
      "uniform float clock;\n"
      "uniform vec2 lengthPair;\n"
      "uniform int subsize;\n"
      "uniform bool vertical;\n";

  const double cutoffSq = static_cast<double>(size_) * kCutoff * static_cast<double>(size_) * kCutoff;
  const std::string advFrag = header +
      "uniform highp sampler2D lake;\n"
      "uniform vec3 blend;\n"
      "vec4 amplitude(ivec2 k) {\n"
      "  vec4 a = texelFetch(seed, k, 0);\n"
      "  if (blend.x > 0.0) a = mix(a, texelFetch(lake, k, 0), blend.x) * blend.yyzz;\n"
      "  return a;\n"
      "}\n"
      "void main() {\n"
      "  ivec2 uv0 = ivec2(gl_FragCoord.xy);\n"
      "  vec2 modes = vec2((uv0 + ivec2(n / 2)) % n - ivec2(n / 2));\n"
      "  if (dot(modes, modes) >= " + std::to_string(cutoffSq) + ") {\n"
      "    gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0);\n"
      "    return;\n"
      "  }\n"
      "  vec2 k = (tau * length(modes)) / lengthPair;\n"
      "  vec2 omega = sqrt(9.81 * k + 0.000074 * k * k * k);\n"
      "  vec4 a = amplitude(uv0);\n"
      "  vec4 b = amplitude((ivec2(n) - uv0) % n);\n"
      "  vec2 c = cos(omega * clock);\n"
      "  vec2 s = sin(omega * clock);\n"
      "  vec2 re = 0.5 * ((a.xz + b.xz) * c + (a.yw + b.yw) * s);\n"
      "  vec2 im = 0.5 * ((a.yw - b.yw) * c - (a.xz - b.xz) * s);\n"
      "  gl_FragColor = vec4(re.x - im.y, im.x + re.y, 0.0, 1.0);\n"
      "}\n";

  const std::string bflyFrag = header +
      "vec2 turn(vec2 x, vec2 w) {\n"
      "  return x * w.x + vec2(-x.y, x.x) * w.y;\n"
      "}\n"
      "void main() {\n"
      "  ivec2 p = ivec2(gl_FragCoord.xy);\n"
      "  int i = vertical ? p.y : p.x;\n"
      "  ivec2 axis = vertical ? ivec2(0, 1) : ivec2(1, 0);\n"
      "  if (subsize == 2) {\n"
      "    ivec2 a = vertical ? ivec2(p.x, i / 2) : ivec2(i / 2, p.y);\n"
      "    vec2 x = texelFetch(inputMap, a, 0).rg;\n"
      "    vec2 y = texelFetch(inputMap, a + axis * (n / 2), 0).rg;\n"
      "    gl_FragColor = vec4((i % 2 == 0) ? x + y : x - y, 0.0, 1.0);\n"
      "    return;\n"
      "  }\n"
      "  int mask = (subsize >> 2) - 1;\n"
      "  int j = ((i >> 2) & ~mask) | (i & mask);\n"
      "  ivec2 a = vertical ? ivec2(p.x, j) : ivec2(j, p.y);\n"
      "  ivec2 d = axis * (n / 4);\n"
      "  float phase = tau * float(i & (subsize - 1)) / float(subsize);\n"
      "  vec2 w = vec2(cos(phase), sin(phase));\n"
      "  vec2 w2 = vec2(w.x * w.x - w.y * w.y, 2.0 * w.x * w.y);\n"
      "  vec2 even = texelFetch(inputMap, a, 0).rg + turn(texelFetch(inputMap, a + 2 * d, 0).rg, w2);\n"
      "  vec2 odd  = texelFetch(inputMap, a + d, 0).rg + turn(texelFetch(inputMap, a + 3 * d, 0).rg, w2);\n"
      "  gl_FragColor = vec4(even + turn(odd, w), 0.0, 1.0);\n"
      "}\n";

  const std::string derivFrag = header +
      "vec2 h(ivec2 q) { return texelFetch(inputMap, (q + ivec2(n)) % n, 0).rg; }\n"
      "void main() {\n"
      "  ivec2 p = ivec2(gl_FragCoord.xy);\n"
      "  ivec2 d = ivec2(1, 0);\n"
      "  vec2 dx = h(p - d) - h(p + d);\n"
      "  vec2 dz = h(p - d.yx) - h(p + d.yx);\n"
      "  vec2 k = 1.1 * float(n) / lengthPair;\n"
      "  gl_FragColor = 0.5 + vec4(dx.x, dz.x, dx.y, dz.y) * k.xxyy;\n"
      "}\n";

  std::map<std::string, UniformPtr> commonU = {
      {"seed", uSeed_}, {"lake", uLake_}, {"blend", uBlend_}, {"clock", uClock_},
      {"inputMap", uInputMap_}, {"vertical", uVertical_}, {"lengthPair", uLengthPair_},
      {"subsize", uSubsize_},
  };
  matAdvance_ = shaderMaterial("", advFrag, commonU, {.depthWrite = false, .depthTest = false, .name = "sierra:fft_advance"});
  matButterfly_ = shaderMaterial("", bflyFrag, commonU, {.depthWrite = false, .depthTest = false, .name = "sierra:fft_butterfly"});
  matDerivatives_ = shaderMaterial("", derivFrag, commonU, {.depthWrite = false, .depthTest = false, .name = "sierra:fft_deriv"});
}

SpectralWaveSim::~SpectralWaveSim() { dispose(); }

void SpectralWaveSim::update(Renderer& renderer, double time, double back) {
  back = clamp01(back);
  if (!dirty_ && back == lastBack_ && time >= lastTime_ && (time - lastTime_) < 0.004) return;
  dirty_ = false;
  lastTime_ = time;
  lastBack_ = back;

  RenderTargetPtr prev = renderer.getRenderTarget();
  uClock_->value = time;
  uSeed_->value = (back >= 1.0) ? reverseTex_ : initTex_;
  uBlend_->value = Vector3(back >= 1.0 ? 0.0 : back,
                           spectrumGain(back, rho_[0]),
                           spectrumGain(back, rho_[1]));

  renderer.renderFullscreen(matAdvance_, scratchA_);
  RenderTargetPtr source = scratchA_;
  for (int axis = 0; axis < 2; axis++) {
    uVertical_->value = (axis != 0);
    for (int stride = (size_ == 128 ? 2 : 4); stride <= size_; stride *= 4) {
      uSubsize_->value = stride;
      uInputMap_->value = source->texture;
      RenderTargetPtr dest = (stride == size_ && axis == 1)
                                 ? result_
                                 : (source == scratchA_ ? scratchB_ : scratchA_);
      renderer.renderFullscreen(matButterfly_, dest);
      source = dest;
    }
  }
  uInputMap_->value = result_->texture;
  renderer.renderFullscreen(matDerivatives_, gradients_);
  renderer.setRenderTarget(prev);
}

double SpectralWaveSim::heightAt(double x, double z, double lead, double time,
                                 double back, Vector2* slopeOut) const {
  const double t = std::max(0.0, (time < 0.0 ? std::max(0.0, lastTime_) : time) + lead);
  const double b = (back < 0.0) ? lastBack_ : clamp01(back);
  if (b <= 1e-6) return probeForward_.eval(x, z, t, slopeOut);
  if (b >= 1.0 - 1e-6) return probeReverse_.eval(x, z, t, slopeOut);
  Vector2 sRev;
  const double a = probeForward_.eval(x, z, t, slopeOut);
  const double r = probeReverse_.eval(x, z, t, slopeOut ? &sRev : nullptr);
  const double g = spectrumGain(b, rho_[0]);
  if (slopeOut) {
    slopeOut->x = g * ((1.0 - b) * slopeOut->x + b * sRev.x);
    slopeOut->y = g * ((1.0 - b) * slopeOut->y + b * sRev.y);
  }
  return g * ((1.0 - b) * a + b * r);
}

SpectrumInspect SpectralWaveSim::inspect(Renderer& renderer) const {
  SpectrumInspect out;
  out.size = size_;
#if defined(FS_NATIVE_GL)
  if (!result_ || !result_->gpuFbo) return out;
  glFinish();
  GLint prevFbo = 0;
  glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
  glBindFramebuffer(GL_FRAMEBUFFER, result_->gpuFbo);
  std::vector<float> values(static_cast<size_t>(size_) * static_cast<size_t>(size_) * 4u, 0.0f);
  glReadPixels(0, 0, size_, size_, GL_RGBA, GL_FLOAT, values.data());
  out.glError = static_cast<uint32_t>(glGetError());
  glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
  (void)renderer;

  const int pts[5][2] = {{0, 0}, {13, 7}, {size_ - 5, size_ - 1}, {28, 32}, {26, 5}};
  for (int band = 0; band < 2; band++) {
    double power = 0.0;
    for (size_t i = static_cast<size_t>(band); i < values.size(); i += 4u) {
      power += static_cast<double>(values[i]) * static_cast<double>(values[i]);
    }
    out.rmsHeight[static_cast<size_t>(band)] = std::sqrt(power) / static_cast<double>(size_);
    double maxErr = 0.0;
    const double g = spectrumGain(lastBack_, rho_[static_cast<size_t>(band)]);
    for (const auto& pt : pts) {
      const int px = pt[0], pz = pt[1];
      double h = 0.0;
      for (int j = 0; j < size_; j++) {
        for (int i = 0; i < size_; i++) {
          const int fx = spatialFrequency(i, size_);
          const int fz = spatialFrequency(j, size_);
          const double k = kTau * std::hypot(static_cast<double>(fx), static_cast<double>(fz)) / kPeriods[band];
          const double phi = kTau * static_cast<double>(fx * px + fz * pz) / static_cast<double>(size_) -
                             dispersion(k) * std::max(0.0, lastTime_);
          const size_t m = static_cast<size_t>(4 * (i + j * size_) + 2 * band);
          const double re = (1.0 - lastBack_) * seedsForward_[m] + lastBack_ * seedsReverse_[m];
          const double im = (1.0 - lastBack_) * seedsForward_[m + 1] + lastBack_ * seedsReverse_[m + 1];
          h += re * std::cos(phi) - im * std::sin(phi);
        }
      }
      h *= g;
      const double gpuVal = static_cast<double>(values[static_cast<size_t>(4 * (px + pz * size_) + band)]);
      maxErr = std::max(maxErr, std::fabs(h - gpuVal));
    }
    out.maxDftError[static_cast<size_t>(band)] = maxErr;
  }

  double sumSq = 0.0, maxDiff = 0.0;
  int count = 0;
  for (int j = 0; j < size_; j += 5) {
    for (int i = 0; i < size_; i += 5) {
      const double x = (static_cast<double>(i) + 0.5) * kPeriods[0] / static_cast<double>(size_);
      const double z = (static_cast<double>(j) + 0.5) * kPeriods[0] / static_cast<double>(size_);
      const double d = heightAt(x, z) - static_cast<double>(values[static_cast<size_t>(4 * (i + j * size_))]);
      sumSq += d * d;
      maxDiff = std::max(maxDiff, std::fabs(d));
      count++;
    }
  }
  out.buoyancyRmse = count > 0 ? std::sqrt(sumSq / static_cast<double>(count)) : 0.0;
  out.buoyancyMax = maxDiff;
#else
  (void)renderer;
#endif
  return out;
}

void SpectralWaveSim::dispose() {
  if (scratchA_) scratchA_->dispose();
  if (scratchB_) scratchB_->dispose();
  if (result_) result_->dispose();
  if (gradients_) gradients_->dispose();
  if (initTex_) initTex_->dispose();
  if (reverseTex_) reverseTex_->dispose();
}

// ===========================================================================
// 2. WakeSolver (exact port of wake.js + wake-bed.js)
// ===========================================================================

WakeSolver::WakeSolver(bool motorCraft, int resolution)
    : motor_(motorCraft),
      n_(std::clamp(resolution, 128, 512)),
      extent_(motorCraft ? 38.4 : 22.5),
      cell_(extent_ / static_cast<double>(n_)) {
  auto makeWakeRT = [&]() {
    auto rt = std::make_shared<RenderTarget>(n_, n_, false, 2);
    rt->colorFormat = PixelFormat::RGBA;
    rt->colorType = PixelType::HalfFloat;
    rt->halfFloat = true;
    rt->textures[0]->format = PixelFormat::RGBA;
    rt->textures[0]->type = PixelType::HalfFloat;
    rt->textures[0]->minFilter = Filter::Linear;
    rt->textures[0]->magFilter = Filter::Linear;
    rt->textures[0]->wrapS = Wrapping::ClampToEdge;
    rt->textures[0]->wrapT = Wrapping::ClampToEdge;
    rt->textures[0]->generateMipmaps = false;
    rt->textures[0]->flipY = false;

    rt->textures[1]->format = PixelFormat::RG;
    rt->textures[1]->type = PixelType::HalfFloat;
    rt->textures[1]->minFilter = Filter::Linear;
    rt->textures[1]->magFilter = Filter::Linear;
    rt->textures[1]->wrapS = Wrapping::ClampToEdge;
    rt->textures[1]->wrapT = Wrapping::ClampToEdge;
    rt->textures[1]->generateMipmaps = false;
    rt->textures[1]->flipY = false;
    return rt;
  };
  targetA_ = makeWakeRT();
  targetB_ = makeWakeRT();

  bedData_.assign(static_cast<size_t>(kBedSize * kBedSize), 255u);
  wideBedData_.assign(static_cast<size_t>(kBedSize * kBedSize * 2), 255u);
  bedTex_ = dataTexture(bedData_, kBedSize, kBedSize, PixelFormat::Red);
  bedTex_->minFilter = Filter::Linear;
  bedTex_->magFilter = Filter::Linear;
  bedTex_->generateMipmaps = false;

  wideBedTex_ = dataTexture(wideBedData_, kBedSize, kBedSize, PixelFormat::RG);
  wideBedTex_->minFilter = Filter::Linear;
  wideBedTex_->magFilter = Filter::Linear;
  wideBedTex_->generateMipmaps = false;

  uPrior_ = uniform(targetA_->texture);
  uPriorDrift_ = uniform(targetA_->textures[1]);
  uShift_ = uniform(Vector2(0.0, 0.0));
  uPose_ = uniform(Vector4(0.0, 0.0, 0.0, 1.0));
  uStroke_ = uniform(Vector4(0.0, 0.0, 0.0, 0.0));
  uRelease_ = uniform(0.0);
  uFresh_ = uniform(true);
  uDx_ = uniform(cell_);
  uSpan_ = uniform(extent_);
  uC2_ = uniform(0.0);
  uMotor_ = uniform(motor_);
  uDrive_ = uniform(Vector4(0.0, 0.0, 0.0, 0.0));
  uFans_ = uniform(Vector2(1.0, 1.0));
  uBathymetry_ = uniform(bedTex_);
  uWideBed_ = uniform(wideBedTex_);
  uOrigin_ = uniform(Vector2(0.0, 0.0));
  uDispersion_ = uniform(Vector2(1.0, 1.0));
  uSpeedHead_ = uniform(0.0);
  uBoil_ = uniform(Vector2(0.0, 0.0));
  uWeight_ = uniform(Vector4(1.0, 1.0, 0.0, 0.0));
  uLongHop_ = uniform(Vector3(1.25, 0.0, 0.0));
  uTipTransfer_ = uniform(Vector2(1.0, 1.0));
  uSlopeStateMap_ = uniform(targetA_->texture);

  const std::string stepFrag = R"GLSL(
in vec2 vUv;
uniform highp sampler2D prior;
uniform highp sampler2D bathymetry;
uniform highp sampler2D wideBed;
uniform highp sampler2D priorDrift;
layout(location = 0) out highp vec4 outState;
layout(location = 1) out highp vec2 originOffset;
uniform vec2 origin, dispersion;
uniform float speedHead;
uniform vec4 weight;
uniform vec3 longHop;
uniform vec2 tipTransfer;
const float shortPart = 1.8 / (2.49 * 2.49);
uniform vec2 shift;
uniform vec4 pose, stroke;
uniform float dx, span, c2, release;
uniform bool fresh, motor;
uniform vec4 drive;
uniform vec2 boil;
uniform vec2 fans;

float pressure(vec2 q) {
  float r = dot(q, q);
  return (r - 1.0) * exp(-r);
}
float decodeDepth(float d) {
  return max(0.0, (255.0 * d - 32.0) / 64.0);
}
float column(vec2 p) {
  return decodeDepth(texture(bathymetry, p / 64.0).r);
}
vec2 wideColumn(vec2 p) {
  vec2 field = texture(wideBed, p / 64.0).rg;
  return vec2(decodeDepth(field.r), field.g);
}

void main() {
  originOffset = vec2(0.0);
  vec2 p = origin + (vUv - 0.5) * span;
  vec2 centre = motor ? wideColumn(p) : vec2(column(p), 1.0);
  float h = centre.x;
  if (h < 0.03) { outState = vec4(0.0); return; }
  vec2 uv0 = vUv + shift;
  vec4 state = vec4(0.0);
  vec4 nearH = vec4(0.0);
  float air = 0.0, spread = 0.0;
  vec2 broad = vec2(0.0);
  if (!fresh && max(abs(uv0.x - 0.5), abs(uv0.y - 0.5)) < 0.499) {
    vec2 d = vec2(dx / span, 0.0);
    state = texture(prior, uv0);
    vec4 r = texture(prior, uv0 + d);
    vec4 l = texture(prior, uv0 - d);
    vec4 t = texture(prior, uv0 + d.yx);
    vec4 b = texture(prior, uv0 - d.yx);
    nearH = vec4(r.x, l.x, t.x, b.x);
    if (motor) {
      spread = 0.01 * (r.y + l.y + t.y + b.y - 4.0 * state.y);
      if (h > 0.13 && centre.y > 0.9) {
        vec2 hop = longHop.xy;
        vec2 plus = wideColumn(p + hop);
        vec2 minus = wideColumn(p - hop);
        vec2 depth = vec2(plus.x, minus.x);
        vec2 face = 2.0 * h * depth / max(vec2(1e-4), h + depth);
        vec2 aperture = smoothstep(vec2(0.9), vec2(1.0), min(vec2(centre.y), vec2(plus.y, minus.y)));
        vec2 other = vec2(texture(prior, uv0 + hop / span).x, texture(prior, uv0 - hop / span).x);
        broad = longHop.z * aperture * smoothstep(vec2(0.26), vec2(1.54), face);
        spread += dot(broad, other - state.xx);
      }
    }
    air = 0.76 * state.b + 0.06 * (r.b + l.b + t.b + b.b);
  }
  float lap = dot(nearH, vec4(1.0)) - 4.0 * state.x;
  float rim = 1.0 - smoothstep(0.395, 0.498, max(abs(vUv.x - 0.5), abs(vUv.y - 0.5)));
  float flux = motor ? shortPart * lap : lap;
  if (h < 3.0) {
    vec2 d = vec2(dx, 0.0);
    vec4 other = vec4(column(p + d), column(p - d), column(p + d.yx), column(p - d.yx));
    other *= step(vec4(0.03), other);
    vec4 face = 2.0 * h * other / max(vec4(1e-4), h + other);
    vec4 conductance = min(vec4(1.0), tanh(dispersion.x * face) * dispersion.y);
    if (motor) {
      vec4 share = (1.0 - shortPart) * smoothstep(vec4(0.26), vec4(1.54), face);
      conductance = max(vec4(0.0), conductance - share);
    }
    flux = dot(conductance, nearH - vec4(state.x));
  }
  float shoal = 1.0 - smoothstep(0.46, 1.96, h);
  float wet = smoothstep(0.03, 0.16, h);
  float drag = 1.0 - smoothstep(0.13, 0.68, h);
  float velocity = (0.9855 - 0.007 * shoal - 0.096 * drag * drag) * state.y + c2 * flux + spread;
  vec2 r = (vUv - 0.5) * span - pose.xy;
  vec2 q = vec2(dot(r, vec2(pose.w, -pose.z)), dot(r, pose.zw));
  float foam = air * (motor ? 0.983 : 0.977);
  float energy = state.a, emergence = 0.0;
  vec2 departure = vec2(0.0);
  if (motor && abs(q.x) < 4.3 && q.y < 3.53 && q.y > -9.0) {
    float plane = smoothstep(0.43, 0.98, drive.y);
    float x = abs(q.x);
    float f2 = speedHead / max(h, 0.05);
    float critical = shoal / (1.0 + 5.0 * (f2 - 1.0) * (f2 - 1.0));
    float wash = shoal * smoothstep(0.9, 2.2, f2);
    float clearance = smoothstep(0.11, 0.91, h);
    float pressureLoad = drive.y * (1.2 - 0.32 * plane) * clearance;
    float y = q.y + 0.51 * plane;
    vec2 fore = vec2(q.x, q.y + 0.51 * weight.z - 1.17) / vec2(0.46, 0.72);
    vec2 transom = vec2(q.x, q.y + 1.76) / vec2(0.611, 0.46);
    float chine = 0.673 - 0.2 * max(0.0, y - 0.37) + 0.041 * min(0.0, y + 0.1);
    vec2 rail = vec2(x - chine, y - 0.47) / vec2(0.159, 0.73);
    vec2 screw = vec2(q.x, q.y + 2.28) / vec2(0.434, 0.63);
    float heel = 1.0 + drive.z * sign(q.x);
    float fan = q.x < 0.0 ? fans.x : fans.y;
    float railImpact = exp(-dot(rail, rail));
    float jet = exp(-dot(screw, screw));
    vec2 pulse = sin(drive.w * vec2(27.0, 12.6) + vec2(q.y * 6.5, -q.x * 11.0));
    float pulses = pulse.x + pulse.y;
    float forward = (dot(fore * fore, vec2(1.42, 0.58)) - 1.0) * exp(-dot(fore, fore));
    float aft = (dot(transom * transom, vec2(0.724, 1.276)) - 1.0) * exp(-dot(transom, transom));
    vec2 edge = rail * vec2(0.88827, 1.0);
    float dipole = mix(heel, fan, 0.63);
    float shoulder = (0.00215 * heel * (dot(edge * edge, vec2(1.89, 0.11)) - 1.0) +
                      0.0038 * dipole * edge.x) * exp(-dot(edge, edge));
    float head = speedHead / (speedHead + 2.82);
    velocity += (1.0 + 0.026 * critical + 0.106 * wash) * head * clearance *
                (0.00415 * weight.x * forward + 0.00385 * weight.y * aft + (0.82 + 0.47 * weight.z) * shoulder) +
                0.0019 * drive.x * dot(pulse, tipTransfer) * jet * clearance;

    vec2 footprint = vec2(q.x, q.y + 0.67) / vec2(0.59, 1.22);
    vec2 hop = vec2(dot(longHop.xy, vec2(pose.w, -pose.z)), dot(longHop.xy, pose.zw)) / vec2(0.59, 1.22);
    vec2 plus = footprint + hop, minus = footprint - hop;
    vec2 support = exp(-vec2(dot(plus, plus), dot(minus, minus)));
    float loadHead = exp(-dot(footprint, footprint));
    float curvature = dot(4.0 * footprint * footprint - 2.0, 1.0 / vec2(0.59 * 0.59, 1.22 * 1.22));
    float nearLoad = c2 * shortPart * dx * dx * clearance * loadHead * curvature;
    velocity += weight.w * smoothstep(0.1, 1.8, speedHead) *
                (dot(broad, support - loadHead) + nearLoad);

    float astern = -q.y - 2.0;
    float radius = 0.395 + 0.155 * max(0.0, astern);
    float axis = q.x - boil.y * clamp(astern, 0.0, 1.8);
    float current = exp(-axis * axis / (radius * radius)) * smoothstep(-0.56, 0.23, astern) *
                    (1.0 - smoothstep(0.28, 4.93, astern)) * drive.x;
    float sheet = pressureLoad * smoothstep(0.23, 0.65, x) *
                  (1.0 - smoothstep(1.83, 3.1, x - 0.7 * max(0.0, fan - heel))) *
                  smoothstep(-2.83, -1.91, astern) * (1.0 - smoothstep(1.03, 5.89, astern));
    if (!fresh && current + sheet > 0.003) {
      float outward = sign(q.x) * min(1.0, x * 6.0);
      float shear = sin(2.6 * q.y + 8.7 * drive.w + 2.1 * q.x) * sin(13.2 * drive.w - 3.6 * q.x);
      float lateral = (1.92 + 0.52 * shear) * sheet * fan + 0.68 * current;
      vec2 back = pose.zw * (2.93 * current) - vec2(pose.w, -pose.z) * (outward * lateral);
      departure = back * (1.0 / 60.0);
      vec2 priorAir = texture(prior, uv0 + departure / span).ba;
      foam = mix(foam, priorAir.x * 0.983, 0.90);
      energy = priorAir.y;
    }
    vec2 corners = vec2(x - 0.63, q.y + 1.98) / vec2(0.167, 0.24);
    float sideJets = exp(-dot(corners, corners));
    float churn = (0.184 * railImpact + 0.068 * sideJets) * mix(heel, fan, 0.7) * pressureLoad * (1.0 + 0.177 * pulses);
    foam += clamp(churn, 0.0, 1.0) * (1.0 - foam);
    float ventilation = 0.5 + 0.32 * sin(7.9 * drive.w) + 0.18 * sin(13.1 * drive.w + 2.3 * q.x);
    float intake = 0.069 + 0.196 * ventilation + 0.085 * boil.x;
    float plume = jet * (1.29 - 0.98 * smoothstep(0.08, 1.18, abs(screw.x)));
    energy += drive.x * plume * clearance * intake * (1.0 + 0.19 * wash) * (1.0 - energy);
    float crest = smoothstep(0.37, 0.84, astern) * (1.0 - smoothstep(1.17, 1.83, astern));
    float intermittent = smoothstep(-0.91, 1.29, pulses + 0.53 * boil.x);
    float crown = 1.0 - smoothstep(0.17, 0.53, abs(axis));
    emergence = plane * current * crest * crown * (0.017 + 0.098 * intermittent + 0.032 * boil.x);
  } else if (!motor && abs(q.x) < 1.72 && abs(q.y) < 2.1) {
    vec2 bow = (q - vec2(0.0, 0.79)) / vec2(0.23, 0.44);
    vec2 stern = (q + vec2(0.0, 0.79)) / vec2(0.26, 0.35);
    vec2 blade = (q - stroke.xy) / vec2(0.123, 0.189);
    float load = (0.00447 * pressure(bow) + 0.0038 * pressure(stern)) * stroke.w;
    velocity += load + pressure(blade) * (0.0092 * stroke.z - 0.019 * release);
    float churn = exp(-dot(stern, stern)) * 0.114 * stroke.w;
    churn += exp(-dot(blade, blade)) * (0.62 * stroke.z + 0.2 * release);
    foam += churn * (1.0 - foam);
  }
  velocity *= rim * wet;
  float height = state.x + velocity;
  if (motor) {
    float releaseAir = (0.028 + 0.006 * shoal + emergence) * energy;
    energy -= releaseAir;
    float breaker = smoothstep(0.005, 0.021, -lap) * smoothstep(0.012, 0.084, height);
    float spill = shoal * (1.0 - drag) * smoothstep(0.055, 0.16, height / max(h, 0.05)) *
                  smoothstep(0.0007, 0.0062, -lap);
    foam += (releaseAir + 0.009 * breaker + 0.026 * spill) * (1.0 - foam);
  } else {
    energy = max(0.968 * state.a, smoothstep(0.003, 0.022, abs(lap)));
    foam += 0.0042 * energy * energy * (1.0 - foam);
  }
  if (motor && !fresh && rim > 0.0 && max(abs(uv0.x - 0.5), abs(uv0.y - 0.5)) < 0.499) {
    vec2 old = texture(priorDrift, uv0 + departure / span).rg;
    vec2 along = pose.zw * dot(pose.zw, departure);
    vec2 stretch = mix(along, departure, 0.31);
    originOffset = (rim * wet) * clamp(0.9977 * old + stretch, vec2(-2.0), vec2(2.0));
  }
  float amplitude = min(motor ? 0.195 : 0.105, 0.34 * h);
  outState = (rim * wet) * vec4(clamp(height, -amplitude, amplitude),
                                clamp(velocity, -0.04, 0.04),
                                clamp(foam, 0.0, 1.0),
                                min(1.0, energy));
}
)GLSL";

  const std::string slopesFrag = R"GLSL(
uniform highp sampler2D stateMap;
layout(location = 0) out highp vec4 outSlopes;
layout(location = 1) out highp vec2 unusedDrift;
void main() {
  unusedDrift = vec2(0.0);
  ivec2 p = ivec2(gl_FragCoord.xy);
  ivec2 d = ivec2(1, 0);
  ivec2 hi = textureSize(stateMap, 0) - 1;
  float x = texelFetch(stateMap, max(p - d, ivec2(0)), 0).r -
            texelFetch(stateMap, min(p + d, hi), 0).r;
  float z = texelFetch(stateMap, max(p - d.yx, ivec2(0)), 0).r -
            texelFetch(stateMap, min(p + d.yx, hi), 0).r;
  vec2 ba = texelFetch(stateMap, p, 0).ba;
  outSlopes = vec4(x, z, ba);
}
)GLSL";

  matStep_ = shaderMaterial("", stepFrag, {
      {"prior", uPrior_}, {"priorDrift", uPriorDrift_}, {"shift", uShift_}, {"pose", uPose_},
      {"stroke", uStroke_}, {"release", uRelease_}, {"fresh", uFresh_}, {"dx", uDx_},
      {"span", uSpan_}, {"c2", uC2_}, {"motor", uMotor_}, {"drive", uDrive_}, {"fans", uFans_},
      {"bathymetry", uBathymetry_}, {"wideBed", uWideBed_}, {"origin", uOrigin_},
      {"dispersion", uDispersion_}, {"speedHead", uSpeedHead_}, {"boil", uBoil_},
      {"weight", uWeight_}, {"longHop", uLongHop_}, {"tipTransfer", uTipTransfer_},
  }, {.depthWrite = false, .depthTest = false, .name = "sierra:wake_pde"});

  matSlopes_ = shaderMaterial("", slopesFrag, {{"stateMap", uSlopeStateMap_}},
                              {.depthWrite = false, .depthTest = false, .name = "sierra:wake_slopes"});
}

WakeSolver::~WakeSolver() { dispose(); }

void WakeSolver::reset() {
  active_ = false;
  fresh_ = true;
  resolved_ = false;
  havePrior_ = false;
  balance_ = 0.0;
  band_ = 0;
  bedValid_ = false;
  region_.set(1e5, 1e5, 0.0, 0.0);
  residual_.set(0.0, 0.0, 1.0, 0.0);
  advection_.set(0.0, 0.0, 0.0, 0.0);
  hullPose_.set(1e5, 1e5, 0.0, 1.0);
}

void WakeSolver::alignResidual(double x, double z, double yaw) {
  const double angle = lastYaw_ - yaw;
  residual_.set(x - lastX_, z - lastZ_, std::cos(angle), std::sin(angle));
}

void WakeSolver::updateBedTile(double x, double z, const DepthCallback& depthFn) {
  const int x0 = static_cast<int>(std::floor(x)) - kBedSize / 2;
  const int z0 = static_cast<int>(std::floor(z)) - kBedSize / 2;
  if (bedValid_ && std::abs(x0 - bedX_) < 5 && std::abs(z0 - bedZ_) < 5) return;
  bedX_ = x0;
  bedZ_ = z0;
  bedValid_ = true;

  for (int j = 0; j < kBedSize; j++) {
    for (int i = 0; i < kBedSize; i++) {
      const double wx = static_cast<double>(x0 + i) + 0.5;
      const double wz = static_cast<double>(z0 + j) + 0.5;
      const double h = depthFn ? depthFn(wx, wz) : 3.2;
      const int enc = std::clamp(static_cast<int>(std::lround(64.0 * h)) + 32, 0, 255);
      bedData_[static_cast<size_t>(j * kBedSize + i)] = static_cast<uint8_t>(enc);
    }
  }
  if (bedTex_->data) *bedTex_->data = bedData_;
  bedTex_->needsUpdate();

  // Wide clearance channel (wake-bed.js: 3x3 Chebyshev min >= 34 -> 3.125 cm wet clearance)
  for (int j = 0; j < kBedSize; j++) {
    for (int i = 0; i < kBedSize; i++) {
      const int k = j * kBedSize + i;
      const int l = (i > 0) ? (k - 1) : k;
      const int r = (i + 1 < kBedSize) ? (k + 1) : k;
      const int dn = (j > 0) ? kBedSize : 0;
      const int up = (j + 1 < kBedSize) ? kBedSize : 0;
      uint8_t m = bedData_[static_cast<size_t>(k)];
      m = std::min(m, bedData_[static_cast<size_t>(l - dn)]);
      m = std::min(m, bedData_[static_cast<size_t>(k - dn)]);
      m = std::min(m, bedData_[static_cast<size_t>(r - dn)]);
      m = std::min(m, bedData_[static_cast<size_t>(l)]);
      m = std::min(m, bedData_[static_cast<size_t>(r)]);
      m = std::min(m, bedData_[static_cast<size_t>(l + up)]);
      m = std::min(m, bedData_[static_cast<size_t>(k + up)]);
      m = std::min(m, bedData_[static_cast<size_t>(r + up)]);
      wideBedData_[static_cast<size_t>(2 * k)] = bedData_[static_cast<size_t>(k)];
      wideBedData_[static_cast<size_t>(2 * k + 1)] = (m >= 34u) ? 255u : 0u;
    }
  }
  if (wideBedTex_->data) *wideBedTex_->data = wideBedData_;
  wideBedTex_->needsUpdate();
}

void WakeSolver::update(Renderer& renderer, double dt, const boats::WakeCraftState& craft,
                        const DepthCallback& depthFn, const CurrentCallback& currentFn) {
  if (!craft.active) {
    active_ = false;
    balance_ = 0.0;
    region_.z = 0.0;
    residual_.set(0.0, 0.0, 1.0, 0.0);
    hullPose_.set(1e5, 1e5, 0.0, 1.0);
    return;
  }
  constexpr double kStep = 1.0 / 60.0;
  dt = std::clamp(dt, 0.0, 0.08);
  const double x = craft.x;
  const double z = craft.z;
  const double theta = craft.yaw;
  hullPose_.set(x, z, std::sin(theta), std::cos(theta));

  int approach = 0;
  const bool needReset =
      !active_ || !havePrior_ || prior_.elapsed > craft.elapsed ||
      std::hypot(x - prior_.x, z - prior_.z) > 4.0;
  if (needReset) {
    extent_ = motor_ ? 38.4 : 22.5;
    cell_ = extent_ / static_cast<double>(n_);
    const double waveSpeed = motor_ ? 2.49 : 1.95;
    const double k = 9.81 / (waveSpeed * waveSpeed);
    const double courant = std::min(0.68, waveSpeed * kStep / cell_);
    uSpan_->value = extent_;
    uDx_->value = cell_;
    uC2_->value = courant * courant;
    uDispersion_->value = Vector2(k, 1.0 / std::tanh(k * 2.5));
    uMotor_->value = motor_;
    band_ = 0;
    prior_ = craft;
    havePrior_ = true;

    const double run = craft.speed * std::min(dt, craft.elapsed);
    prior_.x -= run * std::sin(theta);
    prior_.z -= run * std::cos(theta);
    prior_.bladeX += prior_.x - x;
    prior_.bladeZ += prior_.z - z;
    if (motor_ && craft.speed > 1.0 && craft.elapsed <= dt + 1e-6) {
      approach = std::min(36, static_cast<int>(std::floor(3.6 / (kStep * craft.speed))));
    }
    lastX_ = ox_ = prior_.x - kStep * static_cast<double>(approach) * craft.speed * std::sin(theta);
    lastZ_ = oz_ = prior_.z - kStep * static_cast<double>(approach) * craft.speed * std::cos(theta);
    lastYaw_ = theta;
    balance_ = 0.0;
    advection_.set(0.0, 0.0, 0.0, 0.0);
    lastSide_ = craft.bladeSide;
    lastWet_ = craft.bladeWet;
    region_.z = 0.0;
    fresh_ = true;
    uFresh_->value = true;
  }

  active_ = true;
  balance_ += dt;
  const int count = static_cast<int>(std::floor((balance_ + 1e-10) / kStep));
  if (count == 0 && approach == 0) {
    alignResidual(x, z, theta);
    prior_ = craft;
    return;
  }
  balance_ = std::max(0.0, balance_ - static_cast<double>(count) * kStep);
  updateBedTile(x, z, depthFn);
  uBathymetry_->value = bedTex_;
  uWideBed_->value = motor_ ? wideBedTex_ : bedTex_;

  RenderTargetPtr prev = renderer.getRenderTarget();
  const double turn = std::atan2(std::sin(theta - prior_.yaw), std::cos(theta - prior_.yaw));
  const bool handoff = (prior_.bladeSide != craft.bladeSide);

  for (int i = 1 - approach; i <= count; i++) {
    const double lag = balance_ + static_cast<double>(count - i) * kStep;
    const double f = (i <= 0 || dt <= 1e-9) ? 0.0 : clamp01(1.0 - lag / dt);
    const double yaw = prior_.yaw + turn * f;
    const double s = std::sin(yaw), c = std::cos(yaw);
    const double past = (i < 0) ? (static_cast<double>(i) * kStep * craft.speed) : 0.0;
    const double px = prior_.x + (x - prior_.x) * f + s * past;
    const double pz = prior_.z + (z - prior_.z) * f + c * past;
    const Vector2 cur = currentFn ? currentFn(px, pz) : Vector2(0.0, 0.0);
    const double vx = (px - lastX_) / kStep - cur.x;
    const double vz = (pz - lastZ_) / kStep - cur.y;
    const double relSpeed = std::hypot(vx, vz);
    uSpeedHead_->value = (relSpeed * relSpeed) / 9.81;
    const double driveScale = std::min(1.33, relSpeed * 0.26);

    const double rx = handoff ? (craft.bladeX - x) : (prior_.bladeX + (craft.bladeX - prior_.bladeX) * f - px);
    const double rz = handoff ? (craft.bladeZ - z) : (prior_.bladeZ + (craft.bladeZ - prior_.bladeZ) * f - pz);
    const double force = handoff ? craft.bladeWet : (prior_.bladeWet + (craft.bladeWet - prior_.bladeWet) * f);

    ox_ += kStep * cur.x;
    oz_ += kStep * cur.y;
    const double dxCur = kStep * cur.x;
    const double dzCur = kStep * cur.y;
    advection_.x = std::fmod(advection_.x - 0.41 * (0.82 * dxCur - 0.57 * dzCur), 1.0);
    advection_.y = std::fmod(advection_.y - 0.41 * (0.57 * dxCur + 0.82 * dzCur), 1.0);
    advection_.z = std::fmod(advection_.z - 0.87 * dxCur, 1.0);
    advection_.w = std::fmod(advection_.w - 0.87 * dzCur, 1.0);

    const double aft = motor_ ? extent_ * 0.15 : 0.0;
    const double sx = std::round((px - aft * s - ox_) / cell_);
    const double sz = std::round((pz - aft * c - oz_) / cell_);
    ox_ += sx * cell_;
    oz_ += sz * cell_;
    uOrigin_->value = Vector2(ox_ - static_cast<double>(bedX_), oz_ - static_cast<double>(bedZ_));
    uShift_->value = Vector2(sx / static_cast<double>(n_), sz / static_cast<double>(n_));
    uPose_->value = Vector4(px - ox_, pz - oz_, s, c);

    if (motor_) {
      const double pitch = std::sin(prior_.pitch) + (std::sin(craft.pitch) - std::sin(prior_.pitch)) * f;
      const double lift = prior_.planingLift + (craft.planingLift - prior_.planingLift) * f;
      const double trim = std::clamp(pitch, -0.105, 0.025);
      const double volume = lift * (4.83 - 3.42 * lift + 4.59 * trim) + trim * (1.06 - 4.32 * trim);
      uWeight_->value = Vector4(
          std::clamp((0.259 - lift + 0.86 * pitch) / 0.196, 0.4, 1.4),
          std::clamp((0.276 - lift - 1.52 * pitch) / 0.29, 0.52, 1.45),
          clamp01(lift / 0.072),
          std::clamp(volume, 0.0, 0.264) / (kPi * 0.59 * 1.22));
      const double propDepth = std::max(0.0, 0.462 - 0.143 - lift - 1.61 * pitch);
      uTipTransfer_->value = Vector2(std::exp(-6.5 * propDepth), std::exp(-11.0 * propDepth));
      const double dist = cell_ * std::max(1.0, std::round(1.25 / (cell_ * (band_ < 2 ? 1.0 : std::sqrt(2.0)))));
      const double xHop = (band_ == 1) ? 0.0 : ((band_ == 3) ? -dist : dist);
      const double zHop = (band_ == 0) ? 0.0 : dist;
      uLongHop_->value = Vector3(xHop, zHop, 2.0 * 4.4 * kStep * kStep / (xHop * xHop + zHop * zHop));
      band_ = (band_ + 1) & 3;

      const double heel0 = std::clamp(-prior_.roll * 2.57, -0.57, 0.57);
      const double heel1 = std::clamp(-craft.roll * 2.57, -0.57, 0.57);
      const double heel = heel0 + (heel1 - heel0) * f;
      const double spd = prior_.speed + (craft.speed - prior_.speed) * f;
      const double thr = prior_.throttle + (craft.throttle - prior_.throttle) * f;
      uDrive_->value = Vector4(thr, std::min(1.25, spd * 0.124), heel, craft.elapsed - lag);

      const double omega = std::sin(yaw - lastYaw_) / kStep;
      const double sweep = vx * c - vz * s - 1.85 * omega;
      const double kick = std::clamp(0.55 * sweep, -1.0, 1.0) *
                          smoothRange(0.03, 0.32, std::fabs(omega)) *
                          smoothRange(0.8, 3.7, spd);
      const double demand = 0.11 + 11.03 * std::pow(std::max(0.0, thr), 0.96);
      const double excess = smoothRange(0.12, 3.12, demand - (vx * s + vz * c));
      uBoil_->value = Vector2(excess, -0.22 * kick);
      uFans_->value = Vector2(
          std::clamp(1.0 - heel - 0.65 * kick + 0.24 * std::max(0.0, -kick), 0.43, 1.8),
          std::clamp(1.0 + heel + 0.65 * kick + 0.24 * std::max(0.0, kick), 0.43, 1.8));
    }

    uRelease_->value = (lastSide_ == craft.bladeSide) ? std::max(0.0, lastWet_ - force) : 0.0;
    uStroke_->value = Vector4(rx * c - rz * s, rx * s + rz * c, force, driveScale);
    uPrior_->value = targetA_->texture;
    uPriorDrift_->value = targetA_->textures[1];

    renderer.renderFullscreen(matStep_, targetB_);
    std::swap(targetA_, targetB_);
    fresh_ = false;
    uFresh_->value = false;
    lastX_ = px;
    lastZ_ = pz;
    lastYaw_ = yaw;
    lastSide_ = craft.bladeSide;
    lastWet_ = force;
  }

  renderer.setRenderTarget(prev);
  resolved_ = false;
  region_.set(ox_, oz_, 1.0 / extent_, cell_);
  alignResidual(x, z, theta);
  prior_ = craft;
}

TexturePtr WakeSolver::resolvedSurface(Renderer& renderer) {
  if (!active_ || fresh_) return targetA_->texture;
  if (!resolved_) {
    RenderTargetPtr prev = renderer.getRenderTarget();
    uSlopeStateMap_->value = targetA_->texture;
    renderer.renderFullscreen(matSlopes_, targetB_);
    renderer.setRenderTarget(prev);
    resolved_ = true;
  }
  return targetB_->texture;
}

WakeInspect WakeSolver::inspect(Renderer& renderer) const {
  WakeInspect out;
  out.dimension = n_;
  out.extent = extent_;
#if defined(FS_NATIVE_GL)
  if (!active_ || fresh_ || !targetA_ || !targetA_->gpuFbo) return out;
  glFinish();
  GLint prevFbo = 0;
  glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
  glBindFramebuffer(GL_FRAMEBUFFER, targetA_->gpuFbo);
  std::vector<float> px(static_cast<size_t>(n_) * static_cast<size_t>(n_) * 4u, 0.0f);
  glReadPixels(0, 0, n_, n_, GL_RGBA, GL_FLOAT, px.data());
  glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
  (void)renderer;
  for (size_t i = 0; i < px.size(); i += 4u) {
    const float h = px[i], v = px[i + 1], f = px[i + 2], e = px[i + 3];
    if (!std::isfinite(h + v + f + e)) {
      out.badNaNs++;
      continue;
    }
    out.minH = std::min(out.minH, static_cast<double>(h));
    out.maxH = std::max(out.maxH, static_cast<double>(h));
    if (std::fabs(h) > 0.0005f) out.wetCells++;
    if (f > 0.05f) out.foamCells++;
  }
#else
  (void)renderer;
#endif
  return out;
}

void WakeSolver::dispose() {
  if (targetA_) targetA_->dispose();
  if (targetB_) targetB_->dispose();
  if (bedTex_) bedTex_->dispose();
  if (wideBedTex_) wideBedTex_->dispose();
}

// ===========================================================================
// 3. FoamSolver — 60 Hz MRT Persistent Advected Foam (`foam.js`, filmRestore = 0.44)
// ===========================================================================

FoamSolver::FoamSolver(int resolution, double spanMeters)
    : n_(std::clamp(resolution, 128, 512)),
      span_(std::max(24.0, spanMeters)),
      cell_(span_ / static_cast<double>(n_)) {
  auto makeFoamRT = [&]() {
    auto rt = std::make_shared<RenderTarget>(n_, n_, false, 2);
    rt->colorFormat = PixelFormat::RGBA;
    rt->colorType = PixelType::HalfFloat;
    rt->halfFloat = true;
    for (int i = 0; i < 2; i++) {
      rt->textures[static_cast<size_t>(i)]->format = (i == 0) ? PixelFormat::RGBA : PixelFormat::RG;
      rt->textures[static_cast<size_t>(i)]->type = PixelType::HalfFloat;
      rt->textures[static_cast<size_t>(i)]->minFilter = Filter::Linear;
      rt->textures[static_cast<size_t>(i)]->magFilter = Filter::Linear;
      rt->textures[static_cast<size_t>(i)]->wrapS = Wrapping::ClampToEdge;
      rt->textures[static_cast<size_t>(i)]->wrapT = Wrapping::ClampToEdge;
      rt->textures[static_cast<size_t>(i)]->generateMipmaps = false;
      rt->textures[static_cast<size_t>(i)]->flipY = false;
    }
    return rt;
  };
  targetA_ = makeFoamRT();
  targetB_ = makeFoamRT();

  uPrevFoam_ = uniform(targetA_->texture);
  uPrevEddy_ = uniform(targetA_->textures[1]);
  uShift_ = uniform(Vector2(0.0, 0.0));
  uOrigin_ = uniform(Vector2(0.0, 0.0));
  uSpan_ = uniform(span_);
  uDt_ = uniform(1.0 / 60.0);
  uClock_ = uniform(0.0);
  uReset_ = uniform(true);
  uWindForce_ = uniform(1.0);
  uFlowArray_ = uniform(TexturePtr(nullptr));
  uFlowBounds_ = uniform(Vector4(0.0, 0.0, 0.0, 0.0));
  uAtlas_ = uniform(TexturePtr(nullptr));
  uFroth_ = uniform(TexturePtr(nullptr));
  uWake1Map_ = uniform(TexturePtr(nullptr));
  uWake1Reg_ = uniform(Vector4(1e5, 1e5, 0.0, 0.0));
  uWake2Map_ = uniform(TexturePtr(nullptr));
  uWake2Reg_ = uniform(Vector4(1e5, 1e5, 0.0, 0.0));

  const std::string frag = R"GLSL(
in vec2 vUv;
uniform highp sampler2D prevFoam;
uniform highp sampler2D prevEddy;
uniform highp sampler2DArray flowArray;
uniform highp sampler2D surfAtlas;
uniform highp sampler2D frothAtlas;
uniform highp sampler2D wake1Map;
uniform highp sampler2D wake2Map;
uniform vec4 flowBounds;
uniform vec4 wake1Reg, wake2Reg;
uniform vec2 shift, origin;
uniform float span, stepSize, clock, windForce;
uniform bool reset;
layout(location = 0) out highp vec4 outFoam;
layout(location = 1) out highp vec2 outEddy;

const float kFilmRestore = 0.44;
const float kAirRestore = 0.53 * 0.44;

vec4 sampleWake(sampler2D wm, vec4 reg, vec2 worldXZ) {
  if (reg.z <= 0.0) return vec4(0.0);
  vec2 q = (worldXZ - reg.xy) * reg.z + 0.5;
  if (q.x <= 0.004 || q.x >= 0.996 || q.y <= 0.004 || q.y >= 0.996) return vec4(0.0);
  return texture(wm, q);
}

void main() {
  if (reset) {
    outFoam = vec4(0.0);
    outEddy = vec2(0.0);
    return;
  }
  vec2 worldXZ = origin + (vUv - 0.5) * span;
  vec2 fuv = (worldXZ - flowBounds.xy) * flowBounds.zw;
  vec2 vel = vec2(0.0);
  float depth = 2.5;
  float ambientFoam = 0.0;
  if (flowBounds.z > 0.0 && fuv.x >= 0.0 && fuv.x <= 1.0 && fuv.y >= 0.0 && fuv.y <= 1.0) {
    vel = texture(flowArray, vec3(fuv, 0.0)).zw;
    vec4 load = texture(flowArray, vec3(fuv, 2.0));
    ambientFoam = load.r;
    depth = load.g;
  }
  if (depth < 0.02) {
    outFoam = vec4(0.0);
    outEddy = vec2(0.0);
    return;
  }

  vec2 uv0 = vUv + shift;
  vec2 px = vec2(1.0 / float(textureSize(prevFoam, 0).x));
  // Subtle turbulent eddy curl carried in attachment 1 (RG16F)
  vec2 eddy = vec2(0.0);
  if (max(abs(uv0.x - 0.5), abs(uv0.y - 0.5)) < 0.495) {
    eddy = texture(prevEddy, uv0).rg;
  }
  vec2 swirl = (texture(surfAtlas, worldXZ * 0.085 + vec2(clock * 0.015, -clock * 0.011)).rg - 0.5) * 0.34;
  eddy = mix(eddy, swirl, 0.14);

  vec2 depart = uv0 - (vel + eddy * 0.25) * (stepSize / span);
  float rim = 1.0 - smoothstep(0.36, 0.48, max(abs(vUv.x - 0.5), abs(vUv.y - 0.5)));
  vec4 adv = vec4(0.0);
  if (max(abs(depart.x - 0.5), abs(depart.y - 0.5)) < 0.496) {
    adv = texture(prevFoam, depart);
    vec4 avg = 0.25 * (texture(prevFoam, depart + vec2(px.x, 0.0)) +
                       texture(prevFoam, depart - vec2(px.x, 0.0)) +
                       texture(prevFoam, depart + vec2(0.0, px.y)) +
                       texture(prevFoam, depart - vec2(0.0, px.y)));
    // Unconditionally stable mild smoothing (avoids Nyquist checkerboard on calm-lake zero-advection grids)
    adv.r = clamp(mix(adv.r, avg.r, 0.14), 0.0, 1.0);
    adv.g = clamp(mix(adv.g, avg.g, 0.14), 0.0, 1.0);
  }

  // Inject live foam & entrained air from both boat PDE wakes!
  vec4 w1 = sampleWake(wake1Map, wake1Reg, worldXZ);
  vec4 w2 = sampleWake(wake2Map, wake2Reg, worldXZ);
  float wakeFilm = max(w1.b, w2.b);
  float wakeAir = max(w1.a, w2.a);
  float wakeCrest = max(abs(w1.r), abs(w2.r));

  // Delicate shoreline lap swash (subtle on calm inland lake)
  float shore = (1.0 - smoothstep(0.03, 0.24, depth)) * smoothstep(0.01, 0.05, depth);
  float grain = texture(frothAtlas, worldXZ * 0.42 + vec2(clock * 0.012, -clock * 0.008)).r;
  float shoreInject = shore * (0.003 + 0.007 * windForce) * grain;

  // Persistent lifetime (~4.0 s surface film, ~1.4 s entrained air bubbles)
  float film = adv.r * 0.992;
  float air = adv.g * 0.984;
  film = max(film, wakeFilm * 0.88);
  air = max(air, wakeAir * 0.85);
  film += (shoreInject + 0.008 * ambientFoam + 0.014 * air) * (1.0 - film);
  float relief = mix(adv.b * 0.96, wakeCrest, 0.25);
  float spill = clamp(adv.a * 0.94 + smoothstep(0.04, 0.14, wakeCrest) * 0.35, 0.0, 1.0);

  outFoam = rim * vec4(clamp(film, 0.0, 1.0), clamp(air, 0.0, 1.0), clamp(relief, -0.25, 0.25), spill);
  outEddy = rim * clamp(eddy, vec2(-1.0), vec2(1.0));
}
)GLSL";

  matStep_ = shaderMaterial("", frag, {
      {"prevFoam", uPrevFoam_}, {"prevEddy", uPrevEddy_}, {"flowArray", uFlowArray_},
      {"surfAtlas", uAtlas_}, {"frothAtlas", uFroth_}, {"wake1Map", uWake1Map_},
      {"wake2Map", uWake2Map_}, {"flowBounds", uFlowBounds_}, {"wake1Reg", uWake1Reg_},
      {"wake2Reg", uWake2Reg_}, {"shift", uShift_}, {"origin", uOrigin_}, {"span", uSpan_},
      {"stepSize", uDt_}, {"clock", uClock_}, {"windForce", uWindForce_}, {"reset", uReset_},
  }, {.depthWrite = false, .depthTest = false, .name = "sierra:foam_pde"});
}

FoamSolver::~FoamSolver() { dispose(); }

void FoamSolver::reset() {
  fresh_ = true;
  balance_ = 0.0;
  region_.set(1e5, 1e5, 0.0, 0.0);
}

void FoamSolver::update(Renderer& renderer, double dt, double clockSec, double focusX, double focusZ,
                        double windForce, TexturePtr flowArray, const Vector4& flowBounds,
                        const WakeSolver* launchWake, const WakeSolver* kayakWake,
                        TexturePtr surfAtlas, TexturePtr foamAtlas) {
  constexpr double kStep = 1.0 / 60.0;
  dt = std::clamp(dt, 0.0, 0.08);
  if (fresh_ || std::hypot(focusX - ox_, focusZ - oz_) > span_ * 0.65) {
    ox_ = std::round(focusX / cell_) * cell_;
    oz_ = std::round(focusZ / cell_) * cell_;
    fresh_ = true;
    balance_ = kStep;  // run 1 clear step immediately
  } else {
    balance_ += dt;
  }
  const int steps = std::min(4, static_cast<int>(std::floor((balance_ + 1e-10) / kStep)));
  if (steps <= 0) return;
  balance_ = std::max(0.0, balance_ - static_cast<double>(steps) * kStep);

  uFlowArray_->value = flowArray;
  uFlowBounds_->value = flowBounds;
  uAtlas_->value = surfAtlas;
  uFroth_->value = foamAtlas;
  uWindForce_->value = windForce;
  uClock_->value = clockSec;
  if (launchWake && launchWake->active()) {
    uWake1Map_->value = launchWake->stateTexture();
    uWake1Reg_->value = launchWake->region();
  } else {
    uWake1Reg_->value = Vector4(1e5, 1e5, 0.0, 0.0);
  }
  if (kayakWake && kayakWake->active()) {
    uWake2Map_->value = kayakWake->stateTexture();
    uWake2Reg_->value = kayakWake->region();
  } else {
    uWake2Reg_->value = Vector4(1e5, 1e5, 0.0, 0.0);
  }

  RenderTargetPtr prev = renderer.getRenderTarget();
  for (int i = 0; i < steps; i++) {
    const double sx = std::round((focusX - ox_) / cell_);
    const double sz = std::round((focusZ - oz_) / cell_);
    ox_ += sx * cell_;
    oz_ += sz * cell_;
    uOrigin_->value = Vector2(ox_, oz_);
    uShift_->value = Vector2(sx / static_cast<double>(n_), sz / static_cast<double>(n_));
    uReset_->value = fresh_;
    uPrevFoam_->value = targetA_->texture;
    uPrevEddy_->value = targetA_->textures[1];
    renderer.renderFullscreen(matStep_, targetB_);
    std::swap(targetA_, targetB_);
    fresh_ = false;
  }
  renderer.setRenderTarget(prev);
  region_.set(ox_, oz_, 1.0 / span_, cell_);
}

void FoamSolver::dispose() {
  if (targetA_) targetA_->dispose();
  if (targetB_) targetB_->dispose();
}

// ===========================================================================
// 4. FlowMap2DArray (exact 4-layer GL_TEXTURE_2D_ARRAY from flow-map.js)
// ===========================================================================

FlowMap2DArray::FlowMap2DArray(int nx, int nz) : nx_(std::clamp(nx, 32, 256)), nz_(std::clamp(nz, 32, 256)) {}
FlowMap2DArray::~FlowMap2DArray() { dispose(); }

void FlowMap2DArray::build(double minX, double maxX, double minZ, double maxZ,
                           const DepthCallback& depthFn, const CurrentCallback& currentFn) {
  const double spanX = std::max(1.0, maxX - minX);
  const double spanZ = std::max(1.0, maxZ - minZ);
  bounds_.set(minX, minZ, 1.0 / spanX, 1.0 / spanZ);

  const size_t layerFloats = static_cast<size_t>(nx_) * static_cast<size_t>(nz_) * 4u;
  std::vector<float> data(layerFloats * 4u, 0.0f);
  float* velLayer = data.data();
  float* surfLayer = data.data() + layerFloats;
  float* loadLayer = data.data() + 2u * layerFloats;
  float* slopeLayer = data.data() + 3u * layerFloats;

  for (int j = 0; j < nz_; j++) {
    const double wz = minZ + (static_cast<double>(j) + 0.5) * spanZ / static_cast<double>(nz_);
    for (int i = 0; i < nx_; i++) {
      const double wx = minX + (static_cast<double>(i) + 0.5) * spanX / static_cast<double>(nx_);
      const double h = depthFn ? std::max(0.0, depthFn(wx, wz)) : 2.5;
      const Vector2 v = (h > 0.02 && currentFn) ? currentFn(wx, wz) : Vector2(0.0, 0.0);
      const double spd = std::hypot(v.x, v.y);
      const size_t k = static_cast<size_t>((j * nx_ + i) * 4);
      velLayer[k + 0] = static_cast<float>(v.x);
      velLayer[k + 1] = static_cast<float>(v.y);
      velLayer[k + 2] = static_cast<float>(v.x);
      velLayer[k + 3] = static_cast<float>(v.y);

      const double turb = clamp01(spd * 0.25);
      surfLayer[k + 0] = 0.0f;
      surfLayer[k + 1] = static_cast<float>(turb);
      surfLayer[k + 2] = 0.0f;
      surfLayer[k + 3] = static_cast<float>(turb);

      const double shoreFoam = (h > 0.02 && h < 0.35) ? (0.15 * (1.0 - h / 0.35)) : 0.0;
      loadLayer[k + 0] = static_cast<float>(shoreFoam);
      loadLayer[k + 1] = static_cast<float>(h);
      loadLayer[k + 2] = static_cast<float>(clamp01(0.04 + 0.06 * (1.0 - smoothRange(0.2, 1.8, h))));
      loadLayer[k + 3] = 0.0f;
    }
  }
  // Centered finite differences of surface elevation in layer 3
  const size_t stride = static_cast<size_t>(nx_) * 4u;
  for (int j = 0; j < nz_; j++) {
    const size_t row = static_cast<size_t>(j) * stride;
    const size_t up = static_cast<size_t>(std::max(0, j - 1)) * stride;
    const size_t dn = static_cast<size_t>(std::min(nz_ - 1, j + 1)) * stride;
    for (int i = 0; i < nx_; i++) {
      const size_t col = static_cast<size_t>(i) * 4u;
      const size_t l = row + static_cast<size_t>(std::max(0, i - 1)) * 4u;
      const size_t r = row + static_cast<size_t>(std::min(nx_ - 1, i + 1)) * 4u;
      slopeLayer[row + col + 0] = surfLayer[l] - surfLayer[r];
      slopeLayer[row + col + 1] = surfLayer[up + col] - surfLayer[dn + col];
      slopeLayer[row + col + 2] = surfLayer[l + 2] - surfLayer[r + 2];
      slopeLayer[row + col + 3] = surfLayer[up + col + 2] - surfLayer[dn + col + 2];
    }
  }
  tex_ = dataTexture2DArrayFloat(std::move(data), nx_, nz_, 4, PixelFormat::RGBA);
  tex_->minFilter = Filter::Linear;
  tex_->magFilter = Filter::Linear;
  tex_->wrapS = Wrapping::ClampToEdge;
  tex_->wrapT = Wrapping::ClampToEdge;
  tex_->generateMipmaps = false;
  tex_->needsUpdate();
}

void FlowMap2DArray::dispose() {
  if (tex_) tex_->dispose();
}

// ===========================================================================
// 5. RainRippleMap (`rain.js` capillary-gravity raindrop normal map)
// ===========================================================================

RainRippleMap::RainRippleMap(int resolution, double spanMeters)
    : n_(std::clamp(resolution, 128, 512)), span_(std::max(2.0, spanMeters)) {
  target_ = makeSimTarget(n_, n_, PixelFormat::RGBA, PixelType::UnsignedByte,
                          Filter::LinearMipmapLinear, Filter::Linear, Wrapping::Repeat, true, 1);
  uClock_ = uniform(0.0);
  uOrigin_ = uniform(Vector2(0.0, 0.0));
  uSpan_ = uniform(span_);
  uStrength_ = uniform(0.0);

  // Exact dispersion from rain.js: k = 149 rad/m, cap = 7.28e-5 * k^2, omega = sqrt(k*(9.81+cap)), group = (9.81+3*cap)/(2*omega)
  const std::string frag = R"GLSL(
in vec2 vUv;
uniform float clock, span, strength;
uniform vec2 origin;

vec4 hash42(vec2 p) {
  vec4 p4 = fract(vec4(p.xyxy) * vec4(0.1031, 0.1030, 0.0973, 0.1099));
  p4 += dot(p4, p4.wzxy + 33.33);
  return fract((p4.xxyz + p4.yzzw) * p4.zywx);
}

void main() {
  if (strength <= 0.004) {
    gl_FragColor = vec4(0.5, 0.5, 0.5, 1.0);
    return;
  }
  vec2 worldXZ = origin + (vUv - 0.5) * span;
  vec2 slope = vec2(0.0);
  const float k = 149.0;
  const float omega = 41.258;
  const float groupV = 0.1774;
  // 2 multi-scale cell grids of capillary-gravity rain packets
  for (int layer = 0; layer < 2; layer++) {
    float cell = (layer == 0) ? 0.64 : 0.96;
    vec2 g = worldXZ / cell;
    vec2 cid = floor(g);
    for (int dy = -1; dy <= 1; dy++) {
      for (int dx = -1; dx <= 1; dx++) {
        vec2 id = cid + vec2(float(dx), float(dy));
        vec4 rnd = hash42(id + float(layer) * 37.13);
        float interval = 1.15 + 1.1 * rnd.w;
        float ph = rnd.z + clock / interval;
        float age = fract(ph) * interval;
        if (age > 0.95) continue;
        vec2 dropPos = (id + 0.15 + 0.70 * fract(rnd.xy + floor(ph) * vec2(0.618, 0.414))) * cell;
        vec2 rel = worldXZ - dropPos;
        float r = length(rel);
        float rPeak = 0.011 + groupV * age;
        float sigma = 0.036 + 0.033 * age;
        float env = exp(-pow((r - rPeak) / sigma, 2.0));
        float decay = (0.28 + 0.85 * rnd.z * rnd.z) * exp(-1.25 * age) * (1.0 - smoothstep(0.68, 0.95, age));
        float wave = cos(k * (r - rPeak) + 2.356 - omega * age);
        slope += (rel / max(r, 0.008)) * (env * decay * wave * 0.24 * strength);
      }
    }
  }
  gl_FragColor = vec4(clamp(0.5 + slope, 0.0, 1.0), 0.5, 1.0);
}
)GLSL";

  mat_ = shaderMaterial("", frag, {
      {"clock", uClock_}, {"origin", uOrigin_}, {"span", uSpan_}, {"strength", uStrength_},
  }, {.depthWrite = false, .depthTest = false, .name = "sierra:rain_ripples"});
}

RainRippleMap::~RainRippleMap() { dispose(); }

void RainRippleMap::update(Renderer& renderer, double clockSec, double focusX, double focusZ, double strength) {
  strength = clamp01(strength);
  const double snappedX = std::floor(focusX / span_) * span_ + 0.5 * span_;
  const double snappedZ = std::floor(focusZ / span_) * span_ + 0.5 * span_;
  area_.set(snappedX, snappedZ, 1.0 / span_, strength);
  if (strength <= 0.004) return;
  uClock_->value = clockSec;
  uOrigin_->value = Vector2(snappedX, snappedZ);
  uStrength_->value = strength;
  RenderTargetPtr prev = renderer.getRenderTarget();
  renderer.renderFullscreen(mat_, target_);
  renderer.setRenderTarget(prev);
}

void RainRippleMap::dispose() {
  if (target_) target_->dispose();
}

// ===========================================================================
// 6. SkylineSnell — 128-bin azimuth horizon profile (`snell.js`)
// ===========================================================================

SkylineSnell::SkylineSnell() : data_(static_cast<size_t>(kBins * 2), 0.0f) {
  const double angle = static_cast<double>(kBins) / kTau;
  for (int i = 0; i < kBins; i++) {
    ux_[static_cast<size_t>(i)] = std::sin(static_cast<double>(i) / angle);
    uz_[static_cast<size_t>(i)] = std::cos(static_cast<double>(i) / angle);
  }
}

void SkylineSnell::setCrowns(std::vector<Crown> crowns) {
  crowns_ = std::move(crowns);
  px_ = 1e12;
}

void SkylineSnell::update(double x, double y, double z, const std::function<double(double, double)>& bankHeightFn) {
  const double dxCam = x - px_, dzCam = z - pz_;
  if (dxCam * dxCam + dzCam * dzCam < 0.0064 && std::fabs(y - py_) < 0.06) return;
  px_ = x;
  py_ = y;
  pz_ = z;
  std::fill(data_.begin(), data_.end(), 0.0f);

  const double angle = static_cast<double>(kBins) / kTau;
  for (const Crown& c : crowns_) {
    const double dx = c.x - x;
    const double dz = c.z - z;
    const double h = c.y - y;
    const double d2 = dx * dx + dz * dz;
    if (d2 > 22500.0 || h < 0.8 || h * h < 0.015 * d2) continue;
    const double a = std::atan2(dx, dz) * angle;
    const double span = std::min(24.0, 0.57 + angle * c.radius / std::sqrt(d2 + 0.49));
    const int j0 = static_cast<int>(std::ceil(a - span));
    const int j1 = static_cast<int>(std::floor(a + span));
    for (int j = j0; j <= j1; j++) {
      const double r = (static_cast<double>(j) - a) / std::max(0.5, span);
      const size_t k = static_cast<size_t>(2 * (j & (kBins - 1)));
      const double tip = h * (1.0 - 0.53 * std::fabs(r));
      const float elev = static_cast<float>(tip / std::sqrt(tip * tip + d2));
      if (elev > data_[k]) data_[k] = elev;
    }
  }
  if (bankHeightFn) {
    for (int i = 0; i < kBins; i++) {
      double maxSlope = 0.0;
      for (double t = 4.0; t < 180.0; t += 4.0 + 0.12 * t) {
        const double by = bankHeightFn(x + t * ux_[static_cast<size_t>(i)],
                                       z + t * uz_[static_cast<size_t>(i)]);
        maxSlope = std::max(maxSlope, (by - y) / t);
      }
      data_[static_cast<size_t>(2 * i + 1)] = static_cast<float>(maxSlope / std::sqrt(1.0 + maxSlope * maxSlope));
    }
  } else {
    // Gentle forested Bugasee embankment silhouette baseline when no explicit callback
    for (int i = 0; i < kBins; i++) {
      const double th = static_cast<double>(i) * kTau / static_cast<double>(kBins);
      const float ridge = static_cast<float>(0.09 + 0.045 * std::sin(3.0 * th + 0.7) + 0.025 * std::cos(7.0 * th));
      data_[static_cast<size_t>(2 * i + 1)] = std::max(data_[static_cast<size_t>(2 * i + 1)], ridge);
      data_[static_cast<size_t>(2 * i)] = std::max(data_[static_cast<size_t>(2 * i)], ridge + 0.09f);
    }
  }
}

// ===========================================================================
// 7. SierraWaterGPU — Unified Basin Water + Pebbled Bed + Refraction + Dive/Meniscus
// ===========================================================================

namespace {

// ---- Pebbled/Cobblestone Shallow Lake Bed Shader (shingle.js + caustics.js::bedFocus + hull-light) ----
const char* const kBasinBedVert = R"GLSL(
uniform vec3 uOrigin;
varying vec3 vWorld;
varying vec3 vNormW;
varying float vDepth;
varying vec2 vViewDepth;
attribute float aDepth;
#include <fog_pars_vertex>
void main() {
  vec4 wLocal = modelMatrix * vec4(position, 1.0);
  vWorld = wLocal.xyz + vec3(uOrigin.x, 0.0, uOrigin.z);
  vNormW = normalize(mat3(modelMatrix) * normal);
  vDepth = aDepth;
  vec4 mvPosition = viewMatrix * wLocal;
  vViewDepth = vec2(-mvPosition.z, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  #include <fog_vertex>
}
)GLSL";

const char* const kBasinBedFrag = R"GLSL(
varying vec3 vWorld;
varying vec3 vNormW;
varying float vDepth;
varying vec2 vViewDepth;
#include <fog_pars_fragment>

uniform float uClock, uWaterY, uWindForce;
uniform vec4 uClimate;
uniform vec3 uSunDir, uSunColor, uSkyZenith, uSkyHorizon;
uniform sampler2D uWindMap;
uniform sampler2D uCausticAtlas;
uniform sampler2D uWake1Map, uWake2Map;
uniform vec4 uWake1Region, uWake2Region, uWake1Pose, uWake2Pose;

float bSat(float x) { return clamp(x, 0.0, 1.0); }

vec2 hash22(vec2 p) {
  vec3 p3 = fract(vec3(p.xyx) * vec3(0.1031, 0.1030, 0.0973));
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.xx + p3.yz) * p3.zy);
}
float hash12(vec2 p) {
  vec3 p3 = fract(vec3(p.xyx) * 0.1031);
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.x + p3.y) * p3.z);
}
float vnoise(vec2 p) {
  vec2 i = floor(p), f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(hash12(i), hash12(i + vec2(1.0, 0.0)), f.x),
             mix(hash12(i + vec2(0.0, 1.0)), hash12(i + vec2(1.0, 1.0)), f.x), f.y);
}

// Multi-mineral rounded cobbles & gravel bed (`shingle.js` natural river/lake cobble palette)
void evalShingle(vec2 xz, float depth, out vec3 albedo, out vec3 nPerturb) {
  vec2 sandCoord = xz * 1.35;
  float sandN = vnoise(sandCoord) * 0.55 + vnoise(sandCoord * 3.7 + 4.1) * 0.30 + vnoise(sandCoord * 11.0) * 0.15;
  // Warm sunlit golden-olive alluvial gravel/sand base
  vec3 sandCol = mix(vec3(0.24, 0.20, 0.14), vec3(0.46, 0.39, 0.27), sandN);

  // Two interlocking Voronoi cobble layers (larger smooth stones + smaller river pebbles)
  vec3 cobbleCol = sandCol;
  vec2 grad = vec2(0.0);
  float cobbleWeight = smoothstep(-0.08, 0.35, depth) * (1.0 - smoothstep(2.2, 4.0, depth));
  for (int layer = 0; layer < 2; layer++) {
    float scale = (layer == 0) ? 2.65 : 6.4;
    vec2 p = xz * scale + float(layer) * vec2(19.3, 7.1);
    vec2 ip = floor(p), fp = fract(p);
    float d1 = 8.0, d2 = 8.0;
    vec2 bestVec = vec2(0.0);
    vec2 bestId = ip;
    for (int j = -1; j <= 1; j++) {
      for (int i = -1; i <= 1; i++) {
        vec2 g = vec2(float(i), float(j));
        vec2 rnd = hash22(ip + g);
        vec2 o = g + 0.18 + 0.64 * rnd - fp;
        // Slightly elliptical pebble shape
        float ang = rnd.x * 6.28318;
        vec2 cs = vec2(cos(ang), sin(ang));
        vec2 rot = vec2(o.x * cs.x - o.y * cs.y, (o.x * cs.y + o.y * cs.x) * (1.2 + 0.45 * rnd.y));
        float d = dot(rot, rot);
        if (d < d1) {
          d2 = d1;
          d1 = d;
          bestVec = o;
          bestId = ip + g;
        } else if (d < d2) {
          d2 = d;
        }
      }
    }
    float edge = sqrt(d2) - sqrt(d1);
    float stone = smoothstep(0.03, 0.16, edge);
    float h = hash12(bestId * 1.73 + float(layer) * 41.0);
    float h2 = hash12(bestId * 3.19 + 11.7);
    // Natural Sierra / Fulda cobble minerals: quartz, granodiorite, warm ochre, slate basalt
    vec3 mineral = (h < 0.25) ? vec3(0.56, 0.51, 0.42) :
                   (h < 0.55) ? vec3(0.36, 0.33, 0.28) :
                   (h < 0.80) ? vec3(0.45, 0.34, 0.22) :
                                vec3(0.20, 0.21, 0.20);
    mineral *= 0.82 + 0.34 * h2;
    // Slight dark algae/moss patination in deeper water
    mineral = mix(mineral, mineral * vec3(0.76, 0.88, 0.68), smoothstep(0.4, 2.0, depth) * 0.35 * h2);
    float mask = stone * (layer == 0 ? 0.78 : 0.48) * (0.35 + 0.65 * cobbleWeight);
    cobbleCol = mix(cobbleCol, mineral, mask);
    grad += bestVec * (mask * (layer == 0 ? 0.55 : 0.32));
  }
  // Wet shoreline darkening right near waterline
  float wet = smoothstep(-0.22, 0.08, depth);
  albedo = cobbleCol * mix(1.0, 0.72, wet * 0.45);
  nPerturb = normalize(vec3(-grad.x, 1.0, -grad.y));
}

// Receiver-space dual-layer dancing caustics sampling live SpectralWaveSim windMap (`caustics.js::bedFocus`)
float evalBedCaustics(vec2 xz, float depth, vec3 sunDir) {
  if (depth <= 0.015 || sunDir.y <= 0.02) return 1.0;
  // Refracted sun ray inside water (IOR 1.333)
  float sin2 = max(0.0, 1.0 - sunDir.y * sunDir.y);
  float cosW = sqrt(max(0.15, 1.0 - sin2 / (1.333 * 1.333)));
  vec2 entry = xz + (sunDir.xz / (1.333 * cosW)) * depth;

  vec2 uv0 = entry / 26.4;
  vec2 uv1 = entry / 5.82;
  vec4 wC = texture(uWindMap, uv0) - 0.5;
  vec4 wS = texture(uWindMap, uv1) - 0.5;
  // Finite difference divergence of surface slope -> caustic focusing Jacobian
  float eps = 0.014;
  vec2 dX = (texture(uWindMap, uv1 + vec2(eps, 0.0)).ba - texture(uWindMap, uv1 - vec2(eps, 0.0)).ba);
  vec2 dZ = (texture(uWindMap, uv1 + vec2(0.0, eps)).ba - texture(uWindMap, uv1 - vec2(0.0, eps)).ba);
  float div = -(dX.x + dZ.y) * (0.65 + 0.85 * uWindForce);
  float focus = clamp(1.0 + div * min(depth, 2.2) * 1.35, 0.38, 2.45);

  // Fine high-frequency capillary Voronoi caustic filaments (`causticAtlas` advected by wave slope)
  vec2 warp = (wC.rg * 0.6 + wS.ba * 0.4) * min(depth, 1.8) * 1.4;
  vec2 cUv1 = entry * 0.24 + warp + vec2(uClock * 0.022, -uClock * 0.017);
  vec2 cUv2 = entry * 0.41 - warp * 0.7 + vec2(-uClock * 0.019, uClock * 0.025) + vec2(0.37, 0.61);
  float net1 = texture(uCausticAtlas, cUv1).r;
  float net2 = texture(uCausticAtlas, cUv2).g;
  float net = pow(bSat(net1 * 0.62 + net2 * 0.56), 1.35);

  float vis = smoothstep(0.02, 0.24, depth) * (1.0 - smoothstep(2.6, 5.2, depth)) *
              smoothstep(0.04, 0.24, sunDir.y) * (1.0 - 0.82 * uClimate.y);
  float factor = mix(1.0, clamp(focus * (0.68 + 1.48 * net), 0.36, 2.85), vis);
  return factor;
}

// Hull shadows cast onto submerged shallow bed (`hull-light.js`)
float evalHullShadow(vec2 xz, float depth, vec3 sunDir) {
  float shade = 0.0;
  vec2 shift = (sunDir.xz / max(0.25, sunDir.y)) * max(0.0, depth);
  vec2 p = xz + shift;
  if (uWake1Pose.x < 1e4) {
    vec2 r = p - uWake1Pose.xy;
    vec2 q = vec2(dot(r, vec2(uWake1Pose.w, -uWake1Pose.z)), dot(r, uWake1Pose.zw));
    vec2 e = q / vec2(0.86, 2.18);
    shade = max(shade, 1.0 - smoothstep(0.62, 1.18, dot(e, e)));
  }
  if (uWake2Pose.x < 1e4) {
    vec2 r = p - uWake2Pose.xy;
    vec2 q = vec2(dot(r, vec2(uWake2Pose.w, -uWake2Pose.z)), dot(r, uWake2Pose.zw));
    vec2 e = q / vec2(0.36, 1.42);
    shade = max(shade, 1.0 - smoothstep(0.60, 1.15, dot(e, e)));
  }
  return shade * (1.0 - 0.72 * uClimate.y);
}

void main() {
  // Smooth feathered edge into surrounding real Kassel terrain at shoreline
  float alpha = smoothstep(-0.22, 0.04, vDepth);
  if (alpha < 0.004) discard;
  vec3 albedo, nLoc;
  evalShingle(vWorld.xz, vDepth, albedo, nLoc);
  vec3 N = normalize(mix(vNormW, nLoc, 0.55));
  vec3 L = normalize(uSunDir);
  float ndl = max(0.0, dot(N, L));

  float caustic = evalBedCaustics(vWorld.xz, vDepth, L);
  float hullSh = evalHullShadow(vWorld.xz, vDepth, L);

  // Downwelling spectral transmission through water column to bed (`lake-optics.js`)
  float clarity = clamp(uClimate.z, 0.4, 1.6);
  float sin2 = max(0.0, 1.0 - L.y * L.y);
  float cosW = sqrt(max(0.15, 1.0 - sin2 / (1.333 * 1.333)));
  float downPath = max(0.0, vDepth) / cosW;
  vec3 sunTrans = exp(-vec3(0.298, 0.058, 0.044) * downPath / clarity);
  vec3 diffTrans = exp(-(vec3(0.298, 0.058, 0.044) + 0.03) * max(0.0, vDepth) * 1.193 / clarity);

  vec3 direct = uSunColor * (ndl * 1.28 * caustic * (1.0 - 0.76 * hullSh)) * sunTrans * (1.0 - 0.78 * uClimate.y);
  vec3 ambient = mix(uSkyHorizon * 0.28, uSkyZenith * 0.48, 0.5 + 0.5 * N.y) * diffTrans * (0.68 + 0.32 * (1.0 - 0.35 * hullSh));
  vec3 color = albedo * (direct + ambient);

  // Subtle lake bed diffuse return boost (`bedReturnGLSL` from lake-optics.js)
  vec3 tau = (max(0.0, vDepth) / clarity) * (vec3(0.298, 0.058, 0.044) + 0.03);
  vec3 poly = 1.0 + tau * (5.8254 + tau * (2.6168 + 29.6214 * tau));
  color *= poly / max(vec3(0.2), poly - 0.47459 * min(color, vec3(0.81)));

  // Alpha encodes wet bed tag cleanly
  gl_FragColor = vec4(color, alpha);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <fog_fragment>
}
)GLSL";

// ---- Double-Sided 3D Vertex-Displaced Sierra Basin Water Surface Shader ----
// Above water (gl_FrontFacing): full optics.js + lake-optics.js + true sceneColor/sceneDepth
//   refraction + planar reflections + anisotropic GGX + live FFT windMap + dual 60Hz PDE wakes
//   + persistent FoamSolver + propellerWash + hull contact shadow + RainRippleMap.
// Below water (!gl_FrontFacing): exact dive.js::underWindow + 128-bin Snell's Window valleyRim
//   + Total Internal Reflection of sunlit pebbled bed + underwater foam/bubble underside!
const char* const kBasinWaterVert = R"GLSL(
uniform vec3 uOrigin;
uniform float uClock, uWaterY, uWindForce;
uniform vec2 uFocusCenter;
uniform vec4 uBasinParams; // centerX, centerZ, invRx, invRz
uniform sampler2D uWindHeight;
uniform sampler2D uWake1State, uWake2State;
uniform vec4 uWake1Region, uWake2Region, uWake1Residual, uWake1Pose;

varying vec3 vWorld;
varying vec3 vWorldLocal;
varying vec4 vClip;
varying vec4 vMirror;
varying vec2 vHull1;
varying float vWaveH;
varying float vEdgeFade;

uniform mat4 uReflVP;
#include <fog_pars_vertex>

float sampleWakeH(sampler2D ws, vec4 reg, vec2 xz) {
  if (reg.z <= 0.0) return 0.0;
  vec2 q = (xz - reg.xy) * reg.z + 0.5;
  if (q.x <= 0.005 || q.x >= 0.995 || q.y <= 0.005 || q.y >= 0.995) return 0.0;
  return textureLod(ws, q, 0.0).r;
}

void main() {
  // Position local grid around active focus (snap to 0.5 m to avoid swimming vertices)
  vec2 snapFocus = floor(uFocusCenter * 2.0 + 0.5) * 0.5;
  vec2 worldXZ = position.xz + snapFocus;

  // Basin boundary distance fade so water smoothly meets terrain shoreline
  vec2 bRel = (worldXZ - uBasinParams.xy) * uBasinParams.zw;
  float rNorm = length(bRel);
  vEdgeFade = 1.0 - smoothstep(0.92, 1.04, rNorm);

  // Live GPU Stockham FFT wave height (Band 0: 26.4 m, Band 1: 5.82 m)
  vec2 hSpec = textureLod(uWindHeight, worldXZ / 26.4, 0.0).rg;
  float hBand1 = textureLod(uWindHeight, worldXZ / 5.82, 0.0).g;
  float windAmp = (0.35 + 0.65 * clamp(uWindForce, 0.25, 1.8)) * vEdgeFade;
  float hWave = (hSpec.r * 0.92 + hBand1 * 0.42) * windAmp;

  // 4-mode lake swell modulation (lake-swell.js)
  hWave += windAmp * 0.028 * (
    0.50 * sin(worldXZ.x * 0.113 + worldXZ.y * 0.047 + uClock * 0.84) +
    0.35 * cos(worldXZ.x * 0.092 - worldXZ.y * 0.104 + uClock * 0.71) +
    0.25 * sin(worldXZ.x * 0.197 + worldXZ.y * 0.143 - uClock * 1.09)
  );

  // Live 60 Hz PDE wake vertex displacement from BOTH launch and kayak!
  float w1 = sampleWakeH(uWake1State, uWake1Region, worldXZ);
  float w2 = sampleWakeH(uWake2State, uWake2Region, worldXZ);
  hWave += (w1 + w2) * vEdgeFade;

  vWaveH = hWave;
  vWorld = vec3(worldXZ.x, uWaterY + hWave, worldXZ.y);
  vWorldLocal = vWorld - vec3(uOrigin.x, 0.0, uOrigin.z);

  // Local hull coords for launch contact shadow & propeller wash
  if (uWake1Pose.x < 1e4) {
    vec2 r = worldXZ - uWake1Pose.xy;
    vHull1 = vec2(dot(r, vec2(uWake1Pose.w, -uWake1Pose.z)), dot(r, uWake1Pose.zw));
  } else {
    vHull1 = vec2(1e4);
  }

  vMirror = uReflVP * vec4(vWorld, 1.0);
  vec4 mvPosition = viewMatrix * vec4(vWorldLocal, 1.0);
  vClip = projectionMatrix * mvPosition;
  gl_Position = vClip;
  #include <fog_vertex>
}
)GLSL";

const char* const kBasinWaterFrag = R"GLSL(
varying vec3 vWorld;
varying vec3 vWorldLocal;
varying vec4 vClip;
varying vec4 vMirror;
varying vec2 vHull1;
varying float vWaveH;
varying float vEdgeFade;

uniform float uClock, uWaterY, uWindForce, uReflReady;
uniform vec2 uWindDir, uClipPlanes, uViewportSize;
uniform mat4 uProjMatrix;
#include <fog_pars_fragment>
uniform vec4 uClimate; // warm, storm, clarity, polarizer
uniform vec3 uSunDir, uSunColor, uSkyZenith, uSkyHorizon;
uniform sampler2D uSurfAtlas, uFoamAtlas, uWindMap;
uniform highp sampler2DArray uFlowArray;
uniform vec4 uFlowBounds;
uniform sampler2D uWake1Map, uWake1Drift, uWake2Map;
uniform vec4 uWake1Region, uWake1Residual, uWake1Advect, uWake1Pose;
uniform vec4 uWake2Region, uWake2Residual, uWake2Pose;
uniform sampler2D uFoamMap;
uniform vec4 uFoamRegion;
uniform sampler2D uRainMap;
uniform vec4 uRainArea;
uniform sampler2D uReflMap, uReflDepth;
uniform mat4 uReflVP, uReflInvVP;
uniform sampler2D uSceneColor, uSceneDepth;
uniform bool uSubmerged, uWaterline;
uniform vec4 uSkyline[64];

float swSat(float x) { return clamp(x, 0.0, 1.0); }
float swSm(float a, float b, float x) {
  float t = clamp((x - a) / max(1e-5, b - a), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

// Exact dielectric air-water film Fresnel (IOR 1.333, optics.js)
float swFilmFresnel(float vDotN, float path) {
  float v = clamp(vDotN, 0.0, 1.0);
  float t = sqrt(0.43722 + 0.56278 * v * v);
  float rs = (v - 1.333 * t) / max(1e-4, v + 1.333 * t);
  float rp = (t - 1.333 * v) / max(1e-4, t + 1.333 * v);
  float f = 0.5 * (rs * rs + rp * rp);
  return f * (0.43 + 0.57 * swSm(0.0, 0.13, path));
}

float linearizeDepth(float d) {
  float zNdc = d * 2.0 - 1.0;
  return (2.0 * uClipPlanes.x * uClipPlanes.y) /
         max(1e-4, uClipPlanes.y + uClipPlanes.x - zNdc * (uClipPlanes.y - uClipPlanes.x));
}

// Analytical sky dome fallback matching DriveSim sky + warm sunset glow
vec3 swSkyDome(vec3 R, vec3 L) {
  float ry = clamp(R.y, 0.0, 1.0);
  vec3 sky = mix(uSkyZenith, uSkyHorizon, pow(1.0 - ry, 3.0));
  float sunLow = 1.0 - swSm(0.04, 0.42, L.y);
  sky += vec3(0.42, 0.17, 0.05) * (sunLow * pow(1.0 - ry, 5.2) * (0.65 + 0.35 * uClimate.x));
  float sd = max(dot(R, L), 0.0);
  sky += uSunColor * (pow(sd, 8.0) * 0.16 + pow(sd, 64.0) * 0.40) * swSm(-0.04, 0.12, L.y) * (1.0 - 0.85 * uClimate.y);
  return sky;
}

// 128-bin Snell's Window skyline silhouette (exact port of snell.js::valleyRim)
vec2 skylineSilhouette(int i) {
  vec4 pair = uSkyline[(i >> 1) & 63];
  return (i & 1) == 0 ? pair.xy : pair.zw;
}
vec3 valleyRim(vec3 ray, vec3 L, float sunlight) {
  vec2 az = ray.xz * inversesqrt(1e-6 + dot(ray.xz, ray.xz));
  float angle = 128.0 + 20.371833 * atan(az.x, az.y + 1e-5);
  int idx = int(angle);
  vec2 lim = mix(skylineSilhouette(idx), skylineSilhouette(idx + 1), fract(angle));
  vec2 uv = az * vec2(0.54, 0.69) + vec2(ray.y * 0.07, ray.y * 0.82);
  vec4 branch = textureLod(uSurfAtlas, uv, 0.32);
  vec4 leaves = textureLod(uSurfAtlas, uv * vec2(4.2, 6.73), 1.29);
  float edge = lim.x - ray.y + 0.113 * (branch.b - 0.5) + 0.121 * (leaves.b - 0.5) + 0.052 * (leaves.r - 0.5);
  float crown = swSm(-0.007, 0.014, edge);
  float wall = lim.y - ray.y + 0.042 * (branch.b - 0.5);
  float stone = swSm(-0.026, 0.014, wall);
  float mountain = 1.0 - swSm(0.19, 0.29, ray.y - 0.084 * (branch.g - 0.5));
  float uplight = 0.42 + 0.72 * swSat(0.16 - dot(az, L.xz));
  float fissure = swSm(0.22, 0.82, branch.g + 0.37 * (leaves.b - 0.5));
  float leaf = swSm(0.24, 0.81, leaves.r + 0.59 * (branch.r - 0.5));
  vec3 granite = mix(vec3(0.017, 0.024, 0.032), vec3(0.105, 0.111, 0.104), fissure);
  vec3 pine = mix(vec3(0.008, 0.019, 0.015), vec3(0.075, 0.111, 0.05), leaf) * (0.56 + 1.48 * branch.b);
  float distant = 1.0 - swSm(0.22, 0.62, lim.x);
  vec3 ridge = vec3(0.093, 0.129, 0.165) * (0.55 + 0.93 * branch.g);
  pine = mix(pine, ridge, 0.52 * distant);
  vec3 cover = mix(mix(ridge, pine, crown), granite, stone) * (0.55 + 0.72 * uplight * (1.0 - 0.85 * uClimate.y));

  float face = swSat(dot(ray, L));
  vec3 sky = mix(vec3(0.254, 0.348, 0.487), vec3(0.042, 0.099, 0.238), swSm(0.15, 0.78, ray.y));
  float forward = pow(face, 6.0);
  sky += vec3(0.186, 0.178, 0.154) * forward;
  float slant = 1.0 - swSat(ray.y);
  vec3 dusk = mix(vec3(0.039, 0.070, 0.161), vec3(0.218, 0.334, 0.683), slant * slant);
  sky = mix(sky, dusk + vec3(0.474, 0.297, 0.192) * forward, uClimate.x);
  sky = mix(sky, vec3(0.121, 0.172, 0.193), uClimate.y);
  vec3 tint = mix(vec3(1.0, 0.942, 0.81), vec3(1.0, 0.543, 0.251), uClimate.x);
  sky += tint * sunlight * (0.62 * pow(face, 114.0) + 8.6 * pow(face, 9200.0)) * (1.0 - 0.99 * uClimate.y);
  return mix(sky, cover, max(mountain, max(crown, stone)));
}

// Wake coordinate transform with sub-step residual alignment (`wake.js::wakeCoord`)
vec2 wakeCoordOf(vec2 worldXZ, vec4 reg, vec4 res, vec4 pose, bool isMotor) {
  vec2 r = worldXZ - pose.xy;
  float r2 = dot(r, r);
  float w = 1.0 - swSm(isMotor ? 5.5 : 1.85, isMotor ? 24.0 : 11.0, r2);
  vec2 d = (res.z - 1.0) * r + res.w * vec2(r.y, -r.x);
  return (worldXZ - reg.xy + w * (d - res.xy)) * reg.z;
}

vec4 sampleWakeResolved(sampler2D wMap, vec4 reg, vec4 res, vec4 pose, bool isMotor, vec2 worldXZ, out vec2 outUv) {
  outUv = vec2(-1.0);
  if (reg.z <= 0.0) return vec4(0.0);
  vec2 q = wakeCoordOf(worldXZ, reg, res, pose, isMotor);
  if (max(abs(q.x), abs(q.y)) > 0.496) return vec4(0.0);
  q += 0.5;
  outUv = q;
  vec4 w = texture(wMap, q);
  vec2 slope = clamp(w.rg * (0.48 / max(reg.w, 0.02)), vec2(-0.57), vec2(0.57));
  return vec4(slope, w.ba);
}

// Anisotropic dual-lobe GGX sun reflection + low-sun golden arc (`optics.js::directSun`)
vec3 swDirectSun(vec3 V, vec3 N, vec3 L, vec2 longSlope, float rough, float windForce,
                 float dist, float arcFresnel, float vis, float warm, float normalVar) {
  float nv = swSat(dot(N, V));
  float nl = swSat(dot(N, L));
  vec3 R = N * (2.0 * nv) - V;
  float ldotr = swSat(dot(R, L));
  vec3 toRay = R - L * ldotr;
  vec3 closest = normalize(L + toRay * min(1.0, 0.00465 / sqrt(max(1e-6, dot(toRay, toRay)))));
  vec3 H = normalize(V + closest);
  float nh = swSat(dot(N, H));
  float hv = swSat(dot(H, V));
  float fresnel = 0.0204 + 0.9796 * pow(1.0 - hv, 5.0);

  float a = 0.009 + 0.014 * rough + 0.028 * swSm(8.0, 50.0, dist);
  float aa = a * a + min(0.0034, 0.039 * normalVar);
  float ratio = 1.0 + 0.208 * min(1.0, windForce) * (1.0 - rough);
  vec3 tangent = normalize(vec3(0.25708, 0.0, 0.96639) - N * dot(vec3(0.25708, 0.0, 0.96639), N));
  float along = dot(tangent, H);
  float residual = max(0.0, 1.0 - nh * nh);
  float along2 = min(residual, (along * along) / max(0.001, dot(tangent, tangent)));
  float dn = along2 / ratio + (residual - along2) * ratio + nh * nh * aa;
  float D = aa / (3.14159265 * dn * dn);
  float mask = swSm(0.001, 0.09, nl) * swSm(0.0, 0.047, nv);
  float refl = min(25.0, D * fresnel * 0.183 / max(0.19, nv));
  float shoulder = 0.632 * pow(nh, 320.0) * (0.124 + 0.68 * fresnel);

  float spread = 1.0 - swSm(0.226, 0.415, L.y);
  float haze = 0.0;
  if (spread > 0.0) {
    vec3 planeN = normalize(N + vec3(longSlope.x, 0.0, longSlope.y));
    vec3 face = normalize(mix(planeN, N, 0.092));
    vec3 groupRay = normalize(face * (2.0 * dot(V, face)) - V);
    vec3 src = mix(R, groupRay, 0.74);
    vec2 srcXZ = src.xz + 1e-5;
    vec2 sunXZ = L.xz + 1e-5;
    float phi = swSat(dot(srcXZ, sunXZ) / max(1e-6, length(srcXZ) * length(sunXZ)));
    float elev = src.y - 0.61 * L.y;
    float lphi = log2(max(1e-6, phi));
    float ev = 1.442695 * elev * elev;
    float close = swSm(0.143, 0.34, V.y);
    float hl = 0.255 * exp2(lphi * 15.0 - ev * 48.0) +
               3.92 * exp2(lphi * (29.0 + 92.0 * close) - ev * (723.0 + 2090.0 * close)) +
               3.51 * exp2(lphi * 58.0 - ev * 12.0);
    haze = hl * (arcFresnel * 2.15 + 0.024) * spread * (1.0 - 0.55 * close);
  }
  float clear = vis * vis * (1.0 - 0.52 * spread);
  float distFade = 1.0 - 0.75 * swSm(55.0, 180.0, dist);
  vec3 warmth = mix(vec3(1.0, 0.956, 0.908), vec3(1.0, 0.52, 0.19), clamp(warm, 0.0, 1.0));
  return warmth * ((refl + shoulder) * mask * clear + haze * (0.49 + 0.51 * vis)) * distFade;
}

void main() {
  if (vEdgeFade <= 0.002) discard;

  vec3 toCam = cameraPosition - vWorldLocal;
  float dist = length(toCam);
  vec3 V = toCam / max(dist, 1e-4);
  vec3 L = normalize(uSunDir);
  vec2 screenUV = gl_FragCoord.xy / max(vec2(1.0), uViewportSize);

  // Sample flow map (4-layer GL_TEXTURE_2D_ARRAY)
  vec2 flowVel = vec2(0.0);
  float mapDepth = 2.4;
  float silt = 0.04;
  if (uFlowBounds.z > 0.0) {
    vec2 fuv = clamp((vWorld.xz - uFlowBounds.xy) * uFlowBounds.zw, vec2(0.002), vec2(0.998));
    flowVel = texture(uFlowArray, vec3(fuv, 0.0)).zw;
    vec4 ld = texture(uFlowArray, vec3(fuv, 2.0));
    mapDepth = ld.g;
    silt = ld.b;
  }

  // Multi-scale live GPU wave normal synthesis:
  // 1) Live Stockham FFT dual-band windMap (26.4 m & 5.82 m)
  // 2) Fine advected capillary ripples from surfAtlas
  // 3) Live 60 Hz PDE wakes from Launch AND Kayak
  // 4) Optional GPU capillary-gravity RainRippleMap when storm > 0
  float fine = 1.0 - swSm(22.0, 190.0, dist);
  float mid = 1.0 - swSm(85.0, 440.0, dist);
  vec2 wDir = length(uWindDir) > 1e-4 ? normalize(uWindDir) : normalize(vec2(0.72, -0.69));
  vec4 spec0 = texture(uWindMap, vWorld.xz / 26.4) - 0.5;
  vec4 spec1 = texture(uWindMap, vWorld.xz / 5.82) - 0.5;
  vec2 longSlope = spec0.rg * (0.58 * uWindForce * mid);
  vec2 shortSlope = spec1.ba * (0.42 * uWindForce * fine);

  vec4 cap1 = texture(uSurfAtlas, vWorld.xz * 0.48 - wDir * (uClock * 0.14) - flowVel * (uClock * 0.08));
  vec4 cap2 = texture(uSurfAtlas, vWorld.xz * 1.15 + vec2(wDir.y, -wDir.x) * (uClock * 0.19));
  vec2 capSlope = ((cap1.rg - 0.5) * 0.10 + (cap2.rg - 0.5) * 0.055) * (0.4 + 0.6 * uWindForce) * fine;

  vec2 wake1Uv, wake2Uv;
  vec4 trail1 = sampleWakeResolved(uWake1Map, uWake1Region, uWake1Residual, uWake1Pose, true, vWorld.xz, wake1Uv);
  vec4 trail2 = sampleWakeResolved(uWake2Map, uWake2Region, uWake2Residual, uWake2Pose, false, vWorld.xz, wake2Uv);

  vec2 rainSlope = vec2(0.0);
  if (uRainArea.w > 0.005) {
    vec2 ruv = (vWorld.xz - uRainArea.xy) * uRainArea.z + 0.5;
    vec2 rs = (texture(uRainMap, ruv).rg - 0.5) * 2.0;
    rainSlope = rs * (0.34 * uRainArea.w * fine);
  }

  vec2 slope = longSlope + shortSlope + capSlope + trail1.rg + trail2.rg + rainSlope;
  slope += 0.18 * trail1.a * (cap1.rg - 0.5) + 0.09 * trail2.a * (cap1.rg - 0.5);
  vec3 N = normalize(vec3(-slope.x, 1.0, -slope.y));

  float sunVis = swSm(-0.04, 0.14, L.y) * (1.0 - 0.78 * uClimate.y);
  float clarity = clamp(uClimate.z, 0.4, 1.6);

  // =========================================================================
  // BRANCH A: UNDERWATER LOOKING UP (`!gl_FrontFacing`) -> Exact `dive.js::underWindow` + Snell's Window!
  // =========================================================================
  if (!gl_FrontFacing) {
    // Discard triangles inside the 0.204 m spherical dome port radius so the meniscus meets the wave cleanly
    if (uWaterline && dist < 0.23) discard;

    vec3 I = -V; // ray from eye toward underside of surface
    vec3 Ndown = -N;
    float c = swSat(dot(V, Ndown));
    vec3 exitRay = refract(I, Ndown, 1.333);
    float ct2 = 1.0 - 1.333 * 1.333 * (1.0 - c * c);
    float ct = sqrt(max(0.0, ct2));
    float sPol = (1.333 * c - ct) / max(0.001, 1.333 * c + ct);
    float pPol = (c - 1.333 * ct) / max(0.001, c + 1.333 * ct);
    float f = mix(1.0, 0.5 * (sPol * sPol + pPol * pPol), swSm(0.001, 0.103, ct));

    // Refracted sky / 128-bin SkylineSnell horizon seen THROUGH Snell's Window (`dive.js::outsideWater`)
    vec3 outside = valleyRim(exitRay, L, sunVis);
    if (ct > 0.22 && dist > 1.2) {
      vec4 skyPos = uProjMatrix * vec4(mat3(viewMatrix) * exitRay, 0.0);
      vec2 skyUV = 0.5 + 0.5 * skyPos.xy / max(0.001, skyPos.w);
      float edge = max(abs(skyUV.x - 0.5), abs(skyUV.y - 0.5));
      if (edge < 0.44 && skyPos.w > 0.001) {
        float trust = (1.0 - swSm(0.24, 0.44, edge)) * swSm(0.22, 0.52, ct) * swSm(1.2, 2.8, dist);
        vec3 sc = textureLod(uSceneColor, clamp(skyUV, vec2(0.005), vec2(0.995)), 0.0).rgb;
        outside = mix(outside, sc, trust * 0.55);
      }
    }

    // Total Internal Reflection (TIR) outside the 48.6-deg Snell cone -> deep emerald lake body & sunlit bed caustic bounce
    // (NEVER sample above-water uReflMap here — TIR reflects the submerged volume below!)
    vec3 R = reflect(I, Ndown);
    float path = min(14.0, max(0.5, mapDepth) / max(0.14, -R.y));
    vec3 deepBody = vec3(0.010, 0.072, 0.088) * (0.45 + 0.55 * sunVis);
    float shelf = 1.0 - swSm(1.0, 4.2, mapDepth);
    vec2 bedHitXZ = vWorld.xz + R.xz * min(path, 6.0);
    float tirCaust = texture(uSurfAtlas, bedHitXZ * 0.34 + 0.05 * cap1.rg + uClock * vec2(0.02, -0.016)).b;
    vec3 shallowBed = vec3(0.055, 0.185, 0.165) * (0.65 + 0.70 * tirCaust * sunVis);
    vec3 bedAtten = exp(-vec3(0.32, 0.115, 0.105) * path / clarity);
    vec3 bedCol = mix(deepBody, shallowBed, shelf * bedAtten);
    float focus = swSat(dot(-R, L));
    bedCol += mix(vec3(0.016, 0.058, 0.072), vec3(0.125, 0.148, 0.082), shelf) * sunVis * (0.24 + 0.58 * pow(focus, 8.0));

    vec3 col = mix(outside, bedCol, f);
    // Silver crest flash & forward scatter along Snell's Window rim
    vec3 sunIn = -refract(-L, vec3(0.0, 1.0, 0.0), 0.7502);
    float back = swSat(dot(I, sunIn));
    float flash = swSat(dot(I, -refract(-L, N, 0.7502)));
    float silver = pow(back, 10.0) * (0.11 + 0.77 * pow(1.0 - ct, 2.0)) + 0.35 * pow(flash, 114.0);
    col += sunVis * vec3(1.01, 0.97, 0.66) * silver * mix(0.35, 1.18, swSm(0.45, 0.81, c)) * (1.0 - 0.92 * uClimate.y);

    // Underside of aerated propeller/kayak foam sheet seen from below (2-octave organic bubble veil)
    vec2 ufp = vWorld.xz + trail1.xy * 0.13;
    vec3 edgeFilm1 = texture(uFoamAtlas, ufp * 0.52 + uClock * vec2(0.022, -0.015)).rgb;
    vec3 edgeFilm2 = texture(uFoamAtlas, mat2(0.80, -0.60, 0.60, 0.80) * ufp * 1.38 - uClock * vec2(0.018, 0.026)).rgb;
    float wakeF = max(trail1.b + trail1.a * 0.35, trail2.b);
    float cloudMix = 0.52 * (edgeFilm1.g - 0.5) + 0.38 * (edgeFilm2.r - 0.5) + 0.22 * (edgeFilm2.b - 0.5);
    float wash = swSm(0.08, 0.78, wakeF + cloudMix) * swSm(0.015, 0.22, wakeF);
    vec3 foamUnder = mix(vec3(0.08, 0.17, 0.19), vec3(0.68, 0.82, 0.84), sunVis) * (0.68 + 0.36 * edgeFilm2.b);
    col = mix(col, foamUnder, wash * 0.72);

    // Underwater attenuation from surface point back to submerged camera
    vec3 atten = exp(-vec3(0.36, 0.145, 0.135) * dist / clarity);
    vec3 deepMist = vec3(0.012, 0.082, 0.098) * (0.45 + 0.55 * sunVis);
    col = mix(deepMist, col, atten);

    // 100% opaque underside water surface (Snell's Window + TIR completely replaces unrefracted above-water background!)
    gl_FragColor = vec4(col, 1.0);
    #include <tonemapping_fragment>
    #include <colorspace_fragment>
    return;
  }

  // =========================================================================
  // BRANCH B: ABOVE WATER (`gl_FrontFacing`) -> True Refraction + Optics + Wakes + Foam + Reflections
  // =========================================================================
  if (uWaterline && dist < 0.23) discard;
  float ndv = swSat(dot(N, V));
  vec3 refrRay = refract(-V, N, 0.7502);

  // True screen-space depth-guided refraction (`water.js::bedRay`)
  float sceneZ = linearizeDepth(textureLod(uSceneDepth, screenUV, 0.0).r);
  float waterZ = vClip.w;
  float basePath = max(0.0, sceneZ - waterZ);

  vec3 shiftView = mat3(viewMatrix) * refrRay * min(basePath, 2.8);
  vec4 projBed = vClip + uProjMatrix * vec4(shiftView, 0.0);
  vec2 toBed = (0.5 + 0.5 * projBed.xy / max(0.001, projBed.w)) - screenUV;
  // Damp screen-edge displacement & reject foreground objects above water
  float edgeMask = 1.0 - swSm(0.42, 0.495, max(abs(screenUV.x + toBed.x - 0.5), abs(screenUV.y + toBed.y - 0.5)));
  vec2 refrUV = clamp(screenUV + toBed * (0.55 * edgeMask * swSm(0.02, 0.28, basePath)), vec2(0.002), vec2(0.998));
  float refrSceneZ = linearizeDepth(textureLod(uSceneDepth, refrUV, 0.0).r);
  float refrPath = refrSceneZ - waterZ;
  if (refrPath <= 0.01) {
    refrUV = screenUV;
    refrPath = basePath;
  }
  float path = max(0.02, min(refrPath, 18.0));
  float drop = clamp(path * max(0.28, -refrRay.y), 0.02, max(mapDepth, 0.15));

  // Sample actual refracted opaque scene (pebbled bed, caustics, submerged boat hulls, bronze propeller!)
  vec3 bottom = textureLod(uSceneColor, refrUV, 0.0).rgb;

  // Spectral Beer-Lambert transmission + clear lake body scattering (`lake-optics.js`)
  vec3 ext = (vec3(0.298, 0.058, 0.044) + vec3(0.14)) / clarity;
  vec3 trans = exp(-ext * path);
  vec3 bodyScatter = (vec3(0.0032, 0.024, 0.021) + vec3(0.011, 0.036, 0.028) * exp(-0.55 * drop)) *
                     mix(vec3(0.18, 0.28, 0.35), vec3(1.0, 1.06, 1.0), sunVis);
  vec3 water = bottom * trans + bodyScatter * (vec3(1.0) - trans);

  // Subsurface propeller aerated bubble plume BELOW the glossy reflection (`water.js::propellerWash`)
  vec4 propBubbles = vec4(0.0);
  if (max(trail1.a, trail1.b) > 0.002 && wake1Uv.x >= 0.0) {
    vec2 drift = texture(uWake1Drift, wake1Uv).rg;
    vec2 q = vWorld.xz + drift + 0.095 * (cap2.gr - 0.5) + 0.092 * trail1.rg;
    float column = min(path, 0.24 / max(0.54, -refrRay.y));
    vec2 at = q + refrRay.xz * (0.5 * column);
    vec3 cloud = texture(uFoamAtlas, mat2(0.82, 0.57, -0.57, 0.82) * at * 0.41 - 0.026 * uClock + uWake1Advect.xy, 0.7).rgb;
    vec3 film = texture(uFoamAtlas, q * 0.87 + 0.038 * cap1.rg + uClock * vec2(-0.025, 0.013) + uWake1Advect.zw).rgb;
    float aft = -vHull1.y - 2.05;
    float core = (1.0 - swSm(0.27, 0.89, abs(vHull1.x) + 0.27 * (cap1.g - 0.5))) *
                 (1.0 - swSm(0.06, 1.42, aft + 0.38 * (cloud.b - 0.5)));
    float mass = cloud.r - 0.5, clump = cloud.b - 0.5, grain = film.b - 0.5;
    float plume = trail1.a + 0.077 * trail1.b;
    float flocs = max(0.0, 1.0 + 2.44 * mass + 2.34 * clump + 1.12 * grain);
    float tau = 2.43 * plume * column * (1.0 - 0.84 * core) * flocs;
    vec3 light = mix(vec3(0.089, 0.153, 0.165), vec3(0.32, 0.42, 0.40), sunVis) * (1.0 - 0.38 * uClimate.y);
    water = mix(water, light, tau / (1.0 + tau));

    float breaking = swSm(0.105, 0.34, trail1.a) * swSm(0.03, 0.15, trail1.b);
    float rafts = 0.39 * mass + 0.45 * (film.r - 0.5) + 0.36 * (cloud.g - 0.5) + 0.57 * clump + 0.59 * grain;
    float fresh = swSm(-0.084, 0.30, rafts + 0.058 * (trail1.a - 0.35));
    float islands = 0.88 * trail1.b + 0.22 * trail1.a + 0.65 * mass + 0.79 * clump + 0.56 * grain;
    float aged = swSm(0.36, 0.80, islands) * swSm(0.024, 0.23, trail1.b + 0.145 * trail1.a);
    float density = (1.0 - 0.94 * core) * max(0.34 * aged, 0.52 * fresh * breaking);
    vec3 bubCol = mix(vec3(0.18, 0.24, 0.28), vec3(0.84, 0.91, 0.90), mix(sunVis, 1.0, 0.10 * breaking)) *
                  (0.64 + 0.52 * grain + 0.18 * clump) * (1.0 - 0.35 * uClimate.y);
    propBubbles = vec4(bubCol, clamp(density, 0.0, 0.92));
  }

  // Planar reflection + analytical sky fallback via exact dielectric filmFresnel
  vec3 R = reflect(-V, N);
  R.y = max(R.y, 0.005);
  vec3 skyCol = swSkyDome(R, L);
  vec3 envCol = skyCol;
  if (uReflReady > 0.5) {
    vec4 rHit = uReflVP * vec4(vWorld + R * 32.0, 1.0);
    if (rHit.w > 0.001) {
      vec2 ruv = rHit.xy / rHit.w;
      float inside = swSm(0.0, 0.055, ruv.x) * swSm(0.0, 0.055, 1.0 - ruv.x) *
                     swSm(0.0, 0.055, ruv.y) * swSm(0.0, 0.055, 1.0 - ruv.y);
      if (inside > 0.001) {
        vec3 planar = texture(uReflMap, clamp(ruv, vec2(0.003), vec2(0.997)), -0.35).rgb;
        envCol = mix(skyCol, planar, inside);
      }
    }
  }
  float fresnel = swFilmFresnel(ndv, path);
  water = mix(water, envCol, clamp(fresnel * 0.95, 0.0, 0.97));

  // Anisotropic GGX direct sun reflection + golden-hour solar arc
  float rough = clamp(0.14 + 0.14 * uWindForce, 0.05, 0.85);
  float warm = max(uClimate.x, 1.0 - swSm(0.06, 0.36, L.y));
  water += uSunColor * swDirectSun(V, N, L, longSlope, rough, uWindForce, dist, fresnel, sunVis, warm, 0.3 + 0.7 * cap1.b);

  // Emerald forward-scattered crest light
  float crestGlow = swSm(0.02, 0.15, vWaveH) * swSm(0.10, 0.95, dot(-V, L)) * sunVis * (1.0 - fresnel);
  water += vec3(0.028, 0.215, 0.162) * crestGlow;

  // Hull meniscus contact shadow (`water.js::hullWater`)
  if (uWake1Pose.x < 1e4 && abs(vHull1.x) < 2.2 && abs(vHull1.y) < 3.4) {
    float u = clamp(vHull1.y / 2.05, -1.0, 1.0);
    float beam = u < 0.0 ? 0.76 - 0.096 * u * u : 0.76 * pow(max(1e-5, 1.0 - pow(u, 2.1)), 0.79);
    float gap = max(abs(vHull1.x) - beam, max(vHull1.y - 1.987, -2.05 + 0.154 * vHull1.x * vHull1.x - vHull1.y));
    float shadow = 1.0 - swSm(-0.12, 0.24, gap);
    water *= mix(vec3(1.0), vec3(0.11, 0.15, 0.17), shadow);
  }
  if (uWake2Pose.x < 1e4) {
    vec2 r2 = vWorld.xz - uWake2Pose.xy;
    vec2 h2 = vec2(dot(r2, vec2(uWake2Pose.w, -uWake2Pose.z)), dot(r2, uWake2Pose.zw));
    if (abs(h2.x) < 1.6 && abs(h2.y) < 2.5) {
      vec2 q2 = h2 * vec2(1.92, 0.71);
      float occ2 = 1.0 - swSm(0.18, 1.51, dot(q2, q2));
      water *= mix(vec3(1.0), vec3(0.12, 0.19, 0.24), occ2);
    }
  }

  // Kayak PDE surface foam lace
  if (trail2.b > 0.002) {
    vec2 q = vWorld.xz + 0.06 * (cap2.gr - 0.5) + 0.12 * trail2.rg;
    vec3 g1 = texture(uFoamAtlas, q * 0.48 - 0.02 * uClock).rgb;
    vec3 g2 = texture(uFoamAtlas, q * 1.05 + 0.05 * cap1.rg).rgb;
    float isl = 0.90 * trail2.b + 0.45 * (g1.r - 0.5) + 0.52 * (g2.g - 0.5);
    float den = swSm(0.18, 0.70, isl) * swSm(0.025, 0.30, trail2.b);
    vec3 bub = mix(vec3(0.16, 0.22, 0.26), vec3(0.84, 0.90, 0.89), sunVis) * (0.28 + 0.72 * g2.b);
    water = mix(water, bub, den * 0.78);
  }

  // Persistent advected FoamSolver organic frothy veil (`foam.js`)
  if (uFoamRegion.z > 0.0) {
    vec2 fuv = (vWorld.xz - uFoamRegion.xy) * uFoamRegion.z + 0.5;
    if (fuv.x > 0.02 && fuv.x < 0.98 && fuv.y > 0.02 && fuv.y < 0.98) {
      vec4 pf = texture(uFoamMap, fuv);
      if (pf.r > 0.03) {
        vec2 fpos = vWorld.xz + 0.14 * (cap2.gr - 0.5) - flowVel * (uClock * 0.09);
        vec3 lace1 = texture(uFoamAtlas, fpos * 0.52 + 0.04 * cap1.rg).rgb;
        vec3 lace2 = texture(uFoamAtlas, mat2(0.80, -0.60, 0.60, 0.80) * fpos * 1.28 + 0.06 * lace1.rg).rgb;
        float wisp = 0.84 * pf.r + 0.44 * (lace1.r - 0.5) + 0.34 * (lace2.g - 0.5) + 0.18 * (lace2.b - 0.5);
        float foamAlpha = swSm(0.24, 0.78, wisp) * swSm(0.04, 0.26, pf.r);
        vec3 foamCol = mix(vec3(0.20, 0.26, 0.29), vec3(0.88, 0.93, 0.92), sunVis) *
                       mix(vec3(1.0), vec3(1.14, 0.86, 0.68), warm) * (0.56 + 0.52 * lace2.b);
        water = mix(water, foamCol, clamp(foamAlpha * 0.64, 0.0, 0.78) * (1.0 - 0.24 * fresnel));
      }
    }
  }

  // Layer launch surface propeller wash bubbles on top of reflection
  water = mix(water, propBubbles.rgb, propBubbles.a);

  // Smooth shore edge feathering into land
  float shoreAlpha = vEdgeFade * swSm(0.0, 0.06, basePath);
  gl_FragColor = vec4(water, shoreAlpha);
  #include <tonemapping_fragment>
  #include <colorspace_fragment>
  #include <fog_fragment>
}
)GLSL";

// ---- Fullscreen Underwater Scattering, Volumetric God Rays, 3D Flecks & 13-Tap Meniscus Lens (`dive.js` + `waterline.js`) ----
const char* const kDiveMeniscusFrag = R"GLSL(
in vec2 vUv;
uniform highp sampler2D uBeauty;
uniform highp sampler2D uDepth;
uniform highp sampler2D uWindMap;
uniform highp sampler2D uWindHeight;
uniform mat4 uInvVP;
uniform vec3 uCamPos;
uniform vec2 uPx;
uniform vec2 uClipPlanes;
uniform vec3 uSunDir, uSunColor;
uniform vec4 uClimate;
uniform float uClock, uWaterY, uClearance, uExposure, uWindForce;
uniform bool uSubmerged, uWaterline, uToSrgb;

float dSat(float x) { return clamp(x, 0.0, 1.0); }

vec3 acesFilmic(vec3 x) {
  x *= uExposure / 0.6;
  const mat3 inMat = mat3(0.59719, 0.07600, 0.02840,
                          0.35458, 0.90834, 0.13383,
                          0.04823, 0.01566, 0.83777);
  const mat3 outMat = mat3( 1.60475, -0.10208, -0.00327,
                           -0.53108,  1.10813, -0.07276,
                           -0.07367, -0.00605,  1.07602);
  vec3 v = inMat * x;
  vec3 a = v * (v + 0.0245786) - 0.000090537;
  vec3 b = v * (0.983729 * v + 0.4329510) + 0.238081;
  return clamp(outMat * (a / b), 0.0, 1.0);
}
vec3 linearToSrgb(vec3 c) {
  vec3 lo = c * 12.92;
  vec3 hi = 1.055 * pow(max(c, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
  return mix(lo, hi, step(vec3(0.0031308), c));
}

float linearDepth(float d) {
  float z = d * 2.0 - 1.0;
  return (2.0 * uClipPlanes.x * uClipPlanes.y) /
         max(1e-4, uClipPlanes.y + uClipPlanes.x - z * (uClipPlanes.y - uClipPlanes.x));
}

vec3 rayForUv(vec2 uv) {
  vec4 ndc = vec4(uv * 2.0 - 1.0, 1.0, 1.0);
  vec4 worldFar = uInvVP * ndc;
  return normalize(worldFar.xyz / max(1e-5, worldFar.w) - uCamPos);
}

// Signed height of spherical camera port (radius 0.204 m, waterline.js) above live 3D displaced wave surface
float portSignedHeight(vec2 uv) {
  vec3 rd = rayForUv(uv);
  vec3 portPt = uCamPos + rd * 0.204;
  vec2 xz = portPt.xz;
  float hSpec = textureLod(uWindHeight, xz / 26.4, 0.0).r * 0.92 +
                textureLod(uWindHeight, xz / 5.82, 0.0).g * 0.42;
  float hSwell = 0.028 * (
    0.50 * sin(xz.x * 0.113 + xz.y * 0.047 + uClock * 0.84) +
    0.35 * cos(xz.x * 0.092 - xz.y * 0.104 + uClock * 0.71) +
    0.25 * sin(xz.x * 0.197 + xz.y * 0.143 - uClock * 1.09));
  float surfY = uWaterY + (hSpec + hSwell) * (0.35 + 0.65 * clamp(uWindForce, 0.25, 1.8));
  return portPt.y - surfY;
}

// Exact 5-tap tangent filter from waterline.js::lineTap
vec4 lineTap(vec2 pos, vec2 tangent) {
  return 0.38 * texture(uBeauty, pos) +
         0.23 * (texture(uBeauty, pos + tangent) + texture(uBeauty, pos - tangent)) +
         0.08 * (texture(uBeauty, pos + 2.0 * tangent) + texture(uBeauty, pos - 2.0 * tangent));
}

// 13-tap directional tent meniscus lens across the exact live 3D wave waterline (`waterline.js::glassLine`)
vec3 applyMeniscus(vec3 base, float gapCenter) {
  if (!uWaterline) return base;
  float bandMask = 1.0 - smoothstep(0.002, 0.011, abs(gapCenter));
  if (bandMask <= 0.002) return base;
  float span = max(4.0, 0.010 / max(uPx.y, 1e-5));
  vec2 stepY = vec2(0.0, span * uPx.y);
  vec2 stepX = vec2(span * uPx.x, 0.0);
  float gUp = portSignedHeight(vUv + stepY);
  float gDn = portSignedHeight(vUv - stepY);
  float gLt = portSignedHeight(vUv - stepX);
  float gRt = portSignedHeight(vUv + stepX);
  vec2 n = vec2(gRt - gLt, gUp - gDn);
  vec2 normal = (dot(n, n) > 1e-8) ? normalize(n) : vec2(0.0, 1.0);
  vec2 bend = normal * span * uPx;
  vec2 tangent = vec2(normal.y, -normal.x) * max(1.48, 0.22 * span) * uPx;
  vec4 a = lineTap(vUv + 0.22 * bend, tangent);
  vec4 b = lineTap(vUv - 0.22 * bend, tangent);
  vec4 d = lineTap(vUv + 0.55 * bend, tangent);
  vec4 e = lineTap(vUv - 0.55 * bend, tangent);
  float wet = 1.0 - smoothstep(-0.0065, 0.0065, gapCenter);
  float band = 4.0 * wet * (1.0 - wet);
  vec3 upper = mix(a.rgb, d.rgb, 0.45);
  vec3 lower = mix(b.rgb, e.rgb, 0.45);
  vec3 refracted = mix(upper, lower, smoothstep(0.18, 0.82, wet));
  float darkRim = smoothstep(0.28, 0.78, band) * (1.0 - 0.35 * wet);
  float filament = smoothstep(0.58, 0.96, band) * smoothstep(0.12, 0.58, wet);
  vec3 skyGlint = mix(vec3(0.45, 0.68, 0.82), uSunColor * 0.98, 0.42);
  return mix(base, refracted * (1.0 - 0.38 * darkRim) + skyGlint * (0.36 * filament), band * bandMask);
}

// 3D drifting underwater flecks (`dive.js` soft circular bokeh dust motes — zero cube-edge clipping)
float waterFlecks(vec3 camPos, vec3 rayDir, float maxDist) {
  float glow = 0.0;
  for (int i = 0; i < 6; i++) {
    float t = 0.55 + float(i) * 0.72;
    if (t >= maxDist) break;
    vec3 p = camPos + rayDir * t + vec3(sin(uClock * 0.35 + float(i)) * 0.12, -uClock * 0.035, cos(uClock * 0.28) * 0.12);
    vec3 cid = floor(p * 3.8);
    vec3 f = fract(p * 3.8) - 0.5;
    vec3 h = fract(sin(vec3(dot(cid, vec3(127.1, 311.7, 74.7)),
                            dot(cid, vec3(269.5, 183.3, 246.1)),
                            dot(cid, vec3(113.5, 271.9, 124.6)))) * 43758.5453);
    vec3 d = f - (h - 0.5) * 0.42;
    float cellWin = smoothstep(0.49, 0.24, max(abs(f.x), max(abs(f.y), abs(f.z))));
    float dotGlow = exp(-dot(d, d) * 160.0) * cellWin * smoothstep(0.68, 0.96, h.x);
    glow += dotGlow * (1.0 - t / 5.5);
  }
  return glow;
}

void main() {
  vec4 beauty = texture(uBeauty, vUv);
  vec3 col = beauty.rgb;

  if (!uSubmerged && !uWaterline) {
    if (uToSrgb) col = linearToSrgb(acesFilmic(col));
    gl_FragColor = vec4(col, 1.0);
    return;
  }

  vec3 rayDir = rayForUv(vUv);
  float rawD = texture(uDepth, vUv).r;
  float viewDist = linearDepth(rawD);
  vec3 L = normalize(uSunDir);
  float sunVis = smoothstep(-0.04, 0.16, L.y) * (1.0 - 0.78 * uClimate.y);
  float clarity = clamp(uClimate.z, 0.4, 1.6);

  float gap = uWaterline ? portSignedHeight(vUv) : -1.0;
  float wetMask = uWaterline ? (1.0 - smoothstep(-0.0055, 0.0055, gap)) : 1.0;
  // Geometric check: upward rays within basin that reach waterMesh are already shaded opaque by Snell's Window + TIR;
  // near-horizontal / distant rays (>85 m) always fall through to full underwater Beer-Lambert mist (zero horizon hairline!).
  float tSurf = (rayDir.y > 0.012 && uCamPos.y < uWaterY + 0.08)
                    ? max(0.0, (uWaterY - uCamPos.y) / rayDir.y)
                    : 1e6;
  bool isSurfaceUnderside = (rayDir.y > 0.012) && (tSurf < 85.0) && (viewDist >= tSurf * 0.78);

  if (wetMask > 0.005) {
    vec3 wetCol = col;
    float path = min(viewDist, 140.0);
    if (!isSurfaceUnderside) {
      // Physical lake Beer-Lambert extinction: crystal clear at 2-5 m (propeller/bed), silky emerald mist at 30+ m!
      vec3 ext = vec3(0.36, 0.145, 0.135) / clarity;
      vec3 trans = exp(-ext * path);
      float subDepth = max(0.0, uWaterY - uCamPos.y);
      float phase = 0.42 + 0.58 * pow(dSat(dot(rayDir, L)), 3.0);
      vec3 veilCol = mix(vec3(0.012, 0.082, 0.098), vec3(0.036, 0.195, 0.195), phase * sunVis) *
                     exp(-0.16 * subDepth);
      // Eliminate any 1-px sky hairline past the far basin rim when submerged
      if (uSubmerged && (rawD > 0.9995 || viewDist > 90.0)) {
        wetCol = veilCol;
      } else {
        wetCol = wetCol * trans + veilCol * (vec3(1.0) - trans);
      }
    }

    // Volumetric caustic god-ray shafts through the live SpectralWaveSim wave field (16 steps)
    if (sunVis > 0.02) {
      float marchMax = min(path, 14.0);
      float shaft = 0.0;
      vec3 refrSun = normalize(vec3(L.x / 1.333, sqrt(max(0.15, 1.0 - (1.0 - L.y * L.y) / (1.333 * 1.333))), L.z / 1.333));
      for (int s = 0; s < 16; s++) {
        float t = (float(s) + 0.5) * (marchMax / 16.0);
        vec3 p = uCamPos + rayDir * t;
        float h = max(0.02, uWaterY - p.y);
        if (h <= 0.02) continue;
        vec2 surfXZ = p.xz + (refrSun.xz / max(0.2, refrSun.y)) * h;
        vec4 w0 = texture(uWindMap, surfXZ / 5.82) - 0.5;
        vec4 w1 = texture(uWindMap, surfXZ / 26.4) - 0.5;
        float focus = clamp(1.0 - 2.6 * (w0.b + w0.a) - 1.4 * (w1.r + w1.g), 0.0, 2.2);
        float beam = pow(dSat(focus * 0.58), 2.2) * exp(-0.22 * h) * exp(-0.14 * t);
        shaft += beam;
      }
      shaft *= (marchMax / 16.0) * (0.042 + 0.065 * pow(dSat(dot(rayDir, refrSun)), 4.0)) * sunVis;
      wetCol += mix(vec3(0.18, 0.62, 0.58), uSunColor * vec3(0.55, 0.92, 0.84), 0.5) * shaft;

      // 3D sunlit suspended bokeh flecks
      float flecks = waterFlecks(uCamPos, rayDir, marchMax);
      wetCol += vec3(0.45, 0.78, 0.74) * (flecks * 0.24 * sunVis);
    }
    col = mix(col, wetCol, wetMask);
  }

  // Split-waterline 13-tap meniscus lens when straddling the surface!
  col = applyMeniscus(col, gap);
  if (uToSrgb) col = linearToSrgb(acesFilmic(col));
  gl_FragColor = vec4(col, 1.0);
}
)GLSL";

}  // namespace

SierraWaterGPU::SierraWaterGPU(int spectrumSize, int launchWakeRes, int kayakWakeRes, int foamRes)
    : spectrum(spectrumSize),
      launchWake(true, launchWakeRes),
      kayakWake(false, kayakWakeRes),
      foam(foamRes, 96.0),
      flowMap(128, 128),
      rain(256, 5.12) {
  ensureAtlases();

  uClock_ = uniform(0.0);
  uWaterY_ = uniform(136.63);
  uClimate_ = uniform(Vector4(0.0, 0.0, 1.18, 0.0));
  uWindForce_ = uniform(1.0);
  uWindDir_ = uniform(Vector2(0.72, -0.69));
  uSunDir_ = uniform(Vector3(0.35, 0.55, 0.75).normalize());
  uSunColor_ = uniform(Color(0xfff2d0));
  uSkyZenith_ = uniform(Color(0x3a74c6));
  uSkyHorizon_ = uniform(Color(0xc2d3e4));

  uSurfAtlas_ = uniform(surfAtlas_);
  uFoamAtlas_ = uniform(foamAtlas_);
  uCausticAtlas_ = uniform(causticAtlas_);
  uWindHeight_ = uniform(spectrum.heightTexture());
  uWindMap_ = uniform(spectrum.gradientTexture());
  uFlowArray_ = uniform(TexturePtr(nullptr));
  uFlowBounds_ = uniform(Vector4(0.0, 0.0, 0.0, 0.0));

  uWake1Map_ = uniform(launchWake.stateTexture());
  uWake1State_ = uniform(launchWake.stateTexture());
  uWake1Drift_ = uniform(launchWake.driftTexture());
  uWake1Region_ = uniform(Vector4(1e5, 1e5, 0.0, 0.0));
  uWake1Residual_ = uniform(Vector4(0.0, 0.0, 1.0, 0.0));
  uWake1Advect_ = uniform(Vector4(0.0, 0.0, 0.0, 0.0));
  uWake1Pose_ = uniform(Vector4(1e5, 1e5, 0.0, 1.0));

  uWake2Map_ = uniform(kayakWake.stateTexture());
  uWake2State_ = uniform(kayakWake.stateTexture());
  uWake2Region_ = uniform(Vector4(1e5, 1e5, 0.0, 0.0));
  uWake2Residual_ = uniform(Vector4(0.0, 0.0, 1.0, 0.0));
  uWake2Pose_ = uniform(Vector4(1e5, 1e5, 0.0, 1.0));

  uFoamMap_ = uniform(foam.texture());
  uFoamRegion_ = uniform(Vector4(1e5, 1e5, 0.0, 0.0));
  uRainMap_ = uniform(rain.texture());
  uRainArea_ = uniform(Vector4(0.0, 0.0, 1.0 / 5.12, 0.0));

  uReflMap_ = uniform(TexturePtr(nullptr));
  uReflDepth_ = uniform(TexturePtr(nullptr));
  uReflVP_ = uniform(Matrix4());
  uReflInvVP_ = uniform(Matrix4());
  uReflReady_ = uniform(0.0);

  uSceneColor_ = uniform(TexturePtr(nullptr));
  uSceneDepth_ = uniform(TexturePtr(nullptr));
  uClipPlanes_ = uniform(Vector2(0.1, 4000.0));
  uViewportSize_ = uniform(Vector2(1920.0, 1080.0));
  uProjMatrix_ = uniform(Matrix4());
  uFocusCenter_ = uniform(Vector2(0.0, 0.0));
  uBasinParams_ = uniform(Vector4(0.0, 0.0, 1.0 / 320.0, 1.0 / 340.0));
  uSubmerged_ = uniform(false);
  uWaterline_ = uniform(false);
  uSkyline_ = uniform(skyline.packed());

  uDiveBeauty_ = uniform(TexturePtr(nullptr));
  uDiveDepth_ = uniform(TexturePtr(nullptr));
  uDiveInvVP_ = uniform(Matrix4());
  uDiveCamPos_ = uniform(Vector3(0.0, 0.0, 0.0));
  uDivePx_ = uniform(Vector2(1.0 / 1920.0, 1.0 / 1080.0));
  uDiveClearance_ = uniform(10.0);
  uDiveSunDir_ = uSunDir_;
  uDiveSunColor_ = uSunColor_;
  uDiveClimate_ = uClimate_;
  uDiveClock_ = uClock_;
  uDiveWaterY_ = uWaterY_;
  uDiveWindMap_ = uWindMap_;
  uDiveSubmerged_ = uSubmerged_;
  uDiveWaterline_ = uWaterline_;
  uDiveClipPlanes_ = uClipPlanes_;
  uDiveExposure_ = uniform(1.0);
  uDiveToSrgb_ = uniform(true);

  matDive_ = shaderMaterial("", kDiveMeniscusFrag, {
      {"uBeauty", uDiveBeauty_}, {"uDepth", uDiveDepth_}, {"uWindMap", uDiveWindMap_},
      {"uWindHeight", uWindHeight_},
      {"uInvVP", uDiveInvVP_}, {"uCamPos", uDiveCamPos_}, {"uPx", uDivePx_},
      {"uClipPlanes", uDiveClipPlanes_}, {"uSunDir", uDiveSunDir_}, {"uSunColor", uDiveSunColor_},
      {"uClimate", uDiveClimate_}, {"uClock", uDiveClock_}, {"uWaterY", uDiveWaterY_},
      {"uClearance", uDiveClearance_}, {"uExposure", uDiveExposure_}, {"uWindForce", uWindForce_},
      {"uSubmerged", uDiveSubmerged_}, {"uWaterline", uDiveWaterline_}, {"uToSrgb", uDiveToSrgb_},
  }, {.depthWrite = false, .depthTest = false, .name = "sierra:dive_meniscus"});
}

SierraWaterGPU::~SierraWaterGPU() { dispose(); }

void SierraWaterGPU::ensureAtlases() {
  if (surfAtlas_) return;
  surfAtlas_ = makeDataTextureRGBA8(generateSurfaceAtlas(256), 256, true);
  foamAtlas_ = makeDataTextureRGBA8(generateFoamAtlas(256), 256, true);
  causticAtlas_ = makeDataTextureRGBA8(generateCausticAtlas(256), 256, true);
}

double SierraWaterGPU::depthAt(double worldX, double worldZ) const {
  if (basin_.depthFn) return basin_.depthFn(worldX, worldZ);
  const double dx = (worldX - basin_.centerX) / std::max(1.0, basin_.radiusX);
  const double dz = (worldZ - basin_.centerZ) / std::max(1.0, basin_.radiusZ);
  const double r = std::hypot(dx, dz);
  if (r >= 1.06) return -0.6;
  // Natural gently sloping shallow cove shelf dropping smoothly into clear 4.2 m basin
  const double shore = 1.0 - smoothRange(0.76, 1.0, r);
  const double shelf = 0.35 * (1.0 - smoothRange(0.88, 1.02, r));
  const double organic = 0.22 * std::sin(worldX * 0.023 + worldZ * 0.017) * shore;
  return (basin_.maxDepth * std::pow(shore, 1.35) + shelf + organic) - 0.12 * smoothRange(0.96, 1.05, r);
}

Vector2 SierraWaterGPU::currentAt(double worldX, double worldZ) const {
  if (basin_.currentFn) return basin_.currentFn(worldX, worldZ);
  const double h = depthAt(worldX, worldZ);
  if (h <= 0.05) return Vector2(0.0, 0.0);
  // Gentle Bugasee Fulda-fed circulation + subtle wind drift (~0.08-0.16 m/s)
  const double dx = (worldX - basin_.centerX) / std::max(1.0, basin_.radiusX);
  const double dz = (worldZ - basin_.centerZ) / std::max(1.0, basin_.radiusZ);
  const double scale = 0.09 * smoothRange(0.1, 1.2, h);
  return Vector2(-dz * scale + 0.04, dx * scale - 0.02);
}

double SierraWaterGPU::surfaceHeightAt(double worldX, double worldZ, double leadSec) const {
  const double t = std::max(0.0, lastEnv_.clock + leadSec);
  const double dx = (worldX - basin_.centerX) / std::max(1.0, basin_.radiusX);
  const double dz = (worldZ - basin_.centerZ) / std::max(1.0, basin_.radiusZ);
  const double edgeFade = 1.0 - smoothRange(0.92, 1.04, std::hypot(dx, dz));
  const double windAmp = (0.35 + 0.65 * std::clamp(lastEnv_.windForce, 0.25, 1.8)) * edgeFade;
  const double specH = spectrum.heightAt(worldX, worldZ, leadSec, lastEnv_.clock, lastEnv_.backSwell) * 0.92;
  const double swellH = 0.028 * (
      0.50 * std::sin(worldX * 0.113 + worldZ * 0.047 + t * 0.84) +
      0.35 * std::cos(worldX * 0.092 - worldZ * 0.104 + t * 0.71) +
      0.25 * std::sin(worldX * 0.197 + worldZ * 0.143 - t * 1.09));
  return basin_.waterY + (specH + swellH) * windAmp;
}

void SierraWaterGPU::initBasin(const BasinConfig& cfg) {
  basin_ = cfg;
  basinReady_ = true;
  uWaterY_->value = basin_.waterY;
  uBasinParams_->value = Vector4(basin_.centerX, basin_.centerZ,
                                 1.0 / std::max(1.0, basin_.radiusX),
                                 1.0 / std::max(1.0, basin_.radiusZ));
  flowMap.build(basin_.centerX - basin_.radiusX * 1.15,
                basin_.centerX + basin_.radiusX * 1.15,
                basin_.centerZ - basin_.radiusZ * 1.15,
                basin_.centerZ + basin_.radiusZ * 1.15,
                [this](double x, double z) { return depthAt(x, z); },
                [this](double x, double z) { return currentAt(x, z); });
  uFlowArray_->value = flowMap.texture();
  uFlowBounds_->value = flowMap.bounds();
  buildBasinMeshes();
}

void SierraWaterGPU::buildBasinMeshes() {
  // 1) Pebbled/cobblestone shallow lake bed mesh covering the entire basin
  {
    constexpr int kSeg = 140;
    const double spanX = basin_.radiusX * 2.16;
    const double spanZ = basin_.radiusZ * 2.16;
    std::vector<float> pos;
    std::vector<float> depthAttr;
    std::vector<uint32_t> idx;
    pos.reserve(static_cast<size_t>((kSeg + 1) * (kSeg + 1) * 3));
    depthAttr.reserve(static_cast<size_t>((kSeg + 1) * (kSeg + 1)));

    for (int j = 0; j <= kSeg; j++) {
      const double v = static_cast<double>(j) / static_cast<double>(kSeg) - 0.5;
      const double wz = basin_.centerZ + v * spanZ;
      for (int i = 0; i <= kSeg; i++) {
        const double u = static_cast<double>(i) / static_cast<double>(kSeg) - 0.5;
        const double wx = basin_.centerX + u * spanX;
        const double h = depthAt(wx, wz);
        const double wy = basin_.waterY - h;
        pos.push_back(static_cast<float>(wx));
        pos.push_back(static_cast<float>(wy));
        pos.push_back(static_cast<float>(wz));
        depthAttr.push_back(static_cast<float>(h));
      }
    }
    const int stride = kSeg + 1;
    idx.reserve(static_cast<size_t>(kSeg * kSeg * 6));
    for (int j = 0; j < kSeg; j++) {
      for (int i = 0; i < kSeg; i++) {
        const uint32_t a = static_cast<uint32_t>(j * stride + i);
        const uint32_t b = a + 1;
        const uint32_t c = a + static_cast<uint32_t>(stride);
        const uint32_t d = c + 1;
        idx.push_back(a);
        idx.push_back(c);
        idx.push_back(b);
        idx.push_back(b);
        idx.push_back(c);
        idx.push_back(d);
      }
    }
    auto geo = make<BufferGeometry>();
    geo->setAttribute("position", attr(std::move(pos), 3));
    geo->setAttribute("aDepth", attr(std::move(depthAttr), 1));
    geo->setIndex(idx);
    geo->computeVertexNormals();
    geo->computeBoundingSphere();

    matBed_ = shaderMaterial(kBasinBedVert, kBasinBedFrag, {
        {"uClock", uClock_}, {"uWaterY", uWaterY_}, {"uWindForce", uWindForce_},
        {"uClimate", uClimate_}, {"uSunDir", uSunDir_}, {"uSunColor", uSunColor_},
        {"uSkyZenith", uSkyZenith_}, {"uSkyHorizon", uSkyHorizon_},
        {"uWindMap", uWindMap_}, {"uCausticAtlas", uCausticAtlas_},
        {"uWake1Map", uWake1Map_}, {"uWake2Map", uWake2Map_},
        {"uWake1Region", uWake1Region_}, {"uWake2Region", uWake2Region_},
        {"uWake1Pose", uWake1Pose_}, {"uWake2Pose", uWake2Pose_},
    }, {.transparent = true, .depthWrite = true, .fog = true, .name = "sierra:basin_bed"});

    bedMesh = make<Mesh>(geo, matBed_);
    bedMesh->name = "Sierra Basin Pebbled Bed";
    bedMesh->frustumCulled = false;
    bedMesh->renderOrder = 1;
  }

  // 2) Adaptive high-density double-sided 3D vertex-displaced water surface mesh
  //    Non-linear warped Cartesian grid: ultra-fine ~0.18 m spacing around focus/boats/camera,
  //    expanding smoothly out to ±450 m so there are ZERO LOD cracks and crisp 3D wave silhouettes!
  {
    constexpr int kN = 200;
    const double maxReach = std::max(basin_.radiusX, basin_.radiusZ) * 1.45;
    std::vector<float> pos;
    std::vector<uint32_t> idx;
    pos.reserve(static_cast<size_t>((kN + 1) * (kN + 1) * 3));

    auto warpCoord = [&](double t) -> double {
      // t in [-1, 1]: inner 50% covers ~18 m at ~0.18 m spacing, outer smoothly reaches maxReach!
      const double s = (t < 0.0) ? -1.0 : 1.0;
      const double a = std::fabs(t);
      return s * (28.0 * a + (maxReach - 28.0) * std::pow(a, 3.2));
    };

    for (int j = 0; j <= kN; j++) {
      const double tz = 2.0 * static_cast<double>(j) / static_cast<double>(kN) - 1.0;
      const double lz = warpCoord(tz);
      for (int i = 0; i <= kN; i++) {
        const double tx = 2.0 * static_cast<double>(i) / static_cast<double>(kN) - 1.0;
        const double lx = warpCoord(tx);
        pos.push_back(static_cast<float>(lx));
        pos.push_back(0.0f);
        pos.push_back(static_cast<float>(lz));
      }
    }
    const int stride = kN + 1;
    idx.reserve(static_cast<size_t>(kN * kN * 6));
    for (int j = 0; j < kN; j++) {
      for (int i = 0; i < kN; i++) {
        const uint32_t a = static_cast<uint32_t>(j * stride + i);
        const uint32_t b = a + 1;
        const uint32_t c = a + static_cast<uint32_t>(stride);
        const uint32_t d = c + 1;
        idx.push_back(a);
        idx.push_back(c);
        idx.push_back(b);
        idx.push_back(b);
        idx.push_back(c);
        idx.push_back(d);
      }
    }
    auto geo = make<BufferGeometry>();
    geo->setAttribute("position", attr(std::move(pos), 3));
    geo->setIndex(idx);
    geo->computeBoundingSphere();

    matWater_ = shaderMaterial(kBasinWaterVert, kBasinWaterFrag, {
        {"uClock", uClock_}, {"uWaterY", uWaterY_}, {"uWindForce", uWindForce_},
        {"uWindDir", uWindDir_}, {"uClipPlanes", uClipPlanes_}, {"uViewportSize", uViewportSize_},
        {"uProjMatrix", uProjMatrix_},
        {"uClimate", uClimate_}, {"uSunDir", uSunDir_}, {"uSunColor", uSunColor_},
        {"uSkyZenith", uSkyZenith_}, {"uSkyHorizon", uSkyHorizon_},
        {"uSurfAtlas", uSurfAtlas_}, {"uFoamAtlas", uFoamAtlas_},
        {"uWindHeight", uWindHeight_}, {"uWindMap", uWindMap_},
        {"uFlowArray", uFlowArray_}, {"uFlowBounds", uFlowBounds_},
        {"uWake1State", uWake1State_}, {"uWake1Map", uWake1Map_}, {"uWake1Drift", uWake1Drift_},
        {"uWake1Region", uWake1Region_}, {"uWake1Residual", uWake1Residual_},
        {"uWake1Advect", uWake1Advect_}, {"uWake1Pose", uWake1Pose_},
        {"uWake2State", uWake2State_}, {"uWake2Map", uWake2Map_},
        {"uWake2Region", uWake2Region_}, {"uWake2Residual", uWake2Residual_}, {"uWake2Pose", uWake2Pose_},
        {"uFoamMap", uFoamMap_}, {"uFoamRegion", uFoamRegion_},
        {"uRainMap", uRainMap_}, {"uRainArea", uRainArea_},
        {"uReflMap", uReflMap_}, {"uReflDepth", uReflDepth_},
        {"uReflVP", uReflVP_}, {"uReflInvVP", uReflInvVP_}, {"uReflReady", uReflReady_},
        {"uSceneColor", uSceneColor_}, {"uSceneDepth", uSceneDepth_},
        {"uFocusCenter", uFocusCenter_}, {"uBasinParams", uBasinParams_},
        {"uSubmerged", uSubmerged_}, {"uWaterline", uWaterline_}, {"uSkyline", uSkyline_},
    }, {.transparent = true, .side = Side::Double, .depthWrite = true, .fog = true, .name = "sierra:basin_water"});

    waterMesh = make<Mesh>(geo, matWater_);
    waterMesh->name = "Sierra 3D Displaced Water";
    waterMesh->frustumCulled = false;
    waterMesh->renderOrder = 6;
  }
}

void SierraWaterGPU::ensureSceneCopy(int w, int h) {
  w = std::max(2, w);
  h = std::max(2, h);
  if (sceneCopy_ && sceneCopy_->width == w && sceneCopy_->height == h) return;
  if (sceneCopy_) sceneCopy_->dispose();
  sceneCopy_ = std::make_shared<RenderTarget>(w, h, true, 1);
  sceneCopy_->halfFloat = true;
  sceneCopy_->colorType = PixelType::HalfFloat;
  sceneCopy_->depthTexture = true;
  sceneCopy_->generateMipmaps = false;
  sceneCopy_->texture->minFilter = Filter::Linear;
  sceneCopy_->texture->magFilter = Filter::Linear;
  sceneCopy_->texture->wrapS = Wrapping::ClampToEdge;
  sceneCopy_->texture->wrapT = Wrapping::ClampToEdge;
  sceneCopy_->texture->flipY = false;
}

void SierraWaterGPU::step(Renderer& renderer, double dt, const SierraWaterEnv& env,
                          double focusX, double focusZ,
                          const boats::WakeCraftState* launchState,
                          const boats::WakeCraftState* kayakState) {
  lastEnv_ = env;
  spectrum.update(renderer, env.clock, env.backSwell);

  DepthCallback depthFn = [this](double x, double z) { return depthAt(x, z); };
  CurrentCallback curFn = [this](double x, double z) { return currentAt(x, z); };

  if (launchState) {
    launchWake.update(renderer, dt, *launchState, depthFn, curFn);
  }
  if (kayakState) {
    kayakWake.update(renderer, dt, *kayakState, depthFn, curFn);
  }

  foam.update(renderer, dt, env.clock, focusX, focusZ, env.windForce,
              flowMap.texture(), flowMap.bounds(),
              launchWake.active() ? &launchWake : nullptr,
              kayakWake.active() ? &kayakWake : nullptr,
              surfAtlas_, foamAtlas_);

  rain.update(renderer, env.clock, focusX, focusZ, env.storm);

  // Sync live simulation texture handles & regions into uniforms
  uClock_->value = env.clock;
  uWindForce_->value = env.windForce;
  uWindDir_->value = env.windDir;
  uClimate_->value = Vector4(env.warm, env.storm, clampClarity(env.clarity), 0.0);
  uSunDir_->value = env.sunDir.clone().normalize();
  uSunColor_->value = env.sunColor;
  uSkyZenith_->value = env.skyZenith;
  uSkyHorizon_->value = env.skyHorizon;

  uWindHeight_->value = spectrum.heightTexture();
  uWindMap_->value = spectrum.gradientTexture();

  uWake1State_->value = launchWake.stateTexture();
  uWake1Map_->value = launchWake.active() ? launchWake.resolvedSurface(renderer) : launchWake.stateTexture();
  uWake1Drift_->value = launchWake.driftTexture();
  uWake1Region_->value = launchWake.region();
  uWake1Residual_->value = launchWake.residual();
  uWake1Advect_->value = launchWake.advection();
  uWake1Pose_->value = launchWake.hullPose();

  uWake2State_->value = kayakWake.stateTexture();
  uWake2Map_->value = kayakWake.active() ? kayakWake.resolvedSurface(renderer) : kayakWake.stateTexture();
  uWake2Region_->value = kayakWake.region();
  uWake2Residual_->value = kayakWake.residual();
  uWake2Pose_->value = kayakWake.hullPose();

  uFoamMap_->value = foam.texture();
  uFoamRegion_->value = foam.region();
  uRainMap_->value = rain.texture();
  uRainArea_->value = rain.area();
}

void SierraWaterGPU::setReflection(TexturePtr reflMap, const Matrix4& reflVP, bool ready,
                                   TexturePtr reflDepth, const Matrix4& reflInvVP) {
  uReflMap_->value = std::move(reflMap);
  uReflDepth_->value = std::move(reflDepth);
  uReflVP_->value = reflVP;
  uReflInvVP_->value = reflInvVP;
  uReflReady_->value = ready ? 1.0 : 0.0;
}

SierraWaterGPU::RenderState SierraWaterGPU::prepareWaterPass(
    Renderer& renderer, Camera& camera, const SierraWaterEnv& env,
    const RenderTargetPtr& opaqueSource,
    const boats::WakeCraftState* launchState,
    const boats::WakeCraftState* kayakState) {
  const int w = opaqueSource ? opaqueSource->width : renderer.bufferWidth();
  const int h = opaqueSource ? opaqueSource->height : renderer.bufferHeight();
  ensureSceneCopy(w, h);
  renderer.copyColorDepth(sceneCopy_, opaqueSource);

  camera.updateMatrixWorld(true);
  const Vector3 camPos = camera.position;
  const double surfY = surfaceHeightAt(camPos.x, camPos.z, 0.0);
  const double clearance = camPos.y - surfY;
  const bool inBasin = (depthAt(camPos.x, camPos.z) > 0.05);

  RenderState rs;
  rs.eyeClearance = clearance;
  rs.submerged = inBasin && (clearance < 0.0);
  rs.waterline = inBasin && (std::fabs(clearance) < 0.405);

  skyline.update(camPos.x, camPos.y, camPos.z);
  updateCameraWaterUniforms(camera, env, launchState, kayakState, rs);
  return rs;
}

void SierraWaterGPU::updateCameraWaterUniforms(Camera& camera, const SierraWaterEnv& env,
                                               const boats::WakeCraftState* launchState,
                                               const boats::WakeCraftState* kayakState,
                                               const RenderState& rs) {
  (void)env;
  uSceneColor_->value = sceneCopy_ ? sceneCopy_->texture : TexturePtr(nullptr);
  uSceneDepth_->value = sceneCopy_ ? sceneCopy_->depthMap : TexturePtr(nullptr);
  uClipPlanes_->value = Vector2(camera.near, camera.far);
  uProjMatrix_->value = camera.projectionMatrix;
  if (sceneCopy_) {
    uViewportSize_->value = Vector2(static_cast<double>(sceneCopy_->width),
                                    static_cast<double>(sceneCopy_->height));
  }
  // Center the dense vertex-displaced water mesh around camera/launch so foreground waves are crisp!
  double fx = camera.position.x;
  double fz = camera.position.z;
  if (launchState && launchState->active) {
    const double d = std::hypot(launchState->x - fx, launchState->z - fz);
    if (d < 45.0) {
      fx = 0.55 * fx + 0.45 * launchState->x;
      fz = 0.55 * fz + 0.45 * launchState->z;
    }
  } else if (kayakState && kayakState->active) {
    const double d = std::hypot(kayakState->x - fx, kayakState->z - fz);
    if (d < 35.0) {
      fx = 0.55 * fx + 0.45 * kayakState->x;
      fz = 0.55 * fz + 0.45 * kayakState->z;
    }
  }
  uFocusCenter_->value = Vector2(fx, fz);
  uSubmerged_->value = rs.submerged;
  uWaterline_->value = rs.waterline;
  uSkyline_->value = skyline.packed();
  uDiveClearance_->value = rs.eyeClearance;
}

void SierraWaterGPU::renderDiveAndMeniscus(Renderer& renderer, Camera& camera, const SierraWaterEnv& env,
                                           const RenderTargetPtr& beautySource,
                                           const RenderTargetPtr& finalDest) {
  if (!beautySource) return;
  camera.updateMatrixWorld(true);
  Matrix4 vp;
  vp.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
  Matrix4 invVP = vp;
  invVP.invert();

  uDiveBeauty_->value = beautySource->texture;
  uDiveDepth_->value = beautySource->depthMap ? beautySource->depthMap : (sceneCopy_ ? sceneCopy_->depthMap : TexturePtr(nullptr));
  uDiveInvVP_->value = invVP;
  uDiveCamPos_->value = camera.position;
  uDivePx_->value = Vector2(1.0 / std::max(1, beautySource->width),
                            1.0 / std::max(1, beautySource->height));
  uDiveClipPlanes_->value = Vector2(camera.near, camera.far);
  uClock_->value = env.clock;
  uSunDir_->value = env.sunDir.clone().normalize();
  uSunColor_->value = env.sunColor;
  uClimate_->value = Vector4(env.warm, env.storm, clampClarity(env.clarity), 0.0);
  uDiveExposure_->value = renderer.toneMappingExposure;
  uDiveToSrgb_->value = (finalDest == nullptr);

  renderer.renderFullscreen(matDive_, finalDest);
}

void SierraWaterGPU::dispose() {
  spectrum.dispose();
  launchWake.dispose();
  kayakWake.dispose();
  foam.dispose();
  flowMap.dispose();
  rain.dispose();
  if (sceneCopy_) sceneCopy_->dispose();
  if (surfAtlas_) surfAtlas_->dispose();
  if (foamAtlas_) foamAtlas_->dispose();
  if (causticAtlas_) causticAtlas_->dispose();
}

}  // namespace fs::sierra::gpu
