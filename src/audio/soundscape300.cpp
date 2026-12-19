// SPDX-License-Identifier: AGPL-3.0-only
#include "audio/soundscape300.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "audio/profiles.h"
#include "audio/waves.h"

namespace fs {

namespace {

constexpr double PI_VAL = 3.141592653589793;
constexpr size_t TRAFFIC_SLOTS = 3;

double clamp01(double v) { return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v); }
double clampVal(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
double finiteOr(double v, double def) { return std::isfinite(v) ? v : def; }

bool isW8Engine(const std::string& e) { return e == "w8_40" || e == "w8_biturbo"; }
bool isSportExhaust(const std::string& ex) { return ex == "big_single" || ex == "dual_sport" || ex == "quad_w8"; }
bool isTunedTurbo(const std::string& e) { return e == "stage1" || e == "stage2" || e == "stage3" || e == "w8_biturbo"; }

}  // namespace

struct Soundscape300::Nodes {
  AudioContext ctx;
  AudioNode master;
  GainNode root;
  AudioBuffer noiseBuf;

  // --- Category B W8 / Sport Exhaust harmonic overlay ---
  OscillatorNode w8Osc;
  BiquadFilterNode w8Lp;
  BiquadFilterNode w8Body;
  GainNode w8Level;
  StereoPannerNode w8Pan;

  OscillatorNode exOsc;
  BiquadFilterNode exBp;
  GainNode exLevel;

  // --- Thermal & Wear continuous voices ---
  OscillatorNode brakeOscA;
  OscillatorNode brakeOscB;
  BiquadFilterNode brakeBp;
  GainNode brakeLevel;

  OscillatorNode fanOsc;
  BiquadFilterNode fanNoiseBp;
  GainNode fanOscGain;
  GainNode fanNoiseGain;
  GainNode fanLevel;

  BiquadFilterNode steamBp;
  GainNode steamLevel;

  // --- Weather rainfall & outdoor air ambience ---
  BiquadFilterNode rainBp;
  GainNode rainLevel;

  BiquadFilterNode airBp;
  GainNode airLevel;

  // --- Crane dedicated hydraulic / winch / slew / electric drives ---
  OscillatorNode cranePumpOsc;
  BiquadFilterNode cranePumpBp;
  GainNode cranePumpLevel;

  BiquadFilterNode craneHydHissBp;
  GainNode craneHydHissLevel;

  BiquadFilterNode craneTeleBp;
  GainNode craneTeleLevel;

  OscillatorNode craneWinchOsc;
  BiquadFilterNode craneWinchBp;
  GainNode craneWinchLevel;

  OscillatorNode craneSlewOsc;
  BiquadFilterNode craneSlewLp;
  GainNode craneSlewLevel;

  OscillatorNode towerInvOsc;
  OscillatorNode towerCarrierOsc;
  GainNode towerInvGain;
  GainNode towerCarrierGain;
  GainNode towerLevel;

  // --- Off-road continuous mud / wading / snow / winch voices ---
  BiquadFilterNode mudBp;
  OscillatorNode mudLfo;
  GainNode mudLfoDepth;
  GainNode mudLevel;

  BiquadFilterNode waterBp;
  GainNode waterLevel;

  OscillatorNode offWinchOsc;
  BiquadFilterNode offWinchBp;
  GainNode offWinchLevel;

  // --- 3D Stereo Doppler AI Traffic Pass-By voices (3 slots) ---
  struct TrafficVoice {
    BiquadFilterNode tireBp;
    OscillatorNode humOsc;
    GainNode humGain;
    GainNode mix;
    StereoPannerNode pan;
    bool hasPan = false;
  };
  std::array<TrafficVoice, TRAFFIC_SLOTS> traffic;
};

Soundscape300::Soundscape300() = default;
Soundscape300::~Soundscape300() = default;

double Soundscape300::rand01() {
  rngState_ = rngState_ * 1664525u + 1013904223u;
  return static_cast<double>(rngState_ >> 8) / 16777216.0;
}

void Soundscape300::ensureReady(const AudioContext& ctx, const AudioNode& master) {
  if (n_ || !ctx || !master) return;
  const double t0 = ctx.currentTime();

  auto makeGain = [&](double v) -> GainNode {
    GainNode g = ctx.createGain();
    g.gain.value(v);
    return g;
  };
  auto makeFilter = [&](const char* type, double f, double q, double gainDb = 0.0) -> BiquadFilterNode {
    BiquadFilterNode b = ctx.createBiquadFilter();
    b.type(type);
    b.frequency.value(f);
    b.Q.value(q);
    if (gainDb != 0.0) b.gain.value(gainDb);
    return b;
  };
  auto makeOsc = [&](const char* type, double f) -> OscillatorNode {
    OscillatorNode o = ctx.createOscillator();
    o.type(type);
    o.frequency.value(f);
    return o;
  };

  GainNode root = makeGain(1.0);
  root.connect(master);

  // Deterministic 2-second white noise buffer shared across all continuous & burst layers
  const int sr = std::max(8000, static_cast<int>(ctx.sampleRate()));
  const int len = sr * 2;
  AudioBuffer noiseBuf = ctx.createBuffer(1, len, sr);
  std::vector<float> bufData(static_cast<size_t>(len));
  uint32_t seed = 0x51a7f300u;
  for (int i = 0; i < len; i++) {
    seed = seed * 1664525u + 1013904223u;
    bufData[static_cast<size_t>(i)] = static_cast<float>((seed / 4294967296.0) * 2.0 - 1.0);
  }
  noiseBuf.copyToChannel(bufData, 0);

  auto makeNoiseLoop = [&](double offset) -> AudioBufferSourceNode {
    AudioBufferSourceNode src = ctx.createBufferSource();
    src.buffer(noiseBuf);
    src.loop(true);
    src.start(t0, offset);
    return src;
  };
  AudioBufferSourceNode noiseA = makeNoiseLoop(0.0);
  AudioBufferSourceNode noiseB = makeNoiseLoop(0.61);
  AudioBufferSourceNode noiseC = makeNoiseLoop(1.27);

  // 1. VW Passat B5 GP W8 4.0L PeriodicWave (authentic 72-degree uneven bank W8 firing order)
  OscillatorNode w8Osc = makeOsc("sine", 25.0);
  {
    WaveSpec w8Spec;
    w8Spec.kind = WaveKind::Pulses;
    // 8 cylinders across 720 crank degrees with 72 deg / 108 deg alternating W8 bank intervals
    w8Spec.firing = {0, 72, 180, 252, 360, 432, 540, 612};
    w8Spec.rise = 7.0;
    w8Spec.decay = 36.0;
    w8Spec.spread = 0.08;
    w8Spec.skew = 1.8;
    const Partials p = wavePartials(w8Spec, 720.0, 420, 0x8840300u);
    w8Osc.setPeriodicWave(ctx.createPeriodicWave(p.real, p.imag, PeriodicWaveConstraints{.disableNormalization = true}));
  }
  BiquadFilterNode w8Lp = makeFilter("lowpass", 480.0, 1.4);
  BiquadFilterNode w8Body = makeFilter("peaking", 96.0, 1.8, 7.5);
  GainNode w8Level = makeGain(0.0);
  StereoPannerNode w8Pan;
  w8Osc.connect(w8Lp).connect(w8Body).connect(w8Level);
  if (ctx.hasStereoPanner()) {
    w8Pan = ctx.createStereoPanner();
    w8Pan.pan.value(0.0);
    w8Level.connect(w8Pan).connect(root);
  } else {
    w8Level.connect(root);
  }

  // Sport / Big-Bore Exhaust Helmholtz Drone Oscillator
  OscillatorNode exOsc = makeOsc("sawtooth", 70.0);
  BiquadFilterNode exBp = makeFilter("bandpass", 112.0, 2.2);
  GainNode exLevel = makeGain(0.0);
  exOsc.connect(exBp).connect(exLevel).connect(root);

  // 2. Hot / Worn Brake Squeal (dual beating high-Q metallic partials)
  OscillatorNode brakeOscA = makeOsc("sine", 2740.0);
  OscillatorNode brakeOscB = makeOsc("triangle", 3410.0);
  BiquadFilterNode brakeBp = makeFilter("bandpass", 2950.0, 4.5);
  GainNode brakeLevel = makeGain(0.0);
  brakeOscA.connect(brakeBp);
  brakeOscB.connect(brakeBp);
  brakeBp.connect(brakeLevel).connect(root);

  // 3. Electric Radiator Cooling Fan (blade hum + airflow)
  OscillatorNode fanOsc = makeOsc("triangle", 188.0);
  GainNode fanOscGain = makeGain(0.32);
  BiquadFilterNode fanNoiseBp = makeFilter("bandpass", 480.0, 1.1);
  GainNode fanNoiseGain = makeGain(0.45);
  GainNode fanLevel = makeGain(0.0);
  fanOsc.connect(fanOscGain).connect(fanLevel);
  noiseA.connect(fanNoiseBp).connect(fanNoiseGain).connect(fanLevel);
  fanLevel.connect(root);

  // 4. Pressurized Radiator Overheat / Leak Steam Hiss
  BiquadFilterNode steamBp = makeFilter("bandpass", 3900.0, 1.3);
  GainNode steamLevel = makeGain(0.0);
  noiseB.connect(steamBp).connect(steamLevel).connect(root);

  // 5. Weather Rain Patter & Subtle Outdoor Ambience
  BiquadFilterNode rainBp = makeFilter("bandpass", 1900.0, 0.55);
  GainNode rainLevel = makeGain(0.0);
  noiseC.connect(rainBp).connect(rainLevel).connect(root);

  BiquadFilterNode airBp = makeFilter("bandpass", 320.0, 0.45);
  GainNode airLevel = makeGain(0.0);
  noiseA.connect(airBp).connect(airLevel).connect(root);

  // 6. Crane Dedicated Voices (Hydraulic Pump, Valve Hiss, Telescoping/Outrigger Slide, Winch, Slew, Tower Electric)
  OscillatorNode cranePumpOsc = makeOsc("sawtooth", 240.0);
  BiquadFilterNode cranePumpBp = makeFilter("bandpass", 520.0, 2.4);
  GainNode cranePumpLevel = makeGain(0.0);
  cranePumpOsc.connect(cranePumpBp).connect(cranePumpLevel).connect(root);

  BiquadFilterNode craneHydHissBp = makeFilter("bandpass", 2500.0, 1.2);
  GainNode craneHydHissLevel = makeGain(0.0);
  noiseB.connect(craneHydHissBp).connect(craneHydHissLevel).connect(root);

  BiquadFilterNode craneTeleBp = makeFilter("bandpass", 155.0, 2.8);
  GainNode craneTeleLevel = makeGain(0.0);
  noiseC.connect(craneTeleBp).connect(craneTeleLevel).connect(root);

  OscillatorNode craneWinchOsc = makeOsc("triangle", 380.0);
  BiquadFilterNode craneWinchBp = makeFilter("bandpass", 720.0, 1.8);
  GainNode craneWinchLevel = makeGain(0.0);
  craneWinchOsc.connect(craneWinchBp).connect(craneWinchLevel).connect(root);

  OscillatorNode craneSlewOsc = makeOsc("sawtooth", 86.0);
  BiquadFilterNode craneSlewLp = makeFilter("lowpass", 260.0, 1.5);
  GainNode craneSlewLevel = makeGain(0.0);
  craneSlewOsc.connect(craneSlewLp).connect(craneSlewLevel).connect(root);

  OscillatorNode towerInvOsc = makeOsc("triangle", 170.0);
  OscillatorNode towerCarrierOsc = makeOsc("sine", 1920.0);
  GainNode towerInvGain = makeGain(0.7);
  GainNode towerCarrierGain = makeGain(0.18);
  GainNode towerLevel = makeGain(0.0);
  towerInvOsc.connect(towerInvGain).connect(towerLevel);
  towerCarrierOsc.connect(towerCarrierGain).connect(towerLevel);
  towerLevel.connect(root);

  // 7. Off-Road Continuous Voices (Mud Squelch with bubble LFO, Water Wading Splash, Electric/Hyd Winch)
  BiquadFilterNode mudBp = makeFilter("bandpass", 340.0, 2.8);
  OscillatorNode mudLfo = makeOsc("sine", 6.5);
  GainNode mudLfoDepth = makeGain(140.0);
  GainNode mudLevel = makeGain(0.0);
  mudLfo.connect(mudLfoDepth).connect(mudBp.frequency);
  noiseB.connect(mudBp).connect(mudLevel).connect(root);

  BiquadFilterNode waterBp = makeFilter("bandpass", 1450.0, 0.7);
  GainNode waterLevel = makeGain(0.0);
  noiseC.connect(waterBp).connect(waterLevel).connect(root);

  OscillatorNode offWinchOsc = makeOsc("sawtooth", 310.0);
  BiquadFilterNode offWinchBp = makeFilter("bandpass", 620.0, 2.2);
  GainNode offWinchLevel = makeGain(0.0);
  offWinchOsc.connect(offWinchBp).connect(offWinchLevel).connect(root);

  // 8. 3D Stereo Doppler AI Traffic Pass-By Voices (3 slots)
  std::array<Nodes::TrafficVoice, TRAFFIC_SLOTS> traffic;
  const bool hasPan = ctx.hasStereoPanner();
  for (size_t i = 0; i < TRAFFIC_SLOTS; i++) {
    Nodes::TrafficVoice& tv = traffic[i];
    tv.tireBp = makeFilter("bandpass", 680.0, 0.9);
    tv.humOsc = makeOsc("sawtooth", 72.0);
    tv.humGain = makeGain(0.18);
    tv.mix = makeGain(0.0);
    AudioBufferSourceNode& nSrc = (i == 0) ? noiseA : (i == 1 ? noiseB : noiseC);
    nSrc.connect(tv.tireBp).connect(tv.mix);
    tv.humOsc.connect(tv.humGain).connect(tv.mix);
    tv.hasPan = hasPan;
    if (hasPan) {
      tv.pan = ctx.createStereoPanner();
      tv.pan.pan.value(0.0);
      tv.mix.connect(tv.pan).connect(root);
    } else {
      tv.mix.connect(root);
    }
    tv.humOsc.start(t0);
  }

  for (OscillatorNode* o : {&w8Osc, &exOsc, &brakeOscA, &brakeOscB, &fanOsc, &cranePumpOsc, &craneWinchOsc, &craneSlewOsc,
                            &towerInvOsc, &towerCarrierOsc, &mudLfo, &offWinchOsc}) {
    o->start(t0);
  }

  n_.reset(new Nodes{
      ctx,
      master,
      root,
      noiseBuf,
      w8Osc,
      w8Lp,
      w8Body,
      w8Level,
      w8Pan,
      exOsc,
      exBp,
      exLevel,
      brakeOscA,
      brakeOscB,
      brakeBp,
      brakeLevel,
      fanOsc,
      fanNoiseBp,
      fanOscGain,
      fanNoiseGain,
      fanLevel,
      steamBp,
      steamLevel,
      rainBp,
      rainLevel,
      airBp,
      airLevel,
      cranePumpOsc,
      cranePumpBp,
      cranePumpLevel,
      craneHydHissBp,
      craneHydHissLevel,
      craneTeleBp,
      craneTeleLevel,
      craneWinchOsc,
      craneWinchBp,
      craneWinchLevel,
      craneSlewOsc,
      craneSlewLp,
      craneSlewLevel,
      towerInvOsc,
      towerCarrierOsc,
      towerInvGain,
      towerCarrierGain,
      towerLevel,
      mudBp,
      mudLfo,
      mudLfoDepth,
      mudLevel,
      waterBp,
      waterLevel,
      offWinchOsc,
      offWinchBp,
      offWinchLevel,
      traffic,
  });
}

void Soundscape300::silence() {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  for (GainNode* g : {&n_->w8Level, &n_->exLevel, &n_->brakeLevel, &n_->fanLevel, &n_->steamLevel, &n_->rainLevel,
                      &n_->airLevel, &n_->cranePumpLevel, &n_->craneHydHissLevel, &n_->craneTeleLevel,
                      &n_->craneWinchLevel, &n_->craneSlewLevel, &n_->towerLevel, &n_->mudLevel, &n_->waterLevel,
                      &n_->offWinchLevel}) {
    g->gain.setTargetAtTime(0.0, t, 0.04);
  }
  for (auto& tv : n_->traffic) tv.mix.gain.setTargetAtTime(0.0, t, 0.05);
}

void Soundscape300::updateVehicle(const AudioContext& ctx, const AudioNode& master, const VehicleAudio300& s, double dt) {
  if (!ctx || !master || ctx.state() != "running") return;
  ensureReady(ctx, master);
  if (!n_) return;
  const double t = ctx.currentTime();
  const double rpm = std::max(0.0, finiteOr(s.rpm, 0.0));
  const double maxRpm = std::max(2000.0, finiteOr(s.maxRpm, 6500.0));
  const double load = clamp01(finiteOr(s.load, 0.0));
  const double spd = std::abs(finiteOr(s.speed, 0.0));
  const double braking = clamp01(finiteOr(s.braking, 0.0));
  const double normRpm = clamp01((rpm - 700.0) / std::max(500.0, maxRpm - 700.0));

  // Cabin acoustic muffle factor (closed cockpit softens exterior highs & amplifies interior warmth)
  const bool closedCab = s.inside && !s.doorOpen && !s.onFoot;
  const double cabMuffle = closedCab ? 0.52 : 1.0;

  // --- 1. VW Passat W8 4.0L / W8 Bi-Turbo Harmonic Voice & Sport Exhaust Drone ---
  const bool w8 = s.isCar && !s.onFoot && isW8Engine(s.tuningEngine);
  const bool sportEx = s.isCar && !s.onFoot && (isSportExhaust(s.tuningExhaust) || w8 || isTunedTurbo(s.tuningEngine));
  if (w8 && s.engineRunning && rpm > 120.0) {
    const double cycleHz = std::max(5.0, rpm / 120.0);  // 4-stroke cycle = rpm / 60 / 2
    const double biBoost = (s.tuningEngine == "w8_biturbo") ? 1.18 : 1.0;
    const double level = (0.022 + 0.036 * std::pow(load, 0.75) + 0.028 * normRpm) * biBoost * (closedCab ? 0.78 : 1.05);
    const double cutoff = (380.0 + 1850.0 * normRpm + 950.0 * load) * (closedCab ? 0.72 : 1.0);
    n_->w8Osc.frequency.setTargetAtTime(cycleHz, t, 0.03);
    n_->w8Lp.frequency.setTargetAtTime(cutoff, t, 0.05);
    n_->w8Level.gain.setTargetAtTime(level, t, 0.05);
  } else {
    n_->w8Level.gain.setTargetAtTime(0.0, t, 0.05);
  }

  if (sportEx && s.engineRunning && rpm > 200.0) {
    const double exBaseHz = w8 ? std::max(38.0, (rpm / 60.0) * 2.0) : std::max(32.0, (rpm / 60.0) * 1.5);
    const double bigFactor = (s.tuningExhaust == "big_single" || s.tuningExhaust == "quad_w8") ? 1.25 : 0.9;
    const double level = (0.010 + 0.024 * load + 0.015 * normRpm) * bigFactor * (closedCab ? 0.65 : 1.1);
    const double bpHz = (w8 ? 105.0 : 122.0) + 140.0 * normRpm + 75.0 * load;
    n_->exOsc.frequency.setTargetAtTime(exBaseHz, t, 0.03);
    n_->exBp.frequency.setTargetAtTime(bpHz, t, 0.05);
    n_->exLevel.gain.setTargetAtTime(level, t, 0.05);
  } else {
    n_->exLevel.gain.setTargetAtTime(0.0, t, 0.05);
  }

  // --- 2. Stateful mechanical transitions (gear shift, handbrake ratchet, seatbelt, burble, BOV) ---
  if (!vehPrimed_) {
    vehPrimed_ = true;
    lastGear_ = s.gear;
    lastHandbrake_ = s.handbrake;
    lastSeatbelt_ = s.seatbelt;
    prevLoad_ = load;
  } else {
    if (!s.onFoot) {
      if (s.gear != lastGear_) {
        playGearShift(s.gear, lastGear_, s.automatic);
        // Turbo BOV hiss on upshift under boost
        if ((s.turboCapable || isTunedTurbo(s.tuningEngine)) && peakBoost_ > 0.45 && t >= nextBovAt_) {
          playTurboBov(peakBoost_);
          nextBovAt_ = t + 0.55;
          peakBoost_ = 0.0;
        }
        lastGear_ = s.gear;
      }
      if (s.handbrake != lastHandbrake_) {
        playHandbrake(s.handbrake);
        lastHandbrake_ = s.handbrake;
      }
      if (s.seatbelt != lastSeatbelt_) {
        playSeatbelt(s.seatbelt);
        lastSeatbelt_ = s.seatbelt;
      }
      // Track boost & trigger overrun exhaust pops / BOV on sharp throttle lift
      const double curBoost = s.engineRunning ? load * clamp01(normRpm * 1.3) : 0.0;
      peakBoost_ = std::max(curBoost, peakBoost_ * std::max(0.0, 1.0 - dt * 1.4));
      if (s.engineRunning && prevLoad_ > 0.52 && load < 0.09) {
        if (sportEx && rpm > 2700.0 && t >= nextBurbleAt_) {
          const int pops = (w8 || s.tuningExhaust == "quad_w8" || s.tuningExhaust == "big_single") ? 4 : 2;
          playExhaustBurble(pops, clamp01(0.45 + 0.55 * normRpm) * (closedCab ? 0.65 : 1.0));
          nextBurbleAt_ = t + 0.85;
        }
        if ((s.turboCapable || isTunedTurbo(s.tuningEngine)) && peakBoost_ > 0.5 && t >= nextBovAt_) {
          playTurboBov(peakBoost_ * (closedCab ? 0.65 : 1.0));
          nextBovAt_ = t + 0.65;
          peakBoost_ = 0.0;
        }
      }
    }
    prevLoad_ = load;
  }

  // --- 3. Hot / Worn Brake Squeal (Component Wear 3.0.0) ---
  const double heatFactor = clamp01((finiteOr(s.maxBrakeTemp, 35.0) - 165.0) / 220.0);
  const double wearFactor = clamp01((0.40 - finiteOr(s.minBrakePad, 1.0)) / 0.35);
  const double squealDrive = std::max(heatFactor * 0.75, wearFactor);
  const double speedWindow = clamp01(spd / 1.4) * (1.0 - 0.55 * clamp01((spd - 14.0) / 18.0));
  if (!s.onFoot && braking > 0.12 && squealDrive > 0.05 && speedWindow > 0.05) {
    const double sqLvl = 0.018 * squealDrive * braking * speedWindow * (closedCab ? 0.58 : 1.0);
    const double pitchMod = 1.0 + 0.04 * std::sin(t * 17.0);
    n_->brakeOscA.frequency.setTargetAtTime((2680.0 + 180.0 * braking) * pitchMod, t, 0.05);
    n_->brakeOscB.frequency.setTargetAtTime((3380.0 + 210.0 * wearFactor) * pitchMod, t, 0.05);
    n_->brakeLevel.gain.setTargetAtTime(sqLvl, t, 0.06);
  } else {
    n_->brakeLevel.gain.setTargetAtTime(0.0, t, 0.05);
  }

  // --- 4. Radiator Cooling Fan Hum & Pressurized Overheat Steam ---
  const double coolant = finiteOr(s.coolantTemp, 86.0);
  const double fanOk = clamp01(finiteOr(s.fanHealth, 1.0));
  if (!s.onFoot && s.engineRunning && coolant > 92.0 && fanOk > 0.25) {
    const double duty = clamp01((coolant - 92.0) / 18.0) * fanOk;
    n_->fanOsc.frequency.setTargetAtTime(165.0 + 75.0 * duty, t, 0.25);
    n_->fanLevel.gain.setTargetAtTime(0.018 * duty * (closedCab ? 0.55 : 1.0), t, 0.25);
  } else {
    n_->fanLevel.gain.setTargetAtTime(0.0, t, 0.2);
  }

  const double steamDuty = (!s.onFoot && (coolant > 107.0 || s.fluidLeakCoolant))
                               ? clamp01(std::max((coolant - 107.0) / 18.0, s.fluidLeakCoolant ? 0.55 : 0.0))
                               : 0.0;
  if (steamDuty > 0.01) {
    n_->steamBp.frequency.setTargetAtTime(3400.0 + 950.0 * steamDuty, t, 0.15);
    n_->steamLevel.gain.setTargetAtTime(0.028 * steamDuty * (closedCab ? 0.62 : 1.0), t, 0.18);
  } else {
    n_->steamLevel.gain.setTargetAtTime(0.0, t, 0.18);
  }

  // --- 5. Weather Rain Patter & Windshield Wiper Sweeps ---
  const double rain = clamp01(finiteOr(s.rain, 0.0));
  if (rain > 0.02) {
    // Muffled warm roof/windshield patter inside cabin vs open crisp rainfall outside
    const double rainFreq = closedCab ? (920.0 + 380.0 * rain) : (2300.0 + 900.0 * rain);
    const double rainGain = (closedCab ? 0.022 : 0.034) * std::pow(rain, 0.85);
    n_->rainBp.frequency.setTargetAtTime(rainFreq, t, 0.2);
    n_->rainLevel.gain.setTargetAtTime(rainGain, t, 0.25);
  } else {
    n_->rainLevel.gain.setTargetAtTime(0.0, t, 0.25);
  }

  if (!s.onFoot && s.wiperLevel > 0) {
    const double period = (s.wiperLevel == 1) ? 2.8 : (s.wiperLevel == 2 ? 1.15 : 0.68);
    wiperTimer_ += std::max(0.0, dt);
    if (wiperTimer_ >= period) {
      wiperTimer_ = 0.0;
      playWiperSweep(closedCab);
    }
  } else {
    wiperTimer_ = 0.0;
  }

  // --- 6. Subtle Exterior Air Ambience (prevents vacuum silence on foot / chase camera) ---
  const double airGain = closedCab ? 0.002 : (0.0085 + 0.004 * clamp01(spd / 25.0)) * cabMuffle;
  n_->airBp.frequency.setTargetAtTime(closedCab ? 220.0 : (320.0 + 180.0 * clamp01(spd / 30.0)), t, 0.3);
  n_->airLevel.gain.setTargetAtTime(airGain, t, 0.35);
}

void Soundscape300::updateCrane(const AudioContext& ctx, const AudioNode& master, const CraneAudio300& s, double dt) {
  (void)dt;
  if (!ctx || !master || ctx.state() != "running") return;
  ensureReady(ctx, master);
  if (!n_) return;
  const double t = ctx.currentTime();

  if (!s.active) {
    n_->cranePumpLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->craneHydHissLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->craneTeleLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->craneWinchLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->craneSlewLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->towerLevel.gain.setTargetAtTime(0.0, t, 0.08);
    cranePrimed_ = false;
    return;
  }

  const double slewA = clamp01(std::abs(finiteOr(s.slewCmd, 0.0)));
  const double hoistA = clamp01(std::abs(finiteOr(s.hoistCmd, 0.0)));
  const double boomA = clamp01(std::abs(finiteOr(s.boomCmd, 0.0)));
  const double teleA = clamp01(std::abs(finiteOr(s.teleCmd, 0.0)));
  const double outA = clamp01(finiteOr(s.outriggerAct, 0.0));
  const double lmi = clampVal(finiteOr(s.lmiRatio, 0.0), 0.0, 1.2);
  const double loadFactor = clamp01(std::max(lmi, finiteOr(s.loadTensionKn, 0.0) / 140.0));
  const double totalAct = clamp01(slewA + hoistA + boomA + teleA + outA);
  const double cabMul = s.inside ? 0.72 : 1.0;

  // Stateful crane events (outrigger pad touchdown, winch drum brake clunk, electric contactor)
  if (!cranePrimed_) {
    cranePrimed_ = true;
    lastPadsDown_ = s.padsDown;
    prevHoistAbs_ = hoistA;
    prevCraneAct_ = totalAct;
  } else {
    if (!s.isTower && s.padsDown != lastPadsDown_) {
      playOutriggerPad(s.padsDown);
      lastPadsDown_ = s.padsDown;
    }
    // Electromagnetic winch brake engages when hoisting stops
    if (prevHoistAbs_ > 0.18 && hoistA < 0.05) {
      playCraneBrakeClunk(s.isTower);
    }
    // Tower crane electric relay contactor clack when energizing drives from idle
    if (s.isTower && prevCraneAct_ < 0.05 && totalAct > 0.18) {
      playCraneBrakeClunk(true);
    }
    prevHoistAbs_ = hoistA;
    prevCraneAct_ = totalAct;
  }

  if (s.isTower) {
    // Dedicated 3-phase electric inverter & drum/trolley drives for Tower Crane
    n_->cranePumpLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->craneHydHissLevel.gain.setTargetAtTime(0.0, t, 0.08);
    const double invHz = 125.0 + 240.0 * std::max(hoistA, teleA) + 95.0 * slewA + 65.0 * loadFactor;
    const double carHz = 1780.0 + 380.0 * hoistA + 220.0 * loadFactor;
    const double lvl = (0.008 + 0.036 * totalAct * (0.75 + 0.45 * loadFactor)) * cabMul;
    n_->towerInvOsc.frequency.setTargetAtTime(invHz, t, 0.06);
    n_->towerCarrierOsc.frequency.setTargetAtTime(carHz, t, 0.06);
    n_->towerLevel.gain.setTargetAtTime(totalAct > 0.03 ? lvl : 0.003 * cabMul, t, 0.08);

    // Subtle steel trolley/slew rumble
    n_->craneSlewOsc.frequency.setTargetAtTime(68.0 + 42.0 * slewA, t, 0.08);
    n_->craneSlewLevel.gain.setTargetAtTime(slewA > 0.03 ? 0.018 * slewA * cabMul : 0.0, t, 0.08);
    n_->craneTeleBp.frequency.setTargetAtTime(190.0 + 70.0 * teleA, t, 0.08);
    n_->craneTeleLevel.gain.setTargetAtTime(teleA > 0.03 ? 0.015 * teleA * cabMul : 0.0, t, 0.08);
    n_->craneWinchOsc.frequency.setTargetAtTime(340.0 + 290.0 * hoistA + 120.0 * loadFactor, t, 0.07);
    n_->craneWinchLevel.gain.setTargetAtTime(hoistA > 0.03 ? 0.022 * hoistA * (0.7 + 0.5 * loadFactor) * cabMul : 0.0, t, 0.07);
    return;
  }

  // Diesel-hydraulic Mobile Crane & Loader Crane
  n_->towerLevel.gain.setTargetAtTime(0.0, t, 0.08);

  // 1. Axial-piston hydraulic pump whine (rises sharply with flow + load pressure!)
  const double hydDemand = clamp01(boomA * 1.15 + teleA * 1.05 + outA * 0.95 + hoistA * 0.75 + slewA * 0.55);
  const double pumpHz = 215.0 + 255.0 * hydDemand + 135.0 * loadFactor;
  const double pumpLvl = (0.006 + 0.032 * hydDemand * (0.70 + 0.55 * loadFactor)) * cabMul;
  n_->cranePumpOsc.frequency.setTargetAtTime(pumpHz, t, 0.05);
  n_->cranePumpBp.frequency.setTargetAtTime(pumpHz * 2.1, t, 0.06);
  n_->cranePumpLevel.gain.setTargetAtTime(hydDemand > 0.02 ? pumpLvl : 0.004 * cabMul, t, 0.07);

  // 2. High-pressure hydraulic spool valve & oil-flow hiss
  const double hissLvl = 0.026 * hydDemand * (0.65 + 0.65 * loadFactor) * cabMul;
  n_->craneHydHissBp.frequency.setTargetAtTime(2100.0 + 1450.0 * loadFactor + 600.0 * hydDemand, t, 0.06);
  n_->craneHydHissLevel.gain.setTargetAtTime(hydDemand > 0.02 ? hissLvl : 0.0, t, 0.07);

  // 3. Telescoping boom wear-pad groan & outrigger steel beam slide rumble
  const double slideAct = clamp01(teleA + outA * 0.9 + boomA * 0.35);
  n_->craneTeleBp.frequency.setTargetAtTime(125.0 + 75.0 * slideAct + 45.0 * loadFactor, t, 0.08);
  n_->craneTeleLevel.gain.setTargetAtTime(slideAct > 0.03 ? 0.034 * slideAct * (0.75 + 0.4 * loadFactor) * cabMul : 0.0, t, 0.08);

  // 4. Winch drum planetary gearbox whine + cable tension resonance
  n_->craneWinchOsc.frequency.setTargetAtTime(320.0 + 340.0 * hoistA + 150.0 * loadFactor, t, 0.06);
  n_->craneWinchBp.frequency.setTargetAtTime(640.0 + 480.0 * hoistA, t, 0.06);
  n_->craneWinchLevel.gain.setTargetAtTime(hoistA > 0.03 ? 0.025 * hoistA * (0.7 + 0.6 * loadFactor) * cabMul : 0.0, t, 0.07);

  // 5. Slewing-ring planetary turntable rumble
  n_->craneSlewOsc.frequency.setTargetAtTime(74.0 + 62.0 * slewA + 22.0 * loadFactor, t, 0.07);
  n_->craneSlewLevel.gain.setTargetAtTime(slewA > 0.03 ? 0.030 * slewA * cabMul : 0.0, t, 0.08);
}

void Soundscape300::updateOffroad(const AudioContext& ctx, const AudioNode& master, const OffroadAudio300& s, double dt) {
  if (!ctx || !master || ctx.state() != "running") return;
  ensureReady(ctx, master);
  if (!n_) return;
  const double t = ctx.currentTime();

  if (!s.active) {
    n_->mudLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->waterLevel.gain.setTargetAtTime(0.0, t, 0.08);
    n_->offWinchLevel.gain.setTargetAtTime(0.0, t, 0.08);
    offroadPrimed_ = false;
    return;
  }

  const double spd = std::abs(finiteOr(s.speed, 0.0));
  const double slip = clamp01(finiteOr(s.wheelSlip, 0.0));
  const double rut = clamp01(finiteOr(s.rutDepth, 0.0) / 0.35);
  const double water = clamp01(finiteOr(s.waterDepth, 0.0) / 0.75);
  const double wheelMotion = clamp01(spd / 7.5 + slip * 0.85);
  const double cabMul = s.inside ? 0.62 : 1.0;

  if (!offroadPrimed_) {
    offroadPrimed_ = true;
    lastDiffLock_ = s.diffLock;
    lastLowRange_ = s.lowRange;
  } else {
    if (s.diffLock != lastDiffLock_) {
      playDiffLock(s.diffLock);
      lastDiffLock_ = s.diffLock;
    }
    if (s.lowRange != lastLowRange_) {
      playDiffLock(s.lowRange);
      lastLowRange_ = s.lowRange;
    }
  }

  // Mud squelch (surface 1=Mud, 2=DeepSwamp) or Snow crunch (3=DeepSnow)
  const bool isMud = (s.surface == 1 || s.surface == 2);
  const bool isSnow = (s.surface == 3);
  if ((isMud || isSnow) && wheelMotion > 0.04) {
    const double baseFreq = isSnow ? (1450.0 + 420.0 * wheelMotion) : (260.0 + 280.0 * wheelMotion + 140.0 * rut);
    const double lfoRate = isSnow ? 14.0 : (4.5 + 8.5 * wheelMotion);
    const double lvl = (isSnow ? 0.026 : 0.042) * wheelMotion * (0.55 + 0.55 * std::max(rut, slip)) * cabMul;
    n_->mudBp.frequency.setTargetAtTime(baseFreq, t, 0.08);
    n_->mudLfo.frequency.setTargetAtTime(lfoRate, t, 0.1);
    n_->mudLfoDepth.gain.setTargetAtTime(isSnow ? 90.0 : (110.0 + 120.0 * slip), t, 0.1);
    n_->mudLevel.gain.setTargetAtTime(lvl, t, 0.09);
  } else {
    n_->mudLevel.gain.setTargetAtTime(0.0, t, 0.1);
  }

  // Wading water bow-wave splash (surface 4=RiverBed or waterDepth > 0.04 m)
  if (water > 0.04 && wheelMotion > 0.03) {
    const double wLvl = 0.048 * water * wheelMotion * cabMul;
    n_->waterBp.frequency.setTargetAtTime(980.0 + 1350.0 * wheelMotion, t, 0.08);
    n_->waterLevel.gain.setTargetAtTime(wLvl, t, 0.1);
  } else {
    n_->waterLevel.gain.setTargetAtTime(0.0, t, 0.12);
  }

  // Loaded electric / hydraulic recovery winch whine + rhythmic steel-cable ratchet clicks
  const double tensionNorm = clamp01(finiteOr(s.winchTensionN, 0.0) / 28000.0);
  if (s.winchAttached && tensionNorm > 0.04) {
    n_->offWinchOsc.frequency.setTargetAtTime(240.0 + 310.0 * tensionNorm, t, 0.06);
    n_->offWinchBp.frequency.setTargetAtTime(520.0 + 580.0 * tensionNorm, t, 0.06);
    n_->offWinchLevel.gain.setTargetAtTime(0.028 * (0.45 + 0.55 * tensionNorm) * cabMul, t, 0.07);
    winchClickTimer_ += std::max(0.0, dt);
    const double clickStep = 0.19 - 0.09 * tensionNorm;
    if (winchClickTimer_ >= clickStep) {
      winchClickTimer_ = 0.0;
      burstNoise(t, "bandpass", 2850.0 + 600.0 * tensionNorm, 4.5, 0.045 * cabMul, 0.022, 0.0);
    }
  } else {
    n_->offWinchLevel.gain.setTargetAtTime(0.0, t, 0.07);
    winchClickTimer_ = 0.0;
  }
}

void Soundscape300::stepTraffic(double ex, double ez, double rxRaw, double rzRaw, bool inside, double vx, double vz) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  std::stable_sort(nearTraffic_.begin(), nearTraffic_.end(),
                   [](const TrafficSample& a, const TrafficSample& b) { return a.d < b.d; });
  const double rLen = std::hypot(rxRaw, rzRaw);
  const double rx = (rLen > 1e-6 && std::isfinite(rLen)) ? rxRaw / rLen : 1.0;
  const double rz = (rLen > 1e-6 && std::isfinite(rLen)) ? rzRaw / rLen : 0.0;
  const double cabMul = inside ? 0.36 : 1.0;

  for (size_t i = 0; i < TRAFFIC_SLOTS; i++) {
    Nodes::TrafficVoice& tv = n_->traffic[i];
    if (i >= nearTraffic_.size()) {
      tv.mix.gain.setTargetAtTime(0.0, t, 0.12);
      continue;
    }
    const TrafficSample& c = nearTraffic_[i];
    const double dist = std::max(2.5, c.d);
    const double spd = std::abs(c.v);
    const double ux = (ex - c.x) / dist;
    const double uz = (ez - c.z) / dist;
    const double srcToward = (-std::sin(c.yaw) * ux - std::cos(c.yaw) * uz) * c.v;
    const double lstToward = -(vx * ux + vz * uz);
    const double dop = clampVal(doppler(srcToward, lstToward), 0.72, 1.38);

    const bool heavy = c.length > 7.5;
    const double distAtten = clamp01(1.0 - dist / 68.0);
    const double prox = (5.5 / dist) * distAtten;
    const double spdFactor = clamp01(spd / 22.0);
    const double lvl = std::min(0.055, 0.036 * prox * (0.35 + 0.95 * spdFactor) * (heavy ? 1.35 : 1.0)) * cabMul;

    const double baseTireHz = (inside ? 460.0 : 820.0) + 520.0 * spdFactor;
    const double baseHumHz = (heavy ? 54.0 : 82.0) + (heavy ? 24.0 : 48.0) * spdFactor;

    tv.tireBp.frequency.setTargetAtTime(baseTireHz * dop, t, 0.06);
    tv.humOsc.frequency.setTargetAtTime(baseHumHz * dop, t, 0.06);
    tv.humGain.gain.setTargetAtTime(heavy ? 0.34 : 0.15, t, 0.08);
    tv.mix.gain.setTargetAtTime(lvl, t, 0.07);
    if (tv.hasPan) {
      const double pan = clampVal(((c.x - ex) * rx + (c.z - ez) * rz) / dist, -1.0, 1.0) * 0.85;
      tv.pan.pan.setTargetAtTime(pan, t, 0.05);
    }
  }
}

// ---------------------------------------------------------------------------- one-shot procedural foley

void Soundscape300::burstNoise(double t, const char* filterType, double freq, double q, double level, double dur, double pan) {
  if (!n_ || level <= 1e-5 || dur <= 1e-4) return;
  const AudioContext& ctx = n_->ctx;
  AudioBufferSourceNode src = ctx.createBufferSource();
  src.buffer(n_->noiseBuf);
  BiquadFilterNode f = ctx.createBiquadFilter();
  f.type(filterType);
  f.frequency.value(clampVal(freq, 40.0, 16000.0));
  f.Q.value(clampVal(q, 0.2, 24.0));
  GainNode g = ctx.createGain();
  g.gain.setValueAtTime(0.0001, t);
  g.gain.linearRampToValueAtTime(level, t + std::min(0.008, dur * 0.2));
  g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
  src.connect(f).connect(g);
  if (ctx.hasStereoPanner() && std::abs(pan) > 0.02) {
    StereoPannerNode p = ctx.createStereoPanner();
    p.pan.value(clampVal(pan, -1.0, 1.0));
    g.connect(p).connect(n_->root);
  } else {
    g.connect(n_->root);
  }
  src.start(t, rand01() * 1.4, dur + 0.04);
}

void Soundscape300::burstTone(double t, const char* wave, double f0, double f1, double level, double dur, double pan) {
  if (!n_ || level <= 1e-5 || dur <= 1e-4) return;
  const AudioContext& ctx = n_->ctx;
  OscillatorNode o = ctx.createOscillator();
  o.type(wave);
  o.frequency.setValueAtTime(clampVal(f0, 20.0, 14000.0), t);
  if (std::abs(f1 - f0) > 1.0) {
    o.frequency.exponentialRampToValueAtTime(clampVal(f1, 20.0, 14000.0), t + dur);
  }
  GainNode g = ctx.createGain();
  g.gain.setValueAtTime(0.0001, t);
  g.gain.linearRampToValueAtTime(level, t + std::min(0.006, dur * 0.15));
  g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
  o.connect(g);
  if (ctx.hasStereoPanner() && std::abs(pan) > 0.02) {
    StereoPannerNode p = ctx.createStereoPanner();
    p.pan.value(clampVal(pan, -1.0, 1.0));
    g.connect(p).connect(n_->root);
  } else {
    g.connect(n_->root);
  }
  o.start(t);
  o.stop(t + dur + 0.02);
}

void Soundscape300::playImpact(double speedMps, bool glassShatter, bool fluidRupture, double panX) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const double spd = std::max(0.0, finiteOr(speedMps, 0.0));
  if (spd < 0.8) return;
  const double sev = clamp01((spd - 0.8) / 28.0);  // 0 at 3 km/h .. 1 at ~105+ km/h
  const double extreme = clamp01((spd - 25.0) / 45.0);  // extra violence up to 250 km/h!
  const double pan = clampVal(panX, -0.85, 0.85);

  // Layer 1: Sub-bass structural chassis impact punch (95 -> 22 Hz)
  burstTone(t, "sine", 88.0 + 28.0 * sev, 24.0, 0.16 + 0.34 * sev + 0.14 * extreme, 0.18 + 0.32 * sev, pan);
  burstNoise(t, "lowpass", 420.0 + 480.0 * sev, 0.9, 0.14 + 0.30 * sev, 0.14 + 0.28 * sev, pan);

  // Layer 2: Multi-modal crumpling sheet-metal crunch (staggered metallic partials + tearing mid-noise)
  const int modalCount = (sev > 0.35) ? 4 : 2;
  const double freqs[4] = {265.0, 485.0, 810.0, 1290.0};
  for (int i = 0; i < modalCount; i++) {
    const double dt = 0.012 * i + rand01() * 0.018;
    const double fStart = freqs[i] * (0.9 + 0.22 * rand01());
    burstTone(t + dt, (i % 2 == 0) ? "triangle" : "sawtooth", fStart, fStart * 0.68,
              (0.04 + 0.09 * sev) / (1.0 + 0.25 * i), 0.12 + 0.18 * sev, pan + (rand01() - 0.5) * 0.3);
  }
  burstNoise(t + 0.02, "bandpass", 1150.0 + 750.0 * sev, 1.4, 0.10 + 0.22 * sev, 0.18 + 0.30 * sev, pan);

  // Layer 3: Shattering automotive safety glass (for moderate/severe crashes >= 7 m/s or explicit glassShatter)
  if (glassShatter || spd >= 7.0) {
    const int shards = 8 + static_cast<int>(sev * 8.0);
    for (int i = 0; i < shards; i++) {
      const double dt = 0.03 + rand01() * (0.28 + 0.25 * sev);
      const double f = 3200.0 + rand01() * 4800.0;
      burstTone(t + dt, "sine", f, f * 0.94, 0.018 + 0.024 * sev, 0.04 + rand01() * 0.06,
                clampVal(pan + (rand01() - 0.5) * 0.8, -0.9, 0.9));
    }
    burstNoise(t + 0.04, "highpass", 4200.0, 0.8, 0.07 + 0.11 * sev, 0.24 + 0.28 * sev, pan);
  }

  // Layer 4: Bouncing metal debris & broken suspension clatter
  if (spd >= 9.0) {
    const int clinks = 3 + static_cast<int>(extreme * 3.0);
    for (int i = 0; i < clinks; i++) {
      const double dt = 0.18 + i * (0.11 + 0.05 * rand01());
      const double f = 1400.0 + rand01() * 1900.0;
      burstTone(t + dt, "triangle", f, f * 0.82, 0.024 * (1.0 - 0.12 * i), 0.06,
                clampVal(pan + (rand01() - 0.5) * 0.9, -0.9, 0.9));
    }
  }

  // Layer 5: Immediate punctured radiator / coolant steam burst
  if (fluidRupture || spd >= 16.0) {
    burstNoise(t + 0.12, "bandpass", 4100.0, 1.2, 0.065 + 0.05 * sev, 0.95 + 0.65 * sev, pan);
  }
}

void Soundscape300::playGearShift(int newGear, int prevGear, bool automatic) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (automatic) {
    // Crisp gated automatic selector detents
    burstNoise(t, "bandpass", 1850.0, 3.8, 0.065, 0.035, 0.12);
    burstTone(t, "triangle", 340.0, 190.0, 0.032, 0.04, 0.12);
    return;
  }
  // Manual H-shifter: gate release clack -> linkage slide -> crisp synchro engagement snick
  if (prevGear != 0) {
    burstNoise(t, "bandpass", 1400.0, 3.0, 0.055, 0.032, 0.15);
  }
  const double engageT = (prevGear != 0 && newGear != 0) ? t + 0.055 : t + 0.015;
  if (newGear == -1) {
    // Straight-cut reverse gear heavier clunk
    burstTone(engageT, "triangle", 220.0, 110.0, 0.075, 0.065, 0.15);
    burstNoise(engageT, "bandpass", 2150.0, 4.0, 0.085, 0.045, 0.15);
  } else if (newGear > 0) {
    burstTone(engageT, "triangle", 290.0, 145.0, 0.055, 0.05, 0.15);
    burstNoise(engageT, "bandpass", 2350.0, 4.2, 0.075, 0.038, 0.15);
  }
}

void Soundscape300::playDoor(bool opening, bool heavy) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (opening) {
    // Handle pull click + metallic latch release + subtle seal pop
    burstNoise(t, "bandpass", heavy ? 1450.0 : 2100.0, 4.2, 0.09, 0.028, -0.35);
    burstTone(t + 0.022, "triangle", heavy ? 420.0 : 620.0, 260.0, 0.055, 0.045, -0.35);
    burstNoise(t + 0.035, "lowpass", 360.0, 1.0, 0.06, 0.07, -0.35);
  } else {
    // Damped heavy sheet-metal slam + cabin air-pressure thump + double latch engagement
    burstTone(t, "sine", heavy ? 78.0 : 102.0, heavy ? 32.0 : 44.0, heavy ? 0.24 : 0.18, 0.14, -0.35);
    burstNoise(t, "lowpass", heavy ? 280.0 : 380.0, 1.1, heavy ? 0.22 : 0.16, 0.15, -0.35);
    burstNoise(t + 0.016, "bandpass", heavy ? 1350.0 : 1950.0, 3.6, 0.11, 0.04, -0.35);
  }
}

void Soundscape300::playHandbrake(bool engaged) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (engaged) {
    // 4 rapid mechanical ratchet teeth ("zip-zip-zip-click")
    for (int i = 0; i < 4; i++) {
      const double dt = i * 0.042;
      burstNoise(t + dt, "bandpass", 2600.0 + i * 240.0, 5.2, 0.068, 0.022, 0.1);
      burstTone(t + dt, "triangle", 1100.0 + i * 110.0, 720.0, 0.022, 0.02, 0.1);
    }
  } else {
    // Thumb button press + damped lever drop
    burstNoise(t, "bandpass", 1700.0, 3.5, 0.055, 0.03, 0.1);
    burstTone(t + 0.04, "sine", 145.0, 72.0, 0.065, 0.075, 0.1);
  }
}

void Soundscape300::playSeatbelt(bool buckled) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (buckled) {
    burstTone(t, "triangle", 2200.0, 1650.0, 0.05, 0.022, 0.2);
    burstNoise(t + 0.028, "bandpass", 3400.0, 6.0, 0.075, 0.025, 0.2);
  } else {
    burstNoise(t, "bandpass", 2900.0, 5.0, 0.065, 0.03, 0.2);
  }
}

void Soundscape300::playDiffLock(bool engaged) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  burstTone(t, "sine", engaged ? 130.0 : 105.0, 48.0, 0.13, 0.11, 0.0);
  burstNoise(t + 0.012, "bandpass", 1550.0, 3.2, 0.10, 0.055, 0.0);
  burstNoise(t + 0.025, "bandpass", 3600.0, 1.4, 0.05, 0.09, 0.0);
}

void Soundscape300::playExhaustBurble(int pops, double intensity) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const int count = std::clamp(pops, 1, 6);
  const double lvl = clamp01(intensity);
  double off = 0.03;
  for (int i = 0; i < count; i++) {
    const double pLvl = (0.055 + 0.05 * rand01()) * lvl;
    burstTone(t + off, "sine", 175.0 + 75.0 * rand01(), 62.0, pLvl, 0.065, 0.0);
    burstNoise(t + off, "bandpass", 340.0 + 260.0 * rand01(), 1.8, pLvl * 0.9, 0.075, 0.0);
    off += 0.075 + 0.095 * rand01();
  }
}

void Soundscape300::playTurboBov(double boost) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const double b = clamp01(boost);
  // Classic turbo BOV "pshh-tu-tu-tu" flutter
  for (int i = 0; i < 3; i++) {
    const double dt = i * 0.068;
    const double amp = (0.052 * b) * (1.0 - 0.24 * i);
    burstNoise(t + dt, "bandpass", 3600.0 - 480.0 * i, 3.2, amp, 0.075, 0.0);
  }
}

void Soundscape300::playCraneHook(bool attached) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  // Authentic steel chain link jingle + heavy steel clevis shackle latch
  const int links = attached ? 4 : 3;
  for (int i = 0; i < links; i++) {
    const double dt = i * 0.036 + rand01() * 0.012;
    const double f = 2150.0 + rand01() * 1450.0;
    burstTone(t + dt, "triangle", f, f * 0.88, 0.048, 0.075, (rand01() - 0.5) * 0.25);
  }
  const double snapT = t + 0.095;
  burstTone(snapT, "sine", attached ? 240.0 : 185.0, 92.0, 0.11, 0.09, 0.0);
  burstNoise(snapT, "bandpass", 1750.0, 3.5, 0.095, 0.055, 0.0);
}

void Soundscape300::playCraneCargoHit(double intensity) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const double k = clampVal(finiteOr(intensity, 0.5), 0.15, 1.5);
  burstTone(t, "sine", 78.0, 26.0, 0.18 * k, 0.24, 0.0);
  burstNoise(t, "lowpass", 310.0, 1.0, 0.15 * k, 0.22, 0.0);
  burstTone(t + 0.02, "triangle", 420.0, 290.0, 0.05 * k, 0.16, 0.0);
}

void Soundscape300::playOutriggerPad(bool down) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (down) {
    // Heavy steel float pad planting onto asphalt + hydraulic pressure settle
    burstTone(t, "sine", 95.0, 34.0, 0.20, 0.18, 0.0);
    burstNoise(t, "lowpass", 420.0, 1.1, 0.16, 0.16, 0.0);
    burstNoise(t + 0.04, "bandpass", 2200.0, 1.5, 0.06, 0.14, 0.0);
  } else {
    burstNoise(t, "bandpass", 1800.0, 2.2, 0.07, 0.09, 0.0);
  }
}

void Soundscape300::playCraneBrakeClunk(bool electricContactor) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (electricContactor) {
    // Heavy 400V switchgear cabinet contactor snap
    burstNoise(t, "bandpass", 2200.0, 4.5, 0.085, 0.032, 0.0);
    burstTone(t, "square", 190.0, 110.0, 0.045, 0.04, 0.0);
  } else {
    // Hydraulic/electromagnetic winch drum brake lock
    burstTone(t, "sine", 145.0, 58.0, 0.11, 0.085, 0.0);
    burstNoise(t, "bandpass", 1450.0, 3.0, 0.08, 0.045, 0.0);
  }
}

void Soundscape300::playCraneLmiAlarm(bool critical) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  if (critical) {
    // Urgent German cab LMI overload dual-tone warble
    burstTone(t, "square", 2850.0, 2850.0, 0.032, 0.11, 0.0);
    burstTone(t + 0.12, "square", 2240.0, 2240.0, 0.032, 0.11, 0.0);
  } else {
    // 90% approach piezo warning pulse
    burstTone(t, "triangle", 2420.0, 2420.0, 0.030, 0.14, 0.0);
  }
}

void Soundscape300::playIceCrack(double severity) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const double k = clampVal(finiteOr(severity, 0.8), 0.2, 1.3);
  // Signature frozen-river brittle crack: sharp downward chirping laser-like dispersion + sub-ice groan
  burstTone(t, "sawtooth", 3400.0, 380.0, 0.095 * k, 0.16, (rand01() - 0.5) * 0.7);
  burstTone(t + 0.03, "sine", 145.0, 52.0, 0.16 * k, 0.34, 0.0);
  burstNoise(t, "bandpass", 2600.0, 2.2, 0.11 * k, 0.12, (rand01() - 0.5) * 0.6);
  burstTone(t + 0.09, "triangle", 1950.0, 620.0, 0.055 * k, 0.12, (rand01() - 0.5) * 0.7);
}

void Soundscape300::playWiperSweep(bool inside) {
  if (!n_) return;
  const double t = n_->ctx.currentTime();
  const double lvl = inside ? 0.034 : 0.018;
  // Rubber blade glide + end-of-stroke reversal soft thump
  burstNoise(t, "bandpass", 1250.0, 2.0, lvl, 0.26, -0.15);
  burstTone(t + 0.24, "sine", 115.0, 65.0, lvl * 0.7, 0.045, 0.15);
}

}  // namespace fs
