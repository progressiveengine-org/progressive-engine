// SPDX-License-Identifier: AGPL-3.0-only
#include "core/config.h"
#include "geo/gpstracker.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>

#include "platform/plat.h"

namespace fs {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEarthR = 6371000.0;
constexpr size_t kMaxRamImuSamples = 60000;
constexpr size_t kMaxStoredImuSamples = 400;
constexpr size_t kMaxStoredTracks = 30;

std::string nowIsoUtc() {
  const double ms = plat::dateMs();
  const std::time_t secs = static_cast<std::time_t>(ms / 1000.0);
  std::tm tm{};
#if defined(_WIN32)
  gmtime_s(&tm, &secs);
#else
  gmtime_r(&secs, &tm);
#endif
  char buf[80];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02dZ",
                tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                tm.tm_hour, tm.tm_min, tm.tm_sec);
  return buf;
}

std::string makeTrackId() {
  static int seq = 0;
  const long long ms = static_cast<long long>(plat::dateMs());
  char buf[48];
  std::snprintf(buf, sizeof(buf), "gps_%lld_%d", ms, ++seq);
  return buf;
}

double wrapDeg180(double d) {
  while (d > 180.0) d -= 360.0;
  while (d < -180.0) d += 360.0;
  return d;
}

double transportSpeedMs(const std::string& transport) {
  if (transport == "foot") return 1.35;
  if (transport == "bicycle") return 5.0;
  if (transport == "ebike") return 7.8;
  if (transport == "tram") return 7.5;
  if (transport == "bus") return 8.0;
  if (transport == "motorcycle") return 13.0;
  return 11.5;
}

std::string turnArrowFor(const std::string& kind) {
  if (kind == "arrive") return "🏁";
  if (kind == "slight_left") return "↖";
  if (kind == "left") return "←";
  if (kind == "sharp_left") return "↙";
  if (kind == "slight_right") return "↗";
  if (kind == "right") return "→";
  if (kind == "sharp_right") return "↘";
  if (kind == "u_turn") return "↺";
  return "↑";
}

double jnum(const Json& j, const char* k, double def = 0) {
  if (!j.isObject() || !j.has(k)) return def;
  const Json& v = j.at(k);
  return (v.isNumber() && std::isfinite(v.number)) ? v.number : def;
}

bool jbool(const Json& j, const char* k, bool def = false) {
  if (!j.isObject() || !j.has(k)) return def;
  const Json& v = j.at(k);
  return v.isBool() ? v.boolean : def;
}

std::string jstr(const Json& j, const char* k, const std::string& def = "") {
  if (!j.isObject() || !j.has(k)) return def;
  const Json& v = j.at(k);
  return v.isString() ? v.str : def;
}

}  // namespace

double RealWorldNavigator::haversineM(double lat1, double lon1, double lat2, double lon2) {
  const double dLat = (lat2 - lat1) * kPi / 180.0;
  const double dLon = (lon2 - lon1) * kPi / 180.0;
  const double a = std::sin(dLat * 0.5) * std::sin(dLat * 0.5) +
                   std::cos(lat1 * kPi / 180.0) * std::cos(lat2 * kPi / 180.0) *
                   std::sin(dLon * 0.5) * std::sin(dLon * 0.5);
  return 2.0 * kEarthR * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
}

double RealWorldNavigator::bearingDeg(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = lat1 * kPi / 180.0;
  const double p2 = lat2 * kPi / 180.0;
  const double dl = (lon2 - lon1) * kPi / 180.0;
  const double y = std::sin(dl) * std::cos(p2);
  const double x = std::cos(p1) * std::sin(p2) - std::sin(p1) * std::cos(p2) * std::cos(dl);
  double deg = std::atan2(y, x) * 180.0 / kPi;
  if (deg < 0) deg += 360.0;
  return deg;
}

// --- 3.0.6: Live Calibrated RiderPaceProfile ---------------------------------

namespace {

double maxPlausibleSpeedMs(const std::string& transport) {
  if (transport == "foot") return 10.0;       // 36 km/h sprint ceiling
  if (transport == "bicycle") return 24.0;    // 86 km/h steep descent ceiling
  if (transport == "ebike") return 28.0;      // 101 km/h steep descent ceiling
  if (transport == "bus" || transport == "tram") return 40.0;  // 144 km/h
  return 75.0;                                // 270 km/h car/motorcycle ceiling
}

double defaultSimSpeedMs(const std::string& transport) {
  if (transport == "foot") return 1.6;        // ~5.8 km/h brisk walk
  if (transport == "bicycle") return 5.5;     // ~19.8 km/h cycling
  if (transport == "ebike") return 7.5;       // ~27.0 km/h e-bike
  if (transport == "bus") return 9.5;         // ~34.2 km/h city bus
  if (transport == "tram") return 10.5;       // ~37.8 km/h tram
  return 12.5;                                // ~45.0 km/h urban driving
}

/**
 * 3.0.8: Detect physically impossible GPS teleport / cell-tower / mock jumps so they are
 * never added to travelled distance, unique-street coverage, or rider pace calibration.
 */
bool isGpsTeleport(double stepM, double dtSec, double accuracyM, const std::string& transport) {
  if (!std::isfinite(stepM) || stepM <= 25.0) return false;
  if (dtSec <= 0.05) return stepM > 25.0;
  const double maxMs = maxPlausibleSpeedMs(transport);
  const double impliedMs = stepM / dtSec;
  if (stepM > 35.0 && impliedMs > maxMs) return true;
  if (stepM > 250.0 && (dtSec < 5.0 || (accuracyM > 45.0 && dtSec < 30.0))) return true;
  if (stepM > 1500.0 && (dtSec < 60.0 || impliedMs > maxMs * 0.75)) return true;
  return false;
}

double maxSpeedKmhForTransport(const std::string& transport) {
  if (transport == "foot") return 14.0;
  if (transport == "bicycle") return 60.0;
  if (transport == "ebike") return 68.0;
  return 160.0;
}

double minSpeedKmhForTransport(const std::string& transport) {
  if (transport == "foot") return 1.8;
  if (transport == "bicycle" || transport == "ebike") return 4.0;
  return 8.0;
}

double roadBucketPriorMult(const std::string& transport, int bucket) {
  if (bucket == 0) {
    if (transport == "foot") return 1.03;
    if (transport == "bicycle") return 1.08;
    if (transport == "ebike") return 1.06;
    return 1.12;
  }
  if (bucket == 2) {
    if (transport == "foot") return 0.88;
    if (transport == "bicycle") return 0.76;
    if (transport == "ebike") return 0.80;
    return 0.65;
  }
  return 1.0;
}

}  // namespace

RiderPaceProfile RiderPaceProfile::makeDefault(const std::string& transport, double cruiseKmh) {
  RiderPaceProfile p;
  p.transport = transport.empty() ? "car" : transport;
  const double nom = (cruiseKmh >= 2.0) ? cruiseKmh : (transportSpeedMs(p.transport) * 3.6);
  p.nominalFlatKmh = nom;
  p.observedFlatKmh = nom;
  p.overallMovingKmh = nom;
  if (p.transport == "foot") {
    p.climbSlowdownPerPct = 0.080;
    p.downhillBoostPerPct = 0.020;
  } else if (p.transport == "bicycle") {
    p.climbSlowdownPerPct = 0.110;
    p.downhillBoostPerPct = 0.065;
  } else if (p.transport == "ebike") {
    p.climbSlowdownPerPct = 0.065;
    p.downhillBoostPerPct = 0.045;
  } else {
    p.climbSlowdownPerPct = 0.015;
    p.downhillBoostPerPct = 0.005;
  }
  p.observedFastRoadKmh = nom * roadBucketPriorMult(p.transport, 0);
  p.observedRoughRoadKmh = nom * roadBucketPriorMult(p.transport, 2);
  p.observedUphillKmh = nom / (1.0 + p.climbSlowdownPerPct * 5.0);
  p.observedDownhillKmh = nom * (1.0 + p.downhillBoostPerPct * 4.0);
  return p;
}

void RiderPaceProfile::observe(double stepM, double dtSec, double grade, int roadBucket) {
  if (!std::isfinite(stepM) || !std::isfinite(dtSec) || stepM < 2.0 || dtSec < 0.25) return;
  const double maxKmh = maxSpeedKmhForTransport(transport);
  const double minKmh = minSpeedKmhForTransport(transport);
  const double rawKmh = (stepM / dtSec) * 3.6;
  if (!std::isfinite(rawKmh) || rawKmh < 1.2 || rawKmh > maxKmh * 1.35) return;
  const double instKmh = std::clamp(rawKmh, minKmh, maxKmh);

  const double wAll = std::clamp(stepM / (totalSamplesM + 180.0), 0.02, 0.24);
  overallMovingKmh = overallMovingKmh * (1.0 - wAll) + instKmh * wAll;
  totalSamplesM += stepM;

  const double gPct = std::clamp(grade * 100.0, -15.0, 20.0);
  double estSlopeFactor = 1.0;
  if (gPct > 0.3) {
    estSlopeFactor = 1.0 / (1.0 + climbSlowdownPerPct * gPct);
  } else if (gPct < -0.3) {
    const double cap = (roadBucket == 2) ? 1.22 : (transport == "foot" ? 1.12 : 1.42);
    estSlopeFactor = std::min(cap, 1.0 + downhillBoostPerPct * (-gPct));
  }
  const double flatEquivKmh = std::clamp(instKmh / std::max(0.32, estSlopeFactor), minKmh, maxKmh);

  if (gPct >= 2.0) {
    const double wu = std::clamp(stepM / (uphillSamplesM + 110.0), 0.04, 0.30);
    observedUphillKmh = observedUphillKmh * (1.0 - wu) + instKmh * wu;
    uphillSamplesM += stepM;
    const double refFlat = std::max(minKmh, observedFlatKmh);
    const double kObs = std::clamp(((refFlat / std::max(1.5, instKmh)) - 1.0) / gPct, 0.005, 0.28);
    climbSlowdownPerPct = climbSlowdownPerPct * (1.0 - wu * 0.65) + kObs * (wu * 0.65);
  } else if (gPct <= -2.0) {
    const double wd = std::clamp(stepM / (downhillSamplesM + 110.0), 0.04, 0.30);
    observedDownhillKmh = observedDownhillKmh * (1.0 - wd) + instKmh * wd;
    downhillSamplesM += stepM;
    const double refFlat = std::max(minKmh, observedFlatKmh);
    const double bObs = std::clamp(((instKmh / refFlat) - 1.0) / (-gPct), 0.0, 0.14);
    downhillBoostPerPct = downhillBoostPerPct * (1.0 - wd * 0.65) + bObs * (wd * 0.65);
  } else {
    const double wf = std::clamp(stepM / (flatSamplesM + 160.0), 0.03, 0.28);
    observedFlatKmh = observedFlatKmh * (1.0 - wf) + instKmh * wf;
    flatSamplesM += stepM;
  }

  // Also gently update flat equivalent speed even on rolling terrain when no pure flat samples exist yet
  if (flatSamplesM < 120.0 && std::abs(gPct) >= 2.0) {
    const double wf = std::clamp(stepM / (totalSamplesM + 260.0), 0.02, 0.14);
    observedFlatKmh = observedFlatKmh * (1.0 - wf) + flatEquivKmh * wf;
  }

  if (roadBucket == 0) {
    const double wr = std::clamp(stepM / (fastSamplesM + 150.0), 0.03, 0.28);
    observedFastRoadKmh = observedFastRoadKmh * (1.0 - wr) + flatEquivKmh * wr;
    fastSamplesM += stepM;
  } else if (roadBucket == 2) {
    const double wr = std::clamp(stepM / (roughSamplesM + 150.0), 0.03, 0.28);
    observedRoughRoadKmh = observedRoughRoadKmh * (1.0 - wr) + flatEquivKmh * wr;
    roughSamplesM += stepM;
  }
}

double RiderPaceProfile::predictSpeedMs(double grade, int roadBucket) const {
  const double maxKmh = maxSpeedKmhForTransport(transport);
  const double minKmh = minSpeedKmhForTransport(transport);
  const double flatW = totalSamplesM / (totalSamplesM + 280.0);
  const double baseFlat = nominalFlatKmh * (1.0 - flatW) + observedFlatKmh * flatW;

  double baseRoad = baseFlat;
  if (roadBucket == 0) {
    const double wb = fastSamplesM / (fastSamplesM + 220.0);
    const double prior = baseFlat * roadBucketPriorMult(transport, 0);
    baseRoad = prior * (1.0 - wb) + observedFastRoadKmh * wb;
  } else if (roadBucket == 2) {
    const double wb = roughSamplesM / (roughSamplesM + 220.0);
    const double prior = baseFlat * roadBucketPriorMult(transport, 2);
    baseRoad = prior * (1.0 - wb) + observedRoughRoadKmh * wb;
  }

  const double gPct = std::clamp(grade * 100.0, -15.0, 20.0);
  double slopeFactor = 1.0;
  if (gPct > 0.3) {
    slopeFactor = 1.0 / (1.0 + climbSlowdownPerPct * gPct);
  } else if (gPct < -0.3) {
    const double cap = (roadBucket == 2) ? 1.22 : (transport == "foot" ? 1.12 : 1.42);
    slopeFactor = std::min(cap, 1.0 + downhillBoostPerPct * (-gPct));
  }
  return std::clamp(baseRoad * slopeFactor, minKmh, maxKmh) / 3.6;
}

double RiderPaceProfile::maxRealisticFlatKmh() const {
  const double w = totalSamplesM / (totalSamplesM + 350.0);
  const double base = nominalFlatKmh * (1.0 - w) + observedFlatKmh * w;
  return std::min(maxSpeedKmhForTransport(transport), std::max(base * 1.15, nominalFlatKmh * 1.10));
}

RealWorldNavigator::~RealWorldNavigator() {
  *alive_ = false;
  if (state_.active) plat::setKeepScreenOn(false);
  stopSensors();
}

bool RealWorldNavigator::start(
    const GpsTrackerConfig& config,
    const std::vector<double>& routeLine,
    const std::string& transport,
    const std::string& title,
    const std::string& planId,
    int dayIndex,
    LiveNavCallbacks callbacks) {
  stopSensors();
  simulating_ = false;
  simDistM_ = 0.0;
  simTickAccum_ = 0.0;
  simLatLonFromWorld_ = nullptr;
  cfg_ = config;
  cb_ = std::move(callbacks);
  worldLine_.clear();
  countedWorldLine_.clear();
  uncountedWorldLine_.clear();
  hasLatestImu_ = false;
  pollInFlight_ = false;
  pollAccumMs_ = 0;
  uiNotifyAccum_ = 0;
  lastFixMs_ = 0;
  lastRecalcTriggerMs_ = 0;
  lastSpokenDistBucket_ = -1;
  lastSpokenTurn_.clear();
  arrivedSpoken_ = false;
  lowSpeedSec_ = 0;
  lastReturnAlertSpokenMs_ = 0;
  lastRouteSeg_ = 0;
  lastRouteT_ = 0.0;
  lastSpokenPaceStatus_.clear();
  lastPaceAlertSpokenMs_ = 0.0;
  lastPaceAdjustTriggerMs_ = 0.0;
  hasAnchor_ = false;
  anchorLat_ = anchorLon_ = anchorTimeMs_ = lastAtAnchorMs_ = anchorAccM_ = 0.0;
  stationary_ = true;
  lastMovedMs_ = 0.0;
  hasPendingMove_ = false;
  hasLastTeleport_ = false;
  imuLinAccelEma_ = 0.0;
  imuGyroEma_ = 0.0;
  lastImuMs_ = -1e12;
  imuStillSamples_ = 0;
  heldSpeedMs_ = 0.0;
  heldSpeedAgeSec_ = 0.0;
  lowDopplerStreak_ = 0;
  lastAutoWakeMs_ = 0.0;

  state_ = LiveNavState{};
  state_.active = true;
  state_.recording = true;
  state_.countingUnique = cfg_.countForUnique;
  state_.hasHomeTarget = hasHomeTarget_;
  state_.timeBudgetSec = std::max(0.0, cfg_.tripTimeBudgetSec);
  state_.timeBudgetLeftSec = state_.timeBudgetSec;
  state_.planId = planId;
  state_.dayIndex = dayIndex;
  state_.transport = transport.empty() ? "car" : transport;
  pace_ = RiderPaceProfile::makeDefault(state_.transport, customCruiseKmh_);
  state_.paceProfile = pace_;

  rec_ = GpsTrackRecord{};
  rec_.id = makeTrackId();
  rec_.title = title.empty() ? ("GPS Track " + nowIsoUtc().substr(0, 16)) : title;
  rec_.startIso = nowIsoUtc();
  rec_.transport = state_.transport;
  rec_.planId = planId;
  rec_.dayIndex = dayIndex;
  rec_.countForUnique = cfg_.countForUnique;

  updateActiveRoute(routeLine, planId, dayIndex);
  if (cfg_.keepScreenOn) plat::setKeepScreenOn(true);
  startSensors();
  if (cb_.onUpdate) cb_.onUpdate(state_);
  return true;
}

bool RealWorldNavigator::startTestSimulation(
    const GpsTrackerConfig& config,
    const std::vector<double>& routeLine,
    const std::string& transport,
    const std::string& title,
    LiveNavCallbacks callbacks,
    std::function<std::pair<double, double>(double x, double z)> latLonFromWorld,
    double speedKmh) {
  if (routeLine.size() < 4 || !latLonFromWorld) return false;
  stopSensors();
  cfg_ = config;
  cfg_.countForUnique = false;
  cb_ = std::move(callbacks);
  simLatLonFromWorld_ = std::move(latLonFromWorld);
  worldLine_.clear();
  countedWorldLine_.clear();
  uncountedWorldLine_.clear();
  hasLatestImu_ = false;
  pollInFlight_ = false;
  pollAccumMs_ = 0;
  uiNotifyAccum_ = 0;
  lastFixMs_ = 0;
  lastRecalcTriggerMs_ = 0;
  lastSpokenDistBucket_ = -1;
  lastSpokenTurn_.clear();
  arrivedSpoken_ = false;
  lowSpeedSec_ = 0;
  lastReturnAlertSpokenMs_ = 0;
  lastRouteSeg_ = 0;
  lastRouteT_ = 0.0;
  lastSpokenPaceStatus_.clear();
  lastPaceAlertSpokenMs_ = 0.0;
  lastPaceAdjustTriggerMs_ = 0.0;
  hasAnchor_ = false;
  anchorLat_ = anchorLon_ = anchorTimeMs_ = lastAtAnchorMs_ = anchorAccM_ = 0.0;
  stationary_ = true;
  lastMovedMs_ = 0.0;
  hasPendingMove_ = false;
  hasLastTeleport_ = false;
  imuLinAccelEma_ = 0.0;
  imuGyroEma_ = 0.0;
  lastImuMs_ = -1e12;
  imuStillSamples_ = 0;
  heldSpeedMs_ = 0.0;
  heldSpeedAgeSec_ = 0.0;
  lowDopplerStreak_ = 0;
  lastAutoWakeMs_ = 0.0;

  state_ = LiveNavState{};
  state_.active = true;
  state_.recording = true;
  state_.simulating = true;
  state_.countingUnique = false;
  state_.hasHomeTarget = hasHomeTarget_;
  state_.timeBudgetSec = std::max(0.0, cfg_.tripTimeBudgetSec);
  state_.timeBudgetLeftSec = state_.timeBudgetSec;
  state_.transport = transport.empty() ? "car" : transport;
  pace_ = RiderPaceProfile::makeDefault(state_.transport, customCruiseKmh_);
  state_.paceProfile = pace_;

  rec_ = GpsTrackRecord{};
  rec_.id = makeTrackId();
  rec_.title = title.empty() ? "Test Route" : title;
  rec_.startIso = nowIsoUtc();
  rec_.transport = state_.transport;
  rec_.countForUnique = false;

  updateActiveRoute(routeLine, "", -1);
  simulating_ = true;
  simDistM_ = 0.0;
  simSpeedMs_ = (speedKmh > 1.0) ? (speedKmh / 3.6) : defaultSimSpeedMs(state_.transport);
  simTickAccum_ = 0.0;
  simClockMs_ = plat::dateMs();
  if (simClockMs_ <= 0.0) simClockMs_ = 1766500000000.0;

  // 3.0.9: Keep real device accelerometer & 3D attitude live during simulated test routes as well.
  startImuSensor();
  emitSimulatedFix(0.0, simSpeedMs_, simClockMs_);
  return true;
}

void RealWorldNavigator::emitSimulatedFix(double distM, double speedMs, double clockMs) {
  const size_t n = routeLine_.size() / 2;
  if (n < 2 || routeCumDist_.size() != n || !simLatLonFromWorld_) return;
  const double total = routeCumDist_.back();
  const double d = std::clamp(distM, 0.0, total);
  size_t seg = 0;
  while (seg + 1 < n - 1 && routeCumDist_[seg + 1] < d) ++seg;
  const double segStart = routeCumDist_[seg];
  const double segLen = std::max(1e-6, routeCumDist_[seg + 1] - segStart);
  const double t = std::clamp((d - segStart) / segLen, 0.0, 1.0);
  const double x0 = routeLine_[seg * 2], z0 = routeLine_[seg * 2 + 1];
  const double x1 = routeLine_[(seg + 1) * 2], z1 = routeLine_[(seg + 1) * 2 + 1];
  const double wx = x0 + (x1 - x0) * t;
  const double wz = z0 + (z1 - z0) * t;
  const double dx = x1 - x0, dz = z1 - z0;
  double headingDeg = state_.headingDeg;
  if (dx * dx + dz * dz > 1e-4) {
    headingDeg = std::fmod(std::atan2(dx, -dz) * (180.0 / kPi) + 360.0, 360.0);
  }
  const auto [lat, lon] = simLatLonFromWorld_(wx, wz);
  plat::GeoPosition pos;
  pos.coords.latitude = lat;
  pos.coords.longitude = lon;
  pos.coords.accuracy = 4.0;
  pos.coords.speed = std::max(0.0, speedMs);
  pos.coords.hasSpeed = true;
  pos.coords.heading = headingDeg;
  pos.coords.hasHeading = true;
  pos.coords.timestampMs = clockMs;
  onGeoFix(pos);
}

void RealWorldNavigator::stepSimulation(double cdt) {
  if (!simulating_ || routeCumDist_.size() < 2) return;
  const double total = routeCumDist_.back();
  const bool nearTurn = (state_.nextTurnKind != "none" && state_.nextTurnKind != "straight" &&
                         state_.nextTurnDistM > 1.0 && state_.nextTurnDistM < 45.0);
  const double effSpeed = (simDistM_ >= total) ? 0.0 : (nearTurn ? simSpeedMs_ * 0.62 : simSpeedMs_);
  simDistM_ = std::min(total, simDistM_ + effSpeed * cdt);
  simTickAccum_ += cdt;
  if (simTickAccum_ >= 0.20) {
    const double stepSec = simTickAccum_;
    simTickAccum_ = 0.0;
    simClockMs_ += stepSec * 1000.0;
    emitSimulatedFix(simDistM_, effSpeed, simClockMs_);
  }
}

std::optional<GpsTrackRecord> RealWorldNavigator::stop(bool save) {
  if (!state_.active) return std::nullopt;
  const bool wasSimulating = simulating_;
  simulating_ = false;
  simLatLonFromWorld_ = nullptr;
  stopSensors();
  plat::setKeepScreenOn(false);
  state_.active = false;
  state_.recording = false;
  state_.simulating = false;
  state_.autoPaused = false;
  state_.returnHomeAlert = false;

  rec_.endIso = nowIsoUtc();
  rec_.durationSec = (cfg_.autoPause && state_.movingSec > 1.0) ? state_.movingSec : state_.elapsedSec;
  rec_.distanceM = state_.distanceDoneM;
  rec_.avgSpeedMs = (rec_.durationSec > 1.0) ? (rec_.distanceM / rec_.durationSec) : 0.0;
  bool anyCounted = false;
  for (const GpxTrackPoint& pt : rec_.points) {
    if (pt.counted && !pt.teleport) {
      anyCounted = true;
      break;
    }
  }
  rec_.countForUnique = !wasSimulating && anyCounted;

  std::optional<GpsTrackRecord> result;
  if (!rec_.points.empty() || !rec_.imuLog.empty()) {
    lastFinished_ = rec_;
    result = rec_;
    if (save && !wasSimulating) saveGpsTrack(rec_);
  }
  if (cb_.onUpdate) cb_.onUpdate(state_);
  return result;
}

void RealWorldNavigator::applyConfig(const GpsTrackerConfig& config) {
  const bool needRestart =
      state_.active &&
      (cfg_.pollIntervalMs != config.pollIntervalMs ||
       std::abs(cfg_.minDistanceM - config.minDistanceM) > 1e-3 ||
       cfg_.highAccuracy != config.highAccuracy ||
       cfg_.logImu != config.logImu ||
       cfg_.imuRateHz != config.imuRateHz);
  const bool prevCount = cfg_.countForUnique;
  const bool prevWake = cfg_.keepScreenOn;
  cfg_ = config;
  state_.timeBudgetSec = std::max(0.0, cfg_.tripTimeBudgetSec);
  if (state_.active && prevCount != cfg_.countForUnique) {
    setCountingUnique(cfg_.countForUnique);
  }
  if (state_.active && prevWake != cfg_.keepScreenOn) {
    plat::setKeepScreenOn(cfg_.keepScreenOn);
  }
  if (state_.active) {
    updatePaceMonitor();
    updateTimeBudgetAlert();
  }
  if (needRestart && !simulating_) {
    stopSensors();
    startSensors();
  }
}

int RealWorldNavigator::uncountLastSeconds(double seconds) {
  if (seconds <= 0.0 || rec_.points.empty()) return 0;
  const double latestMs = rec_.points.back().timeMs > 0.0 ? rec_.points.back().timeMs : plat::dateMs();
  const double cutoffMs = latestMs - seconds * 1000.0;
  int uncounted = 0;
  for (ptrdiff_t i = static_cast<ptrdiff_t>(rec_.points.size()) - 1; i >= 0; --i) {
    GpxTrackPoint& pt = rec_.points[static_cast<size_t>(i)];
    const double t = pt.timeMs > 0.0 ? pt.timeMs : latestMs;
    if (t < cutoffMs) break;
    if (pt.counted) {
      pt.counted = false;
      ++uncounted;
    }
  }
  if (uncounted > 0) {
    rebuildSplitWorldLines();
    if (cb_.onUpdate) cb_.onUpdate(state_);
  }
  return uncounted;
}

void RealWorldNavigator::rebuildSplitWorldLines() {
  countedWorldLine_.clear();
  uncountedWorldLine_.clear();
  if (!cb_.worldFromLatLon) return;
  const double qnan = std::numeric_limits<double>::quiet_NaN();
  bool prevCountedValid = false;
  bool prevUncountedValid = false;
  for (const GpxTrackPoint& pt : rec_.points) {
    const auto [wx, wz] = cb_.worldFromLatLon(pt.lat, pt.lon);
    if (pt.teleport) {
      if (prevCountedValid) {
        countedWorldLine_.push_back(qnan);
        countedWorldLine_.push_back(qnan);
        prevCountedValid = false;
      }
      if (prevUncountedValid) {
        uncountedWorldLine_.push_back(qnan);
        uncountedWorldLine_.push_back(qnan);
        prevUncountedValid = false;
      }
    }
    if (pt.counted && !pt.teleport) {
      if (prevUncountedValid) {
        uncountedWorldLine_.push_back(qnan);
        uncountedWorldLine_.push_back(qnan);
        prevUncountedValid = false;
      }
      if (countedWorldLine_.size() < 2 || !std::isfinite(countedWorldLine_.back()) ||
          std::hypot(wx - countedWorldLine_[countedWorldLine_.size() - 2], wz - countedWorldLine_.back()) >= 0.5) {
        countedWorldLine_.push_back(wx);
        countedWorldLine_.push_back(wz);
      }
      prevCountedValid = true;
    } else {
      if (prevCountedValid) {
        countedWorldLine_.push_back(qnan);
        countedWorldLine_.push_back(qnan);
        prevCountedValid = false;
      }
      if (uncountedWorldLine_.size() < 2 || !std::isfinite(uncountedWorldLine_.back()) ||
          std::hypot(wx - uncountedWorldLine_[uncountedWorldLine_.size() - 2], wz - uncountedWorldLine_.back()) >= 0.5) {
        uncountedWorldLine_.push_back(wx);
        uncountedWorldLine_.push_back(wz);
      }
      prevUncountedValid = true;
    }
  }
}

void RealWorldNavigator::setHomeTarget(bool hasHome, double homeX, double homeZ, double cruiseSpeedKmh) {
  hasHomeTarget_ = hasHome;
  homeX_ = homeX;
  homeZ_ = homeZ;
  if (cruiseSpeedKmh >= 2.0) {
    customCruiseKmh_ = cruiseSpeedKmh;
    if (pace_.totalSamplesM < 1.0) {
      pace_ = RiderPaceProfile::makeDefault(state_.transport.empty() ? "ebike" : state_.transport, customCruiseKmh_);
      state_.paceProfile = pace_;
    } else {
      pace_.nominalFlatKmh = cruiseSpeedKmh;
    }
  }
  state_.hasHomeTarget = hasHome;
  if (state_.active) {
    updatePaceMonitor();
    updateTimeBudgetAlert();
  }
}

void RealWorldNavigator::setTripTimeBudget(double budgetSec, double bufferSec) {
  cfg_.tripTimeBudgetSec = std::max(0.0, budgetSec);
  cfg_.returnBufferSec = std::clamp(bufferSec, 60.0, 3600.0);
  state_.timeBudgetSec = cfg_.tripTimeBudgetSec;
  if (state_.active) {
    updatePaceMonitor();
    updateTimeBudgetAlert();
  }
}

void RealWorldNavigator::setRouteProfile(std::vector<RouteSegmentProfile> profile, double plannedDurationSec) {
  routeProfile_ = std::move(profile);
  if (plannedDurationSec > 0.0) plannedRouteSec_ = plannedDurationSec;
  if (state_.active) updatePaceMonitor();
}

void RealWorldNavigator::setPlannedDuration(double plannedDurationSec) {
  plannedRouteSec_ = std::max(0.0, plannedDurationSec);
  if (state_.active) updatePaceMonitor();
}

void RealWorldNavigator::notePaceRouteAdjusted(double savedSec) {
  state_.paceAdjustCount++;
  lastPaceAdjustTriggerMs_ = plat::dateMs();
  lastSpokenPaceStatus_ = "on_track";
  lastPaceAlertSpokenMs_ = lastPaceAdjustTriggerMs_;
  if (cfg_.paceAlerts && cfg_.voiceGuidance && cb_.onSpeak && savedSec >= 30.0) {
    cb_.onSpeak("pace_adjusted", savedSec);
  }
  if (state_.active) {
    updatePaceMonitor();
    if (cb_.onUpdate) cb_.onUpdate(state_);
  }
}

void RealWorldNavigator::updatePaceMonitor() {
  const double targetSec = (cfg_.tripTimeBudgetSec > 60.0)
                               ? cfg_.tripTimeBudgetSec
                               : (plannedRouteSec_ > 60.0 ? plannedRouteSec_ : 0.0);
  const size_t n = routeLine_.size() / 2;
  if (!state_.active || targetSec <= 60.0 || n < 2 || routeCumDist_.size() != n || state_.routeTotalM < 100.0) {
    state_.paceActive = false;
    state_.paceStatus = "none";
    state_.paceTargetSec = 0.0;
    state_.paceDeltaSec = 0.0;
    state_.projectedTotalSec = 0.0;
    state_.remainClimbM = 0.0;
    state_.remainDescentM = 0.0;
    state_.requiredKmh = 0.0;
    state_.expectedPaceKmh = 0.0;
    state_.paceAdjustRecommended = false;
    state_.paceProfile = pace_;
    return;
  }

  const size_t segCount = n - 1;
  const bool hasProf = (routeProfile_.size() == segCount);
  const size_t startSeg = std::min(lastRouteSeg_, segCount - 1);
  const double startT = state_.hasFix ? std::clamp(lastRouteT_, 0.0, 1.0) : 0.0;

  double remainSec = 0.0;
  double remainDistM = 0.0;
  double remainClimb = 0.0;
  double remainDescent = 0.0;

  for (size_t i = startSeg; i < segCount; ++i) {
    const double fullLen = routeCumDist_[i + 1] - routeCumDist_[i];
    const double segLen = (i == startSeg) ? fullLen * (1.0 - startT) : fullLen;
    if (segLen <= 0.1) continue;
    const double grade = hasProf ? routeProfile_[i].grade : 0.0;
    const int bucket = hasProf ? routeProfile_[i].roadBucket : 1;
    double vMs = pace_.predictSpeedMs(grade, bucket);
    if (hasProf && routeProfile_[i].nominalSpeedMs > 0.5 && pace_.totalSamplesM < 120.0) {
      const double wObs = pace_.totalSamplesM / 120.0;
      vMs = routeProfile_[i].nominalSpeedMs * (1.0 - wObs) + vMs * wObs;
    }
    remainDistM += segLen;
    remainSec += segLen / std::max(0.5, vMs);
    const double dh = grade * segLen;
    if (dh > 0.0) remainClimb += dh;
    else remainDescent += (-dh);
  }

  // Account for realistic intersection/stop cadence overhead (~5% for bikes/vehicles, 2% on foot)
  const double cadenceMult = (state_.transport == "foot") ? 1.02 : 1.05;
  remainSec *= cadenceMult;

  // If an explicit full-outing budget is set and the active route does not end near Home, include return-home tail
  if (cfg_.tripTimeBudgetSec > 60.0 && hasHomeTarget_ && routeLine_.size() >= 4) {
    const double endX = routeLine_[routeLine_.size() - 2];
    const double endZ = routeLine_.back();
    const double endToHomeM = std::hypot(endX - homeX_, endZ - homeZ_);
    if (endToHomeM > 250.0) {
      const double tailRoadM = endToHomeM * 1.25;
      remainSec += (tailRoadM / std::max(0.5, pace_.predictSpeedMs(0.0, 1))) * cadenceMult;
    }
  }

  state_.paceActive = true;
  state_.paceTargetSec = targetSec;
  state_.remainClimbM = remainClimb;
  state_.remainDescentM = remainDescent;
  if (remainSec > 0.5) state_.etaSec = remainSec;
  state_.projectedTotalSec = state_.elapsedSec + remainSec;
  state_.paceDeltaSec = targetSec - state_.projectedTotalSec;

  const double budgetLeftSec = std::max(1.0, targetSec - state_.elapsedSec);
  state_.requiredKmh = (remainDistM * 0.001) / (budgetLeftSec / 3600.0);
  state_.expectedPaceKmh = (remainSec > 1.0) ? ((remainDistM * 0.001) / (remainSec / 3600.0)) : pace_.observedFlatKmh;
  state_.observedAvgKmh = (state_.movingSec > 5.0 && state_.distanceDoneM > 10.0)
                              ? ((state_.distanceDoneM * 0.001) / (state_.movingSec / 3600.0))
                              : pace_.overallMovingKmh;
  state_.paceProfile = pace_;

  const double behindThreshSec = std::clamp(cfg_.paceBehindThresholdMin, 2.0, 20.0) * 60.0;
  const double behindSec = -state_.paceDeltaSec;
  const bool cannotCatchUp =
      (behindSec >= behindThreshSec) &&
      (state_.requiredKmh > std::max(state_.expectedPaceKmh * 1.15, pace_.maxRealisticFlatKmh()) ||
       behindSec >= std::max(behindThreshSec * 1.5, 420.0) ||
       state_.projectedTotalSec > targetSec * 1.08);

  if (cannotCatchUp) {
    state_.paceStatus = "unreachable";
    state_.paceAdjustRecommended = true;
  } else if (behindSec >= behindThreshSec) {
    state_.paceStatus = "behind";
    state_.paceAdjustRecommended = false;
  } else if (state_.paceDeltaSec >= behindThreshSec) {
    state_.paceStatus = "ahead";
    state_.paceAdjustRecommended = false;
  } else {
    state_.paceStatus = "on_track";
    state_.paceAdjustRecommended = false;
  }

  const bool enoughProgress = (state_.distanceDoneM >= 200.0 || state_.elapsedSec >= 60.0);
  const double nowMs = plat::dateMs();
  if (cfg_.paceAlerts && cfg_.voiceGuidance && cb_.onSpeak && state_.hasFix && enoughProgress &&
      state_.paceStatus != "on_track" && state_.paceStatus != "none") {
    const bool escalated = (state_.paceStatus == "unreachable" && lastSpokenPaceStatus_ != "unreachable");
    const bool statusChanged = (state_.paceStatus != lastSpokenPaceStatus_);
    const double cooldownMs = escalated ? 0.0 : (statusChanged ? 45000.0 : 240000.0);
    if (lastPaceAlertSpokenMs_ <= 0.0 || (nowMs - lastPaceAlertSpokenMs_) >= cooldownMs) {
      lastPaceAlertSpokenMs_ = nowMs;
      lastSpokenPaceStatus_ = state_.paceStatus;
      if (state_.paceStatus == "unreachable") cb_.onSpeak("pace_unreachable", std::abs(state_.paceDeltaSec));
      else if (state_.paceStatus == "behind") cb_.onSpeak("pace_behind", std::abs(state_.paceDeltaSec));
      else if (state_.paceStatus == "ahead") cb_.onSpeak("pace_ahead", std::abs(state_.paceDeltaSec));
    }
  } else if (state_.paceStatus == "on_track") {
    lastSpokenPaceStatus_ = "on_track";
  }

  // Trigger smart terrain-aware route adaptation when catching up is no longer realistic
  if (cfg_.autoPaceAdjust && cb_.onPaceAutoAdjust && state_.paceStatus == "unreachable" &&
      state_.hasFix && remainDistM > 400.0 && (state_.distanceDoneM >= 250.0 || state_.elapsedSec >= 90.0)) {
    if (lastPaceAdjustTriggerMs_ <= 0.0 || (nowMs - lastPaceAdjustTriggerMs_) >= 180000.0) {
      lastPaceAdjustTriggerMs_ = nowMs;
      cb_.onPaceAutoAdjust(state_);
    }
  }
}

void RealWorldNavigator::updateTimeBudgetAlert() {
  state_.hasHomeTarget = hasHomeTarget_;
  state_.timeBudgetSec = std::max(0.0, cfg_.tripTimeBudgetSec);
  if (state_.timeBudgetSec > 0.0) {
    state_.timeBudgetLeftSec = state_.timeBudgetSec - state_.elapsedSec;
  } else {
    state_.timeBudgetLeftSec = 0.0;
  }
  if (hasHomeTarget_ && state_.hasFix) {
    // Real road network detour factor (~1.28x straight-line) using calibrated rider pace
    const double straightM = std::hypot(state_.x - homeX_, state_.z - homeZ_);
    state_.homeDistEstM = straightM * 1.28;
    const double nomSpeed = (pace_.totalSamplesM >= 250.0)
                                ? pace_.predictSpeedMs(0.0, 1)
                                : ((customCruiseKmh_ >= 2.0) ? (customCruiseKmh_ / 3.6) : transportSpeedMs(state_.transport));
    const double effReturnSpeed = std::max(1.0, nomSpeed * 0.90);
    state_.etaHomeSec = state_.homeDistEstM / effReturnSpeed;
  } else {
    state_.homeDistEstM = 0.0;
    state_.etaHomeSec = 0.0;
  }
  const bool shouldAlert =
      state_.active && state_.hasFix && hasHomeTarget_ && state_.timeBudgetSec > 60.0 &&
      state_.homeDistEstM > 120.0 &&
      (state_.timeBudgetLeftSec - state_.etaHomeSec) <= std::max(60.0, cfg_.returnBufferSec);
  state_.returnHomeAlert = shouldAlert;
  if (shouldAlert && cfg_.voiceGuidance && cb_.onSpeak) {
    const double nowMs = plat::dateMs();
    if (lastReturnAlertSpokenMs_ <= 0.0 || (nowMs - lastReturnAlertSpokenMs_) >= 180000.0) {
      lastReturnAlertSpokenMs_ = nowMs;
      cb_.onSpeak("return_home", state_.etaHomeSec);
    }
  }
}

void RealWorldNavigator::setCountingUnique(bool count) {
  cfg_.countForUnique = count;
  if (!state_.active) {
    state_.countingUnique = count;
    return;
  }
  if (state_.countingUnique != count) {
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    if (!countedWorldLine_.empty() && std::isfinite(countedWorldLine_.back())) {
      countedWorldLine_.push_back(qnan);
      countedWorldLine_.push_back(qnan);
    }
    if (!uncountedWorldLine_.empty() && std::isfinite(uncountedWorldLine_.back())) {
      uncountedWorldLine_.push_back(qnan);
      uncountedWorldLine_.push_back(qnan);
    }
    state_.countingUnique = count;
    if (count) rec_.countForUnique = true;
    if (cb_.onUpdate) cb_.onUpdate(state_);
  }
}

void RealWorldNavigator::retrySensors() {
  if (!state_.active) return;
  state_.errorCode = 0;
  stopSensors();
  startSensors();
  if (cb_.onUpdate) cb_.onUpdate(state_);
}

void RealWorldNavigator::updateActiveRoute(const std::vector<double>& routeLine, const std::string& planId, int dayIndex) {
  routeLine_ = routeLine;
  if (!planId.empty()) {
    state_.planId = planId;
    rec_.planId = planId;
  }
  if (dayIndex >= 0) {
    state_.dayIndex = dayIndex;
    rec_.dayIndex = dayIndex;
  }
  routeCumDist_.clear();
  double total = 0;
  const size_t n = routeLine_.size() / 2;
  if (n > 0) {
    routeCumDist_.reserve(n);
    routeCumDist_.push_back(0.0);
    for (size_t i = 1; i < n; ++i) {
      total += std::hypot(routeLine_[i * 2] - routeLine_[(i - 1) * 2],
                          routeLine_[i * 2 + 1] - routeLine_[(i - 1) * 2 + 1]);
      routeCumDist_.push_back(total);
    }
  }
  state_.routeTotalM = total;
  routeProfile_.clear();
  lastRouteSeg_ = 0;
  lastRouteT_ = 0.0;
  lastSpokenDistBucket_ = -1;
  lastSpokenTurn_.clear();
  arrivedSpoken_ = false;
  if (state_.hasFix) updateGuidance();
  updatePaceMonitor();
}

void RealWorldNavigator::setTransport(const std::string& transport, double customCruiseKmh) {
  const std::string next = transport.empty() ? std::string("car") : transport;
  state_.transport = next;
  rec_.transport = next;
  customCruiseKmh_ = (customCruiseKmh >= 2.0) ? customCruiseKmh : 0.0;
  pace_ = RiderPaceProfile::makeDefault(next, customCruiseKmh_);
  state_.paceProfile = pace_;
  if (simulating_) {
    simSpeedMs_ = (customCruiseKmh >= 2.0) ? (customCruiseKmh / 3.6) : defaultSimSpeedMs(next);
  }
  if (state_.active) {
    if (state_.hasFix) updateGuidance();
    updatePaceMonitor();
    updateTimeBudgetAlert();
    if (cb_.onUpdate) cb_.onUpdate(state_);
  }
}

void RealWorldNavigator::startSensors() {
  const plat::Geolocation* geo = plat::geolocation();
  std::shared_ptr<bool> alive = alive_;
  if (geo) {
    plat::GeoOptions opt;
    opt.enableHighAccuracy = cfg_.highAccuracy;
    opt.timeout = std::max(4000.0, static_cast<double>(std::max(1000, cfg_.pollIntervalMs * 4)));
    opt.maximumAge = (cfg_.pollIntervalMs <= 1000) ? 0.0 : static_cast<double>(cfg_.pollIntervalMs / 2);
    opt.minTimeMs = std::max(0, cfg_.pollIntervalMs);
    opt.minDistanceM = std::max(0.0, cfg_.minDistanceM);

    if (geo->watchPosition) {
      geoWatchId_ = geo->watchPosition(
          [this, alive](const plat::GeoPosition& p) {
            if (*alive) onGeoFix(p);
          },
          [this, alive](const plat::GeoError& e) {
            if (*alive) onGeoError(e);
          },
          opt);
    }
    if (geoWatchId_ <= 0 && geo->getCurrentPosition) {
      // Immediate first fix + continuous polling in step()
      requestPollOnce();
    }
  } else {
    state_.errorCode = 2;
  }

  // 3.0.9: Enable 3D spatial attitude + accelerometer/gyroscope telemetry whenever hardware IMU exists
  // (always live unless explicitly in ultra-low battery mode without logImu).
  startImuSensor();
}

void RealWorldNavigator::startImuSensor() {
  if (imuHandle_ > 0) return;
  const bool wantImu = cfg_.logImu || cfg_.pollIntervalMs <= 1000;
  if (wantImu && plat::hasImu()) {
    std::shared_ptr<bool> alive = alive_;
    const int rate = std::clamp(cfg_.imuRateHz, 1, 100);
    imuHandle_ = plat::startImu(rate, [this, alive](const plat::ImuSample& s) {
      if (*alive) onImuSample(s);
    });
  }
}

void RealWorldNavigator::stopSensors() {
  if (geoWatchId_ > 0) {
    if (const plat::Geolocation* geo = plat::geolocation(); geo && geo->clearWatch) {
      geo->clearWatch(geoWatchId_);
    }
    geoWatchId_ = 0;
  }
  if (imuHandle_ > 0) {
    plat::stopImu(imuHandle_);
    imuHandle_ = 0;
  }
  pollInFlight_ = false;
}

void RealWorldNavigator::requestPollOnce() {
  if (pollInFlight_) return;
  const plat::Geolocation* geo = plat::geolocation();
  if (!geo || !geo->getCurrentPosition) return;
  pollInFlight_ = true;
  plat::GeoOptions opt;
  opt.enableHighAccuracy = cfg_.highAccuracy;
  opt.timeout = 8000.0;
  opt.maximumAge = (cfg_.pollIntervalMs <= 500) ? 0.0 : static_cast<double>(cfg_.pollIntervalMs / 2);
  opt.minTimeMs = std::max(0, cfg_.pollIntervalMs);
  opt.minDistanceM = std::max(0.0, cfg_.minDistanceM);
  std::shared_ptr<bool> alive = alive_;
  geo->getCurrentPosition(
      [this, alive](const plat::GeoPosition& p) {
        if (!*alive) return;
        pollInFlight_ = false;
        onGeoFix(p);
      },
      [this, alive](const plat::GeoError& e) {
        if (!*alive) return;
        pollInFlight_ = false;
        onGeoError(e);
      },
      opt);
}

void RealWorldNavigator::step(double dt) {
  if (!state_.active) return;
  const double cdt = std::clamp(dt, 0.0, 1.0);
  state_.elapsedSec += cdt;
  if (cfg_.autoPause && state_.hasFix) {
    if (state_.speedKmh < std::max(0.5, cfg_.autoPauseSpeedKmh)) {
      lowSpeedSec_ += cdt;
      if (lowSpeedSec_ >= 4.0) state_.autoPaused = true;
    } else {
      lowSpeedSec_ = 0.0;
      state_.autoPaused = false;
    }
  } else {
    state_.autoPaused = false;
  }
  if (!state_.autoPaused) state_.movingSec += cdt;
  updateTimeBudgetAlert();

  if (simulating_) {
    stepSimulation(cdt);
    state_.fixAgeSec = 0.0;
    state_.fixStale = false;
  } else {
    // 3.1.3: Hold smoothed moving speed across inter-fix intervals (0..3.5 s steady, 3.5..6.0 s smooth decay)
    // so speedometer never flickers to 0 km/h while moving continuously.
    if (heldSpeedMs_ > 0.01) {
      heldSpeedAgeSec_ += cdt;
      double effSpd = heldSpeedMs_;
      if (stationary_ || heldSpeedAgeSec_ >= 6.0) {
        effSpd = 0.0;
        heldSpeedMs_ = 0.0;
      } else if (heldSpeedAgeSec_ > 3.5) {
        effSpd = heldSpeedMs_ * (1.0 - (heldSpeedAgeSec_ - 3.5) / 2.5);
      }
      state_.speedMs = effSpd;
      state_.speedKmh = effSpd * 3.6;
    }
    // 3.1.3: Live GPS freshness timer + automatic stale-fix wake (e.g. after unlocking the phone screen).
    // Combine monotonic frame-time accumulation (`cdt`) with wall-clock age so both steady render ticks
    // and sudden OS sleep/screen-lock jumps track GPS freshness accurately without clock-skew drift.
    if (state_.hasFix && state_.lastFixEpochMs > 0.0) {
      const double wallNow = plat::dateMs();
      const double dtAge = state_.fixAgeSec + cdt;
      const double rawWallAge = (wallNow - state_.lastFixEpochMs) * 0.001;
      const double wallAge = (rawWallAge >= 0.0 && rawWallAge <= 43200.0) ? rawWallAge : 0.0;
      state_.fixAgeSec = std::max(dtAge, wallAge);
      state_.fixStale = (state_.fixAgeSec >= 15.0);
      if (state_.fixAgeSec >= 12.0 && (wallNow - lastAutoWakeMs_) >= 10000.0) {
        lastAutoWakeMs_ = wallNow;
        if (state_.fixAgeSec >= 25.0 && geoWatchId_ > 0) {
          stopSensors();
          startSensors();
        } else {
          requestPollOnce();
        }
      }
    }
    if (geoWatchId_ <= 0) {
      // Fallback polling when watchPosition is unavailable
      pollAccumMs_ += cdt * 1000.0;
      const double cadence = std::max(80.0, static_cast<double>(cfg_.pollIntervalMs));
      if (pollAccumMs_ >= cadence) {
        pollAccumMs_ = 0;
        requestPollOnce();
      }
    }
  }

  uiNotifyAccum_ += cdt;
  if (uiNotifyAccum_ >= 0.15) {
    uiNotifyAccum_ = 0;
    updatePaceMonitor();
    if (cb_.onUpdate) cb_.onUpdate(state_);
  }
}

void RealWorldNavigator::onGeoError(const plat::GeoError& err) {
  state_.errorCode = err.code;
  if (cb_.onUpdate) cb_.onUpdate(state_);
}

void RealWorldNavigator::onGeoFix(const plat::GeoPosition& pos) {
  if (!state_.active) return;
  const plat::GeoCoords& c = pos.coords;
  if (!std::isfinite(c.latitude) || !std::isfinite(c.longitude)) return;

  // Accuracy gate (never reject the very first fix so the user sees where they are)
  if (state_.hasFix && cfg_.maxAccuracyM > 0 && c.accuracy > cfg_.maxAccuracyM) return;

  const double nowMs = (c.timestampMs > 0) ? c.timestampMs : plat::dateMs();
  const double maxPlausMs = maxPlausibleSpeedMs(state_.transport);
  double speedMs = c.hasSpeed ? std::clamp(c.speed, 0.0, maxPlausMs) : 0.0;
  double headingDeg = c.hasHeading ? c.heading : state_.headingDeg;
  bool hasHeading = c.hasHeading || state_.hasHeading;

  double stepM = 0.0;
  double stepDtSec = 0.0;
  double stepEleDeltaM = 0.0;
  bool hasStepEle = false;
  bool teleport = false;
  bool movedConfirmed = false;
  bool reanchoredAfterTeleport = false;
  double prevAnchorEle = state_.ele;
  bool prevHasEle = state_.hasEle;

  if (!hasAnchor_) {
    hasAnchor_ = true;
    anchorLat_ = c.latitude;
    anchorLon_ = c.longitude;
    anchorTimeMs_ = nowMs;
    lastAtAnchorMs_ = nowMs;
    anchorAccM_ = std::max(0.0, c.accuracy);
    stationary_ = !simulating_ && !(c.hasSpeed && c.speed >= 1.2);
    lastMovedMs_ = nowMs;
    hasPendingMove_ = false;
    hasLastTeleport_ = false;
    movedConfirmed = true;
  } else if (simulating_) {
    stepM = haversineM(anchorLat_, anchorLon_, c.latitude, c.longitude);
    stepDtSec = (nowMs > anchorTimeMs_) ? (nowMs - anchorTimeMs_) * 0.001 : 0.0;
    if (c.hasAltitude && prevHasEle && std::isfinite(c.altitude) && std::isfinite(prevAnchorEle)) {
      stepEleDeltaM = c.altitude - prevAnchorEle;
      hasStepEle = true;
    }
    if (!c.hasSpeed && stepDtSec > 0.05 && stepM < 250.0) {
      speedMs = std::min(stepM / stepDtSec, maxPlausMs);
    }
    if (!c.hasHeading && stepM >= 1.5) {
      headingDeg = bearingDeg(anchorLat_, anchorLon_, c.latitude, c.longitude);
      hasHeading = true;
    }
    if (stepDtSec > 0.05) state_.distanceDoneM += stepM;
    anchorLat_ = c.latitude;
    anchorLon_ = c.longitude;
    anchorTimeMs_ = nowMs;
    lastAtAnchorMs_ = nowMs;
    anchorAccM_ = std::max(0.0, c.accuracy);
    lastMovedMs_ = nowMs;
    stationary_ = false;
    movedConfirmed = true;
  } else {
    // 3.1.1: Measure every displacement against the last TRUSTED anchor (never a rejected teleport point)
    // so indoor desk drift, multipath bounces, and teleport-out + snap-back sequences add 0.0 m.
    const double distFromAnchor = haversineM(anchorLat_, anchorLon_, c.latitude, c.longitude);
    const double dtFromAnchor = (nowMs > anchorTimeMs_) ? (nowMs - anchorTimeMs_) * 0.001 : 0.0;
    const double dtSinceAtAnchor = (lastAtAnchorMs_ > 0.0 && nowMs > lastAtAnchorMs_)
                                       ? (nowMs - lastAtAnchorMs_) * 0.001
                                       : dtFromAnchor;
    const double accEff = std::max(3.0, std::max(std::max(0.0, c.accuracy), anchorAccM_));
    const bool imuStill = (imuStillSamples_ >= 3 && std::abs(nowMs - lastImuMs_) <= 5000.0 &&
                           imuLinAccelEma_ < 0.30 && imuGyroEma_ < 0.15);

    if (!stationary_ && ((c.hasSpeed && c.speed < 0.4) || (nowMs - lastMovedMs_ >= 4000.0)) &&
        distFromAnchor < std::max(8.0, 0.9 * accEff)) {
      stationary_ = true;
    }

    // Use dtSinceAtAnchor (elapsed since the last confirmed stationary/anchored fix) so a teleport spike
    // after minutes of sitting still on a desk is measured over its true 1-2 s jump duration!
    teleport = isGpsTeleport(distFromAnchor, dtSinceAtAnchor, c.accuracy, state_.transport);
    if (!teleport && stationary_ && (!c.hasSpeed || c.speed < 0.8)) {
      // Dead-stop spike: a stationary device with ~0 Doppler speed cannot instantly jump > 18 m at > 15 m/s
      if (distFromAnchor > 18.0 && (dtSinceAtAnchor <= 0.05 || (distFromAnchor / dtSinceAtAnchor) > std::min(maxPlausMs, 15.0))) {
        teleport = true;
      } else if (imuStill && distFromAnchor > 22.0 && dtSinceAtAnchor < 8.0) {
        teleport = true;
      }
    }

    if (teleport) {
      // Check if this fix confirms genuine relocation near the previous teleport (e.g. tunnel exit)
      // rather than a single-tick glitch that snaps back to the stationary anchor.
      bool relocationConfirmed = false;
      if (hasLastTeleport_) {
        const double fromTpM = haversineM(lastTpLat_, lastTpLon_, c.latitude, c.longitude);
        const double fromTpDt = (nowMs > lastTpTimeMs_) ? (nowMs - lastTpTimeMs_) * 0.001 : 0.0;
        const double subSpeed = (fromTpDt > 0.05) ? (fromTpM / fromTpDt) : 1e9;
        const bool dopplerMoving = c.hasSpeed && c.speed >= 1.0;
        const bool impliedMoving = !c.hasSpeed && !imuStill && subSpeed >= 0.8 && subSpeed <= std::min(maxPlausMs, 25.0);
        if (fromTpDt >= 0.5 && fromTpM >= 3.0 && !isGpsTeleport(fromTpM, fromTpDt, c.accuracy, state_.transport) &&
            (dopplerMoving || impliedMoving)) {
          relocationConfirmed = true;
          reanchoredAfterTeleport = true;
          teleport = false;
          stepM = fromTpM;
          stepDtSec = fromTpDt;
          if (!c.hasSpeed) speedMs = std::min(subSpeed, maxPlausMs);
          if (!c.hasHeading && fromTpM >= 1.5) {
            headingDeg = bearingDeg(lastTpLat_, lastTpLon_, c.latitude, c.longitude);
            hasHeading = true;
          }
          state_.distanceDoneM += stepM;
          anchorLat_ = c.latitude;
          anchorLon_ = c.longitude;
          anchorTimeMs_ = nowMs;
          lastAtAnchorMs_ = nowMs;
          anchorAccM_ = std::max(0.0, c.accuracy);
          lastMovedMs_ = nowMs;
          stationary_ = false;
          movedConfirmed = true;
          hasLastTeleport_ = false;
          hasPendingMove_ = false;
        }
      }
      if (!relocationConfirmed) {
        state_.teleportsIgnored++;
        hasLastTeleport_ = true;
        lastTpLat_ = c.latitude;
        lastTpLon_ = c.longitude;
        lastTpTimeMs_ = nowMs;
        lastTpAccM_ = std::max(0.0, c.accuracy);
        hasPendingMove_ = false;
        // 3.1.3: Never flash teleport speed, but preserve steady moving speed if already moving.
        speedMs = (!stationary_ && heldSpeedAgeSec_ < 3.5) ? heldSpeedMs_ : 0.0;
      }
    } else {
      hasLastTeleport_ = false;
      if (stationary_) {
        double deadbandM = std::max(14.0, 1.6 * accEff);
        if (c.hasSpeed && c.speed >= 1.2) {
          deadbandM = std::max(5.0, 0.75 * accEff);
        } else if (c.hasSpeed && c.speed < 0.6) {
          deadbandM = std::max(25.0, 2.5 * accEff);
        } else if (imuStill) {
          deadbandM = std::max(28.0, 2.5 * accEff);
        }

        if (distFromAnchor < deadbandM) {
          // Pure stationary GPS jitter within accuracy/deadband envelope: 0 m added, anchor stays locked.
          lastAtAnchorMs_ = nowMs;
          hasPendingMove_ = false;
          speedMs = (c.hasSpeed && c.speed < 0.6) ? c.speed : 0.0;
        } else if (c.hasSpeed && c.speed >= 1.2 && dtSinceAtAnchor > 0.05) {
          // Hardware Doppler confirms real departure from stationary state.
          stationary_ = false;
          hasPendingMove_ = false;
          movedConfirmed = true;
          stepM = distFromAnchor;
          stepDtSec = dtSinceAtAnchor;
        } else {
          // No Doppler confirmation: require a second consistent fix moving further in the same direction
          // before breaking stationary (eliminates slow indoor cloud drift & out-and-back bounces).
          const double curBearing = bearingDeg(anchorLat_, anchorLon_, c.latitude, c.longitude);
          if (!hasPendingMove_) {
            hasPendingMove_ = true;
            pendingLat_ = c.latitude;
            pendingLon_ = c.longitude;
            pendingTimeMs_ = nowMs;
            pendingAccM_ = accEff;
            pendingBearingDeg_ = curBearing;
            speedMs = 0.0;
          } else {
            const double prevDist = haversineM(anchorLat_, anchorLon_, pendingLat_, pendingLon_);
            const double fromPendM = haversineM(pendingLat_, pendingLon_, c.latitude, c.longitude);
            const double fromPendDt = (nowMs > pendingTimeMs_) ? (nowMs - pendingTimeMs_) * 0.001 : 0.0;
            const double pendToCurBearing = (fromPendM >= 1.0) ? bearingDeg(pendingLat_, pendingLon_, c.latitude, c.longitude) : curBearing;
            const double angDiff = std::abs(wrapDeg180(pendToCurBearing - pendingBearingDeg_));
            const bool progressAway = (distFromAnchor >= prevDist + 3.0) && (fromPendM >= 3.0) && (angDiff <= 75.0) &&
                                      (fromPendDt > 0.05) && ((fromPendM / fromPendDt) <= std::min(maxPlausMs, 22.0));
            if (progressAway && dtFromAnchor > 0.05) {
              stationary_ = false;
              hasPendingMove_ = false;
              movedConfirmed = true;
              stepM = distFromAnchor;
              stepDtSec = dtFromAnchor;
            } else {
              // Oscillating or drifting sideways around anchor: remain stationary, 0 m added.
              pendingLat_ = c.latitude;
              pendingLon_ = c.longitude;
              pendingTimeMs_ = nowMs;
              pendingAccM_ = accEff;
              pendingBearingDeg_ = curBearing;
              speedMs = 0.0;
            }
          }
        }
      } else {
        // Already moving: filter sub-noise micro-jitter and stopped traffic-light wander.
        const double moveThreshM = (c.hasSpeed && c.speed >= 0.8) ? 1.5 : std::max(2.5, std::min(12.0, accEff * 0.45));
        if (c.hasSpeed && c.speed < 0.35 && distFromAnchor < std::max(12.0, 1.5 * accEff)) {
          lastAtAnchorMs_ = nowMs;
          if (++lowDopplerStreak_ >= 2) {
            heldSpeedMs_ = 0.0;
            speedMs = c.speed;
          } else {
            speedMs = heldSpeedAgeSec_ < 3.5 ? heldSpeedMs_ : c.speed;
          }
        } else if (distFromAnchor >= moveThreshM && dtFromAnchor > 0.05) {
          lowDopplerStreak_ = 0;
          movedConfirmed = true;
          stepM = distFromAnchor;
          stepDtSec = dtFromAnchor;
        } else if (!c.hasSpeed) {
          // 3.1.3: Keep smoothed moving speed between moveThreshM commits instead of dropping to 0 km/h!
          speedMs = (heldSpeedAgeSec_ < 3.5) ? heldSpeedMs_ : 0.0;
        } else {
          lowDopplerStreak_ = 0;
        }
      }

      if (movedConfirmed) {
        if (c.hasAltitude && prevHasEle && std::isfinite(c.altitude) && std::isfinite(prevAnchorEle)) {
          stepEleDeltaM = c.altitude - prevAnchorEle;
          hasStepEle = true;
        }
        if (!c.hasSpeed && stepDtSec > 0.05 && stepM < 250.0) {
          speedMs = std::min(stepM / stepDtSec, maxPlausMs);
        }
        if (!c.hasHeading && stepM >= 1.5) {
          headingDeg = bearingDeg(anchorLat_, anchorLon_, c.latitude, c.longitude);
          hasHeading = true;
        }
        if (cfg_.minDistanceM > 0 && stepM < cfg_.minDistanceM &&
            (nowMs - lastFixMs_) < std::max(1000.0, static_cast<double>(cfg_.pollIntervalMs))) {
          state_.accuracyM = c.accuracy;
          state_.errorCode = 0;
          return;
        }
        if (stepDtSec > 0.05) {
          state_.distanceDoneM += stepM;
        }
        anchorLat_ = c.latitude;
        anchorLon_ = c.longitude;
        anchorTimeMs_ = nowMs;
        lastAtAnchorMs_ = nowMs;
        anchorAccM_ = std::max(0.0, c.accuracy);
        lastMovedMs_ = nowMs;
      }
    }
  }

  lastFixMs_ = nowMs;
  state_.hasFix = true;
  state_.errorCode = 0;
  state_.lastFixEpochMs = nowMs;
  {
    const double wallNow = plat::dateMs();
    const double rawAge = (wallNow - nowMs) * 0.001;
    state_.fixAgeSec = simulating_ ? 0.0 : ((rawAge >= 0.0 && rawAge <= 43200.0) ? rawAge : 0.0);
    state_.fixStale = !simulating_ && state_.fixAgeSec >= 15.0;
  }
  // 3.1.3: Smooth and persist real moving speed (EMA + hold) so speed never snaps to 0 between moving fixes.
  if (!simulating_) {
    if (stationary_) {
      heldSpeedMs_ = 0.0;
      heldSpeedAgeSec_ = 0.0;
      lowDopplerStreak_ = 0;
    } else if (!teleport && ((movedConfirmed && speedMs > 0.15) || (c.hasSpeed && c.speed >= 0.4))) {
      const double meas = std::clamp(speedMs, 0.0, maxPlausMs);
      heldSpeedMs_ = (heldSpeedMs_ > 0.15 && heldSpeedAgeSec_ < 4.0) ? (0.55 * heldSpeedMs_ + 0.45 * meas) : meas;
      heldSpeedAgeSec_ = 0.0;
      lowDopplerStreak_ = 0;
      speedMs = heldSpeedMs_;
    } else if (!teleport && heldSpeedMs_ > 0.15 && heldSpeedAgeSec_ < 3.5) {
      speedMs = heldSpeedMs_;
    }
  }
  // When suppressed as a stationary jitter or teleport spike, keep displayed live coordinates
  // anchored on the trusted position so the blue dot does not leap across the map.
  const double dispLat = (movedConfirmed || simulating_) ? c.latitude : anchorLat_;
  const double dispLon = (movedConfirmed || simulating_) ? c.longitude : anchorLon_;
  state_.lat = dispLat;
  state_.lon = dispLon;
  if (movedConfirmed || simulating_) {
    state_.ele = c.altitude;
    state_.hasEle = c.hasAltitude;
  }
  state_.accuracyM = c.accuracy;
  state_.speedMs = speedMs;
  state_.speedKmh = speedMs * 3.6;
  if (cfg_.autoPause) {
    if (!teleport && movedConfirmed && !stationary_ && state_.speedKmh >= std::max(0.5, cfg_.autoPauseSpeedKmh)) {
      lowSpeedSec_ = 0.0;
      state_.autoPaused = false;
    }
  } else {
    state_.autoPaused = false;
  }
  state_.headingDeg = headingDeg;
  state_.hasHeading = hasHeading;
  if (!teleport && movedConfirmed && speedMs > rec_.maxSpeedMs && speedMs <= maxPlausMs) rec_.maxSpeedMs = speedMs;

  if (cb_.worldFromLatLon) {
    const auto [wx, wz] = cb_.worldFromLatLon(dispLat, dispLon);
    state_.x = wx;
    state_.z = wz;
    const double qnan = std::numeric_limits<double>::quiet_NaN();
    // 3.1.3: Only insert a NaN break on genuine confirmed relocation (`reanchoredAfterTeleport`), NEVER on a
    // single rejected teleport spike (which previously tore phantom gaps into continuous driven paths!).
    if (reanchoredAfterTeleport) {
      if (worldLine_.size() >= 4 && std::isfinite(worldLine_.back())) {
        worldLine_.push_back(qnan);
        worldLine_.push_back(qnan);
      }
      if (countedWorldLine_.size() >= 4 && std::isfinite(countedWorldLine_.back())) {
        countedWorldLine_.push_back(qnan);
        countedWorldLine_.push_back(qnan);
      }
      if (uncountedWorldLine_.size() >= 4 && std::isfinite(uncountedWorldLine_.back())) {
        uncountedWorldLine_.push_back(qnan);
        uncountedWorldLine_.push_back(qnan);
      }
    }
    if (!teleport && movedConfirmed) {
      if (worldLine_.size() < 2 || !std::isfinite(worldLine_.back()) ||
          std::hypot(wx - worldLine_[worldLine_.size() - 2], wz - worldLine_.back()) >= 0.5) {
        worldLine_.push_back(wx);
        worldLine_.push_back(wz);
      }
      std::vector<double>& bucket = state_.countingUnique ? countedWorldLine_ : uncountedWorldLine_;
      const bool needAdd = bucket.size() < 2 || !std::isfinite(bucket.back()) ||
                           std::hypot(wx - bucket[bucket.size() - 2], wz - bucket.back()) >= 0.5;
      if (needAdd) {
        bucket.push_back(wx);
        bucket.push_back(wz);
      }
    }
  }

  // Append GPX track point (only when genuine movement occurred, initial fix arrived, or diagnostic teleport logged)
  if (movedConfirmed || teleport || rec_.points.empty()) {
    GpxTrackPoint pt;
    pt.counted = !teleport && movedConfirmed && state_.countingUnique;
    pt.teleport = teleport;
    pt.lat = c.latitude;
    pt.lon = c.longitude;
    pt.ele = c.altitude;
    pt.hasEle = c.hasAltitude;
    pt.timeMs = nowMs;
    pt.accuracy = c.accuracy;
    pt.speedMs = speedMs;
    pt.hasSpeed = true;
    pt.headingDeg = headingDeg;
    pt.hasHeading = hasHeading;
    if (hasLatestImu_) {
      pt.hasImu = true;
      pt.ax = latestImu_.ax;
      pt.ay = latestImu_.ay;
      pt.az = latestImu_.az;
      pt.lax = latestImu_.lax;
      pt.lay = latestImu_.lay;
      pt.laz = latestImu_.laz;
      pt.gx = latestImu_.gx;
      pt.gy = latestImu_.gy;
      pt.gz = latestImu_.gz;
      pt.pitchDeg = latestImu_.pitchDeg;
      pt.rollDeg = latestImu_.rollDeg;
      pt.yawDeg = latestImu_.yawDeg;
      pt.qx = latestImu_.qx;
      pt.qy = latestImu_.qy;
      pt.qz = latestImu_.qz;
      pt.qw = latestImu_.qw;
    }
    rec_.points.push_back(pt);
    state_.gpsPointsLogged = static_cast<int>(rec_.points.size());
  }

  updateGuidance();
  if (!teleport && movedConfirmed && stepM >= 2.0 && stepDtSec >= 0.25 && !state_.autoPaused) {
    double obsGrade = 0.0;
    int obsBucket = 1;
    if (!state_.offRoute && lastRouteSeg_ < routeProfile_.size()) {
      obsGrade = routeProfile_[lastRouteSeg_].grade;
      obsBucket = routeProfile_[lastRouteSeg_].roadBucket;
    } else if (hasStepEle && stepM >= 6.0) {
      obsGrade = std::clamp(stepEleDeltaM / stepM, -0.25, 0.25);
    }
    pace_.observe(stepM, stepDtSec, obsGrade, obsBucket);
  }
  updatePaceMonitor();
  updateTimeBudgetAlert();
  if (cb_.onUpdate) cb_.onUpdate(state_);
}

void RealWorldNavigator::onImuSample(const plat::ImuSample& s) {
  if (!state_.active) return;
  latestImu_ = s;
  hasLatestImu_ = true;

  state_.hasImu = true;
  if (s.hasOrientation) {
    state_.pitchDeg = s.pitchDeg;
    state_.rollDeg = s.rollDeg;
    state_.yawDeg = s.yawDeg;
    state_.qx = s.qx;
    state_.qy = s.qy;
    state_.qz = s.qz;
    state_.qw = s.qw;
  }
  if (s.hasAccel) {
    state_.ax = s.ax;
    state_.ay = s.ay;
    state_.az = s.az;
    state_.accelG = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az) / 9.80665;
  }
  if (s.hasLinearAccel) {
    state_.lax = s.lax;
    state_.lay = s.lay;
    state_.laz = s.laz;
  }
  if (s.hasGyro) {
    state_.gx = s.gx;
    state_.gy = s.gy;
    state_.gz = s.gz;
  }

  // 3.1.1: Track device stillness EMA for stationary GPS drift cross-checking.
  double linMag = 0.0;
  bool hasLin = false;
  if (s.hasLinearAccel) {
    linMag = std::sqrt(s.lax * s.lax + s.lay * s.lay + s.laz * s.laz);
    hasLin = true;
  } else if (s.hasAccel) {
    const double aMag = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    linMag = std::abs(aMag - 9.80665);
    hasLin = true;
  }
  if (hasLin && std::isfinite(linMag)) {
    imuLinAccelEma_ = (imuStillSamples_ == 0) ? linMag : (imuLinAccelEma_ * 0.85 + linMag * 0.15);
  }
  if (s.hasGyro) {
    const double gMag = std::sqrt(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
    if (std::isfinite(gMag)) {
      imuGyroEma_ = (imuStillSamples_ == 0) ? gMag : (imuGyroEma_ * 0.85 + gMag * 0.15);
    }
  }
  if (hasLin || s.hasGyro) {
    lastImuMs_ = (s.tMs > 0.0) ? s.tMs : plat::dateMs();
    if (imuLinAccelEma_ < 0.35 && imuGyroEma_ < 0.18) imuStillSamples_ = std::min(1000, imuStillSamples_ + 1);
    else imuStillSamples_ = 0;
  }

  rec_.totalImuSamples++;
  state_.imuSamplesLogged = rec_.totalImuSamples;
  if (rec_.imuLog.size() < kMaxRamImuSamples) {
    rec_.imuLog.push_back(s);
  }
}

void RealWorldNavigator::updateGuidance() {
  const size_t n = routeLine_.size() / 2;
  if (n < 2 || routeCumDist_.size() != n) {
    state_.distanceLeftM = 0;
    state_.progressPct = 0;
    state_.etaSec = 0;
    state_.offRouteM = 0;
    state_.offRoute = false;
    state_.nextTurnKind = "none";
    state_.nextTurnArrow = "↑";
    state_.nextTurnDistM = 0;
    state_.currentRoadName.clear();
    state_.currentSpeedLimitKmh = 0;
    state_.nextTurnRoadName.clear();
    state_.thenTurnKind = "none";
    state_.thenTurnArrow.clear();
    return;
  }

  // Project live (x, z) onto closest segment of routeLine_
  double bestD2 = 1e30;
  size_t bestSeg = 0;
  double bestT = 0;
  for (size_t i = 0; i + 1 < n; ++i) {
    const double ax = routeLine_[i * 2];
    const double az = routeLine_[i * 2 + 1];
    const double bx = routeLine_[(i + 1) * 2];
    const double bz = routeLine_[(i + 1) * 2 + 1];
    const double dx = bx - ax;
    const double dz = bz - az;
    const double len2 = dx * dx + dz * dz;
    const double t = (len2 > 1e-6) ? std::clamp(((state_.x - ax) * dx + (state_.z - az) * dz) / len2, 0.0, 1.0) : 0.0;
    const double px = ax + dx * t;
    const double pz = az + dz * t;
    const double d2 = (state_.x - px) * (state_.x - px) + (state_.z - pz) * (state_.z - pz);
    if (d2 < bestD2) {
      bestD2 = d2;
      bestSeg = i;
      bestT = t;
    }
  }

  lastRouteSeg_ = bestSeg;
  lastRouteT_ = bestT;

  const double segLen = routeCumDist_[bestSeg + 1] - routeCumDist_[bestSeg];
  const double alongM = routeCumDist_[bestSeg] + bestT * segLen;
  const double totalM = routeCumDist_.back();
  const double leftM = std::max(0.0, totalM - alongM);
  const double offM = std::sqrt(bestD2);

  state_.distanceLeftM = leftM;
  state_.progressPct = (totalM > 1.0) ? std::clamp(100.0 * alongM / totalM, 0.0, 100.0) : 0.0;
  state_.offRouteM = offM;

  const double offThresh = (cfg_.autoRecalcOffRouteM > 0) ? cfg_.autoRecalcOffRouteM : 35.0;
  state_.offRoute = offM > offThresh;

  const double effSpeed = (state_.speedMs > 0.7) ? state_.speedMs : transportSpeedMs(state_.transport);
  state_.etaSec = leftM / std::max(0.5, effSpeed);

  // 3.0.6: Current road name & posted speed limit from per-segment route profile
  state_.currentRoadName.clear();
  state_.currentSpeedLimitKmh = 0.0;
  if (bestSeg < routeProfile_.size()) {
    state_.currentRoadName = routeProfile_[bestSeg].streetName;
    state_.currentSpeedLimitKmh = routeProfile_[bestSeg].maxSpeedKmh;
  }

  // Scan ahead for next turn bend >= 32 deg (plus next-turn street name & immediate secondary "then" turn)
  auto classifyTurn = [](double delta) -> std::string {
    if (std::abs(delta) >= 145.0) return "u_turn";
    if (delta < -105.0) return "sharp_left";
    if (delta < -50.0) return "left";
    if (delta < -32.0) return "slight_left";
    if (delta > 105.0) return "sharp_right";
    if (delta > 50.0) return "right";
    return "slight_right";
  };

  std::string turnKind = "straight";
  double turnDistM = leftM;
  std::string nextRoadName;
  std::string thenKind = "none";
  if (leftM <= 22.0) {
    turnKind = "arrive";
    turnDistM = leftM;
  } else {
    const double curDx = routeLine_[(bestSeg + 1) * 2] - routeLine_[bestSeg * 2];
    const double curDz = routeLine_[(bestSeg + 1) * 2 + 1] - routeLine_[bestSeg * 2 + 1];
    double prevAng = std::atan2(curDx, -curDz) * 180.0 / kPi;
    size_t turnIdx = n;

    for (size_t i = bestSeg + 1; i + 1 < n; ++i) {
      const double distAhead = routeCumDist_[i] - alongM;
      if (distAhead > 450.0) break;
      const double dx = routeLine_[(i + 1) * 2] - routeLine_[i * 2];
      const double dz = routeLine_[(i + 1) * 2 + 1] - routeLine_[i * 2 + 1];
      if (dx * dx + dz * dz < 4.0) continue;
      const double ang = std::atan2(dx, -dz) * 180.0 / kPi;
      const double delta = wrapDeg180(ang - prevAng);
      if (std::abs(delta) >= 32.0 && distAhead >= 5.0) {
        turnDistM = distAhead;
        turnKind = classifyTurn(delta);
        turnIdx = i;
        // Find the street name entered right after the turn (look ahead up to 3 segments if short junction)
        for (size_t k = i; k < routeProfile_.size() && k <= i + 3; ++k) {
          if (!routeProfile_[k].streetName.empty()) {
            nextRoadName = routeProfile_[k].streetName;
            break;
          }
        }
        // Scan up to 240 m past the first turn for an immediate follow-up turn ("then ↰")
        double afterAng = ang;
        for (size_t j = i + 1; j + 1 < n; ++j) {
          const double afterDist = routeCumDist_[j] - routeCumDist_[i];
          if (afterDist > 240.0) break;
          const double d2x = routeLine_[(j + 1) * 2] - routeLine_[j * 2];
          const double d2z = routeLine_[(j + 1) * 2 + 1] - routeLine_[j * 2 + 1];
          if (d2x * d2x + d2z * d2z < 4.0) continue;
          const double ang2 = std::atan2(d2x, -d2z) * 180.0 / kPi;
          const double delta2 = wrapDeg180(ang2 - afterAng);
          if (std::abs(delta2) >= 35.0 && afterDist >= 8.0) {
            thenKind = classifyTurn(delta2);
            break;
          }
          afterAng = ang2;
        }
        break;
      }
      prevAng = ang;
    }
    // If straight all the way for 450 m, carry the current or next named street so banner is informative
    if (turnIdx == n && !state_.currentRoadName.empty()) {
      nextRoadName = state_.currentRoadName;
    }
  }

  state_.nextTurnKind = turnKind;
  state_.nextTurnArrow = turnArrowFor(turnKind);
  state_.nextTurnDistM = turnDistM;
  state_.nextTurnRoadName = nextRoadName;
  state_.thenTurnKind = thenKind;
  state_.thenTurnArrow = (thenKind != "none") ? turnArrowFor(thenKind) : std::string();

  // Voice guidance trigger at clean distance milestones (150 m, 40 m, arrive)
  if (cfg_.voiceGuidance && cb_.onSpeak) {
    if (turnKind == "arrive" && !arrivedSpoken_) {
      arrivedSpoken_ = true;
      cb_.onSpeak("arrive", turnDistM);
    } else if (turnKind != "straight" && turnKind != "none" && turnKind != "arrive") {
      const double bucket = (turnDistM <= 45.0) ? 40.0 : (turnDistM <= 165.0 ? 150.0 : -1.0);
      if (bucket > 0 && (turnKind != lastSpokenTurn_ || bucket != lastSpokenDistBucket_)) {
        lastSpokenTurn_ = turnKind;
        lastSpokenDistBucket_ = bucket;
        cb_.onSpeak(turnKind, turnDistM);
      }
    }
  }

  // Optional automatic recalculation when off-route persists (15 s cooldown)
  if (cfg_.autoRecalcOffRouteM > 0 && offM > cfg_.autoRecalcOffRouteM && cb_.onAutoRecalc) {
    const double nowMs = plat::dateMs();
    if (nowMs - lastRecalcTriggerMs_ >= 15000.0) {
      lastRecalcTriggerMs_ = nowMs;
      cb_.onAutoRecalc(state_.x, state_.z, offM);
    }
  }
}

std::optional<GpsTrackRecord> RealWorldNavigator::currentRecordSnapshot() const {
  if (state_.active) {
    GpsTrackRecord snap = rec_;
    snap.endIso = nowIsoUtc();
    snap.durationSec = state_.elapsedSec;
    snap.distanceM = state_.distanceDoneM;
    snap.avgSpeedMs = (snap.durationSec > 1.0) ? (snap.distanceM / snap.durationSec) : 0.0;
    return snap;
  }
  return lastFinished_;
}

std::optional<GpsTrackRecord> RealWorldNavigator::fromGpx(
    const GpxDocument& doc,
    const std::string& fallbackTitle,
    const std::string& fallbackTransport) {
  std::vector<GpxTrackPoint> pts;
  std::vector<plat::ImuSample> imu;
  std::string trkName = !doc.name.empty() ? doc.name : fallbackTitle;
  std::string trkType = fallbackTransport.empty() ? "bicycle" : fallbackTransport;
  for (const GpxTrack& t : doc.tracks) {
    if (trkName.empty() && !t.name.empty()) trkName = t.name;
    if (!t.type.empty()) trkType = t.type;
    for (const GpxTrackPoint& p : t.points) {
      GpxTrackPoint copy = p;
      copy.counted = true;
      pts.push_back(copy);
    }
    for (const plat::ImuSample& s : t.imuLog) {
      if (imu.size() < kMaxStoredImuSamples) imu.push_back(s);
    }
  }
  if (pts.size() < 2 && doc.waypoints.size() >= 2) {
    for (const GpxWaypoint& w : doc.waypoints) {
      GpxTrackPoint p;
      p.lat = w.lat;
      p.lon = w.lon;
      p.ele = w.ele;
      p.hasEle = w.hasEle;
      p.counted = true;
      pts.push_back(p);
    }
  }
  if (pts.size() < 2) return std::nullopt;

  GpsTrackRecord rec;
  rec.id = makeTrackId();
  rec.title = trkName.empty() ? "Imported Track" : trkName;
  rec.startIso = nowIsoUtc();
  rec.endIso = rec.startIso;
  rec.transport = trkType;
  rec.countForUnique = true;
  double dist = 0.0;
  double maxSpd = 0.0;
  for (size_t i = 1; i < pts.size(); ++i) {
    const double d = haversineM(pts[i - 1].lat, pts[i - 1].lon, pts[i].lat, pts[i].lon);
    const double dtSec = (pts[i].timeMs > pts[i - 1].timeMs) ? (pts[i].timeMs - pts[i - 1].timeMs) * 0.001 : 0.0;
    const bool jump = (pts[i].timeMs > 0 && pts[i - 1].timeMs > 0)
                          ? isGpsTeleport(d, dtSec, pts[i].accuracy, trkType)
                          : (d > 1500.0);
    if (jump) {
      pts[i].teleport = true;
      pts[i].counted = false;
    } else if (std::isfinite(d)) {
      dist += d;
    }
    if (!jump && pts[i].hasSpeed && pts[i].speedMs > maxSpd && pts[i].speedMs <= maxPlausibleSpeedMs(trkType)) maxSpd = pts[i].speedMs;
  }
  rec.distanceM = dist;
  if (pts.front().timeMs > 0 && pts.back().timeMs > pts.front().timeMs) {
    rec.durationSec = (pts.back().timeMs - pts.front().timeMs) * 0.001;
  } else {
    rec.durationSec = dist / std::max(1.0, transportSpeedMs(trkType));
  }
  rec.maxSpeedMs = maxSpd;
  rec.avgSpeedMs = rec.durationSec > 1.0 ? (dist / rec.durationSec) : 0.0;
  rec.points = std::move(pts);
  rec.totalImuSamples = static_cast<int>(imu.size());
  rec.imuLog = std::move(imu);
  return rec;
}

GpxDocument RealWorldNavigator::toGpx(const GpsTrackRecord& rec) {
  GpxDocument doc;
  doc.name = rec.title.empty() ? (std::string(PE_GAME_NAME) + " GPS Track") : rec.title;
  char desc[160];
  std::snprintf(desc, sizeof(desc),
                "%s GPS track (%s) - %.2f km, %d GPS points, %d IMU samples",
                PE_GAME_NAME, rec.transport.c_str(), rec.distanceM * 0.001,
                static_cast<int>(rec.points.size()),
                std::max(rec.totalImuSamples, static_cast<int>(rec.imuLog.size())));
  doc.desc = desc;
  doc.timeMs = !rec.points.empty() ? rec.points.front().timeMs : plat::dateMs();

  if (!rec.points.empty()) {
    GpxWaypoint startWpt;
    startWpt.lat = rec.points.front().lat;
    startWpt.lon = rec.points.front().lon;
    startWpt.ele = rec.points.front().ele;
    startWpt.hasEle = rec.points.front().hasEle;
    startWpt.name = "Start";
    doc.waypoints.push_back(std::move(startWpt));
    if (rec.points.size() > 1) {
      GpxWaypoint endWpt;
      endWpt.lat = rec.points.back().lat;
      endWpt.lon = rec.points.back().lon;
      endWpt.ele = rec.points.back().ele;
      endWpt.hasEle = rec.points.back().hasEle;
      endWpt.name = "Finish";
      doc.waypoints.push_back(std::move(endWpt));
    }
  }

  GpxTrack trk;
  trk.name = doc.name;
  trk.desc = doc.desc;
  trk.type = rec.transport;
  trk.points = rec.points;
  trk.imuLog = rec.imuLog;
  doc.tracks.push_back(std::move(trk));
  return doc;
}

// --- Persistence & JSON Serialization ----------------------------------------

GpsTrackerConfig loadGpsConfig() {
  GpsTrackerConfig cfg;
  const auto raw = plat::localStorage().getItem(GPS_CONFIG_KEY);
  Json j;
  if (!raw || !Json::parse(*raw, j) || !j.isObject()) return cfg;
  cfg.pollIntervalMs = std::clamp(static_cast<int>(jnum(j, "pollIntervalMs", cfg.pollIntervalMs)), 0, 30000);
  cfg.minDistanceM = std::clamp(jnum(j, "minDistanceM", cfg.minDistanceM), 0.0, 50.0);
  cfg.maxAccuracyM = std::clamp(jnum(j, "maxAccuracyM", cfg.maxAccuracyM), 0.0, 500.0);
  cfg.highAccuracy = jbool(j, "highAccuracy", cfg.highAccuracy);
  cfg.logImu = jbool(j, "logImu", cfg.logImu);
  cfg.imuRateHz = std::clamp(static_cast<int>(jnum(j, "imuRateHz", cfg.imuRateHz)), 1, 100);
  cfg.autoRecalcOffRouteM = std::clamp(jnum(j, "autoRecalcOffRouteM", cfg.autoRecalcOffRouteM), 0.0, 300.0);
  cfg.voiceGuidance = jbool(j, "voiceGuidance", cfg.voiceGuidance);
  cfg.syncToAccount = jbool(j, "syncToAccount", cfg.syncToAccount);
  cfg.followOnMap = jbool(j, "followOnMap", cfg.followOnMap);
  cfg.countForUnique = jbool(j, "countForUnique", cfg.countForUnique);
  cfg.autoPause = jbool(j, "autoPause", cfg.autoPause);
  cfg.autoPauseSpeedKmh = std::clamp(jnum(j, "autoPauseSpeedKmh", cfg.autoPauseSpeedKmh), 0.5, 10.0);
  cfg.keepScreenOn = jbool(j, "keepScreenOn", cfg.keepScreenOn);
  cfg.tripTimeBudgetSec = std::clamp(jnum(j, "tripTimeBudgetSec", cfg.tripTimeBudgetSec), 0.0, 86400.0);
  cfg.returnBufferSec = std::clamp(jnum(j, "returnBufferSec", cfg.returnBufferSec), 60.0, 3600.0);
  cfg.paceAlerts = jbool(j, "paceAlerts", cfg.paceAlerts);
  cfg.autoPaceAdjust = jbool(j, "autoPaceAdjust", cfg.autoPaceAdjust);
  cfg.paceBehindThresholdMin = std::clamp(jnum(j, "paceBehindThresholdMin", cfg.paceBehindThresholdMin), 2.0, 20.0);
  return cfg;
}

void saveGpsConfig(const GpsTrackerConfig& cfg) {
  Json j = Json::makeObject();
  j.set("pollIntervalMs", cfg.pollIntervalMs);
  j.set("minDistanceM", cfg.minDistanceM);
  j.set("maxAccuracyM", cfg.maxAccuracyM);
  j.set("highAccuracy", cfg.highAccuracy);
  j.set("logImu", cfg.logImu);
  j.set("imuRateHz", cfg.imuRateHz);
  j.set("autoRecalcOffRouteM", cfg.autoRecalcOffRouteM);
  j.set("voiceGuidance", cfg.voiceGuidance);
  j.set("syncToAccount", cfg.syncToAccount);
  j.set("followOnMap", cfg.followOnMap);
  j.set("countForUnique", cfg.countForUnique);
  j.set("autoPause", cfg.autoPause);
  j.set("autoPauseSpeedKmh", cfg.autoPauseSpeedKmh);
  j.set("keepScreenOn", cfg.keepScreenOn);
  j.set("tripTimeBudgetSec", cfg.tripTimeBudgetSec);
  j.set("returnBufferSec", cfg.returnBufferSec);
  j.set("paceAlerts", cfg.paceAlerts);
  j.set("autoPaceAdjust", cfg.autoPaceAdjust);
  j.set("paceBehindThresholdMin", cfg.paceBehindThresholdMin);
  plat::localStorage().setItem(GPS_CONFIG_KEY, j.stringify());
}

Json gpsTrackToJson(const GpsTrackRecord& rec, bool compactForSync) {
  Json o = Json::makeObject();
  o.set("id", rec.id);
  o.set("title", rec.title);
  o.set("startIso", rec.startIso);
  o.set("endIso", rec.endIso);
  o.set("transport", rec.transport);
  o.set("planId", rec.planId);
  o.set("dayIndex", rec.dayIndex);
  o.set("distanceM", rec.distanceM);
  o.set("durationSec", rec.durationSec);
  o.set("maxSpeedMs", rec.maxSpeedMs);
  o.set("avgSpeedMs", rec.avgSpeedMs);
  o.set("totalImuSamples", std::max(rec.totalImuSamples, static_cast<int>(rec.imuLog.size())));
  if (!rec.countForUnique) o.set("countForUnique", false);

  // Thin GPS points slightly if huge (sync budget <= 600 pts/track; local <= 2500 pts/track)
  const size_t maxPts = compactForSync ? 600 : 2500;
  const size_t step = (rec.points.size() > maxPts) ? ((rec.points.size() + maxPts - 1) / maxPts) : 1;
  Json pts = Json::makeArray();
  for (size_t i = 0; i < rec.points.size(); i += step) {
    const GpxTrackPoint& p = rec.points[i];
    Json jp = Json::makeObject();
    jp.set("lat", p.lat);
    jp.set("lon", p.lon);
    if (p.hasEle) jp.set("ele", p.ele);
    if (p.timeMs > 0) jp.set("t", p.timeMs);
    if (p.accuracy > 0) jp.set("acc", p.accuracy);
    if (p.hasSpeed) jp.set("spd", p.speedMs);
    if (p.hasHeading) jp.set("hdg", p.headingDeg);
    if (!p.counted) jp.set("cnt", false);
    if (p.teleport) jp.set("tp", true);
    if (p.hasImu && !compactForSync) {
      jp.set("pit", p.pitchDeg);
      jp.set("rol", p.rollDeg);
      jp.set("yaw", p.yawDeg);
      jp.set("ax", p.ax);
      jp.set("ay", p.ay);
      jp.set("az", p.az);
      jp.set("gx", p.gx);
      jp.set("gy", p.gy);
      jp.set("gz", p.gz);
    }
    pts.push(std::move(jp));
  }
  if (step > 1 && !rec.points.empty() && ((rec.points.size() - 1) % step != 0)) {
    const GpxTrackPoint& p = rec.points.back();
    Json jp = Json::makeObject();
    jp.set("lat", p.lat);
    jp.set("lon", p.lon);
    if (p.hasEle) jp.set("ele", p.ele);
    if (p.timeMs > 0) jp.set("t", p.timeMs);
    if (!p.counted) jp.set("cnt", false);
    if (p.teleport) jp.set("tp", true);
    pts.push(std::move(jp));
  }
  o.set("points", std::move(pts));

  // Keep a decimated IMU log locally (omitted in compact account sync to stay well under 900 KB)
  if (!compactForSync && !rec.imuLog.empty()) {
    const size_t iStep = (rec.imuLog.size() > kMaxStoredImuSamples)
                             ? ((rec.imuLog.size() + kMaxStoredImuSamples - 1) / kMaxStoredImuSamples)
                             : 1;
    Json imu = Json::makeArray();
    for (size_t i = 0; i < rec.imuLog.size(); i += iStep) {
      const plat::ImuSample& s = rec.imuLog[i];
      Json js = Json::makeObject();
      js.set("t", s.tMs);
      js.set("ax", s.ax);
      js.set("ay", s.ay);
      js.set("az", s.az);
      js.set("lax", s.lax);
      js.set("lay", s.lay);
      js.set("laz", s.laz);
      js.set("gx", s.gx);
      js.set("gy", s.gy);
      js.set("gz", s.gz);
      js.set("pit", s.pitchDeg);
      js.set("rol", s.rollDeg);
      js.set("yaw", s.yawDeg);
      imu.push(std::move(js));
    }
    o.set("imuLog", std::move(imu));
  }
  return o;
}

std::optional<GpsTrackRecord> gpsTrackFromJson(const Json& j) {
  if (!j.isObject()) return std::nullopt;
  GpsTrackRecord rec;
  rec.id = jstr(j, "id");
  if (rec.id.empty()) return std::nullopt;
  rec.title = jstr(j, "title", rec.id);
  rec.startIso = jstr(j, "startIso");
  rec.endIso = jstr(j, "endIso");
  rec.transport = jstr(j, "transport", "car");
  rec.planId = jstr(j, "planId");
  rec.dayIndex = static_cast<int>(jnum(j, "dayIndex", -1));
  rec.distanceM = jnum(j, "distanceM");
  rec.durationSec = jnum(j, "durationSec");
  rec.maxSpeedMs = jnum(j, "maxSpeedMs");
  rec.avgSpeedMs = jnum(j, "avgSpeedMs");
  rec.totalImuSamples = static_cast<int>(jnum(j, "totalImuSamples", 0));
  rec.countForUnique = jbool(j, "countForUnique", true);

  if (j.has("points") && j.at("points").isArray()) {
    for (const Json& jp : j.at("points").array) {
      if (!jp.isObject()) continue;
      GpxTrackPoint p;
      p.lat = jnum(jp, "lat");
      p.lon = jnum(jp, "lon");
      if (jp.has("ele")) {
        p.ele = jnum(jp, "ele");
        p.hasEle = true;
      }
      p.timeMs = jnum(jp, "t");
      p.accuracy = jnum(jp, "acc");
      if (jp.has("spd")) {
        p.speedMs = jnum(jp, "spd");
        p.hasSpeed = true;
      }
      if (jp.has("hdg")) {
        p.headingDeg = jnum(jp, "hdg");
        p.hasHeading = true;
      }
      p.counted = jbool(jp, "cnt", true);
      p.teleport = jbool(jp, "tp", false);
      if (jp.has("pit") || jp.has("ax")) {
        p.hasImu = true;
        p.pitchDeg = jnum(jp, "pit");
        p.rollDeg = jnum(jp, "rol");
        p.yawDeg = jnum(jp, "yaw");
        p.ax = jnum(jp, "ax");
        p.ay = jnum(jp, "ay");
        p.az = jnum(jp, "az");
        p.gx = jnum(jp, "gx");
        p.gy = jnum(jp, "gy");
        p.gz = jnum(jp, "gz");
      }
      rec.points.push_back(p);
    }
  }
  if (j.has("imuLog") && j.at("imuLog").isArray()) {
    for (const Json& js : j.at("imuLog").array) {
      if (!js.isObject()) continue;
      plat::ImuSample s;
      s.tMs = jnum(js, "t");
      s.ax = jnum(js, "ax");
      s.ay = jnum(js, "ay");
      s.az = jnum(js, "az");
      s.hasAccel = true;
      s.lax = jnum(js, "lax");
      s.lay = jnum(js, "lay");
      s.laz = jnum(js, "laz");
      s.hasLinearAccel = js.has("lax");
      s.gx = jnum(js, "gx");
      s.gy = jnum(js, "gy");
      s.gz = jnum(js, "gz");
      s.hasGyro = js.has("gx");
      s.pitchDeg = jnum(js, "pit");
      s.rollDeg = jnum(js, "rol");
      s.yawDeg = jnum(js, "yaw");
      s.hasOrientation = js.has("pit");
      rec.imuLog.push_back(s);
    }
  }
  return rec;
}

std::vector<GpsTrackRecord> loadGpsTracks() {
  std::vector<GpsTrackRecord> out;
  const auto raw = plat::localStorage().getItem(GPS_TRACKS_KEY);
  Json j;
  if (!raw || !Json::parse(*raw, j) || !j.isArray()) return out;
  for (const Json& item : j.array) {
    if (auto rec = gpsTrackFromJson(item)) out.push_back(std::move(*rec));
  }
  return out;
}

namespace {
uint64_t gGpsTracksRev = 1;
}  // namespace

uint64_t gpsTracksRevision() { return gGpsTracksRev; }

void saveGpsTrack(const GpsTrackRecord& rec) {
  std::vector<GpsTrackRecord> all = loadGpsTracks();
  auto it = std::find_if(all.begin(), all.end(), [&](const GpsTrackRecord& r) { return r.id == rec.id; });
  if (it != all.end()) *it = rec;
  else all.insert(all.begin(), rec);
  if (all.size() > kMaxStoredTracks) all.resize(kMaxStoredTracks);
  Json arr = Json::makeArray();
  for (const GpsTrackRecord& r : all) arr.push(gpsTrackToJson(r, false));
  plat::localStorage().setItem(GPS_TRACKS_KEY, arr.stringify());
  ++gGpsTracksRev;
}

void deleteGpsTrack(const std::string& id) {
  std::vector<GpsTrackRecord> all = loadGpsTracks();
  all.erase(std::remove_if(all.begin(), all.end(), [&](const GpsTrackRecord& r) { return r.id == id; }), all.end());
  Json arr = Json::makeArray();
  for (const GpsTrackRecord& r : all) arr.push(gpsTrackToJson(r, false));
  plat::localStorage().setItem(GPS_TRACKS_KEY, arr.stringify());
  ++gGpsTracksRev;
}

}  // namespace fs
