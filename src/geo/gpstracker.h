// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Real-World Live GPS Navigator, High-Rate 3D Orientation & Accelerometer Telemetry Tracker,
 * Turn-by-Turn Guidance Engine, and GPX Track Store (DriveSim 3.0.3).
 *
 * Capabilities:
 *  - Continuous real-world GPS tracking via plat::geolocation()->watchPosition (with automatic
 *    getCurrentPosition polling fallback when watchPosition is unavailable).
 *  - Configurable polling cadence from battery-saving (10 s) down to continuous sub-second
 *    hardware rate (0 ms / 100 ms / 200 ms / 500 ms).
 *  - In maximum precision mode (or whenever enabled), streams 3D smartphone spatial attitude
 *    (pitch, roll, yaw, quaternion) and continuously logs accelerometer, linear acceleration,
 *    and gyroscope telemetry via plat::startImu(rateHz).
 *  - Projects live position onto an active planned route to provide turn-by-turn guidance,
 *    distance done/remaining, ETA, off-route detection, and dynamic mid-trip route updates.
 *  - Persists tracks locally (localStorage) with optional DriveSim account sync and full
 *    GPX 1.1 export (including <drivesim:imuLog> telemetry extensions).
 */
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geo/gpx.h"
#include "platform/geolocation.h"
#include "platform/json.h"
#include "platform/sensors.h"

namespace fs {

/** Configurable GPS polling, IMU telemetry, guidance, and sync settings. */
struct GpsTrackerConfig {
  /** Minimum update interval in ms (0 = continuous / fastest possible hardware rate). */
  int pollIntervalMs = 500;
  /** Minimum movement threshold in metres (0 = report every fix). */
  double minDistanceM = 0.0;
  /** Ignore fixes worse than this accuracy in metres (0 = accept all fixes). */
  double maxAccuracyM = 60.0;
  /** Request GNSS high-accuracy provider (GPS/Galileo/GLONASS). */
  bool highAccuracy = true;
  /** Continuously log 3D smartphone orientation, accelerometer, and gyroscope sensors. */
  bool logImu = true;
  /** Target IMU sensor sampling rate in Hz (1..100, used when logImu is true). */
  int imuRateHz = 50;
  /** Automatically trigger route recalculation when off-route exceeds this distance in m (0 = manual only). */
  double autoRecalcOffRouteM = 45.0;
  /** Speak turn-by-turn cues via plat::speech when navigating. */
  bool voiceGuidance = true;
  /** Sync saved GPS tracks with the signed-in DriveSim account. */
  bool syncToAccount = true;
  /** Automatically pan/center the map onto the live GPS dot during navigation. */
  bool followOnMap = true;
  /** Count live GPS movement toward unique-street coverage (false = navigate without spending unique streets). */
  bool countForUnique = true;
  /** 3.0.5: Auto-pause moving timer when speed stays below `autoPauseSpeedKmh` (stops/traffic lights). */
  bool autoPause = true;
  double autoPauseSpeedKmh = 2.0;
  /** 3.0.5: Keep display awake during live GPS navigation (Android FLAG_KEEP_SCREEN_ON / Web WakeLock). */
  bool keepScreenOn = true;
  /** 3.0.5: Total outing time budget in seconds including return home (0 = disabled). */
  double tripTimeBudgetSec = 0.0;
  /** 3.0.5: Safety margin before time budget deadline when return-home alert triggers (seconds). */
  double returnBufferSec = 600.0;
  /** 3.0.6: Notify ahead/behind/unreachable pace status vs target schedule during navigation. */
  bool paceAlerts = true;
  /** 3.0.6: Automatically adapt remaining route when real-world pace + terrain can no longer meet budget. */
  bool autoPaceAdjust = true;
  /** 3.0.6: Behind/ahead notification threshold in minutes (2..20 min, default 5 min). */
  double paceBehindThresholdMin = 5.0;
};

/** 3.0.6: Per-segment terrain slope & road-speed class for an active route polyline (size = vertices - 1). */
struct RouteSegmentProfile {
  /** Signed slope dh / ds (+0.06 = 6% climb, -0.05 = 5% descent). */
  double grade = 0.0;
  /** Road speed bucket: 0 = fast/paved/cycleway, 1 = residential/local, 2 = farm track/rough/narrow. */
  int roadBucket = 1;
  /** Cached segment length in metres. */
  double lengthM = 0.0;
  /** Optional nominal expected speed in m/s (0 = derive from RiderPaceProfile). */
  double nominalSpeedMs = 0.0;
  /** 3.0.6: Road/street name for turn-by-turn street announcements and current-road pill. */
  std::string streetName;
  /** 3.0.6: Posted or class speed limit on this segment in km/h (0 = none/unposted). */
  double maxSpeedKmh = 0.0;
};

/**
 * 3.0.6: Live calibrated rider pace profile tracking real observed speeds across
 * road types (fast/paved, residential, farm/rough) and terrain slopes (flat, uphill, downhill).
 */
struct RiderPaceProfile {
  std::string transport = "ebike";
  double nominalFlatKmh = 25.0;
  double observedFlatKmh = 25.0;
  double observedUphillKmh = 18.0;
  double observedDownhillKmh = 31.0;
  double observedFastRoadKmh = 26.5;
  double observedRoughRoadKmh = 19.5;
  double overallMovingKmh = 25.0;
  /** Fractional speed drop per +1% uphill grade (v = v_flat / (1 + climbSlowdownPerPct * gradePct)). */
  double climbSlowdownPerPct = 0.065;
  /** Fractional speed gain per -1% downhill grade (v = v_flat * min(cap, 1 + downhillBoostPerPct * |gradePct|)). */
  double downhillBoostPerPct = 0.045;
  /** Accumulated observed distance (m) per category for smooth prior/observation blending. */
  double flatSamplesM = 0.0;
  double uphillSamplesM = 0.0;
  double downhillSamplesM = 0.0;
  double fastSamplesM = 0.0;
  double roughSamplesM = 0.0;
  double totalSamplesM = 0.0;

  /** Create physical priors for `transport` and nominal cruise speed `cruiseKmh` (<= 0 uses mode default). */
  static RiderPaceProfile makeDefault(const std::string& transport, double cruiseKmh = 0.0);

  /** Update empirical speed estimates from one moving GPS step. */
  void observe(double stepM, double dtSec, double grade, int roadBucket);

  /** Predict realistic travel speed (m/s) for a segment with signed `grade` (dh/ds) and `roadBucket` (0..2). */
  double predictSpeedMs(double grade, int roadBucket) const;

  /** Maximum sustainably achievable flat cruise speed (km/h) for catch-up feasibility checks. */
  double maxRealisticFlatKmh() const;
};

/** One recorded real-world GPS + IMU session. */
struct GpsTrackRecord {
  std::string id;
  std::string title;
  std::string startIso;
  std::string endIso;
  std::string transport = "car";
  std::string planId;
  int dayIndex = -1;
  double distanceM = 0;
  double durationSec = 0;
  double maxSpeedMs = 0;
  double avgSpeedMs = 0;
  std::vector<GpxTrackPoint> points;
  /** High-rate raw IMU telemetry log (full-rate in RAM & GPX export; thinned in localStorage). */
  std::vector<plat::ImuSample> imuLog;
  /** Total IMU samples recorded during this session (even if thinned on disk). */
  int totalImuSamples = 0;
  /** Whether this track counts toward unique-street coverage (false = excluded from spent streets). */
  bool countForUnique = true;
};

/** Live snapshot of the active real-world navigator for HUD, BigMap canvas, and Rain Lock overlay. */
struct LiveNavState {
  bool active = false;
  bool recording = false;
  /** True while new movement is counted toward unique-street coverage; false when "Don't count further" is active. */
  bool countingUnique = true;
  bool hasFix = false;
  double lat = 0;
  double lon = 0;
  double x = 0;
  double z = 0;
  double ele = 0;
  bool hasEle = false;
  double accuracyM = 0;
  double speedMs = 0;
  double speedKmh = 0;
  double headingDeg = 0;
  bool hasHeading = false;
  double distanceDoneM = 0;
  double distanceLeftM = 0;
  double routeTotalM = 0;
  double progressPct = 0;
  double etaSec = 0;
  double elapsedSec = 0;
  /** 3.0.5: Moving time excluding auto-paused stops, and current auto-pause flag. */
  double movingSec = 0;
  bool autoPaused = false;
  /** 3.0.5: Live return-home time budget monitor (full trip including return home). */
  bool hasHomeTarget = false;
  double homeDistEstM = 0;
  double etaHomeSec = 0;
  double timeBudgetSec = 0;
  double timeBudgetLeftSec = 0;
  bool returnHomeAlert = false;
  /** 3.0.6: Live pace vs schedule tracker (terrain- & segment-speed aware). */
  bool paceActive = false;
  /** "none" | "ahead" | "on_track" | "behind" | "unreachable" */
  std::string paceStatus = "none";
  /** Target time budget in seconds used for pace calculation (explicit budget or planned route duration). */
  double paceTargetSec = 0;
  /** Signed schedule delta in seconds (+ = ahead of schedule, - = behind schedule). */
  double paceDeltaSec = 0;
  /** Projected total trip duration in seconds (elapsed + terrain-adjusted remaining ETA). */
  double projectedTotalSec = 0;
  /** Remaining climb and descent ahead along the active route in metres. */
  double remainClimbM = 0;
  double remainDescentM = 0;
  /** Average speed (km/h) required on remaining distance to still finish on time. */
  double requiredKmh = 0;
  /** Predicted realistic average speed (km/h) on remaining route considering hills & road segments. */
  double expectedPaceKmh = 0;
  /** Observed moving average speed (km/h) recorded so far on this trip. */
  double observedAvgKmh = 0;
  /** True when catching up is no longer realistic and smart route adjustment is recommended. */
  bool paceAdjustRecommended = false;
  /** Number of smart pace adjustments applied during this session. */
  int paceAdjustCount = 0;
  /** Current calibrated rider pace profile (used by routeplanner for terrain-aware adaptation). */
  RiderPaceProfile paceProfile;
  double offRouteM = 0;
  bool offRoute = false;
  /** "none" | "straight" | "slight_left" | "left" | "sharp_left" | "slight_right" | "right" | "sharp_right" | "u_turn" | "arrive" */
  std::string nextTurnKind = "none";
  std::string nextTurnArrow = "↑";
  double nextTurnDistM = 0;
  /** 3.0.6: Google-Maps-grade guidance metadata (current road, speed limit, next-turn street, secondary "then" turn). */
  std::string currentRoadName;
  double currentSpeedLimitKmh = 0;
  std::string nextTurnRoadName;
  std::string thenTurnKind = "none";
  std::string thenTurnArrow;
  // Live 3D smartphone orientation & accelerometer telemetry
  bool hasImu = false;
  double pitchDeg = 0;
  double rollDeg = 0;
  double yawDeg = 0;
  double qx = 0, qy = 0, qz = 0, qw = 1;
  double ax = 0, ay = 0, az = 0;
  double lax = 0, lay = 0, laz = 0;
  double gx = 0, gy = 0, gz = 0;
  double accelG = 0;
  int gpsPointsLogged = 0;
  int imuSamplesLogged = 0;
  /** Last geolocation error code (0 = ok, 1 = permission denied, 2 = unavailable, 3 = timeout). */
  int errorCode = 0;
  /** 3.0.8: True while running a simulated test route instead of hardware GPS. */
  bool simulating = false;
  /** 3.0.8: Number of GPS teleport/jump anomalies rejected from distance & unique-street counting. */
  int teleportsIgnored = 0;
  /** 3.1.3: Wall-clock epoch ms when the last valid GPS fix was recorded & live staleness tracking. */
  double lastFixEpochMs = 0;
  double fixAgeSec = 0;
  bool fixStale = false;
  std::string planId;
  int dayIndex = -1;
  std::string transport = "car";
};

/** Callbacks delivered by RealWorldNavigator to Game / UI. */
struct LiveNavCallbacks {
  /** Convert WGS84 (lat, lon) to local world (x, z). Required for route matching and map display. */
  std::function<std::pair<double, double>(double lat, double lon)> worldFromLatLon;
  /** Called whenever a new GPS fix or IMU update changes live state (throttled for UI). */
  std::function<void(const LiveNavState&)> onUpdate;
  /** Called when the user drifts past autoRecalcOffRouteM (if > 0) or manual off-route threshold. */
  std::function<void(double x, double z, double offRouteM)> onAutoRecalc;
  /** Optional voice guidance callback (receives turn kind + distance in metres). */
  std::function<void(const std::string& turnKind, double distM)> onSpeak;
  /** 3.0.6: Called when real-world pace + terrain can no longer meet the target time budget (if autoPaceAdjust is on). */
  std::function<void(const LiveNavState& state)> onPaceAutoAdjust;
};

/** Real-world GPS navigation & high-rate IMU recording engine. */
class RealWorldNavigator {
 public:
  RealWorldNavigator() = default;
  ~RealWorldNavigator();

  RealWorldNavigator(const RealWorldNavigator&) = delete;
  RealWorldNavigator& operator=(const RealWorldNavigator&) = delete;

  /** Start live GPS tracking (and optional route guidance + IMU telemetry). */
  bool start(
      const GpsTrackerConfig& config,
      const std::vector<double>& routeLine,
      const std::string& transport,
      const std::string& title,
      const std::string& planId,
      int dayIndex,
      LiveNavCallbacks callbacks);

  /** 3.0.8: Start a simulated test route that drives smoothly along `routeLine` without hardware GPS. */
  bool startTestSimulation(
      const GpsTrackerConfig& config,
      const std::vector<double>& routeLine,
      const std::string& transport,
      const std::string& title,
      LiveNavCallbacks callbacks,
      std::function<std::pair<double, double>(double x, double z)> latLonFromWorld,
      double speedKmh = 0.0);

  /** Stop tracking; returns the finalized track record (and saves it to localStorage when save == true). */
  std::optional<GpsTrackRecord> stop(bool save = true);

  /** Update tracker settings dynamically (restarts watch / IMU cleanly if rate changed). */
  void applyConfig(const GpsTrackerConfig& config);

  /** Restart GPS & IMU sensors cleanly (e.g. immediately after location permission is granted). */
  void retrySensors();

  /** Enable or pause counting further movement toward unique-street coverage without interrupting navigation. */
  void setCountingUnique(bool count);

  /** 3.0.5: Retroactively uncount the last `seconds` of recorded GPS points (rebuilds counted/uncounted trails). */
  int uncountLastSeconds(double seconds);

  /** 3.0.5: Configure Home coordinates and nominal cruise speed for return-home time budget alerts. */
  void setHomeTarget(bool hasHome, double homeX, double homeZ, double cruiseSpeedKmh = 0.0);

  /** 3.0.5: Configure total outing time budget (including return home) and warning buffer in seconds. */
  void setTripTimeBudget(double budgetSec, double bufferSec = 600.0);

  /** 3.0.6: Provide per-segment terrain/road-class profile and planned duration (s) for smart pace ETA. */
  void setRouteProfile(std::vector<RouteSegmentProfile> profile, double plannedDurationSec = 0.0);

  /** 3.0.6: Set planned route duration (s) without clearing the cached terrain segment profile. */
  void setPlannedDuration(double plannedDurationSec);

  /** 3.0.6: Notify navigator that a smart pace route adjustment just completed (resets cooldown & speaks cue). */
  void notePaceRouteAdjusted(double savedSec);

  /** 3.0.6: Access the live calibrated RiderPaceProfile. */
  const RiderPaceProfile& paceProfile() const { return pace_; }

  /** Swap the guided route polyline mid-trip (e.g. after dynamic recalculation) without interrupting recording. */
  void updateActiveRoute(const std::vector<double>& routeLine, const std::string& planId = "", int dayIndex = -1);

  /** 3.1.2: Switch transport mode mid-trip (updates state, track record, pace profile, simulation speed, and ETA). */
  void setTransport(const std::string& transport, double customCruiseKmh = 0.0);

  /** Advance timers, polling fallback, and elapsed duration each frame (`dt` in seconds). */
  void step(double dt);

  /** Current live navigation & IMU state snapshot. */
  const LiveNavState& state() const { return state_; }
  bool active() const { return state_.active; }

  /** Recorded world breadcrumb polyline [x0, z0, x1, z1, ...] of the active session. */
  const std::vector<double>& recordedWorldLine() const { return worldLine_; }
  /** Active guided route polyline [x0, z0, ...] currently navigated by RealWorldNavigator. */
  const std::vector<double>& activeRouteLine() const { return routeLine_; }
  /** World polyline of ONLY counted segments (NaN-separated breaks when counting was paused). */
  const std::vector<double>& countedWorldLine() const { return countedWorldLine_; }
  /** World polyline of ONLY uncounted segments (NaN-separated breaks) for dimmed visual display. */
  const std::vector<double>& uncountedWorldLine() const { return uncountedWorldLine_; }

  /** Snapshot the active (or most recently finished) session as a GpsTrackRecord for immediate GPX export. */
  std::optional<GpsTrackRecord> currentRecordSnapshot() const;

  /** Last finalized track kept in memory with its full high-rate IMU log for immediate export. */
  const std::optional<GpsTrackRecord>& lastFinishedRecord() const { return lastFinished_; }

  /** Build a GPX 1.1 document from any recorded track (including high-rate IMU telemetry). */
  static GpxDocument toGpx(const GpsTrackRecord& rec);

  /** 3.0.5: Import an external GPX track (Strava/Komoot/OsmAnd) as a counted GpsTrackRecord for unique coverage. */
  static std::optional<GpsTrackRecord> fromGpx(
      const GpxDocument& doc,
      const std::string& fallbackTitle = "Imported Track",
      const std::string& fallbackTransport = "bicycle");

  /** Great-circle haversine distance in metres between two WGS84 coordinates. */
  static double haversineM(double lat1, double lon1, double lat2, double lon2);

  /** Initial bearing in degrees (0..360) from (lat1, lon1) to (lat2, lon2). */
  static double bearingDeg(double lat1, double lon1, double lat2, double lon2);

 private:
  void startSensors();
  void startImuSensor();
  void stopSensors();
  void onGeoFix(const plat::GeoPosition& pos);
  void onGeoError(const plat::GeoError& err);
  void onImuSample(const plat::ImuSample& s);
  void updateGuidance();
  void updatePaceMonitor();
  void updateTimeBudgetAlert();
  void rebuildSplitWorldLines();
  void requestPollOnce();
  void stepSimulation(double cdt);
  void emitSimulatedFix(double distM, double speedMs, double clockMs);

  GpsTrackerConfig cfg_;
  LiveNavCallbacks cb_;
  LiveNavState state_;
  GpsTrackRecord rec_;
  std::optional<GpsTrackRecord> lastFinished_;
  std::vector<double> routeLine_;
  std::vector<double> routeCumDist_;
  std::vector<RouteSegmentProfile> routeProfile_;
  size_t lastRouteSeg_ = 0;
  double lastRouteT_ = 0.0;
  double plannedRouteSec_ = 0.0;
  RiderPaceProfile pace_;
  std::string lastSpokenPaceStatus_;
  double lastPaceAlertSpokenMs_ = 0.0;
  double lastPaceAdjustTriggerMs_ = 0.0;
  std::vector<double> worldLine_;
  std::vector<double> countedWorldLine_;
  std::vector<double> uncountedWorldLine_;
  plat::ImuSample latestImu_{};
  bool hasLatestImu_ = false;
  int geoWatchId_ = 0;
  int imuHandle_ = 0;
  bool pollInFlight_ = false;
  double pollAccumMs_ = 0;
  double uiNotifyAccum_ = 0;
  double lastFixMs_ = 0;
  double lastRecalcTriggerMs_ = 0;
  double lastSpokenDistBucket_ = -1;
  std::string lastSpokenTurn_;
  bool arrivedSpoken_ = false;
  double lowSpeedSec_ = 0;
  bool hasHomeTarget_ = false;
  double homeX_ = 0;
  double homeZ_ = 0;
  double customCruiseKmh_ = 0;
  double lastReturnAlertSpokenMs_ = 0;
  // 3.1.1: Stationary anchor, teleport-return immunity & IMU stillness tracking (desk jitter never counts as distance)
  bool hasAnchor_ = false;
  double anchorLat_ = 0.0;
  double anchorLon_ = 0.0;
  double anchorTimeMs_ = 0.0;
  double lastAtAnchorMs_ = 0.0;
  double anchorAccM_ = 0.0;
  bool stationary_ = true;
  double lastMovedMs_ = 0.0;
  bool hasPendingMove_ = false;
  double pendingLat_ = 0.0;
  double pendingLon_ = 0.0;
  double pendingTimeMs_ = 0.0;
  double pendingAccM_ = 0.0;
  double pendingBearingDeg_ = 0.0;
  bool hasLastTeleport_ = false;
  double lastTpLat_ = 0.0;
  double lastTpLon_ = 0.0;
  double lastTpTimeMs_ = 0.0;
  double lastTpAccM_ = 0.0;
  double imuLinAccelEma_ = 0.0;
  double imuGyroEma_ = 0.0;
  double lastImuMs_ = -1e12;
  int imuStillSamples_ = 0;
  // 3.1.3: Smoothed speed persistence (prevents 0 km/h drop-outs between moveThreshM commits) & stale-fix auto-wake
  double heldSpeedMs_ = 0.0;
  double heldSpeedAgeSec_ = 0.0;
  int lowDopplerStreak_ = 0;
  double lastAutoWakeMs_ = 0.0;
  // 3.0.8: Built-in test route simulator state (runs cleanly through onGeoFix without hardware GPS)
  bool simulating_ = false;
  double simDistM_ = 0.0;
  double simSpeedMs_ = 8.0;
  double simTickAccum_ = 0.0;
  double simClockMs_ = 0.0;
  std::function<std::pair<double, double>(double x, double z)> simLatLonFromWorld_;
  std::shared_ptr<bool> alive_ = std::make_shared<bool>(true);
};

// --- Local storage + JSON serialization (also used by net::ProgressSync) ---

inline constexpr const char* GPS_CONFIG_KEY = "fahrsim.gpsConfig.v1";
inline constexpr const char* GPS_TRACKS_KEY = "fahrsim.gpsTracks.v1";

GpsTrackerConfig loadGpsConfig();
void saveGpsConfig(const GpsTrackerConfig& cfg);

Json gpsTrackToJson(const GpsTrackRecord& rec, bool compactForSync = false);
std::optional<GpsTrackRecord> gpsTrackFromJson(const Json& j);

std::vector<GpsTrackRecord> loadGpsTracks();
void saveGpsTrack(const GpsTrackRecord& rec);
void deleteGpsTrack(const std::string& id);
/** 3.0.6: Monotonic revision bumped whenever saved GPS tracks change (for fast UI/coverage cache invalidation). */
uint64_t gpsTracksRevision();

}  // namespace fs
