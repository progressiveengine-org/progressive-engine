// LINK: geo core platform
// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Unit tests for DriveSim 3.0.3 GPX 1.1 serializer/parser and RealWorldNavigator
 * (continuous sub-second GPS watch, 3D phone orientation & accelerometer IMU logging,
 * turn-by-turn guidance, off-route detection, live route swap, and GPX+IMU export).
 *
 *   tools/t.sh gpx_tracker_test
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "geo/gpx.h"
#include "geo/gpstracker.h"
#include "platform/native/maps_native.h"
#include "platform/native/native.h"
#include "platform/native/sensors_native.h"
#include "platform/plat.h"

using namespace fs;

namespace {

int failures = 0;
void check(bool ok, const std::string& msg) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", msg.c_str());
    ++failures;
  }
}

}  // namespace

int main() {
  plat::native::manualClock(true);
  plat::localStorage().removeItem(GPS_CONFIG_KEY);
  plat::localStorage().removeItem(GPS_TRACKS_KEY);

  std::printf("  1. GPX 1.1 serialization & parsing with waypoints, trackpoints & IMU telemetry\n");
  {
    GpxDocument doc;
    doc.name = "Baunatal <Test> & Ride";
    doc.desc = "Cycle test";
    doc.timeMs = 1766400000000.0;

    GpxWaypoint wp;
    wp.lat = 51.2561;
    wp.lon = 9.4182;
    wp.ele = 212.5;
    wp.hasEle = true;
    wp.name = "Start & Home";
    doc.waypoints.push_back(wp);

    GpxTrack trk;
    trk.name = "Day 1";
    trk.type = "bicycle";
    GpxTrackPoint p1;
    p1.lat = 51.2561;
    p1.lon = 9.4182;
    p1.ele = 212.5;
    p1.hasEle = true;
    p1.timeMs = 1766400001000.0;
    p1.accuracy = 4.2;
    p1.speedMs = 5.4;
    p1.hasSpeed = true;
    p1.headingDeg = 90.0;
    p1.hasHeading = true;
    p1.hasImu = true;
    p1.ax = 0.2;
    p1.ay = 0.1;
    p1.az = 9.81;
    p1.pitchDeg = 14.5;
    p1.rollDeg = -2.3;
    p1.yawDeg = 88.0;
    trk.points.push_back(p1);

    plat::ImuSample s;
    s.tMs = 1766400001020.0;
    s.ax = 0.25;
    s.ay = -0.1;
    s.az = 9.82;
    s.hasAccel = true;
    s.pitchDeg = 14.8;
    s.rollDeg = -2.1;
    s.yawDeg = 88.2;
    s.hasOrientation = true;
    trk.imuLog.push_back(s);
    doc.tracks.push_back(trk);

    const std::string xml = serializeGpx(doc);
    check(xml.find("<gpx version=\"1.1\"") != std::string::npos, "GPX 1.1 header present");
    check(xml.find("&lt;Test&gt; &amp; Ride") != std::string::npos, "XML special characters escaped");
    check(xml.find("<drivesim:attitude") != std::string::npos, "3D attitude extension emitted");
    check(xml.find("<drivesim:imuLog") != std::string::npos, "high-rate IMU log extension emitted");

    const GpxDocument parsed = parseGpx(xml);
    check(parsed.waypoints.size() == 1 && parsed.waypoints[0].name == "Start & Home", "waypoint parsed back");
    check(parsed.tracks.size() == 1 && parsed.tracks[0].points.size() == 1, "trackpoint parsed back");
    check(std::fabs(parsed.tracks[0].points[0].lat - 51.2561) < 1e-6, "latitude preserved");
    check(parsed.tracks[0].points[0].hasEle && std::fabs(parsed.tracks[0].points[0].ele - 212.5) < 0.1, "elevation preserved");
    check(gpxFileName("Baunatal / Day 1!") == "baunatal-day-1.gpx", "gpxFileName sanitizes cleanly");
  }

  std::printf("  2. RealWorldNavigator continuous GPS watch + 50Hz 3D IMU + guidance + off-route\n");
  {
    plat::native::setGeolocation(plat::GeoCoords{51.2500, 9.4000, 3.0});
    plat::native::setImuAvailable(true);

    // Simple L-shaped route: north 200 m (0,0 -> 0,-200), then right turn east 200 m (0,-200 -> 200,-200)
    const std::vector<double> route = {0.0, 0.0, 0.0, -200.0, 200.0, -200.0};
    auto worldFromLL = [](double lat, double lon) -> std::pair<double, double> {
      const double x = (lon - 9.4000) * 69600.0;
      const double z = -(lat - 51.2500) * 111320.0;
      return {x, z};
    };

    GpsTrackerConfig cfg;
    cfg.pollIntervalMs = 0;  // continuous maximum precision
    cfg.minDistanceM = 0.0;
    cfg.maxAccuracyM = 30.0;
    cfg.highAccuracy = true;
    cfg.logImu = true;
    cfg.imuRateHz = 50;
    cfg.autoRecalcOffRouteM = 35.0;
    cfg.voiceGuidance = true;

    int spokenCount = 0;
    std::string lastSpokenTurn;
    int offRouteCalls = 0;

    RealWorldNavigator nav;
    LiveNavCallbacks cbs;
    cbs.worldFromLatLon = worldFromLL;
    cbs.onSpeak = [&](const std::string& turn, double) {
      spokenCount++;
      lastSpokenTurn = turn;
    };
    cbs.onAutoRecalc = [&](double, double, double) { offRouteCalls++; };

    check(nav.start(cfg, route, "bicycle", "Morning Ride", "plan_1", 0, std::move(cbs)), "navigator starts");
    check(plat::native::isKeepScreenOn(), "starting GPS navigation enables Wake Lock (keepScreenOn)");

    // Emit 3D phone orientation + accelerometer samples
    for (int i = 0; i < 10; ++i) {
      plat::ImuSample s;
      s.tMs = 1766400100000.0 + i * 20.0;
      s.ax = 0.1 * i;
      s.ay = 0.0;
      s.az = 9.81;
      s.hasAccel = true;
      s.gx = 0.02;
      s.gy = -0.01;
      s.gz = 0.05;
      s.hasGyro = true;
      s.pitchDeg = 22.0;
      s.rollDeg = -4.5;
      s.yawDeg = 12.0 + i;
      s.hasOrientation = true;
      plat::native::emitImu(s);
    }
    check(nav.state().hasImu && nav.state().imuSamplesLogged == 10, "IMU samples logged continuously");
    check(std::fabs(nav.state().pitchDeg - 22.0) < 0.1 && std::fabs(nav.state().rollDeg + 4.5) < 0.1,
          "3D smartphone pitch/roll orientation captured");
    check(nav.state().accelG > 0.9 && nav.state().accelG < 1.2, "accelerometer magnitude in g computed");

    // Move along first leg toward the right turn at (0, -200)
    auto emitWorld = [&](double wx, double wz, double tMs, double speedMs) {
      plat::GeoCoords c;
      c.latitude = 51.2500 - wz / 111320.0;
      c.longitude = 9.4000 + wx / 69600.0;
      c.accuracy = 4.0;
      c.speed = speedMs;
      c.hasSpeed = true;
      c.timestampMs = tMs;
      plat::native::emitWatchPosition(c);
    };

    emitWorld(0.0, -10.0, 1766400101000.0, 5.0);
    emitWorld(0.0, -100.0, 1766400119000.0, 5.0);
    nav.step(1.0);
    check(nav.state().hasFix && nav.state().gpsPointsLogged >= 2, "GPS fixes recorded");
    check(nav.state().distanceDoneM > 80.0, "distance done accumulated");
    check(nav.state().nextTurnKind == "right", "upcoming 90-deg right turn detected (" + nav.state().nextTurnKind + ")");
    check(spokenCount >= 1 && lastSpokenTurn == "right", "voice guidance announced upcoming right turn");

    // Drift 60 m off route -> triggers off-route & auto-recalc callback
    emitWorld(-60.0, -100.0, 1766400130000.0, 5.0);
    check(nav.state().offRoute && nav.state().offRouteM > 50.0, "off-route detected accurately");
    check(offRouteCalls == 1, "auto-recalc callback triggered when exceeding threshold");

    // Swap active route mid-trip without stopping recording
    nav.updateActiveRoute({-60.0, -100.0, -60.0, -200.0}, "plan_1", 0);
    check(!nav.state().offRoute, "updateActiveRoute seamlessly re-locks onto new recalculated route");

    // Pause unique-street counting mid-trip ("Don't count further"): navigation continues, but new fixes are uncounted
    const size_t countedPtsBeforePause = nav.countedWorldLine().size();
    nav.setCountingUnique(false);
    check(!nav.state().countingUnique, "setCountingUnique(false) pauses unique-street counting");
    emitWorld(-60.0, -160.0, 1766400145000.0, 5.0);
    emitWorld(-60.0, -200.0, 1766400155000.0, 5.0);
    check(nav.state().hasFix && nav.state().distanceLeftM < 15.0,
          "live guidance continues accurately while unique counting is paused");
    check(nav.countedWorldLine().size() <= countedPtsBeforePause + 2,
          "uncounted fixes are not added to countedWorldLine");
    check(nav.uncountedWorldLine().size() >= 4,
          "uncounted fixes are stored separately in uncountedWorldLine");

    // Stop, save to localStorage, and export to GPX
    auto rec = nav.stop(true);
    check(!plat::native::isKeepScreenOn(), "stopping GPS navigation releases Wake Lock");
    check(rec.has_value(), "stop returns finalized GpsTrackRecord");
    if (rec) {
      check(rec->countForUnique, "mixed track keeps countForUnique=true for its earlier counted segment");
      check(!rec->points.empty() && rec->points.front().counted && !rec->points.back().counted,
            "points before pause remain counted=true while points after pause are marked counted=false");
      check(rec->imuLog.size() == 10, "finalized record preserves full IMU log in memory");
      const GpxDocument gpx = RealWorldNavigator::toGpx(*rec);
      const std::string xml = serializeGpx(gpx);
      check(xml.find("<drivesim:imuLog") != std::string::npos, "exported GPX includes full IMU log");
      // 3.0.5: Import external GPX directly as a counted driven track
      auto imported = RealWorldNavigator::fromGpx(parseGpx(xml), "External Ride", "ebike");
      check(imported.has_value() && imported->countForUnique && imported->points.size() == rec->points.size() &&
                imported->points.back().counted,
            "RealWorldNavigator::fromGpx imports external GPX as a counted track for unique streets");
      const std::vector<GpsTrackRecord> stored = loadGpsTracks();
      check(stored.size() == 1 && stored[0].id == rec->id &&
                !stored[0].points.empty() && stored[0].points.front().counted && !stored[0].points.back().counted,
            "track persisted to localStorage with per-point counted flags preserved");
      deleteGpsTrack(rec->id);
      check(loadGpsTracks().empty(), "deleteGpsTrack deletes persisted track");
    }

    // 3.0.5: Auto-pause, retroactive uncount rollback, and full-trip return-home time budget alert
    {
      GpsTrackerConfig bcfg;
      bcfg.autoPause = true;
      bcfg.autoPauseSpeedKmh = 2.0;
      bcfg.tripTimeBudgetSec = 9000.0;  // 2.5 h total including return home
      bcfg.returnBufferSec = 600.0;     // 10 min safety margin
      bcfg.voiceGuidance = true;
      int returnSpoken = 0;
      RealWorldNavigator bnav;
      LiveNavCallbacks bcbs;
      bcbs.worldFromLatLon = worldFromLL;
      bcbs.onSpeak = [&](const std::string& kind, double) {
        if (kind == "return_home") returnSpoken++;
      };
      bnav.setHomeTarget(true, 0.0, 0.0, 25.0);  // Home at origin, 25 km/h e-bike
      bnav.start(bcfg, {}, "ebike", "Chill 2.5h", "", -1, std::move(bcbs));

      // Move 10 km away from Home -> ~12.8 km road return -> ~34 min return ETA
      emitWorld(1000.0, 0.0, 1766401000000.0, 7.0);
      emitWorld(5000.0, 0.0, 1766401600000.0, 7.0);
      emitWorld(10000.0, 0.0, 1766402300000.0, 7.0);
      // Retroactively uncount last 5 minutes (300 s) -> last point becomes uncounted, earlier points stay counted
      const int rb = bnav.uncountLastSeconds(300.0);
      check(rb == 1, "uncountLastSeconds retroactively uncounts fixes within the rollback window");

      // Stand still for 5 s -> auto-pause engages
      emitWorld(10000.0, 0.0, 1766402305000.0, 0.1);
      for (int s = 0; s < 6; ++s) bnav.step(1.0);
      check(bnav.state().autoPaused, "auto-pause triggers when stopped below speed threshold");

      // Advance time until remaining budget (9000 - elapsed) <= etaHome (~2048 s) + 600 s buffer (~6400 s elapsed)
      for (int s = 0; s < 6500; ++s) bnav.step(1.0);
      check(bnav.state().returnHomeAlert && bnav.state().etaHomeSec > 1500.0 && returnSpoken >= 1,
            "return-home alert fires in time to return Home within the 2.5 h total trip budget");
      bnav.stop(false);
    }

    // 3.0.6: Live Adaptive Pace Monitor (56 km in 2.5 h) — ahead/behind/unreachable + terrain & segment learning
    {
      RiderPaceProfile prof = RiderPaceProfile::makeDefault("ebike", 25.0);
      for (int i = 0; i < 20; ++i) prof.observe(40.0, 40.0 / (22.0 / 3.6), 0.0, 1);    // flat 22 km/h
      for (int i = 0; i < 15; ++i) prof.observe(30.0, 30.0 / (11.5 / 3.6), 0.06, 1);   // 6% uphill 11.5 km/h
      for (int i = 0; i < 15; ++i) prof.observe(40.0, 40.0 / (32.0 / 3.6), -0.05, 0);  // -5% downhill paved 32 km/h
      for (int i = 0; i < 15; ++i) prof.observe(30.0, 30.0 / (15.0 / 3.6), 0.0, 2);    // farm track 15 km/h
      const double vUp = prof.predictSpeedMs(0.06, 1);
      const double vFlat = prof.predictSpeedMs(0.0, 1);
      const double vDown = prof.predictSpeedMs(-0.05, 0);
      const double vRough = prof.predictSpeedMs(0.0, 2);
      check(vUp < vFlat && vFlat < vDown && vRough < vFlat,
            "RiderPaceProfile learns distinct speeds for uphill, flat, downhill, and rough/farm segments");

      // 56 km route in 2.5 h (9000 s) with hilly segments ahead
      std::vector<double> route56k;
      std::vector<RouteSegmentProfile> segs56k;
      for (int k = 0; k <= 56; ++k) {
        route56k.push_back(static_cast<double>(k) * 1000.0);
        route56k.push_back(0.0);
      }
      for (int k = 0; k < 56; ++k) {
        RouteSegmentProfile sp;
        sp.lengthM = 1000.0;
        // First 10 km flat paved, middle 26 km hilly +5% climbs on local/rough roads, last 20 km gentle descent
        if (k < 10) {
          sp.grade = 0.0;
          sp.roadBucket = 0;
        } else if (k < 36) {
          sp.grade = 0.05;
          sp.roadBucket = (k % 2 == 0) ? 2 : 1;
        } else {
          sp.grade = -0.03;
          sp.roadBucket = 0;
        }
        segs56k.push_back(sp);
      }

      GpsTrackerConfig pcfg;
      pcfg.tripTimeBudgetSec = 9000.0;  // 2.5 h
      pcfg.paceAlerts = true;
      pcfg.autoPaceAdjust = true;
      pcfg.paceBehindThresholdMin = 5.0;
      pcfg.voiceGuidance = true;
      pcfg.autoPause = false;

      int spokeAhead = 0, spokeUnreachable = 0, spokeAdjusted = 0, autoAdjustCalls = 0;
      RealWorldNavigator pnav;
      LiveNavCallbacks pcbs;
      pcbs.worldFromLatLon = worldFromLL;
      pcbs.onSpeak = [&](const std::string& kind, double) {
        if (kind == "pace_ahead") spokeAhead++;
        else if (kind == "pace_unreachable") spokeUnreachable++;
        else if (kind == "pace_adjusted") spokeAdjusted++;
      };
      pcbs.onPaceAutoAdjust = [&](const LiveNavState&) { autoAdjustCalls++; };
      pnav.setHomeTarget(true, 56000.0, 0.0, 25.0);
      pnav.start(pcfg, route56k, "ebike", "56 km 2.5h Tour", "", -1, std::move(pcbs));
      pnav.setRouteProfile(segs56k, 9000.0);

      // Phase 1: Brisk pace (~32 km/h over first 8 km -> only ~900 s elapsed) -> ahead of schedule!
      double tMs = 1766500000000.0;
      for (int step = 0; step <= 80; ++step) {
        const double x = static_cast<double>(step) * 100.0;
        const double dt = 11.25;  // 100 m in 11.25 s = 32 km/h
        emitWorld(x, 0.0, tMs, 32.0 / 3.6);
        tMs += dt * 1000.0;
        for (int s = 0; s < 11; ++s) pnav.step(1.0);
      }
      check(pnav.state().paceActive && pnav.state().paceStatus == "ahead" &&
                pnav.state().paceDeltaSec > 300.0 && spokeAhead >= 1,
            "brisk pace on 56 km / 2.5 h route triggers ahead-of-schedule status and voice notification");

      // Phase 2: Slow climbing pace (~11 km/h on uphill section + heavy delay) -> unreachable -> auto-adjust fires!
      for (int step = 81; step <= 130; ++step) {
        const double x = static_cast<double>(step) * 100.0;
        const double dt = 32.0;  // 100 m in 32 s = 11.25 km/h on +5% climb
        emitWorld(x, 0.0, tMs, 11.25 / 3.6);
        tMs += dt * 1000.0;
        for (int s = 0; s < 32; ++s) pnav.step(1.0);
      }
      // Advance elapsed time to simulate prolonged delay (total ~3200 s elapsed with ~43 km + climbs left)
      for (int s = 0; s < 700; ++s) pnav.step(1.0);
      check(pnav.state().paceStatus == "unreachable" && pnav.state().paceAdjustRecommended &&
                pnav.state().paceDeltaSec < -600.0 && pnav.state().remainClimbM > 500.0 &&
                spokeUnreachable >= 1 && autoAdjustCalls == 1,
            "falling irrecoverably behind triggers unreachable status, voice alert, and smart onPaceAutoAdjust");

      pnav.notePaceRouteAdjusted(720.0);
      check(pnav.state().paceAdjustCount == 1 && spokeAdjusted == 1,
            "notePaceRouteAdjusted increments counter and announces saved minutes");
      pnav.stop(false);
    }

    // 2c. 3.0.6 Google-Maps-grade guidance: current road, speed limit, next-turn street name, and secondary "then" turn
    {
      // North 120 m on Hauptstrasse (50 km/h) -> Right (East) 80 m on Marktplatz (30 km/h) -> Left (North) 100 m on Parkweg (30 km/h)
      const std::vector<double> zRoute = {0.0, 0.0, 0.0, -120.0, 80.0, -120.0, 80.0, -220.0};
      std::vector<RouteSegmentProfile> zProf(3);
      zProf[0].lengthM = 120.0;
      zProf[0].streetName = "Hauptstrasse";
      zProf[0].maxSpeedKmh = 50.0;
      zProf[1].lengthM = 80.0;
      zProf[1].streetName = "Marktplatz";
      zProf[1].maxSpeedKmh = 30.0;
      zProf[2].lengthM = 100.0;
      zProf[2].streetName = "Parkweg";
      zProf[2].maxSpeedKmh = 30.0;

      GpsTrackerConfig zcfg;
      zcfg.voiceGuidance = false;
      RealWorldNavigator znav;
      LiveNavCallbacks zcbs;
      zcbs.worldFromLatLon = worldFromLL;
      znav.start(zcfg, zRoute, "car", "Guidance Metadata Test", "", -1, std::move(zcbs));
      znav.setRouteProfile(zProf, 120.0);
      emitWorld(0.0, -40.0, 1766510000000.0, 10.0);
      const LiveNavState zs = znav.state();
      check(zs.currentRoadName == "Hauptstrasse" && std::fabs(zs.currentSpeedLimitKmh - 50.0) < 1e-6 &&
                zs.nextTurnKind == "right" && zs.nextTurnRoadName == "Marktplatz" &&
                zs.thenTurnKind == "left" && !zs.thenTurnArrow.empty(),
            "updateGuidance reports current road, speed limit, next-turn street name, and immediate secondary turn");
      znav.stop(false);
    }

    // 2d. 3.0.8: GPS teleport / jump anomalies must NOT count toward distanceDoneM or unique-street polylines
    {
      GpsTrackerConfig tcfg;
      tcfg.voiceGuidance = false;
      tcfg.maxAccuracyM = 0.0;
      tcfg.countForUnique = true;
      RealWorldNavigator tnav;
      LiveNavCallbacks tcbs;
      tcbs.worldFromLatLon = worldFromLL;
      tnav.start(tcfg, {}, "bicycle", "Teleport Filter Test", "", -1, std::move(tcbs));

      // Normal cycling: 0 -> 100 m in 20 s (~5 m/s = 18 km/h)
      emitWorld(0.0, 0.0, 1766520000000.0, 5.0);
      emitWorld(100.0, 0.0, 1766520020000.0, 5.0);
      const double distBeforeJump = tnav.state().distanceDoneM;
      check(distBeforeJump > 90.0 && distBeforeJump < 115.0 && tnav.state().teleportsIgnored == 0,
            "normal cycling distance accumulated cleanly before GPS jump");

      // Sudden 1200 m GPS teleport in 1 second (1200 m/s!) — MUST NOT add to distanceDoneM or connect line!
      emitWorld(1300.0, 0.0, 1766520021000.0, 0.0);
      check(std::fabs(tnav.state().distanceDoneM - distBeforeJump) < 0.01 && tnav.state().teleportsIgnored == 1,
            "sudden GPS teleport jump is rejected from travelled distance and counted in teleportsIgnored");

      // Resume normal cycling after teleport: 1300 -> 1350 m in 10 s (~5 m/s) -> confirms genuine relocation,
      // inserts a NaN polyline break so no straight jump line connects 100 -> 1350 m, and adds ONLY ~50 m.
      emitWorld(1350.0, 0.0, 1766520031000.0, 5.0);
      bool hasNanBreak = false;
      for (double v : tnav.recordedWorldLine()) {
        if (!std::isfinite(v)) {
          hasNanBreak = true;
          break;
        }
      }
      check(hasNanBreak, "GPS teleport inserts NaN polyline break so no straight jump line is drawn or credited");
      check(tnav.state().distanceDoneM > distBeforeJump + 40.0 && tnav.state().distanceDoneM < distBeforeJump + 65.0,
            "normal movement resumes cleanly after GPS teleport without retroactively adding jump distance");
      tnav.stop(false);
    }

    // 2e. 3.0.8: Built-in simulated test route runs smoothly through Live Navigator without hardware GPS
    {
      const std::vector<double> simRoute = {0.0, 0.0, 0.0, -150.0, 150.0, -150.0, 150.0, 0.0};
      GpsTrackerConfig scfg;
      scfg.voiceGuidance = false;
      RealWorldNavigator snav;
      LiveNavCallbacks scbs;
      scbs.worldFromLatLon = worldFromLL;
      auto llFromW = [](double wx, double wz) -> std::pair<double, double> {
        return {51.2500 - wz / 111320.0, 9.4000 + wx / 69600.0};
      };
      const bool ok = snav.startTestSimulation(scfg, simRoute, "car", "Demo Loop", std::move(scbs), llFromW, 36.0);
      check(ok && snav.state().active && snav.state().simulating && snav.state().hasFix && !snav.state().countingUnique,
            "startTestSimulation initializes immediately with simulating=true, hasFix=true, and countingUnique=false");
      // 3.0.9: Hardware IMU remains live during simulated test routes too.
      plat::ImuSample simImu;
      simImu.hasAccel = true;
      simImu.ax = 1.2;
      simImu.ay = -0.5;
      simImu.az = 9.7;
      simImu.hasOrientation = true;
      simImu.pitchDeg = 8.5;
      simImu.rollDeg = -3.2;
      simImu.yawDeg = 142.0;
      plat::native::emitImu(simImu);
      check(snav.state().hasImu && snav.state().imuSamplesLogged >= 1 && snav.state().accelG > 0.9 &&
                std::fabs(snav.state().pitchDeg - 8.5) < 0.01,
            "3.0.9 live hardware accelerometer & 3D orientation update during simulated test route");
      for (int i = 0; i < 40; ++i) snav.step(0.25);  // 10 seconds at ~10 m/s -> ~100 m along first leg
      check(snav.state().distanceDoneM > 60.0 && snav.state().speedKmh > 15.0 && snav.state().nextTurnKind == "right",
            "simulated test route advances smoothly along route with live speed and upcoming turn guidance");
      snav.stop(true);
      check(!snav.state().active && !snav.state().simulating, "stopping simulated test route clears simulating flag cleanly");
    }

    // 2f. 3.1.1: Phone sitting motionless on a desk — indoor GPS multipath drift & jump-out/snap-back teleports
    // MUST accumulate 0.0 m distance, stay auto-paused, and never credit phantom street segments.
    {
      GpsTrackerConfig dcfg;
      dcfg.voiceGuidance = false;
      dcfg.maxAccuracyM = 60.0;
      dcfg.autoPause = true;
      dcfg.autoPauseSpeedKmh = 2.0;
      dcfg.countForUnique = true;
      RealWorldNavigator dnav;
      LiveNavCallbacks dcbs;
      dcbs.worldFromLatLon = worldFromLL;
      dnav.start(dcfg, {}, "car", "Desk Stationary Test", "", -1, std::move(dcbs));

      const double t0 = 1766600000000.0;
      // Emit calm desk IMU samples (phone resting flat on table)
      for (int i = 0; i < 6; ++i) {
        plat::ImuSample s;
        s.tMs = t0 + i * 50.0;
        s.hasAccel = true;
        s.ax = 0.02;
        s.ay = -0.01;
        s.az = 9.81;
        s.hasLinearAccel = true;
        s.lax = 0.01;
        s.lay = 0.01;
        s.laz = 0.01;
        s.hasGyro = true;
        s.gx = 0.0;
        s.gy = 0.0;
        s.gz = 0.0;
        plat::native::emitImu(s);
      }

      auto emitRaw = [&](double wx, double wz, double tMs, double accM, bool hasSpd, double spdMs) {
        plat::GeoCoords c;
        c.latitude = 51.2500 - wz / 111320.0;
        c.longitude = 9.4000 + wx / 69600.0;
        c.accuracy = accM;
        c.hasSpeed = hasSpd;
        c.speed = spdMs;
        c.timestampMs = tMs;
        plat::native::emitWatchPosition(c);
      };

      // Initial desk lock at origin
      emitRaw(0.0, 0.0, t0, 14.0, false, 0.0);
      // 30 seconds of indoor multipath jitter (4..22 m wander, both with missing speed and 0.1 m/s Doppler)
      const double jitter[10][2] = {
          {8.0, 4.0}, {-11.0, 6.0}, {15.0, -9.0}, {-6.0, -14.0}, {19.0, 8.0},
          {-16.0, 12.0}, {10.0, -18.0}, {-12.0, 5.0}, {4.0, 9.0}, {-3.0, -4.0},
      };
      for (int i = 0; i < 10; ++i) {
        emitRaw(jitter[i][0], jitter[i][1], t0 + (i + 1) * 1000.0, 15.0 + (i % 4) * 5.0, (i % 2) == 0, 0.15);
        dnav.step(1.0);
      }
      // Sudden 65 m indoor spike in 1 s followed 3 s later by snap-back to desk!
      emitRaw(65.0, 10.0, t0 + 11000.0, 20.0, false, 0.0);
      dnav.step(1.0);
      emitRaw(2.0, -1.0, t0 + 14000.0, 12.0, true, 0.0);
      dnav.step(3.0);
      // Sudden 380 m cell-tower jump in 2 s followed 4 s later by snap-back to desk!
      emitRaw(-380.0, 40.0, t0 + 16000.0, 35.0, false, 0.0);
      dnav.step(2.0);
      emitRaw(-1.0, 2.0, t0 + 20000.0, 12.0, false, 0.0);
      dnav.step(4.0);

      check(dnav.state().distanceDoneM < 0.01,
            "3.1.1 phone sitting on desk accumulates 0.0 m across indoor drift and teleport-return spikes (got " +
                std::to_string(dnav.state().distanceDoneM) + " m)");
      check(dnav.state().teleportsIgnored >= 2, "3.1.1 desk teleport spikes are rejected and counted in teleportsIgnored");
      check(dnav.state().autoPaused, "3.1.1 desk jitter never falsely unpauses auto-pause");
      check(dnav.countedWorldLine().size() <= 2,
            "3.1.1 desk jitter and teleports add zero phantom movement segments to countedWorldLine");

      // Now genuinely start driving north at 10 m/s -> distance must start accumulating accurately!
      emitRaw(0.0, -25.0, t0 + 24000.0, 5.0, true, 10.0);
      emitRaw(0.0, -65.0, t0 + 28000.0, 5.0, true, 10.0);
      check(dnav.state().distanceDoneM > 55.0 && dnav.state().distanceDoneM < 75.0 && !dnav.state().autoPaused,
            "3.1.1 genuine departure after desk stillness accumulates accurate distance and resumes moving state");
      dnav.stop(false);
    }

    // 2g. 3.1.2: Mid-trip transport switch (Car -> Bicycle) updates transport, record, pace profile, and ETA cleanly
    {
      RealWorldNavigator tnav;
      LiveNavCallbacks tcbs;
      tcbs.worldFromLatLon = worldFromLL;
      const std::vector<double> routeLine = {0.0, 0.0, 0.0, -1000.0};
      GpsTrackerConfig tcfg;
      tcfg.pollIntervalMs = 500;
      tcfg.logImu = false;
      tcfg.voiceGuidance = false;
      tcfg.tripTimeBudgetSec = 3600.0;
      const bool started = tnav.start(tcfg, routeLine, "car", "Car-to-Bike Switch Test", "", -1, std::move(tcbs));
      check(started && tnav.state().transport == "car", "3.1.2 mid-trip transport test starts in car mode");

      plat::GeoCoords c0;
      c0.latitude = 51.2500;
      c0.longitude = 9.4000;
      c0.accuracy = 4.0;
      c0.timestampMs = 1766600000000.0;
      plat::native::emitWatchPosition(c0);
      const double carEta = tnav.state().etaSec;

      tnav.setTransport("bicycle", 16.0);
      const auto snap = tnav.currentRecordSnapshot();
      check(tnav.state().transport == "bicycle" && tnav.paceProfile().transport == "bicycle" &&
                snap.has_value() && snap->transport == "bicycle",
            "3.1.2 setTransport switches active navigator, pace profile, and track record to bicycle");
      check(tnav.state().etaSec > carEta * 1.4,
            "3.1.2 switching Car -> Bicycle recalculates remaining ETA for slower bicycle speed");
      tnav.stop(false);
    }

    // 2h. 3.1.3: Continuous speed persistence (never drops to 0 km/h while moving), GPS freshness timer,
    // and NO phantom NaN break in countedWorldLine when a single teleport spike is rejected!
    {
      GpsTrackerConfig c313;
      c313.pollIntervalMs = 200;
      c313.minDistanceM = 1.0;
      c313.maxAccuracyM = 50.0;
      c313.logImu = false;
      c313.voiceGuidance = false;
      c313.autoPause = true;
      c313.countForUnique = true;
      RealWorldNavigator nav313;
      LiveNavCallbacks cb313;
      cb313.worldFromLatLon = worldFromLL;
      nav313.start(c313, {}, "car", "v3.1.3 Speed & Freshness Test", "", -1, std::move(cb313));

      const double tBase = plat::dateMs();
      auto emitFix = [&](double wx, double wz, double dtSec, bool hasSpd, double spdMs) {
        plat::GeoCoords g;
        g.latitude = 51.2500 - wz / 111320.0;
        g.longitude = 9.4000 + wx / 69600.0;
        g.accuracy = 5.0;
        g.hasSpeed = hasSpd;
        g.speed = spdMs;
        g.timestampMs = tBase + dtSec * 1000.0;
        plat::native::emitWatchPosition(g);
      };

      // Move steadily north at 10 m/s (36 km/h) with intermediate sub-second steps and occasional missing Doppler speed
      emitFix(0.0, 0.0, 0.0, true, 10.0);
      nav313.step(0.5);
      emitFix(0.0, -10.0, 1.0, false, 0.0);
      nav313.step(0.5);
      const double spdMid1 = nav313.state().speedKmh;
      nav313.step(0.5);
      emitFix(0.0, -20.0, 2.0, true, 10.0);
      nav313.step(1.0);
      const double spdMid2 = nav313.state().speedKmh;
      check(spdMid1 > 20.0 && spdMid2 > 20.0,
            "3.1.3 speed stays continuous while moving instead of dropping to 0 km/h between fixes (got " +
                std::to_string(spdMid1) + " / " + std::to_string(spdMid2) + " km/h)");

      // Single-tick 480 m teleport spike while moving must be rejected WITHOUT tearing a NaN break into the path!
      emitFix(480.0, -20.0, 3.0, false, 0.0);
      nav313.step(0.5);
      emitFix(0.0, -35.0, 3.5, true, 10.0);
      nav313.step(0.5);
      const std::vector<double> line313 = nav313.countedWorldLine();
      bool hasNanBreak = false;
      for (double v : line313) {
        if (!std::isfinite(v)) hasNanBreak = true;
      }
      check(nav313.state().teleportsIgnored >= 1 && !hasNanBreak && line313.size() >= 6,
            "3.1.3 single rejected teleport spike does not insert phantom NaN break into continuous trail");

      // Freshness timer: right after fix -> fresh (~0-1 s); after 16 s of no fixes -> stale & speed decays cleanly to 0
      check(nav313.state().fixAgeSec < 2.0 && !nav313.state().fixStale,
            "3.1.3 GPS fix age starts fresh right after fix");
      for (int s = 0; s < 16; ++s) nav313.step(1.0);
      check(nav313.state().fixAgeSec >= 15.0 && nav313.state().fixStale,
            "3.1.3 GPS freshness timer flags stale fix after >= 15 s without updates");
      check(nav313.state().speedKmh < 0.1,
            "3.1.3 held speed decays smoothly to 0 km/h after stopping for > 6 s (got " +
                std::to_string(nav313.state().speedKmh) + ")");
      // Fresh fix arriving resets staleness immediately
      emitFix(0.0, -35.0, 20.0, true, 0.0);
      check(nav313.state().fixAgeSec < 0.5 && !nav313.state().fixStale,
            "3.1.3 arriving fresh fix resets fixAgeSec and clears fixStale");

      nav313.stop(false);
    }

    plat::native::clearGeolocation();
    plat::native::setImuAvailable(false);
  }

  std::printf("  3. GpsTrackerConfig persistence\n");
  {
    GpsTrackerConfig cfg;
    cfg.pollIntervalMs = 0;
    cfg.imuRateHz = 100;
    cfg.logImu = true;
    cfg.syncToAccount = false;
    cfg.paceAlerts = false;
    cfg.autoPaceAdjust = false;
    cfg.paceBehindThresholdMin = 8.0;
    saveGpsConfig(cfg);
    const GpsTrackerConfig back = loadGpsConfig();
    check(back.pollIntervalMs == 0 && back.imuRateHz == 100 && back.logImu && !back.syncToAccount &&
              !back.paceAlerts && !back.autoPaceAdjust && std::fabs(back.paceBehindThresholdMin - 8.0) < 1e-6,
          "GpsTrackerConfig roundtrips cleanly (including 3.0.6 pace settings)");
  }

  if (failures) {
    std::fprintf(stderr, "gpx_tracker_test: %d failed\n", failures);
    return 1;
  }
  std::printf("gpx_tracker_test: ok\n");
  return 0;
}
