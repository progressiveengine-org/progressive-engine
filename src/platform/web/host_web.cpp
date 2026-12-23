// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The browser's side of platform/frame.h, sensors.h and geolocation.h, and of
 * window.confirm and the bytes downloaded (ui/hud_parts.h) – library_host.js.
 */
#include <emscripten.h>

#include <cstdlib>
#include <functional>
#include <unordered_map>

#include "core/js.h"
#include "platform/frame.h"
#include "platform/geolocation.h"
#include "platform/sensors.h"

extern "C" {
int fsx_raf(int id);
void fsx_caf(int handle);
void fsx_debug(const char* text);
int fsx_orientation_known();
int fsx_orientation_asks();
void fsx_orientation_permission(int id);
int fsx_screen_orientation();
int fsx_set_screen_orientation(const char* mode);
int fsx_set_keep_screen_on(int on);
char* fsx_gamepads();
int fsx_has_geolocation();
void fsx_geolocate(int id, int high, double timeout, double maximumAge);
int fsx_geo_watch(int id, int high, double timeout, double maximumAge);
void fsx_geo_clear_watch(int nativeId);
void fsx_geo_query_perm(int id);
void fsx_geo_request_perm(int id);
int fsx_has_imu();
int fsx_imu_start(int id, int rateHz);
void fsx_imu_stop(int id);
int fsx_confirm(const char* text);
double fsx_downloaded();
}

namespace fs::plat {

namespace {

int nextId = 1;

struct Frame {
  std::function<void(double)> fn;
  int handle = 0;
};
std::unordered_map<int, Frame>& frames() {
  static std::unordered_map<int, Frame> m;
  return m;
}

std::unordered_map<int, Resolver<std::string>>& texts() {
  static std::unordered_map<int, Resolver<std::string>> m;
  return m;
}

struct GeoAsk {
  std::function<void(const GeoPosition&)> ok;
  std::function<void(const GeoError&)> fail;
  int nativeWatch = 0;
};
std::unordered_map<int, GeoAsk>& geoAsks() {
  static std::unordered_map<int, GeoAsk> m;
  return m;
}
std::unordered_map<int, GeoAsk>& geoWatches() {
  static std::unordered_map<int, GeoAsk> m;
  return m;
}
std::unordered_map<int, std::function<void(const std::string&)>>& geoPermAsks() {
  static std::unordered_map<int, std::function<void(const std::string&)>> m;
  return m;
}
std::unordered_map<int, std::function<void(const ImuSample&)>>& imuSubs() {
  static std::unordered_map<int, std::function<void(const ImuSample&)>> m;
  return m;
}

}  // namespace

int requestAnimationFrame(std::function<void(double now)> fn) {
  const int id = nextId++;
  Frame& f = frames()[id];
  f.fn = std::move(fn);
  f.handle = fsx_raf(id);
  return id;
}

void cancelAnimationFrame(int id) {
  auto it = frames().find(id);
  if (it == frames().end()) return;
  fsx_caf(it->second.handle);
  frames().erase(it);
}

void debug(const std::string& text) { fsx_debug(text.c_str()); }

bool isTrusted(const dom::Event& e) { return e.isTrusted; }

bool hasDeviceOrientation() { return fsx_orientation_known() != 0; }

bool deviceOrientationAsks() { return fsx_orientation_asks() != 0; }

Task<std::string> requestDeviceOrientationPermission() {
  const int id = nextId++;
  Resolver<std::string> r;
  texts().emplace(id, r);
  fsx_orientation_permission(id);
  return r.task();
}

int screenOrientationDeg() {
  const int r = ((fsx_screen_orientation() % 360) + 360) % 360;
  return ((r + 45) / 90 * 90) % 360;
}

bool setScreenOrientation(const std::string& mode) {
  return fsx_set_screen_orientation(mode.c_str()) != 0;
}

bool setKeepScreenOn(bool on) {
  return fsx_set_keep_screen_on(on ? 1 : 0) != 0;
}

std::vector<GamepadState> getGamepads() {
  std::vector<GamepadState> out;
  char* raw = fsx_gamepads();
  const std::string text = raw ? raw : "";
  std::free(raw);
  for (const std::string& line : split(text, "\n")) {
    if (line.empty()) continue;
    const std::vector<std::string> f = split(line, "\t");
    if (f.size() < 5) continue;
    GamepadState g;
    g.index = static_cast<int>(jsNumber(f[0]));
    g.id = f[1];
    g.mapping = f[2];
    if (!f[3].empty())
      for (const std::string& a : split(f[3], ",")) g.axes.push_back(jsNumber(a));
    if (!f[4].empty())
      for (const std::string& b : split(f[4], ",")) {
        const size_t colon = b.find(':');
        GamepadButton btn;
        btn.pressed = b.substr(0, colon) == "1";
        btn.value = colon == std::string::npos ? 0 : jsNumber(b.substr(colon + 1));
        g.buttons.push_back(btn);
      }
    out.push_back(std::move(g));
  }
  return out;
}

const Geolocation* geolocation() {
  if (!fsx_has_geolocation()) return nullptr;
  static Geolocation g{
      [](std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions& o) {
        const int id = nextId++;
        geoAsks()[id] = GeoAsk{std::move(ok), std::move(fail), 0};
        fsx_geolocate(id, o.enableHighAccuracy ? 1 : 0, o.timeout, o.maximumAge);
      },
      [](std::function<void(const GeoPosition&)> ok, std::function<void(const GeoError&)> fail, const GeoOptions& o) -> int {
        const int id = nextId++;
        geoWatches()[id] = GeoAsk{std::move(ok), std::move(fail), 0};
        const int nid = fsx_geo_watch(id, o.enableHighAccuracy ? 1 : 0, o.timeout, o.maximumAge);
        if (nid <= 0) {
          geoWatches().erase(id);
          return 0;
        }
        geoWatches()[id].nativeWatch = nid;
        return id;
      },
      [](int id) {
        auto it = geoWatches().find(id);
        if (it == geoWatches().end()) return;
        const int nid = it->second.nativeWatch;
        geoWatches().erase(it);
        fsx_geo_clear_watch(nid);
      },
      [](std::function<void(const std::string&)> done) {
        if (!done) return;
        const int id = nextId++;
        geoPermAsks()[id] = std::move(done);
        fsx_geo_query_perm(id);
      },
      [](std::function<void(const std::string&)> done) {
        if (!done) return;
        const int id = nextId++;
        geoPermAsks()[id] = std::move(done);
        fsx_geo_request_perm(id);
      },
      {},
  };
  return &g;
}

bool hasImu() { return fsx_has_imu() != 0; }

int startImu(int rateHz, std::function<void(const ImuSample&)> cb) {
  if (!cb || !fsx_has_imu()) return 0;
  const int id = nextId++;
  imuSubs()[id] = std::move(cb);
  if (!fsx_imu_start(id, rateHz)) {
    imuSubs().erase(id);
    return 0;
  }
  return id;
}

void stopImu(int handle) {
  if (handle <= 0) return;
  if (imuSubs().erase(handle) > 0) fsx_imu_stop(handle);
}

bool confirm(const std::string& text) { return fsx_confirm(text.c_str()) != 0; }

}  // namespace fs::plat

namespace fs {
double downloaded() { return fsx_downloaded(); }
}  // namespace fs

// Weak default so standalone Progressive Engine WASM builds link without a host-defined fsx_back().
// Host games (e.g. DriveSim's src/app/main_web.cpp) override this with a strong extern "C" definition.
extern "C" __attribute__((weak)) EMSCRIPTEN_KEEPALIVE int fsx_back() { return 0; }

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_frame(int id, double now) {
  auto it = fs::plat::frames().find(id);
  if (it == fs::plat::frames().end()) return;
  std::function<void(double)> fn = std::move(it->second.fn);
  fs::plat::frames().erase(it);
  if (fn) fn(now);
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_text_done(int id, const char* text) {
  auto it = fs::plat::texts().find(id);
  if (it == fs::plat::texts().end()) return;
  fs::Resolver<std::string> r = it->second;
  fs::plat::texts().erase(it);
  r.resolve(std::string(text ? text : ""));
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_geo_done(int id, int code, double latitude, double longitude, double accuracy,
                                                  double altitude, int hasAltitude, double speed, int hasSpeed,
                                                  double heading, int hasHeading, double timestampMs) {
  auto it = fs::plat::geoAsks().find(id);
  if (it == fs::plat::geoAsks().end()) return;
  fs::plat::GeoAsk ask = std::move(it->second);
  fs::plat::geoAsks().erase(it);
  if (code == 0) {
    fs::plat::GeoPosition p;
    p.coords.latitude = latitude;
    p.coords.longitude = longitude;
    p.coords.accuracy = accuracy;
    p.coords.altitude = altitude;
    p.coords.hasAltitude = hasAltitude != 0;
    p.coords.speed = speed;
    p.coords.hasSpeed = hasSpeed != 0;
    p.coords.heading = heading;
    p.coords.hasHeading = hasHeading != 0;
    p.coords.timestampMs = timestampMs;
    if (ask.ok) ask.ok(p);
  } else {
    fs::plat::GeoError e;
    e.code = code;
    if (ask.fail) ask.fail(e);
  }
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_geo_watch_cb(int id, int code, double latitude, double longitude, double accuracy,
                                                      double altitude, int hasAltitude, double speed, int hasSpeed,
                                                      double heading, int hasHeading, double timestampMs) {
  auto it = fs::plat::geoWatches().find(id);
  if (it == fs::plat::geoWatches().end()) return;
  auto ok = it->second.ok;
  auto fail = it->second.fail;
  if (code == 0) {
    fs::plat::GeoPosition p;
    p.coords.latitude = latitude;
    p.coords.longitude = longitude;
    p.coords.accuracy = accuracy;
    p.coords.altitude = altitude;
    p.coords.hasAltitude = hasAltitude != 0;
    p.coords.speed = speed;
    p.coords.hasSpeed = hasSpeed != 0;
    p.coords.heading = heading;
    p.coords.hasHeading = hasHeading != 0;
    p.coords.timestampMs = timestampMs;
    if (ok) ok(p);
  } else {
    fs::plat::GeoError e;
    e.code = code;
    if (fail) fail(e);
  }
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_geo_perm_done(int id, const char* state) {
  auto it = fs::plat::geoPermAsks().find(id);
  if (it == fs::plat::geoPermAsks().end()) return;
  auto fn = std::move(it->second);
  fs::plat::geoPermAsks().erase(it);
  if (fn) fn(std::string(state ? state : "unknown"));
}

extern "C" EMSCRIPTEN_KEEPALIVE void fsx_imu_sample(int id, double tMs,
                                                    double ax, double ay, double az, int hasA,
                                                    double lax, double lay, double laz, int hasL,
                                                    double gx, double gy, double gz, int hasG,
                                                    double pitchDeg, double rollDeg, double yawDeg, int hasOri) {
  auto it = fs::plat::imuSubs().find(id);
  if (it == fs::plat::imuSubs().end()) return;
  auto cb = it->second;
  if (!cb) return;
  fs::plat::ImuSample s;
  s.tMs = tMs;
  s.ax = ax;
  s.ay = ay;
  s.az = az;
  s.hasAccel = hasA != 0;
  s.lax = lax;
  s.lay = lay;
  s.laz = laz;
  s.hasLinearAccel = hasL != 0;
  s.gx = gx;
  s.gy = gy;
  s.gz = gz;
  s.hasGyro = hasG != 0;
  s.pitchDeg = pitchDeg;
  s.rollDeg = rollDeg;
  s.yawDeg = yawDeg;
  s.hasOrientation = hasOri != 0;
  cb(s);
}
