// SPDX-License-Identifier: AGPL-3.0-only
/** platform/sensors.h on the native host: answers that a test sets (sensors_native.h). */
#include "platform/native/sensors_native.h"

#include <map>
#include <stdexcept>
#include <utility>

#include "platform/plat.h"

namespace fs::plat {

namespace {

struct Sensors {
  std::vector<GamepadState> pads;
  bool trusted = true;
  bool orientation = false;
  bool asks = false;
  std::string answer = "granted";
  int asked = 0;
  int screenDeg = 0;
  std::string requestedOrientation;
  std::function<bool(const std::string&)> orientationProvider;
  bool keepScreenOn = false;
  std::function<bool(bool)> keepScreenOnProvider;
  std::vector<std::string> lines;
  bool mockImu = false;
  int nextImu = 1;
  std::map<int, std::function<void(const ImuSample&)>> imuSubs;
  native::ImuProvider imuProvider;
};

int normalizeOrientation(int deg) {
  const int r = ((deg % 360) + 360) % 360;
  return ((r + 45) / 90 * 90) % 360;
}

Sensors& sensors() {
  static Sensors s;
  return s;
}

}  // namespace

void debug(const std::string& text) { sensors().lines.push_back(text); }

bool isTrusted(const dom::Event&) { return sensors().trusted; }

bool hasDeviceOrientation() { return sensors().orientation; }

bool deviceOrientationAsks() { return sensors().orientation && sensors().asks; }

Task<std::string> requestDeviceOrientationPermission() {
  Sensors& s = sensors();
  s.asked++;
  // (answered later, as a browser does – when its owner has tapped the question away)
  Resolver<std::string> r;
  const std::string answer = s.answer;
  soon([r, answer] {
    if (answer == "throw") r.reject(std::make_exception_ptr(std::runtime_error("NotAllowedError")));
    else r.resolve(answer);
  });
  return r.task();
}

int screenOrientationDeg() { return sensors().screenDeg; }

bool setScreenOrientation(const std::string& mode) {
  Sensors& s = sensors();
  s.requestedOrientation = mode;
  if (s.orientationProvider) return s.orientationProvider(mode);
  return false;
}

bool setKeepScreenOn(bool on) {
  Sensors& s = sensors();
  s.keepScreenOn = on;
  if (s.keepScreenOnProvider) return s.keepScreenOnProvider(on);
  return true;
}

std::vector<GamepadState> getGamepads() { return sensors().pads; }

bool hasImu() {
  const Sensors& s = sensors();
  if (s.imuProvider.has) return s.imuProvider.has();
  return s.mockImu;
}

int startImu(int rateHz, std::function<void(const ImuSample&)> cb) {
  Sensors& s = sensors();
  if (!cb) return 0;
  if (s.imuProvider.start) return s.imuProvider.start(rateHz, std::move(cb));
  if (!s.mockImu) return 0;
  const int id = s.nextImu++;
  s.imuSubs[id] = std::move(cb);
  return id;
}

void stopImu(int handle) {
  if (handle <= 0) return;
  Sensors& s = sensors();
  if (s.imuProvider.stop) {
    s.imuProvider.stop(handle);
    return;
  }
  s.imuSubs.erase(handle);
}

namespace native {

void resetSensors() {
  Sensors& s = sensors();
  native::ImuProvider keep = std::move(s.imuProvider);
  auto keepOri = std::move(s.orientationProvider);
  auto keepWake = std::move(s.keepScreenOnProvider);
  s = Sensors();
  s.imuProvider = std::move(keep);
  s.orientationProvider = std::move(keepOri);
  s.keepScreenOnProvider = std::move(keepWake);
}

void setGamepads(std::vector<GamepadState> pads) { sensors().pads = std::move(pads); }

GamepadState gamepad(const std::string& id, const std::string& mapping, int axes, int buttons) {
  GamepadState g;
  g.id = id;
  g.mapping = mapping;
  g.axes.assign(static_cast<size_t>(axes), 0.0);
  g.buttons.assign(static_cast<size_t>(buttons), GamepadButton());
  return g;
}

void setTrusted(bool on) { sensors().trusted = on; }

void setDeviceOrientation(bool has, bool asks, const std::string& answer) {
  Sensors& s = sensors();
  s.orientation = has;
  s.asks = asks;
  s.answer = answer;
}

int permissionAsked() { return sensors().asked; }

void setScreenOrientationDeg(int deg) { sensors().screenDeg = normalizeOrientation(deg); }

void setOrientationProvider(std::function<bool(const std::string& mode)> fn) {
  sensors().orientationProvider = std::move(fn);
}

std::string lastRequestedOrientation() { return sensors().requestedOrientation; }

void setKeepScreenOnProvider(std::function<bool(bool on)> fn) {
  sensors().keepScreenOnProvider = std::move(fn);
}

bool isKeepScreenOn() { return sensors().keepScreenOn; }

const std::vector<std::string>& debugLines() { return sensors().lines; }

void setImuProvider(ImuProvider provider) { sensors().imuProvider = std::move(provider); }
void clearImuProvider() { sensors().imuProvider = ImuProvider{}; }
void setImuAvailable(bool available) { sensors().mockImu = available; }
void emitImu(const ImuSample& sample) {
  std::vector<std::function<void(const ImuSample&)>> cbs;
  for (const auto& [id, cb] : sensors().imuSubs)
    if (cb) cbs.push_back(cb);
  for (auto& cb : cbs) cb(sample);
}

}  // namespace native

}  // namespace fs::plat
