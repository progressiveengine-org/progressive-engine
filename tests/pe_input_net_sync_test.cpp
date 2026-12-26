// SPDX-License-Identifier: AGPL-3.0-only
// LINK: input net reality geo engine i18n core platform
/**
 * Standalone Progressive Engine unit tests for Wave 3 input & net additions:
 *  - `input/tiltsteer.h`: gimbal-lock-free gravity tilt & 1-Euro shaping
 *  - `input/touchstick.h`: floating virtual thumbstick
 *  - `net/netstats.h`: byte/speed formatting & live loading telemetry
 *  - `net/progress_sync.h`: 3-way list merge, local stamps, and offline-first `ProgressSync`
 */
#include <cassert>
#include <cmath>
#include <cstdio>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "input/input.h"
#include "input/tiltsteer.h"
#include "input/touchstick.h"
#include "net/client.h"
#include "net/netstats.h"
#include "net/progress_sync.h"
#include "platform/dom.h"
#include "platform/json.h"

using namespace fs;
using namespace fs::net;

namespace {

bool near(double a, double b, double eps = 1e-6) { return std::fabs(a - b) <= eps; }

class MemStorage final : public plat::Storage {
 public:
  std::map<std::string, std::string> kv;
  std::optional<std::string> getItem(const std::string& k) override {
    auto it = kv.find(k);
    return it == kv.end() ? std::nullopt : std::optional<std::string>(it->second);
  }
  bool setItem(const std::string& k, const std::string& v) override {
    kv[k] = v;
    return true;
  }
  void removeItem(const std::string& k) override { kv.erase(k); }
};

void testTiltAndTouchStick() {
  assert(near(tiltAngleDeg(0.0, 0.0, 0), 0.0, 1e-3));
  assert(tiltAngleDeg(0.0, 25.0, 0) > 15.0);
  assert(tiltAngleDeg(0.0, -25.0, 0) < -15.0);

  TiltConfig cfg;
  assert(near(shapeTiltSteer(1.0, cfg), 0.0));  // inside deadzone
  assert(shapeTiltSteer(20.0, cfg) > 0.3);
  assert(shapeTiltSteer(-20.0, cfg) < -0.3);
  assert(near(steerFromTilt(30.0, 0.0), 1.0));

  dom::El root = dom::el("div");
  dom::El canvas = dom::el("canvas");
  InputSettings settings;
  Input input(canvas, settings);
  TouchStick stick(root, input, [](const std::string& k) { return k; });
  assert(!stick.isFloating());
  assert(!stick.isSprintLocked());
  assert(stick.radialZone() == 0);
  stick.frame(std::string("walk"));
  stick.badge("12 m/s");
  stick.frame(std::nullopt);
}

void testNetStats() {
  assert(formatBytes(512000).find("kB") != std::string::npos || formatBytes(512000).find("KB") != std::string::npos);
  assert(formatBytes(12.4 * 1024.0 * 1024.0).find("MB") != std::string::npos);
  assert(formatSpeed(0.0) == "—" || !formatSpeed(0.0).empty());
  assert(formatSpeed(4.8).find("4.8") != std::string::npos);

  netTelemetryReset();
  netTelemetrySample(0.0, 1000.0, 2);
  netTelemetrySample(5.0 * 1024.0 * 1024.0, 2000.0, 1);
  netTelemetryRecordCache(true);
  netTelemetryRecordCache(true);
  netTelemetryRecordCache(false);
  const NetTelemetry snap = netTelemetrySnapshot();
  assert(snap.speedMbPerSec > 0.5);
  assert(snap.activeRequests == 1);
  assert(near(snap.cacheRatio, 2.0 / 3.0, 1e-3));
}

void testProgressSync() {
  // 3-way list merge: preserves additions from both sides and honors deletion of item "b".
  auto item = [](const std::string& id) {
    Json j = Json::makeObject();
    j.set("id", id);
    return j;
  };
  Json base = Json::makeArray();
  base.array = {item("a"), item("b")};
  const std::vector<Json> local = {item("a"), item("c")};
  const std::vector<Json> remote = {item("a"), item("b"), item("d")};
  const std::vector<Json> merged = mergeLists(&base, local, remote, [](const Json& x) { return x.at("id").str; });
  assert(merged.size() == 3u);
  assert(merged[0].at("id").str == "a");
  assert(merged[1].at("id").str == "c");
  assert(merged[2].at("id").str == "d");

  MemStorage store;
  stampLocal(store, "prefs", 12345.0, "pe.test.stamps");
  assert(store.getItem("pe.test.stamps").has_value());

  std::vector<KindDef> defs;
  KindDef k;
  k.kind = "prefs";
  k.stampOnLocalChange = true;
  k.read = [](plat::Storage& s) {
    auto v = s.getItem("pe.prefs");
    Json j;
    return (v && Json::parse(*v, j)) ? j : Json();
  };
  k.write = [](plat::Storage& s, const Json& v) { s.setItem("pe.prefs", v.stringify()); };
  k.merge = [](const Json&, const Json& l, const Json& r) { return r.isNull() ? l : r; };
  defs.push_back(k);

  ServerClient client;
  double fakeNow = 1000.0;
  ProgressSync sync(SyncOptions{&client, &store, &defs, [&] { return fakeNow; }, nullptr, "pe.test.sync", "pe.test.stamps"});
  assert(!sync.possible());
  assert(!sync.look());
  store.setItem("pe.prefs", R"({"theme":"dark"})");
  assert(sync.look());
  assert(!sync.due(5000.0));
  fakeNow = 7000.0;
  assert(sync.due(5000.0));
}

}  // namespace

int main() {
  testTiltAndTouchStick();
  testNetStats();
  testProgressSync();
  std::printf("pe_input_net_sync_test: all checks passed\n");
  return 0;
}
