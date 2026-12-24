// SPDX-License-Identifier: AGPL-3.0-only
#include "input/actionmap.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

using namespace fs::input;

namespace {

bool near(double a, double b, double eps = 1e-9) { return std::abs(a - b) < eps; }

void testDefaultShooterBindings() {
  ActionMap map;
  assert(map.activeProfile() == "on_foot");
  map.loadDefaultShooterProfile();

  const struct {
    const char* action;
    bool useMouse;
    const char* keyCode;
    int button;
  } bindings[] = {
      {"move_forward", false, "KeyW", 0},     {"move_back", false, "KeyS", 0},
      {"move_left", false, "KeyA", 0},        {"move_right", false, "KeyD", 0},
      {"jump", false, "Space", 0},            {"crouch", false, "ControlLeft", 0},
      {"sprint", false, "ShiftLeft", 0},      {"reload", false, "KeyR", 0},
      {"grenade", false, "KeyG", 0},          {"fire_mode", false, "KeyB", 0},
      {"interact", false, "KeyE", 0},         {"plate", false, "KeyV", 0},
      {"medkit", false, "KeyF", 0},           {"slot_1", false, "Digit1", 0},
      {"slot_2", false, "Digit2", 0},         {"fire", true, "", 0},
      {"ads", true, "", 2},
  };

  for (const auto& b : bindings) {
    if (b.useMouse) {
      map.feedMouseButton(b.button, true);
    } else {
      map.feedKey(b.keyCode, true);
    }
    map.beginTick();
    assert(map.isDown(b.action));
    assert(map.wasPressed(b.action));
    assert(!map.wasReleased(b.action));

    if (b.useMouse) {
      map.feedMouseButton(b.button, false);
    } else {
      map.feedKey(b.keyCode, false);
    }
    map.beginTick();
    assert(!map.isDown(b.action));
    assert(!map.wasPressed(b.action));
    assert(map.wasReleased(b.action));
  }
}

void testEdgeDetectionAndHold() {
  ActionMap map;
  map.loadDefaultShooterProfile();

  assert(!map.isDown("jump"));
  map.feedKey("Space", true);
  assert(!map.isDown("jump"));  // not sampled until beginTick

  map.beginTick();
  assert(map.isDown("jump"));
  assert(map.wasPressed("jump"));
  assert(!map.wasReleased("jump"));

  map.beginTick();
  assert(map.isDown("jump"));
  assert(!map.wasPressed("jump"));
  assert(!map.wasReleased("jump"));

  map.feedKey("Space", false);
  map.beginTick();
  assert(!map.isDown("jump"));
  assert(!map.wasPressed("jump"));
  assert(map.wasReleased("jump"));

  map.beginTick();
  assert(!map.wasReleased("jump"));
}

void testAxes() {
  ActionMap map;
  map.loadDefaultShooterProfile();

  assert(near(map.axis("move_y"), 0.0));
  assert(near(map.axis("move_x"), 0.0));
  assert(near(map.axis("nonexistent"), 0.0));

  map.feedKey("KeyW", true);
  map.beginTick();
  assert(near(map.axis("move_y"), 1.0));
  assert(near(map.axis("move_x"), 0.0));

  map.feedKey("KeyS", true);
  map.beginTick();
  assert(near(map.axis("move_y"), 0.0));

  map.feedKey("KeyW", false);
  map.beginTick();
  assert(near(map.axis("move_y"), -1.0));

  map.feedKey("KeyS", false);
  map.feedKey("KeyD", true);
  map.beginTick();
  assert(near(map.axis("move_x"), 1.0));

  map.feedKey("KeyA", true);
  map.beginTick();
  assert(near(map.axis("move_x"), 0.0));

  map.feedKey("KeyD", false);
  map.beginTick();
  assert(near(map.axis("move_x"), -1.0));
}

void testProfileSwitchingAndRebinding() {
  ActionMap map;
  map.loadDefaultShooterProfile();

  map.setProfile("vehicle");
  assert(map.activeProfile() == "vehicle");
  map.feedKey("KeyW", true);
  map.feedKey("KeyF", true);
  map.beginTick();
  assert(map.isDown("accelerate"));
  assert(map.isDown("exit_vehicle"));
  assert(!map.isDown("move_forward"));
  assert(!map.isDown("medkit"));

  map.feedKey("KeyS", true);
  map.beginTick();
  assert(map.isDown("brake"));

  map.setProfile("on_foot");
  map.beginTick();
  assert(map.isDown("move_forward"));
  assert(!map.isDown("accelerate"));

  map.clearHeldState();
  map.beginTick();
  assert(!map.isDown("move_forward"));

  map.clearActionBindings("on_foot", "jump");
  map.bindKey("on_foot", "jump", "KeyJ");
  map.bindKey("on_foot", "jump", "KeyJ");  // duplicate must be ignored
  map.bindMouseButton("on_foot", "jump", 1);
  map.bindGamepadButton("on_foot", "jump", 0);

  map.feedKey("Space", true);
  map.beginTick();
  assert(!map.isDown("jump"));

  map.feedKey("Space", false);
  map.feedKey("KeyJ", true);
  map.beginTick();
  assert(map.isDown("jump"));
  assert(map.wasPressed("jump"));

  map.feedKey("KeyJ", false);
  map.beginTick();
  assert(!map.isDown("jump"));

  map.feedMouseButton(1, true);
  map.beginTick();
  assert(map.isDown("jump"));
  map.feedMouseButton(1, false);

  map.feedGamepadButton(0, true);
  map.beginTick();
  assert(map.isDown("jump"));
  map.feedGamepadButton(0, false);
  map.beginTick();
  assert(!map.isDown("jump"));
}

void testLookDeltaSettings() {
  ActionMap map;
  const LookSettings defaults = map.lookSettings();
  assert(near(defaults.sensitivity, 0.0022));
  assert(near(defaults.adsSensitivityScale, 0.55));
  assert(!defaults.invertY);

  map.feedMouseDelta(100.0, 50.0);
  auto delta = map.consumeLookDelta(false);
  assert(near(delta.first, -100.0 * 0.0022));
  assert(near(delta.second, -50.0 * 0.0022));

  auto cleared = map.consumeLookDelta(false);
  assert(near(cleared.first, 0.0));
  assert(near(cleared.second, 0.0));

  map.feedMouseDelta(100.0, 50.0);
  auto adsDelta = map.consumeLookDelta(true);
  const double adsScale = 0.0022 * 0.55;
  assert(near(adsDelta.first, -100.0 * adsScale));
  assert(near(adsDelta.second, -50.0 * adsScale));

  LookSettings inverted{0.003, 0.5, true};
  map.setLookSettings(inverted);
  map.feedMouseDelta(80.0, 40.0);
  auto invDelta = map.consumeLookDelta(false);
  assert(near(invDelta.first, -80.0 * 0.003));
  assert(near(invDelta.second, 40.0 * 0.003));
}

void testJsonRoundTrip() {
  ActionMap original;
  original.loadDefaultShooterProfile();
  original.setProfile("vehicle");
  original.setLookSettings(LookSettings{0.004, 0.4, true});
  original.clearActionBindings("on_foot", "reload");
  original.bindKey("on_foot", "reload", "KeyT");
  original.bindGamepadButton("on_foot", "reload", 3);
  original.bindMouseButton("on_foot", "reload", 1);
  original.defineAxis("custom_axis", "jump", "crouch");

  const std::string savedJson = original.toJson();
  assert(!savedJson.empty());

  ActionMap loaded;
  assert(loaded.fromJson(savedJson));
  assert(loaded.activeProfile() == "vehicle");
  assert(near(loaded.lookSettings().sensitivity, 0.004));
  assert(near(loaded.lookSettings().adsSensitivityScale, 0.4));
  assert(loaded.lookSettings().invertY == true);

  loaded.setProfile("on_foot");
  loaded.feedKey("KeyR", true);
  loaded.beginTick();
  assert(!loaded.isDown("reload"));
  loaded.feedKey("KeyR", false);

  loaded.feedKey("KeyT", true);
  loaded.beginTick();
  assert(loaded.isDown("reload"));
  loaded.feedKey("KeyT", false);

  loaded.feedMouseButton(1, true);
  loaded.beginTick();
  assert(loaded.isDown("reload"));
  loaded.feedMouseButton(1, false);

  loaded.feedGamepadButton(3, true);
  loaded.beginTick();
  assert(loaded.isDown("reload"));
  loaded.feedGamepadButton(3, false);

  loaded.feedKey("Space", true);
  loaded.beginTick();
  assert(near(loaded.axis("custom_axis"), 1.0));
  loaded.feedKey("Space", false);

  loaded.setProfile("vehicle");
  loaded.feedKey("KeyW", true);
  loaded.beginTick();
  assert(loaded.isDown("accelerate"));

  // Invalid JSON returns false.
  ActionMap untouched;
  assert(!untouched.fromJson("{not valid json"));
  assert(!untouched.fromJson("[]"));
}

void testClearHeldState() {
  ActionMap map;
  map.loadDefaultShooterProfile();
  map.feedKey("KeyW", true);
  map.feedMouseButton(0, true);
  map.beginTick();
  assert(map.isDown("move_forward"));
  assert(map.isDown("fire"));

  map.feedMouseDelta(25.0, -10.0);
  map.clearHeldState();
  map.beginTick();
  assert(!map.isDown("move_forward"));
  assert(!map.isDown("fire"));
  auto look = map.consumeLookDelta(false);
  assert(near(look.first, 0.0));
  assert(near(look.second, 0.0));
}

}  // namespace

int main() {
  std::printf("Running actionmap_test...\n");
  testDefaultShooterBindings();
  std::printf("  default shooter bindings OK\n");
  testEdgeDetectionAndHold();
  std::printf("  edge detection and hold OK\n");
  testAxes();
  std::printf("  axes OK\n");
  testProfileSwitchingAndRebinding();
  std::printf("  profile switching and rebinding OK\n");
  testLookDeltaSettings();
  std::printf("  look delta settings OK\n");
  testJsonRoundTrip();
  std::printf("  JSON round-trip OK\n");
  testClearHeldState();
  std::printf("  clear held state OK\n");
  std::printf("All actionmap tests passed.\n");
  return 0;
}
