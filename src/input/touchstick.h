// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/ui/touchstick.ts @ v1.7.7
/**
 * A floating dynamic virtual thumbstick on the left side of the screen –
 * walking the classic way (and Tap-to-Walk 2.0: game/walkmodes.h), and flying
 * the free camera (game/flycam.h).
 *
 * DriveSim 3.0.0 upgrades:
 *  - Floating dynamic anchor: touching anywhere in the left touch zone
 *    immediately centers the virtual stick under the thumb and smoothly
 *    returns to rest on release.
 *  - Continuous analog walk -> jog -> sprint radial zones with visual ring
 *    feedback.
 *  - Upward drag sprint lock: dragging firmly upward past the top rim locks
 *    sprint on hands-free; pulling back or tapping the runner button releases.
 *
 * While shown, driving pedals/steering/gears are hidden (`stickmode` on #ui),
 * leaving the right half of the picture free for look gestures.
 */
#pragma once

#include <functional>
#include <optional>
#include <string>

#include "input/input.h"
#include "platform/dom.h"

namespace fs {

/** what the stick is for now: walking, flying ('walk' | 'fly') – or nothing (hidden) */
using StickUse = std::optional<std::string>;

class TouchStick {
 public:
  /** `root`: the game's #ui element; `t`: the texts */
  TouchStick(dom::El root, Input& input, const std::function<std::string(const std::string& key)>& t);
  // (the page's listeners name this object: it stays where it is)
  TouchStick(const TouchStick&) = delete;
  TouchStick& operator=(const TouchStick&) = delete;

  /** Every picture: what the stick is for now (null: hidden – on keys, or driving). */
  void frame(const StickUse& use);

  /** Say something for a moment (the flying camera's speed). */
  void badge(const std::string& text, double ms = 1400);

  /** 3.0.0 telemetry for HUD/tests: floating state, sprint lock, active radial zone (0=idle, 1=walk, 2=jog, 3=sprint). */
  bool isFloating() const { return floating_; }
  bool isSprintLocked() const { return sprintLocked_; }
  int radialZone() const { return zone_; }
  double anchorX() const { return anchorX_; }
  double anchorY() const { return anchorY_; }

 private:
  dom::El root;
  Input& input;
  dom::El zone;
  dom::El pad;
  dom::El knob;
  dom::El run;
  dom::El up;
  dom::El down;
  dom::El badgeEl;
  double badgeUntil = 0;
  StickUse use = std::nullopt;
  int finger = -1;
  bool floating_ = false;
  double anchorX_ = 0;
  double anchorY_ = 0;
  double activeRad_ = 75.0;
  bool dragSprint_ = false;
  bool preDragRun_ = false;
  bool sprintLocked_ = false;
  int zone_ = 0;

  void updateFromOffset(double dx, double dy, double rad);
  void updateZoneClasses(int z);
  void centre();
};

}  // namespace fs
