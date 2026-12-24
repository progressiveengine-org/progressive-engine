// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic rebindable Action/Axis input mapper (`pe_input`) for Progressive Engine.
 * Decoupled from DriveSim-specific vehicle bindings while living cleanly alongside
 * `input/input.h` for shooters, RPGs, and multi-mode games (on-foot / ADS / vehicle / UI).
 */
#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fs::input {

enum class BindingKind : std::uint8_t {
  KeyCode = 0,
  MouseButton = 1,
  GamepadButton = 2,
};

struct InputBinding {
  BindingKind kind = BindingKind::KeyCode;
  std::string keyCode;  // e.g. "KeyW", "Space", "ShiftLeft"
  int buttonIndex = 0;  // mouse: 0=LMB, 1=MMB, 2=RMB; gamepad: standard index
};

struct AxisPair {
  std::string positiveAction;
  std::string negativeAction;
};

struct LookSettings {
  double sensitivity = 0.0022;
  double adsSensitivityScale = 0.55;
  bool invertY = false;
};

class ActionMap {
 public:
  ActionMap();

  /** Switches active input profile (e.g., "on_foot", "vehicle", "menu"). */
  void setProfile(std::string profileName);
  [[nodiscard]] const std::string& activeProfile() const noexcept { return activeProfile_; }

  void bindKey(const std::string& profile, const std::string& action, const std::string& keyCode);
  void bindMouseButton(const std::string& profile, const std::string& action, int button);
  void bindGamepadButton(const std::string& profile, const std::string& action, int button);
  void clearActionBindings(const std::string& profile, const std::string& action);

  void defineAxis(const std::string& axisName,
                  const std::string& positiveAction,
                  const std::string& negativeAction);

  /** Installs standard FPS/TPS bindings under profile `"on_foot"`. */
  void loadDefaultShooterProfile();

  void setLookSettings(const LookSettings& settings) noexcept { lookSettings_ = settings; }
  [[nodiscard]] const LookSettings& lookSettings() const noexcept { return lookSettings_; }

  // Event feeds (from DOM, SDL, or tests).
  void feedKey(const std::string& keyCode, bool down);
  void feedMouseButton(int button, bool down);
  void feedGamepadButton(int button, bool down);
  void feedMouseDelta(double dx, double dy);
  void clearHeldState();

  /** Call once per simulation tick after sampling to advance pressed/released edge flags. */
  void beginTick();

  [[nodiscard]] bool isDown(const std::string& action) const;
  [[nodiscard]] bool wasPressed(const std::string& action) const;
  [[nodiscard]] bool wasReleased(const std::string& action) const;
  [[nodiscard]] double axis(const std::string& axisName) const;

  /** Returns scaled `{dYawRad, dPitchRad}` accumulated since last call and resets deltas. */
  [[nodiscard]] std::pair<double, double> consumeLookDelta(bool adsActive = false) noexcept;

  /** Serializes/deserializes bindings to compact JSON for user key-rebinding persistence. */
  [[nodiscard]] std::string toJson() const;
  bool fromJson(const std::string& jsonText);

 private:
  struct ProfileBindings {
    std::unordered_map<std::string, std::vector<InputBinding>> actions;
  };

  std::string activeProfile_ = "on_foot";
  LookSettings lookSettings_{};
  std::unordered_map<std::string, ProfileBindings> profiles_;
  std::unordered_map<std::string, AxisPair> axes_;

  std::unordered_set<std::string> heldKeys_;
  std::unordered_set<int> heldMouse_;
  std::unordered_set<int> heldGamepad_;

  std::unordered_set<std::string> prevDownActions_;
  std::unordered_set<std::string> curDownActions_;

  double accumDx_ = 0.0;
  double accumDy_ = 0.0;

  [[nodiscard]] bool evalActionRaw(const std::string& action) const;
};

}  // namespace fs::input
