// SPDX-License-Identifier: AGPL-3.0-only
#include "input/actionmap.h"

#include <algorithm>
#include <utility>
#include <vector>

#include "core/jsonwrite.h"
#include "platform/json.h"

namespace fs::input {

namespace {

bool containsExactBinding(const std::vector<InputBinding>& bindings, const InputBinding& candidate) {
  for (const InputBinding& existing : bindings) {
    if (existing.kind == candidate.kind && existing.keyCode == candidate.keyCode &&
        existing.buttonIndex == candidate.buttonIndex) {
      return true;
    }
  }
  return false;
}

template <typename ActionsMap>
void appendBinding(ActionsMap& actions, const std::string& action, const InputBinding& binding) {
  std::vector<InputBinding>& list = actions[action];
  if (!containsExactBinding(list, binding)) {
    list.push_back(binding);
  }
}

}  // namespace

ActionMap::ActionMap() {
  activeProfile_ = "on_foot";
}

void ActionMap::setProfile(std::string profileName) {
  activeProfile_ = std::move(profileName);
}

void ActionMap::bindKey(const std::string& profile, const std::string& action,
                        const std::string& keyCode) {
  InputBinding binding;
  binding.kind = BindingKind::KeyCode;
  binding.keyCode = keyCode;
  binding.buttonIndex = 0;
  appendBinding(profiles_[profile].actions, action, binding);
}

void ActionMap::bindMouseButton(const std::string& profile, const std::string& action, int button) {
  InputBinding binding;
  binding.kind = BindingKind::MouseButton;
  binding.buttonIndex = button;
  appendBinding(profiles_[profile].actions, action, binding);
}

void ActionMap::bindGamepadButton(const std::string& profile, const std::string& action,
                                  int button) {
  InputBinding binding;
  binding.kind = BindingKind::GamepadButton;
  binding.buttonIndex = button;
  appendBinding(profiles_[profile].actions, action, binding);
}

void ActionMap::clearActionBindings(const std::string& profile, const std::string& action) {
  auto profileIt = profiles_.find(profile);
  if (profileIt == profiles_.end()) return;
  profileIt->second.actions.erase(action);
}

void ActionMap::defineAxis(const std::string& axisName, const std::string& positiveAction,
                           const std::string& negativeAction) {
  axes_[axisName] = AxisPair{positiveAction, negativeAction};
}

void ActionMap::loadDefaultShooterProfile() {
  const std::string onFoot = "on_foot";
  bindKey(onFoot, "move_forward", "KeyW");
  bindKey(onFoot, "move_back", "KeyS");
  bindKey(onFoot, "move_left", "KeyA");
  bindKey(onFoot, "move_right", "KeyD");
  bindKey(onFoot, "jump", "Space");
  bindKey(onFoot, "crouch", "ControlLeft");
  bindKey(onFoot, "sprint", "ShiftLeft");
  bindKey(onFoot, "reload", "KeyR");
  bindKey(onFoot, "grenade", "KeyG");
  bindKey(onFoot, "fire_mode", "KeyB");
  bindKey(onFoot, "interact", "KeyE");
  bindKey(onFoot, "plate", "KeyV");
  bindKey(onFoot, "medkit", "KeyF");
  bindKey(onFoot, "slot_1", "Digit1");
  bindKey(onFoot, "slot_2", "Digit2");
  bindMouseButton(onFoot, "fire", 0);
  bindMouseButton(onFoot, "ads", 2);

  defineAxis("move_y", "move_forward", "move_back");
  defineAxis("move_x", "move_right", "move_left");

  const std::string vehicle = "vehicle";
  bindKey(vehicle, "accelerate", "KeyW");
  bindKey(vehicle, "brake", "KeyS");
  bindKey(vehicle, "exit_vehicle", "KeyF");
}

void ActionMap::feedKey(const std::string& keyCode, bool down) {
  if (down) {
    heldKeys_.insert(keyCode);
  } else {
    heldKeys_.erase(keyCode);
  }
}

void ActionMap::feedMouseButton(int button, bool down) {
  if (down) {
    heldMouse_.insert(button);
  } else {
    heldMouse_.erase(button);
  }
}

void ActionMap::feedGamepadButton(int button, bool down) {
  if (down) {
    heldGamepad_.insert(button);
  } else {
    heldGamepad_.erase(button);
  }
}

void ActionMap::feedMouseDelta(double dx, double dy) {
  accumDx_ += dx;
  accumDy_ += dy;
}

void ActionMap::clearHeldState() {
  heldKeys_.clear();
  heldMouse_.clear();
  heldGamepad_.clear();
  prevDownActions_.clear();
  curDownActions_.clear();
  accumDx_ = 0.0;
  accumDy_ = 0.0;
}

void ActionMap::beginTick() {
  prevDownActions_ = std::move(curDownActions_);
  curDownActions_.clear();

  auto profileIt = profiles_.find(activeProfile_);
  if (profileIt == profiles_.end()) return;

  for (const auto& entry : profileIt->second.actions) {
    if (evalActionRaw(entry.first)) {
      curDownActions_.insert(entry.first);
    }
  }
}

bool ActionMap::isDown(const std::string& action) const {
  return curDownActions_.find(action) != curDownActions_.end();
}

bool ActionMap::wasPressed(const std::string& action) const {
  return curDownActions_.find(action) != curDownActions_.end() &&
         prevDownActions_.find(action) == prevDownActions_.end();
}

bool ActionMap::wasReleased(const std::string& action) const {
  return curDownActions_.find(action) == curDownActions_.end() &&
         prevDownActions_.find(action) != prevDownActions_.end();
}

double ActionMap::axis(const std::string& axisName) const {
  auto it = axes_.find(axisName);
  if (it == axes_.end()) return 0.0;
  const double pos = isDown(it->second.positiveAction) ? 1.0 : 0.0;
  const double neg = isDown(it->second.negativeAction) ? 1.0 : 0.0;
  return pos - neg;
}

std::pair<double, double> ActionMap::consumeLookDelta(bool adsActive) noexcept {
  const double scale =
      lookSettings_.sensitivity * (adsActive ? lookSettings_.adsSensitivityScale : 1.0);
  const double dYaw = -accumDx_ * scale;
  const double dPitch = (lookSettings_.invertY ? accumDy_ : -accumDy_) * scale;
  accumDx_ = 0.0;
  accumDy_ = 0.0;
  return {dYaw, dPitch};
}

bool ActionMap::evalActionRaw(const std::string& action) const {
  auto profileIt = profiles_.find(activeProfile_);
  if (profileIt == profiles_.end()) return false;
  auto actionIt = profileIt->second.actions.find(action);
  if (actionIt == profileIt->second.actions.end()) return false;

  for (const InputBinding& binding : actionIt->second) {
    switch (binding.kind) {
      case BindingKind::KeyCode:
        if (heldKeys_.find(binding.keyCode) != heldKeys_.end()) return true;
        break;
      case BindingKind::MouseButton:
        if (heldMouse_.find(binding.buttonIndex) != heldMouse_.end()) return true;
        break;
      case BindingKind::GamepadButton:
        if (heldGamepad_.find(binding.buttonIndex) != heldGamepad_.end()) return true;
        break;
    }
  }
  return false;
}

std::string ActionMap::toJson() const {
  fs::JsonOut out;
  out.beginObject();

  out.key("activeProfile");
  out.string(activeProfile_);

  out.key("lookSettings");
  out.beginObject();
  out.key("sensitivity");
  out.number(lookSettings_.sensitivity);
  out.key("adsSensitivityScale");
  out.number(lookSettings_.adsSensitivityScale);
  out.key("invertY");
  out.boolean(lookSettings_.invertY);
  out.endObject();

  out.key("profiles");
  out.beginObject();

  std::vector<std::string> profileNames;
  profileNames.reserve(profiles_.size());
  for (const auto& entry : profiles_) {
    profileNames.push_back(entry.first);
  }
  std::sort(profileNames.begin(), profileNames.end());

  for (const std::string& profileName : profileNames) {
    const ProfileBindings& profile = profiles_.at(profileName);
    out.key(profileName);
    out.beginObject();

    std::vector<std::string> actionNames;
    actionNames.reserve(profile.actions.size());
    for (const auto& entry : profile.actions) {
      actionNames.push_back(entry.first);
    }
    std::sort(actionNames.begin(), actionNames.end());

    for (const std::string& actionName : actionNames) {
      out.key(actionName);
      out.beginArray();
      for (const InputBinding& binding : profile.actions.at(actionName)) {
        out.beginObject();
        out.key("kind");
        if (binding.kind == BindingKind::KeyCode) {
          out.string("key");
          out.key("key");
          out.string(binding.keyCode);
          out.key("button");
          out.number(0);
        } else if (binding.kind == BindingKind::MouseButton) {
          out.string("mouse");
          out.key("button");
          out.number(binding.buttonIndex);
        } else {
          out.string("gamepad");
          out.key("button");
          out.number(binding.buttonIndex);
        }
        out.endObject();
      }
      out.endArray();
    }

    out.endObject();
  }
  out.endObject();

  out.key("axes");
  out.beginObject();

  std::vector<std::string> axisNames;
  axisNames.reserve(axes_.size());
  for (const auto& entry : axes_) {
    axisNames.push_back(entry.first);
  }
  std::sort(axisNames.begin(), axisNames.end());

  for (const std::string& axisName : axisNames) {
    const AxisPair& axis = axes_.at(axisName);
    out.key(axisName);
    out.beginObject();
    out.key("positive");
    out.string(axis.positiveAction);
    out.key("negative");
    out.string(axis.negativeAction);
    out.endObject();
  }
  out.endObject();

  out.endObject();
  return out.text();
}

bool ActionMap::fromJson(const std::string& jsonText) {
  fs::Json doc;
  if (!fs::Json::parse(jsonText, doc) || !doc.isObject()) {
    return false;
  }

  std::string parsedActiveProfile = activeProfile_;
  if (doc.has("activeProfile") && doc.at("activeProfile").isString()) {
    const std::string& name = doc.at("activeProfile").str;
    if (!name.empty()) parsedActiveProfile = name;
  }

  LookSettings parsedLook = lookSettings_;
  if (doc.has("lookSettings") && doc.at("lookSettings").isObject()) {
    const fs::Json& ls = doc.at("lookSettings");
    if (ls.has("sensitivity") && ls.at("sensitivity").isNumber()) {
      parsedLook.sensitivity = ls.at("sensitivity").number;
    }
    if (ls.has("adsSensitivityScale") && ls.at("adsSensitivityScale").isNumber()) {
      parsedLook.adsSensitivityScale = ls.at("adsSensitivityScale").number;
    }
    if (ls.has("invertY") && ls.at("invertY").isBool()) {
      parsedLook.invertY = ls.at("invertY").boolean;
    }
  }

  std::unordered_map<std::string, ProfileBindings> parsedProfiles;
  if (doc.has("profiles") && doc.at("profiles").isObject()) {
    const fs::Json& profilesJson = doc.at("profiles");
    for (const auto& profileEntry : profilesJson.object) {
      const std::string& profileName = profileEntry.first;
      const fs::Json& actionsJson = profileEntry.second;
      if (!actionsJson.isObject()) continue;

      ProfileBindings profileBindings;
      for (const auto& actionEntry : actionsJson.object) {
        const std::string& actionName = actionEntry.first;
        const fs::Json& bindingsJson = actionEntry.second;
        if (!bindingsJson.isArray()) continue;

        std::vector<InputBinding> bindings;
        for (const fs::Json& item : bindingsJson.array) {
          if (!item.isObject()) continue;
          const fs::Json& kindVal = item.at("kind");
          InputBinding binding;

          if ((kindVal.isString() && kindVal.str == "key") ||
              (kindVal.isNumber() && kindVal.number == 0.0)) {
            binding.kind = BindingKind::KeyCode;
            binding.keyCode = item.at("key").asStr();
            binding.buttonIndex = 0;
          } else if ((kindVal.isString() && kindVal.str == "mouse") ||
                     (kindVal.isNumber() && kindVal.number == 1.0)) {
            binding.kind = BindingKind::MouseButton;
            binding.buttonIndex = static_cast<int>(item.at("button").asNum());
          } else if ((kindVal.isString() && kindVal.str == "gamepad") ||
                     (kindVal.isNumber() && kindVal.number == 2.0)) {
            binding.kind = BindingKind::GamepadButton;
            binding.buttonIndex = static_cast<int>(item.at("button").asNum());
          } else {
            continue;
          }

          if (!containsExactBinding(bindings, binding)) {
            bindings.push_back(std::move(binding));
          }
        }

        if (!bindings.empty()) {
          profileBindings.actions[actionName] = std::move(bindings);
        }
      }
      parsedProfiles[profileName] = std::move(profileBindings);
    }
  }

  std::unordered_map<std::string, AxisPair> parsedAxes;
  if (doc.has("axes") && doc.at("axes").isObject()) {
    const fs::Json& axesJson = doc.at("axes");
    for (const auto& axisEntry : axesJson.object) {
      const std::string& axisName = axisEntry.first;
      const fs::Json& axisVal = axisEntry.second;
      if (!axisVal.isObject()) continue;
      const fs::Json& pos = axisVal.at("positive");
      const fs::Json& neg = axisVal.at("negative");
      if (pos.isString() && neg.isString()) {
        parsedAxes[axisName] = AxisPair{pos.str, neg.str};
      }
    }
  }

  activeProfile_ = std::move(parsedActiveProfile);
  lookSettings_ = parsedLook;
  profiles_ = std::move(parsedProfiles);
  axes_ = std::move(parsedAxes);
  prevDownActions_.clear();
  curDownActions_.clear();
  return true;
}

}  // namespace fs::input
