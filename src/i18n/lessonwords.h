// SPDX-License-Identifier: AGPL-3.0-only
/**
 * 2.5 (the world editor, G1): a lesson of a patch says its title and introduction itself – `lessonTitle` and
 * `lessonIntro` (i18n/index.h) ask this first.  The game sets it (game/game_editor.cpp, from game/lessonextra.h);
 * it answers null where the game's own text holds.  (A header of its own: i18n/index.h is read by everything.)
 */
#pragma once

#include <functional>
#include <string>

namespace fs {

inline std::function<const std::string*(const std::string& id, const std::string& lang, bool intro)>& lessonWordsHook() {
  static auto* hook = new std::function<const std::string*(const std::string&, const std::string&, bool)>();
  return *hook;
}

}  // namespace fs
