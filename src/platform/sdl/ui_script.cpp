// SPDX-License-Identifier: AGPL-3.0-only
#include "platform/sdl/ui_script.h"

#include <SDL3/SDL.h>

#include <cstdio>
#include <cstdlib>

#include "core/config.h"
#include "platform/native/dom_native.h"
#include "platform/native/pageview.h"
#include "platform/plat.h"
#include "platform/sdl/sdl_host.h"

namespace fs::sdl {

UiScript::UiScript(const std::string& text, const std::string& shot) {
  std::string cur;
  for (char c : text + ";") {
    if (c == ';') {
      if (!cur.empty()) steps_.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  const size_t slash = shot.find_last_of("/\\");
  dir_ = slash == std::string::npos ? std::string() : shot.substr(0, slash + 1);
}

int UiScript::step(const UiScriptHooks& hooks) {
  if (at_ >= steps_.size()) {
    said_ = true;
    std::printf("%s-sdl: script: done\n", PE_LOG_TAG);
    return 0;
  }
  const double now = plat::nowMs();
  if (since_ < 0) {
    since_ = now;
    phase_ = 0;
    std::printf("%s-sdl: script: %s\n", PE_LOG_TAG, steps_[at_].c_str());
  }
  const std::string& s = steps_[at_];
  const size_t colon = s.find(':');
  const std::string what = s.substr(0, colon);
  const std::string arg = colon == std::string::npos ? "" : s.substr(colon + 1);
  const size_t bar = arg.find('|');
  const std::string sel = arg.substr(0, bar);
  const std::string text = bar == std::string::npos ? "" : arg.substr(bar + 1);
  const double waited = now - since_;

  auto next = [&] {
    at_++;
    since_ = -1;
    return -1;
  };
  auto fail = [&](const std::string& why) {
    std::printf("%s-sdl: script FAILED at step %zu (%s): %s\n", PE_LOG_TAG, at_ + 1, s.c_str(), why.c_str());
    std::printf("%s-sdl: the page shown:\n%s", PE_LOG_TAG, pageview::describe().c_str());
#if !defined(SDL_PLATFORM_ANDROID)
    sdl::screenshot(dir_ + "failed.png");
#endif
    said_ = true;
    at_ = steps_.size();
    return 1;
  };

  if (what == "wait") return waited >= std::atof(arg.c_str()) ? next() : -1;
  if (what == "log") {
    std::printf("%s-sdl: script: %s\n", PE_LOG_TAG, arg.c_str());
    return next();
  }
  if (what == "state") {
    const std::string curState = hooks.stateQuery ? hooks.stateQuery() : std::string();
    if (curState == arg) return next();
    return waited > 300000 ? fail("the app is in state " + curState) : -1;
  }
  if (what == "until") {
    double x, y;
    int h;
    if (pageview::find(sel, text, x, y, h)) return next();
    return waited > 180000 ? fail("not shown") : -1;
  }
  if (what == "tapif") {
    double x, y;
    int h;
    if (phase_ == 0 && !pageview::find(sel, text, x, y, h)) return waited > 8000 ? next() : -1;
    steps_[at_] = "tap:" + arg;
    return -1;
  }
  if (what == "key") {
    dom::native::key(arg, "", true);
    dom::native::key(arg, "", false);
    return next();
  }
  if (what == "shot") {
#if defined(SDL_PLATFORM_ANDROID)
    if (phase_ == 0) {
      std::printf("%s-sdl: script: shot %s\n", PE_LOG_TAG, arg.c_str());
      phase_ = 1;
    }
    return waited > 6000 ? next() : -1;
#else
    if (waited < 600) return -1;
    const std::string path = dir_ + arg + ".png";
    std::printf("%s-sdl: script: %s %s\n", PE_LOG_TAG, sdl::screenshot(path) ? "wrote" : "could not write", path.c_str());
    return next();
#endif
  }
  if (what == "tapat" || what == "tapground") {
    if (phase_ == 0) {
      double x = -1, y = -1;
      if (what == "tapat") {
        double px = 50, py = 50;
        std::sscanf(arg.c_str(), "%lf,%lf", &px, &py);
        x = plat::innerWidth() * px / 100;
        y = plat::innerHeight() * py / 100;
      } else if (hooks.projectGroundTap) {
        double px = -1, py = -1;
        if (hooks.projectGroundTap(std::atof(arg.c_str()), px, py)) {
          x = px;
          y = py;
        }
      }
      if (x < 0) return waited > 60000 ? fail("no place to tap") : -1;
      x_ = x;
      y_ = y;
      std::printf("%s-sdl: script: a finger at %.0f, %.0f\n", PE_LOG_TAG, x, y);
      sdl::touch("down", x, y);
      sdl::touch("up", x, y);
      phase_ = 2;
      return -1;
    }
    return waited > 400 ? next() : -1;
  }
  if (what == "tap") {
    if (phase_ == 0) {
      double x, y;
      int h;
      if (!pageview::find(sel, text, x, y, h)) return waited > 60000 ? fail("nothing to tap") : -1;
      x_ = x;
      y_ = y;
      std::printf("%s-sdl: script: tap %s at %.0f, %.0f\n", PE_LOG_TAG, sel.c_str(), x, y);
      sdl::touch("down", x, y);
      sdl::touch("up", x, y);
      phase_ = 2;
      return -1;
    }
    return waited > 400 ? next() : -1;
  }
  return fail("what is " + what + "?");
}

}  // namespace fs::sdl
