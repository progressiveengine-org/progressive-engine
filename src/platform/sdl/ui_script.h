// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Generic scripted UI automation runner for SDL3 / Android host apps (`pe_sdl`).
 *
 * Parses semicolon-separated steps (`wait:MS`, `log:TEXT`, `state:NAME`, `until:SEL[|TEXT]`,
 * `tapif:SEL[|TEXT]`, `key:CODE`, `shot:NAME`, `tap:SEL[|TEXT]`, `tapat:X%,Y%`, `tapground:M`)
 * and feeds synthetic touches/keys through `sdl::touch` and `dom::native::key`.
 */
#pragma once

#include <functional>
#include <string>
#include <vector>

namespace fs::sdl {

struct UiScriptHooks {
  /** Returns current application state name for `state:NAME` steps. */
  std::function<std::string()> stateQuery;
  /** Projects a `tapground:M` distance (metres ahead) to screen CSS `(x, y)`; returns false if unavailable. */
  std::function<bool(double aheadMetres, double& outX, double& outY)> projectGroundTap;
};

class UiScript {
 public:
  UiScript(const std::string& text, const std::string& shot);

  bool active() const { return at_ < steps_.size() || (!steps_.empty() && !said_); }

  /** Advances the script by one frame. Returns `-1` running, `0` completed, `1` failed. */
  int step(const UiScriptHooks& hooks = {});

 private:
  std::vector<std::string> steps_;
  std::string dir_;
  size_t at_ = 0;
  double since_ = -1;
  int phase_ = 0;
  double x_ = 0, y_ = 0;
  bool said_ = false;
};

}  // namespace fs::sdl
