// SPDX-License-Identifier: AGPL-3.0-only
// LINK: platform core
/**
 * A new page in the same process (2.2.3, the Android emulator check of 57eeab1): Android makes the
 * activity anew when the screen turns, and the SDL host's main – the game – runs a second time in the
 * same process.  What the first game left waiting in the native host – timers, soon(), answers of
 * fetch() (also one still on the network), animation frames, observers, handlers on window and
 * document – must not run into the second, once plat::native::forgetPage() and dom::native::reset()
 * (main_sdl.cpp, after the game has gone) have been called.  The second page's own work runs as before.
 */
#include <atomic>
#include <cstdio>
#include <string>
#include <thread>

#include "platform/dom.h"
#include "platform/frame.h"
#include "platform/native/maps_native.h"
#include "platform/native/dom_native.h"
#include "platform/native/native.h"
#include "platform/plat.h"

using namespace fs;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "  ok  " : "  FAIL", what.c_str());
  if (!ok) failures++;
}

/** what the old page's callbacks reached: a game that is gone */
struct OldGame {
  int* runs;
  void touch() { (*runs)++; }
};

}  // namespace

int main() {
  std::atomic<bool> letGo{false};
  std::atomic<int> asked{0};
  plat::native::useNetwork(true);
  // (a network that answers when it is let go: the first page's request is on the wire when the page goes)
  plat::native::setNetwork([&](const plat::Request& q) {
    asked++;
    while (!letGo) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    plat::Response r;
    r.status = 200;
    r.body.assign(q.url.begin(), q.url.end());
    return r;
  });

  int oldRuns = 0;
  {
    // --- the first page: the game starts, asks for things and goes before they come ---
    OldGame* game = new OldGame{&oldRuns};
    plat::setTimeout([game] { game->touch(); }, 0);
    plat::setTimeout([game] { game->touch(); }, 50);
    plat::soon([game] { game->touch(); });
    plat::requestAnimationFrame([game](double) { game->touch(); });
    dom::window().on("resize", [game] { game->touch(); });
    dom::document().on("visibilitychange", [game] { game->touch(); });
    dom::El old = dom::el("div");
    dom::body().append(old);
    old.on("click", [game] { game->touch(); });
    [](OldGame* g) -> Task<void> {
      plat::Response r = co_await plat::fetch("https://example.invalid/tile/1");
      g->touch();
    }(game).detach();
    while (asked == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    // (the game goes; main_sdl.cpp then empties the page)
    delete game;
    plat::native::forgetPage();
    dom::native::reset();
  }
  check(dom::body().children().empty(), "the page is empty after dom::native::reset()");
  // (only the request on the wire is left: its answer will be dropped)
  check(plat::native::pending() - plat::native::networkBusy() == 0 && plat::native::networkBusy() == 1,
        "nothing of the old page waits but its request on the wire (pending " + std::to_string(plat::native::pending()) + ", network " +
            std::to_string(plat::native::networkBusy()) + ")");

  // --- the second page: its own things run, the old page's do not ---
  letGo = true;   // (the old answer comes now)
  int newRuns = 0;
  plat::setTimeout([&] { newRuns++; }, 0);
  plat::soon([&] { newRuns++; });
  plat::requestAnimationFrame([&](double) { newRuns++; });
  dom::window().on("resize", [&] { newRuns++; });
  std::string got;
  [](int* runs, std::string* got) -> Task<void> {
    plat::Response r = co_await plat::fetch("https://example.invalid/tile/2");
    got->assign(r.body.begin(), r.body.end());
    (*runs)++;
  }(&newRuns, &got).detach();
  const double until = plat::nowMs() + 3000;
  while ((newRuns < 4 || plat::native::networkBusy() > 0) && plat::nowMs() < until) {
    plat::native::pump();
    plat::native::runFrames();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  dom::native::dispatch(dom::window(), "resize");
  dom::native::dispatch(dom::document(), "visibilitychange");
  // (and a while longer: the old timer of 50 ms and the old answer would have come by now)
  for (int i = 0; i < 20; i++) {
    plat::native::pump();
    plat::native::runFrames();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  check(oldRuns == 0, "nothing of the old page ran (" + std::to_string(oldRuns) + " times)");
  check(newRuns == 5, "the new page's timer, soon, frame, fetch and resize ran (" + std::to_string(newRuns) + " of 5)");
  check(got == "https://example.invalid/tile/2", "the new page's fetch got its answer (" + got + ")");
  check(plat::native::networkBusy() == 0, "the network is not busy any more (" + std::to_string(plat::native::networkBusy()) + ")");
  std::printf("%s\n", failures ? "pagereset_test: FAILED" : "pagereset_test: passed");
  return failures ? 1 : 0;
}
