// SPDX-License-Identifier: AGPL-3.0-only
// Origin: src/ui/touchstick.ts @ v1.7.7
#include "input/touchstick.h"

#include <algorithm>
#include <cmath>
#include <memory>

#include "core/js.h"
#include "platform/plat.h"

namespace fs {

namespace {

const char* const STYLE = R"css(
#ui.stickmode .touch .steer, #ui.stickmode .touch .pedal, #ui.stickmode .touch .ind-l, #ui.stickmode .touch .ind-r,
#ui.stickmode .touch .gear-up, #ui.stickmode .touch .gear-dn, #ui.stickmode .touch .hb, #ui.stickmode .touch .tram-rev, #ui.stickmode .touch .tram-doors, #ui.stickmode .touch .ap { display: none !important; }
.tstick-zone { position: absolute; z-index: 5; left: 0; top: 34%; width: 46%; bottom: 0; pointer-events: auto; touch-action: none; }
.tstick-zone[hidden] { display: none !important; }
.tstick { position: absolute; z-index: 6; left: calc(max(12px, env(safe-area-inset-left)) + 68px); bottom: max(4vh, env(safe-area-inset-bottom)); width: min(36vw, 30vh, 150px); aspect-ratio: 1; border-radius: 50%;
  background: radial-gradient(circle, rgba(255, 255, 255, 0.08) 0%, rgba(255, 255, 255, 0.08) 46%, rgba(20, 28, 38, 0.45) 48%, rgba(20, 28, 38, 0.52) 100%);
  border: 2px solid rgba(255, 255, 255, 0.5); pointer-events: auto; touch-action: none; opacity: var(--touch-opacity, 0.8); transition: border-color 0.12s, box-shadow 0.12s; }
.tstick.floating { opacity: 0.96; border-color: rgba(255, 255, 255, 0.78); box-shadow: 0 0 18px rgba(0, 0, 0, 0.35); }
.tstick.zone-walk { border-color: rgba(120, 220, 255, 0.8); }
.tstick.zone-jog { border-color: rgba(255, 204, 0, 0.88); }
.tstick.zone-sprint, .tstick.sprint-lock { border-color: rgba(255, 132, 0, 0.96); box-shadow: 0 0 16px rgba(255, 152, 0, 0.48); }
.tstick.floating::before { content: "▲"; position: absolute; left: 50%; top: -24px; transform: translateX(-50%); font-size: 13px; font-weight: 700; color: rgba(255, 204, 0, 0.72); pointer-events: none; }
.tstick.sprint-lock::before { content: "🔒"; color: #ffcc00; }
.tstick > i { position: absolute; left: 50%; top: 50%; width: 42%; height: 42%; margin: -21% 0 0 -21%; border-radius: 50%; background: rgba(255, 204, 0, 0.92); box-shadow: 0 2px 8px rgba(0, 0, 0, 0.4); pointer-events: none; }
.tstick-btn { position: absolute; z-index: 6; width: 52px; height: 52px; border-radius: 50%; padding: 0; background: rgba(20, 28, 38, 0.75); border: 1px solid rgba(255, 255, 255, 0.5);
  color: #fff; font-size: 20px; font-weight: 700; pointer-events: auto; touch-action: none; display: flex; align-items: center; justify-content: center; }
.tstick-btn.on { background: var(--accent, #ffcc00); color: #111; }
/* (a display rule above beats the hidden attribute: hidden buttons and the hidden stick must really go) */
.tstick-btn[hidden], .tstick[hidden] { display: none !important; }
.tstick-badge { position: absolute; z-index: 7; left: 50%; top: calc(max(10px, env(safe-area-inset-top)) + 76px); transform: translateX(-50%); padding: 6px 14px; border-radius: 16px;
  background: rgba(10, 16, 24, 0.82); color: #fff; font-weight: 700; font-size: 15px; pointer-events: none; transition: opacity 0.3s; }
)css";

bool styled = false;

}  // namespace

TouchStick::TouchStick(dom::El root_, Input& input_, const std::function<std::string(const std::string& key)>& t) : root(root_), input(input_) {
  if (!styled) {
    styled = true;
    const dom::El st = dom::el("style");
    st.textContent(STYLE);
    // (document.head)
    dom::querySelector("head").append(st);
  }
  zone = dom::el("div");
  zone.className("tstick-zone");
  zone.hidden(true);

  pad = dom::el("div");
  pad.className("tstick");
  pad.hidden(true);
  knob = dom::el("i");
  pad.append(knob);

  const dom::El pad_ = pad;
  const dom::El zone_el = zone;

  const auto moveOnPad = [this, pad_](dom::Event& e) {
    const dom::Rect r = pad_.getBoundingClientRect();
    const double rad = r.width > 1.0 ? r.width / 2.0 : activeRad_;
    const double dx = e.clientX - (r.left + rad);
    const double dy = -(e.clientY - (r.top + rad));
    updateFromOffset(dx, dy, rad);
  };

  const auto moveFloating = [this](dom::Event& e) {
    const double dx = e.clientX - anchorX_;
    const double dy = -(e.clientY - anchorY_);
    updateFromOffset(dx, dy, activeRad_);
  };

  const auto release = [this](dom::Event& e) {
    if (e.pointerId != finger) return;
    finger = -1;
    centre();
  };

  // Floating left-side touch capture zone: centers the virtual stick under the thumb on touch-down
  zone.on("pointerdown", [this, pad_, zone_el](dom::Event& e) {
    e.preventDefault();
    e.stopPropagation();
    if (finger >= 0) return;
    finger = e.pointerId;
    floating_ = true;
    const dom::Rect pr = pad_.getBoundingClientRect();
    activeRad_ = pr.width > 1.0 ? pr.width / 2.0 : 75.0;
    const dom::Rect rr = root.getBoundingClientRect();
    anchorX_ = e.clientX;
    anchorY_ = e.clientY;
    if (rr.width > activeRad_ * 2.5 && rr.height > activeRad_ * 2.5) {
      anchorX_ = std::clamp(anchorX_, rr.left + activeRad_ + 8.0, rr.left + rr.width * 0.48);
      anchorY_ = std::clamp(anchorY_, rr.top + activeRad_ + 8.0, rr.top + rr.height - activeRad_ - 8.0);
    }
    pad_.style("left", jsStr(anchorX_ - activeRad_) + "px");
    pad_.style("top", jsStr(anchorY_ - activeRad_) + "px");
    pad_.style("bottom", "auto");
    pad_.addClass("floating");
    zone_el.setPointerCapture(e.pointerId);
    updateFromOffset(0, 0, activeRad_);
  });
  zone.on("pointermove", [this, moveFloating](dom::Event& e) {
    if (e.pointerId == finger && floating_) moveFloating(e);
  });
  zone.on("pointerup", release);
  zone.on("pointercancel", release);

  // Direct touch on the stick pad (preserves exact compatibility with fixed positioning and unit tests)
  pad.on("pointerdown", [this, pad_, moveOnPad](dom::Event& e) {
    e.preventDefault();
    e.stopPropagation();
    if (finger >= 0) return;
    finger = e.pointerId;
    floating_ = false;
    pad_.setPointerCapture(e.pointerId);
    moveOnPad(e);
  });
  pad.on("pointermove", [this, moveOnPad](dom::Event& e) {
    if (e.pointerId == finger && !floating_) moveOnPad(e);
  });
  pad.on("pointerup", release);
  pad.on("pointercancel", release);

  const auto button = [](const std::string& label, const std::string& title, const std::string& left, const std::string& bottom) {
    const dom::El b = dom::el("button");
    b.type("button");
    b.className("tstick-btn");
    b.textContent(label);
    b.title(title);
    b.setAttribute("aria-label", title);
    b.style("left", left);
    b.style("bottom", bottom);
    b.hidden(true);
    return b;
  };
  // (to the right of the stick, where the pedals were)
  const std::string beside = "calc(max(12px, env(safe-area-inset-left)) + 68px + min(36vw, 30vh, 150px) + 14px)";
  const std::string low = "max(4vh, env(safe-area-inset-bottom))";
  const std::string high = "calc(max(4vh, env(safe-area-inset-bottom)) + 62px)";
  run = button("🏃", t("walk.run"), beside, low);
  run.on("pointerdown", [this](dom::Event& e) {
    e.preventDefault();
    e.stopPropagation();
    input.runToggle = !input.runToggle;
    if (!input.runToggle) {
      sprintLocked_ = false;
      pad.removeClass("sprint-lock");
    }
    input.touched();
  });
  up = button("▲", t("fly.up"), beside, high);
  down = button("▼", t("fly.down"), beside, low);
  const auto hold = [this](const dom::El& b, const std::string& code) {
    const std::shared_ptr<bool> held = std::make_shared<bool>(false);
    const auto up_ = [this, held, code] {
      if (*held) input.press(code, false);
      *held = false;
    };
    b.on("pointerdown", [this, b, held, code](dom::Event& e) {
      e.preventDefault();
      e.stopPropagation();
      // (the pointer may be gone already: the host lets that pass)
      b.setPointerCapture(e.pointerId);
      *held = true;
      input.press(code, true);
    });
    b.on("pointerup", up_);
    b.on("pointercancel", up_);
  };
  hold(up, "FlyUp");
  hold(down, "FlyDown");
  badgeEl = dom::el("div");
  badgeEl.className("tstick-badge");
  badgeEl.style("opacity", "0");
  root.append(zone, pad, run, up, down, badgeEl);
}

void TouchStick::updateZoneClasses(int z) {
  if (z == zone_) return;
  zone_ = z;
  pad.toggleClass("zone-walk", z == 1);
  pad.toggleClass("zone-jog", z == 2);
  pad.toggleClass("zone-sprint", z == 3);
}

void TouchStick::updateFromOffset(double dx, double dy, double rad) {
  const double safeRad = std::max(1.0, rad);
  const double x = dx / safeRad;
  const double y = dy / safeRad;
  const double l = std::hypot(x, y);
  const double m = jsMin(l, 1);
  const double ux = l > 1e-6 ? x / l : 0;
  const double uy = l > 1e-6 ? y / l : 0;
  // Continuous analog radial zones: deadzone <0.12, walk 0.12..0.52, jog 0.52..0.90, sprint >0.90
  const double k = m < 0.12 ? 0 : jsMin(1, (m - 0.12) / 0.78);
  input.stick.x = ux * k;
  input.stick.y = uy * k;
  input.touched();

  if (use == "walk") {
    // Upward drag sprint lock past the upper rim
    if (y > 1.35 && std::abs(x) < 0.50) {
      if (!sprintLocked_) {
        sprintLocked_ = true;
        input.runToggle = true;
        pad.addClass("sprint-lock");
      }
    } else if (y < -0.25 && sprintLocked_) {
      // Pulling stick backward releases sprint lock
      sprintLocked_ = false;
      input.runToggle = false;
      pad.removeClass("sprint-lock");
    }

    // Temporary sprint while stretching the floating stick past outer radius (> 1.05)
    if (floating_ && !sprintLocked_) {
      const bool wantDragSprint = (l > 1.05 && y > 0.25);
      if (wantDragSprint && !dragSprint_) {
        dragSprint_ = true;
        preDragRun_ = input.runToggle;
        input.runToggle = true;
      } else if (!wantDragSprint && dragSprint_) {
        dragSprint_ = false;
        input.runToggle = preDragRun_;
      }
    }

    const int nextZone = (k <= 0.0) ? 0 : ((sprintLocked_ || dragSprint_ || input.runToggle || l > 1.05) ? 3 : (k > 0.52 ? 2 : 1));
    updateZoneClasses(nextZone);
  } else {
    updateZoneClasses(0);
  }

  knob.style("transform", "translate(" + jsStr(ux * m * safeRad * 0.62) + "px, " + jsStr(-uy * m * safeRad * 0.62) + "px)");
}

void TouchStick::centre() {
  input.stick.x = 0;
  input.stick.y = 0;
  knob.style("transform", "");
  if (dragSprint_ && !sprintLocked_) {
    input.runToggle = preDragRun_;
  }
  dragSprint_ = false;
  if (floating_) {
    floating_ = false;
    pad.removeClass("floating");
    pad.style("left", "");
    pad.style("top", "");
    pad.style("bottom", "");
  }
  updateZoneClasses(sprintLocked_ ? 3 : 0);
}

void TouchStick::frame(const StickUse& use_) {
  if (use_ != use) {
    use = use_;
    pad.hidden(!use_);
    zone.hidden(!use_);
    root.toggleClass("stickmode", use_.has_value());
    const bool noFly = use_ != "fly";
    down.hidden(noFly);
    up.hidden(noFly);
    run.hidden(use_ != "walk");
    if (!use_) {
      finger = -1;
      sprintLocked_ = false;
      pad.removeClass("sprint-lock");
      centre();
    }
  }
  if (use_ == "walk") {
    if (!input.runToggle && sprintLocked_) {
      sprintLocked_ = false;
      pad.removeClass("sprint-lock");
    }
    run.toggleClass("on", input.runToggle);
  }
  if (badgeUntil > 0 && plat::nowMs() > badgeUntil) {
    badgeUntil = 0;
    badgeEl.style("opacity", "0");
  }
}

void TouchStick::badge(const std::string& text, double ms) {
  badgeEl.textContent(text);
  badgeEl.style("opacity", "1");
  badgeUntil = plat::nowMs() + ms;
}

}  // namespace fs
