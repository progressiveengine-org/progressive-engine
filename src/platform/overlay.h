// SPDX-License-Identifier: AGPL-3.0-only
/**
 * A picture over the 3D frame, for a host that has no page to show the interface
 * (the SDL window: platform/sdl).  Whoever paints the interface (the HUD of the native
 * 2D canvas) sets the hook; the window draws what it hands back over each frame,
 * stretched over the whole window.  Unset, or empty: nothing is drawn over the frame.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <string>

namespace fs {

struct OverlayImage {
  /** width × height pixels, RGBA, 8 bits each, premultiplied alpha, the top row first (nullptr: nothing) */
  const uint8_t* rgba = nullptr;
  int width = 0, height = 0;
  /** changes whenever the pixels do (the window uploads them again only then) */
  uint64_t version = 0;
};

/** what draws the picture (empty: no picture) */
inline std::function<OverlayImage()> sdlOverlayHook;

/** the picture to draw over this frame (empty: none) */
inline OverlayImage sdlOverlay() { return sdlOverlayHook ? sdlOverlayHook() : OverlayImage{}; }

/** a finger or the mouse on the window (CSS pixels, as innerWidth/innerHeight count them) */
struct OverlayPointer {
  /** "down", "move", "up" or "cancel" */
  std::string type;
  /** which finger (the mouse: -1) */
  int64_t id = 0;
  double x = 0, y = 0;
  /** (2.5, lane d) the mouse's button that came down: 0 left, 1 middle, 2 right (a finger: 0) */
  int button = 0;
};

/**
 * What the picture over the frame does with a pointer (its own controls: the touch controls of
 * platform/native/pageview: the page).  Offered each pointer as it comes down: true – the overlay takes it, and it and all
 * that follows of it (moves, up) are the overlay's alone; the page does not see them.
 */
inline std::function<bool(const OverlayPointer&)> sdlOverlayPointerHook;

/** the wheel over the window (CSS pixels, the browser's deltas): true – the overlay took it (a box of the page scrolled) */
inline std::function<bool(double x, double y, double dx, double dy)> sdlOverlayWheelHook;
/** text the keyboard typed (SDL's text input): true – a field of the overlay took it */
inline std::function<bool(const std::string& text)> sdlOverlayTextHook;
/** a key (the browser's code): true – the overlay took it (a field being typed in), the page does not see it */
inline std::function<bool(const std::string& code, bool down)> sdlOverlayKeyHook;
/** whether a field of the overlay waits for text (the window then asks for the keyboard – on a phone, the one on the screen) */
inline std::function<bool()> sdlOverlayWantsText;

}  // namespace fs
