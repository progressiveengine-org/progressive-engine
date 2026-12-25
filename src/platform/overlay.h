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
#include <vector>

namespace fs {

struct OverlayImage {
  /** width × height pixels, RGBA (or BGRA when `bgra == true`), 8 bits each, premultiplied alpha, top row first */
  const uint8_t* rgba = nullptr;
  int width = 0, height = 0;
  /** changes whenever the pixels do (the window uploads them again only then) */
  uint64_t version = 0;
  /** true when pixel bytes are stored in native premultiplied BGRA order (swizzled on GPU for zero-copy upload) */
  bool bgra = false;
};

/** 3.1.6: Hardware-accelerated textured quad drawn directly in OpenGL ES 3.0 beneath the DOM overlay (e.g. satellite tiles & map base). */
struct GpuMapQuad {
  /** Handle of a canvas element (`fromCanvas == true`) or decoded `Image` (`fromCanvas == false`). */
  int handle = 0;
  bool fromCanvas = false;
  /** Pixel revision for canvas sources (immutable Images upload once per handle). */
  uint64_t version = 0;
  /** Four destination corners in CSS pixels: TL(0,1), TR(2,3), BR(4,5), BL(6,7). */
  float dst[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  /** Source texture UV rectangle: u0, v0, u1, v1. */
  float uv[4] = {0.0f, 0.0f, 1.0f, 1.0f};
  float alpha = 1.0f;
  bool linear = true;
};

/** 3.1.6: Hardware-accelerated anti-aliased vector polyline drawn in OpenGL ES 3.0 above map quads. */
struct GpuMapPolyline {
  /** Screen-space CSS pixel coordinates (x0, y0, x1, y1, ...; NaN breaks stroke). */
  std::vector<float> pts;
  float width = 4.0f;
  float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
  /** Optional dark outer casing drawn beneath the core stroke (0 = disabled). */
  float casingWidth = 0.0f;
  float cr = 0.03f, cg = 0.06f, cb = 0.10f, ca = 0.88f;
};

/** 3.1.6: Hardware-accelerated anti-aliased circular marker drawn in OpenGL ES 3.0 above map polylines. */
struct GpuMapCircle {
  float x = 0.0f, y = 0.0f;
  float radius = 6.0f;
  float borderWidth = 2.0f;
  float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
  float br = 0.04f, bg = 0.08f, bb = 0.14f, ba = 1.0f;
};

/** 3.1.6: Complete GPU-composited map frame rendered natively by the SDL/GLES 3.0 host underneath the DOM UI. */
struct GpuMapFrame {
  bool active = false;
  float cssWidth = 0.0f, cssHeight = 0.0f;
  float bgR = 0.086f, bgG = 0.125f, bgB = 0.169f, bgA = 1.0f;
  std::vector<GpuMapQuad> quads;
  std::vector<GpuMapPolyline> polylines;
  std::vector<GpuMapCircle> circles;
};

/** True while an OpenGL ES 3.0 host window capable of rendering `sdlGpuUnderlayHook` is open. */
inline bool sdlGpuUnderlaySupported = false;

/**
 * Optional anonymous host timing counters (populated only while `enabled == true`).
 * Strictly numeric timings and counts only — contains zero device, OS, GPU, screen-size, or user identity data.
 */
struct SdlPerfCounters {
  bool enabled = false;
  double lastUnderlayMs = 0.0;
  double lastOverlayPaintMs = 0.0;
  double lastOverlayUploadMs = 0.0;
  double lastBlitMs = 0.0;
  uint64_t overlayUploads = 0;
  uint64_t underlayTexUploads = 0;
  uint64_t underlayTexEvictions = 0;
  uint32_t underlayQuads = 0;
  uint32_t underlayPolylines = 0;
  uint32_t underlayCircles = 0;
};
inline SdlPerfCounters sdlPerfCounters;

/** Returns the active GPU map underlay frame (or nullptr / inactive when not showing the fullscreen map). */
inline std::function<const GpuMapFrame*()> sdlGpuUnderlayHook;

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
