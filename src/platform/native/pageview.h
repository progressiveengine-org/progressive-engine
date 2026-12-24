// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The page, seen without a browser: the native host's page (platform/native/dom_native.cpp) laid out
 * with the site's own style sheets (web/css, as the browser reads them – pagecss.h), painted with the
 * native 2D canvas into one picture, and touched: what a browser does with the interface, for the SDL
 * window (the desktop and Android apps, docs/SDL.md).  Every menu, panel, button and field of the game
 * is the page's; nothing here knows the game.
 *
 *  - layout: pagelayout.h (block flow, lines, flex, grid, absolute/fixed, scrolling boxes); the boxes
 *    are written back to the page, so getBoundingClientRect, clientWidth and scrollHeight answer as a
 *    browser's do;
 *  - painting: backgrounds (colours, gradients), borders, rounded corners, text, SVG (innerHTML and
 *    elements), pictures, canvases, the form controls (buttons, check boxes, radio buttons, sliders,
 *    text fields, selects, progress bars), opacity, 2D transforms, clipping, stacking by z-index;
 *  - touch and mouse: a pointer that lands on the page's interface is the page's – pointerdown /
 *    move / up / click go to the element under it (pointer capture as the page asks), :active holds
 *    while it is down, a finger that moves scrolls the box it is in (the wheel too), a field takes the
 *    focus and the keyboard (SDL's text input: the phone's keyboard), a <select> opens a list of its
 *    options, a slider follows the finger, a label clicks its control.  What lands on nothing of the
 *    interface (the 3D view) is not taken: the window hands it to the canvas as before.
 *
 *  - text: shaped (HarfBuzz – canvas_fonts.h), right-to-left lines ordered by the Unicode Bidirectional
 *    Algorithm (bidi.h, pagelayout.cpp) – 2.5.
 *
 * Not here (yet): :hover, animations and transitions (their end state), blurs and shadows of boxes,
 * scrollbars (a thin bar shows that a box scrolls).
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "platform/dom.h"
#include "platform/overlay.h"

namespace fs::pageview {

/** the picture: RGBA (or BGRA when `bgra == true`), premultiplied, the top row first */
struct Picture {
  const uint8_t* rgba = nullptr;
  int width = 0, height = 0;
  uint64_t version = 0;
  bool bgra = false;
};

/**
 * Show the page: read the style sheets the site links (`siteBase`: the address the site's files are
 * mounted at – the css folder under it), and set the SDL window's hooks (platform/overlay.h) to paint and
 * touch it.  `view`: the 3D canvas (the page's #view – not painted, and what is not the interface's).
 */
void install(const dom::El& view, const std::string& siteBase);
/** take the hooks away again (the page goes) */
void uninstall();

/** the window's safe area (env(safe-area-inset-*): top right bottom left, CSS pixels) */
void safeArea(double top, double right, double bottom, double left);

/** paint the page for a window of width × height CSS pixels, `ratio` picture pixels to each */
Picture paint(int width, int height, double ratio, bool allowBgra = false);

/**
 * 3.1.6: Register a `<canvas>` element handle that is composited directly on the GPU beneath the DOM overlay
 * (0 clears). While registered, pageview preserves its layout & hit-testing but skips CPU-copying its pixels
 * into the DOM overlay and ignores its canvas version so GPU map gestures never trigger full DOM repaints.
 */
void setGpuCanvas(int canvasElement);
int gpuCanvas();

// what the window hands over (CSS pixels)
/** a pointer: true – the page's interface takes it (and what follows of it) */
bool pointer(const OverlayPointer& p, bool mouse);
/** the wheel: true – the interface took it */
bool wheel(double x, double y, double dx, double dy);
/** text typed (SDL's text input): true – a field took it */
bool text(const std::string& typed);
/** a key: true – a field took it (the game does not see it) */
bool key(const std::string& code, bool down);
/** a field has the focus: the window shows the keyboard (on a phone) */
bool wantsText();

// for the tests and the scripted runs (main_sdl --script)
/** lay the page out now for a window of that size (CSS pixels) */
void layoutNow(int width, int height);
/** the element at a point of the window (0: none of the interface) */
int elementAt(double x, double y);
/** the first element shown whose text contains `text` (and that matches `selector`; text empty: the first that matches) – its box's middle */
bool find(const std::string& selector, const std::string& text, double& x, double& y, int& handle);
/** what is shown: one line an element (its tag, classes, box), indented – for a run that failed */
std::string describe(size_t maxLines = 400);
/** the style sheets read (how many rules) */
size_t rules();
/** for the tests: style sheets of their own instead of the site's */
void useSheets(const std::vector<std::string>& css);

}  // namespace fs::pageview
