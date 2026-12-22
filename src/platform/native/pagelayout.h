// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The page view's layout (platform/native/pageview.h): the boxes of the page, laid out as a browser
 * lays them out – block flow, lines of text and inline boxes, flex, grid, absolute and fixed boxes,
 * scrolling boxes – far enough for the game's interface.  What it leaves out: floats (a float is in
 * the flow), tables (blocks), the margins of a parent and its first child collapsing, sticky boxes
 * (static), writing modes; text is not shaped (the native canvas writes each letter on its own).
 */
#pragma once

#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "platform/canvas.h"
#include "platform/native/pagecss.h"
#include "platform/native/pagetree.h"

namespace fs::pageview {

/** a 2D affine transform (as the canvas's setTransform: a b c d e f) */
struct Affine {
  double m[6] = {1, 0, 0, 1, 0, 0};
  Affine then(const Affine& o) const;   // this, then o
  void apply(double x, double y, double& ox, double& oy) const;
  bool invert(Affine& out) const;
  bool identity() const { return m[0] == 1 && m[1] == 0 && m[2] == 0 && m[3] == 1 && m[4] == 0 && m[5] == 0; }
};

/** a piece of a line: text (or the room an inline box's start or end takes), or an atom (an inline-block, a picture …) */
struct Frag {
  struct Box* box = nullptr;   // the text box, or the atom
  std::string text;
  const Style* st = nullptr;
  double x = 0, w = 0;
  /** atoms: their place in the line (top) */
  double y = 0;
  /** the inline boxes it is in (innermost last) */
  std::vector<struct Box*> inlines;
  /** (2.5, lane y) its bidi embedding level (the lowest of its letters') and that of the space before it; odd: its text
   *  is laid right to left (the canvas's direction "rtl" when it is painted) */
  uint8_t level = 0, spaceLevel = 0;
  bool rtl() const { return (level & 1) != 0; }
};

struct Line {
  double y = 0, h = 0, baseline = 0;
  std::vector<Frag> frags;
};

struct Box {
  enum Kind : uint8_t { Element, Text, Anonymous, Generated };
  Kind kind = Element;
  RNode* node = nullptr;   // the element (generated: whose ::before/::after; text: its text node)
  const Style* st = nullptr;
  std::unique_ptr<Style> own;   // (anonymous boxes: their style)
  std::string text;             // text, generated content
  Box* parent = nullptr;
  std::vector<std::unique_ptr<Box>> kids;
  /** replaced: a picture, a canvas, an SVG, a form control */
  bool replaced = false;
  bool inlineLevel = false;

  // layout (relative to `layoutParent`'s border box, before scrolling and relative offsets)
  Box* layoutParent = nullptr;
  double x = 0, y = 0, w = 0, h = 0;
  double margin[4] = {0, 0, 0, 0}, pad[4] = {0, 0, 0, 0}, bord[4] = {0, 0, 0, 0};
  /** what it holds reaches this far (its content box's origin to the far edges) */
  double contentW = 0, contentH = 0;
  /** an absolute box: where it would be in the flow (relative to its parent's border box) */
  double staticX = 0, staticY = 0;
  bool hasStatic = false;
  std::vector<Line> lines;
  /** the intrinsic widths (border box), once worked out */
  double minW = -1, maxW = -1;

  // after the layout: the page's coordinates
  double ax = 0, ay = 0;
  /** where it is clipped (page coordinates under `m`; w < 0: not) */
  struct Clip {
    double x, y, w, h;
    Affine m;
    std::array<double, 4> r{0, 0, 0, 0};
  };
  std::vector<Clip> clips;
  Affine m;   // page → window (the transforms of it and its ancestors)
  double opacity = 1;

  bool outOfFlow() const { return st && st->outOfFlow() && (kind == Element || kind == Generated); }
  bool isScroller() const { return kind == Element && st && st->scrolls(); }
  /** the element this box stands for (the text's or the generated content's owner) */
  RNode* element() const;
};

/** what the layout needs from outside */
struct Env {
  Viewport vp;
  /** measure text in a font (the canvas's) */
  std::function<double(const std::string& font, const std::string& text)> measure;
  /** a picture's size (img src): false while it is not there */
  std::function<bool(const RNode& img, double& w, double& h)> imageSize;
  /** the scroll position the page holds for a scrolling box (laid out: its size and what it holds are known) */
  std::function<void(const struct Box& b, double& left, double& top)> scroll;
};

/** the boxes of a page (`root`: the <html> element, its styles computed) */
std::unique_ptr<Box> build(RNode& root, const Sheets& sheets, const std::function<bool(const RNode&)>& skip);
/** lay them out for the window */
void layout(Box& root, const Env& env);
/** re-run only the placement/scroll/clip pass on an already laid-out box tree */
void reposition(Box& root, const Env& env);
/** call fn for every box, parents first */
void walk(Box& b, const std::function<void(Box&)>& fn);
/** text as written in a style (text-transform) */
std::string transformText(const std::string& s, char how);
/** the selected option's text of a <select> */
std::string selectText(const RNode& select);
/** the text an <input> shows (its value, a password as dots; the placeholder: `placeholder` true) */
std::string inputText(const RNode& input, bool& placeholder);
bool textInput(const RNode& n);

}  // namespace fs::pageview
