// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The page in memory (dom_native.cpp) as the native page view reads it (platform/native/pageview:
 * the SDL window lays the page out and paints it).  Read-only for everyone but dom_native.cpp, except
 * for the boxes the layout writes back (`placed`) – what getBoundingClientRect, clientWidth and
 * scrollHeight answer then.
 */
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace fs::dom::tree {

struct Listener {
  std::string type;
  int id;
  int flags;
};

struct Node {
  std::string tag;
  /** text nodes: their text */
  std::string data;
  std::map<std::string, std::string> props, attrs, styles;
  std::vector<std::string> classes;
  std::vector<int> kids;
  int parent = 0;
  std::vector<Listener> listeners;
  std::map<std::string, int> handlers;
  double rect[4] = {0, 0, 0, 0};
  /** what the layout found: scrollWidth, scrollHeight (0: not laid out) */
  double scrollSize[2] = {0, 0};
  bool connectedRoot = false;
  int refs = 0;
};

/** the element of a handle (nullptr: none) */
const Node* get(int h);
/** <html>, <body> */
int html();
int body();
/** the element with the focus (0: none) */
int focused();
/** changes whenever the page does (its tree, an element's properties, attributes, classes or style, the focus) */
uint64_t version();
/** changes when only scroll offsets (scrollTop / scrollLeft) change */
uint64_t scrollVersion();
/** (dom_native.cpp) the page changed */
void touch();
/** (dom_native.cpp) only a scroll offset changed */
void touchScroll();
/** the layout's answer for an element: its box (CSS pixels, from the window's top left) and what it holds */
void placed(int h, double left, double top, double width, double height, double scrollWidth, double scrollHeight);

}  // namespace fs::dom::tree
