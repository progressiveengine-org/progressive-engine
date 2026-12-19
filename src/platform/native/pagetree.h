// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The page view's copy of the page (platform/native/pageview.h): the elements of the page in memory
 * (dom_tree.h) as the style sheets and the layout see them – each element's attributes and properties
 * as attributes, what an innerHTML holds parsed into elements of its own, an SVG kept as its markup (it
 * is painted as a picture) – with the computed style and the box each one gets.
 */
#pragma once

#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "platform/native/pagecss.h"

namespace fs::pageview {

struct Box;

struct RNode {
  /** the page's element (0: an element of an innerHTML, or text) */
  int h = 0;
  /** lower case; "#text" for text */
  std::string tag;
  std::string text;
  std::string id;
  std::vector<std::string> classes;
  /** attributes and properties (a true boolean property: "") */
  std::map<std::string, std::string> attrs;
  std::map<std::string, std::string> inlineStyle;
  RNode* parent = nullptr;
  std::vector<std::unique_ptr<RNode>> kids;
  /** an <svg>: its markup (painted as a picture) */
  std::string svg;

  // what the selectors ask
  bool isText() const { return tag == "#text"; }
  bool has(const std::string& attr) const { return attrs.count(attr) > 0; }
  std::string attr(const std::string& name) const {
    auto it = attrs.find(name);
    return it == attrs.end() ? std::string() : it->second;
  }
  bool hasClass(const std::string& c) const {
    for (const std::string& x : classes)
      if (x == c) return true;
    return false;
  }

  // the cascade's answer
  Style style;
  std::unordered_map<std::string, std::string> vars;
  std::unique_ptr<Style> before, after, placeholder;
  /** the page's focus is here, a pointer holds it down */
  bool focused = false, active = false;
};

/** the page's states that selectors ask (set by the page view before the styles are computed) */
struct States {
  int focused = 0;
  /** the elements a pointer is down on (and their ancestors: :active) */
  std::vector<int> active;
};
extern States states;

/** (pagecss.cpp) :focus-within */
bool focusWithin(const RNode& n);

/** a fragment of HTML (innerHTML) as elements under `parent` */
void parseMarkup(const std::string& html, RNode& parent);

}  // namespace fs::pageview
