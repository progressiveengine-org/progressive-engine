// SPDX-License-Identifier: AGPL-3.0-only
/** The page view's layout (pagelayout.h), and the markup of an innerHTML (pagetree.h). */
/*
 * Native HTML/CSS layout engine (`fs::pageview`)
 *
 * Pipeline role & callers:
 *   Browser-less layout engine powering the `fahrsim-sdl` desktop/Android UI
 *   overlay and native tests (`pageview.cpp`: `paint()`, `layoutNow()`). The host
 *   snapshots `dom::tree` into `RNode` trees (`parseMarkup` handles `innerHTML` and
 *   keeps `<svg>` markup verbatim), cascades UA + site CSS (`Sheets::compute()`),
 *   builds a normalized `Box` tree (`build()`), runs `layout()`, and paints via the
 *   native 2D canvas. `layout()` runs a single-threaded, non-reentrant four-phase
 *   pass (binding file-scoped `Env* E`): (1) reset cached `minW`/`maxW` and parent
 *   links, (2) in-flow `layoutBox(root, ...)`, (3) `layoutAbsolute` (depth <= 200),
 *   and (4) top-down `placeAll` (page coords, clips, transforms, opacity, inlines).
 *
 * Box-tree normalization & supported CSS layout modes:
 *   - Box tree (`build`, `addKids`, `fixKids`): expands `::before`/`::after` boxes
 *     (with `\x01` `counter()` index substitution), flattens `display: contents`,
 *     hides closed `<details>` beyond `<summary>`, and wraps mixed inline/block
 *     runs or flex/grid text runs in `Box::Anonymous` blocks.
 *   - Sizing (`intrinsicWidths`, `intrinsic`): memoized border-box `minW`/`maxW`,
 *     `border-box`, `aspect-ratio`, min/max clamps, replaced `img`/`canvas`/`svg`/UI
 *     controls, and `min-height` growth re-layout for auto-height flex/grid boxes.
 *   - Block flow (`layoutBlocks`): adjacent-sibling vertical margin collapse (no
 *     parent/child collapse), horizontal `margin: auto`, RTL, static-pos capture.
 *   - Inline & lines (`layoutInline`, `flatten`, `words`): `white-space` modes,
 *     `text-transform`, CJK breaks (`0xe3..0xe9`), `break-anywhere` UTF-8 splitting,
 *     `vertical-align`, `text-align`, `ellipsis`, `-webkit-line-clamp`, UAX #9 bidi.
 *   - Flexbox (`layoutFlex`): `row`/`column`, wrap, reverse+RTL, `order`, `gap`,
 *     auto min-main, 6-round grow/shrink freeze solver, auto margins, cross stretch.
 *   - CSS Grid (`layoutGrid`): `repeat(auto-fill, minmax())`, named `areas`,
 *     explicit/negative lines & spans, 4-round `fr` solver, `auto` track sizing,
 *     definite-height row distribution, item alignment, and RTL column mirroring.
 *   - Positioning, transforms & scrolling (`layoutAbsolute`, `placeAll`): `absolute`
 *     (nearest positioned/transformed ancestor), `fixed` (viewport; resets clips
 *     and transforms), `relative` offsets (`sticky` is static; no floats/tables),
 *     center-pivot 2D `Affine` with `%` translate, `Env::scroll`, `Box::Clip` stacks.
 *
 * Box-model writeback contract (`dom_native`):
 *   After `layout()`, `pageview.cpp` extends scroller `contentW`/`contentH`, maps
 *   `(ax, ay)` through `Box::m`, scales `(w, h)` by matrix column norms, computes
 *   `scrollWidth`/`scrollHeight` as `max(paddingBox, contentBox + padding)`, and
 *   calls `dom::tree::placed()` (skipping the 3D `#view` handle) so `dom_native.cpp`
 *   answers `getBoundingClientRect`, `clientWidth`, and `scrollHeight` accurately.
 *
 * Text measurement, HarfBuzz shaping & font fallback invariants:
 *   Advance widths route through `Env::measure(st.font(), text)` -> cached 1x1
 *   `Ctx2D::measureText` -> `canvas_fonts.h` (HarfBuzz shaping for Latin, Arabic,
 *   Devanagari, Bengali via bundled Noto/Roboto fonts plus system CJK fallback).
 *   `measure()` adds `letterSpacing` per UTF-8 code point; line ascent/descent use
 *   fixed `0.93 * fontSize` and `0.25 * fontSize` ratios. `bidiLevels` (`bidi.h`,
 *   SheenBidi) runs per paragraph with `U+FFFC` atom placeholders, and `reorderLine`
 *   applies rule L2 visually while preserving `Frag::level` for RTL canvas painting.
 */
#include "platform/native/pagelayout.h"

#include "platform/native/bidi.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace fs::pageview {

// ------------------------------------------------------------------------------------- the markup

namespace {

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f'; }

std::string lowerOf(std::string s) {
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

void utf8(std::string& out, unsigned long cp) {
  if (cp < 0x80) out += static_cast<char>(cp);
  else if (cp < 0x800) {
    out += static_cast<char>(0xc0 | (cp >> 6));
    out += static_cast<char>(0x80 | (cp & 0x3f));
  } else if (cp < 0x10000) {
    out += static_cast<char>(0xe0 | (cp >> 12));
    out += static_cast<char>(0x80 | ((cp >> 6) & 0x3f));
    out += static_cast<char>(0x80 | (cp & 0x3f));
  } else {
    out += static_cast<char>(0xf0 | (cp >> 18));
    out += static_cast<char>(0x80 | ((cp >> 12) & 0x3f));
    out += static_cast<char>(0x80 | ((cp >> 6) & 0x3f));
    out += static_cast<char>(0x80 | (cp & 0x3f));
  }
}

std::string entities(const std::string& s) {
  if (s.find('&') == std::string::npos) return s;
  std::string out;
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] != '&') {
      out += s[i];
      continue;
    }
    const size_t semi = s.find(';', i);
    if (semi == std::string::npos || semi - i > 10) {
      out += s[i];
      continue;
    }
    const std::string name = s.substr(i + 1, semi - i - 1);
    unsigned long cp = 0;
    if (!name.empty() && name[0] == '#') cp = name.size() > 1 && (name[1] == 'x' || name[1] == 'X') ? std::strtoul(name.c_str() + 2, nullptr, 16) : std::strtoul(name.c_str() + 1, nullptr, 10);
    else if (name == "amp") cp = '&';
    else if (name == "lt") cp = '<';
    else if (name == "gt") cp = '>';
    else if (name == "quot") cp = '"';
    else if (name == "apos") cp = '\'';
    else if (name == "nbsp") cp = 0xa0;
    else if (name == "shy") cp = 0xad;
    else if (name == "ndash") cp = 0x2013;
    else if (name == "mdash") cp = 0x2014;
    else if (name == "hellip") cp = 0x2026;
    else if (name == "times") cp = 0xd7;
    else if (name == "middot") cp = 0xb7;
    else if (name == "rarr") cp = 0x2192;
    else if (name == "larr") cp = 0x2190;
    else if (name == "copy") cp = 0xa9;
    else if (name == "deg") cp = 0xb0;
    if (!cp) {
      out += s[i];
      continue;
    }
    utf8(out, cp);
    i = semi;
  }
  return out;
}

bool voidTag(const std::string& t) {
  static const char* tags[] = {"br", "img", "input", "hr", "meta", "link", "wbr", "source", "col", "area", "base", "embed", "track", "param"};
  for (const char* x : tags)
    if (t == x) return true;
  return false;
}

}  // namespace

void parseMarkup(const std::string& html, RNode& parent) {
  RNode* cur = &parent;
  size_t i = 0;
  auto addText = [&](const std::string& t) {
    if (t.empty()) return;
    auto n = std::make_unique<RNode>();
    n->tag = "#text";
    n->text = entities(t);
    n->parent = cur;
    cur->kids.push_back(std::move(n));
  };
  while (i < html.size()) {
    const size_t lt = html.find('<', i);
    if (lt == std::string::npos) {
      addText(html.substr(i));
      break;
    }
    addText(html.substr(i, lt - i));
    i = lt;
    if (html.compare(i, 4, "<!--") == 0) {
      const size_t end = html.find("-->", i);
      i = end == std::string::npos ? html.size() : end + 3;
      continue;
    }
    if (i + 1 < html.size() && html[i + 1] == '/') {
      const size_t gt = html.find('>', i);
      const std::string tag = lowerOf(html.substr(i + 2, (gt == std::string::npos ? html.size() : gt) - i - 2));
      for (RNode* p = cur; p && p != &parent; p = p->parent)
        if (p->tag == tag) {
          cur = p->parent;
          break;
        }
      i = gt == std::string::npos ? html.size() : gt + 1;
      continue;
    }
    if (i + 1 < html.size() && html[i + 1] == '!') {
      const size_t gt = html.find('>', i);
      i = gt == std::string::npos ? html.size() : gt + 1;
      continue;
    }
    // a start tag
    size_t j = i + 1;
    std::string tag;
    while (j < html.size() && !isSpace(html[j]) && html[j] != '>' && html[j] != '/') tag += html[j++];
    tag = lowerOf(tag);
    if (tag.empty()) {
      addText("<");
      i++;
      continue;
    }
    auto n = std::make_unique<RNode>();
    n->tag = tag;
    bool selfClosed = false;
    for (;;) {
      while (j < html.size() && isSpace(html[j])) j++;
      if (j >= html.size()) break;
      if (html[j] == '>') {
        j++;
        break;
      }
      if (html[j] == '/') {
        selfClosed = true;
        j++;
        continue;
      }
      std::string name, value;
      while (j < html.size() && !isSpace(html[j]) && html[j] != '=' && html[j] != '>' && html[j] != '/') name += html[j++];
      while (j < html.size() && isSpace(html[j])) j++;
      if (j < html.size() && html[j] == '=') {
        j++;
        while (j < html.size() && isSpace(html[j])) j++;
        if (j < html.size() && (html[j] == '"' || html[j] == '\'')) {
          const char q = html[j++];
          const size_t end = html.find(q, j);
          value = html.substr(j, (end == std::string::npos ? html.size() : end) - j);
          j = end == std::string::npos ? html.size() : end + 1;
        } else
          while (j < html.size() && !isSpace(html[j]) && html[j] != '>') value += html[j++];
      }
      name = lowerOf(name);
      value = entities(value);
      if (name == "class") {
        std::string w;
        for (char c : value + " ") {
          if (isSpace(c)) {
            if (!w.empty()) n->classes.push_back(w);
            w.clear();
          } else w += c;
        }
      } else if (name == "id") n->id = value;
      else if (name == "style") {
        // style="a: b; c: d"
        size_t k = 0;
        while (k < value.size()) {
          size_t semi = value.find(';', k);
          if (semi == std::string::npos) semi = value.size();
          const std::string d = value.substr(k, semi - k);
          const size_t colon = d.find(':');
          if (colon != std::string::npos) {
            std::string key = d.substr(0, colon), v = d.substr(colon + 1);
            while (!key.empty() && isSpace(key.back())) key.pop_back();
            while (!key.empty() && isSpace(key.front())) key.erase(0, 1);
            while (!v.empty() && isSpace(v.back())) v.pop_back();
            while (!v.empty() && isSpace(v.front())) v.erase(0, 1);
            n->inlineStyle[key] = v;
          }
          k = semi + 1;
        }
      }
      if (!name.empty()) n->attrs[name] = value;
    }
    RNode* made = n.get();
    n->parent = cur;
    if (tag == "svg") {
      // (kept as its markup: painted as a picture)
      size_t depth = 1, k = j;
      if (!selfClosed)
        while (k < html.size() && depth > 0) {
          const size_t open = html.find("<svg", k), close = html.find("</svg", k);
          if (close == std::string::npos) {
            k = html.size();
            break;
          }
          if (open != std::string::npos && open < close) {
            depth++;
            k = open + 4;
          } else {
            depth--;
            k = close + 5;
          }
        }
      const size_t gt = html.find('>', k);
      const size_t end = selfClosed ? j : (gt == std::string::npos ? html.size() : gt + 1);
      made->svg = html.substr(i, end - i);
      cur->kids.push_back(std::move(n));
      i = end;
      continue;
    }
    cur->kids.push_back(std::move(n));
    i = j;
    if (!selfClosed && !voidTag(tag)) cur = made;
    if (tag == "script" || tag == "style" || tag == "textarea") {
      const size_t end = html.find("</" + tag, i);
      const std::string raw = html.substr(i, (end == std::string::npos ? html.size() : end) - i);
      if (tag == "textarea") made->attrs["value"] = entities(raw);
      i = end == std::string::npos ? html.size() : html.find('>', end) + 1;
      cur = made->parent;
    }
  }
}

// ----------------------------------------------------------------------------------------- affine

Affine Affine::then(const Affine& o) const {
  // (o ∘ this): a point goes through this first
  Affine r;
  const double* a = m;
  const double* b = o.m;
  r.m[0] = b[0] * a[0] + b[2] * a[1];
  r.m[1] = b[1] * a[0] + b[3] * a[1];
  r.m[2] = b[0] * a[2] + b[2] * a[3];
  r.m[3] = b[1] * a[2] + b[3] * a[3];
  r.m[4] = b[0] * a[4] + b[2] * a[5] + b[4];
  r.m[5] = b[1] * a[4] + b[3] * a[5] + b[5];
  return r;
}

void Affine::apply(double x, double y, double& ox, double& oy) const {
  ox = m[0] * x + m[2] * y + m[4];
  oy = m[1] * x + m[3] * y + m[5];
}

bool Affine::invert(Affine& out) const {
  const double det = m[0] * m[3] - m[1] * m[2];
  if (std::abs(det) < 1e-12) return false;
  out.m[0] = m[3] / det;
  out.m[1] = -m[1] / det;
  out.m[2] = -m[2] / det;
  out.m[3] = m[0] / det;
  out.m[4] = (m[2] * m[5] - m[3] * m[4]) / det;
  out.m[5] = (m[1] * m[4] - m[0] * m[5]) / det;
  return true;
}

RNode* Box::element() const {
  for (const Box* b = this; b; b = b->parent)
    if (b->node && !b->node->isText()) return b->node;
  return nullptr;
}

// ------------------------------------------------------------------------------------------ texts

std::string transformText(const std::string& s, char how) {
  if (!how) return s;
  std::string out;
  bool wordStart = true;
  for (size_t i = 0; i < s.size();) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    // decode one code point
    unsigned long cp = c;
    size_t n = 1;
    if (c >= 0xf0 && i + 3 < s.size() + 0) n = 4, cp = c & 0x07;
    else if (c >= 0xe0) n = 3, cp = c & 0x0f;
    else if (c >= 0xc0) n = 2, cp = c & 0x1f;
    if (i + n > s.size()) n = 1, cp = c;
    for (size_t k = 1; k < n; k++) cp = (cp << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3f);
    const bool up = how == 'u' || (how == 'c' && wordStart);
    const bool down = how == 'l';
    unsigned long o = cp;
    if (up) {
      if (cp >= 'a' && cp <= 'z') o = cp - 32;
      else if ((cp >= 0xe0 && cp <= 0xfe && cp != 0xf7)) o = cp - 32;
      else if (cp >= 0x430 && cp <= 0x44f) o = cp - 32;
      else if (cp >= 0x450 && cp <= 0x45f) o = cp - 80;
      else if (cp >= 0x3b1 && cp <= 0x3c9 && cp != 0x3c2) o = cp - 32;
      else if (cp >= 0x100 && cp <= 0x17f && (cp & 1) && cp != 0x131 && cp != 0x138 && cp != 0x149) o = cp - 1;
      else if (cp == 0xdf && how == 'u') {
        out += "SS";
        i += n;
        wordStart = false;
        continue;
      }
    } else if (down) {
      if (cp >= 'A' && cp <= 'Z') o = cp + 32;
      else if (cp >= 0xc0 && cp <= 0xde && cp != 0xd7) o = cp + 32;
      else if (cp >= 0x410 && cp <= 0x42f) o = cp + 32;
      else if (cp >= 0x400 && cp <= 0x40f) o = cp + 80;
    }
    utf8(out, o);
    wordStart = cp == ' ' || cp == '-' || cp == '\n';
    i += n;
  }
  return out;
}

std::string selectText(const RNode& select) {
  const std::string value = select.attr("value");
  const RNode* first = nullptr;
  std::function<const RNode*(const RNode&)> find = [&](const RNode& n) -> const RNode* {
    for (const auto& k : n.kids) {
      if (k->tag == "option") {
        if (!first) first = k.get();
        const std::string v = k->has("value") ? k->attr("value") : [&] {
          std::string t;
          for (const auto& kk : k->kids) t += kk->text;
          return t;
        }();
        if (select.has("value") && v == value) return k.get();
      } else if (k->tag == "optgroup") {
        if (const RNode* r = find(*k)) return r;
      }
    }
    return nullptr;
  };
  const RNode* opt = find(select);
  if (!opt) {
    // (a selected option, else the first)
    std::function<const RNode*(const RNode&)> sel = [&](const RNode& n) -> const RNode* {
      for (const auto& k : n.kids) {
        if (k->tag == "option" && k->has("selected")) return k.get();
        if (k->tag == "optgroup")
          if (const RNode* r = sel(*k)) return r;
      }
      return nullptr;
    };
    opt = sel(select);
    if (!opt) opt = first;
  }
  if (!opt) return "";
  std::string t;
  for (const auto& kk : opt->kids) t += kk->text;
  if (t.empty()) t = opt->attr("label");
  return t;
}

bool textInput(const RNode& n) {
  if (n.tag == "textarea") return true;
  if (n.tag != "input") return false;
  const std::string t = lowerOf(n.attr("type"));
  return t.empty() || t == "text" || t == "search" || t == "number" || t == "url" || t == "email" || t == "password" || t == "tel";
}

std::string inputText(const RNode& input, bool& placeholder) {
  std::string v = input.attr("value");
  placeholder = false;
  if (v.empty()) {
    placeholder = true;
    return input.attr("placeholder");
  }
  if (lowerOf(input.attr("type")) == "password") {
    std::string dots;
    for (unsigned char c : v)
      if ((c & 0xc0) != 0x80) dots += "\xe2\x80\xa2";
    return dots;
  }
  return v;
}

// ------------------------------------------------------------------------------------------ boxes

namespace {

bool replacedTag(const RNode& n) {
  return n.tag == "img" || n.tag == "canvas" || n.tag == "svg" || n.tag == "input" || n.tag == "select" || n.tag == "textarea" || n.tag == "progress" || n.tag == "video" ||
         n.tag == "iframe" || n.tag == "meter";
}

std::unique_ptr<Style> anonymousStyle(const Style& parent, Display d) {
  auto s = std::make_unique<Style>();
  // (what is inherited – the rest as new)
  s->color = parent.color;
  s->fontSize = parent.fontSize;
  s->fontWeight = parent.fontWeight;
  s->italic = parent.italic;
  s->monospace = parent.monospace;
  s->lineHeight = parent.lineHeight;
  s->letterSpacing = parent.letterSpacing;
  s->textAlign = parent.textAlign;
  s->whiteSpace = parent.whiteSpace;
  s->visible = parent.visible;
  s->pointerEvents = parent.pointerEvents;
  s->textTransform = parent.textTransform;
  s->rtl = parent.rtl;
  s->breakAnywhere = parent.breakAnywhere;
  s->textShadow = parent.textShadow;
  s->underline = parent.underline;
  s->ellipsis = parent.ellipsis;
  s->lineClamp = parent.lineClamp;
  s->display = d;
  for (int k = 0; k < 4; k++) {
    s->margin[k] = Len::pxOf(0);
    s->padding[k] = Len::pxOf(0);
  }
  return s;
}

bool onlySpace(const std::string& t) {
  for (char c : t)
    if (!isSpace(c)) return false;
  return true;
}

bool isInlineLevel(const Box& b) {
  if (b.kind == Box::Text) return true;
  if (b.outOfFlow()) return false;
  const Display d = b.st->display;
  return d == Display::Inline || d == Display::InlineBlock || d == Display::InlineFlex || d == Display::InlineGrid || d == Display::TableCell;
}

void addKids(Box& box, RNode& n, const Sheets& sheets, const std::function<bool(const RNode&)>& skip);

std::unique_ptr<Box> makeBox(RNode& n, const Sheets& sheets, const std::function<bool(const RNode&)>& skip) {
  auto b = std::make_unique<Box>();
  b->node = &n;
  if (n.isText()) {
    b->kind = Box::Text;
    b->text = n.text;
    b->st = n.parent ? &n.parent->style : nullptr;
    return b;
  }
  b->st = &n.style;
  b->replaced = replacedTag(n);
  if (!b->replaced) addKids(*b, n, sheets, skip);
  return b;
}

void addKids(Box& box, RNode& n, const Sheets& sheets, const std::function<bool(const RNode&)>& skip) {
  auto generated = [&](const std::unique_ptr<Style>& s, bool) {
    if (!s || !s->hasContent || s->display == Display::None) return;
    auto g = std::make_unique<Box>();
    g->kind = Box::Generated;
    g->node = &n;
    g->st = s.get();
    g->parent = &box;
    // (the text, as a child: a generated box holds its content like an element)
    if (!s->content.empty()) {
      auto t = std::make_unique<Box>();
      t->kind = Box::Text;
      t->text = s->content;
      // (counter(): the element's place among its parent's elements – the lists' numbers)
      if (t->text.find('\x01') != std::string::npos) {
        int index = 1;
        if (n.parent)
          for (const auto& sib : n.parent->kids) {
            if (sib.get() == &n) break;
            if (!sib->isText() && sib->style.display != Display::None) index++;
          }
        std::string out;
        for (char c : t->text) out += c == '\x01' ? std::to_string(index) : std::string(1, c);
        t->text = out;
      }
      t->st = s.get();
      t->parent = g.get();
      t->node = nullptr;
      g->kids.push_back(std::move(t));
    }
    box.kids.push_back(std::move(g));
  };
  generated(n.before, true);
  const bool closedDetails = n.tag == "details" && !n.has("open");
  bool summarySeen = false;
  for (auto& k : n.kids) {
    if (closedDetails) {
      if (k->tag != "summary" || summarySeen) continue;
      summarySeen = true;
    }
    if (!k->isText()) {
      if (k->style.display == Display::None || skip(*k)) continue;
      if (k->style.display == Display::Contents) {
        // (its children in its place)
        Box tmp;
        tmp.st = &k->style;
        addKids(tmp, *k, sheets, skip);
        for (auto& c : tmp.kids) {
          c->parent = &box;
          box.kids.push_back(std::move(c));
        }
        continue;
      }
    }
    auto c = makeBox(*k, sheets, skip);
    c->parent = &box;
    box.kids.push_back(std::move(c));
  }
  generated(n.after, false);
}

/** a block container's children: all inline (lines) or all blocks – runs of inline boxes wrapped in anonymous blocks */
void fixKids(Box& b) {
  for (auto& k : b.kids) fixKids(*k);
  if (b.kind == Box::Text || b.replaced) return;
  const Display d = b.st->display;
  const bool container = d == Display::Flex || d == Display::InlineFlex || d == Display::Grid || d == Display::InlineGrid;
  for (auto& k : b.kids) k->inlineLevel = isInlineLevel(*k);
  if (container) {
    // every child is an item: text runs become anonymous blocks; white space between items goes
    std::vector<std::unique_ptr<Box>> out;
    std::unique_ptr<Box> run;
    for (auto& k : b.kids) {
      if (k->kind == Box::Text) {
        if (onlySpace(k->text) && !run) continue;
        if (!run) {
          run = std::make_unique<Box>();
          run->kind = Box::Anonymous;
          run->own = anonymousStyle(*b.st, Display::Block);
          run->st = run->own.get();
          run->parent = &b;
        }
        k->parent = run.get();
        run->kids.push_back(std::move(k));
        continue;
      }
      if (run) {
        out.push_back(std::move(run));
        run.reset();
      }
      k->inlineLevel = false;
      out.push_back(std::move(k));
    }
    if (run) out.push_back(std::move(run));
    for (auto& k : out) k->inlineLevel = false;
    b.kids = std::move(out);
    return;
  }
  bool anyBlock = false, anyInline = false;
  for (auto& k : b.kids) {
    if (k->outOfFlow()) continue;
    if (k->inlineLevel) {
      if (!(k->kind == Box::Text && onlySpace(k->text))) anyInline = true;
    } else anyBlock = true;
  }
  if (!anyBlock || !anyInline) {
    if (anyBlock) {
      // (white space between blocks is nothing)
      std::vector<std::unique_ptr<Box>> out;
      for (auto& k : b.kids)
        if (!(k->kind == Box::Text && onlySpace(k->text))) out.push_back(std::move(k));
      b.kids = std::move(out);
    }
    return;
  }
  std::vector<std::unique_ptr<Box>> out;
  std::unique_ptr<Box> run;
  for (auto& k : b.kids) {
    if (k->inlineLevel || (k->outOfFlow() && run)) {
      if (!run) {
        if (k->kind == Box::Text && onlySpace(k->text)) continue;
        run = std::make_unique<Box>();
        run->kind = Box::Anonymous;
        run->own = anonymousStyle(*b.st, Display::Block);
        run->st = run->own.get();
        run->parent = &b;
      }
      k->parent = run.get();
      run->kids.push_back(std::move(k));
      continue;
    }
    if (run) {
      out.push_back(std::move(run));
      run.reset();
    }
    out.push_back(std::move(k));
  }
  if (run) out.push_back(std::move(run));
  b.kids = std::move(out);
}

}  // namespace

std::unique_ptr<Box> build(RNode& root, const Sheets& sheets, const std::function<bool(const RNode&)>& skip) {
  auto b = makeBox(root, sheets, skip);
  fixKids(*b);
  return b;
}

void walk(Box& b, const std::function<void(Box&)>& fn) {
  fn(b);
  for (auto& k : b.kids) walk(*k, fn);
}

// ----------------------------------------------------------------------------------------- layout

namespace {

const Env* E = nullptr;
constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

double measure(const Style& st, const std::string& text) {
  if (text.empty()) return 0;
  double w = E->measure(st.font(), text);
  if (st.letterSpacing != 0) {
    size_t n = 0;
    for (unsigned char c : text)
      if ((c & 0xc0) != 0x80) n++;
    w += st.letterSpacing * static_cast<double>(n);
  }
  return w;
}

double ascentOf(const Style& st) { return st.fontSize * 0.93; }
double descentOf(const Style& st) { return st.fontSize * 0.25; }

/** the box's own edges (padding, border, margins) for a containing block of width cbW */
void edges(Box& b, double cbW) {
  const double base = std::isnan(cbW) ? 0 : cbW;
  for (int k = 0; k < 4; k++) {
    if (b.kind == Box::Text) {
      b.margin[k] = b.pad[k] = b.bord[k] = 0;
      continue;
    }
    const double m = b.st->margin[k].of(base), p = b.st->padding[k].of(base);
    b.margin[k] = b.st->margin[k].isAuto() || std::isnan(m) ? 0 : m;
    b.pad[k] = std::isnan(p) ? 0 : std::max(0.0, p);
    b.bord[k] = b.st->border[k];
  }
}

double hEdges(const Box& b) { return b.pad[1] + b.pad[3] + b.bord[1] + b.bord[3]; }
double vEdges(const Box& b) { return b.pad[0] + b.pad[2] + b.bord[0] + b.bord[2]; }

/** a width or height property → the border box size (NaN: auto) */
double sizeOf(const Box& b, const Len& l, double base, bool horizontal) {
  if (!l.definite()) return NaN;
  const double v = l.of(base);
  if (std::isnan(v)) return NaN;
  return b.st->borderBox ? std::max(v, horizontal ? hEdges(b) : vEdges(b)) : v + (horizontal ? hEdges(b) : vEdges(b));
}

double clampW(const Box& b, double w, double cbW) {
  const double mx = sizeOf(b, b.st->maxWidth, cbW, true), mn = sizeOf(b, b.st->minWidth, cbW, true);
  if (!std::isnan(mx)) w = std::min(w, mx);
  if (!std::isnan(mn)) w = std::max(w, mn);
  return std::max(w, hEdges(b));
}

double clampH(const Box& b, double h, double cbH) {
  const double mx = sizeOf(b, b.st->maxHeight, cbH, false), mn = sizeOf(b, b.st->minHeight, cbH, false);
  if (!std::isnan(mx)) h = std::min(h, mx);
  if (!std::isnan(mn)) h = std::max(h, mn);
  return std::max(h, vEdges(b));
}

// -- replaced elements: their own size (content box) --

void intrinsic(const Box& b, double& w, double& h, double avail) {
  const RNode& n = *b.node;
  const Style& st = *b.st;
  auto num = [&](const char* a, double d) {
    const std::string v = n.attr(a);
    const double x = v.empty() ? NaN : std::atof(v.c_str());
    return std::isnan(x) || x <= 0 ? d : x;
  };
  const std::string type = lowerOf(n.attr("type"));
  if (n.tag == "canvas") {
    w = num("width", 300);
    h = num("height", 150);
  } else if (n.tag == "img") {
    double iw = 0, ih = 0;
    if (E->imageSize && E->imageSize(n, iw, ih)) {
      w = num("width", iw);
      h = num("height", n.has("width") && iw > 0 ? num("width", iw) * ih / iw : ih);
    } else {
      w = num("width", 0);
      h = num("height", 0);
    }
  } else if (n.tag == "svg") {
    const size_t tagEnd = n.svg.find('>');
    const std::string head = tagEnd == std::string::npos ? n.svg : n.svg.substr(0, tagEnd);
    auto headAttr = [&](const char* name) {
      std::string v = n.attr(name);
      if (v.empty()) {
        for (char q : {'"', '\''}) {
          const std::string key = std::string(" ") + name + "=" + q;
          const size_t at = head.find(key);
          if (at != std::string::npos) {
            const size_t end = head.find(q, at + key.size());
            if (end != std::string::npos) return head.substr(at + key.size(), end - at - key.size());
          }
        }
      }
      return v;
    };
    double vw = 0, vh = 0;
    {
      std::string vb = n.attr("viewbox");
      if (vb.empty()) vb = headAttr("viewBox");
      if (vb.empty()) vb = headAttr("viewbox");
      double a, bb;
      if (std::sscanf(vb.c_str(), "%lf%*[ ,]%lf%*[ ,]%lf%*[ ,]%lf", &a, &bb, &vw, &vh) != 4) vw = vh = 0;
    }
    auto attrNum = [&](const char* name) {
      const std::string v = headAttr(name);
      const double x = v.empty() || v.find('%') != std::string::npos ? NaN : std::atof(v.c_str());
      return x > 0 ? x : NaN;
    };
    const double aw = attrNum("width"), ah = attrNum("height");
    if (!std::isnan(aw) && !std::isnan(ah)) w = aw, h = ah;
    else if (!std::isnan(aw)) w = aw, h = vw > 0 ? aw * vh / vw : 150;
    else if (!std::isnan(ah)) h = ah, w = vh > 0 ? ah * vw / vh : 300;
    else {
      // (no size of its own: as wide as the room, as a browser does)
      w = std::isnan(avail) || avail <= 0 ? 300 : avail;
      h = vw > 0 ? w * vh / vw : 150;
    }
  } else if (n.tag == "input") {
    const double em = st.fontSize;
    if (type == "checkbox" || type == "radio") w = h = 13;
    else if (type == "range") w = 129, h = 16;
    else if (type == "color") w = 50, h = 27;
    else {
      w = em * 11.5;
      h = st.lineHeightPx() < 0 ? em * 1.2 : std::max(em * 1.2, std::min(st.lineHeightPx(), em * 1.4));
    }
  } else if (n.tag == "select") {
    double widest = 0;
    std::function<void(const RNode&)> opts = [&](const RNode& x) {
      for (const auto& k : x.kids) {
        if (k->tag == "option") {
          std::string t;
          for (const auto& kk : k->kids) t += kk->text;
          widest = std::max(widest, measure(st, t));
        } else if (k->tag == "optgroup") opts(*k);
      }
    };
    opts(n);
    w = widest + st.fontSize * 1.6;
    h = st.fontSize * 1.25;
  } else if (n.tag == "textarea") {
    w = st.fontSize * 0.55 * num("cols", 20);
    h = st.lineHeightPx() * num("rows", 2);
  } else if (n.tag == "progress" || n.tag == "meter") {
    w = st.fontSize * 10;
    h = st.fontSize;
  } else {
    w = 300;
    h = 150;
  }
}

// -- the widths a box takes at least and at most (border box, margins not counted) --

double outerMin(Box& b);
double outerMax(Box& b);
void intrinsicWidths(Box& b);

struct Word {
  std::string text;
  bool spaceBefore = false;
  bool br = false;
};

/** split text into words as white space is treated in the style */
void words(const std::string& t, const Style& st, std::vector<Word>& out, bool& pendingSpace) {
  const bool keep = st.whiteSpace == WhiteSpace::Pre || st.whiteSpace == WhiteSpace::PreWrap;
  const bool keepBreaks = keep || st.whiteSpace == WhiteSpace::PreLine;
  std::string cur;
  auto flush = [&] {
    if (cur.empty()) return;
    out.push_back(Word{cur, pendingSpace, false});
    pendingSpace = false;
    cur.clear();
  };
  for (size_t i = 0; i < t.size(); i++) {
    const char c = t[i];
    if (c == '\n' && keepBreaks) {
      flush();
      out.push_back(Word{"", false, true});
      pendingSpace = false;
      continue;
    }
    if (isSpace(c)) {
      if (keep) {
        cur += ' ';
        continue;
      }
      flush();
      pendingSpace = true;
      continue;
    }
    // (between letters of scripts without spaces – CJK – a line may break)
    const unsigned char uc = static_cast<unsigned char>(c);
    if (uc >= 0xe3 && uc <= 0xe9 && !keep) {
      flush();
      size_t n = 3;
      out.push_back(Word{t.substr(i, n), pendingSpace, false});
      pendingSpace = false;
      i += n - 1;
      continue;
    }
    cur += c;
  }
  flush();
}

/** the inline content of a block, flattened: words, atoms, the starts and ends of inline boxes */
struct Item {
  enum K : uint8_t { WordK, Atom, Open, Close, Break } k = WordK;
  Box* box = nullptr;
  const Style* st = nullptr;
  std::string text;
  bool spaceBefore = false;
  bool nowrap = false;
  double w = 0;
  std::vector<Box*> inlines;
  /** (2.5, lane y) the bidi embedding level: of its letters (the lowest), of the space before it */
  uint8_t level = 0, spaceLevel = 0;
};

void flatten(Box& b, std::vector<Item>& out, std::vector<Box*>& inlines, bool& pendingSpace) {
  for (auto& kp : b.kids) {
    Box& k = *kp;
    if (k.outOfFlow()) {
      // (where it would be: the start of the line it would be in – worked out when the lines are laid)
      Item it;
      it.k = Item::Atom;
      it.box = &k;
      it.w = -1;   // (no room: a marker)
      out.push_back(it);
      continue;
    }
    if (k.kind == Box::Text) {
      const Style& st = *k.st;
      std::vector<Word> ws;
      words(transformText(k.text, st.textTransform), st, ws, pendingSpace);
      for (const Word& w : ws) {
        Item it;
        it.k = w.br ? Item::Break : Item::WordK;
        it.box = &k;
        it.st = &st;
        it.text = w.text;
        it.spaceBefore = w.spaceBefore;
        it.nowrap = st.whiteSpace == WhiteSpace::NoWrap || st.whiteSpace == WhiteSpace::Pre;
        it.inlines = inlines;
        out.push_back(std::move(it));
      }
      continue;
    }
    if (k.node && k.node->tag == "br" && k.kind == Box::Element) {
      Item it;
      it.k = Item::Break;
      it.box = &k;
      it.st = k.st;
      out.push_back(it);
      pendingSpace = false;
      continue;
    }
    const Display d = k.st->display;
    if ((d == Display::Inline && !k.replaced) || k.kind == Box::Generated) {
      if (k.kind == Box::Generated && d != Display::Inline && d != Display::Contents) {
        Item it;
        it.k = Item::Atom;
        it.box = &k;
        it.st = k.st;
        it.spaceBefore = pendingSpace;
        pendingSpace = false;
        it.inlines = inlines;
        out.push_back(it);
        continue;
      }
      Item open;
      open.k = Item::Open;
      open.box = &k;
      open.st = k.st;
      open.inlines = inlines;
      out.push_back(open);
      inlines.push_back(&k);
      flatten(k, out, inlines, pendingSpace);
      inlines.pop_back();
      Item close;
      close.k = Item::Close;
      close.box = &k;
      close.st = k.st;
      close.inlines = inlines;
      out.push_back(close);
      continue;
    }
    Item it;
    it.k = Item::Atom;
    it.box = &k;
    it.st = k.st;
    it.spaceBefore = pendingSpace;
    pendingSpace = false;
    it.inlines = inlines;
    out.push_back(it);
  }
}

void layoutBox(Box& b, double fitW, double cbW, double cbH, double forceW, double forceH, bool shrink);

double inlineEdgeStart(Box& b, double cbW) {
  edges(b, cbW);
  return b.margin[3] + b.bord[3] + b.pad[3];
}
double inlineEdgeEnd(Box& b) { return b.margin[1] + b.bord[1] + b.pad[1]; }

/** min / max content width of a block's inline content */
void inlineWidths(Box& b, double& mn, double& mx) {
  std::vector<Item> items;
  std::vector<Box*> inl;
  bool pending = false;
  flatten(b, items, inl, pending);
  mn = mx = 0;
  double line = 0, unbreakable = 0;
  for (Item& it : items) {
    double w = 0;
    bool breakable = true;
    switch (it.k) {
      case Item::WordK: {
        w = measure(*it.st, it.text);
        if (it.spaceBefore && line > 0) line += measure(*it.st, " ");
        breakable = !it.nowrap;
        if (it.st->breakAnywhere) {
          // (any letter may end a line: the widest letter is the least)
          mn = std::max(mn, std::min(w, it.st->fontSize));
          w = std::max(0.0, w);
          line += w;
          unbreakable = 0;
          continue;
        }
        break;
      }
      case Item::Atom:
        if (it.w < 0) continue;
        w = outerMax(*it.box);
        if (it.spaceBefore && line > 0) line += measure(*it.st, " ");
        mn = std::max(mn, outerMin(*it.box));
        line += w;
        unbreakable = 0;
        continue;
      case Item::Open:
        w = inlineEdgeStart(*it.box, 0);
        breakable = false;
        break;
      case Item::Close:
        w = inlineEdgeEnd(*it.box);
        breakable = false;
        break;
      case Item::Break:
        mx = std::max(mx, line);
        line = 0;
        unbreakable = 0;
        continue;
    }
    if (breakable && it.spaceBefore) unbreakable = 0;
    if (!breakable && it.k == Item::WordK) unbreakable += w + (it.spaceBefore ? measure(*it.st, " ") : 0);
    else unbreakable += w;
    mn = std::max(mn, unbreakable);
    line += w;
  }
  mx = std::max(mx, line);
}

void intrinsicWidths(Box& b) {
  if (b.minW >= 0) return;
  edges(b, 0);
  const double he = b.kind == Box::Text ? 0 : hEdges(b);
  if (b.kind == Box::Text) {
    b.minW = b.maxW = 0;
    return;
  }
  const double fixed = sizeOf(b, b.st->width, NaN, true);
  if (!std::isnan(fixed)) {
    b.minW = b.maxW = clampW(b, fixed, NaN);
    return;
  }
  double mn = 0, mx = 0;
  if (b.replaced) {
    double w, h;
    intrinsic(b, w, h, NaN);
    if (b.node->tag == "svg" && b.node->attr("width").empty()) {
      const size_t tagEnd = b.node->svg.find('>');
      const std::string head = tagEnd == std::string::npos ? b.node->svg : b.node->svg.substr(0, tagEnd);
      if (head.find(" width=") == std::string::npos) {
        // (an SVG that takes the room it is given: as little as a letter when there is none)
        const double ht = sizeOf(b, b.st->height, NaN, false);
        w = !std::isnan(ht) && h > 0 ? (ht - vEdges(b)) * w / h : b.st->fontSize;
      }
    }
    if (b.st->aspectRatio > 0) {
      const double ht = sizeOf(b, b.st->height, NaN, false);
      if (!std::isnan(ht)) w = (ht - vEdges(b)) * b.st->aspectRatio;
    }
    mn = mx = w;
  } else {
    const Display d = b.st->display;
    const bool flexRow = (d == Display::Flex || d == Display::InlineFlex) && !b.st->flexColumn;
    const bool grid = d == Display::Grid || d == Display::InlineGrid;
    bool inlineKids = !b.kids.empty();
    for (auto& k : b.kids)
      if (!k->inlineLevel && !k->outOfFlow()) inlineKids = false;
    if (!(d == Display::Flex || d == Display::InlineFlex || grid) && inlineKids) inlineWidths(b, mn, mx);
    else {
      int n = 0;
      double gap = 0;
      if (flexRow) gap = std::max(0.0, b.st->columnGap.of(0));
      if (grid) gap = std::max(0.0, b.st->columnGap.of(0));
      int cols = 1;
      if (grid) {
        cols = static_cast<int>(b.st->gridColumns.tracks.size());
        // (columns repeated as often as they fit: as wide as all of them side by side at most)
        if (b.st->gridColumns.repeatAt >= 0) cols = std::max(cols, static_cast<int>(b.kids.size()));
        if (cols == 0) cols = 1;
      }
      double rowSum = 0;
      int inRow = 0;
      for (auto& k : b.kids) {
        if (k->outOfFlow()) continue;
        intrinsicWidths(*k);
        const double km = outerMin(*k), kx = outerMax(*k);
        if (flexRow) {
          mn = b.st->flexWrap ? std::max(mn, km) : mn + km + (n ? gap : 0);
          mx += kx + (n ? gap : 0);
        } else if (grid && cols > 1) {
          mn = std::max(mn, km);
          rowSum += kx + (inRow ? gap : 0);
          if (++inRow >= cols) {
            mx = std::max(mx, rowSum);
            rowSum = 0;
            inRow = 0;
          }
        } else {
          mn = std::max(mn, km);
          mx = std::max(mx, kx);
        }
        n++;
      }
      mx = std::max(mx, rowSum);
      if (grid && cols > 1) {
        // (fixed tracks count as they are)
        double fixedSum = 0;
        bool allFixed = true;
        for (const Track& t : b.st->gridColumns.tracks) {
          if (t.fr > 0 || !t.max.definite() || t.max.relative()) allFixed = false;
          else fixedSum += t.max.of(0);
        }
        if (allFixed) mn = mx = fixedSum + gap * (cols - 1);
      }
    }
    if (b.node && b.node->tag == "button") {
      // (nothing narrower than its words)
    }
  }
  mx = std::max(mx, mn);
  b.minW = clampW(b, mn + he, NaN);
  b.maxW = clampW(b, mx + he, NaN);
}

double outerMin(Box& b) {
  intrinsicWidths(b);
  return b.minW + b.margin[1] + b.margin[3];
}
double outerMax(Box& b) {
  intrinsicWidths(b);
  return b.maxW + b.margin[1] + b.margin[3];
}

// -- lines --

/**
 * (2.5, lane y) The bidi levels of a block's inline content: each paragraph of it (up to a forced break) as one text –
 * the words with the spaces between them, an atom as U+FFFC – through the Unicode Bidirectional Algorithm (bidi.h).
 * The start and end of an inline box take the level of what they hold next to them.
 */
void bidiLevels(std::vector<Item>& items, bool rtl) {
  const uint8_t base = rtl ? 1 : 0;
  for (size_t start = 0; start < items.size();) {
    size_t end = start;
    while (end < items.size() && items[end].k != Item::Break) end++;
    std::u32string txt;
    std::vector<std::pair<size_t, size_t>> span(end - start, {0, 0});
    std::vector<size_t> space(end - start, std::u32string::npos);
    bool mixed = rtl;
    for (size_t i = start; i < end; i++) {
      Item& it = items[i];
      const bool word = it.k == Item::WordK, atom = it.k == Item::Atom && it.w >= 0;
      if (!word && !atom) continue;
      if (it.spaceBefore) {
        space[i - start] = txt.size();
        txt.push_back(' ');
      }
      const size_t at = txt.size();
      if (word) {
        for (char32_t c : bidi::decode(it.text)) {
          if (c >= 0x0590) mixed = true;
          txt.push_back(c);
        }
      } else txt.push_back(0xfffc);
      span[i - start] = {at, txt.size() - at};
    }
    std::vector<uint8_t> lv;
    if (mixed && !txt.empty()) lv = bidi::levels(txt, rtl);
    for (size_t i = start; i < end; i++) {
      Item& it = items[i];
      it.level = it.spaceLevel = base;
      if (lv.empty()) continue;
      const auto [at, n] = span[i - start];
      if (n > 0) {
        uint8_t m = 255;
        for (size_t k = at; k < at + n; k++) m = std::min(m, lv[k]);
        it.level = m;
      }
      if (space[i - start] != std::u32string::npos) it.spaceLevel = lv[space[i - start]];
    }
    // (an inline box's start: the level of what follows it; its end: of what came before)
    for (size_t i = start; i < end; i++) {
      if (items[i].k != Item::Open) continue;
      for (size_t j = i + 1; j < end; j++)
        if (items[j].k == Item::WordK || (items[j].k == Item::Atom && items[j].w >= 0)) {
          items[i].level = items[j].level;
          break;
        }
    }
    for (size_t i = end; i-- > start;) {
      if (items[i].k != Item::Close) continue;
      for (size_t j = i; j-- > start;)
        if (items[j].k == Item::WordK || (items[j].k == Item::Atom && items[j].w >= 0)) {
          items[i].level = items[j].level;
          break;
        }
    }
    if (end < items.size()) items[end].level = items[end].spaceLevel = base;
    start = end + 1;
  }
}

/**
 * (2.5, lane y) A line's pieces put where they are seen: in the order rule L2 gives for their levels (the spaces
 * between them with their own), from where the line starts.
 */
void reorderLine(std::vector<std::pair<Frag, char>>& frags) {
  bool any = false;
  for (auto& [f, k] : frags)
    if (f.level || f.spaceLevel) any = true;
  if (!any) return;
  struct Unit {
    double w;
    int frag;   // -1: a space
  };
  std::vector<Unit> units;
  std::vector<uint8_t> levels;
  double end = 0;
  for (size_t i = 0; i < frags.size(); i++) {
    Frag& f = frags[i].first;
    const double gap = f.x - end;
    if (gap > 0.001) {
      // (the space before a word goes before the starts of the inline boxes the word begins: "a <b>word</b>")
      size_t at = units.size();
      while (at > 0 && units[at - 1].frag >= 0 && frags[static_cast<size_t>(units[at - 1].frag)].second == 'o') at--;
      units.insert(units.begin() + static_cast<long>(at), Unit{gap, -1});
      levels.insert(levels.begin() + static_cast<long>(at), f.spaceLevel);
    }
    units.push_back({f.w, static_cast<int>(i)});
    levels.push_back(f.level);
    end = std::max(end, f.x + f.w);
  }
  double x = frags.empty() ? 0 : frags.front().first.x;
  for (size_t u : bidi::visualOrder(levels)) {
    if (units[u].frag >= 0) frags[static_cast<size_t>(units[u].frag)].first.x = x;
    x += units[u].w;
  }
}

double layoutInline(Box& b, double width) {
  b.lines.clear();
  std::vector<Item> items;
  std::vector<Box*> inl;
  bool pending = false;
  flatten(b, items, inl, pending);
  const Style& bs = *b.st;
  bidiLevels(items, bs.rtl);
  // measure
  for (Item& it : items) {
    if (it.k == Item::WordK) it.w = measure(*it.st, it.text);
    else if (it.k == Item::Atom && it.w >= 0) {
      Box& a = *it.box;
      layoutBox(a, width, width, NaN, NaN, NaN, true);
      it.w = a.w + a.margin[1] + a.margin[3];
    } else if (it.k == Item::Open) it.w = inlineEdgeStart(*it.box, width);
    else if (it.k == Item::Close) it.w = inlineEdgeEnd(*it.box);
  }
  // break into lines
  std::vector<std::vector<size_t>> lines(1);
  double x = 0;
  const bool nowrapAll = bs.whiteSpace == WhiteSpace::NoWrap || bs.whiteSpace == WhiteSpace::Pre;
  auto spaceW = [&](const Item& it) { return it.st ? measure(*it.st, " ") : 0.0; };
  // Snapshot original count: breakAnywhere appends split pieces to `items` and must never re-process them
  // (nor keep a reference into `items` across `push_back` reallocation).
  const size_t nOrig = items.size();
  for (size_t i = 0; i < nOrig; i++) {
    const Item orig = items[i];
    const Item& it = orig;
    if (it.k == Item::Break) {
      lines.back().push_back(i);
      lines.emplace_back();
      x = 0;
      continue;
    }
    if (it.k == Item::Atom && it.w < 0) {
      lines.back().push_back(i);
      continue;
    }
    const bool lineEmpty = x <= 0;
    double add = it.w + (it.spaceBefore && !lineEmpty ? spaceW(it) : 0);
    // (an opening and the word after it go together)
    double glued = 0;
    if (it.k == Item::Open || it.k == Item::Close) glued = 0;
    const bool canBreak = (it.k == Item::WordK && it.spaceBefore && !it.nowrap && !nowrapAll) || (it.k == Item::Atom && it.spaceBefore && !nowrapAll) ||
                          (it.k == Item::WordK && !it.spaceBefore && !it.nowrap && !nowrapAll && it.text.size() == 3 && static_cast<unsigned char>(it.text[0]) >= 0xe3);
    if (!lineEmpty && canBreak && x + add + glued > width + 0.01) {
      // (the openings just before it go to the next line with it)
      std::vector<size_t> carry;
      while (!lines.back().empty() && items[lines.back().back()].k == Item::Open) {
        carry.insert(carry.begin(), lines.back().back());
        lines.back().pop_back();
      }
      lines.emplace_back(carry);
      x = 0;
      for (size_t c : carry) x += items[c].w;
      add = it.w;
    }
    // a word wider than the line where any letter may break it: split it
    if (it.k == Item::WordK && it.st->breakAnywhere && it.w > width - x && !nowrapAll) {
      std::string rest = it.text;
      bool first = true;
      while (!rest.empty()) {
        // If current line already has content and not even one codepoint fits, move to a fresh line first.
        if (x > 0) {
          size_t cpEnd = 1;
          while (cpEnd < rest.size() && (static_cast<unsigned char>(rest[cpEnd]) & 0xc0) == 0x80) cpEnd++;
          if (measure(*orig.st, rest.substr(0, cpEnd)) > width - x) {
            lines.emplace_back();
            x = 0;
          }
        }
        // as many letters as fit
        size_t cut = 0, best = 0;
        while (cut < rest.size()) {
          size_t next = cut + 1;
          while (next < rest.size() && (static_cast<unsigned char>(rest[next]) & 0xc0) == 0x80) next++;
          if (measure(*orig.st, rest.substr(0, next)) > width - x && best > 0) break;
          best = next;
          cut = next;
        }
        if (best == 0) best = rest.size();
        Item piece = orig;
        piece.text = rest.substr(0, best);
        piece.w = measure(*orig.st, piece.text);
        piece.spaceBefore = first && orig.spaceBefore;
        items.push_back(std::move(piece));
        lines.back().push_back(items.size() - 1);
        x += items.back().w;
        rest = rest.substr(best);
        if (!rest.empty()) {
          lines.emplace_back();
          x = 0;
        }
        first = false;
      }
      continue;
    }
    lines.back().push_back(i);
    x += add;
  }
  // place them
  double y = 0;
  const double lineMin = bs.lineHeightPx();
  int clamp = bs.lineClamp;
  size_t lineNo = 0;
  for (auto& li : lines) {
    lineNo++;
    Line line;
    line.y = y;
    double cx = 0, maxA = 0, maxD = 0;
    bool anyContent = false;
    // the strut of the block
    {
      const double lh = lineMin;
      const double a = ascentOf(bs), d = descentOf(bs);
      const double half = (lh - (a + d)) / 2;
      maxA = a + half;
      maxD = d + half;
    }
    std::vector<std::pair<Frag, char>> frags;
    for (size_t idx = 0; idx < li.size(); idx++) {
      Item& it = items[li[idx]];
      if (it.k == Item::Break) continue;
      if (it.k == Item::Atom && it.w < 0) {
        Box& a = *it.box;
        a.hasStatic = true;
        a.staticX = b.pad[3] + b.bord[3] + cx;
        a.staticY = b.pad[0] + b.bord[0] + y;
        continue;
      }
      Frag f;
      f.box = it.box;
      f.st = it.st;
      f.inlines = it.inlines;
      f.level = it.level;
      f.spaceLevel = it.spaceLevel;
      if (it.spaceBefore && cx > 0) cx += spaceW(it);
      f.x = cx;
      f.w = it.w;
      if (it.k == Item::WordK) {
        f.text = it.text;
        anyContent = true;
        const double lh = it.st->lineHeightPx();
        const double a = ascentOf(*it.st), d = descentOf(*it.st);
        const double half = (lh - (a + d)) / 2;
        maxA = std::max(maxA, a + half);
        maxD = std::max(maxD, d + half);
        frags.emplace_back(f, 'w');
      } else if (it.k == Item::Atom) {
        Box& a = *it.box;
        anyContent = true;
        const double oh = a.h + a.margin[0] + a.margin[2];
        const char va = a.st->verticalAlign;
        if (va == 'b') maxA = std::max(maxA, oh);
        frags.emplace_back(f, 'a');
      } else {
        // the room an inline box's start or end takes
        if (it.k == Item::Open) {
          // (its own line height counts)
          const Style& s = *it.box->st;
          const double lh = s.lineHeightPx();
          const double a = ascentOf(s), d = descentOf(s);
          const double half = (lh - (a + d)) / 2;
          maxA = std::max(maxA, a + half);
          maxD = std::max(maxD, d + half);
        }
        frags.emplace_back(f, it.k == Item::Open ? 'o' : 'c');
      }
      cx += it.w;
    }
    double lh = maxA + maxD;
    // atoms aligned in the middle, top or bottom: the line is at least as high
    for (auto& [f, k] : frags)
      if (k == 'a' && f.box->st->verticalAlign != 'b') lh = std::max(lh, f.box->h + f.box->margin[0] + f.box->margin[2]);
    if (!anyContent && frags.empty() && li.empty()) {
      // (an empty line from a <br>: the strut's height)
    }
    line.h = lh;
    line.baseline = y + maxA;
    // the line's place across: text-align
    double lineW = cx;
    double off = 0;
    char ta = bs.textAlign;
    if (ta == 's') ta = bs.rtl ? 'r' : 'l';
    if (ta == 'e') ta = bs.rtl ? 'l' : 'r';
    if (ta == 'c') off = (width - lineW) / 2;
    else if (ta == 'r') off = width - lineW;
    if (lineW > width && (ta == 'c' || ta == 'r')) off = bs.rtl ? width - lineW : 0;
    // text cut with an ellipsis where it does not fit (nowrap and hidden) or the lines are clamped
    const bool lastClamped = clamp > 0 && static_cast<int>(lineNo) == clamp && lineNo < lines.size();
    if ((bs.ellipsis && lineW > width + 0.5 && b.st->overflowX != Overflow::Visible) || lastClamped) {
      const std::string dots = "\xe2\x80\xa6";
      for (size_t k = frags.size(); k-- > 0;) {
        auto& [f, kind] = frags[k];
        if (kind != 'w') continue;
        const double dw = measure(*f.st, dots);
        // shorten this word until it and the dots fit
        std::string t = f.text;
        while (!t.empty() && f.x + measure(*f.st, t) + dw > width) {
          size_t cut = t.size() - 1;
          while (cut > 0 && (static_cast<unsigned char>(t[cut]) & 0xc0) == 0x80) cut--;
          t = t.substr(0, cut);
        }
        if (t.empty() && f.x + dw > width && k > 0) {
          frags.erase(frags.begin() + static_cast<long>(k));
          continue;
        }
        f.text = t + dots;
        f.w = measure(*f.st, f.text);
        frags.resize(k + 1);
        lineW = std::min(width, f.x + f.w);
        break;
      }
      off = bs.rtl ? width - lineW : 0;
    }
    // (2.5, lane y: right to left – the pieces in the order they are seen, by the Unicode Bidirectional Algorithm)
    reorderLine(frags);
    for (auto& [f, k] : frags) {
      f.x += off;
      if (k == 'a') {
        Box& a = *f.box;
        const double oh = a.h + a.margin[0] + a.margin[2];
        const char va = a.st->verticalAlign;
        f.y = va == 'm' ? y + (lh - oh) / 2 : va == 't' ? y : va == 'o' ? y + lh - oh : line.baseline - oh;
        a.x = b.pad[3] + b.bord[3] + f.x + a.margin[3];
        a.y = b.pad[0] + b.bord[0] + f.y + a.margin[0];
        a.layoutParent = &b;
      }
      line.frags.push_back(f);
    }
    // (the static place of an absolute box in this line follows the text's alignment)
    b.lines.push_back(std::move(line));
    y += lh;
    if (lastClamped) break;
  }
  // a block of nothing but white space has no lines
  bool any = false;
  for (const Line& l : b.lines)
    if (!l.frags.empty()) any = true;
  if (!any) {
    bool br = false;
    for (const Item& it : items)
      if (it.k == Item::Break) br = true;
    if (!br) {
      b.lines.clear();
      return 0;
    }
  }
  double widest = 0;
  for (const Line& l : b.lines)
    for (const Frag& f : l.frags) widest = std::max(widest, f.x + f.w);
  b.contentW = std::max(b.contentW, widest);
  return y;
}

// -- block flow --

double collapse(double a, double b) {
  if (a >= 0 && b >= 0) return std::max(a, b);
  if (a < 0 && b < 0) return std::min(a, b);
  return a + b;
}

double layoutBlocks(Box& b, double width, double cbH) {
  double y = 0;
  double prevMargin = 0;
  bool first = true;
  const double left = b.pad[3] + b.bord[3], top = b.pad[0] + b.bord[0];
  for (auto& kp : b.kids) {
    Box& k = *kp;
    if (k.outOfFlow()) {
      k.hasStatic = true;
      k.staticX = left;
      k.staticY = top + y + (first ? 0 : prevMargin);
      continue;
    }
    layoutBox(k, width, width, cbH, NaN, NaN, false);
    const double mt = k.margin[0];
    const double gap = first ? mt : collapse(prevMargin, mt);
    y += gap;
    // auto margins on both sides: in the middle (on one side: pushed)
    double mx = k.margin[3];
    if (k.kind == Box::Element || k.kind == Box::Generated) {
      const bool la = k.st->margin[3].isAuto(), ra = k.st->margin[1].isAuto();
      const double free = width - k.w - k.margin[1] - k.margin[3];
      if (free > 0) {
        if (la && ra) mx += free / 2;
        else if (la) mx += free;
      }
      if (b.st->rtl && !la && !ra && free > 0) mx += free;
    }
    k.x = left + mx;
    k.y = top + y;
    k.layoutParent = &b;
    y += k.h;
    prevMargin = k.margin[2];
    first = false;
    b.contentW = std::max(b.contentW, k.x - left + k.w + k.margin[1]);
  }
  if (!first) y += std::max(0.0, prevMargin);
  return y;
}

// -- flex --

struct FlexItem {
  Box* b;
  double base = 0, hyp = 0, main = 0, cross = 0;
  double minMain = 0, maxMain = INFINITY;
  bool frozen = false;
  double outerMainEdges = 0, outerCrossEdges = 0;
  bool autoMarginStart = false, autoMarginEnd = false, autoCrossStart = false, autoCrossEnd = false;
};

/*
 * CSS Flexbox solver (`layoutFlex`):
 *   1. Collect in-flow items (recording out-of-flow static origins) and stably sort
 *      by `order`, preserving DOM order on ties.
 *   2. Compute each item's flex base size (`flex-basis` -> main `width`/`height` ->
 *      intrinsic `outerMax` for rows, or trial `layoutBox` for columns) and main
 *      min/max clamps (`min-width`/`min-height: auto` uses content min-size unless
 *      overflow scrolls/clips), yielding hypothetical main size `hyp`.
 *   3. Partition into flex lines on `hyp` + gaps when `flexWrap` is enabled, then
 *      resolve flexible main lengths in up to 6 freeze-and-redistribute rounds
 *      (`flex-grow`, preserving partial distribution when `growSum < 1`, and
 *      `flex-shrink` weighted by `flexShrink * base`), clamping and freezing items
 *      that hit `[minMain, maxMain]`.
 *   4. Run cross-axis `layoutBox` sizing, apply single-line definite-cross override
 *      and multi-line `align-content`, re-layout row items stretched by > 0.5 px,
 *      then position items: main auto-margins consume free space before
 *      `justify-content`, `flexReverse != (row && rtl)` mirrors the main axis, and
 *      cross auto-margins override `align-self`/`align-items`.
 */
double layoutFlex(Box& b, double width, double definiteH, double cbH) {
  const Style& st = *b.st;
  const bool row = !st.flexColumn;
  const double left = b.pad[3] + b.bord[3], top = b.pad[0] + b.bord[0];
  const double mainGap = std::max(0.0, (row ? st.columnGap : st.rowGap).of(row ? width : (std::isnan(definiteH) ? 0 : definiteH)));
  const double crossGap = std::max(0.0, (row ? st.rowGap : st.columnGap).of(row ? (std::isnan(definiteH) ? 0 : definiteH) : width));
  std::vector<FlexItem> items;
  for (auto& kp : b.kids) {
    Box& k = *kp;
    if (k.outOfFlow()) {
      k.hasStatic = true;
      k.staticX = left;
      k.staticY = top;
      continue;
    }
    items.push_back(FlexItem{&k});
  }
  std::stable_sort(items.begin(), items.end(), [](const FlexItem& a, const FlexItem& c) { return a.b->st->order < c.b->st->order; });
  const double mainSize = row ? width : definiteH;   // (NaN: the column's height follows its items)
  for (FlexItem& it : items) {
    Box& k = *it.b;
    edges(k, width);
    const Style& ks = *k.st;
    it.outerMainEdges = row ? k.margin[1] + k.margin[3] : k.margin[0] + k.margin[2];
    it.outerCrossEdges = row ? k.margin[0] + k.margin[2] : k.margin[1] + k.margin[3];
    it.autoMarginStart = (row ? ks.margin[3] : ks.margin[0]).isAuto() && k.kind != Box::Anonymous;
    it.autoMarginEnd = (row ? ks.margin[1] : ks.margin[2]).isAuto() && k.kind != Box::Anonymous;
    it.autoCrossStart = (row ? ks.margin[0] : ks.margin[3]).isAuto() && k.kind != Box::Anonymous;
    it.autoCrossEnd = (row ? ks.margin[2] : ks.margin[1]).isAuto() && k.kind != Box::Anonymous;
    // the flex base size
    double basis = NaN;
    if (ks.flexBasis.definite()) {
      const double v = ks.flexBasis.of(mainSize);
      if (!std::isnan(v)) basis = ks.borderBox ? std::max(v, row ? hEdges(k) : vEdges(k)) : v + (row ? hEdges(k) : vEdges(k));
    }
    if (std::isnan(basis) && !ks.flexBasis.definite() && ks.flexBasis.k != Len::Content) basis = row ? sizeOf(k, ks.width, width, true) : sizeOf(k, ks.height, definiteH, false);
    if (std::isnan(basis)) {
      if (row) basis = std::min(outerMax(k) - k.margin[1] - k.margin[3], std::max(0.0, width - it.outerMainEdges));
      else {
        const double fw = sizeOf(k, ks.width, width, true);
        const bool stretch = std::isnan(fw) && (ks.alignSelf == Align::Stretch || ((ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal) && (st.alignItems == Align::Normal || st.alignItems == Align::Stretch)));
        layoutBox(k, width, width, definiteH, stretch ? width - it.outerCrossEdges : NaN, NaN, !stretch);
        basis = k.h;
      }
    }
    // min and max along the main axis (min auto: what the content needs, unless it scrolls)
    const Len& mnL = row ? ks.minWidth : ks.minHeight;
    const Len& mxL = row ? ks.maxWidth : ks.maxHeight;
    double mn = sizeOf(k, mnL, row ? width : definiteH, row);
    if (std::isnan(mn)) {
      if (mnL.isAuto() && ks.overflowX == Overflow::Visible && ks.overflowY == Overflow::Visible && k.kind != Box::Text) {
        if (row) {
          mn = outerMin(k) - k.margin[1] - k.margin[3];
          const double fixed = sizeOf(k, ks.width, width, true);
          if (!std::isnan(fixed)) mn = std::min(mn, fixed);
        } else {
          const double fh = sizeOf(k, ks.height, definiteH, false);
          if (!std::isnan(fh)) mn = std::min(basis, fh);
          else {
            // (what it holds, at the width it will have: stretched across, or as wide as it wants)
            const double fw = sizeOf(k, ks.width, width, true);
            const bool stretch = std::isnan(fw) && (ks.alignSelf == Align::Stretch || ((ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal) && (st.alignItems == Align::Normal || st.alignItems == Align::Stretch)));
            layoutBox(k, width, width, NaN, stretch ? width - it.outerCrossEdges : fw, NaN, !stretch && std::isnan(fw));
            mn = k.h;
          }
        }
      } else mn = row ? hEdges(k) : vEdges(k);
    }
    const double mx = sizeOf(k, mxL, row ? width : definiteH, row);
    it.minMain = mn;
    it.maxMain = std::isnan(mx) ? INFINITY : mx;
    it.base = basis;
    it.hyp = std::max(it.minMain, std::min(basis, it.maxMain));
  }
  // lines
  std::vector<std::vector<FlexItem*>> lines(1);
  {
    double used = 0;
    for (FlexItem& it : items) {
      const double outer = it.hyp + it.outerMainEdges;
      if (st.flexWrap && !lines.back().empty() && !std::isnan(mainSize) && used + mainGap + outer > mainSize + 0.01) {
        lines.emplace_back();
        used = 0;
      }
      used += (lines.back().empty() ? 0 : mainGap) + outer;
      lines.back().push_back(&it);
    }
  }
  // the column's height when it is not given: its items
  double containerMain = mainSize;
  if (std::isnan(containerMain)) {
    double longest = 0;
    for (auto& line : lines) {
      double s = 0;
      for (size_t i = 0; i < line.size(); i++) s += line[i]->hyp + line[i]->outerMainEdges + (i ? mainGap : 0);
      longest = std::max(longest, s);
    }
    containerMain = clampH(b, longest + vEdges(b), cbH) - vEdges(b);
  }
  // resolve the flexible lengths
  for (auto& line : lines) {
    for (FlexItem* it : line) {
      it->frozen = false;
      it->main = it->hyp;
    }
    for (int round = 0; round < 6; round++) {
      double used = 0, growSum = 0, shrinkSum = 0;
      for (size_t i = 0; i < line.size(); i++) {
        FlexItem* it = line[i];
        used += (it->frozen ? it->main : it->base) + it->outerMainEdges + (i ? mainGap : 0);
        if (!it->frozen) {
          growSum += it->b->st->flexGrow;
          shrinkSum += it->b->st->flexShrink * it->base;
        }
      }
      const double free = containerMain - used;
      bool clamped = false;
      for (FlexItem* it : line) {
        if (it->frozen) continue;
        double target = it->base;
        if (free > 0 && growSum > 0) target = it->base + free * it->b->st->flexGrow / std::max(1.0, growSum < 1 ? 1.0 : growSum) * (growSum < 1 ? 1 : 1);
        else if (free < 0 && shrinkSum > 0) target = it->base + free * (it->b->st->flexShrink * it->base) / shrinkSum;
        if (free > 0 && growSum > 0 && growSum < 1) target = it->base + free * it->b->st->flexGrow;
        const double c = std::max(it->minMain, std::min(target, it->maxMain));
        if (std::abs(c - target) > 0.01) {
          it->main = c;
          it->frozen = true;
          clamped = true;
        } else it->main = target;
      }
      if (!clamped) break;
    }
  }
  // the cross sizes
  const double definiteCross = row ? definiteH : width;
  std::vector<double> lineCross(lines.size(), 0);
  for (size_t li = 0; li < lines.size(); li++) {
    for (FlexItem* it : lines[li]) {
      Box& k = *it->b;
      const Style& ks = *k.st;
      const Align a = ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal ? st.alignItems : ks.alignSelf;
      const bool stretch = (a == Align::Stretch || a == Align::Normal) && !it->autoCrossStart && !it->autoCrossEnd;
      if (row) {
        const bool autoH = std::isnan(sizeOf(k, ks.height, definiteH, false));
        const double forceH = stretch && autoH && lines.size() == 1 && !std::isnan(definiteCross) ? definiteCross - it->outerCrossEdges : NaN;
        layoutBox(k, it->main, width, definiteH, it->main, forceH, false);
      } else {
        const bool autoW = std::isnan(sizeOf(k, ks.width, width, true));
        const double forceW = stretch && autoW ? width - it->outerCrossEdges : NaN;
        layoutBox(k, width, width, definiteH, forceW, it->main, !(stretch && autoW));
      }
      it->cross = row ? k.h : k.w;
      lineCross[li] = std::max(lineCross[li], it->cross + it->outerCrossEdges);
    }
  }
  if (lines.size() == 1 && !std::isnan(definiteCross)) lineCross[0] = definiteCross;
  // (several lines in a box of a given height: align-content)
  double crossUsed = 0;
  for (size_t li = 0; li < lines.size(); li++) crossUsed += lineCross[li] + (li ? crossGap : 0);
  double crossStart = 0, crossBetween = crossGap;
  if (lines.size() > 1 && !std::isnan(definiteCross)) {
    const double free = definiteCross - crossUsed;
    const Align ac = st.alignContent;
    if (ac == Align::Center) crossStart = free / 2;
    else if (ac == Align::End) crossStart = free;
    else if (ac == Align::SpaceBetween && lines.size() > 1) crossBetween += std::max(0.0, free) / static_cast<double>(lines.size() - 1);
    else if ((ac == Align::Normal || ac == Align::Stretch) && free > 0)
      for (double& c : lineCross) c += free / static_cast<double>(lines.size());
  }
  // stretch the items to their line, place them
  double crossPos = crossStart;
  double usedMainMax = 0;
  for (size_t li = 0; li < lines.size(); li++) {
    auto& line = lines[li];
    for (FlexItem* it : line) {
      Box& k = *it->b;
      const Style& ks = *k.st;
      const Align a = ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal ? st.alignItems : ks.alignSelf;
      const bool stretch = (a == Align::Stretch || a == Align::Normal) && !it->autoCrossStart && !it->autoCrossEnd;
      if (row && stretch && std::isnan(sizeOf(k, ks.height, definiteH, false))) {
        const double want = clampH(k, lineCross[li] - it->outerCrossEdges, definiteH);
        if (std::abs(want - k.h) > 0.5) layoutBox(k, it->main, width, definiteH, it->main, want, false);
        it->cross = k.h;
      }
    }
    // main axis: auto margins, then justify-content
    double used = 0;
    int autoMargins = 0;
    for (size_t i = 0; i < line.size(); i++) {
      used += line[i]->main + line[i]->outerMainEdges + (i ? mainGap : 0);
      autoMargins += (line[i]->autoMarginStart ? 1 : 0) + (line[i]->autoMarginEnd ? 1 : 0);
    }
    const double free = containerMain - used;
    double pos = 0, between = mainGap;
    const double perAuto = autoMargins && free > 0 ? free / autoMargins : 0;
    if (!autoMargins || free <= 0) {
      const Align j = st.justifyContent;
      const double n = static_cast<double>(line.size());
      if (j == Align::End) pos = free;
      else if (j == Align::Center) pos = free / 2;
      else if (j == Align::SpaceBetween && line.size() > 1 && free > 0) between += free / (n - 1);
      else if (j == Align::SpaceAround && free > 0) {
        pos = free / n / 2;
        between += free / n;
      } else if (j == Align::SpaceEvenly && free > 0) {
        pos = free / (n + 1);
        between += free / (n + 1);
      }
    }
    const bool reverse = st.flexReverse != (row && st.rtl);
    for (size_t i = 0; i < line.size(); i++) {
      FlexItem* it = line[i];
      Box& k = *it->b;
      if (it->autoMarginStart) pos += perAuto;
      const double mStart = row ? k.margin[3] : k.margin[0];
      const double mEnd = row ? k.margin[1] : k.margin[2];
      double at = pos + mStart;
      if (reverse) at = containerMain - pos - mStart - it->main;
      pos += mStart + it->main + mEnd + (it->autoMarginEnd ? perAuto : 0) + between;
      // cross axis
      const Style& ks = *k.st;
      const Align a = ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal ? st.alignItems : ks.alignSelf;
      const double cStart = row ? k.margin[0] : k.margin[3];
      const double room = lineCross[li] - it->cross - it->outerCrossEdges;
      double c = cStart;
      if (it->autoCrossStart && it->autoCrossEnd) c += room / 2;
      else if (it->autoCrossStart) c += room;
      else if (it->autoCrossEnd) {
      } else if (a == Align::Center) c += room / 2;
      else if (a == Align::End) c += room;
      if (!row && st.rtl && a != Align::Center) c = lineCross[li] - c - it->cross;
      if (row) {
        k.x = left + at;
        k.y = top + crossPos + c;
      } else {
        k.x = left + crossPos + c;
        k.y = top + at;
      }
      k.layoutParent = &b;
    }
    usedMainMax = std::max(usedMainMax, used);
    crossPos += lineCross[li] + crossBetween;
  }
  crossPos -= crossBetween;
  if (row) {
    b.contentW = std::max(b.contentW, usedMainMax);
    return lines.empty() ? 0 : crossPos;
  }
  b.contentW = std::max(b.contentW, crossPos);
  return std::isnan(definiteH) ? containerMain : usedMainMax;
}

// -- grid --

/*
 * CSS Grid solver (`layoutGrid`):
 *   1. Expand `repeat(auto-fill, minmax())` (`repeatAt`/`autoRepeat`) to fit
 *      available width minus fixed track minimums and gaps, ensuring at least one
 *      column (and enough columns to cover `grid-template-areas`).
 *   2. Place items into a row-major `taken` occupancy grid: partition named-area
 *      items first (resolving their rectangle `(r0..r1, c0..c1)` without advancing
 *      the auto-flow cursor), then place explicit-line (including negative column
 *      lines) and auto-flow items via `(curR, curC)`.
 *   3. Resolve column widths from single-span item bounds (`outerMin`/`outerMax`)
 *      and fixed track limits: run up to 4 iterative `fr` rounds freezing tracks
 *      whose min-size floor exceeds their proportional share (handling `frs < 1`),
 *      or expand `auto` tracks for `justify-content: normal/stretch` and shrink
 *      them down to min-content on overflow.
 *   4. Lay out each cell in its column span to establish single-row heights, then
 *      distribute remaining `definiteH` across `fr` rows and `auto` rows (under
 *      `align-content: normal/stretch`), re-layout height-stretched items when the
 *      target delta exceeds 0.5 px, and place cells with `justify`/`align` + RTL.
 */
double layoutGrid(Box& b, double width, double definiteH, double cbH) {
  const Style& st = *b.st;
  const double left = b.pad[3] + b.bord[3], top = b.pad[0] + b.bord[0];
  const double colGap = std::max(0.0, st.columnGap.of(width));
  const double rowGap = std::max(0.0, st.rowGap.of(std::isnan(definiteH) ? 0 : definiteH));
  std::vector<Box*> items;
  for (auto& kp : b.kids) {
    if (kp->outOfFlow()) {
      kp->hasStatic = true;
      kp->staticX = left;
      kp->staticY = top;
      continue;
    }
    items.push_back(kp.get());
  }
  std::stable_sort(items.begin(), items.end(), [](Box* a, Box* c) { return a->st->order < c->st->order; });
  // the columns
  std::vector<Track> tracks = st.gridColumns.tracks;
  if (st.gridColumns.repeatAt >= 0 && !st.gridColumns.autoRepeat.empty()) {
    double fixedOther = 0;
    for (const Track& t : tracks) fixedOther += t.min.definite() ? t.min.of(width) : 0;
    double each = 0;
    for (const Track& t : st.gridColumns.autoRepeat) {
      double v = t.min.definite() ? t.min.of(width) : t.max.definite() ? t.max.of(width) : 0;
      if (std::isnan(v)) v = 0;
      each += std::max(1.0, v);
    }
    const double per = each + colGap * static_cast<double>(st.gridColumns.autoRepeat.size());
    int n = std::max(1, static_cast<int>(std::floor((width - fixedOther + colGap) / per)));
    // (auto-fit: no more columns than there are items)
    std::vector<Track> rep;
    for (int i = 0; i < n; i++) rep.insert(rep.end(), st.gridColumns.autoRepeat.begin(), st.gridColumns.autoRepeat.end());
    tracks.insert(tracks.begin() + st.gridColumns.repeatAt, rep.begin(), rep.end());
  }
  if (tracks.empty()) {
    Track t;
    t.min = Len{};
    t.max = Len{};
    t.fr = 0;
    tracks.push_back(t);
  }
  // placement (rows of auto flow)
  struct Cell {
    Box* b;
    int col, span, row, rspan;
  };
  std::vector<Cell> cells;
  std::vector<std::vector<bool>> taken;
  // (named areas: as many columns as their rows have)
  if (!st.areas.empty())
    while (tracks.size() < st.areas[0].size()) {
      Track t;
      tracks.push_back(t);
    }
  int ncols = static_cast<int>(tracks.size());
  auto occupy = [&](int r, int c, int span, int rspan) {
    for (int rr = r; rr < r + rspan; rr++) {
      while (static_cast<int>(taken.size()) <= rr) taken.emplace_back(static_cast<size_t>(ncols), false);
      for (int cc = c; cc < c + span && cc < ncols; cc++) taken[static_cast<size_t>(rr)][static_cast<size_t>(cc)] = true;
    }
  };
  auto freeAt = [&](int r, int c, int span, int rspan) {
    if (c + span > ncols) return false;
    for (int rr = r; rr < r + rspan; rr++) {
      if (rr >= static_cast<int>(taken.size())) continue;
      for (int cc = c; cc < c + span; cc++)
        if (taken[static_cast<size_t>(rr)][static_cast<size_t>(cc)]) return false;
    }
    return true;
  };
  int curR = 0, curC = 0;
  // (the items of named areas first: the others are placed round them)
  std::vector<Box*> placing = items;
  if (!st.areas.empty()) std::stable_partition(placing.begin(), placing.end(), [](Box* k) { return !k->st->area.empty(); });
  for (Box* k : placing) {
    const Style& ks = *k->st;
    int span = ks.colSpan;
    int col = ks.colStart > 0 ? ks.colStart - 1 : ks.colStart < 0 ? ncols + 1 + ks.colStart - 1 : -1;
    if (ks.colEnd < 0 && col >= 0) span = std::max(1, ncols + 1 + ks.colEnd - (col + 1) + 0);
    if (ks.colEnd < 0 && ks.colStart > 0) span = std::max(1, (ncols + 1 + ks.colEnd + 1) - ks.colStart);
    span = std::min(span, ncols);
    const int rspan = std::max(1, ks.rowSpan);
    int row = ks.rowStart > 0 ? ks.rowStart - 1 : -1;
    int rspanA = rspan;
    if (!ks.area.empty() && !st.areas.empty()) {
      // the named area: the rectangle its name covers
      int r0 = -1, r1 = -1, c0 = -1, c1 = -1;
      for (int r = 0; r < static_cast<int>(st.areas.size()); r++)
        for (int c = 0; c < static_cast<int>(st.areas[static_cast<size_t>(r)].size()); c++)
          if (st.areas[static_cast<size_t>(r)][static_cast<size_t>(c)] == ks.area) {
            if (r0 < 0) r0 = r;
            r1 = r;
            c0 = c0 < 0 ? c : std::min(c0, c);
            c1 = std::max(c1, c);
          }
      if (r0 >= 0) {
        row = r0;
        col = c0;
        span = std::min(ncols - c0, c1 - c0 + 1);
        rspanA = r1 - r0 + 1;
      }
    }
    if (col >= 0 && col + span > ncols) col = std::max(0, ncols - span);
    if (row >= 0 && col >= 0) {
    } else if (col >= 0) {
      row = curR;
      if (col < curC) row++;
      while (!freeAt(row, col, span, rspan)) row++;
    } else if (row >= 0) {
      col = 0;
      while (!freeAt(row, col, span, rspan)) {
        if (++col + span > ncols) {
          col = 0;
          row++;
        }
      }
    } else {
      row = curR;
      col = curC;
      while (!freeAt(row, col, span, rspan)) {
        if (++col + span > ncols) {
          col = 0;
          row++;
        }
      }
    }
    occupy(row, col, span, rspanA);
    cells.push_back(Cell{k, col, span, row, rspanA});
    if (!ks.area.empty()) continue;   // (an item of a named area does not move the auto placement on)
    curR = row;
    curC = col + span;
    if (curC >= ncols) {
      curC = 0;
      curR++;
    }
  }
  // auto-fit: the empty tracks go
  // track sizes
  std::vector<double> colW(static_cast<size_t>(ncols), 0);
  std::vector<bool> isFr(static_cast<size_t>(ncols), false), isAuto(static_cast<size_t>(ncols), false);
  double frSum = 0;
  for (int c = 0; c < ncols; c++) {
    const Track& t = tracks[static_cast<size_t>(c)];
    if (t.fr > 0) {
      isFr[static_cast<size_t>(c)] = true;
      frSum += t.fr;
      double mn = t.min.definite() ? t.min.of(width) : NaN;
      if (std::isnan(mn)) {
        // (min auto: what the items need at least)
        mn = 0;
        for (const Cell& cell : cells)
          if (cell.col == c && cell.span == 1) mn = std::max(mn, outerMin(*cell.b));
      }
      colW[static_cast<size_t>(c)] = mn;
    } else if (t.max.definite() && t.min.definite() && !std::isnan(t.max.of(width))) {
      colW[static_cast<size_t>(c)] = std::max(t.min.of(width), t.max.of(width));
    } else {
      isAuto[static_cast<size_t>(c)] = true;
      double mx = 0;
      for (const Cell& cell : cells)
        if (cell.col == c && cell.span == 1) mx = std::max(mx, outerMax(*cell.b));
      if (t.min.definite()) mx = std::max(mx, t.min.of(width));
      if (t.max.definite() && !std::isnan(t.max.of(width))) mx = std::min(mx, t.max.of(width));
      colW[static_cast<size_t>(c)] = mx;
    }
  }
  const double gaps = colGap * (ncols - 1);
  double used = gaps;
  for (double w : colW) used += w;
  if (frSum > 0) {
    // the fr unit: what is left over shared (a track whose least is more keeps that)
    std::vector<bool> fixedFr(static_cast<size_t>(ncols), false);
    for (int round = 0; round < 4; round++) {
      double rest = width - gaps, frs = 0;
      for (int c = 0; c < ncols; c++) {
        if (isFr[static_cast<size_t>(c)] && !fixedFr[static_cast<size_t>(c)]) frs += tracks[static_cast<size_t>(c)].fr;
        else rest -= colW[static_cast<size_t>(c)];
      }
      if (frs <= 0) break;
      const double unit = std::max(0.0, rest / std::max(frs, 1.0) * (frs < 1 ? frs : 1));
      const double u = frs < 1 ? std::max(0.0, rest) : unit;
      bool again = false;
      for (int c = 0; c < ncols; c++) {
        if (!isFr[static_cast<size_t>(c)] || fixedFr[static_cast<size_t>(c)]) continue;
        const double want = (frs < 1 ? u : unit) * tracks[static_cast<size_t>(c)].fr;
        if (want < colW[static_cast<size_t>(c)] - 0.01) {
          fixedFr[static_cast<size_t>(c)] = true;
          again = true;
        }
      }
      if (again) continue;
      for (int c = 0; c < ncols; c++)
        if (isFr[static_cast<size_t>(c)] && !fixedFr[static_cast<size_t>(c)]) colW[static_cast<size_t>(c)] = (frs < 1 ? u : unit) * tracks[static_cast<size_t>(c)].fr;
      break;
    }
  } else if (used < width) {
    // auto tracks take the room that is left (justify-content: normal)
    int autos = 0;
    for (bool a : isAuto) autos += a ? 1 : 0;
    const Align j = st.justifyContent;
    if (autos && (j == Align::Normal || j == Align::Stretch)) {
      const double extra = (width - used) / autos;
      for (int c = 0; c < ncols; c++)
        if (isAuto[static_cast<size_t>(c)]) colW[static_cast<size_t>(c)] += extra;
    }
  } else if (used > width) {
    // too wide: auto tracks down to what their items need at least
    double over = used - width;
    for (int c = 0; c < ncols && over > 0; c++) {
      if (!isAuto[static_cast<size_t>(c)]) continue;
      double mn = 0;
      for (const Cell& cell : cells)
        if (cell.col == c && cell.span == 1) mn = std::max(mn, outerMin(*cell.b));
      const double give = std::min(over, std::max(0.0, colW[static_cast<size_t>(c)] - mn));
      colW[static_cast<size_t>(c)] -= give;
      over -= give;
    }
  }
  std::vector<double> colX(static_cast<size_t>(ncols), 0);
  double total = 0;
  for (int c = 0; c < ncols; c++) {
    colX[static_cast<size_t>(c)] = total;
    total += colW[static_cast<size_t>(c)] + (c + 1 < ncols ? colGap : 0);
  }
  double colOff = 0;
  {
    const double free = width - total;
    const Align j = st.justifyContent;
    if (free > 0) {
      if (j == Align::Center) colOff = free / 2;
      else if (j == Align::End) colOff = free;
    }
  }
  // rows: as high as their items
  int nrows = static_cast<int>(taken.size());
  std::vector<double> rowH(static_cast<size_t>(std::max(nrows, 1)), 0);
  for (int r = 0; r < static_cast<int>(st.gridRows.tracks.size()) && r < nrows; r++) {
    const Track& t = st.gridRows.tracks[static_cast<size_t>(r)];
    if (t.fr == 0 && t.min.definite()) rowH[static_cast<size_t>(r)] = std::max(0.0, t.min.of(std::isnan(definiteH) ? 0 : definiteH));
  }
  auto cellW = [&](const Cell& c) {
    double w = 0;
    for (int k = c.col; k < c.col + c.span && k < ncols; k++) w += colW[static_cast<size_t>(k)] + (k > c.col ? colGap : 0);
    return w;
  };
  for (Cell& c : cells) {
    Box& k = *c.b;
    edges(k, cellW(c));
    const Style& ks = *k.st;
    const Align js = ks.justifySelf == Align::Auto || ks.justifySelf == Align::Normal ? st.justifyItems : ks.justifySelf;
    const bool stretchW = (js == Align::Normal || js == Align::Stretch) && std::isnan(sizeOf(k, ks.width, cellW(c), true)) && !k.replaced;
    const double cw = cellW(c);
    layoutBox(k, cw, cw, definiteH, stretchW ? cw - k.margin[1] - k.margin[3] : NaN, NaN, !stretchW);
    if (c.rspan == 1) rowH[static_cast<size_t>(c.row)] = std::max(rowH[static_cast<size_t>(c.row)], k.h + k.margin[0] + k.margin[2]);
  }
  // (fr rows in a grid of a given height: the room that is left)
  if (!std::isnan(definiteH) && !st.gridRows.tracks.empty()) {
    double frs = 0, usedH = rowGap * std::max(0, nrows - 1);
    for (int r = 0; r < nrows; r++) {
      const bool fr = r < static_cast<int>(st.gridRows.tracks.size()) && st.gridRows.tracks[static_cast<size_t>(r)].fr > 0;
      if (fr) frs += st.gridRows.tracks[static_cast<size_t>(r)].fr;
      else usedH += rowH[static_cast<size_t>(r)];
    }
    if (frs > 0)
      for (int r = 0; r < nrows; r++)
        if (r < static_cast<int>(st.gridRows.tracks.size()) && st.gridRows.tracks[static_cast<size_t>(r)].fr > 0)
          rowH[static_cast<size_t>(r)] = std::max(rowH[static_cast<size_t>(r)], (definiteH - usedH) * st.gridRows.tracks[static_cast<size_t>(r)].fr / frs);
  }
  // (a grid of a given height whose rows are less: its auto rows take the rest – align-content: normal stretches them)
  if (!std::isnan(definiteH) && !cells.empty() && (st.alignContent == Align::Normal || st.alignContent == Align::Stretch)) {
    double sum = rowGap * std::max(0, static_cast<int>(rowH.size()) - 1);
    for (double r : rowH) sum += r;
    std::vector<size_t> autos;
    for (size_t r = 0; r < rowH.size(); r++)
      if (r >= st.gridRows.tracks.size() || (st.gridRows.tracks[r].fr == 0 && !st.gridRows.tracks[r].min.definite())) autos.push_back(r);
    if (sum < definiteH && !autos.empty())
      for (size_t r : autos) rowH[r] += (definiteH - sum) / static_cast<double>(autos.size());
  }
  std::vector<double> rowY(rowH.size(), 0);
  double h = 0;
  for (size_t r = 0; r < rowH.size(); r++) {
    rowY[r] = h;
    h += rowH[r] + (r + 1 < rowH.size() ? rowGap : 0);
  }
  if (cells.empty()) h = 0;
  double rowOff = 0;
  if (!std::isnan(definiteH) && h < definiteH) {
    const Align ac = st.alignContent;
    if (ac == Align::Center) rowOff = (definiteH - h) / 2;
    else if (ac == Align::End) rowOff = definiteH - h;
  }
  for (Cell& c : cells) {
    Box& k = *c.b;
    const Style& ks = *k.st;
    double ch = 0;
    for (int r = c.row; r < c.row + c.rspan && r < static_cast<int>(rowH.size()); r++) ch += rowH[static_cast<size_t>(r)] + (r > c.row ? rowGap : 0);
    const Align as = ks.alignSelf == Align::Auto || ks.alignSelf == Align::Normal ? st.alignItems : ks.alignSelf;
    const bool stretchH = (as == Align::Normal || as == Align::Stretch) && std::isnan(sizeOf(k, ks.height, NaN, false)) && !k.replaced;
    const double cw = cellW(c);
    if (stretchH && std::abs(ch - k.margin[0] - k.margin[2] - k.h) > 0.5) {
      const Align js = ks.justifySelf == Align::Auto || ks.justifySelf == Align::Normal ? st.justifyItems : ks.justifySelf;
      const bool stretchW = (js == Align::Normal || js == Align::Stretch) && std::isnan(sizeOf(k, ks.width, cw, true));
      layoutBox(k, cw, cw, ch, stretchW ? cw - k.margin[1] - k.margin[3] : NaN, ch - k.margin[0] - k.margin[2], !stretchW);
    }
    const Align js = ks.justifySelf == Align::Auto || ks.justifySelf == Align::Normal ? st.justifyItems : ks.justifySelf;
    double dx = k.margin[3], dy = k.margin[0];
    const double roomX = cw - k.w - k.margin[1] - k.margin[3], roomY = ch - k.h - k.margin[0] - k.margin[2];
    if (js == Align::Center) dx += roomX / 2;
    else if (js == Align::End) dx += roomX;
    if (as == Align::Center) dy += roomY / 2;
    else if (as == Align::End) dy += roomY;
    double x = colOff + colX[static_cast<size_t>(c.col)] + dx;
    if (st.rtl) x = width - (colOff + colX[static_cast<size_t>(c.col)]) - cw + dx;
    k.x = left + x;
    k.y = top + rowOff + rowY[static_cast<size_t>(c.row)] + dy;
    k.layoutParent = &b;
  }
  b.contentW = std::max(b.contentW, total);
  return h;
}

// -- one box --

/** lay out what a box holds at a content width; returns the content's height */
double layoutContent(Box& b, double width, double definiteH, double cbH) {
  b.contentW = 0;
  if (b.replaced || b.kind == Box::Text) return 0;
  const Display d = b.st->display;
  if (d == Display::Flex || d == Display::InlineFlex) return layoutFlex(b, width, definiteH, cbH);
  if (d == Display::Grid || d == Display::InlineGrid) return layoutGrid(b, width, definiteH, cbH);
  bool inlineKids = false, blockKids = false;
  for (auto& k : b.kids) {
    if (k->outOfFlow()) continue;
    if (k->inlineLevel) inlineKids = true;
    else blockKids = true;
  }
  if (inlineKids && !blockKids) return layoutInline(b, width);
  // (only absolute boxes inside: their static place)
  return layoutBlocks(b, width, definiteH);
}

void layoutBox(Box& b, double fitW, double cbW, double cbH, double forceW, double forceH, bool shrink) {
  b.lines.clear();
  if (b.kind == Box::Text) {
    b.w = b.h = 0;
    return;
  }
  edges(b, cbW);
  const Style& st = *b.st;
  const double he = hEdges(b), ve = vEdges(b);
  // the width
  double w;
  double replW = NaN, replH = NaN;
  if (b.replaced) {
    intrinsic(b, replW, replH, std::isnan(fitW) ? NaN : fitW - b.margin[1] - b.margin[3] - he);
  }
  if (!std::isnan(forceW)) w = forceW;
  else {
    w = sizeOf(b, st.width, cbW, true);
    if (std::isnan(w) && st.aspectRatio > 0) {
      const double hh = sizeOf(b, st.height, cbH, false);
      if (!std::isnan(hh)) w = (hh - ve) * st.aspectRatio + he;
    }
    if (std::isnan(w)) {
      if (b.replaced) {
        const double hh = sizeOf(b, st.height, cbH, false);
        if (!std::isnan(hh) && replH > 0 && b.node->tag != "input" && b.node->tag != "select" && b.node->tag != "textarea") w = (hh - ve) * replW / replH + he;
        else w = replW + he;
      } else if (shrink) {
        const double avail = (std::isnan(fitW) ? 1e6 : fitW) - b.margin[1] - b.margin[3];
        intrinsicWidths(b);
        w = std::min(std::max(b.minW, avail), b.maxW);
      } else w = (std::isnan(fitW) ? 0 : fitW) - b.margin[1] - b.margin[3];
    }
    w = clampW(b, w, cbW);
  }
  b.w = std::max(w, he);
  const double contentW = std::max(0.0, b.w - he);
  // the height, where it is given
  double fixedH = !std::isnan(forceH) ? forceH : sizeOf(b, st.height, cbH, false);
  if (std::isnan(fixedH) && st.aspectRatio > 0 && std::isnan(forceH)) fixedH = contentW / st.aspectRatio + ve;
  if (std::isnan(fixedH) && b.replaced) {
    if (replW > 0 && b.node->tag != "input" && b.node->tag != "select" && b.node->tag != "textarea" && b.node->tag != "progress" &&
        std::abs(contentW - replW) > 0.01 && replH > 0)
      fixedH = contentW * replH / replW + ve;
    else fixedH = replH + ve;
  }
  if (!std::isnan(fixedH) && std::isnan(forceH)) fixedH = clampH(b, fixedH, cbH);
  const double definiteH = std::isnan(fixedH) ? NaN : std::max(0.0, fixedH - ve);
  double ch = layoutContent(b, contentW, definiteH, cbH);
  // (2.5, lane d: a flex or grid box whose height its min-height makes larger than its content lays its items out in
  //  that height – a browser centres a button's icon in its 44 px, not at its top)
  if (std::isnan(fixedH) && (st.display == Display::Flex || st.display == Display::InlineFlex || st.display == Display::Grid || st.display == Display::InlineGrid)) {
    const double grown = clampH(b, ch + ve, cbH) - ve;
    if (grown > ch + 0.5) {
      layoutContent(b, contentW, grown, grown);
      ch = grown;
    }
  }
  b.contentH = ch;
  double h = std::isnan(fixedH) ? clampH(b, ch + ve, cbH) : fixedH;
  b.h = std::max(h, ve);
  // a button's content stands in its middle (as a browser's buttons do)
  if (b.node && b.node->tag == "button" && !b.lines.empty() && st.display != Display::Flex && st.display != Display::InlineFlex && st.display != Display::Grid) {
    const double room = b.h - ve - ch;
    if (room > 0.5)
      for (Line& l : b.lines) {
        l.y += room / 2;
        l.baseline += room / 2;
        for (Frag& f : l.frags)
          if (f.box && f.box->kind != Box::Text && f.box != &b) {
            f.y += room / 2;
            f.box->y += room / 2;
          }
      }
  }
}

/** the boxes placed absolutely, once their containing block has its size */
void layoutAbsolute(Box& root, const Env& env);

void placeAll(Box& b, double ox, double oy, const Affine& m, std::vector<Box::Clip> clips, double opacity, const Env& env);

}  // namespace

void layout(Box& root, const Env& env) {
  E = &env;
  walk(root, [](Box& b) {
    b.minW = b.maxW = -1;
    b.hasStatic = false;
    b.layoutParent = nullptr;
  });
  const double W = env.vp.width, H = env.vp.height;
  layoutBox(root, W, W, H, W, H, false);
  root.x = root.y = 0;
  layoutAbsolute(root, env);
  Affine id;
  placeAll(root, 0, 0, id, {}, 1, env);
  E = nullptr;
}

void reposition(Box& root, const Env& env) {
  E = &env;
  Affine id;
  placeAll(root, 0, 0, id, {}, 1, env);
  E = nullptr;
}

namespace {

/** the containing block of an absolute box: the nearest positioned ancestor (fixed: the window) */
Box* containingBlock(Box& b) {
  if (b.st->position == Position::Fixed) return nullptr;
  for (Box* p = b.parent; p; p = p->parent)
    if ((p->kind == Box::Element || p->kind == Box::Generated) && (p->st->positioned() || p->st->transformed)) return p;
  return nullptr;
}

/** the page coordinates of a box's border box (layout parents and scrolling, without relative offsets) */
void pagePos(const Box& b, double& x, double& y) {
  x = b.x;
  y = b.y;
  for (const Box* p = b.layoutParent; p; p = p->layoutParent) {
    x += p->x;
    y += p->y;
  }
}

void layoutAbsoluteIn(Box& b, const Env& env, int depth) {
  for (auto& kp : b.kids) {
    Box& k = *kp;
    if (k.outOfFlow()) {
      Box* cb = containingBlock(k);
      const double cbW = cb ? cb->w - cb->bord[1] - cb->bord[3] : env.vp.width;
      const double cbH = cb ? cb->h - cb->bord[0] - cb->bord[2] : env.vp.height;
      const Style& st = *k.st;
      edges(k, cbW);
      const double L = st.left.of(cbW), R = st.right.of(cbW), T = st.top.of(cbH), B = st.bottom.of(cbH);
      const bool hasL = st.left.definite() && !std::isnan(L), hasR = st.right.definite() && !std::isnan(R);
      const bool hasT = st.top.definite() && !std::isnan(T), hasB = st.bottom.definite() && !std::isnan(B);
      double forceW = NaN, forceH = NaN;
      const bool autoW = std::isnan(sizeOf(k, st.width, cbW, true));
      const bool autoH = std::isnan(sizeOf(k, st.height, cbH, false));
      if (autoW && hasL && hasR && !k.replaced) forceW = clampW(k, cbW - L - R - k.margin[1] - k.margin[3], cbW);
      if (autoH && hasT && hasB && !k.replaced) forceH = clampH(k, cbH - T - B - k.margin[0] - k.margin[2], cbH);
      const double fit = hasL && hasR ? cbW - L - R : cbW - (hasL ? L : 0) - (hasR ? R : 0);
      layoutBox(k, fit, cbW, cbH, forceW, forceH, std::isnan(forceW));
      // where: relative to the containing block's padding box
      double x, y;
      const bool lAuto = st.margin[3].isAuto(), rAuto = st.margin[1].isAuto();
      if (hasL) x = L + k.margin[3];
      else if (hasR) x = cbW - R - k.w - k.margin[1];
      else x = NaN;
      if (hasL && hasR && (lAuto || rAuto)) {
        const double free = cbW - L - R - k.w;
        x = L + (lAuto && rAuto ? free / 2 : lAuto ? free : 0);
      }
      if (hasT) y = T + k.margin[0];
      else if (hasB) y = cbH - B - k.h - k.margin[2];
      else y = NaN;
      if (hasT && hasB && st.margin[0].isAuto() && st.margin[2].isAuto()) y = T + (cbH - T - B - k.h) / 2;
      // (no inset given: where it would be in the flow)
      if (std::isnan(x) || std::isnan(y)) {
        double sx, sy;
        pagePos(b, sx, sy);
        sx += k.hasStatic ? k.staticX : b.pad[3] + b.bord[3];
        sy += k.hasStatic ? k.staticY : b.pad[0] + b.bord[0];
        double cx = 0, cy = 0;
        if (cb) {
          pagePos(*cb, cx, cy);
          cx += cb->bord[3];
          cy += cb->bord[0];
        }
        if (std::isnan(x)) x = sx - cx + k.margin[3];
        if (std::isnan(y)) y = sy - cy + k.margin[0];
      }
      k.x = x + (cb ? cb->bord[3] : 0);
      k.y = y + (cb ? cb->bord[0] : 0);
      k.layoutParent = cb;
    }
    if (depth < 200) layoutAbsoluteIn(k, env, depth + 1);
  }
}

void layoutAbsolute(Box& root, const Env& env) { layoutAbsoluteIn(root, env, 0); }

/** page coordinates, scrolling, relative offsets, clips and transforms – parents first */
void placeAll(Box& b, double ox, double oy, const Affine& m, std::vector<Box::Clip> clips, double opacity, const Env& env) {
  (void)ox;
  (void)oy;
  // the layout parent's page position is known (it is an ancestor, placed before)
  double x = b.x, y = b.y;
  const Box* lp = b.layoutParent;
  Affine mm = m;
  std::vector<Box::Clip> cl = clips;
  if (lp) {
    x += lp->ax;
    y += lp->ay;
    // scrolled with its layout parent's content
    if (lp->isScroller() && lp->node && env.scroll) {
      double sl = 0, stp = 0;
      env.scroll(*lp, sl, stp);
      x -= sl;
      y -= stp;
    }
    if (b.st && b.st->position == Position::Fixed) {
      x = b.x;
      y = b.y;
    }
    // (the clips and transforms come from the layout parent's chain – a fixed box: none)
    if (b.st && b.st->position == Position::Fixed && b.kind != Box::Text && b.kind != Box::Anonymous) {
      mm = Affine();
      cl.clear();
    } else {
      mm = lp->m;
      cl = lp->clips;
      if (lp->isScroller()) {
        const double cx = lp->ax + lp->bord[3], cy = lp->ay + lp->bord[0];
        const double cw = lp->w - lp->bord[1] - lp->bord[3], chh = lp->h - lp->bord[0] - lp->bord[2];
        std::array<double, 4> cr{0, 0, 0, 0};
        if (lp->st) {
          const double minSide = std::min(lp->w, lp->h);
          const double minClip = std::max(0.0, std::min(cw, chh));
          const double bPad[4] = {std::max(lp->bord[0], lp->bord[3]), std::max(lp->bord[0], lp->bord[1]), std::max(lp->bord[2], lp->bord[1]), std::max(lp->bord[2], lp->bord[3])};
          for (int k = 0; k < 4; k++) {
            double rv = lp->st->radius[k];
            if (rv < 0) rv = -rv * minSide * 2;
            rv = std::max(0.0, std::min(rv, minSide / 2) - bPad[k]);
            cr[static_cast<size_t>(k)] = std::min(rv, minClip / 2);
          }
        }
        cl.push_back(Box::Clip{cx, cy, cw, chh, lp->m, cr});
      }
    }
  } else if (b.st && b.st->position == Position::Fixed && b.kind != Box::Text && b.kind != Box::Anonymous) {
    // fixed boxes are viewport-relative regardless of DOM parent (containingBlock() returns nullptr -> lp == nullptr)
    x = b.x;
    y = b.y;
    mm = Affine();
    cl.clear();
  } else if (b.parent) {
    // (in the flow of a line or a text box: its parent's)
    x += b.parent->ax;
    y += b.parent->ay;
    mm = b.parent->m;
    cl = b.parent->clips;
  }
  if ((b.kind == Box::Element || b.kind == Box::Generated) && b.st && (b.st->position == Position::Relative || b.st->position == Position::Sticky)) {
    const double cbW = lp ? lp->w : env.vp.width, cbH = lp ? lp->h : env.vp.height;
    const double L = b.st->left.of(cbW), R = b.st->right.of(cbW), T = b.st->top.of(cbH), Bo = b.st->bottom.of(cbH);
    if (b.st->position == Position::Relative) {
      if (b.st->left.definite() && !std::isnan(L)) x += L;
      else if (b.st->right.definite() && !std::isnan(R)) x -= R;
      if (b.st->top.definite() && !std::isnan(T)) y += T;
      else if (b.st->bottom.definite() && !std::isnan(Bo)) y -= Bo;
    }
  }
  b.ax = x;
  b.ay = y;
  b.clips = cl;
  b.opacity = opacity * (b.st && b.kind != Box::Text ? b.st->opacity : 1);
  b.m = mm;
  if ((b.kind == Box::Element || b.kind == Box::Generated) && b.st && b.st->transformed) {
    // around the middle of the box
    const double cx = x + b.w / 2, cy = y + b.h / 2;
    Affine t;
    for (int k = 0; k < 6; k++) t.m[k] = b.st->tf[k];
    t.m[4] += b.st->tfPctX * b.w / 100 * t.m[0] + b.st->tfPctY * b.h / 100 * t.m[2];
    t.m[5] += b.st->tfPctX * b.w / 100 * t.m[1] + b.st->tfPctY * b.h / 100 * t.m[3];
    Affine to, back;
    to.m[4] = -cx;
    to.m[5] = -cy;
    back.m[4] = cx;
    back.m[5] = cy;
    b.m = to.then(t).then(back).then(mm);
  }
  // atoms in lines: relative to this box (set in layoutInline); text boxes: nothing of their own
  for (auto& k : b.kids) {
    if (!k->layoutParent && !k->outOfFlow() && k->kind != Box::Text) {
      // (an inline box: it has no box of its own – where its first fragment is)
      k->x = 0;
      k->y = 0;
    }
    placeAll(*k, 0, 0, b.m, b.clips, b.opacity, env);
  }
  // inline boxes (not atoms): their box is where their fragments are
  if (b.kind == Box::Element && b.st && !b.layoutParent && b.parent && b.st->display == Display::Inline && !b.replaced) {
    // the first line it is in, in the block that holds the lines
    Box* holder = b.parent;
    while (holder && holder->lines.empty()) holder = holder->parent;
    if (holder) {
      double x0 = INFINITY, y0 = INFINITY, x1 = -INFINITY, y1 = -INFINITY;
      for (const Line& l : holder->lines)
        for (const Frag& f : l.frags) {
          bool in = f.box == &b;
          for (const Box* i : f.inlines)
            if (i == &b) in = true;
          if (!in) continue;
          const double fx = holder->ax + holder->pad[3] + holder->bord[3] + f.x;
          const double top = holder->ay + holder->pad[0] + holder->bord[0] + l.baseline - ascentOf(*b.st) - b.pad[0] - b.bord[0];
          const double bottom = holder->ay + holder->pad[0] + holder->bord[0] + l.baseline + descentOf(*b.st) + b.pad[2] + b.bord[2];
          x0 = std::min(x0, fx);
          x1 = std::max(x1, fx + f.w);
          y0 = std::min(y0, top);
          y1 = std::max(y1, bottom);
        }
      if (x0 < INFINITY) {
        b.ax = x0;
        b.ay = y0;
        b.w = x1 - x0;
        b.h = y1 - y0;
      }
    }
  }
}

}  // namespace

}  // namespace fs::pageview
