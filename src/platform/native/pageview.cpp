// SPDX-License-Identifier: AGPL-3.0-only
/** The page, seen without a browser (pageview.h): the copy of the page, painting, pointers and keys. */
#include "platform/native/pageview.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <unordered_map>

#include "core/task.h"
#include "platform/canvas.h"
#include "platform/native/canvas_native.h"
#include "platform/native/dom_native.h"
#include "platform/native/dom_tree.h"
#include "platform/native/native.h"
#include "platform/native/pagecss.h"
#include "platform/native/pagelayout.h"
#include "platform/native/pagetree.h"
#include "platform/plat.h"

namespace fs::pageview {

namespace {

/** the browser's own sheet (what the site's sheets build on): Chromium's, in its dark colour scheme */
const char* const UA_CSS = R"css(
html, body, div, section, article, aside, header, footer, nav, main, form, fieldset, figure, figcaption, details, summary, dialog, address, blockquote, center, dl, dt, dd, hr, h1, h2, h3, h4, h5, h6, p, ul, ol, menu, pre, legend, optgroup, hgroup, search { display: block; }
li { display: list-item; }
table { display: table; } tr { display: table-row; } td, th { display: table-cell; } thead, tbody, tfoot { display: block; } caption { display: block; }
head, script, style, template, title, meta, link, option, datalist, param, source, track, noscript, base { display: none; }
[hidden] { display: none; }
body { margin: 8px; }
h1 { font-size: 2em; margin: 0.67em 0; font-weight: bold; }
h2 { font-size: 1.5em; margin: 0.83em 0; font-weight: bold; }
h3 { font-size: 1.17em; margin: 1em 0; font-weight: bold; }
h4 { margin: 1.33em 0; font-weight: bold; }
h5 { font-size: 0.83em; margin: 1.67em 0; font-weight: bold; }
h6 { font-size: 0.67em; margin: 2.33em 0; font-weight: bold; }
p, dl, blockquote, figure, pre { margin: 1em 0; }
ul, ol, menu { margin: 1em 0; padding-left: 40px; list-style-type: disc; }
ul ul, ol ol, ul ol, ol ul { margin: 0; }
dd { margin-left: 40px; }
fieldset { margin: 0 2px; padding: 0.35em 0.75em 0.625em; border: 2px groove #6b6b6b; }
b, strong, th { font-weight: bold; }
i, em, cite, var, dfn, address { font-style: italic; }
small { font-size: smaller; }
big { font-size: larger; }
sub, sup { font-size: smaller; }
code, kbd, samp, pre, tt { font-family: monospace; }
pre { white-space: pre; }
a { color: #9e9eff; text-decoration: underline; }
mark { background-color: #ffff00; color: #000; }
hr { border: 1px inset #6b6b6b; margin: 0.5em auto; }
summary { display: block; }
img, canvas, svg, video, iframe { display: inline; }
button, input, select, textarea { display: inline-block; font-size: 13.333px; font-family: sans-serif; color: #ffffff; letter-spacing: normal; line-height: normal; text-align: start; }
button, input[type=button], input[type=submit], input[type=reset] { padding: 1px 6px; border: 2px outset #6b6b6b; background-color: #6b6b6b; text-align: center; }
input, textarea { padding: 1px 2px; border: 2px inset #858585; background-color: #3b3b3b; }
select { padding: 1px 2px; border: 1px solid #858585; border-radius: 0; background-color: #3b3b3b; }
input[type=checkbox], input[type=radio] { margin: 3px 3px 3px 4px; padding: 0; border: 0; background-color: transparent; }
input[type=radio] { margin: 3px 3px 0 5px; }
input[type=range] { margin: 2px; padding: 0; border: 0; background-color: transparent; }
input[type=hidden] { display: none; }
textarea { white-space: pre-wrap; }
progress { display: inline-block; vertical-align: -0.2em; }
table { border-collapse: separate; }
td, th { padding: 1px; }
)css";

struct ImgState {
  bool loading = false, done = false;
  Image image;
};

struct Hit {
  RNode* el;
  double x, y, w, h;
  Affine inv;
  const std::vector<Box::Clip>* clips;
  bool pointer;
  Box* box;
};

/** a pointer that the page took */
struct Held {
  int target = 0;          // the element it came down on
  int pointerId = 1;
  bool mouse = false;
  int button = 0;          // (2.5, lane d) the mouse's button: 0 left, 1 middle, 2 right
  double x0 = 0, y0 = 0, x = 0, y = 0;
  double scrollLastX = 0, scrollLastY = 0;
  bool hasScrollLast = false;
  int scroller = 0;        // the box it may scroll
  bool scrolling = false;
  bool cancelled = false;
  int range = 0;           // a slider it moves
  int pickerRow = -1;      // the list of a <select>: the row it came down on
  double pickerScroll0 = 0;
};

struct View {
  Sheets sheets;
  bool sheetsRead = false;
  bool testSheets = false;
  std::string siteBase;
  int viewHandle = 0;
  /** 3.1.6: Optional canvas composited directly by OpenGL ES 3.0 beneath the DOM overlay (skipped in software paint). */
  int gpuCanvasHandle = 0;
  std::unique_ptr<RNode> root;
  std::unique_ptr<Box> boxes;
  std::unordered_map<int, Box*> boxOf;
  uint64_t builtVersion = 0;
  uint64_t builtScrollVersion = 0;
  int builtW = 0, builtH = 0;
  uint64_t dirty = 1, builtDirty = 0;
  double safe[4] = {0, 0, 0, 0};
  Canvas canvas;
  Ctx2D g;
  std::vector<uint8_t> pixels;
  const uint8_t* rawPixels = nullptr;
  int rawW = 0, rawH = 0;
  bool rawBgra = false;
  uint64_t picVersion = 0;
  std::string paintedKey;
  std::vector<Hit> hits;
  std::vector<int> paintedCanvases;
  std::map<int64_t, Held> held;
  int nextPointer = 1000;
  // the list of a <select>
  int picker = 0;
  double pickerScroll = 0;
  std::vector<std::pair<std::string, std::string>> pickerOptions;   // value, text
  double pickerX = 0, pickerY = 0, pickerW = 0, pickerH = 0, pickerRowH = 48;
  std::unordered_map<std::string, Image> svgs;
  std::unordered_map<std::string, ImgState> images;
  std::unordered_map<std::string, double> measured;
  Canvas measureCanvas;
  Ctx2D measureCtx;
  std::string measureFont;
  // what it costs (said in the log now and then: the page is laid out and painted on the game's thread)
  double layoutMs = 0, paintMs = 0, toldAt = 0;
  int layouts = 0, paints = 0;
};

View& view() {
  static View* v = new View();
  return *v;
}

std::string lower(std::string s) {
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

bool boolProp(const std::string& p) {
  return p == "hidden" || p == "disabled" || p == "checked" || p == "open" || p == "selected" || p == "multiple" || p == "draggable" || p == "spellcheck" || p == "readOnly" ||
         p == "required" || p == "muted" || p == "loop" || p == "indeterminate" || p == "autofocus" || p == "inert";
}

/** a file of the site (its address under siteBase – a mounted folder, or the network), "" when it is not there */
std::string siteText(const std::string& name) {
  try {
    const plat::Response r = plat::native::wait(plat::fetch(view().siteBase + name));
    if (r.ok()) return std::string(r.body.begin(), r.body.end());
  } catch (const std::exception&) {
  }
  return "";
}

void readSheets() {
  View& v = view();
  if (v.sheetsRead) return;
  v.sheetsRead = true;
  v.sheets = Sheets();
  v.sheets.add(UA_CSS, true);
  if (v.testSheets) return;
  // the sheets index.html links, in its order (and the boot's own <style>, which only the boot screen uses, not)
  std::vector<std::string> names;
  {
    const std::string s = siteText("index.html");
    if (!s.empty()) {
      size_t at = 0;
      while ((at = s.find("<link", at)) != std::string::npos) {
        const size_t end = s.find('>', at);
        const std::string tag = s.substr(at, end - at);
        at = end;
        if (tag.find("stylesheet") == std::string::npos) continue;
        const size_t href = tag.find("href=\"");
        if (href == std::string::npos) continue;
        names.push_back(tag.substr(href + 6, tag.find('"', href + 6) - href - 6));
      }
    }
  }
  if (names.empty()) names = {"css/style.css", "css/maps.css", "css/learn.css", "css/theory.css", "css/world.css", "css/mapview.css", "css/forklift.css", "css/mapreport.css", "css/editor.css", "css/editor-s26.css" /* 2.6 lane s */, "css/editor-x26.css" /* 2.6 lane x */};
  for (const std::string& n : names) {
    const std::string css = siteText(n);
    if (!css.empty()) v.sheets.add(css);
    else std::fprintf(stderr, "pageview: no style sheet %s%s\n", v.siteBase.c_str(), n.c_str());
  }
}

double measure(const std::string& font, const std::string& text) {
  View& v = view();
  std::string key = font;
  key += '\x1f';
  key += text;
  auto it = v.measured.find(key);
  if (it != v.measured.end()) return it->second;
  if (!v.measureCtx.handle()) {
    v.measureCanvas = Canvas(1, 1);
    v.measureCtx = v.measureCanvas.getContext2D();
  }
  if (v.measureFont != font) {
    v.measureCtx.font(font);
    v.measureFont = font;
  }
  const double w = v.measureCtx.measureText(text).width;
  if (v.measured.size() > 20000) v.measured.clear();
  v.measured.emplace(std::move(key), w);
  return w;
}

std::string resolveUrl(const std::string& src) {
  if (src.find("://") != std::string::npos || src.rfind("data:", 0) == 0 || src.rfind("blob:", 0) == 0) return src;
  std::string s = src;
  if (s.rfind("./", 0) == 0) s = s.substr(2);
  if (!s.empty() && s[0] == '/') return plat::locationBase() + s.substr(1);
  return plat::locationBase() + s;
}

Task<void> loadImg(std::string src) {
  Image im = co_await loadImage(resolveUrl(src));
  View& v = view();
  ImgState& s = v.images[src];
  s.done = true;
  s.loading = false;
  s.image = im;
  v.dirty++;
}

bool imageSize(const RNode& img, double& w, double& h) {
  View& v = view();
  const std::string src = img.attr("src");
  if (src.empty()) return false;
  ImgState& s = v.images[src];
  if (!s.done) {
    if (!s.loading) {
      s.loading = true;
      loadImg(src).detach();
    }
    return false;
  }
  if (!s.image) return false;
  w = s.image.width;
  h = s.image.height;
  return true;
}

// ------------------------------------------------------------------------------- the page copied

std::unique_ptr<RNode> copyNode(int h) {
  const dom::tree::Node* n = dom::tree::get(h);
  auto r = std::make_unique<RNode>();
  r->h = h;
  if (!n) return r;
  r->tag = lower(n->tag);
  if (r->tag == "#text") {
    r->text = n->data;
    return r;
  }
  for (const auto& [k, val] : n->props) {
    if (k == "innerHTML" || k == "scrollTop" || k == "scrollLeft") continue;
    if (k == "id") {
      r->id = val;
      continue;
    }
    if (boolProp(k)) {
      if (val == "1") r->attrs[lower(k)] = "";
      continue;
    }
    r->attrs[lower(k)] = val;
  }
  for (const auto& [k, val] : n->attrs) {
    const std::string lk = lower(k);
    if (lk == "class") {
      std::string w;
      for (char c : val + " ") {
        if (c == ' ') {
          if (!w.empty()) r->classes.push_back(w);
          w.clear();
        } else w += c;
      }
      continue;
    }
    if (lk == "id") {
      r->id = val;
      continue;
    }
    r->attrs[lk] = val;
  }
  r->classes.insert(r->classes.end(), n->classes.begin(), n->classes.end());
  for (const auto& [k, val] : n->styles) r->inlineStyle[k] = val;
  if (r->tag == "svg") {
    r->svg = dom::native::html(dom::El::of(h));
    return r;
  }
  const auto inner = n->props.find("innerHTML");
  if (inner != n->props.end() && !inner->second.empty()) parseMarkup(inner->second, *r);
  for (int k : n->kids) {
    auto c = copyNode(k);
    c->parent = r.get();
    r->kids.push_back(std::move(c));
  }
  return r;
}

void styleTree(RNode& n, const RNode* parent) {
  if (n.isText()) return;
  const Sheets& s = view().sheets;
  s.compute(n, parent ? &parent->style : nullptr, parent ? &parent->vars : nullptr, n.style, n.vars);
  n.before.reset();
  n.after.reset();
  n.placeholder.reset();
  if (n.style.display == Display::None) return;
  std::unordered_map<std::string, std::string> pv;
  for (const char* p : {"before", "after", "placeholder"}) {
    if (!s.hasPseudo(n, p)) continue;
    auto st = std::make_unique<Style>();
    s.compute(n, &n.style, &n.vars, *st, pv, p);
    if (std::string(p) == "before") n.before = std::move(st);
    else if (std::string(p) == "after") n.after = std::move(st);
    else n.placeholder = std::move(st);
  }
  for (auto& k : n.kids) styleTree(*k, &n);
}

int scrollOf(const RNode& n, const char* which) {
  const dom::tree::Node* dn = dom::tree::get(n.h);
  if (!dn) return 0;
  auto it = dn->props.find(which);
  return it == dn->props.end() ? 0 : static_cast<int>(std::lround(std::strtod(it->second.c_str(), nullptr)));
}

double scrollMax(const Box& b, bool vertical) {
  const double client = vertical ? b.h - b.bord[0] - b.bord[2] : b.w - b.bord[1] - b.bord[3];
  const double content = vertical ? b.contentH + b.pad[0] + b.pad[2] : b.contentW + b.pad[1] + b.pad[3];
  return std::max(0.0, content - client);
}

/** what a box holds reaches this far (for scrollHeight: the content and the boxes laid out in it) */
void extent(Box& b) {
  // (the boxes inside a scrolling box that reach further than its flow: absolute ones, transformed …)
  double far = b.contentH + b.pad[0] + b.pad[2];
  double wide = b.contentW + b.pad[1] + b.pad[3];
  for (auto& k : b.kids)
    if (k->layoutParent == &b && k->kind != Box::Text) {
      far = std::max(far, k->y - b.bord[0] + k->h + k->margin[2] + b.pad[2] * 0);
      wide = std::max(wide, k->x - b.bord[3] + k->w + k->margin[1]);
    }
  b.contentH = far - b.pad[0] - b.pad[2];
  b.contentW = wide - b.pad[1] - b.pad[3];
}

void writePlaced(View& v) {
  if (!v.root) return;
  std::function<void(const RNode&)> place = [&](const RNode& n) {
    // (2.5, lane d: the 3D view is not laid out here – its box is the window's, as the host set it; written over with
    //  nothing, a tap on the world measured against an empty canvas and was dropped: no "Teleport here", no "Edit")
    if (n.h && n.h == v.viewHandle) return;
    if (n.h && !n.isText()) {
      auto it = v.boxOf.find(n.h);
      if (it == v.boxOf.end()) dom::tree::placed(n.h, 0, 0, 0, 0, 0, 0);
      else {
        Box& b = *it->second;
        if (b.isScroller()) extent(b);
        double ox = b.ax, oy = b.ay;
        if (!b.m.identity()) b.m.apply(b.ax, b.ay, ox, oy);
        const double sw = std::max(b.w - b.bord[1] - b.bord[3], b.contentW + b.pad[1] + b.pad[3]);
        const double sh = std::max(b.h - b.bord[0] - b.bord[2], b.contentH + b.pad[0] + b.pad[2]);
        dom::tree::placed(n.h, ox, oy, b.w * std::hypot(b.m.m[0], b.m.m[1]), b.h * std::hypot(b.m.m[2], b.m.m[3]), sw, sh);
      }
    }
    for (const auto& k : n.kids) place(*k);
  };
  place(*v.root);
}

Env makeEnv(int W, int H) {
  View& v = view();
  Env env;
  env.vp.width = W;
  env.vp.height = H;
  env.vp.coarse = plat::matchMedia("(pointer: coarse)");
  for (int k = 0; k < 4; k++) env.vp.safe[k] = v.safe[k];
  env.measure = measure;
  env.imageSize = imageSize;
  env.scroll = [](const Box& b, double& left, double& top) {
    // (sized now: what it holds is known – clamped to what can be scrolled)
    Box& bb = const_cast<Box&>(b);
    extent(bb);
    left = std::clamp(static_cast<double>(scrollOf(*b.node, "scrollLeft")), 0.0, scrollMax(b, false));
    top = std::clamp(static_cast<double>(scrollOf(*b.node, "scrollTop")), 0.0, scrollMax(b, true));
  };
  return env;
}

void rebuild(int W, int H) {
  View& v = view();
  const double started = plat::nowMs();
  readSheets();
  Env env = makeEnv(W, H);
  if (env.vp.width != v.sheets.viewport().width || env.vp.height != v.sheets.viewport().height || env.vp.coarse != v.sheets.viewport().coarse || v.builtW == 0) v.sheets.viewport(env.vp);
  states.focused = dom::tree::focused();
  states.active.clear();
  for (const auto& [id, hd] : v.held)
    if (!hd.scrolling && !hd.cancelled)
      for (int cur = hd.target; cur; cur = dom::tree::get(cur) ? dom::tree::get(cur)->parent : 0) states.active.push_back(cur);
  // (what was hit before points into the boxes that go now: it is found again when the page is painted)
  v.hits.clear();
  v.paintedKey.clear();
  v.boxes.reset();
  v.root = copyNode(dom::tree::html());
  styleTree(*v.root, nullptr);
  const int skip = v.viewHandle;
  v.boxes = build(*v.root, v.sheets, [skip](const RNode& n) { return n.h && n.h == skip; });
  layout(*v.boxes, env);
  // the boxes back to the page (getBoundingClientRect & co.)
  v.boxOf.clear();
  walk(*v.boxes, [&](Box& b) {
    if (b.kind == Box::Element && b.node && b.node->h) v.boxOf[b.node->h] = &b;
  });
  writePlaced(v);
  v.builtVersion = dom::tree::version();
  v.builtScrollVersion = dom::tree::scrollVersion();
  v.builtW = W;
  v.builtH = H;
  v.builtDirty = v.dirty;
  v.layoutMs += plat::nowMs() - started;
  v.layouts++;
}

void repositionScroll(int W, int H) {
  View& v = view();
  if (!v.boxes) return;
  Env env = makeEnv(W, H);
  reposition(*v.boxes, env);
  writePlaced(v);
  v.hits.clear();
  v.paintedKey.clear();
  v.builtScrollVersion = dom::tree::scrollVersion();
}

bool layoutFresh(int W, int H) {
  View& v = view();
  return v.boxes && v.builtVersion == dom::tree::version() && v.builtW == W && v.builtH == H && v.builtDirty == v.dirty;
}

void ensureSize(int W, int H) {
  View& v = view();
  if (!layoutFresh(W, H)) rebuild(W, H);
  else if (v.builtScrollVersion != dom::tree::scrollVersion()) repositionScroll(W, H);
}

void ensure() {
  const int W = static_cast<int>(std::lround(plat::innerWidth())), H = static_cast<int>(std::lround(plat::innerHeight()));
  ensureSize(W, H);
}

// -------------------------------------------------------------------------------------- painting

struct Painter {
  const Ctx2D& g;
  double ratio;
  std::vector<Hit>& hits;
  double viewW;
  double viewH;
  const std::vector<Box::Clip>* clipNow = nullptr;
  bool clipped = false;

  /** Fast screen & axis-aligned clip culling so scrolled off-screen elements skip rasterization. */
  bool boxVisible(const Box& b, double padLeft = 4.0, double padRight = 4.0, double padY = 4.0) const {
    if (b.st && b.st->display == Display::ListItem) padLeft = std::max(padLeft, b.st->fontSize * 3.0 + 16.0);
    const double bw = b.isScroller() ? b.w : std::max(b.w, b.contentW + b.pad[1] + b.pad[3] + b.bord[1] + b.bord[3]);
    const double bh = b.isScroller() ? b.h : std::max(b.h, b.contentH + b.pad[0] + b.pad[2] + b.bord[0] + b.bord[2]);
    double x0 = b.ax - padLeft, y0 = b.ay - padY, x1 = b.ax + bw + padRight, y1 = b.ay + bh + padY;
    if (!b.m.identity()) {
      double cx[4], cy[4];
      b.m.apply(x0, y0, cx[0], cy[0]);
      b.m.apply(x1, y0, cx[1], cy[1]);
      b.m.apply(x1, y1, cx[2], cy[2]);
      b.m.apply(x0, y1, cx[3], cy[3]);
      x0 = std::min({cx[0], cx[1], cx[2], cx[3]});
      x1 = std::max({cx[0], cx[1], cx[2], cx[3]});
      y0 = std::min({cy[0], cy[1], cy[2], cy[3]});
      y1 = std::max({cy[0], cy[1], cy[2], cy[3]});
    }
    if (x1 < 0 || y1 < 0 || x0 > viewW || y0 > viewH) return false;
    for (const Box::Clip& c : b.clips) {
      if (c.w <= 0 || c.h <= 0) return false;
      if (c.m.identity()) {
        if (x1 < c.x || y1 < c.y || x0 > c.x + c.w || y0 > c.y + c.h) return false;
      }
    }
    return true;
  }

  /** Effective vertical clip window in box-local coords (for line culling when unrotated). */
  bool clipYRange(const Box& b, double& yMin, double& yMax) const {
    if (!b.m.identity()) return false;
    yMin = -4.0;
    yMax = viewH + 4.0;
    for (const Box::Clip& c : b.clips) {
      if (!c.m.identity()) continue;
      yMin = std::max(yMin, c.y - 4.0);
      yMax = std::min(yMax, c.y + c.h + 4.0);
    }
    return yMin <= yMax;
  }

  void state(const Box& b) {
    // the clips (when they differ from those set), then the box's transform
    const std::vector<Box::Clip>* want = &b.clips;
    bool same = clipNow && clipNow->size() == want->size();
    if (same)
      for (size_t i = 0; i < want->size(); i++) {
        const Box::Clip &a = (*want)[i], &c = (*clipNow)[i];
        if (a.x != c.x || a.y != c.y || a.w != c.w || a.h != c.h || a.r != c.r) same = false;
      }
    if (!same) {
      if (clipped) g.restore();
      clipped = false;
      if (!want->empty()) {
        g.save();
        clipped = true;
        for (const Box::Clip& c : *want) {
          setM(c.m);
          roundRect(c.x, c.y, std::max(0.0, c.w), std::max(0.0, c.h), c.r);
          g.clip();
        }
      }
      clipNow = want;
    }
    setM(b.m);
    g.globalAlpha(std::clamp(b.opacity, 0.0, 1.0));
  }
  void setM(const Affine& m) { g.setTransform(m.m[0] * ratio, m.m[1] * ratio, m.m[2] * ratio, m.m[3] * ratio, m.m[4] * ratio, m.m[5] * ratio); }
  void done() {
    if (clipped) g.restore();
    clipped = false;
    clipNow = nullptr;
  }

  static void radii(const Box& b, double w, double h, std::array<double, 4>& r) {
    for (int k = 0; k < 4; k++) {
      double v = b.st->radius[k];
      if (v < 0) v = -v * std::min(w, h) * 2;   // (a percentage: of the box – 50 % a circle)
      r[static_cast<size_t>(k)] = std::max(0.0, std::min(v, std::min(w, h) / 2));
    }
  }

  void roundRect(double x, double y, double w, double h, const std::array<double, 4>& r) {
    g.beginPath();
    if (r[0] == 0 && r[1] == 0 && r[2] == 0 && r[3] == 0) g.rect(x, y, w, h);
    else g.roundRect(x, y, w, h, r);
  }

  void background(const Box& b) {
    const Style& st = *b.st;
    if (!st.visible) return;
    const bool bg = st.background.visible() || st.gradient;
    const bool border = st.border[0] + st.border[1] + st.border[2] + st.border[3] > 0;
    if (!bg && !border) return;
    std::array<double, 4> r;
    radii(b, b.w, b.h, r);
    const double x = b.ax, y = b.ay, w = b.w, h = b.h;
    if (st.background.visible()) {
      g.fillStyle(st.background.css());
      roundRect(x, y, w, h, r);
      g.fill();
    }
    if (st.gradient && !st.gradient->stops.empty()) {
      const Gradient& gr = *st.gradient;
      CanvasGradient grad;
      if (gr.radial) {
        grad = g.createRadialGradient(x + w / 2, y + h / 2, 0, x + w / 2, y + h / 2, std::hypot(w, h) / 2);
      } else {
        const double a = gr.angle * M_PI / 180;
        const double dx = std::sin(a), dy = -std::cos(a);
        const double len = std::abs(w * dx) + std::abs(h * dy);
        const double cx = x + w / 2, cy = y + h / 2;
        grad = g.createLinearGradient(cx - dx * len / 2, cy - dy * len / 2, cx + dx * len / 2, cy + dy * len / 2);
      }
      // stops without a place: spread between their neighbours
      std::vector<double> at(gr.stops.size());
      for (size_t i = 0; i < gr.stops.size(); i++) at[i] = gr.stops[i].at;
      if (at.front() < 0) at.front() = 0;
      if (at.back() < 0) at.back() = 1;
      for (size_t i = 1; i < at.size(); i++) {
        if (at[i] >= 0) {
          at[i] = std::max(at[i], at[i - 1]);
          continue;
        }
        size_t j = i;
        while (j < at.size() && at[j] < 0) j++;
        for (size_t k = i; k < j; k++) at[k] = at[i - 1] + (at[j] - at[i - 1]) * static_cast<double>(k - i + 1) / static_cast<double>(j - i + 1);
      }
      for (size_t i = 0; i < gr.stops.size(); i++) grad.addColorStop(std::clamp(at[i], 0.0, 1.0), gr.stops[i].color.css());
      g.fillStyle(grad);
      roundRect(x, y, w, h, r);
      g.fill();
    }
    if (border) {
      const bool uniform = st.border[0] == st.border[1] && st.border[1] == st.border[2] && st.border[2] == st.border[3];
      bool sameColour = true;
      for (int k = 1; k < 4; k++)
        if (st.borderColor[k].r != st.borderColor[0].r || st.borderColor[k].g != st.borderColor[0].g || st.borderColor[k].b != st.borderColor[0].b || st.borderColor[k].a != st.borderColor[0].a)
          sameColour = false;
      if (uniform && sameColour) {
        if (!st.borderColor[0].visible()) return;
        const double bw = st.border[0];
        std::array<double, 4> ri;
        for (int k = 0; k < 4; k++) ri[static_cast<size_t>(k)] = std::max(0.0, r[static_cast<size_t>(k)] - bw / 2);
        g.strokeStyle(st.borderColor[0].css());
        g.lineWidth(bw);
        roundRect(x + bw / 2, y + bw / 2, w - bw, h - bw, ri);
        g.stroke();
      } else {
        const double t = st.border[0], rr = st.border[1], bo = st.border[2], l = st.border[3];
        auto side = [&](int k, double sx, double sy, double sw, double sh) {
          if (st.border[k] <= 0 || !st.borderColor[k].visible()) return;
          g.fillStyle(st.borderColor[k].css());
          g.fillRect(sx, sy, sw, sh);
        };
        side(0, x + r[0] * 0.3, y, w - (r[0] + r[1]) * 0.3, t);
        side(2, x + r[3] * 0.3, y + h - bo, w - (r[2] + r[3]) * 0.3, bo);
        side(3, x, y + t, l, h - t - bo);
        side(1, x + w - rr, y + t, rr, h - t - bo);
      }
    }
  }

  void text(const std::string& s, const Style& st, double x, double baseline, bool rtl = false) {
    if (s.empty() || !st.visible) return;
    g.font(st.font());
    // (2.5, lane y: a piece of a right-to-left run – its letters laid from the right, by the bidi algorithm)
    g.direction(rtl ? "rtl" : "ltr");
    if (st.letterSpacing != 0) {
      char buf[32];
      std::snprintf(buf, sizeof buf, "%.2fpx", st.letterSpacing);
      g.letterSpacing(buf);
    }
    g.textAlign("left");
    g.textBaseline("alphabetic");
    for (const Shadow& sh : st.textShadow) {
      if (!sh.color.visible()) continue;
      g.fillStyle(sh.color.css(0.85));
      if (sh.x == 0 && sh.y == 0) {
        const double d = std::min(1.5, std::max(0.75, sh.blur / 2));
        for (const auto& [ox, oy] : std::initializer_list<std::pair<double, double>>{{-d, 0}, {d, 0}, {0, -d}, {0, d}}) g.fillText(s, x + ox, baseline + oy);
      } else g.fillText(s, x + sh.x, baseline + sh.y);
    }
    g.fillStyle(st.color.css());
    g.fillText(s, x, baseline);
    if (st.underline) g.fillRect(x, baseline + std::max(1.0, st.fontSize * 0.1), measure(st.font(), s), std::max(1.0, st.fontSize / 14));
    if (st.letterSpacing != 0) g.letterSpacing("0px");
  }

  void lines(const Box& b) {
    if (b.lines.empty()) return;
    const double ox = b.ax + b.pad[3] + b.bord[3], oy = b.ay + b.pad[0] + b.bord[0];
    double clipY0 = -1e9, clipY1 = 1e9;
    const bool cullY = clipYRange(b, clipY0, clipY1);
    // the backgrounds and borders of inline boxes, line by line
    for (const Line& l : b.lines) {
      if (cullY && (oy + l.y + l.h < clipY0 || oy + l.y > clipY1)) continue;
      std::vector<const Box*> seen;
      for (const Frag& f : l.frags)
        for (const Box* in : f.inlines) {
          if (std::find(seen.begin(), seen.end(), in) != seen.end()) continue;
          seen.push_back(in);
          const Style& s = *in->st;
          if (!s.background.visible() && !(s.border[0] + s.border[2] > 0) && !s.gradient) continue;
          double x0 = INFINITY, x1 = -INFINITY;
          for (const Frag& f2 : l.frags) {
            bool inside = false;
            for (const Box* i2 : f2.inlines)
              if (i2 == in) inside = true;
            if (f2.box == in) inside = true;
            if (!inside) continue;
            x0 = std::min(x0, f2.x);
            x1 = std::max(x1, f2.x + f2.w);
          }
          if (x0 >= x1) continue;
          Box tmp;
          tmp.st = &s;
          tmp.ax = ox + x0 - in->pad[3] - in->bord[3];
          tmp.ay = oy + l.baseline - s.fontSize * 0.93 - in->pad[0] - in->bord[0];
          tmp.w = x1 - x0 + in->pad[3] + in->bord[3] + in->pad[1] + in->bord[1];
          tmp.h = s.fontSize * 1.18 + in->pad[0] + in->pad[2] + in->bord[0] + in->bord[2];
          background(tmp);
        }
    }
    for (const Line& l : b.lines) {
      if (cullY && (oy + l.y + l.h + 8.0 < clipY0 || oy + l.y - 8.0 > clipY1)) continue;
      for (const Frag& f : l.frags)
        if (!f.text.empty() && f.st) text(f.text, *f.st, ox + f.x, oy + l.baseline, f.rtl());
    }
  }

  Image svgImage(const RNode& n, const Color& color) {
    View& v = view();
    std::string markup = n.svg;
    // (currentColor: the element's colour)
    char hex[16];
    std::snprintf(hex, sizeof hex, "#%02x%02x%02x", static_cast<int>(color.r), static_cast<int>(color.g), static_cast<int>(color.b));
    for (size_t at = 0; (at = markup.find("currentColor", at)) != std::string::npos;) {
      markup.replace(at, 12, hex);
      at += 7;
    }
    if (markup.find("xmlns=") == std::string::npos) {
      const size_t at = markup.find("<svg");
      if (at != std::string::npos) markup.insert(at + 4, " xmlns=\"http://www.w3.org/2000/svg\"");
    }
    auto it = v.svgs.find(markup);
    if (it != v.svgs.end()) return it->second;
    if (v.svgs.size() > 600) {
      for (auto& [k, im] : v.svgs) freeImage(im);
      v.svgs.clear();
    }
    Image im = canvasNative::decodeNow(std::vector<uint8_t>(markup.begin(), markup.end()));
    v.svgs.emplace(markup, im);
    return im;
  }

  void control(const Box& b) {
    const RNode& n = *b.node;
    const Style& st = *b.st;
    const double cx = b.ax + b.bord[3] + b.pad[3], cy = b.ay + b.bord[0] + b.pad[0];
    const double cw = std::max(0.0, b.w - b.bord[1] - b.bord[3] - b.pad[1] - b.pad[3]), ch = std::max(0.0, b.h - b.bord[0] - b.bord[2] - b.pad[0] - b.pad[2]);
    const std::string type = lower(n.attr("type"));
    const Color accent = st.accent.visible() ? st.accent : Color{153, 200, 255, 1};
    const bool disabled = n.has("disabled");
    if (disabled) g.globalAlpha(b.opacity * 0.5);
    if (n.tag == "input" && (type == "checkbox" || type == "radio")) {
      const double s = std::min(cw, ch), x = cx + (cw - s) / 2, y = cy + (ch - s) / 2;
      const bool on = n.has("checked");
      g.beginPath();
      if (type == "radio") g.arc(x + s / 2, y + s / 2, s / 2 - 0.5, 0, 2 * M_PI);
      else g.roundRect(x + 0.5, y + 0.5, s - 1, s - 1, std::max(1.0, s * 0.15));
      g.fillStyle(on ? accent.css() : "#3b3b3b");
      g.fill();
      g.strokeStyle(on ? accent.css() : "#858585");
      g.lineWidth(1);
      g.stroke();
      if (on) {
        if (type == "radio") {
          g.beginPath();
          g.arc(x + s / 2, y + s / 2, s * 0.22, 0, 2 * M_PI);
          g.fillStyle("#1b1b1b");
          g.fill();
        } else {
          g.beginPath();
          g.moveTo(x + s * 0.22, y + s * 0.52);
          g.lineTo(x + s * 0.42, y + s * 0.72);
          g.lineTo(x + s * 0.78, y + s * 0.3);
          g.strokeStyle("#1b1b1b");
          g.lineWidth(std::max(1.5, s * 0.14));
          g.lineCap("round");
          g.lineJoin("round");
          g.stroke();
        }
      }
    } else if (n.tag == "input" && type == "range") {
      const double mn = n.has("min") ? std::atof(n.attr("min").c_str()) : 0, mx = n.has("max") ? std::atof(n.attr("max").c_str()) : 100;
      double val = n.has("value") ? std::atof(n.attr("value").c_str()) : (mn + mx) / 2;
      const double f = mx > mn ? std::clamp((val - mn) / (mx - mn), 0.0, 1.0) : 0;
      const double r = std::min(ch / 2, 8.0), ty = cy + ch / 2;
      const double x0 = cx + r, x1 = cx + cw - r, tx = x0 + (x1 - x0) * f;
      g.fillStyle("#858585");
      g.beginPath();
      g.roundRect(cx, ty - 2, cw, 4, 2);
      g.fill();
      g.fillStyle(accent.css());
      g.beginPath();
      g.roundRect(cx, ty - 2, std::max(0.0, tx - cx), 4, 2);
      g.fill();
      g.beginPath();
      g.arc(tx, ty, r, 0, 2 * M_PI);
      g.fill();
    } else if (n.tag == "progress" || n.tag == "meter") {
      const double mx = n.has("max") ? std::max(1e-9, std::atof(n.attr("max").c_str())) : 1;
      const double f = n.has("value") ? std::clamp(std::atof(n.attr("value").c_str()) / mx, 0.0, 1.0) : 0.3;
      g.fillStyle("#3b3b3b");
      g.beginPath();
      g.roundRect(cx, cy, cw, ch, std::min(ch / 2, 4.0));
      g.fill();
      g.fillStyle(accent.css());
      g.beginPath();
      g.roundRect(cx, cy, cw * f, ch, std::min(ch / 2, 4.0));
      g.fill();
    } else if (n.tag == "select") {
      const std::string t = selectText(n);
      const double arrow = st.fontSize * 0.9;
      g.save();
      g.beginPath();
      g.rect(cx, cy, std::max(0.0, cw - arrow), ch);
      g.clip();
      const double base = cy + ch / 2 + st.fontSize * 0.34;
      text(t, st, cx + 2, base);
      g.restore();
      // the arrow
      const double ax = cx + cw - arrow * 0.6, ay = cy + ch / 2;
      g.beginPath();
      g.moveTo(ax - arrow * 0.3, ay - arrow * 0.15);
      g.lineTo(ax, ay + arrow * 0.18);
      g.lineTo(ax + arrow * 0.3, ay - arrow * 0.15);
      g.strokeStyle(st.color.css());
      g.lineWidth(1.6);
      g.stroke();
    } else if (n.tag == "input" || n.tag == "textarea") {
      bool placeholder = false;
      std::string t = inputText(n, placeholder);
      Style ts = st;
      if (placeholder && n.placeholder) ts = *n.placeholder;
      else if (placeholder) ts.color.a *= 0.55;
      g.save();
      g.beginPath();
      g.rect(cx, cy, cw, ch);
      g.clip();
      if (n.tag == "textarea") {
        double y = cy + st.fontSize;
        size_t at = 0;
        while (at <= t.size()) {
          size_t nl = t.find('\n', at);
          if (nl == std::string::npos) nl = t.size();
          text(t.substr(at, nl - at), ts, cx, y);
          y += st.lineHeightPx();
          at = nl + 1;
        }
      } else {
        const double tw = placeholder ? 0 : measure(st.font(), t);
        // (a long value: its end is seen, where one types)
        const double x = tw > cw && n.h == states.focused ? cx + cw - tw - 2 : cx;
        const double base = cy + ch / 2 + st.fontSize * 0.34;
        text(t, ts, x, base);
        if (n.h && n.h == states.focused) {
          const double caret = placeholder ? cx : x + tw + 1;
          g.fillStyle(st.color.css());
          g.fillRect(std::min(caret, cx + cw - 1), cy + ch / 2 - st.fontSize * 0.6, 1.5, st.fontSize * 1.2);
        }
      }
      g.restore();
    }
    if (disabled) g.globalAlpha(b.opacity);
  }

  void replaced(const Box& b) {
    const RNode& n = *b.node;
    const Style& st = *b.st;
    if (!st.visible) return;
    const double cx = b.ax + b.bord[3] + b.pad[3], cy = b.ay + b.bord[0] + b.pad[0];
    const double cw = b.w - b.bord[1] - b.bord[3] - b.pad[1] - b.pad[3], ch = b.h - b.bord[0] - b.bord[2] - b.pad[0] - b.pad[2];
    if (cw <= 0 || ch <= 0) return;
    if (n.tag == "svg") {
      const Image im = svgImage(n, st.color);
      if (im) g.drawImage(im, cx, cy, cw, ch);
    } else if (n.tag == "canvas" && n.h) {
      if (n.h == view().gpuCanvasHandle) return;
      const dom::El el = dom::El::of(n.h);
      view().paintedCanvases.push_back(n.h);
      if (el.width() > 0 && el.height() > 0) {
        const Canvas c(el);
        g.drawImage(c, cx, cy, cw, ch);
      }
    } else if (n.tag == "img") {
      auto it = view().images.find(n.attr("src"));
      if (it != view().images.end() && it->second.done && it->second.image) {
        const Image& im = it->second.image;
        const double iw = im.width, ih = im.height;
        if (iw > 0 && ih > 0 && st.objectFit != ObjectFit::Fill) {
          if (st.objectFit == ObjectFit::Cover) {
            const double imgAspect = iw / ih;
            const double boxAspect = cw / ch;
            double sx = 0, sy = 0, sw = iw, sh = ih;
            if (imgAspect > boxAspect) {
              sw = ih * boxAspect;
              sx = (iw - sw) * 0.5;
            } else {
              sh = iw / boxAspect;
              sy = (ih - sh) * 0.5;
            }
            g.drawImage(im, sx, sy, sw, sh, cx, cy, cw, ch);
          } else if (st.objectFit == ObjectFit::Contain || st.objectFit == ObjectFit::ScaleDown) {
            double sc = std::min(cw / iw, ch / ih);
            if (st.objectFit == ObjectFit::ScaleDown) sc = std::min(1.0, sc);
            const double dw = iw * sc, dh = ih * sc;
            g.drawImage(im, 0, 0, iw, ih, cx + (cw - dw) * 0.5, cy + (ch - dh) * 0.5, dw, dh);
          } else {
            // ObjectFit::None: draw centered at natural size clipped to the content box.
            g.save();
            g.beginPath();
            g.rect(cx, cy, cw, ch);
            g.clip();
            g.drawImage(im, cx + (cw - iw) * 0.5, cy + (ch - ih) * 0.5, iw, ih);
            g.restore();
          }
        } else {
          g.drawImage(im, cx, cy, cw, ch);
        }
      }
    } else control(b);
  }

  void listMarker(const Box& b) {
    if (!b.node || b.st->display != Display::ListItem || !b.st->listStyle || b.lines.empty()) return;
    const bool ordered = b.node->parent && b.node->parent->tag == "ol";
    std::string mark = "\xe2\x80\xa2";
    if (ordered) {
      int index = 1;
      for (const auto& k : b.node->parent->kids) {
        if (k.get() == b.node) break;
        if (!k->isText() && k->tag == "li") index++;
      }
      mark = std::to_string(index) + ".";
    }
    const Line& l = b.lines.front();
    const double w = measure(b.st->font(), mark);
    text(mark, *b.st, b.ax + b.bord[3] + b.pad[3] - w - b.st->fontSize * 0.5, b.ay + b.pad[0] + b.bord[0] + l.baseline);
  }

  void scrollbar(const Box& b) {
    if (!b.isScroller() || !b.node) return;
    if (b.st->overflowY != Overflow::Auto && b.st->overflowY != Overflow::Scroll) return;
    if (!boxVisible(b)) return;
    const double mx = scrollMax(b, true);
    if (mx <= 1) return;
    state(b);
    const double clientH = b.h - b.bord[0] - b.bord[2];
    const double top = std::clamp(static_cast<double>(scrollOf(*b.node, "scrollTop")), 0.0, mx);
    const double barH = std::max(24.0, clientH * clientH / (clientH + mx));
    const double y = b.ay + b.bord[0] + (clientH - barH) * top / mx;
    g.fillStyle("rgba(255, 255, 255, 0.28)");
    g.beginPath();
    g.roundRect(b.ax + b.w - b.bord[1] - 5, y + 2, 3, barH - 4, 1.5);
    g.fill();
  }

  /** the box itself: its background, border, what it shows (lines, a picture, a control) */
  void self(Box& b) {
    if (b.kind == Box::Text || b.kind == Box::Anonymous) {
      if (b.kind == Box::Anonymous) {
        if (!boxVisible(b)) return;
        state(b);
        lines(b);
      }
      return;
    }
    if (!b.st) return;
    if (!boxVisible(b)) return;
    state(b);
    const bool inlineBox = b.st->display == Display::Inline && !b.replaced;
    // (the root's and the body's backgrounds lie under the 3D view – #view fills the window over them – and are not
    //  seen; painted, they would hide the 3D picture under the interface)
    const bool underView = b.node && view().viewHandle && (b.node->h == dom::tree::html() || b.node->h == dom::tree::body());
    if (!inlineBox && !underView) background(b);
    if (b.replaced) replaced(b);
    else {
      listMarker(b);
      lines(b);
    }
    if (b.node) {
      Hit h;
      h.el = b.kind == Box::Element ? b.node : b.node;
      h.x = b.ax;
      h.y = b.ay;
      h.w = b.w;
      h.h = b.h;
      if (!b.m.invert(h.inv)) h.inv = Affine();
      h.clips = &b.clips;
      h.pointer = b.st->pointerEvents && b.st->visible;
      h.box = &b;
      hits.push_back(h);
    }
  }

  static bool layer(const Box& b) {
    if (b.kind != Box::Element && b.kind != Box::Generated) return false;
    return b.st->positioned() || b.st->opacity < 1 || b.st->transformed;
  }

  void flow(Box& b, std::vector<Box*>& layers) {
    for (auto& k : b.kids) {
      if (layer(*k)) {
        layers.push_back(k.get());
        continue;
      }
      self(*k);
      flow(*k, layers);
      if (k->kind == Box::Element) scrollbar(*k);
    }
  }

  void stack(Box& ctx) {
    self(ctx);
    std::vector<Box*> layers;
    flow(ctx, layers);
    std::stable_sort(layers.begin(), layers.end(), [](const Box* a, const Box* c) { return (a->st->zAuto ? 0 : a->st->zIndex) < (c->st->zAuto ? 0 : c->st->zIndex); });
    for (Box* l : layers) stack(*l);
    if (ctx.kind == Box::Element) scrollbar(ctx);
  }
};

void paintPicker(const Ctx2D& g, double ratio, double W, double H) {
  View& v = view();
  if (!v.picker) return;
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  g.globalAlpha(1);
  g.fillStyle("rgba(0, 0, 0, 0.55)");
  g.fillRect(0, 0, W, H);
  const double rowH = v.pickerRowH;
  const double w = std::min(W - 32, 420.0);
  const double listH = rowH * static_cast<double>(v.pickerOptions.size());
  const double h = std::min(H - 32, listH);
  v.pickerX = (W - w) / 2;
  v.pickerY = (H - h) / 2;
  v.pickerW = w;
  v.pickerH = h;
  v.pickerScroll = std::clamp(v.pickerScroll, 0.0, std::max(0.0, listH - h));
  g.fillStyle("#18222e");
  g.beginPath();
  g.roundRect(v.pickerX, v.pickerY, w, h, 12);
  g.fill();
  g.strokeStyle("rgba(255, 255, 255, 0.25)");
  g.lineWidth(1);
  g.stroke();
  g.save();
  g.beginPath();
  g.roundRect(v.pickerX, v.pickerY, w, h, 12);
  g.clip();
  const std::string current = dom::El::of(v.picker).value();
  g.font("400 16px sans-serif");
  g.textBaseline("middle");
  g.textAlign("left");
  for (size_t i = 0; i < v.pickerOptions.size(); i++) {
    const double y = v.pickerY + static_cast<double>(i) * rowH - v.pickerScroll;
    if (y + rowH < v.pickerY || y > v.pickerY + h) continue;
    const bool on = v.pickerOptions[i].first == current;
    if (on) {
      g.fillStyle("#ffcc00");
      g.fillRect(v.pickerX, y, w, rowH);
    }
    if (i) {
      g.fillStyle("rgba(255, 255, 255, 0.1)");
      g.fillRect(v.pickerX + 12, y, w - 24, 1);
    }
    g.fillStyle(on ? "#111111" : "#eef2f6");
    g.fillText(v.pickerOptions[i].second, v.pickerX + 16, y + rowH / 2, w - 32);
  }
  g.restore();
}

// ---------------------------------------------------------------------------------- hit testing

/**
 * 3.1.3 perf: Populate `v.hits` directly from the laid-out Box tree in stacking order with ZERO
 * canvas resize, ZERO software rasterization, and ZERO RGBA readback (replaces calling paint(..., 1)
 * on every scroll/tap hit-test, which previously caused double full-screen repaints + reallocations).
 */
void rebuildHits() {
  View& v = view();
  v.hits.clear();
  if (!v.boxes) return;
  const double viewW = static_cast<double>(v.builtW);
  const double viewH = static_cast<double>(v.builtH);
  auto visible = [&](const Box& b) -> bool {
    const double bw = b.isScroller() ? b.w : std::max(b.w, b.contentW + b.pad[1] + b.pad[3] + b.bord[1] + b.bord[3]);
    const double bh = b.isScroller() ? b.h : std::max(b.h, b.contentH + b.pad[0] + b.pad[2] + b.bord[0] + b.bord[2]);
    double x0 = b.ax - 4.0, y0 = b.ay - 4.0, x1 = b.ax + bw + 4.0, y1 = b.ay + bh + 4.0;
    if (!b.m.identity()) {
      double cx[4], cy[4];
      b.m.apply(x0, y0, cx[0], cy[0]);
      b.m.apply(x1, y0, cx[1], cy[1]);
      b.m.apply(x1, y1, cx[2], cy[2]);
      b.m.apply(x0, y1, cx[3], cy[3]);
      x0 = std::min({cx[0], cx[1], cx[2], cx[3]});
      x1 = std::max({cx[0], cx[1], cx[2], cx[3]});
      y0 = std::min({cy[0], cy[1], cy[2], cy[3]});
      y1 = std::max({cy[0], cy[1], cy[2], cy[3]});
    }
    if (x1 < 0 || y1 < 0 || x0 > viewW || y0 > viewH) return false;
    for (const Box::Clip& c : b.clips) {
      if (c.w <= 0 || c.h <= 0) return false;
      if (c.m.identity()) {
        if (x1 < c.x || y1 < c.y || x0 > c.x + c.w || y0 > c.y + c.h) return false;
      }
    }
    return true;
  };
  auto pushSelf = [&](Box& b) {
    if (b.kind == Box::Text || !b.st || !visible(b) || !b.node) return;
    Hit h;
    h.el = b.node;
    h.x = b.ax;
    h.y = b.ay;
    h.w = b.w;
    h.h = b.h;
    if (!b.m.invert(h.inv)) h.inv = Affine();
    h.clips = &b.clips;
    h.pointer = b.st->pointerEvents && b.st->visible;
    h.box = &b;
    v.hits.push_back(h);
  };
  std::function<void(Box&, std::vector<Box*>&)> walkFlow = [&](Box& b, std::vector<Box*>& layers) {
    for (auto& k : b.kids) {
      if (Painter::layer(*k)) {
        layers.push_back(k.get());
        continue;
      }
      pushSelf(*k);
      walkFlow(*k, layers);
    }
  };
  std::function<void(Box&)> walkStack = [&](Box& ctx) {
    pushSelf(ctx);
    std::vector<Box*> layers;
    walkFlow(ctx, layers);
    std::stable_sort(layers.begin(), layers.end(), [](const Box* a, const Box* c) { return (a->st->zAuto ? 0 : a->st->zIndex) < (c->st->zAuto ? 0 : c->st->zIndex); });
    for (Box* l : layers) walkStack(*l);
  };
  walkStack(*v.boxes);
}

/** True only when pressing `el` could visibly trigger a CSS :active button/control rule. */
bool wantsActiveRepaint(int el) {
  for (int cur = el; cur; cur = dom::tree::get(cur) ? dom::tree::get(cur)->parent : 0) {
    const dom::tree::Node* n = dom::tree::get(cur);
    if (!n) break;
    const std::string t = lower(n->tag);
    if (t == "canvas") return false;
    if (t == "button" || t == "a" || t == "summary" || t == "input" || t == "select" || t == "label") return true;
  }
  return false;
}

const Hit* hitAt(double x, double y, bool any = false) {
  View& v = view();
  for (size_t i = v.hits.size(); i-- > 0;) {
    const Hit& h = v.hits[i];
    if (!h.pointer && !any) continue;
    double px, py;
    h.inv.apply(x, y, px, py);
    if (px < h.x || py < h.y || px >= h.x + h.w || py >= h.y + h.h) continue;
    bool inside = true;
    for (const Box::Clip& c : *h.clips) {
      Affine inv;
      if (!c.m.invert(inv)) continue;
      double cx, cy;
      inv.apply(x, y, cx, cy);
      if (cx < c.x || cy < c.y || cx >= c.x + c.w || cy >= c.y + c.h) inside = false;
    }
    if (!inside) continue;
    return &h;
  }
  return nullptr;
}

/** the page's element for a hit (an element of an innerHTML: the nearest one of the page) */
int pageElement(const RNode* n) {
  for (; n; n = n->parent)
    if (n->h && !n->isText()) return n->h;
  return 0;
}

int hitElement(double x, double y) {
  const Hit* h = hitAt(x, y);
  if (!h) return 0;
  const int el = pageElement(h->el);
  // (the root and the body are not the interface: what lands there is the 3D view's)
  if (el == dom::tree::html() || el == dom::tree::body() || el == view().viewHandle) return 0;
  return el;
}

/** the nearest box (from an element up) that can scroll (vertically or across) */
int scrollerAt(int el, bool vertical) {
  View& v = view();
  for (int cur = el; cur; cur = dom::tree::get(cur) ? dom::tree::get(cur)->parent : 0) {
    auto it = v.boxOf.find(cur);
    if (it == v.boxOf.end()) continue;
    const Box& b = *it->second;
    if (!b.isScroller()) continue;
    const Overflow o = vertical ? b.st->overflowY : b.st->overflowX;
    if ((o == Overflow::Auto || o == Overflow::Scroll) && scrollMax(b, vertical) > 0.5) return cur;
  }
  return 0;
}

void scrollBy(int el, double dx, double dy) {
  View& v = view();
  auto it = v.boxOf.find(el);
  if (it == v.boxOf.end()) return;
  const Box& b = *it->second;
  const dom::El e = dom::El::of(el);
  if (dy != 0) {
    const double top = std::clamp(e.num("scrollTop") + dy, 0.0, scrollMax(b, true));
    e.set("scrollTop", std::round(top));
  }
  if (dx != 0) {
    const double left = std::clamp(e.num("scrollLeft") + dx, 0.0, scrollMax(b, false));
    e.set("scrollLeft", std::round(left));
  }
  dom::native::dispatch(e, "scroll");
}

int closestEl(int el, const std::function<bool(const dom::tree::Node&)>& want) {
  for (int cur = el; cur; cur = dom::tree::get(cur) ? dom::tree::get(cur)->parent : 0) {
    const dom::tree::Node* n = dom::tree::get(cur);
    if (n && want(*n)) return cur;
  }
  return 0;
}

std::string propOf(const dom::tree::Node& n, const char* p) {
  auto it = n.props.find(p);
  if (it != n.props.end()) return it->second;
  auto a = n.attrs.find(p);
  return a != n.attrs.end() ? a->second : "";
}

bool focusable(const dom::tree::Node& n) {
  const std::string t = lower(n.tag);
  if (t == "input" || t == "select" || t == "textarea" || t == "button") return propOf(n, "disabled") != "1";
  if (t == "a" && !propOf(n, "href").empty()) return true;
  return n.props.count("tabIndex") || n.attrs.count("tabindex");
}

bool editable(int el) {
  const dom::tree::Node* n = dom::tree::get(el);
  if (!n) return false;
  const std::string t = lower(n->tag);
  if (t == "textarea") return propOf(*n, "readOnly") != "1" && propOf(*n, "disabled") != "1";
  if (t != "input") return false;
  const std::string type = lower(propOf(*n, "type"));
  return (type.empty() || type == "text" || type == "search" || type == "number" || type == "url" || type == "email" || type == "password" || type == "tel") &&
         propOf(*n, "readOnly") != "1" && propOf(*n, "disabled") != "1";
}

void setRange(int el, double x, bool change) {
  View& v = view();
  auto it = v.boxOf.find(el);
  if (it == v.boxOf.end()) return;
  const Box& b = *it->second;
  const dom::El e = dom::El::of(el);
  const std::string mnS = e.getAttribute("min").empty() ? e.get("min") : e.getAttribute("min");
  const std::string mxS = e.getAttribute("max").empty() ? e.get("max") : e.getAttribute("max");
  const std::string stS = e.getAttribute("step").empty() ? e.get("step") : e.getAttribute("step");
  const double mn = mnS.empty() ? 0 : std::atof(mnS.c_str()), mx = mxS.empty() ? 100 : std::atof(mxS.c_str());
  const double step = stS.empty() || stS == "any" ? (stS == "any" ? 0 : 1) : std::atof(stS.c_str());
  const double cx = b.ax + b.bord[3] + b.pad[3], cw = b.w - b.bord[1] - b.bord[3] - b.pad[1] - b.pad[3];
  double f = cw > 0 ? std::clamp((x - cx) / cw, 0.0, 1.0) : 0;
  double val = mn + (mx - mn) * f;
  if (step > 0) val = mn + std::round((val - mn) / step) * step;
  val = std::clamp(val, std::min(mn, mx), std::max(mn, mx));
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.10g", val);
  if (e.value() != buf || change) {
    if (e.value() != buf) {
      e.value(std::string(buf));
      dom::native::dispatch(e, "input");
    }
    if (change) dom::native::dispatch(e, "change");
  }
}

void openPicker(int el) {
  View& v = view();
  v.picker = el;
  v.pickerScroll = 0;
  v.pickerOptions.clear();
  std::function<void(int)> collect = [&](int h) {
    const dom::tree::Node* n = dom::tree::get(h);
    if (!n) return;
    for (int k : n->kids) {
      const dom::tree::Node* c = dom::tree::get(k);
      if (!c) continue;
      const std::string t = lower(c->tag);
      if (t == "option") {
        const std::string text = dom::native::text(dom::El::of(k));
        const std::string value = c->props.count("value") ? c->props.at("value") : c->attrs.count("value") ? c->attrs.at("value") : text;
        if (propOf(*c, "hidden") != "1") v.pickerOptions.emplace_back(value, text);
      } else if (t == "optgroup") collect(k);
    }
  };
  collect(el);
  // (the one chosen in view)
  const std::string current = dom::El::of(el).value();
  for (size_t i = 0; i < v.pickerOptions.size(); i++)
    if (v.pickerOptions[i].first == current) v.pickerScroll = std::max(0.0, static_cast<double>(i) * v.pickerRowH - 120);
  v.dirty++;
}

dom::Event pointerEvent(const char* type, const Held& hd, double x, double y) {
  dom::Event e;
  e.type = type;
  e.clientX = e.offsetX = x;
  e.clientY = e.offsetY = y;
  e.pointerId = hd.pointerId;
  e.pointerType = hd.mouse ? "mouse" : "touch";
  e.isPrimary = true;
  e.button = std::string(type) == "pointermove" ? -1 : hd.button;
  e.buttons = std::string(type) == "pointerup" || std::string(type) == "pointercancel" ? 0 : hd.button == 2 ? 2 : hd.button == 1 ? 4 : 1;
  return e;
}

void click(int target, double x, double y, bool mouse) {
  if (!target) return;
  const dom::tree::Node* n = dom::tree::get(target);
  if (!n) return;
  // (a disabled control and what is in it: nothing)
  if (closestEl(target, [](const dom::tree::Node& c) {
        const std::string t = lower(c.tag);
        return (t == "button" || t == "input" || t == "select" || t == "textarea") && propOf(c, "disabled") == "1";
      }))
    return;
  const std::string tag = lower(n->tag);
  if (tag == "input") {
    const std::string type = lower(propOf(*n, "type"));
    if (type == "checkbox" || type == "radio") {
      if (type == "radio" && propOf(*n, "checked") == "1") {
        dom::Event e;
        e.type = "click";
        e.clientX = x;
        e.clientY = y;
        e.pointerType = mouse ? "mouse" : "touch";
        dom::native::dispatch(dom::El::of(target), e);
        return;
      }
      // (radio buttons of one name: the others are unchecked)
      if (type == "radio") {
        const std::string name = propOf(*n, "name");
        if (!name.empty()) {
          int formRoot = target;
          while (dom::tree::get(formRoot) && dom::tree::get(formRoot)->parent) formRoot = dom::tree::get(formRoot)->parent;
          for (const dom::El& r : dom::El::of(formRoot).querySelectorAll("input"))
            if (r.get("type") == "radio" && r.get("name") == name && r.handle() != target) r.checked(false);
        }
      }
      dom::El::of(target).click();
      return;
    }
  }
  dom::Event e;
  e.type = "click";
  e.clientX = e.offsetX = x;
  e.clientY = e.offsetY = y;
  e.pointerType = mouse ? "mouse" : "touch";
  const bool go = dom::native::dispatch(dom::El::of(target), e);
  if (!go) return;
  // a label clicks its control (for=…, or the one inside it)
  const int label = closestEl(target, [](const dom::tree::Node& c) { return lower(c.tag) == "label"; });
  if (label) {
    const dom::El l = dom::El::of(label);
    dom::El control;
    const std::string f = l.getAttribute("for").empty() ? l.get("htmlFor") : l.getAttribute("for");
    if (!f.empty()) control = dom::getElementById(f);
    if (!control) control = l.querySelector("input, select, textarea, button");
    if (control && control.handle() != target && !control.contains(dom::El::of(target))) {
      if (control.get("tagName") == "SELECT") openPicker(control.handle());
      else if (editable(control.handle())) control.focus();
      else click(control.handle(), x, y, mouse);
    }
  }
  // <a href="...">: open external links through the platform URL opener
  const int anchor = closestEl(target, [](const dom::tree::Node& c) { return lower(c.tag) == "a" && !propOf(c, "href").empty(); });
  if (anchor) {
    const std::string href = propOf(*dom::tree::get(anchor), "href");
    if (!href.empty() && href[0] != '#') plat::openTab(href);
  }
  // <details>: its summary opens and closes it
  const int summary = closestEl(target, [](const dom::tree::Node& c) { return lower(c.tag) == "summary"; });
  if (summary) {
    const dom::tree::Node* s = dom::tree::get(summary);
    if (s && s->parent && lower(dom::tree::get(s->parent)->tag) == "details") {
      const dom::El d = dom::El::of(s->parent);
      d.set("open", !d.flag("open"));
      dom::native::dispatch(d, "toggle");
    }
  }
}

int commonAncestor(int a, int b) {
  for (int x = a; x; x = dom::tree::get(x) ? dom::tree::get(x)->parent : 0)
    for (int y = b; y; y = dom::tree::get(y) ? dom::tree::get(y)->parent : 0)
      if (x == y) return x;
  return 0;
}

std::string utf8Pop(std::string s) {
  if (s.empty()) return s;
  size_t cut = s.size() - 1;
  while (cut > 0 && (static_cast<unsigned char>(s[cut]) & 0xc0) == 0x80) cut--;
  return s.substr(0, cut);
}

}  // namespace

// ------------------------------------------------------------------------------------- the API

void install(const dom::El& viewEl, const std::string& siteBase) {
  View& v = view();
  v.viewHandle = viewEl.handle();
  v.siteBase = siteBase;
  if (!v.siteBase.empty() && v.siteBase.back() != '/') v.siteBase += '/';
  v.sheetsRead = false;
  v.testSheets = false;
  v.builtW = 0;
  v.dirty++;
  sdlOverlayHook = [] {
    const Picture p = paint(static_cast<int>(std::lround(plat::innerWidth())), static_cast<int>(std::lround(plat::innerHeight())), std::clamp(plat::devicePixelRatio(), 1.0, 1.5), true);
    OverlayImage o;
    o.rgba = p.rgba;
    o.width = p.width;
    o.height = p.height;
    o.version = p.version;
    o.bgra = p.bgra;
    return o;
  };
  sdlOverlayPointerHook = [](const OverlayPointer& p) { return pointer(p, p.id < 0); };
  sdlOverlayWheelHook = [](double x, double y, double dx, double dy) { return wheel(x, y, dx, dy); };
  sdlOverlayTextHook = [](const std::string& t) { return text(t); };
  sdlOverlayKeyHook = [](const std::string& code, bool down) { return key(code, down); };
  sdlOverlayWantsText = [] { return wantsText(); };
}

void uninstall() {
  sdlOverlayHook = nullptr;
  sdlOverlayPointerHook = nullptr;
  sdlOverlayWheelHook = nullptr;
  sdlOverlayTextHook = nullptr;
  sdlOverlayKeyHook = nullptr;
  sdlOverlayWantsText = nullptr;
  View& v = view();
  v.boxes.reset();
  v.root.reset();
  v.boxOf.clear();
  v.hits.clear();
  v.held.clear();
  v.picker = 0;
  v.paintedKey.clear();
  v.viewHandle = 0;
  v.gpuCanvasHandle = 0;
  v.rawPixels = nullptr;
  v.rawW = v.rawH = 0;
  v.rawBgra = false;
  v.dirty++;
}

void setGpuCanvas(int canvasElement) {
  View& v = view();
  if (v.gpuCanvasHandle == canvasElement) return;
  v.gpuCanvasHandle = canvasElement;
  v.paintedKey.clear();
  v.dirty++;
}

int gpuCanvas() { return view().gpuCanvasHandle; }

void safeArea(double top, double right, double bottom, double left) {
  View& v = view();
  if (v.safe[0] == top && v.safe[1] == right && v.safe[2] == bottom && v.safe[3] == left) return;
  v.safe[0] = top;
  v.safe[1] = right;
  v.safe[2] = bottom;
  v.safe[3] = left;
  v.builtW = 0;
  v.dirty++;
}

void layoutNow(int width, int height) {
  ensureSize(width, height);
}

Picture paint(int width, int height, double ratio, bool allowBgra) {
  View& v = view();
  if (width <= 0 || height <= 0) return Picture{};
  layoutNow(width, height);
  const int pw = static_cast<int>(std::lround(width * ratio)), ph = static_cast<int>(std::lround(height * ratio));
  // painted again only when something shown changed (the page, scrolling, the window, a canvas in it)
  std::string key = std::to_string(v.builtVersion) + "/" + std::to_string(v.builtScrollVersion) + "/" + std::to_string(v.builtDirty) + "/" + std::to_string(pw) + "x" +
                    std::to_string(ph) + "/" + std::to_string(v.picker) + "/" + std::to_string(static_cast<long>(v.pickerScroll)) + "/" + std::to_string(v.gpuCanvasHandle);
  for (int c : v.paintedCanvases) {
    const dom::El el = dom::El::of(c);
    if (!el) continue;
    key += "," + std::to_string(el.width()) + "x" + std::to_string(el.height()) + ":" +
           std::to_string(canvasNative::version(Canvas(el).getContext2D()));
  }
  if (key == v.paintedKey) {
    if (allowBgra && v.rawPixels && v.rawW == pw && v.rawH == ph) {
      const uint8_t* ptr = nullptr;
      int rw = 0, rh = 0, st = 0;
      bool bgra = false;
      if (canvasNative::rawSurface(v.canvas.el().handle(), ptr, rw, rh, st, bgra) && ptr == v.rawPixels && rw == pw && rh == ph) {
        return Picture{v.rawPixels, pw, ph, v.picVersion, v.rawBgra};
      }
    }
    if (!allowBgra && !v.pixels.empty()) return Picture{v.pixels.data(), pw, ph, v.picVersion, false};
    if (!allowBgra && v.rawPixels && v.rawW == pw && v.rawH == ph) {
      int w = 0, h = 0;
      canvasNative::pixels(v.canvas.el().handle(), v.pixels, w, h, true, false);
      return Picture{v.pixels.data(), w, h, v.picVersion, false};
    }
  }
  v.paintedCanvases.clear();
  const double started = plat::nowMs();
  if (!v.g.handle() || v.canvas.width() != pw || v.canvas.height() != ph) {
    if (!v.g.handle()) v.canvas = Canvas(pw, ph);
    v.canvas.width(pw);
    v.canvas.height(ph);
    v.g = v.canvas.getContext2D();
  }
  const Ctx2D& g = v.g;
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.clearRect(0, 0, pw, ph);
  v.hits.clear();
  {
    Painter painter{g, ratio, v.hits, static_cast<double>(width), static_cast<double>(height)};
    if (v.boxes) painter.stack(*v.boxes);
    painter.done();
  }
  paintPicker(g, ratio, width, height);
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.globalAlpha(1);
  const uint8_t* outPtr = nullptr;
  int w = pw, h = ph;
  bool outBgra = false;
  if (allowBgra) {
    const uint8_t* raw = nullptr;
    int rw = 0, rh = 0, st = 0;
    bool bgra = false;
    if (canvasNative::rawSurface(v.canvas.el().handle(), raw, rw, rh, st, bgra) && rw == pw && rh == ph && st == pw * 4) {
      v.rawPixels = raw;
      v.rawW = rw;
      v.rawH = rh;
      v.rawBgra = bgra;
      v.pixels.clear();
      outPtr = raw;
      w = rw;
      h = rh;
      outBgra = bgra;
    }
  }
  if (!outPtr) {
    v.rawPixels = nullptr;
    v.rawW = v.rawH = 0;
    v.rawBgra = false;
    canvasNative::pixels(v.canvas.el().handle(), v.pixels, w, h, true, false);
    outPtr = v.pixels.data();
    outBgra = false;
  }
  // (the key once more: the canvases painted are known now)
  key = std::to_string(v.builtVersion) + "/" + std::to_string(v.builtScrollVersion) + "/" + std::to_string(v.builtDirty) + "/" + std::to_string(pw) + "x" +
        std::to_string(ph) + "/" + std::to_string(v.picker) + "/" + std::to_string(static_cast<long>(v.pickerScroll)) + "/" + std::to_string(v.gpuCanvasHandle);
  for (int c : v.paintedCanvases) {
    const dom::El el = dom::El::of(c);
    if (!el) continue;
    key += "," + std::to_string(el.width()) + "x" + std::to_string(el.height()) + ":" +
           std::to_string(canvasNative::version(Canvas(el).getContext2D()));
  }
  v.paintedKey = key;
  v.picVersion++;
  v.paintMs += plat::nowMs() - started;
  v.paints++;
  if (started - v.toldAt > 30000) {
    if (v.toldAt > 0 && v.paints > 0)
      std::printf("pageview: %d layouts (%.1f ms each), %d pictures (%.1f ms each) in the last %.0f s\n", v.layouts, v.layouts ? v.layoutMs / v.layouts : 0.0, v.paints,
                  v.paintMs / v.paints, (started - v.toldAt) / 1000);
    v.toldAt = started;
    v.layoutMs = v.paintMs = 0;
    v.layouts = v.paints = 0;
  }
  return Picture{outPtr, w, h, v.picVersion, outBgra};
}

int elementAt(double x, double y) {
  ensure();
  if (view().hits.empty()) rebuildHits();
  return hitElement(x, y);
}

bool find(const std::string& selector, const std::string& text, double& x, double& y, int& handle) {
  ensure();
  View& v = view();
  if (!v.root) return false;
  bool found = false, stop = false;
  std::function<void(RNode&)> look = [&](RNode& n) {
    if (found || stop || n.isText()) return;
    if (n.style.display == Display::None) return;
    for (auto& k : n.kids) look(*k);
    if (found || stop || !n.h) return;
    auto it = v.boxOf.find(n.h);
    if (it == v.boxOf.end()) return;
    const Box& b = *it->second;
    if (b.w <= 0 || b.h <= 0 || !b.st->visible) return;
    if (!selector.empty() && !matches(n, selector)) return;
    if (!text.empty() && dom::native::text(dom::El::of(n.h)).find(text) == std::string::npos) return;
    double cx = b.ax + b.w / 2, cy = b.ay + b.h / 2;
    b.m.apply(b.ax + b.w / 2, b.ay + b.h / 2, cx, cy);
    // (it must be what a finger there would touch: not under something else, not clipped away)
    if (view().hits.empty()) rebuildHits();
    const int at = hitElement(cx, cy);
    if (!at || !(at == n.h || dom::El::of(n.h).contains(dom::El::of(at)))) {
      // (out of sight in a box that scrolls: scrolled to, as a finger would – found when the page is laid out again)
      if (const int sc = scrollerAt(n.h, true)) {
        const Box& sb = *v.boxOf.at(sc);
        const double top = sb.ay + sb.bord[0], bottom = sb.ay + sb.h - sb.bord[2];
        if (cy < top + 4 || cy > bottom - 4) {
          scrollBy(sc, 0, cy - (top + bottom) / 2);
          stop = true;
        }
      }
      return;
    }
    x = cx;
    y = cy;
    handle = n.h;
    found = true;
  };
  look(*v.root);
  return found;
}

std::string describe(size_t maxLines) {
  ensure();
  View& v = view();
  std::string out;
  size_t lines = 0;
  if (!v.root) return out;
  std::function<void(const RNode&, int)> walkN = [&](const RNode& n, int depth) {
    if (n.isText() || lines >= maxLines) return;
    if (n.style.display == Display::None) return;
    auto it = n.h ? v.boxOf.find(n.h) : v.boxOf.end();
    char buf[160];
    if (it != v.boxOf.end()) {
      const Box& b = *it->second;
      std::snprintf(buf, sizeof buf, " [%.0f,%.0f %.0fx%.0f]%s", b.ax, b.ay, b.w, b.h, n.style.pointerEvents ? "" : " (no pointer)");
    } else std::snprintf(buf, sizeof buf, " [no box]");
    std::string line(static_cast<size_t>(depth) * 2, ' ');
    line += n.tag;
    if (!n.id.empty()) line += "#" + n.id;
    for (const std::string& c : n.classes) line += "." + c;
    line += buf;
    std::string t;
    for (const auto& k : n.kids)
      if (k->isText()) t += k->text;
    if (!t.empty()) line += " \"" + t.substr(0, 40) + "\"";
    out += line + "\n";
    lines++;
    for (const auto& k : n.kids) walkN(*k, depth + 1);
  };
  walkN(*v.root, 0);
  return out;
}

size_t rules() {
  readSheets();
  return view().sheets.empty() ? 0 : 1;
}

void useSheets(const std::vector<std::string>& css) {
  View& v = view();
  v.sheets = Sheets();
  v.sheets.add(UA_CSS, true);
  for (const std::string& c : css) v.sheets.add(c);
  v.sheetsRead = true;
  v.testSheets = true;
  v.builtW = 0;
  v.dirty++;
}

bool pointer(const OverlayPointer& p, bool mouse) {
  View& v = view();
  ensure();
  if (p.type == "down") {
    // the list of a <select> over everything
    if (v.picker) {
      Held hd;
      hd.mouse = mouse;
      hd.x0 = hd.x = p.x;
      hd.y0 = hd.y = p.y;
      hd.pickerScroll0 = v.pickerScroll;
      if (p.x >= v.pickerX && p.x < v.pickerX + v.pickerW && p.y >= v.pickerY && p.y < v.pickerY + v.pickerH)
        hd.pickerRow = static_cast<int>((p.y - v.pickerY + v.pickerScroll) / v.pickerRowH);
      else hd.pickerRow = -2;   // (outside: closes it)
      v.held[p.id] = hd;
      return true;
    }
    if (v.hits.empty()) rebuildHits();
    const int target = hitElement(p.x, p.y);
    if (!target) {
      // (a field that had the focus loses it when the view is touched)
      if (const int f = dom::tree::focused(); f && editable(f)) dom::El::of(f).blur();
      return false;
    }
    Held hd;
    hd.target = target;
    hd.mouse = mouse;
    hd.button = mouse ? p.button : 0;
    hd.pointerId = mouse ? 1 : v.nextPointer++;
    hd.x0 = hd.x = p.x;
    hd.y0 = hd.y = p.y;
    hd.scroller = scrollerAt(target, true);
    if (!hd.scroller) hd.scroller = scrollerAt(target, false);
    const dom::tree::Node* tn = dom::tree::get(target);
    if (tn && lower(tn->tag) == "input" && lower(propOf(*tn, "type")) == "range" && propOf(*tn, "disabled") != "1") hd.range = target;
    v.held[p.id] = hd;
    // 3.1.3 perf: Only rebuild CSS :active when pressing an interactive button/control (skips full DOM
    // copy + style + layout on every touch-scroll start or map canvas touch!).
    if (wantsActiveRepaint(target)) v.dirty++;   // (:active)
    dom::Event e = pointerEvent("pointerdown", hd, p.x, p.y);
    dom::native::dispatch(dom::El::of(target), e);
    if (!mouse) {
      dom::Event t;
      t.type = "touchstart";
      t.touches.push_back(dom::TouchPoint{hd.pointerId, p.x, p.y});
      t.changedTouches = t.touches;
      dom::native::dispatch(dom::El::of(target), t);
    } else {
      dom::Event m = pointerEvent("mousedown", hd, p.x, p.y);
      dom::native::dispatch(dom::El::of(target), m);
    }
    // the focus: to what can have it, else away from a field
    const int f = closestEl(target, focusable);
    if (f) dom::El::of(f).focus();
    else if (const int was = dom::tree::focused(); was && editable(was)) dom::El::of(was).blur();
    if (hd.range) setRange(hd.range, p.x, false);
    return true;
  }
  auto it = v.held.find(p.id);
  if (it == v.held.end()) return false;
  Held& hd = it->second;
  hd.x = p.x;
  hd.y = p.y;
  if (hd.pickerRow != -1 || (v.picker && !hd.target)) {
    // the list: dragged, or a row chosen
    if (p.type == "move") {
      if (std::abs(p.y - hd.y0) > 8) hd.scrolling = true;
      if (hd.scrolling) {
        v.pickerScroll = hd.pickerScroll0 - (p.y - hd.y0);
        v.dirty++;
      }
      return true;
    }
    if (p.type == "up" && !hd.scrolling && v.picker) {
      const int sel = v.picker;
      if (hd.pickerRow >= 0) {
        const int row = static_cast<int>((p.y - v.pickerY + v.pickerScroll) / v.pickerRowH);
        if (row == hd.pickerRow && row < static_cast<int>(v.pickerOptions.size()) && p.x >= v.pickerX && p.x < v.pickerX + v.pickerW) {
          v.picker = 0;
          const dom::El s = dom::El::of(sel);
          if (s.value() != v.pickerOptions[static_cast<size_t>(row)].first) {
            s.value(v.pickerOptions[static_cast<size_t>(row)].first);
            dom::native::dispatch(s, "input");
            dom::native::dispatch(s, "change");
          }
        }
      } else if (hd.pickerRow == -2) v.picker = 0;
      v.dirty++;
    }
    if (p.type == "up" || p.type == "cancel") v.held.erase(it);
    return true;
  }
  if (p.type == "move") {
    // a finger that moves in a box that scrolls: it scrolls (unless a control holds the pointer)
    if (!hd.mouse && !hd.scrolling && !hd.cancelled && !hd.range && hd.scroller && std::hypot(p.x - hd.x0, p.y - hd.y0) > 14) {
      bool captured = false;
      for (int cur = hd.target; cur; cur = dom::tree::get(cur) ? dom::tree::get(cur)->parent : 0)
        if (dom::El::of(cur).hasPointerCapture(hd.pointerId)) captured = true;
      if (!captured) {
        hd.scrolling = true;
        dom::Event c = pointerEvent("pointercancel", hd, p.x, p.y);
        dom::native::dispatch(dom::El::of(hd.target), c);
        if (wantsActiveRepaint(hd.target)) v.dirty++;
      }
    }
    if (hd.scrolling) {
      const double lx = hd.hasScrollLast ? hd.scrollLastX : hd.x0;
      const double ly = hd.hasScrollLast ? hd.scrollLastY : hd.y0;
      scrollBy(hd.scroller, -(p.x - lx), -(p.y - ly));
      hd.scrollLastX = p.x;
      hd.scrollLastY = p.y;
      hd.hasScrollLast = true;
      return true;
    }
    if (hd.range) setRange(hd.range, p.x, false);
    dom::Event e = pointerEvent("pointermove", hd, p.x, p.y);
    dom::native::dispatch(dom::El::of(hd.target), e);
    if (!hd.mouse) {
      dom::Event t;
      t.type = "touchmove";
      t.touches.push_back(dom::TouchPoint{hd.pointerId, p.x, p.y});
      t.changedTouches = t.touches;
      dom::native::dispatch(dom::El::of(hd.target), t);
    }
    return true;
  }
  // up or cancel
  const Held done = hd;
  v.held.erase(it);
  const bool activeDirty = wantsActiveRepaint(done.target);
  if (done.scrolling) {
    if (activeDirty) v.dirty++;
    return true;
  }
  if (p.type == "cancel") {
    if (activeDirty) v.dirty++;
    dom::Event e = pointerEvent("pointercancel", done, p.x, p.y);
    dom::native::dispatch(dom::El::of(done.target), e);
    return true;
  }
  if (done.range) setRange(done.range, p.x, true);
  dom::Event e = pointerEvent("pointerup", done, p.x, p.y);
  dom::native::dispatch(dom::El::of(done.target), e);
  if (!done.mouse) {
    dom::Event t;
    t.type = "touchend";
    t.changedTouches.push_back(dom::TouchPoint{done.pointerId, p.x, p.y});
    dom::native::dispatch(dom::El::of(done.target), t);
  } else {
    dom::Event m = pointerEvent("mouseup", done, p.x, p.y);
    dom::native::dispatch(dom::El::of(done.target), m);
  }
  // the click: where it came down and where it went up, if that is still the page's (and the finger did not wander off)
  if (done.cancelled) {
    if (activeDirty) v.dirty++;
    return true;
  }
  // (2.5, lane d: another button of the mouse – no click; the right one asks for the context menu)
  if (done.button != 0) {
    if (activeDirty) v.dirty++;
    if (done.button == 2) {
      dom::Event c = pointerEvent("contextmenu", done, p.x, p.y);
      dom::native::dispatch(dom::El::of(done.target), c);
    }
    return true;
  }
  ensure();
  if (v.hits.empty()) rebuildHits();
  const int upAt = hitElement(p.x, p.y);
  if (activeDirty) v.dirty++;
  const int target = upAt ? commonAncestor(done.target, upAt) : 0;
  if (!target || target == dom::tree::html() || target == dom::tree::body()) return true;
  if (!dom::El::of(target).isConnected()) return true;
  const dom::tree::Node* tn = dom::tree::get(target);
  if (tn && lower(tn->tag) == "select" && propOf(*tn, "disabled") != "1") {
    dom::Event c;
    c.type = "click";
    c.clientX = p.x;
    c.clientY = p.y;
    dom::native::dispatch(dom::El::of(target), c);
    openPicker(target);
    return true;
  }
  click(target, p.x, p.y, done.mouse);
  return true;
}

bool wheel(double x, double y, double dx, double dy) {
  View& v = view();
  ensure();
  if (v.picker) {
    v.pickerScroll += dy;
    v.dirty++;
    return true;
  }
  if (v.hits.empty()) rebuildHits();
  const int target = hitElement(x, y);
  if (!target) return false;
  dom::Event e;
  e.type = "wheel";
  e.clientX = e.offsetX = x;
  e.clientY = e.offsetY = y;
  e.deltaX = dx;
  e.deltaY = dy;
  e.pointerType = "mouse";
  const bool go = dom::native::dispatch(dom::El::of(target), e);
  if (!go) return true;
  if (const int s = scrollerAt(target, dy != 0)) scrollBy(s, dx, dy);
  return true;
}

bool text(const std::string& typed) {
  const int f = dom::tree::focused();
  if (!f || !editable(f)) return false;
  const dom::El e = dom::El::of(f);
  std::string add;
  for (char c : typed)
    if (c != '\r' && (c != '\n' || e.get("tagName") == "TEXTAREA")) add += c;
  if (add.empty()) return true;
  const std::string maxLen = e.getAttribute("maxlength");
  std::string v = e.value() + add;
  if (!maxLen.empty()) {
    const size_t mx = static_cast<size_t>(std::max(0, std::atoi(maxLen.c_str())));
    while (v.size() > mx) v = utf8Pop(v);
  }
  e.value(v);
  dom::native::dispatch(e, "input");
  return true;
}

bool key(const std::string& code, bool down) {
  View& v = view();
  if (v.picker) {
    if (down && (code == "Escape" || code == "BrowserBack" || code == "GoBack")) {
      v.picker = 0;
      v.dirty++;
      return true;
    }
    return code != "BrowserBack" && code != "GoBack" ? true : false;
  }
  const int f = dom::tree::focused();
  if (!f || !editable(f)) return false;
  const dom::El e = dom::El::of(f);
  if (code == "Escape" || code == "BrowserBack" || code == "GoBack") {
    if (down) e.blur();
    return code == "Escape";
  }
  if (!down) return false;
  if (code == "Backspace") {
    const std::string val = e.value();
    if (!val.empty()) {
      e.value(utf8Pop(val));
      dom::native::dispatch(e, "input");
    }
    return true;
  }
  if (code == "Enter" || code == "NumpadEnter") {
    if (e.get("tagName") == "TEXTAREA") {
      text("\n");
      return true;
    }
    dom::native::dispatch(e, "change");
    // (the keydown itself goes to the field too: forms and searches listen for it)
    return false;
  }
  return false;
}

bool wantsText() {
  const int f = dom::tree::focused();
  return f && editable(f);
}

}  // namespace fs::pageview
