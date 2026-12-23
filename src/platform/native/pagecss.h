// SPDX-License-Identifier: AGPL-3.0-only
/**
 * The page view's style sheets (platform/native/pageview.h): the site's CSS – the files of web/css, as the
 * browser reads them – parsed, matched against the page and cascaded into one computed style an
 * element.  What a browser does, as far as the game's sheets need it:
 *
 *  - selectors: type, #id, .class, [attr], [attr=v] (also ^= $= *= ~= |=), the combinators ' ' > + ~,
 *    :not() :is() :where() :has() (with > + ~), :first-child :last-child :only-child :nth-child()
 *    :nth-of-type() :empty :root :disabled :enabled :checked :focus :focus-within :active and
 *    ::before ::after ::placeholder; :hover and :focus-visible never hold (a finger does not hover;
 *    the window shows no focus ring), nor does anything unknown;
 *  - @media (min-/max-width, -height, -aspect-ratio, orientation, hover, pointer, prefers-*) with
 *    `and`, `,` and `not`; @supports is taken as true; @keyframes, @font-face are skipped;
 *  - the cascade (!important, specificity, order, the element's own style), inheritance, var() with
 *    its fallback, the shorthands the sheets use (margin, padding, inset, border*, border-radius,
 *    background, font, flex, flex-flow, gap, overflow, place-*, grid-column/-row, the logical
 *    -inline/-block ones);
 *  - lengths: px em rem % vw vh vmin vmax (dvh, svh, lvh as vh) ch ex pt, calc() min() max() clamp(),
 *    env(safe-area-inset-*) (the window's safe area).
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace fs::pageview {

struct RNode;

/** a colour, not premultiplied (0…255, alpha 0…1) */
struct Color {
  double r = 0, g = 0, b = 0, a = 0;
  bool visible() const { return a > 0.002; }
  /** as the canvas takes it: rgba(…) */
  std::string css(double alphaScale = 1) const;
};
/** a CSS colour ('' or unknown: false) – currentColor is `current` */
bool parseColor(std::string_view s, Color& out, const Color& current = Color{});

/**
 * A length as it is written – resolved against what a percentage is of when the box is laid out.
 * em, rem, vw … are already pixels here (the element's font size and the window are known when it is
 * computed); `pct` is the percentage part (calc(100% - 20px): pct 100, px -20).
 */
struct Len {
  enum Kind : uint8_t { Auto, Lin, Min, Max, Clamp, None, Content };
  Kind k = Auto;
  double px = 0, pct = 0;
  std::shared_ptr<std::vector<Len>> args;
  static Len pxOf(double v) { return Len{Lin, v, 0, nullptr}; }
  bool isAuto() const { return k == Auto || k == Content; }
  bool isNone() const { return k == None; }
  bool definite() const { return k != Auto && k != None && k != Content; }
  /** has a percentage part (needs a base) */
  bool relative() const;
  /** px, with `base` for percentages (NaN when the base is not known: then a percentage gives NaN) */
  double of(double base) const;
};

struct Shadow {
  double x = 0, y = 0, blur = 0, spread = 0;
  Color color;
  bool inset = false;
};

struct GradientStop {
  Color color;
  double at = -1;   // 0…1, −1: spread evenly
};
struct Gradient {
  bool radial = false;
  /** degrees (CSS: 180 = to bottom) */
  double angle = 180;
  std::vector<GradientStop> stops;
};

/** grid tracks: a size each (fr: `fr` > 0) */
struct Track {
  Len min, max;
  double fr = 0;
};
struct TrackList {
  std::vector<Track> tracks;
  /** repeat(auto-fill|auto-fit, …): these tracks repeated as often as they fit (`repeatAt`: where they go) */
  std::vector<Track> autoRepeat;
  int repeatAt = -1;
};

enum class Display : uint8_t { None, Block, Inline, InlineBlock, Flex, InlineFlex, Grid, InlineGrid, Contents, ListItem, Table, TableRow, TableCell };
enum class Position : uint8_t { Static, Relative, Absolute, Fixed, Sticky };
enum class Overflow : uint8_t { Visible, Hidden, Auto, Scroll, Clip };
enum class Align : uint8_t { Auto, Normal, Start, End, Center, Stretch, Baseline, SpaceBetween, SpaceAround, SpaceEvenly };
enum class WhiteSpace : uint8_t { Normal, NoWrap, Pre, PreWrap, PreLine };
enum class ObjectFit : uint8_t { Fill, Contain, Cover, None, ScaleDown };

/** what an element shows (computed: lengths in pixels where they can be) */
struct Style {
  Display display = Display::Inline;
  Position position = Position::Static;
  Len top, right, bottom, left;
  Len width, height, minWidth, minHeight, maxWidth{Len::None, 0, 0, nullptr}, maxHeight{Len::None, 0, 0, nullptr};
  double aspectRatio = 0;
  bool borderBox = false;
  Len margin[4];        // top right bottom left
  Len padding[4];
  double border[4] = {0, 0, 0, 0};
  Color borderColor[4];
  double radius[4] = {0, 0, 0, 0};   // top-left top-right bottom-right bottom-left (px; a percentage of the box: negative)
  Color background;
  std::shared_ptr<Gradient> gradient;
  std::string backgroundImage;   // url(…)
  ObjectFit objectFit = ObjectFit::Fill;
  Color color{0, 0, 0, 1};
  double opacity = 1;
  bool visible = true;
  bool pointerEvents = true;
  double fontSize = 16;
  int fontWeight = 400;
  bool italic = false;
  bool monospace = false;
  double lineHeight = -1.2;   // px; negative: a factor of the font size
  double letterSpacing = 0;
  char textAlign = 's';   // s start, e end, l, r, c, j
  WhiteSpace whiteSpace = WhiteSpace::Normal;
  bool ellipsis = false;
  bool breakAnywhere = false;
  int lineClamp = 0;
  char textTransform = 0;   // u, l, c
  bool underline = false;
  bool rtl = false;
  char verticalAlign = 'b';   // b baseline, m middle, t top, o bottom
  std::vector<Shadow> boxShadow, textShadow;
  Overflow overflowX = Overflow::Visible, overflowY = Overflow::Visible;
  int zIndex = 0;
  bool zAuto = true;
  // transform (2D: translate, scale, rotate – a matrix of what was written, translate in px or % of the box)
  bool transformed = false;
  double tf[6] = {1, 0, 0, 1, 0, 0};
  double tfPctX = 0, tfPctY = 0;
  // flex
  bool flexColumn = false, flexReverse = false, flexWrap = false;
  double flexGrow = 0, flexShrink = 1;
  Len flexBasis;
  int order = 0;
  Align justifyContent = Align::Normal, alignItems = Align::Normal, alignSelf = Align::Auto, alignContent = Align::Normal, justifyItems = Align::Normal,
        justifySelf = Align::Auto;
  Len rowGap, columnGap;
  // grid
  TrackList gridColumns, gridRows;
  int colStart = 0, colEnd = 0, colSpan = 1;   // 1-based lines (0: auto; −1: the last line)
  int rowStart = 0, rowSpan = 1;
  /** grid-template-areas (rows of names) and the area an item names (grid-area: name) */
  std::vector<std::vector<std::string>> areas;
  std::string area;
  // generated content (::before / ::after): the text (empty with `hasContent`: an empty box)
  bool hasContent = false;
  std::string content;
  bool listStyle = false;
  bool floatRight = false;
  Color accent{0, 0, 0, 0};
  std::string cursor;

  double lineHeightPx() const { return lineHeight < 0 ? -lineHeight * fontSize : lineHeight; }
  bool scrolls() const { return overflowX != Overflow::Visible || overflowY != Overflow::Visible; }
  bool positioned() const { return position != Position::Static; }
  bool outOfFlow() const { return position == Position::Absolute || position == Position::Fixed; }
  bool blockLevel() const { return display == Display::Block || display == Display::Flex || display == Display::Grid || display == Display::ListItem || display == Display::Table || display == Display::TableRow; }
  /** the canvas font: "italic 700 16px sans-serif" */
  std::string font() const;
};

/** what the media queries ask */
struct Viewport {
  double width = 1280, height = 720;
  bool coarse = false;
  /** env(safe-area-inset-top|right|bottom|left) */
  double safe[4] = {0, 0, 0, 0};
};

/** the site's style sheets, parsed once */
class Sheets {
 public:
  /** add a sheet (its text) – in the order the page links them; `ua`: the browser's own (below all others) */
  void add(const std::string& css, bool ua = false);
  bool empty() const { return rules_.empty(); }
  /** the media queries are asked anew for this window */
  void viewport(const Viewport& v);
  const Viewport& viewport() const { return vp_; }

  /**
   * the computed style of an element (`parent`: its parent's; null for the root), and of its ::before,
   * ::after and ::placeholder (`pseudo`: "before", "after", "placeholder")
   */
  void compute(const RNode& n, const Style* parent, const std::unordered_map<std::string, std::string>* parentVars, Style& out,
               std::unordered_map<std::string, std::string>& vars, const char* pseudo = nullptr) const;
  /** whether any rule styles that pseudo-element of this element */
  bool hasPseudo(const RNode& n, const char* pseudo) const;

  struct Decl {
    std::string name, value;
    bool important = false;
  };
  struct Compound;
  struct Complex;
  struct Rule;

 private:
  std::vector<std::shared_ptr<Rule>> rules_;
  std::unordered_map<std::string, std::vector<int>> byId_, byClass_, byTag_;
  std::vector<int> universal_;
  std::vector<std::string> media_;      // the conditions, by number
  std::vector<uint8_t> mediaOn_;
  Viewport vp_;
  void parse(std::string_view css, int media);
  void candidates(const RNode& n, std::vector<int>& out) const;
};

/** how a value written for `name` is split into longhands (shorthands), after var() is replaced */
void expand(const std::string& name, const std::string& value, std::vector<std::pair<std::string, std::string>>& out);

/** selectors on their own (for the tests): does `selector` match the element */
bool matches(const RNode& n, const std::string& selector);

}  // namespace fs::pageview
