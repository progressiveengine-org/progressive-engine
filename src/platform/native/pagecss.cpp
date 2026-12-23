// SPDX-License-Identifier: AGPL-3.0-only
/** The page view's style sheets: parsing, selectors, the cascade (pagecss.h). */
#include "platform/native/pagecss.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <set>

#include "platform/native/pagetree.h"

namespace fs::pageview {

States states;

namespace {

// ------------------------------------------------------------------------------------------ text

bool space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f'; }

std::string_view trim(std::string_view s) {
  while (!s.empty() && space(s.front())) s.remove_prefix(1);
  while (!s.empty() && space(s.back())) s.remove_suffix(1);
  return s;
}

std::string lower(std::string_view s) {
  std::string out(s);
  for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return out;
}

bool startsWith(std::string_view s, std::string_view p) { return s.size() >= p.size() && s.compare(0, p.size(), p) == 0; }

/** split at `sep` outside parentheses and quotes (`sep` ' ': at any run of white space) */
std::vector<std::string> split(std::string_view s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  int depth = 0;
  char quote = 0;
  for (size_t i = 0; i < s.size(); i++) {
    const char c = s[i];
    if (quote) {
      cur += c;
      if (c == '\\' && i + 1 < s.size()) cur += s[++i];
      else if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') {
      quote = c;
      cur += c;
      continue;
    }
    if (c == '(') depth++;
    if (c == ')') depth = std::max(0, depth - 1);
    const bool at = depth == 0 && (sep == ' ' ? space(c) : c == sep);
    if (at) {
      const std::string_view t = trim(cur);
      if (!t.empty() || sep != ' ') out.emplace_back(t);
      cur.clear();
    } else cur += c;
  }
  const std::string_view t = trim(cur);
  if (!t.empty() || (sep != ' ' && !out.empty())) out.emplace_back(t);
  return out;
}

bool number(std::string_view s, double& v, std::string& unit) {
  s = trim(s);
  if (s.empty()) return false;
  std::string buf(s);
  char* end = nullptr;
  v = std::strtod(buf.c_str(), &end);
  if (end == buf.c_str()) return false;
  unit = lower(end);
  return true;
}

/** the arguments of `name(…)` when s is that function */
bool func(std::string_view s, std::string_view name, std::string_view& args) {
  s = trim(s);
  if (s.size() < name.size() + 2 || s.back() != ')') return false;
  if (lower(s.substr(0, name.size())) != name || s[name.size()] != '(') return false;
  args = s.substr(name.size() + 1, s.size() - name.size() - 2);
  return true;
}

// ---------------------------------------------------------------------------------------- colours

struct Named {
  const char* name;
  uint32_t rgb;
};
const Named NAMED[] = {
    {"black", 0x000000},  {"white", 0xffffff},     {"red", 0xff0000},      {"green", 0x008000},  {"blue", 0x0000ff},      {"yellow", 0xffff00},
    {"orange", 0xffa500}, {"gray", 0x808080},      {"grey", 0x808080},     {"silver", 0xc0c0c0}, {"lime", 0x00ff00},      {"navy", 0x000080},
    {"teal", 0x008080},   {"purple", 0x800080},    {"maroon", 0x800000},   {"olive", 0x808000},  {"aqua", 0x00ffff},      {"fuchsia", 0xff00ff},
    {"gold", 0xffd700},   {"darkgray", 0xa9a9a9},  {"lightgray", 0xd3d3d3}, {"dimgray", 0x696969}, {"crimson", 0xdc143c},    {"tomato", 0xff6347},
    {"pink", 0xffc0cb},   {"skyblue", 0x87ceeb},   {"steelblue", 0x4682b4}, {"brown", 0xa52a2a},  {"limegreen", 0x32cd32}, {"darkred", 0x8b0000},
    {"whitesmoke", 0xf5f5f5}, {"gainsboro", 0xdcdcdc}, {"orangered", 0xff4500}, {"dodgerblue", 0x1e90ff}, {"seagreen", 0x2e8b57}, {"royalblue", 0x4169e1},
    {"canvastext", 0xffffff}, {"canvas", 0x121212}, {"buttontext", 0xffffff}, {"buttonface", 0x6b6b6b}, {"field", 0x3b3b3b}, {"fieldtext", 0xffffff},
    {"linktext", 0x9e9eff}, {"graytext", 0x8e8e8e}, {"highlight", 0x3390ff}, {"highlighttext", 0xffffff},
};

double channel(std::string_view s, double scale) {
  double v = 0;
  std::string unit;
  if (!number(s, v, unit)) return 0;
  if (unit == "%") return v / 100 * scale;
  return v;
}

double hue2rgb(double p, double q, double t) {
  if (t < 0) t += 1;
  if (t > 1) t -= 1;
  if (t < 1.0 / 6) return p + (q - p) * 6 * t;
  if (t < 0.5) return q;
  if (t < 2.0 / 3) return p + (q - p) * (2.0 / 3 - t) * 6;
  return p;
}

}  // namespace

std::string Color::css(double alphaScale) const {
  char buf[80];
  std::snprintf(buf, sizeof buf, "rgba(%d, %d, %d, %.4f)", static_cast<int>(std::lround(r)), static_cast<int>(std::lround(g)), static_cast<int>(std::lround(b)),
                std::clamp(a * alphaScale, 0.0, 1.0));
  return buf;
}

bool parseColor(std::string_view s0, Color& out, const Color& current) {
  const std::string s = lower(trim(s0));
  if (s.empty()) return false;
  if (s == "transparent") {
    out = Color{0, 0, 0, 0};
    return true;
  }
  if (s == "currentcolor") {
    out = current;
    return true;
  }
  if (s[0] == '#') {
    const std::string h = s.substr(1);
    for (char c : h)
      if (!std::isxdigit(static_cast<unsigned char>(c))) return false;
    auto hx = [&](size_t i, size_t n) { return static_cast<double>(std::strtol(h.substr(i, n).c_str(), nullptr, 16)); };
    if (h.size() == 3 || h.size() == 4) {
      out = Color{hx(0, 1) * 17, hx(1, 1) * 17, hx(2, 1) * 17, h.size() == 4 ? hx(3, 1) * 17 / 255 : 1};
      return true;
    }
    if (h.size() == 6 || h.size() == 8) {
      out = Color{hx(0, 2), hx(2, 2), hx(4, 2), h.size() == 8 ? hx(6, 2) / 255 : 1};
      return true;
    }
    return false;
  }
  std::string_view args;
  const bool rgb = func(s, "rgb", args) || func(s, "rgba", args);
  const bool hsl = !rgb && (func(s, "hsl", args) || func(s, "hsla", args));
  if (rgb || hsl) {
    std::string a(args);
    for (char& c : a)
      if (c == ',' || c == '/') c = ' ';
    const std::vector<std::string> p = split(a, ' ');
    if (p.size() < 3) return false;
    double alpha = p.size() > 3 ? channel(p[3], 1) : 1;
    if (rgb) out = Color{channel(p[0], 255), channel(p[1], 255), channel(p[2], 255), alpha};
    else {
      double hue = 0;
      std::string unit;
      number(p[0], hue, unit);
      if (unit == "turn") hue *= 360;
      hue = std::fmod(std::fmod(hue, 360) + 360, 360) / 360;
      const double sat = channel(p[1], 1), lig = channel(p[2], 1);
      const double q = lig < 0.5 ? lig * (1 + sat) : lig + sat - lig * sat, pp = 2 * lig - q;
      out = Color{hue2rgb(pp, q, hue + 1.0 / 3) * 255, hue2rgb(pp, q, hue) * 255, hue2rgb(pp, q, hue - 1.0 / 3) * 255, alpha};
    }
    return true;
  }
  if (func(s, "color-mix", args)) {
    // color-mix(in srgb, A p%, B)
    const std::vector<std::string> p = split(args, ',');
    if (p.size() < 3) return false;
    auto part = [&](const std::string& x, Color& c, double& pct) {
      const std::vector<std::string> w = split(x, ' ');
      pct = -1;
      if (w.empty() || !parseColor(w[0], c, current)) return false;
      if (w.size() > 1) pct = channel(w[1], 1);
      return true;
    };
    Color a, b;
    double pa, pb;
    if (!part(p[1], a, pa) || !part(p[2], b, pb)) return false;
    if (pa < 0) pa = pb < 0 ? 0.5 : 1 - pb;
    out = Color{a.r * pa + b.r * (1 - pa), a.g * pa + b.g * (1 - pa), a.b * pa + b.b * (1 - pa), a.a * pa + b.a * (1 - pa)};
    return true;
  }
  for (const Named& n : NAMED)
    if (s == n.name) {
      out = Color{static_cast<double>((n.rgb >> 16) & 255), static_cast<double>((n.rgb >> 8) & 255), static_cast<double>(n.rgb & 255), 1};
      return true;
    }
  return false;
}

// ---------------------------------------------------------------------------------------- lengths

bool Len::relative() const {
  if (k == Lin) return pct != 0;
  if (args)
    for (const Len& a : *args)
      if (a.relative()) return true;
  return false;
}

double Len::of(double base) const {
  switch (k) {
    case Lin:
      if (pct == 0) return px;
      return std::isnan(base) ? NAN : px + pct * base / 100;
    case Min:
    case Max: {
      double out = k == Min ? INFINITY : -INFINITY;
      for (const Len& a : *args) {
        const double v = a.of(base);
        if (std::isnan(v)) return NAN;
        out = k == Min ? std::min(out, v) : std::max(out, v);
      }
      return out;
    }
    case Clamp: {
      if (!args || args->size() != 3) return NAN;
      const double lo = (*args)[0].of(base), v = (*args)[1].of(base), hi = (*args)[2].of(base);
      if (std::isnan(lo) || std::isnan(v) || std::isnan(hi)) return NAN;
      return std::max(lo, std::min(v, hi));
    }
    default: return NAN;
  }
}

namespace {

/** what em, rem, vw … are in pixels where a length is computed */
struct Units {
  double em = 16, rem = 16, vw = 12.8, vh = 7.2;
  const Viewport* vp = nullptr;
};

Len lin(double px, double pct) { return Len{Len::Lin, px, pct, nullptr}; }

bool unitPx(double v, const std::string& unit, const Units& u, double& out) {
  if (unit.empty() || unit == "px") out = v;
  else if (unit == "em") out = v * u.em;
  else if (unit == "rem") out = v * u.rem;
  else if (unit == "vw" || unit == "dvw" || unit == "svw" || unit == "lvw") out = v * u.vw;
  else if (unit == "vh" || unit == "dvh" || unit == "svh" || unit == "lvh") out = v * u.vh;
  else if (unit == "vmin") out = v * std::min(u.vw, u.vh);
  else if (unit == "vmax") out = v * std::max(u.vw, u.vh);
  else if (unit == "ch" || unit == "ex") out = v * u.em * 0.55;
  else if (unit == "pt") out = v * 4 / 3;
  else if (unit == "pc") out = v * 16;
  else if (unit == "in") out = v * 96;
  else if (unit == "cm") out = v * 96 / 2.54;
  else if (unit == "mm") out = v * 96 / 25.4;
  else if (unit == "lh") out = v * u.em * 1.2;
  else return false;
  return true;
}

Len parseLen(std::string_view s, const Units& u);

/** calc(): + − * / over lengths, numbers and percentages – linear (px + pct) */
struct CalcParser {
  std::string_view s;
  size_t i = 0;
  const Units& u;
  bool ok = true;
  void ws() {
    while (i < s.size() && space(s[i])) i++;
  }
  // a value: {px, pct, isNumber}
  struct V {
    double px = 0, pct = 0;
    bool num = false;
  };
  V primary() {
    ws();
    if (i < s.size() && s[i] == '(') {
      i++;
      V v = sum();
      ws();
      if (i < s.size() && s[i] == ')') i++;
      return v;
    }
    // a function (min, max, var leftovers, env …) or a number with its unit
    size_t start = i;
    if (i < s.size() && (std::isalpha(static_cast<unsigned char>(s[i])) || s[i] == '-') && !(s[i] == '-' && i + 1 < s.size() && (std::isdigit(static_cast<unsigned char>(s[i + 1])) || s[i + 1] == '.'))) {
      while (i < s.size() && s[i] != '(') i++;
      int depth = 0;
      for (; i < s.size(); i++) {
        if (s[i] == '(') depth++;
        else if (s[i] == ')' && --depth == 0) {
          i++;
          break;
        }
      }
      const Len l = parseLen(s.substr(start, i - start), u);
      V v;
      if (l.k == Len::Lin) v.px = l.px, v.pct = l.pct;
      else {
        // (min()/max() of percentages inside calc(): taken at a base of 0 – rare in the game's sheets)
        const double px = l.of(0);
        if (std::isnan(px)) ok = false;
        else v.px = px;
      }
      return v;
    }
    if (i < s.size() && (s[i] == '+' || s[i] == '-')) i++;
    while (i < s.size() && (std::isdigit(static_cast<unsigned char>(s[i])) || s[i] == '.' || s[i] == 'e' || s[i] == 'E')) {
      if ((s[i] == 'e' || s[i] == 'E') && !(i + 1 < s.size() && (std::isdigit(static_cast<unsigned char>(s[i + 1])) || s[i + 1] == '-'))) break;
      i++;
    }
    const std::string numText(s.substr(start, i - start));
    size_t ustart = i;
    while (i < s.size() && (std::isalpha(static_cast<unsigned char>(s[i])) || s[i] == '%')) i++;
    const std::string unit = lower(s.substr(ustart, i - ustart));
    V v;
    if (numText.empty()) {
      ok = false;
      return v;
    }
    const double n = std::strtod(numText.c_str(), nullptr);
    if (unit.empty()) {
      v.px = n;
      v.num = true;
    } else if (unit == "%") v.pct = n;
    else if (!unitPx(n, unit, u, v.px)) ok = false;
    return v;
  }
  V product() {
    V a = primary();
    for (;;) {
      ws();
      if (i >= s.size() || (s[i] != '*' && s[i] != '/')) return a;
      const char op = s[i++];
      V b = primary();
      if (op == '*') {
        if (b.num) a.px *= b.px, a.pct *= b.px;
        else if (a.num) {
          const double f = a.px;
          a = b;
          a.px *= f;
          a.pct *= f;
          a.num = false;
        }
      } else if (b.px != 0) {
        a.px /= b.px;
        a.pct /= b.px;
      }
    }
  }
  V sum() {
    V a = product();
    for (;;) {
      ws();
      if (i >= s.size() || (s[i] != '+' && s[i] != '-')) return a;
      const char op = s[i++];
      V b = product();
      const double f = op == '+' ? 1 : -1;
      a.px += f * b.px;
      a.pct += f * b.pct;
      a.num = a.num && b.num;
    }
  }
};

Len parseLen(std::string_view s0, const Units& u) {
  const std::string_view s = trim(s0);
  if (s.empty()) return Len{};
  const std::string l = lower(s);
  if (l == "auto") return Len{};
  if (l == "none") return Len{Len::None};
  if (l == "fit-content" || l == "max-content" || l == "min-content" || l == "-webkit-fill-available" || l == "stretch") return Len{Len::Content};
  std::string_view args;
  if (func(s, "calc", args)) {
    CalcParser p{args, 0, u};
    const CalcParser::V v = p.sum();
    if (!p.ok) return Len{};
    return lin(v.px, v.pct);
  }
  for (const char* f : {"min", "max", "clamp"}) {
    if (!func(s, f, args)) continue;
    Len out{std::strcmp(f, "min") == 0 ? Len::Min : std::strcmp(f, "max") == 0 ? Len::Max : Len::Clamp};
    out.args = std::make_shared<std::vector<Len>>();
    for (const std::string& a : split(args, ',')) {
      // (each argument may be a sum without calc())
      CalcParser p{a, 0, u};
      const CalcParser::V v = p.sum();
      if (!p.ok) return Len{};
      out.args->push_back(lin(v.px, v.pct));
    }
    // (all of them in pixels: worked out now)
    if (!out.relative()) return Len::pxOf(out.of(0));
    return out;
  }
  if (func(s, "env", args)) {
    const std::vector<std::string> p = split(args, ',');
    const std::string name = p.empty() ? "" : lower(p[0]);
    const char* names[] = {"safe-area-inset-top", "safe-area-inset-right", "safe-area-inset-bottom", "safe-area-inset-left"};
    for (int k = 0; k < 4; k++)
      if (name == names[k]) return Len::pxOf(u.vp ? u.vp->safe[k] : 0);
    return p.size() > 1 ? parseLen(p[1], u) : Len::pxOf(0);
  }
  double v;
  std::string unit;
  if (!number(s, v, unit)) return Len{};
  if (unit == "%") return lin(0, v);
  double px;
  if (!unitPx(v, unit, u, px)) return Len{};
  return Len::pxOf(px);
}

double lenPx(std::string_view s, const Units& u, double fallback = 0) {
  const Len l = parseLen(s, u);
  const double v = l.of(0);
  return std::isnan(v) ? fallback : v;
}

// ---------------------------------------------------------------------------------------- selectors

struct AttrSel {
  std::string name, value;
  char op = 0;   // 0 present, '=' '^' '$' '*' '~' '|'
  bool icase = false;
};

}  // namespace

struct Sheets::Compound {
  std::string tag;   // "" any
  std::string id;
  std::vector<std::string> classes;
  std::vector<AttrSel> attrs;
  struct Pseudo {
    std::string name;
    std::vector<std::shared_ptr<Complex>> args;
    int a = 0, b = 0;
  };
  std::vector<Pseudo> pseudos;
  /** how it hangs on the compound before it: ' ' > + ~ */
  char comb = ' ';
  bool never = false;
};

struct Sheets::Complex {
  std::vector<Compound> parts;
  std::string pseudoElement;
  int specificity = 0;
  /** a relative selector (:has(> x)): the combinator before the first part */
  char lead = ' ';
};

struct Sheets::Rule {
  std::shared_ptr<Complex> sel;
  std::shared_ptr<std::vector<Decl>> decls;
  std::vector<int> media;
  int order = 0;
  bool ua = false;
};

namespace {

using Complex = Sheets::Complex;
using Compound = Sheets::Compound;

std::shared_ptr<Complex> parseComplex(std::string_view s, bool relative);

std::vector<std::shared_ptr<Complex>> parseList(std::string_view s, bool relative) {
  std::vector<std::shared_ptr<Complex>> out;
  for (const std::string& part : split(s, ','))
    if (auto c = parseComplex(part, relative)) out.push_back(c);
  return out;
}

bool identChar(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' || static_cast<unsigned char>(c) >= 0x80 || c == '\\'; }

/** parse "an+b" (odd, even, 3, 2n+1, -n+3) */
void nth(std::string_view s0, int& a, int& b) {
  std::string s = lower(trim(s0));
  s.erase(std::remove_if(s.begin(), s.end(), [](char c) { return space(c); }), s.end());
  if (s == "odd") {
    a = 2, b = 1;
    return;
  }
  if (s == "even") {
    a = 2, b = 0;
    return;
  }
  const size_t n = s.find('n');
  if (n == std::string::npos) {
    a = 0;
    b = std::atoi(s.c_str());
    return;
  }
  const std::string as = s.substr(0, n);
  a = as.empty() || as == "+" ? 1 : as == "-" ? -1 : std::atoi(as.c_str());
  b = n + 1 < s.size() ? std::atoi(s.c_str() + n + 1) : 0;
}

std::shared_ptr<Complex> parseComplex(std::string_view s0, bool relative) {
  const std::string_view s = trim(s0);
  if (s.empty()) return nullptr;
  auto c = std::make_shared<Complex>();
  Compound cur;
  bool any = false;
  char pending = ' ';
  size_t i = 0;
  int ids = 0, cls = 0, tags = 0;
  auto flush = [&] {
    if (!any) return;
    cur.comb = pending;
    c->parts.push_back(std::move(cur));
    cur = Compound();
    any = false;
    pending = ' ';
  };
  auto word = [&] {
    std::string w;
    while (i < s.size() && identChar(s[i])) {
      if (s[i] == '\\' && i + 1 < s.size()) i++;
      w += s[i++];
    }
    return w;
  };
  auto parenArg = [&]() -> std::string_view {
    // s[i] == '(' : up to the matching ')'
    int depth = 0;
    const size_t start = i + 1;
    for (; i < s.size(); i++) {
      if (s[i] == '(') depth++;
      else if (s[i] == ')' && --depth == 0) {
        i++;
        return s.substr(start, i - 1 - start);
      }
    }
    return s.substr(start);
  };
  bool first = true;
  while (i < s.size()) {
    const char ch = s[i];
    if (space(ch) || ch == '>' || ch == '+' || ch == '~') {
      // combinators (white space alone: descendant)
      char comb = ' ';
      while (i < s.size() && (space(s[i]) || s[i] == '>' || s[i] == '+' || s[i] == '~')) {
        if (!space(s[i])) comb = s[i];
        i++;
      }
      if (first && !any && relative) {
        c->lead = comb;
        continue;
      }
      flush();
      pending = comb;
      continue;
    }
    first = false;
    if (ch == '*') {
      i++;
      any = true;
    } else if (ch == '#') {
      i++;
      cur.id = word();
      ids++;
      any = true;
    } else if (ch == '.') {
      i++;
      cur.classes.push_back(word());
      cls++;
      any = true;
    } else if (ch == '[') {
      i++;
      AttrSel a;
      while (i < s.size() && space(s[i])) i++;
      a.name = lower(word());
      while (i < s.size() && space(s[i])) i++;
      if (i < s.size() && s[i] != ']') {
        if (s[i] != '=') a.op = s[i++];
        else a.op = '=';
        if (i < s.size() && s[i] == '=') i++;
        while (i < s.size() && space(s[i])) i++;
        if (i < s.size() && (s[i] == '"' || s[i] == '\'')) {
          const char q = s[i++];
          while (i < s.size() && s[i] != q) a.value += s[i++];
          i++;
        } else
          while (i < s.size() && s[i] != ']' && !space(s[i])) a.value += s[i++];
        while (i < s.size() && space(s[i])) i++;
        if (i < s.size() && (s[i] == 'i' || s[i] == 'I')) {
          a.icase = true;
          i++;
        }
      }
      while (i < s.size() && s[i] != ']') i++;
      i++;
      cur.attrs.push_back(a);
      cls++;
      any = true;
    } else if (ch == ':') {
      i++;
      bool element = false;
      if (i < s.size() && s[i] == ':') {
        element = true;
        i++;
      }
      const std::string name = lower(word());
      if (!element && (name == "before" || name == "after" || name == "first-line" || name == "first-letter")) element = true;
      if (element) {
        c->pseudoElement = name;
        if (i < s.size() && s[i] == '(') parenArg();
        tags++;
        any = true;
        continue;
      }
      Compound::Pseudo p;
      p.name = name;
      if (i < s.size() && s[i] == '(') {
        const std::string_view arg = parenArg();
        if (name == "not" || name == "is" || name == "where" || name == "matches" || name == "-webkit-any") p.args = parseList(arg, false);
        else if (name == "has") p.args = parseList(arg, true);
        else if (name == "nth-child" || name == "nth-last-child" || name == "nth-of-type" || name == "nth-last-of-type") {
          // (":nth-child(2 of .x)" is not known: the "of" part is dropped)
          std::string a(arg);
          const size_t of = a.find(" of ");
          nth(of == std::string::npos ? a : a.substr(0, of), p.a, p.b);
        }
      }
      if (name == "where") {
      } else if (name == "not" || name == "is" || name == "has" || name == "matches") {
        int best = 0;
        for (const auto& a : p.args) best = std::max(best, a->specificity);
        ids += best / 10000;
        cls += (best / 100) % 100;
        tags += best % 100;
      } else cls++;
      cur.pseudos.push_back(std::move(p));
      any = true;
    } else if (identChar(ch)) {
      cur.tag = lower(word());
      tags++;
      any = true;
    } else {
      // (something this does not know: the selector matches nothing)
      cur.never = true;
      any = true;
      i++;
    }
  }
  flush();
  if (c->parts.empty()) {
    if (c->pseudoElement.empty()) return nullptr;
    c->parts.push_back(Compound());
  }
  c->specificity = ids * 10000 + std::min(cls, 99) * 100 + std::min(tags, 99);
  return c;
}

// -- matching (on the page view's elements) --

const RNode* prevElement(const RNode& n) {
  if (!n.parent) return nullptr;
  const RNode* prev = nullptr;
  for (const auto& k : n.parent->kids) {
    if (k.get() == &n) return prev;
    if (!k->isText()) prev = k.get();
  }
  return nullptr;
}

bool matchComplex(const Complex& c, const RNode& n, const std::function<bool(const RNode&)>* anchor = nullptr);

bool attrMatch(const RNode& n, const AttrSel& a) {
  std::string have;
  if (a.name == "class") {
    if (n.classes.empty()) return false;
    for (size_t i = 0; i < n.classes.size(); i++) have += (i ? " " : "") + n.classes[i];
  } else if (a.name == "id") {
    if (n.id.empty()) return false;
    have = n.id;
  } else {
    auto it = n.attrs.find(a.name);
    if (it == n.attrs.end()) return false;
    have = it->second;
  }
  if (!a.op) return true;
  std::string want = a.value;
  if (a.icase) {
    have = lower(have);
    want = lower(want);
  }
  switch (a.op) {
    case '=': return have == want;
    case '^': return !want.empty() && startsWith(have, want);
    case '$': return !want.empty() && have.size() >= want.size() && have.compare(have.size() - want.size(), want.size(), want) == 0;
    case '*': return !want.empty() && have.find(want) != std::string::npos;
    case '~':
      for (const std::string& w : split(have, ' '))
        if (w == want) return true;
      return false;
    case '|': return have == want || startsWith(have, want + "-");
  }
  return false;
}

bool disabledEl(const RNode& n) {
  if (n.has("disabled") && (n.tag == "button" || n.tag == "input" || n.tag == "select" || n.tag == "textarea" || n.tag == "fieldset" || n.tag == "option")) return true;
  // (inside a disabled fieldset)
  for (const RNode* p = n.parent; p; p = p->parent)
    if (p->tag == "fieldset" && p->has("disabled")) return n.tag == "button" || n.tag == "input" || n.tag == "select" || n.tag == "textarea";
  return false;
}

bool pseudoMatch(const RNode& n, const Compound::Pseudo& p) {
  const std::string& name = p.name;
  if (name == "not") {
    for (const auto& a : p.args)
      if (matchComplex(*a, n)) return false;
    return true;
  }
  if (name == "is" || name == "where" || name == "matches" || name == "-webkit-any") {
    for (const auto& a : p.args)
      if (matchComplex(*a, n)) return true;
    return false;
  }
  if (name == "has") {
    for (const auto& a : p.args) {
      bool found = false;
      const char lead = a->lead;
      if (lead == '+' || lead == '~') {
        bool after = false;
        if (n.parent)
          for (const auto& k : n.parent->kids) {
            if (k.get() == &n) {
              after = true;
              continue;
            }
            if (!after || k->isText()) continue;
            const RNode* sib = k.get();
            const std::function<bool(const RNode&)> anchor = [sib](const RNode& x) { return &x == sib; };
            std::function<bool(const RNode&)> walk = [&](const RNode& x) -> bool {
              if (matchComplex(*a, x, &anchor)) return true;
              for (const auto& kk : x.kids)
                if (!kk->isText() && walk(*kk)) return true;
              return false;
            };
            if (walk(*sib)) found = true;
            if (found || lead == '+') break;
          }
      } else {
        const RNode* scope = &n;
        const std::function<bool(const RNode&)> anchor = [scope, lead](const RNode& x) {
          if (lead == '>') return x.parent == scope;
          for (const RNode* p = x.parent; p; p = p->parent)
            if (p == scope) return true;
          return false;
        };
        std::function<bool(const RNode&)> walk = [&](const RNode& x) -> bool {
          for (const auto& k : x.kids) {
            if (k->isText()) continue;
            if (matchComplex(*a, *k, &anchor)) return true;
            if (walk(*k)) return true;
          }
          return false;
        };
        found = walk(n);
      }
      if (found) return true;
    }
    return false;
  }
  if (name == "first-child") return !prevElement(n);
  if (name == "last-child" || name == "only-child" || name == "nth-child" || name == "nth-last-child" || name == "nth-of-type" || name == "nth-last-of-type" ||
      name == "first-of-type" || name == "last-of-type") {
    if (!n.parent) return name == "first-child" || name == "last-child" || name == "only-child";
    int index = 0, count = 0, tindex = 0, tcount = 0;
    for (const auto& k : n.parent->kids) {
      if (k->isText()) continue;
      count++;
      if (k->tag == n.tag) tcount++;
      if (k.get() == &n) {
        index = count;
        tindex = tcount;
      }
    }
    if (name == "last-child") return index == count;
    if (name == "only-child") return count == 1;
    if (name == "first-of-type") return tindex == 1;
    if (name == "last-of-type") return tindex == tcount;
    const bool type = name == "nth-of-type" || name == "nth-last-of-type";
    const bool last = name == "nth-last-child" || name == "nth-last-of-type";
    int pos = type ? tindex : index;
    if (last) pos = (type ? tcount : count) - pos + 1;
    if (p.a == 0) return pos == p.b;
    const int d = pos - p.b;
    return d % p.a == 0 && d / p.a >= 0;
  }
  if (name == "empty") {
    for (const auto& k : n.kids)
      if (!k->isText() || !k->text.empty()) return false;
    return n.svg.empty();
  }
  if (name == "root") return !n.parent;
  if (name == "disabled") return disabledEl(n);
  if (name == "enabled") return (n.tag == "button" || n.tag == "input" || n.tag == "select" || n.tag == "textarea") && !disabledEl(n);
  if (name == "checked") return n.has("checked") || (n.tag == "option" && n.has("selected"));
  if (name == "focus") return n.h && n.h == states.focused;
  if (name == "focus-within") return focusWithin(n);
  if (name == "active") {
    for (int a : states.active)
      if (a == n.h && n.h) return true;
    return false;
  }
  if (name == "placeholder-shown") return (n.tag == "input" || n.tag == "textarea") && n.attr("value").empty() && !n.attr("placeholder").empty();
  if (name == "link" || name == "any-link") return n.tag == "a" && n.has("href");
  if (name == "open") return n.has("open");
  if (name == "defined" || name == "scope") return true;
  // :hover, :focus-visible, :visited, :target, :invalid … never hold here
  return false;
}

bool compoundMatch(const Compound& c, const RNode& n) {
  if (n.isText() || c.never) return false;
  if (!c.tag.empty() && c.tag != n.tag) return false;
  if (!c.id.empty() && c.id != n.id) return false;
  for (const std::string& k : c.classes)
    if (!n.hasClass(k)) return false;
  for (const AttrSel& a : c.attrs)
    if (!attrMatch(n, a)) return false;
  for (const auto& p : c.pseudos)
    if (!pseudoMatch(n, p)) return false;
  return true;
}

bool matchFrom(const Complex& c, size_t idx, const RNode& n, const std::function<bool(const RNode&)>* anchor) {
  if (!compoundMatch(c.parts[idx], n)) return false;
  if (idx == 0) return !anchor || (*anchor)(n);
  switch (c.parts[idx].comb) {
    case '>': return n.parent && matchFrom(c, idx - 1, *n.parent, anchor);
    case '+': {
      const RNode* p = prevElement(n);
      return p && matchFrom(c, idx - 1, *p, anchor);
    }
    case '~':
      for (const RNode* p = prevElement(n); p; p = prevElement(*p))
        if (matchFrom(c, idx - 1, *p, anchor)) return true;
      return false;
    default:
      for (const RNode* p = n.parent; p; p = p->parent)
        if (matchFrom(c, idx - 1, *p, anchor)) return true;
      return false;
  }
}

bool matchComplex(const Complex& c, const RNode& n, const std::function<bool(const RNode&)>* anchor) {
  return !c.parts.empty() && matchFrom(c, c.parts.size() - 1, n, anchor);
}

}  // namespace

bool focusWithin(const RNode& n) {
  if (!states.focused) return false;
  std::function<bool(const RNode&)> walk = [&](const RNode& x) -> bool {
    if (x.h == states.focused) return true;
    for (const auto& k : x.kids)
      if (walk(*k)) return true;
    return false;
  };
  return walk(n);
}

bool matches(const RNode& n, const std::string& selector) {
  for (const auto& c : parseList(selector, false))
    if (c->pseudoElement.empty() && matchComplex(*c, n)) return true;
  return false;
}

// ------------------------------------------------------------------------------------------ sheets

namespace {

std::string stripComments(std::string_view css) {
  std::string out;
  out.reserve(css.size());
  char quote = 0;
  for (size_t i = 0; i < css.size(); i++) {
    const char c = css[i];
    if (quote) {
      out += c;
      if (c == '\\' && i + 1 < css.size()) out += css[++i];
      else if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') quote = c;
    if (c == '/' && i + 1 < css.size() && css[i + 1] == '*') {
      const size_t end = css.find("*/", i + 2);
      if (end == std::string_view::npos) break;
      i = end + 1;
      out += ' ';
      continue;
    }
    out += c;
  }
  return out;
}

/** from s[i] == '{': the index after its matching '}' */
size_t blockEnd(std::string_view s, size_t i) {
  int depth = 0;
  char quote = 0;
  for (; i < s.size(); i++) {
    const char c = s[i];
    if (quote) {
      if (c == '\\') i++;
      else if (c == quote) quote = 0;
      continue;
    }
    if (c == '"' || c == '\'') quote = c;
    else if (c == '{') depth++;
    else if (c == '}' && --depth == 0) return i + 1;
  }
  return s.size();
}

std::vector<Sheets::Decl> parseDecls(std::string_view s) {
  std::vector<Sheets::Decl> out;
  for (const std::string& d : split(s, ';')) {
    const size_t colon = d.find(':');
    if (colon == std::string::npos) continue;
    Sheets::Decl decl;
    decl.name = std::string(trim(std::string_view(d).substr(0, colon)));
    if (!startsWith(decl.name, "--")) decl.name = lower(decl.name);
    std::string value(trim(std::string_view(d).substr(colon + 1)));
    const size_t bang = value.rfind('!');
    if (bang != std::string::npos && lower(trim(std::string_view(value).substr(bang + 1))) == "important") {
      decl.important = true;
      value = std::string(trim(std::string_view(value).substr(0, bang)));
    }
    decl.value = value;
    out.push_back(std::move(decl));
  }
  return out;
}

}  // namespace

void Sheets::add(const std::string& css, bool ua) {
  const std::string clean = stripComments(css);
  const size_t from = rules_.size();
  parse(clean, -1);
  // (the browser's own sheet stays below every rule of the site's)
  for (size_t i = from; i < rules_.size(); i++) rules_[i]->ua = ua;
}

void Sheets::parse(std::string_view s, int media) {
  size_t i = 0;
  while (i < s.size()) {
    while (i < s.size() && (space(s[i]) || s[i] == ';' || s[i] == '}')) i++;
    if (i >= s.size()) break;
    if (s[i] == '@') {
      size_t j = i;
      while (j < s.size() && s[j] != '{' && s[j] != ';') j++;
      const std::string prelude = lower(trim(s.substr(i, j - i)));
      if (j >= s.size() || s[j] == ';') {
        i = j + 1;
        continue;
      }
      const size_t end = blockEnd(s, j);
      const std::string_view inner = s.substr(j + 1, end - j - 2 > 0 && end >= j + 2 ? end - j - 2 : 0);
      // (the at-rule's name without its '@')
      const std::string rule = prelude.substr(1);
      if (startsWith(rule, "media")) {
        std::string cond = std::string(trim(std::string_view(rule).substr(5)));
        if (media >= 0) cond = "(" + media_[static_cast<size_t>(media)] + ") and (" + cond + ")";
        media_.push_back(cond);
        mediaOn_.push_back(1);
        parse(inner, static_cast<int>(media_.size()) - 1);
      } else if (startsWith(rule, "supports") || startsWith(rule, "layer") || startsWith(rule, "container")) {
        parse(inner, media);
      }
      // (@keyframes, @font-face, @page …: not here)
      i = end;
      continue;
    }
    size_t j = i;
    while (j < s.size() && s[j] != '{') j++;
    if (j >= s.size()) break;
    const std::string_view prelude = trim(s.substr(i, j - i));
    const size_t end = blockEnd(s, j);
    auto decls = std::make_shared<std::vector<Decl>>(parseDecls(s.substr(j + 1, end - j - 2)));
    if (!decls->empty())
      for (const auto& sel : parseList(prelude, false)) {
        auto r = std::make_shared<Rule>();
        r->sel = sel;
        r->decls = decls;
        if (media >= 0) r->media.push_back(media);
        r->order = static_cast<int>(rules_.size());
        const int index = static_cast<int>(rules_.size());
        rules_.push_back(r);
        const Compound& last = sel->parts.back();
        if (!last.id.empty()) byId_[last.id].push_back(index);
        else if (!last.classes.empty()) byClass_[last.classes[0]].push_back(index);
        else if (!last.tag.empty()) byTag_[last.tag].push_back(index);
        else universal_.push_back(index);
      }
    i = end;
  }
}

namespace {

bool mediaFeature(std::string_view f0, const Viewport& vp) {
  std::string f = lower(trim(f0));
  if (f.size() >= 2 && f.front() == '(' && f.back() == ')') f = lower(trim(std::string_view(f).substr(1, f.size() - 2)));
  const size_t colon = f.find(':');
  const std::string name = std::string(trim(std::string_view(f).substr(0, colon)));
  const std::string value = colon == std::string::npos ? "" : std::string(trim(std::string_view(f).substr(colon + 1)));
  Units u;
  u.vw = vp.width / 100;
  u.vh = vp.height / 100;
  auto ratio = [&](const std::string& v) {
    const size_t slash = v.find('/');
    const double a = std::atof(v.c_str());
    const double b = slash == std::string::npos ? 1 : std::atof(v.c_str() + slash + 1);
    return b ? a / b : a;
  };
  const double aspect = vp.width / std::max(1.0, vp.height);
  if (name == "max-width") return vp.width <= lenPx(value, u);
  if (name == "min-width") return vp.width >= lenPx(value, u);
  if (name == "max-height") return vp.height <= lenPx(value, u);
  if (name == "min-height") return vp.height >= lenPx(value, u);
  if (name == "min-aspect-ratio") return aspect >= ratio(value);
  if (name == "max-aspect-ratio") return aspect <= ratio(value);
  if (name == "orientation") return value == "portrait" ? vp.height >= vp.width : vp.width > vp.height;
  if (name == "hover" || name == "any-hover") return value == "hover" ? !vp.coarse : vp.coarse;
  if (name == "pointer" || name == "any-pointer") return value == "coarse" ? vp.coarse : value == "fine" ? !vp.coarse : true;
  if (name == "prefers-reduced-motion") return value != "reduce";
  if (name == "prefers-color-scheme") return value == "dark";
  if (name == "display-mode") return value == "fullscreen" || value == "standalone";
  if (name == "prefers-contrast" || name == "forced-colors" || name == "inverted-colors") return false;
  if (name == "screen" || name == "all") return true;
  if (name == "print") return false;
  return false;
}

bool mediaCondition(std::string_view cond, const Viewport& vp) {
  // a, b – any; "x and y" – all; "not x"
  for (const std::string& alt : split(cond, ',')) {
    std::string q = lower(trim(alt));
    bool neg = false;
    if (startsWith(q, "not ")) {
      neg = true;
      q = q.substr(4);
    }
    if (startsWith(q, "only ")) q = q.substr(5);
    bool all = true;
    // split at " and " outside parentheses
    std::vector<std::string> parts;
    int depth = 0;
    std::string cur;
    for (size_t i = 0; i < q.size(); i++) {
      if (q[i] == '(') depth++;
      if (q[i] == ')') depth--;
      if (depth == 0 && q.compare(i, 5, " and ") == 0) {
        parts.push_back(cur);
        cur.clear();
        i += 4;
        continue;
      }
      cur += q[i];
    }
    parts.push_back(cur);
    for (const std::string& p : parts) {
      std::string t(trim(p));
      if (t.empty()) continue;
      // a nested condition "((a) and (b))"
      if (t.size() > 2 && t[0] == '(' && t[1] == '(') {
        if (!mediaCondition(t.substr(1, t.size() - 2), vp)) all = false;
        continue;
      }
      if (startsWith(t, "not ")) {
        if (mediaFeature(t.substr(4), vp)) all = false;
        continue;
      }
      if (t == "screen" || t == "all") continue;
      if (t == "print" || t == "speech") {
        all = false;
        continue;
      }
      if (!mediaFeature(t, vp)) all = false;
    }
    if (all != neg) return true;
  }
  return false;
}

}  // namespace

void Sheets::viewport(const Viewport& v) {
  vp_ = v;
  for (size_t i = 0; i < media_.size(); i++) mediaOn_[i] = mediaCondition(media_[i], vp_) ? 1 : 0;
}

void Sheets::candidates(const RNode& n, std::vector<int>& out) const {
  out = universal_;
  auto add = [&](const std::unordered_map<std::string, std::vector<int>>& m, const std::string& key) {
    auto it = m.find(key);
    if (it != m.end()) out.insert(out.end(), it->second.begin(), it->second.end());
  };
  add(byTag_, n.tag);
  if (!n.id.empty()) add(byId_, n.id);
  for (const std::string& c : n.classes) add(byClass_, c);
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
}

bool Sheets::hasPseudo(const RNode& n, const char* pseudo) const {
  std::vector<int> cand;
  candidates(n, cand);
  for (int i : cand) {
    const Rule& r = *rules_[static_cast<size_t>(i)];
    if (r.sel->pseudoElement != pseudo) continue;
    bool on = true;
    for (int m : r.media)
      if (!mediaOn_[static_cast<size_t>(m)]) on = false;
    if (on && matchComplex(*r.sel, n)) return true;
  }
  return false;
}

// ------------------------------------------------------------------------------------ shorthands

namespace {

const char* SIDES[4] = {"top", "right", "bottom", "left"};

void fourSides(const std::string& prefix, const std::string& suffix, const std::string& value, std::vector<std::pair<std::string, std::string>>& out) {
  std::vector<std::string> v = split(value, ' ');
  if (v.empty()) return;
  if (v.size() == 1) v = {v[0], v[0], v[0], v[0]};
  else if (v.size() == 2) v = {v[0], v[1], v[0], v[1]};
  else if (v.size() == 3) v = {v[0], v[1], v[2], v[1]};
  for (int k = 0; k < 4; k++) out.emplace_back(prefix + SIDES[k] + suffix, v[static_cast<size_t>(k)]);
}

bool isBorderStyle(const std::string& w) {
  static const char* styles[] = {"none", "hidden", "solid", "dashed", "dotted", "double", "groove", "ridge", "inset", "outset"};
  for (const char* s : styles)
    if (w == s) return true;
  return false;
}

void border(const std::string& prefix, const std::vector<std::string>& sides, const std::string& value, std::vector<std::pair<std::string, std::string>>& out) {
  std::string width = "medium", style = "none", color = "currentcolor";
  for (const std::string& w : split(value, ' ')) {
    const std::string l = lower(w);
    Color c;
    if (isBorderStyle(l)) style = l;
    else if (parseColor(w, c)) color = w;
    else width = w;
  }
  if (lower(value) == "none" || lower(value) == "0") style = "none";
  for (const std::string& s : sides) {
    out.emplace_back(prefix + s + "-width", width);
    out.emplace_back(prefix + s + "-style", style);
    out.emplace_back(prefix + s + "-color", color);
  }
}

}  // namespace

void expand(const std::string& name, const std::string& value, std::vector<std::pair<std::string, std::string>>& out) {
  const std::string lv = lower(value);
  const bool global = lv == "inherit" || lv == "initial" || lv == "unset" || lv == "revert";
  auto all = [&](std::initializer_list<const char*> names) {
    for (const char* n : names) out.emplace_back(n, value);
  };
  if (name == "margin" || name == "padding") {
    if (global) {
      for (const char* s : SIDES) out.emplace_back(name + "-" + s, value);
      return;
    }
    fourSides(name + "-", "", value, out);
  } else if (name == "inset") {
    if (global) {
      all({"top", "right", "bottom", "left"});
      return;
    }
    fourSides("", "", value, out);
  } else if (name == "margin-inline" || name == "padding-inline" || name == "margin-block" || name == "padding-block") {
    const std::vector<std::string> v = split(value, ' ');
    if (v.empty()) return;
    const std::string base = name.substr(0, name.find('-'));
    const bool inl = name.find("inline") != std::string::npos;
    out.emplace_back(base + (inl ? "-inline-start" : "-top"), v[0]);
    out.emplace_back(base + (inl ? "-inline-end" : "-bottom"), v.size() > 1 ? v[1] : v[0]);
  } else if (name == "inset-inline" || name == "inset-block") {
    const std::vector<std::string> v = split(value, ' ');
    if (v.empty()) return;
    const bool inl = name == "inset-inline";
    out.emplace_back(inl ? "inset-inline-start" : "top", v[0]);
    out.emplace_back(inl ? "inset-inline-end" : "bottom", v.size() > 1 ? v[1] : v[0]);
  } else if (name == "border") {
    border("border-", {"top", "right", "bottom", "left"}, value, out);
  } else if (name == "border-top" || name == "border-right" || name == "border-bottom" || name == "border-left") {
    border("border-", {name.substr(7)}, value, out);
  } else if (name == "border-inline-start" || name == "border-inline-end") {
    border("border-", {name.substr(7)}, value, out);
  } else if (name == "border-inline" || name == "border-block") {
    if (name == "border-inline") border("border-", {"inline-start", "inline-end"}, value, out);
    else border("border-", {"top", "bottom"}, value, out);
  } else if (name == "border-width" || name == "border-style" || name == "border-color") {
    fourSides("border-", name.substr(6), value, out);
  } else if (name == "border-radius") {
    const std::vector<std::string> halves = split(value, '/');
    std::vector<std::string> p = halves.empty() ? std::vector<std::string>{} : split(halves[0], ' ');
    if (p.empty()) return;
    if (p.size() == 1) p = {p[0], p[0], p[0], p[0]};
    else if (p.size() == 2) p = {p[0], p[1], p[0], p[1]};
    else if (p.size() == 3) p = {p[0], p[1], p[2], p[1]};
    const char* corners[] = {"border-top-left-radius", "border-top-right-radius", "border-bottom-right-radius", "border-bottom-left-radius"};
    for (int k = 0; k < 4; k++) out.emplace_back(corners[k], p[static_cast<size_t>(k)]);
  } else if (name == "background") {
    if (global) {
      all({"background-color", "background-image"});
      return;
    }
    std::string color = "transparent", image = "none";
    for (const std::string& part : split(value, ',')) {
      // (layers: the last one has the colour)
      for (const std::string& w : split(part, ' ')) {
        Color c;
        const std::string l = lower(w);
        if (l.find("gradient(") != std::string::npos || startsWith(l, "url(")) {
          if (image == "none") image = w;
        } else if (parseColor(w, c) || startsWith(l, "var(")) color = w;
      }
    }
    out.emplace_back("background-color", color);
    out.emplace_back("background-image", image);
  } else if (name == "font") {
    if (global) {
      all({"font-style", "font-weight", "font-size", "line-height", "font-family"});
      return;
    }
    const std::vector<std::string> w = split(value, ' ');
    std::string style = "normal", weight = "normal", size = "medium", lh = "normal", family;
    size_t i = 0;
    for (; i < w.size(); i++) {
      const std::string l = lower(w[i]);
      if (l == "italic" || l == "oblique") style = l;
      else if (l == "bold" || l == "bolder" || l == "lighter" || (std::isdigit(static_cast<unsigned char>(l[0])) && l.find_first_not_of("0123456789") == std::string::npos)) weight = l;
      else if (l == "normal" || l == "small-caps") continue;
      else break;
    }
    if (i < w.size()) {
      std::string sz = w[i++];
      const size_t slash = sz.find('/');
      if (slash != std::string::npos) {
        lh = sz.substr(slash + 1);
        sz = sz.substr(0, slash);
        if (lh.empty() && i < w.size()) lh = w[i++];
      } else if (i < w.size() && w[i] == "/") {
        i++;
        if (i < w.size()) lh = w[i++];
      } else if (i < w.size() && w[i][0] == '/') lh = w[i++].substr(1);
      size = sz;
    }
    for (; i < w.size(); i++) family += (family.empty() ? "" : " ") + w[i];
    out.emplace_back("font-style", style);
    out.emplace_back("font-weight", weight);
    out.emplace_back("font-size", size);
    out.emplace_back("line-height", lh);
    if (!family.empty()) out.emplace_back("font-family", family);
  } else if (name == "flex") {
    if (global) {
      all({"flex-grow", "flex-shrink", "flex-basis"});
      return;
    }
    const std::vector<std::string> w = split(value, ' ');
    if (lv == "none") {
      out.emplace_back("flex-grow", "0");
      out.emplace_back("flex-shrink", "0");
      out.emplace_back("flex-basis", "auto");
      return;
    }
    if (lv == "auto") {
      out.emplace_back("flex-grow", "1");
      out.emplace_back("flex-shrink", "1");
      out.emplace_back("flex-basis", "auto");
      return;
    }
    std::string grow = "1", shrink = "1", basis = "0%";
    int nums = 0;
    for (const std::string& x : w) {
      double v;
      std::string unit;
      if (number(x, v, unit) && unit.empty()) {
        if (nums == 0) grow = x;
        else shrink = x;
        nums++;
      } else basis = x;
    }
    if (nums == 0) grow = "1";
    out.emplace_back("flex-grow", grow);
    out.emplace_back("flex-shrink", shrink);
    out.emplace_back("flex-basis", basis);
  } else if (name == "flex-flow") {
    for (const std::string& w : split(value, ' ')) {
      const std::string l = lower(w);
      if (l.find("wrap") != std::string::npos) out.emplace_back("flex-wrap", l);
      else out.emplace_back("flex-direction", l);
    }
  } else if (name == "gap" || name == "grid-gap") {
    const std::vector<std::string> v = split(value, ' ');
    if (v.empty()) return;
    out.emplace_back("row-gap", v[0]);
    out.emplace_back("column-gap", v.size() > 1 ? v[1] : v[0]);
  } else if (name == "overflow") {
    const std::vector<std::string> v = split(value, ' ');
    if (v.empty()) return;
    out.emplace_back("overflow-x", v[0]);
    out.emplace_back("overflow-y", v.size() > 1 ? v[1] : v[0]);
  } else if (name == "place-items" || name == "place-content" || name == "place-self") {
    const std::vector<std::string> v = split(value, ' ');
    if (v.empty()) return;
    const std::string what = name.substr(6);
    out.emplace_back("align-" + what, v[0]);
    out.emplace_back("justify-" + what, v.size() > 1 ? v[1] : v[0]);
  } else if (name == "grid-column" || name == "grid-row") {
    const std::vector<std::string> v = split(value, '/');
    if (v.empty()) return;
    out.emplace_back(name + "-start", v[0]);
    out.emplace_back(name + "-end", v.size() > 1 ? v[1] : "auto");
  } else if (name == "grid-area") {
    const std::vector<std::string> v = split(value, '/');
    if (v.size() == 1 && !v[0].empty() && (std::isalpha(static_cast<unsigned char>(v[0][0])) || v[0][0] == '_') && lv != "auto" && lv.rfind("span", 0) != 0) {
      out.emplace_back("grid-area-name", v[0]);
      return;
    }
    if (v.size() >= 2) {
      out.emplace_back("grid-row-start", v[0]);
      out.emplace_back("grid-column-start", v[1]);
      if (v.size() > 2) out.emplace_back("grid-row-end", v[2]);
      if (v.size() > 3) out.emplace_back("grid-column-end", v[3]);
    }
  } else if (name == "grid-template") {
    const std::vector<std::string> v = split(value, '/');
    if (v.size() == 2) {
      out.emplace_back("grid-template-rows", v[0]);
      out.emplace_back("grid-template-columns", v[1]);
    }
  } else if (name == "list-style") {
    out.emplace_back("list-style-type", lv.find("none") != std::string::npos ? "none" : value);
  } else if (name == "text-decoration") {
    out.emplace_back("text-decoration-line", value);
  } else if (name == "-webkit-line-clamp" || name == "line-clamp") {
    out.emplace_back("line-clamp", value);
  } else if (name == "word-wrap") {
    out.emplace_back("overflow-wrap", value);
  } else out.emplace_back(name, value);
}

// ------------------------------------------------------------------------------------- the cascade

namespace {

/** var(--x, fallback) replaced (up to a depth: a cycle gives '') */
std::string substitute(const std::string& v, const std::unordered_map<std::string, std::string>& vars, int depth = 0) {
  if (v.find("var(") == std::string::npos || depth > 8) return depth > 8 ? "" : v;
  std::string out;
  size_t i = 0;
  while (i < v.size()) {
    const size_t at = v.find("var(", i);
    if (at == std::string::npos) {
      out += v.substr(i);
      break;
    }
    out += v.substr(i, at - i);
    // the matching ')'
    int d = 0;
    size_t j = at + 3;
    for (; j < v.size(); j++) {
      if (v[j] == '(') d++;
      else if (v[j] == ')' && --d == 0) break;
    }
    const std::string inner = v.substr(at + 4, j - at - 4);
    const size_t comma = [&] {
      int dd = 0;
      for (size_t k = 0; k < inner.size(); k++) {
        if (inner[k] == '(') dd++;
        else if (inner[k] == ')') dd--;
        else if (inner[k] == ',' && dd == 0) return k;
      }
      return std::string::npos;
    }();
    const std::string name(trim(inner.substr(0, comma)));
    auto it = vars.find(name);
    if (it != vars.end() && !trim(it->second).empty()) out += substitute(it->second, vars, depth + 1);
    else if (comma != std::string::npos) out += substitute(std::string(trim(inner.substr(comma + 1))), vars, depth + 1);
    else return "";   // (an unknown variable without a fallback: the declaration is invalid)
    i = j + 1;
  }
  return out;
}

bool inheritedProp(const std::string& n) {
  static const std::set<std::string> props = {"color", "font-size", "font-weight", "font-style", "font-family", "line-height", "letter-spacing", "text-align", "white-space",
                                              "visibility", "pointer-events", "text-transform", "direction", "cursor", "overflow-wrap", "word-break", "text-shadow",
                                              "list-style-type", "accent-color", "text-decoration-line", "-webkit-text-fill-color", "hyphens"};
  return props.count(n) > 0;
}

Align alignOf(const std::string& v0) {
  const std::string v = lower(v0);
  if (v == "start" || v == "flex-start" || v == "self-start" || v == "left" || v == "top") return Align::Start;
  if (v == "end" || v == "flex-end" || v == "self-end" || v == "right" || v == "bottom") return Align::End;
  if (v == "center" || v == "safe center" || v == "unsafe center") return Align::Center;
  if (v == "stretch") return Align::Stretch;
  if (v == "baseline" || v == "first baseline" || v == "last baseline") return Align::Baseline;
  if (v == "space-between") return Align::SpaceBetween;
  if (v == "space-around") return Align::SpaceAround;
  if (v == "space-evenly") return Align::SpaceEvenly;
  if (v == "auto") return Align::Auto;
  return Align::Normal;
}

std::shared_ptr<Gradient> parseGradient(const std::string& v, const Color& current) {
  std::string_view args;
  const bool radial = func(v, "radial-gradient", args) || func(v, "repeating-radial-gradient", args);
  if (!radial && !func(v, "linear-gradient", args) && !func(v, "repeating-linear-gradient", args)) {
    // (several layers: the first gradient)
    const size_t at = v.find("gradient(");
    if (at == std::string::npos) return nullptr;
    size_t start = v.rfind(' ', at);
    start = start == std::string::npos ? 0 : start + 1;
    int d = 0;
    size_t j = at;
    for (; j < v.size(); j++) {
      if (v[j] == '(') d++;
      else if (v[j] == ')' && --d == 0) break;
    }
    const std::string one = v.substr(start, j + 1 - start);
    if (one == v) return nullptr;
    return parseGradient(one, current);
  }
  auto g = std::make_shared<Gradient>();
  g->radial = radial;
  std::vector<std::string> parts = split(args, ',');
  if (parts.empty()) return nullptr;
  {
    const std::string first = lower(parts[0]);
    Color c;
    double a;
    std::string unit;
    if (!radial && number(first, a, unit) && (unit == "deg" || unit == "turn" || unit == "rad" || unit == "grad")) {
      g->angle = unit == "turn" ? a * 360 : unit == "rad" ? a * 180 / M_PI : unit == "grad" ? a * 0.9 : a;
      parts.erase(parts.begin());
    } else if (startsWith(first, "to ")) {
      const bool top = first.find("top") != std::string::npos, bottom = first.find("bottom") != std::string::npos;
      const bool left = first.find("left") != std::string::npos, right = first.find("right") != std::string::npos;
      g->angle = top ? (left ? 315 : right ? 45 : 0) : bottom ? (left ? 225 : right ? 135 : 180) : left ? 270 : 90;
      parts.erase(parts.begin());
    } else if (radial && !parseColor(split(first, ' ').empty() ? "" : split(first, ' ')[0], c, current)) {
      parts.erase(parts.begin());
    }
  }
  for (const std::string& p : parts) {
    const std::vector<std::string> w = split(p, ' ');
    if (w.empty()) continue;
    GradientStop s;
    if (!parseColor(w[0], s.color, current)) continue;
    for (size_t k = 1; k < w.size(); k++) {
      double a;
      std::string unit;
      if (number(w[k], a, unit) && unit == "%") {
        if (k == 1) s.at = a / 100;
        else {
          // ("red 10% 20%": two stops)
          g->stops.push_back(s);
          s.at = a / 100;
        }
      }
    }
    g->stops.push_back(s);
  }
  if (g->stops.empty()) return nullptr;
  return g;
}

std::vector<Shadow> parseShadows(const std::string& v, const Units& u, const Color& current) {
  std::vector<Shadow> out;
  if (lower(trim(v)) == "none") return out;
  for (const std::string& one : split(v, ',')) {
    Shadow s;
    s.color = Color{0, 0, 0, 1};
    std::vector<double> lens;
    for (const std::string& w : split(one, ' ')) {
      Color c;
      const std::string l = lower(w);
      if (l == "inset") s.inset = true;
      else if (parseColor(w, c, current)) s.color = c;
      else lens.push_back(lenPx(w, u));
    }
    if (lens.size() < 2) continue;
    s.x = lens[0];
    s.y = lens[1];
    if (lens.size() > 2) s.blur = lens[2];
    if (lens.size() > 3) s.spread = lens[3];
    out.push_back(s);
  }
  return out;
}

Track parseTrack(const std::string& w0, const Units& u) {
  const std::string w = lower(w0);
  Track t;
  std::string_view args;
  double v;
  std::string unit;
  if (number(w, v, unit) && unit == "fr") {
    t.fr = v;
    t.min = Len{};
    return t;
  }
  if (func(w, "minmax", args)) {
    const std::vector<std::string> p = split(args, ',');
    if (p.size() == 2) {
      t.min = parseLen(p[0], u);
      double fv;
      std::string fu;
      if (number(p[1], fv, fu) && fu == "fr") t.fr = fv;
      else t.max = parseLen(p[1], u);
      return t;
    }
  }
  if (func(w, "fit-content", args)) {
    t.max = parseLen(args, u);
    return t;
  }
  t.min = t.max = parseLen(w, u);
  return t;
}

TrackList parseTracks(const std::string& v, const Units& u) {
  TrackList tl;
  if (lower(trim(v)) == "none") return tl;
  for (const std::string& w : split(v, ' ')) {
    if (w.empty() || w[0] == '[') continue;   // (line names)
    std::string_view args;
    if (func(w, "repeat", args)) {
      const std::vector<std::string> p = split(args, ',');
      if (p.size() < 2) continue;
      std::string rest;
      for (size_t k = 1; k < p.size(); k++) rest += (k > 1 ? "," : "") + p[k];
      std::vector<Track> inner;
      for (const std::string& x : split(rest, ' '))
        if (!x.empty() && x[0] != '[') inner.push_back(parseTrack(x, u));
      const std::string count = lower(p[0]);
      if (count == "auto-fill" || count == "auto-fit") {
        tl.repeatAt = static_cast<int>(tl.tracks.size());
        tl.autoRepeat = inner;
      } else {
        const int n = std::max(1, std::atoi(count.c_str()));
        for (int k = 0; k < n; k++) tl.tracks.insert(tl.tracks.end(), inner.begin(), inner.end());
      }
      continue;
    }
    tl.tracks.push_back(parseTrack(w, u));
  }
  return tl;
}

/** "span 2" / "3" / "-1" / "auto" → line (0 auto) and span */
void gridLine(const std::string& v, int& line, int& span) {
  const std::vector<std::string> w = split(lower(v), ' ');
  line = 0;
  span = 0;
  for (size_t k = 0; k < w.size(); k++) {
    if (w[k] == "span") {
      span = k + 1 < w.size() ? std::max(1, std::atoi(w[k + 1].c_str())) : 1;
      k++;
    } else if (w[k] != "auto") {
      const int n = std::atoi(w[k].c_str());
      if (n) line = n;
    }
  }
}

void parseTransform(const std::string& v, Style& st, const Units& u) {
  const std::string l = lower(trim(v));
  if (l.empty() || l == "none") return;
  double m[6] = {1, 0, 0, 1, 0, 0};
  double pctX = 0, pctY = 0;
  auto mul = [&](double a, double b, double c, double d, double e, double f) {
    // m = m × [a c e; b d f]
    const double n0 = m[0] * a + m[2] * b, n1 = m[1] * a + m[3] * b, n2 = m[0] * c + m[2] * d, n3 = m[1] * c + m[3] * d;
    const double n4 = m[0] * e + m[2] * f + m[4], n5 = m[1] * e + m[3] * f + m[5];
    m[0] = n0, m[1] = n1, m[2] = n2, m[3] = n3, m[4] = n4, m[5] = n5;
  };
  auto angle = [](const std::string& s) {
    double a;
    std::string unit;
    if (!number(s, a, unit)) return 0.0;
    if (unit == "turn") return a * 2 * M_PI;
    if (unit == "rad") return a;
    if (unit == "grad") return a * M_PI / 200;
    return a * M_PI / 180;
  };
  for (const std::string& f : split(l, ' ')) {
    const size_t open = f.find('(');
    if (open == std::string::npos || f.back() != ')') continue;
    const std::string name = f.substr(0, open);
    const std::vector<std::string> a = split(std::string_view(f).substr(open + 1, f.size() - open - 2), ',');
    auto lenOrPct = [&](const std::string& s, double& px, double& pct) {
      const Len len = parseLen(s, u);
      px = len.k == Len::Lin ? len.px : 0;
      pct = len.k == Len::Lin ? len.pct : 0;
    };
    if (name == "translate" || name == "translatex" || name == "translatey" || name == "translate3d") {
      double x = 0, y = 0, xp = 0, yp = 0;
      if (name == "translatey") lenOrPct(a.empty() ? "0" : a[0], y, yp);
      else {
        if (!a.empty()) lenOrPct(a[0], x, xp);
        if (a.size() > 1 && name != "translatex") lenOrPct(a[1], y, yp);
      }
      // (a percentage: of the box – kept apart, taken before the rest)
      if (m[0] == 1 && m[1] == 0 && m[2] == 0 && m[3] == 1) {
        pctX += xp;
        pctY += yp;
      }
      mul(1, 0, 0, 1, x, y);
    } else if (name == "scale" || name == "scalex" || name == "scaley" || name == "scale3d") {
      const double sx = a.empty() ? 1 : std::atof(a[0].c_str()) * (a[0].find('%') != std::string::npos ? 0.01 : 1);
      const double sy = a.size() > 1 ? std::atof(a[1].c_str()) * (a[1].find('%') != std::string::npos ? 0.01 : 1) : sx;
      if (name == "scalex") mul(sx, 0, 0, 1, 0, 0);
      else if (name == "scaley") mul(1, 0, 0, sx, 0, 0);
      else mul(sx, 0, 0, sy, 0, 0);
    } else if (name == "rotate" || name == "rotatez") {
      const double r = angle(a.empty() ? "0" : a[0]);
      mul(std::cos(r), std::sin(r), -std::sin(r), std::cos(r), 0, 0);
    } else if (name == "matrix" && a.size() == 6) {
      mul(std::atof(a[0].c_str()), std::atof(a[1].c_str()), std::atof(a[2].c_str()), std::atof(a[3].c_str()), std::atof(a[4].c_str()), std::atof(a[5].c_str()));
    } else if (name == "skewx" || name == "skew") {
      mul(1, 0, std::tan(angle(a.empty() ? "0" : a[0])), 1, 0, 0);
    }
  }
  st.transformed = true;
  for (int k = 0; k < 6; k++) st.tf[k] = m[k];
  st.tfPctX = pctX;
  st.tfPctY = pctY;
}

/** the text of a `content` value (strings, attr(), counters marked for the layout) */
std::string contentText(const std::string& v, const RNode& n, bool& has) {
  const std::string l = lower(trim(v));
  has = false;
  if (l.empty() || l == "none" || l == "normal") return "";
  has = true;
  std::string out;
  size_t i = 0;
  while (i < v.size()) {
    const char c = v[i];
    if (c == '"' || c == '\'') {
      i++;
      while (i < v.size() && v[i] != c) {
        if (v[i] == '\\' && i + 1 < v.size()) {
          i++;
          // \2014 – a code point in hex (up to six digits, a blank after it is eaten)
          std::string hex;
          while (i < v.size() && hex.size() < 6 && std::isxdigit(static_cast<unsigned char>(v[i]))) hex += v[i++];
          if (!hex.empty()) {
            if (i < v.size() && v[i] == ' ') i++;
            const unsigned long cp = std::strtoul(hex.c_str(), nullptr, 16);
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
            continue;
          }
          out += v[i++];
          continue;
        }
        out += v[i++];
      }
      i++;
      continue;
    }
    if (v.compare(i, 5, "attr(") == 0) {
      const size_t end = v.find(')', i);
      out += n.attr(lower(trim(v.substr(i + 5, end - i - 5))));
      i = end == std::string::npos ? v.size() : end + 1;
      continue;
    }
    if (v.compare(i, 8, "counter(") == 0) {
      const size_t end = v.find(')', i);
      out += "\x01";   // (the layout puts the element's place among its siblings here)
      i = end == std::string::npos ? v.size() : end + 1;
      continue;
    }
    i++;
  }
  return out;
}

}  // namespace

std::string Style::font() const {
  char buf[96];
  std::snprintf(buf, sizeof buf, "%s%d %.2fpx %s", italic ? "italic " : "", fontWeight, std::max(1.0, fontSize), monospace ? "monospace" : "sans-serif");
  return buf;
}

void Sheets::compute(const RNode& n, const Style* parent, const std::unordered_map<std::string, std::string>* parentVars, Style& st,
                     std::unordered_map<std::string, std::string>& vars, const char* pseudo) const {
  // the declarations that apply, weakest first
  struct Applied {
    long long key;
    const Decl* d;
  };
  std::vector<Applied> applied;
  std::vector<int> cand;
  candidates(n, cand);
  const std::string want = pseudo ? pseudo : "";
  for (int i : cand) {
    const Rule& r = *rules_[static_cast<size_t>(i)];
    if (r.sel->pseudoElement != want) continue;
    bool on = true;
    for (int m : r.media)
      if (!mediaOn_[static_cast<size_t>(m)]) on = false;
    if (!on || !matchComplex(*r.sel, n)) continue;
    for (const Decl& d : *r.decls) {
      const long long key = (d.important ? (1LL << 52) : 0) + (r.ua ? 0 : (1LL << 50)) + (static_cast<long long>(r.sel->specificity) << 20) + r.order;
      applied.push_back(Applied{key, &d});
    }
  }
  std::vector<Decl> inlineDecls;
  if (!pseudo)
    for (const auto& [k, v] : n.inlineStyle) inlineDecls.push_back(Decl{k, v, false});
  for (const Decl& d : inlineDecls) applied.push_back(Applied{(1LL << 51), &d});
  std::stable_sort(applied.begin(), applied.end(), [](const Applied& a, const Applied& b) { return a.key < b.key; });

  // custom properties first (inherited)
  vars = parentVars ? *parentVars : std::unordered_map<std::string, std::string>();
  for (const Applied& a : applied)
    if (startsWith(a.d->name, "--")) vars[a.d->name] = a.d->value;
  // the rest, shorthands split, var() replaced
  std::unordered_map<std::string, std::string> v;
  std::vector<std::pair<std::string, std::string>> longs;
  for (const Applied& a : applied) {
    if (startsWith(a.d->name, "--")) continue;
    const std::string value = substitute(a.d->value, vars);
    if (value.empty()) continue;
    longs.clear();
    expand(a.d->name, value, longs);
    for (auto& [k, val] : longs) v[k] = val;
  }

  const Style def;
  const Style& par = parent ? *parent : def;
  st = Style();
  auto get = [&](const char* name) -> const std::string* {
    auto it = v.find(name);
    if (it == v.end()) return nullptr;
    const std::string l = lower(it->second);
    if (l == "inherit" || l == "unset" || l == "revert" || l == "revert-layer" || l == "initial") return nullptr;
    return &it->second;
  };
  auto keyword = [&](const char* name) -> std::string {
    auto it = v.find(name);
    return it == v.end() ? "" : lower(it->second);
  };
  // inherited properties: from the parent unless set (or 'initial')
  auto inherits = [&](const char* name) { return keyword(name) != "initial"; };
  st.color = par.color;
  if (!parent) st.color = Color{255, 255, 255, 1};
  if (!inherits("color")) st.color = Color{0, 0, 0, 1};
  if (const std::string* c = get("color")) parseColor(*c, st.color, par.color);
  // font
  st.fontSize = par.fontSize;
  st.fontWeight = par.fontWeight;
  st.italic = par.italic;
  st.monospace = par.monospace;
  st.lineHeight = par.lineHeight;
  st.letterSpacing = par.letterSpacing;
  st.textAlign = par.textAlign;
  st.whiteSpace = par.whiteSpace;
  st.visible = par.visible;
  st.pointerEvents = par.pointerEvents;
  st.textTransform = par.textTransform;
  st.rtl = par.rtl;
  st.breakAnywhere = par.breakAnywhere;
  st.textShadow = par.textShadow;
  st.listStyle = par.listStyle;
  st.accent = par.accent;
  st.underline = par.underline;
  st.cursor = par.cursor;
  Units u;
  u.vp = &vp_;
  u.vw = vp_.width / 100;
  u.vh = vp_.height / 100;
  u.em = par.fontSize;
  u.rem = 16;
  if (const std::string* f = get("font-family")) st.monospace = lower(*f).find("mono") != std::string::npos;
  if (const std::string* fs = get("font-size")) {
    const std::string l = lower(*fs);
    static const std::pair<const char*, double> named[] = {{"xx-small", 9}, {"x-small", 10}, {"small", 13}, {"medium", 16}, {"large", 18}, {"x-large", 24}, {"xx-large", 32}};
    bool done = false;
    for (const auto& [k, px] : named)
      if (l == k) st.fontSize = px, done = true;
    if (l == "smaller") st.fontSize = par.fontSize * 0.833, done = true;
    if (l == "larger") st.fontSize = par.fontSize * 1.2, done = true;
    if (!done) {
      const Len len = parseLen(*fs, u);
      const double px = len.of(par.fontSize);
      if (!std::isnan(px) && px > 0) st.fontSize = px;
    }
  }
  u.em = st.fontSize;
  if (const std::string* w = get("font-weight")) {
    const std::string l = lower(*w);
    if (l == "normal") st.fontWeight = 400;
    else if (l == "bold") st.fontWeight = 700;
    else if (l == "bolder") st.fontWeight = par.fontWeight >= 600 ? 900 : par.fontWeight >= 400 ? 700 : 400;
    else if (l == "lighter") st.fontWeight = par.fontWeight >= 600 ? 400 : 100;
    else if (const int x = std::atoi(l.c_str())) st.fontWeight = x;
  }
  if (const std::string* s = get("font-style")) st.italic = lower(*s) != "normal";
  if (const std::string* lh = get("line-height")) {
    const std::string l = lower(*lh);
    double x;
    std::string unit;
    if (l == "normal") st.lineHeight = -1.2;
    else if (number(l, x, unit) && unit.empty()) st.lineHeight = -x;
    else if (number(l, x, unit) && unit == "%") st.lineHeight = x / 100 * st.fontSize;
    else {
      const double px = lenPx(l, u, -1);
      if (px >= 0) st.lineHeight = px;
    }
  } else if (parent && !inherits("line-height")) st.lineHeight = -1.2;
  if (const std::string* ls = get("letter-spacing")) st.letterSpacing = lower(*ls) == "normal" ? 0 : lenPx(*ls, u);
  if (const std::string* d = get("direction")) st.rtl = lower(*d) == "rtl";
  if (n.has("dir") && !pseudo) {
    const std::string d = lower(n.attr("dir"));
    if (d == "rtl") st.rtl = true;
    else if (d == "ltr") st.rtl = false;
  }
  if (const std::string* ta = get("text-align")) {
    const std::string l = lower(*ta);
    st.textAlign = l == "center" || l == "-webkit-center" ? 'c' : l == "left" ? 'l' : l == "right" ? 'r' : l == "end" ? 'e' : l == "justify" ? 'j' : 's';
  }
  if (const std::string* ws = get("white-space")) {
    const std::string l = lower(*ws);
    st.whiteSpace = l == "nowrap" ? WhiteSpace::NoWrap : l == "pre" ? WhiteSpace::Pre : l == "pre-wrap" || l == "break-spaces" ? WhiteSpace::PreWrap : l == "pre-line" ? WhiteSpace::PreLine : WhiteSpace::Normal;
  }
  if (const std::string* ws = get("white-space-collapse")) {
    if (lower(*ws) == "preserve") st.whiteSpace = WhiteSpace::PreWrap;
  }
  if (const std::string* tw = get("text-wrap-mode")) {
    if (lower(*tw) == "nowrap") st.whiteSpace = WhiteSpace::NoWrap;
  }
  if (const std::string* vis = get("visibility")) st.visible = lower(*vis) == "visible";
  if (const std::string* pe = get("pointer-events")) st.pointerEvents = lower(*pe) != "none";
  if (const std::string* tt = get("text-transform")) {
    const std::string l = lower(*tt);
    st.textTransform = l == "uppercase" ? 'u' : l == "lowercase" ? 'l' : l == "capitalize" ? 'c' : 0;
  }
  if (const std::string* ow = get("overflow-wrap")) st.breakAnywhere = lower(*ow) == "anywhere" || lower(*ow) == "break-word";
  if (const std::string* wb = get("word-break")) {
    const std::string l = lower(*wb);
    if (l == "break-all" || l == "break-word") st.breakAnywhere = true;
  }
  if (const std::string* ts = get("text-shadow")) st.textShadow = parseShadows(*ts, u, st.color);
  if (const std::string* lst = get("list-style-type")) st.listStyle = lower(*lst) != "none";
  if (const std::string* ac = get("accent-color")) parseColor(*ac, st.accent, st.color);
  if (const std::string* td = get("text-decoration-line")) st.underline = lower(*td).find("underline") != std::string::npos;
  if (const std::string* cu = get("cursor")) st.cursor = lower(*cu);

  // not inherited
  if (const std::string* d = get("display")) {
    const std::string l = lower(*d);
    st.display = l == "none" ? Display::None : l == "block" || l == "flow-root" || l == "-webkit-box" || l == "table-caption" || l == "flow" ? Display::Block
                 : l == "inline-block" || l == "-webkit-inline-box" || l == "inline-table" ? Display::InlineBlock
                 : l == "flex" || l == "-webkit-flex" ? Display::Flex
                 : l == "inline-flex" ? Display::InlineFlex
                 : l == "grid" ? Display::Grid
                 : l == "inline-grid" ? Display::InlineGrid
                 : l == "contents" ? Display::Contents
                 : l == "list-item" ? Display::ListItem
                 : l == "table" ? Display::Table
                 : l == "table-row" ? Display::TableRow
                 : l == "table-cell" ? Display::TableCell
                 : l == "table-row-group" || l == "table-header-group" || l == "table-footer-group" ? Display::Block
                 : Display::Inline;
  }
  if (const std::string* p = get("position")) {
    const std::string l = lower(*p);
    st.position = l == "relative" ? Position::Relative : l == "absolute" ? Position::Absolute : l == "fixed" ? Position::Fixed : l == "sticky" ? Position::Sticky : Position::Static;
  }
  auto len = [&](const char* name, Len& out) {
    if (const std::string* s = get(name)) out = parseLen(*s, u);
  };
  len("top", st.top);
  len("bottom", st.bottom);
  len("left", st.left);
  len("right", st.right);
  len(st.rtl ? "inset-inline-end" : "inset-inline-start", st.left);
  len(st.rtl ? "inset-inline-start" : "inset-inline-end", st.right);
  len("width", st.width);
  len("height", st.height);
  len("min-width", st.minWidth);
  len("min-height", st.minHeight);
  len("max-width", st.maxWidth);
  len("max-height", st.maxHeight);
  len("inline-size", st.width);
  len("block-size", st.height);
  len("min-inline-size", st.minWidth);
  len("max-inline-size", st.maxWidth);
  if (const std::string* ar = get("aspect-ratio")) {
    std::string a = lower(*ar);
    if (a.rfind("auto ", 0) == 0) a = a.substr(5);
    const size_t slash = a.find('/');
    const double x = std::atof(a.c_str()), y = slash == std::string::npos ? 1 : std::atof(a.c_str() + slash + 1);
    if (x > 0 && y > 0) st.aspectRatio = x / y;
  }
  if (const std::string* bs = get("box-sizing")) st.borderBox = lower(*bs) == "border-box";
  for (int k = 0; k < 4; k++) {
    st.margin[k] = Len::pxOf(0);
    st.padding[k] = Len::pxOf(0);
    len((std::string("margin-") + SIDES[k]).c_str(), st.margin[k]);
    len((std::string("padding-") + SIDES[k]).c_str(), st.padding[k]);
    st.borderColor[k] = st.color;
    std::string style = keyword((std::string("border-") + SIDES[k] + "-style").c_str());
    std::string width = keyword((std::string("border-") + SIDES[k] + "-width").c_str());
    std::string color;
    if (const std::string* c = get((std::string("border-") + SIDES[k] + "-color").c_str())) color = *c;
    // (the logical ones, where the side is the start or the end of a line)
    if (k == 1 || k == 3) {
      const bool start = (k == 3) != st.rtl;
      const std::string logical = std::string("border-inline-") + (start ? "start" : "end");
      if (v.count(logical + "-style")) style = keyword((logical + "-style").c_str());
      if (v.count(logical + "-width")) width = keyword((logical + "-width").c_str());
      if (const std::string* c = get((logical + "-color").c_str())) color = *c;
    }
    if (!color.empty()) parseColor(color, st.borderColor[k], st.color);
    if (!style.empty() && style != "none" && style != "hidden") {
      st.border[k] = width.empty() || width == "medium" ? 3 : width == "thin" ? 1 : width == "thick" ? 5 : lenPx(width, u);
    }
  }
  {
    // margin-inline-start & co.
    const char* startSide = st.rtl ? "right" : "left";
    (void)startSide;
    const int startK = st.rtl ? 1 : 3, endK = st.rtl ? 3 : 1;
    len("margin-inline-start", st.margin[startK]);
    len("margin-inline-end", st.margin[endK]);
    len("padding-inline-start", st.padding[startK]);
    len("padding-inline-end", st.padding[endK]);
    len("margin-block-start", st.margin[0]);
    len("margin-block-end", st.margin[2]);
    len("padding-block-start", st.padding[0]);
    len("padding-block-end", st.padding[2]);
  }
  {
    const char* corners[] = {"border-top-left-radius", "border-top-right-radius", "border-bottom-right-radius", "border-bottom-left-radius"};
    for (int k = 0; k < 4; k++)
      if (const std::string* r = get(corners[k])) {
        const std::vector<std::string> w = split(*r, ' ');
        const Len l = parseLen(w.empty() ? "0" : w[0], u);
        st.radius[k] = l.k == Len::Lin && l.pct != 0 && l.px == 0 ? -l.pct / 100 : std::max(0.0, l.of(0));
        if (std::isnan(st.radius[k])) st.radius[k] = 0;
      }
  }
  if (const std::string* bg = get("background-color")) parseColor(*bg, st.background, st.color);
  if (const std::string* bi = get("background-image")) {
    const std::string l = lower(*bi);
    if (l.find("gradient(") != std::string::npos) st.gradient = parseGradient(*bi, st.color);
    else if (startsWith(l, "url(")) st.backgroundImage = *bi;
  }
  if (const std::string* of = get("object-fit")) {
    const std::string l = lower(*of);
    st.objectFit = l == "cover" ? ObjectFit::Cover : l == "contain" ? ObjectFit::Contain : l == "none" ? ObjectFit::None : l == "scale-down" ? ObjectFit::ScaleDown : ObjectFit::Fill;
  }
  if (const std::string* o = get("opacity")) {
    double x;
    std::string unit;
    if (number(*o, x, unit)) st.opacity = std::clamp(unit == "%" ? x / 100 : x, 0.0, 1.0);
  }
  if (const std::string* te = get("text-overflow")) st.ellipsis = lower(*te) == "ellipsis";
  if (const std::string* lc = get("line-clamp")) st.lineClamp = std::max(0, std::atoi(lc->c_str()));
  if (const std::string* va = get("vertical-align")) {
    const std::string l = lower(*va);
    st.verticalAlign = l == "middle" ? 'm' : l == "top" || l == "text-top" ? 't' : l == "bottom" || l == "text-bottom" ? 'o' : 'b';
  }
  if (const std::string* bs = get("box-shadow")) st.boxShadow = parseShadows(*bs, u, st.color);
  auto overflow = [&](const char* name, Overflow& o) {
    if (const std::string* s = get(name)) {
      const std::string l = lower(*s);
      o = l == "hidden" ? Overflow::Hidden : l == "auto" || l == "overlay" ? Overflow::Auto : l == "scroll" ? Overflow::Scroll : l == "clip" ? Overflow::Clip : Overflow::Visible;
    }
  };
  overflow("overflow-x", st.overflowX);
  overflow("overflow-y", st.overflowY);
  // (one of them not visible: the other is not either)
  if (st.overflowX != st.overflowY) {
    if (st.overflowX == Overflow::Visible) st.overflowX = st.overflowY == Overflow::Clip ? Overflow::Clip : Overflow::Auto;
    if (st.overflowY == Overflow::Visible) st.overflowY = st.overflowX == Overflow::Clip ? Overflow::Clip : Overflow::Auto;
  }
  if (const std::string* z = get("z-index")) {
    if (lower(*z) != "auto") {
      st.zIndex = std::atoi(z->c_str());
      st.zAuto = false;
    }
  }
  if (const std::string* t = get("transform")) parseTransform(*t, st, u);
  if (const std::string* sc = get("scale")) {
    const std::vector<std::string> w = split(*sc, ' ');
    if (!w.empty() && lower(w[0]) != "none") {
      const double sx = std::atof(w[0].c_str()), sy = w.size() > 1 ? std::atof(w[1].c_str()) : sx;
      if (!st.transformed) {
        st.transformed = true;
      }
      st.tf[0] *= sx;
      st.tf[1] *= sx;
      st.tf[2] *= sy;
      st.tf[3] *= sy;
    }
  }
  if (const std::string* tr = get("translate")) {
    const std::vector<std::string> w = split(*tr, ' ');
    if (!w.empty() && lower(w[0]) != "none") {
      const Len x = parseLen(w[0], u), y = w.size() > 1 ? parseLen(w[1], u) : Len::pxOf(0);
      st.transformed = true;
      st.tf[4] += x.k == Len::Lin ? x.px : 0;
      st.tf[5] += y.k == Len::Lin ? y.px : 0;
      st.tfPctX += x.k == Len::Lin ? x.pct : 0;
      st.tfPctY += y.k == Len::Lin ? y.pct : 0;
    }
  }
  // flex
  if (const std::string* fd = get("flex-direction")) {
    const std::string l = lower(*fd);
    st.flexColumn = l.find("column") != std::string::npos;
    st.flexReverse = l.find("reverse") != std::string::npos;
  }
  if (const std::string* fw = get("flex-wrap")) st.flexWrap = lower(*fw) == "wrap" || lower(*fw) == "wrap-reverse";
  if (const std::string* fg = get("flex-grow")) st.flexGrow = std::max(0.0, std::atof(fg->c_str()));
  if (const std::string* fs = get("flex-shrink")) st.flexShrink = std::max(0.0, std::atof(fs->c_str()));
  len("flex-basis", st.flexBasis);
  if (const std::string* fb = get("flex-basis"); fb && lower(*fb) == "content") st.flexBasis = Len{Len::Content};
  if (const std::string* o = get("order")) st.order = std::atoi(o->c_str());
  if (const std::string* a = get("justify-content")) st.justifyContent = alignOf(*a);
  if (const std::string* a = get("align-items")) st.alignItems = alignOf(*a);
  if (const std::string* a = get("align-self")) st.alignSelf = alignOf(*a);
  if (const std::string* a = get("align-content")) st.alignContent = alignOf(*a);
  if (const std::string* a = get("justify-items")) st.justifyItems = alignOf(*a);
  if (const std::string* a = get("justify-self")) st.justifySelf = alignOf(*a);
  st.rowGap = Len::pxOf(0);
  st.columnGap = Len::pxOf(0);
  if (const std::string* g = get("row-gap"); g && lower(*g) != "normal") st.rowGap = parseLen(*g, u);
  if (const std::string* g = get("column-gap"); g && lower(*g) != "normal") st.columnGap = parseLen(*g, u);
  // grid
  if (const std::string* gt = get("grid-template-columns")) st.gridColumns = parseTracks(*gt, u);
  if (const std::string* gt = get("grid-template-rows")) st.gridRows = parseTracks(*gt, u);
  if (const std::string* ga = get("grid-template-areas")) {
    // 'a a b' 'c d d': the rows of names (quoted)
    const std::string& t = *ga;
    for (size_t i = 0; i < t.size(); i++) {
      if (t[i] != '"' && t[i] != '\'') continue;
      const char q = t[i];
      const size_t end = t.find(q, i + 1);
      if (end == std::string::npos) break;
      std::vector<std::string> row;
      for (const std::string& w : split(std::string_view(t).substr(i + 1, end - i - 1), ' '))
        if (!w.empty()) row.push_back(w);
      if (!row.empty()) st.areas.push_back(row);
      i = end;
    }
  }
  if (const std::string* an = get("grid-area-name")) st.area = std::string(trim(*an));
  {
    int line = 0, span = 0, eline = 0, espan = 0;
    if (const std::string* s = get("grid-column-start")) gridLine(*s, line, span);
    if (const std::string* e = get("grid-column-end")) gridLine(*e, eline, espan);
    st.colStart = line;
    st.colSpan = std::max(1, std::max(span, espan));
    st.colEnd = eline;
    if (line && eline > line) st.colSpan = eline - line;
    if (line && eline < 0) st.colEnd = eline;   // (1 / -1: to the last line)
    int rline = 0, rspan = 0, reline = 0, respan = 0;
    if (const std::string* s = get("grid-row-start")) gridLine(*s, rline, rspan);
    if (const std::string* e = get("grid-row-end")) gridLine(*e, reline, respan);
    st.rowStart = rline;
    st.rowSpan = std::max(1, std::max(rspan, respan));
    if (rline && reline > rline) st.rowSpan = reline - rline;
  }
  if (const std::string* fl = get("float")) st.floatRight = lower(*fl) == "right" || lower(*fl) == "inline-end";
  if (pseudo) {
    if (const std::string* c = get("content")) st.content = contentText(*c, n, st.hasContent);
  }
  // (an element that is absolutely placed or floats is a block)
  if (st.outOfFlow() && (st.display == Display::Inline || st.display == Display::InlineBlock)) st.display = Display::Block;
  if (st.outOfFlow() && st.display == Display::InlineFlex) st.display = Display::Flex;
  if (st.outOfFlow() && st.display == Display::InlineGrid) st.display = Display::Grid;
}

}  // namespace fs::pageview
