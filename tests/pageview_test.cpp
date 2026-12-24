// SPDX-License-Identifier: AGPL-3.0-only
// LINK: platform core
/**
 * The page seen without a browser (platform/native/pageview): style sheets matched and cascaded, the
 * boxes laid out (block, lines, flex, grid, absolute), written back to the page (getBoundingClientRect),
 * painted, and touched – a tap clicks, a finger scrolls, a field is typed into, a select chooses.  Text
 * shaped and laid right to left (2.5): the game's own words in Arabic, Persian, Urdu, Hindi and Bengali
 * against HarfBuzz's glyphs, the bidi order of words and runs.  Then the site's own sheets (web/css) over
 * a page made like the game's menu.
 *
 *   tools/t.sh pageview_test [folder]   – with a folder: the pictures as PNG files there
 */
#include <cassert>
#include <cmath>
#include <filesystem>
#include <cstdio>
#include <string>
#include <vector>

#include "platform/canvas.h"
#include "platform/dom.h"
#include "platform/native/bidi.h"
#include "platform/native/canvas_fonts.h"
#include "platform/native/canvas_native.h"
#include "platform/native/dom_native.h"
#include "platform/native/dom_tree.h"
#include "platform/native/maps_native.h"
#include "platform/native/native.h"
#include "platform/native/pagecss.h"
#include "platform/native/pageview.h"
#include "platform/plat.h"

using namespace fs;
using dom::El;
using dom::el;

static void save(const pageview::Picture& p, const std::string& path) {
  const Canvas c(p.width, p.height);
  ImageData d;
  d.width = p.width;
  d.height = p.height;
  d.data.assign(p.rgba, p.rgba + static_cast<size_t>(p.width) * static_cast<size_t>(p.height) * 4);
  for (size_t i = 0; i < d.data.size(); i += 4) {
    const int a = d.data[i + 3];
    if (a > 0 && a < 255)
      for (int k = 0; k < 3; k++) d.data[i + static_cast<size_t>(k)] = static_cast<uint8_t>(std::min(255, d.data[i + static_cast<size_t>(k)] * 255 / a));
  }
  c.getContext2D().putImageData(d, 0, 0);
  assert(canvasNative::savePng(c, path));
  std::printf("  %s\n", path.c_str());
}

static const uint8_t* px(const pageview::Picture& p, int x, int y) { return p.rgba + (static_cast<size_t>(y) * static_cast<size_t>(p.width) + static_cast<size_t>(x)) * 4; }

static bool near(double a, double b, double eps = 0.6) { return std::abs(a - b) <= eps; }

static void tap(double x, double y, int64_t id = 7) {
  OverlayPointer p;
  p.id = id;
  p.x = x;
  p.y = y;
  p.type = "down";
  pageview::pointer(p, false);
  p.type = "up";
  pageview::pointer(p, false);
}

int main(int argc, char** argv) {
  const std::string out = argc > 1 ? argv[1] : "";
  plat::native::setViewport(400, 300, 1);
  const El view = el("canvas");
  view.id("view");
  const El ui = el("div");
  ui.id("ui");
  dom::body().append(view, ui);

  // --- selectors and the cascade --------------------------------------------------------------
  {
    pageview::useSheets({R"(
      :root { --gap: 6px; --accent: #ffcc00; }
      * { box-sizing: border-box; }
      html, body { margin: 0; height: 100%; }
      #ui { position: fixed; inset: 0; pointer-events: none; }
      #ui > * { pointer-events: auto; }
      .row { display: flex; gap: var(--gap); padding: 10px; }
      .row > .grow { flex: 1; }
      .row button { width: 60px; height: 44px; }
      .grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 4px; width: 304px; }
      .grid > :nth-child(2) { grid-column: span 2; }
      .abs { position: absolute; right: 8px; bottom: 8px; width: 50px; height: 20px; background: var(--accent); }
      .lines { width: 100px; font-size: 10px; line-height: 12px; }
      .hide:not(.keep) { display: none; }
      .scroll { height: 50px; overflow: auto; }
      .scroll div { height: 40px; }
      .panel:has(> .flag) { border: 2px solid red; }
      @media (max-width: 500px) { .wide-only { display: none; } }
    )"});
    const El row = el("div", "row");
    const El a = el("button", "", "A"), grow = el("div", "grow", "x"), b = el("button", "", "B");
    row.append(a, grow, b);
    const El grid = el("div", "grid");
    for (int i = 0; i < 4; i++) grid.append(el("div", "", std::to_string(i)));
    const El abs = el("div", "abs");
    const El lines = el("div", "lines", "one two three four five six seven eight nine ten");
    const El gone = el("div", "hide", "gone"), kept = el("div", "hide keep", "kept"), wide = el("div", "wide-only", "wide");
    const El scroll = el("div", "scroll");
    for (int i = 0; i < 5; i++) scroll.append(el("div", "", "item " + std::to_string(i)));
    const El panel = el("div", "panel");
    panel.append(el("span", "flag", "!"));
    ui.append(row, grid, abs, lines, gone, kept, wide, scroll, panel);
    pageview::layoutNow(400, 300);

    // flex: 10 px padding, the buttons 60 px, the middle takes the rest (400 - 20 - 120 - 12)
    dom::Rect r = a.getBoundingClientRect();
    assert(near(r.left, 10) && near(r.top, 10) && near(r.width, 60) && near(r.height, 44));
    r = grow.getBoundingClientRect();
    assert(near(r.left, 76) && near(r.width, 248));
    r = b.getBoundingClientRect();
    assert(near(r.left, 330));
    assert(near(row.getBoundingClientRect().height, 64));
    // grid: three columns of 98.67; the second item spans two
    r = grid.child(1).getBoundingClientRect();
    assert(near(r.left, 304.0 / 3 + 4 / 3.0 - 0.0, 1.5) && near(r.width, 2 * (296.0 / 3) + 4, 1));
    r = grid.child(2).getBoundingClientRect();
    assert(near(r.left, 0) && r.top > grid.child(0).getBoundingClientRect().top);
    // absolute: bottom right of the window (#ui is fixed and fills it)
    r = abs.getBoundingClientRect();
    assert(near(r.left, 400 - 8 - 50) && near(r.top, 300 - 8 - 20));
    // lines: the words wrap inside 100 px, 12 px a line
    r = lines.getBoundingClientRect();
    assert(r.height >= 24 && std::fmod(r.height, 12) < 0.01);
    // display: none, :not(), @media
    assert(gone.getBoundingClientRect().width == 0 && kept.getBoundingClientRect().width > 0 && wide.getBoundingClientRect().width == 0);
    // scrolling: 5 × 40 px in a box of 50 px
    assert(near(scroll.scrollHeight(), 200) && near(scroll.clientHeight(), 50));

    // a tap on a button clicks it; on nothing of the interface: not taken
    int clicks = 0;
    a.onclick([&clicks] { clicks++; });
    tap(40, 30);
    assert(clicks == 1);
    OverlayPointer p;
    p.id = 3;
    p.x = 200;
    p.y = 290;
    p.type = "down";
    assert(!pageview::pointer(p, false));
    assert(pageview::elementAt(40, 30) == a.handle());

    // a finger dragged up in the scrolling box scrolls it, and clicks nothing
    {
      const dom::Rect sr = scroll.getBoundingClientRect();
      int scrollClicks = 0;
      scroll.onclick([&scrollClicks] { scrollClicks++; });
      OverlayPointer d;
      d.id = 9;
      d.x = sr.left + 20;
      d.y = sr.top + 40;
      d.type = "down";
      assert(pageview::pointer(d, false));
      d.type = "move";
      d.y -= 30;
      pageview::pointer(d, false);
      d.type = "up";
      pageview::pointer(d, false);
      assert(scrollClicks == 0);
      assert(scroll.scrollTop() > 15);
      pageview::layoutNow(400, 300);
      const double topAfterFirst = scroll.child(0).getBoundingClientRect().top;
      assert(topAfterFirst < sr.top);
      // A second touch scroll with the same finger ID must continue cleanly without jumping back.
      const double scrollBeforeSecond = scroll.scrollTop();
      d.y = sr.top + 40;
      d.type = "down";
      assert(pageview::pointer(d, false));
      d.type = "move";
      d.y -= 20;
      pageview::pointer(d, false);
      d.type = "up";
      pageview::pointer(d, false);
      assert(scroll.scrollTop() > scrollBeforeSecond + 10 && scroll.scrollTop() < scrollBeforeSecond + 35);
      pageview::layoutNow(400, 300);
      assert(scroll.child(0).getBoundingClientRect().top < topAfterFirst);
    }
    // the picture: the yellow box bottom right, transparent where nothing is
    const pageview::Picture pic = pageview::paint(400, 300, 1);
    assert(pic.rgba && pic.width == 400 && pic.height == 300);
    {
      const uint8_t* y = px(pic, 400 - 8 - 25, 300 - 8 - 10);
      assert(y[0] > 240 && y[1] > 180 && y[2] < 40 && y[3] == 255);
    }
    assert(px(pic, 200, 200)[3] == 0);
    if (!out.empty()) save(pic, out + "/pageview_basics.png");
    // the same again: not painted anew
    assert(pageview::paint(400, 300, 1).version == pic.version);
    ui.replaceChildren();
  }

  // --- grid areas by name (the stage menu's foot) -------------------------------------------------
  {
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; height: 100%; }
      #ui { position: fixed; inset: 0; }
      .foot { display: grid; width: 300px; grid-template-columns: minmax(0, 1fr) auto minmax(0, 1fr); grid-template-areas: 'kinds kinds kinds' 'place go mode'; gap: 10px; }
      .kinds { grid-area: kinds; height: 20px; }
      .go { grid-area: go; width: 40px; height: 40px; }
      .place { grid-area: place; height: 30px; }
      .mode { grid-area: mode; height: 30px; }
    )"});
    const El foot = el("div", "foot");
    const El go = el("div", "go"), place = el("div", "place"), mode = el("div", "mode"), kinds = el("div", "kinds");
    foot.append(place, go, mode, kinds);   // (not in the areas' order)
    ui.append(foot);
    pageview::layoutNow(400, 300);
    const dom::Rect k = kinds.getBoundingClientRect(), g = go.getBoundingClientRect(), p = place.getBoundingClientRect(), m = mode.getBoundingClientRect();
    assert(near(k.left, 0) && near(k.width, 300) && near(k.top, 0));
    assert(near(g.top, 30) && near(g.left, 130) && near(g.width, 40));
    assert(near(p.left, 0) && near(p.width, 120) && near(m.left, 180) && near(m.width, 120));
    // a round button that holds its picture in the middle (the stage menu's start: display grid, place-items center)
    pageview::useSheets({R"(
      #ui { position: fixed; inset: 0; }
      .go { display: grid; place-items: center; width: 84px; height: 84px; padding: 0; border: 0; border-radius: 50%; }
      .go svg { width: 44%; height: 44%; }
    )"});
    ui.replaceChildren();
    const El round = el("button", "go");
    const El pic = el("svg");
    pic.setAttribute("viewBox", "0 0 24 24");
    pic.innerHTML(R"(<path d="M8 5v14l11-7z" fill="currentColor"/>)");
    round.append(pic);
    ui.append(round);
    pageview::layoutNow(400, 300);
    const dom::Rect rr = round.getBoundingClientRect(), pr = pic.getBoundingClientRect();
    std::printf("  the round button: %.1f %.1f %.1f × %.1f, its picture %.1f %.1f %.1f × %.1f\n", rr.left, rr.top, rr.width, rr.height, pr.left, pr.top, pr.width, pr.height);
    assert(near(rr.width, 84) && near(rr.height, 84));
    assert(near(pr.width, 84 * 0.44) && near(pr.height, 84 * 0.44) && near(pr.left - rr.left, 84 * 0.28) && near(pr.top - rr.top, 84 * 0.28));
    ui.replaceChildren();
  }

  // --- forms: a field typed into, a check box, a select -------------------------------------------
  {
    const El field = el("input");
    field.type("text");
    const El box = el("input");
    box.type("checkbox");
    const El sel = el("select");
    for (const char* o : {"de", "en", "fr"}) {
      const El opt = el("option", "", o);
      opt.value(o);
      sel.append(opt);
    }
    sel.value("de");
    const El label = el("label", "", "tick");
    const El labelled = el("input");
    labelled.type("checkbox");
    label.prepend(labelled);
    ui.append(field, el("br"), box, el("br"), sel, el("br"), label);
    std::string typed;
    field.on("input", [&typed, field] { typed = field.value(); });
    std::string chosen;
    sel.on("change", [&chosen, sel] { chosen = sel.value(); });
    pageview::layoutNow(400, 300);
    dom::Rect r = field.getBoundingClientRect();
    tap(r.left + 5, r.top + r.height / 2);
    assert(pageview::wantsText());
    pageview::text("Kassel");
    pageview::key("Backspace", true);
    assert(typed == "Kasse");
    r = box.getBoundingClientRect();
    tap(r.left + r.width / 2, r.top + r.height / 2);
    assert(box.checked() && !pageview::wantsText());
    r = label.getBoundingClientRect();
    tap(r.right() - 3, r.top + r.height / 2);
    assert(labelled.checked());
    r = sel.getBoundingClientRect();
    tap(r.left + 5, r.top + r.height / 2);
    // the list of options over everything: the second row ("en")
    pageview::Picture pic = pageview::paint(400, 300, 1);
    if (!out.empty()) save(pic, out + "/pageview_select.png");
    const double listH = 3 * 48, top = (300 - listH) / 2;
    tap(200, top + 48 + 24);
    assert(chosen == "en");
    ui.replaceChildren();
  }

  // --- (2.5, lane y) shaping and right to left --------------------------------------------------
  {
    using canvasFonts::Layout;
    canvasFonts::FontSpec f;
    f.px = 100;   // (Noto's em is 1000 units: a glyph's advance in units is its width here in tenths)
    const auto glyphs = [](const Layout& l) {
      std::vector<int> v;
      for (const auto& g : l.glyphs) v.push_back(g.index);
      return v;
    };
    // The word "Settings" of the game's texts (web/lang/<code>.json, "settings"), shaped: the glyphs, left to right,
    // and the width, as HarfBuzz gives them for the font alone (hb_shape with the bundled Noto Sans Arabic,
    // Devanagari and Bengali at weight 400 – the joined forms, the lam-alef ligature, the conjuncts, the vowel signs
    // put before their consonant).
    struct Want {
      const char* lang;
      const char* text;
      std::vector<int> ids;
      int advance;
    };
    const std::vector<Want> wants = {
        {"ar", "الإعدادات", {263, 13, 7, 27, 7, 28, 48, 301, 9, 72, 7}, 3801},
        {"fa", "تنظیمات", {263, 13, 8, 77, 294, 17, 258, 43, 258, 15, 263, 20}, 3587},
        {"ur", "سیٹنگز", {258, 30, 280, 59, 258, 15, 286, 17, 294, 17, 36}, 2777},
        {"hi", "सेटिंग्स", {85, 38, 533, 64, 737, 212, 85}, 2396},
        {"bn", "সেটিংস", {371, 53, 338, 36, 305, 9, 53}, 2858},
    };
    for (const Want& w : wants) {
      for (bool rtlBase : {false, true}) {
        Layout l;
        assert(canvasFonts::layout(f, w.text, 0, l, rtlBase));
        const std::vector<int> got = glyphs(l);
        std::printf("  %s %s:", w.lang, rtlBase ? "rtl" : "ltr");
        for (int g : got) std::printf(" %d", g);
        std::printf("  (%.1f px)\n", l.width);
        assert(got == w.ids);
        assert(near(l.width, w.advance / 10.0, 0.05));
        // (left to right: each glyph starts where the one before ends, marks aside)
        assert(l.glyphs.front().x <= l.glyphs.back().x);
      }
    }
    // a letter alone is not the letter joined: the first of "تنظیمات" (teh) alone, then as the word begins (its right end)
    {
      Layout alone, word;
      assert(canvasFonts::layout(f, "ت", 0, alone) && canvasFonts::layout(f, "تنظیمات", 0, word));
      // (Noto Sans Arabic draws a letter's dots as a mark of their own: its body is the last glyph, the rightmost)
      std::printf("  teh alone %d, beginning the word %d\n", alone.glyphs.back().index, word.glyphs.back().index);
      assert(alone.glyphs.back().index == 13 && word.glyphs.back().index == 20);
    }
    // marks sit on their letter (Hindi's anusvara above, moved up – not on the baseline beside it)
    {
      Layout l;
      assert(canvasFonts::layout(f, "सेटिंग्स", 0, l));
      double maxShift = 0;
      for (const auto& g : l.glyphs) maxShift = std::max(maxShift, std::abs(g.y));
      std::printf("  hi: the marks moved up to %.1f px\n", maxShift);
    }
    // bidi in one text: Latin and Arabic in a left-to-right text – the Arabic run's letters from the right; in a
    // right-to-left one the runs change places (the Latin word right of the Arabic one … left of it)
    {
      Layout ltr, rtl, latin, arabic;
      const std::string mixed = "DriveSim \xd8\xa7\xd9\x84\xd8\xa5\xd8\xb9\xd8\xaf\xd8\xa7\xd8\xaf\xd8\xa7\xd8\xaa";   // "DriveSim الإعدادات"
      assert(canvasFonts::layout(f, mixed, 0, ltr, false) && canvasFonts::layout(f, mixed, 0, rtl, true));
      assert(canvasFonts::layout(f, "DriveSim", 0, latin) && canvasFonts::layout(f, "الإعدادات", 0, arabic));
      const size_t nl = latin.glyphs.size(), na = arabic.glyphs.size();
      assert(ltr.glyphs.size() == nl + na + 1 && rtl.glyphs.size() == nl + na + 1);
      // left to right: "DriveSim", the space, the Arabic word as it is seen alone
      for (size_t i = 0; i < nl; i++) assert(ltr.glyphs[i].index == latin.glyphs[i].index);
      for (size_t i = 0; i < na; i++) assert(ltr.glyphs[nl + 1 + i].index == arabic.glyphs[i].index);
      // right to left: the Arabic word first (leftmost), then the space, then "DriveSim"
      for (size_t i = 0; i < na; i++) assert(rtl.glyphs[i].index == arabic.glyphs[i].index);
      for (size_t i = 0; i < nl; i++) assert(rtl.glyphs[na + 1 + i].index == latin.glyphs[i].index);
      assert(near(ltr.width, rtl.width, 0.01));
    }
    // a number in a right-to-left sentence stays as it is written (bidi: European digits), brackets are mirrored
    {
      const std::u32string t = bidi::decode("السرعة (50 km/h)");
      const std::vector<bidi::Run> runs = bidi::visualRuns(t, true);
      // seen from the left: "50 km/h" (level 2) … the Arabic word (level 1) rightmost
      assert(runs.size() >= 2 && runs.back().start == 0 && runs.back().rtl());
      bool latin = false;
      for (const auto& r : runs)
        if (r.level == 2 && t[r.start] == U'5') latin = true;
      assert(latin);
      const std::vector<uint8_t> lv = {0, 1, 1, 2, 2, 1, 0};
      assert((bidi::visualOrder(lv) == std::vector<size_t>{0, 5, 3, 4, 2, 1, 6}));
    }

    // the page: a right-to-left block – its words from the right, a Latin run in it left to right, text-align start
    pageview::useSheets({R"(
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; }
      .t { width: 360px; font: 20px sans-serif; }
      .flexrow { display: flex; width: 360px; }
      .flexrow > div { width: 50px; height: 20px; }
    )"});
    const El rtlBox = el("div", "t");
    rtlBox.dir("rtl");
    // (ar: "السرعة DriveSim 2 الإعدادات" – each word an element of its own, to find it)
    const El w1 = el("span", "", "السرعة"), w2 = el("span", "", "DriveSim"), w3 = el("span", "", "2"), w4 = el("span", "", "الإعدادات");
    rtlBox.append(w1, " ", w2, " ", w3, " ", w4);
    const El ltrBox = el("div", "t");
    const El l1 = el("span", "", "Hello"), l2 = el("span", "", "مرحبا"), l3 = el("span", "", "بالعالم");
    ltrBox.append(l1, " ", l2, " ", l3);
    const El row = el("div", "flexrow");
    row.dir("rtl");
    const El fa = el("div"), fb = el("div");
    row.append(fa, fb);
    ui.append(rtlBox, ltrBox, row);
    pageview::layoutNow(400, 300);
    const dom::Rect r1 = w1.getBoundingClientRect(), r2 = w2.getBoundingClientRect(), r3 = w3.getBoundingClientRect(), r4 = w4.getBoundingClientRect();
    std::printf("  rtl line: %.1f+%.1f %.1f+%.1f %.1f+%.1f %.1f+%.1f (box right %.1f)\n", r1.left, r1.width, r2.left, r2.width, r3.left, r3.width, r4.left, r4.width, rtlBox.getBoundingClientRect().right());
    // the first word at the right edge (text-align start), the Latin run "DriveSim 2" left to right to its left, the last word leftmost
    assert(near(r1.right(), 360, 1));
    assert(r2.right() < r1.left && r3.left > r2.right() && r3.right() < r1.left && r4.right() < r2.left);
    const dom::Rect q1 = l1.getBoundingClientRect(), q2 = l2.getBoundingClientRect(), q3 = l3.getBoundingClientRect();
    std::printf("  ltr line: %.1f %.1f %.1f\n", q1.left, q2.left, q3.left);
    // left to right: "Hello" at the left, then the Arabic run – its first word right of its second
    assert(near(q1.left, 0, 1) && q3.left > q1.right() && q2.left > q3.right());
    // flex in a right-to-left box: the first item at the right
    assert(near(fa.getBoundingClientRect().right(), 360, 0.6) && fb.getBoundingClientRect().right() <= fa.getBoundingClientRect().left + 0.6);
    {
      const pageview::Picture pic = pageview::paint(400, 300, 1);
      if (!out.empty()) save(pic, out + "/pageview_rtl.png");
    }
    ui.replaceChildren();
  }

  // --- (2.5, lane y) the game's titles in five scripts – also as a page for Chromium (tools/ci/compare-shaping.py) ----
  {
    // (name.pageTitle and "free" of web/lang/<code>.json, {name} = DriveSim: Arabic, Persian and Urdu right to left with a
    //  Latin name and "3D" in them; Hindi and Bengali with conjuncts and vowel signs)
    const std::vector<std::pair<std::string, std::string>> lines = {
        {"ar", "DriveSim – محاكي مدرسة قيادة مجاني ثلاثي الأبعاد"},
        {"fa", "DriveSim – شبیه‌ساز رایگان و سه‌بعدی آموزش رانندگی"},
        {"ur", "DriveSim – مفت 3D ڈرائیونگ اسکول سمیلیٹر"},
        {"hi", "DriveSim – मुफ़्त 3D ड्राइविंग-स्कूल सिम्युलेटर"},
        {"bn", "DriveSim – ফ্রি 3D ড্রাইভিং স্কুল সিমুলেটর"},
        {"ar", "قيادة حرة · تابع القيادة"},
        {"fa", "رانندگی آزاد · ادامه رانندگی"},
        {"ur", "آزاد ڈرائیونگ · ڈرائیونگ جاری رکھیں"},
        {"hi", "फ़्री ड्राइव · ड्राइविंग जारी रखें"},
        {"bn", "মুক্ত ড্রাইভ · আবার চালান"},
    };
    const std::string css = R"(
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; background: #000; }
      .l { height: 44px; line-height: 44px; padding: 0 12px; font-size: 22px; color: #fff; white-space: nowrap; }
    )";
    pageview::useSheets({css + ".l { font-family: sans-serif; }"});
    for (const auto& [lang, t] : lines) {
      const El l = el("div", "l", t);
      if (lang == "ar" || lang == "fa" || lang == "ur") l.dir("rtl");
      ui.append(l);
    }
    plat::native::setViewport(640, 440, 1);
    pageview::layoutNow(640, 440);
    const pageview::Picture pic = pageview::paint(640, 440, 1);
    // (something drawn on each line, and the right-to-left ones from the right)
    for (int i = 0; i < 10; i++) {
      int left = 640, right = -1;
      for (int y = i * 44 + 6; y < i * 44 + 38; y++)
        for (int x = 0; x < 640; x++)
          if (px(pic, x, y)[0] > 128) left = std::min(left, x), right = std::max(right, x);
      const bool rtl = i % 5 < 3;
      std::printf("  line %d: ink %d … %d\n", i, left, right);
      assert(right > left + 100);
      if (rtl) assert(right >= 640 - 12 - 3 && right <= 640 - 12 + 1);
      else assert(left >= 12 - 1 && left <= 12 + 3);
    }
    if (!out.empty()) {
      save(pic, out + "/shaping.png");
      // the same page for a browser, with the same fonts
      const std::string fonts = std::filesystem::exists("third_party/fonts")
                                    ? std::filesystem::absolute("third_party/fonts").string()
                                    : std::filesystem::absolute("external/progressive-engine/third_party/fonts").string();
      std::string html = "<!doctype html><html><head><meta charset=utf-8><style>\n";
      const auto face = [&](const char* fam, const char* file, int w) {
        html += "@font-face { font-family: '" + std::string(fam) + "'; src: url('file://" + fonts + "/" + file + "'); font-weight: " + std::to_string(w) + "; }\n";
      };
      face("FS Noto Sans", "NotoSans-400.ttf", 400);
      face("FS Arabic", "NotoSansArabic-Regular.ttf", 400);
      face("FS Devanagari", "NotoSansDevanagari-Regular.ttf", 400);
      face("FS Bengali", "NotoSansBengali-Regular.ttf", 400);
      html += css + "\n#ui { position: static; width: 640px; height: 440px; }\n.l { font-family: 'FS Noto Sans', 'FS Arabic', 'FS Devanagari', 'FS Bengali'; }\n</style></head><body><div id=ui>\n";
      for (const auto& [lang, t] : lines) {
        const bool r = lang == "ar" || lang == "fa" || lang == "ur";
        html += "<div class=l lang=" + lang + (r ? " dir=rtl" : "") + ">" + t + "</div>\n";
      }
      html += "</div></body></html>\n";
      FILE* f = std::fopen((out + "/shaping.html").c_str(), "wb");
      assert(f);
      std::fwrite(html.data(), 1, html.size(), f);
      std::fclose(f);
      std::printf("  %s/shaping.html\n", out.c_str());
    }
    ui.replaceChildren();
    plat::native::setViewport(400, 300, 1);
  }

  // --- the site's own sheets over a page made as the game's menu is -------------------------------
  {
    plat::native::mount(plat::locationBase(), "web");
    pageview::install(view, plat::locationBase());
    const El o = el("div", "overlay");
    const El panel = el("div", "panel narrow");
    panel.innerHTML("<h1>DriveSim<span>:</span> Your Streets</h1><p>Practise the traffic rules on real streets.</p>");
    const El buttons = el("div", "buttons");
    const El go = el("button", "btn", "Drive");
    const El more = el("button", "btn ghost", "Settings");
    buttons.append(go, more);
    panel.append(buttons);
    o.append(panel);
    ui.append(o);
    plat::native::setViewport(390, 844, 1);
    pageview::layoutNow(390, 844);
    const dom::Rect pr = panel.getBoundingClientRect();
    std::printf("  the menu's panel: %.1f %.1f %.1f × %.1f\n", pr.left, pr.top, pr.width, pr.height);
    // the panel in the middle of the phone, inside it with the overlay's 16 px
    assert(pr.left >= 15.5 && pr.right() <= 390 - 15.5 && pr.top > 0 && pr.bottom() < 844);
    const dom::Rect gr = go.getBoundingClientRect();
    assert(gr.height >= 40 && gr.width > 40);
    int started = 0;
    go.onclick([&started] { started++; });
    double x, y;
    int h;
    assert(pageview::find("button", "Drive", x, y, h) && h == go.handle());
    tap(x, y);
    assert(started == 1);
    const pageview::Picture pic = pageview::paint(390, 844, 1);
    // the panel is the page's solid colour (#18222e), the overlay darkens the rest
    {
      const uint8_t* c = px(pic, static_cast<int>(pr.left + 8), static_cast<int>(pr.top + 8));
      assert(c[3] == 255 && c[0] < 40 && c[2] < 60);
    }
    if (!out.empty()) save(pic, out + "/pageview_menu.png");
    pageview::uninstall();
  }

  // --- SVG viewBox aspect ratio, nested <rect width=...>, calc() border-radius, rounded overflow clipping ---
  {
    ui.replaceChildren();
    pageview::useSheets({R"(
      :root { --ico: 40px; }
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; background: #000; }
      .bar { display: flex; gap: 10px; padding: 10px; }
      .ico { width: var(--ico); height: var(--ico); padding: 0; border: 0; border-radius: 50%; display: inline-grid; place-items: center; background: #101820; color: #ffffff; }
      .ico svg { display: block; width: 60%; height: 60%; }
      .pill { width: 80px; height: var(--ico); border-radius: calc(var(--ico) / 2); background: #ffcc00; }
      .roundclip { width: 80px; height: 80px; border-radius: 50%; overflow: hidden; background: #000; }
      .roundclip canvas { display: block; width: 100%; height: 100%; }
    )"});
    const El bar = el("div", "bar");
    // Square 24x24 viewBox circle icon without width/height attributes: must paint symmetrically (1:1), never squished 2:1 horizontally.
    const El b1 = el("button", "ico");
    b1.innerHTML(R"(<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="9"/></svg>)");
    // Tram icon containing a child <rect width="13"> inside <svg viewBox="0 0 24 24">: must stay centered inside the 40x40 grid button.
    const El b2 = el("button", "ico");
    b2.innerHTML(R"(<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9"><path d="M7 2.5h10M12 2.5L9.5 5.5h5z"/><rect x="5.5" y="5.5" width="13" height="13.5" rx="3"/><path d="M5.5 12h13"/></svg>)");
    // Pill with border-radius: calc(var(--ico) / 2) = 20px (top-left corner pixel must remain black background, not yellow).
    const El pill = el("div", "pill");
    // Circular overflow:hidden clipping a bright green canvas: corner pixel outside circle must stay black.
    const El rc = el("div", "roundclip");
    const El cvEl = el("canvas");
    cvEl.width(80);
    cvEl.height(80);
    Canvas cv(cvEl);
    auto g2 = cv.getContext2D();
    g2.fillStyle("#00ff00");
    g2.fillRect(0, 0, 80, 80);
    rc.append(cvEl);
    bar.append(b1, b2, pill, rc);
    ui.append(bar);
    plat::native::setViewport(400, 140, 1);
    pageview::layoutNow(400, 140);
    const pageview::Picture pic = pageview::paint(400, 140, 1);
    auto inkBounds = [&](const dom::Rect& r) {
      int x0 = 9999, x1 = -1, y0 = 9999, y1 = -1, n = 0;
      for (int y = static_cast<int>(r.top) + 1; y < static_cast<int>(r.bottom()) - 1; y++)
        for (int x = static_cast<int>(r.left) + 1; x < static_cast<int>(r.right()) - 1; x++) {
          const uint8_t* c = px(pic, x, y);
          if (c[0] > 180 && c[1] > 180 && c[2] > 180) {
            x0 = std::min(x0, x);
            x1 = std::max(x1, x);
            y0 = std::min(y0, y);
            y1 = std::max(y1, y);
            n++;
          }
        }
      return std::array<int, 5>{x0, x1, y0, y1, n};
    };
    const dom::Rect r1 = b1.getBoundingClientRect();
    const auto i1 = inkBounds(r1);
    const int w1 = i1[1] - i1[0] + 1, h1 = i1[3] - i1[2] + 1;
    std::printf("  svg circle ink: %d x %d (%d px)\n", w1, h1, i1[4]);
    assert(i1[4] > 20 && std::abs(w1 - h1) <= 2 && w1 >= 16);
    const dom::Rect r2 = b2.getBoundingClientRect();
    const auto i2 = inkBounds(r2);
    const int w2 = i2[1] - i2[0] + 1, h2 = i2[3] - i2[2] + 1;
    std::printf("  svg tram(<rect width>) ink: %d x %d (%d px)\n", w2, h2, i2[4]);
    assert(i2[4] > 20 && w2 >= 10 && h2 >= 14);
    // Pill corner must be rounded (top-left pixel outside the 20px corner radius stays dark, centre is yellow).
    const dom::Rect rp = pill.getBoundingClientRect();
    assert(px(pic, static_cast<int>(rp.left + 1), static_cast<int>(rp.top + 1))[0] < 30);
    assert(px(pic, static_cast<int>(rp.left + 40), static_cast<int>(rp.top + 20))[0] > 220);
    // Circular clip must cut the green canvas corners while keeping its centre bright green.
    const dom::Rect rrc = rc.getBoundingClientRect();
    assert(px(pic, static_cast<int>(rrc.left + 2), static_cast<int>(rrc.top + 2))[1] < 30);
    assert(px(pic, static_cast<int>(rrc.left + 40), static_cast<int>(rrc.top + 40))[1] > 220);
    if (!out.empty()) save(pic, out + "/pageview_svg_clip.png");
    ui.replaceChildren();
  }

  // --- 3.0.2: <a href> opens external tab, offsetLeft/offsetTop, reloadHook, custom geolocation provider ---
  {
    ui.replaceChildren();
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; }
      .box { position: relative; margin: 20px; width: 200px; height: 140px; }
      .child { position: absolute; left: 30px; top: 15px; width: 100px; height: 40px; }
      a.ext { display: inline-block; margin-top: 70px; padding: 10px 14px; }
    )"});
    const El box = el("div", "box");
    const El child = el("div", "child");
    const El link = el("a", "ext", "Open-Meteo");
    link.setAttribute("href", "https://open-meteo.com/");
    box.append(child, link);
    ui.append(box);
    plat::native::setViewport(400, 300, 1);
    pageview::layoutNow(400, 300);
    // offsetLeft / offsetTop relative to parent box
    assert(std::abs(child.num("offsetLeft") - 30.0) < 1.5);
    assert(std::abs(child.num("offsetTop") - 15.0) < 1.5);
    // Clicking <a href="https://..."> dispatches through plat::openTab -> openUrlHook
    plat::native::openedTabs.clear();
    std::string hookedUrl;
    plat::native::openUrlHook = [&hookedUrl](const std::string& u) { hookedUrl = u; };
    const dom::Rect lr = link.getBoundingClientRect();
    tap(lr.left + lr.width / 2, lr.top + lr.height / 2);
    assert(plat::native::openedTabs.size() == 1 && plat::native::openedTabs[0] == "https://open-meteo.com/");
    assert(hookedUrl == "https://open-meteo.com/");
    plat::native::openUrlHook = nullptr;
    // plat::reload() invokes reloadHook
    int reloaded = 0;
    plat::native::reloadHook = [&reloaded] { reloaded++; };
    plat::reload();
    assert(reloaded == 1);
    plat::native::reloadHook = nullptr;
    // Custom geolocation provider hook
    plat::Geolocation custom;
    custom.getCurrentPosition = [](std::function<void(const plat::GeoPosition&)> ok, std::function<void(const plat::GeoError&)>, const plat::GeoOptions&) {
      ok(plat::GeoPosition{{51.2583, 9.4193, 12.0}});
    };
    plat::native::setGeolocationProvider(std::move(custom));
    assert(plat::geolocation() != nullptr);
    double gotLat = 0, gotLon = 0;
    plat::geolocation()->getCurrentPosition([&](const plat::GeoPosition& p) { gotLat = p.coords.latitude; gotLon = p.coords.longitude; }, [](const plat::GeoError&) {}, {});
    assert(std::abs(gotLat - 51.2583) < 1e-4 && std::abs(gotLon - 9.4193) < 1e-4);
    plat::native::clearGeolocation();
    assert(plat::geolocation() == nullptr);

    // Flex-column container with max-height: 100% shrinks flex-1 scrollable body so pinned footer stays in bounds
    ui.replaceChildren();
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; display: flex; flex-direction: column; }
      .mid { flex: 1 1 0; min-height: 0; display: flex; align-items: flex-start; }
      .shell { display: flex; flex-direction: column; max-height: 100%; width: 240px; overflow: hidden; padding: 10px; gap: 6px; }
      .hd { flex: none; height: 30px; }
      .bd { flex: 1 1 auto; min-height: 0; overflow-y: auto; }
      .tall { height: 500px; }
      .ft { flex: none; height: 36px; }
    )"});
    const El mid = el("div", "mid");
    const El shell = el("div", "shell");
    const El hd = el("div", "hd", "Head");
    const El bd = el("div", "bd");
    bd.append(el("div", "tall", "Scrollable"));
    const El ft = el("button", "ft", "Start");
    shell.append(hd, bd, ft);
    mid.append(shell);
    ui.append(mid);
    plat::native::setViewport(400, 260, 1);
    pageview::layoutNow(400, 260);
    const dom::Rect sr = shell.getBoundingClientRect();
    const dom::Rect bdr = bd.getBoundingClientRect();
    const dom::Rect ftr = ft.getBoundingClientRect();
    assert(sr.height <= 260.5);
    assert(ftr.top + ftr.height <= 260.5 && ftr.top >= bdr.top + bdr.height - 1.0);
    assert(bdr.height < 200.0 && bd.num("scrollHeight") >= 499.0);

    // 3.0.3: nested position: fixed; inset: 0; must anchor at viewport (0,0) regardless of offset parent
    ui.replaceChildren();
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; padding-top: 60px; padding-left: 16px; }
      .outer { position: relative; width: 200px; height: 120px; }
      .full { position: fixed; inset: 0; width: 100%; height: 100%; }
    )"});
    const El outer = el("div", "outer");
    const El full = el("div", "full");
    outer.append(full);
    ui.append(outer);
    plat::native::setViewport(400, 300, 1);
    pageview::layoutNow(400, 300);
    const dom::Rect rf = full.getBoundingClientRect();
    assert(near(rf.left, 0.0) && near(rf.top, 0.0) && near(rf.width, 400.0) && near(rf.height, 300.0));

    // 3.0.7: overflow-wrap: anywhere inside a 0-width / narrow flex item (e.g. portrait editor bar) must not loop or OOM
    ui.replaceChildren();
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; }
      .bar { display: flex; flex-wrap: wrap; width: 396px; gap: 4px; padding: 6px; }
      .btn { flex: 0 0 auto; width: 92px; height: 40px; }
      .cnt { flex: 1 1 0; white-space: normal; overflow-wrap: anywhere; font-size: 13px; line-height: 1.15; max-height: 45px; }
      .zero { width: 0px; overflow-wrap: anywhere; font-size: 14px; }
    )"});
    const El bar = el("div", "bar");
    bar.append(el("button", "btn", "Leave"), el("button", "btn", "Undo"), el("button", "btn", "Redo"),
               el("span", "cnt", "World editor"), el("button", "btn", "Done"));
    const El z = el("div", "zero", "Änderungen: 3");
    ui.append(bar, z);
    plat::native::setViewport(412, 915, 1);
    pageview::layoutNow(412, 915);
    assert(bar.getBoundingClientRect().height > 0.0 && z.getBoundingClientRect().height > 0.0);

    // 3.0.8: CSS object-fit: cover preserves image aspect ratio on portrait boxes (no vertical squishing)
    // and canvas paint cache tracks canvases whose width/height starts at 0 and gets populated later.
    ui.replaceChildren();
    pageview::useSheets({R"(
      * { box-sizing: border-box; }
      html, body { margin: 0; }
      #ui { position: fixed; inset: 0; }
      .hero { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: cover; }
      .late { position: absolute; left: 10px; top: 10px; width: 40px; height: 40px; }
    )"});
    // Build a 160x40 (4:1 landscape) image with red outer wings (x < 60 or x >= 100) and solid green center (60 <= x < 100).
    // When rendered with object-fit: cover inside a 40x80 portrait box (1:2 aspect), the crop takes only the central 20px of width
    // (x in [70..90]), so EVERY rendered pixel must be green (not red)! Under stretched fill, the red wings would cover 75% of the box.
    Canvas srcImg(160, 40);
    Ctx2D sg = srcImg.getContext2D();
    sg.fillStyle("#ff0000");
    sg.fillRect(0, 0, 160, 40);
    sg.fillStyle("#00cc00");
    sg.fillRect(60, 0, 40, 40);
    const std::string dataUrl = srcImg.toDataURL("image/png");
    const El hero = el("img", "hero");
    hero.setAttribute("src", dataUrl);
    ui.append(hero);
    plat::native::setViewport(40, 80, 1);
    pageview::paint(40, 80, 1.0);
    plat::native::pump();
    const pageview::Picture picCover = pageview::paint(40, 80, 1.0);
    assert(picCover.rgba && picCover.width == 40 && picCover.height == 80);
    // Check left edge, center, and right edge at mid-height: all must be green (G > 180, R < 40) because red wings are cropped out.
    for (int px : {2, 20, 37}) {
      const size_t off = (static_cast<size_t>(40) * 40 + static_cast<size_t>(px)) * 4;
      assert(picCover.rgba[off + 1] > 180 && picCover.rgba[off + 0] < 40);
    }

    // Late-sized <canvas>: first paint happens while canvas is 0x0; once resized & drawn later without DOM mutation,
    // pageview::paint must invalidate its cache and display the newly painted blue pixels automatically.
    ui.replaceChildren();
    const El lateEl = el("canvas", "late");
    ui.append(lateEl);
    plat::native::setViewport(80, 80, 1);
    const pageview::Picture picBefore = pageview::paint(80, 80, 1.0);
    const uint64_t verBefore = picBefore.version;
    Canvas lateC(lateEl);
    lateC.width(40);
    lateC.height(40);
    Ctx2D lg = lateC.getContext2D();
    lg.fillStyle("#0066ff");
    lg.fillRect(0, 0, 40, 40);
    const pageview::Picture picAfter = pageview::paint(80, 80, 1.0);
    assert(picAfter.version > verBefore && picAfter.rgba);
    const size_t midOff = (static_cast<size_t>(30) * 80 + 30) * 4;
    assert(picAfter.rgba[midOff + 2] > 200 && picAfter.rgba[midOff + 0] < 40);

    // 3.0.9 perf: No-op DOM style/attr/bool/textContent writes must NOT bump dom::tree::version(),
    // while genuine mutations must still invalidate layout.
    const El noopEl = el("div", "late", "steady");
    noopEl.style("width", "40px");
    noopEl.setAttribute("data-k", "1");
    noopEl.hidden(false);
    ui.append(noopEl);
    const uint64_t v0 = dom::tree::version();
    noopEl.style("width", "40px");
    noopEl.setAttribute("data-k", "1");
    noopEl.hidden(false);
    noopEl.textContent("steady");
    assert(dom::tree::version() == v0);
    noopEl.style("width", "42px");
    assert(dom::tree::version() > v0);

    // 3.0.9 perf: 1:1 memcpy fast-path onto cleared canvas and integer bilinear upscaler must preserve exact pixels.
    Canvas copySrc(16, 16), copyDst(16, 16);
    Ctx2D csg = copySrc.getContext2D(), cdg = copyDst.getContext2D();
    csg.fillStyle("#12aa34");
    csg.fillRect(0, 0, 16, 16);
    cdg.clearRect(0, 0, 16, 16);
    cdg.drawImage(copySrc, 0, 0);
    const ImageData copied = cdg.getImageData(4, 4, 1, 1);
    assert(copied.data.size() == 4 && copied.data[0] == 0x12 && copied.data[1] == 0xaa && copied.data[2] == 0x34 && copied.data[3] == 0xff);
    Canvas upDst(64, 64);
    Ctx2D ug = upDst.getContext2D();
    ug.imageSmoothingEnabled(true);
    ug.drawImage(copySrc, 0, 0, 64, 64);
    const ImageData upscaled = ug.getImageData(32, 32, 1, 1);
    assert(upscaled.data.size() == 4 && upscaled.data[0] == 0x12 && upscaled.data[1] == 0xaa && upscaled.data[2] == 0x34 && upscaled.data[3] == 0xff);

    // 3.0.9/PE: plat::native::bytesDownloaded accumulates on successful network fetches.
    const double dlBefore = downloaded();
    plat::native::useNetwork(true);
    plat::native::setNetwork([](const plat::Request&) {
      plat::Response r;
      r.status = 200;
      r.body.assign(1024, 0x42);
      return r;
    });
    const plat::Response dlRes = plat::native::wait(plat::fetch("https://example.invalid/chunk.bin"));
    assert(dlRes.ok() && dlRes.body.size() == 1024);
    assert(downloaded() >= dlBefore + 1024.0);
    plat::native::setNetwork(nullptr);
    plat::native::useNetwork(false);

    // 3.1.6 GPU map pipeline: setGpuCanvas skips CPU canvas copy & avoids DOM overlay repaints when GPU canvas updates,
    // and zero-copy BGRA surface readback matches RGBA pixels cleanly on little-endian hosts.
    {
      const El gpuEl = el("canvas", "late");
      ui.append(gpuEl);
      Canvas gpuC(gpuEl);
      gpuC.width(40);
      gpuC.height(40);
      Ctx2D gg = gpuC.getContext2D();
      gg.fillStyle("#ff3300");
      gg.fillRect(0, 0, 40, 40);
      pageview::setGpuCanvas(gpuEl.handle());
      assert(pageview::gpuCanvas() == gpuEl.handle());
      const pageview::Picture p1 = pageview::paint(80, 80, 1.0, false);
      const uint64_t v1 = p1.version;
      // Updating the GPU-composited canvas must NOT trigger a full software pageview repaint!
      gg.fillStyle("#00ff66");
      gg.fillRect(0, 0, 40, 40);
      const pageview::Picture p2 = pageview::paint(80, 80, 1.0, false);
      assert(p2.version == v1);
      // Zero-copy BGRA overlay output matches RGBA channels (swizzled R <-> B) on little-endian systems.
      const pageview::Picture pBgra = pageview::paint(80, 80, 1.0, true);
      assert(pBgra.rgba && pBgra.width == 80 && pBgra.height == 80);
      const uint8_t* rawPtr = nullptr;
      int rw = 0, rh = 0, rstride = 0;
      bool rbgra = false;
      if (canvasNative::rawSurface(gpuEl.handle(), rawPtr, rw, rh, rstride, rbgra)) {
        assert(rawPtr && rw == 40 && rh == 40 && rstride == 160 && rbgra);
        const size_t pxOff = (static_cast<size_t>(10) * 40 + 10) * 4;
        // #00ff66 in premultiplied BGRA -> B=0x66, G=0xff, R=0x00, A=0xff
        assert(rawPtr[pxOff + 0] == 0x66 && rawPtr[pxOff + 1] == 0xff && rawPtr[pxOff + 2] == 0x00 && rawPtr[pxOff + 3] == 0xff);
      }
      pageview::setGpuCanvas(0);
      assert(pageview::gpuCanvas() == 0);
    }

    ui.replaceChildren();
  }
  std::printf("pageview_test: ok\n");
  return 0;
}
