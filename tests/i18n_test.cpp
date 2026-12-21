// SPDX-License-Identifier: AGPL-3.0-only
// LINK: i18n core platform
/**
 * The texts: every language is complete and well-formed, and the machinery
 * around them (fallback, placeholders, key names) works; the texts made ready
 * to be read out (units in words, the ordinals of the roundabout exits, symbols
 * and key codes gone, long texts in pieces).
 *
 * Mirrors the original's tests/i18n/i18n.test.ts and tests/i18n/speechtext.test.ts – the
 * same cases, the same texts – and its tools/i18n-check.ts, the checker of a translation,
 * which those tests run over every language (checkDict below: the same rules, the same
 * messages).  Here they run on the language files of web/lang, fetched through the native
 * host as the program fetches them, with the native host's Intl (platform/intl.h).
 *
 * Besides: what only the port has – the files against what was compiled in, the reader of
 * the files, the words of the learning modes, the citations, the native host's Intl.
 *
 *   tools/t.sh i18n_test
 *
 * And the comparison with the original itself, answer by answer (every text of every language
 * as tr() gives it, read out, cut into pieces; rules, citations, key names, quantities, the
 * words of the learning modes; the checker's findings) – see tools/i18n-export.mjs:
 *
 *   node tools/i18n-export.mjs --answers /tmp/i18n && tools/t.sh i18n_test --answers /tmp/i18n && diff -r /tmp/i18n/original /tmp/i18n/port
 */
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/js.h"
#include "i18n/builtin.h"
#include "i18n/exam/index.h"
#include "i18n/index.h"
#include "i18n/json.h"
#include "i18n/keys.h"
#include "i18n/speechtext.h"
#include "i18n/unicode.h"
#include "i18n/violations.h"
#include "platform/intl.h"
#include "platform/json.h"
#include "platform/native/native.h"
#include "platform/plat.h"

using namespace fs;
using i18n::decodeUtf8;
using i18n::encodeUtf8;

namespace {

// --- what a test says when it fails ------------------------------------------------------

[[noreturn]] void failed(const char* file, int line, const std::string& what) {
  std::fprintf(stderr, "%s:%d: %s\n", file, line, what.c_str());
  std::abort();
}
std::string note() { return ""; }
std::string note(const std::string& m) { return "\n  (" + m + ")"; }

#define OK(cond, ...) \
  do { \
    if (!(cond)) failed(__FILE__, __LINE__, std::string("not true: " #cond) + note(__VA_ARGS__)); \
  } while (0)
#define EQ(is, wanted, ...) \
  do { \
    const std::string is_ = (is); \
    const std::string wanted_ = (wanted); \
    if (is_ != wanted_) failed(__FILE__, __LINE__, std::string(#is) + "\n  is:     \"" + is_ + "\"\n  wanted: \"" + wanted_ + "\"" + note(__VA_ARGS__)); \
  } while (0)

// --- characters that cannot be seen, by their names -----------------------------------------

const std::string LRI = "\xe2\x81\xa6";    // U+2066 left-to-right isolate
const std::string PDI = "\xe2\x81\xa9";    // U+2069 pop directional isolate
const std::string NBSP = "\xc2\xa0";       // U+00A0 no-break space
const std::string RLM = "\xe2\x80\x8f";    // U+200F right-to-left mark
const std::string SECTION = "\xc2\xa7";    // U+00A7 §

bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }
bool anyOf(const std::string& s, const std::vector<std::pair<char32_t, char32_t>>& ranges) {
  for (char32_t c : decodeUtf8(s))
    for (const auto& [from, to] : ranges)
      if (c >= from && c <= to) return true;
  return false;
}
/** `s.slice(from, to)` (UTF-16 units; a negative `from` counts from the end) */
std::string slice16(const std::string& s, long from, long to = 1L << 30) {
  const std::u16string u = i18n::toUtf16(s);
  const long n = static_cast<long>(u.size());
  if (from < 0) from = std::max(0L, n + from);
  from = std::min(from, n);
  to = std::min(to, n);
  return to <= from ? "" : i18n::fromUtf16(std::u16string_view(u).substr(static_cast<size_t>(from), static_cast<size_t>(to - from)));
}

std::string readFile(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  OK(static_cast<bool>(f), path + " cannot be read (run the test in the folder of the repository)");
  std::ostringstream text;
  text << f.rdbuf();
  return text.str();
}

/** `await` */
template <class T>
T await(Task<T> task) {
  return plat::native::wait(std::move(task));
}

const Dict& en() { return *dictOf("en"); }
const std::string& enText(const std::string& key) {
  const std::string* text = en().find(key);
  OK(text != nullptr, key + " is not in English");
  return *text;
}

// ============================================================================================
// tools/i18n-check.ts: checks a translation against the English reference.
//
// A language is complete when it has exactly the keys of en.ts, every text
// keeps its {placeholders} and [[key]] tokens, the names and numbers that
// must not change are still there, and the short labels are short.
// See docs/TRANSLATING.md of the original.
// ============================================================================================

struct Report {
  std::vector<std::string> errors;
  std::vector<std::string> warnings;
};

/** Names that are the same in every language. */
const std::vector<std::string> KEEP = {
    "StVO", "§", "Baunatal", "Fahrsim", "DriveSim", "drivesim.org", "Panoramax", "KartaView", "Mapillary", "OpenStreetMap", "ODbL", "AGPL-3.0-only", "three.js", "MIT", "Wikimedia Commons", "CC BY-SA 4.0",
    "EXIF", "XMP", "GeoJSON", "JSON", "CSV", "JPEG", "PNG", "WebP", "WebGL 2", "▲", "▼", "⋯", "DGM1", "LoD2", "UrhG", "Marktplatz 5", "A 49", "Logitech", "Thrustmaster", "Fanatec",
    "RT", "LT", "RB/LB", "X/B", "Anlieger frei", "P·R·N·D", "360°", "IP", "Kassel", "CE", "BE", "C1E", "D1E", "C1", "D1", "A1", "A2", "AM", "DE",
};

/**
 * Longest text (in characters) that still fits where these keys are shown.  A key is one of
 * `keys` ("*" stands for \w+), or – `prefix` – begins with it; the first line that fits counts.
 */
struct Limit {
  std::vector<const char*> keys;
  bool prefix;
  size_t max;
};
const std::vector<Limit> MAX = {
    {{"tbGas", "tbBrake"}, false, 9},
    {{"limitNone", "walk"}, false, 14},
    {{"key."}, true, 12},
    {{"qLow", "qMedium", "qHigh", "mOff"}, false, 16},
    {{"kr."}, true, 26},
    {{"tb"}, true, 34},
    {{"start", "free", "exam", "settings", "controls", "about", "resume", "menu", "paused", "back", "result", "passed", "failed", "faults", "points", "distance", "duration", "hint",
      "minor", "major", "fail", "reality", "realityClose"},
     false, 34},
    {{"realityCopy", "realityCopied"}, false, 16},
    {{"mapTitle"}, false, 22},
    {{"viewChase", "viewCockpit", "enginePower", "startView", "mapPath", "mapClearPath", "logClear", "logTitle", "realityPlace", "mapTeleport", "endDrive", "mapCentre", "mapPlace"}, false, 36},
    {{"realityAerial"}, false, 44},
    {{"navLeft", "navRight", "navUturn", "navFollow", "navMotorway", "laneLeft", "laneRight", "routeDone"}, false, 60},
    {{"lesson.*.title"}, false, 60},
    {{"demo", "demoStart", "demoClear", "demoArrived", "demoStop", "demoTaken"}, false, 34},
    {{"demoAdd"}, false, 40},
    {{"demoRunning"}, false, 120},
    {{"demo.*"}, false, 96},
    {{"vehicle"}, false, 30},
    {{"vehCar", "vehTruck"}, false, 46},
    {{"ce.corrections", "ce.gap"}, false, 46},
    {{"ce.onFoot"}, false, 64},
    {{"ce.step."}, true, 84},
    {{"ce.do.*", "ce.again"}, false, 200},
    {{"v.*.title"}, false, 80},
};

bool wordChar(char c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_'; }

/** Is the key the pattern ("*": one or more characters of a word)? */
bool keyIs(const std::string& key, const std::string& pattern) {
  const size_t star = pattern.find('*');
  if (star == std::string::npos) return key == pattern;
  const std::string head = pattern.substr(0, star), tail = pattern.substr(star + 1);
  if (key.size() < head.size() + tail.size() + 1 || key.compare(0, head.size(), head) != 0 || key.compare(key.size() - tail.size(), tail.size(), tail) != 0) return false;
  for (size_t i = head.size(); i < key.size() - tail.size(); i++)
    if (!wordChar(key[i])) return false;
  return true;
}
bool fits(const Limit& l, const std::string& key) {
  for (const char* k : l.keys)
    if (l.prefix ? startsWith(key, k) : keyIs(key, k)) return true;
  return false;
}

/** Scripts: most texts of these languages must contain letters of the script (catches untranslated texts). */
std::vector<std::pair<char32_t, char32_t>> scriptOf(const std::string& code) {
  if (code == "ru" || code == "uk" || code == "bg") return {{0x0400, 0x04FF}};
  if (code == "el") return {{0x0370, 0x03FF}};
  if (code == "ar" || code == "fa" || code == "ur") return {{0x0600, 0x06FF}};
  if (code == "bn") return {{0x0980, 0x09FF}};
  if (code == "hi") return {{0x0900, 0x097F}};
  if (code == "zh") return {{0x4E00, 0x9FFF}};
  if (code == "ja") return {{0x3040, 0x30FF}, {0x4E00, 0x9FFF}};
  if (code == "ko") return {{0xAC00, 0xD7AF}};
  return {};
}

/** Languages whose letters are as wide as they are high: fewer of them fit. */
bool wide(const std::string& code) { return code == "zh" || code == "ja" || code == "ko"; }

/** Digits other than 0–9, and characters that change the writing direction. */
const std::vector<std::pair<char32_t, char32_t>> FOREIGN_DIGITS = {{0x0660, 0x0669}, {0x06F0, 0x06F9}, {0x0966, 0x096F}, {0x09E6, 0x09EF}, {0xFF10, 0xFF19}};
const std::vector<std::pair<char32_t, char32_t>> BIDI_CONTROLS = {{0x200E, 0x200F}, {0x202A, 0x202E}, {0x2066, 0x2069}};

/** `[...s.matchAll(re)].map((m) => m[0]).sort()` for /\{\w+\}/g (open "{", close "}") and /\[\[\w+\]\]/g */
std::vector<std::string> tokens(const std::string& s, const std::string& open, const std::string& close, std::string* without = nullptr) {
  std::vector<std::string> found;
  std::string rest;
  for (size_t i = 0; i < s.size();) {
    if (s.compare(i, open.size(), open) == 0) {
      size_t j = i + open.size();
      while (j < s.size() && wordChar(s[j])) j++;
      if (j > i + open.size() && s.compare(j, close.size(), close) == 0) {
        found.push_back(s.substr(i, j + close.size() - i));
        i = j + close.size();
        continue;
      }
    }
    rest += s[i++];
  }
  std::sort(found.begin(), found.end());
  if (without) *without = rest;
  return found;
}
/** `s.replace(/\[\[\w+\]\]/g, '').replace(/\{\w+\}/g, '')`: without its key tokens, and then without its placeholders */
std::string bare(const std::string& s) {
  std::string noKeys, noBraces;
  tokens(s, "[[", "]]", &noKeys);
  tokens(noKeys, "{", "}", &noBraces);
  return noBraces;
}
/** `s.replace(/\[\[\w+\]\]|\{\w+\}/g, '')`: without both, in one go */
std::string bareAtOnce(const std::string& s) {
  std::string rest;
  for (size_t i = 0; i < s.size();) {
    const std::string open = s.compare(i, 2, "[[") == 0 ? "[[" : s[i] == '{' ? "{" : "";
    const std::string close = open == "[[" ? "]]" : "}";
    size_t j = i + open.size();
    while (!open.empty() && j < s.size() && wordChar(s[j])) j++;
    if (!open.empty() && j > i + open.size() && s.compare(j, close.size(), close) == 0) i = j + close.size();
    else rest += s[i++];
  }
  return rest;
}
std::string listOf(const std::vector<std::string>& t) { return t.empty() ? "none" : join(t, " "); }

/** How a sentence may end (in any of the scripts): /[.!?…。！？।؟۔;]["”»“’')）」』]*$/ */
bool sentenceEnds(const std::u32string& v) {
  size_t n = v.size();
  auto closer = [](char32_t c) { return c == U'"' || c == 0x201D || c == 0xBB || c == 0x201C || c == 0x2019 || c == U'\'' || c == U')' || c == 0xFF09 || c == 0x300D || c == 0x300F; };
  while (n > 0 && closer(v[n - 1])) n--;
  if (n == 0) return false;
  const char32_t c = v[n - 1];
  // (the Greek question mark is ";" – U+037E, which most keyboards write as the semicolon)
  return c == U'.' || c == U'!' || c == U'?' || c == 0x2026 || c == 0x3002 || c == 0xFF01 || c == 0xFF1F || c == 0x0964 || c == 0x061F || c == 0x06D4 || c == U';';
}

/** a run of at least `least` letters of the kind */
template <class Kind>
bool run(const std::u32string& s, size_t least, Kind kind) {
  size_t n = 0;
  for (char32_t c : s) {
    n = kind(c) ? n + 1 : 0;
    if (n >= least) return true;
  }
  return false;
}
bool ascii(char32_t c) { return (c >= U'A' && c <= U'Z') || (c >= U'a' && c <= U'z'); }

Report checkDict(const std::string& code, const Dict& d, const Dict& ref) {
  Report r;
  for (const auto& [k, source] : ref)
    if (!d.has(k)) r.errors.push_back(k + ": missing");
  for (const auto& [k, text] : d)
    if (!ref.has(k)) r.errors.push_back(k + ": not a key of en.ts");
  int scriptOk = 0;
  int scriptAll = 0;
  int identical = 0;
  const std::vector<std::pair<char32_t, char32_t>> script = scriptOf(code);
  for (const auto& [k, source] : ref) {
    const std::string* found = d.find(k);
    if (!found) continue;
    const std::string& v = *found;
    const std::u32string v32 = decodeUtf8(v), source32 = decodeUtf8(source);
    const size_t length = v32.size();   // [...v].length
    if (i18n::trimJs(v).empty()) r.errors.push_back(k + ": empty");
    if (v != i18n::trimJs(v)) r.errors.push_back(k + ": starts or ends with white space");
    if (v.find_first_of("<>") != std::string::npos) r.errors.push_back(k + ": contains < or > (no HTML in texts)");
    if (contains(v, "\n")) r.errors.push_back(k + ": contains a line break");
    if (tokens(v, "{", "}") != tokens(source, "{", "}")) r.errors.push_back(k + ": placeholders differ from English (" + listOf(tokens(source, "{", "}")) + ")");
    if (tokens(v, "[[", "]]") != tokens(source, "[[", "]]")) r.errors.push_back(k + ": key tokens differ from English (" + listOf(tokens(source, "[[", "]]")) + ")");
    {
      const std::string rest = bare(v);
      if (contains(rest, "[[") || contains(rest, "]]") || contains(rest, "{") || contains(rest, "}")) r.errors.push_back(k + ": stray brackets or braces");
    }
    for (const std::string& name : KEEP)
      if (contains(source, name) && !contains(v, name)) r.errors.push_back(k + ": \"" + name + "\" must stay as it is");
    // numbers of two and more digits (sign numbers, speeds) must all be there
    // (written the language's way: 7,5 where English writes 7.5)
    {
      // source.replace(/\[\[\w+\]\]|\{\w+\}/g, '').match(/\d[\d.]*\d/g)
      const std::string s = bareAtOnce(source);
      auto digit = [&](size_t i) { return i < s.size() && s[i] >= '0' && s[i] <= '9'; };
      for (size_t i = 0; i < s.size();) {
        if (!digit(i)) {
          i++;
          continue;
        }
        size_t j = i + 1;
        while (digit(j) || (j < s.size() && s[j] == '.')) j++;
        while (j > i + 1 && !digit(j - 1)) j--;
        if (j - i < 2) {
          i++;
          continue;
        }
        const std::string n = s.substr(i, j - i);
        const std::string ways[] = {n, replaceAll(n, ".", ","), replaceAll(n, ".", "\xd9\xab"), replaceAll(n, ".", "")};   // (U+066B: the Arabic decimal sign)
        bool there = false;
        for (const std::string& w : ways) there = there || contains(v, w);
        if (!there) r.errors.push_back(k + ": the number " + n + " is missing");
        i = j;
      }
    }
    for (const Limit& l : MAX) {
      if (!fits(l, k)) continue;
      if (length > l.max) r.errors.push_back(k + ": " + std::to_string(length) + " characters, at most " + std::to_string(l.max) + " fit (\"" + v + "\")");
      break;
    }
    // the roundel of the speed limit: the text may wrap at spaces, but a word must fit its width
    if (k == "limitNone" || k == "walk") {
      size_t longest = 0, word = 0;
      for (char32_t c : v32) {
        word = i18n::isSpace(c) ? 0 : word + 1;
        longest = std::max(longest, word);
      }
      const size_t room = wide(code) ? 4 : 9;
      if (longest > room) r.errors.push_back(k + ": the word of " + std::to_string(longest) + " characters does not fit the roundel (at most " + std::to_string(room) + ") (\"" + v + "\")");
    }
    if (anyOf(v, FOREIGN_DIGITS)) r.errors.push_back(k + ": digits must be the Western ones (0–9)");
    if (anyOf(v, BIDI_CONTROLS)) r.errors.push_back(k + ": contains an invisible direction mark");
    if (contains(v, "  ")) r.errors.push_back(k + ": two spaces in a row");
    // a sentence stays a sentence, a label stays a label
    if (code != "en") {
      const char32_t last = source32.empty() ? 0 : source32.back();
      const bool sentence = last == U'.' || last == U'!' || last == U'?' || last == 0x2026;
      if (sentence && !sentenceEnds(v32)) r.warnings.push_back(k + ": the English text ends a sentence, this one does not (\"…" + slice16(v, -24) + "\")");
      // (not the pedal labels, which may be abbreviated, and not "2." – an ordinal)
      const char32_t vLast = v32.empty() ? 0 : v32.back();
      const bool stop = vLast == U'.' || vLast == 0x3002 || vLast == 0x0964 || vLast == 0x06D4;
      const bool sourceStop = endsWith(source, ".") || endsWith(source, ".)");
      const bool ordinal = v.size() >= 2 && v.back() == '.' && v[v.size() - 2] >= '0' && v[v.size() - 2] <= '9';
      if (!sentence && stop && !sourceStop && !ordinal && k != "tbGas" && k != "tbBrake")
        r.warnings.push_back(k + ": the English text is a label without a full stop, this one ends with one (\"…" + slice16(v, -24) + "\")");
      // parts of a sentence ("turn left") are put behind other words: no capital letter
      if (!source.empty() && source[0] >= 'a' && source[0] <= 'z' && v32.size() >= 2 && i18n::isUpperLetter(v32[0]) && i18n::isLowerLetter(v32[1]) && code != "de")
        r.warnings.push_back(k + ": starts with a capital letter, but it is put into the middle of a sentence (\"" + slice16(v, 0, 24) + "…\")");
    }
    if (code != "en" && v == source && run(decodeUtf8(bareAtOnce(source)), 4, ascii) && std::find(KEEP.begin(), KEEP.end(), source) == KEEP.end()) identical++;
    if (!script.empty() && run(source32, 3, [](char32_t c) { return ascii(c) || (c >= 0xC0 && c <= 0x24F); })) {
      scriptAll++;
      if (anyOf(v, script)) scriptOk++;
      else if (length > 14) r.warnings.push_back(k + ": no letters of the language's script (\"" + slice16(v, 0, 50) + "\")");
    }
  }
  // the list of controls names the gearbox setting as the settings do
  const std::string* manual = d.find("trManual");
  const std::string* clutch = d.find("ctl.clutch");
  if (manual && clutch && !contains(*clutch, *manual)) r.errors.push_back("ctl.clutch: must quote the text of trManual (\"" + *manual + "\")");
  if (identical > 12) r.warnings.push_back(std::to_string(identical) + " texts are identical to the English ones – untranslated?");
  if (scriptAll > 0 && scriptOk < scriptAll * 0.93) r.errors.push_back("only " + std::to_string(scriptOk) + " of " + std::to_string(scriptAll) + " texts are written in the script of the language");
  return r;
}
Report checkDict(const std::string& code, const Dict& d) { return checkDict(code, d, en()); }

/** Codes of all language files next to en.json. */
std::vector<std::string> languageFiles(const std::string& dir) {
  std::vector<std::string> codes;
  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    const std::string name = entry.path().filename().string();
    if (!entry.is_regular_file() || !endsWith(name, ".json")) continue;
    const std::string code = name.substr(0, name.size() - 5);
    bool letters = code.size() >= 2 && code.size() <= 3;
    for (char c : code) letters = letters && c >= 'a' && c <= 'z';
    if (letters) codes.push_back(code);
  }
  std::sort(codes.begin(), codes.end());
  return codes;
}

// ============================================================================================
// tests/i18n/i18n.test.ts
// ============================================================================================

/** The lessons (src/game/nav.ts LESSONS – the game is not linked into this test: their ids as of v1.7.7). */
const std::vector<std::string> LESSON_IDS = {"basics", "rbl", "priority", "signals", "roundabout", "rural", "motorway", "exam", "ceCouple", "ceCorner", "ceRamp",
                                             "bParallel", "bBay", "bReverse", "bTurn", "bHill", "bBrake", "bDrills", "tramLine", "busLine", "ceExam"};

/** (the port's own) a file that is not there is no language – and is asked for again the next time */
void loadsOnlyWhatIsThere() {
  // German and English need no file
  OK(await(loadLang("de")) && await(loadLang("en")));
  OK(dictOf("de") && dictOf("en") && !dictOf("fr"));
  EQ(tr("paused", "de"), "Pause");
  // nothing is mounted yet: the request fails, the language is not there
  OK(await(loadLang("fr")) == false, "without its file a language cannot be loaded");
  OK(!dictOf("fr"));
  EQ(tr("paused", "fr"), "Paused", "… and its texts are the English ones");
  // the files of the program: lang/ beside the page (plat::locationBase() is http://localhost/ on this host)
  plat::native::mount("http://localhost/lang/", "web/lang/");
  EQ(i18n::langUrl("fr.json"), std::string("http://localhost/lang/fr.json?v=") + i18n::BUILTIN_STAMP);
  // asked for twice at once: one answer for both
  Task<bool> first = loadLang("fr");
  Task<bool> second = loadLang("fr");
  OK(!first.done() && !second.done() && plat::native::pending() == 1, "the file arrives later, by one request");
  OK(await(first) && await(second));
  OK(dictOf("fr") != nullptr);
  OK(loadLang("fr").done(), "what has arrived is there at once");
}

void everyLanguageFileIsRegistered() {
  // 'every language file is registered, and every registered language loads'
  const std::vector<std::string> files = languageFiles("web/lang");
  std::vector<std::string> codes;
  for (const LangInfo& l : LANGS) codes.push_back(l.code);
  std::sort(codes.begin(), codes.end());
  OK(codes == files, "LANGS (src/i18n/builtin.cpp) and the files in web/lang must match: run tools/i18n-export.mjs");
  OK(std::set<std::string>(codes.begin(), codes.end()).size() == LANGS.size(), "no language twice");
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)), l.code + " cannot be loaded");
    OK(i18n::utf16Length(l.name) > 1 && startsWith(l.locale, l.code), l.code + ": name and locale");
    // the locale must be one the browser's date and speech functions understand
    try {
      plat::formatDate(0, l.locale, {.month = "long"});
    } catch (const plat::IntlError& e) {
      failed(__FILE__, __LINE__, l.code + ": locale " + l.locale + ": " + e.what());
    }
  }
  OK(await(loadLang("xx")) == false, "an unknown language is refused");
  OK(langInfo("xx").code == "en" && &langInfo("de") == &LANGS[0]);
}

/** (the port's own) web/lang/index.json and the files say what the program was built with */
void theFilesAreTheProgramsOwn() {
  Json index;
  OK(Json::parse(readFile("web/lang/index.json"), index) && index.isObject());
  EQ(index.at("stamp").asStr(), i18n::BUILTIN_STAMP, "the texts in web/lang are not those the program was built with: run tools/i18n-export.mjs and build again");
  EQ(index.at("source").asStr(), std::string("driving-simulator ") + i18n::BUILTIN_SOURCE);
  OK(index.at("keys").asNum() == static_cast<double>(en().size()));
  const std::vector<Json>& langs = index.at("langs").array;
  OK(langs.size() == LANGS.size());
  for (size_t i = 0; i < langs.size(); i++) {
    const LangInfo& l = LANGS[i];
    EQ(langs[i].at("code").asStr(), l.code);
    EQ(langs[i].at("name").asStr(), l.name);
    EQ(langs[i].at("locale").asStr(), l.locale);
    OK(langs[i].at("rtl").boolean == l.rtl && langs[i].at("builtin").boolean == !l.load, l.code);
  }
  const std::vector<Json>& exam = index.at("exam").array;
  OK(exam.size() == EXAM_LANGS.size());
  for (size_t i = 0; i < exam.size(); i++) EQ(exam[i].asStr(), EXAM_LANGS[i]);
  // what is compiled in is the file: the same texts in the same order
  for (const LangInfo& l : LANGS) {
    Dict file;
    OK(i18n::parseDict(readFile("web/lang/" + l.code + ".json"), file), l.code);
    const Dict* here = dictOf(l.code);
    OK(here && here->entries() == file.entries(), l.code + ": what is loaded is the file, entry by entry");
  }
  ExamTexts file;
  OK(i18n::parseExamTexts(readFile("web/lang/exam/en.json"), file));
  OK(file.questions.entries() == EXAM_EN.questions.entries() && file.danger.entries() == EXAM_EN.danger.entries() && file.signs.entries() == EXAM_EN.signs.entries());
}

void everyLanguageIsComplete() {
  // 'every language is complete: same keys, placeholders, key tokens, names, numbers, lengths'
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)));
    const Report report = checkDict(l.code, *dictOf(l.code));
    if (!report.errors.empty()) {
      for (const std::string& e : report.errors) std::fprintf(stderr, "%s: ERROR – %s\n", l.code.c_str(), e.c_str());
      failed(__FILE__, __LINE__, l.name + " (" + l.code + "): " + std::to_string(report.errors.size()) + " error(s)");
    }
  }
}

void theCatalogueOfFaultsAndTheLessons() {
  // 'the catalogue of faults and the lessons have their texts in the reference'
  for (const auto& [id, ref] : VIOLATION_REFS) {
    OK(!enText("v." + id + ".title").empty(), "v." + id + ".title");
    OK(!enText("v." + id + ".why").empty(), "v." + id + ".why");
    OK(i18n::utf16Length(violationRef(id, "en")) > 3, "rule of " + id);
  }
  for (const auto& [key, text] : en()) {
    // /^v\.(\w+)\.title$/
    if (!keyIs(key, "v.*.title")) continue;
    OK(VIOLATION_REFS.has(key.substr(2, key.size() - 8)), key + " has no rule");
  }
  for (const std::string& id : LESSON_IDS) {
    OK(!enText("lesson." + id + ".title").empty() && !enText("lesson." + id + ".intro").empty(), "lesson " + id);
    EQ(lessonTitle(id, "en"), enText("lesson." + id + ".title"));
    OK(!contains(lessonIntro(id, "de"), "[["), "key tokens are resolved in the introduction");
  }
  // (the lessons of the texts are those of the list above)
  for (const auto& [key, text] : en())
    if (keyIs(key, "lesson.*.title")) OK(std::find(LESSON_IDS.begin(), LESSON_IDS.end(), key.substr(7, key.size() - 13)) != LESSON_IDS.end(), key + ": a lesson this test does not know");
}

void textsPlaceholdersFallback() {
  // 'texts: placeholders, fallback to English, rule references'
  EQ(tr("navIn", "en", {{"d", 120}, {"what", "turn left"}}), "In 120 m turn left");
  EQ(tr("navIn", "de", {{"d", 120}, {"what", "links abbiegen"}}), "In 120 m links abbiegen");
  EQ(violationTitle("speed", "en", {{"speed", 62}, {"limit", 50}}), "Too fast: 62 where 50 km/h is allowed");
  OK(startsWith(violationWhy("redLight", "de"), "Rot"));
  EQ(violationRef("redLight", "de"), "§ 37 Abs. 2 StVO", "the citation is the same in every language");
  EQ(violationRef("stall", "de"), "Fahrzeugbedienung");
  EQ(violationRef("stall", "en"), "Vehicle handling");
  EQ(tr("no.such.key", "de"), "no.such.key", "an unknown key shows itself");
  EQ(tr("paused", "xx"), "Paused", "an unknown language falls back to English");
  // (the port's own: numbers are written as JavaScript writes them; the values of a fault come as the rules keep them)
  EQ(tr("navIn", "en", {{"d", 0.1 + 0.2}, {"what", std::string("x")}}), "In 0.30000000000000004 m x");
  EQ(tr("navIn", "en", {{"d", 1e21}, {"what", std::string_view("y")}}), "In 1e+21 m y");
  const std::vector<std::pair<std::string, std::string>> data = {{"speed", "62"}, {"limit", "50"}};
  EQ(violationTitle("speed", "en", data), "Too fast: 62 where 50 km/h is allowed");
  EQ(tr("navIn", "en"), "In {d} m {what}", "what is not given stays");
}

void keysAreNamed() {
  // 'keys are named as printed on the keyboard usual for the language – or as the button on a touch screen'
  setKeyStyle(KeyStyle::Keys);
  EQ(tr("fastenBelt", "en"), "Fasten your seat belt: B");
  EQ(tr("releaseHandbrake", "de"), "Handbremse lösen: Leertaste");
  EQ(tr("releaseHandbrake", "en"), "Release the handbrake: Space");
  // the key left of X: Z on a US keyboard, Y on a German one
  EQ(keyName("KeyZ", "en") + keyName("KeyZ", "de") + keyName("KeyY", "de"), "ZYZ");
  EQ(keyName("Digit1", "en") + "|" + keyName("ArrowUp", "en") + "|" + keyName("F1", "en") + "|" + keyName("ShiftLeft", "de") + "|" + keyName("Escape", "en"), "1|↑|F1|Umschalt|Esc");
  OK(await(loadLang("fr")));
  // French keyboards: the driving keys W A S D carry Z Q S D
  EQ(keyName("KeyW", "fr") + keyName("KeyA", "fr") + keyName("KeyS", "fr") + keyName("KeyD", "fr") + keyName("KeyQ", "fr"), "ZQSDA");
  setKeyStyle(KeyStyle::Touch);
  EQ(tr("releaseHandbrake", "en"), "Release the handbrake: P");
  EQ(tr("basics.belt", "en"), "Fasten your seat belt: press ⋯ Seat belt");
  EQ(tr("startEngine", "en"), "Start the engine: hold ⋯ Starter", "the button is named without its hint in brackets");
  EQ(tr("basics.pullAway", "de"), "Sanft anfahren: etwas Gas (GAS), bis 15 km/h");
  EQ(keyName("KeyB", "en"), "B", "tables of keys always show the key");
  setKeyStyle(KeyStyle::Keys);

  // (the port's own) where the browser tells what the keys write (Chromium), that is what the texts say
  OK(await(plat::keyboardLayoutMap()) == std::nullopt, "this host does not tell by itself");
  plat::native::setKeyboardLayout(plat::KeyboardLayout{{"KeyZ", "y"}, {"KeyW", "ц"}, {"KeyS", "ß"}, {"KeyA", "ab"}, {"KeyQ", ""}, {"Period", ":"}});
  await(initKeyLabels());
  EQ(keyName("KeyZ", "en"), "Y", "the letter of the reader's own keyboard, as a capital");
  EQ(keyName("KeyW", "en"), "Ц");
  EQ(keyName("KeyS", "en"), "SS", "toUpperCase() of the one letter");
  EQ(keyName("KeyA", "fr") + keyName("KeyQ", "fr"), "QA", "what is not one letter is not taken: the layout usual for the language");
  EQ(keyName("Period", "en") + keyName("KeyM", "fr") + keyName("Space", "en"), ":,Space");
  EQ(tr("fastenBelt", "en"), "Fasten your seat belt: B");
  // (a browser that does not tell leaves what was known; an empty answer is "no key known")
  plat::native::setKeyboardLayout(std::nullopt);
  await(initKeyLabels());
  EQ(keyName("KeyZ", "en"), "Y");
  plat::native::setKeyboardLayout(plat::KeyboardLayout{});
  await(initKeyLabels());
  EQ(keyName("KeyZ", "en") + keyName("KeyZ", "de") + keyName("Period", "en"), "ZY.");
  plat::native::setKeyboardLayout(std::nullopt);
}

void theLanguageIsChosen() {
  // 'the language is chosen from what the browser prefers'
  EQ(pickLang({"de-AT", "en"}), "de");
  EQ(pickLang({"en-US"}), "en");
  EQ(pickLang({"xx", "yy"}), "en", "nothing known: English");
  EQ(pickLang({"sr-RS", "en"}), "hr", "a closely related language before a foreign one");
  EQ(pickLang({"gsw-CH"}), "de");
  EQ(pickLang({}), "en");
  for (const LangInfo& l : LANGS) EQ(pickLang({l.code + "-XX", "en"}), l.code);
  OK(isRtl("de") == false);
  EQ(localeOf("de"), "de-DE");
  OK(isRtl("ar") == true);
  // (the port's own: the case of a tag does not count)
  EQ(pickLang({"PT-br"}), "pt");
}

void theGamesName() {
  // the port's own (2.1.2): "DriveSim: " and what follows it in the language – on the page, in its title, in "About"
  std::set<std::string> subs;
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)));
    const std::string sub = tr("name.sub", l.code);
    OK(!sub.empty() && sub != "name.sub" && !contains(sub, "<") && !contains(sub, "{"), l.code + ": the name's second part");
    OK(l.code == "en" || sub != "Your Streets", l.code + ": the name's second part is translated");
    subs.insert(sub);
    EQ(gameName(l.code), "DriveSim: " + sub, l.code);
    EQ(gameNameHtml(l.code), "DriveSim: <span>" + sub + "</span>", l.code);
    for (const char* key : {"name.pageTitle", "name.about"}) {
      const std::string text = tr(key, l.code, {{"name", gameName(l.code)}});
      OK(contains(text, gameName(l.code)) && !contains(text, "{name}") && !contains(text, "Fahrsim"), l.code + ": " + key);
    }
    // (the texts of the original they stand for, word for word but for the name)
    EQ(tr("name.pageTitle", l.code, {{"name", "Fahrsim Baunatal"}}), tr("pageTitle", l.code), l.code);
    OK(contains(tr("news.2_1_2.name", l.code), gameName(l.code)) && contains(tr("news.2_1_2.name", l.code), "drivesim.org"), l.code + ": the news of the name");
    OK(contains(tr("news.2_1_2.intro", l.code), "DriveSim 2.1.2"), l.code + ": the intro of 2.1.2");
  }
  // (Czech and Croatian say it with the same words)
  OK(subs.size() >= LANGS.size() - 1, "every language has its own");
  EQ(gameName("en"), "DriveSim: Your Streets");
  EQ(gameName("de"), "DriveSim: Deine Straßen");
  EQ(gameName("ru"), "DriveSim: Твои Улицы");
}

void rightToLeft() {
  // 'right-to-left languages: citations stay in one left-to-right piece'
  bool arabic = false;
  for (const LangInfo& l : LANGS) {
    if (!l.rtl) continue;
    arabic = arabic || l.code == "ar";
    OK(await(loadLang(l.code)));
    EQ(violationRef("redLight", l.code), LRI + "§ 37 Abs. 2 StVO" + PDI, l.code);
    OK(contains(tr("lesson.rbl.intro", l.code), LRI + SECTION + NBSP + "8" + NBSP + "StVO" + PDI), l.code + ": the paragraph in the lesson text");
    OK(contains(tr("about.signs", l.code), LRI + SECTION + NBSP + "5" + NBSP + "(1)" + NBSP + "UrhG" + PDI), l.code + ": the paragraph in the credits");
    OK(!contains(violationRef("stall", l.code), LRI) && !contains(violationRef("stall", l.code), PDI), "a word needs no mark");
  }
  OK(arabic, "Arabic is written from right to left");
  EQ(violationRef("redLight", "en"), "§ 37 Abs. 2 StVO", "nothing is added in left-to-right languages");
  OK(!contains(tr("lesson.rbl.intro", "de"), LRI) && !contains(tr("lesson.rbl.intro", "de"), PDI));
}

void theCheckerFindsWhatCanGoWrong() {
  // 'the checker finds what can go wrong in a translation'
  struct Change {
    std::string key;
    /** nullptr: the key is taken away */
    const char* text;
  };
  auto broken = [](const std::vector<Change>& changes) {
    Dict d = en();
    for (const Change& c : changes) {
      if (c.text == nullptr) d.erase(c.key);
      else d.set(c.key, c.text);
    }
    return checkDict("xx", d).errors;
  };
  auto first = [&](const Change& c) {
    const std::vector<std::string> errors = broken({c});
    OK(!errors.empty(), c.key + ": the checker has nothing to say");
    return errors[0];
  };
  OK(broken({}).empty(), "the reference itself is clean");
  OK(contains(first({"paused", nullptr}), "paused: missing"));
  OK(contains(first({"extra", "x"}), "not a key"));
  OK(contains(first({"navIn", "In {dist} m {what}"}), "placeholders differ"));
  OK(contains(first({"fastenBelt", "Fasten your seat belt: B"}), "key tokens differ"));
  OK(contains(first({"fastenBelt", "Fasten your seat belt: [[KeyB]] [[KeyB]]"}), "key tokens differ"));
  OK(contains(first({"tbGas", "ACCELERATOR"}), "at most 9 fit"));
  OK(contains(first({"walk", "walkingspeed"}), "does not fit the roundel"));
  OK(contains(first({"lesson.motorway.title", "7 · Motorway"}), "\"A 49\" must stay"));
  {
    std::string why = enText("v.stopSign.why");
    OK(contains(why, "206"));
    why.replace(why.find("206"), 3, "207");
    OK(contains(first({"v.stopSign.why", why.c_str()}), "number 206 is missing"));
  }
  OK(contains(first({"paused", "Paused <b>"}), "no HTML"));
  OK(contains(first({"paused", " Paused"}), "white space"));
  {
    std::string why = enText("v.speed.why");
    OK(contains(why, "50"));
    why.replace(why.find("50"), 2, "\xd9\xa5\xd9\xa0");   // "٥٠": 50 in Arabic-Indic digits
    OK(contains(join(broken({{"v.speed.why", why.c_str()}}), "|"), "Western"));
  }
  OK(contains(first({"paused", ("Paused" + RLM).c_str()}), "direction mark"));
  OK(contains(first({"trManual", "Manual gearbox"}), "ctl.clutch: must quote"));
  // a language with its own script must be written in it
  OK(contains(join(checkDict("ru", en()).errors, "|"), "written in the script"));
  // hints, not errors: sentence ends and capital letters
  Dict d = en();
  d.set("paused", "Paused.");
  d.set("navLeft", "Turn left");
  {
    std::string desc = enText("freeDesc");
    OK(endsWith(desc, "."));
    desc.pop_back();
    d.set("freeDesc", desc);
  }
  const std::string hints = join(checkDict("xx", d).warnings, "|");
  auto hint = [&](const std::string& key, const std::string& word) {
    const size_t at = hints.find(key + ": ");
    return at != std::string::npos && hints.find(word, at) != std::string::npos;
  };
  OK(hint("paused", "label"));
  OK(hint("navLeft", "capital"));
  OK(hint("freeDesc", "sentence"));
}

// --------------------------------------------------------------------------------------------
// v23-old (2.3.0): the checker's rules kept strictly – the hints too, and on the world editor's texts
// (web/lang/editor), which the original never had.  Carried over from the first draft's
// src/i18n/check.* (old/), which ran the same rules; checkDict above stays the original's, word for
// word (the comparison with the original reads its messages), and what the port decided differently
// is here, each with its reason.
// --------------------------------------------------------------------------------------------

/** "key: …" → key */
std::string keyOfFinding(const std::string& finding) { return finding.substr(0, finding.find(": ")); }

/**
 * Texts accepted although a rule speaks against them – "code:key", and why.  Keep this short: a
 * finding is fixed in the texts, not listed here.
 */
const std::vector<std::pair<std::string, const char*>> ACCEPTED = {
    // the original's own text (1.7.7): the export never replaces the original's texts (i18n-extra only adds)
    {"id:vehTowerCrane", "the original's text"},
    // the same words in the language
    {"fr:tbMenu", "\"Pause · menu\" is French"},
};
bool accepted(const std::string& code, const std::string& key) {
  for (const auto& [which, why] : ACCEPTED)
    if (which == code + ":" + key) return true;
  return false;
}

/**
 * A label that ends with a full stop because it is an abbreviation ("Выкл.", "Вкл.", "ACCEL.") –
 * one word of at most six letters.  (The original lets only the pedal labels do that; the editor's
 * switches say "on"/"off", which Russian, Ukrainian and Bulgarian abbreviate as their speakers do.)
 */
bool abbreviation(const std::string& text) {
  const std::u32string t = decodeUtf8(text);
  if (t.size() < 2 || t.back() != U'.') return false;
  size_t letters = 0;
  for (size_t i = 0; i + 1 < t.size(); i++) {
    if (i18n::isSpace(t[i]) || t[i] == U'.') return false;
    letters++;
  }
  return letters <= 6;
}

/**
 * Latin words in a language with a script of its own (the script rule only finds texts written
 * wholly in Latin letters): a word with small letters, three or more, that is not a name.  Allowed:
 * names of files and addresses (with a dot), and these terms, which the speakers write in Latin –
 * "world" (a "world file", the GIS format the files .jgw/.pgw are), the formats glb and gltf, the program ffmpeg (its name), and the Greek "patch" (as Greek
 * writes "site" and "email": the word itself, not a translation).  Only on the editor's texts: the
 * original's carry German street names and the like.
 */
std::vector<std::string> latinWords(const std::string& code, const std::string& text) {
  static const std::set<std::string> TERMS = {"jgw", "pgw", "world", "glb", "gltf", "ffmpeg"};
  std::vector<std::string> found;
  if (scriptOf(code).empty()) return found;
  const std::string s = bareAtOnce(text);
  auto latin = [&](size_t i) { return i < s.size() && ascii(static_cast<unsigned char>(s[i])); };
  for (size_t i = 0; i < s.size();) {
    if (!latin(i)) {
      i++;
      continue;
    }
    size_t j = i;
    while (latin(j) || (j < s.size() && (s[j] == '.' || s[j] == '-' || (s[j] >= '0' && s[j] <= '9')))) j++;
    std::string word = s.substr(i, j - i);
    while (!word.empty() && (word.back() == '.' || word.back() == '-')) word.pop_back();
    const bool small = word.size() >= 3 && word[0] >= 'a' && word[0] <= 'z';
    const bool name = contains(word, ".") || TERMS.count(word) || (code == "el" && word == "patch");
    // (not the end of a word that began with a letter of another alphabet: "König")
    const bool whole = i == 0 || static_cast<unsigned char>(s[i - 1]) < 0x80;
    if (small && !name && whole) found.push_back(word);
    i = j;
  }
  return found;
}

/**
 * Invisible direction marks: the game's texts have none (the program sets citations apart itself –
 * violationRef), but the editor's have no such help: there an isolate (U+2066…U+2068 … U+2069) keeps
 * a run of Latin letters and numbers in one left-to-right piece ("274-30 1040-30" would otherwise be
 * read from the right), and a left-to-right mark (U+200E) keeps the dot of ".glb" before its letters.
 * Allowed in a right-to-left language – isolates in pairs, and the two marks; the embeddings and
 * overrides (U+202A…U+202E), which reach beyond the text they are in, are a fault.
 */
bool onlyIsolates(const std::string& code, const std::string& text) {
  if (!isRtl(code)) return false;
  int open = 0;
  for (char32_t c : decodeUtf8(text)) {
    if (c >= 0x2066 && c <= 0x2068) open++;
    else if (c == 0x2069 && --open < 0) return false;
    else if (c >= 0x202A && c <= 0x202E) return false;
  }
  return open == 0;
}

/**
 * The checker, strictly: its errors, and its hints as errors too, but for what the port decided
 * otherwise (above).  `editor`: the world editor's texts.
 */
std::vector<std::string> strictFindings(const std::string& code, const Dict& d, const Dict& ref, bool editor) {
  const Report report = checkDict(code, d, ref);
  std::vector<std::string> out;
  for (const std::string& e : report.errors) {
    const std::string key = keyOfFinding(e);
    const std::string* text = d.find(key);
    if (editor && text && contains(e, "direction mark") && onlyIsolates(code, *text)) continue;
    if (!accepted(code, key)) out.push_back(e);
  }
  for (const std::string& w : report.warnings) {
    const std::string key = keyOfFinding(w);
    const std::string* text = d.find(key);
    const std::string* source = ref.find(key);
    // "n texts are identical to the English ones": the same word is often the language's own ("Zone",
    // "Tram", "Winter" – 13 in French, 15 in German, 14 in Dutch, all right).  Instead, below: a text
    // of two words or more the same as English.
    if (contains(w, "identical to the English ones")) continue;
    if (text && contains(w, "label without a full stop") && abbreviation(*text)) continue;
    // the English begins with a name written small ("drivesim.org plays …"): no capital to keep
    if (source && contains(w, "starts with a capital letter") && contains(source->substr(0, source->find(' ')), ".")) continue;
    if (!accepted(code, key)) out.push_back(w);
  }
  if (code != "en") {
    for (const auto& [k, source] : ref) {
      const std::string* v = d.find(k);
      if (!v || *v != source || accepted(code, k)) continue;
      // (two words of four letters or more, one of them written small: "Tower crane" – not a name like "Poly Haven")
      size_t words = 0, letters = 0;
      bool small = false, first = false;
      for (char32_t c : decodeUtf8(bareAtOnce(source) + " ")) {
        if (ascii(c)) {
          if (letters++ == 0) first = c >= U'a' && c <= U'z';
        } else {
          if (letters >= 4) {
            words++;
            small = small || first;
          }
          letters = 0;
        }
      }
      if (words >= 2 && small) out.push_back(k + ": the same as English – untranslated? (\"" + source + "\")");
    }
  }
  if (editor)
    for (const auto& [k, v] : d)
      for (const std::string& w : latinWords(code, v))
        if (!accepted(code, k)) out.push_back(k + ": the Latin word \"" + w + "\" in a text of another script");
  return out;
}

Dict editorDict(const std::string& code) {
  Dict d;
  OK(i18n::parseDict(i18n::trimJs(readFile("web/lang/editor/" + code + ".json")), d), "web/lang/editor/" + code + ".json");
  return d;
}

void theTextsAreCleanThroughout() {
  // every language, the game's texts and the editor's: no error and no hint of the checker
  const Dict editorEn = editorDict("en");
  OK(editorEn.size() > 100);
  std::string all;
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)));
    for (const std::string& f : strictFindings(l.code, *dictOf(l.code), en(), false)) all += l.code + " (game): " + f + "\n";
    for (const std::string& f : strictFindings(l.code, editorDict(l.code), editorEn, true)) all += l.code + " (editor): " + f + "\n";
  }
  if (!all.empty()) std::fprintf(stderr, "%s", all.c_str());
  OK(all.empty(), "the checker finds faults in the texts (above)");
}

void theStrictRulesStillFind() {
  // what the strict pass lets through, and what it does not
  OK(abbreviation("Выкл.") && abbreviation("ACCEL.") && !abbreviation("Σε 5 μ.") && !abbreviation("Ende des Satzes."));
  OK(latinWords("el", "Το patch, ο φάκελος world και το map.json").empty(), "terms and file names are allowed");
  OK(latinWords("ru", "Это street view") == std::vector<std::string>({"street", "view"}));
  OK(latinWords("ru", "Königsplatz").empty(), "the end of a word in other letters is no word");
  OK(latinWords("de", "street view").empty(), "a language written in Latin letters");
  OK(onlyIsolates("ar", "مثلاً " + LRI + "274-30 1040-30" + PDI) && onlyIsolates("ar", "x" + RLM) && !onlyIsolates("ar", "x\u202Ey") && !onlyIsolates("ar", LRI + "x") && !onlyIsolates("de", LRI + "x" + PDI));
  Dict ref, d;
  ref.set("a", "Off");
  ref.set("b", "Move the sign here.");
  ref.set("c", "Tower crane");
  ref.set("d", "Lane width: {n} m");
  ref.set("e", "Poly Haven");
  d.set("a", "Выкл.");
  d.set("b", "Переместите знак сюда");
  d.set("c", "Tower crane");
  d.set("d", "Ширина полосы: {n} м.");
  d.set("e", "Poly Haven");
  const std::string found = join(strictFindings("ru", d, ref, true), "|");
  OK(!contains(found, "a: ") && !contains(found, "e: "), found);
  OK(contains(found, "b: ") && contains(found, "c: the same as English") && contains(found, "d: "), found);
  d.set("b", "Переместите знак \u202Eсюда.");
  OK(contains(join(strictFindings("ar", d, ref, true), "|"), "direction mark"), "a mark other than an isolate");
}

/** `s.replace(/\s/g, ' ')` */
std::string plain(const std::string& s) {
  std::u32string u = decodeUtf8(s);
  for (char32_t& c : u)
    if (i18n::isSpace(c)) c = U' ';
  return encodeUtf8(u);
}

void quantitiesAndDates() {
  // 'quantities and dates are written the way the language writes them, with Western digits'
  EQ(plain(formatUnit(5.12, Unit::Kilometer, "de", 1)), "5,1 km");
  EQ(plain(formatUnit(5.12, Unit::Kilometer, "en", 1)), "5.1 km");
  {
    // /^12\s?min/
    const std::string t = plain(formatUnit(12, Unit::Minute, "en"));
    OK(startsWith(t, "12 min") || startsWith(t, "12min"), t);
  }
  EQ(plain(formatUnit(40, Unit::Meter, "de")), "40 m");
  {
    // /^5,1\s?км$/
    const std::string t = plain(formatUnit(5.12, Unit::Kilometer, "ru", 1));
    OK(t == "5,1 км" || t == "5,1км", t);
  }
  const double may = 1684281600000.0;   // Date.UTC(2023, 4, 17)
  EQ(formatMonth(may, "de"), "Mai 2023");
  EQ(formatMonth(may, "en"), "May 2023");
  for (const LangInfo& l : LANGS) {
    const std::string texts[] = {formatUnit(1234.5, Unit::Kilometer, l.code, 1), formatUnit(7, Unit::Minute, l.code), formatUnit(35, Unit::Meter, l.code), formatMonth(may, l.code)};
    for (const std::string& t : texts) {
      OK(t.find_first_of("0123456789") != std::string::npos, l.code + ": \"" + t + "\" has Western digits");
      OK(!anyOf(t, {{0x0660, 0x0669}, {0x06F0, 0x06F9}, {0x0966, 0x096F}}), l.code + ": \"" + t + "\"");
    }
    OK(contains(texts[3], "2023"), l.code + ": the year");
  }
  // a value is put in as it is, whatever it contains
  EQ(tr("navIn", "en", {{"d", 50}, {"what", "cost $& more {d}"}}), "In 50 m cost $& more {d}");
}

/**
 * this->t("key"), tr("key", …), and "@key" (a text named inside a table): the keys a source asks for.
 * (A key that is put together – tr("lesson." + id + ".title") – is none: the original writes those
 * with template literals, which its search does not take either.)
 */
void asksFor(const std::string& code, std::set<std::string>& asked) {
  const size_t n = code.size();
  // /(?:\bt|\btr)\(\s*"([\w.]+)"/g, the text being the whole argument
  for (size_t i = 0; i < n; i++) {
    if (code[i] != 't' || (i > 0 && wordChar(code[i - 1]))) continue;
    size_t j = i + 1;
    if (j < n && code[j] == 'r') j++;
    if (j >= n || code[j] != '(') continue;
    j++;
    while (j < n && (code[j] == ' ' || code[j] == '\t' || code[j] == '\n' || code[j] == '\r')) j++;
    if (j >= n || code[j] != '"') continue;
    size_t k = j + 1;
    while (k < n && (wordChar(code[k]) || code[k] == '.')) k++;
    if (k == j + 1 || k >= n || code[k] != '"') continue;
    size_t behind = k + 1;
    while (behind < n && (code[behind] == ' ' || code[behind] == '\t' || code[behind] == '\n' || code[behind] == '\r')) behind++;
    if (behind < n && (code[behind] == ',' || code[behind] == ')')) asked.insert(code.substr(j + 1, k - j - 1));
  }
  // /"[^"\n]*@(\w[\w.]*)"/g
  for (size_t i = 0; i < n;) {
    if (code[i] != '"') {
      i++;
      continue;
    }
    size_t end = i + 1;
    while (end < n && code[end] != '"' && code[end] != '\n') end++;
    const size_t at = end < n && code[end] == '"' ? code.rfind('@', end) : std::string::npos;
    bool key = at != std::string::npos && at > i && at + 1 < end && wordChar(code[at + 1]);
    for (size_t k = at + 1; key && k < end; k++) key = wordChar(code[k]) || code[k] == '.';
    if (!key) {
      i++;
      continue;
    }
    asked.insert(code.substr(at + 1, end - at - 1));
    i = end + 1;
  }
}

void everyTextTheProgramAsksFor() {
  // 'every text the program asks for exists'
  std::set<std::string> asked;
  size_t files = 0;
  for (const char* root : {"src", "external/progressive-engine/src"}) {
    if (!std::filesystem::is_directory(root)) continue;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
      const std::string path = entry.path().string();
      if (!entry.is_regular_file() || !(endsWith(path, ".cpp") || endsWith(path, ".h"))) continue;
      files++;
      asksFor(readFile(path), asked);
    }
  }
  // (the original looks for more than a hundred texts in its code; the port grows towards that – what must be
  // found today are the texts its own tables name: the buttons of keys.cpp, the words of violations.cpp)
  OK(files > 10 && asked.count("tbStarter") && asked.count("tbGas") && asked.count("ref.vehicle") && asked.count("ref.crane"), "the search does not find the texts the code asks for");
  {
    std::set<std::string> sample;
    asksFor("x = this->t(\"paused\"); y = tr( \"lesson.rbl.title\", lang); z = \"⋯ @tbMenu\"; q = split(\"a.b\"); w = \"@ not a key\"; str(\"menu\"); tr(\"v.\" + id)", sample);
    OK(sample == std::set<std::string>({"paused", "lesson.rbl.title", "tbMenu"}));
  }
  std::string missing;
  for (const std::string& k : asked) {
    // (2.2: the world editor's texts are a dictionary of their own – ui/editor/texts.h; editor_test looks at them)
    if (k.rfind("ed.", 0) == 0) continue;
    if (!en().has(k)) missing += (missing.empty() ? "" : ", ") + k;
  }
  EQ(missing, "", "asked for in the code, missing in the English texts");
}

// ============================================================================================
// tests/i18n/speechtext.test.ts
// ============================================================================================

std::string say(const std::string& key, const std::string& lang, const TrParams& p = {}) { return speakable(tr(key, lang, p), lang); }

void unitsAreReadAsWords() {
  // 'units are read as words, in the grammar of the language'
  EQ(speakable("In 200 m turn right", "en"), "In 200 metres turn right");
  EQ(speakable("Innerorts mindestens 1,5 m, außerorts mindestens 2 m.", "de"), "Innerorts mindestens 1,5 Meter, außerorts mindestens 2 Meter.");
  EQ(speakable("Za 200 m skręć w prawo", "pl"), "Za 200 metrów skręć w prawo");
  EQ(speakable("Через 200 м поверните", "ru"), "Через 200 метров поверните");
  EQ(speakable("Τουλάχιστον 1,5 m μέσα στην πόλη", "el"), "Τουλάχιστον 1,5 μέτρα μέσα στην πόλη");
  EQ(speakable("200 m先、右折", "ja"), "200 メートル先、右折");
  EQ(speakable("Mit 30 km/h, vorsichtig", "de"), "Mit 30 Kilometer pro Stunde, vorsichtig");
  EQ(speakable("30 km/h", "tr"), "saatte 30 kilometre");
  OK(!contains(speakable("30 km/h", "vi"), "/"));
  // (not a unit: a word that begins with the letter)
  EQ(speakable("5 min", "en"), "5 min");
  EQ(speakable("1 мин", "ru"), "1 мин");
}

void theExitOfARoundabout() {
  // 'the exit of a roundabout is an ordinal word in the right case'
  EQ(speakable("im Kreisverkehr die 2. Ausfahrt nehmen", "de"), "im Kreisverkehr die zweite Ausfahrt nehmen");
  EQ(speakable("en la rotonda, toma la 3.ª salida", "es"), "en la rotonda, toma la tercera salida");
  EQ(speakable("na kruhovém objezdu vyjeď 1. výjezdem", "cs"), "na kruhovém objezdu vyjeď prvním výjezdem");
  EQ(speakable("на круговом движении выберите 2-й съезд", "ru"), "на круговом движении выберите второй съезд");
  EQ(speakable("di bundaran ambil jalan keluar ke-1", "id"), "di bundaran ambil jalan keluar pertama");
  // (only before the noun: a full stop after a number stays one)
  EQ(speakable("Es sind 2. Dann weiter.", "de"), "Es sind 2. Dann weiter.");
}

void symbolsDashesQuotes() {
  // 'symbols, dashes, quotes and key codes are not read as such'
  EQ(speakable("Wer darf als Nächstes – du oder das weiße Auto?", "de"), "Wer darf als Nächstes, du oder das weiße Auto?");
  EQ(speakable("Am Schild „Vorfahrt gewähren“.", "de"), "Am Schild Vorfahrt gewähren.");
  EQ(speakable("in deinen toten Winkel (orange).", "de"), "in deinen toten Winkel, orange.");
  EQ(speakable("Press [[KeyG]] ★★☆ · then ↑", "en"), "Press G, then");
  EQ(speakable(LRI + "§ 37 StVO" + PDI, "de"), "§ 37 Straßenverkehrsordnung");
  // (the Persian zero-width non-joiner belongs to the words)
  EQ(speakable("می\342\200\214رسند", "fa"), "می\342\200\214رسند");
  EQ(speakable("Trả lời đúng 3/5", "vi"), "Trả lời đúng 3 trên 5");
}

void everyLanguageSpokenTextsClean() {
  // 'every language: the spoken texts come out clean'
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)));
    const std::string texts[] = {
        say("navIn", l.code, {{"d", 200}, {"what", tr("navRight", l.code)}}),
        say("navNow", l.code, {{"what", tr("navRoundabout", l.code, {{"n", 2}})}}),
        say("theory.overtake.2.why", l.code),
        say("theory.score", l.code, {{"right", 3}, {"count", 5}}),
        say("theory.roundabout.intro", l.code),
    };
    for (const std::string& s : texts) {
      OK(i18n::utf16Length(s) > 3, l.code + ": " + s);
      // /[{}[\]„“”«»–—]|\d\s?(m|м|م)(?![\p{L}])/u
      const std::u32string u = decodeUtf8(s);
      for (size_t i = 0; i < u.size(); i++) {
        const char32_t c = u[i];
        const bool sign = c == U'{' || c == U'}' || c == U'[' || c == U']' || c == 0x201E || c == 0x201C || c == 0x201D || c == 0xAB || c == 0xBB || c == 0x2013 || c == 0x2014;
        bool unit = false;
        if (i18n::isDigit(c)) {
          for (size_t at : {i + 1, i + 2}) {
            if (at == i + 2 && !(i + 1 < u.size() && i18n::isSpace(u[i + 1]))) continue;
            unit = unit || (at < u.size() && (u[at] == U'm' || u[at] == 0x43C || u[at] == 0x645) && !(at + 1 < u.size() && i18n::isLetter(u[at + 1])));
          }
        }
        OK(!sign && !unit, l.code + ": " + s);
      }
    }
  }
}

void longTextsAreCut() {
  // 'long texts are cut into pieces a voice reads in one go'
  std::string s;
  for (int i = 0; i < 30; i++) s += "Eins zwei drei. ";
  s = trim(s);
  const std::vector<std::string> parts = splitForSpeech(s, 60);
  OK(parts.size() > 1);
  for (const std::string& p : parts) OK(i18n::utf16Length(p) <= 60, p);
  EQ(join(parts, " "), s);
  // (a single long sentence: at its commas, else at a space)
  std::vector<std::string> list;
  for (int i = 0; i < 20; i++) list.push_back("part " + std::to_string(i));
  for (const std::string& p : splitForSpeech(join(list, ", "), 50)) OK(i18n::utf16Length(p) <= 50, p);
  std::string words;
  for (int i = 0; i < 60; i++) words += "word ";
  for (const std::string& p : splitForSpeech(trim(words), 50)) OK(i18n::utf16Length(p) <= 50, p);
  // (scripts without spaces)
  std::string zh;
  for (int i = 0; i < 10; i++) zh += "城区内至少1.5米。城区外至少2米。";
  const std::vector<std::string> zp = splitForSpeech(zh, 40);
  OK(zp.size() > 1);
  for (const std::string& p : zp) OK(i18n::utf16Length(p) <= 40, p);
  EQ(join(zp, ""), zh);
  // (short texts stay whole; the decimal point is no sentence end)
  OK(splitForSpeech("At least 1.5 metres. Go.") == std::vector<std::string>({"At least 1.5 metres. Go."}));
  OK(splitForSpeech("   ").empty());

  // (the port's own: lengths are counted as JavaScript counts them, and a character beyond U+FFFF stays whole)
  std::string faces;
  for (int i = 0; i < 12; i++) faces += "\xf0\x9f\x9a\x97";   // 12 × U+1F697, 24 units of UTF-16
  const std::vector<std::string> cars = splitForSpeech(faces, 9);
  OK(cars.size() == 3);
  for (const std::string& p : cars) OK(i18n::utf16Length(p) == 8, "four whole characters in each piece");
  EQ(join(cars, ""), faces);
}

// ============================================================================================
// The port's own
// ============================================================================================

void theReaderOfTheFiles() {
  Dict d;
  OK(i18n::parseDict("{}", d) && d.empty());
  OK(i18n::parseDict(" {\n\"b\" : \"1\",\n\"a\":\"2\" , \"10\":\"x\", \"2\":\"y\"}\n", d));
  // (the order of JavaScript: the keys that are numbers first, in their order, then the others as they were written)
  OK(d.keys() == std::vector<std::string>({"2", "10", "b", "a"}));
  // escapes: the short ones, a character by its number, one beyond U+FFFF by its two halves
  OK(i18n::parseDict("{\"k\":\"a\\\"b\\\\c\\/d\\n\\t\\u00e4\\u20AC\\ud83d\\ude97\"}", d));
  EQ(*d.find("k"), "a\"b\\c/d\n\tä€\xf0\x9f\x9a\x97");
  OK(i18n::parseDict("{\"a\":\"1\",\"a\":\"2\"}", d) && d.size() == 1 && *d.find("a") == "2", "the later of two wins, as in JavaScript");
  // what is not an object of texts is refused, and what was there stays
  for (const char* bad : {"", "[]", "{\"a\":1}", "{\"a\":\"1\",}", "{\"a\":\"1\"", "{\"a\":\"1\"} x", "{a:\"1\"}", "{\"a\":\"line\nbreak\"}", "{\"a\":\"\\x\"}", "{\"a\":\"\\u12\"}", "{\"a\" \"1\"}", "null"})
    OK(!i18n::parseDict(bad, d), std::string("taken for a file of texts: ") + bad);
  OK(d.size() == 1);
  // a value of any kind is stepped over where it is not asked for
  i18n::JsonCursor c("{\"a\":[1,-2.5e3,true,null,{\"b\":\"]\"}],\"c\":\"d\"}");
  std::string seen;
  OK(c.object([&](const std::string& name) {
    seen += name;
    return c.skip();
  }) && c.atEnd());
  EQ(seen, "ac");
  for (const char* bad : {"[1,]", "[01]", "[1.]", "[tru]", "{\"a\":}", "[-]"}) {
    i18n::JsonCursor broken(bad);
    OK(!(broken.skip() && broken.atEnd()), std::string("taken for JSON: ") + bad);
  }

  // Record: looked up, changed, taken away – the others keep their order
  Record<std::string> r = {{"x", "1"}, {"y", "2"}, {"z", "3"}};
  r.set("y", "two");
  OK(r.erase("x") && !r.erase("x") && !r.has("x") && r.find("x") == nullptr);
  r.set("7", "seven");
  r.set("x", "again");
  r.set("3", "three");
  OK(r.keys() == std::vector<std::string>({"3", "7", "y", "z", "x"}) && r.at("y") == "two" && r.size() == 5);
  OK(r.erase("3") && r.keys() == std::vector<std::string>({"7", "y", "z", "x"}) && *r.find("x") == "again");
  r.set("007", "no number");
  r.set("4294967295", "too great for an index");
  OK(r.keys() == std::vector<std::string>({"7", "y", "z", "x", "007", "4294967295"}));
  bool thrown = false;
  try {
    r.at("nothing");
  } catch (const std::out_of_range&) {
    thrown = true;
  }
  OK(thrown);
  OK(Record<std::string>({{"a", "1"}, {"b", "2"}}) == Record<std::string>({{"b", "2"}, {"a", "1"}}));
}

void theWordsOfTheLearningModes() {
  OK(EXAM_EN.questions.size() > 100 && EXAM_EN.danger.size() > 20 && EXAM_EN.signs.size() > 150);
  OK(EXAM_LANGS.size() == LANGS.size() && EXAM_LANGS[0] == "en");
  // the signs are read in the order of JavaScript: the numbers first ("101" … "720"), then "103-10" …
  OK(EXAM_EN.signs.keys()[0] == "101" && EXAM_EN.signs.has("1020-30") && EXAM_EN.signs.has("325.1"));
  {
    const std::vector<std::string> keys = EXAM_EN.signs.keys();
    size_t numbers = 0;
    while (numbers < keys.size() && keys[numbers].find_first_not_of("0123456789") == std::string::npos) numbers++;
    OK(numbers > 0 && numbers < keys.size());
    for (size_t i = 1; i < numbers; i++) OK(std::stoi(keys[i - 1]) < std::stoi(keys[i]));
    for (size_t i = numbers; i < keys.size(); i++) OK(keys[i].find_first_not_of("0123456789") != std::string::npos, keys[i]);
  }
  // asked for twice at once: both get the words (and the file is fetched once)
  {
    Task<ExamTexts> first = loadExamTexts("fr");
    Task<ExamTexts> second = loadExamTexts("fr");
    OK(!first.done() && !second.done() && plat::native::pending() == 1, "one request for both");
    OK(await(first).questions == await(second).questions && first.get().signs.at("205") != EXAM_EN.signs.at("205"));
  }
  // every language has the words of every question, sign and danger, answer by answer
  for (const std::string& lang : EXAM_LANGS) {
    const ExamTexts t = await(loadExamTexts(lang));
    OK(t.questions.keys() == EXAM_EN.questions.keys() && t.danger.keys() == EXAM_EN.danger.keys() && t.signs.keys() == EXAM_EN.signs.keys(), lang);
    for (const Record<ExamText>* part : {&t.questions, &t.danger}) {
      const Record<ExamText>& ref = part == &t.questions ? EXAM_EN.questions : EXAM_EN.danger;
      for (const auto& [id, w] : *part) OK(!w.q.empty() && !w.why.empty() && w.a.size() == ref.at(id).a.size(), lang + ": " + id);
    }
    if (lang != "en") OK(t.questions.at("dan01").q != EXAM_EN.questions.at("dan01").q, lang + ": its own words");
    // (its own file, not English beneath it)
    ExamTexts own;
    OK(i18n::parseExamTexts(readFile("web/lang/exam/" + lang + ".json"), own) && own.questions.size() == EXAM_EN.questions.size(), lang);
  }
  OK(await(loadExamTexts("xx")).questions == EXAM_EN.questions, "a language without words of its own: English");
  {
    // (asked for again: from what has arrived)
    Task<ExamTexts> again = loadExamTexts("de");
    OK(again.done() && again.get().signs.at("205") != EXAM_EN.signs.at("205"));
  }

  // tests/game/exam.test.ts: 'a translation lacking words falls back to English, answer by answer'
  const std::string id = EXAM_EN.questions.keys()[0];
  const ExamText& english = EXAM_EN.questions.at(id);
  ExamTexts own;
  own.questions.set(id, ExamText{"Frage?", {"Eins"}, ""});
  own.signs.set("205", "Vorfahrt gewähren");
  const ExamTexts t = withFallback(&own);
  EQ(t.questions.at(id).q, "Frage?");
  EQ(t.questions.at(id).a[0], "Eins");
  EQ(t.questions.at(id).a[1], english.a[1]);
  EQ(t.questions.at(id).why, english.why);
  EQ(t.signs.at("205"), "Vorfahrt gewähren");
  EQ(t.signs.at("206"), EXAM_EN.signs.at("206"));
  OK(t.danger.size() == EXAM_EN.danger.size());
  OK(t.questions.keys() == EXAM_EN.questions.keys() && t.signs.keys() == EXAM_EN.signs.keys(), "the order is English's");
  OK(withFallback(nullptr).questions == EXAM_EN.questions);
  // (a question English does not have is taken as it is; a new sign goes where JavaScript puts it)
  own.questions.set("new1", ExamText{"Neu?", {"a", "b"}, "weil"});
  own.signs.set("100", "vor allen");
  own.signs.set("x-1", "hinter allen");
  const ExamTexts more = withFallback(&own);
  OK(more.questions.keys().back() == "new1" && more.questions.at("new1").a.size() == 2);
  OK(more.signs.keys()[0] == "100" && more.signs.keys().back() == "x-1");

  // a file that is not of the shape is no words (and English is shown)
  ExamTexts keep;
  for (const char* bad : {"", "[]", "{\"questions\":[]}", "{\"signs\":{\"205\":5}}", "{\"questions\":{\"a\":{\"q\":1}}}", "{\"danger\":{\"a\":{\"a\":\"x\"}}}"}) OK(!i18n::parseExamTexts(bad, keep), bad);
  OK(i18n::parseExamTexts("{\"more\":[1,2],\"questions\":{\"a\":{\"why\":\"w\",\"extra\":null,\"a\":[\"1\",\"2\"]}}}", keep) && keep.questions.at("a").a.size() == 2 && keep.questions.at("a").q.empty());
}

void theCitations() {
  // tests/game/playtest.test.ts: 'every citation of the StVO leads to the text of its paragraph'
  auto same = [](const CitationPart& p, const std::string& text, const std::optional<std::string>& url) { return p.text == text && p.url == url; };
  {
    const std::vector<CitationPart> p = citationParts("§ 37 Abs. 2 StVO");
    OK(p.size() == 2 && same(p[0], "§ 37 Abs. 2", "https://www.gesetze-im-internet.de/stvo_2013/__37.html") && same(p[1], " StVO", std::nullopt));
  }
  {
    std::string linked;
    for (const CitationPart& p : citationParts("§ 1 Abs. 2, § 3 Abs. 2a StVO"))
      if (p.url) linked += p.text + "→" + p.url->substr(p.url->rfind('/') + 1) + ";";
    EQ(linked, "§ 1 Abs. 2→__1.html;§ 3 Abs. 2a→__3.html;");
  }
  EQ(citationParts("§ 21a Abs. 1 StVO")[0].url.value(), "https://www.gesetze-im-internet.de/stvo_2013/__21a.html");
  OK(same(citationParts("§ 9 Abs. 1, Abs. 3 StVO")[0], "§ 9 Abs. 1, Abs. 3", "https://www.gesetze-im-internet.de/stvo_2013/__9.html"));
  OK(same(citationParts("Anlage 2 StVO, Zeichen 206")[0], "Anlage 2", "https://www.gesetze-im-internet.de/stvo_2013/anlage_2.html"));
  for (const auto& [id, ref] : VIOLATION_REFS) {
    const std::vector<CitationPart> parts = citationParts(ref);
    std::string whole;
    bool link = false;
    for (const CitationPart& p : parts) {
      whole += p.text;
      link = link || p.url.has_value();
      if (!p.url) continue;
      // (the StVO, or – for the tasks of the truck test – the annex of the driving-licence regulation)
      // /^https:\/\/www\.gesetze-im-internet\.de\/(stvo_2013\/(__\d+[a-z]?|anlage_\d)|fev_2010\/anlage_\d|strabbo_1987\/__\d+)\.html$/
      const std::string& u = *p.url;
      const std::string site = "https://www.gesetze-im-internet.de/";
      OK(startsWith(u, site) && endsWith(u, ".html"), u);
      const std::string page = u.substr(site.size(), u.size() - site.size() - 5);
      auto digits = [](const std::string& s, size_t from, bool letter) {
        size_t i = from;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') i++;
        if (i == from) return false;
        if (letter && i < s.size() && s[i] >= 'a' && s[i] <= 'z') i++;
        return i == s.size();
      };
      const bool known = (startsWith(page, "stvo_2013/__") && digits(page, 12, true)) || (startsWith(page, "stvo_2013/anlage_") && page.size() == 18 && digits(page, 17, false)) ||
                         (startsWith(page, "fev_2010/anlage_") && page.size() == 17 && digits(page, 16, false)) || (startsWith(page, "strabbo_1987/__") && digits(page, 15, false)) ||
                         // 2.2.0 (issue #3 item 1): the aeroplane's crash cites the air traffic regulations
                         (startsWith(page, "luftvo_2015/__") && digits(page, 14, false));
      OK(known, id + ": " + u);
    }
    EQ(whole, ref, id + ": nothing of the citation is lost");
    if (contains(ref, "§") || contains(ref, "Anlage")) OK(link, id + ": \"" + ref + "\" has no link");
  }
  // (the tram's rules link to the tram regulation)
  EQ(citationParts("§ 54 Abs. 2 BOStrab")[0].url.value(), "https://www.gesetze-im-internet.de/strabbo_1987/__54.html");

  // tests/game/ce.test.ts: 'the faults of the truck lessons cite the test regulations and the StVO, with links'
  const std::vector<CitationPart> fev = citationParts(VIOLATION_REFS.at("ceAir"));
  EQ(fev[0].text, "Anlage 7");
  EQ(fev[0].url.value(), "https://www.gesetze-im-internet.de/fev_2010/anlage_7.html");
  // an annex of the StVO still leads to the StVO
  EQ(citationParts("Anlage 3 StVO, Zeichen 325.1")[0].url.value(), "https://www.gesetze-im-internet.de/stvo_2013/anlage_3.html");
  {
    std::string urls;
    for (const CitationPart& p : citationParts(VIOLATION_REFS.at("truckSpeed")))
      if (p.url) urls += *p.url + " ";
    EQ(urls, "https://www.gesetze-im-internet.de/stvo_2013/__3.html https://www.gesetze-im-internet.de/stvo_2013/__18.html ");
  }
  EQ(citationParts(VIOLATION_REFS.at("truckRightTurn"))[0].url.value(), "https://www.gesetze-im-internet.de/stvo_2013/__9.html");

  // tests/game/theoryscenes.test.ts: the criminal code for first aid
  {
    std::vector<std::string> urls;
    for (const CitationPart& p : citationParts("§ 34 Abs. 1 StVO, § 323c StGB"))
      if (p.url) urls.push_back(*p.url);
    OK(urls.size() == 2 && urls[0] == "https://www.gesetze-im-internet.de/stvo_2013/__34.html" && urls[1] == "https://www.gesetze-im-internet.de/stgb/__323c.html");
  }
  OK(citationParts("").empty() && citationParts("Zusatzzeichen 1020-30").size() == 1 && !citationParts("Zusatzzeichen 1020-30")[0].url);
  // (the table itself: in the order of the original's, each id once)
  OK(VIOLATION_REFS.size() > 120 && VIOLATION_REFS.keys()[0] == "speed" && VIOLATION_REFS.at("stall") == "@ref.vehicle");
}

/** what a call that Intl refuses says */
template <class F>
std::string refused(F call) {
  try {
    call();
  } catch (const plat::IntlError& e) {
    return e.what();
  }
  return "";
}

void theNativeHostsIntl() {
  using plat::formatDate;
  using plat::formatList;
  using plat::formatNumber;
  // numbers: the signs of the language, rounded as a browser rounds (1.005 is "1.01", 1.45 is "1.5")
  EQ(formatNumber(1234.5678, "de-DE"), "1.234,568");
  EQ(formatNumber(1234.5678, "en-GB"), "1,234.568");
  EQ(formatNumber(1.45, "de-DE", {.minimumFractionDigits = 1, .maximumFractionDigits = 1, .numberingSystem = "latn"}), "1,5");
  EQ(formatNumber(1.005, "en", {.maximumFractionDigits = 2}), "1.01");
  EQ(formatNumber(3, "de-DE", {.minimumFractionDigits = 1}), "3,0");
  EQ(formatNumber(-0.04, "en-GB", {.minimumFractionDigits = 1, .maximumFractionDigits = 1}), "-0.0");
  EQ(formatNumber(1234.5, "es-ES") + " " + formatNumber(12345.5, "es-ES"), "1234,5 12.345,5", "Spanish groups from five digits on");
  EQ(formatNumber(1234567.5, "fr-FR"), "1\xe2\x80\xaf" "234\xe2\x80\xaf" "567,5");
  EQ(formatNumber(1234567, "hi-IN"), "12,34,567");
  EQ(formatNumber(12.5, "bn-BD"), "\xe0\xa7\xa7\xe0\xa7\xa8.\xe0\xa7\xab", "the language's own digits …");
  EQ(formatNumber(12.5, "bn-BD", {.numberingSystem = "latn"}), "12.5", "… unless Western ones are asked for");
  // tests/game/releases.test.ts: the words of a version's size
  EQ(formatNumber(172000, "en-GB", {.numberingSystem = "latn"}), "172,000");
  EQ(formatNumber(120400, "en-GB", {.notation = "compact", .maximumSignificantDigits = 3, .numberingSystem = "latn"}), "120k");
  EQ(formatNumber(17000, "en-GB", {.notation = "compact", .maximumSignificantDigits = 3, .numberingSystem = "latn"}), "17k");
  EQ(formatNumber(11.6, "en-GB", {.minimumFractionDigits = 1, .maximumFractionDigits = 1, .numberingSystem = "latn"}), "11.6");
  EQ(formatNumber(1.45, "de-DE", {.minimumFractionDigits = 1, .maximumFractionDigits = 1, .numberingSystem = "latn"}) + " MB", "1,5 MB");
  EQ(formatNumber(1234567, "de-DE", {.notation = "compact", .maximumSignificantDigits = 3}), "1,23" + NBSP + "Mio.");
  EQ(formatNumber(999999, "en", {.notation = "compact"}), "1M");
  // quantities: the plural form of the language
  EQ(formatNumber(1, "en-GB", {.style = "unit", .unit = "meter", .unitDisplay = "long"}), "1 metre");
  EQ(formatNumber(21, "ru-RU", {.style = "unit", .unit = "kilometer", .unitDisplay = "long"}), "21 километр");
  EQ(formatNumber(22, "ru-RU", {.style = "unit", .unit = "kilometer", .unitDisplay = "long"}), "22 километра");
  EQ(formatNumber(25, "ru-RU", {.style = "unit", .unit = "kilometer", .unitDisplay = "long"}), "25 километров");
  EQ(formatNumber(5.1, "zh-CN", {.style = "unit", .unit = "kilometer"}), "5.1公里");
  // … in every language of the game: a length in words, for numbers of each plural form the language has
  // (what a browser's Intl answers – CLDR; the plural rules themselves are written out in intl_native.cpp)
  {
    const double lengths[] = {0, 1, 2, 3, 5, 11, 12, 21, 22, 25, 100, 101, 102, 111, 1.5, 0.5, 2.5, 1000000};
    const std::pair<const char*, const char*> METRES[] = {
      {"de-DE", "0 Meter|1 Meter|2 Meter|3 Meter|5 Meter|11 Meter|12 Meter|21 Meter|22 Meter|25 Meter|100 Meter|101 Meter|102 Meter|111 Meter|1,5 Meter|0,5 Meter|2,5 Meter|1.000.000 Meter"},
      {"en-GB", "0 metres|1 metre|2 metres|3 metres|5 metres|11 metres|12 metres|21 metres|22 metres|25 metres|100 metres|101 metres|102 metres|111 metres|1.5 metres|0.5 metres|2.5 metres|1,000,000 metres"},
      {"id-ID", "0 meter|1 meter|2 meter|3 meter|5 meter|11 meter|12 meter|21 meter|22 meter|25 meter|100 meter|101 meter|102 meter|111 meter|1,5 meter|0,5 meter|2,5 meter|1.000.000 meter"},
      {"cs-CZ", "0 metrů|1 metr|2 metry|3 metry|5 metrů|11 metrů|12 metrů|21 metrů|22 metrů|25 metrů|100 metrů|101 metrů|102 metrů|111 metrů|1,5 metru|0,5 metru|2,5 metru|1\302\240000\302\240000 metrů"},
      {"es-ES", "0 metros|1 metro|2 metros|3 metros|5 metros|11 metros|12 metros|21 metros|22 metros|25 metros|100 metros|101 metros|102 metros|111 metros|1,5 metros|0,5 metros|2,5 metros|1.000.000 metros"},
      {"fr-FR", "0\302\240mètre|1\302\240mètre|2\302\240mètres|3\302\240mètres|5\302\240mètres|11\302\240mètres|12\302\240mètres|21\302\240mètres|22\302\240mètres|25\302\240mètres|100\302\240mètres|101\302\240mètres|102\302\240mètres|111\302\240mètres|1,5\302\240mètre|0,5\302\240mètre|2,5\302\240mètres|1\342\200\257000\342\200\257000\302\240mètres"},
      {"hr-HR", "0 metara|1 metar|2 metra|3 metra|5 metara|11 metara|12 metara|21 metar|22 metra|25 metara|100 metara|101 metar|102 metra|111 metara|1,5 metara|0,5 metara|2,5 metara|1.000.000 metara"},
      {"it-IT", "0 metri|1 metro|2 metri|3 metri|5 metri|11 metri|12 metri|21 metri|22 metri|25 metri|100 metri|101 metri|102 metri|111 metri|1,5 metri|0,5 metri|2,5 metri|1.000.000 metri"},
      {"hu-HU", "0 méter|1 méter|2 méter|3 méter|5 méter|11 méter|12 méter|21 méter|22 méter|25 méter|100 méter|101 méter|102 méter|111 méter|1,5 méter|0,5 méter|2,5 méter|1\302\240000\302\240000 méter"},
      {"nl-NL", "0 meter|1 meter|2 meter|3 meter|5 meter|11 meter|12 meter|21 meter|22 meter|25 meter|100 meter|101 meter|102 meter|111 meter|1,5 meter|0,5 meter|2,5 meter|1.000.000 meter"},
      {"pl-PL", "0 metrów|1 metr|2 metry|3 metry|5 metrów|11 metrów|12 metrów|21 metrów|22 metry|25 metrów|100 metrów|101 metrów|102 metry|111 metrów|1,5 metra|0,5 metra|2,5 metra|1\302\240000\302\240000 metrów"},
      {"pt-PT", "0 metros|1 metro|2 metros|3 metros|5 metros|11 metros|12 metros|21 metros|22 metros|25 metros|100 metros|101 metros|102 metros|111 metros|1,5 metros|0,5 metros|2,5 metros|1\302\240000\302\240000 metros"},
      {"ro-RO", "0 metri|1 metru|2 metri|3 metri|5 metri|11 metri|12 metri|21 de metri|22 de metri|25 de metri|100 de metri|101 metri|102 metri|111 metri|1,5 metri|0,5 metri|2,5 metri|1.000.000 de metri"},
      {"sq-AL", "0 metra|1 metër|2 metra|3 metra|5 metra|11 metra|12 metra|21 metra|22 metra|25 metra|100 metra|101 metra|102 metra|111 metra|1,5 metra|0,5 metra|2,5 metra|1\302\240000\302\240000 metra"},
      {"vi-VN", "0 mét|1 mét|2 mét|3 mét|5 mét|11 mét|12 mét|21 mét|22 mét|25 mét|100 mét|101 mét|102 mét|111 mét|1,5 mét|0,5 mét|2,5 mét|1.000.000 mét"},
      {"tr-TR", "0 metre|1 metre|2 metre|3 metre|5 metre|11 metre|12 metre|21 metre|22 metre|25 metre|100 metre|101 metre|102 metre|111 metre|1,5 metre|0,5 metre|2,5 metre|1.000.000 metre"},
      {"el-GR", "0 μέτρα|1 μέτρο|2 μέτρα|3 μέτρα|5 μέτρα|11 μέτρα|12 μέτρα|21 μέτρα|22 μέτρα|25 μέτρα|100 μέτρα|101 μέτρα|102 μέτρα|111 μέτρα|1,5 μέτρα|0,5 μέτρα|2,5 μέτρα|1.000.000 μέτρα"},
      {"bg-BG", "0 метра|1 метър|2 метра|3 метра|5 метра|11 метра|12 метра|21 метра|22 метра|25 метра|100 метра|101 метра|102 метра|111 метра|1,5 метра|0,5 метра|2,5 метра|1\302\240000\302\240000 метра"},
      {"ru-RU", "0 метров|1 метр|2 метра|3 метра|5 метров|11 метров|12 метров|21 метр|22 метра|25 метров|100 метров|101 метр|102 метра|111 метров|1,5 метра|0,5 метра|2,5 метра|1\302\240000\302\240000 метров"},
      {"uk-UA", "0 метрів|1 метр|2 метри|3 метри|5 метрів|11 метрів|12 метрів|21 метр|22 метри|25 метрів|100 метрів|101 метр|102 метри|111 метрів|1,5 метра|0,5 метра|2,5 метра|1\302\240000\302\240000 метрів"},
      {"ar", "0 متر|متر|2 متر|3 أمتار|5 أمتار|11 مترًا|12 مترًا|21 مترًا|22 مترًا|25 مترًا|100 متر|101 متر|102 متر|111 مترًا|1.5 متر|0.5 متر|2.5 متر|1,000,000 متر"},
      {"fa-IR", "0 متر|1 متر|2 متر|3 متر|5 متر|11 متر|12 متر|21 متر|22 متر|25 متر|100 متر|101 متر|102 متر|111 متر|1.5 متر|0.5 متر|2.5 متر|1,000,000 متر"},
      {"ur-PK", "0 میٹر|1 میٹر|2 میٹر|3 میٹر|5 میٹر|11 میٹر|12 میٹر|21 میٹر|22 میٹر|25 میٹر|100 میٹر|101 میٹر|102 میٹر|111 میٹر|1.5 میٹر|0.5 میٹر|2.5 میٹر|1,000,000 میٹر"},
      {"hi-IN", "0 मीटर|1 मीटर|2 मीटर|3 मीटर|5 मीटर|11 मीटर|12 मीटर|21 मीटर|22 मीटर|25 मीटर|100 मीटर|101 मीटर|102 मीटर|111 मीटर|1.5 मीटर|0.5 मीटर|2.5 मीटर|10,00,000 मीटर"},
      {"bn-BD", "0 মিটার|1 মিটার|2 মিটার|3 মিটার|5 মিটার|11 মিটার|12 মিটার|21 মিটার|22 মিটার|25 মিটার|100 মিটার|101 মিটার|102 মিটার|111 মিটার|1.5 মিটার|0.5 মিটার|2.5 মিটার|10,00,000 মিটার"},
      {"zh-CN", "0米|1米|2米|3米|5米|11米|12米|21米|22米|25米|100米|101米|102米|111米|1.5米|0.5米|2.5米|1,000,000米"},
      {"ja-JP", "0 メートル|1 メートル|2 メートル|3 メートル|5 メートル|11 メートル|12 メートル|21 メートル|22 メートル|25 メートル|100 メートル|101 メートル|102 メートル|111 メートル|1.5 メートル|0.5 メートル|2.5 メートル|1,000,000 メートル"},
      {"ko-KR", "0미터|1미터|2미터|3미터|5미터|11미터|12미터|21미터|22미터|25미터|100미터|101미터|102미터|111미터|1.5미터|0.5미터|2.5미터|1,000,000미터"},
    };
    OK(std::size(METRES) == LANGS.size(), "a language without its line here");
    for (size_t i = 0; i < std::size(METRES); i++) {
      const auto& [locale, wanted] = METRES[i];
      EQ(locale, LANGS[i].locale);
      std::string is;
      for (double v : lengths) is += (is.empty() ? "" : "|") + formatNumber(v, locale, {.style = "unit", .unit = "meter", .unitDisplay = "long", .maximumFractionDigits = 2, .numberingSystem = "latn"});
      EQ(is, wanted, locale);
    }
  }
  OK(refused([] { formatNumber(1, "de", {.style = "unit", .unit = "parsec"}); }) != "");
  OK(refused([] { formatNumber(1, "de", {.style = "unit"}); }) != "");
  OK(refused([] { formatNumber(1, "de_DE"); }) == "Invalid language tag: de_DE");
  OK(refused([] { formatNumber(1, "de", {.minimumFractionDigits = 3, .maximumFractionDigits = 1}); }) != "");

  // dates (the clock of this host is Germany's: plat::timezoneOffsetMin)
  const double evening = 1795192200000.0;   // 2026-11-20 17:30 in Germany (16:30 UTC), a Friday
  EQ(formatDate(evening, "de-DE"), "20.11.2026");
  EQ(formatDate(evening, "en-GB"), "20/11/2026");
  EQ(formatDate(evening, "de-DE", {.day = "numeric", .month = "long", .year = "numeric"}), "20. November 2026");
  EQ(formatDate(evening, "de-DE", {.day = "numeric", .month = "long", .year = "numeric", .hour = "numeric", .minute = "2-digit"}), "20. November 2026 um 17:30");
  EQ(formatDate(evening, "en-GB", {.day = "numeric", .month = "long", .year = "numeric", .hour = "numeric", .minute = "2-digit"}), "20 November 2026 at 17:30");
  EQ(formatDate(evening, "de-DE", {.dateStyle = "medium", .timeStyle = "short"}), "20.11.2026, 17:30");
  EQ(formatDate(evening, "en-GB", {.dateStyle = "medium", .timeStyle = "short", .numberingSystem = "latn", .calendar = "gregory"}), "20 Nov 2026, 17:30");
  EQ(formatDate(evening, "en-US", {.timeStyle = "short"}), "5:30 PM");
  // tests/ui/arcade.test.ts: the clock in the HUD names the day and the hour
  EQ(formatDate(evening, "de-DE", {.weekday = "short", .day = "numeric", .month = "numeric", .hour = "2-digit", .minute = "2-digit"}), "Fr., 20.11., 17:30");
  EQ(formatDate(evening, "en-GB", {.hour = "2-digit", .minute = "2-digit"}), "17:30");
  EQ(formatDate(evening, "de-DE", {.hour = "2-digit", .minute = "2-digit", .timeZone = "UTC"}), "16:30");
  // tests/game/versions.test.ts: the day as it was in Germany
  EQ(formatDate(1795215600000.0, "en-CA", {.day = "2-digit", .month = "2-digit", .year = "numeric", .timeZone = "Europe/Berlin"}), "2026-11-21", "23:00 UTC is the next day in Germany");
  EQ(formatDate(evening, "fr-FR", {.month = "long", .year = "numeric"}), "November 2026", "a language this host has no dates of: English");
  OK(refused([] { formatDate(JS_NAN, "de"); }) == "Invalid time value");
  OK(refused([] { formatDate(0, "de", {.dateStyle = "medium", .year = "numeric"}); }) != "");
  OK(refused([] { formatDate(0, "de", {.timeZone = "Mars/Phobos"}); }) != "");
  OK(contains(refused([] { formatDate(0, "de", {.hour = "numeric"}); }), "not known to the native host"), "what this host does not know it says so");

  // lists
  EQ(formatList({"Licht", "Reifen", "Spiegel"}, "de-DE", {.style = "long", .type = "conjunction"}), "Licht, Reifen und Spiegel");
  EQ(formatList({"lights", "tyres", "mirrors"}, "en-GB") + "|" + formatList({"lights", "tyres", "mirrors"}, "en"), "lights, tyres and mirrors|lights, tyres, and mirrors");
  EQ(formatList({}, "de") + "|" + formatList({"a"}, "de") + "|" + formatList({"a", "b"}, "de"), "|a|a und b");
  OK(refused([] { formatList({"a"}, "de", {.type = "weird"}); }) != "");

  // the options as the browser side takes them
  EQ(plat::optionsJson(plat::NumberFormat{}), "{}");
  EQ(plat::optionsJson(plat::NumberFormat{.style = "unit", .unit = "meter", .unitDisplay = "long", .maximumFractionDigits = 2, .numberingSystem = "latn"}),
     "{\"style\":\"unit\",\"unit\":\"meter\",\"unitDisplay\":\"long\",\"maximumFractionDigits\":2,\"numberingSystem\":\"latn\"}");
  EQ(plat::optionsJson(plat::DateTimeFormat{.month = "long", .year = "numeric", .timeZone = "UTC"}), "{\"month\":\"long\",\"year\":\"numeric\",\"timeZone\":\"UTC\"}");
  EQ(plat::optionsJson(plat::ListFormat{.style = "long", .type = "conjunction"}), "{\"style\":\"long\",\"type\":\"conjunction\"}");
}

// ============================================================================================
// The comparison with the original: the port's answers to what tools/i18n-export.mjs --answers
// asked the original (the same lines, in the same order – exportAnswers() there).
// ============================================================================================

std::string esc(const std::string& s) {
  std::string out;
  for (char c : s) {
    if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else if (c == '\t') out += "\\t";
    else out += c;
  }
  return out;
}
std::string unesc(const std::string& s) {
  std::string out;
  for (size_t i = 0; i < s.size(); i++) {
    if (s[i] == '\\' && i + 1 < s.size()) {
      i++;
      out += s[i] == 'n' ? '\n' : s[i] == 'r' ? '\r' : s[i] == 't' ? '\t' : s[i];
    } else out += s[i];
  }
  return out;
}
/** the lines of a file of dir/in, as they were before they were written */
std::vector<std::string> linesAsked(const std::string& path) {
  std::vector<std::string> out = split(readFile(path), "\n");
  if (!out.empty()) out.pop_back();
  for (std::string& line : out) line = unesc(line);
  return out;
}

/** the values a text is filled with: a number, a word, a text with signs in it – by the place of each placeholder in the English text */
TrParams paramsOf(const std::string& key) {
  TrParams p;
  const std::string* text = en().find(key);
  if (!text) return p;
  std::vector<std::string> seen;
  const std::string& s = *text;
  int i = 0;
  for (size_t at = 0; at < s.size(); at++) {
    if (s[at] != '{') continue;
    size_t j = at + 1;
    while (j < s.size() && wordChar(s[j])) j++;
    if (j == at + 1 || j >= s.size() || s[j] != '}') continue;
    const std::string name = s.substr(at + 1, j - at - 1);
    at = j;
    if (std::find(seen.begin(), seen.end(), name) != seen.end()) continue;
    seen.push_back(name);
    if (i % 3 == 0) p.add({name, 12.5});
    else if (i % 3 == 1) p.add({name, "<" + name + ">"});
    else p.add({name, "a $& b {d} c"});
    i++;
  }
  return p;
}

void answers(const std::string& dir) {
  const std::string US = "\x1f";
  std::filesystem::create_directories(dir + "/port");
  auto write = [&](const std::string& name, const std::string& text) {
    std::ofstream f(dir + "/port/" + name, std::ios::binary);
    f << text;
    OK(static_cast<bool>(f), dir + "/port/" + name + " cannot be written");
  };
  plat::native::mount("http://localhost/lang/", "web/lang/");
  std::vector<std::string> codes;
  for (const LangInfo& l : LANGS) {
    OK(await(loadLang(l.code)), l.code);
    codes.push_back(l.code);
  }
  std::vector<std::string> withUnknown = codes;
  withUnknown.push_back("xx");
  const std::vector<std::string> keys = en().keys();

  // every text of every language (and of one that is not there), with keys and with the buttons of a touch screen
  {
    std::string out;
    std::vector<std::string> all = keys;
    all.push_back("no.such.key");
    for (const std::string& l : withUnknown) {
      for (const std::string& k : all) {
        const TrParams p = paramsOf(k);
        setKeyStyle(KeyStyle::Keys);
        const std::string a = tr(k, l, p);
        setKeyStyle(KeyStyle::Touch);
        const std::string b = tr(k, l, p);
        out += l + "\t" + k + "\t" + esc(a) + "\t" + (a == b ? "=" : esc(b)) + "\n";
      }
    }
    setKeyStyle(KeyStyle::Keys);
    write("tr.txt", out);
  }

  // the same texts ready to be read out and cut into pieces – and texts made to be hard
  {
    std::string out;
    const std::vector<std::string> hard = linesAsked(dir + "/in/hard.txt");
    auto row = [&](const std::string& l, const std::string& k, const std::string& text) {
      out += l + "\t" + k + "\t" + esc(speakable(text, l));
      // (a character beyond U+FFFF is cut in two by the original where the port keeps it whole: such a text is not cut here)
      bool beyond = false;
      for (char32_t c : decodeUtf8(text)) beyond = beyond || c > 0xFFFF;
      if (beyond) out += "\t-";
      else
        for (int size : {180, 60, 25, 7, 1}) out += "\t" + esc(join(splitForSpeech(text, size), US));
      out += "\n";
    };
    for (const std::string& l : codes) {
      for (const std::string& k : keys) row(l, k, tr(k, l, paramsOf(k)));
      for (size_t i = 0; i < hard.size(); i++) row(l, "hard" + std::to_string(i), hard[i]);
    }
    write("speak.txt", out);
  }

  // rules, lessons, quantities, citations, the choice of a language, the names of the keys
  {
    std::string out;
    for (const std::string& l : withUnknown) {
      std::vector<std::string> ids = VIOLATION_REFS.keys();
      ids.push_back("nothing");
      for (const std::string& id : ids)
        out += "ref\t" + l + "\t" + id + "\t" + esc(violationRef(id, l)) + "\t" + esc(violationTitle(id, l, {{"speed", 62}, {"limit", 50}, {"n", 3}})) + "\t" + esc(violationWhy(id, l)) + "\n";
      for (const char* id : {"basics", "rbl", "motorway", "ceExam", "nope"}) out += "lesson\t" + l + "\t" + id + "\t" + esc(lessonTitle(id, l)) + "\t" + esc(lessonIntro(id, l)) + "\n";
      out += "lang\t" + l + "\t" + (isRtl(l) ? "true" : "false") + "\t" + localeOf(l) + "\t" + langInfo(l).name + "\n";
      const std::pair<double, int> quantities[] = {{5.12, 1}, {1234.5, 1}, {7, 0}, {35, 0}, {0.4, 0}, {1, 0}, {2, 2}, {21, 0}, {1e6, 0}, {-3.5, 1}};
      const std::pair<Unit, const char*> units[] = {{Unit::Kilometer, "kilometer"}, {Unit::Meter, "meter"}, {Unit::Minute, "minute"}};
      for (const auto& [v, d] : quantities)
        for (const auto& [u, name] : units) out += "unit\t" + l + "\t" + jsStr(v) + "\t" + std::to_string(d) + "\t" + name + "\t" + esc(formatUnit(v, u, l, d)) + "\n";
      // (the native host has the dates of German and English): 17 May 2023, 1970, the last minute of 2026, 29 February 2024
      if (l == "de" || l == "en" || l == "xx")
        for (double t : {1684281600000.0, 0.0, 1798761540000.0, 1709164800000.0}) out += "month\t" + l + "\t" + jsStr(t) + "\t" + esc(formatMonth(t, l)) + "\n";
    }
    for (const std::string& t : linesAsked(dir + "/in/cited.txt")) {
      out += "cite\t" + esc(t) + "\t";
      for (const CitationPart& part : citationParts(t)) out += "[" + esc(part.text) + "|" + (part.url ? *part.url : "-") + "]";
      out += "\n";
    }
    for (const std::string& list : linesAsked(dir + "/in/preferred.txt")) out += "pick\t" + list + "\t" + pickLang(list.empty() ? std::vector<std::string>{} : split(list, ",")) + "\n";
    std::vector<std::string> keyCodes = {"Space", "Enter", "NumpadEnter", "ShiftLeft", "ShiftRight", "Escape", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Digit0",
                                         "Digit1", "Digit9", "Period", "F1", "F12", "Tab", "Comma", "Key", "Digit", ""};
    for (char c = 'A'; c <= 'Z'; c++) keyCodes.push_back(std::string("Key") + c);
    for (const std::string& l : withUnknown) {
      std::vector<std::string> names, touch;
      for (const std::string& c : keyCodes) {
        names.push_back(esc(keyName(c, l)));
        touch.push_back(esc(touchLabel(c, l, [&](std::string_view k) { return tr(k, l); })));
      }
      out += "keys\t" + l + "\t" + join(names, " ") + "\t" + join(touch, US) + "\n";
    }
    write("misc.txt", out);
  }

  // the words of the learning modes, in every language that has them and in one that has not
  {
    std::string out;
    std::vector<std::string> langs = EXAM_LANGS;
    langs.push_back("xx");
    for (const std::string& l : langs) {
      const ExamTexts t = await(loadExamTexts(l));
      const std::pair<const Record<ExamText>*, const char*> parts[] = {{&t.questions, "questions"}, {&t.danger, "danger"}};
      for (const auto& [part, name] : parts) {
        for (const auto& [id, w] : *part) {
          std::vector<std::string> a;
          for (const std::string& x : w.a) a.push_back(esc(x));
          out += l + "\t" + name + "\t" + id + "\t" + esc(w.q) + "\t" + join(a, US) + "\t" + esc(w.why) + "\n";
        }
      }
      for (const auto& [id, w] : t.signs) out += l + "\tsigns\t" + id + "\t" + esc(w) + "\n";
    }
    write("exam.txt", out);
  }

  // the checker: every language, languages taken for one another, and a translation spoilt in many ways
  {
    std::string out;
    auto say = [&](const std::string& name, const Report& r) {
      out += "# " + name + ": " + std::to_string(r.errors.size()) + " errors, " + std::to_string(r.warnings.size()) + " warnings\n";
      for (const std::string& e : r.errors) out += "E " + esc(e) + "\n";
      for (const std::string& w : r.warnings) out += "W " + esc(w) + "\n";
    };
    for (const std::string& l : codes) say(l, checkDict(l, *dictOf(l)));
    const std::pair<const char*, const char*> pairs[] = {{"ru", "en"}, {"de", "fr"}, {"zh", "ja"}, {"ja", "de"}, {"xx", "de"}, {"en", "de"}, {"el", "ru"}, {"ar", "fa"},
                                                         {"ko", "zh"}, {"hi", "bn"}, {"fr", "en"}, {"uk", "ru"}, {"bn", "hi"}, {"fa", "ur"}, {"tr", "vi"}, {"bg", "el"}};
    for (const auto& [code, other] : pairs) say(std::string(code) + " with the texts of " + other, checkDict(code, *dictOf(other)));
    say("fr against de", checkDict("fr", *dictOf("fr"), *dictOf("de")));
    Dict spoilt;
    OK(i18n::parseDict(trim(readFile(dir + "/in/spoilt.json")), spoilt));
    for (const char* code : {"xx", "de", "zh", "ru", "en"}) say(std::string(code) + " with spoilt texts", checkDict(code, spoilt));
    write("check.txt", out);
  }
  std::printf("i18n_test: the port's answers are in %s/port\n", dir.c_str());
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--answers") {
    answers(argv[2]);
    return 0;
  }
  // the port's own: the files, and what is compiled in
  loadsOnlyWhatIsThere();
  theReaderOfTheFiles();
  // tests/i18n/i18n.test.ts
  everyLanguageFileIsRegistered();
  theFilesAreTheProgramsOwn();
  everyLanguageIsComplete();
  theCatalogueOfFaultsAndTheLessons();
  textsPlaceholdersFallback();
  keysAreNamed();
  theLanguageIsChosen();
  rightToLeft();
  theGamesName();
  theCheckerFindsWhatCanGoWrong();
  // v23-old: the rules strictly, on the game's texts and the world editor's
  theStrictRulesStillFind();
  theTextsAreCleanThroughout();
  quantitiesAndDates();
  everyTextTheProgramAsksFor();
  // tests/i18n/speechtext.test.ts
  unitsAreReadAsWords();
  theExitOfARoundabout();
  symbolsDashesQuotes();
  everyLanguageSpokenTextsClean();
  longTextsAreCut();
  // the port's own: the words of the learning modes, the citations, this host's Intl
  theWordsOfTheLearningModes();
  theCitations();
  theNativeHostsIntl();
  std::printf("i18n_test: %zu languages of %zu texts, %zu with the words of the learning modes – all as the original has them\n", LANGS.size(), en().size(), EXAM_LANGS.size());
  return 0;
}
