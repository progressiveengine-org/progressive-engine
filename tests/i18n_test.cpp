// SPDX-License-Identifier: AGPL-3.0-only
// LINK: i18n core platform
/**
 * Standalone unit tests for Progressive Engine's `pe_i18n` runtime:
 *   - Built-in locale metadata table (`LANGS`, `langInfo`, `isRtl`, `localeOf`, `pickLang`).
 *   - JSON dictionary parser (`i18n::parseDict`) and UTF-8 / UTF-16 / Unicode utilities.
 *   - Runtime dictionary registration (`i18n::registerDict`, `i18n::registerText`), placeholders,
 *     English fallback, key & touch label expansion (`[[KeyW]]`, QWERTZ, AZERTY), and RTL isolates.
 *   - Unit & date formatting (`formatUnit`, `formatMonth`) with Western digits across all 28 locales.
 *   - Lazy language fetching (`loadLang` via `plat::fetch` + `langUrl` cache-busting stamp).
 *   - Speech text normalization & sentence splitting (`speakable`, `splitForSpeech`).
 *
 * Host-application dictionaries (such as DriveSim's 28-language UI & exam suites) are validated
 * in their respective host repositories rather than inside Progressive Engine.
 */
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "core/js.h"
#include "i18n/builtin.h"
#include "i18n/index.h"
#include "i18n/json.h"
#include "i18n/keys.h"
#include "i18n/speechtext.h"
#include "i18n/unicode.h"
#include "platform/intl.h"
#include "platform/native/native.h"
#include "platform/plat.h"

using namespace fs;

namespace {

[[noreturn]] void failed(const char* file, int line, const std::string& what) {
  std::fprintf(stderr, "%s:%d: %s\n", file, line, what.c_str());
  std::abort();
}

#define OK(cond, msg) \
  do { \
    if (!(cond)) failed(__FILE__, __LINE__, std::string("not true: " #cond " (") + (msg) + ")"); \
  } while (0)

#define EQ(got, want, msg) \
  do { \
    const std::string g_ = (got); \
    const std::string w_ = (want); \
    if (g_ != w_) failed(__FILE__, __LINE__, std::string(#got "\n  is:     \"") + g_ + "\"\n  wanted: \"" + w_ + "\" (" + (msg) + ")"); \
  } while (0)

const std::string LRI = "\xe2\x81\xa6";
const std::string PDI = "\xe2\x81\xa9";
const std::string NBSP = "\xc2\xa0";

bool anyForeignDigits(const std::string& s) {
  for (char32_t c : i18n::decodeUtf8(s)) {
    if ((c >= 0x0660 && c <= 0x0669) || (c >= 0x06F0 && c <= 0x06F9) || (c >= 0x0966 && c <= 0x096F)) return true;
  }
  return false;
}

void testBuiltinsAndLocales() {
  OK(LANGS.size() >= 28, "standard 28-locale metadata table present");
  EQ(langInfo("de").locale, "de-DE", "German locale");
  EQ(langInfo("en").locale, "en-GB", "English locale");
  EQ(langInfo("unknown").code, "en", "unknown language falls back to English");
  OK(isRtl("ar") && isRtl("fa") && isRtl("ur"), "Arabic, Persian, Urdu are RTL");
  OK(!isRtl("en") && !isRtl("de") && !isRtl("ru") && !isRtl("ja"), "LTR languages");
  EQ(pickLang({"de-AT", "en-US"}), "de", "region strip");
  EQ(pickLang({"bs-BA"}), "hr", "Bosnian maps to Croatian");
  EQ(pickLang({"sk-SK"}), "cs", "Slovak maps to Czech");
  EQ(pickLang({"be-BY"}), "ru", "Belarusian maps to Russian");
  EQ(pickLang({"gsw-CH"}), "de", "Swiss German maps to German");
  EQ(pickLang({"zz-ZZ"}), "en", "unknown maps to English");
  OK(dictOf("en") != nullptr && dictOf("de") != nullptr, "default en and de built-in dicts loaded");
  OK(i18n::langUrl("fr.json").find(std::string("lang/fr.json?v=") + i18n::BUILTIN_STAMP) != std::string::npos,
     "langUrl appends cache-busting stamp");
}

void testJsonParserAndUnicode() {
  Dict d;
  OK(i18n::parseDict(R"({"a":"hello","b":"line1\nline2","c":"\u00e4\u00f6\u00fc","emoji":"\uD83D\uDE97"})", d),
     "valid JSON dictionary parses");
  EQ(*d.find("a"), "hello", "plain value");
  EQ(*d.find("b"), "line1\nline2", "newline escape");
  EQ(*d.find("c"), "äöü", "BMP unicode escape");
  EQ(*d.find("emoji"), "🚗", "UTF-16 surrogate pair");
  Dict bad;
  OK(!i18n::parseDict(R"({"a":123})", bad), "non-string value rejected");
  OK(!i18n::parseDict(R"(["a"])", bad), "array rejected");
  OK(!i18n::parseDict(R"({"a":"ok"} trailing)", bad), "trailing garbage rejected");
}

void testRuntimeRegistrationAndFormatting() {
  OK(i18n::registerDict("en", R"JSON({"name.sub":"3D Engine","key.Space":"Space","key.Enter":"Enter","key.Shift":"Shift","key.Escape":"Esc","greet":"Hello {who}, distance {d} m","press":"Press [[KeyZ]] and [[Space]]","tbGas":"Throttle (hold)","drive":"Use [[KeyW]]","onlyEn":"Fallback text"})JSON"),
     "registerDict updates en");
  i18n::registerText("de", "greet", "Hallo {who}, Distanz {d} m");
  i18n::registerText("de", "press", "Drücke [[KeyZ]] und [[Space]]");
  i18n::registerText("ar", "law", "القاعدة § 37 Abs. 2 StVO هنا");

  EQ(tr("greet", "en", {{"who", "Ada"}, {"d", 120}}), "Hello Ada, distance 120 m", "placeholder fill");
  EQ(tr("greet", "de", {{"who", "Ada"}, {"d", 42.5}}), "Hallo Ada, Distanz 42.5 m", "German placeholder fill");
  EQ(tr("onlyEn", "de"), "Fallback text", "missing key falls back to English");
  EQ(tr("missing.key", "de"), "missing.key", "unknown key returns key itself");
  EQ(tr("greet", "en", {{"d", 5}, {"who", "cost $& {d}"}}), "Hello cost $& {d}, distance 5 m", "literal $& preserved");

  setKeyStyle(KeyStyle::Keys);
  EQ(tr("press", "en"), "Press Z and Space", "QWERTY KeyZ -> Z");
  EQ(tr("press", "de"), "Drücke Y und Leertaste", "QWERTZ swaps Z -> Y");
  EQ(keyName("KeyW", "fr"), "Z", "AZERTY swaps W -> Z");
  setKeyStyle(KeyStyle::Touch);
  EQ(tr("drive", "en"), "Use Throttle", "touch label strips parenthetical hint");
  setKeyStyle(KeyStyle::Keys);

  EQ(i18n::ltrIsolate("§ 1 StVO"), LRI + "§ 1 StVO" + PDI, "ltrIsolate wraps token");
  const std::string arLaw = tr("law", "ar");
  OK(arLaw.find(LRI + "§" + NBSP + "37" + NBSP + "Abs." + NBSP + "2" + NBSP + "StVO" + PDI) != std::string::npos,
     "RTL text isolates statutory citations as unbroken LTR spans");

  EQ(gameName("en"), std::string(GAME_NAME) + ": 3D Engine", "gameName");
  OK(gameNameHtml("en").find("<span>3D Engine</span>") != std::string::npos, "gameNameHtml wraps subtitle");

  const double may2023 = 1684108800000.0;
  for (const LangInfo& l : LANGS) {
    const std::string vals[] = {
        formatUnit(1234.5, Unit::Kilometer, l.code, 1),
        formatUnit(35, Unit::Meter, l.code),
        formatUnit(7, Unit::Minute, l.code),
        formatMonth(may2023, l.code),
    };
    for (const std::string& v : vals) {
      OK(v.find_first_of("0123456789") != std::string::npos, l.code + " uses Western digits: " + v);
      OK(!anyForeignDigits(v), l.code + " has no non-Western digits: " + v);
    }
    OK(vals[3].find("2023") != std::string::npos, l.code + " month includes year");
  }
}

void testLazyLoadLang() {
  namespace fs_io = std::filesystem;
  const fs_io::path tmpDir = fs_io::temp_directory_path() / "pe_i18n_test_lang";
  fs_io::create_directories(tmpDir);
  {
    std::ofstream out(tmpDir / "fr.json", std::ios::binary);
    out << R"({"greet":"Bonjour {who}!"})";
  }
  plat::native::mount("http://localhost/lang/", tmpDir.generic_string() + "/");

  OK(!plat::native::wait(loadLang("zz")), "unknown language fails to load");
  OK(plat::native::wait(loadLang("fr")), "lazy language loads from mounted lang/ folder");
  EQ(tr("greet", "fr", {{"who", "Jean"}}), "Bonjour Jean!", "loaded French translation used");
  OK(plat::native::wait(loadLang("fr")), "repeated loadLang returns cached true");

  std::error_code ec;
  fs_io::remove_all(tmpDir, ec);
}

void testSpeechText() {
  EQ(speakable("In 200 m turn right", "en"), "In 200 metres turn right", "English metres");
  EQ(speakable("Innerorts mindestens 1,5 m, außerorts mindestens 2 m.", "de"),
     "Innerorts mindestens 1,5 Meter, außerorts mindestens 2 Meter.", "German Meter");
  EQ(speakable("Za 200 m skręć w prawo", "pl"), "Za 200 metrów skręć w prawo", "Polish metrów");
  const std::string longEn =
      "In two hundred metres turn right at the traffic lights and continue straight along the avenue. "
      "Watch out for cyclists in the dedicated lane beside you and keep plenty of lateral clearance. "
      "At the next roundabout take the second exit and merge smoothly onto the main road.";
  const std::vector<std::string> pieces = splitForSpeech(speakable(longEn, "en"));
  OK(pieces.size() >= 2, "long speech text splits into multiple sentences");
}

}  // namespace

int main() {
  testBuiltinsAndLocales();
  testJsonParserAndUnicode();
  testRuntimeRegistrationAndFormatting();
  testLazyLoadLang();
  testSpeechText();
  std::printf("pe i18n_test: ok (%zu locales)\n", LANGS.size());
  return 0;
}
