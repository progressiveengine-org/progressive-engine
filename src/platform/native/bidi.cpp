// SPDX-License-Identifier: AGPL-3.0-only
/** bidi.h: right-to-left text with SheenBidi (third_party/sheenbidi, Apache-2.0) – 2.5, lane y. */
#include "platform/native/bidi.h"

#include <algorithm>

#include <SheenBidi/SheenBidi.h>

namespace fs::bidi {

std::u32string decode(const std::string& s) {
  std::u32string out;
  out.reserve(s.size());
  const auto b = [&s](size_t k) { return static_cast<unsigned char>(s[k]); };
  for (size_t i = 0; i < s.size();) {
    const unsigned char c = b(i++);
    if (c < 0x80) {
      out.push_back(c);
      continue;
    }
    int more = c >= 0xf0 ? 3 : c >= 0xe0 ? 2 : c >= 0xc0 ? 1 : -1;
    if (more < 0) {
      out.push_back(0xfffd);
      continue;
    }
    char32_t cp = c & (0x3f >> more);
    bool ok = true;
    for (; more > 0; more--) {
      if (i >= s.size() || (b(i) & 0xc0) != 0x80) {
        ok = false;
        break;
      }
      cp = (cp << 6) | (b(i++) & 0x3f);
    }
    out.push_back(ok ? cp : 0xfffd);
  }
  return out;
}

namespace {

/** SheenBidi's paragraph of the whole text (one paragraph: separators inside count as B but stay in it) */
struct Para {
  SBAlgorithmRef algo = nullptr;
  SBParagraphRef para = nullptr;
  Para(const std::u32string& text, bool rtl) {
    SBCodepointSequence seq{SBStringEncodingUTF32, text.data(), text.size()};
    algo = SBAlgorithmCreate(&seq);
    if (algo) para = SBAlgorithmCreateParagraph(algo, 0, text.size(), rtl ? 1 : 0);
  }
  ~Para() {
    if (para) SBParagraphRelease(para);
    if (algo) SBAlgorithmRelease(algo);
  }
  Para(const Para&) = delete;
  Para& operator=(const Para&) = delete;
};

}  // namespace

std::vector<uint8_t> levels(const std::u32string& text, bool rtl) {
  std::vector<uint8_t> out(text.size(), rtl ? 1 : 0);
  if (text.empty()) return out;
  // (paragraph by paragraph: a separator – a new line in the text – ends one)
  size_t at = 0;
  while (at < text.size()) {
    SBCodepointSequence seq{SBStringEncodingUTF32, text.data(), text.size()};
    SBAlgorithmRef algo = SBAlgorithmCreate(&seq);
    if (!algo) break;
    SBParagraphRef para = SBAlgorithmCreateParagraph(algo, at, text.size() - at, rtl ? 1 : 0);
    if (!para) {
      SBAlgorithmRelease(algo);
      break;
    }
    const size_t len = SBParagraphGetLength(para);
    const SBLevel* lv = SBParagraphGetLevelsPtr(para);
    for (size_t k = 0; k < len && at + k < out.size(); k++) out[at + k] = lv[k];
    SBParagraphRelease(para);
    SBAlgorithmRelease(algo);
    if (len == 0) break;
    at += len;
  }
  return out;
}

std::vector<Run> visualRuns(const std::u32string& text, bool rtl) {
  std::vector<Run> out;
  if (text.empty()) return out;
  const Para p(text, rtl);
  if (!p.para) {
    out.push_back(Run{0, text.size(), static_cast<uint8_t>(rtl ? 1 : 0)});
    return out;
  }
  const size_t len = SBParagraphGetLength(p.para);
  SBLineRef line = SBParagraphCreateLine(p.para, 0, len);
  if (!line) {
    out.push_back(Run{0, text.size(), static_cast<uint8_t>(rtl ? 1 : 0)});
    return out;
  }
  const SBUInteger n = SBLineGetRunCount(line);
  const SBRun* runs = SBLineGetRunsPtr(line);
  for (SBUInteger i = 0; i < n; i++) out.push_back(Run{runs[i].offset, runs[i].length, runs[i].level});
  SBLineRelease(line);
  // (what lies after the first paragraph – a text with a separator in it – follows on, at the base level)
  if (len < text.size()) out.push_back(Run{len, text.size() - len, static_cast<uint8_t>(rtl ? 1 : 0)});
  return out;
}

std::vector<size_t> visualOrder(const std::vector<uint8_t>& levels) {
  std::vector<size_t> order(levels.size());
  for (size_t i = 0; i < order.size(); i++) order[i] = i;
  if (levels.empty()) return order;
  uint8_t hi = 0, lowOdd = 255;
  for (uint8_t l : levels) {
    hi = std::max(hi, l);
    if (l & 1) lowOdd = std::min(lowOdd, l);
  }
  // L2: from the highest level down to the lowest odd one, every run at that level or higher is reversed
  for (int lv = hi; lv >= static_cast<int>(lowOdd) && lv > 0; lv--) {
    for (size_t i = 0; i < order.size();) {
      if (levels[order[i]] < lv) {
        i++;
        continue;
      }
      size_t j = i;
      while (j < order.size() && levels[order[j]] >= lv) j++;
      std::reverse(order.begin() + static_cast<long>(i), order.begin() + static_cast<long>(j));
      i = j;
    }
  }
  return order;
}

bool isControl(char32_t c) { return c == 0x200e || c == 0x200f || c == 0x061c || (c >= 0x202a && c <= 0x202e) || (c >= 0x2066 && c <= 0x2069); }

}  // namespace fs::bidi
