// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Right-to-left text (2.5, lane y): the Unicode Bidirectional Algorithm (UAX #9) as SheenBidi
 * (third_party/sheenbidi) works it out, for the native canvas's text (canvas_fonts.cpp: a text's runs in
 * the order they are seen) and the page's lines (pagelayout.cpp: the levels of a paragraph, the words of
 * a line put in the order they are seen – rule L2).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace fs::bidi {

/** a UTF-8 text as code points (U+FFFD for a broken sequence) */
std::u32string decode(const std::string& utf8);

/** the resolved embedding level of each code point of one paragraph; `rtl`: its base direction (level 1, else 0) */
std::vector<uint8_t> levels(const std::u32string& text, bool rtl);

/** a run of one level: code points [start, start + length) */
struct Run {
  size_t start = 0, length = 0;
  uint8_t level = 0;
  bool rtl() const { return (level & 1) != 0; }
};

/** a text laid on one line: its runs in the order they are seen, left to right (rules L1 and L2) */
std::vector<Run> visualRuns(const std::u32string& text, bool rtl);

/** the order in which items of these levels are seen, left to right (rule L2): indices into `levels` */
std::vector<size_t> visualOrder(const std::vector<uint8_t>& levels);

/** is it a character that only steers the direction (LRM, RLM, ALM, the embeddings, overrides and isolates)? */
bool isControl(char32_t c);

}  // namespace fs::bidi
