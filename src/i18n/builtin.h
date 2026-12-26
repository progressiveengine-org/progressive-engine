// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Compile-time language table and built-in dictionaries for Progressive Engine's i18n module.
 *
 * By default Progressive Engine compiles `src/i18n/builtin_default.cpp` (a minimal engine-only
 * fallback dictionary plus the standard 28-locale metadata table). Host applications can either:
 *   - set CMake cache variables `PE_I18N_BUILTIN_CPP` (+ optional `PE_I18N_INCLUDE_DIR`) to compile
 *     their own application dictionary bundle directly into `pe_i18n`, OR
 *   - register dictionaries at runtime via `fs::i18n::registerDict()` / `fs::i18n::registerText()`.
 *
 * All definitions are constant data (no static constructors), safe to query during early startup.
 */
#pragma once

#include <cstddef>

namespace fs::i18n {

struct BuiltinLang {
  const char* code;
  const char* name;
  const char* locale;
  bool rtl;
  /** Compiled into the binary (true) vs fetched lazily on demand (false). */
  bool builtin;
};

struct BuiltinText {
  const char* code;
  const char* json;
  size_t size;
};

extern const char BUILTIN_STAMP[];
extern const char BUILTIN_SOURCE[];
extern const BuiltinLang BUILTIN_LANGS[];
extern const size_t BUILTIN_LANG_COUNT;
extern const BuiltinText BUILTIN_DICTS[];
extern const size_t BUILTIN_DICT_COUNT;

}  // namespace fs::i18n
