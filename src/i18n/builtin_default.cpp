// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Default standalone Progressive Engine i18n catalog.
 *
 * Compiled when the host application does not override `PE_I18N_BUILTIN_CPP`. Provides the
 * standard 28-locale metadata table (needed by `localeOf`, `isRtl`, `pickLang`, and `pe_audio`
 * speech synthesis) plus minimal engine-level English and German fallback strings.
 */
#include "i18n/builtin.h"

namespace fs::i18n {

const char BUILTIN_STAMP[] = "pe-default";
const char BUILTIN_SOURCE[] = "progressive-engine";

const BuiltinLang BUILTIN_LANGS[] = {
    {"de", "Deutsch", "de-DE", false, true},
    {"en", "English", "en-GB", false, true},
    {"id", "Bahasa Indonesia", "id-ID", false, false},
    {"cs", "Čeština", "cs-CZ", false, false},
    {"es", "Español", "es-ES", false, false},
    {"fr", "Français", "fr-FR", false, false},
    {"hr", "Hrvatski", "hr-HR", false, false},
    {"it", "Italiano", "it-IT", false, false},
    {"hu", "Magyar", "hu-HU", false, false},
    {"nl", "Nederlands", "nl-NL", false, false},
    {"pl", "Polski", "pl-PL", false, false},
    {"pt", "Português", "pt-PT", false, false},
    {"ro", "Română", "ro-RO", false, false},
    {"sq", "Shqip", "sq-AL", false, false},
    {"vi", "Tiếng Việt", "vi-VN", false, false},
    {"tr", "Türkçe", "tr-TR", false, false},
    {"el", "Ελληνικά", "el-GR", false, false},
    {"bg", "Български", "bg-BG", false, false},
    {"ru", "Русский", "ru-RU", false, false},
    {"uk", "Українська", "uk-UA", false, false},
    {"ar", "العربية", "ar", true, false},
    {"fa", "فارسی", "fa-IR", true, false},
    {"ur", "اردو", "ur-PK", true, false},
    {"hi", "हिन्दी", "hi-IN", false, false},
    {"bn", "বাংলা", "bn-BD", false, false},
    {"zh", "简体中文", "zh-CN", false, false},
    {"ja", "日本語", "ja-JP", false, false},
    {"ko", "한국어", "ko-KR", false, false},
};
const size_t BUILTIN_LANG_COUNT = sizeof BUILTIN_LANGS / sizeof BUILTIN_LANGS[0];

namespace {
const char DICT_DE[] = R"FSLANG({
"name.sub":"3D-Engine",
"key.Space":"Leertaste",
"key.Enter":"Eingabe",
"key.Shift":"Umschalt",
"key.Escape":"Esc"
})FSLANG";

const char DICT_EN[] = R"FSLANG({
"name.sub":"3D Engine",
"key.Space":"Space",
"key.Enter":"Enter",
"key.Shift":"Shift",
"key.Escape":"Esc"
})FSLANG";
}  // namespace

const BuiltinText BUILTIN_DICTS[] = {
    {"de", DICT_DE, sizeof DICT_DE - 1},
    {"en", DICT_EN, sizeof DICT_EN - 1},
};
const size_t BUILTIN_DICT_COUNT = sizeof BUILTIN_DICTS / sizeof BUILTIN_DICTS[0];

}  // namespace fs::i18n
