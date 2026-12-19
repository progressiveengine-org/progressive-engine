# Third-party code and fonts (native build only)

The native 2D canvas (`src/platform/native/canvas_native.cpp`, `canvas_fonts.cpp`) uses:

| Folder | What | Version | Licence |
|---|---|---|---|
| `plutovg/` | 2D vector rasteriser (with stb_truetype, stb_image, stb_image_write inside; FreeType-derived raster/stroker parts, see `source/FTL.TXT`) | v1.3.3, github.com/sammycage/plutovg | MIT (`LICENSE`); FTL for the FreeType parts |
| `plutosvg/` | SVG renderer on plutovg (`source/plutosvg.c`, `.h` only) | v0.0.8, github.com/sammycage/plutosvg | MIT (`LICENSE`) |
| `fonts/NotoSans-*.ttf` | Noto Sans 400/600/700/800 and 400/800 italic: static instances of the variable font of github.com/google/fonts (`ofl/notosans`), subset to Latin, Greek, Cyrillic, punctuation, arrows and symbols | google/fonts main, 2026-11 | SIL OFL 1.1 (`fonts/OFL-NotoSans.txt`) |
| `fonts/NotoEmoji-Regular.ttf` | Noto Emoji (black and white outlines) at weight 400: the emoji of the interface (pause menu, buttons) where the machine has only a colour emoji font, whose pictures the canvas cannot draw (`ofl/notoemoji`, all its characters) – 2.4 | google/fonts main, 2026-12 | SIL OFL 1.1 (`fonts/OFL-NotoEmoji.txt`) |
| `fonts/NotoSansSymbols2-Regular.ttf` | Noto Sans Symbols 2, subset to arrows, technical symbols, box drawing, geometric shapes, miscellaneous symbols, dingbats (`--unicodes=U+2190-21FF,U+2300-23FF,U+2460-24FF,U+2500-25FF,U+2600-27BF,U+2900-297F,U+2B00-2BFF`): the interface's ▲ ▼ ☰ ✕ … that Noto Sans lacks – 2.4 | google/fonts main, 2026-12 | SIL OFL 1.1 (`fonts/OFL-NotoSansSymbols2.txt`) |
| `sheenbidi/` | the Unicode Bidirectional Algorithm (UAX #9): right-to-left text and mixed runs (`Headers/`, `Source/`, built as one unity source) – 2.5 | v2.9.0, github.com/Tehreer/SheenBidi | Apache-2.0 (`sheenbidi/LICENSE`) |
| `harfbuzz/` | only `COPYING` and a note: HarfBuzz 14.6.0 (text shaping) is the machine's (Linux, pkg-config) or fetched by CMake from its release and built as `src/harfbuzz.cc` – 2.5 | 14.6.0, github.com/harfbuzz/harfbuzz | MIT ("Old MIT", `harfbuzz/COPYING`) |
| `fonts/NotoSansArabic-*.ttf`, `NotoSansDevanagari-*`, `NotoSansBengali-*` | Noto Sans Arabic, Devanagari and Bengali, Regular (400) and Bold (700): the scripts of Arabic, Persian, Urdu, Hindi and Bengali – static instances (`wght=400/700 wdth=100`), subset to their blocks with all layout features (`--layout-features='*' --no-hinting`; Arabic: `U+0600-06FF,U+0750-077F,U+0870-08FF,U+FB50-FDFF,U+FE70-FEFF,U+200C-200F,U+25CC`; Devanagari: `U+0900-097F,U+A8E0-A8FF,U+1CD0-1CFF,U+200C-200D,U+25CC,U+20B9`; Bengali: `U+0980-09FF,U+0964-0965,U+200C-200D,U+25CC`; each with U+0020, U+00A0) – 2.5 | google/fonts main, 2026-12 | SIL OFL 1.1 (`fonts/OFL-NotoSansArabic.txt` …) |
| `fonts/RobotoCondensed-*.ttf` | Roboto Condensed 400/600/700/800 (the narrow, DIN-like face of signs, plates and instruments), made the same way (`ofl/robotocondensed`) | google/fonts main, 2026-11 | SIL OFL 1.1 (`fonts/OFL-RobotoCondensed.txt`) |

The fonts were made with fontTools: `fonttools varLib.instancer <font> wght=<w> [wdth=100]`, then
`fonttools subset --unicodes=U+0000-036F,U+0370-03FF,U+0400-052F,U+1E00-1EFF,U+2000-206F,U+20A0-20CF,U+2100-215F,U+2190-21FF,U+2200-22FF,U+2300-23FF,U+25A0-25FF,U+2600-27BF,U+FB00-FB06,U+FFFD --layout-features=kern,liga,calt`.
Characters they lack (CJK and other scripts not bundled) are taken from the machine's fonts where there are any.
Text is shaped with HarfBuzz and ordered with SheenBidi (2.5: `src/platform/native/canvas_fonts.cpp`, `bidi.cpp`).
The browser build uses none of this (the browser's canvas and fonts).
