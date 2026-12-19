# Progressive Engine

Standalone C++26 3D engine & runtime foundation extracted from DriveSim: Your Streets.

## Modules
- `src/core` — JS-compatible numeric helpers, geometry/RNG primitives, coroutines/tasks, SHA-256
- `src/platform` — DOM/Canvas 2D, JSON, OpenGL ES 3 host (`GLES3`, EGL off-screen), native & Web hosts, bundling
- `src/engine` — three.js-r187-compatible scene graph, geometries, curves, PBR materials, GLTF 2.0/GLB loader, custom PBR renderer (Sierra Water / custom shaders), raycasting
- `src/i18n` — multilingual text registry, builtin tables, driving exam texts, Unicode/bidi & speech text
- `src/audio` — Web Audio-compatible engine/siren/boom/music/crowd/soundscape DSP profiles
- `src/input` — pointer/keyboard/gamepad/wheel input, `InputSettings`, steering feel
- `third_party/` — Plutovg/Plutosvg, SheenBidi, Noto fonts (MIT / OFL / LGPL)

## Build & Test (Native)
```bash
cmake -B build -G Ninja
cmake --build build -j
ctest --test-dir build --output-on-failure
```
Requires C++26 compiler (GCC 16+), CMake 3.20+, Ninja, EGL/GLESv2, zlib, optional libpng & harfbuzz.

## License
AGPL-3.0-only (see LICENSE and NOTICE.md).
