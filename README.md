# Progressive Engine 0.1.0

Standalone C++26 3D engine & runtime foundation extracted from **DriveSim: Your Streets**, supporting native desktop/mobile (`SDL3` / OpenGL ES 3 / EGL) and instant browser deployment (`Emscripten` / WebAssembly + WebGL 2 + pthreads).

## Modules
- `src/core` — `ThreadPool` (native `std::thread` + Emscripten pthreads with zero-stall `parallelFor`), coroutines/tasks, geometry/RNG primitives, JS-compatible numeric helpers, SHA-256, `version.h` (`0.1.0`)
- `src/platform` — DOM/Canvas 2D (off-thread native PNG/JPEG/SVG decoding via `ThreadPool`), JSON, OpenGL ES 3 / EGL host, Web/Native/SDL3 hosts, gzip, WebSockets
- `src/engine` — three.js-r187-compatible scene graph, geometries, curves, PBR materials, thread-safe GPU handle reclamation, per-frame deferred texture upload budgets, 2D/2DArray/3D/float/half-float textures, MRT render targets, fullscreen shader passes, GLTF 2.0/GLB loader (`buildGeometries` off-thread prep + `DecodeThrottle`), raycasting
- `src/i18n` — multilingual text registry, Unicode/bidi & speech text formatting
- `src/audio` — Web Audio-compatible procedural DSP engine (engine, siren, music, soundscape, speech)
- `src/input` — pointer/keyboard/gamepad/wheel input (`InputSettings`, `WheelMapping`, steering feel)
- `third_party/` — Plutovg/Plutosvg, SheenBidi, Noto/Roboto fonts (MIT / Apache-2.0 / OFL)
- `web/sw.js` — COI/COEP Service Worker enabling `SharedArrayBuffer` (WASM pthreads) on static hosts

## Standalone Build & Test (Native)
```bash
cmake -B build -G Ninja
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

Requires a C++26 compiler (GCC 14+), CMake 3.20+, Ninja, EGL/GLESv2, zlib, and optional libpng & HarfBuzz (automatically fetched if absent).

## Embedding via Git Submodule
```cmake
add_subdirectory(external/progressive-engine)
```
Exposes `pe_core`, `pe_platform`, `pe_engine`, `pe_i18n`, `pe_audio`, `pe_input`, `pe_pch`, and (under Emscripten) `PE_WASM_SOURCES` / `PE_WASM_JS_LIBS`.

## License
AGPL-3.0-only (see [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md)).
