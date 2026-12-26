# Progressive Engine 0.3.0

Standalone C++26 3D engine & runtime foundation extracted from **DriveSim: Your Streets**, supporting native desktop/mobile (`SDL3` / OpenGL ES 3 / EGL) and instant browser deployment (`Emscripten` / WebAssembly + WebGL 2 + pthreads).

## Modules
- `src/core` — `ThreadPool` (native `std::thread` + Emscripten pthreads with zero-stall `parallelFor`), `ReplayTimeline` / `VisualPacker`, coroutines/tasks, geometry/RNG primitives, JS-compatible numeric helpers, SHA-256, `version.h` (`0.3.0`)
- `src/physics` — **PE 0.3.0 Unified Destructible World & Real-Time Glass Fracture (`pe_physics`)**: `DestructibleWorld3D` (`4x4 m` spatial hash auto-sleep at `0.00 ms` idle CPU, tile streaming `removeTile`, O(1) `user_tag` / `newlyStruckObjectIds` static-to-dynamic swap, breakaway StVO signs, traffic lights, streetlamps, ZOB railings & DB703 canopies with zero-clip vehicle roof support, EN 1317 W-beam guardrails, upright roadside trees with falling leafy branches, automatic GLB classifier) + 3-regime `GlassFractureMesh` & 6-pane `VehicleGlassRig` (`LaminatedPVB` dynamic `512x256` RGBA8 crack/normal/hole map + 3D PVB inward bow `displacePoint`, `TemperedESG` instant 140–240 cube dicing + perimeter crumbs + open window holes, `AnnealedFloat` Voronoi daggers)
- `src/spatial` — `BVH3D`, multi-floor `NavMesh3D`, `BuildingProbe`, `PortalCuller` occlusion culling, `LodChunkStreamer`, tactical cover/window clearance probes, and vertical traversal (ladders & sagged ziplines)
- `src/worldedit` — 4-mode `EditCamera`, `SnapSettings`, semantic patch/undo editing session, and BVH `SceneBuilder`
- `src/net` — `BitStream` and cross-platform UDP primitives
- `src/platform` — DOM/Canvas 2D (off-thread native PNG/JPEG/SVG decoding via `ThreadPool`), JSON, OpenGL ES 3 / EGL host & GPU map compositor with zero-copy BGRA overlay, Web/Native/SDL3 hosts (`pe_sdl` + `PerfLog`), gzip, WebSockets (text + binary RFC 6455)
- `src/engine` — three.js-r187-compatible scene graph, geometries, curves, PBR materials, hybrid GPU `SkinnedMesh` & `AnimationMixer` (glTF 2.0 skins/animations), **PE 0.2.0 real-time Global Illumination (`LightingConfig` + `LightingGiPipeline`: multi-bounce sun/sky/facade irradiance, soft shadow frustum fade, half-res GTAO + SSGI color bleeding, screen-space contact shadows, physical HDR bloom, ACES Filmic, FXAA)**, `DayNightSky`, `BeamSpotlightRig`, `DynamicWeather`, `BiomeAtmosphereField` & 4-Season system, PBR `surface_fx` wetness/postfx, procedural 3D VFX pools, `DebugDrawer`, thread-safe GPU handle reclamation, deferred texture upload budgets, 2D/2DArray/3D/float/half-float textures, MRT render targets, fullscreen shader passes, GLTF 2.0/GLB loader, raycasting
- `src/webgpu`, `src/gi`, `src/fluids` — opt-in (`-DPE_WEBGPU=ON`) WebGPU RHI (`pe_webgpu`), QuasiRay++ compute GI (`pe_gi`), and 3D PBF non-Newtonian fluids (`pe_fluids`)
- `src/i18n` — 28-language text registry, Unicode/bidi & speech text formatting
- `src/audio` — Web Audio-compatible procedural DSP engine + cross-platform 3D spatial audio (`spatial3d`), environmental acoustics (`acoustics_env`), and RIFF/WAVE decoder (`wavdec`)
- `src/input` — pointer/keyboard/gamepad/wheel input (`InputSettings`, `WheelMapping`, rebindable `ActionMap`, steering feel)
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
Exposes `pe_core`, `pe_platform`, `pe_engine`, `pe_physics`, `pe_spatial`, `pe_worldedit`, `pe_net`, `pe_i18n`, `pe_audio`, `pe_input`, `pe_pch`, and (under Emscripten) `PE_WASM_SOURCES` / `PE_WASM_JS_LIBS`.

## License
AGPL-3.0-only (see [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md)).
