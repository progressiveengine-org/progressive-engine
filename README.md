# Progressive Engine 0.4.0

Standalone, host-neutral C++26 3D engine & runtime foundation, supporting native desktop/mobile (`SDL3` / OpenGL ES 3 / EGL / Android NativeActivity) and instant browser deployment (`Emscripten` / WebAssembly + WebGL 2 + pthreads).

## Modules
- `src/core` (`pe_core`) — `ThreadPool` (native `std::thread` + Emscripten pthreads with zero-stall `parallelFor`), `ReplayTimeline` / `VisualPacker`, `TarIndexer`, `InsertionMap`, coroutines/tasks, geometry/RNG primitives, deterministic JS-compatible math (`jsmath`), SHA-256, `version.h` (`0.4.0`), and host branding inversion via `pe_config.h` (`PE_GAME_NAME`, `PE_GAME_SITE`, `PE_APP_TITLE`, `PE_LOG_TAG`, `PE_ANDROID_PACKAGE`)
- `src/physics` (`pe_physics`, `pe_jbeam`) — **Unified Destructible World 3D & Real-Time Glass Fracture** (`DestructibleWorld3D`, neutral `ProvingStreet3DSolver`, 3-regime `GlassFractureMesh` & 6-pane `VehicleGlassRig`), **44-node JBeam-Lite elastoplastic chassis solver** (`pe_jbeam`), **6-DOF vehicle dynamics** (`vehicle/{types,spec,vehicle,health,drift_realism}`), **aerodynamics/flight** (`flight`, `flightspec`), **deformable off-road voxel terrain** (`offroad`), and **articulated / heavy-machinery physics** (`collision`, `trailer`, `semitrailer`, `smoothpose`, `forklift`, `crane`)
- `src/water` (`pe_water`) — **Sierra Water** physical/GPU water simulation, wave spectra, caustics, and multi-hull boat buoyancy
- `src/engine` (`pe_engine`) — three.js-r187-compatible scene graph, geometries, earcut triangulation (`earcut`), mesh accumulator (`meshacc`), planar mirrors (`mirrors`), `Sky` & `DayNightSky`, `BeamSpotlightRig`, `DynamicWeather`, `BiomeAtmosphereField` & 4-Season system, PBR `SkinMat` & `surface_fx`, hybrid GPU `SkinnedMesh` & `AnimationMixer` (glTF 2.0 skins/animations), **real-time Global Illumination (`LightingConfig` + `LightingGiPipeline`: multi-bounce sun/sky/facade irradiance, soft shadow frustum fade, half-res GTAO + SSGI color bleeding, screen-space contact shadows, physical HDR bloom, ACES Filmic, FXAA)**, cameras (`flycam`, `menucam`), wheel & tire VFX (`skidmarks`, `wheelfx`), tiled movie renderer math (`movie`), Radiance `.hdr` RGBE decoder (`hdri`), layered `DebugDraw`, procedural 3D VFX pools, deferred texture upload budgets, 2D/2DArray/3D/float/half-float textures, MRT render targets, GLTF 2.0/GLB loader, raycasting
- `src/spatial` (`pe_spatial`) — `BVH3D`, multi-floor `NavMesh3D`, `BuildingProbe`, `PortalCuller`, `LodChunkStreamer`, `SparseGrid`, `SegGrid`, `FarGround`, `TileLOD`, `GridSet`, `MapPack`, `RegionTiles`, tactical cover probes, and vertical traversal
- `src/geo` (`pe_geo`) — UTM/WGS84 geodesy (`utm`, `proj`), GPX 1.1 parser/exporter (`gpx`), high-rate GPS + 3D IMU tracker (`gpstracker`), and IP/network geolocation (`geolocate`)
- `src/reality` (`pe_reality`) — street-level imagery & aerial orthophoto providers (`types`, `imagemeta`, `providers`, `local`, `aerial`, `aerialdrape`, `panorama`)
- `src/worldedit` (`pe_worldedit`) — 4-mode `EditCamera` (orbit/fly/walk pan & map-scale bounds), `SnapSettings`, semantic patch/undo editing session, and BVH `SceneBuilder`
- `src/net` (`pe_net`) — `BitStream`, cross-platform UDP primitives, HTTP/REST `ServerClient`, geotagged image cache/uploader (`images`), WebSocket multiplayer session (`multiplayer`), network telemetry (`netstats`), and offline-first 3-way-merge `ProgressSync` engine
- `src/platform` (`pe_platform`, `pe_sdl`) — DOM/Canvas 2D (off-thread PNG/JPEG/SVG decoding via `ThreadPool`), JSON, OpenGL ES 3 / EGL host & GPU map compositor with zero-copy BGRA overlay, Web/Native/SDL3 hosts, reusable Android `ANativeActivity` bootstrap (`PE_ANDROID_MAIN_CPP`), `UiScript` automation bridge, `PerfLog`, gzip, WebSockets (RFC 6455)
- `src/i18n` (`pe_i18n`) — host-agnostic dictionary registry, Unicode/bidi & speech text formatting (host apps supply their own built-in catalog via `PE_I18N_BUILTIN_CPP`)
- `src/audio` (`pe_audio`) — Web Audio-compatible procedural DSP engine, cross-platform 3D spatial audio (`spatial3d`), environmental acoustics (`acoustics_env`), Doppler pitch/gain helper (`doppler`), and RIFF/WAVE decoder (`wavdec`)
- `src/input` (`pe_input`) — pointer/keyboard/gamepad/wheel input (`InputSettings`, `WheelMapping`, rebindable `ActionMap`, steering feel), virtual `TouchStick`, and accelerometer `TiltSteer`
- `src/webgpu`, `src/gi`, `src/fluids` — opt-in (`-DPE_WEBGPU=ON`) WebGPU RHI (`pe_webgpu`), QuasiRay++ compute GI (`pe_gi`), and 3D PBF non-Newtonian fluids (`pe_fluids`)
- `third_party/` — Plutovg/Plutosvg, SheenBidi, Noto/Roboto fonts (MIT / Apache-2.0 / OFL)
- `web/sw.js` — COI/COEP Service Worker enabling `SharedArrayBuffer` (WASM pthreads) on static hosts

## Standalone Build & Test (Native)
```bash
cmake -B build -G Ninja
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

Runs **55 standalone CTest suites** covering core, physics, JBeam, destructibles, glass fracture, water, rendering/GI, skinning, spatial/nav, geo/GPX, reality, worldedit, networking/sync, audio, input, i18n, and host-config branding.

Requires a C++26 compiler (GCC 14+), CMake 3.20+, Ninja, EGL/GLESv2, zlib, and optional libpng & HarfBuzz (automatically fetched if absent).

## Embedding via Git Submodule
```cmake
set(PE_GAME_NAME "MyGame" CACHE STRING "" FORCE)
set(PE_APP_TITLE "MyGame" CACHE STRING "" FORCE)
set(PE_LOG_TAG "mygame" CACHE STRING "" FORCE)
set(PE_ANDROID_PACKAGE "org.example.mygame" CACHE STRING "" FORCE)
add_subdirectory(external/progressive-engine)
```
Exposes `pe_core`, `pe_platform`, `pe_sdl`, `pe_engine`, `pe_physics`, `pe_jbeam`, `pe_water`, `pe_spatial`, `pe_geo`, `pe_reality`, `pe_worldedit`, `pe_net`, `pe_i18n`, `pe_audio`, `pe_input`, `pe_pch`, `PE_ANDROID_MAIN_CPP`, and (under Emscripten) `PE_WASM_SOURCES` / `PE_WASM_JS_LIBS`.

## License
AGPL-3.0-only (see [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md)).
