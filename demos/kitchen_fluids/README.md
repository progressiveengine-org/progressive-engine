# Kitchen & Variable-Viscosity Fluids Showcase (`pe_webgpu` + `pe_gi` + `pe_fluids`)

Headless WebGPU showcase demonstrating Progressive Engine's opt-in C++26 global illumination and 3D non-Newtonian fluid simulation modules:

- **`pe_webgpu` (`src/webgpu/`)**: Thin C++26 wrapper around standard `webgpu/webgpu.h` (`wgpu-native v29+` on Vulkan/Metal/D3D12 and Emscripten WebGPU, keeping `<= 8` storage buffers per shader stage).
- **`pe_gi` (`src/gi/`)**: C++26 QuasiRay++ hybrid global illumination adapted and extended from [jordan-gibbs/QuasiRay](https://github.com/jordan-gibbs/QuasiRay) (MIT):
  - Two-level **TLAS/BLAS BVH** (no 15-object cap) with parallel `O(N)` BLAS refit for deforming geometry.
  - **Mesh-bound barycentric surfels** `(instanceId, triId, u, v)` for multi-bounce diffuse GI.
  - **3-layer nested dielectric refraction** (`Air <-> Glass <-> Live 3D Fluid`) with `buriedExit` handling and Beer-Lambert spectral absorption.
  - **Refracted photon caustic map** projected onto the countertop through the glass vessel and live 3D fluid volume.
  - **15-tap separable 3D Euclidean RGB dipole SSS** with thin-wall normal guard + ACES Filmic tone mapping.
- **`pe_fluids` (`src/fluids/`)**: 3D GPU Position-Based Fluids (PBF) solver with Carreau-Yasuda shear-rate-dependent viscosity, Akinci surface tension/cohesion, `1-G <-> 0-G` microgravity support, and zero-copy `64^3` Gaussian-smoothed density field splatting for `pe_gi`.

## Quick Start

1. Download `wgpu-native` (`v29+`) into `third_party/wgpu-native-linux/` (or pass `-DPE_WGPU_DIR=/path/to/wgpu-native`).
2. Download compact CC0 1K Poly Haven kitchen assets (`~9.9 MB`, gitignored):
   ```bash
   ./tools/fetch_kitchen_assets.sh
   ```
3. Configure and build with `-DPE_WEBGPU=ON`:
   ```bash
   cmake -B build-wgpu -G Ninja -DPE_WEBGPU=ON -DPE_TESTS=ON
   cmake --build build-wgpu -j4
   ctest --test-dir build-wgpu --output-on-failure
   ```
4. Render all five physical fluid presets (`water`, `blood`, `honey`, `mucus`, `zero_g`):
   ```bash
   ./build-wgpu/kitchen_fluids_demo --preset all --width 800 --height 450 --spp 12 --steps 115
   ```
   Output PNGs are written to `demos/kitchen_fluids/out/`.
