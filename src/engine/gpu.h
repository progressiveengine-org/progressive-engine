// SPDX-License-Identifier: AGPL-3.0-only
/**
 * What an object of the engine held on the graphics card, handed back when the
 * object goes: its destructor names the handle here, the renderer frees it at the
 * start of the next frame (a destructor may run where no context is current).
 */
#pragma once
#include <atomic>
#include <mutex>

#include <cstdint>
#include <vector>

namespace fs::gpu {

enum class Kind { Buffer, VertexArray, Texture, Framebuffer, Renderbuffer, Programs };

struct Freed {
  Kind kind;
  uint32_t handle;
  void* pointer;
};

/** the handles waiting to be freed (the renderer empties it; guarded by gpuMutex()) */
inline std::vector<Freed>& freed() {
  // (never destroyed: a material or a geometry held by a static object is let go while the program ends, after a
  // static list would be gone already – that wrote into freed memory, crane_play_test's "double free")
  static auto* list = new std::vector<Freed>();
  return *list;
}

/** Protects `freed()`: workers create/destroy objects concurrently with the renderer's frame drain. */
inline std::mutex& gpuMutex() {
  static auto* m = new std::mutex();
  return *m;
}

/** hand a handle back (0 is ignored) */
inline void release(Kind kind, uint32_t handle) {
  if (!handle) return;
  std::lock_guard<std::mutex> lock(gpuMutex());
  freed().push_back(Freed{kind, handle, nullptr});
}
/** hand back what a material's `gpuPrograms` points to (null is ignored) */
inline void releasePrograms(void* pointer) {
  if (!pointer) return;
  std::lock_guard<std::mutex> lock(gpuMutex());
  freed().push_back(Freed{Kind::Programs, 0, pointer});
}

/**
 * Which OpenGL context the handles are of (2.2.3).  The SDL host may close its context and open another in the
 * same process (Android makes the activity anew): every handle an object kept is then of a context that is gone –
 * objects that outlive a game (static geometries and materials) must make theirs anew, and the handles waiting to
 * be freed must not be freed in the new context (the same numbers name its own objects there).  The renderer
 * compares an object's `gpuContext` with this.
 */
inline uint32_t& contextGeneration() {
  static uint32_t g = 1;
  return g;
}
/** the context has gone: what was waiting to be freed is forgotten (with the context it is freed), its handles stale */
inline void forgetContext() {
  std::lock_guard<std::mutex> lock(gpuMutex());
  freed().clear();   // (the programs' lists it pointed to are let be: they hold only that context's handles)
  contextGeneration()++;
}

/** the next id for a geometry, a material, a texture, an object */
inline uint32_t nextId() {
  // (atomic: tile builds and GLB parsing also create materials/textures/objects on worker threads)
  static std::atomic<uint32_t> id{0};
  return id.fetch_add(1, std::memory_order_relaxed) + 1;
}

}  // namespace fs::gpu
