// SPDX-License-Identifier: AGPL-3.0-only
/**
 * ThreadPool: the process-wide CPU worker pool.
 *
 * The game loop, the scene graph and WebGL stay on the main thread (that is a WebGL and
 * coroutine invariant).  Everything that is pure CPU and touches neither the scene nor
 * the GL context can be handed to this pool:
 *
 *  - section decompression and tile mesh building (`render/tiles.cpp`, `world/tilefmt.cpp`)
 *  - connected-component / mask filtering (`render/tiles_patch.cpp`)
 *  - GLB parsing (`engine/gltf.cpp` via `render/landmarks.cpp`)
 *  - image decoding on native builds (`platform/native/canvas_native.cpp`)
 *
 * Native builds always have the pool.  WebAssembly builds use Emscripten pthreads
 * (`-pthread`, SharedArrayBuffer, cross-origin isolation): when the page is not
 * cross-origin isolated the runtime has no workers and every call falls back to
 * running inline on the calling thread.
 *
 * `parallelFor` and `submit` must never be called from inside a pool task; nested
 * calls degrade to sequential execution on the calling thread.
 */
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace fs {

/** False when this build or runtime has no worker threads (all work runs inline). */
bool threadsAvailable();

/** Number of threads in the pool, including the caller's share (0 when unavailable). */
int threadPoolWorkers();

class ThreadPool {
 public:
  /** Process-wide pool (created on first use). */
  static ThreadPool& get();

  /** Worker threads owned by the pool (0 when unavailable). */
  int workers() const;

  /** Queue `fn` for execution on a worker thread; runs inline when workers()==0. */
  void submit(std::function<void()> fn);

  /**
   * Run `fn(i)` for every `i` in [0, count) split into `grain`-sized chunks across the
   * pool; blocks until every chunk is done.  `fn` must be independent per index.
   */
  template <class Fn>
  void parallelFor(size_t count, Fn&& fn, size_t grain = 256) {
    if (count == 0) return;
    if (workers() <= 0 || inWorkerThread() || count <= grain) {
      for (size_t i = 0; i < count; i++) fn(i);
      return;
    }
    parallelChunks(count, grain, [&fn](size_t begin, size_t end) {
      for (size_t i = begin; i < end; i++) fn(i);
    });
  }

  /**
   * Run `fn(begin, end)` over `grain`-sized index ranges covering [0, count) on the pool;
   * blocks until every range is done.
   */
  void parallelChunks(size_t count, size_t grain, const std::function<void(size_t, size_t)>& fn);

  /** True while the current thread is one of the pool's workers. */
  static bool inWorkerThread();

 private:
  ThreadPool();
  ~ThreadPool();
  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;

  void workerLoop();

  int workers_ = 0;
  std::atomic<bool> stop_{false};
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::function<void()>> queue_;
  std::vector<std::thread> threads_;
};

/** Shorthand for ThreadPool::get().parallelFor(...). */
template <class Fn>
inline void parallelFor(size_t count, Fn&& fn, size_t grain = 256) {
  ThreadPool::get().parallelFor(count, std::forward<Fn>(fn), grain);
}

}  // namespace fs
