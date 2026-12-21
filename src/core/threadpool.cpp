// SPDX-License-Identifier: AGPL-3.0-only
#include "core/threadpool.h"

#include <algorithm>
#include <cstdlib>
#include <exception>
#include <string>

#if defined(__EMSCRIPTEN__) && defined(__EMSCRIPTEN_PTHREADS__)
#include <emscripten.h>
#include <emscripten/threading.h>
#endif

namespace fs {

namespace {

bool runtimeThreadsSupported() {
#if defined(__EMSCRIPTEN__)
#if !defined(__EMSCRIPTEN_PTHREADS__)
  // Single-threaded WebAssembly build: no pthread runtime linked.
  return false;
#else
  // Browser pthreads require SharedArrayBuffer (cross-origin isolated document).
  static const bool supported =
      EM_ASM_INT({
        return (typeof SharedArrayBuffer !== 'undefined' &&
                (typeof crossOriginIsolated === 'undefined' || crossOriginIsolated))
                   ? 1
                   : 0;
      }) != 0;
  return supported;
#endif
#else
  return true;
#endif
}

bool& poolWorkerFlag() {
  static thread_local bool flag = false;
  return flag;
}

bool inPoolWorker() { return poolWorkerFlag(); }

struct WorkerMark {
  bool prev = poolWorkerFlag();
  WorkerMark() { poolWorkerFlag() = true; }
  ~WorkerMark() { poolWorkerFlag() = prev; }
};

int requestedWorkers() {
  if (!runtimeThreadsSupported()) return 0;
#if defined(__EMSCRIPTEN__)
  // PTHREAD_POOL_SIZE is compiled in at 4; keeping at most 4 workers avoids spawning new Web Workers mid-frame.
  int maxW = 4;
#else
  int maxW = 6;
#endif
  const unsigned hw = std::thread::hardware_concurrency();
  int w = hw > 1 ? static_cast<int>(hw) - 1 : 1;
  w = std::clamp(w, 1, maxW);
  if (const char* env = std::getenv("FS_THREADS")) {
    const int v = std::atoi(env);
    if (v <= 0) return 0;
    w = std::min(v, maxW * 2);
  }
  return w;
}

}  // namespace

bool threadsAvailable() {
  if (!runtimeThreadsSupported()) return false;
  return ThreadPool::get().workers() > 0;
}

bool ThreadPool::inWorkerThread() { return inPoolWorker(); }

ThreadPool& ThreadPool::get() {
  // Intentionally leaked: workers must not be joined during static destruction while
  // background jobs of other singletons may still be winding down.
  static ThreadPool* pool = new ThreadPool();
  return *pool;
}

ThreadPool::ThreadPool() {
  const int want = requestedWorkers();
  if (want <= 0) return;
  threads_.reserve(static_cast<size_t>(want));
  for (int i = 0; i < want; i++) {
    try {
      threads_.emplace_back([this] { workerLoop(); });
    } catch (...) {
      // Fall back gracefully to however many worker threads the OS/browser allowed.
      break;
    }
  }
  workers_ = static_cast<int>(threads_.size());
}

ThreadPool::~ThreadPool() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_.store(true);
  }
  cv_.notify_all();
  for (std::thread& t : threads_) {
    if (t.joinable()) t.join();
  }
}

int ThreadPool::workers() const { return workers_; }

void ThreadPool::workerLoop() {
  WorkerMark mark;
  for (;;) {
    std::function<void()> fn;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] { return stop_.load() || !queue_.empty(); });
      if (stop_.load() && queue_.empty()) return;
      fn = std::move(queue_.front());
      queue_.pop_front();
    }
    try {
      if (fn) fn();
    } catch (...) {
      // A worker task must never terminate the process (callers report their own errors).
    }
  }
}

void ThreadPool::submit(std::function<void()> fn) {
  if (!fn) return;
  if (workers_ <= 0 || inPoolWorker()) {
    fn();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.push_back(std::move(fn));
  }
  cv_.notify_one();
}

void ThreadPool::parallelChunks(size_t count, size_t grain, const std::function<void(size_t, size_t)>& fn) {
  if (count == 0) return;
#if defined(__EMSCRIPTEN__) && defined(__EMSCRIPTEN_PTHREADS__)
  // Never block the browser main thread on condition_variable::wait (emscripten_futex_wait
  // busy-spins at 100% CPU on the main thread and can deadlock if workers wait on main-thread
  // proxies). Async ThreadPool::submit() still uses all pthread workers off the main thread.
  if (emscripten_is_main_browser_thread()) {
    fn(0, count);
    return;
  }
#endif
  if (workers_ <= 0 || inPoolWorker() || grain == 0) {
    fn(0, count);
    return;
  }
  const size_t chunks = (count + grain - 1) / grain;
  if (chunks <= 1) {
    fn(0, count);
    return;
  }

  // Heap-owned batch state lets the caller return as soon as all chunks complete without
  // blocking behind workers busy on long background submit() jobs.
  struct Batch {
    size_t count = 0;
    size_t grain = 1;
    size_t chunks = 0;
    const std::function<void(size_t, size_t)>* fn = nullptr;
    std::atomic<size_t> next{0};
    std::atomic<size_t> completed{0};
    std::atomic<size_t> inFlight{0};
    std::atomic<bool> closed{false};
    std::mutex doneMutex;
    std::condition_variable doneCv;
    std::exception_ptr error;

    void runChunk(size_t c) {
      const size_t begin = c * grain;
      const size_t end = std::min(count, begin + grain);
      try {
        (*fn)(begin, end);
      } catch (...) {
        std::lock_guard<std::mutex> lock(doneMutex);
        if (!error) error = std::current_exception();
      }
      if (completed.fetch_add(1, std::memory_order_acq_rel) + 1 == chunks) {
        std::lock_guard<std::mutex> lock(doneMutex);
        doneCv.notify_all();
      }
    }
  };

  auto batch = std::make_shared<Batch>();
  batch->count = count;
  batch->grain = grain;
  batch->chunks = chunks;
  batch->fn = &fn;

  const size_t launch = std::min<size_t>(static_cast<size_t>(workers_), chunks - 1);
  auto workerTask = [batch]() {
    if (batch->closed.load(std::memory_order_acquire)) return;
    batch->inFlight.fetch_add(1, std::memory_order_seq_cst);
    if (!batch->closed.load(std::memory_order_seq_cst)) {
      for (;;) {
        const size_t c = batch->next.fetch_add(1, std::memory_order_relaxed);
        if (c >= batch->chunks) break;
        batch->runChunk(c);
      }
    }
    if (batch->inFlight.fetch_sub(1, std::memory_order_seq_cst) == 1 &&
        batch->closed.load(std::memory_order_seq_cst)) {
      std::lock_guard<std::mutex> lock(batch->doneMutex);
      batch->doneCv.notify_all();
    }
  };

  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Push parallelChunks helpers to the front so idle workers assist the active frame first.
    for (size_t i = 0; i < launch; i++) queue_.push_front(workerTask);
  }
  cv_.notify_all();

  // Calling thread participates in the same chunk queue.
  for (;;) {
    const size_t c = batch->next.fetch_add(1, std::memory_order_relaxed);
    if (c >= chunks) break;
    batch->runChunk(c);
  }

  // Wait for all chunks to finish, close the batch, then wait for any in-flight helper to exit
  // before destroying the stack-local `fn` reference.
  {
    std::unique_lock<std::mutex> lock(batch->doneMutex);
    batch->doneCv.wait(lock, [&] { return batch->completed.load(std::memory_order_acquire) >= chunks; });
  }
  batch->closed.store(true, std::memory_order_seq_cst);
  if (batch->inFlight.load(std::memory_order_seq_cst) > 0) {
    std::unique_lock<std::mutex> lock(batch->doneMutex);
    batch->doneCv.wait(lock, [&] { return batch->inFlight.load(std::memory_order_seq_cst) == 0; });
  }
  if (batch->error) std::rethrow_exception(batch->error);
}

int threadPoolWorkers() { return ThreadPool::get().workers(); }

}  // namespace fs
