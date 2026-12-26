// SPDX-License-Identifier: AGPL-3.0-only
/**
 * ThreadPool & async runtime verification:
 *  - worker pool startup and version constants (PE 0.1.0)
 *  - parallelFor & parallelChunks determinism and exception propagation
 *  - submitted jobs returning results
 *  - zero-stall parallelFor while every worker is occupied by a slow submit() task
 *  - off-thread native image decoding via decodeImage() + plat::native::wait()
 */
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <future>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "core/threadpool.h"
#include "core/version.h"
#include "platform/canvas.h"
#include "platform/native/native.h"

using namespace fs;

static int failures = 0;

static void check(bool ok, const char* what) {
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    failures++;
  }
}

int main() {
  check(std::strcmp(PE_VERSION_STRING, "0.4.0") == 0, "PE_VERSION_STRING is 0.4.0");
  check(pe::VERSION_MAJOR == 0 && pe::VERSION_MINOR == 4 && pe::VERSION_PATCH == 0, "numeric version matches 0.4.0");

  ThreadPool& pool = ThreadPool::get();
  const int workers = pool.workers();
  std::printf("Progressive Engine %s: threadsAvailable=%d workers=%d\n", PE_VERSION_STRING, threadsAvailable() ? 1 : 0, workers);
  check(threadsAvailable() && workers >= 1, "pool has at least one worker");

  // 1. parallelFor writes every index exactly once
  {
    constexpr size_t N = 20000;
    std::vector<uint64_t> out(N, 0);
    parallelFor(N, [&](size_t i) { out[i] = static_cast<uint64_t>(i) * 3u + 1u; }, 64);
    bool ok = true;
    for (size_t i = 0; i < N; i++) {
      if (out[i] != static_cast<uint64_t>(i) * 3u + 1u) { ok = false; break; }
    }
    check(ok, "parallelFor writes every index");
  }

  // 2. submitted jobs complete and hand their results back
  {
    std::atomic<int> done{0};
    std::vector<std::future<int>> futs;
    for (int i = 0; i < 32; i++) {
      auto promise = std::make_shared<std::promise<int>>();
      futs.push_back(promise->get_future());
      pool.submit([i, promise, &done]() {
        done.fetch_add(1);
        promise->set_value(i * i);
      });
    }
    long sum = 0;
    for (auto& f : futs) sum += f.get();
    check(done.load() == 32, "all 32 jobs ran");
    check(sum == 31 * 32 * 63 / 6, "job results are intact");
  }

  // 3. parallelChunks splits [0, total) cleanly
  {
    const size_t total = 100000;
    std::atomic<size_t> processed{0};
    pool.parallelChunks(total, 1024, [&](size_t a, size_t b) {
      if (b > a) processed.fetch_add(b - a);
    });
    check(processed.load() == total, "parallelChunks covers the range once");
  }

  // 4. parallelFor propagates exceptions cleanly without hanging
  {
    bool caught = false;
    try {
      parallelFor(4096, [](size_t i) {
        if (i == 1337) throw std::runtime_error("boom");
      }, 256);
    } catch (const std::runtime_error& e) {
      caught = std::string(e.what()) == "boom";
    }
    check(caught, "parallelFor rethrows worker exception");
  }

  // 5. parallelFor does not stall behind long-running submit() jobs occupying all workers
  {
    std::atomic<int> entered{0};
    std::atomic<bool> release{false};
    std::vector<std::future<void>> blockers;
    for (int i = 0; i < workers; i++) {
      auto p = std::make_shared<std::promise<void>>();
      blockers.push_back(p->get_future());
      pool.submit([&, p]() {
        entered.fetch_add(1, std::memory_order_release);
        while (!release.load(std::memory_order_acquire)) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        p->set_value();
      });
    }
    const auto spinStart = std::chrono::steady_clock::now();
    while (entered.load(std::memory_order_acquire) < workers &&
           std::chrono::steady_clock::now() - spinStart < std::chrono::seconds(2)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::vector<int> vals(2048, 0);
    const auto t0 = std::chrono::steady_clock::now();
    parallelFor(vals.size(), [&](size_t i) { vals[i] = static_cast<int>(i + 7); }, 128);
    const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    release.store(true, std::memory_order_release);
    for (auto& f : blockers) f.get();
    bool ok = elapsedMs < 500;
    for (size_t i = 0; i < vals.size(); i++) {
      if (vals[i] != static_cast<int>(i + 7)) { ok = false; break; }
    }
    check(ok, "parallelFor finishes immediately even when all workers are busy");
  }

  // 6. Off-thread native decodeImage completes cleanly through plat::native::wait()
  {
    const std::string svg = "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"16\" height=\"12\"><rect width=\"16\" height=\"12\" fill=\"#00aa44\"/></svg>";
    Bytes bytes(svg.begin(), svg.end());
    Image img = plat::native::wait(decodeImage(std::move(bytes), "image/svg+xml"));
    check(img && img.width == 16 && img.height == 12, "off-thread decodeImage returns valid SVG image");
    freeImage(img);
  }

  if (failures == 0) {
    std::printf("threadpool_test: OK\n");
    return 0;
  }
  return 1;
}
