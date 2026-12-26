// SPDX-License-Identifier: AGPL-3.0-only
/**
 * Sparse 64-bit-indexed ownership container (`Sparse<T>`) and insertion-ordered pointer
 * set (`OrderedSet<T>`), providing the core data-structure semantics relied upon by the
 * runtime road network and signal system.
 *
 * Pipeline role & callers:
 * - `world/world.h` stores `World::nodes` (`Sparse<Node>`) and `World::edges` (`Sparse<Edge>`).
 * - `world/lanes.h` stores `LaneGraph::lanes` (`Sparse<Lane>`) and uses `OrderedSet<Node>` /
 *   `OrderedSet<Edge>` when deterministically assigning lane IDs during incremental chunk updates.
 * - `sim/signals.h` stores `SignalController` entries in `Sparse<SignalController>`.
 *
 * Why hash-paged 4096-slot pages (instead of a flat `std::vector`):
 * - In pan-Eurasian macro-world streaming, global node/edge IDs pack a macro-cell index in
 *   high bits (up to 2^53), creating vast empty ID ranges between loaded regions.
 * - `Sparse<T>` splits the 64-bit key `k` into page index `pi = k >> 12` and in-page slot
 *   `si = k & 0xFFF` (4,096 `std::unique_ptr<T>` slots per `Page`).
 * - A 1-entry hot-page cache (`lastPi_`, `lastPage_`) keeps sequential and local-chunk lookups
 *   O(1) without hashing; `livePages_` (`std::set<uint64_t>`) preserves strict ascending ID
 *   iteration order while skipping empty pages; pages are freed automatically as soon as
 *   `page->used` drops back to zero.
 * - Pointer stability invariant: each element is heap-allocated behind `std::unique_ptr<T>`,
 *   so raw `Node*` / `Edge*` / `Lane*` pointers held across `sim/`, `render/`, and `editor/`
 *   remain valid for the full lifetime of the object, regardless of insertions elsewhere.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <list>
#include <memory>
#include <set>
#include <unordered_map>
#include <utility>

namespace fs {

/**
 * Owning sparse associative array indexed by non-negative 64-bit integer IDs (`int64_t`).
 *
 * Key decomposition:
 * - `kPageShift = 12` -> `kPageSize = 4096` slots per page (`kPageMask = 0xFFF`).
 * - Given `i >= 0`, `pi = uint64_t(i) >> 12` selects the page in `pages_`, and
 *   `si = uint64_t(i) & 0xFFF` indexes `Page::slots[si]`.
 *
 * Performance & memory invariants:
 * - Lookup (`operator[]`): O(1) fast path when `pi == lastPi_` (mutable 1-entry cache),
 *   else single hash probe in `pages_`. Returns `nullptr` for negative or absent IDs.
 * - Memory reclamation: both `set(i, nullptr)` and `take(i)` decrement `page->used` and
 *   immediately erase the `Page` from `pages_` and `livePages_` (and invalidate the hot-page
 *   cache) when `page->used == 0`, preventing page leaks during long continental drives.
 * - Move semantics: transfers ownership cleanly and resets `other.lastPi_` to `UINT64_MAX`
 *   so moved-from instances never dereference stale page pointers.
 */
template <class T>
class Sparse {
 public:
  /** Bit shift and dimensions of each fixed-size 4096-slot sparse directory page.
   *  Named kPage* (not PAGE_SIZE) to avoid musl/Emscripten <limits.h> macro collision. */
  static constexpr size_t kPageShift = 12;
  static constexpr size_t kPageSize = size_t{1} << kPageShift;
  static constexpr size_t kPageMask = kPageSize - 1;

  /** One 4096-entry page; automatically reclaimed when `used` reaches 0. */
  struct Page {
    std::array<std::unique_ptr<T>, kPageSize> slots{};
    size_t used = 0;
  };

  Sparse() = default;
  Sparse(const Sparse&) = delete;
  Sparse& operator=(const Sparse&) = delete;
  Sparse(Sparse&& other) noexcept
      : pages_(std::move(other.pages_)),
        livePages_(std::move(other.livePages_)),
        size_(other.size_),
        count_(other.count_),
        lastPi_(other.lastPi_),
        lastPage_(other.lastPage_) {
    other.size_ = 0;
    other.count_ = 0;
    other.lastPi_ = std::numeric_limits<uint64_t>::max();
    other.lastPage_ = nullptr;
  }
  Sparse& operator=(Sparse&& other) noexcept {
    if (this != &other) {
      pages_ = std::move(other.pages_);
      livePages_ = std::move(other.livePages_);
      size_ = other.size_;
      count_ = other.count_;
      lastPi_ = other.lastPi_;
      lastPage_ = other.lastPage_;
      other.size_ = 0;
      other.count_ = 0;
      other.lastPi_ = std::numeric_limits<uint64_t>::max();
      other.lastPage_ = nullptr;
    }
    return *this;
  }

  /**
   * Look up element at 64-bit index `i`, returning `nullptr` if `i < 0`, page unallocated,
   * or slot empty. Updates the mutable 1-entry hot-page cache on hash hits.
   */
  T* operator[](int64_t i) const {
    if (i < 0) return nullptr;
    const uint64_t k = static_cast<uint64_t>(i);
    const uint64_t pi = k >> kPageShift;
    if (pi == lastPi_ && lastPage_) return lastPage_->slots[static_cast<size_t>(k & kPageMask)].get();
    const auto it = pages_.find(pi);
    if (it == pages_.end() || !it->second) return nullptr;
    lastPi_ = pi;
    lastPage_ = it->second.get();
    return lastPage_->slots[static_cast<size_t>(k & kPageMask)].get();
  }

  /** `a.length`: one more than the highest number that was ever used (64-bit safe on WASM32) */
  uint64_t size() const { return size_; }
  /** how many objects there are (`a.filter(Boolean).length`) */
  size_t count() const { return count_; }
  /** number of currently allocated 4096-slot pages (for diagnostics and tests) */
  size_t allocatedPages() const { return pages_.size(); }
  /** approximate heap footprint in bytes (hash directory + ordered index + live pages) */
  size_t allocatedBytes() const {
    const size_t dirBytes = pages_.bucket_count() * sizeof(void*) + pages_.size() * 64u + livePages_.size() * 48u;
    return dirBytes + pages_.size() * sizeof(Page);
  }

  /**
   * Insert or replace the owned object at index `i` (or erase it when `object == nullptr`).
   *
   * - Updates the monotonic high-water mark `size_ = max(size_, i + 1)` even for null writes,
   *   mirroring JS sparse array `length` semantics on 64-bit IDs.
   * - Allocates a new 4096-slot `Page` only on non-null insertion; frees the page immediately
   *   if a null write empties its last live slot.
   * - Returns the raw stable pointer to the stored object, or `nullptr` if `i < 0` or cleared.
   */
  T* set(int64_t i, std::unique_ptr<T> object) {
    if (i < 0) return nullptr;
    const uint64_t k = static_cast<uint64_t>(i);
    if (k + 1 > size_) size_ = k + 1;
    const uint64_t pi = k >> kPageShift;
    const size_t si = static_cast<size_t>(k & kPageMask);
    if (!object) {
      const auto it = pages_.find(pi);
      if (it != pages_.end() && it->second) {
        Page* page = it->second.get();
        auto& slot = page->slots[si];
        if (slot) {
          slot.reset();
          count_--;
          if (--page->used == 0) {
            if (lastPi_ == pi) {
              lastPi_ = std::numeric_limits<uint64_t>::max();
              lastPage_ = nullptr;
            }
            livePages_.erase(pi);
            pages_.erase(it);
          }
        }
      }
      return nullptr;
    }
    Page* page = nullptr;
    if (pi == lastPi_ && lastPage_) {
      page = lastPage_;
    } else {
      auto& entry = pages_[pi];
      if (!entry) {
        entry = std::make_unique<Page>();
        livePages_.insert(pi);
      }
      page = entry.get();
      lastPi_ = pi;
      lastPage_ = page;
    }
    auto& slot = page->slots[si];
    if (!slot) {
      page->used++;
      count_++;
    }
    slot = std::move(object);
    return slot.get();
  }

  /**
   * Detach and return ownership of the object at index `i` (`delete a[i]`), reclaiming the
   * enclosing page if it becomes empty.
   *
   * Used by `World::remove()` to transfer removed `Node`/`Edge` instances into a deferred
   * graveyard (`removed_`) so subscribers notified of chunk eviction can still read their
   * fields safely until the next `remove()` call.
   */
  std::unique_ptr<T> take(int64_t i) {
    if (i < 0) return nullptr;
    const uint64_t k = static_cast<uint64_t>(i);
    const uint64_t pi = k >> kPageShift;
    const auto it = pages_.find(pi);
    if (it == pages_.end() || !it->second) return nullptr;
    Page* page = it->second.get();
    const size_t si = static_cast<size_t>(k & kPageMask);
    auto& slot = page->slots[si];
    if (!slot) return nullptr;
    std::unique_ptr<T> out = std::move(slot);
    count_--;
    if (--page->used == 0) {
      if (lastPi_ == pi) {
        lastPi_ = std::numeric_limits<uint64_t>::max();
        lastPage_ = nullptr;
      }
      livePages_.erase(pi);
      pages_.erase(it);
    }
    return out;
  }

  /**
   * Forward iterator traversing every non-null `T*` in strict ascending index order.
   *
   * Walks `livePages_` (`std::set<uint64_t>`) in sorted page-number order and scans
   * `slots[0..4095]` within each live page, skipping unallocated ID gaps in O(live pages).
   */
  class iterator {
   public:
    using iterator_category = std::forward_iterator_tag;
    using value_type = T*;
    using difference_type = std::ptrdiff_t;
    using pointer = T**;
    using reference = T*;

    iterator(const Sparse* owner, std::set<uint64_t>::const_iterator pit, size_t si)
        : owner_(owner), pit_(pit), si_(si) {
      advance();
    }
    T* operator*() const { return curPage_->slots[si_].get(); }
    iterator& operator++() {
      ++si_;
      advance();
      return *this;
    }
    iterator operator++(int) {
      iterator copy = *this;
      ++(*this);
      return copy;
    }
    bool operator!=(const iterator& o) const { return pit_ != o.pit_ || si_ != o.si_; }
    bool operator==(const iterator& o) const { return pit_ == o.pit_ && si_ == o.si_; }

   private:
    void advance() {
      if (!owner_) return;
      const auto endIt = owner_->livePages_.end();
      while (pit_ != endIt) {
        if (!curPage_) {
          const auto it = owner_->pages_.find(*pit_);
          curPage_ = (it != owner_->pages_.end()) ? it->second.get() : nullptr;
        }
        if (curPage_ && curPage_->used > 0) {
          while (si_ < kPageSize) {
            if (curPage_->slots[si_]) return;
            ++si_;
          }
        }
        ++pit_;
        si_ = 0;
        curPage_ = nullptr;
      }
    }

    const Sparse* owner_ = nullptr;
    std::set<uint64_t>::const_iterator pit_{};
    size_t si_ = 0;
    const Page* curPage_ = nullptr;
  };
  iterator begin() const { return iterator(this, livePages_.begin(), 0); }
  iterator end() const { return iterator(this, livePages_.end(), 0); }

 private:
  std::unordered_map<uint64_t, std::unique_ptr<Page>> pages_;
  std::set<uint64_t> livePages_;
  uint64_t size_ = 0;
  size_t count_ = 0;
  mutable uint64_t lastPi_ = std::numeric_limits<uint64_t>::max();
  mutable Page* lastPage_ = nullptr;
};

/**
 * Insertion-ordered pointer set mirroring JavaScript's `Set<T>` iteration semantics.
 *
 * Combines a `std::list<T*>` (preserving deterministic first-insertion order for lane
 * numbering and chunk-update passes) with an `unordered_map<T*, list::iterator>` for
 * O(1) membership checks (`has`), insertion (`add`), and removal (`erase`).
 */
template <class T>
class OrderedSet {
 public:
  using const_iterator = typename std::list<T*>::const_iterator;

  /** false: it was in the set already (and keeps its place) */
  bool add(T* item) {
    if (where_.count(item)) return false;
    order_.push_back(item);
    where_[item] = std::prev(order_.end());
    return true;
  }
  /** `set.delete(item)` */
  bool erase(T* item) {
    auto it = where_.find(item);
    if (it == where_.end()) return false;
    order_.erase(it->second);
    where_.erase(it);
    return true;
  }
  bool has(T* item) const { return where_.count(item) > 0; }
  size_t size() const { return order_.size(); }
  bool empty() const { return order_.empty(); }
  const_iterator begin() const { return order_.begin(); }
  const_iterator end() const { return order_.end(); }

 private:
  std::list<T*> order_;
  std::unordered_map<T*, typename std::list<T*>::iterator> where_;
};

}  // namespace fs
