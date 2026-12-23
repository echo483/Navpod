#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace navpod {

// One producer owns head, one consumer owns tail. One slot stays unused so
// head == tail means empty. Release publishes data or returns a slot; acquire
// observes the other side before reading or reusing that storage.
template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert((Capacity & (Capacity - 1U)) == 0U && Capacity >= 2U,
                  "Capacity must be a power of 2 (>= 2)");
    static_assert(std::is_trivially_copyable_v<T>);

    static_assert(std::atomic<std::size_t>::is_always_lock_free);
    static_assert(std::atomic<uint32_t>::is_always_lock_free);

public:
    [[nodiscard]] static constexpr std::size_t capacity() noexcept {
        return Capacity - 1U;
    }

    // Producer only (ISR / DMA callback)
    [[nodiscard]] bool push(const T& item) noexcept {
        return push_depth(item) != 0U;
    }

    // Zero means rejected. Depth uses the tail already acquired for the space
    // check: exact when the ISR preempts its consumer, an upper bound if a
    // concurrent consumer advances. Never use it to reserve future space.
    [[nodiscard]] std::size_t push_depth(const T& item) noexcept {
        const std::size_t h = head_.load(std::memory_order_relaxed);
        const std::size_t next = (h + 1U) & kMask;

        const auto t = tail_.load(std::memory_order_acquire);
        if (next == t) {
            overruns_.fetch_add(1U, std::memory_order_relaxed);
            return 0U;
        }

        buf_[h] = item;
        head_.store(next, std::memory_order_release);
        return (next - t) & kMask;
    }

    // Producer only. Publish all items together or reject the whole batch.
    // Overruns count rejected operations, not the number of items in a batch.
    [[nodiscard]] bool try_push_all(std::span<const T> items) noexcept {
        const auto h = head_.load(std::memory_order_relaxed);
        const auto t = tail_.load(std::memory_order_acquire);
        const auto used = (h - t) & kMask;
        if (items.size() > capacity() - used) {
            overruns_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        auto next = h;
        for (const auto& item : items) {
            buf_[next] = item;
            next = (next + 1U) & kMask;
        }
        head_.store(next, std::memory_order_release);
        return true;
    }

    // Consumer only.
    [[nodiscard]] bool pop(T& out) noexcept {
        const std::size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) {
            return false;
        }

        out = buf_[t];
        tail_.store((t + 1U) & kMask, std::memory_order_release);
        return true;
    }

    // Snapshot only. Use push/pop, not size(), to decide if an operation succeeded.
    [[nodiscard]] std::size_t size() const noexcept {
        const std::size_t h = head_.load(std::memory_order_acquire);
        const std::size_t t = tail_.load(std::memory_order_acquire);
        return (h - t) & kMask;
    }

    [[nodiscard]] bool empty() const noexcept { return size() == 0U; }
    [[nodiscard]] bool full() const noexcept { return size() == capacity(); }

    [[nodiscard]] uint32_t overruns() const noexcept {
        return overruns_.load(std::memory_order_relaxed);
    }

private:
    static constexpr std::size_t kMask = Capacity - 1U;

    // CPU-only DTCM on the single-core M7: no inter-core cache-line padding.
    std::atomic<std::size_t> head_{0U};
    std::atomic<uint32_t> overruns_{0U};
    std::atomic<std::size_t> tail_{0U};
    std::array<T, Capacity> buf_{};
};
}  // namespace navpod
