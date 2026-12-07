#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace navpod {

template <typename T, std::size_t Capacity>
class SpscRingBuffer {
	static_assert((Capacity & (Capacity -1U)) == 0U && Capacity >= 2U,
	       "Capacity must be a power of 2 (>= 2)");
	static_assert(std::is_trivially_copyable_v<T>);

public:
	static constexpr std::size_t kCacheLineBytes = 64U;

	[[nodiscard]] static constexpr std::size_t capacity() noexcept {
		return Capacity - 1U;
	}

	// Producer only (ISR / DMA callback)
	[[nodiscard]] bool push(const T& item) noexcept {
		const std::size_t h = head_.load(std::memory_order_relaxed);
		const std::size_t next = (h + 1U) & kMask;

		if (next == tail_.load(std::memory_order_acquire)) {
			overruns_.fetch_add(1U, std::memory_order_relaxed);
			return false;
		}

		buf_[h] = item;
		head_.store(next, std::memory_order_release);
		return true;
	}

	// Consumer only (NavTask)
	[[nodiscard]] bool pop(T& out) noexcept {
		const std::size_t t = tail_.load(std::memory_order_relaxed);
		if (t == head_.load(std::memory_order_acquire)) {
			return false;
		}

		out = buf_[t];
		tail_.store((t + 1U) & kMask, std::memory_order_release);
		return true;
	}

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
	
	alignas(kCacheLineBytes) std::atomic<std::size_t> head_{0U};
	std::atomic<uint32_t> overruns_{0U};
	
	alignas(kCacheLineBytes) std::atomic<std::size_t> tail_{0U};
	alignas(kCacheLineBytes) std::array<T, Capacity> buf_{};
};
}  // namespace navpod
