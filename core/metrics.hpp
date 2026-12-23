#pragma once

#include "core/types.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace navpod {

// Completed samples only. Peripheral faults and queue drops have separate counters.
struct ReleaseTiming {
    uint64_t max_us{};
    uint32_t late{};

    constexpr void record(uint64_t release_us, uint64_t done_us, uint32_t period_us) noexcept {
        const auto elapsed = done_us - release_us;
        if (elapsed >= period_us) {
            ++late;
        }
        if (elapsed > max_us) {
            max_us = elapsed;
        }
    }
};

// Zero-heap, O(1) latency & jitter profiler for real-time pipeline stages.
// Platform-agnostic: caller passes elapsed nanoseconds (steady_clock on Linux host,
// DWT->CYCCNT scaled to ns on STM32H7 Cortex-M7).
//
// Power-of-2 histogram uses C++23 std::bit_width (compiles to single ARM CLZ / x86 LZCNT)
// to report percentile upper bounds without sorting. Only the buckets occupy 48 bytes.
struct StageMetrics {
    static constexpr std::size_t kNumBuckets = 12U;
    static constexpr uint32_t kMinBucketUpperNs = 128U;  // bucket 0: [0, 128) ns

    uint64_t samples{0U};
    uint64_t total_ns{0U};
    uint32_t last_ns{0U};
    uint32_t min_ns{0xFFFFFFFFU};
    uint32_t max_ns{0U};         // Largest observed sample, not a proven WCET
    uint32_t max_jitter_ns{0U};  // Peak |sample[k] - sample[k-1]|
    std::array<uint32_t, kNumBuckets> buckets{};

    constexpr void record_ns(uint32_t elapsed_ns) noexcept {
        if (samples > 0U) {
            const uint32_t diff =
                (elapsed_ns >= last_ns) ? (elapsed_ns - last_ns) : (last_ns - elapsed_ns);
            if (diff > max_jitter_ns) {
                max_jitter_ns = diff;
            }
        }
        ++samples;
        total_ns += elapsed_ns;
        last_ns = elapsed_ns;
        if (elapsed_ns < min_ns) {
            min_ns = elapsed_ns;
        }
        if (elapsed_ns > max_ns) {
            max_ns = elapsed_ns;
        }
        ++buckets[bucket_index(elapsed_ns)];
    }

    [[nodiscard]] constexpr uint32_t mean_ns() const noexcept {
        return (samples == 0U) ? 0U : static_cast<uint32_t>(total_ns / samples);
    }

    // Returns upper bound (ns) for percentile pct in [1..100], clamped to measured max_ns.
    [[nodiscard]] constexpr uint32_t percentile_upper_ns(uint32_t pct) const noexcept {
        if (samples == 0U) {
            return 0U;
        }
        const uint32_t clamped_pct = (pct > 100U) ? 100U : ((pct == 0U) ? 1U : pct);
        const uint64_t target = (samples * clamped_pct + 99U) / 100U;
        uint64_t cum = 0U;
        for (std::size_t i = 0U; i < kNumBuckets; ++i) {
            cum += buckets[i];
            if (cum >= target) {
                const uint32_t upper = bucket_upper_ns(i);
                return (upper < max_ns) ? upper : max_ns;
            }
        }
        return max_ns;
    }

    [[nodiscard]] static constexpr std::size_t bucket_index(uint32_t ns) noexcept {
        if (ns < kMinBucketUpperNs) {
            return 0U;
        }
        // bit_width(128) = 8 -> bucket 1 ([128, 256) ns)
        const std::size_t idx = static_cast<std::size_t>(std::bit_width(ns) - 7);
        return (idx < kNumBuckets) ? idx : (kNumBuckets - 1U);
    }

    [[nodiscard]] constexpr uint32_t bucket_upper_ns(std::size_t idx) const noexcept {
        if (idx >= kNumBuckets - 1U) {
            return max_ns;
        }
        return kMinBucketUpperNs << idx;
    }

    constexpr void reset() noexcept { *this = StageMetrics{}; }
};

struct TxLinkStats {
    uint64_t tx_bytes{0U};
    uint32_t tx_frames{0U};
    uint32_t v2_bytes_saved{0U};  // wire bytes saved by MAVLink v2 zero-truncation
    uint32_t encode_failures{0U};

    constexpr void record_tx(std::size_t wire_bytes, uint8_t full_payload_len, uint8_t wire_payload_len) noexcept {
        tx_bytes += wire_bytes;
        ++tx_frames;
        if (full_payload_len > wire_payload_len) {
            v2_bytes_saved += static_cast<uint32_t>(full_payload_len - wire_payload_len);
        }
    }
};

// Single foreground writer. DWT bracket includes interrupt preemption and
// dispatch, excludes idle passes and WFI. Reset only the window at report.
struct RxDrain {
    static constexpr unsigned budget = 64U;
    uint32_t peak_cycles{}, cycles{}, bytes{}, budget_hits{};

    constexpr void record(unsigned n, uint32_t start, uint32_t end) noexcept {
        if (n == 0U) return;
        const auto elapsed = end - start;
        if (elapsed > peak_cycles) peak_cycles = elapsed;
        cycles += elapsed;  // disjoint drains over a nominal 500 ms at 64 MHz
        bytes += n;
        if (n == budget) ++budget_hits;
    }
    [[nodiscard]] constexpr float cycles_per_byte() const noexcept {
        return bytes ? static_cast<float>(cycles) / static_cast<float>(bytes) : 0.0f;
    }
    constexpr void close_window() noexcept { peak_cycles = cycles = bytes = 0U; }
};

struct RxLinkStats {
    uint32_t resync_frames{0U};
    uint64_t rx_bytes{0U};
    uint32_t rx_frames{0U};
    uint32_t crc_errors{0U};
    uint32_t unknown_msgids{0U};
    uint32_t incompat_drops{0U};
    uint32_t seq_drops{0U};
};

// System-wide observability snapshot across every NavPod pipeline stage.
// Pinpoints whether latency sits in ring drainage, MAVLink framing, GNC math, or spoof FSM.
struct PipelineMetrics {
    StageMetrics ring_drain{};      // SpscRingBuffer pop & burst drain
    StageMetrics mav_parse{};       // MAVLink v2 streaming FSM + CRC-16
    StageMetrics dead_reckoning{};  // IMU/Mag/OpticalFlow GNC fusion
    StageMetrics spoof_detect{};    // Chi-squared NIS + hysteresis FSM
    StageMetrics mav_encode{};      // MAVLink v2 framing + zero-trim + CRC-16
    StageMetrics e2e_tick{};        // Full wire-in -> EKF3-decision-out tick

    uint32_t ring_high_water{0U};   // Peak SpscRingBuffer occupancy observed
    uint32_t ring_overruns{0U};     // Mirrored from SpscRingBuffer::overruns()
    TxLinkStats tx{};
    RxLinkStats rx{};

    constexpr void update_ring_depth(std::size_t current_depth, uint32_t overruns) noexcept {
        const uint32_t d = static_cast<uint32_t>(current_depth);
        if (d > ring_high_water) {
            ring_high_water = d;
        }
        ring_overruns = overruns;
    }

    // Populates EwTelemetry::loop_wcet_us from measured end-to-end WCET (ns -> us, ceiling).
    constexpr void stamp_wcet(EwTelemetry& ew) const noexcept {
        ew.loop_wcet_us = (e2e_tick.max_ns + 999U) / 1000U;
    }

    constexpr void reset() noexcept { *this = PipelineMetrics{}; }
};

static_assert(std::is_trivially_copyable_v<StageMetrics>);
static_assert(std::is_trivially_copyable_v<TxLinkStats>);
static_assert(std::is_trivially_copyable_v<RxLinkStats>);
static_assert(std::is_trivially_copyable_v<PipelineMetrics>);

}  // namespace navpod
