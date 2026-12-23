#include "core/dead_reckoning.hpp"
#include "core/mavlink_messages.hpp"
#include "core/metrics.hpp"
#include "firmware/stm32h753/uart_rx.hpp"
#include "core/ring_buffer.hpp"
#include "core/spoof_detector.hpp"
#include "core/types.hpp"

#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace navpod;
using namespace navpod::mav;

namespace {

void test_rx_drain() {
    RxDrain rx;
    rx.record(0, 0, 9999);
    assert(rx.cycles_per_byte() == 0.0f && rx.peak_cycles == 0U);
    rx.record(1, 0xfffffff0U, 16U);
    assert(rx.peak_cycles == 32U && rx.budget_hits == 0U);
    rx.record(63, 0, 96);
    assert(rx.cycles_per_byte() == 2.0f && rx.budget_hits == 0U);
    rx.record(64, 0, 64);
    assert(rx.bytes == 128U && rx.peak_cycles == 96U && rx.budget_hits == 1U);
    rx.close_window();
    assert(rx.bytes == 0U && rx.peak_cycles == 0U && rx.cycles == 0U && rx.budget_hits == 1U);
}

void test_rx_faults() {
    struct Fifo {
        struct Status {
            unsigned head{};
            operator uint32_t() const {
                constexpr uint32_t flags[]{0x20, 0x22, 0x21, 0x24, 0x28, 0x20, 0};
                return flags[head];
            }
        } ISR;
        struct Data {
            Status& status;
            operator uint8_t() const { return static_cast<uint8_t>(status.head++); }
        } RDR{ISR};
        uint32_t ICR{};
    } port;
    volatile stm32h7::RxFaults faults{};
    unsigned n = 0;
    stm32h7::drain_rx(port, faults, 0U, [&](uint8_t byte) {
        constexpr uint8_t good[]{0U, 4U, 5U};
        assert(n < 3U && good[n] == byte);
        ++n;
    });
    assert(n == 3U && port.ISR.head == 6U && port.ICR == 8U);
    assert(faults.count == 4U && faults.flags == 15U && faults.first_tick == 0U);
    struct Empty { uint32_t ISR{8U}, ICR{}, RDR{}; } empty;
    stm32h7::drain_rx(empty, faults, 37U, [](uint8_t) { assert(false); });
    assert(faults.count == 5U && faults.first_tick == 0U && faults.last_tick == 37U);
    assert(empty.ICR == 8U);
}

using Clock = std::chrono::steady_clock;

[[nodiscard]] uint32_t elapsed_ns(Clock::time_point start, Clock::time_point end) noexcept {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count();
    return (ns > 0) ? static_cast<uint32_t>(ns) : 0U;
}

void test_release_timing() {
    ReleaseTiming timing{};
    constexpr uint64_t start = 4'294'965'000ULL;  // cross 32-bit microsecond rollover
    timing.record(start, start + 4999U, 5000U);
    assert(timing.max_us == 4999U && timing.late == 0U);
    timing.record(start, start + 5000U, 5000U);
    assert(timing.max_us == 5000U && timing.late == 1U);
    timing.record(start, start + 10'045U, 5000U);  // one late sample, not two
    timing.record(start, start + 90U, 5000U);
    assert(timing.max_us == 10'045U && timing.late == 2U);

    const auto round_trip = [](const char* key, float value) {
        uint8_t wire[kMaxFrameBytes]{};
        const auto n = encode_named_value_float(wire, sizeof(wire), 0U, 1U, 191U, 500U, key, value);
        assert(n > 0U);
        Parser parser;
        Frame frame{};
        for (std::size_t i = 0; i < n; ++i) {
            assert(parser.parse_byte(wire[i], frame) == (i + 1U == n));
        }
        MsgNamedValueFloat out{};
        assert(decode_named_value_float(frame, out));
        assert(std::strncmp(out.name.data(), key, out.name.size()) == 0);
        assert(out.value == value && out.time_boot_ms == 500U);
    };
    round_trip("tim_dr_us", static_cast<float>(timing.max_us));
    round_trip("dr_late", static_cast<float>(timing.late));
}

void test_stage_histogram_and_percentiles() {
    // Verify exact CLZ power-of-2 bucket boundaries
    assert(StageMetrics::bucket_index(0U) == 0U);
    assert(StageMetrics::bucket_index(127U) == 0U);
    assert(StageMetrics::bucket_index(128U) == 1U);
    assert(StageMetrics::bucket_index(255U) == 1U);
    assert(StageMetrics::bucket_index(256U) == 2U);
    assert(StageMetrics::bucket_index(512U) == 3U);
    assert(StageMetrics::bucket_index(131072U) == 11U);
    assert(StageMetrics::bucket_index(999999U) == 11U);

    // 95 fast samples (100 ns), 4 medium (600 ns), 1 tail outlier (5000 ns)
    StageMetrics m;
    for (int i = 0; i < 95; ++i) {
        m.record_ns(100U);
    }
    for (int i = 0; i < 4; ++i) {
        m.record_ns(600U);
    }
    m.record_ns(5000U);

    assert(m.samples == 100U);
    assert(m.min_ns == 100U);
    assert(m.max_ns == 5000U);
    assert(m.max_jitter_ns == 4400U);  // |5000 - 600|
    assert(m.mean_ns() == (95U * 100U + 4U * 600U + 5000U) / 100U);
    assert(m.percentile_upper_ns(50U) == 128U);
    assert(m.percentile_upper_ns(95U) == 128U);
    assert(m.percentile_upper_ns(99U) == 1024U);
    assert(m.percentile_upper_ns(100U) == 5000U);

    std::printf("  [PASS] StageMetrics CLZ log2 buckets, mean/p50/p95/p99, WCET, jitter\n");
}

void print_stage_row(const char* name, const StageMetrics& s) {
    std::printf("  %-16s | n=%5llu | mean=%6u ns | p99<=%6u ns | wcet=%6u ns | jitter=%6u ns\n",
                name,
                static_cast<unsigned long long>(s.samples),
                s.mean_ns(),
                s.percentile_upper_ns(99U),
                s.max_ns,
                s.max_jitter_ns);
}

// Profiles 1,000 full closed-loop ticks (Ring -> MAVLink Parse -> DR -> Spoof -> MAVLink TX)
// so we can pinpoint stage-by-stage bottlenecks with real measured numbers.
void test_full_pipeline_observability() {
    static constexpr uint32_t kTicks = 1000U;
    SpscRingBuffer<uint8_t, 2048> rx_ring;
    Parser parser;
    DeadReckoning dr;
    SpoofDetector spoof;
    PipelineMetrics metrics;

    uint8_t wire_buf[kMaxFrameBytes]{};
    uint8_t tx_buf[kMaxFrameBytes]{};
    uint8_t fc_seq = 0U;
    uint8_t nav_seq = 0U;
    EwTelemetry last_ew{};

    for (uint32_t tick = 0U; tick < kTicks; ++tick) {
        const uint64_t t_us = static_cast<uint64_t>(tick + 1U) * 10'000U;
        const bool spoofed = (tick >= 500U);

        // Producer (simulated UART DMA ISR): push OPTICAL_FLOW_RAD + GPS_RAW_INT bytes
        const MsgOpticalFlowRad flow_msg{
            t_us, 10'000U, 0.0f, 0.01f, 0.0f, 0.0f, 0.0f, 0U, 4.0f, 2500, 0U, 220U,
        };
        const std::size_t fn = encode_optical_flow_rad(wire_buf, sizeof(wire_buf), fc_seq++, 1U, 1U, flow_msg);
        for (std::size_t i = 0U; i < fn; ++i) {
            assert(rx_ring.push(wire_buf[i]));
        }
        const MsgGpsRawInt gps_msg{
            t_us, 340522350, -1182436830, 85000, 90U, 120U,
            static_cast<uint16_t>(spoofed ? 1000U : 400U),
            static_cast<uint16_t>(spoofed ? 9000U : 0U),
            3U, 12U,
        };
        const std::size_t gn = encode_gps_raw_int(wire_buf, sizeof(wire_buf), fc_seq++, 1U, 1U, gps_msg);
        for (std::size_t i = 0U; i < gn; ++i) {
            assert(rx_ring.push(wire_buf[i]));
        }
        metrics.update_ring_depth(rx_ring.size(), rx_ring.overruns());

        // Consumer (NavTask): profile each stage independently + end-to-end
        const auto t_e2e_start = Clock::now();

        // Stage 1: Ring drain into local burst scratch buffer
        std::array<uint8_t, 256> burst{};
        std::size_t burst_n = 0U;
        const auto t_ring_start = Clock::now();
        uint8_t b = 0U;
        while (burst_n < burst.size() && rx_ring.pop(b)) {
            burst[burst_n++] = b;
        }
        metrics.ring_drain.record_ns(elapsed_ns(t_ring_start, Clock::now()));

        // Stage 2: MAVLink v2 streaming byte FSM + CRC
        Frame rx_frame{};
        MsgOpticalFlowRad dec_flow{};
        MsgGpsRawInt dec_gps{};
        bool got_flow = false;
        bool got_gps = false;
        const auto t_parse_start = Clock::now();
        for (std::size_t i = 0U; i < burst_n; ++i) {
            if (!parser.parse_byte(burst[i], rx_frame)) {
                continue;
            }
            if (rx_frame.msgid == kMsgOpticalFlowRad) {
                got_flow = decode_optical_flow_rad(rx_frame, dec_flow);
            } else if (rx_frame.msgid == kMsgGpsRawInt) {
                got_gps = decode_gps_raw_int(rx_frame, dec_gps);
            }
        }
        metrics.mav_parse.record_ns(elapsed_ns(t_parse_start, Clock::now()));
        assert(got_flow && got_gps);

        // Stage 3: Dead-reckoning fusion (IMU + optical flow)
        const auto t_dr_start = Clock::now();
        dr.update_imu(ImuSample{t_us, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f});
        const NavEstimate est = dr.update_flow(to_raw_flow_sample(dec_flow));
        metrics.dead_reckoning.record_ns(elapsed_ns(t_dr_start, Clock::now()));
        assert(est.valid == 1U);

        // Stage 4: Chi-squared spoof/jam detection
        const auto t_spoof_start = Clock::now();
        last_ew = spoof.update(to_gps_sample(dec_gps), to_flow_sample(est), t_us);
        metrics.spoof_detect.record_ns(elapsed_ns(t_spoof_start, Clock::now()));

        // Stage 5: MAVLink v2 TX encode (telemetry + EKF3 switch on GpsDenied)
        const auto t_enc_start = Clock::now();
        const std::size_t n_telem = encode_named_value_float(
            tx_buf, sizeof(tx_buf), nav_seq++, 1U, 191U,
            static_cast<uint32_t>(t_us / 1000U), "nis_d2", last_ew.nis_d2, &metrics.tx);
        assert(n_telem > 0U);
        if (tick == 504U) {
            const std::size_t n_cmd = encode_set_ekf_source_set(
                tx_buf, sizeof(tx_buf), nav_seq++, 1U, 191U, 1U, 1U, 2U, 0U, &metrics.tx);
            assert(n_cmd > 0U);
        }
        metrics.mav_encode.record_ns(elapsed_ns(t_enc_start, Clock::now()));

        metrics.e2e_tick.record_ns(elapsed_ns(t_e2e_start, Clock::now()));
        metrics.stamp_wcet(last_ew);
    }

    metrics.rx = parser.stats();
    assert(metrics.ring_overruns == 0U);
    assert(metrics.ring_high_water == 98U);  // 56 B OPTICAL_FLOW_RAD + 42 B GPS_RAW_INT
    assert(metrics.rx.rx_frames == kTicks * 2U);
    assert(metrics.rx.crc_errors == 0U);
    assert(metrics.rx.seq_drops == 0U);
    assert(metrics.tx.tx_frames == kTicks + 1U);
    assert(metrics.tx.v2_bytes_saved > 0U);
    assert(last_ew.state == EwState::GpsDenied);
    assert(last_ew.loop_wcet_us > 0U);

    std::printf("  [PASS] 1000-tick pipeline observability (ring_hwm=%u/2047 B, rx=%llu B, tx=%llu B, v2_trim_saved=%u B):\n",
                metrics.ring_high_water,
                static_cast<unsigned long long>(metrics.rx.rx_bytes),
                static_cast<unsigned long long>(metrics.tx.tx_bytes),
                metrics.tx.v2_bytes_saved);
    print_stage_row("ring_drain", metrics.ring_drain);
    print_stage_row("mav_parse", metrics.mav_parse);
    print_stage_row("dead_reckoning", metrics.dead_reckoning);
    print_stage_row("spoof_detect", metrics.spoof_detect);
    print_stage_row("mav_encode", metrics.mav_encode);
    print_stage_row("e2e_tick", metrics.e2e_tick);
}

}  // namespace

int main() {
    std::printf("Running test_metrics:\n");
    test_rx_drain();
    test_rx_faults();
    test_release_timing();
    test_stage_histogram_and_percentiles();
    test_full_pipeline_observability();
    std::printf("test_metrics: all 5 tests passed\n");
    return 0;
}
