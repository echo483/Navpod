#include "core/spoof_detector.hpp"
#include "core/types.hpp"

#include <cassert>
#include <cstdint>
#include <cstdio>

using navpod::EwState;
using navpod::EwTelemetry;
using navpod::FlowSample;
using navpod::GpsSample;
using navpod::SpoofConfig;
using navpod::SpoofDetector;

static GpsSample make_gps(uint64_t t_us, float vx, float vy, uint8_t fix = 3U) noexcept {
    return GpsSample{t_us, vx, vy, 0.9f, fix};
}

static FlowSample make_flow(uint64_t t_us, float vx, float vy, uint8_t q = 200U) noexcept {
    return FlowSample{t_us, vx, vy, 3.0f, q};
}

static void test_nominal_flight() {
    SpoofDetector det;
    for (uint64_t i = 0U; i < 100U; ++i) {
        const uint64_t t = i * 10'000U;  // 100 Hz
        const EwTelemetry out = det.update(make_gps(t, 5.1f, -2.0f),
                                           make_flow(t, 5.0f, -2.1f), t);
        assert(out.state == EwState::Nominal);
        assert(out.nis_d2 < 1.0f);
    }
}

static void test_single_glitch_rejected() {
    SpoofDetector det;
    const uint64_t t0 = 100'000U;
    const EwTelemetry spike = det.update(make_gps(t0, 12.0f, 0.0f),
                                         make_flow(t0, 2.0f, 0.0f), t0);
    assert(spike.state == EwState::Suspect);

    const uint64_t t1 = 110'000U;
    const EwTelemetry clean = det.update(make_gps(t1, 2.1f, 0.0f),
                                         make_flow(t1, 2.0f, 0.0f), t1);
    assert(clean.state == EwState::Nominal);
}

static void test_step_spoof_and_hysteresis_recovery() {
    SpoofDetector det;
    uint64_t t = 0U;

    // 5 consecutive spoofed ticks (50 ms at 100 Hz) must trip GpsDenied
    for (uint32_t i = 0U; i < 4U; ++i) {
        t += 10'000U;
        const EwTelemetry out = det.update(make_gps(t, 8.0f, 0.0f),
                                           make_flow(t, 2.0f, 0.0f), t);
        assert(out.state == EwState::Suspect);
    }
    t += 10'000U;
    const EwTelemetry tripped = det.update(make_gps(t, 8.0f, 0.0f),
                                           make_flow(t, 2.0f, 0.0f), t);
    assert(tripped.state == EwState::GpsDenied);

    // Must NOT recover after only 49 clean ticks
    for (uint32_t i = 0U; i < 49U; ++i) {
        t += 10'000U;
        const EwTelemetry out = det.update(make_gps(t, 2.0f, 0.0f),
                                           make_flow(t, 2.0f, 0.0f), t);
        assert(out.state == EwState::GpsDenied);
    }
    // 50th clean tick restores Nominal
    t += 10'000U;
    const EwTelemetry recovered = det.update(make_gps(t, 2.0f, 0.0f),
                                             make_flow(t, 2.0f, 0.0f), t);
    assert(recovered.state == EwState::Nominal);
}

static void test_gps_jamming_timeout_and_low_flow_quality() {
    SpoofDetector det;
    const GpsSample frozen_gps = make_gps(100'000U, 2.0f, 0.0f);

    // 600 ms later with no new GPS timestamp -> stale -> trips GpsDenied in 5 ticks
    for (uint32_t i = 0U; i < 5U; ++i) {
        const uint64_t now = 700'000U + i * 10'000U;
        const EwTelemetry out = det.update(frozen_gps, make_flow(now, 2.0f, 0.0f), now);
        if (i == 4U) {
            assert(out.state == EwState::GpsDenied);
        }
    }

    det.reset();
    assert(det.state() == EwState::Nominal);

    // Low flow quality (e.g., flying over dark water) must not falsely accuse GPS
    for (uint32_t i = 0U; i < 10U; ++i) {
        const uint64_t now = 1'000'000U + i * 10'000U;
        const EwTelemetry out = det.update(make_gps(now, 10.0f, 0.0f),
                                           make_flow(now, 0.0f, 0.0f, 10U), now);
        assert(out.state == EwState::Nominal);
    }

    // Stale optical flow (>500 ms old) must not falsely accuse GPS
    const FlowSample stale_flow = make_flow(1'000'000U, 0.0f, 0.0f, 220U);
    for (uint32_t i = 0U; i < 10U; ++i) {
        const uint64_t now = 2'000'000U + i * 10'000U;
        const EwTelemetry out = det.update(make_gps(now, 10.0f, 0.0f), stale_flow, now);
        assert(out.state == EwState::Nominal);
    }

    // NaN velocity must count as a bad tick (never as a good tick)
    const float nan_v = __builtin_nanf("");
    for (uint32_t i = 0U; i < 5U; ++i) {
        const uint64_t now = 3'000'000U + i * 10'000U;
        const EwTelemetry out = det.update(make_gps(now, nan_v, 0.0f),
                                           make_flow(now, 0.0f, 0.0f, 220U), now);
        if (i == 4U) {
            assert(out.state == EwState::GpsDenied);
        }
    }
}

int main() {
    test_nominal_flight();
    test_single_glitch_rejected();
    test_step_spoof_and_hysteresis_recovery();
    test_gps_jamming_timeout_and_low_flow_quality();
    std::printf("test_spoof_detector: all 4 tests passed\n");
    return 0;
}
