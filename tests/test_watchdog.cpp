#include "core/sensor_health.hpp"
#include "core/watchdog_policy.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace navpod;
using namespace navpod::watchdog;

namespace {

// Deterministic virtual STM32H753 IWDG1 hardware countdown model.
// Simulates LSI clock skew (+-10%: 28.8 kHz slow to 35.2 kHz fast) at 1 us resolution.
struct VirtualIwdg {
    uint64_t timeout_us;
    uint64_t deadline_us;
    bool expired{false};
    uint32_t reload_count{0U};

    explicit VirtualIwdg(uint32_t lsi_hz, IwdgConfig cfg = iwdg_config_lsi32k(kTimeoutMs)) noexcept
        : timeout_us((static_cast<uint64_t>(cfg.reload_reg + 1U) * 32ULL * 1'000'000ULL) / lsi_hz),
          deadline_us(timeout_us) {}

    void kick(uint64_t now_us) noexcept {
        if (now_us >= deadline_us) {
            expired = true;
            return;
        }
        deadline_us = now_us + timeout_us;
        ++reload_count;
    }

    void advance_to(uint64_t now_us) noexcept {
        if (now_us >= deadline_us) {
            expired = true;
        }
    }
};

void test_reset_cause_decoding() {
    assert(decode_rcc_rsr(0U) == kResetNone);
    assert(std::strcmp(reset_cause_label(kResetNone), "UNKNOWN") == 0);

    const uint8_t por_pin = decode_rcc_rsr((1U << 23U) | (1U << 22U));
    assert(por_pin == (kResetPor | kResetPin));
    assert(std::strcmp(reset_cause_label(por_pin), "POR") == 0);

    const uint8_t iwdg_pin = decode_rcc_rsr((1U << 26U) | (1U << 22U));
    assert(iwdg_pin == (kResetIwdg1 | kResetPin));
    assert(std::strcmp(reset_cause_label(iwdg_pin), "IWDG1") == 0);

    assert(decode_rcc_rsr(1U << 21U) == kResetBor);
    assert(decode_rcc_rsr(1U << 24U) == kResetSft);
    assert(decode_rcc_rsr(1U << 28U) == kResetWwdg1);
    assert(decode_rcc_rsr(1U << 30U) == kResetLpwr);
    assert(std::strcmp(reset_cause_label(kResetSft), "SFT") == 0);
    assert(std::strcmp(reset_cause_label(kResetPin), "PIN") == 0);
    std::printf("  [PASS] RCC->RSR reset-cause decoding & priority labeling\n");
}

void test_nominal_60s_across_lsi_skew() {
    // Verify 60 s @ 200 Hz under nominal (32 kHz), fast (+10% = 35.2 kHz), and slow (-10% = 28.8 kHz) LSI.
    for (uint32_t lsi_hz : std::array{28800U, 32000U, 35200U}) {
        SensorWatches watches(true, true);
        WatchdogPolicy policy(0U);
        VirtualIwdg iwdg(lsi_hz);
        uint32_t dr_count = 0U;

        for (uint32_t tick = 1U; tick <= 12'000U; ++tick) {
            const uint64_t now_us = static_cast<uint64_t>(tick) * 5000ULL;
            assert(watches.imu.accept(now_us, now_us));
            if (tick % 8U == 0U) assert(watches.baro.accept(now_us, now_us));  // 25 Hz
            if (tick % 5U == 0U) assert(watches.mag.accept(now_us, now_us));   // 40 Hz
            ++dr_count;

            iwdg.advance_to(now_us);
            assert(!iwdg.expired);
            if (policy.evaluate(now_us, dr_count,
                                watches.imu.state(now_us),
                                watches.baro.state(now_us),
                                watches.mag.state(now_us)) == Decision::Kick) {
                iwdg.kick(now_us);
            }
            assert(!iwdg.expired);
            assert(policy.mode() == Mode::Nominal);
        }
        assert(policy.kicks() >= 599U && policy.kicks() <= 601U);
        assert(iwdg.reload_count == policy.kicks());
    }
    std::printf("  [PASS] Nominal 60s @ 200Hz across +-10%% LSI skew (0 false resets)\n");
}

void test_degraded_aux_keeps_kicking() {
    // Lost baro (failed at init) + lost mag (stales at t=1s) must stay Degraded and keep kicking.
    SensorWatches watches(false, true);
    WatchdogPolicy policy(0U);
    VirtualIwdg iwdg(35200U);  // worst-case fast LSI
    uint32_t dr_count = 0U;

    for (uint32_t tick = 1U; tick <= 2000U; ++tick) {
        const uint64_t now_us = static_cast<uint64_t>(tick) * 5000ULL;
        assert(watches.imu.accept(now_us, now_us));
        if (tick <= 200U && tick % 5U == 0U) assert(watches.mag.accept(now_us, now_us));
        ++dr_count;

        iwdg.advance_to(now_us);
        assert(!iwdg.expired);
        if (policy.evaluate(now_us, dr_count,
                            watches.imu.state(now_us),
                            watches.baro.state(now_us),
                            watches.mag.state(now_us)) == Decision::Kick) {
            iwdg.kick(now_us);
        }
        assert(policy.mode() == Mode::Degraded);
    }
    assert(!iwdg.expired);
    assert(policy.kicks() >= 99U);
    std::printf("  [PASS] Degraded aux sensors (baro failed, mag stale) -> Mode::Degraded, keeps kicking\n");
}

void test_stalled_imu_dma_triggers_reset() {
    // Run nominal for 1 s, then stall IMU DMA completely while foreground keeps polling.
    SensorWatches watches(true, true);
    WatchdogPolicy policy(0U);
    VirtualIwdg iwdg(32000U);
    uint32_t dr_count = 0U;
    uint64_t expired_at_us = 0U;

    for (uint32_t tick = 1U; tick <= 400U; ++tick) {
        const uint64_t now_us = static_cast<uint64_t>(tick) * 5000ULL;
        if (tick <= 200U) {
            assert(watches.imu.accept(now_us, now_us));
            ++dr_count;
        }
        if (tick % 8U == 0U) assert(watches.baro.accept(now_us, now_us));
        if (tick % 5U == 0U) assert(watches.mag.accept(now_us, now_us));

        iwdg.advance_to(now_us);
        if (iwdg.expired) {
            expired_at_us = now_us;
            break;
        }
        if (policy.evaluate(now_us, dr_count,
                            watches.imu.state(now_us),
                            watches.baro.state(now_us),
                            watches.mag.state(now_us)) == Decision::Kick) {
            iwdg.kick(now_us);
        }
    }
    assert(iwdg.expired);
    assert(policy.mode() == Mode::Fatal);
    // Stall began at 1,000,000 us; last kick was <= 1,000,000 us -> must reset within 500 ms.
    assert(expired_at_us >= 1'400'000ULL && expired_at_us <= 1'510'000ULL);
    std::printf("  [PASS] Stalled IMU/DMA -> Mode::Fatal, kick withheld, IWDG reset at +%llums\n",
                static_cast<unsigned long long>((expired_at_us - 1'000'000ULL) / 1000ULL));
}

void test_blind_loop_and_fatal_latch_withhold_kicks() {
    // 1. Blind superloop: evaluate() called repeatedly without advancing fg_progress.
    WatchdogPolicy blind(0U);
    VirtualIwdg iwdg(32000U);
    assert(blind.evaluate(5000U, 1U, SensorHealth::Healthy, SensorHealth::Healthy, SensorHealth::Healthy) == Decision::Kick);
    iwdg.kick(5000U);
    for (uint64_t t = 10'000U; t <= 600'000U; t += 5000U) {
        iwdg.advance_to(t);
        if (iwdg.expired) break;
        assert(blind.evaluate(t, 1U, SensorHealth::Healthy, SensorHealth::Healthy, SensorHealth::Healthy) == Decision::Hold);
    }
    assert(iwdg.expired);
    assert(blind.mode() == Mode::Fatal);

    // 2. Explicit fatal latch immediately withholds kick even with fresh progress.
    WatchdogPolicy latched(0U);
    assert(latched.evaluate(5000U, 1U, SensorHealth::Healthy, SensorHealth::Healthy, SensorHealth::Healthy, true) == Decision::Hold);
    assert(latched.mode() == Mode::Fatal);
    assert(latched.kicks() == 0U);

    // 3. Backward timestamp rejected safely.
    WatchdogPolicy mono(10'000U);
    assert(mono.evaluate(9'999U, 1U, SensorHealth::Healthy, SensorHealth::Healthy, SensorHealth::Healthy) == Decision::Hold);
    assert(mono.mode() == Mode::Fatal);
    std::printf("  [PASS] Blind-loop progress gate, fatal latch, and monotonic-clock guard\n");
}

}  // namespace

int main() {
    std::printf("Running test_watchdog:\n");
    test_reset_cause_decoding();
    test_nominal_60s_across_lsi_skew();
    test_degraded_aux_keeps_kicking();
    test_stalled_imu_dma_triggers_reset();
    test_blind_loop_and_fatal_latch_withhold_kicks();
    std::printf("test_watchdog: all 5 tests passed\n");
    return 0;
}
