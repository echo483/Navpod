#pragma once

#include "core/sensor_health.hpp"

#include <cstdint>

namespace navpod::watchdog {

// Health-aware foreground watchdog policy (portable, zero-heap, deterministic).
//
// Policy contract for real-world inertial navigation:
//   - Nominal  : IMU healthy + foreground DR advancing + aux sensors healthy -> Kick.
//   - Degraded : IMU healthy + foreground DR advancing, baro/mag stale/failed -> Kick
//                (never reboot mid-flight for a lost auxiliary I2C sensor).
//   - Fatal    : IMU stale/failed, no foreground progress, or fatal latch     -> Hold
//                (withhold kick so hardware IWDG1 forces a clean MCU reset).
//
// Never feed IWDG from an ISR or an unconditional superloop tail.
inline constexpr uint32_t kTimeoutMs = 500U;          // hardware IWDG1 nominal timeout
inline constexpr uint64_t kKickIntervalUs = 100'000U; // 10 Hz kick cadence (5x margin)
inline constexpr uint64_t kMaxProgressGapUs = 100'000U;

enum class Mode : uint8_t { Nominal, Degraded, Fatal };
enum class Decision : uint8_t { Hold, Kick };

// Compact 8-bit reset-cause bitmask decoded from STM32H753 RCC->RSR (RM0433 §8.7.36).
// Fits losslessly in IEEE-754 float32 telemetry (rst_cause).
enum ResetBit : uint8_t {
    kResetNone  = 0x00U,
    kResetBor   = 0x01U,  // RCC_RSR_BORRSTF   (bit 21)
    kResetPin   = 0x02U,  // RCC_RSR_PINRSTF   (bit 22)
    kResetPor   = 0x04U,  // RCC_RSR_PORRSTF   (bit 23)
    kResetSft   = 0x08U,  // RCC_RSR_SFTRSTF   (bit 24)
    kResetIwdg1 = 0x10U,  // RCC_RSR_IWDG1RSTF (bit 26)
    kResetWwdg1 = 0x20U,  // RCC_RSR_WWDG1RSTF (bit 28)
    kResetLpwr  = 0x40U,  // RCC_RSR_LPWRRSTF  (bit 30)
};

[[nodiscard]] constexpr uint8_t decode_rcc_rsr(uint32_t rsr) noexcept {
    uint8_t mask = kResetNone;
    if ((rsr & (1U << 21U)) != 0U) mask |= kResetBor;
    if ((rsr & (1U << 22U)) != 0U) mask |= kResetPin;
    if ((rsr & (1U << 23U)) != 0U) mask |= kResetPor;
    if ((rsr & (1U << 24U)) != 0U) mask |= kResetSft;
    if ((rsr & (1U << 26U)) != 0U) mask |= kResetIwdg1;
    if ((rsr & (1U << 28U)) != 0U) mask |= kResetWwdg1;
    if ((rsr & (1U << 30U)) != 0U) mask |= kResetLpwr;
    return mask;
}

[[nodiscard]] constexpr const char* reset_cause_label(uint8_t mask) noexcept {
    if ((mask & kResetIwdg1) != 0U) return "IWDG1";
    if ((mask & kResetWwdg1) != 0U) return "WWDG1";
    if ((mask & kResetSft)   != 0U) return "SFT";
    if ((mask & kResetPor)   != 0U) return "POR";
    if ((mask & kResetBor)   != 0U) return "BOR";
    if ((mask & kResetPin)   != 0U) return "PIN";
    if ((mask & kResetLpwr)  != 0U) return "LPWR";
    return "UNKNOWN";
}

// STM32H753 IWDG1 prescaler (PR[2:0]) and 12-bit reload (RLR[11:0]) for 32 kHz nominal LSI.
// PR=3 (/32) -> 1.000 kHz tick -> RLR = timeout_ms - 1 (valid 1..4096 ms).
struct IwdgConfig {
    uint32_t prescaler_reg;  // IWDG_PR value (3 = /32)
    uint32_t reload_reg;     // IWDG_RLR value (0..4095)
    uint32_t nominal_ms;
};

[[nodiscard]] constexpr IwdgConfig iwdg_config_lsi32k(uint32_t timeout_ms) noexcept {
    const uint32_t clamped = timeout_ms < 1U ? 1U : (timeout_ms > 4096U ? 4096U : timeout_ms);
    return IwdgConfig{3U, clamped - 1U, clamped};
}

static_assert(iwdg_config_lsi32k(kTimeoutMs).prescaler_reg == 3U);
static_assert(iwdg_config_lsi32k(kTimeoutMs).reload_reg == 499U);

class WatchdogPolicy {
public:
    constexpr explicit WatchdogPolicy(uint64_t start_us = 0U,
                                      uint64_t kick_interval_us = kKickIntervalUs,
                                      uint64_t max_progress_gap_us = kMaxProgressGapUs) noexcept
        : start_us_(start_us),
          last_progress_us_(start_us),
          kick_interval_us_(kick_interval_us),
          max_progress_gap_us_(max_progress_gap_us) {}

    [[nodiscard]] constexpr Decision evaluate(uint64_t now_us,
                                              uint32_t fg_progress,
                                              SensorHealth imu,
                                              SensorHealth baro,
                                              SensorHealth mag,
                                              bool fatal_latch = false) noexcept {
        if (fatal_latch || imu == SensorHealth::Stale || imu == SensorHealth::Failed) {
            mode_ = Mode::Fatal;
            return Decision::Hold;
        }
        if (now_us < last_progress_us_ || now_us < start_us_) {
            mode_ = Mode::Fatal;
            return Decision::Hold;
        }
        if (fg_progress != last_progress_) {
            last_progress_ = fg_progress;
            last_progress_us_ = now_us;
        }
        if ((now_us - last_progress_us_) > max_progress_gap_us_) {
            mode_ = Mode::Fatal;
            return Decision::Hold;
        }
        if (imu == SensorHealth::Starting && (now_us - start_us_) > max_progress_gap_us_) {
            mode_ = Mode::Fatal;
            return Decision::Hold;
        }

        const bool aux_ok =
            (baro == SensorHealth::Healthy || baro == SensorHealth::Starting) &&
            (mag == SensorHealth::Healthy || mag == SensorHealth::Starting);
        mode_ = aux_ok ? Mode::Nominal : Mode::Degraded;

        if (fg_progress == last_kicked_progress_) {
            return Decision::Hold;
        }
        if (kicks_ == 0U || (now_us >= last_kick_us_ && (now_us - last_kick_us_) >= kick_interval_us_)) {
            last_kicked_progress_ = fg_progress;
            last_kick_us_ = now_us;
            ++kicks_;
            return Decision::Kick;
        }
        return Decision::Hold;
    }

    [[nodiscard]] constexpr Mode mode() const noexcept { return mode_; }
    [[nodiscard]] constexpr uint32_t kicks() const noexcept { return kicks_; }

private:
    uint64_t start_us_;
    uint64_t last_progress_us_;
    uint64_t last_kick_us_{0U};
    uint64_t kick_interval_us_;
    uint64_t max_progress_gap_us_;
    uint32_t last_progress_{0U};
    uint32_t last_kicked_progress_{0U};
    uint32_t kicks_{0U};
    Mode mode_{Mode::Nominal};
};

}  // namespace navpod::watchdog
