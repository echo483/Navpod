#pragma once

#include <cstdint>

namespace navpod {

// Acquisition liveness, not calibration or physical plausibility. One owner,
// one monotonic clock. TIM2 epoch starts at zero after device initialization.
enum class SensorHealth : uint8_t { Starting, Healthy, Stale, Failed };
inline constexpr uint64_t kPressureMaxAgeUs = 200000;

class SensorWatch {
public:
    constexpr explicit SensorWatch(uint64_t limit_us, bool initialized = true,
                                   uint64_t start_us = 0) noexcept
        : limit_(limit_us), last_(start_us), failed_(!initialized) {}

    // Call only on valid measurements. Idle polls, bad transfers and old
    // observations never extend the deadline. A timely sample can recover.
    [[nodiscard]] constexpr bool accept(uint64_t stamp, uint64_t now) noexcept {
        if (failed_ || stamp < last_ || (seen_ && stamp == last_) ||
            now < stamp || now - stamp > limit_) return false;
        if (stamp - last_ > limit_) missed_ = true;
        last_ = stamp;
        seen_ = true;
        return true;
    }

    [[nodiscard]] constexpr SensorHealth state(uint64_t now) const noexcept {
        if (failed_) return SensorHealth::Failed;
        if (now < last_ || now - last_ > limit_) return SensorHealth::Stale;
        return seen_ ? SensorHealth::Healthy : SensorHealth::Starting;
    }

    // Sticky gap survives recovery between two paced diagnostic reports.
    [[nodiscard]] constexpr uint32_t diagnostic(uint64_t now) noexcept {
        const auto s = state(now);
        if (s == SensorHealth::Stale) missed_ = true;
        return static_cast<uint32_t>(s) | (missed_ ? 4U : 0U);
    }

private:
    uint64_t limit_, last_;
    bool failed_, seen_{}, missed_{};
};

struct SensorWatches {
    SensorWatch imu{20000};  // four nominal IMU periods
    SensorWatch baro, mag;

    constexpr SensorWatches(bool pressure_ok, bool magnetic_ok) noexcept
        : baro(kPressureMaxAgeUs, pressure_ok), mag(125000, magnetic_ok) {}

    [[nodiscard]] constexpr uint32_t diagnostic(uint64_t now) noexcept {
        return imu.diagnostic(now) | (baro.diagnostic(now) << 4) | (mag.diagnostic(now) << 8);
    }
};

}  // namespace navpod
