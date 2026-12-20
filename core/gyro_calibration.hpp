#pragma once

#include "core/types.hpp"
#include "hal/bus.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>

namespace navpod::gyro_cal {

// Fixed, stationary bench. Gates screen gross motion and early transients;
// constant slow rotation around gravity is not observable as distinct from bias.
inline constexpr float kRad = std::numbers::pi_v<float> / 180.0f;
inline constexpr uint32_t kDiscard = 50, kFit = 400, kCheck = 200;
inline constexpr uint32_t kMaxPolls = kDiscard + kFit + kCheck + 50;
inline constexpr float kMaxResidual = 0.04f * kRad;  // startup consistency, not yaw accuracy

enum class Result : uint8_t { Ok, Transport, NotReady, Motion, Frozen, Unstable };

struct Report {
    Result result{Result::NotReady};
    uint32_t first_ready{kMaxPolls}, skipped{};
    float peak_start_z{}, shadow_z{}, max_residual{}, residual_z{};
};

// Welford statistics: constant storage, no sample buffer, one division per burst.
struct Window {
    uint32_t n{};
    std::array<float, 6> mean{}, m2{};

    [[nodiscard]] bool add(const ImuSample& s) noexcept {
        const float g2 = s.ax*s.ax + s.ay*s.ay + s.az*s.az;
        if (!(g2 >= 8.8f*8.8f && g2 <= 10.8f*10.8f)) return false;
        const std::array<float, 6> values{s.gx, s.gy, s.gz, s.ax, s.ay, s.az};
        for (unsigned i = 0; i < values.size(); ++i) {
            if (i < 3 && !(std::fabs(values[i]) <= 4.0f*kRad)) return false;
            if (n && std::fabs(values[i] - mean[i]) > (i < 3 ? 1.0f*kRad : 0.5f)) return false;
        }
        const float inv = 1.0f / static_cast<float>(++n);
        for (unsigned i = 0; i < values.size(); ++i) {
            const float delta = values[i] - mean[i];
            mean[i] += delta * inv;
            m2[i] += delta * (values[i] - mean[i]);
        }
        return true;
    }

    [[nodiscard]] Result quality() const noexcept {
        if (n < 2) return Result::NotReady;
        for (unsigned i = 0; i < m2.size(); ++i) {
            const float limit = i < 3 ? 0.20f*kRad : 0.08f;
            if (m2[i] == 0.0f) return Result::Frozen;
            if (!(m2[i] <= static_cast<float>(n - 1) * limit * limit)) return Result::Motion;
        }
        return Result::Ok;
    }
};

// One bounded attempt after IMU setup. Poll and drain during settling (BDU).
// The first 400 unfiltered polls are a diagnostic comparison with the old
// method, not input to the decision. No change to the active bias on failure.
template <class Imu, class DelayUs>
[[nodiscard]] Report run(Imu& imu, DelayUs wait_us) noexcept {
    Report report{};
    Window fit{}, check{};
    const auto prior = imu.gyro_bias();
    for (uint32_t poll = 0; poll < kMaxPolls; ++poll) {
        if (poll) wait_us(5000U);
        bool fresh{};
        ImuSample sample{};
        // No acquisition epoch yet. Poll order, not a fabricated timestamp,
        // distinguishes startup reads; none of these packets enters navigation.
        if (imu.data_ready(fresh) != hal::BusStatus::Ok ||
            imu.read_sample(0, sample) != hal::BusStatus::Ok) {
            report.result = Result::Transport;
            return report;
        }
        if (fresh && report.first_ready == kMaxPolls) report.first_ready = poll;
        if (poll < kFit) report.shadow_z += sample.gz / static_cast<float>(kFit);
        if (poll < kDiscard) {
            report.peak_start_z = std::fmax(report.peak_start_z, std::fabs(sample.gz));
            continue;
        }
        if (!fresh) {
            ++report.skipped;
            continue;
        }
        Window& w = fit.n < kFit ? fit : check;
        if (!w.add(sample)) {
            report.result = Result::Motion;
            return report;
        }
        if (check.n == kCheck) break;
    }
    if (check.n != kCheck) return report;
    report.result = fit.quality();
    if (report.result != Result::Ok) return report;
    report.result = check.quality();
    if (report.result != Result::Ok) return report;
    for (unsigned i = 0; i < 3; ++i) {
        const float diff = std::fabs(check.mean[i] - fit.mean[i]);
        report.max_residual = std::fmax(report.max_residual, diff);
        if (std::fabs(check.mean[i+3] - fit.mean[i+3]) > 0.05f) {
            report.result = Result::Motion;
            return report;
        }
    }
    report.residual_z = check.mean[2] - fit.mean[2];
    if (report.max_residual > kMaxResidual) {
        report.result = Result::Unstable;
        return report;
    }
    // Polling subtracts the prior bias. Convert the fitted correction back
    // to absolute sensor bias before committing, even on recalibration.
    imu.set_gyro_bias({prior.gx + fit.mean[0], prior.gy + fit.mean[1], prior.gz + fit.mean[2]});
    report.shadow_z += prior.gz;
    return report;
}

}  // namespace navpod::gyro_cal
