#pragma once

#include "core/types.hpp"

#include <cmath>
#include <cstdint>

namespace navpod {

struct SpoofConfig {
    float sigma_mps = 0.35f;          // combined GPS + flow velocity 1-sigma (m/s)
    float nis_threshold = 13.82f;     // chi-squared 2-DoF, p = 0.001
    uint64_t gps_timeout_us = 500'000U;
    uint64_t flow_timeout_us = 500'000U;
    uint32_t trip_count = 5U;         // consecutive bad ticks -> GpsDenied
    uint32_t recover_count = 50U;     // consecutive clean ticks -> Nominal
    uint8_t min_flow_quality = 50U;   // ignore flow when surface is featureless/dark
};

class SpoofDetector {
public:
    explicit constexpr SpoofDetector(SpoofConfig cfg = {}) noexcept : cfg_(cfg) {}

    [[nodiscard]] EwTelemetry update(const GpsSample& gps,
                                     const FlowSample& flow,
                                     uint64_t now_us) noexcept {
        const bool gps_stale = (now_us >= gps.timestamp_us) &&
                               ((now_us - gps.timestamp_us) > cfg_.gps_timeout_us);
        const bool gps_invalid = (gps.fix_type < 3U) || gps_stale;

        if (gps_invalid) {
            last_nis_ = cfg_.nis_threshold;
            on_bad_tick();
            return EwTelemetry{now_us, last_nis_, 0U, state_};
        }

        const bool flow_stale = (flow.timestamp_us == 0U) ||
                                ((now_us >= flow.timestamp_us) &&
                                 ((now_us - flow.timestamp_us) > cfg_.flow_timeout_us));
        if (flow_stale || flow.quality < cfg_.min_flow_quality) {
            return EwTelemetry{now_us, last_nis_, 0U, state_};
        }

        const float rx = gps.vx_mps - flow.vx_mps;
        const float ry = gps.vy_mps - flow.vy_mps;
        const float inv_var = 1.0f / (cfg_.sigma_mps * cfg_.sigma_mps);
        const float nis = (rx * rx + ry * ry) * inv_var;
        last_nis_ = std::isfinite(nis) ? nis : 999.0f;

        if (!std::isfinite(nis) || !(nis <= cfg_.nis_threshold)) {
            on_bad_tick();
        } else {
            on_good_tick();
        }

        return EwTelemetry{now_us, last_nis_, 0U, state_};
    }

    [[nodiscard]] EwState state() const noexcept { return state_; }
    [[nodiscard]] float last_nis() const noexcept { return last_nis_; }

    void reset() noexcept {
        state_ = EwState::Nominal;
        last_nis_ = 0.0f;
        bad_streak_ = 0U;
        good_streak_ = 0U;
    }

private:
    void on_bad_tick() noexcept {
        good_streak_ = 0U;
        if (bad_streak_ < cfg_.trip_count) {
            ++bad_streak_;
        }
        if (bad_streak_ >= cfg_.trip_count) {
            state_ = EwState::GpsDenied;
        } else if (state_ == EwState::Nominal) {
            state_ = EwState::Suspect;
        }
    }

    void on_good_tick() noexcept {
        bad_streak_ = 0U;
        if (good_streak_ < cfg_.recover_count) {
            ++good_streak_;
        }
        if (state_ == EwState::Suspect) {
            state_ = EwState::Nominal;
        } else if (state_ == EwState::GpsDenied && good_streak_ >= cfg_.recover_count) {
            state_ = EwState::Nominal;
        }
    }

    SpoofConfig cfg_{};
    EwState state_{EwState::Nominal};
    float last_nis_{0.0f};
    uint32_t bad_streak_{0U};
    uint32_t good_streak_{0U};
};

}  // namespace navpod
