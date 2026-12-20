#pragma once

#include "core/types.hpp"
#include "core/sensor_health.hpp"

#include <cmath>
#include <cstdint>

namespace navpod {

// Local bench displacement only. Keep the pod stationary during startup.
// Linearized hydrostatic relation at 15 C (R*T/g ~= 8434 m), not MSL or AGL.
class RelativeHeight {
public:
    static constexpr unsigned kReferenceSamples = 25;
    static constexpr uint64_t kMaxGapUs = kPressureMaxAgeUs;

    [[nodiscard]] bool update(uint64_t us, float pa, float c, BaroSample& out) noexcept {
        if (!(pa >= 30000 && pa <= 125000 && c >= -40 && c <= 85)) return false;
        if (count_ && us <= last_us_) return false;
        const bool gap = count_ && us - last_us_ > kMaxGapUs;
        last_us_ = us;
        if (count_ < kReferenceSamples) {
            if (gap) count_ = 0;
            reference_pa_ += (pa - reference_pa_) / static_cast<float>(++count_);
            if (count_ < kReferenceSamples) return false;
            filtered_pa_ = reference_pa_;
        } else {
            // 25 Hz pressure stream: smooth noise, but don't blend across an outage.
            filtered_pa_ = gap ? pa : filtered_pa_ + 0.2f * (pa - filtered_pa_);
        }
        const float height_m = 8434.0f * (reference_pa_ - filtered_pa_) / reference_pa_;
        out = {us, pa, height_m, c};
        return true;
    }

    [[nodiscard]] bool fresh(uint64_t now) const noexcept {
        return count_ == kReferenceSamples && now >= last_us_ && now - last_us_ <= kMaxGapUs;
    }

private:
    unsigned count_{};
    uint64_t last_us_{};
    float reference_pa_{}, filtered_pa_{};
};

// Calibration is specific to the mounted pod. Rows combine chip-to-FRD rotation
// and soft-iron correction. Subtract hard iron in chip coordinates first.
struct MagCalibration {
    float bias_ut[3];
    float to_frd[3][3];
    float min_ut, max_ut;

    [[nodiscard]] bool apply(uint64_t us, float x, float y, float z, MagSample& out) const noexcept {
        const auto axis = [&](unsigned i) {
            return to_frd[i][0] * (x - bias_ut[0]) + to_frd[i][1] * (y - bias_ut[1]) +
                   to_frd[i][2] * (z - bias_ut[2]);
        };
        const float a = axis(0), b = axis(1), c = axis(2);
        const float norm2 = a*a + b*b + c*c;
        if (!(min_ut > 0 && max_ut > min_ut && std::isfinite(max_ut) && std::isfinite(norm2) &&
              norm2 >= min_ut*min_ut && norm2 <= max_ut*max_ut)) return false;
        out = {us, a, b, c};
        return true;
    }
};

}  // namespace navpod
