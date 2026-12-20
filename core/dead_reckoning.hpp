#pragma once

#include "core/types.hpp"
#include "core/sensor_health.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>

namespace navpod {

struct DeadReckoningConfig {
    float gravity_mps2 = 9.80665f;
    float accel_alpha = 0.02f;       // complementary weight for accel tilt correction
    float mag_alpha = 0.02f;         // complementary weight for tilt-comp mag yaw correction
    float accel_gate_mps2 = 1.5f;    // reject accel tilt fusion when | ||a|| - g | > gate
    float min_range_m = 0.08f;       // MTF-01P ToF minimum valid range (m)
    float max_range_m = 12.0f;       // MTF-01P ToF maximum valid range (m)
    float max_tilt_rad = 0.610865f;  // 35 deg — reject steep-bank optical flow
    float max_dt_s = 0.25f;          // clamp/reject timestamp gaps > 250 ms
    float flow_scale_x = 1.0f;       // bench calibration multiplier for flow X
    float flow_scale_y = 1.0f;       // bench calibration multiplier for flow Y
    uint8_t min_flow_quality = 50U;  // reject low-texture / dark-surface frames
};

// Pure-C++23, zero-heap multi-rate dead-reckoning estimator (FRD body -> NED earth).
//
// Frame & sign conventions (aligned with ArduPilot AP_InertialSensor / AP_OpticalFlow):
//   Body FRD:  +X Forward, +Y Right, +Z Down
//   Earth NED: +N North,   +E East,  +D Down
//   Accel at rest level: (0, 0, -g)  (specific force pointing upward along -Z)
//   Optical flow rates:
//     flow_rad_x = -v_by / h_agl + gx   (positive roll right adds +gx)
//     flow_rad_y = +v_bx / h_agl + gy   (positive pitch up  adds +gy)
class DeadReckoning {
public:
    explicit constexpr DeadReckoning(const DeadReckoningConfig& cfg = {}) noexcept : cfg_(cfg) {}

    void set_gyro_bias(float bx, float by, float bz) noexcept {
        gyro_bias_x_ = bx;
        gyro_bias_y_ = by;
        gyro_bias_z_ = bz;
    }

    void set_attitude(AttitudeRad att) noexcept {
        est_.attitude.roll = wrap_pi(att.roll);
        est_.attitude.pitch = clamp_pitch(att.pitch);
        est_.attitude.yaw = wrap_pi(att.yaw);
    }

    void set_position_ned(float north_m, float east_m, float down_m) noexcept {
        est_.north_m = north_m;
        est_.east_m = east_m;
        est_.down_m = down_m;
    }

    // High-rate IMU update (200 Hz .. 1 kHz):
    //   1. Propagates roll/pitch/yaw via exact ZYX Euler rate kinematics.
    //   2. Applies magnitude-gated accelerometer tilt correction.
    //   3. Accumulates body roll/pitch rates for window-averaged optical-flow de-rotation.
    void update_imu(const ImuSample& imu) noexcept {
        // A replay must not contribute to the next flow window or fallback rate.
        if ((has_imu_ts_ && imu.timestamp_us <= last_imu_ts_us_) || !is_finite_imu(imu)) {
            return;
        }

        const float p = imu.gx - gyro_bias_x_;
        const float q = imu.gy - gyro_bias_y_;
        const float r = imu.gz - gyro_bias_z_;

        last_gx_ = p;
        last_gy_ = q;
        gyro_sum_x_ += p;
        gyro_sum_y_ += q;
        ++gyro_samples_;

        if (!has_imu_ts_) {
            has_imu_ts_ = true;
            last_imu_ts_us_ = imu.timestamp_us;
            est_.timestamp_us = imu.timestamp_us;
            // Seed roll/pitch from gravity on first stationary sample
            const float norm = std::sqrt(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
            if (std::fabs(norm - cfg_.gravity_mps2) <= cfg_.accel_gate_mps2) {
                est_.attitude.roll = std::atan2(-imu.ay, -imu.az);
                est_.attitude.pitch = std::atan2(
                    imu.ax, std::sqrt(imu.ay * imu.ay + imu.az * imu.az));
            }
            return;
        }

        const float dt_s = static_cast<float>(imu.timestamp_us - last_imu_ts_us_) * 1.0e-6f;
        last_imu_ts_us_ = imu.timestamp_us;
        est_.timestamp_us = imu.timestamp_us;

        if (dt_s > cfg_.max_dt_s) {
            return;
        }

        const float sp = std::sin(est_.attitude.roll);
        const float cp = std::cos(est_.attitude.roll);
        const float ct = std::cos(est_.attitude.pitch);
        const float tt = std::tan(est_.attitude.pitch);

        // Guard against gimbal-lock division near +/-90 deg pitch
        const float safe_ct = (std::fabs(ct) > 0.1f) ? ct : (ct >= 0.0f ? 0.1f : -0.1f);
        const float safe_tt = (std::fabs(ct) > 0.1f) ? tt : 0.0f;

        const float roll_dot = p + (q * sp + r * cp) * safe_tt;
        const float pitch_dot = q * cp - r * sp;
        const float yaw_dot = (q * sp + r * cp) / safe_ct;

        float next_roll = wrap_pi(est_.attitude.roll + roll_dot * dt_s);
        float next_pitch = clamp_pitch(est_.attitude.pitch + pitch_dot * dt_s);
        const float next_yaw = wrap_pi(est_.attitude.yaw + yaw_dot * dt_s);

        // Magnitude-gated accelerometer tilt correction (ignore during aggressive maneuvers)
        const float norm = std::sqrt(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
        if (std::fabs(norm - cfg_.gravity_mps2) <= cfg_.accel_gate_mps2) {
            const float acc_roll = std::atan2(-imu.ay, -imu.az);
            const float acc_pitch = std::atan2(
                imu.ax, std::sqrt(imu.ay * imu.ay + imu.az * imu.az));
            const float roll_err = wrap_pi(acc_roll - next_roll);
            const float pitch_err = acc_pitch - next_pitch;
            next_roll = wrap_pi(next_roll + cfg_.accel_alpha * roll_err);
            next_pitch = clamp_pitch(next_pitch + cfg_.accel_alpha * pitch_err);
        }

        est_.attitude.roll = next_roll;
        est_.attitude.pitch = next_pitch;
        est_.attitude.yaw = next_yaw;
    }

    // Tilt-compensated magnetometer yaw update (calibrated FRD, magnetic north).
    void update_mag(const MagSample& mag) noexcept {
        if (has_mag_ && mag.timestamp_us <= last_mag_us_) return;
        if (!std::isfinite(mag.mx_ut) || !std::isfinite(mag.my_ut) || !std::isfinite(mag.mz_ut)) {
            return;
        }

        const float sp = std::sin(est_.attitude.roll);
        const float cp = std::cos(est_.attitude.roll);
        const float st = std::sin(est_.attitude.pitch);
        const float ct = std::cos(est_.attitude.pitch);

        // Rotate body magnetic field into horizontal (level-heading) plane
        const float m_hx = mag.mx_ut * ct + mag.my_ut * sp * st + mag.mz_ut * cp * st;
        const float m_hy = mag.my_ut * cp - mag.mz_ut * sp;

        if ((m_hx * m_hx + m_hy * m_hy) < 1.0e-6f) {
            return;
        }

        has_mag_ = true;
        last_mag_us_ = mag.timestamp_us;
        const float mag_yaw = std::atan2(-m_hy, m_hx);
        const float yaw_err = wrap_pi(mag_yaw - est_.attitude.yaw);
        est_.attitude.yaw = wrap_pi(est_.attitude.yaw + cfg_.mag_alpha * yaw_err);
    }

    // Barometer altitude update (25 Hz BMP388) — vertical reference when ToF is out of range.
    void update_baro(const BaroSample& baro) noexcept {
        if (has_baro_ && baro.timestamp_us <= last_baro_us_) return;
        if (!std::isfinite(baro.altitude_m)) {
            return;
        }
        has_baro_ = true;
        last_baro_us_ = baro.timestamp_us;
        baro_alt_m_ = baro.altitude_m;
        if (est_.valid == 0U) {
            est_.down_m = -baro_alt_m_;
        }
    }

    // Optical-flow + ToF update (100 Hz MTF-01P):
    //   1. Consumes window-averaged IMU gyro rates over the flow interval.
    //   2. Gates flow quality, ToF range envelope, and vehicle tilt.
    //   3. Projects ToF slant range onto vertical AGL height.
    //   4. Subtracts body rotation rates -> body-frame velocity -> NED velocity.
    //   5. Integrates NED North/East position via trapezoidal integration.
    [[nodiscard]] NavEstimate update_flow(const RawFlowSample& flow) noexcept {
        // Check ordering per stream. Only a new flow frame closes a window.
        if (has_flow_ts_ && flow.timestamp_us <= last_flow_ts_us_) {
            return est_;
        }

        // Consume window-averaged body gyro rates for this flow frame
        const float avg_gx = (gyro_samples_ > 0U)
                                 ? (gyro_sum_x_ / static_cast<float>(gyro_samples_))
                                 : last_gx_;
        const float avg_gy = (gyro_samples_ > 0U)
                                 ? (gyro_sum_y_ / static_cast<float>(gyro_samples_))
                                 : last_gy_;
        gyro_sum_x_ = 0.0f;
        gyro_sum_y_ = 0.0f;
        gyro_samples_ = 0U;

        est_.timestamp_us = flow.timestamp_us;
        est_.flow_quality = flow.quality;

        float dt_s = 0.0f;
        if (has_flow_ts_) {
            dt_s = static_cast<float>(flow.timestamp_us - last_flow_ts_us_) * 1.0e-6f;
        }
        has_flow_ts_ = true;
        last_flow_ts_us_ = flow.timestamp_us;

        const bool finite_ok = std::isfinite(flow.flow_rad_x) &&
                               std::isfinite(flow.flow_rad_y) &&
                               std::isfinite(flow.range_m);
        const bool quality_ok = (flow.quality >= cfg_.min_flow_quality);
        const bool tof_ok = (flow.tof_valid != 0U) &&
                            (flow.range_m >= cfg_.min_range_m) &&
                            (flow.range_m <= cfg_.max_range_m);
        const bool tilt_ok = (std::fabs(est_.attitude.roll) <= cfg_.max_tilt_rad) &&
                             (std::fabs(est_.attitude.pitch) <= cfg_.max_tilt_rad);

        if (!finite_ok || !quality_ok || !tof_ok || !tilt_ok) {
            est_.valid = 0U;
            prev_vel_valid_ = false;
            // Do not replace the last range fix with an old or future pressure fix.
            if (has_baro_ && flow.timestamp_us >= last_baro_us_ &&
                flow.timestamp_us - last_baro_us_ <= kPressureMaxAgeUs) {
                est_.down_m = -baro_alt_m_;
            }
            return est_;
        }

        // Step 1: Slant-range projection from body +Z laser to vertical height AGL
        const float h_agl = flow.range_m *
                            std::cos(est_.attitude.roll) *
                            std::cos(est_.attitude.pitch);

        // Step 2: Gyro-rate compensation in body FRD frame
        //   flow_rad_x = -v_by / h_agl + gx   =>  v_by = -(flow_rad_x - gx) * h_agl
        //   flow_rad_y = +v_bx / h_agl + gy   =>  v_bx = +(flow_rad_y - gy) * h_agl
        const float comp_x = (flow.flow_rad_x * cfg_.flow_scale_x) - avg_gx;
        const float comp_y = (flow.flow_rad_y * cfg_.flow_scale_y) - avg_gy;

        const float v_bx = comp_y * h_agl;
        const float v_by = -comp_x * h_agl;

        // Step 3: Rotate horizontal body velocity (FRD) into earth NED using yaw psi
        const float cy = std::cos(est_.attitude.yaw);
        const float sy = std::sin(est_.attitude.yaw);
        const float vn = v_bx * cy - v_by * sy;
        const float ve = v_bx * sy + v_by * cy;

        // Step 4: Trapezoidal NED position integration when dt is in-bounds
        if (dt_s > 0.0f && dt_s <= cfg_.max_dt_s) {
            if (prev_vel_valid_) {
                est_.north_m += 0.5f * (prev_vn_ + vn) * dt_s;
                est_.east_m += 0.5f * (prev_ve_ + ve) * dt_s;
            } else {
                est_.north_m += vn * dt_s;
                est_.east_m += ve * dt_s;
            }
        }

        est_.agl_m = h_agl;
        est_.down_m = -h_agl;
        est_.vn_mps = vn;
        est_.ve_mps = ve;
        est_.valid = 1U;

        prev_vn_ = vn;
        prev_ve_ = ve;
        prev_vel_valid_ = true;

        return est_;
    }

    [[nodiscard]] const NavEstimate& estimate() const noexcept { return est_; }

    void reset() noexcept {
        est_ = NavEstimate{};
        has_imu_ts_ = false;
        last_imu_ts_us_ = 0U;
        has_flow_ts_ = false;
        last_flow_ts_us_ = 0U;
        last_gx_ = 0.0f;
        last_gy_ = 0.0f;
        gyro_sum_x_ = 0.0f;
        gyro_sum_y_ = 0.0f;
        gyro_samples_ = 0U;
        prev_vn_ = 0.0f;
        prev_ve_ = 0.0f;
        prev_vel_valid_ = false;
        has_mag_ = false;
        last_mag_us_ = last_baro_us_ = 0;
        has_baro_ = false;
        baro_alt_m_ = 0.0f;
    }

    [[nodiscard]] static float wrap_pi(float angle_rad) noexcept {
        constexpr float kTwoPi = 2.0f * std::numbers::pi_v<float>;
        return std::remainder(angle_rad, kTwoPi);
    }

    [[nodiscard]] static bool is_finite_imu(const ImuSample& s) noexcept {
        return std::isfinite(s.ax) && std::isfinite(s.ay) && std::isfinite(s.az) &&
               std::isfinite(s.gx) && std::isfinite(s.gy) && std::isfinite(s.gz);
    }

private:
    [[nodiscard]] static float clamp_pitch(float pitch_rad) noexcept {
        constexpr float kMaxPitch = 1.48352986f;  // +/-85 deg safety clamp
        if (pitch_rad > kMaxPitch) {
            return kMaxPitch;
        }
        if (pitch_rad < -kMaxPitch) {
            return -kMaxPitch;
        }
        return pitch_rad;
    }

    DeadReckoningConfig cfg_{};
    NavEstimate est_{};

    float gyro_bias_x_{0.0f};
    float gyro_bias_y_{0.0f};
    float gyro_bias_z_{0.0f};

    bool has_imu_ts_{false};
    uint64_t last_imu_ts_us_{0U};
    bool has_flow_ts_{false};
    uint64_t last_flow_ts_us_{0U};

    float last_gx_{0.0f};
    float last_gy_{0.0f};
    float gyro_sum_x_{0.0f};
    float gyro_sum_y_{0.0f};
    uint32_t gyro_samples_{0U};

    float prev_vn_{0.0f};
    float prev_ve_{0.0f};
    bool prev_vel_valid_{false};

    bool has_mag_{};
    uint64_t last_mag_us_{}, last_baro_us_{};
    bool has_baro_{false};
    float baro_alt_m_{0.0f};
};

}  // namespace navpod
