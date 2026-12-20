#include "core/dead_reckoning.hpp"
#include "core/bench_sensors.hpp"
#include "core/spoof_detector.hpp"
#include "core/types.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <numbers>

using navpod::AttitudeRad;
using navpod::BaroSample;
using navpod::DeadReckoning;
using navpod::DeadReckoningConfig;
using navpod::EwState;
using navpod::EwTelemetry;
using navpod::GpsSample;
using navpod::ImuSample;
using navpod::MagSample;
using navpod::NavEstimate;
using navpod::RawFlowSample;
using navpod::SpoofDetector;
using navpod::to_flow_sample;

namespace {

constexpr float kG = 9.80665f;
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kDeg2Rad = kPi / 180.0f;

// Deterministic xorshift32 PRNG + Box-Muller Gaussian for repeatable bench sims (zero heap)
struct FastRng {
    uint32_t state = 0x12345678U;

    float uniform01() noexcept {
        uint32_t x = state;
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        state = x;
        return static_cast<float>(x & 0x00FFFFFFU) / 16777216.0f;
    }

    float gaussian(float sigma) noexcept {
        float u1 = uniform01();
        if (u1 < 1.0e-6f) {
            u1 = 1.0e-6f;
        }
        const float u2 = uniform01();
        const float z0 = std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * kPi * u2);
        return z0 * sigma;
    }
};

// Forward-kinematic sensor generator (matching ArduPilot AP_OpticalFlow_SITL FRD convention)
ImuSample synth_imu(uint64_t ts_us, float roll, float pitch, float gx, float gy, float gz) noexcept {
    const float ax = kG * std::sin(pitch);
    const float ay = -kG * std::sin(roll) * std::cos(pitch);
    const float az = -kG * std::cos(roll) * std::cos(pitch);
    return ImuSample{ts_us, ax, ay, az, gx, gy, gz};
}

MagSample synth_mag(uint64_t ts_us, float roll, float pitch, float yaw) noexcept {
    // Los Angeles geomagnetic vector in NED (~24 uT North, ~41 uT Down)
    constexpr float kMn = 24.0f;
    constexpr float kMd = 41.0f;

    const float sp = std::sin(roll);
    const float cp = std::cos(roll);
    const float st = std::sin(pitch);
    const float ct = std::cos(pitch);
    const float sy = std::sin(yaw);
    const float cy = std::cos(yaw);

    // R_bn = R_x(roll)^T * R_y(pitch)^T * R_z(yaw)^T applied to [kMn, 0, kMd]
    const float hx = kMn * cy;
    const float hy = -kMn * sy;
    const float hz = kMd;

    const float px = hx * ct - hz * st;
    const float py = hy;
    const float pz = hx * st + hz * ct;

    const float mx = px;
    const float my = py * cp + pz * sp;
    const float mz = -py * sp + pz * cp;
    return MagSample{ts_us, mx, my, mz};
}

RawFlowSample synth_flow(uint64_t ts_us,
                         float vn_true,
                         float ve_true,
                         float h_agl_true,
                         float roll,
                         float pitch,
                         float yaw,
                         float gx_true,
                         float gy_true,
                         uint8_t quality = 220U,
                         uint8_t tof_valid = 1U) noexcept {
    // Earth NED velocity -> Body horizontal FRD velocity
    const float cy = std::cos(yaw);
    const float sy = std::sin(yaw);
    const float v_bx = vn_true * cy + ve_true * sy;
    const float v_by = -vn_true * sy + ve_true * cy;

    // Slant range along body +Z laser
    const float range_m = h_agl_true / (std::cos(roll) * std::cos(pitch));

    // Raw optical flow angular rates (rad/s) = translational flow + body rotation coupling
    const float flow_rad_x = (-v_by / h_agl_true) + gx_true;
    const float flow_rad_y = (v_bx / h_agl_true) + gy_true;

    return RawFlowSample{ts_us, flow_rad_x, flow_rad_y, range_m, quality, tof_valid};
}

// Test 1: Hovering in turbulent wind (pitch/roll rocking at 1.5 rad/s, true ground speed = 0).
// Proves gyro-rate compensation kills false 4.5 m/s velocity spikes that would falsely trip SpoofDetector.
void test_hover_gyro_rejection_and_spoof_immunity() {
    DeadReckoning dr;
    SpoofDetector spoof;

    constexpr float kH = 3.0f;
    float max_naive_v = 0.0f;
    float max_comp_v = 0.0f;

    uint64_t t_us = 0U;
    for (uint32_t step = 0U; step < 200U; ++step) {
        // 100 Hz flow, 500 Hz IMU (5 IMU samples per flow frame)
        const float phase = static_cast<float>(step) * 0.1f;
        const float roll = 0.15f * std::sin(phase);
        const float pitch = 0.15f * std::cos(phase);
        const float gx = 1.5f * std::cos(phase);
        const float gy = -1.5f * std::sin(phase);

        for (uint32_t k = 0U; k < 5U; ++k) {
            t_us += 2'000U;
            dr.update_imu(synth_imu(t_us, roll, pitch, gx, gy, 0.0f));
        }

        // Set exact attitude for pure gyro-subtraction isolation check
        dr.set_attitude(AttitudeRad{roll, pitch, 0.0f});
        const RawFlowSample raw = synth_flow(t_us, 0.0f, 0.0f, kH, roll, pitch, 0.0f, gx, gy);

        // Naive uncompensated speed = |flow_rad| * range_m
        const float naive_v = std::hypot(raw.flow_rad_x, raw.flow_rad_y) * raw.range_m;
        if (naive_v > max_naive_v) {
            max_naive_v = naive_v;
        }

        const NavEstimate est = dr.update_flow(raw);
        assert(est.valid == 1U);
        const float comp_v = std::hypot(est.vn_mps, est.ve_mps);
        if (comp_v > max_comp_v) {
            max_comp_v = comp_v;
        }

        // Honest hovering GPS must stay Nominal (zero false positives)
        const GpsSample gps{t_us, 0.0f, 0.0f, 0.8f, 3U};
        const EwTelemetry ew = spoof.update(gps, to_flow_sample(est), t_us);
        assert(ew.state == EwState::Nominal);
    }

    assert(max_naive_v > 4.4f);   // Naive flow sees >4.4 m/s phantom motion while hovering!
    assert(max_comp_v < 0.01f);   // Compensated NavPod stays <0.01 m/s
    std::printf("  [PASS] hover gyro rejection: naive=%.2f m/s -> compensated=%.4f m/s (0 false alarms)\n",
                static_cast<double>(max_naive_v),
                static_cast<double>(max_comp_v));
}

// Test 2: Forward cruise pitched nose-down 25 deg at 4.0 m AGL.
// Proves slant-range projection eliminates +10.3% velocity overestimation.
void test_slant_range_projection() {
    DeadReckoning dr;
    constexpr float kTrueHeight = 4.0f;
    constexpr float kTrueVn = 6.0f;
    constexpr float kPitch = -25.0f * kDeg2Rad;  // nose down 25 deg

    dr.set_attitude(AttitudeRad{0.0f, kPitch, 0.0f});
    dr.update_imu(synth_imu(10'000U, 0.0f, kPitch, 0.0f, 0.0f, 0.0f));

    const RawFlowSample raw = synth_flow(
        20'000U, kTrueVn, 0.0f, kTrueHeight, 0.0f, kPitch, 0.0f, 0.0f, 0.0f);

    const float naive_vn = raw.flow_rad_y * raw.range_m;
    const NavEstimate est = dr.update_flow(raw);

    const float naive_err_pct = 100.0f * std::fabs(naive_vn - kTrueVn) / kTrueVn;
    const float corr_err_pct = 100.0f * std::fabs(est.vn_mps - kTrueVn) / kTrueVn;

    assert(est.valid == 1U);
    assert(std::fabs(est.agl_m - kTrueHeight) < 1.0e-4f);
    assert(naive_err_pct > 10.0f);
    assert(corr_err_pct < 0.01f);

    std::printf("  [PASS] slant-range @ 25 deg tilt: range=%.3f m -> agl=%.3f m, vel err %.2f%% -> %.4f%%\n",
                static_cast<double>(raw.range_m),
                static_cast<double>(est.agl_m),
                static_cast<double>(naive_err_pct),
                static_cast<double>(corr_err_pct));
}

// Test 3: 400 m closed square (100 m per leg: N -> E -> S -> W) crossing the +/-pi yaw seam,
// driven by tilt-compensated magnetometer + IMU + optical flow.
void test_400m_square_and_yaw_seam() {
    DeadReckoning dr;
    constexpr float kSpeed = 5.0f;
    constexpr float kHeight = 5.0f;
    constexpr float kLegDist = 100.0f;
    constexpr uint32_t kTicksPerLeg = static_cast<uint32_t>((kLegDist / kSpeed) * 100.0f);  // 2000 ticks @ 100 Hz

    // Headings for 4 legs: 0 (N), +90 deg (E), +179 -> -179 deg (crossing +/-pi seam South), -90 deg (W)
    const float headings[4] = {0.0f, 0.5f * kPi, kPi, -0.5f * kPi};
    const float leg_vn[4] = {kSpeed, 0.0f, -kSpeed, 0.0f};
    const float leg_ve[4] = {0.0f, kSpeed, 0.0f, -kSpeed};

    uint64_t t_us = 0U;
    for (int leg = 0; leg < 4; ++leg) {
        const float yaw = headings[leg];
        // Test tilt-compensated magnetometer convergence across the +/-pi seam
        // Start tilted (roll=+12 deg, pitch=-15 deg) with a 0.15 rad yaw offset
        constexpr float kTestRoll = 12.0f * kDeg2Rad;
        constexpr float kTestPitch = -15.0f * kDeg2Rad;
        dr.set_attitude(AttitudeRad{kTestRoll, kTestPitch, DeadReckoning::wrap_pi(yaw + 0.15f)});
        for (int m = 0; m < 150; ++m) {
            // Distinct 40 Hz conversions, not 150 copies of one observation.
            const auto mag_tick = static_cast<uint64_t>(leg * 150 + m);
            dr.update_mag(synth_mag(mag_tick * 25000U, kTestRoll, kTestPitch, yaw));
        }
        assert(std::fabs(DeadReckoning::wrap_pi(dr.estimate().attitude.yaw - yaw)) < 0.01f);

        dr.set_attitude(AttitudeRad{0.0f, 0.0f, yaw});
        for (uint32_t tick = 0U; tick < kTicksPerLeg; ++tick) {
            t_us += 10'000U;
            dr.update_imu(synth_imu(t_us, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
            dr.set_attitude(AttitudeRad{0.0f, 0.0f, yaw});
            const RawFlowSample raw = synth_flow(
                t_us, leg_vn[leg], leg_ve[leg], kHeight, 0.0f, 0.0f, yaw, 0.0f, 0.0f);
            const NavEstimate est = dr.update_flow(raw);
            assert(est.valid == 1U);
        }
    }

    const NavEstimate end = dr.estimate();
    const float closure_err_m = std::hypot(end.north_m, end.east_m);
    assert(closure_err_m < 0.15f);  // < 0.04% over 400 m noiseless

    std::printf("  [PASS] 400 m square + +/-pi yaw seam: closure error = %.4f m (N=%.3f, E=%.3f)\n",
                static_cast<double>(closure_err_m),
                static_cast<double>(end.north_m),
                static_cast<double>(end.east_m));
}

// Test 4: Gating checks — dark surface, ToF > 12 m, invalid ToF flag, steep bank > 35 deg,
// and barometer vertical fallback.
void test_sensor_envelope_gating() {
    DeadReckoning dr;
    dr.update_baro(BaroSample{10'000U, 101325.0f, 18.5f, 22.0f});

    // Valid nominal sample seeds position
    dr.update_imu(synth_imu(10'000U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
    NavEstimate est = dr.update_flow(RawFlowSample{20'000U, 0.0f, 1.0f, 3.0f, 200U, 1U});
    assert(est.valid == 1U);
    const float saved_n = est.north_m;

    // 1. Low texture / dark surface -> rejected, to_flow_sample sets quality=0
    est = dr.update_flow(RawFlowSample{30'000U, 0.0f, 5.0f, 3.0f, 15U, 1U});
    assert(est.valid == 0U);
    assert(to_flow_sample(est).quality == 0U);
    assert(est.north_m == saved_n);
    assert(std::fabs(est.down_m - (-18.5f)) < 1.0e-4f);  // fell back to baro altitude!

    // 2. ToF out of 12 m MTF-01P range -> rejected
    est = dr.update_flow(RawFlowSample{40'000U, 0.0f, 1.0f, 14.0f, 220U, 1U});
    assert(est.valid == 0U);
    assert(est.north_m == saved_n);

    // 3. ToF invalid flag -> rejected
    est = dr.update_flow(RawFlowSample{50'000U, 0.0f, 1.0f, 3.0f, 220U, 0U});
    assert(est.valid == 0U);

    // 4. Steep 45 deg roll -> rejected
    dr.set_attitude(AttitudeRad{45.0f * kDeg2Rad, 0.0f, 0.0f});
    est = dr.update_flow(RawFlowSample{60'000U, 0.0f, 1.0f, 3.0f, 220U, 1U});
    assert(est.valid == 0U);

    std::printf("  [PASS] sensor envelope gating (quality, 12m ToF, tof_valid, 35 deg tilt, baro fallback)\n");
}

// Test 5: End-to-End Noisy Contested-EW Mission (60 s @ 100 Hz flow / 500 Hz IMU).
//   t = 0..20 s: Honest flight (cruise + banking turns) -> 0 false alarms.
//   t = 20..50 s: Active GPS Spoof (+4.0 m/s East pull) -> measures exact detection latency,
//                 seeds DeadReckoning from last clean GPS fix, and tracks GPS-denied drift %.
//   t = 50..60 s: Spoof ends -> verifies deterministic hysteresis recovery back to Nominal.
void test_end_to_end_contested_ew_mission() {
    DeadReckoning dr;
    SpoofDetector spoof;
    FastRng rng;

    constexpr float kHeight = 4.0f;
    constexpr uint32_t kTotalTicks = 6000U;  // 60 s at 100 Hz
    constexpr uint32_t kSpoofStart = 2000U;  // t = 20.00 s
    constexpr uint32_t kSpoofEnd = 5000U;    // t = 50.00 s

    // Realistic MEMS + MTF-01P sensor noise AND post-calibration residual biases
    // (pure zero-mean white noise unrealistically cancels out over 30 s)
    constexpr float kGyroNoise = 0.004f;      // rad/s 1-sigma (ISM330DHCX)
    constexpr float kGyroDrift = 0.003f;      // rad/s (~0.17 deg/s) uncompensated thermal bias
    constexpr float kAccelNoise = 0.05f;      // m/s^2 1-sigma
    constexpr float kFlowNoise = 0.015f;      // rad/s 1-sigma (~0.06 m/s at 4 m AGL)
    constexpr float kFlowScaleErr = 1.015f;   // +1.5% optical-flow lens scale error
    constexpr float kMagYawBias = 1.5f * kDeg2Rad;  // 1.5 deg compass misalignment
    constexpr float kRangeNoise = 0.02f;      // m 1-sigma
    constexpr float kGpsNoise = 0.08f;        // m/s 1-sigma

    float true_n = 0.0f;
    float true_e = 0.0f;
    float true_yaw = 0.0f;

    uint32_t false_alarms = 0U;
    uint64_t spoof_start_us = 0U;
    uint64_t detect_us = 0U;
    uint64_t recover_us = 0U;
    bool latched_denied = false;
    float denied_dist_m = 0.0f;
    float denied_end_err_m = 0.0f;

    uint64_t t_us = 0U;
    for (uint32_t tick = 0U; tick < kTotalTicks; ++tick) {
        const float t_s = static_cast<float>(tick) * 0.01f;

        // Smooth figure-S trajectory: 5 m/s forward speed with gentle yaw turns & roll/pitch
        const float yaw_rate = 0.12f * std::sin(0.25f * t_s);
        const float roll = 0.12f * std::sin(0.5f * t_s);
        const float pitch = -0.08f + 0.05f * std::cos(0.4f * t_s);
        const float gx = 0.06f * std::cos(0.5f * t_s);
        const float gy = -0.02f * std::sin(0.4f * t_s);

        // 500 Hz IMU loop (5 samples per 100 Hz flow tick)
        for (uint32_t k = 0U; k < 5U; ++k) {
            t_us += 2'000U;
            true_yaw = DeadReckoning::wrap_pi(true_yaw + yaw_rate * 0.002f);
            ImuSample imu = synth_imu(t_us, roll, pitch, gx, gy, yaw_rate);
            imu.ax += rng.gaussian(kAccelNoise);
            imu.ay += rng.gaussian(kAccelNoise);
            imu.az += rng.gaussian(kAccelNoise);
            imu.gx += kGyroDrift + rng.gaussian(kGyroNoise);
            imu.gy += -kGyroDrift + rng.gaussian(kGyroNoise);
            imu.gz += rng.gaussian(kGyroNoise);
            dr.update_imu(imu);
        }

        // 50 Hz magnetometer update
        if ((tick % 2U) == 0U) {
            MagSample mag = synth_mag(t_us, roll, pitch, DeadReckoning::wrap_pi(true_yaw + kMagYawBias));
            mag.mx_ut += rng.gaussian(0.3f);
            mag.my_ut += rng.gaussian(0.3f);
            mag.mz_ut += rng.gaussian(0.3f);
            dr.update_mag(mag);
        }

        const float true_vn = 5.0f * std::cos(true_yaw);
        const float true_ve = 5.0f * std::sin(true_yaw);
        true_n += true_vn * 0.01f;
        true_e += true_ve * 0.01f;

        RawFlowSample flow = synth_flow(
            t_us, true_vn, true_ve, kHeight, roll, pitch, true_yaw, gx, gy);
        flow.flow_rad_x = flow.flow_rad_x * kFlowScaleErr + rng.gaussian(kFlowNoise);
        flow.flow_rad_y = flow.flow_rad_y * kFlowScaleErr + rng.gaussian(kFlowNoise);
        flow.range_m += rng.gaussian(kRangeNoise);

        const NavEstimate est = dr.update_flow(flow);
        assert(est.valid == 1U);

        // GPS measurement: honest outside [kSpoofStart, kSpoofEnd), spoofed +4.0 m/s East inside
        const bool spoofing = (tick >= kSpoofStart && tick < kSpoofEnd);
        if (tick == kSpoofStart) {
            spoof_start_us = t_us;
        }
        const float spoof_ve = spoofing ? 4.0f : 0.0f;
        const GpsSample gps{
            t_us,
            true_vn + rng.gaussian(kGpsNoise),
            true_ve + spoof_ve + rng.gaussian(kGpsNoise),
            0.9f,
            3U,
        };

        const EwTelemetry ew = spoof.update(gps, to_flow_sample(est), t_us);

        if (tick < kSpoofStart && ew.state == EwState::GpsDenied) {
            ++false_alarms;
        }

        if (spoofing && !latched_denied && ew.state == EwState::GpsDenied) {
            latched_denied = true;
            detect_us = t_us;
            // Hand-off: seed DR at last trusted position when entering GPS-denied flight
            dr.set_position_ned(true_n, true_e, -kHeight);
        }

        if (latched_denied && spoofing) {
            denied_dist_m += std::hypot(true_vn, true_ve) * 0.01f;
        }

        if (tick == kSpoofEnd - 1U) {
            const NavEstimate denied_end = dr.estimate();
            denied_end_err_m = std::hypot(denied_end.north_m - true_n, denied_end.east_m - true_e);
        }

        if (tick >= kSpoofEnd && latched_denied && recover_us == 0U && ew.state == EwState::Nominal) {
            recover_us = t_us;
        }
    }

    assert(false_alarms == 0U);
    assert(latched_denied);
    assert(recover_us > 0U);

    const float detect_ms = static_cast<float>(detect_us - spoof_start_us) * 1.0e-3f;
    const float recover_ms = static_cast<float>(recover_us - (static_cast<uint64_t>(kSpoofEnd) * 10'000U)) * 1.0e-3f;
    const float drift_pct = 100.0f * denied_end_err_m / denied_dist_m;

    std::printf(
        "  [PASS] 60s noisy+biased EW mission: false_alarms=%u, detect=%.1f ms, recover=%.1f ms, "
        "GPS-denied drift=%.2f m / %.1f m (%.2f%%)\n",
        false_alarms,
        static_cast<double>(detect_ms),
        static_cast<double>(recover_ms),
        static_cast<double>(denied_end_err_m),
        static_cast<double>(denied_dist_m),
        static_cast<double>(drift_pct));

    assert(detect_ms <= 60.0f);     // <= 50 ms detection latency (+1 tick quantization)
    assert(drift_pct < 3.5f);       // bounded by RSS(1.5% flow scale, sin(1.5 deg)=2.62% yaw bias, gyro drift)
}

void test_bench_sensors() {
    DeadReckoning dr;
    navpod::RelativeHeight height;
    BaroSample p{};
    assert(!height.update(0, NAN, 20, p));
    assert(!height.update(1, 90000, 20, p));
    // Long startup gap restarts the reference. Replays can't finish warmup.
    for (unsigned i = 0; i < 24; ++i) {
        const auto us = 300000U + 40000U * i;
        assert(!height.update(us, 100000, 20, p));
        assert(!height.update(us, 90000, 20, p));
    }
    assert(height.update(1260000, 100000, 20, p) && p.altitude_m == 0);
    assert(height.update(1300000, 99950, 20, p));
    assert(std::abs(p.altitude_m - 0.8434f) < 0.001f);
    dr.update_baro(p);
    assert(dr.estimate().down_m == -p.altitude_m);
    assert(height.fresh(1500000) && !height.fresh(1500001));
    assert(height.update(1600000, 100010, 20, p) && p.altitude_m < 0);

    // Synthetic fixture only: chip Y -> forward, -X -> right; mild X scale error.
    constexpr navpod::MagCalibration cal{{1, 2, 3}, {{0,1,0},{-2,0,0},{0,0,1}}, 20, 70};
    MagSample field{};
    assert(!cal.apply(0, NAN, 2, 3, field));
    assert(!cal.apply(0, 1, 2, 3, field));
    assert(!cal.apply(0, 100, 2, 3, field));
    assert(cal.apply(1600001, 16, 2, 43, field));
    assert(field.mx_ut == 0 && field.my_ut == -30 && field.mz_ut == 40);
    dr.update_mag(field);
    assert(dr.estimate().attitude.yaw > 0);
}

void test_aux_replay() {
    DeadReckoning dr;
    dr.update_mag({100, 0, -40, 0});
    const float yaw = dr.estimate().attitude.yaw;
    assert(yaw > 0);
    dr.update_baro({100, 100000, 3, 20});
    for (auto t : {100U, 99U}) {
        dr.update_mag({t, 0, 40, 0});
        dr.update_baro({t, 100000, 20, 20});
        assert(dr.estimate().attitude.yaw == yaw);
        assert(dr.estimate().down_m == -3);
    }
    dr.update_mag({101, 0, -40, 0});
    dr.update_baro({101, 100000, 4, 20});
    assert(dr.estimate().attitude.yaw > yaw && dr.estimate().down_m == -4);
    dr.reset();
    dr.update_mag({0, 0, -40, 0});
    dr.update_baro({0, 100000, 5, 20});
    assert(dr.estimate().attitude.yaw == yaw && dr.estimate().down_m == -5);
    const auto range = dr.update_flow({10000, 0, 0, 2, 200, 1});
    assert(range.down_m == -2);
    const auto stale = dr.update_flow({200001, 0, 0, 2, 0, 0});
    assert(!stale.valid && stale.down_m == -2);
}

void test_stale_samples_preserve_gyro_window() {
    DeadReckoning dr;
    dr.update_imu({1000U, 0.0f, 0.0f, -kG, 0.0f, 0.0f, 0.0f});
    for (const uint64_t t : {1000U, 999U}) {
        dr.update_imu({t, 0.0f, 0.0f, -kG, 1.0f, 1.0f, 0.0f});
    }
    const auto first = dr.update_flow({1000U, 0.0f, 0.0f, 2.0f, 200U, 1U});
    assert(first.valid && first.vn_mps == 0.0f && first.ve_mps == 0.0f);
    dr.update_imu({2000U, 0.0f, 0.0f, -kG, 0.0f, 0.0f, 0.0f});
    for (const uint64_t t : {1000U, 999U}) {
        const auto stale = dr.update_flow({t, 1.0f, 1.0f, 1.0f, 0U, 0U});
        assert(stale.timestamp_us == 2000U && stale.valid);
    }
    dr.update_imu({3000U, 0.0f, 0.0f, -kG, 0.2f, 0.0f, 0.0f});
    const auto next = dr.update_flow({3000U, 0.1f, 0.0f, 2.0f, 200U, 1U});
    assert(next.valid && std::fabs(next.ve_mps) < 1.0e-6f);
}

}  // namespace

int main() {
    std::printf("Running test_dead_reckoning:\n");
    test_bench_sensors();
    test_aux_replay();
    test_stale_samples_preserve_gyro_window();
    test_hover_gyro_rejection_and_spoof_immunity();
    test_slant_range_projection();
    test_400m_square_and_yaw_seam();
    test_sensor_envelope_gating();
    test_end_to_end_contested_ew_mission();
    std::printf("test_dead_reckoning: all 6 tests passed\n");
    return 0;
}
