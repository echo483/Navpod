#pragma once

#include <cstdint>
#include <type_traits>

namespace navpod {

struct ImuSample {
    uint64_t timestamp_us;
    float ax, ay, az;  // m/s^2 (body frame)
    float gx, gy, gz;  // rad/s (body frame)
};

struct BaroSample {
    uint64_t timestamp_us;
    float pressure_pa;
    float altitude_m;
    float temp_c;
};

struct MagSample {
    uint64_t timestamp_us;
    float mx_ut, my_ut, mz_ut;  // microtesla
};

struct FlowSample {
    uint64_t timestamp_us;
    float vx_mps, vy_mps;  // ground velocity (m/s)
    float range_m;         // ToF lidar height (m)
    uint8_t quality;       // 0..255
};

struct GpsSample {
    uint64_t timestamp_us;
    float vx_mps, vy_mps;  // NED ground velocity (m/s)
    float hdop;
    uint8_t fix_type;      // MAVLink GPS_FIX_TYPE (3 = 3D fix)
};

enum class EwState : uint8_t {
    Nominal   = 0,
    Suspect   = 1,
    GpsDenied = 2,
};

struct EwTelemetry {
    uint64_t timestamp_us;
    float nis_d2;          // chi-squared innovation statistic
    uint32_t loop_wcet_us; // worst-case execution time
    EwState state;
};

struct RawFlowSample {
    uint64_t timestamp_us;
    float flow_rad_x;      // raw optical flow angular rate about body +X (rad/s)
    float flow_rad_y;      // raw optical flow angular rate about body +Y (rad/s)
    float range_m;         // ToF lidar slant range along body +Z (m)
    uint8_t quality;       // 0..255 optical flow quality metric
    uint8_t tof_valid;     // 1 if ToF range reading is valid, 0 otherwise
};

struct AttitudeRad {
    float roll;   // phi:   +right wing down (rad)
    float pitch;  // theta: +nose up (rad)
    float yaw;    // psi:   +clockwise from North (rad), wrapped to [-pi, pi]
};

struct NavEstimate {
    uint64_t timestamp_us;
    float north_m;         // integrated NED North position (m)
    float east_m;          // integrated NED East position (m)
    float down_m;          // NED Down position (-altitude, m)
    float vn_mps;          // NED North velocity (m/s)
    float ve_mps;          // NED East velocity (m/s)
    float agl_m;           // slant-range-corrected height above ground (m)
    AttitudeRad attitude;  // current FRD->NED roll, pitch, yaw (rad)
    uint8_t flow_quality;  // raw quality of latest flow sample
    uint8_t valid;         // 1 if latest flow velocity update passed all gates
};

[[nodiscard]] constexpr FlowSample to_flow_sample(const NavEstimate& est) noexcept {
    return FlowSample{
        est.timestamp_us,
        est.vn_mps,
        est.ve_mps,
        est.agl_m,
        est.valid != 0U ? est.flow_quality : uint8_t{0U},
    };
}

static_assert(std::is_trivially_copyable_v<ImuSample>);
static_assert(std::is_trivially_copyable_v<BaroSample>);
static_assert(std::is_trivially_copyable_v<MagSample>);
static_assert(std::is_trivially_copyable_v<FlowSample>);
static_assert(std::is_trivially_copyable_v<GpsSample>);
static_assert(std::is_trivially_copyable_v<EwTelemetry>);
static_assert(std::is_trivially_copyable_v<RawFlowSample>);
static_assert(std::is_trivially_copyable_v<AttitudeRad>);
static_assert(std::is_trivially_copyable_v<NavEstimate>);
static_assert(sizeof(ImuSample) == 32);

}  // namespace navpod
