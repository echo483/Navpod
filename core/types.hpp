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

static_assert(std::is_trivially_copyable_v<ImuSample>);
static_assert(std::is_trivially_copyable_v<BaroSample>);
static_assert(std::is_trivially_copyable_v<MagSample>);
static_assert(std::is_trivially_copyable_v<FlowSample>);
static_assert(std::is_trivially_copyable_v<GpsSample>);
static_assert(std::is_trivially_copyable_v<EwTelemetry>);
static_assert(sizeof(ImuSample) == 32);

}  // namespace navpod
