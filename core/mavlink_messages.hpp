#pragma once

#include "core/mavlink_framer.hpp"
#include "core/types.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <numbers>
#include <type_traits>

namespace navpod::mav {

// ============================================================================
// MAV_CMD / Identity Constants for ArduPilot EKF3 Source Switching
// ============================================================================
inline constexpr uint16_t kCmdSetMessageInterval = 511U;
inline constexpr uint16_t kCmdSetEkfSourceSet = 42007U;  // param1: 1=SRC1, 2=SRC2, 3=SRC3
inline constexpr uint8_t kMavResultAccepted = 0U;

inline constexpr uint8_t kMavTypeOnboardController = 18U;
inline constexpr uint8_t kMavAutopilotInvalid = 8U;
inline constexpr uint8_t kMavStateActive = 4U;
inline constexpr uint8_t kMavlinkVersion = 3U;

// ============================================================================
// Typed MAVLink v2 Payload Structs (all trivially copyable for ring transit)
// ============================================================================
// Independent updates: never imply that the three sensors sampled together.
// Callers must inspect fields_updated. Unavailable data is NaN, not a fake zero.
struct HighresUpdate {
    uint64_t timestamp_us;
    uint16_t fields_updated;
    float ax{NAN}, ay{NAN}, az{NAN}, gx{NAN}, gy{NAN}, gz{NAN};
    float x_gauss{NAN}, y_gauss{NAN}, z_gauss{NAN};
    float pressure_hpa{NAN}, temp_c{NAN};

    static HighresUpdate imu(const ImuSample& s) noexcept {
        return {s.timestamp_us, 0x003f, s.ax, s.ay, s.az, s.gx, s.gy, s.gz};
    }
    static HighresUpdate mag(uint64_t us, float x_ut, float y_ut, float z_ut) noexcept {
        HighresUpdate u{us, 0x01c0};
        u.x_gauss = x_ut * 0.01f;
        u.y_gauss = y_ut * 0.01f;
        u.z_gauss = z_ut * 0.01f;
        return u;
    }
    static HighresUpdate baro(uint64_t us, float pa, float c) noexcept {
        HighresUpdate u{us, 0x1200};
        u.pressure_hpa = pa * 0.01f;
        u.temp_c = c;
        return u;
    }
};

[[nodiscard]] inline std::size_t encode_highres(uint8_t* out, std::size_t cap, uint8_t seq,
                                               uint8_t sys, uint8_t comp, const HighresUpdate& u,
                                               TxLinkStats* stats = nullptr) noexcept {
    uint8_t p[62]{};  // omit zero id extension
    put_u64_le(p, u.timestamp_us);
    const float values[]{u.ax, u.ay, u.az, u.gx, u.gy, u.gz, u.x_gauss, u.y_gauss,
                         u.z_gauss, u.pressure_hpa, NAN, NAN, u.temp_c};
    for (std::size_t i = 0; i < 13; ++i) put_f32_le(p + 8 + 4 * i, values[i]);
    put_u16_le(p + 60, u.fields_updated);
    return encode_frame(out, cap, kMsgHighresImu, seq, sys, comp, p, sizeof(p), stats);
}

struct MsgHeartbeat {
    uint32_t custom_mode;
    uint8_t type;
    uint8_t autopilot;
    uint8_t base_mode;
    uint8_t system_status;
    uint8_t mavlink_version;
};

struct MsgGpsRawInt {
    uint64_t time_usec;
    int32_t lat;     // degE7
    int32_t lon;     // degE7
    int32_t alt;     // mm MSL
    uint16_t eph;    // HDOP * 100 (UINT16_MAX = unknown)
    uint16_t epv;    // VDOP * 100
    uint16_t vel;    // cm/s ground speed (UINT16_MAX = unknown)
    uint16_t cog;    // cdeg clockwise from North (UINT16_MAX = unknown)
    uint8_t fix_type;
    uint8_t satellites_visible;
};

struct MsgAttitude {
    uint32_t time_boot_ms;
    float roll;
    float pitch;
    float yaw;
    float rollspeed;
    float pitchspeed;
    float yawspeed;
};

struct MsgGlobalPositionInt {
    uint32_t time_boot_ms;
    int32_t lat;
    int32_t lon;
    int32_t alt;
    int32_t relative_alt;
    int16_t vx;   // cm/s North
    int16_t vy;   // cm/s East
    int16_t vz;   // cm/s Down
    uint16_t hdg; // cdeg
};

struct MsgCommandLong {
    float param1;
    float param2;
    float param3;
    float param4;
    float param5;
    float param6;
    float param7;
    uint16_t command;
    uint8_t target_system;
    uint8_t target_component;
    uint8_t confirmation;
};

struct MsgCommandAck {
    uint16_t command;
    uint8_t result;
    uint8_t progress;
    int32_t result_param2;
    uint8_t target_system;
    uint8_t target_component;
};

struct MsgOpticalFlow {
    uint64_t time_usec;
    float flow_comp_m_x;
    float flow_comp_m_y;
    float ground_distance;
    int16_t flow_x;
    int16_t flow_y;
    uint8_t sensor_id;
    uint8_t quality;
    float flow_rate_x;  // rad/s raw (v2 extension, before gyro subtraction)
    float flow_rate_y;  // rad/s raw (v2 extension, before gyro subtraction)
};

struct MsgOpticalFlowRad {
    uint64_t time_usec;
    uint32_t integration_time_us;
    float integrated_x;
    float integrated_y;
    float integrated_xgyro;
    float integrated_ygyro;
    float integrated_zgyro;
    uint32_t time_delta_distance_us;
    float distance;
    int16_t temperature;
    uint8_t sensor_id;
    uint8_t quality;
};

struct MsgRangefinder {
    float distance;  // meters (downward slant range)
    float voltage;   // volts
};

struct MsgNamedValueFloat {
    uint32_t time_boot_ms;
    float value;
    std::array<char, 10> name;
};

struct MsgStatusText {
    uint8_t severity;
    std::array<char, 50> text;
    uint16_t id;
    uint8_t chunk_seq;
};

static_assert(std::is_trivially_copyable_v<MsgHeartbeat>);
static_assert(std::is_trivially_copyable_v<MsgGpsRawInt>);
static_assert(std::is_trivially_copyable_v<MsgAttitude>);
static_assert(std::is_trivially_copyable_v<MsgGlobalPositionInt>);
static_assert(std::is_trivially_copyable_v<MsgCommandLong>);
static_assert(std::is_trivially_copyable_v<MsgCommandAck>);
static_assert(std::is_trivially_copyable_v<MsgOpticalFlow>);
static_assert(std::is_trivially_copyable_v<MsgOpticalFlowRad>);
static_assert(std::is_trivially_copyable_v<MsgRangefinder>);
static_assert(std::is_trivially_copyable_v<MsgNamedValueFloat>);
static_assert(std::is_trivially_copyable_v<MsgStatusText>);

// ============================================================================
// Typed Encoders (pass optional TxLinkStats* for transfer observability)
// ============================================================================
[[nodiscard]] inline std::size_t encode_heartbeat(uint8_t* out_buf,
                                                  std::size_t out_cap,
                                                  uint8_t seq,
                                                  uint8_t sysid,
                                                  uint8_t compid,
                                                  const MsgHeartbeat& msg,
                                                  TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[9]{};
    put_u32_le(p + 0, msg.custom_mode);
    p[4] = msg.type;
    p[5] = msg.autopilot;
    p[6] = msg.base_mode;
    p[7] = msg.system_status;
    p[8] = msg.mavlink_version;
    return encode_frame(out_buf, out_cap, kMsgHeartbeat, seq, sysid, compid, p, 9U, tx);
}

[[nodiscard]] inline std::size_t encode_attitude(uint8_t* out_buf,
                                                 std::size_t out_cap,
                                                 uint8_t seq,
                                                 uint8_t sysid,
                                                 uint8_t compid,
                                                 const MsgAttitude& msg,
                                                 TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[28]{};
    put_u32_le(p + 0, msg.time_boot_ms);
    put_f32_le(p + 4, msg.roll);
    put_f32_le(p + 8, msg.pitch);
    put_f32_le(p + 12, msg.yaw);
    put_f32_le(p + 16, msg.rollspeed);
    put_f32_le(p + 20, msg.pitchspeed);
    put_f32_le(p + 24, msg.yawspeed);
    return encode_frame(out_buf, out_cap, kMsgAttitude, seq, sysid, compid, p, 28U, tx);
}

[[nodiscard]] inline std::size_t encode_command_long(uint8_t* out_buf,
                                                     std::size_t out_cap,
                                                     uint8_t seq,
                                                     uint8_t sysid,
                                                     uint8_t compid,
                                                     const MsgCommandLong& msg,
                                                     TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[33]{};
    put_f32_le(p + 0, msg.param1);
    put_f32_le(p + 4, msg.param2);
    put_f32_le(p + 8, msg.param3);
    put_f32_le(p + 12, msg.param4);
    put_f32_le(p + 16, msg.param5);
    put_f32_le(p + 20, msg.param6);
    put_f32_le(p + 24, msg.param7);
    put_u16_le(p + 28, msg.command);
    p[30] = msg.target_system;
    p[31] = msg.target_component;
    p[32] = msg.confirmation;
    return encode_frame(out_buf, out_cap, kMsgCommandLong, seq, sysid, compid, p, 33U, tx);
}

[[nodiscard]] inline std::size_t encode_set_ekf_source_set(uint8_t* out_buf,
                                                           std::size_t out_cap,
                                                           uint8_t seq,
                                                           uint8_t sysid,
                                                           uint8_t compid,
                                                           uint8_t target_sys,
                                                           uint8_t target_comp,
                                                           uint8_t source_set_1_to_3,
                                                           uint8_t confirmation = 0U,
                                                           TxLinkStats* tx = nullptr) noexcept {
    if (source_set_1_to_3 < 1U || source_set_1_to_3 > 3U) {
        if (tx != nullptr) {
            ++tx->encode_failures;
        }
        return 0U;
    }
    const MsgCommandLong cmd{
        static_cast<float>(source_set_1_to_3),
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        kCmdSetEkfSourceSet,
        target_sys,
        target_comp,
        confirmation,
    };
    return encode_command_long(out_buf, out_cap, seq, sysid, compid, cmd, tx);
}

[[nodiscard]] inline std::size_t encode_set_message_interval(uint8_t* out_buf,
                                                             std::size_t out_cap,
                                                             uint8_t seq,
                                                             uint8_t sysid,
                                                             uint8_t compid,
                                                             uint8_t target_sys,
                                                             uint8_t target_comp,
                                                             uint32_t msgid,
                                                             float interval_us,
                                                             TxLinkStats* tx = nullptr) noexcept {
    const MsgCommandLong cmd{
        static_cast<float>(msgid),
        interval_us,
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
        kCmdSetMessageInterval,
        target_sys,
        target_comp,
        0U,
    };
    return encode_command_long(out_buf, out_cap, seq, sysid, compid, cmd, tx);
}

[[nodiscard]] inline std::size_t encode_named_value_float(uint8_t* out_buf,
                                                          std::size_t out_cap,
                                                          uint8_t seq,
                                                          uint8_t sysid,
                                                          uint8_t compid,
                                                          uint32_t time_boot_ms,
                                                          const char* name_cstr,
                                                          float value,
                                                          TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[18]{};
    put_u32_le(p + 0, time_boot_ms);
    put_f32_le(p + 4, value);
    if (name_cstr != nullptr) {
        // MAVLink names may occupy all ten bytes with no terminator.
        for (auto* dst = p + 8; dst != p + sizeof(p) && *name_cstr; ++dst) {
            *dst = static_cast<uint8_t>(*name_cstr++);
        }
    }
    return encode_frame(out_buf, out_cap, kMsgNamedValueFloat, seq, sysid, compid, p, 18U, tx);
}

[[nodiscard]] inline std::size_t encode_gps_raw_int(uint8_t* out_buf,
                                                    std::size_t out_cap,
                                                    uint8_t seq,
                                                    uint8_t sysid,
                                                    uint8_t compid,
                                                    const MsgGpsRawInt& msg,
                                                    TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[52]{};
    put_u64_le(p + 0, msg.time_usec);
    put_i32_le(p + 8, msg.lat);
    put_i32_le(p + 12, msg.lon);
    put_i32_le(p + 16, msg.alt);
    put_u16_le(p + 20, msg.eph);
    put_u16_le(p + 22, msg.epv);
    put_u16_le(p + 24, msg.vel);
    put_u16_le(p + 26, msg.cog);
    p[28] = msg.fix_type;
    p[29] = msg.satellites_visible;
    return encode_frame(out_buf, out_cap, kMsgGpsRawInt, seq, sysid, compid, p, 30U, tx);
}

[[nodiscard]] inline std::size_t encode_optical_flow_rad(uint8_t* out_buf,
                                                         std::size_t out_cap,
                                                         uint8_t seq,
                                                         uint8_t sysid,
                                                         uint8_t compid,
                                                         const MsgOpticalFlowRad& msg,
                                                         TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[44]{};
    put_u64_le(p + 0, msg.time_usec);
    put_u32_le(p + 8, msg.integration_time_us);
    put_f32_le(p + 12, msg.integrated_x);
    put_f32_le(p + 16, msg.integrated_y);
    put_f32_le(p + 20, msg.integrated_xgyro);
    put_f32_le(p + 24, msg.integrated_ygyro);
    put_f32_le(p + 28, msg.integrated_zgyro);
    put_u32_le(p + 32, msg.time_delta_distance_us);
    put_f32_le(p + 36, msg.distance);
    put_i16_le(p + 40, msg.temperature);
    p[42] = msg.sensor_id;
    p[43] = msg.quality;
    return encode_frame(out_buf, out_cap, kMsgOpticalFlowRad, seq, sysid, compid, p, 44U, tx);
}

[[nodiscard]] inline std::size_t encode_command_ack(uint8_t* out_buf,
                                                    std::size_t out_cap,
                                                    uint8_t seq,
                                                    uint8_t sysid,
                                                    uint8_t compid,
                                                    const MsgCommandAck& msg,
                                                    TxLinkStats* tx = nullptr) noexcept {
    uint8_t p[10]{};
    put_u16_le(p + 0, msg.command);
    p[2] = msg.result;
    p[3] = msg.progress;
    put_i32_le(p + 4, msg.result_param2);
    p[8] = msg.target_system;
    p[9] = msg.target_component;
    return encode_frame(out_buf, out_cap, kMsgCommandAck, seq, sysid, compid, p, 10U, tx);
}

// ============================================================================
// Typed Decoders (safe on v2 zero-truncated frames; Frame::payload is padded)
// ============================================================================
[[nodiscard]] inline bool decode_heartbeat(const Frame& f, MsgHeartbeat& out) noexcept {
    if (f.msgid != kMsgHeartbeat) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.custom_mode = get_u32_le(p + 0);
    out.type = p[4];
    out.autopilot = p[5];
    out.base_mode = p[6];
    out.system_status = p[7];
    out.mavlink_version = p[8];
    return true;
}

[[nodiscard]] inline bool decode_gps_raw_int(const Frame& f, MsgGpsRawInt& out) noexcept {
    if (f.msgid != kMsgGpsRawInt) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_usec = get_u64_le(p + 0);
    out.lat = get_i32_le(p + 8);
    out.lon = get_i32_le(p + 12);
    out.alt = get_i32_le(p + 16);
    out.eph = get_u16_le(p + 20);
    out.epv = get_u16_le(p + 22);
    out.vel = get_u16_le(p + 24);
    out.cog = get_u16_le(p + 26);
    out.fix_type = p[28];
    out.satellites_visible = p[29];
    return true;
}

[[nodiscard]] inline bool decode_attitude(const Frame& f, MsgAttitude& out) noexcept {
    if (f.msgid != kMsgAttitude) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_boot_ms = get_u32_le(p + 0);
    out.roll = get_f32_le(p + 4);
    out.pitch = get_f32_le(p + 8);
    out.yaw = get_f32_le(p + 12);
    out.rollspeed = get_f32_le(p + 16);
    out.pitchspeed = get_f32_le(p + 20);
    out.yawspeed = get_f32_le(p + 24);
    return true;
}

[[nodiscard]] inline bool decode_global_position_int(const Frame& f,
                                                     MsgGlobalPositionInt& out) noexcept {
    if (f.msgid != kMsgGlobalPositionInt) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_boot_ms = get_u32_le(p + 0);
    out.lat = get_i32_le(p + 4);
    out.lon = get_i32_le(p + 8);
    out.alt = get_i32_le(p + 12);
    out.relative_alt = get_i32_le(p + 16);
    out.vx = get_i16_le(p + 20);
    out.vy = get_i16_le(p + 22);
    out.vz = get_i16_le(p + 24);
    out.hdg = get_u16_le(p + 26);
    return true;
}

[[nodiscard]] inline bool decode_command_long(const Frame& f, MsgCommandLong& out) noexcept {
    if (f.msgid != kMsgCommandLong) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.param1 = get_f32_le(p + 0);
    out.param2 = get_f32_le(p + 4);
    out.param3 = get_f32_le(p + 8);
    out.param4 = get_f32_le(p + 12);
    out.param5 = get_f32_le(p + 16);
    out.param6 = get_f32_le(p + 20);
    out.param7 = get_f32_le(p + 24);
    out.command = get_u16_le(p + 28);
    out.target_system = p[30];
    out.target_component = p[31];
    out.confirmation = p[32];
    return true;
}

[[nodiscard]] inline bool decode_command_ack(const Frame& f, MsgCommandAck& out) noexcept {
    if (f.msgid != kMsgCommandAck) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.command = get_u16_le(p + 0);
    out.result = p[2];
    out.progress = p[3];
    out.result_param2 = get_i32_le(p + 4);
    out.target_system = p[8];
    out.target_component = p[9];
    return true;
}

[[nodiscard]] inline bool decode_optical_flow(const Frame& f, MsgOpticalFlow& out) noexcept {
    if (f.msgid != kMsgOpticalFlow) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_usec = get_u64_le(p + 0);
    out.flow_comp_m_x = get_f32_le(p + 8);
    out.flow_comp_m_y = get_f32_le(p + 12);
    out.ground_distance = get_f32_le(p + 16);
    out.flow_x = get_i16_le(p + 20);
    out.flow_y = get_i16_le(p + 22);
    out.sensor_id = p[24];
    out.quality = p[25];
    out.flow_rate_x = get_f32_le(p + 26);
    out.flow_rate_y = get_f32_le(p + 30);
    return true;
}

[[nodiscard]] inline bool decode_optical_flow_rad(const Frame& f, MsgOpticalFlowRad& out) noexcept {
    if (f.msgid != kMsgOpticalFlowRad) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_usec = get_u64_le(p + 0);
    out.integration_time_us = get_u32_le(p + 8);
    out.integrated_x = get_f32_le(p + 12);
    out.integrated_y = get_f32_le(p + 16);
    out.integrated_xgyro = get_f32_le(p + 20);
    out.integrated_ygyro = get_f32_le(p + 24);
    out.integrated_zgyro = get_f32_le(p + 28);
    out.time_delta_distance_us = get_u32_le(p + 32);
    out.distance = get_f32_le(p + 36);
    out.temperature = get_i16_le(p + 40);
    out.sensor_id = p[42];
    out.quality = p[43];
    return true;
}

[[nodiscard]] inline bool decode_rangefinder(const Frame& f, MsgRangefinder& out) noexcept {
    if (f.msgid != kMsgRangefinder) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.distance = get_f32_le(p + 0);
    out.voltage = get_f32_le(p + 4);
    return true;
}

[[nodiscard]] inline bool decode_named_value_float(const Frame& f,
                                                   MsgNamedValueFloat& out) noexcept {
    if (f.msgid != kMsgNamedValueFloat) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.time_boot_ms = get_u32_le(p + 0);
    out.value = get_f32_le(p + 4);
    std::memcpy(out.name.data(), p + 8, out.name.size());
    return true;
}

[[nodiscard]] inline bool decode_statustext(const Frame& f, MsgStatusText& out) noexcept {
    if (f.msgid != kMsgStatusText) {
        return false;
    }
    const uint8_t* p = f.payload.data();
    out.severity = p[0];
    std::memcpy(out.text.data(), p + 1, out.text.size());
    out.id = get_u16_le(p + 51);
    out.chunk_seq = p[53];
    return true;
}

// ============================================================================
// Sensor-Domain Adapters (MAVLink payloads -> NavPod core/types.hpp)
// ============================================================================
[[nodiscard]] inline GpsSample to_gps_sample(const MsgGpsRawInt& raw) noexcept {
    constexpr float kDeg2Rad = std::numbers::pi_v<float> / 180.0f;
    float vn = 0.0f;
    float ve = 0.0f;
    if (raw.vel != 0xFFFFU && raw.vel != 0U && raw.cog != 0xFFFFU) {
        const float speed_mps = static_cast<float>(raw.vel) * 0.01f;
        const float cog_rad = static_cast<float>(raw.cog) * 0.01f * kDeg2Rad;
        vn = speed_mps * std::cos(cog_rad);
        ve = speed_mps * std::sin(cog_rad);
    }
    const float hdop = (raw.eph == 0xFFFFU) ? 99.99f : static_cast<float>(raw.eph) * 0.01f;
    return GpsSample{raw.time_usec, vn, ve, hdop, raw.fix_type};
}

[[nodiscard]] inline RawFlowSample to_raw_flow_sample(const MsgOpticalFlow& msg,
                                                      float slant_range_m,
                                                      uint64_t t_us) noexcept {
    const float range = (slant_range_m > 0.0f) ? slant_range_m : msg.ground_distance;
    const uint8_t tof_valid = (range > 0.0f && std::isfinite(range)) ? 1U : 0U;
    return RawFlowSample{
        t_us,
        msg.flow_rate_x,
        msg.flow_rate_y,
        range,
        msg.quality,
        tof_valid,
    };
}

[[nodiscard]] inline RawFlowSample to_raw_flow_sample(const MsgOpticalFlowRad& msg) noexcept {
    if (msg.integration_time_us == 0U) {
        return RawFlowSample{msg.time_usec, 0.0f, 0.0f, msg.distance, 0U, 0U};
    }
    const float dt_s = static_cast<float>(msg.integration_time_us) * 1.0e-6f;
    const uint8_t tof_valid = (msg.distance > 0.0f && std::isfinite(msg.distance)) ? 1U : 0U;
    return RawFlowSample{
        msg.time_usec,
        msg.integrated_x / dt_s,
        msg.integrated_y / dt_s,
        msg.distance,
        msg.quality,
        tof_valid,
    };
}

}  // namespace navpod::mav
