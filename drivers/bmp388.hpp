#pragma once

#include "drivers/i2c_registers.hpp"

namespace navpod::drivers {

struct PressureReading {
    float pressure_pa, temp_c;  // altitude requires an external reference
};

// Bosch BMP388, datasheet section 8.4 / BMP3 SensorAPI floating-point path.
// Quantize trim once. Hex literals express the exact binary scale factors.
class BmpTrim {
public:
    void decode(const uint8_t (&b)[21]) noexcept {
        const auto s8 = [&](int i) { return static_cast<int8_t>(b[i]); };
        const auto s16 = [&](int i) { return static_cast<int16_t>(le16(b + i)); };
        t1 = le16(b) * 0x1p8f;
        t2 = le16(b + 2) * 0x1p-30f;
        t3 = s8(4) * 0x1p-48f;
        p1 = static_cast<float>(s16(5) - 16384) * 0x1p-20f;
        p2 = static_cast<float>(s16(7) - 16384) * 0x1p-29f;
        p3 = s8(9) * 0x1p-32f;
        p4 = s8(10) * 0x1p-37f;
        p5 = le16(b + 11) * 8.0f;
        p6 = le16(b + 13) * 0x1p-6f;
        p7 = s8(15) * 0x1p-8f;
        p8 = s8(16) * 0x1p-15f;
        p9 = s16(17) * 0x1p-48f;
        p10 = s8(19) * 0x1p-48f;
        p11 = s8(20) * 0x1p-65f;
    }

    [[nodiscard]] PressureReading compensate(float raw_p, float raw_t) const noexcept {
        const float delta = raw_t - t1;
        const float t = delta * (t2 + delta * t3);
        const float offset = p5 + t * (p6 + t * (p7 + t * p8));
        const float gain = p1 + t * (p2 + t * (p3 + t * p4));
        const float curve = p9 + t * p10 + raw_p * p11;
        return {offset + raw_p * (gain + raw_p * curve), t};
    }

private:
    float t1{}, t2{}, t3{};
    float p1{}, p2{}, p3{}, p4{}, p5{}, p6{}, p7{}, p8{}, p9{}, p10{}, p11{};
};

template <hal::I2cDevice Bus>
class Bmp388 {
    using Status = hal::BusStatus;
public:
    explicit Bmp388(Bus& bus) noexcept : regs_(bus) {}

    struct BootInfo {
        uint8_t initial_power{0xff}, final_power{0xff}, errors{0xff};  // ff = unread
    };
    [[nodiscard]] BootInfo boot_info() const noexcept { return boot_; }

    // Delay is supplied by the board, never used from poll(). Only called
    // before scheduling starts. Keep the last boot evidence even on failure.
    template <class DelayUs>
    [[nodiscard]] Status init(DelayUs wait_us) noexcept {
        boot_ = {};
        ready_ = false;
        uint8_t id[1]{};
        uint8_t trim[21]{};
        if (auto s = regs_.read(0x00, id); s != Status::Ok) return s;
        if (id[0] != 0x50) return Status::BadDeviceId;
        if (auto s = regs_.read(0x31, trim); s != Status::Ok) return s;
        if (le16(trim + 2) == 0 || le16(trim + 2) == 0xffff) return Status::InvalidArg;
        trim_.decode(trim);
        uint8_t power[1]{};
        if (auto s = regs_.read(0x1b, power); s != Status::Ok) return s;
        boot_.initial_power = power[0];
        if (power[0] & kModeMask) {
            // §3.3.4: a second mode command can be ACKed but ignored while
            // sleep is pending. Preserve the channel enables. Table 22 gives
            // 12.48 ms max at our 4x/1x OSR; allow 15 ms, then fail closed
            // if the previous configuration still hasn't reached sleep.
            if (auto s = regs_.write(0x1b, power[0] & 0x03U); s != Status::Ok) return s;
            wait_us(15000U);
            if (auto s = regs_.read(0x1b, power); s != Status::Ok) return s;
            if (power[0] & kModeMask) return Status::Timeout;
        }
        if (auto s = regs_.write(0x1c, kOsr); s != Status::Ok) return s;
        if (auto s = regs_.write(0x1d, kOdr); s != Status::Ok) return s;
        if (auto s = regs_.write(0x1b, kNormal); s != Status::Ok) return s;
        uint8_t config[3]{}, error[1]{};
        if (auto s = regs_.read(0x1b, config); s != Status::Ok) return s;
        boot_.final_power = config[0];
        // ERR_REG contains read-to-clear flags; retain the first read.
        if (auto s = regs_.read(0x02, error); s != Status::Ok) return s;
        boot_.errors = error[0] & 7U;
        if (boot_.errors) return Status::DeviceError;
        if ((config[0] & 0x33U) != kNormal || (config[1] & 0x3fU) != kOsr ||
            (config[2] & 0x1fU) != kOdr) return Status::ConfigMismatch;
        ready_ = true;
        return Status::Ok;
    }

    [[nodiscard]] Poll poll(PressureReading& out) noexcept {
        uint8_t status[1]{}, data[6]{};
        if (!ready_ || regs_.read(0x03, status) != Status::Ok) return Poll::Fault;
        if ((status[0] & 0x60) != 0x60) return Poll::Idle;
        if (regs_.read(0x04, data) != Status::Ok) return Poll::Fault;
        const auto sample = trim_.compensate(adc(data), adc(data + 3));
        if (!(sample.pressure_pa >= 30000 && sample.pressure_pa <= 125000 &&
              sample.temp_c >= -40 && sample.temp_c <= 85)) return Poll::Invalid;
        out = sample;
        return Poll::Fresh;
    }

private:
    static float adc(const uint8_t* p) noexcept {
        return static_cast<float>(le16(p) | (p[2] << 16));
    }
    static constexpr uint8_t kModeMask = 0x30, kNormal = 0x33;  // press + temp
    static constexpr uint8_t kOsr = 2, kOdr = 3;  // 4x pressure, 1x temp, 25 Hz
    BootInfo boot_{};
    Registers<Bus, 0x77> regs_;
    BmpTrim trim_{};
    bool ready_{};
};

}  // namespace navpod::drivers
