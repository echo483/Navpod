#pragma once

#include "drivers/i2c_registers.hpp"

namespace navpod::drivers {

// Chip axes, not FRD. Apply mounting rotation and iron calibration downstream.
struct MagneticReading { float x_ut, y_ut, z_ut; };

template <hal::I2cDevice Bus>
class Lis3mdl {
    using Status = hal::BusStatus;
public:
    explicit Lis3mdl(Bus& bus) noexcept : regs_(bus) {}

    [[nodiscard]] Status init() noexcept {
        ready_ = false;
        uint8_t id[1]{};
        if (auto s = regs_.read(0x0f, id); s != Status::Ok) return s;
        if (id[0] != 0x3d) return Status::BadDeviceId;
        if (auto s = regs_.write(0x22, 3); s != Status::Ok) return s;     // power down
        if (auto s = regs_.write(0x20, 0x78); s != Status::Ok) return s;  // XY ultra, 40 Hz
        if (auto s = regs_.write(0x21, 0); s != Status::Ok) return s;     // +/-4 gauss
        if (auto s = regs_.write(0x23, 0x0c); s != Status::Ok) return s;  // Z ultra, LE
        if (auto s = regs_.write(0x24, 0x40); s != Status::Ok) return s;  // block data update
        if (auto s = regs_.write(0x22, 0); s != Status::Ok) return s;     // continuous
        ready_ = true;
        return Status::Ok;
    }

    [[nodiscard]] Poll poll(MagneticReading& out) noexcept {
        uint8_t status[1]{}, data[6]{};
        if (!ready_ || regs_.read(0x27, status) != Status::Ok) return Poll::Fault;
        if ((status[0] & 8) == 0) return Poll::Idle;
        // OUT_X_L with I2C subaddress bit 7 set for auto-increment.
        if (regs_.read(0xa8, data) != Status::Ok) return Poll::Fault;
        out = {ut(data), ut(data + 2), ut(data + 4)};
        return Poll::Fresh;
    }

private:
    static float ut(const uint8_t* p) noexcept {
        return static_cast<int16_t>(le16(p)) * (100.0f / 6842.0f);
    }
    Registers<Bus, 0x1c> regs_;
    bool ready_{};
};

}  // namespace navpod::drivers
