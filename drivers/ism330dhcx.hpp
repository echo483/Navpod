#pragma once

#include "core/types.hpp"
#include "hal/bus.hpp"

#include <array>
#include <cstdint>
#include <numbers>

namespace navpod::drivers {

// Register-level SPI driver for ST ISM330DHCX 6-axis industrial IMU (ST DS13012).
//
// SPI protocol (4-wire Mode 3: CPOL=1, CPHA=1, max 10 MHz):
//   - Byte 0 bit 7: 1 = READ, 0 = WRITE; bits [6:0] = 7-bit register address.
//   - With CTRL3_C.IF_INC=1, multi-byte transfers auto-increment across contiguous registers.
//   - With CTRL3_C.BDU=1 (Block Data Update), MSB/LSB registers lock until both are read,
//     preventing 16-bit sample tearing mid-transaction.
//
// Axis mapping to NavPod FRD body frame (chip flat, Z-up on bench -> FRD Z-down):
//   X_frd = +X_imu,  Y_frd = -Y_imu,  Z_frd = -Z_imu  (proper rotation, det = +1).
//   Stationary flat on bench reads az_frd ~ -9.80665 m/s^2 (matches core/dead_reckoning.hpp).
template <hal::SpiDevice SpiDev>
class Ism330dhcx {
public:
    // Datasheet register map (DS13012 Table 19)
    static constexpr uint8_t kRegWhoAmI    = 0x0FU;  // fixed 0x6B
    static constexpr uint8_t kRegCtrl1Xl   = 0x10U;  // Accel ODR / FS / LPF2
    static constexpr uint8_t kRegCtrl2G    = 0x11U;  // Gyro  ODR / FS
    static constexpr uint8_t kRegCtrl3C    = 0x12U;  // BDU(6) | IF_INC(2) | SW_RESET(0)
    static constexpr uint8_t kRegCtrl4C    = 0x13U;  // I2C_disable(2) | LPF1_SEL_G(1)
    static constexpr uint8_t kRegCtrl6C    = 0x15U;  // Gyro LPF1 bandwidth FTYPE[2:0]
    static constexpr uint8_t kRegCtrl9Xl   = 0x18U;  // DEVICE_CONF(1) = 1 required per DS13012
    static constexpr uint8_t kRegStatus    = 0x1EU;  // bit 1 = GDA, bit 0 = XLDA
    static constexpr uint8_t kRegOutxLG    = 0x22U;  // 12-byte burst: G[x,y,z] then XL[x,y,z]

    static constexpr uint8_t kWhoAmIValue  = 0x6BU;
    static constexpr uint8_t kSpiReadBit   = 0x80U;
    static constexpr std::size_t kBurstBytes = 13U;
    static constexpr uint8_t kBurstCmd     = static_cast<uint8_t>(kRegOutxLG | kSpiReadBit);

    // Flight-grade operating configuration:
    //   CTRL9_XL = 0x02 : DEVICE_CONF = 1
    //   CTRL3_C  = 0x44 : BDU = 1, IF_INC = 1 (auto-increment burst, tear-free 16-bit reads)
    //   CTRL4_C  = 0x06 : I2C_disable = 1 (SPI-only), LPF1_SEL_G = 1
    //   CTRL6_C  = 0x02 : Gyro LPF1 FTYPE = 2 (~58 Hz @ 416 Hz ODR)
    //   CTRL1_XL = 0x6E : ODR=416 Hz (0110), FS=+-8g (11), LPF2_XL_EN=1
    //   CTRL2_G  = 0x68 : ODR=416 Hz (0110), FS=+-1000 dps (10)
    static constexpr uint8_t kValCtrl9Xl   = 0x02U;
    static constexpr uint8_t kValCtrl3C    = 0x44U;
    static constexpr uint8_t kValCtrl4C    = 0x06U;
    static constexpr uint8_t kValCtrl6C    = 0x02U;
    static constexpr uint8_t kValCtrl1Xl   = 0x6EU;
    static constexpr uint8_t kValCtrl2G    = 0x68U;

    // Factory-trimmed sensitivities (DS13012 Table 2):
    //   +-8 g     -> 0.244 mg/LSB  = 0.000244 * 9.80665 m/s^2 per LSB
    //   +-1000dps -> 35.0 mdps/LSB = 0.035 * (pi / 180) rad/s per LSB
    static constexpr float kGravity = 9.80665f;
    static constexpr float kAccelScaleMps2PerLsb = 0.000244f * kGravity;
    static constexpr float kGyroScaleRadPerLsb =
        0.035f * (std::numbers::pi_v<float> / 180.0f);

    struct GyroBias {
        float gx{0.0f};
        float gy{0.0f};
        float gz{0.0f};
    };

    explicit Ism330dhcx(SpiDev& spi) noexcept : spi_(spi) {}

    [[nodiscard]] hal::BusStatus read_reg(uint8_t reg, uint8_t& val) noexcept {
        const uint8_t tx[2] = {static_cast<uint8_t>(reg | kSpiReadBit), 0x00U};
        uint8_t rx[2]{};
        const hal::BusStatus st = spi_.transfer(tx, rx, 2U);
        if (st == hal::BusStatus::Ok) {
            val = rx[1];
        }
        return st;
    }

    [[nodiscard]] hal::BusStatus write_reg(uint8_t reg, uint8_t val) noexcept {
        const uint8_t tx[2] = {static_cast<uint8_t>(reg & static_cast<uint8_t>(~kSpiReadBit)), val};
        return spi_.transfer(tx, nullptr, 2U);
    }

    [[nodiscard]] hal::BusStatus probe(uint8_t* out_id = nullptr) noexcept {
        uint8_t id = 0U;
        const hal::BusStatus st = read_reg(kRegWhoAmI, id);
        if (out_id != nullptr) {
            *out_id = id;
        }
        if (st != hal::BusStatus::Ok) {
            return st;
        }
        return (id == kWhoAmIValue) ? hal::BusStatus::Ok : hal::BusStatus::BadDeviceId;
    }

    // Configures ODR (416 Hz), FS (+-8g / +-1000 dps), BDU+IF_INC, and DLPF,
    // then reads back CTRL1_XL and CTRL2_G to verify SPI writes landed on silicon.
    [[nodiscard]] hal::BusStatus init(uint8_t* out_id = nullptr) noexcept {
        hal::BusStatus st = probe(out_id);
        if (st != hal::BusStatus::Ok) {
            return st;
        }

        if ((st = write_reg(kRegCtrl9Xl, kValCtrl9Xl)) != hal::BusStatus::Ok) return st;
        if ((st = write_reg(kRegCtrl3C, kValCtrl3C)) != hal::BusStatus::Ok) return st;
        if ((st = write_reg(kRegCtrl4C, kValCtrl4C)) != hal::BusStatus::Ok) return st;
        if ((st = write_reg(kRegCtrl6C, kValCtrl6C)) != hal::BusStatus::Ok) return st;
        if ((st = write_reg(kRegCtrl1Xl, kValCtrl1Xl)) != hal::BusStatus::Ok) return st;
        if ((st = write_reg(kRegCtrl2G, kValCtrl2G)) != hal::BusStatus::Ok) return st;

        // Read-back verification catches floating MISO / wrong SPI mode immediately
        uint8_t rb_xl = 0U;
        uint8_t rb_g = 0U;
        if ((st = read_reg(kRegCtrl1Xl, rb_xl)) != hal::BusStatus::Ok) return st;
        if ((st = read_reg(kRegCtrl2G, rb_g)) != hal::BusStatus::Ok) return st;
        if (rb_xl != kValCtrl1Xl || rb_g != kValCtrl2G) {
            return hal::BusStatus::BadDeviceId;
        }
        return hal::BusStatus::Ok;
    }

    // Unpacks a 13-byte SPI burst buffer (rx[0] = dummy address byte, rx[1..12] = G/XL LE16)
    // into an FRD-aligned, gyro-bias-corrected ImuSample. Shared by polling and DMA paths.
    void decode_burst(const uint8_t* rx, uint64_t t_us, ImuSample& out) const noexcept {
        const int16_t raw_gx = unpack_i16_le(rx[1], rx[2]);
        const int16_t raw_gy = unpack_i16_le(rx[3], rx[4]);
        const int16_t raw_gz = unpack_i16_le(rx[5], rx[6]);
        const int16_t raw_ax = unpack_i16_le(rx[7], rx[8]);
        const int16_t raw_ay = unpack_i16_le(rx[9], rx[10]);
        const int16_t raw_az = unpack_i16_le(rx[11], rx[12]);

        // Map IMU FLU (+X, +Y, +Z-up) -> NavPod FRD (+X, -Y, -Z-down)
        const float gx_frd = static_cast<float>(raw_gx) * kGyroScaleRadPerLsb;
        const float gy_frd = -static_cast<float>(raw_gy) * kGyroScaleRadPerLsb;
        const float gz_frd = -static_cast<float>(raw_gz) * kGyroScaleRadPerLsb;

        const float ax_frd = static_cast<float>(raw_ax) * kAccelScaleMps2PerLsb;
        const float ay_frd = -static_cast<float>(raw_ay) * kAccelScaleMps2PerLsb;
        const float az_frd = -static_cast<float>(raw_az) * kAccelScaleMps2PerLsb;

        out = ImuSample{
            t_us,
            ax_frd,
            ay_frd,
            az_frd,
            gx_frd - bias_.gx,
            gy_frd - bias_.gy,
            gz_frd - bias_.gz,
        };
    }

    // Single 13-byte SPI burst read (cmd + 6x int16 LE: gx, gy, gz, ax, ay, az).
    // Applies FRD axis alignment and stationary gyro bias subtraction.
    [[nodiscard]] hal::BusStatus read_sample(uint64_t t_us, ImuSample& out) noexcept {
        std::array<uint8_t, kBurstBytes> tx{};
        std::array<uint8_t, kBurstBytes> rx{};
        tx[0] = kBurstCmd;

        const hal::BusStatus st = spi_.transfer(tx.data(), rx.data(), tx.size());
        if (st != hal::BusStatus::Ok) {
            return st;
        }
        decode_burst(rx.data(), t_us, out);
        return hal::BusStatus::Ok;
    }

    // Boot-time stationary gyro zero-rate bias estimator.
    // Call `begin_gyro_cal()`, feed N stationary samples via `add_gyro_cal_sample()`, then `finish_gyro_cal()`.
    void begin_gyro_cal() noexcept {
        bias_ = GyroBias{};
        cal_sum_gx_ = 0.0f;
        cal_sum_gy_ = 0.0f;
        cal_sum_gz_ = 0.0f;
        cal_count_ = 0U;
    }

    void add_gyro_cal_sample(const ImuSample& s) noexcept {
        cal_sum_gx_ += s.gx;
        cal_sum_gy_ += s.gy;
        cal_sum_gz_ += s.gz;
        ++cal_count_;
    }

    [[nodiscard]] bool finish_gyro_cal(uint32_t required) noexcept {
        if (!required || cal_count_ < required) return false;
        const float inv = 1.0f / static_cast<float>(cal_count_);
        bias_.gx = cal_sum_gx_ * inv;
        bias_.gy = cal_sum_gy_ * inv;
        bias_.gz = cal_sum_gz_ * inv;
        return true;
    }

    [[nodiscard]] GyroBias gyro_bias() const noexcept { return bias_; }

private:
    [[nodiscard]] static constexpr int16_t unpack_i16_le(uint8_t lo, uint8_t hi) noexcept {
        return static_cast<int16_t>(static_cast<uint16_t>(lo) |
                                    (static_cast<uint16_t>(hi) << 8U));
    }

    SpiDev& spi_;
    GyroBias bias_{};
    float cal_sum_gx_{0.0f};
    float cal_sum_gy_{0.0f};
    float cal_sum_gz_{0.0f};
    uint32_t cal_count_{0U};
};

}  // namespace navpod::drivers
