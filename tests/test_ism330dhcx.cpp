#include "core/dead_reckoning.hpp"
#include "drivers/ism330dhcx.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <numbers>

using namespace navpod;
using namespace navpod::hal;
using namespace navpod::drivers;

namespace {

// Register-accurate mock ISM330DHCX over SPI (models read bit 0x80 and IF_INC burst).
class MockIsmSpi {
public:
    std::array<uint8_t, 128> regs{};
    bool force_timeout{false};
    uint32_t transfer_count{0U};

    MockIsmSpi() {
        regs[Ism330dhcx<MockIsmSpi>::kRegWhoAmI] = Ism330dhcx<MockIsmSpi>::kWhoAmIValue;
    }

    void set_raw_imu(int16_t gx, int16_t gy, int16_t gz, int16_t ax, int16_t ay, int16_t az) {
        auto put = [this](uint8_t addr, int16_t v) {
            const uint16_t u = static_cast<uint16_t>(v);
            regs[addr] = static_cast<uint8_t>(u & 0xFFU);
            regs[addr + 1U] = static_cast<uint8_t>((u >> 8U) & 0xFFU);
        };
        put(0x22U, gx);
        put(0x24U, gy);
        put(0x26U, gz);
        put(0x28U, ax);
        put(0x2AU, ay);
        put(0x2CU, az);
    }

    [[nodiscard]] BusStatus transfer(const uint8_t* tx, uint8_t* rx, std::size_t len) noexcept {
        ++transfer_count;
        if (force_timeout) {
            return BusStatus::Timeout;
        }
        if (len < 2U || tx == nullptr) {
            return BusStatus::InvalidArg;
        }
        const bool is_read = (tx[0] & 0x80U) != 0U;
        const uint8_t base_reg = static_cast<uint8_t>(tx[0] & 0x7FU);
        const bool if_inc = (regs[0x12U] & 0x04U) != 0U;

        if (rx != nullptr) {
            rx[0] = 0xFFU;  // dummy status byte during address phase
        }
        for (std::size_t i = 1U; i < len; ++i) {
            const uint8_t addr = static_cast<uint8_t>(base_reg + (if_inc ? (i - 1U) : 0U));
            if (is_read) {
                if (rx != nullptr && addr < regs.size()) {
                    rx[i] = regs[addr];
                }
            } else {
                if (addr < regs.size() && addr != 0x0FU) {  // WHO_AM_I is read-only
                    regs[addr] = tx[i];
                }
            }
        }
        return BusStatus::Ok;
    }
};

static_assert(SpiDevice<MockIsmSpi>);

void test_init_and_fault_detection() {
    MockIsmSpi spi;
    Ism330dhcx<MockIsmSpi> imu(spi);

    // 1. Bad WHO_AM_I (e.g. unpowered sensor / MISO stuck high 0xFF)
    spi.regs[Ism330dhcx<MockIsmSpi>::kRegWhoAmI] = 0xFFU;
    uint8_t seen_id = 0U;
    assert(imu.init(&seen_id) == BusStatus::BadDeviceId);
    assert(seen_id == 0xFFU);

    // 2. Bus timeout propagation
    spi.regs[Ism330dhcx<MockIsmSpi>::kRegWhoAmI] = Ism330dhcx<MockIsmSpi>::kWhoAmIValue;
    spi.force_timeout = true;
    assert(imu.init() == BusStatus::Timeout);

    // 3. Clean init verifies WHO_AM_I, writes CTRL registers, and reads back CTRL1_XL / CTRL2_G
    spi.force_timeout = false;
    assert(imu.init(&seen_id) == BusStatus::Ok);
    assert(seen_id == 0x6BU);
    assert(spi.regs[0x18U] == 0x02U);  // CTRL9_XL DEVICE_CONF
    assert(spi.regs[0x12U] == 0x44U);  // CTRL3_C  BDU | IF_INC
    assert(spi.regs[0x13U] == 0x06U);  // CTRL4_C  I2C_disable | LPF1_SEL_G
    assert(spi.regs[0x10U] == 0x6EU);  // CTRL1_XL 416 Hz, +-8g, LPF2
    assert(spi.regs[0x11U] == 0x68U);  // CTRL2_G  416 Hz, +-1000 dps

    std::printf("  [PASS] ISM330DHCX init, WHO_AM_I=0x6B check, read-back verify, fault rejection\n");
}

void test_scaling_bias_cal_and_90deg_bench_tilt() {
    MockIsmSpi spi;
    Ism330dhcx<MockIsmSpi> imu(spi);
    assert(imu.init() == BusStatus::Ok);

    // Stationary flat on bench: IMU chip Z-up reads +1g = +4098 LSB @ 0.244 mg/LSB.
    // Inject realistic +2.1 deg/s X, -1.4 deg/s Y, +0.7 deg/s Z stationary gyro zero-rate offset:
    //   2.1 dps / 0.035 dps/LSB = +60 LSB; -1.4 -> -40 LSB; +0.7 -> +20 LSB
    spi.set_raw_imu(60, -40, 20, 0, 0, 4098);

    // Boot-time stationary gyro bias calibration (200 samples)
    imu.begin_gyro_cal();
    ImuSample s{};
    for (uint32_t i = 0U; i < 200U; ++i) {
        assert(imu.read_sample(static_cast<uint64_t>(i + 1U) * 5000U, s) == BusStatus::Ok);
        imu.add_gyro_cal_sample(s);
    }
    assert(!imu.finish_gyro_cal(201U));
    assert(imu.gyro_bias().gx == 0.0f);
    assert(imu.finish_gyro_cal(200U));

    // Post-calibration stationary reading: gyro ~ 0, accel FRD = (0, 0, -9.806)
    assert(imu.read_sample(2'000'000U, s) == BusStatus::Ok);
    assert(std::fabs(s.gx) < 1.0e-5f);
    assert(std::fabs(s.gy) < 1.0e-5f);
    assert(std::fabs(s.gz) < 1.0e-5f);
    assert(std::fabs(s.ax) < 1.0e-4f);
    assert(std::fabs(s.ay) < 1.0e-4f);
    assert(std::fabs(s.az - (-9.80665f)) < 0.01f);

    // Feed into DeadReckoning::update_imu and verify flat -> +45 deg roll convergence
    DeadReckoning dr;
    uint64_t t_us = 2'005'000U;
    for (int i = 0; i < 200; ++i) {
        assert(imu.read_sample(t_us, s) == BusStatus::Ok);
        dr.update_imu(s);
        t_us += 5000U;
    }
    assert(std::fabs(dr.estimate().attitude.roll) < 0.01f);
    assert(std::fabs(dr.estimate().attitude.pitch) < 0.01f);

    // Tilt board +45 deg right-wing down around +X_frd:
    //   ay_frd = -g*sin(45) -> ay_imu = +g*sin(45) = +2898 LSB
    //   az_frd = -g*cos(45) -> az_imu = +g*cos(45) = +2898 LSB
    spi.set_raw_imu(60, -40, 20, 0, 2898, 2898);
    for (int i = 0; i < 400; ++i) {
        assert(imu.read_sample(t_us, s) == BusStatus::Ok);
        dr.update_imu(s);
        t_us += 5000U;
    }
    const float roll_deg = dr.estimate().attitude.roll * (180.0f / std::numbers::pi_v<float>);
    const float pitch_deg = dr.estimate().attitude.pitch * (180.0f / std::numbers::pi_v<float>);
    assert(std::fabs(roll_deg - 45.0f) < 1.0f);
    assert(std::fabs(pitch_deg) < 1.0f);

    std::printf("  [PASS] 12-byte SPI burst unpack, gyro bias cal, FRD tilt (roll=%.2f deg, pitch=%.2f deg)\n",
                static_cast<double>(roll_deg), static_cast<double>(pitch_deg));

    // Verify zero-copy DMA decode_burst() matches polling read_sample() bit-for-bit
    std::array<uint8_t, Ism330dhcx<MockIsmSpi>::kBurstBytes> raw_dma{};
    raw_dma[0] = 0xFFU;
    for (std::size_t i = 0U; i < 12U; ++i) {
        raw_dma[1U + i] = spi.regs[0x22U + i];
    }
    ImuSample s_poll{};
    ImuSample s_dma{};
    assert(imu.read_sample(t_us, s_poll) == BusStatus::Ok);
    imu.decode_burst(raw_dma.data(), t_us, s_dma);
    assert(s_dma.timestamp_us == s_poll.timestamp_us);
    assert(s_dma.ax == s_poll.ax && s_dma.ay == s_poll.ay && s_dma.az == s_poll.az);
    assert(s_dma.gx == s_poll.gx && s_dma.gy == s_poll.gy && s_dma.gz == s_poll.gz);
    std::printf("  [PASS] DMA decode_burst() bit-exact parity with polling read_sample()\n");
}

}  // namespace

int main() {
    std::printf("Running test_ism330dhcx:\n");
    test_init_and_fault_detection();
    test_scaling_bias_cal_and_90deg_bench_tilt();
    std::printf("test_ism330dhcx: all 2 tests passed\n");
    return 0;
}
