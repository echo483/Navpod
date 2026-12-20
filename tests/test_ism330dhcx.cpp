#include "core/dead_reckoning.hpp"
#include "core/gyro_calibration.hpp"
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
    bool fail_burst{false};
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
        if (force_timeout || (fail_burst && len == Ism330dhcx<MockIsmSpi>::kBurstBytes)) {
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

// Drive real status reads, FRD conversion, bias commit and holdout with a
// synthetic stimulus. No assumption that the actual startup looks like this.
void test_cold_calibration() {
    using gyro_cal::Result;
    MockIsmSpi spi;
    Ism330dhcx<MockIsmSpi> imu(spi);
    assert(imu.init() == BusStatus::Ok);
    unsigned poll{};
    const auto inject = [&](unsigned i) {
        const int16_t noise = (i & 1U) ? 1 : -1;
        spi.regs[0x1e] = i < 9 ? 0 : 3;
        spi.set_raw_imu(noise, noise, i == 0 ? int16_t{13333} : noise,
                        noise, noise, static_cast<int16_t>(4098 + noise));
    };
    inject(0);
    auto report = gyro_cal::run(imu, [&](uint32_t us) {
        assert(us == 5000);
        inject(++poll);
    });
    assert(report.result == Result::Ok && poll == 649 && report.first_ready == 9);
    assert(report.peak_start_z > 400 * gyro_cal::kRad);
    assert(std::fabs(report.shadow_z + 0.02036f) < 0.00001f);
    assert(std::fabs(imu.gyro_bias().gz) < 0.000001f);
    assert(report.max_residual < 0.000001f);

    // Missing either ready bit excludes even a successful outlier burst.
    for (uint8_t status : {uint8_t{1}, uint8_t{2}}) {
        poll = 0;
        inject(0);
        report = gyro_cal::run(imu, [&](uint32_t) {
            inject(++poll);
            if (poll == 50 || poll == 51) {
                spi.regs[0x1e] = status;
                spi.set_raw_imu(30000, 0, 0, 0, 0, 0);
            }
        });
        assert(report.result == Result::Ok && report.skipped == 2 && poll == 651);
    }
    // A failed recalibration must not alter an existing correction.
    imu.set_gyro_bias({0, 0, 0.001f});
    spi.regs[0x1e] = 1;
    poll = 0;
    report = gyro_cal::run(imu, [&](uint32_t) { ++poll; });
    assert(report.result == Result::NotReady && poll + 1 == gyro_cal::kMaxPolls);
    spi.force_timeout = true;
    assert(gyro_cal::run(imu, [](uint32_t) {}).result == Result::Transport);
    spi.force_timeout = false;
    inject(100);
    assert(gyro_cal::run(imu, [](uint32_t) {}).result == Result::Frozen);
    for (unsigned fault = 0; fault < 6; ++fault) {
        poll = 0;
        inject(0);
        report = gyro_cal::run(imu, [&](uint32_t) {
            inject(++poll);
            if (fault == 0 && poll == 50) spi.set_raw_imu(0, 0, 0, 0, 0, 0);
            if (fault == 1 && poll == 600) spi.set_raw_imu(0, 0, 200, 0, 0, 4098);
            if (fault == 2 && poll >= 450) {
                spi.regs[0x26] = (poll & 1U) ? 4 : 2;
                spi.regs[0x27] = 0;  // changed rate by three counts
            }
            if (fault == 3 && poll >= 450) {
                spi.regs[0x28] = (poll & 1U) ? 31 : 29;
                spi.regs[0x29] = 0;  // changed tilt
            }
            if (fault == 4 && poll >= 50 && (poll & 1U)) spi.regs[0x22] = 16;
            if (fault == 5 && poll == 450) spi.force_timeout = true;
        });
        const auto expected = fault == 2 ? Result::Unstable :
                              fault == 5 ? Result::Transport : Result::Motion;
        assert(report.result == expected);
        assert(imu.gyro_bias().gz == 0.001f);
        spi.force_timeout = false;
    }
    // Burst transfer failure after a healthy status read must fail cleanly without touching bias.
    spi.regs[0x1e] = 3;
    spi.fail_burst = true;
    const uint32_t before_burst_fail = spi.transfer_count;
    assert(gyro_cal::run(imu, [](uint32_t) {}).result == Result::Transport);
    assert(spi.transfer_count == before_burst_fail + 2U);  // status read succeeded, burst failed
    assert(imu.gyro_bias().gz == 0.001f);
    spi.fail_burst = false;

    // Rejected-window retry: motion rejection leaves prior bias intact; next clean run commits.
    poll = 0;
    inject(0);
    report = gyro_cal::run(imu, [&](uint32_t) {
        inject(++poll);
        if (poll == 100) spi.set_raw_imu(0, 0, 500, 0, 0, 4098);
    });
    assert(report.result == Result::Motion);
    assert(imu.gyro_bias().gz == 0.001f);
    poll = 0;
    inject(0);
    report = gyro_cal::run(imu, [&](uint32_t) { inject(++poll); });
    assert(report.result == Result::Ok);
    assert(std::fabs(imu.gyro_bias().gz) < 0.000001f);

    gyro_cal::Window w;
    assert(!w.add({0, 0, 0, -9.8f, NAN, 0, 0}));
    assert(!w.add({0, 0, 0, NAN, 0, 0, 0}));
    std::printf("  [PASS] ISM330DHCX gyro calibration gates, holdout, fault & retry paths\n");
}

void test_scaling_bias_cal_and_90deg_bench_tilt() {
    MockIsmSpi spi;
    Ism330dhcx<MockIsmSpi> imu(spi);
    assert(imu.init() == BusStatus::Ok);

    // Stationary flat on bench: IMU chip Z-up reads +1g = +4098 LSB @ 0.244 mg/LSB.
    // Inject realistic +2.1 deg/s X, -1.4 deg/s Y, +0.7 deg/s Z stationary gyro zero-rate offset:
    //   2.1 dps / 0.035 dps/LSB = +60 LSB; -1.4 -> -40 LSB; +0.7 -> +20 LSB
    spi.set_raw_imu(60, -40, 20, 0, 0, 4098);

    unsigned poll{};
    spi.regs[0x1e] = 3;
    const auto fit = [&] {
        return gyro_cal::run(imu, [&](uint32_t) {
            const int n = (++poll & 1U) ? 1 : -1;
            spi.set_raw_imu(static_cast<int16_t>(60+n), static_cast<int16_t>(-40+n),
                            static_cast<int16_t>(20+n), static_cast<int16_t>(n),
                            static_cast<int16_t>(n), static_cast<int16_t>(4098+n));
        });
    };
    assert(fit().result == gyro_cal::Result::Ok);
    assert(fit().result == gyro_cal::Result::Ok);  // no double subtraction
    spi.set_raw_imu(60, -40, 20, 0, 0, 4098);
    ImuSample s{};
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
    test_cold_calibration();
    test_init_and_fault_detection();
    test_scaling_bias_cal_and_90deg_bench_tilt();
    std::printf("test_ism330dhcx: all 3 tests passed\n");
    return 0;
}