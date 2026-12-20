#include "core/mavlink_messages.hpp"
#include "core/sensor_schedule.hpp"
#include "core/sensor_health.hpp"
#include "drivers/bmp388.hpp"
#include "drivers/lis3mdl.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace navpod;
using namespace navpod::drivers;
using hal::BusStatus;

namespace {
// Synthetic signed trim. Expected values below generated with Bosch BMP3
// SensorAPI v2.0.6 parse_calib_data + double compensation, not this driver.
constexpr uint8_t trim[]{
    0x12, 0x67, 0x45, 0x49, 0xf8, 0x45, 0x21, 0xaa, 0x3e, 0xee, 4, 0x89, 0x49, 0x31, 0x0b, 0xf9, 5, 0x12, 0xf2, 0x11, 0xfb};

struct Bus {
    uint8_t addr;
    uint8_t reg[256]{};
    int calls{}, fail_at{};
    BusStatus fault{BusStatus::Timeout};

    BusStatus write_read(uint8_t a, const uint8_t* tx, std::size_t n,
                         uint8_t* rx, std::size_t len) noexcept {
        assert(a == addr && tx);
        if (++calls == fail_at) return fault;
        if (len == 0) {
            assert(!rx && n == 2);
            reg[tx[0]] = tx[1];
        } else {
            assert(rx && n == 1);
            if (a == 0x1c && len > 1) assert(tx[0] == 0xa8 && len == 6);
            std::memcpy(rx, reg + (tx[0] & 0x7f), len);
        }
        return BusStatus::Ok;
    }
};

template <class Device, class Reading>
void failures(Bus good, uint8_t id) {
    Bus bus = good;
    Device dev(bus);
    const auto init = [&] {
        if constexpr (requires { dev.init(); }) return dev.init();
        else return dev.init([](uint32_t) {});
    };
    Reading out{};
    bus.reg[id] ^= 1;
    assert(init() == BusStatus::BadDeviceId && bus.calls == 1);
    bus = good;
    assert(init() == BusStatus::Ok);
    const int steps = bus.calls;
    for (auto error : {BusStatus::Nack, BusStatus::Timeout}) {
        for (int i = 1; i <= steps + 2; ++i) {
            bus = good;
            bus.fail_at = i;
            bus.fault = error;
            if (i <= steps) {
                assert(init() == error);
                assert(dev.poll(out) == Poll::Fault && bus.calls == i);
            } else {
                assert(init() == BusStatus::Ok);
                out = {};
                assert(dev.poll(out) == Poll::Fault);
                const Reading zero{};
                assert(std::memcmp(&out, &zero, sizeof(out)) == 0);
                assert(dev.poll(out) == Poll::Fresh);
            }
        }
    }
}

void transport_diagnostics() {
    Bus b{0x1c};
    b.reg[0x0f] = 0x3d;
    RegisterBusMonitor bus(b);
    Lis3mdl mag(bus);
    assert(mag.init() == BusStatus::Ok && bus.last_error() == 0);
    MagneticReading v{};
    b.fail_at = b.calls + 1;
    b.fault = BusStatus::Nack;
    assert(mag.poll(v) == Poll::Fault && bus.last_error() == 0x9c2702U);
    assert(mag.poll(v) == Poll::Idle && bus.last_error() == 0x9c2702U);
    b.reg[0x27] = 8;
    b.fail_at = b.calls + 2;
    b.fault = BusStatus::Timeout;
    assert(mag.poll(v) == Poll::Fault && bus.last_error() == 0x9ca801U);
    assert(mag.poll(v) == Poll::Fresh && bus.last_error() == 0x9ca801U);
    b.fail_at = b.calls + 2;
    assert(mag.init() == BusStatus::Timeout && bus.last_error() == 0x1c2201U);
}

// BMP388 §3.3.4: an ACK is not proof of a mode transition. While a
// conversion finishes, a pending sleep request blocks further mode changes.
struct ConvertingBmp : Bus {
    uint32_t elapsed{}, finish_us{12480};
    bool pending{}, early_config{}, ignore_normal{};
    uint8_t ignored_register{};
    ConvertingBmp() : Bus{0x77} {
        reg[0] = 0x50;
        reg[0x1b] = 0x33;
        std::memcpy(reg + 0x31, trim, sizeof(trim));
    }
    void wait(uint32_t us) {
        elapsed += us;
        if (pending && elapsed >= finish_us) {
            pending = false;
            reg[0x1b] = 3;
        }
    }
    BusStatus write_read(uint8_t a, const uint8_t* tx, std::size_t n,
                         uint8_t* rx, std::size_t len) noexcept {
        if (!len && tx[0] == 0x1b && !(tx[1] & 0x30)) {
            pending = true;
            return BusStatus::Ok;
        }
        if (!len && pending) early_config = true;
        if (!len && tx[0] == ignored_register) return BusStatus::Ok;
        if (!len && tx[0] == 0x1b && (pending || ignore_normal)) return BusStatus::Ok;
        return Bus::write_read(a, tx, n, rx, len);
    }
};

void warm_start() {
    ConvertingBmp b;
    Bmp388 bmp(b);
    const auto wait = [&](uint32_t us) { b.wait(us); };
    assert(bmp.init(wait) == BusStatus::Ok);
    assert(b.elapsed == 15000 && !b.early_config && !b.pending && b.reg[0x1b] == 0x33);
    assert(bmp.boot_info().initial_power == 0x33 && bmp.boot_info().final_power == 0x33);
    b = ConvertingBmp{};
    b.finish_us = 16000;
    assert(bmp.init(wait) == BusStatus::Timeout && b.elapsed == 15000 && !b.early_config);
    assert(bmp.boot_info().final_power == 0xff);
    PressureReading out{};
    assert(bmp.poll(out) == Poll::Fault);
    b = ConvertingBmp{};
    b.ignore_normal = true;
    assert(bmp.init(wait) == BusStatus::ConfigMismatch && bmp.boot_info().final_power == 3);
    assert(bmp.poll(out) == Poll::Fault);
    for (uint8_t reg : {uint8_t{0x1c}, uint8_t{0x1d}}) {
        b = ConvertingBmp{};
        b.ignored_register = reg;
        assert(bmp.init(wait) == BusStatus::ConfigMismatch);
        assert(bmp.poll(out) == Poll::Fault);
    }
    for (uint8_t flag : {uint8_t{1}, uint8_t{2}, uint8_t{4}}) {
        b = ConvertingBmp{};
        b.reg[2] = flag;
        assert(bmp.init(wait) == BusStatus::DeviceError && bmp.boot_info().errors == flag);
        assert(bmp.poll(out) == Poll::Fault);
    }
}

void barometer() {
    Bus b{0x77};
    b.reg[0] = 0x50;
    Bmp388 bmp(b);
    const auto no_wait = [](uint32_t) { assert(false); };
    assert(bmp.init(no_wait) != BusStatus::Ok);
    std::memcpy(b.reg + 0x31, trim, sizeof(trim));
    b.calls = 0;
    b.reg[3] = 0x60;
    const uint8_t data[]{0x67, 0x45, 0x63, 0xcd, 0xab, 0x82};
    std::memcpy(b.reg + 4, data, 6);
    failures<Bmp388<Bus>, PressureReading>(b, 0);
    Bus active = b;
    active.reg[0x1b] = 0x33;
    failures<Bmp388<Bus>, PressureReading>(active, 0);
    assert(bmp.init(no_wait) == BusStatus::Ok);
    assert(b.reg[0x1b] == 0x33 && b.reg[0x1c] == 2 && b.reg[0x1d] == 3);
    PressureReading p{};
    b.reg[3] = 0x40;
    assert(bmp.poll(p) == Poll::Idle);
    b.reg[3] = 0x60;
    assert(bmp.poll(p) == Poll::Fresh);
    assert(std::abs(p.temp_c - 31.505390) < 0.001 && std::abs(p.pressure_pa - 102532.909920) < 0.03);
    std::memset(b.reg + 4, 0, 6);
    assert(bmp.poll(p) == Poll::Invalid && p.pressure_pa > 100000);
    BmpTrim cal;
    cal.decode(trim);
    const auto cold = cal.compensate(0x634567 + 2000000, 0x82abcd - 2600000);
    assert(std::abs(cold.temp_c + 13.838332) < 0.001 && std::abs(cold.pressure_pa - 85166.446263) < 0.03);
}

void magnetometer() {
    Bus b{0x1c};
    b.reg[0x0f] = 0x3d;
    b.reg[0x27] = 8;
    const uint8_t data[]{0xba, 0x1a, 0x46, 0xe5, 0, 0x80};
    std::memcpy(b.reg + 0x28, data, 6);
    failures<Lis3mdl<Bus>, MagneticReading>(b, 0x0f);
    Lis3mdl mag(b);
    assert(mag.init() == BusStatus::Ok);
    assert(b.reg[0x20] == 0x78 && !b.reg[0x21] && !b.reg[0x22]);
    assert(b.reg[0x23] == 12 && b.reg[0x24] == 64);
    MagneticReading v{};
    b.reg[0x27] = 7;
    assert(mag.poll(v) == Poll::Idle);
    b.reg[0x27] = 8;
    assert(mag.poll(v) == Poll::Fresh);
    assert(std::abs(v.x_ut - 100) < 0.001 && std::abs(v.y_ut + 100) < 0.001);
    assert(std::abs(v.z_ut + 3276800.0 / 6842) < 0.001);
}

void health_checks() {
    using H = SensorHealth;
    SensorWatches w(true, true);
    assert(w.diagnostic(0) == 0);
    assert(w.imu.accept(5000, 5100));
    assert(w.baro.accept(5000, 5000));
    assert(w.mag.accept(5000, 5000));
    assert(w.diagnostic(25000) == 0x111);
    assert(!w.imu.accept(5000, 25001) && !w.imu.accept(4000, 25001));
    assert(!w.imu.accept(26000, 25001) && !w.imu.accept(5001, 25002));
    assert(w.diagnostic(25001) == 0x116);
    assert(w.mag.state(130000) == H::Healthy && w.mag.state(130001) == H::Stale);
    assert(w.baro.state(205000) == H::Healthy && w.baro.state(205001) == H::Stale);
    // Recovery between reports must not hide a deadline miss.
    assert(w.mag.accept(206000, 206000) && w.imu.accept(206000, 206001));
    assert(w.diagnostic(206001) == 0x565);
    assert(w.baro.accept(207000, 207000));
    assert(w.diagnostic(207000) == 0x555);
    SensorWatches failed(false, true);
    assert(!failed.baro.accept(1, 1));
    assert(failed.diagnostic(200001) == 0x636);
    SensorWatch epoch(20, true, 0xfffffff0ULL);
    assert(epoch.state(0x100000004ULL) == H::Starting);
    assert(epoch.state(0x100000005ULL) == H::Stale);
    assert(epoch.accept(0x100000006ULL, 0x100000006ULL));
    assert(epoch.diagnostic(0x100000006ULL) == 5);
}

void wire(bool emit) {
    uint8_t buf[mav::kMaxFrameBytes]{};
    uint8_t seq = 254;
    for (const auto& update : {mav::HighresUpdate::imu({5000, 1, 2, -9, 4, 5, 6}),
                               mav::HighresUpdate::mag(15001, -25, 50, 75),
                               mav::HighresUpdate::baro(25002, 101325, -3.5f)}) {
        const auto n = mav::encode_highres(buf, sizeof(buf), seq++, 1, 191, update);
        assert(n && n <= 74);
        if (emit) std::fwrite(buf, 1, n, stdout);
    }
}
}  // namespace

int main(int argc, char** argv) {
    static_assert(sensor_slot(5000, 6499) == SensorSlot::Baro);
    static_assert(sensor_slot(5000, 6500) == SensorSlot::Missed);
    static_assert(sensor_slot(10000, 10001) == SensorSlot::None);
    static_assert(sensor_slot(15000, 15001) == SensorSlot::Mag);
    static_assert(sensor_slot(25000, 30100) == SensorSlot::Missed);
    health_checks();
    transport_diagnostics();
    warm_start();
    barometer();
    magnetometer();
    if (argc > 1 && std::strcmp(argv[1], "--health") == 0) {
        uint8_t buf[mav::kMaxFrameBytes]{};
        SensorWatches w(true, true);
        assert(w.imu.accept(5000, 5000) && w.mag.accept(5000, 5000));
        assert(w.baro.accept(5000, 5000));
        for (uint64_t us = 10000; us <= 250000; us += 5000) {
            assert(w.imu.accept(us, us));
            if (us == 45000) assert(w.baro.accept(us, us));
            if (us % 25000 == 0) assert(w.mag.accept(us, us));
        }
        const auto n = mav::encode_named_value_float(buf, sizeof(buf), 0, 1, 191, 250,
            "sens_state", static_cast<float>(w.diagnostic(250000)));
        assert(n);
        const auto written = std::fwrite(buf, 1, n, stdout);
        assert(written == n);
    } else {
        wire(argc > 1);
    }
}
