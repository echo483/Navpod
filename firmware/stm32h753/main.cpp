#include "board_h753.hpp"
#include "uart_rx.hpp"
#include "core/dead_reckoning.hpp"
#include "core/bench_sensors.hpp"
#include <optional>
#include "core/mavlink_messages.hpp"
#include "core/metrics.hpp"
#include "core/gyro_calibration.hpp"
#include "core/ring_buffer.hpp"
#include "core/spoof_detector.hpp"
#include "core/watchdog_policy.hpp"
#include "drivers/ism330dhcx.hpp"
#include "hal/bus.hpp"
#include "core/sensor_schedule.hpp"
#include "core/sensor_health.hpp"
#include "drivers/bmp388.hpp"
#include "drivers/lis3mdl.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace {

using namespace navpod;
using namespace navpod::board;

struct TimedImuPacket {
    ImuSample sample;
    uint32_t spi_bus_cycles;  // DWT bracket around CS; not a wire-time guarantee
    uint32_t isr_cpu_cycles;  // timed ISR regions, excludes publication and exception overhead
};
static_assert(std::is_trivially_copyable_v<TimedImuPacket>);

// Lock-free SPSC queues in 0-wait-state DTCMRAM crossing hardware ISRs <-> main()
SpscRingBuffer<TimedImuPacket, 64> g_imu_ring;
SpscRingBuffer<uint8_t, 512> g_uart_rx_ring;
SpscRingBuffer<uint8_t, 1024> g_uart_tx_ring;
Spi1Device g_spi1;
drivers::Ism330dhcx<Spi1Device> g_imu(g_spi1);

// 32-byte cache-line-aligned SPI1 DMA buffers in D2 SRAM1 (0x30000000, MPU Non-Cacheable).
// DMA1 cannot access CPU-private DTCMRAM (0x20000000).
alignas(32) __attribute__((section(".dma_buffer"))) uint8_t g_spi_tx_dma[32];
alignas(32) __attribute__((section(".dma_buffer"))) uint8_t g_spi_rx_dma[32];

volatile uint32_t g_isr_ticks = 0U;
volatile uint64_t g_epoch_us = 0U;  // TIM2 update timestamp, single writer
volatile uint32_t g_ring_hwm = 0U;  // DMA completion is the only writer
volatile uint32_t g_tim2_kick_cycles = 0U;
volatile uint32_t g_spi_errors = 0U;
volatile uint32_t g_dma_errors = 0U;
volatile stm32h7::RxFaults g_rx_faults{};
volatile uint32_t g_rx_peak{};  // ISR publishes; foreground exchanges under PRIMASK.

// No assumed mounting rotation or iron calibration. Populate only after a
// mounted-pod calibration; raw chip-axis telemetry remains independent.
constexpr std::optional<MagCalibration> kMagCalibration = std::nullopt;

// Foreground only, interrupts enabled. Retry if TIM2 rolled while reading
// the 64-bit epoch or if its update is still pending. CNT advances in WFI.
[[nodiscard]] uint64_t timer_now_us() noexcept {
    auto* t = stm32h7::tim2();
    uint64_t epoch;
    uint32_t phase;
    do {
        epoch = g_epoch_us;
        phase = t->CNT;
    } while ((t->SR & 1U) != 0U || epoch != g_epoch_us);
    return epoch + phase;
}

// Non-blocking USART3 TX enqueue: pushes into lock-free SPSC ring and arms TXEIE atomically.
inline void usart3_write_async(const uint8_t* data, std::size_t len) noexcept {
    if (!g_uart_tx_ring.try_push_all({data, len})) {
        return;  // tx_ovr counts rejected frames, never partial writes
    }
    auto* u = navpod::stm32h7::usart3();
    asm volatile("cpsid i" ::: "memory");
    u->CR1 |= (1U << 7U);  // TXEIE / TXFNFIE: ISR drains ring into 16-byte hardware FIFO
    asm volatile("cpsie i" ::: "memory");
}

uint8_t g_mav_seq = 0U;
uint8_t g_tx_buf[mav::kMaxFrameBytes]{};
TxLinkStats g_tx_stats{};

inline void send_heartbeat() noexcept {
    const mav::MsgHeartbeat hb{
        0U,
        mav::kMavTypeOnboardController,
        mav::kMavAutopilotInvalid,
        0U,
        mav::kMavStateActive,
        mav::kMavlinkVersion,
    };
    const std::size_t n = mav::encode_heartbeat(
        g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U, hb, &g_tx_stats);
    if (n > 0U) {
        usart3_write_async(g_tx_buf, n);
    }
}

template <std::size_t N>
inline void send_statustext(uint8_t severity, const char (&text)[N]) noexcept {
    uint8_t payload[54]{};
    payload[0] = severity;
    for (std::size_t i = 0U; i < N && i < 50U && text[i] != '\0'; ++i) {
        payload[1U + i] = static_cast<uint8_t>(text[i]);
    }
    const std::size_t n = mav::encode_frame(
        g_tx_buf, sizeof(g_tx_buf), mav::kMsgStatusText, g_mav_seq++, 1U, 191U,
        payload, 54U, &g_tx_stats);
    if (n > 0U) {
        usart3_write_async(g_tx_buf, n);
    }
}

inline void send_named_float(uint32_t boot_ms, const char* name, float value) noexcept {
    const std::size_t n = mav::encode_named_value_float(
        g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U, boot_ms, name, value, &g_tx_stats);
    if (n > 0U) {
        usart3_write_async(g_tx_buf, n);
    }
}

void send_sensor(const mav::HighresUpdate& update) noexcept {
    const auto n = mav::encode_highres(g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U,
                                       update, &g_tx_stats);
    if (n) usart3_write_async(g_tx_buf, n);
}

// Snapshot at 2 Hz, then enqueue one metric every 10 ms nominally. Preserve the
// original report timestamp and leave UART capacity for sensor and command traffic.
struct MetricReport {
    struct Entry { const char* name; float value; };
    static constexpr unsigned kCapacity = 45;
    static constexpr unsigned kSpacing = 2;
    static_assert(kCapacity * kSpacing < 100U);
    Entry entries[kCapacity]{};
    unsigned next{kCapacity};
    uint32_t stamp{}, last_tick{};

    // Array extent is deduced from the actual list. Adding a diagnostic must
    // never silently drop a counter or exceed the 500 ms pacing window.
    template <std::size_t N>
    void snapshot(uint32_t ms, const Entry (&values)[N]) noexcept {
        static_assert(N == kCapacity);
        for (unsigned i = 0; i < N; ++i) entries[i] = values[i];
        stamp = ms;
        next = 0;
    }
    void service(uint32_t tick) noexcept {
        if (next == kCapacity || tick - last_tick < kSpacing) return;
        last_tick = tick;
        const auto& e = entries[next++];
        send_named_float(stamp, e.name, e.value);
    }
};

inline void send_ekf_source_set(uint8_t src_1_to_3, uint8_t confirmation = 0U) noexcept {
    const std::size_t n = mav::encode_set_ekf_source_set(
        g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U, 1U, 1U, src_1_to_3, confirmation, &g_tx_stats);
    if (n > 0U) {
        usart3_write_async(g_tx_buf, n);
    }
}

inline char hex_digit(uint8_t nibble) noexcept {
    return (nibble < 10U) ? static_cast<char>('0' + nibble) : static_cast<char>('A' + (nibble - 10U));
}

}  // namespace

// 200 Hz Hardware Timer ISR (NVIC prio 2): kicks non-blocking SPI1 DMA and exits in ~2-3 us.
extern "C" void TIM2_IRQHandler() {
    const uint32_t c0 = dwt_cycles();
    auto* t = navpod::stm32h7::tim2();
    if ((t->SR & 1U) == 0U) {
        return;
    }
    t->SR = 0U;

    g_isr_ticks = g_isr_ticks + 1U;
    g_epoch_us = g_epoch_us + kImuPeriodUs;

    // Abort if a previous DMA transfer never completed within the 5 ms period
    if (g_spi1.dma_busy()) {
        g_dma_errors = g_dma_errors + 1U;
        g_spi_errors = g_spi_errors + 1U;
        if (!g_spi1.abort_dma()) {
            return;  // next tick retries shutdown before touching stream configuration
        }
    }

    if (!g_spi1.start_dma_transfer(g_spi_tx_dma, g_spi_rx_dma,
                                   drivers::Ism330dhcx<Spi1Device>::kBurstBytes)) {
        g_spi_errors = g_spi_errors + 1U;
    }
    g_tim2_kick_cycles = static_cast<uint32_t>(dwt_cycles() - c0);
}

// DMA1 Stream 0 ISR (IRQ 11, NVIC prio 2): RX complete or DMA error.
// Same NVIC priority as TIM2 -> hardware-guaranteed mutual exclusion without disabling IRQs.
extern "C" void DMA1_Stream0_IRQHandler() {
    const uint32_t c0 = dwt_cycles();
    TimedImuPacket pkt{};
    const auto result = g_spi1.finish_dma_transfer(pkt.spi_bus_cycles);
    if (result == Spi1Device::Completion::Ignored) {
        return;
    }
    if (result == Spi1Device::Completion::Error) {
        g_dma_errors = g_dma_errors + 1U;
        g_spi_errors = g_spi_errors + 1U;
        return;
    }
    g_imu.decode_burst(g_spi_rx_dma, g_epoch_us, pkt.sample);
    const uint32_t done_cycles = static_cast<uint32_t>(dwt_cycles() - c0);
    pkt.isr_cpu_cycles = g_tim2_kick_cycles + done_cycles;
    if (g_imu_ring.push(pkt)) {
        // Main cannot pop until this ISR returns.
        const auto depth = static_cast<uint32_t>(g_imu_ring.size());
        if (depth > g_ring_hwm) {
            g_ring_hwm = depth;
        }
    }
}

// USART3 ISR (IRQ 39): full-duplex lock-free RX + TX feeding the 16-byte hardware FIFOs.
extern "C" void USART3_IRQHandler() {
    auto* u = navpod::stm32h7::usart3();
    navpod::stm32h7::drain_rx(*u, g_rx_faults, g_isr_ticks, [](uint8_t b) {
        const auto depth = static_cast<uint32_t>(g_uart_rx_ring.push_depth(b));
        if (depth > g_rx_peak) g_rx_peak = depth;
    });
    if ((u->CR1 & (1U << 7U)) != 0U) {  // TXEIE / TXFNFIE armed
        while ((u->ISR & (1U << 7U)) != 0U) {  // TXE / TXFNF (16-byte hardware FIFO)
            uint8_t tx_b = 0U;
            if (g_uart_tx_ring.pop(tx_b)) {
                u->TDR = tx_b;
            } else {
                u->CR1 &= ~(1U << 7U);  // ring empty -> disarm TXEIE
                break;
            }
        }
    }
}

extern "C" void navpod_main() {
    const uint8_t reset_cause = watchdog::decode_rcc_rsr(read_and_clear_rcc_rsr());
    dwt_init();
    clocks_and_leds_init();
    usart3_init();
    usart3_enable_rx_irq();  // full-duplex IRQ active before boot banners
    g_spi1.init();

    delay_ms(50U);
    send_heartbeat();
    send_statustext(6U, "NAVPOD H753ZIT6 BOOT (64MHz, I+D-Cache, SPI1 DMA)");
    if ((reset_cause & watchdog::kResetIwdg1) != 0U) {
        send_statustext(3U, "NAVPOD: RESET CAUSE=IWDG1");
    } else if ((reset_cause & watchdog::kResetPor) != 0U) {
        send_statustext(6U, "NAVPOD: RESET CAUSE=POR");
    } else if ((reset_cause & watchdog::kResetPin) != 0U) {
        send_statustext(6U, "NAVPOD: RESET CAUSE=PIN");
    }

    // 1. Probe & configure ISM330DHCX over SPI1 (retry every 500 ms until sensor responds 0x6B)
    uint8_t who_am_i = 0U;
    for (;;) {
        const hal::BusStatus st = g_imu.init(&who_am_i);
        if (st == hal::BusStatus::Ok) {
            break;
        }
        led_red(true);
        led_yellow_toggle();
        const uint32_t sr = g_spi1.last_sr();
        char msg[] = "NAVPOD SPI1 WAIT: ID=0x00 ST=0 SR=0000 (need 6B)";
        msg[23] = hex_digit(static_cast<uint8_t>((who_am_i >> 4U) & 0x0FU));
        msg[24] = hex_digit(static_cast<uint8_t>(who_am_i & 0x0FU));
        msg[29] = hex_digit(static_cast<uint8_t>(st) & 0x0FU);
        msg[34] = hex_digit(static_cast<uint8_t>((sr >> 12U) & 0x0FU));
        msg[35] = hex_digit(static_cast<uint8_t>((sr >> 8U) & 0x0FU));
        msg[36] = hex_digit(static_cast<uint8_t>((sr >> 4U) & 0x0FU));
        msg[37] = hex_digit(static_cast<uint8_t>(sr & 0x0FU));
        send_heartbeat();
        send_statustext(4U, msg);
        delay_ms(500U);
    }

    led_red(false);
    led_yellow(true);
    send_statustext(6U, "NAVPOD: HOLD STILL - GYRO FIT + CHECK");

    // No TIM2, DMA or estimator input until a separate window validates bias.
    gyro_cal::Report cal{};
    uint32_t retries = 0;
    for (;;) {
        cal = gyro_cal::run(g_imu, delay_us);
        if (cal.result == gyro_cal::Result::Ok) break;
        led_red(true);
        send_named_float(0, "gc_fail", static_cast<float>(cal.result));
        if (++retries == 3U) {
            for (;;) {
                send_statustext(3U, "NAVPOD: GYRO CAL FAILED - HOLD STILL AND RESET");
                send_named_float(0, "gc_fail", static_cast<float>(cal.result));
                led_yellow_toggle();
                delay_ms(1000U);
            }
        }
        send_statustext(4U, "NAVPOD: GYRO CAL REJECTED - RETRY");
        delay_ms(500U);
    }
    led_red(false);
    const auto bias = g_imu.gyro_bias();
    // One rotating boot diagnostic per snapshot; rates in FRD deg/s.
    const MetricReport::Entry calibration[] = {
        {"gc_bx", bias.gx / gyro_cal::kRad},
        {"gc_by", bias.gy / gyro_cal::kRad},
        {"gc_bz", bias.gz / gyro_cal::kRad},
        {"gc_check", cal.max_residual / gyro_cal::kRad},
        {"gc_rz", cal.residual_z / gyro_cal::kRad},
        {"gc_oldz", cal.shadow_z / gyro_cal::kRad},
        {"gc_peakz", cal.peak_start_z / gyro_cal::kRad},
        {"gc_ready", static_cast<float>(cal.first_ready)},
        {"gc_skip", static_cast<float>(cal.skipped)},
        {"gc_retry", static_cast<float>(retries)},
        {"rst_cause", static_cast<float>(reset_cause)},
    };
    unsigned cal_index = 0;
    led_yellow(false);
    led_green(true);

    // Prepare constant 13-byte IMU burst command in RAM_D2 and arm DMA1 + DMAMUX1
    g_spi_tx_dma[0] = drivers::Ism330dhcx<Spi1Device>::kBurstCmd;
    for (std::size_t i = 1U; i < drivers::Ism330dhcx<Spi1Device>::kBurstBytes; ++i) {
        g_spi_tx_dma[i] = 0x00U;
    }
    while (!g_spi1.init_dma()) {
        send_statustext(3U, "NAVPOD: DMA NOT IDLE - RETRY");
        delay_ms(500U);
    }
    send_statustext(6U, "NAVPOD: CAL DONE - TIM2 200Hz SENSOR V3.6");

    // 3. Foreground owns the parser and estimator; interrupts only publish inputs.
    DeadReckoning dr;
    RelativeHeight height;
    BaroSample baro{};
    uint32_t mag_updates{}, skipped_slots{};
    SpoofDetector spoof;
    RxDrain drain{};
    mav::Parser rx_parser;
    mav::Frame rx_frame{};
    GpsSample latest_gps{};
    FlowSample latest_flow{};
    bool have_gps = false;
    bool have_flow = false;
    bool have_new_gps = false;
    bool have_new_flow = false;
    float ap_yaw_rad = 0.0f;  // autopilot heading for body-frame flow -> NED rotation

    EwState prev_ew = EwState::Nominal;
    uint8_t desired_src = 0U;        // 0=none, 1=SRC1(GPS), 2=SRC2(Flow/DR)
    bool src_acked = true;
    uint8_t cmd_confirm = 0U;

    StageMetrics m_spi{};
    StageMetrics m_isr{};
    StageMetrics m_dr{};
    StageMetrics m_spoof{};
    StageMetrics m_enc{};
    StageMetrics m_e2e{};
    ReleaseTiming release{};
    uint32_t last_report = 0U;
    uint32_t sample_count = 0U;

    I2c1Bus i2c1{};
    const bool bus_clear = i2c1.init();
    drivers::RegisterBusMonitor sensors(i2c1);
    drivers::Bmp388 bmp(sensors);
    drivers::Lis3mdl mag(sensors);
    const auto bmp_init = bmp.init(delay_us);
    const auto boot = bmp.boot_info();
    const uint32_t bmp_boot = (uint32_t{boot.initial_power} << 16) |
                              (uint32_t{boot.final_power} << 8) | boot.errors;
    const auto mag_init = mag.init();
    uint32_t bmp_count{}, mag_count{}, sensor_errors{}, sensor_max_us{};
    SensorWatches health(bmp_init == hal::BusStatus::Ok, mag_init == hal::BusStatus::Ok);
    MetricReport metrics{};
    watchdog::WatchdogPolicy wdg_policy{0U};

    // Arm hardware IWDG1 (500 ms nominal) only when entering the 200 Hz runtime loop.
    constexpr auto kWdgCfg = watchdog::iwdg_config_lsi32k(watchdog::kTimeoutMs);
    const bool wdg_armed = iwdg1_start(kWdgCfg.prescaler_reg, kWdgCfg.reload_reg);
    if (!wdg_armed) {
        send_statustext(3U, "NAVPOD: IWDG1 INIT TIMEOUT");
    }
    tim2_start_200hz();

    while (true) {
        // 3a. Drain USART3 RX ring (raw GPS_RAW_INT, body-frame OPTICAL_FLOW, ATTITUDE, COMMAND_ACK)
        uint8_t rx_byte = 0U;
        // Bound work per pass even if the ISR keeps refilling the RX ring.
        const uint32_t drain_start = dwt_cycles();
        unsigned consumed = 0U;
        for (; consumed < RxDrain::budget && g_uart_rx_ring.pop(rx_byte); ++consumed) {
            if (!rx_parser.parse_byte(rx_byte, rx_frame)) {
                continue;
            }
            // Filter strictly to autopilot (sys=1, comp=1)
            if (rx_frame.sysid != 1U || rx_frame.compid != 1U) {
                continue;
            }
            const uint64_t now_us = timer_now_us();

            if (rx_frame.msgid == mav::kMsgAttitude) {
                mav::MsgAttitude ap_att{};
                if (mav::decode_attitude(rx_frame, ap_att) && std::isfinite(ap_att.yaw)) {
                    ap_yaw_rad = ap_att.yaw;
                }
            } else if (rx_frame.msgid == mav::kMsgCommandAck) {
                mav::MsgCommandAck ack{};
                if (mav::decode_command_ack(rx_frame, ack) &&
                    ack.command == mav::kCmdSetEkfSourceSet &&
                    ack.result == 0U && desired_src != 0U) {
                    src_acked = true;
                }
            } else if (rx_frame.msgid == mav::kMsgGpsRawInt) {
                // Consume ONLY raw GPS receiver data (never fused GLOBAL_POSITION_INT!)
                mav::MsgGpsRawInt raw{};
                if (mav::decode_gps_raw_int(rx_frame, raw)) {
                    latest_gps.fix_type = raw.fix_type;
                    latest_gps.hdop = static_cast<float>(raw.eph) * 0.01f;
                    if (raw.fix_type >= 3U && raw.vel != 0xFFFFU && raw.cog != 0xFFFFU) {
                        const float spd = static_cast<float>(raw.vel) * 0.01f;
                        const float cog_rad = static_cast<float>(raw.cog) * (0.01f * 0.0174532925f);
                        latest_gps.vx_mps = spd * std::cos(cog_rad);
                        latest_gps.vy_mps = spd * std::sin(cog_rad);
                        latest_gps.timestamp_us = now_us;
                        have_gps = true;
                        have_new_gps = true;
                    } else if (raw.fix_type < 3U && have_gps) {
                        have_new_gps = true;  // allow fix-loss detection once armed/locked
                    }
                }
            } else if (rx_frame.msgid == mav::kMsgOpticalFlow) {
                // Rotate sensor/body-frame optical flow into NED using autopilot yaw
                mav::MsgOpticalFlow of{};
                if (mav::decode_optical_flow(rx_frame, of)) {
                    const float cy = std::cos(ap_yaw_rad);
                    const float sy = std::sin(ap_yaw_rad);
                    latest_flow.timestamp_us = now_us;
                    latest_flow.vx_mps = of.flow_comp_m_x * cy - of.flow_comp_m_y * sy;
                    latest_flow.vy_mps = of.flow_comp_m_x * sy + of.flow_comp_m_y * cy;
                    latest_flow.range_m = of.ground_distance;
                    latest_flow.quality = of.quality;
                    have_flow = true;
                    have_new_flow = true;
                }
            }

            // Evaluate detector once per synchronized (new GPS + fresh Flow) pair
            if (have_gps && have_flow && (have_new_gps && have_new_flow)) {
                have_new_gps = false;
                have_new_flow = false;
                const uint32_t sp_c0 = dwt_cycles();
                const EwTelemetry ew = spoof.update(latest_gps, latest_flow, now_us);
                m_spoof.record_ns(cycles_to_ns(static_cast<uint32_t>(dwt_cycles() - sp_c0)));

                if (ew.state != prev_ew) {
                    if (ew.state == EwState::GpsDenied) {
                        led_red(true);
                        desired_src = 2U;
                        src_acked = false;
                        cmd_confirm = 0U;
                        send_ekf_source_set(desired_src, cmd_confirm);
                        send_statustext(2U, "NAVPOD EW: GPS SPOOF! CMD EKF3->SRC2 (FLOW)");
                    } else if (prev_ew == EwState::GpsDenied && ew.state == EwState::Nominal) {
                        led_red(false);
                        desired_src = 1U;
                        src_acked = false;
                        cmd_confirm = 0U;
                        send_ekf_source_set(desired_src, cmd_confirm);
                        send_statustext(6U, "NAVPOD EW: GPS RECOVERED! CMD EKF3->SRC1");
                    }
                    prev_ew = ew.state;
                }
            }
        }

        if (consumed) drain.record(consumed, drain_start, dwt_cycles());

        // A failed acquisition produces no packet. Still service the 2 Hz report.
        const uint32_t tick = g_isr_ticks;
        const uint32_t boot_ms = tick * (kImuPeriodUs / 1000U);
        metrics.service(tick);
        // Avoid starting a telemetry burst in the middle of a healthy DMA transfer.
        // After one extra period, report even if every transfer is stalling.
        const auto age = tick - last_report;
        const bool report = age > 100U || (age == 100U && !g_spi1.dma_busy());
        TimedImuPacket pkt{};
        if (g_imu_ring.pop(pkt) && DeadReckoning::is_finite_imu(pkt.sample) &&
            health.imu.accept(pkt.sample.timestamp_us, timer_now_us())) {
            const uint32_t e2e_c0 = dwt_cycles();
            m_spi.record_ns(cycles_to_ns(pkt.spi_bus_cycles));
            m_isr.record_ns(cycles_to_ns(pkt.isr_cpu_cycles));

            const uint32_t dr_c0 = dwt_cycles();
            dr.update_imu(pkt.sample);
            const uint32_t dr_done = dwt_cycles();
            release.record(pkt.sample.timestamp_us, timer_now_us(), kImuPeriodUs);
            m_dr.record_ns(cycles_to_ns(dr_done - dr_c0));

            // 20 Hz at the nominal 200 Hz sample rate.
            if (++sample_count % 10U == 0U) {
                const auto& att = dr.estimate().attitude;
                const mav::MsgAttitude att_msg{
                    boot_ms,
                    att.roll,
                    att.pitch,
                    att.yaw,
                    pkt.sample.gx,
                    pkt.sample.gy,
                    pkt.sample.gz,
                };
                const uint32_t enc_c0 = dwt_cycles();
                const std::size_t n = mav::encode_attitude(
                    g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U, att_msg, &g_tx_stats);
                m_enc.record_ns(cycles_to_ns(static_cast<uint32_t>(dwt_cycles() - enc_c0)));
                if (n > 0U) {
                    usart3_write_async(g_tx_buf, n);
                }
            }
            m_e2e.record_ns(cycles_to_ns(dwt_cycles() - e2e_c0));

            // Preserve the legacy timing bracket. Slow sensors never run in an ISR.
            if (sample_count % 10U == 0U) send_sensor(mav::HighresUpdate::imu(pkt.sample));
            const auto start_us = timer_now_us();
            const auto slot = sensor_slot(pkt.sample.timestamp_us, start_us);
            if (slot == SensorSlot::Missed) ++skipped_slots;
            auto result = drivers::Poll::Idle;
            if (slot == SensorSlot::Baro && bmp_init == hal::BusStatus::Ok) {
                drivers::PressureReading p{};
                result = bmp.poll(p);
                if (result == drivers::Poll::Fresh) {
                    const auto us = timer_now_us();
                    if (health.baro.accept(us, us)) {
                        ++bmp_count;
                        if (height.update(us, p.pressure_pa, p.temp_c, baro)) dr.update_baro(baro);
                        send_sensor(mav::HighresUpdate::baro(us, p.pressure_pa, p.temp_c));
                    }
                }
            } else if (slot == SensorSlot::Mag && mag_init == hal::BusStatus::Ok) {
                drivers::MagneticReading v{};
                result = mag.poll(v);
                if (result == drivers::Poll::Fresh) {
                    const auto us = timer_now_us();
                    if (health.mag.accept(us, us)) {
                        ++mag_count;
                        MagSample field{};
                        if (kMagCalibration && kMagCalibration->apply(us, v.x_ut, v.y_ut, v.z_ut, field)) {
                            dr.update_mag(field);
                            ++mag_updates;
                        }
                        send_sensor(mav::HighresUpdate::mag(us, v.x_ut, v.y_ut, v.z_ut));
                    }
                }
            }
            if (result == drivers::Poll::Fault || result == drivers::Poll::Invalid) ++sensor_errors;
            if (slot == SensorSlot::Baro || slot == SensorSlot::Mag) {
                const auto elapsed = static_cast<uint32_t>(timer_now_us() - start_us);
                if (elapsed > sensor_max_us) sensor_max_us = elapsed;
            }
            if (wdg_armed) {
                const auto wdg_now = timer_now_us();
                if (wdg_policy.evaluate(wdg_now, sample_count,
                                        health.imu.state(wdg_now),
                                        health.baro.state(wdg_now),
                                        health.mag.state(wdg_now)) == watchdog::Decision::Kick) {
                    iwdg1_kick();
                }
            }
        } else if (!report) {
            asm volatile("cpsid i" ::: "memory");
            if (g_imu_ring.empty() && g_uart_rx_ring.empty()) {
                asm volatile("wfi" ::: "memory");
            }
            asm volatile("cpsie i" ::: "memory");
            continue;
        }

        if (report) {
            last_report = tick - age % 100U;  // skip missed reports, never burst to catch up
            led_green_toggle();
            if (!src_acked && desired_src != 0U) {
                if (cmd_confirm < 255U) {
                    ++cmd_confirm;
                }
                send_ekf_source_set(desired_src, cmd_confirm);
            }
            send_heartbeat();
            const auto report_us = timer_now_us();
            // Snapshot RX counters; never block the higher priority USART ISR
            // on a pending TIM2 update or do float conversions while masked.
            asm volatile("cpsid i" ::: "memory");
            const stm32h7::RxFaults rx{g_rx_faults.count, g_rx_faults.flags,
                                       g_rx_faults.first_tick, g_rx_faults.last_tick};
            const uint32_t peak = g_rx_peak;
            g_rx_peak = 0U;
            asm volatile("cpsie i" ::: "memory");
            metrics.snapshot(boot_ms, {
                calibration[cal_index],
                {"sens_state", static_cast<float>(health.diagnostic(report_us))},
                {"bmp_boot", static_cast<float>(bmp_boot)},
                {"spi_avg_us", static_cast<float>(m_spi.mean_ns()) * 1.0e-3f},
                {"isr_avg_us", static_cast<float>(m_isr.mean_ns()) * 1.0e-3f},
                {"isr_max_us", static_cast<float>(m_isr.max_ns) * 1.0e-3f},
                {"dr_avg_us",  static_cast<float>(m_dr.mean_ns()) * 1.0e-3f},
                {"dr_p99_us",  static_cast<float>(m_dr.percentile_upper_ns(99U)) * 1.0e-3f},
                {"dr_wcet_us", static_cast<float>(m_dr.max_ns) * 1.0e-3f},
                {"enc_max_us", static_cast<float>(m_enc.max_ns) * 1.0e-3f},
                {"tim_dr_us", static_cast<float>(release.max_us)},
                {"dr_late", static_cast<float>(release.late)},
                // Legacy consumer-only duration retained for old capture comparisons.
                {"e2e_max_us", static_cast<float>(m_e2e.max_ns) * 1.0e-3f},
                {"ring_ovr",   static_cast<float>(g_imu_ring.overruns())},
                {"ring_hwm",   static_cast<float>(g_ring_hwm)},
                {"rx_ovr",     static_cast<float>(g_uart_rx_ring.overruns())},
                {"tx_ovr",     static_cast<float>(g_uart_tx_ring.overruns())},
                {"uart_err",   static_cast<float>(rx.count)},
                {"spi_err",    static_cast<float>(g_spi_errors)},
                {"dma_err",    static_cast<float>(g_dma_errors)},
                {"ew_nis",     spoof.last_nis()},
                {"ew_state",   static_cast<float>(static_cast<uint8_t>(spoof.state()))},
                {"spoof_us",   static_cast<float>(m_spoof.max_ns) * 1.0e-3f},
                {"rx_frames",  static_cast<float>(rx_parser.stats().rx_frames)},
                {"uart_flags", static_cast<float>(rx.flags)},
                {"sens_skip", static_cast<float>(skipped_slots)},
                {"rel_alt_m", height.fresh(report_us) ? baro.altitude_m : NAN},
                {"mag_used", static_cast<float>(mag_updates)},
                {"bus_clear", bus_clear ? 1.0f : 0.0f},
                {"bmp_init", static_cast<float>(bmp_init)},
                {"mag_init", static_cast<float>(mag_init)},
                {"bmp_n", static_cast<float>(bmp_count)},
                {"mag_n", static_cast<float>(mag_count)},
                {"sens_err", static_cast<float>(sensor_errors)},
                {"sens_max", static_cast<float>(sensor_max_us)},
                {"i2c_last", static_cast<float>(sensors.last_error())},
                {"ue_first",   static_cast<float>(rx.first_tick)},
                {"ue_last",    static_cast<float>(rx.last_tick)},
                {"rx_hwm",    static_cast<float>(peak)},
                {"rx_max_us", static_cast<float>(drain.peak_cycles) * (1.0e6f / kSysClkHz)},
                {"rx_cpb",    drain.cycles_per_byte()},
                {"rx_n",      static_cast<float>(drain.bytes)},
                {"rx_budget", static_cast<float>(drain.budget_hits)},
                {"rx_resync", static_cast<float>(rx_parser.stats().resync_frames)},
                {"wdg_kicks", static_cast<float>(wdg_policy.kicks())},
            });
            drain.close_window();
            if (++cal_index == std::size(calibration)) cal_index = 0;
        }
    }
}
