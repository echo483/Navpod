#include "board_h753.hpp"
#include "core/dead_reckoning.hpp"
#include "core/mavlink_messages.hpp"
#include "core/metrics.hpp"
#include "core/ring_buffer.hpp"
#include "drivers/ism330dhcx.hpp"

#include <cstdint>
#include <cstring>

namespace {

using namespace navpod;
using namespace navpod::board;

struct TimedImuPacket {
    ImuSample sample;
    uint32_t spi_cycles;
    uint8_t bus_ok;
};
static_assert(std::is_trivially_copyable_v<TimedImuPacket>);

// Lock-free SPSC queue crossing TIM2_IRQHandler (producer) -> main() (consumer)
SpscRingBuffer<TimedImuPacket, 64> g_imu_ring;
Spi1Device g_spi1;
drivers::Ism330dhcx<Spi1Device> g_imu(g_spi1);

volatile uint32_t g_isr_ticks = 0U;
volatile uint32_t g_spi_errors = 0U;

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
        usart3_write(g_tx_buf, n);
    }
}

inline void send_statustext(uint8_t severity, const char* text) noexcept {
    uint8_t payload[54]{};
    payload[0] = severity;
    for (std::size_t i = 0U; i < 50U && text[i] != '\0'; ++i) {
        payload[1U + i] = static_cast<uint8_t>(text[i]);
    }
    const std::size_t n = mav::encode_frame(
        g_tx_buf, sizeof(g_tx_buf), mav::kMsgStatusText, g_mav_seq++, 1U, 191U,
        payload, 54U, &g_tx_stats);
    if (n > 0U) {
        usart3_write(g_tx_buf, n);
    }
}

inline void send_named_float(uint32_t boot_ms, const char* name, float value) noexcept {
    const std::size_t n = mav::encode_named_value_float(
        g_tx_buf, sizeof(g_tx_buf), g_mav_seq++, 1U, 191U, boot_ms, name, value, &g_tx_stats);
    if (n > 0U) {
        usart3_write(g_tx_buf, n);
    }
}

inline char hex_digit(uint8_t nibble) noexcept {
    return (nibble < 10U) ? static_cast<char>('0' + nibble) : static_cast<char>('A' + (nibble - 10U));
}

}  // namespace

// 200 Hz Hardware Timer ISR: reads ISM330DHCX over SPI1 and pushes lock-free to SpscRingBuffer.
extern "C" void TIM2_IRQHandler() {
    auto* t = navpod::stm32h7::tim2();
    if ((t->SR & 1U) == 0U) {
        return;
    }
    t->SR = 0U;

    const uint32_t tick = g_isr_ticks + 1U;
    g_isr_ticks = tick;
    const uint64_t t_us = static_cast<uint64_t>(tick) * 5000ULL;

    TimedImuPacket pkt{};
    const uint32_t c0 = dwt_cycles();
    const hal::BusStatus st = g_imu.read_sample(t_us, pkt.sample);
    pkt.spi_cycles = static_cast<uint32_t>(dwt_cycles() - c0);
    pkt.bus_ok = (st == hal::BusStatus::Ok) ? 1U : 0U;

    if (st != hal::BusStatus::Ok) {
        g_spi_errors = g_spi_errors + 1U;
    }
    (void)g_imu_ring.push(pkt);
}

extern "C" void navpod_main() {
    dwt_init();
    clocks_and_leds_init();
    usart3_init();
    g_spi1.init();

    delay_ms(50U);
    send_heartbeat();
    send_statustext(6U, "NAVPOD H753ZIT6 BOOT (64MHz HSI, SPI1 2MHz)");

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
    send_statustext(6U, "NAVPOD: ISM330DHCX OK (0x6B) - CAL GYRO 2S");

    // 2. Stationary gyro-bias calibration (400 samples @ 5 ms = 2.0 s)
    g_imu.begin_gyro_cal();
    for (uint32_t i = 0U; i < 400U; ++i) {
        ImuSample s{};
        if (g_imu.read_sample(static_cast<uint64_t>(i + 1U) * 5000ULL, s) == hal::BusStatus::Ok) {
            g_imu.add_gyro_cal_sample(s);
        }
        delay_ms(5U);
    }
    g_imu.finish_gyro_cal();
    led_yellow(false);
    led_green(true);
    send_statustext(6U, "NAVPOD: CAL DONE - TIM2 200Hz LIVE");

    // 3. Start 200 Hz hardware timer ISR and drain lock-free SPSC ring in main()
    DeadReckoning dr;
    StageMetrics m_spi{};
    StageMetrics m_dr{};
    StageMetrics m_enc{};
    StageMetrics m_e2e{};
    uint32_t ring_hwm = 0U;
    uint32_t sample_count = 0U;

    tim2_start_200hz();

    while (true) {
        TimedImuPacket pkt{};
        if (!g_imu_ring.pop(pkt)) {
            asm volatile("wfi");
            continue;
        }

        const uint32_t e2e_c0 = dwt_cycles();
        const uint32_t depth = static_cast<uint32_t>(g_imu_ring.size());
        if (depth > ring_hwm) {
            ring_hwm = depth;
        }

        m_spi.record_ns(cycles_to_ns(pkt.spi_cycles));

        if (pkt.bus_ok != 0U) {
            const uint32_t dr_c0 = dwt_cycles();
            dr.update_imu(pkt.sample);
            m_dr.record_ns(cycles_to_ns(static_cast<uint32_t>(dwt_cycles() - dr_c0)));
        }

        ++sample_count;
        const uint32_t boot_ms = sample_count * 5U;

        // 20 Hz MAVLink v2 ATTITUDE telemetry over USART3 ST-Link VCP
        if ((sample_count % 10U) == 0U) {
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
                usart3_write(g_tx_buf, n);
            }
        }

        m_e2e.record_ns(cycles_to_ns(static_cast<uint32_t>(dwt_cycles() - e2e_c0)));

        // 2 Hz HEARTBEAT + on-target Cortex-M7 DWT->CYCCNT observability telemetry
        if ((sample_count % 100U) == 0U) {
            led_green_toggle();
            send_heartbeat();
            send_named_float(boot_ms, "spi_avg_us", static_cast<float>(m_spi.mean_ns()) * 1.0e-3f);
            send_named_float(boot_ms, "spi_max_us", static_cast<float>(m_spi.max_ns) * 1.0e-3f);
            send_named_float(boot_ms, "dr_avg_us",  static_cast<float>(m_dr.mean_ns()) * 1.0e-3f);
            send_named_float(boot_ms, "dr_p99_us",  static_cast<float>(m_dr.percentile_upper_ns(99U)) * 1.0e-3f);
            send_named_float(boot_ms, "dr_wcet_us", static_cast<float>(m_dr.max_ns) * 1.0e-3f);
            send_named_float(boot_ms, "enc_max_us", static_cast<float>(m_enc.max_ns) * 1.0e-3f);
            send_named_float(boot_ms, "ring_ovr",   static_cast<float>(g_imu_ring.overruns()));
            send_named_float(boot_ms, "ring_hwm",   static_cast<float>(ring_hwm));
        }
    }
}
