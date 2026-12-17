#pragma once

#include "hal/bus.hpp"
#include "stm32h753_regs.hpp"

#include <cstddef>
#include <cstdint>

namespace navpod::board {

// NUCLEO-H753ZI (MB1364) Bare-Metal Board Support Package (64 MHz HSI reset clock).
// Booting on 64 MHz HSI keeps peripheral bring-up deterministic and immune to VOS0/LDO-SMPS
// power-rail lockups while giving exact 15.625 ns DWT cycle resolution and clean 2.0 MHz SPI1.
inline constexpr uint32_t kSysClkHz = 64'000'000U;
inline constexpr uint32_t kUsart3Baud = 115'200U;

// ============================================================================
// ARM Cortex-M7 DWT->CYCCNT Cycle Counter (exact 15.625 ns/cycle @ 64 MHz)
// ============================================================================
inline void dwt_init() noexcept {
    stm32h7::reg32(stm32h7::kCoreDebugDemcr) |= (1U << 24U);       // TRCENA
    stm32h7::reg32(stm32h7::kDwtLarAddr) = stm32h7::kDwtLarUnlockKey;  // M7 CoreSight unlock
    stm32h7::reg32(stm32h7::kDwtCyccntAddr) = 0U;
    stm32h7::reg32(stm32h7::kDwtCtrlAddr) |= 1U;                   // CYCCNTENA
    asm volatile("dsb" ::: "memory");
}

[[nodiscard]] inline uint32_t dwt_cycles() noexcept {
    return stm32h7::reg32(stm32h7::kDwtCyccntAddr);
}

// Exact integer conversion at 64 MHz: 1000 / 64 = 125 / 8 ns per cycle.
[[nodiscard]] inline uint32_t cycles_to_ns(uint32_t cycles) noexcept {
    return static_cast<uint32_t>((static_cast<uint64_t>(cycles) * 125UL) >> 3U);
}

inline void delay_us(uint32_t us) noexcept {
    const uint32_t start = dwt_cycles();
    const uint32_t ticks = us * (kSysClkHz / 1'000'000U);
    while (static_cast<uint32_t>(dwt_cycles() - start) < ticks) {
        asm volatile("nop");
    }
}

inline void delay_ms(uint32_t ms) noexcept {
    for (uint32_t i = 0U; i < ms; ++i) {
        delay_us(1000U);
    }
}

// ============================================================================
// GPIO Helper & MB1364 User LEDs (LD1 Green=PB0, LD2 Yellow=PE1, LD3 Red=PB14)
// ============================================================================
inline void gpio_set_output(stm32h7::GpioRegs* port,
                            uint32_t pin,
                            uint32_t ospeed = 1U) noexcept {
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | ((ospeed & 3U) << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
}

inline void gpio_set_af(stm32h7::GpioRegs* port,
                        uint32_t pin,
                        uint32_t af,
                        uint32_t pupd = 0U,
                        uint32_t ospeed = 1U) noexcept {
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | ((ospeed & 3U) << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | ((pupd & 3U) << (pin * 2U));
    const uint32_t reg_idx = pin >> 3U;
    const uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
}

inline void gpio_write(stm32h7::GpioRegs* port, uint32_t pin, bool high) noexcept {
    port->BSRR = high ? (1U << pin) : (1U << (pin + 16U));
}

inline void gpio_toggle(stm32h7::GpioRegs* port, uint32_t pin) noexcept {
    const bool is_high = (port->ODR & (1U << pin)) != 0U;
    gpio_write(port, pin, !is_high);
}

inline void clocks_and_leds_init() noexcept {
    auto* r = stm32h7::rcc();
    // Enable GPIOA(0), GPIOB(1), GPIOD(3), GPIOE(4)
    r->AHB4ENR |= (1U << 0U) | (1U << 1U) | (1U << 3U) | (1U << 4U);
    (void)r->AHB4ENR;  // readback barrier

    gpio_set_output(stm32h7::gpiob(), 0U);   // LD1 Green  (PB0)
    gpio_set_output(stm32h7::gpioe(), 1U);   // LD2 Yellow (PE1)
    gpio_set_output(stm32h7::gpiob(), 14U);  // LD3 Red    (PB14)
    gpio_write(stm32h7::gpiob(), 0U, false);
    gpio_write(stm32h7::gpioe(), 1U, false);
    gpio_write(stm32h7::gpiob(), 14U, false);
}

inline void led_green(bool on) noexcept  { gpio_write(stm32h7::gpiob(), 0U, on); }
inline void led_yellow(bool on) noexcept { gpio_write(stm32h7::gpioe(), 1U, on); }
inline void led_red(bool on) noexcept    { gpio_write(stm32h7::gpiob(), 14U, on); }
inline void led_green_toggle() noexcept  { gpio_toggle(stm32h7::gpiob(), 0U); }
inline void led_yellow_toggle() noexcept { gpio_toggle(stm32h7::gpioe(), 1U); }

// I2c1 bus lockup recovery (PB8 = SCL, PB9 = SDA)
// Clocks SCL up to 9 times in open-drain GPIO mode. This is for if something resets and a slave is holding SDA low.
// Returns true only if SDA is released HIGH, false if the bus is stuck LOW.

[[nodiscard]] inline bool i2c1_bus_recover() noexcept {
    auto* pb = stm32h7::gpiob();

    // 1. pre-load output latches HIGH before enabling output mode. prevents low glitch.
    gpio_write(pb, 8U, true); // SCL released
    gpio_write(pb, 9U, true); // SDA released

    // 2. config PB 8 and 9 as open-drain, low speed (00). No internal pull(00)
    pb->OTYPER  |= (1U << 8U) | (1U << 9U);
    pb->OSPEEDR &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)));
    pb->PUPDR   &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)));

    // 3. switch MODER to GP output (01) for pins 8 and 9
    pb->MODER = (pb->MODER & ~((3U << (8U * 2U)) | (3U << (9U * 2U))))
              | (1U << (8U * 2U))
              | (1U << (9U * 2U));
    delay_us(5U);

    // 4. clock scl up to 9 times at ~100kHz (5 mics low, 5 mics high) while SDA is stuck LOW
    for (uint32_t i = 0U; i < 9U; ++i) {
        if ((pb->IDR & (1U << 9U)) != 0U) {
            break; // SDA is high so slave released the bus
        }
        gpio_write(pb, 8U, false); // pull SCL LOW
        delay_us(5U);
        gpio_write(pb, 8U, true); // pull SCL HIGH
        delay_us(5U);
    }

    // 5. Issue a manual STOP condition: SDA transitions LOW -> HIGH while SCL is HIGH
    gpio_write(pb, 9U, false);
    delay_us(5U);
    gpio_write(pb, 8U, true);
    delay_us(5U);
    gpio_write(pb, 9U, true);
    delay_us(5U);

    return (pb->IDR & (1U << 9U)) != 0U;
}

// I2C1 Master, 100kHz Standard mode @ 64 MHZ PCLK1
// PB8 = I2C1_SCL (AF4, CN7 pin 2 / D15)
// PB9 = I2C1_SDA (AF4, CN7 pin 4 / D14)

struct I2c1Bus {
    static constexpr uint32_t kIsrTxis  = (1U << 1U);
    static constexpr uint32_t kIsrRxne  = (1U << 2U);
    static constexpr uint32_t kIsrNackf = (1U << 4U);
    static constexpr uint32_t kIsrStopf = (1U << 5U);
    static constexpr uint32_t kIsrTc    = (1U << 6U);
    static constexpr uint32_t kIsrErr   = (1U << 8U) | (1U << 9U);  // BERR | ARLO
    static constexpr uint32_t kIsrBusy  = (1U << 15U);
    // 5 ms bounded wait per step (64 MHz / 200 = 320,000 cycles) — never hangs the loop
    static constexpr uint32_t kTimeoutCycles = kSysClkHz / 200U;

    static constexpr uint32_t kTiming100kHz = 0xF0420F13U;

    // Wait for hardware's automatic STOP after a NACK, then clear both flags cleanly.
    static void finish_nack(stm32h7::I2cRegs* i2c) noexcept {
        const uint32_t t0 = dwt_cycles();
        while ((i2c->ISR & kIsrStopf) == 0U) {
            if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                break;
            }
        }
        i2c->ICR = kIsrNackf | kIsrStopf;
    }

    // Standard 0-byte write probe (like Linux i2cdetect): true if addr7 ACKs on the bus.
    [[nodiscard]] bool probe(uint8_t addr7) noexcept {
        auto* i2c = stm32h7::i2c1();
        const uint32_t busy_start = dwt_cycles();
        while ((i2c->ISR & kIsrBusy) != 0U) {
            if (static_cast<uint32_t>(dwt_cycles() - busy_start) > kTimeoutCycles) {
                (void)init();
                return false;
            }
        }
        i2c->ICR = kIsrNackf | kIsrStopf | kIsrErr;
        i2c->CR2 = (static_cast<uint32_t>(addr7) << 1U)
                 | (1U << 25U)   // AUTOEND = 1 (send STOP immediately after address ACK/NACK)
                 | (1U << 13U);  // START, NBYTES = 0, RD_WRN = 0
        const uint32_t t0 = dwt_cycles();
        while ((i2c->ISR & (kIsrStopf | kIsrErr)) == 0U) {
            if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                (void)init();
                return false;
            }
        }
        const bool acked = ((i2c->ISR & (kIsrNackf | kIsrErr)) == 0U);
        i2c->ICR = kIsrNackf | kIsrStopf | kIsrErr;
        return acked;
    }

    [[nodiscard]] bool init() noexcept {
        // Enable I2C1 clock on APB1L (bit 21 = I2C1EN) + readback barrier
        auto* r = stm32h7::rcc();
        r->APB1LENR |= (1U << 21U);
        (void)r->APB1LENR;

        // run every 9 clock recovery before handing pins to the peripheral
        const bool bus_clear = i2c1_bus_recover();

        // hand pb8/9 to AF4 and force open drain. set_af clears OTYPER
        auto* pb = stm32h7::gpiob();
        gpio_set_af(pb, 8U, 4U, 0U, 0U);
        gpio_set_af(pb, 9U, 4U, 0U, 0U);
        pb->OTYPER |= (1U << 8U) | (1U << 9U);

        // config for timing while PE = 0, then enable peripheral PE = 1
        auto* i2c = stm32h7::i2c1();
        i2c->CR1 = 0U;
        i2c->TIMINGR = kTiming100kHz;
        i2c->CR1 = 1U;
        return bus_clear;
    }

    [[nodiscard]] hal::BusStatus write_read(uint8_t addr7,
                                            const uint8_t* tx,
                                            std::size_t tx_len,
                                            uint8_t* rx,
                                            std::size_t rx_len) noexcept {
        if ((tx_len == 0U && rx_len == 0U) || tx_len > 255U || rx_len > 255U) {
            return hal::BusStatus::InvalidArg;
        }
        auto* i2c = stm32h7::i2c1();

        // Wait for bus idle; if stuck BUSY, trigger 9-clock recovery
        const uint32_t busy_start = dwt_cycles();
        while ((i2c->ISR & kIsrBusy) != 0U) {
            if (static_cast<uint32_t>(dwt_cycles() - busy_start) > kTimeoutCycles) {
                (void)init();
                return hal::BusStatus::Timeout;
            }
        }

        // clear leftover status flags
        i2c->ICR = kIsrNackf | kIsrStopf | kIsrErr;
        const uint32_t sadd = static_cast<uint32_t>(addr7) << 1U;
        // 1. Write (register address and/or payload)
        if (tx_len > 0U) {
            const uint32_t autoend = (rx_len == 0U) ? (1U << 25U) : 0U;
            i2c->CR2 = sadd
                     | (static_cast<uint32_t>(tx_len) << 16U)
                     | autoend
                     | (1U << 13U);  // START (RD_WRN=0 -> Write)

        for (std::size_t i = 0U; i < tx_len; ++i) {
            const uint32_t t0 = dwt_cycles();
            while ((i2c->ISR & (kIsrTxis | kIsrNackf | kIsrErr)) == 0U) {
                if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                        (void)init();
                        return hal::BusStatus::Timeout;
                    }
                }
                if ((i2c->ISR & kIsrNackf) != 0U) {
                    finish_nack(i2c);
                    return hal::BusStatus::Nack;
                }
                if ((i2c->ISR & kIsrErr) != 0U) {
                    (void)init();
                    return hal::BusStatus::Timeout;
                }
                i2c->TXDR = tx[i];
            }
            // Wait for STOPF (write-only) or TC (repeated START coming next)
            const uint32_t done_flag = (rx_len == 0U) ? kIsrStopf : kIsrTc;
            const uint32_t t0 = dwt_cycles();
            while ((i2c->ISR & (done_flag | kIsrNackf | kIsrErr)) == 0U) {
                if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                    (void)init();
                    return hal::BusStatus::Timeout;
                }
            }
            if ((i2c->ISR & kIsrNackf) != 0U) {
                finish_nack(i2c);
                return hal::BusStatus::Nack;
            }
            if (rx_len == 0U) {
                i2c->ICR = kIsrStopf;
                return hal::BusStatus::Ok;
            }
        }
        // 2. Read Repeated START if preceded by TX, then AUTOEND STOP
        i2c->CR2 = sadd
                 | (1U << 10U)  // RD_WRN = 1 (Read)
                 | (static_cast<uint32_t>(rx_len) << 16U)
                 | (1U << 25U)  // AUTOEND = 1 (hardware sends STOP after last byte)
                 | (1U << 13U); // START
        for (std::size_t i = 0U; i < rx_len; ++i) {
            const uint32_t t0 = dwt_cycles();
            while ((i2c->ISR & (kIsrRxne | kIsrNackf | kIsrErr)) == 0U) {
                if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                    (void)init();
                    return hal::BusStatus::Timeout;
                }
            }
            if ((i2c->ISR & kIsrNackf) != 0U) {
                finish_nack(i2c);
                return hal::BusStatus::Nack;
            }
            rx[i] = static_cast<uint8_t>(i2c->RXDR & 0xFFU);
        }
        // Wait for hardware AUTOEND STOP to finish
        const uint32_t t0 = dwt_cycles();
        while ((i2c->ISR & kIsrStopf) == 0U) {
            if (static_cast<uint32_t>(dwt_cycles() - t0) > kTimeoutCycles) {
                (void)init();
                return hal::BusStatus::Timeout;
            }
        }
        i2c->ICR = kIsrStopf;
        return hal::BusStatus::Ok;
    }
};
// Compile-time proof that I2c1Bus satisfies our portable hal::I2cDevice concept
static_assert(navpod::hal::I2cDevice<I2c1Bus>);

// ============================================================================
// USART3 ST-Link/V3E Virtual COM Port (PD8 TX / PD9 RX, AF7, 115200 8N1)
// ============================================================================
inline void usart3_init() noexcept {
    stm32h7::rcc()->APB1LENR |= (1U << 18U);  // USART3EN
    (void)stm32h7::rcc()->APB1LENR;

    gpio_set_af(stm32h7::gpiod(), 8U, 7U);  // PD8 = USART3_TX (AF7)
    gpio_set_af(stm32h7::gpiod(), 9U, 7U);  // PD9 = USART3_RX (AF7)

    auto* u = stm32h7::usart3();
    u->CR1 = 0U;
    u->CR2 = 0U;
    u->CR3 = 0U;
    u->PRESC = 0U;
    // Rounded baud divisor: 64,000,000 / 115,200 = 555.56 -> 556 (0.08% error)
    u->BRR = (kSysClkHz + (kUsart3Baud / 2U)) / kUsart3Baud;
    u->ICR = 0xFFFFFFFFU;
    // FIFOEN (bit 29) = 16-byte RX/TX hardware FIFO; TE | RE | UE
    u->CR1 = (1U << 29U) | (1U << 3U) | (1U << 2U) | (1U << 0U);
}

inline void nvic_set_priority(uint32_t irqn, uint8_t prio_4bit) noexcept {
    volatile auto* ipr = reinterpret_cast<volatile uint8_t*>(
        stm32h7::kNvicIprBaseAddr + irqn);
    *ipr = static_cast<uint8_t>((prio_4bit & 0x0FU) << 4U);
}

inline void usart3_enable_rx_irq() noexcept {
    auto* u = stm32h7::usart3();
    u->ICR = 0x0FU;         // clear PE | FE | NE | ORE
    u->CR1 |= (1U << 5U);   // RXNEIE / RXFNEIE
    nvic_set_priority(stm32h7::kUsart3Irqn, 1U);  // preempts TIM2 (prio 2) to prevent UART ORE
    stm32h7::reg32(stm32h7::kNvicIser1Addr) = (1U << (stm32h7::kUsart3Irqn - 32U));
    asm volatile("dsb" ::: "memory");
}

inline void usart3_write(const uint8_t* data, std::size_t len) noexcept {
    auto* u = stm32h7::usart3();
    for (std::size_t i = 0U; i < len; ++i) {
        while ((u->ISR & (1U << 7U)) == 0U) {  // wait TXE/TXFNF
        }
        u->TDR = data[i];
    }
}

// ============================================================================
// SPI1 Master (STM32H7 SPI v2, Mode 3 CPOL=1/CPHA=1, 2.0 MHz SCK)
//   Nucleo-H753ZI MB1364 Zio pins:
//     D13 = PA5 (SPI1_SCK,  AF5)
//     D12 = PA6 (SPI1_MISO, AF5)
//     D11 = PB5 (SPI1_MOSI, AF5 — note: D11 is PB5 on MB1364, NOT PA7!)
//     D10 = PD14 (GPIO software CS, active LOW)
// ============================================================================
inline constexpr uint32_t kImuPeriodUs = 5'000U;
inline constexpr uint32_t kDmaWaitCycles = kSysClkHz / 100'000U;  // 10 us of polling
inline constexpr uint32_t kDmaClear = 0x3DU | (0x3DU << 6U);  // streams 0 + 1
inline constexpr uint32_t kRxIrq = (1U << 5U) | (1U << 3U) | (1U << 2U); // TC, TE, DME
inline constexpr uint32_t kSpiEot = 1U << 3U;
[[nodiscard]] constexpr bool spi_dma_ok(uint32_t lisr, uint32_t sr) noexcept {
    constexpr uint32_t rx_complete = 1U << 5U;
    // DMA1 streams 0 and 1: direct-mode and transfer errors.
    constexpr uint32_t dma_errors = (1U << 2U) | (1U << 3U) | (1U << 8U) | (1U << 9U);
    // STM32H753 SPI_SR: UDR, OVR, TIFRE, MODF.
    constexpr uint32_t spi_errors = (1U << 5U) | (1U << 6U) | (1U << 8U) | (1U << 9U);
    return (lisr & (rx_complete | dma_errors)) == rx_complete &&
           (sr & (kSpiEot | spi_errors)) == kSpiEot;
}
static_assert(spi_dma_ok(0x20U, 0x08U));
static_assert(!spi_dma_ok(0x20U, 0U));     // no EOT
static_assert(!spi_dma_ok(0U, 0x08U));     // no RX completion
static_assert(!spi_dma_ok(0x28U, 0x08U));  // RX error
static_assert(!spi_dma_ok(0x220U, 0x08U)); // TX error
static_assert(!spi_dma_ok(0x20U, 0x48U));  // SPI overrun

class Spi1Device {
public:
    void init() noexcept {
        auto* r = stm32h7::rcc();
        // Route SPI1 kernel clock from PER_CK (HSI = 64 MHz); reset default is stopped PLL1_Q!
        r->D2CCIP1R = (r->D2CCIP1R & ~(7U << 12U)) | (4U << 12U);
        r->APB2ENR |= (1U << 12U);  // SPI1EN
        (void)r->APB2ENR;

        // Configure SPI1 pins (AF5) + software CS (PD14 idle HIGH).
        // Use OSPEEDR=0 (Low, ~12 MHz edge rate) for 2 MHz SPI over jumper wires to prevent
        // fast-edge capacitive crosstalk onto CS (measured 42 ns glitch at OSPEEDR=2).
        gpio_set_af(stm32h7::gpioa(), 5U, 5U, 0U, 0U);   // PA5 = SCK
        gpio_set_af(stm32h7::gpioa(), 6U, 5U, 1U, 0U);   // PA6 = MISO (weak pull-up)
        gpio_set_af(stm32h7::gpiob(), 5U, 5U, 0U, 0U);   // PB5 = MOSI
        gpio_set_output(stm32h7::gpiod(), 14U, 0U);      // PD14 = CS
        cs_high();

        auto* s = stm32h7::spi1();
        // Set SSI=1 while SPE=0 BEFORE setting CFG2.MASTER|SSM so hardware never sees
        // internal NSS=0 in master mode (which latches SR.MODF and clears MASTER+SPE).
        s->CR1 = (1U << 12U);  // SPE=0, SSI=1
        // CFG1: MBR=4 (/32 -> 64 MHz / 32 = 2.0 MHz SCK), FTHLV=0 (1-byte), DSIZE=7 (8-bit)
        s->CFG1 = (4U << 28U) | (0U << 5U) | (7U << 0U);
        // CFG2: AFCNTR=1 (keep SCK/MOSI driven when idle), SSM=1, CPOL=1, CPHA=1 (Mode 3), MASTER=1
        s->CFG2 = (1U << 31U) | (1U << 26U) | (1U << 25U) | (1U << 24U) | (1U << 22U);
        s->IFCR = 0xFFFFFFFFU;  // clear any latched status/fault flags (incl. MODFC)
    }

    [[nodiscard]] uint32_t last_sr() const noexcept { return last_sr_; }

    [[nodiscard]] hal::BusStatus transfer(const uint8_t* tx,
                                          uint8_t* rx,
                                          std::size_t len) noexcept {
        if (len == 0U || len > 0xFFFFU) {
            return hal::BusStatus::InvalidArg;
        }
        auto* s = stm32h7::spi1();
        auto* txdr8 = reinterpret_cast<volatile uint8_t*>(&s->TXDR);
        auto* rxdr8 = reinterpret_cast<volatile uint8_t*>(&s->RXDR);

        // Deterministic 1.0 ms cycle budget @ 64 MHz (2 MHz SPI transfers 16 B in ~64 us)
        constexpr uint32_t kTimeoutCycles = 64'000U;
        const uint32_t t0 = dwt_cycles();

        cs_low();
        s->CR2 = static_cast<uint32_t>(len);  // hardware TSIZE
        s->IFCR = 0xFFFFFFFFU;                // clear EOTC | TXTFC | MODFC | OVRC
        s->CR1 = (1U << 12U) | (1U << 0U);    // SSI | SPE
        s->CR1 |= (1U << 9U);                 // CSTART

        std::size_t tx_i = 0U;
        std::size_t rx_i = 0U;
        bool timed_out = false;

        while (rx_i < len) {
            const uint32_t sr = s->SR;
            if (tx_i < len && (sr & (1U << 1U)) != 0U) {  // TXP
                *txdr8 = (tx != nullptr) ? tx[tx_i] : 0x00U;
                ++tx_i;
            }
            if ((sr & (1U << 0U)) != 0U) {  // RXP
                const uint8_t b = *rxdr8;
                if (rx != nullptr) {
                    rx[rx_i] = b;
                }
                ++rx_i;
            } else if ((dwt_cycles() - t0) >= kTimeoutCycles) {
                timed_out = true;
                break;
            }
        }

        if (!timed_out) {
            while ((s->SR & (1U << 3U)) == 0U) {  // wait EOT
                if ((dwt_cycles() - t0) >= kTimeoutCycles) {
                    timed_out = true;
                    break;
                }
            }
        }

        last_sr_ = s->SR;
        s->IFCR = (1U << 3U) | (1U << 4U);
        s->CR1 = (1U << 12U);  // SPE=0, keep SSI=1
        cs_high();

        return (rx_i == len && !timed_out) ? hal::BusStatus::Ok : hal::BusStatus::Timeout;
    }

    // ========================================================================
    // Non-blocking SPI1 DMA Engine (DMA1 Stream0=RX / Stream1=TX + DMAMUX1)
    //   Buffers MUST reside in RAM_D2 (0x30000000, MPU Non-Cacheable) because
    //   DMA1 cannot access CPU-private DTCMRAM (0x20000000).
    // ========================================================================
    [[nodiscard]] bool init_dma() noexcept {
        auto* r = stm32h7::rcc();
        r->AHB1ENR |= (1U << 0U);   // DMA1EN
        r->AHB2ENR |= (1U << 29U);  // SRAM1EN (keeps D2 SRAM1 alive across WFI)
        (void)r->AHB2ENR;

        // Disable streams before configuring DMAMUX1
        if (!stop_streams()) {
            return false;
        }

        // Route DMAMUX1 Ch0 -> SPI1_RX (req 37), Ch1 -> SPI1_TX (req 38)
        stm32h7::dmamux1_ch(0U)->CCR = stm32h7::kDmamux1Spi1Rx;
        stm32h7::dmamux1_ch(1U)->CCR = stm32h7::kDmamux1Spi1Tx;

        // Enable DMA1_Stream0 IRQ (IRQ 11) at NVIC priority 2 (same as TIM2 -> mutually exclusive!)
        nvic_set_priority(stm32h7::kDma1Stream0Irqn, 2U);
        stm32h7::reg32(stm32h7::kNvicIser0Addr) = (1U << stm32h7::kDma1Stream0Irqn);
        asm volatile("dsb" ::: "memory");
        return true;
    }

    [[nodiscard]] bool dma_busy() const noexcept { return dma_busy_; }

    // Kick an asynchronous full-duplex SPI1 DMA transfer.
    // Completion fires DMA1_Stream0_IRQHandler -> call finish_dma_transfer().
    [[nodiscard]] bool start_dma_transfer(const uint8_t* tx_d2,
                                          uint8_t* rx_d2,
                                          std::size_t len) noexcept {
        if (dma_busy_ || len == 0U || len > 0xFFFFU || tx_d2 == nullptr || rx_d2 == nullptr) {
            return false;
        }
        auto* s = stm32h7::spi1();
        auto* d = stm32h7::dma1();
        auto* rx_s = stm32h7::dma1_stream0();
        auto* tx_s = stm32h7::dma1_stream1();

        // An abort can time out. Never rewrite an enabled stream.
        if (((rx_s->CR | tx_s->CR) & 1U) != 0U && !stop_streams()) {
            return false;
        }
        d->LIFCR = kDmaClear;

        // Configure SPI1 while SPE=0: 2.0 MHz (MBR=/32), TXDMAEN(15) | RXDMAEN(14), 8-bit
        s->CR1 = (1U << 12U);  // SPE=0, SSI=1
        s->CFG1 = (4U << 28U) | (1U << 15U) | (1U << 14U) | (0U << 5U) | (7U << 0U);
        s->CR2 = static_cast<uint32_t>(len);
        s->IFCR = 0xFFFFFFFFU;

        // Stream 0: SPI1_RX (Peripheral -> Memory, High priority, MINC, TCIE | TEIE | DMEIE)
        rx_s->PAR  = static_cast<uint32_t>(reinterpret_cast<std::uintptr_t>(&s->RXDR));
        rx_s->M0AR = static_cast<uint32_t>(reinterpret_cast<std::uintptr_t>(rx_d2));
        rx_s->NDTR = static_cast<uint32_t>(len);
        rx_s->FCR  = 0U;  // Direct mode
        rx_s->CR   = (2U << 16U) | (1U << 10U) | (0U << 6U) | (1U << 4U) | (1U << 2U) | (1U << 1U);

        // Stream 1: SPI1_TX (Memory -> Peripheral, Medium priority, MINC)
        tx_s->PAR  = static_cast<uint32_t>(reinterpret_cast<std::uintptr_t>(&s->TXDR));
        tx_s->M0AR = static_cast<uint32_t>(reinterpret_cast<std::uintptr_t>(tx_d2));
        tx_s->NDTR = static_cast<uint32_t>(len);
        tx_s->FCR  = 0U;  // Direct mode
        tx_s->CR   = (1U << 16U) | (1U << 10U) | (1U << 6U);

        dma_busy_ = true;
        dma_start_cycles_ = dwt_cycles();
        cs_low();
        asm volatile("dsb" ::: "memory");

        // RM0433 §50.4.8 order: enable RX DMA -> TX DMA -> SPI SPE -> CSTART
        rx_s->CR |= 1U;
        tx_s->CR |= 1U;
        s->CR1 = (1U << 12U) | (1U << 0U);  // SSI | SPE
        s->CR1 |= (1U << 9U);               // CSTART
        return true;
    }

    enum class Completion : uint8_t { Ignored, Error, Ok };

    [[nodiscard]] Completion finish_dma_transfer(uint32_t& bus_cycles_out) noexcept {
        const uint32_t lisr = stm32h7::dma1()->LISR;
        // A pending NVIC entry can outlive an abort. Do not stop a fresh transfer.
        if ((lisr & kRxIrq) == 0U) {
            return Completion::Ignored;
        }
        stm32h7::dma1()->LIFCR = kDmaClear;
        if (!dma_busy_) {
            return Completion::Ignored;
        }

        auto* s = stm32h7::spi1();
        const uint32_t start = dwt_cycles();
        uint32_t status = s->SR;
        while ((status & kSpiEot) == 0U && dwt_cycles() - start < kDmaWaitCycles) {
            status = s->SR;
        }
        if (!spi_dma_ok(lisr, status)) {
            (void)abort_dma();
            return Completion::Error;
        }
        // Normal-mode streams disable themselves on completion.
        s->IFCR = (1U << 3U) | (1U << 4U);
        s->CR1 = 1U << 12U;
        cs_high();
        bus_cycles_out = dwt_cycles() - dma_start_cycles_;
        dma_busy_ = false;
        return Completion::Ok;
    }

    [[nodiscard]] bool abort_dma() noexcept {
        const bool stopped = stop_streams();
        auto* s = stm32h7::spi1();
        s->CR1 = 1U << 12U;
        s->IFCR = 0xFFFFFFFFU;
        cs_high();
        dma_busy_ = false;  // late IRQs cannot publish an aborted packet
        return stopped;
    }

private:
    [[nodiscard]] static bool stop_streams() noexcept {
        auto* rx = stm32h7::dma1_stream0();
        auto* tx = stm32h7::dma1_stream1();
        rx->CR &= ~1U;
        tx->CR &= ~1U;
        const auto start = dwt_cycles();
        while (((rx->CR | tx->CR) & 1U) != 0U) {
            if (dwt_cycles() - start >= kDmaWaitCycles) {
                return false;
            }
        }
        stm32h7::dma1()->LIFCR = kDmaClear;
        return true;
    }

    uint32_t last_sr_{0U};
    volatile bool dma_busy_{false};
    uint32_t dma_start_cycles_{0U};
    static void cs_low() noexcept  { gpio_write(stm32h7::gpiod(), 14U, false); }
    static void cs_high() noexcept { gpio_write(stm32h7::gpiod(), 14U, true); }
};

static_assert(hal::SpiDevice<Spi1Device>);

// ============================================================================
// TIM2 Hardware Periodic Timer ISR @ exact 200.000 Hz (5,000 us period)
// ============================================================================
inline void tim2_start_200hz() noexcept {
    stm32h7::rcc()->APB1LENR |= (1U << 0U);  // TIM2EN
    (void)stm32h7::rcc()->APB1LENR;

    auto* t = stm32h7::tim2();
    t->CR1 = 0U;
    t->PSC = 63U;     // 64 MHz / (63 + 1) = 1.000 MHz tick (1 us)
    t->ARR = kImuPeriodUs - 1U;   // 5000 ticks = 5,000 us = 200.000 Hz
    t->CNT = 0U;
    t->EGR = 1U;      // UG: latch PSC/ARR immediately
    t->SR = 0U;       // clear UIF set by UG
    t->DIER = 1U;     // UIE: enable update interrupt

    // Enable TIM2_IRQn (28) in Cortex-M7 NVIC ISER0 (priority 2, preemptable by USART3 RX prio 1)
    nvic_set_priority(stm32h7::kTim2Irqn, 2U);
    stm32h7::reg32(stm32h7::kNvicIser0Addr) = (1U << stm32h7::kTim2Irqn);
    t->CR1 = 1U;      // CEN: start timer
}

}  // namespace navpod::board
