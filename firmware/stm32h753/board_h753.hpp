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

private:
    uint32_t last_sr_{0U};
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
    t->ARR = 4999U;   // 5000 ticks = 5,000 us = 200.000 Hz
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
