#pragma once

#include <cstdint>

namespace navpod::stm32h7 {

// USART3 owns writes. Foreground snapshots with interrupts masked. Ticks are
// TIM2 releases, not wall time; 0 includes calibration before TIM2 starts.
struct RxFaults {
    uint32_t count{}, flags{}, first_tick{}, last_tick{};
};

// RM0433 / STM32H753: sample flags at each FIFO head, not just ISR entry.
// Acknowledge only observed flags. ORE signals a lost arrival, not necessarily
// a corrupt queued byte. Reject bytes observed with PE, FE or NE.
template<class Port, class Sink>
inline void drain_rx(Port& port, volatile RxFaults& faults, uint32_t tick, Sink push) noexcept {
    constexpr uint32_t rx_ready = 1U << 5U;
    for (;;) {
        const uint32_t status = port.ISR;
        const uint32_t errors = status & 0x0FU;
        if (errors != 0U) {
            port.ICR = errors;
            if (faults.count == 0U) faults.first_tick = tick;
            faults.last_tick = tick;
            faults.flags = faults.flags | errors;
            faults.count = faults.count + 1U;
        }
        if ((status & rx_ready) == 0U) break;
        const auto byte = static_cast<uint8_t>(port.RDR);
        if ((errors & 7U) == 0U) push(byte);
    }
}

}  // namespace navpod::stm32h7
