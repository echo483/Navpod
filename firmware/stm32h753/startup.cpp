#include "stm32h753_regs.hpp"

#include <cstdint>

extern "C" {

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

void navpod_main();

void Default_Handler() {
    while (true) {
        asm volatile("bkpt #0");
    }
}

void NMI_Handler()        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler()  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler()  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler()   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler() __attribute__((weak, alias("Default_Handler")));
void SVC_Handler()        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler()   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler()     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler()    __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler()    __attribute__((weak, alias("Default_Handler")));
void USART3_IRQHandler()  __attribute__((weak, alias("Default_Handler")));

void Reset_Handler() {
    // 1. Enable Cortex-M7 FPU (CP10 & CP11 full access) BEFORE any C++ / float code runs
    navpod::stm32h7::reg32(navpod::stm32h7::kScbCpacrAddr) |= (0xFU << 20U);
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");

    // 1b. Invalidate and enable Cortex-M7 16 KB L1 I-Cache (data/stack already in 0-WS DTCMRAM)
    navpod::stm32h7::reg32(navpod::stm32h7::kScbIcialluAddr) = 0U;
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");
    navpod::stm32h7::reg32(navpod::stm32h7::kScbCcrAddr) |= (1U << 17U);  // SCB_CCR.IC = 1
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");

    // 2. Copy initialized .data from Flash into DTCMRAM
    uint32_t* src = &_sidata;
    uint32_t* dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    // 3. Zero-initialize .bss in DTCMRAM
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0U;
    }

    // 4. Run C++ static constructors (if any)
    for (auto* fn = __init_array_start; fn < __init_array_end; ++fn) {
        (*fn)();
    }

    // 5. Enter application
    navpod_main();
    while (true) {
        asm volatile("wfi");
    }
}

// Vector table: 16 Cortex-M7 core exceptions + IRQs 0..39 (TIM2=28, USART3=39)
using IsrFn = void (*)();

__attribute__((section(".isr_vector"), used))
const IsrFn kVectorTable[16U + 40U] = {
    reinterpret_cast<IsrFn>(&_estack),  //  0: Initial SP (top of 128 KB DTCMRAM)
    Reset_Handler,                      //  1: Reset
    NMI_Handler,                        //  2: NMI
    HardFault_Handler,                  //  3: HardFault
    MemManage_Handler,                  //  4: MemManage
    BusFault_Handler,                   //  5: BusFault
    UsageFault_Handler,                 //  6: UsageFault
    nullptr, nullptr, nullptr, nullptr, //  7..10: Reserved
    SVC_Handler,                        // 11: SVCall
    DebugMon_Handler,                   // 12: DebugMon
    nullptr,                            // 13: Reserved
    PendSV_Handler,                     // 14: PendSV
    SysTick_Handler,                    // 15: SysTick
    // External IRQs 0..39
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  //  0.. 3
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  //  4.. 7
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  //  8..11
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 12..15
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 16..19
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 20..23
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 24..27
    TIM2_IRQHandler, Default_Handler, Default_Handler, Default_Handler,  // 28..31
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 32..35
    Default_Handler, Default_Handler, Default_Handler, USART3_IRQHandler, // 36..39
};

}  // extern "C"
