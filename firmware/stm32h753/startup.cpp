#include "stm32h753_regs.hpp"

#include <cstdint>

extern "C" {

extern uint32_t _estack;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern uint32_t _sdma;
extern uint32_t _edma;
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
void SysTick_Handler()       __attribute__((weak, alias("Default_Handler")));
void DMA1_Stream0_IRQHandler() __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler()       __attribute__((weak, alias("Default_Handler")));
void USART3_IRQHandler()     __attribute__((weak, alias("Default_Handler")));

void Reset_Handler() {
    // 1. Enable Cortex-M7 FPU (CP10 & CP11 full access) BEFORE any C++ / float code runs
    navpod::stm32h7::reg32(navpod::stm32h7::kScbCpacrAddr) |= (0xFU << 20U);
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");

    // 1b. Configure Cortex-M7 MPU BEFORE enabling L1 D-Cache:
    //     Region 0 = RAM_D2 (0x30000000, 128 KB): Normal Non-Cacheable (TEX=001, C=0, B=0),
    //     Full RW (AP=011), Execute Never (XN=1). Guarantees hardware cache coherency for
    //     all DMA1/DMA2 buffers in .dma_buffer without per-transfer cache maintenance stalls.
    {
        auto* m = navpod::stm32h7::mpu();
        asm volatile("dmb" ::: "memory");
        m->CTRL = 0U;
        m->RNR  = 0U;
        m->RBAR = 0x30000000U;
        m->RASR = (1U << 28U)   // XN=1 (Execute Never)
                | (3U << 24U)   // AP=011 (Full RW)
                | (1U << 19U)   // TEX=001, C=0, B=0 -> Normal, Non-Cacheable
                | (16U << 1U)   // SIZE=16 -> 2^(16+1) = 128 KB (SRAM1)
                | (1U << 0U);   // ENABLE=1
        m->CTRL = (1U << 2U) | (1U << 0U);  // PRIVDEFENA | ENABLE
        asm volatile("dsb" ::: "memory");
        asm volatile("isb" ::: "memory");
    }

    // 1c. Invalidate and enable Cortex-M7 16 KB L1 I-Cache
    navpod::stm32h7::reg32(navpod::stm32h7::kScbIcialluAddr) = 0U;
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");
    navpod::stm32h7::reg32(navpod::stm32h7::kScbCcrAddr) |= (1U << 17U);  // SCB_CCR.IC = 1
    asm volatile("dsb" ::: "memory");
    asm volatile("isb" ::: "memory");

    // 1d. Invalidate all L1 D-Cache sets/ways and enable 16 KB L1 D-Cache (caches Flash .rodata
    //     lookup tables; DTCMRAM is 0-WS non-cached TCM, RAM_D2 is MPU Non-Cacheable for DMA)
    {
        navpod::stm32h7::reg32(navpod::stm32h7::kScbCsselrAddr) = 0U;  // L1 Data Cache
        asm volatile("dsb" ::: "memory");
        const uint32_t ccsidr = navpod::stm32h7::reg32(navpod::stm32h7::kScbCcsidrAddr);
        const uint32_t max_sets = (ccsidr >> 13U) & 0x7FFFU;
        const uint32_t max_ways = (ccsidr >> 3U) & 0x3FFU;
        for (uint32_t s = 0U; s <= max_sets; ++s) {
            for (uint32_t w = 0U; w <= max_ways; ++w) {
                navpod::stm32h7::reg32(navpod::stm32h7::kScbDciswAddr) =
                    ((w & 0x3U) << 30U) | ((s & 0x1FFU) << 5U);
            }
        }
        asm volatile("dsb" ::: "memory");
        navpod::stm32h7::reg32(navpod::stm32h7::kScbCcrAddr) |= (1U << 16U);  // SCB_CCR.DC = 1
        asm volatile("dsb" ::: "memory");
        asm volatile("isb" ::: "memory");
    }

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

    // 3b. Enable D2 SRAM1 clock (stays active during WFI) and zero-initialize .dma_buffer
    navpod::stm32h7::rcc()->AHB2ENR |= (1U << 29U);  // SRAM1EN
    (void)navpod::stm32h7::rcc()->AHB2ENR;
    dst = &_sdma;
    while (dst < &_edma) {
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
    Default_Handler, Default_Handler, Default_Handler, DMA1_Stream0_IRQHandler,  //  8..11
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 12..15
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 16..19
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 20..23
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 24..27
    TIM2_IRQHandler, Default_Handler, Default_Handler, Default_Handler,  // 28..31
    Default_Handler, Default_Handler, Default_Handler, Default_Handler,  // 32..35
    Default_Handler, Default_Handler, Default_Handler, USART3_IRQHandler, // 36..39
};

}  // extern "C"
