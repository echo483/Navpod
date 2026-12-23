#pragma once

#include <cstddef>
#include <cstdint>

// Minimal RM0433 / CMSIS-verified register definitions for STM32H753ZIT6 (Cortex-M7).
// Keeps the firmware 100% self-contained with zero external SDK dependencies.
namespace navpod::stm32h7 {

// ============================================================================
// ARM Cortex-M7 Core Peripherals (SCB, MPU, NVIC, CoreDebug, DWT)
// ============================================================================
inline constexpr uint32_t kScbCcrAddr        = 0xE000ED14U;
inline constexpr uint32_t kScbCcsidrAddr     = 0xE000ED80U;
inline constexpr uint32_t kScbCsselrAddr     = 0xE000ED84U;
inline constexpr uint32_t kScbCpacrAddr      = 0xE000ED88U;
inline constexpr uint32_t kMpuBaseAddr       = 0xE000ED90U;
inline constexpr uint32_t kScbIcialluAddr    = 0xE000EF50U;
inline constexpr uint32_t kScbDcimvacAddr    = 0xE000EF5CU;
inline constexpr uint32_t kScbDciswAddr      = 0xE000EF60U;
inline constexpr uint32_t kScbDccmvacAddr    = 0xE000EF68U;
inline constexpr uint32_t kNvicIser0Addr     = 0xE000E100U;
inline constexpr uint32_t kNvicIser1Addr     = 0xE000E104U;
inline constexpr uint32_t kNvicIprBaseAddr   = 0xE000E400U;
inline constexpr uint32_t kCoreDebugDemcr    = 0xE000EDFCU;
inline constexpr uint32_t kDwtCtrlAddr       = 0xE0001000U;
inline constexpr uint32_t kDwtCyccntAddr     = 0xE0001004U;
inline constexpr uint32_t kDwtLarAddr        = 0xE0001FB0U;  // Cortex-M7 CoreSight unlock
inline constexpr uint32_t kDwtLarUnlockKey   = 0xC5ACCE55U;

struct MpuRegs {
    volatile uint32_t TYPE;  // 0x00
    volatile uint32_t CTRL;  // 0x04
    volatile uint32_t RNR;   // 0x08
    volatile uint32_t RBAR;  // 0x0C
    volatile uint32_t RASR;  // 0x10
};
static_assert(offsetof(MpuRegs, RASR) == 0x10U);

inline volatile uint32_t& reg32(uint32_t addr) noexcept {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}

// ============================================================================
// STM32H753 Peripheral Base Addresses (RM0433 / stm32h753xx.h)
// ============================================================================
inline constexpr uint32_t kD2Apb1Base = 0x40000000U;
inline constexpr uint32_t kD2Apb2Base = 0x40010000U;
inline constexpr uint32_t kD2Ahb1Base = 0x40020000U;
inline constexpr uint32_t kD3Apb1Base = 0x58000000U;
inline constexpr uint32_t kD3Ahb1Base = 0x58020000U;
inline constexpr uint32_t kDbgmcuBase = 0x5C001000U;

inline constexpr uint32_t kTim2Base        = kD2Apb1Base + 0x0000U;
inline constexpr uint32_t kUsart3Base      = kD2Apb1Base + 0x4800U;
inline constexpr uint32_t kI2c1Base        = kD2Apb1Base + 0x5400U;
inline constexpr uint32_t kSpi1Base        = kD2Apb2Base + 0x3000U;
inline constexpr uint32_t kDma1Base        = kD2Ahb1Base + 0x0000U;
inline constexpr uint32_t kDma1Stream0Base = kDma1Base   + 0x0010U;
inline constexpr uint32_t kDma1Stream1Base = kDma1Base   + 0x0028U;
inline constexpr uint32_t kDmamux1Base     = kD2Ahb1Base + 0x0800U;
inline constexpr uint32_t kIwdg1Base       = kD3Apb1Base + 0x4800U;
inline constexpr uint32_t kDbgmcuApb4Fz1   = kDbgmcuBase + 0x0054U;

inline constexpr uint32_t kGpioABase  = kD3Ahb1Base + 0x0000U;
inline constexpr uint32_t kGpioBBase  = kD3Ahb1Base + 0x0400U;
inline constexpr uint32_t kGpioDBase  = kD3Ahb1Base + 0x0C00U;
inline constexpr uint32_t kGpioEBase  = kD3Ahb1Base + 0x1000U;
inline constexpr uint32_t kRccBase    = kD3Ahb1Base + 0x4400U;

inline constexpr uint32_t kDma1Stream0Irqn = 11U;
inline constexpr uint32_t kTim2Irqn        = 28U;
inline constexpr uint32_t kUsart3Irqn      = 39U;

// RM0433 Table 118 (DMAMUX1 request mapping)
inline constexpr uint32_t kDmamux1Spi1Rx   = 37U;
inline constexpr uint32_t kDmamux1Spi1Tx   = 38U;

// ============================================================================
// Register Maps (verified against stm32h753xx.h via static_assert on offsets)
// ============================================================================
struct RccRegs {
    volatile uint32_t CR;            // 0x00
    volatile uint32_t HSICFGR;       // 0x04
    volatile uint32_t CRRCR;         // 0x08
    volatile uint32_t CSICFGR;       // 0x0C
    volatile uint32_t CFGR;          // 0x10
    uint32_t reserved1;              // 0x14
    volatile uint32_t D1CFGR;        // 0x18
    volatile uint32_t D2CFGR;        // 0x1C
    volatile uint32_t D3CFGR;        // 0x20
    uint32_t reserved2;              // 0x24
    volatile uint32_t PLLCKSELR;     // 0x28
    volatile uint32_t PLLCFGR;       // 0x2C
    volatile uint32_t PLL1DIVR;      // 0x30
    volatile uint32_t PLL1FRACR;     // 0x34
    volatile uint32_t PLL2DIVR;      // 0x38
    volatile uint32_t PLL2FRACR;     // 0x3C
    volatile uint32_t PLL3DIVR;      // 0x40
    volatile uint32_t PLL3FRACR;     // 0x44
    uint32_t reserved3;              // 0x48
    volatile uint32_t D1CCIPR;       // 0x4C
    volatile uint32_t D2CCIP1R;      // 0x50
    volatile uint32_t D2CCIP2R;      // 0x54
    volatile uint32_t D3CCIPR;       // 0x58
    uint32_t reserved4[29];          // 0x5C..0xCC
    volatile uint32_t RSR;           // 0xD0: Reset status register
    volatile uint32_t AHB3ENR;       // 0xD4
    volatile uint32_t AHB1ENR;       // 0xD8
    volatile uint32_t AHB2ENR;       // 0xDC
    volatile uint32_t AHB4ENR;       // 0xE0
    volatile uint32_t APB3ENR;       // 0xE4
    volatile uint32_t APB1LENR;      // 0xE8
    volatile uint32_t APB1HENR;      // 0xEC
    volatile uint32_t APB2ENR;       // 0xF0
    volatile uint32_t APB4ENR;       // 0xF4
};
static_assert(offsetof(RccRegs, D2CCIP1R) == 0x50U);
static_assert(offsetof(RccRegs, RSR)      == 0xD0U);
static_assert(offsetof(RccRegs, AHB1ENR)  == 0xD8U);
static_assert(offsetof(RccRegs, AHB2ENR)  == 0xDCU);
static_assert(offsetof(RccRegs, AHB4ENR)  == 0xE0U);
static_assert(offsetof(RccRegs, APB1LENR) == 0xE8U);
static_assert(offsetof(RccRegs, APB2ENR)  == 0xF0U);

struct GpioRegs {
    volatile uint32_t MODER;    // 0x00
    volatile uint32_t OTYPER;   // 0x04
    volatile uint32_t OSPEEDR;  // 0x08
    volatile uint32_t PUPDR;    // 0x0C
    volatile uint32_t IDR;      // 0x10
    volatile uint32_t ODR;      // 0x14
    volatile uint32_t BSRR;     // 0x18
    volatile uint32_t LCKR;     // 0x1C
    volatile uint32_t AFR[2];   // 0x20..0x24
};
static_assert(offsetof(GpioRegs, AFR) == 0x20U);

struct SpiRegs {
    volatile uint32_t CR1;        // 0x00
    volatile uint32_t CR2;        // 0x04
    volatile uint32_t CFG1;       // 0x08
    volatile uint32_t CFG2;       // 0x0C
    volatile uint32_t IER;        // 0x10
    volatile uint32_t SR;         // 0x14
    volatile uint32_t IFCR;       // 0x18
    uint32_t reserved0;           // 0x1C
    volatile uint32_t TXDR;       // 0x20
    uint32_t reserved1[3];        // 0x24..0x2C
    volatile uint32_t RXDR;       // 0x30
};
static_assert(offsetof(SpiRegs, TXDR) == 0x20U);
static_assert(offsetof(SpiRegs, RXDR) == 0x30U);

struct UsartRegs {
    volatile uint32_t CR1;    // 0x00
    volatile uint32_t CR2;    // 0x04
    volatile uint32_t CR3;    // 0x08
    volatile uint32_t BRR;    // 0x0C
    volatile uint32_t GTPR;   // 0x10
    volatile uint32_t RTOR;   // 0x14
    volatile uint32_t RQR;    // 0x18
    volatile uint32_t ISR;    // 0x1C
    volatile uint32_t ICR;    // 0x20
    volatile uint32_t RDR;    // 0x24
    volatile uint32_t TDR;    // 0x28
    volatile uint32_t PRESC;  // 0x2C
};
static_assert(offsetof(UsartRegs, ISR) == 0x1CU);
static_assert(offsetof(UsartRegs, ICR) == 0x20U);
static_assert(offsetof(UsartRegs, RDR) == 0x24U);
static_assert(offsetof(UsartRegs, TDR) == 0x28U);

struct I2cRegs {
    volatile uint32_t CR1;       // 0x00: Control 1 (PE enable, interrupts, filters)
    volatile uint32_t CR2;       // 0x04: Control 2 (SADD, NBYTES, RD_WRN, START, AUTOEND)
    volatile uint32_t OAR1;      // 0x08: Own address 1 (slave mode, unused)
    volatile uint32_t OAR2;      // 0x0C: Own address 2 (slave mode, unused)
    volatile uint32_t TIMINGR;   // 0x10: Clock timing (prescaler + SCL high/low ticks)
    volatile uint32_t TIMEOUTR;  // 0x14: Hardware bus timeout (unused)
    volatile uint32_t ISR;       // 0x18: Interrupt & Status (TXIS, RXNE, NACKF, STOPF, TC, BUSY)
    volatile uint32_t ICR;       // 0x1C: Interrupt Clear (write 1 to clear flags)
    volatile uint32_t PECR;      // 0x20: Packet Error Checking
    volatile uint32_t RXDR;      // 0x24: Receive Data (reading pops received byte)
    volatile uint32_t TXDR;      // 0x28: Transmit Data (writing shifts byte onto SDA)
};
static_assert(offsetof(I2cRegs, ISR)  == 0x18U);
static_assert(offsetof(I2cRegs, TXDR) == 0x28U);

struct TimRegs {
    volatile uint32_t CR1;   // 0x00
    volatile uint32_t CR2;   // 0x04
    volatile uint32_t SMCR;  // 0x08
    volatile uint32_t DIER;  // 0x0C
    volatile uint32_t SR;    // 0x10
    volatile uint32_t EGR;   // 0x14
    volatile uint32_t CCMR1; // 0x18
    volatile uint32_t CCMR2; // 0x1C
    volatile uint32_t CCER;  // 0x20
    volatile uint32_t CNT;   // 0x24
    volatile uint32_t PSC;   // 0x28
    volatile uint32_t ARR;   // 0x2C
};
static_assert(offsetof(TimRegs, CNT) == 0x24U);
static_assert(offsetof(TimRegs, ARR) == 0x2CU);

struct DmaRegs {
    volatile uint32_t LISR;   // 0x00
    volatile uint32_t HISR;   // 0x04
    volatile uint32_t LIFCR;  // 0x08
    volatile uint32_t HIFCR;  // 0x0C
};
static_assert(offsetof(DmaRegs, HIFCR) == 0x0CU);

struct DmaStreamRegs {
    volatile uint32_t CR;    // 0x00
    volatile uint32_t NDTR;  // 0x04
    volatile uint32_t PAR;   // 0x08
    volatile uint32_t M0AR;  // 0x0C
    volatile uint32_t M1AR;  // 0x10
    volatile uint32_t FCR;   // 0x14
};
static_assert(offsetof(DmaStreamRegs, FCR) == 0x14U);

struct DmamuxChannelRegs {
    volatile uint32_t CCR;   // 0x00
};

struct IwdgRegs {
    volatile uint32_t KR;    // 0x00: Key register
    volatile uint32_t PR;    // 0x04: Prescaler register
    volatile uint32_t RLR;   // 0x08: Reload register
    volatile uint32_t SR;    // 0x0C: Status register
    volatile uint32_t WINR;  // 0x10: Window register
};
static_assert(offsetof(IwdgRegs, WINR) == 0x10U);

inline MpuRegs*           mpu()          noexcept { return reinterpret_cast<MpuRegs*>(kMpuBaseAddr); }
inline RccRegs*           rcc()          noexcept { return reinterpret_cast<RccRegs*>(kRccBase); }
inline GpioRegs*          gpioa()        noexcept { return reinterpret_cast<GpioRegs*>(kGpioABase); }
inline GpioRegs*          gpiob()        noexcept { return reinterpret_cast<GpioRegs*>(kGpioBBase); }
inline GpioRegs*          gpiod()        noexcept { return reinterpret_cast<GpioRegs*>(kGpioDBase); }
inline GpioRegs*          gpioe()        noexcept { return reinterpret_cast<GpioRegs*>(kGpioEBase); }
inline SpiRegs*           spi1()         noexcept { return reinterpret_cast<SpiRegs*>(kSpi1Base); }
inline UsartRegs*         usart3()       noexcept { return reinterpret_cast<UsartRegs*>(kUsart3Base); }
inline I2cRegs*           i2c1()         noexcept { return reinterpret_cast<I2cRegs*>(kI2c1Base); }
inline TimRegs*           tim2()         noexcept { return reinterpret_cast<TimRegs*>(kTim2Base); }
inline DmaRegs*           dma1()         noexcept { return reinterpret_cast<DmaRegs*>(kDma1Base); }
inline DmaStreamRegs*     dma1_stream0() noexcept { return reinterpret_cast<DmaStreamRegs*>(kDma1Stream0Base); }
inline DmaStreamRegs*     dma1_stream1() noexcept { return reinterpret_cast<DmaStreamRegs*>(kDma1Stream1Base); }
inline IwdgRegs*          iwdg1()        noexcept { return reinterpret_cast<IwdgRegs*>(kIwdg1Base); }
inline DmamuxChannelRegs* dmamux1_ch(uint32_t ch) noexcept {
    return reinterpret_cast<DmamuxChannelRegs*>(kDmamux1Base + ch * 4U);
}

}  // namespace navpod::stm32h7
