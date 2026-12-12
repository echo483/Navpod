/* Minimal STM32H753ZIT6 linker script (RM0433 memory map)
 *   FLASH   : 2048 KB @ 0x08000000
 *   DTCMRAM :  128 KB @ 0x20000000 (zero-wait-state Cortex-M7 data TCM: stack + data + bss; CPU-only!)
 *   RAM_D2  :  128 KB @ 0x30000000 (D2 SRAM1: DMA1/DMA2 accessible, MPU Normal Non-Cacheable)
 */

ENTRY(Reset_Handler)

MEMORY
{
    FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 2048K
    DTCMRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
    RAM_D2  (rwx) : ORIGIN = 0x30000000, LENGTH = 128K
}

_estack = ORIGIN(DTCMRAM) + LENGTH(DTCMRAM);

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    .init_array :
    {
        . = ALIGN(4);
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        __init_array_end = .;
        . = ALIGN(4);
    } > FLASH

    _sidata = LOADADDR(.data);

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > DTCMRAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > DTCMRAM

    /* D2 SRAM1 DMA buffers: 32-byte cache-line aligned, MPU-configured Non-Cacheable */
    .dma_buffer (NOLOAD) :
    {
        . = ALIGN(32);
        _sdma = .;
        *(.dma_buffer)
        *(.dma_buffer*)
        . = ALIGN(32);
        _edma = .;
    } > RAM_D2

    /DISCARD/ :
    {
        *(.ARM.exidx*)
        *(.ARM.extab*)
    }
}
