/*
 * Linker script for STM32F401xx
 * Minimal linker script for bare-metal Cortex-M4 build.
 *
 * Memory layout:
 *   RAM:  64 KB (0x2000 0000 - 0x2000 FFFF)
 *   FLASH: 256 KB (0x0800 0000 - 0x0803 FFFF)
 */

MEMORIES {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 256K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 64K
}

STACK_SIZE = 2K;

SECTIONS {
    /* Beginning of the Code Section */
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
        *(.constdata)
        *(.constdata*)
        *(.conststring)
        *(.conststring*)
        . = ALIGN(4);
    } > FLASH

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    .ARM :
    {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH

    .copy.table :
    {
        . = ALIGN(4);
        __copy_table_start__ = .;
        LONG (__etext)
        LONG (__data_start__)
        LONG (__data_end__ - __data_start__)
        LONG (__etext2)
        LONG (__data2_start__)
        LONG (__data2_end__ - __data2_start__)
        __copy_table_end__ = .;
    } > FLASH

    .zero.table :
    {
        . = ALIGN(4);
        __zero_table_start__ = .;
        LONG (__bss_start__)
        LONG (__bss_end__ - __bss_start__)
        __zero_table_end__ = .;
    } > FLASH

    __etext = .;

    .data :
    {
        . = ALIGN(4);
        __data_start__ = .;
        *(.data)
        *(.data*)
        . = ALIGN(4);
        __data_end__ = .;
    } > RAM AT > FLASH

    .data2 :
    {
        . = ALIGN(4);
        __data2_start__ = .;
        *(.data2)
        *(.data2*)
        . = ALIGN(4);
        __data2_end__ = .;
    } > RAM AT > FLASH

    .bss :
    {
        . = ALIGN(4);
        __bss_start__ = .;
        *(.bss)
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    .heap :
    {
        . = ALIGN(4);
        __end__ = .;
        end = __end__;
        *(.heap*)
        . = ORIGIN(RAM) + LENGTH(RAM) - STACK_SIZE;
        __heap_end__ = .;
    } > RAM

    .stack :
    {
        . = ALIGN(8);
        . = . + STACK_SIZE;
        . = ALIGN(8);
        __stack = .;
    } > RAM

    /* Discard content from other memory regions */
    /DISCARD/ :
    {
        *(.eh_frame*)
        *(.note.GNU-stack*)
    }
}

/* Entry point */
ENTRY(Reset_Handler)

/* Provide weak default handlers */
PROVIDE(Reset_Handler = Default_Handler);
PROVIDE(Default_Handler = .);
