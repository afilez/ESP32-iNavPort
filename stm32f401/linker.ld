/*
 * Linker script for STM32F401xx
 * 256K FLASH (0x08000000), 64K RAM (0x20000000)
 * Minimal layout for bare-metal Cortex-M4.
 */

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 256K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 64K
}

STACK_SIZE = 2K;

/* Stack top must be at end of RAM */
__stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
    /* ---- Interrupt vector table (first 16 entries) ---- */
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    /* ---- Code ---- */
    .text :
    {
        . = ALIGN(4);
        *(.text)
        *(.text*)
        *(.rodata)
        *(.rodata*)
        *(.constdata .constdata.*)
        *(.conststring .conststring.*)
        *(.glue_7)
        *(.glue_7t)
        . = ALIGN(4);
    } > FLASH

    /* ---- ARM exception unwinding tables ---- */
    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH

    /* ---- Copy tables for startup (used by Reset_Handler) ---- */
    .copy_table :
    {
        . = ALIGN(4);
        __copy_table_start__ = .;
        LONG(__etext);               /* Flash start of .data */
        LONG(__data_start__);        /* RAM start  of .data */
        LONG(__data_end__ - __data_start__); /* count of words */
        __copy_table_end__ = .;
    } > FLASH

    .zero_table :
    {
        . = ALIGN(4);
        __zero_table_start__ = .;
        LONG(__bss_start__);         /* RAM start of .bss */
        LONG(__bss_end__ - __bss_start__);   /* count of words */
        __zero_table_end__ = .;
    } > FLASH

    /* ---- End of code section (used by __etext) ---- */
    __etext = .;

    /* ---- Initialized data (will be copied from Flash) ---- */
    .data :
    {
        . = ALIGN(4);
        __data_start__ = .;
        *(.data)
        *(.data*)
        *(.data2)
        *(.data2*)
        . = ALIGN(4);
        __data_end__ = .;
    } > RAM AT > FLASH

    /* ---- Uninitialized data ---- */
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

    /* ---- Heap ---- */
    .heap :
    {
        . = ALIGN(4);
        __end__ = .;
        _end = __end__;
        *(.heap*)
        . = ORIGIN(RAM) + LENGTH(RAM) - STACK_SIZE;
        __heap_end__ = .;
    } > RAM

    /* ---- Stack (top at end of RAM) ---- */
    .stack (NOLOAD) :
    {
        . = ALIGN(8);
        __stack = .;
        . += STACK_SIZE;
        . = ALIGN(8);
    } > RAM

    /* ---- Discard ---- */
    /DISCARD/ :
    {
        *(.eh_frame*)
        *(.note.GNU-stack*)
        *(.ARM.attributes*)
    }
}

/* Entry point */
ENTRY(Reset_Handler)
PROVIDE(Reset_Handler = Default_Handler);
PROVIDE(end = __end__);
