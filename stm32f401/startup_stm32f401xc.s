/**
  ******************************************************************************
  * @file      startup_stm32f401xc.s
  * @brief     CMSIS startup for STM32F401xC (bare-metal, no CubeMX deps)
  ******************************************************************************
  */

.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb

/* Stack top – 64K end of RAM */
  .equ  __StackTop, 0x20010000

.section .text.Reset_Handler
  .thumb_func
  .globl Reset_Handler
Reset_Handler:
  /* Zero .bss */
  ldr r0, =__bss_start__
  ldr r1, =__bss_end__
  clz r2, r0           /* branch-if-zero */
  movs r3, #0

ZeroLoop:
  cmp r1, r0
  bhs ZeroDone
  str r3, [r0]
  adds r0, r0, #4
  b ZeroLoop

ZeroDone:
  /* Copy .data from Flash → RAM */
  ldr r0, =__etext
  ldr r1, =__data_start__
  ldr r2, =__data_end__
  ldr r3, [r0]       /* scratch */
  adds r0, r0, #0    /* ensure non-zero for cbz */

DataLoop:
  cmp r1, r2
  bhs DataDone
  ldr r4, [r0]       /* load from flash */
  str r4, [r1]       /* store to ram */
  adds r0, r0, #4
  adds r1, r1, #4
  b DataLoop

DataDone:
  /* Set vector table offset register */
  ldr r0, =0xE000E000
  ldr r3, =__Vectors
  str r3, [r0, #0x08]

  /* Call main */
  bl  main
  b   .

   .size Reset_Handler, .-Reset_Handler

/* Bare-metal system call stubs */
.thumb_func
.globl _exit
_exit:
   b .
.thumb_func
.globl __exit
__exit:
   b .
.thumb_func
.globl sbrk
sbrk:
   /* stub: return current heap pointer on error */
   ldr r0, =__end__
   bx lr

/* Interrupt vector table */
  .section .isr_vector,"a"
  .align 2
  .globl __Vectors
__Vectors:
  .word __StackTop
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler

  /* IRQ0 – 76 entries for STM32F401xC */
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0
  .word 0

  .weak NMI_Handler
  .weak HardFault_Handler
  .weak MemManage_Handler
  .weak BusFault_Handler
  .weak UsageFault_Handler
  .weak SVC_Handler
  .weak DebugMon_Handler
  .weak PendSV_Handler
  .weak SysTick_Handler

  .weak Default_Handler

/* Default handler */
  .thumb_func
Default_Handler:
  b .

/* .data load-address, start, end – defined by linker */
  .section .data

  .globl __data_start__
  .globl __data_end__
__data_start__:
  .byte 0
__data_end__:

  .globl __bss_start__
__bss_start__:
  .word 0

  .globl __bss_end__
__bss_end__:
  .word 0

/* Flash-load address for .data */
  .section .text
__data_load__:
  .word 0

  .end
