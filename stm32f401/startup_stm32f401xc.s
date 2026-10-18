/**
  ******************************************************************************
  * @file      startup_stm32f401xc.s
  * @brief     STM32F401xC/STM32F401ce CMSIS startup file
  ******************************************************************************
  */
  
  .syntax unified
  .cpu cortex-m4
  .fpu vpfd
  .thumb

/* Stack top position */
  .global __StackTop
  .set    __StackTop, 0x20010000

/* Heap start (after stack) */
  .global __HeapBase
  .set    __HeapBase, 0x2000E000
  .global __HeapEnd
  .set    __HeapEnd, __HeapBase

/* 向量表 */
  .section .isr_vector, "a"
  .align  2
  .globl __Vectors
__Vectors:
  .long   __StackTop
  .long   Reset_Handler
  .long   NMI_Handler
  .long   HardFault_Handler
  .long   MemManage_Handler
  .long   BusFault_Handler
  .long   UsageFault_Handler
  .long   0
  .long   0
  .long   0
  .long   0
  .long   SVC_Handler
  .long   DebugMon_Handler
  .long   0
  .long   PendSV_Handler
  .long   SysTick_Handler

/* Interrupt vector entries */
  .weak NMI_Handler
  .thumb_func
NMI_Handler:
  B .

  .weak HardFault_Handler
  .thumb_func
HardFault_Handler:
  B .

  .weak MemManage_Handler
  .thumb_func
MemManage_Handler:
  B .

  .weak BusFault_Handler
  .thumb_func
BusFault_Handler:
  B .

  .weak UsageFault_Handler
  .thumb_func
UsageFault_Handler:
  B .

  .weak SVC_Handler
  .thumb_func
SVC_Handler:
  B .

  .weak DebugMon_Handler
  .thumb_func
DebugMon_Handler:
  B .

  .weak PendSV_Handler
  .thumb_func
PendSV_Handler:
  B .

  .weak SysTick_Handler
  .thumb_func
SysTick_Handler:
  B .

  /* Default handler for unused interrupts */
  .weak Default_Handler
  .thumb_func
Default_Handler:
  B .

  /* Reset Handler */
  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  /* Copy .data section from Flash to RAM */
  ldr   r0, =__DATA_LOAD__
  ldr   r1, =__data_start__
  ldr   r2, =__data_end__
  b     LoopCopyDataInit

CopyDataInitBlock:
  ldr   r3, [r0]
  str   r3, [r1]
  adds  r0, r0, #4
  adds  r1, r1, #4

LoopCopyDataInit:
  cmp   r2, r1
  blo   CopyDataInitBlock

  /* Zero .bss section */
  ldr   r2, =__bss_start__
  ldr   r3, =__bss_end__
  movs  r1, #0
  b     LoopFillZerobss

FillZerobssBlock:
  str   r1, [r2]
  adds  r2, r2, #4

LoopFillZerobss:
  cmp   r2, r3
  blo   FillZerobss

  /* Call main */
  bl    main
  b     LoopForever

  .size Reset_Handler, .-Reset_Handler

LoopForever:
  B LoopForever

/* Data section load addresses */
  .section .init
  .globl __data_load_addr
  .word __DATA_LOAD__
  .globl __data_start__
  .word __data_start__
  .globl __data_end__
  .word __data_end__

  .section .data
__data_start__:
  .skip 0
__data_end__:

  .section .bss
__bss_start__:
  .skip 0
__bss_end__:

  .end
