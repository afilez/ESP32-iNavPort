/*
 * STM32F401 system initialization file.
 * Configures system clock and peripheral base clocks.
 */

#include "main.h"
#include "hal_uart.h"

/* System frequency - STM32F401 runs at 84 MHz */
#define HSE_VALUE    8000000UL
#define SYSCLK_FREQ  84000000UL

void SystemCoreClockUpdate(void) {
    /* STM32F401 default: 8MHz HSE -> 84MHz SYSCLK */
    SCB->VTOR = FLASH_BASE;  /* Vector table offset */
}

void SystemInit(void) {
    /* FPU settings */
    #if (__FPU_USED == 1)
        __DSB();
        __ASM volatile ("VMRS R0, FPSCR");
        __ASM volatile ("ADDS R0, #0x0060");  /* Set denormals and status bits */
        __ASM volatile ("VMSR FPSCR, R0");
        __DSB();
    #endif
    
    /* Disable interrupts */
    __set_PRIMASK(1);
    
    /* Reset RCC register */
    RCC->CR |= RCC_CR_HSION;
    RCC->CFGR = 0x00000000;
    RCC->CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON | RCC_CR_PLLON);
    RCC->CIR = 0x00000000;
    
    /* Update system core clock */
    SystemCoreClock = SYSCLK_FREQ;
    SystemCoreClockUpdate();
    
    /* Enable GPIO clocks for UART pins */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    
    /* Configure UART1 (MSP sensor) pins */
    GPIOA->MODER |= (0x2 << GPIO_MODER_MOSI_Pos | 0x2 << GPIO_MODER_MISO_Pos);
    GPIOA->OSPEEDR |= (3 << (2*2) | 3 << (3*2));
    GPIOA->AFR[0] |= (0x7 << GPIO_BSRR_BS1_Pos | 0x7 << GPIO_BSRR_BS2_Pos);
    
    /* Configure UART2 (CRSF/IBUS) pins */
    /* UART1 TX: PA9, RX: PA10 */
    GPIOA->MODER |= (0x2 << 18 | 0x2 << 20);
    GPIOA->OSPEEDR |= (3 << 18 | 3 << 20);
    GPIOA->AFR[1] |= (0x7 << GPIO_BSRR_BS0_Pos | 0x7 << GPIO_BSRR_BS1_Pos);
}
