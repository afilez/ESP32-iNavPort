/*
 * STM32F401 System Initialization
 * Configures external 8 MHz crystal -> 84 MHz SYSCLK via PLL
 * Sets up SysTick for millisecond timing
 * All bare-metal CMSIS, no CubeMX generated headers required
 */

#include <stdint.h>

/* ---- Peripheral base addresses ---- */
#define SCB_BASE        0xE000E000UL
#define RCC_BASE        0x40023800UL
#define GPIOA_BASE      0x40020000UL
#define FLASH_BASE      0x08000000UL
#define FLASH_REG_BASE  0x40023C00UL
#define SYSTICK_BASE    0xE000E010UL

/* ---- SCB registers ---- */
#define SCB_VTOR        (*(volatile uint32_t *)(SCB_BASE + 0x08))

/* ---- SysTick registers ---- */
#define SYSTICK_CTRL    (*(volatile uint32_t *)(SYSTICK_BASE + 0x00))
#define SYSTICK_LOAD    (*(volatile uint32_t *)(SYSTICK_BASE + 0x04))
#define SYSTICK_VAL     (*(volatile uint32_t *)(SYSTICK_BASE + 0x08))

/* ---- GPIO registers (PA) ---- */
#define GPIOA_MODER     (*(volatile uint32_t *)(GPIOA_BASE + 0x00))
#define GPIOA_OTYPER    (*(volatile uint32_t *)(GPIOA_BASE + 0x04))
#define GPIOA_OSPEEDR   (*(volatile uint32_t *)(GPIOA_BASE + 0x08))
#define GPIOA_PUPDR     (*(volatile uint32_t *)(GPIOA_BASE + 0x0C))
#define GPIOA_AFRH      (*(volatile uint32_t *)(GPIOA_BASE + 0x24))
#define GPIOA_AFRL      (*(volatile uint32_t *)(GPIOA_BASE + 0x20))
#define GPIOA_BSRR      (*(volatile uint32_t *)(GPIOA_BASE + 0x18))

/* ---- RCC registers ---- */
#define RCC_CR          (*(volatile uint32_t *)(RCC_BASE + 0x00))
#define RCC_CFGR        (*(volatile uint32_t *)(RCC_BASE + 0x08))
#define RCC_CIR         (*(volatile uint32_t *)(RCC_BASE + 0x0C))
#define RCC_AHB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x30))
#define RCC_APB2ENR     (*(volatile uint32_t *)(RCC_BASE + 0x3C))
#define RCC_APB1ENR     (*(volatile uint32_t *)(RCC_BASE + 0x40))

/* ---- RCC bit definitions ---- */
#define RCC_CR_HSION          (1U <<  0)
#define RCC_CR_HSEON          (1U << 16)
#define RCC_CR_HSERDY         (1U << 17)
#define RCC_CR_PLLON          (1U << 24)
#define RCC_CR_PLLRDY         (1U << 25)
#define RCC_CR_CSSON          (1U << 19)

#define RCC_CFGR_PLLSRC       (1U << 22)
#define RCC_CFGR_PLLP         (3U << 16)         /* PLLP = /4 */
#define RCC_CFGR_SW           (2U <<  0)         /* Switch to PLL */
#define RCC_CFGR_SWS          (2U <<  2)         /* PLL as SYSCLK source */
#define RCC_CFGR_HPRE_DIV1    (0x00 <<  4)
#define RCC_CFGR_PPRE1_DIV2   (0x40 << 10)
#define RCC_CFGR_PPRE2_DIV1   (0x00 << 13)

#define RCC_AHB1ENR_GPIOAEN   (1U <<  0)
#define RCC_APB2ENR_USART1EN  (1U <<  4)       /* USART1 is APB2, bit 4 */
#define RCC_APB1ENR_USART2EN  (1U << 17)

/* ---- Flash ACR bits ---- */
#define FLASH_ACR_LATENCY_MASK   7UL
#define FLASH_ACR_LATENCY_3WS    (3UL << 0)
#define FLASH_ACR_PRFTEN         (1UL << 8)
#define FLASH_ACR_ADDR             (FLASH_REG_BASE + 0x00)
#define FLASH_ACR              (*(volatile uint32_t *)(FLASH_ACR_ADDR))

/* ---- System frequencies ---- */
#define HSE_VALUE             8000000UL   /* 8 MHz HSE */
#define SYSCLK_FREQ           84000000UL  /* 84 MHz SYSCLK */

/* System core clock variable (referenced by startup CMSIS) */
volatile uint32_t SystemCoreClock = 16000000UL;

/* ---- SystemInit() ----
 * Called by startup code before main().
 * Sets PLL, flash latency, and enables GPIOA clock.
 */
void SystemInit(void)
{
    uint32_t tmpcfgr;

    /* 1. Reset RCC to default (HSI on, HSE off, PLL off) */
    RCC_CR |= RCC_CR_HSION;
    RCC_CR &= ~(RCC_CR_HSEON | RCC_CR_CSSON | RCC_CR_PLLON);
    RCC_CFGR = 0x00000000UL;
    RCC_CIR  = 0x00000000UL;

    /* 2. Set flash latency (84 MHz -> 3 WS) */
    FLASH_ACR = FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_3WS;

    /* 3. Configure PLL (HSE 8MHz / 8 * 336 / 4 = 84MHz) */
    tmpcfgr = RCC_CFGR;
    tmpcfgr |= RCC_CFGR_PLLSRC;     /* PLL input = HSE */
    tmpcfgr |= (8U << 0);           /* PLL_M = 8 */
    tmpcfgr |= (336UL << 6);        /* PLL_N = 336 */
    tmpcfgr |= RCC_CFGR_PLLP;       /* PLL_P = /4 */
    tmpcfgr |= (7U << 24);          /* PLL_Q = 7 */
    tmpcfgr |= RCC_CFGR_HPRE_DIV1;  /* AHB = SYSCLK */
    tmpcfgr |= RCC_CFGR_PPRE1_DIV2; /* APB1 = SYSCLK / 2 */
    tmpcfgr |= RCC_CFGR_PPRE2_DIV1; /* APB2 = SYSCLK */
    RCC_CFGR = tmpcfgr;

    /* 4. Enable PLL and wait */
    RCC_CR |= RCC_CR_PLLON;
    while (!(RCC_CR & RCC_CR_PLLRDY));

    /* 5. Switch system clock to PLL */
    RCC_CFGR = (RCC_CFGR & ~3UL) | RCC_CFGR_SW;
    while ((RCC_CFGR & 0xCUL) != RCC_CFGR_SWS);

    /* 6. Update global */
    SystemCoreClock = SYSCLK_FREQ;

    /* 7. Set vector table */
    SCB_VTOR = FLASH_BASE | 0x00000000UL;

    /* 8. Enable GPIOA clock */
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

    /* 9. Enable SysTick (1ms tick). */
    SYSTICK_LOAD = (SYSCLK_FREQ / 1000) - 1;  // 1ms = 84000 ticks - 1
    SYSTICK_CTRL = 0x07;  // Enable, SysTick interrupt, clock=core
}
