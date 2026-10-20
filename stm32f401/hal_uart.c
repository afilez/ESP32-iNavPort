/*
 * STM32F401 UART HAL — bare-metal, no CMSIS/HAL dependencies
 * Registers accessed through volatile pointer arrays.
 *
 * USART1 at 0x40013800 = HAL_UART_NUM_0  (MSP sensor)
 * USART2 at 0x40004400 = HAL_UART_NUM_1  (CRSF / IBUS telemetry)
 *
 * Pins per iNav FYF401 target:
 *   UART1 TX = PA9,  UART1 RX = PA10  (AF7)
 *   UART2 TX = PA2,  UART2 RX = PA3  (AF7)
 */

#include "../hw/hal_uart.h"
#include <string.h>

/* ---- Peripheral base addresses ---- */
#define UART1_BASE    0x40013800UL
#define UART2_BASE    0x40004400UL
#define GPIOA_BASE    0x40020000UL
#define RCC_BASE      0x40023800UL

/* ---- UART register offsets ---- */
#define _U_SR 0x00
#define _U_DR 0x04
#define _U_BRR 0x08
#define _U_CR1 0x0C
#define _U_CR2 0x10

/* ---- USART_SR bits ---- */
#define SR_TXE  (1U << 7)
#define SR_TC   (1U << 6)
#define SR_RXNE (1U << 5)

/* ---- USART_CR1 bits ---- */
#define CR1_UE   (1U << 13)
#define CR1_TCIE (1U << 7)
#define CR1_TXEIE (1U << 7)
#define CR1_TE   (1U << 3)
#define CR1_RE   (1U << 2)

/* ---- RCC bit definitions ---- */
#define RCC_AHB1ENR_GPIOAEN_BIT  (1U << 0)
#define RCC_APB2ENR_USART1EN_BIT (1U << 4)
static volatile uint32_t * const RCC_AHB1ENR = (volatile uint32_t *)(RCC_BASE + 0x30);
static volatile uint32_t * const RCC_APB2ENR = (volatile uint32_t *)(RCC_BASE + 0x3C);
static volatile uint32_t * const RCC_APB1ENR = (volatile uint32_t *)(RCC_BASE + 0x40);

/* ---- GPIO register offsets ---- */
#define GA_MODER 0x00
#define GA_OTYPER 0x04
#define GA_OSPEEDR 0x08
#define GA_PUPDR 0x0C
#define GA_AFRL 0x20
#define GA_AFRH 0x24
#define GA_BSRR 0x18

/* ---- UART register struct (volatile pointer-friendly) ---- */
typedef struct {
    volatile uint32_t sr;
    volatile uint32_t dr;
    volatile uint32_t brr;
    volatile uint32_t cr1;
    volatile uint32_t cr2;
} uart_regs_t;

/* ---- Per-UART state ---- */
typedef struct {
    bool configured;
    uart_regs_t *regs;
} uart_state_t;

static uart_state_t s_states[3];

/* ---- Helpers ---- */

static uart_regs_t *uart_regs(hal_uart_num_t num) {
    switch(num) {
        case HAL_UART_NUM_0: return (uart_regs_t *)UART1_BASE;
        case HAL_UART_NUM_1: return (uart_regs_t *)UART2_BASE;
        default: return NULL;
    }
}

static bool is_uart1(hal_uart_num_t num) {
    return num == HAL_UART_NUM_0;
}

/* Initialise base UART settings (baud, TE, RE, UE) */
static void init_uart_base(hal_uart_num_t num, uint32_t baud) {
    bool apb2 = is_uart1(num);
    uint32_t clk = apb2 ? 84000000UL : 42000000UL;

    uart_regs_t *r = uart_regs(num);
    r->brr = (clk + baud / 2) / baud;          /* divisor */
    r->cr2 = 0x0000;                            /* 1 stop bit */
    r->cr1 = CR1_TE | CR1_RE;                  /* TX+RX, unit off */
    r->cr1 |= CR1_UE;                          /* enable */
    (void) r->dr;                                /* clear SR register */
}

/* Enable GPIOA + specific UART peripheral clocks */
static void enable_clock(hal_uart_num_t num) {
    bool apb2 = is_uart1(num);
    if(apb2) {
        *RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN_BIT;
        *RCC_APB2ENR |= RCC_APB2ENR_USART1EN_BIT;
    } else {
        *RCC_AHB1ENR |= RCC_AHB1ENR_GPIOAEN_BIT;
        *RCC_APB1ENR |= (1U << 17);
    }
}

/* Set GPIO pin as AF7 (alternate function) */
static void gpio_af(hal_uart_num_t num, uint32_t pin) {
    uint32_t *addr;
    uint32_t shift, mask;

    /* MODER */
    addr = (uint32_t *)(GPIOA_BASE + GA_MODER);
    mask = *addr & ~(3UL << (pin * 2));
    *addr = mask | (2UL << (pin * 2));       /* AF mode */

    /* OSPEEDR = high speed */
    addr = (uint32_t *)(GPIOA_BASE + GA_OSPEEDR);
    mask = *addr & ~(3UL << (pin * 2));
    *addr = mask | (2UL << (pin * 2));

    /* PUPDR = pull-up */
    addr = (uint32_t *)(GPIOA_BASE + GA_PUPDR);
    mask = *addr & ~(3UL << (pin * 2));
    *addr = mask | (1UL << (pin * 2));

    /* AFR — AFRL for pins 0-7, AFRH for 8-15 */
    if(pin < 8) {
        addr = (uint32_t *)(GPIOA_BASE + GA_AFRL);
        shift = pin * 4;
    } else {
        addr = (uint32_t *)(GPIOA_BASE + GA_AFRH);
        shift = (pin - 8) * 4;
    }
    mask = *addr & ~(0xFUL << shift);
    *addr = mask | (7UL << shift);           /* AF7 = USART */
}

/* ---- Public API ---- */

bool halUartCreate(hal_uart_num_t num, const hal_uart_config_t *cfg) {
    if(num >= HAL_UART_NUM_MAX || s_states[num].configured) return false;

    uart_regs_t *r = uart_regs(num);
    if(!r) return false;

    s_states[num].regs = r;
    enable_clock(num);
    gpio_af(num, cfg->pin_tx);
    gpio_af(num, cfg->pin_rx);
    init_uart_base(num, cfg->baud_rate);

    s_states[num].configured = true;
    return true;
}

int halUartWrite(hal_uart_num_t num, const uint8_t *data, size_t len) {
    if(num >= HAL_UART_NUM_MAX) return 0;
    uart_regs_t *r = s_states[num].regs;
    if(!r || !s_states[num].configured) return 0;

    for(size_t i = 0; i < len; i++) {
        while(!(r->sr & SR_TXE));
        r->dr = data[i];
    }
    while(!(r->sr & SR_TC));
    return (int)len;
}

int halUartRead(hal_uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) {
    if(num >= HAL_UART_NUM_MAX) return 0;
    uart_regs_t *r = s_states[num].regs;
    if(!r || !s_states[num].configured) return 0;

    size_t n = 0;
    while(n < bufLen) {
        int to = timeoutMs * 1000;
        while(!(r->sr & SR_RXNE)) {
            if(to <= 0) {
                return (int)n;
            }
            __asm volatile("nop");
            to--;
        }
        buf[n++] = (uint8_t)(r->dr & 0xFF);
    }
    return (int)n;
}

void halUartDeinit(hal_uart_num_t num) {
    if(num >= HAL_UART_NUM_MAX) return;
    uart_regs_t *r = s_states[num].regs;
    if(!r) return;
    r->cr1 &= ~CR1_UE;
    s_states[num].configured = false;
}
