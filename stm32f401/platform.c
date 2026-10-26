#include "../hw/platform.h"

volatile uint32_t s_uptimeTick = 0;

void SysTick_Handler(void) {
    s_uptimeTick++;
}

void platformInit(void) {
    /* Already called in system_stm32f4xx.c */
}

uint32_t platformMillis(void) {
    return s_uptimeTick;
}

void platformDelayMs(uint32_t ms) {
    volatile uint32_t start = s_uptimeTick;
    while ((s_uptimeTick - start) < ms) {
        __asm volatile ("wfi");
    }
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg) {
    (void)hz;
    (void)fn;
    (void)arg;
    return false;
}

bool platformPeriodicStop(void) {
    return false;
}
