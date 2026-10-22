/*
 * ESP32-C6 platform configuration implementation.
 *
 * Initializes system timers and platform-specific services.
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "../hw/platform.h"

void platformInit(void) {
    /* Platform-specific init (e.g., crystal setup, PLL config) */
    printf("Platform: " PLATFORM_ID "\n");
}

uint32_t platformMillis(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* Truncated to 32 bits; use unsigned subtraction for interval measurement so
 * that the ~71 minute wrap is handled: (uint32_t)(now - start). */
uint32_t platformMicros(void) {
    return (uint32_t)esp_timer_get_time();
}
