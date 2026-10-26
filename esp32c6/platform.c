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

static esp_timer_handle_t s_periodicTimer;
static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static bool s_periodicRunning;

static void periodicDispatch(void *arg) {
    (void)arg;
    if (s_periodicRunning && s_periodicFn != NULL) {
        s_periodicFn(s_periodicArg);
    }
}

void platformInit(void) {
    /* Platform-specific init (e.g., crystal setup, PLL config) */
    printf("Platform: " PLATFORM_ID "\n");
}

uint32_t platformMillis(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void platformDelayMs(uint32_t ms) {
    if (ms == 0) {
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* Truncated to 32 bits; use unsigned subtraction for interval measurement so
 * that the ~71 minute wrap is handled: (uint32_t)(now - start). */
uint32_t platformMicros(void) {
    return (uint32_t)esp_timer_get_time();
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg) {
    esp_timer_create_args_t args = {0};
    uint64_t periodUs;

    if (hz == 0U || hz > PLATFORM_PERIODIC_MAX_HZ || fn == NULL) {
        return false;
    }
    if (s_periodicRunning) {
        return false;
    }

    if (s_periodicTimer == NULL) {
        args.callback = periodicDispatch;
        args.arg = NULL;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "platform_periodic";
        args.skip_unhandled_events = false;
        if (esp_timer_create(&args, &s_periodicTimer) != ESP_OK) {
            s_periodicTimer = NULL;
            return false;
        }
    }

    periodUs = 1000000ULL / hz;
    if (periodUs == 0ULL) {
        periodUs = 1ULL;
    }

    s_periodicFn = fn;
    s_periodicArg = arg;
    s_periodicRunning = true;
    if (esp_timer_start_periodic(s_periodicTimer, periodUs) != ESP_OK) {
        s_periodicRunning = false;
        return false;
    }
    return true;
}

bool platformPeriodicStop(void) {
    s_periodicRunning = false;
    if (s_periodicTimer == NULL || !esp_timer_is_active(s_periodicTimer)) {
        return true;
    }
    return esp_timer_stop(s_periodicTimer) == ESP_OK;
}
