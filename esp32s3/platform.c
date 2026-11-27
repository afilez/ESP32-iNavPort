/*
 * ESP32-S3 platform configuration implementation.
 *
 * Initializes system timers and platform-specific services.
 *
 * The periodic callback delivered by platformPeriodicStart() runs in a
 * dedicated FreeRTOS task instead of the ESP_TIMER_TASK callback context.
 * The timer service stays alive because platformMicros() is sourced from
 * esp_timer_get_time().
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_cpu.h"
#include "esp_private/esp_clk.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "../hw/platform.h"

/*
 * Dedicated scheduler task stack size, in bytes (ESP-IDF xTaskCreate takes
 * bytes, not words).
 *
 * 8192 is carried over verbatim from CONFIG_ESP_TIMER_TASK_STACK_SIZE
 * (the C6 target's sdkconfig.fc_c6_gy87:1370), raised from 3584 after 15x
 * `Stack protection fault, task "esp_timer"` panics. The periodic callback
 * can reach this chain:
 *   consoleProcess -> mspFcHandle -> mspFcSaveConfig -> storageSaveForce
 *   -> NVS write
 * so the deep NVS/flash path sets the requirement. Do not lower this value
 * without bench proof of the high-water mark.
 */
#define PLATFORM_PERIODIC_TASK_STACK 8192U

/*
 * Priority 5: above the idle task (0) and app_main (1) so the 250 Hz control
 * loop is scheduled promptly, while still leaving the upper priority range
 * free for ESP-IDF system services (esp_timer, IPC, event loop).
 */
#define PLATFORM_PERIODIC_TASK_PRIORITY 5U

/* "sched_periodic" fits CONFIG_FREERTOS_MAX_TASK_NAME_LEN=16 including NUL. */
#define PLATFORM_PERIODIC_TASK_NAME "sched_periodic"

static TaskHandle_t s_periodicTask;
static platformPeriodicFn s_periodicFn;
static void *s_periodicArg;
static TickType_t s_periodicPeriodTicks;
static volatile bool s_periodicRunning;
static portMUX_TYPE s_periodicLock = portMUX_INITIALIZER_UNLOCKED;

/*
 * Runs fn(arg) once per period. vTaskDelayUntil advances from the previous
 * wake-up, so a callback shorter than the period does not accumulate phase
 * drift. The loop re-reads s_periodicRunning before every sleep and exits
 * after a stop() issued from inside the callback.
 */
static void periodicTask(void *arg) {
    TickType_t lastWake;

    (void)arg;
    lastWake = xTaskGetTickCount();
    while (s_periodicRunning) {
        platformPeriodicFn fn = s_periodicFn;
        void *fnArg = s_periodicArg;

        if (fn != NULL) {
            fn(fnArg);
        }
        if (!s_periodicRunning) {
            break;
        }
        vTaskDelayUntil(&lastWake, s_periodicPeriodTicks);
    }

    /*
     * Release the handle before self-deleting so a concurrent stop() cannot
     * delete a stale handle. Never vTaskDelete() our own handle from inside.
     */
    taskENTER_CRITICAL(&s_periodicLock);
    s_periodicTask = NULL;
    taskEXIT_CRITICAL(&s_periodicLock);
    vTaskDelete(NULL);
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

/* Software reset through esp_restart(). Does not return: the caller must have
 * finished writing any pending reply first. */
void platformReboot(void) {
    esp_restart();
}

/* Truncated to 32 bits; use unsigned subtraction for interval measurement so
 * that the ~71 minute wrap is handled: (uint32_t)(now - start). */
uint32_t platformMicros(void) {
    return (uint32_t)esp_timer_get_time();
}

/* Phase 0 CPU-vs-blocked measurement (docs/fc/performance-remediation-plan.md):
 * the mcycle CSR is a free-running per-core CPU clock, independent of wall
 * time, so a task blocked in a driver shows near-zero delta. */
uint32_t platformCpuCycles(void) {
    return (uint32_t)esp_cpu_get_cycle_count();
}

uint32_t platformCpuCyclesPerUs(void) {
    return (uint32_t)(esp_clk_cpu_freq() / 1000000);
}

bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg) {
    uint32_t ticks;

    if (hz == 0U || hz > PLATFORM_PERIODIC_MAX_HZ || fn == NULL) {
        return false;
    }

    /* Period in ticks, rounded to nearest and clamped to at least one.
     * At CONFIG_FREERTOS_HZ=1000 (sdkconfig.fc_s3_gy87) the 1000 Hz ceiling is
     * exactly one tick and the current 250 Hz base rate is four ticks. */
    ticks = (configTICK_RATE_HZ + hz / 2U) / hz;
    if (ticks == 0U) {
        ticks = 1U;
    }

    taskENTER_CRITICAL(&s_periodicLock);
    if (s_periodicRunning || s_periodicTask != NULL) {
        taskEXIT_CRITICAL(&s_periodicLock);
        return false;
    }
    /* Publish the callback and period before the task exists, so the first
     * tick cannot observe them unset. */
    s_periodicFn = fn;
    s_periodicArg = arg;
    s_periodicPeriodTicks = (TickType_t)ticks;
    s_periodicRunning = true;
    taskEXIT_CRITICAL(&s_periodicLock);

    if (xTaskCreate(periodicTask, PLATFORM_PERIODIC_TASK_NAME,
                    PLATFORM_PERIODIC_TASK_STACK, NULL,
                    PLATFORM_PERIODIC_TASK_PRIORITY, &s_periodicTask) != pdPASS) {
        taskENTER_CRITICAL(&s_periodicLock);
        s_periodicRunning = false;
        s_periodicTask = NULL;
        taskEXIT_CRITICAL(&s_periodicLock);
        return false;
    }
    return true;
}

bool platformPeriodicTaskInfo(uint32_t *stackFreeBytes, uint32_t *priority) {
    TaskHandle_t task;
    bool running = false;

    /*
     * Query under the same lock that guards the handle so a concurrent
     * platformPeriodicStop() cannot delete the task between the read and the
     * FreeRTOS calls below. The self-delete path clears the handle before
     * vTaskDelete(NULL), so a non-NULL handle is alive here.
     */
    taskENTER_CRITICAL(&s_periodicLock);
    task = s_periodicTask;
    if (task != NULL) {
        /* uxTaskGetStackHighWaterMark() counts words, not bytes. */
        if (stackFreeBytes != NULL) {
            *stackFreeBytes = (uint32_t)uxTaskGetStackHighWaterMark(task) *
                              (uint32_t)sizeof(StackType_t);
        }
        if (priority != NULL) {
            *priority = (uint32_t)uxTaskPriorityGet(task);
        }
        running = true;
    }
    taskEXIT_CRITICAL(&s_periodicLock);
    return running;
}

bool platformPeriodicStop(void) {
    TaskHandle_t task;
    TaskHandle_t current = xTaskGetCurrentTaskHandle();

    /*
     * Transfer ownership of the handle under the lock, then delete outside of
     * it. From inside the callback (current == s_periodicTask) only clear the
     * run flag: the loop notices and self-deletes after the callback returns.
     */
    taskENTER_CRITICAL(&s_periodicLock);
    s_periodicRunning = false;
    task = s_periodicTask;
    if (task != current) {
        s_periodicTask = NULL;
    }
    taskEXIT_CRITICAL(&s_periodicLock);

    if (task != NULL && task != current) {
        vTaskDelete(task);
    }
    return true;
}
