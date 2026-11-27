/*
 * Platform abstraction layer.
 *
 * Defines platform-specific macros and configurations
 * using preprocessor macros to switch between targets.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "platform_def.h"

/* Highest periodic rate accepted by platformPeriodicStart(). */
#define PLATFORM_PERIODIC_MAX_HZ 1000U

#ifndef TARGET_PLATFORM
#define TARGET_PLATFORM "esp32c6"
#endif

#ifdef TARGET_ESP32C6
#define PLATFORM_ID "ESP32-C6"

#elif defined(TARGET_ESP32S3)
#define PLATFORM_ID "ESP32-S3"

#elif defined(TARGET_STM32F401)
#define PLATFORM_ID "STM32F401"

#else
#error "Unsupported target platform. Define TARGET_ESP32C6, TARGET_ESP32S3 or TARGET_STM32F401"
#endif

/*
 * Code/data placement attributes.
 *
 * Phase 1 of docs/fc/performance-remediation-plan.md moves the periodic hot
 * chain out of flash-mapped .flash.text into IRAM, and its constant tables out
 * of .flash.rodata into DRAM. ESP-IDF links .iram1 as IRAM text and .dram1 as
 * initialized DRAM data. The section attributes are only meaningful for the
 * RISC-V targets built by ESP-IDF; host tests select a target for their config
 * defaults but compile for the host, so they get empty macros. STM32 keeps its
 * own linker script and is likewise left empty.
 *
 * main/ must not include esp_attr.h (check_fixed.sh rejects esp_* includes),
 * so the placement lives here in hw/.
 */
#if (defined(TARGET_ESP32C6) || defined(TARGET_ESP32S3)) && defined(ESP_PLATFORM)
#define FC_HOT_CODE __attribute__((section(".iram1")))
#define FC_HOT_RODATA __attribute__((section(".dram1")))
#else
#define FC_HOT_CODE
#define FC_HOT_RODATA
#endif

/* Keep a deliberately cold branch out of a hot function's IRAM body. */
#define FC_COLD_CODE __attribute__((noinline))

/*
 * Platform init function — must be provided by the platform target.
 * Called once at startup after bridge/uart init.
 */
void platformInit(void);

/* Delay for at least `ms` milliseconds (bare-metal targets without RTOS). */
void platformDelayMs(uint32_t ms);

/* Restart the controller. Never returns on targets with a reset controller
 * (ESP32-C6 esp_restart(), STM32 AIRCR SYSRESETREQ). Host test backends only
 * record that a reboot was requested so tests can observe the call. */
void platformReboot(void);

/* Monotonic millisecond counter, wraps at 2^32. */
uint32_t platformMillis(void);

/* Monotonic microsecond counter, wraps at 2^32 (about 71 minutes).
 * Compare two samples with unsigned subtraction:
 *   (uint32_t)(nowUs - startUs) >= intervalUs
 * A direct `nowUs > deadlineUs` comparison is not wrap-safe. */
uint32_t platformMicros(void);

/* Raw CPU cycle counter, wraps at 2^32 like platformMicros(). Sample deltas
 * with unsigned subtraction: (uint32_t)(endCycles - startCycles). This is the
 * Phase 0 measurement source in docs/fc/performance-remediation-plan.md: the
 * scheduler measures task CPU time from it, separately from wall time, so a
 * blocked task does not show up as CPU load. */
uint32_t platformCpuCycles(void);

/* CPU clock expressed as cycles per microsecond. Divide an accumulated cycle
 * delta by this value to obtain CPU microseconds. Returns 0 only if the
 * platform cannot determine its clock; callers must guard the division. */
uint32_t platformCpuCyclesPerUs(void);

typedef void (*platformPeriodicFn)(void *arg);

/* Start the single periodic callback at `hz`. Returns false for hz 0, a rate
 * above PLATFORM_PERIODIC_MAX_HZ, a NULL callback, an already running timer or
 * a timer that cannot be created. The callback runs from the platform timer
 * task and must not block, allocate or print. */
bool platformPeriodicStart(uint32_t hz, platformPeriodicFn fn, void *arg);

/* Stop the periodic callback. Idempotent; returns true when no timer remains
 * running. */
bool platformPeriodicStop(void);

/* Diagnostics for the dedicated periodic task. Writes the minimum free stack
 * (high-water mark left, in bytes) and the task priority. Both outputs are
 * optional and left untouched when NULL. Returns false when the task is not
 * running or the backend has no FreeRTOS task (the host mock returns false). */
bool platformPeriodicTaskInfo(uint32_t *stackFreeBytes, uint32_t *priority);
