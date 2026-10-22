/*
 * Platform abstraction layer.
 *
 * Defines platform-specific macros and configurations
 * using preprocessor macros to switch between targets.
 */

#pragma once

#include <stdint.h>
#include "platform_def.h"

#ifndef TARGET_PLATFORM
#define TARGET_PLATFORM "esp32c6"
#endif

#ifdef TARGET_ESP32C6
#define PLATFORM_ID "ESP32-C6"

#elif defined(TARGET_STM32F401)
#define PLATFORM_ID "STM32F401"

#else
#error "Unsupported target platform. Define TARGET_ESP32C6 or TARGET_STM32F401"
#endif

/*
 * Platform init function — must be provided by the platform target.
 * Called once at startup after bridge/uart init.
 */
void platformInit(void);

/* Delay for at least `ms` milliseconds (bare-metal targets without RTOS). */
void platformDelayMs(uint32_t ms);

/* Monotonic millisecond counter, wraps at 2^32. */
uint32_t platformMillis(void);

/* Monotonic microsecond counter, wraps at 2^32 (about 71 minutes).
 * Compare two samples with unsigned subtraction:
 *   (uint32_t)(nowUs - startUs) >= intervalUs
 * A direct `nowUs > deadlineUs` comparison is not wrap-safe. */
uint32_t platformMicros(void);
