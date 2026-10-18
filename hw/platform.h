/*
 * Platform abstraction layer.
 *
 * Defines platform-specific macros and configurations
 * using preprocessor macros to switch between targets.
 */

#pragma once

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
