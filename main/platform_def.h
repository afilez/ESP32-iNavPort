/*
 * Platform definitions for sensor converter targets.
 *
 * Auto-detects build system: ESP-IDF reads CONFIG_TARGET_ from sdkconfig,
 * other toolchains require explicit #define or compile flag.
 */

#pragma once

#ifdef CONFIG_TARGET_STM32F401
#define TARGET_STM32F401

#elif defined(CONFIG_TARGET_ESP32C6)
#define TARGET_ESP32C6

#endif /* CONFIG_TARGET_* */

/* Manual override fallback for non-ESP-IDF toolchains: default to ESP32-C6 if nothing set */
#if !defined(TARGET_ESP32C6) && !defined(TARGET_STM32F401)
#define TARGET_ESP32C6
#endif /* manual fallback */
