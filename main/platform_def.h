/*
 * Platform definitions for sensor converter targets.
 *
 * Auto-detects build system: ESP-IDF reads CONFIG_TARGET_ from sdkconfig,
 * other toolchains require explicit #define or compile flag.
 *
 * TARGET_ESP32C6 / TARGET_STM32F401 are platform macros.  FC_C6_GY87 is the
 * only build-time target selector; TARGET_STM32F401 remains a platform macro
 * for the standalone bare-metal tree but has no target selector.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_TARGET_FC_C6_GY87)
#ifndef TARGET_ESP32C6
#define TARGET_ESP32C6
#endif
#ifndef TARGET_FC_C6_GY87
#define TARGET_FC_C6_GY87
#endif
#ifndef TARGET_FC_APP
#define TARGET_FC_APP
#endif
#endif /* CONFIG_TARGET_* */

/*
 * No implicit platform: a build that selects no TARGET must fail loudly
 * instead of silently picking a board.
 */
#if !defined(TARGET_ESP32C6) && !defined(TARGET_STM32F401)
#error "No TARGET selected (define CONFIG_TARGET_FC_C6_GY87)"
#endif
