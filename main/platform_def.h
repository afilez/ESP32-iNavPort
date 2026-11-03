/*
 * Platform definitions for sensor converter targets.
 *
 * Auto-detects build system: ESP-IDF reads CONFIG_TARGET_ from sdkconfig,
 * other toolchains require explicit #define or compile flag.
 *
 * TARGET_ESP32C6 / TARGET_STM32F401 are platform macros.  The target selector
 * for the bare-metal STM32 board is TARGET_BRG_F401_MSP_CRSF; it implies the
 * platform macro so nothing under hw/ or stm32f401/ has to know target names.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#if defined(TARGET_STM32F401) || defined(CONFIG_TARGET_BRG_F401_MSP_CRSF) || defined(TARGET_BRG_F401_MSP_CRSF)
#ifndef TARGET_STM32F401
#define TARGET_STM32F401
#endif

#elif defined(CONFIG_TARGET_FC_C6_GY87)
#ifndef TARGET_ESP32C6
#define TARGET_ESP32C6
#endif
#ifndef TARGET_FC_C6_GY87
#define TARGET_FC_C6_GY87
#endif
#ifndef TARGET_FC_APP
#define TARGET_FC_APP
#endif

#elif defined(CONFIG_TARGET_BRG_C6_MSP_CRSF) || defined(CONFIG_TARGET_BRG_C6_LP_MSP_0_IBUS) || defined(CONFIG_TARGET_BRG_C6_LP_MSP_CRSF2_PWM) || defined(CONFIG_TARGET_BRG_C6_LP_MSP_CRSF_IBUS_PWM) || defined(CONFIG_TARGET_BRG_C6_LP_MSP_IBUS2_PWM)
#ifndef TARGET_ESP32C6
#define TARGET_ESP32C6
#endif
#endif /* CONFIG_TARGET_* */

/*
 * No implicit platform: a build that selects no TARGET must fail loudly
 * instead of silently picking a board.
 */
#if !defined(TARGET_ESP32C6) && !defined(TARGET_STM32F401)
#error "No TARGET selected (define CONFIG_TARGET_* or TARGET_BRG_F401_MSP_CRSF)"
#endif
