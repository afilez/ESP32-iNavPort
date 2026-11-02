/*
 * Platform definitions for sensor converter targets.
 *
 * Auto-detects build system: ESP-IDF reads CONFIG_TARGET_ from sdkconfig,
 * other toolchains require explicit #define or compile flag.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#if defined(TARGET_STM32F401) || defined(CONFIG_TARGET_STM32F401)
#ifndef TARGET_STM32F401
#define TARGET_STM32F401
#endif

#elif defined(CONFIG_TARGET_FC_GY87)
#ifndef TARGET_ESP32C6
#define TARGET_ESP32C6
#endif
#ifndef TARGET_FC_GY87
#define TARGET_FC_GY87
#endif
#ifndef TARGET_FC_APP
#define TARGET_FC_APP
#endif

#elif defined(CONFIG_TARGET_ESP32C6) || defined(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS) || defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF2_PWM) || defined(CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM) || defined(CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM)
#ifndef TARGET_ESP32C6
#define TARGET_ESP32C6
#endif
#endif /* CONFIG_TARGET_* */

/* Manual override fallback for non-ESP-IDF toolchains: default to ESP32-C6 if nothing set */
#if !defined(TARGET_ESP32C6) && !defined(TARGET_STM32F401)
#define TARGET_ESP32C6
#endif /* manual fallback */
