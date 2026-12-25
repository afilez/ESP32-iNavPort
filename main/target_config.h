/*
 * Build-time port bindings for each TARGET instance.
 *
 * A TARGET name encodes the platform and the protocol-to-link assignment.
 * Bindings are fixed at build time; runtime code only reads these macros.
 *
 * Port numbers are virtual: 0 = first UART, 1 = second UART, 2 = target
 * third UART (LP UART on C6, third HP UART on S3).  -1 means unbound.
 *
 * Per-board bindings live in main/targets/<TARGET>.h; macros shared verbatim
 * by the ESP32-C6 boards live in main/targets/esp32c6_common.h.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#include "config/feature_map.h"
#include "pwm/output_slot.h"
#include "uart/uart_config.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#include "targets/esp32c6_common.h"
#include "targets/FC_C6_GY87.h"

#elif defined(CONFIG_TARGET_FC_S3_GY87)
#include "targets/FC_S3_GY87.h"

#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
#include "targets/FC_C6_NOGYRO.h"

#else

#error "No TARGET selected (define CONFIG_TARGET_FC_C6_GY87, CONFIG_TARGET_FC_S3_GY87 or CONFIG_TARGET_FC_C6_NOGYRO)"

#endif

/*
 * Legacy fallbacks for the newer output-model and capability macros.  The
 * legacy targets leave these undefined and keep their original behaviour;
 * FC_C6_NOGYRO defines them in its target header.
 */
#ifndef TARGET_OUTPUT_MODEL_CANDIDATE_S
#define TARGET_OUTPUT_MODEL_CANDIDATE_S 0
#endif
#ifndef TARGET_SENSOR_SUPPORT
#define TARGET_SENSOR_SUPPORT 1
#endif
#ifndef TARGET_I2C_SUPPORT
#define TARGET_I2C_SUPPORT 1
#endif

/*
 * Third HP UART defaults for targets that expose a third HP controller.
 * C6 leaves this disabled and maps virtual port 2 to the LP UART instead.
 * The pins are unassigned unless the target sets them.
 */
#ifndef TARGET_PORT2_ENABLE
#define TARGET_PORT2_ENABLE     0
#endif
#ifndef TARGET_PORT2_BAUD
#define TARGET_PORT2_BAUD       115200
#endif
#ifndef TARGET_PORT2_TX
#define TARGET_PORT2_TX         (-1)
#endif
#ifndef TARGET_PORT2_RX
#define TARGET_PORT2_RX         (-1)
#endif
#ifndef TARGET_PORT2_RX_BUF
#define TARGET_PORT2_RX_BUF     UART_BUF_MSP_SIZE
#endif
#ifndef TARGET_PORT2_TX_BUF
#define TARGET_PORT2_TX_BUF     0
#endif

/*
 * LP UART TX: capability and default request are separate facts.
 *
 * TARGET_LP_UART_TX is the capability only: the LP IO MUX TX pad number when
 * the board exposes a configurable pad, or -1 when there is no pad at all.
 * It never means "allocated to PWM", "RX-only target" or "TX impossible".
 *
 * TARGET_LP_UART_TX_ENABLE is the per-target default request for that pad:
 * 0 leaves the pad free (normally in the default PWM pool), 1 makes the LP
 * UART driver claim it at init.  A target that needs duplex LP traffic sets
 * this to 1; the capability value alone never makes the pin owned.
 */
#ifndef TARGET_LP_UART_TX_ENABLE
#define TARGET_LP_UART_TX_ENABLE 0
#endif

/*
 * Number of entries in TARGET_PWM_CHANNEL_MAP.  It equals the build-time PWM
 * count; no target grows its output pool at runtime.
 */
#ifdef TARGET_PWM_CHANNELS
#ifndef TARGET_PWM_CHANNEL_MAP_COUNT
#define TARGET_PWM_CHANNEL_MAP_COUNT TARGET_PWM_CHANNELS
#endif
#endif
