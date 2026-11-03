/*
 * Build-time port bindings for each TARGET instance.
 *
 * A TARGET name encodes the platform and the protocol-to-link assignment.
 * Bindings are fixed at build time; runtime code only reads these macros.
 *
 * Port numbers are logical: 0 = HP UART0, 1 = HP UART1, 2 = HP UART2,
 * 3 = LP UART.  -1 means the protocol is not bound on this target.
 *
 * Per-board bindings live in main/targets/<TARGET>.h; macros shared verbatim
 * by the ESP32-C6 boards live in main/targets/esp32c6_common.h.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#include "pwm/output_slot.h"
#include "uart/uart_config.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#include "targets/esp32c6_common.h"
#include "targets/FC_C6_GY87.h"

#elif defined(CONFIG_TARGET_BRG_C6_LP_MSP_0_IBUS)
#include "targets/BRG_C6_LP_MSP_0_IBUS.h"

#elif defined(CONFIG_TARGET_BRG_C6_LP_MSP_CRSF2_PWM)
#include "targets/esp32c6_common.h"
#include "targets/BRG_C6_LP_MSP_CRSF2_PWM.h"

#elif defined(CONFIG_TARGET_BRG_C6_LP_MSP_CRSF_IBUS_PWM)
#include "targets/esp32c6_common.h"
#include "targets/BRG_C6_LP_MSP_CRSF_IBUS_PWM.h"

#elif defined(CONFIG_TARGET_BRG_C6_LP_MSP_IBUS2_PWM)
#include "targets/esp32c6_common.h"
#include "targets/BRG_C6_LP_MSP_IBUS2_PWM.h"

#elif defined(CONFIG_TARGET_BRG_C6_MSP_CRSF)
#include "targets/BRG_C6_MSP_CRSF.h"

#elif defined(TARGET_BRG_F401_MSP_CRSF)
#include "targets/BRG_F401_MSP_CRSF.h"

#else

#error "No TARGET selected (define CONFIG_TARGET_* or TARGET_BRG_F401_MSP_CRSF)"

#endif

/*
 * Third HP UART (logical port 2) defaults.  No target enables it: ESP32-C6
 * has two HP UART controllers (SOC_UART_HP_NUM == 2), and the third serial
 * controller is the LP UART (logical port 3).
 * The pins are unassigned; a target that enables the port must also set them.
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
#ifndef TARGET_PORT2_OPEN_DRAIN
#define TARGET_PORT2_OPEN_DRAIN 0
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
