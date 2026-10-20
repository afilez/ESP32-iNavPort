/*
 * Build-time port bindings for each TARGET instance.
 *
 * A TARGET name encodes the platform and the protocol-to-link assignment.
 * Bindings are fixed at build time; runtime code only reads these macros.
 *
 * Port numbers are logical: 0 = first HP UART, 1 = second HP UART.
 * -1 means the protocol is not bound on this target.
 */

#pragma once

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

#if defined(CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS)

/* ESP32-C6, first instance:
 *   LP UART  <- MSP airspeed sensor (RX only, fixed pads: RX GPIO4)
 *   UART0    -> IBUS receiver telemetry (115200 8N1, GPIO16 TX / GPIO17 RX)
 */
#define TARGET_NAME             "ESP32C6_LP_MSP_0_IBUS"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT1_ENABLE     0

#define TARGET_MSP_PORT         (-1)      /* MSP input lives on the LP UART */
#define TARGET_CRSF_PORT        (-1)
#define TARGET_IBUS_PORT        0

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5         /* fixed LP IO MUX pad, unused here */
#define TARGET_LP_UART_RX       4         /* fixed LP IO MUX pad, sensor TX */

#elif defined(CONFIG_TARGET_ESP32C6)

/* ESP32-C6 generic instance (previous default, kept for comparison):
 *   UART0 <- MSP airspeed (115200), UART1 -> CRSF/IBUS (420000)
 */
#define TARGET_NAME             "ESP32C6"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       420000
#define TARGET_PORT1_TX         8
#define TARGET_PORT1_RX         9

#define TARGET_MSP_PORT         0
#define TARGET_CRSF_PORT        1
#define TARGET_IBUS_PORT        1

#define TARGET_LP_UART          0

#elif defined(TARGET_STM32F401)

/* STM32F401/F411: USART1 <- MSP (115200), USART2 -> CRSF/IBUS (420000) */
#define TARGET_NAME             "STM32F401"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         9         /* PA9  */
#define TARGET_PORT0_RX         10        /* PA10 */
#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       420000
#define TARGET_PORT1_TX         2         /* PA2  */
#define TARGET_PORT1_RX         3         /* PA3  */

#define TARGET_MSP_PORT         0
#define TARGET_CRSF_PORT        1
#define TARGET_IBUS_PORT        1

#define TARGET_LP_UART          0

#else

#error "No TARGET selected (define CONFIG_TARGET_* or TARGET_STM32F401)"

#endif
