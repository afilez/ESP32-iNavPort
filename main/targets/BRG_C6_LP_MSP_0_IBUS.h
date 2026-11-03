/*
 * Target BRG_C6_LP_MSP_0_IBUS.
 *
 * ESP32-C6, first instance:
 *   LP UART  <- MSP airspeed sensor (RX only, fixed pads: RX GPIO4)
 *   UART0    -> IBUS receiver telemetry (115200 8N1, GPIO16 TX / GPIO17 RX)
 */

#pragma once

#define TARGET_NAME             "BRG_C6_LP_MSP_0_IBUS"

#define TARGET_PORT0_BAUD       115200
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_MSP_SIZE
#define TARGET_PORT1_ENABLE     0
#define TARGET_PORT1_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_MSP_PORT         (-1)      /* MSP input lives on the LP UART */
#define TARGET_CRSF_PORT        (-1)
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_IBUS_PORT        0
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   0
#define TARGET_RC_SOURCE_IBUS   0

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5         /* fixed LP IO MUX pad, unused here */
#define TARGET_LP_UART_RX       4         /* fixed LP IO MUX pad, sensor TX */
