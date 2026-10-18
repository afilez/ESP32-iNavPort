/*
 * UART Configuration for ESP32-C6.
 *
 * UART0 (GPIO16/17 fixed): MSP sensor at 57600 bps
 * UART1 (GPIO8/9 configurable): CRSF/IBUS telemetry at 420000 bps
 */

#pragma once

#include "driver/uart.h"

#define UART_PORT_MSP   UART_NUM_0
#define UART_PORT_CRSF  UART_NUM_1

#define UART_PIN_MSP_TX     16
#define UART_PIN_MSP_RX     17

#define UART_PIN_CRSF_TX    8
#define UART_PIN_CRSF_RX    9

#define UART_BAUD_MSP       57600
#define UART_BAUD_CRSF      420000

#define UART_BUF_MSP_SIZE   256
#define UART_BUF_CRSF_SIZE  2048
