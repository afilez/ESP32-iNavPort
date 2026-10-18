/*
 * UART Configuration for sensor converter.
 *
 * UART0: MSP sensor at 57600 bps
 * UART1: CRSF/IBUS telemetry port
 */

#pragma once

#include <stdint.h>

/* Port selection */
#define UART_PORT_MSP      0
#define UART_PORT_CRSF     1
#define UART_PORT_IBUS     1

/* Physical pin assignments (ESP32-C6) */
#define UART_PIN_MSP_TX    16
#define UART_PIN_MSP_RX    17
#define UART_PIN_CRSF_TX   8
#define UART_PIN_CRSF_RX   9

/* Baud rates */
#define UART_BAUD_MSP      57600
#define UART_BAUD_CRSF     420000
#define UART_BAUD_IBUS     115200

/* RX buffer sizes */
#define UART_BUF_MSP_SIZE  256
#define UART_BUF_CRSF_SIZE 2048
