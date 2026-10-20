/*
 * UART buffers and legacy baud constants.
 *
 * Port numbers, pins and protocol bindings live in target_config.h.
 * Protocol drivers use the uart_manager accessors, which map to the
 * port bound by the selected TARGET.
 */

#pragma once

#include <stdint.h>

/* MSP frame working buffer, also used as the RX buffer of port 0. */
#define UART_BUF_MSP_SIZE  256
/* CRSF maximum frame is 64 bytes; keep a generous RX buffer for port 1. */
#define UART_BUF_CRSF_SIZE 2048
/* iBUS requests are 4 bytes; keep room for a short burst. */
#define UART_BUF_IBUS_SIZE 64
