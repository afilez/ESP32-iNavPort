/*
 * UART Hardware Abstraction Layer
 *
 * Abstracts UART operations across ESP32-C6 (ESP-IDF) and
 * STM32F401 (HAL) platforms. Protocol code uses this layer
 * instead of platform-specific drivers.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void *uart_handle_t;

typedef struct {
    uint32_t baud_rate;
    uint32_t data_bits;
    uint32_t parity;
    uint32_t stop_bits;
    uint32_t flow_control;
    uint32_t pin_tx;
    uint32_t pin_rx;
    uint32_t pin_rts;
    uint32_t pin_cts;
} uart_config_t;

typedef enum {
    UART_NUM_0 = 0,
    UART_NUM_1 = 1,
    UART_NUM_MAX
} uart_num_t;

bool halUartCreate(uart_num_t num, const uart_config_t *cfg);
int  halUartWrite(uart_num_t num, const uint8_t *data, size_t len);
int  halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs);
void halUartDeinit(uart_num_t num);
