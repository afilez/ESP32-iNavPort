/*
 * UART Hardware Abstraction Layer
 *
 * Abstracts UART operations across ESP32-C6 (ESP-IDF) and
 * STM32F401 (bare-metal) platforms. Protocol code uses this layer
 * instead of platform-specific drivers.
 *
 * Types are prefixed with hal_ because ESP-IDF's driver/uart.h already
 * defines uart_config_t and UART_NUM_x.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef void *uart_handle_t;

/* Numeric values shared with uart_config.h; the HAL maps them per platform. */
#define HAL_UART_DATA_BITS_8 8u
#define HAL_UART_PARITY_NONE 0u
#define HAL_UART_PARITY_EVEN 1u
#define HAL_UART_STOP_BITS_1 1u
#define HAL_UART_STOP_BITS_2 2u

typedef struct {
    uint32_t baud_rate;
    uint32_t data_bits;
    uint32_t parity;
    uint32_t stop_bits;
    uint32_t flow_control;
    bool     rx_invert;
    bool     tx_invert;
    uint32_t pin_tx;
    uint32_t pin_rx;
    uint32_t pin_rts;
    uint32_t pin_cts;
} hal_uart_config_t;

typedef enum {
    HAL_UART_NUM_0 = 0,
    HAL_UART_NUM_1 = 1,
    HAL_UART_NUM_2 = 2,
    HAL_UART_NUM_MAX
} hal_uart_num_t;

bool halUartCreate(hal_uart_num_t num, const hal_uart_config_t *cfg);
int  halUartWrite(hal_uart_num_t num, const uint8_t *data, size_t len);
int  halUartRead(hal_uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs);
void halUartDeinit(hal_uart_num_t num);
bool halUartSetBaudRate(hal_uart_num_t num, uint32_t baud);

typedef struct {
    int (*read)(uint8_t *buf, int cap);
    int (*write)(const uint8_t *buf, int len);
} cliPassthroughIo_t;
