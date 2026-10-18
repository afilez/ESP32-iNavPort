/*
 * ESP32-C6 UART HAL implementation using ESP-IDF drivers.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/uart.h"

typedef enum { UART_NUM_0 = 0, UART_NUM_1 = 1, UART_NUM_MAX } uart_num_t;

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

static esp_err_t esp32UartParamConfig(uart_num_t num, const uart_config_t *cfg) {
    uart_config_t idfCfg = {
        .baud_rate = (int)cfg->baud_rate,
        .data_bits = cfg->data_bits,
        .parity    = cfg->parity,
        .stop_bits = cfg->stop_bits,
        .flow_ctrl = cfg->flow_control,
        .source_clk = UART_SCLK_DEFAULT,
    };
    return uart_param_config(num, &idfCfg);
}

static esp_err_t esp32UartSetPin(uart_num_t num, uint32_t tx, uint32_t rx, uint32_t rts, uint32_t cts) {
    return uart_set_pin(num,
        tx == 0xFFFFFFFF ? (gpio_num_t)-1 : (gpio_num_t)tx,
        rx == 0xFFFFFFFF ? (gpio_num_t)-1 : (gpio_num_t)rx,
        rts == 0xFFFFFFFF ? (gpio_num_t)-1 : (gpio_num_t)rts,
        cts == 0xFFFFFFFF ? (gpio_num_t)-1 : (gpio_num_t)cts);
}

bool halUartCreate(uart_num_t num, const uart_config_t *cfg) {
    if (num != UART_NUM_0 && num != UART_NUM_1) return false;
    if (uart_driver_install(num, 0, 0, 0, NULL, 0) != ESP_OK) return false;
    if (esp32UartParamConfig(num, cfg) != ESP_OK) return false;
    if (esp32UartSetPin(num, cfg->pin_tx, cfg->pin_rx, cfg->pin_rts, cfg->pin_cts) != ESP_OK) return false;
    return true;
}

int halUartWrite(uart_num_t num, const uint8_t *data, size_t len) {
    return uart_write_bytes(num, data, len);
}

int halUartRead(uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) {
    return uart_read_bytes(num, buf, bufLen, pdMS_TO_TICKS(timeoutMs));
}

void halUartDeinit(uart_num_t num) {
    uart_driver_delete(num);
}
