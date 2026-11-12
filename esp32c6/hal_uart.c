/*
 * ESP32-C6 UART HAL implementation using ESP-IDF drivers.
 *
 * HAL types are distinct from ESP-IDF's uart_config_t / UART_NUM_x,
 * so both headers can be included in this translation unit.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "hal_uart.h"

#define HAL_PIN_UNUSED 0xFFFFFFFFUL

static uart_word_length_t halToWordLength(uint32_t bits) {
    switch (bits) {
        case 5:  return UART_DATA_5_BITS;
        case 6:  return UART_DATA_6_BITS;
        case 7:  return UART_DATA_7_BITS;
        default: return UART_DATA_8_BITS;
    }
}

static uart_parity_t halToParity(uint32_t parity) {
    return parity == HAL_UART_PARITY_EVEN ? UART_PARITY_EVEN : UART_PARITY_DISABLE;
}

static uart_stop_bits_t halToStopBits(uint32_t stopBits) {
    return stopBits == HAL_UART_STOP_BITS_2 ? UART_STOP_BITS_2 : UART_STOP_BITS_1;
}

static gpio_num_t halToPin(uint32_t pin) {
    return pin == HAL_PIN_UNUSED ? (gpio_num_t)UART_PIN_NO_CHANGE : (gpio_num_t)pin;
}

static uint32_t halInvertMask(const hal_uart_config_t *cfg) {
    uint32_t mask = 0;

    if (cfg->rx_invert) mask |= UART_SIGNAL_RXD_INV;
    if (cfg->tx_invert) mask |= UART_SIGNAL_TXD_INV;
    return mask;
}

bool halUartCreate(hal_uart_num_t num, const hal_uart_config_t *cfg) {
    if (cfg == NULL) return false;
    if (num != HAL_UART_NUM_0 && num != HAL_UART_NUM_1 &&
        num != HAL_UART_NUM_2) return false;

    uart_port_t port = (uart_port_t)num;
    uart_config_t idfCfg = {
        .baud_rate = (int)cfg->baud_rate,
        .data_bits = halToWordLength(cfg->data_bits),
        .parity    = halToParity(cfg->parity),
        .stop_bits = halToStopBits(cfg->stop_bits),
        .flow_ctrl = cfg->flow_control ? UART_HW_FLOWCTRL_RTS : UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_param_config(port, &idfCfg) != ESP_OK) return false;
    if (uart_set_pin(port, halToPin(cfg->pin_tx), halToPin(cfg->pin_rx),
                     halToPin(cfg->pin_rts), halToPin(cfg->pin_cts)) != ESP_OK) return false;
    /* A 384-byte MSP2_INAV_SERVO_MIXER response must not be truncated at the
     * 128-byte TX FIFO boundary.  Give every HP UART a TX/RX ring. */
    if (uart_driver_install(port, 1024, 1024, 0, NULL, 0) != ESP_OK) return false;

    uint32_t invertMask = halInvertMask(cfg);
    if (invertMask != 0 && uart_set_line_inverse(port, invertMask) != ESP_OK) {
        return false;
    }
    return true;
}

int halUartWrite(hal_uart_num_t num, const uint8_t *data, size_t len) {
    if (num >= HAL_UART_NUM_MAX || data == NULL) return 0;
    return uart_write_bytes((uart_port_t)num, data, len);
}

int halUartRead(hal_uart_num_t num, uint8_t *buf, size_t bufLen, int timeoutMs) {
    if (num >= HAL_UART_NUM_MAX || buf == NULL) return 0;
    return uart_read_bytes((uart_port_t)num, buf, bufLen, pdMS_TO_TICKS(timeoutMs));
}


bool halUartSetBaudRate(hal_uart_num_t num, uint32_t baud) {
    if (num >= HAL_UART_NUM_MAX || baud == 0u) return false;
    uart_port_t port = (uart_port_t)num;
    if (uart_wait_tx_done(port, pdMS_TO_TICKS(100)) != ESP_OK) return false;
    return uart_set_baudrate(port, baud) == ESP_OK;
}

void halUartDeinit(hal_uart_num_t num) {
    if (num >= HAL_UART_NUM_MAX) return;
    uart_driver_delete((uart_port_t)num);
}
