/*
 * UART Manager Implementation using platform HAL (ESP32-C6).
 */

#include "platform_def.h"
#include "uart.h"

#include <string.h>

static bool s_mspInit = false;
static bool s_crsfInit = false;
static bool s_ibusInit = false;

bool uartInit(void) {
    s_mspInit = false;
    s_crsfInit = false;

    uart_config_t mspCfg = {
        .baud_rate = 57600,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    };

    if (uart_param_config(UART_NUM_0, &mspCfg) != ESP_OK) return false;
    if (uart_set_pin(UART_NUM_0, 16, 17, UART_PIN_NO_USE, UART_PIN_NO_USE) != ESP_OK) return false;
    if (uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0) != ESP_OK) return false;
    s_mspInit = true;

    uart_config_t crsfCfg = {
        .baud_rate = 420000,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    };

    if (uart_param_config(UART_NUM_1, &crsfCfg) != ESP_OK) return false;
    if (uart_set_pin(UART_NUM_1, 8, 9, UART_PIN_NO_USE, UART_PIN_NO_USE) != ESP_OK) return false;
    if (uart_driver_install(UART_NUM_1, 2048, 0, 0, NULL, 0) != ESP_OK) return false;
    s_crsfInit = true;

    s_ibusInit = true;

    return true;
}

void uartDeinit(void) {
    if (s_mspInit) { uart_driver_delete(UART_NUM_0); s_mspInit = false; }
    if (s_crsfInit) { uart_driver_delete(UART_NUM_1); s_crsfInit = false; }
}

int uartWriteMSP(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_0, data, len);
}

int uartWriteCRSF(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_1, data, len);
}

int uartReadMSP(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_0, buf, 256, pdMS_TO_TICKS(timeoutMs));
}

int uartReadCRSF(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_1, buf, 2048, pdMS_TO_TICKS(timeoutMs));
}

uart_port_t uartGetMSP(void) {
    return UART_NUM_0;
}

uart_port_t uartGetCRSF(void) {
    return UART_NUM_1;
}

int uartWriteIBUS(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_1, data, len);
}

int uartReadIBUS(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_1, buf, 2048, pdMS_TO_TICKS(timeoutMs));
}

uart_port_t uartGetIBUS(void) {
    return UART_NUM_1;
}
