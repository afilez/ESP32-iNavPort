/*
 * UART Manager Implementation.
 *
 * Provides platform-aware UART management for MSP (sensor) and
 * CRSF/IBUS (telemetry) protocols.
 *
 * Targets: ESP32-C6 (ESP-IDF) and STM32F401 (HAL).
 */

#include "platform_def.h"
#include "uart_config.h"

#include <string.h>

#ifdef TARGET_ESP32C6

#include "driver/uart.h"

static bool s_mspInit = false;
static bool s_crsfInit = false;
static bool s_ibusInit = false;

bool uartInit(void) {
    s_mspInit = false;
    s_crsfInit = false;
    s_ibusInit = false;

    /* UART0: MSP sensor (57600 baud, GPIO16/17) */
    uart_config_t uartCfg = {
        .baud_rate = UART_BAUD_MSP,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
    };

    if (uart_param_config(UART_NUM_0, &uartCfg) != ESP_OK) return false;
    if (uart_set_pin(UART_NUM_0, UART_PIN_MSP_TX, UART_PIN_MSP_RX,
                     UART_PIN_NO_USE, UART_PIN_NO_USE) != ESP_OK) return false;
    if (uart_driver_install(UART_NUM_0, UART_BUF_MSP_SIZE, 0, 0, NULL, 0) != ESP_OK) return false;
    s_mspInit = true;

    /* UART1: CRSF/IBUS telemetry (420000 baud, GPIO8/9) */
    uartCfg.baud_rate = UART_BAUD_CRSF;
    if (uart_param_config(UART_NUM_1, &uartCfg) != ESP_OK) return false;
    if (uart_set_pin(UART_NUM_1, UART_PIN_CRSF_TX, UART_PIN_CRSF_RX,
                     UART_PIN_NO_USE, UART_PIN_NO_USE) != ESP_OK) return false;
    if (uart_driver_install(UART_NUM_1, UART_BUF_CRSF_SIZE, 0, 0, NULL, 0) != ESP_OK) return false;
    s_crsfInit = true;
    s_ibusInit = true;

    return true;
}

void uartDeinit(void) {
    if (s_mspInit)  { uart_driver_delete(UART_NUM_0);  s_mspInit = false; }
    if (s_crsfInit) { uart_driver_delete(UART_NUM_1);  s_crsfInit = false; }
}

int uartWriteMSP(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_0, data, len);
}

int uartWriteCRSF(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_1, data, len);
}

int uartReadMSP(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_0, buf, UART_BUF_MSP_SIZE, pdMS_TO_TICKS(timeoutMs));
}

int uartReadCRSF(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_1, buf, UART_BUF_CRSF_SIZE, pdMS_TO_TICKS(timeoutMs));
}

int uartWriteIBUS(const uint8_t *data, int len) {
    return uart_write_bytes(UART_NUM_1, data, len);
}

int uartReadIBUS(uint8_t *buf, int timeoutMs) {
    return uart_read_bytes(UART_NUM_1, buf, UART_BUF_CRSF_SIZE, pdMS_TO_TICKS(timeoutMs));
}

int uartGetMSP(void)  { return UART_NUM_0; }
int uartGetCRSF(void) { return UART_NUM_1; }
int uartGetIBUS(void) { return UART_NUM_1; }

#elif defined(TARGET_STM32F401)

#include "hal_uart.h"

static bool s_mspInit = false;
static bool s_crsfInit = false;
static bool s_ibusInit = false;

bool uartInit(void) {
    s_mspInit = false;
    s_crsfInit = false;
    s_ibusInit = false;

    /* UART1: MSP sensor (57600 baud, PA2/PA3) */
    uart_config_t uartCfg = {
        .baud_rate = UART_BAUD_MSP,
        .data_bits = 8,
        .parity    = 0,
        .stop_bits = 1,
        .flow_ctrl = 0,
        .pin_tx    = 2,   /* PA2 */
        .pin_rx    = 3,   /* PA3 */
        .pin_rts   = 0xFF,
        .pin_cts   = 0xFF,
    };

    if (!halUartCreate(UART_NUM_1, &uartCfg)) return false;
    s_mspInit = true;

    /* UART2: CRSF/IBUS telemetry (420000 baud, PA9/PA10) */
    uartCfg.baud_rate = UART_BAUD_CRSF;
    uartCfg.pin_tx    = 9;   /* PA9 */
    uartCfg.pin_rx    = 10;  /* PA10 */

    if (!halUartCreate(UART_NUM_2, &uartCfg)) return false;
    s_crsfInit = true;
    s_ibusInit = true;

    return true;
}

void uartDeinit(void) {
    if (s_mspInit)  { halUartDeinit(UART_NUM_1); s_mspInit = false; }
    if (s_crsfInit) { halUartDeinit(UART_NUM_2); s_crsfInit = false; }
}

int uartWriteMSP(const uint8_t *data, int len) {
    return halUartWrite(UART_NUM_1, data, len);
}

int uartWriteCRSF(const uint8_t *data, int len) {
    return halUartWrite(UART_NUM_2, data, len);
}

int uartReadMSP(uint8_t *buf, int timeoutMs) {
    return halUartRead(UART_NUM_1, buf, 256, timeoutMs);
}

int uartReadCRSF(uint8_t *buf, int timeoutMs) {
    return halUartRead(UART_NUM_2, buf, 2048, timeoutMs);
}

int uartWriteIBUS(const uint8_t *data, int len) {
    return halUartWrite(UART_NUM_2, data, len);
}

int uartReadIBUS(uint8_t *buf, int timeoutMs) {
    return halUartRead(UART_NUM_2, buf, 2048, timeoutMs);
}

int uartGetMSP(void)  { return UART_NUM_1; }
int uartGetCRSF(void) { return UART_NUM_2; }
int uartGetIBUS(void) { return UART_NUM_2; }

#endif /* TARGET_* */
