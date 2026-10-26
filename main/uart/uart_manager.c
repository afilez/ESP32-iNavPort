/*
 * UART Manager Implementation.
 *
 * Protocol accessors map to the port bound by the selected TARGET
 * (see target_config.h). Unbound protocols return 0 and never touch a port.
 */

#include "platform_def.h"
#include "target_config.h"
#include "uart_config.h"

static uartRuntimeConfig_t s_runtimeView;

void uartSetPortConfig(const portConfig_t *cfg)
{
    (void)uartRuntimeConfigFromPorts(&s_runtimeView, cfg);
}

#ifdef TARGET_ESP32C6

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_private/gpio.h"
#if TARGET_LP_UART
#include "lp_uart_msp.h"
#endif

/* Legacy targets do not define these; the defaults keep their UART setup
 * identical (no TX ring buffer, push-pull TX). */
#ifndef TARGET_PORT0_TX_BUF
#define TARGET_PORT0_TX_BUF 0
#endif
#ifndef TARGET_PORT1_TX_BUF
#define TARGET_PORT1_TX_BUF 0
#endif
#ifndef TARGET_PORT0_OPEN_DRAIN
#define TARGET_PORT0_OPEN_DRAIN 0
#endif
#ifndef TARGET_PORT1_OPEN_DRAIN
#define TARGET_PORT1_OPEN_DRAIN 0
#endif

static const char *TAG = "uart_manager";

static bool s_port0Init;
static bool s_port1Init;

static bool initUartPort(int num, uint32_t baud, int pinTx, int pinRx, int rxBufSize,
                         int txBufSize, bool openDrain)
{
    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_param_config((uart_port_t)num, &cfg) != ESP_OK) return false;
    if (uart_set_pin((uart_port_t)num, pinTx, pinRx,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
    if (uart_driver_install((uart_port_t)num, rxBufSize, txBufSize, 0, NULL, 0) != ESP_OK) return false;

    if (pinRx >= 0) {
        /* Open-drain buses already have the external 10 kOhm pull-up.  Keep
         * RX high-impedance so the C6 does not add a second pull-up and fight
         * the bus idle level.  Legacy push-pull targets keep the old pull-up. */
        gpio_pull_mode_t pull = openDrain ? GPIO_FLOATING : GPIO_PULLUP_ONLY;
        (void)gpio_set_pull_mode((gpio_num_t)pinRx, pull);
    }
    if (openDrain && pinTx >= 0) {
        (void)gpio_set_pull_mode((gpio_num_t)pinTx, GPIO_FLOATING);
        esp_err_t err = gpio_od_enable((gpio_num_t)pinTx);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "port %d: open-drain on TX GPIO%d failed: %s",
                     num, pinTx, esp_err_to_name(err));
        }
    }
    return true;
}

bool uartInit(void)
{
    s_port0Init = false;
    s_port1Init = false;

    if (uartRuntimePortEnabled(&s_runtimeView, 0, true)) {
        if (!initUartPort(0, uartRuntimePortBaud(&s_runtimeView, 0, TARGET_PORT0_BAUD),
                          TARGET_PORT0_TX, TARGET_PORT0_RX, TARGET_PORT0_RX_BUF,
                          TARGET_PORT0_TX_BUF, TARGET_PORT0_OPEN_DRAIN != 0)) {
            return false;
        }
        s_port0Init = true;
    }

#if TARGET_PORT1_ENABLE
    if (uartRuntimePortEnabled(&s_runtimeView, 1, true)) {
        if (!initUartPort(1, uartRuntimePortBaud(&s_runtimeView, 1, TARGET_PORT1_BAUD),
                          TARGET_PORT1_TX, TARGET_PORT1_RX, TARGET_PORT1_RX_BUF,
                          TARGET_PORT1_TX_BUF, TARGET_PORT1_OPEN_DRAIN != 0)) {
            return false;
        }
        s_port1Init = true;
    }
#endif

#if TARGET_LP_UART
    if (uartRuntimePortEnabled(&s_runtimeView, 2, true)) {
        if (!lpMspInit()) {
            return false;
        }
    }
#endif

    return true;
}

void uartDeinit(void)
{
#if TARGET_LP_UART
    lpMspDeinit();
#endif
    if (s_port0Init) { uart_driver_delete(UART_NUM_0); s_port0Init = false; }
    if (s_port1Init) { uart_driver_delete(UART_NUM_1); s_port1Init = false; }
}

int uartWriteMSP(const uint8_t *data, int len)
{
#if TARGET_MSP_PORT >= 0
    return uart_write_bytes((uart_port_t)TARGET_MSP_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSFReceiver(const uint8_t *data, int len)
{
    uint8_t port = uartRuntimeSerialRxPort(&s_runtimeView);

    if (uartRuntimeSerialRxIsCrsf(&s_runtimeView) && port <= 1u &&
        uartRuntimePortEnabled(&s_runtimeView, port, true)) {
        return uart_write_bytes((uart_port_t)port, data, len);
    }
#if TARGET_CRSF_PORT >= 0
    return uart_write_bytes((uart_port_t)TARGET_CRSF_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSFEsc(const uint8_t *data, int len)
{
#if TARGET_CRSF_ESC_PORT >= 0
    return uart_write_bytes((uart_port_t)TARGET_CRSF_ESC_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSF(const uint8_t *data, int len)
{
    return uartWriteCRSFReceiver(data, len);
}

int uartWriteIBUS(const uint8_t *data, int len)
{
#if TARGET_IBUS_PORT >= 0
    int written = uart_write_bytes((uart_port_t)TARGET_IBUS_PORT, data, len);
    if (written > 0) {
        /* Wait until the frame is on the wire before the caller inspects RX:
         * on a single-wire bus those bytes come back as a local echo. */
        (void)uart_wait_tx_done((uart_port_t)TARGET_IBUS_PORT, pdMS_TO_TICKS(50));
    }
    return written;
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteIBUSPort(int port, const uint8_t *data, int len)
{
    if (port != 0 && port != 1) return 0;
    return uart_write_bytes((uart_port_t)port, data, len);
}

int uartReadMSP(uint8_t *buf, int timeoutMs)
{
#if TARGET_MSP_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_MSP_PORT, buf,
                           UART_BUF_MSP_SIZE, pdMS_TO_TICKS(timeoutMs));
#elif TARGET_LP_UART
    return lpMspRead(buf, UART_BUF_MSP_SIZE, timeoutMs);
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSFReceiver(uint8_t *buf, int maxLen, int timeoutMs)
{
    uint8_t port = uartRuntimeSerialRxPort(&s_runtimeView);

    if (uartRuntimeSerialRxIsCrsf(&s_runtimeView) && port <= 1u &&
        uartRuntimePortEnabled(&s_runtimeView, port, true)) {
        return uart_read_bytes((uart_port_t)port, buf, (uint32_t)maxLen,
                               pdMS_TO_TICKS(timeoutMs));
    }
#if TARGET_CRSF_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_CRSF_PORT, buf,
                           (uint32_t)maxLen, pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSFEsc(uint8_t *buf, int maxLen, int timeoutMs)
{
#if TARGET_CRSF_ESC_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_CRSF_ESC_PORT, buf,
                           (uint32_t)maxLen, pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSF(uint8_t *buf, int timeoutMs)
{
    return uartReadCRSFReceiver(buf, UART_BUF_CRSF_SIZE, timeoutMs);
}

int uartReadIBUS(uint8_t *buf, int timeoutMs)
{
#if TARGET_IBUS_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_IBUS_PORT, buf,
                           UART_BUF_IBUS_SIZE, pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs)
{
#if TARGET_IBUS_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_IBUS_PORT, buf, (uint32_t)len,
                           pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)len;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs)
{
    if (port != 0 && port != 1) return 0;
    return uart_read_bytes((uart_port_t)port, buf, (uint32_t)maxLen,
                           pdMS_TO_TICKS(timeoutMs));
}

int uartGetMSP(void)  { return TARGET_MSP_PORT; }
int uartGetCRSF(void) { return TARGET_CRSF_PORT; }
int uartGetCRSFEsc(void) { return TARGET_CRSF_ESC_PORT; }
int uartGetIBUS(void) { return TARGET_IBUS_PORT; }

#elif defined(TARGET_STM32F401)

#include <stdbool.h>
#include <stddef.h>

#include "hal_uart.h"

static bool s_port0Init;
static bool s_port1Init;

static bool initHalPort(hal_uart_num_t num, uint32_t baud, uint32_t pinTx, uint32_t pinRx)
{
    hal_uart_config_t cfg = {
        .baud_rate = baud,
        .data_bits = 8,
        .parity = 0,
        .stop_bits = 1,
        .flow_control = 0,
        .pin_tx = pinTx,
        .pin_rx = pinRx,
        .pin_rts = 0xFF,
        .pin_cts = 0xFF,
    };
    return halUartCreate(num, &cfg);
}

bool uartInit(void)
{
    s_port0Init = false;
    s_port1Init = false;

    if (uartRuntimePortEnabled(&s_runtimeView, 0, true)) {
        if (!initHalPort(HAL_UART_NUM_0,
                         uartRuntimePortBaud(&s_runtimeView, 0, TARGET_PORT0_BAUD),
                         TARGET_PORT0_TX, TARGET_PORT0_RX)) {
            return false;
        }
        s_port0Init = true;
    }

#if TARGET_PORT1_ENABLE
    if (uartRuntimePortEnabled(&s_runtimeView, 1, true)) {
        if (!initHalPort(HAL_UART_NUM_1,
                         uartRuntimePortBaud(&s_runtimeView, 1, TARGET_PORT1_BAUD),
                         TARGET_PORT1_TX, TARGET_PORT1_RX)) {
            return false;
        }
        s_port1Init = true;
    }
#endif

    return true;
}

void uartDeinit(void)
{
    if (s_port0Init) { halUartDeinit(HAL_UART_NUM_0); s_port0Init = false; }
    if (s_port1Init) { halUartDeinit(HAL_UART_NUM_1); s_port1Init = false; }
}

int uartWriteMSP(const uint8_t *data, int len)
{
#if TARGET_MSP_PORT >= 0
    return halUartWrite((hal_uart_num_t)TARGET_MSP_PORT, data, (size_t)len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSFReceiver(const uint8_t *data, int len)
{
    uint8_t port = uartRuntimeSerialRxPort(&s_runtimeView);

    if (uartRuntimeSerialRxIsCrsf(&s_runtimeView) && port <= 1u &&
        uartRuntimePortEnabled(&s_runtimeView, port, true)) {
        return halUartWrite((hal_uart_num_t)port, data, (size_t)len);
    }
#if TARGET_CRSF_PORT >= 0
    return halUartWrite((hal_uart_num_t)TARGET_CRSF_PORT, data, (size_t)len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSFEsc(const uint8_t *data, int len)
{
#if TARGET_CRSF_ESC_PORT >= 0
    return halUartWrite((hal_uart_num_t)TARGET_CRSF_ESC_PORT, data, (size_t)len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteCRSF(const uint8_t *data, int len)
{
    return uartWriteCRSFReceiver(data, len);
}

int uartWriteIBUS(const uint8_t *data, int len)
{
#if TARGET_IBUS_PORT >= 0
    return halUartWrite((hal_uart_num_t)TARGET_IBUS_PORT, data, (size_t)len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteIBUSPort(int port, const uint8_t *data, int len)
{
    if (port != 0 && port != 1) return 0;
    return halUartWrite((hal_uart_num_t)port, data, (size_t)len);
}

int uartReadMSP(uint8_t *buf, int timeoutMs)
{
#if TARGET_MSP_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_MSP_PORT, buf, UART_BUF_MSP_SIZE, timeoutMs);
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSFReceiver(uint8_t *buf, int maxLen, int timeoutMs)
{
    uint8_t port = uartRuntimeSerialRxPort(&s_runtimeView);

    if (uartRuntimeSerialRxIsCrsf(&s_runtimeView) && port <= 1u &&
        uartRuntimePortEnabled(&s_runtimeView, port, true)) {
        return halUartRead((hal_uart_num_t)port, buf, (size_t)maxLen,
                           timeoutMs);
    }
#if TARGET_CRSF_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_CRSF_PORT, buf, (size_t)maxLen, timeoutMs);
#else
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSFEsc(uint8_t *buf, int maxLen, int timeoutMs)
{
#if TARGET_CRSF_ESC_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_CRSF_ESC_PORT, buf, (size_t)maxLen, timeoutMs);
#else
    (void)buf;
    (void)maxLen;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadCRSF(uint8_t *buf, int timeoutMs)
{
    return uartReadCRSFReceiver(buf, UART_BUF_CRSF_SIZE, timeoutMs);
}

int uartReadIBUS(uint8_t *buf, int timeoutMs)
{
#if TARGET_IBUS_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_IBUS_PORT, buf, UART_BUF_IBUS_SIZE, timeoutMs);
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs)
{
#if TARGET_IBUS_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_IBUS_PORT, buf, (size_t)len, timeoutMs);
#else
    (void)buf;
    (void)len;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadIBUSPort(int port, uint8_t *buf, int maxLen, int timeoutMs)
{
    if (port != 0 && port != 1) return 0;
    return halUartRead((hal_uart_num_t)port, buf, (size_t)maxLen, timeoutMs);
}

int uartGetMSP(void)  { return TARGET_MSP_PORT; }
int uartGetCRSF(void) { return TARGET_CRSF_PORT; }
int uartGetCRSFEsc(void) { return TARGET_CRSF_ESC_PORT; }
int uartGetIBUS(void) { return TARGET_IBUS_PORT; }

#endif /* TARGET_* */
