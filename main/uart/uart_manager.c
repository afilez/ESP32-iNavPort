/*
 * UART Manager Implementation.
 *
 * Protocol accessors map to the port bound by the selected TARGET
 * (see target_config.h). Unbound protocols return 0 and never touch a port.
 */

#include "platform_def.h"
#include "target_config.h"
#include "uart_config.h"
#include "serial_port.h"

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
static bool s_port2Init;

static uart_word_length_t toDataBits(uint8_t bits)
{
    switch (bits) {
    case 5:  return UART_DATA_5_BITS;
    case 6:  return UART_DATA_6_BITS;
    case 7:  return UART_DATA_7_BITS;
    default: return UART_DATA_8_BITS;
    }
}

static uart_parity_t toParity(uint8_t parity)
{
    return parity == HAL_UART_PARITY_EVEN ? UART_PARITY_EVEN
                                          : UART_PARITY_DISABLE;
}

static uart_stop_bits_t toStopBits(uint8_t stopBits)
{
    return stopBits == HAL_UART_STOP_BITS_2 ? UART_STOP_BITS_2
                                            : UART_STOP_BITS_1;
}

static bool initUartPort(int num, uint32_t baud, int pinTx, int pinRx, int rxBufSize,
                         int txBufSize, bool openDrain,
                         uartFrameFormat_t frame, bool rxInvert, bool txInvert)
{
    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = toDataBits(frame.dataBits),
        .parity = toParity(frame.parity),
        .stop_bits = toStopBits(frame.stopBits),
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    if (uart_param_config((uart_port_t)num, &cfg) != ESP_OK) return false;
    if (uart_set_pin((uart_port_t)num, pinTx, pinRx,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) return false;
    if (uart_driver_install((uart_port_t)num, rxBufSize, txBufSize, 0, NULL, 0) != ESP_OK) return false;

    uint32_t invertMask = 0;
    if (rxInvert) invertMask |= UART_SIGNAL_RXD_INV;
    if (txInvert) invertMask |= UART_SIGNAL_TXD_INV;
    if (invertMask != 0 &&
        uart_set_line_inverse((uart_port_t)num, invertMask) != ESP_OK) {
        (void)uart_driver_delete((uart_port_t)num);
        return false;
    }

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

static const uartFrameFormat_t s_defaultFrame =
    { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE, HAL_UART_STOP_BITS_1 };

bool uartInit(void)
{
    static const uartFrameFormat_t fallbackFrame =
        { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE, HAL_UART_STOP_BITS_1 };

    serialInit();
    s_port0Init = false;
    s_port1Init = false;
    s_port2Init = false;

    if (!s_runtimeView.configured) {
        portConfig_t cfg;
        if (portConfigResolve(&cfg, NULL, 0)) {
            uartSetPortConfig(&cfg);
        }
    }

    for (uint8_t port = 0; port < UART_PORT_COUNT; ++port) {
#if !TARGET_PORT2_ENABLE
        if (port == 2U) {
            continue;
        }
#endif
#if !TARGET_LP_UART
        if (port == UART_PORT_LP) {
            continue;
        }
#endif
        if (!uartRuntimePortEnabled(&s_runtimeView, port, true)) {
            continue;
        }
        if (uartRuntimePortFunction(&s_runtimeView, port) ==
            PORT_FUNCTION_SERIAL_RX) {
            continue;
        }

        uartFrameFormat_t frame = uartRuntimePortFrameFormat(
            &s_runtimeView, port, fallbackFrame);
        int handle = SERIAL_PORT_NONE;

        if (!serialPlatformOpen(
                port, uartRuntimePortBaud(&s_runtimeView, port, 0u), &frame,
                uartRuntimePortRxInvert(&s_runtimeView, port, false),
                uartRuntimePortTxInvert(&s_runtimeView, port, false),
                &handle)) {
            ESP_LOGW(TAG, "port %u open failed; continuing", (unsigned)port);
        }
    }

    return true;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, int *handle)
{
    bool ok = false;
    int num = (int)identifier;

    if (handle == NULL || frame == NULL) {
        return false;
    }

    switch (identifier) {
    case 0:
        if (s_port0Init) { *handle = 0; return true; }
        ok = initUartPort(0, baud != 0u ? baud : TARGET_PORT0_BAUD,
                          TARGET_PORT0_TX, TARGET_PORT0_RX,
                          TARGET_PORT0_RX_BUF, TARGET_PORT0_TX_BUF,
                          TARGET_PORT0_OPEN_DRAIN != 0, *frame, rxInvert,
                          txInvert);
        s_port0Init = ok;
        break;
#if TARGET_PORT1_ENABLE
    case 1:
        if (s_port1Init) { *handle = 1; return true; }
        ok = initUartPort(1, baud != 0u ? baud : TARGET_PORT1_BAUD,
                          TARGET_PORT1_TX, TARGET_PORT1_RX,
                          TARGET_PORT1_RX_BUF, TARGET_PORT1_TX_BUF,
                          TARGET_PORT1_OPEN_DRAIN != 0, *frame, rxInvert,
                          txInvert);
        s_port1Init = ok;
        break;
#endif
#if TARGET_PORT2_ENABLE
    case 2:
        if (s_port2Init) { *handle = 2; return true; }
        ok = initUartPort(2, baud != 0u ? baud : TARGET_PORT2_BAUD,
                          TARGET_PORT2_TX, TARGET_PORT2_RX,
                          TARGET_PORT2_RX_BUF, TARGET_PORT2_TX_BUF,
                          TARGET_PORT2_OPEN_DRAIN != 0, *frame, rxInvert,
                          txInvert);
        s_port2Init = ok;
        break;
#endif
#if TARGET_LP_UART
    case UART_PORT_LP:
        ok = lpMspInit(rxInvert, txInvert);
        break;
#endif
    default:
        return false;
    }

    if (!ok) {
        return false;
    }
    *handle = num;
    return true;
}

void serialPlatformClose(uint8_t identifier, int handle)
{
    (void)handle;

    switch (identifier) {
    case 0:
        if (s_port0Init) { uart_driver_delete(UART_NUM_0); s_port0Init = false; }
        break;
#if TARGET_PORT1_ENABLE
    case 1:
        if (s_port1Init) { uart_driver_delete(UART_NUM_1); s_port1Init = false; }
        break;
#endif
#if TARGET_PORT2_ENABLE
    case 2:
        if (s_port2Init) {
            uart_driver_delete((uart_port_t)2);
            s_port2Init = false;
        }
        break;
#endif
#if TARGET_LP_UART
    case UART_PORT_LP:
        lpMspDeinit();
        break;
#endif
    default:
        break;
    }
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;

#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        return lpMspRead(buf, maxLen, timeoutMs);
    }
#endif
    if (identifier > 2) {
        return 0;
    }
    if (identifier == 1 && !s_port1Init) {
        return 0;
    }
    if (identifier == 2 && !s_port2Init) {
        return 0;
    }
    return uart_read_bytes((uart_port_t)identifier, buf, (uint32_t)maxLen,
                           pdMS_TO_TICKS(timeoutMs));
}

int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len)
{
    (void)handle;

    if (identifier >= UART_PORT_LP) {
        return 0;
    }
    if (identifier == 1 && !s_port1Init) {
        return 0;
    }
    if (identifier == 2 && !s_port2Init) {
        return 0;
    }
    return uart_write_bytes((uart_port_t)identifier, data, len);
}

void uartDeinit(void)
{
#if TARGET_LP_UART
    lpMspDeinit();
#endif
    if (s_port0Init) { uart_driver_delete(UART_NUM_0); s_port0Init = false; }
    if (s_port1Init) { uart_driver_delete(UART_NUM_1); s_port1Init = false; }
    /* On ESP32-C6 the third controller is LP_UART_NUM_0 (numeric 2). */
    if (s_port2Init) { uart_driver_delete((uart_port_t)2); s_port2Init = false; }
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
    if (port >= UART_PORT_COUNT) return 0;
    if (port == UART_PORT_LP) return 0; /* LP path is receive-only. */
#if TARGET_PORT2_ENABLE
    if (port == 2 && !s_port2Init) return 0;
#else
    if (port == 2) return 0;
#endif
    return uart_write_bytes((uart_port_t)port, data, len);
}

static int uartReadInstalled(int port, uint8_t *buf, uint32_t len,
                             TickType_t ticks)
{
    if (port < 0 || !uart_is_driver_installed((uart_port_t)port)) {
        return 0;
    }
    return uart_read_bytes((uart_port_t)port, buf, len, ticks);
}

int uartReadMSP(uint8_t *buf, int timeoutMs)
{
#if TARGET_MSP_PORT >= 0
    return uartReadInstalled(TARGET_MSP_PORT, buf, UART_BUF_MSP_SIZE, pdMS_TO_TICKS(timeoutMs));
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
        return uartReadInstalled(port, buf, (uint32_t)maxLen,
                                 pdMS_TO_TICKS(timeoutMs));
    }
#if TARGET_CRSF_PORT >= 0
    return uartReadInstalled(TARGET_CRSF_PORT, buf, (uint32_t)maxLen, pdMS_TO_TICKS(timeoutMs));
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
    return uartReadInstalled(TARGET_CRSF_ESC_PORT, buf, (uint32_t)maxLen, pdMS_TO_TICKS(timeoutMs));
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
    return uartReadInstalled(TARGET_IBUS_PORT, buf, UART_BUF_IBUS_SIZE, pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
}

int uartReadIBUSExact(uint8_t *buf, int len, int timeoutMs)
{
#if TARGET_IBUS_PORT >= 0
    return uartReadInstalled(TARGET_IBUS_PORT, buf, (uint32_t)len,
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
    if (port >= UART_PORT_COUNT) return 0;
#if TARGET_LP_UART
    if (port == UART_PORT_LP) {
        return lpMspRead(buf, maxLen, timeoutMs);
    }
#else
    if (port == UART_PORT_LP) return 0;
#endif
#if TARGET_PORT2_ENABLE
    if (port == 2 && !s_port2Init) return 0;
#else
    if (port == 2) return 0;
#endif
    return uartReadInstalled(port, buf, (uint32_t)maxLen,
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

#if TARGET_PORT2_ENABLE
#error "STM32F401 HAL implements USART1/USART2 only; logical port 2 is unavailable"
#endif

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
    serialInit();
    s_port0Init = false;
    s_port1Init = false;

    if (!s_runtimeView.configured) {
        portConfig_t cfg;
        if (portConfigResolve(&cfg, NULL, 0)) {
            uartSetPortConfig(&cfg);
        }
    }

    for (uint8_t port = 0; port < UART_PORT_COUNT; ++port) {
#if !TARGET_PORT2_ENABLE
        if (port == 2U) {
            continue;
        }
#endif
#if !TARGET_LP_UART
        if (port == UART_PORT_LP) {
            continue;
        }
#endif
        if (!uartRuntimePortEnabled(&s_runtimeView, port, true)) {
            continue;
        }
        if (uartRuntimePortFunction(&s_runtimeView, port) ==
            PORT_FUNCTION_SERIAL_RX) {
            continue;
        }
        int handle = SERIAL_PORT_NONE;
        uartFrameFormat_t frame = uartRuntimePortFrameFormat(
            &s_runtimeView, port,
            (uartFrameFormat_t){ HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                 HAL_UART_STOP_BITS_1 });
        if (!serialPlatformOpen(port,
                                uartRuntimePortBaud(&s_runtimeView, port, 0u),
                                &frame,
                                uartRuntimePortRxInvert(&s_runtimeView, port,
                                                        false),
                                uartRuntimePortTxInvert(&s_runtimeView, port,
                                                        false),
                                &handle)) {
            continue;
        }
    }

    return true;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, int *handle)
{
    (void)frame;
    (void)rxInvert;
    (void)txInvert;

    if (handle == NULL) {
        return false;
    }
    switch (identifier) {
    case 0:
        if (s_port0Init) { *handle = 0; return true; }
        if (!initHalPort(HAL_UART_NUM_0, baud != 0u ? baud : TARGET_PORT0_BAUD,
                         TARGET_PORT0_TX, TARGET_PORT0_RX)) {
            return false;
        }
        s_port0Init = true;
        break;
#if TARGET_PORT1_ENABLE
    case 1:
        if (s_port1Init) { *handle = 1; return true; }
        if (!initHalPort(HAL_UART_NUM_1, baud != 0u ? baud : TARGET_PORT1_BAUD,
                         TARGET_PORT1_TX, TARGET_PORT1_RX)) {
            return false;
        }
        s_port1Init = true;
        break;
#endif
    default:
        return false;
    }
    *handle = (int)identifier;
    return true;
}

void serialPlatformClose(uint8_t identifier, int handle)
{
    (void)handle;

    if (identifier == 0 && s_port0Init) {
        halUartDeinit(HAL_UART_NUM_0);
        s_port0Init = false;
    }
#if TARGET_PORT1_ENABLE
    if (identifier == 1 && s_port1Init) {
        halUartDeinit(HAL_UART_NUM_1);
        s_port1Init = false;
    }
#endif
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;
    if (identifier > 1) {
        return 0;
    }
    return halUartRead((hal_uart_num_t)identifier, buf, (size_t)maxLen,
                       timeoutMs);
}

int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len)
{
    (void)handle;
    if (identifier > 1) {
        return 0;
    }
    return halUartWrite((hal_uart_num_t)identifier, data, (size_t)len);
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
    if (port > 1) return 0; /* LP UART path is not available on STM32. */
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
    if (port > 1) return 0; /* LP UART path is not available on STM32. */
    return halUartRead((hal_uart_num_t)port, buf, (size_t)maxLen, timeoutMs);
}

int uartGetMSP(void)  { return TARGET_MSP_PORT; }
int uartGetCRSF(void) { return TARGET_CRSF_PORT; }
int uartGetCRSFEsc(void) { return TARGET_CRSF_ESC_PORT; }
int uartGetIBUS(void) { return TARGET_IBUS_PORT; }

#endif /* TARGET_* */
