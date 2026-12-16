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
#include "config/pin_plan.h"

#ifdef CONFIG_BT_ENABLED
#include "hal_ble.h"
#endif

/* The plan is optional for fixtures that only exercise a platform UART. */
extern const pinPlan_t *pinPlanGet(void) __attribute__((weak));
extern bool pinPlanRefresh(const serialConfig_t *config) __attribute__((weak));

static uartRuntimeConfig_t s_runtimeView;

static const pinPlan_t *activePinPlan(void)
{
    const pinPlan_t *plan = pinPlanGet != NULL ? pinPlanGet() : NULL;

    return plan != NULL && plan->valid ? plan : NULL;
}

static int planUartPin(uint8_t port, bool tx, int fallback)
{
    const pinPlan_t *plan = activePinPlan();

    if (plan == NULL || port >= PIN_PLAN_UART_COUNT) {
        return fallback;
    }
    return tx ? plan->uartTx[port] : plan->uartRx[port];
}

static void ensurePinPlan(void)
{
    serialConfig_t cfg;

    if (pinPlanRefresh == NULL || pinPlanGet == NULL) {
        return;
    }
    if (portConfigGetSerialConfig(&cfg)) {
        (void)pinPlanRefresh(&cfg);
    }
}

void uartSetPortConfig(const portConfig_t *cfg)
{
    (void)uartRuntimeConfigFromPorts(&s_runtimeView, cfg);
}

#if defined(TARGET_ESP32C6) || defined(TARGET_ESP32S3)

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_private/gpio.h"
#include "hal_console.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#if TARGET_LP_UART
#include "hal_lp_uart.h"
#endif

/* Legacy targets do not define these; the defaults keep their UART setup
 * identical (no TX ring buffer, push-pull TX). */
#ifndef TARGET_PORT0_TX_BUF
/* MSP pages can return a 384-byte servo-mixer frame; keep it in a ring so
 * uart_write_bytes does not stop at the 128-byte TX FIFO. */
#define TARGET_PORT0_TX_BUF 1024
#endif
#ifndef TARGET_PORT1_TX_BUF
#define TARGET_PORT1_TX_BUF 1024
#endif
/*
 * Physical-layer open-drain is required when the port carries the IBUS
 * protocol: IBUS is the shared single-wire bus in this project (RX + sensor
 * telemetry, or the ESC chain), so the TX pad must only pull low.  The
 * decision is per runtime port, not a compile-time board macro: the same
 * firmware must handle IBUS on UART0, UART1 or the LP UART.
 */
static bool portIsIbus(uint8_t identifier)
{
    serialConfig_t cfg;
    portFunction_t fn;
    uint32_t mask;
    int row;

    if (!portConfigGetSerialConfig(&cfg)) {
        return false;
    }
    row = serialPortToRow(identifier);
    if (row < 0) {
        return false;
    }
    mask = cfg.portConfigs[row].functionMask;
    if (!portFunctionFromMask(mask, &fn)) {
        return false;
    }
    return portConfigMaskProvider(mask, cfg.serialRxProvider) ==
           PORT_PROVIDER_IBUS;
}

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

bool uartInit(void)
{
    static const uartFrameFormat_t fallbackFrame =
        { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE, HAL_UART_STOP_BITS_1 };

    serialInit();
    ensurePinPlan();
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
        portFunction_t function = uartRuntimePortFunction(&s_runtimeView, port);
        if (function == PORT_FUNCTION_SERIAL_RX) {
            continue;
        }

        uartFrameFormat_t frame = uartRuntimePortFrameFormat(
            &s_runtimeView, port, fallbackFrame);
        if (function != PORT_FUNCTION_NONE) {
            /* Runtime-configured ports go through the usage table so a later
             * portConfigApply...() can close and reopen exactly this port. */
            if (!serialOpen(port, function,
                            uartRuntimePortBaud(&s_runtimeView, port, 0u),
                            frame,
                            uartRuntimePortRxInvert(&s_runtimeView, port,
                                                    false),
                            uartRuntimePortTxInvert(&s_runtimeView, port,
                                                    false),
                            uartRuntimePortCommMode(&s_runtimeView, port),
                            NULL)) {
                ESP_LOGW(TAG, "port %u open failed; continuing",
                         (unsigned)port);
            }
        } else {
            /* Compiled fallback binding (no resolved runtime view). */
            int handle = SERIAL_PORT_NONE;

            if (!serialPlatformOpen(
                    port, uartRuntimePortBaud(&s_runtimeView, port, 0u), &frame,
                    uartRuntimePortRxInvert(&s_runtimeView, port, false),
                    uartRuntimePortTxInvert(&s_runtimeView, port, false),
                    SERIAL_COMM_FULL_DUPLEX, &handle)) {
                ESP_LOGW(TAG, "port %u open failed; continuing",
                         (unsigned)port);
            }
        }
    }

    return true;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, serialCommMode_t commMode, int *handle)
{
    bool ok = false;
    int num = (int)identifier;
    int pinTx = -1;
    int pinRx = -1;

    if (handle == NULL || frame == NULL) {
        return false;
    }
    if (identifier == SERIAL_PORT_USB) {
        if (!halConsoleInit()) {
            return false;
        }
        *handle = num;
        return true;
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        *handle = num;
        return true;
#else
        return false;
#endif
    }

    /*
     * HALF_DUPLEX configures both pads on a normal UART; the protocol owns
     * echo and turnaround.  Native RS485/auto-direction is an optional
     * optimization, not a gate, and the LP UART has no such mode at all.
     */
    switch (identifier) {
    case 0:
        if (s_port0Init) { *handle = 0; return true; }
        pinTx = planUartPin(0u, true, TARGET_PORT0_TX);
        pinRx = planUartPin(0u, false, TARGET_PORT0_RX);
        if (commMode == SERIAL_COMM_SIMPLEX_TX) {
            pinRx = -1;
        } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
            pinTx = -1;
        }
        ok = initUartPort(0, baud != 0u ? baud : TARGET_PORT0_BAUD,
                          pinTx < 0 ? UART_PIN_NO_CHANGE : pinTx,
                          pinRx < 0 ? UART_PIN_NO_CHANGE : pinRx,
                          TARGET_PORT0_RX_BUF, TARGET_PORT0_TX_BUF,
                          portIsIbus(identifier), *frame, rxInvert,
                          txInvert);
        s_port0Init = ok;
        break;
#if TARGET_PORT1_ENABLE
    case 1:
        if (s_port1Init) { *handle = 1; return true; }
        pinTx = planUartPin(1u, true, TARGET_PORT1_TX);
        pinRx = planUartPin(1u, false, TARGET_PORT1_RX);
        if (commMode == SERIAL_COMM_SIMPLEX_TX) {
            pinRx = -1;
        } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
            pinTx = -1;
        }
        ok = initUartPort(1, baud != 0u ? baud : TARGET_PORT1_BAUD,
                          pinTx < 0 ? UART_PIN_NO_CHANGE : pinTx,
                          pinRx < 0 ? UART_PIN_NO_CHANGE : pinRx,
                          TARGET_PORT1_RX_BUF, TARGET_PORT1_TX_BUF,
                          portIsIbus(identifier), *frame, rxInvert,
                          txInvert);
        s_port1Init = ok;
        break;
#endif
#if TARGET_PORT2_ENABLE
    case 2:
        if (s_port2Init) { *handle = 2; return true; }
        pinTx = planUartPin(2u, true, TARGET_PORT2_TX);
        pinRx = planUartPin(2u, false, TARGET_PORT2_RX);
        if (commMode == SERIAL_COMM_SIMPLEX_TX) {
            pinRx = -1;
        } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
            pinTx = -1;
        }
        ok = initUartPort(2, baud != 0u ? baud : TARGET_PORT2_BAUD,
                          pinTx < 0 ? UART_PIN_NO_CHANGE : pinTx,
                          pinRx < 0 ? UART_PIN_NO_CHANGE : pinRx,
                          TARGET_PORT2_RX_BUF, TARGET_PORT2_TX_BUF,
                          portIsIbus(identifier), *frame, rxInvert,
                          txInvert);
        s_port2Init = ok;
        break;
#endif
#if TARGET_LP_UART
    case UART_PORT_LP: {
        int fallbackTx = -1;

#if defined(TARGET_LP_UART_TX)
        if (TARGET_LP_UART_TX_ENABLE && TARGET_LP_UART_TX >= 0) {
            fallbackTx = TARGET_LP_UART_TX;
        }
#endif
        pinTx = planUartPin(UART_PORT_LP, true, fallbackTx);
        pinRx = planUartPin(UART_PORT_LP, false, TARGET_LP_UART_RX);
        if (commMode == SERIAL_COMM_SIMPLEX_TX) {
            pinRx = -1;
        } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
            pinTx = -1;
        }
        ok = lpUartInitPins(pinTx, pinRx, baud, frame, rxInvert, txInvert,
                           portIsIbus(identifier));
        break;
    }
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

    if (identifier == SERIAL_PORT_USB) {
        return;
    }
    if (identifier == SERIAL_PORT_BLE) {
        return;
    }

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
        lpUartDeinit();
        break;
#endif
    default:
        break;
    }
}

bool serialPlatformSetBaudRate(uint8_t identifier, int handle, uint32_t baud)
{
    (void)handle;
    if (identifier == SERIAL_PORT_USB) {
        return true;
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return true;
#else
        return false;
#endif
    }
#if defined(TARGET_ESP32C6)
    if (identifier == UART_PORT_LP) {
#if TARGET_LP_UART
        return lpUartReconfigure(baud);
#else
        return false;
#endif
    }
#else
    if (identifier >= HAL_UART_NUM_MAX) {
        return false;
    }
#endif
    return halUartSetBaudRate((hal_uart_num_t)identifier, baud);
}

uint32_t uartPortRxBytes(uint8_t port)
{
#if TARGET_LP_UART
    if (port == UART_PORT_LP) {
        return lpUartRxBytes();
    }
#else
    (void)port;
#endif
    return 0;
}

uint32_t uartPortRxDropped(uint8_t port)
{
#if TARGET_LP_UART
    if (port == UART_PORT_LP) {
        return lpUartRxDropped();
    }
#else
    (void)port;
#endif
    return 0;
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;

    if (identifier == SERIAL_PORT_USB) {
        return halConsoleRead(buf, maxLen);
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleRead(buf, maxLen, timeoutMs);
#else
        return 0;
#endif
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        return lpUartRead(buf, maxLen, timeoutMs);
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
    int total = 0;

    (void)handle;

    if (identifier == SERIAL_PORT_USB) {
        return halConsoleWrite(data, len);
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleWrite(data, len);
#else
        return 0;
#endif
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        /* lpUartWrite only enqueues what currently fits in the shared TX
         * ring.  A CLI help/completion burst can exceed it, so retry the
         * remainder while the LP core drains the ring.  Bound the wait so a
         * stopped LP core cannot hang the control task forever. */
        int written = 0;
        TickType_t start = xTaskGetTickCount();

        while (written < len) {
            int n = lpUartWrite(data + written, len - written);

            if (n > 0) {
                written += n;
                continue;
            }
            if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(2000)) {
                break;
            }
            vTaskDelay(1);
        }
        return written;
    }
#endif
    if (identifier >= UART_PORT_COUNT || data == NULL || len <= 0) {
        return 0;
    }
    if (identifier == 1 && !s_port1Init) {
        return 0;
    }
    if (identifier == 2 && !s_port2Init) {
        return 0;
    }
    /* uart_write_bytes may return after filling the TX FIFO.  Keep writing
     * the remainder instead of silently truncating a large MSP reply. */
    while (total < len) {
        int written = uart_write_bytes((uart_port_t)identifier, data + total,
                                       (size_t)(len - total));
        if (written <= 0) {
            break;
        }
        total += written;
    }
    return total;
}

int serialPlatformTryWrite(uint8_t identifier, int handle, const uint8_t *data,
                           int len)
{
    (void)handle;

    if (identifier == SERIAL_PORT_USB) {
        return halConsoleTryWrite(data, len);
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleTryWrite(data, len);
#else
        return 0;
#endif
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        return lpUartTryWrite(data, len);
    }
#endif
    if (identifier >= UART_PORT_COUNT || data == NULL || len <= 0) {
        return 0;
    }
    if (identifier == 1 && !s_port1Init) {
        return 0;
    }
    if (identifier == 2 && !s_port2Init) {
        return 0;
    }
    {
        size_t freeSize = 0;

        if (uart_get_tx_buffer_free_size((uart_port_t)identifier, &freeSize) !=
                ESP_OK ||
            freeSize < (size_t)len) {
            return 0;
        }
    }
    if (uart_write_bytes((uart_port_t)identifier, data, (size_t)len) != len) {
        return 0;
    }
    return len;
}

bool serialPlatformWaitTxDone(uint8_t identifier, int handle,
                              uint32_t timeoutMs)
{
    (void)handle;

    if (identifier == SERIAL_PORT_USB) {
        return true;
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleWaitTxDone(timeoutMs);
#else
        return false;
#endif
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        return lpUartWaitTxDone(timeoutMs);
    }
#endif
    if (identifier > 2) {
        return false;
    }
    if (identifier == 1 && !s_port1Init) {
        return false;
    }
    if (identifier == 2 && !s_port2Init) {
        return false;
    }
    return uart_wait_tx_done((uart_port_t)identifier,
                             pdMS_TO_TICKS(timeoutMs)) == ESP_OK;
}

void serialPlatformRxPause(uint8_t identifier, int handle)
{
    (void)handle;

    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return;
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        return;
    }
#endif
    if (identifier > 2) {
        return;
    }
    if (identifier == 1 && !s_port1Init) {
        return;
    }
    if (identifier == 2 && !s_port2Init) {
        return;
    }
    (void)uart_disable_rx_intr((uart_port_t)identifier);
}

void serialPlatformRxResume(uint8_t identifier, int handle)
{
    (void)handle;

    if (identifier == SERIAL_PORT_USB || identifier == SERIAL_PORT_BLE) {
        return;
    }
#if TARGET_LP_UART
    if (identifier == UART_PORT_LP) {
        uint8_t discard[32];

        while (lpUartRead(discard, (int)sizeof(discard), 0) > 0) {
        }
        return;
    }
#endif
    if (identifier > 2) {
        return;
    }
    if (identifier == 1 && !s_port1Init) {
        return;
    }
    if (identifier == 2 && !s_port2Init) {
        return;
    }
    (void)uart_flush_input((uart_port_t)identifier);
    (void)uart_enable_rx_intr((uart_port_t)identifier);
}

void uartDeinit(void)
{
#if TARGET_LP_UART
    lpUartDeinit();
#endif
    if (s_port0Init) { uart_driver_delete(UART_NUM_0); s_port0Init = false; }
    if (s_port1Init) { uart_driver_delete(UART_NUM_1); s_port1Init = false; }
    /* On ESP32-C6 port 2 is LP_UART_NUM_0; on ESP32-S3 it is HP UART_NUM_2.
     * Both are numeric 2. */
    if (s_port2Init) { uart_driver_delete((uart_port_t)2); s_port2Init = false; }
}

int uartWriteIBUS(const uint8_t *data, int len)
{
#if TARGET_IBUS_PORT >= 0
    /* Non-blocking write: enqueue and return.  Do not wait for TX done here.
     * A TX-done wait stalls the caller for the whole frame time; the
     * half-duplex turnaround/echo model belongs to the protocol and the
     * external circuit (docs/fc/uart-half-duplex-design.md D3), not to the
     * UART write path (main/uart/AGENTS.md: writes do not wait for TX done). */
    return uart_write_bytes((uart_port_t)TARGET_IBUS_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteIBUSPort(int port, const uint8_t *data, int len)
{
    if (port >= UART_PORT_COUNT) return 0;
#if TARGET_LP_UART
    if (port == UART_PORT_LP) return lpUartWrite(data, len);
#else
    if (port == UART_PORT_LP) return 0;
#endif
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
        return lpUartRead(buf, maxLen, timeoutMs);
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
    ensurePinPlan();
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
        portFunction_t function = uartRuntimePortFunction(&s_runtimeView, port);
        if (function == PORT_FUNCTION_SERIAL_RX) {
            continue;
        }
        uartFrameFormat_t frame = uartRuntimePortFrameFormat(
            &s_runtimeView, port,
            (uartFrameFormat_t){ HAL_UART_DATA_BITS_8, HAL_UART_PARITY_NONE,
                                 HAL_UART_STOP_BITS_1 });
        if (function != PORT_FUNCTION_NONE) {
            /* Runtime-configured ports go through the usage table so a later
             * portConfigApply...() can close and reopen exactly this port. */
            (void)serialOpen(port, function,
                             uartRuntimePortBaud(&s_runtimeView, port, 0u),
                             frame,
                             uartRuntimePortRxInvert(&s_runtimeView, port,
                                                     false),
                             uartRuntimePortTxInvert(&s_runtimeView, port,
                                                     false),
                             uartRuntimePortCommMode(&s_runtimeView, port),
                             NULL);
        } else {
            /* Compiled fallback binding (no resolved runtime view). */
            int handle = SERIAL_PORT_NONE;

            if (!serialPlatformOpen(
                    port, uartRuntimePortBaud(&s_runtimeView, port, 0u), &frame,
                    uartRuntimePortRxInvert(&s_runtimeView, port, false),
                    uartRuntimePortTxInvert(&s_runtimeView, port, false),
                    SERIAL_COMM_FULL_DUPLEX, &handle)) {
                continue;
            }
        }
    }

    return true;
}

bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, serialCommMode_t commMode, int *handle)
{
    (void)frame;
    (void)rxInvert;
    (void)txInvert;

    if (handle == NULL) {
        return false;
    }
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        *handle = (int)identifier;
        return true;
#else
        return false;
#endif
    }
    switch (identifier) {
    case 0:
        if (s_port0Init) { *handle = 0; return true; }
        {
            int pinTx = planUartPin(0u, true, TARGET_PORT0_TX);
            int pinRx = planUartPin(0u, false, TARGET_PORT0_RX);

            if (commMode == SERIAL_COMM_SIMPLEX_TX) {
                pinRx = -1;
            } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
                pinTx = -1;
            }
            if ((commMode != SERIAL_COMM_SIMPLEX_TX && pinRx < 0) ||
                (commMode != SERIAL_COMM_SIMPLEX_RX && pinTx < 0)) {
                return false;
            }
            if (!initHalPort(HAL_UART_NUM_0,
                             baud != 0u ? baud : TARGET_PORT0_BAUD,
                             pinTx >= 0 ? (uint32_t)pinTx : 0xFFu,
                             pinRx >= 0 ? (uint32_t)pinRx : 0xFFu)) {
                return false;
            }
        }
        s_port0Init = true;
        break;
#if TARGET_PORT1_ENABLE
    case 1:
        if (s_port1Init) { *handle = 1; return true; }
        {
            int pinTx = planUartPin(1u, true, TARGET_PORT1_TX);
            int pinRx = planUartPin(1u, false, TARGET_PORT1_RX);

            if (commMode == SERIAL_COMM_SIMPLEX_TX) {
                pinRx = -1;
            } else if (commMode == SERIAL_COMM_SIMPLEX_RX) {
                pinTx = -1;
            }
            if ((commMode != SERIAL_COMM_SIMPLEX_TX && pinRx < 0) ||
                (commMode != SERIAL_COMM_SIMPLEX_RX && pinTx < 0)) {
                return false;
            }
            if (!initHalPort(HAL_UART_NUM_1,
                             baud != 0u ? baud : TARGET_PORT1_BAUD,
                             pinTx >= 0 ? (uint32_t)pinTx : 0xFFu,
                             pinRx >= 0 ? (uint32_t)pinRx : 0xFFu)) {
                return false;
            }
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

    if (identifier == SERIAL_PORT_BLE) {
        return;
    }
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

bool serialPlatformSetBaudRate(uint8_t identifier, int handle, uint32_t baud)
{
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        (void)handle;
        (void)baud;
        return true;
#else
        return false;
#endif
    }
    (void)identifier;
    (void)handle;
    (void)baud;
    return false;
}

int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs)
{
    (void)handle;
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleRead(buf, maxLen, timeoutMs);
#else
        return 0;
#endif
    }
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
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleWrite(data, len);
#else
        return 0;
#endif
    }
    if (identifier > 1) {
        return 0;
    }
    return halUartWrite((hal_uart_num_t)identifier, data, (size_t)len);
}

int serialPlatformTryWrite(uint8_t identifier, int handle, const uint8_t *data,
                           int len)
{
    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        (void)handle;
        return halBleTryWrite(data, len);
#else
        return 0;
#endif
    }
    (void)identifier;
    (void)handle;
    (void)data;
    (void)len;

    /* The STM32 HAL has no non-blocking whole-frame write primitive and there
     * is no STM32 target selector, so HIL writes are dropped rather than
     * blocking. */
    return 0;
}

bool serialPlatformWaitTxDone(uint8_t identifier, int handle,
                              uint32_t timeoutMs)
{
    (void)handle;

    if (identifier == SERIAL_PORT_BLE) {
#ifdef CONFIG_BT_ENABLED
        return halBleWaitTxDone(timeoutMs);
#else
        return false;
#endif
    }
    (void)timeoutMs;

    /* halUartWrite() already blocks until the transmission-complete flag. */
    if (identifier == 0) {
        return s_port0Init;
    }
#if TARGET_PORT1_ENABLE
    if (identifier == 1) {
        return s_port1Init;
    }
#endif
    return false;
}

void serialPlatformRxPause(uint8_t identifier, int handle)
{
    (void)identifier;
    (void)handle;
}

void serialPlatformRxResume(uint8_t identifier, int handle)
{
    (void)identifier;
    (void)handle;
}

void uartDeinit(void)
{
    if (s_port0Init) { halUartDeinit(HAL_UART_NUM_0); s_port0Init = false; }
    if (s_port1Init) { halUartDeinit(HAL_UART_NUM_1); s_port1Init = false; }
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

uint32_t uartPortRxBytes(uint8_t port)
{
    (void)port;
    return 0;
}

uint32_t uartPortRxDropped(uint8_t port)
{
    (void)port;
    return 0;
}

#endif /* TARGET_* */
