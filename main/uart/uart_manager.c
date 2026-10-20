/*
 * UART Manager Implementation.
 *
 * Protocol accessors map to the port bound by the selected TARGET
 * (see target_config.h). Unbound protocols return 0 and never touch a port.
 */

#include "platform_def.h"
#include "target_config.h"
#include "uart_config.h"

#ifdef TARGET_ESP32C6

#include "driver/uart.h"
#if TARGET_LP_UART
#include "lp_uart_msp.h"
#endif

static bool s_port0Init;
static bool s_port1Init;

static bool initUartPort(int num, uint32_t baud, int pinTx, int pinRx, int rxBufSize)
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
    if (uart_driver_install((uart_port_t)num, rxBufSize, 0, 0, NULL, 0) != ESP_OK) return false;
    return true;
}

bool uartInit(void)
{
    s_port0Init = false;
    s_port1Init = false;

    if (!initUartPort(0, TARGET_PORT0_BAUD, TARGET_PORT0_TX, TARGET_PORT0_RX, UART_BUF_MSP_SIZE)) {
        return false;
    }
    s_port0Init = true;

#if TARGET_PORT1_ENABLE
    if (!initUartPort(1, TARGET_PORT1_BAUD, TARGET_PORT1_TX, TARGET_PORT1_RX, UART_BUF_CRSF_SIZE)) {
        return false;
    }
    s_port1Init = true;
#endif

#if TARGET_LP_UART
    if (!lpMspInit()) {
        return false;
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

int uartWriteCRSF(const uint8_t *data, int len)
{
#if TARGET_CRSF_PORT >= 0
    return uart_write_bytes((uart_port_t)TARGET_CRSF_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
}

int uartWriteIBUS(const uint8_t *data, int len)
{
#if TARGET_IBUS_PORT >= 0
    return uart_write_bytes((uart_port_t)TARGET_IBUS_PORT, data, len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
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

int uartReadCRSF(uint8_t *buf, int timeoutMs)
{
#if TARGET_CRSF_PORT >= 0
    return uart_read_bytes((uart_port_t)TARGET_CRSF_PORT, buf,
                           UART_BUF_CRSF_SIZE, pdMS_TO_TICKS(timeoutMs));
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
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

int uartGetMSP(void)  { return TARGET_MSP_PORT; }
int uartGetCRSF(void) { return TARGET_CRSF_PORT; }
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

    if (!initHalPort(HAL_UART_NUM_0, TARGET_PORT0_BAUD, TARGET_PORT0_TX, TARGET_PORT0_RX)) {
        return false;
    }
    s_port0Init = true;

#if TARGET_PORT1_ENABLE
    if (!initHalPort(HAL_UART_NUM_1, TARGET_PORT1_BAUD, TARGET_PORT1_TX, TARGET_PORT1_RX)) {
        return false;
    }
    s_port1Init = true;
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

int uartWriteCRSF(const uint8_t *data, int len)
{
#if TARGET_CRSF_PORT >= 0
    return halUartWrite((hal_uart_num_t)TARGET_CRSF_PORT, data, (size_t)len);
#else
    (void)data;
    (void)len;
    return 0;
#endif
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

int uartReadCRSF(uint8_t *buf, int timeoutMs)
{
#if TARGET_CRSF_PORT >= 0
    return halUartRead((hal_uart_num_t)TARGET_CRSF_PORT, buf, UART_BUF_CRSF_SIZE, timeoutMs);
#else
    (void)buf;
    (void)timeoutMs;
    return 0;
#endif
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

int uartGetMSP(void)  { return TARGET_MSP_PORT; }
int uartGetCRSF(void) { return TARGET_CRSF_PORT; }
int uartGetIBUS(void) { return TARGET_IBUS_PORT; }

#endif /* TARGET_* */
