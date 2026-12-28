#include "sdkconfig.h"

#if CONFIG_ULP_COPROC_ENABLED && CONFIG_ULP_COPROC_TYPE_LP_CORE

#include <stddef.h>

#include "hal_lp_uart.h"
#include "target_config.h"
#include "lp_core/lp_uart_ring.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lp_core_uart.h"
#include "ulp_lp_core.h"
#include "lp_uart.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_private/gpio.h"

#include "hal/uart_ll.h"
#include "hal/uart_types.h"
#include "soc/lp_uart_struct.h"
#include "soc/uart_struct.h"

static bool s_started;

/* Last successful open parameters, so a runtime baud change can rebuild the
 * link without the caller having to repeat the pin/frame plan. */
static int s_txPin;
static int s_rxPin;
static uartFrameFormat_t s_frame;
static bool s_rxInvert;
static bool s_txInvert;
static bool s_openDrain;
static uint32_t s_baud;

static void lpUartApplyInvert(bool rxInvert, bool txInvert)
{
    uint32_t mask = 0;

    if (rxInvert) {
        mask |= UART_SIGNAL_RXD_INV;
    }
    if (txInvert) {
        mask |= UART_SIGNAL_TXD_INV;
    }
    if (mask != 0) {
        uart_ll_inverse_signal((uart_dev_t *)&LP_UART, mask);
    }
}

static uart_word_length_t lpUartDataBits(uint8_t bits)
{
    switch (bits) {
    case 5:  return UART_DATA_5_BITS;
    case 6:  return UART_DATA_6_BITS;
    case 7:  return UART_DATA_7_BITS;
    default: return UART_DATA_8_BITS;
    }
}

static uart_parity_t lpUartParity(uint8_t parity)
{
    return parity == HAL_UART_PARITY_EVEN ? UART_PARITY_EVEN
                                          : UART_PARITY_DISABLE;
}

static uart_stop_bits_t lpUartStopBits(uint8_t stopBits)
{
    return stopBits == HAL_UART_STOP_BITS_2 ? UART_STOP_BITS_2
                                            : UART_STOP_BITS_1;
}

bool lpUartInitPins(int txPin, int rxPin, uint32_t baud,
                   const uartFrameFormat_t *frame, bool rxInvert,
                   bool txInvert, bool openDrain)
{
    if (s_started) {
        return true;
    }
    if (frame == NULL) {
        return false;
    }

    lp_core_uart_cfg_t cfg = LP_CORE_UART_DEFAULT_CONFIG();

    cfg.uart_pin_cfg.tx_io_num = (gpio_num_t)(txPin >= 0 ? txPin : -1);
    cfg.uart_pin_cfg.rx_io_num = (gpio_num_t)(rxPin >= 0 ? rxPin : -1);
    cfg.uart_pin_cfg.rts_io_num = (gpio_num_t)-1;
    cfg.uart_pin_cfg.cts_io_num = (gpio_num_t)-1;
    cfg.uart_proto_cfg.baud_rate =
        (int)(baud != 0u ? baud : TARGET_LP_UART_BAUD);
    cfg.uart_proto_cfg.data_bits = lpUartDataBits(frame->dataBits);
    cfg.uart_proto_cfg.parity = lpUartParity(frame->parity);
    cfg.uart_proto_cfg.stop_bits = lpUartStopBits(frame->stopBits);
    cfg.uart_proto_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.uart_proto_cfg.rx_flow_ctrl_thresh = 0;

    if (lp_core_uart_init(&cfg) != ESP_OK) {
        return false;
    }

    lpUartApplyInvert(rxInvert, txInvert);

    if (openDrain && txPin >= 0) {
        (void)gpio_set_pull_mode((gpio_num_t)txPin, GPIO_FLOATING);
        if (gpio_od_enable((gpio_num_t)txPin) != ESP_OK) {
            return false;
        }
    }
    if (rxPin >= 0) {
        /* C6 LP IO pull-up lives in LP_IO.gpio[].fun_wpu; gpio_set_pull_mode()
         * alone only touches the HP IO_MUX and does not bias the LP UART RX
         * pad.  Open-drain keeps its external pull-up contract. */
        (void)gpio_set_pull_mode((gpio_num_t)rxPin,
                                 openDrain ? GPIO_FLOATING
                                           : GPIO_PULLUP_ONLY);
        if (rtc_gpio_is_valid_gpio((gpio_num_t)rxPin)) {
            if (openDrain) {
                (void)rtc_gpio_pullup_dis((gpio_num_t)rxPin);
                (void)rtc_gpio_pulldown_dis((gpio_num_t)rxPin);
            } else {
                (void)rtc_gpio_pulldown_dis((gpio_num_t)rxPin);
                (void)rtc_gpio_pullup_en((gpio_num_t)rxPin);
            }
        }
    }

    extern const uint8_t lp_uart_bin_start[] asm("_binary_lp_uart_bin_start");
    extern const uint8_t lp_uart_bin_end[] asm("_binary_lp_uart_bin_end");

    size_t binSize = (size_t)(lp_uart_bin_end - lp_uart_bin_start);
    if (ulp_lp_core_load_binary(lp_uart_bin_start, binSize) != ESP_OK) {
        return false;
    }

    ulp_lp_core_cfg_t runCfg = {
        .wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_HP_CPU,
    };
    if (ulp_lp_core_run(&runCfg) != ESP_OK) {
        return false;
    }

    s_started = true;
    s_txPin = txPin;
    s_rxPin = rxPin;
    s_frame = *frame;
    s_rxInvert = rxInvert;
    s_txInvert = txInvert;
    s_openDrain = openDrain;
    s_baud = baud != 0u ? baud : TARGET_LP_UART_BAUD;
    return true;
}

void lpUartDeinit(void)
{
    if (!s_started) {
        return;
    }
    ulp_lp_core_stop();
    s_started = false;
}

bool lpUartReconfigure(uint32_t baud)
{
    uint32_t previous;

    if (!s_started || baud == 0u) {
        return false;
    }

    previous = s_baud;
    ulp_lp_core_stop();

    /*
     * ulp_lp_core_stop() restarts the LP image with its own indices at zero.
     * Drop the HP-side consumer position so stale RX is not re-delivered, and
     * the HP-side TX producer position so stale TX is not re-sent.
     */
    ulp_lp_uart_tail = 0;
    ulp_lp_uart_tx_head = 0;

    s_started = false;
    if (lpUartInitPins(s_txPin, s_rxPin, baud, &s_frame, s_rxInvert,
                       s_txInvert, s_openDrain)) {
        return true;
    }

    /* Roll back to the last known-good rate so a failed retune does not leave
     * the port stopped while the usage table still reports it open. */
    s_started = false;
    if (previous != 0u) {
        (void)lpUartInitPins(s_txPin, s_rxPin, previous, &s_frame, s_rxInvert,
                             s_txInvert, s_openDrain);
    }
    return false;
}

uint32_t lpUartRxBytes(void)
{
    return (uint32_t)ulp_lp_uart_rx_bytes;
}

uint32_t lpUartRxDropped(void)
{
    return (uint32_t)ulp_lp_uart_rx_dropped;
}

uint32_t lpUartRxPending(void)
{
    volatile uint32_t *head;
    volatile uint32_t *tail;
    uint32_t h;
    uint32_t t;

    if (!s_started) {
        return 0u;
    }
    head = (volatile uint32_t *)&ulp_lp_uart_head;
    tail = (volatile uint32_t *)&ulp_lp_uart_tail;
    __sync_synchronize();
    h = *head;
    t = *tail;
    return lpUartRingUsed(h, t);
}

int lpUartRead(uint8_t *buf, int maxLen, int timeoutMs)
{
    if (buf == NULL || maxLen <= 0) {
        return 0;
    }

    const volatile uint8_t *ring = (const volatile uint8_t *)ulp_lp_uart_buf;
    volatile uint32_t *head = (volatile uint32_t *)&ulp_lp_uart_head;
    volatile uint32_t *tail = (volatile uint32_t *)&ulp_lp_uart_tail;

    int count = 0;
    TickType_t start = xTaskGetTickCount();

    while (count < maxLen) {
        uint32_t h = *head;
        uint32_t t = *tail;

        __sync_synchronize();
        if (h == t) {
            if (timeoutMs <= 0) {
                break;
            }
            if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeoutMs)) {
                break;
            }
            vTaskDelay(1);
            continue;
        }
        buf[count++] = ring[t & LP_UART_RING_MASK];
        __sync_synchronize();
        *tail = t + 1;
    }

    return count;
}

bool lpUartTxIdle(void)
{
    volatile uint32_t *head;
    volatile uint32_t *tail;

    if (!s_started) {
        return false;
    }
    head = (volatile uint32_t *)&ulp_lp_uart_tx_head;
    tail = (volatile uint32_t *)&ulp_lp_uart_tx_tail;
    __sync_synchronize();
    return *head == *tail;
}

bool lpUartWaitTxDone(uint32_t timeoutMs)
{
    volatile uint32_t *head;
    volatile uint32_t *tail;
    TickType_t start;

    if (!s_started) {
        return false;
    }

    head = (volatile uint32_t *)&ulp_lp_uart_tx_head;
    tail = (volatile uint32_t *)&ulp_lp_uart_tx_tail;
    start = xTaskGetTickCount();

    /*
     * Ring drain only, not the final stop bit on the wire.  The LP core
     * advances tail after writing to the LP UART FIFO, so the last byte may
     * still be shifting out.  This is enough to bound echo ordering for the
     * count-based filter; the LP IBUS path remains unverified on hardware.
     */
    for (;;) {
        __sync_synchronize();
        if (*head == *tail) {
            return true;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeoutMs)) {
            return false;
        }
        vTaskDelay(1);
    }
}

int lpUartWrite(const uint8_t *data, int len)
{
    if (!s_started || data == NULL || len <= 0) {
        return 0;
    }

    volatile uint8_t *ring = (volatile uint8_t *)ulp_lp_uart_tx_buf;
    volatile uint32_t *head = (volatile uint32_t *)&ulp_lp_uart_tx_head;
    volatile uint32_t *tail = (volatile uint32_t *)&ulp_lp_uart_tx_tail;
    uint32_t t = *tail;

    __sync_synchronize();
    return (int)lpUartTxEnqueue(ring, LP_UART_TX_RING_MASK,
                                LP_UART_TX_RING_SIZE, head, t, data,
                                (uint32_t)len);
}

int lpUartTryWrite(const uint8_t *data, int len)
{
    volatile uint8_t *ring;
    volatile uint32_t *head;
    volatile uint32_t *tail;
    uint32_t t;
    uint32_t queued;

    if (!s_started || data == NULL || len <= 0) {
        return 0;
    }

    ring = (volatile uint8_t *)ulp_lp_uart_tx_buf;
    head = (volatile uint32_t *)&ulp_lp_uart_tx_head;
    tail = (volatile uint32_t *)&ulp_lp_uart_tx_tail;
    t = *tail;

    __sync_synchronize();
    if (lpUartRingFree(*head, t, LP_UART_TX_RING_SIZE) < (uint32_t)len) {
        return 0;
    }
    queued = lpUartTxEnqueue(ring, LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                             head, t, data, (uint32_t)len);
    return queued == (uint32_t)len ? len : 0;
}


#endif /* CONFIG_ULP_COPROC_ENABLED && CONFIG_ULP_COPROC_TYPE_LP_CORE */
