#include "sdkconfig.h"

#if CONFIG_ULP_COPROC_ENABLED && CONFIG_ULP_COPROC_TYPE_LP_CORE

#include <stddef.h>

#include "lp_uart_msp.h"
#include "target_config.h"
#include "lp_core/msp_ring.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lp_core_uart.h"
#include "ulp_lp_core.h"
#include "lp_msp.h"

#include "driver/gpio.h"
#include "esp_private/gpio.h"

#include "hal/uart_ll.h"
#include "hal/uart_types.h"
#include "soc/lp_uart_struct.h"
#include "soc/uart_struct.h"

static bool s_started;

static void lpMspApplyInvert(bool rxInvert, bool txInvert)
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

static uart_word_length_t lpMspDataBits(uint8_t bits)
{
    switch (bits) {
    case 5:  return UART_DATA_5_BITS;
    case 6:  return UART_DATA_6_BITS;
    case 7:  return UART_DATA_7_BITS;
    default: return UART_DATA_8_BITS;
    }
}

static uart_parity_t lpMspParity(uint8_t parity)
{
    return parity == HAL_UART_PARITY_EVEN ? UART_PARITY_EVEN
                                          : UART_PARITY_DISABLE;
}

static uart_stop_bits_t lpMspStopBits(uint8_t stopBits)
{
    return stopBits == HAL_UART_STOP_BITS_2 ? UART_STOP_BITS_2
                                            : UART_STOP_BITS_1;
}

bool lpMspInitPins(int txPin, int rxPin, uint32_t baud,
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
    cfg.uart_proto_cfg.data_bits = lpMspDataBits(frame->dataBits);
    cfg.uart_proto_cfg.parity = lpMspParity(frame->parity);
    cfg.uart_proto_cfg.stop_bits = lpMspStopBits(frame->stopBits);
    cfg.uart_proto_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.uart_proto_cfg.rx_flow_ctrl_thresh = 0;

    if (lp_core_uart_init(&cfg) != ESP_OK) {
        return false;
    }

    lpMspApplyInvert(rxInvert, txInvert);

    if (openDrain && txPin >= 0) {
        (void)gpio_set_pull_mode((gpio_num_t)txPin, GPIO_FLOATING);
        if (gpio_od_enable((gpio_num_t)txPin) != ESP_OK) {
            return false;
        }
    }
    if (openDrain && rxPin >= 0) {
        (void)gpio_set_pull_mode((gpio_num_t)rxPin, GPIO_FLOATING);
    }

    extern const uint8_t lp_msp_bin_start[] asm("_binary_lp_msp_bin_start");
    extern const uint8_t lp_msp_bin_end[] asm("_binary_lp_msp_bin_end");

    size_t binSize = (size_t)(lp_msp_bin_end - lp_msp_bin_start);
    if (ulp_lp_core_load_binary(lp_msp_bin_start, binSize) != ESP_OK) {
        return false;
    }

    ulp_lp_core_cfg_t runCfg = {
        .wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_HP_CPU,
    };
    if (ulp_lp_core_run(&runCfg) != ESP_OK) {
        return false;
    }

    s_started = true;
    return true;
}

bool lpMspInit(bool rxInvert, bool txInvert)
{
#if defined(TARGET_LP_UART_TX) && defined(TARGET_LP_UART_TX_ENABLE)
    int txPin = (TARGET_LP_UART_TX_ENABLE && TARGET_LP_UART_TX >= 0)
                    ? TARGET_LP_UART_TX
                    : -1;
#else
    int txPin = -1;
#endif
    const uartFrameFormat_t frame = {
        (uint8_t)HAL_UART_DATA_BITS_8,
        (uint8_t)HAL_UART_PARITY_NONE,
        (uint8_t)HAL_UART_STOP_BITS_1,
    };

    return lpMspInitPins(txPin, TARGET_LP_UART_RX, TARGET_LP_UART_BAUD,
                         &frame, rxInvert, txInvert, false);
}

void lpMspDeinit(void)
{
    if (!s_started) {
        return;
    }
    ulp_lp_core_stop();
    s_started = false;
}

int lpMspRead(uint8_t *buf, int maxLen, int timeoutMs)
{
    if (buf == NULL || maxLen <= 0) {
        return 0;
    }

    const volatile uint8_t *ring = (const volatile uint8_t *)ulp_lp_msp_buf;
    volatile uint32_t *head = (volatile uint32_t *)&ulp_lp_msp_head;
    volatile uint32_t *tail = (volatile uint32_t *)&ulp_lp_msp_tail;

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
        buf[count++] = ring[t & LP_MSP_RING_MASK];
        __sync_synchronize();
        *tail = t + 1;
    }

    return count;
}

bool lpMspWaitTxDone(uint32_t timeoutMs)
{
    volatile uint32_t *head;
    volatile uint32_t *tail;
    TickType_t start;

    if (!s_started) {
        return false;
    }

    head = (volatile uint32_t *)&ulp_lp_msp_tx_head;
    tail = (volatile uint32_t *)&ulp_lp_msp_tx_tail;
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

int lpMspWrite(const uint8_t *data, int len)
{
    if (!s_started || data == NULL || len <= 0) {
        return 0;
    }

    volatile uint8_t *ring = (volatile uint8_t *)ulp_lp_msp_tx_buf;
    volatile uint32_t *head = (volatile uint32_t *)&ulp_lp_msp_tx_head;
    volatile uint32_t *tail = (volatile uint32_t *)&ulp_lp_msp_tx_tail;
    uint32_t t = *tail;

    __sync_synchronize();
    return (int)lpMspTxEnqueue(ring, LP_MSP_TX_RING_MASK, LP_MSP_TX_RING_SIZE,
                               head, t, data, (uint32_t)len);
}

#endif /* CONFIG_ULP_COPROC_ENABLED && CONFIG_ULP_COPROC_TYPE_LP_CORE */
