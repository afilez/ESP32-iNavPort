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

bool lpMspInit(bool rxInvert, bool txInvert)
{
    if (s_started) {
        return true;
    }

    lp_core_uart_cfg_t cfg = LP_CORE_UART_DEFAULT_CONFIG();
    cfg.uart_pin_cfg.tx_io_num = (gpio_num_t)TARGET_LP_UART_TX;
    cfg.uart_pin_cfg.rx_io_num = (gpio_num_t)TARGET_LP_UART_RX;
    cfg.uart_pin_cfg.rts_io_num = (gpio_num_t)-1;
    cfg.uart_pin_cfg.cts_io_num = (gpio_num_t)-1;
    cfg.uart_proto_cfg.baud_rate = TARGET_LP_UART_BAUD;

    if (lp_core_uart_init(&cfg) != ESP_OK) {
        return false;
    }

    lpMspApplyInvert(rxInvert, txInvert);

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
        uint32_t t = *tail;
        if (*head == t) {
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

#endif /* CONFIG_ULP_COPROC_ENABLED && CONFIG_ULP_COPROC_TYPE_LP_CORE */
