#include <stdint.h>

#include "msp_ring.h"
#include "ulp_lp_core_uart.h"

volatile uint32_t lp_msp_head;
volatile uint32_t lp_msp_tail;
volatile uint8_t lp_msp_buf[LP_MSP_RING_SIZE];

int main(void)
{
    uint8_t chunk[32];

    while (1) {
        int len = lp_core_uart_read_bytes(LP_UART_NUM_0, chunk, sizeof(chunk), 100000);
        if (len <= 0) {
            continue;
        }

        uint32_t head = lp_msp_head;
        uint32_t tail = lp_msp_tail;

        for (int i = 0; i < len; i++) {
            if ((uint32_t)(head - tail) >= LP_MSP_RING_SIZE) {
                break;
            }
            lp_msp_buf[head & LP_MSP_RING_MASK] = chunk[i];
            head++;
        }

        __sync_synchronize();
        lp_msp_head = head;
    }

    return 0;
}
