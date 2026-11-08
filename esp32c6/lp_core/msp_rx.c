#include <stdint.h>

#include "msp_ring.h"
#include "ulp_lp_core_uart.h"

volatile uint32_t lp_msp_head;
volatile uint32_t lp_msp_tail;
volatile uint8_t lp_msp_buf[LP_MSP_RING_SIZE];

volatile uint32_t lp_msp_tx_head;
volatile uint32_t lp_msp_tx_tail;
volatile uint8_t lp_msp_tx_buf[LP_MSP_TX_RING_SIZE];

static void drainTx(void)
{
    uint32_t head = lp_msp_tx_head;
    uint32_t tail = lp_msp_tx_tail;
    uint32_t count = lpMspRingUsed(head, tail);
    uint32_t start;
    uint32_t chunk;

    if (count == 0u) {
        return;
    }
    __sync_synchronize();

    start = tail & LP_MSP_TX_RING_MASK;
    chunk = lpMspRingContiguous(LP_MSP_TX_RING_MASK, LP_MSP_TX_RING_SIZE,
                                tail, count);

    /* tx_chars fills only the free FIFO slots and returns the accepted count;
     * lp_core_uart_write_bytes would wait for TX-done and stall RX sampling. */
    int sent = lp_core_uart_tx_chars(LP_UART_NUM_0,
                                     (const void *)&lp_msp_tx_buf[start],
                                     chunk);
    if (sent <= 0) {
        return;
    }

    __sync_synchronize();
    lp_msp_tx_tail = tail + (uint32_t)sent;
}

static void pushRx(const uint8_t *chunk, int len)
{
    uint32_t head = lp_msp_head;
    uint32_t tail = lp_msp_tail;

    for (int i = 0; i < len; i++) {
        if (lpMspRingUsed(head, tail) >= LP_MSP_RING_SIZE) {
            break;
        }
        lp_msp_buf[head & LP_MSP_RING_MASK] = chunk[i];
        head++;
    }

    __sync_synchronize();
    lp_msp_head = head;
}

int main(void)
{
    uint8_t chunk[32];

    while (1) {
        int len = lp_core_uart_read_bytes(LP_UART_NUM_0, chunk, sizeof(chunk),
                                          0);

        if (len > 0) {
            pushRx(chunk, len);
        }
        /* Drain several FIFO-sized chunks per wake; one chunk per loop made
         * multi-hundred-byte MSP replies visibly late. */
        for (int i = 0; i < 8; i++) {
            drainTx();
        }
    }

    return 0;
}
