#include <stdint.h>

#include "lp_uart_ring.h"
#include "ulp_lp_core_uart.h"

volatile uint32_t lp_uart_head;
volatile uint32_t lp_uart_tail;
volatile uint8_t lp_uart_buf[LP_UART_RING_SIZE];

volatile uint32_t lp_uart_tx_head;
volatile uint32_t lp_uart_tx_tail;
volatile uint8_t lp_uart_tx_buf[LP_UART_TX_RING_SIZE];

/* lp_uart_rx_bytes counts every byte read out of the LP UART FIFO into this
 * ring.  lp_uart_rx_dropped counts the subset that did not fit, so the bytes
 * actually stored in the ring are rx_bytes - rx_dropped. */
volatile uint32_t lp_uart_rx_bytes;
volatile uint32_t lp_uart_rx_dropped;

static void drainTx(void)
{
    uint32_t head = lp_uart_tx_head;
    uint32_t tail = lp_uart_tx_tail;
    uint32_t count = lpUartRingUsed(head, tail);
    uint32_t start;
    uint32_t chunk;

    if (count == 0u) {
        return;
    }
    __sync_synchronize();

    start = tail & LP_UART_TX_RING_MASK;
    chunk = lpUartRingContiguous(LP_UART_TX_RING_MASK, LP_UART_TX_RING_SIZE,
                                 tail, count);

    /* tx_chars fills only the free FIFO slots and returns the accepted count;
     * lp_core_uart_write_bytes would wait for TX-done and stall RX sampling. */
    int sent = lp_core_uart_tx_chars(LP_UART_NUM_0,
                                     (const void *)&lp_uart_tx_buf[start],
                                     chunk);
    if (sent <= 0) {
        return;
    }

    __sync_synchronize();
    lp_uart_tx_tail = tail + (uint32_t)sent;
}

static void pushRx(const uint8_t *chunk, int len)
{
    uint32_t head = lp_uart_head;
    uint32_t tail = lp_uart_tail;
    uint32_t stored = 0;

    for (int i = 0; i < len; i++) {
        if (lpUartRingUsed(head, tail) >= LP_UART_RING_SIZE) {
            break;
        }
        lp_uart_buf[head & LP_UART_RING_MASK] = chunk[i];
        head++;
        stored++;
    }

    lp_uart_rx_bytes += (uint32_t)len;
    if (stored < (uint32_t)len) {
        lp_uart_rx_dropped += (uint32_t)len - stored;
    }

    __sync_synchronize();
    lp_uart_head = head;
}

int main(void)
{
    uint8_t chunk[32];

    while (1) {
        /* The LP UART FIFO is 16 bytes; one read per wake left bytes queued
         * until the next loop.  Keep reading until it reports empty. */
        for (int i = 0; i < 8; i++) {
            int len = lp_core_uart_read_bytes(LP_UART_NUM_0, chunk,
                                              sizeof(chunk), 0);

            if (len <= 0) {
                break;
            }
            pushRx(chunk, len);
        }

        /* Drain several FIFO-sized chunks per wake; one chunk per loop made
         * multi-hundred-byte replies visibly late. */
        for (int i = 0; i < 8; i++) {
            drainTx();
        }
    }

    return 0;
}
