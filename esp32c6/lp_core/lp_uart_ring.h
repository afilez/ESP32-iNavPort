/*
 * LP core <-> HP core ring buffers for the LP UART byte path.
 *
 * The RX ring (HP <- LP) predates the TX path and keeps its ABI: the HP side
 * maps the exported lp_uart_head/lp_uart_tail/lp_uart_buf symbols through the
 * generated ulp_lp_uart_* wrappers.  The TX ring (HP -> LP) is a separate ring
 * with the same single-producer/single-consumer discipline.
 *
 * Indices are free-running uint32_t counters, masked for the buffer access.
 * The producer publishes the new index only after the payload write and the
 * consumer samples the producer index before reading, so a one-way release /
 * acquire barrier is enough on both directions.
 */
#pragma once

#include <stdint.h>

/* RX ring: LP writes, HP reads. */
#define LP_UART_RING_SIZE 256
#define LP_UART_RING_MASK (LP_UART_RING_SIZE - 1)

/* TX ring: HP writes, LP drains into the LP UART FIFO.  A full reply frame can
 * exceed one ring; the remainder is queued on the next call.  The two rings
 * still leave the LP shared SRAM budget well inside
 * CONFIG_ULP_COPROC_RESERVE_MEM. */
#define LP_UART_TX_RING_SIZE 512
#define LP_UART_TX_RING_MASK (LP_UART_TX_RING_SIZE - 1)

static inline uint32_t lpUartRingUsed(uint32_t head, uint32_t tail)
{
    return head - tail;
}

static inline uint32_t lpUartRingFree(uint32_t head, uint32_t tail,
                                      uint32_t size)
{
    uint32_t used = head - tail;

    return used >= size ? 0u : (size - used);
}

/* Bytes readable from tail without wrapping past the physical buffer end.
 * A consumer that hands the pointer to a contiguous write/read API must cap
 * the request with this value and drain the wrapped run on the next pass. */
static inline uint32_t lpUartRingContiguous(uint32_t mask, uint32_t size,
                                            uint32_t tail, uint32_t count)
{
    uint32_t start = tail & mask;
    uint32_t chunk = size - start;

    return chunk > count ? count : chunk;
}

/*
 * Copy up to len bytes into the TX ring.  Returns the accepted count; a full
 * ring accepts 0 and the caller sends the remainder on a later call.  The
 * function never blocks.
 */
static inline uint32_t lpUartTxEnqueue(volatile uint8_t *buf, uint32_t mask,
                                       uint32_t size, volatile uint32_t *head,
                                       uint32_t tail, const uint8_t *data,
                                       uint32_t len)
{
    uint32_t h = *head;
    uint32_t freeSpace = lpUartRingFree(h, tail, size);
    uint32_t count = len < freeSpace ? len : freeSpace;

    for (uint32_t i = 0; i < count; ++i) {
        buf[(h + i) & mask] = data[i];
    }
    if (count != 0u) {
        __sync_synchronize();
        *head = h + count;
    }
    return count;
}
