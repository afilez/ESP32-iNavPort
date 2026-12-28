#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uart/uart_config.h"

/*
 * Plan-driven entry point.  A negative txPin leaves LP TX unconfigured.
 * baud == 0 selects TARGET_LP_UART_BAUD; frame selects the 8N1/8E2 mapping.
 */
bool lpUartInitPins(int txPin, int rxPin, uint32_t baud,
                    const uartFrameFormat_t *frame, bool rxInvert,
                    bool txInvert, bool openDrain);

void lpUartDeinit(void);

/*
 * Retune the running LP UART.  Returns false when the link is not started or
 * baud is 0; the saved pins, frame and inversion flags are reused, and the
 * HP-side ring positions are reset so a restarted LP image cannot re-deliver
 * stale RX or re-send stale TX.
 */
bool lpUartReconfigure(uint32_t baud);

/* RX bytes read from the LP UART FIFO by the LP ring producer since boot. */
uint32_t lpUartRxBytes(void);

/* RX bytes dropped by the LP ring producer since boot. */
uint32_t lpUartRxDropped(void);

/*
 * RX bytes already moved into the HP-shared RX ring.  Bytes still in the LP
 * UART FIFO are excluded.  Returns 0 when the LP link is stopped.
 */
uint32_t lpUartRxPending(void);

int  lpUartRead(uint8_t *buf, int maxLen, int timeoutMs);

/* Queue bytes into the LP SRAM TX ring for the LP core to drain.  Returns the
 * accepted count (0 when the ring is full or the core is stopped); never
 * blocks. */
int  lpUartWrite(const uint8_t *data, int len);

/* All-or-nothing variant: queue the whole frame or nothing.  Returns len when
 * the LP TX ring had room for every byte, 0 otherwise; never blocks and never
 * leaves a partial frame. */
int  lpUartTryWrite(const uint8_t *data, int len);

/*
 * Non-blocking TX idle query: true when the LP TX ring is empty
 * (head == tail).  As lpUartWaitTxDone() documents, this observes ring drain
 * only and does not guarantee the final wire bit.  Returns false when stopped.
 */
bool lpUartTxIdle(void);

/*
 * Wait until the LP TX ring is empty.  This observes ring drain, not the final
 * wire bit: the LP core has already handed the bytes to the LP UART FIFO when
 * it advances tail.  The LP byte path is not bench-verified yet.
 */
bool lpUartWaitTxDone(uint32_t timeoutMs);
