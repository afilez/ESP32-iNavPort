#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uart/uart_config.h"

/*
 * Plan-driven entry point.  A negative txPin leaves LP TX unconfigured.
 * baud == 0 selects TARGET_LP_UART_BAUD; frame selects the 8N1/8E2 mapping.
 */
bool lpMspInitPins(int txPin, int rxPin, uint32_t baud,
                   const uartFrameFormat_t *frame, bool rxInvert,
                   bool txInvert, bool openDrain);

/* Compatibility wrapper: TARGET_LP_UART_TX_ENABLE gates the capability pad
 * and TARGET_LP_UART_BAUD supplies the rate. */
bool lpMspInit(bool rxInvert, bool txInvert);
void lpMspDeinit(void);
int  lpMspRead(uint8_t *buf, int maxLen, int timeoutMs);

/* Queue bytes into the LP SRAM TX ring for the LP core to drain.  Returns the
 * accepted count (0 when the ring is full or the core is stopped); never
 * blocks. */
int  lpMspWrite(const uint8_t *data, int len);

/*
 * Wait until the LP TX ring is empty.  This observes ring drain, not the final
 * wire bit: the LP core has already handed the bytes to the LP UART FIFO when
 * it advances tail.  The LP IBUS path is not bench-verified yet.
 */
bool lpMspWaitTxDone(uint32_t timeoutMs);
