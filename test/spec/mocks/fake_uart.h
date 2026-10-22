/*
 * Deterministic fake UART and clock for host unit tests.
 *
 * The fake is linked into executables that exercise modules using the
 * port-level IBUS API (ibus_slave, ibus_esc).  It provides the product
 * symbols uartWriteIBUSPort(), uartReadIBUSPort(), platformMillis() and
 * platformMicros() so no platform code is required.
 */

#pragma once

#include <stdint.h>

#define FAKE_UART_PORT_COUNT 2

void fakeUartReset(void);
void fakeUartQueueRx(int port, const uint8_t *data, int len);
int  fakeUartTakeTx(int port, uint8_t *buf, int maxLen);
int  fakeUartTxPending(int port);

void fakeClockSetMs(uint32_t ms);
void fakeClockSetUs(uint32_t us);
uint32_t fakeClockGetMs(void);
uint32_t fakeClockGetUs(void);
