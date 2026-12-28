#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uart/serial_port.h"

void mockSerialPlatformReset(void);
void mockSerialPlatformSetOpenFailure(bool fail);
bool mockSerialPlatformIsOpen(uint8_t identifier);
uint32_t mockSerialPlatformBaud(uint8_t identifier);
bool mockSerialPlatformRxInvert(uint8_t identifier);
serialCommMode_t mockSerialPlatformCommMode(uint8_t identifier);
uartFrameFormat_t mockSerialPlatformFrame(uint8_t identifier);
uint32_t mockSerialPlatformOpenCount(uint8_t identifier);
uint32_t mockSerialPlatformCloseCount(uint8_t identifier);
uint32_t mockSerialPlatformOpenTotal(void);
uint32_t mockSerialPlatformCloseTotal(void);
void mockSerialPlatformSetBaudFailure(uint8_t identifier, bool fail);
uint32_t mockSerialPlatformSetBaudCount(uint8_t identifier);
void mockSerialPlatformSetTxIdle(uint8_t identifier, bool idle);
bool mockSerialPlatformIsTxIdle(uint8_t identifier);
void mockSerialPlatformSetTryWriteFailure(uint8_t identifier, bool fail);

/*
 * Data queues for drivers that read and write through serial_port.  They are
 * the layered replacement for the port-level fake UART used by IBUS.
 */
void mockSerialPlatformQueueRx(uint8_t identifier, const uint8_t *data,
                               int len);
int mockSerialPlatformTakeTx(uint8_t identifier, uint8_t *buf, int maxLen);
int mockSerialPlatformTxPending(uint8_t identifier);
