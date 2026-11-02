/*
 * Runtime serial-port usage table.
 *
 * Mirrors iNav 6.0 serialPortUsage_t (iNav/6.0/src/main/io/serial.h:113-116):
 * a port identifier, the single function currently owning it and the opened
 * handle.  Sharing follows iNav's isSerialPortShared() rule
 * (iNav/6.0/src/main/io/serial.c:240-243): a second open is allowed only for
 * an allowed pair and returns the existing handle.
 *
 * The platform UART is opened through serialPlatformOpen/Close, implemented by
 * uart_manager.  This file never includes a platform UART header.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "uart/uart_config.h"

typedef struct {
    uint8_t        identifier;
    portFunction_t function;
    int            handle;
} serialPortUsage_t;

#define SERIAL_PORT_NONE (-1)

/* Clear the usage table.  Idempotent. */
void serialInit(void);

/*
 * Open identifier for function.  Returns true and the live usage record.
 * A repeated open of the same function, or of an allowed shared pair, returns
 * the existing handle without touching the hardware.  A failed platform open
 * leaves the slot empty.
 */
bool serialOpen(uint8_t identifier, portFunction_t function, uint32_t baud,
                uartFrameFormat_t frame, bool rxInvert, bool txInvert,
                serialPortUsage_t **usageOut);

/* Close identifier; safe to call twice and when never opened. */
void serialClose(uint8_t identifier);

serialPortUsage_t *serialFindUsage(uint8_t identifier);

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs);
int serialWrite(uint8_t identifier, const uint8_t *data, int len);

/* Platform contract, implemented by uart_manager.c (or a host mock). */
bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, int *handle);
void serialPlatformClose(uint8_t identifier, int handle);
int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs);
int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len);
