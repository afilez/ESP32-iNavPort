/*
 * Runtime serial-port usage table.
 *
 * Mirrors iNav 7.1.0-RC1 serialPortUsage_t (inav-6.0/src/main/io/serial.h:113-116):
 * a port identifier, the single function currently owning it and the opened
 * handle.  Sharing follows iNav's isSerialPortShared() rule
 * (inav-6.0/src/main/io/serial.c:240-243): a second open is allowed only for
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
    uint8_t           identifier;
    portFunction_t    function;
    int               handle;
    uint32_t          baud;
    uartFrameFormat_t frame;
    bool              rxInvert;
    bool              txInvert;
    serialCommMode_t  commMode;
} serialPortUsage_t;

#define SERIAL_PORT_NONE (-1)

/*
 * The USB Serial/JTAG console and the BLE bridge are transports like any UART,
 * but they are not persisted port-config rows: rows
 * 0..PORT_CONFIG_PORT_COUNT-1 stay the physical UARTs.  USB and BLE get their
 * own usage-table slots at the end (USB slot 4, BLE slot 5) so console.c and
 * the MSP service use serialRead/serialWrite/serialTryWrite exactly like a
 * UART.
 */
#define SERIAL_PORT_USB   (PORT_CONFIG_PORT_COUNT)
#define SERIAL_PORT_BLE   (PORT_CONFIG_PORT_COUNT + 1)
#define SERIAL_PORT_COUNT (PORT_CONFIG_PORT_COUNT + 2)

/*
 * Initialise the UART usage slots.  Idempotent.  An already-open USB console
 * or BLE slot is preserved because uartInit() calls this again after
 * consoleInit()/mspSerialInit() have claimed them; neither is part of the
 * persisted UART configuration.
 */
void serialInit(void);

/*
 * Open identifier for function with the resolved communication mode.  Returns
 * true and the live usage record.  A repeated open of the same function, or of
 * an allowed shared pair, returns the existing handle without touching the
 * hardware.  A failed platform open leaves the slot empty.
 */
bool serialOpen(uint8_t identifier, portFunction_t function, uint32_t baud,
                uartFrameFormat_t frame, bool rxInvert, bool txInvert,
                serialCommMode_t commMode, serialPortUsage_t **usageOut);

/* Close identifier; safe to call twice and when never opened. */
void serialClose(uint8_t identifier);

serialPortUsage_t *serialFindUsage(uint8_t identifier);

/*
 * Iterate the live usage table by function.  PORT_FUNCTION_NONE slots and
 * closed slots are skipped.  serialFindNextByFunction() continues after
 * afterIdentifier; pass the identifier of the last returned record.  Both
 * return the live record owned by serial_port, not a copy.
 */
serialPortUsage_t *serialFindFirstByFunction(portFunction_t function);
serialPortUsage_t *serialFindNextByFunction(portFunction_t function,
                                            uint8_t afterIdentifier);

/*
 * Apply a resolved runtime view: close every open port whose function, baud,
 * frame or inversion changed, then reopen the affected bindings.  Unchanged
 * ports are left untouched.  A failed open leaves that slot empty and makes
 * the call return false; other ports are still processed.
 *
 * The caller owns the platform view (uartSetPortConfig) and any consumer
 * re-initialisation (RX/MSP parser state); this function only owns the usage
 * table and the platform open/close calls.
 */
bool serialApplyConfig(const portConfig_t *view);

/* Change the baud rate of an open port.  Fails for an unopened slot or when
 * the platform rejects the change; usage->baud is updated only on success. */
bool serialSetBaudRate(uint8_t identifier, uint32_t baud);

int serialRead(uint8_t identifier, uint8_t *buf, int maxLen, int timeoutMs);
int serialWrite(uint8_t identifier, const uint8_t *data, int len);

/*
 * All-or-nothing, non-blocking write.  Returns len only when the whole frame
 * was accepted by the platform; returns 0 when the port cannot take all of it
 * now.  It never blocks and never leaves a partial frame behind.  Used for
 * MSP_SIMULATOR (HIL) replies so an external client can never stall the
 * control slot.
 */
int serialTryWrite(uint8_t identifier, const uint8_t *data, int len);

/*
 * Wait until the port's previously enqueued TX bytes have left the
 * peripheral.  serialWrite() only enqueues.  A half-duplex protocol needs this
 * before it can trust that the locally looped-back echo has arrived and can
 * arm a count of bytes to discard.  Returns false when the port is not open or
 * the drain times out.
 */
bool serialWaitTxDone(uint8_t identifier, uint32_t timeoutMs);

/*
 * Half-duplex RX gating: mask the port's RX interrupts before transmitting
 * and clear the driver/hardware RX FIFO before re-enabling them, so a local
 * loopback echo is never parsed as peer traffic.
 */
void serialRxPause(uint8_t identifier);
void serialRxResume(uint8_t identifier);

/* Platform contract, implemented by uart_manager.c (or a host mock). */
bool serialPlatformOpen(uint8_t identifier, uint32_t baud,
                        const uartFrameFormat_t *frame, bool rxInvert,
                        bool txInvert, serialCommMode_t commMode, int *handle);
bool serialPlatformSetBaudRate(uint8_t identifier, int handle, uint32_t baud);
void serialPlatformClose(uint8_t identifier, int handle);
int serialPlatformRead(uint8_t identifier, int handle, uint8_t *buf,
                       int maxLen, int timeoutMs);
int serialPlatformWrite(uint8_t identifier, int handle, const uint8_t *data,
                        int len);
/* Whole-frame variant of serialPlatformWrite; returns len or 0, never blocks.
 * A platform without a non-blocking primitive returns 0. */
int serialPlatformTryWrite(uint8_t identifier, int handle, const uint8_t *data,
                           int len);
bool serialPlatformWaitTxDone(uint8_t identifier, int handle,
                              uint32_t timeoutMs);
void serialPlatformRxPause(uint8_t identifier, int handle);
void serialPlatformRxResume(uint8_t identifier, int handle);
