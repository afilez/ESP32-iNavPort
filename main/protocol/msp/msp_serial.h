/*
 * MSP serial service: allocate parser contexts from the runtime serial usage
 * table, pump bytes and route command replies through the owning transport.
 *
 * Reference: iNav src/main/msp/msp_serial.c (mspSerialInit,
 * mspSerialAllocatePorts, mspSerialProcessOnePort).
 */

#pragma once

#include "msp_protocol.h"

#define MSP_SERIAL_IDENTIFIER_CONSOLE MSP_PORT_IDENTIFIER_NONE

extern mspPort_t mspPorts[MAX_MSP_PORT_COUNT];

/* Reset every UART context.  Call after serialInit()/uartInit(). */
void mspSerialInit(void);

/* Bind one parser context to every live FUNCTION_MSP usage record.  Existing
 * UART bindings are rebuilt so a runtime apply does not leave stale contexts. */
void mspSerialAllocatePorts(void);

/* Pump every allocated UART context.  One command is processed per port per
 * call, matching iNav's non-blocking loop. */
void mspSerialProcess(void);

void mspSerialProcessOnePort(mspPort_t *port);

/* Dispatch a completed packet and write the reply through the port transport.
 * Sensor messages go to mspSensorProcessPacket() and never reply. */
void mspSerialProcessCommand(mspPort_t *port);

/* Number of allocated UART contexts (the console instance is not counted). */
uint8_t mspSerialPortCount(void);
