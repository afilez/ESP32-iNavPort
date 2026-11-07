#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * Host stand-in for the serial platform used by msp_serial tests.  Unlike
 * mock_serial_platform.c it carries RX queues and TX capture so two MSP ports
 * can be driven concurrently without a real UART.
 */

void mockMspSerialReset(void);

/* Queue bytes as if they arrived on identifier. */
void mockMspSerialFeed(uint8_t identifier, const uint8_t *data, int len);

/* Capture of everything written through serialWrite(identifier). */
const uint8_t *mockMspSerialWritten(uint8_t identifier, int *len);
void mockMspSerialClearWritten(uint8_t identifier);

bool mockMspSerialIsOpen(uint8_t identifier);
