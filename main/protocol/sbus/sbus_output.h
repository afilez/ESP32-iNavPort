/*
 * SBUS servo-output wire encoder.
 *
 * Reference: iNav src/main/io/servo_sbus.c (25-byte V1 frame, 16 channels,
 * 100000 baud, 8E2, inverted TX) and src/main/rx/sbus_channels.h/.c
 * (11-bit channel packing and the microsecond <-> raw linear fit).
 *
 * The encoder is a pure byte builder; it never touches the SBUS receive
 * parser state and never calls a platform UART.  The sender writes through
 * serialTryWrite() on the runtime usage record when the TX buffer accepts it.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SBUS_OUTPUT_FRAME_SIZE     25u
#define SBUS_OUTPUT_CHANNEL_COUNT  16u
/* iNav servo_sbus.c indexes 16/17 update the two digital flag bits. */
#define SBUS_OUTPUT_DG1_CHANNEL    16u
#define SBUS_OUTPUT_DG2_CHANNEL    17u

/* Inverse of the iNav 5/8 + 880 formula, clamped to raw 173..1812. */
uint16_t sbusOutputUsToRaw(uint16_t pulseUs);

/* Build one V1 frame; flags is byte 23, end byte is always 0x00. */
void sbusOutputEncodeFrame(
    const uint16_t channelsUs[SBUS_OUTPUT_CHANNEL_COUNT], uint8_t flags,
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE]);

/*
 * Bind the configured SBUS output to the serial usage table.  A standalone
 * PORT_FUNCTION_SBUS_OUTPUT record or the phase-A RX_SERIAL|SERVO_SERIAL
 * extension (txInvert on a FULL_DUPLEX RX record) is accepted.  Returns false
 * and leaves the module inactive when no such record is open.
 */
bool sbusOutputInit(void);

void sbusOutputSetChannel(uint8_t channel, uint16_t pulseUs);
void sbusOutputSetChannels(const uint16_t *channelsUs, uint8_t count);
void sbusOutputSetFlags(uint8_t flags);
void sbusOutputSetFailsafe(bool failsafe);

/* Send the current frame when the serial TX buffer accepts it. */
void sbusOutputProcess(void);

bool sbusOutputIsActive(void);
uint8_t sbusOutputPort(void);
