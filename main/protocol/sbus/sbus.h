/*
 * SBUS serial-receiver frame parser and channel decoder.
 *
 * Reference: iNav 7.1.0-RC1 src/main/rx/sbus.c, src/main/rx/sbus_channels.c and
 * src/main/rx/sbus_channels.h.
 *
 * Wire format (25 bytes, 100000 baud, 8E2, inverted):
 *   [0]      0x0F start byte
 *   [1..22]  16 channels x 11 bits, LSB first (176 bits total)
 *   [23]     flags: bit 0 = channel 17, bit 1 = channel 18,
 *                   bit 2 = frame lost, bit 3 = failsafe
 *   [24]     footer: 0x00 for SBUS; 0x04/0x14/0x24/0x34 for SBUS2 telemetry
 *
 * The parser is transport independent: the caller feeds received bytes and a
 * millisecond timestamp. It does not touch the UART, allocate memory or use
 * floating point. UART setup and the r68 target binding live elsewhere.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SBUS_FRAME_SIZE     25u
#define SBUS_CHANNEL_COUNT  16u
#define SBUS_BAUDRATE       100000u
#define SBUS_SYNC_BYTE      0x0Fu

#define SBUS_FLAG_CHANNEL_17 (1u << 0)
#define SBUS_FLAG_CHANNEL_18 (1u << 1)
#define SBUS_FLAG_FRAME_LOST (1u << 2)
#define SBUS_FLAG_FAILSAFE   (1u << 3)

/*
 * iNav 7.1.0-RC1 sbus_channels.c constants.  They come from the OpenTX-ppmus linear
 * fit documented in that file: raw 173 -> 988 us, raw 1812 -> 2012 us,
 * raw 993 -> 1500 us.  This parser applies the iNav safe-value formula and
 * then clamps the result to the 1000..2000 us output range.
 */
#define SBUS_RAW_MIN 173u
#define SBUS_RAW_MAX 1812u
#define SBUS_US_MIN  1000u
#define SBUS_US_MAX  2000u

/* Parser health threshold, not a flight failsafe timer. */
#ifndef SBUS_FRAME_TIMEOUT_MS
#define SBUS_FRAME_TIMEOUT_MS 100u
#endif

/* Whole-frame decode result.  `valid` means the delimiters were accepted. */
typedef struct {
    uint16_t channels[SBUS_CHANNEL_COUNT];
    uint8_t flags;
    bool valid;
    bool failsafe;
    bool frameLost;
} sbusFrame_t;

typedef struct {
    uint32_t validFrames;
    uint32_t frameErrors;
    uint32_t failsafeFrames;
    uint32_t lostFrames;
    uint32_t resyncs;
} sbusStats_t;

/* Reset the parser, the published channels and every counter. */
void sbusInit(void);

/* Feed one byte; nowMs is the caller's monotonic millisecond timestamp. */
void sbusPushByte(uint8_t byte, uint32_t nowMs);

/* Decode a complete 25-byte frame without touching parser state. */
bool sbusParseFrame(const uint8_t *frame, sbusFrame_t *out);

/* iNav-compatible raw channel value to microseconds, clamped to 1000..2000. */
uint16_t sbusRawToUs(uint16_t raw);

const uint16_t *sbusGetChannels(void);
uint16_t sbusGetChannel(uint8_t index);
bool sbusHasFrame(void);
bool sbusIsValid(void);
bool sbusIsFailsafe(void);
bool sbusIsFrameLost(void);
uint32_t sbusGetLastFrameMs(void);

/* UINT32_MAX when no frame has been accepted yet. */
uint32_t sbusGetLastFrameAgeMs(uint32_t nowMs);

/* True when no frame has been accepted or the last one is older than the
 * SBUS_FRAME_TIMEOUT_MS threshold. */
bool sbusIsTimedOut(uint32_t nowMs);

void sbusGetStats(sbusStats_t *out);
