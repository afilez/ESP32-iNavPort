/*
 * SBUS serial-receiver frame parser and channel decoder.
 *
 * Reference: iNav 7.1.0-RC1 src/main/rx/sbus.c (state machine and footer set),
 * src/main/rx/sbus_channels.c (raw-to-microsecond scaling) and
 * src/main/rx/sbus_channels.h (wire layout and flag bits).
 */

#include "sbus.h"

#include <stddef.h>
#include <string.h>

static uint8_t s_buffer[SBUS_FRAME_SIZE];
static uint8_t s_length;
static bool s_inFrame;
static bool s_sawGarbage;
static bool s_hasFrame;
static bool s_linkValid;
static uint32_t s_lastFrameMs;
static sbusFrame_t s_frame;
static sbusStats_t s_stats;

static uint16_t rawFromFrame(const uint8_t *frame, uint8_t channel)
{
    const uint32_t bit = (uint32_t)channel * 11u;
    const uint32_t index = 1u + (bit >> 3);
    const uint32_t shift = bit & 7u;
    const uint32_t window = (uint32_t)frame[index] |
                            ((uint32_t)frame[index + 1u] << 8) |
                            ((uint32_t)frame[index + 2u] << 16);

    return (uint16_t)((window >> shift) & 0x7FFu);
}

static bool footerValid(uint8_t footer)
{
    return footer == 0x00u || footer == 0x04u || footer == 0x14u ||
           footer == 0x24u || footer == 0x34u;
}

uint16_t sbusRawToUs(uint16_t raw)
{
    uint32_t value = raw;
    uint32_t us;

    if (value < SBUS_RAW_MIN) {
        value = SBUS_RAW_MIN;
    } else if (value > SBUS_RAW_MAX) {
        value = SBUS_RAW_MAX;
    }

    us = (5u * value) / 8u + 880u;

    if (us < SBUS_US_MIN) {
        us = SBUS_US_MIN;
    } else if (us > SBUS_US_MAX) {
        us = SBUS_US_MAX;
    }

    return (uint16_t)us;
}

bool sbusParseFrame(const uint8_t *frame, sbusFrame_t *out)
{
    if (frame == NULL || out == NULL) {
        return false;
    }
    if (frame[0] != SBUS_SYNC_BYTE || !footerValid(frame[SBUS_FRAME_SIZE - 1u])) {
        return false;
    }

    for (uint8_t channel = 0; channel < SBUS_CHANNEL_COUNT; channel++) {
        out->channels[channel] = sbusRawToUs(rawFromFrame(frame, channel));
    }
    out->flags = frame[23];
    out->failsafe = (out->flags & SBUS_FLAG_FAILSAFE) != 0u;
    out->frameLost = (out->flags & SBUS_FLAG_FRAME_LOST) != 0u;
    out->valid = true;

    return true;
}

static void publishFrame(const sbusFrame_t *parsed, uint32_t nowMs)
{
    s_frame = *parsed;
    s_hasFrame = true;
    s_linkValid = !parsed->failsafe;
    s_lastFrameMs = nowMs;
    s_stats.validFrames++;
    if (parsed->failsafe) {
        s_stats.failsafeFrames++;
    }
    if (parsed->frameLost) {
        s_stats.lostFrames++;
    }
}

/*
 * A complete candidate failed validation.  Keep any later 0x0F already in the
 * buffer so a truncated or corrupted frame does not swallow the next start.
 */
static void resyncFromBuffer(void)
{
    for (uint8_t offset = 1u; offset < SBUS_FRAME_SIZE; offset++) {
        if (s_buffer[offset] != SBUS_SYNC_BYTE) {
            continue;
        }

        const uint8_t remaining = (uint8_t)(SBUS_FRAME_SIZE - offset);

        memmove(s_buffer, &s_buffer[offset], remaining);
        s_length = remaining;
        s_inFrame = true;
        s_sawGarbage = false;
        s_stats.resyncs++;
        return;
    }

    s_length = 0u;
    s_inFrame = false;
    s_sawGarbage = false;
    s_stats.resyncs++;
}

void sbusInit(void)
{
    memset(s_buffer, 0, sizeof(s_buffer));
    memset(&s_frame, 0, sizeof(s_frame));
    memset(&s_stats, 0, sizeof(s_stats));
    s_length = 0u;
    s_inFrame = false;
    s_sawGarbage = false;
    s_hasFrame = false;
    s_linkValid = false;
    s_lastFrameMs = 0u;
}

void sbusPushByte(uint8_t byte, uint32_t nowMs)
{
    if (!s_inFrame) {
        if (byte != SBUS_SYNC_BYTE) {
            s_sawGarbage = true;
            return;
        }

        if (s_sawGarbage) {
            s_stats.resyncs++;
            s_sawGarbage = false;
        }
        s_buffer[0] = byte;
        s_length = 1u;
        s_inFrame = true;
        return;
    }

    s_buffer[s_length++] = byte;
    if (s_length < SBUS_FRAME_SIZE) {
        return;
    }

    sbusFrame_t parsed;
    const bool frameOk = sbusParseFrame(s_buffer, &parsed);

    s_length = 0u;
    s_inFrame = false;

    if (frameOk) {
        publishFrame(&parsed, nowMs);
        return;
    }

    s_stats.frameErrors++;
    s_linkValid = false;
    resyncFromBuffer();
}

const uint16_t *sbusGetChannels(void)
{
    return s_frame.channels;
}

uint16_t sbusGetChannel(uint8_t index)
{
    return index < SBUS_CHANNEL_COUNT ? s_frame.channels[index] : 0u;
}

bool sbusHasFrame(void)
{
    return s_hasFrame;
}

bool sbusIsValid(void)
{
    return s_linkValid;
}

bool sbusIsFailsafe(void)
{
    return s_hasFrame && s_frame.failsafe;
}

bool sbusIsFrameLost(void)
{
    return s_hasFrame && s_frame.frameLost;
}

uint32_t sbusGetLastFrameMs(void)
{
    return s_lastFrameMs;
}

uint32_t sbusGetLastFrameAgeMs(uint32_t nowMs)
{
    if (!s_hasFrame) {
        return UINT32_MAX;
    }
    return nowMs - s_lastFrameMs;
}

bool sbusIsTimedOut(uint32_t nowMs)
{
    return !s_hasFrame ||
           sbusGetLastFrameAgeMs(nowMs) > SBUS_FRAME_TIMEOUT_MS;
}

void sbusGetStats(sbusStats_t *out)
{
    if (out != NULL) {
        *out = s_stats;
    }
}
