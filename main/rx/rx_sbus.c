/*
 * S.BUS receiver provider.
 *
 * 25-byte frames: 0x0F sync, 22 bytes holding 16 eleven-bit channels packed
 * LSB-first, a flags byte and a footer byte from the accepted set (0x00,
 * 0x04, 0x14, 0x24, 0x34).  Flags bit 1 is frame lost and bit 2 is the
 * receiver failsafe; a failsafe frame is published but not marked valid.
 *
 * Physical layer is 100000 baud, 8E2 and inverted.  The HAL cannot invert a
 * UART, so a caller that requests inversion (rxConfig_t.invertRx) is rejected
 * by rxApplyConfig and an external inverter is required.
 */

#include "rx/rx.h"

#include "platform.h"
#include "uart/uart_manager.h"

#include <string.h>

#define RX_SBUS_FRAME_SIZE  25
#define RX_SBUS_SYNC_BYTE   0x0F
#define RX_SBUS_FLAGS_INDEX 23
#define RX_SBUS_END_INDEX   24
#define RX_SBUS_PAYLOAD_FIRST 1
#define RX_SBUS_PAYLOAD_LAST  23

#define RX_SBUS_FLAG_FRAME_LOST (1u << 1)
#define RX_SBUS_FLAG_FAILSAFE   (1u << 2)

#define RX_SBUS_RAW_MIN  172u
#define RX_SBUS_RAW_MAX  1811u
#define RX_SBUS_RAW_SPAN (RX_SBUS_RAW_MAX - RX_SBUS_RAW_MIN)
#define RX_SBUS_US_SPAN  (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US)

static uint8_t s_uart;
static uint8_t s_buffer[RX_SBUS_FRAME_SIZE];
static uint8_t s_length;

static uint16_t s_decoded[RC_CHANNEL_COUNT];
static bool s_haveFrame;
static bool s_failsafe;
static bool s_frameLost;
static uint32_t s_lastFrameMs;

static uint16_t rawToUs(uint16_t raw)
{
    uint32_t scaled;

    if (raw <= RX_SBUS_RAW_MIN) {
        return RC_CHANNEL_MIN_US;
    }
    if (raw >= RX_SBUS_RAW_MAX) {
        return RC_CHANNEL_MAX_US;
    }
    scaled = (uint32_t)(raw - RX_SBUS_RAW_MIN) * RX_SBUS_US_SPAN;
    scaled = (scaled + RX_SBUS_RAW_SPAN / 2u) / RX_SBUS_RAW_SPAN;
    return (uint16_t)(RC_CHANNEL_MIN_US + scaled);
}

static bool endByteValid(uint8_t endByte)
{
    return endByte == 0x00u || endByte == 0x04u || endByte == 0x14u ||
           endByte == 0x24u || endByte == 0x34u;
}

static void decodeFrame(const uint8_t *frame)
{
    uint32_t accumulator = 0;
    int bits = 0;
    uint8_t channel = 0;
    uint8_t flags = frame[RX_SBUS_FLAGS_INDEX];

    for (int i = RX_SBUS_PAYLOAD_FIRST; i < RX_SBUS_PAYLOAD_LAST; i++) {
        accumulator |= (uint32_t)frame[i] << bits;
        bits += 8;
        while (bits >= 11 && channel < RC_CHANNEL_COUNT) {
            s_decoded[channel++] = rawToUs((uint16_t)(accumulator & 0x7FFu));
            accumulator >>= 11;
            bits -= 11;
        }
    }
    while (channel < RC_CHANNEL_COUNT) {
        s_decoded[channel++] = RC_CHANNEL_MIN_US;
    }

    s_failsafe = (flags & RX_SBUS_FLAG_FAILSAFE) != 0u;
    s_frameLost = (flags & RX_SBUS_FLAG_FRAME_LOST) != 0u;
    s_haveFrame = true;
    s_lastFrameMs = platformMillis();
}

static bool sbusInit(const rxConfig_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    s_uart = cfg->uartPort;
    s_length = 0;
    s_haveFrame = false;
    s_failsafe = false;
    s_frameLost = false;
    s_lastFrameMs = 0;
    memset(s_decoded, 0, sizeof(s_decoded));
    return true;
}

static void sbusProcess(void)
{
    uint8_t buffer[RX_SBUS_FRAME_SIZE];
    int len;

    while ((len = uartReadPort(s_uart, buffer, (int)sizeof(buffer), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            uint8_t byte = buffer[i];

            if (s_length == 0u && byte != RX_SBUS_SYNC_BYTE) {
                continue;
            }
            if (s_length >= RX_SBUS_FRAME_SIZE) {
                s_length = 0;
                continue;
            }

            s_buffer[s_length++] = byte;
            if (s_length < RX_SBUS_FRAME_SIZE) {
                continue;
            }

            s_length = 0;
            if (!endByteValid(s_buffer[RX_SBUS_END_INDEX])) {
                continue;
            }
            decodeFrame(s_buffer);
        }
    }
}

static void sbusRead(rcChannels_t *out)
{
    memcpy(out->us, s_decoded, sizeof(out->us));
    out->count = RC_CHANNEL_COUNT;
    out->valid = s_haveFrame && !s_failsafe;
    out->lastUpdateMs = s_lastFrameMs;
    out->linkQuality =
        (s_haveFrame && !s_frameLost && !s_failsafe) ? 100u : 0u;
}

const rxDriver_t rxSbusDriver = {
    .name = "SBUS",
    .init = sbusInit,
    .process = sbusProcess,
    .read = sbusRead,
};
