/*
 * S.BUS receiver instance.
 *
 * Follows iNav 7.1.0-RC1 src/main/rx/sbus.c:226-310: sbusInit() installs the
 * runtime callbacks and the decoder state lives with the instance.  The local
 * fork keeps one sbus_runtime_internal_t per rxRuntimeConfig
 * (src/main/rx/sbus.c:226-306); this port uses a static array indexed by
 * runtime->instanceIndex, so two S.BUS receivers decode independently.
 *
 * 25-byte frames: 0x0F sync, 22 bytes holding 16 eleven-bit channels packed
 * LSB-first, a flags byte and a footer byte from the accepted set (0x00,
 * 0x04, 0x14, 0x24, 0x34).  Flags bit 1 is frame lost and bit 2 is the
 * receiver failsafe; a failsafe frame is published but not marked valid.
 *
 * Physical layer is 100000 baud, 8E2 and inverted.  rxApplyConfig() rejects a
 * request when the resolved port reports invertSupported == false.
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

typedef struct {
    uint8_t  uart;
    uint8_t  buffer[RX_SBUS_FRAME_SIZE];
    uint8_t  length;
    uint16_t decoded[RC_CHANNEL_COUNT];
    bool     haveFrame;
    bool     frameReady;
    bool     failsafe;
    bool     frameLost;
    uint32_t lastFrameMs;
} rx_sbus_data_t;

static rx_sbus_data_t s_data[RX_INSTANCE_MAX];

static rx_sbus_data_t *dataFor(const rxRuntimeConfig_t *runtime)
{
    uint8_t instance = runtime->instanceIndex;

    if (instance >= RX_INSTANCE_MAX) {
        instance = 0u;
    }
    return &s_data[instance];
}

static uint16_t rawToUs(uint16_t raw)
{
    uint32_t scaled;

    if (raw < RX_SBUS_RAW_MIN) {
        return (uint16_t)(RC_CHANNEL_MIN_US - (RX_SBUS_RAW_MIN - raw));
    }
    if (raw > RX_SBUS_RAW_MAX) {
        return (uint16_t)(RC_CHANNEL_MAX_US + (raw - RX_SBUS_RAW_MAX));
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

static void decodeFrame(rx_sbus_data_t *data, const uint8_t *frame)
{
    uint32_t accumulator = 0;
    int bits = 0;
    uint8_t channel = 0;
    uint8_t flags = frame[RX_SBUS_FLAGS_INDEX];

    for (int i = RX_SBUS_PAYLOAD_FIRST; i < RX_SBUS_PAYLOAD_LAST; i++) {
        accumulator |= (uint32_t)frame[i] << bits;
        bits += 8;
        while (bits >= 11 && channel < RC_CHANNEL_COUNT) {
            data->decoded[channel++] = rawToUs((uint16_t)(accumulator & 0x7FFu));
            accumulator >>= 11;
            bits -= 11;
        }
    }
    while (channel < RC_CHANNEL_COUNT) {
        data->decoded[channel++] = RC_CHANNEL_MIN_US;
    }

    data->failsafe = (flags & RX_SBUS_FLAG_FAILSAFE) != 0u;
    data->frameLost = (flags & RX_SBUS_FLAG_FRAME_LOST) != 0u;
    data->haveFrame = true;
    data->frameReady = true;
    data->lastFrameMs = platformMillis();
}

static bool sbusProcess(const rxRuntimeConfig_t *runtime)
{
    rx_sbus_data_t *data = (rx_sbus_data_t *)runtime->frameData;
    uint8_t buffer[RX_SBUS_FRAME_SIZE];
    int len;

    if (data == NULL) {
        return false;
    }

    while ((len = uartReadPort(runtime->uartPort, buffer, (int)sizeof(buffer),
                               0)) > 0) {
        for (int i = 0; i < len; i++) {
            uint8_t byte = buffer[i];

            if (data->length == 0u && byte != RX_SBUS_SYNC_BYTE) {
                continue;
            }
            if (data->length >= RX_SBUS_FRAME_SIZE) {
                data->length = 0u;
                continue;
            }

            data->buffer[data->length++] = byte;
            if (data->length < RX_SBUS_FRAME_SIZE) {
                continue;
            }

            data->length = 0u;
            if (!endByteValid(data->buffer[RX_SBUS_END_INDEX])) {
                continue;
            }
            decodeFrame(data, data->buffer);
        }
    }
    return true;
}

static uint16_t sbusReadRawRC(const rxRuntimeConfig_t *runtime, uint8_t chan)
{
    const rx_sbus_data_t *data = (const rx_sbus_data_t *)runtime->frameData;

    if (data == NULL || chan >= RC_CHANNEL_COUNT) {
        return RC_CHANNEL_MIN_US;
    }
    return data->decoded[chan];
}

static uint8_t sbusFrameStatus(rxRuntimeConfig_t *runtime)
{
    rx_sbus_data_t *data = (rx_sbus_data_t *)runtime->frameData;
    uint32_t nowMs;

    if (data == NULL) {
        return RX_FRAME_PENDING;
    }
    if (data->frameReady) {
        data->frameReady = false;
        return RX_FRAME_COMPLETE |
               (data->failsafe ? RX_FRAME_FAILSAFE : RX_FRAME_PENDING);
    }
    nowMs = platformMillis();
    if (data->haveFrame &&
        (uint32_t)(nowMs - data->lastFrameMs) > runtime->rxSignalTimeoutMs) {
        return RX_FRAME_FAILSAFE;
    }
    return RX_FRAME_PENDING;
}

static uint8_t sbusGetLinkQuality(const rxRuntimeConfig_t *runtime)
{
    const rx_sbus_data_t *data = (const rx_sbus_data_t *)runtime->frameData;

    if (data == NULL || !data->haveFrame || data->frameLost ||
        data->failsafe) {
        return 0u;
    }
    return 100u;
}

bool sbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    rx_sbus_data_t *data;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }
    data = dataFor(runtime);
    memset(data, 0, sizeof(*data));
    data->uart = cfg->uartPort;
    for (uint8_t channel = 0; channel < RC_CHANNEL_COUNT; ++channel) {
        data->decoded[channel] = RC_CHANNEL_MIN_US;
    }

    runtime->frameData = data;
    runtime->channelCount = RC_CHANNEL_COUNT;
    runtime->rcReadRawFn = sbusReadRawRC;
    runtime->rcFrameStatusFn = sbusFrameStatus;
    runtime->rcProcessFrameFn = sbusProcess;
    runtime->rcGetLinkQualityFn = sbusGetLinkQuality;
    return true;
}
