/*
 * CRSF receiver instance.
 *
 * Follows iNav 7.1.0-RC1 src/main/rx/crsf.c:129-235: crsfRxInit() installs the
 * runtime callbacks and each instance owns its protocol state.  The local
 * fork keeps one crsf_rx_data_t per rxRuntimeConfig (src/main/rx/crsf.c:
 * 55,275-365); this port does the same with a static array indexed by
 * runtime->instanceIndex.  The CRC8/DVB-S2 and 11-bit unpack stay in
 * main/protocol/crsf.
 */

#include "rx/rx.h"

#include "platform.h"
#include "protocol/crsf/crsf_protocol.h"
#include "uart/uart_manager.h"

#include <string.h>

#define RX_CRSF_READ_CHUNK 64
#define RX_CRSF_RAW_MIN    172u
#define RX_CRSF_RAW_MAX    1811u
#define RX_CRSF_RAW_SPAN   (RX_CRSF_RAW_MAX - RX_CRSF_RAW_MIN)
#define RX_CRSF_US_SPAN    (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US)

typedef struct {
    crsfParser_t parser;
    uint8_t      uart;
    bool         frameReady;
    bool         haveFrame;
    uint32_t     lastFrameMs;
} rx_crsf_data_t;

static rx_crsf_data_t s_data[RX_INSTANCE_MAX];

static rx_crsf_data_t *dataFor(const rxRuntimeConfig_t *runtime)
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

    if (raw < RX_CRSF_RAW_MIN) {
        return (uint16_t)(RC_CHANNEL_MIN_US - (RX_CRSF_RAW_MIN - raw));
    }
    if (raw > RX_CRSF_RAW_MAX) {
        return (uint16_t)(RC_CHANNEL_MAX_US + (raw - RX_CRSF_RAW_MAX));
    }
    scaled = (uint32_t)(raw - RX_CRSF_RAW_MIN) * RX_CRSF_US_SPAN;
    scaled = (scaled + RX_CRSF_RAW_SPAN / 2u) / RX_CRSF_RAW_SPAN;
    return (uint16_t)(RC_CHANNEL_MIN_US + scaled);
}

static bool crsfProcess(const rxRuntimeConfig_t *runtime)
{
    rx_crsf_data_t *data = (rx_crsf_data_t *)runtime->frameData;
    uint8_t buffer[RX_CRSF_READ_CHUNK];
    int len;

    if (data == NULL) {
        return false;
    }

    while ((len = uartReadPort(runtime->uartPort, buffer, (int)sizeof(buffer),
                               0)) > 0) {
        for (int i = 0; i < len; i++) {
            if (!crsfParserProcessByte(&data->parser, buffer[i])) {
                continue;
            }
            if (crsfParserGetFrame(&data->parser)->type ==
                CRSF_FRAMETYPE_RC_CHANNELS_PACKED) {
                data->frameReady = true;
                data->haveFrame = true;
                data->lastFrameMs = platformMillis();
            }
            crsfParserClearFrame(&data->parser);
        }
    }
    return true;
}

static uint16_t crsfReadRawRC(const rxRuntimeConfig_t *runtime, uint8_t chan)
{
    const rx_crsf_data_t *data = (const rx_crsf_data_t *)runtime->frameData;
    const uint16_t *raw;

    if (data == NULL || chan >= RC_CHANNEL_COUNT) {
        return RC_CHANNEL_MIN_US;
    }
    raw = crsfParserGetChannels(&data->parser);
    return rawToUs(raw[chan]);
}

static uint8_t crsfFrameStatus(rxRuntimeConfig_t *runtime)
{
    rx_crsf_data_t *data = (rx_crsf_data_t *)runtime->frameData;
    uint32_t nowMs;

    if (data == NULL) {
        return RX_FRAME_PENDING;
    }
    if (data->frameReady) {
        data->frameReady = false;
        return RX_FRAME_COMPLETE;
    }
    nowMs = platformMillis();
    if (data->haveFrame &&
        (uint32_t)(nowMs - data->lastFrameMs) > runtime->rxSignalTimeoutMs) {
        return RX_FRAME_FAILSAFE;
    }
    return RX_FRAME_PENDING;
}

static uint8_t crsfGetLinkQuality(const rxRuntimeConfig_t *runtime)
{
    const rx_crsf_data_t *data = (const rx_crsf_data_t *)runtime->frameData;

    if (data == NULL) {
        return 0u;
    }
    return crsfParserGetLinkQuality(&data->parser);
}

bool crsfRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    rx_crsf_data_t *data;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }
    data = dataFor(runtime);
    memset(data, 0, sizeof(*data));
    data->uart = cfg->uartPort;
    crsfParserInit(&data->parser, CRSF_ADDRESS_FLIGHT_CONTROLLER);

    runtime->frameData = data;
    runtime->channelCount = RC_CHANNEL_COUNT;
    runtime->rcReadRawFn = crsfReadRawRC;
    runtime->rcFrameStatusFn = crsfFrameStatus;
    runtime->rcProcessFrameFn = crsfProcess;
    runtime->rcGetLinkQualityFn = crsfGetLinkQuality;
    return true;
}
