#include "rc_source.h"

#include "target_config.h"
#include "platform.h"

#if TARGET_RC_SOURCE_CRSF

#include "protocol/crsf/crsf_protocol.h"
#include "uart/uart_manager.h"

#include <string.h>

#define RC_SOURCE_RX_CHUNK 64

static crsfParser_t s_parser;
static rcChannels_t s_channels;

static uint16_t rawToUs(uint16_t raw)
{
    if (raw <= 172) {
        return RC_CHANNEL_MIN_US;
    }
    if (raw >= 1811) {
        return RC_CHANNEL_MAX_US;
    }
    uint32_t scaled = (uint32_t)(raw - 172) * 1000u;
    scaled = (scaled + (1811 - 172) / 2) / (1811 - 172);
    return (uint16_t)(RC_CHANNEL_MIN_US + scaled);
}

bool rcSourceInit(void)
{
    crsfParserInit(&s_parser, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    memset(&s_channels, 0, sizeof(s_channels));
    s_channels.count = RC_CHANNEL_COUNT;
    return true;
}

void rcSourceProcess(void)
{
    uint8_t buffer[RC_SOURCE_RX_CHUNK];
    int len;

    while ((len = uartReadCRSFReceiver(buffer, sizeof(buffer), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            if (!crsfParserProcessByte(&s_parser, buffer[i])) {
                continue;
            }

            const crsfFrame_t *frame = crsfParserGetFrame(&s_parser);
            if (frame->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED) {
                const uint16_t *raw = crsfParserGetChannels(&s_parser);
                for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
                    s_channels.us[ch] = rawToUs(raw[ch]);
                }
                s_channels.valid = true;
                s_channels.lastUpdateMs = platformMillis();
                s_channels.linkQuality = crsfParserGetLinkQuality(&s_parser);
            } else if (frame->type == CRSF_FRAMETYPE_LINK_STATISTICS) {
                s_channels.linkQuality = crsfParserGetLinkQuality(&s_parser);
            }
            crsfParserClearFrame(&s_parser);
        }
    }
}

const rcChannels_t *rcSourceGetChannels(void)
{
    return &s_channels;
}

#elif defined(TARGET_RC_SOURCE_IBUS) && TARGET_RC_SOURCE_IBUS

#include "protocol/ibus/ibus_slave.h"

#include <string.h>

static rcChannels_t s_channels;

static uint16_t clampToUs(uint16_t raw)
{
    if (raw < RC_CHANNEL_MIN_US) {
        return RC_CHANNEL_MIN_US;
    }
    if (raw > RC_CHANNEL_MAX_US) {
        return RC_CHANNEL_MAX_US;
    }
    return raw;
}

bool rcSourceInit(void)
{
    memset(&s_channels, 0, sizeof(s_channels));
    s_channels.count = IBUS_SLAVE_CHANNEL_COUNT;
    s_channels.valid = false;
    s_channels.linkQuality = 0;
    return true;
}

void rcSourceProcess(void)
{
    const ibusSlaveChannels_t *slave = ibusSlaveGetChannels();

    if (slave == NULL || !slave->valid) {
        return;
    }

    for (uint8_t i = 0; i < IBUS_SLAVE_CHANNEL_COUNT; i++) {
        s_channels.us[i] = clampToUs(slave->raw[i]);
    }
    s_channels.valid = true;
    s_channels.lastUpdateMs = slave->lastUpdateMs;
    s_channels.linkQuality = 0;
    s_channels.count = IBUS_SLAVE_CHANNEL_COUNT;
}

const rcChannels_t *rcSourceGetChannels(void)
{
    return &s_channels;
}

#else

static rcChannels_t s_empty;

bool rcSourceInit(void)
{
    s_empty.count = RC_CHANNEL_COUNT;
    s_empty.valid = false;
    return true;
}
void rcSourceProcess(void) {}
const rcChannels_t *rcSourceGetChannels(void) { return &s_empty; }

#endif
