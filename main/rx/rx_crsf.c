/*
 * CRSF receiver provider.
 *
 * Reuses the per-port CRSF parser in main/protocol/crsf: CRC8/DVB-S2 and the
 * 11-bit channel unpack stay there.  This file only drains the configured
 * UART, notes 0x16 channel frames, and maps the 172..1811 raw range onto the
 * canonical 1000..2000 us band.
 */

#include "rx/rx.h"

#include "platform.h"
#include "protocol/crsf/crsf_protocol.h"
#include "uart/uart_manager.h"

#define RX_CRSF_READ_CHUNK 64
#define RX_CRSF_RAW_MIN    172u
#define RX_CRSF_RAW_MAX    1811u
#define RX_CRSF_RAW_SPAN   (RX_CRSF_RAW_MAX - RX_CRSF_RAW_MIN)
#define RX_CRSF_US_SPAN    (RC_CHANNEL_MAX_US - RC_CHANNEL_MIN_US)

static crsfParser_t s_parser;
static uint8_t s_uart;
static bool s_haveFrame;
static uint32_t s_lastFrameMs;

static uint16_t rawToUs(uint16_t raw)
{
    uint32_t scaled;

    if (raw <= RX_CRSF_RAW_MIN) {
        return RC_CHANNEL_MIN_US;
    }
    if (raw >= RX_CRSF_RAW_MAX) {
        return RC_CHANNEL_MAX_US;
    }
    scaled = (uint32_t)(raw - RX_CRSF_RAW_MIN) * RX_CRSF_US_SPAN;
    scaled = (scaled + RX_CRSF_RAW_SPAN / 2u) / RX_CRSF_RAW_SPAN;
    return (uint16_t)(RC_CHANNEL_MIN_US + scaled);
}

static bool crsfInit(const rxConfig_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    s_uart = cfg->uartPort;
    s_haveFrame = false;
    s_lastFrameMs = 0;
    crsfParserInit(&s_parser, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    return true;
}

static void crsfProcess(void)
{
    uint8_t buffer[RX_CRSF_READ_CHUNK];
    int len;

    while ((len = uartReadPort(s_uart, buffer, (int)sizeof(buffer), 0)) > 0) {
        for (int i = 0; i < len; i++) {
            if (!crsfParserProcessByte(&s_parser, buffer[i])) {
                continue;
            }
            if (crsfParserGetFrame(&s_parser)->type ==
                CRSF_FRAMETYPE_RC_CHANNELS_PACKED) {
                s_haveFrame = true;
                s_lastFrameMs = platformMillis();
            }
            crsfParserClearFrame(&s_parser);
        }
    }
}

static void crsfRead(rcChannels_t *out)
{
    const uint16_t *raw = crsfParserGetChannels(&s_parser);

    for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
        out->us[ch] = rawToUs(raw[ch]);
    }
    out->count = RC_CHANNEL_COUNT;
    out->valid = s_haveFrame;
    out->lastUpdateMs = s_lastFrameMs;
    out->linkQuality = crsfParserGetLinkQuality(&s_parser);
}

const rxDriver_t rxCrsfDriver = {
    .name = "CRSF",
    .init = crsfInit,
    .process = crsfProcess,
    .read = crsfRead,
};
