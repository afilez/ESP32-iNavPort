/*
 * JETI EX Bus receiver provider.
 *
 * Parser semantics follow iNav 8.0 src/main/rx/jetiexbus.c:155-235,
 * 238-261, 263-288.  File-scope single-instance statics are replaced by one
 * jetiExBusRxContext_t per RX_INSTANCE_MAX slot, referenced through
 * rxRuntimeConfig_t.frameData.
 *
 * D25 deviation: iNav timestamps every byte in the UART ISR.  This project
 * polls the serial FIFO from rxServiceJeti() at the 500 Hz JETI slot and has
 * no per-byte timestamps.  The provider batch-reads all pending bytes and only
 * asserts gapBefore for the first byte of a batch when the previous service
 * call read zero bytes and the elapsed time since lastByteReadUs is strictly
 * greater than EXBUS_MIN_FRAME_GAP_US.  Bytes within a batch, and consecutive
 * byte-bearing service calls, pass gapBefore=false.  A wire gap >1000 us that
 * falls between two byte-bearing service calls is therefore not observable;
 * this is the registered D25 deviation, not a resync heuristic.
 */

#include "rx/rx_jetiexbus.h"

#include "platform.h"
#include "uart/serial_port.h"

#include <string.h>

#define RX_JETI_READ_CHUNK 64

struct jetiExBusRxContext {
    uint8_t  framePosition;
    uint8_t  frameLength;
    uint8_t  frameState;
    uint8_t  requestState;
    uint8_t  frameMaxSize;
    uint8_t *frame;
    uint8_t  channelFrame[EXBUS_MAX_CHANNEL_FRAME_SIZE];
    uint8_t  requestFrame[EXBUS_MAX_REQUEST_FRAME_SIZE];
    uint16_t channelData[JETIEXBUS_CHANNEL_COUNT];
    uint32_t requestTimeUs;
    uint8_t  uartPort;
    uint32_t baud;
    bool     active;
    uint32_t lastByteReadUs;
    bool     lastServiceHadBytes;
};

static jetiExBusRxContext_t s_context[RX_INSTANCE_MAX];

static void parserFrameReset(jetiExBusRxContext_t *ctx)
{
    ctx->framePosition = 0;
    ctx->frameLength = EXBUS_MAX_CHANNEL_FRAME_SIZE;
}

static void parserResetAll(jetiExBusRxContext_t *ctx)
{
    parserFrameReset(ctx);
    ctx->frameState = EXBUS_STATE_ZERO;
    ctx->requestState = EXBUS_STATE_ZERO;
}

static void contextReset(jetiExBusRxContext_t *ctx, uint8_t port,
                         uint32_t baud)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->frameLength = EXBUS_MAX_CHANNEL_FRAME_SIZE;
    ctx->uartPort = port;
    ctx->baud = baud;
    ctx->active = true;
}

static jetiExBusRxContext_t *activeContext(void)
{
    for (uint8_t i = 0; i < RX_INSTANCE_MAX; i++) {
        if (s_context[i].active) {
            return &s_context[i];
        }
    }
    return NULL;
}

static void decodeChannelFrame(jetiExBusRxContext_t *ctx)
{
    uint8_t *exBusFrame = ctx->channelFrame;
    uint16_t header = ((uint16_t)exBusFrame[EXBUS_HEADER_SYNC] << 8) |
                      (uint16_t)exBusFrame[EXBUS_HEADER_REQ];

    switch (header) {
    case EXBUS_CHANNELDATA_DATA_REQUEST:
    case EXBUS_CHANNELDATA:
        for (uint8_t i = 0; i < JETIEXBUS_CHANNEL_COUNT; i++) {
            uint8_t frameAddr = (uint8_t)(EXBUS_HEADER_LEN + i * 2u);
            uint16_t value = ((uint16_t)exBusFrame[frameAddr + 1u] << 8);

            value = (uint16_t)(value + (uint16_t)exBusFrame[frameAddr]);
            ctx->channelData[i] = (uint16_t)(value >> 3);
        }
        break;
    default:
        break;
    }
}

static void parserInput(jetiExBusRxContext_t *ctx, uint8_t byte,
                        bool gapBefore, uint32_t gapUs, uint32_t nowUs)
{
    if (gapBefore && gapUs > EXBUS_MIN_FRAME_GAP_US) {
        parserResetAll(ctx);
    }

    if (ctx->framePosition == 0) {
        switch (byte) {
        case EXBUS_START_CHANNEL_FRAME:
            ctx->frameState = EXBUS_STATE_IN_PROGRESS;
            ctx->frame = ctx->channelFrame;
            ctx->frameMaxSize = EXBUS_MAX_CHANNEL_FRAME_SIZE;
            break;
        case EXBUS_START_REQUEST_FRAME:
            ctx->requestState = EXBUS_STATE_IN_PROGRESS;
            ctx->frame = ctx->requestFrame;
            /* iNav rx/jetiexbus.c:184 keeps 40 here while the header length
             * check below stays <= 9; preserved, never "fixed" to 9. */
            ctx->frameMaxSize = EXBUS_MAX_CHANNEL_FRAME_SIZE;
            break;
        default:
            return;
        }
    }

    if (ctx->framePosition == ctx->frameMaxSize) {
        parserResetAll(ctx);
        return;
    }

    if (ctx->frame != NULL &&
        (ctx->frame != ctx->requestFrame ||
         ctx->framePosition < EXBUS_MAX_REQUEST_FRAME_SIZE)) {
        ctx->frame[ctx->framePosition] = byte;
    }
    ctx->framePosition++;

    if (ctx->framePosition == EXBUS_HEADER_LEN) {
        uint8_t msgLen = ctx->frame[EXBUS_HEADER_MSG_LEN];

        if (ctx->frameState == EXBUS_STATE_IN_PROGRESS &&
            msgLen <= EXBUS_MAX_CHANNEL_FRAME_SIZE) {
            ctx->frameLength = msgLen;
            return;
        }
        if (ctx->requestState == EXBUS_STATE_IN_PROGRESS &&
            msgLen <= EXBUS_MAX_REQUEST_FRAME_SIZE) {
            ctx->frameLength = msgLen;
            return;
        }
        parserResetAll(ctx);
        return;
    }

    if (ctx->frameLength == ctx->framePosition) {
        if (ctx->frameState == EXBUS_STATE_IN_PROGRESS) {
            ctx->frameState = EXBUS_STATE_RECEIVED;
        }
        if (ctx->requestState == EXBUS_STATE_IN_PROGRESS) {
            ctx->requestState = EXBUS_STATE_RECEIVED;
            ctx->requestTimeUs = nowUs;
        }
        parserFrameReset(ctx);
    }
}

#ifdef TEST_MODE
void jetiExbusParserInput(jetiExBusRxContext_t *ctx, uint8_t byte,
                          bool gapBefore, uint32_t gapUs, uint32_t nowUs)
{
    if (ctx == NULL) {
        return;
    }
    parserInput(ctx, byte, gapBefore, gapUs, nowUs);
}
#endif

static void serviceContext(jetiExBusRxContext_t *ctx)
{
    uint8_t buf[RX_JETI_READ_CHUNK];
    uint32_t nowUs = platformMicros();
    uint32_t gapUs = nowUs - ctx->lastByteReadUs;
    bool firstByte = true;
    bool readAny = false;
    bool gapBeforeFirst = false;
    int len;

    while ((len = serialRead(ctx->uartPort, buf, (int)sizeof(buf), 0)) > 0) {
        if (!readAny) {
            gapBeforeFirst = !ctx->lastServiceHadBytes &&
                             gapUs > EXBUS_MIN_FRAME_GAP_US;
        }
        for (int i = 0; i < len; i++) {
            bool gapBefore = firstByte && gapBeforeFirst;

            parserInput(ctx, buf[i], gapBefore, gapUs, nowUs);
            firstByte = false;
        }
        readAny = true;
    }

    if (readAny) {
        ctx->lastByteReadUs = nowUs;
        ctx->lastServiceHadBytes = true;
    } else {
        ctx->lastServiceHadBytes = false;
    }
}

static bool jetiExbusProcess(const rxRuntimeConfig_t *runtime)
{
    jetiExBusRxContext_t *ctx;

    if (runtime == NULL) {
        return false;
    }
    ctx = (jetiExBusRxContext_t *)runtime->frameData;
    if (ctx == NULL || !ctx->active) {
        return false;
    }
    serviceContext(ctx);
    return true;
}

static uint16_t jetiExbusReadRawRC(const rxRuntimeConfig_t *runtime,
                                   uint8_t chan)
{
    const jetiExBusRxContext_t *ctx;

    if (runtime == NULL || chan >= runtime->channelCount) {
        return 0u;
    }
    ctx = (const jetiExBusRxContext_t *)runtime->frameData;
    if (ctx == NULL) {
        return 0u;
    }
    return ctx->channelData[chan];
}

static uint8_t jetiExbusFrameStatus(rxRuntimeConfig_t *runtime)
{
    jetiExBusRxContext_t *ctx;
    uint8_t frameStatus = RX_FRAME_PENDING;

    if (runtime == NULL) {
        return RX_FRAME_PENDING;
    }
    ctx = (jetiExBusRxContext_t *)runtime->frameData;
    if (ctx == NULL) {
        return RX_FRAME_PENDING;
    }

    if (ctx->frameState == EXBUS_STATE_RECEIVED) {
        if (jetiExBusCalcCRC16(ctx->channelFrame,
                               ctx->channelFrame[EXBUS_HEADER_MSG_LEN]) == 0) {
            decodeChannelFrame(ctx);
            frameStatus = RX_FRAME_COMPLETE;
        }
        ctx->frameState = EXBUS_STATE_ZERO;
    }
    return frameStatus;
}

bool jetiExbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    jetiExBusRxContext_t *ctx;
    uint8_t instance;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }
    instance = runtime->instanceIndex;
    if (instance >= RX_INSTANCE_MAX) {
        return false;
    }

    ctx = &s_context[instance];
    contextReset(ctx, cfg->uartPort,
                 cfg->baud != 0u ? cfg->baud : JETIEXBUS_BAUDRATE);

    runtime->frameData = ctx;
    runtime->channelCount = JETIEXBUS_CHANNEL_COUNT;
    runtime->rcReadRawFn = jetiExbusReadRawRC;
    runtime->rcFrameStatusFn = jetiExbusFrameStatus;
    runtime->rcProcessFrameFn = jetiExbusProcess;
    return true;
}

int jetiExbusPortId(void)
{
    const jetiExBusRxContext_t *ctx = activeContext();

    return ctx != NULL ? (int)ctx->uartPort : -1;
}

bool jetiExbusTakeRequest(uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE],
                          uint32_t *timeUs)
{
    const jetiExBusRxContext_t *ctx;

    if (frame == NULL || timeUs == NULL) {
        return false;
    }
    ctx = activeContext();
    if (ctx == NULL || ctx->requestState != EXBUS_STATE_RECEIVED) {
        return false;
    }
    memcpy(frame, ctx->requestFrame, EXBUS_MAX_REQUEST_FRAME_SIZE);
    *timeUs = ctx->requestTimeUs;
    return true;
}

void jetiExbusMarkProcessed(void)
{
    jetiExBusRxContext_t *ctx = activeContext();

    if (ctx != NULL) {
        ctx->requestState = EXBUS_STATE_PROCESSED;
    }
}

void jetiExbusResetRequest(void)
{
    jetiExBusRxContext_t *ctx = activeContext();

    if (ctx != NULL) {
        ctx->requestState = EXBUS_STATE_ZERO;
    }
}
