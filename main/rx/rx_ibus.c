/*
 * FlySky iBUS receiver instance.
 *
 * Follows iNav 6.0 src/main/rx/ibus.c:205-240: ibusInit() installs the
 * runtime callbacks.  Unlike CRSF and S.BUS, the parser in
 * main/protocol/ibus/ibus_slave.c is a single static decoder bound to
 * TARGET_IBUS_SLAVE_PORT, so two iBUS instances cannot hold independent
 * decoder state.  The reference fork has the same limitation for this module
 * (the local project does not fork ibus_slave); rx-abstraction.md records it.
 * The per-instance data here only tracks which counter value this runtime has
 * already reported.
 */

#include "rx/rx.h"

#include "platform.h"
#include "protocol/ibus/ibus_slave.h"

#include <string.h>

typedef struct {
    uint8_t  uart;
    bool     haveSeen;
    uint32_t servoCount;
    uint32_t lastFrameMs;
} rx_ibus_data_t;

static rx_ibus_data_t s_data[RX_INSTANCE_MAX];

static rx_ibus_data_t *dataFor(const rxRuntimeConfig_t *runtime)
{
    uint8_t instance = runtime->instanceIndex;

    if (instance >= RX_INSTANCE_MAX) {
        instance = 0u;
    }
    return &s_data[instance];
}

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

static bool ibusProcess(const rxRuntimeConfig_t *runtime)
{
    (void)runtime;

    ibusSlaveProcess();
    return true;
}

static uint16_t ibusReadRawRC(const rxRuntimeConfig_t *runtime, uint8_t chan)
{
    const ibusSlaveChannels_t *slave = ibusSlaveGetChannels();

    (void)runtime;
    if (slave == NULL || chan >= IBUS_SLAVE_CHANNEL_COUNT) {
        return RC_CHANNEL_MIN_US;
    }
    return clampToUs(slave->raw[chan]);
}

static uint8_t ibusFrameStatus(rxRuntimeConfig_t *runtime)
{
    rx_ibus_data_t *data = (rx_ibus_data_t *)runtime->frameData;
    const ibusSlaveChannels_t *slave = ibusSlaveGetChannels();
    uint32_t nowMs;

    if (data == NULL || slave == NULL || !slave->valid) {
        return RX_FRAME_PENDING;
    }

    if (!data->haveSeen || data->servoCount != ibusSlaveServoCount) {
        data->haveSeen = true;
        data->servoCount = ibusSlaveServoCount;
        data->lastFrameMs = slave->lastUpdateMs;
        return RX_FRAME_COMPLETE;
    }

    nowMs = platformMillis();
    if ((uint32_t)(nowMs - data->lastFrameMs) > runtime->rxSignalTimeoutMs) {
        return RX_FRAME_FAILSAFE;
    }
    return RX_FRAME_PENDING;
}

static uint8_t ibusGetLinkQuality(const rxRuntimeConfig_t *runtime)
{
    (void)runtime;
    return 0u;
}

bool ibusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime)
{
    rx_ibus_data_t *data;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }
    data = dataFor(runtime);
    memset(data, 0, sizeof(*data));
    data->uart = cfg->uartPort;
    data->lastFrameMs = platformMillis();

    runtime->frameData = data;
    runtime->channelCount = IBUS_SLAVE_CHANNEL_COUNT;
    runtime->rcReadRawFn = ibusReadRawRC;
    runtime->rcFrameStatusFn = ibusFrameStatus;
    runtime->rcProcessFrameFn = ibusProcess;
    runtime->rcGetLinkQualityFn = ibusGetLinkQuality;
    return ibusSlaveInit();
}
