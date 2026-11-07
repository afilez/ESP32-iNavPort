/*
 * FlySky iBUS receiver instance.
 *
 * Follows iNav 6.0 src/main/rx/ibus.c:205-240 and the local fork
 * feature/rx-runtime-data-unified src/main/rx/ibus.c:60-68,205: ibusInit()
 * installs the runtime callbacks and every instance owns its parser state.
 * The project keeps one ibusSlaveState_t inside rx_ibus_data_t, so two iBUS
 * receivers decode and answer on their own UART without cross-talk.  The RX
 * path reads and writes through the WS1 serial_port usage table.
 */

#include "rx/rx.h"

#include "platform.h"
#include "protocol/ibus/ibus_slave.h"

#include <string.h>

typedef struct {
    ibusSlaveState_t slave;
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
    rx_ibus_data_t *data = (rx_ibus_data_t *)runtime->frameData;

    if (data == NULL) {
        return false;
    }
    ibusSlaveProcessState(&data->slave);
    return true;
}

static uint16_t ibusReadRawRC(const rxRuntimeConfig_t *runtime, uint8_t chan)
{
    const rx_ibus_data_t *data =
        (const rx_ibus_data_t *)runtime->frameData;
    const ibusSlaveChannels_t *slave;

    if (data == NULL) {
        return RC_CHANNEL_MIN_US;
    }
    slave = ibusSlaveGetChannelsState(&data->slave);
    if (slave == NULL || chan >= IBUS_SLAVE_CHANNEL_COUNT) {
        return RC_CHANNEL_MIN_US;
    }
    return clampToUs(slave->raw[chan]);
}

static uint8_t ibusFrameStatus(rxRuntimeConfig_t *runtime)
{
    rx_ibus_data_t *data = (rx_ibus_data_t *)runtime->frameData;
    const ibusSlaveChannels_t *slave;
    uint32_t nowMs;

    if (data == NULL) {
        return RX_FRAME_PENDING;
    }
    slave = ibusSlaveGetChannelsState(&data->slave);
    if (slave == NULL || !slave->valid) {
        return RX_FRAME_PENDING;
    }

    if (!data->haveSeen || data->servoCount != data->slave.servoCount) {
        data->haveSeen = true;
        data->servoCount = data->slave.servoCount;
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
    uint8_t instance;

    if (cfg == NULL || runtime == NULL) {
        return false;
    }
    instance = runtime->instanceIndex;
    data = dataFor(runtime);
    memset(data, 0, sizeof(*data));
    if (!ibusSlaveInitState(&data->slave, cfg->uartPort)) {
        return false;
    }
    data->lastFrameMs = platformMillis();

    if (instance == 0u) {
        /* WS5 bridge compatibility: the contextless bridge parser is the
         * first RX instance, so both paths feed one state machine. */
        ibusSlaveBindDefault(&data->slave);
    }

    runtime->frameData = data;
    runtime->channelCount = IBUS_SLAVE_CHANNEL_COUNT;
    runtime->rcReadRawFn = ibusReadRawRC;
    runtime->rcFrameStatusFn = ibusFrameStatus;
    runtime->rcProcessFrameFn = ibusProcess;
    runtime->rcGetLinkQualityFn = ibusGetLinkQuality;
    return true;
}
