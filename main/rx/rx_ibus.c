/*
 * FlySky iBUS receiver provider.
 *
 * Reuses the receiver-side slave in main/protocol/ibus: frame sync, the
 * 16-bit checksum and the 14 + nibble channel unpack stay there.  This file
 * only polls the slave and clamps its raw servo values to the canonical
 * 1000..2000 us band.
 */

#include "rx/rx.h"

#include "protocol/ibus/ibus_slave.h"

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

static bool ibusInit(const rxConfig_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    return ibusSlaveInit();
}

static void ibusProcess(void)
{
    ibusSlaveProcess();
}

static void ibusRead(rcChannels_t *out)
{
    const ibusSlaveChannels_t *slave = ibusSlaveGetChannels();
    uint8_t count;

    if (slave == NULL) {
        out->count = 0;
        out->valid = false;
        return;
    }

    count = slave->count;
    if (count == 0u) {
        count = IBUS_SLAVE_CHANNEL_COUNT;
    }
    if (count > RC_CHANNEL_COUNT) {
        count = RC_CHANNEL_COUNT;
    }
    for (uint8_t ch = 0; ch < count; ch++) {
        out->us[ch] = clampToUs(slave->raw[ch]);
    }
    for (uint8_t ch = count; ch < RC_CHANNEL_COUNT; ch++) {
        out->us[ch] = RC_CHANNEL_MIN_US;
    }
    out->count = count;
    out->valid = slave->valid;
    out->lastUpdateMs = slave->lastUpdateMs;
    out->linkQuality = 0;
}

const rxDriver_t rxIbusDriver = {
    .name = "IBUS",
    .init = ibusInit,
    .process = ibusProcess,
    .read = ibusRead,
};
