/*
 * IBUS ESC-side master API.
 *
 * The bridge owns the ESC/sensor chain link: it sends 32-byte servo frames,
 * discovers chain addresses, and polls the EXTV (type 0x03) sensor for pack
 * voltage.  See ibus_esc.c for scheduling details.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rc/rc_channels.h"

typedef struct {
    uint16_t voltage01V;
    bool valid;
    uint32_t lastUpdateMs;
} ibusEscVoltage_t;

bool ibusEscInit(void);
void ibusEscProcess(const rcChannels_t *channels, bool armed);
bool ibusEscGetVoltage(ibusEscVoltage_t *out);
