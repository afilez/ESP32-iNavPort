/* SPDX-License-Identifier: GPL-3.0 */

/*
 * Safehome store, nearest-home search and usage-mode application.
 *
 * Ported from iNav 8.0.0 navigation/navigation.c:3261-3325 and the
 * navigation_private.h:434-439 state.  Everything is integer arithmetic in
 * centimetres; E7 coordinates only enter through positionProjectE7().
 */
#include "nav/safehome.h"

#include <string.h>

#include "config/param.h"
#include "math/fixed.h"
#include "nav/position.h"

#define SAFEHOME_MAX_DISTANCE_DEFAULT   20000
#define SAFEHOME_MIN_RTH_DISTANCE_DEFAULT 500

navSafeHome_t safeHomeConfig[MAX_SAFE_HOMES];

static safehomeState_t s_safehomeState;

const navSafeHome_t *safeHomeConfigAt(uint8_t index)
{
    return index < MAX_SAFE_HOMES ? &safeHomeConfig[index] : NULL;
}

navSafeHome_t *safeHomeConfigMutable(uint8_t index)
{
    return index < MAX_SAFE_HOMES ? &safeHomeConfig[index] : NULL;
}


typedef struct {
    uint8_t usageMode;
    uint16_t minRthDistanceCm;
    uint16_t maxDistanceCm;
} safehomeCfg_t;

static safehomeCfg_t s_safehomeCfg = {
    SAFEHOME_USAGE_RTH,
    SAFEHOME_MIN_RTH_DISTANCE_DEFAULT,
    SAFEHOME_MAX_DISTANCE_DEFAULT,
};

void safehomeBindParams(void)
{
    (void)paramBind("safehome_usage_mode", &s_safehomeCfg.usageMode);
    (void)paramBind("nav_min_rth_distance", &s_safehomeCfg.minRthDistanceCm);
    (void)paramBind("safehome_max_distance", &s_safehomeCfg.maxDistanceCm);
}

uint16_t safehomeMinRthDistanceCm(void)
{
    return s_safehomeCfg.minRthDistanceCm;
}

void safehomeReset(void)
{
    safehomeBindParams();
    memset(safeHomeConfig, 0, sizeof(safeHomeConfig));
    memset(&s_safehomeState, 0, sizeof(s_safehomeState));
    s_safehomeState.index = -1;
}

size_t safehomeStorageBlob(uint8_t *out, size_t capacity)
{
    size_t offset = 0;

    if (out == NULL || capacity < SAFEHOME_BLOB_SIZE) {
        return 0;
    }
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; ++i) {
        const navSafeHome_t *home = &safeHomeConfig[i];

        out[offset++] = home->enabled;
        out[offset++] = 0;
        out[offset++] = 0;
        out[offset++] = 0;
        memcpy(&out[offset], &home->lat, sizeof(home->lat));
        offset += sizeof(home->lat);
        memcpy(&out[offset], &home->lon, sizeof(home->lon));
        offset += sizeof(home->lon);
    }
    return offset;
}

bool safehomeStorageLoad(const uint8_t *in, size_t length)
{
    if (in == NULL || length != SAFEHOME_BLOB_SIZE) {
        safehomeReset();
        return false;
    }
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; ++i) {
        size_t offset = (size_t)i * 12U;
        navSafeHome_t *home = &safeHomeConfig[i];

        home->enabled = in[offset];
        memcpy(&home->lat, &in[offset + 4U], sizeof(home->lat));
        memcpy(&home->lon, &in[offset + 8U], sizeof(home->lon));
    }
    return true;
}

static uint32_t safehomeDistanceCm(int32_t northCm, int32_t eastCm)
{
    int64_t north = northCm;
    int64_t east = eastCm;

    return (uint32_t)sqrtI64(north * north + east * east);
}

bool safehomeFindNearest(void)
{
    const position_t *pos = positionGet();
    uint32_t nearest;

    nearest = (uint32_t)s_safehomeCfg.maxDistanceCm + 1U;

    s_safehomeState.index = -1;
    s_safehomeState.northCm = 0;
    s_safehomeState.eastCm = 0;
    s_safehomeState.distance = 0;

    if (pos == NULL) {
        return false;
    }

    for (uint8_t i = 0; i < MAX_SAFE_HOMES; ++i) {
        int32_t northCm;
        int32_t eastCm;
        uint32_t distance;

        if (!safeHomeConfig[i].enabled) {
            continue;
        }
        if (!positionProjectE7(safeHomeConfig[i].lat, safeHomeConfig[i].lon,
                               &northCm, &eastCm)) {
            continue;
        }
        distance = safehomeDistanceCm(northCm - pos->northCm,
                                      eastCm - pos->eastCm);
        if (distance < nearest) {
            nearest = distance;
            s_safehomeState.index = (int8_t)i;
            s_safehomeState.northCm = northCm;
            s_safehomeState.eastCm = eastCm;
        }
    }

    if (s_safehomeState.index >= 0) {
        s_safehomeState.distance = nearest;
    }
    return s_safehomeState.distance > 0;
}

static uint32_t safehomeHomeDistanceCm(void)
{
    const position_t *pos = positionGet();

    if (pos == NULL) {
        return 0;
    }
    if (s_safehomeState.isApplied) {
        return safehomeDistanceCm(pos->northCm - s_safehomeState.northCm,
                                  pos->eastCm - s_safehomeState.eastCm);
    }
    return safehomeDistanceCm(pos->northCm, pos->eastCm);
}

void safehomeCheckState(bool shouldBeEnabled, bool forcedRth)
{
    int32_t mode;
    bool notApplicable;

    mode = s_safehomeCfg.usageMode;
    notApplicable =
        mode == SAFEHOME_USAGE_OFF ||
        (!s_safehomeState.isApplied &&
         safehomeHomeDistanceCm() <
             (uint32_t)s_safehomeCfg.minRthDistanceCm);

    if (notApplicable) {
        shouldBeEnabled = false;
    } else if (mode == SAFEHOME_USAGE_RTH_FS && shouldBeEnabled) {
        shouldBeEnabled = forcedRth;
    }

    if (s_safehomeState.distance == 0 ||
        s_safehomeState.isApplied == shouldBeEnabled) {
        return;
    }
    s_safehomeState.isApplied = shouldBeEnabled;
}

const safehomeState_t *safehomeStateGet(void)
{
    return &s_safehomeState;
}

bool safehomeAppliedHomeE7(int32_t *latE7, int32_t *lonE7)
{
    if (!s_safehomeState.isApplied || s_safehomeState.index < 0 ||
        s_safehomeState.index >= MAX_SAFE_HOMES) {
        return false;
    }
    if (latE7 != NULL) {
        *latE7 = safeHomeConfig[(uint8_t)s_safehomeState.index].lat;
    }
    if (lonE7 != NULL) {
        *lonE7 = safeHomeConfig[(uint8_t)s_safehomeState.index].lon;
    }
    return true;
}
