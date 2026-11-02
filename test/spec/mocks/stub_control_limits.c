/*
 * Control-limit seam for host targets that link the servo mixer (and therefore
 * input_table.c) but not the control service.
 */
#include "control/control.h"

#include <stddef.h>

#include "config/pg.h"
#include "fc/controlrate_profile.h"
#include "math/fixed.h"

void controlGetLimits(q16_t *rollDeg, q16_t *pitchDeg, q16_t *yawRateDps)
{
    *rollDeg = 45 * Q16_ONE;
    *pitchDeg = 30 * Q16_ONE;
    *yawRateDps = 200 * Q16_ONE;
}

bool controlGetPidDebug(controlPidDebug_t *out)
{
    if (out == NULL) {
        return false;
    }
    out->valid = false;
    return false;
}

void setConfigProfile(uint8_t index)
{
    if (index >= MAX_PROFILE_COUNT) {
        return;
    }
    pgActivateProfile(index);
    setControlRateProfile(index);
}
