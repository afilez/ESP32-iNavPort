/*
 * Control-limit seam for host targets that link the servo mixer (and therefore
 * input_table.c) but not the control service.
 */
#include "control/control.h"

#include "math/fixed.h"

void controlGetLimits(q16_t *rollDeg, q16_t *pitchDeg, q16_t *yawRateDps)
{
    *rollDeg = 45 * Q16_ONE;
    *pitchDeg = 30 * Q16_ONE;
    *yawRateDps = 200 * Q16_ONE;
}
