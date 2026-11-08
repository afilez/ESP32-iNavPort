/*
 * N6 - altitude hold.
 *
 * Contract: docs/fc/components/n6-altitude-hold.md sections 3, 4 and 5.
 * Altitude is centimetres above home, climb is Q16.16 cm/s, throttle is
 * Q16.16 in 0..1.  The loop is a PI controller on altitude with a
 * low-pass-filtered vertical-speed damping term.  All arithmetic is integer.
 */
#include "nav/alt_hold.h"

#include <limits.h>
#include <stddef.h>

#include "fixed.h"
#include "platform.h"

#define ALT_HOLD_STD_PRESSURE_PA  101325L
#define ALT_HOLD_CM_PER_PA_NUM    8324L
#define ALT_HOLD_CM_PER_PA_DEN    1000L
#define ALT_HOLD_ALT_LPF_DIV      4
#define ALT_HOLD_VS_LPF_DIV       4

#define ALT_HOLD_KP_Q16            ((q16_t)6554)   /* 0.1 (cm/s) per cm */
#define ALT_HOLD_KI_Q16            ((q16_t)6554)   /* 0.1 per second */
#define ALT_HOLD_KD_Q16            ((q16_t)32768)  /* 0.5 */
#define ALT_HOLD_THROTTLE_GAIN_Q16 ((q16_t)66)     /* 0.001 per cm/s */

#define ALT_HOLD_CLIMB_LIMIT_Q16   ((int32_t)ALT_HOLD_MAX_CLIMB_CMS * Q16_ONE)
#define ALT_HOLD_INTEGRAL_LIMIT    ((int64_t)3000 * 1000)

static int32_t altSaturateI32(int64_t value)
{
    if (value > INT32_MAX) {
        return INT32_MAX;
    }
    if (value < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)value;
}

static int32_t altAbsI32(int32_t value)
{
    int64_t wide = value;

    return (int32_t)(wide < 0 ? -wide : wide);
}

static int32_t altPressureToAltCm(int32_t pressurePa)
{
    int64_t delta = (int64_t)ALT_HOLD_STD_PRESSURE_PA - (int64_t)pressurePa;

    return altSaturateI32((delta * ALT_HOLD_CM_PER_PA_NUM) /
                          ALT_HOLD_CM_PER_PA_DEN);
}

static q16_t altThrottleFromClimb(const altitudeHold_t *a)
{
    int64_t throttle = (int64_t)a->baseThrottle +
                       ((int64_t)a->climbCmd * ALT_HOLD_THROTTLE_GAIN_Q16) /
                           Q16_ONE;

    if (throttle < 0) {
        return 0;
    }
    if (throttle > Q16_ONE) {
        return (q16_t)Q16_ONE;
    }
    return (q16_t)throttle;
}

static void altDisable(altitudeHold_t *a, q16_t *throttleOut)
{
    a->climbCmd = 0;
    a->integralCmMs = 0;
    a->verticalSpeed = 0;
    a->haveAltitude = false;
    a->haveTimestamp = false;
    if (throttleOut != NULL) {
        *throttleOut = a->baseThrottle;
    }
}

void altitudeInit(altitudeHold_t *a, int32_t targetAltCm)
{
    if (a == NULL) {
        return;
    }

    a->targetAltCm = targetAltCm;
    a->climbCmd = 0;
    a->homeAltCm = 0;
    a->baseThrottle = ALT_HOLD_BASE_THROTTLE_Q16;
    a->filteredAltCm = 0;
    a->verticalSpeed = 0;
    a->integralCmMs = 0;
    a->lastSampleMs = 0U;
    a->haveAltitude = false;
    a->haveTimestamp = false;
    a->homeSet = false;
    a->targetSet = targetAltCm != ALT_HOLD_TARGET_UNSET;
    a->lastTargetCm = targetAltCm;
}

void altitudeSetHome(altitudeHold_t *a, int32_t homeAltCm)
{
    if (a == NULL) {
        return;
    }

    a->homeAltCm = homeAltCm;
    a->homeSet = true;
    a->filteredAltCm = 0;
    a->verticalSpeed = 0;
    a->integralCmMs = 0;
    a->haveAltitude = false;
    a->haveTimestamp = false;
}

void altitudeSetTarget(altitudeHold_t *a, int32_t targetAltCm)
{
    if (a == NULL) {
        return;
    }

    a->targetAltCm = targetAltCm;
    a->targetSet = targetAltCm != ALT_HOLD_TARGET_UNSET;
}

void altitudeUpdate(altitudeHold_t *a, const baroSample_t *baro,
                    q16_t *throttleOut)
{
    int32_t absAltCm;
    int32_t rawAltCm;
    int32_t errorCm;
    uint32_t nowMs;
    uint32_t ageMs;
    uint32_t dtMs = 0U;
    int64_t climbQ16;
    bool targetChanged = false;
    bool integrate = true;

    if (a == NULL) {
        if (throttleOut != NULL) {
            *throttleOut = 0;
        }
        return;
    }

    if (throttleOut != NULL) {
        *throttleOut = a->baseThrottle;
    }

    if (baro == NULL || baro->pressurePa <= 0) {
        altDisable(a, throttleOut);
        return;
    }

    nowMs = platformMillis();
    ageMs = nowMs - baro->timestampMs;
    if (ageMs > ALT_HOLD_TIMEOUT_MS) {
        altDisable(a, throttleOut);
        return;
    }

    if (a->targetAltCm == ALT_HOLD_TARGET_UNSET) {
        if (a->targetSet) {
            a->targetSet = false;
            a->integralCmMs = 0;
        }
    } else if (!a->targetSet) {
        a->targetSet = true;
        a->lastTargetCm = a->targetAltCm;
        a->integralCmMs = 0;
        targetChanged = true;
    } else if (a->targetAltCm != a->lastTargetCm) {
        a->lastTargetCm = a->targetAltCm;
        a->integralCmMs = 0;
        targetChanged = true;
    }

    absAltCm = altPressureToAltCm(baro->pressurePa);
    if (!a->homeSet) {
        a->homeAltCm = absAltCm;
        a->homeSet = true;
    }
    rawAltCm = altSaturateI32((int64_t)absAltCm - (int64_t)a->homeAltCm);

    if (!a->haveAltitude) {
        a->filteredAltCm = rawAltCm;
        a->verticalSpeed = 0;
        a->lastSampleMs = baro->timestampMs;
        a->haveTimestamp = true;
        a->haveAltitude = true;
        a->integralCmMs = 0;
        integrate = false;
    } else if (a->haveTimestamp &&
               baro->timestampMs == a->lastSampleMs) {
        if (throttleOut != NULL) {
            *throttleOut = altThrottleFromClimb(a);
        }
        return;
    } else {
        uint32_t candidateDt = baro->timestampMs - a->lastSampleMs;

        if (candidateDt == 0U || candidateDt > ALT_HOLD_TIMEOUT_MS) {
            a->filteredAltCm = rawAltCm;
            a->verticalSpeed = 0;
            a->integralCmMs = 0;
            integrate = false;
        } else {
            int32_t oldFiltered = a->filteredAltCm;
            int32_t deltaFiltered;
            int64_t rawSpeed;

            a->filteredAltCm = altSaturateI32(
                (int64_t)oldFiltered +
                ((int64_t)rawAltCm - (int64_t)oldFiltered) /
                    ALT_HOLD_ALT_LPF_DIV);
            deltaFiltered = altSaturateI32((int64_t)a->filteredAltCm -
                                           (int64_t)oldFiltered);
            rawSpeed = ((int64_t)deltaFiltered * 1000 * Q16_ONE) /
                       (int64_t)candidateDt;
            if (rawSpeed > ALT_HOLD_CLIMB_LIMIT_Q16) {
                rawSpeed = ALT_HOLD_CLIMB_LIMIT_Q16;
            } else if (rawSpeed < -ALT_HOLD_CLIMB_LIMIT_Q16) {
                rawSpeed = -ALT_HOLD_CLIMB_LIMIT_Q16;
            }
            a->verticalSpeed =
                (q16_t)((int64_t)a->verticalSpeed +
                        (rawSpeed - (int64_t)a->verticalSpeed) /
                            ALT_HOLD_VS_LPF_DIV);
            dtMs = candidateDt;
        }
        a->lastSampleMs = baro->timestampMs;
        a->haveTimestamp = true;
    }

    if (!a->targetSet) {
        a->targetAltCm = a->filteredAltCm;
        a->lastTargetCm = a->filteredAltCm;
        a->targetSet = true;
        targetChanged = true;
    }

    {
        int64_t errorWide = (int64_t)a->targetAltCm -
                            (int64_t)a->filteredAltCm;

        if (errorWide > ALT_HOLD_MAX_ERROR_CM) {
            errorCm = ALT_HOLD_MAX_ERROR_CM;
        } else if (errorWide < -ALT_HOLD_MAX_ERROR_CM) {
            errorCm = -ALT_HOLD_MAX_ERROR_CM;
        } else {
            errorCm = (int32_t)errorWide;
        }
    }

    if (altAbsI32(errorCm) <= ALT_HOLD_DEADBAND_CM) {
        errorCm = 0;
        a->integralCmMs -= a->integralCmMs / 16;
        integrate = false;
    }

    if (integrate && !targetChanged && dtMs > 0U) {
        a->integralCmMs += (int64_t)errorCm * (int64_t)dtMs;
        if (a->integralCmMs > ALT_HOLD_INTEGRAL_LIMIT) {
            a->integralCmMs = ALT_HOLD_INTEGRAL_LIMIT;
        } else if (a->integralCmMs < -ALT_HOLD_INTEGRAL_LIMIT) {
            a->integralCmMs = -ALT_HOLD_INTEGRAL_LIMIT;
        }
    }

    climbQ16 = (int64_t)errorCm * ALT_HOLD_KP_Q16 +
               (a->integralCmMs * ALT_HOLD_KI_Q16) / 1000 -
               ((int64_t)a->verticalSpeed * ALT_HOLD_KD_Q16) / Q16_ONE;
    if (climbQ16 > ALT_HOLD_CLIMB_LIMIT_Q16) {
        climbQ16 = ALT_HOLD_CLIMB_LIMIT_Q16;
    } else if (climbQ16 < -ALT_HOLD_CLIMB_LIMIT_Q16) {
        climbQ16 = -ALT_HOLD_CLIMB_LIMIT_Q16;
    }
    a->climbCmd = (q16_t)climbQ16;

    if (throttleOut != NULL) {
        *throttleOut = altThrottleFromClimb(a);
    }
}

/*
 * Baro-derived vertical velocity, the project's stand-in for iNav's
 * getEstimatedActualVelocity(Z) (navigation/navigation.c:4808).  It runs the
 * same altitude and vertical-speed filters as the hold loop but keeps its own
 * state, so it is a measurement independent of the altitude target and home.
 */
typedef struct {
    int32_t  filteredAltCm;
    q16_t    verticalSpeed;
    uint32_t lastSampleMs;
    bool     haveAltitude;
    bool     haveTimestamp;
} altBaroClimb_t;

static altBaroClimb_t s_baroClimb;

void altBaroClimbReset(void)
{
    s_baroClimb.filteredAltCm = 0;
    s_baroClimb.verticalSpeed = 0;
    s_baroClimb.lastSampleMs = 0U;
    s_baroClimb.haveAltitude = false;
    s_baroClimb.haveTimestamp = false;
}

void altBaroClimbUpdate(const baroSample_t *baro)
{
    int32_t rawAltCm;
    uint32_t candidateDt;

    if (baro == NULL || baro->pressurePa <= 0) {
        return;
    }

    rawAltCm = altPressureToAltCm(baro->pressurePa);

    if (!s_baroClimb.haveAltitude) {
        s_baroClimb.filteredAltCm = rawAltCm;
        s_baroClimb.verticalSpeed = 0;
        s_baroClimb.lastSampleMs = baro->timestampMs;
        s_baroClimb.haveTimestamp = true;
        s_baroClimb.haveAltitude = true;
        return;
    }

    if (s_baroClimb.haveTimestamp &&
        baro->timestampMs == s_baroClimb.lastSampleMs) {
        return;
    }

    candidateDt = baro->timestampMs - s_baroClimb.lastSampleMs;
    if (candidateDt == 0U || candidateDt > ALT_HOLD_TIMEOUT_MS) {
        s_baroClimb.filteredAltCm = rawAltCm;
        s_baroClimb.verticalSpeed = 0;
    } else {
        int32_t oldFiltered = s_baroClimb.filteredAltCm;
        int32_t deltaFiltered;
        int64_t rawSpeed;

        s_baroClimb.filteredAltCm = altSaturateI32(
            (int64_t)oldFiltered +
            ((int64_t)rawAltCm - (int64_t)oldFiltered) / ALT_HOLD_ALT_LPF_DIV);
        deltaFiltered = altSaturateI32((int64_t)s_baroClimb.filteredAltCm -
                                       (int64_t)oldFiltered);
        rawSpeed = ((int64_t)deltaFiltered * 1000 * Q16_ONE) /
                   (int64_t)candidateDt;
        if (rawSpeed > ALT_HOLD_CLIMB_LIMIT_Q16) {
            rawSpeed = ALT_HOLD_CLIMB_LIMIT_Q16;
        } else if (rawSpeed < -ALT_HOLD_CLIMB_LIMIT_Q16) {
            rawSpeed = -ALT_HOLD_CLIMB_LIMIT_Q16;
        }
        s_baroClimb.verticalSpeed =
            (q16_t)((int64_t)s_baroClimb.verticalSpeed +
                    (rawSpeed - (int64_t)s_baroClimb.verticalSpeed) /
                        ALT_HOLD_VS_LPF_DIV);
    }

    s_baroClimb.lastSampleMs = baro->timestampMs;
    s_baroClimb.haveTimestamp = true;
}

q16_t altBaroClimbCms(void)
{
    return s_baroClimb.verticalSpeed;
}

bool altBaroClimbValid(void)
{
    if (!s_baroClimb.haveTimestamp) {
        return false;
    }
    return (uint32_t)(platformMillis() - s_baroClimb.lastSampleMs) <=
           ALT_HOLD_TIMEOUT_MS;
}
