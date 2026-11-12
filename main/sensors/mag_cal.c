/*
 * C4 - magnetometer calibration implementation.
 *
 * The run state machine and the hard-iron solve live in C3
 * (main/sensors/calibration.c), which uses the same Gauss LR offset solver as
 * the accelerometer (iNav common/maths.c:392-535).  This file owns the raw
 * zero/gain parameter helpers.
 *
 * iNav applies (raw - magZero) * 1024 / magGain (compass.c:460-462); both
 * arrays here are raw chip counts.
 */
#include "mag_cal.h"

#include <limits.h>
#include <stddef.h>

#include "config/param.h"

#define MAG_CAL_AXES 3

static const char *const k_zeroNames[MAG_CAL_AXES] = {
    "magzero_x", "magzero_y", "magzero_z",
};

static const char *const k_gainNames[MAG_CAL_AXES] = {
    "maggain_x", "maggain_y", "maggain_z",
};

static int16_t clampI16(int64_t v)
{
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    if (v < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)v;
}

static int32_t clampGain(int32_t v)
{
    if (v < 1) {
        return MAG_CAL_GAIN_UNITY;
    }
    if (v > INT16_MAX) {
        return INT16_MAX;
    }
    return v;
}

bool magCalibIsNeutral(const magCalib_t *c)
{
    if (c == NULL) {
        return true;
    }
    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (c->zero[axis] != 0 || c->gain[axis] != MAG_CAL_GAIN_UNITY) {
            return false;
        }
    }
    return true;
}

bool magCalibInit(void)
{
    return true;
}

bool magCalibLoadParams(magCalib_t *c)
{
    magCalib_t tmp = { { 0 }, { 0 }, false };
    int32_t v = 0;

    if (c == NULL) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (!paramGet(k_zeroNames[axis], &v)) {
            return false;
        }
        tmp.zero[axis] = clampI16(v);
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        if (!paramGet(k_gainNames[axis], &v)) {
            return false;
        }
        /* The parameter table enforces 1..32767, so a persisted zero cannot
         * occur; this guard keeps a corrupt table from dividing by zero. */
        tmp.gain[axis] = (int16_t)clampGain(v);
    }

    /* iNav derives COMPASS_CALIBRATED from the stored values: the neutral
     * default (zero 0, gain 1024) means not calibrated (compass.c:373-381). */
    tmp.valid = !magCalibIsNeutral(&tmp);
    *c = tmp;
    return true;
}

bool magCalibStoreParams(const magCalib_t *c)
{
    bool ok = true;

    if (c == NULL) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        ok = paramSet(k_zeroNames[axis], clampI16(c->zero[axis]), NULL) && ok;
        ok = paramSet(k_gainNames[axis], clampGain(c->gain[axis]), NULL) && ok;
    }

    return ok;
}
