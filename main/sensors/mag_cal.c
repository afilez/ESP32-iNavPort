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

/*
 * Live parameter fields bound by magCalibInit().  The runtime slots for
 * PARAM_I16 are 32-bit, so the bound fields stay int32_t and the conversion
 * to magCalib_t applies the existing clampI16()/clampGain() guards.
 */
typedef struct {
    int32_t zero[MAG_CAL_AXES];
    int32_t gain[MAG_CAL_AXES];
} magCalibParams_t;

static magCalibParams_t s_params = {
    { 0, 0, 0 },
    { MAG_CAL_GAIN_UNITY, MAG_CAL_GAIN_UNITY, MAG_CAL_GAIN_UNITY },
};
static bool s_paramsBound;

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
    bool ok = true;

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        ok = paramBind(k_zeroNames[axis], &s_params.zero[axis]) && ok;
        ok = paramBind(k_gainNames[axis], &s_params.gain[axis]) && ok;
    }
    s_paramsBound = ok;
    return ok;
}

static void calibFromParams(magCalib_t *out)
{
    magCalib_t tmp = { { 0 }, { 0 }, false };

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        tmp.zero[axis] = clampI16(s_params.zero[axis]);
        /* The parameter table enforces 1..32767, so a persisted zero cannot
         * occur; this guard keeps a corrupt table from dividing by zero. */
        tmp.gain[axis] = (int16_t)clampGain(s_params.gain[axis]);
    }

    /* iNav derives COMPASS_CALIBRATED from the stored values: the neutral
     * default (zero 0, gain 1024) means not calibrated (compass.c:373-381). */
    tmp.valid = !magCalibIsNeutral(&tmp);
    *out = tmp;
}

bool magCalibLoadParams(magCalib_t *c)
{
    if (c == NULL || !s_paramsBound) {
        return false;
    }

    calibFromParams(c);
    return true;
}

bool magCalibValid(void)
{
    magCalib_t calib;

    if (!s_paramsBound) {
        return false;
    }
    calibFromParams(&calib);
    return calib.valid;
}

bool magCalibStoreParams(const magCalib_t *c)
{
    bool ok = true;

    if (c == NULL) {
        return false;
    }

    for (int axis = 0; axis < MAG_CAL_AXES; ++axis) {
        int32_t zero = clampI16(c->zero[axis]);
        int32_t gain = clampGain(c->gain[axis]);
        bool zeroOk = paramSet(k_zeroNames[axis], zero, NULL);
        bool gainOk = paramSet(k_gainNames[axis], gain, NULL);

        if (zeroOk) {
            s_params.zero[axis] = zero;
        }
        if (gainOk) {
            s_params.gain[axis] = gain;
        }
        ok = zeroOk && gainOk && ok;
    }

    return ok;
}
