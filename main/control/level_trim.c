#include "control/level_trim.h"

#include <stddef.h>

#include "config/param.h"
#include "config/storage.h"
#include "control/control.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/div64.h"
#include "math/fixed.h"
#include "math/rc_curves.h"
#include "nav/alt_hold.h"
#include "rc/rc_output.h"
#include "rx/rx.h"

/* Reduced host targets link the control service without these services. */
extern q16_t altBaroClimbCms(void) __attribute__((weak));
extern bool storageSaveForce(void) __attribute__((weak));
extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));

#define LEVEL_TRIM_PARAM           "fw_level_pitch_trim"
#define LEVEL_TRIM_GAIN_PARAM      "fw_level_pitch_gain"
#define LEVEL_TRIM_GAIN_DIVISOR    200
#define LEVEL_TRIM_GAIN_MAX        20
/* iNav fc/rc_controls.h:22 CONTROL_DEADBAND, in the +-500 stick domain. */
#define LEVEL_TRIM_STICK_DEADBAND  10

/*
 * iNav runs updateFixedWingLevelTrim() from TASK_AUX_RATE_HZ and freezes the
 * integrator when the gap exceeds 5 task periods.  This tree calls it from the
 * 100 Hz control slot, so the same five-period guard is 50 ms.
 */
#define LEVEL_TRIM_NOMINAL_DT_US   10000U
#define LEVEL_TRIM_MAX_DT_US       (5U * LEVEL_TRIM_NOMINAL_DT_US)

#define LEVEL_TRIM_CONTROLLER_LIMIT_Q16 \
    ((q16_t)(LEVEL_TRIM_CONTROLLER_LIMIT * Q16_ONE))

static q16_t s_baseQ16;
static q16_t s_liveQ16;
static q16_t s_integQ16;
static uint8_t s_gain;
static int32_t s_trimParameter;
static uint8_t s_gainParameter;
static bool s_previousArmed;
static uint32_t s_lastParamChange;

static void levelTrimBindParams(void)
{
    (void)paramBind(LEVEL_TRIM_PARAM, &s_trimParameter);
    (void)paramBind(LEVEL_TRIM_GAIN_PARAM, &s_gainParameter);
}

static bool levelTrimSticksDeflected(void)
{
    const rcChannels_t *rc;
    const controlRateConfig_t *profile;
    int16_t roll;
    int16_t pitch;
    int16_t yaw;

    if (rxGetChannels == NULL) {
        return true;
    }
    rc = rxGetChannels();
    if (rc == NULL || rc->count < 4U) {
        return true;
    }
    profile = controlRateProfileActive();
    roll = getAxisRcCommand((int16_t)rc->channel[0].data, profile->stabilized.rcExpo8, 0);
    pitch = getAxisRcCommand((int16_t)rc->channel[1].data, profile->stabilized.rcExpo8, 0);
    yaw = getAxisRcCommand((int16_t)rc->channel[RC_CHANNEL_YAW].data,
                           profile->stabilized.rcYawExpo8, 0);
    return roll > LEVEL_TRIM_STICK_DEADBAND ||
           roll < -LEVEL_TRIM_STICK_DEADBAND ||
           pitch > LEVEL_TRIM_STICK_DEADBAND ||
           pitch < -LEVEL_TRIM_STICK_DEADBAND ||
           yaw > LEVEL_TRIM_STICK_DEADBAND ||
           yaw < -LEVEL_TRIM_STICK_DEADBAND;
}

static void levelTrimLoadBase(void)
{
    int32_t degrees = s_trimParameter;
    int32_t gain = (int32_t)s_gainParameter;

    if (degrees > LEVEL_TRIM_MAX_ANGLE) {
        degrees = LEVEL_TRIM_MAX_ANGLE;
    } else if (degrees < -LEVEL_TRIM_MAX_ANGLE) {
        degrees = -LEVEL_TRIM_MAX_ANGLE;
    }
    s_baseQ16 = (q16_t)(degrees * Q16_ONE);
    if (gain < 0) {
        gain = 0;
    } else if (gain > LEVEL_TRIM_GAIN_MAX) {
        gain = LEVEL_TRIM_GAIN_MAX;
    }
    s_gain = (uint8_t)gain;
    if (!rcOutputIsArmed()) {
        s_liveQ16 = s_baseQ16;
    }
    s_lastParamChange = paramChangeCount();
}

void levelTrimInit(void)
{
    levelTrimBindParams();
    s_baseQ16 = 0;
    s_liveQ16 = 0;
    s_integQ16 = 0;
    s_gain = 0;
    s_previousArmed = rcOutputIsArmed();
    levelTrimLoadBase();
    s_liveQ16 = s_baseQ16;
}

bool levelTrimIsActive(void)
{
    /*
     * iNav pid.c:1387-1394.  OUTPUT_MODE_STAB is this tree's ANGLE/HORIZON
     * flight mode and excludes MANUAL and NAV, so the manual and altitude
     * control terms are already false.  There is no SOARING mode and no ANGLE
     * HOLD box, so those terms take iNav's constant branches.
     */
    if (!isFwAutoModeActive(BOXAUTOLEVELTRIM)) {
        return false;
    }
    if (levelTrimSticksDeflected()) {
        return false;
    }
    return controlGetMode() == OUTPUT_MODE_STAB;
}

static void levelTrimPersist(void)
{
    int64_t degrees = s_liveQ16;
    int32_t stored;
    int32_t current = s_trimParameter;
    bool changed;

    if (degrees > (int64_t)LEVEL_TRIM_MAX_ANGLE * Q16_ONE) {
        degrees = (int64_t)LEVEL_TRIM_MAX_ANGLE * Q16_ONE;
    } else if (degrees < -(int64_t)LEVEL_TRIM_MAX_ANGLE * Q16_ONE) {
        degrees = -(int64_t)LEVEL_TRIM_MAX_ANGLE * Q16_ONE;
    }
    if (degrees >= 0) {
        degrees += Q16_ONE / 2;
    } else {
        degrees -= Q16_ONE / 2;
    }
    stored = (int32_t)fcDivS64U32(degrees, Q16_ONE);
    if (stored > LEVEL_TRIM_MAX_ANGLE) {
        stored = LEVEL_TRIM_MAX_ANGLE;
    } else if (stored < -LEVEL_TRIM_MAX_ANGLE) {
        stored = -LEVEL_TRIM_MAX_ANGLE;
    }

    /* Only touch flash when the rounded value actually moved. */
    changed = current != stored;
    if (changed) {
        if (paramSet(LEVEL_TRIM_PARAM, stored, NULL)) {
            s_trimParameter = stored;
        }
        if (storageSaveForce != NULL) {
            (void)storageSaveForce();
        }
    }
    levelTrimLoadBase();
    s_liveQ16 = s_baseQ16;
}

static void levelTrimApply(uint32_t dtUs, bool freeze)
{
    q16_t output = s_integQ16;
    q16_t measurement = 0;

    if (altBaroClimbCms != NULL) {
        measurement = altBaroClimbCms();
    }

    /*
     * fp_pid.c navPidApply3() with kP = kD = kFF = 0: the output is the
     * integrator, the returned value uses the pre-update integrator, and
     * PID_LIMIT_INTEGRATOR clamps the state afterwards.  The D-term LPF is
     * irrelevant while kD is zero.
     */
    if (!freeze && dtUs > 0U) {
        int64_t kI = ((int32_t)s_gain * Q16_ONE) / LEVEL_TRIM_GAIN_DIVISOR;
        int64_t delta = -fcDivS64U32(
            fcDivS64U32((int64_t)measurement * kI * (int64_t)dtUs,
                        Q16_ONE),
            1000000);

        s_integQ16 = (q16_t)((int64_t)s_integQ16 + delta);
        if (s_integQ16 > LEVEL_TRIM_CONTROLLER_LIMIT_Q16) {
            s_integQ16 = LEVEL_TRIM_CONTROLLER_LIMIT_Q16;
        } else if (s_integQ16 < -LEVEL_TRIM_CONTROLLER_LIMIT_Q16) {
            s_integQ16 = -LEVEL_TRIM_CONTROLLER_LIMIT_Q16;
        }
    }

    s_liveQ16 = (q16_t)((int64_t)s_baseQ16 +
                        fcDivS64U32(output, LEVEL_TRIM_DIVIDER));
}

void levelTrimUpdate(uint32_t dtUs)
{
    bool armed;

    if (!STATE(AIRPLANE)) {
        return;
    }
    if (paramChangeCount() != s_lastParamChange) {
        levelTrimLoadBase();
    }

    armed = rcOutputIsArmed();
    if (armed && !s_previousArmed) {
        s_integQ16 = 0;
    } else if (!armed && s_previousArmed) {
        levelTrimPersist();
    }
    s_previousArmed = armed;

    if (!isFwAutoModeActive(BOXAUTOLEVELTRIM) || !armed) {
        return;
    }

    levelTrimApply(dtUs, !levelTrimIsActive() || dtUs > LEVEL_TRIM_MAX_DT_US);
}

int32_t levelTrimGetDecidegrees(void)
{
    int64_t scaled;

    if (!STATE(AIRPLANE)) {
        return 0;
    }
    scaled = (int64_t)s_liveQ16 * 10;
    if (scaled >= 0) {
        scaled += Q16_ONE / 2;
    } else {
        scaled -= Q16_ONE / 2;
    }
    return (int32_t)fcDivS64U32(scaled, Q16_ONE);
}
