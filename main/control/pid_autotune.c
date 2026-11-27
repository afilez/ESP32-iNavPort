#include "control/pid_autotune.h"

#include <stddef.h>

#include "config/param.h"
#include "config/pg.h"
#include "control/control.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "platform.h"
#include "rc/rc_output.h"

/* Reduced host targets link this module without the control service. */
extern pidControllerType_e controlPidControllerType(void) __attribute__((weak));
extern void controlLoadPidProfile(void) __attribute__((weak));
extern void controlReloadPidGains(void) __attribute__((weak));
extern outputMode_t controlGetMode(void) __attribute__((weak));
/* The parameter table is the surface the CLI and Configurator read, and a
 * later pid/rate write syncs it back into the PG arrays.  Mirror the live
 * gains so Auto Tune is visible and is not undone by the next write. */
extern void pidProfilesGainsStoreToParam(void) __attribute__((weak));
extern void controlRateProfileParamsLoad(uint8_t index) __attribute__((weak));

#ifdef USE_AUTOTUNE_FIXED_WING

#define AUTOTUNE_MIN_FF               10
#define AUTOTUNE_MAX_FF               255
#define AUTOTUNE_MIN_ROLL_PITCH_RATE  40  /* deg/s */
#define AUTOTUNE_MIN_YAW_RATE         10  /* deg/s */
#define AUTOTUNE_MAX_RATE             720 /* deg/s */
#define AUTOTUNE_CONVERGENCE_RATE     10  /* percent */
#define AUTOTUNE_SAMPLE_INTERVAL_MS   20U
#define AUTOTUNE_SAMPLES              1000U
#define AUTOTUNE_MIN_SAMPLES          250U
#define AUTOTUNE_SAVE_PERIOD_MS       5000U

#define AUTOTUNE_RATE_FIXED           0
#define AUTOTUNE_RATE_LIMIT           1
#define AUTOTUNE_RATE_AUTO            2

/* iNav flight/pid.h:41 FP_PID_RATE_FF_MULTIPLIER. */
#define AUTOTUNE_FW_FF_MULTIPLIER     31

typedef struct {
    q16_t gainFF;
    q16_t rate;
    q16_t initialRate;
    q16_t absDesiredRateAccum;
    q16_t absReachedRateAccum;
    q16_t absPidOutputAccum;
    uint32_t updateCount;
} autotuneData_t;

static autotuneData_t s_current[3];
static autotuneData_t s_saved[3];
static uint32_t s_lastGainsUpdateMs;
static uint32_t s_previousSampleMs;
static bool s_haveSample;

static pidProfile_t *autotuneProfile(void)
{
    uint8_t index = systemConfig.current_profile_index;

    if (index >= MAX_PID_PROFILE_COUNT) {
        index = 0;
    }
    return &pidProfiles[index];
}

static pidBank_t *autotuneBank(void)
{
    pidControllerType_e type = PID_TYPE_PIFF;

    if (controlPidControllerType != NULL) {
        type = controlPidControllerType();
    }
    return pidProfileBankMutable(autotuneProfile(), type);
}

typedef struct {
    uint8_t minStick;
    uint8_t rateAdjustment;
    uint8_t maxRateDeflection;
} autotuneCfg_t;

static autotuneCfg_t s_autotuneCfg = {
    50, AUTOTUNE_RATE_AUTO, 80
};

static uint32_t s_bindGeneration;
static bool s_bound;

static void autotuneBindCfg(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_bound && generation == s_bindGeneration) {
        return;
    }
    s_bindGeneration = generation;
    s_bound = true;
    (void)paramBind("fw_autotune_min_stick", &s_autotuneCfg.minStick);
    (void)paramBind("fw_autotune_rate_adjustment", &s_autotuneCfg.rateAdjustment);
    (void)paramBind("fw_autotune_max_rate_deflection",
                    &s_autotuneCfg.maxRateDeflection);
}

static uint8_t roundWire(q16_t value)
{
    int64_t rounded = ((int64_t)value + Q16_ONE / 2) / Q16_ONE;

    if (rounded < 0) {
        rounded = 0;
    } else if (rounded > AUTOTUNE_MAX_FF) {
        rounded = AUTOTUNE_MAX_FF;
    }
    return (uint8_t)rounded;
}

static uint8_t roundRate(q16_t rate)
{
    int64_t degrees = ((int64_t)rate + 5 * Q16_ONE) / (10 * Q16_ONE);

    if (degrees < 0) {
        degrees = 0;
    } else if (degrees > 255) {
        degrees = 255;
    }
    return (uint8_t)degrees;
}

static void autotuneUpdateGains(const autotuneData_t *data)
{
    pidBank_t *bank = autotuneBank();
    uint8_t rateIndex = controlRateProfileIndex();
    int axis;

    if (rateIndex >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        rateIndex = 0;
    }
    for (axis = 0; axis < 3; axis++) {
        bank->pid[axis].FF = pidGainFromWire(roundWire(data[axis].gainFF));
        controlRateProfiles[rateIndex].stabilized.rates[axis] =
            roundRate(data[axis].rate);
    }
    setControlRateProfile(rateIndex);
    if (pidProfilesGainsStoreToParam != NULL) {
        pidProfilesGainsStoreToParam();
    }
    if (controlRateProfileParamsLoad != NULL) {
        controlRateProfileParamsLoad(rateIndex);
    }
    if (controlReloadPidGains != NULL) {
        controlReloadPidGains();
    } else if (controlLoadPidProfile != NULL) {
        controlLoadPidProfile();
    }
}

static void autotuneCheckUpdateGains(void)
{
    uint32_t nowMs = platformMillis();

    if ((nowMs - s_lastGainsUpdateMs) < AUTOTUNE_SAVE_PERIOD_MS) {
        return;
    }
    for (int axis = 0; axis < 3; axis++) {
        s_saved[axis] = s_current[axis];
    }
    autotuneUpdateGains(s_saved);
    s_lastGainsUpdateMs = nowMs;
}

static void autotuneStart(void)
{
    pidBank_t *bank;

    autotuneBindCfg();
    bank = autotuneBank();
    uint8_t rateIndex = controlRateProfileIndex();
    int axis;

    if (rateIndex >= MAX_CONTROL_RATE_PROFILE_COUNT) {
        rateIndex = 0;
    }
    for (axis = 0; axis < 3; axis++) {
        s_current[axis].gainFF =
            (q16_t)((int32_t)pidGainToWire(bank->pid[axis].FF) * Q16_ONE);
        s_current[axis].rate =
            (q16_t)((int32_t)controlRateProfiles[rateIndex]
                            .stabilized.rates[axis] *
                    10 * Q16_ONE);
        s_current[axis].initialRate = s_current[axis].rate;
        s_current[axis].absDesiredRateAccum = 0;
        s_current[axis].absReachedRateAccum = 0;
        s_current[axis].absPidOutputAccum = 0;
        s_current[axis].updateCount = 0;
    }
    for (axis = 0; axis < 3; axis++) {
        s_saved[axis] = s_current[axis];
    }
    s_lastGainsUpdateMs = platformMillis();
    s_haveSample = false;
    s_previousSampleMs = 0;
}

bool autotuneActive(void)
{
    return FLIGHT_MODE(AUTO_TUNE) != 0;
}

uint32_t autotuneUpdateCount(uint8_t axis)
{
    if (axis > 2) {
        return 0;
    }
    return s_current[axis].updateCount;
}

void autotuneUpdateState(void)
{
    bool wanted = isFwAutoModeActive(BOXAUTOTUNE) && STATE(AIRPLANE) &&
                  rcOutputIsArmed();

    if (wanted) {
        if (!FLIGHT_MODE(AUTO_TUNE)) {
            autotuneStart();
            ENABLE_FLIGHT_MODE(AUTO_TUNE);
        } else {
            autotuneCheckUpdateGains();
        }
    } else {
        if (FLIGHT_MODE(AUTO_TUNE)) {
            autotuneUpdateGains(s_saved);
        }
        DISABLE_FLIGHT_MODE(AUTO_TUNE);
    }
}

static q16_t absQ16(q16_t value)
{
    return value < 0 ? (q16_t)-value : value;
}

static q16_t minQ16(q16_t a, q16_t b)
{
    return a < b ? a : b;
}

static q16_t maxQ16(q16_t a, q16_t b)
{
    return a > b ? a : b;
}

static q16_t clampQ16(q16_t value, q16_t low, q16_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

/*
 * iNav pid_autotune.c:192,207 tests FLIGHT_MODE(ANGLE_MODE). In this tree
 * OUTPUT_MODE_STAB also covers HORIZON, so the ANGLE box is the reliable
 * source for that bit.
 */
static bool autotuneAngleMode(void)
{
    return controlGetMode != NULL && controlGetMode() == OUTPUT_MODE_STAB &&
           IS_RC_MODE_ACTIVE(BOXANGLE);
}

static q16_t rateLimitDegrees(int axis)
{
    q16_t limit = s_current[axis].rate;
    q16_t inclination;
    q16_t levelRate;
    uint8_t pLevel;

    if (axis > 1) {
        return limit;
    }
    inclination = (q16_t)((int32_t)autotuneProfile()->max_angle_inclination[axis] *
                          Q16_ONE / 10);
    pLevel = pidGainToWire(autotuneProfile()->bank_fw.pid[PID_LEVEL].P);
    levelRate = pidLevelRateTarget(NULL, inclination, pLevel, 0, limit, 0);
    return minQ16(limit, levelRate);
}

void autotuneFixedWingUpdate(int axis, q16_t desiredRateDps,
                             q16_t reachedRateDps, q16_t pidOutputMixer)
{
    q16_t maxRateSetting;
    q16_t maxDesiredRate;
    q16_t absDesired;
    q16_t absReached;
    q16_t absOutput;
    q16_t stickInput;
    uint32_t nowMs;
    uint32_t timeSince;
    int32_t minStick;
    bool correctDirection;
    bool gainsUpdated = false;
    bool ratesUpdated = false;
    autotuneData_t *data;

    if (axis < 0 || axis > 2) {
        return;
    }
    autotuneBindCfg();
    data = &s_current[axis];
    maxRateSetting = data->rate;
    maxDesiredRate = maxRateSetting;

    if (autotuneAngleMode()) {
        maxDesiredRate = rateLimitDegrees(axis);
    }

    absDesired = absQ16(desiredRateDps);
    absReached = absQ16(reachedRateDps);
    absOutput = absQ16(pidOutputMixer);
    correctDirection = (desiredRateDps > 0) == (reachedRateDps > 0);

    stickInput = maxDesiredRate > 0
                     ? (q16_t)(((int64_t)absDesired << 16) / maxDesiredRate)
                     : 0;
    minStick = s_autotuneCfg.minStick;

    nowMs = platformMillis();
    timeSince = s_haveSample ? (nowMs - s_previousSampleMs)
                             : AUTOTUNE_SAMPLE_INTERVAL_MS;

    if (stickInput > (q16_t)((int64_t)minStick * Q16_ONE / 100) &&
        correctDirection && timeSince >= AUTOTUNE_SAMPLE_INTERVAL_MS) {
        uint32_t divisor;

        data->updateCount++;
        divisor = data->updateCount < AUTOTUNE_SAMPLES ? data->updateCount
                                                       : AUTOTUNE_SAMPLES;
        data->absDesiredRateAccum = (q16_t)(
            (int64_t)data->absDesiredRateAccum +
            ((int64_t)absDesired - data->absDesiredRateAccum) / divisor);
        data->absReachedRateAccum = (q16_t)(
            (int64_t)data->absReachedRateAccum +
            ((int64_t)absReached - data->absReachedRateAccum) / divisor);
        data->absPidOutputAccum = (q16_t)(
            (int64_t)data->absPidOutputAccum +
            ((int64_t)absOutput - data->absPidOutputAccum) / divisor);

        if ((data->updateCount & 25U) == 0U &&
            data->updateCount >= AUTOTUNE_MIN_SAMPLES) {
            int32_t adjustment = s_autotuneCfg.rateAdjustment;
            bool angleMode = autotuneAngleMode();

            if (adjustment != AUTOTUNE_RATE_FIXED && !angleMode) {
                int32_t deflection = s_autotuneCfg.maxRateDeflection;
                q16_t pidSumTarget = (q16_t)(
                    (int64_t)deflection * PID_MIXER_FULL_AUTHORITY * Q16_ONE /
                    100);
                q16_t rateFullStick = 0;
                q16_t minRate = (q16_t)((axis == 2 ? AUTOTUNE_MIN_YAW_RATE
                                                   : AUTOTUNE_MIN_ROLL_PITCH_RATE) *
                                        Q16_ONE);
                q16_t maxRate;

                if (data->absPidOutputAccum > 0) {
                    rateFullStick = (q16_t)(
                        (int64_t)pidSumTarget * data->absReachedRateAccum /
                        data->absPidOutputAccum);
                }
                if (rateFullStick > maxRateSetting + 10 * Q16_ONE) {
                    maxRateSetting += 10 * Q16_ONE;
                } else if (rateFullStick < maxRateSetting - 10 * Q16_ONE) {
                    maxRateSetting -= 10 * Q16_ONE;
                }
                maxRate = adjustment == AUTOTUNE_RATE_AUTO
                              ? (q16_t)(AUTOTUNE_MAX_RATE * Q16_ONE)
                              : maxQ16(data->initialRate, minRate);
                data->rate = clampQ16(maxRateSetting, minRate, maxRate);
                ratesUpdated = true;
            }

            if (data->absReachedRateAccum > 0) {
                int64_t ffTarget64 =
                    ((int64_t)data->absPidOutputAccum *
                     AUTOTUNE_FW_FF_MULTIPLIER * Q16_ONE) /
                    data->absReachedRateAccum;
                q16_t ffTarget;
                q16_t step;

                if (ffTarget64 > INT32_MAX) {
                    ffTarget64 = INT32_MAX;
                } else if (ffTarget64 < INT32_MIN) {
                    ffTarget64 = INT32_MIN;
                }
                ffTarget = (q16_t)ffTarget64;
                step = (q16_t)(((int64_t)ffTarget - data->gainFF) *
                               AUTOTUNE_CONVERGENCE_RATE / 100);

                data->gainFF = clampQ16(
                    (q16_t)((int64_t)data->gainFF + step),
                    (q16_t)(AUTOTUNE_MIN_FF * Q16_ONE),
                    (q16_t)(AUTOTUNE_MAX_FF * Q16_ONE));
                gainsUpdated = true;
            }
        }
        s_previousSampleMs = nowMs;
        s_haveSample = true;
    }

    if (gainsUpdated) {
        autotuneUpdateGains(s_current);
    }
    if (ratesUpdated) {
        autotuneUpdateGains(s_current);
    }
}

#else

bool autotuneActive(void)
{
    return false;
}

uint32_t autotuneUpdateCount(uint8_t axis)
{
    (void)axis;
    return 0;
}

void autotuneUpdateState(void)
{
}

void autotuneFixedWingUpdate(int axis, q16_t desiredRateDps,
                             q16_t reachedRateDps, q16_t pidOutputMixer)
{
    (void)axis;
    (void)desiredRateDps;
    (void)reachedRateDps;
    (void)pidOutputMixer;
}

#endif
