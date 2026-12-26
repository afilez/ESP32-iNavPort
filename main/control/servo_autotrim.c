/*
 * P4 - iNav servo autotrim.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:484-568
 * (processServoAutotrimMode, SERVO_AUTOTRIM_TIMER_MS), servos.c:566-580
 * (restore on deactivation), servos.c:583-648
 * (processContinuousServoAutotrim) and servos.c:663-679
 * (processServoAutotrim: HITL/AIRPLANE gates and the feature selector).
 * Call order mirrors src/main/fc/fc_core.c:948-957.
 *
 * Pulse source: iNav accumulates servo[target] after the mixer has applied the
 * rule rates, added the midpoint and clamped to min/max (servos.c:436-459).
 * main/control/mixer.c caches exactly that microsecond pulse per logical servo
 * slot in the same mixerApply() pass, and mixerGetServoOutputs() exposes it
 * without re-running the scaling.  The accumulator therefore sees the quantity
 * iNav sees, indexed by the rule's targetChannel, i.e. the mixer's logical
 * servo index.
 *
 * Continuous variant units: iNav compares a rad/s gyro magnitude and a deg/s
 * rate target against servo_autotrim_rotation_limit (deg/s), applies a 5-unit
 * I-term step and converts it to a servo pulse through the rule and servo
 * rates.  This firmware keeps the same quantities in Q16.16: the gyro
 * magnitude and the rate-target magnitude in deg/s (the filter is linear, so
 * the rad/s vs deg/s scaling cancels in the <= comparison), and the integrator
 * through pidItermToMixerUnits().  After control P3 both sides already live in
 * iNav's +-500 mixer domain, so that call is the identity when the axis limit
 * is PID_MIXER_FULL_AUTHORITY_Q16.
 */
#include "control/servo_autotrim.h"

#include <stdbool.h>

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/storage.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/controlrate_profile.h"
#include "fc/hil.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "math/fixed.h"
#include "math/rc_curves.h"
#include "nav/nmea.h"
#include "platform.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

/* Reduced host targets link servo_autotrim without these services. */
extern const rcChannels_t *rxGetChannels(void) __attribute__((weak));
extern bool sensorBusGetImu(imuSample_t *out) __attribute__((weak));
extern bool attitudeGetSnapshot(attitudeSnapshot_t *out) __attribute__((weak));
extern bool gnssGetFix(gnssFix_t *out) __attribute__((weak));
extern outputMode_t controlGetMode(void) __attribute__((weak));

#define SERVO_AUTOTRIM_TIMER_MS 2000u

#define SERVO_AUTOTRIM_FILTER_CUTOFF 1
/* 1e6 / (2*pi*1 Hz) us; the fixed-point PT1 uses iNav's RC = 1/(2*pi*f). */
#define SERVO_AUTOTRIM_FILTER_RC_US 159155L
#define SERVO_AUTOTRIM_CENTER_MIN 1300
#define SERVO_AUTOTRIM_CENTER_MAX 1700
#define SERVO_AUTOTRIM_UPDATE_SIZE 5
/* iNav servos.c:590: 50 decidegrees == 5 degrees, stored as centidegrees here. */
#define SERVO_AUTOTRIM_ATTITUDE_LIMIT_CDEG 500
#define SERVO_AUTOTRIM_UPDATE_INTERVAL_MS 500u
/* iNav fc/rc_controls.h:22 CONTROL_DEADBAND, in the +-500 stick domain. */
#define SERVO_AUTOTRIM_STICK_DEADBAND 10

#define SERVO_AUTOTRIM_ROTATION_LIMIT_PARAM "servo_autotrim_rotation_limit"
#define SERVO_AUTOTRIM_ROTATION_LIMIT_DEFAULT 15
/*
 * iNav getFixedWingLevelTrim() returns pidProfile()->fixedWingLevelTrim
 * (flight/pid.c:1450-1453), whose setting fw_level_pitch_trim defaults to 0
 * (settings.yaml:2445-2450).  That trim has no owner in this firmware yet
 * (AUTO LEVEL TRIM is not ported), so the level gate uses the documented
 * default rather than inventing a value.
 */
#define SERVO_AUTOTRIM_LEVEL_TRIM_CDEG 0

typedef enum {
    AUTOTRIM_IDLE,
    AUTOTRIM_COLLECTING,
    AUTOTRIM_SAVE_PENDING,
    AUTOTRIM_DONE,
} servoAutotrimState_e;

static servoAutotrimState_e s_trimState;
static uint32_t s_trimElapsedMs;
static int16_t s_middleBackup[MAX_SUPPORTED_SERVOS];
static int32_t s_middleAccum[MAX_SUPPORTED_SERVOS];
static int32_t s_middleAccumCount[MAX_SUPPORTED_SERVOS];
static uint16_t s_pulses[MAX_SUPPORTED_SERVOS];

static servoAutotrimState_e s_continuousState;
static uint32_t s_continuousLastUpdateMs;
static q16_t s_rotationRateFilter;
static q16_t s_targetRateFilter;
static uint8_t s_rotationLimitDps = SERVO_AUTOTRIM_ROTATION_LIMIT_DEFAULT;
static uint32_t s_bindGeneration;
static bool s_paramsBound;

static void autotrimBindParams(void)
{
    uint32_t generation = paramTableGeneration();

    if (s_paramsBound && generation == s_bindGeneration) {
        return;
    }
    s_bindGeneration = generation;
    s_paramsBound = paramBind(SERVO_AUTOTRIM_ROTATION_LIMIT_PARAM,
                              &s_rotationLimitDps);
}

static bool autotrimRuleTarget(uint8_t ruleIndex, uint8_t axis,
                               uint8_t *target)
{
    servoMixer_t rule;

    if (!mixerActiveServoRuleGet(ruleIndex, &rule)) {
        return false;
    }
    if (rule.inputSource != axis || rule.targetChannel >= MAX_SUPPORTED_SERVOS) {
        return false;
    }
    *target = rule.targetChannel;
    return true;
}

static void autotrimBackupMiddles(uint8_t ruleCount)
{
    for (uint8_t axis = INPUT_STABILIZED_ROLL; axis <= INPUT_STABILIZED_YAW;
         ++axis) {
        for (uint8_t i = 0; i < ruleCount; ++i) {
            uint8_t target;

            if (!autotrimRuleTarget(i, axis, &target)) {
                continue;
            }
            s_middleBackup[target] = servoParams[target].middle;
            s_middleAccum[target] = 0;
            s_middleAccumCount[target] = 0;
        }
    }
}

static void autotrimRestoreMiddles(uint8_t ruleCount)
{
    for (uint8_t axis = INPUT_STABILIZED_ROLL; axis <= INPUT_STABILIZED_YAW;
         ++axis) {
        for (uint8_t i = 0; i < ruleCount; ++i) {
            uint8_t target;

            if (!autotrimRuleTarget(i, axis, &target)) {
                continue;
            }
            servoParams[target].middle = s_middleBackup[target];
        }
    }
}

static void autotrimAccumulate(uint8_t ruleCount, uint8_t pulseCount)
{
    for (uint8_t axis = INPUT_STABILIZED_ROLL; axis <= INPUT_STABILIZED_YAW;
         ++axis) {
        for (uint8_t i = 0; i < ruleCount; ++i) {
            uint8_t target;

            if (!autotrimRuleTarget(i, axis, &target)) {
                continue;
            }
            if (target >= pulseCount) {
                continue;
            }
            s_middleAccum[target] += s_pulses[target];
            s_middleAccumCount[target]++;
        }
    }
}

static void autotrimApplyAverages(uint8_t ruleCount)
{
    for (uint8_t axis = INPUT_STABILIZED_ROLL; axis <= INPUT_STABILIZED_YAW;
         ++axis) {
        for (uint8_t i = 0; i < ruleCount; ++i) {
            uint8_t target;

            if (!autotrimRuleTarget(i, axis, &target)) {
                continue;
            }
            if (s_middleAccumCount[target] == 0) {
                continue;
            }
            servoParams[target].middle =
                (int16_t)(s_middleAccum[target] / s_middleAccumCount[target]);
        }
    }
}

void servoAutotrimInit(void)
{
    autotrimBindParams();
    s_trimState = AUTOTRIM_IDLE;
    s_trimElapsedMs = 0;
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; ++i) {
        s_middleBackup[i] = 0;
        s_middleAccum[i] = 0;
        s_middleAccumCount[i] = 0;
        s_pulses[i] = 0;
    }
    s_continuousState = AUTOTRIM_IDLE;
    s_continuousLastUpdateMs = 0;
    s_rotationRateFilter = 0;
    s_targetRateFilter = 0;
}

void processServoAutotrimDiscrete(uint32_t dtMs)
{
    /* iNav servos.c:663-667: HITL and non-airplane frames never trim. */
    if (hilIsActive() || !STATE(AIRPLANE)) {
        return;
    }

    const uint8_t ruleCount = mixerLoadTable();

    if (!isFwAutoModeActive(BOXSERVOAUTOTRIM)) {
        /* iNav servos.c:566-580: restore the backed-up middles on the way out. */
        if (s_trimState == AUTOTRIM_SAVE_PENDING) {
            autotrimRestoreMiddles(ruleCount);
        }
        s_trimState = AUTOTRIM_IDLE;
        return;
    }

    switch (s_trimState) {
    case AUTOTRIM_IDLE:
        if (!rcOutputIsArmed()) {
            break;
        }
        autotrimBackupMiddles(ruleCount);
        s_trimElapsedMs = 0;
        s_trimState = AUTOTRIM_COLLECTING;
        /* fall through */
    case AUTOTRIM_COLLECTING: {
        uint8_t pulseCount;

        if (!rcOutputIsArmed()) {
            s_trimState = AUTOTRIM_IDLE;
            break;
        }

        pulseCount = mixerGetServoOutputs(s_pulses, MAX_SUPPORTED_SERVOS);
        autotrimAccumulate(ruleCount, pulseCount);

        if (s_trimElapsedMs > SERVO_AUTOTRIM_TIMER_MS) {
            autotrimApplyAverages(ruleCount);
            s_trimState = AUTOTRIM_SAVE_PENDING;
            /* New midpoints override the errors already accumulated. */
            controlResetPidAccumulators();
        } else {
            s_trimElapsedMs += dtMs;
        }
        break;
    }
    case AUTOTRIM_SAVE_PENDING:
        /* Wait for disarm, then persist without a reboot. */
        if (!rcOutputIsArmed()) {
            (void)storageSaveForce();
            s_trimState = AUTOTRIM_DONE;
        }
        break;
    case AUTOTRIM_DONE:
        break;
    }
}

/*
 * iNav common/filter.c:93-104 pt1FilterApply4() with RC = 1/(2*pi*fCut).  The
 * fixed-point contract forbids float in main/control, so the same one-pole
 * recursion runs in Q16.16 with a compile-time RC for the 1 Hz cutoff.
 */
static q16_t autotrimPt1Apply(q16_t *state, q16_t input, uint32_t dtMs)
{
    int64_t dtUs = (int64_t)dtMs * 1000;
    q16_t alpha;

    if (dtUs <= 0) {
        return *state;
    }
    alpha = (q16_t)((dtUs * Q16_ONE) /
                    (SERVO_AUTOTRIM_FILTER_RC_US + dtUs));
    *state += q16Mul(alpha, input - *state);
    return *state;
}

static q16_t autotrimGyroToQ16(int16_t raw)
{
    return (q16_t)(((int64_t)raw * GYRO_FS_DPS * Q16_ONE) / Q15_ONE);
}

/* iNav servos.c:595: fast_fsqrtf(vectorNormSquared(&imuMeasuredRotationBF)). */
static q16_t autotrimMeasuredRotationDps(void)
{
    imuSample_t imu;
    int64_t sq;
    q16_t gx;
    q16_t gy;
    q16_t gz;

    if (sensorBusGetImu == NULL || !sensorBusGetImu(&imu)) {
        return 0;
    }
    gx = autotrimGyroToQ16(imu.gx);
    gy = autotrimGyroToQ16(imu.gy);
    gz = autotrimGyroToQ16(imu.gz);
    sq = (int64_t)gx * gx + (int64_t)gy * gy + (int64_t)gz * gz;
    return sqrtI64(sq);
}

/*
 * iNav flight/pid.c:405-408 getTotalRateTarget(): the pythagorean length of the
 * three PID rate targets (deg/s).  controlGetAutotrimState() publishes the same
 * three setpoints the attitude loop fed to pidUpdate().
 */
static q16_t autotrimTotalRateTargetDps(const controlAutotrimState_t *state)
{
    int64_t sq = (int64_t)state->rateSp[PID_ROLL] * state->rateSp[PID_ROLL] +
                 (int64_t)state->rateSp[PID_PITCH] * state->rateSp[PID_PITCH] +
                 (int64_t)state->rateSp[PID_YAW] * state->rateSp[PID_YAW];

    return sqrtI64(sq);
}

static q16_t autotrimRotationLimitDps(void)
{
    int32_t limit;

    autotrimBindParams();
    limit = (int32_t)s_rotationLimitDps;
    if (limit <= 0) {
        limit = SERVO_AUTOTRIM_ROTATION_LIMIT_DEFAULT;
    }
    return (q16_t)limit * Q16_ONE;
}

/* iNav fc/rc_controls.c:104-108 areSticksDeflected(): |rcCommand| > 10. */
static bool autotrimSticksDeflected(void)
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
    yaw = getAxisRcCommand((int16_t)rc->channel[RC_CHANNEL_YAW].data, profile->stabilized.rcYawExpo8, 0);
    return roll > SERVO_AUTOTRIM_STICK_DEADBAND ||
           roll < -SERVO_AUTOTRIM_STICK_DEADBAND ||
           pitch > SERVO_AUTOTRIM_STICK_DEADBAND ||
           pitch < -SERVO_AUTOTRIM_STICK_DEADBAND ||
           yaw > SERVO_AUTOTRIM_STICK_DEADBAND ||
           yaw < -SERVO_AUTOTRIM_STICK_DEADBAND;
}

/*
 * iNav servos.c:604-605: |attitude.values.pitch + levelTrim| and |roll| within
 * SERVO_AUTOTRIM_ATTITUDE_LIMIT.  iNav pitch is positive nose-down and the trim
 * is positive nose-up; the snapshot now carries the same iNav pitch, and the
 * trim default here is 0, so the expression needs no extra sign change.  The
 * limit is 50 decidegrees, i.e. 500 centidegrees in the project snapshot.
 */
static bool autotrimLevelFlight(void)
{
    attitudeSnapshot_t attitude;
    int32_t pitch;

    if (attitudeGetSnapshot == NULL || !attitudeGetSnapshot(&attitude) ||
        !attitude.valid) {
        return false;
    }
    pitch = attitude.pitchCentideg + SERVO_AUTOTRIM_LEVEL_TRIM_CDEG;
    return pitch <= SERVO_AUTOTRIM_ATTITUDE_LIMIT_CDEG &&
           pitch >= -SERVO_AUTOTRIM_ATTITUDE_LIMIT_CDEG &&
           attitude.rollCentideg <= SERVO_AUTOTRIM_ATTITUDE_LIMIT_CDEG &&
           attitude.rollCentideg >= -SERVO_AUTOTRIM_ATTITUDE_LIMIT_CDEG;
}

/*
 * iNav io/gps.c:647-654 isGPSHeadingValid(): STATE(GPS_FIX) && numSat >= 6 &&
 * groundSpeed >= 300 cm/s.  STATE(GPS_FIX) there is set when the fix type is
 * 3D and the satellite count reaches gpsMinSats (io/gps.c:379-380); this
 * project has no GPS_FIX state bit, so the equivalent reads the existing GNSS
 * fix and applies the same thresholds to the fields nmea.h publishes.  fixType
 * >= 2 is this project's own "usable fix" test (nav/position.c:217).
 */
static bool autotrimGpsHeadingValid(void)
{
    gnssFix_t fix;

    if (gnssGetFix == NULL || !gnssGetFix(&fix)) {
        return false;
    }
    return fix.valid && fix.fixType >= 2U && fix.satellites >= 6U &&
           fix.speedCms >= 300;
}

/* iNav servos.c:620-627: skip a rule whose logic condition is false. */
static void autotrimContinuousStep(uint8_t ruleCount, uint8_t axis,
                                   int8_t ItermUpdate)
{
    for (uint8_t i = 0; i < ruleCount; ++i) {
        servoMixer_t rule;
        int32_t middle;
        int32_t step;

        if (!mixerActiveServoRuleGet(i, &rule)) {
            continue;
        }
        if (!servoConditionAllows(rule.conditionId)) {
            continue;
        }
        if (rule.inputSource != axis || rule.targetChannel >= MAX_SUPPORTED_SERVOS) {
            continue;
        }
        step = (int32_t)ItermUpdate * rule.rate *
               servoParams[rule.targetChannel].rate / 10000;
        middle = servoParams[rule.targetChannel].middle + step;
        if (middle < SERVO_AUTOTRIM_CENTER_MIN) {
            middle = SERVO_AUTOTRIM_CENTER_MIN;
        } else if (middle > SERVO_AUTOTRIM_CENTER_MAX) {
            middle = SERVO_AUTOTRIM_CENTER_MAX;
        }
        servoParams[rule.targetChannel].middle = (int16_t)middle;
    }
}

void processContinuousServoAutotrim(uint32_t dtMs)
{
    controlAutotrimState_t state;
    q16_t limit;
    q16_t rotationMagnitude;
    q16_t targetMagnitude;
    q16_t rotationFiltered;
    q16_t targetFiltered;
    q16_t iterm[2];
    bool stateValid;

    rotationMagnitude = autotrimMeasuredRotationDps();
    stateValid = controlGetAutotrimState(&state);
    targetMagnitude = stateValid ? autotrimTotalRateTargetDps(&state) : 0;
    rotationFiltered = autotrimPt1Apply(&s_rotationRateFilter,
                                        rotationMagnitude, dtMs);
    targetFiltered = autotrimPt1Apply(&s_targetRateFilter, targetMagnitude,
                                      dtMs);

    if (rcOutputIsArmed()) {
        s_continuousState = AUTOTRIM_COLLECTING;
        if ((platformMillis() - s_continuousLastUpdateMs) >
            SERVO_AUTOTRIM_UPDATE_INTERVAL_MS) {
            const uint8_t ruleCount = mixerLoadTable();

            limit = autotrimRotationLimitDps();
            if (stateValid && rotationFiltered <= limit &&
                targetFiltered <= limit && autotrimLevelFlight() &&
                !autotrimSticksDeflected() &&
                (controlGetMode == NULL ||
                 controlGetMode() != OUTPUT_MODE_MANUAL) &&
                autotrimGpsHeadingValid()) {
                for (uint8_t axis = PID_ROLL; axis <= PID_PITCH; ++axis) {
                    int8_t update;

                    iterm[axis] = pidItermToMixerUnits(state.iterm[axis],
                                                       state.limit[axis]);
                    if (iterm[axis] > (q16_t)SERVO_AUTOTRIM_UPDATE_SIZE *
                                          Q16_ONE ||
                        iterm[axis] < -(q16_t)SERVO_AUTOTRIM_UPDATE_SIZE *
                                           Q16_ONE) {
                        update = iterm[axis] > 0 ? SERVO_AUTOTRIM_UPDATE_SIZE
                                                 : -SERVO_AUTOTRIM_UPDATE_SIZE;
                        autotrimContinuousStep(ruleCount, axis, update);
                        controlReducePidAccumulator((pidIndex_e)axis, update);
                    }
                }
            }
            s_continuousLastUpdateMs = platformMillis();
        }
    } else if (s_continuousState == AUTOTRIM_COLLECTING) {
        (void)storageSaveForce();
        s_continuousState = AUTOTRIM_IDLE;
    }
}

void processServoAutotrim(uint32_t dtMs)
{
    const bool continuous = feature(FEATURE_FW_AUTOTRIM) != 0;
    const bool modeActive = isFwAutoModeActive(BOXSERVOAUTOTRIM);

    /* iNav servos.c:663-667. */
    if (hilIsActive() || !STATE(AIRPLANE)) {
        return;
    }
    /*
     * iNav servos.c:650-667 dispatches by FEATURE_FW_AUTOTRIM, else by the
     * BOXSERVOAUTOTRIM mode.  With neither active there is no trim work at
     * all; a pending save still enters the discrete path so the restore runs
     * when the mode is turned off, and any other in-flight window is reset to
     * IDLE as iNav's deactivation branch does (servos.c:566-580).  The task
     * stays registered at 10 Hz because the RC mode can be activated at
     * runtime; the idle cost is this gate.
     */
    if (!continuous && !modeActive) {
        if (s_trimState == AUTOTRIM_SAVE_PENDING) {
            processServoAutotrimDiscrete(dtMs);
        } else {
            s_trimState = AUTOTRIM_IDLE;
        }
        return;
    }
    if (continuous) {
        processContinuousServoAutotrim(dtMs);
    } else {
        processServoAutotrimDiscrete(dtMs);
    }
}
