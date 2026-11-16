/*
 * iNav-shaped input table (S2).
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.c:276-341.  The units are the
 * iNav mixer input units: +-500 for the stabilized and RC slots, +-1000 for the
 * GVAR slots, 500 for INPUT_MAX.  There is no mixer transition mix (no AT in
 * this tree), so INPUT_MIXER_TRANSITION stays 0, and there is no camera-stab
 * gimbal source, so the two INPUT_GIMBAL_* slots stay 0.
 *
 * This tree is AETR: us[0] roll, us[1] pitch, us[2] throttle, us[3] yaw.
 * iNav's RPYT channel order must not be copied mechanically.
 */
#include "fc/input_table.h"

#include <stddef.h>

#include "config/pg.h"
#include "control/control.h"
#include "fc/legacy_config.h"
#include "math/fixed.h"
#include "sensors/battery.h"

#define INPUT_RC_HALF_US  500
#define INPUT_MAX_VALUE   500
#define INPUT_SCALE_UNIT  500
#define INPUT_THROTTLE_UNIT 1000

int16_t input[INPUT_SOURCE_COUNT];

static int16_t inputConstrain(int32_t value, int16_t low, int16_t high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return (int16_t)value;
}

static int16_t inputStickToDomain(q15_t axis)
{
    return (int16_t)(((int32_t)axis * INPUT_SCALE_UNIT + Q15_ONE / 2) >> 15);
}

static int16_t inputAngleToDomain(q16_t value, q16_t limit)
{
    if (limit <= 0) {
        return 0;
    }
    return (int16_t)(((int64_t)value * INPUT_SCALE_UNIT + (limit >> 1)) / limit);
}

/*
 * The throttle slot is published in the mixer input domain: -500..+500.
 * mmixApply() maps it onto min_command..max_throttle in microseconds, so this
 * function must not assume a fixed TARGET_THROTTLE_ZERO_US baseline.
 *
 * Deviation from iNav: the battery profile's motor.throttleScale is applied
 * here, around zero in the input domain, whereas iNav applies it around
 * throttleRangeMin in the microsecond domain (flight/mixer.c:600-610).  The
 * two agree at throttleScale = 1.0.  The 15 % throttle_idle semantic is not
 * implemented (no idle parameter); see the F2 deviation record.
 *
 * The float -> Q16 conversion happens here and only here; the profile keeps
 * the iNav float field so batteryProfile_t stays 44 bytes.
 */
static int16_t inputThrottleToDomain(q15_t axis)
{
    uint8_t index = systemConfig.current_battery_profile_index;
    int32_t throttle;
    int32_t scaleQ16;

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }

    throttle = ((int32_t)axis * INPUT_THROTTLE_UNIT + Q15_ONE / 2) >> 15;
    scaleQ16 =
        (int32_t)(batteryProfiles[index].motor.throttleScale * 65536.0f + 0.5f);
    throttle = (throttle * scaleQ16) >> 16;

    return (int16_t)(throttle - INPUT_SCALE_UNIT);
}

static uint16_t inputChannelUs(const rcChannels_t *rc, uint8_t index)
{
    if (index >= rc->count) {
        return RC_CHANNEL_CENTER_US;
    }
    return rc->us[index];
}

static int16_t inputRcDomain(const rcChannels_t *rc, uint8_t index)
{
    int16_t us = inputConstrain(inputChannelUs(rc, index), RC_CHANNEL_MIN_US,
                                RC_CHANNEL_MAX_US);

    return (int16_t)(us - RC_CHANNEL_CENTER_US);
}

static void inputBuildStabilized(const controlSetpoint_t *ctl)
{
    q16_t rollLimit;
    q16_t pitchLimit;
    q16_t yawRateLimit;

    if (ctl == NULL) {
        input[INPUT_STABILIZED_ROLL] = 0;
        input[INPUT_STABILIZED_PITCH] = 0;
        input[INPUT_STABILIZED_YAW] = 0;
        input[INPUT_STABILIZED_THROTTLE] = 0;
        return;
    }

    if (!ctl->valid) {
        input[INPUT_STABILIZED_ROLL] = 0;
        input[INPUT_STABILIZED_PITCH] = 0;
        input[INPUT_STABILIZED_YAW] = 0;
    } else if (ctl->axesValid) {
        input[INPUT_STABILIZED_ROLL] = inputStickToDomain(ctl->axis[0]);
        input[INPUT_STABILIZED_PITCH] = inputStickToDomain(ctl->axis[1]);
        /* iNav fc_core.c:392: rcCommand[YAW] = -getAxisRcCommand(). */
        input[INPUT_STABILIZED_YAW] = -inputStickToDomain(ctl->axis[2]);
    } else {
        controlGetLimits(&rollLimit, &pitchLimit, &yawRateLimit);
        input[INPUT_STABILIZED_ROLL] = inputAngleToDomain(ctl->rollDeg, rollLimit);
        input[INPUT_STABILIZED_PITCH] =
            inputAngleToDomain(ctl->pitchDeg, pitchLimit);
        input[INPUT_STABILIZED_YAW] =
            inputAngleToDomain(ctl->yawRateDps, yawRateLimit);
    }

    input[INPUT_STABILIZED_THROTTLE] = inputThrottleToDomain(ctl->axis[3]);
}

static void inputBuildRc(const rcChannels_t *rc)
{
    input[INPUT_RC_ROLL] = inputRcDomain(rc, 0);
    input[INPUT_RC_PITCH] = inputRcDomain(rc, 1);
    input[INPUT_RC_YAW] = inputRcDomain(rc, 3);
    input[INPUT_RC_THROTTLE] = inputRcDomain(rc, 2);

    input[INPUT_RC_CH5] = inputRcDomain(rc, 4);
    input[INPUT_RC_CH6] = inputRcDomain(rc, 5);
    input[INPUT_RC_CH7] = inputRcDomain(rc, 6);
    input[INPUT_RC_CH8] = inputRcDomain(rc, 7);
    input[INPUT_RC_CH9] = inputRcDomain(rc, 8);
    input[INPUT_RC_CH10] = inputRcDomain(rc, 9);
    input[INPUT_RC_CH11] = inputRcDomain(rc, 10);
    input[INPUT_RC_CH12] = inputRcDomain(rc, 11);
    input[INPUT_RC_CH13] = inputRcDomain(rc, 12);
    input[INPUT_RC_CH14] = inputRcDomain(rc, 13);
    input[INPUT_RC_CH15] = inputRcDomain(rc, 14);
    input[INPUT_RC_CH16] = inputRcDomain(rc, 15);
}

static void inputBuildGvar(void)
{
    const mspLegacyConfig_t *config = mspLegacyConfigConst();
    uint8_t i;

    for (i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        input[INPUT_GVAR_0 + i] =
            inputConstrain(config->globalVariables[i], -1000, 1000);
    }
}

void inputTableBuild(const rcChannels_t *rc, const controlSetpoint_t *ctl)
{
    uint8_t i;

    for (i = 0; i < INPUT_SOURCE_COUNT; i++) {
        input[i] = 0;
    }

    if (rc == NULL) {
        return;
    }

    inputBuildStabilized(ctl);
    inputBuildRc(rc);

    input[INPUT_STABILIZED_ROLL_PLUS] =
        inputConstrain(input[INPUT_STABILIZED_ROLL], 0, 1000);
    input[INPUT_STABILIZED_ROLL_MINUS] =
        inputConstrain(input[INPUT_STABILIZED_ROLL], -1000, 0);
    input[INPUT_STABILIZED_PITCH_PLUS] =
        inputConstrain(input[INPUT_STABILIZED_PITCH], 0, 1000);
    input[INPUT_STABILIZED_PITCH_MINUS] =
        inputConstrain(input[INPUT_STABILIZED_PITCH], -1000, 0);
    input[INPUT_STABILIZED_YAW_PLUS] =
        inputConstrain(input[INPUT_STABILIZED_YAW], 0, 1000);
    input[INPUT_STABILIZED_YAW_MINUS] =
        inputConstrain(input[INPUT_STABILIZED_YAW], -1000, 0);

    input[INPUT_MAX] = INPUT_MAX_VALUE;

    inputBuildGvar();
}

bool inputTableGet(uint8_t source, int16_t *out)
{
    if (out == NULL || source >= INPUT_SOURCE_COUNT) {
        return false;
    }
    *out = input[source];
    return true;
}
