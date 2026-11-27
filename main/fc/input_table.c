/*
 * iNav-shaped input table (S2).
 *
 * Provenance: iNav 7.1.0-RC1 src/main/flight/servos.c:276-341.  The units are the
 * iNav mixer input units: +-500 for the stabilized and RC slots, +-1000 for the
 * GVAR slots, 500 for INPUT_MAX.  There is no mixer transition mix (no AT in
 * this tree), so INPUT_MIXER_TRANSITION stays 0, and there is no camera-stab
 * gimbal source, so the two INPUT_GIMBAL_* slots stay 0.
 *
 * Canonical order is iNav's AERT: us[0] roll, us[1] pitch, us[2] yaw,
 * us[3] throttle (rx/rx.c:72 rcChannelLetters[] = "AERT").
 *
 * A setpoint with axesValid set already carries axis[0..2] in this +-500
 * command domain - controlComputeRcCommand() applied iNav's yaw negation
 * (fc_core.c:392) for MANUAL and the rate PID writes the same domain for
 * STAB/NAV - so the stabilized slots copy them unchanged and must not rescale
 * or negate them again.  A setpoint without axesValid publishes zeros instead
 * of re-deriving a command from rollDeg/pitchDeg/yawRateDps.
 */
#include "fc/input_table.h"

#include <stddef.h>
#include <string.h>

#include "config/param.h"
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
/* Decode the IEEE-754 profile field to Q16 with integer bit operations, so
 * the object has no soft-float pulls even on the configuration-change path. */
static int32_t inputFloatToQ16(float value)
{
    uint32_t bits;
    uint32_t mantissa;
    int32_t exponent;
    int32_t shift;
    int64_t q;

    memcpy(&bits, &value, sizeof(bits));
    exponent = (int32_t)((bits >> 23) & 0xFFU) - 127;
    mantissa = (bits & 0x7FFFFFU) | 0x800000U;
    if (exponent == -127) {
        return 0;
    }
    /* value = mantissa * 2^(exponent-23), Q16 = *2^16. */
    shift = 7 - exponent;
    if (shift <= 0) {
        q = (int64_t)mantissa << -shift;
    } else if (shift >= 32) {
        q = 0;
    } else {
        q = ((int64_t)mantissa + ((int64_t)1 << (shift - 1))) >> shift;
    }
    if ((bits >> 31) != 0U) {
        q = -q;
    }
    return (int32_t)q;
}

static int32_t inputThrottleScaleQ16(uint8_t index)
{
    static uint32_t s_change;
    static uint8_t s_profile;
    static uint32_t s_scaleBits;
    static int32_t s_scaleQ16;
    static bool s_valid;
    uint32_t change = paramChangeCount();
    uint32_t bits;

    memcpy(&bits, &batteryProfiles[index].motor.throttleScale, sizeof(bits));
    if (!s_valid || change != s_change || index != s_profile ||
        bits != s_scaleBits) {
        s_change = change;
        s_profile = index;
        s_scaleBits = bits;
        s_scaleQ16 = inputFloatToQ16(batteryProfiles[index].motor.throttleScale);
        s_valid = true;
    }
    return s_scaleQ16;
}

static int16_t inputThrottleToDomain(q15_t axis)
{
    uint8_t index = systemConfig.current_battery_profile_index;
    int32_t throttle;
    int32_t scaleQ16;

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }

    throttle = ((int32_t)axis * INPUT_THROTTLE_UNIT + Q15_ONE / 2) >> 15;
    scaleQ16 = inputThrottleScaleQ16(index);
    throttle = (throttle * scaleQ16) >> 16;

    return (int16_t)(throttle - INPUT_SCALE_UNIT);
}

static uint16_t inputChannelUs(const rcChannels_t *rc, uint8_t index)
{
    if (index >= rc->count) {
        return RC_CHANNEL_CENTER_US;
    }
    return rc->channel[index].data;
}

static int16_t inputRcDomain(const rcChannels_t *rc, uint8_t index)
{
    int16_t us = inputConstrain(inputChannelUs(rc, index), RC_CHANNEL_MIN_US,
                                RC_CHANNEL_MAX_US);

    return (int16_t)(us - RC_CHANNEL_CENTER_US);
}

static void inputBuildStabilized(const controlSetpoint_t *ctl)
{
    if (ctl == NULL || !ctl->valid || !ctl->axesValid) {
        input[INPUT_STABILIZED_ROLL] = 0;
        input[INPUT_STABILIZED_PITCH] = 0;
        input[INPUT_STABILIZED_YAW] = 0;
    } else {
        input[INPUT_STABILIZED_ROLL] = ctl->axis[0];
        input[INPUT_STABILIZED_PITCH] = ctl->axis[1];
        input[INPUT_STABILIZED_YAW] = ctl->axis[2];
    }

    if (ctl == NULL) {
        input[INPUT_STABILIZED_THROTTLE] = 0;
        return;
    }
    input[INPUT_STABILIZED_THROTTLE] = inputThrottleToDomain(ctl->axis[3]);
}

static void inputBuildRc(const rcChannels_t *rc)
{
    input[INPUT_RC_ROLL] = inputRcDomain(rc, 0);
    input[INPUT_RC_PITCH] = inputRcDomain(rc, 1);
    input[INPUT_RC_YAW] = inputRcDomain(rc, RC_CHANNEL_YAW);
    input[INPUT_RC_THROTTLE] = inputRcDomain(rc, RC_CHANNEL_THROTTLE);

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
