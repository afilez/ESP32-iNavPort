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

#include "control/control.h"
#include "fc/legacy_config.h"
#include "math/fixed.h"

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
 * mmixApply() maps it onto idle..max_throttle in microseconds and applies the
 * active battery profile's throttleScale there, around idle (iNav 8.0
 * flight/mixer.c:600-610); the input table keeps the raw stick domain.
 */
static int16_t inputThrottleToDomain(q15_t axis)
{
    int32_t throttle =
        ((int32_t)axis * INPUT_THROTTLE_UNIT + Q15_ONE / 2) >> 15;

    return (int16_t)(throttle - INPUT_SCALE_UNIT);
}

/*
 * A zero or missing RC slot means "no valid signal", not a low throttle.  Mixer
 * direct RC inputs use the neutral 1500 us pass (d760040), while an explicit
 * frame value of 1000 us on throttle remains 1000 us.
 */
static uint16_t inputChannelUs(const rcChannels_t *rc, uint8_t index)
{
    uint16_t value;

    if (rc == NULL || index >= rc->count) {
        return RC_CHANNEL_CENTER_US;
    }
    value = rc->channel[index].data;
    return value != 0u ? value : RC_CHANNEL_CENTER_US;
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
