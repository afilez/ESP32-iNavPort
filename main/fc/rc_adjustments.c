/*
 * Python reference: none.  iNav 7.1.0-RC1 is the reference.
 *
 * In-flight adjustment executor, STEP mode only.
 *
 * Provenance: iNav 7.1.0-RC1 src/main/fc/rc_adjustments.c
 *   :68-160   defaultAdjustmentConfigs[] (all STEP steps are 1)
 *   :343-370  applyAdjustmentU8/U16 (constrain to the target's own range)
 *   :372-460  applyStepAdjustment() RC_EXPO and PID cases
 *   :645-701  processRcAdjustments(), STEP branch :672-700 (1700/1300 us
 *             switch thresholds, 2 Hz repeat gate, re-arm on the middle)
 *
 * The live configuration is adjustmentRanges[] (PG block 37); the legacy
 * mspLegacyConfig_t.adjustments block is only the v16 migration source.
 *
 * Writes land in the same PG blocks the control law is loaded from:
 *   RC_EXPO      -> controlRateProfiles[<live rate profile>].stabilized.rcExpo8
 *   *_P/I/D      -> pidProfileBankMutable(...)->pid[axis] term, i.e. the active
 *                   iNav bank_mc/bank_fw selected by pidBank()
 * and the live copies are refreshed explicitly afterwards with
 * setControlRateProfile() / controlSetPidBank().  controlInit() is never called:
 * it would rebuild the whole control service, not apply one gain.
 */
#include "fc/rc_adjustments.h"

#include <stddef.h>

#include "config/pg.h"
#include "control/control.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "rx/rx.h"

/* pidTerms_t field order: P, I, D, FF (pidBankTerm()). */
enum { ADJUSTMENT_TERM_P = 0, ADJUSTMENT_TERM_I, ADJUSTMENT_TERM_D };

/* iNav PWM_RANGE_MIDDLE +- 200 (rc_adjustments.c:674-691). */
#define ADJUSTMENT_SWITCH_UP_US   1700u
#define ADJUSTMENT_SWITCH_DOWN_US 1300u

/* iNav RESET_FREQUENCY_2HZ: at most one step per slot every 500 ms. */
#define ADJUSTMENT_REPEAT_US      500000u

/* SETTING_RC_EXPO_MIN/MAX (iNav settings.yaml:1306-1311). */
#define ADJUSTMENT_EXPO_MIN 0
#define ADJUSTMENT_EXPO_MAX 100

/*
 * One PID step.  iNav stores a rate gain as a 0..255 integer and its STEP
 * configs add 1 to it; this tree stores the same gain as Q16.16 with one iNav
 * unit = 1/1000 (pidGainFromWire/PID_WIRE_SCALE), so one iNav unit is
 * pidGainFromWire(1) - pidGainFromWire(0) = 66 in Q16.16.  A literal +1 Q16
 * would be 1/65536 of a gain unit and could never show up in the PID output.
 */
#define ADJUSTMENT_PID_STEP_Q16 \
    ((q16_t)((Q16_ONE + PID_WIRE_SCALE / 2) / PID_WIRE_SCALE))

/*
 * Upper gain bound.  A pid_<axis>_<term> parameter is INT32_MIN..INT32_MAX, so
 * the only configured gain ceiling is the O1 output authority: no axis ever
 * consumes a gain above PID_MIXER_FULL_AUTHORITY_Q16 (the 500-unit mixer
 * limit).  iNav's 0..255 wire domain would clamp the factory YAW_P (19661 =
 * wire 300) on the first up-step, so it cannot be the bound here.
 */
#define ADJUSTMENT_PID_GAIN_MAX_Q16 PID_MIXER_FULL_AUTHORITY_Q16

static const adjustmentConfig_t s_defaultConfigs[] = {
    { ADJUSTMENT_RC_EXPO,      ADJUSTMENT_MODE_STEP, 1 },
    { ADJUSTMENT_PITCH_ROLL_P, ADJUSTMENT_MODE_STEP, 1 },
    { ADJUSTMENT_PITCH_ROLL_I, ADJUSTMENT_MODE_STEP, 1 },
    { ADJUSTMENT_PITCH_ROLL_D, ADJUSTMENT_MODE_STEP, 1 },
    { ADJUSTMENT_YAW_P,        ADJUSTMENT_MODE_STEP, 1 },
    { ADJUSTMENT_YAW_I,        ADJUSTMENT_MODE_STEP, 1 },
};

/* iNav adjustmentStates[]: one repeat gate per simultaneous adjustment slot. */
typedef struct {
    bool     busy;
    uint32_t timeoutAtUs;
} adjustmentSlot_t;

static adjustmentSlot_t s_slots[MAX_SIMULTANEOUS_ADJUSTMENT_COUNT];

static const adjustmentConfig_t *configForFunction(uint8_t function)
{
    for (size_t i = 0; i < sizeof(s_defaultConfigs) / sizeof(s_defaultConfigs[0]);
         i++) {
        if (s_defaultConfigs[i].adjustmentFunction == function) {
            return &s_defaultConfigs[i];
        }
    }
    return NULL;
}

static bool rangeActive(uint16_t value, const channelRange_t *range)
{
    return value >= (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->startStep) &&
           value < (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(range->endStep);
}

static void applyRateExpoStep(int delta)
{
    uint8_t index = controlRateProfileIndex();
    int value = (int)controlRateProfiles[index].stabilized.rcExpo8 + delta;

    if (value < ADJUSTMENT_EXPO_MIN) {
        value = ADJUSTMENT_EXPO_MIN;
    } else if (value > ADJUSTMENT_EXPO_MAX) {
        value = ADJUSTMENT_EXPO_MAX;
    }
    if ((uint8_t)value == controlRateProfiles[index].stabilized.rcExpo8) {
        return;
    }
    controlRateProfiles[index].stabilized.rcExpo8 = (uint8_t)value;
    setControlRateProfile(index);
}

static void applyPidStep(uint8_t axis, uint8_t term, int delta)
{
    uint8_t index = systemConfig.current_profile_index;
    int64_t value;
    pidBank_t bank;

    if (index >= MAX_PID_PROFILE_COUNT) {
        index = 0;
    }
    pidBank_t *active =
        pidProfileBankMutable(&pidProfiles[index], controlPidControllerType());
    q16_t *gain = pidBankTerm(active, axis, term);

    value = (int64_t)*gain + (int64_t)delta * ADJUSTMENT_PID_STEP_Q16;
    if (value < 0) {
        value = 0;
    } else if (value > ADJUSTMENT_PID_GAIN_MAX_Q16) {
        value = ADJUSTMENT_PID_GAIN_MAX_Q16;
    }
    if (value == *gain) {
        return;
    }
    *gain = (q16_t)value;
    pidProfilesGainsStoreToParam();

    if (controlSnapshotPidProfile(&bank)) {
        (void)controlSetPidBank(&bank);
    }
}

static void applyStep(uint8_t function, int delta)
{
    switch (function) {
    case ADJUSTMENT_RC_EXPO:
        applyRateExpoStep(delta);
        break;
    case ADJUSTMENT_PITCH_ROLL_P:
        applyPidStep(PID_ROLL, ADJUSTMENT_TERM_P, delta);
        applyPidStep(PID_PITCH, ADJUSTMENT_TERM_P, delta);
        break;
    case ADJUSTMENT_PITCH_ROLL_I:
        applyPidStep(PID_ROLL, ADJUSTMENT_TERM_I, delta);
        applyPidStep(PID_PITCH, ADJUSTMENT_TERM_I, delta);
        break;
    case ADJUSTMENT_PITCH_ROLL_D:
        applyPidStep(PID_ROLL, ADJUSTMENT_TERM_D, delta);
        applyPidStep(PID_PITCH, ADJUSTMENT_TERM_D, delta);
        break;
    case ADJUSTMENT_YAW_P:
        applyPidStep(PID_YAW, ADJUSTMENT_TERM_P, delta);
        break;
    case ADJUSTMENT_YAW_I:
        applyPidStep(PID_YAW, ADJUSTMENT_TERM_I, delta);
        break;
    default:
        break;
    }
}

void processRcAdjustments(const rcChannels_t *rc, uint32_t nowUs)
{
    if (rc == NULL || !rc->valid || rc->count <= NON_AUX_CHANNEL_COUNT) {
        return;
    }

    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        const adjustmentRange_t *entry = &adjustmentRanges[i];
        channelRange_t window;
        const adjustmentConfig_t *config;
        uint8_t slot;
        unsigned auxChannel;
        unsigned switchChannel;
        uint16_t switchUs;
        int delta;

        window.startStep = entry->range_startStep;
        window.endStep = entry->range_endStep;
        if (!IS_RANGE_USABLE(&window) || window.endStep > MAX_MODE_RANGE_STEP) {
            continue;
        }

        slot = entry->adjustmentConfigIndex;
        if (slot >= MAX_SIMULTANEOUS_ADJUSTMENT_COUNT) {
            continue;
        }

        config = configForFunction(entry->adjustmentFunction);
        if (config == NULL || config->mode != ADJUSTMENT_MODE_STEP) {
            continue;
        }

        auxChannel = (unsigned)entry->auxChannelIndex + NON_AUX_CHANNEL_COUNT;
        switchChannel =
            (unsigned)entry->auxSwitchChannelIndex + NON_AUX_CHANNEL_COUNT;
        if (auxChannel >= rc->count || switchChannel >= rc->count) {
            s_slots[slot].busy = false;
            continue;
        }

        if (!rangeActive(rc->channel[auxChannel].data, &window)) {
            s_slots[slot].busy = false;
            continue;
        }

        switchUs = rc->channel[switchChannel].data;
        if (switchUs > ADJUSTMENT_SWITCH_UP_US) {
            delta = config->step;
        } else if (switchUs < ADJUSTMENT_SWITCH_DOWN_US) {
            delta = -config->step;
        } else {
            /* iNav re-arms the slot as soon as the switch returns to centre. */
            s_slots[slot].busy = false;
            continue;
        }

        if (s_slots[slot].busy &&
            (int32_t)(nowUs - s_slots[slot].timeoutAtUs) < 0) {
            continue;
        }

        applyStep(config->adjustmentFunction, delta);

        s_slots[slot].busy = true;
        s_slots[slot].timeoutAtUs = nowUs + ADJUSTMENT_REPEAT_US;
    }
}

void resetAdjustmentStates(void)
{
    for (uint8_t slot = 0; slot < MAX_SIMULTANEOUS_ADJUSTMENT_COUNT; slot++) {
        s_slots[slot].busy = false;
        s_slots[slot].timeoutAtUs = 0U;
    }
}
