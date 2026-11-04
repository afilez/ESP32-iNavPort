/*
 * P4 - iNav discrete servo autotrim.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:484-568
 * (processServoAutotrimMode, SERVO_AUTOTRIM_TIMER_MS), servos.c:566-580
 * (restore on deactivation) and servos.c:663-667 (HITL early return and the
 * AIRPLANE gate).  Call order mirrors src/main/fc/fc_core.c:948-957.
 *
 * Pulse source: iNav accumulates servo[target] after the mixer has applied the
 * rule rates, added the midpoint and clamped to min/max (servos.c:436-459).
 * main/control/mixer.c caches exactly that microsecond pulse per logical servo
 * slot in the same mixerApply() pass (mixer.c:243-295), and
 * mixerGetServoOutputs() exposes it without re-running the scaling.  The
 * accumulator therefore sees the quantity iNav sees, indexed by the rule's
 * targetChannel, i.e. the mixer's logical servo index.
 */
#include "control/servo_autotrim.h"

#include "config/storage.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/hil.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "rc/rc_output.h"

#define SERVO_AUTOTRIM_TIMER_MS 2000u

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

static bool autotrimRuleTarget(uint8_t ruleIndex, uint8_t axis,
                               uint8_t *target)
{
    servoMixer_t rule;

    if (!servoMixerGet(ruleIndex, &rule)) {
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
    s_trimState = AUTOTRIM_IDLE;
    s_trimElapsedMs = 0;
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; ++i) {
        s_middleBackup[i] = 0;
        s_middleAccum[i] = 0;
        s_middleAccumCount[i] = 0;
        s_pulses[i] = 0;
    }
}

void processServoAutotrimDiscrete(uint32_t dtMs)
{
    const uint8_t ruleCount = mixerLoadTable();

    /* iNav servos.c:663-667: HITL and non-airplane frames never trim. */
    if (hilIsActive() || !STATE(AIRPLANE)) {
        return;
    }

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
