/*
 * P4 - discrete servo autotrim host test.
 *
 * Drives the real processServoAutotrimDiscrete() against the real mixer, the
 * real box evaluation (rc_modes) and the real storage service backed by the
 * fake NVS.  Assertions observe servoParams[].middle, so the averaging window,
 * the restore path and the disarm-time save are checked end to end.
 *
 * Provenance: iNav 8.0 src/main/flight/servos.c:484-568,
 * :566-580, :663-667 and src/main/fc/fc_core.c:948-957.
 */
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "config/param.h"
#include "config/pg.h"
#include "config/storage.h"
#include "control/control.h"
#include "control/mixer.h"
#include "control/servo_autotrim.h"
#include "fake_clock.h"
#include "fake_storage.h"
#include "fc/hil.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "pwm/output_slot.h"
#include "rc/rc_channels.h"
#include "rx/rx.h"

#define AUTOTRIM_DT_MS   10u
#define AUTOTRIM_SERVOS  MAX_SUPPORTED_SERVOS
/* Entry tick + 201 collecting ticks: 10 ms * 201 > 2000 ms. */
#define AUTOTRIM_COLLECT_CALLS 202u

/*
 * Strong doubles: this executable links neither rc/rc_output.c nor
 * control/control.c, so the two consumers stay observable.
 */
static bool s_armed;
static int s_pidResetCount;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

void controlResetPidAccumulators(void)
{
    s_pidResetCount++;
}

static rcChannels_t s_rx;

static servoMixer_t rule(uint8_t target, uint8_t input, int16_t rate)
{
    servoMixer_t entry;

    entry.targetChannel = target;
    entry.inputSource = input;
    entry.rate = rate;
    entry.speed = 0;
    entry.conditionId = -1;
    return entry;
}

static void install(const servoMixer_t *rules, uint8_t count)
{
    servoMixer_t terminator = rule(0, INPUT_STABILIZED_ROLL, 0);

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        const servoMixer_t *entry = i < count ? &rules[i] : &terminator;

        TEST_ASSERT_TRUE(servoMixerSet(i, entry));
    }
    loadCustomServoMixer();
}

/* Exact Q15 stick for a wanted mixer input unit (+-500). */
static q15_t axisForInput(int16_t units)
{
    return (q15_t)(((int32_t)units * Q15_ONE) / 500);
}

/*
 * One mixer pass with the wanted stabilized inputs; the cached servo pulses
 * become the source the autotrim sees (servos.c:436-459).
 */
static void applyMixer(int16_t roll, int16_t pitch, int16_t yaw)
{
    rcChannels_t rc;
    controlSetpoint_t ctl;
    uint16_t out[AUTOTRIM_SERVOS];

    memset(&rc, 0, sizeof(rc));
    memset(&ctl, 0, sizeof(ctl));
    rc.count = RC_CHANNEL_COUNT;
    rc.valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        rc.us[i] = RC_CHANNEL_CENTER_US;
    }
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = axisForInput(roll);
    ctl.axis[1] = axisForInput(pitch);
    ctl.axis[2] = axisForInput(yaw);
    ctl.axis[3] = 0;

    mixerApply(&rc, &ctl, out, AUTOTRIM_SERVOS, 10000u);
}

static void setAutotrimBox(bool active)
{
    s_rx.us[NON_AUX_CHANNEL_COUNT] = active ? 1500u : 1100u;
    rcModesUpdateActivated(&s_rx);
}

static void clearAllConditions(void)
{
    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t condition = {BOXID_NONE, 0, {0, 0}};

        TEST_ASSERT_TRUE(rcModesSetCondition(i, &condition));
    }
}

static void setCondition(uint8_t index, boxId_e box, uint8_t aux,
                         uint8_t start, uint8_t end)
{
    modeActivationCondition_t condition = {box, aux, {start, end}};

    TEST_ASSERT_TRUE(rcModesSetCondition(index, &condition));
}

static void tick(void)
{
    processServoAutotrimDiscrete(AUTOTRIM_DT_MS);
}

void setUp(void)
{
    for (uint8_t i = 0; i < outputSlotCount(); i++) {
        outputSlotTestSetDomain(i, OUTPUT_DOMAIN_SERVO);
    }
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    TEST_ASSERT_TRUE(storageInit());
    fakeStorageReset();
    fakeClockReset(1000U);
    mixerSetUsableOutputs(0);
    loadCustomServoMixer();
    mixerUpdateStateFlags();
    TEST_ASSERT_TRUE((STATE(AIRPLANE)) != 0);

    TEST_ASSERT_TRUE(rcModesInit());
    clearAllConditions();
    setCondition(0, BOXSERVOAUTOTRIM, 0, 20, 28);

    memset(&s_rx, 0, sizeof(s_rx));
    s_rx.count = RC_CHANNEL_COUNT;
    s_rx.valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        s_rx.us[i] = RC_CHANNEL_CENTER_US;
    }

    s_armed = false;
    s_pidResetCount = 0;
    hilInit();
    servoAutotrimInit();
    setAutotrimBox(false);
}

void tearDown(void)
{
}

/* Box inactive: nothing is collected even while armed. */
static void test_box_inactive_does_not_trim(void)
{
    servoMixer_t rules[1];
    int16_t before;

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    before = servoParams[0].middle;

    s_armed = true;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS + 10u; ++i) {
        applyMixer(100, 0, 0);
        tick();
    }

    TEST_ASSERT_EQUAL_INT16(before, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
}

/* Box active but disarmed: the state machine never leaves IDLE. */
static void test_box_active_disarmed_does_not_trim(void)
{
    servoMixer_t rules[1];
    int16_t before;

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setAutotrimBox(true);
    before = servoParams[0].middle;

    s_armed = false;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS + 10u; ++i) {
        applyMixer(100, 0, 0);
        tick();
    }

    TEST_ASSERT_EQUAL_INT16(before, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
}

/*
 * Armed and active for the 2000 ms window: every target fed by roll, pitch or
 * yaw takes the average of its own post-mix pulses.  The roll pulse switches
 * after three samples so the average is not trivially the last pulse.
 */
static void test_armed_window_averages_post_mix_pulses(void)
{
    servoMixer_t rules[3];
    int32_t rollSum;
    int16_t rollExpected;
    int16_t before;

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    rules[1] = rule(1, INPUT_STABILIZED_PITCH, 100);
    rules[2] = rule(2, INPUT_STABILIZED_YAW, 100);
    install(rules, 3);
    setAutotrimBox(true);
    before = servoParams[3].middle;

    s_armed = true;
    rollSum = 0;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        int16_t roll = i < 3u ? 100 : -100;

        /* middle 1500 + input * rate/100 * travel/500 == 1500 + input. */
        rollSum += 1500 + roll;
        applyMixer(roll, 50, -30);
        tick();
    }
    rollExpected = (int16_t)(rollSum / (int32_t)AUTOTRIM_COLLECT_CALLS);

    TEST_ASSERT_EQUAL_INT16(rollExpected, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);
    TEST_ASSERT_EQUAL_INT16(1550, servoParams[1].middle);
    TEST_ASSERT_EQUAL_INT16(1470, servoParams[2].middle);
    /* A slot no stabilized rule drives keeps its middle. */
    TEST_ASSERT_EQUAL_INT16(before, servoParams[3].middle);
}

/* SAVE_PENDING waits for disarm, saves once, and the blob restores middle. */
static void test_disarm_after_window_saves_once_and_reloads(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setAutotrimBox(true);

    s_armed = true;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        applyMixer(100, 0, 0);
        tick();
    }
    TEST_ASSERT_EQUAL_INT16(1600, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());

    s_armed = false;
    tick();
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    /* DONE: further disarmed ticks never save again. */
    tick();
    tick();
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    servoParams[0].middle = 1500;
    TEST_ASSERT_TRUE(storageLoad());
    TEST_ASSERT_EQUAL_INT16(1600, servoParams[0].middle);
}

/* Deactivating the box while SAVE_PENDING restores the original middles. */
static void test_box_deactivated_while_pending_restores_middles(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setAutotrimBox(true);
    servoParams[0].middle = 1550;

    s_armed = true;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        applyMixer(100, 0, 0);
        tick();
    }
    /* Collected pulse is middle(1550) + 100 * (2000 - 1550) / 500. */
    TEST_ASSERT_EQUAL_INT16(1640, servoParams[0].middle);

    setAutotrimBox(false);
    tick();
    TEST_ASSERT_EQUAL_INT16(1550, servoParams[0].middle);

    s_armed = false;
    tick();
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
}

/* HITL returns before any state change, whatever the box and arm state. */
static void test_hil_active_does_not_change_state(void)
{
    servoMixer_t rules[1];
    int16_t before;

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setAutotrimBox(true);
    before = servoParams[0].middle;

    s_armed = true;
    TEST_ASSERT_TRUE(hilSetActive(true));
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS + 10u; ++i) {
        applyMixer(100, 0, 0);
        tick();
    }
    TEST_ASSERT_EQUAL_INT16(before, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());

    /* Leaving HITL starts a fresh window instead of finishing a hidden one. */
    TEST_ASSERT_FALSE(hilSetActive(false));
    applyMixer(100, 0, 0);
    tick();
    TEST_ASSERT_EQUAL_INT16(before, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_box_inactive_does_not_trim);
    RUN_TEST(test_box_active_disarmed_does_not_trim);
    RUN_TEST(test_armed_window_averages_post_mix_pulses);
    RUN_TEST(test_disarm_after_window_saves_once_and_reloads);
    RUN_TEST(test_box_deactivated_while_pending_restores_middles);
    RUN_TEST(test_hil_active_does_not_change_state);
    return UNITY_END();
}
