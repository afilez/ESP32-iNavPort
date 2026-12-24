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
#include "config/feature_map.h"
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
#include "nav/nmea.h"
#include "pwm/output_slot.h"
#include "rc/rc_channels.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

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

/*
 * Continuous-variant doubles: this executable does not link the control
 * service, the sensor bus, the attitude service or the GNSS parser.
 */
static controlAutotrimState_t s_autotrimState;
static imuSample_t s_imu;
static bool s_imuValid;
static attitudeSnapshot_t s_attitude;
static gnssFix_t s_fix;
static bool s_fixAvailable;
static outputMode_t s_controlMode;
static int s_reduceCount;
static pidIndex_e s_reduceAxis;
static int16_t s_reduceDelta;

bool controlGetAutotrimState(controlAutotrimState_t *out)
{
    *out = s_autotrimState;
    return s_autotrimState.valid;
}

void controlReducePidAccumulator(pidIndex_e axis, int16_t deltaMixerUnits)
{
    s_reduceCount++;
    s_reduceAxis = axis;
    s_reduceDelta = deltaMixerUnits;
}

bool sensorBusGetImu(imuSample_t *out)
{
    if (!s_imuValid) {
        return false;
    }
    *out = s_imu;
    return true;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    *out = s_attitude;
    return s_attitude.valid;
}

bool gnssGetFix(gnssFix_t *out)
{
    if (out == NULL || !s_fixAvailable) {
        return false;
    }
    *out = s_fix;
    return true;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

outputMode_t controlGetMode(void)
{
    return s_controlMode;
}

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

/* axis[0..2] already are the +-500 iNav command domain (Task C2). */
static q15_t axisForInput(int16_t units)
{
    return (q15_t)units;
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
        rc.channel[i].data = RC_CHANNEL_CENTER_US;
    }
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = axisForInput(roll);
    ctl.axis[1] = axisForInput(pitch);
    /* The yaw axis already holds iNav's negated command (fc_core.c:392). */
    ctl.axis[2] = (q15_t)-axisForInput(yaw);
    ctl.axis[3] = 0;

    mixerApply(&rc, &ctl, out, AUTOTRIM_SERVOS, 10000u, true);
}

static void setAutotrimBox(bool active)
{
    s_rx.channel[NON_AUX_CHANNEL_COUNT].data = active ? 1500u : 1100u;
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
        s_rx.channel[i].data = RC_CHANNEL_CENTER_US;
    }

    s_armed = false;
    s_pidResetCount = 0;
    memset(&s_imu, 0, sizeof(s_imu));
    s_imuValid = true;
    memset(&s_attitude, 0, sizeof(s_attitude));
    s_attitude.valid = true;
    memset(&s_fix, 0, sizeof(s_fix));
    s_fixAvailable = true;
    s_fix.valid = true;
    s_fix.fixType = 3;
    s_fix.satellites = 8;
    s_fix.speedCms = 500;
    memset(&s_autotrimState, 0, sizeof(s_autotrimState));
    s_controlMode = OUTPUT_MODE_STAB;
    s_reduceCount = 0;
    s_reduceAxis = PID_ROLL;
    s_reduceDelta = 0;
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
    /* iNav fc_core.c:392 negates the yaw stick, so the -30 input arrives at
     * INPUT_STABILIZED_YAW as +30 and averages 1530. */
    TEST_ASSERT_EQUAL_INT16(1530, servoParams[2].middle);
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

static void setFwAutotrimFeature(bool on)
{
    uint32_t mask = featureMask();

    mask = on ? (mask | FEATURE_FW_AUTOTRIM) : (mask & ~FEATURE_FW_AUTOTRIM);
    TEST_ASSERT_TRUE(featureApplyMask(mask));
    rcModesRebuildActiveBoxes();
}

static void setContinuousIterm(q16_t roll, q16_t pitch)
{
    s_autotrimState.iterm[PID_ROLL] = roll;
    s_autotrimState.iterm[PID_PITCH] = pitch;
    s_autotrimState.limit[PID_ROLL] = PID_MIXER_FULL_AUTHORITY_Q16;
    s_autotrimState.limit[PID_PITCH] = PID_MIXER_FULL_AUTHORITY_Q16;
    s_autotrimState.valid = true;
}

static void continuousTick(void)
{
    fakeClockAdvanceMs(AUTOTRIM_DT_MS);
    processServoAutotrim(AUTOTRIM_DT_MS);
}

/* New 500 ms window: the cadence compares against platformMillis(). */
static void nextContinuousWindow(void)
{
    fakeClockAdvanceMs(501u);
}

/* FEATURE_FW_AUTOTRIM selects the continuous variant even with the box off. */
static void test_feature_set_selects_the_continuous_variant(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);

    s_armed = true;
    continuousTick();

    /* 5 * (rule rate 100/100) * (servo rate 100/100) = 5 us. */
    TEST_ASSERT_EQUAL_INT16(1505, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(1, s_reduceCount);
    TEST_ASSERT_EQUAL(PID_ROLL, s_reduceAxis);
    TEST_ASSERT_EQUAL_INT16(5, s_reduceDelta);

    s_armed = false;
    continuousTick();
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());
}

/* The continuous step clamps to iNav's 1300..1700 midpoint window. */
static void test_continuous_clamps_at_the_center_bounds(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);

    s_armed = true;
    servoParams[0].middle = 1699;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1700, servoParams[0].middle);

    nextContinuousWindow();
    setContinuousIterm(-10 * Q16_ONE, 0);
    servoParams[0].middle = 1301;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1300, servoParams[0].middle);
}

/* Every continuous gate must block the step. */
static void test_continuous_gates_block_the_step(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_armed = true;

    nextContinuousWindow();
    s_imu.gx = 20000; /* about 1220 dps, above the 15 dps limit */
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_imu.gx = 0;

    nextContinuousWindow();
    s_rx.channel[0].data = 1700;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_rx.channel[0].data = RC_CHANNEL_CENTER_US;

    nextContinuousWindow();
    s_attitude.rollCentideg = 600;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_attitude.rollCentideg = 0;

    nextContinuousWindow();
    s_autotrimState.rateSp[PID_ROLL] = 20 * Q16_ONE;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_autotrimState.rateSp[PID_ROLL] = 0;

    nextContinuousWindow();
    s_fix.valid = false;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_fix.valid = true;

    nextContinuousWindow();
    s_controlMode = OUTPUT_MODE_MANUAL;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    s_controlMode = OUTPUT_MODE_STAB;

    TEST_ASSERT_EQUAL_INT(0, s_reduceCount);
}

/*
 * Continuous autotrim needs iNav's isGPSHeadingValid() state.  Three states:
 * no solution at all, a timed-out solution (gnssGetFix true, valid false), and
 * a recovered valid fix.
 */
static void test_continuous_requires_gps_fix_and_recovers(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_armed = true;

    nextContinuousWindow();
    s_fixAvailable = false;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);

    nextContinuousWindow();
    s_fixAvailable = true;
    s_fix.valid = false;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);

    nextContinuousWindow();
    s_fix.valid = true;
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1505, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(1, s_reduceCount);
}

/* Without the feature the selector never reaches the continuous path. */
static void test_feature_clear_uses_the_discrete_variant(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(false);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_armed = true;

    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        continuousTick();
    }
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, s_reduceCount);
}

/*
 * servo_autotrim_rotation_limit (iNav settings.yaml:1487-1491) owns the
 * straight-flight threshold.
 */
static void test_rotation_limit_parameter_owns_the_gate(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_armed = true;

    /*
     * One gyro LSB is 2000/32768 dps; 3280 is about 200 dps, and one 1 Hz PT1
     * tick at 10 ms passes about 5.9 % of it (about 11.8 dps).
     */
    s_imu.gx = 3280;
    TEST_ASSERT_TRUE(paramSet("servo_autotrim_rotation_limit", 5, NULL));
    servoAutotrimInit();
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);

    TEST_ASSERT_TRUE(paramSet("servo_autotrim_rotation_limit", 15, NULL));
    servoAutotrimInit();
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1505, servoParams[0].middle);
}

static void test_rotation_limit_paramset_updates_without_reinit(void)
{
    servoMixer_t rules[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(true);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_imu.gx = 3280;
    s_armed = true;
    TEST_ASSERT_TRUE(paramSet("servo_autotrim_rotation_limit", 15, NULL));
    servoAutotrimInit();

    paramFindIndexReset();
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1505, servoParams[0].middle);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("servo_autotrim_rotation_limit", 5, NULL));
    servoParams[0].middle = 1500;
    nextContinuousWindow();
    paramFindIndexReset();
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    TEST_ASSERT_TRUE(paramSet("servo_autotrim_rotation_limit", 60, NULL));
    nextContinuousWindow();
    paramFindIndexReset();
    continuousTick();
    TEST_ASSERT_EQUAL_INT16(1505, servoParams[0].middle);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());
}

/*
 * Idle gate: neither FEATURE_FW_AUTOTRIM nor BOXSERVOAUTOTRIM active must not
 * enter either variant, even while armed; activating the box afterwards still
 * runs the discrete window.  iNav servos.c:650-667.
 */
static void test_idle_without_feature_or_box_does_nothing(void)
{
    servoMixer_t rules[1];
    int16_t before;

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100);
    install(rules, 1);
    setFwAutotrimFeature(false);
    setContinuousIterm(10 * Q16_ONE, 0);
    s_armed = true;
    before = servoParams[0].middle;

    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS + 10u; ++i) {
        applyMixer(100, 0, 0);
        continuousTick();
    }

    TEST_ASSERT_EQUAL_INT16(before, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
    TEST_ASSERT_EQUAL_INT(0, s_pidResetCount);
    TEST_ASSERT_EQUAL_INT(0, s_reduceCount);

    setAutotrimBox(true);
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        applyMixer(100, 0, 0);
        continuousTick();
    }
    TEST_ASSERT_EQUAL_INT16(1600, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);

    /*
     * iNav servos.c:566-580: toggling the mode off resets a completed window
     * to IDLE, so turning it back on starts a fresh one.
     */
    s_armed = false;
    continuousTick();
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    setAutotrimBox(false);
    continuousTick();
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    setAutotrimBox(true);
    s_armed = true;
    for (unsigned i = 0; i < AUTOTRIM_COLLECT_CALLS; ++i) {
        applyMixer(-100, 0, 0);
        continuousTick();
    }
    TEST_ASSERT_EQUAL_INT16(1480, servoParams[0].middle);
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
    RUN_TEST(test_feature_set_selects_the_continuous_variant);
    RUN_TEST(test_continuous_clamps_at_the_center_bounds);
    RUN_TEST(test_continuous_gates_block_the_step);
    RUN_TEST(test_continuous_requires_gps_fix_and_recovers);
    RUN_TEST(test_feature_clear_uses_the_discrete_variant);
    RUN_TEST(test_idle_without_feature_or_box_does_nothing);
    RUN_TEST(test_rotation_limit_parameter_owns_the_gate);
    RUN_TEST(test_rotation_limit_paramset_updates_without_reinit);
    return UNITY_END();
}
