/*
 * O2 - iNav servo mixer tests.
 *
 * Covers the accumulate-then-scale model: single-rule identity, two rules on
 * one target, saturation at servoParams[].max, condition gating, the per-rule
 * speed limiter reload, the zero-rate terminator, the factory table and the
 * throttle-index helper.
 */
#include "unity.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "fc/legacy_config.h"
#include "fc/runtime_config.h"
#include "fc/input_table.h"
#include "fake_rx.h"
#include "mixer.h"
#include "pwm/output_slot.h"
#include "sensors/battery.h"

_Static_assert(MAX_SERVO_RULES == 2 * MAX_SUPPORTED_SERVOS,
               "MAX_SERVO_RULES must stay two rules per output");
_Static_assert(MAX_SERVO_RULES == 32, "MAX_SERVO_RULES must stay 32");

#define Q15_HALF    16384
#define Q15_FULL    32767
#define Q16_US(v)   ((q16_t)((v) * 65536L))
#define MILLI_TO_Q16(v) ((int32_t)(((int64_t)(v) * 65536L) / 1000L))

static bool s_testArmed;

bool rcOutputIsArmed(void)
{
    return s_testArmed;
}

void setUp(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    s_testArmed = false;
    /* These fixtures exercise the mixer/output algorithm; pin the slot table to
     * all-servo so the cases do not depend on a TARGET's motor/servo split. */
    for (uint8_t i = 0; i < outputSlotCount(); i++) {
        outputSlotTestSetDomain(i, OUTPUT_DOMAIN_SERVO);
    }

    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    mixerBootSnapshotCapture();
    loadCustomServoMixer();
    mixerSetUsableOutputs(0);
    mixerResetDisarmedMotors();
}

void tearDown(void)
{
}

static servoMixer_t rule(uint8_t target, uint8_t input, int16_t rate,
                         uint8_t speed, int8_t condition)
{
    servoMixer_t entry;

    entry.targetChannel = target;
    entry.inputSource = input;
    entry.rate = rate;
    entry.speed = speed;
    entry.conditionId = condition;
    return entry;
}

static void setServoParam(uint8_t index, int16_t min, int16_t max,
                          int16_t middle, int8_t rate)
{
    servoParams[index].min = min;
    servoParams[index].max = max;
    servoParams[index].middle = middle;
    servoParams[index].rate = rate;
}

static void install(const servoMixer_t *rules, uint8_t count)
{
    servoMixer_t terminator = rule(0, INPUT_STABILIZED_ROLL, 0, 0, -1);

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        const servoMixer_t *entry = i < count ? &rules[i] : &terminator;

        TEST_ASSERT_TRUE(servoMixerSet(i, entry));
    }
    loadCustomServoMixer();
    mixerBootSnapshotCapture();
}

static q15_t stick(uint16_t us, uint16_t centre, uint16_t half)
{
    int32_t delta = (int32_t)us - (int32_t)centre;

    if (delta < -(int32_t)half) {
        delta = -(int32_t)half;
    } else if (delta > (int32_t)half) {
        delta = (int32_t)half;
    }
    return (q15_t)((delta * 32767) / (int32_t)half);
}

/* axis[0..2] carry the +-500 iNav command domain directly (Task C2). */
static int16_t stickCommand(uint16_t us, uint16_t centre, uint16_t half)
{
    int32_t delta = (int32_t)us - (int32_t)centre;

    if (delta < -(int32_t)half) {
        delta = -(int32_t)half;
    } else if (delta > (int32_t)half) {
        delta = (int32_t)half;
    }
    return (int16_t)delta;
}

static void buildFrame(uint16_t rollUs, uint16_t pitchUs, uint16_t throttleUs,
                       uint16_t yawUs, rcChannels_t *rc,
                       controlSetpoint_t *ctl)
{
    memset(rc, 0, sizeof(*rc));
    memset(ctl, 0, sizeof(*ctl));

    rc->count = RC_CHANNEL_COUNT;
    rc->valid = true;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        rc->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    rc->channel[0].data = rollUs;
    rc->channel[1].data = pitchUs;
    rc->channel[3].data = throttleUs;
    rc->channel[2].data = yawUs;

    ctl->valid = true;
    ctl->axesValid = true;
    ctl->axis[0] = stickCommand(rollUs, RC_CHANNEL_CENTER_US, 500);
    ctl->axis[1] = stickCommand(pitchUs, RC_CHANNEL_CENTER_US, 500);
    /* axis[2] already holds iNav's negated yaw command (fc_core.c:392). */
    ctl->axis[2] = (q15_t)-stickCommand(yawUs, RC_CHANNEL_CENTER_US, 500);
    ctl->axis[3] = stick(throttleUs, RC_CHANNEL_MIN_US, 1000);
}

static void applySticks(uint16_t rollUs, uint16_t pitchUs, uint16_t throttleUs,
                        uint16_t yawUs, uint16_t out[], uint8_t count)
{
    rcChannels_t rc;
    controlSetpoint_t ctl;

    buildFrame(rollUs, pitchUs, throttleUs, yawUs, &rc, &ctl);
    mixerApply(&rc, &ctl, out, count, 10000u, true);
}

static void test_single_rule_identity(void)
{
    servoMixer_t rules[1];
    uint16_t out[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1);
    install(rules, 1);

    applySticks(1500, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);

    applySticks(1750, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);

    applySticks(1250, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1250, out[0]);

    applySticks(2000, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);

    applySticks(1000, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
}

static void test_two_rules_on_one_target_sum(void)
{
    servoMixer_t rules[2];
    uint16_t out[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 50, 0, -1);
    rules[1] = rule(0, INPUT_STABILIZED_PITCH, 50, 0, -1);
    install(rules, 2);

    applySticks(1750, 1750, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);

    applySticks(2000, 2000, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
}

static void test_saturation_clamps_to_servo_max(void)
{
    servoMixer_t rules[1];
    uint16_t out[1];

    setServoParam(0, 1000, 2000, 1500, 125);
    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 1000, 0, -1);
    install(rules, 1);

    applySticks(2000, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);

    applySticks(1000, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
}

static void test_condition_false_contributes_zero(void)
{
    servoMixer_t rules[1];
    uint16_t out[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 0, 0);
    install(rules, 1);
    applySticks(1750, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);

    rules[0].conditionId = -1;
    install(rules, 1);
    applySticks(1750, 1500, 1000, 1500, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);
}

static void test_speed_limiter_slope_and_reload(void)
{
    servoMixer_t rules[1];
    rcChannels_t rc;
    controlSetpoint_t ctl;
    uint16_t out[1];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 10, -1);
    install(rules, 1);
    buildFrame(2000, 1500, 1000, 1500, &rc, &ctl);

    /* speed 10 = 100 us/s; 100 ms adds at most 10 us to the limited input. */
    mixerApply(&rc, &ctl, out, 1, 100000u, true);
    TEST_ASSERT_EQUAL_UINT16(1510, out[0]);

    mixerApply(&rc, &ctl, out, 1, 100000u, true);
    TEST_ASSERT_EQUAL_UINT16(1520, out[0]);

    mixerApply(&rc, &ctl, out, 1, 0u, true);
    TEST_ASSERT_EQUAL_UINT16(1520, out[0]);

    loadCustomServoMixer();
    mixerApply(&rc, &ctl, out, 1, 100000u, true);
    TEST_ASSERT_EQUAL_UINT16(1510, out[0]);
}

static void test_zero_rate_outputs_middle(void)
{
    uint16_t out[2];

    setServoParam(0, 1000, 2000, 1400, 100);
    setServoParam(1, 1100, 1900, 1300, 100);
    install(NULL, 0);
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    applySticks(2000, 2000, 2000, 2000, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1400, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1300, out[1]);
}

static void test_default_mixer_table_is_empty(void)
{
    mixerProfilesReset();

    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_AIRPLANE,
                            mixerProfiles[0].mixer_config.platformType);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF,
                            mixerProfiles[0].mixer_config.appliedMixerPreset);
    for (uint8_t profile = 0; profile < MAX_MIXER_PROFILE_COUNT; ++profile) {
        for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
            TEST_ASSERT_EQUAL_INT16(0, mixerProfiles[profile].ServoMixers[i].rate);
            TEST_ASSERT_EQUAL_INT8(-1,
                                   mixerProfiles[profile].ServoMixers[i].conditionId);
        }
    }
}

static void test_throttle_curve_with_explicit_rules(void)
{
    servoMixer_t rules[4] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
        rule(1, INPUT_STABILIZED_PITCH, 100, 0, -1),
        rule(2, INPUT_STABILIZED_THROTTLE, 100, 0, -1),
        rule(3, INPUT_STABILIZED_YAW, 100, 0, -1),
    };
    uint16_t out[5];

    install(rules, 4);
    TEST_ASSERT_EQUAL_UINT8(4, mixerLoadTable());

    TEST_ASSERT_EQUAL_INT16(1000, servoParams[2].min);
    TEST_ASSERT_EQUAL_INT16(2000, servoParams[2].max);
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[2].middle);

    applySticks(1500, 1500, 1000, 1500, out, 5);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);
    applySticks(1500, 1500, 1250, 1500, out, 5);
    TEST_ASSERT_EQUAL_UINT16(1250, out[2]);
    applySticks(1500, 1500, 1500, 1500, out, 5);
    TEST_ASSERT_EQUAL_UINT16(1500, out[2]);
    applySticks(1500, 1500, 1750, 1500, out, 5);
    TEST_ASSERT_EQUAL_UINT16(1750, out[2]);
    applySticks(1500, 1500, 2000, 1500, out, 5);
    TEST_ASSERT_EQUAL_UINT16(2000, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[4]);
}

static void test_effective_rule_count_stops_at_zero_rate(void)
{
    servoMixer_t rules[3];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1);
    rules[1] = rule(1, INPUT_STABILIZED_PITCH, 100, 0, -1);
    rules[2] = rule(2, INPUT_STABILIZED_THROTTLE, 0, 0, -1);
    install(rules, 3);
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(2, servoMixerConfigRuleCount());

    TEST_ASSERT_TRUE(servoMixerSet(3, &rules[1]));
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(2, servoMixerConfigRuleCount());
}

static void test_throttle_index(void)
{
    servoMixer_t rules[2];

    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1);
    install(rules, 1);
    TEST_ASSERT_EQUAL_INT8(-1, rcOutputThrottleIndex());

    rules[0] = rule(5, INPUT_RC_THROTTLE, 100, 0, -1);
    rules[1] = rule(7, INPUT_STABILIZED_THROTTLE, 100, 0, -1);
    install(rules, 2);
    TEST_ASSERT_EQUAL_INT8(5, rcOutputThrottleIndex());

    setUp();
    TEST_ASSERT_EQUAL_INT8(-1, rcOutputThrottleIndex());
}

static void test_rule_get_set_pg_backed(void)
{
    servoMixer_t prefix[4] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
        rule(1, INPUT_STABILIZED_PITCH, 100, 0, -1),
        rule(2, INPUT_STABILIZED_THROTTLE, 100, 0, -1),
        rule(3, INPUT_STABILIZED_YAW, 100, 0, -1),
    };
    servoMixer_t entry;
    servoMixer_t readback;

    install(prefix, 4);
    entry = rule(4, INPUT_RC_CH5, -75, 3, -1);
    TEST_ASSERT_TRUE(servoMixerSet(4, &entry));
    TEST_ASSERT_TRUE(servoMixerGet(4, &readback));
    TEST_ASSERT_EQUAL_UINT8(4, readback.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(INPUT_RC_CH5, readback.inputSource);
    TEST_ASSERT_EQUAL_INT16(-75, readback.rate);
    TEST_ASSERT_EQUAL_UINT8(3, readback.speed);
    TEST_ASSERT_EQUAL_INT8(-1, readback.conditionId);

    /* Config-view write: the active snapshot keeps the boot rules until
     * reboot/snapshot capture. */
    TEST_ASSERT_FALSE(servoMixerTargetHasInput(4, INPUT_RC_CH5));
    TEST_ASSERT_TRUE(mixerActiveServoRuleGet(4, &readback));
    TEST_ASSERT_EQUAL_INT16(0, readback.rate);
    TEST_ASSERT_EQUAL_UINT8(5, servoMixerConfigRuleCount());
    mixerBootSnapshotCapture();
    TEST_ASSERT_TRUE(servoMixerTargetHasInput(4, INPUT_RC_CH5));
    TEST_ASSERT_FALSE(servoMixerTargetHasInput(4, INPUT_RC_CH6));
    TEST_ASSERT_EQUAL_UINT8(5, mixerLoadTable());

    entry.targetChannel = MAX_SUPPORTED_SERVOS;
    TEST_ASSERT_FALSE(servoMixerSet(1, &entry));
    entry.targetChannel = MAX_SUPPORTED_SERVOS - 1;
    TEST_ASSERT_TRUE(servoMixerSet(1, &entry));
    TEST_ASSERT_FALSE(servoMixerSet(MAX_SERVO_RULES, &entry));
    TEST_ASSERT_FALSE(servoMixerGet(MAX_SERVO_RULES, &readback));
    TEST_ASSERT_FALSE(servoMixerGet(0, NULL));
    TEST_ASSERT_FALSE(servoMixerSet(0, NULL));
}

static void test_source_names(void)
{
    TEST_ASSERT_EQUAL_STRING("ROLL", inputSourceName(INPUT_STABILIZED_ROLL));
    TEST_ASSERT_EQUAL_STRING("PITCH", inputSourceName(INPUT_STABILIZED_PITCH));
    TEST_ASSERT_EQUAL_STRING("YAW", inputSourceName(INPUT_STABILIZED_YAW));
    TEST_ASSERT_EQUAL_STRING("THROTTLE",
                             inputSourceName(INPUT_STABILIZED_THROTTLE));
    TEST_ASSERT_EQUAL_STRING("RC_THROTTLE", inputSourceName(INPUT_RC_THROTTLE));
    TEST_ASSERT_EQUAL_STRING("NONE", inputSourceName(200));
}

/*
 * The reported servo/output count is the runtime pool capped at the logical
 * servo ceiling; 0 means "no usable output".
 */
static void test_usable_outputs(void)
{
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(5));
    TEST_ASSERT_EQUAL_UINT8(9, MIXER_USABLE_OUTPUTS(9));
    TEST_ASSERT_EQUAL_UINT8(16, MIXER_USABLE_OUTPUTS(20));
    TEST_ASSERT_EQUAL_UINT8(0, MIXER_USABLE_OUTPUTS(0));

    mixerSetUsableOutputs(7);
    TEST_ASSERT_EQUAL_UINT8(7, MIXER_USABLE_OUTPUTS(5));
    TEST_ASSERT_EQUAL_UINT8(7, MIXER_USABLE_OUTPUTS(0));

    mixerSetUsableOutputs(12);
    TEST_ASSERT_EQUAL_UINT8(12, MIXER_USABLE_OUTPUTS(5));

    mixerSetUsableOutputs(0);
    TEST_ASSERT_EQUAL_UINT8(0, MIXER_USABLE_OUTPUTS(0));
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(5));
}

/*
 * The apply path writes only the requested physical output count, while every
 * logical slot is still mixed through servoParams[].
 */
static void test_apply_writes_only_requested_outputs(void)
{
    servoMixer_t rules[4] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
        rule(1, INPUT_STABILIZED_PITCH, 100, 0, -1),
        rule(2, INPUT_STABILIZED_THROTTLE, 100, 0, -1),
        rule(3, INPUT_STABILIZED_YAW, 100, 0, -1),
    };
    uint16_t out[4];

    install(rules, 4);
    out[0] = 0xAAAA;
    out[1] = 0xAAAA;
    out[2] = 0xAAAA;
    out[3] = 0xAAAA;
    applySticks(2000, 2000, 1000, 2000, out, 3);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);
    TEST_ASSERT_EQUAL_UINT16(0xAAAA, out[3]);
}

static void test_msp_rate_mapping(void)
{
    q16_t rate = 0;

    TEST_ASSERT_EQUAL_INT16(0, mixerRateToWire(0));
    TEST_ASSERT_EQUAL_INT16(100, mixerRateToWire(Q16_US(500)));
    TEST_ASSERT_EQUAL_INT16(200, mixerRateToWire(Q16_US(1000)));
    TEST_ASSERT_EQUAL_INT16(100, mixerRateToWire(Q16_US(-500)));
    TEST_ASSERT_EQUAL_INT16(1000, mixerRateToWire(Q16_US(5000)));
    TEST_ASSERT_EQUAL_INT16(1000, mixerRateToWire(Q16_US(9000)));

    TEST_ASSERT_TRUE(mixerRateFromWire(0, &rate));
    TEST_ASSERT_EQUAL_INT32(0, rate);
    TEST_ASSERT_TRUE(mixerRateFromWire(100, &rate));
    TEST_ASSERT_EQUAL_INT32(Q16_US(500), rate);
    TEST_ASSERT_TRUE(mixerRateFromWire(1000, &rate));
    TEST_ASSERT_EQUAL_INT32(Q16_US(5000), rate);

    TEST_ASSERT_FALSE(mixerRateFromWire(-1, &rate));
    TEST_ASSERT_FALSE(mixerRateFromWire(1001, &rate));
    TEST_ASSERT_FALSE(mixerRateFromWire(100, NULL));
}

static void setMotorMix(uint8_t index, int32_t throttleMilli,
                        int32_t rollMilli, int32_t pitchMilli,
                        int32_t yawMilli)
{
    motorMixer_t entry;

    entry.throttle = MILLI_TO_Q16(throttleMilli);
    entry.roll = MILLI_TO_Q16(rollMilli);
    entry.pitch = MILLI_TO_Q16(pitchMilli);
    entry.yaw = MILLI_TO_Q16(yawMilli);
    TEST_ASSERT_TRUE(motorMixerSet(index, &entry));
    mixerBootSnapshotCapture();
}

static void setStabilizedInputs(int16_t throttle, int16_t roll, int16_t pitch,
                                int16_t yaw)
{
    input[INPUT_STABILIZED_THROTTLE] = throttle;
    input[INPUT_STABILIZED_ROLL] = roll;
    input[INPUT_STABILIZED_PITCH] = pitch;
    input[INPUT_STABILIZED_YAW] = yaw;
}

static void test_motor_mixer_accessors(void)
{
    motorMixer_t in;
    motorMixer_t out;

    TEST_ASSERT_EQUAL_UINT32(16, sizeof(motorMixer_t));
    in.throttle = Q16_US(1);
    in.roll = Q16_US(-1);
    in.pitch = Q16_US(2);
    in.yaw = Q16_US(-2);
    TEST_ASSERT_TRUE(motorMixerSet(3, &in));
    TEST_ASSERT_TRUE(motorMixerGet(3, &out));
    TEST_ASSERT_EQUAL_INT32(in.throttle, out.throttle);
    TEST_ASSERT_EQUAL_INT32(in.roll, out.roll);
    TEST_ASSERT_EQUAL_INT32(in.pitch, out.pitch);
    TEST_ASSERT_EQUAL_INT32(in.yaw, out.yaw);
    TEST_ASSERT_FALSE(motorMixerGet(MAX_SUPPORTED_MOTORS, &out));
    TEST_ASSERT_FALSE(motorMixerSet(MAX_SUPPORTED_MOTORS, &in));
    TEST_ASSERT_FALSE(motorMixerGet(0, NULL));
    TEST_ASSERT_FALSE(motorMixerSet(0, NULL));
}

static void test_mmix_throttle_endpoints(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1459, out[0]);

    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);
}

static void test_mmix_narrowed_window(void)
{
    uint16_t out[2];

    /* rpyMix = +-1000 us, throttleRange = 850 us: mixRangeQ16 > 1.0. */
    setMotorMix(0, 1000, 0, 2000, 0);
    setMotorMix(1, 1000, 0, -2000, 0);
    setStabilizedInputs(0, 0, 500, 0);
    mmixApply(false, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1068, out[1]);
}

static void test_mmix_widened_window_uses_new_throttle_min(void)
{
    uint16_t out[2];

    /* rpyMix = +-250 us, range 500 <= 850: widened branch. */
    setMotorMix(0, 1000, 0, 500, 0);
    setMotorMix(1, 1000, 0, -500, 0);
    setStabilizedInputs(500, 0, 500, 0);
    mmixApply(false, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1588, out[1]);
}

static void test_mmix_zero_throttle_rule_stays_min_command(void)
{
    uint16_t out[1];
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("min_command", 1100, &applied));
    setMotorMix(0, 0, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1100, out[0]);
}

static void test_mmix_corrupt_range_falls_back(void)
{
    uint16_t out[1];

    TEST_ASSERT_TRUE(paramSetFromStorage("max_throttle", 1800));
    TEST_ASSERT_TRUE(paramSetFromStorage("min_command", 1900));
    setMotorMix(0, 1000, 0, 0, 0);

    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);
}

static void test_min_command_equal_max_throttle_rejected(void)
{
    const char *reason = NULL;
    int32_t applied = 0;

    TEST_ASSERT_FALSE(paramSetChecked("min_command", 1850, &applied, &reason));
    TEST_ASSERT_EQUAL_STRING("min_command must be below max_throttle", reason);
    TEST_ASSERT_TRUE(paramGet("min_command", &applied));
    TEST_ASSERT_EQUAL_INT32(1000, applied);
}

static void test_failsafe_keeps_motor_slot_at_min_command(void)
{
    uint16_t motorUs[MAX_SUPPORTED_MOTORS];
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("motor_pwm_rate", 400, &applied));
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_MOTOR);
    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);

    mmixApply(true, motorUs, MAX_SUPPORTED_MOTORS);
    mixerApplyDisarmedOverride(false, motorUs, 1);
    for (uint8_t slot = 0; slot < outputSlotCount(); ++slot) {
        if (outputSlotDomain(slot) == OUTPUT_DOMAIN_MOTOR) {
            TEST_ASSERT_EQUAL_UINT16(1000, motorUs[slot]);
        }
    }
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_SERVO);
}

static void test_motor_disarmed_override_and_cache(void)
{
    uint16_t out[1] = { 1234 };
    uint16_t cached[2] = { 0 };
    uint16_t values[2] = { 1100, 1200 };
    int32_t *slot = motorDisarmedMutable(0);

    TEST_ASSERT_NOT_NULL(slot);
    *slot = 1800;
    mixerApplyDisarmedOverride(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1800, out[0]);

    mixerSetMotorOutputs(out, 1);
    TEST_ASSERT_EQUAL_UINT8(1, mixerGetMotorOutputs(cached, 2));
    TEST_ASSERT_EQUAL_UINT16(1800, cached[0]);

    out[0] = 1234;
    mixerApplyDisarmedOverride(true, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1234, out[0]);
    TEST_ASSERT_EQUAL_INT32(1000, *motorDisarmedMutable(0));

    TEST_ASSERT_NULL(motorDisarmedMutable(MAX_SUPPORTED_MOTORS));

    mixerSetMotorOutputs(values, 2);
    TEST_ASSERT_EQUAL_UINT8(2, mixerGetMotorOutputs(cached, 2));
    TEST_ASSERT_EQUAL_UINT16(1100, cached[0]);
    TEST_ASSERT_EQUAL_UINT16(1200, cached[1]);
    TEST_ASSERT_EQUAL_UINT8(1, mixerGetMotorOutputs(cached, 1));
    TEST_ASSERT_EQUAL_UINT16(1100, cached[0]);
}

static void test_disarmed_motor_slot_zero_then_override(void)
{
    uint16_t motorUs[MAX_SUPPORTED_MOTORS];
    int32_t *slot = motorDisarmedMutable(0);

    TEST_ASSERT_NOT_NULL(slot);
    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, motorUs, MAX_SUPPORTED_MOTORS);
    TEST_ASSERT_TRUE(motorUs[0] > 1000);

    *slot = 1050;
    mixerApplyDisarmedOverride(false, motorUs, 1);
    TEST_ASSERT_EQUAL_UINT16(1050, motorUs[0]);
}

static void test_min_command_reader_is_the_disarmed_throttle_pulse(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("min_command", 1040, &applied));
    TEST_ASSERT_EQUAL_UINT16(1040, mixerMinCommandUs());
    TEST_ASSERT_TRUE(paramSet("min_command", 1000, &applied));
    TEST_ASSERT_EQUAL_UINT16(1000, mixerMinCommandUs());
}

static void setReversibleConfig(int32_t low, int32_t high, int32_t neutral,
                                int32_t deadband)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("min_command", 1000, &applied));
    TEST_ASSERT_TRUE(paramSet("max_throttle", 2000, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_deadband_low", low, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_deadband_high", high, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_neutral", neutral, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_deadband_throttle", deadband, &applied));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)low,
                             reversibleMotorsConfig.deadband_low);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)high,
                             reversibleMotorsConfig.deadband_high);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)neutral,
                             reversibleMotorsConfig.neutral);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)deadband,
                             rcControlsConfig.mid_throttle_deadband);
    featureSet(FEATURE_REVERSIBLE_MOTORS);
    mixerResetDisarmedMotors();
}

static void test_reversible_motor_direction_and_deadband_hold(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 0, 0, 0);
    setReversibleConfig(1450, 1550, 1500, 50);

    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);

    setStabilizedInputs(50, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);

    /* Inside the centre deadband the direction is retained (forward). */
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);

    setStabilizedInputs(-50, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1450, out[0]);

    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);

    /* Backward direction also holds across the deadband. */
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1450, out[0]);

    setStabilizedInputs(50, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);
}

static void test_reversible_output_scaling_uses_deadband_endpoints(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 0, 0, 0);
    /* iNav defaults: thresholds 1450/1550 but output endpoints 1406/1514. */
    setReversibleConfig(1406, 1514, 1460, 50);

    setStabilizedInputs(50, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1514, out[0]);

    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);

    setStabilizedInputs(-50, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1406, out[0]);

    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
}

static void test_reversible_arming_forces_forward_once(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 0, 0, 0);
    setReversibleConfig(1450, 1550, 1500, 50);

    /* Even with full reverse command the arming one-shot starts forward. */
    setStabilizedInputs(-500, 0, 0, 0);
    ENABLE_STATE(SET_REVERSIBLE_MOTORS_FORWARD);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);
    TEST_ASSERT_FALSE(STATE(SET_REVERSIBLE_MOTORS_FORWARD));

    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
}

static void test_reversible_disarmed_neutral_and_direction_retention(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 0, 0, 0);
    setReversibleConfig(1450, 1550, 1500, 50);
    TEST_ASSERT_EQUAL_UINT16(1500, mixerMotorZeroUs());

    mixerApplyDisarmedOverride(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_INT32(1500, *motorDisarmedMutable(0));

    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);

    /* Armed refresh must not reset the reverse direction state. */
    mixerApplyDisarmedOverride(true, out, 1);
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1450, out[0]);
}

static void test_reversible_mixer_scale_is_halved(void)
{
    uint16_t out[1];

    setMotorMix(0, 1000, 1000, 0, 0);
    setReversibleConfig(1450, 1550, 1500, 50);
    setStabilizedInputs(50, 200, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1700, out[0]);
}

static void test_disarmed_neutral_pass_uses_middle_and_min_command(void)
{
    servoMixer_t rules[3];
    uint16_t out[MAX_SUPPORTED_SERVOS];
    uint16_t cached[MAX_SUPPORTED_SERVOS];
    int32_t applied = 0;

    setServoParam(0, 1000, 2000, 1500, 100);
    setServoParam(1, 1000, 2000, 1500, 100);
    setServoParam(2, 1000, 2000, 1500, 100);
    rules[0] = rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1);
    rules[1] = rule(1, INPUT_RC_THROTTLE, 100, 0, -1);
    rules[2] = rule(2, INPUT_STABILIZED_THROTTLE, 100, 0, -1);
    install(rules, 3);

    TEST_ASSERT_TRUE(paramSet("min_command", 1080, &applied));

    mixerApply(NULL, NULL, out, MAX_SUPPORTED_SERVOS, 0, false);

    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1080, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[3]);

    TEST_ASSERT_EQUAL_UINT8(
        MAX_SUPPORTED_SERVOS,
        mixerGetServoOutputs(cached, MAX_SUPPORTED_SERVOS));
    TEST_ASSERT_EQUAL_UINT16(1500, cached[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, cached[1]);
    TEST_ASSERT_EQUAL_UINT16(1080, cached[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, cached[3]);
}

static void test_disarmed_rc_throttle_uses_rc_value(void)
{
    servoMixer_t rules[2];
    uint16_t out[3];
    rcChannels_t rc;
    controlSetpoint_t ctl;
    int32_t applied = 0;

    setServoParam(0, 1000, 2000, 1500, 100);
    setServoParam(1, 1000, 2000, 1500, 100);
    rules[0] = rule(0, INPUT_RC_THROTTLE, 100, 0, -1);
    rules[1] = rule(1, INPUT_STABILIZED_THROTTLE, 100, 0, -1);
    install(rules, 2);
    TEST_ASSERT_TRUE(paramSet("min_command", 1080, &applied));

    buildFrame(1500, 1500, 2000, 1500, &rc, &ctl);
    mixerApply(&rc, &ctl, out, 3, 10000u, false);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1080, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[2]);

    buildFrame(1500, 1500, 1000, 1500, &rc, &ctl);
    mixerApply(&rc, &ctl, out, 3, 10000u, false);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1080, out[1]);
}


static void test_float_bits_to_q16_vectors(void)
{
    TEST_ASSERT_EQUAL_INT32(0, floatBitsToQ16(0x00000000u));
    TEST_ASSERT_EQUAL_INT32(0, floatBitsToQ16(0x80000000u));
    TEST_ASSERT_EQUAL_INT32(65536, floatBitsToQ16(0x3F800000u));
    TEST_ASSERT_EQUAL_INT32(32768, floatBitsToQ16(0x3F000000u));
    TEST_ASSERT_EQUAL_INT32(524288, floatBitsToQ16(0x41000000u));
    TEST_ASSERT_EQUAL_INT32(557056, floatBitsToQ16(0x41080000u));
    TEST_ASSERT_EQUAL_INT32(-32768, floatBitsToQ16(0xBF000000u));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, floatBitsToQ16(0x7FC00000u));
    TEST_ASSERT_EQUAL_INT32(INT32_MAX, floatBitsToQ16(0x7F800000u));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, floatBitsToQ16(0xFF800000u));
}

static void resetThrottleRuntime(void)
{
    featureClear(FEATURE_REVERSIBLE_MOTORS);
    systemConfig.current_battery_profile_index = 0;
    systemConfig.current_mixer_profile_index = 0;
    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    mixerProfiles[1].mixer_config.motorstopOnLow = 0;
    fakeRxReset();
}

static void test_mmix_low_throttle_uses_idle_when_motorstop_off(void)
{
    uint16_t out[2];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    fakeRxSetChannel(RC_CHANNEL_THROTTLE, 900);
    setMotorMix(0, 1000, 0, 0, 0);
    setMotorMix(1, 1000, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);

    mmixApply(false, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1068, out[1]);
    stateFlags = savedState;
    fakeRxReset();
}

static void test_mmix_low_throttle_uses_min_command_when_motorstop_on(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    fakeRxSetChannel(RC_CHANNEL_THROTTLE, 900);
    mixerProfiles[0].mixer_config.motorstopOnLow = 1;
    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);

    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);

    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    mixerBootSnapshotCapture();
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    stateFlags = savedState;
    fakeRxReset();
}

static void test_mmix_airmode_and_fixed_wing_low_throttle_gate(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(500, 0, 0, 0);
    fakeRxSetChannel(RC_CHANNEL_THROTTLE, 900);

    stateFlags = 0;
    ENABLE_STATE(AIRMODE_ACTIVE);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);

    ENABLE_STATE(FIXED_WING_LEGACY);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    stateFlags = 0;
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    mmixApply(true, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);

    fakeRxReset();
    stateFlags = 0;
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);

    stateFlags = savedState;
}

static void test_mmix_throttle_scale_anchors_around_idle(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    setMotorMix(0, 1000, 0, 0, 0);

    batteryProfiles[0].motor.throttleScale = 1.0f;
    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1459, out[0]);
    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);

    batteryProfiles[0].motor.throttleScale = 0.5f;
    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1263, out[0]);
    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1459, out[0]);

    batteryProfiles[0].motor.throttleScale = 0.0f;
    setStabilizedInputs(-500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    stateFlags = savedState;
}

static void test_mmix_reversible_ignores_throttle_scale_and_motorstop(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    fakeRxSetChannel(RC_CHANNEL_THROTTLE, 900);
    setMotorMix(0, 1000, 0, 0, 0);
    setReversibleConfig(1450, 1550, 1500, 50);
    mixerProfiles[0].mixer_config.motorstopOnLow = 1;
    batteryProfiles[0].motor.throttleScale = 0.0f;
    batteryProfiles[0].motor.throttleIdle = 30.0f;

    setStabilizedInputs(500, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);

    setStabilizedInputs(0, 0, 0, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);

    resetThrottleRuntime();
    stateFlags = savedState;
}

static void test_mmix_idle_cache_tracks_profile_and_bit_changes(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    mspLegacyConfigInit();
    setMotorMix(0, 1000, 0, 0, 0);
    setStabilizedInputs(-500, 0, 0, 0);

    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    paramFindIndexReset();

    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);

    batteryProfiles[0].motor.throttleIdle = 20.0f;
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1170, out[0]);

    batteryProfiles[1].motor.throttleIdle = 12.0f;
    batteryProfiles[1].motor.throttleScale = 1.0f;
    systemConfig.current_battery_profile_index = 1;
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1102, out[0]);

    setStabilizedInputs(0, 0, 0, 0);
    batteryProfiles[1].motor.throttleScale = 0.5f;
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1289, out[0]);
    TEST_ASSERT_EQUAL_UINT32(0U, paramFindIndexCount());

    resetThrottleRuntime();
    stateFlags = savedState;
}

static void test_mmix_failsafe_clamps_both_directions_to_min_command(void)
{
    uint16_t out[1];
    uint32_t savedState = stateFlags;

    resetThrottleRuntime();
    stateFlags = 0;
    setMotorMix(0, 1000, 0, 2000, 0);

    setStabilizedInputs(0, 0, -500, 0);
    mmixApply(false, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, out[0]);
    mmixApply(true, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);

    setStabilizedInputs(0, 0, 500, 0);
    mmixApply(true, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1850, out[0]);

    stateFlags = savedState;
}

static void test_no_signal_frame_uses_neutral_defaults(void)
{
    servoMixer_t rules[4] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
        rule(1, INPUT_RC_CH5, 100, 0, -1),
        rule(2, INPUT_RC_THROTTLE, 100, 0, -1),
        rule(3, INPUT_STABILIZED_THROTTLE, 100, 0, -1),
    };
    rcChannels_t rc;
    controlSetpoint_t ctl;
    uint16_t out[4];

    install(rules, 4);
    memset(&rc, 0, sizeof(rc));
    rc.count = RC_CHANNEL_COUNT;
    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;

    mixerApply(&rc, &ctl, out, 4u, 0u, false);

    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[3]);
}

static void test_mixer_active_snapshot_freeze_config_view_and_reboot(void)
{
    servoMixer_t rules[2] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
        rule(1, INPUT_STABILIZED_PITCH, 100, 0, -1),
    };
    servoMixer_t extra = rule(5, INPUT_RC_CH5, 100, 0, -1);
    servoMixer_t readback;
    motorMixer_t motor = { MILLI_TO_Q16(1000), 0, 0, 0 };
    int32_t applied = 0;

    install(rules, 2);
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(2, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());

    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(servoMixerSet(2, &extra));
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    TEST_ASSERT_TRUE(paramSet("motor_direction_inverted", 1, &applied));
    mixerConfigParamsStore();
    mixerProfiles[0].mixer_config.platformType = PLATFORM_MULTIROTOR;

    /* Config view updated; active snapshot unchanged. */
    TEST_ASSERT_TRUE(servoMixerGet(2, &readback));
    TEST_ASSERT_EQUAL_UINT8(5, readback.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(3, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(1, motorMixerConfigRuleCount());
    TEST_ASSERT_TRUE(motorMixerGet(0, &motor));
    TEST_ASSERT_EQUAL_INT32(MILLI_TO_Q16(1000), motor.throttle);
    TEST_ASSERT_EQUAL_INT8(1,
                           mixerProfiles[0].mixer_config.motorDirectionInverted);
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());
    TEST_ASSERT_FALSE(servoMixerTargetHasInput(5, INPUT_RC_CH5));
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());
    TEST_ASSERT_FALSE(mixerActiveMotorDirectionInverted());
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_AIRPLANE, mixerActivePlatformType());
    loadCustomServoMixer();
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());

    /* Reboot/snapshot init applies the config view. */
    mixerBootSnapshotCapture();
    TEST_ASSERT_EQUAL_UINT8(3, mixerLoadTable());
    TEST_ASSERT_TRUE(servoMixerTargetHasInput(5, INPUT_RC_CH5));
    TEST_ASSERT_EQUAL_UINT8(1, motorMixerRuleCount());
    TEST_ASSERT_TRUE(mixerActiveMotorDirectionInverted());
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR, mixerActivePlatformType());
    outputConfigTestSetBootFrozen(false);
}

static void test_mixer_armed_guard_rejects_before_mutation(void)
{
    servoMixer_t rules[1] = {
        rule(0, INPUT_STABILIZED_ROLL, 100, 0, -1),
    };
    servoMixer_t extra = rule(2, INPUT_RC_CH5, 100, 0, -1);
    servoMixer_t readback;
    motorMixer_t motor = { MILLI_TO_Q16(1000), 0, 0, 0 };
    int32_t applied = 0;

    install(rules, 1);
    outputConfigMarkBootFrozen();
    s_testArmed = true;

    TEST_ASSERT_FALSE(servoMixerSet(1, &extra));
    TEST_ASSERT_FALSE(motorMixerSet(0, &motor));
    TEST_ASSERT_TRUE(servoMixerGet(1, &readback));
    TEST_ASSERT_EQUAL_UINT8(0, readback.targetChannel);
    TEST_ASSERT_EQUAL_INT16(0, readback.rate);
    TEST_ASSERT_TRUE(paramSet("motor_direction_inverted", 1, &applied));
    mixerConfigParamsStore();
    TEST_ASSERT_EQUAL_INT8(0,
                           mixerProfiles[0].mixer_config.motorDirectionInverted);
    TEST_ASSERT_EQUAL_UINT8(1, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());

    s_testArmed = false;
    TEST_ASSERT_TRUE(servoMixerSet(1, &extra));
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());
    mixerBootSnapshotCapture();
    TEST_ASSERT_EQUAL_UINT8(2, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(1, motorMixerRuleCount());
    outputConfigTestSetBootFrozen(false);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_single_rule_identity);
    RUN_TEST(test_two_rules_on_one_target_sum);
    RUN_TEST(test_saturation_clamps_to_servo_max);
    RUN_TEST(test_condition_false_contributes_zero);
    RUN_TEST(test_speed_limiter_slope_and_reload);
    RUN_TEST(test_zero_rate_outputs_middle);
    RUN_TEST(test_default_mixer_table_is_empty);
    RUN_TEST(test_throttle_curve_with_explicit_rules);
    RUN_TEST(test_effective_rule_count_stops_at_zero_rate);
    RUN_TEST(test_throttle_index);
    RUN_TEST(test_rule_get_set_pg_backed);
    RUN_TEST(test_source_names);
    RUN_TEST(test_usable_outputs);
    RUN_TEST(test_apply_writes_only_requested_outputs);
    RUN_TEST(test_msp_rate_mapping);
    RUN_TEST(test_motor_mixer_accessors);
    RUN_TEST(test_mmix_throttle_endpoints);
    RUN_TEST(test_float_bits_to_q16_vectors);
    RUN_TEST(test_mmix_narrowed_window);
    RUN_TEST(test_mmix_widened_window_uses_new_throttle_min);
    RUN_TEST(test_mmix_zero_throttle_rule_stays_min_command);
    RUN_TEST(test_mmix_corrupt_range_falls_back);
    RUN_TEST(test_min_command_equal_max_throttle_rejected);
    RUN_TEST(test_failsafe_keeps_motor_slot_at_min_command);
    RUN_TEST(test_motor_disarmed_override_and_cache);
    RUN_TEST(test_disarmed_motor_slot_zero_then_override);
    RUN_TEST(test_min_command_reader_is_the_disarmed_throttle_pulse);
    RUN_TEST(test_reversible_motor_direction_and_deadband_hold);
    RUN_TEST(test_reversible_output_scaling_uses_deadband_endpoints);
    RUN_TEST(test_reversible_arming_forces_forward_once);
    RUN_TEST(test_reversible_disarmed_neutral_and_direction_retention);
    RUN_TEST(test_reversible_mixer_scale_is_halved);
    RUN_TEST(test_disarmed_neutral_pass_uses_middle_and_min_command);
    RUN_TEST(test_disarmed_rc_throttle_uses_rc_value);
    RUN_TEST(test_mmix_low_throttle_uses_idle_when_motorstop_off);
    RUN_TEST(test_mmix_low_throttle_uses_min_command_when_motorstop_on);
    RUN_TEST(test_mmix_airmode_and_fixed_wing_low_throttle_gate);
    RUN_TEST(test_mmix_throttle_scale_anchors_around_idle);
    RUN_TEST(test_mmix_reversible_ignores_throttle_scale_and_motorstop);
    RUN_TEST(test_mmix_idle_cache_tracks_profile_and_bit_changes);
    RUN_TEST(test_mmix_failsafe_clamps_both_directions_to_min_command);
    RUN_TEST(test_no_signal_frame_uses_neutral_defaults);
    RUN_TEST(test_mixer_active_snapshot_freeze_config_view_and_reboot);
    RUN_TEST(test_mixer_armed_guard_rejects_before_mutation);
    return UNITY_END();
}
