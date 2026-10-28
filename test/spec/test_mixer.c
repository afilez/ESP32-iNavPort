/*
 * O2 - per-channel free mixer tests.
 *
 * Covers docs/fc/components/o2-mixer.md section 7: every source x channel,
 * both rate signs, the reverse flag, offset, neutral clamp, unset channels,
 * saturation at both ends, the documented default table, all nine outputs
 * independently and extreme values without overflow.
 */
#include "unity.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

#include "mixer.h"
#include "param.h"
#include "target_config.h"

#define Q15_HALF    16384
#define Q15_FULL    32767
#define Q15_NEG_ONE (-32768)
#define Q16_US(v)   ((q16_t)((v) * 65536L))

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
}

void tearDown(void)
{
}

static mixerChannel_t channel(mixerSource_t src, int32_t rateUs,
                              int32_t offsetUs, bool reverse,
                              uint16_t neutral)
{
    mixerChannel_t ch;

    memset(&ch, 0, sizeof(ch));   /* mixerInit copies the struct verbatim; all fields must be defined */
    ch.conditionId = -1;          /* -1 = always active (mixer.c:141 gates on conditionId >= 0) */
    ch.src = src;
    ch.rate = Q16_US(rateUs);
    ch.offset = Q16_US(offsetUs);
    ch.reverse = reverse;
    ch.neutral = neutral;
    return ch;
}

static void manualCtl(controlSetpoint_t *ctl, q15_t roll, q15_t pitch,
                      q15_t yaw, q15_t throttle)
{
    memset(ctl, 0, sizeof(*ctl));
    ctl->axesValid = true;
    ctl->valid = true;
    ctl->axis[0] = roll;
    ctl->axis[1] = pitch;
    ctl->axis[2] = yaw;
    ctl->axis[3] = throttle;
}

static void applyManual(const mixerChannel_t *table, uint8_t count,
                        q15_t roll, q15_t pitch, q15_t yaw, q15_t throttle,
                        uint16_t out[], uint8_t outCount)
{
    controlSetpoint_t ctl;

    mixerInit((mixerChannel_t *)table, count);
    manualCtl(&ctl, roll, pitch, yaw, throttle);
    mixerApply(&ctl, out, outCount);
}

static void test_none_and_zero_rate_are_neutral(void)
{
    mixerChannel_t table[2];
    uint16_t out[2];

    table[0] = channel(MIXER_SRC_NONE, 500, 100, true, 1500);
    table[1] = channel(MIXER_SRC_ROLL, 0, 0, false, 1500);

    applyManual(table, 2, Q15_FULL, Q15_FULL, Q15_FULL, Q15_FULL, out, 2);

    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);
}

static void test_rate_scaling(void)
{
    mixerChannel_t table[2];
    uint16_t out[2];

    table[0] = channel(MIXER_SRC_ROLL, 500, 0, false, 1500);
    table[1] = channel(MIXER_SRC_ROLL, 250, 0, false, 1500);

    applyManual(table, 2, 0, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);

    applyManual(table, 2, Q15_HALF, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1625, out[1]);

    applyManual(table, 2, -Q15_HALF, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1250, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1375, out[1]);

    applyManual(table, 2, Q15_FULL, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1750, out[1]);
}

static void test_offset(void)
{
    mixerChannel_t table[3];
    uint16_t out[3];

    table[0] = channel(MIXER_SRC_ROLL, 0, 100, false, 1500);
    table[1] = channel(MIXER_SRC_ROLL, 0, -100, false, 1500);
    table[2] = channel(MIXER_SRC_ROLL, 500, 50, false, 1500);

    applyManual(table, 3, 0, 0, 0, 0, out, 3);
    TEST_ASSERT_EQUAL_UINT16(1600, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1400, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1550, out[2]);

    applyManual(table, 3, Q15_HALF, 0, 0, 0, out, 3);
    TEST_ASSERT_EQUAL_UINT16(1600, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1400, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1800, out[2]);
}

static void test_reverse(void)
{
    mixerChannel_t table[2];
    uint16_t out[2];

    table[0] = channel(MIXER_SRC_ROLL, 500, 0, true, 1500);
    table[1] = channel(MIXER_SRC_ROLL, -500, 0, false, 1500);

    applyManual(table, 2, Q15_HALF, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1250, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1250, out[1]);

    applyManual(table, 2, -Q15_HALF, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1750, out[1]);

    applyManual(table, 2, Q15_FULL, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[1]);

    applyManual(table, 2, Q15_NEG_ONE, 0, 0, 0, out, 2);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
}

static void test_neutral_clamp(void)
{
    mixerChannel_t table[4];
    uint16_t out[4];

    table[0] = channel(MIXER_SRC_NONE, 500, 100, true, 999);
    table[1] = channel(MIXER_SRC_NONE, 500, 100, true, 2001);
    table[2] = channel(MIXER_SRC_ROLL, 500, 0, false, 999);
    table[3] = channel(MIXER_SRC_ROLL, 500, 0, false, 2001);

    applyManual(table, 4, 0, 0, 0, 0, out, 4);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[3]);
}

static void test_unset_channels_output_neutral(void)
{
    mixerChannel_t table[2];
    uint16_t out[4];

    table[0] = channel(MIXER_SRC_ROLL, 500, 0, false, 1500);
    table[1] = channel(MIXER_SRC_NONE, 0, 0, false, 1700);

    applyManual(table, 2, Q15_HALF, 0, 0, 0, out, 4);
    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1700, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[3]);

    mixerInit(NULL, 0);
    memset(out, 0, sizeof(out));
    mixerApply(NULL, out, 2);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);
}

static void test_saturation_both_ends(void)
{
    mixerChannel_t table[3];
    uint16_t out[3];

    table[0] = channel(MIXER_SRC_ROLL, 500, 0, false, 1500);
    table[1] = channel(MIXER_SRC_PITCH, 500, 1000, false, 1500);
    table[2] = channel(MIXER_SRC_YAW, 500, -1000, false, 1500);

    applyManual(table, 3, Q15_FULL, Q15_FULL, Q15_FULL, 0, out, 3);
    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);

    applyManual(table, 3, Q15_NEG_ONE, Q15_NEG_ONE, Q15_NEG_ONE, 0, out, 3);
    TEST_ASSERT_EQUAL_UINT16(1000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);
}

static void test_every_source_both_rate_signs(void)
{
    static const mixerSource_t sources[] = {
        MIXER_SRC_ROLL, MIXER_SRC_PITCH, MIXER_SRC_YAW, MIXER_SRC_THROTTLE
    };
    static const int32_t rates[] = { 500, -500 };
    mixerChannel_t table[1];
    controlSetpoint_t ctl;
    uint16_t out[1];

    for (size_t s = 0; s < sizeof(sources) / sizeof(sources[0]); ++s) {
        for (size_t r = 0; r < sizeof(rates) / sizeof(rates[0]); ++r) {
            for (int reverse = 0; reverse <= 1; ++reverse) {
                uint16_t expected = (rates[r] > 0) ? 1750 : 1250;

                if (reverse != 0) {
                    expected = (uint16_t)(3000 - expected);
                }

                table[0] = channel(sources[s], rates[r], 0, reverse != 0, 1500);
                mixerInit(table, 1);
                manualCtl(&ctl, 0, 0, 0, 0);
                switch (sources[s]) {
                case MIXER_SRC_ROLL:
                    ctl.axis[0] = Q15_HALF;
                    break;
                case MIXER_SRC_PITCH:
                    ctl.axis[1] = Q15_HALF;
                    break;
                case MIXER_SRC_YAW:
                    ctl.axis[2] = Q15_HALF;
                    break;
                case MIXER_SRC_THROTTLE:
                    ctl.axis[3] = Q15_HALF;
                    break;
                case MIXER_SRC_NONE:
                default:
                    break;
                }
                mixerApply(&ctl, out, 1);
                TEST_ASSERT_EQUAL_UINT16(expected, out[0]);
            }
        }
    }
}

static void test_all_nine_channels_independent(void)
{
    mixerChannel_t table[9];
    uint16_t out[9];

    table[0] = channel(MIXER_SRC_ROLL, 100, 0, false, 1500);
    table[1] = channel(MIXER_SRC_ROLL, -100, 0, false, 1500);
    table[2] = channel(MIXER_SRC_PITCH, 200, 20, false, 1500);
    table[3] = channel(MIXER_SRC_YAW, 300, 0, false, 1600);
    table[4] = channel(MIXER_SRC_THROTTLE, 1000, 0, false, 1000);
    table[5] = channel(MIXER_SRC_ROLL, 50, 0, false, 1100);
    table[6] = channel(MIXER_SRC_PITCH, -400, -10, false, 1900);
    table[7] = channel(MIXER_SRC_YAW, 500, 0, true, 1500);
    table[8] = channel(MIXER_SRC_THROTTLE, 200, 0, false, 1200);

    applyManual(table, 9, Q15_HALF, Q15_HALF, Q15_HALF, Q15_HALF, out, 9);

    TEST_ASSERT_EQUAL_UINT16(1550, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1450, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1620, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1750, out[3]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[4]);
    TEST_ASSERT_EQUAL_UINT16(1125, out[5]);
    TEST_ASSERT_EQUAL_UINT16(1690, out[6]);
    TEST_ASSERT_EQUAL_UINT16(1250, out[7]);
    TEST_ASSERT_EQUAL_UINT16(1300, out[8]);
}

static void test_stab_normalization(void)
{
    mixerChannel_t table[4];
    controlSetpoint_t ctl;
    uint16_t out[4];

    table[0] = channel(MIXER_SRC_ROLL, 500, 0, false, 1500);
    table[1] = channel(MIXER_SRC_PITCH, 500, 0, false, 1500);
    table[2] = channel(MIXER_SRC_YAW, 500, 0, false, 1500);
    table[3] = channel(MIXER_SRC_THROTTLE, 1000, 0, false, 1000);

    mixerInit(table, 4);
    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = false;
    ctl.rollDeg = (q16_t)MIXER_ANGLE_LIMIT_DEG * Q16_ONE / 2;
    ctl.pitchDeg = -((q16_t)MIXER_ANGLE_LIMIT_DEG * Q16_ONE / 2);
    ctl.yawRateDps = (q16_t)MIXER_YAW_RATE_LIMIT_DPS * Q16_ONE / 2;
    ctl.axis[3] = Q15_HALF;

    mixerApply(&ctl, out, 4);

    TEST_ASSERT_EQUAL_UINT16(1750, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1250, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1750, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[3]);
}

static void test_extreme_values_no_overflow(void)
{
    mixerChannel_t table[4];
    controlSetpoint_t ctl;
    uint16_t out[4];

    memset(table, 0, sizeof(table));
    table[0].src = MIXER_SRC_ROLL;
    table[0].rate = INT32_MIN;
    table[0].offset = INT32_MAX;
    table[0].reverse = true;
    table[0].neutral = 0;

    table[1].src = MIXER_SRC_PITCH;
    table[1].rate = INT32_MAX;
    table[1].offset = INT32_MIN;
    table[1].neutral = UINT16_MAX;

    table[2].src = MIXER_SRC_THROTTLE;
    table[2].rate = INT32_MAX;
    table[2].offset = INT32_MAX;
    table[2].neutral = 999;

    table[3].src = MIXER_SRC_NONE;
    table[3].neutral = 0;

    mixerInit(table, 4);
    manualCtl(&ctl, Q15_NEG_ONE, 0, Q15_FULL, Q15_FULL);
    mixerApply(&ctl, out, 4);

    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_TRUE(out[i] >= 1000);
        TEST_ASSERT_TRUE(out[i] <= 2000);
    }

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = false;
    ctl.rollDeg = INT32_MAX;
    ctl.pitchDeg = INT32_MIN;
    ctl.yawRateDps = INT32_MAX;
    ctl.axis[3] = INT16_MIN;

    mixerApply(&ctl, out, 4);
    for (int i = 0; i < 4; ++i) {
        TEST_ASSERT_TRUE(out[i] >= 1000);
        TEST_ASSERT_TRUE(out[i] <= 2000);
    }
}

static void test_c1_default_table(void)
{
    controlSetpoint_t ctl;
    uint16_t out[9];

    mixerInit(NULL, 9);
    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    mixerApply(&ctl, out, 9);

    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[1]);
    TEST_ASSERT_EQUAL_UINT16(1000, out[2]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[3]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[4]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[5]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[6]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[7]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[8]);

    manualCtl(&ctl, Q15_FULL, Q15_FULL, Q15_FULL, Q15_FULL);
    mixerApply(&ctl, out, 9);

    TEST_ASSERT_EQUAL_UINT16(2000, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[1]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[3]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[4]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[5]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[6]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[7]);
    TEST_ASSERT_EQUAL_UINT16(1500, out[8]);
}

static void test_c1_parameter_override(void)
{
    controlSetpoint_t ctl;
    uint16_t out[1];
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("mix_0_src", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(paramSet("mix_0_rate", Q16_US(200), &applied));
    TEST_ASSERT_TRUE(paramSet("mix_0_offset", Q16_US(10), &applied));
    TEST_ASSERT_TRUE(paramSet("mix_0_reverse", 1, &applied));
    TEST_ASSERT_TRUE(paramSet("mix_0_neutral", 1600, &applied));

    mixerInit(NULL, 1);
    manualCtl(&ctl, Q15_HALF, 0, 0, 0);
    mixerApply(&ctl, out, 1);

    TEST_ASSERT_EQUAL_UINT16(1510, out[0]);
}

/*
 * Runtime table API.  The table is loaded from the same C1 parameters that
 * mixerInit(NULL, n) uses, and mixerRuleGet/mixerRuleSet expose one rule to
 * the MSP layer without that layer touching mixer.c.
 */
static void test_table_loads_from_parameters(void)
{
    mixerTable_t table;

    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, mixerLoadTable(&table));
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, table.count);

    TEST_ASSERT_EQUAL(MIXER_SRC_ROLL, table.rules[0].src);
    TEST_ASSERT_EQUAL_INT32(Q16_US(500), table.rules[0].rate);
    TEST_ASSERT_EQUAL_INT32(0, table.rules[0].offset);
    TEST_ASSERT_FALSE(table.rules[0].reverse);
    TEST_ASSERT_EQUAL_UINT16(1500, table.rules[0].neutral);

    TEST_ASSERT_EQUAL(MIXER_SRC_PITCH, table.rules[1].src);
    TEST_ASSERT_EQUAL(MIXER_SRC_THROTTLE, table.rules[2].src);
    TEST_ASSERT_EQUAL_INT32(Q16_US(1000), table.rules[2].rate);
    TEST_ASSERT_EQUAL_UINT16(1000, table.rules[2].neutral);
    TEST_ASSERT_EQUAL(MIXER_SRC_YAW, table.rules[3].src);

    for (uint8_t i = 4; i < MIXER_MAX_CHANNELS; ++i) {
        TEST_ASSERT_EQUAL(MIXER_SRC_NONE, table.rules[i].src);
        TEST_ASSERT_EQUAL_UINT16(MIXER_DEFAULT_NEUTRAL_US,
                                 table.rules[i].neutral);
    }
}

static void test_rule_get_set_roundtrip(void)
{
    mixerRule_t rule;
    mixerRule_t readback;
    controlSetpoint_t ctl;
    uint16_t out[1];
    int32_t value = 0;

    mixerInit(NULL, MIXER_MAX_CHANNELS);
    TEST_ASSERT_TRUE(mixerRuleGet(0, &rule));

    rule.src = MIXER_SRC_YAW;
    rule.rate = Q16_US(-300);
    rule.offset = Q16_US(20);
    rule.reverse = true;
    rule.neutral = 1400;
    TEST_ASSERT_TRUE(mixerRuleSet(0, &rule));

    memset(&readback, 0, sizeof(readback));
    TEST_ASSERT_TRUE(mixerRuleGet(0, &readback));
    TEST_ASSERT_EQUAL(MIXER_SRC_YAW, readback.src);
    TEST_ASSERT_EQUAL_INT32(Q16_US(-300), readback.rate);
    TEST_ASSERT_EQUAL_INT32(Q16_US(20), readback.offset);
    TEST_ASSERT_TRUE(readback.reverse);
    TEST_ASSERT_EQUAL_UINT16(1400, readback.neutral);

    /* The write goes through to C1 so it survives save/reboot. */
    TEST_ASSERT_TRUE(paramGet("mix_0_src", &value));
    TEST_ASSERT_EQUAL_INT32((int32_t)MIXER_SRC_YAW, value);
    TEST_ASSERT_TRUE(paramGet("mix_0_rate", &value));
    TEST_ASSERT_EQUAL_INT32(Q16_US(-300), value);
    TEST_ASSERT_TRUE(paramGet("mix_0_offset", &value));
    TEST_ASSERT_EQUAL_INT32(Q16_US(20), value);
    TEST_ASSERT_TRUE(paramGet("mix_0_reverse", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("mix_0_neutral", &value));
    TEST_ASSERT_EQUAL_INT32(1400, value);

    /* negative rate, reversed, then +offset: 1400 + 150 + 20 */
    manualCtl(&ctl, 0, 0, Q15_HALF, 0);
    mixerApply(&ctl, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1570, out[0]);

    TEST_ASSERT_FALSE(mixerRuleGet(MIXER_MAX_CHANNELS, &readback));
    TEST_ASSERT_FALSE(mixerRuleSet(MIXER_MAX_CHANNELS, &rule));
}

static void test_reload_picks_up_parameter_change(void)
{
    controlSetpoint_t ctl;
    uint16_t out[1];
    int32_t applied = 0;

    mixerInit(NULL, MIXER_MAX_CHANNELS);

    TEST_ASSERT_TRUE(paramSet("mix_0_rate", Q16_US(100), &applied));
    mixerReload();
    manualCtl(&ctl, Q15_FULL, 0, 0, 0);
    mixerApply(&ctl, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1600, out[0]);

    TEST_ASSERT_TRUE(paramSet("mix_0_neutral", 1600, &applied));
    mixerReload();
    manualCtl(&ctl, 0, 0, 0, 0);
    mixerApply(&ctl, out, 1);
    TEST_ASSERT_EQUAL_UINT16(1600, out[0]);
}

static void test_channel_count_and_source_names(void)
{
    TEST_ASSERT_EQUAL_STRING("NONE", mixerSourceName(MIXER_SRC_NONE));
    TEST_ASSERT_EQUAL_STRING("ROLL", mixerSourceName(MIXER_SRC_ROLL));
    TEST_ASSERT_EQUAL_STRING("PITCH", mixerSourceName(MIXER_SRC_PITCH));
    TEST_ASSERT_EQUAL_STRING("YAW", mixerSourceName(MIXER_SRC_YAW));
    TEST_ASSERT_EQUAL_STRING("THROTTLE", mixerSourceName(MIXER_SRC_THROTTLE));
    TEST_ASSERT_EQUAL_STRING("NONE", mixerSourceName((mixerSource_t)99));

    mixerInit(NULL, 5);
    TEST_ASSERT_EQUAL_UINT8(5, mixerGetChannelCount());

    /* More than MIXER_MAX_CHANNELS is clamped, not overflowed. */
    mixerInit(NULL, 20);
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, mixerGetChannelCount());
}

/*
 * MSP wire-rate mapping. iNav's servo mix rate is a percentage in integer
 * units where 100 equals one full 500 us deflection; this mixer stores
 * microseconds in Q16.16. The helper pair is the only place the scale lives.
 */
/*
 * Capability rule (r64): the reported servo/output count is the target's PWM
 * capability, never the nine-rule mixer table. FC_GY87 exposes five outputs;
 * the three 9-PWM targets expose nine. A build without the PWM HAL keeps the
 * legacy nine-slot report.
 */
static void test_usable_outputs_follow_target_capability(void)
{
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(5));
    TEST_ASSERT_EQUAL_UINT8(9, MIXER_USABLE_OUTPUTS(9));
    TEST_ASSERT_EQUAL_UINT8(TARGET_PWM_CHANNELS,
                            MIXER_USABLE_OUTPUTS(TARGET_PWM_CHANNELS));
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, MIXER_USABLE_OUTPUTS(0));
}

/*
 * The runtime pool overrides the build-time declaration; the nine-rule table
 * still caps the reported count because the MSP servo handlers index it.
 */
static void test_usable_outputs_follow_runtime_pool(void)
{
    mixerSetUsableOutputs(0);
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(5));

    mixerSetUsableOutputs(7);
    TEST_ASSERT_EQUAL_UINT8(7, MIXER_USABLE_OUTPUTS(5));
    TEST_ASSERT_EQUAL_UINT8(7, MIXER_USABLE_OUTPUTS(0));

    mixerSetUsableOutputs(12);
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, MIXER_USABLE_OUTPUTS(5));

    mixerSetUsableOutputs(0);
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, MIXER_USABLE_OUTPUTS(0));
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(5));
}

/*
 * Nine rules, five usable outputs: the rule table keeps every configured slot
 * so the MSP mapping stays explicit, while only the usable outputs are
 * installed for driving.
 */
static void test_rule_slots_outlive_usable_outputs(void)
{
    mixerTable_t table;

    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, mixerLoadTable(&table));
    TEST_ASSERT_EQUAL_UINT8(9, table.count);
    TEST_ASSERT_EQUAL_UINT8(5, MIXER_USABLE_OUTPUTS(TARGET_PWM_CHANNELS));

    mixerInit(NULL, MIXER_USABLE_OUTPUTS(TARGET_PWM_CHANNELS));
    TEST_ASSERT_EQUAL_UINT8(5, mixerGetChannelCount());

    /* The tail rules are still readable from the parameter store. */
    TEST_ASSERT_EQUAL_UINT8(MIXER_MAX_CHANNELS, mixerLoadTable(&table));
    TEST_ASSERT_EQUAL(MIXER_SRC_NONE, table.rules[5].src);
    TEST_ASSERT_EQUAL(MIXER_SRC_NONE, table.rules[8].src);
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
    TEST_ASSERT_EQUAL_INT16(1000, mixerRateToWire(Q16_US(-9000)));

    TEST_ASSERT_TRUE(mixerRateFromWire(0, &rate));
    TEST_ASSERT_EQUAL_INT32(0, rate);
    TEST_ASSERT_TRUE(mixerRateFromWire(100, &rate));
    TEST_ASSERT_EQUAL_INT32(Q16_US(500), rate);
    TEST_ASSERT_TRUE(mixerRateFromWire(200, &rate));
    TEST_ASSERT_EQUAL_INT32(Q16_US(1000), rate);
    TEST_ASSERT_TRUE(mixerRateFromWire(1000, &rate));
    TEST_ASSERT_EQUAL_INT32(Q16_US(5000), rate);

    /* The wire range is 0..1000; the sign is the reverse flag's job. */
    TEST_ASSERT_FALSE(mixerRateFromWire(-1, &rate));
    TEST_ASSERT_FALSE(mixerRateFromWire(1001, &rate));
    TEST_ASSERT_FALSE(mixerRateFromWire(100, NULL));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_none_and_zero_rate_are_neutral);
    RUN_TEST(test_rate_scaling);
    RUN_TEST(test_offset);
    RUN_TEST(test_reverse);
    RUN_TEST(test_neutral_clamp);
    RUN_TEST(test_unset_channels_output_neutral);
    RUN_TEST(test_saturation_both_ends);
    RUN_TEST(test_every_source_both_rate_signs);
    RUN_TEST(test_all_nine_channels_independent);
    RUN_TEST(test_stab_normalization);
    RUN_TEST(test_extreme_values_no_overflow);
    RUN_TEST(test_c1_default_table);
    RUN_TEST(test_c1_parameter_override);
    RUN_TEST(test_table_loads_from_parameters);
    RUN_TEST(test_rule_get_set_roundtrip);
    RUN_TEST(test_reload_picks_up_parameter_change);
    RUN_TEST(test_channel_count_and_source_names);
    RUN_TEST(test_usable_outputs_follow_target_capability);
    RUN_TEST(test_usable_outputs_follow_runtime_pool);
    RUN_TEST(test_rule_slots_outlive_usable_outputs);
    RUN_TEST(test_msp_rate_mapping);
    return UNITY_END();
}
