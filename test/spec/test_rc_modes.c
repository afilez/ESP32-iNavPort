/*
 * RC mode activation table host test.
 *
 * The receiver is replaced by a raw snapshot so the 25 us step boundaries are
 * observable without the provider clamping to the RC pulse window.
 *
 * Contract: docs/fc/components/rc-modes.md section 7.
 */
#include "unity.h"

#include "config/param.h"
#include "fc/rc_modes.h"
#include "rx/rx.h"

#include <string.h>

static rcChannels_t s_rx;

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel >= s_rx.count) {
        return 0;
    }
    return s_rx.us[channel];
}

static void setAux(uint8_t auxIndex, uint16_t us)
{
    s_rx.us[NON_AUX_CHANNEL_COUNT + auxIndex] = us;
}

static void clearRx(void)
{
    memset(&s_rx, 0, sizeof(s_rx));
    s_rx.count = RC_CHANNEL_COUNT;
    s_rx.valid = true;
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

void setUp(void)
{
    TEST_ASSERT_TRUE(paramInit());
    clearRx();
    TEST_ASSERT_TRUE(rcModesInit());
}

void tearDown(void)
{
}

static void test_box_table_order(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, rcModesBoxPermanentId(BOXARM));
    TEST_ASSERT_EQUAL_UINT8(1, rcModesBoxPermanentId(BOXANGLE));
    TEST_ASSERT_EQUAL_UINT8(2, rcModesBoxPermanentId(BOXHORIZON));
    TEST_ASSERT_EQUAL_UINT8(3, rcModesBoxPermanentId(BOXNAVALTHOLD));
    TEST_ASSERT_EQUAL_UINT8(10, rcModesBoxPermanentId(BOXNAVRTH));
    TEST_ASSERT_EQUAL_UINT8(11, rcModesBoxPermanentId(BOXNAVPOSHOLD));
    TEST_ASSERT_EQUAL_UINT8(12, rcModesBoxPermanentId(BOXMANUAL));
    TEST_ASSERT_EQUAL_UINT8(27, rcModesBoxPermanentId(BOXFAILSAFE));
    TEST_ASSERT_EQUAL_UINT8(28, rcModesBoxPermanentId(BOXNAVWP));
    TEST_ASSERT_EQUAL_UINT8(29, rcModesBoxPermanentId(BOXAIRMODE));
    TEST_ASSERT_EQUAL_UINT8(38, rcModesBoxPermanentId(BOXKILLSWITCH));
    TEST_ASSERT_EQUAL_STRING("ARM", rcModesBoxName(BOXARM));
    TEST_ASSERT_EQUAL_STRING("NAV RTH", rcModesBoxName(BOXNAVRTH));
    TEST_ASSERT_EQUAL_STRING("KILLSWITCH", rcModesBoxName(BOXKILLSWITCH));
}

static void test_default_conditions(void)
{
    modeActivationCondition_t condition;

    TEST_ASSERT_TRUE(rcModesGetCondition(0, &condition));
    TEST_ASSERT_EQUAL(BOXARM, condition.modeId);
    TEST_ASSERT_EQUAL_UINT8(0, condition.auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(24, condition.range.startStep);
    TEST_ASSERT_EQUAL_UINT8(48, condition.range.endStep);

    for (uint8_t slot = 1; slot < MAX_MODE_ACTIVATION_CONDITION_COUNT;
         slot++) {
        TEST_ASSERT_TRUE(rcModesGetCondition(slot, &condition));
        TEST_ASSERT_EQUAL(BOXID_NONE, condition.modeId);
        TEST_ASSERT_EQUAL_UINT8(0, condition.auxChannelIndex);
        TEST_ASSERT_EQUAL_UINT8(0, condition.range.startStep);
        TEST_ASSERT_EQUAL_UINT8(0, condition.range.endStep);
    }
    TEST_ASSERT_EQUAL_UINT8(1, rcModesUsedConditionCount());
}

static void test_range_boundaries(void)
{
    channelRange_t full = {0, 48};
    channelRange_t middle = {16, 32};

    setAux(0, 899);
    TEST_ASSERT_FALSE(isRangeActive(0, &full));
    setAux(0, 900);
    TEST_ASSERT_TRUE(isRangeActive(0, &full));
    setAux(0, 2099);
    TEST_ASSERT_TRUE(isRangeActive(0, &full));
    setAux(0, 2100);
    TEST_ASSERT_FALSE(isRangeActive(0, &full));

    setAux(0, 1299);
    TEST_ASSERT_FALSE(isRangeActive(0, &middle));
    setAux(0, 1300);
    TEST_ASSERT_TRUE(isRangeActive(0, &middle));
    setAux(0, 1699);
    TEST_ASSERT_TRUE(isRangeActive(0, &middle));
    setAux(0, 1700);
    TEST_ASSERT_FALSE(isRangeActive(0, &middle));
}

static void test_unusable_range_and_missing_channel(void)
{
    channelRange_t empty = {16, 16};
    channelRange_t full = {0, 48};

    setAux(0, 1500);
    TEST_ASSERT_FALSE(isRangeActive(0, &empty));

    s_rx.count = NON_AUX_CHANNEL_COUNT;
    TEST_ASSERT_FALSE(isRangeActive(0, &full));
}

static void test_or_and_operators(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 16, 32);
    setCondition(1, BOXANGLE, 1, 16, 32);

    setAux(0, 1500);
    setAux(1, 1000);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    TEST_ASSERT_TRUE(rcModesSetOperator(MODE_OPERATOR_AND));
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(1, 1500);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 1000);
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

static void test_nav_priority(void)
{
    boxId_e selected;

    clearAllConditions();
    setCondition(0, BOXNAVRTH, 0, 0, 48);
    setCondition(1, BOXNAVWP, 1, 0, 48);
    setCondition(2, BOXNAVPOSHOLD, 2, 0, 48);
    setCondition(3, BOXNAVALTHOLD, 3, 0, 48);
    setAux(0, 1500);
    setAux(1, 1500);
    setAux(2, 1500);
    setAux(3, 1500);
    updateActivatedModes();
    selected = rcModesSelectedNavBox();
    TEST_ASSERT_EQUAL(BOXNAVRTH, selected);
    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));

    setAux(0, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(BOXNAVWP, rcModesSelectedNavBox());

    setAux(1, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(BOXNAVPOSHOLD, rcModesSelectedNavBox());

    setAux(2, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(BOXNAVALTHOLD, rcModesSelectedNavBox());
}

static void test_nav_without_valid_solution(void)
{
    clearAllConditions();
    setCondition(0, BOXNAVRTH, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(false));

    setCondition(1, BOXANGLE, 1, 0, 48);
    setAux(1, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(false));
}

static void test_mode_priority(void)
{
    clearAllConditions();
    setCondition(0, BOXNAVRTH, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));

    setCondition(1, BOXKILLSWITCH, 1, 0, 48);
    setAux(1, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));

    setAux(1, 0);
    setAux(0, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));

    setCondition(2, BOXHORIZON, 2, 0, 48);
    setAux(2, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(false));
}

static void test_manual_first_with_only_arm(void)
{
    clearAllConditions();
    setCondition(0, BOXARM, 0, 24, 48);
    setAux(0, 2000);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
}

static void test_manual_first_with_nothing_active(void)
{
    clearAllConditions();
    updateActivatedModes();

    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
}

static void test_angle_selects_stab_with_valid_attitude(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 16, 32);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(false));
}

static void test_nav_box_selects_nav_only_when_valid(void)
{
    clearAllConditions();
    setCondition(0, BOXNAVRTH, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(false));
}

/*
 * Pins the exact iNav comparison on the evaluation path that the flight loop
 * uses: value >= 900 + startStep * 25 and value < 900 + endStep * 25, i.e. the
 * low end is inclusive and the high end is exclusive.
 */
static void test_snapshot_range_boundaries(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 0, 48);

    setAux(0, 899);
    rcModesUpdateActivated(&s_rx);
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 900);
    rcModesUpdateActivated(&s_rx);
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 2099);
    rcModesUpdateActivated(&s_rx);
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 2100);
    rcModesUpdateActivated(&s_rx);
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

static void test_and_operator_with_three_conditions(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 16, 32);
    setCondition(1, BOXANGLE, 1, 16, 32);
    setCondition(2, BOXANGLE, 2, 16, 32);
    TEST_ASSERT_TRUE(rcModesSetOperator(MODE_OPERATOR_AND));

    setAux(0, 1500);
    setAux(1, 1500);
    setAux(2, 1500);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(2, 1000);
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    TEST_ASSERT_TRUE(rcModesSetOperator(MODE_OPERATOR_OR));
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

/*
 * iNav does not collapse overlapping ranges into one winner: every condition
 * for a box is ORed, and several boxes may be active at once.  Priority is a
 * separate step (rcModesSelectedNavBox / rcModesDeriveOutputMode).
 */
static void test_overlapping_ranges_same_box_one_active(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 0, 32);
    setCondition(1, BOXANGLE, 0, 16, 24);

    setAux(0, 1300);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 1600);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(0, 1750);
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

static void test_condition_clear(void)
{
    modeActivationCondition_t condition;

    TEST_ASSERT_TRUE(rcModesClearCondition(0));
    TEST_ASSERT_TRUE(rcModesGetCondition(0, &condition));
    TEST_ASSERT_EQUAL(BOXID_NONE, condition.modeId);
    TEST_ASSERT_EQUAL_UINT8(0, condition.auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(0, condition.range.startStep);
    TEST_ASSERT_EQUAL_UINT8(0, condition.range.endStep);
    TEST_ASSERT_EQUAL_UINT8(0, rcModesUsedConditionCount());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_box_table_order);
    RUN_TEST(test_default_conditions);
    RUN_TEST(test_range_boundaries);
    RUN_TEST(test_unusable_range_and_missing_channel);
    RUN_TEST(test_or_and_operators);
    RUN_TEST(test_nav_priority);
    RUN_TEST(test_nav_without_valid_solution);
    RUN_TEST(test_mode_priority);
    RUN_TEST(test_manual_first_with_only_arm);
    RUN_TEST(test_manual_first_with_nothing_active);
    RUN_TEST(test_angle_selects_stab_with_valid_attitude);
    RUN_TEST(test_nav_box_selects_nav_only_when_valid);
    RUN_TEST(test_snapshot_range_boundaries);
    RUN_TEST(test_and_operator_with_three_conditions);
    RUN_TEST(test_overlapping_ranges_same_box_one_active);
    RUN_TEST(test_condition_clear);
    return UNITY_END();
}
