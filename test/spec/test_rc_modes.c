/*
 * RC mode activation table host test.
 *
 * The receiver is replaced by a raw snapshot so the 25 us step boundaries are
 * observable without the provider clamping to the RC pulse window.
 *
 * Contract: docs/fc/components/rc-modes.md section 7.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "rx/rx.h"

#include <string.h>

static rcChannels_t s_rx;

/*
 * Production doubles for the modules test_rc_modes does not link:
 * rcControlsConfig and reversibleMotorsConfig (config/pg.c), the ARM authority
 * (rc/rc_output.c) and the receiver throttle floor (rx/rx.c).  rc_modes.c
 * declares each one weak, so these strong definitions win in this executable.
 */
rcControlsConfig_t rcControlsConfig;
reversibleMotorsConfig_t reversibleMotorsConfig;

static bool s_armed;
static uint16_t s_mincheck = 885u;

bool rcOutputIsArmed(void)
{
    return s_armed;
}

uint16_t rxConfigMincheck(void)
{
    return s_mincheck;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rx;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel >= s_rx.count) {
        return 0;
    }
    return s_rx.channel[channel].data;
}

/*
 * Doubles for the two modules test_rc_modes does not link: the control mode
 * and the PID accumulator reset hook.  rc_modes.c declares both weak.
 */
static outputMode_t s_controlMode;
static int s_pidResetCount;

outputMode_t controlGetMode(void)
{
    return s_controlMode;
}

void controlResetPidAccumulators(void)
{
    s_pidResetCount++;
}

/* Double for the sensor bus: AUTO LEVEL TRIM is registered only while a
 * barometer is present (iNav fc_msp_box.c:283-285). */
static bool s_baroPresent = true;

bool sensorBusBaroDetected(void)
{
    return s_baroPresent;
}

static void setAux(uint8_t auxIndex, uint16_t us)
{
    s_rx.channel[NON_AUX_CHANNEL_COUNT + auxIndex].data = us;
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
    s_baroPresent = true;
    featureClearAll();
    stateFlags = AIRPLANE;
    flightModeFlags = 0;
    TEST_ASSERT_TRUE(rcModesInit());
    s_armed = false;
    s_mincheck = 885u;
    s_controlMode = OUTPUT_MODE_STAB;
    s_pidResetCount = 0;
    memset(&rcControlsConfig, 0, sizeof(rcControlsConfig));
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;
    rcControlsConfig.airmodeThrottleThreshold = 1150u;
    featureClearAll();
}

void tearDown(void)
{
}

/*
 * Strict INAV 8.0 activeBoxIds order: the four fixed-wing boxes follow AIR
 * MODE.  They are looked up by permanent id so the test compiles against the
 * table before the enum names exist.
 */
static void test_box_table_order(void)
{
    boxId_e box;

    TEST_ASSERT_EQUAL_UINT8(16, RC_MODES_BOX_COUNT);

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
    TEST_ASSERT_EQUAL_UINT8(36, rcModesBoxPermanentId((boxId_e)10));
    TEST_ASSERT_EQUAL_UINT8(37, rcModesBoxPermanentId((boxId_e)11));
    TEST_ASSERT_EQUAL_UINT8(21, rcModesBoxPermanentId((boxId_e)12));
    TEST_ASSERT_EQUAL_UINT8(54, rcModesBoxPermanentId((boxId_e)13));
    TEST_ASSERT_EQUAL_UINT8(35, rcModesBoxPermanentId(BOXTURNASSIST));
    TEST_ASSERT_EQUAL_UINT8(14, (uint8_t)BOXTURNASSIST);

    TEST_ASSERT_EQUAL_STRING("ARM", rcModesBoxName(BOXARM));
    TEST_ASSERT_EQUAL_STRING("NAV RTH", rcModesBoxName(BOXNAVRTH));
    TEST_ASSERT_EQUAL_STRING("NAV LAUNCH", rcModesBoxName((boxId_e)10));
    TEST_ASSERT_EQUAL_STRING("SERVO AUTOTRIM", rcModesBoxName((boxId_e)11));
    TEST_ASSERT_EQUAL_STRING("AUTO TUNE", rcModesBoxName((boxId_e)12));
    TEST_ASSERT_EQUAL_STRING("AUTO LEVEL TRIM", rcModesBoxName((boxId_e)13));
    TEST_ASSERT_EQUAL_STRING("TURN ASSIST", rcModesBoxName(BOXTURNASSIST));

    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(36, &box));
    TEST_ASSERT_EQUAL_UINT8(10, (uint8_t)box);
    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(37, &box));
    TEST_ASSERT_EQUAL_UINT8(11, (uint8_t)box);
    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(21, &box));
    TEST_ASSERT_EQUAL_UINT8(12, (uint8_t)box);
    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(54, &box));
    TEST_ASSERT_EQUAL_UINT8(13, (uint8_t)box);
    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(35, &box));
    TEST_ASSERT_EQUAL_UINT8(14, (uint8_t)box);

    /* Permanent id 38 belongs to no box in INAV 8.0. */
    TEST_ASSERT_FALSE(rcModesBoxFromPermanentId(38, &box));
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
    TEST_ASSERT_EQUAL_UINT8(MAX_MODE_ACTIVATION_CONDITION_COUNT,
                            rcModesUsedConditionCount());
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

    setCondition(1, BOXHORIZON, 1, 0, 48);
    setAux(1, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(false));

    setAux(0, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(true));

    setAux(1, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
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

/*
 * BOXMANUAL is a pilot override, not a no-op: it must win over ANGLE/HORIZON.
 * iNav keeps NAV above MANUAL (fc_core.c: navigationRequiresAngleMode()), so a
 * valid NAV box still selects OUTPUT_MODE_NAV.
 */
static void test_manual_box_overrides_angle_and_horizon(void)
{
    clearAllConditions();
    setCondition(0, BOXMANUAL, 0, 0, 48);
    setCondition(1, BOXANGLE, 1, 0, 48);
    setCondition(2, BOXHORIZON, 2, 0, 48);
    setAux(0, 1500);
    setAux(1, 1500);
    setAux(2, 1500);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXMANUAL));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXHORIZON));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(false));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));

    setCondition(3, BOXNAVRTH, 3, 0, 48);
    setAux(3, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(false));
}

/*
 * The MSP_STATUS/ACTIVEBOXES bit of a box is its index in the BOXNAMES order,
 * not its permanent id.  INAV packs bit i for activeBoxIds[i] and the
 * Configurator reads it back through the same list, so every one of the 15
 * boxes must map to bit boxId_e.
 */
static void test_box_mask_bit_is_list_index(void)
{
    clearAllConditions();
    for (uint8_t box = 0; box < RC_MODES_BOX_COUNT; box++) {
        setCondition(box, (boxId_e)box, (uint8_t)(box % 12u), 0, 48);
        setAux((uint8_t)(box % 12u), 1500);
    }
    updateActivatedModes();

    TEST_ASSERT_EQUAL_UINT32((1u << RC_MODES_BOX_COUNT) - 1u, rcModesGetBoxMask());
    for (uint8_t box = 0; box < RC_MODES_BOX_COUNT; box++) {
        TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE((boxId_e)box));
    }

    /*
     * The four fixed-wing boxes keep bits 10..13 and TURN ASSIST takes bit 14:
     * appending a box must not renumber an existing one.
     */
    TEST_ASSERT_EQUAL_UINT32(0x3C00u, rcModesGetBoxMask() & 0x3C00u);
    TEST_ASSERT_EQUAL_UINT32(0x4000u, rcModesGetBoxMask() & 0x4000u);
}

/*
 * iNav fc/fc_msp_box.c:185-290: the runtime activeBoxIds[] follows the
 * feature gates.  A clean feature mask keeps all 15 boxes in table order.
 */
static void test_active_box_list_feature_clean_is_the_full_table(void)
{
    for (uint8_t i = 0; i < RC_MODES_BOX_COUNT; i++) {
        boxId_e box;

        TEST_ASSERT_TRUE(rcModesActiveBoxAt(i, &box));
        TEST_ASSERT_EQUAL_UINT8(i, (uint8_t)box);
        TEST_ASSERT_TRUE(rcModesBoxIsActive((boxId_e)i));
    }
    TEST_ASSERT_EQUAL_UINT8(RC_MODES_BOX_COUNT, rcModesActiveBoxCount());
}

/* FEATURE_FW_LAUNCH removes NAV LAUNCH; every later box shifts down one. */
static void test_active_box_list_drops_nav_launch_with_the_feature(void)
{
    boxId_e box;

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH));
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_EQUAL_UINT8(15, rcModesActiveBoxCount());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXNAVLAUNCH));
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(10, &box));
    TEST_ASSERT_EQUAL(BOXSERVOAUTOTRIM, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(11, &box));
    TEST_ASSERT_EQUAL(BOXAUTOTUNE, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(12, &box));
    TEST_ASSERT_EQUAL(BOXAUTOLEVELTRIM, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(13, &box));
    TEST_ASSERT_EQUAL(BOXTURNASSIST, box);
}

/* FEATURE_FW_AUTOTRIM removes SERVO AUTOTRIM. */
static void test_active_box_list_drops_servo_autotrim_with_the_feature(void)
{
    boxId_e box;

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_AUTOTRIM));
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_EQUAL_UINT8(15, rcModesActiveBoxCount());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXSERVOAUTOTRIM));
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(11, &box));
    TEST_ASSERT_EQUAL(BOXAUTOTUNE, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(12, &box));
    TEST_ASSERT_EQUAL(BOXAUTOLEVELTRIM, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(13, &box));
    TEST_ASSERT_EQUAL(BOXTURNASSIST, box);
}

static void test_active_box_list_drops_both_gated_boxes(void)
{
    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH | FEATURE_FW_AUTOTRIM));
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_EQUAL_UINT8(14, rcModesActiveBoxCount());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXNAVLAUNCH));
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXSERVOAUTOTRIM));
}

/*
 * iNav navigation.c:4944-4947: the launch entry is the box OR the feature bit,
 * and only on AIRPLANE.  The box is registered only while the feature is off
 * (fc/fc_msp_box.c:271-274).
 */
static void test_nav_launch_entry_is_box_or_feature_on_airplane_only(void)
{
    clearAllConditions();
    featureClearAll();
    stateFlags = AIRPLANE;
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_FALSE(isNavLaunchEnabled());
    TEST_ASSERT_TRUE(rcModesBoxIsActive(BOXNAVLAUNCH));

    setCondition(0, BOXNAVLAUNCH, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();
    TEST_ASSERT_TRUE(isNavLaunchEnabled());
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXNAVLAUNCH));

    featureSet(FEATURE_FW_LAUNCH);
    rcModesRebuildActiveBoxes();
    TEST_ASSERT_TRUE(isNavLaunchEnabled());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXNAVLAUNCH));

    stateFlags = MULTIROTOR;
    rcModesRebuildActiveBoxes();
    TEST_ASSERT_FALSE(isNavLaunchEnabled());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXNAVLAUNCH));
}

/* sensors(SENSOR_BARO) gates AUTO LEVEL TRIM (iNav fc_msp_box.c:283-285). */
static void test_active_box_list_drops_auto_level_trim_without_a_baro(void)
{
    boxId_e box;

    s_baroPresent = false;
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_EQUAL_UINT8(15, rcModesActiveBoxCount());
    TEST_ASSERT_FALSE(rcModesBoxIsActive(BOXAUTOLEVELTRIM));
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(12, &box));
    TEST_ASSERT_EQUAL(BOXAUTOTUNE, box);
    TEST_ASSERT_TRUE(rcModesActiveBoxAt(13, &box));
    TEST_ASSERT_EQUAL(BOXTURNASSIST, box);

    s_baroPresent = true;
    rcModesRebuildActiveBoxes();

    TEST_ASSERT_EQUAL_UINT8(16, rcModesActiveBoxCount());
    TEST_ASSERT_TRUE(rcModesBoxIsActive(BOXAUTOLEVELTRIM));
}

/* Bit i of the wire mask is the box at active index i, not its dense id. */
static void test_active_box_mask_follows_the_active_index(void)
{
    clearAllConditions();
    setCondition(0, BOXAUTOTUNE, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXAUTOTUNE));
    TEST_ASSERT_EQUAL_UINT32(1u << 12, rcModesGetBoxMask());
    TEST_ASSERT_EQUAL_UINT32(1u << 12, rcModesGetActiveBoxMask());

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH));
    rcModesRebuildActiveBoxes();
    TEST_ASSERT_EQUAL_UINT32(1u << 11, rcModesGetActiveBoxMask());
}

static void test_active_box_mask_drops_an_inactive_box(void)
{
    clearAllConditions();
    setCondition(0, BOXSERVOAUTOTRIM, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL_UINT32(1u << 11, rcModesGetActiveBoxMask());

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_AUTOTRIM));
    rcModesRebuildActiveBoxes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXSERVOAUTOTRIM));
    TEST_ASSERT_EQUAL_UINT32(0, rcModesGetActiveBoxMask());
}

/* iNav fc/fc_msp_box.c:400: BOXFAILSAFE is FLIGHT_MODE(FAILSAFE_MODE), not
 * the pilot box mask. */
static void test_box_mode_mask_owns_failsafe_from_flight_mode(void)
{
    clearAllConditions();
    setCondition(0, BOXFAILSAFE, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    TEST_ASSERT_EQUAL_UINT32(1u << 7, rcModesGetActiveBoxMask());
    TEST_ASSERT_EQUAL_UINT32(0, rcModesPackBoxModeFlags());

    ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
    TEST_ASSERT_EQUAL_UINT32(1u << 7, rcModesPackBoxModeFlags());
    DISABLE_FLIGHT_MODE(FAILSAFE_MODE);

    clearAllConditions();
    setCondition(0, BOXAUTOTUNE, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL_UINT32(1u << 12, rcModesGetActiveBoxMask());
    TEST_ASSERT_EQUAL_UINT32(1u << 12, rcModesPackBoxModeFlags());
}

/*
 * BOXFAILSAFE belongs to the failsafe layer (O4); the derivation must not read
 * it as an attitude request, and on its own it falls through to MANUAL.
 */
static void test_failsafe_box_does_not_select_stab(void)
{
    clearAllConditions();
    setCondition(0, BOXFAILSAFE, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(false));

    setCondition(1, BOXARM, 1, 0, 48);
    setAux(1, 1500);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
}

/* An unused slot with a usable range must not contribute any active box. */
static void test_empty_box_slot_is_inactive(void)
{
    clearAllConditions();
    setCondition(0, (boxId_e)BOXID_NONE, 0, 0, 48);
    setAux(0, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL_UINT32(0, rcModesGetBoxMask());
}

static void test_unusable_range_with_start_above_end(void)
{
    channelRange_t reversed = {32, 16};

    setAux(0, 1500);
    TEST_ASSERT_FALSE(isRangeActive(0, &reversed));

    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 32, 16);
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_EQUAL_UINT32(0, rcModesGetBoxMask());
}

/*
 * An auxiliary index beyond the published channel count is inactive.  The
 * index must not wrap when it is offset by NON_AUX_CHANNEL_COUNT, otherwise
 * aux 255 would alias channel 3 and aux 252 would alias channel 0.
 */
static void test_aux_index_beyond_channel_count(void)
{
    channelRange_t full = {0, 48};

    clearAllConditions();
    setCondition(0, BOXANGLE, 11, 0, 48);
    setAux(11, 1500);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));

    /* Published count 4 + 11 = 15, so channel 15 is out of range. */
    s_rx.count = (uint8_t)(NON_AUX_CHANNEL_COUNT + 11);
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    clearAllConditions();
    setCondition(0, BOXANGLE, UINT8_MAX, 0, 48);
    s_rx.count = RC_CHANNEL_COUNT;
    s_rx.channel[0].data = 1500;
    s_rx.channel[2].data = 1500;
    TEST_ASSERT_FALSE(isRangeActive(UINT8_MAX, &full));
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setCondition(0, BOXANGLE, 252, 0, 48);
    TEST_ASSERT_FALSE(isRangeActive(252, &full));
    updateActivatedModes();
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

/*
 * CHANNEL_VALUE_TO_STEP truncates to the containing step and clamps to
 * [0, 48] like iNav's constrain(): 900 -> 0, 2100 -> 48.
 */
static void test_channel_value_to_step_rounding(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, CHANNEL_VALUE_TO_STEP(900));
    TEST_ASSERT_EQUAL_UINT8(0, CHANNEL_VALUE_TO_STEP(924));
    TEST_ASSERT_EQUAL_UINT8(1, CHANNEL_VALUE_TO_STEP(925));
    TEST_ASSERT_EQUAL_UINT8(47, CHANNEL_VALUE_TO_STEP(2075));
    TEST_ASSERT_EQUAL_UINT8(47, CHANNEL_VALUE_TO_STEP(2099));
    TEST_ASSERT_EQUAL_UINT8(48, CHANNEL_VALUE_TO_STEP(2100));
    TEST_ASSERT_EQUAL_UINT8(0, CHANNEL_VALUE_TO_STEP(0));
    TEST_ASSERT_EQUAL_UINT8(0, CHANNEL_VALUE_TO_STEP(899));
    TEST_ASSERT_EQUAL_UINT8(48, CHANNEL_VALUE_TO_STEP(2101));
}

/*
 * Power-on with the compiled default table: setUp() ran paramInit() and
 * rcModesInit(), so this is exactly what the firmware loads with no stored
 * configuration.  Only ARM is bound and the derivation is MANUAL.
 */
static void test_default_table_is_manual_first(void)
{
    TEST_ASSERT_EQUAL_UINT8(MAX_MODE_ACTIVATION_CONDITION_COUNT,
                            rcModesUsedConditionCount());

    /*
     * The aux index is a channel offset, not a condition slot: setAux() writes
     * s_rx.channel[NON_AUX_CHANNEL_COUNT + aux].data and us[] holds RC_CHANNEL_COUNT(16)
     * entries, so only 0..11 are addressable.  Using
     * MAX_MODE_ACTIVATION_CONDITION_COUNT(40) here would write us[16..43].
     */
    for (uint8_t aux = 0; aux < RC_CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT; aux++) {
        setAux(aux, 2000);
    }
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXHORIZON));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXMANUAL));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));

    setAux(0, 1400);
    updateActivatedModes();
    TEST_ASSERT_EQUAL_UINT32(0, rcModesGetBoxMask());
    TEST_ASSERT_EQUAL(OUTPUT_MODE_MANUAL, rcModesDeriveOutputMode(true));
}

/* NAV wins over ANGLE/HORIZON only with a valid solution. */
static void test_nav_over_angle_only_when_valid(void)
{
    clearAllConditions();
    setCondition(0, BOXNAVRTH, 0, 0, 48);
    setCondition(1, BOXANGLE, 1, 0, 48);
    setCondition(2, BOXHORIZON, 2, 0, 48);
    setAux(0, 1500);
    setAux(1, 1500);
    setAux(2, 1500);
    updateActivatedModes();

    TEST_ASSERT_EQUAL(OUTPUT_MODE_NAV, rcModesDeriveOutputMode(true));
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(false));

    setAux(0, 0);
    updateActivatedModes();
    TEST_ASSERT_EQUAL(BOXID_NONE, rcModesSelectedNavBox());
    TEST_ASSERT_EQUAL(OUTPUT_MODE_STAB, rcModesDeriveOutputMode(true));
}

/*
 * The operator is global but is applied per box: under AND a half-satisfied
 * box stays inactive while a fully satisfied box is active.  Unusable rows are
 * not specified conditions (iNav updateUsedModeActivationConditionFlags).
 */
static void test_operator_is_applied_per_box(void)
{
    clearAllConditions();
    setCondition(0, BOXANGLE, 0, 16, 32);
    setCondition(1, BOXANGLE, 1, 16, 32);
    setCondition(2, BOXHORIZON, 2, 16, 32);
    setCondition(3, BOXHORIZON, 3, 16, 32);
    setCondition(4, BOXANGLE, 4, 0, 0);
    TEST_ASSERT_TRUE(rcModesSetOperator(MODE_OPERATOR_AND));

    setAux(0, 1500);
    setAux(1, 1500);
    setAux(2, 1500);
    setAux(3, 1000);
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXHORIZON));

    TEST_ASSERT_TRUE(rcModesSetOperator(MODE_OPERATOR_OR));
    updateActivatedModes();
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXHORIZON));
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
    TEST_ASSERT_EQUAL_UINT8(MAX_MODE_ACTIVATION_CONDITION_COUNT,
                            rcModesUsedConditionCount());
}

/* Refresh the box mask, then run the airmode derivation on it. */
static void updateAirmode(void)
{
    updateActivatedModes();
    processAirmode();
}

static void test_airmode_airplane_box_sets_and_clears_state(void)
{
    clearAllConditions();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    stateFlags = AIRPLANE;

    setAux(0, 1500);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    setAux(0, 899);
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));
}

/*
 * Airplane uses only the feature-or-box rule: the handling type and the
 * throttle threshold must not influence it.
 */
static void test_airmode_airplane_ignores_handling_and_threshold(void)
{
    clearAllConditions();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    stateFlags = AIRPLANE;
    rcControlsConfig.airmodeHandlingType = AIRMODE_THROTTLE_THRESHOLD;
    rcControlsConfig.airmodeThrottleThreshold = 2000u;
    s_armed = false;
    s_rx.channel[3].data = 1000;

    setAux(0, 1500);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    setAux(0, 899);
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    featureSet(FEATURE_AIRMODE);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));
}

/*
 * fc_main runs processAirmode() before rcModesUpdateActivated(), as iNav
 * fc_core.c:660-662 does, so the first tick after the box moves still sees
 * the previous mask.
 */
static void test_airmode_reads_the_previous_box_mask(void)
{
    clearAllConditions();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    stateFlags = AIRPLANE;
    setAux(0, 1500);

    processAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    rcModesUpdateActivated(&s_rx);
    processAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));
}

static void test_throttle_stick_low_reads_receiver_mincheck(void)
{
    s_mincheck = 1200;
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1150;
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());

    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1250;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());

    /* Canonical yaw at index 2 must not be mistaken for throttle. */
    s_rx.channel[RC_CHANNEL_YAW].data = 800;
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1250;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
}

static void test_reversible_throttle_low_uses_deadband(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("3d_deadband_low", 1450, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_deadband_high", 1550, &applied));
    TEST_ASSERT_EQUAL_UINT16(1450, reversibleMotorsConfig.deadband_low);
    TEST_ASSERT_EQUAL_UINT16(1550, reversibleMotorsConfig.deadband_high);
    featureSet(FEATURE_REVERSIBLE_MOTORS);

    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1500;
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1451;
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1549;
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1450;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1550;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 1000;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
    s_rx.channel[RC_CHANNEL_THROTTLE].data = 2000;
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
}

static void test_airmode_multirotor_threshold_state_machine(void)
{
    clearAllConditions();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    stateFlags = MULTIROTOR;
    rcControlsConfig.airmodeHandlingType = AIRMODE_THROTTLE_THRESHOLD;
    rcControlsConfig.airmodeThrottleThreshold = 1150u;
    setAux(0, 1500);

    s_armed = false;
    s_rx.channel[3].data = 1200;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    s_armed = true;
    s_rx.channel[3].data = 1100;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    /* 800 is clamped to mincheck 885 before the threshold comparison. */
    s_rx.channel[3].data = 800;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    s_rx.channel[3].data = 1200;
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    /* Once active it latches: a lower throttle does not disable it. */
    s_rx.channel[3].data = 1000;
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    s_armed = false;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    s_armed = true;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    s_rx.channel[3].data = 1200;
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    setAux(0, 899);
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    /* The feature bit is the other switch in the same rule. */
    featureSet(FEATURE_AIRMODE);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    featureClearAll();
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));
}

static void test_airmode_multirotor_stick_center_uses_switch(void)
{
    clearAllConditions();
    stateFlags = MULTIROTOR;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;
    rcControlsConfig.airmodeThrottleThreshold = 2000u;
    s_armed = false;
    s_rx.channel[3].data = 1000;

    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    featureSet(FEATURE_AIRMODE);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    featureClearAll();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    setAux(0, 1500);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));

    setAux(0, 899);
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER_ONCE;
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));

    featureSet(FEATURE_AIRMODE);
    updateAirmode();
    TEST_ASSERT_TRUE(STATE(AIRMODE_ACTIVE));
}

static void test_airmode_multirotor_unknown_handling_disables(void)
{
    clearAllConditions();
    setCondition(0, BOXAIRMODE, 0, 0, 48);
    stateFlags = MULTIROTOR;
    rcControlsConfig.airmodeHandlingType = 3u;
    s_armed = true;
    s_rx.channel[3].data = 2000;
    featureSet(FEATURE_AIRMODE);

    setAux(0, 1500);
    updateAirmode();
    TEST_ASSERT_FALSE(STATE(AIRMODE_ACTIVE));
}

static void setAntiWindupInputs(uint16_t throttle, uint16_t roll,
                                uint16_t pitch)
{
    s_rx.channel[3].data = throttle;
    s_rx.channel[0].data = roll;
    s_rx.channel[1].data = pitch;
}

static void test_antiwindup_stick_center_matrix(void)
{
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = true;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;

    /* Low throttle, airmode active, sticks centred: freeze the I term. */
    setAntiWindupInputs(800, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(0, s_pidResetCount);

    /* Deflected sticks clear the state without resetting. */
    setAntiWindupInputs(800, 1525, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(0, s_pidResetCount);

    /* Low throttle without airmode resets the accumulators. */
    stateFlags &= ~AIRMODE_ACTIVE;
    setAntiWindupInputs(800, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);

    /* High throttle only clears the state. */
    stateFlags |= AIRMODE_ACTIVE;
    setAntiWindupInputs(1200, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);
}

static void test_antiwindup_centered_deadband_bounds(void)
{
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = true;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;

    /* 1500 +- 25 is exclusive: 1476 and 1524 are inside. */
    setAntiWindupInputs(800, 1524, 1476);
    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));

    setAntiWindupInputs(800, 1525, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));

    setAntiWindupInputs(800, 1500, 1475);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
}

static void test_antiwindup_stick_center_once_latch(void)
{
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = true;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER_ONCE;

    setAntiWindupInputs(800, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP_DEACTIVATED));

    /* Centred sticks at high throttle do not set the latch. */
    setAntiWindupInputs(1200, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP_DEACTIVATED));

    /* Deflected sticks at high throttle do. */
    setAntiWindupInputs(1200, 1600, 1500);
    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP_DEACTIVATED));

    /* The latch blocks re-enabling when the sticks come back to centre. */
    setAntiWindupInputs(800, 1500, 1500);
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP_DEACTIVATED));

    /* Airmode off still resets on low throttle. */
    stateFlags &= ~AIRMODE_ACTIVE;
    s_pidResetCount = 0;
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);

    /* Disarm clears the latch. */
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = false;
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP_DEACTIVATED));
}

static void test_antiwindup_throttle_threshold(void)
{
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = true;
    rcControlsConfig.airmodeHandlingType = AIRMODE_THROTTLE_THRESHOLD;
    setAntiWindupInputs(800, 1600, 1600);

    /* Low throttle with airmode active only clears the state. */
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(0, s_pidResetCount);

    /* Low throttle without airmode resets. */
    stateFlags &= ~AIRMODE_ACTIVE;
    processAntiWindup();
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);

    /* High throttle never resets in this handling type. */
    setAntiWindupInputs(1200, 1600, 1600);
    processAntiWindup();
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);
}

static void test_antiwindup_disarmed_and_manual_reset(void)
{
    stateFlags = MULTIROTOR | AIRMODE_ACTIVE;
    s_armed = true;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;
    setAntiWindupInputs(800, 1500, 1500);

    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));

    /* MANUAL mode clears the state and resets the accumulators. */
    s_controlMode = OUTPUT_MODE_MANUAL;
    s_pidResetCount = 0;
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);

    /* Re-arm, set the state, then disarm. */
    s_controlMode = OUTPUT_MODE_STAB;
    processAntiWindup();
    TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));
    stateFlags |= ANTI_WINDUP_DEACTIVATED;

    s_armed = false;
    s_pidResetCount = 0;
    processAntiWindup();
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
    TEST_ASSERT_FALSE(STATE(ANTI_WINDUP_DEACTIVATED));
    TEST_ASSERT_EQUAL_INT(1, s_pidResetCount);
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
    RUN_TEST(test_manual_box_overrides_angle_and_horizon);
    RUN_TEST(test_box_mask_bit_is_list_index);
    RUN_TEST(test_active_box_list_feature_clean_is_the_full_table);
    RUN_TEST(test_active_box_list_drops_nav_launch_with_the_feature);
    RUN_TEST(test_active_box_list_drops_servo_autotrim_with_the_feature);
    RUN_TEST(test_active_box_list_drops_both_gated_boxes);
    RUN_TEST(test_nav_launch_entry_is_box_or_feature_on_airplane_only);
    RUN_TEST(test_active_box_list_drops_auto_level_trim_without_a_baro);
    RUN_TEST(test_active_box_mask_follows_the_active_index);
    RUN_TEST(test_active_box_mask_drops_an_inactive_box);
    RUN_TEST(test_box_mode_mask_owns_failsafe_from_flight_mode);
    RUN_TEST(test_failsafe_box_does_not_select_stab);
    RUN_TEST(test_empty_box_slot_is_inactive);
    RUN_TEST(test_unusable_range_with_start_above_end);
    RUN_TEST(test_aux_index_beyond_channel_count);
    RUN_TEST(test_channel_value_to_step_rounding);
    RUN_TEST(test_default_table_is_manual_first);
    RUN_TEST(test_nav_over_angle_only_when_valid);
    RUN_TEST(test_operator_is_applied_per_box);
    RUN_TEST(test_condition_clear);
    RUN_TEST(test_airmode_airplane_box_sets_and_clears_state);
    RUN_TEST(test_airmode_airplane_ignores_handling_and_threshold);
    RUN_TEST(test_airmode_reads_the_previous_box_mask);
    RUN_TEST(test_throttle_stick_low_reads_receiver_mincheck);
    RUN_TEST(test_reversible_throttle_low_uses_deadband);
    RUN_TEST(test_airmode_multirotor_threshold_state_machine);
    RUN_TEST(test_airmode_multirotor_stick_center_uses_switch);
    RUN_TEST(test_airmode_multirotor_unknown_handling_disables);
    RUN_TEST(test_antiwindup_stick_center_matrix);
    RUN_TEST(test_antiwindup_centered_deadband_bounds);
    RUN_TEST(test_antiwindup_stick_center_once_latch);
    RUN_TEST(test_antiwindup_throttle_threshold);
    RUN_TEST(test_antiwindup_disarmed_and_manual_reset);
    return UNITY_END();
}
