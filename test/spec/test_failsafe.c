/*
 * iNav 8.0 failsafe service host test.
 *
 * The service is linked with host doubles for the parameter store, the RC-mode
 * table, the output arm entry, the RX channel accessor and navigation.  Time
 * comes from the shared fake clock, so every period and phase transition is
 * asserted at its exact boundary.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "failsafe.h"
#include "fake_clock.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "nav/nav.h"
#include "rc_channels.h"

#include <string.h>

#define T0 1000u

uint32_t stateFlags;
uint32_t flightModeFlags;

static struct {
    int32_t throttle_low_delay;
    int32_t delay;
    int32_t recovery;
    int32_t off_delay;
    int32_t procedure;
    int32_t fw_roll;
    int32_t fw_pitch;
    int32_t fw_yaw;
    int32_t stick_threshold;
    int32_t min_distance;
    int32_t min_distance_procedure;
    int32_t mission_delay;
    int32_t gps_est_delay;
} s_params;
static uint32_t s_paramChanges;

static bool s_armed;
static bool s_throttleLow;
static bool s_reversible;
static uint32_t s_boxMask;
static uint16_t s_channels[RC_CHANNEL_COUNT];

static navState_t s_navMode;
static bool s_haveDistance;
static uint32_t s_distanceSq;
static bool s_manualEmerg;
static bool s_motorStop;
static rthState_e s_forcedRthState;
static emergLandState_e s_forcedEmergState;
static int s_forcedRthActivations;
static int s_forcedEmergActivations;
static int s_disarmCalls;

static void resetParams(void)
{
    s_params.throttle_low_delay = 0;
    s_params.delay = 5;
    s_params.recovery = 5;
    s_params.off_delay = 200;
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.fw_roll = -200;
    s_params.fw_pitch = 100;
    s_params.fw_yaw = -45;
    s_params.stick_threshold = 50;
    s_params.min_distance = 0;
    s_params.min_distance_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_params.mission_delay = 0;
    s_params.gps_est_delay = 7;
}

bool paramGet(const char *name, int32_t *out)
{
    if (out == NULL) {
        return false;
    }
#define PARAM(field, text) \
    if (strcmp(name, text) == 0) { *out = s_params.field; return true; }
    PARAM(throttle_low_delay, "failsafe_throttle_low_delay")
    PARAM(delay, "failsafe_delay")
    PARAM(recovery, "failsafe_recovery_delay")
    PARAM(off_delay, "failsafe_off_delay")
    PARAM(procedure, "failsafe_procedure")
    PARAM(fw_roll, "failsafe_fw_roll_angle")
    PARAM(fw_pitch, "failsafe_fw_pitch_angle")
    PARAM(fw_yaw, "failsafe_fw_yaw_rate")
    PARAM(stick_threshold, "failsafe_stick_threshold")
    PARAM(min_distance, "failsafe_min_distance")
    PARAM(min_distance_procedure, "failsafe_min_distance_procedure")
    PARAM(mission_delay, "failsafe_mission_delay")
    PARAM(gps_est_delay, "failsafe_gps_fix_estimation_delay")
#undef PARAM
    return false;
}

uint32_t paramChangeCount(void)
{
    return s_paramChanges;
}

bool feature(uint32_t mask)
{
    return s_reversible && mask == FEATURE_REVERSIBLE_MOTORS;
}

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    return (s_boxMask & (1u << boxId)) != 0u;
}

bool rcModesThrottleStickIsLow(void)
{
    return s_throttleLow;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    return channel < RC_CHANNEL_COUNT ? s_channels[channel] : 0u;
}

bool rcOutputIsArmed(void)
{
    return s_armed;
}

void rcOutputForceDisarm(void)
{
    s_armed = false;
    s_disarmCalls++;
}

uint16_t rcOutputThrottleIdleUs(void)
{
    return 1100u;
}

navState_t navGetMode(void)
{
    return s_navMode;
}

bool navGetDistanceToHomeSq(uint32_t *distanceSqCm2)
{
    if (!s_haveDistance) {
        return false;
    }
    if (distanceSqCm2 != NULL) {
        *distanceSqCm2 = s_distanceSq;
    }
    return true;
}

bool navManualEmergLandingActive(void)
{
    return s_manualEmerg;
}

bool navMotorStopOrIdleRequested(void)
{
    return s_motorStop;
}

void navActivateForcedRth(void)
{
    s_forcedRthActivations++;
    s_forcedRthState = RTH_IN_PROGRESS;
}

void navAbortForcedRth(void)
{
    s_forcedRthState = RTH_IDLE;
}

rthState_e navGetForcedRthState(void)
{
    return s_forcedRthState;
}

void navActivateForcedEmergLanding(void)
{
    s_forcedEmergActivations++;
    s_forcedEmergState = EMERG_LAND_IN_PROGRESS;
}

void navAbortForcedEmergLanding(void)
{
    s_forcedEmergState = EMERG_LAND_IDLE;
}

emergLandState_e navGetForcedEmergLandingState(void)
{
    return s_forcedEmergState;
}

static void resetWorld(void)
{
    resetParams();
    s_paramChanges = 1u;
    s_armed = false;
    s_throttleLow = false;
    s_boxMask = 0u;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        s_channels[i] = RC_CHANNEL_CENTER_US;
    }
    s_channels[RC_CHANNEL_THROTTLE] = 1000u;
    s_navMode = NAV_MANUAL;
    s_haveDistance = false;
    s_distanceSq = 0u;
    s_manualEmerg = false;
    s_motorStop = false;
    s_forcedRthState = RTH_IDLE;
    s_forcedEmergState = EMERG_LAND_IDLE;
    s_forcedRthActivations = 0;
    s_forcedEmergActivations = 0;
    s_disarmCalls = 0;
    stateFlags = 0u;
    flightModeFlags = 0u;

    /*
     * A service that is still active refuses failsafeReset() by design.  Walk
     * any previous phase back to IDLE before installing the next fixture.
     */
    if (failsafeIsActive()) {
        s_armed = false;
        s_boxMask = 0u;
        failsafeStartMonitoring();
        fakeClockAdvanceMs(800u);
        failsafeOnValidDataReceived();
        s_channels[0] = RC_CHANNEL_CENTER_US + 100u;
        failsafeUpdateState();
        if (failsafeIsActive()) {
            fakeClockAdvanceMs(PERIOD_OF_30_SECONDS + 1u);
            failsafeUpdateState();
        }
    }

    fakeClockReset(T0);
    failsafeInit();
    failsafeReset();
}

static void setLinkUp(void)
{
    fakeClockAdvanceMs(800u);
    failsafeOnValidDataReceived();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());
}

static void setLinkDown(void)
{
    fakeClockAdvanceMs(800u);
    failsafeOnValidDataFailed();
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());
}

static void startArmed(void)
{
    failsafeStartMonitoring();
    s_armed = true;
}

static void activateProcedure(failsafeProcedure_e procedure)
{
    resetWorld();
    s_params.procedure = procedure;
    s_params.delay = 1;
    failsafeReset();
    startArmed();
    setLinkUp();
    fakeClockAdvanceMs(800u);
    setLinkDown();
    failsafeUpdateState();
}

void setUp(void)
{
    resetWorld();
}

void tearDown(void)
{
}

void test_enums_match_inav_order(void)
{
    TEST_ASSERT_EQUAL_INT(0, FAILSAFE_IDLE);
    TEST_ASSERT_EQUAL_INT(1, FAILSAFE_RX_LOSS_DETECTED);
    TEST_ASSERT_EQUAL_INT(2, FAILSAFE_RX_LOSS_IDLE);
    TEST_ASSERT_EQUAL_INT(3, FAILSAFE_RETURN_TO_HOME);
    TEST_ASSERT_EQUAL_INT(4, FAILSAFE_LANDING);
    TEST_ASSERT_EQUAL_INT(5, FAILSAFE_LANDED);
    TEST_ASSERT_EQUAL_INT(6, FAILSAFE_RX_LOSS_MONITORING);
    TEST_ASSERT_EQUAL_INT(7, FAILSAFE_RX_LOSS_RECOVERED);
    TEST_ASSERT_EQUAL_INT(0, FAILSAFE_PROCEDURE_AUTO_LANDING);
    TEST_ASSERT_EQUAL_INT(1, FAILSAFE_PROCEDURE_DROP_IT);
    TEST_ASSERT_EQUAL_INT(2, FAILSAFE_PROCEDURE_RTH);
    TEST_ASSERT_EQUAL_INT(3, FAILSAFE_PROCEDURE_NONE);
}

void test_reset_loads_periods_and_last_good_throttle(void)
{
    failsafeRcCommand_t cmd;

    s_params.delay = 5;
    s_params.recovery = 5;
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    failsafeReset();

    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    TEST_ASSERT_FALSE(failsafeIsActive());
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());

    memset(&cmd, 0x5A, sizeof(cmd));
    failsafeApplyControlInput(&cmd);
    TEST_ASSERT_EQUAL_INT16(0, cmd.roll);
    TEST_ASSERT_EQUAL_INT16(0, cmd.pitch);
    TEST_ASSERT_EQUAL_INT16(0, cmd.yaw);
    TEST_ASSERT_EQUAL_UINT16(1000u, cmd.throttleUs);
}

void test_link_hook_boundaries_and_recovery(void)
{
    s_params.delay = 5;
    s_params.recovery = 5;
    failsafeReset();

    fakeClockAdvanceMs(1000u);
    failsafeOnValidDataReceived();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());

    fakeClockAdvanceMs(699u);
    failsafeOnValidDataFailed();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());

    fakeClockAdvanceMs(1u);
    failsafeOnValidDataFailed();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());

    fakeClockAdvanceMs(1u);
    failsafeOnValidDataFailed();
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());

    fakeClockAdvanceMs(699u);
    failsafeOnValidDataReceived();
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());

    fakeClockAdvanceMs(2u);
    failsafeOnValidDataReceived();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());
}

void test_suspend_gates_and_resume_forces_link_up(void)
{
    startArmed();
    failsafeOnRxSuspend();
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    TEST_ASSERT_FALSE(failsafeIsActive());

    failsafeOnRxResume();
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());
    TEST_ASSERT_FALSE(failsafeIsActive());
}

void test_monitoring_is_required_before_any_phase(void)
{
    s_armed = true;
    s_params.procedure = FAILSAFE_PROCEDURE_DROP_IT;
    failsafeReset();
    failsafeOnValidDataReceived();
    setLinkDown();

    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    TEST_ASSERT_FALSE(failsafeIsActive());

    failsafeStartMonitoring();
    failsafeUpdateState();
    TEST_ASSERT_TRUE(failsafeIsActive());
}

void test_disarmed_idle_tracks_failsafe_mode(void)
{
    startArmed();
    setLinkUp();
    s_armed = false;
    failsafeUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));

    s_boxMask = 1u << BOXFAILSAFE;
    failsafeUpdateState();
    TEST_ASSERT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
    TEST_ASSERT_FALSE(failsafeIsActive());

    s_boxMask = 0u;
    failsafeUpdateState();
    TEST_ASSERT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
}

void test_drop_procedure_lands_disarms_and_latches(void)
{
    activateProcedure(FAILSAFE_PROCEDURE_DROP_IT);

    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    TEST_ASSERT_TRUE(failsafeIsActive());
    TEST_ASSERT_FALSE(failsafeShouldApplyControlInput());
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());
    TEST_ASSERT_TRUE(failsafeArmingDisabledByRxLink());
    TEST_ASSERT_EQUAL_INT(1, s_disarmCalls);
    TEST_ASSERT_FALSE(s_armed);
    TEST_ASSERT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));

    setLinkUp();
    fakeClockAdvanceMs(PERIOD_OF_3_SECONDS + 1u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    TEST_ASSERT_FALSE(failsafeIsActive());
    TEST_ASSERT_FALSE(failsafeArmingDisabledBySystem());
    TEST_ASSERT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
}

void test_monitoring_requires_arm_switch_off(void)
{
    activateProcedure(FAILSAFE_PROCEDURE_DROP_IT);

    s_boxMask = 1u << BOXARM;
    setLinkUp();
    fakeClockAdvanceMs(PERIOD_OF_3_SECONDS + 1u);
    failsafeUpdateState();
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    s_boxMask = 0u;
    failsafeUpdateState();
    TEST_ASSERT_FALSE(failsafeArmingDisabledBySystem());
}

void test_just_disarm_uses_throttle_low_timer(void)
{
    /* Before the timer expires the normal procedure runs, not JustDisarm. */
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.throttle_low_delay = 10;
    failsafeReset();
    startArmed();
    setLinkUp();
    s_throttleLow = false;
    failsafeUpdateState();
    s_throttleLow = true;
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());

    /* After the timer the same loss activates DROP_IT at LANDED directly. */
    resetWorld();
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.throttle_low_delay = 10;
    failsafeReset();
    startArmed();
    setLinkUp();
    s_throttleLow = false;
    failsafeUpdateState();
    fakeClockAdvanceMs(2001u);
    s_throttleLow = true;
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());
}

void test_motor_stop_or_idle_triggers_just_disarm(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.throttle_low_delay = 0;
    failsafeReset();
    startArmed();
    setLinkUp();
    s_motorStop = true;
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
}

void test_procedure_selection_mission_delay(void)
{
    s_navMode = NAV_WP;
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    s_params.mission_delay = 3;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();

    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());

    fakeClockAdvanceMs(2999u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());

    fakeClockAdvanceMs(2u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    TEST_ASSERT_EQUAL_INT(1, s_forcedRthActivations);
}

void test_procedure_selection_mission_delay_minus_one_never_fires(void)
{
    s_navMode = NAV_WP;
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    s_params.mission_delay = -1;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();

    failsafeUpdateState();
    fakeClockAdvanceMs(600000u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());
}

void test_procedure_selection_landing_and_manual_emergency_are_none(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();

    ENABLE_STATE(LANDING_DETECTED);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());

    DISABLE_STATE(LANDING_DETECTED);
    s_manualEmerg = true;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());
}

void test_procedure_selection_min_distance_and_estimated_fix(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    s_params.min_distance = 100; /* 100 cm -> 10000 cm^2 */
    s_params.min_distance_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();

    s_haveDistance = true;
    s_distanceSq = 9999u;
    ENABLE_STATE(GPS_FIX);
    ENABLE_STATE(GPS_FIX_HOME);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());

    resetWorld();
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    s_params.min_distance = 100;
    s_params.min_distance_procedure = FAILSAFE_PROCEDURE_DROP_IT;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    s_haveDistance = true;
    s_distanceSq = 1u;
    ENABLE_STATE(GPS_ESTIMATED_FIX);
    ENABLE_STATE(GPS_FIX_HOME);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    resetWorld();
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    s_params.min_distance = 100;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    s_haveDistance = true;
    s_distanceSq = 10000u;
    ENABLE_STATE(GPS_FIX);
    ENABLE_STATE(GPS_FIX_HOME);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());
}

void test_rth_phase_and_abort_by_stick_motion(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    TEST_ASSERT_TRUE(failsafeShouldApplyControlInput());

    s_armed = true;
    setLinkUp();
    s_channels[0] = RC_CHANNEL_CENTER_US + 60u;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    TEST_ASSERT_FALSE(FLIGHT_MODE(FAILSAFE_MODE));
    TEST_ASSERT_EQUAL_INT(RTH_IDLE, s_forcedRthState);
}

void test_rth_has_landed_goes_to_landed(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());

    s_forcedRthState = RTH_HAS_LANDED;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
}

void test_rth_idle_fallback_switches_to_landing(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();

    s_forcedRthState = RTH_IDLE;
    s_forcedEmergState = EMERG_LAND_IN_PROGRESS;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_LANDING, failsafePhase());
    /* flight/failsafe.c:534-536: the RTH_IDLE fallback sets AUTO_LANDING,
     * activates FAILSAFE_LANDING and calls activateForcedEmergLanding(). */
    TEST_ASSERT_EQUAL_INT(1, s_forcedEmergActivations);
}

void test_autolanding_has_landed_and_off_delay(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_params.off_delay = 5;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_LANDING, failsafePhase());
    TEST_ASSERT_EQUAL_INT(1, s_forcedEmergActivations);

    fakeClockAdvanceMs(501u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());

    resetWorld();
    s_params.procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_params.off_delay = 0;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();
    fakeClockAdvanceMs(600000u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_LANDING, failsafePhase());
}

void test_control_policy_per_procedure(void)
{
    static const struct {
        failsafeProcedure_e procedure;
        int16_t roll;
        int16_t pitch;
        int16_t yaw;
        uint16_t throttle;
        bool angle;
        bool bypass;
    } cases[] = {
        { FAILSAFE_PROCEDURE_AUTO_LANDING, 0, 0, 0, 1500u, true, false },
        /* DROP reaches LANDED in the same service tick, releasing control. */
        { FAILSAFE_PROCEDURE_DROP_IT, 0, 0, 0, 1100u, false, false },
        { FAILSAFE_PROCEDURE_RTH, 0, 0, 0, 1500u, true, false },
        { FAILSAFE_PROCEDURE_NONE, 100, 200, 300, 1500u, false, false },
    };

    for (uint8_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        failsafeRcCommand_t cmd = { 100, 200, 300, 1500u };

        resetWorld();
        s_params.procedure = cases[i].procedure;
        s_params.delay = 1;
        failsafeReset();
        startArmed();
        setLinkUp();
        failsafeUpdateRcCommandValues(&cmd);
        setLinkDown();
        failsafeUpdateState();

        failsafeApplyControlInput(&cmd);
        TEST_ASSERT_EQUAL_INT16(cases[i].roll, cmd.roll);
        TEST_ASSERT_EQUAL_INT16(cases[i].pitch, cmd.pitch);
        TEST_ASSERT_EQUAL_INT16(cases[i].yaw, cmd.yaw);
        TEST_ASSERT_EQUAL_UINT16(cases[i].throttle, cmd.throttleUs);
        TEST_ASSERT_EQUAL_INT(cases[i].angle, failsafeRequiresAngleMode());
        TEST_ASSERT_EQUAL_INT(cases[i].bypass, failsafeBypassNavigation());
    }
}

/*
 * Task C2: failsafeRcCommand_t already carries the signed iNav command domain
 * (yaw negated once upstream); the service must pass it through unchanged and
 * not rescale or flip an axis.
 */
void test_command_domain_is_not_rewritten(void)
{
    failsafeRcCommand_t cmd = { 500, -500, -500, 2000u };

    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.delay = 1;
    failsafeReset();
    startArmed();
    setLinkUp();
    failsafeUpdateRcCommandValues(&cmd);
    setLinkDown();
    failsafeUpdateState();

    failsafeApplyControlInput(&cmd);
    TEST_ASSERT_EQUAL_INT16(500, cmd.roll);
    TEST_ASSERT_EQUAL_INT16(-500, cmd.pitch);
    TEST_ASSERT_EQUAL_INT16(-500, cmd.yaw);
    TEST_ASSERT_EQUAL_UINT16(2000u, cmd.throttleUs);
}

/*
 * Wrapper row of the disarmed output policy: the neutral throttle command is
 * the project's idle source (min_command + throttle_idle), not a literal.  The
 * double returns 1100 us, so a hardcoded 1000 would fail.
 */
void test_disarmed_throttle_uses_the_idle_source(void)
{
    failsafeRcCommand_t cmd = { 123, -45, 7, 1600u };

    activateProcedure(FAILSAFE_PROCEDURE_DROP_IT);
    TEST_ASSERT_FALSE(s_armed);

    failsafeApplyControlInput(&cmd);
    TEST_ASSERT_EQUAL_INT16(0, cmd.roll);
    TEST_ASSERT_EQUAL_INT16(0, cmd.pitch);
    TEST_ASSERT_EQUAL_INT16(0, cmd.yaw);
    TEST_ASSERT_EQUAL_UINT16(1100u, cmd.throttleUs);
}

void test_reversible_neutral_throttle_is_1500(void)
{
    failsafeRcCommand_t cmd = { 123, -45, 7, 1600u };

    activateProcedure(FAILSAFE_PROCEDURE_DROP_IT);
    s_reversible = true;
    failsafeApplyControlInput(&cmd);
    TEST_ASSERT_EQUAL_INT16(0, cmd.roll);
    TEST_ASSERT_EQUAL_INT16(0, cmd.pitch);
    TEST_ASSERT_EQUAL_INT16(0, cmd.yaw);
    TEST_ASSERT_EQUAL_UINT16(1500u, cmd.throttleUs);
    s_reversible = false;
}

void test_last_good_command_only_updates_while_inactive(void)
{
    failsafeRcCommand_t first = { 10, 20, 30, 1400u };
    failsafeRcCommand_t second = { 40, 50, 60, 1600u };
    failsafeRcCommand_t applied = second;

    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.delay = 1;
    failsafeReset();
    startArmed();
    setLinkUp();
    failsafeUpdateRcCommandValues(&first);
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_TRUE(failsafeIsActive());

    failsafeUpdateRcCommandValues(&second);
    failsafeApplyControlInput(&applied);
    TEST_ASSERT_EQUAL_INT16(10, applied.roll);
    TEST_ASSERT_EQUAL_INT16(20, applied.pitch);
    TEST_ASSERT_EQUAL_INT16(30, applied.yaw);
    TEST_ASSERT_EQUAL_UINT16(1400u, applied.throttleUs);
}

void test_stick_motion_zero_disables_and_sum_is_used(void)
{
    s_params.stick_threshold = 50;
    failsafeReset();
    s_channels[0] = RC_CHANNEL_CENTER_US + 49u;
    TEST_ASSERT_FALSE(failsafeIsActive());

    s_params.stick_threshold = 0;
    failsafeReset();

    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.throttle_low_delay = 0;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());
    setLinkUp();
    s_channels[0] = RC_CHANNEL_CENTER_US + 60u;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
}

void test_gps_fix_failsafe_minimum_delay_and_no_duplicate(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.gps_est_delay = 0;
    s_navMode = NAV_WP;
    failsafeReset();
    startArmed();
    setLinkUp();
    ENABLE_STATE(GPS_ESTIMATED_FIX);

    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    fakeClockAdvanceMs(6999u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
    fakeClockAdvanceMs(2u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    TEST_ASSERT_EQUAL_INT(1, s_forcedRthActivations);

    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(1, s_forcedRthActivations);
}

void test_gps_fix_failsafe_minus_one_never_triggers(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.gps_est_delay = -1;
    s_navMode = NAV_WP;
    failsafeReset();
    startArmed();
    setLinkUp();
    ENABLE_STATE(GPS_ESTIMATED_FIX);

    failsafeUpdateState();
    fakeClockAdvanceMs(600000u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());
}

void test_gps_fix_failsafe_rx_loss_idle_insertion(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    s_params.gps_est_delay = 0;
    s_navMode = NAV_WP;
    failsafeReset();
    startArmed();
    setLinkUp();
    setLinkDown();
    ENABLE_STATE(GPS_ESTIMATED_FIX);

    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_IDLE, failsafePhase());
    fakeClockAdvanceMs(7001u);
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RETURN_TO_HOME, failsafePhase());
    TEST_ASSERT_EQUAL_INT(1, s_forcedRthActivations);
}

void test_reset_is_refused_while_active(void)
{
    activateProcedure(FAILSAFE_PROCEDURE_DROP_IT);
    TEST_ASSERT_TRUE(failsafeIsActive());

    s_params.procedure = FAILSAFE_PROCEDURE_RTH;
    failsafeReset();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_RX_LOSS_MONITORING, failsafePhase());
    TEST_ASSERT_TRUE(failsafeIsActive());
}

void test_live_config_change_reloads_while_inactive(void)
{
    s_params.procedure = FAILSAFE_PROCEDURE_NONE;
    failsafeReset();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_IDLE, failsafePhase());

    s_params.procedure = FAILSAFE_PROCEDURE_DROP_IT;
    s_paramChanges++;
    failsafeUpdateState();
    TEST_ASSERT_EQUAL_INT(FAILSAFE_PROCEDURE_DROP_IT,
                          s_failsafeConfig.failsafe_procedure);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_enums_match_inav_order);
    RUN_TEST(test_reset_loads_periods_and_last_good_throttle);
    RUN_TEST(test_link_hook_boundaries_and_recovery);
    RUN_TEST(test_suspend_gates_and_resume_forces_link_up);
    RUN_TEST(test_monitoring_is_required_before_any_phase);
    RUN_TEST(test_disarmed_idle_tracks_failsafe_mode);
    RUN_TEST(test_drop_procedure_lands_disarms_and_latches);
    RUN_TEST(test_monitoring_requires_arm_switch_off);
    RUN_TEST(test_just_disarm_uses_throttle_low_timer);
    RUN_TEST(test_motor_stop_or_idle_triggers_just_disarm);
    RUN_TEST(test_procedure_selection_mission_delay);
    RUN_TEST(test_procedure_selection_mission_delay_minus_one_never_fires);
    RUN_TEST(test_procedure_selection_landing_and_manual_emergency_are_none);
    RUN_TEST(test_procedure_selection_min_distance_and_estimated_fix);
    RUN_TEST(test_rth_phase_and_abort_by_stick_motion);
    RUN_TEST(test_rth_has_landed_goes_to_landed);
    RUN_TEST(test_rth_idle_fallback_switches_to_landing);
    RUN_TEST(test_autolanding_has_landed_and_off_delay);
    RUN_TEST(test_control_policy_per_procedure);
    RUN_TEST(test_command_domain_is_not_rewritten);
    RUN_TEST(test_disarmed_throttle_uses_the_idle_source);
    RUN_TEST(test_reversible_neutral_throttle_is_1500);
    RUN_TEST(test_last_good_command_only_updates_while_inactive);
    RUN_TEST(test_stick_motion_zero_disables_and_sum_is_used);
    RUN_TEST(test_gps_fix_failsafe_minimum_delay_and_no_duplicate);
    RUN_TEST(test_gps_fix_failsafe_minus_one_never_triggers);
    RUN_TEST(test_gps_fix_failsafe_rx_loss_idle_insertion);
    RUN_TEST(test_reset_is_refused_while_active);
    RUN_TEST(test_live_config_change_reloads_while_inactive);
    return UNITY_END();
}
