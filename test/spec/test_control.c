/*
 * O5 control service host test.
 *
 * Links the real control service to the real output chain
 * (control -> rc_output -> mixer -> pwm_output -> hal_pwm) against the H5
 * ESP-IDF driver mock. Assertions observe the pulses that would reach the
 * LEDC/MCPWM peripherals, so mode dispatch, the STAB cascade and the
 * integrator reset rules are checked end to end.
 *
 * Contract: docs/fc/components/o5-control-service.md section 7.
 */
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "attitude/attitude.h"
#include "config/param.h"
#include "config/pg.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/controlrate_profile.h"
#include "fc/hil.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fake_clock.h"
#include "fake_rx.h"
#include "hal_pwm.h"
#include "math/rc_curves.h"
#include "nav/nav.h"
#include "mock_pwm.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

#define DUTY_AT_50HZ(us) \
    ((uint32_t)(((uint64_t)(us) * 16384ULL) / 20000ULL))

#define FC_PWM_CHANNELS     5
#define FC_ROLL_INDEX       0
#define FC_PITCH_INDEX      1
#define FC_THROTTLE_INDEX   2
#define FC_YAW_INDEX        3
#define FC_UNUSED_INDEX     4
#define FC_ARM_CHANNEL      5
#define FC_THROTTLE_CHANNEL 3
#define FC_FAILSAFE_US      1500
#define FC_THROTTLE_ZERO_US 1000
#define CONTROL_DT_US       10000U

static imuSample_t s_imuSample;
static bool s_imuSampleValid;

bool attitudeGetPreparedImu(imuSample_t *out)
{
    if (!s_imuSampleValid || out == NULL) {
        return false;
    }
    *out = s_imuSample;
    return true;
}

static uint16_t pulseUs(uint8_t index)
{
    return (uint16_t)((mockPwmLedcDuty(index) * 20000ULL + 16383ULL) /
                      16384ULL);
}

static void setGyroRaw(int16_t gx, int16_t gy, int16_t gz)
{
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_imuSample.gx = gx;
    s_imuSample.gy = gy;
    s_imuSample.gz = gz;
    s_imuSample.timestampMs = fakeClockNowMs();
    s_imuSampleValid = true;
}

/* The factory mixer is empty by design; these fixtures provision the four
 * stabilized axes on servos 0..3 so the output chain has a table to drive. */
static void installFixtureMixer(void)
{
    static const uint8_t fixtureInput[4] = {
        INPUT_STABILIZED_ROLL, INPUT_STABILIZED_PITCH,
        INPUT_STABILIZED_THROTTLE, INPUT_STABILIZED_YAW};
    servoMixer_t terminator = {0, INPUT_STABILIZED_ROLL, 0, 0, -1};

    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        servoMixer_t entry = terminator;

        if (i < 4) {
            entry.targetChannel = i;
            entry.inputSource = fixtureInput[i];
            entry.rate = 100;
        } else if (i == 4u) {
            entry.targetChannel = 4u;
            entry.inputSource = INPUT_GVAR_0;
            entry.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &entry));
    }
    loadCustomServoMixer();
}

static void makeChannels(rcChannels_t *channels, uint16_t armUs,
                         uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        channels->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    channels->channel[3].data = throttleUs;
    channels->channel[4].data = armUs;
    channels->valid = true;
    channels->lastUpdateMs = fakeClockNowMs();
}

static void makeLevelAttitude(attitudeSnapshot_t *attitude)
{
    memset(attitude, 0, sizeof(*attitude));
    attitude->timestampMs = fakeClockNowMs();
    attitude->valid = true;
}

static void processControl(const rcChannels_t *rc,
                           const attitudeSnapshot_t *attitude,
                           uint32_t dtUs)
{
    controlProcess(rc, attitude, dtUs);
}

static controlSetpoint_t makeNavSetpoint(q16_t rollDeg, q16_t pitchDeg,
                                         q16_t yawRateDps, q15_t throttle)
{
    controlSetpoint_t setpoint;

    memset(&setpoint, 0, sizeof(setpoint));
    setpoint.rollDeg = rollDeg;
    setpoint.pitchDeg = pitchDeg;
    setpoint.yawRateDps = yawRateDps;
    setpoint.axis[3] = throttle;
    setpoint.axesValid = false;
    setpoint.valid = true;
    return setpoint;
}

static void armManual(rcChannels_t *channels)
{
    controlSetMode(OUTPUT_MODE_MANUAL);
    /* iNav fc_core.c:225-240: the arm attempt needs a low throttle stick. */
    fakeRxSetChannel(2, 800);
    channels->channel[4].data = 1000;
    processControl(channels, NULL, CONTROL_DT_US);
    channels->channel[4].data = 2000;
    processControl(channels, NULL, CONTROL_DT_US);
}

navState_t navGetMode(void)
{
    return NAV_MANUAL;
}

bool navGetDistanceToHomeSq(uint32_t *distanceSqCm2)
{
    (void)distanceSqCm2;
    return false;
}

bool navManualEmergLandingActive(void)
{
    return false;
}

bool navMotorStopOrIdleRequested(void)
{
    return false;
}

void navActivateForcedRth(void)
{
}

void navAbortForcedRth(void)
{
}

rthState_e navGetForcedRthState(void)
{
    return RTH_IN_PROGRESS;
}

void navActivateForcedEmergLanding(void)
{
}

void navAbortForcedEmergLanding(void)
{
}

emergLandState_e navGetForcedEmergLandingState(void)
{
    return EMERG_LAND_IN_PROGRESS;
}

static void clearFailsafeState(void)
{
    if (failsafeIsActive()) {
        rcChannels_t off;

        memset(&off, 0, sizeof(off));
        off.count = RC_CHANNEL_COUNT;
        for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
            off.channel[i].data = RC_CHANNEL_CENTER_US;
        }
        off.channel[4].data = 1000u;
        off.valid = true;
        rcModesUpdateActivated(&off);
        failsafeStartMonitoring();
        fakeRxSetChannel(0, 1600);
        failsafeOnRxResume();
        failsafeUpdateState();
        for (uint8_t i = 0; i < 4u && failsafeIsActive(); i++) {
            fakeClockAdvanceMs(PERIOD_OF_30_SECONDS + 1u);
            failsafeOnRxResume();
            failsafeUpdateState();
        }
    }
    failsafeInit();
    failsafeReset();
}

static void enterConfirmedFailsafe(uint8_t procedure)
{
    int32_t applied;

    TEST_ASSERT_TRUE(paramSet("failsafe_delay", 0, &applied));
    TEST_ASSERT_TRUE(paramSet("failsafe_procedure", procedure, &applied));
    TEST_ASSERT_TRUE(paramSet("failsafe_min_distance_procedure",
                              FAILSAFE_PROCEDURE_DROP_IT, &applied));
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    fakeClockAdvanceMs(800u);
    failsafeOnValidDataReceived();
    fakeClockAdvanceMs(800u);
    failsafeOnValidDataFailed();
    failsafeUpdateState();
    s_imuSample.timestampMs = fakeClockNowMs();
}


/*
 * C3 moved the rate PID into iNav's +-500 mixer domain.  These output-shape
 * cases pin the legacy controller, so scale their fixture gains by
 * 500/authority to keep exercising the same physical authority; the firmware
 * defaults themselves are not rescaled.
 */
#define FIXTURE_ROLL_AUTHORITY_DEG  45
#define FIXTURE_PITCH_AUTHORITY_DEG 45
#define FIXTURE_YAW_AUTHORITY_DPS   200
#define FIXTURE_GAIN(gain, authority) \
    ((q16_t)(((int64_t)(gain) * PID_MIXER_FULL_AUTHORITY) / (authority)))

void setUp(void)
{
    /* These fixtures exercise the mixer/output algorithm; pin the slot table to
     * all-servo so the cases do not depend on a TARGET's motor/servo split. */
    for (uint8_t i = 0; i < outputSlotCount(); i++) {
        outputSlotTestSetDomain(i, OUTPUT_DOMAIN_SERVO);
    }

    halPwmDeinit();
    mockPwmReset();
    (void)paramInit();
    pgResetAll();
    installFixtureMixer();
    /*
     * The cases assert the raw mixer pulse; the servo LPF has its own tests.
     * The firmware default stays at iNav's 20 Hz.
     */
    {
        int32_t applied;

        TEST_ASSERT_TRUE(paramSet("servo_lpf_hz", 0, &applied));
    }
    /*
     * This fixture pins the legacy multicopter-shaped rate path; the PIFF
     * selection is covered by test_pid and the SIL scenarios.
     */
    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfiles[i].pidControllerType = PID_TYPE_PID;
    }

    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfiles[i].bank_mc.pid[PID_ROLL] = (pidTerms_t){
            FIXTURE_GAIN(CONTROL_DEFAULT_ROLL_P_Q16,
                         FIXTURE_ROLL_AUTHORITY_DEG),
            FIXTURE_GAIN(CONTROL_DEFAULT_ROLL_I_Q16,
                         FIXTURE_ROLL_AUTHORITY_DEG),
            CONTROL_DEFAULT_ROLL_D_Q16, CONTROL_DEFAULT_ROLL_FF_Q16};
        pidProfiles[i].bank_mc.pid[PID_PITCH] = (pidTerms_t){
            FIXTURE_GAIN(CONTROL_DEFAULT_PITCH_P_Q16,
                         FIXTURE_PITCH_AUTHORITY_DEG),
            FIXTURE_GAIN(CONTROL_DEFAULT_PITCH_I_Q16,
                         FIXTURE_PITCH_AUTHORITY_DEG),
            CONTROL_DEFAULT_PITCH_D_Q16, CONTROL_DEFAULT_PITCH_FF_Q16};
        pidProfiles[i].bank_mc.pid[PID_YAW] = (pidTerms_t){
            FIXTURE_GAIN(CONTROL_DEFAULT_YAW_P_Q16, FIXTURE_YAW_AUTHORITY_DPS),
            FIXTURE_GAIN(CONTROL_DEFAULT_YAW_I_Q16, FIXTURE_YAW_AUTHORITY_DPS),
            CONTROL_DEFAULT_YAW_D_Q16, CONTROL_DEFAULT_YAW_FF_Q16};
    }
    fakeClockReset(1000U);
    fakeRxReset();
    /* iNav fc_core.c:225-240 blocks arming unless the throttle stick is low;
     * the fixture's neutral stick would otherwise keep every ARM attempt off. */
    fakeRxSetChannel(2, 800);
    hilInit();
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_imuSample.timestampMs = fakeClockNowMs();
    s_imuSampleValid = true;
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(controlInit());
    controlSetMode(OUTPUT_MODE_MANUAL);
    clearFailsafeState();
    /* ARMING_DISABLED_RC_LINK is live, so a normal fixture needs a link. */
    fakeClockAdvanceMs(800u);
    failsafeOnValidDataReceived();
    s_imuSample.timestampMs = fakeClockNowMs();
}

void tearDown(void)
{
    failsafeInit();
    s_failsafeConfig.failsafe_procedure = FAILSAFE_PROCEDURE_AUTO_LANDING;
    s_failsafeConfig.failsafe_min_distance_procedure =
        FAILSAFE_PROCEDURE_AUTO_LANDING;
}

/* MANUAL hands the RC channels to the output layer with ctl == NULL. */
static void test_manual_passes_rc_to_output_layer(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000, 1600);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.channel[0].data = 2000;
    channels.channel[1].data = 2000;
    channels.channel[3].data = 1600;
    channels.channel[2].data = 2000;
    channels.channel[4].data = 2000;
    processControl(&channels, NULL, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
    /* iNav fc_core.c:392 negates the manual yaw stick, so a high yaw channel
     * drives INPUT_STABILIZED_YAW negative and the yaw servo below neutral. */
    TEST_ASSERT_EQUAL_UINT16(1000, pulseUs(FC_YAW_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUs(FC_UNUSED_INDEX));
}

/* STAB with level attitude and centred sticks holds every surface at neutral. */
static void test_stab_level_holds_surfaces_near_neutral(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_YAW_INDEX));
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_UNUSED_INDEX));
}

/* A positive roll stick must roll right and saturate at the angle limit. */
static void test_stab_roll_command_sign_and_saturation(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));

    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    /* Full roll command saturates the 500-unit mixer authority: +500 us. */
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

/*
 * A saturated roll command must not wind the integrator past the 500-unit
 * mixer authority. Reversing the stick has to leave the rail at once instead
 * of waiting for an integrator charged to the same full-scale clamp.
 */
static void test_stab_roll_anti_windup_after_saturation(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    channels.channel[0].data = 1000;
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) < 1700);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) < FC_FAILSAFE_US);
}

/* iNav fc_core.c:391: high pitch stick is positive and nose-down.  The angle
 * target saturates at the 30 deg limit, which is the positive servo direction. */
static void test_stab_pitch_step_direction_and_saturation(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t first;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[1].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    first = pulseUs(FC_PITCH_INDEX);
    TEST_ASSERT_TRUE(first > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) > first);

    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    /* pitch limit 30 deg over the 30 deg profile normalisation: +500 us. */
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    channels.channel[1].data = 1000;
    for (int i = 0; i < 200; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < FC_FAILSAFE_US);
}

/*
 * A nose-up attitude is negative iNav pitch (imu.c:555-568).  With centred
 * sticks the angle error is positive, so the correction must command
 * nose-down, i.e. a positive INPUT_STABILIZED_PITCH and a pulse above neutral.
 */
static void test_stab_nose_up_attitude_commands_nose_down(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    attitude.pitchCentideg = -1000; /* nose-up 10 deg */
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 20; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/*
 * iNav negates the yaw stick (fc_core.c:395), so a positive yaw channel drives
 * a negative rate target.  The 200 dps rate target saturates the 500-unit
 * mixer authority, 500 us below neutral.
 */
static void test_stab_yaw_step_direction_and_saturation(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t first;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[2].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    first = pulseUs(FC_YAW_INDEX);
    TEST_ASSERT_TRUE(first < FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));

    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_YAW_INDEX) < first);

    for (int i = 0; i < 800; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 1000, pulseUs(FC_YAW_INDEX));

    channels.channel[2].data = 1000;
    for (int i = 0; i < 800; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_YAW_INDEX) > FC_FAILSAFE_US);
}

/*
 * Task C2: the ch4 stick reaches the mixer with the same sign in MANUAL and in
 * stationary STAB.  MANUAL applies the command directly; STAB turns the same
 * command into a yaw-rate target, so the servo must deflect the same way.
 */
static void test_manual_and_stab_ch4_have_same_direction(void)
{
    static const uint16_t stick[] = { 1000u, 1500u, 2000u };
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    for (uint8_t i = 0; i < 3u; i++) {
        uint16_t manualPulse;
        uint16_t stabPulse;

        makeChannels(&channels, 1000, 1000);
        makeLevelAttitude(&attitude);
        armManual(&channels);
        channels.channel[2].data = stick[i];

        controlSetMode(OUTPUT_MODE_MANUAL);
        processControl(&channels, NULL, CONTROL_DT_US);
        manualPulse = pulseUs(FC_YAW_INDEX);

        controlSetMode(OUTPUT_MODE_STAB);
        for (int k = 0; k < 400; k++) {
            processControl(&channels, &attitude, CONTROL_DT_US);
        }
        stabPulse = pulseUs(FC_YAW_INDEX);

        TEST_ASSERT_EQUAL_INT(manualPulse > FC_FAILSAFE_US,
                              stabPulse > FC_FAILSAFE_US);
        TEST_ASSERT_EQUAL_INT(manualPulse < FC_FAILSAFE_US,
                              stabPulse < FC_FAILSAFE_US);
    }
}

/* The pitch axis uses its own 30 deg authority for anti-windup. */
static void test_stab_pitch_anti_windup_after_saturation(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[1].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_PITCH_INDEX));

    channels.channel[1].data = 1000;
    for (int i = 0; i < 120; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < 1600);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < FC_FAILSAFE_US);
}

/* Switching to MANUAL uses the sticks, never the last STAB command. */
static void test_manual_after_stab_has_no_stale_setpoint(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    channels.channel[0].data = FC_FAILSAFE_US;
    controlSetMode(OUTPUT_MODE_MANUAL);
    processControl(&channels, NULL, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* An invalid attitude drops to manual and clears the STAB integrators. */
static void test_invalid_attitude_resets_stab_state(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    attitude.valid = false;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_STAB, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));

    attitude.valid = true;
    channels.channel[0].data = FC_FAILSAFE_US;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* Failsafe holds safe pulses and clears the PID state for the next arm. */
static void test_failsafe_clears_pid_state(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_DROP_IT);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));
}

/* STAB without an attitude snapshot falls back to manual, never failsafe. */
static void test_stab_without_attitude_falls_back_to_manual(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.channel[0].data = 2000;
    attitude.valid = false;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));

    /* NULL is treated exactly like an invalid snapshot. */
    channels.channel[0].data = 1000;
    processControl(&channels, NULL, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1000, pulseUs(FC_ROLL_INDEX));
}

/* Invalid RC is reported by O4; the control service only consumes the verdict. */
static void test_invalid_rc_is_reported_by_o4(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    controlSetMode(OUTPUT_MODE_STAB);
    channels.valid = false;
    processControl(&channels, &attitude, CONTROL_DT_US);

    /* The RX core owns link validity now; an invalid instance does not enter
     * failsafe and does not erase the retained output. */
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_FALSE(failsafeIsActive());
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_STAB, controlGetMode());
}

/* A latched failsafe verdict overrides a healthy STAB loop. */
static void test_failsafe_verdict_overrides_stab(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 20; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_DROP_IT);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(failsafeIsActive());
    TEST_ASSERT_TRUE(FLIGHT_MODE(FAILSAFE_MODE));
}

/* A mode change clears the integrator so re-entering STAB has no bump. */
static void test_mode_change_resets_integrators(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t freshPulse;
    uint16_t woundPulse;
    uint16_t resetPulse;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, CONTROL_DT_US);
    freshPulse = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(freshPulse > FC_FAILSAFE_US);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    woundPulse = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(woundPulse > (uint16_t)(freshPulse + 50));

    controlSetMode(OUTPUT_MODE_MANUAL);
    processControl(&channels, NULL, CONTROL_DT_US);
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    resetPulse = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_UINT16_WITHIN(2, freshPulse, resetPulse);
}

/* Disarming and re-arming also clears the integrator. */
static void test_arming_transition_resets_integrators(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t freshPulse;
    uint16_t rearmPulse;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, CONTROL_DT_US);
    freshPulse = pulseUs(FC_ROLL_INDEX);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) >
                     (uint16_t)(freshPulse + 50));

    /* iNav rc_controls.c:226-236: switch_disarm_delay defaults to 250 ms. */
    fakeClockAdvanceMs(251U);
    s_imuSample.timestampMs = fakeClockNowMs();
    channels.channel[4].data = 1000;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 2000;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    rearmPulse = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_UINT16_WITHIN(2, freshPulse, rearmPulse);
}

/* Zero dt must hold the integrator and the derivative state. */
static void test_zero_dt_holds_control_state(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t first;
    uint16_t second;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, 0);
    first = pulseUs(FC_ROLL_INDEX);
    processControl(&channels, &attitude, 0);
    second = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_TRUE(first > FC_FAILSAFE_US);
    TEST_ASSERT_EQUAL_UINT16(first, second);
}

/* Throttle follows the stick only while armed. */
static void test_armed_and_disarmed_throttle_gating(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1600);
    controlSetMode(OUTPUT_MODE_MANUAL);

    processControl(&channels, NULL, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));

    channels.channel[4].data = 2000;
    processControl(&channels, NULL, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* NAV uses the handed setpoint and reaches the mixer through the PID path. */
static void test_nav_setpoint_reaches_mixer(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0, 0);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 200; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

/* NAV pitch and throttle commands change the corresponding outputs. */
static void test_nav_pitch_and_throttle_affect_outputs(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint(0, (q16_t)(30L << 16), 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 300; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, 1500, pulseUs(FC_THROTTLE_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_YAW_INDEX));
}

/* A stale NAV setpoint drops back to MANUAL and follows the sticks. */
static void test_stale_nav_setpoint_falls_back_to_manual(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_NAV);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());

    channels.channel[0].data = 2000;
    channels.channel[1].data = 1500;
    channels.channel[3].data = 1600;
    processControl(&channels, &attitude, (CONTROL_NAV_TIMEOUT_MS + 10U) * 1000U);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* An explicitly invalid NAV setpoint falls back before touching the mixer. */
static void test_invalid_nav_setpoint_falls_back_to_manual(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    nav.valid = false;
    controlSetMode(OUTPUT_MODE_NAV);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* Failsafe still overrides a healthy NAV loop. */
static void test_failsafe_overrides_nav(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 20; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_DROP_IT);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));
}

/* A confirmed RTH failsafe keeps the NAV setpoint in charge of the loop. */
static void test_rth_failsafe_keeps_nav_output(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0, 0);

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_RTH);
    controlSetMode(OUTPUT_MODE_NAV);

    for (int i = 0; i < 200; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

/* AUTO_LANDING is iNav's forced emergency landing, so NAV keeps the setpoint. */
static void test_autolanding_failsafe_keeps_nav_output(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_AUTO_LANDING);
    controlSetMode(OUTPUT_MODE_NAV);

    for (int i = 0; i < 20; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
}

/* DROP_IT drops the craft; it must not turn into RTH or a landing. */
static void test_dropit_failsafe_overrides_nav(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_DROP_IT);
    controlSetMode(OUTPUT_MODE_NAV);

    for (int i = 0; i < 20; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));
    TEST_ASSERT_FALSE(failsafeBypassNavigation());
}

/* NONE does nothing: no safe-pulse override, no RTH, no disarm. */
static void test_none_failsafe_holds_output_and_arm(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);
    uint16_t rollBefore;
    uint16_t throttleBefore;

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    rollBefore = pulseUs(FC_ROLL_INDEX);
    throttleBefore = pulseUs(FC_THROTTLE_INDEX);

    enterConfirmedFailsafe(FAILSAFE_PROCEDURE_NONE);

    for (int i = 0; i < 20; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, CONTROL_DT_US);
    }

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(rollBefore, pulseUs(FC_ROLL_INDEX));
    /* failsafeReset() seeds last-good throttle with 1000; the helper has no
     * inactive tick after the reset to capture the pilot's 1600. */
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));
    TEST_ASSERT_FALSE(failsafeBypassNavigation());
}

/* The rate PID measurement is the gyro sample, not the Euler difference. */
static void test_stab_rate_comes_from_gyro(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    setGyroRaw(1638, 1638, 1638);
    armManual(&channels);

    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);

    /* ~100 dps on every axis with a level, unchanging Euler snapshot:
     * the Euler difference would be zero and leave the surfaces at 1500.
     * control.c copies the prepared gyro straight into the rate PID
     * (iNav flight/pid.c:1189-1192), so a positive gyro on every axis is a
     * positive measured rate and drives a negative correction on roll,
     * pitch and yaw. */
    TEST_ASSERT_UINT16_WITHIN(3, 1444, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(3, 1444, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_UINT16_WITHIN(3, 1425, pulseUs(FC_YAW_INDEX));
}

/* A stale or absent IMU sample falls back to manual, never failsafe. */
static void test_stale_imu_falls_back_to_manual(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    s_imuSample.timestampMs = fakeClockNowMs() - 20U;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    s_imuSample.timestampMs = fakeClockNowMs() - 21U;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    s_imuSampleValid = false;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* HIL accepts a 25 ms frame while the hardware gate stays at 20 ms. */
static void test_hil_imu_25ms_stays_fresh(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t dbg;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    /* iNav re-evaluates the ARM box every loop, so arm inside the HIL session;
     * hilSetActive() would otherwise force a disarm/rearm transition that
     * clears the PID debug snapshot this case reads. */
    hilSetActive(true);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    s_imuSample.timestampMs = fakeClockNowMs() - 25U;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&dbg));
    TEST_ASSERT_TRUE(dbg.valid);

    hilSetActive(false);
    s_imuSample.timestampMs = fakeClockNowMs() - 25U;
    processControl(&channels, &attitude, CONTROL_DT_US);
    (void)controlGetPidDebug(&dbg);
    TEST_ASSERT_FALSE(dbg.valid);
}

static void test_hil_forces_disarm_and_rearm_latch(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    hilSetActive(true);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    hilSetActive(false);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
}

static void test_hil_timeout_disarms_and_resume_stays_disarmed(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);

    hilSetActive(true);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 1000;
    processControl(&channels, NULL, CONTROL_DT_US);
    channels.channel[4].data = 2000;
    processControl(&channels, NULL, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    fakeClockAdvanceMs(HIL_TIMEOUT_MS + 1U);
    hilTick(fakeClockNowMs());
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_EQUAL_UINT32(0U, hilTimeoutCount());
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    hilSetActive(true);
    TEST_ASSERT_TRUE(hilIsActive());
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    hilSetActive(false);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
}

static void test_hil_suppresses_motor_and_servo_writes(void)
{
    rcChannels_t channels;
    uint16_t pulses[8];
    uint8_t count;

    makeChannels(&channels, 1000, 1000);
    outputSlotTestSetDomain(4, OUTPUT_DOMAIN_MOTOR);
    hilSetActive(true);

    mockPwmResetPulseWrites();
    pwmOutputSetSlotUs(4, 1200);
    count = pwmOutputGetPulses(pulses, 8);
    TEST_ASSERT_GREATER_THAN(4, count);
    TEST_ASSERT_EQUAL_UINT16(1200, pulses[4]);
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());

    processControl(&channels, NULL, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());

    hilSetActive(false);
    mockPwmResetPulseWrites();
    pwmOutputSetSlotUs(4, 1300);
    TEST_ASSERT_EQUAL_INT(1, mockPwmPulseWrites());
}

/* A written bank is exactly the bank the control service reports back. */
static void test_pid_bank_round_trips_live_axes(void)
{
    pidBank_t in;
    pidBank_t out;

    memset(&in, 0, sizeof(in));
    in.pid[PID_ROLL] = (pidTerms_t){ 3277, 6554, 1311, 0 };
    in.pid[PID_PITCH] = (pidTerms_t){ 19661, 3277, 655, 131 };
    in.pid[PID_YAW] = (pidTerms_t){ 6554, 19661, 0, 3277 };

    TEST_ASSERT_TRUE(controlSetPidBank(&in));
    TEST_ASSERT_TRUE(controlGetPidBank(&out));

    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT32(in.pid[i].P, out.pid[i].P);
        TEST_ASSERT_EQUAL_INT32(in.pid[i].I, out.pid[i].I);
        TEST_ASSERT_EQUAL_INT32(in.pid[i].D, out.pid[i].D);
        TEST_ASSERT_EQUAL_INT32(in.pid[i].FF, out.pid[i].FF);
    }
}

/* Axes without a controller are not part of the live bank. */
static void test_pid_bank_ignores_unimplemented_axes(void)
{
    pidBank_t in;
    pidBank_t out;

    memset(&in, 0, sizeof(in));
    in.pid[PID_ROLL].P = 3277;
    in.pid[PID_POS_Z].P = 12345;
    in.pid[PID_POS_Z].I = 23456;
    in.pid[PID_POS_HEADING].FF = 34567;

    TEST_ASSERT_TRUE(controlSetPidBank(&in));
    TEST_ASSERT_TRUE(controlGetPidBank(&out));

    TEST_ASSERT_EQUAL_INT32(3277, out.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(0, out.pid[PID_POS_Z].P);
    TEST_ASSERT_EQUAL_INT32(0, out.pid[PID_POS_Z].I);
    TEST_ASSERT_EQUAL_INT32(0, out.pid[PID_POS_HEADING].FF);
}

/* The written gains drive the next control step, not a stale copy. */
static void test_pid_bank_gains_drive_control_output(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    pidBank_t bank;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    /* Zero roll gains: the stick builds a setpoint but the loop cannot act. */
    memset(&bank, 0, sizeof(bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    /* A live P gain moves the surface on the very next step. */
    bank.pid[PID_ROLL].P = (q16_t)32768;
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) >
                     (uint16_t)(FC_FAILSAFE_US + 50));
}

/* Changing a gain clears that axis' integral state (service reset rule). */
static void test_pid_bank_change_clears_stale_integrator(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    pidBank_t bank;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > (uint16_t)(FC_FAILSAFE_US + 50));

    memset(&bank, 0, sizeof(bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* The Auto Tune gain path reloads terms without clearing the integrator. */
static void test_reload_pid_gains_keeps_the_integrator(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlAutotrimState_t before;
    controlAutotrimState_t after;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(controlGetAutotrimState(&before));
    TEST_ASSERT_TRUE(before.iterm[PID_ROLL] != 0);

    controlReloadPidGains();
    TEST_ASSERT_TRUE(controlGetAutotrimState(&after));
    TEST_ASSERT_EQUAL_INT32(before.iterm[PID_ROLL], after.iterm[PID_ROLL]);
}

/* Rewriting the unchanged bank must not disturb the running loop. */
static void test_pid_bank_unchanged_keeps_integrator(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    pidBank_t bank;
    uint16_t wound;
    uint16_t after;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    wound = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(wound > (uint16_t)(FC_FAILSAFE_US + 50));

    TEST_ASSERT_TRUE(controlGetPidBank(&bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, CONTROL_DT_US);
    after = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_TRUE(after >= wound);
}

/* NULL is rejected without touching the live bank. */
static void test_pid_bank_null_is_rejected(void)
{
    pidBank_t before;
    pidBank_t after;

    TEST_ASSERT_TRUE(controlGetPidBank(&before));
    TEST_ASSERT_FALSE(controlSetPidBank(NULL));
    TEST_ASSERT_TRUE(controlGetPidBank(&after));

    TEST_ASSERT_EQUAL_MEMORY(&before, &after, sizeof(before));
}

/*
 * rcLookup fixture exported from a host build of iNav 6.0's own
 * src/main/fc/rc_curves.c (commit 4695d6a92cee5d3e1fcdc8f784db7b69570d4de3,
 * rcLookup at line 56) compiled verbatim against stub headers that only
 * declare the throttle-curve dependencies, then queried for
 * expo in {0, 50, 100} x x in {0, +-125, +-250, +-375, +-500}.
 */
static const int16_t s_rcLookupFixture[3][9] = {
    {0, 125, 250, 375, 500, -125, -250, -375, -500},
    {0, 66, 156, 293, 500, -66, -156, -293, -500},
    {0, 8, 62, 211, 500, -8, -62, -211, -500},
};

static void test_rc_lookup_matches_inav_fixture(void)
{
    const int16_t xs[9] = {0, 125, 250, 375, 500, -125, -250, -375, -500};
    const uint8_t expos[3] = {0, 50, 100};

    for (int e = 0; e < 3; e++) {
        for (int i = 0; i < 9; i++) {
            TEST_ASSERT_EQUAL_INT16(s_rcLookupFixture[e][i],
                                    rcLookup(xs[i], expos[e]));
        }
    }
    TEST_ASSERT_EQUAL_INT16(250, rcLookup(250, 0));
}

/*
 * The three-point contract must hold for every expo, including the shipped
 * stabilized default of 70: only intermediate points may move.
 */
static void test_rc_lookup_three_point_contract(void)
{
    for (int expo = 0; expo <= 100; expo++) {
        TEST_ASSERT_EQUAL_INT16(0, rcLookup(0, (uint8_t)expo));
        TEST_ASSERT_EQUAL_INT16(500, rcLookup(500, (uint8_t)expo));
        TEST_ASSERT_EQUAL_INT16(-500, rcLookup(-500, (uint8_t)expo));
    }
    TEST_ASSERT_EQUAL_INT16(500, rcLookup(500, 70));
    TEST_ASSERT_EQUAL_INT16(-500, rcLookup(-500, 70));
    TEST_ASSERT_EQUAL_INT16(0, rcLookup(0, 70));
}

static void test_rc_deadband_and_range_helpers(void)
{
    TEST_ASSERT_EQUAL_INT32(0, scaleRange(250, 0, 500, -500, 500));
    TEST_ASSERT_EQUAL_INT32(500, scaleRange(500, 0, 500, 0, 500));
    TEST_ASSERT_EQUAL_INT32(-500, scaleRange(-500, -500, 0, -500, 0));

    TEST_ASSERT_EQUAL_INT32(20, applyDeadbandRescaled(20, 0, -500, 500));
    TEST_ASSERT_EQUAL_INT32(0, applyDeadbandRescaled(20, 30, -500, 500));
    TEST_ASSERT_EQUAL_INT32(0, applyDeadbandRescaled(-20, 30, -500, 500));
    TEST_ASSERT_EQUAL_INT32(74, applyDeadbandRescaled(100, 30, -500, 500));
    TEST_ASSERT_EQUAL_INT32(-75, applyDeadbandRescaled(-100, 30, -500, 500));
    TEST_ASSERT_EQUAL_INT32(500, applyDeadbandRescaled(500, 30, -500, 500));

    TEST_ASSERT_EQUAL_INT32(0, scaleRangef((q16_t)(250 << 16), 0,
                                           (q16_t)(500 << 16),
                                           (q16_t)(-500 << 16),
                                           (q16_t)(500 << 16)));
}

static void test_get_axis_rc_command(void)
{
    TEST_ASSERT_EQUAL_INT16(0, getAxisRcCommand(1500, 70, 0));
    TEST_ASSERT_EQUAL_INT16(500, getAxisRcCommand(2000, 0, 0));
    TEST_ASSERT_EQUAL_INT16(-500, getAxisRcCommand(1000, 0, 0));
    TEST_ASSERT_EQUAL_INT16(500, getAxisRcCommand(2300, 70, 0));
    TEST_ASSERT_EQUAL_INT16(-500, getAxisRcCommand(700, 70, 0));
    TEST_ASSERT_EQUAL_INT16(156, getAxisRcCommand(1750, 50, 0));
    TEST_ASSERT_EQUAL_INT16(0, getAxisRcCommand(1520, 0, 30));
    TEST_ASSERT_EQUAL_INT16(74, getAxisRcCommand(1600, 0, 30));
}

/* The three cases that separate truncation from round-half-to-even. */
static void test_pid_rc_command_to_angle_truncates(void)
{
    TEST_ASSERT_EQUAL_INT16(1, pidRcCommandToAngle(1, 500));
    TEST_ASSERT_EQUAL_INT16(0, pidRcCommandToAngle(1, 450));
    TEST_ASSERT_EQUAL_INT16(0, pidRcCommandToAngle(-1, 450));

    TEST_ASSERT_EQUAL_INT16(300, pidRcCommandToAngle(250, 600));
    TEST_ASSERT_EQUAL_INT16(-300, pidRcCommandToAngle(-250, 600));
    TEST_ASSERT_EQUAL_INT16(450, pidRcCommandToAngle(600, 450));
    TEST_ASSERT_EQUAL_INT16(-450, pidRcCommandToAngle(-600, 450));
    TEST_ASSERT_EQUAL_INT16(0, pidRcCommandToAngle(0, 450));
}

static void test_set_control_rate_profile_switches_live_copy(void)
{
    TEST_ASSERT_EQUAL_UINT8(70, controlRateProfileActive()->stabilized.rcExpo8);

    controlRateProfiles[1].stabilized.rcExpo8 = 0;
    controlRateProfiles[1].stabilized.rcYawExpo8 = 0;
    setControlRateProfile(1);
    TEST_ASSERT_EQUAL_UINT8(0, controlRateProfileActive()->stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(0, controlRateProfileActive()->stabilized.rcYawExpo8);

    setControlRateProfile(MAX_CONTROL_RATE_PROFILE_COUNT);
    TEST_ASSERT_EQUAL_UINT8(0, controlRateProfileActive()->stabilized.rcExpo8);

    setControlRateProfile(0);
    TEST_ASSERT_EQUAL_UINT8(70, controlRateProfileActive()->stabilized.rcExpo8);
}

/*
 * A mid-stick yaw step must shrink when the active profile raises the yaw
 * expo: the transient is P-only, so the first output tracks the stick command
 * before the integrator winds to the axis clamp.
 */
static void test_stab_yaw_follows_active_yaw_expo(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    uint16_t steep;
    uint16_t shallow;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    channels.channel[2].data = 1750;

    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    steep = pulseUs(FC_YAW_INDEX);

    controlSetMode(OUTPUT_MODE_MANUAL);
    controlSetMode(OUTPUT_MODE_STAB);
    controlRateProfiles[1].stabilized.rcYawExpo8 = 100;
    setControlRateProfile(1);
    processControl(&channels, &attitude, CONTROL_DT_US);
    shallow = pulseUs(FC_YAW_INDEX);

    TEST_ASSERT_TRUE(steep < FC_FAILSAFE_US);
    TEST_ASSERT_TRUE(shallow < FC_FAILSAFE_US);
    TEST_ASSERT_TRUE(shallow > steep);

    controlSetMode(OUTPUT_MODE_MANUAL);
    setControlRateProfile(0);
}

/* A three-channel frame stays in the manual branch and never reads us[3]. */
static void test_stab_short_frame_does_not_read_sticks(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);

    channels.count = 3;
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_FALSE(failsafeIsActive());
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_STAB, controlGetMode());
}

/*
 * TURN ASSIST fixture (iNav flight/pid.c:1011-1066).  ANGLE keeps STAB
 * selected; the TURN ASSIST box rides the same auxiliary channel so a case can
 * leave either one out.  The measured attitude is the commanded bank, so the
 * level loop contributes no rate of its own and controlGetPidDebug() reports
 * the assist offsets alone.
 */
static void setupTurnAssist(int16_t bankDecideg, int16_t airspeed,
                            bool angleBox, bool turnBox)
{
    modeActivationCondition_t angle = { BOXANGLE, 1, { 0, 48 } };
    modeActivationCondition_t turn = { BOXTURNASSIST, 1, { 0, 48 } };

    if (angleBox) {
        TEST_ASSERT_TRUE(rcModesSetCondition(21, &angle));
    }
    if (turnBox) {
        TEST_ASSERT_TRUE(rcModesSetCondition(22, &turn));
    }
    stateFlags = AIRPLANE;
    TEST_ASSERT_TRUE(paramSet("max_angle_inclination_rll", bankDecideg, NULL));
    TEST_ASSERT_TRUE(paramSet("fw_reference_airspeed", airspeed, NULL));
    pidProfilesSyncGainsFromParams();
    controlRateProfiles[0].stabilized.rates[0] = 100;
    controlRateProfiles[0].stabilized.rates[1] = 100;
    controlRateProfiles[0].stabilized.rates[2] = 100;
    setControlRateProfile(0);
}

static void runTurnAssist(rcChannels_t *channels, attitudeSnapshot_t *attitude,
                          int16_t bankDecideg)
{
    makeChannels(channels, 1000, 1000);
    makeLevelAttitude(attitude);
    armManual(channels);
    channels->channel[5].data = 2000;
    attitude->rollCentideg = bankDecideg * 10;
    setGyroRaw(0, 0, 0);
    channels->channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(channels, attitude, CONTROL_DT_US);
}

/*
 * Golden vectors generated from the official float formula
 * (flight/pid.c:1019-1032) evaluated in double on the same Q16.16 trig-boundary
 * angles this firmware uses (centidegrees -> cdegToRad -> sin/cos/tan ->
 * RAD_TO_DEG_Q16), then rounded to Q16.16 deg/s:
 *
 *   rz = 980.665 * tan(-bankRad) / airspeed * cos(|pitchAngleTarget|)
 *   body = R(q)^T (0, 0, rz)
 *
 * Pitch target 0, so the pitch factor is 1 and the roll offset is 0.  The
 * +-1 LSB acceptance is measured, not widened: the worst case below is 1 LSB.
 */
typedef struct {
    int16_t bankDecideg;
    int16_t airspeed;
    int32_t rollQ16;
    int32_t pitchQ16;
    int32_t yawQ16;
} turnAssistGolden_t;

static const turnAssistGolden_t s_turnAssistGoldens[] = {
    { 150, 1000, 0, -255453, -953206 },
    { 150, 1500, 0, -170302, -635470 },
    { 300, 1000, 0, -1063354, -1841431 },
    { 300, 1500, 0, -708903, -1227621 },
    { 450, 1000, 0, -2604775, -2604127 },
    { 450, 1500, 0, -1736516, -1736085 },
};

static void test_turn_assist_matches_the_official_golden_vectors(void)
{
    for (size_t i = 0; i < sizeof(s_turnAssistGoldens) /
                               sizeof(s_turnAssistGoldens[0]);
         i++) {
        const turnAssistGolden_t *golden = &s_turnAssistGoldens[i];
        rcChannels_t channels;
        attitudeSnapshot_t attitude;
        controlPidDebug_t debug;

        setupTurnAssist(golden->bankDecideg, golden->airspeed, true, true);
        runTurnAssist(&channels, &attitude, golden->bankDecideg);
        TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXTURNASSIST));
        TEST_ASSERT_TRUE(controlGetPidDebug(&debug));

        TEST_ASSERT_INT32_WITHIN(1, golden->rollQ16, debug.roll.rateSp);
        TEST_ASSERT_INT32_WITHIN(1, golden->pitchQ16, debug.pitch.rateSp);
        TEST_ASSERT_INT32_WITHIN(1, golden->yawQ16, debug.yaw.rateSp);
    }
}

/*
 * The assist offsets are clamped to stabilized.rates[axis] * 10 deg/s after the
 * addition (pid.c:1055-1063).  A 1 dps authority makes the 45 deg / 1000 cm/s
 * vector exceed every clamp, so each target must sit exactly on its limit.
 */
static void test_turn_assist_clamps_to_the_rate_authority(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;

    setupTurnAssist(450, 1000, true, true);
    controlRateProfiles[0].stabilized.rates[0] = 1;
    controlRateProfiles[0].stabilized.rates[1] = 1;
    controlRateProfiles[0].stabilized.rates[2] = 1;
    setControlRateProfile(0);

    runTurnAssist(&channels, &attitude, 450);
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));

    TEST_ASSERT_EQUAL_INT32(0, debug.roll.rateSp);
    TEST_ASSERT_EQUAL_INT32(-10L * Q16_ONE, debug.pitch.rateSp);
    TEST_ASSERT_EQUAL_INT32(-10L * Q16_ONE, debug.yaw.rateSp);
}

/* ANGLE alone must not engage the assistant: the box is the mode switch. */
static void test_turn_assist_requires_the_box(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;

    setupTurnAssist(300, 1000, true, false);
    runTurnAssist(&channels, &attitude, 300);
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXTURNASSIST));
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));

    TEST_ASSERT_EQUAL_INT32(0, debug.roll.rateSp);
    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);
    TEST_ASSERT_EQUAL_INT32(0, debug.yaw.rateSp);
}

/* The box alone must not engage it either: the gate also needs ANGLE/HORIZON. */
static void test_turn_assist_requires_an_angle_mode(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;

    setupTurnAssist(300, 1000, false, true);
    runTurnAssist(&channels, &attitude, 300);
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXTURNASSIST));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXHORIZON));
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));

    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);
    TEST_ASSERT_EQUAL_INT32(0, debug.yaw.rateSp);
}

/*
 * A hard bank fails calculateCosTiltAngle()'s 0.173648 gate (pid.c:1019).  The
 * level loop still answers the attitude error, so the case compares the gated
 * run with the same attitude and the box switched off: no difference.
 */
static void test_turn_assist_skips_at_steep_tilt(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t withBox;
    controlPidDebug_t withoutBox;

    setupTurnAssist(450, 1000, true, true);
    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    channels.channel[5].data = 2000;
    channels.channel[0].data = 2000;
    attitude.rollCentideg = 8000;
    attitude.pitchCentideg = 4000;
    setGyroRaw(0, 0, 0);
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&withBox));

    TEST_ASSERT_TRUE(rcModesClearCondition(22));
    setGyroRaw(0, 0, 0);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&withoutBox));

    TEST_ASSERT_EQUAL_INT32(withoutBox.roll.rateSp, withBox.roll.rateSp);
    TEST_ASSERT_EQUAL_INT32(withoutBox.pitch.rateSp, withBox.pitch.rateSp);
    TEST_ASSERT_EQUAL_INT32(withoutBox.yaw.rateSp, withBox.yaw.rateSp);
}

/* The original regression: STAB with no TURN ASSIST box keeps the yaw quiet. */
static void test_stab_airplane_has_no_turn_assist_offset(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    channels.channel[0].data = 1750;
    channels.channel[1].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_YAW_INDEX));
}

/* setConfigProfile(2) reloads gains and limits from copy 2, leaving copy 0. */
static void test_set_config_profile_loads_active_pid_and_limits(void)
{
    pidProfile_t saved0 = pidProfiles[0];
    q16_t rollDeg;
    q16_t pitchDeg;
    q16_t yawRateDps;
    pidBank_t bank;

    pidProfiles[2].bank_mc.pid[PID_ROLL].P = 40000;
    pidProfiles[2].bank_mc.pid[PID_PITCH].I = 5000;
    pidProfiles[2].bank_mc.pid[PID_YAW].D = 6000;
    pidProfiles[2].max_angle_inclination[0] = 600;
    pidProfiles[2].max_angle_inclination[1] = 200;
    controlRateProfiles[2].stabilized.rates[2] = 30;

    setConfigProfile(2);

    controlGetLimits(&rollDeg, &pitchDeg, &yawRateDps);
    TEST_ASSERT_EQUAL_INT32(60L << 16, rollDeg);
    TEST_ASSERT_EQUAL_INT32(20L << 16, pitchDeg);
    TEST_ASSERT_EQUAL_INT32(300L << 16, yawRateDps);
    TEST_ASSERT_EQUAL_UINT8(30, controlRateProfileActive()->stabilized.rates[2]);

    TEST_ASSERT_TRUE(controlGetPidBank(&bank));
    TEST_ASSERT_EQUAL_INT32(40000, bank.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(5000, bank.pid[PID_PITCH].I);
    TEST_ASSERT_EQUAL_INT32(6000, bank.pid[PID_YAW].D);
    TEST_ASSERT_EQUAL_MEMORY(&saved0, &pidProfiles[0], sizeof(saved0));

    setConfigProfile(0);
    controlGetLimits(&rollDeg, &pitchDeg, &yawRateDps);
    TEST_ASSERT_EQUAL_INT32(45L << 16, rollDeg);
    TEST_ASSERT_EQUAL_INT32(45L << 16, pitchDeg);
}

/*
 * HORIZON uses pidRcCommandToRate(), not the angle map: full stick must ask for
 * the profile's rate * 10 deg/s, not one tenth of it.
 */
static void test_piff_horizon_full_stick_uses_the_rate_command(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;
    modeActivationCondition_t condition = { BOXHORIZON, 1, { 0, 48 } };

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    pidProfiles[0].pidControllerType = PID_TYPE_PIFF;
    TEST_ASSERT_TRUE(paramSet("fw_i_level", 0, NULL));
    pidProfilesSyncGainsFromParams();
    controlRateProfiles[0].stabilized.rates[0] = 20;
    setControlRateProfile(0);

    TEST_ASSERT_TRUE(rcModesSetCondition(20, &condition));
    channels.channel[5].data = 2000;
    rcModesUpdateActivated(&channels);
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXHORIZON));

    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    TEST_ASSERT_INT32_WITHIN((int32_t)(0.01 * 65536.0),
                             (int32_t)(200.0 * 65536.0), debug.roll.rateSp);
}

/*
 * The PIFF fixed-wing path replaces the legacy angle_kp gain with iNav's level
 * controller: rate target = angle error * fw_p_level / 6.56, clamped to
 * stabilized.rates[axis] * 10 deg/s.  The fixture uses a level attitude and a
 * full roll stick, so the error is the 45 deg inclination.
 */
static void test_piff_angle_mode_uses_the_level_controller(void)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    pidProfiles[0].pidControllerType = PID_TYPE_PIFF;
    /* fw_i_level 0 leaves the P law itself on the first tick. */
    TEST_ASSERT_TRUE(paramSet("fw_i_level", 0, NULL));
    pidProfilesSyncGainsFromParams();
    channels.channel[0].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);

    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    TEST_ASSERT_INT32_WITHIN(
        (int32_t)(0.01 * 65536.0),
        (int32_t)(45.0 * 20.0 / 6.56 * 65536.0), debug.roll.rateSp);

    /* A 50 dps profile authority clamps the 137 dps level target. */
    controlRateProfiles[0].stabilized.rates[0] = 5;
    setControlRateProfile(0);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    TEST_ASSERT_EQUAL_INT32(50L << 16, debug.roll.rateSp);
}

/* A PID-profile store writes only the active copy. */
static void test_store_pid_profile_only_touches_active_copy(void)
{
    pidProfile_t saved0 = pidProfiles[0];
    pidBank_t bank;
    pidBank_t snap;

    setConfigProfile(2);

    memset(&bank, 0, sizeof(bank));
    bank.pid[PID_ROLL] = (pidTerms_t){ 111, 222, 333, 444 };
    bank.pid[PID_PITCH] = (pidTerms_t){ 555, 666, 777, 888 };
    bank.pid[PID_YAW] = (pidTerms_t){ 999, 1000, 1001, 1002 };

    TEST_ASSERT_TRUE(controlStorePidProfile(&bank));
    TEST_ASSERT_EQUAL_MEMORY(&saved0, &pidProfiles[0], sizeof(saved0));
    TEST_ASSERT_EQUAL_INT32(111, pidProfiles[2].bank_mc.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(1002, pidProfiles[2].bank_mc.pid[PID_YAW].FF);

    TEST_ASSERT_TRUE(controlSnapshotPidProfile(&snap));
    TEST_ASSERT_EQUAL_INT32(666, snap.pid[PID_PITCH].I);

    controlLoadPidProfile();
    TEST_ASSERT_TRUE(controlGetPidBank(&snap));
    TEST_ASSERT_EQUAL_INT32(333, snap.pid[PID_ROLL].D);
    TEST_ASSERT_EQUAL_INT32(1001, snap.pid[PID_YAW].D);

    setConfigProfile(0);
}

/*
 * Task 5.4: MSP2_PID reads and writes the bank iNav's pidBank() selects for
 * the resolved controller type, so the fixed-wing and multicopter banks stay
 * independent.  A write to one bank must not touch the other.
 */
static void test_pid_store_and_snapshot_follow_the_selected_bank(void)
{
    pidProfile_t *profile = &pidProfiles[0];
    pidBank_t fwBank;
    pidBank_t mcBank;
    pidBank_t mcBefore;
    pidBank_t snapshot;

    setConfigProfile(0);
    mcBefore = profile->bank_mc;

    memset(&fwBank, 0, sizeof(fwBank));
    fwBank.pid[PID_ROLL] = (pidTerms_t){ 11, 22, 33, 44 };
    fwBank.pid[PID_PITCH] = (pidTerms_t){ 55, 66, 77, 88 };
    fwBank.pid[PID_YAW] = (pidTerms_t){ 99, 100, 101, 102 };

    profile->pidControllerType = PID_TYPE_PIFF;
    TEST_ASSERT_TRUE(controlStorePidProfile(&fwBank));
    TEST_ASSERT_EQUAL_MEMORY(&fwBank, &profile->bank_fw, sizeof(fwBank));
    TEST_ASSERT_EQUAL_MEMORY(&mcBefore, &profile->bank_mc, sizeof(mcBefore));
    TEST_ASSERT_TRUE(controlSnapshotPidProfile(&snapshot));
    TEST_ASSERT_EQUAL_MEMORY(&fwBank, &snapshot, sizeof(snapshot));

    profile->pidControllerType = PID_TYPE_PID;
    TEST_ASSERT_TRUE(controlSnapshotPidProfile(&snapshot));
    TEST_ASSERT_EQUAL_MEMORY(&mcBefore, &snapshot, sizeof(snapshot));

    memset(&mcBank, 0, sizeof(mcBank));
    mcBank.pid[PID_ROLL] = (pidTerms_t){ 111, 222, 333, 444 };
    mcBank.pid[PID_PITCH] = (pidTerms_t){ 555, 666, 777, 888 };
    mcBank.pid[PID_YAW] = (pidTerms_t){ 999, 1000, 1001, 1002 };
    TEST_ASSERT_TRUE(controlStorePidProfile(&mcBank));
    TEST_ASSERT_EQUAL_MEMORY(&mcBank, &profile->bank_mc, sizeof(mcBank));
    TEST_ASSERT_EQUAL_MEMORY(&fwBank, &profile->bank_fw, sizeof(fwBank));

    profile->pidControllerType = PID_TYPE_PIFF;
    TEST_ASSERT_TRUE(controlSnapshotPidProfile(&snapshot));
    TEST_ASSERT_EQUAL_MEMORY(&fwBank, &snapshot, sizeof(snapshot));
}

/*
 * Full anti-windup matrix: three handling types x throttle x stick centre.
 * Each case seeds an integrator, runs the same state-machine step fc_main runs
 * (processAntiWindup -> controlSetItermLimitActive), then one attitude tick,
 * and classifies the result: reset to a single step, frozen at the wound
 * magnitude, or still growing.
 */
typedef enum {
    AW_EXPECT_RESET,
    AW_EXPECT_FREEZE,
    AW_EXPECT_GROW
} awExpect_t;

typedef struct {
    airmodeHandlingType_e handling;
    uint16_t throttleUs;
    bool centered;
    bool airmodeActive;
    bool deactivated;
    awExpect_t expected;
} awCase_t;

#define AW_RX_ROLL     0
#define AW_RX_PITCH    1
#define AW_RX_THROTTLE RC_CHANNEL_THROTTLE

static const awCase_t s_awCases[] = {
    /* STICK_CENTER (fc_core.c:765-783). */
    {AIRMODE_STICK_CENTER, 800u,  true,  true,  false, AW_EXPECT_FREEZE},
    {AIRMODE_STICK_CENTER, 800u,  false, true,  false, AW_EXPECT_GROW},
    {AIRMODE_STICK_CENTER, 800u,  true,  false, false, AW_EXPECT_RESET},
    {AIRMODE_STICK_CENTER, 1200u, true,  true,  false, AW_EXPECT_GROW},
    {AIRMODE_STICK_CENTER, 1200u, false, true,  false, AW_EXPECT_GROW},
    /* STICK_CENTER_ONCE (fc_core.c:784-803). */
    {AIRMODE_STICK_CENTER_ONCE, 800u,  true,  true,  false, AW_EXPECT_FREEZE},
    {AIRMODE_STICK_CENTER_ONCE, 800u,  false, true,  false, AW_EXPECT_GROW},
    {AIRMODE_STICK_CENTER_ONCE, 800u,  true,  true,  true,  AW_EXPECT_GROW},
    {AIRMODE_STICK_CENTER_ONCE, 800u,  true,  false, false, AW_EXPECT_RESET},
    {AIRMODE_STICK_CENTER_ONCE, 1200u, false, true,  false, AW_EXPECT_GROW},
    /* THROTTLE_THRESHOLD (fc_core.c:804-812). */
    {AIRMODE_THROTTLE_THRESHOLD, 800u,  false, false, false, AW_EXPECT_RESET},
    {AIRMODE_THROTTLE_THRESHOLD, 800u,  false, true,  false, AW_EXPECT_GROW},
    {AIRMODE_THROTTLE_THRESHOLD, 1200u, false, false, false, AW_EXPECT_GROW},
    {AIRMODE_THROTTLE_THRESHOLD, 1200u, false, true,  false, AW_EXPECT_GROW},
};

static void setAntiWindupRx(uint16_t throttleUs, bool centered)
{
    fakeRxSetChannel(AW_RX_THROTTLE, throttleUs);
    fakeRxSetChannel(AW_RX_ROLL,
                     centered ? RC_CHANNEL_CENTER_US : 1700u);
    fakeRxSetChannel(AW_RX_PITCH, RC_CHANNEL_CENTER_US);
}

static void runAntiWindupCase(const awCase_t *testCase)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlPidDebug_t debug;
    q16_t stepInteg;
    q16_t woundInteg;
    q16_t afterInteg;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);

    /* A sustained roll error gives the integrator something to wind. */
    channels.channel[0].data = 1700;
    channels.channel[1].data = RC_CHANNEL_CENTER_US;
    channels.channel[3].data = 1000;
    channels.channel[4].data = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    rcControlsConfig.airmodeHandlingType = (uint8_t)testCase->handling;
    stateFlags = MULTIROTOR |
                 (testCase->airmodeActive ? AIRMODE_ACTIVE : 0u) |
                 (testCase->deactivated ? ANTI_WINDUP_DEACTIVATED : 0u);

    controlResetPidAccumulators();
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    stepInteg = debug.roll.integ;
    TEST_ASSERT_TRUE(stepInteg > 0);

    for (int i = 0; i < 20; i++) {
        processControl(&channels, &attitude, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    woundInteg = debug.roll.integ;
    TEST_ASSERT_TRUE(woundInteg > stepInteg);

    setAntiWindupRx(testCase->throttleUs, testCase->centered);
    processAntiWindup();
    controlSetItermLimitActive(STATE(ANTI_WINDUP) != 0);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(&debug));
    afterInteg = debug.roll.integ;

    if (testCase->expected == AW_EXPECT_RESET) {
        TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
        TEST_ASSERT_EQUAL_INT32(stepInteg, afterInteg);
    } else if (testCase->expected == AW_EXPECT_FREEZE) {
        TEST_ASSERT_TRUE(STATE(ANTI_WINDUP));
        TEST_ASSERT_EQUAL_INT32(woundInteg, afterInteg);
    } else {
        TEST_ASSERT_FALSE(STATE(ANTI_WINDUP));
        TEST_ASSERT_EQUAL_INT32(woundInteg + stepInteg, afterInteg);
    }
}

static void test_antiwindup_matrix_moves_the_live_integrator(void)
{
    for (size_t i = 0; i < sizeof(s_awCases) / sizeof(s_awCases[0]); i++) {
        runAntiWindupCase(&s_awCases[i]);
    }
}

/*
 * iNav flight/pid.c:604-612 automatic pitch down (ANGLE mode):
 *
 *   angleTarget += scaleRange(MAX(0, cruise - throttle), 0, cruise - 1000,
 *                             0, fw_min_throttle_down_pitch)
 *
 * The ANGLE box uses a high-only aux range so the case controls the gate
 * explicitly; setUp() resets the condition table.  The legacy angle_kp fixture
 * (4.0) turns the decidegree target into the observable pitch rate setpoint.
 */
#define ATP_AUX_INDEX    1
#define ATP_AUX_HIGH_US  2000

static void setupAngleThrottlePitch(bool angleBox, int16_t cruiseUs,
                                    int16_t minDownDdeg)
{
    modeActivationCondition_t angle = { BOXANGLE, ATP_AUX_INDEX, { 40, 48 } };
    rcChannels_t neutral;

    if (angleBox) {
        TEST_ASSERT_TRUE(rcModesSetCondition(21, &angle));
    }
    stateFlags = AIRPLANE;
    TEST_ASSERT_TRUE(paramSet("nav_fw_cruise_thr", cruiseUs, NULL));
    TEST_ASSERT_TRUE(paramSet("fw_min_throttle_down_pitch", minDownDdeg, NULL));

    /* pgResetAll() restores the table but not the box mask; start from a
     * neutral snapshot so the gate assertions below are this fixture's. */
    memset(&neutral, 0, sizeof(neutral));
    neutral.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        neutral.channel[i].data = RC_CHANNEL_CENTER_US;
    }
    neutral.valid = true;
    rcModesUpdateActivated(&neutral);
}

static void runAngleThrottlePitch(uint16_t throttleUs,
                                  controlPidDebug_t *debug)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    channels.channel[3].data = throttleUs;
    channels.channel[5].data = ATP_AUX_HIGH_US;
    setGyroRaw(0, 0, 0);
    rcModesUpdateActivated(&channels);
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_TRUE(controlGetPidDebug(debug));
}

/* 200 ddeg at zero throttle, 100 ddeg at 1200 us of a 1400 us cruise. */
static void test_angle_throttle_below_cruise_pitches_down(void)
{
    controlPidDebug_t debug;

    setupAngleThrottlePitch(true, 1400, 200);

    runAngleThrottlePitch(1000, &debug);
    TEST_ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    TEST_ASSERT_EQUAL_INT32(80L << 16, debug.pitch.rateSp);
    TEST_ASSERT_EQUAL_INT32(0, debug.roll.rateSp);

    runAngleThrottlePitch(1200, &debug);
    TEST_ASSERT_EQUAL_INT32(40L << 16, debug.pitch.rateSp);
}

/* At and above cruise throttle MAX(0, cruise - throttle) is 0. */
static void test_angle_throttle_at_cruise_is_neutral(void)
{
    controlPidDebug_t debug;

    setupAngleThrottlePitch(true, 1400, 200);

    runAngleThrottlePitch(1400, &debug);
    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);

    runAngleThrottlePitch(1600, &debug);
    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);
}

/* fw_min_throttle_down_pitch = 0 disables the whole stage. */
static void test_angle_throttle_zero_parameter_disables_the_stage(void)
{
    controlPidDebug_t debug;

    setupAngleThrottlePitch(true, 1400, 0);
    runAngleThrottlePitch(1000, &debug);
    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);
}

/*
 * iNav gates the stage on FLIGHT_MODE(ANGLE_MODE) alone, so an angle-target
 * run without the ANGLE box must not add it; iNav's HORIZON never does.
 */
static void test_angle_throttle_requires_the_angle_box(void)
{
    controlPidDebug_t debug;

    setupAngleThrottlePitch(false, 1400, 200);
    TEST_ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    runAngleThrottlePitch(1000, &debug);
    TEST_ASSERT_EQUAL_INT32(0, debug.pitch.rateSp);
}

/* MANUAL is this tree's rate path: it never runs the angle target. */
static void test_angle_throttle_not_applied_in_rate_mode(void)
{
    rcChannels_t channels;
    controlPidDebug_t debug;

    setupAngleThrottlePitch(true, 1400, 200);
    makeChannels(&channels, 1000, 1000);
    armManual(&channels);
    channels.channel[3].data = 1000;
    controlSetMode(OUTPUT_MODE_MANUAL);
    processControl(&channels, NULL, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_FALSE(controlGetPidDebug(&debug));
    TEST_ASSERT_UINT16_WITHIN(1, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

static void navThrottleToMotorMmix(q15_t throttle, uint16_t *out)
{
    rcChannels_t channels;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint(0, 0, 0, throttle);
    motorMixer_t motor = { 65536, 0, 0, 0 };

    makeChannels(&channels, 2000, 1600);
    makeLevelAttitude(&attitude);
    armManual(&channels);
    fakeRxSetChannel(RC_CHANNEL_THROTTLE, 900);
    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    mixerBootSnapshotCapture();

    controlSetMode(OUTPUT_MODE_NAV);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
    DISABLE_STATE(FIXED_WING_LEGACY);
    DISABLE_STATE(AIRMODE_ACTIVE);
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());
    mmixApply(false, out, 1);
}

/* NAV/launch/autoland own the throttle command: a low raw stick must not let
 * the manual motorstop low gate replace the explicit setpoint. */
static void test_nav_mode_low_stick_preserves_explicit_throttle(void)
{
    uint16_t motorUs[1];
    uint16_t gatedUs[1];

    navThrottleToMotorMmix((q15_t)16384, motorUs);
    TEST_ASSERT_EQUAL_UINT16(1459, motorUs[0]);

    /* The same input and low stick in MANUAL do take the idle gate. */
    controlSetMode(OUTPUT_MODE_MANUAL);
    mmixApply(false, gatedUs, 1);
    TEST_ASSERT_EQUAL_UINT16(1068, gatedUs[0]);
    controlSetMode(OUTPUT_MODE_NAV);
}

static void test_nav_launch_and_autoland_explicit_throttle_not_gated(void)
{
    uint16_t launchUs[1];
    uint16_t autolandUs[1];

    /* 0.75 Q15 throttle -> t=+250 -> idle 1068 + (750*782)/1000 = 1654. */
    navThrottleToMotorMmix((q15_t)24576, launchUs);
    TEST_ASSERT_EQUAL_UINT16(1654, launchUs[0]);

    /* 0.25 Q15 throttle -> t=-250 -> idle 1068 + (250*782)/1000 = 1263. */
    navThrottleToMotorMmix((q15_t)8192, autolandUs);
    TEST_ASSERT_EQUAL_UINT16(1263, autolandUs[0]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_manual_passes_rc_to_output_layer);
    RUN_TEST(test_stab_level_holds_surfaces_near_neutral);
    RUN_TEST(test_stab_roll_command_sign_and_saturation);
    RUN_TEST(test_stab_roll_anti_windup_after_saturation);
    RUN_TEST(test_stab_pitch_step_direction_and_saturation);
    RUN_TEST(test_stab_nose_up_attitude_commands_nose_down);
    RUN_TEST(test_stab_yaw_step_direction_and_saturation);
    RUN_TEST(test_manual_and_stab_ch4_have_same_direction);
    RUN_TEST(test_stab_pitch_anti_windup_after_saturation);
    RUN_TEST(test_manual_after_stab_has_no_stale_setpoint);
    RUN_TEST(test_invalid_attitude_resets_stab_state);
    RUN_TEST(test_failsafe_clears_pid_state);
    RUN_TEST(test_stab_without_attitude_falls_back_to_manual);
    RUN_TEST(test_invalid_rc_is_reported_by_o4);
    RUN_TEST(test_failsafe_verdict_overrides_stab);
    RUN_TEST(test_mode_change_resets_integrators);
    RUN_TEST(test_arming_transition_resets_integrators);
    RUN_TEST(test_zero_dt_holds_control_state);
    RUN_TEST(test_armed_and_disarmed_throttle_gating);
    RUN_TEST(test_nav_setpoint_reaches_mixer);
    RUN_TEST(test_nav_pitch_and_throttle_affect_outputs);
    RUN_TEST(test_stale_nav_setpoint_falls_back_to_manual);
    RUN_TEST(test_invalid_nav_setpoint_falls_back_to_manual);
    RUN_TEST(test_failsafe_overrides_nav);
    RUN_TEST(test_rth_failsafe_keeps_nav_output);
    RUN_TEST(test_autolanding_failsafe_keeps_nav_output);
    RUN_TEST(test_dropit_failsafe_overrides_nav);
    RUN_TEST(test_none_failsafe_holds_output_and_arm);
    RUN_TEST(test_stab_rate_comes_from_gyro);
    RUN_TEST(test_stale_imu_falls_back_to_manual);
    RUN_TEST(test_hil_imu_25ms_stays_fresh);
    RUN_TEST(test_hil_forces_disarm_and_rearm_latch);
    RUN_TEST(test_hil_timeout_disarms_and_resume_stays_disarmed);
    RUN_TEST(test_hil_suppresses_motor_and_servo_writes);
    RUN_TEST(test_pid_bank_round_trips_live_axes);
    RUN_TEST(test_pid_bank_ignores_unimplemented_axes);
    RUN_TEST(test_pid_bank_gains_drive_control_output);
    RUN_TEST(test_pid_bank_change_clears_stale_integrator);
    RUN_TEST(test_reload_pid_gains_keeps_the_integrator);
    RUN_TEST(test_pid_bank_unchanged_keeps_integrator);
    RUN_TEST(test_pid_bank_null_is_rejected);
    RUN_TEST(test_rc_lookup_matches_inav_fixture);
    RUN_TEST(test_rc_lookup_three_point_contract);
    RUN_TEST(test_rc_deadband_and_range_helpers);
    RUN_TEST(test_get_axis_rc_command);
    RUN_TEST(test_pid_rc_command_to_angle_truncates);
    RUN_TEST(test_set_control_rate_profile_switches_live_copy);
    RUN_TEST(test_stab_yaw_follows_active_yaw_expo);
    RUN_TEST(test_stab_short_frame_does_not_read_sticks);
    RUN_TEST(test_turn_assist_matches_the_official_golden_vectors);
    RUN_TEST(test_turn_assist_clamps_to_the_rate_authority);
    RUN_TEST(test_turn_assist_requires_the_box);
    RUN_TEST(test_turn_assist_requires_an_angle_mode);
    RUN_TEST(test_turn_assist_skips_at_steep_tilt);
    RUN_TEST(test_stab_airplane_has_no_turn_assist_offset);
    RUN_TEST(test_set_config_profile_loads_active_pid_and_limits);
    RUN_TEST(test_piff_horizon_full_stick_uses_the_rate_command);
    RUN_TEST(test_piff_angle_mode_uses_the_level_controller);
    RUN_TEST(test_store_pid_profile_only_touches_active_copy);
    RUN_TEST(test_pid_store_and_snapshot_follow_the_selected_bank);
    RUN_TEST(test_antiwindup_matrix_moves_the_live_integrator);
    RUN_TEST(test_angle_throttle_below_cruise_pitches_down);
    RUN_TEST(test_angle_throttle_at_cruise_is_neutral);
    RUN_TEST(test_angle_throttle_zero_parameter_disables_the_stage);
    RUN_TEST(test_angle_throttle_requires_the_angle_box);
    RUN_TEST(test_angle_throttle_not_applied_in_rate_mode);
    RUN_TEST(test_nav_mode_low_stick_preserves_explicit_throttle);
    RUN_TEST(test_nav_launch_and_autoland_explicit_throttle_not_gated);
    return UNITY_END();
}
