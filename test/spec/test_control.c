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
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "attitude/attitude.h"
#include "config/param.h"
#include "config/pg.h"
#include "control/control.h"
#include "fake_clock.h"
#include "hal_pwm.h"
#include "mock_pwm.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

#define DUTY_AT_50HZ(us) \
    ((uint32_t)(((uint64_t)(us) * 65536ULL) / 20000ULL))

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

bool sensorBusGetImu(imuSample_t *out)
{
    if (!s_imuSampleValid || out == NULL) {
        return false;
    }
    *out = s_imuSample;
    return true;
}

static uint16_t pulseUs(uint8_t index)
{
    return (uint16_t)((mockPwmLedcDuty(index) * 20000ULL + 32768ULL) /
                      65536ULL);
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

static void makeChannels(rcChannels_t *channels, uint16_t armUs,
                         uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        channels->us[i] = RC_CHANNEL_CENTER_US;
    }
    channels->us[2] = throttleUs;
    channels->us[4] = armUs;
    channels->valid = true;
    channels->lastUpdateMs = fakeClockNowMs();
}

static void makeLevelAttitude(attitudeSnapshot_t *attitude)
{
    memset(attitude, 0, sizeof(*attitude));
    attitude->timestampMs = fakeClockNowMs();
    attitude->valid = true;
}

static void makeInactiveVerdict(failsafeVerdict_t *verdict)
{
    memset(verdict, 0, sizeof(*verdict));
    verdict->state = FAILSAFE_STATE_OK;
}

static void processControl(const rcChannels_t *rc,
                           const attitudeSnapshot_t *attitude,
                           const failsafeVerdict_t *verdict, uint32_t dtUs)
{
    controlProcess(rc, attitude, verdict, dtUs);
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

static void armManual(rcChannels_t *channels,
                      const failsafeVerdict_t *verdict)
{
    controlSetMode(OUTPUT_MODE_MANUAL);
    channels->us[4] = 1000;
    processControl(channels, NULL, verdict, CONTROL_DT_US);
    channels->us[4] = 2000;
    processControl(channels, NULL, verdict, CONTROL_DT_US);
}

static void assertFailsafePulses(void)
{
    for (uint8_t i = 0; i < FC_PWM_CHANNELS; i++) {
        TEST_ASSERT_EQUAL_UINT16(
            (uint16_t)(i == FC_THROTTLE_INDEX ? FC_THROTTLE_ZERO_US
                                              : FC_FAILSAFE_US),
            pulseUs(i));
    }
}

void setUp(void)
{
    halPwmDeinit();
    mockPwmReset();
    (void)paramInit();
    pgResetAll();
    fakeClockReset(1000U);
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_imuSample.timestampMs = fakeClockNowMs();
    s_imuSampleValid = true;
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(controlInit());
    controlSetMode(OUTPUT_MODE_MANUAL);
}

void tearDown(void)
{
}

/* MANUAL hands the RC channels to the output layer with ctl == NULL. */
static void test_manual_passes_rc_to_output_layer(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    armManual(&channels, &verdict);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.us[0] = 2000;
    channels.us[1] = 2000;
    channels.us[2] = 1600;
    channels.us[3] = 2000;
    channels.us[4] = 2000;
    processControl(&channels, NULL, &verdict, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_YAW_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUs(FC_UNUSED_INDEX));
}

/* STAB with level attitude and centred sticks holds every surface at neutral. */
static void test_stab_level_holds_surfaces_near_neutral(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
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
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));

    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }

    /* roll limit 45 deg over the 45 deg profile normalisation: +500 us. */
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

/*
 * A saturated roll command must not wind the integrator past the axis
 * authority clamp (45 deg). Reversing the stick has to leave the rail at once
 * instead of waiting for an integrator charged to the module-wide 100.
 */
static void test_stab_roll_anti_windup_after_saturation(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    channels.us[0] = 1000;
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) < 1700);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) < FC_FAILSAFE_US);
}

/* Positive pitch stick pitches up; the output saturates at the 30 deg limit. */
static void test_stab_pitch_step_direction_and_saturation(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    uint16_t first;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[1] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    first = pulseUs(FC_PITCH_INDEX);
    TEST_ASSERT_TRUE(first > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) > first);

    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    /* pitch limit 30 deg over the 30 deg profile normalisation: +500 us. */
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    channels.us[1] = 1000;
    for (int i = 0; i < 200; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < FC_FAILSAFE_US);
}

/* Positive yaw stick produces a positive yaw command up to the rate limit. */
static void test_stab_yaw_step_direction_and_saturation(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    uint16_t first;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[3] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    first = pulseUs(FC_YAW_INDEX);
    TEST_ASSERT_TRUE(first > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));

    for (int i = 0; i < 10; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_YAW_INDEX) > first);

    for (int i = 0; i < 800; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    /* yaw rate limit 100 dps over the mixer's 200 dps normalisation: +250 us. */
    TEST_ASSERT_UINT16_WITHIN(2, 1750, pulseUs(FC_YAW_INDEX));

    channels.us[3] = 1000;
    for (int i = 0; i < 800; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_YAW_INDEX) < FC_FAILSAFE_US);
}

/* The pitch axis uses its own 30 deg authority for anti-windup. */
static void test_stab_pitch_anti_windup_after_saturation(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[1] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_PITCH_INDEX));

    channels.us[1] = 1000;
    for (int i = 0; i < 120; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < 1600);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_PITCH_INDEX) < FC_FAILSAFE_US);
}

/* Switching to MANUAL uses the sticks, never the last STAB command. */
static void test_manual_after_stab_has_no_stale_setpoint(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    channels.us[0] = FC_FAILSAFE_US;
    controlSetMode(OUTPUT_MODE_MANUAL);
    processControl(&channels, NULL, &verdict, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* An invalid attitude drops to manual and clears the STAB integrators. */
static void test_invalid_attitude_resets_stab_state(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    attitude.valid = false;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_STAB, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));

    attitude.valid = true;
    channels.us[0] = FC_FAILSAFE_US;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* Failsafe holds safe pulses and clears the PID state for the next arm. */
static void test_failsafe_clears_pid_state(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 400; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_UINT16_WITHIN(2, 2000, pulseUs(FC_ROLL_INDEX));

    verdict.request.rcLost = true;
    verdict.state = FAILSAFE_STATE_FAILSAFE;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertFailsafePulses();

    makeInactiveVerdict(&verdict);
    channels.us[4] = 1000;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    channels.us[4] = 2000;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.us[0] = FC_FAILSAFE_US;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* STAB without an attitude snapshot falls back to manual, never failsafe. */
static void test_stab_without_attitude_falls_back_to_manual(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.us[0] = 2000;
    attitude.valid = false;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));

    /* NULL is treated exactly like an invalid snapshot. */
    channels.us[0] = 1000;
    processControl(&channels, NULL, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1000, pulseUs(FC_ROLL_INDEX));
}

/* Invalid RC in STAB falls back to MANUAL and requests failsafe. */
static void test_invalid_rc_falls_back_to_manual(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);

    controlSetMode(OUTPUT_MODE_STAB);
    channels.valid = false;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    assertFailsafePulses();
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    /* A fresh frame does not silently restore STAB. */
    channels.valid = true;
    channels.lastUpdateMs = fakeClockNowMs();
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
}

/* A latched failsafe verdict overrides a healthy STAB loop. */
static void test_failsafe_verdict_overrides_stab(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 20; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);

    verdict.request.rcLost = true;
    verdict.state = FAILSAFE_STATE_FAILSAFE;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertFailsafePulses();
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_STAB, controlGetMode());
}

/* A mode change clears the integrator so re-entering STAB has no bump. */
static void test_mode_change_resets_integrators(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    uint16_t freshPulse;
    uint16_t woundPulse;
    uint16_t resetPulse;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    freshPulse = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(freshPulse > FC_FAILSAFE_US);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    woundPulse = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(woundPulse > (uint16_t)(freshPulse + 50));

    controlSetMode(OUTPUT_MODE_MANUAL);
    processControl(&channels, NULL, &verdict, CONTROL_DT_US);
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    resetPulse = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_UINT16_WITHIN(2, freshPulse, resetPulse);
}

/* Disarming and re-arming also clears the integrator. */
static void test_arming_transition_resets_integrators(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    uint16_t freshPulse;
    uint16_t rearmPulse;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    freshPulse = pulseUs(FC_ROLL_INDEX);

    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) >
                     (uint16_t)(freshPulse + 50));

    channels.us[4] = 1000;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.us[4] = 2000;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    rearmPulse = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_UINT16_WITHIN(2, freshPulse, rearmPulse);
}

/* Zero dt must hold the integrator and the derivative state. */
static void test_zero_dt_holds_control_state(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    uint16_t first;
    uint16_t second;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    processControl(&channels, &attitude, &verdict, 0);
    first = pulseUs(FC_ROLL_INDEX);
    processControl(&channels, &attitude, &verdict, 0);
    second = pulseUs(FC_ROLL_INDEX);

    TEST_ASSERT_TRUE(first > FC_FAILSAFE_US);
    TEST_ASSERT_EQUAL_UINT16(first, second);
}

/* Throttle follows the stick only while armed. */
static void test_armed_and_disarmed_throttle_gating(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;

    makeChannels(&channels, 1000, 1600);
    makeInactiveVerdict(&verdict);
    controlSetMode(OUTPUT_MODE_MANUAL);

    processControl(&channels, NULL, &verdict, CONTROL_DT_US);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUs(FC_THROTTLE_INDEX));

    channels.us[4] = 2000;
    processControl(&channels, NULL, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* NAV uses the handed setpoint and reaches the mixer through the PID path. */
static void test_nav_setpoint_reaches_mixer(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0, 0);

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 200; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_PITCH_INDEX));
}

/* NAV pitch and throttle commands change the corresponding outputs. */
static void test_nav_pitch_and_throttle_affect_outputs(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint(0, (q16_t)(30L << 16), 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 300; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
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
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_NAV);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());

    channels.us[0] = 2000;
    channels.us[1] = 1500;
    channels.us[2] = 1600;
    processControl(&channels, &attitude, &verdict,
                   (CONTROL_NAV_TIMEOUT_MS + 10U) * 1000U);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* An explicitly invalid NAV setpoint falls back before touching the mixer. */
static void test_invalid_nav_setpoint_falls_back_to_manual(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    nav.valid = false;
    controlSetMode(OUTPUT_MODE_NAV);
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_MANUAL, controlGetMode());
    TEST_ASSERT_EQUAL_UINT16(1600, pulseUs(FC_THROTTLE_INDEX));
}

/* Failsafe still overrides a healthy NAV loop. */
static void test_failsafe_overrides_nav(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    controlSetpoint_t nav = makeNavSetpoint((q16_t)(30L << 16), 0, 0,
                                            (q15_t)16384);

    makeChannels(&channels, 2000, 1600);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_NAV);
    for (int i = 0; i < 20; i++) {
        controlSetNavSetpoint(&nav);
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > FC_FAILSAFE_US);

    verdict.request.rcLost = true;
    verdict.state = FAILSAFE_STATE_FAILSAFE;
    controlSetNavSetpoint(&nav);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertFailsafePulses();
    TEST_ASSERT_EQUAL_INT(OUTPUT_MODE_NAV, controlGetMode());
}

/* The rate PID measurement is the gyro sample, not the Euler difference. */
static void test_stab_rate_comes_from_gyro(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    setGyroRaw(1638, 1638, 1638);
    armManual(&channels, &verdict);

    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    /* ~100 dps on every axis with a level, unchanging Euler snapshot:
     * the Euler difference would be zero and leave the surfaces at 1500. */
    TEST_ASSERT_UINT16_WITHIN(3, 1444, pulseUs(FC_ROLL_INDEX));
    TEST_ASSERT_UINT16_WITHIN(3, 1416, pulseUs(FC_PITCH_INDEX));
    TEST_ASSERT_UINT16_WITHIN(3, 1425, pulseUs(FC_YAW_INDEX));
}

/* A stale or absent IMU sample falls back to manual, never failsafe. */
static void test_stale_imu_falls_back_to_manual(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    s_imuSample.timestampMs = fakeClockNowMs() - 20U;
    controlSetMode(OUTPUT_MODE_STAB);
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    s_imuSample.timestampMs = fakeClockNowMs() - 21U;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    s_imuSampleValid = false;
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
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
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    pidBank_t bank;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);

    /* Zero roll gains: the stick builds a setpoint but the loop cannot act. */
    memset(&bank, 0, sizeof(bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));

    /* A live P gain moves the surface on the very next step. */
    bank.pid[PID_ROLL].P = (q16_t)32768;
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) >
                     (uint16_t)(FC_FAILSAFE_US + 100));
}

/* Changing a gain clears that axis' integral state (service reset rule). */
static void test_pid_bank_change_clears_stale_integrator(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    pidBank_t bank;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    TEST_ASSERT_TRUE(pulseUs(FC_ROLL_INDEX) > (uint16_t)(FC_FAILSAFE_US + 50));

    memset(&bank, 0, sizeof(bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);

    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US, pulseUs(FC_ROLL_INDEX));
}

/* Rewriting the unchanged bank must not disturb the running loop. */
static void test_pid_bank_unchanged_keeps_integrator(void)
{
    rcChannels_t channels;
    failsafeVerdict_t verdict;
    attitudeSnapshot_t attitude;
    pidBank_t bank;
    uint16_t wound;
    uint16_t after;

    makeChannels(&channels, 1000, 1000);
    makeInactiveVerdict(&verdict);
    makeLevelAttitude(&attitude);
    armManual(&channels, &verdict);

    channels.us[0] = 2000;
    controlSetMode(OUTPUT_MODE_STAB);
    for (int i = 0; i < 100; i++) {
        processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
    }
    wound = pulseUs(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(wound > (uint16_t)(FC_FAILSAFE_US + 50));

    TEST_ASSERT_TRUE(controlGetPidBank(&bank));
    TEST_ASSERT_TRUE(controlSetPidBank(&bank));
    processControl(&channels, &attitude, &verdict, CONTROL_DT_US);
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

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_manual_passes_rc_to_output_layer);
    RUN_TEST(test_stab_level_holds_surfaces_near_neutral);
    RUN_TEST(test_stab_roll_command_sign_and_saturation);
    RUN_TEST(test_stab_roll_anti_windup_after_saturation);
    RUN_TEST(test_stab_pitch_step_direction_and_saturation);
    RUN_TEST(test_stab_yaw_step_direction_and_saturation);
    RUN_TEST(test_stab_pitch_anti_windup_after_saturation);
    RUN_TEST(test_manual_after_stab_has_no_stale_setpoint);
    RUN_TEST(test_invalid_attitude_resets_stab_state);
    RUN_TEST(test_failsafe_clears_pid_state);
    RUN_TEST(test_stab_without_attitude_falls_back_to_manual);
    RUN_TEST(test_invalid_rc_falls_back_to_manual);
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
    RUN_TEST(test_stab_rate_comes_from_gyro);
    RUN_TEST(test_stale_imu_falls_back_to_manual);
    RUN_TEST(test_pid_bank_round_trips_live_axes);
    RUN_TEST(test_pid_bank_ignores_unimplemented_axes);
    RUN_TEST(test_pid_bank_gains_drive_control_output);
    RUN_TEST(test_pid_bank_change_clears_stale_integrator);
    RUN_TEST(test_pid_bank_unchanged_keeps_integrator);
    RUN_TEST(test_pid_bank_null_is_rejected);
    return UNITY_END();
}
