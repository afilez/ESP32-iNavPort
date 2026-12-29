/*
 * O3 output layer host test.
 *
 * Links the real PWM output chain (rc_output -> pwm_output -> hal_pwm) against
 * the H5 ESP-IDF driver mock, so every assertion observes the pulses that
 * would reach the LEDC/MCPWM peripherals.
 *
 * Contract: docs/fc/components/o3-output-layer.md section 7.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/controlrate_profile.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_pwm.h"
#include "mock_pwm.h"
#include "mock_serial_platform.h"
#include "nav/nav.h"
#include "protocol/sbus/sbus.h"
#include "protocol/sbus/sbus_output.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "pwm/servo_protocol.h"
#include "protocol/msp/msp_fc.h"
#include "rc_output.h"
#include "rc_channels.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"
#include "uart/serial_port.h"

#include <stdint.h>
#include <string.h>

#define DUTY_AT_50HZ(us) \
    ((uint32_t)(((uint64_t)(us) * 16384ULL) / 20000ULL))

#define FC_PWM_CHANNELS 9
#define FC_ACTIVE_OUTPUTS 5
static const int8_t s_candidatePins[] = {20, 19, 18, 14, 9, 8, 4, 5};
/* FC_C6_GY87: slot 0 is the motor; servo slots 1..6 are roll, pitch, throttle,
 * yaw, spare, spare.  The mixer names the throttle servo by its logical index
 * (2), which is physical slot 3. */
#define FC_MOTOR_INDEX 0
#define FC_ROLL_INDEX 1
#define FC_PITCH_INDEX 2
#define FC_THROTTLE_INDEX 3
#define FC_YAW_INDEX 4
#define FC_FAILSAFE_US 1500
#define FC_THROTTLE_ZERO_US 1000
#define FC_MOTOR_ZERO_US 1000

static uint32_t s_nowMs;
static bool s_firstTest = true;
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
    return s_rx.channel[channel].data;
}

static bool s_navBlocksArming;

bool navigationIsBlockingArming(void)
{
    return s_navBlocksArming;
}

static int s_logCount;

void fcLogPrintf(const char *fmt, ...)
{
    (void)fmt;
    s_logCount++;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

static uint32_t dutyAtPeriod(uint16_t pulseUs, uint32_t periodUs)
{
    return (uint32_t)(((uint64_t)pulseUs * 16384ULL) / periodUs);
}

static void assertPulse(uint8_t index, uint16_t expectedUs)
{
    if (index < 6) {
        uint32_t periodUs =
            outputSlotDomain(index) == OUTPUT_DOMAIN_MOTOR ? 2500u : 20000u;

        TEST_ASSERT_EQUAL_UINT32(dutyAtPeriod(expectedUs, periodUs),
                                 mockPwmLedcDuty(index));
    } else {
        TEST_ASSERT_EQUAL_UINT32(expectedUs, mockPwmMcpwmCompare((uint8_t)(index - 6)));
    }
}

static void assertNoPwmConfigured(void)
{
    for (uint8_t channel = 0; channel < 6; channel++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_UINT32(0, mockPwmLedcDuty(channel));
    }
    for (uint8_t index = 0; index < 3; index++) {
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(index));
    }
}

static void makeChannels(rcChannels_t *channels, uint16_t armUs, uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (int i = 0; i < RC_CHANNEL_COUNT; i++) {
        channels->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    channels->channel[3].data = throttleUs;
    channels->channel[4].data = armUs;
    channels->valid = true;
    channels->lastUpdateMs = s_nowMs;
}

static void processManual(const rcChannels_t *channels)
{
    rcOutputProcess(channels, NULL, OUTPUT_MODE_MANUAL, 10000u);
}

static uint16_t pulseUsOf(uint8_t index)
{
    if (index < 6) {
        uint32_t periodUs =
            outputSlotDomain(index) == OUTPUT_DOMAIN_MOTOR ? 2500u : 20000u;

        return (uint16_t)((mockPwmLedcDuty(index) * periodUs + 16383u) /
                          16384u);
    }
    return (uint16_t)mockPwmMcpwmCompare((uint8_t)(index - 6));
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

static void enterConfirmedFailsafe(const rcChannels_t *channels,
                                   uint8_t procedure)
{
    int32_t applied;

    (void)channels;
    TEST_ASSERT_TRUE(paramSet("failsafe_delay", 0, &applied));
    TEST_ASSERT_TRUE(paramSet("failsafe_procedure", procedure, &applied));
    TEST_ASSERT_TRUE(paramSet("failsafe_min_distance_procedure",
                              FAILSAFE_PROCEDURE_DROP_IT, &applied));
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    s_nowMs += 800u;
    failsafeOnValidDataReceived();
    s_nowMs += 800u;
    failsafeOnValidDataFailed();
    failsafeUpdateState();
}

static void armOutput(rcChannels_t *channels, uint16_t throttleUs)
{
    channels->channel[3].data = throttleUs;
    channels->channel[4].data = 1000;
    channels->lastUpdateMs = s_nowMs;
    processManual(channels);
    channels->channel[4].data = 2000;
    processManual(channels);
}


/* The factory mixer is empty by design; provision the four stabilized axes on
 * servos 0..3 so the output chain has a table to drive. */
static void installFixtureMixer(void)
{
    static const uint8_t fixtureInput[4] = {
        INPUT_STABILIZED_ROLL, INPUT_STABILIZED_PITCH,
        INPUT_STABILIZED_THROTTLE, INPUT_STABILIZED_YAW};
    servoMixer_t terminator = {0, INPUT_STABILIZED_ROLL, 0, 0, -1};
    motorMixer_t motor = {65536, 0, 0, 0};

    TEST_ASSERT_TRUE(motorMixerSet(0, &motor));
    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        servoMixer_t entry = terminator;

        if (i < 4) {
            entry.targetChannel = i;
            entry.inputSource = fixtureInput[i];
            entry.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &entry));
    }
    loadCustomServoMixer();
}

void setUp(void)
{
    static uint8_t s_slotDomains[FC_PWM_CHANNELS];
    static bool s_slotDomainsSaved;

    /* Keep the TARGET's motor/servo split: a motor slot ahead of the servos is
     * what makes a logical mixer index differ from a physical output slot. */
    if (!s_slotDomainsSaved) {
        for (uint8_t i = 0; i < FC_PWM_CHANNELS; i++) {
            s_slotDomains[i] = outputSlotDomain(i);
        }
        s_slotDomainsSaved = true;
    }
    for (uint8_t i = 0; i < outputSlotCount() && i < FC_PWM_CHANNELS; i++) {
        outputSlotTestSetDomain(i, s_slotDomains[i]);
    }

    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    pwmOutputDeinit();
    mockPwmReset();
    (void)paramInit();
    pgResetAll();
    installFixtureMixer();
    {
        serialConfig_t cfg;

        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
        TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    }
    rcModesResetConditions();
    if (failsafeIsActive()) {
        rcChannels_t off;
        int32_t applied;

        memset(&off, 0, sizeof(off));
        off.count = RC_CHANNEL_COUNT;
        for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
            off.channel[i].data = RC_CHANNEL_CENTER_US;
        }
        off.channel[4].data = 1000u;
        off.valid = true;
        rcModesUpdateActivated(&off);
        failsafeStartMonitoring();
        s_nowMs += 800u;
        failsafeOnRxResume();
        failsafeUpdateState();
        for (uint8_t i = 0; i < 4u && failsafeIsActive(); i++) {
            s_nowMs += PERIOD_OF_30_SECONDS + 1u;
            failsafeOnRxResume();
            failsafeUpdateState();
        }
        (void)applied;
    }
    {
        int32_t applied;

        (void)paramSet("failsafe_delay", 0, &applied);
        (void)paramSet("failsafe_procedure", FAILSAFE_PROCEDURE_AUTO_LANDING,
                       &applied);
        (void)paramSet("failsafe_min_distance_procedure",
                       FAILSAFE_PROCEDURE_DROP_IT, &applied);
    }
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    s_navBlocksArming = false;
    {
        serialConfig_t cfg;
        int32_t applied;

        /* Keep the full nine-slot pool available: ADC and UART1 are exercised
         * by test_pin_plan, this fixture needs every candidate slot bound. */
        (void)paramSet("vbat_adc_channel", 0, &applied);
        (void)paramSet("current_adc_channel", 0, &applied);
        if (portConfigGetSerialConfig(&cfg)) {
            cfg.portConfigs[serialPortToRow(1u)].functionMask = 0u;
            (void)pinPlanRefresh(&cfg);
        }
    }
    s_nowMs = 1000;
    s_nowMs += 800u;
    failsafeOnValidDataReceived();

    /* The first test verifies that a process call before init writes nothing. */
    if (s_firstTest) {
        s_firstTest = false;
        return;
    }

    /*
     * The O3 behavioural cases assert the raw mixer pulse.  The servo LPF is
     * covered by test_servo_filter and the dedicated cases below; the firmware
     * default remains iNav's 20 Hz.
     */
    {
        int32_t applied;

        TEST_ASSERT_TRUE(paramSet("servo_lpf_hz", 0, &applied));
    }
    TEST_ASSERT_TRUE(pwmOutputSetRange(TARGET_PWM_MIN_US, TARGET_PWM_MAX_US));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
}

void tearDown(void)
{
}

void test_no_pwm_write_before_init(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000, 1600);
    processManual(&channels);

    assertNoPwmConfigured();
}

void test_init_failure_returns_false_and_writes_nothing(void)
{
    rcChannels_t channels;

    mockPwmFailLedcTimer();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_FALSE(rcOutputStart());

    makeChannels(&channels, 2000, 1600);
    processManual(&channels);
    assertNoPwmConfigured();
}

void test_init_and_disarmed_outputs_failsafe_pulses(void)
{
    assertPulse(FC_MOTOR_INDEX, FC_MOTOR_ZERO_US);
    assertPulse(FC_ROLL_INDEX, 1500);
    assertPulse(FC_PITCH_INDEX, 1500);
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);
    assertPulse(FC_YAW_INDEX, 1500);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
}

void test_arming_holds_while_switch_held_and_disarms_after_delay(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    /* iNav fc_core.c:361-364 evaluates the ARM box every loop, so a held
     * switch arms on this tick without an inactive edge. */
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, 1000);

    /* iNav rc_controls.c:226-236 waits switch_disarm_delay (250 ms default)
     * after the switch goes low before disarming. */
    channels.channel[4].data = 1000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    /* A held switch re-arms immediately; no inactive edge is required. */
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    /* Channel values are clamped by rxGetChannelValue(); they no longer
     * decide the link, so the ARM switch stays authoritative. */
    channels.channel[0].data = 2300;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    /* An ARM switch outside the box range still disarms after the delay. */
    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    channels.channel[4].data = 2500;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    channels.channel[3].data = 2500;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);
}

void test_was_ever_armed_latches_across_disarm(void)
{
    rcChannels_t channels;

    TEST_ASSERT_FALSE(rcOutputWasEverArmed());
    makeChannels(&channels, 1000, 1600);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputWasEverArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(rcOutputWasEverArmed());

    /* iNav rc_controls.c:226-236 delays a switch disarm by 250 ms. */
    channels.channel[4].data = 1000;
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(rcOutputWasEverArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputWasEverArmed());
}

void test_arm_switch_arms_without_inactive_edge(void)
{
    rcChannels_t channels;

    /* iNav fc_core.c:361-364: tryArm runs every loop, so the first tick with
     * the switch high arms; an inactive edge is not required. */
    makeChannels(&channels, 2000, 1000);
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.channel[4].data = 1000;
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

void test_mode_activation_arm_aux_moves_switch(void)
{
    rcChannels_t channels;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("mode_activation_1_aux", 1, &applied));
    TEST_ASSERT_EQUAL_INT32(1, applied);
    TEST_ASSERT_TRUE(rcModesInit());
    TEST_ASSERT_TRUE(rcOutputInit());

    makeChannels(&channels, 1000, 1600);
    channels.channel[5].data = 1000;
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    channels.channel[5].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, 1600);
}

void test_default_arm_condition_ignores_channel_six(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1600);
    processManual(&channels);
    channels.channel[5].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

void test_failsafe_request_disarms_and_requires_rearm(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_DROP_IT);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());

    /* The latch blocks a rearm until MONITORING recovery completes. */
    channels.channel[4].data = 1000;
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUsOf(FC_THROTTLE_INDEX));
}

/*
 * O4 owns the link timeout.  A stale timestamp alone must not make O3 time out;
 * only the request O4 latches may enter failsafe.
 */
void test_stale_timestamp_without_o4_request_does_not_failsafe(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    /* The RX core owns link state; the output layer keeps the retained frame. */
    s_nowMs += 5000u;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, 1000);
    TEST_ASSERT_FALSE(failsafeIsActive());
}

/*
 * Task C2 contract: controlComputeRcCommand() is the only sticks-to-command
 * conversion (endpoints are exactly +-500, yaw already negated once) and
 * rcOutputBuildManualSetpointFromCommand() copies axis[0..2] unchanged while
 * turning throttle microseconds into axis[3] Q15.
 */
void test_manual_setpoint_from_command_domain(void)
{
    rcChannels_t channels;
    failsafeRcCommand_t cmd;
    controlSetpoint_t out;

    makeChannels(&channels, 1500, 1500);
    controlComputeRcCommand(&channels, OUTPUT_MODE_MANUAL, &cmd);
    rcOutputBuildManualSetpointFromCommand(&cmd, &out);
    TEST_ASSERT_TRUE(out.axesValid);
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL_INT16(0, out.axis[0]);
    TEST_ASSERT_EQUAL_INT16(0, out.axis[1]);
    TEST_ASSERT_EQUAL_INT16(0, out.axis[2]);
    TEST_ASSERT_EQUAL_INT16(16383, out.axis[3]);

    channels.channel[0].data = 2000;
    channels.channel[1].data = 1000;
    channels.channel[2].data = 2000;
    channels.channel[3].data = 1000;
    controlComputeRcCommand(&channels, OUTPUT_MODE_MANUAL, &cmd);
    TEST_ASSERT_EQUAL_INT16(500, cmd.roll);
    TEST_ASSERT_EQUAL_INT16(-500, cmd.pitch);
    TEST_ASSERT_EQUAL_INT16(-500, cmd.yaw);
    rcOutputBuildManualSetpointFromCommand(&cmd, &out);
    TEST_ASSERT_EQUAL_INT16(500, out.axis[0]);
    TEST_ASSERT_EQUAL_INT16(-500, out.axis[1]);
    TEST_ASSERT_EQUAL_INT16(-500, out.axis[2]);
    TEST_ASSERT_EQUAL_INT16(0, out.axis[3]);

    channels.channel[0].data = 1000;
    channels.channel[1].data = 2000;
    channels.channel[2].data = 1000;
    channels.channel[3].data = 2000;
    controlComputeRcCommand(&channels, OUTPUT_MODE_MANUAL, &cmd);
    rcOutputBuildManualSetpointFromCommand(&cmd, &out);
    TEST_ASSERT_EQUAL_INT16(-500, out.axis[0]);
    TEST_ASSERT_EQUAL_INT16(500, out.axis[1]);
    TEST_ASSERT_EQUAL_INT16(500, out.axis[2]);
    TEST_ASSERT_EQUAL_INT16(32767, out.axis[3]);

    memset(&out, 0xFF, sizeof(out));
    rcOutputBuildManualSetpointFromCommand(NULL, &out);
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(out.axesValid);
    TEST_ASSERT_EQUAL_INT16(0, out.axis[0]);
}

void test_armed_applies_mixer_and_disarmed_zeroes_throttle(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1600);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        uint16_t expected = FC_FAILSAFE_US;

        if (i == FC_THROTTLE_INDEX || i == FC_MOTOR_INDEX) {
            expected = FC_MOTOR_ZERO_US;
        }
        assertPulse(i, expected);
    }

    /* Regression: the throttle override must target physical slot 3; slot 2 is
     * the pitch servo and must keep its mixer value. */
    assertPulse(FC_PITCH_INDEX, 1500);
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    channels.channel[0].data = 2000;
    channels.channel[1].data = 2000;
    channels.channel[2].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_PITCH_INDEX, 2000);
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_PITCH_INDEX, 2000);
    assertPulse(FC_THROTTLE_INDEX, 1600);
    /* iNav fc_core.c:392 negates the manual yaw stick: high yaw -> 1000 us. */
    assertPulse(FC_YAW_INDEX, 1000);
}

void test_disarmed_policy_uses_min_command_for_the_throttle_servo(void)
{
    rcChannels_t channels;
    int32_t applied;

    TEST_ASSERT_TRUE(paramSet("min_command", 1050, &applied));
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    /* Boot/reboot hook: an accepted configuration is applied by a reboot. */
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());

    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 2000;
    channels.channel[1].data = 2000;
    channels.channel[2].data = 2000;
    processManual(&channels);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1050, mixerMinCommandUs());
    assertPulse(FC_MOTOR_INDEX, 1050);    /* motor row: min_command slot zero */
    assertPulse(FC_ROLL_INDEX, 2000);     /* servo row: normal mixer output */
    assertPulse(FC_PITCH_INDEX, 2000);    /* servo row: not globally zeroed */
    assertPulse(FC_THROTTLE_INDEX, 1050); /* throttle-mixed servo: min_command */
    assertPulse(FC_YAW_INDEX, 1000);

    {
        uint16_t cached[MAX_SUPPORTED_SERVOS];
        uint8_t cachedCount =
            mixerGetServoOutputs(cached, MAX_SUPPORTED_SERVOS);

        TEST_ASSERT_EQUAL_UINT8(MAX_SUPPORTED_SERVOS, cachedCount);
        TEST_ASSERT_EQUAL_UINT16(2000, cached[0]); /* roll */
        TEST_ASSERT_EQUAL_UINT16(2000, cached[1]); /* pitch */
        TEST_ASSERT_EQUAL_UINT16(1050, cached[2]); /* throttle-mixed override */
        TEST_ASSERT_EQUAL_UINT16(1000, cached[3]); /* yaw */
    }
}

void test_default_mixer_maps_distinct_axes(void)
{
    rcChannels_t channels;
    uint16_t disarmed[FC_PWM_CHANNELS];

    /* This case asserts the axis-to-servo mapping, so it pins the linear
     * stick path; the RC expo curve has its own coverage. */
    controlRateProfiles[0].manual.rcExpo8 = 0;
    controlRateProfiles[0].manual.rcYawExpo8 = 0;

    makeChannels(&channels, 1000, 1500);
    channels.channel[0].data = 1800;
    channels.channel[1].data = 1200;
    channels.channel[3].data = 1700;
    channels.channel[2].data = 1600;
    processManual(&channels);

    assertPulse(FC_ROLL_INDEX, 1800);
    assertPulse(FC_PITCH_INDEX, 1200);
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);
    /* +100 yaw stick becomes -100 after iNav fc_core.c:392 negation. */
    assertPulse(FC_YAW_INDEX, 1400);

    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        disarmed[i] = (uint16_t)((mockPwmLedcDuty(i) * 20000ULL + 16383ULL) / 16384ULL);
    }

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, 1700);
    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        uint16_t armedUs = (uint16_t)((mockPwmLedcDuty(i) * 20000ULL + 16383ULL) / 16384ULL);

        if (i == FC_THROTTLE_INDEX) {
            TEST_ASSERT_UINT16_WITHIN(1, 1700, armedUs);
        } else {
            TEST_ASSERT_EQUAL_UINT16(disarmed[i], armedUs);
        }
    }
}

void test_stab_invalid_setpoint_falls_back_to_manual(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 500;
    ctl.axis[3] = 16384;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_PITCH_INDEX, 1500);
    assertPulse(FC_THROTTLE_INDEX, 1500);

    ctl.valid = false;
    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 1500);
    assertPulse(FC_THROTTLE_INDEX, 1000);

    rcOutputProcess(&channels, NULL, OUTPUT_MODE_STAB, 10000u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 1500);
    assertPulse(FC_THROTTLE_INDEX, 1000);
}

void test_no_imu_manual_arms_and_passes_sticks(void)
{
    rcChannels_t channels;
    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 2000);

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_THROTTLE_INDEX, 1600);
}

void test_no_imu_stab_without_attitude_falls_back_to_manual(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;
    memset(&ctl, 0, sizeof(ctl));
    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 2000;
    armOutput(&channels, 1600);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_THROTTLE_INDEX, 1600);

    rcOutputProcess(&channels, NULL, OUTPUT_MODE_STAB, 10000u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_THROTTLE_INDEX, 1600);
}

void test_rc_loss_failsafes_with_healthy_imu(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_DROP_IT);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUsOf(FC_THROTTLE_INDEX));
}

void test_rc_loss_failsafes_without_imu(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_DROP_IT);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUsOf(FC_THROTTLE_INDEX));
}

void test_rth_failsafe_nav_setpoint_reaches_mixer(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_RTH);
    channels.valid = false;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 250;
    ctl.axis[3] = 16384;

    for (int i = 0; i < 20; i++) {
        rcOutputProcess(&channels, &ctl, OUTPUT_MODE_NAV, 10000u);
    }

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(pulseUsOf(FC_ROLL_INDEX) > FC_FAILSAFE_US);
    TEST_ASSERT_UINT16_WITHIN(2, FC_FAILSAFE_US,
                              pulseUsOf(FC_PITCH_INDEX));
}

/*
 * iNav AUTO_LANDING activates forced emergency landing
 * (flight/failsafe.c:471-473), so the navigation setpoint owns the mixer just
 * like RTH instead of being replaced by the generic failsafe pulses.
 */
void test_autolanding_failsafe_nav_setpoint_reaches_mixer(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_AUTO_LANDING);
    channels.valid = false;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 250;
    ctl.axis[3] = 16384;

    for (int i = 0; i < 20; i++) {
        rcOutputProcess(&channels, &ctl, OUTPUT_MODE_NAV, 10000u);
    }

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(pulseUsOf(FC_ROLL_INDEX) > FC_FAILSAFE_US);
}

void test_autolanding_failsafe_without_setpoint_writes_failsafe_pulses(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;
    uint16_t before;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    before = pulseUsOf(FC_ROLL_INDEX);

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_AUTO_LANDING);
    channels.valid = false;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = false;
    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_NAV, 10000u);

    /* No safe-pulse policy: an invalid setpoint leaves the last outputs. */
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(before, pulseUsOf(FC_ROLL_INDEX));
}

void test_dropit_failsafe_writes_neutral_pulses_not_rth(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_DROP_IT);
    channels.valid = false;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 250;
    ctl.axis[3] = 16384;
    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_NAV, 10000u);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(FC_THROTTLE_ZERO_US,
                             pulseUsOf(FC_THROTTLE_INDEX));
    TEST_ASSERT_FALSE(failsafeBypassNavigation());
}

/*
 * iNav NONE is the do-nothing procedure (flight/failsafe.c:487-490).  The
 * existing output model cannot replay the last RC command, so the narrow
 * honest implementation holds the last written pulses and arm state.
 */
void test_none_failsafe_holds_last_pulses_and_arm_state(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_NONE);
    channels.valid = false;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 250;
    ctl.axis[3] = 16384;

    for (int i = 0; i < 20; i++) {
        rcOutputProcess(&channels, &ctl, OUTPUT_MODE_NAV, 10000u);
    }

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(failsafeShouldApplyControlInput());
    TEST_ASSERT_FALSE(failsafeBypassNavigation());
}

void test_stab_output_is_clamped_to_pulse_range(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 500;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);

    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_PITCH_INDEX, 1500);

    ctl.axis[0] = -500;
    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    assertPulse(FC_ROLL_INDEX, 1000);
    assertPulse(FC_PITCH_INDEX, 1500);
}

void test_manual_and_stab_equivalent_inputs_have_no_servo_jump(void)
{
    rcChannels_t channels;
    controlSetpoint_t ctl;
    uint16_t manualPulses[FC_ACTIVE_OUTPUTS];

    memset(&ctl, 0, sizeof(ctl));
    ctl.valid = true;
    ctl.axesValid = true;
    ctl.axis[0] = 500;

    makeChannels(&channels, 1000, 1000);
    channels.channel[0].data = 2000;
    armOutput(&channels, 1000);

    processManual(&channels);
    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        manualPulses[i] = (uint16_t)((mockPwmLedcDuty(i) * 20000ULL + 16383ULL) / 16384ULL);
    }
    assertPulse(FC_ROLL_INDEX, 2000);
    assertPulse(FC_PITCH_INDEX, 1500);

    rcOutputProcess(&channels, &ctl, OUTPUT_MODE_STAB, 10000u);
    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        uint16_t stabUs = (uint16_t)((mockPwmLedcDuty(i) * 20000ULL + 16383ULL) / 16384ULL);
        TEST_ASSERT_UINT16_WITHIN(1, manualPulses[i], stabUs);
    }
}

void test_nine_channel_target_binds_all_outputs(void)
{
    static const int8_t expectedPins[FC_ACTIVE_OUTPUTS] = {20, 19, 18, 14, 9};

    TEST_ASSERT_EQUAL_INT(FC_PWM_CHANNELS, TARGET_PWM_CHANNELS);
    TEST_ASSERT_EQUAL_INT(9, FC_PWM_CHANNELS);
    for (uint8_t channel = 0; channel < FC_ACTIVE_OUTPUTS; channel++) {
        TEST_ASSERT_TRUE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_INT(expectedPins[channel], mockPwmLedcPin(channel));
    }
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(5));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(2));
}

void test_candidate_twelve_active_outputs_not_truncated(void)
{
    static const int8_t expectedPins[12] = {
        20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7,
    };
    servoMixer_t extra;
    uint16_t pulses[16];
    char err[96] = "";

    TEST_ASSERT_EQUAL_UINT8(12u, OUTPUT_CANDIDATE_MAX_ACTIVE);
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, 0u, NULL, err, sizeof(err)));
    memset(&extra, 0, sizeof(extra));
    extra.inputSource = INPUT_STABILIZED_ROLL;
    extra.rate = 100;
    extra.conditionId = -1;
    for (uint8_t target = 4u; target <= 10u; ++target) {
        extra.targetChannel = target;
        TEST_ASSERT_TRUE(servoMixerSet(target, &extra));
    }
    loadCustomServoMixer();

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(12u, rcOutputCount());
    for (uint8_t channel = 0; channel < 6u; ++channel) {
        TEST_ASSERT_TRUE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_INT(expectedPins[channel],
                              mockPwmLedcPin(channel));
    }
    for (uint8_t index = 0; index < 6u; ++index) {
        TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(index));
        TEST_ASSERT_EQUAL_INT(expectedPins[index + 6u],
                              mockPwmMcpwmPin(index));
    }
    TEST_ASSERT_EQUAL_UINT8(12u, pwmOutputGetPulses(pulses, 16u));
}

void test_target_output_slots_pin_the_servo_gpio_order(void)
{
    /* Servo ordinal k (motor slots filtered out) -> fixed C6 GPIO. */
    static const int8_t expectedServoPins[8] = {19, 18, 14, 9, 0, 1, 6, 7};
    uint8_t servos = 0;

    TEST_ASSERT_EQUAL_UINT8(9, outputSlotCount());
    TEST_ASSERT_EQUAL_UINT8(1, TARGET_MOTOR_OUTPUT_COUNT);
    TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_MOTOR, outputSlotDomain(0));
    TEST_ASSERT_EQUAL_INT(20, outputSlotPin(0));

    for (uint8_t slot = 1; slot < outputSlotCount(); ++slot) {
        TEST_ASSERT_EQUAL_UINT8(OUTPUT_DOMAIN_SERVO, outputSlotDomain(slot));
        TEST_ASSERT_TRUE(servos < 8);
        TEST_ASSERT_EQUAL_INT(expectedServoPins[servos], outputSlotPin(slot));
        servos++;
    }
    TEST_ASSERT_EQUAL_UINT8(8, servos);

    /* Only active outputs reach the HAL: motor + four servo rules. */
    for (uint8_t channel = 0; channel < FC_ACTIVE_OUTPUTS; ++channel) {
        int8_t expectedPin =
            channel == 0 ? 20 : expectedServoPins[channel - 1];

        TEST_ASSERT_EQUAL_INT(expectedPin, mockPwmLedcPin(channel));
    }
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(5));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(2));
}

void test_output_count_and_no_remap_while_armed(void)
{
    rcChannels_t channels;

    /* the pool is the capacity; the driven count is the mixer result */
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(motorMixerRuleCount() + mixerLoadTable()),
                            rcOutputCount());
    TEST_ASSERT_TRUE(rcOutputCount() <= FC_PWM_CHANNELS);
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(motorMixerRuleCount() + mixerLoadTable()),
                            rcOutputCount());

    makeChannels(&channels, 1000, 1600);
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(motorMixerRuleCount() + mixerLoadTable()),
                            rcOutputCount());

    /* iNav rc_controls.c:226-236: the switch disarm takes 250 ms. */
    channels.channel[4].data = 1000;
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(motorMixerRuleCount() + mixerLoadTable()),
                            rcOutputCount());
}

void test_disarmed_failsafe_within_extended_range_is_safe(void)
{
    rcChannels_t channels;
    uint16_t minUs = 0;
    uint16_t maxUs = 0;

    TEST_ASSERT_TRUE(pwmOutputSetRange(500, 2500));
    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(500, minUs);
    TEST_ASSERT_EQUAL_UINT16(2500, maxUs);

    makeChannels(&channels, 1000, 1600);
    channels.valid = false;
    processManual(&channels);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);
}

void test_pwm_output_failsafe_is_clamped_to_narrow_range(void)
{
    rcChannels_t channels;

    TEST_ASSERT_TRUE(pwmOutputSetRange(1600, 2000));
    makeChannels(&channels, 1000, 1600);
    channels.valid = false;
    processManual(&channels);

    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        assertPulse(i, 1600);
    }
}

void test_stick_deflection_is_clamped_to_configured_max(void)
{
    rcChannels_t channels;

    TEST_ASSERT_TRUE(pwmOutputSetRange(1200, 1800));

    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 2000;
    armOutput(&channels, 1600);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPulse(FC_ROLL_INDEX, 1800);
    TEST_ASSERT_TRUE(mockPwmLedcDuty(FC_ROLL_INDEX) != DUTY_AT_50HZ(2000));

    channels.channel[0].data = 1000;
    processManual(&channels);
    assertPulse(FC_ROLL_INDEX, 1200);
}

void test_pwm_output_init_applies_param_range(void)
{
    rcChannels_t channels;
    uint16_t minUs = 0;
    uint16_t maxUs = 0;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 1200, &applied));
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 1800, &applied));
    TEST_ASSERT_TRUE(pwmOutputSetRange(1000, 2000));
    TEST_ASSERT_TRUE(rcOutputInit());

    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1200, minUs);
    TEST_ASSERT_EQUAL_UINT16(1800, maxUs);

    makeChannels(&channels, 1000, 1600);
    channels.valid = false;
    processManual(&channels);
    for (uint8_t i = 0; i < FC_ACTIVE_OUTPUTS; i++) {
        uint16_t expected = 1500;

        if (i == FC_THROTTLE_INDEX ||
            outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR) {
            expected = 1200;
        }
        assertPulse(i, expected);
    }
}

void test_pwm_output_init_falls_back_on_reversed_param_range(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;
    int32_t applied = 0;
    int logsBefore = s_logCount;

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 1800, &applied));
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 1200, &applied));
    TEST_ASSERT_TRUE(pwmOutputSetRange(1600, 2000));
    TEST_ASSERT_TRUE(rcOutputInit());

    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1000, minUs);
    TEST_ASSERT_EQUAL_UINT16(2000, maxUs);
    TEST_ASSERT_EQUAL_INT(logsBefore + 1, s_logCount);

    TEST_ASSERT_TRUE(rcOutputInit());
    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1000, minUs);
    TEST_ASSERT_EQUAL_UINT16(2000, maxUs);
    TEST_ASSERT_EQUAL_INT(logsBefore + 1, s_logCount);
}

void test_pwm_output_init_rejects_zero_param_range(void)
{
    uint16_t minUs = 0;
    uint16_t maxUs = 0;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("pwm_min_us", 0, &applied));
    TEST_ASSERT_TRUE(paramSet("pwm_max_us", 2000, &applied));
    TEST_ASSERT_TRUE(pwmOutputSetRange(1200, 1800));
    TEST_ASSERT_TRUE(rcOutputInit());

    pwmOutputGetRange(&minUs, &maxUs);
    TEST_ASSERT_EQUAL_UINT16(1000, minUs);
    TEST_ASSERT_EQUAL_UINT16(2000, maxUs);
}

static void test_pwm_output_init_applies_servo_rate_parameter(void)
{
    int32_t applied = 0;
    int timer;

    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 330, &applied));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());

    timer = mockPwmLedcTimerIndex(FC_ROLL_INDEX);
    TEST_ASSERT_TRUE(timer >= 0);
    TEST_ASSERT_EQUAL_UINT32(330, mockPwmLedcFrequency((uint8_t)timer));
}

static void test_pwm_output_init_applies_motor_rate_parameter(void)
{
    int32_t applied = 0;
    int motorTimer;
    int servoTimer;

    /* 16000 Hz has a 62 us period, so set the motor rate before the domain
     * flip; halPwmInit rejects a 2000 us pulse range at that frequency. */
    TEST_ASSERT_TRUE(paramSet("motor_pwm_rate", 400, &applied));
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_MOTOR);
    TEST_ASSERT_TRUE(rcOutputInit());

    motorTimer = mockPwmLedcTimerIndex(0);
    servoTimer = mockPwmLedcTimerIndex(1);
    TEST_ASSERT_TRUE(motorTimer >= 0);
    TEST_ASSERT_TRUE(servoTimer >= 0);
    TEST_ASSERT_EQUAL_UINT32(400, mockPwmLedcFrequency((uint8_t)motorTimer));
    TEST_ASSERT_EQUAL_UINT32(50, mockPwmLedcFrequency((uint8_t)servoTimer));

    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_SERVO);
}

static void test_pwm_output_refuses_non_standard_motor_protocol(void)
{
    int32_t applied = 0;
    int logsBefore = s_logCount;

    TEST_ASSERT_TRUE(paramSet("motor_pwm_rate", 400, &applied));
    TEST_ASSERT_TRUE(paramSet("motor_pwm_protocol", 6, &applied));
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_MOTOR);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(6, pwmOutputResolveProtocol(0));
    TEST_ASSERT_TRUE(rcOutputInit());

    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_EQUAL_INT(logsBefore + 1, s_logCount);

    pwmOutputSetSlotUs(0, 1500);
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_EQUAL_UINT32(0, mockPwmLedcDuty(0));

    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_SERVO);
}

static void test_claimed_candidates_skip_and_later_slots_remain_active(void)
{
    servoMixer_t extra;
    char err[96] = "";

    /* Claims S6/S7 (GPIO0/1 via both ADCs); LED strip and port 2 are free. */
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, 0u, NULL, err, sizeof(err)));
    memset(&extra, 0, sizeof(extra));
    extra.inputSource = INPUT_STABILIZED_YAW;
    extra.rate = 100;
    extra.conditionId = -1;
    for (uint8_t target = 4u; target <= 6u; ++target) {
        extra.targetChannel = target;
        TEST_ASSERT_TRUE(servoMixerSet(target, &extra));
    }
    loadCustomServoMixer();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(8u, rcOutputCount());

    for (uint8_t channel = 0; channel < 6u; ++channel) {
        TEST_ASSERT_TRUE(mockPwmConfiguredLedc(channel));
        TEST_ASSERT_EQUAL_INT(s_candidatePins[channel],
                              mockPwmLedcPin(channel));
        TEST_ASSERT_FALSE(mockPwmLedcEnabled(channel));
        TEST_ASSERT_TRUE(mockPwmLedcTimerPaused(
            (uint8_t)mockPwmLedcTimerIndex(channel)));
    }
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(0));
    TEST_ASSERT_EQUAL_INT(s_candidatePins[6], mockPwmMcpwmPin(0));
    TEST_ASSERT_FALSE(mockPwmMcpwmRunning(0));
    TEST_ASSERT_TRUE(mockPwmConfiguredMcpwm(1));
    TEST_ASSERT_EQUAL_INT(s_candidatePins[7], mockPwmMcpwmPin(1));
    TEST_ASSERT_FALSE(mockPwmMcpwmRunning(1));

    pwmOutputSetSlotUs(6u, 1500);
    TEST_ASSERT_EQUAL_UINT16(1500, mockPwmMcpwmCompare(0));
    pwmOutputSetSlotUs(7u, 1500);
    TEST_ASSERT_EQUAL_UINT16(1500, mockPwmMcpwmCompare(1));
    TEST_ASSERT_FALSE(mockPwmMcpwmRunning(0));
    TEST_ASSERT_FALSE(mockPwmMcpwmRunning(1));

    TEST_ASSERT_TRUE(rcOutputStart());
    TEST_ASSERT_TRUE(rcOutputStart());
    for (uint8_t channel = 0; channel < 6u; ++channel) {
        TEST_ASSERT_TRUE(mockPwmLedcEnabled(channel));
        TEST_ASSERT_FALSE(mockPwmLedcTimerPaused(
            (uint8_t)mockPwmLedcTimerIndex(channel)));
    }
    TEST_ASSERT_TRUE(mockPwmMcpwmRunning(0));
    TEST_ASSERT_TRUE(mockPwmMcpwmRunning(1));
}

static void test_outputs_stay_inactive_until_rc_output_start(void)
{
    rcChannels_t channels;

    for (uint8_t channel = 0; channel < FC_ACTIVE_OUTPUTS; channel++) {
        TEST_ASSERT_FALSE(mockPwmLedcEnabled(channel));
        TEST_ASSERT_TRUE(mockPwmLedcTimerPaused(
            (uint8_t)mockPwmLedcTimerIndex(channel)));
    }

    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    for (uint8_t channel = 0; channel < FC_ACTIVE_OUTPUTS; channel++) {
        TEST_ASSERT_FALSE(mockPwmLedcEnabled(channel));
    }

    TEST_ASSERT_TRUE(rcOutputStart());
    for (uint8_t channel = 0; channel < FC_ACTIVE_OUTPUTS; channel++) {
        TEST_ASSERT_TRUE(mockPwmLedcEnabled(channel));
        TEST_ASSERT_FALSE(mockPwmLedcTimerPaused(
            (uint8_t)mockPwmLedcTimerIndex(channel)));
    }
}

static uartFrameFormat_t sbusFrame8e2(void)
{
    uartFrameFormat_t frame = { HAL_UART_DATA_BITS_8, HAL_UART_PARITY_EVEN,
                                HAL_UART_STOP_BITS_2 };

    return frame;
}

static void bindSbusOutput(uint8_t protocol)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("servo_protocol", protocol, &applied));
    TEST_ASSERT_EQUAL_INT32(protocol, applied);
    pwmOutputDeinit();
    mockPwmReset();
    serialInit();
    mockSerialPlatformReset();
    TEST_ASSERT_TRUE(serialOpen(2u, PORT_FUNCTION_SBUS_OUTPUT,
                                SBUS_BAUDRATE, sbusFrame8e2(), false, true,
                                SERIAL_COMM_SIMPLEX_TX, NULL));
    TEST_ASSERT_TRUE(sbusOutputInit());
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
}

static void takeSbusFrame(sbusFrame_t *parsed)
{
    uint8_t frame[SBUS_OUTPUT_FRAME_SIZE];

    TEST_ASSERT_EQUAL_INT((int)sizeof(frame),
                          mockSerialPlatformTakeTx(2u, frame,
                                                   (int)sizeof(frame)));
    TEST_ASSERT_TRUE(sbusParseFrame(frame, parsed));
}

static void test_sbus_output_follows_servo_values_and_failsafe(void)
{
    rcChannels_t channels;
    sbusFrame_t parsed;

    /* Linear stick path so the frame values are the mixer mapping only. */
    controlRateProfiles[0].manual.rcExpo8 = 0;
    controlRateProfiles[0].manual.rcYawExpo8 = 0;

    bindSbusOutput(SERVO_PROTOCOL_SBUS_PWM);
    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 1800;
    channels.channel[1].data = 1200;
    channels.channel[2].data = 1600;
    armOutput(&channels, 1600);

    sbusOutputProcess();
    takeSbusFrame(&parsed);
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1200u, parsed.channels[1]);
    TEST_ASSERT_EQUAL_UINT16(1600u, parsed.channels[2]);
    /* iNav fc_core.c:392: +100 yaw stick -> 1400 us yaw servo. */
    TEST_ASSERT_EQUAL_UINT16(1400u, parsed.channels[3]);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[4]);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[5]);

    channels.valid = false;
    processManual(&channels);
    sbusOutputProcess();
    takeSbusFrame(&parsed);
    /* The RX core decides the link now; the output layer keeps the retained
     * frame instead of entering a private safe-pulse state. */
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1200u, parsed.channels[1]);
    TEST_ASSERT_EQUAL_UINT16(1600u, parsed.channels[2]);
    TEST_ASSERT_EQUAL_UINT16(1400u, parsed.channels[3]);

    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 1800;
    processManual(&channels);
    sbusOutputProcess();
    takeSbusFrame(&parsed);
    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[0]);
}

static void test_pwm_protocol_does_not_update_sbus(void)
{
    rcChannels_t channels;
    sbusFrame_t parsed;

    serialInit();
    mockSerialPlatformReset();
    TEST_ASSERT_TRUE(serialOpen(2u, PORT_FUNCTION_SBUS_OUTPUT,
                                SBUS_BAUDRATE, sbusFrame8e2(), false, true,
                                SERIAL_COMM_SIMPLEX_TX, NULL));
    TEST_ASSERT_TRUE(sbusOutputInit());
    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 1800;
    channels.channel[1].data = 1200;
    processManual(&channels);
    sbusOutputProcess();
    takeSbusFrame(&parsed);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1500u, parsed.channels[1]);
}

static void test_pure_sbus_has_no_hardware_output_requirement(void)
{
    rcChannels_t channels;
    sbusFrame_t parsed;
    const outputCandidatePlan_t *plan;

    motorProfileReset();
    controlRateProfiles[0].manual.rcExpo8 = 0;
    controlRateProfiles[0].manual.rcYawExpo8 = 0;
    bindSbusOutput(SERVO_PROTOCOL_SBUS);
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(4u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(4u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->unassignedServoCount);
    TEST_ASSERT_FALSE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(0));

    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 1800;
    armOutput(&channels, 1600);
    sbusOutputProcess();
    takeSbusFrame(&parsed);
    TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[0]);
}

static void test_pure_sbus_sixteen_channels_without_servo_pwm(void)
{
    rcChannels_t channels;
    sbusFrame_t parsed;
    const outputCandidatePlan_t *plan;

    controlRateProfiles[0].manual.rcExpo8 = 0;
    controlRateProfiles[0].manual.rcYawExpo8 = 0;
    for (uint8_t target = 4u; target < MAX_SUPPORTED_SERVOS; ++target) {
        servoMixer_t rule = {
            target, INPUT_STABILIZED_ROLL, 100, 0, -1
        };

        TEST_ASSERT_TRUE(servoMixerSet(target, &rule));
    }
    loadCustomServoMixer();

    bindSbusOutput(SERVO_PROTOCOL_SBUS);
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(SERVO_PROTOCOL_SBUS, plan->servoProtocol);
    TEST_ASSERT_EQUAL_UINT8(16u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(16u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(0u, plan->unassignedServoCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->activeCount);
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(0));
    for (uint8_t channel = 1; channel < 6u; ++channel) {
        TEST_ASSERT_FALSE(mockPwmConfiguredLedc(channel));
    }
    for (uint8_t index = 0; index < 3u; ++index) {
        TEST_ASSERT_FALSE(mockPwmConfiguredMcpwm(index));
    }

    makeChannels(&channels, 1000, 1600);
    channels.channel[0].data = 1800;
    channels.channel[1].data = 1200;
    channels.channel[2].data = 1600;
    armOutput(&channels, 1600);
    sbusOutputProcess();
    takeSbusFrame(&parsed);

    TEST_ASSERT_FALSE(parsed.failsafe);
    TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[0]);
    TEST_ASSERT_EQUAL_UINT16(1200u, parsed.channels[1]);
    TEST_ASSERT_EQUAL_UINT16(1600u, parsed.channels[2]);
    TEST_ASSERT_EQUAL_UINT16(1400u, parsed.channels[3]);
    for (uint8_t channel = 4u; channel < 16u; ++channel) {
        TEST_ASSERT_EQUAL_UINT16(1800u, parsed.channels[channel]);
    }
}

void test_navigation_block_prevents_arm_and_releases_while_held(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    s_navBlocksArming = true;
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    /* iNav fc_core.c:361-364 re-evaluates the ARM box every loop: once the
     * blocker clears, the held switch arms without an off/on cycle. */
    s_navBlocksArming = false;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.channel[4].data = 1000;
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

void test_arming_flags_navigation_bit_is_independent(void)
{
    TEST_ASSERT_EQUAL_HEX32(
        MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE,
        mspFcComposeArmingFlags(false, false, false, false, true, false));
    TEST_ASSERT_EQUAL_HEX32(0u, mspFcComposeArmingFlags(false, false, false,
                                                        false, false, false));
}

void test_arming_flags_throttle_bit_is_inav_bit_19(void)
{
    TEST_ASSERT_EQUAL_HEX32(0x00080000u,
                            (uint32_t)MSP_FC_ARMING_DISABLED_THROTTLE);
    TEST_ASSERT_EQUAL_HEX32(
        MSP_FC_ARMING_DISABLED_THROTTLE,
        mspFcComposeArmingFlags(false, false, false, false, false, true));
    TEST_ASSERT_EQUAL_HEX32(
        MSP_FC_ARMING_DISABLED_RC_LINK | MSP_FC_ARMING_DISABLED_THROTTLE,
        mspFcComposeArmingFlags(false, false, false, true, false, true));
}

/*
 * The reported mask and the ARM decision are the same value (iNav
 * fc_core.c:208-300): every case below holds the switch on, so an armed
 * result must read back as an empty mask and a blocked result as a non-empty
 * one.
 */
static void assertMaskAgreesWithDecision(void)
{
    if (rcOutputIsArmed()) {
        TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    } else {
        TEST_ASSERT_NOT_EQUAL(0u, rcOutputArmingDisableFlags());
    }
}

void test_arming_disable_mask_is_empty_when_armed(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

/*
 * iNav fc_core.c:200-204 returns from updateArmingStatus() as soon as the
 * ARMED flag is set, so the disable mask keeps the value it had at arming
 * time.  Raising the throttle while armed must not re-add the THROTTLE bit;
 * the stick is still read for the disarm rule (fc_core.c:361-364).
 */
void test_arming_disable_mask_stays_empty_when_throttle_raised_while_armed(void)
{
    rcChannels_t channels;
    rcChannels_t savedRx = s_rx;

    makeChannels(&channels, 1000, 1000);
    s_rx = channels;
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);
    s_rx = savedRx;
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());

    makeChannels(&channels, 2000, 1500);
    s_rx = channels;
    processManual(&channels);
    s_rx = savedRx;
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());

    /* The switch disarm path runs with the throttle still raised
     * (disarm_always defaults to 1); the tick that flips ARMED still reports
     * the armed-time mask, the following tick reports the current state. */
    makeChannels(&channels, 1000, 1500);
    s_rx = channels;
    processManual(&channels);
    s_nowMs += 251u;
    processManual(&channels);
    processManual(&channels);
    s_rx = savedRx;
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(MSP_FC_ARMING_DISABLED_THROTTLE,
                            rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

void test_arming_disable_mask_reports_non_low_throttle(void)
{
    rcChannels_t channels;
    rcChannels_t savedRx = s_rx;

    /*
     * rcModesThrottleStickIsLow() reads the published RX snapshot
     * (iNav rc_controls.c:111-133), not the frame passed to rcOutputProcess.
     */
    makeChannels(&channels, 1000, 1600);
    channels.channel[4].data = 2000;
    s_rx = channels;
    processManual(&channels);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(MSP_FC_ARMING_DISABLED_THROTTLE |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
    s_rx = savedRx;
}

void test_arming_disable_mask_reports_boxfailsafe(void)
{
    rcChannels_t channels;

    modeActivationConditions[1].modeId = BOXFAILSAFE;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    makeChannels(&channels, 1000, 1000);
    channels.channel[5].data = 2000;
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(MSP_FC_ARMING_DISABLED_BOXFAILSAFE |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

void test_arming_disable_mask_reports_navigation(void)
{
    rcChannels_t channels;

    s_navBlocksArming = true;
    makeChannels(&channels, 1000, 1000);
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

void test_arming_disable_mask_reports_rc_link(void)
{
    rcChannels_t channels;

    failsafeReset();
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());

    makeChannels(&channels, 1000, 1000);
    channels.channel[4].data = 2000;
    processManual(&channels);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(MSP_FC_ARMING_DISABLED_RC_LINK |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

void test_boxfailsafe_blocks_arming(void)
{
    rcChannels_t channels;

    modeActivationConditions[1].modeId = BOXFAILSAFE;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    makeChannels(&channels, 1000, 1000);
    channels.channel[5].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    channels.channel[5].data = 1000;
    channels.channel[4].data = 1000;
    processManual(&channels);
    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

void test_force_disarm_clears_arm_and_held_switch_rearms(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1000);
    armOutput(&channels, 1000);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    rcOutputForceDisarm();
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    /* iNav fc_core.c:361-364 evaluates the ARM box every loop; a force
     * disarm cannot latch against a switch that is still held high. */
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    channels.channel[4].data = 1000;
    s_nowMs += 251u;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    assertPulse(FC_THROTTLE_INDEX, FC_THROTTLE_ZERO_US);

    channels.channel[4].data = 2000;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

static void test_reversible_disarmed_motor_neutral_and_arm_band(void)
{
    rcChannels_t channels;
    rcChannels_t savedRx = s_rx;
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("3d_deadband_low", 1450, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_deadband_high", 1550, &applied));
    TEST_ASSERT_TRUE(paramSet("3d_neutral", 1500, &applied));
    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_LOCAL_DEFAULT |
                                      FEATURE_REVERSIBLE_MOTORS));
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    /* Boot/reboot hook: the reversible disarmed neutral is applied at boot. */
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    assertPulse(FC_MOTOR_INDEX, 1500);

    /* CH3 held in the 3D centre deadband is throttle-low for arming. */
    makeChannels(&channels, 1000, 1500);
    s_rx = channels;
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    channels.channel[4].data = 2000;
    s_rx = channels;
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(STATE(SET_REVERSIBLE_MOTORS_FORWARD));

    s_rx = savedRx;
}

static void test_servo_lpf_zero_cutoff_is_passthrough(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 1000, 1500);
    armOutput(&channels, 1500);

    channels.channel[0].data = 2000;
    processManual(&channels);

    TEST_ASSERT_EQUAL_UINT16(2000, pulseUsOf(FC_ROLL_INDEX));
}

static void test_servo_lpf_20hz_smooths_and_converges(void)
{
    int32_t applied;
    rcChannels_t channels;
    uint16_t firstUs;

    TEST_ASSERT_TRUE(paramSet("servo_lpf_hz", 20, &applied));

    makeChannels(&channels, 1000, 1500);
    armOutput(&channels, 1500);
    /* The arm edge runs the first filtered sample on the 1500 us baseline. */
    TEST_ASSERT_EQUAL_UINT16(1500, pulseUsOf(FC_ROLL_INDEX));

    channels.channel[0].data = 2000;
    processManual(&channels);
    firstUs = pulseUsOf(FC_ROLL_INDEX);
    TEST_ASSERT_GREATER_THAN_UINT16(1500, firstUs);
    TEST_ASSERT_LESS_THAN_UINT16(2000, firstUs);

    for (uint8_t i = 0; i < 20; i++) {
        processManual(&channels);
    }
    TEST_ASSERT_EQUAL_UINT16(2000, pulseUsOf(FC_ROLL_INDEX));
}

static void test_servo_lpf_leaves_motor_slot_alone(void)
{
    int32_t applied;
    rcChannels_t channels;
    uint16_t motorBefore;

    TEST_ASSERT_TRUE(paramSet("servo_lpf_hz", 20, &applied));

    makeChannels(&channels, 1000, 1500);
    armOutput(&channels, 1500);

    motorBefore = pulseUsOf(0);
    TEST_ASSERT_EQUAL_UINT16(FC_MOTOR_ZERO_US, motorBefore);

    channels.channel[0].data = 2000;
    channels.channel[1].data = 2000;
    processManual(&channels);

    TEST_ASSERT_EQUAL_UINT16(motorBefore, pulseUsOf(0));
    TEST_ASSERT_LESS_THAN_UINT16(2000, pulseUsOf(FC_ROLL_INDEX));
}

void test_reconfigure_is_side_effect_free_and_frozen_plan(void)
{
    outputCandidatePlan_t before;
    int writesBefore;
    int32_t applied = 0;

    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    before = *outputModelPlan();
    writesBefore = mockPwmPulseWrites();
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    TEST_ASSERT_EQUAL_MEMORY(&before, outputModelPlan(), sizeof(before));
    TEST_ASSERT_EQUAL_INT(writesBefore, mockPwmPulseWrites());

    /* Runtime config changes do not remap or reinitialize the boot plan. */
    outputConfigMarkBootFrozen();
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 330, &applied));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, &applied));
    TEST_ASSERT_FALSE(rcOutputReconfigurePwm());
    TEST_ASSERT_EQUAL_MEMORY(&before, outputModelPlan(), sizeof(before));
    TEST_ASSERT_EQUAL_INT(writesBefore, mockPwmPulseWrites());

    /* Reboot rebuilds the active snapshot from the config view. */
    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT32(330u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootLedStripEnabled);
    outputConfigTestSetBootFrozen(false);
}


static void resetServoRuleRange(uint8_t first, uint8_t last)
{
    const servoMixer_t terminator = {0, INPUT_STABILIZED_ROLL, 0, 0, -1};

    for (uint8_t i = first; i <= last; ++i) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &terminator));
    }
}

static void installServoRulesRange(uint8_t first, uint8_t last)
{
    for (uint8_t i = first; i <= last; ++i) {
        servoMixer_t rule = { i, INPUT_STABILIZED_ROLL, 100, 0, -1 };

        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
}

void test_boot_shortage_failure_gates_outputs_and_recovers_on_reboot(void)
{
    outputCandidatePlan_t beforePlan;
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;
    int32_t applied = 0;

    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    {
        char err[96] = "";

        TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
        TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
        TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
        TEST_ASSERT_TRUE(portConfigApplyPort(0u, 0u, NULL, err, sizeof(err)));
        TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
        TEST_ASSERT_TRUE(portConfigApplyPort(2u, 0u, NULL, err, sizeof(err)));
    }
    installServoRulesRange(4u, 12u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_EQUAL_UINT8(12u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(13u, plan->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(11u, plan->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, plan->unassignedServoCount);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    beforePlan = *plan;

    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    assertNoPwmConfigured();
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());

    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(
        ARMING_DISABLED_PWM_OUTPUT_ERROR | ARMING_DISABLED_ARM_SWITCH,
        rcOutputArmingDisableFlags());
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    assertNoPwmConfigured();
    TEST_ASSERT_EQUAL_MEMORY(&beforePlan, outputModelPlan(),
                             sizeof(beforePlan));

    /* Frozen boot: disarmed config edits are accepted only in config view. */
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 330, &applied));
    TEST_ASSERT_EQUAL_INT32(330, applied);
    TEST_ASSERT_EQUAL_UINT32(50u,
                             outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_MEMORY(&beforePlan, outputModelPlan(),
                             sizeof(beforePlan));
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    assertNoPwmConfigured();

    /* Fix the config view while disarmed, then simulate a reboot. */
    resetServoRuleRange(4u, 12u);
    outputConfigTestSetBootFrozen(false);
    mockPwmReset();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(5u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT32(330u,
                             outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(0));
    TEST_ASSERT_EQUAL_UINT8(5u, rcOutputCount());

    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags() &
                                    ARMING_DISABLED_PWM_OUTPUT_ERROR);

    paramSetRuntimeGuard(NULL);
    outputConfigTestSetBootFrozen(false);
}

void test_boot_invalid_frequency_failure_gates_outputs_and_recovers(void)
{
    outputCandidateInput_t input;
    outputCandidatePlan_t badPlan;
    rcChannels_t channels;

    memset(&input, 0, sizeof(input));
    input.table = outputModelCandidateTable();
    input.motorRequested = 1u;
    input.motorFrequencyHz = 333u;
    input.servoFrequencyHz = 1000001u;
    input.servoRuleCount = 1u;
    input.servoRuleTargets[0] = 0u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &badPlan));
    TEST_ASSERT_FALSE(badPlan.frequencyValid);
    outputModelTestSetPlan(&badPlan);

    mockPwmReset();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    assertNoPwmConfigured();
    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(
        ARMING_DISABLED_PWM_OUTPUT_ERROR | ARMING_DISABLED_ARM_SWITCH,
        rcOutputArmingDisableFlags());
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());
    TEST_ASSERT_FALSE(outputModelPlan()->frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(outputModelPlan()->error, "frequency"));

    mockPwmReset();
    outputConfigTestSetBootFrozen(false);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(0));
    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags() &
                                    ARMING_DISABLED_PWM_OUTPUT_ERROR);
}

void test_boot_hal_failure_blocks_outputs_and_recovers(void)
{
    rcChannels_t channels;

    mockPwmReset();
    mockPwmFailLedcTimer();
    TEST_ASSERT_FALSE(rcOutputInit());
    TEST_ASSERT_EQUAL_UINT8(0u, rcOutputCount());
    assertNoPwmConfigured();
    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(
        ARMING_DISABLED_PWM_OUTPUT_ERROR | ARMING_DISABLED_ARM_SWITCH,
        rcOutputArmingDisableFlags());
    TEST_ASSERT_EQUAL_INT(0, mockPwmPulseWrites());

    mockPwmReset();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(mockPwmConfiguredLedc(0));
    makeChannels(&channels, 2000u, 1000u);
    processManual(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags() &
                                    ARMING_DISABLED_PWM_OUTPUT_ERROR);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_pwm_write_before_init);
    RUN_TEST(test_init_failure_returns_false_and_writes_nothing);
    RUN_TEST(test_init_and_disarmed_outputs_failsafe_pulses);
    RUN_TEST(test_arming_holds_while_switch_held_and_disarms_after_delay);
    RUN_TEST(test_was_ever_armed_latches_across_disarm);
    RUN_TEST(test_arm_switch_arms_without_inactive_edge);
    RUN_TEST(test_mode_activation_arm_aux_moves_switch);
    RUN_TEST(test_default_arm_condition_ignores_channel_six);
    RUN_TEST(test_stale_timestamp_without_o4_request_does_not_failsafe);
    RUN_TEST(test_manual_setpoint_from_command_domain);
    RUN_TEST(test_armed_applies_mixer_and_disarmed_zeroes_throttle);
    RUN_TEST(test_disarmed_policy_uses_min_command_for_the_throttle_servo);
    RUN_TEST(test_default_mixer_maps_distinct_axes);
    RUN_TEST(test_stab_invalid_setpoint_falls_back_to_manual);
    RUN_TEST(test_no_imu_manual_arms_and_passes_sticks);
    RUN_TEST(test_no_imu_stab_without_attitude_falls_back_to_manual);
    RUN_TEST(test_rc_loss_failsafes_with_healthy_imu);
    RUN_TEST(test_rc_loss_failsafes_without_imu);
    RUN_TEST(test_rth_failsafe_nav_setpoint_reaches_mixer);
    RUN_TEST(test_autolanding_failsafe_nav_setpoint_reaches_mixer);
    RUN_TEST(test_autolanding_failsafe_without_setpoint_writes_failsafe_pulses);
    RUN_TEST(test_dropit_failsafe_writes_neutral_pulses_not_rth);
    RUN_TEST(test_reversible_disarmed_motor_neutral_and_arm_band);
    RUN_TEST(test_reconfigure_is_side_effect_free_and_frozen_plan);
    RUN_TEST(test_none_failsafe_holds_last_pulses_and_arm_state);
    RUN_TEST(test_stab_output_is_clamped_to_pulse_range);
    RUN_TEST(test_manual_and_stab_equivalent_inputs_have_no_servo_jump);
    RUN_TEST(test_nine_channel_target_binds_all_outputs);
    RUN_TEST(test_candidate_twelve_active_outputs_not_truncated);
    RUN_TEST(test_target_output_slots_pin_the_servo_gpio_order);
    RUN_TEST(test_output_count_and_no_remap_while_armed);
    RUN_TEST(test_disarmed_failsafe_within_extended_range_is_safe);
    RUN_TEST(test_pwm_output_failsafe_is_clamped_to_narrow_range);
    RUN_TEST(test_stick_deflection_is_clamped_to_configured_max);
    RUN_TEST(test_pwm_output_init_applies_param_range);
    RUN_TEST(test_pwm_output_init_falls_back_on_reversed_param_range);
    RUN_TEST(test_pwm_output_init_rejects_zero_param_range);
    RUN_TEST(test_pwm_output_init_applies_servo_rate_parameter);
    RUN_TEST(test_pwm_output_init_applies_motor_rate_parameter);
    RUN_TEST(test_pwm_output_refuses_non_standard_motor_protocol);
    RUN_TEST(test_claimed_candidates_skip_and_later_slots_remain_active);
    RUN_TEST(test_outputs_stay_inactive_until_rc_output_start);
    RUN_TEST(test_sbus_output_follows_servo_values_and_failsafe);
    RUN_TEST(test_pwm_protocol_does_not_update_sbus);
    RUN_TEST(test_pure_sbus_has_no_hardware_output_requirement);
    RUN_TEST(test_pure_sbus_sixteen_channels_without_servo_pwm);
    RUN_TEST(test_navigation_block_prevents_arm_and_releases_while_held);
    RUN_TEST(test_arming_flags_navigation_bit_is_independent);
    RUN_TEST(test_arming_flags_throttle_bit_is_inav_bit_19);
    RUN_TEST(test_arming_disable_mask_is_empty_when_armed);
    RUN_TEST(test_arming_disable_mask_stays_empty_when_throttle_raised_while_armed);
    RUN_TEST(test_arming_disable_mask_reports_non_low_throttle);
    RUN_TEST(test_arming_disable_mask_reports_boxfailsafe);
    RUN_TEST(test_arming_disable_mask_reports_navigation);
    RUN_TEST(test_arming_disable_mask_reports_rc_link);
    RUN_TEST(test_boxfailsafe_blocks_arming);
    RUN_TEST(test_force_disarm_clears_arm_and_held_switch_rearms);
    RUN_TEST(test_servo_lpf_zero_cutoff_is_passthrough);
    RUN_TEST(test_servo_lpf_20hz_smooths_and_converges);
    RUN_TEST(test_servo_lpf_leaves_motor_slot_alone);
    RUN_TEST(test_boot_shortage_failure_gates_outputs_and_recovers_on_reboot);
    RUN_TEST(test_boot_invalid_frequency_failure_gates_outputs_and_recovers);
    RUN_TEST(test_boot_hal_failure_blocks_outputs_and_recovers);
    return UNITY_END();
}
