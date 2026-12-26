/*
 * FC_C6_NOGYRO no-sensor/no-I2C runtime gating and arming-safety test.
 *
 * Covers N7/N8 candidate PWM arming errors, N9 sensor gates skipped even with
 * panicking sensor doubles, N10 non-sensor blockers preserved, and N11 tail
 * plain-PWM candidates remaining available without I2C.
 */
#include "unity.h"

#if defined(CONFIG_TARGET_FC_C6_GY87)
#error "NOGYRO test must not inherit FC_C6_GY87"
#endif
#if defined(CONFIG_TARGET_FC_S3_GY87)
#error "NOGYRO test must not inherit FC_S3_GY87"
#endif
#if !defined(CONFIG_TARGET_FC_C6_NOGYRO) || !CONFIG_TARGET_FC_C6_NOGYRO
#error "NOGYRO test requires CONFIG_TARGET_FC_C6_NOGYRO=1"
#endif

#include "attitude/attitude.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/pin_plan.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "control/setpoint.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "hal_pwm.h"
#include "mock_pwm.h"
#include "pwm/output_candidate.h"
#include "pwm/output_model.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#if defined(TARGET_I2C_PORT) || defined(TARGET_I2C_SDA) || \
    defined(TARGET_I2C_SCL) || defined(TARGET_I2C_HZ)
#error "FC_C6_NOGYRO test must not define TARGET_I2C_* pins"
#endif

#define TEST_CONTROL_PERIOD_US 10000u

static uint32_t s_nowMs;
static rcChannels_t s_rx;
static int s_logCount;

static const sensorHealth_t s_sickHealth = {
    .imuPresent = true,
    .baroPresent = true,
    .magPresent = true,
};

static bool s_healthNull;
static int s_sensorHealthCalls;
static int s_sensorHardwareHealthCalls;
static int s_calibGyroCalls;
static int s_calibAnyCalls;
static int s_calibAccelCalls;
static int s_calibMagCalls;
static int s_baroCalibrationCalls;
static int s_baroDetectedCalls;
static int s_mspFrameCalls;
static int s_mspCalibratedCalls;
static int s_attitudeSnapshotCalls;

static bool s_navBlocksArming;
static uint32_t s_systemLoadPercent;
static int s_consoleMode;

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

uint32_t platformMillis(void)
{
    return s_nowMs;
}

void fcLogPrintf(const char *fmt, ...)
{
    (void)fmt;
    ++s_logCount;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

/*
 * Sensor doubles that emulate a broken/blocking legacy sensor state.  On a
 * NOGYRO target none of these may be consulted by the arming decision.
 */
const sensorHealth_t *sensorBusHealth(void)
{
    ++s_sensorHealthCalls;
    return s_healthNull ? NULL : &s_sickHealth;
}

bool sensorBusHardwareHealthy(void)
{
    ++s_sensorHardwareHealthCalls;
    return false;
}

bool calibGyroCalibrationComplete(void)
{
    ++s_calibGyroCalls;
    return false;
}

bool calibIsAnyCalibrating(void)
{
    ++s_calibAnyCalls;
    return true;
}

bool calibAccelCalibrationComplete(void)
{
    ++s_calibAccelCalls;
    return false;
}

bool calibMagCalibrationComplete(void)
{
    ++s_calibMagCalls;
    return false;
}

bool baroIsCalibrationComplete(void)
{
    ++s_baroCalibrationCalls;
    return false;
}

bool sensorBusBaroDetected(void)
{
    ++s_baroDetectedCalls;
    return true;
}

uint32_t mspSensorGetFrameCount(void)
{
    ++s_mspFrameCalls;
    return 1u;
}

bool mspSensorIsCalibrated(void)
{
    ++s_mspCalibratedCalls;
    return false;
}

bool attitudeGetSnapshot(attitudeSnapshot_t *out)
{
    ++s_attitudeSnapshotCalls;
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->valid = false;
    }
    return true;
}

bool navigationIsBlockingArming(void)
{
    return s_navBlocksArming;
}

uint32_t schedulerGetSystemLoadPercent(void)
{
    return s_systemLoadPercent;
}

int consoleMode(void)
{
    return s_consoleMode;
}

static void resetSensorDoubles(void)
{
    s_healthNull = false;
    s_sensorHealthCalls = 0;
    s_sensorHardwareHealthCalls = 0;
    s_calibGyroCalls = 0;
    s_calibAnyCalls = 0;
    s_calibAccelCalls = 0;
    s_calibMagCalls = 0;
    s_baroCalibrationCalls = 0;
    s_baroDetectedCalls = 0;
    s_mspFrameCalls = 0;
    s_mspCalibratedCalls = 0;
    s_attitudeSnapshotCalls = 0;
    s_navBlocksArming = false;
    s_systemLoadPercent = 0u;
    s_consoleMode = 0;
}

static void setMotorRules(uint8_t count)
{
    motorMixer_t motor = {65536, 0, 0, 0};

    motorProfileReset();
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &motor));
    }
}

static void setServoRulesSequential(uint8_t firstTarget, uint8_t count)
{
    servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        servoMixer_t rule = terminator;

        if (i < count) {
            rule.targetChannel = (uint8_t)(firstTarget + i);
            rule.rate = 100;
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
    loadCustomServoMixer();
}

static void installBasicOutputs(void)
{
    setMotorRules(1u);
    setServoRulesSequential(0u, 1u);
}

static void makeChannels(rcChannels_t *channels, uint16_t armUs,
                         uint16_t throttleUs)
{
    memset(channels, 0, sizeof(*channels));
    channels->count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        channels->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    channels->channel[3].data = throttleUs;
    channels->channel[4].data = armUs;
    channels->valid = true;
    channels->lastUpdateMs = s_nowMs;
}

static void applyChannels(const rcChannels_t *channels)
{
    s_rx = *channels;
    rcOutputProcess(channels, NULL, OUTPUT_MODE_MANUAL, TEST_CONTROL_PERIOD_US);
}

static void assertMaskAgreesWithDecision(void)
{
    if (rcOutputIsArmed()) {
        TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    } else {
        TEST_ASSERT_NOT_EQUAL(0u, rcOutputArmingDisableFlags());
    }
}

static void assertBlockedWith(uint32_t expectedFlags)
{
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(expectedFlags, rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

static void assertNoSensorDoubleCalled(void)
{
    TEST_ASSERT_EQUAL_INT(0, s_sensorHealthCalls);
    TEST_ASSERT_EQUAL_INT(0, s_sensorHardwareHealthCalls);
    TEST_ASSERT_EQUAL_INT(0, s_calibGyroCalls);
    TEST_ASSERT_EQUAL_INT(0, s_calibAnyCalls);
    TEST_ASSERT_EQUAL_INT(0, s_calibAccelCalls);
    TEST_ASSERT_EQUAL_INT(0, s_calibMagCalls);
    TEST_ASSERT_EQUAL_INT(0, s_baroCalibrationCalls);
    TEST_ASSERT_EQUAL_INT(0, s_baroDetectedCalls);
    TEST_ASSERT_EQUAL_INT(0, s_mspFrameCalls);
    TEST_ASSERT_EQUAL_INT(0, s_mspCalibratedCalls);
    TEST_ASSERT_EQUAL_INT(0, s_attitudeSnapshotCalls);
}

static void recoverFailsafeState(void)
{
    rcChannels_t off;

    if (!failsafeIsActive()) {
        return;
    }
    memset(&off, 0, sizeof(off));
    off.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        off.channel[i].data = RC_CHANNEL_CENTER_US;
    }
    off.channel[4].data = 1000u;
    off.valid = true;
    rcModesUpdateActivated(&off);
    failsafeStartMonitoring();
    s_nowMs += 800u;
    failsafeOnRxResume();
    failsafeUpdateState();
    for (uint8_t i = 0; i < 4u && failsafeIsActive(); ++i) {
        s_nowMs += PERIOD_OF_30_SECONDS + 1u;
        failsafeOnRxResume();
        failsafeUpdateState();
    }
}

void setUp(void)
{
    pwmOutputDeinit();
    mockPwmReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    resetSensorDoubles();
    stateFlags = 0u;
    TEST_ASSERT_TRUE(featureInit());
    portConfigInit();
    rcModesResetConditions();
    recoverFailsafeState();
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    memset(&s_rx, 0, sizeof(s_rx));
    s_rx.count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; ++i) {
        s_rx.channel[i].data = RC_CHANNEL_CENTER_US;
    }
    s_rx.channel[4].data = 1000u;
    s_nowMs = 1000u + 800u;
    failsafeOnValidDataReceived();
    s_logCount = 0;
    installBasicOutputs();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
}

void tearDown(void)
{
}

static void runNoSensorCase(bool healthNull)
{
    rcChannels_t channels;

    s_healthNull = healthNull;
    makeChannels(&channels, 1000u, 1000u);
    applyChannels(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    assertNoSensorDoubleCalled();

    channels.channel[4].data = 2000u;
    applyChannels(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    assertNoSensorDoubleCalled();
}

static void test_n9_no_sensor_gates_with_non_null_health(void)
{
    runNoSensorCase(false);
}

static void test_n9_no_sensor_gates_with_null_health(void)
{
    runNoSensorCase(true);
}

static void test_n7_unassigned_optional_servo_does_not_set_pwm_error(void)
{
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;

    setMotorRules(1u);
    setServoRulesSequential(0u, 14u);
    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_EQUAL_UINT8(12u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(3u, plan->unassignedServoCount);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    TEST_ASSERT_TRUE(rcOutputInit());

    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags() &
                                    ARMING_DISABLED_PWM_OUTPUT_ERROR);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();
}

static void test_n8_missing_motor_sets_pwm_error(void)
{
    const outputCandidatePlan_t *plan;
    rcChannels_t channels;
    char err[96] = "";

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, SERIAL_FUNCTION_UNUSED_1, NULL,
                                         err, sizeof(err)));
    setMotorRules(8u);
    setServoRulesSequential(0u, 0u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_TRUE(plan->motorMissing);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_TRUE(rcOutputInit());

    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_PWM_OUTPUT_ERROR |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n8_invalid_frequency_sets_pwm_error(void)
{
    outputCandidateInput_t input;
    outputCandidatePlan_t badPlan;
    rcChannels_t channels;

    TEST_ASSERT_TRUE(rcOutputInit());
    memset(&input, 0, sizeof(input));
    input.table = outputModelCandidateTable();
    input.motorRequested = 1u;
    input.motorFrequencyHz = 333u;
    input.servoFrequencyHz = 1000001u;
    input.servoRuleCount = 1u;
    input.servoRuleTargets[0] = 0u;
    TEST_ASSERT_FALSE(outputCandidateResolve(&input, &badPlan));
    TEST_ASSERT_FALSE(badPlan.frequencyValid);
    TEST_ASSERT_NOT_NULL(strstr(badPlan.error, "frequency"));
    outputModelTestSetPlan(&badPlan);

    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_PWM_OUTPUT_ERROR |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_rc_link_blocker_preserved(void)
{
    rcChannels_t channels;

    failsafeReset();
    failsafeStartMonitoring();
    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_RC_LINK | ARMING_DISABLED_ARM_SWITCH);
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

static void test_n10_failsafe_system_blocker_preserved(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    enterConfirmedFailsafe(&channels, FAILSAFE_PROCEDURE_DROP_IT);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_TRUE(failsafeArmingDisabledBySystem());

    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_NOT_EQUAL(0u, rcOutputArmingDisableFlags() &
                                   ARMING_DISABLED_FAILSAFE_SYSTEM);
    assertMaskAgreesWithDecision();
}

static void test_n10_throttle_blocker_preserved(void)
{
    rcChannels_t channels;

    makeChannels(&channels, 2000u, 1600u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_THROTTLE | ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_cli_blocker_preserved(void)
{
    rcChannels_t channels;

    s_consoleMode = 2;
    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_CLI | ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_system_overloaded_blocker_preserved(void)
{
    rcChannels_t channels;

    s_systemLoadPercent = 100u;
    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_SYSTEM_OVERLOADED |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_navigation_blocker_preserved(void)
{
    rcChannels_t channels;

    s_navBlocksArming = true;
    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_NAVIGATION_UNSAFE |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_boxfailsafe_blocker_preserved(void)
{
    rcChannels_t channels;

    modeActivationConditions[1].modeId = BOXFAILSAFE;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    makeChannels(&channels, 2000u, 1000u);
    channels.channel[5].data = 2000u;
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_BOXFAILSAFE |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_servo_autotrim_blocker_preserved(void)
{
    rcChannels_t channels;

    modeActivationConditions[1].modeId = BOXSERVOAUTOTRIM;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    makeChannels(&channels, 2000u, 1000u);
    channels.channel[5].data = 2000u;
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_SERVO_AUTOTRIM |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_prearm_blocker_preserved(void)
{
    rcChannels_t channels;

    modeActivationConditions[1].modeId = BOXPREARM;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    /* Prearm is configured but not active: the prearm timeout blocks arming. */
    makeChannels(&channels, 2000u, 1000u);
    channels.channel[5].data = 1000u;
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_NO_PREARM |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_landing_detected_blocker_preserved(void)
{
    rcChannels_t channels;

    ENABLE_STATE(LANDING_DETECTED);
    makeChannels(&channels, 2000u, 1000u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_LANDING_DETECTED |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_rollpitch_not_centered_blocker_preserved(void)
{
    rcChannels_t channels;

    ENABLE_STATE(AIRPLANE);
    modeActivationConditions[1].modeId = BOXNAVLAUNCH;
    modeActivationConditions[1].auxChannelIndex = 1U;
    modeActivationConditions[1].range.startStep = 24U;
    modeActivationConditions[1].range.endStep = 48U;

    makeChannels(&channels, 2000u, 1000u);
    channels.channel[5].data = 2000u;
    channels.channel[0].data = 1600u;
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_ROLLPITCH_NOT_CENTERED |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n10_arm_switch_decision_matches_mask(void)
{
    rcChannels_t channels;

    /* No blockers: held ARM switch arms and clears the reported mask. */
    makeChannels(&channels, 1000u, 1000u);
    applyChannels(&channels);
    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());

    channels.channel[4].data = 2000u;
    applyChannels(&channels);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
    assertMaskAgreesWithDecision();

    /* With a blocker active the ARM switch bit is reported and stays disarmed. */
    rcOutputForceDisarm();
    makeChannels(&channels, 2000u, 1600u);
    applyChannels(&channels);
    assertBlockedWith(ARMING_DISABLED_THROTTLE |
                      ARMING_DISABLED_ARM_SWITCH);
}

static void test_n11_tail_plain_pwm_remain_available_candidates(void)
{
    static const uint8_t expectedSourceS[] = {
        0, 1, 2, 3, 4, 6, 8, 9, 12, 13,
    };
    const outputCandidatePlan_t *plan;
    char err[96] = "";

    TEST_ASSERT_EQUAL_INT(0, TARGET_SENSOR_SUPPORT);
    TEST_ASSERT_EQUAL_INT(0, TARGET_I2C_SUPPORT);

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    portConfigInit();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, SERIAL_FUNCTION_GPS, NULL, err,
                                         sizeof(err)));
    setMotorRules(1u);
    setServoRulesSequential(0u, 10u);

    TEST_ASSERT_FALSE(outputModelBootResolve());
    plan = outputModelPlan();
    TEST_ASSERT_NOT_NULL(plan);
    TEST_ASSERT_TRUE(plan->frequencyValid);
    TEST_ASSERT_FALSE(plan->motorMissing);
    TEST_ASSERT_EQUAL_UINT8(10u, plan->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, plan->unassignedServoCount);
    TEST_ASSERT_NOT_NULL(strstr(plan->error, "servo"));
    for (uint8_t i = 0; i < 10u; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedSourceS[i], plan->outputs[i].sourceS);
    }
    /* S13 (GPIO2) and S14 (GPIO3) are plain PWM, not claimed by I2C. */
    TEST_ASSERT_EQUAL_UINT8(12u, plan->outputs[8].sourceS);
    TEST_ASSERT_EQUAL_INT8(2, plan->outputs[8].pin);
    TEST_ASSERT_EQUAL_UINT8(13u, plan->outputs[9].sourceS);
    TEST_ASSERT_EQUAL_INT8(3, plan->outputs[9].pin);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_n9_no_sensor_gates_with_non_null_health);
    RUN_TEST(test_n9_no_sensor_gates_with_null_health);
    RUN_TEST(test_n7_unassigned_optional_servo_does_not_set_pwm_error);
    RUN_TEST(test_n8_missing_motor_sets_pwm_error);
    RUN_TEST(test_n8_invalid_frequency_sets_pwm_error);
    RUN_TEST(test_n10_rc_link_blocker_preserved);
    RUN_TEST(test_n10_failsafe_system_blocker_preserved);
    RUN_TEST(test_n10_throttle_blocker_preserved);
    RUN_TEST(test_n10_cli_blocker_preserved);
    RUN_TEST(test_n10_system_overloaded_blocker_preserved);
    RUN_TEST(test_n10_navigation_blocker_preserved);
    RUN_TEST(test_n10_boxfailsafe_blocker_preserved);
    RUN_TEST(test_n10_servo_autotrim_blocker_preserved);
    RUN_TEST(test_n10_prearm_blocker_preserved);
    RUN_TEST(test_n10_landing_detected_blocker_preserved);
    RUN_TEST(test_n10_rollpitch_not_centered_blocker_preserved);
    RUN_TEST(test_n10_arm_switch_decision_matches_mask);
    RUN_TEST(test_n11_tail_plain_pwm_remain_available_candidates);
    return UNITY_END();
}
