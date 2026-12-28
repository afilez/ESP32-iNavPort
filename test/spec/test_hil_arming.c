/*
 * HIL receiver-to-arm host test.
 *
 * Links the real rx/rx.c HIL branch (rx.c:611-624), the failsafe service and
 * the O3 output layer, then drives the same 10 ms control cadence the firmware
 * uses.  MSP_SET_RAW_RC only forwards the frame to hilInjectRc()
 * (main/protocol/msp/msp_fc.c:5082-5099, pinned by test_msp_fc), so the
 * scenario injects straight into the HIL store and pumps rxProcess(); linking
 * the 6000-line MSP handler here would add doubles, not coverage.
 */
#include "unity.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/pin_plan.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fake_uart.h"
#include "fc/hil.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "mock_pwm.h"
#include "nav/nav.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#define HIL_TEST_PWM_CHANNELS 7
#define CONTROL_PERIOD_US     10000u

/* iNav fc/failsafe.h PERIOD_RXDATA_RECOVERY plus the default
 * failsafe_recovery_delay (5 x 100 ms): the link goes UP only after this much
 * valid data since the last failure timestamp. */
#define LINK_RECOVERY_MS (200u + 500u)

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

bool navigationIsBlockingArming(void)
{
    return false;
}

bool feature(uint32_t mask)
{
    (void)mask;
    return false;
}

bool attitudeGetPreparedImu(imuSample_t *out)
{
    (void)out;
    return false;
}

/* iNav default mode ranges (fc/rc_modes.c s_defaultConditions): ARM on AUX1
 * steps 24..48.  Raw wire order follows the default AETR map: CH3 throttle,
 * CH4 yaw. */
static void hilFrame(uint16_t *frame, uint16_t throttleUs)
{
    frame[0] = 1500;
    frame[1] = 1500;
    frame[2] = throttleUs; /* raw CH3: throttle */
    frame[3] = 1500; /* raw CH4: yaw */
    frame[4] = 2000; /* AUX1: ARM */
    frame[5] = 1000;
    frame[6] = 1000;
    frame[7] = 1000;
}

static void pumpControl(uint8_t ticks, const uint16_t *frame, uint8_t count)
{
    for (uint8_t i = 0; i < ticks; ++i) {
        uint32_t nowMs = fakeClockGetMs() + 10u;

        fakeClockSetMs(nowMs);
        fakeClockSetUs(nowMs * 1000u);
        hilInjectRc(frame, count, nowMs);
        rxProcess();
        rcOutputProcess(rxGetChannels(), NULL, OUTPUT_MODE_MANUAL,
                        CONTROL_PERIOD_US);
    }
}

void setUp(void)
{
    mockPwmReset();
    pwmOutputDeinit();
    (void)paramInit();
    pgResetAll();
    installFixtureMixer();
    {
        serialConfig_t cfg;

        TEST_ASSERT_TRUE(portConfigGetSerialConfig(&cfg));
        TEST_ASSERT_TRUE(pinPlanRefresh(&cfg));
    }
    rcModesResetConditions();
    TEST_ASSERT_TRUE(pwmOutputSetRange(TARGET_PWM_MIN_US, TARGET_PWM_MAX_US));
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());

    /*
     * No serial RX port is configured: the HIL pump must not depend on one.
     * rxApplyConfig(NULL) takes the compiled defaults without opening a UART.
     */
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));

    fakeUartReset();
    fakeClockSetMs(0u);
    fakeClockSetUs(0u);
    hilInit();
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
}

void tearDown(void)
{
    hilSetActive(false);
}

/*
 * Scenario: the FC boots, the simulator connects one second later and sends
 * 8 channels at 100 Hz with throttle 1000 and AUX1 2000.  iNav's throttle rule
 * (fc_core.c:228-236) sees 1000 < min_check 1100, so the only blocker can be
 * the link; it is already UP because the recovery window since boot elapsed.
 */
static void test_hil_arms_with_low_throttle(void)
{
    uint16_t frame[8];

    hilSetActive(true);
    fakeClockSetMs(1000u);
    fakeClockSetUs(1000000u);
    hilFrame(frame, 1000u);

    pumpControl(2u, frame, 8u);

    TEST_ASSERT_TRUE_MESSAGE(rcOutputIsArmed(),
                             "HIL low-throttle arming did not complete");
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
}

/*
 * The same session connecting immediately after failsafeReset(): the link
 * stays DOWN for the recovery window even though frames arrive every 10 ms,
 * then goes UP.  This is iNav's recovery rule, not a HIL-specific block.
 */
static void test_hil_link_waits_for_the_recovery_window(void)
{
    uint16_t frame[8];
    uint8_t ticks = (uint8_t)(LINK_RECOVERY_MS / 10u);

    hilSetActive(true);
    hilFrame(frame, 1000u);

    pumpControl(1u, frame, 8u);
    TEST_ASSERT_FALSE(failsafeIsReceivingRxData());
    TEST_ASSERT_EQUAL_HEX32(ARMING_DISABLED_RC_LINK |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());

    pumpControl(ticks, frame, 8u);
    TEST_ASSERT_TRUE(failsafeIsReceivingRxData());
    TEST_ASSERT_TRUE(rcOutputIsArmed());
}

/*
 * If the harness sends a mid throttle, iNav's rule blocks arming and the new
 * flag reports it.  No HIL bypass is allowed.
 */
static void test_hil_mid_throttle_reports_the_throttle_flag(void)
{
    uint16_t frame[8];

    hilSetActive(true);
    fakeClockSetMs(1000u);
    fakeClockSetUs(1000000u);
    hilFrame(frame, 1500u);

    pumpControl(5u, frame, 8u);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(ARMING_DISABLED_THROTTLE |
                            ARMING_DISABLED_ARM_SWITCH,
                            rcOutputArmingDisableFlags());

    /* Lowering the stick to 1000 clears the flag and arms on the next tick. */
    hilFrame(frame, 1000u);
    pumpControl(1u, frame, 8u);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
}

static void test_hil_without_arm_switch_stays_disarmed(void)
{
    uint16_t frame[8];

    hilSetActive(true);
    fakeClockSetMs(1000u);
    fakeClockSetUs(1000000u);
    hilFrame(frame, 1000u);
    frame[4] = 1000u;

    pumpControl(5u, frame, 8u);

    TEST_ASSERT_FALSE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_HEX32(0u, rcOutputArmingDisableFlags());
}

static void test_hil_throttle_low_follows_min_check_parameter(void)
{
    uint16_t frame[8];
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("min_check", 1200, &applied));
    TEST_ASSERT_EQUAL_INT32(1200, applied);
    TEST_ASSERT_TRUE(rxApplyConfig(NULL));

    hilSetActive(true);
    fakeClockSetMs(1000u);
    fakeClockSetUs(1000000u);

    hilFrame(frame, 1150u);
    pumpControl(1u, frame, 8u);
    TEST_ASSERT_TRUE(rcModesThrottleStickIsLow());

    hilFrame(frame, 1250u);
    pumpControl(1u, frame, 8u);
    TEST_ASSERT_FALSE(rcModesThrottleStickIsLow());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_hil_arms_with_low_throttle);
    RUN_TEST(test_hil_link_waits_for_the_recovery_window);
    RUN_TEST(test_hil_mid_throttle_reports_the_throttle_flag);
    RUN_TEST(test_hil_without_arm_switch_stays_disarmed);
    RUN_TEST(test_hil_throttle_low_follows_min_check_parameter);
    return UNITY_END();
}