/*
 * Host integration test for the ESP32C6_LP_MSP_IBUS2_PWM dual-IBUS target.
 *
 * Port 0 emulates the receiver (servo frames + telemetry requests), port 1
 * emulates the ESC/sensor chain.  The main loop order and the target macros
 * match main/main.c and target_config.h; no product code is stubbed except the
 * PWM sink and the MSP airspeed bridge getters.
 */

#include "fc/rc_modes.h"
#include "unity.h"

#include "fake_uart.h"
#include "bridge/msp_to_crsf.h"
#include "bridge/ibus_telemetry.h"
#include "ibus_esc.h"
#include "ibus_slave.h"
#include "pwm/pwm_output.h"
#include "rc_output.h"
#include "rx/rx.h"
#include "target_config.h"

#include <stdint.h>
#include <string.h>

#define RX_PORT 0
#define ESC_PORT 1
#define PWM_CHANNELS 9
#define SERVO_FRAME_LEN 32
#define REQUEST_LEN 4
#define RESPONSE_LEN 6
#define DIRECT_CHANNELS 14
#define TOTAL_CHANNELS 16
#define TELEMETRY_BATCH_MAX 8
#define SERVO_LOG_MAX 128

#define THROTTLE_INDEX 2
#define ARM_INDEX 4
#define ARM_LOW_US 1000
#define ARM_HIGH_US 2000
#define THROTTLE_RUN_US 1300
#define FAILSAFE_US 1500
#define THROTTLE_ZERO_US 1000

static const uint8_t kChannelMap[PWM_CHANNELS] = {1, 2, 3, 4, 6, 7, 8, 9, 10};

static uint16_t s_pwm[PWM_CHANNELS];
static uint16_t s_rxChannels[TOTAL_CHANNELS];

static bool s_receiverEnabled;
static bool s_telemetryRequestsEnabled;
static uint16_t s_receiverArmUs;

static bool s_escConnected;
static uint16_t s_escVoltage;
static uint8_t s_lastEscServo[SERVO_FRAME_LEN];
static bool s_haveEscServo;
static uint32_t s_lastEscServoMs;
static uint32_t s_servoTimes[SERVO_LOG_MAX];
static int s_servoCount;

static bool s_bridgeValid;
static float s_bridgeAirspeedKmh;

typedef struct {
    uint8_t data[RESPONSE_LEN];
    int len;
} frame_t;

static frame_t s_batch[TELEMETRY_BATCH_MAX];
static int s_batchCount;
static int s_responseTotal;

bool pwmOutputInit(void)
{
    memset(s_pwm, 0, sizeof(s_pwm));
    return true;
}

void pwmOutputSetAllUs(uint16_t pulseUs)
{
    for (int i = 0; i < PWM_CHANNELS; i++) {
        s_pwm[i] = pulseUs;
    }
}

void pwmOutputSetChannelUs(uint8_t channel, uint16_t pulseUs)
{
    if (channel < PWM_CHANNELS) {
        s_pwm[channel] = pulseUs;
    }
}

void pwmOutputDeinit(void)
{
}

void pwmOutputGetRange(uint16_t *minUs, uint16_t *maxUs)
{
    if (minUs != NULL) {
        *minUs = TARGET_PWM_MIN_US;
    }
    if (maxUs != NULL) {
        *maxUs = TARGET_PWM_MAX_US;
    }
}

bool bridgeHasValidReading(void)
{
    return s_bridgeValid;
}

float bridgeGetAirspeedKmh(void)
{
    return s_bridgeAirspeedKmh;
}

static uint16_t frameChecksum(const uint8_t *data, int len)
{
    uint16_t sum = 0;
    for (int i = 0; i < len; i++) {
        sum = (uint16_t)(sum + data[i]);
    }
    return (uint16_t)(0xFFFF - sum);
}

static void putChecksum(uint8_t *frame, int payloadLen)
{
    uint16_t chk = frameChecksum(frame, payloadLen);
    frame[payloadLen] = (uint8_t)(chk & 0xFF);
    frame[payloadLen + 1] = (uint8_t)(chk >> 8);
}

static void buildServoFrame(const uint16_t channels[TOTAL_CHANNELS],
                            uint8_t frame[SERVO_FRAME_LEN])
{
    memset(frame, 0, SERVO_FRAME_LEN);
    frame[0] = 0x20;
    frame[1] = 0x40;

    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        frame[2 + 2 * i] = (uint8_t)(channels[i] & 0xFF);
        frame[3 + 2 * i] = (uint8_t)((channels[i] >> 8) & 0x0F);
    }

    frame[3] |= (uint8_t)((channels[14] & 0x0F) << 4);
    frame[5] |= (uint8_t)(channels[14] & 0xF0);
    frame[7] |= (uint8_t)(((channels[14] >> 8) & 0x0F) << 4);

    frame[9] |= (uint8_t)((channels[15] & 0x0F) << 4);
    frame[11] |= (uint8_t)(channels[15] & 0xF0);
    frame[13] |= (uint8_t)(((channels[15] >> 8) & 0x0F) << 4);

    putChecksum(frame, SERVO_FRAME_LEN - 2);
}

static void buildRequest(uint8_t command, uint8_t address,
                         uint8_t frame[REQUEST_LEN])
{
    frame[0] = REQUEST_LEN;
    frame[1] = (uint8_t)(command | address);
    putChecksum(frame, REQUEST_LEN - 2);
}

static void buildResponse(uint8_t command, uint8_t address,
                          uint8_t first, uint8_t second,
                          uint8_t frame[RESPONSE_LEN])
{
    frame[0] = RESPONSE_LEN;
    frame[1] = (uint8_t)(command | address);
    frame[2] = first;
    frame[3] = second;
    putChecksum(frame, RESPONSE_LEN - 2);
}

static uint16_t servoChannel(const uint8_t *frame, int index)
{
    return (uint16_t)(frame[2 + 2 * index] |
                      ((uint16_t)frame[3 + 2 * index] << 8));
}

static int popPortFrame(int port, uint8_t *out, int maxLen)
{
    uint8_t head;
    if (fakeUartTakeTx(port, &head, 1) != 1) {
        return 0;
    }
    int len = head;
    if (len < 1 || len > maxLen) {
        return -1;
    }
    out[0] = head;
    int got = fakeUartTakeTx(port, out + 1, len - 1);
    if (got != len - 1) {
        return -1;
    }
    return len;
}

static void initReceiverChannels(void)
{
    s_rxChannels[0] = 1100;
    s_rxChannels[1] = 1200;
    s_rxChannels[2] = THROTTLE_RUN_US;
    s_rxChannels[3] = 1400;
    s_rxChannels[4] = ARM_LOW_US;
    s_rxChannels[5] = 1600;
    s_rxChannels[6] = 1700;
    s_rxChannels[7] = 1800;
    s_rxChannels[8] = 1900;
    s_rxChannels[9] = 2000;
    for (int i = 10; i < TOTAL_CHANNELS; i++) {
        s_rxChannels[i] = 1500;
    }
    s_rxChannels[14] = 1750;
    s_rxChannels[15] = 1999;
    s_receiverArmUs = ARM_LOW_US;
    s_rxChannels[ARM_INDEX] = s_receiverArmUs;
}

static void setReceiverArm(uint16_t armUs)
{
    s_receiverArmUs = armUs;
    s_rxChannels[ARM_INDEX] = armUs;
}

static void queueReceiverServo(void)
{
    uint8_t frame[SERVO_FRAME_LEN];
    buildServoFrame(s_rxChannels, frame);
    fakeUartQueueRx(RX_PORT, frame, SERVO_FRAME_LEN);
}

static void queueTelemetryRequest(uint8_t command, uint8_t address)
{
    uint8_t frame[REQUEST_LEN];
    buildRequest(command, address, frame);
    fakeUartQueueRx(RX_PORT, frame, REQUEST_LEN);
}

static void collectReceiverResponses(void)
{
    uint8_t frame[32];

    s_batchCount = 0;
    for (;;) {
        int len = popPortFrame(RX_PORT, frame, sizeof(frame));
        if (len == 0) {
            break;
        }
        if (len < 0) {
            continue;
        }
        if (s_batchCount < TELEMETRY_BATCH_MAX) {
            memcpy(s_batch[s_batchCount].data, frame, (size_t)len);
            s_batch[s_batchCount].len = len;
            s_batchCount++;
        }
        s_responseTotal++;
    }
}

static void answerEscRequest(const uint8_t request[REQUEST_LEN])
{
    uint8_t command = request[1] & 0xF0;
    uint8_t address = request[1] & 0x0F;
    uint8_t frame[RESPONSE_LEN];

    if (!s_escConnected) {
        return;
    }

    if (command == 0x80) {
        fakeUartQueueRx(ESC_PORT, request, REQUEST_LEN);
    } else if (command == 0x90 && address == 1) {
        buildResponse(0x90, 1, 0x03, 2, frame);
        fakeUartQueueRx(ESC_PORT, frame, RESPONSE_LEN);
    } else if (command == 0xA0 && address == 1) {
        buildResponse(0xA0, 1, (uint8_t)(s_escVoltage & 0xFF),
                      (uint8_t)(s_escVoltage >> 8), frame);
        fakeUartQueueRx(ESC_PORT, frame, RESPONSE_LEN);
    }
}

static void serviceEsc(uint32_t ms)
{
    uint8_t frame[64];
    bool responded = false;

    for (;;) {
        int len = popPortFrame(ESC_PORT, frame, sizeof(frame));
        if (len == 0) {
            break;
        }
        if (len < 0) {
            continue;
        }
        if (len == SERVO_FRAME_LEN) {
            memcpy(s_lastEscServo, frame, SERVO_FRAME_LEN);
            s_haveEscServo = true;
            s_lastEscServoMs = ms;
            if (s_servoCount < SERVO_LOG_MAX) {
                s_servoTimes[s_servoCount] = ms;
            }
            s_servoCount++;
        } else if (len == REQUEST_LEN) {
            answerEscRequest(frame);
            responded = true;
        }
    }

    if (responded) {
        fakeClockSetUs(ms * 1000u + 500u);
        ibusEscProcess(rxGetChannels(), rcOutputIsArmed());
    }
}

static void tick(uint32_t ms)
{
    fakeClockSetMs(ms);
    fakeClockSetUs(ms * 1000u);

    if (s_receiverEnabled && (ms % 7u) == 0) {
        queueReceiverServo();
    }
    if (s_telemetryRequestsEnabled && (ms % 7u) == 0) {
        queueTelemetryRequest(0x90, 1);
    }

    ibusSlaveProcess();
    rxProcess();
    rcOutputProcess(rxGetChannels(), NULL, OUTPUT_MODE_MANUAL, 1000u);
    ibusEscProcess(rxGetChannels(), rcOutputIsArmed());
    ibusTelemetryProcess();

    collectReceiverResponses();
    serviceEsc(ms);
}

static void runTicks(uint32_t fromMs, uint32_t toMs)
{
    for (uint32_t ms = fromMs; ms <= toMs; ms++) {
        tick(ms);
    }
}

static void resetSystem(void)
{
    fakeUartReset();

    s_receiverEnabled = true;
    s_telemetryRequestsEnabled = false;
    s_escConnected = true;
    s_escVoltage = 1234;
    s_bridgeValid = true;
    s_bridgeAirspeedKmh = 5.0f;

    s_haveEscServo = false;
    s_lastEscServoMs = 0;
    memset(s_lastEscServo, 0, sizeof(s_lastEscServo));
    memset(s_servoTimes, 0, sizeof(s_servoTimes));
    s_servoCount = 0;
    s_batchCount = 0;
    s_responseTotal = 0;
    memset(s_batch, 0, sizeof(s_batch));
    memset(s_pwm, 0, sizeof(s_pwm));

    initReceiverChannels();

    TEST_ASSERT_TRUE(rxInit());
    /* rcOutputInit no longer reloads the mode table; the firmware loads it once
     * at boot before storageLoad(). */
    TEST_ASSERT_TRUE(rcModesInit());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(ibusSlaveInit());
    TEST_ASSERT_TRUE(ibusEscInit());
    TEST_ASSERT_TRUE(ibusTelemetryInit());
}

static void armFromMs21(void)
{
    setReceiverArm(ARM_LOW_US);
    runTicks(1, 20);
    setReceiverArm(ARM_HIGH_US);
    tick(21);
}

static void runNormalLinkTo(uint32_t lastMs)
{
    armFromMs21();
    if (lastMs > 21) {
        runTicks(22, lastMs);
    }
}

static void assertSensorResponse(const frame_t *frame, uint8_t commandAddress,
                                 uint8_t first, uint8_t second)
{
    TEST_ASSERT_EQUAL_INT(RESPONSE_LEN, frame->len);
    TEST_ASSERT_EQUAL_HEX8(RESPONSE_LEN, frame->data[0]);
    TEST_ASSERT_EQUAL_HEX8(commandAddress, frame->data[1]);
    TEST_ASSERT_EQUAL_HEX8(first, frame->data[2]);
    TEST_ASSERT_EQUAL_HEX8(second, frame->data[3]);

    uint16_t chk = frameChecksum(frame->data, 4);
    TEST_ASSERT_EQUAL_HEX8(chk & 0xFF, frame->data[4]);
    TEST_ASSERT_EQUAL_HEX8(chk >> 8, frame->data[5]);
}

static void assertEscServoMatchesReceiver(void)
{
    TEST_ASSERT_TRUE(s_haveEscServo);
    TEST_ASSERT_EQUAL_HEX8(0x20, s_lastEscServo[0]);
    TEST_ASSERT_EQUAL_HEX8(0x40, s_lastEscServo[1]);

    uint16_t chk = frameChecksum(s_lastEscServo, SERVO_FRAME_LEN - 2);
    uint16_t received = (uint16_t)((uint16_t)s_lastEscServo[SERVO_FRAME_LEN - 2] |
                                   ((uint16_t)s_lastEscServo[SERVO_FRAME_LEN - 1] << 8));
    TEST_ASSERT_EQUAL_UINT16(chk, received);

    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        TEST_ASSERT_EQUAL_UINT16(s_rxChannels[i], servoChannel(s_lastEscServo, i));
    }
}

static void assertPwmFollowsReceiver(void)
{
    for (int i = 0; i < PWM_CHANNELS; i++) {
        uint8_t channel = kChannelMap[i];
        uint16_t expected = s_rxChannels[channel - 1];
        if (channel == 3 && !rcOutputIsArmed()) {
            expected = THROTTLE_ZERO_US;
        }
        TEST_ASSERT_EQUAL_UINT16(expected, s_pwm[i]);
    }
}

static void queueTelemetrySet(void)
{
    queueTelemetryRequest(0x90, 1);
    queueTelemetryRequest(0x90, 2);
    queueTelemetryRequest(0xA0, 1);
    queueTelemetryRequest(0xA0, 2);
}

void setUp(void)
{
    resetSystem();
}

void tearDown(void)
{
}

void test_normal_link_pwm_esc_and_receiver_telemetry(void)
{
    runNormalLinkTo(29);

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPwmFollowsReceiver();
    assertEscServoMatchesReceiver();
    TEST_ASSERT_EQUAL_UINT32(28, s_lastEscServoMs);

    queueTelemetrySet();
    tick(30);

    TEST_ASSERT_EQUAL_INT(4, s_batchCount);
    assertSensorResponse(&s_batch[0], 0x91, 0x03, 2);
    assertSensorResponse(&s_batch[1], 0x92, 0x7E, 2);
    assertSensorResponse(&s_batch[2], 0xA1, (uint8_t)(s_escVoltage & 0xFF),
                         (uint8_t)(s_escVoltage >> 8));
    assertSensorResponse(&s_batch[3], 0xA2, 5, 0);
}

void test_receiver_link_loss_enters_failsafe(void)
{
    runNormalLinkTo(29);
    s_receiverEnabled = false;

    runTicks(30, 128);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    TEST_ASSERT_EQUAL_UINT16(1100, s_pwm[0]);
    TEST_ASSERT_EQUAL_UINT16(THROTTLE_RUN_US, s_pwm[THROTTLE_INDEX]);

    runTicks(129, 133);
    TEST_ASSERT_FALSE(rcOutputIsArmed());

    for (int i = 0; i < PWM_CHANNELS; i++) {
        uint16_t expected = (i == THROTTLE_INDEX) ? THROTTLE_ZERO_US : FAILSAFE_US;
        TEST_ASSERT_EQUAL_UINT16(expected, s_pwm[i]);
    }

    TEST_ASSERT_TRUE(s_haveEscServo);
    TEST_ASSERT_EQUAL_UINT32(133, s_lastEscServoMs);
    TEST_ASSERT_EQUAL_HEX8(0x20, s_lastEscServo[0]);
    TEST_ASSERT_EQUAL_HEX8(0x40, s_lastEscServo[1]);
    TEST_ASSERT_EQUAL_UINT16(THROTTLE_ZERO_US,
                             servoChannel(s_lastEscServo, THROTTLE_INDEX));
    TEST_ASSERT_EQUAL_UINT16(THROTTLE_ZERO_US,
                             servoChannel(s_lastEscServo, ARM_INDEX));
    for (int i = 0; i < DIRECT_CHANNELS; i++) {
        if (i == THROTTLE_INDEX || i == ARM_INDEX) {
            continue;
        }
        TEST_ASSERT_EQUAL_UINT16(FAILSAFE_US, servoChannel(s_lastEscServo, i));
    }

    uint16_t chk = frameChecksum(s_lastEscServo, SERVO_FRAME_LEN - 2);
    uint16_t received = (uint16_t)((uint16_t)s_lastEscServo[SERVO_FRAME_LEN - 2] |
                                   ((uint16_t)s_lastEscServo[SERVO_FRAME_LEN - 1] << 8));
    TEST_ASSERT_EQUAL_UINT16(chk, received);
}

void test_esc_disconnected_voltage_invalid_airspeed_alive(void)
{
    s_escConnected = false;
    runNormalLinkTo(39);

    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPwmFollowsReceiver();

    queueTelemetrySet();
    tick(40);

    TEST_ASSERT_EQUAL_INT(4, s_batchCount);
    assertSensorResponse(&s_batch[0], 0x91, 0x03, 2);
    assertSensorResponse(&s_batch[1], 0x92, 0x7E, 2);
    assertSensorResponse(&s_batch[2], 0xA1, 0x00, 0x80);
    assertSensorResponse(&s_batch[3], 0xA2, 5, 0);

    ibusEscVoltage_t voltage;
    TEST_ASSERT_FALSE(ibusEscGetVoltage(&voltage));
}

void test_no_loopback_next_request_still_parsed(void)
{
    runNormalLinkTo(29);

    queueTelemetryRequest(0x90, 1);
    tick(30);
    TEST_ASSERT_EQUAL_INT(1, s_batchCount);
    assertSensorResponse(&s_batch[0], 0x91, 0x03, 2);

    queueTelemetryRequest(0xA0, 1);
    tick(31);
    TEST_ASSERT_EQUAL_INT(1, s_batchCount);
    assertSensorResponse(&s_batch[0], 0xA1, (uint8_t)(s_escVoltage & 0xFF),
                         (uint8_t)(s_escVoltage >> 8));
}

void test_fixed_tick_counts_no_duplicate_or_lost_frames(void)
{
    s_telemetryRequestsEnabled = true;

    int telemetryRequests = 0;

    for (uint32_t ms = 1; ms <= 700; ms++) {
        if (ms == 21) {
            setReceiverArm(ARM_HIGH_US);
        }
        tick(ms);

        if ((ms % 7u) == 0) {
            telemetryRequests++;
            TEST_ASSERT_EQUAL_INT(1, s_batchCount);
            assertSensorResponse(&s_batch[0], 0x91, 0x03, 2);
        } else {
            TEST_ASSERT_EQUAL_INT(0, s_batchCount);
        }
    }

    TEST_ASSERT_EQUAL_INT(100, telemetryRequests);
    TEST_ASSERT_EQUAL_INT(100, s_responseTotal);

    TEST_ASSERT_EQUAL_INT(100, s_servoCount);
    for (int i = 0; i < s_servoCount && i < SERVO_LOG_MAX; i++) {
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(7 * (i + 1)), s_servoTimes[i]);
    }

    TEST_ASSERT_TRUE(s_haveEscServo);
    TEST_ASSERT_EQUAL_UINT32(700, s_lastEscServoMs);
    TEST_ASSERT_EQUAL_HEX8(0x20, s_lastEscServo[0]);
    TEST_ASSERT_EQUAL_HEX8(0x40, s_lastEscServo[1]);
    TEST_ASSERT_TRUE(rcOutputIsArmed());
    assertPwmFollowsReceiver();
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_link_pwm_esc_and_receiver_telemetry);
    RUN_TEST(test_receiver_link_loss_enters_failsafe);
    RUN_TEST(test_esc_disconnected_voltage_invalid_airspeed_alive);
    RUN_TEST(test_no_loopback_next_request_still_parsed);
    RUN_TEST(test_fixed_tick_counts_no_duplicate_or_lost_frames);
    return UNITY_END();
}
