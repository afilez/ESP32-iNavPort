/*
 * TODO 9 - in-flight adjustments, STEP mode.
 *
 * Contract: .sisyphus/plans/kernel-inav-alignment.md TODO 9.
 *
 * The STEP threshold, clamp, slot and persistence cases drive
 * processRcAdjustments() directly.  The YAW_P case is end to end: it runs
 * controlProcess() before and after the adjustment and compares the yaw pulse
 * that reaches the PWM mock, so a stored value that never reaches the live PID
 * cache would fail.
 */
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "unity.h"

#include <stdint.h>
#include <string.h>

#include "attitude/attitude.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/storage.h"
#include "control/control.h"
#include "control/mixer.h"
#include "control/pid.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/rc_adjustments.h"
#include "fake_clock.h"
#include "fake_storage.h"
#include "hal_pwm.h"
#include "hal_storage.h"
#include "math/fixed.h"
#include "msp_fc.h"
#include "mock_pwm.h"
#include "rc/failsafe.h"
#include "rc/rc_channels.h"
#include "rc/rc_output.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"

#define CMD_ADJUSTMENT_RANGES 52
#define CMD_SET_ADJUSTMENT_RANGE 53

#define AUX0_CHANNEL  (NON_AUX_CHANNEL_COUNT + 0)
#define AUX1_CHANNEL  (NON_AUX_CHANNEL_COUNT + 1)
#define AUX2_CHANNEL  (NON_AUX_CHANNEL_COUNT + 2)
#define ARM_CHANNEL   (NON_AUX_CHANNEL_COUNT + 0)
#define YAW_STICK_US  1500
#define CONTROL_DT_US 10000U
#define YAW_PWM_INDEX 3

/* pidProfile_t.pid[axis][term] order. */
#define TERM_P  0
#define TERM_I  1
#define TERM_D  2
#define TERM_FF 3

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

static void makeChannels(rcChannels_t *rc)
{
    memset(rc, 0, sizeof(*rc));
    rc->count = RC_CHANNEL_COUNT;
    for (uint8_t i = 0; i < RC_CHANNEL_COUNT; i++) {
        rc->channel[i].data = RC_CHANNEL_CENTER_US;
    }
    rc->valid = true;
    rc->lastUpdateMs = fakeClockNowMs();
}

static void configureRange(uint8_t index, uint8_t slot, uint8_t auxChannel,
                           uint8_t startStep, uint8_t endStep,
                           uint8_t function, uint8_t switchChannel)
{
    adjustmentRanges[index].adjustmentConfigIndex = slot;
    adjustmentRanges[index].auxChannelIndex = auxChannel;
    adjustmentRanges[index].range_startStep = startStep;
    adjustmentRanges[index].range_endStep = endStep;
    adjustmentRanges[index].adjustmentFunction = function;
    adjustmentRanges[index].auxSwitchChannelIndex = switchChannel;
}

/* The factory mixer is empty by design; provision the four stabilized axes on
 * servos 0..3 so the output chain has a table to drive. */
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
        }
        TEST_ASSERT_TRUE(servoMixerSet(i, &entry));
    }
    loadCustomServoMixer();
}

void setUp(void)
{
    /* Algorithm fixture: pin the slot table to all-servo. */
    for (uint8_t i = 0; i < outputSlotCount(); i++) {
        outputSlotTestSetDomain(i, OUTPUT_DOMAIN_SERVO);
    }

    fakeStorageReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    installFixtureMixer();
    /*
     * These cases are about adjustments, not the ARM throttle gate
     * (iNav fc_core.c:225-240); auto-arm bypasses the low-throttle check.
     */
    {
        int32_t applied;

        TEST_ASSERT_TRUE(paramSet("fixed_wing_auto_arm", 1, &applied));
    }
    /*
     * The gain-step case reads the pulse after one control tick; the servo
     * LPF would smooth that step.  Its own tests cover the filter, and the
     * firmware default stays at iNav's 20 Hz.
     */
    {
        int32_t applied;

        TEST_ASSERT_TRUE(paramSet("servo_lpf_hz", 0, &applied));
    }
    /*
     * This fixture drives the adjustment into the live rate cache through a
     * one-gain-unit step.  AUTO selects PIFF on the AIRPLANE mixer profile and
     * the step saturates its output clamp at this fixture's rate error, so pin
     * the legacy PID path; test_pid covers the PIFF law itself.
     */
    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfiles[i].pidControllerType = PID_TYPE_PID;
    }

    for (uint8_t i = 0; i < MAX_PID_PROFILE_COUNT; i++) {
        pidProfiles[i].bank_mc.pid[PID_ROLL] = (pidTerms_t){
            CONTROL_DEFAULT_ROLL_P_Q16, CONTROL_DEFAULT_ROLL_I_Q16,
            CONTROL_DEFAULT_ROLL_D_Q16, CONTROL_DEFAULT_ROLL_FF_Q16};
        pidProfiles[i].bank_mc.pid[PID_PITCH] = (pidTerms_t){
            CONTROL_DEFAULT_PITCH_P_Q16, CONTROL_DEFAULT_PITCH_I_Q16,
            CONTROL_DEFAULT_PITCH_D_Q16, CONTROL_DEFAULT_PITCH_FF_Q16};
        pidProfiles[i].bank_mc.pid[PID_YAW] = (pidTerms_t){
            CONTROL_DEFAULT_YAW_P_Q16, CONTROL_DEFAULT_YAW_I_Q16,
            CONTROL_DEFAULT_YAW_D_Q16, CONTROL_DEFAULT_YAW_FF_Q16};
    }
    fakeClockReset(1000U);
    resetAdjustmentStates();

    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_imuSample.timestampMs = fakeClockNowMs();
    s_imuSampleValid = true;

    halPwmDeinit();
    mockPwmReset();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_TRUE(rcOutputInit());
    TEST_ASSERT_TRUE(controlInit());
    controlSetMode(OUTPUT_MODE_MANUAL);
    failsafeInit();
    failsafeReset();
    failsafeStartMonitoring();
    failsafeOnRxResume();
}

void tearDown(void)
{
}

/* 1299 us steps down, the middle re-arms and changes nothing, 1701 steps up. */
static void test_step_switch_thresholds(void)
{
    rcChannels_t rc;
    uint32_t now = fakeClockNowUs();

    makeChannels(&rc);
    configureRange(0, 0, 1, 0, 48, ADJUSTMENT_RC_EXPO, 2);
    controlRateProfiles[0].stabilized.rcExpo8 = 50;
    setControlRateProfile(0);

    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1299;
    processRcAdjustments(&rc, now);
    TEST_ASSERT_EQUAL_UINT8(49, controlRateProfileActive()->stabilized.rcExpo8);

    rc.channel[AUX2_CHANNEL].data = 1500;
    processRcAdjustments(&rc, now + 10U);
    TEST_ASSERT_EQUAL_UINT8(49, controlRateProfileActive()->stabilized.rcExpo8);

    rc.channel[AUX2_CHANNEL].data = 1701;
    processRcAdjustments(&rc, now + 20U);
    TEST_ASSERT_EQUAL_UINT8(50, controlRateProfileActive()->stabilized.rcExpo8);
}

/* A switch held up steps once per 500 ms slot, not once per 100 Hz tick. */
static void test_step_repeat_gate_uses_now_us(void)
{
    rcChannels_t rc;
    uint32_t now = fakeClockNowUs();

    makeChannels(&rc);
    configureRange(0, 0, 1, 0, 48, ADJUSTMENT_RC_EXPO, 2);
    controlRateProfiles[0].stabilized.rcExpo8 = 50;
    setControlRateProfile(0);

    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1701;

    processRcAdjustments(&rc, now);
    TEST_ASSERT_EQUAL_UINT8(51, controlRateProfileActive()->stabilized.rcExpo8);

    processRcAdjustments(&rc, now + 100000U);
    TEST_ASSERT_EQUAL_UINT8(51, controlRateProfileActive()->stabilized.rcExpo8);

    processRcAdjustments(&rc, now + 500000U);
    TEST_ASSERT_EQUAL_UINT8(52, controlRateProfileActive()->stabilized.rcExpo8);
}

/* Both targets stop at their own limits: expo 0..100, PID gain 0..term limit. */
static void test_step_clamps_at_target_limits(void)
{
    rcChannels_t rc;
    uint32_t now = fakeClockNowUs();

    makeChannels(&rc);
    configureRange(0, 0, 1, 0, 48, ADJUSTMENT_RC_EXPO, 2);
    configureRange(1, 1, 1, 0, 48, ADJUSTMENT_YAW_P, 2);

    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1701;

    controlRateProfiles[0].stabilized.rcExpo8 = 100;
    setControlRateProfile(0);
    pidProfiles[0].bank_mc.pid[PID_YAW].P = PID_MIXER_FULL_AUTHORITY_Q16;
    controlLoadPidProfile();

    processRcAdjustments(&rc, now);
    TEST_ASSERT_EQUAL_UINT8(100, controlRateProfileActive()->stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_INT32(PID_MIXER_FULL_AUTHORITY_Q16,
                            pidProfiles[0].bank_mc.pid[PID_YAW].P);

    rc.channel[AUX2_CHANNEL].data = 1299;
    controlRateProfiles[0].stabilized.rcExpo8 = 0;
    setControlRateProfile(0);
    pidProfiles[0].bank_mc.pid[PID_YAW].P = 0;
    controlLoadPidProfile();

    processRcAdjustments(&rc, now + 10U);
    TEST_ASSERT_EQUAL_UINT8(0, controlRateProfileActive()->stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_INT32(0, pidProfiles[0].bank_mc.pid[PID_YAW].P);
}

/*
 * Four slots step independently in one call; a range parked on slot 4 is
 * ignored, and an unusable window, an out-of-scope function and an invalid
 * frame change nothing.
 */
static void test_four_slots_and_limits_of_the_scan(void)
{
    rcChannels_t rc;
    uint32_t now = fakeClockNowUs();
    int32_t yawIBefore = pidProfiles[0].bank_mc.pid[PID_YAW].I;
    int32_t rollIBefore = pidProfiles[0].bank_mc.pid[PID_ROLL].I;

    makeChannels(&rc);
    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1701;

    controlRateProfiles[0].stabilized.rcExpo8 = 40;
    setControlRateProfile(0);

    configureRange(0, 0, 1, 0, 48, ADJUSTMENT_RC_EXPO, 2);
    configureRange(1, 1, 1, 0, 48, ADJUSTMENT_YAW_P, 2);
    configureRange(2, 2, 1, 0, 48, ADJUSTMENT_YAW_I, 2);
    configureRange(3, 3, 1, 0, 48, ADJUSTMENT_PITCH_ROLL_P, 2);
    /* Slot 4 does not exist, so the fifth range must be dropped. */
    configureRange(4, 4, 1, 0, 48, ADJUSTMENT_PITCH_ROLL_I, 2);
    /* Unimplemented function id, unusable window, aux channel outside frame. */
    configureRange(5, 0, 1, 0, 48, 1, 2);
    configureRange(6, 0, 1, 20, 20, ADJUSTMENT_RC_EXPO, 2);
    configureRange(7, 0, 40, 0, 48, ADJUSTMENT_RC_EXPO, 2);

    processRcAdjustments(&rc, now);

    TEST_ASSERT_EQUAL_UINT8(41, controlRateProfileActive()->stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_YAW_P_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_YAW].P);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_YAW_I_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_YAW].I);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_ROLL_P_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_PITCH_P_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_PITCH].P);
    TEST_ASSERT_EQUAL_INT32(yawIBefore + 66,
                            pidProfiles[0].bank_mc.pid[PID_YAW].I);
    TEST_ASSERT_EQUAL_INT32(rollIBefore,
                            pidProfiles[0].bank_mc.pid[PID_ROLL].I);

    rc.valid = false;
    processRcAdjustments(&rc, now + 10000000U);
    TEST_ASSERT_EQUAL_UINT8(41, controlRateProfileActive()->stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_YAW_P_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_YAW].P);

    processRcAdjustments(NULL, now + 10000000U);
    TEST_ASSERT_EQUAL_UINT8(41, controlRateProfileActive()->stabilized.rcExpo8);
}

/* A range whose aux channel is outside the configured window never steps. */
static void test_inactive_window_does_not_step(void)
{
    rcChannels_t rc;
    uint32_t now = fakeClockNowUs();

    makeChannels(&rc);
    /* Window steps 10..20 => 1150..1400 us; the channel sits at 1500. */
    configureRange(0, 0, 1, 10, 20, ADJUSTMENT_RC_EXPO, 2);
    controlRateProfiles[0].stabilized.rcExpo8 = 60;
    setControlRateProfile(0);

    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1701;
    processRcAdjustments(&rc, now);

    TEST_ASSERT_EQUAL_UINT8(60, controlRateProfileActive()->stabilized.rcExpo8);
}

/*
 * End to end: the adjustment must reach the live PID cache the control law
 * runs on.  The yaw axis is isolated to its P term (I/D/FF zeroed) so the only
 * possible difference between the two control steps is the adjusted gain; the
 * assertion reads the yaw pulse that reaches the PWM mock.
 */
static void test_yaw_p_adjustment_changes_control_output(void)
{
    rcChannels_t rc;
    attitudeSnapshot_t attitude;
    uint32_t now;
    uint32_t beforeDuty;
    uint32_t afterDuty;

    pidProfiles[0].bank_mc.pid[PID_YAW].I = 0;
    pidProfiles[0].bank_mc.pid[PID_YAW].D = 0;
    pidProfiles[0].bank_mc.pid[PID_YAW].FF = 0;
    pidProfiles[0].bank_mc.pid[PID_YAW].P = CONTROL_DEFAULT_YAW_P_Q16;
    /*
     * 50 deg/s yaw authority: the O1 term clamp is 100 deg/s, so a 20 * 10
     * authority would saturate the P term and hide the gain step.  With 50 the
     * step of one iNav gain unit still moves the mapped input by ~2 units.
     */
    controlRateProfiles[0].stabilized.rates[2] = 5;
    setConfigProfile(0);

    makeChannels(&rc);
    memset(&attitude, 0, sizeof(attitude));
    attitude.timestampMs = fakeClockNowMs();
    attitude.valid = true;

    /* Arm through the mode table, then hold a rate error well inside the
     * yaw authority so the P term is not clamped. */
    controlSetMode(OUTPUT_MODE_MANUAL);
    rc.channel[ARM_CHANNEL].data = 1000;
    controlProcess(&rc, NULL, CONTROL_DT_US);
    rc.channel[ARM_CHANNEL].data = 2000;
    controlProcess(&rc, NULL, CONTROL_DT_US);
    TEST_ASSERT_TRUE(rcOutputIsArmed());

    rc.channel[3].data = YAW_STICK_US;
    setGyroRaw(0, 0, -20000);
    controlSetMode(OUTPUT_MODE_STAB);
    controlProcess(&rc, &attitude, CONTROL_DT_US);
    beforeDuty = mockPwmLedcDuty(YAW_PWM_INDEX);
    TEST_ASSERT_TRUE(beforeDuty > 0U);

    /* The aux window and switch live above the ARM channel. */
    now = fakeClockNowUs();
    configureRange(0, 0, 1, 0, 48, ADJUSTMENT_YAW_P, 2);
    rc.channel[AUX1_CHANNEL].data = 1500;
    rc.channel[AUX2_CHANNEL].data = 1701;
    processRcAdjustments(&rc, now);
    TEST_ASSERT_EQUAL_INT32(CONTROL_DEFAULT_YAW_P_Q16 + 66,
                            pidProfiles[0].bank_mc.pid[PID_YAW].P);

    controlProcess(&rc, &attitude, CONTROL_DT_US);
    afterDuty = mockPwmLedcDuty(YAW_PWM_INDEX);

    /* iNav flight/pid.c:1189-1192 feeds gyro.gyroADCf straight into the rate
     * PID.  With centred yaw stick gz = -20000 is a large negative measured
     * yaw rate, the error is positive and the yaw output drives above neutral;
     * a larger P gain must raise it by enough to move the 14-bit PWM duty
     * (about 1.2 us per step). */
    TEST_ASSERT_TRUE(afterDuty > beforeDuty);
    TEST_ASSERT_TRUE(pulseUs(YAW_PWM_INDEX) > 1500);
}

/* ---- v16 -> v17 migration and MSP projection ---------------------------- */

#define BLOB_HEADER_SIZE 12u

static uint16_t readU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void writeU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint32_t readU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void writeU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

/*
 * Re-label a freshly saved v19 blob as v16.  The legacy segment already holds
 * the current parameter count, so only the version word and the CRC change;
 * this exercises the v19 discard path in storage.c.
 */
static void storeAsV16(uint8_t *blob, size_t len)
{
    size_t legacyStart = BLOB_HEADER_SIZE + 2u;
    uint16_t legacyLen = readU16(blob + BLOB_HEADER_SIZE);

    TEST_ASSERT_TRUE(legacyStart + legacyLen <= len);
    /* v16 has no length prefix in front of the legacy segment, so shift the
     * segment down over the v17 length word. */
    memmove(blob + BLOB_HEADER_SIZE, blob + legacyStart, legacyLen);
    writeU16(blob + 4, STORAGE_VERSION_V16);
    writeU16(blob + 6, legacyLen);
    writeU32(blob + 8, crc32(blob + BLOB_HEADER_SIZE, legacyLen));
    TEST_ASSERT_TRUE(halStorageWrite(blob, BLOB_HEADER_SIZE + legacyLen));
}

static void test_v16_blob_is_discarded(void)
{
    /* storage.c caps one blob at 8192 bytes; this fixture needs far less. */
    static uint8_t blob[8192];
    size_t len = 0;

    for (uint8_t i = 0; i < MSP_LEGACY_ADJUSTMENT_RANGE_COUNT; i++) {
        mspLegacyConfig()->adjustments[i].auxChannelIndex = (uint8_t)(i % 12u);
        mspLegacyConfig()->adjustments[i].startStep = i;
        mspLegacyConfig()->adjustments[i].endStep = (uint8_t)(i + 1u);
        mspLegacyConfig()->adjustments[i].adjustmentFunction =
            (uint8_t)ADJUSTMENT_YAW_P;
    }

    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_TRUE(halStorageRead(blob, sizeof(blob), &len));
    TEST_ASSERT_TRUE(len > BLOB_HEADER_SIZE);
    storeAsV16(blob, len);

    mspLegacyConfigInit();
    pgResetAll();
    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[i].auxChannelIndex);
    }

    TEST_ASSERT_FALSE(storageLoad());
    TEST_ASSERT_EQUAL_UINT32(1, storageErrorCount());
    TEST_ASSERT_EQUAL_UINT16(1, storageBlockResetCount());

    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[i].auxChannelIndex);
        TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[i].range_startStep);
        TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[i].range_endStep);
        TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[i].adjustmentFunction);
    }
}


/* MSP 52/53 project adjustmentRanges[]; the frozen legacy block is untouched. */
static void test_msp_adjustment_range_round_trip(void)
{
    mspPacket_t request;
    uint8_t reply[160];
    int replyLen = 0;
    mspLegacyAdjustmentRange_t legacyBefore;

    legacyBefore = mspLegacyConfigConst()->adjustments[2];
    configureRange(2, 3, 1, 4, 9, (uint8_t)ADJUSTMENT_YAW_P, 2);

    memset(&request, 0, sizeof(request));
    request.cmd = CMD_SET_ADJUSTMENT_RANGE;
    request.dataSize = 7;
    request.payload[0] = 2;
    request.payload[1] = 3;
    request.payload[2] = 1;
    request.payload[3] = 4;
    request.payload[4] = 9;
    request.payload[5] = (uint8_t)ADJUSTMENT_PITCH_ROLL_D;
    request.payload[6] = 2;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));

    TEST_ASSERT_EQUAL_UINT8(3, adjustmentRanges[2].adjustmentConfigIndex);
    TEST_ASSERT_EQUAL_UINT8(1, adjustmentRanges[2].auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(4, adjustmentRanges[2].range_startStep);
    TEST_ASSERT_EQUAL_UINT8(9, adjustmentRanges[2].range_endStep);
    TEST_ASSERT_EQUAL_UINT8(ADJUSTMENT_PITCH_ROLL_D,
                            adjustmentRanges[2].adjustmentFunction);
    TEST_ASSERT_EQUAL_UINT8(2, adjustmentRanges[2].auxSwitchChannelIndex);

    TEST_ASSERT_EQUAL_MEMORY(&legacyBefore,
                             &mspLegacyConfigConst()->adjustments[2],
                             sizeof(legacyBefore));

    memset(&request, 0, sizeof(request));
    request.cmd = CMD_ADJUSTMENT_RANGES;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(MAX_ADJUSTMENT_RANGE_COUNT * 6, replyLen);
    TEST_ASSERT_EQUAL_UINT8(3, reply[2 * 6 + 0]);
    TEST_ASSERT_EQUAL_UINT8(1, reply[2 * 6 + 1]);
    TEST_ASSERT_EQUAL_UINT8(4, reply[2 * 6 + 2]);
    TEST_ASSERT_EQUAL_UINT8(9, reply[2 * 6 + 3]);
    TEST_ASSERT_EQUAL_UINT8(ADJUSTMENT_PITCH_ROLL_D, reply[2 * 6 + 4]);
    TEST_ASSERT_EQUAL_UINT8(2, reply[2 * 6 + 5]);

    /* An out-of-range slot index is rejected, not clamped. */
    request.cmd = CMD_SET_ADJUSTMENT_RANGE;
    request.dataSize = 7;
    request.payload[0] = MAX_ADJUSTMENT_RANGE_COUNT;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_step_switch_thresholds);
    RUN_TEST(test_step_repeat_gate_uses_now_us);
    RUN_TEST(test_step_clamps_at_target_limits);
    RUN_TEST(test_four_slots_and_limits_of_the_scan);
    RUN_TEST(test_inactive_window_does_not_step);
    RUN_TEST(test_yaw_p_adjustment_changes_control_output);
    RUN_TEST(test_v16_blob_is_discarded);
    RUN_TEST(test_msp_adjustment_range_round_trip);
    return UNITY_END();
}
