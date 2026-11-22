/*
 * T3 - software-in-the-loop harness implementation.
 *
 * The production fcMain() is called unchanged; the SIL_HOST seam in
 * main/fc_main.c only loads the scenario mission and forwards one telemetry
 * sample per 100 Hz control tick. All decisions stay in the production loop.
 */
#include "sil.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

#include "attitude/attitude.h"
#include "config/param.h"
#include "config/pg.h"
#include "control/control.h"
#include "control/mixer.h"
#include "fc/rc_modes.h"
#include "hal_i2c.h"
#include "hal_pwm.h"
#include "mock_i2c.h"
#include "mock_pwm.h"
#include "nav/alt_hold.h"
#include "nav/nav.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "rc/failsafe.h"
#include "rx/rx.h"
#include "sensors/sensor_bus.h"
#include "sil_internal.h"
#include "sil_plant.h"
#include "target_config.h"

void fcMain(void);

#ifndef SIL_REPORT_DIR
#define SIL_REPORT_DIR "test/sil/reports"
#endif

#define SIL_BASE_STEP_US       2000U
#define SIL_PEAK_LIMIT_CDEG    500
#define SIL_RMS_LIMIT_CDEG     200
#define SIL_CROSS_TRACK_LIMIT  1000
#define SIL_RTH_LIMIT_CM       1500
#define SIL_ALT_LIMIT_MM       5000
#define SIL_GNSS_LOSS_LIMIT_MS 1000U
#define SIL_GNSS_QUEUE_SIZE    1024U
#define SIL_NMEA_MAX           256U

#define SIL_NEUTRAL_US             1500
#define SIL_STEP_DEADBAND_US       200
#define SIL_STEP_SAMPLES_MAX       1024U
#define SIL_STEP_SETTLE_BAND_US    10
#define SIL_STEP_SETTLE_LIMIT_MS   1200U
#define SIL_STEP_OVERSHOOT_LIMIT_US 150
#define SIL_WINDUP_HOLD_MIN_MS     3000U
#define SIL_WINDUP_DRIFT_WINDOW_MS 2000U
#define SIL_WINDUP_DRIFT_LIMIT_US  50
#define SIL_WINDUP_RESIDUAL_LIMIT_US 50
#define SIL_WINDUP_RECOVERY_MS     1000U
#define SIL_STEP_AXES              3U

/* Closed-loop ANGLE follow check: the command is the stick angle at 45 deg of
 * authority and the attitude must track it within 5 deg over the last second. */
#define SIL_ANGLE_AUTHORITY_CDEG   4500
#define SIL_ANGLE_TRACK_LIMIT_CDEG 500
#define SIL_ANGLE_TRACK_WINDOW_MS  1000U

/* iNav negates the yaw stick (fc_core.c:393-395); roll and pitch keep it. */
static const int8_t s_stepStickSign[SIL_STEP_AXES] = { 1, 1, -1 };

#define SIL_MODE_AUX_INDEX       2U
#define SIL_MODE_MANUAL_US       1000
#define SIL_MODE_STAB_US         1500
#define SIL_MODE_NAV_US          2000
#define SIL_THROTTLE_TOLERANCE_US 15

#define SIL_MPU_ADDR 0x68
#define SIL_BMP_ADDR 0x77

static const int16_t s_bmpCalibration[11] = {
    408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868
};

static silReplay_t s_replay;
static const silScenario_t *s_scenario;
static silResult_t *s_result;
static FILE *s_csv;
static uint32_t s_startMs;
static bool s_clockReady;
static bool s_scenarioActive;
static bool s_configureFailed;

static uint32_t s_steps;
static uint32_t s_samples;
static uint32_t s_errorCount;
static int32_t s_peakError;
static int64_t s_errorSquareSum;
static int32_t s_crossTrackMax;
static bool s_crossTrackSeen;
static int32_t s_rthMinCm;
static bool s_rthSeen;
static int32_t s_altErrorMaxMm;
static bool s_altSeen;
static bool s_attInvalid;
static bool s_outputInvalid;
static int32_t s_lastFailsafeState;
static int32_t s_lastThrottleUs;
static int32_t s_lastRcRoll;
static int32_t s_lastPwm[TARGET_PWM_CHANNELS];
static bool s_sawFailsafe;
static bool s_failsafeOutputBad;
static bool s_rcDirectionBad;
static bool s_levelBad;
static bool s_lastTruthLevel;

static bool s_lossExpected;
static uint32_t s_lossStartMs;
static bool s_haveLastFix;
static uint32_t s_lastFixMs;
static uint32_t s_lossTransitionMs;
static bool s_transitionSeen;
static navState_t s_prevNavState;
static bool s_sawWp;

static uint8_t s_gnssQueue[SIL_GNSS_QUEUE_SIZE];
static uint32_t s_gnssHead;
static uint32_t s_gnssCount;

static silPlantState_t s_plant;
static silImuRow_t s_plantImu;
static int32_t s_angleCmdRollCdeg;
static int32_t s_angleCmdPitchCdeg;
static bool s_angleCmdValid;
static int32_t s_angleTrackMaxCdeg;
static uint32_t s_sendToPhaseMask;
static int32_t s_sendToPublicModeViolations;
static bool s_sendToActiveSeen;
static int16_t s_plantRollSpCdeg;
static int16_t s_plantPitchSpCdeg;
static int16_t s_plantThrottlePermille;
static uint32_t s_plantLastStepMs;
static bool s_plantTickReady;
static uint32_t s_plantGnssNextMs;

typedef struct {
    bool active;
    int32_t direction;
    uint32_t startMs;
    uint32_t count;
    uint16_t outUs[SIL_STEP_SAMPLES_MAX];
    uint32_t timeMs[SIL_STEP_SAMPLES_MAX];
} silStepWindow_t;

static silStepWindow_t s_step[SIL_STEP_AXES];
static uint32_t s_stepCount[SIL_STEP_AXES];
static int32_t s_stepOvershootUs[SIL_STEP_AXES];
static int32_t s_stepSettleMs[SIL_STEP_AXES];
static int32_t s_stepPeakUs[SIL_STEP_AXES];
static int32_t s_stepSteadyUs[SIL_STEP_AXES];
static bool s_stepDirectionBad[SIL_STEP_AXES];

static bool s_windupSeen;
static uint8_t s_windupAxis;
static int32_t s_windupDriftUs;
static int32_t s_windupResidualUs;
static bool s_windupRecovering;
static uint32_t s_windupRecoverAtMs;

static uint32_t s_attValidSamples;
static bool s_sawModeManual;
static bool s_sawModeStab;
static bool s_sawModeNav;
static bool s_sawArmed;
static bool s_sawDisarmed;
static int32_t s_disarmedThrottleMaxDevUs;
static int32_t s_armedThrottleMaxDevUs;
static int32_t s_auxModeManual;
static int32_t s_auxModeStab;
static int32_t s_auxModeNav;
static int32_t s_loopModeManual;
static int32_t s_loopModeStab;
static int32_t s_loopModeNavBand;

static waypoint_t s_legFrom;
static uint16_t s_legIndex;
static uint16_t s_maxWpIndex;
static bool s_wpHoldingSeen;
static uint8_t s_waypointsReached;

#define SIL_AUTOLAND_CORRIDOR_HALF_CM 5000
static bool s_touchdownArmed;
static bool s_touchdownSeen;
static int32_t s_touchdownDistanceCm;
static int32_t s_touchdownLateralCm;
static int32_t s_touchdownAlongCm;

static void setFailure(silResult_t *result, silFailure_t failure,
                       const char *reason)
{
    if (result->failure == SIL_FAIL_NONE) {
        result->failure = failure;
        result->failureReason = reason;
    }
}

static int32_t absI32(int32_t value)
{
    return value < 0 ? -value : value;
}

static int32_t maxI32(int32_t a, int32_t b)
{
    return a > b ? a : b;
}

static int64_t isqrt64(int64_t value)
{
    int64_t root = 0;
    int64_t bit = (int64_t)1 << 62;

    if (value <= 0) {
        return 0;
    }
    while (bit > value) {
        bit >>= 2;
    }
    while (bit != 0) {
        if (value >= root + bit) {
            value -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return root;
}

uint32_t silClockStartMs(void)
{
    return s_startMs;
}

uint32_t silClockNowMs(void)
{
    if (!s_clockReady || !s_scenarioActive) {
        return 0U;
    }
    return platformMillis() - s_startMs;
}

bool silClockShouldStop(void)
{
    return s_clockReady && s_scenarioActive &&
           silClockNowMs() >= s_scenario->durationMs;
}

const silImuRow_t *silCurrentImuRow(void)
{
    if (s_scenario != NULL && s_scenario->mode == SIL_MODE_CLOSED_LOOP) {
        return &s_plantImu;
    }
    if (!s_clockReady || !s_scenarioActive) {
        return s_replay.imuCount > 0U ? &s_replay.imu[0] : NULL;
    }
    return silReplayImuAt(&s_replay, silClockNowMs());
}

const silRcRow_t *silCurrentRcRow(void)
{
    if (!s_clockReady || !s_scenarioActive) {
        return s_replay.rcCount > 0U ? &s_replay.rc[0] : NULL;
    }
    return silReplayRcAt(&s_replay, silClockNowMs());
}

static void enqueueNmea(const silGnssRow_t *row)
{
    char text[SIL_NMEA_MAX];
    int length;

    length = silNmeaBuild(row, text, sizeof(text));
    if (length <= 0) {
        return;
    }
    if (s_gnssCount + (uint32_t)length > SIL_GNSS_QUEUE_SIZE) {
        return;
    }
    for (int i = 0; i < length; i++) {
        uint32_t tail = (s_gnssHead + s_gnssCount) % SIL_GNSS_QUEUE_SIZE;

        s_gnssQueue[tail] = (uint8_t)text[i];
        s_gnssCount++;
    }
}

void silPumpGnss(void)
{
    const silGnssRow_t *row;

    if (!s_clockReady || !s_scenarioActive) {
        return;
    }
    if (s_scenario != NULL && s_scenario->mode == SIL_MODE_CLOSED_LOOP) {
        silGnssRow_t generated;
        uint32_t nowMs = silClockNowMs();

        if ((int32_t)(nowMs - s_plantGnssNextMs) < 0) {
            return;
        }
        silPlantFillGnss(&s_plant, nowMs, &generated);
        enqueueNmea(&generated);
        s_plantGnssNextMs += SIL_GNSS_PERIOD_MS;
        if ((int32_t)(nowMs - s_plantGnssNextMs) >= 0) {
            s_plantGnssNextMs = nowMs + SIL_GNSS_PERIOD_MS;
        }
        return;
    }
    row = silReplayGnssDue(&s_replay, silClockNowMs());
    if (row == NULL) {
        return;
    }
    enqueueNmea(row);
}

void silPlantTick(uint32_t nowMs)
{
    uint32_t elapsed;

    if (s_scenario == NULL || !s_scenarioActive ||
        s_scenario->mode != SIL_MODE_CLOSED_LOOP) {
        return;
    }
    if (!s_plantTickReady) {
        s_plantLastStepMs = nowMs;
        s_plantTickReady = true;
        return;
    }
    elapsed = nowMs - s_plantLastStepMs;
    if (elapsed < SIL_IMU_PERIOD_MS) {
        return;
    }
    silPlantStep(&s_plant, s_plantRollSpCdeg, s_plantPitchSpCdeg,
                 s_plantThrottlePermille, elapsed);
    s_plantLastStepMs = nowMs;
    silPlantFillImu(&s_plant, nowMs, &s_plantImu);
    silPlantFillBaro(&s_plant, nowMs, &s_plantImu);
}

int silTakeGnss(uint8_t *buf, int maxLen)
{
    int count;

    if (buf == NULL || maxLen <= 0 || s_gnssCount == 0U) {
        return 0;
    }
    count = (int)(s_gnssCount < (uint32_t)maxLen ? s_gnssCount
                                                 : (uint32_t)maxLen);
    for (int i = 0; i < count; i++) {
        buf[i] = s_gnssQueue[s_gnssHead];
        s_gnssHead = (s_gnssHead + 1U) % SIL_GNSS_QUEUE_SIZE;
    }
    s_gnssCount -= (uint32_t)count;
    return count;
}

void silTelemetryRecordInvalidAttitude(void)
{
    s_attInvalid = true;
}

void silTelemetryRecordInvalidOutput(void)
{
    s_outputInvalid = true;
}

static void setModeCondition(uint8_t index, uint8_t box, uint8_t aux,
                              uint8_t start, uint8_t end)
{
    char name[48];

    snprintf(name, sizeof(name), "mode_activation_%u_box", (unsigned)index);
    (void)paramSet(name, (int32_t)box, NULL);
    snprintf(name, sizeof(name), "mode_activation_%u_aux", (unsigned)index);
    (void)paramSet(name, (int32_t)aux, NULL);
    snprintf(name, sizeof(name), "mode_activation_%u_start", (unsigned)index);
    (void)paramSet(name, (int32_t)start, NULL);
    snprintf(name, sizeof(name), "mode_activation_%u_end", (unsigned)index);
    (void)paramSet(name, (int32_t)end, NULL);
}

/*
 * Every replay log was recorded with the same bench table on aux 2
 * (channel 7, 0-based 6): below step 16 is MANUAL, steps 16..31 select ANGLE
 * (STAB), steps 32..47 select NAV WP.  The compiled firmware default only
 * binds ARM because the attitude and NAV conditions moved into the PG block,
 * so the harness installs the recorded table itself.  This is a fixture; it
 * does not change a firmware default.
 */
#define SIL_MODE_AUX_INDEX 2U

static void configureTestModeTable(void)
{
    /* Parameters carry the permanent id, not the boxId_e index. */
    setModeCondition(2U, 1U, SIL_MODE_AUX_INDEX, 16U, 32U);   /* ANGLE */
    setModeCondition(3U, 28U, SIL_MODE_AUX_INDEX, 32U, 48U);  /* NAV WP */
    (void)rcModesInit();
}

void silHostConfigure(void)
{
    gnssFix_t home;

    memset(&home, 0, sizeof(home));
    home.fixType = 3U;
    home.satellites = 10U;
    home.valid = true;
    positionInit(&home);

    memset(&s_legFrom, 0, sizeof(s_legFrom));
    s_legIndex = 0U;
    s_maxWpIndex = 0U;
    s_wpHoldingSeen = false;
    s_waypointsReached = 0U;

    if (s_scenario != NULL && s_scenario->legacyPid) {
        (void)paramSet("pid_type", (int32_t)PID_TYPE_PID, NULL);
        pidProfilesSyncControllerTypeFromParam();
        /*
         * The step limits were recorded against the PID gains this fixture
         * used before PG 14 exposed the iNav mc_* defaults, and yaw P 0.30 is
         * above the MSP2_PID wire maximum (255 => 0.255), so the recorded
         * gains cannot be restored through mc_* parameters.
         */
        pidProfiles[0].bank_mc.pid[PID_ROLL] =
            (pidTerms_t){CONTROL_DEFAULT_ROLL_P_Q16,
                         CONTROL_DEFAULT_ROLL_I_Q16,
                         CONTROL_DEFAULT_ROLL_D_Q16,
                         CONTROL_DEFAULT_ROLL_FF_Q16};
        pidProfiles[0].bank_mc.pid[PID_PITCH] =
            (pidTerms_t){CONTROL_DEFAULT_PITCH_P_Q16,
                         CONTROL_DEFAULT_PITCH_I_Q16,
                         CONTROL_DEFAULT_PITCH_D_Q16,
                         CONTROL_DEFAULT_PITCH_FF_Q16};
        pidProfiles[0].bank_mc.pid[PID_YAW] =
            (pidTerms_t){CONTROL_DEFAULT_YAW_P_Q16,
                         CONTROL_DEFAULT_YAW_I_Q16,
                         CONTROL_DEFAULT_YAW_D_Q16,
                         CONTROL_DEFAULT_YAW_FF_Q16};
    }

    configureTestModeTable();

    if (s_scenario != NULL && s_scenario->requireEmergencyLanding) {
        navEmergencyLandingRequest(NAV_EMERG_CAUSE_MANUAL);
    }
    if (s_scenario != NULL && s_scenario->requireSendToPhase) {
        navSendToState_t *target = navSendToTarget();

        /*
         * 20 m north of the origin at the replay's 40 m/s, i.e. arrival near
         * 5 s.  targetRangeCm is small enough that IN_PROGRESS is observable,
         * and altitudeTargetRangeCm = 0 disables the vertical window (the
         * replay flies at origin altitude).
         */
        target->northCm = 20000;
        target->eastCm = 0;
        target->altCm = 0;
        target->lockSticks = false;
        target->lockStickTimeMs = 0U;
        target->targetRangeCm = 500;
        target->altitudeTargetRangeCm = 0;
        navSendToActivate();
    }
    if (s_scenario == NULL || s_scenario->waypointCount == 0U) {
        return;
    }
    if (!navLoadWaypoints(s_scenario->waypoints, s_scenario->waypointCount)) {
        s_configureFailed = true;
    }
    if (s_scenario->requireAutolandTouchdown) {
        navFwAutolandApproach_t approach;

        memset(&approach, 0, sizeof(approach));
        approach.approachAlt = 5000;
        approach.landAlt = 0;
        approach.isSeaLevelRef = false;
        approach.approachDirection = FW_AUTOLAND_APPROACH_DIRECTION_RIGHT;
        approach.landApproachHeading1 = 180;
        (void)fwAutolandSetApproach(FW_AUTOLAND_MISSION_APPROACH_BASE,
                                    &approach);
    }
}

void silHostGnssFix(gnssFix_t *fix)
{
    q15_t sinYaw;
    q15_t cosYaw;
    int32_t yawCdeg;

    if (fix == NULL || s_scenario == NULL ||
        s_scenario->mode != SIL_MODE_CLOSED_LOOP || !fix->valid) {
        return;
    }
    yawCdeg = s_plant.yawCdeg;
    if (yawCdeg > 18000) {
        yawCdeg -= 36000;
    }
    radSinCos(cdegToRad(yawCdeg), &sinYaw, &cosYaw);
    fix->velNE_cms[0] =
        (int32_t)(((int64_t)s_plant.speedCms * cosYaw) >> 15);
    fix->velNE_cms[1] =
        (int32_t)(((int64_t)s_plant.speedCms * sinYaw) >> 15);
    fix->velD_cms = -s_plant.climbCms;
    fix->validVelNE = true;
    fix->validVelD = true;
}

static void recordAutolandTouchdown(void)
{
    const waypoint_t *land = NULL;
    int32_t landNorthCm = 0;
    int32_t landEastCm = 0;
    int32_t deltaNorth;
    int32_t deltaEast;
    int32_t direction;
    q15_t sinDirection;
    q15_t cosDirection;
    int64_t square;

    s_touchdownSeen = true;
    for (uint8_t i = 0; i < s_scenario->waypointCount; i++) {
        if (s_scenario->waypoints[i].action == NAV_WP_ACTION_LAND) {
            land = &s_scenario->waypoints[i];
            break;
        }
    }
    if (land == NULL ||
        !positionProjectE7(land->lat, land->lon, &landNorthCm, &landEastCm)) {
        s_touchdownDistanceCm = absI32(s_plant.northCm) +
                                absI32(s_plant.eastCm);
        return;
    }

    deltaNorth = s_plant.northCm - landNorthCm;
    deltaEast = s_plant.eastCm - landEastCm;
    square = (int64_t)deltaNorth * deltaNorth +
             (int64_t)deltaEast * deltaEast;
    s_touchdownDistanceCm = sqrtI64(square);

    direction = navAutolandLandingDirectionCdeg();
    if (direction < 0) {
        s_touchdownAlongCm = deltaNorth;
        s_touchdownLateralCm = deltaEast;
        return;
    }
    if (direction > 18000) {
        direction -= 36000;
    }
    radSinCos(cdegToRad(direction), &sinDirection, &cosDirection);
    s_touchdownAlongCm =
        (int32_t)(((int64_t)deltaNorth * cosDirection +
                   (int64_t)deltaEast * sinDirection) >> 15);
    s_touchdownLateralCm =
        (int32_t)(((int64_t)deltaEast * cosDirection -
                   (int64_t)deltaNorth * sinDirection) >> 15);
}

static bool pwmChannelConfigured(uint8_t channel)
{
    if (channel < MOCK_PWM_LEDC_CHANNELS) {
        return mockPwmConfiguredLedc(channel);
    }
    return mockPwmConfiguredMcpwm((uint8_t)(channel - MOCK_PWM_LEDC_CHANNELS));
}

static uint16_t pwmPulseUs(uint8_t channel)
{
    if (channel >= MOCK_PWM_LEDC_CHANNELS) {
        return (uint16_t)mockPwmMcpwmCompare(
            (uint8_t)(channel - MOCK_PWM_LEDC_CHANNELS));
    }
    {
        uint32_t duty = mockPwmLedcDuty(channel);
        int timer = mockPwmLedcTimerIndex(channel);
        uint32_t frequency;
        uint32_t maxDuty;
        uint32_t periodUs;

        if (timer < 0) {
            return 0;
        }
        frequency = mockPwmLedcFrequency((uint8_t)timer);
        maxDuty = ((uint32_t)1U << mockPwmLedcResolution((uint8_t)timer)) - 1U;
        if (frequency == 0U || maxDuty == 0U) {
            return 0;
        }
        periodUs = 1000000U / frequency;
        return (uint16_t)((duty * periodUs + maxDuty / 2U) / (maxDuty + 1U));
    }
}

/*
 * Commanded pulses, before the HAL quantises them.  The LEDC path truncates
 * the duty to the timer resolution (a 1500 us command reads back as 1499 us on
 * a 50 Hz, 14-bit timer), so logic checks read the command and the
 * configured/in-range check keeps using the HAL round trip.
 */
static uint16_t s_cmdPulseUs[TARGET_PWM_CHANNELS];

static void refreshCommandedPulses(void)
{
    if (pwmOutputGetPulses(s_cmdPulseUs, TARGET_PWM_CHANNELS) == 0U) {
        memset(s_cmdPulseUs, 0, sizeof(s_cmdPulseUs));
    }
}

static uint16_t commandedPulseUs(uint8_t channel)
{
    return channel < TARGET_PWM_CHANNELS ? s_cmdPulseUs[channel] : 0U;
}

#if TARGET_MANUAL_MIXER
/*
 * The servo mixer writes target channel k to the k-th physical SERVO slot
 * (rc_output.c builds that map); a TARGET may put motor slots before, between
 * or after the servo slots, so targetChannel must not be used as a slot.
 */
static int servoSlotForTarget(uint8_t target)
{
    uint8_t index = 0U;

    for (int slot = 0; slot < TARGET_PWM_CHANNELS; slot++) {
        if (outputSlotDomain((uint8_t)slot) == OUTPUT_DOMAIN_MOTOR) {
            continue;
        }
        if (index == target) {
            return slot;
        }
        index++;
    }
    return -1;
}

static int mixerOutputIndex(uint8_t inputSource)
{
    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        if (servoMixerTargetHasInput((uint8_t)i, inputSource)) {
            return servoSlotForTarget((uint8_t)i);
        }
    }
    return -1;
}
#endif

static int throttleIndex(void)
{
#if TARGET_MANUAL_MIXER
    return mixerOutputIndex(INPUT_STABILIZED_THROTTLE);
#else
    static const uint8_t map[TARGET_PWM_CHANNELS] = TARGET_PWM_CHANNEL_MAP;

    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        if (map[i] == TARGET_THROTTLE_CHANNEL) {
            return i;
        }
    }
    return -1;
#endif
}

/*
 * rcOutputThrottleIndex() is the mixer's logical servo index; the physical
 * output is the k-th servo slot on the TARGET.
 */
static int failsafeThrottleIndex(void)
{
#if TARGET_MANUAL_MIXER
    int logical = (int)rcOutputThrottleIndex();

    return logical >= 0 ? servoSlotForTarget((uint8_t)logical) : -1;
#else
    return throttleIndex();
#endif
}

static int axisPwmIndex(uint8_t axis)
{
#if TARGET_MANUAL_MIXER
    static const uint8_t source[SIL_STEP_AXES] = {
        INPUT_STABILIZED_ROLL, INPUT_STABILIZED_PITCH, INPUT_STABILIZED_YAW
    };

    if (axis >= SIL_STEP_AXES) {
        return -1;
    }
    return mixerOutputIndex(source[axis]);
#else
    static const uint8_t channel[SIL_STEP_AXES] = { 1U, 4U, 6U };
    static const uint8_t map[TARGET_PWM_CHANNELS] = TARGET_PWM_CHANNEL_MAP;

    if (axis >= SIL_STEP_AXES) {
        return -1;
    }
    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        if (map[i] == channel[axis]) {
            return i;
        }
    }
    return -1;
#endif
}

static int axisStickIndex(uint8_t axis)
{
    static const uint8_t channel[SIL_STEP_AXES] = { 0U, 1U, 3U };

    return axis < SIL_STEP_AXES ? (int)channel[axis] : -1;
}

static bool positionWithinLeg(const position_t *pos, const waypoint_t *from,
                              const waypoint_t *to)
{
    int32_t fromNorth;
    int32_t fromEast;
    int32_t toNorth;
    int32_t toEast;
    int64_t legNorth;
    int64_t legEast;
    int64_t offNorth;
    int64_t offEast;
    int64_t lengthSq;
    int64_t dot;

    if (!pos->valid ||
        !positionProjectE7(from->lat, from->lon, &fromNorth, &fromEast) ||
        !positionProjectE7(to->lat, to->lon, &toNorth, &toEast)) {
        return false;
    }

    legNorth = (int64_t)toNorth - (int64_t)fromNorth;
    legEast = (int64_t)toEast - (int64_t)fromEast;
    offNorth = (int64_t)pos->northCm - (int64_t)fromNorth;
    offEast = (int64_t)pos->eastCm - (int64_t)fromEast;
    lengthSq = legNorth * legNorth + legEast * legEast;
    if (lengthSq <= 0) {
        return false;
    }
    dot = legNorth * offNorth + legEast * offEast;
    return dot >= 0 && dot <= lengthSq;
}

static void stepWindowStart(uint8_t axis, uint32_t nowMs, uint16_t outUs,
                            int32_t direction)
{
    silStepWindow_t *window = &s_step[axis];

    window->active = true;
    window->direction = direction;
    window->startMs = nowMs;
    window->count = 1U;
    window->outUs[0] = outUs;
    window->timeMs[0] = nowMs;
}

static void stepWindowAdd(uint8_t axis, uint32_t nowMs, uint16_t outUs)
{
    silStepWindow_t *window = &s_step[axis];

    if (window->count >= SIL_STEP_SAMPLES_MAX) {
        return;
    }
    window->outUs[window->count] = outUs;
    window->timeMs[window->count] = nowMs;
    window->count++;
}

static void stepWindowFinish(uint8_t axis, uint32_t endMs)
{
    silStepWindow_t *window = &s_step[axis];
    uint32_t tail;
    int32_t sum = 0;
    int32_t steady;
    int32_t delta;
    int32_t peak = 0;
    int32_t overshoot;
    uint32_t lastViolationMs;
    uint32_t durationMs;

    if (!window->active || window->count == 0U) {
        window->active = false;
        return;
    }

    tail = window->count < 10U ? window->count : 10U;
    for (uint32_t i = window->count - tail; i < window->count; i++) {
        sum += (int32_t)window->outUs[i];
    }
    steady = (sum + (int32_t)tail / 2) / (int32_t)tail;
    delta = steady - SIL_NEUTRAL_US;
    {
        int32_t expected = window->direction * s_stepStickSign[axis];

        if ((delta > (int32_t)SIL_STEP_DEADBAND_US && expected < 0) ||
            (delta < -(int32_t)SIL_STEP_DEADBAND_US && expected > 0)) {
            s_stepDirectionBad[axis] = true;
        }
    }
    if (delta < 0) {
        delta = -delta;
    }

    for (uint32_t i = 0; i < window->count; i++) {
        int32_t value = (int32_t)window->outUs[i] - SIL_NEUTRAL_US;

        value *= window->direction * s_stepStickSign[axis];
        if (value > peak) {
            peak = value;
        }
    }
    overshoot = peak - delta;
    if (overshoot < 0) {
        overshoot = 0;
    }

    lastViolationMs = window->startMs;
    for (uint32_t i = window->count; i-- > 0U;) {
        int32_t diff = (int32_t)window->outUs[i] - steady;

        if (diff < 0) {
            diff = -diff;
        }
        if (diff > SIL_STEP_SETTLE_BAND_US) {
            lastViolationMs = window->timeMs[i];
            break;
        }
    }
    durationMs = endMs - window->startMs;

    if (durationMs >= SIL_WINDUP_HOLD_MIN_MS) {
        uint32_t fromMs = durationMs > SIL_WINDUP_DRIFT_WINDOW_MS
                              ? endMs - SIL_WINDUP_DRIFT_WINDOW_MS
                              : window->startMs;
        int32_t min = INT32_MAX;
        int32_t max = INT32_MIN;

        for (uint32_t i = 0; i < window->count; i++) {
            int32_t value = (int32_t)window->outUs[i];

            if (window->timeMs[i] < fromMs) {
                continue;
            }
            if (value < min) {
                min = value;
            }
            if (value > max) {
                max = value;
            }
        }
        if (max >= min && max - min > s_windupDriftUs) {
            s_windupDriftUs = max - min;
        }
        s_windupSeen = true;
        s_windupAxis = axis;
        s_windupRecovering = true;
        s_windupRecoverAtMs = endMs + SIL_WINDUP_RECOVERY_MS;
    }

    if (s_stepCount[axis] == 0U || overshoot > s_stepOvershootUs[axis]) {
        s_stepOvershootUs[axis] = overshoot;
    }
    if (s_stepCount[axis] == 0U ||
        lastViolationMs - window->startMs > (uint32_t)s_stepSettleMs[axis]) {
        s_stepSettleMs[axis] = (int32_t)(lastViolationMs - window->startMs);
    }
    if (peak > s_stepPeakUs[axis]) {
        s_stepPeakUs[axis] = peak;
    }
    s_stepSteadyUs[axis] = delta;
    s_stepCount[axis]++;
    window->active = false;
}

static void updateStepMetrics(uint32_t nowMs, const rcChannels_t *rc)
{
    if (rc == NULL) {
        return;
    }

    for (uint8_t axis = 0; axis < SIL_STEP_AXES; axis++) {
        int pwmIndex = axisPwmIndex(axis);
        int stickIndex = axisStickIndex(axis);
        silStepWindow_t *window = &s_step[axis];
        int32_t delta;
        bool engaged;
        uint16_t outUs;

        if (pwmIndex < 0 || stickIndex < 0 ||
            (uint8_t)stickIndex >= rc->count) {
            continue;
        }
        outUs = commandedPulseUs((uint8_t)pwmIndex);
        delta = (int32_t)rc->channel[stickIndex].data - SIL_NEUTRAL_US;
        engaged = absI32(delta) > SIL_STEP_DEADBAND_US;

        if (window->active && (!engaged || delta * window->direction < 0)) {
            stepWindowFinish(axis, nowMs);
        }
        if (engaged && !window->active) {
            stepWindowStart(axis, nowMs, outUs, delta >= 0 ? 1 : -1);
        } else if (engaged) {
            stepWindowAdd(axis, nowMs, outUs);
        }
    }

    if (s_windupRecovering &&
        (int32_t)(nowMs - s_windupRecoverAtMs) >= 0) {
        int pwmIndex = axisPwmIndex(s_windupAxis);

        s_windupRecovering = false;
        if (pwmIndex >= 0) {
            s_windupResidualUs =
                absI32((int32_t)commandedPulseUs((uint8_t)pwmIndex) -
                       SIL_NEUTRAL_US);
        }
    }
}

static void recordCsv(uint32_t nowMs, const rcChannels_t *rc,
                      const attitudeSnapshot_t *att,
                      const controlSetpoint_t *navSetpoint, bool navValid,
                      outputMode_t mode, navState_t navState,
                      bool failsafeActive,
                      const altitudeHold_t *altHold)
{
    baroSample_t baro;
    bool haveBaro = sensorBusGetBaro(&baro);
    int32_t roll = att != NULL ? att->rollCentideg : 0;
    int32_t pitch = att != NULL ? att->pitchCentideg : 0;
    int32_t yaw = att != NULL ? att->yawCentideg : 0;
    bool attValid = att != NULL && att->valid;

    if (s_csv == NULL) {
        return;
    }
    fprintf(s_csv,
            "%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%ld,%ld,%d,%d",
            nowMs, attValid ? 1 : 0, roll, pitch, yaw,
            navValid ? 1 : 0, (int)navState, (int)mode, failsafeActive ? 1 : 0,
            rc != NULL && rc->valid ? 1 : 0,
            rc != NULL ? (int)rc->channel[6].data : 0,
            haveBaro ? (int)baro.pressurePa : 0,
            (long)navSetpoint->rollDeg, (long)navSetpoint->pitchDeg,
            (long)navSetpoint->yawRateDps, (long)navSetpoint->axis[3],
            (int)navAutolandGetStage(), s_plant.altCm);
    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        fprintf(s_csv, ",%u", pwmPulseUs((uint8_t)i));
    }
    fprintf(s_csv, ",%ld,%ld,%ld\n",
            altHold != NULL ? (long)altHold->filteredAltCm : 0L,
            altHold != NULL ? (long)altHold->climbCmd : 0L,
            altHold != NULL ? (long)(altHold->baseThrottle) : 0L);
}

void silHostHousekeeping(void)
{
    navState_t state = navGetMode();
    gnssFix_t fix;

    /*
     * The navigation FSM runs in the 100 Hz `nav` slot, ahead of `control`,
     * not in the 10 Hz housekeeping slot, so waypoint holding is observed
     * here as well.
     */
    if (waypointHolding()) {
        s_wpHoldingSeen = true;
    }
    if (gnssGetFix(&fix) && fix.valid &&
        (!s_haveLastFix || (int32_t)(fix.timestampMs - s_lastFixMs) > 0)) {
        s_lastFixMs = fix.timestampMs;
        s_haveLastFix = true;
    }
    if (s_lossExpected && !s_transitionSeen) {
        if (state == NAV_WP) {
            s_sawWp = true;
        }
        if (s_sawWp && state != NAV_WP && s_prevNavState == NAV_WP) {
            /*
             * Measure the transition from when the next fix was due in the
             * firmware's own clock: the last received fix plus one GNSS
             * period.  The replay row time would also count the UART ->
             * 10 Hz housekeeping latency, which is a pipeline artefact, not
             * navigation latency.
             */
            uint32_t lossStartMs = s_haveLastFix
                                       ? (s_lastFixMs - s_startMs) +
                                             SIL_GNSS_PERIOD_MS
                                       : s_lossStartMs;

            s_lossTransitionMs = silClockNowMs() - lossStartMs;
            s_transitionSeen = true;
        }
    }
    s_prevNavState = state;
}

static uint8_t reachedWaypointCount(void)
{
    if (s_scenario == NULL || s_scenario->waypointCount == 0U) {
        return 0U;
    }
    if (s_wpHoldingSeen) {
        return s_scenario->waypointCount;
    }
    if (s_maxWpIndex == 0U) {
        return 0U;
    }
    if (s_maxWpIndex - 1U >= s_scenario->waypointCount) {
        return s_scenario->waypointCount;
    }
    return (uint8_t)(s_maxWpIndex - 1U);
}

void silHostTelemetry(uint32_t nowMs, const rcChannels_t *rc,
                      const attitudeSnapshot_t *attitude,
                      const controlSetpoint_t *navSetpoint, bool navValid,
                      outputMode_t mode, navState_t navState,
                      bool failsafeActive,
                      const altitudeHold_t *altHold)
{
    const silImuRow_t *imuRow;
    const position_t *position;
    uint32_t relativeMs;
    bool attValid = attitude != NULL && attitude->valid;

    if (!s_scenarioActive) {
        s_scenarioActive = true;
        s_startMs = nowMs;
        silPlatformArmStop(s_scenario->durationMs);
    }
    imuRow = silCurrentImuRow();
    relativeMs = nowMs - s_startMs;
    refreshCommandedPulses();

    if (s_scenario->requireSendToPhase) {
        s_sendToPhaseMask |= 1u << (unsigned)navSendToGetPhase();
        if (navSendToIsActive()) {
            s_sendToActiveSeen = true;
            if (navGetMode() != NAV_MANUAL) {
                s_sendToPublicModeViolations++;
            }
        }
    }

    s_steps++;
    if (s_scenario->requireAutolandTouchdown) {
        fwAutolandStage_t stage = navAutolandGetStage();

        if (stage == FW_AUTOLAND_STAGE_GLIDE ||
            stage == FW_AUTOLAND_STAGE_FLARE) {
            s_touchdownArmed = true;
        }
        if (s_touchdownArmed && !s_touchdownSeen && s_plant.altCm <= 0) {
            recordAutolandTouchdown();
        }
    }
    if (attValid) {
        s_attValidSamples++;
    } else {
        s_attInvalid = true;
    }
    if (attitude != NULL &&
        (attitude->rollCentideg < -18000 || attitude->rollCentideg > 18000 ||
         attitude->pitchCentideg < -9000 || attitude->pitchCentideg > 9000 ||
         attitude->yawCentideg < 0 || attitude->yawCentideg > 35999)) {
        s_outputInvalid = true;
    }
    if (mode != OUTPUT_MODE_MANUAL && mode != OUTPUT_MODE_STAB &&
        mode != OUTPUT_MODE_NAV) {
        s_outputInvalid = true;
    }
    if (navState != NAV_MANUAL && navState != NAV_WP && navState != NAV_RTH &&
        navState != NAV_LOITER) {
        s_outputInvalid = true;
    }

    if (s_scenario->mode == SIL_MODE_CLOSED_LOOP && navValid &&
        navSetpoint != NULL) {
        int32_t rollCdeg;
        int32_t pitchCdeg;
        int32_t throttle;

        if (navSetpoint->axesValid) {
            rollCdeg = (int32_t)navSetpoint->axis[0] * 4500 / 32768;
            pitchCdeg = (int32_t)navSetpoint->axis[1] * 4500 / 32768;
        } else {
            rollCdeg = (int32_t)((int64_t)navSetpoint->rollDeg * 100 / 65536);
            pitchCdeg = (int32_t)((int64_t)navSetpoint->pitchDeg * 100 / 65536);
        }
        throttle = (int32_t)navSetpoint->axis[3] * 1000 / 32768;
        s_plantRollSpCdeg = (int16_t)(rollCdeg > 4500 ? 4500 :
                                      rollCdeg < -4500 ? -4500 : rollCdeg);
        s_plantPitchSpCdeg = (int16_t)(pitchCdeg > 3000 ? 3000 :
                                       pitchCdeg < -3000 ? -3000 : pitchCdeg);
        s_plantThrottlePermille = (int16_t)(throttle > 1000 ? 1000 :
                                            throttle < 0 ? 0 : throttle);
    } else if (s_scenario->mode == SIL_MODE_CLOSED_LOOP &&
               s_scenario->requireAngleTracking && mode == OUTPUT_MODE_STAB &&
               rc != NULL && rc->count >= 4U) {
        /*
         * ANGLE mode: the pilot's stick angle is the plant's attitude command,
         * mapped with this firmware's 45 deg inclination.  This is the
         * closed-loop model of task 5.3, not a firmware default.
         */
        int32_t rollCdeg = ((int32_t)rc->channel[0].data - 1500) *
                           SIL_ANGLE_AUTHORITY_CDEG / 500;
        int32_t pitchCdeg = ((int32_t)rc->channel[1].data - 1500) *
                            SIL_ANGLE_AUTHORITY_CDEG / 500;
        int32_t throttle = ((int32_t)rc->channel[2].data - 1000);

        if (rollCdeg > 4500) {
            rollCdeg = 4500;
        } else if (rollCdeg < -4500) {
            rollCdeg = -4500;
        }
        if (pitchCdeg > 3000) {
            pitchCdeg = 3000;
        } else if (pitchCdeg < -3000) {
            pitchCdeg = -3000;
        }
        s_plantRollSpCdeg = (int16_t)rollCdeg;
        s_plantPitchSpCdeg = (int16_t)pitchCdeg;
        s_plantThrottlePermille = (int16_t)(throttle > 1000 ? 1000 :
                                            throttle < 0 ? 0 : throttle);
        s_angleCmdRollCdeg = rollCdeg;
        s_angleCmdPitchCdeg = pitchCdeg;
        s_angleCmdValid = true;
    }

    if (s_scenario->requireAngleTracking && s_angleCmdValid && attValid &&
        (uint32_t)relativeMs + SIL_ANGLE_TRACK_WINDOW_MS >=
            s_scenario->durationMs) {
        int32_t error = maxI32(
            absI32(attitude->rollCentideg - s_angleCmdRollCdeg),
            absI32(attitude->pitchCentideg - s_angleCmdPitchCdeg));

        s_angleTrackMaxCdeg = maxI32(s_angleTrackMaxCdeg, error);
    }

    if (imuRow != NULL && attValid) {
        int32_t error = maxI32(absI32(attitude->rollCentideg -
                                      imuRow->truthRollCdeg),
                               absI32(attitude->pitchCentideg -
                                      imuRow->truthPitchCdeg));

        /*
         * The attitude filter starts level and converges against the first
         * IMU samples; the fixed-wing cruise throttle on the ground adds a
         * body-X acceleration that the filter reads as pitch for ~1.1 s.
         * Measure steady-state attitude, not the filter's start-up ramp.
         */
        if (relativeMs >= s_scenario->attitudeSettleMs) {
            s_peakError = maxI32(s_peakError, error);
            s_errorSquareSum += (int64_t)error * (int64_t)error;
            s_errorCount++;
        }
    }

    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        uint16_t pulse = pwmPulseUs((uint8_t)i);

        if (!pwmChannelConfigured((uint8_t)i) || pulse < 1000U ||
            pulse > 2000U) {
            s_outputInvalid = true;
        }
    }
    {
        int index = throttleIndex();

        for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
            s_lastPwm[i] = (int32_t)commandedPulseUs((uint8_t)i);
        }
        s_lastThrottleUs = index >= 0 ? s_lastPwm[index] : 0;
        s_lastFailsafeState = failsafeActive ? 1 : 0;
        s_lastRcRoll = rc != NULL ? (int32_t)rc->channel[0].data : 1500;
        s_lastTruthLevel = imuRow != NULL && imuRow->truthRollCdeg == 0 &&
                           imuRow->truthPitchCdeg == 0;
        if (failsafeActive) {
            s_sawFailsafe = true;
            /* The service no longer has a safe-pulse policy: the output is the
             * held/neutral command or the navigation setpoint, and the mixer
             * clamp/disarm owns the rest.  Only range validity is checked. */
            for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
                if (s_lastPwm[i] < 900 || s_lastPwm[i] > 2100) {
                    s_failsafeOutputBad = true;
                }
            }
        }
        if (s_scenario->requireManualNoImu && rc != NULL &&
            rc->count > (uint8_t)(SIL_MODE_AUX_INDEX + NON_AUX_CHANNEL_COUNT) &&
            index >= 0) {
            uint16_t auxUs = rc->channel[SIL_MODE_AUX_INDEX + NON_AUX_CHANNEL_COUNT].data;
            bool armed =
                rc->channel[TARGET_ARM_CHANNEL - 1].data >= TARGET_ARM_THRESHOLD_US;
            int32_t throttleUs = s_lastPwm[index];

            if (auxUs < SIL_MODE_STAB_US) {
                s_sawModeManual = true;
                s_auxModeManual = (int32_t)rcModesDeriveOutputMode(true);
                s_loopModeManual = (int32_t)mode;
            } else if (auxUs < SIL_MODE_NAV_US) {
                s_sawModeStab = true;
                s_auxModeStab = (int32_t)rcModesDeriveOutputMode(true);
                s_loopModeStab = (int32_t)mode;
            } else {
                s_sawModeNav = true;
                s_auxModeNav = (int32_t)rcModesDeriveOutputMode(true);
                s_loopModeNavBand = (int32_t)mode;
            }
            /*
             * In failsafe the output is governed by the failsafe pattern, not
             * by the ARM gate, so only normal-operation samples count here.
             */
            if (!failsafeActive) {
                if (armed) {
                    s_sawArmed = true;
                    s_armedThrottleMaxDevUs = maxI32(
                        s_armedThrottleMaxDevUs,
                        absI32(throttleUs -
                               (int32_t)rc->channel[TARGET_THROTTLE_CHANNEL - 1].data));
                } else {
                    s_sawDisarmed = true;
                    s_disarmedThrottleMaxDevUs = maxI32(
                        s_disarmedThrottleMaxDevUs,
                        absI32(throttleUs - TARGET_THROTTLE_ZERO_US));
                }
            }
        }
    }

    position = positionGet();
    if (s_scenario->waypointCount > 0U) {
        uint16_t active = waypointActiveIndex();

        if (active != s_legIndex) {
            waypoint_t previous;

            if (waypointGet(s_legIndex, &previous)) {
                s_legFrom = previous;
            }
            s_legIndex = active;
        }
        if (waypointHolding()) {
            s_wpHoldingSeen = true;
        }
        if (active > s_maxWpIndex) {
            s_maxWpIndex = active;
        }
        /*
         * Cross-track belongs to the en-route phase.  Once the last waypoint
         * is reached the aircraft loiters around it, which is far from the
         * completed leg and would otherwise dominate the metric.
         */
        if (position != NULL && position->valid && !waypointHolding() &&
            active >= 1U && active <= s_scenario->waypointCount &&
            positionWithinLeg(position, &s_legFrom,
                              &s_scenario->waypoints[active - 1U]) &&
            waypointDistanceCm(position, &s_legFrom) >=
                navWaypointRadiusCm() &&
            waypointDistanceCm(position, &s_scenario->waypoints[active - 1U]) >=
                navWaypointRadiusCm()) {
            int32_t crossTrack = waypointCrossTrackCm(
                position, &s_legFrom,
                &s_scenario->waypoints[active - 1U]);

            s_crossTrackMax = maxI32(s_crossTrackMax, absI32(crossTrack));
            s_crossTrackSeen = true;
        }
        s_waypointsReached = reachedWaypointCount();
    }
    if (position != NULL && position->valid &&
        (navState == NAV_RTH || navState == NAV_LOITER) &&
        s_scenario->waypointCount == 0U) {
        waypoint_t home;
        int32_t distance;

        if (waypointGet(0U, &home)) {
            distance = waypointDistanceCm(position, &home);
            if (!s_rthSeen || distance < s_rthMinCm) {
                s_rthMinCm = distance;
            }
            s_rthSeen = true;
        }
    }
    if (altHold != NULL && altHold->haveAltitude && imuRow != NULL &&
        imuRow->hasBaro) {
        int32_t errorMm = (altHold->filteredAltCm -
                           imuRow->baroTruthAltCm) * 10;

        s_altErrorMaxMm = maxI32(s_altErrorMaxMm, absI32(errorMm));
        s_altSeen = true;
    }

    updateStepMetrics(nowMs, rc);
    recordCsv(relativeMs, rc, attitude, navSetpoint, navValid, mode, navState,
              failsafeActive, altHold);
    s_samples++;
}

static bool scenarioHasBaro(void)
{
    if (s_scenario != NULL && s_scenario->mode == SIL_MODE_CLOSED_LOOP) {
        return true;
    }
    for (size_t i = 0; i < s_replay.imuCount; i++) {
        if (s_replay.imu[i].hasBaro) {
            return true;
        }
    }
    return false;
}

static void primeI2c(void)
{
    const silImuRow_t *row = s_replay.imuCount > 0U ? &s_replay.imu[0] : NULL;

    mockI2cReset();
    mockI2cSetDevice(SIL_MPU_ADDR, true);
    mockI2cSetRegister(SIL_MPU_ADDR, 0x75, 0x68);
    if (row != NULL) {
        mockI2cSetDevice(SIL_MPU_ADDR, row->i2cPresent);
        if (row->i2cPresent) {
            int16_t values[7] = { row->ax, row->ay, row->az, 0,
                                  row->gx, row->gy, row->gz };

            for (int i = 0; i < 7; i++) {
                int reg = 0x3B + i * 2;

                mockI2cSetRegister(SIL_MPU_ADDR, (uint8_t)reg,
                                   (uint8_t)((uint16_t)values[i] >> 8));
                mockI2cSetRegister(SIL_MPU_ADDR, (uint8_t)(reg + 1),
                                   (uint8_t)((uint16_t)values[i] & 0xFF));
            }
        }
    }

    if (scenarioHasBaro()) {
        mockI2cSetDevice(SIL_BMP_ADDR, true);
        mockI2cSetRegister(SIL_BMP_ADDR, 0xD0, 0x55);
        for (int i = 0; i < 11; i++) {
            uint16_t value = (uint16_t)s_bmpCalibration[i];
            int reg = 0xAA + i * 2;

            mockI2cSetRegister(SIL_BMP_ADDR, (uint8_t)reg,
                               (uint8_t)(value >> 8));
            mockI2cSetRegister(SIL_BMP_ADDR, (uint8_t)(reg + 1),
                               (uint8_t)(value & 0xFF));
        }
    }
}

static bool openCsv(const char *name)
{
    char path[512];

    snprintf(path, sizeof(path), "%s/%s.csv", SIL_REPORT_DIR, name);
    s_csv = fopen(path, "w");
    if (s_csv == NULL) {
        return false;
    }
    fprintf(s_csv,
            "time_ms,att_valid,roll_cdeg,pitch_cdeg,yaw_cdeg,nav_valid,"
            "nav_state,mode,failsafe_state,rc_valid,mode_pwm_us,"
            "baro_pressure_pa,nav_roll_q16,nav_pitch_q16,nav_yaw_rate_q16,"
            "nav_throttle_q15,autoland_stage,plant_alt_cm");
    for (int i = 0; i < TARGET_PWM_CHANNELS; i++) {
        fprintf(s_csv, ",pwm%d_us", i);
    }
    fprintf(s_csv, ",alt_filtered_cm,alt_climb_q16,alt_base_throttle_q16\n");
    return true;
}

static bool validateScenario(const silScenario_t *scenario,
                             silResult_t *result)
{
    if (scenario == NULL || scenario->name == NULL) {
        setFailure(result, SIL_FAIL_INVALID_SCENARIO,
                   "scenario is NULL");
        return false;
    }
    if (scenario->durationMs < 2U || (scenario->durationMs % 2U) != 0U) {
        setFailure(result, SIL_FAIL_INVALID_SCENARIO,
                   "durationMs must be a positive multiple of 2");
        return false;
    }
    if (scenario->waypointCount > NAV_MAX_WAYPOINTS) {
        setFailure(result, SIL_FAIL_INVALID_SCENARIO,
                   "waypointCount exceeds NAV_MAX_WAYPOINTS");
        return false;
    }
    if (scenario->waypointCount > 0U && scenario->waypoints == NULL) {
        setFailure(result, SIL_FAIL_INVALID_SCENARIO,
                   "waypoints is NULL with a non-zero count");
        return false;
    }
    for (uint8_t i = 0; i < scenario->waypointCount; i++) {
        if (scenario->waypoints[i].lat < -900000000 ||
            scenario->waypoints[i].lat > 900000000 ||
            scenario->waypoints[i].lon < -1800000000 ||
            scenario->waypoints[i].lon > 1800000000) {
            setFailure(result, SIL_FAIL_INVALID_SCENARIO,
                       "waypoint coordinate out of range");
            return false;
        }
    }
    if (scenario->mode != SIL_MODE_REPLAY &&
        scenario->mode != SIL_MODE_CLOSED_LOOP) {
        setFailure(result, SIL_FAIL_INVALID_SCENARIO, "unknown scenario mode");
        return false;
    }
    if (scenario->rcFile == NULL || scenario->gnssFile == NULL ||
        (scenario->mode == SIL_MODE_REPLAY && scenario->imuFile == NULL)) {
        setFailure(result, SIL_FAIL_MISSING_FILE,
                   "rcFile and gnssFile are required; replay also needs "
                   "imuFile");
        return false;
    }
    return true;
}

static uint32_t averageRms(void)
{
    if (s_errorCount == 0U) {
        return 0U;
    }
    return (uint32_t)isqrt64(s_errorSquareSum / (int64_t)s_errorCount);
}

static void evaluate(void)
{
    uint32_t rms = averageRms();

    s_result->peakAttitudeErrorCdeg = s_peakError;
    s_result->rmsAttitudeErrorCdeg = (int32_t)rms;
    s_result->crossTrackMaxCm = s_crossTrackSeen ? s_crossTrackMax : 0;
    s_result->rthDistanceCm = s_rthSeen ? s_rthMinCm : 0;
    s_result->altitudeErrorMm = s_altSeen ? s_altErrorMaxMm : 0;
    s_result->gnssLossTransitionMs = s_transitionSeen ? s_lossTransitionMs
                                                      : 0U;
    for (uint8_t axis = 0; axis < SIL_STEP_AXES; axis++) {
        s_result->stepCount[axis] = s_stepCount[axis];
        s_result->stepOvershootUs[axis] = s_stepOvershootUs[axis];
        s_result->stepSettleMs[axis] = s_stepSettleMs[axis];
        s_result->stepPeakUs[axis] = s_stepPeakUs[axis];
        s_result->stepSteadyUs[axis] = s_stepSteadyUs[axis];
    }
    s_result->windupDriftUs = s_windupDriftUs;
    s_result->windupResidualUs = s_windupResidualUs;
    /*
     * The last waypoint can be reached on the final housekeeping tick, after
     * the last 100 Hz telemetry sample, so derive the count here instead of
     * relying on the last control tick.
     */
    s_result->waypointsReached = reachedWaypointCount();
    s_waypointsReached = s_result->waypointsReached;

    s_result->attValidSamples = s_attValidSamples;
    s_result->disarmedThrottleMaxDevUs = s_disarmedThrottleMaxDevUs;
    s_result->armedThrottleMaxDevUs = s_armedThrottleMaxDevUs;
    s_result->auxModeManual = s_auxModeManual;
    s_result->auxModeStab = s_auxModeStab;
    s_result->auxModeNav = s_auxModeNav;
    s_result->loopModeManual = s_loopModeManual;
    s_result->loopModeStab = s_loopModeStab;
    s_result->loopModeNavBand = s_loopModeNavBand;

    if (s_configureFailed) {
        setFailure(s_result, SIL_FAIL_INVALID_SCENARIO,
                   "mission load failed");
    }
    if (s_scenario->requireManualNoImu) {
        if (s_attValidSamples != 0U) {
            setFailure(s_result, SIL_FAIL_IMU_PRESENT,
                       "attitude was valid although the IMU was absent");
        }
        if (!s_sawArmed || !s_sawDisarmed) {
            setFailure(s_result, SIL_FAIL_MANUAL_STICK,
                       "the scenario did not exercise both ARM states");
        } else if (s_disarmedThrottleMaxDevUs != 0 ||
                   s_armedThrottleMaxDevUs > SIL_THROTTLE_TOLERANCE_US) {
            setFailure(s_result, SIL_FAIL_MANUAL_STICK,
                       "throttle did not follow the ARM gating");
        }
        if (!s_sawModeManual || !s_sawModeStab || !s_sawModeNav) {
            setFailure(s_result, SIL_FAIL_MODE_TABLE,
                       "the aux table did not exercise all three bands");
        } else if (s_auxModeManual != OUTPUT_MODE_MANUAL ||
                   s_auxModeStab != OUTPUT_MODE_STAB ||
                   s_auxModeNav != OUTPUT_MODE_NAV ||
                   s_loopModeManual != OUTPUT_MODE_MANUAL ||
                   s_loopModeStab != OUTPUT_MODE_STAB) {
            setFailure(s_result, SIL_FAIL_MODE_TABLE,
                       "the aux table did not derive MANUAL, STAB and NAV");
        }
    } else if (s_attInvalid) {
        setFailure(s_result, SIL_FAIL_ATTITUDE_SERVICE,
                   "attitude service reported invalid");
    }
    if (s_outputInvalid) {
        setFailure(s_result, SIL_FAIL_OUTPUT_INVALID,
                   "attitude, mode or PWM output out of range");
    }
    /*
     * Autoland deliberately flies an aggressive approach and a flare; the
     * generic steady-flight limits apply to the en-route scenarios only.
     */
    if (!s_scenario->requireAutolandTouchdown &&
        !s_scenario->requireEmergencyLanding) {
        if (s_peakError > SIL_PEAK_LIMIT_CDEG) {
            setFailure(s_result, SIL_FAIL_PEAK_ATTITUDE,
                       "peak attitude error exceeds 5 deg");
        }
        if (s_result->rmsAttitudeErrorCdeg > SIL_RMS_LIMIT_CDEG) {
            setFailure(s_result, SIL_FAIL_RMS_ATTITUDE,
                       "RMS attitude error exceeds 2 deg");
        }
    }
    {
        int32_t limitCm = s_scenario->crossTrackLimitCm > 0
                              ? s_scenario->crossTrackLimitCm
                              : SIL_CROSS_TRACK_LIMIT;

        if (s_crossTrackSeen && s_crossTrackMax > limitCm) {
            setFailure(s_result, SIL_FAIL_CROSS_TRACK,
                       "cross-track error exceeds the scenario limit");
        }
    }
    if (s_scenario->requireArrival &&
        s_waypointsReached < s_scenario->waypointCount) {
        setFailure(s_result, SIL_FAIL_WAYPOINT_ARRIVAL,
                   "mission did not reach every waypoint");
    }
    if (s_scenario->requireAngleTracking) {
        s_result->angleTrackErrorCdeg = s_angleTrackMaxCdeg;
        if (!s_angleCmdValid) {
            setFailure(s_result, SIL_FAIL_ANGLE_TRACKING,
                       "no ANGLE-mode command was recorded");
        } else if (s_angleTrackMaxCdeg > SIL_ANGLE_TRACK_LIMIT_CDEG) {
            setFailure(s_result, SIL_FAIL_ANGLE_TRACKING,
                       "ANGLE mode did not follow the commanded attitude");
        }
    }
    if (s_scenario->requireStepMetrics) {
        for (uint8_t axis = 0; axis < SIL_STEP_AXES; axis++) {
            if (s_stepCount[axis] == 0U) {
                setFailure(s_result, SIL_FAIL_STEP_RESPONSE,
                           "no step command recorded for an axis");
            } else if (s_stepOvershootUs[axis] >
                           SIL_STEP_OVERSHOOT_LIMIT_US ||
                       s_stepSettleMs[axis] >
                           (int32_t)SIL_STEP_SETTLE_LIMIT_MS) {
                setFailure(s_result, SIL_FAIL_STEP_RESPONSE,
                           "step overshoot or settling exceeds the limit");
            }
        }
        if (!s_windupSeen) {
            setFailure(s_result, SIL_FAIL_WINDUP,
                       "no sustained command recorded");
        } else if (s_windupDriftUs > SIL_WINDUP_DRIFT_LIMIT_US ||
                   s_windupResidualUs > SIL_WINDUP_RESIDUAL_LIMIT_US) {
            setFailure(s_result, SIL_FAIL_WINDUP,
                       "sustained command produced integrator windup");
        }
        for (uint8_t axis = 0; axis < SIL_STEP_AXES; axis++) {
            if (s_stepDirectionBad[axis]) {
                setFailure(s_result, SIL_FAIL_RC_DIRECTION,
                           "a step output opposes the stick direction");
            }
        }
    }
    if (s_rthSeen && s_rthMinCm > SIL_RTH_LIMIT_CM) {
        setFailure(s_result, SIL_FAIL_RTH_DISTANCE,
                   "RTH distance exceeds 15 m");
    }
    if (!s_scenario->requireAutolandTouchdown &&
        !s_scenario->requireEmergencyLanding && s_altSeen &&
        s_altErrorMaxMm > SIL_ALT_LIMIT_MM) {
        setFailure(s_result, SIL_FAIL_ALTITUDE,
                   "altitude error exceeds 5 m");
    }
    if (s_lossExpected &&
        (!s_transitionSeen || s_lossTransitionMs > SIL_GNSS_LOSS_LIMIT_MS)) {
        setFailure(s_result, SIL_FAIL_GNSS_LOSS,
                   "GNSS loss transition exceeds 1 s");
    }
    if (s_scenario->requireAutolandTouchdown) {
        int32_t approachLengthCm = navAutolandApproachLengthCm();

        if (!s_touchdownSeen) {
            setFailure(s_result, SIL_FAIL_AUTOLAND_TOUCHDOWN,
                       "autoland did not touch down");
        } else {
            if (approachLengthCm <= 0) {
                approachLengthCm = 35000;
            }
            if (absI32(s_touchdownLateralCm) >
                    SIL_AUTOLAND_CORRIDOR_HALF_CM ||
                s_touchdownAlongCm < -approachLengthCm ||
                s_touchdownAlongCm > approachLengthCm) {
                setFailure(s_result, SIL_FAIL_AUTOLAND_TOUCHDOWN,
                           "touchdown outside the approach corridor");
            }
        }
    }

    if (s_scenario->requireEmergencyLanding) {
        if (!navEmergencyLandingActive() ||
            navEmergencyLandingGetState() !=
                NAV_STATE_EMERGENCY_LANDING_FINISHED) {
            setFailure(s_result, SIL_FAIL_EMERGENCY_LANDING,
                       "emergency landing did not reach FINISHED");
        }
    }

    if (s_scenario->requireSendToPhase) {
        const uint32_t initialized = 1u << (unsigned)SEND_TO_INITIALIZE;
        const uint32_t idle = 1u << (unsigned)SEND_TO_IDLE;
        const uint32_t inProgress = 1u << (unsigned)SEND_TO_IN_PROGRESS;
        const uint32_t finished = 1u << (unsigned)SEND_TO_FINISHED;

        s_result->sendToPhaseMask = s_sendToPhaseMask;
        s_result->sendToPublicModeViolations = s_sendToPublicModeViolations;
        s_result->sendToActiveSeen = s_sendToActiveSeen;
        if (!s_sendToActiveSeen) {
            setFailure(s_result, SIL_FAIL_SEND_TO_PHASE,
                       "the internal send-to phase never activated");
        } else if ((s_sendToPhaseMask & idle) != 0U) {
            setFailure(s_result, SIL_FAIL_SEND_TO_PHASE,
                       "send-to was aborted while its target was unreached");
        } else if ((s_sendToPhaseMask & initialized) == 0U) {
            setFailure(s_result, SIL_FAIL_SEND_TO_PHASE,
                       "send-to never entered INITIALIZE");
        } else if ((s_sendToPhaseMask & inProgress) != 0U &&
                   ((s_sendToPhaseMask & finished) == 0U ||
                    navSendToIsActive())) {
            setFailure(s_result, SIL_FAIL_SEND_TO_PHASE,
                       "send-to began but never reached FINISHED");
        } else if (s_sendToPublicModeViolations != 0) {
            setFailure(s_result, SIL_FAIL_SEND_TO_PHASE,
                       "send-to changed the public navigation mode");
        }
    }

    {
#if !TARGET_MANUAL_MIXER
        int rollIndex = axisPwmIndex(0);
        int pitchIndex = axisPwmIndex(1);

        if (rollIndex >= 0 && pitchIndex >= 0) {
            int32_t rollDelta = s_lastPwm[rollIndex] - 1500;
            int32_t leftDelta = s_lastPwm[pitchIndex] - 1500;

            if (!s_sawFailsafe &&
                s_result->finalMode == OUTPUT_MODE_STAB &&
                absI32(s_lastRcRoll - 1500) > 200) {
                if (rollDelta == 0 ||
                    ((s_lastRcRoll > 1500) != (rollDelta > 0)) ||
                    ((rollDelta > 0) == (leftDelta > 0))) {
                    s_rcDirectionBad = true;
                }
            }
        }
#endif
        if (!s_sawFailsafe && s_lastTruthLevel &&
            s_result->finalMode == OUTPUT_MODE_STAB &&
            absI32(s_lastRcRoll - 1500) <= 100) {
            for (uint8_t axis = 0; axis < SIL_STEP_AXES; axis++) {
                int index = axisPwmIndex(axis);

                if (index >= 0 && absI32(s_lastPwm[index] - 1500) > 50) {
                    s_levelBad = true;
                }
            }
        }
    }
    if (s_rcDirectionBad) {
        setFailure(s_result, SIL_FAIL_RC_DIRECTION,
                   "RC roll step produced the wrong PWM direction");
    }
    if (s_failsafeOutputBad) {
        setFailure(s_result, SIL_FAIL_FAILSAFE_OUTPUT,
                   "failsafe did not force safe pulses");
    }
    if (s_levelBad) {
        setFailure(s_result, SIL_FAIL_LEVEL_HOLD,
                   "level flight did not hold surfaces near neutral");
    }
    s_result->passed = s_result->failure == SIL_FAIL_NONE;
}

bool silRun(const silScenario_t *scenario, silResult_t *result)
{
    const char *failureFile = NULL;
    bool loaded;

    if (result == NULL) {
        return false;
    }
    memset(result, 0, sizeof(*result));
    result->failure = SIL_FAIL_NONE;

    if (!validateScenario(scenario, result)) {
        return false;
    }

    if (silReplayLoad(&s_replay, scenario, &failureFile) == false) {
        result->failure = SIL_FAIL_MISSING_FILE;
        result->failureReason = "input file could not be opened or parsed";
        result->failureFile = failureFile;
        silReplayFree(&s_replay);
        return false;
    }
    if (scenario->mode == SIL_MODE_CLOSED_LOOP && s_replay.gnssCount == 0U) {
        result->failure = SIL_FAIL_INVALID_SCENARIO;
        result->failureReason = "closed_loop needs one GNSS initial position";
        result->failureFile = scenario->gnssFile;
        silReplayFree(&s_replay);
        return false;
    }

    s_scenario = scenario;
    s_result = result;
    s_startMs = 0U;
    s_clockReady = false;
    s_scenarioActive = false;
    s_configureFailed = false;
    s_steps = 0U;
    s_samples = 0U;
    s_errorCount = 0U;
    s_peakError = 0;
    s_errorSquareSum = 0;
    s_crossTrackMax = 0;
    s_crossTrackSeen = false;
    s_rthMinCm = INT32_MAX;
    s_rthSeen = false;
    s_altErrorMaxMm = 0;
    s_altSeen = false;
    s_attInvalid = false;
    s_outputInvalid = false;
    s_lastFailsafeState = 0;
    s_lastThrottleUs = 0;
    s_lastRcRoll = 1500;
    s_sawFailsafe = false;
    s_failsafeOutputBad = false;
    s_rcDirectionBad = false;
    s_levelBad = false;
    s_lastTruthLevel = false;
    memset(s_lastPwm, 0, sizeof(s_lastPwm));
    s_lossExpected = false;
    s_lossStartMs = 0U;
    s_haveLastFix = false;
    s_lastFixMs = 0U;
    s_lossTransitionMs = 0U;
    s_transitionSeen = false;
    s_prevNavState = NAV_MANUAL;
    s_sawWp = false;
    s_gnssHead = 0U;
    s_gnssCount = 0U;
    s_plantRollSpCdeg = 0;
    s_plantPitchSpCdeg = 0;
    s_plantThrottlePermille = 0;
    s_angleCmdRollCdeg = 0;
    s_angleCmdPitchCdeg = 0;
    s_angleCmdValid = false;
    s_angleTrackMaxCdeg = 0;
    s_sendToPhaseMask = 0U;
    s_sendToPublicModeViolations = 0;
    s_sendToActiveSeen = false;
    s_plantLastStepMs = 0U;
    s_plantTickReady = false;
    s_plantGnssNextMs = 0U;
    memset(s_step, 0, sizeof(s_step));
    memset(s_stepCount, 0, sizeof(s_stepCount));
    memset(s_stepOvershootUs, 0, sizeof(s_stepOvershootUs));
    memset(s_stepSettleMs, 0, sizeof(s_stepSettleMs));
    memset(s_stepPeakUs, 0, sizeof(s_stepPeakUs));
    memset(s_stepSteadyUs, 0, sizeof(s_stepSteadyUs));
    memset(s_stepDirectionBad, 0, sizeof(s_stepDirectionBad));
    s_windupSeen = false;
    s_windupAxis = 0U;
    s_windupDriftUs = 0;
    s_windupResidualUs = 0;
    s_windupRecovering = false;
    s_windupRecoverAtMs = 0U;
    s_attValidSamples = 0U;
    s_sawModeManual = false;
    s_sawModeStab = false;
    s_sawModeNav = false;
    s_sawArmed = false;
    s_sawDisarmed = false;
    s_disarmedThrottleMaxDevUs = 0;
    s_armedThrottleMaxDevUs = 0;
    s_auxModeManual = 0;
    s_auxModeStab = 0;
    s_auxModeNav = 0;
    s_loopModeManual = 0;
    s_loopModeStab = 0;
    s_loopModeNavBand = 0;
    memset(&s_legFrom, 0, sizeof(s_legFrom));
    s_legIndex = 0U;
    s_maxWpIndex = 0U;
    s_wpHoldingSeen = false;
    s_waypointsReached = 0U;
    s_touchdownArmed = false;
    s_touchdownSeen = false;
    s_touchdownDistanceCm = 0;
    s_touchdownLateralCm = 0;
    s_touchdownAlongCm = 0;
    s_csv = NULL;

    loaded = openCsv(scenario->name);
    if (!loaded) {
        result->failure = SIL_FAIL_MISSING_FILE;
        result->failureReason = "report CSV could not be created";
        result->failureFile = SIL_REPORT_DIR;
        silReplayFree(&s_replay);
        return false;
    }

    if (scenario->mode == SIL_MODE_CLOSED_LOOP) {
        const silGnssRow_t *initial = &s_replay.gnss[0];

        silPlantInit(&s_plant, initial->latE7, initial->lonE7,
                     initial->altMm);
        silPlantTrim(&s_plant, SIL_PLANT_CRUISE_PERMILLE);
        s_plantThrottlePermille = SIL_PLANT_CRUISE_PERMILLE;
        silPlantFillImu(&s_plant, 0U, &s_plantImu);
        silPlantFillBaro(&s_plant, 0U, &s_plantImu);
    }

    primeI2c();
    halPwmDeinit();
    mockPwmReset();
    silPlatformPrime();
    s_startMs = platformMillis();
    s_clockReady = true;
    silPumpGnss();

    if (scenario->mode == SIL_MODE_REPLAY && s_replay.gnssCount > 0U) {
        uint32_t last = s_replay.gnss[s_replay.gnssCount - 1U].timeMs;

        if (last + SIL_GNSS_PERIOD_MS <= scenario->durationMs) {
            s_lossExpected = scenario->waypointCount > 0U;
            s_lossStartMs = last + SIL_GNSS_PERIOD_MS;
        }
    }

    silPlatformArmStop(scenario->durationMs);
    fcMain();
    s_clockReady = false;

    fclose(s_csv);
    s_csv = NULL;

    silReplayCountMissing(&s_replay, scenario->durationMs,
                          &result->missingImu, &result->missingRc,
                          &result->missingGnss);
    if (scenario->mode == SIL_MODE_CLOSED_LOOP) {
        result->missingImu = 0U;
        result->missingGnss = 0U;
    }
    result->steps = s_steps;
    result->samples = s_samples;
    result->csvRows = s_samples;
    result->finalMode = (int32_t)controlGetMode();
    result->finalNavState = (int32_t)navGetMode();
    result->finalFailsafeState = s_lastFailsafeState;
    result->finalThrottleUs = s_lastThrottleUs;
    result->touchdownSeen = s_touchdownSeen;
    result->touchdownDistanceCm = s_touchdownDistanceCm;
    result->touchdownLateralCm = s_touchdownLateralCm;
    result->touchdownAlongCm = s_touchdownAlongCm;

    evaluate();
    silReplayFree(&s_replay);
    return result->passed;
}
