#include "unity.h"
#include "msp_fc.h"
#include "msp_sensor.h"
#include "target_config.h"

#include "config/feature_map.h"
#include "config/param.h"
#include "config/param_inav_index.h"
#include "config/output_config_guard.h"
#include "config/pg.h"
#include "config/pg_registry.h"
#include "config/port_config.h"
#include "pwm/output_model.h"
#include "control/mixer.h"
#include "control/setpoint.h"
#include "fc/controlrate_profile.h"
#include "fc/hil.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "led/led_config.h"
#include "led/led_strip.h"
#include "mock_ws2812.h"
#include "nav/alt_estimator.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "fc/legacy_config.h"
#include "nav/fw_autoland.h"
#include "nav/mission.h"
#include "nav/position.h"
#include "nav/safehome.h"
#include "nav/waypoint.h"
#include "osd/osd.h"
#include "pwm/output_slot.h"
#include "rc/failsafe.h"
#include "sensors/battery.h"
#include "sensors/barometer.h"
#include "sensors/calibration.h"
#include "sensors/mag_cal.h"
#include "sensors/sensor_bus.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

static bool s_imuAvailable;
static imuSample_t s_imuSample;
static bool s_magAvailable;
static magSample_t s_magSample;
static bool s_attitudeHookEnabled;
static bool s_attitudeValid;
static int32_t s_rollCdeg;
static int32_t s_pitchCdeg;
static int32_t s_yawCdeg;
static uint8_t s_rcCount;
static uint16_t s_rcUs[MSP_FC_RC_CHANNELS];
static uint8_t s_rcRssi;
static uint8_t s_servoCount;
static uint16_t s_servoUs[MSP_FC_MAX_SERVO_CHANNELS];
static uint32_t s_statusFlags;
static bool s_analogValid;
static mspFcAnalog_t s_analog;
static bool s_uidValid;
static uint32_t s_uid[3];
static uint8_t s_motorCount;
static uint16_t s_motorUs[MSP_FC_MOTOR_COUNT];
static int s_saveCallCount;
static bool s_saveResult;
static pidBank_t s_pidBank;
static uint32_t s_testAutotuneCount[3];
static uint32_t s_nowMs;
static uint32_t s_loadPercent;

/* Strong override of the weak declaration in msp_fc.c: this target does not
 * link sched/scheduler.c, so the test drives the published load directly. */
uint32_t schedulerGetSystemLoadPercent(void)
{
    return s_loadPercent;
}

uint32_t autotuneUpdateCount(uint8_t axis)
{
    return axis < 3 ? s_testAutotuneCount[axis] : 0;
}
static bool s_hasFix;
static gnssFix_t s_fix;
static bool s_hasInjectedFix;
static gnssFix_t s_injectedFix;
static bool s_hasPosition;
static position_t s_position;
static bool s_hasOrigin;
static int32_t s_originLatE7;
static int32_t s_originLonE7;
static int32_t s_originAltMm;
static bool s_sensorHealthValid;
static mspFcSensorHealth_t s_sensorHealth;
static bool s_baroAvailable;
static baroSample_t s_baro;
static altEstimate_t s_estimate;
static int32_t s_baroAltCm;
static uint16_t s_cycleTimeUs;
static uint32_t s_activeBoxes;
static uint32_t s_armingFlags;
static outputMode_t s_testOutputMode;
static bool s_testArmed;
static bool s_testFailsafeActive;
static osdLayoutsConfig_t s_testOsdLayouts;
static bool s_testOsdLayoutsPresent;
static int s_testOsdSetLayoutCalls;
static uint8_t s_testActiveOsdLayout;
static int16_t s_inputValues[INPUT_SOURCE_COUNT];

static const char *const s_batteryParamNames[] = {
    "vbat_meter_type",           "vbat_scale",
    "current_meter_scale",       "current_meter_offset",
    "current_meter_type",        "bat_voltage_src",
    "bat_cells",                 "vbat_cell_detect_voltage",
    "vbat_max_cell_voltage",     "vbat_min_cell_voltage",
    "vbat_warning_cell_voltage", "battery_capacity",
    "battery_capacity_warning",  "battery_capacity_critical",
    "battery_capacity_unit",
};

#define BATTERY_PARAM_COUNT \
    ((int)(sizeof(s_batteryParamNames) / sizeof(s_batteryParamNames[0])))

static const char *const s_sensorParamNames[] = {
    "acc_hardware",        "baro_hardware",    "mag_hardware",
    "pitot_hardware",      "rangefinder_hardware", "opflow_hardware",
    "i2c_speed",
};

#define SENSOR_PARAM_COUNT \
    ((int)(sizeof(s_sensorParamNames) / sizeof(s_sensorParamNames[0])))

static const char *const s_rxDisplayParamNames[] = {
    "rssi_channel", "failsafe_throttle",
};

#define RX_DISPLAY_PARAM_COUNT \
    ((int)(sizeof(s_rxDisplayParamNames) / sizeof(s_rxDisplayParamNames[0])))

static const char *const s_failsafeParamNames[] = {
    "failsafe_delay",                  "failsafe_off_delay",
    "failsafe_throttle",               "failsafe_throttle_low_delay",
    "failsafe_procedure",              "failsafe_recovery_delay",
    "failsafe_fw_roll_angle",          "failsafe_fw_pitch_angle",
    "failsafe_fw_yaw_rate",            "failsafe_stick_threshold",
    "failsafe_min_distance",           "failsafe_min_distance_procedure",
};

#define FAILSAFE_PARAM_COUNT \
    ((int)(sizeof(s_failsafeParamNames) / sizeof(s_failsafeParamNames[0])))

#define FAILSAFE_CONFIG_SIZE 20


/*
 * test_msp_fc intentionally does not link main/control/mixer.c or pg.c, so
 * these strong doubles stand in for the PG blocks the MSP layer writes:
 * systemConfig (active mixer profile), mixerProfiles[] and servoParams[].
 * They mirror pg.c's factory state: both mixer profiles are empty (every rule
 * slot zeroed with conditionId -1), profile 0 carries the airplane metadata,
 * and every servo is {1000, 2000, 1500, 100}.
 */
systemConfig_t systemConfig;
batteryProfile_t batteryProfiles[MAX_BATTERY_PROFILE_COUNT];
batteryMetersConfig_t batteryMetersConfig;
mixerProfile_t mixerProfiles[MAX_MIXER_PROFILE_COUNT];
motorProfile_t motorProfile;
servoParam_t servoParams[MAX_SUPPORTED_SERVOS];
controlRateConfig_t controlRateProfiles[MAX_CONTROL_RATE_PROFILE_COUNT];
/* MSP 52/53 project adjustmentRanges[] instead of the legacy block. */
adjustmentRange_t adjustmentRanges[MAX_ADJUSTMENT_RANGE_COUNT];
/* MSP_RX_MAP writes rxInputConfig.channelMap directly (pg.c is not linked). */
rxInputConfig_t rxInputConfig;
rcControlsConfig_t rcControlsConfig;
reversibleMotorsConfig_t reversibleMotorsConfig;

/*
 * Factory values for the rate-profile double, mirroring config/pg.c
 * controlRateProfilesReset(): throttle 50/0/0/1500/1500, stabilized 70/20 and
 * rates 20, manual 35/20 and rates 100, camera angle 0.
 */
static void resetControlRateProfiles(void)
{
    for (uint8_t i = 0; i < MAX_CONTROL_RATE_PROFILE_COUNT; i++) {
        memset(&controlRateProfiles[i], 0, sizeof(controlRateProfiles[i]));
        controlRateProfiles[i].throttle.rcMid8 = 50;
        controlRateProfiles[i].throttle.pa_breakpoint = 1500;
        controlRateProfiles[i].throttle.fixedWingTauMs = 1500;
        controlRateProfiles[i].stabilized.rcExpo8 = 70;
        controlRateProfiles[i].stabilized.rcYawExpo8 = 20;
        controlRateProfiles[i].stabilized.rates[0] = 20;
        controlRateProfiles[i].stabilized.rates[1] = 20;
        controlRateProfiles[i].stabilized.rates[2] = 20;
        controlRateProfiles[i].manual.rcExpo8 = 35;
        controlRateProfiles[i].manual.rcYawExpo8 = 20;
        controlRateProfiles[i].manual.rates[0] = 100;
        controlRateProfiles[i].manual.rates[1] = 100;
        controlRateProfiles[i].manual.rates[2] = 100;
    }
}

static servoMixer_t s_activeServoRules[MAX_SERVO_RULES];
static motorMixer_t s_activeMotorRules[MAX_SUPPORTED_MOTORS];
static bool s_activeMixerValid;
static int s_loadCustomServoMixerCalls;
static int s_mixerUpdateStateFlagsCalls;

void mixerBootSnapshotCapture(void)
{
    uint8_t profile = systemConfig.current_mixer_profile_index;

    if (profile >= MAX_MIXER_PROFILE_COUNT) {
        profile = 0;
    }
    memcpy(s_activeServoRules, mixerProfiles[profile].ServoMixers,
           sizeof(s_activeServoRules));
    memcpy(s_activeMotorRules, motorProfile.mixer,
           sizeof(s_activeMotorRules));
    s_activeMixerValid = true;
}

bool mixerActiveServoRuleGet(uint8_t index, servoMixer_t *out)
{
    if (index >= MAX_SERVO_RULES || out == NULL) {
        return false;
    }
    if (s_activeMixerValid) {
        *out = s_activeServoRules[index];
    } else {
        *out = mixerProfiles[systemConfig.current_mixer_profile_index]
                    .ServoMixers[index];
    }
    return true;
}

static void resetMixerDoubles(void)
{
    s_activeMixerValid = false;
    s_loadCustomServoMixerCalls = 0;
    s_mixerUpdateStateFlagsCalls = 0;
    memset(&systemConfig, 0, sizeof(systemConfig));
    memset(&motorProfile, 0, sizeof(motorProfile));
    memset(mixerProfiles, 0, sizeof(mixerProfiles));
    mixerProfiles[0].mixer_config.platformType = PLATFORM_AIRPLANE;
    mixerProfiles[0].mixer_config.appliedMixerPreset = 0xFFFF;
    for (uint8_t profile = 0; profile < MAX_MIXER_PROFILE_COUNT; profile++) {
        for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
            mixerProfiles[profile].ServoMixers[i].conditionId = -1;
        }
    }
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servoParams[i].min = 1000;
        servoParams[i].max = 2000;
        servoParams[i].middle = 1500;
        servoParams[i].rate = 100;
    }
}

uint8_t mixerLoadTable(void)
{
    const servoMixer_t *rules;
    uint8_t profile = systemConfig.current_mixer_profile_index;
    uint8_t count = 0;

    if (s_activeMixerValid) {
        rules = s_activeServoRules;
    } else {
        if (profile >= MAX_MIXER_PROFILE_COUNT) {
            profile = 0;
        }
        rules = mixerProfiles[profile].ServoMixers;
    }
    while (count < MAX_SERVO_RULES && rules[count].rate != 0) {
        ++count;
    }
    return count;
}

bool servoMixerGet(uint8_t index, servoMixer_t *out)
{
    if (index >= MAX_SERVO_RULES || out == NULL) {
        return false;
    }
    *out = mixerProfiles[systemConfig.current_mixer_profile_index]
                .ServoMixers[index];
    return true;
}

uint8_t motorMixerRuleCount(void)
{
    const motorMixer_t *rules =
        s_activeMixerValid ? s_activeMotorRules : motorProfile.mixer;
    uint8_t count = 0;

    while (count < MAX_SUPPORTED_MOTORS && rules[count].throttle != 0) {
        ++count;
    }
    return count;
}

bool servoMixerSet(uint8_t index, const servoMixer_t *rule)
{
    if (index >= MAX_SERVO_RULES || rule == NULL) {
        return false;
    }
    if (rule->targetChannel >= MAX_SUPPORTED_SERVOS) {
        return false;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), NULL)) {
        return false;
    }
    mixerProfiles[systemConfig.current_mixer_profile_index]
        .ServoMixers[index] = *rule;
    return true;
}

bool motorMixerSet(uint8_t index, const motorMixer_t *in)
{
    if (index >= MAX_SUPPORTED_MOTORS || in == NULL) {
        return false;
    }
    if (!outputConfigRuntimeAllowed(true, outputConfigIsArmed(), NULL)) {
        return false;
    }
    motorProfile.mixer[index] = *in;
    return true;
}

void loadCustomServoMixer(void)
{
    ++s_loadCustomServoMixerCalls;
}

/* The mixer itself is stubbed above; the MSP handlers only need the symbol. */
void mixerUpdateStateFlags(void)
{
    ++s_mixerUpdateStateFlagsCalls;
}

bool servoMixerTargetHasInput(uint8_t target, uint8_t inputSource)
{
    (void)target;
    (void)inputSource;
    return false;
}

bool servoConditionAllows(int8_t conditionId)
{
    /* Mirrors mixer.c: -1 is "always", anything else names a logic condition
     * that must evaluate true.  Using the real evaluator keeps the condition
     * regression below meaningful (slot 0 is disabled by default). */
    if (conditionId < 0) {
        return true;
    }
    return logicConditionGetValue((uint8_t)conditionId) != 0;
}

const char *inputSourceName(uint8_t inputSource)
{
    (void)inputSource;
    return "NONE";
}

int8_t rcOutputThrottleIndex(void)
{
    return -1;
}

static uint8_t s_usableOutputs;

void mixerSetUsableOutputs(uint8_t channels)
{
    s_usableOutputs = channels;
}

uint8_t mixerUsableOutputs(uint8_t declaredChannels)
{
    uint8_t channels = s_usableOutputs != 0 ? s_usableOutputs
                                            : declaredChannels;

    if (channels == 0) {
        return 0;
    }
    return channels > MAX_SUPPORTED_SERVOS ? MAX_SUPPORTED_SERVOS : channels;
}

/* Same scale as main/control/mixer.c; the real pair is covered by test_mixer. */
int16_t mixerRateToWire(q16_t rate)
{
    int64_t scaled = (int64_t)rate * MIXER_WIRE_RATE_FULL;
    int64_t denominator = (int64_t)MIXER_FULL_DEFLECTION_US * Q16_ONE;
    int64_t wire;

    if (scaled < 0) {
        scaled = -scaled;
    }
    wire = (scaled + denominator / 2) / denominator;
    if (wire > MIXER_WIRE_RATE_MAX) {
        wire = MIXER_WIRE_RATE_MAX;
    }
    return (int16_t)wire;
}

bool mixerRateFromWire(int16_t wire, q16_t *rate)
{
    if (rate == NULL || wire < 0 || wire > MIXER_WIRE_RATE_MAX) {
        return false;
    }
    *rate = (q16_t)((int64_t)wire * MIXER_FULL_DEFLECTION_US * Q16_ONE /
                    MIXER_WIRE_RATE_FULL);
    return true;
}

uint32_t platformMillis(void)
{
    return s_nowMs;
}

bool gnssGetFix(gnssFix_t *out)
{
    if (!s_hasFix) {
        return false;
    }
    if (out != NULL) {
        *out = s_fix;
    }
    return true;
}

static gnssStats_t s_gnssStats;
static bool s_gnssReady;
static bool s_gnssComm;
static uint8_t s_gnssTx[64];
static int s_gnssTxLen;
static bool s_driverWritten;
static gnssFix_t s_writtenFix;
static bool s_hilWritten;
static gnssFix_t s_hilFix;

bool gnssUartIsReady(void)
{
    return s_gnssReady;
}

int uartWriteGNSS(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0 || len > (int)sizeof(s_gnssTx)) {
        return 0;
    }
    memcpy(s_gnssTx, data, (size_t)len);
    s_gnssTxLen = len;
    return len;
}

void gnssSolutionWriteDriver(const gnssFix_t *fix)
{
    if (fix != NULL) {
        s_writtenFix = *fix;
        s_driverWritten = true;
    }
}

bool gnssSolutionHasCommunication(void)
{
    return s_gnssComm;
}

uint8_t gnssSolutionHwStatus(void)
{
    if (!feature(FEATURE_GPS)) {
        return 0U;
    }
    if (s_gnssComm) {
        return 1U;
    }
    if (s_gnssStats.timeouts > 4U) {
        return 2U;
    }
    return 0U;
}

bool gnssSolutionGetDriver(gnssFix_t *out)
{
    if (!s_driverWritten || out == NULL) {
        return false;
    }
    *out = s_writtenFix;
    return true;
}

void gnssSolutionPublish(bool timeout)
{
    (void)timeout;
    s_fix = s_writtenFix;
    s_fix.valid = s_fix.fixType == 2U && s_fix.satellites >= 6U;
    s_hasFix = true;
    s_hasInjectedFix = true;
    s_injectedFix = s_fix;
}

void gnssSolutionWriteHil(const gnssFix_t *fix)
{
    if (fix != NULL) {
        s_hilFix = *fix;
        s_hilWritten = true;
    }
}

void gnssSolutionPublishHil(bool timeout)
{
    (void)timeout;
    if (!s_hilWritten) {
        return;
    }
    s_fix = s_hilFix;
    s_fix.valid = s_fix.fixType == 2U && s_fix.satellites >= 6U;
    s_hasFix = true;
    s_hasInjectedFix = true;
    s_injectedFix = s_fix;
}

gnssStats_t gnssStatsSnapshot(void)
{
    return s_gnssStats;
}

void gnssStatsPacket(void)
{
    s_gnssStats.packetCount++;
}

void gnssStatsError(void)
{
    s_gnssStats.errors++;
}

void gnssInjectFix(const gnssFix_t *fix)
{
    s_hasInjectedFix = true;
    if (fix != NULL) {
        s_injectedFix = *fix;
    }
}

const altEstimate_t *altEstimatorGet(void)
{
    return &s_estimate;
}

int32_t baroGetLatestAltitude(void)
{
    return s_baroAltCm;
}

const position_t *positionGet(void)
{
    return s_hasPosition ? &s_position : NULL;
}

bool positionGetOrigin(int32_t *latE7, int32_t *lonE7)
{
    if (!s_hasOrigin) {
        return false;
    }
    if (latE7 != NULL) {
        *latE7 = s_originLatE7;
    }
    if (lonE7 != NULL) {
        *lonE7 = s_originLonE7;
    }
    return true;
}

bool positionGetOriginAlt(int32_t *altMm)
{
    if (!s_hasOrigin) {
        return false;
    }
    if (altMm != NULL) {
        *altMm = s_originAltMm;
    }
    return true;
}

bool sensorBusGetBaro(baroSample_t *out)
{
    if (!s_baroAvailable || out == NULL) {
        return false;
    }
    *out = s_baro;
    return true;
}

/* nav/waypoint.c is linked for the list; MSP_WP never projects. */
bool positionProjectE7(int32_t latE7, int32_t lonE7, int32_t *northCm,
                       int32_t *eastCm)
{
    (void)latE7;
    (void)lonE7;
    (void)northCm;
    (void)eastCm;
    return false;
}

bool mspFcSnapshotImu(imuSample_t *out)
{
    if (!s_imuAvailable) {
        return false;
    }
    *out = s_imuSample;
    return true;
}

bool mspFcSnapshotMag(magSample_t *out)
{
    if (!s_magAvailable) {
        return false;
    }
    *out = s_magSample;
    return true;
}

bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    if (!s_attitudeHookEnabled) {
        return false;
    }
    *rollCdeg = s_rollCdeg;
    *pitchCdeg = s_pitchCdeg;
    *yawCdeg = s_yawCdeg;
    *valid = s_attitudeValid;
    return true;
}

/*
 * test_msp_fc does not link main/fc/input_table.c; this strong fixture feeds
 * the HIL reply's stabilized slots.  Every slot defaults to zero in setUp().
 */
bool inputTableGet(uint8_t source, int16_t *out)
{
    if (out == NULL || source >= INPUT_SOURCE_COUNT) {
        return false;
    }
    *out = s_inputValues[source];
    return true;
}

outputMode_t controlGetMode(void)
{
    return s_testOutputMode;
}

bool rcOutputIsArmed(void)
{
    return s_testArmed;
}

bool failsafeIsActive(void)
{
    return s_testFailsafeActive;
}

osdLayoutsConfig_t *osdLayouts(void)
{
    return s_testOsdLayoutsPresent ? &s_testOsdLayouts : NULL;
}

void osdSetLayout(uint8_t layout)
{
    s_testOsdSetLayoutCalls++;
    s_testActiveOsdLayout = layout;
}

uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi)
{
    uint8_t count = s_rcCount > MSP_FC_RC_CHANNELS ? MSP_FC_RC_CHANNELS
                                                   : s_rcCount;

    if (us != NULL) {
        memcpy(us, s_rcUs, (size_t)count * sizeof(uint16_t));
    }
    if (rssi != NULL) {
        *rssi = s_rcRssi;
    }
    return s_rcCount;
}

uint8_t mspFcSnapshotServo(uint16_t *pulseUs)
{
    uint8_t count = s_servoCount > MSP_FC_MAX_SERVO_CHANNELS
                        ? MSP_FC_MAX_SERVO_CHANNELS
                        : s_servoCount;

    if (pulseUs != NULL) {
        memcpy(pulseUs, s_servoUs, (size_t)count * sizeof(uint16_t));
    }
    return s_servoCount;
}

uint32_t mspFcSnapshotStatusFlags(void)
{
    return s_statusFlags;
}

bool mspFcSnapshotAnalog(mspFcAnalog_t *out)
{
    uint8_t vbat;

    /* Mirror the production hook in main/fc_main.c: iNav battery.c:300-303
     * publishes the simulator vbat only under SIMULATOR_MODE_HITL and
     * HITL_SIMULATE_BATTERY. */
    if (hilIsActive() &&
        (hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY) != 0 &&
        hilGetVbat(&vbat)) {
        memset(out, 0, sizeof(*out));
        out->vbatDeciVolt = vbat;
        return true;
    }
    if (!s_analogValid) {
        return false;
    }
    *out = s_analog;
    return true;
}

bool mspFcSnapshotUid(uint32_t uid[3])
{
    if (!s_uidValid) {
        return false;
    }
    memcpy(uid, s_uid, sizeof(s_uid));
    return true;
}

static int32_t s_motorDisarmed[12];
static uint8_t s_pidResetCount;

int32_t *motorDisarmedMutable(uint8_t index)
{
    if (index >= 12u) {
        return NULL;
    }
    return &s_motorDisarmed[index];
}

void controlResetPidProfile(void)
{
    ++s_pidResetCount;
}

uint8_t mspFcSnapshotMotors(uint16_t *pulseUs)
{
    uint8_t count = s_motorCount > MSP_FC_MOTOR_COUNT ? MSP_FC_MOTOR_COUNT
                                                     : s_motorCount;
    int32_t minCommand = 0;

    if (!paramGet("min_command", &minCommand)) {
        minCommand = 1000;
    }
    if (pulseUs != NULL) {
        memcpy(pulseUs, s_motorUs, (size_t)count * sizeof(uint16_t));
        for (uint8_t i = count; i < MSP_FC_MOTOR_COUNT; i++) {
            pulseUs[i] = (uint16_t)minCommand;
        }
    }
    return MSP_FC_MOTOR_COUNT;
}

/*
 * The fixture supplies the PG blocks directly, so pg.c is not linked and
 * MSP_RESET_CONF's reset sequence needs the one symbol it owns.
 */
void pgResetAll(void)
{
    (void)paramBind("3d_deadband_low", &reversibleMotorsConfig.deadband_low);
    (void)paramBind("3d_deadband_high", &reversibleMotorsConfig.deadband_high);
    (void)paramBind("3d_neutral", &reversibleMotorsConfig.neutral);
    (void)paramBind("3d_deadband_throttle",
                    &rcControlsConfig.mid_throttle_deadband);
    rcControlsConfig.deadband = 2;
    rcControlsConfig.yaw_deadband = 2;
    rcControlsConfig.pos_hold_deadband = 10;
    rcControlsConfig.alt_hold_deadband = 50;
    rcControlsConfig.airmodeHandlingType = AIRMODE_STICK_CENTER;
    rcControlsConfig.airmodeThrottleThreshold = 1150u;
}

bool storageSaveForce(void)
{
    return true;
}

/* The fixture does not link sensor_bus.c; the MSP path only needs the
 * parameter write and the cache refresh is exercised on hardware. */
bool sensorBusSetMagAlign(int32_t align)
{
    int32_t applied = 0;

    return paramSet("align_mag", align, &applied);
}

bool mspFcSaveConfig(void)
{
    s_saveCallCount++;
    return s_saveResult;
}

bool mspFcSnapshotPidBank(pidBank_t *out)
{
    if (out == NULL) {
        return false;
    }
    *out = s_pidBank;
    return true;
}

bool mspFcStorePidBank(const pidBank_t *bank)
{
    if (bank == NULL) {
        return false;
    }
    s_pidBank = *bank;
    return true;
}

void pidProfilesSyncControllerTypeFromParam(void)
{
}

void pidProfilesSyncLimitsFromParams(void)
{
}

void pidProfilesSyncGainsFromParams(void)
{
}

bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out)
{
    if (!s_sensorHealthValid) {
        return false;
    }
    *out = s_sensorHealth;
    return true;
}

uint16_t mspFcSnapshotCycleTimeUs(void)
{
    return s_cycleTimeUs;
}

uint32_t mspFcSnapshotActiveBoxes(void)
{
    return s_activeBoxes;
}

uint32_t mspFcSnapshotArmingFlags(void)
{
    return s_armingFlags;
}

void setUp(void)
{
    mspLegacyConfigInit();
    s_imuAvailable = false;
    memset(&s_imuSample, 0, sizeof(s_imuSample));
    s_magAvailable = false;
    memset(&s_magSample, 0, sizeof(s_magSample));
    s_attitudeHookEnabled = false;
    s_attitudeValid = false;
    s_rollCdeg = 0;
    s_pitchCdeg = 0;
    s_yawCdeg = 0;
    s_rcCount = 0;
    memset(s_rcUs, 0, sizeof(s_rcUs));
    s_rcRssi = 0;
    s_servoCount = 0;
    memset(s_servoUs, 0, sizeof(s_servoUs));
    s_statusFlags = 0;
    s_analogValid = false;
    memset(&s_analog, 0, sizeof(s_analog));
    s_uidValid = false;
    memset(s_uid, 0, sizeof(s_uid));
    s_motorCount = 0;
    memset(s_motorUs, 0, sizeof(s_motorUs));
    s_saveCallCount = 0;
    s_saveResult = true;
    memset(&s_pidBank, 0, sizeof(s_pidBank));
    s_nowMs = 0;
    s_loadPercent = 0U;
    s_hasFix = false;
    memset(&s_gnssStats, 0, sizeof(s_gnssStats));
    s_gnssReady = false;
    s_gnssComm = false;
    s_gnssTxLen = 0;
    s_driverWritten = false;
    memset(&s_fix, 0, sizeof(s_fix));
    s_hilWritten = false;
    memset(&s_hilFix, 0, sizeof(s_hilFix));
    s_hasInjectedFix = false;
    memset(&s_injectedFix, 0, sizeof(s_injectedFix));
    s_hasPosition = false;
    memset(&s_position, 0, sizeof(s_position));
    s_hasOrigin = false;
    s_originLatE7 = 0;
    s_originLonE7 = 0;
    s_originAltMm = 0;
    s_sensorHealthValid = false;
    memset(&s_sensorHealth, 0, sizeof(s_sensorHealth));
    s_baroAvailable = false;
    memset(&s_baro, 0, sizeof(s_baro));
    memset(&s_estimate, 0, sizeof(s_estimate));
    s_baroAltCm = 0;
    s_cycleTimeUs = 0;
    s_activeBoxes = 0;
    s_armingFlags = 0;
    s_testOutputMode = OUTPUT_MODE_MANUAL;
    s_testArmed = false;
    s_testFailsafeActive = false;
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    memset(&s_testOsdLayouts, 0, sizeof(s_testOsdLayouts));
    s_testOsdLayoutsPresent = false;
    s_testOsdSetLayoutCalls = 0;
    s_testActiveOsdLayout = 0;
    memset(s_inputValues, 0, sizeof(s_inputValues));
    resetMixerDoubles();
    memset(&rxInputConfig, 0, sizeof(rxInputConfig));
    {
        static const uint8_t defaultMap[RX_MAP_COUNT] = {
            1u, 2u, 4u, 3u, 5u, 6u, 7u, 8u
        };

        memcpy(rxInputConfig.channelMap, defaultMap, sizeof(defaultMap));
    }
    resetControlRateProfiles();
    setControlRateProfile(0);
    mspPacketReset();
    mspSensorInit();
    hilInit();
    logicConditionsInit();
    waypointInit();
    waypointMissionReset();
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    portConfigInit();
    (void)outputModelBootResolve();
    featureClear(FEATURE_GPS);
    memset(&systemConfig, 0, sizeof(systemConfig));
    memset(batteryProfiles, 0, sizeof(batteryProfiles));
    memset(&batteryMetersConfig, 0, sizeof(batteryMetersConfig));
    ledConfigInit();
    mockWs2812Reset();
    memset(&s_pidBank, 0, sizeof(s_pidBank));
    memset(s_testAutotuneCount, 0, sizeof(s_testAutotuneCount));
    stateFlags = AIRPLANE;
    TEST_ASSERT_TRUE(rcModesInit());
    TEST_ASSERT_TRUE(calibInit());
}

void tearDown(void)
{
}

static void expectReply(uint16_t cmd, const uint8_t *expected, int expectedLen)
{
    mspPacket_t request;
    /* 512: the 0x2020 dump is 384 bytes and expectReply writes the sentinel
     * byte right after it. */
    uint8_t reply[512];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = cmd;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(expectedLen, replyLen);
    if (expectedLen > 0) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (size_t)expectedLen);
    }
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[expectedLen]);
}

static void test_api_version(void)
{
    const uint8_t expected[] = {0, 2, 5};
    expectReply(1, expected, 3);
}

static void test_fc_variant(void)
{
    /* iNav Configurator keys on this exact 4-byte family identifier
     * (tools/reference/inav-7.1.0-rc1/src/main/build/version.h:21). */
    const uint8_t expected[] = {'I', 'N', 'A', 'V'};

    expectReply(2, expected, 4);
    TEST_ASSERT_EQUAL_INT(0, memcmp(expected, "INAV", 4));
}

static void test_fc_version(void)
{
    const uint8_t expected[] = {8, 0, 0};
    expectReply(3, expected, 3);
}

static void test_board_info(void)
{
    /* tools/reference/inav-7.1.0-rc1/src/main/fc/fc_msp.c:368 (checked out in tools/reference/inav-7.1.0-rc1) writes
     * identifier(4) + hardwareRevision(u16) + osdUsed(u8) +
     * commCapabilities(u8) + targetNameLength(u8) + targetName. Configurator
     * 8.0.1 reads those trailing fields for any firmware newer than 4.1.0,
     * so the short 6-byte reply used to abort the connect chain. */
    uint8_t expected[9 + sizeof(TARGET_NAME) - 1];
    const uint8_t prefix[] = {
        'G', 'Y', '8', '7',
        0x01, 0x00,                          /* hardware revision 1 */
        0x00,                                /* osdUsed: no OSD hardware */
        0x01,                                /* commCapabilities: VCP only */
        (uint8_t)(sizeof(TARGET_NAME) - 1),  /* target name length */
    };

    memcpy(expected, prefix, sizeof(prefix));
    memcpy(expected + sizeof(prefix), TARGET_NAME, sizeof(TARGET_NAME) - 1);

    expectReply(4, expected, (int)sizeof(expected));
}

static void test_build_info(void)
{
    /* iNav build/version.h sizes the parts as 11 + 8 + 8.  The date and time
     * come from the compiler, so only the shape is asserted here. */
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 5;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(27, replyLen);
    TEST_ASSERT_EQUAL_HEX8(' ', reply[3]);
    TEST_ASSERT_EQUAL_HEX8(':', reply[13]);
    TEST_ASSERT_EQUAL_HEX8(':', reply[16]);
    TEST_ASSERT_EQUAL_MEMORY("local000", &reply[19], 8);
}

static void test_status_with_imu(void)
{
    /* cycle time is the measured scheduler interval, profile byte the live
     * systemConfig index (iNav fc_msp.c:434-442). */
    const uint8_t expected[] = {0xD2, 0x04, 0x00, 0x00, 0x01, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x02};

    s_imuAvailable = true;
    s_cycleTimeUs = 1234;
    systemConfig.current_profile_index = 2;
    expectReply(101, expected, 11);
}

static void test_status_without_imu(void)
{
    const uint8_t expected[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x00};

    expectReply(101, expected, 11);
}

/*
 * iNav MSP_RAW_IMU (fc_msp.c:480-495) sends accADCf * 512, i.e. project
 * counts / 4 at 2048 LSB/g, and gyro in dps, i.e. project counts / 16 at
 * 16 LSB/dps.  iNav transmits the internal body values with no extra sign
 * conversion, so every axis is sent unchanged.
 */
static void test_raw_imu_with_snapshot(void)
{
    const uint8_t expected[] = {0x19, 0x00, 0xE7, 0xFF, 0x32, 0x00,
                                0xF6, 0xFF, 0x0A, 0x00, 0xEC, 0xFF,
                                0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    s_imuAvailable = true;
    s_imuSample.ax = 100;
    s_imuSample.ay = -100;
    s_imuSample.az = 200;
    s_imuSample.gx = -160;
    s_imuSample.gy = 160;
    s_imuSample.gz = -320;
    expectReply(102, expected, 18);
}

static void test_raw_imu_without_snapshot(void)
{
    const uint8_t expected[18] = {0};

    expectReply(102, expected, 18);
}

static void test_t7_raw_imu_mag_physical(void)
{
    const uint8_t expected[] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x42, 0x04,  /* 32767 q15 -> 1090 LSB/G */
        0x21, 0x02,  /* 16384 q15 -> 545 */
        0xDF, 0xFD,  /* -16384 q15 -> -545 */
    };

    s_magAvailable = true;
    s_magSample.mx = 32767;
    s_magSample.my = 16384;
    s_magSample.mz = -16384;
    expectReply(102, expected, 18);
}

static void test_t7_raw_imu_mag_int16_bounds(void)
{
    const uint8_t expected[] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x42, 0x04,  /* INT16_MAX q15 -> 1090 */
        0xBE, 0xFB,  /* INT16_MIN q15 -> -1090 */
        0x00, 0x00,
    };

    s_magAvailable = true;
    s_magSample.mx = INT16_MAX;
    s_magSample.my = INT16_MIN;
    s_magSample.mz = 0;
    expectReply(102, expected, 18);
}

static void test_t7_raw_imu_mag_rounding(void)
{
    const uint8_t expected[] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x01, 0x00,  /* 16 q15 rounds to 1 */
        0xFF, 0xFF,  /* -16 q15 rounds to -1 */
        0x42, 0x04,  /* 32767 q15 -> 1090 LSB/G */
    };

    s_magAvailable = true;
    s_magSample.mx = 16;
    s_magSample.my = -16;
    s_magSample.mz = 32767;
    expectReply(102, expected, 18);
}

static void test_attitude_zero_when_never_valid(void)
{
    const uint8_t expected[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    expectReply(108, expected, 6);
}

static void test_attitude_conversion(void)
{
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x0C, 0x00};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = -1000;
    s_pitchCdeg = 9000;
    s_yawCdeg = 1234;
    expectReply(108, expected, 6);
}

static void test_attitude_yaw_is_whole_degrees(void)
{
    const uint8_t positive[] = {0, 0, 0, 0, 43, 0};
    const uint8_t negative[] = {0, 0, 0, 0, 0x5E, 0x01};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = 0;
    s_pitchCdeg = 0;

    s_yawCdeg = 4370;
    expectReply(108, positive, 6);

    s_yawCdeg = -1000;
    expectReply(108, negative, 6);
}

static void test_attitude_keeps_last_when_invalid(void)
{
    const uint8_t expected[] = {0x9C, 0xFF, 0x84, 0x03, 0x0C, 0x00};

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = -1000;
    s_pitchCdeg = 9000;
    s_yawCdeg = 1234;
    expectReply(108, expected, 6);

    s_attitudeValid = false;
    s_rollCdeg = 5000;
    s_pitchCdeg = 5000;
    s_yawCdeg = 5000;
    expectReply(108, expected, 6);
}

static void test_status_flags(void)
{
    const uint8_t expected[] = {0x00, 0x00, 0x00, 0x00, 0x01, 0x00,
                                0x01, 0x40, 0x00, 0x00, 0x00};

    s_imuAvailable = true;
    /* Bytes 6..9 come from the active-list box word, not the legacy flags. */
    s_statusFlags = 0xFFFFFFFFu;
    s_activeBoxes = 0x00004001u;
    expectReply(101, expected, 11);
}

static void test_servo_five_channels(void)
{
    /* 16 slots * u16; slots the mixer did not drive read servoParams.middle
     * (1500), never 0 (iNav flight/servos.c:357-416). */
    const uint8_t expected[] = {
        0xE8, 0x03, 0xDC, 0x05, 0xD0, 0x07, 0xD2, 0x04,
        0xF1, 0x06, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05};

    s_servoCount = 5;
    s_servoUs[0] = 1000;
    s_servoUs[1] = 1500;
    s_servoUs[2] = 2000;
    s_servoUs[3] = 1234;
    s_servoUs[4] = 1777;
    expectReply(103, expected, (int)sizeof(expected));
}

static void test_servo_absent_is_all_middle(void)
{
    const uint8_t expected[] = {
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
        0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05};

    expectReply(103, expected, (int)sizeof(expected));
}

static void test_servo_count_clamped(void)
{
    const uint8_t expected[] = {
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    for (uint8_t i = 0; i < MSP_FC_MAX_SERVO_CHANNELS; i++) {
        s_servoUs[i] = 1000;
    }
    s_servoCount = 200;
    expectReply(103, expected, (int)sizeof(expected));
}

static void test_servo_reply_too_small(void)
{
    mspPacket_t request;
    uint8_t reply[4] = {0xAA, 0xAA, 0xAA, 0xAA};
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 103;
    s_servoCount = 5;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 4, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_rc_sixteen_channels(void)
{
    /* Canonical AERT: A=1100, E=1200, R=1300, T=1400; MSP is direct. */
    const uint8_t expected[] = {
        0x4C, 0x04, 0xB0, 0x04, 0x14, 0x05, 0x78, 0x05,
        0x10, 0x04, 0x1A, 0x04, 0x24, 0x04, 0x2E, 0x04,
        0x38, 0x04, 0x42, 0x04, 0x4C, 0x04, 0x56, 0x04,
        0x60, 0x04, 0x6A, 0x04, 0x74, 0x04, 0x7E, 0x04};

    s_rcCount = MSP_FC_RC_CHANNELS;
    for (uint8_t i = 0; i < MSP_FC_RC_CHANNELS; i++) {
        s_rcUs[i] = (uint16_t)(1000 + i * 10);
    }
    s_rcUs[0] = 1100;
    s_rcUs[1] = 1200;
    s_rcUs[2] = 1300;
    s_rcUs[3] = 1400;
    s_rcRssi = 88;
    expectReply(105, expected, 32);
}

static void test_rc_first_four_are_aert(void)
{
    const uint8_t expected[32] = {
        0x4C, 0x04, 0xB0, 0x04, 0x14, 0x05, 0x78, 0x05};

    s_rcCount = 4;
    s_rcUs[RC_CHANNEL_ROLL] = 1100;
    s_rcUs[RC_CHANNEL_PITCH] = 1200;
    s_rcUs[RC_CHANNEL_YAW] = 1300;
    s_rcUs[RC_CHANNEL_THROTTLE] = 1400;
    s_rcRssi = 50;
    expectReply(105, expected, (int)sizeof(expected));
}

static void test_rc_absent_is_zero(void)
{
    const uint8_t expected[32] = {0};

    expectReply(105, expected, 32);
}

static void test_rc_clamps_and_keeps_absent_zero(void)
{
    const uint8_t expected[32] = {0xE8, 0x03, 0xD0, 0x07};

    s_rcCount = 3;
    s_rcUs[0] = 900;
    s_rcUs[1] = 2500;
    s_rcUs[2] = 0;
    s_rcRssi = 5;
    expectReply(105, expected, 32);
}

static void test_analog_values(void)
{
    /* fc_msp.c:652-657: vbat u8, mAh u16, RSSI u16, amps u16 = 7 bytes. */
    const uint8_t expected[] = {0x7B, 0xD7, 0x11, 0x58, 0x00, 0xD2, 0x04};

    s_analogValid = true;
    s_analog.vbatDeciVolt = 123;
    s_analog.mahDrawn = 4567;
    s_analog.rssi = 88;
    s_analog.ampsCentiAmp = 1234;
    expectReply(110, expected, 7);
}

static void test_analog_absent_is_zero(void)
{
    const uint8_t expected[7] = {0};

    expectReply(110, expected, 7);
}

static void test_analog_vbat_clamped(void)
{
    const uint8_t expected[] = {0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    s_analogValid = true;
    s_analog.vbatDeciVolt = 300;
    expectReply(110, expected, 7);
}

static void test_uid_default_zero(void)
{
    const uint8_t expected[12] = {0};

    expectReply(160, expected, 12);
}

static void test_uid_values_little_endian(void)
{
    const uint8_t expected[] = {0x44, 0x33, 0x22, 0x11, 0xDD, 0xCC,
                                0xBB, 0xAA, 0x04, 0x03, 0x02, 0x01};

    s_uidValid = true;
    s_uid[0] = 0x11223344u;
    s_uid[1] = 0xAABBCCDDu;
    s_uid[2] = 0x01020304u;
    expectReply(160, expected, 12);
}

static void test_motor_absent_is_min_command(void)
{
    /* Unconfigured motors report min_command, not 0 (iNav motorZeroCommand). */
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_motor_reports_configured_output(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {
        0x08, 0x07, /* motor 0: 1800 us */
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};
    int32_t applied = 0;

    /* The motor domain needs the 400 Hz motor rate before the slot flips;
     * the slot cache itself is what MSP_MOTOR serialises. */
    TEST_ASSERT_TRUE(paramSet("motor_pwm_rate", 400, &applied));
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_MOTOR);
    s_motorCount = 1;
    s_motorUs[0] = 1800;
    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
    outputSlotTestSetDomain(0, OUTPUT_DOMAIN_MOTOR);
}

static void test_motor_outputs_padded_to_eight(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {
        0xE8, 0x03, 0xDC, 0x05, 0xD0, 0x07, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    s_motorCount = 3;
    s_motorUs[0] = 1000;
    s_motorUs[1] = 1500;
    s_motorUs[2] = 2000;
    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_motor_count_clamped(void)
{
    const uint8_t expected[MSP_FC_MOTOR_COUNT * 2] = {
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03,
        0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};

    for (uint8_t i = 0; i < MSP_FC_MOTOR_COUNT; i++) {
        s_motorUs[i] = 1000;
    }
    s_motorCount = 200;
    expectReply(104, expected, MSP_FC_MOTOR_COUNT * 2);
}

static void test_mixer_reads_three(void)
{
    /* iNav writes the constant 3 (fc_msp.c:1005-1007); 24 is the internal
     * fixed-wing preset and must not appear on this wire. */
    const uint8_t expected[] = {3};

    expectReply(42, expected, 1);
}

static void test_box_names(void)
{
    const uint8_t expected[] =
        "ARM;ANGLE;HORIZON;NAV ALTHOLD;NAV RTH;NAV POSHOLD;MANUAL;"
        "FAILSAFE;NAV WP;AIR MODE;NAV LAUNCH;SERVO AUTOTRIM;AUTO TUNE;"
        "AUTO LEVEL TRIM;TURN ASSIST;PREARM;";

    expectReply(116, expected, (int)sizeof(expected) - 1);
}

static void test_box_ids_match_names_order(void)
{
    const uint8_t expected[] = {0,  1,  2,  3,  10, 11, 12, 27,
                                28, 29, 36, 37, 21, 54, 35, 51};

    expectReply(119, expected, (int)sizeof(expected));
}

static void test_box_names_include_supported_boxes(void)
{
    mspPacket_t request;
    char names[160];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;

    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &replyLen));
    names[replyLen] = '\0';
    TEST_ASSERT_NOT_NULL(strstr(names, "HORIZON"));
    TEST_ASSERT_NOT_NULL(strstr(names, "NAV POSHOLD"));
    TEST_ASSERT_NOT_NULL(strstr(names, "NAV LAUNCH"));
    TEST_ASSERT_NOT_NULL(strstr(names, "SERVO AUTOTRIM"));
    TEST_ASSERT_NOT_NULL(strstr(names, "AUTO TUNE"));
    TEST_ASSERT_NOT_NULL(strstr(names, "AUTO LEVEL TRIM"));
    TEST_ASSERT_NOT_NULL(strstr(names, "TURN ASSIST"));
    TEST_ASSERT_NULL(strstr(names, "USER"));
}

static void test_box_names_and_ids_consistent(void)
{
    mspPacket_t request;
    char names[160];
    uint8_t ids[16];
    int namesLen = -1;
    int idsLen = -1;
    int nameCount = 0;

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;
    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &namesLen));
    request.cmd = 119;
    TEST_ASSERT_TRUE(mspFcHandle(&request, ids, (int)sizeof(ids), &idsLen));

    for (int i = 0; i < namesLen; i++) {
        if (names[i] == ';') {
            nameCount++;
        }
    }
    TEST_ASSERT_EQUAL_INT(nameCount, idsLen);
    TEST_ASSERT_EQUAL_HEX8(';', names[namesLen - 1]);
}

static void test_box_names_drop_nav_launch_with_launch_feature(void)
{
    mspPacket_t request;
    char names[160];
    int replyLen = -1;
    int nameCount = 0;

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH));
    rcModesRebuildActiveBoxes();

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;
    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &replyLen));
    names[replyLen] = '\0';
    TEST_ASSERT_NULL(strstr(names, "NAV LAUNCH"));
    TEST_ASSERT_NOT_NULL(strstr(names, "SERVO AUTOTRIM"));
    for (int i = 0; i < replyLen; i++) {
        if (names[i] == ';') {
            nameCount++;
        }
    }
    TEST_ASSERT_EQUAL_INT(15, nameCount);
}

static void test_box_ids_shift_after_nav_launch(void)
{
    const uint8_t expected[] = {0, 1, 2, 3, 10, 11, 12,
                                27, 28, 29, 37, 21, 54, 35, 51};

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH));
    rcModesRebuildActiveBoxes();
    expectReply(119, expected, (int)sizeof(expected));
}

static void test_box_list_drops_servo_autotrim_with_autotrim_feature(void)
{
    const uint8_t ids[] = {0, 1, 2, 3, 10, 11, 12, 27, 28, 29, 36,
                           21, 54, 35, 51};
    mspPacket_t request;
    char names[160];
    int replyLen = -1;

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_AUTOTRIM));
    rcModesRebuildActiveBoxes();
    expectReply(119, ids, (int)sizeof(ids));

    memset(&request, 0, sizeof(request));
    memset(names, 0, sizeof(names));
    request.cmd = 116;
    TEST_ASSERT_TRUE(mspFcHandle(&request, (uint8_t *)names, (int)sizeof(names),
                                 &replyLen));
    names[replyLen] = '\0';
    TEST_ASSERT_NULL(strstr(names, "SERVO AUTOTRIM"));
    TEST_ASSERT_NOT_NULL(strstr(names, "NAV LAUNCH"));
}

static void test_box_list_drops_both_gated_boxes(void)
{
    const uint8_t ids[] = {0, 1, 2, 3, 10, 11, 12, 27, 28, 29, 21, 54, 35, 51};

    TEST_ASSERT_TRUE(
        featureApplyMask(FEATURE_FW_LAUNCH | FEATURE_FW_AUTOTRIM));
    rcModesRebuildActiveBoxes();
    expectReply(119, ids, (int)sizeof(ids));
}

static void test_mode_range_rejects_and_hides_an_inactive_box(void)
{
    const uint8_t navigatedRow = 20;
    modeActivationCondition_t condition = {BOXNAVLAUNCH, 2, {8, 16}};
    mspPacket_t request;
    uint8_t reply[MAX_MODE_ACTIVATION_CONDITION_COUNT * 4];
    int replyLen = -1;

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_FW_LAUNCH));
    rcModesRebuildActiveBoxes();

    /* A range naming a box that is not in the active list is rejected. */
    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    request.dataSize = 5;
    request.payload[0] = navigatedRow;
    request.payload[1] = 36; /* NAV LAUNCH permanent id */
    request.payload[2] = 2;
    request.payload[3] = 8;
    request.payload[4] = 16;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    /* A stored range for it is reported as an empty row. */
    TEST_ASSERT_TRUE(rcModesSetCondition(navigatedRow, &condition));
    memset(&request, 0, sizeof(request));
    request.cmd = 34;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(MAX_MODE_ACTIVATION_CONDITION_COUNT * 4, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[navigatedRow * 4]);

    /* With the feature off the same id is accepted and reported. */
    TEST_ASSERT_TRUE(featureApplyMask(0));
    rcModesRebuildActiveBoxes();
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_HEX8(36, reply[navigatedRow * 4]);

    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    request.dataSize = 5;
    request.payload[0] = navigatedRow;
    request.payload[1] = 36;
    request.payload[2] = 2;
    request.payload[3] = 8;
    request.payload[4] = 16;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
}

static void test_mode_ranges_default_payload(void)
{
    /* 40 slots * 4 bytes, all 40 written unconditionally. */
    uint8_t expected[MAX_MODE_ACTIVATION_CONDITION_COUNT * 4] = {0};

    expected[0] = 0;   /* BOXARM permanent id */
    expected[1] = 0;   /* aux 0 */
    expected[2] = 24;  /* 900 + 24*25 = 1500 us */
    expected[3] = 48;  /* 900 + 48*25 = 2100 us */

    expectReply(34, expected, (int)sizeof(expected));
}

static void test_set_mode_range_writes_slot(void)
{
    mspPacket_t request;
    uint8_t reply[16];
    int replyLen = -1;
    uint8_t expected[MAX_MODE_ACTIVATION_CONDITION_COUNT * 4] = {0};

    expected[0] = 0;
    expected[1] = 0;
    expected[2] = 24;
    expected[3] = 48;

    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    /* MSP_SET_MODE_RANGE carries an explicit slot byte, so the frame is 5 bytes. */
    request.dataSize = 5;
    request.payload[0] = 11;
    request.payload[1] = 12;
    request.payload[2] = 3;
    request.payload[3] = 10;
    request.payload[4] = 20;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    expected[44] = 12;  /* slot 11: box 12 (MANUAL), aux 3, steps 10..20 */
    expected[45] = 3;
    expected[46] = 10;
    expected[47] = 20;
    expectReply(34, expected, (int)sizeof(expected));

    /* An all-zero row is the empty-slot encoding and must round-trip. */
    request.payload[1] = 0;
    request.payload[2] = 0;
    request.payload[3] = 0;
    request.payload[4] = 0;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    expected[44] = 0;
    expected[45] = 0;
    expected[46] = 0;
    expected[47] = 0;
    expectReply(34, expected, (int)sizeof(expected));

    /* Slot 39 is the last writable row. */
    request.payload[0] = 39;
    request.payload[1] = 1;   /* BOXANGLE */
    request.payload[2] = 11;
    request.payload[3] = 1;
    request.payload[4] = 2;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    expected[156] = 1;
    expected[157] = 11;
    expected[158] = 1;
    expected[159] = 2;
    expectReply(34, expected, (int)sizeof(expected));

    /* Slot 40 is out of range. */
    request.payload[0] = 40;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_set_mode_range_rejects_bounds(void)
{
    mspPacket_t request;
    uint8_t reply[16];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 35;
    request.dataSize = 4;

    request.payload[0] = 0;
    request.payload[1] = 0;
    request.payload[2] = 49;
    request.payload[3] = 48;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[2] = 0;
    request.payload[3] = 49;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[1] = 12;
    request.payload[3] = 48;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[1] = 0;
    request.payload[0] = 99;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 0;
    request.dataSize = 3;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_set_mode_range_fixed_wing_boxes_round_trip(void)
{
    static const uint8_t permanentIds[] = {36, 37, 21, 54};

    uint8_t expected[MAX_MODE_ACTIVATION_CONDITION_COUNT * 4] = {0};

    expected[2] = 24;
    expected[3] = 48;

    for (uint8_t i = 0; i < sizeof(permanentIds) / sizeof(permanentIds[0]);
         i++) {
        mspPacket_t request;
        uint8_t reply[MAX_MODE_ACTIVATION_CONDITION_COUNT * 4];
        int replyLen = -1;
        uint8_t slot = (uint8_t)(20u + i);

        memset(&request, 0, sizeof(request));
        request.cmd = 35;
        request.dataSize = 5;
        request.payload[0] = slot;
        request.payload[1] = permanentIds[i];
        request.payload[2] = 2;
        request.payload[3] = 8;
        request.payload[4] = 16;

        TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                     &replyLen));
        TEST_ASSERT_EQUAL_INT(0, replyLen);

        expected[slot * 4 + 0] = permanentIds[i];
        expected[slot * 4 + 1] = 2;
        expected[slot * 4 + 2] = 8;
        expected[slot * 4 + 3] = 16;
        expectReply(34, expected, (int)sizeof(expected));
    }
}

static void test_msp2_pid_payload_is_44_bytes(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = 3277;
    s_pidBank.pid[PID_ROLL].I = 6554;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    TEST_ASSERT_EQUAL_HEX8(50, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(100, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[44]);
}

static void test_msp2_pid_item_order(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = pidGainFromWire(11);
    s_pidBank.pid[PID_POS_HEADING].FF = pidGainFromWire(99);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    /* roll P is the first byte, pos_heading FF the last. */
    TEST_ASSERT_EQUAL_HEX8(11, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(99, reply[43]);
    for (int i = 1; i < 43; i++) {
        TEST_ASSERT_EQUAL_HEX8(0, reply[i]);
    }
}

static void test_msp2_pid_clamps_gain_above_255(void)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;
    s_pidBank.pid[PID_ROLL].P = (q16_t)(1L << 16);
    s_pidBank.pid[PID_ROLL].I = 19661;
    s_pidBank.pid[PID_YAW].P = 19661;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(44, replyLen);
    TEST_ASSERT_EQUAL_HEX8(255, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(255, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(255, reply[8]);
}

static void test_msp2_pid_reply_too_small(void)
{
    mspPacket_t request;
    uint8_t reply[43];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void buildPidWire(uint8_t *wire, uint8_t first)
{
    for (int i = 0; i < PID_ITEM_COUNT * 4; i++) {
        wire[i] = (uint8_t)(first + i);
    }
}

static void applyPidWrite(const uint8_t *wire)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2031;
    request.dataSize = (uint16_t)(PID_ITEM_COUNT * 4);
    memcpy(request.payload, wire, PID_ITEM_COUNT * 4);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void expectPidReply(const uint8_t *wire)
{
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2030;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(PID_ITEM_COUNT * 4, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(wire, reply, PID_ITEM_COUNT * 4);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[PID_ITEM_COUNT * 4]);
}

static void test_msp2_set_pid_write_read_back(void)
{
    uint8_t wire[PID_ITEM_COUNT * 4];
    int32_t frozen;

    buildPidWire(wire, 1);
    TEST_ASSERT_EQUAL_INT(0, s_saveCallCount);
    applyPidWrite(wire);
    TEST_ASSERT_EQUAL_INT(0, s_saveCallCount);
    expectPidReply(wire);

    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(wire[0]),
                            s_pidBank.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(wire[PID_PITCH * 4 + 1]),
                            s_pidBank.pid[PID_PITCH].I);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(wire[PID_YAW * 4 + 3]),
                            s_pidBank.pid[PID_YAW].FF);

    TEST_ASSERT_TRUE(paramGet("mc_p_roll", &frozen));
    TEST_ASSERT_EQUAL_INT32(40, frozen);
}

static void test_msp2_set_pid_rejects_wrong_length(void)
{
    uint8_t wire[PID_ITEM_COUNT * 4];
    pidBank_t bankBefore;
    mspPacket_t request;
    uint8_t reply[64];
    int replyLen = -1;

    buildPidWire(wire, 1);
    applyPidWrite(wire);
    bankBefore = s_pidBank;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2031;
    request.dataSize = (uint16_t)(PID_ITEM_COUNT * 4 - 1);
    memcpy(request.payload, wire, PID_ITEM_COUNT * 4);

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_EQUAL_MEMORY(&bankBefore, &s_pidBank, sizeof(bankBefore));

    request.dataSize = (uint16_t)(PID_ITEM_COUNT * 4 + 1);
    request.payload[PID_ITEM_COUNT * 4] = 0x7F;
    replyLen = -1;
    memset(reply, 0xAA, sizeof(reply));

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_EQUAL_MEMORY(&bankBefore, &s_pidBank, sizeof(bankBefore));
}

static void test_msp2_set_pid_second_write_updates_every_axis(void)
{
    uint8_t first[PID_ITEM_COUNT * 4];
    uint8_t second[PID_ITEM_COUNT * 4];

    buildPidWire(first, 1);
    buildPidWire(second, 200);
    applyPidWrite(first);
    expectPidReply(first);

    applyPidWrite(second);
    expectPidReply(second);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(second[0]),
                            s_pidBank.pid[PID_ROLL].P);
    TEST_ASSERT_EQUAL_INT32(pidGainFromWire(second[PID_YAW * 4 + 3]),
                            s_pidBank.pid[PID_YAW].FF);
}

/*
 * Two consecutive MSP2_PID writes (the fw and mc banks in iNav terms) must
 * round-trip byte-exactly, including every FF byte.
 */
static void test_msp2_pid_byte_exact_round_trip_both_banks(void)
{
    uint8_t first[PID_ITEM_COUNT * 4];
    uint8_t second[PID_ITEM_COUNT * 4];

    buildPidWire(first, 1);
    buildPidWire(second, 130);

    applyPidWrite(first);
    expectPidReply(first);
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT32(pidGainFromWire(first[i * 4 + 3]),
                                s_pidBank.pid[i].FF);
    }

    applyPidWrite(second);
    expectPidReply(second);
    for (int i = 0; i < PID_ITEM_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT32(pidGainFromWire(second[i * 4 + 0]),
                                s_pidBank.pid[i].P);
        TEST_ASSERT_EQUAL_INT32(pidGainFromWire(second[i * 4 + 3]),
                                s_pidBank.pid[i].FF);
    }
}

static void test_msp2_set_pid_persists_through_eeprom_write(void)
{
    uint8_t wire[PID_ITEM_COUNT * 4];
    pidBank_t expected;
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    buildPidWire(wire, 1);
    applyPidWrite(wire);
    expected = s_pidBank;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_EQUAL_MEMORY(&expected, &s_pidBank, sizeof(expected));
}

static bool runCommand(uint16_t cmd, const uint8_t *payload, int payloadLen,
                       uint8_t *reply, int replySize, int *replyLen);
static bool runAccepted(uint16_t cmd, const uint8_t *payload, int payloadLen);

static void putWireI16(uint8_t *dst, int16_t value)
{
    dst[0] = (uint8_t)((uint16_t)value & 0xFFu);
    dst[1] = (uint8_t)(((uint16_t)value >> 8) & 0xFFu);
}

static void putWireU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
}

static void buildCalibrationRequest(uint8_t *payload, const int16_t zero[3],
                                    const uint16_t gain[3])
{
    for (int axis = 0; axis < 3; ++axis) {
        putWireI16(&payload[axis * 2], zero[axis]);
        putWireU16(&payload[6 + axis * 2], gain[axis]);
    }
}

static void test_calibration_data_defaults(void)
{
    const uint8_t expected[27] = {
        0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x10, 0x00, 0x10, 0x00, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00,
        0x00, 0x04, 0x00, 0x04, 0x00, 0x04,
    };

    expectReply(MSP_FC_CALIBRATION_DATA, expected, (int)sizeof(expected));
}

static void test_calibration_data_write_round_trip(void)
{
    const int16_t zero[3] = { -2048, 0, 100 };
    const uint16_t gain[3] = { 4096, 2048, 1024 };
    const uint8_t expected[27] = {
        0x3F,
        0x00, 0xF8, 0x00, 0x00, 0x64, 0x00,
        0x00, 0x10, 0x00, 0x08, 0x00, 0x04,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00,
        0x00, 0x04, 0x00, 0x04, 0x00, 0x04,
    };
    uint8_t payload[18];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, zero, gain);
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload,
                                 (int)sizeof(payload)));
    TEST_ASSERT_EQUAL_INT(0, s_saveCallCount);

    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(-2048, value);
    TEST_ASSERT_TRUE(paramGet("accel_ofs_z", &value));
    TEST_ASSERT_EQUAL_INT32(100, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_x", &value));
    TEST_ASSERT_EQUAL_INT32(CALIB_ACCEL_SCALE_UNITY, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_y", &value));
    TEST_ASSERT_EQUAL_INT32(16384, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_z", &value));
    TEST_ASSERT_EQUAL_INT32(8192, value);

    expectReply(MSP_FC_CALIBRATION_DATA, expected, (int)sizeof(expected));
}

static void putMagCalibrationPayload(uint8_t *payload, const int16_t magZero[3],
                                    const uint16_t magGain[3])
{
    for (int axis = 0; axis < 3; ++axis) {
        putWireI16(&payload[12 + axis * 2], magZero[axis]);
        putWireU16(&payload[20 + axis * 2], magGain[axis]);
    }
}

static void test_t7_calibration_data_write_mag_and_opflow(void)
{
    const int16_t accZero[3] = { 10, -20, 30 };
    const uint16_t accGain[3] = { 4096, 4096, 4096 };
    const int16_t magZero[3] = { 1234, -2345, 3456 };
    const uint16_t magGain[3] = { 1024, 2048, 4096 };
    uint8_t payload[26];
    uint8_t reply[27];
    int32_t value = 0;
    int replyLen = -1;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZero, magGain);
    putWireU16(&payload[18], 0x1234);

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload,
                                 (int)sizeof(payload)));
    TEST_ASSERT_EQUAL_INT(0, s_saveCallCount);

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(1234, value);
    TEST_ASSERT_TRUE(paramGet("magzero_y", &value));
    TEST_ASSERT_EQUAL_INT32(-2345, value);
    TEST_ASSERT_TRUE(paramGet("magzero_z", &value));
    TEST_ASSERT_EQUAL_INT32(3456, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_TRUE(paramGet("maggain_y", &value));
    TEST_ASSERT_EQUAL_INT32(2048, value);
    TEST_ASSERT_TRUE(paramGet("maggain_z", &value));
    TEST_ASSERT_EQUAL_INT32(4096, value);

    TEST_ASSERT_TRUE(runCommand(MSP_FC_CALIBRATION_DATA, NULL, 0, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(27, replyLen);
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(magZero[axis],
                                (int16_t)(reply[13 + axis * 2] |
                                          (reply[14 + axis * 2] << 8)));
        TEST_ASSERT_EQUAL_UINT16(magGain[axis],
                                 (uint16_t)(reply[21 + axis * 2] |
                                            (reply[22 + axis * 2] << 8)));
    }
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[20]);
}

static void test_t7_calibration_data_short_forms_update_zero_preserve_gain(void)
{
    const int16_t accZero[3] = { 0, 0, 0 };
    const uint16_t accGain[3] = { 4096, 4096, 4096 };
    const int16_t magZeroA[3] = { 100, 200, 300 };
    const uint16_t magGainA[3] = { 1024, 2048, 4096 };
    const int16_t magZeroB[3] = { -10, 20, -30 };
    static const uint16_t k_lengths[] = { 18, 20, 22, 24 };
    uint8_t payload[26];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZeroA, magGainA);
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 26));

    for (size_t i = 0; i < sizeof(k_lengths) / sizeof(k_lengths[0]); ++i) {
        uint16_t length = k_lengths[i];

        memset(payload, 0, sizeof(payload));
        buildCalibrationRequest(payload, accZero, accGain);
        for (int axis = 0; axis < 3; ++axis) {
            putWireI16(&payload[12 + axis * 2], magZeroB[axis]);
        }
        if (length >= 20u) {
            putWireU16(&payload[18], 0x1234); /* ignored opflow */
        }
        /* Sentinel gain beyond the accepted length must never be read. */
        for (int axis = 0; axis < 3; ++axis) {
            putWireU16(&payload[20 + axis * 2], 0x7777);
        }
        TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload,
                                     length));
        TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
        TEST_ASSERT_EQUAL_INT32(magZeroB[0], value);
        TEST_ASSERT_TRUE(paramGet("magzero_y", &value));
        TEST_ASSERT_EQUAL_INT32(magZeroB[1], value);
        TEST_ASSERT_TRUE(paramGet("magzero_z", &value));
        TEST_ASSERT_EQUAL_INT32(magZeroB[2], value);
        TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
        TEST_ASSERT_EQUAL_INT32(magGainA[0], value);
        TEST_ASSERT_TRUE(paramGet("maggain_y", &value));
        TEST_ASSERT_EQUAL_INT32(magGainA[1], value);
        TEST_ASSERT_TRUE(paramGet("maggain_z", &value));
        TEST_ASSERT_EQUAL_INT32(magGainA[2], value);
    }
}

static void test_calibration_mag_trim_rejects_invalid_scale_atomically(void)
{
    calibMagCalibration_t trim = { { 11, 22, 33 }, { 1, 1, 1 } };
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("magzero_x", &before));
    trim.gain[1] = 0;
    TEST_ASSERT_FALSE(calibSetMagCalibration(&trim));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_t7_calibration_data_rejects_invalid_length(void)
{
    static const uint16_t k_badLengths[] = { 0, 17, 19, 21, 23, 25, 28 };
    const int16_t zero[3] = { 1, 2, 3 };
    const uint16_t gain[3] = { 4096, 4096, 4096 };
    const int16_t magZero[3] = { 11, 22, 33 };
    const uint16_t magGain[3] = { 1024, 2048, 4096 };
    uint8_t payload[28];
    int32_t accelBefore = 0;
    int32_t zeroBefore = 0;
    int32_t gainBefore = 0;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, zero, gain);
    putMagCalibrationPayload(payload, magZero, magGain);
    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &accelBefore));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &zeroBefore));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &gainBefore));

    for (size_t i = 0; i < sizeof(k_badLengths) / sizeof(k_badLengths[0]); ++i) {
        int32_t now = 0;

        TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload,
                                      (int)k_badLengths[i]));
        TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &now));
        TEST_ASSERT_EQUAL_INT32(accelBefore, now);
        TEST_ASSERT_TRUE(paramGet("magzero_x", &now));
        TEST_ASSERT_EQUAL_INT32(zeroBefore, now);
        TEST_ASSERT_TRUE(paramGet("maggain_x", &now));
        TEST_ASSERT_EQUAL_INT32(gainBefore, now);
    }
}

static void test_t7_set_calibration_data_27_updates_all(void)
{
    const int16_t accZero[3] = { 0, 0, 0 };
    const uint16_t accGain[3] = { 4096, 4096, 4096 };
    const int16_t magZero[3] = { -1234, 222, -333 };
    const uint16_t magGain[3] = { 1024, 2048, 4096 };
    uint8_t payload[27];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZero, magGain);
    payload[26] = 0xAB; /* ignored trailing byte */

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 27));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);
    TEST_ASSERT_TRUE(paramGet("magzero_y", &value));
    TEST_ASSERT_EQUAL_INT32(222, value);
    TEST_ASSERT_TRUE(paramGet("magzero_z", &value));
    TEST_ASSERT_EQUAL_INT32(-333, value);
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_TRUE(paramGet("maggain_y", &value));
    TEST_ASSERT_EQUAL_INT32(2048, value);
    TEST_ASSERT_TRUE(paramGet("maggain_z", &value));
    TEST_ASSERT_EQUAL_INT32(4096, value);
}

static void test_t8_calibration_gain_zero_or_negative_rejected(void)
{
    const int16_t accZero[3] = { 0, 0, 0 };
    const uint16_t accGain[3] = { 4096, 4096, 4096 };
    const int16_t magZero[3] = { 1, 2, 3 };
    const uint16_t goodGain[3] = { 1024, 2048, 4096 };
    const uint16_t zeroGain[3] = { 1024, 0, 4096 };
    const uint16_t negativeGain[3] = { 1024, 0xFFFFu, 4096 };
    uint8_t payload[26];
    int32_t zeroBefore = 0;
    int32_t gainBefore = 0;

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZero, goodGain);
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 26));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &zeroBefore));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &gainBefore));

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZero, zeroGain);
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 26));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &zeroBefore));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &gainBefore));
    TEST_ASSERT_EQUAL_INT32(1, zeroBefore);
    TEST_ASSERT_EQUAL_INT32(1024, gainBefore);

    memset(payload, 0, sizeof(payload));
    buildCalibrationRequest(payload, accZero, accGain);
    putMagCalibrationPayload(payload, magZero, negativeGain);
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 26));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &zeroBefore));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &gainBefore));
    TEST_ASSERT_EQUAL_INT32(1, zeroBefore);
    TEST_ASSERT_EQUAL_INT32(1024, gainBefore);
}

static void test_t8_pg_compass_owns_raw_mag(void)
{
    static const char *const names[6] = {
        "magzero_x", "magzero_y", "magzero_z",
        "maggain_x", "maggain_y", "maggain_z",
    };
    const pgRegistryEntry_t *compass = pgRegistryFind(40);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(compass);
    TEST_ASSERT_EQUAL_STRING("compass", compass->name);
    for (size_t i = 0; i < 6; ++i) {
        TEST_ASSERT_EQUAL_PTR(compass, pgRegistryFindByParam(names[i]));
    }
    TEST_ASSERT_TRUE(pgRegistryParamRange(compass, &start, &end));
    TEST_ASSERT_EQUAL_INT(6, (int)(end - start) + 1);
    TEST_ASSERT_EQUAL_UINT16(12, pgRegistrySize(compass));
}

static void test_calibration_data_write_rejects_unrepresentable(void)
{
    const int16_t gainZero[3] = { 0, 0, 0 };
    const int16_t gainOk[3] = { 0, 0, 0 };
    const uint16_t gainTooHigh[3] = { 4097, 4096, 4096 };
    const uint16_t gainZeroWire[3] = { 0, 4096, 4096 };
    const uint16_t gainOkWire[3] = { 4096, 4096, 4096 };
    const int16_t offsetTooHigh[3] = { 2049, 0, 0 };
    uint8_t payload[18];
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &before));

    buildCalibrationRequest(payload, offsetTooHigh, gainOkWire);
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 18));

    buildCalibrationRequest(payload, gainOk, gainZeroWire);
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 18));

    buildCalibrationRequest(payload, gainZero, gainTooHigh);
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CALIBRATION_DATA, payload, 18));

    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_set_reboot_acks_and_requests_reboot(void)
{
    const uint8_t one[1] = { 0 };
    const uint8_t two[2] = { 0, 0 };

    mspFcRebootPendingClear();
    TEST_ASSERT_FALSE(mspFcRebootPending());

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_REBOOT, NULL, 0));
    TEST_ASSERT_TRUE(mspFcRebootPending());

    mspFcRebootPendingClear();
    TEST_ASSERT_FALSE(mspFcRebootPending());
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_REBOOT, one, (int)sizeof(one)));
    TEST_ASSERT_TRUE(mspFcRebootPending());

    mspFcRebootPendingClear();
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_REBOOT, two, (int)sizeof(two)));
    TEST_ASSERT_FALSE(mspFcRebootPending());
}

static void test_eeprom_write_does_not_request_reboot(void)
{
    mspFcRebootPendingClear();
    TEST_ASSERT_FALSE(mspFcRebootPending());
    TEST_ASSERT_TRUE(runAccepted(250, NULL, 0));
    TEST_ASSERT_FALSE(mspFcRebootPending());
    mspFcRebootPendingClear();
    TEST_ASSERT_FALSE(mspFcRebootPending());
}

static void test_unknown_command_writes_nothing(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 152;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_reply_size_zero(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 1;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 0, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    for (size_t i = 0; i < sizeof(reply); i++) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[i]);
    }
}

static void test_attitude_reply_size_two(void)
{
    mspPacket_t request;
    uint8_t reply[2] = {0xAA, 0xAA};
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 108;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, 2, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[1]);
}

static void test_eeprom_write_calls_hook_once(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_eeprom_write_failure_returns_false(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;
    s_saveResult = false;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_eeprom_write_ignores_payload(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 250;
    request.dataSize = 4;
    memset(request.payload, 0xFF, request.dataSize);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void putU32Test(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFF);
    dst[1] = (uint8_t)((value >> 8) & 0xFF);
    dst[2] = (uint8_t)((value >> 16) & 0xFF);
    dst[3] = (uint8_t)((value >> 24) & 0xFF);
}

static int findParamIndexByName(const char *name)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        if (def != NULL && strcmp(def->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

/* Send a request with a payload and compare the whole reply. */
static void expectReplyWithPayload(uint16_t cmd, const uint8_t *payload,
                                   uint16_t payloadLen, const uint8_t *expected,
                                   int expectedLen)
{
    mspPacket_t request;
    uint8_t reply[256];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = cmd;
    if (payloadLen > 0) {
        memcpy(request.payload, payload, payloadLen);
    }
    request.dataSize = payloadLen;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(expectedLen, replyLen);
    if (expectedLen > 0) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (size_t)expectedLen);
    }
    if (expectedLen < (int)sizeof(reply)) {
        TEST_ASSERT_EQUAL_HEX8(0xAA, reply[expectedLen]);
    }
}

/* Run a request and return the reply length, or -1 when it is rejected. */
static int runRequest(uint16_t cmd, const uint8_t *payload, uint16_t payloadLen,
                      uint8_t *reply, int replySize)
{
    mspPacket_t request;
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    if (payloadLen > 0) {
        memcpy(request.payload, payload, payloadLen);
    }
    request.dataSize = payloadLen;
    if (!mspFcHandle(&request, reply, replySize, &replyLen)) {
        return -1;
    }
    return replyLen;
}

static void buildSerialConfigEntry(uint8_t *entry, uint8_t identifier,
                                   uint32_t mask, uint8_t mspBaud,
                                   uint8_t gpsBaud, uint8_t telemetryBaud,
                                   uint8_t peripheralBaud)
{
    entry[0] = identifier;
    entry[1] = (uint8_t)(mask & 0xFFu);
    entry[2] = (uint8_t)((mask >> 8) & 0xFFu);
    entry[3] = (uint8_t)((mask >> 16) & 0xFFu);
    entry[4] = (uint8_t)((mask >> 24) & 0xFFu);
    entry[5] = mspBaud;
    entry[6] = gpsBaud;
    entry[7] = telemetryBaud;
    entry[8] = peripheralBaud;
}

static bool handleSerialRequest(uint16_t cmd, const uint8_t *payload,
                                uint16_t dataSize, uint8_t *reply,
                                int replySize, int *replyLen)
{
    mspPacket_t request;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    request.dataSize = dataSize;
    if (payload != NULL && dataSize > 0) {
        memcpy(request.payload, payload, dataSize);
    }
    return mspFcHandle(&request, reply, replySize, replyLen);
}

static void test_serial_config_payload(void)
{
    const uint8_t expected[] = {
        0x14, 0x01, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
        0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x01, 0x02, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00,
        0x02, 0x01, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
    };
    uint8_t reply[256];
    int replyLen = -1;

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, sizeof(expected));
}

static void test_serial_config_write_round_trip(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t value = 0;

    buildSerialConfigEntry(entry, 1, 0u, 0, 0, 0, 0);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_NONE, value);

    buildSerialConfigEntry(entry, 1, 1u << 0, 8, 0, 0, 0);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_MSP, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(SERIAL_CONFIG_ROW_COUNT * 9, replyLen);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_IDENTIFIER_USART2, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[20]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(8, reply[23]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[24]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[25]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[26]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_IDENTIFIER_USART3, reply[27]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[28]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[29]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[30]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[31]);
    TEST_ASSERT_EQUAL_HEX8(8, reply[32]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[33]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[34]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[35]);
}

static void test_serial_config_write_uart2_msp_115200_with_unset_slots(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;

    /* Real Configurator 8.0.1 record: the user picked 115200 for MSP while the
     * gps/peripheral selects stayed empty, which serializes as -1/0xFF; the
     * telemetry select landed on AUTO (0). */
    buildSerialConfigEntry(entry, SERIAL_IDENTIFIER_USART2, SERIAL_FUNCTION_MSP,
                           8, 0xFF, 0, 0xFF);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL, 0,
                                         reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_EQUAL_INT(SERIAL_CONFIG_ROW_COUNT * 9, replyLen);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_IDENTIFIER_USART2, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[20]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(8, reply[23]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_BAUD_AUTO, reply[24]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_BAUD_AUTO, reply[25]);
    TEST_ASSERT_EQUAL_HEX8(SERIAL_BAUD_AUTO, reply[26]);
}

static void test_serial_config_maps_escserial_and_ibus_master(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t value = 0;

    buildSerialConfigEntry(entry, 1, SERIAL_FUNCTION_ESCSERIAL, 0, 0, 0, 0);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_ESC_SENSOR, value);
    TEST_ASSERT_TRUE(paramGet("serial_port_1_baud", &value));
    TEST_ASSERT_EQUAL_INT32(115200, value);

    buildSerialConfigEntry(entry, 1, SERIAL_FUNCTION_UNUSED_1, 0, 0, 0, 0);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_IBUS_MASTER, value);

    /* TELEMETRY_IBUS alone is the standalone iBus telemetry consumer. */
    buildSerialConfigEntry(entry, 1, SERIAL_FUNCTION_TELEMETRY_IBUS, 0, 0, 0,
                           0);
    TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                         9, reply, (int)sizeof(reply),
                                         &replyLen));
    TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
    TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_TELEMETRY_IBUS, value);
}

static void test_serial_config_round_trips_wire_only_mask(void)
{
    static const uint32_t masks[] = {
        SERIAL_FUNCTION_TELEMETRY_FRSKY,
        SERIAL_FUNCTION_TELEMETRY_HOTT,
        SERIAL_FUNCTION_TELEMETRY_LTM,
        SERIAL_FUNCTION_TELEMETRY_SMARTPORT,
        SERIAL_FUNCTION_BLACKBOX,
        SERIAL_FUNCTION_TELEMETRY_MAVLINK,
        SERIAL_FUNCTION_RANGEFINDER,
        SERIAL_FUNCTION_DJI_HD_OSD,
        SERIAL_FUNCTION_GIMBAL,
    };
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t value = 0;

    for (size_t i = 0; i < sizeof(masks) / sizeof(masks[0]); ++i) {
        uint32_t readBack;

        buildSerialConfigEntry(entry, 1, masks[i], 0, 0, 0, 0);
        TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG,
                                             entry, 9, reply,
                                             (int)sizeof(reply), &replyLen));
        TEST_ASSERT_EQUAL_INT(0, replyLen);
        TEST_ASSERT_TRUE(paramGet("serial_port_1_function", &value));
        TEST_ASSERT_EQUAL_INT32(PORT_FUNCTION_NONE, value);

        replyLen = -1;
        TEST_ASSERT_TRUE(handleSerialRequest(MSP2_COMMON_SERIAL_CONFIG, NULL,
                                             0, reply, (int)sizeof(reply),
                                             &replyLen));
        TEST_ASSERT_EQUAL_INT(SERIAL_CONFIG_ROW_COUNT * 9, replyLen);
        readBack = (uint32_t)reply[19] | ((uint32_t)reply[20] << 8) |
                   ((uint32_t)reply[21] << 16) |
                   ((uint32_t)reply[22] << 24);
        TEST_ASSERT_EQUAL_UINT32(masks[i], readBack);
    }
}

static void test_serial_config_write_rejects_invalid_frames(void)
{
    uint8_t entry[9];
    uint8_t reply[256];
    int replyLen = -1;
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &before));

    memset(entry, 0, sizeof(entry));
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          8, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, PORT_CONFIG_PORT_COUNT, 0u, 0, 0, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, SERIAL_IDENTIFIER_USB_VCP,
                           SERIAL_FUNCTION_GPS, 0, 4, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, 0, (1u << 0) | (1u << 1), 0, 0, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, 0, 1u << 28, 0, 0, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, 0, 0u, 17, 0, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    buildSerialConfigEntry(entry, 1, 1u << 1, 0, 17, 0, 0);
    TEST_ASSERT_FALSE(handleSerialRequest(MSP2_COMMON_SET_SERIAL_CONFIG, entry,
                                          9, reply, (int)sizeof(reply),
                                          &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_TRUE(paramGet("serial_port_0_function", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_select_setting_profiles(void)
{
    mspPacket_t request;
    uint8_t reply[4];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = MSP_FC_SELECT_SETTING;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    request.dataSize = 1;
    request.payload[0] = 0;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    request.payload[0] = 1;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    request.payload[0] = 2;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    request.payload[0] = 3;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    request.dataSize = 2;
    request.payload[0] = 0;
    request.payload[1] = 0;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
}

static void test_command_table_names(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP_API_VERSION", mspFcCommandName(1));
    TEST_ASSERT_EQUAL_STRING("MSP_SERVO_CONFIGURATIONS",
                             mspFcCommandName(MSP_FC_SERVO_CONFIGURATIONS));
    TEST_ASSERT_EQUAL_STRING("MSP2_COMMON_SETTING_INFO",
                             mspFcCommandName(MSP2_COMMON_SETTING_INFO));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_MIXER",
                             mspFcCommandName(MSP2_INAV_MIXER));
    TEST_ASSERT_EQUAL_STRING("MSP2_PID", mspFcCommandName(0x2030));
    TEST_ASSERT_EQUAL_STRING("MSP2_SET_PID", mspFcCommandName(0x2031));
    TEST_ASSERT_EQUAL_STRING("MSP_RSSI_CONFIG", mspFcCommandName(50));
    TEST_ASSERT_EQUAL_STRING("MSP_SET_RSSI_CONFIG", mspFcCommandName(51));
    TEST_ASSERT_EQUAL_STRING("MSP_RX_MAP", mspFcCommandName(64));
    TEST_ASSERT_EQUAL_STRING("MSP_SET_RX_MAP", mspFcCommandName(65));
    TEST_ASSERT_EQUAL_STRING("MSP_FAILSAFE_CONFIG", mspFcCommandName(75));
    TEST_ASSERT_EQUAL_STRING("MSP_SET_FAILSAFE_CONFIG", mspFcCommandName(76));
    TEST_ASSERT_NULL(mspFcCommandName(999));
}

static void test_no_candidate_or_soft_pwm_msp_commands(void)
{
    uint16_t count = mspFcCommandCount();

    TEST_ASSERT_TRUE(count > 0);
    for (uint16_t i = 0; i < count; ++i) {
        const char *name = mspFcCommandName(mspFcCommandIdAt(i));

        TEST_ASSERT_NOT_NULL(name);
        TEST_ASSERT_NULL(strstr(name, "CANDIDATE"));
        TEST_ASSERT_NULL(strstr(name, "UNASSIGNED"));
        TEST_ASSERT_NULL(strstr(name, "SOFT"));
    }
}

static void test_feature_config_mask(void)
{
    /* FEATURE_LOCAL_DEFAULT: OSD(29), PWM_OUTPUT_ENABLE(28), LED_STRIP(16),
     * CURRENT_METER(11), TELEMETRY(10), VBAT(6). */
    const uint8_t expected[] = {0x40, 0x0C, 0x01, 0x30};

    expectReply(MSP_FC_FEATURE, expected, (int)sizeof(expected));
}

static void test_led_feature_bit_follows_parameter(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = MSP_FC_FEATURE;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(4, replyLen);
    /* Byte 2 is bits 16..23 of the little-endian mask. */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[2] & 0x01);

    TEST_ASSERT_TRUE(featureApplyMask(FEATURE_LOCAL_DEFAULT & ~FEATURE_LED_STRIP));
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[2] & 0x01);
}

static void test_set_feature_clear_then_set(void)
{
    uint8_t payload[4] = {0};
    uint8_t reply[8];
    int32_t value = -1;

    /* Bit 16 (LED_STRIP) present: only the mask-representable parameter turns
     * on; the two CLI-only extensions have no iNav bit and must survive. */
    TEST_ASSERT_TRUE(paramSet("feature_beeper", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    payload[2] = 0x01;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_FEATURE, payload, 4, reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("feature_beeper", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    /* A mask without the bit proves clear-then-set, not incremental. */
    payload[2] = 0x00;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_FEATURE, payload, 4, reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    /* An unknown bit is reported and discarded without failing the request. */
    payload[0] = 0x01;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_FEATURE, payload, 4, reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_FEATURE, payload, 1, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_FEATURE, payload, 3, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_STRING("MSP_SET_FEATURE", mspFcCommandName(37));
}

static int ledRead(uint16_t cmd, uint8_t *reply, int capacity)
{
    mspPacket_t request;
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, capacity, &replyLen));
    return replyLen;
}

static void test_led_colors_default_palette(void)
{
    /* MSP_LED_COLORS (46): 16 x {h u16, s u8, v u8}.  The first 14 entries are
     * iNav's hsv[] table (io/ledstrip.c:81-97); the last two stay zero. */
    uint8_t reply[80];

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(64, ledRead(46, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[6]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[7]);
    TEST_ASSERT_EQUAL_HEX8(0x4A, reply[52]); /* 330 low byte, DEEP_PINK */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[53]);
    for (int i = 56; i < 64; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[64]);
}

static void test_led_strip_config_default_is_512_zero_bytes(void)
{
    /* MSP_LED_STRIP_CONFIG (48): 128 legacy uint32 configs, all zero. */
    mspPacket_t request;
    uint8_t reply[520];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 48;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(512, replyLen);
    for (int i = 0; i < 512; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[512]);
}

static void test_led_strip_modecolor_default_table(void)
{
    static const uint8_t expected[LED_CONFIG_MODE_COUNT]
                                [LED_CONFIG_DIRECTION_COUNT] = {
        {1, 11, 2, 13, 10, 3}, {5, 11, 3, 13, 10, 3},
        {10, 11, 4, 13, 10, 3}, {8, 11, 4, 13, 10, 3},
        {7, 11, 3, 13, 10, 3}, {9, 11, 2, 13, 10, 3},
    };
    static const uint8_t special[LED_CONFIG_SPECIAL_COLOR_COUNT] = {
        6, 10, 1, 0, 0, 2, 3, 6, 1,
    };
    uint8_t reply[160];

    TEST_ASSERT_EQUAL_INT(135, ledRead(127, reply, (int)sizeof(reply)));
    for (uint8_t mode = 0; mode < LED_CONFIG_MODE_COUNT; mode++) {
        for (uint8_t dir = 0; dir < LED_CONFIG_DIRECTION_COUNT; dir++) {
            size_t offset = ((size_t)mode * LED_CONFIG_DIRECTION_COUNT + dir) * 3;

            TEST_ASSERT_EQUAL_HEX8(mode, reply[offset]);
            TEST_ASSERT_EQUAL_HEX8(dir, reply[offset + 1]);
            TEST_ASSERT_EQUAL_HEX8(expected[mode][dir], reply[offset + 2]);
        }
    }
    for (uint8_t i = 0; i < LED_CONFIG_SPECIAL_COLOR_COUNT; i++) {
        size_t offset = (LED_CONFIG_MODE_COUNT * LED_CONFIG_DIRECTION_COUNT +
                         i) * 3;

        TEST_ASSERT_EQUAL_HEX8(LED_CONFIG_SPECIAL_MODE, reply[offset]);
        TEST_ASSERT_EQUAL_HEX8(i, reply[offset + 1]);
        TEST_ASSERT_EQUAL_HEX8(special[i], reply[offset + 2]);
    }
}

static void test_led_colors_round_trip(void)
{
    mspPacket_t request;
    uint8_t reply[80];
    uint8_t expected[64];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 47;
    request.dataSize = sizeof(expected);
    for (uint8_t i = 0; i < LED_CONFIG_COLOR_COUNT; i++) {
        expected[i * 4] = (uint8_t)(i * 100);
        expected[i * 4 + 1] = (uint8_t)((i * 100) >> 8);
        expected[i * 4 + 2] = (uint8_t)(i * 7);
        expected[i * 4 + 3] = (uint8_t)(255 - i);
    }
    memcpy(request.payload, expected, sizeof(expected));

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(64, ledRead(46, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 64);
}

static void test_led_colors_set_rejects_other_lengths(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 47;

    request.dataSize = 63;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    request.dataSize = 65;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_led_strip_config_legacy_round_trip(void)
{
    const uint32_t legacy = 0x12u | (0x03u << 8) | (0x2Au << 12) |
                            (0x0Du << 18) | (0x2Bu << 22) | (0x09u << 28);
    const uint8_t expectedEx[5] = {0x12, 0x03, 0x2A, 0xBD, 0x26};
    mspPacket_t request;
    uint8_t reply[700];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 49;
    request.dataSize = 5;
    request.payload[0] = 7;
    request.payload[1] = (uint8_t)legacy;
    request.payload[2] = (uint8_t)(legacy >> 8);
    request.payload[3] = (uint8_t)(legacy >> 16);
    request.payload[4] = (uint8_t)(legacy >> 24);
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_EQUAL_INT(512, ledRead(48, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)&(uint32_t){legacy},
                                 &reply[7 * 4], 4);

    TEST_ASSERT_EQUAL_INT(640, ledRead(0x2048, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expectedEx, &reply[7 * 5], 5);
}

static void test_led_strip_config_ex_round_trip(void)
{
    const uint8_t config[5] = {0x7F, 0x0A, 0x05, 0xF3, 0x8A};
    const uint32_t expectedLegacy = 0x7Fu | (0x0Au << 8) | (0x05u << 12) |
                                    (0x03u << 18) | (0x2Fu << 22) |
                                    (0x02u << 28);
    mspPacket_t request;
    uint8_t reply[700];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 0x2049;
    request.dataSize = 6;
    request.payload[0] = 127;
    memcpy(&request.payload[1], config, sizeof(config));
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_EQUAL_INT(640, ledRead(0x2048, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(config, &reply[127 * 5], 5);

    TEST_ASSERT_EQUAL_INT(512, ledRead(48, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)&expectedLegacy,
                                 &reply[127 * 4], 4);
}

static void test_led_strip_config_ex_default_is_640_zero_bytes(void)
{
    mspPacket_t request;
    uint8_t reply[700];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x2048;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(640, replyLen);
    for (int i = 0; i < 640; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[640]);
}

static void test_led_strip_config_set_rejects_bad_frame(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 49;

    request.dataSize = 5;
    request.payload[0] = 128;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 0;
    request.dataSize = 4;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    request.dataSize = 6;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_led_strip_modecolor_round_trip(void)
{
    mspPacket_t request;
    uint8_t reply[160];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 221;
    request.dataSize = 3;

    request.payload[0] = 0;
    request.payload[1] = 0;
    request.payload[2] = 7;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));

    request.payload[0] = 5;
    request.payload[1] = 5;
    request.payload[2] = 15;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));

    request.payload[0] = LED_CONFIG_SPECIAL_MODE;
    request.payload[1] = 8;
    request.payload[2] = 14;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));

    TEST_ASSERT_EQUAL_INT(135, ledRead(127, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(7, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(15, reply[(5 * 6 + 5) * 3 + 2]);
    TEST_ASSERT_EQUAL_HEX8(14, reply[(6 * 6 + 8) * 3 + 2]);
}

static void test_led_strip_modecolor_set_rejects_invalid(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 221;

    request.dataSize = 2;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    request.dataSize = 4;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.dataSize = 3;
    request.payload[0] = 0;
    request.payload[1] = 0;
    request.payload[2] = 16;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 7;
    request.payload[2] = 0;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 0;
    request.payload[1] = 6;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 6;
    request.payload[1] = 9;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_led_strip_length_derives_from_config(void)
{
    ledConfig_t config;
    int32_t value = 0;

    /* iNav updateLedCount(): the strip ends at the first all-zero entry. */
    memset(&config, 0, sizeof(config));
    config.function = 1;
    for (uint16_t i = 0; i < 8; i++) {
        TEST_ASSERT_TRUE(ledConfigSet(i, &config));
    }
    TEST_ASSERT_EQUAL_UINT16(8, ledConfigStripLength());
    TEST_ASSERT_TRUE(paramGet("ledstrip_length", &value));
    TEST_ASSERT_EQUAL_INT32(8, value);

    memset(&config, 0, sizeof(config));
    TEST_ASSERT_TRUE(ledConfigSet(5, &config));
    TEST_ASSERT_EQUAL_UINT16(5, ledConfigStripLength());

    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(false));
    TEST_ASSERT_FALSE(ledConfigFeatureEnabled());
    TEST_ASSERT_TRUE(ledConfigSetFeatureEnabled(true));
    TEST_ASSERT_TRUE(ledConfigFeatureEnabled());
}

static void test_led_strip_config_ex_set_rejects_malformed(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = 0x2049;

    request.dataSize = 6;
    request.payload[0] = 128;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));

    request.payload[0] = 0;
    request.dataSize = 5;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    request.dataSize = 7;
    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
}

static void test_status_ex_payload(void)
{
    /* 2 + 2 + 2 + 4 + 1 + 2 + 2 + 1 = 16 bytes, fc_msp.c:428-449. */
    const uint8_t expected[] = {
        0xA0, 0x0F,             /* cycle time 4000 us */
        0x00, 0x00,             /* I2C error count */
        0x01, 0x00,             /* sensor status: accelerometer */
        0x01, 0x00, 0x00, 0x00, /* box mode flags: ARM */
        0x01,                   /* config profile 1 */
        0x00, 0x00,             /* average system load */
        0x04, 0x00,             /* arming flags: ARMED (1 << 2) */
        0x00                    /* accelerometer calibration axis flags */
    };

    s_imuAvailable = true;
    s_cycleTimeUs = 4000;
    systemConfig.current_profile_index = 1;
    s_statusFlags = MSP_FC_FLAG_ARM;
    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;
    expectReply(MSP_FC_STATUS_EX, expected, (int)sizeof(expected));
}

/* MSP_STATUS_EX offset 11 carries averageSystemLoadPercent (iNav 8.0
 * fc_msp.c:435); the payload size and every other offset are unchanged. */
static void test_status_ex_reports_average_load(void)
{
    const uint8_t expected[] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00, 0x00
    };

    s_loadPercent = 42U;
    expectReply(MSP_FC_STATUS_EX, expected, (int)sizeof(expected));
}

static void test_status_ex_disarmed(void)
{
    const uint8_t expected[] = {
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
    };

    expectReply(MSP_FC_STATUS_EX, expected, (int)sizeof(expected));
}

static void test_servo_configurations_payload(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = MSP_FC_SERVO_CONFIGURATIONS;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    /* Always MAX_SUPPORTED_SERVOS (16) entries x 14 bytes = 224, whatever the
     * board's PWM pin count is. */
    TEST_ASSERT_EQUAL_INT(MAX_SUPPORTED_SERVOS * 14, replyLen);
    TEST_ASSERT_EQUAL_INT(224, replyLen);

    /* Every slot is the factory servoParams entry {1000, 2000, 1500, 100}:
     * min, max, middle, rate, 0, 0, 255 (legacy forwardFromChannel), 0 u32. */
    const uint8_t expected[] = {
        0xE8, 0x03, 0xD0, 0x07, 0xDC, 0x05, 0x64, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00
    };

    for (uint8_t slot = 0; slot < MAX_SUPPORTED_SERVOS; slot++) {
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, &reply[slot * 14],
                                     sizeof(expected));
    }

    TEST_ASSERT_EQUAL_UINT8(0xFF, reply[9]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[replyLen]);
}

static void test_servo_configurations_always_sixteen_slots(void)
{
    uint8_t request[15] = {0};
    uint8_t reply[512];

    request[1] = 0x00;              /* min 1000 */
    request[3] = 0xD0;              /* max 2000 */
    request[4] = 0x07;
    request[5] = 0xDC;              /* middle 1500 */
    request[6] = 0x05;
    request[7] = 100;

    /* The last logical servo is writable ... */
    request[0] = MAX_SUPPORTED_SERVOS - 1;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                        sizeof(request), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT16(0, servoParams[MAX_SUPPORTED_SERVOS - 1].min);

    /* ... and one past it is not, whether it is a spare pin or a rule slot. */
    request[0] = MAX_SUPPORTED_SERVOS;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply,
                                         sizeof(reply)));
    request[0] = 20;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply,
                                         sizeof(reply)));
}

static void test_set_servo_configuration_writes_servo_params(void)
{
    uint8_t request[15] = {0};
    uint8_t reply[512];

    request[0] = 0;                 /* servo index */
    request[1] = 0x4C;              /* min 1100 */
    request[2] = 0x04;
    request[3] = 0x6C;              /* max 1900 */
    request[4] = 0x07;
    request[5] = 0xDC;              /* middle 1500 */
    request[6] = 0x05;
    request[7] = 0xFF;              /* rate -1 */
    request[8] = 0;
    request[9] = 0;
    request[10] = 255;
    request[11] = 0;                /* ignored u32 */
    request[12] = 0;
    request[13] = 0;
    request[14] = 0;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                        sizeof(request), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT16(1100, servoParams[0].min);
    TEST_ASSERT_EQUAL_INT16(1900, servoParams[0].max);
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT8(-1, servoParams[0].rate);

    /* Reading the same slot back must round-trip the same 14 bytes. */
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(MAX_SUPPORTED_SERVOS * 14,
                          runRequest(MSP_FC_SERVO_CONFIGURATIONS, NULL, 0,
                                     reply, sizeof(reply)));
    const uint8_t channel0[] = {
        0x4C, 0x04, 0x6C, 0x07, 0xDC, 0x05, 0xFF, 0x00,
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00
    };

    TEST_ASSERT_EQUAL_HEX8_ARRAY(channel0, reply, sizeof(channel0));
}

static void test_set_servo_configuration_rejects_bad_frames(void)
{
    uint8_t request[15] = {0};
    uint8_t reply[512];

    /* min 0, max 2000, middle 1500: a valid frame used as the baseline. */
    request[1] = 0x00;
    request[3] = 0xD0;
    request[4] = 0x07;
    request[5] = 0xDC;
    request[6] = 0x05;
    request[7] = 100;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                        sizeof(request), reply, sizeof(reply)));

    /* Wrong length: the frame is exactly slot + 14 bytes. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request) - 1, reply,
                                         sizeof(reply)));

    /* Servo index outside the 16 logical slots. */
    request[0] = MAX_SUPPORTED_SERVOS;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* Empty travel: max == middle. */
    request[0] = 0;
    request[3] = 0xDC;
    request[4] = 0x05;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* Travel wider than the PWM range can express. */
    request[3] = 0xFF;
    request[4] = 0xFF;
    request[5] = 0x00;
    request[6] = 0x00;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_SERVO_CONFIGURATION, request,
                                         sizeof(request), reply, sizeof(reply)));

    /* The rejected writes must not have changed the first slot. */
    TEST_ASSERT_EQUAL_INT16(0, servoParams[0].min);
    TEST_ASSERT_EQUAL_INT16(2000, servoParams[0].max);
    TEST_ASSERT_EQUAL_INT16(1500, servoParams[0].middle);
    TEST_ASSERT_EQUAL_INT8(100, servoParams[0].rate);
}

static void test_set_mixer_accepts_fixed_wing_index(void)
{
    uint8_t request = 24; /* MIXER_CUSTOM_AIRPLANE, fixed wing */
    uint8_t reply[8];

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_MIXER, &request, 1, reply,
                                        sizeof(reply)));
}

static void test_set_mixer_ignores_value(void)
{
    uint8_t request = 3; /* iNav reads and ignores this byte */
    uint8_t reply[8];

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_MIXER, &request, 1, reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_MIXER, &request, 0, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_MIXER, &request, 4, reply,
                                         sizeof(reply)));
}

static void test_msp2_inav_mixer_payload(void)
{
    /* fc_msp.c:1493: u8,u8,u8,u8,u8,u16,u8,u8 = 9 bytes. */
    const uint8_t expected[] = {
        0x00, /* motorDirectionInverted */
        0x00,
        0x00, /* motorstopOnLow */
        0x01, /* PLATFORM_AIRPLANE, flight/mixer.h:39 */
        0x00, /* hasFlaps */
        0x18, 0x00, /* appliedMixerPreset 24 (fixed wing) */
        0x0C, /* MAX_SUPPORTED_MOTORS: rule capacity, not wired outputs */
        0x10  /* MAX_SUPPORTED_SERVOS: the logical 16, not the PWM count */
    };

    systemConfig.current_mixer_profile_index = 0;
    mixerProfiles[0].mixer_config.platformType = 1;
    mixerProfiles[0].mixer_config.motorDirectionInverted = 0;
    mixerProfiles[0].mixer_config.appliedMixerPreset = 24;
    mixerProfiles[0].mixer_config.hasFlaps = 0;

    TEST_ASSERT_EQUAL_UINT8(MAX_SUPPORTED_MOTORS, expected[7]);
    TEST_ASSERT_EQUAL_UINT8(MAX_SUPPORTED_SERVOS, expected[8]);
    TEST_ASSERT_EQUAL_UINT8(MAX_SUPPORTED_SERVOS, mspFcServoCount());
    expectReply(MSP2_INAV_MIXER, expected, (int)sizeof(expected));
}

static void test_msp2_inav_mixer_logical_servo_count(void)
{
    /* Every target reports MAX_SUPPORTED_SERVOS (16); the PWM pin count no
     * longer shrinks the payload. */
    const uint8_t expected16[] = {0x00, 0x00, 0x00, 0x01, 0x00,
                                  0x18, 0x00, 0x0C, 0x10};
    uint8_t reply[16];

    systemConfig.current_mixer_profile_index = 0;
    mixerProfiles[0].mixer_config.platformType = 1;
    mixerProfiles[0].mixer_config.motorDirectionInverted = 0;
    mixerProfiles[0].mixer_config.appliedMixerPreset = 24;
    mixerProfiles[0].mixer_config.hasFlaps = 0;
    memset(reply, 0xAA, sizeof(reply));
    mspFcWriteInavMixer(reply);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected16, reply, sizeof(expected16));
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[sizeof(expected16)]);
}

#define SERVO_MIX_RULE_SIZE 6
#define SERVO_MIX_PROFILE_SIZE (MAX_SERVO_RULES * SERVO_MIX_RULE_SIZE)
#define SERVO_MIX_DUMP_SIZE \
    (SERVO_MIX_PROFILE_SIZE * MAX_MIXER_PROFILE_COUNT)

/* Every rule slot whose conditionId is -1 reads back as wire 0xFF. */
static void expectAllRulesAlways(uint8_t *buf)
{
    for (size_t i = 0; i < SERVO_MIX_DUMP_SIZE; i += SERVO_MIX_RULE_SIZE) {
        buf[i + 5] = 0xFF;
    }
}

static void snapshotMixerRules(servoMixer_t *out)
{
    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        TEST_ASSERT_TRUE(servoMixerGet(i, &out[i]));
    }
}

static void assertMixerRulesUnchanged(const servoMixer_t *before)
{
    servoMixer_t after[MAX_SERVO_RULES];

    snapshotMixerRules(after);
    TEST_ASSERT_EQUAL_MEMORY(before, after, sizeof(after));
}

/*
 * 0x2020 dump: active profile first, then the next profile index.  Both
 * factory profiles are empty and both segments always carry all 32 rule slots.
 */
static void test_inav_servo_mixer_default_payload(void)
{
    uint8_t expected[SERVO_MIX_DUMP_SIZE];

    memset(expected, 0, sizeof(expected));
    expectAllRulesAlways(expected);

    TEST_ASSERT_EQUAL(SERVO_MIX_DUMP_SIZE, 384);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_mixer_profile_index);
    expectReply(MSP2_INAV_SERVO_MIXER, expected, (int)sizeof(expected));
}

static void test_inav_servo_mixer_dump_active_profile_first(void)
{
    uint8_t expected[SERVO_MIX_DUMP_SIZE];

    /* Both profiles are empty; the two segments are still independent. */
    systemConfig.current_mixer_profile_index = 1;
    memset(expected, 0, sizeof(expected));
    expectAllRulesAlways(expected);

    expectReply(MSP2_INAV_SERVO_MIXER, expected, (int)sizeof(expected));
    systemConfig.current_mixer_profile_index = 0;
}

static void test_inav_set_servo_mixer_round_trip(void)
{
    const uint8_t rule0[] = {0, 0, 2, 0x6A, 0xFF, 42, 3};
    const uint8_t rule1[] = {1, 3, 0, 0x64, 0x00, 255, 0xFF};
    uint8_t reply[512];
    servoMixer_t rule;
    int replyLen;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SERVO_MIXER, rule0,
                                        sizeof(rule0), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SERVO_MIXER, rule1,
                                        sizeof(rule1), reply, sizeof(reply)));

    /* entry[0] is targetChannel; the rule index is the frame position. */
    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(0, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(INPUT_STABILIZED_YAW, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(-150, rule.rate);
    TEST_ASSERT_EQUAL_UINT8(42, rule.speed);
    TEST_ASSERT_EQUAL_INT8(3, rule.conditionId);

    TEST_ASSERT_TRUE(servoMixerGet(1, &rule));
    TEST_ASSERT_EQUAL_UINT8(3, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(INPUT_STABILIZED_ROLL, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(100, rule.rate);
    TEST_ASSERT_EQUAL_UINT8(255, rule.speed);
    TEST_ASSERT_EQUAL_INT8(-1, rule.conditionId);

    const uint8_t head[] = {
        0, 2, 0x6A, 0xFF, 42, 3,
        3, 0, 0x64, 0x00, 255, 0xFF
    };
    uint8_t expected[SERVO_MIX_DUMP_SIZE];

    memset(expected, 0, sizeof(expected));
    expectAllRulesAlways(expected);
    memcpy(expected, head, sizeof(head));

    memset(reply, 0xAA, sizeof(reply));
    replyLen = runRequest(MSP2_INAV_SERVO_MIXER, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(SERVO_MIX_DUMP_SIZE, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (size_t)replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[replyLen]);
}

/*
 * Regression: 0x2021 wire 0 names logic condition 0 and 0xFF is the "always
 * true" sentinel (-1 internally).  Conflating the two would either bind an
 * always-true rule to a condition that is disabled by default, or turn wire 0
 * into "always" and silently drop the condition.
 */
static void test_inav_set_servo_mixer_condition_wire_mapping(void)
{
    const uint8_t rule0[] = {0, 0, INPUT_STABILIZED_ROLL, 0x64, 0x00, 0, 0x00};
    const uint8_t rule1[] = {1, 1, INPUT_STABILIZED_ROLL, 0x64, 0x00, 0, 0xFF};
    uint8_t reply[512];
    servoMixer_t rule;
    logicCondition_t lc;
    int replyLen;

    /* Precondition: condition 0 really is false on a default device. */
    TEST_ASSERT_TRUE(logicConditionsGet(0, &lc));
    TEST_ASSERT_EQUAL_UINT8(0, lc.enabled);
    TEST_ASSERT_FALSE(servoConditionAllows(0));
    TEST_ASSERT_TRUE(servoConditionAllows(-1));

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SERVO_MIXER, rule0,
                                        sizeof(rule0), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SERVO_MIXER, rule1,
                                        sizeof(rule1), reply, sizeof(reply)));

    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(0, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(INPUT_STABILIZED_ROLL, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(100, rule.rate);
    TEST_ASSERT_EQUAL_INT8(0, rule.conditionId);
    TEST_ASSERT_FALSE(servoConditionAllows(rule.conditionId));

    TEST_ASSERT_TRUE(servoMixerGet(1, &rule));
    TEST_ASSERT_EQUAL_INT8(-1, rule.conditionId);
    TEST_ASSERT_TRUE(servoConditionAllows(rule.conditionId));

    /* Read-back emits the wire index for a bound condition and 0xFF for -1. */
    memset(reply, 0xAA, sizeof(reply));
    replyLen = runRequest(MSP2_INAV_SERVO_MIXER, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(SERVO_MIX_DUMP_SIZE, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0x64, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[5]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[SERVO_MIX_RULE_SIZE + 5]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[2 * SERVO_MIX_RULE_SIZE + 5]);
}

static void test_inav_set_servo_mixer_rejects_invalid(void)
{
    uint8_t reply[64];
    servoMixer_t before[MAX_SERVO_RULES];
    const uint8_t wrongLength[] = {0, 0, 0x64, 0x00, 0};
    const uint8_t badTarget[] = {0, 16, 0, 0x64, 0x00, 0, 0};
    const uint8_t badInput[] = {0, 0, 39, 0x64, 0x00, 0, 0};
    const uint8_t conditionTooHigh[] = {0, 0, 0, 0x64, 0x00, 0, 64};
    const uint8_t conditionMinus2[] = {0, 0, 0, 0x64, 0x00, 0, 0xFE};
    const uint8_t conditionMin128[] = {0, 0, 0, 0x64, 0x00, 0, 0x80};
    const uint8_t oversizedRate[] = {0, 0, 0, 0xE9, 0x03, 0, 0};
    const uint8_t underSizedRate[] = {0, 0, 0, 0x17, 0xFC, 0, 0};
    const uint8_t indexTooHigh[] = {MAX_SERVO_RULES, 0, 0, 0x64, 0x00, 0, 0};

    snapshotMixerRules(before);

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, wrongLength,
                                         sizeof(wrongLength), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, badTarget,
                                         sizeof(badTarget), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, badInput,
                                         sizeof(badInput), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER,
                                         conditionTooHigh,
                                         sizeof(conditionTooHigh), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER,
                                         conditionMinus2,
                                         sizeof(conditionMinus2), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER,
                                         conditionMin128,
                                         sizeof(conditionMin128), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, oversizedRate,
                                         sizeof(oversizedRate), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, underSizedRate,
                                         sizeof(underSizedRate), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, NULL, 0,
                                         reply, sizeof(reply)));

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SERVO_MIXER, indexTooHigh,
                                         sizeof(indexTooHigh), reply,
                                         sizeof(reply)));
    assertMixerRulesUnchanged(before);
}

/*
 * MSP2_INAV_SELECT_MIXER_PROFILE (0x2080) writes
 * systemConfig.current_mixer_profile_index and persists the systemConfig PG
 * block through mspFcSaveConfig().  Every mixer consumer resolves its rule
 * table through that index, so the assertion below is made on the rule set
 * mixerApply() loads (mixerLoadTable/servoMixerGet() for mixerActiveRules()),
 * not on the raw index.
 */
static void test_select_mixer_profile_switches_apply_path(void)
{
    const uint8_t selectProfile1[] = {1};
    const uint8_t selectProfile0[] = {0};
    uint8_t reply[512];
    servoMixer_t rule;
    int dumpLen;

    /* The factory table is empty; profile 1 carries one distinguishable rule. */
    mixerProfiles[1].ServoMixers[0].targetChannel = 6;
    mixerProfiles[1].ServoMixers[0].inputSource = INPUT_STABILIZED_PITCH;
    mixerProfiles[1].ServoMixers[0].rate = -250;

    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(0, rule.targetChannel);
    TEST_ASSERT_EQUAL_INT16(0, rule.rate);

    TEST_ASSERT_EQUAL_INT(0,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE,
                                     selectProfile1, sizeof(selectProfile1),
                                     reply, sizeof(reply)));
    /* The persistence hook is the firmware's storageSave() entry point. */
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);

    /* Config view shows the selected profile; the active snapshot stays old
     * until a reboot/snapshot capture. */
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(6, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(INPUT_STABILIZED_PITCH, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(-250, rule.rate);
    TEST_ASSERT_EQUAL_INT(0, s_loadCustomServoMixerCalls);
    TEST_ASSERT_EQUAL_INT(0, s_mixerUpdateStateFlagsCalls);

    /* The 0x2020 dump confirms the select at the wire level: the chosen
     * profile is the first segment, the other profile the second. */
    dumpLen = runRequest(MSP2_INAV_SERVO_MIXER, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(SERVO_MIX_DUMP_SIZE, dumpLen);
    TEST_ASSERT_EQUAL_HEX8(6, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(INPUT_STABILIZED_PITCH, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0x06, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[5]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[SERVO_MIX_PROFILE_SIZE]);
    TEST_ASSERT_EQUAL_HEX8(INPUT_STABILIZED_ROLL,
                           reply[SERVO_MIX_PROFILE_SIZE + 1]);

    mixerBootSnapshotCapture();
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());

    /* Switching back leaves profile 1 intact: the tables are independent. */
    TEST_ASSERT_EQUAL_INT(0,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE,
                                     selectProfile0, sizeof(selectProfile0),
                                     reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(0, rule.targetChannel);
    TEST_ASSERT_EQUAL_INT16(0, rule.rate);
    TEST_ASSERT_EQUAL_UINT8(6, mixerProfiles[1].ServoMixers[0].targetChannel);
    TEST_ASSERT_EQUAL_INT16(-250, mixerProfiles[1].ServoMixers[0].rate);
    mixerBootSnapshotCapture();
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
}

static void test_select_mixer_profile_rejects_bad_request(void)
{
    const uint8_t twoBytes[] = {1, 0};
    const uint8_t outOfRange[] = {MAX_MIXER_PROFILE_COUNT};
    uint8_t reply[16];

    TEST_ASSERT_EQUAL_INT(-1,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE, NULL, 0,
                                     reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE, twoBytes,
                                     sizeof(twoBytes), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE,
                                     outOfRange, sizeof(outOfRange), reply,
                                     sizeof(reply)));

    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);
}

static void test_select_mixer_profile_accepts_while_armed(void)
{
    const uint8_t selectProfile1[] = {1};
    uint8_t reply[16];

    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;
    TEST_ASSERT_EQUAL_INT(0,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE,
                                     selectProfile1, sizeof(selectProfile1),
                                     reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);

    /* A different arming flag is not "armed". */
    s_armingFlags = MSP_FC_ARMING_DISABLED_BOXFAILSAFE;
    TEST_ASSERT_EQUAL_INT(0,
                          runRequest(MSP2_INAV_SELECT_MIXER_PROFILE,
                                     selectProfile1, sizeof(selectProfile1),
                                     reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_mixer_profile_index);
}

static void test_inav_set_mixer_accepts_only_custom_airplane(void)
{
    /* payload[8] must equal MSP_FC_SERVO_COUNT, i.e. MAX_SUPPORTED_SERVOS. */
    uint8_t request[9] = {1, 0, 0, 1, 0, 24, 0, 0, MAX_SUPPORTED_SERVOS};
    uint8_t reply[16];
    servoMixer_t before[MAX_SERVO_RULES];
    int32_t param = 0;

    systemConfig.current_mixer_profile_index = 0;
    mixerProfiles[0].mixer_config.platformType = 1;
    mixerProfiles[0].mixer_config.motorDirectionInverted = 0;
    mixerProfiles[0].mixer_config.appliedMixerPreset = 24;
    snapshotMixerRules(before);

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, request,
                                        sizeof(request), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT8(1, mixerProfiles[0].mixer_config.motorDirectionInverted);
    TEST_ASSERT_TRUE(paramGet("motor_direction_inverted", &param));
    TEST_ASSERT_EQUAL_INT32(1, param);

    request[2] = 1;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, request,
                                        sizeof(request), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.motorstopOnLow);
    request[2] = 0;

    request[3] = 0;                 /* iNav writes platformType as sent */
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, request,
                                        sizeof(request), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].mixer_config.platformType);
    request[3] = 1;

    /* iNav 8.0 writes appliedMixerPreset and ignores the two counts. */
    request[5] = 23;
    request[7] = 1;
    request[8] = 9;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, request,
                                        sizeof(request), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT16(23, mixerProfiles[0].mixer_config.appliedMixerPreset);
    request[5] = 24;
    request[7] = 0;
    request[8] = MAX_SUPPORTED_SERVOS;

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_MIXER, request,
                                         sizeof(request) - 1, reply,
                                         sizeof(reply)));

    assertMixerRulesUnchanged(before);
}

static void test_common_motor_mixer_round_trip(void)
{
    uint8_t reply[256];
    uint8_t motorRule[9] = {0};

    /* 12 motors * 4 axes * u16, twice (iNav fc_msp.c:599-614).  The second
     * segment describes the next motor profile, which this firmware does not
     * implement, so every coefficient must carry the neutral wire value 2000
     * rather than a zero byte (zero decodes to -2.0). */
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(192,
                          runRequest(MSP2_COMMON_MOTOR_MIXER, NULL, 0, reply,
                                     sizeof(reply)));
    for (size_t i = 96; i < 192; i += 2) {
        TEST_ASSERT_EQUAL_HEX16(2000, (uint16_t)(reply[i] | (reply[i + 1] << 8)));
    }
    /* A zero Q16.16 coefficient encodes to iNav's neutral 2000. */
    TEST_ASSERT_EQUAL_HEX16(2000, (uint16_t)(reply[0] | (reply[1] << 8)));

    /* One motor per request: u8 index + 4 * u16, mmix 1500 -> wire 3500. */
    motorRule[0] = 0;
    putWireU16(&motorRule[1], 3500);
    putWireU16(&motorRule[3], 2500);
    putWireU16(&motorRule[5], 3000);
    putWireU16(&motorRule[7], 2000);
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule,
                                        sizeof(motorRule), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT32(98304, motorProfile.mixer[0].throttle);
    TEST_ASSERT_EQUAL_INT32((2500 - 2000) * 65536 / 1000,
                            motorProfile.mixer[0].roll);
    TEST_ASSERT_EQUAL_INT32((3000 - 2000) * 65536 / 1000,
                            motorProfile.mixer[0].pitch);
    TEST_ASSERT_EQUAL_INT32(0, motorProfile.mixer[0].yaw);

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(192,
                          runRequest(MSP2_COMMON_MOTOR_MIXER, NULL, 0, reply,
                                     sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX16(3500, (uint16_t)(reply[0] | (reply[1] << 8)));
    TEST_ASSERT_EQUAL_HEX16(2500, (uint16_t)(reply[2] | (reply[3] << 8)));

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_MOTOR_MIXER, NULL, 0,
                                         reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule,
                                         8, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule,
                                         10, reply, sizeof(reply)));
    motorRule[0] = MAX_SUPPORTED_MOTORS;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule,
                                         sizeof(motorRule), reply,
                                         sizeof(reply)));
}

/* MSP2_INAV_STATUS offset 6 is averageSystemLoadPercent (fc_msp.c:452,472);
 * the 22-byte payload and offsets 8..21 stay untouched. */
static void test_inav_status_reports_average_load(void)
{
    uint8_t reply[32];

    s_loadPercent = 42U;
    TEST_ASSERT_EQUAL_INT(22,
                          runRequest(MSP2_INAV_STATUS, NULL, 0, reply,
                                     sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(42U, reply[6]);
    TEST_ASSERT_EQUAL_UINT8(0U, reply[7]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[8]);
}

static void test_inav_status_profile_byte_is_zero(void)
{
    uint8_t reply[32];

    TEST_ASSERT_EQUAL_INT(22,
                          runRequest(MSP2_INAV_STATUS, NULL, 0, reply,
                                     sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[8]);
}

static void test_setting_info_att_kp_rejected(void)
{
    const uint8_t payload[] = "att_kp";
    uint8_t reply[64];
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("att_kp", &before));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("att_kp", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_setting_info_q16_rejected(void)
{
    const uint8_t payload[] = "fw_turn_assist_yaw_gain";
    uint8_t reply[64];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         sizeof(reply)));
}

static void test_setting_q15_read_write_rejected(void)
{
    const uint8_t read[] = "gyro_bias_x";
    uint8_t payload[sizeof("gyro_bias_x") + 4];
    uint8_t reply[8];
    int32_t before = 0;
    int32_t after = 0;

    TEST_ASSERT_TRUE(paramGet("gyro_bias_x", &before));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, read,
                                         (uint16_t)sizeof(read), reply,
                                         sizeof(reply)));

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "gyro_bias_x", sizeof("gyro_bias_x"));
    putWireU16(&payload[sizeof("gyro_bias_x")], 1234);
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("gyro_bias_x", &after));
    TEST_ASSERT_EQUAL_INT32(before, after);
}

static void test_setting_info_pwm_min_us(void)
{
    const uint8_t payload[] = "pwm_min_us";
    uint8_t reply[64];
    int replyLen;
    int index = findParamIndexByName("pwm_min_us");

    TEST_ASSERT_TRUE(index >= 0);
    replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                          (uint16_t)sizeof(payload), reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(32, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY("pwm_min_us", reply, 11);
    TEST_ASSERT_EQUAL_HEX8(0xD2, reply[11]); /* PG 2002 (pwm, INVENTED) */
    TEST_ASSERT_EQUAL_HEX8(0x07, reply[12]);
    TEST_ASSERT_EQUAL_HEX8(0x04, reply[13]); /* VAR_UINT32 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[14]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[15]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[16]); /* min 0 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[17]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[20]); /* max 65535 */
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[23]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[24]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[25]);
    TEST_ASSERT_EQUAL_HEX8(0xE8, reply[28]); /* value 1000 */
    TEST_ASSERT_EQUAL_HEX8(0x03, reply[29]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[30]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[31]);
}

static void test_setting_info_u8_value_size(void)
{
    const uint8_t payload[] = "led_enable";
    uint8_t reply[64];
    int replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                              (uint16_t)sizeof(payload), reply, sizeof(reply));

    TEST_ASSERT_EQUAL_INT(29, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xD4, reply[11]); /* PG 2004 = status_led */
    TEST_ASSERT_EQUAL_HEX8(0x07, reply[12]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[13]); /* VAR_UINT8 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[16]); /* min 0 */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[20]); /* max 1 */
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[28]); /* value 1 */
}

static void test_setting_info_applied_defaults(void)
{
    /* PG_GENERAL_SETTINGS 1019, U8 0..99, direct mode, no value names. */
    const uint8_t payload[] = "applied_defaults";
    uint8_t expected[] = {
        'a', 'p', 'p', 'l', 'i', 'e', 'd', '_',
        'd', 'e', 'f', 'a', 'u', 'l', 't', 's', 0x00,
        0xFB, 0x03,             /* PG 1019 */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x63, 0x00, 0x00, 0x00, /* max 99 */
        0x00, 0x00,             /* setting index, patched below */
        0x00, 0x00,             /* profile 0, count 0 */
        0x00                    /* value 0 */
    };
    uint8_t reply[64];
    int index = findParamIndexByName("applied_defaults");
    int replyLen;

    TEST_ASSERT_TRUE(index >= 0);
    TEST_ASSERT_EQUAL_PTR(pgRegistryFind(1019),
                          pgRegistryFindByParam("applied_defaults"));
    {
        int inavIndex = paramInavIndexForName("applied_defaults");

        TEST_ASSERT_TRUE(inavIndex >= 0);
        expected[30] = (uint8_t)(inavIndex & 0xFF);
        expected[31] = (uint8_t)((inavIndex >> 8) & 0xFF);
    }
    replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                          (uint16_t)sizeof(payload), reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, (int)sizeof(expected));
}

static void test_setting_read_applied_defaults(void)
{
    const uint8_t payload[] = "applied_defaults";
    const uint8_t expected[] = {0x00};

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_write_applied_defaults_range(void)
{
    uint8_t payload[sizeof("applied_defaults") + 1];
    uint8_t reply[8];
    int32_t value = -1;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "applied_defaults", sizeof("applied_defaults"));
    payload[sizeof("applied_defaults")] = 42;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("applied_defaults", &value));
    TEST_ASSERT_EQUAL_INT32(42, value);

    payload[sizeof("applied_defaults")] = 100;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("applied_defaults", &value));
    TEST_ASSERT_EQUAL_INT32(42, value);

    payload[sizeof("applied_defaults")] = 99;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("applied_defaults", &value));
    TEST_ASSERT_EQUAL_INT32(99, value);
}

static void test_setting_read_u8(void)
{
    const uint8_t payload[] = "led_enable";
    const uint8_t expected[] = {0x01};

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_t8_setting_info_maggain_i16(void)
{
    const uint8_t payload[] = "maggain_x";
    uint8_t reply[64];
    int replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                              (uint16_t)sizeof(payload), reply, sizeof(reply));

    TEST_ASSERT_EQUAL_INT(29, replyLen);
    TEST_ASSERT_EQUAL_STRING("maggain_x", (const char *)reply);
    TEST_ASSERT_EQUAL_HEX8(0x28, reply[10]); /* PG_COMPASS_CONFIG 40 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[11]);
    TEST_ASSERT_EQUAL_HEX8(3, reply[12]); /* VAR_INT16 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[13]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[14]);
    TEST_ASSERT_EQUAL_HEX8(0x01, reply[15]); /* min 1 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[16]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[17]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, reply[19]); /* max 32767 */
    TEST_ASSERT_EQUAL_HEX8(0x7F, reply[20]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(0x95, reply[23]); /* iNav index 149 */
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[24]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[25]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[26]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[27]); /* 1024 */
    TEST_ASSERT_EQUAL_HEX8(0x04, reply[28]);
}

static void test_t8_setting_maggain_read_write_i16(void)
{
    const uint8_t read[] = "maggain_x";
    const uint8_t expectedUnity[] = { 0x00, 0x04 };
    uint8_t payload[sizeof("maggain_x") + 2];
    uint8_t reply[8];
    int32_t value = 0;

    expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                           (uint16_t)sizeof(read), expectedUnity,
                           (int)sizeof(expectedUnity));

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "maggain_x", sizeof("maggain_x"));
    putWireI16(&payload[sizeof("maggain_x")], 2048);
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(2048, value);

    {
        const uint8_t expected[] = { 0x00, 0x08 };

        expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                               (uint16_t)sizeof(read), expected,
                               (int)sizeof(expected));
    }
}

static void test_t8_setting_magzero_read_write_i16(void)
{
    const uint8_t read[] = "magzero_x";
    uint8_t payload[sizeof("magzero_x") + 2];
    uint8_t reply[8];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "magzero_x", sizeof("magzero_x"));
    putWireI16(&payload[sizeof("magzero_x")], -1234);
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);

    {
        const uint8_t expected[] = { 0x2E, 0xFB }; /* -1234 */

        expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                               (uint16_t)sizeof(read), expected,
                               (int)sizeof(expected));
    }
}

static void test_t8_setting_old_mag_names_are_unknown(void)
{
    const uint8_t oldScale[] = "mag_scale_x"; /* historical name check */
    const uint8_t oldOffset[] = "mag_ofs_x"; /* historical name check */
    uint8_t reply[64];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, oldScale,
                                         (uint16_t)sizeof(oldScale), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, oldOffset,
                                         (uint16_t)sizeof(oldOffset), reply,
                                         sizeof(reply)));
}

static void test_setting_info_rejects_unknown_name(void)
{
    const uint8_t payload[] = "no_such_param";
    uint8_t reply[64];

    /* iNav's mspSettingInfoCommand returns MSP_RESULT_ERROR, not a descriptor. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, NULL, 0,
                                         reply, sizeof(reply)));
}

static void test_setting_read_by_name(void)
{
    const uint8_t payload[] = "pwm_min_us";
    const uint8_t expected[] = {0xE8, 0x03, 0x00, 0x00}; /* 1000 */

    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_read_by_index(void)
{
    /* The index form starts with a zero byte and then a uint16 index. */
    const int inavIndex = paramInavIndexForName("applied_defaults");
    uint8_t payload[3];
    const uint8_t expected[] = {0x00};

    TEST_ASSERT_TRUE(inavIndex > 0);
    payload[0] = 0;
    payload[1] = (uint8_t)(inavIndex & 0xFF);
    payload[2] = (uint8_t)((inavIndex >> 8) & 0xFF);
    expectReplyWithPayload(MSP2_COMMON_SETTING, payload,
                           (uint16_t)sizeof(payload), expected,
                           (int)sizeof(expected));
}

static void test_setting_read_rejects_bad_request(void)
{
    const uint8_t unknown[] = "no_such_param";
    const uint8_t badIndex[] = {0x00, 0xFE, 0xFF};
    uint8_t reply[16];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, unknown,
                                         (uint16_t)sizeof(unknown), reply,
                                         sizeof(reply)));
    /* An unmapped index is a not-found key, exactly like an unknown name. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, badIndex,
                                         (uint16_t)sizeof(badIndex), reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING, NULL, 0, reply,
                                         sizeof(reply)));

    {
        uint8_t writePayload[4] = {0x00, 0xFE, 0xFF, 0x01};

        TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING,
                                            writePayload,
                                            (uint16_t)sizeof(writePayload),
                                            reply, sizeof(reply)));
    }
}

static void test_setting_write(void)
{
    uint8_t payload[sizeof("pwm_min_us") + 4];
    uint8_t reply[8];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "pwm_min_us", sizeof("pwm_min_us"));
    putU32Test(&payload[sizeof("pwm_min_us")], 1200);

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1200, value);
}

static void test_setting_write_rejects_out_of_range(void)
{
    uint8_t payload[sizeof("pwm_min_us") + 4];
    uint8_t reply[8];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "pwm_min_us", sizeof("pwm_min_us"));
    putU32Test(&payload[sizeof("pwm_min_us")], 70000u);

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1000, value);

    /* Truncated value. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload) - 1, reply,
                                         sizeof(reply)));
}

static void test_setting_info_lookup_table(void)
{
    /*
     * fc_msp.c:3428-3500: a MODE_LOOKUP setting sends min 0, max valueCount-1,
     * then every NUL-terminated value name before the value itself.
     */
    const uint8_t payload[] = "serialrx_provider";
    static const uint8_t expected[] = {
        's', 'e', 'r', 'i', 'a', 'l', 'r', 'x', '_',
        'p', 'r', 'o', 'v', 'i', 'd', 'e', 'r', 0x00,
        0x18, 0x00,             /* PG 24 = PG_RX_CONFIG */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x40,                   /* MODE_LOOKUP */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x03, 0x00, 0x00, 0x00, /* max 3 (four values) */
        0x00, 0x00,             /* setting index, patched below */
        0x00, 0x00,             /* profile 0, count 0 */
        'C', 'R', 'S', 'F', 0x00,
        'I', 'B', 'U', 'S', 0x00,
        'S', 'B', 'U', 'S', 0x00,
        'J', 'E', 'T', 'I', 'E', 'X', 'B', 'U', 'S', 0x00,
        0x00                    /* value CRSF (0) */
    };
    uint8_t reply[128];
    int index = findParamIndexByName("serialrx_provider");
    int replyLen;

    TEST_ASSERT_TRUE(index >= 0);
    replyLen = runRequest(MSP2_COMMON_SETTING_INFO, payload,
                          (uint16_t)sizeof(payload), reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 31);
    {
        int inavIndex = paramInavIndexForName("serialrx_provider");

        TEST_ASSERT_TRUE(inavIndex >= 0);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(inavIndex & 0xFF), reply[31]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)((inavIndex >> 8) & 0xFF), reply[32]);
    }
    TEST_ASSERT_EQUAL_HEX8_ARRAY(&expected[33], &reply[33],
                                 sizeof(expected) - 33);

    /* The value-name list must not be written past a short reply buffer. */
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SETTING_INFO, payload,
                                         (uint16_t)sizeof(payload), reply,
                                         (int)sizeof(expected) - 1));
}

static void test_setting_write_lookup_round_trip(void)
{
    const paramEnum_t *enums = paramEnumByName("serialrx_provider");
    uint8_t payload[sizeof("serialrx_provider") + 1];
    uint8_t reply[8];
    int32_t value = 0;

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(4, enums->count);

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "serialrx_provider", sizeof("serialrx_provider"));
    payload[sizeof("serialrx_provider")] = 2; /* SBUS */

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);

    {
        const uint8_t read[] = "serialrx_provider";
        const uint8_t expected[] = {0x02};

        expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                               (uint16_t)sizeof(read), expected,
                               (int)sizeof(expected));
    }

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "serialrx_provider", sizeof("serialrx_provider"));
    payload[sizeof("serialrx_provider")] = 3; /* JETIEXBUS */

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);

    {
        const uint8_t read[] = "serialrx_provider";
        const uint8_t expected[] = {0x03};

        expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                               (uint16_t)sizeof(read), expected,
                               (int)sizeof(expected));
    }
}

static void test_setting_pid_type_round_trip(void)
{
    const paramEnum_t *enums = paramEnumByName("pid_type");
    const int index = paramInavIndexForName("pid_type");
    uint8_t payload[sizeof("pid_type") + 1];
    uint8_t reply[8];
    int32_t value = -1;

    TEST_ASSERT_NOT_NULL(enums);
    TEST_ASSERT_EQUAL_UINT16(4, enums->count);
    TEST_ASSERT_EQUAL_STRING("NONE", enums->values[PID_TYPE_NONE]);
    TEST_ASSERT_EQUAL_STRING("PID", enums->values[PID_TYPE_PID]);
    TEST_ASSERT_EQUAL_STRING("PIFF", enums->values[PID_TYPE_PIFF]);
    TEST_ASSERT_EQUAL_STRING("AUTO", enums->values[PID_TYPE_AUTO]);
    TEST_ASSERT_TRUE(index > 0);

    /* 0x1004 write by name. */
    memset(payload, 0, sizeof(payload));
    memcpy(payload, "pid_type", sizeof("pid_type"));
    payload[sizeof("pid_type")] = (uint8_t)PID_TYPE_PIFF;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("pid_type", &value));
    TEST_ASSERT_EQUAL_INT32(PID_TYPE_PIFF, value);

    {
        const uint8_t read[] = "pid_type";
        const uint8_t expected[] = {(uint8_t)PID_TYPE_PIFF};

        expectReplyWithPayload(MSP2_COMMON_SETTING, read,
                               (uint16_t)sizeof(read), expected,
                               (int)sizeof(expected));
    }

    /* 0x1003 read by index, then 0x1004 write by index. */
    {
        const uint8_t readIndex[3] = {0, (uint8_t)(index & 0xFF),
                                      (uint8_t)((index >> 8) & 0xFF)};
        const uint8_t expected[] = {(uint8_t)PID_TYPE_PIFF};

        expectReplyWithPayload(MSP2_COMMON_SETTING, readIndex,
                               (uint16_t)sizeof(readIndex), expected,
                               (int)sizeof(expected));
    }
    {
        const uint8_t writeIndex[4] = {0, (uint8_t)(index & 0xFF),
                                       (uint8_t)((index >> 8) & 0xFF),
                                       (uint8_t)PID_TYPE_PID};

        TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, writeIndex,
                                            sizeof(writeIndex), reply,
                                            sizeof(reply)));
        TEST_ASSERT_TRUE(paramGet("pid_type", &value));
        TEST_ASSERT_EQUAL_INT32(PID_TYPE_PID, value);
    }
}

/*
 * Task 5.4: the fixed-wing PID surface is complete when every mc_ and fw_
 * pid_type and max_angle_inclination_* row in the ordinal table resolves
 * through MSP2_COMMON_SETTING_INFO (0x1007), reads through
 * MSP2_COMMON_SETTING (0x1003) and writes back through
 * MSP2_COMMON_SET_SETTING (0x1004).  The table, not this list, is the source
 * of the names; the count pins the group size the plan accepted.
 */
static bool belongsToFixedWingPidSurface(const char *name)
{
    return strncmp(name, "fw_", 3) == 0 ||
           strncmp(name, "mc_", 3) == 0 ||
           strcmp(name, "pid_type") == 0 ||
           strncmp(name, "max_angle_inclination_", 22) == 0;
}

static void test_fixed_wing_pid_surface_resolves_by_name(void)
{
    uint8_t reply[128];
    uint8_t payload[64];
    int checked = 0;

    for (size_t row = 0; row < paramInavIndexCount(); row++) {
        uint16_t ordinal = 0;
        const char *name = NULL;
        int32_t value = 0;
        int32_t applied = 0;
        int nameLen;
        int width;

        TEST_ASSERT_TRUE(paramInavIndexAt(row, &ordinal, &name));
        if (name == NULL || !belongsToFixedWingPidSurface(name)) {
            continue;
        }
        {
            int paramIndex = findParamIndexByName(name);
            const paramDef_t *def = paramIndex >= 0 ? paramAt(paramIndex)
                                                   : NULL;

            if (def != NULL &&
                (def->type == PARAM_Q15 || def->type == PARAM_Q16)) {
                /* Project Q values are intentionally absent from MSP2. */
                continue;
            }
        }
        checked++;
        nameLen = (int)strlen(name) + 1;
        TEST_ASSERT_TRUE_MESSAGE(nameLen <= (int)sizeof(payload), name);
        TEST_ASSERT_EQUAL_INT((int)ordinal, paramInavIndexForName(name));

        memcpy(payload, name, (size_t)nameLen);

        /* 0x1003 read by name; the reply width is the parameter width. */
        width = runRequest(MSP2_COMMON_SETTING, payload, (uint16_t)nameLen,
                           reply, sizeof(reply));
        TEST_ASSERT_TRUE_MESSAGE(width > 0, name);
        TEST_ASSERT_TRUE_MESSAGE(width <= 4, name);

        /* 0x1007 descriptor keyed by the same name. */
        TEST_ASSERT_TRUE_MESSAGE(
            runRequest(MSP2_COMMON_SETTING_INFO, payload, (uint16_t)nameLen,
                       reply, sizeof(reply)) > 0,
            name);
        TEST_ASSERT_EQUAL_STRING(name, (const char *)reply);

        /* 0x1004 write the current value back, at the same width. */
        TEST_ASSERT_TRUE_MESSAGE(paramGet(name, &value), name);
        putU32Test(&payload[nameLen], (uint32_t)value);
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            0,
            runRequest(MSP2_COMMON_SET_SETTING, payload,
                       (uint16_t)(nameLen + width), reply, sizeof(reply)),
            name);
        TEST_ASSERT_TRUE_MESSAGE(paramGet(name, &applied), name);
        TEST_ASSERT_EQUAL_INT32_MESSAGE(value, applied, name);
    }

    /* 48 matching names minus the two Q16 fw_turn_assist_* rows. */
    TEST_ASSERT_EQUAL_INT(46, checked);
}

/*
 * P12 configuration surface: all 17 nav_fw_launch_* names must resolve through
 * MSP2_COMMON_SETTING_INFO (0x1007), read through MSP2_COMMON_SETTING (0x1003)
 * and write back through MSP2_COMMON_SET_SETTING (0x1004).
 */
static void test_nav_fw_launch_surface_resolves_by_name(void)
{
    uint8_t reply[128];
    uint8_t payload[64];
    int checked = 0;

    for (size_t row = 0; row < paramInavIndexCount(); row++) {
        uint16_t ordinal = 0;
        const char *name = NULL;
        int32_t value = 0;
        int32_t applied = 0;
        int nameLen;
        int width;

        TEST_ASSERT_TRUE(paramInavIndexAt(row, &ordinal, &name));
        if (name == NULL || strncmp(name, "nav_fw_launch_", 14) != 0) {
            continue;
        }
        checked++;
        nameLen = (int)strlen(name) + 1;
        TEST_ASSERT_TRUE_MESSAGE(nameLen <= (int)sizeof(payload), name);
        TEST_ASSERT_EQUAL_INT((int)ordinal, paramInavIndexForName(name));

        memcpy(payload, name, (size_t)nameLen);
        width = runRequest(MSP2_COMMON_SETTING, payload, (uint16_t)nameLen,
                           reply, sizeof(reply));
        TEST_ASSERT_TRUE_MESSAGE(width > 0, name);
        TEST_ASSERT_TRUE_MESSAGE(width <= 4, name);

        TEST_ASSERT_TRUE_MESSAGE(
            runRequest(MSP2_COMMON_SETTING_INFO, payload, (uint16_t)nameLen,
                       reply, sizeof(reply)) > 0,
            name);
        TEST_ASSERT_EQUAL_STRING(name, (const char *)reply);

        TEST_ASSERT_TRUE_MESSAGE(paramGet(name, &value), name);
        putU32Test(&payload[nameLen], (uint32_t)value);
        TEST_ASSERT_EQUAL_INT_MESSAGE(
            0,
            runRequest(MSP2_COMMON_SET_SETTING, payload,
                       (uint16_t)(nameLen + width), reply, sizeof(reply)),
            name);
        TEST_ASSERT_TRUE_MESSAGE(paramGet(name, &applied), name);
        TEST_ASSERT_EQUAL_INT32_MESSAGE(value, applied, name);
    }

    TEST_ASSERT_EQUAL_INT(17, checked);
}

static void test_setting_airmode_and_rx_min_resolve_and_round_trip(void)
{
    uint8_t reply[128];
    uint8_t payload[48];
    int32_t value = -1;
    int replyLen;
    int typeIndex = paramInavIndexForName("airmode_type");
    int thresholdIndex = paramInavIndexForName("airmode_throttle_threshold");
    int mincheckIndex = paramInavIndexForName("rx_min_usec");

    TEST_ASSERT_TRUE(typeIndex >= 0);
    TEST_ASSERT_TRUE(thresholdIndex >= 0);
    TEST_ASSERT_TRUE(mincheckIndex >= 0);

    {
        const uint8_t info[] = "airmode_type";

        replyLen = runRequest(MSP2_COMMON_SETTING_INFO, info,
                              (uint16_t)sizeof(info), reply, sizeof(reply));
        TEST_ASSERT_TRUE(replyLen > 0);
        TEST_ASSERT_EQUAL_STRING("airmode_type", (const char *)reply);
        TEST_ASSERT_EQUAL_HEX8(0x19, reply[13]); /* PG 25 */
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[14]);
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[15]); /* VAR_UINT8 */
        TEST_ASSERT_EQUAL_HEX8(0x40, reply[17]); /* MODE_LOOKUP */
        TEST_ASSERT_EQUAL_HEX8((uint8_t)typeIndex, reply[26]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(typeIndex >> 8), reply[27]);
        TEST_ASSERT_NOT_NULL(strstr((const char *)&reply[30], "STICK_CENTER"));
    }

    {
        const uint8_t info[] = "airmode_throttle_threshold";

        replyLen = runRequest(MSP2_COMMON_SETTING_INFO, info,
                              (uint16_t)sizeof(info), reply, sizeof(reply));
        TEST_ASSERT_TRUE(replyLen > 0);
        TEST_ASSERT_EQUAL_HEX8(0x19, reply[27]);
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[28]);
        TEST_ASSERT_EQUAL_HEX8(0x02, reply[29]); /* VAR_UINT16 */
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[31]); /* MODE_DIRECT */
        TEST_ASSERT_EQUAL_HEX8((uint8_t)thresholdIndex, reply[40]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(thresholdIndex >> 8), reply[41]);
    }

    {
        const uint8_t info[] = "rx_min_usec";

        replyLen = runRequest(MSP2_COMMON_SETTING_INFO, info,
                              (uint16_t)sizeof(info), reply, sizeof(reply));
        TEST_ASSERT_TRUE(replyLen > 0);
        TEST_ASSERT_EQUAL_HEX8(0xE5, reply[12]); /* PG 2021 */
        TEST_ASSERT_EQUAL_HEX8(0x07, reply[13]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)mincheckIndex, reply[25]);
        TEST_ASSERT_EQUAL_HEX8((uint8_t)(mincheckIndex >> 8), reply[26]);
        TEST_ASSERT_EQUAL_HEX8(0x75, reply[29]); /* 885 */
        TEST_ASSERT_EQUAL_HEX8(0x03, reply[30]);
    }

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "airmode_type", sizeof("airmode_type"));
    payload[sizeof("airmode_type")] = 2;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof("airmode_type") + 1u, reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);

    memset(payload, 0, sizeof(payload));
    payload[0] = 0;
    payload[1] = (uint8_t)thresholdIndex;
    payload[2] = (uint8_t)(thresholdIndex >> 8);
    payload[3] = 0x14; /* 1300 */
    payload[4] = 0x05;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload, 5u,
                                        reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("airmode_throttle_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(1300, value);

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "rx_min_usec", sizeof("rx_min_usec"));
    payload[sizeof("rx_min_usec")] = 0xE8;
    payload[sizeof("rx_min_usec") + 1u] = 0x03;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                        sizeof("rx_min_usec") + 2u, reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("rx_min_usec", &value));
    TEST_ASSERT_EQUAL_INT32(1000, value);
}

static void test_setting_write_rejects_out_of_range_lookup(void)
{
    uint8_t payload[sizeof("serialrx_provider") + 1];
    uint8_t reply[8];
    int32_t value = -1;

    memset(payload, 0, sizeof(payload));
    memcpy(payload, "serialrx_provider", sizeof("serialrx_provider"));
    payload[sizeof("serialrx_provider")] = 4;

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    payload[sizeof("serialrx_provider")] = 255;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_COMMON_SET_SETTING, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

/* Helpers for the virtual setting wire tests below. */

static uint32_t testFloatBits(const float *value)
{
    uint32_t bits;

    memcpy(&bits, value, sizeof(bits));
    return bits;
}

static int settingReadByName(const char *name, uint8_t *reply, int replySize)
{
    return runRequest(MSP2_COMMON_SETTING, (const uint8_t *)name,
                      (uint16_t)(strlen(name) + 1u), reply, replySize);
}

static int settingReadByIndex(uint16_t index, uint8_t *reply, int replySize)
{
    uint8_t payload[3] = {0u, (uint8_t)(index & 0xFFu),
                          (uint8_t)((index >> 8) & 0xFFu)};

    return runRequest(MSP2_COMMON_SETTING, payload,
                      (uint16_t)sizeof(payload), reply, replySize);
}

static int settingInfoByIndex(uint16_t index, uint8_t *reply, int replySize)
{
    uint8_t payload[3] = {0u, (uint8_t)(index & 0xFFu),
                          (uint8_t)((index >> 8) & 0xFFu)};

    return runRequest(MSP2_COMMON_SETTING_INFO, payload,
                      (uint16_t)sizeof(payload), reply, replySize);
}

static int settingWriteByName(const char *name, const uint8_t *value,
                              int valueLen, uint8_t *reply, int replySize)
{
    uint8_t payload[64];
    size_t nameLen = strlen(name) + 1u;

    if (valueLen < 0 || nameLen + (size_t)valueLen > sizeof(payload)) {
        return -1;
    }
    memcpy(payload, name, nameLen);
    if (valueLen > 0) {
        memcpy(&payload[nameLen], value, (size_t)valueLen);
    }
    return runRequest(MSP2_COMMON_SET_SETTING, payload,
                      (uint16_t)(nameLen + (size_t)valueLen), reply,
                      replySize);
}

static int settingWriteByIndex(uint16_t index, const uint8_t *value,
                               int valueLen, uint8_t *reply, int replySize)
{
    uint8_t payload[16];

    if (valueLen < 0 || 3 + valueLen > (int)sizeof(payload)) {
        return -1;
    }
    payload[0] = 0u;
    payload[1] = (uint8_t)(index & 0xFFu);
    payload[2] = (uint8_t)((index >> 8) & 0xFFu);
    if (valueLen > 0) {
        memcpy(&payload[3], value, (size_t)valueLen);
    }
    return runRequest(MSP2_COMMON_SET_SETTING, payload,
                      (uint16_t)(3 + valueLen), reply, replySize);
}

static void expectFloatSettingByName(const char *name,
                                     const uint8_t expected[4])
{
    expectReplyWithPayload(MSP2_COMMON_SETTING, (const uint8_t *)name,
                           (uint16_t)(strlen(name) + 1u), expected, 4);
}

/*
 * MSP2_COMMON_SETTING_INFO profile bytes are emitted after the 2-byte index:
 * the name is NUL-terminated at its own offset, so each test passes the
 * profile offset computed for that name.
 */
static void expectSettingInfoProfile(const char *name, uint8_t profileIndex,
                                     uint8_t profileCount, int profileOffset)
{
    uint8_t reply[64];
    int length = runRequest(MSP2_COMMON_SETTING_INFO,
                            (const uint8_t *)name,
                            (uint16_t)(strlen(name) + 1u), reply,
                            sizeof(reply));

    TEST_ASSERT_TRUE(length > profileOffset + 1);
    TEST_ASSERT_EQUAL_HEX8(profileIndex, reply[profileOffset]);
    TEST_ASSERT_EQUAL_HEX8(profileCount, reply[profileOffset + 1]);
}

static void test_virtual_settings_info_layout_and_section(void)
{
    uint8_t reply[64];
    const uint8_t horizonWrite[] = {0xFE, 0xFF}; /* -2 */
    const uint8_t horizonName[] = "osd_horizon_offset";
    const uint8_t horizonInfo[] = {
        'o', 's', 'd', '_', 'h', 'o', 'r', 'i', 'z', 'o', 'n', '_', 'o',
        'f', 'f', 's', 'e', 't', 0x00,
        0x00, 0x00,             /* pgId 0 */
        0x03,                   /* VAR_INT16 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0xFE, 0xFF, 0xFF, 0xFF, /* min -2 */
        0x02, 0x00, 0x00, 0x00, /* max 2 */
        0x00, 0xF0,             /* index 0xF000 */
        0x00, 0x00,             /* profile 0, count 0 */
        0xFE, 0xFF              /* value -2 */
    };
    const uint8_t crosshairsWrite[] = {0x03};
    const uint8_t crosshairsName[] = "osd_crosshairs_style";
    const uint8_t crosshairsInfo[] = {
        'o', 's', 'd', '_', 'c', 'r', 'o', 's', 's', 'h', 'a', 'i', 'r',
        's', '_', 's', 't', 'y', 'l', 'e', 0x00,
        0x00, 0x00,             /* pgId 0 */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x07, 0x00, 0x00, 0x00, /* max 7 */
        0x01, 0xF0,             /* index 0xF001 */
        0x00, 0x00,             /* profile 0, count 0 */
        0x00                    /* value 0 */
    };
    const uint8_t idleName[] = "throttle_idle";
    const uint8_t idleInfo[] = {
        't', 'h', 'r', 'o', 't', 't', 'l', 'e', '_', 'i', 'd', 'l', 'e',
        0x00,
        0x0B, 0x00,             /* pgId 11 (PG_BATTERY_CONFIG) */
        0x05,                   /* VAR_FLOAT */
        0x18,                   /* BATTERY_CONFIG_VALUE = 3 << 3 */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x1E, 0x00, 0x00, 0x00, /* max 30 */
        0x02, 0xF0,             /* index 0xF002 */
        0x00, 0x03,             /* battery profile 0 / 3 */
        0x00, 0x00, 0x00, 0x41  /* 8.0f */
    };
    const uint8_t scaleName[] = "throttle_scale";
    const uint8_t scaleInfo[] = {
        't', 'h', 'r', 'o', 't', 't', 'l', 'e', '_', 's', 'c', 'a', 'l',
        'e', 0x00,
        0x0B, 0x00,             /* pgId 11 */
        0x05,                   /* VAR_FLOAT */
        0x18,                   /* BATTERY_CONFIG_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x01, 0x00, 0x00, 0x00, /* max 1 */
        0x03, 0xF0,             /* index 0xF003 */
        0x00, 0x03,             /* battery profile 0 / 3 */
        0x00, 0x00, 0x80, 0x3F  /* 1.0f */
    };
    const uint8_t stopName[] = "motorstop_on_low";
    const uint8_t stopInfo[] = {
        'm', 'o', 't', 'o', 'r', 's', 't', 'o', 'p', '_', 'o', 'n', '_',
        'l', 'o', 'w', 0x00,
        0x14, 0x00,             /* pgId 20 (PG_MIXER_CONFIG) */
        0x00,                   /* VAR_UINT8 */
        0x20,                   /* MIXER_CONFIG_VALUE = 4 << 3 */
        0x40,                   /* MODE_LOOKUP */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x01, 0x00, 0x00, 0x00, /* max 1 */
        0x04, 0xF0,             /* index 0xF004 */
        0x00, 0x02,             /* mixer profile 0 / 2 */
        'O', 'F', 'F', 0x00,
        'O', 'N', 0x00,
        0x00                    /* value OFF */
    };
    const uint8_t polesName[] = "motor_poles";
    const uint8_t polesInfo[] = {
        'm', 'o', 't', 'o', 'r', '_', 'p', 'o', 'l', 'e', 's', 0x00,
        0xF5, 0x07,             /* pgId 2037 */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x04, 0x00, 0x00, 0x00, /* min 4 */
        0xFF, 0x00, 0x00, 0x00, /* max 255 */
        0x6C, 0x04,             /* iNav index 1132 */
        0x00, 0x00,             /* profile 0, count 0 */
        0x0E                    /* value 14 */
    };

    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    systemConfig.current_battery_profile_index = 0;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    systemConfig.current_mixer_profile_index = 0;

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("osd_horizon_offset",
                                                horizonWrite, 2, reply,
                                                sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, horizonName,
                           (uint16_t)sizeof(horizonName), horizonInfo,
                           (int)sizeof(horizonInfo));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("osd_crosshairs_style",
                                                crosshairsWrite, 1, reply,
                                                sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, crosshairsName,
                           (uint16_t)sizeof(crosshairsName), crosshairsInfo,
                           (int)sizeof(crosshairsInfo));

    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, idleName,
                           (uint16_t)sizeof(idleName), idleInfo,
                           (int)sizeof(idleInfo));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, scaleName,
                           (uint16_t)sizeof(scaleName), scaleInfo,
                           (int)sizeof(scaleInfo));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, stopName,
                           (uint16_t)sizeof(stopName), stopInfo,
                           (int)sizeof(stopInfo));
    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, polesName,
                           (uint16_t)sizeof(polesName), polesInfo,
                           (int)sizeof(polesInfo));

    /* Lookup names are NUL-terminated before the value. */
    TEST_ASSERT_EQUAL_INT((int)sizeof(stopInfo),
                          runRequest(MSP2_COMMON_SETTING_INFO, stopName,
                                     (uint16_t)sizeof(stopName), reply,
                                     sizeof(reply)));
    TEST_ASSERT_EQUAL_STRING("OFF", (const char *)&reply[34]);
    TEST_ASSERT_EQUAL_STRING("ON", (const char *)&reply[38]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[41]);

    /* Short reply buffers must be rejected by the exact length check. */
    TEST_ASSERT_EQUAL_INT(-1,
                          runRequest(MSP2_COMMON_SETTING_INFO, stopName,
                                     (uint16_t)sizeof(stopName), reply,
                                     (int)sizeof(stopInfo) - 1));
    TEST_ASSERT_EQUAL_INT(-1,
                          runRequest(MSP2_COMMON_SETTING_INFO, idleName,
                                     (uint16_t)sizeof(idleName), reply,
                                     (int)sizeof(idleInfo) - 1));

    /* The index request form produces the same descriptor bytes. */
    TEST_ASSERT_EQUAL_INT((int)sizeof(idleInfo),
                          settingInfoByIndex(0xF002u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(idleInfo, reply, sizeof(idleInfo));
    TEST_ASSERT_EQUAL_INT((int)sizeof(scaleInfo),
                          settingInfoByIndex(0xF003u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(scaleInfo, reply, sizeof(scaleInfo));
    TEST_ASSERT_EQUAL_INT((int)sizeof(stopInfo),
                          settingInfoByIndex(0xF004u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(stopInfo, reply, sizeof(stopInfo));
    TEST_ASSERT_EQUAL_INT((int)sizeof(polesInfo),
                          settingInfoByIndex(1132u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(polesInfo, reply, sizeof(polesInfo));
}

static void test_virtual_float_round_trip_and_bounds(void)
{
    uint8_t reply[64];
    const uint8_t badFloat[8] = {0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x00, 0x00};
    const uint8_t idleDefault[] = {0x00, 0x00, 0x00, 0x41}; /* 8.0f */
    const uint8_t scaleDefault[] = {0x00, 0x00, 0x80, 0x3F}; /* 1.0f */
    const uint8_t zero[] = {0x00, 0x00, 0x00, 0x00};
    const uint8_t half[] = {0x00, 0x00, 0x00, 0x3F}; /* 0.5f */
    const uint8_t idle85[] = {0x00, 0x00, 0x08, 0x41}; /* 8.5f */
    const uint8_t idle30[] = {0x00, 0x00, 0xF0, 0x41}; /* 30.0f */
    const uint8_t negativeZero[] = {0x00, 0x00, 0x00, 0x80};
    const uint8_t nanFloat[] = {0x00, 0x00, 0xC0, 0x7F};
    const uint8_t posInf[] = {0x00, 0x00, 0x80, 0x7F};
    const uint8_t negInf[] = {0x00, 0x00, 0x80, 0xFF};
    const uint8_t negative[] = {0x00, 0x00, 0x80, 0xBF}; /* -1.0f */
    const uint8_t idleOverMax[] = {0x01, 0x00, 0xF0, 0x41}; /* > 30.0f */
    const uint8_t idle31[] = {0x00, 0x00, 0xF8, 0x41}; /* 31.0f */
    const uint8_t scaleOverMax[] = {0x01, 0x00, 0x80, 0x3F}; /* > 1.0f */
    const uint8_t scale15[] = {0x00, 0x00, 0xC0, 0x3F}; /* 1.5f */
    const uint8_t stopOff[] = {0x00};
    const uint8_t stopOn[] = {0x01};
    const uint8_t stopTwo[] = {0x02};
    const uint8_t stopMax[] = {0xFF};

    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    systemConfig.current_battery_profile_index = 0;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    systemConfig.current_mixer_profile_index = 0;

    /* Defaults read by name and by index. */
    expectFloatSettingByName("throttle_idle", idleDefault);
    expectFloatSettingByName("throttle_scale", scaleDefault);
    TEST_ASSERT_EQUAL_INT(4, settingReadByIndex(0xF002u, reply,
                                                sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(idleDefault, reply, 4);
    TEST_ASSERT_EQUAL_INT(4, settingReadByIndex(0xF003u, reply,
                                                sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(scaleDefault, reply, 4);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOff, 1);

    /* Accepted float values, by name and by index. */
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", zero, 4,
                                                reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", zero);
    TEST_ASSERT_EQUAL_HEX32(0x00000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", half, 4,
                                                reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", half);
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", idle85, 4,
                                                reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", idle85);
    TEST_ASSERT_EQUAL_HEX32(0x41080000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", idle30, 4,
                                                reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", idle30);
    TEST_ASSERT_EQUAL_HEX32(0x41F00000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", negativeZero,
                                                4, reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", zero);
    TEST_ASSERT_EQUAL_HEX32(0x00000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(0xF002u, half, 4, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", zero, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", half, 4,
                                                reply, sizeof(reply)));
    expectFloatSettingByName("throttle_scale", half);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", scaleDefault,
                                                4, reply, sizeof(reply)));
    expectFloatSettingByName("throttle_scale", scaleDefault);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(0xF003u, half, 4, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleScale));

    /* Lookup setting round-trip via name and index. */
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motorstop_on_low", stopOn, 1,
                                                reply, sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOn, 1);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(0xF004u, stopOff, 1, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(0xF004u, stopOn, 1, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.motorstopOnLow);

    /* Idle write rejections leave the stored value unchanged. */
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", idle85, 4,
                                                reply, sizeof(reply)));
    for (int length = 0; length <= 5; length++) {
        if (length == 4) {
            continue;
        }
        TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle",
                                                     badFloat, length,
                                                     reply, sizeof(reply)));
        TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(0xF002u, badFloat,
                                                      length, reply,
                                                      sizeof(reply)));
    }
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle", nanFloat, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle", posInf, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle", negInf, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle", negative, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle",
                                                 idleOverMax, 4, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_idle", idle31, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(0xF002u, nanFloat, 4, reply,
                                                  sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(0xF002u, idleOverMax, 4,
                                                  reply, sizeof(reply)));
    expectFloatSettingByName("throttle_idle", idle85);
    TEST_ASSERT_EQUAL_HEX32(0x41080000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));

    /* Scale write rejections leave the stored value unchanged. */
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", half, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale", nanFloat, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale", posInf, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale", negInf, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale", negative, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale",
                                                 scaleOverMax, 4, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("throttle_scale", scale15, 4,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(0xF003u, scaleOverMax, 4,
                                                  reply, sizeof(reply)));
    expectFloatSettingByName("throttle_scale", half);
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleScale));

    /* Lookup write accepts only 0/1 and wrong lengths are rejected. */
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motorstop_on_low", stopTwo, 1,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motorstop_on_low", stopMax, 1,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motorstop_on_low", badFloat,
                                                 0, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motorstop_on_low", badFloat,
                                                 2, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(0xF004u, stopTwo, 1, reply,
                                                  sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.motorstopOnLow);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOn, 1);
}

static void test_virtual_settings_profile_isolation(void)
{
    uint8_t reply[64];
    const uint8_t idle8[] = {0x00, 0x00, 0x00, 0x41}; /* 8.0f */
    const uint8_t idle12[] = {0x00, 0x00, 0x40, 0x41}; /* 12.0f */
    const uint8_t idle20[] = {0x00, 0x00, 0xA0, 0x41}; /* 20.0f */
    const uint8_t idle85[] = {0x00, 0x00, 0x08, 0x41}; /* 8.5f */
    const uint8_t scale1[] = {0x00, 0x00, 0x80, 0x3F}; /* 1.0f */
    const uint8_t half[] = {0x00, 0x00, 0x00, 0x3F}; /* 0.5f */
    const uint8_t quarter[] = {0x00, 0x00, 0x80, 0x3E}; /* 0.25f */
    const uint8_t stopOff[] = {0x00};
    const uint8_t stopOn[] = {0x01};
    uint8_t mixerRequest[9] = {0, 0, 0, 1, 0, 24, 0, 0, MAX_SUPPORTED_SERVOS};
    uint8_t mixerReply[16];

    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    batteryProfiles[1].motor.throttleIdle = 12.0f;
    batteryProfiles[1].motor.throttleScale = 0.5f;
    batteryProfiles[2].motor.throttleIdle = 20.0f;
    batteryProfiles[2].motor.throttleScale = 0.25f;
    systemConfig.current_battery_profile_index = 0;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    mixerProfiles[1].mixer_config.motorstopOnLow = 1;
    systemConfig.current_mixer_profile_index = 0;

    expectSettingInfoProfile("throttle_idle", 0, MAX_BATTERY_PROFILE_COUNT, 29);
    expectSettingInfoProfile("throttle_scale", 0, MAX_BATTERY_PROFILE_COUNT,
                             30);
    expectFloatSettingByName("throttle_idle", idle8);
    expectFloatSettingByName("throttle_scale", scale1);

    systemConfig.current_battery_profile_index = 1;
    expectSettingInfoProfile("throttle_idle", 1, MAX_BATTERY_PROFILE_COUNT, 29);
    expectSettingInfoProfile("throttle_scale", 1, MAX_BATTERY_PROFILE_COUNT,
                             30);
    expectFloatSettingByName("throttle_idle", idle12);
    expectFloatSettingByName("throttle_scale", half);

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", idle85, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", half, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX32(0x41080000u,
                            testFloatBits(&batteryProfiles[1].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[1].motor.throttleScale));
    TEST_ASSERT_EQUAL_HEX32(0x41000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x3F800000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleScale));
    TEST_ASSERT_EQUAL_HEX32(0x41A00000u,
                            testFloatBits(&batteryProfiles[2].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x3E800000u,
                            testFloatBits(&batteryProfiles[2].motor.throttleScale));

    systemConfig.current_battery_profile_index = 2;
    expectSettingInfoProfile("throttle_idle", 2, MAX_BATTERY_PROFILE_COUNT, 29);
    expectFloatSettingByName("throttle_idle", idle20);
    expectFloatSettingByName("throttle_scale", quarter);

    /* Out-of-range battery profile falls back to profile 0 for field access. */
    systemConfig.current_battery_profile_index = MAX_BATTERY_PROFILE_COUNT;
    expectSettingInfoProfile("throttle_idle", 0, MAX_BATTERY_PROFILE_COUNT, 29);
    expectFloatSettingByName("throttle_idle", idle8);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", half, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x41080000u,
                            testFloatBits(&batteryProfiles[1].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x41A00000u,
                            testFloatBits(&batteryProfiles[2].motor.throttleIdle));

    /* Mixer profile isolation and shared field with 0x2010/0x2011. */
    systemConfig.current_mixer_profile_index = 0;
    expectSettingInfoProfile("motorstop_on_low", 0, MAX_MIXER_PROFILE_COUNT,
                             32);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOff, 1);

    systemConfig.current_mixer_profile_index = 1;
    expectSettingInfoProfile("motorstop_on_low", 1, MAX_MIXER_PROFILE_COUNT,
                             32);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOn, 1);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motorstop_on_low", stopOff, 1,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[1].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(0xF004u, stopOn, 1, reply,
                                                 sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[1].mixer_config.motorstopOnLow);

    TEST_ASSERT_EQUAL_INT(9, runRequest(MSP2_INAV_MIXER, NULL, 0, mixerReply,
                                        sizeof(mixerReply)));
    TEST_ASSERT_EQUAL_HEX8(1, mixerReply[2]);

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, mixerRequest,
                                        sizeof(mixerRequest), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[1].mixer_config.motorstopOnLow);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOff, 1);

    systemConfig.current_mixer_profile_index = 0;
    mixerRequest[2] = 1;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_MIXER, mixerRequest,
                                        sizeof(mixerRequest), reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[1].mixer_config.motorstopOnLow);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOn, 1);

    systemConfig.current_mixer_profile_index = MAX_MIXER_PROFILE_COUNT;
    expectSettingInfoProfile("motorstop_on_low", 0, MAX_MIXER_PROFILE_COUNT,
                             32);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), stopOn, 1);
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motorstop_on_low", stopOff, 1,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[1].mixer_config.motorstopOnLow);
}

static void test_virtual_settings_write_requires_explicit_save(void)
{
    uint8_t reply[16];
    const uint8_t half[] = {0x00, 0x00, 0x00, 0x3F}; /* 0.5f */
    const uint8_t one[] = {0x01};
    const uint8_t poles16[] = {16};
    int32_t paramValue = 0;

    batteryProfiles[0].motor.throttleIdle = 8.0f;
    batteryProfiles[0].motor.throttleScale = 1.0f;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    systemConfig.current_battery_profile_index = 0;
    systemConfig.current_mixer_profile_index = 0;

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_idle", half, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("throttle_scale", half, 4,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motorstop_on_low", one, 1,
                                                reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motor_poles", poles16, 1,
                                                reply, sizeof(reply)));

    TEST_ASSERT_EQUAL_INT(0, s_saveCallCount);
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleIdle));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u,
                            testFloatBits(&batteryProfiles[0].motor.throttleScale));
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_TRUE(paramGet("motor_poles", &paramValue));
    TEST_ASSERT_EQUAL_INT32(16, paramValue);

    /* Only MSP_EEPROM_WRITE (250) commits through the storage hook. */
    TEST_ASSERT_EQUAL_INT(0, runRequest(250u, NULL, 0, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);

    expectFloatSettingByName("throttle_idle", half);
    expectFloatSettingByName("throttle_scale", half);
    expectReplyWithPayload(MSP2_COMMON_SETTING,
                           (const uint8_t *)"motorstop_on_low",
                           sizeof("motorstop_on_low"), one, 1);
    TEST_ASSERT_TRUE(paramGet("motor_poles", &paramValue));
    TEST_ASSERT_EQUAL_INT32(16, paramValue);
}

static void test_motor_poles_c1_msp_round_trip(void)
{
    uint8_t reply[64];
    const uint8_t infoName[] = "motor_poles";
    const uint8_t polesInfo[] = {
        'm', 'o', 't', 'o', 'r', '_', 'p', 'o', 'l', 'e', 's', 0x00,
        0xF5, 0x07,             /* pgId 2037 */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x04, 0x00, 0x00, 0x00, /* min 4 */
        0xFF, 0x00, 0x00, 0x00, /* max 255 */
        0x6C, 0x04,             /* iNav index 1132 */
        0x00, 0x00,             /* profile 0, count 0 */
        0x0E                    /* value 14 */
    };
    const uint8_t valueDefault[] = {14};
    const uint8_t value4[] = {4};
    const uint8_t value16[] = {16};
    const uint8_t value255[] = {0xFF};
    const uint8_t value3[] = {3};
    const uint8_t value256[] = {0x00, 0x01};

    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, infoName,
                           (uint16_t)sizeof(infoName), polesInfo,
                           (int)sizeof(polesInfo));
    TEST_ASSERT_EQUAL_INT((int)sizeof(polesInfo),
                          settingInfoByIndex(1132u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(polesInfo, reply, sizeof(polesInfo));

    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), valueDefault,
                           (int)sizeof(valueDefault));
    TEST_ASSERT_EQUAL_INT(1, settingReadByIndex(1132u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0x0E, reply[0]);

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("motor_poles", value16, 1,
                                                reply, sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value16,
                           (int)sizeof(value16));
    TEST_ASSERT_EQUAL_INT(1, settingReadByIndex(1132u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(16, reply[0]);

    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(1132u, value255, 1, reply,
                                                 sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value255,
                           (int)sizeof(value255));

    TEST_ASSERT_EQUAL_INT(0, settingWriteByIndex(1132u, value4, 1, reply,
                                                 sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value4,
                           (int)sizeof(value4));

    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motor_poles", value3, 1,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("motor_poles", value256, 2,
                                                 reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(1132u, value3, 1, reply,
                                                  sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(1132u, value256, 2, reply,
                                                  sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value4,
                           (int)sizeof(value4));
}

static void test_report_cell_voltage_c1_msp_round_trip(void)
{
    uint8_t reply[80];
    const uint8_t infoName[] = "report_cell_voltage";
    const uint8_t voltageInfo[] = {
        'r', 'e', 'p', 'o', 'r', 't', '_', 'c', 'e', 'l', 'l', '_', 'v',
        'o', 'l', 't', 'a', 'g', 'e', 0x00,
        0xF7, 0x07,             /* pgId 2039 */
        0x00,                   /* VAR_UINT8 */
        0x00,                   /* MASTER_VALUE */
        0x00,                   /* MODE_DIRECT */
        0x00, 0x00, 0x00, 0x00, /* min 0 */
        0x01, 0x00, 0x00, 0x00, /* max 1 */
        0x6E, 0x04,             /* iNav index 1134 */
        0x00, 0x00,             /* profile 0, count 0 */
        0x00                    /* value 0 */
    };
    const uint8_t value0[] = {0};
    const uint8_t value1[] = {1};
    const uint8_t value2[] = {2};
    const pgRegistryEntry_t *group = pgRegistryFind(2039);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(group);
    TEST_ASSERT_EQUAL_STRING("telemetry_report_cell_voltage", group->name);
    TEST_ASSERT_EQUAL_PTR(group,
                          pgRegistryFindByParam("report_cell_voltage"));
    TEST_ASSERT_TRUE(pgRegistryParamRange(group, &start, &end));
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("report_cell_voltage"), start);
    TEST_ASSERT_EQUAL_INT(start, end);

    expectReplyWithPayload(MSP2_COMMON_SETTING_INFO, infoName,
                           (uint16_t)sizeof(infoName), voltageInfo,
                           (int)sizeof(voltageInfo));
    TEST_ASSERT_EQUAL_INT((int)sizeof(voltageInfo),
                          settingInfoByIndex(1134u, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(voltageInfo, reply, sizeof(voltageInfo));

    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value0,
                           (int)sizeof(value0));
    TEST_ASSERT_EQUAL_INT(1, settingReadByIndex(1134u, reply,
                                                sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0, reply[0]);

    TEST_ASSERT_EQUAL_INT(0, settingWriteByName("report_cell_voltage", value1,
                                                1, reply, sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value1,
                           (int)sizeof(value1));
    TEST_ASSERT_EQUAL_INT(1, settingReadByIndex(1134u, reply,
                                                sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(1, reply[0]);

    TEST_ASSERT_EQUAL_INT(-1, settingWriteByName("report_cell_voltage", value2,
                                                 1, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, settingWriteByIndex(1134u, value2, 1, reply,
                                                  sizeof(reply)));
    expectReplyWithPayload(MSP2_COMMON_SETTING, infoName,
                           (uint16_t)sizeof(infoName), value1,
                           (int)sizeof(value1));
}

static void test_pg_list_all_groups(void)
{
    uint8_t reply[512];
    int replyLen;

    replyLen = runRequest(MSP2_COMMON_PG_LIST, NULL, 0, reply, sizeof(reply));
    /* 56 broadcastable groups: board_alignment is block-only after the IMU
     * mount rows were removed, and the local tail groups own the appended
     * PIFF/TPA, level, bank, declination, GPS, servo-filter, rx-threshold,
     * motor_poles, servo_protocol and report_cell_voltage settings. */
    TEST_ASSERT_EQUAL_INT(56 * 6, replyLen);
}

static void test_pg_list_single_group(void)
{
    uint8_t payload[] = {20, 0};
    uint8_t reply[32];

    /* id 20 (mixer) now owns the single contiguous motor_direction_inverted
     * parameter, so PG_LIST emits one entry. */
    TEST_ASSERT_EQUAL_INT(6, runRequest(MSP2_COMMON_PG_LIST, payload,
                                        sizeof(payload), reply, sizeof(reply)));

    /* Group 19 owns the three r70 annunciation parameters contiguously. */
    payload[0] = 19;
    TEST_ASSERT_EQUAL_INT(6, runRequest(MSP2_COMMON_PG_LIST, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(19, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(
        (uint8_t)(findParamIndexByName("feature_beeper") & 0xFF), reply[2]);
    TEST_ASSERT_EQUAL_HEX8(
        (uint8_t)(findParamIndexByName("beeper_pin") & 0xFF), reply[4]);
}

static void test_pg_features_ownership(void)
{
    const pgRegistryEntry_t *features = pgRegistryFind(19);
    const pgRegistryEntry_t *led = pgRegistryFind(27);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(features);
    TEST_ASSERT_NOT_NULL(led);
    TEST_ASSERT_EQUAL_PTR(features,
                          pgRegistryFindByParam("feature_beeper"));
    TEST_ASSERT_EQUAL_PTR(features,
                          pgRegistryFindByParam("feature_status_led"));
    TEST_ASSERT_EQUAL_PTR(features, pgRegistryFindByParam("beeper_pin"));
    TEST_ASSERT_EQUAL_PTR(led, pgRegistryFindByParam("feature_led_strip"));

    TEST_ASSERT_TRUE(pgRegistryParamRange(features, &start, &end));
    TEST_ASSERT_EQUAL_UINT16((uint16_t)findParamIndexByName("feature_beeper"),
                             start);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)findParamIndexByName("beeper_pin"), end);
    TEST_ASSERT_EQUAL_UINT16(3, pgRegistrySize(features));
}

static void test_pg_list_ranges_are_self_contained(void)
{
    uint8_t reply[512];
    int replyLen = runRequest(MSP2_COMMON_PG_LIST, NULL, 0, reply,
                              sizeof(reply));
    int covered = 0;

    TEST_ASSERT_TRUE(replyLen > 0);
    for (int off = 0; off + 6 <= replyLen; off += 6) {
        uint16_t id = (uint16_t)(reply[off] | (reply[off + 1] << 8));
        uint16_t start = (uint16_t)(reply[off + 2] | (reply[off + 3] << 8));
        uint16_t end = (uint16_t)(reply[off + 4] | (reply[off + 5] << 8));
        const pgRegistryEntry_t *group = pgRegistryFind(id);

        TEST_ASSERT_NOT_NULL(group);
        TEST_ASSERT_TRUE(start <= end);
        for (int index = start; index <= end; index++) {
            const paramDef_t *def = paramAt(index);

            TEST_ASSERT_NOT_NULL(def);
            TEST_ASSERT_EQUAL_PTR(group, pgRegistryFindByParam(def->name));
            covered++;
        }
    }
    /* The mixer's shadow parameters are gone, so every parameter is covered
     * by exactly one advertised span. */
    TEST_ASSERT_EQUAL_INT(paramCount(), covered);
}

static void test_pg_registry_covers_every_parameter(void)
{
    for (int i = 0; i < paramCount(); i++) {
        const paramDef_t *def = paramAt(i);

        TEST_ASSERT_NOT_NULL(def);
        TEST_ASSERT_NOT_NULL(pgRegistryFindByParam(def->name));
    }
}

static void test_pg_registry_enumerates_groups(void)
{
    uint16_t lastId = 0;
    int mixerIndex = -1;

    /* 64 registered groups; 56 advertise a parameter range. */
    TEST_ASSERT_EQUAL_INT(64, pgRegistryCount());
    for (int i = 0; i < pgRegistryCount(); i++) {
        const pgRegistryEntry_t *entry = pgRegistryAt(i);

        TEST_ASSERT_NOT_NULL(entry);
        TEST_ASSERT_TRUE(entry->id > lastId); /* ascending, no duplicates */
        lastId = entry->id;
        TEST_ASSERT_TRUE(entry->version >= 1);
        TEST_ASSERT_NOT_NULL(entry->name);
        if (entry->id == 20) {
            mixerIndex = i;
        }
    }
    TEST_ASSERT_TRUE(mixerIndex >= 0);

    uint16_t id = 0;
    uint16_t size = 0;
    uint16_t version = 0;
    const char *name = NULL;

    TEST_ASSERT_TRUE(pgRegistryDescribe(mixerIndex, &id, &name, &size, &version));
    TEST_ASSERT_EQUAL_INT(20, id);
    TEST_ASSERT_EQUAL_STRING("mixer", name);
    /* The servo mixer rules live in the PG block, not in the parameter table;
     * only the one-byte motor_direction_inverted setting remains here. */
    TEST_ASSERT_EQUAL_INT(1, size);
    TEST_ASSERT_TRUE(version >= 1);
}

static void test_pg_registry_ids_and_versions(void)
{
    /*
     * iNav ids from parameter_group_ids.h:20-63,1003; 0x07D1-0x07D3 are the
     * local 2001..2003 range outside PG_ID_FIRST..PG_ID_LAST (1..1038).
     */
    static const struct {
        uint16_t id;
        const char *name;
    } expected[] = {
        {1, "failsafe"},     {2, "board_alignment"}, {10, "gyro"},
        {11, "battery_profiles"},
        {12, "control_rate_profiles"},
        {13, "serial"},      {14, "pid"},
        {18, "system_config"},
        {19, "features"},
        {20, "mixer"},       {22, "imu"},            {24, "rx"},
        {25, "rc_controls"},
        {27, "led"},         {30, "gps"},            {35, "accelerometer"},
        {37, "adjustment_ranges"},
        {40, "compass"},
        {41, "modes"},       {42, "servo"},          {44, "rx_range"},
        {45, "battery_meters"},
        {52, "servo_config"},
        {1003, "mode_operator"},
        {1006, "rangefinder"},
        {1010, "adc_channel"},
        {1011, "time"},
        {1016, "logic_conditions"},
        {1019, "general_settings"},
        {1026, "safehome"},
        {1032, "timer_overrides"},
        {2001, "attitude"},  {2002, "pwm"},  {2003, "sensor_hardware"},
        {2004, "status_led"}, {2011, "rx_display"}, {2012, "gyro_analysis"},
        {2013, "rx2"},        {2014, "receiver_primary"},
        {2015, "board_alignment_angles"}, {2016, "compass_alignment"},
        {2017, "motor_control"},
        {2018, "gyro_loop_time"},
        {2019, "angle_control"},
        {2020, "feature_mask"},
        {2021, "rx_bounds"},
        {2022, "pid_controller_type"},
        {2023, "pid_fw_iterm"},
        {2024, "pid_banks"},
        {2025, "pid_autotune"},
        {2026, "nav_fw_config"},
        {2027, "serial_lp_port"},
        {2028, "nav_rth"},
        {2029, "advanced_tuning_compat"},
        {2030, "failsafe_window"},
        {2031, "compass_declination"},
        {2032, "gps_tail"},
        {2033, "arming_config"},
        {2034, "rx_bounds_tail"},{2035, "arming_calibration_tail"},
        {2036, "reversible_motors"},
        {2037, "motor_params"},
        {2038, "servo_protocol_config"},
        {2039, "telemetry_report_cell_voltage"},
    };

    TEST_ASSERT_EQUAL_INT((int)(sizeof(expected) / sizeof(expected[0])),
                          pgRegistryCount());
    for (size_t i = 0; i < sizeof(expected) / sizeof(expected[0]); ++i) {
        const pgRegistryEntry_t *entry = pgRegistryFind(expected[i].id);

        TEST_ASSERT_NOT_NULL(entry);
        TEST_ASSERT_EQUAL_STRING(expected[i].name, entry->name);
        TEST_ASSERT_EQUAL_UINT16(1, entry->version);
    }
    TEST_ASSERT_NULL(pgRegistryFind(0));
    TEST_ASSERT_NULL(pgRegistryFind(999));
}

static void test_battery_param_groups_are_contiguous(void)
{
    const pgRegistryEntry_t *meters = pgRegistryFind(45);
    const pgRegistryEntry_t *profiles = pgRegistryFind(11);
    const pgRegistryEntry_t *adc = pgRegistryFind(1010);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(meters);
    TEST_ASSERT_NOT_NULL(profiles);
    TEST_ASSERT_NOT_NULL(adc);
    TEST_ASSERT_EQUAL_STRING("battery_meters", meters->name);
    TEST_ASSERT_EQUAL_STRING("battery_profiles", profiles->name);
    TEST_ASSERT_EQUAL_STRING("adc_channel", adc->name);

    TEST_ASSERT_EQUAL_PTR(meters, pgRegistryFindByParam("vbat_meter_type"));
    TEST_ASSERT_EQUAL_PTR(meters, pgRegistryFindByParam("vbat_scale"));
    TEST_ASSERT_EQUAL_PTR(meters,
                          pgRegistryFindByParam("current_meter_offset"));
    TEST_ASSERT_EQUAL_PTR(meters, pgRegistryFindByParam("bat_voltage_src"));
    TEST_ASSERT_EQUAL_PTR(adc, pgRegistryFindByParam("vbat_adc_channel"));
    TEST_ASSERT_EQUAL_PTR(adc, pgRegistryFindByParam("current_adc_channel"));
    TEST_ASSERT_EQUAL_PTR(profiles, pgRegistryFindByParam("bat_cells"));
    TEST_ASSERT_EQUAL_PTR(profiles,
                          pgRegistryFindByParam("vbat_cell_detect_voltage"));
    TEST_ASSERT_EQUAL_PTR(profiles,
                          pgRegistryFindByParam("battery_capacity_unit"));

    TEST_ASSERT_TRUE(pgRegistryParamRange(meters, &start, &end));
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("vbat_meter_type"), start);
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("bat_voltage_src"), end);
    TEST_ASSERT_EQUAL_UINT16(6, (uint16_t)(end - start + 1));

    TEST_ASSERT_TRUE(pgRegistryParamRange(profiles, &start, &end));
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("bat_cells"), start);
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("battery_capacity_unit"), end);
    TEST_ASSERT_EQUAL_UINT16(9, (uint16_t)(end - start + 1));

    TEST_ASSERT_TRUE(pgRegistryParamRange(adc, &start, &end));
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("vbat_adc_channel"), start);
    TEST_ASSERT_EQUAL_INT(findParamIndexByName("current_adc_channel"), end);
    TEST_ASSERT_EQUAL_UINT16(2, (uint16_t)(end - start + 1));

    TEST_ASSERT_EQUAL_UINT16(13, pgRegistrySize(meters));
    TEST_ASSERT_EQUAL_UINT16(22, pgRegistrySize(profiles));
    TEST_ASSERT_EQUAL_UINT16(2, pgRegistrySize(adc));
}

static bool runCommand(uint16_t cmd, const uint8_t *payload, int payloadLen,
                       uint8_t *reply, int replySize, int *replyLen)
{
    mspPacket_t request;

    memset(&request, 0, sizeof(request));
    request.cmd = cmd;
    request.dataSize = (uint16_t)payloadLen;
    if (payloadLen > 0 && payload != NULL) {
        memcpy(request.payload, payload, (size_t)payloadLen);
    }
    return mspFcHandle(&request, reply, replySize, replyLen);
}

static bool runAccepted(uint16_t cmd, const uint8_t *payload, int payloadLen)
{
    uint8_t reply[256];
    int replyLen = -1;
    bool accepted = runCommand(cmd, payload, payloadLen, reply,
                               (int)sizeof(reply), &replyLen);

    if (accepted) {
        TEST_ASSERT_EQUAL_INT(0, replyLen);
    }
    return accepted;
}

#define TEST_PITOT_CALIBRATION_MS 4000u

/*
 * Feed one MSPv2 native airspeed frame through the shared parser, matching the
 * sensor wire format (main/protocol/msp/AGENTS.md), then let the sensor layer
 * consume it.
 */
static void feedPitot(float diffPressurePa)
{
    mspSensorAirspeedMessage_t message;
    uint8_t header[5] = {
        0x00,
        (uint8_t)(MSP2_SENSOR_AIRSPEED & 0xFF),
        (uint8_t)(MSP2_SENSOR_AIRSPEED >> 8),
        (uint8_t)sizeof(message),
        0x00,
    };
    uint8_t crc;

    memset(&message, 0, sizeof(message));
    message.diffPressurePa = diffPressurePa;
    message.temperature = 3135;

    crc = mspCrc8DvbS2(0, header, (int)sizeof(header));
    crc = mspCrc8DvbS2(crc, (const uint8_t *)&message, (int)sizeof(message));

    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    for (size_t i = 0; i < sizeof(header); i++) {
        mspProcessByte(header[i]);
    }
    for (size_t i = 0; i < sizeof(message); i++) {
        mspProcessByte(((const uint8_t *)&message)[i]);
    }
    mspProcessByte(crc);
    mspSensorProcess();
}

static void calibratePitot(void)
{
    s_nowMs = 0;
    feedPitot(0.0f);
    s_nowMs = TEST_PITOT_CALIBRATION_MS + 100u;
    feedPitot(0.0f);
}

static void test_box_names_use_inav_id(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP_BOXNAMES", mspFcCommandName(116));
    TEST_ASSERT_EQUAL_STRING("MSP_PIDNAMES", mspFcCommandName(117));
}

static void test_command_ids_are_unique(void)
{
    uint16_t count = mspFcCommandCount();

    TEST_ASSERT_TRUE(count > 0);
    for (uint16_t i = 0; i < count; i++) {
        uint16_t id = mspFcCommandIdAt(i);

        TEST_ASSERT_NOT_EQUAL(MSP_FC_COMMAND_NONE, id);
        for (uint16_t j = (uint16_t)(i + 1); j < count; j++) {
            TEST_ASSERT_NOT_EQUAL(id, mspFcCommandIdAt(j));
        }
    }
    TEST_ASSERT_EQUAL_HEX16(MSP_FC_COMMAND_NONE, mspFcCommandIdAt(count));
}

static void test_inav_analog_payload(void)
{
    const uint8_t expected[] = {
        0x00,
        0xEC, 0x04,
        0xFA, 0x00,
        0x4E, 0x0C, 0x00, 0x00,
        0x2A, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00,
        0x4D, 0x00,
    };

    s_analogValid = true;
    s_analog.vbatDeciVolt = 126;
    s_analog.ampsCentiAmp = 250;
    s_analog.mahDrawn = 42;
    s_analog.rssi = 77;
    expectReply(0x2002, expected, (int)sizeof(expected));
}

static void test_inav_analog_absent_is_zero(void)
{
    const uint8_t expected[24] = {0};

    expectReply(0x2002, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_without_sensor_is_zero(void)
{
    const uint8_t expected[4] = {0};

    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_after_calibration(void)
{
    const uint8_t expected[] = {0xC8, 0x00, 0x00, 0x00};

    calibratePitot();
    /*
     * Converge the PT1 filter at the existing control-slot rate; the next
     * airspeed reply must use the filtered pressure, not the raw step.
     */
    for (int i = 0; i < 200; i++) {
        s_nowMs = TEST_PITOT_CALIBRATION_MS + 200u + (uint32_t)i * 100u;
        feedPitot(2.46f);
        mspSensorUpdate();
    }
    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_inav_air_speed_stale_is_zero(void)
{
    const uint8_t expected[4] = {0};

    calibratePitot();
    s_nowMs = TEST_PITOT_CALIBRATION_MS + 200u;
    feedPitot(2.45f);
    s_nowMs += 600u;
    expectReply(0x2009, expected, (int)sizeof(expected));
}

static void test_rx_config_payload(void)
{
    uint8_t expected[24];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0x06;
    expected[1] = 0x6C;  /* max_check = 1900 */
    expected[2] = 0x07;
    expected[3] = 0xDC;
    expected[4] = 0x05;
    expected[5] = 0x4C;  /* min_check = 1100 */
    expected[6] = 0x04;
    expected[8] = 0x75;  /* rx_min_usec = 885 */
    expected[9] = 0x03;
    expected[10] = 0x43; /* rx_max_usec = 2115 */
    expected[11] = 0x08;
    expected[23] = 0x01;

    expectReply(44, expected, (int)sizeof(expected));
}

static void buildRxConfigPayload(uint8_t *payload)
{
    memset(payload, 0, 24);
    payload[0] = 4;
    payload[1] = 0x6C;  /* max_check = 1900 */
    payload[2] = 0x07;
    payload[3] = 0xDC;
    payload[4] = 0x05;
    payload[5] = 0xB0;  /* min_check = 1200 */
    payload[6] = 0x04;
    payload[8] = 0xE8;  /* rx_min_usec = 1000 */
    payload[9] = 0x03;
    payload[10] = 0xD0; /* rx_max_usec = 2000 */
    payload[11] = 0x07;
    payload[23] = 1;
}

static void test_set_rx_config_writes_each_field_to_its_parameter(void)
{
    uint8_t payload[24];
    int32_t provider = -1;
    int32_t receiverType = -1;
    int32_t value = -1;
    uint8_t reply[32];

    buildRxConfigPayload(payload);
    payload[23] = 0;
    TEST_ASSERT_TRUE(runAccepted(45, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &provider));
    TEST_ASSERT_EQUAL_INT(1, provider);
    TEST_ASSERT_TRUE(paramGet("receiver_type", &receiverType));
    TEST_ASSERT_EQUAL_INT(0, receiverType);

    payload[23] = 1;
    TEST_ASSERT_TRUE(runAccepted(45, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("receiver_type", &receiverType));
    TEST_ASSERT_EQUAL_INT(1, receiverType);

    TEST_ASSERT_TRUE(paramGet("min_check", &value));
    TEST_ASSERT_EQUAL_INT(1200, value);
    TEST_ASSERT_TRUE(paramGet("max_check", &value));
    TEST_ASSERT_EQUAL_INT(1900, value);
    TEST_ASSERT_TRUE(paramGet("rx_min_usec", &value));
    TEST_ASSERT_EQUAL_INT(1000, value);
    TEST_ASSERT_TRUE(paramGet("rx_max_usec", &value));
    TEST_ASSERT_EQUAL_INT(2000, value);

    TEST_ASSERT_EQUAL_INT(24, runRequest(44, NULL, 0, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(0x6C, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(0x07, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0xB0, reply[5]);
    TEST_ASSERT_EQUAL_HEX8(0x04, reply[6]);
    TEST_ASSERT_EQUAL_HEX8(0xE8, reply[8]);
    TEST_ASSERT_EQUAL_HEX8(0x03, reply[9]);
    TEST_ASSERT_EQUAL_HEX8(0xD0, reply[10]);
    TEST_ASSERT_EQUAL_HEX8(0x07, reply[11]);

    /* JETIEXBUS: iNav serialrx enum 5 maps to local provider 3 and back. */
    buildRxConfigPayload(payload);
    payload[0] = 5;
    TEST_ASSERT_TRUE(runAccepted(45, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &provider));
    TEST_ASSERT_EQUAL_INT(3, provider);
    TEST_ASSERT_EQUAL_INT(24, runRequest(44, NULL, 0, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8(5, reply[0]);
}

static void test_set_rx_config_rejects_invalid_frames(void)
{
    uint8_t payload[24];

    buildRxConfigPayload(payload);
    TEST_ASSERT_FALSE(runAccepted(45, payload, 23));

    payload[0] = 0;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));

    buildRxConfigPayload(payload);
    payload[0] = 3; /* iNav SUMD; only JETIEXBUS is iNav 5 */
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));

    buildRxConfigPayload(payload);
    payload[8] = 0xBC;
    payload[9] = 0x02;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));

    buildRxConfigPayload(payload);
    payload[1] = 0xB0;  /* max_check = 1200, min_check = 1200 */
    payload[2] = 0x04;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));

    buildRxConfigPayload(payload);
    payload[8] = 0xD0;  /* rx_min_usec = 2000, rx_max_usec = 2000 */
    payload[9] = 0x07;
    TEST_ASSERT_FALSE(runAccepted(45, payload, (int)sizeof(payload)));
}

static void snapshotBatteryParams(int32_t *values)
{
    for (int i = 0; i < BATTERY_PARAM_COUNT; i++) {
        TEST_ASSERT_TRUE(paramGet(s_batteryParamNames[i], &values[i]));
    }
}

static void assertBatteryParamsUnchanged(const int32_t *before)
{
    int32_t now = 0;

    for (int i = 0; i < BATTERY_PARAM_COUNT; i++) {
        TEST_ASSERT_TRUE(paramGet(s_batteryParamNames[i], &now));
        TEST_ASSERT_EQUAL_INT32(before[i], now);
    }
}

static void buildBatteryConfigPayload(uint8_t *payload)
{
    memset(payload, 0, 29);
    payload[0] = 0xB8;
    payload[1] = 0x0B;  /* vbat_scale 3000 */
    payload[2] = 1;     /* SAG_COMP */
    payload[3] = 4;     /* cells */
    payload[4] = 0xAE;
    payload[5] = 0x01;  /* cellDetect 430 */
    payload[6] = 0x54;
    payload[7] = 0x01;  /* cellMin 340 */
    payload[8] = 0xA9;
    payload[9] = 0x01;  /* cellMax 425 */
    payload[10] = 0x68;
    payload[11] = 0x01; /* cellWarning 360 */
    payload[12] = 0x0C;
    payload[13] = 0xFE; /* current offset -500 */
    payload[14] = 0x90;
    payload[15] = 0x01; /* current scale 400 */
    payload[16] = 0x88;
    payload[17] = 0x13; /* capacity 5000 */
    payload[20] = 0xA0;
    payload[21] = 0x0F; /* warning 4000 */
    payload[24] = 0xB8;
    payload[25] = 0x0B; /* critical 3000 */
    payload[28] = 1;    /* MWH */
}

static void test_battery_config_legacy_is_unregistered(void)
{
    uint8_t reply[16];
    int replyLen = -1;
    const uint8_t expected32[] = {'$', 'M', '!', 0x00, 0x20, 0x20};
    const uint8_t expected33[] = {'$', 'M', '!', 0x00, 0x21, 0x21};

    TEST_ASSERT_NULL(mspFcCommandName(32));
    TEST_ASSERT_NULL(mspFcCommandName(33));
    TEST_ASSERT_FALSE(runCommand(32, NULL, 0, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_FALSE(runCommand(33, NULL, 0, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    TEST_ASSERT_EQUAL_INT(6, mspEncodeErrorPacket(32, 0, reply,
                                                  (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected32, reply, 6);
    TEST_ASSERT_EQUAL_INT(6, mspEncodeErrorPacket(33, 0, reply,
                                                  (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected33, reply, 6);
}

static void test_inav_misc_payload(void)
{
    uint8_t expected[41];

    TEST_ASSERT_TRUE(paramSet("gps_sbas_mode", 6, NULL));
    memset(expected, 0, sizeof(expected));
    expected[0] = 0xDC;
    expected[1] = 0x05;
    expected[4] = 0xD0;
    expected[5] = 0x07;
    expected[6] = 0xE8;
    expected[7] = 0x03;
    expected[8] = 0xE8;
    expected[9] = 0x03; /* default failsafe_throttle 1000 */
    expected[10] = 0x00; /* gps_provider default is UBLOX (0) */
    expected[12] = 0x06; /* gps_sbas_mode default NONE */
    expected[16] = 0x34;
    expected[17] = 0x04; /* vbat_scale 1076 */
    expected[20] = 0xA9;
    expected[21] = 0x01; /* cellDetect 425 */
    expected[22] = 0x4A;
    expected[23] = 0x01; /* cellMin 330 */
    expected[24] = 0xA4;
    expected[25] = 0x01; /* cellMax 420 */
    expected[26] = 0x5E;
    expected[27] = 0x01; /* cellWarning 350 */

    expectReply(0x2003, expected, (int)sizeof(expected));

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, NULL));
    expected[10] = 0x03; /* NMEA */
    expectReply(0x2003, expected, (int)sizeof(expected));
}

static void buildInavMiscPayload(uint8_t *payload)
{
    memset(payload, 0, 41);
    payload[4] = 0x3A;
    payload[5] = 0x07;
    payload[6] = 0x4C;
    payload[7] = 0x04;
}

static void buildInavMiscBatteryPayload(uint8_t *payload)
{
    uint8_t battery[29];

    buildBatteryConfigPayload(battery);
    buildInavMiscPayload(payload);
    memcpy(&payload[16], &battery[0], 12);
    memcpy(&payload[28], &battery[16], 12);
    payload[40] = battery[28];
}

static void test_set_inav_misc_persists_throttle_range(void)
{
    uint8_t payload[41];
    uint8_t battery[29];
    int32_t value = 0;

    buildInavMiscBatteryPayload(payload);
    TEST_ASSERT_TRUE(runAccepted(0x2004, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("pwm_max_us", &value));
    TEST_ASSERT_EQUAL_INT(1850, value);
    TEST_ASSERT_TRUE(paramGet("pwm_min_us", &value));
    TEST_ASSERT_EQUAL_INT(1100, value);

    TEST_ASSERT_TRUE(paramGet("vbat_scale", &value));
    TEST_ASSERT_EQUAL_INT(3000, value);
    TEST_ASSERT_TRUE(paramGet("bat_voltage_src", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("bat_cells", &value));
    TEST_ASSERT_EQUAL_INT(4, value);
    TEST_ASSERT_EQUAL_UINT32(5000, batteryProfiles[0].capacity.value);
    TEST_ASSERT_EQUAL_UINT8(1, batteryProfiles[0].capacity.unit);

    buildBatteryConfigPayload(battery);
    /* MSP2_INAV_MISC carries no current calibration; the reply reports the
     * parameter-table defaults. */
    battery[12] = 0x01;
    battery[13] = 0x00;
    battery[14] = 0x78;
    battery[15] = 0x01;
    expectReply(0x2005, battery, (int)sizeof(battery));
}

static void test_set_inav_misc_rejects_invalid_frames(void)
{
    uint8_t payload[41];
    uint8_t valid[41];
    int32_t before[BATTERY_PARAM_COUNT];

    buildInavMiscPayload(payload);
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 40));

    payload[4] = 0x34;
    payload[5] = 0x08;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscPayload(payload);
    payload[6] = 0x00;
    payload[7] = 0x00;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));

    buildInavMiscBatteryPayload(valid);
    TEST_ASSERT_TRUE(runAccepted(0x2004, valid, (int)sizeof(valid)));
    snapshotBatteryParams(before);

    buildInavMiscBatteryPayload(payload);
    payload[18] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));
    assertBatteryParamsUnchanged(before);

    buildInavMiscBatteryPayload(payload);
    payload[40] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));
    assertBatteryParamsUnchanged(before);

    buildInavMiscPayload(payload);
    payload[13] = 19;
    TEST_ASSERT_FALSE(runAccepted(0x2004, payload, 41));
    assertBatteryParamsUnchanged(before);
}

static void test_inav_misc2_payload(void)
{
    uint8_t expected[10];

    memset(expected, 0, sizeof(expected));
    expected[0] = 12;
    expected[8] = 50;

    s_nowMs = 12345;
    s_rcCount = 4;
    s_rcUs[RC_CHANNEL_THROTTLE] = 1500;
    expectReply(0x203A, expected, (int)sizeof(expected));
}

static void test_inav_battery_config_payload(void)
{
    uint8_t expected[29];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0x34;
    expected[1] = 0x04; /* vbat_scale 1076 */
    expected[12] = 0x01;
    expected[13] = 0x00; /* current offset 1 mV */
    expected[14] = 0x78;
    expected[15] = 0x01; /* current scale 376 */
    expected[4] = 0xA9;
    expected[5] = 0x01; /* cellDetect 425 */
    expected[6] = 0x4A;
    expected[7] = 0x01; /* cellMin 330 */
    expected[8] = 0xA4;
    expected[9] = 0x01; /* cellMax 420 */
    expected[10] = 0x5E;
    expected[11] = 0x01; /* cellWarning 350 */

    expectReply(0x2005, expected, (int)sizeof(expected));
}

static void test_set_inav_battery_config_persists(void)
{
    uint8_t payload[29];
    int32_t value = 0;

    buildBatteryConfigPayload(payload);
    TEST_ASSERT_TRUE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    expectReply(0x2005, payload, (int)sizeof(payload));

    TEST_ASSERT_TRUE(paramGet("vbat_scale", &value));
    TEST_ASSERT_EQUAL_INT(3000, value);
    TEST_ASSERT_TRUE(paramGet("bat_voltage_src", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("bat_cells", &value));
    TEST_ASSERT_EQUAL_INT(4, value);
    TEST_ASSERT_TRUE(paramGet("vbat_cell_detect_voltage", &value));
    TEST_ASSERT_EQUAL_INT(430, value);
    TEST_ASSERT_TRUE(paramGet("vbat_min_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT(340, value);
    TEST_ASSERT_TRUE(paramGet("vbat_max_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT(425, value);
    TEST_ASSERT_TRUE(paramGet("vbat_warning_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT(360, value);
    TEST_ASSERT_TRUE(paramGet("current_meter_offset", &value));
    TEST_ASSERT_EQUAL_INT32(-500, value);
    TEST_ASSERT_TRUE(paramGet("current_meter_scale", &value));
    TEST_ASSERT_EQUAL_INT32(400, value);
    TEST_ASSERT_EQUAL_UINT32(5000, batteryProfiles[0].capacity.value);
    TEST_ASSERT_EQUAL_UINT32(4000, batteryProfiles[0].capacity.warning);
    TEST_ASSERT_EQUAL_UINT32(3000, batteryProfiles[0].capacity.critical);
    TEST_ASSERT_EQUAL_UINT8(1, batteryProfiles[0].capacity.unit);
}

static void test_set_inav_battery_config_rejects_without_change(void)
{
    uint8_t payload[29];
    int32_t before[BATTERY_PARAM_COUNT];

    buildBatteryConfigPayload(payload);
    TEST_ASSERT_TRUE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    snapshotBatteryParams(before);

    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, 28));
    assertBatteryParamsUnchanged(before);

    payload[2] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    assertBatteryParamsUnchanged(before);

    payload[2] = 0xFF;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    assertBatteryParamsUnchanged(before);

    payload[2] = 1;
    payload[28] = 2;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    assertBatteryParamsUnchanged(before);

    payload[28] = 0xFF;
    TEST_ASSERT_FALSE(runAccepted(0x2006, payload, (int)sizeof(payload)));
    assertBatteryParamsUnchanged(before);
}

static void test_select_battery_profile_accepts_indexes(void)
{
    uint8_t index;

    for (index = 0; index <= 2; index++) {
        TEST_ASSERT_TRUE(runAccepted(0x2018, &index, 1));
    }
    index = 3;
    TEST_ASSERT_FALSE(runAccepted(0x2018, &index, 1));
    index = 0;
    TEST_ASSERT_FALSE(runAccepted(0x2018, &index, 0));
    TEST_ASSERT_FALSE(runAccepted(0x2018, &index, 2));
}

/*
 * 0x2018 is a selector, so its read-back is the capacity triple that
 * MSP2_INAV_BATTERY_CONFIG (0x2005) projects from the active profile.
 */
static void test_select_battery_profile_projects_active_capacity(void)
{
    const uint8_t select1 = 1;
    uint8_t reply[64];
    int replyLen;

    batteryProfiles[0].capacity.value = 5000;
    batteryProfiles[0].capacity.warning = 4000;
    batteryProfiles[0].capacity.critical = 3000;
    batteryProfiles[0].capacity.unit = 0;
    batteryProfiles[1].capacity.value = 0x11223344;
    batteryProfiles[1].capacity.warning = 0x55667788;
    batteryProfiles[1].capacity.critical = 0x99AABBCC;
    batteryProfiles[1].capacity.unit = 1;

    TEST_ASSERT_TRUE(runAccepted(0x2018, &select1, 1));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_battery_profile_index);
    TEST_ASSERT_EQUAL_INT(1, s_saveCallCount);

    replyLen = runRequest(0x2005, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(29, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0x44, reply[16]);
    TEST_ASSERT_EQUAL_HEX8(0x33, reply[17]);
    TEST_ASSERT_EQUAL_HEX8(0x22, reply[18]);
    TEST_ASSERT_EQUAL_HEX8(0x11, reply[19]);
    TEST_ASSERT_EQUAL_HEX8(0x88, reply[20]);
    TEST_ASSERT_EQUAL_HEX8(0x77, reply[21]);
    TEST_ASSERT_EQUAL_HEX8(0x66, reply[22]);
    TEST_ASSERT_EQUAL_HEX8(0x55, reply[23]);
    TEST_ASSERT_EQUAL_HEX8(0xCC, reply[24]);
    TEST_ASSERT_EQUAL_HEX8(0xBB, reply[25]);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[26]);
    TEST_ASSERT_EQUAL_HEX8(0x99, reply[27]);
    TEST_ASSERT_EQUAL_HEX8(1, reply[28]);
}

static void test_current_meter_config_round_trip(void)
{
    uint8_t payload[7] = {0x90, 0x01, 0x0C, 0xFE, 0x02, 0xDC, 0x05};

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_CURRENT_METER_CONFIG, payload,
                                 (int)sizeof(payload)));
    expectReply(MSP_FC_CURRENT_METER_CONFIG, payload, (int)sizeof(payload));

    {
        int32_t value = 0;

        TEST_ASSERT_TRUE(paramGet("current_meter_scale", &value));
        TEST_ASSERT_EQUAL_INT32(400, value);
        TEST_ASSERT_TRUE(paramGet("current_meter_offset", &value));
        TEST_ASSERT_EQUAL_INT32(-500, value);
        TEST_ASSERT_TRUE(paramGet("current_meter_type", &value));
        TEST_ASSERT_EQUAL_INT32(2, value);
    }
    TEST_ASSERT_EQUAL_UINT32(1500, batteryProfiles[0].capacity.value);

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CURRENT_METER_CONFIG, payload, 6));
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CURRENT_METER_CONFIG, payload, 8));
    payload[4] = 6;
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_CURRENT_METER_CONFIG, payload,
                                  (int)sizeof(payload)));
}

static void test_arming_config_payload(void)
{
    const uint8_t expected[2] = {0, 0};

    expectReply(61, expected, (int)sizeof(expected));
}

static void test_set_arming_config_validates(void)
{
    const uint8_t accepted[2] = {0, 1};
    const uint8_t rejected[2] = {0, 2};

    TEST_ASSERT_TRUE(runAccepted(62, accepted, (int)sizeof(accepted)));
    TEST_ASSERT_FALSE(runAccepted(62, rejected, (int)sizeof(rejected)));
    TEST_ASSERT_FALSE(runAccepted(62, accepted, 1));
}

static void test_board_alignment_payload(void)
{
    const uint8_t expected[6] = {0};

    expectReply(38, expected, (int)sizeof(expected));
}

static void test_set_board_alignment_validates(void)
{
    const uint8_t payload[6] = {0};
    const uint8_t written[6] = {0x84, 0x03, 0x00, 0x00, 0x2C, 0x01};
    int32_t value = 0;

    TEST_ASSERT_TRUE(runAccepted(39, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(39, payload, 5));

    TEST_ASSERT_TRUE(runAccepted(39, written, (int)sizeof(written)));
    expectReply(38, written, (int)sizeof(written));
    TEST_ASSERT_TRUE(paramGet("align_board_roll", &value));
    TEST_ASSERT_EQUAL_INT(900, value);
    TEST_ASSERT_TRUE(paramGet("align_board_pitch", &value));
    TEST_ASSERT_EQUAL_INT(0, value);
    TEST_ASSERT_TRUE(paramGet("align_board_yaw", &value));
    TEST_ASSERT_EQUAL_INT(300, value);
}

static void test_sensor_alignment_payload(void)
{
    const uint8_t expected[4] = {0};

    expectReply(MSP_FC_SENSOR_ALIGNMENT, expected, (int)sizeof(expected));
}

static void test_advanced_config_payload(void)
{
    /* [3]=motor_pwm_protocol (0 STANDARD), [4..5]=motor_pwm_rate (16000,
     * 0x3E80), [6..7]=servo_pwm_rate (50), [8]=0 (iNav fc_msp.c:1221-1229). */
    const uint8_t expected[] = {1, 1, 1, 0, 0x80, 0x3E, 0x32, 0x00, 0};

    expectReply(MSP_FC_ADVANCED_CONFIG, expected, (int)sizeof(expected));
}

static void test_advanced_config_write_updates_parameters(void)
{
    uint8_t request[9] = {1, 1, 1, 2, 0x10, 0x27, 0x4A, 0x01, 0};
    uint8_t reply[8];
    int32_t value = 0;

    TEST_ASSERT_EQUAL_INT(0, runRequest(91, request,
                                        sizeof(request), reply,
                                        sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("motor_pwm_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("motor_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(10000, value);
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(330, value);

    TEST_ASSERT_EQUAL_INT(-1, runRequest(91, request, 8,
                                         reply, sizeof(reply)));
}

static void test_vtx_config_payload(void)
{
    const uint8_t expected[] = {0xFF};

    expectReply(MSP_FC_VTX_CONFIG, expected, (int)sizeof(expected));
}

static void test_current_meter_config_payload(void)
{
    const uint8_t expected[7] = {
        0x78, 0x01, 0x01, 0x00, 0x01, 0x00, 0x00,
    };

    expectReply(MSP_FC_CURRENT_METER_CONFIG, expected, (int)sizeof(expected));
}

static void snapshotSensorParams(int32_t *values)
{
    for (int i = 0; i < SENSOR_PARAM_COUNT; i++) {
        TEST_ASSERT_TRUE(paramGet(s_sensorParamNames[i], &values[i]));
    }
}

static void assertSensorParamsUnchanged(const int32_t *before)
{
    int32_t now = 0;

    for (int i = 0; i < SENSOR_PARAM_COUNT; i++) {
        TEST_ASSERT_TRUE(paramGet(s_sensorParamNames[i], &now));
        TEST_ASSERT_EQUAL_INT32(before[i], now);
    }
}

static void test_sensor_config_payload(void)
{
    const uint8_t expected[] = {1, 1, 1, 6, 0, 0};

    expectReply(96, expected, (int)sizeof(expected));
}

static void test_sensor_config_reads_parameters(void)
{
    const uint8_t expected[] = {11, 2, 7, 6, 0, 0};

    TEST_ASSERT_TRUE(paramSet("acc_hardware", 11, NULL));
    TEST_ASSERT_TRUE(paramSet("baro_hardware", 2, NULL));
    TEST_ASSERT_TRUE(paramSet("mag_hardware", 7, NULL));
    TEST_ASSERT_TRUE(paramSet("i2c_speed", 3, NULL));
    expectReply(96, expected, (int)sizeof(expected));
}

static void test_set_sensor_config_persists(void)
{
    const uint8_t payload[6] = {11, 2, 7, 6, 0, 0};
    int32_t value = 0;

    TEST_ASSERT_TRUE(runAccepted(97, payload, (int)sizeof(payload)));
    TEST_ASSERT_TRUE(paramGet("acc_hardware", &value));
    TEST_ASSERT_EQUAL_INT32(11, value);
    TEST_ASSERT_TRUE(paramGet("baro_hardware", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("mag_hardware", &value));
    TEST_ASSERT_EQUAL_INT32(7, value);
    TEST_ASSERT_TRUE(paramGet("pitot_hardware", &value));
    TEST_ASSERT_EQUAL_INT32(6, value);
    expectReply(96, payload, (int)sizeof(payload));
}

static void test_set_sensor_config_validates(void)
{
    const uint8_t payload[6] = {1, 1, 1, 6, 0, 0};

    TEST_ASSERT_TRUE(runAccepted(97, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(97, payload, 5));
}

static void test_set_sensor_config_rejects_unsupported_ids(void)
{
    static const uint8_t k_bad[][6] = {
        {12, 1, 1, 6, 0, 0}, /* acc: ACC_FAKE is not driven */
        {1, 3, 1, 6, 0, 0},  /* baro: no MS5611 driver */
        {1, 1, 5, 6, 0, 0},  /* mag: no AK8963 selection path */
        {1, 1, 1, 2, 0, 0},  /* pitot: no MS4525 driver */
        {1, 1, 1, 6, 1, 0},  /* rangefinder: no driver */
        {1, 1, 1, 6, 0, 1},  /* opflow: no driver */
    };
    int32_t before[SENSOR_PARAM_COUNT];

    snapshotSensorParams(before);
    for (size_t i = 0; i < sizeof(k_bad) / sizeof(k_bad[0]); ++i) {
        TEST_ASSERT_FALSE(runAccepted(97, k_bad[i], 6));
        assertSensorParamsUnchanged(before);
    }
}

static void test_sensor_params_registered(void)
{
    const pgRegistryEntry_t *group = pgRegistryFind(2003);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(group);
    TEST_ASSERT_EQUAL_STRING("sensor_hardware", group->name);
    for (int i = 0; i < SENSOR_PARAM_COUNT; i++) {
        TEST_ASSERT_EQUAL_PTR(group,
                              pgRegistryFindByParam(s_sensorParamNames[i]));
    }
    TEST_ASSERT_TRUE(pgRegistryParamRange(group, &start, &end));
    TEST_ASSERT_EQUAL_INT(SENSOR_PARAM_COUNT, (int)(end - start) + 1);
}

static void snapshotParamNames(const char *const *names, int count,
                               int32_t *values)
{
    for (int i = 0; i < count; i++) {
        TEST_ASSERT_TRUE(paramGet(names[i], &values[i]));
    }
}

static void assertParamNamesUnchanged(const char *const *names, int count,
                                      const int32_t *before)
{
    int32_t now = 0;

    for (int i = 0; i < count; i++) {
        TEST_ASSERT_TRUE(paramGet(names[i], &now));
        TEST_ASSERT_EQUAL_INT32(before[i], now);
    }
}

static void buildFailsafeFrame(uint8_t *frame)
{
    memset(frame, 0, FAILSAFE_CONFIG_SIZE);
    frame[0] = 5;
    frame[1] = 100;
    putWireU16(&frame[2], 1500);
    frame[4] = 0;
    putWireU16(&frame[5], 10);
    frame[7] = 2;
    frame[8] = 3;
    putWireI16(&frame[9], -100);
    putWireI16(&frame[11], 50);
    putWireI16(&frame[13], 25);
    putWireU16(&frame[15], 60);
    putWireU16(&frame[17], 1234);
    frame[19] = 2;
}

static void test_channel_map_default_is_aetr(void)
{
    const uint8_t expected[] = {0, 1, 3, 2};

    expectReply(MSP_FC_RX_MAP, expected, (int)sizeof(expected));
}

static void test_set_channel_map_writes_channel_map(void)
{
    const uint8_t request[] = {1, 0, 3, 2};
    const uint8_t expected[] = {1, 0, 3, 2};

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_RX_MAP, request,
                                 (int)sizeof(request)));
    expectReply(MSP_FC_RX_MAP, expected, (int)sizeof(expected));
    /* AERT wire is written directly: {A=2,E=1,R=4,T=3}. */
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);
    /* MSP covers the four non-aux positions; aux keeps its defaults. */
    TEST_ASSERT_EQUAL_UINT8(5, rxInputConfig.channelMap[4]);
    TEST_ASSERT_EQUAL_UINT8(6, rxInputConfig.channelMap[5]);
    TEST_ASSERT_EQUAL_UINT8(7, rxInputConfig.channelMap[6]);
    TEST_ASSERT_EQUAL_UINT8(8, rxInputConfig.channelMap[7]);
}

static void test_set_channel_map_is_direct_rcmap(void)
{
    const uint8_t request[] = {3, 2, 1, 0};
    const uint8_t expected[] = {3, 2, 1, 0};

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_RX_MAP, request,
                                 (int)sizeof(request)));
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[3]);
    expectReply(MSP_FC_RX_MAP, expected, (int)sizeof(expected));
}


static void test_set_channel_map_aetr_round_trip(void)
{
    const uint8_t request[] = {0, 1, 3, 2}; /* Configurator RC_MAP for AETR */
    const uint8_t expected[] = {0, 1, 3, 2};

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_RX_MAP, request,
                                 (int)sizeof(request)));
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);
    expectReply(MSP_FC_RX_MAP, expected, (int)sizeof(expected));
}

static void test_set_channel_map_rejects_out_of_range(void)
{
    const uint8_t request[] = {0, 1, 2, 4};
    static const uint8_t expectedMap[RX_MAP_COUNT] = {
        1u, 2u, 4u, 3u, 5u, 6u, 7u, 8u
    };

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_RX_MAP, request,
                                  (int)sizeof(request)));
    for (uint8_t i = 0; i < RX_MAP_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedMap[i], rxInputConfig.channelMap[i]);
    }
}

static void test_set_channel_map_rejects_wrong_length(void)
{
    const uint8_t request[] = {0, 1, 2};
    static const uint8_t expectedMap[RX_MAP_COUNT] = {
        1u, 2u, 4u, 3u, 5u, 6u, 7u, 8u
    };

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_RX_MAP, request,
                                  (int)sizeof(request)));
    for (uint8_t i = 0; i < RX_MAP_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(expectedMap[i], rxInputConfig.channelMap[i]);
    }
}

static void test_rssi_config_default(void)
{
    const uint8_t expected[] = {0};

    expectReply(MSP_FC_RSSI_CONFIG, expected, (int)sizeof(expected));
}

static void test_set_rssi_config_persists(void)
{
    const uint8_t channel18[] = {18};
    const uint8_t channel19[] = {19};
    const uint8_t twoBytes[] = {5, 0};
    const uint8_t expected[] = {18};
    int32_t value = 0;

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_RSSI_CONFIG, channel18,
                                 (int)sizeof(channel18)));
    expectReply(MSP_FC_RSSI_CONFIG, expected, (int)sizeof(expected));
    TEST_ASSERT_TRUE(paramGet("rssi_channel", &value));
    TEST_ASSERT_EQUAL_INT32(18, value);

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_RSSI_CONFIG, channel19,
                                  (int)sizeof(channel19)));
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_RSSI_CONFIG, twoBytes,
                                  (int)sizeof(twoBytes)));
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_RSSI_CONFIG, NULL, 0));
    TEST_ASSERT_TRUE(paramGet("rssi_channel", &value));
    TEST_ASSERT_EQUAL_INT32(18, value);
}

static void test_failsafe_config_default(void)
{
    const uint8_t expected[] = {
        0x05, 0xC8,             /* delay 5, off delay 200 */
        0xE8, 0x03,             /* throttle 1000 */
        0x00,                   /* was kill switch */
        0x00, 0x00,             /* throttle low delay 0 */
        0x00,                   /* procedure */
        0x05,                   /* recovery delay 5 */
        0x38, 0xFF,             /* fw roll angle -200 */
        0x64, 0x00,             /* fw pitch angle 100 */
        0xD3, 0xFF,             /* fw yaw rate -45 */
        0x32, 0x00,             /* stick threshold 50 */
        0x00, 0x00,             /* min distance 0 */
        0x01,                   /* min distance procedure */
    };

    expectReply(MSP_FC_FAILSAFE_CONFIG, expected, (int)sizeof(expected));
}

static void test_set_failsafe_config_round_trip(void)
{
    uint8_t frame[FAILSAFE_CONFIG_SIZE];
    int32_t value = 0;

    buildFailsafeFrame(frame);
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_FAILSAFE_CONFIG, frame,
                                 (int)sizeof(frame)));
    expectReply(MSP_FC_FAILSAFE_CONFIG, frame, (int)sizeof(frame));

    TEST_ASSERT_TRUE(paramGet("failsafe_delay", &value));
    TEST_ASSERT_EQUAL_INT32(5, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_off_delay", &value));
    TEST_ASSERT_EQUAL_INT32(100, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(1500, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_throttle_low_delay", &value));
    TEST_ASSERT_EQUAL_INT32(10, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_procedure", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_recovery_delay", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_fw_roll_angle", &value));
    TEST_ASSERT_EQUAL_INT32(-100, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_fw_pitch_angle", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_fw_yaw_rate", &value));
    TEST_ASSERT_EQUAL_INT32(25, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_stick_threshold", &value));
    TEST_ASSERT_EQUAL_INT32(60, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_min_distance", &value));
    TEST_ASSERT_EQUAL_INT32(1234, value);
    TEST_ASSERT_TRUE(paramGet("failsafe_min_distance_procedure", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
}

static void expectRejectedFailsafe(const uint8_t *frame, int length,
                                   const int32_t *before)
{
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_SET_FAILSAFE_CONFIG, frame, length));
    assertParamNamesUnchanged(s_failsafeParamNames, FAILSAFE_PARAM_COUNT,
                              before);
}

static void test_set_failsafe_config_rejects_without_change(void)
{
    uint8_t base[FAILSAFE_CONFIG_SIZE];
    uint8_t bad[FAILSAFE_CONFIG_SIZE];
    int32_t before[FAILSAFE_PARAM_COUNT];

    buildFailsafeFrame(base);
    snapshotParamNames(s_failsafeParamNames, FAILSAFE_PARAM_COUNT, before);

    expectRejectedFailsafe(base, 19, before);
    expectRejectedFailsafe(base, 21, before);
    expectRejectedFailsafe(NULL, 0, before);

    memcpy(bad, base, sizeof(bad));
    bad[0] = 201;
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    bad[1] = 201;
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireU16(&bad[2], 999);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireU16(&bad[2], 2001);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireU16(&bad[5], 301);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    bad[7] = 4;
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    bad[8] = 201;
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireI16(&bad[9], 801);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireI16(&bad[11], -801);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireI16(&bad[13], 1001);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireU16(&bad[15], 501);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    putWireU16(&bad[17], 65001);
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);

    memcpy(bad, base, sizeof(bad));
    bad[19] = 4;
    expectRejectedFailsafe(bad, (int)sizeof(bad), before);
}

static void test_rx_display_group_registered(void)
{
    const pgRegistryEntry_t *group = pgRegistryFind(2011);
    const pgRegistryEntry_t *failsafeGroup = pgRegistryFind(1);
    const pgRegistryEntry_t *rxGroup = pgRegistryFind(24);
    uint16_t start = 0;
    uint16_t end = 0;

    TEST_ASSERT_NOT_NULL(group);
    TEST_ASSERT_EQUAL_STRING("rx_display", group->name);
    for (int i = 0; i < RX_DISPLAY_PARAM_COUNT; i++) {
        TEST_ASSERT_EQUAL_PTR(group,
                              pgRegistryFindByParam(s_rxDisplayParamNames[i]));
    }
    TEST_ASSERT_TRUE(pgRegistryParamRange(group, &start, &end));
    TEST_ASSERT_EQUAL_INT(RX_DISPLAY_PARAM_COUNT, (int)(end - start) + 1);

    TEST_ASSERT_NOT_NULL(failsafeGroup);
    TEST_ASSERT_EQUAL_PTR(failsafeGroup,
                          pgRegistryFindByParam("failsafe_delay"));
    TEST_ASSERT_EQUAL_PTR(failsafeGroup,
                          pgRegistryFindByParam("failsafe_fw_roll_angle"));
    TEST_ASSERT_EQUAL_PTR(failsafeGroup,
                          pgRegistryFindByParam("failsafe_mission_delay"));
    TEST_ASSERT_TRUE(pgRegistryParamRange(failsafeGroup, &start, &end));
    TEST_ASSERT_EQUAL_INT(12, (int)(end - start) + 1);

    TEST_ASSERT_NOT_NULL(rxGroup);
    TEST_ASSERT_EQUAL_PTR(rxGroup,
                          pgRegistryFindByParam("serialrx_provider"));
    TEST_ASSERT_EQUAL_PTR(rxGroup, pgRegistryFindByParam("serialrx_uart"));
}

/*
 * 0x2007 projects every wire-visible field of the active profile, in iNav's
 * order (fc_msp.c:694-714).  dynPID_on_YAW and fixedWingTauMs are absent from
 * the wire in iNav too.
 */
static void test_rate_profile_payload(void)
{
    const uint8_t expected[15] = {
        55,          /* throttle.rcMid8 */
        7,           /* throttle.rcExpo8 */
        23,          /* throttle.dynPID */
        0x34, 0x12,  /* throttle.pa_breakpoint 0x1234 */
        71,          /* stabilized.rcExpo8 */
        21,          /* stabilized.rcYawExpo8 */
        31, 32, 33,  /* stabilized.rates R/P/Y */
        41,          /* manual.rcExpo8 */
        42,          /* manual.rcYawExpo8 */
        51, 52, 53,  /* manual.rates R/P/Y */
    };

    controlRateProfiles[0].throttle.rcMid8 = 55;
    controlRateProfiles[0].throttle.rcExpo8 = 7;
    controlRateProfiles[0].throttle.dynPID = 23;
    controlRateProfiles[0].throttle.pa_breakpoint = 0x1234;
    controlRateProfiles[0].stabilized.rcExpo8 = 71;
    controlRateProfiles[0].stabilized.rcYawExpo8 = 21;
    controlRateProfiles[0].stabilized.rates[0] = 31;
    controlRateProfiles[0].stabilized.rates[1] = 32;
    controlRateProfiles[0].stabilized.rates[2] = 33;
    controlRateProfiles[0].manual.rcExpo8 = 41;
    controlRateProfiles[0].manual.rcYawExpo8 = 42;
    controlRateProfiles[0].manual.rates[0] = 51;
    controlRateProfiles[0].manual.rates[1] = 52;
    controlRateProfiles[0].manual.rates[2] = 53;
    setControlRateProfile(0);

    expectReply(0x2007, expected, (int)sizeof(expected));
}

/* Every in-range field of the 15-byte frame survives the write and read back. */
static void test_set_rate_profile_round_trip(void)
{
    const uint8_t payload[15] = {
        60, 9, 24, 0x2C, 0x01, 66, 26, 36, 46, 56, 46, 27, 96, 76, 86,
    };

    TEST_ASSERT_TRUE(runAccepted(0x2008, payload, (int)sizeof(payload)));
    TEST_ASSERT_FALSE(runAccepted(0x2008, payload, 14));

    expectReply(0x2007, payload, (int)sizeof(payload));
}

/* Writes land on systemConfig.current_profile_index, never on a fixed slot. */
static void test_set_rate_profile_follows_active_profile(void)
{
    const uint8_t payload[15] = {
        61, 11, 25, 0x10, 0x27, 68, 28, 38, 48, 58, 48, 29, 98, 78, 88,
    };

    systemConfig.current_profile_index = 1;
    TEST_ASSERT_TRUE(runAccepted(0x2008, payload, (int)sizeof(payload)));

    TEST_ASSERT_EQUAL_UINT8(61, controlRateProfiles[1].throttle.rcMid8);
    TEST_ASSERT_EQUAL_UINT8(68, controlRateProfiles[1].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(38, controlRateProfiles[1].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(88, controlRateProfiles[1].manual.rates[2]);
    TEST_ASSERT_EQUAL_UINT8(50, controlRateProfiles[0].throttle.rcMid8);
    TEST_ASSERT_EQUAL_UINT8(70, controlRateProfiles[0].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(20, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(100, controlRateProfiles[0].manual.rates[2]);
    expectReply(0x2007, payload, (int)sizeof(payload));

    systemConfig.current_profile_index = 0;
}

/* iNav clamps the wire rates on write: 4..180 roll/pitch, 1..180 yaw. */
static void test_set_rate_profile_clamps_rates(void)
{
    const uint8_t payload[15] = {
        50, 0, 0, 0xDC, 0x05, 70, 20, 0, 0, 0, 35, 20, 0, 0, 0,
    };

    TEST_ASSERT_TRUE(runAccepted(0x2008, payload, (int)sizeof(payload)));
    TEST_ASSERT_EQUAL_UINT8(4, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(4, controlRateProfiles[0].stabilized.rates[1]);
    TEST_ASSERT_EQUAL_UINT8(1, controlRateProfiles[0].stabilized.rates[2]);
    TEST_ASSERT_EQUAL_UINT8(4, controlRateProfiles[0].manual.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(1, controlRateProfiles[0].manual.rates[2]);
}

/* MSP_RC_TUNING projects the same profile; byte 0 is iNav's retired rcRate8. */
static void test_rc_tuning_projects_rate_profile(void)
{
    const uint8_t expected[11] = {
        100, 70, 20, 20, 20, 0, 50, 0, 0xDC, 0x05, 20,
    };

    expectReply(111, expected, (int)sizeof(expected));
}

static void test_set_rc_tuning_projects_and_ignores_rc_rate8(void)
{
    const uint8_t payload[11] = {
        77, 43, 45, 46, 47, 13, 62, 6, 0x10, 0x27, 31,
    };
    uint8_t expected[11];

    TEST_ASSERT_TRUE(runAccepted(204, payload, (int)sizeof(payload)));
    TEST_ASSERT_EQUAL_UINT8(43, controlRateProfiles[0].stabilized.rcExpo8);
    TEST_ASSERT_EQUAL_UINT8(45, controlRateProfiles[0].stabilized.rates[0]);
    TEST_ASSERT_EQUAL_UINT8(47, controlRateProfiles[0].stabilized.rates[2]);
    TEST_ASSERT_EQUAL_UINT8(13, controlRateProfiles[0].throttle.dynPID);
    TEST_ASSERT_EQUAL_UINT8(62, controlRateProfiles[0].throttle.rcMid8);
    TEST_ASSERT_EQUAL_UINT8(6, controlRateProfiles[0].throttle.rcExpo8);
    TEST_ASSERT_EQUAL_UINT16(0x2710,
                             controlRateProfiles[0].throttle.pa_breakpoint);
    TEST_ASSERT_EQUAL_UINT8(31, controlRateProfiles[0].stabilized.rcYawExpo8);

    expected[0] = 100;
    memcpy(&expected[1], &payload[1], sizeof(expected) - 1);
    expectReply(111, expected, (int)sizeof(expected));
}

#define MAP_MOTOR 0x00000004u
#define MAP_SERVO 0x00000008u
#define MAP_AUTO 0x0000000Cu
#define MAP_LED 0x01000000u
#define MAP_ZERO 0x00000000u

#if defined(CONFIG_TARGET_FC_C6_NOGYRO)
#define EXPECTED_VIRTUAL_TIMER_COUNT 7u
#elif defined(CONFIG_TARGET_FC_S3_GY87)
#define EXPECTED_VIRTUAL_TIMER_COUNT 3u
#else
#define EXPECTED_VIRTUAL_TIMER_COUNT 6u
#endif

typedef struct {
    uint8_t timerId;
    uint32_t usageFlags;
    uint8_t pinLabel;
} mappingEntry_t;

static void mappingSetPort(uint8_t port, portFunction_t fn)
{
    int row = serialPortToRow(port);

    TEST_ASSERT_GREATER_OR_EQUAL_INT(0, row);
    serialConfig.portConfigs[row].functionMask = portFunctionMask(fn);
}

static void mappingSetMotors(uint8_t count)
{
    const motorMixer_t motor = {65536, 0, 0, 0};

    memset(&motorProfile, 0, sizeof(motorProfile));
    for (uint8_t i = 0; i < count; ++i) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &motor));
    }
}

static void mappingSetServoTargets(const uint8_t *targets, uint8_t count)
{
    const servoMixer_t terminator = {0, INPUT_RC_ROLL, 0, 0, -1};

    for (uint8_t i = 0; i < MAX_SERVO_RULES; ++i) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &terminator));
    }
    for (uint8_t i = 0; i < count; ++i) {
        servoMixer_t rule = {
            targets[i], INPUT_RC_ROLL, 100, 0, -1
        };

        TEST_ASSERT_TRUE(servoMixerSet(i, &rule));
    }
}

static void mappingSetServoSequential(uint8_t first, uint8_t count)
{
    uint8_t targets[MAX_SERVO_RULES];

    TEST_ASSERT_TRUE(count <= sizeof(targets));
    for (uint8_t i = 0; i < count; ++i) {
        targets[i] = (uint8_t)(first + i);
    }
    mappingSetServoTargets(targets, count);
}

static void mappingBaseFixture(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    resetMixerDoubles();
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    portConfigInit();
    for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);

        if (row >= 0) {
            serialConfig.portConfigs[row].functionMask = 0u;
        }
    }
    ledConfigInit();
}

static void mappingDefaultsFixture(void)
{
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    TEST_ASSERT_TRUE(paramInit());
    pgResetAll();
    resetMixerDoubles();
    portConfigInit();
    ledConfigInit();
}

static void expectOutputMappingEntries(const mappingEntry_t *entries,
                                       uint8_t count)
{
    uint8_t expectedA[16];
    uint8_t expectedExt[32];
    uint8_t expectedExt2[192];
    uint8_t padding = 0;
    mspPacket_t request;
    uint8_t reply[256];
    int replyLen = -1;
    size_t ext2Len;

    TEST_ASSERT_EQUAL_UINT8(TARGET_OUTPUT_CANDIDATE_COUNT, count);
    TEST_ASSERT_TRUE(count <= 16u);
    TEST_ASSERT_GREATER_THAN_INT(TARGET_OUTPUT_CANDIDATE_COUNT * 6,
                                 MSP_PORT_OUTBUF_SIZE);

    memset(expectedA, 0xAA, sizeof(expectedA));
    memset(expectedExt, 0xAA, sizeof(expectedExt));
    memset(expectedExt2, 0xAA, sizeof(expectedExt2));
    TEST_ASSERT_TRUE((entries[0].usageFlags & 0x0100000Cu) != 0u);
    for (uint8_t i = 0; i < count; ++i) {
        uint32_t flags = entries[i].usageFlags;

        TEST_ASSERT_TRUE(entries[i].timerId <= 6u);
        TEST_ASSERT_TRUE(entries[i].timerId < EXPECTED_VIRTUAL_TIMER_COUNT);
        expectedA[i] = (uint8_t)(flags & 0xFFu);
        expectedExt[i * 2u] = entries[i].timerId;
        expectedExt[i * 2u + 1u] = (uint8_t)(flags & 0xFFu);
        expectedExt2[i * 6u] = entries[i].timerId;
        expectedExt2[i * 6u + 1u] = (uint8_t)(flags & 0xFFu);
        expectedExt2[i * 6u + 2u] = (uint8_t)((flags >> 8) & 0xFFu);
        expectedExt2[i * 6u + 3u] = (uint8_t)((flags >> 16) & 0xFFu);
        expectedExt2[i * 6u + 4u] = (uint8_t)((flags >> 24) & 0xFFu);
        expectedExt2[i * 6u + 5u] = entries[i].pinLabel;
        if (flags == 0u) {
            ++padding;
        }
    }
    for (uint8_t i = 0; i < padding; ++i) {
        size_t off = (size_t)(count + i) * 6u;

        expectedExt2[off] = 0xFFu;
        expectedExt2[off + 1u] = 0x04u;
        expectedExt2[off + 2u] = 0u;
        expectedExt2[off + 3u] = 0u;
        expectedExt2[off + 4u] = 0u;
        expectedExt2[off + 5u] = 0u;
    }
    ext2Len = (size_t)(count + padding) * 6u;

    expectReply(0x200A, expectedA, (int)count);
    expectReply(0x200D, expectedExt, (int)(count * 2u));
    expectReply(0x210D, expectedExt2, (int)ext2Len);

    /* Simulate Configurator getOutputCount/getFirstOutputOffset on the
     * padded EXT2 reply. */
    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x210D;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT((int)ext2Len, replyLen);
    {
        uint8_t actualFlagged = 0;
        uint8_t actualFirst = 0;
        bool actualFound = false;
        uint8_t actualEntries = (uint8_t)(replyLen / 6);

        TEST_ASSERT_EQUAL_UINT8((uint8_t)(count + padding), actualEntries);
        for (uint8_t i = 0; i < actualEntries; ++i) {
            const uint8_t *entry = &reply[(size_t)i * 6u];
            uint32_t flags = (uint32_t)entry[1] |
                             ((uint32_t)entry[2] << 8) |
                             ((uint32_t)entry[3] << 16) |
                             ((uint32_t)entry[4] << 24);

            if (i < count) {
                TEST_ASSERT_TRUE(entry[0] < EXPECTED_VIRTUAL_TIMER_COUNT);
            } else {
                TEST_ASSERT_EQUAL_UINT8(0xFFu, entry[0]);
                TEST_ASSERT_EQUAL_HEX32(0x04u, flags);
                TEST_ASSERT_EQUAL_UINT8(0u, entry[5]);
            }
            if ((flags & 0x0100000Cu) != 0u) {
                ++actualFlagged;
                if (!actualFound) {
                    actualFirst = i;
                    actualFound = true;
                }
            }
        }
        TEST_ASSERT_EQUAL_UINT8(count, actualFlagged);
        TEST_ASSERT_TRUE(actualFound);
        TEST_ASSERT_EQUAL_UINT8(0u, actualFirst);
    }
}

static void test_output_mapping_golden_default_claims_zero_demand(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_ZERO, 0},
        {2, MAP_ZERO, 0}, {3, MAP_LED, 1}, {4, MAP_ZERO, 0},
        {4, MAP_ZERO, 0}, {5, MAP_ZERO, 0}, {5, MAP_ZERO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingDefaultsFixture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    expectOutputMappingEntries(expected, (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_no_claims_zero_demand(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingBaseFixture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelPlan()->activeCount);
    expectOutputMappingEntries(expected, (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_motor_servo_only(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingBaseFixture();
    mappingSetMotors(1u);
    mappingSetServoSequential(0u, 2u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->activeCount);
    expectOutputMappingEntries(expected, (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_duplicate_gap_and_min_offset(void)
{
    static const uint8_t gapTargets[] = {1u, 1u, 3u};
    static const uint8_t minTargets[] = {2u, 2u};
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t gapExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
    static const mappingEntry_t minExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t gapExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
    static const mappingEntry_t minExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t gapExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
    static const mappingEntry_t minExpected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingBaseFixture();
    mappingSetMotors(1u);
    mappingSetServoTargets(gapTargets, 3u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(4u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(3u, outputModelPlan()->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->outputs[2].targetChannel);
    TEST_ASSERT_FALSE(outputModelPlan()->outputs[2].hasRule);
    TEST_ASSERT_TRUE(outputModelPlan()->outputs[1].hasRule);
    expectOutputMappingEntries(gapExpected,
                               (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);

    mappingBaseFixture();
    mappingSetMotors(1u);
    mappingSetServoTargets(minTargets, 2u);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelPlan()->servoRequested);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->outputs[1].targetChannel);
    TEST_ASSERT_TRUE(outputModelPlan()->outputs[1].hasRule);
    expectOutputMappingEntries(minExpected,
                               (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_shortage_missing_no_entry(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0}, {2, MAP_SERVO, 0},
        {2, MAP_SERVO, 0}, {3, MAP_SERVO, 1}, {4, MAP_SERVO, 0},
        {4, MAP_SERVO, 0}, {5, MAP_SERVO, 0}, {5, MAP_SERVO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0}, {2, MAP_SERVO, 0},
        {2, MAP_SERVO, 0}, {3, MAP_SERVO, 1}, {4, MAP_SERVO, 0},
        {4, MAP_SERVO, 0}, {5, MAP_SERVO, 0}, {5, MAP_SERVO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t expected[] = {
        {0, MAP_MOTOR, 0}, {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0},
        {1, MAP_SERVO, 0}, {1, MAP_SERVO, 0}, {2, MAP_SERVO, 0},
        {2, MAP_SERVO, 0},
    };
#endif

    mappingBaseFixture();
    mappingSetMotors(1u);
#if defined(CONFIG_TARGET_FC_C6_GY87)
    mappingSetServoSequential(0u, 13u);
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    mappingSetServoSequential(0u, 12u);
#else
    mappingSetServoSequential(0u, 7u);
#endif
    TEST_ASSERT_FALSE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelPlan()->motorAssigned);
#if defined(CONFIG_TARGET_FC_C6_GY87)
    TEST_ASSERT_EQUAL_UINT8(12u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(11u, outputModelPlan()->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelPlan()->unassignedServoCount);
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    TEST_ASSERT_EQUAL_UINT8(12u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(11u, outputModelPlan()->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelPlan()->unassignedServoCount);
#else
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(6u, outputModelPlan()->servoAssigned);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelPlan()->unassignedServoCount);
#endif
    expectOutputMappingEntries(expected, (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_led_enabled_disabled(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t disabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
    static const mappingEntry_t enabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_LED, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t disabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_AUTO, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
    static const mappingEntry_t enabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0}, {3, MAP_LED, 1}, {4, MAP_AUTO, 0},
        {4, MAP_AUTO, 0}, {5, MAP_AUTO, 0}, {5, MAP_AUTO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t disabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
    static const mappingEntry_t enabledExpected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingBaseFixture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    expectOutputMappingEntries(disabledExpected,
                               (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);

    mappingBaseFixture();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(outputModelBootResolve());
#if defined(CONFIG_TARGET_FC_S3_GY87)
    TEST_ASSERT_FALSE(outputModelCandidatePinClaimedBy(
        TARGET_LED_STRIP_GPIO, OUTPUT_CANDIDATE_CLAIM_LED_STRIP));
#endif
    expectOutputMappingEntries(enabledExpected,
                               (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

static void test_output_mapping_golden_occupied_zero_tail(void)
{
#if defined(CONFIG_TARGET_FC_C6_GY87)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_ZERO, 0},
        {2, MAP_ZERO, 0}, {3, MAP_AUTO, 1}, {4, MAP_ZERO, 0},
        {4, MAP_ZERO, 0}, {5, MAP_ZERO, 0}, {5, MAP_ZERO, 0},
    };
#elif defined(CONFIG_TARGET_FC_C6_NOGYRO)
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_ZERO, 0},
        {2, MAP_ZERO, 0}, {3, MAP_AUTO, 1}, {4, MAP_ZERO, 0},
        {4, MAP_ZERO, 0}, {5, MAP_ZERO, 0}, {5, MAP_ZERO, 0},
        {6, MAP_AUTO, 0}, {6, MAP_AUTO, 0},
    };
#else
    static const mappingEntry_t expected[] = {
        {0, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0},
        {1, MAP_AUTO, 0}, {1, MAP_AUTO, 0}, {2, MAP_AUTO, 0},
        {2, MAP_AUTO, 0},
    };
#endif

    mappingBaseFixture();
#if !defined(CONFIG_TARGET_FC_S3_GY87)
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 2, NULL));
#endif
    mappingSetPort(1u, PORT_FUNCTION_GNSS);
    mappingSetPort(2u, PORT_FUNCTION_MSP);
#if defined(CONFIG_TARGET_FC_S3_GY87)
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
#endif
    TEST_ASSERT_TRUE(outputModelBootResolve());
    expectOutputMappingEntries(expected, (uint8_t)TARGET_OUTPUT_CANDIDATE_COUNT);
}

/*
 * Mixer-page load path (r55): the Configurator 8.x mixer page requests these
 * three commands. All three must answer without the transport error frame.
 */
static void test_mixer_page_command_names(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_TIMER_OUTPUT_MODE",
                             mspFcCommandName(0x200E));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_OUTPUT_MAPPING_EXT2",
                             mspFcCommandName(0x210D));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_LOGIC_CONDITIONS_SINGLE",
                             mspFcCommandName(0x203B));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_SET_LOGIC_CONDITIONS",
                             mspFcCommandName(0x2023));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_LOGIC_CONDITIONS_STATUS",
                             mspFcCommandName(0x2026));
}

static void test_mixer_page_timer_output_mode_virtual_timers(void)
{
    const uint8_t tooLong[2] = {0, 0};
    uint8_t reply[2u * EXPECTED_VIRTUAL_TIMER_COUNT];
    uint8_t small[1];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x200E, NULL, 0, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT((int)(EXPECTED_VIRTUAL_TIMER_COUNT * 2u), replyLen);
    for (uint8_t i = 0; i < EXPECTED_VIRTUAL_TIMER_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, reply[i * 2u]);
        TEST_ASSERT_EQUAL_UINT8(0u, reply[i * 2u + 1u]);
    }

    memset(small, 0xAA, sizeof(small));
    TEST_ASSERT_FALSE(runCommand(0x200E, NULL, 0, small, (int)sizeof(small),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    for (uint8_t i = 0; i < EXPECTED_VIRTUAL_TIMER_COUNT; ++i) {
        uint8_t timerIndex[1] = {i};

        memset(reply, 0xAA, sizeof(reply));
        TEST_ASSERT_TRUE(runCommand(0x200E, timerIndex, 1, reply,
                                    (int)sizeof(reply), &replyLen));
        TEST_ASSERT_EQUAL_INT(2, replyLen);
        TEST_ASSERT_EQUAL_UINT8(i, reply[0]);
        TEST_ASSERT_EQUAL_UINT8(0u, reply[1]);
    }

    {
        const uint8_t outOfRange[1] = {
            (uint8_t)EXPECTED_VIRTUAL_TIMER_COUNT,
        };

        TEST_ASSERT_FALSE(runCommand(0x200E, outOfRange, 1, reply,
                                     (int)sizeof(reply), &replyLen));
        TEST_ASSERT_EQUAL_INT(0, replyLen);
    }

    TEST_ASSERT_FALSE(runCommand(0x200E, tooLong, 2, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
}

static void test_mixer_page_timer_output_mode_set_round_trip(void)
{
    const uint8_t wrongLength[1] = {1};
    const uint8_t invalidTimer[2] = {
        (uint8_t)EXPECTED_VIRTUAL_TIMER_COUNT, TIMER_OUTPUT_MODE_MOTORS,
    };
    const uint8_t invalidMode[2] = {
        1, (uint8_t)TIMER_OUTPUT_MODE_COUNT,
    };
    const uint8_t setMotors[2] = {1, TIMER_OUTPUT_MODE_MOTORS};
    const uint8_t setServos[2] = {1, TIMER_OUTPUT_MODE_SERVOS};
    const uint8_t timerIndex[1] = {1};
    uint8_t reply[2u * EXPECTED_VIRTUAL_TIMER_COUNT];
    int replyLen = -1;

    TEST_ASSERT_FALSE(runCommand(0x200F, wrongLength, 1, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x200F, invalidTimer, 2, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x200F, invalidMode, 2, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_AUTO,
                            timerOutputModeConfigGet(1u));

    TEST_ASSERT_TRUE(runCommand(0x200F, setMotors, 2, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x200E, timerIndex, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(2, replyLen);
    TEST_ASSERT_EQUAL_UINT8(1u, reply[0]);
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS, reply[1]);

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x200E, NULL, 0, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT((int)(EXPECTED_VIRTUAL_TIMER_COUNT * 2u), replyLen);
    for (uint8_t i = 0u; i < EXPECTED_VIRTUAL_TIMER_COUNT; ++i) {
        TEST_ASSERT_EQUAL_UINT8(i, reply[i * 2u]);
        TEST_ASSERT_EQUAL_UINT8(
            i == 1u ? TIMER_OUTPUT_MODE_MOTORS : TIMER_OUTPUT_MODE_AUTO,
            reply[i * 2u + 1u]);
    }

    outputConfigTestSetBootFrozen(true);
    s_testArmed = true;
    TEST_ASSERT_FALSE(runCommand(0x200F, setServos, 2, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));
    s_testArmed = false;
    TEST_ASSERT_TRUE(runCommand(0x200F, setServos, 2, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_SERVOS,
                            timerOutputModeConfigGet(1u));
    outputConfigTestSetBootFrozen(false);
}

static void test_mixer_page_output_mapping_ext2_records(void)
{
    const uint8_t oneByte[1] = {0};
    uint8_t reply[MSP_PORT_OUTBUF_SIZE];
    int replyLen = -1;

    mappingBaseFixture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x210D, NULL, 0, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT((int)(TARGET_OUTPUT_CANDIDATE_COUNT * 6u), replyLen);

    /* iNav's EXT2 loop ignores the request payload, so a stray byte still
     * produces the same output table. */
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x210D, oneByte, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT((int)(TARGET_OUTPUT_CANDIDATE_COUNT * 6u), replyLen);
}

static void test_inav_servo_config_records(void)
{
    uint8_t reply[16 * 7];
    int replyLen;

    servoParams[0].min = 1000;
    servoParams[0].max = 2000;
    servoParams[0].middle = 1500;
    servoParams[0].rate = 90;

    replyLen = runRequest(MSP2_INAV_SERVO_CONFIG, NULL, 0, reply,
                          (int)sizeof(reply));
    TEST_ASSERT_EQUAL_INT(16 * 7, replyLen);
    TEST_ASSERT_EQUAL_UINT8(0xE8, reply[0]);
    TEST_ASSERT_EQUAL_UINT8(0x03, reply[1]);
    TEST_ASSERT_EQUAL_UINT8(0xD0, reply[2]);
    TEST_ASSERT_EQUAL_UINT8(0x07, reply[3]);
    TEST_ASSERT_EQUAL_UINT8(0xDC, reply[4]);
    TEST_ASSERT_EQUAL_UINT8(0x05, reply[5]);
    TEST_ASSERT_EQUAL_UINT8(90, reply[6]);
}

static void test_inav_servo_config_set_round_trip(void)
{
    const uint8_t write[8] = {3, 0xB0, 0x04, 0x70, 0x06, 0x10, 0x07, 42};
    uint8_t reply[112];
    int replyLen = -1;

    TEST_ASSERT_TRUE(runCommand(MSP2_INAV_SET_SERVO_CONFIG, write,
                                (int)sizeof(write), reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT16(1200, servoParams[3].min);
    TEST_ASSERT_EQUAL_INT16(1648, servoParams[3].max);
    TEST_ASSERT_EQUAL_INT16(1808, servoParams[3].middle);
    TEST_ASSERT_EQUAL_INT8(42, servoParams[3].rate);

    replyLen = runRequest(MSP2_INAV_SERVO_CONFIG, NULL, 0, reply,
                          (int)sizeof(reply));
    TEST_ASSERT_EQUAL_INT(16 * 7, replyLen);
    TEST_ASSERT_EQUAL_UINT8(0xB0, reply[3 * 7 + 0]);
    TEST_ASSERT_EQUAL_UINT8(42, reply[3 * 7 + 6]);

    /* An out-of-range index is an error and changes nothing. */
    {
        const uint8_t bad[8] = {16, 0, 0, 0, 0, 0, 0, 0};

        TEST_ASSERT_FALSE(runCommand(MSP2_INAV_SET_SERVO_CONFIG, bad,
                                     (int)sizeof(bad), reply,
                                     (int)sizeof(reply), &replyLen));
    }
}

static void test_inav_rate_dynamics_round_trip(void)
{
    const uint8_t written[6] = {120, 130, 20, 30, 40, 50};
    const uint8_t expected[6] = {120, 130, 20, 30, 40, 50};
    uint8_t reply[8];
    int replyLen = -1;
    int32_t value = 0;

    TEST_ASSERT_TRUE(runCommand(MSP2_INAV_SET_RATE_DYNAMICS, written, 6, reply,
                                (int)sizeof(reply), &replyLen));
    expectReply(MSP2_INAV_RATE_DYNAMICS, expected, (int)sizeof(expected));

    /* The same six values are the CLI parameters of the active profile. */
    TEST_ASSERT_TRUE(paramGet("rate_dynamics_center_sensitivity", &value));
    TEST_ASSERT_EQUAL_INT32(120, value);
    TEST_ASSERT_TRUE(paramGet("rate_dynamics_end_weight", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);

    /* A short request is rejected and leaves the values alone. */
    TEST_ASSERT_FALSE(runCommand(MSP2_INAV_SET_RATE_DYNAMICS, written, 5, reply,
                                 (int)sizeof(reply), &replyLen));
    expectReply(MSP2_INAV_RATE_DYNAMICS, expected, (int)sizeof(expected));
}

static void test_gps_statistics_payload(void)
{
    uint8_t expected[20] = {0};

    gnssStatsPacket();
    gnssStatsPacket();
    gnssStatsPacket();
    gnssStatsError();
    s_gnssStats.lastMessageDt = 100U;
    s_hasFix = true;
    s_fix.hdop = 90U;
    s_fix.ephCm = 180U;
    s_fix.epvCm = 200U;

    expected[0] = 100U;
    expected[1] = 0U;
    expected[2] = 1U;
    expected[10] = 3U;
    expected[14] = 90U;
    expected[16] = 180U;
    expected[18] = 200U;
    expectReply(MSP_FC_GPSSTATISTICS, expected, (int)sizeof(expected));
}

static void test_gps_svinfo_payload(void)
{
    const uint8_t expected[5] = {1U, 0U, 0U, 2U, 2U};

    s_hasFix = true;
    s_fix.hdop = 250U;
    expectReply(MSP_FC_GPSSVINFO, expected, (int)sizeof(expected));
}

static void test_set_motor_writes_disarmed_slots(void)
{
    const uint8_t write[16] = {
        0x10, 0x06, 0x20, 0x06, 0x30, 0x06, 0x40, 0x06,
        0x50, 0x06, 0x60, 0x06, 0x70, 0x06, 0x80, 0x06,
    };
    uint8_t reply[8];
    int replyLen = -1;

    TEST_ASSERT_TRUE(runCommand(MSP_FC_SET_MOTOR, write, (int)sizeof(write),
                                reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT32(1552, *motorDisarmedMutable(0));
    TEST_ASSERT_EQUAL_INT32(1664, *motorDisarmedMutable(7));

    TEST_ASSERT_FALSE(runCommand(MSP_FC_SET_MOTOR, write, 15, reply,
                                 (int)sizeof(reply), &replyLen));
}

static void test_reset_current_pid_requests_profile_reset(void)
{
    uint8_t reply[8];
    int replyLen = -1;

    TEST_ASSERT_EQUAL_UINT8(0, s_pidResetCount);
    TEST_ASSERT_TRUE(runCommand(MSP_FC_SET_RESET_CURR_PID, NULL, 0, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_UINT8(1, s_pidResetCount);
}

static void test_inav_debug_payload(void)
{
    const uint8_t expected[32] = {0};

    expectReply(MSP2_INAV_DEBUG, expected, (int)sizeof(expected));
}

static void test_mixer_page_logic_condition_single(void)
{
    static const uint8_t defaultRecord[14] = {
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    const uint8_t indexZero[1] = {0};
    const uint8_t indexLast[1] = {MAX_LOGIC_CONDITIONS - 1};
    const uint8_t indexOutOfRange[1] = {MAX_LOGIC_CONDITIONS};
    const uint8_t twoBytes[2] = {0, 0};
    uint8_t reply[16];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x203B, indexZero, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(14, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(defaultRecord, reply, 14);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[14]);

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x203B, indexLast, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(14, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(defaultRecord, reply, 14);

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_FALSE(runCommand(0x203B, indexOutOfRange, 1, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
    TEST_ASSERT_FALSE(runCommand(0x203B, NULL, 0, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x203B, twoBytes, 2, reply,
                                 (int)sizeof(reply), &replyLen));
}

static void test_logic_conditions_set_round_trip(void)
{
    static const uint8_t record[14] = {
        0x01, 0x02, 0x03, 0x04, 0x44, 0x33, 0x22,
        0x11, 0x05, 0xFE, 0xFF, 0xFF, 0xFF, 0x06,
    };
    static const uint8_t defaultRecord[14] = {
        0x00, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    uint8_t payload[15];
    const uint8_t indexFive[1] = {5};
    const uint8_t indexTen[1] = {10};
    uint8_t reply[16];
    int replyLen = -1;

    payload[0] = 9;
    memcpy(&payload[1], record, sizeof(record));
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x2023, payload, (int)sizeof(payload), reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x203B, payload, 1, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT(14, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(record, reply, 14);

    TEST_ASSERT_TRUE(runCommand(0x203B, indexTen, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(defaultRecord, reply, 14);

    TEST_ASSERT_FALSE(runCommand(0x2023, payload, (int)sizeof(payload) - 1,
                                 reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(runCommand(0x203B, indexFive, 1, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(defaultRecord, reply, 14);

    payload[0] = MAX_LOGIC_CONDITIONS;
    TEST_ASSERT_FALSE(runCommand(0x2023, payload, (int)sizeof(payload), reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    payload[0] = 5;
    TEST_ASSERT_FALSE(runCommand(0x2023, payload, (int)sizeof(payload) + 1,
                                 reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x2023, NULL, 0, reply, (int)sizeof(reply),
                                 &replyLen));
}

static void test_logic_conditions_status_is_256_zero_bytes(void)
{
    uint8_t reply[256];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x2026, NULL, 0, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT(256, replyLen);
    for (int i = 0; i < 256; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[i]);
    }

    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_FALSE(runCommand(0x2026, NULL, 0, reply,
                                 (int)sizeof(reply) - 1, &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
}

static void test_safehome_payload(void)
{
    const uint8_t inRange[1] = {2};
    const uint8_t outOfRange[1] = {8};
    uint8_t reply[16];
    int replyLen = -1;

    safehomeReset();
    memset(reply, 0xAA, sizeof(reply));
    TEST_ASSERT_TRUE(runCommand(0x2038, inRange, 1, reply, (int)sizeof(reply),
                                &replyLen));
    TEST_ASSERT_EQUAL_INT(10, replyLen);
    TEST_ASSERT_EQUAL_HEX8(2, reply[0]);
    for (int i = 1; i < replyLen; i++) {
        TEST_ASSERT_EQUAL_HEX8(0, reply[i]);
    }

    TEST_ASSERT_FALSE(runCommand(0x2038, NULL, 0, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(runCommand(0x2038, outOfRange, 1, reply,
                                 (int)sizeof(reply), &replyLen));
}

static void test_set_safehome_round_trip(void)
{
    uint8_t payload[10];
    uint8_t readback[1] = {3};
    uint8_t reply[16];
    int replyLen;

    safehomeReset();
    memset(payload, 0, sizeof(payload));
    payload[0] = 3;
    payload[1] = 1;
    payload[2] = 0x80; /* lat 450000000 = 0x1AD27480, little endian */
    payload[3] = 0x74;
    payload[4] = 0xD2;
    payload[5] = 0x1A;
    payload[9] = 0xE0; /* lon 0xE0000000 */

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SAFEHOME, payload, 10,
                                        reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, safeHomeConfig[3].enabled);
    TEST_ASSERT_EQUAL_INT32(450000000, safeHomeConfig[3].lat);
    TEST_ASSERT_EQUAL_INT32((int32_t)0xE0000000U, safeHomeConfig[3].lon);

    replyLen = runRequest(MSP2_INAV_SAFEHOME, readback, 1, reply,
                          sizeof(reply));
    TEST_ASSERT_EQUAL_INT(10, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, reply, 10);
}

static void test_set_safehome_rejects_bad_size_or_index(void)
{
    uint8_t payload[10];
    uint8_t reply[16];

    safehomeReset();
    memset(payload, 0, sizeof(payload));
    payload[0] = 0;
    payload[1] = 1;

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SAFEHOME, payload, 9,
                                         reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[0].enabled);

    payload[0] = MAX_SAFE_HOMES;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_SAFEHOME, payload, 10,
                                         reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[0].enabled);
}

static void test_set_safehome_clears_fw_approach_slot(void)
{
    uint8_t payload[10];
    uint8_t reply[16];
    navFwAutolandApproach_t approach;

    safehomeReset();
    resetFwAutolandApproach(-1);
    memset(&approach, 0, sizeof(approach));
    approach.approachAlt = 12000;
    approach.landAlt = 3000;
    approach.landApproachHeading1 = 180;
    approach.landApproachHeading2 = 270;
    TEST_ASSERT_TRUE(fwAutolandSetApproach(2, &approach));
    TEST_ASSERT_EQUAL_INT32(12000, fwAutolandApproach(2)->approachAlt);

    memset(payload, 0, sizeof(payload));
    payload[0] = 2;
    payload[1] = 1;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_SAFEHOME, payload, 10,
                                        reply, sizeof(reply)));

    TEST_ASSERT_EQUAL_INT32(0, fwAutolandApproach(2)->approachAlt);
    TEST_ASSERT_EQUAL_INT32(0, fwAutolandApproach(2)->landAlt);
    TEST_ASSERT_EQUAL_INT16(0, fwAutolandApproach(2)->landApproachHeading1);
    TEST_ASSERT_EQUAL_INT16(0, fwAutolandApproach(2)->landApproachHeading2);
}

static void test_altitude_payload(void)
{
    uint8_t expected[10];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0xD2;
    expected[1] = 0x04;
    expected[4] = 0x9C;
    expected[5] = 0xFF;

    s_estimate.valid = true;
    s_estimate.altitudeCm = 1234;
    s_estimate.climbCms = -100 * Q16_ONE;
    expectReply(109, expected, (int)sizeof(expected));

    memset(expected, 0, sizeof(expected));
    expected[0] = 0x0C;
    expected[1] = 0xFE;
    expected[2] = 0xFF;
    expected[3] = 0xFF;
    expected[4] = 0x64;

    s_estimate.altitudeCm = -500;
    s_estimate.climbCms = 100 * Q16_ONE;
    expectReply(109, expected, (int)sizeof(expected));
}

static void test_altitude_without_estimate_is_zero(void)
{
    const uint8_t expected[10] = {0};

    expectReply(109, expected, (int)sizeof(expected));
}

static int32_t replyU32(const uint8_t *reply, int offset)
{
    return (int32_t)((uint32_t)reply[offset] |
                     ((uint32_t)reply[offset + 1] << 8) |
                     ((uint32_t)reply[offset + 2] << 16) |
                     ((uint32_t)reply[offset + 3] << 24));
}

static void test_altitude_barometer_value_tracks_ground_relative_altitude(void)
{
    uint8_t first[10];
    uint8_t second[10];
    int32_t firstCm;
    int32_t secondCm;

    s_baroAltCm = 0;
    TEST_ASSERT_EQUAL_INT(10,
                          runRequest(109, NULL, 0, first, (int)sizeof(first)));
    s_baroAltCm = 540;
    TEST_ASSERT_EQUAL_INT(10, runRequest(109, NULL, 0, second,
                                         (int)sizeof(second)));

    firstCm = replyU32(first, 6);
    secondCm = replyU32(second, 6);

    TEST_ASSERT_EQUAL_INT32(0, firstCm);
    TEST_ASSERT_EQUAL_INT32(540, secondCm);
    TEST_ASSERT_EQUAL_INT32(540, secondCm - firstCm);
}

static void test_altitude_barometer_absent_is_zero(void)
{
    uint8_t reply[10];

    s_baroAltCm = 0;
    TEST_ASSERT_EQUAL_INT(10,
                          runRequest(109, NULL, 0, reply, (int)sizeof(reply)));
    TEST_ASSERT_EQUAL_INT32(0, replyU32(reply, 6));
}

static void test_raw_gps_payload(void)
{
    uint8_t expected[18];

    memset(expected, 0, sizeof(expected));
    expected[0] = 3;
    expected[1] = 9;
    expected[2] = 0x00;
    expected[3] = 0x38;
    expected[4] = 0x9C;
    expected[5] = 0x1C;
    expected[6] = 0x80;
    expected[7] = 0x77;
    expected[8] = 0x8E;
    expected[9] = 0x06;
    expected[10] = 0x7B;
    expected[12] = 0xDC;
    expected[13] = 0x05;
    expected[14] = 0x84;
    expected[15] = 0x03; /* 900 = courseCdeg / 10 */
    expected[16] = 0x55;

    s_hasFix = true;
    s_fix.valid = true;
    s_fix.fixType = 3;
    s_fix.satellites = 9;
    s_fix.latE7 = 480000000;
    s_fix.lonE7 = 110000000;
    s_fix.altMm = 123000;
    s_fix.speedCms = 1500;
    s_fix.courseCdeg = 9000;
    s_fix.hdop = 85;
    expectReply(106, expected, (int)sizeof(expected));
}

static void test_raw_gps_without_fix_keeps_published_values(void)
{
    uint8_t expected[18];

    memset(expected, 0, sizeof(expected));
    expected[0] = 0U;
    expected[1] = 0U;
    expected[2] = 0x00;
    expected[3] = 0x38;
    expected[4] = 0x9C;
    expected[5] = 0x1C;
    expected[6] = 0x80;
    expected[7] = 0x77;
    expected[8] = 0x8E;
    expected[9] = 0x06;
    expected[10] = 0x7B;
    expected[12] = 0xDC;
    expected[13] = 0x05;
    expected[14] = 0x84;
    expected[15] = 0x03;
    expected[16] = 0x0F;
    expected[17] = 0x27;

    s_hasFix = true;
    s_fix.valid = false;
    s_fix.fixType = 0U;
    s_fix.satellites = 0U;
    s_fix.latE7 = 480000000;
    s_fix.lonE7 = 110000000;
    s_fix.altMm = 123000;
    s_fix.speedCms = 1500;
    s_fix.courseCdeg = 9000;
    s_fix.hdop = 9999U;
    expectReply(106, expected, (int)sizeof(expected));
}

static void test_set_raw_gps_payload(void)
{
    uint8_t payload[14] = {0};
    uint8_t reply[4];
    int replyLen = -1;

    payload[0] = 2U;
    payload[1] = 7U;
    payload[2] = 0x00;
    payload[3] = 0x38;
    payload[4] = 0x9C;
    payload[5] = 0x1C;
    payload[6] = 0x80;
    payload[7] = 0x77;
    payload[8] = 0x8E;
    payload[9] = 0x06;
    payload[10] = 0x21;
    payload[11] = 0x02; /* 545 m */
    payload[12] = 0xDC;
    payload[13] = 0x05; /* 1500 cm/s */

    TEST_ASSERT_FALSE(runCommand(MSP_FC_SET_RAW_GPS, payload, 13, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(runCommand(MSP_FC_SET_RAW_GPS, payload, 14, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(s_driverWritten);
    TEST_ASSERT_EQUAL_INT32(545000, s_writtenFix.altMm);
    TEST_ASSERT_EQUAL_UINT16(100U, s_writtenFix.ephCm);
    TEST_ASSERT_EQUAL_UINT16(100U, s_writtenFix.epvCm);
    TEST_ASSERT_EQUAL_INT32(0, s_writtenFix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(0, s_writtenFix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(0, s_writtenFix.velD_cms);
    TEST_ASSERT_FALSE(s_writtenFix.validEPE);
    TEST_ASSERT_FALSE(s_writtenFix.validVelNE);
    TEST_ASSERT_FALSE(s_writtenFix.validVelD);

    TEST_ASSERT_FALSE(runCommand(MSP_FC_SET_RAW_GPS, payload, 15, reply,
                                 (int)sizeof(reply), &replyLen));
}

/* Acceptance: iNav fc_msp.c:2783-2810 does not write hdop in SET_RAW_GPS;
 * the previous solution value is preserved. */
static void test_acceptance_set_raw_gps_preserves_hdop(void)
{
    uint8_t payload[14] = {0};
    uint8_t reply[4];
    int replyLen = -1;

    /* iNav writes the published gpsSol; the driver solution is only a
     * fallback when nothing has been published.  A stale driver hdop must
     * not win over the published value. */
    s_hasFix = true;
    s_fix.hdop = 123U;
    s_writtenFix.hdop = 9999U;
    s_driverWritten = true;

    payload[0] = 2U;
    payload[1] = 7U;
    TEST_ASSERT_TRUE(runCommand(MSP_FC_SET_RAW_GPS, payload, 14, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_UINT16(123U, s_writtenFix.hdop);
}

static void test_gps_ublox_command_gates(void)
{
    uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    uint8_t reply[4];
    int replyLen = -1;

    TEST_ASSERT_TRUE(paramSet("gps_provider", 0, NULL));
    TEST_ASSERT_FALSE(runCommand(MSP_FC_GPS_UBLOX_COMMAND, payload, 7, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_FALSE(runCommand(MSP_FC_GPS_UBLOX_COMMAND, payload, 8, reply,
                                 (int)sizeof(reply), &replyLen));

    s_gnssReady = true;
    TEST_ASSERT_TRUE(runCommand(MSP_FC_GPS_UBLOX_COMMAND, payload, 8, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(8, s_gnssTxLen);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(payload, s_gnssTx, 8);

    TEST_ASSERT_TRUE(paramSet("gps_provider", 3, NULL));
    TEST_ASSERT_FALSE(runCommand(MSP_FC_GPS_UBLOX_COMMAND, payload, 8, reply,
                                 (int)sizeof(reply), &replyLen));
}

static void test_comp_gps_payload(void)
{
    uint8_t expected[5];

    /* 300 m north / 400 m east -> 500 m, 53 deg.  iNav MSP_COMP_GPS direction
     * is whole degrees (fc_msp.c:923-926), not centidegrees. */
    memset(expected, 0, sizeof(expected));
    expected[0] = 0xF4;
    expected[1] = 0x01;
    expected[2] = 0x35;
    expected[3] = 0x00;

    s_hasPosition = true;
    s_position.valid = true;
    s_position.originSet = true;
    s_position.northCm = 30000;
    s_position.eastCm = 40000;
    expectReply(107, expected, (int)sizeof(expected));
}

static void test_comp_gps_without_position_is_zero(void)
{
    const uint8_t expected[5] = {0};

    expectReply(107, expected, (int)sizeof(expected));
}

static void test_name_payload(void)
{
    /* iNav 8.0 fc_msp.c:1512-1520 streams craftName bytes up to the NUL. */
    const uint8_t expected[] = {'G', 'Y', 'R', 'O'};

    memcpy(systemConfig.craftName, "GYRO", 5);
    expectReply(MSP_FC_NAME, expected, (int)sizeof(expected));
}

static void test_set_name_then_get_round_trip(void)
{
    const uint8_t name[] = {'A', 'b', 'C', ' ', '1', '2'};
    const uint8_t expected[] = {'A', 'b', 'C', ' ', '1', '2'};

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_NAME, name, (int)sizeof(name)));
    expectReply(MSP_FC_NAME, expected, (int)sizeof(expected));
    TEST_ASSERT_EQUAL_CHAR('\0', systemConfig.craftName[sizeof(name)]);
}

static void test_set_name_accepts_valid_payload(void)
{
    uint8_t name[16];

    memset(name, 'A', sizeof(name));

    /* iNav 8.0 fc_msp.c:3107-3115 accepts dataSize <= MAX_NAME_LENGTH
     * (16, fc/config.h:30) and NUL-pads craftName. */
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_NAME, name, (int)sizeof(name)));
    TEST_ASSERT_EQUAL_CHAR('\0', systemConfig.craftName[16]);
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_SET_NAME, NULL, 0));
    TEST_ASSERT_EQUAL_CHAR('\0', systemConfig.craftName[0]);
}

static void test_set_name_rejects_overlong_payload(void)
{
    uint8_t name[17];
    uint8_t reply[8];
    int replyLen = -1;

    memset(name, 'A', sizeof(name));
    memset(reply, 0xAA, sizeof(reply));

    TEST_ASSERT_FALSE(runCommand(MSP_FC_SET_NAME, name, (int)sizeof(name),
                                 reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, reply[0]);
}

static void test_dataflash_summary_payload(void)
{
    /* iNav 7.1.0-RC1 fc_msp.c:312-324, !USE_FLASHFS branch: one flags byte
     * (0 = not ready) followed by zero sectors, totalSize and usedSize. */
    const uint8_t expected[13] = {0};

    expectReply(MSP_FC_DATAFLASH_SUMMARY, expected, (int)sizeof(expected));
}

static void feedConnectRequest(uint16_t cmd)
{
    uint8_t header[5] = {
        0,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        0,
        0,
    };

    mspPacketReset();
    mspProcessByte('$');
    mspProcessByte('X');
    mspProcessByte('<');
    for (size_t i = 0; i < sizeof(header); i++) {
        mspProcessByte(header[i]);
    }
    mspProcessByte(mspCrc8DvbS2(0, header, (int)sizeof(header)));
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
}

static int assertConnectReply(uint16_t cmd)
{
    uint8_t reply[MSP_PORT_OUTBUF_SIZE];
    uint8_t frame[MSP_PORT_OUTBUF_SIZE];
    mspPacket_t out;
    int replyLen = -1;
    int frameLen;

    feedConnectRequest(cmd);

    TEST_ASSERT_TRUE(mspFcHandle(mspGetPacket(), reply, (int)sizeof(reply),
                                 &replyLen));
    /* This mirrors console.c handleMsp(): the reply is relayed through a stack
     * mspPacket_t whose payload is MSP_PORT_INBUF_SIZE bytes.  Mark the whole
     * struct and prove the memcpy stops exactly at replyLen. */
    TEST_ASSERT_TRUE(replyLen <= (int)sizeof(out.payload));
    memset(&out, 0xAA, sizeof(out));
    out.cmd = cmd;
    out.dataSize = (uint16_t)replyLen;
    memcpy(out.payload, reply, (size_t)replyLen);
    TEST_ASSERT_EQUAL_HEX8(0xAA, out.payload[replyLen]);

    frameLen = mspEncodePacket(&out, frame, (int)sizeof(frame));
    TEST_ASSERT_GREATER_THAN(0, frameLen);
    TEST_ASSERT_EQUAL_CHAR('$', frame[0]);
    TEST_ASSERT_EQUAL_CHAR('X', frame[1]);
    TEST_ASSERT_EQUAL_CHAR('>', frame[2]);
    mspPacketReset();
    return replyLen;
}

static void test_servo_mixer_dump_survives_console_relay(void)
{
    uint32_t frames = mspGetFrameCount();
    int replyLen = assertConnectReply(MSP2_INAV_SERVO_MIXER);

    /* 2 profiles * 32 rules * 6 bytes, relayed through MSP_PORT_INBUF_SIZE. */
    TEST_ASSERT_EQUAL_INT(384, replyLen);
    TEST_ASSERT_EQUAL_UINT32(frames + 1, mspGetFrameCount());
}

static void test_configurator_connect_sequence_answers(void)
{
    /* iNav Configurator 8.0.1 serial_backend.js sends MSP_NAME and only runs
     * onValidFirmware() from its callback; that callback then issues the rest
     * of this list. Every request must produce a "$X>" reply. */
    const uint16_t sequence[] = {
        1,    /* MSP_API_VERSION */
        2,    /* MSP_FC_VARIANT */
        3,    /* MSP_FC_VERSION */
        MSP_FC_NAME,
        5,    /* MSP_BUILD_INFO */
        4,    /* MSP_BOARD_INFO */
        160,  /* MSP_UID */
        119,  /* MSP_BOXIDS */
        MSP_FC_DATAFLASH_SUMMARY,
    };

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        int replyLen = assertConnectReply(sequence[i]);

        /* Configurator 8.0.1 reads past byte 6 for firmware > 4.1.0;
         * board info is 4 + 2 + 1 + 1 + 1 bytes plus the target name. */
        if (sequence[i] == 4) {
            TEST_ASSERT_EQUAL_INT(9 + (int)sizeof(TARGET_NAME) - 1, replyLen);
        }
    }
}

static void test_configuration_page_chain_answers(void)
{
    /* tabs/configuration.js sends this as a serial chain: each reply must
     * arrive before the next request, and load_html runs only after the last.
     */
    const uint16_t sequence[] = {
        MSP_FC_FEATURE,
        MSP_FC_SENSOR_ALIGNMENT,
        MSP_FC_ADVANCED_CONFIG,
        MSP_FC_VTX_CONFIG,
        MSP_FC_BOARD_ALIGNMENT,
        MSP_FC_CURRENT_METER_CONFIG,
        MSP2_INAV_MISC,
    };
    const int lengths[] = {4, 4, 9, 1, 6, 7, 41};

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        TEST_ASSERT_EQUAL_INT(lengths[i], assertConnectReply(sequence[i]));
    }
}

static void test_sensor_status_payload(void)
{
    /* 1 + 8 bytes, iNav 8.0 fc_msp.c:415-423. IMU ok, baro ok, mag absent;
     * GPS is healthy on communication even with fixType 0. Rangefinder,
     * airspeed status and optical flow have no source and stay 0. */
    const uint8_t expected[] = {1, 1, 1, 0, 1, 1, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 0;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    featureSet(FEATURE_GPS);
    s_gnssComm = true;
    s_hasFix = true;
    memset(&s_fix, 0, sizeof(s_fix));
    s_fix.fixType = 0U;
    s_fix.valid = false;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_gps_no_communication_without_timeouts(void)
{
    const uint8_t expected[] = {1, 1, 1, 0, 1, 0, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 0;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    featureSet(FEATURE_GPS);
    s_gnssComm = false;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_gps_unavailable_after_timeouts(void)
{
    const uint8_t expected[] = {1, 1, 1, 0, 1, 2, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 0;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    featureSet(FEATURE_GPS);
    s_gnssComm = false;
    s_gnssStats.timeouts = 5U;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_gps_feature_off_reports_none(void)
{
    const uint8_t expected[] = {1, 1, 1, 0, 1, 0, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 0;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    featureClear(FEATURE_GPS);
    s_gnssComm = true;
    s_gnssStats.timeouts = 5U;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_wrong_id_is_error(void)
{
    /* A part that ACKs with an unknown id reports 2 and clears hardware
     * health even though the IMU itself is usable. */
    const uint8_t expected[] = {0, 1, 1, 2, 1, 0, 0, 0, 0};

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 2;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = true;

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_sensor_status_absent_imu(void)
{
    const uint8_t expected[] = {0, 0, 0, 0, 0, 0, 0, 0, 0};

    expectReply(MSP_FC_SENSOR_STATUS, expected, (int)sizeof(expected));
}

static void test_inav_status_payload(void)
{
    /* 2 + 2 + 2 + 2 + 1 + 4 + 8 + 1 = 22 bytes (iNav 8.0 fc_msp.c:452-470;
     * boxBitmask_t is two u32 once CHECKBOX_ITEM_COUNT exceeds 32). */
    const uint8_t expected[] = {
        0xA0, 0x0F,                         /* cycle time 4000 us */
        0x00, 0x00,                         /* no I2C error counter */
        0x0F, 0x00,                         /* acc, baro, mag, GPS */
        0x00, 0x00,                         /* no CPU-load estimate */
        0x00,                               /* control profile 0, battery profile 0 */
        0x04, 0x00, 0x00, 0x00,             /* ARMED */
        0x05, 0x00, 0x00, 0x00,             /* ARM and HORIZON boxes */
        0x00, 0x00, 0x00, 0x00,             /* upper box word */
        0x00                                /* mixer profile 0 */
    };

    s_sensorHealthValid = true;
    s_sensorHealth.gyro = 1;
    s_sensorHealth.acc = 1;
    s_sensorHealth.mag = 1;
    s_sensorHealth.baro = 1;
    s_sensorHealth.imuHealthy = true;
    s_sensorHealth.wrongIdPresent = false;
    featureSet(FEATURE_GPS);
    s_gnssComm = true;
    s_cycleTimeUs = 4000;
    s_activeBoxes = 0x05;
    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;

    expectReply(MSP2_INAV_STATUS, expected, (int)sizeof(expected));
}

static void test_activeboxes_payload(void)
{
    const uint8_t expected[] = {0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

    s_activeBoxes = 0x05;
    expectReply(MSP_FC_ACTIVEBOXES, expected, (int)sizeof(expected));
}

static void test_activeboxes_follow_active_set(void)
{
    const uint8_t none[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    const uint8_t navRth[] = {0x10, 0x00, 0x00, 0x00,
                              0x00, 0x00, 0x00, 0x00};

    s_activeBoxes = 0;
    expectReply(MSP_FC_ACTIVEBOXES, none, (int)sizeof(none));

    /* NAV RTH is box index 4 in the MSP_BOXIDS reply. */
    s_activeBoxes = 1u << 4;
    expectReply(MSP_FC_ACTIVEBOXES, navRth, (int)sizeof(navRth));
}

static void test_activeboxes_fixed_wing_bits(void)
{
    /* NAV LAUNCH, SERVO AUTOTRIM, AUTO TUNE and AUTO LEVEL TRIM are indices
     * 10..13 of the BOXIDS reply, so they set bits 10..13. */
    const uint8_t expected[] = {0x00, 0x3C, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00};
    const uint8_t status[] = {
        0xA0, 0x0F,                         /* cycle time 4000 us */
        0x00, 0x00,                         /* no I2C error counter */
        0x00, 0x00,                         /* no sensor flags */
        0x00, 0x00,                         /* no CPU-load estimate */
        0x00,                               /* control profile 0, battery profile 0 */
        0x00, 0x00, 0x00, 0x00,             /* not armed */
        0x00, 0x3C, 0x00, 0x00,             /* fixed-wing boxes */
        0x00, 0x00, 0x00, 0x00,             /* upper box word */
        0x00                                /* mixer profile 0 */
    };

    s_cycleTimeUs = 4000;
    s_sensorHealthValid = true;
    s_sensorHealth.imuHealthy = true;
    s_activeBoxes = 0x3C00u;
    expectReply(MSP_FC_ACTIVEBOXES, expected, (int)sizeof(expected));
    expectReply(MSP2_INAV_STATUS, status, (int)sizeof(status));
}

static void test_periodic_status_poll_answers(void)
{
    /* iNav Configurator 8.0.1 js/periodicStatusUpdater.js polls these four
     * every cycle. */
    const uint16_t sequence[] = {
        MSP_FC_SENSOR_STATUS,
        MSP2_INAV_STATUS,
        MSP_FC_ACTIVEBOXES,
        MSP2_INAV_ANALOG,
    };
    const int lengths[] = {9, 22, 8, 24};

    for (size_t i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++) {
        TEST_ASSERT_EQUAL_INT(lengths[i], assertConnectReply(sequence[i]));
    }
}

static void test_misc_round_trip_through_parameters(void)
{
    uint8_t payload[22];
    uint8_t reply[32];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    payload[4] = 1900 & 0xFF;
    payload[5] = (1900 >> 8) & 0xFF;
    payload[6] = 1100 & 0xFF;
    payload[7] = (1100 >> 8) & 0xFF;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP_FC_SET_MISC, payload,
                                        sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1100, value);
    TEST_ASSERT_TRUE(paramGet("max_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(1900, value);

    TEST_ASSERT_EQUAL_INT(22, runRequest(MSP_FC_MISC, NULL, 0, reply,
                                         sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(1900,
                            (uint16_t)(reply[4] | ((uint16_t)reply[5] << 8)));
    TEST_ASSERT_EQUAL_UINT16(1100,
                            (uint16_t)(reply[6] | ((uint16_t)reply[7] << 8)));
}

static void test_3d_config_round_trip(void)
{
    const uint8_t payload[6] = {
        0xAA, 0x05, /* 1450 deadband_low */
        0x0E, 0x06, /* 1550 deadband_high */
        0xDC, 0x05, /* 1500 neutral */
    };
    uint8_t reply[16];
    int replyLen = -1;
    int32_t value = 0;

    TEST_ASSERT_TRUE(runCommand(217, payload, 6, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("3d_deadband_low", &value));
    TEST_ASSERT_EQUAL_INT32(1450, value);
    TEST_ASSERT_TRUE(paramGet("3d_deadband_high", &value));
    TEST_ASSERT_EQUAL_INT32(1550, value);
    TEST_ASSERT_TRUE(paramGet("3d_neutral", &value));
    TEST_ASSERT_EQUAL_INT32(1500, value);
    TEST_ASSERT_EQUAL_UINT16(1450, mspLegacyConfigConst()->deadbandLow);
    TEST_ASSERT_EQUAL_UINT16(1550, mspLegacyConfigConst()->deadbandHigh);
    TEST_ASSERT_EQUAL_UINT16(1500, mspLegacyConfigConst()->neutral);
    expectReply(124, payload, 6);

    TEST_ASSERT_FALSE(runCommand(217, payload, 5, reply,
                                 (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(paramGet("3d_deadband_low", &value));
    TEST_ASSERT_EQUAL_INT32(1450, value);
}

static void test_rc_deadband_publishes_3d_deadband_throttle(void)
{
    const uint8_t payload[5] = { 2, 2, 50, 0x32, 0x00 };
    uint8_t reply[16];
    int replyLen = -1;
    int32_t value = 0;

    TEST_ASSERT_TRUE(runCommand(218, payload, 5, reply,
                                (int)sizeof(reply), &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("3d_deadband_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);
    TEST_ASSERT_EQUAL_UINT16(50, mspLegacyConfigConst()->midThrottleDeadband);
    expectReply(125, payload, 5);
}

static void test_misc_set_rejects_inverted_throttle_pair(void)
{
    uint8_t payload[22];
    uint8_t reply[32];
    int32_t value = 0;

    memset(payload, 0, sizeof(payload));
    payload[4] = 1500 & 0xFF;
    payload[5] = (1500 >> 8) & 0xFF;
    payload[6] = 1600 & 0xFF;
    payload[7] = (1600 >> 8) & 0xFF;

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP_FC_SET_MISC, payload,
                                         sizeof(payload), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1000, value);
    TEST_ASSERT_TRUE(paramGet("max_throttle", &value));
    TEST_ASSERT_EQUAL_INT32(1850, value);
}


#define SIMULATOR_BASE_PAYLOAD_SIZE (2 + 24 + 6 + 6 + 6 + 4 + 6)

static void initSimulatorRequest(mspPacket_t *request, uint8_t flags,
                                 uint16_t dataSize)
{
    memset(request, 0, sizeof(*request));
    request->cmd = 0x201F;
    request->dataSize = dataSize;
    request->payload[0] = 2;
    request->payload[1] = flags;
}

static void test_simulator_enables_hil(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x09, SIMULATOR_BASE_PAYLOAD_SIZE);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(replyLen >= 21);
    TEST_ASSERT_TRUE(replyLen <= 424);
    TEST_ASSERT_TRUE(replyLen < 424);
    TEST_ASSERT_EQUAL_HEX8(255, reply[19]);
    /* iNav fc_msp.c:4083-4086 replies -500 when disarmed. */
    TEST_ASSERT_EQUAL_INT16(-500, (int16_t)(reply[6] | (reply[7] << 8)));
    TEST_ASSERT_TRUE(hilIsActive());
    hilSetActive(false);
}

static void test_simulator_injects_physics(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    imuSample_t imu;
    baroSample_t baro;
    magNormalizedSample_t mag;
    uint8_t *p;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.cmd = 0x201F;
    request.dataSize = SIMULATOR_BASE_PAYLOAD_SIZE;
    p = request.payload;
    p[0] = 2;
    p[1] = 0x09;
    /* The attitude triple is consumed in both HITL_USE_IMU branches
     * (iNav fc_msp.c:4031-4037). */
    p += 2 + 24 + 6;
    p[0] = 0xE8; p[1] = 0x03;  /* acc x  = 1000 -> 1 g */
    p[2] = 0xE8; p[3] = 0x03;  /* acc y  = 1000 -> iNav +1 g */
    p[4] = 0; p[5] = 0;        /* acc z  = 0 */
    p[6] = 0x10; p[7] = 0x00;  /* gyro x = 16 -> 1 dps */
    p[8] = 0x10; p[9] = 0x00;  /* gyro y = 16 -> 1 dps */
    p[10] = 0x10; p[11] = 0x00; /* gyro z = 16 -> 1 dps */
    p += 12;
    p[0] = 0xCD; p[1] = 0x8B; p[2] = 0x01; p[3] = 0x00; /* 101325 Pa */
    p += 4;
    p[0] = 0x64; p[1] = 0x00;
    p[2] = 0xC8; p[3] = 0x00;
    p[4] = 0x2C; p[5] = 0x01;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(hilGetImu(&imu));
    /* +-16 g range: 1 g is 32768 / 16 = 2048 counts (math/units.h:40). */
    TEST_ASSERT_EQUAL_INT16(2048, imu.ax);
    /* iNav fc_msp.c:4040-4050 injects the wire accel with no sign conversion. */
    TEST_ASSERT_EQUAL_INT16(2048, imu.ay);
    /* +-2000 dps range: 1 dps is 32768 / 2000 = 16 counts (math/units.h:37). */
    TEST_ASSERT_EQUAL_INT16(16, imu.gx);
    /* iNav fc_msp.c:4040-4050 injects the wire gyro with no sign conversion. */
    TEST_ASSERT_EQUAL_INT16(16, imu.gy);
    TEST_ASSERT_EQUAL_INT16(16, imu.gz);
    TEST_ASSERT_TRUE(hilGetBaro(&baro));
    TEST_ASSERT_EQUAL_INT32(101325, baro.pressurePa);
    TEST_ASSERT_TRUE(hilGetMag(&mag));
    /* iNav wire LSB / 20 -> normalized body frame. */
    TEST_ASSERT_EQUAL_INT32(5, mag.x);
    TEST_ASSERT_EQUAL_INT32(10, mag.y);
    TEST_ASSERT_EQUAL_INT32(15, mag.z);
    hilSetActive(false);
}

static void putGpsU16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)(value >> 8);
}

static void putGpsU32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFu);
    dst[1] = (uint8_t)((value >> 8) & 0xFFu);
    dst[2] = (uint8_t)((value >> 16) & 0xFFu);
    dst[3] = (uint8_t)(value >> 24);
}

static void fillSimulatorGpsBlock(uint8_t *p, uint8_t fixType, uint8_t numSat,
                                  int32_t lat, int32_t lon, int32_t altCm,
                                  int16_t speed, int16_t course,
                                  int16_t velN, int16_t velE, int16_t velD)
{
    p[0] = fixType;
    p[1] = numSat;
    putGpsU32(&p[2], (uint32_t)lat);
    putGpsU32(&p[6], (uint32_t)lon);
    putGpsU32(&p[10], (uint32_t)altCm);
    putGpsU16(&p[14], (uint16_t)speed);
    putGpsU16(&p[16], (uint16_t)course);
    putGpsU16(&p[18], (uint16_t)velN);
    putGpsU16(&p[20], (uint16_t)velE);
    putGpsU16(&p[22], (uint16_t)velD);
}

static void test_simulator_injects_gps_fix(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    featureSet(FEATURE_GPS);
    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x10,
                         SIMULATOR_BASE_PAYLOAD_SIZE);
    fillSimulatorGpsBlock(&request.payload[2], 2U, 8U,
                          481173000, 115166667, 54540,
                          1234, 905, 100, -200, 50);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(s_hasInjectedFix);
    TEST_ASSERT_TRUE(s_injectedFix.valid);
    TEST_ASSERT_EQUAL_INT32(481173000, s_injectedFix.latE7);
    TEST_ASSERT_EQUAL_INT32(115166667, s_injectedFix.lonE7);
    TEST_ASSERT_EQUAL_INT32(545400, s_injectedFix.altMm);
    TEST_ASSERT_EQUAL_INT32(1234, s_injectedFix.speedCms);
    TEST_ASSERT_EQUAL_INT32(9050, s_injectedFix.courseCdeg);
    TEST_ASSERT_EQUAL_UINT8(2U, s_injectedFix.fixType);
    TEST_ASSERT_EQUAL_UINT8(8U, s_injectedFix.satellites);
    TEST_ASSERT_EQUAL_UINT16(100U, s_injectedFix.hdop);
    TEST_ASSERT_EQUAL_INT32(100, s_injectedFix.velNE_cms[0]);
    TEST_ASSERT_EQUAL_INT32(-200, s_injectedFix.velNE_cms[1]);
    TEST_ASSERT_EQUAL_INT32(50, s_injectedFix.velD_cms);
    TEST_ASSERT_TRUE(s_injectedFix.validVelNE);
    TEST_ASSERT_TRUE(s_injectedFix.validVelD);
    TEST_ASSERT_EQUAL_UINT32(0U, s_injectedFix.timestampMs);
    hilSetActive(false);
}

static void test_simulator_gps_course_normalizes_and_invalid_injects(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    featureSet(FEATURE_GPS);
    memset(reply, 0xAA, sizeof(reply));
    {
        gnssFix_t seed;

        memset(&seed, 0, sizeof(seed));
        seed.latE7 = 111;
        seed.lonE7 = 222;
        seed.altMm = 333;
        seed.speedCms = 444;
        seed.courseCdeg = 9000;
        gnssSolutionWriteDriver(&seed);
    }
    initSimulatorRequest(&request, 0x01 | 0x10,
                         SIMULATOR_BASE_PAYLOAD_SIZE);
    fillSimulatorGpsBlock(&request.payload[2], 0U, 0U,
                          0, 0, 0, 0, -905, 0, 0, 0);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(s_hasInjectedFix);
    TEST_ASSERT_FALSE(s_injectedFix.valid);
    TEST_ASSERT_EQUAL_UINT8(0U, s_injectedFix.fixType);
    TEST_ASSERT_EQUAL_UINT16(9999U, s_injectedFix.hdop);
    TEST_ASSERT_EQUAL_UINT8(0U, s_injectedFix.satellites);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.latE7);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.lonE7);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.altMm);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.speedCms);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.courseCdeg);
    TEST_ASSERT_FALSE(s_injectedFix.validVelNE);
    TEST_ASSERT_FALSE(s_injectedFix.validVelD);
    TEST_ASSERT_FALSE(s_injectedFix.validEPE);
    hilSetActive(false);
}

/* A HIL no-fix frame publishes a complete no-fix; the real driver buffer must
 * not be overwritten because HIL is an alternate source, not a second writer. */
static void test_acceptance_hitl_no_fix_leaves_real_driver_untouched(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    gnssFix_t seed;
    gnssFix_t driver;

    featureSet(FEATURE_GPS);
    memset(&seed, 0, sizeof(seed));
    seed.fixType = 2U;
    seed.satellites = 8U;
    seed.latE7 = 481173000;
    seed.lonE7 = 115166667;
    seed.validVelNE = true;
    seed.validVelD = true;
    seed.validEPE = true;
    gnssSolutionWriteDriver(&seed);

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x10,
                         SIMULATOR_BASE_PAYLOAD_SIZE);
    fillSimulatorGpsBlock(&request.payload[2], 0U, 0U,
                          0, 0, 0, 0, 0, 0, 0, 0);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(gnssSolutionGetDriver(&driver));
    TEST_ASSERT_EQUAL_INT32(seed.latE7, driver.latE7);
    TEST_ASSERT_EQUAL_INT32(seed.lonE7, driver.lonE7);
    TEST_ASSERT_TRUE(driver.validVelNE);
    TEST_ASSERT_TRUE(driver.validVelD);
    TEST_ASSERT_TRUE(driver.validEPE);

    TEST_ASSERT_EQUAL_UINT8(0U, s_injectedFix.fixType);
    TEST_ASSERT_FALSE(s_injectedFix.valid);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.latE7);
    TEST_ASSERT_EQUAL_INT32(0, s_injectedFix.lonE7);
    TEST_ASSERT_FALSE(s_injectedFix.validVelNE);
    TEST_ASSERT_FALSE(s_injectedFix.validVelD);
    TEST_ASSERT_FALSE(s_injectedFix.validEPE);
    hilSetActive(false);
}

static void test_simulator_gps_requires_flag_and_feature(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    featureSet(FEATURE_GPS);
    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);
    fillSimulatorGpsBlock(&request.payload[2], 2U, 8U,
                          481173000, 115166667, 54540, 0, 0, 0, 0, 0);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(s_hasInjectedFix);
    hilSetActive(false);

    featureClear(FEATURE_GPS);
    s_hasInjectedFix = false;
    initSimulatorRequest(&request, 0x01 | 0x10,
                         SIMULATOR_BASE_PAYLOAD_SIZE);
    fillSimulatorGpsBlock(&request.payload[2], 2U, 8U,
                          481173000, 115166667, 54540, 0, 0, 0, 0, 0);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(s_hasInjectedFix);
    hilSetActive(false);
}

static void test_simulator_gps_timeout_bit_is_not_new_data(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    featureSet(FEATURE_GPS);
    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x80,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 2 + 1);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 0x11;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 1] = 0x22;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 2] = 0x01;
    fillSimulatorGpsBlock(&request.payload[2], 2U, 8U,
                          481173000, 115166667, 54540, 0, 0, 0, 0, 0);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(s_hasInjectedFix);
    TEST_ASSERT_EQUAL_HEX16(0x0181, hilGetSimulatorFlags());
    hilSetActive(false);
}

static void test_simulator_truth_used_without_use_imu(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint8_t *p;
    hilAttitudeTruth_t truth = { 0 };

    memset(reply, 0xAA, sizeof(reply));
    memset(&request, 0, sizeof(request));
    request.cmd = 0x201F;
    request.dataSize = SIMULATOR_BASE_PAYLOAD_SIZE;
    p = request.payload;
    p[0] = 2;
    p[1] = 0x01; /* HITL_ENABLE, HITL_USE_IMU clear */
    p += 2 + 24;
    p[0] = 0x64; p[1] = 0x00;  /* roll 100 deci-deg */
    p[2] = 0x38; p[3] = 0xFF;  /* pitch -200 deci-deg */
    p[4] = 0x2C; p[5] = 0x01;  /* yaw 300 deci-deg */

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(hilGetAttitudeTruth(&truth));
    TEST_ASSERT_EQUAL_INT32(1000, truth.rollCentideg);
    /* The simulator truth is already iNav-shaped: nose-up is -200 deci-deg,
     * and the snapshot publishes that directly (fc_msp.c:4031-4037). */
    TEST_ASSERT_EQUAL_INT32(-2000, truth.pitchCentideg);
    TEST_ASSERT_EQUAL_INT32(3000, truth.yawCentideg);
    hilSetActive(false);
}

static void test_simulator_use_imu_skips_truth(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint8_t *p;
    hilAttitudeTruth_t truth = { 0 };
    imuSample_t imu;

    memset(reply, 0xAA, sizeof(reply));
    memset(&request, 0, sizeof(request));
    request.cmd = 0x201F;
    request.dataSize = SIMULATOR_BASE_PAYLOAD_SIZE;
    p = request.payload;
    p[0] = 2;
    p[1] = 0x09; /* HITL_ENABLE | HITL_USE_IMU */
    p += 2 + 24;
    p[0] = 0x64; p[1] = 0x00;
    p[2] = 0x38; p[3] = 0xFF;
    p[4] = 0x2C; p[5] = 0x01;
    p += 6;
    p[0] = 0xE8; p[1] = 0x03; /* acc x = 1000 -> 1 g */

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FALSE(hilGetAttitudeTruth(&truth));
    TEST_ASSERT_TRUE(hilGetImu(&imu));
    TEST_ASSERT_EQUAL_INT16(2048, imu.ax);
    hilSetActive(false);
}

static void test_simulator_reply_pitch_is_inav_direct(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    s_inputValues[INPUT_STABILIZED_PITCH] = 250;
    s_inputValues[INPUT_STABILIZED_YAW] = 300;
    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    /*
     * HIL replies INPUT_STABILIZED_PITCH directly; it does not pass through
     * servoParams[].rate or the servo mixer, so a servo rate of -100 cannot
     * reverse this.  INPUT_STABILIZED_PITCH is iNav positive nose-down
     * (fc_msp.c:4085-4089), so the reply is written with no extra inversion.
     */
    TEST_ASSERT_EQUAL_INT16(250, (int16_t)(reply[2] | (reply[3] << 8)));
    TEST_ASSERT_EQUAL_INT16(300, (int16_t)(reply[4] | (reply[5] << 8)));
    hilSetActive(false);
}

static uint32_t simulatorDebugWord(const uint8_t *reply)
{
    return (uint32_t)reply[9] | ((uint32_t)reply[10] << 8) |
           ((uint32_t)reply[11] << 16) | ((uint32_t)reply[12] << 24);
}

static void collectSimulatorDebug(mspPacket_t *request, uint32_t dbg[8],
                                  bool seen[8])
{
    uint8_t reply[512];

    for (int i = 0; i < 8; i++) {
        int replyLen = -1;
        uint8_t slot;

        memset(reply, 0, sizeof(reply));
        TEST_ASSERT_TRUE(mspFcHandle(request, reply, (int)sizeof(reply),
                                     &replyLen));
        slot = (uint8_t)(reply[8] & 7u);
        TEST_ASSERT_FALSE(seen[slot]);
        seen[slot] = true;
        dbg[slot] = simulatorDebugWord(reply);
    }
}

static void test_simulator_debug_word_reports_state(void)
{
    mspPacket_t request;
    uint32_t dbg[8] = { 0 };
    bool seen[8] = { false };

    s_attitudeHookEnabled = true;
    s_attitudeValid = true;
    s_rollCdeg = 100;
    s_pitchCdeg = -200;
    s_yawCdeg = 300;
    s_testOutputMode = OUTPUT_MODE_STAB;
    s_testArmed = true;
    s_testFailsafeActive = true;

    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);
    collectSimulatorDebug(&request, dbg, seen);

    TEST_ASSERT_EQUAL_UINT32(((uint32_t)OUTPUT_MODE_STAB << 8) | 0x07u, dbg[7]);
    TEST_ASSERT_EQUAL_UINT32(0, dbg[0]);
    hilSetActive(false);
}

static void test_simulator_debug_slots_report_autotune(void)
{
    mspPacket_t request;
    uint32_t dbg[8] = { 0 };
    bool seen[8] = { false };

    flightModeFlags |= AUTO_TUNE;
    s_testAutotuneCount[0] = 11;
    s_testAutotuneCount[1] = 22;
    s_testAutotuneCount[2] = 33;
    s_pidBank.pid[PID_ROLL].FF = pidGainFromWire(44);
    s_pidBank.pid[PID_PITCH].FF = pidGainFromWire(55);
    s_pidBank.pid[PID_YAW].FF = pidGainFromWire(66);

    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);
    collectSimulatorDebug(&request, dbg, seen);

    TEST_ASSERT_EQUAL_UINT32(1, dbg[0]);
    TEST_ASSERT_EQUAL_UINT32(11, dbg[1]);
    TEST_ASSERT_EQUAL_UINT32(22, dbg[2]);
    TEST_ASSERT_EQUAL_UINT32(33, dbg[3]);
    TEST_ASSERT_EQUAL_UINT32(44, dbg[4]);
    TEST_ASSERT_EQUAL_UINT32(55, dbg[5]);
    TEST_ASSERT_EQUAL_UINT32(66, dbg[6]);
    flightModeFlags &= ~AUTO_TUNE;
    hilSetActive(false);
}

static void test_simulator_vbat_reports_analog(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x02 | 0x20,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 1);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 126;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(replyLen >= 21);
    TEST_ASSERT_TRUE(replyLen <= 424);
    TEST_ASSERT_TRUE(replyLen < 424);

    memset(&request, 0, sizeof(request));
    request.cmd = 110;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(7, replyLen);
    TEST_ASSERT_EQUAL_UINT8(126, reply[0]);
    hilSetActive(false);
}

static void test_simulator_vbat_ignored_without_battery_flag(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    /* iNav battery.c:300-303 arms the simulator voltage only when
     * SIMULATOR_MODE_HITL && HITL_SIMULATE_BATTERY (1<<1); without it the
     * simulator field is ignored. */
    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x20,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 1);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 126;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(replyLen >= 21);
    TEST_ASSERT_TRUE(replyLen <= 424);
    TEST_ASSERT_TRUE(replyLen < 424);

    memset(&request, 0, sizeof(request));
    request.cmd = 110;
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(7, replyLen);
    TEST_ASSERT_EQUAL_UINT8(0, reply[0]);
    hilSetActive(false);
}

static void test_simulator_airspeed_sets_pitot(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint16_t airspeed = 0;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x40,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 2);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 0xE8;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 1] = 0x03;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(hilGetAirspeed(&airspeed));
    TEST_ASSERT_EQUAL_UINT16(1000, airspeed);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 61.25f, mspSensorGetDiffPressure());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1000.0f,
        sqrtf(2.0f * mspSensorGetDiffPressure() / 1.225f) * 100.0f);

    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 61.25f, mspSensorGetDiffPressure());
    hilSetActive(false);
}

static void test_simulator_extended_flags_consume_placeholder(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint8_t vbat = 0;
    uint16_t airspeed = 0;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x20 | 0x80,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 1 + 2 + 1);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 126;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 1] = 0x11;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 2] = 0x22;
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE + 3] = 0x02;

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(hilGetVbat(&vbat));
    TEST_ASSERT_EQUAL_UINT8(126, vbat);
    TEST_ASSERT_EQUAL_HEX16(0x02A1, hilGetSimulatorFlags());
    TEST_ASSERT_FALSE(hilGetAirspeed(&airspeed));
    hilSetActive(false);
}

static void test_simulator_truncated_tail_is_rejected(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint8_t vbat = 0;
    uint16_t airspeed = 0;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01 | 0x40,
                         SIMULATOR_BASE_PAYLOAD_SIZE + 1);
    request.payload[SIMULATOR_BASE_PAYLOAD_SIZE] = 0xE8;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_FALSE(hilIsActive());
    TEST_ASSERT_FALSE(hilGetVbat(&vbat));
    TEST_ASSERT_FALSE(hilGetAirspeed(&airspeed));
    TEST_ASSERT_FALSE(mspSensorIsValid());
}

static void test_simulator_version1_disconnect_exits_hil(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;

    memset(reply, 0xAA, sizeof(reply));
    initSimulatorRequest(&request, 0x01, SIMULATOR_BASE_PAYLOAD_SIZE);
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_TRUE(hilIsActive());

    /* The plugin disconnect frame: simulator version 1, flags 0. */
    request.payload[0] = 1;
    request.payload[1] = 0;
    (void)mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen);
    TEST_ASSERT_FALSE(hilIsActive());
}

static void test_set_raw_rc_injects_channels(void)
{
    mspPacket_t request;
    uint8_t reply[512];
    int replyLen = -1;
    uint16_t us[HIL_RC_CHANNELS] = { 1500, 1600, 1400, 1500, 1000, 2000 };
    uint16_t out[HIL_RC_CHANNELS];
    uint8_t count = 0;

    hilSetActive(true);
    memset(&request, 0, sizeof(request));
    request.cmd = 200;
    request.dataSize = 12;
    for (uint8_t i = 0; i < 6; ++i) {
        request.payload[i * 2] = (uint8_t)(us[i] & 0xFF);
        request.payload[i * 2 + 1] = (uint8_t)(us[i] >> 8);
    }

    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply), &replyLen));
    TEST_ASSERT_TRUE(hilGetRc(out, &count));
    TEST_ASSERT_EQUAL_UINT8(6, count);
    TEST_ASSERT_EQUAL_UINT16(1500, out[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, out[5]);
    hilSetActive(false);
}


static void test_voltage_meter_config_round_trip(void)
{
    uint8_t reply[8];
    uint8_t payload[4] = {11, 33, 42, 35};
    int32_t value = 0;
    int replyLen;

    replyLen = runRequest(0x39, payload, sizeof(payload), reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(paramGet("vbat_scale", &value));
    TEST_ASSERT_EQUAL_INT32(110, value);
    TEST_ASSERT_TRUE(paramGet("vbat_min_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(330, value);
    TEST_ASSERT_TRUE(paramGet("vbat_max_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(420, value);
    TEST_ASSERT_TRUE(paramGet("vbat_warning_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(350, value);

    memset(reply, 0xAA, sizeof(reply));
    replyLen = runRequest(0x38, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(4, replyLen);
    TEST_ASSERT_EQUAL_HEX8(11, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(33, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(42, reply[2]);
    TEST_ASSERT_EQUAL_HEX8(35, reply[3]);
}

static void test_servo_mix_rules_dump_and_set(void)
{
    uint8_t reply[300];
    uint8_t payload[9];
    int replyLen;

    replyLen = runRequest(0xF1, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(32 * 8, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(0, reply[1]);
    TEST_ASSERT_EQUAL_UINT16(0, (uint16_t)(reply[2] | (reply[3] << 8)));
    TEST_ASSERT_EQUAL_HEX8(0, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(100, reply[6]);

    payload[0] = 5;
    payload[1] = 2;
    payload[2] = 1;
    payload[3] = 0x2C;
    payload[4] = 0x01;
    payload[5] = 0;
    payload[6] = 0;
    payload[7] = 0;
    payload[8] = 0;
    TEST_ASSERT_EQUAL_INT(0, runRequest(0xF2, payload, sizeof(payload), reply,
                                       sizeof(reply)));

    replyLen = runRequest(0xF1, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(32 * 8, replyLen);
    TEST_ASSERT_EQUAL_HEX8(2, reply[5 * 8 + 0]);
    TEST_ASSERT_EQUAL_HEX8(1, reply[5 * 8 + 1]);
    TEST_ASSERT_EQUAL_UINT16(300, (uint16_t)(reply[5 * 8 + 2] |
                                             (reply[5 * 8 + 3] << 8)));
}


static void test_absent_subsystems_report_zero_blocks(void)
{
    uint8_t reply[64];
    uint8_t wp = 3;
    int replyLen;

    replyLen = runRequest(0x4F, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(11, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[10]);

    replyLen = runRequest(0x50, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(4, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[3]);

    replyLen = runRequest(0x201A, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(10, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[9]);

    replyLen = runRequest(0x54, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(1, replyLen);
    TEST_ASSERT_EQUAL_HEX8(0, reply[0]);

    replyLen = runRequest(0x0C, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(13, replyLen);

    replyLen = runRequest(0x15, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);

    replyLen = runRequest(0x17, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(12, replyLen);

    replyLen = runRequest(0x10, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    replyLen = runRequest(0x76, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(-1, replyLen);

    replyLen = runRequest(0x76, &wp, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8(3, reply[0]);
    TEST_ASSERT_EQUAL_HEX8(NAV_WP_ACTION_RTH, reply[1]);
    TEST_ASSERT_EQUAL_HEX8(NAV_WP_FLAG_LAST, reply[20]);
}

static void putLe16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
}

static void putLe32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
    dst[2] = (uint8_t)((value >> 16) & 0xFFU);
    dst[3] = (uint8_t)((value >> 24) & 0xFFU);
}

static void buildWaypointRecord(uint8_t *record, uint8_t wpNo, uint8_t action,
                                uint32_t lat, uint32_t lon, uint32_t alt,
                                uint16_t p1, uint16_t p2, uint16_t p3,
                                uint8_t flag)
{
    record[0] = wpNo;
    record[1] = action;
    putLe32(&record[2], lat);
    putLe32(&record[6], lon);
    putLe32(&record[10], alt);
    putLe16(&record[14], p1);
    putLe16(&record[16], p2);
    putLe16(&record[18], p3);
    record[20] = flag;
}

static void test_wp_home_reply_is_the_captured_origin(void)
{
    uint8_t wpNo = 0;
    uint8_t expected[21];
    uint8_t reply[64];
    int replyLen;

    s_hasOrigin = true;
    s_originLatE7 = 480000000;
    s_originLonE7 = 110000000;
    s_originAltMm = 123490;

    /*
     * navigation/navigation.c:3621-3634: the default record (RTH + LAST) is
     * pre-filled and waypoint 0 only overwrites lat/lon/alt.
     */
    buildWaypointRecord(expected, 0, NAV_WP_ACTION_RTH, 480000000U,
                        110000000U, 12349U, 0U, 0U, 0U, NAV_WP_FLAG_LAST);

    replyLen = runRequest(0x76, &wpNo, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 21);
}

static void test_wp_mission_reply_keeps_stored_fields(void)
{
    waypoint_t list[3];
    uint8_t expected[21];
    uint8_t reply[64];
    uint8_t wpNo = 2;
    int replyLen;

    memset(list, 0, sizeof(list));
    list[0].lat = 100;
    list[0].lon = 200;
    list[0].alt = 300;
    list[0].action = NAV_WP_ACTION_WAYPOINT;
    list[1].lat = 480000123;
    list[1].lon = -110000456;
    list[1].alt = 4321;
    list[1].p1 = 7;
    list[1].p2 = -8;
    list[1].p3 = 9;
    list[1].action = NAV_WP_ACTION_SET_POI;
    list[1].flag = 0;
    list[2].lat = 480001000;
    list[2].lon = 110001000;
    list[2].alt = 7654;
    list[2].action = NAV_WP_ACTION_WAYPOINT;
    list[2].flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointLoad(list, 3U));

    buildWaypointRecord(expected, 2, NAV_WP_ACTION_SET_POI,
                        (uint32_t)list[1].lat, (uint32_t)list[1].lon,
                        (uint32_t)list[1].alt, 7U, (uint16_t)-8, 9U, 0U);
    replyLen = runRequest(0x76, &wpNo, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 21);

    wpNo = 3;
    buildWaypointRecord(expected, 3, NAV_WP_ACTION_WAYPOINT,
                        (uint32_t)list[2].lat, (uint32_t)list[2].lon,
                        (uint32_t)list[2].alt, 0U, 0U, 0U,
                        NAV_WP_FLAG_LAST);
    replyLen = runRequest(0x76, &wpNo, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 21);
}

static void test_wp_missing_number_returns_inav_default(void)
{
    waypoint_t list[2];
    uint8_t expected[21];
    uint8_t reply[64];
    uint8_t wpNo;
    int replyLen;

    memset(list, 0, sizeof(list));
    list[0].lat = 1;
    list[1].lat = 2;
    TEST_ASSERT_TRUE(waypointLoad(list, 2U));

    wpNo = 5;
    buildWaypointRecord(expected, 5, NAV_WP_ACTION_RTH, 0U, 0U, 0U, 0U, 0U,
                        0U, NAV_WP_FLAG_LAST);
    replyLen = runRequest(0x76, &wpNo, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 21);

    wpNo = (uint8_t)(NAV_MAX_WAYPOINTS + 1);
    buildWaypointRecord(expected, wpNo, NAV_WP_ACTION_RTH, 0U, 0U, 0U, 0U, 0U,
                        0U, NAV_WP_FLAG_LAST);
    replyLen = runRequest(0x76, &wpNo, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, reply, 21);
}

static void test_set_wp_round_trip(void)
{
    uint8_t payload[21];
    uint8_t reply[64];
    waypoint_t got;
    int replyLen;

    buildWaypointRecord(payload, 5, NAV_WP_ACTION_SET_POI, 0x12345678U,
                        0xFEDCBA98U, 0x01020304U, 0x1122U, 0x3344U, 0xFFFEU,
                        NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(0, runRequest(0xD1, payload, 21, reply,
                                       sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(5U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(5U, &got));
    TEST_ASSERT_EQUAL_INT32(0x12345678, got.lat);
    TEST_ASSERT_EQUAL_INT32((int32_t)0xFEDCBA98U, got.lon);
    TEST_ASSERT_EQUAL_INT32(0x01020304, got.alt);
    TEST_ASSERT_EQUAL_INT16(0x1122, got.p1);
    TEST_ASSERT_EQUAL_INT16(0x3344, got.p2);
    TEST_ASSERT_EQUAL_INT16((int16_t)0xFFFEU, got.p3);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, got.flag);

    replyLen = runRequest(0x76, payload, 1, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(21, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, reply, 21);
}

static void test_set_wp_while_armed_acks_and_stores(void)
{
    uint8_t payload[21];
    uint8_t reply[64];
    uint8_t wpNo = 1;
    waypoint_t got;

    buildWaypointRecord(payload, 1, NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U,
                        0U, 0U, 0U, NAV_WP_FLAG_LAST);
    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;
    TEST_ASSERT_EQUAL_INT(0, runRequest(0xD1, payload, 21, reply,
                                       sizeof(reply)));
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(100, got.lat);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, got.flag);
    TEST_ASSERT_EQUAL_INT(21, runRequest(0x76, &wpNo, 1, reply,
                                         sizeof(reply)));
}

static void test_set_wp_rejects_invalid_without_state_change(void)
{
    waypoint_t list[2];
    uint8_t payload[21];
    uint8_t reply[64];
    waypoint_t got;

    memset(list, 0, sizeof(list));
    list[0].lat = 10;
    list[1].lat = 20;
    TEST_ASSERT_TRUE(waypointLoad(list, 2U));

    buildWaypointRecord(payload, 1, NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U,
                        0U, 0U, 0U, NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(-1, runRequest(0xD1, payload, 20, reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(10, got.lat);

    buildWaypointRecord(payload, 0, NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U,
                        0U, 0U, 0U, NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(-1, runRequest(0xD1, payload, 21, reply,
                                        sizeof(reply)));

    buildWaypointRecord(payload, 255, NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U,
                        0U, 0U, 0U, NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(-1, runRequest(0xD1, payload, 21, reply,
                                        sizeof(reply)));

    buildWaypointRecord(payload, (uint8_t)(NAV_MAX_WAYPOINTS + 1),
                        NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U, 0U, 0U, 0U,
                        NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(-1, runRequest(0xD1, payload, 21, reply,
                                        sizeof(reply)));

    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_EQUAL_UINT16(1U, waypointActiveIndex());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(10, got.lat);
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_INT32(20, got.lat);
}

static void test_wp_getinfo_reports_count_and_validity(void)
{
    waypoint_t list[3];
    const uint8_t empty[4] = {0, NAV_MAX_WAYPOINTS, 0, 0};
    const uint8_t three[4] = {0, NAV_MAX_WAYPOINTS, 1, 3};
    uint8_t reply[8];
    int replyLen;

    replyLen = runRequest(0x14, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(4, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(empty, reply, 4);

    memset(list, 0, sizeof(list));
    list[0].lat = 100;
    list[1].lat = 200;
    list[2].lat = 300;
    list[2].flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointLoad(list, 3U));
    replyLen = runRequest(0x14, NULL, 0, reply, sizeof(reply));
    TEST_ASSERT_EQUAL_INT(4, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(three, reply, 4);
}

static void test_fw_approach_command_names(void)
{
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_FW_APPROACH",
                             mspFcCommandName(MSP2_INAV_FW_APPROACH));
    TEST_ASSERT_EQUAL_STRING("MSP2_INAV_SET_FW_APPROACH",
                             mspFcCommandName(MSP2_INAV_SET_FW_APPROACH));
}

/*
 * Configurator mission_control.js load chain (MSPHelper.js:3122-3136) reads
 * every FwApproach slot 0..16 before it reaches MSP_WP.  All 17 reads must
 * answer, the 8 safehome slots with a zero entry, and a mission slot must
 * round-trip through MSP2_INAV_SET_FW_APPROACH unchanged.
 */
static void test_fw_approach_configurator_sequence(void)
{
    uint8_t payload[MSP_FC_FW_APPROACH_SIZE];
    uint8_t reply[32];
    uint8_t readIndex;
    uint8_t setIndex;
    int replyLen;
    int i;

    resetFwAutolandApproach(-1);

    for (readIndex = 0; readIndex < FW_AUTOLAND_APPROACH_COUNT; readIndex++) {
        replyLen = runRequest(MSP2_INAV_FW_APPROACH, &readIndex, 1, reply,
                              sizeof(reply));
        TEST_ASSERT_EQUAL_INT(MSP_FC_FW_APPROACH_SIZE, replyLen);
        TEST_ASSERT_EQUAL_HEX8(readIndex, reply[0]);
        for (i = 1; i < MSP_FC_FW_APPROACH_SIZE; i++) {
            TEST_ASSERT_EQUAL_HEX8(0, reply[i]);
        }
    }

    setIndex = FW_AUTOLAND_MISSION_APPROACH_BASE;
    payload[0] = setIndex;
    putLe32(&payload[1], 12000U);
    putLe32(&payload[5], 3000U);
    payload[9] = (uint8_t)FW_AUTOLAND_APPROACH_DIRECTION_RIGHT;
    putLe16(&payload[10], 200U);
    putLe16(&payload[12], 180U);
    payload[14] = 1;

    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_FW_APPROACH, payload,
                                        MSP_FC_FW_APPROACH_SIZE, reply,
                                        sizeof(reply)));
    replyLen = runRequest(MSP2_INAV_FW_APPROACH, &setIndex, 1, reply,
                          sizeof(reply));
    TEST_ASSERT_EQUAL_INT(MSP_FC_FW_APPROACH_SIZE, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, reply, MSP_FC_FW_APPROACH_SIZE);

    /* The last mission slot is reachable and independent of the first. */
    setIndex = (uint8_t)(FW_AUTOLAND_APPROACH_COUNT - 1U);
    payload[0] = setIndex;
    putLe32(&payload[1], 9900U);
    putLe32(&payload[5], 1100U);
    payload[9] = (uint8_t)FW_AUTOLAND_APPROACH_DIRECTION_LEFT;
    putLe16(&payload[10], 90U);
    putLe16(&payload[12], 270U);
    payload[14] = 0;
    TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_FW_APPROACH, payload,
                                        MSP_FC_FW_APPROACH_SIZE, reply,
                                        sizeof(reply)));
    replyLen = runRequest(MSP2_INAV_FW_APPROACH, &setIndex, 1, reply,
                          sizeof(reply));
    TEST_ASSERT_EQUAL_INT(MSP_FC_FW_APPROACH_SIZE, replyLen);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, reply, MSP_FC_FW_APPROACH_SIZE);

    TEST_ASSERT_EQUAL_INT32(12000,
                            fwAutolandApproach(FW_AUTOLAND_MISSION_APPROACH_BASE)
                                ->approachAlt);
}

/*
 * Slots 0..7 are the safehome-indexed approaches.  They share the 17-entry
 * fw_autoland array, so MSP2_INAV_SET_FW_APPROACH round-trips and
 * MSP2_INAV_SET_SAFEHOME clears the matching slot.
 */
static void test_fw_approach_safehome_slots_round_trip(void)
{
    uint8_t payload[MSP_FC_FW_APPROACH_SIZE];
    uint8_t reply[32];
    uint8_t index = 0;
    int replyLen;

    resetFwAutolandApproach(-1);
    memset(payload, 0, sizeof(payload));
    putLe32(&payload[1], 4321U);
    putLe32(&payload[5], 1234U);
    payload[9] = (uint8_t)FW_AUTOLAND_APPROACH_DIRECTION_RIGHT;
    putLe16(&payload[10], 45U);
    putLe16(&payload[12], 225U);
    payload[14] = 1;

    for (index = 0; index < FW_AUTOLAND_MISSION_APPROACH_BASE; index++) {
        payload[0] = index;
        TEST_ASSERT_EQUAL_INT(0, runRequest(MSP2_INAV_SET_FW_APPROACH,
                                            payload, MSP_FC_FW_APPROACH_SIZE,
                                            reply, sizeof(reply)));
        replyLen = runRequest(MSP2_INAV_FW_APPROACH, &index, 1, reply,
                              sizeof(reply));
        TEST_ASSERT_EQUAL_INT(MSP_FC_FW_APPROACH_SIZE, replyLen);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(payload, reply, MSP_FC_FW_APPROACH_SIZE);
    }
}

static void test_fw_approach_rejects_bad_length_and_index(void)
{
    uint8_t payload[MSP_FC_FW_APPROACH_SIZE + 1];
    uint8_t reply[32];
    uint8_t index;

    memset(payload, 0, sizeof(payload));
    payload[0] = 0xFF;

    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_FW_APPROACH, NULL, 0,
                                        reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_FW_APPROACH,
                                        &payload[0], 1, reply, sizeof(reply)));

    index = (uint8_t)FW_AUTOLAND_APPROACH_COUNT;
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_FW_APPROACH, &index, 1,
                                        reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_FW_APPROACH, payload,
                                        MSP_FC_FW_APPROACH_SIZE - 1, reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_FW_APPROACH, payload,
                                        MSP_FC_FW_APPROACH_SIZE + 1, reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(MSP2_INAV_SET_FW_APPROACH, &index,
                                        MSP_FC_FW_APPROACH_SIZE, reply,
                                        sizeof(reply)));
}

/*
 * MSP_WP_MISSION_SAVE (19) copies the live list into the stored records;
 * MSP_WP_MISSION_LOAD (18) restores them, so a RAM edit between the two is
 * discarded.  The mission id byte is reserved and ignored.
 */
static void test_mission_save_then_load_round_trip(void)
{
    waypoint_t list[3];
    waypoint_t changed;
    waypoint_t got;
    uint8_t missionId = 0;
    uint8_t reply[8];

    memset(list, 0, sizeof(list));
    list[0].lat = 1000;
    list[0].lon = 2000;
    list[0].alt = 3000;
    list[0].action = NAV_WP_ACTION_WAYPOINT;
    list[1].lat = 4000;
    list[1].lon = 5000;
    list[1].alt = 6000;
    list[1].action = NAV_WP_ACTION_HOLD_TIME;
    list[2].lat = 7000;
    list[2].lon = 8000;
    list[2].alt = 9000;
    list[2].action = NAV_WP_ACTION_WAYPOINT;
    list[2].flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointLoad(list, 3U));

    TEST_ASSERT_EQUAL_INT(0, runRequest(19, &missionId, 1, reply,
                                       sizeof(reply)));

    memset(&changed, 0, sizeof(changed));
    changed.lat = 4242;
    changed.action = NAV_WP_ACTION_WAYPOINT;
    changed.flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointSet(1U, &changed));
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(4242, got.lat);

    TEST_ASSERT_EQUAL_INT(0, runRequest(18, &missionId, 1, reply,
                                       sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(3U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[0], &got, sizeof(got));
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[1], &got, sizeof(got));
    TEST_ASSERT_TRUE(waypointGet(3U, &got));
    TEST_ASSERT_EQUAL_MEMORY(&list[2], &got, sizeof(got));
}

static void test_mission_commands_reject_wrong_payload_length(void)
{
    uint8_t missionId[2] = {0, 0};
    uint8_t reply[8];

    TEST_ASSERT_EQUAL_INT(-1, runRequest(18, NULL, 0, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(18, missionId, 2, reply,
                                        sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(19, NULL, 0, reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1, runRequest(19, missionId, 2, reply,
                                        sizeof(reply)));
    TEST_ASSERT_FALSE(loadNonVolatileWaypointList(false));
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
}

/*
 * Without USE_FW_AUTOLAND the resetFwAutolandApproach() call site
 * (fc_msp.c:2826-2837) resolves to the compiled no-op: the mission list is
 * exactly what setWaypoint() stored and no extra point appears.
 */
static void test_set_wp_autoland_hook_is_a_noop(void)
{
    uint8_t payload[21];
    uint8_t reply[64];
    waypoint_t got;

    buildWaypointRecord(payload, 1, NAV_WP_ACTION_WAYPOINT, 100U, 200U, 300U,
                        0U, 0U, 0U, NAV_WP_FLAG_LAST);
    TEST_ASSERT_EQUAL_INT(0, runRequest(0xD1, payload, 21, reply,
                                       sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(1U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(100, got.lat);
    TEST_ASSERT_EQUAL_HEX8(NAV_WP_FLAG_LAST, got.flag);
    TEST_ASSERT_FALSE(waypointHolding());
    TEST_ASSERT_FALSE(waypointGet(2U, &got));
}

void test_sensor_message_is_not_a_command_table_entry(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    memset(reply, 0xAA, sizeof(reply));
    request.version = 2;
    request.cmd = MSP2_SENSOR_AIRSPEED;

    TEST_ASSERT_FALSE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                  &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_NULL(mspFcCommandName(MSP2_SENSOR_AIRSPEED));
}

static void test_osd_set_layout_item_selects_layout(void)
{
    uint8_t request[4];
    uint8_t reply[8];
    uint8_t dump[OSD_ITEM_COUNT * 2];
    uint8_t layout = 1;
    uint16_t pos = (uint16_t)(OSD_POS(3, 4) | OSD_VISIBLE_FLAG);
    int len;

    s_testOsdLayoutsPresent = true;
    request[0] = layout;
    request[1] = OSD_ALTITUDE;
    request[2] = (uint8_t)(pos & 0xFFu);
    request[3] = (uint8_t)(pos >> 8);
    TEST_ASSERT_EQUAL_INT(0, runRequest(0x2013, request, sizeof(request),
                                        reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT16(pos,
                             s_testOsdLayouts.item_pos[layout][OSD_ALTITUDE]);
    TEST_ASSERT_EQUAL_INT(1, s_testOsdSetLayoutCalls);
    TEST_ASSERT_EQUAL_UINT8(layout, s_testActiveOsdLayout);

    len = runRequest(0x2012, &layout, 1, dump, sizeof(dump));
    TEST_ASSERT_EQUAL_INT((int)sizeof(dump), len);
    TEST_ASSERT_EQUAL_UINT16(
        pos, (uint16_t)(dump[OSD_ALTITUDE * 2] |
                        (dump[OSD_ALTITUDE * 2 + 1] << 8)));
}

/*
 * iNav MSP_ACC_CALIBRATION (fc_msp.c:2591-2596): armed returns
 * MSP_RESULT_ERROR, otherwise it calls accStartCalibration() and ACKs without
 * reading the payload.
 */
static void test_acc_calibration_armed_returns_error(void)
{
    const uint8_t one[1] = { 0 };

    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_ACC_CALIBRATION, NULL, 0));
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_ACC_CALIBRATION, one, 1));
    TEST_ASSERT_NOT_EQUAL(CALIB_ACCEL, calibGetState());
}

static void test_acc_calibration_disarmed_acks_without_length_gate(void)
{
    const uint8_t one[1] = { 0 };
    imuSample_t sample = { 0 };

    sample.az = 2048;
    sample.timestampMs = s_nowMs;
    s_armingFlags = 0;
    calibProcess(&sample, NULL);

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_ACC_CALIBRATION, NULL, 0));
    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());

    calibAbort();
    TEST_ASSERT_TRUE(runAccepted(MSP_FC_ACC_CALIBRATION, one, 1));
    TEST_ASSERT_EQUAL(CALIB_ACCEL, calibGetState());
    TEST_ASSERT_EQUAL_HEX8(0x00, calibAccelFaceMask());
}

/*
 * iNav MSP_MAG_CALIBRATION (fc_msp.c:2598-2602): armed returns
 * MSP_RESULT_ERROR, otherwise it sets ENABLE_STATE(CALIBRATE_MAG) and ACKs.
 * The payload is never read, so there is no length gate.
 */
static void test_mag_calibration_armed_returns_error(void)
{
    const uint8_t two[2] = { 120, 0 };

    s_armingFlags = MSP_FC_ARMING_FLAG_ARMED;

    TEST_ASSERT_FALSE(runAccepted(MSP_FC_MAG_CALIBRATION, NULL, 0));
    TEST_ASSERT_FALSE(runAccepted(MSP_FC_MAG_CALIBRATION, two, 2));
    TEST_ASSERT_NOT_EQUAL(CALIB_MAG, calibGetState());
}

static void test_mag_calibration_disarmed_acks_without_length_gate(void)
{
    const uint8_t two[2] = { 120, 0 };
    magRawSample_t sample = { 1000, 2000, 3000, 0 };

    s_armingFlags = 0;

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_MAG_CALIBRATION, NULL, 0));
    TEST_ASSERT_EQUAL(CALIB_MAG, calibGetState());

    s_nowMs += 1000U;
    sample.timestampMs = s_nowMs;
    calibProcess(NULL, &sample);
    TEST_ASSERT_TRUE(calibMagSampleCount() > 0U);

    TEST_ASSERT_TRUE(runAccepted(MSP_FC_MAG_CALIBRATION, two, 2));
    TEST_ASSERT_EQUAL(CALIB_MAG, calibGetState());
    TEST_ASSERT_EQUAL_UINT16(0, calibMagSampleCount());
    for (int axis = 0; axis < 3; ++axis) {
        TEST_ASSERT_EQUAL_INT16(0, calibGetResult()->magZero[axis]);
        TEST_ASSERT_EQUAL_INT16(MAG_CAL_GAIN_UNITY,
                                calibGetResult()->magGain[axis]);
    }
}

static void test_msp_mixer_guard_snapshot_common(void)
{
    const uint8_t rule0[7] = { 0, 1, INPUT_RC_ROLL, 0x64, 0, 1, 0xFF };
    servoMixer_t base = { 4, INPUT_RC_ROLL, 100, 0, -1 };
    servoMixer_t read;
    uint8_t reply[64];

    TEST_ASSERT_TRUE(servoMixerSet(0, &base));
    mixerBootSnapshotCapture();
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    outputConfigMarkBootFrozen();
    s_testArmed = true;

    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP2_INAV_SET_SERVO_MIXER, rule0, sizeof(rule0),
                   reply, sizeof(reply)));
    TEST_ASSERT_TRUE(servoMixerGet(0, &read));
    TEST_ASSERT_EQUAL_UINT8(4, read.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());

    s_testArmed = false;
    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP2_INAV_SET_SERVO_MIXER, rule0, sizeof(rule0),
                   reply, sizeof(reply)));
    TEST_ASSERT_TRUE(servoMixerGet(0, &read));
    TEST_ASSERT_EQUAL_UINT8(1, read.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    TEST_ASSERT_TRUE(mixerActiveServoRuleGet(0, &read));
    TEST_ASSERT_EQUAL_UINT8(4, read.targetChannel);

    mixerBootSnapshotCapture();
    TEST_ASSERT_TRUE(mixerActiveServoRuleGet(0, &read));
    TEST_ASSERT_EQUAL_UINT8(1, read.targetChannel);
    outputConfigTestSetBootFrozen(false);
}

#define MSP_FC_SET_ADVANCED_CONFIG 91
#if defined(CONFIG_TARGET_FC_S3_GY87)
#define TARGET_LED_CLAIM_ARMED_REJECT 0
#define TARGET_ADC_CLAIM_ARMED_REJECT 0
#else
#define TARGET_LED_CLAIM_ARMED_REJECT 1
#define TARGET_ADC_CLAIM_ARMED_REJECT 1
#endif

static void test_param_runtime_guard_dual_view_and_storage_bypass(void)
{
    static const struct {
        const char *name;
        int32_t baseline;
        int32_t armedValue;
        int32_t disarmedValue;
        bool rejectsWhileArmed;
    } mappingParams[] = {
        { "feature_led_strip", 0, 1, 1, TARGET_LED_CLAIM_ARMED_REJECT },
        { "vbat_adc_channel", 0, 1, 1, TARGET_ADC_CLAIM_ARMED_REJECT },
        { "current_adc_channel", 0, 2, 2, TARGET_ADC_CLAIM_ARMED_REJECT },
        { "motor_pwm_protocol", 0, 2, 2, true },
        { "servo_pwm_rate", 50, 330, 330, true },
        { "motor_direction_inverted", 0, 1, 1, true },
    };
    motorMixer_t motor = { 65536, 0, 0, 0 };
    const char *reason = NULL;
    int32_t applied = 0;
    int32_t value = 0;
    bool ok;

    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("vbat_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSet("current_meter_type", 1, NULL));
    TEST_ASSERT_TRUE(paramSetU32Bits(
        "feature_mask", (uint32_t)(featureMask() | FEATURE_VBAT |
                                   FEATURE_CURRENT_METER)));
    TEST_ASSERT_TRUE(paramSet("vbat_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("current_adc_channel", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_pwm_protocol", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("servo_pwm_rate", 50, NULL));
    TEST_ASSERT_TRUE(paramSet("motor_direction_inverted", 0, NULL));
    motorProfile.mixer[0] = motor;
    mixerBootSnapshotCapture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootMotorCount);
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootMotorDirectionInverted);

    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    s_testArmed = true;

    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        reason = NULL;
        applied = 0;
        ok = paramSetChecked(mappingParams[i].name,
                             mappingParams[i].armedValue, &applied, &reason);
        if (mappingParams[i].rejectsWhileArmed) {
            TEST_ASSERT_FALSE(ok);
            TEST_ASSERT_NOT_NULL(reason);
            TEST_ASSERT_EQUAL_STRING(
                "Output mapping changes require disarmed configuration and "
                "reboot",
                reason);
            TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
            TEST_ASSERT_EQUAL_INT32(mappingParams[i].baseline, value);
        } else {
            TEST_ASSERT_TRUE(ok);
            TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
            TEST_ASSERT_EQUAL_INT32(mappingParams[i].armedValue, value);
        }
    }
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootMotorDirectionInverted);

    /* Mapping-neutral values are accepted even while armed. */
    TEST_ASSERT_TRUE(paramSetChecked("motor_pwm_rate", 400, &applied, &reason));
    TEST_ASSERT_TRUE(paramSetChecked("feature_led_strip", 0, &applied,
                                     &reason));
    TEST_ASSERT_TRUE(paramSetChecked("servo_pwm_rate", 50, &applied, &reason));
    TEST_ASSERT_TRUE(paramSetChecked("motor_pwm_protocol", 0, &applied,
                                     &reason));
    TEST_ASSERT_TRUE(paramSetChecked("vbat_adc_channel", 0, &applied, &reason));

    /* Storage restore bypasses the runtime guard even while armed/frozen. */
    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        TEST_ASSERT_TRUE(paramSetFromStorage(mappingParams[i].name,
                                             mappingParams[i].armedValue));
        TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(mappingParams[i].armedValue, value);
        TEST_ASSERT_TRUE(paramSetFromStorage(mappingParams[i].name, 0));
    }
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);

    s_testArmed = false;
    for (size_t i = 0;
         i < sizeof(mappingParams) / sizeof(mappingParams[0]); ++i) {
        TEST_ASSERT_TRUE(paramSet(mappingParams[i].name,
                                  mappingParams[i].disarmedValue, &applied));
        TEST_ASSERT_TRUE(paramGet(mappingParams[i].name, &value));
        TEST_ASSERT_EQUAL_INT32(mappingParams[i].disarmedValue, value);
    }
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootMotorDirectionInverted);

    /* Reboot materializes the config view into the active snapshot. */
    outputConfigTestSetBootFrozen(false);
#if defined(CONFIG_TARGET_FC_S3_GY87)
    TEST_ASSERT_FALSE(outputModelBootResolve());
    TEST_ASSERT_NOT_NULL(strstr(outputModelPlan()->error, "no pin"));
#else
    TEST_ASSERT_TRUE(outputModelBootResolve());
#endif
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(1u, outputModelBootSnapshot()->bootAdcVbatChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootAdcCurrentChannel);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(330u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootMotorDirectionInverted);
    paramSetRuntimeGuard(NULL);
    outputConfigTestSetBootFrozen(false);
}

static void test_msp_mixer_guards_dual_view_and_adv_config_atomic(void)
{
    const uint8_t servoSetFrame[7] = { 0, 5, INPUT_RC_CH5, 0x64, 0, 10, 0xFF };
    const uint8_t servoSetRule[9] = {
        1, 6, INPUT_RC_CH5, 0x64, 0, 20, 0, 0, 0
    };
    const uint8_t selectProfile1[1] = { 1 };
    const uint8_t mixerConfig[9] = {
        1, 0, 1, PLATFORM_MULTIROTOR, 1, 23, 0, 0, MAX_SUPPORTED_SERVOS
    };
    uint8_t motorRule[9] = { 0 };
    const uint8_t stopOff[1] = { 0 };
    const uint8_t stopOn[1] = { 1 };
    const uint8_t advancedMapping[9] = { 1, 1, 1, 2, 0x10, 0x27, 0x4A, 0x01, 0 };
    const uint8_t advancedNeutral[9] = { 1, 1, 1, 0, 0x90, 0x01, 0x32, 0, 0 };
    servoMixer_t baseServo = { 0, INPUT_STABILIZED_ROLL, 100, 0, -1 };
    motorMixer_t baseMotor = { 65536, 0, 0, 0 };
    servoMixer_t readback;
    uint8_t reply[64];
    int32_t value = 0;
    int saveBefore;
    int loadCalls;
    int stateFlagCalls;

    putWireU16(&motorRule[1], 3500);
    putWireU16(&motorRule[3], 2500);
    putWireU16(&motorRule[5], 3000);
    putWireU16(&motorRule[7], 2000);

    TEST_ASSERT_TRUE(servoMixerSet(0, &baseServo));
    TEST_ASSERT_TRUE(motorMixerSet(0, &baseMotor));
    mixerProfiles[0].mixer_config.motorDirectionInverted = 0;
    mixerProfiles[0].mixer_config.motorstopOnLow = 0;
    mixerProfiles[0].mixer_config.platformType = PLATFORM_AIRPLANE;
    mixerBootSnapshotCapture();
    TEST_ASSERT_TRUE(outputModelBootResolve());
    saveBefore = s_saveCallCount;
    loadCalls = s_loadCustomServoMixerCalls;
    stateFlagCalls = s_mixerUpdateStateFlagsCalls;

    outputConfigMarkBootFrozen();
    s_testArmed = true;

    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP2_INAV_SET_SERVO_MIXER, servoSetFrame,
                   sizeof(servoSetFrame), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(0xF2, servoSetRule, sizeof(servoSetRule), reply,
                   sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule, sizeof(motorRule),
                   reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP2_INAV_SELECT_MIXER_PROFILE, selectProfile1,
                   sizeof(selectProfile1), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP2_INAV_SET_MIXER, mixerConfig, sizeof(mixerConfig),
                   reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        settingWriteByName("motorstop_on_low", stopOn, 1, reply,
                           sizeof(reply)));
    TEST_ASSERT_EQUAL_INT(-1,
        runRequest(MSP_FC_SET_ADVANCED_CONFIG, advancedMapping,
                   sizeof(advancedMapping), reply, sizeof(reply)));

    TEST_ASSERT_TRUE(servoMixerGet(0, &readback));
    TEST_ASSERT_EQUAL_UINT8(0, readback.targetChannel);
    TEST_ASSERT_TRUE(servoMixerGet(1, &readback));
    TEST_ASSERT_EQUAL_UINT8(0, readback.targetChannel);
    TEST_ASSERT_EQUAL_INT32(65536, motorProfile.mixer[0].throttle);
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_INT8(0,
                           mixerProfiles[0].mixer_config.motorDirectionInverted);
    TEST_ASSERT_EQUAL_UINT8(0,
                            mixerProfiles[0].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_AIRPLANE,
                            mixerProfiles[0].mixer_config.platformType);
    TEST_ASSERT_EQUAL_INT(saveBefore, s_saveCallCount);
    TEST_ASSERT_EQUAL_INT(loadCalls, s_loadCustomServoMixerCalls);
    TEST_ASSERT_EQUAL_INT(stateFlagCalls, s_mixerUpdateStateFlagsCalls);
    TEST_ASSERT_TRUE(paramGet("motor_pwm_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("motor_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(16000, value);
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);

    /* Mapping-neutral motor rate change is still accepted while armed. */
    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP_FC_SET_ADVANCED_CONFIG, advancedNeutral,
                   sizeof(advancedNeutral), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("motor_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(400, value);
    TEST_ASSERT_TRUE(paramGet("motor_pwm_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);

    s_testArmed = false;

    /* Disarmed writes update the config view only; active stays boot. */
    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP2_INAV_SET_SERVO_MIXER, servoSetFrame,
                   sizeof(servoSetFrame), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(servoMixerGet(0, &readback));
    TEST_ASSERT_EQUAL_UINT8(5, readback.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());
    TEST_ASSERT_TRUE(mixerActiveServoRuleGet(0, &readback));
    TEST_ASSERT_EQUAL_UINT8(0, readback.targetChannel);

    TEST_ASSERT_EQUAL_INT(0,
        runRequest(0xF2, servoSetRule, sizeof(servoSetRule), reply,
                   sizeof(reply)));
    TEST_ASSERT_TRUE(servoMixerGet(1, &readback));
    TEST_ASSERT_EQUAL_UINT8(6, readback.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());

    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP2_COMMON_SET_MOTOR_MIXER, motorRule, sizeof(motorRule),
                   reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT32(98304, motorProfile.mixer[0].throttle);
    TEST_ASSERT_EQUAL_UINT8(1, motorMixerRuleCount());
    TEST_ASSERT_EQUAL_INT32(65536, s_activeMotorRules[0].throttle);

    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP2_INAV_SELECT_MIXER_PROFILE, selectProfile1,
                   sizeof(selectProfile1), reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_INT(saveBefore + 1, s_saveCallCount);
    TEST_ASSERT_EQUAL_UINT8(1, mixerLoadTable());

    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP2_INAV_SET_MIXER, mixerConfig, sizeof(mixerConfig),
                   reply, sizeof(reply)));
    TEST_ASSERT_EQUAL_INT8(1,
                           mixerProfiles[1].mixer_config.motorDirectionInverted);
    TEST_ASSERT_EQUAL_UINT8(1,
                            mixerProfiles[1].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR,
                            mixerProfiles[1].mixer_config.platformType);
    TEST_ASSERT_TRUE(paramGet("motor_direction_inverted", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    TEST_ASSERT_EQUAL_INT(0,
        settingWriteByName("motorstop_on_low", stopOff, 1, reply,
                           sizeof(reply)));
    TEST_ASSERT_EQUAL_UINT8(0,
                            mixerProfiles[1].mixer_config.motorstopOnLow);
    TEST_ASSERT_EQUAL_INT(loadCalls, s_loadCustomServoMixerCalls);
    TEST_ASSERT_EQUAL_INT(stateFlagCalls, s_mixerUpdateStateFlagsCalls);

    TEST_ASSERT_EQUAL_INT(0,
        runRequest(MSP_FC_SET_ADVANCED_CONFIG, advancedMapping,
                   sizeof(advancedMapping), reply, sizeof(reply)));
    TEST_ASSERT_TRUE(paramGet("motor_pwm_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(330, value);
    TEST_ASSERT_EQUAL_UINT8(0, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);

    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT8(2, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_EQUAL_UINT32(330u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
    outputConfigTestSetBootFrozen(false);
}

int main(void)
{
    UNITY_BEGIN();    RUN_TEST(test_sensor_message_is_not_a_command_table_entry);
    RUN_TEST(test_api_version);
    RUN_TEST(test_fc_variant);
    RUN_TEST(test_fc_version);
    RUN_TEST(test_board_info);
    RUN_TEST(test_build_info);
    RUN_TEST(test_name_payload);
    RUN_TEST(test_set_name_then_get_round_trip);
    RUN_TEST(test_set_name_accepts_valid_payload);
    RUN_TEST(test_set_name_rejects_overlong_payload);
    RUN_TEST(test_dataflash_summary_payload);
    RUN_TEST(test_servo_mixer_dump_survives_console_relay);
    RUN_TEST(test_configurator_connect_sequence_answers);
    RUN_TEST(test_configuration_page_chain_answers);
    RUN_TEST(test_sensor_status_payload);
    RUN_TEST(test_sensor_status_gps_no_communication_without_timeouts);
    RUN_TEST(test_sensor_status_gps_unavailable_after_timeouts);
    RUN_TEST(test_sensor_status_gps_feature_off_reports_none);
    RUN_TEST(test_sensor_status_wrong_id_is_error);
    RUN_TEST(test_sensor_status_absent_imu);
    RUN_TEST(test_inav_status_payload);
    RUN_TEST(test_activeboxes_payload);
    RUN_TEST(test_activeboxes_follow_active_set);
    RUN_TEST(test_activeboxes_fixed_wing_bits);
    RUN_TEST(test_periodic_status_poll_answers);
    RUN_TEST(test_status_with_imu);
    RUN_TEST(test_status_without_imu);
    RUN_TEST(test_status_flags);
    RUN_TEST(test_raw_imu_with_snapshot);
    RUN_TEST(test_raw_imu_without_snapshot);
    RUN_TEST(test_t7_raw_imu_mag_physical);
    RUN_TEST(test_t7_raw_imu_mag_rounding);
    RUN_TEST(test_t7_raw_imu_mag_int16_bounds);
    RUN_TEST(test_servo_five_channels);
    RUN_TEST(test_servo_absent_is_all_middle);
    RUN_TEST(test_servo_count_clamped);
    RUN_TEST(test_servo_reply_too_small);
    RUN_TEST(test_rc_sixteen_channels);
    RUN_TEST(test_rc_first_four_are_aert);
    RUN_TEST(test_rc_absent_is_zero);
    RUN_TEST(test_rc_clamps_and_keeps_absent_zero);
    RUN_TEST(test_analog_values);
    RUN_TEST(test_analog_absent_is_zero);
    RUN_TEST(test_analog_vbat_clamped);
    RUN_TEST(test_attitude_zero_when_never_valid);
    RUN_TEST(test_attitude_conversion);
    RUN_TEST(test_attitude_yaw_is_whole_degrees);
    RUN_TEST(test_attitude_keeps_last_when_invalid);
    RUN_TEST(test_uid_default_zero);
    RUN_TEST(test_uid_values_little_endian);
    RUN_TEST(test_motor_absent_is_min_command);
    RUN_TEST(test_motor_reports_configured_output);
    RUN_TEST(test_motor_outputs_padded_to_eight);
    RUN_TEST(test_motor_count_clamped);
    RUN_TEST(test_mixer_reads_three);
    RUN_TEST(test_box_names);
    RUN_TEST(test_box_ids_match_names_order);
    RUN_TEST(test_box_names_include_supported_boxes);
    RUN_TEST(test_box_names_and_ids_consistent);
    RUN_TEST(test_box_names_drop_nav_launch_with_launch_feature);
    RUN_TEST(test_box_ids_shift_after_nav_launch);
    RUN_TEST(test_box_list_drops_servo_autotrim_with_autotrim_feature);
    RUN_TEST(test_box_list_drops_both_gated_boxes);
    RUN_TEST(test_mode_range_rejects_and_hides_an_inactive_box);
    RUN_TEST(test_mode_ranges_default_payload);
    RUN_TEST(test_set_mode_range_writes_slot);
    RUN_TEST(test_set_mode_range_fixed_wing_boxes_round_trip);
    RUN_TEST(test_set_mode_range_rejects_bounds);
    RUN_TEST(test_msp2_pid_payload_is_44_bytes);
    RUN_TEST(test_msp2_pid_item_order);
    RUN_TEST(test_msp2_pid_clamps_gain_above_255);
    RUN_TEST(test_msp2_pid_reply_too_small);
    RUN_TEST(test_msp2_set_pid_write_read_back);
    RUN_TEST(test_msp2_set_pid_rejects_wrong_length);
    RUN_TEST(test_msp2_set_pid_second_write_updates_every_axis);
    RUN_TEST(test_msp2_pid_byte_exact_round_trip_both_banks);
    RUN_TEST(test_msp2_set_pid_persists_through_eeprom_write);
    RUN_TEST(test_unknown_command_writes_nothing);
    RUN_TEST(test_reply_size_zero);
    RUN_TEST(test_attitude_reply_size_two);
    RUN_TEST(test_eeprom_write_calls_hook_once);
    RUN_TEST(test_eeprom_write_failure_returns_false);
    RUN_TEST(test_eeprom_write_ignores_payload);
    RUN_TEST(test_calibration_data_defaults);
    RUN_TEST(test_calibration_data_write_round_trip);
    RUN_TEST(test_t7_calibration_data_write_mag_and_opflow);
    RUN_TEST(test_t7_calibration_data_short_forms_update_zero_preserve_gain);
    RUN_TEST(test_calibration_mag_trim_rejects_invalid_scale_atomically);
    RUN_TEST(test_t7_calibration_data_rejects_invalid_length);
    RUN_TEST(test_t7_set_calibration_data_27_updates_all);
    RUN_TEST(test_t8_calibration_gain_zero_or_negative_rejected);
    RUN_TEST(test_calibration_data_write_rejects_unrepresentable);
    RUN_TEST(test_acc_calibration_armed_returns_error);
    RUN_TEST(test_acc_calibration_disarmed_acks_without_length_gate);
    RUN_TEST(test_mag_calibration_armed_returns_error);
    RUN_TEST(test_mag_calibration_disarmed_acks_without_length_gate);
    RUN_TEST(test_set_reboot_acks_and_requests_reboot);
    RUN_TEST(test_eeprom_write_does_not_request_reboot);
    RUN_TEST(test_command_table_names);
    RUN_TEST(test_no_candidate_or_soft_pwm_msp_commands);
    RUN_TEST(test_feature_config_mask);
    RUN_TEST(test_set_feature_clear_then_set);
    RUN_TEST(test_led_feature_bit_follows_parameter);
    RUN_TEST(test_led_colors_default_palette);
    RUN_TEST(test_led_strip_config_default_is_512_zero_bytes);
    RUN_TEST(test_led_strip_modecolor_default_table);
    RUN_TEST(test_led_strip_config_ex_default_is_640_zero_bytes);
    RUN_TEST(test_led_colors_round_trip);
    RUN_TEST(test_led_colors_set_rejects_other_lengths);
    RUN_TEST(test_led_strip_config_legacy_round_trip);
    RUN_TEST(test_led_strip_config_set_rejects_bad_frame);
    RUN_TEST(test_led_strip_config_ex_round_trip);
    RUN_TEST(test_led_strip_config_ex_set_rejects_malformed);
    RUN_TEST(test_led_strip_modecolor_round_trip);
    RUN_TEST(test_led_strip_modecolor_set_rejects_invalid);
    RUN_TEST(test_led_strip_length_derives_from_config);
    RUN_TEST(test_status_ex_payload);
    RUN_TEST(test_status_ex_reports_average_load);
    RUN_TEST(test_status_ex_disarmed);
    RUN_TEST(test_servo_configurations_payload);
    RUN_TEST(test_servo_configurations_always_sixteen_slots);
    RUN_TEST(test_set_servo_configuration_writes_servo_params);
    RUN_TEST(test_set_servo_configuration_rejects_bad_frames);
    RUN_TEST(test_set_mixer_accepts_fixed_wing_index);
    RUN_TEST(test_set_mixer_ignores_value);
    RUN_TEST(test_msp2_inav_mixer_payload);
    RUN_TEST(test_msp2_inav_mixer_logical_servo_count);
    RUN_TEST(test_inav_servo_mixer_default_payload);
    RUN_TEST(test_inav_servo_mixer_dump_active_profile_first);
    RUN_TEST(test_inav_set_servo_mixer_round_trip);
    RUN_TEST(test_inav_set_servo_mixer_condition_wire_mapping);
    RUN_TEST(test_voltage_meter_config_round_trip);
    RUN_TEST(test_servo_mix_rules_dump_and_set);
    RUN_TEST(test_absent_subsystems_report_zero_blocks);
    RUN_TEST(test_wp_home_reply_is_the_captured_origin);
    RUN_TEST(test_wp_mission_reply_keeps_stored_fields);
    RUN_TEST(test_wp_missing_number_returns_inav_default);
    RUN_TEST(test_set_wp_round_trip);
    RUN_TEST(test_set_wp_while_armed_acks_and_stores);
    RUN_TEST(test_set_wp_rejects_invalid_without_state_change);
    RUN_TEST(test_wp_getinfo_reports_count_and_validity);
    RUN_TEST(test_fw_approach_command_names);
    RUN_TEST(test_fw_approach_configurator_sequence);
    RUN_TEST(test_fw_approach_safehome_slots_round_trip);
    RUN_TEST(test_fw_approach_rejects_bad_length_and_index);
    RUN_TEST(test_mission_save_then_load_round_trip);
    RUN_TEST(test_mission_commands_reject_wrong_payload_length);
    RUN_TEST(test_set_wp_autoland_hook_is_a_noop);
    RUN_TEST(test_inav_set_servo_mixer_rejects_invalid);
    RUN_TEST(test_select_mixer_profile_switches_apply_path);
    RUN_TEST(test_select_mixer_profile_rejects_bad_request);
    RUN_TEST(test_select_mixer_profile_accepts_while_armed);
    RUN_TEST(test_inav_set_mixer_accepts_only_custom_airplane);
    RUN_TEST(test_common_motor_mixer_round_trip);
    RUN_TEST(test_inav_status_reports_average_load);
    RUN_TEST(test_inav_status_profile_byte_is_zero);
    RUN_TEST(test_setting_info_att_kp_rejected);
    RUN_TEST(test_setting_info_q16_rejected);
    RUN_TEST(test_setting_q15_read_write_rejected);
    RUN_TEST(test_setting_info_pwm_min_us);
    RUN_TEST(test_setting_info_u8_value_size);
    RUN_TEST(test_setting_info_applied_defaults);
    RUN_TEST(test_t8_setting_info_maggain_i16);
    RUN_TEST(test_t8_setting_maggain_read_write_i16);
    RUN_TEST(test_t8_setting_magzero_read_write_i16);
    RUN_TEST(test_t8_setting_old_mag_names_are_unknown);
    RUN_TEST(test_setting_read_applied_defaults);
    RUN_TEST(test_setting_write_applied_defaults_range);
    RUN_TEST(test_setting_info_lookup_table);
    RUN_TEST(test_setting_info_rejects_unknown_name);
    RUN_TEST(test_setting_read_by_name);
    RUN_TEST(test_setting_read_u8);
    RUN_TEST(test_setting_read_by_index);
    RUN_TEST(test_setting_read_rejects_bad_request);
    RUN_TEST(test_setting_write);
    RUN_TEST(test_setting_write_rejects_out_of_range);
    RUN_TEST(test_setting_write_lookup_round_trip);
    RUN_TEST(test_setting_pid_type_round_trip);
    RUN_TEST(test_fixed_wing_pid_surface_resolves_by_name);
    RUN_TEST(test_nav_fw_launch_surface_resolves_by_name);
    RUN_TEST(test_setting_airmode_and_rx_min_resolve_and_round_trip);
    RUN_TEST(test_setting_write_rejects_out_of_range_lookup);
    RUN_TEST(test_virtual_settings_info_layout_and_section);
    RUN_TEST(test_virtual_float_round_trip_and_bounds);
    RUN_TEST(test_virtual_settings_profile_isolation);
    RUN_TEST(test_virtual_settings_write_requires_explicit_save);
    RUN_TEST(test_motor_poles_c1_msp_round_trip);
    RUN_TEST(test_report_cell_voltage_c1_msp_round_trip);
    RUN_TEST(test_serial_config_payload);
    RUN_TEST(test_serial_config_write_round_trip);
    RUN_TEST(test_serial_config_write_uart2_msp_115200_with_unset_slots);
    RUN_TEST(test_serial_config_maps_escserial_and_ibus_master);
    RUN_TEST(test_serial_config_round_trips_wire_only_mask);
    RUN_TEST(test_serial_config_write_rejects_invalid_frames);
    RUN_TEST(test_select_setting_profiles);
    RUN_TEST(test_pg_list_all_groups);
    RUN_TEST(test_pg_list_single_group);
    RUN_TEST(test_pg_features_ownership);
    RUN_TEST(test_pg_list_ranges_are_self_contained);
    RUN_TEST(test_pg_registry_covers_every_parameter);
    RUN_TEST(test_t8_pg_compass_owns_raw_mag);
    RUN_TEST(test_pg_registry_enumerates_groups);
    RUN_TEST(test_pg_registry_ids_and_versions);
    RUN_TEST(test_battery_param_groups_are_contiguous);
    RUN_TEST(test_box_names_use_inav_id);
    RUN_TEST(test_command_ids_are_unique);
    RUN_TEST(test_inav_analog_payload);
    RUN_TEST(test_inav_analog_absent_is_zero);
    RUN_TEST(test_inav_air_speed_without_sensor_is_zero);
    RUN_TEST(test_inav_air_speed_after_calibration);
    RUN_TEST(test_inav_air_speed_stale_is_zero);
    RUN_TEST(test_rx_config_payload);
    RUN_TEST(test_set_rx_config_writes_each_field_to_its_parameter);
    RUN_TEST(test_set_rx_config_rejects_invalid_frames);
    RUN_TEST(test_battery_config_legacy_is_unregistered);
    RUN_TEST(test_inav_misc_payload);
    RUN_TEST(test_set_inav_misc_persists_throttle_range);
    RUN_TEST(test_set_inav_misc_rejects_invalid_frames);
    RUN_TEST(test_inav_misc2_payload);
    RUN_TEST(test_inav_battery_config_payload);
    RUN_TEST(test_set_inav_battery_config_persists);
    RUN_TEST(test_set_inav_battery_config_rejects_without_change);
    RUN_TEST(test_select_battery_profile_accepts_indexes);
    RUN_TEST(test_select_battery_profile_projects_active_capacity);
    RUN_TEST(test_arming_config_payload);
    RUN_TEST(test_set_arming_config_validates);
    RUN_TEST(test_board_alignment_payload);
    RUN_TEST(test_sensor_alignment_payload);
    RUN_TEST(test_advanced_config_payload);
    RUN_TEST(test_advanced_config_write_updates_parameters);
    RUN_TEST(test_vtx_config_payload);
    RUN_TEST(test_current_meter_config_payload);
    RUN_TEST(test_current_meter_config_round_trip);
    RUN_TEST(test_set_board_alignment_validates);
    RUN_TEST(test_sensor_config_payload);
    RUN_TEST(test_sensor_config_reads_parameters);
    RUN_TEST(test_set_sensor_config_persists);
    RUN_TEST(test_set_sensor_config_validates);
    RUN_TEST(test_set_sensor_config_rejects_unsupported_ids);
    RUN_TEST(test_channel_map_default_is_aetr);
    RUN_TEST(test_set_channel_map_writes_channel_map);
    RUN_TEST(test_set_channel_map_is_direct_rcmap);
    RUN_TEST(test_set_channel_map_aetr_round_trip);
    RUN_TEST(test_set_channel_map_rejects_out_of_range);
    RUN_TEST(test_set_channel_map_rejects_wrong_length);
    RUN_TEST(test_rssi_config_default);
    RUN_TEST(test_set_rssi_config_persists);
    RUN_TEST(test_failsafe_config_default);
    RUN_TEST(test_set_failsafe_config_round_trip);
    RUN_TEST(test_set_failsafe_config_rejects_without_change);
    RUN_TEST(test_rx_display_group_registered);
    RUN_TEST(test_sensor_params_registered);
    RUN_TEST(test_rate_profile_payload);
    RUN_TEST(test_set_rate_profile_round_trip);
    RUN_TEST(test_set_rate_profile_follows_active_profile);
    RUN_TEST(test_set_rate_profile_clamps_rates);
    RUN_TEST(test_rc_tuning_projects_rate_profile);
    RUN_TEST(test_set_rc_tuning_projects_and_ignores_rc_rate8);
    RUN_TEST(test_output_mapping_golden_default_claims_zero_demand);
    RUN_TEST(test_output_mapping_golden_no_claims_zero_demand);
    RUN_TEST(test_output_mapping_golden_motor_servo_only);
    RUN_TEST(test_output_mapping_golden_duplicate_gap_and_min_offset);
    RUN_TEST(test_output_mapping_golden_shortage_missing_no_entry);
    RUN_TEST(test_output_mapping_golden_led_enabled_disabled);
    RUN_TEST(test_output_mapping_golden_occupied_zero_tail);
    RUN_TEST(test_mixer_page_command_names);
    RUN_TEST(test_mixer_page_timer_output_mode_virtual_timers);
    RUN_TEST(test_mixer_page_timer_output_mode_set_round_trip);
    RUN_TEST(test_mixer_page_output_mapping_ext2_records);
    RUN_TEST(test_inav_servo_config_records);
    RUN_TEST(test_inav_servo_config_set_round_trip);
    RUN_TEST(test_inav_rate_dynamics_round_trip);
    RUN_TEST(test_gps_statistics_payload);
    RUN_TEST(test_gps_svinfo_payload);
    RUN_TEST(test_set_motor_writes_disarmed_slots);
    RUN_TEST(test_reset_current_pid_requests_profile_reset);
    RUN_TEST(test_inav_debug_payload);
    RUN_TEST(test_mixer_page_logic_condition_single);
    RUN_TEST(test_logic_conditions_set_round_trip);
    RUN_TEST(test_logic_conditions_status_is_256_zero_bytes);
    RUN_TEST(test_safehome_payload);
    RUN_TEST(test_set_safehome_round_trip);
    RUN_TEST(test_set_safehome_rejects_bad_size_or_index);
    RUN_TEST(test_set_safehome_clears_fw_approach_slot);
    RUN_TEST(test_altitude_payload);
    RUN_TEST(test_altitude_without_estimate_is_zero);
    RUN_TEST(test_altitude_barometer_value_tracks_ground_relative_altitude);
    RUN_TEST(test_altitude_barometer_absent_is_zero);
    RUN_TEST(test_raw_gps_payload);
    RUN_TEST(test_raw_gps_without_fix_keeps_published_values);
    RUN_TEST(test_set_raw_gps_payload);
    RUN_TEST(test_acceptance_set_raw_gps_preserves_hdop);
    RUN_TEST(test_gps_ublox_command_gates);
    RUN_TEST(test_comp_gps_payload);
    RUN_TEST(test_comp_gps_without_position_is_zero);
    RUN_TEST(test_misc_round_trip_through_parameters);
    RUN_TEST(test_3d_config_round_trip);
    RUN_TEST(test_rc_deadband_publishes_3d_deadband_throttle);
    RUN_TEST(test_misc_set_rejects_inverted_throttle_pair);
    RUN_TEST(test_simulator_enables_hil);
    RUN_TEST(test_simulator_injects_physics);
    RUN_TEST(test_simulator_injects_gps_fix);
    RUN_TEST(test_simulator_gps_course_normalizes_and_invalid_injects);
    RUN_TEST(test_acceptance_hitl_no_fix_leaves_real_driver_untouched);
    RUN_TEST(test_simulator_gps_requires_flag_and_feature);
    RUN_TEST(test_simulator_gps_timeout_bit_is_not_new_data);
    RUN_TEST(test_simulator_truth_used_without_use_imu);
    RUN_TEST(test_simulator_use_imu_skips_truth);
    RUN_TEST(test_simulator_reply_pitch_is_inav_direct);
    RUN_TEST(test_simulator_debug_word_reports_state);
    RUN_TEST(test_simulator_debug_slots_report_autotune);
    RUN_TEST(test_simulator_vbat_reports_analog);
    RUN_TEST(test_simulator_vbat_ignored_without_battery_flag);
    RUN_TEST(test_simulator_airspeed_sets_pitot);
    RUN_TEST(test_simulator_extended_flags_consume_placeholder);
    RUN_TEST(test_simulator_truncated_tail_is_rejected);
    RUN_TEST(test_simulator_version1_disconnect_exits_hil);
    RUN_TEST(test_set_raw_rc_injects_channels);
    RUN_TEST(test_osd_set_layout_item_selects_layout);
    RUN_TEST(test_msp_mixer_guard_snapshot_common);
    RUN_TEST(test_param_runtime_guard_dual_view_and_storage_bypass);
    RUN_TEST(test_msp_mixer_guards_dual_view_and_adv_config_atomic);
    return UNITY_END();
}
