#include "config/output_config_guard.h"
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

static void resetMixerDoubles(void)
{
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
    const servoMixer_t *rules =
        mixerProfiles[systemConfig.current_mixer_profile_index].ServoMixers;
    uint8_t count = 0;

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
    uint8_t count = 0;

    while (count < MAX_SUPPORTED_MOTORS &&
           motorProfile.mixer[count].throttle != 0) {
        ++count;
    }
    return count;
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

void loadCustomServoMixer(void)
{
}

/* The mixer itself is stubbed above; the MSP handlers only need the symbol. */
void mixerUpdateStateFlags(void)
{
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

