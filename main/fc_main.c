/*
 * Minimal FC entry for TARGET_FC_C6_GY87.
 *
 * Brings up the USB Serial/JTAG console (CLI + MSP), polls the GY-87 sensor
 * bus, runs the M4 attitude service and feeds the MSP snapshot hooks. The
 * 10 Hz housekeeping slot also runs the N5 navigation FSM; its setpoint is
 * dispatched by the 100 Hz control slot when the NAV flight mode is selected.
 *
 * Flight mode comes from the RC mode activation table (fc/rc_modes).  The
 * project priority is kill switch > NAV (RTH > WP > POSHOLD > ALTHOLD) >
 * ANGLE/HORIZON > MANUAL.  A NAV box only reaches OUTPUT_MODE_NAV while N5
 * produces a valid setpoint (fresh fix and attitude); otherwise it falls back
 * to STAB when ANGLE/HORIZON is active and to MANUAL otherwise.
 */

#include "attitude/attitude.h"
#include "beep/feature_config.h"
#include "bridge/fc_bridge.h"
#include "bridge/ibus_telemetry.h"
#include "bridge/msp_to_crsf.h"
#include "cli/console.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "config/feature_map.h"
#include "config/port_config.h"
#include "control/control.h"
#include "control/mixer.h"
#include "control/pid_autotune.h"
#include "control/servo_autotrim.h"
#include "config/storage.h"
#include "fc/hil.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc_log.h"
#include "hal_boot_record.h"
#include "hal_console.h"
#include "hal_i2c.h"
#include "led/led_config.h"
#include "led/led_strip.h"
#include "led/led_effect.h"
#include "led/status_led.h"
#include "nav/alt_estimator.h"
#include "nav/alt_hold.h"
#include "nav/fw_altitude.h"
#include "nav/fw_emergency.h"
#include "nav/fw_launch.h"
#include "nav/fw_throttle.h"
#include "nav/gnss_uart.h"
#include "nav/nav.h"
#include "nav/gnss_solution.h"
#include "nav/nmea.h"
#include "nav/position.h"
#include "nav/ubx_cfg.h"
#include "nav/wind_estimator.h"
#include "platform.h"
#include "protocol/msp/msp_fc.h"
#include "osd/osd.h"
#include "protocol/ibus/ibus_esc.h"
#include "protocol/ibus/ibus_master_service.h"
#include "protocol/ibus/ibus_telemetry_port.h"
#include "protocol/msp/msp_serial.h"
#include "protocol/msp/msp_sensor.h"
#include "protocol/sbus/sbus_output.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "pwm/pwm_output.h"
#include "pwm/servo_protocol.h"
#include "rc/failsafe.h"
#include "rc/rc_output.h"
#include "rc/stick_commands.h"
#include "rx/rx.h"
#include "sched/scheduler.h"
#include "sensors/adc.h"
#include "sensors/battery.h"

#ifdef CONFIG_BT_ENABLED
#include "config/pg.h"
#include "hal_ble.h"
#endif

/* Host/SIL fixtures that only exercise fcMain() omit the ADC driver. */
extern bool adcInit(void) __attribute__((weak));
extern uint16_t legacyMaxThrottleUs(void) __attribute__((weak));
extern uint16_t fwThrottleCruiseThrUs(void) __attribute__((weak));
void osdStatsUpdate(uint32_t dtUs) __attribute__((weak));
void osdStatsUpdate(uint32_t dtUs)
{
    (void)dtUs;
}
#include "sensors/barometer.h"
#include "sensors/rangefinder.h"
#include "sensors/calibration.h"
#include "sensors/driver_registry.h"
#include "sensors/esc_sensor.h"
#include "sensors/sensor_bus.h"
#include "target_config.h"
#include "telemetry/crsf_telem.h"
#include "telemetry/jeti_telem.h"
#include "uart/serial_port.h"
#include "uart/uart_manager.h"

#if defined(TARGET_FC_APP)

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * Host SIL seam (test/sil). SIL_HOST is never defined by a firmware build.
 * The hooks only observe or configure scenario inputs; they do not change the
 * loop order or any production decision.
 */
#if defined(SIL_HOST)
void silHostConfigure(void);
void silHostHousekeeping(void);
void silHostGnssFix(gnssFix_t *fix);
void silHostTelemetry(uint32_t nowMs, const rcChannels_t *rc,
                      const attitudeSnapshot_t *attitude,
                      const controlSetpoint_t *navSetpoint, bool navValid,
                      outputMode_t mode, navState_t navState,
                      bool failsafeActive,
                      const altitudeHold_t *altHold);
#endif
/*
 * 250 Hz is the IMU sampling rate on this board.  The GY-87 IMU is I2C-only, so
 * one 14-byte burst costs ~360 us of bus time; at 500 Hz that alone was a fifth
 * of the frame budget.  A fixed-wing attitude loop does not need more.
 */
#define FC_IMU_HZ          250U
/* Slow sensor services: the barometer start due is 100 ms and the magnetometer
 * slot is 20 ms, so 50 Hz still services every mag period with margin. */
#define FC_SENSOR_SLOW_HZ  50U
/*
 * Control rate is the `looptime` parameter (iNav PG_GYRO_CONFIG.looptime,
 * microseconds per PID step); 5000 us = 200 Hz is the default.  The only
 * bound is the scheduler's structural 1 kHz ceiling (SCHEDULER_MAX_HZ); a
 * faster step is the user's choice and shows up in the `tasks` late-tick
 * count, as it does in iNav.
 */
#define FC_CONTROL_DEFAULT_PERIOD_US 5000U
#define FC_CONTROL_MIN_PERIOD_US     (1000000U / SCHEDULER_MAX_HZ)
/*
 * iNav runs updateWaypointsAndNavigationMode() and the navigation FSM inside
 * taskMainPidLoop (fc_core.c:930-940), i.e. at the PID rate, not at the GNSS
 * parse rate.  The navigation/altitude/landing block therefore gets its own
 * slot at the control rate and is registered ahead of `control`.
 */
#define FC_NAV_HZ          100U
/* GNSS parsing stays at the 9600-baud sentence rate; navigation no longer
 * lives here. */
#define FC_HOUSEKEEPING_HZ 10U
#define FC_TELEMETRY_HZ    100U
#define FC_IBUS_SERVICE_HZ 1000U
#define FC_JETI_SERVICE_HZ 500U
/* iNav TASK_SERIAL: 100 Hz, LOW priority (fc_tasks.c:488-493). */
#define FC_SERIAL_HZ       100U

/* Control-law period, derived from `looptime` at boot by fcControlRateBind().
 * iNav initialises the servo filter with the nominal looptime
 * (flight/servos.c:122,229-234); the control law uses the same period so tick
 * jitter cannot change the gains or recompute filters. */
/* Boot-record NVS write period.  One write per minute keeps NVS wear low. */
#define FC_BOOT_RECORD_INTERVAL_S 60U
/* Servo autotrim keeps its own 500 ms update cadence
 * (SERVO_AUTOTRIM_UPDATE_INTERVAL_MS, control/servo_autotrim.c:68), so a 10 Hz
 * service polls it five times per own step; the discrete path accumulates the
 * 100 ms dtMs and the PT1 filter uses the same dtMs. */
#define FC_SERVO_TRIM_HZ   10U
/* iNav fc_tasks.c:644-649 schedules the battery task at 50 Hz. */
#define FC_BATTERY_HZ      50U
/* iNav fc_tasks.c:580-586, TASK_RANGEFINDER desiredPeriod 70 ms. */
#define FC_RANGEFINDER_TASK_PERIOD_MS 70U
#define FC_ATTITUDE_HZ     250U /* matches the I2C sample rate */ /* iNav TASK_TELEMETRY checks at 500 Hz; 100 Hz is
                                 * enough for the 33 ms slot spacing */

/*
 * Delay between a console save/defaults/EEPROM-write and the reboot. The
 * reply is written inside consoleProcess() through the bounded-blocking USB
 * Serial/JTAG path, so the frame is fully queued when this slot runs; the
 * delay keeps the last bytes on the wire before esp_restart().
 */
#define FC_RESET_DELAY_MS 300U

static bool s_resetSeen;
static uint32_t s_resetSeenMs;
static bool s_uartReady;
#define FC_GNSS_CHUNK_SIZE 64U

#define FC_BANNER_SIZE       256
/* Same identity fields as the CLI `version` command (P2_FW_NAME/version). */
#define FC_BANNER_FW_NAME    "INAV"
#define FC_BANNER_FW_VERSION "8.0.0"

#define FC_CLIMB_TO_PITCH_Q16  ((q16_t)3277)
#define FC_ALT_PITCH_LIMIT_Q16 ((q16_t)(15L << 16))

static imuSample_t s_imu;
static imuSample_t s_imuRaw;
static bool s_imuValid;
static bool s_imuHaveLast;
static bool s_imuNew;
static calibState_t s_lastCalibState;
static uint32_t s_imuLastMs;
static uint32_t s_controlLastUs;
static bool s_controlHaveLastUs;
static uint32_t s_controlLateTicks;
static uint32_t s_controlPeriodUs = FC_CONTROL_DEFAULT_PERIOD_US;
static uint32_t s_controlHz = 1000000U / FC_CONTROL_DEFAULT_PERIOD_US;
static bool servoProtocolNeedsSbus(void);
static uint32_t s_batteryLastUs;
static bool s_batteryHaveLastUs;
static controlSetpoint_t s_navSetpoint;
static bool s_navOutputValid;
static altitudeHold_t s_altHold;
static uint32_t s_rangefinderNextMs;
static bool s_rxIbusSlotRegistered;
static bool s_rxJetiSlotRegistered;
static bool s_rxJetiProviderActive;
static bool s_ibusMasterSlotRegistered;
static fwLandingDetector_t s_landingDetector;
static fwLaunch_t s_launch;
static bool s_launchActive;
static bool s_launchControlling;
static q16_t s_altThrottle;
#if !defined(SIL_HOST)
static uint32_t s_bootRecordLastS;
#endif

static q16_t fcClimbToPitch(q16_t climbQ16)
{
    /*
     * iNav navigation_fixedwing.c:627-630 maps a positive-climb altitude
     * adjustment to a negative rcCommand pitch (nose-down positive).  The
     * altitude controller keeps positive-climb units, so the sign is inverted
     * only at this pitch boundary.
     */
    int64_t pitch = -(((int64_t)climbQ16 * FC_CLIMB_TO_PITCH_Q16) / Q16_ONE);

    if (pitch > FC_ALT_PITCH_LIMIT_Q16) {
        return FC_ALT_PITCH_LIMIT_Q16;
    }
    if (pitch < -FC_ALT_PITCH_LIMIT_Q16) {
        return -FC_ALT_PITCH_LIMIT_Q16;
    }
    return (q16_t)pitch;
}

static q15_t fcThrottleToQ15(q16_t throttle)
{
    if (throttle <= 0) {
        return 0;
    }
    if (throttle >= Q16_ONE) {
        return (q15_t)(Q15_ONE - 1);
    }
    return (q15_t)(throttle >> 1);
}

static q15_t fcUsToQ15(uint16_t pulseUs)
{
    int32_t value = (int32_t)pulseUs - 1000;

    if (value <= 0) {
        return 0;
    }
    if (value >= 1000) {
        return (q15_t)(Q15_ONE - 1);
    }
    return (q15_t)(value * Q15_ONE / 1000);
}

static void fcStatusLedInit(void)
{
    int32_t value = 0;

    if (paramGet("led_enable", &value)) {
        statusLedSetEnabled(value != 0);
    }
    if (paramGet("led_brightness", &value)) {
        if (value < 0) {
            value = 0;
        } else if (value > UINT8_MAX) {
            value = UINT8_MAX;
        }
        statusLedSetBrightness((uint8_t)value);
    }
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    if (!statusLedApplyCandidateFeature()) {
        FC_LOG_ERROR("Status LED init failed\n");
        return;
    }
#else
#if defined(TARGET_STATUS_LED_GPIO)
    if (!statusLedInit(TARGET_STATUS_LED_GPIO)) {
#else
    if (!statusLedInit(-1)) {
#endif
        FC_LOG_ERROR("Status LED init failed\n");
        return;
    }
#endif
    statusLedSetState(STATUS_LED_BOOT);
    statusLedTick(platformMillis());
}

static void fcStatusLedService(calibState_t calib, bool failsafeActive)
{
    statusLedState_t state;

    if (calib == CALIB_GYRO || calib == CALIB_ACCEL || calib == CALIB_MAG) {
        state = STATUS_LED_CALIBRATING;
    } else if (failsafeActive) {
        state = STATUS_LED_FAILSAFE;
    } else if (rcOutputIsArmed()) {
        state = STATUS_LED_ARMED;
    } else {
        state = STATUS_LED_DISARMED;
    }
    statusLedSetState(state);
}

bool mspFcSnapshotImu(imuSample_t *out)
{
    /* iNav MSP_RAW_IMU reports the calibrated, aligned accADCf/gyroADCf
     * (fc_msp.c:480-495), i.e. the same prepared vector attitude integrated. */
    return attitudeGetPreparedImu(out);
}

bool mspFcSnapshotMag(magSample_t *out)
{
    /* MSP_RAW_IMU publishes physical Q15 gauss; HIL injects normalized MAG and
     * the wire fields stay zero (mspFcSnapshotMag returns false). */
    if (hilIsActive()) {
        return false;
    }
    return sensorBusGetMagPhysical(out);
}

bool mspFcSnapshotAnalog(mspFcAnalog_t *out)
{
    uint8_t vbat;

    /* iNav fc_msp.c:670 publishes getBatteryVoltage() / 10 for MSP_ANALOG, so
     * the reply carries the filtered model instead of a raw sample.  The HIL
     * gate from iNav battery.c:300-303 stays first: while the simulator
     * supplies a battery the deci-volt value is the injected one and the
     * physical source is not consulted. */
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (hilIsActive() &&
        (hilGetSimulatorFlags() & HIL_FLAG_SIMULATE_BATTERY) != 0 &&
        hilGetVbat(&vbat)) {
        out->vbatDeciVolt = vbat;
        return true;
    }
    out->vbatDeciVolt = (uint16_t)(getBatteryVoltage() / 10u);
    if (isAmperageConfigured()) {
        int16_t amps = getAmperage();

        out->ampsCentiAmp = amps > 0 ? (uint16_t)amps : 0u;
        out->mahDrawn = getMAhDrawn() > (int32_t)UINT16_MAX
                            ? UINT16_MAX
                            : (uint16_t)getMAhDrawn();
    }
    return true;
}

bool mspFcSnapshotAttitude(int32_t *rollCdeg, int32_t *pitchCdeg,
                           int32_t *yawCdeg, bool *valid)
{
    attitudeSnapshot_t snap;

    if (!attitudeGetSnapshot(&snap) || !snap.valid) {
        if (valid) {
            *valid = false;
        }
        return false;
    }
    if (rollCdeg) {
        *rollCdeg = snap.rollCentideg;
    }
    if (pitchCdeg) {
        *pitchCdeg = snap.pitchCentideg;
    }
    if (yawCdeg) {
        *yawCdeg = snap.yawCentideg;
    }
    if (valid) {
        *valid = true;
    }
    return true;
}

uint8_t mspFcSnapshotRc(uint16_t *us, uint8_t *rssi)
{
    const rcChannels_t *rc;
    uint8_t count;

    if (us == NULL) {
        return 0;
    }
    memset(us, 0, MSP_FC_RC_CHANNELS * sizeof(uint16_t));
    if (rssi != NULL) {
        *rssi = 0;
    }
    rc = fcBridgeGetChannels();
    if (rc == NULL) {
        return 0;
    }
    count = rc->count > MSP_FC_RC_CHANNELS ? MSP_FC_RC_CHANNELS : rc->count;
    for (uint8_t i = 0; i < count; i++) {
        us[i] = rc->channel[i].data;
    }
    if (rssi != NULL) {
        *rssi = rc->linkQuality;
    }
    return count;
}

uint8_t mspFcSnapshotServo(uint16_t *pulseUs)
{
    return mixerGetServoOutputs(pulseUs, MSP_FC_MAX_SERVO_CHANNELS);
}

/*
 * MSP_MOTOR reports the cached control-pass outputs, padding every motor the
 * target does not drive with 0, matching iNav's unwritten motor[] slots.  The
 * wire stays MSP_FC_MOTOR_COUNT (8); MSP2_INAV_MIXER advertises
 * MAX_SUPPORTED_MOTORS.
 */
uint8_t mspFcSnapshotMotors(uint16_t *pulseUs)
{
    uint8_t count;

    if (pulseUs == NULL) {
        return 0;
    }
    count = mixerGetMotorOutputs(pulseUs, MSP_FC_MOTOR_COUNT);
    for (uint8_t i = count; i < MSP_FC_MOTOR_COUNT; i++) {
        pulseUs[i] = 0;
    }
    return MSP_FC_MOTOR_COUNT;
}

uint32_t mspFcSnapshotStatusFlags(void)
{
    /* iNav MSP_STATUS/STATUS_EX bytes 6..9 are packBoxModeFlags()
     * (fc/fc_msp.c:435-443), i.e. the active-list bit positions. */
    return rcModesPackBoxModeFlags();
}

static const char *sensorHardwareParamName(sensorClass_t sensorClass)
{
    switch (sensorClass) {
    case SENSOR_CLASS_ACCGYRO:
        return "acc_hardware";
    case SENSOR_CLASS_BARO:
        return "baro_hardware";
    case SENSOR_CLASS_COMPASS:
        return "mag_hardware";
    default:
        return NULL;
    }
}

static bool sensorHardwareConfigured(sensorClass_t sensorClass)
{
    const char *name = sensorHardwareParamName(sensorClass);
    int32_t value = 0;

    return name != NULL && paramGet(name, &value) && value != 0;
}

/* gnssSolutionSetRestart() takes a void callback; gnssUbxStart() reports a
   result the restart path does not consume. */
static void fcGnssUbxRestart(void)
{
    (void)gnssUbxStart();
}

static gpsProvider_e fcGpsProvider(void)
{
    gpsConfigEnsureBound();
    return (gpsProvider_e)gpsConfig.provider;
}

/*
 * iNav hardwareSensorStatus_e (sensors/diagnostics.h:11-15):
 *   0 none, 1 ok, 2 selected but not detected, 3 detected but unhealthy.
 * The Configurator renders >1 as the red error icon.  A hardware id of NONE
 * must therefore stay 0 even when no device was detected, while AUTO or a
 * concrete id that did not detect is 2.
 */
static uint8_t mspFcProbeStatusCode(sensorClass_t sensorClass)
{
    sensorProbeStatus_t probe;

    if (!sensorBusProbeStatus(sensorClass, &probe, NULL, NULL, NULL, NULL)) {
        return 0;
    }
    switch (probe) {
    case SENSOR_PROBE_OK:
        return 1;
    case SENSOR_PROBE_WRONG_ID:
    case SENSOR_PROBE_INIT_FAILED:
        return 2;
    case SENSOR_PROBE_ABSENT:
    default:
        return sensorHardwareConfigured(sensorClass) ? 2 : 0;
    }
}

static bool mspFcAnyWrongId(void)
{
    for (int sensorClass = 0; sensorClass < (int)SENSOR_CLASS_COUNT;
         sensorClass++) {
        sensorProbeStatus_t probe;

        if (sensorHardwareConfigured((sensorClass_t)sensorClass) &&
            sensorBusProbeStatus((sensorClass_t)sensorClass, &probe, NULL,
                                 NULL, NULL, NULL) &&
            probe == SENSOR_PROBE_WRONG_ID) {
            return true;
        }
    }
    return false;
}

static uint8_t mspFcPitotStatusCode(void)
{
#if defined(SIL_HOST)
    return 0;
#else
    int32_t hardware = 0;

    if (!paramGet("pitot_hardware", &hardware) || hardware == 0) {
        return 0;
    }
    return mspSensorGetFrameCount() > 0 ? 1 : 2;
#endif
}

bool mspFcSnapshotSensorHealth(mspFcSensorHealth_t *out)
{
    if (out == NULL) {
        return false;
    }
    out->gyro = mspFcProbeStatusCode(SENSOR_CLASS_ACCGYRO);
    /* The parts on this bus read accel and gyro in one burst. */
    out->acc = out->gyro;
    out->mag = mspFcProbeStatusCode(SENSOR_CLASS_COMPASS);
    out->baro = mspFcProbeStatusCode(SENSOR_CLASS_BARO);
    out->pitot = mspFcPitotStatusCode();
    out->imuHealthy = out->gyro == 1 ||
                       !sensorHardwareConfigured(SENSOR_CLASS_ACCGYRO);
    out->wrongIdPresent = mspFcAnyWrongId();
    return true;
}

static bool mspFcTaskIntervalUs(const char *name, uint16_t *outUs)
{
    uint32_t count = schedulerTaskCount();

    for (uint32_t i = 0; i < count; i++) {
        schedulerTaskInfo_t info;
        uint32_t us;

        if (!schedulerGetTaskInfo(i, &info) || info.name == NULL ||
            strcmp(info.name, name) != 0) {
            continue;
        }
        us = info.lastIntervalUs;
        if (us == 0 && info.hz > 0) {
            us = 1000000u / info.hz;
        }
        *outUs = us > UINT16_MAX ? UINT16_MAX : (uint16_t)us;
        return true;
    }
    return false;
}

uint16_t mspFcSnapshotCycleTimeUs(void)
{
    uint16_t us = 0;

    if (mspFcTaskIntervalUs("control+console", &us)) {
        return us;
    }
    if (mspFcTaskIntervalUs("imu", &us)) {
        return us;
    }
    return 0;
}

uint32_t mspFcSnapshotActiveBoxes(void)
{
    /* Bit i is the box at index i of the MSP_BOXIDS reply (iNav
     * packBoxModeFlags(), fc/fc_msp_box.c:467-476); the reply now walks the
     * runtime active list, so the mask is built in the same order. */
    return rcModesPackBoxModeFlags();
}

uint32_t mspFcSnapshotArmingFlags(void)
{
    /*
     * O3 owns the disable mask (iNav fc_core.c:208-300 keeps the decision and
     * the reported reasons in one flag word), so MSP_STATUS cannot disagree
     * with the ARM evaluation.
     */
    return (rcOutputIsArmed() ? MSP_FC_ARMING_FLAG_ARMED : 0u) |
           rcOutputArmingDisableFlags();
}

bool mspFcSaveConfig(void)
{
    /* The Configurator can save twice inside one debounce window; the second
     * ACK must not lie, so the MSP save bypasses the debounce.  Periodic and
     * disarm saves keep it. */
    return storageSaveForce();
}

bool mspFcStorePidBank(const pidBank_t *bank)
{
    if (!controlStorePidProfile(bank)) {
        return false;
    }
    controlLoadPidProfile();
    return true;
}

bool mspFcSnapshotPidBank(pidBank_t *bank)
{
    return controlSnapshotPidProfile(bank);
}

static bool imuPoll(void)
{
    imuSample_t sample;

    if (!sensorBusGetImu(&sample)) {
        return false;
    }
    if (s_imuHaveLast && sample.timestampMs == s_imuLastMs) {
        return false;
    }
    s_imuRaw = sample;
    s_imu = sample;
    calibApplyImu(calibGetResult(), &s_imu);
    s_imuNew = true;
    s_imuValid = true;
    s_imuHaveLast = true;
    s_imuLastMs = sample.timestampMs;
    return true;
}

static void fcApplyCalibration(void)
{
    q16_t gyroBias[3];
    q16_t accelOffset[3];
    q15_t accelScale[3];

    if (calibFillAttitude(calibGetResult(), gyroBias, accelOffset, accelScale)) {
        attitudeApplyCalibration(gyroBias, accelOffset, accelScale);
    }
}

/*
 * IMU slot (FC_IMU_HZ).  Only the IMU read and the attitude update need this
 * rate; the MSP airspeed poll and the bridge pump are not sensor work and were
 * moved to controlSlot() so the I2C wait is not multiplied by the sensor rate.
 * The barometer and magnetometer services live in sensorSlowSlot().
 */
static FC_HOT_CODE void imuSlot(void *arg)
{
    (void)arg;
    sensorBusProcessImu();
    (void)imuPoll();
    attitudeUpdate();
}

/*
 * Slow-sensor slot (FC_SENSOR_SLOW_HZ).  The barometer and magnetometer keep
 * their own internal due times; this task only decides how often the state
 * machines are polled.
 */
static void sensorSlowSlot(void *arg)
{
    (void)arg;
    sensorBusProcessSlow();
}

/*
 * Attitude integration is pure math on the last published sample
 * (attitudeUpdate() returns early when the timestamp did not change), so it can
 * run above the I2C rate without adding bus traffic
 * (docs/archive/fc/sensor-sampling-loop-decoupling.md section 5.3).
 */

/*
 * led_config.c reaches the WS2812 driver through weak hooks so host fixtures
 * can omit it.  A weak reference does not pull a static-library member into the
 * link, which left every hook NULL in the firmware; this strong reference does.
 */
static const struct {
    bool (*init)(uint8_t, uint16_t);
    uint16_t (*length)(void);
    bool (*write)(void);
    bool (*ready)(void);
} s_ledStripHooks __attribute__((used)) = {
    ledStripInit, ledStripLength, ledStripWrite, ledStripReady,
};

/*
 * rcModesDeriveOutputMode() gates NAV on a valid navigation solution: a GNSS
 * fix plus a usable position estimate.  It must not be fed the navigation
 * *output* validity, because that output only becomes valid after NAV mode is
 * already selected.
 */
static bool fcNavSolutionValid(void)
{
    gnssFix_t fix;
    const position_t *pos;

    if (!gnssGetFix(&fix) || !fix.valid) {
        return false;
    }
    pos = positionGet();
    return pos != NULL && pos->valid;
}

static void fcApplyModeSwitch(bool navValid)
{
    outputMode_t mode;
    boxId_e navBox;

    if (failsafeShouldApplyControlInput()) {
        if (failsafeBypassNavigation()) {
            controlSetMode(OUTPUT_MODE_MANUAL);
            return;
        }
        if (failsafeRequiresAngleMode()) {
            if (failsafePhase() == FAILSAFE_RETURN_TO_HOME ||
                failsafePhase() == FAILSAFE_LANDING) {
                /*
                 * The service already called navActivateForcedRth() or
                 * navActivateForcedEmergLanding(); navigation owns the
                 * trajectory and the control service uses s_navSetpoint when
                 * it is fresh.
                 */
                controlSetMode(OUTPUT_MODE_NAV);
            } else {
                controlSetMode(OUTPUT_MODE_STAB);
            }
            return;
        }
        /* FAILSAFE_PROCEDURE_NONE holds the last pilot command. */
        return;
    }

    /*
     * Fixed-wing launch supplies s_navSetpoint itself, so it needs the NAV
     * control path even when no GNSS position solution exists.  Selecting
     * NAV_MANUAL clears any stale RTH/WP state owned by an earlier mode.
     */
    if (s_launchActive || s_launchControlling) {
        (void)navSetMode(NAV_MANUAL);
        controlSetMode(OUTPUT_MODE_NAV);
        return;
    }

    mode = rcModesDeriveOutputMode(navValid);
    navBox = rcModesSelectedNavBox();

    if (mode == OUTPUT_MODE_NAV) {
        if (navBox == BOXNAVRTH) {
            (void)navSetMode(NAV_RTH);
        } else if (navBox == BOXNAVWP) {
            (void)navSetMode(NAV_WP);
        } else if (navBox == BOXNAVPOSHOLD || navBox == BOXNAVALTHOLD) {
            (void)navSetMode(NAV_LOITER);
        } else {
            (void)navSetMode(NAV_MANUAL);
        }
    } else {
        (void)navSetMode(NAV_MANUAL);
    }
    controlSetMode(mode);
}

/*
 * Motor pass of the control slot.  Motor i drives the i-th slot whose domain
 * is OUTPUT_DOMAIN_MOTOR, in slot-table order.  mmixApply() computes all
 * MAX_SUPPORTED_MOTORS entries; only the slots present on this target are
 * written.  The disarmed override runs after mmixApply and also clears the
 * table on the armed branch.
 */
static void controlMotorOutputs(bool failsafeActive)
{
    static bool s_motorSlotCountLogged;

    if (!rcOutputOutputsReady()) {
        mixerSetMotorOutputs(NULL, 0);
        return;
    }
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    uint8_t motorChannels[MAX_SUPPORTED_MOTORS];
    uint16_t motorUs[MAX_SUPPORTED_MOTORS];
    uint8_t motorCount = 0;
    const outputCandidatePlan_t *plan = outputModelPlan();

    if (plan != NULL) {
        for (uint8_t i = 0;
             i < plan->activeCount && motorCount < MAX_SUPPORTED_MOTORS; ++i) {
            if (plan->outputs[i].domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR) {
                motorChannels[motorCount++] = plan->outputs[i].hardwareChannel;
            }
        }
    }
    if (motorCount < MAX_SUPPORTED_MOTORS && !s_motorSlotCountLogged) {
        s_motorSlotCountLogged = true;
        fcLogPrintf("mixer: %u motor output(s), %u entry(ies) not written\n",
                    (unsigned)motorCount,
                    (unsigned)(MAX_SUPPORTED_MOTORS - motorCount));
    }
    if (motorCount == 0) {
        mixerSetMotorOutputs(NULL, 0);
        return;
    }

    mmixApply(failsafeActive, motorUs, MAX_SUPPORTED_MOTORS);
    mixerApplyDisarmedOverride(rcOutputIsArmed(), motorUs, motorCount);
    for (uint8_t i = 0; i < motorCount; ++i) {
        pwmOutputSetChannelUs(motorChannels[i], motorUs[i]);
    }
    mixerSetMotorOutputs(motorUs, motorCount);
#else
    uint8_t motorSlots[MAX_SUPPORTED_MOTORS];
    uint16_t motorUs[MAX_SUPPORTED_MOTORS];
    uint8_t motorCount = 0;
    uint8_t slotCount = outputSlotCount();

    for (uint8_t slot = 0;
         slot < slotCount && motorCount < MAX_SUPPORTED_MOTORS; ++slot) {
        if (outputSlotDomain(slot) == OUTPUT_DOMAIN_MOTOR) {
            motorSlots[motorCount++] = slot;
        }
    }
    if (motorCount < MAX_SUPPORTED_MOTORS && !s_motorSlotCountLogged) {
        s_motorSlotCountLogged = true;
        fcLogPrintf("mixer: %u motor slot(s), %u entry(ies) not written\n",
                    (unsigned)motorCount,
                    (unsigned)(MAX_SUPPORTED_MOTORS - motorCount));
    }
    if (motorCount == 0) {
        mixerSetMotorOutputs(NULL, 0);
        return;
    }

    mmixApply(failsafeActive, motorUs, MAX_SUPPORTED_MOTORS);
    mixerApplyDisarmedOverride(rcOutputIsArmed(), motorUs, motorCount);
    for (uint8_t i = 0; i < motorCount; ++i) {
        pwmOutputSetSlotUs(motorSlots[i], motorUs[i]);
    }
    mixerSetMotorOutputs(motorUs, motorCount);
#endif
}

/*
 * iNav flight/imu.c:886-889: cosTilt = 1 - 2*q1^2 - 2*q2^2, where iNav q1/q2
 * are the x/y quaternion components (attitudeSnapshot_t.q).  Q30 input and
 * q16 output, no float.
 */
static q16_t calculateCosTiltAngle_q16(void)
{
    attitudeSnapshot_t attitude;
    int64_t cosQ30;

    if (!attitudeGetSnapshot(&attitude) || !attitude.valid) {
        return (q16_t)65536;
    }

    cosQ30 = (1LL << 30)
             - 2 * ((((int64_t)attitude.q.x * attitude.q.x) >> 30))
             - 2 * ((((int64_t)attitude.q.y * attitude.q.y) >> 30));
    return (q16_t)((cosQ30 * 65536) >> 30);
}

static FC_HOT_CODE void controlSlot(void *arg)
{
    const rcChannels_t *rc;
    attitudeSnapshot_t attitude;
    const attitudeSnapshot_t *attitudePtr = NULL;
    uint32_t nowMs;
    uint32_t nowUs;
    uint32_t dtUs;

    (void)arg;
    /*
     * iNav runs TASK_RX every scheduler cycle (fc_tasks.c:528-534 ->
     * fc_core.c:1017-1021 -> processRx), independent of any serial port.  The
     * receiver snapshot therefore has to be pumped here as well: a HIL
     * session publishes its RC frame through rx/rx.c:611-624, which is
     * unreachable if rxProcess() only runs from a configured SERIAL_RX
     * bridge endpoint.
     */
    rxProcess();
    fcBridgeProcess();
    {
        magRawSample_t magRaw;
        const magRawSample_t *magPtr =
            sensorBusGetMagRaw(&magRaw) ? &magRaw : NULL;

        if (hilIsActive()) {
            /* The simulator supplies calibrated body-frame samples, so
             * running the board calibration on them would learn a bias from
             * simulated motion and then feed it back into the attitude loop. */
            s_imuNew = false;
        } else if (s_imuNew) {
            calibState_t state;

            s_imuNew = false;
            calibProcess(&s_imuRaw, magPtr);
            state = calibGetState();
            if (state == CALIB_DONE && s_lastCalibState != CALIB_DONE) {
                fcApplyCalibration();
            }
            s_lastCalibState = state;
        } else {
            calibProcess(NULL, magPtr);
        }
    }
    rc = fcBridgeGetChannels();
    nowUs = platformMicros();
    nowMs = nowUs / 1000u;
    if (rangefinderIsDetected() &&
        (int32_t)(nowMs - s_rangefinderNextMs) >= 0) {
        int32_t driverDelayMs = rangefinderUpdate();
        uint32_t periodMs = FC_RANGEFINDER_TASK_PERIOD_MS;

        (void)rangefinderProcess(calculateCosTiltAngle_q16());
        if (driverDelayMs > (int32_t)periodMs) {
            periodMs = (uint32_t)driverDelayMs;
        }
        s_rangefinderNextMs += periodMs;
        if ((int32_t)(nowMs - s_rangefinderNextMs) >= 0) {
            s_rangefinderNextMs = nowMs + periodMs;
        }
    }
    dtUs = s_controlHaveLastUs ? (nowUs - s_controlLastUs)
                               : s_controlPeriodUs;
    s_controlLastUs = nowUs;
    s_controlHaveLastUs = true;
    if (dtUs > (3U * s_controlPeriodUs) / 2U) {
        s_controlLateTicks++;
    }
    /* Explicit HIL timeout in the existing 100 Hz slot: no busy wait.  A
     * timeout drops the injected samples but leaves the O3 arm state alone. */
    hilTick(nowMs);
    if (nowUs > FAILSAFE_POWER_ON_DELAY_US && !failsafeIsMonitoring()) {
        failsafeStartMonitoring();
    }
    failsafeUpdateState();
    if (attitudeGetSnapshot(&attitude)) {
        attitudePtr = &attitude;
    }
    /*
     * iNav fc_core.c:660-662: processAirmode() runs before
     * updateActivatedModes(), so STATE(AIRMODE_ACTIVE) sees the previous
     * tick's IS_RC_MODE_ACTIVE(BOXAIRMODE) result.
     */
    processAirmode();
    rcModesUpdateActivated(rc);
    logicConditionUpdateTask(nowMs);
    fcApplyModeSwitch(fcNavSolutionValid());
    /*
     * iNav fc_core.c:754-812 runs the anti-windup state machine after the
     * flight-mode update and before the rate loop.  fcApplyModeSwitch() has
     * just published the current MANUAL/STAB/NAV mode, so processAntiWindup()
     * sees the same decision, and controlSetItermLimitActive() freezes the
     * integrator on this tick's attitude loop.
     */
    processAntiWindup();
    controlSetItermLimitActive(STATE(ANTI_WINDUP) != 0);
#ifdef USE_AUTOTUNE_FIXED_WING
    autotuneUpdateState();
#endif
    processRcAdjustments(rc, nowUs);
    consoleSetModeStatus(controlGetMode(), s_navOutputValid,
                         attitudePtr != NULL && attitudePtr->valid);
    controlProcess(rc, attitudePtr, s_controlPeriodUs);
    /*
     * iNav rc_controls.c:188-345 evaluates the stick commands after the RC
     * frame and after the arm state is known; the save-config combination is
     * the outer-eight hold.  controlProcess() has just updated s_armed.
     */
    stickCommandsProcess(rc, nowMs);
    /*
     * iNav fc_core.c:948-957 orders servoMixer(dT) -> processServoAutotrim(dT)
     * -> writeServos(); autotrim now runs in the 10 Hz `servo-trim` task, so
     * this slot only writes the motor outputs from the fresh mixer state.
     */
    controlMotorOutputs(failsafeIsActive());
    if (rcOutputOutputsReady() && servoProtocolNeedsSbus()) {
        sbusOutputProcess();
    }
    fcStatusLedService(calibGetState(), failsafeIsActive());
#if defined(SIL_HOST)
    silHostTelemetry(nowMs, rc, attitudePtr, &s_navSetpoint, s_navOutputValid,
                     controlGetMode(), navGetMode(), failsafeIsActive(),
                     &s_altHold);
#endif
}

/*
 * Servo autotrim service (FC_SERVO_TRIM_HZ).  processServoAutotrim() only
 * steps its discrete state machine on SERVO_AUTOTRIM_UPDATE_INTERVAL_MS (500)
 * and the continuous PT1 integrates the supplied dtMs, so 100 ms steps are
 * five times finer than its own cadence and keep the filter coefficient exact.
 * iNav fc_core.c:948-957 keeps it adjacent to the mixer; here it only reads
 * the pulses the control slot cached, so the ordering across ticks is intact.
 */
static void servoTrimSlot(void *arg)
{
    (void)arg;
    processServoAutotrim(1000U / FC_SERVO_TRIM_HZ);
}

uint32_t fcControlLateTicks(void)
{
    return s_controlLateTicks;
}

/*
 * iNav fc_tasks.c:488-493 and :109: TASK_SERIAL owns cliProcess() and the MSP
 * port at 100 Hz on a LOW priority.  Keeping console/USB I/O out of the control
 * slot is what lets iNav run the PID at 1 kHz; a CDC write must never stretch
 * the control period.
 */
static void serialSlot(void *arg)
{
    (void)arg;
#if !defined(SIL_HOST)
    /* iNav taskHandleSerial() owns the MSP port in TASK_SERIAL
     * (fc_tasks.c:488-493), at 100 Hz on LOW priority. */
    mspSerialProcess();
#endif
    consoleProcess();
}

/*
 * iNav fc_tasks.c:131-145,378: the battery task is enabled only while
 * FEATURE_VBAT is set and is handed the elapsed microseconds since the
 * previous run.  The 50 Hz slot is registered unconditionally, matching iNav's
 * fixed task table, and the feature gate lives in the callback.
 */
static void batterySlot(void *arg)
{
    uint32_t nowUs;
    uint32_t dtUs;

    (void)arg;
    nowUs = platformMicros();
    dtUs = s_batteryHaveLastUs ? (nowUs - s_batteryLastUs)
                               : (1000000U / FC_BATTERY_HZ);
    s_batteryLastUs = nowUs;
    s_batteryHaveLastUs = true;
    osdStatsUpdate(dtUs);
    if (!feature(FEATURE_VBAT)) {
        return;
    }
    batteryUpdate(dtUs);
}

static bool fcTelemetryLinkUp(uint32_t nowMs)
{
    (void)nowMs;
    return failsafeIsReceivingRxData();
}

/*
 * Reboot once a console save/defaults/EEPROM-write has been pending for
 * FC_RESET_DELAY_MS. consoleProcess() runs in the control slot and has
 * returned before this slot executes (both slots share the scheduler task),
 * so the reply is already written. The flag is cleared only here, immediately
 * before the reset it authorises.
 */
static void fcServiceResetRequest(void)
{
    uint32_t nowMs;

    if (!consoleResetRequested()) {
        s_resetSeen = false;
        return;
    }
    nowMs = platformMillis();
    if (!s_resetSeen) {
        s_resetSeen = true;
        s_resetSeenMs = nowMs;
        return;
    }
    if ((uint32_t)(nowMs - s_resetSeenMs) < FC_RESET_DELAY_MS) {
        return;
    }
    consoleResetComplete();
    platformReboot();
}

/*
 * CRSF telemetry scheduler tick.  iNav (telemetry/crsf.c:498-566) spreads the
 * frame types over CRSF_CYCLETIME_US on its own; this slot only has to check
 * often enough for the 33 ms slot spacing, and it must not sit on the
 * housekeeping rate or every frame would be 100 ms apart.
 */
/* Reduced SIL/host targets link fc_main without main/rx/rx.c. */
extern void rxServiceIbus(void) __attribute__((weak));

static void rxIbusSlot(void *arg)
{
    (void)arg;
    if (rxServiceIbus != NULL) {
        rxServiceIbus();
    }
    ibusTelemetryPortService();
}

static void rxJetiSlot(void *arg)
{
    (void)arg;
    if (!s_rxJetiProviderActive) {
        return;
    }
    rxServiceJeti();
    jetiTelemProcess();
}

static void ibusMasterSlot(void *arg)
{
    (void)arg;
    ibusMasterServiceProcess();
}

static void telemetrySlot(void *arg)
{
    attitudeSnapshot_t attitude;
    const attitudeSnapshot_t *attitudePtr = NULL;
    gnssFix_t fix;
    uint32_t nowMs = platformMillis();
    bool haveFix = gnssGetFix(&fix);

    (void)arg;
    if (!haveFix) {
        memset(&fix, 0, sizeof(fix));
    }
    if (attitudeGetSnapshot(&attitude)) {
        attitudePtr = &attitude;
    }
    escSensorUpdate(nowMs);
    crsfTelemProcessX10(nowMs, attitudePtr, &fix,
                        fcTelemetryLinkUp(nowMs), bridgeGetAirspeedKmhX10());
}

static uint32_t s_fwAltLastUs;
static bool s_fwAltHaveLast;

typedef struct {
    uint8_t landDetectSensitivity;
    uint16_t autoDisarmDelayMs;
    uint16_t cruiseThrottle;
    uint16_t maxThrottleUs;
} fcPeriodicCfg_t;

static fcPeriodicCfg_t s_periodicCfg = {5, 1000, 1400, 2000};

static void fcBindPeriodicCfg(void)
{
    (void)paramBind("nav_land_detect_sensitivity",
                    &s_periodicCfg.landDetectSensitivity);
    (void)paramBind("nav_auto_disarm_delay",
                    &s_periodicCfg.autoDisarmDelayMs);
    if (fwThrottleCruiseThrUs == NULL) {
        (void)paramBind("nav_fw_cruise_thr", &s_periodicCfg.cruiseThrottle);
    }
    if (legacyMaxThrottleUs == NULL) {
        (void)paramBind("max_throttle", &s_periodicCfg.maxThrottleUs);
    }
    rcOutputBindServoProtocol();
}

/*
 * iNav derives the PID task period from gyroConfig()->looptime
 * (fc_tasks.c:354 rescheduleTask(TASK_PID, getLooptime())).  The stored
 * looptime is applied at boot only, matching fc_msp.c:1880-1884, which writes
 * RAM without re-scheduling.  0 is iNav's "no limit"; here it means the
 * scheduler's 1 kHz ceiling.  Only that structural maximum bounds the step.
 */
static void fcControlRateBind(void)
{
    int32_t looptime = (int32_t)FC_CONTROL_DEFAULT_PERIOD_US;

    (void)paramGet("looptime", &looptime);
    if (looptime <= 0) {
        looptime = (int32_t)FC_CONTROL_MIN_PERIOD_US;
    } else if (looptime < (int32_t)FC_CONTROL_MIN_PERIOD_US) {
        looptime = (int32_t)FC_CONTROL_MIN_PERIOD_US;
    } else if (looptime > 9000) {
        looptime = 9000;
    }
    s_controlHz = 1000000U / (uint32_t)looptime;
    s_controlPeriodUs = 1000000U / s_controlHz;
    FC_LOG_INFO("control: looptime=%ld us -> %lu Hz\n", (long)looptime,
                (unsigned long)s_controlHz);
}

static int32_t fcAverageAbsGyroDps(void)
{
    int32_t sum;

    if (!s_imuValid) {
        return 0;
    }
    sum = s_imu.gx < 0 ? -s_imu.gx : s_imu.gx;
    sum += s_imu.gy < 0 ? -s_imu.gy : s_imu.gy;
    sum += s_imu.gz < 0 ? -s_imu.gz : s_imu.gz;
    return (sum / 3) * 2000 / 32768;
}

/*
 * iNav isFixedWingLandingDetected() source mapping: baro climb for vel.z,
 * GNSS ground speed for velXY, the attitude snapshot for the roll/pitch
 * datums and the IMU body rate for averageAbsGyroRates().
 */
static bool fcUpdateLandingDetector(const attitudeSnapshot_t *att)
{
    fwLandingDetectorInput_t in;
    const position_t *pos = positionGet();
    bool emergency = navEmergencyLandingActive();
    bool autoland = navAutolandGetStage() != FW_AUTOLAND_STAGE_NONE;

    if (!emergency && !autoland) {
        fwLandingDetectorReset(&s_landingDetector);
        return false;
    }

    memset(&in, 0, sizeof(in));
    in.controlLand = navAutolandLandThrottle();
    in.controlEmerg = emergency;
    in.failsafeMode = FLIGHT_MODE(FAILSAFE_MODE) != 0u;
    in.navFwAutoland = autoland;
    in.navigationControllingThrottle =
        navGetMode() != NAV_MANUAL || emergency || autoland;
    in.altVelInvalid = !altEstimatorGet()->valid;
    in.velDownCms = (int32_t)(altEstimatorGet()->climbCms / Q16_ONE);
    in.velXyCms = (pos != NULL && pos->valid) ? pos->groundSpeedCms : INT32_MAX;
    in.gyroRateDps = fcAverageAbsGyroDps();
    in.rollDdeg = (att != NULL && att->valid) ? att->rollCentideg / 10 : 0;
    in.pitchDdeg = (att != NULL && att->valid) ? att->pitchCentideg / 10 : 0;
    in.detectSensitivity = (uint8_t)s_periodicCfg.landDetectSensitivity;
    in.autoDisarmDelayMs = (uint16_t)s_periodicCfg.autoDisarmDelayMs;
    in.nowMs = platformMillis();
    return fwLandingDetectorUpdate(&s_landingDetector, &in);
}

/*
 * iNav io/gps.c:647-652 isGPSHeadingValid(): a fix, at least six satellites
 * and 300 cm/s of ground speed.
 */
static bool fcGpsHeadingValid(const gnssFix_t *fix)
{
    return fix != NULL && fix->valid && fix->satellites >= 6 &&
           fix->speedCms >= 300;
}

/*
 * iNav navigation_fixedwing.c:702-716 isFixedWingFlying(), without the pitot
 * branch this tree does not have.  Used only by the launch PID-reset rule.
 */
static bool fcIsProbablyFlying(const gnssFix_t *fix, const position_t *pos,
                               uint16_t throttleUs)
{
    int32_t cruiseThrottle = fwThrottleCruiseThrUs != NULL
                                 ? (int32_t)fwThrottleCruiseThrUs()
                                 : (int32_t)s_periodicCfg.cruiseThrottle;
    bool velocity = pos != NULL && pos->valid && pos->groundSpeedCms > 250;

    return fcGpsHeadingValid(fix) && (int32_t)throttleUs > cruiseThrottle &&
           velocity;
}

static void fcBuildLaunchInput(const gnssFix_t *fix,
                               const attitudeSnapshot_t *att,
                               fwLaunchInput_t *in)
{
    const position_t *pos = positionGet();
    q15_t sinValue;
    q15_t cosValue;
    q15_t pitchSin;
    q15_t pitchCos;

    memset(in, 0, sizeof(*in));
    in->accelXCms2 = (int32_t)s_imu.ax * 981 / 2048;
    in->accelYCms2 = (int32_t)s_imu.ay * 981 / 2048;
    in->rotationZDps = (int32_t)s_imu.gz * 2000 / 32768;

    radSinCos(cdegToRad(att->rollCentideg), &sinValue, &cosValue);
    radSinCos(cdegToRad(att->pitchCentideg), &pitchSin, &pitchCos);
    (void)sinValue;
    (void)pitchSin;
    in->tiltCosQ16 = q16Mul((q16_t)cosValue * 2, (q16_t)pitchCos * 2);

    in->gpsHeadingValid = fcGpsHeadingValid(fix);
    in->gpsGroundSpeedCms = fix != NULL ? fix->speedCms : 0;
    in->throttleStickUs = rxGetChannelValue(RC_CHANNEL_THROTTLE);
    /* iNav fc/rc_controls.c:111-133: the min_check parameter decides
     * throttle-low for both stick commands and arming. */
    in->throttleStickLow = rcModesThrottleStickIsLow();
    in->rollStickUs = rxGetChannelValue(0);
    in->pitchStickUs = rxGetChannelValue(1);
    in->actualAltCm = (pos != NULL && pos->valid) ? pos->altMm / 10 : 0;
    in->throttleIdleUs = getThrottleIdleValue();
    in->maxThrottleUs = legacyMaxThrottleUs != NULL
                            ? legacyMaxThrottleUs()
                            : (uint16_t)s_periodicCfg.maxThrottleUs;
    in->isProbablyNotFlying =
        !fcIsProbablyFlying(fix, pos, in->throttleStickUs);
}

static void fcApplyLaunchOutput(void)
{
    if (!s_launchControlling) {
        return;
    }

    s_navSetpoint.axesValid = false;
    s_navSetpoint.axis[0] = 0;
    s_navSetpoint.axis[1] = 0;
    s_navSetpoint.axis[2] = 0;
    s_navSetpoint.axis[3] = fcUsToQ15(s_launch.throttleUs);
    s_navSetpoint.rollDeg = 0;
    /*
     * iNav navigation_fixedwing.c:627-630: launch_climb_angle is a
     * positive-climb parameter; the pitch setpoint is positive nose-down.
     */
    s_navSetpoint.pitchDeg =
        (q16_t)(-(int32_t)s_launch.pitchAngle * Q16_ONE);
    s_navSetpoint.yawRateDps = 0;
    s_navSetpoint.valid = true;
}

static void fcLaunchSlot(const gnssFix_t *fix,
                         const attitudeSnapshot_t *att)
{
    fwLaunchInput_t in;
    uint32_t nowMs;
    bool attitudeValid = att != NULL && att->valid;
    bool enabled;

    if (navEmergencyLandingActive()) {
        if (s_launchActive) {
            fwLaunchAbort(&s_launch);
        }
        s_launchActive = false;
        s_launchControlling = false;
        return;
    }

    if (!attitudeValid || !s_imuValid) {
        if (s_launchActive) {
            fwLaunchAbort(&s_launch);
        }
        s_launchActive = false;
        s_launchControlling = false;
        return;
    }

    enabled = isNavLaunchEnabled();
    if (!enabled && !s_launchActive) {
        s_launchControlling = false;
        return;
    }

    fcBuildLaunchInput(fix, att, &in);
    nowMs = platformMillis();

    if (s_launchActive && !enabled) {
        bool abortAllowed =
            in.throttleStickLow ||
            in.throttleStickUs < fwLaunchConfig()->launch_idle_throttle;

        if (abortAllowed) {
            fwLaunchAbort(&s_launch);
            s_launchActive = false;
        }
    }

    if (!s_launchActive) {
        /* iNav navigation.c:4385 canActivateLaunchMode: a valid GNSS heading
         * means the aircraft is already flying. */
        if (!enabled || in.gpsHeadingValid) {
            s_launchControlling = false;
            return;
        }
        fwLaunchReset(&s_launch, nowMs);
        s_launchActive = true;
    }

    fwLaunchUpdate(&s_launch, &in, nowMs);
    if (fwLaunchStatus(&s_launch) == FW_LAUNCH_STATE_DETECTED) {
        fwLaunchEnable(&s_launch, nowMs);
    }
    if (s_launch.resetPids) {
        controlResetPidAccumulators();
    }

    s_launchControlling = fwLaunchControls(&s_launch);
    if (!s_launchControlling) {
        s_launchActive = false;
    }
}

bool fcLaunchIsActive(void)
{
    return s_launchControlling;
}

#if !defined(SIL_HOST)
/*
 * Refresh the persistent boot record once per FC_BOOT_RECORD_INTERVAL_S.
 *
 * The platform task info reports the scheduler task's stack high-water mark;
 * the housekeeping slot runs inside that task, so it is the housekeeping
 * stack budget.  A failed write is not fatal: the previous record stays.
 */
static void fcBootRecordService(uint32_t nowMs)
{
    uint32_t nowS = nowMs / 1000U;
    uint32_t stackFree = 0U;
    uint32_t priority = 0U;

    if ((uint32_t)(nowS - s_bootRecordLastS) < FC_BOOT_RECORD_INTERVAL_S) {
        return;
    }
    s_bootRecordLastS = nowS;
    (void)platformPeriodicTaskInfo(&stackFree, &priority);
    halBootRecordSetHilCounters(hilTimeoutCount(), consoleMspDropCount());
    (void)halBootRecordUpdate(nowS, stackFree);
}
#endif

/*
 * Navigation / altitude / landing / launch block.
 *
 * iNav steps updateWaypointsAndNavigationMode() and the navigation FSM from
 * taskMainPidLoop (fc_core.c:930-940), so the outer loop runs at the PID rate.
 * Running it at the 10 Hz GNSS parse rate left the control slot consuming a
 * pitch/throttle command up to 100 ms old.  Registered before `control`: both
 * are 100 Hz REALTIME, the dispatcher picks the earliest deadline among
 * overdue REALTIME tasks and keeps the first match, so the earlier
 * registration runs first inside a tick and `control` always sees the setpoint
 * published by this slot.
 */
static FC_HOT_CODE void navSlot(void *arg)
{
    gnssFix_t fix;
    attitudeSnapshot_t attitude;
    const attitudeSnapshot_t *attitudePtr = NULL;
    bool haveFix = gnssGetFix(&fix);

    (void)arg;
    if (attitudeGetSnapshot(&attitude)) {
        attitudePtr = &attitude;
    }
    windEstimatorUpdate(platformMillis(), haveFix ? &fix : NULL, attitudePtr);
    navEmergencyLandingSetLandingDetected(
        fcUpdateLandingDetector(attitudePtr));
    navUpdate(haveFix ? &fix : NULL, attitudePtr, &s_navSetpoint);
    /*
     * iNav navigation owns posControl.desiredState.pos.z: RTH resolves its
     * phase target, NAV_WP the waypoint leg profile and non-RTH LOITER the
     * altitude captured on entry.  Autoland and emergency have their own
     * controllers.
     */
    if (STATE(AIRPLANE) && !navEmergencyLandingActive() &&
        navAutolandGetStage() == FW_AUTOLAND_STAGE_NONE) {
        int32_t target;

        if (navGetAltitudeTargetCm(&target)) {
            altitudeSetTarget(&s_altHold, target);
        }
    }
    fcLaunchSlot(haveFix ? &fix : NULL, attitudePtr);
    fcApplyLaunchOutput();
    s_navOutputValid = s_navSetpoint.valid;
#if defined(SIL_HOST)
    silHostHousekeeping();
#endif
    if (s_navOutputValid) {
        s_altHold.baseThrottle =
            (q16_t)((int32_t)s_navSetpoint.axis[3] * 2);
    }
    altitudeUpdate(&s_altHold, altEstimatorGet(), &s_altThrottle);
    {
        int16_t fwPitchDdeg = 0;
        uint32_t fwNowUs = 0;
        bool emergency = navEmergencyLandingActive();

        if (!emergency) {
            fwAltitudeSetEmergencyActive(false);
        }

        if (s_navOutputValid && STATE(AIRPLANE) && !emergency &&
            !s_launchControlling) {
            uint32_t dtUs;
            int32_t autolandAltCm;
            int16_t autolandPitchDdeg;

            fwNowUs = platformMicros();
            dtUs = s_fwAltHaveLast ? (fwNowUs - s_fwAltLastUs)
                                   : (1000000U / FC_NAV_HZ);
            s_fwAltLastUs = fwNowUs;
            s_fwAltHaveLast = true;
            if (navAutolandPitchOverride(&autolandPitchDdeg)) {
                fwPitchDdeg = autolandPitchDdeg;
            } else {
                int32_t currentAltCm = altEstimatorGet()->altitudeCm;
                int32_t descentCms;

                if (navGetLandingDescentRateCmS(&descentCms)) {
                    /*
                     * navigation.c:1862-1877: the no-approach RTH landing
                     * ramp owns the descent; the getter is positive.
                     */
                    fwAltitudeSetClimbRate(-descentCms, 0, FW_ALT_CONSTANT);
                } else if (navAutolandAltitudeTarget(&autolandAltCm, NULL)) {
                    fwAltitudeSetClimbRate(0, autolandAltCm, FW_ALT_TARGET);
                } else {
                    int32_t navTargetCm;

                    /*
                     * navigation.c:3610-3651 getDesiredClimbRate(): navigation
                     * owns the altitude target and the response factor builds
                     * the climb rate.  The local alt-hold PI is only the
                     * non-navigation fallback.
                     */
                    if (navGetAltitudeTargetCm(&navTargetCm)) {
                        fwAltitudeSetClimbRate(0, navTargetCm, FW_ALT_TARGET);
                    } else {
                        int32_t climbCms = s_altHold.climbCmd / Q16_ONE;

                        climbCms = navLimitClimbRateCms(climbCms,
                                                        currentAltCm);
                        fwAltitudeSetClimbRate(climbCms, 0, FW_ALT_CONSTANT);
                    }
                }
                fwPitchDdeg = fwAltitudeUpdate(dtUs, currentAltCm,
                                               altEstimatorGet()->climbCms);
            }
        }

        if (s_navOutputValid) {
            if (STATE(AIRPLANE) && !emergency && !s_launchControlling) {
                uint16_t navFlags = FW_NAV_CTL_ALT;

                if (navGetMode() != NAV_MANUAL) {
                    navFlags |= FW_NAV_CTL_POS;
                }
                if (navAutolandLandThrottle()) {
                    navFlags |= FW_NAV_CTL_LAND;
                }
                if (navAutolandThrottleIdleLatched()) {
                    fwThrottleForceIdle();
                } else {
                    fwApplyThrottle(fwPitchDdeg, navFlags,
                                    navAutolandSubState(), fwNowUs);
                }
                s_navSetpoint.axis[3] = fcUsToQ15(fwThrottleUs());
                if (s_navSetpoint.pitchDeg == 0) {
                    /*
                     * fwAltitudeUpdate()/fwAutoland keep positive-climb pitch;
                     * the control setpoint is iNav positive nose-down.
                     */
                    s_navSetpoint.pitchDeg =
                        (q16_t)(-(int32_t)fwPitchDdeg * Q16_ONE / 10);
                }
            } else if (!STATE(AIRPLANE)) {
                s_navSetpoint.axis[3] = fcThrottleToQ15(s_altThrottle);
                if (s_navSetpoint.pitchDeg == 0) {
                    s_navSetpoint.pitchDeg = fcClimbToPitch(s_altHold.climbCmd);
                }
            }
        } else {
            fwAltitudeReset();
            fwThrottleReset();
            s_fwAltHaveLast = false;
        }
    }
    controlSetNavSetpoint(&s_navSetpoint);
}

static void housekeepingSlot(void *arg)
{
    uint8_t gnssBuf[FC_GNSS_CHUNK_SIZE];
    uint32_t nowMs;
    int count;

    (void)arg;
    while ((count = uartReadGNSS(gnssBuf, (int)sizeof(gnssBuf), 0)) > 0) {
        gnssDispatchBytes(fcGpsProvider(), gnssBuf, count);
    }
    if (gnssUartUbxAutobaudTick()) {
        fcGnssUbxRestart();
    }
    gnssUbxProcess();
    gnssSolutionTick();
#if defined(SIL_HOST)
    {
        gnssFix_t fix;

        if (gnssGetFix(&fix)) {
            silHostGnssFix(&fix);
        }
    }
#endif
    {
        baroSample_t baro;

        /* HIL samples are fed to the barometer service here; the hardware path
         * is fed by baroService(). */
        (void)sensorBusGetBaro(&baro);
    }
    featureConfigService(rcOutputIsArmed());

    nowMs = platformMillis();
#ifdef CONFIG_BT_ENABLED
    halBlePoll(nowMs);
#endif
    ledEffectTick(nowMs);
    statusLedTick(nowMs);
#if !defined(SIL_HOST)
    fcBootRecordService(nowMs);
#endif
    fcServiceResetRequest();
    /* Deferred `i2cscan` work; the CLI command itself only queues it. */
    consoleI2cService();
}

/*
 * Boot banner, printed once before the scheduler starts.
 *
 * It is written through the console router, so it lands on USB Serial/JTAG
 * without a second driver. The reset reason is the raw
 * halConsoleResetReason() value; names follow esp_reset_reason_t (ESP-IDF
 * v5.x) and an unmapped value is printed as a number instead of being guessed.
 * SIL_HOST stubs neither consoleWrite nor halConsoleResetReason, so the banner
 * is firmware-only.
 *
 * Output (one line per fact, three lines):
 *   TARGET: <TARGET_NAME>
 *   RESET: <name> (<raw>)
 *   FW: <name>/<TARGET_NAME> <version> built <build date>
 */
#if !defined(SIL_HOST)
static const char *fcResetReasonName(uint32_t reason)
{
    switch (reason) {
    case 0:  return "unknown";      /* ESP_RST_UNKNOWN */
    case 1:  return "poweron";      /* ESP_RST_POWERON */
    case 2:  return "external";     /* ESP_RST_EXT */
    case 3:  return "software";     /* ESP_RST_SW */
    case 4:  return "panic";        /* ESP_RST_PANIC */
    case 5:  return "int-wdt";      /* ESP_RST_INT_WDT */
    case 6:  return "task-wdt";     /* ESP_RST_TASK_WDT */
    case 7:  return "wdt";          /* ESP_RST_WDT */
    case 8:  return "deepsleep";    /* ESP_RST_DEEPSLEEP */
    case 9:  return "brownout";     /* ESP_RST_BROWNOUT */
    case 10: return "sdio";         /* ESP_RST_SDIO */
    case 11: return "usb";          /* ESP_RST_USB */
    case 12: return "jtag";         /* ESP_RST_JTAG */
    case 13: return "efuse";        /* ESP_RST_EFUSE */
    case 14: return "pwr-glitch";   /* ESP_RST_PWR_GLITCH */
    case 15: return "cpu-lockup";   /* ESP_RST_CPU_LOCKUP */
    default: return NULL;
    }
}

static void fcPrintBanner(void)
{
    char text[FC_BANNER_SIZE];
    uint32_t raw = halConsoleResetReason();
    const char *reason = fcResetReasonName(raw);
    int n;

    if (reason != NULL) {
        n = snprintf(text, sizeof(text),
                     "TARGET: %s\r\nRESET: %s (%lu)\r\n"
                     "FW: %s/%s %s built %s\r\n",
                     TARGET_NAME, reason, (unsigned long)raw,
                     FC_BANNER_FW_NAME, TARGET_NAME, FC_BANNER_FW_VERSION,
                     __DATE__);
    } else {
        n = snprintf(text, sizeof(text),
                     "TARGET: %s\r\nRESET: %lu\r\n"
                     "FW: %s/%s %s built %s\r\n",
                     TARGET_NAME, (unsigned long)raw,
                     FC_BANNER_FW_NAME, TARGET_NAME, FC_BANNER_FW_VERSION,
                     __DATE__);
    }
    if (n > 0) {
        hal_boot_record_t record;

        if (n < (int)sizeof(text) && halBootRecordGet(&record)) {
            int used = n;
            int m = snprintf(text + used, sizeof(text) - (size_t)used,
                             "BOOT: count=%lu last-on=%lus min-stack=%luB\r\n",
                             (unsigned long)record.bootCount,
                             (unsigned long)record.lastOnTimeS,
                             (unsigned long)record.minStackFree);

            if (m > 0) {
                n = used + m;
            }
        }
    }
    if (n > 0) {
        int len = n < (int)sizeof(text) ? n : (int)sizeof(text) - 1;

        (void)consoleWrite((const uint8_t *)text, len);
    }
}
#endif /* !SIL_HOST */

/*
 * Physical-port function lookup.
 *
 * portConfig_t.ports[] covers the three physical UARTs (0, 1, 3); the USB VCP
 * row is not part of it, so a consumer check can never match the console row.
 * Callers use these helpers to decide whether a protocol driver has anything
 * to initialize instead of calling it unconditionally and logging a failure
 * for a function the serial table does not configure.
 */
static bool portFunctionActive(const portConfig_t *cfg, portFunction_t fn)
{
    uint8_t port;

    if (cfg == NULL || fn == PORT_FUNCTION_NONE) {
        return false;
    }
    for (port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        if (cfg->ports[port].function == fn) {
            return true;
        }
    }
    return false;
}

static bool servoProtocolNeedsSbus(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();

    if (plan != NULL) {
        return servoProtocolUsesSbus(plan->servoProtocol) &&
               plan->servoRequested > 0u;
    }
#endif
    return rcOutputUsesSbus();
}

static bool serialRxProviderActive(const portConfig_t *cfg,
                                   portProvider_t provider)
{
    uint8_t port;

    if (cfg == NULL) {
        return false;
    }
    for (port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
        if (cfg->ports[port].function == PORT_FUNCTION_SERIAL_RX &&
            cfg->ports[port].provider == provider) {
            return true;
        }
    }
    return false;
}

#if !defined(SIL_HOST)
/*
 * Runtime serial rebind.
 *
 * port_config commits the validated table first and then calls this hook.
 * serial_port closes/reopens only the changed usage records; every consumer
 * below then rebuilds its context from that usage table instead of reopening
 * a target port.  A committed remap is refused while armed, because closing a
 * live receiver or telemetry link mid-flight is not safe.
 */
static void serialRuntimeApply(const serialConfig_t *config)
{
    portConfig_t view;
    char err[96] = "";
    bool serialApplyOk;
    bool rxReady = false;

    if (config == NULL) {
        return;
    }
    if (rcOutputIsArmed()) {
        FC_LOG_ERROR("Serial remap refused while armed\n");
        return;
    }
    if (!portConfigResolve(&view, err, sizeof(err))) {
        FC_LOG_ERROR("Serial runtime apply rejected: %s\n", err);
        return;
    }
    /*
     * Both IBUS 1 kHz services are registered once at boot.  Enabling one that
     * was never registered would open a port that nothing polls, so refuse the
     * remap; iNav likewise requires a reboot after a serial change.  Moving
     * away from IBUS is always allowed.
     */
    if ((serialRxProviderActive(&view, PORT_PROVIDER_IBUS) ||
         portFunctionActive(&view, PORT_FUNCTION_TELEMETRY_IBUS)) &&
        !s_rxIbusSlotRegistered) {
        FC_LOG_ERROR("Serial runtime apply: IBUS RX requires a reboot\n");
        return;
    }
    if (portFunctionActive(&view, PORT_FUNCTION_IBUS_MASTER) &&
        !s_ibusMasterSlotRegistered) {
        FC_LOG_ERROR("Serial runtime apply: IBUS master requires a reboot\n");
        return;
    }
    if (serialRxProviderActive(&view, PORT_PROVIDER_JETIEXBUS) &&
        !s_rxJetiSlotRegistered) {
        FC_LOG_ERROR("Serial runtime apply: JETIEXBUS RX requires a reboot\n");
        return;
    }
    uartSetPortConfig(&view);
    ibusMasterServiceConfigure(
        portFunctionActive(&view, PORT_FUNCTION_IBUS_MASTER));
    serialApplyOk = serialApplyConfig(&view);
    if (!serialApplyOk) {
        FC_LOG_ERROR("Serial runtime apply: a port failed to open\n");
    }
    if (!s_uartReady) {
        return;
    }

    mspSerialAllocatePorts();
    if (portFunctionActive(&view, PORT_FUNCTION_SERIAL_RX)) {
        if (!rxApplyConfig(&view)) {
            FC_LOG_ERROR("Serial runtime apply: RX config rejected\n");
        } else if (!rxInit()) {
            FC_LOG_ERROR("Serial runtime apply: receiver reopen failed\n");
        } else {
            rxReady = true;
        }
    }
    s_rxJetiProviderActive =
        serialApplyOk && rxReady &&
        serialRxProviderActive(&view, PORT_PROVIDER_JETIEXBUS);
    if (s_rxJetiProviderActive && feature(FEATURE_TELEMETRY)) {
        jetiTelemInit();
    }
    if (portFunctionActive(&view, PORT_FUNCTION_GNSS)) {
        (void)gnssUartInit(s_uartReady);
    }
    if (portFunctionActive(&view, PORT_FUNCTION_IBUS_MASTER)) {
        (void)ibusEscInit();
    }
    if (portFunctionActive(&view, PORT_FUNCTION_ESC_SENSOR)) {
        (void)escSensorInit();
    }
    if (serialRxProviderActive(&view, PORT_PROVIDER_CRSF) &&
        !crsfTelemInit(NULL)) {
        FC_LOG_INFO("Serial runtime apply: CRSF telemetry unavailable\n");
    }
    if (servoProtocolNeedsSbus() && !sbusOutputInit()) {
        FC_LOG_ERROR("Serial runtime apply: SBUS output unavailable\n");
    }
    (void)ibusTelemetryPortInit();
}
#endif

void fcMain(void)
{
#if TARGET_SENSOR_SUPPORT
#if TARGET_I2C_SUPPORT && defined(TARGET_I2C_PORT) && defined(TARGET_I2C_SDA) && \
    defined(TARGET_I2C_SCL) && defined(TARGET_I2C_HZ)
    hal_i2c_config_t i2c = {
        .port = TARGET_I2C_PORT,
        .sda = TARGET_I2C_SDA,
        .scl = TARGET_I2C_SCL,
        .hz = TARGET_I2C_HZ,
    };
#endif
#endif
    portConfig_t portCfg;
#if !defined(SIL_HOST)
    char portErr[96] = "";
    bool portCfgOk;
#endif
#if TARGET_SENSOR_SUPPORT
    bool i2cReady;
#endif

    halConsoleInit();
#if !defined(SIL_HOST)
    (void)halBootRecordInit(halConsoleResetReason());
#endif
    (void)paramInit();
    (void)featureInit();
    mspLegacyConfigInit();
    portConfigInit();
    (void)storageInit();
    logicConditionsInit();
    (void)rcModesInit();
#if !defined(SIL_HOST)
    /* Install the factory layout first; storageLoad() then overwrites it with
     * the persisted block.  The reverse order discarded the saved layout. */
    osdInit();
#endif
    (void)storageLoad();
    fcBindPeriodicCfg();
    /* iNav mixerConfigInit(): derive the platform states from the loaded
     * active mixer profile. */
    mixerUpdateStateFlags();
    /* iNav mspFcInit() runs initActiveBoxIds() after config load
     * (fc/fc_msp.c:4253-4255); here rcModesInit() ran before storageLoad(), so
     * rebuild from the persisted feature mask and platform. */
    rcModesRebuildActiveBoxes();
    if (!featureConfigInit()) {
        FC_LOG_ERROR("Feature configuration is not applied\n");
    }
    fcStatusLedInit();
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    {
        int8_t timerLedPin = outputModelTimerLedPin();

        ledConfigSetStripPin(timerLedPin);
        if (timerLedPin >= 0) {
            (void)ledConfigApplyStrip();
        }
    }
#else
#if defined(TARGET_LED_STRIP_GPIO)
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
#else
    ledConfigSetStripPin(8);
#endif
    (void)ledConfigApplyStrip();
#endif
    ledEffectInit();

#if !defined(SIL_HOST)
    portCfgOk = portConfigResolve(&portCfg, portErr, sizeof(portErr));
    if (!portCfgOk) {
        FC_LOG_ERROR("Port config invalid: %s\n", portErr);
        FC_LOG_ERROR("Using compile-time port defaults\n");
        portConfigDefaults(&portCfg);
    }
    uartSetPortConfig(portCfgOk ? &portCfg : NULL);
    serialInit();
#ifdef CONFIG_BT_ENABLED
    {
        const char *bleFallbackName = TARGET_NAME;
        const char *bleName = systemConfig.craftName[0] != '\0'
                                  ? systemConfig.craftName
                                  : bleFallbackName;

        (void)halBleInit(bleName);
    }
#endif
    portConfigSetRuntimeApply(serialRuntimeApply);
    if (!rxApplyConfig(portCfgOk ? &portCfg : NULL)) {
        FC_LOG_ERROR("RC source selection unavailable; keeping TARGET default\n");
    }
    fcBridgeSetPortConfig(portCfgOk ? &portCfg : NULL);
#else
    portConfigDefaults(&portCfg);
#endif
    portConfigBootSnapshotCapture(&portCfg);

    ibusMasterServiceConfigure(
        portFunctionActive(&portCfg, PORT_FUNCTION_IBUS_MASTER));

    (void)calibInit();
#if TARGET_SENSOR_SUPPORT
    if (!calibGyroCalibrationComplete()) {
        (void)calibStartBootGyro();
    }
#endif
    consoleInit();
#if !defined(SIL_HOST)
    fcPrintBanner();
#endif

    s_uartReady = uartInit();
    if (!s_uartReady) {
        FC_LOG_ERROR("UART init failed\n");
    }
    if (portFunctionActive(&portCfg, PORT_FUNCTION_ESC_SENSOR)) {
        (void)escSensorInit();
    }
    ibusMasterServiceInit();
    /*
     * Strong call keeps bridge/ibus_telemetry.c out of the archive's dead
     * member set: rx.c references ibusTelemetryProcess() weakly so RX-only
     * host fixtures can omit the bridge, and a weak undefined symbol does not
     * extract a static-archive member.  Initialization is independent of
     * PORT_FUNCTION_IBUS_MASTER.
     */
    if (!ibusTelemetryInit()) {
        FC_LOG_ERROR("IBUS telemetry init failed\n");
    }
    (void)ibusTelemetryPortInit();
#if !defined(SIL_HOST)
    mspSerialInit();
    if (portFunctionActive(&portCfg, PORT_FUNCTION_SERIAL_RX) && !rxInit()) {
        FC_LOG_ERROR("Receiver unavailable\n");
    }
    if (serialRxProviderActive(&portCfg, PORT_PROVIDER_CRSF) &&
        !crsfTelemInit(NULL)) {
        FC_LOG_ERROR("CRSF telemetry init failed\n");
    }
#endif
    if (portFunctionActive(&portCfg, PORT_FUNCTION_GNSS) &&
        !gnssUartInit(s_uartReady)) {
        FC_LOG_ERROR("GNSS UART unavailable\n");
    }
    (void)gnssInit();
    {
        gpsProvider_e provider = fcGpsProvider();

        if (provider == GPS_PROVIDER_UBLOX &&
            gpsConfig.autoConfig == 1U) {
            (void)gnssUbxInitFromParams();
            gnssSolutionSetRestart(gnssUartUbxRestart);
        } else if (provider == GPS_PROVIDER_NMEA) {
            gnssSolutionSetRestart(gnssUartNmeaRestart);
        } else {
            gnssSolutionSetRestart(NULL);
        }
    }
    positionInit(NULL);
    (void)navInit();
#if defined(SIL_HOST)
    silHostConfigure();
#endif
    altitudeInit(&s_altHold, 0);
    fwLandingDetectorReset(&s_landingDetector);
    if (!fcBridgeInit()) {
        FC_LOG_ERROR("Bridge init failed\n");
    }
    failsafeInit();
    failsafeReset();
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    /* Boot snapshot capture + frozen output plan: must run once before
     * rcOutputInit(). */
    (void)outputModelBootResolve();
#endif
    if (servoProtocolNeedsSbus() && !sbusOutputInit()) {
        FC_LOG_ERROR("SBUS output unavailable\n");
    }
    if (!rcOutputInit()) {
        FC_LOG_ERROR("PWM init failed; continuing without output writes\n");
    }
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    if (!controlInit()) {
        FC_LOG_ERROR("Control init failed\n");
    }

#if !defined(SIL_HOST)
    (void)mspSensorInit();
#endif
#if TARGET_SENSOR_SUPPORT
#if TARGET_I2C_SUPPORT && defined(TARGET_I2C_PORT) && defined(TARGET_I2C_SDA) && \
    defined(TARGET_I2C_SCL) && defined(TARGET_I2C_HZ)
    i2cReady = halI2cInit(&i2c);
#else
    i2cReady = false;
#endif
    if (i2cReady) {
        /* iNav initialises the sensors once, after the parts have finished
         * their power-on reset.  Without this settle time an MPU6050 that is
         * not yet answering would stay absent until the next reboot; the
         * runtime must not re-scan the bus to compensate. */
        platformDelayMs(100U);
        (void)sensorBusInit();
        /* The earlier rebuild ran before detection, but sensors(SENSOR_BARO)
         * gates BOXAUTOLEVEL (iNav fc_msp_box.c:283-285). */
        rcModesRebuildActiveBoxes();
    }
    baroStartCalibration();
    (void)attitudeInit();
    fcApplyCalibration();
    (void)rangefinderInit();
#endif
    s_rangefinderNextMs = platformMillis() + FC_RANGEFINDER_TASK_PERIOD_MS;
    if (adcInit != NULL && !adcInit()) {
        FC_LOG_ERROR("ADC init failed; affected channels read 0\n");
    }
    batteryInit();
#if !defined(SIL_HOST)
    if (serialRxProviderActive(&portCfg, PORT_PROVIDER_JETIEXBUS) &&
        feature(FEATURE_TELEMETRY)) {
        jetiTelemInit();
    }
#endif

    fcControlRateBind();
    (void)schedulerRegister("imu", FC_IMU_HZ,
                            SCHEDULER_PRIORITY_REALTIME, imuSlot, NULL);
    (void)schedulerRegister("sensor-slow", FC_SENSOR_SLOW_HZ,
                            SCHEDULER_PRIORITY_MEDIUM, sensorSlowSlot, NULL);
    /*
     * `nav` is registered before `control` on purpose: both are 100 Hz
     * REALTIME, the dispatcher selects the earliest deadline among overdue
     * REALTIME tasks and keeps the first match, so nav runs first in the tick
     * and control consumes the setpoint published by that same tick.
     */
    (void)schedulerRegister("nav", FC_NAV_HZ,
                            SCHEDULER_PRIORITY_REALTIME, navSlot, NULL);
    (void)schedulerRegister("control", s_controlHz,
                            SCHEDULER_PRIORITY_REALTIME, controlSlot, NULL);
    (void)schedulerRegister("serial", FC_SERIAL_HZ, SCHEDULER_PRIORITY_LOW,
                            serialSlot, NULL);
    (void)schedulerRegister("servo-trim", FC_SERVO_TRIM_HZ,
                            SCHEDULER_PRIORITY_LOW, servoTrimSlot, NULL);
    (void)schedulerRegister("battery", FC_BATTERY_HZ,
                            SCHEDULER_PRIORITY_MEDIUM, batterySlot, NULL);
    (void)schedulerRegister("telemetry", FC_TELEMETRY_HZ,
                            SCHEDULER_PRIORITY_IDLE, telemetrySlot, NULL);
    /*
     * The IBUS services are the only 1 kHz tasks; registering one makes the
     * whole scheduler run at 1 kHz (schedulerStart uses the highest rate).
     * Register each only for its own port usage, otherwise the scheduler tops
     * out at the 250 Hz IMU/attitude rate.  RX and the accessory master are
     * separate components on separate ports and separate tasks.  A standalone
     * telemetry port registers the same 1 kHz service as `ibus-telemetry`
     * when no IBUS serial RX provider is active; when an IBUS RX provider is
     * active the slot is `rx-ibus` and also runs the standalone telemetry port
     * service.
     */
    if (serialRxProviderActive(&portCfg, PORT_PROVIDER_IBUS)) {
        s_rxIbusSlotRegistered =
            schedulerRegister("rx-ibus", FC_IBUS_SERVICE_HZ,
                              SCHEDULER_PRIORITY_HIGH, rxIbusSlot, NULL);
        if (!s_rxIbusSlotRegistered) {
            FC_LOG_ERROR("IBUS RX service registration failed\n");
        }
    } else if (portFunctionActive(&portCfg, PORT_FUNCTION_TELEMETRY_IBUS)) {
        s_rxIbusSlotRegistered =
            schedulerRegister("ibus-telemetry", FC_IBUS_SERVICE_HZ,
                              SCHEDULER_PRIORITY_HIGH, rxIbusSlot, NULL);
        if (!s_rxIbusSlotRegistered) {
            FC_LOG_ERROR("IBUS telemetry service registration failed\n");
        }
    } else {
        FC_LOG_INFO("IBUS: no IBUS RX or telemetry port, task not registered\n");
    }
    if (portFunctionActive(&portCfg, PORT_FUNCTION_IBUS_MASTER)) {
        s_ibusMasterSlotRegistered =
            schedulerRegister("ibus-master", FC_IBUS_SERVICE_HZ,
                              SCHEDULER_PRIORITY_MEDIUM, ibusMasterSlot,
                              NULL);
        if (!s_ibusMasterSlotRegistered) {
            FC_LOG_ERROR("IBUS master registration failed\n");
        }
    } else {
        FC_LOG_INFO("IBUS master: no IBUS master port, task not registered\n");
    }
    if (serialRxProviderActive(&portCfg, PORT_PROVIDER_JETIEXBUS)) {
        s_rxJetiProviderActive = true;
        s_rxJetiSlotRegistered =
            schedulerRegister("rx-jeti", FC_JETI_SERVICE_HZ,
                              SCHEDULER_PRIORITY_HIGH, rxJetiSlot, NULL);
        if (!s_rxJetiSlotRegistered) {
            FC_LOG_ERROR("JETI RX service registration failed\n");
        }
    }
    (void)schedulerRegister("housekeeping", FC_HOUSEKEEPING_HZ,
                            SCHEDULER_PRIORITY_HIGH, housekeepingSlot, NULL);

    if (!rcOutputStart()) {
        FC_LOG_ERROR("PWM output start failed; outputs remain disabled\n");
    }
    if (!schedulerStart()) {
        rcOutputStop();
        for (;;) {
            platformDelayMs(1000U);
        }
    }

    schedulerRun();
}

#endif /* TARGET_FC_APP */
