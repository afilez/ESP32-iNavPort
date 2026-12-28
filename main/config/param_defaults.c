#include "param_defaults.h"

#include "config/feature_map.h"

#include "port_config_defaults.h"
#include "pwm/servo_protocol.h"

#include <limits.h>

#if defined(TARGET_PWM_MIN_US)
#define PARAM_PWM_DEFAULT_MIN_US TARGET_PWM_MIN_US
#else
#define PARAM_PWM_DEFAULT_MIN_US 1000
#endif

#if defined(TARGET_PWM_MAX_US)
#define PARAM_PWM_DEFAULT_MAX_US TARGET_PWM_MAX_US
#else
#define PARAM_PWM_DEFAULT_MAX_US 2000
#endif

/* Target-provided MAG install defaults.  The selected target header supplies
 * these; the zero fallbacks keep host/test builds without a target compiling.
 * No board-specific rotation is known, so the values stay at iNav's defaults. */
#ifndef TARGET_MAG_ALIGN
#define TARGET_MAG_ALIGN 0
#endif
#ifndef TARGET_MAG_ALIGN_ROLL
#define TARGET_MAG_ALIGN_ROLL 0
#endif
#ifndef TARGET_MAG_ALIGN_PITCH
#define TARGET_MAG_ALIGN_PITCH 0
#endif
#ifndef TARGET_MAG_ALIGN_YAW
#define TARGET_MAG_ALIGN_YAW 0
#endif

/*
 * Target-selected battery/ADC defaults.  A target without ADC capability
 * (FC_S3_GY87 today) sets these to NONE so no build can select a nonexistent
 * channel.
 */
#ifndef TARGET_VBAT_ADC_CHANNEL_DEFAULT
#define TARGET_VBAT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_CURRENT_ADC_CHANNEL_DEFAULT
#define TARGET_CURRENT_ADC_CHANNEL_DEFAULT 0
#endif
#ifndef TARGET_VBAT_METER_TYPE_DEFAULT
#define TARGET_VBAT_METER_TYPE_DEFAULT 0
#endif
#ifndef TARGET_CURRENT_METER_TYPE_DEFAULT
#define TARGET_CURRENT_METER_TYPE_DEFAULT 0
#endif
#ifndef TARGET_ACC_HARDWARE_DEFAULT
#define TARGET_ACC_HARDWARE_DEFAULT 1
#endif
#ifndef TARGET_BARO_HARDWARE_DEFAULT
#define TARGET_BARO_HARDWARE_DEFAULT 1
#endif
#ifndef TARGET_MAG_HARDWARE_DEFAULT
#define TARGET_MAG_HARDWARE_DEFAULT 1
#endif
#ifndef TARGET_PITOT_HARDWARE_DEFAULT
#define TARGET_PITOT_HARDWARE_DEFAULT 6
#endif
#ifndef TARGET_RANGEFINDER_HARDWARE_DEFAULT
#define TARGET_RANGEFINDER_HARDWARE_DEFAULT 0
#endif
#ifndef TARGET_OPFLOW_HARDWARE_DEFAULT
#define TARGET_OPFLOW_HARDWARE_DEFAULT 0
#endif
#ifndef TARGET_FEATURE_LED_STRIP_DEFAULT
#define TARGET_FEATURE_LED_STRIP_DEFAULT 1
#endif
#ifndef TARGET_FEATURE_STATUS_LED_DEFAULT
#define TARGET_FEATURE_STATUS_LED_DEFAULT 1
#endif
#ifndef TARGET_FEATURE_MASK_DEFAULT
#define TARGET_FEATURE_MASK_DEFAULT FEATURE_LOCAL_DEFAULT
#endif

#define MODE_CONDITION(n, boxValue, auxValue, startValue, endValue) \
    { "mode_activation_" #n "_box",   PARAM_DEF_U8, (boxValue),   0, 255, "-" }, \
    { "mode_activation_" #n "_aux",   PARAM_DEF_U8, (auxValue),   0, 11,  "-" }, \
    { "mode_activation_" #n "_start", PARAM_DEF_U8, (startValue), 0, 48,  "-" }, \
    { "mode_activation_" #n "_end",   PARAM_DEF_U8, (endValue),   0, 48,  "-" },

const paramDefault_t g_paramDefaults[] = {
    { "att_kp",        PARAM_DEF_Q16, 13107, INT32_MIN, INT32_MAX, "-" },
    { "att_ki",        PARAM_DEF_Q16, 328,   INT32_MIN, INT32_MAX, "-" },
    { "att_accel_lpf", PARAM_DEF_Q15, 7282,  INT32_MIN, INT32_MAX, "ratio" },
    { "att_yaw_ref",   PARAM_DEF_I32, 0,     -18000,    18000,     "cdeg" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    /*
     * C4 magnetometer calibration, O5 rate PID gains and the mixer table.
     * The host console fixture defines PARAM_DEFAULTS_NO_MIXER and pins its
     * expected "get" listing to the four attitude entries plus the serial-port
     * block below, so every later module addition shares that guard.
     */
    /*
     * IMU part selection: 0 auto (WHO_AM_I), 1 MPU6050, 2 MPU6500,
     * 3 ICM20602. Persisted by C2 with the rest of the table.
     */
    { "imu_type",      PARAM_DEF_U8,  0,     0,         3,          "-" },
    { "gyro_bias_x",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "dps" },
    { "gyro_bias_y",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "dps" },
    { "gyro_bias_z",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "dps" },
    { "accel_ofs_x",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "g" },
    { "accel_ofs_y",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "g" },
    { "accel_ofs_z",   PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "g" },
    { "accel_scale_x", PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
    { "accel_scale_y", PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
    { "accel_scale_z", PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
#endif
    /*
     * Runtime serial-port configuration.  The build-time TARGET supplies the
     * defaults through port_config_defaults.h; 0 baud means auto and resolves
     * back to the target rate.
     *
     * This block is deliberately outside PARAM_DEFAULTS_NO_MIXER: it is port
     * configuration, not mixer data, and the host console fixture needs the
     * enum-valued entries to exercise the `Allowed values:` path.  The guard is
     * re-opened below so the remaining entries stay out of that fixture.
     */
    { "serial_port_0_function", PARAM_DEF_U8, PORT_CFG_PORT0_FUNCTION, 0, 255, "-" },
    { "serial_port_1_function", PARAM_DEF_U8, PORT_CFG_PORT1_FUNCTION, 0, 255, "-" },
    { "serial_port_2_function", PARAM_DEF_U8, PORT_CFG_PORT2_FUNCTION, 0, 255, "-" },
    { "serial_port_0_baud", PARAM_DEF_I32, PORT_CFG_PORT0_BAUD, 0, 10000000, "bps" },
    { "serial_port_1_baud", PARAM_DEF_I32, PORT_CFG_PORT1_BAUD, 0, 10000000, "bps" },
    { "serial_port_2_baud", PARAM_DEF_I32, PORT_CFG_PORT2_BAUD, 0, 10000000, "bps" },
    { "serialrx_provider", PARAM_DEF_U8, PORT_CFG_SERIALRX_PROVIDER, 0, 255, "-" },
    { "serialrx_uart", PARAM_DEF_U8, PORT_CFG_SERIALRX_UART, 0, 255, "-" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    /*
     * Runtime PWM pulse range in microseconds.  The stored range is wider
     * than the valid 500..2500 window on purpose: pwmOutputSetRange() rejects
     * an invalid stored pair instead of paramSet() silently clamping it.
     */
    { "pwm_min_us", PARAM_DEF_I32, PARAM_PWM_DEFAULT_MIN_US, 0, 65535, "us" },
    { "pwm_max_us", PARAM_DEF_I32, PARAM_PWM_DEFAULT_MAX_US, 0, 65535, "us" },
    /*
     * H6 onboard WS2812 status LED.  led_enable is an on/off flag and
     * led_brightness scales each RGB channel; both are persisted by C2 with
     * the rest of the table.  The LED is a single device on GPIO8, so there is
     * no length or chain parameter.
     */
    { "led_enable",     PARAM_DEF_U8, 1,  0, 1,   "-" },
    { "led_brightness", PARAM_DEF_U8, 64, 0, 255, "-" },
    /*
     * RC mode activation table (iNav rc_modes).  permanentId 255 marks an
     * unused slot; aux 0 is channel 5.  Steps are 25 us from 900 us.  The
     * manual-first default binds ARM only: no attitude or nav box is active
     * at power-on, so the output layer stays in MANUAL until a condition is
     * configured explicitly.
     */
    { "mode_operator",  PARAM_DEF_U8,  0,  0, 1,   "-" },
    MODE_CONDITION(1,  0,   0, 24, 48)
    MODE_CONDITION(2,  255, 0, 0,  0)
    MODE_CONDITION(3,  255, 0, 0,  0)
    MODE_CONDITION(4,  255, 0, 0,  0)
    MODE_CONDITION(5,  255, 0, 0,  0)
    MODE_CONDITION(6,  255, 0, 0,  0)
    MODE_CONDITION(7,  255, 0, 0,  0)
    MODE_CONDITION(8,  255, 0, 0,  0)
    MODE_CONDITION(9,  255, 0, 0,  0)
    MODE_CONDITION(10, 255, 0, 0,  0)
    MODE_CONDITION(11, 255, 0, 0,  0)
    MODE_CONDITION(12, 255, 0, 0,  0)
    /*
     * O4 failsafe configuration, iNav fc/settings.yaml:784-846 names and
     * ranges.  Defaults follow the iNav values, including the 5 ds (500 ms)
     * link-loss and recovery delays.
     */
    { "failsafe_delay",                  PARAM_DEF_U8,  5,    0,   200,  "ds" },
    { "failsafe_recovery_delay",         PARAM_DEF_U8,  5,    0,   200,  "ds" },
    { "failsafe_off_delay",              PARAM_DEF_U8,  200,  0,   200,  "ds" },
    { "failsafe_throttle_low_delay",     PARAM_DEF_I32, 0,    0,   300,  "ds" },
    { "failsafe_procedure",              PARAM_DEF_U8,  0,    0,   3,    "-" },
    { "failsafe_stick_threshold",        PARAM_DEF_I32, 50,   0,   500,  "-" },
    { "failsafe_fw_roll_angle",          PARAM_DEF_I32, -200, -800, 800, "ddeg" },
    { "failsafe_fw_pitch_angle",         PARAM_DEF_I32, 100,  -800, 800, "ddeg" },
    { "failsafe_fw_yaw_rate",            PARAM_DEF_I32, -45,  -1000, 1000, "dps" },
    { "failsafe_min_distance",           PARAM_DEF_I32, 0,    0,   65000, "cm" },
    { "failsafe_min_distance_procedure", PARAM_DEF_U8,  1,    0,   3,    "-" },
    { "failsafe_mission_delay",          PARAM_DEF_I32, 0,    -1,  600,  "s" },
    { "fixed_wing_auto_arm",           PARAM_DEF_U8,  0,   0,   1,    "-" },
    { "disarm_always",                 PARAM_DEF_U8,  1,   0,   1,    "-" },
    { "switch_disarm_delay",           PARAM_DEF_U16, 250, 0, 1000, "ms" },
    /*
     * iNav Configurator boot probe.  PG_GENERAL_SETTINGS 1019
     * (parameter_group_ids.h:109); settings.yaml:1512-1519 declares it U8
     * 0..99, default 0.  Appended so the previous table stays a prefix of the
     * stored blob (see paramVersion()).
     */
    { "applied_defaults", PARAM_DEF_U8, 0, 0, 99, "-" },
    /*
     * Battery configuration (r50).  Two iNav parameter groups are appended as
     * two contiguous runs so pgRegistryParamRange() can advertise each one:
     * PG_BATTERY_METERS_CONFIG 45 first, then PG_BATTERY_PROFILES 11
     * (tools/reference/inav-7.1.0-rc1/src/main/fc/settings.yaml:897-1040,
     * src/main/config/parameter_group_ids.h:30,66).
     *
     * Only the meter selection, the ADC channel selection and the
     * calibration/threshold values are stored.  The parameter table is the
     * writable owner; batteryMetersConfig is a runtime projection.
     *
     * Appended after applied_defaults so earlier indexes stay stable for the
     * parameter-prefix migration.  The row count changes, so a v33 blob from
     * before this block is rejected as a whole (no migration path).
     */
    { "vbat_meter_type",        PARAM_DEF_U8,  TARGET_VBAT_METER_TYPE_DEFAULT,
      0, 2, "-" },
    { "vbat_scale",             PARAM_DEF_U16, 1076, 0, 65535,       "-" },
    { "current_meter_scale",    PARAM_DEF_I32, 376, -10000, 10000,   "-" },
    { "current_meter_offset",   PARAM_DEF_I32, 1, -32768, 32767,     "mV" },
    { "current_meter_type",     PARAM_DEF_U8,  TARGET_CURRENT_METER_TYPE_DEFAULT,
      0, 5, "-" },
    { "bat_voltage_src",        PARAM_DEF_U8,  0, 0,     1,          "-" },
    { "vbat_adc_channel",       PARAM_DEF_U8, TARGET_VBAT_ADC_CHANNEL_DEFAULT,
      0, 2, "-" },
    { "current_adc_channel",    PARAM_DEF_U8, TARGET_CURRENT_ADC_CHANNEL_DEFAULT,
      0, 2, "-" },
    { "bat_cells",              PARAM_DEF_U8,  0, 0,     12,         "-" },
    { "vbat_cell_detect_voltage", PARAM_DEF_U16, 425, 100, 500,      "0.01V" },
    { "vbat_max_cell_voltage",  PARAM_DEF_U16, 420, 100, 500,        "0.01V" },
    { "vbat_min_cell_voltage",  PARAM_DEF_U16, 330, 100, 500,        "0.01V" },
    { "vbat_warning_cell_voltage", PARAM_DEF_U16, 350, 100, 500,     "0.01V" },
    { "battery_capacity",       PARAM_DEF_U32, 0, 0, 2147483647,      "-" },
    { "battery_capacity_warning", PARAM_DEF_U32, 0, 0, 2147483647,    "-" },
    { "battery_capacity_critical", PARAM_DEF_U32, 0, 0, 2147483647,   "-" },
    { "battery_capacity_unit",  PARAM_DEF_U8,  0, 0,     1,          "-" },
    /*
     * Sensor hardware selection (r52).  The Configurator's Sensors page polls
     * these through MSP2_COMMON_SETTING_INFO; the ids are iNav's
     * accelerationSensor_e, baroSensor_e, magSensor_e and pitotSensor_e
     * (tools/reference/inav-7.1.0-rc1/src/main/sensors/acceleration.h:35-49, barometer.h:24-37,
     * compass.h:29-46, pitotmeter.h:31-40).  i2c_speed is iNav's I2CSpeed
     * index (tools/reference/inav-7.1.0-rc1/src/main/drivers/bus_i2c.h:31-34), not a raw Hz value:
     * 0 = 400 kHz, 1 = 800 kHz, 2 = 100 kHz, 3 = 200 kHz.
     *
     * Appended as one contiguous block after the battery parameters, so the
     * previous table stays a prefix of the stored blob and paramVersion()
     * stays 9.
     */
    { "acc_hardware",         PARAM_DEF_U8, TARGET_ACC_HARDWARE_DEFAULT, 0, 255, "-" },
    { "baro_hardware",        PARAM_DEF_U8, TARGET_BARO_HARDWARE_DEFAULT, 0, 255, "-" },
    { "mag_hardware",         PARAM_DEF_U8, TARGET_MAG_HARDWARE_DEFAULT, 0, 255, "-" },
    { "pitot_hardware",       PARAM_DEF_U8, TARGET_PITOT_HARDWARE_DEFAULT, 0, 255, "-" },
    { "rangefinder_hardware", PARAM_DEF_U8, TARGET_RANGEFINDER_HARDWARE_DEFAULT, 0, 255, "-" },
    { "opflow_hardware",      PARAM_DEF_U8, TARGET_OPFLOW_HARDWARE_DEFAULT, 0, 255, "-" },
    { "i2c_speed",            PARAM_DEF_U8, 0, 0, 3,   "-" },
    /*
     * Receiver-page configuration (r60).  rssi_channel mirrors iNav's
     * RX_CONFIG 0..MAX_SUPPORTED_RC_CHANNEL_COUNT with 0 = disabled
     * (rx/rx.h:88, settings.yaml:634-638).  The four rcmap rows were removed
     * in favour of the runtime channel map; MSP_RX_MAP keeps its handler and
     * Task C1 rewrites it onto rxInputConfig.channelMap.
     * failsafe_throttle is iNav's battery-profile value, PWM_RANGE_MIN..MAX
     * (settings.yaml:1050-1057) and is new here; it shares the failsafe_
     * prefix with PG 1 but is owned by the local rx_display group 2011 by
     * exact name (pg_registry.c).
     *
     * Appended after i2c_speed, one contiguous run, so the earlier table
     * stays a prefix and the blob gains two values (storage version 11).
     */
    { "rssi_channel",     PARAM_DEF_U8,  0,    0,    18,   "-" },
    { "failsafe_throttle", PARAM_DEF_U16, 1000, 1000, 2000, "us" },
    /*
     * M5 dynamic gyro notch (r63).  Names, defaults and bounds are iNav 7.1.0-RC1
     * src/main/fc/settings.yaml:272-304:
     *   dynamic_gyro_notch_enabled  bool  ON
     *   dynamic_gyro_notch_q        U16   120 1..1000   (Q * 100)
     *   dynamic_gyro_notch_min_hz   U16   50  30..250
     *   dynamic_gyro_notch_mode     2D|3D_* (lookup table, see param.c)
     *   dynamic_gyro_notch_3d_q     U16   200 1..1000   (Q * 100)
     *
     * iNav derives the upper analysis frequency from the FFT sampling rate
     * instead of storing a setting, so maxHz stays GYRO_ANALYSIS_MAX_HZ and
     * peakCount stays GYRO_NOTCH_PEAK_COUNT.  The secondary 3D notch is not
     * implemented yet (m5-gyro-analysis.md section 9), so the mode and 3D Q
     * values are stored for iNav/Configurator parity but have no runtime
     * effect in this milestone.
     *
     * Appended after failsafe_throttle, inside the existing mixer guard, so
     * the reduced console fixture keeps its pinned listing.
     */
    { "dynamic_gyro_notch_enabled", PARAM_DEF_U8,  1,   0,   1,    "-" },
    { "dynamic_gyro_notch_q",       PARAM_DEF_U16, 120, 1,   1000, "-" },
    { "dynamic_gyro_notch_min_hz",  PARAM_DEF_U16, 50,  30,  250,  "Hz" },
    { "dynamic_gyro_notch_mode",    PARAM_DEF_U8,  0,   0,   7,    "-" },
    { "dynamic_gyro_notch_3d_q",    PARAM_DEF_U16, 200, 1,   1000, "-" },
    /*
     * LED strip scalars (r65b).  ledstrip_length is a read-only mirror: the
     * length is derived from the LED configuration (iNav updateLedCount), and
     * the value is kept here only so an older blob still has its slot.  iNav
     * The legacy tree keeps the length compile-time at LED_MAX_STRIP_LENGTH and only
     * exposes ledstrip_visual_beeper for PG_LED_STRIP_CONFIG
     * (src/main/fc/settings.yaml:3101-3108).  The 128 ledConfig records, 16 HSV
     * colours and 45 mode-colour indexes live in the C2 LED block
     * (main/led/led_config.c), not in this table.
     *
     * feature_led_strip replaces the iNav featureConfig bit 16
     * (src/main/fc/config.h:68) and is also read by the reduced console
     * fixture's `feature` tests, so it stays outside PARAM_DEFAULTS_NO_MIXER at
     * its original position; the other two scalars remain guarded.
     */
#endif
    { "feature_led_strip",      PARAM_DEF_U8,  TARGET_FEATURE_LED_STRIP_DEFAULT,   0,   1,   "-" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    { "ledstrip_length",        PARAM_DEF_U8,  1,   1,   128, "-" },
    { "ledstrip_visual_beeper", PARAM_DEF_U8,  0,   0,   1,   "-" },
    /*
     * Back-up serial receiver instance (r73), PG 2013 rx2.  The three names
     * and the receiver_type / serial_rx value tables come from the local iNav
     * fork (src/main/fc/settings.yaml:25,808-935).  Only the fork fields this
     * firmware can honour are appended: the UART binding is not a setting
     * because the back-up instance is resolved from the serial usage table
     * (a second FUNCTION_RX_SERIAL port), and serialrx_inverted_rx2 is left
     * out because the protocol rate and frame format are provider-fixed.
     *
     * receiver2_type: 0 NONE (disabled), 1 SERIAL (enabled), 2 MSP and
     * 3 SIM (SITL) are stored for fork parity but leave the back-up instance
     * idle.  serialrx_provider_rx2 reuses the serial_rx table of
     * serialrx_provider.  failsafe_channel_rx2 is a 0-based channel index,
     * matching the fork; the _rx2 window bounds are appended at the table tail.
     *
     * Appended last, inside the existing mixer guard, so every earlier index
     * stays stable (append-only rule) and the reduced console fixture keeps
     * its pinned listing.  C2 stores the values twice: inside the parameter
     * payload and again in the 12-byte rx2 block (storage version 14).
     */
    { "receiver2_type",        PARAM_DEF_U8, 0, 0,  3,  "-" },
    { "serialrx_provider_rx2", PARAM_DEF_U8, 0, 0,  255, "-" },
    { "failsafe_channel_rx2",  PARAM_DEF_U8, 0, 0,  16, "-" },
    /*
     * Annunciation features (r70).  These are explicit PROJECT EXTENSIONS:
     * iNav 7.1.0-RC1 keeps the beeper and the indicator LED as TARGET features, not
     * runtime featureConfig bits.  featureConfig_e (src/main/fc/config.h:40-71)
     * has FEATURE_LED_STRIP (bit 16) but no FEATURE_BEEPER and no
     * FEATURE_STATUS_LED, and each target owns the pins through BEEPER /
     * BEEPER_PIN plus TIM_USE_BEEPER (for example
     * src/main/target/MATEKF405TE/target.h:32, target.c:43) and through LED0
     * (src/main/target/AIKONF4/target.h:26).  Promoting both to configuration
     * features lets the firmware hand their pins back to the PWM pool.
     *
     * feature_beeper: 0 disables the beeper and releases beeper_pin.  1 owns
     * beeper_pin, but the current board has no beeper, so enabling while
     * beeper_pin is 255 is reported as an error instead of a silent ACK.
     * beeper_pin: 255 = unbound.  feature_status_led: the discrete indicator
     * LED on the target's status-LED pin, not the
     * WS2812 pixel-0 path owned by led_enable/feature_led_strip.
     *
     * Appended last, inside the existing mixer guard, so every earlier index
     * stays stable (append-only rule).  Storage v15 stores these three a second
     * time in a 12-byte block so a corrupt block resets only the three values.
     * beeper_pin stays guarded; the two feature flags sit outside the guard at
     * their original position so the reduced console fixture's `feature` tests
     * can reach them, and the firmware order is unchanged.
     */
#endif
    { "feature_beeper",     PARAM_DEF_U8, 0,   0, 1,   "-" },
    { "feature_status_led", PARAM_DEF_U8, TARGET_FEATURE_STATUS_LED_DEFAULT,   0, 1,   "-" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    { "beeper_pin",         PARAM_DEF_U8, 255, 0, 255, "-" },
    /*
     * iNav 7.1.0-RC1 PG_RX_CONFIG.receiver_type (src/main/rx/rx.h:112,
     * src/main/fc/settings.yaml:24,608-616).  Appended last for a safe
     * parameter-prefix migration: old storage blobs keep every earlier index.
     * NONE=0, SERIAL=1, MSP=2, SIM=3; only SERIAL has a serial backend here.
     * The default is target-derived, like iNav's DEFAULT_RX_TYPE.
     */
    { "receiver_type",      PARAM_DEF_U8, PORT_CFG_DEFAULT_RX_TYPE, 0, 3, "-" },
    /*
     * iNav servoMixer_t.conditionId per mixer rule.  -1 means "always"; a
     * value 0..63 names a logic condition that must evaluate true for the rule
     * to act.  Appended as one block after receiver_type so every earlier index
     * stays stable for parameter-prefix migration of old storage blobs.
     */
    /*
     * iNav 8.0 settings.yaml:1380 PG_MIXER_PROFILE member (bool, OFF by
     * default).  Stored in mixerProfiles[].mixer_config.motorDirectionInverted,
     * the byte that used to be the explicit pad, so the PG 20 wire size and the
     * v20 storage layout are unchanged.
     */
    { "motor_direction_inverted", PARAM_DEF_U8, 0, 0, 1, "-" },
#endif
    /*
     * iNav PG_BOARD_ALIGNMENT (settings.yaml:875-892), PG_COMPASS_CONFIG
     * (:492-497, :555-572) and PG_GPS_CONFIG (:1615-1670).  Appended after the
     * mixer guard so every earlier index stays stable; the six alignment angles
     * are in 0.1 degree.  The remaining iNav 8.0 GPS settings are appended at
     * the table tail instead, so every index above stays put.
     */
    { "align_board_roll",  PARAM_DEF_I32, 0,  -1800, 3600, "cdeg" },
    { "align_board_pitch", PARAM_DEF_I32, 0,  -1800, 3600, "cdeg" },
    { "align_board_yaw",   PARAM_DEF_I32, 0,  -1800, 3600, "cdeg" },
    { "align_mag",         PARAM_DEF_U8,  TARGET_MAG_ALIGN, 0, 8, "-" },
    { "align_mag_roll",    PARAM_DEF_I32, TARGET_MAG_ALIGN_ROLL,  -1800, 3600, "cdeg" },
    { "align_mag_pitch",   PARAM_DEF_I32, TARGET_MAG_ALIGN_PITCH, -1800, 3600, "cdeg" },
    { "align_mag_yaw",     PARAM_DEF_I32, TARGET_MAG_ALIGN_YAW,   -1800, 3600, "cdeg" },
    { "gps_provider",      PARAM_DEF_U8,  0,  0, 3, "-" },
    { "gps_sbas_mode",     PARAM_DEF_U8,  6,  0, 6, "-" },
    { "gps_auto_config",   PARAM_DEF_U8,  1,  0, 1, "-" },
    { "gps_auto_baud",     PARAM_DEF_U8,  1,  0, 1, "-" },
    { "gps_ublox_use_galileo", PARAM_DEF_U8, 0, 0, 1, "-" },
    { "gps_ublox_use_beidou",  PARAM_DEF_U8, 0, 0, 1, "-" },
    { "gps_ublox_use_glonass", PARAM_DEF_U8, 0, 0, 1, "-" },
    { "gps_ublox_nav_hz",  PARAM_DEF_U8,  10, 5, 200, "-" },
    /*
     * Output/PWM block (iNav 7.1.0-RC1 settings.yaml:753-776, 1239-1245).  Appended
     * at the tail and outside the mixer guard so the reduced console fixture
     * (PARAM_DEFAULTS_NO_MIXER) still sees them.  motor_pwm_protocol defaults
     * to STANDARD here, a deliberate deviation from iNav's ONESHOT125: this
     * firmware only implements STANDARD, see docs/archive/fc/requirements-output-feature.md.
     * Values follow the settings.yaml:31-32 table order, so DSHOT600 is 6.
     */
    { "motor_pwm_protocol", PARAM_DEF_U8,  0,     0,     6,     "-" },
    { "motor_pwm_rate",     PARAM_DEF_U16, 16000, 50,    32000, "Hz" },
    { "servo_pwm_rate",     PARAM_DEF_U16, 50,    50,    498,   "Hz" },
    { "min_command",        PARAM_DEF_U16, 1000,  0,     2000,  "us" },
    { "max_throttle",       PARAM_DEF_U16, 1850,  1000,  2000,  "us" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    /*
     * iNav 8.0 settings.yaml PG_CONTROL_RATE_PROFILES (settings.yaml:1493-1645).
     * These are the CLI names of the active control-rate profile; the PG 12
     * record is the persisted copy and controlrate_profile.c keeps the two in
     * step.  Ranges and defaults are the iNav ones (ROLL_PITCH_RATE 4..180,
     * MANUAL_RATE 0..100, rate dynamics 25..175 / 10..95 / 0..95).
     */
    { "thr_mid",             PARAM_DEF_I32, 50,    0,    100,   "-" },
    { "thr_expo",            PARAM_DEF_I32, 0,     0,    100,   "-" },
    { "tpa_rate",            PARAM_DEF_I32, 0,     0,    100,   "-" },
    { "tpa_breakpoint",      PARAM_DEF_I32, 1500,  1000, 2000,  "us" },
    { "tpa_on_yaw",          PARAM_DEF_I32, 0,     0,    1,     "-" },
    { "fw_tpa_time_constant", PARAM_DEF_I32, 1500, 0,    5000,  "ms" },
    { "rc_expo",             PARAM_DEF_I32, 70,    0,    100,   "-" },
    { "rc_yaw_expo",         PARAM_DEF_I32, 20,    0,    100,   "-" },
    { "roll_rate",           PARAM_DEF_I32, 20,    4,    180,   "deg/s" },
    { "pitch_rate",          PARAM_DEF_I32, 20,    4,    180,   "deg/s" },
    { "yaw_rate",            PARAM_DEF_I32, 20,    1,    180,   "deg/s" },
    { "manual_rc_expo",      PARAM_DEF_I32, 35,    0,    100,   "-" },
    { "manual_rc_yaw_expo",  PARAM_DEF_I32, 20,    0,    100,   "-" },
    { "manual_roll_rate",    PARAM_DEF_I32, 100,   0,    100,   "-" },
    { "manual_pitch_rate",   PARAM_DEF_I32, 100,   0,    100,   "-" },
    { "manual_yaw_rate",     PARAM_DEF_I32, 100,   0,    100,   "-" },
    { "fpv_mix_degrees",     PARAM_DEF_I32, 0,     0,    50,    "deg" },
    { "rate_dynamics_center_sensitivity", PARAM_DEF_I32, 100, 25, 175, "-" },
    { "rate_dynamics_end_sensitivity",    PARAM_DEF_I32, 100, 25, 175, "-" },
    { "rate_dynamics_center_correction",  PARAM_DEF_I32, 10,  10, 95,  "-" },
    { "rate_dynamics_end_correction",     PARAM_DEF_I32, 10,  10, 95,  "-" },
    { "rate_dynamics_center_weight",      PARAM_DEF_I32, 0,   0,  95,  "-" },
    { "rate_dynamics_end_weight",         PARAM_DEF_I32, 0,   0,  95,  "-" },
#endif

    /* iNav settings.yaml looptime / tz_offset / tz_automatic_dst.  Appended at
     * the end so an older storage blob stays a strict prefix of the value
     * array (storage.c storedParamCount()).  looptime is the control step in
     * microseconds; the project default is 5000 us = 200 Hz (iNav's table
     * default is 500 us = 2 kHz; the user can pick any step the scheduler
     * accepts). */
    { "looptime",            PARAM_DEF_U16, 5000,  0,     9000,  "us" },
    { "tz_offset",           PARAM_DEF_I32, 0,     -720,  840,   "min" },
    { "tz_automatic_dst",    PARAM_DEF_U8,  0,     0,     2,     "-" },
    /* Read by main/control/control.c but never present in the table, so the
     * angle loop always fell back to its compiled default.  iNav has no
     * same-named setting; the level gain lives in mc_p_level/fw_p_level. */
    { "angle_kp",            PARAM_DEF_Q16, 262144, 0,   INT32_MAX, "-" },
    /* iNav PG_FEATURE_CONFIG enabledFeatures, one runtime bitfield. */
    { "feature_mask",        PARAM_DEF_U32, TARGET_FEATURE_MASK_DEFAULT, 0,
      INT32_MAX, "-" },
    /*
     * iNav 8.0 PG_RC_CONTROLS_CONFIG and PG_RX_CONFIG (settings.yaml:1943-1953,
     * 757-766).  Appended so an older blob's parameter payload stays a strict
     * prefix.  airmode_type is the CLI view of
     * rcControlsConfig.airmodeHandlingType; rx_min_usec is the lower end of
     * the pulse-validity window.
     */
    { "airmode_type",        PARAM_DEF_U8,  0,     0,     2,     "-" },
    { "airmode_throttle_threshold", PARAM_DEF_U16, 1150, 1000, 2000, "us" },
    { "rx_min_usec",         PARAM_DEF_U16, 885,   750,   2250,  "us" },
    /*
     * iNav 8.0 PG_SERVO_CONFIG servo_autotrim_rotation_limit
     * (settings.yaml:1487-1491): total rotation below which the continuous
     * FW_AUTOTRIM variant may step the servo midpoints, deg/s.
     */
    { "servo_autotrim_rotation_limit", PARAM_DEF_U8, 15, 1, 60, "deg/s" },
    /* iNav 8.0 settings.yaml:2434-2438 pid_type; AUTO is enum index 3. */
    { "pid_type",            PARAM_DEF_U8,  3,     0,     3,     "-" },
    /* iNav 8.0 settings.yaml:2478-2493 and :2197-2200, PG_PID_PROFILE. */
    { "fw_iterm_lock_time_max_ms", PARAM_DEF_U16, 500, 100, 1000, "ms" },
    { "fw_iterm_lock_rate_threshold", PARAM_DEF_U8, 40, 10, 100, "%" },
    { "fw_iterm_lock_engage_threshold", PARAM_DEF_U8, 10, 5, 25, "%" },
    { "pid_iterm_limit_percent", PARAM_DEF_U16, 33, 0, 200, "%" },
    /*
     * iNav 8.0 settings.yaml:2122-2152, 2445-2478, PG_PID_PROFILE: the
     * fixed-wing level controller.  fw_p_level/fw_i_level/fw_d_level are the
     * PID_LEVEL P/I/D fields of the fixed-wing bank; here they are C1
     * parameters because pidProfile_t carries only the three rate axes.
     * max_angle_inclination_rll/pit are authoritative for
     * pidProfiles[].max_angle_inclination[].  fw_level_pitch_gain is exposed
     * for the AUTO LEVEL TRIM integration (task 6.2) and is not read yet.
     */
    { "fw_p_level",                PARAM_DEF_U8,  20,  0,  255, "-" },
    { "fw_i_level",                PARAM_DEF_U8,  5,   0,  255, "Hz" },
    { "fw_d_level",                PARAM_DEF_U8,  75,  0,  100, "%" },
    { "max_angle_inclination_rll", PARAM_DEF_U16, 450, 100, 900, "ddeg" },
    { "max_angle_inclination_pit", PARAM_DEF_U16, 450, 100, 900, "ddeg" },
    { "fw_level_pitch_gain",       PARAM_DEF_U8,  5,   0,  20,  "-" },
    { "fw_level_pitch_trim",       PARAM_DEF_I32, 0,  -10, 10,  "deg" },
    /*
     * iNav 8.0 settings.yaml:1960-2160, PG_PID_PROFILE bank_mc/bank_fw.  The
     * default and range of every row are the settings.yaml values; the bank
     * stores them through pidGainFromWire() so MSP2_PID round-trips the same
     * wire byte.  mc_cd_* is the bank FF field (settings.yaml mc_cd_*).
     */
    { "mc_p_pitch",                PARAM_DEF_U8,  40,  0,  255, "-" },
    { "mc_i_pitch",                PARAM_DEF_U8,  30,  0,  255, "-" },
    { "mc_d_pitch",                PARAM_DEF_U8,  23,  0,  255, "-" },
    { "mc_cd_pitch",               PARAM_DEF_U8,  60,  0,  255, "-" },
    { "mc_p_roll",                 PARAM_DEF_U8,  40,  0,  255, "-" },
    { "mc_i_roll",                 PARAM_DEF_U8,  30,  0,  255, "-" },
    { "mc_d_roll",                 PARAM_DEF_U8,  23,  0,  255, "-" },
    { "mc_cd_roll",                PARAM_DEF_U8,  60,  0,  255, "-" },
    { "mc_p_yaw",                  PARAM_DEF_U8,  85,  0,  255, "-" },
    { "mc_i_yaw",                  PARAM_DEF_U8,  45,  0,  255, "-" },
    { "mc_d_yaw",                  PARAM_DEF_U8,  0,   0,  255, "-" },
    { "mc_cd_yaw",                 PARAM_DEF_U8,  60,  0,  255, "-" },
    { "mc_p_level",                PARAM_DEF_U8,  20,  0,  255, "-" },
    { "mc_i_level",                PARAM_DEF_U8,  15,  0,  255, "Hz" },
    { "mc_d_level",                PARAM_DEF_U8,  75,  0,  100, "%" },
    { "fw_p_pitch",                PARAM_DEF_U8,  5,   0,  255, "-" },
    { "fw_i_pitch",                PARAM_DEF_U8,  7,   0,  255, "-" },
    { "fw_d_pitch",                PARAM_DEF_U8,  0,   0,  255, "-" },
    { "fw_ff_pitch",               PARAM_DEF_U8,  50,  0,  255, "-" },
    { "fw_p_roll",                 PARAM_DEF_U8,  5,   0,  255, "-" },
    { "fw_i_roll",                 PARAM_DEF_U8,  7,   0,  255, "-" },
    { "fw_d_roll",                 PARAM_DEF_U8,  0,   0,  255, "-" },
    { "fw_ff_roll",                PARAM_DEF_U8,  50,  0,  255, "-" },
    { "fw_p_yaw",                  PARAM_DEF_U8,  6,   0,  255, "-" },
    { "fw_i_yaw",                  PARAM_DEF_U8,  10,  0,  255, "-" },
    { "fw_d_yaw",                  PARAM_DEF_U8,  0,   0,  255, "-" },
    { "fw_ff_yaw",                 PARAM_DEF_U8,  60,  0,  255, "-" },
    { "fw_reference_airspeed",     PARAM_DEF_U16, 1500, 300, 6000, "cm/s" },
    { "fw_turn_assist_yaw_gain",   PARAM_DEF_Q16, 65536, 0, 131072, "-" },
    { "fw_turn_assist_pitch_gain", PARAM_DEF_Q16, 65536, 0, 131072, "-" },
    { "fw_yaw_iterm_freeze_bank_angle", PARAM_DEF_U16, 0, 0, 90, "deg" },
    /* iNav PG_PID_AUTOTUNE (settings.yaml:2501-2518); consumed by P7. */
    { "fw_autotune_min_stick",     PARAM_DEF_U8,  50,  0,  100, "%" },
    { "fw_autotune_rate_adjustment", PARAM_DEF_U8, 2,  0,  2,   "-" },
    { "fw_autotune_max_rate_deflection", PARAM_DEF_U8, 80, 50, 100, "%" },
    /* iNav PG_NAV_CONFIG fw.* (settings.yaml:3083-3105); consumed by P8/P10. */
    { "fw_min_throttle_down_pitch", PARAM_DEF_U16, 0, 0, 450, "ddeg" },
    { "fw_loiter_direction",       PARAM_DEF_U8,  0,   0,  2,   "-" },
    /* iNav PG_NAV_CONFIG fw.* altitude/navigation group (task 8.1/8.4). */
    { "nav_fw_auto_climb_rate", PARAM_DEF_U16, 500, 10, 2000, "cm/s" },
    { "nav_fw_manual_climb_rate",  PARAM_DEF_U16, 300, 10, 2500, "cm/s" },
    { "nav_fw_climb_angle",        PARAM_DEF_U8,  20,  5,  80,  "deg" },
    { "nav_fw_dive_angle",         PARAM_DEF_U8,  15,  5,  80,  "deg" },
    { "nav_fw_alt_control_response", PARAM_DEF_U8, 40, 5, 100, "%" },
    { "nav_fw_control_smoothness", PARAM_DEF_U8,  0,   0,  9,   "-" },
    /* iNav battery-profile nav.fw throttle group (task 8.2). */
    { "nav_fw_cruise_thr",         PARAM_DEF_U16, 1400, 1000, 2000, "us" },
    { "nav_fw_min_thr",            PARAM_DEF_U16, 1200, 1000, 2000, "us" },
    { "nav_fw_max_thr",            PARAM_DEF_U16, 1700, 1000, 2000, "us" },
    { "nav_fw_pitch2thr",          PARAM_DEF_U8,  10,  0,  100, "-" },
    { "nav_fw_pitch2thr_smoothing", PARAM_DEF_U8, 6,   0,  9,   "-" },
    { "nav_fw_pitch2thr_threshold", PARAM_DEF_U16, 50, 0, 900, "ddeg" },
    { "nav_fw_allow_manual_thr_increase", PARAM_DEF_U8, 0, 0, 1, "-" },
    { "nav_min_ground_speed",      PARAM_DEF_U8,  7,   6,  50,  "m/s" },
    { "nav_fw_bank_angle",         PARAM_DEF_U8,  35,  5,  80,  "deg" },
    { "nav_fw_pos_z_p",                PARAM_DEF_U8, 30, 0, 255, "-" },
    { "nav_fw_pos_z_i",                PARAM_DEF_U8, 5, 0, 255, "-" },
    { "nav_fw_pos_z_d",                PARAM_DEF_U8, 10, 0, 255, "-" },
    { "nav_fw_pos_z_ff",               PARAM_DEF_U8, 10, 0, 255, "-" },
    { "nav_fw_pos_xy_p",               PARAM_DEF_U8, 75, 0, 255, "-" },
    { "nav_fw_pos_xy_i",               PARAM_DEF_U8, 5, 0, 255, "-" },
    { "nav_fw_pos_xy_d",               PARAM_DEF_U8, 8, 0, 255, "-" },
    { "nav_fw_heading_p",              PARAM_DEF_U8, 60, 0, 255, "-" },
    { "nav_fw_pos_hdg_p",              PARAM_DEF_U8, 30, 0, 255, "-" },
    { "nav_fw_pos_hdg_i",              PARAM_DEF_U8, 2, 0, 255, "-" },
    { "nav_fw_pos_hdg_d",              PARAM_DEF_U8, 0, 0, 255, "-" },
    { "nav_fw_pos_hdg_pidsum_limit",   PARAM_DEF_U16, 350, 100, 1000, "-" },
    { "nav_fw_wp_tracking_accuracy",   PARAM_DEF_U8, 0, 0, 10, "m" },
    { "nav_fw_wp_tracking_max_angle",  PARAM_DEF_U8, 60, 30, 80, "deg" },
    { "nav_fw_wp_turn_smoothing",      PARAM_DEF_U8, 0, 0, 2, "-" },
    { "nav_fw_soaring_motor_stop",     PARAM_DEF_U8, 0, 0, 1, "-" },
    { "nav_fw_soaring_pitch_deadband", PARAM_DEF_U8, 5, 0, 15, "deg" },
    { "nav_fw_loiter_radius",          PARAM_DEF_U16, 7500, 0, 30000, "cm" },
    { "nav_fw_cruise_speed",           PARAM_DEF_U16, 0, 0, 65535, "cm/s" },
    { "nav_fw_land_dive_angle",        PARAM_DEF_I32, 2, -20, 20, "deg" },
    { "nav_fw_land_approach_length",   PARAM_DEF_U32, 35000, 100, 100000, "cm" },
    { "nav_fw_land_final_approach_pitch2throttle_mod", PARAM_DEF_U16, 100, 100, 400, "%" },
    { "nav_fw_land_glide_alt",         PARAM_DEF_U16, 200, 100, 5000, "cm" },
    { "nav_fw_land_flare_alt",         PARAM_DEF_U16, 150, 0, 10000, "cm" },
    { "nav_fw_land_glide_pitch",       PARAM_DEF_I32, 0, -15, 45, "deg" },
    { "nav_fw_land_flare_pitch",       PARAM_DEF_I32, 8, -15, 45, "deg" },
    { "nav_fw_land_max_tailwind",      PARAM_DEF_U16, 140, 0, 3000, "cm/s" },
    { "nav_fw_launch_thr",             PARAM_DEF_U16, 1700, 1000, 2000, "us" },
    { "nav_fw_launch_idle_thr",        PARAM_DEF_U16, 1000, 1000, 2000, "us" },
    { "nav_fw_launch_velocity",        PARAM_DEF_U16, 300, 100, 10000, "cm/s" },
    { "nav_fw_launch_accel",           PARAM_DEF_U16, 1863, 1350, 20000, "cm/s/s" },
    { "nav_fw_launch_max_angle",       PARAM_DEF_U8, 45, 5, 180, "deg" },
    { "nav_fw_launch_detect_time",     PARAM_DEF_U16, 40, 10, 1000, "ms" },
    { "nav_fw_launch_idle_motor_delay", PARAM_DEF_U16, 0, 0, 60000, "ms" },
    { "nav_fw_launch_wiggle_to_wake_idle", PARAM_DEF_U8, 0, 0, 2, "-" },
    { "nav_fw_launch_motor_delay",     PARAM_DEF_U16, 500, 0, 5000, "ms" },
    { "nav_fw_launch_spinup_time",     PARAM_DEF_U16, 100, 0, 1000, "ms" },
    { "nav_fw_launch_end_time",        PARAM_DEF_U16, 3000, 0, 5000, "ms" },
    { "nav_fw_launch_min_time",        PARAM_DEF_U16, 0, 0, 60000, "ms" },
    { "nav_fw_launch_timeout",         PARAM_DEF_U16, 5000, 0, 60000, "ms" },
    { "nav_fw_launch_max_altitude",    PARAM_DEF_U16, 0, 0, 60000, "cm" },
    { "nav_fw_launch_climb_angle",     PARAM_DEF_U8, 18, 5, 45, "deg" },
    { "nav_fw_launch_manual_throttle", PARAM_DEF_U8, 0, 0, 1, "-" },
    { "nav_fw_launch_land_abort_deadband", PARAM_DEF_U16, 100, 2, 250, "-" },
    { "nav_fw_yaw_deadband",           PARAM_DEF_U8, 0, 0, 90, "deg" },
    /* iNav PG_NAV_CONFIG general.rth_altitude (settings.yaml:2896-2901). */
    /* iNav PG_NAV_CONFIG general landing-detection/descent settings (task 10.1). */
    { "nav_land_detect_sensitivity",   PARAM_DEF_U8,  5, 1, 15, "-" },
    { "nav_landing_bump_detection",    PARAM_DEF_U8,  0, 0, 1, "-" },
    { "nav_land_minalt_vspd",          PARAM_DEF_U16, 50, 50, 500, "cm/s" },
    { "nav_land_maxalt_vspd",          PARAM_DEF_U16, 200, 100, 2000, "cm/s" },
    { "nav_land_slowdown_minalt",      PARAM_DEF_U16, 500, 50, 1000, "cm" },
    { "nav_land_slowdown_maxalt",      PARAM_DEF_U16, 2000, 500, 4000, "cm" },
    { "nav_emerg_landing_speed",       PARAM_DEF_U16, 500, 100, 2000, "cm/s" },
    { "nav_auto_disarm_delay",         PARAM_DEF_U16, 1000, 100, 10000, "ms" },
    /*
     * Deprecated alias of the third virtual UART mirror pair
     * (serial_port_2_*).  It is kept at the table tail so every pre-existing
     * parameter keeps its storage index and older blobs still load.
     */
    { "serial_port_3_function", PARAM_DEF_U8, PORT_CFG_PORT2_FUNCTION, 0, 255, "-" },
    { "serial_port_3_baud", PARAM_DEF_I32, PORT_CFG_PORT2_BAUD, 0, 10000000, "bps" },
    { "nav_rth_altitude",              PARAM_DEF_U16, 1000, 0, 65000, "cm" },
    /*
     * iNav 8.0 PG_NAV_CONFIG general RTH block (settings.yaml:2825-2915).
     * Appended after nav_rth_altitude so every earlier storage index is
     * unchanged.  nav_rth_alt_mode, climb_first, climb_first_stage_mode and
     * allow_landing values are the settings.yaml lookup-table indexes; the
     * defaults are iNav's.  Stick override and the RTH abort threshold are
     * part of the RTH flow.
     */
    { "nav_rth_alt_mode",              PARAM_DEF_U8,  4,     0, 4,     "-" },
    { "nav_rth_home_altitude",         PARAM_DEF_U16, 0,     0, 65000, "cm" },
    { "nav_rth_climb_first",           PARAM_DEF_U8,  1,     0, 2,     "-" },
    { "nav_rth_climb_first_stage_mode", PARAM_DEF_U8, 0,     0, 1,     "-" },
    { "nav_rth_climb_first_stage_altitude", PARAM_DEF_U16, 0, 0, 65000, "cm" },
    { "nav_rth_allow_landing",         PARAM_DEF_U8,  1,     0, 2,     "-" },
    { "nav_rth_alt_control_override",  PARAM_DEF_U8,  0,     0, 1,     "-" },
    { "nav_rth_abort_threshold",       PARAM_DEF_U16, 50000, 0, 65000, "cm" },
    { "nav_rth_use_linear_descent",    PARAM_DEF_U8,  0,     0, 1,     "-" },
    { "nav_rth_linear_descent_start_distance", PARAM_DEF_U16, 0, 0, 10000, "m" },
    /* iNav PG_NAV_CONFIG general.safehome_max_distance (settings.yaml:2928-2938). */
    { "safehome_max_distance",         PARAM_DEF_U16, 20000, 0, 65000, "cm" },
    /*
     * Configurator Advanced Tuning surface not previously present.  These
     * names and defaults come from iNav 8.0 settings.yaml; the page requests
     * every data-setting input and rejects the whole load when one descriptor
     * is missing.  Append-only: old storage indexes stay valid.
     */
    { "cruise_power",                   PARAM_DEF_U32, 0,    0,   1000000, "cw" },
    { "idle_power",                     PARAM_DEF_U16, 0,    0,   65535,   "cw" },
    { "inav_allow_dead_reckoning",      PARAM_DEF_U8,  0,    0,   1,       "-" },
    { "nav_auto_speed",                 PARAM_DEF_U16, 500,  10,  2000,    "cm/s" },
    { "nav_cruise_yaw_rate",            PARAM_DEF_U16, 60,   0,   120,     "dps" },
    { "nav_manual_speed",               PARAM_DEF_U16, 750,  10,  2000,    "cm/s" },
    { "nav_max_altitude",               PARAM_DEF_U16, 0,    0,   65000,   "cm" },
    { "nav_max_auto_speed",             PARAM_DEF_U16, 1000, 10,  2000,    "cm/s" },
    { "nav_user_control_mode",          PARAM_DEF_U8,  0,    0,   1,       "-" },
    { "nav_overrides_motor_stop",       PARAM_DEF_U8,  3,    0,   3,       "-" },
    { "nav_min_rth_distance",           PARAM_DEF_U16, 500,  0,   5000,    "cm" },
    { "nav_rth_climb_ignore_emerg",     PARAM_DEF_U8,  0,    0,   1,       "-" },
    { "nav_rth_tail_first",             PARAM_DEF_U8,  0,    0,   1,       "-" },
    { "nav_rth_trackback_mode",         PARAM_DEF_U8,  0,    0,   2,       "-" },
    { "nav_rth_trackback_distance",     PARAM_DEF_U16, 500,  50,  2000,    "m" },
    { "rth_energy_margin",              PARAM_DEF_U8,  5,    0,   100,     "%" },
    { "safehome_usage_mode",            PARAM_DEF_U8,  1,    0,   2,       "-" },
    { "nav_wp_enforce_altitude",        PARAM_DEF_U16, 0,    0,   2000,    "cm" },
    { "nav_wp_load_on_boot",            PARAM_DEF_U8,  0,    0,   1,       "-" },
    { "nav_wp_max_safe_distance",       PARAM_DEF_U16, 100,  0,   1500,    "m" },
    { "nav_wp_mission_restart",         PARAM_DEF_U8,  1,    0,   2,       "-" },
    { "nav_wp_radius",                  PARAM_DEF_U16, 100,  10,  10000,   "cm" },
    { "nav_mc_althold_throttle",        PARAM_DEF_U8,  0,    0,   2,       "-" },
    { "nav_mc_auto_climb_rate",         PARAM_DEF_U16, 500,  10,  2000,    "cm/s" },
    { "nav_mc_bank_angle",              PARAM_DEF_U8,  35,   15,  45,      "deg" },
    { "nav_mc_braking_bank_angle",      PARAM_DEF_U8,  40,   15,  60,      "deg" },
    { "nav_mc_braking_boost_disengage_speed", PARAM_DEF_U16, 100, 0, 1000, "cm/s" },
    { "nav_mc_braking_boost_factor",    PARAM_DEF_U16, 100,  0,   200,     "%" },
    { "nav_mc_braking_boost_speed_threshold", PARAM_DEF_U16, 150, 100, 1000, "cm/s" },
    { "nav_mc_braking_boost_timeout",   PARAM_DEF_U16, 750,  0,   5000,    "ms" },
    { "nav_mc_braking_disengage_speed", PARAM_DEF_U16, 75,   0,   1000,    "cm/s" },
    { "nav_mc_braking_speed_threshold", PARAM_DEF_U16, 100,  0,   1000,    "cm/s" },
    { "nav_mc_braking_timeout",         PARAM_DEF_U16, 2000, 100, 5000,    "ms" },
    { "nav_mc_hover_thr",               PARAM_DEF_U16, 1300, 1000, 2000,   "us" },
    { "nav_mc_manual_climb_rate",       PARAM_DEF_U16, 200,  10,  2000,    "cm/s" },
    { "nav_mc_wp_slowdown",             PARAM_DEF_U8,  1,    0,   1,       "-" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    /*
     * Multi-RX failsafe-channel windows (iNav 8.0 settings.yaml:786-806 and
     * :930-947).  The primary instance reads failsafe_channel/failsafe_min/
     * failsafe_max from PG_RX_CONFIG; the back-up reads the _rx2 names from
     * PG_RX2_CONFIG.  The channel is zero-based, exactly like the fork's
     * rcStaging[select_config->failsafe_channel] lookup (rx.c:741), and 0 is a
     * real selector, not a disabled sentinel.
     *
     * The window marks an instance ineligible while its selected channel sits
     * strictly inside [min, max]; the fork's defaults are channel 0 with
     * min = max = 0, which can never match and therefore stays inert.  iNav
     * declares the min/max range as PWM_PULSE_MIN..PWM_PULSE_MAX (750..2250)
     * but also defaults both to 0, so the stored range starts at 0 here to
     * keep the disabled default representable.
     *
     * Appended at the table tail so every earlier storage index is unchanged;
     * the values persist inside the existing parameter payload, and the 3-field
     * rx2 block keeps its old width (storage version stays 27).
     */
    { "failsafe_channel",     PARAM_DEF_U8,  0, 0, 16,   "-" },
    { "failsafe_min",         PARAM_DEF_U16, 0, 0, 2250, "us" },
    { "failsafe_max",         PARAM_DEF_U16, 0, 0, 2250, "us" },
    { "failsafe_min_rx2",     PARAM_DEF_U16, 0, 0, 2250, "us" },
    { "failsafe_max_rx2",     PARAM_DEF_U16, 0, 0, 2250, "us" },
#endif
    /* iNav compassConfig()->mag_declination: centi-degrees, positive east.
     * Appended at the table tail so every existing storage index is unchanged. */
    { "mag_declination",      PARAM_DEF_I32, 0, -18000, 18000, "cdeg" },
    /*
     * iNav raw MAG calibration (compass.c:455-475): magzero_* is the raw
     * hard-iron zero in chip counts and maggain_* is the raw per-axis gain with
     * 1024 unity.  Appended at the tail so every earlier storage index is
     * unchanged.  The 1..32767 gain range is a deliberate deviation from
     * iNav's INT16_MIN..INT16_MAX because a zero gain would divide by zero.
     */
    { "magzero_x",            PARAM_DEF_I16, 0,    -32768, 32767, "-" },
    { "magzero_y",            PARAM_DEF_I16, 0,    -32768, 32767, "-" },
    { "magzero_z",            PARAM_DEF_I16, 0,    -32768, 32767, "-" },
    { "maggain_x",            PARAM_DEF_I16, 1024, 1,      32767, "-" },
    { "maggain_y",            PARAM_DEF_I16, 1024, 1,      32767, "-" },
    { "maggain_z",            PARAM_DEF_I16, 1024, 1,      32767, "-" },
    /*
     * iNav 8.0 PG_GPS_CONFIG settings (settings.yaml:1845-1910) appended at the
     * table tail so every earlier storage index is unchanged.  The defaults and
     * ranges match io/gps.h:41-85; gps_auto_baud_max_supported is an index into
     * the 8-entry baud lookup table, not a raw bit rate.
     */
    { "gps_dyn_model",        PARAM_DEF_U8, 3, 0, 6, "-" },
    { "gps_min_sats",         PARAM_DEF_U8, 6, 5, 10, "-" },
    { "gps_auto_baud_max_supported", PARAM_DEF_U8, 5, 0, 7, "-" },
    /*
     * iNav 8.0 settings.yaml:1070-1075 and :2539-2544.  Appended at the table
     * tail so every earlier storage index is unchanged; the 20-byte MSP
     * failsafe layout does not carry the estimation delay.
     */
    { "failsafe_gps_fix_estimation_delay", PARAM_DEF_I16, 7, -1, 600, "s" },
    { "inav_allow_gps_fix_estimation",     PARAM_DEF_U8,  0,  0,   1, "-" },
    /*
     * iNav 8.0 settings.yaml:2698-2703 (navigation.h:296 pos_failure_timeout,
     * navigation.c:2601-2615).  Seconds to wait for a valid position sensor
     * before switching to emergency landing; 0 disables the transition.
     * Appended at the table tail so every earlier storage index is unchanged.
     */
    { "nav_position_timeout",              PARAM_DEF_U8,  5,  0,  10, "s" },
    /*
     * iNav 8.0 settings.yaml:1472-1477 (servo_lpf_hz, field
     * servoConfig()->servo_lowpass_freq).  Consumed by O3 through
     * main/control/servo_filter.c.  Appended at the table tail so every
     * earlier storage index is unchanged.
     */
    { "servo_lpf_hz",                      PARAM_DEF_U16, 20, 0, 400, "Hz" },
    /*
     * iNav PG_RANGEFINDER_CONFIG use_median_filtering (settings.yaml:523-524,
     * default OFF).  rangefinder_hardware already exists in the sensor_hardware
     * block above, so only the missing member is appended here; re-adding it
     * would duplicate a parameter name.
     */
    { "rangefinder_median_filter",         PARAM_DEF_U8,  0,  0,   1, "-" },
    /*
     * iNav 8.0 fc/settings.yaml:675-687 PG_RX_CONFIG: min_check (field
     * mincheck, 1100) and max_check (field maxcheck, 1900), range
     * PWM_RANGE_MIN..PWM_RANGE_MAX (1000..2000).  These are the RC command
     * thresholds; rx_min_usec/rx_max_usec above remain the pulse window.
     * Appended at the table tail so every earlier storage index is unchanged.
     */
    { "min_check",                         PARAM_DEF_U16, PARAM_MIN_CHECK_DEFAULT_US, 1000, 2000, "us" },
    { "max_check",                         PARAM_DEF_U16, PARAM_MAX_CHECK_DEFAULT_US, 1000, 2000, "us" },
    /* iNav 8.0 fc/settings.yaml:762-766: rx_max_usec, the upper end of the
     * pulse-validity window; rx_min_usec already exists above. */
    { "rx_max_usec",                       PARAM_DEF_U16, PARAM_RX_MAX_USEC_DEFAULT_US, 750, 2250, "us" },
    /* iNav 8.0 fc/settings.yaml:333-338 PG_GYRO_CONFIG init_gyro_cal. */
    { "init_gyro_cal",                     PARAM_DEF_U8,  1,   0,   1, "-" },
    /* iNav 8.0 fc/settings.yaml:648-653 PG_BAROMETER_CONFIG baro_cal_tolerance. */
    { "baro_cal_tolerance",                PARAM_DEF_U16, 150, 0, 1000, "cm" },
    /* iNav 8.0 fc/settings.yaml:1678-1682 PG_IMU_CONFIG small_angle. */
    { "small_angle",                       PARAM_DEF_U8,  25,  0, 180, "deg" },
    /* iNav 8.0 fc/settings.yaml:1730-1735 PG_ARMING_CONFIG prearm_timeout. */
    { "prearm_timeout",                    PARAM_DEF_U16, 10000, 0, 10000, "ms" },
    /* iNav 8.0 fc/settings.yaml:3218-3222 PG_NAV_CONFIG fw.useFwNavYawControl. */
    { "nav_use_fw_yaw_control",            PARAM_DEF_U8,  0,   0,   1, "-" },
    /* iNav 8.0 fc/settings.yaml:3273-3278 PG_TELEMETRY_CONFIG
     * ibus_telemetry_type: default 0, range 0..255.  Bit 7 is the "speed"
     * flag; bits 0..6 select the iBUS address-table branch. */
    { "ibus_telemetry_type",               PARAM_DEF_U8,  0,   0, 255, "-" },
    /*
     * iNav 8.0 PG_REVERSIBLE_MOTORS_CONFIG (settings.yaml:1429-1449) and
     * PG_RC_CONTROLS_CONFIG.3d_deadband_throttle (settings.yaml:1937-1942).
     * Appended at the table tail so every earlier storage index is unchanged;
     * the storage container version is bumped for the new row count.
     */
    { "3d_deadband_low",                   PARAM_DEF_U16, PARAM_3D_DEADBAND_LOW_DEFAULT_US,
      1000, 2000, "us" },
    { "3d_deadband_high",                  PARAM_DEF_U16, PARAM_3D_DEADBAND_HIGH_DEFAULT_US,
      1000, 2000, "us" },
    { "3d_neutral",                        PARAM_DEF_U16, PARAM_3D_NEUTRAL_DEFAULT_US,
      1000, 2000, "us" },
    { "3d_deadband_throttle",              PARAM_DEF_U16, PARAM_3D_DEADBAND_THROTTLE_DEFAULT_US,
      0, 200, "us" },
    /*
     * iNav 8.0 PG_MOTOR_CONFIG motorPoleCount (fc/settings.yaml:979-1004,
     * flight/mixer.h:88).  Append-only at the table tail so every earlier
     * storage index is unchanged; the storage container version is bumped for
     * the new row count.
     */
    { "motor_poles",                       PARAM_DEF_U8,  14,  4, 255, "-" },
    /*
     * iNav 8.0 servo_protocol (fc/settings.yaml:37-38,1455-1459;
     * drivers/pwm_mapping.h:51-54): PWM=0, SBUS=1, SBUS_PWM=2.
     * Appended at the table tail so every earlier storage index is unchanged;
     * the storage container version is bumped for the new row count.
     */
    { "servo_protocol",                    PARAM_DEF_U8,  SERVO_PROTOCOL_PWM,
      0, SERVO_PROTOCOL_SBUS_PWM, "-" },
    /*
     * iNav 8.0 PG_TELEMETRY_CONFIG.report_cell_voltage
     * (tools/reference/inav/src/main/fc/settings.yaml:3251-3254): bool,
     * default OFF, range 0..1.  Appended at the table tail so every earlier
     * storage index is unchanged; the storage container version is bumped for
     * the new row count.
     */
    { "report_cell_voltage",               PARAM_DEF_U8,  0,
      0, 1, "-" },
};

const int g_paramDefaultCount = (int)(sizeof(g_paramDefaults) / sizeof(g_paramDefaults[0]));
