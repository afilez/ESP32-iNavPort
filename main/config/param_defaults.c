#include "param_defaults.h"

#include "port_config_defaults.h"

#include <limits.h>

#define MIX_Q16(us) ((int32_t)((us) * 65536L))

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

#define MIX_CHANNEL(n, srcValue, rateValue, offsetValue, reverseValue, neutralValue) \
    { "mix_" #n "_src",     PARAM_DEF_I32, (srcValue),                      0,         4,           "-" }, \
    { "mix_" #n "_rate",    PARAM_DEF_Q16, MIX_Q16(rateValue),              INT32_MIN, INT32_MAX,   "us" }, \
    { "mix_" #n "_offset",  PARAM_DEF_Q16, MIX_Q16(offsetValue),            INT32_MIN, INT32_MAX,   "us" }, \
    { "mix_" #n "_reverse", PARAM_DEF_I32, (reverseValue),                  0,         1,           "-" }, \
    { "mix_" #n "_neutral", PARAM_DEF_I32, (neutralValue),                  1000,      2000,        "us" },

#define MODE_CONDITION(n, boxValue, auxValue, startValue, endValue) \
    { "mode_activation_" #n "_box",   PARAM_DEF_U8, (boxValue),   0, 255, "-" }, \
    { "mode_activation_" #n "_aux",   PARAM_DEF_U8, (auxValue),   0, 11,  "-" }, \
    { "mode_activation_" #n "_start", PARAM_DEF_U8, (startValue), 0, 48,  "-" }, \
    { "mode_activation_" #n "_end",   PARAM_DEF_U8, (endValue),   0, 48,  "-" },

const paramDefault_t g_paramDefaults[] = {
    { "att_kp",        PARAM_DEF_Q16, 32768, INT32_MIN, INT32_MAX, "-" },
    { "att_ki",        PARAM_DEF_Q16, 1311,  INT32_MIN, INT32_MAX, "-" },
    { "att_accel_lpf", PARAM_DEF_Q15, 7282,  INT32_MIN, INT32_MAX, "ratio" },
    { "att_yaw_ref",   PARAM_DEF_I32, 0,     -18000,    18000,     "cdeg" },
#ifndef PARAM_DEFAULTS_NO_MIXER
    /*
     * C4 magnetometer calibration and mounting, O5 rate PID gains and the
     * mixer table.  The host console fixture defines PARAM_DEFAULTS_NO_MIXER
     * and pins its expected "get" listing to the four attitude entries, so
     * every later module addition shares that guard.
     *
     * mag_axis_perm selects one of the six axis permutations (0..5); the
     * default 0 is the identity permutation.  mag_axis_sign bit i negates
     * body axis i; the default 4 negates Z so that the body frame is
     * X forward, Y right, Z down.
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
    { "mag_ofs_x",     PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "gauss" },
    { "mag_ofs_y",     PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "gauss" },
    { "mag_ofs_z",     PARAM_DEF_Q15, 0,     INT16_MIN, INT16_MAX, "gauss" },
    { "mag_scale_x",   PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
    { "mag_scale_y",   PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
    { "mag_scale_z",   PARAM_DEF_Q15, 32767, 0,         INT16_MAX, "ratio" },
    { "mag_axis_perm", PARAM_DEF_I32, 0,     0,         5,         "-" },
    { "mag_axis_sign", PARAM_DEF_I32, 4,     0,         7,         "-" },
    { "pid_roll_p",    PARAM_DEF_Q16, 3277,  INT32_MIN, INT32_MAX, "-" },
    { "pid_roll_i",    PARAM_DEF_Q16, 6554,  INT32_MIN, INT32_MAX, "-" },
    { "pid_roll_d",    PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    { "pid_roll_ff",   PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    { "pid_pitch_p",   PARAM_DEF_Q16, 3277,  INT32_MIN, INT32_MAX, "-" },
    { "pid_pitch_i",   PARAM_DEF_Q16, 6554,  INT32_MIN, INT32_MAX, "-" },
    { "pid_pitch_d",   PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    { "pid_pitch_ff",  PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    { "pid_yaw_p",     PARAM_DEF_Q16, 19661, INT32_MIN, INT32_MAX, "-" },
    { "pid_yaw_i",     PARAM_DEF_Q16, 6554,  INT32_MIN, INT32_MAX, "-" },
    { "pid_yaw_d",     PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    { "pid_yaw_ff",    PARAM_DEF_Q16, 0,     INT32_MIN, INT32_MAX, "-" },
    /*
     * The five outputs are distinct axes so a centred RC frame reaches five
     * centred pulses: roll, pitch, throttle, yaw, then an unused output.
     * Keeping roll and pitch on separate outputs is what makes the manual
     * passthrough observable per axis.
     */
    MIX_CHANNEL(0, 1,  500, 0, 0, 1500)
    MIX_CHANNEL(1, 2,  500, 0, 0, 1500)
    MIX_CHANNEL(2, 4, 1000, 0, 0, 1000)
    MIX_CHANNEL(3, 3,  500, 0, 0, 1500)
    MIX_CHANNEL(4, 0,    0, 0, 0, 1500)
    MIX_CHANNEL(5, 0,    0, 0, 0, 1500)
    MIX_CHANNEL(6, 0,    0, 0, 0, 1500)
    MIX_CHANNEL(7, 0,    0, 0, 0, 1500)
    MIX_CHANNEL(8, 0,    0, 0, 0, 1500)
    /*
     * Runtime serial-port configuration.  The build-time TARGET supplies the
     * defaults through port_config_defaults.h; 0 baud means auto and resolves
     * back to the target rate.
     */
    { "serial_port_0_function", PARAM_DEF_U8, PORT_CFG_PORT0_FUNCTION, 0, 255, "-" },
    { "serial_port_1_function", PARAM_DEF_U8, PORT_CFG_PORT1_FUNCTION, 0, 255, "-" },
    { "serial_port_2_function", PARAM_DEF_U8, PORT_CFG_PORT2_FUNCTION, 0, 255, "-" },
    { "serial_port_0_baud", PARAM_DEF_I32, PORT_CFG_PORT0_BAUD, 0, 10000000, "bps" },
    { "serial_port_1_baud", PARAM_DEF_I32, PORT_CFG_PORT1_BAUD, 0, 10000000, "bps" },
    { "serial_port_2_baud", PARAM_DEF_I32, PORT_CFG_PORT2_BAUD, 0, 10000000, "bps" },
    { "serialrx_provider", PARAM_DEF_U8, PORT_CFG_SERIALRX_PROVIDER, 0, 255, "-" },
    { "serialrx_uart", PARAM_DEF_U8, PORT_CFG_SERIALRX_UART, 0, 255, "-" },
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
     * IMU mounting map, applied by S4 to both accelerometer and gyro before the
     * sample is published (and therefore before M4 attitude consumes it).
     *
     * imu_axis_perm selects how the sensor axes feed the body axes
     * (X forward, Y right, Z down).  Body axis i takes sensor axis perm[i]:
     *   0 XYZ  body = ( sx,  sy,  sz)
     *   1 XZY  body = ( sx,  sz,  sy)
     *   2 YXZ  body = ( sy,  sx,  sz)
     *   3 YZX  body = ( sy,  sz,  sx)
     *   4 ZXY  body = ( sz,  sx,  sy)
     *   5 ZYX  body = ( sz,  sy,  sx)
     * imu_axis_sign bit i negates body axis i after the permutation
     * (bit0 = X, bit1 = Y, bit2 = Z).  Default 0/0 is the identity map, so a
     * board already aligned with the airframe needs no configuration.
     *
     * Worked example: a board whose +Y points down at rest reads -1 g on Y.
     * Body +Z must end up with +1 g, so perm 1 (XZY) takes body Z from sensor
     * Y and sign 4 negates it; the sign bit is also what keeps the frame
     * right-handed, because a single axis swap mirrors it.
     * Result: body = (sx, sz, -sy), at rest (0, 0, +1).
     *
     * Appended after led_brightness so an existing C2 blob stays a prefix of
     * the table and keeps its stored values.
     */
    { "imu_axis_perm",  PARAM_DEF_I32, 0,  0, 5,   "-" },
    { "imu_axis_sign",  PARAM_DEF_I32, 0,  0, 7,   "-" },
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
     * ranges.  The two delay fields use the project boot value of 1 tenth of
     * a second (100 ms) instead of iNav's 5 so the default link-loss and
     * recovery behaviour is unchanged; every other field keeps the iNav
     * default.
     */
    { "failsafe_delay",                  PARAM_DEF_U8,  1,    0,   200,  "ds" },
    { "failsafe_recovery_delay",         PARAM_DEF_U8,  1,    0,   200,  "ds" },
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
#endif
};

const int g_paramDefaultCount = (int)(sizeof(g_paramDefaults) / sizeof(g_paramDefaults[0]));
