/*
 * P12 fixed-wing NAV LAUNCH state-machine tests.
 *
 * Provenance: iNav 8.0 navigation/navigation_fw_launch.c:85-99 (states),
 * :63-99 (event table) and the onEntry handlers.  The tests pin the iNav
 * transition order, the detect-time gate, the motor-delay/spin-up timing at the
 * project's 10 Hz navigation slot, the idle/wiggle path and the manual-throttle
 * abort path.
 */

#include "unity.h"

#include "math/fixed.h"
#include "nav/fw_launch.h"

#include <string.h>

static fwLaunchConfig_t s_params;

bool paramGet(const char *name, int32_t *out)
{
    if (name == NULL || out == NULL) {
        return false;
    }
    if (strcmp(name, "nav_fw_launch_thr") == 0) {
        *out = s_params.launch_throttle;
    } else if (strcmp(name, "nav_fw_launch_idle_thr") == 0) {
        *out = s_params.launch_idle_throttle;
    } else if (strcmp(name, "nav_fw_launch_velocity") == 0) {
        *out = s_params.launch_velocity_thresh;
    } else if (strcmp(name, "nav_fw_launch_accel") == 0) {
        *out = s_params.launch_accel_thresh;
    } else if (strcmp(name, "nav_fw_launch_max_angle") == 0) {
        *out = s_params.launch_max_angle;
    } else if (strcmp(name, "nav_fw_launch_detect_time") == 0) {
        *out = s_params.launch_time_thresh;
    } else if (strcmp(name, "nav_fw_launch_idle_motor_delay") == 0) {
        *out = s_params.launch_idle_motor_timer;
    } else if (strcmp(name, "nav_fw_launch_wiggle_to_wake_idle") == 0) {
        *out = s_params.launch_wiggle_wake_idle;
    } else if (strcmp(name, "nav_fw_launch_motor_delay") == 0) {
        *out = s_params.launch_motor_timer;
    } else if (strcmp(name, "nav_fw_launch_spinup_time") == 0) {
        *out = s_params.launch_motor_spinup_time;
    } else if (strcmp(name, "nav_fw_launch_end_time") == 0) {
        *out = s_params.launch_end_time;
    } else if (strcmp(name, "nav_fw_launch_min_time") == 0) {
        *out = s_params.launch_min_time;
    } else if (strcmp(name, "nav_fw_launch_timeout") == 0) {
        *out = s_params.launch_timeout;
    } else if (strcmp(name, "nav_fw_launch_max_altitude") == 0) {
        *out = s_params.launch_max_altitude;
    } else if (strcmp(name, "nav_fw_launch_climb_angle") == 0) {
        *out = s_params.launch_climb_angle;
    } else if (strcmp(name, "nav_fw_launch_manual_throttle") == 0) {
        *out = s_params.launch_manual_throttle;
    } else if (strcmp(name, "nav_fw_launch_land_abort_deadband") == 0) {
        *out = s_params.launch_land_abort_deadband;
    } else {
        return false;
    }
    return true;
}

static fwLaunchInput_t makeInput(void)
{
    fwLaunchInput_t in;

    memset(&in, 0, sizeof(in));
    in.tiltCosQ16 = Q16_ONE;
    in.throttleIdleUs = 1000;
    in.maxThrottleUs = 2000;
    in.throttleStickUs = 1200;
    in.rollStickUs = 1500;
    in.pitchStickUs = 1500;
    return in;
}

static void step(fwLaunch_t *launch, const fwLaunchInput_t *in, uint32_t nowMs)
{
    fwLaunchUpdate(launch, in, nowMs);
    if (fwLaunchStatus(launch) == FW_LAUNCH_STATE_DETECTED) {
        fwLaunchEnable(launch, nowMs);
    }
}

void setUp(void)
{
    s_params = *fwLaunchConfigDefault();
}

void tearDown(void)
{
}

/*
 * Default settings: throttle high and idle_thr == throttleIdle makes
 * WAIT_THROTTLE take GOTO_DETECTION immediately.  A bungee sample then needs
 * launch_detect_time (40 ms) before DETECTED.  The motor delay (500 ms) and
 * spin-up (100 ms) transitions land on the first 10 Hz tick after the
 * threshold, i.e. within one task period.
 */
static void test_detection_trace_and_motor_timing(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();
    fwLaunchState_t trace[8];
    int count = 0;

    in.throttleStickLow = false;
    fwLaunchReset(&launch, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_THROTTLE,
                      fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    in.accelXCms2 = 2000;
    fwLaunchUpdate(&launch, &in, 40);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_DETECTED, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchEnable(&launch, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_DELAY, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchUpdate(&launch, &in, 600);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_DELAY, fwLaunchStatus(&launch));
    fwLaunchUpdate(&launch, &in, 700);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_SPINUP, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchUpdate(&launch, &in, 800);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_SPINUP, fwLaunchStatus(&launch));
    fwLaunchUpdate(&launch, &in, 900);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchUpdate(&launch, &in, 5900);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, fwLaunchStatus(&launch));
    fwLaunchUpdate(&launch, &in, 6000);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FINISH, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchUpdate(&launch, &in, 9000);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FINISH, fwLaunchStatus(&launch));
    fwLaunchUpdate(&launch, &in, 9100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FLYING, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    TEST_ASSERT_EQUAL_INT(7, count);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION, trace[0]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_DETECTED, trace[1]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_DELAY, trace[2]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_SPINUP, trace[3]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, trace[4]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FINISH, trace[5]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FLYING, trace[6]);
    TEST_ASSERT_FALSE(fwLaunchControls(&launch));
}

/*
 * idle_thr above the idle value takes WAIT_THROTTLE -> IDLE_WIGGLE_WAIT ->
 * IDLE_MOTOR_DELAY -> MOTOR_IDLE.  MOTOR_IDLE has the fixed 1500 ms idle ramp,
 * then hands over to WAIT_DETECTION.
 */
static void test_idle_delay_and_motor_idle_ramp(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();
    fwLaunchState_t trace[6];
    int count = 0;

    s_params.launch_idle_throttle = 1100;
    s_params.launch_idle_motor_timer = 500;
    in.throttleStickLow = false;

    fwLaunchReset(&launch, 0);
    fwLaunchUpdate(&launch, &in, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_MOTOR_DELAY,
                      fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_MOTOR_DELAY,
                      fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 600);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_IDLE, fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);
    TEST_ASSERT_EQUAL_UINT16(1000, launch.throttleUs);
    TEST_ASSERT_EQUAL_UINT8(0, launch.pitchAngle);

    fwLaunchUpdate(&launch, &in, 1000);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_IDLE, fwLaunchStatus(&launch));
    TEST_ASSERT_EQUAL_UINT16(1026, launch.throttleUs);
    TEST_ASSERT_EQUAL_UINT8(4, launch.pitchAngle);

    fwLaunchUpdate(&launch, &in, 2100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_IDLE, fwLaunchStatus(&launch));
    TEST_ASSERT_EQUAL_UINT16(1100, launch.throttleUs);
    TEST_ASSERT_EQUAL_UINT8(18, launch.pitchAngle);

    fwLaunchUpdate(&launch, &in, 2200);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));
    trace[count++] = fwLaunchStatus(&launch);

    TEST_ASSERT_EQUAL_INT(3, count);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_MOTOR_DELAY, trace[0]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_IDLE, trace[1]);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION, trace[2]);
}

/*
 * launch_wiggle_wake_idle == 2 requires two opposite yaw wiggles while the
 * aircraft is within launch_max_angle.
 */
static void test_idle_wiggle_wake_idle(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();

    s_params.launch_idle_throttle = 1100;
    s_params.launch_wiggle_wake_idle = 2;
    s_params.launch_idle_motor_timer = 0;
    in.throttleStickLow = false;

    fwLaunchReset(&launch, 0);
    fwLaunchUpdate(&launch, &in, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
                      fwLaunchStatus(&launch));

    in.rotationZDps = 1000;
    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
                      fwLaunchStatus(&launch));

    in.rotationZDps = -1000;
    fwLaunchUpdate(&launch, &in, 200);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
                      fwLaunchStatus(&launch));

    in.rotationZDps = 1000;
    fwLaunchUpdate(&launch, &in, 300);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IDLE_WIGGLE_WAIT,
                      fwLaunchStatus(&launch));

    in.rotationZDps = -1000;
    fwLaunchUpdate(&launch, &in, 400);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_MOTOR_IDLE, fwLaunchStatus(&launch));
}

/*
 * Manual throttle starts in IN_PROGRESS, keeps the RC throttle and aborts on a
 * roll/pitch stick beyond launch_land_abort_deadband.
 */
static void test_manual_throttle_starts_in_progress_and_sticks_abort(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();

    s_params.launch_manual_throttle = 1;
    in.throttleStickLow = false;
    in.throttleStickUs = 1450;

    fwLaunchReset(&launch, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, fwLaunchStatus(&launch));
    TEST_ASSERT_EQUAL_UINT8(18, launch.pitchAngle);
    TEST_ASSERT_EQUAL_UINT16(1450, launch.throttleUs);

    in.rollStickUs = 1700;
    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_ABORTED, fwLaunchStatus(&launch));
    TEST_ASSERT_FALSE(fwLaunchControls(&launch));
}

/*
 * IN_PROGRESS finishes on launch_max_altitude before the timeout, and FINISH
 * ends on launch_end_time or a stick deflection.
 */
static void test_max_altitude_and_finish_end_time(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();

    s_params.launch_manual_throttle = 1;
    s_params.launch_max_altitude = 1000;
    in.throttleStickLow = false;
    in.actualAltCm = 999;

    fwLaunchReset(&launch, 0);
    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_IN_PROGRESS, fwLaunchStatus(&launch));

    in.actualAltCm = 1000;
    fwLaunchUpdate(&launch, &in, 200);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FINISH, fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 3200);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FINISH, fwLaunchStatus(&launch));
    fwLaunchUpdate(&launch, &in, 3300);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_FLYING, fwLaunchStatus(&launch));
}

/*
 * WAIT_DETECTION thresholds: the accel boundary is strict, launch_max_angle
 * gates the bungee path, the forward path needs a valid GNSS heading and speed,
 * and launch_detect_time is checked only while a condition is present.
 */
static void test_detection_thresholds(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();

    in.throttleStickLow = false;
    in.tiltCosQ16 = 40000;  /* below cos(45 deg) */
    in.accelXCms2 = 1863;   /* exactly the default accel threshold */

    fwLaunchReset(&launch, 0);
    fwLaunchUpdate(&launch, &in, 0);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));

    fwLaunchUpdate(&launch, &in, 100);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));

    in.accelXCms2 = 1864;
    fwLaunchUpdate(&launch, &in, 200);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));

    in.tiltCosQ16 = 50000;  /* above cos(45 deg) */
    fwLaunchUpdate(&launch, &in, 300);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_DETECTED, fwLaunchStatus(&launch));

    fwLaunchReset(&launch, 400);
    in.accelXCms2 = 0;
    in.tiltCosQ16 = Q16_ONE;
    in.gpsHeadingValid = true;
    in.gpsGroundSpeedCms = 300;
    fwLaunchUpdate(&launch, &in, 400);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_WAIT_DETECTION,
                      fwLaunchStatus(&launch));

    in.accelXCms2 = 1;
    in.gpsGroundSpeedCms = 301;
    fwLaunchUpdate(&launch, &in, 500);
    TEST_ASSERT_EQUAL(FW_LAUNCH_STATE_DETECTED, fwLaunchStatus(&launch));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_detection_trace_and_motor_timing);
    RUN_TEST(test_idle_delay_and_motor_idle_ramp);
    RUN_TEST(test_idle_wiggle_wake_idle);
    RUN_TEST(test_manual_throttle_starts_in_progress_and_sticks_abort);
    RUN_TEST(test_max_altitude_and_finish_end_time);
    RUN_TEST(test_detection_thresholds);
    return UNITY_END();
}
