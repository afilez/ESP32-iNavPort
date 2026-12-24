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

typedef struct {
    const char *name;
    int32_t value;
    int32_t defaultValue;
    void *field;
    uint8_t width;
} testParam_t;

static testParam_t s_params[] = {
    {"nav_fw_launch_thr", 1700, 1700, NULL, 2},
    {"nav_fw_launch_idle_thr", 1000, 1000, NULL, 2},
    {"nav_fw_launch_velocity", 300, 300, NULL, 2},
    {"nav_fw_launch_accel", 1863, 1863, NULL, 2},
    {"nav_fw_launch_max_angle", 45, 45, NULL, 1},
    {"nav_fw_launch_detect_time", 40, 40, NULL, 2},
    {"nav_fw_launch_idle_motor_delay", 0, 0, NULL, 2},
    {"nav_fw_launch_wiggle_to_wake_idle", 0, 0, NULL, 1},
    {"nav_fw_launch_motor_delay", 500, 500, NULL, 2},
    {"nav_fw_launch_spinup_time", 100, 100, NULL, 2},
    {"nav_fw_launch_end_time", 3000, 3000, NULL, 2},
    {"nav_fw_launch_min_time", 0, 0, NULL, 2},
    {"nav_fw_launch_timeout", 5000, 5000, NULL, 2},
    {"nav_fw_launch_max_altitude", 0, 0, NULL, 2},
    {"nav_fw_launch_climb_angle", 18, 18, NULL, 1},
    {"nav_fw_launch_manual_throttle", 0, 0, NULL, 1},
    {"nav_fw_launch_land_abort_deadband", 100, 100, NULL, 2},
};

static uint32_t s_tableGeneration;
static uint32_t s_paramGetCalls;
static uint32_t s_bindCalls;

static testParam_t *findParam(const char *name)
{
    size_t i;

    if (name == NULL) {
        return NULL;
    }
    for (i = 0U; i < sizeof(s_params) / sizeof(s_params[0]); i++) {
        if (strcmp(name, s_params[i].name) == 0) {
            return &s_params[i];
        }
    }
    return NULL;
}

static void writeField(void *field, uint8_t width, int32_t value)
{
    if (width == 1U) {
        *(uint8_t *)field = (uint8_t)value;
    } else if (width == 2U) {
        *(uint16_t *)field = (uint16_t)value;
    } else {
        *(int32_t *)field = value;
    }
}

bool paramBind(const char *name, void *field)
{
    testParam_t *p = findParam(name);

    ++s_bindCalls;
    if (p == NULL || field == NULL) {
        return false;
    }
    p->field = field;
    writeField(field, p->width, p->value);
    return true;
}

bool paramGet(const char *name, int32_t *out)
{
    testParam_t *p = findParam(name);

    ++s_paramGetCalls;
    if (p == NULL || out == NULL) {
        return false;
    }
    *out = p->value;
    return true;
}

uint32_t paramTableGeneration(void)
{
    return s_tableGeneration;
}

static void setParam(const char *name, int32_t value)
{
    testParam_t *p = findParam(name);

    if (p == NULL) {
        return;
    }
    p->value = value;
    if (p->field != NULL) {
        writeField(p->field, p->width, value);
    }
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
    size_t i;

    for (i = 0U; i < sizeof(s_params) / sizeof(s_params[0]); i++) {
        s_params[i].field = NULL;
        s_params[i].value = s_params[i].defaultValue;
    }
    ++s_tableGeneration;
    s_paramGetCalls = 0U;
    s_bindCalls = 0U;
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

    setParam("nav_fw_launch_idle_thr", 1100);
    setParam("nav_fw_launch_idle_motor_delay", 500);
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

    setParam("nav_fw_launch_idle_thr", 1100);
    setParam("nav_fw_launch_wiggle_to_wake_idle", 2);
    setParam("nav_fw_launch_idle_motor_delay", 0);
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

    setParam("nav_fw_launch_manual_throttle", 1);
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

    setParam("nav_fw_launch_manual_throttle", 1);
    setParam("nav_fw_launch_max_altitude", 1000);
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

static void test_param_set_reaches_bound_config_without_tick_lookups(void)
{
    fwLaunch_t launch;
    fwLaunchInput_t in = makeInput();

    setParam("nav_fw_launch_manual_throttle", 1);
    setParam("nav_fw_launch_land_abort_deadband", 140);
    in.throttleStickLow = false;
    fwLaunchReset(&launch, 0);
    TEST_ASSERT_EQUAL_UINT8(1, fwLaunchConfig()->launch_manual_throttle);
    TEST_ASSERT_EQUAL_UINT16(140,
                             fwLaunchConfig()->launch_land_abort_deadband);

    setParam("nav_fw_launch_land_abort_deadband", 60);
    TEST_ASSERT_EQUAL_UINT16(60,
                             fwLaunchConfig()->launch_land_abort_deadband);

    s_paramGetCalls = 0U;
    s_bindCalls = 0U;
    fwLaunchUpdate(&launch, &in, 100);
    fwLaunchUpdate(&launch, &in, 200);
    TEST_ASSERT_EQUAL_UINT32(0U, s_paramGetCalls);
    TEST_ASSERT_EQUAL_UINT32(0U, s_bindCalls);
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
    RUN_TEST(test_param_set_reaches_bound_config_without_tick_lookups);
    return UNITY_END();
}
