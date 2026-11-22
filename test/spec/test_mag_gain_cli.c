/*
 * CLI tests for the raw magnetometer zero/gain parameters and the fixed-point
 * parameter formatting.  test_console.c is built with PARAM_DEFAULTS_NO_MIXER;
 * this target includes the same harness without that guard and runs the
 * magzero/maggain and decimal Q15/Q16 tests against the full table.
 */
#define TEST_CONSOLE_NO_MAIN
#include "test_console.c"

static const char *captureText(void)
{
    return (const char *)fcConsoleStubCapture();
}

static void test_maggain_unity_stores_1024(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set maggain_x = 1024\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_EQUAL_INT32(1024, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "maggain_x set to 1024\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "mag_scale")); /* historical name check */
}

static void test_get_maggain_prints_integers(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get maggain\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "maggain_x = 1024\r\n"
                                "Allowed range: 1 - 32767\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "maggain_y = 1024\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "maggain_z = 1024\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "mag_scale")); /* historical name check */
}

static void test_set_maggain_zero_is_rejected(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set maggain_x = 0\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "### ERROR: Invalid value."));
    TEST_ASSERT_TRUE(paramGet("maggain_x", &value));
    TEST_ASSERT_NOT_EQUAL_INT32(0, value);
    TEST_ASSERT_EQUAL_INT32(1024, value);
}

static void test_set_magzero_negative_is_accepted(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set magzero_x = -1234\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("magzero_x", &value));
    TEST_ASSERT_EQUAL_INT32(-1234, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "magzero_x set to -1234\r\n"));
}

static void test_old_mag_names_are_invalid(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get mag_scale\r\n" /* historical name check */
             "get mag_ofs\r\n" /* historical name check */
             "set mag_scale_x = 32767\r\n"); /* historical name check */
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "### ERROR: Invalid name"));
    TEST_ASSERT_NULL(strstr(captureText(), "mag_scale is internal")); /* historical name check */
    TEST_ASSERT_NULL(strstr(captureText(), "mag_scale_x set to")); /* historical name check */
}

static void test_dump_and_set_star_use_maggain(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump\r\n");
    processAll();
    processExtra(2000);

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set maggain_x = 1024\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set maggain_y = 1024\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set maggain_z = 1024\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "set mag_scale_x")); /* historical name check */

    fcConsoleStubClearCapture();
    feedText("set *\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "maggain_x = 1024 1 32767\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "mag_scale_x")); /* historical name check */
}

static void test_diff_uses_maggain(void)
{
    TEST_ASSERT_TRUE(paramSet("maggain_x", 2048, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff\r\n");
    processAll();
    processExtra(20);

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set maggain_x = 2048\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "set mag_scale_x")); /* historical name check */
}

static void test_q16_decimal_get_and_set(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("get att_kp\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "att_kp = 0.199997\r\n"
                                "Allowed range: -32768.000000 - 32767.999985\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "att_kp = 32768"));

    fcConsoleStubClearCapture();
    feedText("set att_kp = 0.5\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("att_kp", &value));
    TEST_ASSERT_EQUAL_INT32(32768, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "att_kp set to 0.500000\r\n"));

    fcConsoleStubClearCapture();
    feedText("get att_ki\r\n");
    processAll();

    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "att_ki = 0.005005\r\n"));

    fcConsoleStubClearCapture();
    feedText("set att_ki = 0.020004\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("att_ki", &value));
    TEST_ASSERT_EQUAL_INT32(1311, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "att_ki set to 0.020004\r\n"));
}

static void test_q15_decimal_get_and_set(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("get att_accel_lpf\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "att_accel_lpf = 0.222229\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "att_accel_lpf = 7282"));

    fcConsoleStubClearCapture();
    feedText("set att_accel_lpf = 0.222229\r\n"
             "set gyro_bias_x = 0.5\r\n"
             "set gyro_bias_y = -0.5\r\n"
             "set accel_ofs_x = 0.25\r\n"
             "set accel_scale_x = 1.0\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("att_accel_lpf", &value));
    TEST_ASSERT_EQUAL_INT32(7282, value);
    TEST_ASSERT_TRUE(paramGet("gyro_bias_x", &value));
    TEST_ASSERT_EQUAL_INT32(16384, value);
    TEST_ASSERT_TRUE(paramGet("gyro_bias_y", &value));
    TEST_ASSERT_EQUAL_INT32(-16384, value);
    TEST_ASSERT_TRUE(paramGet("accel_ofs_x", &value));
    TEST_ASSERT_EQUAL_INT32(8192, value);
    TEST_ASSERT_TRUE(paramGet("accel_scale_x", &value));
    TEST_ASSERT_EQUAL_INT32(32767, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "accel_scale_x set to 0.999969"));
}

static void test_q16_angle_and_turn_assist(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set angle_kp = 2.0\r\n"
             "set fw_turn_assist_yaw_gain = 1.5\r\n");
    processAll();

    TEST_ASSERT_TRUE(paramGet("angle_kp", &value));
    TEST_ASSERT_EQUAL_INT32(131072, value);
    TEST_ASSERT_TRUE(paramGet("fw_turn_assist_yaw_gain", &value));
    TEST_ASSERT_EQUAL_INT32(98304, value);
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "angle_kp set to 2.000000"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "fw_turn_assist_yaw_gain set to 1.500000"));

    fcConsoleStubClearCapture();
    feedText("get angle_kp\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "angle_kp = 2.000000\r\n"));
}

static void test_dump_and_set_star_use_decimal_q_values(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump\r\n");
    processAll();
    processExtra(2000);

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set att_kp = 0.199997\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "set att_accel_lpf = 0.222229\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "set accel_scale_x = 0.999969\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set magzero_x = 0\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(), "set angle_kp = 4.000000\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "set fw_turn_assist_yaw_gain = 1.000000\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "set att_kp = 32768"));
    TEST_ASSERT_NULL(strstr(captureText(), "set accel_scale_x = 32767"));
    TEST_ASSERT_NULL(strstr(captureText(), "set angle_kp = 262144"));

    fcConsoleStubClearCapture();
    feedText("set *\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "att_kp = 0.199997 -32768.000000 32767.999985\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "accel_scale_x = 0.999969 0.000000 0.999969\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(captureText(),
                                "angle_kp = 4.000000 0.000000 32767.999985\r\n"));
}

static void test_pid_debug_angle_kp_uses_decimal(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("pid\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr(captureText(), "angle_kp 4.000000\r\n"));
    TEST_ASSERT_NULL(strstr(captureText(), "angle_kp 262144"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_maggain_unity_stores_1024);
    RUN_TEST(test_get_maggain_prints_integers);
    RUN_TEST(test_set_maggain_zero_is_rejected);
    RUN_TEST(test_set_magzero_negative_is_accepted);
    RUN_TEST(test_old_mag_names_are_invalid);
    RUN_TEST(test_dump_and_set_star_use_maggain);
    RUN_TEST(test_diff_uses_maggain);
    RUN_TEST(test_q16_decimal_get_and_set);
    RUN_TEST(test_q15_decimal_get_and_set);
    RUN_TEST(test_q16_angle_and_turn_assist);
    RUN_TEST(test_dump_and_set_star_use_decimal_q_values);
    RUN_TEST(test_pid_debug_angle_kp_uses_decimal);
    return UNITY_END();
}
