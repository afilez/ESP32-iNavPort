#include "unity.h"

#include "console.h"
#include "fake_storage.h"
#include "fc_console_stub.h"
#include "fc/rc_modes.h"
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "protocol/ibus/ibus_slave.h"
#include "rx/rx.h"
#include "calibration.h"
#include "mixer.h"
#include "mock_i2c.h"
#include "nav/waypoint.h"
#include "param.h"
#include "port_config.h"
#include "sched/scheduler.h"
#include "sensors/sensor_bus.h"
#include "storage.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

void sensorBusTestReset(void);

void fcConsoleStubAdvanceMicros(uint32_t us);

/*
 * This target does not link the receiver layer; the console only reads the
 * published snapshot and the IBUS counters.  The definitions below are the
 * test-side seam for those symbols.
 */
static rcChannels_t s_rxChannels;
static rxRuntimeState_t s_rxState;

volatile uint32_t ibusSlaveByteCount;
volatile uint32_t ibusSlaveServoCount;
volatile uint32_t ibusSlaveRequestCount;
volatile uint8_t ibusSlaveLastLen;

static void rxStubReset(void)
{
    memset(&s_rxChannels, 0, sizeof(s_rxChannels));
    memset(&s_rxState, 0, sizeof(s_rxState));
    s_rxState.provider = RX_PROVIDER_NONE;
    ibusSlaveByteCount = 0;
    ibusSlaveServoCount = 0;
    ibusSlaveRequestCount = 0;
    ibusSlaveLastLen = 0;
}

static void rxStubSetState(rxProvider_e provider, uint8_t uartPort,
                           uint32_t baud, bool valid, uint32_t lastUpdateMs,
                           uint8_t linkQuality, uint8_t channelCount)
{
    s_rxState.provider = provider;
    s_rxState.uartPort = uartPort;
    s_rxState.baud = baud;
    s_rxState.valid = valid;
    s_rxState.lastUpdateMs = lastUpdateMs;
    s_rxState.linkQuality = linkQuality;
    s_rxState.channelCount = channelCount;
    s_rxChannels.count = channelCount;
    s_rxChannels.valid = valid;
    s_rxChannels.lastUpdateMs = lastUpdateMs;
    s_rxChannels.linkQuality = linkQuality;
}

static void rxStubSetChannel(uint8_t channel, uint16_t us)
{
    if (channel < RC_CHANNEL_COUNT) {
        s_rxChannels.us[channel] = us;
    }
}

static void rxStubSetIbus(uint32_t bytes, uint32_t servo, uint32_t requests,
                          uint8_t lastLen)
{
    ibusSlaveByteCount = bytes;
    ibusSlaveServoCount = servo;
    ibusSlaveRequestCount = requests;
    ibusSlaveLastLen = lastLen;
}

const rcChannels_t *rxGetChannels(void)
{
    return &s_rxChannels;
}

const rxRuntimeState_t *rxGetRuntimeState(void)
{
    return &s_rxState;
}

uint16_t rxGetChannelValue(uint8_t channel)
{
    if (channel >= s_rxChannels.count) {
        return 0;
    }
    return s_rxChannels.us[channel];
}

/*
 * This target does not link the PWM output layer; the console only reads the
 * last commanded pulses.  The definition here is the test-side seam.
 */
static uint16_t s_pwmPulses[MAX_SUPPORTED_SERVOS];

uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
{
    uint8_t count = 0;

    if (out == NULL) {
        return 0;
    }
    while (count < MAX_SUPPORTED_SERVOS && count < maxChannels) {
        out[count] = s_pwmPulses[count];
        count++;
    }
    return count;
}


/*
 * `wp` asks N4 for the waypoint count. This target deliberately does not link
 * nav/waypoint.c, so the empty waypoint list is provided here.
 */
uint16_t waypointCount(void)
{
    return 0U;
}

static const char s_banner[] =
    "\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n";
static const char s_prompt[] = "\r\n# ";

static const uint8_t s_apiVersionReply[] = {
    '$', 'M', '>', 0x03, 0x01, 0x00, 0x02, 0x05, 0x05
};

static int s_dispatchArgc;
static char s_dispatchArg0[16];
static char s_dispatchArg1[16];
static char s_dispatchArg2[16];

static char s_expected[16384];
static int s_expectedLen;

static const struct {
    const char *name;
    const char *suffix;
} s_helpRows[] = {
    { "adjrange", " - configure adjustment ranges" },
    { "assert", " - " },
    { "aux",
      " - configure modes\r\n\t"
      "[<index> <permanentId> <auxChannel> <start> <end>]\r\n\t"
      "[operator [OR|AND]]" },
    { "batch", " - start or end a batch of commands\r\n\tstart | end" },
    { "beeper", " - turn on/off beeper\r\n\tlist\r\n\t<+|->[name]" },
    { "bind_rx", " - initiate binding for RX SPI or SRXL2" },
    { "bootlog", " - show boot events" },
    { "calib", " - run sensor calibration\r\n\t[accel|gyro|abort|status]" },
    { "color", " - configure colors" },
    { "mode_color", " - configure mode and special colors" },
    { "cli_delay", " - CLI Delay\r\n\tDelay in ms" },
    { "defaults", " - reset to defaults and reboot" },
    { "dfu", " - DFU mode on reboot" },
    { "diff",
      " - list configuration changes from default\r\n\t"
      "[master|battery_profile|profile|rates|all] {showdefaults}" },
    { "dump",
      " - dump configuration\r\n\t"
      "[master|battery_profile|profile|rates|all] {showdefaults}" },
    { "eleres_bind", "" },
    { "exit", "" },
    { "feature", " - configure features\r\n\tlist\r\n\t<+|->[name]" },
    { "blackbox", " - configure blackbox fields\r\n\tlist\r\n\t<+|->[name]" },
    { "flash_erase", " - erase flash chip" },
    { "flash_info", " - show flash chip info" },
    { "flash_read", "\r\n\t<length> <address>" },
    { "flash_write", "\r\n\t<address> <message>" },
    { "fwapproach", " - Fixed Wing Approach Settings" },
    { "get", " - get variable value\r\n\t[name]" },
    { "gpspassthrough", " - passthrough gps to serial" },
    { "help", "" },
    { "i2cscan", " - scan the I2C bus for devices" },
    { "led", " - configure leds" },
    { "ledpinpwm",
      " - start/stop PWM on LED pin, 0..100 duty ratio\r\n\t[<value>]\r\n" },
    { "map", " - configure rc channel order\r\n\t[<map>]" },
    { "memory", " - view memory usage" },
    { "mixer", " - show the 16-servo mixer table\r\n\t"
               "<target> <source> <rate> <speed> <condition> <pulse>" },
    { "mmix", " - custom motor mixer" },
    { "mode", " - show output mode, validity, arm and active modes" },
    { "motor", " - get/set motor\r\n\t<index> [<value>]" },
    { "msc", " - switch into msc mode" },
    { "play_sound", "\r\n\t[<index>]\r\n" },
    { "profile", " - change profile\r\n\t[<index>]" },
    { "battery_profile", " - change battery profile\r\n\t[<index>]" },
    { "mixer_profile", " - change mixer profile\r\n\t[<index>]" },
    { "resource", " - view currently used resources" },
    { "rx", " - show receiver provider, link state and channels" },
    { "rxrange", " - configure rx channel ranges" },
    { "safehome", " - safe home list" },
    { "save", " - save and reboot" },
    { "sensors", " - show sensor status" },
    { "serial", " - configure serial ports" },
    { "serialpassthrough",
      " - passthrough serial data to port\r\n\t"
      "<id> [baud] [mode] : passthrough to serial" },
    { "servo", " - configure servos" },
    { "logic",
      " - configure logic conditions\r\n\t"
      "<rule> <enabled> <activatorId> <operation> <operand A type> "
      "<operand A value> <operand B type> <operand B value> <flags>\r\n"
      "\treset\r\n" },
    { "gvar",
      " - configure global variables\r\n\t"
      "<gvar> <default> <min> <max>\r\n\treset\r\n" },
    { "pid",
      " - show PID controller gains\r\n\t[roll|pitch|yaw]" },
    { "pitot",
      " - show MSP pitot pressure, temperature, age and counters" },
    { "osd_custom_elements",
      " - configurable OSD custom elements\r\n\t"
      "<#> <part0 type> <part0 value> <part1 type> <part1 value> "
      "<part2 type> <part2 value> <visibility type> <visibility value> "
      "<text>\r\n" },
    { "set", " - change setting\r\n\t[<name>=<value>]" },
    { "smix",
      " - servo mixer\r\n\t"
      "<rule> <servo> <source> <rate> <speed> <conditionId>\r\n\treset\r\n" },
    { "sd_info", " - sdcard info" },
    { "status", " - show status" },
    { "tasks", " - show task stats" },
    { "temp_sensor", " - change temp sensor settings" },
    { "version", " - show version" },
    { "wp", " - waypoint list" },
    { "osd_layout",
      " - get or set the layout of OSD items\r\n\t"
      "[<layout> [<item> [<col> <row> [<visible>]]]]" },
    { "timer_output_mode",
      " - get or set the outputmode for a given timer.\r\n\t"
      "[<timer> [<AUTO|MOTORS|SERVOS>]]" },
};

static const char *const s_stubNames[] = {
    "adjrange", "assert", "batch", "beeper", "bind_rx", "bootlog",
    "color", "mode_color", "cli_delay", "dfu", "eleres_bind", "feature",
    "blackbox", "flash_erase", "flash_info", "flash_read", "flash_write",
    "fwapproach", "gpspassthrough", "led", "ledpinpwm", "map", "memory",
    "mmix", "motor", "msc", "play_sound", "profile", "battery_profile",
    "mixer_profile", "resource", "rxrange", "safehome",
    "serialpassthrough", "servo", "logic", "gvar",
    "osd_custom_elements", "smix", "sd_info", "temp_sensor",
    "osd_layout", "timer_output_mode"
};

static bool dispatchCommand(int argc, char **argv)
{
    s_dispatchArgc = argc;
    s_dispatchArg0[0] = '\0';
    s_dispatchArg1[0] = '\0';
    s_dispatchArg2[0] = '\0';
    if (argc > 0) {
        strncpy(s_dispatchArg0, argv[0], sizeof(s_dispatchArg0) - 1);
    }
    if (argc > 1) {
        strncpy(s_dispatchArg1, argv[1], sizeof(s_dispatchArg1) - 1);
    }
    if (argc > 2) {
        strncpy(s_dispatchArg2, argv[2], sizeof(s_dispatchArg2) - 1);
    }
    return true;
}

static bool noopCommand(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    return true;
}

void setUp(void)
{
    fcConsoleStubReset();
    fakeStorageReset();
    mockI2cReset();
    sensorBusTestReset();
    schedulerTestReset();
    rxStubReset();
    s_dispatchArgc = 0;
    s_dispatchArg0[0] = '\0';
    s_dispatchArg1[0] = '\0';
    s_dispatchArg2[0] = '\0';
    s_expectedLen = 0;
    s_expected[0] = '\0';
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    (void)calibInit();
    TEST_ASSERT_TRUE(consoleInit());
}

void tearDown(void)
{
    schedulerStop();
}

static void feedBytes(const void *data, int len)
{
    fcConsoleStubFeed(data, len);
}

static void feedText(const char *text)
{
    feedBytes(text, (int)strlen(text));
}

static void processAll(void)
{
    while (fcConsoleStubPending() > 0) {
        consoleProcess();
    }
}

static void expectedReset(void)
{
    s_expectedLen = 0;
    s_expected[0] = '\0';
}

static void expectedAppend(const char *text)
{
    int len = (int)strlen(text);
    memcpy(&s_expected[s_expectedLen], text, (size_t)len);
    s_expectedLen += len;
    s_expected[s_expectedLen] = '\0';
}

static void expectedAppendBytes(const void *data, int len)
{
    memcpy(&s_expected[s_expectedLen], data, (size_t)len);
    s_expectedLen += len;
    s_expected[s_expectedLen] = '\0';
}

static void expectedAppendHelp(void)
{
    for (size_t i = 0; i < sizeof(s_helpRows) / sizeof(s_helpRows[0]); i++) {
        expectedAppend(s_helpRows[i].name);
        expectedAppend(s_helpRows[i].suffix);
        expectedAppend("\r\n");
    }
}

static void assertExpected(void)
{
    TEST_ASSERT_EQUAL_INT(s_expectedLen, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)s_expected,
                                 fcConsoleStubCapture(),
                                 (size_t)s_expectedLen);
}

static void enterCli(void)
{
    feedText("#");
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    fcConsoleStubAdvanceMillis(100);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
}

static void processExtra(int count)
{
    for (int i = 0; i < count; ++i) {
        consoleProcess();
    }
}

static void expectedAppendParamLine(const char *name, int32_t value)
{
    char line[64];

    snprintf(line, sizeof(line), "%s = %d\r\n", name, (int)value);
    expectedAppend(line);
}

static void expectedAppendSetLine(const char *name, int32_t value)
{
    char line[64];

    snprintf(line, sizeof(line), "set %s = %d\r\n", name, (int)value);
    expectedAppend(line);
}

static void expectedAppendDefaultSetLine(const char *name, int32_t value)
{
    char line[64];

    snprintf(line, sizeof(line), "#set %s = %d\r\n", name, (int)value);
    expectedAppend(line);
}

static void expectedAppendDumpHeader(void)
{
    expectedAppend("\r\n# version\r\n");
    expectedAppend("# INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("# GCC-test\r\n");
    expectedAppend("\r\n# master\r\n");
}

static void expectedAppendDumpTail(void)
{
    expectedAppend("\r\n# save configuration\r\nsave\r\n");
}

static void expectedAppendDumpDefaults(void)
{
    expectedAppendSetLine("att_kp", 32768);
    expectedAppendSetLine("att_ki", 1311);
    expectedAppendSetLine("att_accel_lpf", 7282);
    expectedAppendSetLine("att_yaw_ref", 0);
    expectedAppendSetLine("serial_port_0_function", 2);
    expectedAppendSetLine("serial_port_1_function", 4);
    expectedAppendSetLine("serial_port_2_function", 0);
    expectedAppendSetLine("serial_port_0_baud", 420000);
    expectedAppendSetLine("serial_port_1_baud", 9600);
    expectedAppendSetLine("serial_port_2_baud", 0);
    expectedAppendSetLine("serialrx_provider", 0);
    expectedAppendSetLine("serialrx_uart", 0);
}

static void expectedAppendGetRange(const char *min, const char *max)
{
    expectedAppend("Allowed range: ");
    expectedAppend(min);
    expectedAppend(" - ");
    expectedAppend(max);
    expectedAppend("\r\n\r\n");
}

static void expectedAppendGetValues(const char *values)
{
    expectedAppend("Allowed values: ");
    expectedAppend(values);
    expectedAppend("\r\n\r\n");
}

static void test_entry_waits_for_100ms_quiet(void)
{
    feedText("#");
    consoleProcess();

    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());

    fcConsoleStubAdvanceMillis(99);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());

    fcConsoleStubAdvanceMillis(1);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());

    expectedReset();
    expectedAppend(s_banner);
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_empty_enter_produces_nothing(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
    TEST_ASSERT_FALSE(consolePromptPending());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
}

static void test_backspace_echo_then_help(void)
{
    static const uint8_t input[] = {
        'h', 'e', 'l', 'x', 0x7F, 'p', '\r', '\n'
    };

    enterCli();
    fcConsoleStubClearCapture();

    feedBytes(input, (int)sizeof(input));
    processAll();

    expectedReset();
    expectedAppend("helx\010 \010p\r\n");
    expectedAppendHelp();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_ctrl_d_exits_from_empty_line(void)
{
    static const uint8_t ctrlD = 0x04;

    enterCli();
    fcConsoleStubClearCapture();

    feedBytes(&ctrlD, 1);
    processAll();

    expectedReset();
    expectedAppend("\r\nLeaving CLI mode, unsaved changes lost."
                   "\r\n\r\nRebooting");
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
}

static void test_ctrl_l_clears_screen_and_keeps_buffer(void)
{
    static const uint8_t ctrlL = 0x0C;

    enterCli();
    feedText("ab");
    processAll();
    fcConsoleStubClearCapture();

    feedBytes(&ctrlL, 1);
    processAll();

    expectedReset();
    expectedAppend("\033[2J\033[1;1H");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("c\r\n");
    processAll();

    expectedReset();
    expectedAppend("c\r\n");
    expectedAppend("### ERROR: Unknown command, try 'help'");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_tab_completion_unique(void)
{
    static const uint8_t tab = '\t';

    enterCli();
    fcConsoleStubClearCapture();

    feedText("he");
    feedBytes(&tab, 1);
    processAll();

    expectedReset();
    expectedAppend("help ");
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("\r\n");
    processAll();

    expectedReset();
    expectedAppend("\r\n");
    expectedAppendHelp();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_tab_completion_no_match(void)
{
    static const uint8_t tab = '\t';

    enterCli();
    fcConsoleStubClearCapture();

    feedText("zzz");
    feedBytes(&tab, 1);
    processAll();

    expectedReset();
    expectedAppend("zzz");
    assertExpected();

    feedText("\r\n");
    processAll();

    expectedReset();
    expectedAppend("zzz\r\n");
    expectedAppend("### ERROR: Unknown command, try 'help'");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_help_lists_all_commands_in_order(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("help\r\n");
    processAll();

    expectedReset();
    expectedAppend("help\r\n");
    expectedAppendHelp();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_version_command(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("version\r\n");
    processAll();

    expectedReset();
    expectedAppend("version\r\n");
    expectedAppend("# INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("# GCC-test\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_status_command(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, "
                   "System rate: 0\r\n");
    expectedAppend("Arming disabled flags:\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mode_command_reports_fields(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("mode\r\n");
    processAll();

    expectedReset();
    expectedAppend("mode\r\n");
    expectedAppend("output_mode MANUAL\r\n");
    expectedAppend("nav_valid 0\r\n");
    expectedAppend("attitude_valid 0\r\n");
    expectedAppend("armed 0\r\n");
    expectedAppend("rearm_required 0\r\n");
    expectedAppend("active_boxes none\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mode_command_reports_active_arm_and_status(void)
{
    rxStubSetState(RX_PROVIDER_NONE, 0, 0, true, 100, 0, 6);
    rxStubSetChannel(4, 2000);
    updateActivatedModes();
    consoleSetModeStatus(OUTPUT_MODE_STAB, true, true);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mode\r\n");
    processAll();

    expectedReset();
    expectedAppend("mode\r\n");
    expectedAppend("output_mode STAB\r\n");
    expectedAppend("nav_valid 1\r\n");
    expectedAppend("attitude_valid 1\r\n");
    expectedAppend("armed 0\r\n");
    expectedAppend("rearm_required 0\r\n");
    expectedAppend("active_boxes ARM\r\n");
    expectedAppend("aux 0 ARM 0 1500 2100\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_pid_lists_all_axes(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("pid\r\n");
    processAll();

    expectedReset();
    expectedAppend("pid\r\n");
    expectedAppend("axis        P      I      D\r\n");
    expectedAppend("roll     3277   6554      0\r\n");
    expectedAppend("pitch    3277   6554      0\r\n");
    expectedAppend("yaw     19661   6554      0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_pid_lists_one_axis(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("pid yaw\r\n");
    processAll();

    expectedReset();
    expectedAppend("pid yaw\r\n");
    expectedAppend("yaw     19661   6554      0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_pid_rejects_unknown_axis(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("pid aileron\r\n");
    processAll();

    expectedReset();
    expectedAppend("pid aileron\r\n");
    expectedAppend("### ERROR: Invalid PID axis\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_wp_empty_list(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("wp\r\n");
    processAll();

    expectedReset();
    expectedAppend("wp\r\n");
    expectedAppend("#wp 0\r\n");
    expectedAppend("Waypoint detail listing requires a waypoint getter\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void addImuDevice(void)
{
    mockI2cSetDevice(0x68, true);
    mockI2cSetRegister(0x68, 0x75, 0x68);
}

static void setI2cRegister16(uint8_t addr, uint8_t reg, int16_t value)
{
    mockI2cSetRegister(addr, reg, (uint8_t)((uint16_t)value >> 8));
    mockI2cSetRegister(addr, (uint8_t)(reg + 1),
                       (uint8_t)((uint16_t)value & 0xFFU));
}

static void setImuRegister16(uint8_t reg, int16_t value)
{
    setI2cRegister16(0x68, reg, value);
}

static void setImuSample(void)
{
    setImuRegister16(0x3B, 100);
    setImuRegister16(0x3D, -200);
    setImuRegister16(0x3F, 300);
    setImuRegister16(0x41, 0);
    setImuRegister16(0x43, 1);
    setImuRegister16(0x45, 2);
    setImuRegister16(0x47, 3);
}

static void addBaroDevice(void)
{
    mockI2cSetDevice(0x77, true);
    mockI2cSetRegister(0x77, 0xD0, 0x55);
    setI2cRegister16(0x77, 0xAA, 408);
    setI2cRegister16(0x77, 0xAC, -72);
    setI2cRegister16(0x77, 0xAE, -14383);
    setI2cRegister16(0x77, 0xB0, 32741);
    setI2cRegister16(0x77, 0xB2, 32757);
    setI2cRegister16(0x77, 0xB4, 23153);
    setI2cRegister16(0x77, 0xB6, 6190);
    setI2cRegister16(0x77, 0xB8, 4);
    setI2cRegister16(0x77, 0xBA, -32768);
    setI2cRegister16(0x77, 0xBC, -8711);
    setI2cRegister16(0x77, 0xBE, 2868);
    setI2cRegister16(0x77, 0xF6, 27898);
}

static void setBaroPressureRaw(void)
{
    uint32_t value = (uint32_t)23843 << 8;

    mockI2cSetRegister(0x77, 0xF6, (uint8_t)(value >> 16));
    mockI2cSetRegister(0x77, 0xF7, (uint8_t)(value >> 8));
    mockI2cSetRegister(0x77, 0xF8, (uint8_t)value);
}

static void addMagDevice(void)
{
    mockI2cSetDevice(0x0D, true);
    mockI2cSetRegister(0x0D, 0x0D, 0xFF);
    mockI2cSetRegister(0x0D, 0x00, 0xE0);
    mockI2cSetRegister(0x0D, 0x01, 0x2E);
    mockI2cSetRegister(0x0D, 0x02, 0x20);
    mockI2cSetRegister(0x0D, 0x03, 0xD1);
    mockI2cSetRegister(0x0D, 0x04, 0x70);
    mockI2cSetRegister(0x0D, 0x05, 0x17);
}

static void slowConsoleTask(void *arg)
{
    (void)arg;
    fcConsoleStubAdvanceMicros(11000U);
}

static void expectedAppendSensorRow(const char *device, const char *part,
                                    const char *addr, const char *id,
                                    const char *status, const char *present,
                                    unsigned long errors, const char *age,
                                    const char *data)
{
    char line[128];

    snprintf(line, sizeof(line),
             "%-7s %-10s %-5s %-5s %-11s %-7s %6lu %7s  %s\r\n", device,
             part, addr, id, status, present, errors, age, data);
    expectedAppend(line);
}

static void expectedAppendAbsentSensors(void)
{
    expectedAppendSensorRow("IMU", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
}

static void expectedAppendImuSamples(unsigned long samples)
{
    char line[32];

    snprintf(line, sizeof(line), "IMU samples: %lu\r\n", samples);
    expectedAppend(line);
}

static void expectedAppendImuSoak(unsigned long maxGapUs, const char *frozen)
{
    char line[64];

    snprintf(line, sizeof(line), "IMU max gap: %lu us, frozen: %s\r\n",
             maxGapUs, frozen);
    expectedAppend(line);
}

static void test_sensors_absent_devices(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendAbsentSensors();
    expectedAppendImuSamples(0UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_present_imu_reports_values_and_age(void)
{
    addImuDevice();
    setImuSample();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "MPU6050", "0x68", "0x68", "ok", "yes",
                            0UL, "100", "accel 100 -200 300 gyro 1 2 3");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendImuSamples(1UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_present_baro_reports_pressure_and_temperature(void)
{
    addBaroDevice();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();
    fcConsoleStubAdvanceMillis(6U);
    sensorBusProcess500Hz();
    setBaroPressureRaw();
    fcConsoleStubAdvanceMillis(5U);
    sensorBusProcess500Hz();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("baro", "BMP180", "0x77", "0x55", "ok", "yes",
                            0UL, "100", "pressure 69964 Pa temp 1500 cC");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendImuSamples(0UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_present_mag_reports_axes(void)
{
    addMagDevice();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "QMC5883L", "0x0D", "0xFF", "ok", "yes",
                            0UL, "100", "mag 16384 -16384 8192");
    expectedAppendImuSamples(0UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_hides_stale_values_after_device_loss(void)
{
    addImuDevice();
    setImuSample();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    sensorBusProcess500Hz();

    mockI2cSetDevice(0x68, false);
    sensorBusProcess500Hz();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "MPU6050", "0x68", "0x68", "ok", "yes", 1UL,
                            "-", "no sample");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendImuSamples(1UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_reports_imu_sample_count(void)
{
    addImuDevice();
    setImuSample();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    for (int i = 0; i < 3; i++) {
        sensorBusProcess500Hz();
    }

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "MPU6050", "0x68", "0x68", "ok", "yes",
                            0UL, "100", "accel 100 -200 300 gyro 1 2 3");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendImuSamples(3UL);
    expectedAppendImuSoak(0UL, "no");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_sensors_reports_imu_soak_metrics(void)
{
    addImuDevice();
    setImuSample();
    fcConsoleStubSetMillis(1000U);

    TEST_ASSERT_TRUE(sensorBusInit());
    for (int i = 0; i < 10; i++) {
        sensorBusProcess500Hz();
        if (i < 9) {
            fcConsoleStubAdvanceMicros(10000U);
        }
    }

    enterCli();
    fcConsoleStubClearCapture();

    feedText("sensors\r\n");
    processAll();

    expectedReset();
    expectedAppend("sensors\r\n");
    expectedAppend("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    expectedAppendSensorRow("IMU", "MPU6050", "0x68", "0x68", "ok", "yes",
                            0UL, "100", "accel 100 -200 300 gyro 1 2 3");
    expectedAppendSensorRow("baro", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendSensorRow("mag", "unknown", "-", "-", "absent", "no", 0UL,
                            "-", "absent");
    expectedAppendImuSamples(10UL);
    expectedAppendImuSoak(10000UL, "yes");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_i2cscan_lists_acknowledging_addresses(void)
{
    mockI2cSetDevice(0x1EU, true);
    mockI2cSetRegister(0x1EU, 0x00, 0x48);
    mockI2cSetRegister(0x1EU, 0x01, 0x34);
    mockI2cSetRegister(0x1EU, 0x02, 0x33);
    mockI2cSetRegister(0x1EU, 0x03, 0x00);
    mockI2cSetDevice(0x68U, true);
    mockI2cSetRegister(0x68U, 0x00, 0x68);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("i2cscan\r\n");
    processAll();

    expectedReset();
    expectedAppend("i2cscan\r\n");
    expectedAppend("0x1E: 48 34 33 00\r\n");
    expectedAppend("0x68: 68 00 00 00\r\n");
    expectedAppend("i2cscan: 2 device(s)\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_tasks_reports_stats_and_cpu_estimate(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 100U, slowConsoleTask, NULL));
    TEST_ASSERT_TRUE(schedulerStart());

    fcConsoleStubAdvanceMicros(10000U);
    schedulerTick();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("tasks\r\n");
    processAll();

    expectedReset();
    expectedAppend("tasks\r\n");
    expectedAppend("Task                 Rate  Runs      Overruns  Int(us)  CPU%\r\n");
    expectedAppend("slow                  100         1         1     10000  110.0%\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_exit_command(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("exit\r\n");
    processAll();

    expectedReset();
    expectedAppend("exit\r\n");
    expectedAppend("\r\nLeaving CLI mode, unsaved changes lost."
                   "\r\n\r\nRebooting");
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
}

static void test_stub_sweep(void)
{
    enterCli();

    for (size_t i = 0; i < sizeof(s_stubNames) / sizeof(s_stubNames[0]); i++) {
        fcConsoleStubClearCapture();
        feedText(s_stubNames[i]);
        feedText("\r\n");
        processAll();

        expectedReset();
        expectedAppend(s_stubNames[i]);
        expectedAppend("\r\n### ERROR: unavailable\r\n");
        expectedAppend(s_prompt);
        assertExpected();
        TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    }
}

static void test_unknown_command(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("nope\r\n");
    expectedAppend("### ERROR: Unknown command, try 'help'");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_lists_twelve_conditions(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux\r\n");
    expectedAppend("aux 0 0 0 1500 2100 idle\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900 idle\r\n", i);
        expectedAppend(line);
    }
    expectedAppend("aux operator OR\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_writes_condition(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux 0 12 1 1000 1200\r\n");
    processAll();
    fcConsoleStubClearCapture();

    feedText("aux\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux\r\n");
    expectedAppend("aux 0 12 1 1000 1200 idle\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900 idle\r\n", i);
        expectedAppend(line);
    }
    expectedAppend("aux operator OR\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_invalid_argument_clears_slot(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux 0 999 0 1500 2100\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux 0 999 0 1500 2100\r\n");
    expectedAppend("### ERROR: invalid aux argument, slot cleared\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("aux\r\n");
    processAll();
    expectedReset();
    expectedAppend("aux\r\n");
    expectedAppend("aux 0 255 0 900 900 idle\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900 idle\r\n", i);
        expectedAppend(line);
    }
    expectedAppend("aux operator OR\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_operator_get_and_set(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux operator\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux operator\r\n");
    expectedAppend("aux operator OR\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("aux operator AND\r\n");
    processAll();
    fcConsoleStubClearCapture();
    feedText("aux operator\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux operator\r\n");
    expectedAppend("aux operator AND\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mixer_lists_sixteen_rows(void)
{
    static const servoMixer_t rules[6] = {
        { 0, INPUT_STABILIZED_ROLL, 50, 0, -1 },
        { 1, INPUT_STABILIZED_PITCH, -25, 0, -1 },
        { 2, INPUT_STABILIZED_THROTTLE, 100, 0, -1 },
        { 3, INPUT_STABILIZED_YAW, 300, 0, -1 },
        { 4, INPUT_RC_CH5, 75, 5, 0 },
        { 5, INPUT_GVAR_0, -10, 0, 3 },
    };

    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        s_pwmPulses[i] = 1500;
    }
    for (uint8_t i = 0; i < 6; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &rules[i]));
    }

    s_pwmPulses[0] = 1507;
    s_pwmPulses[1] = 1521;
    s_pwmPulses[2] = 1000;
    s_pwmPulses[3] = 1449;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mixer\r\n");
    processAll();

    expectedReset();
    expectedAppend("mixer\r\n");
    expectedAppend("mixer 0 ROLL 50 0 -1 1507\r\n");
    expectedAppend("mixer 1 PITCH -25 0 -1 1521\r\n");
    expectedAppend("mixer 2 THROTTLE 100 0 -1 1000\r\n");
    expectedAppend("mixer 3 YAW 300 0 -1 1449\r\n");
    expectedAppend("mixer 4 RC_CH5 75 5 0 1500\r\n");
    expectedAppend("mixer 5 GVAR0 -10 0 3 1500\r\n");
    /* Rows 6..15 are the still-zeroed rule slots: target 0, stabilized roll,
     * rate 0, speed 0, condition -1 ("always"), midpoint 1500. */
    for (int i = 6; i < (int)MAX_SUPPORTED_SERVOS; i++) {
        expectedAppend("mixer 0 ROLL 0 0 -1 1500\r\n");
    }
    expectedAppend(s_prompt);
    assertExpected();
}

/*
 * PARAM_DEFAULTS_NO_MIXER leaves the rule table empty, but the command must
 * still print one row per logical servo slot with default fields.
 */
static void test_mixer_empty_table_still_prints_sixteen_rows(void)
{
    servoMixer_t zeroed = { 0, INPUT_STABILIZED_ROLL, 0, 0, -1 };

    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &zeroed));
    }
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        s_pwmPulses[i] = 1500;
    }

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mixer\r\n");
    processAll();

    expectedReset();
    expectedAppend("mixer\r\n");
    for (int i = 0; i < (int)MAX_SUPPORTED_SERVOS; i++) {
        expectedAppend("mixer 0 ROLL 0 0 -1 1500\r\n");
    }
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_marks_active_slot(void)
{
    rxStubSetState(RX_PROVIDER_NONE, 0, 0, true, 100, 0, 6);
    rxStubSetChannel(4, 2000);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux\r\n");
    expectedAppend("aux 0 0 0 1500 2100 active\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900 idle\r\n", i);
        expectedAppend(line);
    }
    expectedAppend("aux operator OR\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mode_reports_active_boxes_by_name(void)
{
    modeActivationCondition_t angle = {BOXANGLE, 1, {0, 48}};

    rxStubSetState(RX_PROVIDER_NONE, 0, 0, true, 100, 0, 6);
    rxStubSetChannel(4, 2000);
    rxStubSetChannel(5, 1500);
    TEST_ASSERT_TRUE(rcModesSetCondition(1, &angle));
    updateActivatedModes();
    consoleSetModeStatus(OUTPUT_MODE_STAB, false, true);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mode\r\n");
    processAll();

    expectedReset();
    expectedAppend("mode\r\n");
    expectedAppend("output_mode STAB\r\n");
    expectedAppend("nav_valid 0\r\n");
    expectedAppend("attitude_valid 1\r\n");
    expectedAppend("armed 0\r\n");
    expectedAppend("rearm_required 0\r\n");
    expectedAppend("active_boxes ARM,ANGLE\r\n");
    expectedAppend("aux 0 ARM 0 1500 2100\r\n");
    expectedAppend("aux 1 ANGLE 1 900 2100\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void expectedAppendPitotNoFrame(void)
{
    expectedAppend("status pitot msp: no-frame age=0ms dp=0mPa temp=0cC "
                   "cal=0 frames=0 rejected=0 crcErr=0\r\n");
    expectedAppend("diff_pa 0.0\r\n");
    expectedAppend("temp_cdeg 0\r\n");
    expectedAppend("age_ms 0\r\n");
    expectedAppend("valid 0\r\n");
    expectedAppend("calibrated 0\r\n");
    expectedAppend("frames 0\r\n");
    expectedAppend("rejected 0\r\n");
    expectedAppend("checksum_errors 0\r\n");
}

static void test_pitot_reports_air_sensor_state(void)
{
    const char *capture;
    uint32_t frames;
    uint32_t rejected;
    uint32_t checksumErrors;

    enterCli();
    mspProtocolStatsReset();
    TEST_ASSERT_TRUE(mspSensorInit());
    fcConsoleStubClearCapture();

    feedText("pitot\r\n");
    processAll();

    expectedReset();
    expectedAppend("pitot\r\n");
    expectedAppendPitotNoFrame();
    expectedAppend(s_prompt);
    assertExpected();

    capture = (const char *)fcConsoleStubCapture();
    TEST_ASSERT_NOT_NULL(strstr(capture, "pitot msp: no-frame"));
    TEST_ASSERT_NOT_NULL(strstr(capture, "frames"));
    TEST_ASSERT_NOT_NULL(strstr(capture, "rejected"));
    TEST_ASSERT_NOT_NULL(strstr(capture, "checksum_errors"));
    TEST_ASSERT_NOT_NULL(strstr(capture, "crcErr"));

    frames = mspSensorGetFrameCount();
    rejected = mspSensorGetRejectedFrameCount();
    checksumErrors = mspSensorGetChecksumErrorCount();
    TEST_ASSERT_EQUAL_UINT32(0, frames);
    TEST_ASSERT_EQUAL_UINT32(0, rejected);
    TEST_ASSERT_EQUAL_UINT32(0, checksumErrors);

    fcConsoleStubClearCapture();
    feedText("pitot\r\n");
    processAll();

    TEST_ASSERT_EQUAL_UINT32(frames, mspSensorGetFrameCount());
    TEST_ASSERT_EQUAL_UINT32(rejected, mspSensorGetRejectedFrameCount());
    TEST_ASSERT_EQUAL_UINT32(checksumErrors,
                             mspSensorGetChecksumErrorCount());

    expectedReset();
    expectedAppend("pitot\r\n");
    expectedAppendPitotNoFrame();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_serial_command_lists_ports(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial\r\n");
    expectedAppend("serial 0 0x40 0 0 0 0\r\n");
    expectedAppend("serial 1 0x2 0 9600 0 0\r\n");
    expectedAppend("serial 2 0x0 0 0 0 0\r\n");
    expectedAppend("serial 3 0x1 115200 0 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_rx_reports_ibus_snapshot(void)
{
    rxStubSetState(RX_PROVIDER_IBUS, 0, 115200, true, 0, 77, 2);
    rxStubSetChannel(0, 1500);
    rxStubSetChannel(1, 1000);
    rxStubSetIbus(64, 1, 0, 32);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("rx\r\n");
    processAll();

    expectedReset();
    expectedAppend("rx\r\n");
    expectedAppend("provider IBUS\r\n");
    expectedAppend("uart 0\r\n");
    expectedAppend("baud 115200\r\n");
    expectedAppend("valid 1\r\n");
    expectedAppend("age_ms 100\r\n");
    expectedAppend("link_quality 77\r\n");
    expectedAppend("channels 2\r\n");
    expectedAppend("ibus_bytes 64\r\n");
    expectedAppend("ibus_servo 1\r\n");
    expectedAppend("ibus_requests 0\r\n");
    expectedAppend("ibus_last_len 32\r\n");
    expectedAppend("ch 0 1500\r\n");
    expectedAppend("ch 1 1000\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_rx_reports_none_provider(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("rx\r\n");
    processAll();

    expectedReset();
    expectedAppend("rx\r\n");
    expectedAppend("provider NONE\r\n");
    expectedAppend("uart 0\r\n");
    expectedAppend("baud 0\r\n");
    expectedAppend("valid 0\r\n");
    expectedAppend("age_ms 100\r\n");
    expectedAppend("link_quality 0\r\n");
    expectedAppend("channels 0\r\n");
    expectedAppend("ibus_bytes -\r\n");
    expectedAppend("ibus_servo -\r\n");
    expectedAppend("ibus_requests -\r\n");
    expectedAppend("ibus_last_len -\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_stub_map_reply(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("map\r\n");
    processAll();

    expectedReset();
    expectedAppend("map\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_line_overflow_is_ignored(void)
{
    char input[66];
    int pos = 0;

    enterCli();
    fcConsoleStubClearCapture();

    for (int i = 0; i < 64; i++) {
        input[pos++] = 'A';
    }
    input[pos++] = '\r';
    input[pos++] = '\n';
    feedBytes(input, pos);
    processAll();

    expectedReset();
    for (int i = 0; i < 63; i++) {
        expectedAppend("A");
    }
    expectedAppend("\r\n### ERROR: Unknown command, try 'help'");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_msp_v1_reply_unchanged(void)
{
    static const uint8_t request[] = {'$', 'M', '<', 0x00, 0x01, 0x01};

    feedBytes(request, (int)sizeof(request));
    processAll();

    TEST_ASSERT_EQUAL_INT((int)sizeof(s_apiVersionReply),
                          fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(s_apiVersionReply,
                                 fcConsoleStubCapture(),
                                 sizeof(s_apiVersionReply));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_UINT32(0, consoleErrorCount());
}

static void test_msp_v2_request_replies_in_v2(void)
{
    /* A '$X<' request is answered with '$X>' even when the command id fits in
     * 8 bits: iNav replies with the request's framing version
     * (iNav/6.0/src/main/msp/msp_serial.c:304,412-416). */
    static const uint8_t expected[] = {
        '$', 'X', '>', 0x00, 0x01, 0x00, 0x03, 0x00, 0x00, 0x02, 0x05, 0xA6
    };
    uint8_t frame[16];
    const uint8_t header[5] = {0x00, 0x01, 0x00, 0x00, 0x00};
    int pos = 0;

    frame[pos++] = '$';
    frame[pos++] = 'X';
    frame[pos++] = '<';
    memcpy(&frame[pos], header, sizeof(header));
    pos += (int)sizeof(header);
    frame[pos++] = mspCrc8DvbS2(0, header, (int)sizeof(header));

    feedBytes(frame, pos);
    processAll();

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, fcConsoleStubCapture(),
                                 sizeof(expected));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
}

static void test_msp_v2_command_reply_reparses(void)
{
    const uint8_t header[5] = {0x00, 0x02, 0x20, 0x00, 0x00};
    uint8_t request[16];
    const uint8_t *reply;
    int replyLen;
    uint8_t crc = 0;
    int pos = 0;

    request[pos++] = '$';
    request[pos++] = 'X';
    request[pos++] = '<';
    memcpy(&request[pos], header, sizeof(header));
    pos += (int)sizeof(header);
    request[pos++] = mspCrc8DvbS2(0, header, (int)sizeof(header));

    feedBytes(request, pos);
    processAll();

    reply = fcConsoleStubCapture();
    replyLen = fcConsoleStubCaptureLen();
    TEST_ASSERT_GREATER_THAN(9, replyLen);
    TEST_ASSERT_EQUAL_HEX8('$', reply[0]);
    TEST_ASSERT_EQUAL_HEX8('X', reply[1]);
    TEST_ASSERT_EQUAL_HEX8('>', reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0x02, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, reply[5]);
    TEST_ASSERT_EQUAL_HEX8((uint8_t)(replyLen - 9), reply[6]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[7]);
    crc = mspCrc8DvbS2(crc, &reply[3], 5);
    crc = mspCrc8DvbS2(crc, &reply[8], replyLen - 9);
    TEST_ASSERT_EQUAL_HEX8(crc, reply[replyLen - 1]);

    mspPacketReset();
    for (int i = 0; i < replyLen; i++) {
        mspProcessByte(reply[i]);
    }
    TEST_ASSERT_EQUAL(MSP_STATE_COMMAND_RECEIVED, mspGetState());
    TEST_ASSERT_EQUAL_UINT8(2, mspGetPacket()->version);
    TEST_ASSERT_EQUAL_UINT16(0x2002, mspGetPacket()->cmd);
    mspPacketReset();
}

static void test_msp_error_frame_v1_bytes(void)
{
    /* '$' 'M' '!' size=0 cmd, then the XOR over size + cmd only; the magic and
     * direction bytes are excluded (iNav msp_serial.c:304-320). */
    static const uint8_t expected[] = {'$', 'M', '!', 0x00, 0xD2, 0xD2};
    uint8_t buf[8];

    memset(buf, 0xAA, sizeof(buf));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected),
                          mspEncodeErrorPacket(210, 0, buf, (int)sizeof(buf)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, sizeof(expected));
    TEST_ASSERT_EQUAL_HEX8(mspChecksumXor(&buf[3], 2), buf[5]);
}

static void test_msp_error_frame_v2_bytes(void)
{
    /* '$' 'X' '!' flags=0 cmd(2 LE) size=0 CRC over flags..size. */
    static const uint8_t expected[] = {
        '$', 'X', '!', 0x00, 0x09, 0x10, 0x00, 0x00, 0x0B
    };
    uint8_t buf[12];

    memset(buf, 0xAA, sizeof(buf));
    TEST_ASSERT_EQUAL_INT((int)sizeof(expected),
                          mspEncodeErrorPacket(0x1009, 2, buf,
                                               (int)sizeof(buf)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, buf, sizeof(expected));
    TEST_ASSERT_EQUAL_HEX8(0x0B, mspCrc8DvbS2(0, &buf[3], 5));
}

static void test_msp_error_frame_small_buffer_writes_nothing(void)
{
    uint8_t buf[8];

    memset(buf, 0xAA, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(0, mspEncodeErrorPacket(1, 0, buf, 5));
    TEST_ASSERT_EQUAL_HEX8(0xAA, buf[0]);

    memset(buf, 0xAA, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(0, mspEncodeErrorPacket(1, 2, buf, 8));
    TEST_ASSERT_EQUAL_HEX8(0xAA, buf[0]);
}

static void test_msp_v1_unknown_command_gets_error_frame(void)
{
    /* Id 0x00FE (MSP_DEBUG) is not in the command table. Silence here made the
     * Configurator wait for its reply timeout and retry the request every few
     * seconds. */
    static const uint8_t request[] = {'$', 'M', '<', 0x00, 0xFE, 0xFE};
    static const uint8_t expected[] = {'$', 'M', '!', 0x00, 0xFE, 0xFE};

    feedBytes(request, (int)sizeof(request));
    processAll();

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, fcConsoleStubCapture(),
                                 sizeof(expected));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
}

static void test_msp_v2_unknown_command_gets_error_frame(void)
{
    /* 0x00FE is not in the command table; the request was v2, so the error
     * reply must be v2 as well. */
    static const uint8_t expected[] = {
        '$', 'X', '!', 0x00, 0xFE, 0x00, 0x00, 0x00, 0xA7
    };
    const uint8_t header[5] = {0x00, 0xFE, 0x00, 0x00, 0x00};
    uint8_t request[16];
    int pos = 0;

    request[pos++] = '$';
    request[pos++] = 'X';
    request[pos++] = '<';
    memcpy(&request[pos], header, sizeof(header));
    pos += (int)sizeof(header);
    request[pos++] = mspCrc8DvbS2(0, header, (int)sizeof(header));

    feedBytes(request, pos);
    processAll();

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, fcConsoleStubCapture(),
                                 sizeof(expected));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
}

static void test_msp_then_pending_cli_entry(void)
{
    static const uint8_t request[] = {'$', 'M', '<', 0x00, 0x01, 0x01};

    feedText("#");
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());

    fcConsoleStubSetMillis(50);
    feedBytes(request, (int)sizeof(request));
    consoleProcess();

    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    TEST_ASSERT_EQUAL_INT((int)sizeof(s_apiVersionReply),
                          fcConsoleStubCaptureLen());

    fcConsoleStubSetMillis(150);
    consoleProcess();

    expectedReset();
    expectedAppendBytes(s_apiVersionReply, (int)sizeof(s_apiVersionReply));
    expectedAppend(s_banner);
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
}

static void test_short_write_drops_reply_once(void)
{
    static const uint8_t request[] = {'$', 'M', '<', 0x00, 0x01, 0x01};

    fcConsoleStubSetWriteLimit(2);
    feedBytes(request, (int)sizeof(request));
    processAll();

    TEST_ASSERT_EQUAL_INT(2, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_UINT32(1, consoleErrorCount());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());

    consoleProcess();
    TEST_ASSERT_EQUAL_INT(2, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_UINT32(1, consoleErrorCount());
}


static void test_calib_status_idle(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("calib\r\n");
    processAll();

    expectedReset();
    expectedAppend("calib\r\n");
    expectedAppend("calibration: idle, progress 0%\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_calib_accel_refused_without_sample(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("calib accel\r\n");
    processAll();

    expectedReset();
    expectedAppend("calib accel\r\n");
    expectedAppend("### ERROR: Calibration refused: no imu sample\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_calib_abort_not_running(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("calib abort\r\n");
    processAll();

    expectedReset();
    expectedAppend("calib abort\r\n");
    expectedAppend("Calibration not running\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_calib_invalid_argument(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("calib nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("calib nope\r\n");
    expectedAppend("### ERROR: Invalid calibration\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_command_table_limit(void)
{
    static char names[64][8];
    int added = 0;

    for (int i = 0; i < 64; ++i) {
        snprintf(names[i], sizeof(names[i]), "x%d", i);
    }
    for (int i = 0; i < 64; ++i) {
        if (!consoleRegisterCommand(names[i], noopCommand, "")) {
            break;
        }
        ++added;
    }
    TEST_ASSERT_GREATER_THAN_INT(0, added);
    TEST_ASSERT_FALSE(consoleRegisterCommand("overflow", noopCommand, ""));
}

static void test_duplicate_command_rejected(void)
{
    TEST_ASSERT_FALSE(consoleRegisterCommand("help", noopCommand, "shadow"));
    TEST_ASSERT_FALSE(consoleRegisterCommand("version", noopCommand, "shadow"));
}

static void test_prompt_flushed_exactly_once(void)
{
    enterCli();
    TEST_ASSERT_FALSE(consolePromptPending());
    fcConsoleStubClearCapture();
    consoleProcess();
    consoleProcess();
    TEST_ASSERT_FALSE(consolePromptPending());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());

    feedText("status\r\n");
    processAll();
    TEST_ASSERT_FALSE(consolePromptPending());

    fcConsoleStubClearCapture();
    consoleProcess();
    consoleProcess();
    TEST_ASSERT_FALSE(consolePromptPending());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
}

static void test_case_insensitive_dispatch_and_arguments(void)
{
    TEST_ASSERT_TRUE(consoleRegisterCommand("poke", dispatchCommand, ""));
    enterCli();
    fcConsoleStubClearCapture();

    feedText("PoKe alpha beta\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT(3, s_dispatchArgc);
    TEST_ASSERT_EQUAL_STRING("PoKe", s_dispatchArg0);
    TEST_ASSERT_EQUAL_STRING("alpha", s_dispatchArg1);
    TEST_ASSERT_EQUAL_STRING("beta", s_dispatchArg2);

    expectedReset();
    expectedAppend("PoKe alpha beta\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_comment_only_line_prompts(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText(" # comment\r\n");
    processAll();

    expectedReset();
    expectedAppend("# comment\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
}

static void test_write_zero_length_writes_nothing(void)
{
    uint8_t byte = 0x5A;

    TEST_ASSERT_EQUAL_INT(0, consoleWrite(&byte, 0));
    TEST_ASSERT_EQUAL_INT(0, consoleWrite(&byte, -5));
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_UINT32(0, consoleErrorCount());
}

static void test_msp_parse_error_counts_and_stays_idle(void)
{
    static const uint8_t badFrame[] = {'$', 'M', '<', 0x00, 0x01, 0x00};

    feedBytes(badFrame, (int)sizeof(badFrame));
    processAll();

    TEST_ASSERT_EQUAL_UINT32(1, consoleErrorCount());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
}

static void test_get_single_parameter(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get att_kp\r\n");
    processAll();

    expectedReset();
    expectedAppend("get att_kp\r\n");
    expectedAppendParamLine("att_kp", 32768);
    expectedAppendGetRange("-2147483648", "2147483647");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_get_substring_match(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get yaw\r\n");
    processAll();

    expectedReset();
    expectedAppend("get yaw\r\n");
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendGetRange("-18000", "18000");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_get_enum_parameter_prints_allowed_values(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get serialrx_provider\r\n");
    processAll();

    expectedReset();
    expectedAppend("get serialrx_provider\r\n");
    expectedAppendParamLine("serialrx_provider", 0);
    expectedAppendGetValues("CRSF, IBUS, SBUS");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_enum_value_names_match_port_config(void)
{
    const paramEnum_t *functions = paramEnumByName("serial_port_0_function");
    const paramEnum_t *providers = paramEnumByName("serialrx_provider");

    TEST_ASSERT_NOT_NULL(functions);
    TEST_ASSERT_EQUAL_UINT16(PORT_FUNCTION_COUNT, functions->count);
    for (int32_t i = 0; i < (int32_t)PORT_FUNCTION_COUNT; ++i) {
        TEST_ASSERT_EQUAL_STRING(portFunctionName((portFunction_t)i),
                                 paramEnumValueName(functions, i));
    }

    TEST_ASSERT_NOT_NULL(providers);
    TEST_ASSERT_EQUAL_UINT16(PORT_PROVIDER_COUNT, providers->count);
    for (int32_t i = 0; i < (int32_t)PORT_PROVIDER_COUNT; ++i) {
        TEST_ASSERT_EQUAL_STRING(portProviderName((portProvider_t)i),
                                 paramEnumValueName(providers, i));
    }
}

static void test_get_all_parameters(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get\r\n");
    processAll();

    expectedReset();
    expectedAppend("get\r\n");
    expectedAppendParamLine("att_kp", 32768);
    expectedAppendGetRange("-2147483648", "2147483647");
    expectedAppendParamLine("att_ki", 1311);
    expectedAppendGetRange("-2147483648", "2147483647");
    expectedAppendParamLine("att_accel_lpf", 7282);
    expectedAppendGetRange("-2147483648", "2147483647");
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendGetRange("-18000", "18000");
    expectedAppendParamLine("serial_port_0_function", 2);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_ESC, GNSS");
    expectedAppendParamLine("serial_port_1_function", 4);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_ESC, GNSS");
    expectedAppendParamLine("serial_port_2_function", 0);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_ESC, GNSS");
    expectedAppendParamLine("serial_port_0_baud", 420000);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serial_port_1_baud", 9600);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serial_port_2_baud", 0);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serialrx_provider", 0);
    expectedAppendGetValues("CRSF, IBUS, SBUS");
    expectedAppendParamLine("serialrx_uart", 0);
    expectedAppendGetRange("0", "255");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_get_unknown_parameter(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("get nope\r\n");
    expectedAppend("### ERROR: Invalid name\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_parameter_and_get_back(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set att_yaw_ref=1234\r\n");
    processAll();

    expectedReset();
    expectedAppend("set att_yaw_ref=1234\r\n");
    expectedAppend("att_yaw_ref set to 1234");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &value));
    TEST_ASSERT_EQUAL_INT32(1234, value);
}

static void test_set_with_spaces_succeeds(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set att_ki = 42\r\n");
    processAll();

    expectedReset();
    expectedAppend("set att_ki = 42\r\n");
    expectedAppend("att_ki set to 42");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("att_ki", &value));
    TEST_ASSERT_EQUAL_INT32(42, value);
}

static void test_set_no_equals_behaves_like_get(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set yaw\r\n");
    processAll();

    expectedReset();
    expectedAppend("set yaw\r\n");
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendGetRange("-18000", "18000");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_enum_name(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set serialrx_provider=IBUS\r\n");
    processAll();

    expectedReset();
    expectedAppend("set serialrx_provider=IBUS\r\n");
    expectedAppend("serialrx_provider set to 1");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
}

static void test_set_out_of_range(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set att_yaw_ref=20000\r\n");
    processAll();

    expectedReset();
    expectedAppend("set att_yaw_ref=20000\r\n");
    expectedAppend("### ERROR: Invalid value. ");
    expectedAppend("Allowed range: -18000 - 18000\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_set_unknown_name(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set nope=1\r\n");
    processAll();

    expectedReset();
    expectedAppend("set nope=1\r\n");
    expectedAppend("### ERROR: Invalid name\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_without_argument_lists_settings(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set\r\n");
    processAll();

    expectedReset();
    expectedAppend("set\r\n");
    expectedAppend("Current settings:\r\n");
    expectedAppendParamLine("att_kp", 32768);
    expectedAppendParamLine("att_ki", 1311);
    expectedAppendParamLine("att_accel_lpf", 7282);
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendParamLine("serial_port_0_function", 2);
    expectedAppendParamLine("serial_port_1_function", 4);
    expectedAppendParamLine("serial_port_2_function", 0);
    expectedAppendParamLine("serial_port_0_baud", 420000);
    expectedAppendParamLine("serial_port_1_baud", 9600);
    expectedAppendParamLine("serial_port_2_baud", 0);
    expectedAppendParamLine("serialrx_provider", 0);
    expectedAppendParamLine("serialrx_uart", 0);
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_star_lists_full_values(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set *\r\n");
    processAll();

    expectedReset();
    expectedAppend("set *\r\n");
    expectedAppend("Current settings:\r\n");
    expectedAppend("att_kp = 32768 -2147483648 2147483647\r\n");
    expectedAppend("att_ki = 1311 -2147483648 2147483647\r\n");
    expectedAppend("att_accel_lpf = 7282 -2147483648 2147483647\r\n");
    expectedAppend("att_yaw_ref = 0 -18000 18000\r\n");
    expectedAppend("serial_port_0_function = 2 0 255\r\n");
    expectedAppend("serial_port_1_function = 4 0 255\r\n");
    expectedAppend("serial_port_2_function = 0 0 255\r\n");
    expectedAppend("serial_port_0_baud = 420000 0 10000000\r\n");
    expectedAppend("serial_port_1_baud = 9600 0 10000000\r\n");
    expectedAppend("serial_port_2_baud = 0 0 10000000\r\n");
    expectedAppend("serialrx_provider = 0 0 255\r\n");
    expectedAppend("serialrx_uart = 0 0 255\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_dump_master_skeleton(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump\r\n");
    processAll();
    processExtra(6);

    expectedReset();
    expectedAppend("dump\r\n");
    expectedAppendDumpHeader();
    expectedAppendDumpDefaults();
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
}

static void test_dump_showdefaults_marks_changed_values(void)
{
    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump showdefaults\r\n");
    processAll();
    processExtra(8);

    expectedReset();
    expectedAppend("dump showdefaults\r\n");
    expectedAppendDumpHeader();
    expectedAppendSetLine("att_kp", 32768);
    expectedAppendSetLine("att_ki", 1311);
    expectedAppendSetLine("att_accel_lpf", 7282);
    expectedAppendDefaultSetLine("att_yaw_ref", 0);
    expectedAppendSetLine("att_yaw_ref", 1234);
    expectedAppendSetLine("serial_port_0_function", 2);
    expectedAppendSetLine("serial_port_1_function", 4);
    expectedAppendSetLine("serial_port_2_function", 0);
    expectedAppendSetLine("serial_port_0_baud", 420000);
    expectedAppendSetLine("serial_port_1_baud", 9600);
    expectedAppendSetLine("serial_port_2_baud", 0);
    expectedAppendSetLine("serialrx_provider", 0);
    expectedAppendSetLine("serialrx_uart", 0);
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_dump_unsupported_scope(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump all\r\n");
    processAll();

    expectedReset();
    expectedAppend("dump all\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_diff_without_changes(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff\r\n");
    processAll();
    processExtra(6);

    expectedReset();
    expectedAppend("diff\r\n");
    expectedAppendDumpHeader();
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_diff_lists_only_changed_values(void)
{
    TEST_ASSERT_TRUE(paramSet("att_ki", 99, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff\r\n");
    processAll();
    processExtra(6);

    expectedReset();
    expectedAppend("diff\r\n");
    expectedAppendDumpHeader();
    expectedAppendSetLine("att_ki", 99);
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_diff_showdefaults_marks_changed_values(void)
{
    TEST_ASSERT_TRUE(paramSet("att_ki", 99, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff showdefaults\r\n");
    processAll();
    processExtra(8);

    expectedReset();
    expectedAppend("diff showdefaults\r\n");
    expectedAppendDumpHeader();
    expectedAppendDefaultSetLine("att_ki", 1311);
    expectedAppendSetLine("att_ki", 99);
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_diff_unsupported_scope(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff all\r\n");
    processAll();

    expectedReset();
    expectedAppend("diff all\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_defaults_resets_and_requests_reboot(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("defaults\r\n");
    processAll();

    expectedReset();
    expectedAppend("defaults\r\n");
    expectedAppend("Resetting to defaults\r\nRebooting");
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());

    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_defaults_noreboot_stays_in_cli(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("defaults noreboot\r\n");
    processAll();

    expectedReset();
    expectedAppend("defaults noreboot\r\n");
    expectedAppend("Resetting to defaults");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());

    TEST_ASSERT_TRUE(paramGet("att_yaw_ref", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_save_persists_and_requests_reboot(void)
{
    TEST_ASSERT_TRUE(paramSet("att_yaw_ref", 1234, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("save\r\n");
    processAll();

    expectedReset();
    expectedAppend("save\r\n");
    expectedAppend("Saving\r\nRebooting");
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consolePromptPending());
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());
    TEST_ASSERT_GREATER_THAN(0, (int)fakeStorageLength());
}

static void test_save_forces_after_recent_auto_save(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    TEST_ASSERT_TRUE(storageSave());
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());

    feedText("save\r\n");
    processAll();

    expectedReset();
    expectedAppend("save\r\n");
    expectedAppend("Saving\r\nRebooting");
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_INT(2, fakeStorageWriteCount());
}

static void test_save_failure_reports_error_and_stays_in_cli(void)
{
    fakeStorageSetWriteFailure(true);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("save\r\n");
    processAll();

    expectedReset();
    expectedAppend("save\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT32(1, consoleErrorCount());
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_entry_waits_for_100ms_quiet);
    RUN_TEST(test_empty_enter_produces_nothing);
    RUN_TEST(test_backspace_echo_then_help);
    RUN_TEST(test_ctrl_d_exits_from_empty_line);
    RUN_TEST(test_ctrl_l_clears_screen_and_keeps_buffer);
    RUN_TEST(test_tab_completion_unique);
    RUN_TEST(test_tab_completion_no_match);
    RUN_TEST(test_help_lists_all_commands_in_order);
    RUN_TEST(test_version_command);
    RUN_TEST(test_status_command);
    RUN_TEST(test_mode_command_reports_fields);
    RUN_TEST(test_mode_command_reports_active_arm_and_status);
    RUN_TEST(test_pid_lists_all_axes);
    RUN_TEST(test_pid_lists_one_axis);
    RUN_TEST(test_pid_rejects_unknown_axis);
    RUN_TEST(test_wp_empty_list);
    RUN_TEST(test_sensors_absent_devices);
    RUN_TEST(test_sensors_present_imu_reports_values_and_age);
    RUN_TEST(test_sensors_present_baro_reports_pressure_and_temperature);
    RUN_TEST(test_sensors_present_mag_reports_axes);
    RUN_TEST(test_sensors_hides_stale_values_after_device_loss);
    RUN_TEST(test_sensors_reports_imu_sample_count);
    RUN_TEST(test_sensors_reports_imu_soak_metrics);
    RUN_TEST(test_i2cscan_lists_acknowledging_addresses);
    RUN_TEST(test_tasks_reports_stats_and_cpu_estimate);
    RUN_TEST(test_exit_command);
    RUN_TEST(test_stub_sweep);
    RUN_TEST(test_calib_status_idle);
    RUN_TEST(test_calib_accel_refused_without_sample);
    RUN_TEST(test_calib_abort_not_running);
    RUN_TEST(test_calib_invalid_argument);
    RUN_TEST(test_unknown_command);
    RUN_TEST(test_aux_lists_twelve_conditions);
    RUN_TEST(test_aux_writes_condition);
    RUN_TEST(test_aux_invalid_argument_clears_slot);
    RUN_TEST(test_aux_operator_get_and_set);
    RUN_TEST(test_mixer_lists_sixteen_rows);
    RUN_TEST(test_mixer_empty_table_still_prints_sixteen_rows);
    RUN_TEST(test_aux_marks_active_slot);
    RUN_TEST(test_mode_reports_active_boxes_by_name);
    RUN_TEST(test_pitot_reports_air_sensor_state);
    RUN_TEST(test_serial_command_lists_ports);
    RUN_TEST(test_rx_reports_ibus_snapshot);
    RUN_TEST(test_rx_reports_none_provider);
    RUN_TEST(test_stub_map_reply);
    RUN_TEST(test_line_overflow_is_ignored);
    RUN_TEST(test_msp_v1_reply_unchanged);
    RUN_TEST(test_msp_v2_request_replies_in_v2);
    RUN_TEST(test_msp_v2_command_reply_reparses);
    RUN_TEST(test_msp_error_frame_v1_bytes);
    RUN_TEST(test_msp_error_frame_v2_bytes);
    RUN_TEST(test_msp_error_frame_small_buffer_writes_nothing);
    RUN_TEST(test_msp_v1_unknown_command_gets_error_frame);
    RUN_TEST(test_msp_v2_unknown_command_gets_error_frame);
    RUN_TEST(test_msp_then_pending_cli_entry);
    RUN_TEST(test_short_write_drops_reply_once);
    RUN_TEST(test_command_table_limit);
    RUN_TEST(test_duplicate_command_rejected);
    RUN_TEST(test_prompt_flushed_exactly_once);
    RUN_TEST(test_case_insensitive_dispatch_and_arguments);
    RUN_TEST(test_comment_only_line_prompts);
    RUN_TEST(test_write_zero_length_writes_nothing);
    RUN_TEST(test_msp_parse_error_counts_and_stays_idle);
    RUN_TEST(test_get_single_parameter);
    RUN_TEST(test_get_substring_match);
    RUN_TEST(test_get_enum_parameter_prints_allowed_values);
    RUN_TEST(test_enum_value_names_match_port_config);
    RUN_TEST(test_get_all_parameters);
    RUN_TEST(test_get_unknown_parameter);
    RUN_TEST(test_set_parameter_and_get_back);
    RUN_TEST(test_set_with_spaces_succeeds);
    RUN_TEST(test_set_no_equals_behaves_like_get);
    RUN_TEST(test_set_enum_name);
    RUN_TEST(test_set_out_of_range);
    RUN_TEST(test_set_unknown_name);
    RUN_TEST(test_set_without_argument_lists_settings);
    RUN_TEST(test_set_star_lists_full_values);
    RUN_TEST(test_dump_master_skeleton);
    RUN_TEST(test_dump_showdefaults_marks_changed_values);
    RUN_TEST(test_dump_unsupported_scope);
    RUN_TEST(test_diff_without_changes);
    RUN_TEST(test_diff_lists_only_changed_values);
    RUN_TEST(test_diff_showdefaults_marks_changed_values);
    RUN_TEST(test_diff_unsupported_scope);
    RUN_TEST(test_defaults_resets_and_requests_reboot);
    RUN_TEST(test_defaults_noreboot_stays_in_cli);
    RUN_TEST(test_save_persists_and_requests_reboot);
    RUN_TEST(test_save_forces_after_recent_auto_save);
    RUN_TEST(test_save_failure_reports_error_and_stays_in_cli);
    return UNITY_END();
}
