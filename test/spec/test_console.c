#include "unity.h"

#include "console.h"
#include "fake_storage.h"
#include "fc_console_stub.h"
#include "config/feature_map.h"
#include "config/pg.h"
#include "config/output_config_guard.h"
#include "config/param.h"
#include "control/control.h"
#include "fc/controlrate_profile.h"
#include "fc/hil.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "led/led_config.h"
#include "led/led_effect.h"
#include "nav/fw_autoland.h"
#include "osd/osd.h"
#include "msp_protocol.h"
#include "msp_sensor.h"
#include "msp_serial.h"
#include "protocol/msp/msp_fc.h"
#include "protocol/ibus/ibus_slave.h"
#include "uart/serial_port.h"
#include "hal_uart.h"
#include "hal_ble.h"
#include "platform.h"
#include "mock_msp_serial_platform.h"
#include "rx/rx.h"
#include "calibration.h"
#include "mixer.h"
#include "mock_i2c.h"
#include "mock_ws2812.h"
#include "nav/mission.h"
#include "nav/nav.h"
#include "nav/safehome.h"
#include "nav/gnss_uart.h"
#include "nav/ubx_parse.h"
#include "nav/waypoint.h"
#include "param.h"
#include "pwm/output_model.h"
#include "pwm/output_slot.h"
#include "port_config.h"
#include "sched/scheduler.h"
#include "sensors/battery.h"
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
        s_rxChannels.channel[channel].data = us;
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
    return s_rxChannels.channel[channel].data;
}

/*
 * The console target does not link gnss_uart.c/ubx_parse.c.  These strong
 * definitions replace the weak declarations in console.c so gpssats and
 * gpspassthrough can be exercised without the GNSS transport.
 */
static bool s_gnssUartReady;
static int s_passthroughStartCalls;
static bool s_passthroughStartOk;
static bool s_passthroughFlag;
static gnssUbxSatellite_t s_ubxSats[GNSS_UBX_MAX_SATELLITES];
static bool s_ubxSatValid[GNSS_UBX_MAX_SATELLITES];

bool gnssUartIsReady(void)
{
    return s_gnssUartReady;
}

bool gnssPassthroughStart(const cliPassthroughIo_t *cli)
{
    (void)cli;
    ++s_passthroughStartCalls;
    return s_passthroughStartOk;
}

bool gnssUbxGetSatellite(uint8_t slot, gnssUbxSatellite_t *out)
{
    if (out == NULL || slot >= GNSS_UBX_MAX_SATELLITES || !s_ubxSatValid[slot]) {
        return false;
    }
    *out = s_ubxSats[slot];
    return true;
}

void gnssUartSetPassthrough(bool active)
{
    s_passthroughFlag = active;
}

static void gnssStubReset(void)
{
    s_gnssUartReady = false;
    s_passthroughStartCalls = 0;
    s_passthroughStartOk = false;
    s_passthroughFlag = false;
    memset(s_ubxSats, 0, sizeof(s_ubxSats));
    memset(s_ubxSatValid, 0, sizeof(s_ubxSatValid));
}

/*
 * The status command reads the arming flags and the navigation blocker mask.
 * This target does not link nav.c, so both symbols are strong test seams.
 */
static uint32_t s_stubArmingFlags;
static uint32_t s_stubArmingBlockerMask;

uint32_t mspFcSnapshotArmingFlags(void)
{
    return s_stubArmingFlags;
}

uint32_t navArmingBlockerMask(void)
{
    return s_stubArmingBlockerMask;
}

static void armingStubReset(void)
{
    s_stubArmingFlags = 0u;
    s_stubArmingBlockerMask = 0u;
}

static bool s_testArmed;

bool rcOutputIsArmed(void)
{
    return s_testArmed;
}

/* The console target links no NimBLE backend.  These stubs expose only the
 * runtime control/status surface used by the BLE CLI command. */
static hal_ble_status_t s_bleStatus;
static bool s_bleSetAdvertisingResult = true;
static bool s_bleLastAdvertisingEnable;
static unsigned s_bleSetAdvertisingCalls;

static void bleStubReset(void)
{
    memset(&s_bleStatus, 0, sizeof(s_bleStatus));
    s_bleStatus.ready = true;
    s_bleSetAdvertisingResult = true;
    s_bleLastAdvertisingEnable = false;
    s_bleSetAdvertisingCalls = 0u;
}

bool halBleGetStatus(hal_ble_status_t *out)
{
    if (out == NULL) {
        return false;
    }
    *out = s_bleStatus;
    return true;
}

bool halBleIsConnected(void)
{
    return s_bleStatus.connected;
}

bool halBleIsAdvertising(void)
{
    return s_bleStatus.advertising && s_bleStatus.adv_active;
}

bool halBleSetAdvertising(bool enable)
{
    ++s_bleSetAdvertisingCalls;
    s_bleLastAdvertisingEnable = enable;
    if (!s_bleSetAdvertisingResult) {
        return false;
    }
    s_bleStatus.advertising = enable;
    s_bleStatus.adv_active = enable;
    if (enable) {
        s_bleStatus.window_deadline_ms =
            platformMillis() + HAL_BLE_CONNECT_WINDOW_MS;
    }
    return true;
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

static char s_expected[131072];
static int s_expectedLen;
static char s_dumpCapture[131072];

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
    { "ble",
      " - control the BLE connect window\r\n\t"
      "[status|enable|on|disable|off]" },
    { "boot", " - show the persistent boot/reset record" },
    { "bootlog", " - show boot events" },
    { "calib", " - run sensor calibration\r\n\t[accel|gyro|mag|abort|status]" },
    { "color", " - configure colors" },
    { "mode_color", " - configure mode and special colors" },
    { "cli_delay", " - CLI Delay\r\n\tDelay in ms" },
    { "control_profile", " - change control profile\r\n\t[<index>]" },
    { "defaults", " - reset to defaults and reboot" },
    { "dfu", " - DFU mode on reboot" },
    { "diff",
      " - list configuration changes from default\r\n\t"
      "[master|control_profile|mixer_profile|battery_profile|profile|rates|all] "
      "{showdefaults}" },
    { "dump",
      " - dump configuration\r\n\t"
      "[master|control_profile|mixer_profile|battery_profile|profile|rates|all] "
      "{showdefaults}" },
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
    { "gpssats", " - show GPS satellites" },
    { "help", "" },
    { "i2cread",
      " - read I2C registers (project extension; no iNav counterpart)\r\n\t"
      "<addr> <reg> [len]" },
    { "i2cscan", " - scan the I2C bus for devices" },
    { "led", " - configure leds" },
    { "ledpinpwm",
      " - start/stop PWM on LED pin, 0..100 duty ratio\r\n\t[<value>]\r\n" },
    { "map", " - configure rc channel order\r\n\t[<map>]" },
    { "memory", " - view memory usage" },
    { "mixer", " - show the 16-servo mixer table\r\n\t"
               "<target> <source> <rate> <speed> <condition>" },
    { "mmix", " - custom motor mixer" },
    { "mode", " - show output mode, validity, arm and active modes" },
    { "motor", " - get/set motor\r\n\t<index> [<value>]" },
    { "msc", " - switch into msc mode" },
    { "play_sound", "\r\n\t[<index>]\r\n" },
    { "profile", " - change profile\r\n\t[<index>]" },
    { "battery_profile", " - change battery profile\r\n\t[<index>]" },
    { "mixer_profile", " - change mixer profile\r\n\t[<index>]" },
    { "rateprofile", " - change rate profile\r\n\t[<index>]" },
    { "resource", " - list GPIO pin ownership\r\n\t[<pin>]" },
    { "rx", " - show receiver provider, link state and channels" },
    { "rxrange", " - configure rx channel ranges" },
    { "safehome", " - safe home list" },
    { "save", " - save and reboot" },
    { "sensors", " - show sensor status" },
    { "serial", " - configure serial ports" },
    { "serialpassthrough",
      " - passthrough serial data to port\r\n\t"
      "<id> [baud] [mode] : passthrough to serial" },
    { "servo",
      " - configure servo output travel\r\n\t"
      "<index> <min> <max> <middle> <rate>\r\n\treset" },
    { "logic",
      " - configure logic conditions\r\n\t"
      "<rule> <enabled> <activatorId> <operation> <operand A type> "
      "<operand A value> <operand B type> <operand B value> <flags>\r\n"
      "\treset\r\n" },
    { "gvar",
      " - configure global variables\r\n\t"
      "[<index> <value>]\r\n\treset" },
    { "pid",
      " - show PID gains and live runtime state\r\n\t[roll|pitch|yaw]" },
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
    { "showdebug", " - Show debug fields." },
    { "sd_info", " - sdcard info" },
    { "status", " - show status" },
    { "tasks", " - show task stats" },
    { "test_delay", " - delay test\r\n\t<ms>" },
    { "temp_sensor", " - change temp sensor settings" },
    { "version", " - show version" },
    { "wp", " - waypoint list" },
    { "osd_layout",
      " - get or set the layout of OSD items\r\n\t"
      "[<layout> [<item> [<col> <row> [<visible>]]]]" },
    { "timer_output_mode",
      " - get or set the outputmode for a given timer.\r\n\t"
      "[<timer> [<AUTO|MOTORS|SERVOS|LED>]]" },
};

static const char *const s_stubNames[] = {
    "assert", "batch", "beeper", "bind_rx", "bootlog",
    "cli_delay", "dfu", "eleres_bind",
    "blackbox", "flash_erase", "flash_info", "flash_read", "flash_write",
    "ledpinpwm", "memory",
    "msc", "play_sound",
    "serialpassthrough",
    "osd_custom_elements", "sd_info", "temp_sensor"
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
    waypointInit();
    waypointMissionReset();
    mockI2cReset();
    mockWs2812Reset();
    mockMspSerialReset();
    serialInit();
    mspSerialInit();
    safehomeReset();
    sensorBusTestReset();
    schedulerTestReset();
    rxStubReset();
    gnssStubReset();
    armingStubReset();
    s_testArmed = false;
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    bleStubReset();
    s_dispatchArgc = 0;
    s_dispatchArg0[0] = '\0';
    s_dispatchArg1[0] = '\0';
    s_dispatchArg2[0] = '\0';
    s_expectedLen = 0;
    s_expected[0] = '\0';
    TEST_ASSERT_TRUE(paramInit());
    TEST_ASSERT_TRUE(storageInit());
    TEST_ASSERT_TRUE(storageLoad());
    ledConfigInit();
    ledConfigSetStripPin(TARGET_LED_STRIP_GPIO);
    motorProfileReset();
    mixerProfilesReset();
    (void)outputModelBootResolve();
    osdLayoutsReset();
    resetFwAutolandApproach(-1);
    systemConfig.current_battery_profile_index = 0;
    memset(systemConfig.craftName, 0, sizeof(systemConfig.craftName));
    logicConditionsInit();
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        mspLegacyConfig()->globalVariables[i] = 0;
    }
    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
        memset(&adjustmentRanges[i], 0, sizeof(adjustmentRanges[i]));
    }
    setConfigProfile(0);
    setControlRateProfile(0);
    (void)calibInit();
    TEST_ASSERT_TRUE(consoleInit());
    mixerResetDisarmedMotors();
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

static void processUntilDumpComplete(void)
{
    processAll();
    for (int i = 0; i < 8192; ++i) {
        consoleProcess();
    }
}

static void replayCapturedLines(const char *capture, int captureLen,
                                const char *const *prefixes,
                                size_t prefixCount)
{
    int start = 0;

    for (int i = 0; i <= captureLen; ++i) {
        char line[160];
        int end = i;
        int len;
        size_t prefix;

        if (i < captureLen && capture[i] != '\n') {
            continue;
        }
        len = end - start;
        if (len > 0 && capture[start + len - 1] == '\r') {
            --len;
        }
        if (len > 0 && len < (int)sizeof(line)) {
            bool replay = prefixCount == 0;

            memcpy(line, &capture[start], (size_t)len);
            line[len] = '\0';
            for (prefix = 0; !replay && prefix < prefixCount; ++prefix) {
                if (strncmp(line, prefixes[prefix],
                            strlen(prefixes[prefix])) == 0) {
                    replay = true;
                    break;
                }
            }
            if (prefixCount == 0 &&
                (line[0] == '#' || strcmp(line, "save") == 0)) {
                replay = false;
            }
            if (replay) {
                feedText(line);
                feedText("\r\n");
                processAll();
            }
        }
        start = i + 1;
        if (i == captureLen) {
            break;
        }
    }
}

static int captureFullDump(void)
{
    int len;

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    len = fcConsoleStubCaptureLen();
    TEST_ASSERT_LESS_THAN_INT((int)sizeof(s_dumpCapture), len);
    memcpy(s_dumpCapture, fcConsoleStubCapture(), (size_t)len);
    s_dumpCapture[len] = '\0';
    return len;
}

static const paramDef_t *findExpectedParam(const char *name)
{
    for (int i = 0; i < paramCount(); ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && p->name != NULL && strcmp(p->name, name) == 0) {
            return p;
        }
    }
    return NULL;
}

static int expectedFormatFixedQ(char *text, size_t size, int32_t raw,
                               uint32_t scale)
{
    int64_t micros = (int64_t)raw * 1000000;
    int64_t absMicros;
    bool negative = micros < 0;

    if (negative) {
        absMicros = (-micros + (int64_t)scale / 2) / (int64_t)scale;
    } else {
        absMicros = (micros + (int64_t)scale / 2) / (int64_t)scale;
    }
    if (absMicros == 0) {
        negative = false;
    }
    return snprintf(text, size, "%s%lld.%06lld", negative ? "-" : "",
                    (long long)(absMicros / 1000000),
                    (long long)(absMicros % 1000000));
}

static bool expectedFixedQValue(const char *name, int32_t value,
                                char *text, size_t size)
{
    const paramDef_t *p = findExpectedParam(name);
    uint32_t scale;

    if (p == NULL || strncmp(name, "mag_scale_", 10) == 0) { /* historical name check */
        return false;
    }
    if (p->type == PARAM_Q15) {
        scale = 32768u;
    } else if (p->type == PARAM_Q16) {
        scale = 65536u;
    } else {
        return false;
    }
    (void)expectedFormatFixedQ(text, size, value, scale);
    return true;
}

static void expectedAppendParamLine(const char *name, int32_t value)
{
    const paramDef_t *p = findExpectedParam(name);
    char line[64];
    char valueText[48];

    /* MODE_LOOKUP prints the name, exactly like iNav cli.c printValuePointer. */
    if (p != NULL && p->enumTable != NULL && p->enumTable->count > 0) {
        const char *lookup = paramEnumValueName(p->enumTable, value);

        if (lookup != NULL) {
            snprintf(line, sizeof(line), "%s = %s\r\n", name, lookup);
            expectedAppend(line);
            return;
        }
    }
    if (expectedFixedQValue(name, value, valueText, sizeof(valueText))) {
        snprintf(line, sizeof(line), "%s = %s\r\n", name, valueText);
    } else {
        snprintf(line, sizeof(line), "%s = %d\r\n", name, (int)value);
    }
    expectedAppend(line);
}

static void expectedAppendSetLine(const char *name, int32_t value)
{
    const paramDef_t *p = findExpectedParam(name);
    char line[64];
    char valueText[48];

    if (p != NULL && p->enumTable != NULL && p->enumTable->count > 0) {
        const char *lookup = paramEnumValueName(p->enumTable, value);

        if (lookup != NULL) {
            snprintf(line, sizeof(line), "set %s = %s\r\n", name, lookup);
            expectedAppend(line);
            return;
        }
    }
    if (expectedFixedQValue(name, value, valueText, sizeof(valueText))) {
        snprintf(line, sizeof(line), "set %s = %s\r\n", name, valueText);
    } else {
        snprintf(line, sizeof(line), "set %s = %d\r\n", name, (int)value);
    }
    expectedAppend(line);
}

static void expectedAppendDefaultSetLine(const char *name, int32_t value)
{
    const paramDef_t *p = findExpectedParam(name);
    char line[64];
    char valueText[48];

    if (p != NULL && p->enumTable != NULL && p->enumTable->count > 0) {
        const char *lookup = paramEnumValueName(p->enumTable, value);

        if (lookup != NULL) {
            snprintf(line, sizeof(line), "#set %s = %s\r\n", name, lookup);
            expectedAppend(line);
            return;
        }
    }
    if (expectedFixedQValue(name, value, valueText, sizeof(valueText))) {
        snprintf(line, sizeof(line), "#set %s = %s\r\n", name, valueText);
    } else {
        snprintf(line, sizeof(line), "#set %s = %d\r\n", name, (int)value);
    }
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


typedef struct {
    const char *name;
    int32_t value;
    int32_t min;
    int32_t max;
} compatParam_t;

static void expectedAppendGetRange(const char *min, const char *max);
static void expectedAppendArmingCalibrationGet(void);
static void expectedAppendArmingCalibrationLines(void);
static void expectedAppendArmingCalibrationSet(void);
static void expectedAppendArmingCalibrationStar(void);
static void expectedAppendGetValues(const char *values);

static void expectedAppendEnumValues(const paramEnum_t *enums)
{
    char values[256];
    size_t used = 0;

    values[0] = '\0';
    for (uint16_t i = 0; i < enums->count && used + 1 < sizeof(values); ++i) {
        const char *name = paramEnumValueName(enums, (int32_t)i);
        int written;

        if (name == NULL) {
            continue;
        }
        written = snprintf(&values[used], sizeof(values) - used, "%s%s",
                           used > 0 ? ", " : "", name);
        if (written < 0) {
            break;
        }
        used += (size_t)written;
    }
    expectedAppendGetValues(values);
}

static const compatParam_t s_compatParams[] = {
    {"cruise_power", 0, 0, 1000000},
    {"idle_power", 0, 0, 65535},
    {"inav_allow_dead_reckoning", 0, 0, 1},
    {"nav_auto_speed", 500, 10, 2000},
    {"nav_cruise_yaw_rate", 60, 0, 120},
    {"nav_manual_speed", 750, 10, 2000},
    {"nav_max_altitude", 0, 0, 65000},
    {"nav_max_auto_speed", 1000, 10, 2000},
    {"nav_user_control_mode", 0, 0, 1},
    {"nav_overrides_motor_stop", 3, 0, 3},
    {"nav_min_rth_distance", 500, 0, 5000},
    {"nav_rth_climb_ignore_emerg", 0, 0, 1},
    {"nav_rth_tail_first", 0, 0, 1},
    {"nav_rth_trackback_mode", 0, 0, 2},
    {"nav_rth_trackback_distance", 500, 50, 2000},
    {"rth_energy_margin", 5, 0, 100},
    {"safehome_usage_mode", 1, 0, 2},
    {"nav_wp_enforce_altitude", 0, 0, 2000},
    {"nav_wp_load_on_boot", 0, 0, 1},
    {"nav_wp_max_safe_distance", 100, 0, 1500},
    {"nav_wp_mission_restart", 1, 0, 2},
    {"nav_wp_radius", 100, 10, 10000},
    {"nav_mc_althold_throttle", 0, 0, 2},
    {"nav_mc_auto_climb_rate", 500, 10, 2000},
    {"nav_mc_bank_angle", 35, 15, 45},
    {"nav_mc_braking_bank_angle", 40, 15, 60},
    {"nav_mc_braking_boost_disengage_speed", 100, 0, 1000},
    {"nav_mc_braking_boost_factor", 100, 0, 200},
    {"nav_mc_braking_boost_speed_threshold", 150, 100, 1000},
    {"nav_mc_braking_boost_timeout", 750, 0, 5000},
    {"nav_mc_braking_disengage_speed", 75, 0, 1000},
    {"nav_mc_braking_speed_threshold", 100, 0, 1000},
    {"nav_mc_braking_timeout", 2000, 100, 5000},
    {"nav_mc_hover_thr", 1300, 1000, 2000},
    {"nav_mc_manual_climb_rate", 200, 10, 2000},
    {"nav_mc_wp_slowdown", 1, 0, 1},
};

static void expectedAppendCompatGet(void)
{
    char min[16];
    char max[16];

    for (size_t i = 0; i < sizeof(s_compatParams) / sizeof(s_compatParams[0]); ++i) {
        const paramDef_t *p = findExpectedParam(s_compatParams[i].name);

        snprintf(min, sizeof(min), "%ld", (long)s_compatParams[i].min);
        snprintf(max, sizeof(max), "%ld", (long)s_compatParams[i].max);
        expectedAppendParamLine(s_compatParams[i].name, s_compatParams[i].value);
        if (p != NULL && p->enumTable != NULL && p->enumTable->count > 0) {
            expectedAppendEnumValues(p->enumTable);
        } else {
            expectedAppendGetRange(min, max);
        }
    }
}

static void expectedAppendCompatSet(void)
{
    for (size_t i = 0; i < sizeof(s_compatParams) / sizeof(s_compatParams[0]); ++i) {
        expectedAppendParamLine(s_compatParams[i].name, s_compatParams[i].value);
    }
}

static void expectedAppendCompatSetStar(void)
{
    char line[96];

    for (size_t i = 0; i < sizeof(s_compatParams) / sizeof(s_compatParams[0]); ++i) {
        const paramDef_t *p = findExpectedParam(s_compatParams[i].name);

        if (p != NULL && p->enumTable != NULL && p->enumTable->count > 0) {
            const char *lookup = paramEnumValueName(p->enumTable,
                                                    s_compatParams[i].value);

            TEST_ASSERT_NOT_NULL(lookup);
            snprintf(line, sizeof(line), "%s = %s\r\n",
                     s_compatParams[i].name, lookup);
        } else {
            snprintf(line, sizeof(line), "%s = %ld %ld %ld\r\n",
                     s_compatParams[i].name, (long)s_compatParams[i].value,
                     (long)s_compatParams[i].min, (long)s_compatParams[i].max);
        }
        expectedAppend(line);
    }
}

static void expectedAppendCompatDump(void)
{
    for (size_t i = 0; i < sizeof(s_compatParams) / sizeof(s_compatParams[0]); ++i) {
        expectedAppendSetLine(s_compatParams[i].name, s_compatParams[i].value);
    }
}

static void expectedAppendDumpDefaults(void)
{
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    expectedAppendSetLine("att_kp", 13107);
    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    expectedAppendSetLine("att_ki", 328);
    expectedAppendSetLine("att_accel_lpf", 7282);
    expectedAppendSetLine("att_yaw_ref", 0);
    expectedAppendSetLine("serialrx_provider", 0);
    expectedAppendSetLine("serialrx_uart", 0);
    expectedAppendSetLine("feature_led_strip", 1);
    expectedAppendSetLine("feature_beeper", 0);
    expectedAppendSetLine("feature_status_led", 1);
    expectedAppendSetLine("align_board_roll", 0);
    expectedAppendSetLine("align_board_pitch", 0);
    expectedAppendSetLine("align_board_yaw", 0);
    expectedAppendSetLine("align_mag", 0);
    expectedAppendSetLine("align_mag_roll", 0);
    expectedAppendSetLine("align_mag_pitch", 0);
    expectedAppendSetLine("align_mag_yaw", 0);
    expectedAppendSetLine("gps_provider", 0);
    expectedAppendSetLine("gps_sbas_mode", 6);
    expectedAppendSetLine("gps_auto_config", 1);
    expectedAppendSetLine("gps_auto_baud", 1);
    expectedAppendSetLine("gps_ublox_use_galileo", 0);
    expectedAppendSetLine("gps_ublox_use_beidou", 0);
    expectedAppendSetLine("gps_ublox_use_glonass", 0);
    expectedAppendSetLine("gps_ublox_nav_hz", 10);
    expectedAppendSetLine("motor_pwm_protocol", 0);
    expectedAppendSetLine("motor_pwm_rate", 16000);
    expectedAppendSetLine("servo_pwm_rate", 50);
    expectedAppendSetLine("min_command", 1000);
    expectedAppendSetLine("max_throttle", 1850);
    expectedAppendSetLine("looptime", 5000);
    expectedAppendSetLine("tz_offset", 0);
    expectedAppendSetLine("tz_automatic_dst", 0);
    expectedAppendSetLine("angle_kp", 262144);
    expectedAppendSetLine("feature_mask", 805375040);
    expectedAppendSetLine("airmode_type", 0);
    expectedAppendSetLine("airmode_throttle_threshold", 1150);
    expectedAppendSetLine("rx_min_usec", 885);
    expectedAppendSetLine("servo_autotrim_rotation_limit", 15);
    expectedAppendSetLine("pid_type", 3);
    expectedAppendSetLine("fw_iterm_lock_time_max_ms", 500);
    expectedAppendSetLine("fw_iterm_lock_rate_threshold", 40);
    expectedAppendSetLine("fw_iterm_lock_engage_threshold", 10);
    expectedAppendSetLine("pid_iterm_limit_percent", 33);
    expectedAppendSetLine("fw_p_level", 20);
    expectedAppendSetLine("fw_i_level", 5);
    expectedAppendSetLine("fw_d_level", 75);
    expectedAppendSetLine("max_angle_inclination_rll", 450);
    expectedAppendSetLine("max_angle_inclination_pit", 450);
    expectedAppendSetLine("fw_level_pitch_gain", 5);
    expectedAppendSetLine("fw_level_pitch_trim", 0);
    expectedAppendSetLine("mc_p_pitch", 40);
    expectedAppendSetLine("mc_i_pitch", 30);
    expectedAppendSetLine("mc_d_pitch", 23);
    expectedAppendSetLine("mc_cd_pitch", 60);
    expectedAppendSetLine("mc_p_roll", 40);
    expectedAppendSetLine("mc_i_roll", 30);
    expectedAppendSetLine("mc_d_roll", 23);
    expectedAppendSetLine("mc_cd_roll", 60);
    expectedAppendSetLine("mc_p_yaw", 85);
    expectedAppendSetLine("mc_i_yaw", 45);
    expectedAppendSetLine("mc_d_yaw", 0);
    expectedAppendSetLine("mc_cd_yaw", 60);
    expectedAppendSetLine("mc_p_level", 20);
    expectedAppendSetLine("mc_i_level", 15);
    expectedAppendSetLine("mc_d_level", 75);
    expectedAppendSetLine("fw_p_pitch", 5);
    expectedAppendSetLine("fw_i_pitch", 7);
    expectedAppendSetLine("fw_d_pitch", 0);
    expectedAppendSetLine("fw_ff_pitch", 50);
    expectedAppendSetLine("fw_p_roll", 5);
    expectedAppendSetLine("fw_i_roll", 7);
    expectedAppendSetLine("fw_d_roll", 0);
    expectedAppendSetLine("fw_ff_roll", 50);
    expectedAppendSetLine("fw_p_yaw", 6);
    expectedAppendSetLine("fw_i_yaw", 10);
    expectedAppendSetLine("fw_d_yaw", 0);
    expectedAppendSetLine("fw_ff_yaw", 60);
    expectedAppendSetLine("fw_reference_airspeed", 1500);
    expectedAppendSetLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendSetLine("fw_turn_assist_pitch_gain", 65536);
    expectedAppendSetLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendSetLine("fw_autotune_min_stick", 50);
    expectedAppendSetLine("fw_autotune_rate_adjustment", 2);
    expectedAppendSetLine("fw_autotune_max_rate_deflection", 80);
    expectedAppendSetLine("fw_min_throttle_down_pitch", 0);
    expectedAppendSetLine("fw_loiter_direction", 0);
    expectedAppendSetLine("nav_fw_auto_climb_rate", 500);
    expectedAppendSetLine("nav_fw_manual_climb_rate", 300);
    expectedAppendSetLine("nav_fw_climb_angle", 20);
    expectedAppendSetLine("nav_fw_dive_angle", 15);
    expectedAppendSetLine("nav_fw_alt_control_response", 40);
    expectedAppendSetLine("nav_fw_control_smoothness", 0);
    expectedAppendSetLine("nav_fw_cruise_thr", 1400);
    expectedAppendSetLine("nav_fw_min_thr", 1200);
    expectedAppendSetLine("nav_fw_max_thr", 1700);
    expectedAppendSetLine("nav_fw_pitch2thr", 10);
    expectedAppendSetLine("nav_fw_pitch2thr_smoothing", 6);
    expectedAppendSetLine("nav_fw_pitch2thr_threshold", 50);
    expectedAppendSetLine("nav_fw_allow_manual_thr_increase", 0);
    expectedAppendSetLine("nav_min_ground_speed", 7);
    expectedAppendSetLine("nav_fw_bank_angle", 35);
    expectedAppendSetLine("nav_fw_pos_z_p", 30);
    expectedAppendSetLine("nav_fw_pos_z_i", 5);
    expectedAppendSetLine("nav_fw_pos_z_d", 10);
    expectedAppendSetLine("nav_fw_pos_z_ff", 10);
    expectedAppendSetLine("nav_fw_pos_xy_p", 75);
    expectedAppendSetLine("nav_fw_pos_xy_i", 5);
    expectedAppendSetLine("nav_fw_pos_xy_d", 8);
    expectedAppendSetLine("nav_fw_heading_p", 60);
    expectedAppendSetLine("nav_fw_pos_hdg_p", 30);
    expectedAppendSetLine("nav_fw_pos_hdg_i", 2);
    expectedAppendSetLine("nav_fw_pos_hdg_d", 0);
    expectedAppendSetLine("nav_fw_pos_hdg_pidsum_limit", 350);
    expectedAppendSetLine("nav_fw_wp_tracking_accuracy", 0);
    expectedAppendSetLine("nav_fw_wp_tracking_max_angle", 60);
    expectedAppendSetLine("nav_fw_wp_turn_smoothing", 0);
    expectedAppendSetLine("nav_fw_soaring_motor_stop", 0);
    expectedAppendSetLine("nav_fw_soaring_pitch_deadband", 5);
    expectedAppendSetLine("nav_fw_loiter_radius", 7500);
    expectedAppendSetLine("nav_fw_cruise_speed", 0);
    expectedAppendSetLine("nav_fw_land_dive_angle", 2);
    expectedAppendSetLine("nav_fw_land_approach_length", 35000);
    expectedAppendSetLine("nav_fw_land_final_approach_pitch2throttle_mod", 100);
    expectedAppendSetLine("nav_fw_land_glide_alt", 200);
    expectedAppendSetLine("nav_fw_land_flare_alt", 150);
    expectedAppendSetLine("nav_fw_land_glide_pitch", 0);
    expectedAppendSetLine("nav_fw_land_flare_pitch", 8);
    expectedAppendSetLine("nav_fw_land_max_tailwind", 140);
    expectedAppendSetLine("nav_fw_launch_thr", 1700);
    expectedAppendSetLine("nav_fw_launch_idle_thr", 1000);
    expectedAppendSetLine("nav_fw_launch_velocity", 300);
    expectedAppendSetLine("nav_fw_launch_accel", 1863);
    expectedAppendSetLine("nav_fw_launch_max_angle", 45);
    expectedAppendSetLine("nav_fw_launch_detect_time", 40);
    expectedAppendSetLine("nav_fw_launch_idle_motor_delay", 0);
    expectedAppendSetLine("nav_fw_launch_wiggle_to_wake_idle", 0);
    expectedAppendSetLine("nav_fw_launch_motor_delay", 500);
    expectedAppendSetLine("nav_fw_launch_spinup_time", 100);
    expectedAppendSetLine("nav_fw_launch_end_time", 3000);
    expectedAppendSetLine("nav_fw_launch_min_time", 0);
    expectedAppendSetLine("nav_fw_launch_timeout", 5000);
    expectedAppendSetLine("nav_fw_launch_max_altitude", 0);
    expectedAppendSetLine("nav_fw_launch_climb_angle", 18);
    expectedAppendSetLine("nav_fw_launch_manual_throttle", 0);
    expectedAppendSetLine("nav_fw_launch_land_abort_deadband", 100);
    expectedAppendSetLine("nav_fw_yaw_deadband", 0);
    expectedAppendSetLine("nav_land_detect_sensitivity", 5);
    expectedAppendSetLine("nav_landing_bump_detection", 0);
    expectedAppendSetLine("nav_land_minalt_vspd", 50);
    expectedAppendSetLine("nav_land_maxalt_vspd", 200);
    expectedAppendSetLine("nav_land_slowdown_minalt", 500);
    expectedAppendSetLine("nav_land_slowdown_maxalt", 2000);
    expectedAppendSetLine("nav_emerg_landing_speed", 500);
    expectedAppendSetLine("nav_auto_disarm_delay", 1000);
    expectedAppendSetLine("nav_rth_altitude", 1000);
    expectedAppendSetLine("nav_rth_alt_mode", 4);
    expectedAppendSetLine("nav_rth_home_altitude", 0);
    expectedAppendSetLine("nav_rth_climb_first", 1);
    expectedAppendSetLine("nav_rth_climb_first_stage_mode", 0);
    expectedAppendSetLine("nav_rth_climb_first_stage_altitude", 0);
    expectedAppendSetLine("nav_rth_allow_landing", 1);
    expectedAppendSetLine("nav_rth_alt_control_override", 0);
    expectedAppendSetLine("nav_rth_abort_threshold", 50000);
    expectedAppendSetLine("nav_rth_use_linear_descent", 0);
    expectedAppendSetLine("nav_rth_linear_descent_start_distance", 0);
    expectedAppendSetLine("safehome_max_distance", 20000);
    expectedAppendCompatDump();
    expectedAppendSetLine("mag_declination", 0);
    expectedAppendSetLine("magzero_x", 0);
    expectedAppendSetLine("magzero_y", 0);
    expectedAppendSetLine("magzero_z", 0);
    expectedAppendSetLine("maggain_x", 1024);
    expectedAppendSetLine("maggain_y", 1024);
    expectedAppendSetLine("maggain_z", 1024);
    expectedAppendSetLine("gps_dyn_model", 3);
    expectedAppendSetLine("gps_min_sats", 6);
    expectedAppendSetLine("gps_auto_baud_max_supported", 5);
    expectedAppendSetLine("failsafe_gps_fix_estimation_delay", 7);
    expectedAppendSetLine("inav_allow_gps_fix_estimation", 0);
    expectedAppendSetLine("nav_position_timeout", 5);
    expectedAppendSetLine("servo_lpf_hz", 20);
    expectedAppendSetLine("rangefinder_median_filter", 0);
    expectedAppendSetLine("min_check", 1100);
    expectedAppendSetLine("max_check", 1900);
    expectedAppendSetLine("rx_max_usec", 2115);
    expectedAppendArmingCalibrationSet();
}

/*
 * serial, aux, smix and servo blocks in dump order.  The serial describe text
 * is read back from the live table because the TARGET fixes the rates; the
 * servo rows use the live defaults so a PWM-range default change does not hide
 * behind this helper.
 */
static void expectedAppendDumpSmixRows(void)
{
    servoMixer_t rule;
    char line[96];
    uint8_t count = mixerLoadTable();

    for (uint8_t i = 0; i < count; i++) {
        TEST_ASSERT_TRUE(servoMixerGet(i, &rule));
        snprintf(line, sizeof(line), "smix %u %u %u %d %u %d\r\n",
                 (unsigned)i, (unsigned)rule.targetChannel,
                 (unsigned)rule.inputSource, (int)rule.rate,
                 (unsigned)rule.speed, (int)rule.conditionId);
        expectedAppend(line);
    }
}

static void expectedAppendDumpSmixBlock(void)
{
    expectedAppend("\r\n# smix\r\n");
    expectedAppendDumpSmixRows();
}

static void expectedAppendDiffSmixBlock(void)
{
    if (mixerLoadTable() == 0) {
        return;
    }
    expectedAppendDumpSmixBlock();
}

static void expectedAppendArmingCalibrationGet(void)
{
    expectedAppendParamLine("init_gyro_cal", 1);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("baro_cal_tolerance", 150);
    expectedAppendGetRange("0", "1000");
    expectedAppendParamLine("small_angle", 25);
    expectedAppendGetRange("0", "180");
    expectedAppendParamLine("prearm_timeout", 10000);
    expectedAppendGetRange("0", "10000");
    expectedAppendParamLine("nav_use_fw_yaw_control", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("ibus_telemetry_type", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("3d_deadband_low", 1406);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("3d_deadband_high", 1514);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("3d_neutral", 1460);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("3d_deadband_throttle", 50);
    expectedAppendGetRange("0", "200");
    expectedAppendParamLine("motor_poles", 14);
    expectedAppendGetRange("4", "255");
    expectedAppendParamLine("servo_protocol", 0);
    expectedAppendGetValues("PWM, SBUS, SBUS_PWM");
    expectedAppendParamLine("report_cell_voltage", 0);
    expectedAppendGetRange("0", "1");
}

static void expectedAppendArmingCalibrationLines(void)
{
    expectedAppendParamLine("init_gyro_cal", 1);
    expectedAppendParamLine("baro_cal_tolerance", 150);
    expectedAppendParamLine("small_angle", 25);
    expectedAppendParamLine("prearm_timeout", 10000);
    expectedAppendParamLine("nav_use_fw_yaw_control", 0);
    expectedAppendParamLine("ibus_telemetry_type", 0);
    expectedAppendParamLine("3d_deadband_low", 1406);
    expectedAppendParamLine("3d_deadband_high", 1514);
    expectedAppendParamLine("3d_neutral", 1460);
    expectedAppendParamLine("3d_deadband_throttle", 50);
    expectedAppendParamLine("motor_poles", 14);
    expectedAppendParamLine("servo_protocol", 0);
    expectedAppendParamLine("report_cell_voltage", 0);
}

static void expectedAppendArmingCalibrationSet(void)
{
    expectedAppendSetLine("init_gyro_cal", 1);
    expectedAppendSetLine("baro_cal_tolerance", 150);
    expectedAppendSetLine("small_angle", 25);
    expectedAppendSetLine("prearm_timeout", 10000);
    expectedAppendSetLine("nav_use_fw_yaw_control", 0);
    expectedAppendSetLine("ibus_telemetry_type", 0);
    expectedAppendSetLine("3d_deadband_low", 1406);
    expectedAppendSetLine("3d_deadband_high", 1514);
    expectedAppendSetLine("3d_neutral", 1460);
    expectedAppendSetLine("3d_deadband_throttle", 50);
    expectedAppendSetLine("motor_poles", 14);
    expectedAppendSetLine("servo_protocol", 0);
    expectedAppendSetLine("report_cell_voltage", 0);
}

static void expectedAppendArmingCalibrationStar(void)
{
    expectedAppend("init_gyro_cal = 1 0 1\r\n");
    expectedAppend("baro_cal_tolerance = 150 0 1000\r\n");
    expectedAppend("small_angle = 25 0 180\r\n");
    expectedAppend("prearm_timeout = 10000 0 10000\r\n");
    expectedAppend("nav_use_fw_yaw_control = 0 0 1\r\n");
    expectedAppend("ibus_telemetry_type = 0 0 255\r\n");
    expectedAppend("3d_deadband_low = 1406 1000 2000\r\n");
    expectedAppend("3d_deadband_high = 1514 1000 2000\r\n");
    expectedAppend("3d_neutral = 1460 1000 2000\r\n");
    expectedAppend("3d_deadband_throttle = 50 0 200\r\n");
    expectedAppend("motor_poles = 14 4 255\r\n");
    expectedAppend("servo_protocol = PWM\r\n");
    expectedAppend("report_cell_voltage = 0 0 1\r\n");
}

static const char *expectedPlatformTypeName(uint8_t value)
{
    static const char *const names[] = {
        "MULTIROTOR", "AIRPLANE", "HELICOPTER", "TRICOPTER",
        "ROVER", "BOAT", "OTHER"
    };

    if (value >= sizeof(names) / sizeof(names[0])) {
        return "OTHER";
    }
    return names[value];
}

static void expectedAppendDumpControlProfileBlock(void)
{
    char line[32];

    expectedAppend("\r\n# control_profile\r\n");
    snprintf(line, sizeof(line), "control_profile %u\r\n",
             (unsigned)(systemConfig.current_profile_index + 1u));
    expectedAppend(line);
}

static void expectedAppendDumpRateProfileBlock(void)
{
    char line[32];

    expectedAppend("\r\n# rateprofile\r\n");
    snprintf(line, sizeof(line), "rateprofile %u\r\n",
             (unsigned)controlRateProfileIndex());
    expectedAppend(line);
}

static void expectedAppendDumpMixerProfileBlock(void)
{
    char line[32];

    expectedAppend("\r\n# mixer_profile\r\n");
    snprintf(line, sizeof(line), "mixer_profile %u\r\n",
             (unsigned)systemConfig.current_mixer_profile_index + 1u);
    expectedAppend(line);
}

static void expectedAppendDumpMixerConfigBlock(void)
{
    const mixerConfig_t *config =
        &mixerProfiles[systemConfig.current_mixer_profile_index]
             .mixer_config;
    char line[96];

    expectedAppend("\r\n# mixer_config\r\n");
    snprintf(line, sizeof(line), "set platform_type = %s\r\n",
             expectedPlatformTypeName(config->platformType));
    expectedAppend(line);
    snprintf(line, sizeof(line), "set has_flaps = %u\r\n",
             (unsigned)(config->hasFlaps != 0 ? 1u : 0u));
    expectedAppend(line);
    snprintf(line, sizeof(line), "set motorstop_on_low = %u\r\n",
             (unsigned)(config->motorstopOnLow != 0 ? 1u : 0u));
    expectedAppend(line);
    snprintf(line, sizeof(line), "set model_preview_type = %d\r\n",
             (int)(int16_t)config->appliedMixerPreset);
    expectedAppend(line);
    snprintf(line, sizeof(line), "set mixer_switch_trans_timer = %u\r\n",
             (unsigned)config->switchTransitionTimer);
    expectedAppend(line);
}

static void expectedAppendDumpMmixBlock(void)
{
    char line[96];
    uint8_t count = motorMixerRuleCount();

    expectedAppend("\r\n# Mixer: motor mixer\r\nmmix reset\r\n");
    for (uint8_t i = 0; i < count; i++) {
        motorMixer_t entry;

        TEST_ASSERT_TRUE(motorMixerGet(i, &entry));
        snprintf(line, sizeof(line), "mmix %u %ld %ld %ld %ld\r\n",
                 (unsigned)i,
                 (long)(((int64_t)entry.throttle * 1000) / 65536),
                 (long)(((int64_t)entry.roll * 1000) / 65536),
                 (long)(((int64_t)entry.pitch * 1000) / 65536),
                 (long)(((int64_t)entry.yaw * 1000) / 65536));
        expectedAppend(line);
    }
}

static void expectedAppendDumpLedBlock(void)
{
    char serialized[32];
    char line[64];

    expectedAppend("\r\n# LEDs\r\n");
    for (uint16_t i = 0; i < LED_CONFIG_MAX_STRIP_LENGTH; i++) {
        ledEffectGenerateConfig(ledConfigGet(i), serialized,
                                sizeof(serialized));
        snprintf(line, sizeof(line), "led %u %s\r\n", (unsigned)i,
                 serialized);
        expectedAppend(line);
    }
}

static void expectedAppendDumpLedColorBlock(void)
{
    char line[48];

    expectedAppend("\r\n# LED color\r\n");
    for (uint8_t i = 0; i < LED_CONFIG_COLOR_COUNT; i++) {
        const ledHsv_t *color = ledConfigColor(i);

        snprintf(line, sizeof(line), "color %u %d,%u,%u\r\n",
                 (unsigned)i, (int)color->h, (unsigned)color->s,
                 (unsigned)color->v);
        expectedAppend(line);
    }
}

static void expectedAppendDumpLedModeColorBlock(void)
{
    char line[48];

    expectedAppend("\r\n# LED mode_color\r\n");
    for (uint8_t mode = 0; mode < LED_CONFIG_MODE_COUNT; mode++) {
        for (uint8_t function = 0; function < LED_CONFIG_DIRECTION_COUNT;
             function++) {
            snprintf(line, sizeof(line), "mode_color %u %u %u\r\n",
                     (unsigned)mode, (unsigned)function,
                     (unsigned)ledConfigModeColor(mode, function));
            expectedAppend(line);
        }
    }
    for (uint8_t special = 0; special < LED_CONFIG_SPECIAL_COLOR_COUNT;
         special++) {
        snprintf(line, sizeof(line), "mode_color %u %u %u\r\n",
                 (unsigned)LED_CONFIG_SPECIAL_MODE, (unsigned)special,
                 (unsigned)ledConfigSpecialColor(special));
        expectedAppend(line);
    }
}

static void expectedAppendDumpWaypointBlock(void)
{
    char line[96];
    uint16_t count = waypointCount();
    bool valid = waypointListValid();

    expectedAppend("\r\n# Mission Control Waypoints [wp]\r\n");
    snprintf(line, sizeof(line), "#wp %u %svalid\r\n", (unsigned)count,
             valid ? "" : "in");
    expectedAppend(line);
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        waypoint_t wp;

        memset(&wp, 0, sizeof(wp));
        (void)waypointSlotGet(i, &wp);
        snprintf(line, sizeof(line),
                 "wp %u %u %ld %ld %ld %d %d %d %u\r\n",
                 (unsigned)i, (unsigned)wp.action, (long)wp.lat,
                 (long)wp.lon, (long)wp.alt, (int)wp.p1, (int)wp.p2,
                 (int)wp.p3, (unsigned)wp.flag);
        expectedAppend(line);
    }
}

static void expectedAppendDumpFwApproachBlock(void)
{
    char line[96];

    expectedAppend("\r\n# Fixed Wing Approach\r\n");
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; i++) {
        const navFwAutolandApproach_t *approach = fwAutolandApproach(i);

        snprintf(line, sizeof(line), "fwapproach %u %d %d %u %d %d %u\r\n",
                 (unsigned)i, (int)approach->approachAlt,
                 (int)approach->landAlt,
                 (unsigned)approach->approachDirection,
                 (int)approach->landApproachHeading1,
                 (int)approach->landApproachHeading2,
                 (unsigned)approach->isSeaLevelRef);
        expectedAppend(line);
    }
}

static void expectedAppendDumpOsdLayoutBlock(void)
{
    char line[64];

    expectedAppend("\r\n# OSD [osd_layout]\r\n");
    for (uint8_t layout = 0; layout < OSD_LAYOUT_COUNT; layout++) {
        for (int item = 0; item < OSD_ITEM_COUNT; item++) {
            uint16_t position = osdLayouts()->item_pos[layout][item];

            snprintf(line, sizeof(line), "osd_layout %u %d %u %u %c\r\n",
                     (unsigned)layout, item, (unsigned)OSD_X(position),
                     (unsigned)OSD_Y(position),
                     (position & OSD_VISIBLE_FLAG) != 0 ? 'V' : 'H');
            expectedAppend(line);
        }
    }
}

static uint32_t expectedFloatScaled10000(uint32_t bits)
{
    uint32_t exponent = (bits >> 23) & 0xFFu;
    uint32_t mantissa = bits & 0x7FFFFFu;
    uint64_t significand;
    uint64_t numerator;
    int shift;
    uint64_t quotient;
    uint64_t remainder;
    uint64_t half;

    if (exponent == 0) {
        return 0;
    }
    significand = (1ULL << 23) | mantissa;
    numerator = significand * 10000u;
    shift = 150 - (int)exponent;
    if (shift <= 0) {
        return (uint32_t)(numerator << (-shift));
    }
    quotient = numerator >> shift;
    remainder = numerator - (quotient << shift);
    half = 1ULL << (shift - 1);
    if (remainder > half || (remainder == half && (quotient & 1u) != 0)) {
        ++quotient;
    }
    return (uint32_t)quotient;
}

static uint32_t batteryProfileFloatBits(uint8_t index, bool idle)
{
    uint32_t bits;
    const void *source = idle
        ? (const void *)&batteryProfiles[index].motor.throttleIdle
        : (const void *)&batteryProfiles[index].motor.throttleScale;

    memcpy(&bits, source, sizeof(bits));
    return bits;
}

static void setBatteryProfileFloatBits(uint8_t index, bool idle, uint32_t bits)
{
    void *destination = idle
        ? (void *)&batteryProfiles[index].motor.throttleIdle
        : (void *)&batteryProfiles[index].motor.throttleScale;

    memcpy(destination, &bits, sizeof(bits));
}

static void expectedAppendBatteryFloatSetLine(const char *name,
                                              uint32_t bits)
{
    uint32_t scaled = expectedFloatScaled10000(bits);
    uint32_t whole = scaled / 10000u;
    uint32_t fraction = scaled % 10000u;
    char fractionText[8];
    char line[64];
    size_t len;

    if (fraction == 0) {
        snprintf(line, sizeof(line), "set %s = %u\r\n", name,
                 (unsigned)whole);
        expectedAppend(line);
        return;
    }
    snprintf(fractionText, sizeof(fractionText), "%04u",
             (unsigned)fraction);
    len = strlen(fractionText);
    while (len > 0 && fractionText[len - 1] == '0') {
        fractionText[--len] = '\0';
    }
    snprintf(line, sizeof(line), "set %s = %u.%s\r\n", name,
             (unsigned)whole, fractionText);
    expectedAppend(line);
}

static void expectedAppendDumpBatteryProfileBlock(void)
{
    uint8_t index = systemConfig.current_battery_profile_index;
    uint32_t idleBits;
    uint32_t scaleBits;
    char line[32];

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }
    expectedAppend("\r\n# battery_profile\r\n");
    snprintf(line, sizeof(line), "battery_profile %u\r\n",
             (unsigned)(index + 1u));
    expectedAppend(line);
    memcpy(&idleBits, &batteryProfiles[index].motor.throttleIdle,
           sizeof(idleBits));
    memcpy(&scaleBits, &batteryProfiles[index].motor.throttleScale,
           sizeof(scaleBits));
    expectedAppendBatteryFloatSetLine("throttle_idle", idleBits);
    expectedAppendBatteryFloatSetLine("throttle_scale", scaleBits);
}

static void expectedAppendDumpBlocks(void)
{
    portConfig_t cfg;
    char err[96];
    char line[96];

    expectedAppendDumpControlProfileBlock();
    expectedAppendDumpRateProfileBlock();
    expectedAppendDumpMixerProfileBlock();
    expectedAppendDumpMixerConfigBlock();
    expectedAppendDumpMmixBlock();
    expectedAppendDumpLedBlock();
    expectedAppendDumpLedColorBlock();
    expectedAppendDumpLedModeColorBlock();

    expectedAppend("\r\n# serial\r\n");
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    for (uint8_t row = SERIAL_ROW_UART0; row < SERIAL_CONFIG_ROW_COUNT; row++) {
        TEST_ASSERT_TRUE(portConfigDescribe(&cfg, row, line, sizeof(line)));
        expectedAppend("serial ");
        expectedAppend(line);
        expectedAppend("\r\n");
    }

    expectedAppend("\r\n# aux\r\n");
    expectedAppend("aux 0 0 0 1500 2100\r\n");

    expectedAppend("\r\n# map\r\n");
    expectedAppend("map AETR1234\r\n");

    expectedAppend("\r\n# rxrange\r\n");
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        snprintf(line, sizeof(line), "rxrange %u %u %u\r\n", (unsigned)i,
                 (unsigned)rxInputConfig.rxrangeMin[i],
                 (unsigned)rxInputConfig.rxrangeMax[i]);
        expectedAppend(line);
    }

    expectedAppend("\r\n# logic\r\n");

    expectedAppend("\r\n# gvar\r\n");
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        snprintf(line, sizeof(line), "gvar %u %ld\r\n", (unsigned)i,
                 (long)mspLegacyConfig()->globalVariables[i]);
        expectedAppend(line);
    }

    expectedAppend("\r\n# adjrange\r\n");

    expectedAppendDumpSmixBlock();

    expectedAppend("\r\n# servo\r\n");
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        snprintf(line, sizeof(line), "servo %u %d %d %d %d\r\n",
                 (unsigned)i, (int)servoParams[i].min,
                 (int)servoParams[i].max, (int)servoParams[i].middle,
                 (int)servoParams[i].rate);
        expectedAppend(line);
    }

    expectedAppend("\r\n# safehome\r\n");
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        snprintf(line, sizeof(line), "safehome %u %u %d %d\r\n",
                 (unsigned)i, (unsigned)safeHomeConfig[i].enabled,
                 (int)safeHomeConfig[i].lat, (int)safeHomeConfig[i].lon);
        expectedAppend(line);
    }

    expectedAppendDumpWaypointBlock();
    expectedAppendDumpFwApproachBlock();
    expectedAppendDumpOsdLayoutBlock();
    expectedAppendDumpBatteryProfileBlock();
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
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "softpwm"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "soft_pwm"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "candidates"));
}

static void test_soft_pwm_command_absent(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("softpwm\r\n");
    processAll();

    expectedReset();
    expectedAppend("softpwm\r\n");
    expectedAppend("### ERROR: Unknown command, try 'help'");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("soft_pwm\r\n");
    processAll();

    expectedReset();
    expectedAppend("soft_pwm\r\n");
    expectedAppend("### ERROR: Unknown command, try 'help'");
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

static void test_boot_command_unavailable(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("boot\r\n");
    processAll();

    expectedReset();
    expectedAppend("boot\r\n");
    expectedAppend("BOOT: record unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_status_command(void)
{    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    expectedAppend("Arming disabled flags: 0x00000000\r\n");
    expectedAppend("  none\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void statusNoopTask(void *arg)
{
    (void)arg;
}

/*
 * The rates come from the registered scheduler slots, never from literals.
 * test_console links the weak mspFcSnapshotCycleTimeUs() stub, so the measured
 * cycle time has no source here and must print n/a instead of 0.
 */
static void test_status_reports_registered_rates(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("control+console", 100U,
                                       SCHEDULER_PRIORITY_MEDIUM,
                                       statusNoopTask, NULL));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: 100, "
                   "RX rate: 100, System rate: 100\r\n");
    expectedAppend("Arming disabled flags: 0x00000000\r\n");
    expectedAppend("  none\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_status_reports_waiting_for_gps_fix(void)
{
    s_stubArmingFlags = MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE;
    s_stubArmingBlockerMask = NAV_ARMING_BLOCKER_MISSING_GPS_FIX;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    expectedAppend("Arming disabled flags: 0x00000800\r\n");
    expectedAppend("  WAITING FOR GPS FIX\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_status_omits_waiting_for_gps_fix_without_blocker(void)
{
    s_stubArmingFlags = MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE;
    s_stubArmingBlockerMask = 0u;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    expectedAppend("Arming disabled flags: 0x00000800\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_status_omits_waiting_for_gps_fix_without_nav_flag(void)
{
    s_stubArmingFlags = 0u;
    s_stubArmingBlockerMask = NAV_ARMING_BLOCKER_MISSING_GPS_FIX;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    expectedAppend("Arming disabled flags: 0x00000000\r\n");
    expectedAppend("  none\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void expectedStatusPreamble(uint32_t flags)
{
    char line[64];

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 0%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    snprintf(line, sizeof(line), "Arming disabled flags: 0x%08lx\r\n",
             (unsigned long)flags);
    expectedAppend(line);
}

/*
 * iNav fc/cli.c:4188-4201 and io/osd.h:59-79: each producible flag resolves
 * to its own line, and the NAVIGATION_UNSAFE flag expands through the blocker
 * mask.
 */
static void test_status_prints_each_producible_reason(void)
{
    static const struct {
        uint32_t flags;
        uint32_t navMask;
        const char *line;
    } cases[] = {
        { MSP_FC_ARMING_DISABLED_THROTTLE, 0u, "THROTTLE IS NOT LOW" },
        { MSP_FC_ARMING_DISABLED_RC_LINK, 0u, "NO RC LINK" },
        { MSP_FC_ARMING_DISABLED_BOXFAILSAFE, 0u, "FAILSAFE MODE ENABLED" },
        { MSP_FC_ARMING_DISABLED_FAILSAFE_SYSTEM, 0u, "DISABLED BY FAILSAFE" },
        { MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE,
          NAV_ARMING_BLOCKER_MISSING_GPS_FIX, "WAITING FOR GPS FIX" },
        { MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE,
          NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE,
          "DISABLE NAVIGATION FIRST" },
        { MSP_FC_ARMING_DISABLED_NAVIGATION_UNSAFE,
          NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR, "FIRST WP TOO FAR" },
        { ARMING_DISABLED_PWM_OUTPUT_ERROR, 0u, "PWM INIT ERROR" },
    };

    enterCli();
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        s_stubArmingFlags = cases[i].flags;
        s_stubArmingBlockerMask = cases[i].navMask;
        fcConsoleStubClearCapture();
        feedText("status\r\n");
        processAll();

        expectedStatusPreamble(cases[i].flags);
        expectedAppend("  ");
        expectedAppend(cases[i].line);
        expectedAppend("\r\n");
        expectedAppend(s_prompt);
        assertExpected();
    }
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
    expectedAppend("auto_tune 0\r\n");
    expectedAppend("autotune_samples 0 0 0\r\n");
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
    expectedAppend("auto_tune 0\r\n");
    expectedAppend("autotune_samples 0 0 0\r\n");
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
    expectedAppend("angle_kp 4.000000\r\n");
    expectedAppend("pid: invalid\r\n");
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
    expectedAppend("pid: invalid\r\n");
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

static void expectedAppendEmptyWaypoints(uint8_t first)
{
    char line[32];

    for (uint8_t i = first; i < NAV_MAX_WAYPOINTS; i++) {
        snprintf(line, sizeof(line), "wp %u 0 0 0 0 0 0 0 0\r\n",
                 (unsigned)i);
        expectedAppend(line);
    }
}

static void loadTwoPointMission(void)
{
    waypoint_t list[2];

    memset(list, 0, sizeof(list));
    list[0].action = NAV_WP_ACTION_WAYPOINT;
    list[0].lat = 1000000;
    list[0].lon = -2000000;
    list[0].alt = 3000;
    list[0].p1 = 10;
    list[0].p2 = -20;
    list[0].p3 = 3;
    list[0].flag = 0U;
    list[1].action = NAV_WP_ACTION_SET_HEAD;
    list[1].lat = 1100000;
    list[1].lon = 2100000;
    list[1].alt = 4000;
    list[1].p1 = 90;
    list[1].flag = NAV_WP_FLAG_LAST;
    TEST_ASSERT_TRUE(waypointLoad(list, 2U));
}

static void test_wp_empty_list(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("wp\r\n");
    processAll();

    expectedReset();
    expectedAppend("wp\r\n");
    expectedAppend("#wp 0 invalid\r\n");
    expectedAppendEmptyWaypoints(0U);
    expectedAppend(s_prompt);
    assertExpected();
}

/*
 * iNav printWaypoints format (fc/cli.c:1593-1632):
 * `wp %u %u %d %d %d %d %d %d %u` = index, action, lat, lon, alt,
 * p1, p2, p3, flag.  Sizes follow the struct: action/flags unsigned,
 * lat/lon/alt signed, p1..p3 signed 16-bit.
 */
static void test_wp_lists_a_two_point_mission(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    loadTwoPointMission();

    feedText("wp\r\n");
    processAll();

    expectedReset();
    expectedAppend("wp\r\n");
    expectedAppend("#wp 2 valid\r\n");
    expectedAppend("wp 0 1 1000000 -2000000 3000 10 -20 3 0\r\n");
    expectedAppend("wp 1 7 1100000 2100000 4000 90 0 0 165\r\n");
    expectedAppendEmptyWaypoints(2U);
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_wp_reset_clears_the_list(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    loadTwoPointMission();

    feedText("wp reset\r\n");
    processAll();

    expectedReset();
    expectedAppend("wp reset\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());
}

static void test_wp_save_reset_load_restores_the_mission(void)
{
    waypoint_t got;

    enterCli();
    fcConsoleStubClearCapture();
    loadTwoPointMission();

    feedText("wp save\r\n");
    processAll();
    expectedReset();
    expectedAppend("wp save\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("wp reset\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT16(0U, waypointCount());

    fcConsoleStubClearCapture();
    feedText("wp load\r\n");
    processAll();
    expectedReset();
    expectedAppend("wp load\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_WAYPOINT, got.action);
    TEST_ASSERT_EQUAL_INT32(1000000, got.lat);
    TEST_ASSERT_EQUAL_INT32(-2000000, got.lon);
    TEST_ASSERT_EQUAL_UINT8(0U, got.flag);
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_SET_HEAD, got.action);
    TEST_ASSERT_EQUAL_INT32(1100000, got.lat);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, got.flag);
}

static void test_wp_unknown_subcommand_does_nothing(void)
{
    waypoint_t got;

    enterCli();
    fcConsoleStubClearCapture();
    loadTwoPointMission();

    feedText("wp set 1\r\n");
    processAll();

    expectedReset();
    expectedAppend("wp set 1\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_EQUAL_UINT16(2U, waypointCount());
    TEST_ASSERT_TRUE(waypointGet(1U, &got));
    TEST_ASSERT_EQUAL_INT32(1000000, got.lat);
    TEST_ASSERT_TRUE(waypointGet(2U, &got));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, got.flag);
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
    sensorBusProcess500Hz();
    sensorBusProcess500Hz();
    setBaroPressureRaw();
    sensorBusProcess500Hz();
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
    expectedAppendSensorRow("baro", "BMP085", "0x77", "0x55", "ok", "yes",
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
                            0UL, "100",
                            "mag 32767 -32768 32767 raw 12000 -12000 6000");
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
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_INT(0, mockI2cCallCount());

    fcConsoleStubClearCapture();
    consoleI2cService();
    TEST_ASSERT_TRUE(mockI2cCallCount() > 0);
    expectedReset();
    expectedAppend("0x1E: 48 34 33 00\r\n");
    expectedAppend("0x68: 68 00 00 00\r\n");
    expectedAppend("i2cscan: 2 device(s)\r\n");
    assertExpected();
}

static void test_i2cscan_rejects_request_while_pending(void)
{
    mockI2cSetDevice(0x68U, true);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("i2cscan\r\ni2cscan\r\n");
    processAll();

    expectedReset();
    expectedAppend("i2cscan\r\n");
    expectedAppend("i2cscan\r\n");
    expectedAppend("### ERROR: i2cscan already pending\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    consoleI2cService();
    expectedReset();
    expectedAppend("0x68: 00 00 00 00\r\n");
    expectedAppend("i2cscan: 1 device(s)\r\n");
    assertExpected();
}

static void test_i2cscan_pending_is_dropped_when_cli_exits(void)
{
    mockI2cSetDevice(0x68U, true);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("i2cscan\r\n");
    processAll();

    expectedReset();
    expectedAppend("i2cscan\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("exit\r\n");
    processAll();
    expectedReset();
    expectedAppend("exit\r\n");
    expectedAppend("\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting");
    assertExpected();

    fcConsoleStubClearCapture();
    consoleI2cService();
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
}

static void test_i2cread_parses_args_and_rejects_bad_length(void)
{
    mockI2cSetDevice(0x2CU, true);
    mockI2cSetRegister(0x2CU, 0x75U, 0x98U);
    mockI2cSetRegister(0x2CU, 0x76U, 0x12U);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("i2cread 0x2C 0x75 2\r\n");
    processAll();

    expectedReset();
    expectedAppend("i2cread 0x2C 0x75 2\r\n");
    expectedAppend("i2cread: 0x2C [0x75] = 0x98\r\n");
    expectedAppend("i2cread: 0x2C [0x76] = 0x12\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("i2cread 0x2C 0x75 17\r\n");
    processAll();

    expectedReset();
    expectedAppend("i2cread 0x2C 0x75 17\r\n");
    expectedAppend("### ERROR: i2cread length must be 1..16\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static uint32_t s_consoleBurnUs;

static void burnConsoleTask(void *arg)
{
    (void)arg;
    fcConsoleStubAdvanceMicros(s_consoleBurnUs);
}

/*
 * The CPU column is the scheduler's averaged busy window, never the
 * instantaneous lastRunUs/period ratio: this run takes 110% of its period but
 * the first one-second window has not closed yet.
 */
static void test_tasks_shows_average_not_instantaneous(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("slow", 100U, SCHEDULER_PRIORITY_MEDIUM, slowConsoleTask,
                                       NULL));
    TEST_ASSERT_TRUE(schedulerStart());

    fcConsoleStubAdvanceMicros(10000U);
    schedulerTick();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("tasks\r\n");
    processAll();

    expectedReset();
    expectedAppend("tasks\r\n");
    expectedAppend("Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)  Blk%(1s)\r\n");
    expectedAppend("slow                  100         1         1     10000  0.0%  0.0%\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_tasks_reports_averaged_cpu(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("burn", 100U, SCHEDULER_PRIORITY_MEDIUM, burnConsoleTask,
                                       NULL));
    TEST_ASSERT_TRUE(schedulerStart());

    /* One 10 ms run inside a window that measures exactly 1 s. */
    s_consoleBurnUs = 10000U;
    fcConsoleStubAdvanceMicros(990000U);
    schedulerTick();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("tasks\r\n");
    processAll();

    expectedReset();
    expectedAppend("tasks\r\n");
    expectedAppend("Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)  Blk%(1s)\r\n");
    expectedAppend("burn                  100         1         0    990000  1.0%  0.0%\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

/* Same window semantics as `tasks`: the status bar value is the scheduler's
 * completed busy window (25 ms busy in a 1 s window is 25%). */
static void test_status_reports_measured_system_load(void)
{
    TEST_ASSERT_TRUE(schedulerRegister("burn", 100U, SCHEDULER_PRIORITY_MEDIUM, burnConsoleTask,
                                       NULL));
    TEST_ASSERT_TRUE(schedulerStart());

    s_consoleBurnUs = 250000U;
    fcConsoleStubAdvanceMicros(750000U);
    schedulerTick();

    enterCli();
    fcConsoleStubClearCapture();

    feedText("status\r\n");
    processAll();

    expectedReset();
    expectedAppend("status\r\n");
    expectedAppend("INAV/TEST 8.0.0 2026-01-01 / 00:00:00 (test)\r\n");
    expectedAppend("GCC-test\r\n");
    expectedAppend("System Uptime: 0 seconds\r\n");
    expectedAppend("System load: 25%, cycle time: n/a, PID rate: n/a, "
                   "RX rate: n/a, System rate: n/a\r\n");
    expectedAppend("Arming disabled flags: 0x00000000\r\n");
    expectedAppend("  none\r\n");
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
    expectedAppend("aux 0 0 0 1500 2100\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900\r\n", i);
        expectedAppend(line);
    }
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
    expectedAppend("aux 0 12 1 1000 1200\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900\r\n", i);
        expectedAppend(line);
    }
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_aux_accepts_legacy_state_suffix(void)
{
    modeActivationCondition_t condition;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("aux 2 12 1 1000 1200 active\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux 2 12 1 1000 1200 active\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(rcModesGetCondition(2, &condition));

    fcConsoleStubClearCapture();
    feedText("aux 3 12 1 1000 1200 idle\r\n");
    processAll();

    expectedReset();
    expectedAppend("aux 3 12 1 1000 1200 idle\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(rcModesGetCondition(3, &condition));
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
    expectedAppend("aux 0 255 0 900 900\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900\r\n", i);
        expectedAppend(line);
    }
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

    for (uint8_t i = 0; i < 6; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &rules[i]));
    }

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mixer\r\n");
    processAll();

    expectedReset();
    expectedAppend("mixer\r\n");
    expectedAppend("mixer 0 ROLL 50 0 -1\r\n");
    expectedAppend("mixer 1 PITCH -25 0 -1\r\n");
    expectedAppend("mixer 2 THROTTLE 100 0 -1\r\n");
    expectedAppend("mixer 3 YAW 300 0 -1\r\n");
    expectedAppend("mixer 4 RC_CH5 75 5 0\r\n");
    expectedAppend("mixer 5 GVAR0 -10 0 3\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

/*
 * PARAM_DEFAULTS_NO_MIXER leaves the rule table empty, so the dump stops at
 * the first rate == 0 rule (iNav cli.c:1951-1957) and prints only the header.
 */
static void test_mixer_empty_table_prints_nothing(void)
{
    servoMixer_t zeroed = { 0, INPUT_STABILIZED_ROLL, 0, 0, -1 };

    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &zeroed));
    }

    enterCli();
    fcConsoleStubClearCapture();

    feedText("mixer\r\n");
    processAll();

    expectedReset();
    expectedAppend("mixer\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mmix_round_trip_unit_chain(void)
{
    motorMixer_t entry;
    char line[32];
    int32_t milli;
    int32_t wire;

    enterCli();
    fcConsoleStubClearCapture();

    expectedReset();
    feedText("mmix 0 1500 0 0 0\r\n");
    processAll();
    expectedAppend("mmix 0 1500 0 0 0\r\n");
    expectedAppend("mmix 0 1500 0 0 0\r\n");
    expectedAppend("mmix 1 0 0 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(motorMixerGet(0, &entry));
    TEST_ASSERT_EQUAL_INT32(98304, entry.throttle);
    milli = (int32_t)(((int64_t)entry.throttle * 1000) / 65536);
    TEST_ASSERT_EQUAL_INT32(1500, milli);
    wire = milli + 2000;
    TEST_ASSERT_EQUAL_INT32(3500, wire);
    TEST_ASSERT_EQUAL_INT32(4000, 2000 + 2000);
    TEST_ASSERT_EQUAL_INT32(0, -2000 + 2000);
    TEST_ASSERT_EQUAL_INT32(98304,
        (int32_t)(((int64_t)(wire - 2000) * 65536) / 1000));

    fcConsoleStubClearCapture();
    feedText("mmix\r\n");
    processAll();
    expectedReset();
    expectedAppend("mmix\r\n");
    expectedAppend("mmix 0 1500 0 0 0\r\n");
    expectedAppend("mmix 1 0 0 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_mmix_reset_clears_throttle_only(void)
{
    motorMixer_t entry;

    entry.throttle = 98304;
    entry.roll = 32768;
    entry.pitch = -32768;
    entry.yaw = 16384;
    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        TEST_ASSERT_TRUE(motorMixerSet(i, &entry));
    }

    enterCli();
    fcConsoleStubClearCapture();
    expectedReset();
    feedText("mmix reset\r\n");
    processAll();
    expectedAppend("mmix reset\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        TEST_ASSERT_TRUE(motorMixerGet(i, &entry));
        TEST_ASSERT_EQUAL_INT32(0, entry.throttle);
        TEST_ASSERT_EQUAL_INT32(32768, entry.roll);
        TEST_ASSERT_EQUAL_INT32(-32768, entry.pitch);
        TEST_ASSERT_EQUAL_INT32(16384, entry.yaw);
    }
}

static void test_mmix_rejects_out_of_range(void)
{
    static const char *const inputs[] = {
        "mmix 12 0 0 0 0\r\n",
        "mmix 0 2001 0 0 0\r\n",
        "mmix 0 0 -2001 0 0\r\n",
        "mmix 0 0 0 0 x\r\n",
    };
    static const char *const error =
        "### ERROR: mmix expects <index 0..11> <throttle> <roll> <pitch> "
        "<yaw> (-2000..2000)\r\n";

    enterCli();
    fcConsoleStubClearCapture();
    expectedReset();
    for (size_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++) {
        feedText(inputs[i]);
        processAll();
        expectedAppend(inputs[i]);
        expectedAppend(error);
        expectedAppend(s_prompt);
    }
    assertExpected();
}

static void test_motor_sets_and_reads_back(void)
{
    char line[48];
    static const char *const error =
        "### ERROR: motor expects <index 0..11> [<value 1000..2000>]\r\n";

    enterCli();
    fcConsoleStubClearCapture();
    expectedReset();

    feedText("motor 0 1800\r\n");
    processAll();
    expectedAppend("motor 0 1800\r\n");
    expectedAppend("motor 0: 1800\r\n");
    expectedAppend(s_prompt);

    feedText("motor 0\r\n");
    processAll();
    expectedAppend("motor 0\r\n");
    expectedAppend("motor 0: 1800\r\n");
    expectedAppend(s_prompt);

    feedText("motor 12 1800\r\n");
    processAll();
    expectedAppend("motor 12 1800\r\n");
    expectedAppend(error);
    expectedAppend(s_prompt);

    feedText("motor 0 999\r\n");
    processAll();
    expectedAppend("motor 0 999\r\n");
    expectedAppend(error);
    expectedAppend(s_prompt);

    feedText("motor\r\n");
    processAll();
    expectedAppend("motor\r\n");
    for (int i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        int32_t *slot = motorDisarmedMutable((uint8_t)i);

        if (slot == NULL) {
            continue;
        }
        snprintf(line, sizeof(line), "motor %d: %d\r\n", i, (int)*slot);
        expectedAppend(line);
    }
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_NOT_NULL(motorDisarmedMutable(0));
    TEST_ASSERT_EQUAL_INT32(1800, *motorDisarmedMutable(0));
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
    expectedAppend("aux 0 0 0 1500 2100\r\n");
    for (int i = 1; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "aux %d 255 0 900 900\r\n", i);
        expectedAppend(line);
    }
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
    expectedAppend("auto_tune 0\r\n");
    expectedAppend("autotune_samples 0 0 0\r\n");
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
    expectedAppend("serial 20 0x1 115200 0 0 0\r\n");
    expectedAppend("serial 0 0x40 0 0 0 0\r\n");
    expectedAppend("serial 1 0x2 0 9600 0 0\r\n");
    expectedAppend("serial 2 0x1 115200 0 0 0\r\n");
    expectedAppend("BLE: MSP (closed)\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_serial_command_accepts_wire_only_function(void)
{
    serialConfig_t serial;
    portConfig_t cfg;
    char err[96] = "";

    enterCli();
    fcConsoleStubClearCapture();

    feedText("serial 1 0x10 0 0 0 0\r\n");
    processAll();

    expectedReset();
    expectedAppend("serial 1 0x10 0 0 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_TELEMETRY_LTM,
                             serial.portConfigs[SERIAL_ROW_UART1]
                                 .functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&cfg, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, cfg.ports[1].function);
    TEST_ASSERT_EQUAL_UINT32(0u, cfg.ports[1].baud);
}

static void test_serial_command_frozen_guard_and_readback(void)
{
    serialConfig_t serial;
    portConfig_t resolved;
    char err[96] = "";

    enterCli();
    fcConsoleStubClearCapture();
    outputConfigMarkBootFrozen();
    s_testArmed = true;

    feedText("serial 1 0x0 0 0 0 0\r\n");
    processAll();
    expectedReset();
    expectedAppend("serial 1 0x0 0 0 0 0\r\n");
    expectedAppend("### ERROR: Output mapping changes require disarmed "
                   "configuration and reboot\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             serial.portConfigs[serialPortToRow(1u)]
                                 .functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
                             serialConfigActive()->portConfigs[
                                 serialPortToRow(1u)].functionMask);

    /* Mapping-neutral baud change is accepted while armed and updates the
     * active serial snapshot via the existing runtime apply path. */
    fcConsoleStubClearCapture();
    feedText("serial 1 0x2 0 115200 0 0\r\n");
    processAll();
    expectedReset();
    expectedAppend("serial 1 0x2 0 115200 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT8(8u,
        serial.portConfigs[serialPortToRow(1u)].baudIndex[1]);
    TEST_ASSERT_EQUAL_UINT8(8u,
        serialConfigActive()->portConfigs[serialPortToRow(1u)]
            .baudIndex[1]);

    /* Disarmed mapping-affecting write is config-view only; CLI readback shows
     * the new config while the active snapshot still holds boot pins. */
    s_testArmed = false;
    fcConsoleStubClearCapture();
    feedText("serial 1 0x0 0 0 0 0\r\n");
    processAll();
    expectedReset();
    expectedAppend("serial 1 0x0 0 0 0 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT32(0u,
        serial.portConfigs[serialPortToRow(1u)].functionMask);
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_GPS,
        serialConfigActive()->portConfigs[serialPortToRow(1u)].functionMask);
    TEST_ASSERT_TRUE(portConfigResolve(&resolved, err, sizeof(err)));
    TEST_ASSERT_EQUAL_INT(PORT_FUNCTION_NONE, resolved.ports[1].function);

    fcConsoleStubClearCapture();
    feedText("serial\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "serial 1 0x0 0 0 0 0\r\n"));
    outputConfigTestSetBootFrozen(false);
}

static void test_ble_command_status(void)
{
    s_bleStatus.connected = false;
    s_bleStatus.advertising = true;
    s_bleStatus.adv_active = true;
    s_bleStatus.generation = 7u;
    s_bleStatus.window_deadline_ms = 181000u;
    s_bleStatus.tx_drop_bytes = 12u;
    s_bleStatus.rx_drop_bytes = 34u;
    strcpy(systemConfig.craftName, "TESTCRAFT");
    fcConsoleStubSetMillis(1000u);

    enterCli();
    fcConsoleStubClearCapture();
    feedText("ble status\r\n");
    processAll();

    expectedReset();
    expectedAppend("ble status\r\n");
    expectedAppend("BLE: ready=1 connected=0 advertising=1 adv_active=1 "
                   "generation=7\r\n");
    expectedAppend("window: deadline=181000ms remaining=180s\r\n");
    expectedAppend("name: TESTCRAFT\r\n");
    expectedAppend("drops: tx=12 rx=34\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("ble\r\n");
    processAll();

    expectedReset();
    expectedAppend("ble\r\n");
    expectedAppend("BLE: ready=1 connected=0 advertising=1 adv_active=1 "
                   "generation=7\r\n");
    expectedAppend("window: deadline=181000ms remaining=180s\r\n");
    expectedAppend("name: TESTCRAFT\r\n");
    expectedAppend("drops: tx=12 rx=34\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    systemConfig.craftName[0] = '\0';
    fcConsoleStubClearCapture();
    feedText("ble status\r\n");
    processAll();

    expectedReset();
    expectedAppend("ble status\r\n");
    expectedAppend("BLE: ready=1 connected=0 advertising=1 adv_active=1 "
                   "generation=7\r\n");
    expectedAppend("window: deadline=181000ms remaining=180s\r\n");
    expectedAppend("name: TEST\r\n");
    expectedAppend("drops: tx=12 rx=34\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_ble_command_enable_disable_aliases(void)
{
    enterCli();

    fcConsoleStubClearCapture();
    feedText("ble enable\r\n");
    processAll();
    expectedReset();
    expectedAppend("ble enable\r\n");
    expectedAppend("BLE: advertising enabled\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(1u, s_bleSetAdvertisingCalls);
    TEST_ASSERT_TRUE(s_bleLastAdvertisingEnable);
    TEST_ASSERT_TRUE(s_bleStatus.advertising);

    fcConsoleStubClearCapture();
    feedText("ble on\r\n");
    processAll();
    expectedReset();
    expectedAppend("ble on\r\n");
    expectedAppend("BLE: advertising enabled\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(2u, s_bleSetAdvertisingCalls);
    TEST_ASSERT_TRUE(s_bleLastAdvertisingEnable);

    fcConsoleStubClearCapture();
    feedText("ble disable\r\n");
    processAll();
    expectedReset();
    expectedAppend("ble disable\r\n");
    expectedAppend("BLE: advertising disabled\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(3u, s_bleSetAdvertisingCalls);
    TEST_ASSERT_FALSE(s_bleLastAdvertisingEnable);
    TEST_ASSERT_FALSE(s_bleStatus.advertising);

    fcConsoleStubClearCapture();
    feedText("ble off\r\n");
    processAll();
    expectedReset();
    expectedAppend("ble off\r\n");
    expectedAppend("BLE: advertising disabled\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(4u, s_bleSetAdvertisingCalls);
    TEST_ASSERT_FALSE(s_bleLastAdvertisingEnable);
}

static void test_ble_command_rejects_invalid_argument(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("ble bogus\r\n");
    processAll();

    expectedReset();
    expectedAppend("ble bogus\r\n");
    expectedAppend("Usage: ble [status|enable|on|disable|off]\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(0u, s_bleSetAdvertisingCalls);
}

static void test_ble_command_reports_refused_enable(void)
{
    s_bleSetAdvertisingResult = false;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("ble enable\r\n");
    processAll();

    expectedReset();
    expectedAppend("ble enable\r\n");
    expectedAppend("### ERROR: BLE enable refused\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT(1u, s_bleSetAdvertisingCalls);
    TEST_ASSERT_TRUE(s_bleLastAdvertisingEnable);
}

static void test_resource_lists_pins(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("resource\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource\r\n");
    expectedAppend("IO:\r\n");
    expectedAppend("----------------------\r\n");
    expectedAppend("A00: ADC1 IN\r\n");
    expectedAppend("A01: ADC2 IN\r\n");
    expectedAppend("A02: I2C1 SCL\r\n");
    expectedAppend("A03: I2C1 SDA\r\n");
    expectedAppend("A04: SERIAL3 UART RX\r\n");
    expectedAppend("A05: SERIAL3 UART TX\r\n");
    expectedAppend("A06: SERIAL2 UART TX\r\n");
    expectedAppend("A07: SERIAL2 UART RX\r\n");
    expectedAppend("A08: LED STRIP \r\n");
    expectedAppend("A09: FREE \r\n");
    expectedAppend("A10: FREE \r\n");
    expectedAppend("A11: FREE \r\n");
    expectedAppend("A12: FREE \r\n");
    expectedAppend("A13: FREE \r\n");
    expectedAppend("A14: FREE \r\n");
    expectedAppend("A15: STATUS LED \r\n");
    expectedAppend("A16: SERIAL1 UART TX\r\n");
    expectedAppend("A17: SERIAL1 UART RX\r\n");
    expectedAppend("A18: FREE \r\n");
    expectedAppend("A19: FREE \r\n");
    expectedAppend("A20: FREE \r\n");
    expectedAppend("A21: FREE \r\n");
    expectedAppend("A22: FREE \r\n");
    expectedAppend("A23: FREE \r\n");
    expectedAppend("A24: FREE \r\n");
    expectedAppend("A25: FREE \r\n");
    expectedAppend("A26: FREE \r\n");
    expectedAppend("A27: FREE \r\n");
    expectedAppend("A28: FREE \r\n");
    expectedAppend("A29: FREE \r\n");
    expectedAppend("A30: FREE \r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "S01:"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "UNASSIGNED"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "candidates"));
}

static void test_resource_lp_tx_is_claimed(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("resource 5\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource 5\r\n");
    expectedAppend("A05: SERIAL3 UART TX\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static bool installResourceMixer(uint8_t motorCount, uint8_t servoCount)
{
    motorMixer_t motor = {65536, 0, 0, 0};

    motorProfileReset();
    for (uint8_t i = 0; i < motorCount; ++i) {
        if (!motorMixerSet(i, &motor)) {
            return false;
        }
    }
    for (uint8_t i = 0; i < servoCount; ++i) {
        servoMixer_t rule = {
            i, INPUT_RC_ROLL, 100, 0, -1
        };

        if (!servoMixerSet(i, &rule)) {
            return false;
        }
    }
    loadCustomServoMixer();
    return outputModelBootResolve();
}

typedef struct {
    outputCandidatePlan_t plan;
    uint8_t claims[TARGET_OUTPUT_CANDIDATE_COUNT];
    int32_t params[4];
    serialConfig_t serial;
    uint32_t featureMaskValue;
    int storageWrites;
    size_t storageLength;
} consoleResourceState_t;

static void snapshotConsoleResourceState(consoleResourceState_t *state)
{
    static const char *const paramNames[] = {
        "feature_led_strip", "feature_status_led", "servo_pwm_rate",
        "feature_mask",
    };
    const outputCandidateTable_t *table = outputModelCandidateTable();

    memset(state, 0, sizeof(*state));
    state->plan = *outputModelPlan();
    for (uint8_t i = 0; i < TARGET_OUTPUT_CANDIDATE_COUNT; ++i) {
        int8_t pin = table != NULL && table->descriptors != NULL
                         ? table->descriptors[i].pin
                         : -1;

        state->claims[i] = outputModelCandidatePinClaim(pin);
    }
    for (size_t i = 0; i < sizeof(paramNames) / sizeof(paramNames[0]); ++i) {
        TEST_ASSERT_TRUE_MESSAGE(paramGet(paramNames[i], &state->params[i]),
                                 paramNames[i]);
    }
    state->serial = serialConfig;
    state->featureMaskValue = featureMask();
    state->storageWrites = fakeStorageWriteCount();
    state->storageLength = fakeStorageLength();
}

static void assertConsoleResourceStateUnchanged(
    const consoleResourceState_t *before)
{
    consoleResourceState_t after;

    snapshotConsoleResourceState(&after);
    TEST_ASSERT_EQUAL_MEMORY(&before->plan, &after.plan, sizeof(before->plan));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(before->claims, after.claims,
                                 TARGET_OUTPUT_CANDIDATE_COUNT);
    TEST_ASSERT_EQUAL_INT32_ARRAY(before->params, after.params,
                                  (int)(sizeof(before->params) /
                                        sizeof(before->params[0])));
    TEST_ASSERT_EQUAL_MEMORY(&before->serial, &after.serial,
                             sizeof(before->serial));
    TEST_ASSERT_EQUAL_HEX32(before->featureMaskValue, after.featureMaskValue);
    TEST_ASSERT_EQUAL_INT(before->storageWrites, after.storageWrites);
    TEST_ASSERT_EQUAL_size_t(before->storageLength, after.storageLength);
}

static void test_resource_commands_do_not_mutate_state(void)
{
    static const char *const commands[] = {
        "resource\r\n",
        "resource output\r\n",
        "resource 20\r\n",
        "resource candidates\r\n",
    };
    consoleResourceState_t before;

    enterCli();
    fcConsoleStubClearCapture();
    TEST_ASSERT_TRUE(installResourceMixer(1u, 1u));
    snapshotConsoleResourceState(&before);

    for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); ++i) {
        fcConsoleStubClearCapture();
        feedText(commands[i]);
        processAll();
        assertConsoleResourceStateUnchanged(&before);
    }
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "S01:"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "UNASSIGNED"));
}

static void test_resource_motor_domain(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    TEST_ASSERT_TRUE(installResourceMixer(1u, 0u));
    feedText("resource 20\r\n");
    processAll();

    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "A20: MOTOR1 OUT\r\n"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "A20: SERVO1 OUT\r\n"));
}

static void test_resource_output_candidate_active_map(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    TEST_ASSERT_TRUE(installResourceMixer(1u, 1u));
    feedText("resource output\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource output\r\n");
    expectedAppend("OUT:\r\n"
                   "S1=GPIO20 MOTOR CH0 400Hz\r\n"
                   "S2=GPIO19 SERVO CH1 50Hz\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_resource_uses_allocation_index_for_gapped_outputs(void)
{
    char err[96] = "";

    enterCli();
    TEST_ASSERT_TRUE(portConfigApplyPort(1u, 0u, NULL, err, sizeof(err)));
    TEST_ASSERT_TRUE(portConfigApplyPort(2u, 0u, NULL, err, sizeof(err)));
    fcConsoleStubClearCapture();
    TEST_ASSERT_TRUE(paramSet("feature_led_strip", 1, NULL));
    TEST_ASSERT_TRUE(installResourceMixer(1u, 7u));
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelPlan()->activeCount);
    TEST_ASSERT_EQUAL_UINT8(8u, outputModelPlan()->outputs[5].sourceS);
    TEST_ASSERT_EQUAL_UINT8(5u, outputModelPlan()->outputs[5].hardwareChannel);
    TEST_ASSERT_EQUAL_INT8(4, outputModelPlan()->outputs[5].pin);
    TEST_ASSERT_EQUAL_UINT8(9u, outputModelPlan()->outputs[6].sourceS);
    TEST_ASSERT_EQUAL_UINT8(6u, outputModelPlan()->outputs[6].hardwareChannel);
    TEST_ASSERT_EQUAL_INT8(5, outputModelPlan()->outputs[6].pin);
    TEST_ASSERT_EQUAL_UINT8(10u, outputModelPlan()->outputs[7].sourceS);
    TEST_ASSERT_EQUAL_UINT8(7u, outputModelPlan()->outputs[7].hardwareChannel);
    TEST_ASSERT_EQUAL_INT8(6, outputModelPlan()->outputs[7].pin);

    fcConsoleStubClearCapture();
    feedText("resource 5\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource 5\r\n");
    expectedAppend("A05: SERVO7 OUT\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("resource 4\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource 4\r\n");
    expectedAppend("A04: SERVO6 OUT\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("resource output\r\n");
    processAll();
    expectedReset();
    expectedAppend("resource output\r\n");
    expectedAppend("OUT:\r\n"
                   "S1=GPIO20 MOTOR CH0 400Hz\r\n"
                   "S2=GPIO19 SERVO CH1 50Hz\r\n"
                   "S3=GPIO18 SERVO CH2 50Hz\r\n"
                   "S4=GPIO14 SERVO CH3 50Hz\r\n"
                   "S5=GPIO9 SERVO CH4 50Hz\r\n"
                   "S9=GPIO4 SERVO CH5 50Hz\r\n"
                   "S10=GPIO5 SERVO CH6 50Hz\r\n"
                   "S11=GPIO6 SERVO CH7 50Hz\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_resource_single_pin(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("resource 16\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource 16\r\n");
    expectedAppend("A16: SERIAL1 UART TX\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_resource_invalid_argument(void)
{
    enterCli();

    fcConsoleStubClearCapture();
    feedText("resource nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource nope\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("resource 31\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource 31\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("resource candidates\r\n");
    processAll();

    expectedReset();
    expectedAppend("resource candidates\r\n");
    expectedAppend("### ERROR: resource expects a pin number\r\n");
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
    expectedAppend("uart_rx 0\r\n");
    expectedAppend("uart_dropped 0\r\n");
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

static void test_rx_reports_jetiexbus_provider(void)
{
    rxStubSetState(RX_PROVIDER_JETIEXBUS, 0, 125000, true, 0, 100, 2);
    rxStubSetChannel(0, 1500);
    rxStubSetChannel(1, 1000);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("rx\r\n");
    processAll();

    expectedReset();
    expectedAppend("rx\r\n");
    expectedAppend("provider JETIEXBUS\r\n");
    expectedAppend("uart 0\r\n");
    expectedAppend("baud 125000\r\n");
    expectedAppend("valid 1\r\n");
    expectedAppend("age_ms 100\r\n");
    expectedAppend("link_quality 100\r\n");
    expectedAppend("uart_rx 0\r\n");
    expectedAppend("uart_dropped 0\r\n");
    expectedAppend("channels 2\r\n");
    expectedAppend("ibus_bytes -\r\n");
    expectedAppend("ibus_servo -\r\n");
    expectedAppend("ibus_requests -\r\n");
    expectedAppend("ibus_last_len -\r\n");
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
    expectedAppend("uart_rx 0\r\n");
    expectedAppend("uart_dropped 0\r\n");
    expectedAppend("channels 0\r\n");
    expectedAppend("ibus_bytes -\r\n");
    expectedAppend("ibus_servo -\r\n");
    expectedAppend("ibus_requests -\r\n");
    expectedAppend("ibus_last_len -\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_map_print_parse_round_trip(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("map AETR2134\r\n");
    processAll();

    expectedReset();
    expectedAppend("map AETR2134\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);
    TEST_ASSERT_EQUAL_UINT8(6, rxInputConfig.channelMap[4]);
    TEST_ASSERT_EQUAL_UINT8(5, rxInputConfig.channelMap[5]);
    TEST_ASSERT_EQUAL_UINT8(7, rxInputConfig.channelMap[6]);
    TEST_ASSERT_EQUAL_UINT8(8, rxInputConfig.channelMap[7]);

    fcConsoleStubClearCapture();
    feedText("map\r\n");
    processAll();
    expectedReset();
    expectedAppend("map\r\n");
    expectedAppend("map AETR2134\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "map AETR2134\r\n"));
}


static void test_map_arbitrary_aert_permutations(void)
{
    static const struct {
        const char *text;
        uint8_t map[4];
    } cases[] = {
        { "AETR1234", { 1, 2, 4, 3 } },
        { "ATER1234", { 1, 3, 4, 2 } },
        { "ARTE1234", { 1, 4, 2, 3 } },
        { "TEAR1234", { 3, 2, 4, 1 } },
    };

    enterCli();
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        char line[32];

        snprintf(line, sizeof(line), "map %s\r\n", cases[i].text);
        fcConsoleStubClearCapture();
        feedText(line);
        processAll();

        TEST_ASSERT_EQUAL_UINT8(cases[i].map[0], rxInputConfig.channelMap[0]);
        TEST_ASSERT_EQUAL_UINT8(cases[i].map[1], rxInputConfig.channelMap[1]);
        TEST_ASSERT_EQUAL_UINT8(cases[i].map[2], rxInputConfig.channelMap[2]);
        TEST_ASSERT_EQUAL_UINT8(cases[i].map[3], rxInputConfig.channelMap[3]);

        fcConsoleStubClearCapture();
        feedText("map\r\n");
        processAll();
        TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                    cases[i].text));
    }
}

static void test_map_usage_and_rejects(void)
{
    enterCli();

    fcConsoleStubClearCapture();
    feedText("map\r\n");
    processAll();
    expectedReset();
    expectedAppend("map\r\n");
    expectedAppend("map AETR1234\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("map AETR1234\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);

    fcConsoleStubClearCapture();
    feedText("map AETR1134\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: map expects"));
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[0]);

    fcConsoleStubClearCapture();
    feedText("map AETRX234\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: map expects"));
}

static void test_msp_channel_map_and_cli_map_share_channel_map(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;
    const uint8_t payload[] = {1, 0, 3, 2};
    uint8_t blob[RX_INPUT_CONFIG_BLOB_SIZE];

    memset(&request, 0, sizeof(request));
    request.cmd = MSP_FC_SET_RX_MAP;
    request.dataSize = (uint16_t)sizeof(payload);
    memcpy(request.payload, payload, sizeof(payload));
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);

    enterCli();
    fcConsoleStubClearCapture();
    feedText("map\r\n");
    processAll();
    expectedReset();
    expectedAppend("map\r\n");
    expectedAppend("map EATR1234\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    /* Simulated reboot: re-init the PG block, then load its saved blob. */
    TEST_ASSERT_EQUAL_UINT(RX_INPUT_CONFIG_BLOB_SIZE,
                           rxInputConfigStorageBlob(blob, sizeof(blob)));
    rxInputConfigReset();
    TEST_ASSERT_TRUE(rxInputConfigStorageLoad(blob, sizeof(blob)));

    fcConsoleStubClearCapture();
    feedText("map\r\n");
    processAll();
    expectedReset();
    expectedAppend("map\r\n");
    expectedAppend("map EATR1234\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(2, rxInputConfig.channelMap[0]);
    TEST_ASSERT_EQUAL_UINT8(1, rxInputConfig.channelMap[1]);
    TEST_ASSERT_EQUAL_UINT8(4, rxInputConfig.channelMap[2]);
    TEST_ASSERT_EQUAL_UINT8(3, rxInputConfig.channelMap[3]);
    TEST_ASSERT_EQUAL_UINT8(5, rxInputConfig.channelMap[4]);
    TEST_ASSERT_EQUAL_UINT8(8, rxInputConfig.channelMap[7]);
}

static void test_rxrange_write_print_and_reset(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("rxrange 2 1100 1900\r\n");
    processAll();
    expectedReset();
    expectedAppend("rxrange 2 1100 1900\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT16(1100, rxInputConfig.rxrangeMin[2]);
    TEST_ASSERT_EQUAL_UINT16(1900, rxInputConfig.rxrangeMax[2]);

    fcConsoleStubClearCapture();
    feedText("rxrange\r\n");
    processAll();
    expectedReset();
    expectedAppend("rxrange\r\n");
    expectedAppend("rxrange 2 1100 1900\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("rxrange reset\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT16(1000, rxInputConfig.rxrangeMin[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, rxInputConfig.rxrangeMax[2]);
}

static void test_rxrange_rejects_invalid_entries(void)
{
    static const char *const bad[] = {
        "rxrange 16 1000 2000",
        "rxrange -1 1000 2000",
        "rxrange 0 999 2000",
        "rxrange 0 1000 2001",
        "rxrange 0 1500 1500",
        "rxrange 0 1600 1500",
    };

    enterCli();
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char command[48];

        snprintf(command, sizeof(command), "%s\r\n", bad[i]);
        fcConsoleStubClearCapture();
        feedText(command);
        processAll();
        TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                    "### ERROR: rxrange expects"));
        TEST_ASSERT_EQUAL_UINT16(1000, rxInputConfig.rxrangeMin[0]);
        TEST_ASSERT_EQUAL_UINT16(2000, rxInputConfig.rxrangeMax[0]);
    }
}

static void test_diff_skips_default_map_and_rxrange(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    feedText("diff\r\n");
    processAll();
    processExtra(48);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "# map\r\n"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "# rxrange\r\n"));

    rxInputConfig.channelMap[0] = 2;
    rxInputConfig.channelMap[1] = 1;
    rxInputConfig.rxrangeMin[0] = 1100;
    rxInputConfig.rxrangeMax[0] = 1900;

    fcConsoleStubClearCapture();
    feedText("diff\r\n");
    processAll();
    processExtra(48);
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(), "# map\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "# rxrange\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "rxrange 0 1100 1900\r\n"));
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
     * (tools/reference/inav-7.1.0-rc1/src/main/msp/msp_serial.c:304,412-416). */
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

static void test_msp_oversized_v1_reply_switches_to_v2(void)
{
    /* MSP_LED_STRIP_CONFIG is 128 * 4 = 512 bytes. A v1 length byte would
     * truncate it to 0, so the reply must switch to a '$X>' frame even though
     * the request arrived as '$M<' (iNav msp_serial.c:410-416). */
    static const uint8_t request[] = {
        '$', 'M', '<', 0x00, MSP_FC_LED_STRIP_CONFIG, MSP_FC_LED_STRIP_CONFIG
    };
    const uint8_t *reply;
    int replyLen;
    uint8_t crc = 0;

    feedBytes(request, (int)sizeof(request));
    processAll();

    reply = fcConsoleStubCapture();
    replyLen = fcConsoleStubCaptureLen();
    TEST_ASSERT_EQUAL_INT(3 + 5 + 512 + 1, replyLen);
    TEST_ASSERT_EQUAL_HEX8('$', reply[0]);
    TEST_ASSERT_EQUAL_HEX8('X', reply[1]);
    TEST_ASSERT_EQUAL_HEX8('>', reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(MSP_FC_LED_STRIP_CONFIG, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[5]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[6]);
    TEST_ASSERT_EQUAL_HEX8(0x02, reply[7]);
    crc = mspCrc8DvbS2(crc, &reply[3], 5);
    crc = mspCrc8DvbS2(crc, &reply[8], 512);
    TEST_ASSERT_EQUAL_HEX8(crc, reply[replyLen - 1]);
}

static void test_msp_led_strip_config_ex_reply_crc(void)
{
    /* 128 x 5 = 640 bytes, the largest reply the Configurator reads on the
     * LED page.  Regression: the reply relay packet was sized for inputs, so
     * the frame header written into the overlapping scratch buffer replaced
     * payload bytes 518..525 and the transmitted CRC failed. */
    const uint8_t header[5] = {0x00, 0x48, 0x20, 0x00, 0x00};
    uint8_t request[16];
    const uint8_t *reply;
    int replyLen;
    int pos = 0;
    uint8_t crc = 0;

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
    TEST_ASSERT_EQUAL_INT(3 + 5 + 640 + 1, replyLen);
    TEST_ASSERT_EQUAL_HEX8('$', reply[0]);
    TEST_ASSERT_EQUAL_HEX8('X', reply[1]);
    TEST_ASSERT_EQUAL_HEX8('>', reply[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, reply[3]);
    TEST_ASSERT_EQUAL_HEX8(0x48, reply[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, reply[5]);
    TEST_ASSERT_EQUAL_HEX8(640 & 0xFF, reply[6]);
    TEST_ASSERT_EQUAL_HEX8(640 >> 8, reply[7]);
    for (int i = 512; i < 640; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, reply[8 + i]);
    }
    crc = mspCrc8DvbS2(crc, &reply[3], 5);
    crc = mspCrc8DvbS2(crc, &reply[8], 640);
    TEST_ASSERT_EQUAL_HEX8(crc, reply[replyLen - 1]);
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
    /* Id 0x00F8 is not in the command table. Silence here made the
     * Configurator wait for its reply timeout and retry the request every few
     * seconds. */
    static const uint8_t request[] = {'$', 'M', '<', 0x00, 0xF8, 0xF8};
    static const uint8_t expected[] = {'$', 'M', '!', 0x00, 0xF8, 0xF8};

    feedBytes(request, (int)sizeof(request));
    processAll();

    TEST_ASSERT_EQUAL_INT((int)sizeof(expected), fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, fcConsoleStubCapture(),
                                 sizeof(expected));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
}

static void test_msp_v2_unknown_command_gets_error_frame(void)
{
    /* 0x00F8 is not in the command table; the request was v2, so the error
     * reply must be v2 as well. */
    static const uint8_t expected[] = {
        '$', 'X', '!', 0x00, 0xF8, 0x00, 0x00, 0x00, 0xEC
    };
    const uint8_t header[5] = {0x00, 0xF8, 0x00, 0x00, 0x00};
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
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    expectedAppendParamLine("att_kp", 13107);
    expectedAppendGetRange("-32768.000000", "32767.999985");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_get_name_reports_craft_name(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get name\r\n");
    processAll();

    expectedReset();
    expectedAppend("get name\r\n");
    expectedAppend("name = \r\nMax. length: 16\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_name_stores_and_get_reads_back(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set name=abc\r\n");
    processAll();

    expectedReset();
    expectedAppend("set name=abc\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_STRING("ABC", systemConfig.craftName);

    fcConsoleStubClearCapture();
    feedText("get name\r\n");
    processAll();

    expectedReset();
    expectedAppend("get name\r\n");
    expectedAppend("name = ABC\r\nMax. length: 16\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_name_leading_space_quoted_round_trip(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set name=\" A B\"\r\n");
    processAll();
    expectedReset();
    expectedAppend("set name=\" A B\"\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_STRING(" A B", systemConfig.craftName);

    fcConsoleStubClearCapture();
    feedText("get name\r\n");
    processAll();

    expectedReset();
    expectedAppend("get name\r\n");
    expectedAppend("name = \" A B\"\r\nMax. length: 16\r\n\r\n");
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
    expectedAppendParamLine("align_board_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_mag_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("mc_p_yaw", 85);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_yaw", 45);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_cd_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_p_yaw", 6);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_yaw", 10);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_ff_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendGetRange("0.000000", "2.000000");
    expectedAppendParamLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("nav_fw_yaw_deadband", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("nav_cruise_yaw_rate", 60);
    expectedAppendGetRange("0", "120");
    expectedAppendParamLine("nav_use_fw_yaw_control", 0);
    expectedAppendGetRange("0", "1");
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
    expectedAppendGetValues("CRSF, IBUS, SBUS, JETIEXBUS");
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
    TEST_ASSERT_EQUAL_STRING("JETIEXBUS",
                             paramEnumValueName(providers, 3));
}

static void test_get_all_parameters(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get\r\n");
    processAll();

    expectedReset();
    expectedAppend("get\r\n");
    expectedAppend("name = \r\n");
    expectedAppend("Max. length: 16\r\n");
    expectedAppend("\r\n");
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    expectedAppendParamLine("att_kp", 13107);
    expectedAppendGetRange("-32768.000000", "32767.999985");
    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    expectedAppendParamLine("att_ki", 328);
    expectedAppendGetRange("-32768.000000", "32767.999985");
    expectedAppendParamLine("att_accel_lpf", 7282);
    expectedAppendGetRange("-1.000000", "0.999969");
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendGetRange("-18000", "18000");
    expectedAppendParamLine("serial_port_0_function", 2);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_MASTER, GNSS, ESC_SENSOR, SBUS_OUTPUT, TELEMETRY_IBUS");
    expectedAppendParamLine("serial_port_1_function", 4);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_MASTER, GNSS, ESC_SENSOR, SBUS_OUTPUT, TELEMETRY_IBUS");
    expectedAppendParamLine("serial_port_2_function", 1);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_MASTER, GNSS, ESC_SENSOR, SBUS_OUTPUT, TELEMETRY_IBUS");
    expectedAppendParamLine("serial_port_0_baud", 420000);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serial_port_1_baud", 9600);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serial_port_2_baud", 115200);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("serialrx_provider", 0);
    expectedAppendGetValues("CRSF, IBUS, SBUS, JETIEXBUS");
    expectedAppendParamLine("serialrx_uart", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("feature_led_strip", 1);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("feature_beeper", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("feature_status_led", 1);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("align_board_roll", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_board_pitch", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_board_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_mag", 0);
    expectedAppendGetValues("DEFAULT, CW0, CW90, CW180, CW270, CW0FLIP, CW90FLIP, CW180FLIP, CW270FLIP");
    expectedAppendParamLine("align_mag_roll", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_mag_pitch", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_mag_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("gps_provider", 0);
    expectedAppendGetValues("UBLOX, MSP, FAKE, NMEA");
    expectedAppendParamLine("gps_sbas_mode", 6);
    expectedAppendGetValues("AUTO, EGNOS, WAAS, MSAS, GAGAN, SPAN, NONE");
    expectedAppendParamLine("gps_auto_config", 1);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("gps_auto_baud", 1);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("gps_ublox_use_galileo", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("gps_ublox_use_beidou", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("gps_ublox_use_glonass", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("gps_ublox_nav_hz", 10);
    expectedAppendGetRange("5", "200");
    expectedAppendParamLine("motor_pwm_protocol", 0);
    expectedAppendGetValues("STANDARD, ONESHOT125, MULTISHOT, BRUSHED, DSHOT150, DSHOT300, DSHOT600");
    expectedAppendParamLine("motor_pwm_rate", 16000);
    expectedAppendGetRange("50", "32000");
    expectedAppendParamLine("servo_pwm_rate", 50);
    expectedAppendGetRange("50", "498");
    expectedAppendParamLine("min_command", 1000);
    expectedAppendGetRange("0", "2000");
    expectedAppendParamLine("max_throttle", 1850);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("looptime", 5000);
    expectedAppendGetRange("0", "9000");
    expectedAppendParamLine("tz_offset", 0);
    expectedAppendGetRange("-720", "840");
    expectedAppendParamLine("tz_automatic_dst", 0);
    expectedAppendGetRange("0", "2");
    expectedAppendParamLine("angle_kp", 262144);
    expectedAppendGetRange("0.000000", "32767.999985");
    expectedAppendParamLine("feature_mask", 805375040);
    expectedAppendGetRange("0", "2147483647");
    expectedAppendParamLine("airmode_type", 0);
    expectedAppendGetValues("STICK_CENTER, THROTTLE_THRESHOLD, STICK_CENTER_ONCE");
    expectedAppendParamLine("airmode_throttle_threshold", 1150);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("rx_min_usec", 885);
    expectedAppendGetRange("750", "2250");
    expectedAppendParamLine("servo_autotrim_rotation_limit", 15);
    expectedAppendGetRange("1", "60");
    expectedAppendParamLine("pid_type", 3);
    expectedAppendGetValues("NONE, PID, PIFF, AUTO");
    expectedAppendParamLine("fw_iterm_lock_time_max_ms", 500);
    expectedAppendGetRange("100", "1000");
    expectedAppendParamLine("fw_iterm_lock_rate_threshold", 40);
    expectedAppendGetRange("10", "100");
    expectedAppendParamLine("fw_iterm_lock_engage_threshold", 10);
    expectedAppendGetRange("5", "25");
    expectedAppendParamLine("pid_iterm_limit_percent", 33);
    expectedAppendGetRange("0", "200");
    expectedAppendParamLine("fw_p_level", 20);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_level", 5);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_level", 75);
    expectedAppendGetRange("0", "100");
    expectedAppendParamLine("max_angle_inclination_rll", 450);
    expectedAppendGetRange("100", "900");
    expectedAppendParamLine("max_angle_inclination_pit", 450);
    expectedAppendGetRange("100", "900");
    expectedAppendParamLine("fw_level_pitch_gain", 5);
    expectedAppendGetRange("0", "20");
    expectedAppendParamLine("fw_level_pitch_trim", 0);
    expectedAppendGetRange("-10", "10");
    expectedAppendParamLine("mc_p_pitch", 40);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_pitch", 30);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_pitch", 23);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_cd_pitch", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_p_roll", 40);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_roll", 30);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_roll", 23);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_cd_roll", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_p_yaw", 85);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_yaw", 45);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_cd_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_p_level", 20);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_level", 15);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_level", 75);
    expectedAppendGetRange("0", "100");
    expectedAppendParamLine("fw_p_pitch", 5);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_pitch", 7);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_pitch", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_ff_pitch", 50);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_p_roll", 5);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_roll", 7);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_roll", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_ff_roll", 50);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_p_yaw", 6);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_yaw", 10);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_ff_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_reference_airspeed", 1500);
    expectedAppendGetRange("300", "6000");
    expectedAppendParamLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendGetRange("0.000000", "2.000000");
    expectedAppendParamLine("fw_turn_assist_pitch_gain", 65536);
    expectedAppendGetRange("0.000000", "2.000000");
    expectedAppendParamLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("fw_autotune_min_stick", 50);
    expectedAppendGetRange("0", "100");
    expectedAppendParamLine("fw_autotune_rate_adjustment", 2);
    expectedAppendGetValues("FIXED, LIMIT, AUTO");
    expectedAppendParamLine("fw_autotune_max_rate_deflection", 80);
    expectedAppendGetRange("50", "100");
    expectedAppendParamLine("fw_min_throttle_down_pitch", 0);
    expectedAppendGetRange("0", "450");
    expectedAppendParamLine("fw_loiter_direction", 0);
    expectedAppendGetValues("RIGHT, LEFT, YAW");
    expectedAppendParamLine("nav_fw_auto_climb_rate", 500);
    expectedAppendGetRange("10", "2000");
    expectedAppendParamLine("nav_fw_manual_climb_rate", 300);
    expectedAppendGetRange("10", "2500");
    expectedAppendParamLine("nav_fw_climb_angle", 20);
    expectedAppendGetRange("5", "80");
    expectedAppendParamLine("nav_fw_dive_angle", 15);
    expectedAppendGetRange("5", "80");
    expectedAppendParamLine("nav_fw_alt_control_response", 40);
    expectedAppendGetRange("5", "100");
    expectedAppendParamLine("nav_fw_control_smoothness", 0);
    expectedAppendGetRange("0", "9");
    expectedAppendParamLine("nav_fw_cruise_thr", 1400);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("nav_fw_min_thr", 1200);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("nav_fw_max_thr", 1700);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("nav_fw_pitch2thr", 10);
    expectedAppendGetRange("0", "100");
    expectedAppendParamLine("nav_fw_pitch2thr_smoothing", 6);
    expectedAppendGetRange("0", "9");
    expectedAppendParamLine("nav_fw_pitch2thr_threshold", 50);
    expectedAppendGetRange("0", "900");
    expectedAppendParamLine("nav_fw_allow_manual_thr_increase", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("nav_min_ground_speed", 7);
    expectedAppendGetRange("6", "50");
    expectedAppendParamLine("nav_fw_bank_angle", 35);
    expectedAppendGetRange("5", "80");
    expectedAppendParamLine("nav_fw_pos_z_p", 30);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_z_i", 5);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_z_d", 10);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_z_ff", 10);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_xy_p", 75);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_xy_i", 5);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_xy_d", 8);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_heading_p", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_hdg_p", 30);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_hdg_i", 2);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_hdg_d", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("nav_fw_pos_hdg_pidsum_limit", 350);
    expectedAppendGetRange("100", "1000");
    expectedAppendParamLine("nav_fw_wp_tracking_accuracy", 0);
    expectedAppendGetRange("0", "10");
    expectedAppendParamLine("nav_fw_wp_tracking_max_angle", 60);
    expectedAppendGetRange("30", "80");
    expectedAppendParamLine("nav_fw_wp_turn_smoothing", 0);
    expectedAppendGetValues("OFF, ON, ON-CUT");
    expectedAppendParamLine("nav_fw_soaring_motor_stop", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("nav_fw_soaring_pitch_deadband", 5);
    expectedAppendGetRange("0", "15");
    expectedAppendParamLine("nav_fw_loiter_radius", 7500);
    expectedAppendGetRange("0", "30000");
    expectedAppendParamLine("nav_fw_cruise_speed", 0);
    expectedAppendGetRange("0", "65535");
    expectedAppendParamLine("nav_fw_land_dive_angle", 2);
    expectedAppendGetRange("-20", "20");
    expectedAppendParamLine("nav_fw_land_approach_length", 35000);
    expectedAppendGetRange("100", "100000");
    expectedAppendParamLine("nav_fw_land_final_approach_pitch2throttle_mod", 100);
    expectedAppendGetRange("100", "400");
    expectedAppendParamLine("nav_fw_land_glide_alt", 200);
    expectedAppendGetRange("100", "5000");
    expectedAppendParamLine("nav_fw_land_flare_alt", 150);
    expectedAppendGetRange("0", "10000");
    expectedAppendParamLine("nav_fw_land_glide_pitch", 0);
    expectedAppendGetRange("-15", "45");
    expectedAppendParamLine("nav_fw_land_flare_pitch", 8);
    expectedAppendGetRange("-15", "45");
    expectedAppendParamLine("nav_fw_land_max_tailwind", 140);
    expectedAppendGetRange("0", "3000");
    expectedAppendParamLine("nav_fw_launch_thr", 1700);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("nav_fw_launch_idle_thr", 1000);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("nav_fw_launch_velocity", 300);
    expectedAppendGetRange("100", "10000");
    expectedAppendParamLine("nav_fw_launch_accel", 1863);
    expectedAppendGetRange("1350", "20000");
    expectedAppendParamLine("nav_fw_launch_max_angle", 45);
    expectedAppendGetRange("5", "180");
    expectedAppendParamLine("nav_fw_launch_detect_time", 40);
    expectedAppendGetRange("10", "1000");
    expectedAppendParamLine("nav_fw_launch_idle_motor_delay", 0);
    expectedAppendGetRange("0", "60000");
    expectedAppendParamLine("nav_fw_launch_wiggle_to_wake_idle", 0);
    expectedAppendGetRange("0", "2");
    expectedAppendParamLine("nav_fw_launch_motor_delay", 500);
    expectedAppendGetRange("0", "5000");
    expectedAppendParamLine("nav_fw_launch_spinup_time", 100);
    expectedAppendGetRange("0", "1000");
    expectedAppendParamLine("nav_fw_launch_end_time", 3000);
    expectedAppendGetRange("0", "5000");
    expectedAppendParamLine("nav_fw_launch_min_time", 0);
    expectedAppendGetRange("0", "60000");
    expectedAppendParamLine("nav_fw_launch_timeout", 5000);
    expectedAppendGetRange("0", "60000");
    expectedAppendParamLine("nav_fw_launch_max_altitude", 0);
    expectedAppendGetRange("0", "60000");
    expectedAppendParamLine("nav_fw_launch_climb_angle", 18);
    expectedAppendGetRange("5", "45");
    expectedAppendParamLine("nav_fw_launch_manual_throttle", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("nav_fw_launch_land_abort_deadband", 100);
    expectedAppendGetRange("2", "250");
    expectedAppendParamLine("nav_fw_yaw_deadband", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("nav_land_detect_sensitivity", 5);
    expectedAppendGetRange("1", "15");
    expectedAppendParamLine("nav_landing_bump_detection", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("nav_land_minalt_vspd", 50);
    expectedAppendGetRange("50", "500");
    expectedAppendParamLine("nav_land_maxalt_vspd", 200);
    expectedAppendGetRange("100", "2000");
    expectedAppendParamLine("nav_land_slowdown_minalt", 500);
    expectedAppendGetRange("50", "1000");
    expectedAppendParamLine("nav_land_slowdown_maxalt", 2000);
    expectedAppendGetRange("500", "4000");
    expectedAppendParamLine("nav_emerg_landing_speed", 500);
    expectedAppendGetRange("100", "2000");
    expectedAppendParamLine("nav_auto_disarm_delay", 1000);
    expectedAppendGetRange("100", "10000");
    expectedAppendParamLine("serial_port_3_function", 1);
    expectedAppendGetValues("NONE, MSP, SERIAL_RX, IBUS_MASTER, GNSS, ESC_SENSOR, SBUS_OUTPUT, TELEMETRY_IBUS");
    expectedAppendParamLine("serial_port_3_baud", 115200);
    expectedAppendGetRange("0", "10000000");
    expectedAppendParamLine("nav_rth_altitude", 1000);
    expectedAppendGetRange("0", "65000");
    expectedAppendParamLine("nav_rth_alt_mode", 4);
    expectedAppendGetValues("CURRENT, EXTRA, FIXED, MAX, AT_LEAST");
    expectedAppendParamLine("nav_rth_home_altitude", 0);
    expectedAppendGetRange("0", "65000");
    expectedAppendParamLine("nav_rth_climb_first", 1);
    expectedAppendGetValues("OFF, ON, ON_FW_SPIRAL");
    expectedAppendParamLine("nav_rth_climb_first_stage_mode", 0);
    expectedAppendGetValues("AT_LEAST, EXTRA");
    expectedAppendParamLine("nav_rth_climb_first_stage_altitude", 0);
    expectedAppendGetRange("0", "65000");
    expectedAppendParamLine("nav_rth_allow_landing", 1);
    expectedAppendGetValues("NEVER, ALWAYS, FS_ONLY");
    expectedAppendParamLine("nav_rth_alt_control_override", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("nav_rth_abort_threshold", 50000);
    expectedAppendGetRange("0", "65000");
    expectedAppendParamLine("nav_rth_use_linear_descent", 0);
    expectedAppendGetValues("OFF, ON");
    expectedAppendParamLine("nav_rth_linear_descent_start_distance", 0);
    expectedAppendGetRange("0", "10000");
    expectedAppendParamLine("safehome_max_distance", 20000);
    expectedAppendGetRange("0", "65000");
    expectedAppendCompatGet();
    expectedAppendParamLine("mag_declination", 0);
    expectedAppendGetRange("-18000", "18000");
    expectedAppendParamLine("magzero_x", 0);
    expectedAppendGetRange("-32768", "32767");
    expectedAppendParamLine("magzero_y", 0);
    expectedAppendGetRange("-32768", "32767");
    expectedAppendParamLine("magzero_z", 0);
    expectedAppendGetRange("-32768", "32767");
    expectedAppendParamLine("maggain_x", 1024);
    expectedAppendGetRange("1", "32767");
    expectedAppendParamLine("maggain_y", 1024);
    expectedAppendGetRange("1", "32767");
    expectedAppendParamLine("maggain_z", 1024);
    expectedAppendGetRange("1", "32767");
    expectedAppendParamLine("gps_dyn_model", 3);
    expectedAppendGetValues("PEDESTRIAN, AUTOMOTIVE, AIR_1G, AIR_2G, AIR_4G, SEA, MOWER");
    expectedAppendParamLine("gps_min_sats", 6);
    expectedAppendGetRange("5", "10");
    expectedAppendParamLine("gps_auto_baud_max_supported", 5);
    expectedAppendGetValues("115200, 57600, 38400, 19200, 9600, 230400, 460800, 921600");
    expectedAppendParamLine("failsafe_gps_fix_estimation_delay", 7);
    expectedAppendGetRange("-1", "600");
    expectedAppendParamLine("inav_allow_gps_fix_estimation", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("nav_position_timeout", 5);
    expectedAppendGetRange("0", "10");
    expectedAppendParamLine("servo_lpf_hz", 20);
    expectedAppendGetRange("0", "400");
    expectedAppendParamLine("rangefinder_median_filter", 0);
    expectedAppendGetRange("0", "1");
    expectedAppendParamLine("min_check", 1100);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("max_check", 1900);
    expectedAppendGetRange("1000", "2000");
    expectedAppendParamLine("rx_max_usec", 2115);
    expectedAppendGetRange("750", "2250");
    expectedAppendArmingCalibrationGet();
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

    feedText("set att_ki = 0.020004\r\n");
    processAll();

    expectedReset();
    expectedAppend("set att_ki = 0.020004\r\n");
    expectedAppend("att_ki set to 0.020004");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("att_ki", &value));
    TEST_ASSERT_EQUAL_INT32(1311, value);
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
    expectedAppendParamLine("align_board_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("align_mag_yaw", 0);
    expectedAppendGetRange("-1800", "3600");
    expectedAppendParamLine("mc_p_yaw", 85);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_i_yaw", 45);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("mc_cd_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_p_yaw", 6);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_i_yaw", 10);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_d_yaw", 0);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_ff_yaw", 60);
    expectedAppendGetRange("0", "255");
    expectedAppendParamLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendGetRange("0.000000", "2.000000");
    expectedAppendParamLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("nav_fw_yaw_deadband", 0);
    expectedAppendGetRange("0", "90");
    expectedAppendParamLine("nav_cruise_yaw_rate", 60);
    expectedAppendGetRange("0", "120");
    expectedAppendParamLine("nav_use_fw_yaw_control", 0);
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_servo_protocol_enum(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("set servo_protocol = SBUS\r\n");
    processAll();

    expectedReset();
    expectedAppend("set servo_protocol = SBUS\r\n");
    expectedAppend("servo_protocol set to SBUS");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("servo_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    fcConsoleStubClearCapture();
    feedText("get servo_protocol\r\n");
    processAll();
    expectedReset();
    expectedAppend("get servo_protocol\r\n");
    expectedAppendParamLine("servo_protocol", 1);
    expectedAppendGetValues("PWM, SBUS, SBUS_PWM");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_report_cell_voltage(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("get report_cell_voltage\r\n");
    processAll();
    expectedReset();
    expectedAppend("get report_cell_voltage\r\n");
    expectedAppendParamLine("report_cell_voltage", 0);
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set report_cell_voltage = 1\r\n");
    processAll();
    expectedReset();
    expectedAppend("set report_cell_voltage = 1\r\n");
    expectedAppend("report_cell_voltage set to 1");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    fcConsoleStubClearCapture();
    feedText("set report_cell_voltage = 2\r\n");
    processAll();
    expectedReset();
    expectedAppend("set report_cell_voltage = 2\r\n");
    expectedAppend("### ERROR: Invalid value. ");
    expectedAppend("Allowed range: 0 - 1\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);

    fcConsoleStubClearCapture();
    feedText("set report_cell_voltage = 0\r\n");
    processAll();
    expectedReset();
    expectedAppend("set report_cell_voltage = 0\r\n");
    expectedAppend("report_cell_voltage set to 0");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("report_cell_voltage", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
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
    expectedAppend("serialrx_provider set to IBUS");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
}

static void test_set_serialrx_provider_jetiexbus_name(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set serialrx_provider=JETIEXBUS\r\n");
    processAll();

    expectedReset();
    expectedAppend("set serialrx_provider=JETIEXBUS\r\n");
    expectedAppend("serialrx_provider set to JETIEXBUS");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("serialrx_provider", &value));
    TEST_ASSERT_EQUAL_INT32(3, value);
}

static void test_dump_reports_airmode_enum_name(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set airmode_type = STICK_CENTER_ONCE\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("airmode_type", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "set airmode_type = STICK_CENTER_ONCE\r\n"));
}

static void test_pid_type_cli_round_trip_and_dump(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set pid_type = PIFF\r\n");
    processAll();

    expectedReset();
    expectedAppend("set pid_type = PIFF\r\n");
    expectedAppend("pid_type set to PIFF");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("pid_type", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_EQUAL_UINT8(PID_TYPE_PIFF, pidProfiles[0].pidControllerType);

    fcConsoleStubClearCapture();
    feedText("get pid_type\r\n");
    processAll();

    expectedReset();
    expectedAppend("get pid_type\r\n");
    expectedAppendParamLine("pid_type", 2);
    expectedAppendGetValues("NONE, PID, PIFF, AUTO");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "set pid_type = PIFF\r\n"));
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

static void test_feature_list_names(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature list\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature list\r\n");
    expectedAppend("Available: RX_PPM VBAT GPS TELEMETRY CURRENT_METER "
                   "REVERSIBLE_MOTORS RSSI_ADC LED_STRIP DASHBOARD BLACKBOX "
                   "TRANSPONDER AIRMODE SUPEREXPO_RATES VTX PWM_OUTPUT_ENABLE "
                   "OSD FW_LAUNCH FW_AUTOTRIM STATUS_LED BEEPER\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_feature_prints_enabled_names(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature\r\n");
    expectedAppend("Enabled: VBAT TELEMETRY CURRENT_METER LED_STRIP "
                   "PWM_OUTPUT_ENABLE OSD STATUS_LED\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_feature_toggle_led_strip(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature -LED_STRIP\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature -LED_STRIP\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);

    fcConsoleStubClearCapture();
    feedText("feature\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature\r\n");
    expectedAppend("Enabled: VBAT TELEMETRY CURRENT_METER PWM_OUTPUT_ENABLE "
                   "OSD STATUS_LED\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("feature +LED_STRIP\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature +LED_STRIP\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
}

static void test_feature_prints_empty_enabled_list(void)
{
    enterCli();
    TEST_ASSERT_TRUE(paramSet("feature_mask", 0, NULL));
    TEST_ASSERT_TRUE(paramSet("feature_status_led", 0, NULL));
    fcConsoleStubClearCapture();

    feedText("feature\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature\r\n");
    expectedAppend("Enabled:\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_feature_plus_beeper_keeps_extensions(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature +BEEPER\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature +BEEPER\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_beeper", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
}

static void test_feature_fw_launch_round_trip(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature +FW_LAUNCH\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature +FW_LAUNCH\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_mask", &value));
    TEST_ASSERT_TRUE((value & FEATURE_FW_LAUNCH) != 0);

    fcConsoleStubClearCapture();
    feedText("feature\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature\r\n");
    expectedAppend("Enabled: VBAT TELEMETRY CURRENT_METER LED_STRIP "
                   "PWM_OUTPUT_ENABLE OSD FW_LAUNCH STATUS_LED\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("feature -FW_LAUNCH\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature -FW_LAUNCH\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_mask", &value));
    TEST_ASSERT_TRUE((value & FEATURE_FW_LAUNCH) == 0);
}

static void test_led_color_round_trip(void)
{
    const ledHsv_t *color;
    const ledConfig_t *config;
    ledConfig_t copy;
    const char *capture;
    const char *line;
    char printed[32];
    char command[64];
    size_t length = 0;

    ledConfigInit();
    enterCli();
    fcConsoleStubClearCapture();

    feedText("color 0 0,0,255\r\n");
    processAll();

    expectedReset();
    expectedAppend("color 0 0,0,255\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    color = ledConfigColor(0);
    TEST_ASSERT_NOT_NULL(color);
    TEST_ASSERT_EQUAL_UINT16(0, color->h);
    TEST_ASSERT_EQUAL_UINT8(0, color->s);
    TEST_ASSERT_EQUAL_UINT8(255, color->v);

    fcConsoleStubClearCapture();
    feedText("led 0 0,0::C:0\r\n");
    processAll();

    expectedReset();
    expectedAppend("led 0 0,0::C:0\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    config = ledConfigGet(0);
    TEST_ASSERT_NOT_NULL(config);
    copy = *config;

    fcConsoleStubClearCapture();
    feedText("led 0\r\n");
    processAll();

    expectedReset();
    expectedAppend("led 0\r\n");
    expectedAppend("led 0 0,0::C:0\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    capture = (const char *)fcConsoleStubCapture();
    line = strstr(capture, "led 0 ");
    TEST_ASSERT_NOT_NULL(line);
    line += 6;
    while (line[length] != '\r' && line[length] != '\0' &&
           length + 1u < sizeof(printed)) {
        printed[length] = line[length];
        length++;
    }
    printed[length] = '\0';
    TEST_ASSERT_EQUAL_STRING("0,0::C:0", printed);

    (void)snprintf(command, sizeof(command), "led 1 %s\r\n", printed);
    fcConsoleStubClearCapture();
    feedText(command);
    processAll();

    config = ledConfigGet(1);
    TEST_ASSERT_NOT_NULL(config);
    TEST_ASSERT_EQUAL_MEMORY(&copy, config, sizeof(copy));
}

static void test_feature_unknown_name_changes_nothing(void)
{
    int32_t value = -1;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("feature +NOPE\r\n");
    processAll();

    expectedReset();
    expectedAppend("feature +NOPE\r\n");
    expectedAppend("### ERROR: Invalid name\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_status_led", &value));
    TEST_ASSERT_EQUAL_INT32(1, value);
    TEST_ASSERT_TRUE(paramGet("feature_beeper", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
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
    expectedAppend("name = \r\n");
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    expectedAppendParamLine("att_kp", 13107);
    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    expectedAppendParamLine("att_ki", 328);
    expectedAppendParamLine("att_accel_lpf", 7282);
    expectedAppendParamLine("att_yaw_ref", 0);
    expectedAppendParamLine("serial_port_0_function", 2);
    expectedAppendParamLine("serial_port_1_function", 4);
    expectedAppendParamLine("serial_port_2_function", 1);
    expectedAppendParamLine("serial_port_0_baud", 420000);
    expectedAppendParamLine("serial_port_1_baud", 9600);
    expectedAppendParamLine("serial_port_2_baud", 115200);
    expectedAppendParamLine("serialrx_provider", 0);
    expectedAppendParamLine("serialrx_uart", 0);
    expectedAppendParamLine("feature_led_strip", 1);
    expectedAppendParamLine("feature_beeper", 0);
    expectedAppendParamLine("feature_status_led", 1);
    expectedAppendParamLine("align_board_roll", 0);
    expectedAppendParamLine("align_board_pitch", 0);
    expectedAppendParamLine("align_board_yaw", 0);
    expectedAppendParamLine("align_mag", 0);
    expectedAppendParamLine("align_mag_roll", 0);
    expectedAppendParamLine("align_mag_pitch", 0);
    expectedAppendParamLine("align_mag_yaw", 0);
    expectedAppendParamLine("gps_provider", 0);
    expectedAppendParamLine("gps_sbas_mode", 6);
    expectedAppendParamLine("gps_auto_config", 1);
    expectedAppendParamLine("gps_auto_baud", 1);
    expectedAppendParamLine("gps_ublox_use_galileo", 0);
    expectedAppendParamLine("gps_ublox_use_beidou", 0);
    expectedAppendParamLine("gps_ublox_use_glonass", 0);
    expectedAppendParamLine("gps_ublox_nav_hz", 10);
    expectedAppendParamLine("motor_pwm_protocol", 0);
    expectedAppendParamLine("motor_pwm_rate", 16000);
    expectedAppendParamLine("servo_pwm_rate", 50);
    expectedAppendParamLine("min_command", 1000);
    expectedAppendParamLine("max_throttle", 1850);
    expectedAppendParamLine("looptime", 5000);
    expectedAppendParamLine("tz_offset", 0);
    expectedAppendParamLine("tz_automatic_dst", 0);
    expectedAppendParamLine("angle_kp", 262144);
    expectedAppendParamLine("feature_mask", 805375040);
    expectedAppendParamLine("airmode_type", 0);
    expectedAppendParamLine("airmode_throttle_threshold", 1150);
    expectedAppendParamLine("rx_min_usec", 885);
    expectedAppendParamLine("servo_autotrim_rotation_limit", 15);
    expectedAppendParamLine("pid_type", 3);
    expectedAppendParamLine("fw_iterm_lock_time_max_ms", 500);
    expectedAppendParamLine("fw_iterm_lock_rate_threshold", 40);
    expectedAppendParamLine("fw_iterm_lock_engage_threshold", 10);
    expectedAppendParamLine("pid_iterm_limit_percent", 33);
    expectedAppendParamLine("fw_p_level", 20);
    expectedAppendParamLine("fw_i_level", 5);
    expectedAppendParamLine("fw_d_level", 75);
    expectedAppendParamLine("max_angle_inclination_rll", 450);
    expectedAppendParamLine("max_angle_inclination_pit", 450);
    expectedAppendParamLine("fw_level_pitch_gain", 5);
    expectedAppendParamLine("fw_level_pitch_trim", 0);
    expectedAppendParamLine("mc_p_pitch", 40);
    expectedAppendParamLine("mc_i_pitch", 30);
    expectedAppendParamLine("mc_d_pitch", 23);
    expectedAppendParamLine("mc_cd_pitch", 60);
    expectedAppendParamLine("mc_p_roll", 40);
    expectedAppendParamLine("mc_i_roll", 30);
    expectedAppendParamLine("mc_d_roll", 23);
    expectedAppendParamLine("mc_cd_roll", 60);
    expectedAppendParamLine("mc_p_yaw", 85);
    expectedAppendParamLine("mc_i_yaw", 45);
    expectedAppendParamLine("mc_d_yaw", 0);
    expectedAppendParamLine("mc_cd_yaw", 60);
    expectedAppendParamLine("mc_p_level", 20);
    expectedAppendParamLine("mc_i_level", 15);
    expectedAppendParamLine("mc_d_level", 75);
    expectedAppendParamLine("fw_p_pitch", 5);
    expectedAppendParamLine("fw_i_pitch", 7);
    expectedAppendParamLine("fw_d_pitch", 0);
    expectedAppendParamLine("fw_ff_pitch", 50);
    expectedAppendParamLine("fw_p_roll", 5);
    expectedAppendParamLine("fw_i_roll", 7);
    expectedAppendParamLine("fw_d_roll", 0);
    expectedAppendParamLine("fw_ff_roll", 50);
    expectedAppendParamLine("fw_p_yaw", 6);
    expectedAppendParamLine("fw_i_yaw", 10);
    expectedAppendParamLine("fw_d_yaw", 0);
    expectedAppendParamLine("fw_ff_yaw", 60);
    expectedAppendParamLine("fw_reference_airspeed", 1500);
    expectedAppendParamLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendParamLine("fw_turn_assist_pitch_gain", 65536);
    expectedAppendParamLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendParamLine("fw_autotune_min_stick", 50);
    expectedAppendParamLine("fw_autotune_rate_adjustment", 2);
    expectedAppendParamLine("fw_autotune_max_rate_deflection", 80);
    expectedAppendParamLine("fw_min_throttle_down_pitch", 0);
    expectedAppendParamLine("fw_loiter_direction", 0);
    expectedAppendParamLine("nav_fw_auto_climb_rate", 500);
    expectedAppendParamLine("nav_fw_manual_climb_rate", 300);
    expectedAppendParamLine("nav_fw_climb_angle", 20);
    expectedAppendParamLine("nav_fw_dive_angle", 15);
    expectedAppendParamLine("nav_fw_alt_control_response", 40);
    expectedAppendParamLine("nav_fw_control_smoothness", 0);
    expectedAppendParamLine("nav_fw_cruise_thr", 1400);
    expectedAppendParamLine("nav_fw_min_thr", 1200);
    expectedAppendParamLine("nav_fw_max_thr", 1700);
    expectedAppendParamLine("nav_fw_pitch2thr", 10);
    expectedAppendParamLine("nav_fw_pitch2thr_smoothing", 6);
    expectedAppendParamLine("nav_fw_pitch2thr_threshold", 50);
    expectedAppendParamLine("nav_fw_allow_manual_thr_increase", 0);
    expectedAppendParamLine("nav_min_ground_speed", 7);
    expectedAppendParamLine("nav_fw_bank_angle", 35);
    expectedAppendParamLine("nav_fw_pos_z_p", 30);
    expectedAppendParamLine("nav_fw_pos_z_i", 5);
    expectedAppendParamLine("nav_fw_pos_z_d", 10);
    expectedAppendParamLine("nav_fw_pos_z_ff", 10);
    expectedAppendParamLine("nav_fw_pos_xy_p", 75);
    expectedAppendParamLine("nav_fw_pos_xy_i", 5);
    expectedAppendParamLine("nav_fw_pos_xy_d", 8);
    expectedAppendParamLine("nav_fw_heading_p", 60);
    expectedAppendParamLine("nav_fw_pos_hdg_p", 30);
    expectedAppendParamLine("nav_fw_pos_hdg_i", 2);
    expectedAppendParamLine("nav_fw_pos_hdg_d", 0);
    expectedAppendParamLine("nav_fw_pos_hdg_pidsum_limit", 350);
    expectedAppendParamLine("nav_fw_wp_tracking_accuracy", 0);
    expectedAppendParamLine("nav_fw_wp_tracking_max_angle", 60);
    expectedAppendParamLine("nav_fw_wp_turn_smoothing", 0);
    expectedAppendParamLine("nav_fw_soaring_motor_stop", 0);
    expectedAppendParamLine("nav_fw_soaring_pitch_deadband", 5);
    expectedAppendParamLine("nav_fw_loiter_radius", 7500);
    expectedAppendParamLine("nav_fw_cruise_speed", 0);
    expectedAppendParamLine("nav_fw_land_dive_angle", 2);
    expectedAppendParamLine("nav_fw_land_approach_length", 35000);
    expectedAppendParamLine("nav_fw_land_final_approach_pitch2throttle_mod", 100);
    expectedAppendParamLine("nav_fw_land_glide_alt", 200);
    expectedAppendParamLine("nav_fw_land_flare_alt", 150);
    expectedAppendParamLine("nav_fw_land_glide_pitch", 0);
    expectedAppendParamLine("nav_fw_land_flare_pitch", 8);
    expectedAppendParamLine("nav_fw_land_max_tailwind", 140);
    expectedAppendParamLine("nav_fw_launch_thr", 1700);
    expectedAppendParamLine("nav_fw_launch_idle_thr", 1000);
    expectedAppendParamLine("nav_fw_launch_velocity", 300);
    expectedAppendParamLine("nav_fw_launch_accel", 1863);
    expectedAppendParamLine("nav_fw_launch_max_angle", 45);
    expectedAppendParamLine("nav_fw_launch_detect_time", 40);
    expectedAppendParamLine("nav_fw_launch_idle_motor_delay", 0);
    expectedAppendParamLine("nav_fw_launch_wiggle_to_wake_idle", 0);
    expectedAppendParamLine("nav_fw_launch_motor_delay", 500);
    expectedAppendParamLine("nav_fw_launch_spinup_time", 100);
    expectedAppendParamLine("nav_fw_launch_end_time", 3000);
    expectedAppendParamLine("nav_fw_launch_min_time", 0);
    expectedAppendParamLine("nav_fw_launch_timeout", 5000);
    expectedAppendParamLine("nav_fw_launch_max_altitude", 0);
    expectedAppendParamLine("nav_fw_launch_climb_angle", 18);
    expectedAppendParamLine("nav_fw_launch_manual_throttle", 0);
    expectedAppendParamLine("nav_fw_launch_land_abort_deadband", 100);
    expectedAppendParamLine("nav_fw_yaw_deadband", 0);
    expectedAppendParamLine("nav_land_detect_sensitivity", 5);
    expectedAppendParamLine("nav_landing_bump_detection", 0);
    expectedAppendParamLine("nav_land_minalt_vspd", 50);
    expectedAppendParamLine("nav_land_maxalt_vspd", 200);
    expectedAppendParamLine("nav_land_slowdown_minalt", 500);
    expectedAppendParamLine("nav_land_slowdown_maxalt", 2000);
    expectedAppendParamLine("nav_emerg_landing_speed", 500);
    expectedAppendParamLine("nav_auto_disarm_delay", 1000);
    expectedAppendParamLine("serial_port_3_function", 1);
    expectedAppendParamLine("serial_port_3_baud", 115200);
    expectedAppendParamLine("nav_rth_altitude", 1000);
    expectedAppendParamLine("nav_rth_alt_mode", 4);
    expectedAppendParamLine("nav_rth_home_altitude", 0);
    expectedAppendParamLine("nav_rth_climb_first", 1);
    expectedAppendParamLine("nav_rth_climb_first_stage_mode", 0);
    expectedAppendParamLine("nav_rth_climb_first_stage_altitude", 0);
    expectedAppendParamLine("nav_rth_allow_landing", 1);
    expectedAppendParamLine("nav_rth_alt_control_override", 0);
    expectedAppendParamLine("nav_rth_abort_threshold", 50000);
    expectedAppendParamLine("nav_rth_use_linear_descent", 0);
    expectedAppendParamLine("nav_rth_linear_descent_start_distance", 0);
    expectedAppendParamLine("safehome_max_distance", 20000);
    expectedAppendCompatSet();
    expectedAppendParamLine("mag_declination", 0);
    expectedAppendParamLine("magzero_x", 0);
    expectedAppendParamLine("magzero_y", 0);
    expectedAppendParamLine("magzero_z", 0);
    expectedAppendParamLine("maggain_x", 1024);
    expectedAppendParamLine("maggain_y", 1024);
    expectedAppendParamLine("maggain_z", 1024);
    expectedAppendParamLine("gps_dyn_model", 3);
    expectedAppendParamLine("gps_min_sats", 6);
    expectedAppendParamLine("gps_auto_baud_max_supported", 5);
    expectedAppendParamLine("failsafe_gps_fix_estimation_delay", 7);
    expectedAppendParamLine("inav_allow_gps_fix_estimation", 0);
    expectedAppendParamLine("nav_position_timeout", 5);
    expectedAppendParamLine("servo_lpf_hz", 20);
    expectedAppendParamLine("rangefinder_median_filter", 0);
    expectedAppendParamLine("min_check", 1100);
    expectedAppendParamLine("max_check", 1900);
    expectedAppendParamLine("rx_max_usec", 2115);
    expectedAppendArmingCalibrationLines();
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
    expectedAppend("name = \r\n");
    expectedAppend("att_kp = 0.199997 -32768.000000 32767.999985\r\n");
    expectedAppend("att_ki = 0.005005 -32768.000000 32767.999985\r\n");
    expectedAppend("att_accel_lpf = 0.222229 -1.000000 0.999969\r\n");
    expectedAppend("att_yaw_ref = 0 -18000 18000\r\n");
    expectedAppend("serial_port_0_function = SERIAL_RX\r\n");
    expectedAppend("serial_port_1_function = GNSS\r\n");
    expectedAppend("serial_port_2_function = MSP\r\n");
    expectedAppend("serial_port_0_baud = 420000 0 10000000\r\n");
    expectedAppend("serial_port_1_baud = 9600 0 10000000\r\n");
    expectedAppend("serial_port_2_baud = 115200 0 10000000\r\n");
    expectedAppend("serialrx_provider = CRSF\r\n");
    expectedAppend("serialrx_uart = 0 0 255\r\n");
    expectedAppend("feature_led_strip = 1 0 1\r\n");
    expectedAppend("feature_beeper = 0 0 1\r\n");
    expectedAppend("feature_status_led = 1 0 1\r\n");
    expectedAppend("align_board_roll = 0 -1800 3600\r\n");
    expectedAppend("align_board_pitch = 0 -1800 3600\r\n");
    expectedAppend("align_board_yaw = 0 -1800 3600\r\n");
    expectedAppend("align_mag = DEFAULT\r\n");
    expectedAppend("align_mag_roll = 0 -1800 3600\r\n");
    expectedAppend("align_mag_pitch = 0 -1800 3600\r\n");
    expectedAppend("align_mag_yaw = 0 -1800 3600\r\n");
    expectedAppend("gps_provider = UBLOX\r\n");
    expectedAppend("gps_sbas_mode = NONE\r\n");
    expectedAppend("gps_auto_config = ON\r\n");
    expectedAppend("gps_auto_baud = ON\r\n");
    expectedAppend("gps_ublox_use_galileo = OFF\r\n");
    expectedAppend("gps_ublox_use_beidou = OFF\r\n");
    expectedAppend("gps_ublox_use_glonass = OFF\r\n");
    expectedAppend("gps_ublox_nav_hz = 10 5 200\r\n");
    expectedAppend("motor_pwm_protocol = STANDARD\r\n");
    expectedAppend("motor_pwm_rate = 16000 50 32000\r\n");
    expectedAppend("servo_pwm_rate = 50 50 498\r\n");
    expectedAppend("min_command = 1000 0 2000\r\n");
    expectedAppend("max_throttle = 1850 1000 2000\r\n");
    expectedAppend("looptime = 5000 0 9000\r\n");
    expectedAppend("tz_offset = 0 -720 840\r\n");
    expectedAppend("tz_automatic_dst = 0 0 2\r\n");
    expectedAppend("angle_kp = 4.000000 0.000000 32767.999985\r\n");
    expectedAppend("feature_mask = 805375040 0 2147483647\r\n");
    expectedAppend("airmode_type = STICK_CENTER\r\n");
    expectedAppend("airmode_throttle_threshold = 1150 1000 2000\r\n");
    expectedAppend("rx_min_usec = 885 750 2250\r\n");
    expectedAppend("servo_autotrim_rotation_limit = 15 1 60\r\n");
    expectedAppend("pid_type = AUTO\r\n");
    expectedAppend("fw_iterm_lock_time_max_ms = 500 100 1000\r\n");
    expectedAppend("fw_iterm_lock_rate_threshold = 40 10 100\r\n");
    expectedAppend("fw_iterm_lock_engage_threshold = 10 5 25\r\n");
    expectedAppend("pid_iterm_limit_percent = 33 0 200\r\n");
    expectedAppend("fw_p_level = 20 0 255\r\n");
    expectedAppend("fw_i_level = 5 0 255\r\n");
    expectedAppend("fw_d_level = 75 0 100\r\n");
    expectedAppend("max_angle_inclination_rll = 450 100 900\r\n");
    expectedAppend("max_angle_inclination_pit = 450 100 900\r\n");
    expectedAppend("fw_level_pitch_gain = 5 0 20\r\n");
    expectedAppend("fw_level_pitch_trim = 0 -10 10\r\n");
    expectedAppend("mc_p_pitch = 40 0 255\r\n");
    expectedAppend("mc_i_pitch = 30 0 255\r\n");
    expectedAppend("mc_d_pitch = 23 0 255\r\n");
    expectedAppend("mc_cd_pitch = 60 0 255\r\n");
    expectedAppend("mc_p_roll = 40 0 255\r\n");
    expectedAppend("mc_i_roll = 30 0 255\r\n");
    expectedAppend("mc_d_roll = 23 0 255\r\n");
    expectedAppend("mc_cd_roll = 60 0 255\r\n");
    expectedAppend("mc_p_yaw = 85 0 255\r\n");
    expectedAppend("mc_i_yaw = 45 0 255\r\n");
    expectedAppend("mc_d_yaw = 0 0 255\r\n");
    expectedAppend("mc_cd_yaw = 60 0 255\r\n");
    expectedAppend("mc_p_level = 20 0 255\r\n");
    expectedAppend("mc_i_level = 15 0 255\r\n");
    expectedAppend("mc_d_level = 75 0 100\r\n");
    expectedAppend("fw_p_pitch = 5 0 255\r\n");
    expectedAppend("fw_i_pitch = 7 0 255\r\n");
    expectedAppend("fw_d_pitch = 0 0 255\r\n");
    expectedAppend("fw_ff_pitch = 50 0 255\r\n");
    expectedAppend("fw_p_roll = 5 0 255\r\n");
    expectedAppend("fw_i_roll = 7 0 255\r\n");
    expectedAppend("fw_d_roll = 0 0 255\r\n");
    expectedAppend("fw_ff_roll = 50 0 255\r\n");
    expectedAppend("fw_p_yaw = 6 0 255\r\n");
    expectedAppend("fw_i_yaw = 10 0 255\r\n");
    expectedAppend("fw_d_yaw = 0 0 255\r\n");
    expectedAppend("fw_ff_yaw = 60 0 255\r\n");
    expectedAppend("fw_reference_airspeed = 1500 300 6000\r\n");
    expectedAppend("fw_turn_assist_yaw_gain = 1.000000 0.000000 2.000000\r\n");
    expectedAppend("fw_turn_assist_pitch_gain = 1.000000 0.000000 2.000000\r\n");
    expectedAppend("fw_yaw_iterm_freeze_bank_angle = 0 0 90\r\n");
    expectedAppend("fw_autotune_min_stick = 50 0 100\r\n");
    expectedAppend("fw_autotune_rate_adjustment = AUTO\r\n");
    expectedAppend("fw_autotune_max_rate_deflection = 80 50 100\r\n");
    expectedAppend("fw_min_throttle_down_pitch = 0 0 450\r\n");
    expectedAppend("fw_loiter_direction = RIGHT\r\n");
    expectedAppend("nav_fw_auto_climb_rate = 500 10 2000\r\n");
    expectedAppend("nav_fw_manual_climb_rate = 300 10 2500\r\n");
    expectedAppend("nav_fw_climb_angle = 20 5 80\r\n");
    expectedAppend("nav_fw_dive_angle = 15 5 80\r\n");
    expectedAppend("nav_fw_alt_control_response = 40 5 100\r\n");
    expectedAppend("nav_fw_control_smoothness = 0 0 9\r\n");
    expectedAppend("nav_fw_cruise_thr = 1400 1000 2000\r\n");
    expectedAppend("nav_fw_min_thr = 1200 1000 2000\r\n");
    expectedAppend("nav_fw_max_thr = 1700 1000 2000\r\n");
    expectedAppend("nav_fw_pitch2thr = 10 0 100\r\n");
    expectedAppend("nav_fw_pitch2thr_smoothing = 6 0 9\r\n");
    expectedAppend("nav_fw_pitch2thr_threshold = 50 0 900\r\n");
    expectedAppend("nav_fw_allow_manual_thr_increase = OFF\r\n");
    expectedAppend("nav_min_ground_speed = 7 6 50\r\n");
    expectedAppend("nav_fw_bank_angle = 35 5 80\r\n");
    expectedAppend("nav_fw_pos_z_p = 30 0 255\r\n");
    expectedAppend("nav_fw_pos_z_i = 5 0 255\r\n");
    expectedAppend("nav_fw_pos_z_d = 10 0 255\r\n");
    expectedAppend("nav_fw_pos_z_ff = 10 0 255\r\n");
    expectedAppend("nav_fw_pos_xy_p = 75 0 255\r\n");
    expectedAppend("nav_fw_pos_xy_i = 5 0 255\r\n");
    expectedAppend("nav_fw_pos_xy_d = 8 0 255\r\n");
    expectedAppend("nav_fw_heading_p = 60 0 255\r\n");
    expectedAppend("nav_fw_pos_hdg_p = 30 0 255\r\n");
    expectedAppend("nav_fw_pos_hdg_i = 2 0 255\r\n");
    expectedAppend("nav_fw_pos_hdg_d = 0 0 255\r\n");
    expectedAppend("nav_fw_pos_hdg_pidsum_limit = 350 100 1000\r\n");
    expectedAppend("nav_fw_wp_tracking_accuracy = 0 0 10\r\n");
    expectedAppend("nav_fw_wp_tracking_max_angle = 60 30 80\r\n");
    expectedAppend("nav_fw_wp_turn_smoothing = OFF\r\n");
    expectedAppend("nav_fw_soaring_motor_stop = OFF\r\n");
    expectedAppend("nav_fw_soaring_pitch_deadband = 5 0 15\r\n");
    expectedAppend("nav_fw_loiter_radius = 7500 0 30000\r\n");
    expectedAppend("nav_fw_cruise_speed = 0 0 65535\r\n");
    expectedAppend("nav_fw_land_dive_angle = 2 -20 20\r\n");
    expectedAppend("nav_fw_land_approach_length = 35000 100 100000\r\n");
    expectedAppend("nav_fw_land_final_approach_pitch2throttle_mod = 100 100 400\r\n");
    expectedAppend("nav_fw_land_glide_alt = 200 100 5000\r\n");
    expectedAppend("nav_fw_land_flare_alt = 150 0 10000\r\n");
    expectedAppend("nav_fw_land_glide_pitch = 0 -15 45\r\n");
    expectedAppend("nav_fw_land_flare_pitch = 8 -15 45\r\n");
    expectedAppend("nav_fw_land_max_tailwind = 140 0 3000\r\n");
    expectedAppend("nav_fw_launch_thr = 1700 1000 2000\r\n");
    expectedAppend("nav_fw_launch_idle_thr = 1000 1000 2000\r\n");
    expectedAppend("nav_fw_launch_velocity = 300 100 10000\r\n");
    expectedAppend("nav_fw_launch_accel = 1863 1350 20000\r\n");
    expectedAppend("nav_fw_launch_max_angle = 45 5 180\r\n");
    expectedAppend("nav_fw_launch_detect_time = 40 10 1000\r\n");
    expectedAppend("nav_fw_launch_idle_motor_delay = 0 0 60000\r\n");
    expectedAppend("nav_fw_launch_wiggle_to_wake_idle = 0 0 2\r\n");
    expectedAppend("nav_fw_launch_motor_delay = 500 0 5000\r\n");
    expectedAppend("nav_fw_launch_spinup_time = 100 0 1000\r\n");
    expectedAppend("nav_fw_launch_end_time = 3000 0 5000\r\n");
    expectedAppend("nav_fw_launch_min_time = 0 0 60000\r\n");
    expectedAppend("nav_fw_launch_timeout = 5000 0 60000\r\n");
    expectedAppend("nav_fw_launch_max_altitude = 0 0 60000\r\n");
    expectedAppend("nav_fw_launch_climb_angle = 18 5 45\r\n");
    expectedAppend("nav_fw_launch_manual_throttle = 0 0 1\r\n");
    expectedAppend("nav_fw_launch_land_abort_deadband = 100 2 250\r\n");
    expectedAppend("nav_fw_yaw_deadband = 0 0 90\r\n");
    expectedAppend("nav_land_detect_sensitivity = 5 1 15\r\n");
    expectedAppend("nav_landing_bump_detection = 0 0 1\r\n");
    expectedAppend("nav_land_minalt_vspd = 50 50 500\r\n");
    expectedAppend("nav_land_maxalt_vspd = 200 100 2000\r\n");
    expectedAppend("nav_land_slowdown_minalt = 500 50 1000\r\n");
    expectedAppend("nav_land_slowdown_maxalt = 2000 500 4000\r\n");
    expectedAppend("nav_emerg_landing_speed = 500 100 2000\r\n");
    expectedAppend("nav_auto_disarm_delay = 1000 100 10000\r\n");
    expectedAppend("serial_port_3_function = MSP\r\n");
    expectedAppend("serial_port_3_baud = 115200 0 10000000\r\n");
    expectedAppend("nav_rth_altitude = 1000 0 65000\r\n");
    expectedAppend("nav_rth_alt_mode = AT_LEAST\r\n");
    expectedAppend("nav_rth_home_altitude = 0 0 65000\r\n");
    expectedAppend("nav_rth_climb_first = ON\r\n");
    expectedAppend("nav_rth_climb_first_stage_mode = AT_LEAST\r\n");
    expectedAppend("nav_rth_climb_first_stage_altitude = 0 0 65000\r\n");
    expectedAppend("nav_rth_allow_landing = ALWAYS\r\n");
    expectedAppend("nav_rth_alt_control_override = OFF\r\n");
    expectedAppend("nav_rth_abort_threshold = 50000 0 65000\r\n");
    expectedAppend("nav_rth_use_linear_descent = OFF\r\n");
    expectedAppend("nav_rth_linear_descent_start_distance = 0 0 10000\r\n");
    expectedAppend("safehome_max_distance = 20000 0 65000\r\n");
    expectedAppendCompatSetStar();
    expectedAppend("mag_declination = 0 -18000 18000\r\n");
    expectedAppend("magzero_x = 0 -32768 32767\r\n");
    expectedAppend("magzero_y = 0 -32768 32767\r\n");
    expectedAppend("magzero_z = 0 -32768 32767\r\n");
    expectedAppend("maggain_x = 1024 1 32767\r\n");
    expectedAppend("maggain_y = 1024 1 32767\r\n");
    expectedAppend("maggain_z = 1024 1 32767\r\n");
    expectedAppend("gps_dyn_model = AIR_2G\r\n");
    expectedAppend("gps_min_sats = 6 5 10\r\n");
    expectedAppend("gps_auto_baud_max_supported = 230400\r\n");
    expectedAppend("failsafe_gps_fix_estimation_delay = 7 -1 600\r\n");
    expectedAppend("inav_allow_gps_fix_estimation = 0 0 1\r\n");
    expectedAppend("nav_position_timeout = 5 0 10\r\n");
    expectedAppend("servo_lpf_hz = 20 0 400\r\n");
    expectedAppend("rangefinder_median_filter = 0 0 1\r\n");
    expectedAppend("min_check = 1100 1000 2000\r\n");
    expectedAppend("max_check = 1900 1000 2000\r\n");
    expectedAppend("rx_max_usec = 2115 750 2250\r\n");
    expectedAppendArmingCalibrationStar();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_smix_writes_and_lists_effective_rules(void)
{
    servoMixer_t zeroed = { 0, 0, 0, 0, -1 };
    servoMixer_t rule;

    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &zeroed));
    }

    enterCli();
    fcConsoleStubClearCapture();

    expectedReset();
    feedText("smix 0 1 4 50 0 -1\r\n");
    processAll();
    expectedAppend("smix 0 1 4 50 0 -1\r\n");
    expectedAppend(s_prompt);

    feedText("smix 1 2 7 120 3 5\r\n");
    processAll();
    expectedAppend("smix 1 2 7 120 3 5\r\n");
    expectedAppend(s_prompt);

    feedText("smix\r\n");
    processAll();
    expectedAppend("smix\r\n");
    expectedAppend("smix 0 1 4 50 0 -1\r\n");
    expectedAppend("smix 1 2 7 120 3 5\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(1, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(4, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(50, rule.rate);
    TEST_ASSERT_EQUAL_UINT8(0, rule.speed);
    TEST_ASSERT_EQUAL_INT8(-1, rule.conditionId);
    TEST_ASSERT_EQUAL_UINT8(2, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
}

static void test_smix_rejects_invalid_rules(void)
{
    static const char *const smixError =
        "### ERROR: smix expects <rule 0..31> <servo 0..15> <source 0..38> "
        "<rate -1000..1000> <speed 0..255> <condition -1..63>\r\n";
    static const char *const inputs[] = {
        "smix 32 0 0 0 0 -1\r\n",
        "smix 0 16 0 0 0 -1\r\n",
        "smix 0 0 39 0 0 -1\r\n",
        "smix 0 0 0 0 0 64\r\n",
        "smix 0 0 0 0 0 -2\r\n",
        "smix 0 0 0 1001 0 -1\r\n",
    };
    servoMixer_t zeroed = { 0, 0, 0, 0, -1 };

    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        TEST_ASSERT_TRUE(servoMixerSet(i, &zeroed));
    }

    enterCli();
    fcConsoleStubClearCapture();

    expectedReset();
    for (size_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++) {
        feedText(inputs[i]);
        processAll();
        expectedAppend(inputs[i]);
        expectedAppend(smixError);
        expectedAppend(s_prompt);
    }
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
}

static void test_smix_reset_clears_rules(void)
{
    servoMixer_t rule = { 1, INPUT_RC_ROLL, 50, 0, -1 };

    TEST_ASSERT_TRUE(servoMixerSet(0, &rule));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("smix reset\r\n");
    processAll();

    expectedReset();
    expectedAppend("smix reset\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());
}

static void test_servo_lists_sixteen_slots(void)
{
    char line[64];

    enterCli();
    fcConsoleStubClearCapture();

    feedText("servo\r\n");
    processAll();

    expectedReset();
    expectedAppend("servo\r\n");
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        snprintf(line, sizeof(line), "servo %u %d %d %d %d\r\n",
                 (unsigned)i, (int)servoParams[i].min,
                 (int)servoParams[i].max, (int)servoParams[i].middle,
                 (int)servoParams[i].rate);
        expectedAppend(line);
    }
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_servo_writes_slot_and_reset_restores_defaults(void)
{
    servoParam_t defaults[MAX_SUPPORTED_SERVOS];

    memcpy(defaults, servoParams, sizeof(defaults));

    enterCli();
    fcConsoleStubClearCapture();

    feedText("servo 1 1200 1800 1400 90\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT16(1200, servoParams[1].min);
    TEST_ASSERT_EQUAL_INT16(1800, servoParams[1].max);
    TEST_ASSERT_EQUAL_INT16(1400, servoParams[1].middle);
    TEST_ASSERT_EQUAL_INT8(90, servoParams[1].rate);

    fcConsoleStubClearCapture();
    feedText("servo reset\r\n");
    processAll();

    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        TEST_ASSERT_EQUAL_INT16(defaults[i].min, servoParams[i].min);
        TEST_ASSERT_EQUAL_INT16(defaults[i].max, servoParams[i].max);
        TEST_ASSERT_EQUAL_INT16(defaults[i].middle, servoParams[i].middle);
        TEST_ASSERT_EQUAL_INT8(defaults[i].rate, servoParams[i].rate);
    }
}

static void test_servo_rejects_invalid_slots(void)
{
    static const char *const servoError =
        "### ERROR: servo expects <index 0..15> <min> <max> <middle> "
        "<rate -125..125>\r\n";
    static const char *const inputs[] = {
        "servo 16 1000 2000 1500 100\r\n",
        "servo 0 400 2000 1500 100\r\n",
        "servo 0 1000 2600 1500 100\r\n",
        "servo 0 1600 2000 1500 100\r\n",
        "servo 0 1000 2000 2100 100\r\n",
        "servo 0 1000 2000 1500 126\r\n",
        "servo 0 1000 2000 1500 -126\r\n",
    };

    enterCli();
    fcConsoleStubClearCapture();

    expectedReset();
    for (size_t i = 0; i < sizeof(inputs) / sizeof(inputs[0]); i++) {
        feedText(inputs[i]);
        processAll();
        expectedAppend(inputs[i]);
        expectedAppend(servoError);
        expectedAppend(s_prompt);
    }
    assertExpected();
}

static void test_logic_gvar_adjrange_commands(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("logic 3 1 2 7 1 4 0 9 1\r\n");
    feedText("gvar 0 2000\r\n");
    feedText("adjrange 5 1300 1700 2 18 3\r\n");
    processAll();

    fcConsoleStubClearCapture();
    feedText("logic\r\n");
    processAll();
    expectedReset();
    expectedAppend("logic\r\n");
    expectedAppend("logic 3 1 2 7 1 4 0 9 1\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("gvar\r\n");
    processAll();
    expectedReset();
    expectedAppend("gvar\r\n");
    for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
        char line[48];

        snprintf(line, sizeof(line), "gvar %u %ld\r\n", (unsigned)i,
                 i == 0 ? 1000L
                        : (long)mspLegacyConfig()->globalVariables[i]);
        expectedAppend(line);
    }
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("adjrange\r\n");
    processAll();
    expectedReset();
    expectedAppend("adjrange\r\n");
    expectedAppend("adjrange 5 1300 1700 2 18 3\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("logic 3 1 2 25 0 0 0 0 0\r\n");
    processAll();
    expectedReset();
    expectedAppend("logic 3 1 2 25 0 0 0 0 0\r\n");
    expectedAppend("### ERROR: logic expects <rule 0..63> <enabled 0|1> "
                   "<activator -1..63> <operation> <aType 0..5> <aValue> "
                   "<bType 0..5> <bValue> <flags 0..255>\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_dump_round_trip_restores_blocks(void)
{
    static char captured[131072];
    servoParam_t servoBefore;
    servoMixer_t rule;
    modeActivationCondition_t condition;
    serialConfig_t serial;
    boxId_e box;
    int capturedLen;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("smix 0 1 4 50 0 -1\r\n");
    feedText("smix 1 2 7 120 3 5\r\n");
    feedText("servo 1 1200 1800 1400 90\r\n");
    feedText("aux 1 12 2 1000 1200\r\n");
    feedText("serial 1 0x1 115200 0 0 0\r\n");
    feedText("logic 2 1 0 7 5 3 0 42 1\r\n");
    feedText("gvar 3 -250\r\n");
    feedText("adjrange 4 1300 1700 2 18 3\r\n");
    feedText("profile 1\r\n");
    feedText("rateprofile 2\r\n");
    processAll();

    servoBefore = servoParams[1];

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();

    capturedLen = fcConsoleStubCaptureLen();
    TEST_ASSERT_GREATER_THAN(0, capturedLen);
    TEST_ASSERT_LESS_THAN_INT((int)sizeof(captured), capturedLen);
    memcpy(captured, fcConsoleStubCapture(), (size_t)capturedLen);
    captured[capturedLen] = '\0';

    {
        servoMixer_t zeroed = { 0, 0, 0, 0, -1 };

        for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
            TEST_ASSERT_TRUE(servoMixerSet(i, &zeroed));
        }
        servoParamsReset();
        rcModesResetConditions();
        portConfigInit();
        logicConditionsInit();
        for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; i++) {
            mspLegacyConfig()->globalVariables[i] = 0;
        }
        for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; i++) {
            memset(&adjustmentRanges[i], 0, sizeof(adjustmentRanges[i]));
        }
        setConfigProfile(0);
        setControlRateProfile(0);
    }
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    fcConsoleStubClearCapture();
    {
        const char *p = captured;

        while (*p != '\0') {
            const char *eol = strchr(p, '\n');
            const char *start = p;
            char line[128];
            size_t len;

            if (eol == NULL) {
                break;
            }
            len = (size_t)(eol - start);
            if (len > 0 && start[len - 1] == '\r') {
                len--;
            }
            p = eol + 1;
            if (len >= sizeof(line)) {
                continue;
            }
            memcpy(line, start, len);
            line[len] = '\0';
            if (strncmp(line, "serial ", 7) != 0 &&
                strncmp(line, "aux ", 4) != 0 &&
                strncmp(line, "smix ", 5) != 0 &&
                strncmp(line, "servo ", 6) != 0 &&
                strncmp(line, "logic ", 6) != 0 &&
                strncmp(line, "gvar ", 5) != 0 &&
                strncmp(line, "adjrange ", 9) != 0 &&
                strncmp(line, "control_profile ", 16) != 0 &&
                strncmp(line, "rateprofile ", 12) != 0 &&
                strncmp(line, "mixer_profile ", 14) != 0) {
                continue;
            }
            feedText(line);
            feedText("\r\n");
            processAll();
        }
    }
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));

    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(1, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(4, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(50, rule.rate);
    TEST_ASSERT_EQUAL_INT8(-1, rule.conditionId);
    TEST_ASSERT_TRUE(servoMixerGet(1, &rule));
    TEST_ASSERT_EQUAL_UINT8(2, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(7, rule.inputSource);
    TEST_ASSERT_EQUAL_INT16(120, rule.rate);
    TEST_ASSERT_EQUAL_UINT8(3, rule.speed);
    TEST_ASSERT_EQUAL_INT8(5, rule.conditionId);

    TEST_ASSERT_EQUAL_INT16(servoBefore.min, servoParams[1].min);
    TEST_ASSERT_EQUAL_INT16(servoBefore.max, servoParams[1].max);
    TEST_ASSERT_EQUAL_INT16(servoBefore.middle, servoParams[1].middle);
    TEST_ASSERT_EQUAL_INT8(servoBefore.rate, servoParams[1].rate);

    TEST_ASSERT_TRUE(rcModesGetCondition(1, &condition));
    TEST_ASSERT_TRUE(rcModesBoxFromPermanentId(12, &box));
    TEST_ASSERT_EQUAL_INT((int)box, (int)condition.modeId);
    TEST_ASSERT_EQUAL_UINT8(2, condition.auxChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(4, condition.range.startStep);
    TEST_ASSERT_EQUAL_UINT8(12, condition.range.endStep);

    TEST_ASSERT_TRUE(portConfigGetSerialConfig(&serial));
    TEST_ASSERT_EQUAL_UINT32(SERIAL_FUNCTION_MSP,
                             serial.portConfigs[2].functionMask);
    TEST_ASSERT_EQUAL_UINT8(serialBaudIndex(115200),
                            serial.portConfigs[2]
                                .baudIndex[SERIAL_BAUD_SLOT_MSP]);

    {
        logicCondition_t logic;

        TEST_ASSERT_TRUE(logicConditionsGet(2, &logic));
        TEST_ASSERT_EQUAL_UINT8(1, logic.enabled);
        TEST_ASSERT_EQUAL_INT8(0, logic.activatorId);
        TEST_ASSERT_EQUAL_UINT8(7, logic.operation);
        TEST_ASSERT_EQUAL_UINT8(5, logic.operandA.type);
        TEST_ASSERT_EQUAL_INT32(3, logic.operandA.value);
        TEST_ASSERT_EQUAL_UINT8(0, logic.operandB.type);
        TEST_ASSERT_EQUAL_INT32(42, logic.operandB.value);
        TEST_ASSERT_EQUAL_UINT8(1, logic.flags);
    }
    TEST_ASSERT_EQUAL_INT32(-250, mspLegacyConfig()->globalVariables[3]);

    TEST_ASSERT_EQUAL_UINT8(2, adjustmentRanges[4].adjustmentConfigIndex);
    TEST_ASSERT_EQUAL_UINT8(16, adjustmentRanges[4].range_startStep);
    TEST_ASSERT_EQUAL_UINT8(32, adjustmentRanges[4].range_endStep);
    TEST_ASSERT_EQUAL_UINT8(18, adjustmentRanges[4].adjustmentFunction);
    TEST_ASSERT_EQUAL_UINT8(3, adjustmentRanges[4].auxSwitchChannelIndex);
    TEST_ASSERT_EQUAL_UINT8(0, adjustmentRanges[4].auxChannelIndex);

    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_profile_index);
    TEST_ASSERT_EQUAL_UINT8(2, controlRateProfileIndex());
}

static void test_dump_master_skeleton(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump\r\n");
    processUntilDumpComplete();

    expectedReset();
    expectedAppend("dump\r\n");
    expectedAppendDumpHeader();
    expectedAppend("set name = \r\n");
    expectedAppendDumpBlocks();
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
    processUntilDumpComplete();

    expectedReset();
    expectedAppend("dump showdefaults\r\n");
    expectedAppendDumpHeader();
    expectedAppend("set name = \r\n");
    expectedAppendDumpBlocks();
    /* iNav 8.0 settings.yaml ahrs_dcm_kp 2000 / imu.c 10000 */
    expectedAppendSetLine("att_kp", 13107);
    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    expectedAppendSetLine("att_ki", 328);
    expectedAppendSetLine("att_accel_lpf", 7282);
    expectedAppendDefaultSetLine("att_yaw_ref", 0);
    expectedAppendSetLine("att_yaw_ref", 1234);
    expectedAppendSetLine("serialrx_provider", 0);
    expectedAppendSetLine("serialrx_uart", 0);
    expectedAppendSetLine("feature_led_strip", 1);
    expectedAppendSetLine("feature_beeper", 0);
    expectedAppendSetLine("feature_status_led", 1);
    expectedAppendSetLine("align_board_roll", 0);
    expectedAppendSetLine("align_board_pitch", 0);
    expectedAppendSetLine("align_board_yaw", 0);
    expectedAppendSetLine("align_mag", 0);
    expectedAppendSetLine("align_mag_roll", 0);
    expectedAppendSetLine("align_mag_pitch", 0);
    expectedAppendSetLine("align_mag_yaw", 0);
    expectedAppendSetLine("gps_provider", 0);
    expectedAppendSetLine("gps_sbas_mode", 6);
    expectedAppendSetLine("gps_auto_config", 1);
    expectedAppendSetLine("gps_auto_baud", 1);
    expectedAppendSetLine("gps_ublox_use_galileo", 0);
    expectedAppendSetLine("gps_ublox_use_beidou", 0);
    expectedAppendSetLine("gps_ublox_use_glonass", 0);
    expectedAppendSetLine("gps_ublox_nav_hz", 10);
    expectedAppendSetLine("motor_pwm_protocol", 0);
    expectedAppendSetLine("motor_pwm_rate", 16000);
    expectedAppendSetLine("servo_pwm_rate", 50);
    expectedAppendSetLine("min_command", 1000);
    expectedAppendSetLine("max_throttle", 1850);
    expectedAppendSetLine("looptime", 5000);
    expectedAppendSetLine("tz_offset", 0);
    expectedAppendSetLine("tz_automatic_dst", 0);
    expectedAppendSetLine("angle_kp", 262144);
    expectedAppendSetLine("feature_mask", 805375040);
    expectedAppendSetLine("airmode_type", 0);
    expectedAppendSetLine("airmode_throttle_threshold", 1150);
    expectedAppendSetLine("rx_min_usec", 885);
    expectedAppendSetLine("servo_autotrim_rotation_limit", 15);
    expectedAppendSetLine("pid_type", 3);
    expectedAppendSetLine("fw_iterm_lock_time_max_ms", 500);
    expectedAppendSetLine("fw_iterm_lock_rate_threshold", 40);
    expectedAppendSetLine("fw_iterm_lock_engage_threshold", 10);
    expectedAppendSetLine("pid_iterm_limit_percent", 33);
    expectedAppendSetLine("fw_p_level", 20);
    expectedAppendSetLine("fw_i_level", 5);
    expectedAppendSetLine("fw_d_level", 75);
    expectedAppendSetLine("max_angle_inclination_rll", 450);
    expectedAppendSetLine("max_angle_inclination_pit", 450);
    expectedAppendSetLine("fw_level_pitch_gain", 5);
    expectedAppendSetLine("fw_level_pitch_trim", 0);
    expectedAppendSetLine("mc_p_pitch", 40);
    expectedAppendSetLine("mc_i_pitch", 30);
    expectedAppendSetLine("mc_d_pitch", 23);
    expectedAppendSetLine("mc_cd_pitch", 60);
    expectedAppendSetLine("mc_p_roll", 40);
    expectedAppendSetLine("mc_i_roll", 30);
    expectedAppendSetLine("mc_d_roll", 23);
    expectedAppendSetLine("mc_cd_roll", 60);
    expectedAppendSetLine("mc_p_yaw", 85);
    expectedAppendSetLine("mc_i_yaw", 45);
    expectedAppendSetLine("mc_d_yaw", 0);
    expectedAppendSetLine("mc_cd_yaw", 60);
    expectedAppendSetLine("mc_p_level", 20);
    expectedAppendSetLine("mc_i_level", 15);
    expectedAppendSetLine("mc_d_level", 75);
    expectedAppendSetLine("fw_p_pitch", 5);
    expectedAppendSetLine("fw_i_pitch", 7);
    expectedAppendSetLine("fw_d_pitch", 0);
    expectedAppendSetLine("fw_ff_pitch", 50);
    expectedAppendSetLine("fw_p_roll", 5);
    expectedAppendSetLine("fw_i_roll", 7);
    expectedAppendSetLine("fw_d_roll", 0);
    expectedAppendSetLine("fw_ff_roll", 50);
    expectedAppendSetLine("fw_p_yaw", 6);
    expectedAppendSetLine("fw_i_yaw", 10);
    expectedAppendSetLine("fw_d_yaw", 0);
    expectedAppendSetLine("fw_ff_yaw", 60);
    expectedAppendSetLine("fw_reference_airspeed", 1500);
    expectedAppendSetLine("fw_turn_assist_yaw_gain", 65536);
    expectedAppendSetLine("fw_turn_assist_pitch_gain", 65536);
    expectedAppendSetLine("fw_yaw_iterm_freeze_bank_angle", 0);
    expectedAppendSetLine("fw_autotune_min_stick", 50);
    expectedAppendSetLine("fw_autotune_rate_adjustment", 2);
    expectedAppendSetLine("fw_autotune_max_rate_deflection", 80);
    expectedAppendSetLine("fw_min_throttle_down_pitch", 0);
    expectedAppendSetLine("fw_loiter_direction", 0);
    expectedAppendSetLine("nav_fw_auto_climb_rate", 500);
    expectedAppendSetLine("nav_fw_manual_climb_rate", 300);
    expectedAppendSetLine("nav_fw_climb_angle", 20);
    expectedAppendSetLine("nav_fw_dive_angle", 15);
    expectedAppendSetLine("nav_fw_alt_control_response", 40);
    expectedAppendSetLine("nav_fw_control_smoothness", 0);
    expectedAppendSetLine("nav_fw_cruise_thr", 1400);
    expectedAppendSetLine("nav_fw_min_thr", 1200);
    expectedAppendSetLine("nav_fw_max_thr", 1700);
    expectedAppendSetLine("nav_fw_pitch2thr", 10);
    expectedAppendSetLine("nav_fw_pitch2thr_smoothing", 6);
    expectedAppendSetLine("nav_fw_pitch2thr_threshold", 50);
    expectedAppendSetLine("nav_fw_allow_manual_thr_increase", 0);
    expectedAppendSetLine("nav_min_ground_speed", 7);
    expectedAppendSetLine("nav_fw_bank_angle", 35);
    expectedAppendSetLine("nav_fw_pos_z_p", 30);
    expectedAppendSetLine("nav_fw_pos_z_i", 5);
    expectedAppendSetLine("nav_fw_pos_z_d", 10);
    expectedAppendSetLine("nav_fw_pos_z_ff", 10);
    expectedAppendSetLine("nav_fw_pos_xy_p", 75);
    expectedAppendSetLine("nav_fw_pos_xy_i", 5);
    expectedAppendSetLine("nav_fw_pos_xy_d", 8);
    expectedAppendSetLine("nav_fw_heading_p", 60);
    expectedAppendSetLine("nav_fw_pos_hdg_p", 30);
    expectedAppendSetLine("nav_fw_pos_hdg_i", 2);
    expectedAppendSetLine("nav_fw_pos_hdg_d", 0);
    expectedAppendSetLine("nav_fw_pos_hdg_pidsum_limit", 350);
    expectedAppendSetLine("nav_fw_wp_tracking_accuracy", 0);
    expectedAppendSetLine("nav_fw_wp_tracking_max_angle", 60);
    expectedAppendSetLine("nav_fw_wp_turn_smoothing", 0);
    expectedAppendSetLine("nav_fw_soaring_motor_stop", 0);
    expectedAppendSetLine("nav_fw_soaring_pitch_deadband", 5);
    expectedAppendSetLine("nav_fw_loiter_radius", 7500);
    expectedAppendSetLine("nav_fw_cruise_speed", 0);
    expectedAppendSetLine("nav_fw_land_dive_angle", 2);
    expectedAppendSetLine("nav_fw_land_approach_length", 35000);
    expectedAppendSetLine("nav_fw_land_final_approach_pitch2throttle_mod", 100);
    expectedAppendSetLine("nav_fw_land_glide_alt", 200);
    expectedAppendSetLine("nav_fw_land_flare_alt", 150);
    expectedAppendSetLine("nav_fw_land_glide_pitch", 0);
    expectedAppendSetLine("nav_fw_land_flare_pitch", 8);
    expectedAppendSetLine("nav_fw_land_max_tailwind", 140);
    expectedAppendSetLine("nav_fw_launch_thr", 1700);
    expectedAppendSetLine("nav_fw_launch_idle_thr", 1000);
    expectedAppendSetLine("nav_fw_launch_velocity", 300);
    expectedAppendSetLine("nav_fw_launch_accel", 1863);
    expectedAppendSetLine("nav_fw_launch_max_angle", 45);
    expectedAppendSetLine("nav_fw_launch_detect_time", 40);
    expectedAppendSetLine("nav_fw_launch_idle_motor_delay", 0);
    expectedAppendSetLine("nav_fw_launch_wiggle_to_wake_idle", 0);
    expectedAppendSetLine("nav_fw_launch_motor_delay", 500);
    expectedAppendSetLine("nav_fw_launch_spinup_time", 100);
    expectedAppendSetLine("nav_fw_launch_end_time", 3000);
    expectedAppendSetLine("nav_fw_launch_min_time", 0);
    expectedAppendSetLine("nav_fw_launch_timeout", 5000);
    expectedAppendSetLine("nav_fw_launch_max_altitude", 0);
    expectedAppendSetLine("nav_fw_launch_climb_angle", 18);
    expectedAppendSetLine("nav_fw_launch_manual_throttle", 0);
    expectedAppendSetLine("nav_fw_launch_land_abort_deadband", 100);
    expectedAppendSetLine("nav_fw_yaw_deadband", 0);
    expectedAppendSetLine("nav_land_detect_sensitivity", 5);
    expectedAppendSetLine("nav_landing_bump_detection", 0);
    expectedAppendSetLine("nav_land_minalt_vspd", 50);
    expectedAppendSetLine("nav_land_maxalt_vspd", 200);
    expectedAppendSetLine("nav_land_slowdown_minalt", 500);
    expectedAppendSetLine("nav_land_slowdown_maxalt", 2000);
    expectedAppendSetLine("nav_emerg_landing_speed", 500);
    expectedAppendSetLine("nav_auto_disarm_delay", 1000);
    expectedAppendSetLine("nav_rth_altitude", 1000);
    expectedAppendSetLine("nav_rth_alt_mode", 4);
    expectedAppendSetLine("nav_rth_home_altitude", 0);
    expectedAppendSetLine("nav_rth_climb_first", 1);
    expectedAppendSetLine("nav_rth_climb_first_stage_mode", 0);
    expectedAppendSetLine("nav_rth_climb_first_stage_altitude", 0);
    expectedAppendSetLine("nav_rth_allow_landing", 1);
    expectedAppendSetLine("nav_rth_alt_control_override", 0);
    expectedAppendSetLine("nav_rth_abort_threshold", 50000);
    expectedAppendSetLine("nav_rth_use_linear_descent", 0);
    expectedAppendSetLine("nav_rth_linear_descent_start_distance", 0);
    expectedAppendSetLine("safehome_max_distance", 20000);
    expectedAppendCompatDump();
    expectedAppendSetLine("mag_declination", 0);
    expectedAppendSetLine("magzero_x", 0);
    expectedAppendSetLine("magzero_y", 0);
    expectedAppendSetLine("magzero_z", 0);
    expectedAppendSetLine("maggain_x", 1024);
    expectedAppendSetLine("maggain_y", 1024);
    expectedAppendSetLine("maggain_z", 1024);
    expectedAppendSetLine("gps_dyn_model", 3);
    expectedAppendSetLine("gps_min_sats", 6);
    expectedAppendSetLine("gps_auto_baud_max_supported", 5);
    expectedAppendSetLine("failsafe_gps_fix_estimation_delay", 7);
    expectedAppendSetLine("inav_allow_gps_fix_estimation", 0);
    expectedAppendSetLine("nav_position_timeout", 5);
    expectedAppendSetLine("servo_lpf_hz", 20);
    expectedAppendSetLine("rangefinder_median_filter", 0);
    expectedAppendSetLine("min_check", 1100);
    expectedAppendSetLine("max_check", 1900);
    expectedAppendSetLine("rx_max_usec", 2115);
    expectedAppendArmingCalibrationSet();
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_dump_scope_selectors_accepted(void)
{
    static const char *const selectors[] = {
        "master", "control_profile", "mixer_profile", "battery_profile",
        "all", "profile", "rates"
    };

    enterCli();

    for (size_t i = 0; i < sizeof(selectors) / sizeof(selectors[0]); i++) {
        char command[48];
        bool full = strcmp(selectors[i], "master") == 0 ||
                    strcmp(selectors[i], "all") == 0;
        bool control = strcmp(selectors[i], "control_profile") == 0 ||
                       strcmp(selectors[i], "profile") == 0 ||
                       strcmp(selectors[i], "rates") == 0;
        bool mixer = strcmp(selectors[i], "mixer_profile") == 0;

        snprintf(command, sizeof(command), "dump %s\r\n", selectors[i]);
        fcConsoleStubClearCapture();
        feedText(command);
        processUntilDumpComplete();

        expectedReset();
        expectedAppend(command);
        if (full) {
            expectedAppendDumpHeader();
            expectedAppend("set name = \r\n");
            expectedAppendDumpBlocks();
            expectedAppendDumpDefaults();
            expectedAppendDumpTail();
        } else if (control) {
            expectedAppendDumpControlProfileBlock();
            expectedAppendDumpRateProfileBlock();
            expectedAppendDumpDefaults();
        } else if (mixer) {
            expectedAppendDumpMixerProfileBlock();
            expectedAppendDumpMixerConfigBlock();
            expectedAppendDumpMmixBlock();
            expectedAppendDumpSmixBlock();
            expectedAppendDumpDefaults();
        } else {
            expectedAppendDumpBatteryProfileBlock();
            expectedAppendDumpDefaults();
        }
        expectedAppend(s_prompt);
        assertExpected();
    }
}

static void test_dump_unknown_scope_rejected(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("dump nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("dump nope\r\n");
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
    expectedAppendDiffSmixBlock();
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
    expectedAppendDiffSmixBlock();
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
    expectedAppendDiffSmixBlock();
    /* iNav 8.0 settings.yaml ahrs_dcm_ki 50 / imu.c 10000 */
    expectedAppendDefaultSetLine("att_ki", 328);
    expectedAppendSetLine("att_ki", 99);
    expectedAppendDumpTail();
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_diff_scope_selectors_accepted(void)
{
    static const char *const selectors[] = {
        "master", "control_profile", "mixer_profile", "battery_profile",
        "all", "profile", "rates"
    };

    enterCli();

    for (size_t i = 0; i < sizeof(selectors) / sizeof(selectors[0]); i++) {
        char command[48];
        bool full = strcmp(selectors[i], "master") == 0 ||
                    strcmp(selectors[i], "all") == 0;

        snprintf(command, sizeof(command), "diff %s\r\n", selectors[i]);
        fcConsoleStubClearCapture();
        feedText(command);
        processAll();
        processExtra(6);

        expectedReset();
        expectedAppend(command);
        if (full) {
            expectedAppendDumpHeader();
            expectedAppendDiffSmixBlock();
            expectedAppendDumpTail();
        }
        expectedAppend(s_prompt);
        assertExpected();
    }
}

static void test_diff_unknown_scope_rejected(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("diff nope\r\n");
    processAll();

    expectedReset();
    expectedAppend("diff nope\r\n");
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
    TEST_ASSERT_EQUAL_INT(1, fakeStorageWriteCount());
    TEST_ASSERT_TRUE(consoleResetRequested());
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
    TEST_ASSERT_EQUAL_INT(0, fakeStorageWriteCount());
    TEST_ASSERT_FALSE(consoleResetRequested());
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
    TEST_ASSERT_TRUE(consoleResetRequested());
}

static void test_msp_set_reboot_requests_console_reset(void)
{
    mspPacket_t request;
    uint8_t reply[8];
    int replyLen = -1;

    memset(&request, 0, sizeof(request));
    request.cmd = MSP_FC_SET_REBOOT;
    request.dataSize = 0;

    TEST_ASSERT_FALSE(consoleResetRequested());
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_TRUE(mspFcRebootPending());
    TEST_ASSERT_TRUE(consoleResetRequested());

    consoleResetComplete();
    TEST_ASSERT_FALSE(mspFcRebootPending());
    TEST_ASSERT_FALSE(consoleResetRequested());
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
    TEST_ASSERT_FALSE(consoleResetRequested());
}

static void test_set_rejects_inverted_throttle_pair(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSet("max_throttle", 1850, NULL));
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set min_command = 1850\r\n");
    processAll();

    expectedReset();
    expectedAppend("set min_command = 1850\r\n");
    expectedAppend("### ERROR: min_command must be below max_throttle\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1000, value);
}

static void test_set_throttle_pair_restore_then_fix(void)
{
    int32_t value = 0;

    TEST_ASSERT_TRUE(paramSetFromStorage("min_command", 1900));
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1900, value);

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set min_command = 1950\r\n");
    processAll();
    expectedReset();
    expectedAppend("set min_command = 1950\r\n");
    expectedAppend("### ERROR: min_command must be below max_throttle\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1900, value);

    fcConsoleStubClearCapture();
    feedText("set max_throttle = 2000\r\n");
    processAll();
    expectedReset();
    expectedAppend("set max_throttle = 2000\r\n");
    expectedAppend("max_throttle set to 2000");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set min_command = 1200\r\n");
    processAll();
    expectedReset();
    expectedAppend("set min_command = 1200\r\n");
    expectedAppend("min_command set to 1200");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("min_command", &value));
    TEST_ASSERT_EQUAL_INT32(1200, value);
}

static void test_set_min_command_range_still_rejects(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("set min_command = 2001\r\n");
    processAll();

    expectedReset();
    expectedAppend("set min_command = 2001\r\n");
    expectedAppend("### ERROR: Invalid value. ");
    expectedAppend("Allowed range: 0 - 2000\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static int buildMspV2Frame(uint8_t *out, uint16_t cmd, const uint8_t *payload,
                           uint16_t size)
{
    const uint8_t header[5] = {
        0x00,
        (uint8_t)(cmd & 0xFF),
        (uint8_t)(cmd >> 8),
        (uint8_t)(size & 0xFF),
        (uint8_t)(size >> 8),
    };
    uint8_t crc = mspCrc8DvbS2(0, header, (int)sizeof(header));
    int pos = 0;

    crc = mspCrc8DvbS2(crc, payload, (int)size);
    out[pos++] = '$';
    out[pos++] = 'X';
    out[pos++] = '<';
    memcpy(&out[pos], header, sizeof(header));
    pos += (int)sizeof(header);
    if (size > 0) {
        memcpy(&out[pos], payload, size);
        pos += (int)size;
    }
    out[pos++] = crc;
    return pos;
}

static int buildSimulatorRequest(uint8_t *out)
{
    uint8_t payload[58];

    memset(payload, 0, sizeof(payload));
    payload[0] = 2;
    /* ENABLE | EXT_BATTERY | AIRSPEED | EXTENDED_FLAGS: 58-byte payload, so
     * the framed request is the design's 67 bytes. */
    payload[1] = 0xE1;
    return buildMspV2Frame(out, MSP_FC_SIMULATOR, payload, sizeof(payload));
}

static void test_console_drains_128_bytes_per_slot(void)
{
    uint8_t bulk[128];

    memset(bulk, 'z', sizeof(bulk));
    fcConsoleStubClearCapture();
    feedBytes(bulk, (int)sizeof(bulk));
    TEST_ASSERT_EQUAL_INT(128, fcConsoleStubPending());
    consoleProcess();
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubPending());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
}

static void test_console_accepts_67_byte_hil_frame_in_one_slot(void)
{
    uint8_t frame[96];
    int len = buildSimulatorRequest(frame);

    TEST_ASSERT_EQUAL_INT(67, len);
    fcConsoleStubClearCapture();
    feedBytes(frame, len);
    consoleProcess();

    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubPending());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_INT(9 + 19 + 2, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_UINT32(0, consoleMspDropCount());
    TEST_ASSERT_TRUE(hilIsActive());
    hilSetActive(false);
}

static void test_hil_reply_dropped_whole_when_ring_full(void)
{
    uint8_t frame[96];
    int len = buildSimulatorRequest(frame);

    fcConsoleStubClearCapture();
    fcConsoleStubSetWriteLimit(20);
    feedBytes(frame, len);
    consoleProcess();

    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_UINT32(1, consoleMspDropCount());
    TEST_ASSERT_EQUAL_UINT32(0, consoleErrorCount());
    TEST_ASSERT_TRUE(hilIsActive());
    hilSetActive(false);
}

static void test_console_and_uart_msp_do_not_share_state(void)
{
    static const uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_NONE,
        HAL_UART_STOP_BITS_1,
    };
    uint8_t consoleFrame[16];
    uint8_t uartFrame[16];
    const uint8_t *uartTx;
    const uint8_t *consoleTx;
    int uartLen;
    int consoleLen;
    int consoleFrameLen;
    int uartFrameLen;

    TEST_ASSERT_TRUE(serialOpen(0u, PORT_FUNCTION_MSP, 115200u, frame,
                                false, false, SERIAL_COMM_FULL_DUPLEX, NULL));
    mspSerialAllocatePorts();

    consoleFrameLen = buildMspV2Frame(consoleFrame, 0x2002, NULL, 0);
    uartFrameLen = buildMspV2Frame(uartFrame, 0x2009, NULL, 0);

    feedBytes(consoleFrame, 4);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_MSP, consoleMode());

    mockMspSerialFeed(0u, uartFrame, uartFrameLen);
    mspSerialProcess();
    uartTx = mockMspSerialWritten(0u, &uartLen);
    TEST_ASSERT_GREATER_THAN(0, uartLen);
    TEST_ASSERT_EQUAL_HEX8(0x09, uartTx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, uartTx[5]);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_MSP, consoleMode());

    feedBytes(&consoleFrame[4], consoleFrameLen - 4);
    processAll();
    consoleTx = fcConsoleStubCapture();
    consoleLen = fcConsoleStubCaptureLen();
    TEST_ASSERT_GREATER_THAN(0, consoleLen);
    TEST_ASSERT_EQUAL_HEX8('$', consoleTx[0]);
    TEST_ASSERT_EQUAL_HEX8('X', consoleTx[1]);
    TEST_ASSERT_EQUAL_HEX8('>', consoleTx[2]);
    TEST_ASSERT_EQUAL_HEX8(0x02, consoleTx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, consoleTx[5]);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
}

static bool openUartMspPort(uint8_t identifier)
{
    static const uartFrameFormat_t frame = {
        HAL_UART_DATA_BITS_8,
        HAL_UART_PARITY_NONE,
        HAL_UART_STOP_BITS_1,
    };

    return serialOpen(identifier, PORT_FUNCTION_MSP, 115200u, frame,
                      false, false, SERIAL_COMM_FULL_DUPLEX, NULL);
}

static bool bufferContains(const uint8_t *buf, int len, const char *text)
{
    size_t textLen = strlen(text);

    if (buf == NULL || len < 0 || textLen > (size_t)len) {
        return false;
    }
    for (int i = 0; i <= len - (int)textLen; i++) {
        if (memcmp(&buf[i], text, textLen) == 0) {
            return true;
        }
    }
    return false;
}

/* Drive the MSP serial service until a '#' on identifier has completed the
 * 100 ms quiet window and the console has attached to that UART. */
static void enterUartCliOn(uint8_t identifier)
{
    static const uint8_t hash = '#';

    mockMspSerialFeed(identifier, &hash, 1);
    mspSerialProcess();
    fcConsoleStubAdvanceMillis(100);
    mspSerialProcess();
}

/*
 * iNav enters CLI from any MSP port: '#' is evaluated as non-MSP data and
 * cliEnter() binds the CLI writer to that port (msp_serial.c:425-462,
 * cli.c:5030-5045).  The banner and prompt must go to the same UART and the
 * USB console capture must stay empty.
 */
static void test_uart_cli_enters_on_hash_and_banner_goes_to_uart(void)
{
    static const uint8_t hash = '#';
    const uint8_t *tx;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    mockMspSerialFeed(2u, &hash, 1);
    mspSerialProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consoleIsActive());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    fcConsoleStubAdvanceMillis(100);
    mspSerialProcess();

    TEST_ASSERT_TRUE(consoleIsActive());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());

    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_EQUAL_INT((int)(strlen(s_banner) + strlen(s_prompt)), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)s_banner, tx,
                                 strlen(s_banner));
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)s_prompt,
                                 &tx[strlen(s_banner)], strlen(s_prompt));

    mockMspSerialClearWritten(2u);
    mockMspSerialFeed(2u, (const uint8_t *)"version\r\n", 9);
    consoleProcess();
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_TRUE(bufferContains(tx, len, "version\r\n"));
    TEST_ASSERT_TRUE(bufferContains(tx, len, "INAV"));
}

/*
 * A host commonly sends '#' followed immediately by CR/LF.  The pending
 * request must survive those extra non-MSP bytes; otherwise the quiet service
 * clears it and CLI never starts.
 */
static void test_uart_cli_enters_after_hash_crlf(void)
{
    const uint8_t *tx;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();

    mockMspSerialFeed(2u, (const uint8_t *)"#\r\n", 3);
    mspSerialProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consoleIsActive());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());

    fcConsoleStubAdvanceMillis(100);
    mspSerialProcess();

    TEST_ASSERT_TRUE(consoleIsActive());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());
    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_EQUAL_INT((int)(strlen(s_banner) + strlen(s_prompt)), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY((const uint8_t *)s_banner, tx,
                                 strlen(s_banner));
}

/*
 * Arbitrary trailing text before the quiet window is non-MSP data: it must
 * not cancel the request and must not be replayed as CLI input.
 */
static void test_uart_cli_enters_after_hash_with_trailing_bytes(void)
{
    const uint8_t *tx;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();

    mockMspSerialFeed(2u, (const uint8_t *)"#zzz\r\n", 6);
    mspSerialProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    fcConsoleStubAdvanceMillis(100);
    mspSerialProcess();

    TEST_ASSERT_TRUE(consoleIsActive());
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());

    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_EQUAL_INT((int)(strlen(s_banner) + strlen(s_prompt)), len);
    TEST_ASSERT_FALSE(bufferContains(tx, len, "zzz"));
}

/*
 * Once a UART enters CLI its MSP parser is disabled until reboot
 * (iNav nulls mspPort->port, msp_serial.c:458).  A later frame must not be
 * parsed, and mspSerialAllocatePorts() must not silently re-enable it.
 */
static void test_uart_cli_keeps_its_msp_parser_disabled(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int frameLen;
    int lenAfterEntry;
    int lenAfterFrame;
    int lenAfterReallocate;

    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();
    enterUartCliOn(2u);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());

    tx = mockMspSerialWritten(2u, &lenAfterEntry);
    TEST_ASSERT_GREATER_THAN(0, lenAfterEntry);

    frameLen = buildMspV2Frame(frame, 0x2002, NULL, 0);
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();
    (void)mockMspSerialWritten(2u, &lenAfterFrame);
    TEST_ASSERT_EQUAL_INT(lenAfterEntry, lenAfterFrame);
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());

    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(0, mspSerialPortCount());

    tx = mockMspSerialWritten(2u, &lenAfterReallocate);
    TEST_ASSERT_EQUAL_INT(lenAfterEntry, lenAfterReallocate);
    TEST_ASSERT_NOT_NULL(tx);
}

/*
 * '#' is only non-MSP data while the parser is idle.  Inside a valid payload
 * it belongs to the frame and must not be consumed as a CLI request.
 */
static void test_hash_inside_msp_payload_is_not_cli(void)
{
    static const uint8_t payload[2] = {0x23, 0x00};
    uint8_t frame[32];
    const uint8_t *tx;
    int frameLen;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();

    frameLen = buildMspV2Frame(frame, 0x2002, payload, sizeof(payload));
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();

    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_FALSE(consoleIsActive());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    fcConsoleStubAdvanceMillis(100);
    mspSerialProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_IDLE, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());
}

/*
 * MSP traffic before the '#' still receives its reply, and a second runtime
 * MSP port keeps serving commands while the first one is in CLI.
 */
static void test_uart_cli_keeps_other_msp_ports_functional(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int frameLen;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(0u));
    TEST_ASSERT_TRUE(openUartMspPort(2u));
    mspSerialAllocatePorts();
    TEST_ASSERT_EQUAL_UINT8(2, mspSerialPortCount());

    frameLen = buildMspV2Frame(frame, 0x2002, NULL, 0);
    mockMspSerialFeed(2u, frame, frameLen);
    mspSerialProcess();
    tx = mockMspSerialWritten(2u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);

    mockMspSerialClearWritten(2u);
    enterUartCliOn(2u);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(1, mspSerialPortCount());

    mockMspSerialFeed(0u, frame, frameLen);
    mspSerialProcess();
    tx = mockMspSerialWritten(0u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);
}

/*
 * Only one console session may exist.  A UART '#' must not steal an already
 * pending USB CLI entry, and a second UART '#' must be ignored.
 */
static void test_only_one_cli_session_is_active(void)
{
    uint8_t frame[32];
    const uint8_t *tx;
    int frameLen;
    int len;

    TEST_ASSERT_TRUE(openUartMspPort(0u));
    TEST_ASSERT_TRUE(openUartMspPort(1u));
    mspSerialAllocatePorts();

    feedText("#");
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());
    TEST_ASSERT_FALSE(consoleEnterUart(2));
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI_PENDING, consoleMode());

    fcConsoleStubAdvanceMillis(100);
    consoleProcess();
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_GREATER_THAN(0, fcConsoleStubCaptureLen());

    enterUartCliOn(0u);
    TEST_ASSERT_EQUAL(CONSOLE_MODE_CLI, consoleMode());
    TEST_ASSERT_EQUAL_UINT8(2, mspSerialPortCount());

    frameLen = buildMspV2Frame(frame, 0x2002, NULL, 0);
    mockMspSerialFeed(1u, frame, frameLen);
    mspSerialProcess();
    tx = mockMspSerialWritten(1u, &len);
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_EQUAL_HEX8(0x02, tx[4]);
    TEST_ASSERT_EQUAL_HEX8(0x20, tx[5]);
}

#ifndef TEST_CONSOLE_NO_MAIN
/* Acceptance: iNav fc/cli.c:4825 registers gpssats; the command must not be
 * rejected as unknown. */
static void test_acceptance_gpssats_is_registered(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    feedText("gpssats\r\n");
    processAll();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "Unknown command"));
}

static void test_gpssats_rejects_non_ublox(void)
{
    int32_t applied = 0;

    TEST_ASSERT_TRUE(paramSet("gps_provider", GPS_PROVIDER_NMEA, &applied));
    s_gnssUartReady = true;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpssats\r\n");
    processAll();

    expectedReset();
    expectedAppend("gpssats\r\n");
    expectedAppend("GPS is not UBLOX or does not report satelites.");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gpssats_rejects_closed_port(void)
{
    s_gnssUartReady = false;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpssats\r\n");
    processAll();

    expectedReset();
    expectedAppend("gpssats\r\n");
    expectedAppend("GPS is not UBLOX or does not report satelites.");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gpssats_empty_table_prints_header_only(void)
{
    s_gnssUartReady = true;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpssats\r\n");
    processAll();

    expectedReset();
    expectedAppend("gpssats\r\n");
    expectedAppend("UBLOX Satelites\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gpssats_prints_two_entries_in_inav_format(void)
{
    s_gnssUartReady = true;
    s_ubxSatValid[0] = true;
    s_ubxSats[0].gnssId = 0;
    s_ubxSats[0].svId = 12;
    s_ubxSats[0].sigId = 0;
    s_ubxSats[0].cno = 45;
    s_ubxSats[0].quality = 6;
    s_ubxSats[0].sigFlags = 1;
    s_ubxSatValid[1] = true;
    s_ubxSats[1].gnssId = 6;
    s_ubxSats[1].svId = 3;
    s_ubxSats[1].sigId = 0;
    s_ubxSats[1].cno = 33;
    s_ubxSats[1].quality = 5;
    s_ubxSats[1].sigFlags = 2;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("gpssats\r\n");
    processAll();

    expectedReset();
    expectedAppend("gpssats\r\n");
    expectedAppend("UBLOX Satelites\r\n");
    expectedAppend("satelite[1]: 0:12\r\n");
    expectedAppend("sigId: 0 (GPS L1C/A)\r\n");
    expectedAppend("signal strength: 45 dbHz\r\n");
    expectedAppend("quality: 6 (Code and carrier locked and time sync)\r\n");
    expectedAppend("signal flags: 0x01\r\n");
    expectedAppend("signal: Healthy\r\n");
    expectedAppend("\r\n");
    expectedAppend("satelite[2]: 6:3\r\n");
    expectedAppend("sigId: 0 (GLONASS L1 OF)\r\n");
    expectedAppend("signal strength: 33 dbHz\r\n");
    expectedAppend("quality: 5 (Code and carrier locked and time sync)\r\n");
    expectedAppend("signal flags: 0x02\r\n");
    expectedAppend("signal: Unhealthy\r\n");
    expectedAppend("\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gpspassthrough_starts_task_and_stops_console(void)
{
    s_gnssUartReady = true;
    s_passthroughStartOk = true;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpspassthrough\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT(1, s_passthroughStartCalls);
    expectedReset();
    expectedAppend("gpspassthrough\r\n");
    assertExpected();
    TEST_ASSERT_FALSE(consolePromptPending());

    fcConsoleStubClearCapture();
    feedText("gpssats\r\n");
    int pending = fcConsoleStubPending();
    consoleProcess();
    TEST_ASSERT_EQUAL_INT(pending, fcConsoleStubPending());
    TEST_ASSERT_EQUAL_INT(0, fcConsoleStubCaptureLen());
    TEST_ASSERT_EQUAL_INT(1, s_passthroughStartCalls);
}

static void test_gpspassthrough_unavailable_when_port_closed(void)
{
    s_gnssUartReady = false;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpspassthrough\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT(0, s_passthroughStartCalls);
    expectedReset();
    expectedAppend("gpspassthrough\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gpspassthrough_unavailable_when_task_start_fails(void)
{
    s_gnssUartReady = true;
    s_passthroughStartOk = false;
    enterCli();
    fcConsoleStubClearCapture();

    feedText("gpspassthrough\r\n");
    processAll();

    TEST_ASSERT_EQUAL_INT(1, s_passthroughStartCalls);
    expectedReset();
    expectedAppend("gpspassthrough\r\n");
    expectedAppend("### ERROR: unavailable\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_FALSE(consolePromptPending());
}

static uint8_t s_seamGpsIn;
static uint8_t s_seamCliIn;
static bool s_seamGpsReadDone;
static bool s_seamCliReadDone;
static uint8_t s_seamGpsOut[8];
static uint8_t s_seamCliOut[8];
static int s_seamGpsOutLen;
static int s_seamCliOutLen;

static int seamGpsRead(uint8_t *buf, int cap)
{
    if (s_seamGpsReadDone || cap < 1) {
        return 0;
    }
    s_seamGpsReadDone = true;
    buf[0] = s_seamGpsIn;
    return 1;
}

static int seamCliRead(uint8_t *buf, int cap)
{
    if (s_seamCliReadDone || cap < 1) {
        return 0;
    }
    s_seamCliReadDone = true;
    buf[0] = s_seamCliIn;
    return 1;
}

static int seamCliWrite(const uint8_t *buf, int len)
{
    if (s_seamCliOutLen + len > (int)sizeof(s_seamCliOut)) {
        return 0;
    }
    memcpy(&s_seamCliOut[s_seamCliOutLen], buf, (size_t)len);
    s_seamCliOutLen += len;
    return len;
}

static int seamGpsWrite(const uint8_t *buf, int len)
{
    if (s_seamGpsOutLen + len > (int)sizeof(s_seamGpsOut)) {
        return 0;
    }
    memcpy(&s_seamGpsOut[s_seamGpsOutLen], buf, (size_t)len);
    s_seamGpsOutLen += len;
    return len;
}

static void test_gps_passthrough_step_forwards_one_byte_each_way(void)
{
    const cliPassthroughIo_t gps = { seamGpsRead, seamGpsWrite };
    const cliPassthroughIo_t cli = { seamCliRead, seamCliWrite };

    s_seamGpsIn = 'G';
    s_seamCliIn = 'C';
    s_seamGpsReadDone = false;
    s_seamCliReadDone = false;
    s_seamGpsOutLen = 0;
    s_seamCliOutLen = 0;

    cliGpsPassthroughStep(&gps, &cli);

    TEST_ASSERT_EQUAL_INT(1, s_seamCliOutLen);
    TEST_ASSERT_EQUAL_UINT8('G', s_seamCliOut[0]);
    TEST_ASSERT_EQUAL_INT(1, s_seamGpsOutLen);
    TEST_ASSERT_EQUAL_UINT8('C', s_seamGpsOut[0]);

    cliGpsPassthroughStep(&gps, &cli);
    TEST_ASSERT_EQUAL_INT(1, s_seamCliOutLen);
    TEST_ASSERT_EQUAL_INT(1, s_seamGpsOutLen);
}

static void test_gps_get_text_matches_inav(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get gps_provider\r\nget gps_dyn_model\r\n"
             "get gps_auto_baud_max_supported\r\nget gps_min_sats\r\n"
             "get gps_auto_config\r\n");
    processAll();

    expectedReset();
    expectedAppend("get gps_provider\r\n");
    expectedAppendParamLine("gps_provider", 0);
    expectedAppendGetValues("UBLOX, MSP, FAKE, NMEA");
    expectedAppend("get gps_dyn_model\r\n");
    expectedAppendParamLine("gps_dyn_model", 3);
    expectedAppendGetValues("PEDESTRIAN, AUTOMOTIVE, AIR_1G, AIR_2G, AIR_4G, SEA, MOWER");
    expectedAppend("get gps_auto_baud_max_supported\r\n");
    expectedAppendParamLine("gps_auto_baud_max_supported", 5);
    expectedAppendGetValues("115200, 57600, 38400, 19200, 9600, 230400, 460800, 921600");
    expectedAppend("get gps_min_sats\r\n");
    expectedAppendParamLine("gps_min_sats", 6);
    expectedAppendGetRange("5", "10");
    expectedAppend("get gps_auto_config\r\n");
    expectedAppendParamLine("gps_auto_config", 1);
    expectedAppendGetValues("OFF, ON");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_gps_set_names_and_bounds(void)
{
    int32_t value = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set gps_dyn_model = SEA\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("gps_dyn_model", &value));
    TEST_ASSERT_EQUAL_INT32(5, value);

    fcConsoleStubClearCapture();
    feedText("set gps_auto_baud_max_supported = 921600\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("gps_auto_baud_max_supported", &value));
    TEST_ASSERT_EQUAL_INT32(7, value);

    fcConsoleStubClearCapture();
    feedText("set gps_provider = 4\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR"));
    TEST_ASSERT_TRUE(paramGet("gps_provider", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
}

static void test_safehome_cli_lists_and_writes(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    safehomeReset();

    feedText("safehome\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "safehome 0 0 0 0\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "safehome 7 0 0 0\r\n"));

    fcConsoleStubClearCapture();
    feedText("safehome 2 1 12345 -67890\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1, safeHomeConfig[2].enabled);
    TEST_ASSERT_EQUAL_INT32(12345, safeHomeConfig[2].lat);
    TEST_ASSERT_EQUAL_INT32(-67890, safeHomeConfig[2].lon);

    fcConsoleStubClearCapture();
    feedText("safehome\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "safehome 2 1 12345 -67890\r\n"));

    fcConsoleStubClearCapture();
    feedText("safehome 8 1 0 0\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: safehome expects"));
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[0].enabled);
}

static void test_safehome_cli_reset_is_idempotent(void)
{
    enterCli();
    fcConsoleStubClearCapture();
    safehomeReset();

    feedText("safehome 1 1 1000 2000\r\n");
    feedText("safehome 5 1 -1000 -2000\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1, safeHomeConfig[1].enabled);

    fcConsoleStubClearCapture();
    feedText("safehome reset\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[1].enabled);
    TEST_ASSERT_EQUAL_INT32(0, safeHomeConfig[1].lat);
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[5].enabled);

    fcConsoleStubClearCapture();
    feedText("safehome reset\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, safeHomeConfig[1].enabled);

    fcConsoleStubClearCapture();
    feedText("diff all\r\n");
    processAll();
    processExtra(80);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(), "safehome"));
}

static void test_safehome_dump_diff_round_trip(void)
{
    static char first[131072];
    static char second[131072];
    static char lines[2048];
    const char *p;

    enterCli();
    fcConsoleStubClearCapture();
    safehomeReset();

    feedText("safehome 0 1 10000000 20000000\r\n");
    feedText("safehome 4 0 0 0\r\n");
    feedText("safehome 7 1 -450000000 0\r\n");
    processAll();

    fcConsoleStubClearCapture();
    feedText("diff all\r\n");
    processAll();
    processExtra(80);
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "# safehome\r\n"));

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    snprintf(first, sizeof(first), "%s", (const char *)fcConsoleStubCapture());
    TEST_ASSERT_NOT_NULL(strstr(first, "safehome 0 1 10000000 20000000\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(first, "safehome 7 1 -450000000 0\r\n"));

    safehomeReset();
    fcConsoleStubClearCapture();
    p = first;
    lines[0] = '\0';
    while (*p != '\0') {
        const char *eol = strchr(p, '\n');
        size_t used = strlen(lines);
        size_t len;

        if (eol == NULL) {
            break;
        }
        len = (size_t)(eol - p);
        if (len > 0 && p[len - 1] == '\r') {
            len--;
        }
        if (len > 9 && strncmp(p, "safehome ", 9) == 0 &&
            used + len + 2 < sizeof(lines)) {
            memcpy(&lines[used], p, len);
            used += len;
            lines[used++] = '\r';
            lines[used++] = '\n';
            lines[used] = '\0';
        }
        p = eol + 1;
    }
    TEST_ASSERT_GREATER_THAN(0, (int)strlen(lines));
    feedText(lines);
    processAll();

    TEST_ASSERT_EQUAL_UINT8(1, safeHomeConfig[0].enabled);
    TEST_ASSERT_EQUAL_INT32(10000000, safeHomeConfig[0].lat);
    TEST_ASSERT_EQUAL_INT32(20000000, safeHomeConfig[0].lon);
    TEST_ASSERT_EQUAL_UINT8(1, safeHomeConfig[7].enabled);
    TEST_ASSERT_EQUAL_INT32(-450000000, safeHomeConfig[7].lat);

    fcConsoleStubClearCapture();
    feedText("dump\r\n");
    processUntilDumpComplete();
    snprintf(second, sizeof(second), "%s",
             (const char *)fcConsoleStubCapture());
    TEST_ASSERT_EQUAL_STRING(first, second);
}

static void test_dump_led_round_trip(void)
{
    static const char *const prefixes[] = {
        "led ", "color ", "mode_color "
    };
    ledConfig_t configBefore;
    ledConfig_t configAfter;
    ledHsv_t colorBefore;
    ledHsv_t colorAfter;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("led 1 0,1::C:2\r\n");
    feedText("color 3 120,200,210\r\n");
    feedText("mode_color 0 1 5\r\n");
    feedText("mode_color 6 2 7\r\n");
    processAll();

    configBefore = *ledConfigGet(1);
    colorBefore = *ledConfigColor(3);

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# LEDs\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# LED color\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# LED mode_color\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "led 1 "));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "color 3 120,200,210\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "mode_color 0 1 5\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "mode_color 6 2 7\r\n"));

    ledConfigInit();
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    configAfter = *ledConfigGet(1);
    colorAfter = *ledConfigColor(3);
    TEST_ASSERT_EQUAL_MEMORY(&configBefore, &configAfter,
                             sizeof(configBefore));
    TEST_ASSERT_EQUAL_UINT16(colorBefore.h, colorAfter.h);
    TEST_ASSERT_EQUAL_UINT8(colorBefore.s, colorAfter.s);
    TEST_ASSERT_EQUAL_UINT8(colorBefore.v, colorAfter.v);
    TEST_ASSERT_EQUAL_UINT8(5, ledConfigModeColor(0, 1));
    TEST_ASSERT_EQUAL_UINT8(7, ledConfigSpecialColor(2));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_mmix_round_trip(void)
{
    static const char *const prefixes[] = { "mmix " };
    motorMixer_t before0;
    motorMixer_t before1;
    motorMixer_t after0;
    motorMixer_t after1;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("mmix 0 1500 0 0 0\r\n");
    feedText("mmix 1 1000 500 -500 250\r\n");
    processAll();

    TEST_ASSERT_TRUE(motorMixerGet(0, &before0));
    TEST_ASSERT_TRUE(motorMixerGet(1, &before1));

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "\r\n# Mixer: motor mixer\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "mmix 0 1500 0 0 0\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "mmix 1 1000 500 -500 250\r\n"));

    motorProfileReset();
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    TEST_ASSERT_TRUE(motorMixerGet(0, &after0));
    TEST_ASSERT_TRUE(motorMixerGet(1, &after1));
    TEST_ASSERT_EQUAL_INT32(before0.throttle, after0.throttle);
    TEST_ASSERT_EQUAL_INT32(before0.roll, after0.roll);
    TEST_ASSERT_EQUAL_INT32(before0.pitch, after0.pitch);
    TEST_ASSERT_EQUAL_INT32(before0.yaw, after0.yaw);
    TEST_ASSERT_EQUAL_INT32(before1.throttle, after1.throttle);
    TEST_ASSERT_EQUAL_INT32(before1.roll, after1.roll);
    TEST_ASSERT_EQUAL_INT32(before1.pitch, after1.pitch);
    TEST_ASSERT_EQUAL_INT32(before1.yaw, after1.yaw);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_mixer_config_round_trip(void)
{
    static const char *const prefixes[] = {
        "set platform_type", "set has_flaps", "set motorstop_on_low",
        "set model_preview_type", "set mixer_switch_trans_timer"
    };
    const mixerConfig_t *config;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("set platform_type=1\r\n");
    processAll();
    config = &mixerProfiles[systemConfig.current_mixer_profile_index]
                 .mixer_config;
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_AIRPLANE, config->platformType);
    fcConsoleStubClearCapture();
    feedText("set platform_type = MULTIROTOR\r\n");
    feedText("set has_flaps = ON\r\n");
    feedText("set motorstop_on_low = 1\r\n");
    feedText("set model_preview_type = 42\r\n");
    feedText("set mixer_switch_trans_timer = 77\r\n");
    processAll();

    config = &mixerProfiles[systemConfig.current_mixer_profile_index]
                 .mixer_config;
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR, config->platformType);
    TEST_ASSERT_EQUAL_UINT8(1, config->hasFlaps);
    TEST_ASSERT_EQUAL_UINT8(1, config->motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT16(42, config->appliedMixerPreset);
    TEST_ASSERT_EQUAL_UINT16(77, config->switchTransitionTimer);

    fcConsoleStubClearCapture();
    feedText("get platform_type\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "platform_type = MULTIROTOR\r\n"));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "Allowed values: MULTIROTOR, AIRPLANE"));

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# mixer_config\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "set platform_type = MULTIROTOR\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "set has_flaps = 1\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "set motorstop_on_low = 1\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "set model_preview_type = 42\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "set mixer_switch_trans_timer = 77\r\n"));

    mixerProfilesReset();
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    config = &mixerProfiles[systemConfig.current_mixer_profile_index]
                 .mixer_config;
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR, config->platformType);
    TEST_ASSERT_EQUAL_UINT8(1, config->hasFlaps);
    TEST_ASSERT_EQUAL_UINT8(1, config->motorstopOnLow);
    TEST_ASSERT_EQUAL_UINT16(42, config->appliedMixerPreset);
    TEST_ASSERT_EQUAL_UINT16(77, config->switchTransitionTimer);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_battery_profile_round_trip(void)
{
    static const char *const prefixes[] = {
        "battery_profile ", "set throttle_idle", "set throttle_scale"
    };
    uint32_t idleBits;
    uint32_t scaleBits;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("battery_profile 3\r\n");
    feedText("set throttle_idle = 8.5\r\n");
    feedText("set throttle_scale = 0.5\r\n");
    processAll();

    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_battery_profile_index);
    memcpy(&idleBits, &batteryProfiles[2].motor.throttleIdle,
           sizeof(idleBits));
    memcpy(&scaleBits, &batteryProfiles[2].motor.throttleScale,
           sizeof(scaleBits));
    TEST_ASSERT_EQUAL_HEX32(0x41080000u, idleBits);
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u, scaleBits);

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# battery_profile\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "battery_profile 3\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "battery_profile 3\r\n"
                                "set throttle_idle = 8.5\r\n"
                                "set throttle_scale = 0.5\r\n"));

    batteryProfilesReset();
    systemConfig.current_battery_profile_index = 0;
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_battery_profile_index);
    memcpy(&idleBits, &batteryProfiles[2].motor.throttleIdle,
           sizeof(idleBits));
    memcpy(&scaleBits, &batteryProfiles[2].motor.throttleScale,
           sizeof(scaleBits));
    TEST_ASSERT_EQUAL_HEX32(0x41080000u, idleBits);
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u, scaleBits);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));

    systemConfig.current_battery_profile_index = 0;
    fcConsoleStubClearCapture();
    feedText("diff battery_profile\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "set throttle_idle"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "set throttle_scale"));

    fcConsoleStubClearCapture();
    feedText("set throttle_idle = 8.5\r\n");
    processAll();
    fcConsoleStubClearCapture();
    feedText("diff battery_profile\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "battery_profile 1\r\n"
                                "set throttle_idle = 8.5\r\n"));
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "set throttle_scale"));

    fcConsoleStubClearCapture();
    feedText("set throttle_scale = 0.5\r\n");
    processAll();
    fcConsoleStubClearCapture();
    feedText("diff battery_profile\r\n");
    processUntilDumpComplete();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "battery_profile 1\r\n"
                                "set throttle_idle = 8.5\r\n"
                                "set throttle_scale = 0.5\r\n"));
}

static void test_get_and_set_throttle_profile_settings(void)
{
    enterCli();
    fcConsoleStubClearCapture();

    feedText("get throttle_idle\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 8\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("get throttle_scale\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_scale\r\n");
    expectedAppend("throttle_scale = 1\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set throttle_idle = 8.5\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_idle = 8.5\r\n");
    expectedAppend("throttle_idle set to 8.5\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x41080000u, batteryProfileFloatBits(0, true));

    fcConsoleStubClearCapture();
    feedText("set throttle_scale = 0.5\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_scale = 0.5\r\n");
    expectedAppend("throttle_scale set to 0.5\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u, batteryProfileFloatBits(0, false));

    fcConsoleStubClearCapture();
    feedText("battery_profile 2\r\n");
    processAll();
    expectedReset();
    expectedAppend("battery_profile 2\r\n");
    expectedAppend("battery_profile 2\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_battery_profile_index);

    fcConsoleStubClearCapture();
    feedText("get throttle_idle\r\nget throttle_scale\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 8\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend("get throttle_scale\r\n");
    expectedAppend("throttle_scale = 1\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set throttle_idle = 12.75\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_idle = 12.75\r\n");
    expectedAppend("throttle_idle set to 12.75\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x414C0000u, batteryProfileFloatBits(1, true));

    fcConsoleStubClearCapture();
    feedText("set throttle_scale = 0.25\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_scale = 0.25\r\n");
    expectedAppend("throttle_scale set to 0.25\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x3E800000u, batteryProfileFloatBits(1, false));

    fcConsoleStubClearCapture();
    feedText("battery_profile 1\r\n");
    processAll();
    expectedReset();
    expectedAppend("battery_profile 1\r\n");
    expectedAppend("battery_profile 1\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_battery_profile_index);

    fcConsoleStubClearCapture();
    feedText("get throttle_idle\r\nget throttle_scale\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 8.5\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend("get throttle_scale\r\n");
    expectedAppend("throttle_scale = 0.5\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    TEST_ASSERT_EQUAL_HEX32(0x41080000u, batteryProfileFloatBits(0, true));
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u, batteryProfileFloatBits(0, false));
    TEST_ASSERT_EQUAL_HEX32(0x414C0000u, batteryProfileFloatBits(1, true));
    TEST_ASSERT_EQUAL_HEX32(0x3E800000u, batteryProfileFloatBits(1, false));

    setBatteryProfileFloatBits(0, false, 0x3E800000u);
    fcConsoleStubClearCapture();
    feedText("get throttle_scale\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_scale\r\n");
    expectedAppend("throttle_scale = 0.25\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_set_throttle_settings_rejects_bad_values(void)
{
    static const struct {
        const char *command;
        const char *range;
    } invalid[] = {
        { "set throttle_idle = NaN\r\n", "0 - 30" },
        { "set throttle_idle = Inf\r\n", "0 - 30" },
        { "set throttle_idle = -1\r\n", "0 - 30" },
        { "set throttle_idle = 30.1\r\n", "0 - 30" },
        { "set throttle_idle = 8.12345\r\n", "0 - 30" },
        { "set throttle_idle = abc\r\n", "0 - 30" },
        { "set throttle_idle = \r\n", "0 - 30" },
        { "set throttle_idle = 1e2\r\n", "0 - 30" },
        { "set throttle_scale = 1.1\r\n", "0 - 1" },
        { "set throttle_scale = -0.1\r\n", "0 - 1" },
        { "set throttle_scale = 0.12345\r\n", "0 - 1" },
        { "set throttle_scale = NaN\r\n", "0 - 1" },
    };
    uint32_t idleBefore;
    uint32_t scaleBefore;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("set throttle_idle = 8.1234\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_idle = 8.1234\r\n");
    expectedAppend("throttle_idle set to 8.1234\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x4101F972u, batteryProfileFloatBits(0, true));

    fcConsoleStubClearCapture();
    feedText("get throttle_idle\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 8.1234\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set throttle_idle = 0.0001\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_idle = 0.0001\r\n");
    expectedAppend("throttle_idle set to 0.0001\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x38D1B717u, batteryProfileFloatBits(0, true));

    fcConsoleStubClearCapture();
    feedText("get throttle_idle\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 0.0001\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set throttle_scale = 0.5\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_scale = 0.5\r\n");
    expectedAppend("throttle_scale set to 0.5\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x3F000000u, batteryProfileFloatBits(0, false));

    fcConsoleStubClearCapture();
    feedText("set throttle_scale = 1.0\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_scale = 1.0\r\n");
    expectedAppend("throttle_scale set to 1\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x3F800000u, batteryProfileFloatBits(0, false));

    fcConsoleStubClearCapture();
    feedText("get throttle_scale\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_scale\r\n");
    expectedAppend("throttle_scale = 1\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set throttle_idle = 0.0010\r\n");
    processAll();
    expectedReset();
    expectedAppend("set throttle_idle = 0.0010\r\n");
    expectedAppend("throttle_idle set to 0.001\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_HEX32(0x3A83126Fu, batteryProfileFloatBits(0, true));

    idleBefore = batteryProfileFloatBits(0, true);
    scaleBefore = batteryProfileFloatBits(0, false);
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        fcConsoleStubClearCapture();
        feedText(invalid[i].command);
        processAll();
        expectedReset();
        expectedAppend(invalid[i].command);
        expectedAppend("### ERROR: Invalid value. ");
        expectedAppend("Allowed range: ");
        expectedAppend(invalid[i].range);
        expectedAppend("\r\n\r\n");
        expectedAppend(s_prompt);
        assertExpected();
        TEST_ASSERT_EQUAL_HEX32(idleBefore, batteryProfileFloatBits(0, true));
        TEST_ASSERT_EQUAL_HEX32(scaleBefore, batteryProfileFloatBits(0, false));
    }

    setBatteryProfileFloatBits(0, true, 0x4101F9A7u);
    fcConsoleStubClearCapture();
    feedText("get throttle_idle\r\n");
    processAll();
    expectedReset();
    expectedAppend("get throttle_idle\r\n");
    expectedAppend("throttle_idle = 8.1235\r\n");
    expectedAppendGetRange("0", "30");
    expectedAppend(s_prompt);
    assertExpected();
}

static void test_get_and_set_motor_poles_and_motorstop(void)
{
    mspPacket_t request;
    uint8_t reply[16];
    uint8_t mixerReply[9];
    uint8_t payload[9] = {0, 0, 1, 1, 0, 24, 0, 0, MAX_SUPPORTED_SERVOS};
    int replyLen = -1;
    int dumpLen;
    int32_t paramValue = 0;

    enterCli();
    fcConsoleStubClearCapture();

    feedText("get motor_poles\r\n");
    processAll();
    expectedReset();
    expectedAppend("get motor_poles\r\n");
    expectedAppend("motor_poles = 14\r\n");
    expectedAppendGetRange("4", "255");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set motor_poles = 6\r\n");
    processAll();
    expectedReset();
    expectedAppend("set motor_poles = 6\r\n");
    expectedAppend("motor_poles set to 6");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_TRUE(paramGet("motor_poles", &paramValue));
    TEST_ASSERT_EQUAL_INT32(6, paramValue);

    fcConsoleStubClearCapture();
    feedText("get motor_poles\r\n");
    processAll();
    expectedReset();
    expectedAppend("get motor_poles\r\n");
    expectedAppend("motor_poles = 6\r\n");
    expectedAppendGetRange("4", "255");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set motor_poles = 300\r\n");
    processAll();
    expectedReset();
    expectedAppend("set motor_poles = 300\r\n");
    expectedAppend("### ERROR: Invalid value. ");
    expectedAppend("Allowed range: 4 - 255\r\n\r\n");
    expectedAppend(s_prompt);
    assertExpected();

    dumpLen = captureFullDump();
    TEST_ASSERT_GREATER_THAN(0, dumpLen);
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "set motor_poles = 6\r\n"));

    fcConsoleStubClearCapture();
    feedText("get motorstop_on_low\r\n");
    processAll();
    expectedReset();
    expectedAppend("get motorstop_on_low\r\n");
    expectedAppend("motorstop_on_low = 0\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set motorstop_on_low = ON\r\n");
    processAll();
    expectedReset();
    expectedAppend("set motorstop_on_low = ON\r\n");
    expectedAppend("motorstop_on_low set to 1\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(1,
        mixerProfiles[systemConfig.current_mixer_profile_index]
            .mixer_config.motorstopOnLow);
    mspFcWriteInavMixer(mixerReply);
    TEST_ASSERT_EQUAL_UINT8(1, mixerReply[2]);

    fcConsoleStubClearCapture();
    feedText("set motorstop_on_low = OFF\r\n");
    processAll();
    expectedReset();
    expectedAppend("set motorstop_on_low = OFF\r\n");
    expectedAppend("motorstop_on_low set to 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(0,
        mixerProfiles[systemConfig.current_mixer_profile_index]
            .mixer_config.motorstopOnLow);
    mspFcWriteInavMixer(mixerReply);
    TEST_ASSERT_EQUAL_UINT8(0, mixerReply[2]);

    memset(&request, 0, sizeof(request));
    request.cmd = MSP2_INAV_SET_MIXER;
    request.dataSize = (uint16_t)sizeof(payload);
    memcpy(request.payload, payload, sizeof(payload));
    TEST_ASSERT_TRUE(mspFcHandle(&request, reply, (int)sizeof(reply),
                                 &replyLen));
    TEST_ASSERT_EQUAL_INT(0, replyLen);
    TEST_ASSERT_EQUAL_UINT8(1,
        mixerProfiles[systemConfig.current_mixer_profile_index]
            .mixer_config.motorstopOnLow);

    fcConsoleStubClearCapture();
    feedText("get motorstop_on_low\r\n");
    processAll();
    expectedReset();
    expectedAppend("get motorstop_on_low\r\n");
    expectedAppend("motorstop_on_low = 1\r\n");
    expectedAppendGetRange("0", "1");
    expectedAppend(s_prompt);
    assertExpected();

    fcConsoleStubClearCapture();
    feedText("set motorstop_on_low = OFF\r\n");
    processAll();
    expectedReset();
    expectedAppend("set motorstop_on_low = OFF\r\n");
    expectedAppend("motorstop_on_low set to 0\r\n");
    expectedAppend(s_prompt);
    assertExpected();
    TEST_ASSERT_EQUAL_UINT8(0,
        mixerProfiles[systemConfig.current_mixer_profile_index]
            .mixer_config.motorstopOnLow);
    mspFcWriteInavMixer(mixerReply);
    TEST_ASSERT_EQUAL_UINT8(0, mixerReply[2]);
}

static void test_dump_waypoint_round_trip(void)
{
    static const char *const prefixes[] = { "wp " };
    waypoint_t wp;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("wp 0 1 470000000 80000000 50000 0 0 0 0\r\n");
    feedText("wp 1 8 471000000 81000000 1000 0 0 0 165\r\n");
    processAll();

    TEST_ASSERT_EQUAL_UINT16(2, waypointCount());

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "\r\n# Mission Control Waypoints [wp]\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "#wp 2 valid\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(
        s_dumpCapture, "wp 0 1 470000000 80000000 50000 0 0 0 0\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(
        s_dumpCapture, "wp 1 8 471000000 81000000 1000 0 0 0 165\r\n"));

    waypointClear();
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    TEST_ASSERT_EQUAL_UINT16(2, waypointCount());
    TEST_ASSERT_TRUE(waypointSlotGet(0, &wp));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_WAYPOINT, wp.action);
    TEST_ASSERT_EQUAL_INT32(470000000, wp.lat);
    TEST_ASSERT_EQUAL_INT32(80000000, wp.lon);
    TEST_ASSERT_EQUAL_INT32(50000, wp.alt);
    TEST_ASSERT_TRUE(waypointSlotGet(1, &wp));
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_ACTION_LAND, wp.action);
    TEST_ASSERT_EQUAL_INT32(471000000, wp.lat);
    TEST_ASSERT_EQUAL_INT32(81000000, wp.lon);
    TEST_ASSERT_EQUAL_INT32(1000, wp.alt);
    TEST_ASSERT_EQUAL_UINT8(NAV_WP_FLAG_LAST, wp.flag);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_fw_approach_round_trip(void)
{
    static const char *const prefixes[] = { "fwapproach " };
    const navFwAutolandApproach_t *approach;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("fwapproach 0 1000 500 1 -90 90 1\r\n");
    feedText("fwapproach 8 -200 -100 0 10 -20 0\r\n");
    processAll();

    approach = fwAutolandApproach(0);
    TEST_ASSERT_NOT_NULL(approach);
    TEST_ASSERT_EQUAL_INT32(1000, approach->approachAlt);
    TEST_ASSERT_EQUAL_INT32(500, approach->landAlt);
    TEST_ASSERT_EQUAL_UINT8(FW_AUTOLAND_APPROACH_DIRECTION_RIGHT,
                            approach->approachDirection);
    TEST_ASSERT_TRUE(approach->isSeaLevelRef);

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture,
                                "\r\n# Fixed Wing Approach\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(
        s_dumpCapture, "fwapproach 0 1000 500 1 -90 90 1\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(
        s_dumpCapture, "fwapproach 8 -200 -100 0 10 -20 0\r\n"));

    resetFwAutolandApproach(-1);
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    approach = fwAutolandApproach(0);
    TEST_ASSERT_NOT_NULL(approach);
    TEST_ASSERT_EQUAL_INT32(1000, approach->approachAlt);
    TEST_ASSERT_EQUAL_INT32(500, approach->landAlt);
    TEST_ASSERT_EQUAL_UINT8(FW_AUTOLAND_APPROACH_DIRECTION_RIGHT,
                            approach->approachDirection);
    TEST_ASSERT_EQUAL_INT16(-90, approach->landApproachHeading1);
    TEST_ASSERT_EQUAL_INT16(90, approach->landApproachHeading2);
    TEST_ASSERT_TRUE(approach->isSeaLevelRef);
    approach = fwAutolandApproach(8);
    TEST_ASSERT_NOT_NULL(approach);
    TEST_ASSERT_EQUAL_INT32(-200, approach->approachAlt);
    TEST_ASSERT_EQUAL_INT32(-100, approach->landAlt);
    TEST_ASSERT_EQUAL_UINT8(FW_AUTOLAND_APPROACH_DIRECTION_LEFT,
                            approach->approachDirection);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_osd_layout_round_trip(void)
{
    static const char *const prefixes[] = { "osd_layout " };
    uint16_t position;
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("osd_layout 1 5 7 8 V\r\n");
    feedText("osd_layout 1 5 9 10\r\n");
    feedText("osd_layout 2 6 11 12 H\r\n");
    processAll();

    position = osdLayouts()->item_pos[1][5];
    TEST_ASSERT_EQUAL_UINT8(9, OSD_X(position));
    TEST_ASSERT_EQUAL_UINT8(10, OSD_Y(position));
    TEST_ASSERT_TRUE((position & OSD_VISIBLE_FLAG) != 0);
    position = osdLayouts()->item_pos[2][6];
    TEST_ASSERT_EQUAL_UINT8(11, OSD_X(position));
    TEST_ASSERT_EQUAL_UINT8(12, OSD_Y(position));
    TEST_ASSERT_FALSE((position & OSD_VISIBLE_FLAG) != 0);

    len = captureFullDump();
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "\r\n# OSD [osd_layout]\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "osd_layout 1 5 9 10 V\r\n"));
    TEST_ASSERT_NOT_NULL(strstr(s_dumpCapture, "osd_layout 2 6 11 12 H\r\n"));

    osdLayoutsReset();
    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, prefixes,
                        sizeof(prefixes) / sizeof(prefixes[0]));

    position = osdLayouts()->item_pos[1][5];
    TEST_ASSERT_EQUAL_UINT8(9, OSD_X(position));
    TEST_ASSERT_EQUAL_UINT8(10, OSD_Y(position));
    TEST_ASSERT_TRUE((position & OSD_VISIBLE_FLAG) != 0);
    position = osdLayouts()->item_pos[2][6];
    TEST_ASSERT_EQUAL_UINT8(11, OSD_X(position));
    TEST_ASSERT_EQUAL_UINT8(12, OSD_Y(position));
    TEST_ASSERT_FALSE((position & OSD_VISIBLE_FLAG) != 0);
    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
}

static void test_dump_defaults_replay_has_no_errors(void)
{
    int len;

    enterCli();
    fcConsoleStubClearCapture();
    feedText("led 1 0,1::C:2\r\n");
    feedText("color 3 120,200,210\r\n");
    feedText("mode_color 0 1 5\r\n");
    feedText("mmix 0 1500 0 0 0\r\n");
    feedText("set platform_type = MULTIROTOR\r\n");
    feedText("battery_profile 3\r\n");
    feedText("wp 0 1 470000000 80000000 50000 0 0 0 0\r\n");
    feedText("fwapproach 0 1000 500 1 -90 90 1\r\n");
    feedText("osd_layout 1 5 9 10 V\r\n");
    processAll();

    len = captureFullDump();
    feedText("defaults noreboot\r\n");
    processAll();

    fcConsoleStubClearCapture();
    replayCapturedLines(s_dumpCapture, len, NULL, 0);

    TEST_ASSERT_NULL(strstr((const char *)fcConsoleStubCapture(),
                            "### ERROR"));
    TEST_ASSERT_EQUAL_UINT8(2, systemConfig.current_battery_profile_index);
    TEST_ASSERT_TRUE((osdLayouts()->item_pos[1][5] & OSD_VISIBLE_FLAG) != 0);
    TEST_ASSERT_EQUAL_UINT8(
        PLATFORM_MULTIROTOR,
        mixerProfiles[systemConfig.current_mixer_profile_index]
            .mixer_config.platformType);
    TEST_ASSERT_EQUAL_UINT16(1, waypointCount());
}

static void test_cli_frozen_guards_and_config_view(void)
{
    servoMixer_t rule = { 0, INPUT_RC_ROLL, 100, 0, -1 };
    motorMixer_t motor;
    int32_t value = 0;
    uint8_t platformBefore = mixerProfiles[0].mixer_config.platformType;
    uint8_t flapsBefore = mixerProfiles[0].mixer_config.hasFlaps;
    uint16_t previewBefore = mixerProfiles[0].mixer_config.appliedMixerPreset;
    uint16_t transBefore = mixerProfiles[0].mixer_config.switchTransitionTimer;
    uint8_t activePlatformBefore = mixerActivePlatformType();

    enterCli();
    outputConfigMarkBootFrozen();
    paramSetRuntimeGuard(outputParamRuntimeGuard);
    s_testArmed = true;

    fcConsoleStubClearCapture();
    feedText("set servo_pwm_rate = 330\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
        "Output mapping changes require disarmed configuration and reboot"));
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(50, value);

    fcConsoleStubClearCapture();
    feedText("mixer_profile 2\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
        "Output mapping changes require disarmed configuration and reboot"));
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_mixer_profile_index);

    fcConsoleStubClearCapture();
    feedText("smix 0 1 4 50 0 -1\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    fcConsoleStubClearCapture();
    feedText("mmix 0 1500 0 0 0\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());

    fcConsoleStubClearCapture();
    feedText("set motorstop_on_low = 1\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, mixerProfiles[0].mixer_config.motorstopOnLow);

    fcConsoleStubClearCapture();
    feedText("set platform_type = MULTIROTOR\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR"));
    TEST_ASSERT_EQUAL_UINT8(platformBefore,
                            mixerProfiles[0].mixer_config.platformType);
    fcConsoleStubClearCapture();
    feedText("set has_flaps = ON\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR"));
    TEST_ASSERT_EQUAL_UINT8(flapsBefore,
                            mixerProfiles[0].mixer_config.hasFlaps);
    fcConsoleStubClearCapture();
    feedText("set model_preview_type = 42\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR"));
    TEST_ASSERT_EQUAL_UINT16(previewBefore,
                             mixerProfiles[0].mixer_config.appliedMixerPreset);
    fcConsoleStubClearCapture();
    feedText("set mixer_switch_trans_timer = 77\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR"));
    TEST_ASSERT_EQUAL_UINT16(transBefore,
                             mixerProfiles[0].mixer_config.switchTransitionTimer);

    /* Mapping-neutral motor rate is allowed while armed. */
    fcConsoleStubClearCapture();
    feedText("set motor_pwm_rate = 400\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("motor_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(400, value);

    s_testArmed = false;

    fcConsoleStubClearCapture();
    feedText("mmix 0 1500 0 0 0\r\n");
    processAll();
    TEST_ASSERT_TRUE(motorMixerGet(0, &motor));
    TEST_ASSERT_EQUAL_INT32(98304, motor.throttle);
    TEST_ASSERT_EQUAL_UINT8(1, motorMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, motorMixerRuleCount());

    fcConsoleStubClearCapture();
    feedText("smix 0 1 4 50 0 -1\r\n");
    processAll();
    TEST_ASSERT_TRUE(servoMixerGet(0, &rule));
    TEST_ASSERT_EQUAL_UINT8(1, rule.targetChannel);
    TEST_ASSERT_EQUAL_UINT8(1, servoMixerConfigRuleCount());
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    fcConsoleStubClearCapture();
    feedText("smix\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "smix 0 1 4 50 0 -1\r\n"));

    fcConsoleStubClearCapture();
    feedText("mixer_profile 2\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    fcConsoleStubClearCapture();
    feedText("mixer_profile 1\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(0, systemConfig.current_mixer_profile_index);
    TEST_ASSERT_EQUAL_UINT8(0, mixerLoadTable());

    fcConsoleStubClearCapture();
    feedText("set feature_led_strip = 0\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("feature_led_strip", &value));
    TEST_ASSERT_EQUAL_INT32(0, value);
    TEST_ASSERT_TRUE(outputModelBootSnapshot()->bootLedStripEnabled);

    fcConsoleStubClearCapture();
    feedText("set servo_pwm_rate = 330\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("servo_pwm_rate", &value));
    TEST_ASSERT_EQUAL_INT32(330, value);
    TEST_ASSERT_EQUAL_UINT32(50u, outputModelBootSnapshot()->bootServoPwmRateHz);

    fcConsoleStubClearCapture();
    feedText("set motor_pwm_protocol = 2\r\n");
    processAll();
    TEST_ASSERT_TRUE(paramGet("motor_pwm_protocol", &value));
    TEST_ASSERT_EQUAL_INT32(2, value);
    TEST_ASSERT_EQUAL_UINT8(0u, outputModelBootSnapshot()->bootMotorPwmProtocol);

    fcConsoleStubClearCapture();
    feedText("set motorstop_on_low = 1\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1,
                            mixerProfiles[0].mixer_config.motorstopOnLow);

    fcConsoleStubClearCapture();
    feedText("set platform_type = MULTIROTOR\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR,
                            mixerProfiles[0].mixer_config.platformType);
    TEST_ASSERT_EQUAL_UINT8(activePlatformBefore, mixerActivePlatformType());
    fcConsoleStubClearCapture();
    feedText("set has_flaps = ON\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(1, mixerProfiles[0].mixer_config.hasFlaps);
    fcConsoleStubClearCapture();
    feedText("set model_preview_type = 42\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT16(42,
                             mixerProfiles[0].mixer_config.appliedMixerPreset);
    fcConsoleStubClearCapture();
    feedText("set mixer_switch_trans_timer = 77\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT16(77,
                             mixerProfiles[0].mixer_config.switchTransitionTimer);
    TEST_ASSERT_EQUAL_UINT8(activePlatformBefore, mixerActivePlatformType());

    /* Reboot materializes the accepted config view. */
    outputConfigTestSetBootFrozen(false);
    paramSetRuntimeGuard(NULL);
    TEST_ASSERT_TRUE(outputModelBootResolve());
    TEST_ASSERT_EQUAL_UINT32(330u, outputModelBootSnapshot()->bootServoPwmRateHz);
    TEST_ASSERT_EQUAL_UINT8(2u, outputModelBootSnapshot()->bootMotorPwmProtocol);
    TEST_ASSERT_FALSE(outputModelBootSnapshot()->bootLedStripEnabled);
    TEST_ASSERT_EQUAL_UINT8(1u, motorMixerRuleCount());
    TEST_ASSERT_EQUAL_UINT8(1u, mixerLoadTable());
    TEST_ASSERT_EQUAL_UINT8(PLATFORM_MULTIROTOR, mixerActivePlatformType());
}

static void test_timer_output_mode_cli(void)
{
    uint8_t timerCount = outputModelVirtualTimerCount();
    char cmd[64];
    char line[64];
    const char *capture;

    TEST_ASSERT_TRUE(timerCount > 1u);
    enterCli();
    fcConsoleStubClearCapture();
    feedText("timer_output_mode\r\n");
    processAll();
    capture = (const char *)fcConsoleStubCapture();
    for (uint8_t i = 0u; i < timerCount; ++i) {
        snprintf(line, sizeof(line), "timer_output_mode %u AUTO\r\n",
                 (unsigned)i);
        TEST_ASSERT_NOT_NULL(strstr(capture, line));
    }

    fcConsoleStubClearCapture();
    feedText("timer_output_mode 1 motors\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "timer_output_mode 1 MOTORS\r\n"));

    fcConsoleStubClearCapture();
    feedText("timer_output_mode 1\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "timer_output_mode 1 MOTORS\r\n"));

    fcConsoleStubClearCapture();
    feedText("timer_output_mode 1 BOGUS\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: Parse error\r\n"));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));

    snprintf(cmd, sizeof(cmd), "timer_output_mode %u AUTO\r\n",
             (unsigned)timerCount);
    fcConsoleStubClearCapture();
    feedText(cmd);
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: Parse error\r\n"));

    outputConfigMarkBootFrozen();
    s_testArmed = true;
    fcConsoleStubClearCapture();
    feedText("timer_output_mode 1 LED\r\n");
    processAll();
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "### ERROR: unavailable\r\n"));
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_MOTORS,
                            timerOutputModeConfigGet(1u));
    s_testArmed = false;
    outputConfigTestSetBootFrozen(false);

    fcConsoleStubClearCapture();
    feedText("timer_output_mode 1 LED\r\n");
    processAll();
    TEST_ASSERT_EQUAL_UINT8(TIMER_OUTPUT_MODE_LED,
                            timerOutputModeConfigGet(1u));
    TEST_ASSERT_NOT_NULL(strstr((const char *)fcConsoleStubCapture(),
                                "timer_output_mode 1 LED\r\n"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_uart_cli_enters_on_hash_and_banner_goes_to_uart);
    RUN_TEST(test_uart_cli_enters_after_hash_crlf);
    RUN_TEST(test_uart_cli_enters_after_hash_with_trailing_bytes);
    RUN_TEST(test_uart_cli_keeps_its_msp_parser_disabled);
    RUN_TEST(test_hash_inside_msp_payload_is_not_cli);
    RUN_TEST(test_uart_cli_keeps_other_msp_ports_functional);
    RUN_TEST(test_only_one_cli_session_is_active);
    RUN_TEST(test_console_drains_128_bytes_per_slot);
    RUN_TEST(test_console_accepts_67_byte_hil_frame_in_one_slot);
    RUN_TEST(test_hil_reply_dropped_whole_when_ring_full);
    RUN_TEST(test_console_and_uart_msp_do_not_share_state);
    RUN_TEST(test_entry_waits_for_100ms_quiet);
    RUN_TEST(test_empty_enter_produces_nothing);
    RUN_TEST(test_backspace_echo_then_help);
    RUN_TEST(test_ctrl_d_exits_from_empty_line);
    RUN_TEST(test_ctrl_l_clears_screen_and_keeps_buffer);
    RUN_TEST(test_tab_completion_unique);
    RUN_TEST(test_tab_completion_no_match);
    RUN_TEST(test_help_lists_all_commands_in_order);
    RUN_TEST(test_soft_pwm_command_absent);
    RUN_TEST(test_version_command);
    RUN_TEST(test_boot_command_unavailable);
    RUN_TEST(test_status_command);
    RUN_TEST(test_status_prints_each_producible_reason);
    RUN_TEST(test_status_reports_registered_rates);
    RUN_TEST(test_status_reports_waiting_for_gps_fix);
    RUN_TEST(test_status_omits_waiting_for_gps_fix_without_blocker);
    RUN_TEST(test_status_omits_waiting_for_gps_fix_without_nav_flag);
    RUN_TEST(test_mode_command_reports_fields);
    RUN_TEST(test_mode_command_reports_active_arm_and_status);
    RUN_TEST(test_pid_lists_all_axes);
    RUN_TEST(test_pid_lists_one_axis);
    RUN_TEST(test_pid_rejects_unknown_axis);
    RUN_TEST(test_wp_empty_list);
    RUN_TEST(test_wp_lists_a_two_point_mission);
    RUN_TEST(test_wp_reset_clears_the_list);
    RUN_TEST(test_wp_save_reset_load_restores_the_mission);
    RUN_TEST(test_wp_unknown_subcommand_does_nothing);
    RUN_TEST(test_sensors_absent_devices);
    RUN_TEST(test_sensors_present_imu_reports_values_and_age);
    RUN_TEST(test_sensors_present_baro_reports_pressure_and_temperature);
    RUN_TEST(test_sensors_present_mag_reports_axes);
    RUN_TEST(test_sensors_hides_stale_values_after_device_loss);
    RUN_TEST(test_sensors_reports_imu_sample_count);
    RUN_TEST(test_sensors_reports_imu_soak_metrics);
    RUN_TEST(test_i2cscan_lists_acknowledging_addresses);
    RUN_TEST(test_i2cscan_rejects_request_while_pending);
    RUN_TEST(test_i2cscan_pending_is_dropped_when_cli_exits);
    RUN_TEST(test_i2cread_parses_args_and_rejects_bad_length);
    RUN_TEST(test_tasks_shows_average_not_instantaneous);
    RUN_TEST(test_tasks_reports_averaged_cpu);
    RUN_TEST(test_status_reports_measured_system_load);
    RUN_TEST(test_exit_command);
    RUN_TEST(test_stub_sweep);
    RUN_TEST(test_calib_status_idle);
    RUN_TEST(test_calib_accel_refused_without_sample);
    RUN_TEST(test_calib_abort_not_running);
    RUN_TEST(test_calib_invalid_argument);
    RUN_TEST(test_safehome_cli_lists_and_writes);
    RUN_TEST(test_safehome_cli_reset_is_idempotent);
    RUN_TEST(test_safehome_dump_diff_round_trip);
    RUN_TEST(test_dump_led_round_trip);
    RUN_TEST(test_dump_mmix_round_trip);
    RUN_TEST(test_dump_mixer_config_round_trip);
    RUN_TEST(test_dump_battery_profile_round_trip);
    RUN_TEST(test_get_and_set_throttle_profile_settings);
    RUN_TEST(test_set_throttle_settings_rejects_bad_values);
    RUN_TEST(test_get_and_set_motor_poles_and_motorstop);
    RUN_TEST(test_dump_waypoint_round_trip);
    RUN_TEST(test_dump_fw_approach_round_trip);
    RUN_TEST(test_dump_osd_layout_round_trip);
    RUN_TEST(test_dump_defaults_replay_has_no_errors);
    RUN_TEST(test_unknown_command);
    RUN_TEST(test_aux_lists_twelve_conditions);
    RUN_TEST(test_aux_writes_condition);
    RUN_TEST(test_aux_accepts_legacy_state_suffix);
    RUN_TEST(test_aux_invalid_argument_clears_slot);
    RUN_TEST(test_aux_operator_get_and_set);
    RUN_TEST(test_mixer_lists_sixteen_rows);
    RUN_TEST(test_mixer_empty_table_prints_nothing);
    RUN_TEST(test_mmix_round_trip_unit_chain);
    RUN_TEST(test_mmix_reset_clears_throttle_only);
    RUN_TEST(test_mmix_rejects_out_of_range);
    RUN_TEST(test_motor_sets_and_reads_back);
    RUN_TEST(test_aux_marks_active_slot);
    RUN_TEST(test_smix_writes_and_lists_effective_rules);
    RUN_TEST(test_smix_rejects_invalid_rules);
    RUN_TEST(test_smix_reset_clears_rules);
    RUN_TEST(test_servo_lists_sixteen_slots);
    RUN_TEST(test_servo_writes_slot_and_reset_restores_defaults);
    RUN_TEST(test_servo_rejects_invalid_slots);
    RUN_TEST(test_mode_reports_active_boxes_by_name);
    RUN_TEST(test_pitot_reports_air_sensor_state);
    RUN_TEST(test_serial_command_lists_ports);
    RUN_TEST(test_serial_command_accepts_wire_only_function);
    RUN_TEST(test_serial_command_frozen_guard_and_readback);
    RUN_TEST(test_cli_frozen_guards_and_config_view);
    RUN_TEST(test_ble_command_status);
    RUN_TEST(test_ble_command_enable_disable_aliases);
    RUN_TEST(test_ble_command_rejects_invalid_argument);
    RUN_TEST(test_ble_command_reports_refused_enable);
    RUN_TEST(test_resource_lists_pins);
    RUN_TEST(test_resource_lp_tx_is_claimed);
    RUN_TEST(test_resource_commands_do_not_mutate_state);
    RUN_TEST(test_resource_motor_domain);
    RUN_TEST(test_resource_output_candidate_active_map);
    RUN_TEST(test_resource_uses_allocation_index_for_gapped_outputs);
    RUN_TEST(test_resource_single_pin);
    RUN_TEST(test_resource_invalid_argument);
    RUN_TEST(test_rx_reports_ibus_snapshot);
    RUN_TEST(test_rx_reports_jetiexbus_provider);
    RUN_TEST(test_rx_reports_none_provider);
    RUN_TEST(test_map_print_parse_round_trip);
    RUN_TEST(test_map_arbitrary_aert_permutations);
    RUN_TEST(test_map_usage_and_rejects);
    RUN_TEST(test_msp_channel_map_and_cli_map_share_channel_map);
    RUN_TEST(test_rxrange_write_print_and_reset);
    RUN_TEST(test_rxrange_rejects_invalid_entries);
    RUN_TEST(test_diff_skips_default_map_and_rxrange);
    RUN_TEST(test_line_overflow_is_ignored);
    RUN_TEST(test_msp_v1_reply_unchanged);
    RUN_TEST(test_msp_v2_request_replies_in_v2);
    RUN_TEST(test_msp_v2_command_reply_reparses);
    RUN_TEST(test_msp_oversized_v1_reply_switches_to_v2);
    RUN_TEST(test_msp_led_strip_config_ex_reply_crc);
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
    RUN_TEST(test_get_name_reports_craft_name);
    RUN_TEST(test_set_name_stores_and_get_reads_back);
    RUN_TEST(test_set_name_leading_space_quoted_round_trip);
    RUN_TEST(test_get_substring_match);
    RUN_TEST(test_get_enum_parameter_prints_allowed_values);
    RUN_TEST(test_acceptance_gpssats_is_registered);
    RUN_TEST(test_gpssats_rejects_non_ublox);
    RUN_TEST(test_gpssats_rejects_closed_port);
    RUN_TEST(test_gpssats_empty_table_prints_header_only);
    RUN_TEST(test_gpssats_prints_two_entries_in_inav_format);
    RUN_TEST(test_gpspassthrough_starts_task_and_stops_console);
    RUN_TEST(test_gpspassthrough_unavailable_when_port_closed);
    RUN_TEST(test_gpspassthrough_unavailable_when_task_start_fails);
    RUN_TEST(test_gps_passthrough_step_forwards_one_byte_each_way);
    RUN_TEST(test_gps_get_text_matches_inav);
    RUN_TEST(test_gps_set_names_and_bounds);
    RUN_TEST(test_enum_value_names_match_port_config);
    RUN_TEST(test_get_all_parameters);
    RUN_TEST(test_get_unknown_parameter);
    RUN_TEST(test_set_parameter_and_get_back);
    RUN_TEST(test_set_with_spaces_succeeds);
    RUN_TEST(test_set_no_equals_behaves_like_get);
    RUN_TEST(test_set_enum_name);
    RUN_TEST(test_set_serialrx_provider_jetiexbus_name);
    RUN_TEST(test_set_servo_protocol_enum);
    RUN_TEST(test_set_report_cell_voltage);
    RUN_TEST(test_dump_reports_airmode_enum_name);
    RUN_TEST(test_pid_type_cli_round_trip_and_dump);
    RUN_TEST(test_set_out_of_range);
    RUN_TEST(test_set_unknown_name);
    RUN_TEST(test_feature_list_names);
    RUN_TEST(test_feature_prints_enabled_names);
    RUN_TEST(test_feature_toggle_led_strip);
    RUN_TEST(test_feature_prints_empty_enabled_list);
    RUN_TEST(test_feature_plus_beeper_keeps_extensions);
    RUN_TEST(test_feature_fw_launch_round_trip);
    RUN_TEST(test_feature_unknown_name_changes_nothing);
    RUN_TEST(test_led_color_round_trip);
    RUN_TEST(test_set_without_argument_lists_settings);
    RUN_TEST(test_set_star_lists_full_values);
    RUN_TEST(test_logic_gvar_adjrange_commands);
    RUN_TEST(test_dump_round_trip_restores_blocks);    RUN_TEST(test_dump_master_skeleton);
    RUN_TEST(test_dump_showdefaults_marks_changed_values);
    RUN_TEST(test_dump_scope_selectors_accepted);
    RUN_TEST(test_dump_unknown_scope_rejected);
    RUN_TEST(test_diff_without_changes);
    RUN_TEST(test_diff_lists_only_changed_values);
    RUN_TEST(test_diff_showdefaults_marks_changed_values);
    RUN_TEST(test_diff_scope_selectors_accepted);
    RUN_TEST(test_diff_unknown_scope_rejected);
    RUN_TEST(test_defaults_resets_and_requests_reboot);
    RUN_TEST(test_defaults_noreboot_stays_in_cli);
    RUN_TEST(test_save_persists_and_requests_reboot);
    RUN_TEST(test_msp_set_reboot_requests_console_reset);
    RUN_TEST(test_save_forces_after_recent_auto_save);
    RUN_TEST(test_save_failure_reports_error_and_stays_in_cli);
    RUN_TEST(test_set_rejects_inverted_throttle_pair);
    RUN_TEST(test_set_throttle_pair_restore_then_fix);
    RUN_TEST(test_set_min_command_range_still_rejects);
    RUN_TEST(test_timer_output_mode_cli);
    return UNITY_END();
}
#endif
