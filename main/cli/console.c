/*
 * iNav-compatible console router: CLI line editor plus MSP framing.
 *
 * Contract: docs/fc/components/p2-console-router.md (segment P2a).
 * Literals are taken from docs/fc/evidence/P2/inav-cli-facts.md.
 */

#include "console.h"

#include "config/param.h"
#include "config/port_config.h"
#include "control/mixer.h"
#include "fc/rc_modes.h"
#include "config/storage.h"
#include "hal_console.h"
#include "hal_i2c.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "pwm/pwm_output.h"
#include "sched/scheduler.h"
#include "sensors/calibration.h"
#include "sensors/driver_registry.h"
#include "sensors/sensor_bus.h"
#include "rx/rx.h"
#include "../protocol/ibus/ibus_slave.h"
#include "../protocol/msp/msp_fc.h"
#include "../protocol/msp/msp_protocol.h"
#include "../protocol/msp/msp_sensor.h"

/*
 * Some host targets compile this file without linking nav/waypoint.c, so the
 * N4 symbol is referenced weakly. Firmware links the strong definition.
 */
extern uint16_t waypointCount(void) __attribute__((weak));

/* Host console targets do not link the output layer. */
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern bool rcOutputRearmRequired(void) __attribute__((weak));
extern uint8_t pwmOutputGetPulses(uint16_t *out, uint8_t maxChannels)
    __attribute__((weak));

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef P2_FW_NAME
#define P2_FW_NAME     "INAV"
#endif
#ifndef P2_FW_VERSION
#define P2_FW_VERSION  "8.0.0"
#endif
#ifndef P2_BUILD_DATE
#define P2_BUILD_DATE  "2026-01-01"
#endif
#ifndef P2_BUILD_TIME
#define P2_BUILD_TIME  "00:00:00"
#endif
#ifndef P2_GIT_REV
#define P2_GIT_REV     "test"
#endif
#ifndef P2_COMPILER
#define P2_COMPILER    "test"
#endif
#ifndef P2_TARGET_NAME
#include "target_config.h"
#define P2_TARGET_NAME TARGET_NAME
#endif

#define LINE_MAX            64
#define LINE_DATA_MAX       (LINE_MAX - 1)
#define MAX_COMMANDS        72
#define MAX_ARGS            8
#define CLI_ENTRY_QUIET_MS  100U

#define CLI_BANNER \
    "\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n"
#define CLI_PROMPT          "\r\n# "
#define CLI_EXIT_TEXT \
    "\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting"
#define CLI_UNKNOWN \
    "### ERROR: Unknown command, try 'help'"
#define CLI_UNAVAILABLE \
    "### ERROR: unavailable\r\n"

typedef struct {
    const char *name;
    consoleCmdFn fn;
    const char *help;
} consoleCmd_t;

typedef struct {
    const char *name;
    consoleCmdFn fn;
    const char *help;
} consoleCmdDef_t;

static consoleCmd_t s_cmds[MAX_COMMANDS];
static int s_cmdCount;
static char s_line[LINE_MAX];
static uint8_t s_lineLen;
static consoleMode_t s_mode;
static bool s_cliPending;
static bool s_promptPending;
static bool s_promptRedraw;
static bool s_resetRequested;
static uint32_t s_lastByteMs;
static uint32_t s_errors;
static outputMode_t s_modeOutputMode = OUTPUT_MODE_MANUAL;
static bool s_modeNavValid;
static bool s_modeAttitudeValid;

/* P2b streaming dump/diff state (contract section 4.8). */
static bool s_dumpActive;
static bool s_dumpIsDiff;
static bool s_dumpShowDefaults;
static unsigned s_dumpIndex;
static uint8_t s_dumpStage;

static bool cmdHelp(int argc, char **argv);
static bool cmdVersion(int argc, char **argv);
static bool cmdStatus(int argc, char **argv);
static bool cmdPid(int argc, char **argv);
static bool cmdWp(int argc, char **argv);
static bool asciiEqualsIgnoreCase(const char *a, const char *b);
static bool cmdExit(int argc, char **argv);
static bool cmdStub(int argc, char **argv);
static bool cmdGet(int argc, char **argv);
static bool cmdSet(int argc, char **argv);
static bool cmdDump(int argc, char **argv);
static bool cmdDiff(int argc, char **argv);
static bool cmdDefaults(int argc, char **argv);
static bool cmdSave(int argc, char **argv);
static bool cmdSerial(int argc, char **argv);
#ifndef CONSOLE_NO_SENSOR_TASKS
static bool cmdRx(int argc, char **argv);
#endif
static bool cmdCalib(int argc, char **argv);
static bool cmdPitot(int argc, char **argv);
static bool cmdAux(int argc, char **argv);
static bool cmdMixer(int argc, char **argv);
static bool cmdMode(int argc, char **argv);
#ifndef CONSOLE_NO_SENSOR_TASKS
static bool cmdSensors(int argc, char **argv);
static bool cmdTasks(int argc, char **argv);
static bool cmdI2cScan(int argc, char **argv);
#endif
static void handleMsp(void);

static const consoleCmdDef_t s_defaultCommands[] = {
    { "adjrange", cmdStub, " - configure adjustment ranges" },
    { "assert", cmdStub, " - " },
    { "aux", cmdAux,
      " - configure modes\r\n\t"
      "[<index> <permanentId> <auxChannel> <start> <end>]\r\n\t"
      "[operator [OR|AND]]" },
    { "batch", cmdStub, " - start or end a batch of commands\r\n\tstart | end" },
    { "beeper", cmdStub, " - turn on/off beeper\r\n\tlist\r\n\t<+|->[name]" },
    { "bind_rx", cmdStub, " - initiate binding for RX SPI or SRXL2" },
    { "bootlog", cmdStub, " - show boot events" },
    { "calib", cmdCalib,
      " - run sensor calibration\r\n\t[accel|gyro|abort|status]" },
    { "color", cmdStub, " - configure colors" },
    { "mode_color", cmdStub, " - configure mode and special colors" },
    { "cli_delay", cmdStub, " - CLI Delay\r\n\tDelay in ms" },
    { "defaults", cmdDefaults, " - reset to defaults and reboot" },
    { "dfu", cmdStub, " - DFU mode on reboot" },
    { "diff", cmdDiff,
      " - list configuration changes from default\r\n\t"
      "[master|battery_profile|profile|rates|all] {showdefaults}" },
    { "dump", cmdDump,
      " - dump configuration\r\n\t"
      "[master|battery_profile|profile|rates|all] {showdefaults}" },
    { "eleres_bind", cmdStub, "" },
    { "exit", cmdExit, "" },
    { "feature", cmdStub, " - configure features\r\n\tlist\r\n\t<+|->[name]" },
    { "blackbox", cmdStub,
      " - configure blackbox fields\r\n\tlist\r\n\t<+|->[name]" },
    { "flash_erase", cmdStub, " - erase flash chip" },
    { "flash_info", cmdStub, " - show flash chip info" },
    { "flash_read", cmdStub, "\r\n\t<length> <address>" },
    { "flash_write", cmdStub, "\r\n\t<address> <message>" },
    { "fwapproach", cmdStub, " - Fixed Wing Approach Settings" },
    { "get", cmdGet, " - get variable value\r\n\t[name]" },
    { "gpspassthrough", cmdStub, " - passthrough gps to serial" },
    { "help", cmdHelp, "" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "i2cscan", cmdI2cScan, " - scan the I2C bus for devices" },
#endif
    { "led", cmdStub, " - configure leds" },
    { "ledpinpwm", cmdStub,
      " - start/stop PWM on LED pin, 0..100 duty ratio\r\n\t[<value>]\r\n" },
    { "map", cmdStub, " - configure rc channel order\r\n\t[<map>]" },
    { "memory", cmdStub, " - view memory usage" },
    { "mixer", cmdMixer,
      " - show the 16-servo mixer table\r\n\t"
      "<target> <source> <rate> <speed> <condition> <pulse>" },
    { "mmix", cmdStub, " - custom motor mixer" },
    { "mode", cmdMode,
      " - show output mode, validity, arm and active modes" },
    { "motor", cmdStub, " - get/set motor\r\n\t<index> [<value>]" },
    { "msc", cmdStub, " - switch into msc mode" },
    { "play_sound", cmdStub, "\r\n\t[<index>]\r\n" },
    { "profile", cmdStub, " - change profile\r\n\t[<index>]" },
    { "battery_profile", cmdStub, " - change battery profile\r\n\t[<index>]" },
    { "mixer_profile", cmdStub, " - change mixer profile\r\n\t[<index>]" },
    { "resource", cmdStub, " - view currently used resources" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "rx", cmdRx,
      " - show receiver provider, link state and channels" },
#endif
    { "rxrange", cmdStub, " - configure rx channel ranges" },
    { "safehome", cmdStub, " - safe home list" },
    { "save", cmdSave, " - save and reboot" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "sensors", cmdSensors, " - show sensor status" },
#endif
    { "serial", cmdSerial, " - configure serial ports" },
    { "serialpassthrough", cmdStub,
      " - passthrough serial data to port\r\n\t"
      "<id> [baud] [mode] : passthrough to serial" },
    { "servo", cmdStub, " - configure servos" },
    { "logic", cmdStub,
      " - configure logic conditions\r\n\t"
      "<rule> <enabled> <activatorId> <operation> <operand A type> "
      "<operand A value> <operand B type> <operand B value> <flags>\r\n"
      "\treset\r\n" },
    { "gvar", cmdStub,
      " - configure global variables\r\n\t"
      "<gvar> <default> <min> <max>\r\n\treset\r\n" },
    { "pid", cmdPid,
      " - show PID controller gains\r\n\t[roll|pitch|yaw]" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "pitot", cmdPitot,
      " - show MSP pitot pressure, temperature, age and counters" },
#endif
    { "osd_custom_elements", cmdStub,
      " - configurable OSD custom elements\r\n\t"
      "<#> <part0 type> <part0 value> <part1 type> <part1 value> "
      "<part2 type> <part2 value> <visibility type> <visibility value> "
      "<text>\r\n" },
    { "set", cmdSet, " - change setting\r\n\t[<name>=<value>]" },
    { "smix", cmdStub,
      " - servo mixer\r\n\t"
      "<rule> <servo> <source> <rate> <speed> <conditionId>\r\n\treset\r\n" },
    { "sd_info", cmdStub, " - sdcard info" },
    { "status", cmdStatus, " - show status" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "tasks", cmdTasks, " - show task stats" },
#endif
    { "temp_sensor", cmdStub, " - change temp sensor settings" },
    { "version", cmdVersion, " - show version" },
    { "wp", cmdWp, " - waypoint list" },
    { "osd_layout", cmdStub,
      " - get or set the layout of OSD items\r\n\t"
      "[<layout> [<item> [<col> <row> [<visible>]]]]" },
    { "timer_output_mode", cmdStub,
      " - get or set the outputmode for a given timer.\r\n\t"
      "[<timer> [<AUTO|MOTORS|SERVOS>]]" },
};

static void writeStr(const char *text)
{
    (void)consoleWrite((const uint8_t *)text, (int)strlen(text));
}

static char lowerAscii(char c)
{
    if (c >= 'A' && c <= 'Z') {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

static bool prefixMatches(const char *text, const char *prefix, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (lowerAscii(text[i]) != lowerAscii(prefix[i])) {
            return false;
        }
    }
    return true;
}

static bool commandMatches(const char *line, const char *name)
{
    size_t len = strlen(name);

    if (!prefixMatches(line, name, len)) {
        return false;
    }
    return line[len] == '\0' || line[len] == ' ' || line[len] == '\t';
}

static void writeVersion(const char *prefix)
{
    char text[192];
    int n = snprintf(text, sizeof(text), "%s%s/%s %s %s / %s (%s)\r\n",
                     prefix, P2_FW_NAME, P2_TARGET_NAME, P2_FW_VERSION,
                     P2_BUILD_DATE, P2_BUILD_TIME, P2_GIT_REV);
    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
    n = snprintf(text, sizeof(text), "%sGCC-%s\r\n", prefix, P2_COMPILER);
    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
}

static bool cmdHelp(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    for (int i = 0; i < s_cmdCount; i++) {
        writeStr(s_cmds[i].name);
        writeStr(s_cmds[i].help);
        writeStr("\r\n");
    }
    return true;
}

static bool cmdVersion(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    writeVersion("# ");
    return true;
}

static bool cmdStatus(int argc, char **argv)
{
    char text[128];

    (void)argc;
    (void)argv;
    writeVersion("");
    snprintf(text, sizeof(text), "System Uptime: %lu seconds\r\n",
             (unsigned long)(platformMillis() / 1000U));
    writeStr(text);
    writeStr("System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, "
             "System rate: 0\r\n");
    writeStr("Arming disabled flags:\r\n");
    return true;
}

#define PID_AXIS_COUNT 3

static const char *const s_pidAxisNames[PID_AXIS_COUNT] = {
    "roll", "pitch", "yaw"
};

static const char *const s_pidGainNames[PID_AXIS_COUNT][3] = {
    { "pid_roll_kp", "pid_roll_ki", "pid_roll_kd" },
    { "pid_pitch_kp", "pid_pitch_ki", "pid_pitch_kd" },
    { "pid_yaw_kp", "pid_yaw_ki", "pid_yaw_kd" }
};

/*
 * Control falls back to these values when a pid_* parameter is absent
 * (control.c CONTROL_DEFAULT_*_KP/KI/KD_Q16). The host console fixture omits
 * the pid entries from its defaults table, so the CLI uses the same fallback.
 */
static const int32_t s_pidDefaultGains[PID_AXIS_COUNT][3] = {
    { 3277, 6554, 0 },
    { 3277, 6554, 0 },
    { 19661, 6554, 0 }
};

static bool cmdPid(int argc, char **argv)
{
    char line[64];
    int first = 0;
    int last = PID_AXIS_COUNT - 1;
    bool all = true;

    if (argc > 1) {
        int axis = -1;

        for (int i = 0; i < PID_AXIS_COUNT; ++i) {
            if (asciiEqualsIgnoreCase(argv[1], s_pidAxisNames[i])) {
                axis = i;
                break;
            }
        }
        if (axis < 0) {
            writeStr("### ERROR: Invalid PID axis\r\n");
            return false;
        }
        first = axis;
        last = axis;
        all = false;
    }

    if (all) {
        int n = snprintf(line, sizeof(line), "%-6s %6s %6s %6s\r\n",
                         "axis", "P", "I", "D");

        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }

    for (int axis = first; axis <= last; ++axis) {
        int32_t kp = 0;
        int32_t ki = 0;
        int32_t kd = 0;
        int n;

        if (!paramGet(s_pidGainNames[axis][0], &kp)) {
            kp = s_pidDefaultGains[axis][0];
        }
        if (!paramGet(s_pidGainNames[axis][1], &ki)) {
            ki = s_pidDefaultGains[axis][1];
        }
        if (!paramGet(s_pidGainNames[axis][2], &kd)) {
            kd = s_pidDefaultGains[axis][2];
        }
        n = snprintf(line, sizeof(line), "%-6s %6ld %6ld %6ld\r\n",
                     s_pidAxisNames[axis], (long)kp, (long)ki, (long)kd);
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }

    if (all) {
        int32_t angleKp;

        if (paramGet("angle_kp", &angleKp)) {
            int n = snprintf(line, sizeof(line), "angle_kp %ld\r\n",
                             (long)angleKp);

            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
    }
    return true;
}

static bool cmdWp(int argc, char **argv)
{
    char line[64];
    uint16_t count = (waypointCount != NULL) ? waypointCount() : 0U;
    int n = snprintf(line, sizeof(line), "#wp %u\r\n", (unsigned)count);

    (void)argc;
    (void)argv;
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    writeStr("Waypoint detail listing requires a waypoint getter\r\n");
    return true;
}

static void leaveCli(void)
{
    s_mode = CONSOLE_MODE_IDLE;
    s_cliPending = false;
    s_lineLen = 0;
    s_line[0] = '\0';
    s_promptPending = false;
    s_promptRedraw = false;
    s_resetRequested = true;
}

static bool cmdExit(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    writeStr(CLI_EXIT_TEXT);
    leaveCli();
    return true;
}

static bool cmdStub(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    writeStr(CLI_UNAVAILABLE);
    return false;
}

static bool asciiEqualsIgnoreCase(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (lowerAscii(*a) != lowerAscii(*b)) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

static bool paramNameEquals(const char *a, const char *b)
{
    return asciiEqualsIgnoreCase(a, b);
}

static const char *calibStateName(calibState_t state)
{
    switch (state) {
    case CALIB_GYRO:
        return "gyro";
    case CALIB_ACCEL:
        return "accel";
    case CALIB_MAG:
        return "mag";
    case CALIB_DONE:
        return "done";
    case CALIB_ERROR:
        return "error";
    case CALIB_IDLE:
    default:
        return "idle";
    }
}

static bool cmdCalib(int argc, char **argv)
{
    const char *arg = (argc > 1) ? argv[1] : "status";
    char text[96];

    if (asciiEqualsIgnoreCase(arg, "accel") ||
        asciiEqualsIgnoreCase(arg, "accelcal")) {
        if (calibStart(CALIB_ACCEL)) {
            writeStr("Calibration started: accel\r\n");
            return true;
        }
        writeStr("### ERROR: Calibration refused: ");
        writeStr(calibLastReason());
        writeStr("\r\n");
        return false;
    }

    if (asciiEqualsIgnoreCase(arg, "gyro") ||
        asciiEqualsIgnoreCase(arg, "gyrocal")) {
        if (calibStart(CALIB_GYRO)) {
            writeStr("Calibration started: gyro\r\n");
            return true;
        }
        writeStr("### ERROR: Calibration refused: ");
        writeStr(calibLastReason());
        writeStr("\r\n");
        return false;
    }

    if (asciiEqualsIgnoreCase(arg, "abort")) {
        calibState_t state = calibGetState();

        calibAbort();
        if (state == CALIB_GYRO || state == CALIB_ACCEL) {
            writeStr("Calibration aborted\r\n");
        } else {
            writeStr("Calibration not running\r\n");
        }
        return true;
    }

    if (!asciiEqualsIgnoreCase(arg, "status")) {
        writeStr("### ERROR: Invalid calibration\r\n");
        return false;
    }

    snprintf(text, sizeof(text), "calibration: %s, progress %u%%\r\n",
             calibStateName(calibGetState()), (unsigned)calibGetProgress());
    writeStr(text);
    return true;
}

#ifndef CONSOLE_NO_SENSOR_TASKS
static const char *sensorDeviceName(sensorDevice_t device)
{
    switch (device) {
    case SENSOR_DEVICE_IMU:
        return "IMU";
    case SENSOR_DEVICE_BARO:
        return "baro";
    case SENSOR_DEVICE_MAG:
        return "mag";
    default:
        return "?";
    }
}

static void writeSensorData(sensorDevice_t device)
{
    imuSample_t imu;
    baroSample_t baro;
    magSample_t mag;
    char data[96];
    int n;

    switch (device) {
    case SENSOR_DEVICE_IMU:
        n = sensorBusGetImu(&imu)
                ? snprintf(data, sizeof(data),
                           "accel %d %d %d gyro %d %d %d",
                           (int)imu.ax, (int)imu.ay, (int)imu.az,
                           (int)imu.gx, (int)imu.gy, (int)imu.gz)
                : snprintf(data, sizeof(data), "no sample");
        break;
    case SENSOR_DEVICE_BARO:
        n = sensorBusGetBaro(&baro)
                ? snprintf(data, sizeof(data), "pressure %ld Pa temp %d cC",
                           (long)baro.pressurePa, (int)baro.temperatureCentiC)
                : snprintf(data, sizeof(data), "no sample");
        break;
    case SENSOR_DEVICE_MAG:
        n = sensorBusGetMag(&mag)
                ? snprintf(data, sizeof(data), "mag %d %d %d",
                           (int)mag.mx, (int)mag.my, (int)mag.mz)
                : snprintf(data, sizeof(data), "no sample");
        break;
    default:
        n = snprintf(data, sizeof(data), "?");
        break;
    }
    if (n > 0 && n < (int)sizeof(data)) {
        writeStr(data);
    }
}

static sensorClass_t sensorDeviceClass(sensorDevice_t device)
{
    switch (device) {
    case SENSOR_DEVICE_IMU:
        return SENSOR_CLASS_ACCGYRO;
    case SENSOR_DEVICE_BARO:
        return SENSOR_CLASS_BARO;
    case SENSOR_DEVICE_MAG:
        return SENSOR_CLASS_COMPASS;
    default:
        return SENSOR_CLASS_ACCGYRO;
    }
}

static void writeSensorRow(sensorDevice_t device)
{
    sensorStatus_t status;
    sensorProbeStatus_t probe = SENSOR_PROBE_ABSENT;
    const char *driverName = NULL;
    uint8_t address = 0U;
    uint8_t whoAmI = 0U;
    bool whoAmIValid = false;
    char part[16];
    char addr[8];
    char id[8];
    char age[12];
    char line[96];

    if (!sensorBusGetStatus(device, &status)) {
        return;
    }
    (void)sensorBusProbeStatus(sensorDeviceClass(device), &probe, &address,
                               &whoAmI, &whoAmIValid, &driverName);
    if (driverName != NULL) {
        snprintf(part, sizeof(part), "%s", driverName);
    } else {
        strcpy(part, "unknown");
    }
    if (address != 0U) {
        snprintf(addr, sizeof(addr), "0x%02X", (unsigned)address);
    } else {
        strcpy(addr, "-");
    }
    if (whoAmIValid) {
        snprintf(id, sizeof(id), "0x%02X", (unsigned)whoAmI);
    } else {
        strcpy(id, "-");
    }
    if (status.valid) {
        snprintf(age, sizeof(age), "%lu", (unsigned long)status.ageMs);
    } else {
        strcpy(age, "-");
    }
    snprintf(line, sizeof(line), "%-7s %-10s %-5s %-5s %-11s %-7s %6lu %7s  ",
             sensorDeviceName(device), part, addr, id,
             sensorProbeStatusName(probe), status.present ? "yes" : "no",
             (unsigned long)status.errors, age);
    writeStr(line);
    if (!status.present) {
        writeStr(probe == SENSOR_PROBE_ABSENT ? "absent" : "not usable");
    } else if (!status.valid) {
        writeStr("no sample");
    } else {
        writeSensorData(device);
    }
    writeStr("\r\n");
}

#endif

#ifndef CONSOLE_NO_SENSOR_TASKS
static bool cmdI2cScan(int argc, char **argv)
{
    char line[64];
    unsigned found = 0;

    (void)argc;
    (void)argv;

    /*
     * Read-only enumeration of the active bus: probe each 7-bit address and,
     * when it acknowledges, read up to four bytes starting at register 0x00.
     * No register is written, so a running sensor poll is not disturbed.
     */
    for (unsigned addr = 0x08U; addr <= 0x77U; addr++) {
        uint8_t data[4];
        int n;

        if (!halI2cProbe((uint8_t)addr)) {
            continue;
        }

        if (halI2cRead((uint8_t)addr, 0x00, data, sizeof(data))) {
            n = snprintf(line, sizeof(line), "0x%02X: %02X %02X %02X %02X\r\n",
                         addr, data[0], data[1], data[2], data[3]);
        } else {
            n = snprintf(line, sizeof(line), "0x%02X: --\r\n", addr);
        }
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
        ++found;
    }

    snprintf(line, sizeof(line), "i2cscan: %u device(s)\r\n", found);
    writeStr(line);
    return true;
}

static bool cmdSensors(int argc, char **argv)
{
    sensorStatus_t status;

    (void)argc;
    (void)argv;

    writeStr("Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data\r\n");
    for (uint32_t i = 0U; i < SENSOR_DEVICE_COUNT; i++) {
        writeSensorRow((sensorDevice_t)i);
    }

    if (sensorBusGetStatus(SENSOR_DEVICE_IMU, &status)) {
        char line[64];

        snprintf(line, sizeof(line), "IMU samples: %lu\r\n",
                 (unsigned long)status.samples);
        writeStr(line);
        snprintf(line, sizeof(line), "IMU max gap: %lu us, frozen: %s\r\n",
                 (unsigned long)status.maxGapUs,
                 status.frozen ? "yes" : "no");
        writeStr(line);
    }
    return true;
}

static bool cmdTasks(int argc, char **argv)
{
    char line[96];
    uint32_t count = schedulerTaskCount();

    (void)argc;
    (void)argv;

    writeStr("Task                 Rate  Runs      Overruns  Int(us)  CPU%\r\n");
    for (uint32_t i = 0U; i < count; i++) {
        schedulerTaskInfo_t info;
        uint32_t periodUs;
        uint32_t permille;
        int n;

        if (!schedulerGetTaskInfo(i, &info) || info.name == NULL) {
            continue;
        }
        periodUs = (info.hz != 0U) ? 1000000U / info.hz : 0U;
        permille = (periodUs != 0U)
                       ? (uint32_t)(((uint64_t)info.lastRunUs * 1000U) /
                                    periodUs)
                       : 0U;
        n = snprintf(line, sizeof(line),
                     "%-20s %4lu  %8lu  %8lu  %8lu  %lu.%lu%%\r\n",
                     info.name, (unsigned long)info.hz,
                     (unsigned long)info.runs, (unsigned long)info.overruns,
                     (unsigned long)info.lastIntervalUs,
                     (unsigned long)(permille / 10U),
                     (unsigned long)(permille % 10U));
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }
    return true;
}
#endif

static const paramDef_t *findParam(const char *name)
{
    int count = paramCount();

    for (int i = 0; i < count; ++i) {
        const paramDef_t *p = paramAt(i);

        if (p != NULL && p->name != NULL && paramNameEquals(p->name, name)) {
            return p;
        }
    }
    return NULL;
}

static void writeParamValue(const paramDef_t *p, int32_t value, bool full)
{
    char text[64];
    int n;

    switch (p->type) {
    case PARAM_U8:
        n = snprintf(text, sizeof(text), "%u", (unsigned)(uint8_t)value);
        break;
    case PARAM_U16:
        n = snprintf(text, sizeof(text), "%u", (unsigned)(uint16_t)value);
        break;
    case PARAM_U32:
        n = snprintf(text, sizeof(text), "%u", (unsigned)value);
        break;
    default:
        n = snprintf(text, sizeof(text), "%d", (int)value);
        break;
    }
    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
    if (!full) {
        return;
    }
    n = snprintf(text, sizeof(text), " %d %u", (int)p->min, (unsigned)p->max);
    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
}

static void writeParamRange(const paramDef_t *p)
{
    char text[96];
    int n;

    /*
     * iNav CLI prints names for MODE_LOOKUP and the numeric window otherwise
     * (iNav/6.0/src/main/fc/cli.c:534-556).  The separator is a comma followed
     * by one space, with no trailing comma.
     */
    if (p->enumTable != NULL && p->enumTable->count > 0) {
        bool printed = false;

        writeStr("Allowed values:");
        for (uint16_t i = 0; i < p->enumTable->count; ++i) {
            const char *name = paramEnumValueName(p->enumTable, (int32_t)i);

            if (name == NULL) {
                continue;
            }
            if (printed) {
                writeStr(",");
            }
            writeStr(" ");
            writeStr(name);
            printed = true;
        }
        writeStr("\r\n");
        return;
    }

    n = snprintf(text, sizeof(text), "Allowed range: %d - %u\r\n",
                 (int)p->min, (unsigned)p->max);

    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
}

static bool paramEqualsDefault(const paramDef_t *p)
{
    int32_t value = 0;

    if (!paramGet(p->name, &value)) {
        return false;
    }
    return value == p->defaultValue;
}

static bool printParamsContaining(const char *filter)
{
    int count = paramCount();
    int matched = 0;

    for (int i = 0; i < count; ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t value = 0;

        if (p == NULL || p->name == NULL) {
            continue;
        }
        if (strstr(p->name, filter) == NULL) {
            continue;
        }
        if (!paramGet(p->name, &value)) {
            continue;
        }
        writeStr(p->name);
        writeStr(" = ");
        writeParamValue(p, value, false);
        writeStr("\r\n");
        writeParamRange(p);
        writeStr("\r\n");
        ++matched;
    }

    if (matched == 0) {
        writeStr("### ERROR: Invalid name\r\n");
        return false;
    }
    return true;
}

static bool cmdGet(int argc, char **argv)
{
    const char *filter = (argc > 1) ? argv[1] : "";

    return printParamsContaining(filter);
}

static void writeCurrentSettings(bool full)
{
    int count = paramCount();

    writeStr("Current settings:\r\n");
    for (int i = 0; i < count; ++i) {
        const paramDef_t *p = paramAt(i);
        int32_t value = 0;

        if (p == NULL || p->name == NULL || !paramGet(p->name, &value)) {
            continue;
        }
        writeStr(p->name);
        writeStr(" = ");
        writeParamValue(p, value, full);
        writeStr("\r\n");
    }
}

static bool parseNumeric(const char *text, long long *out)
{
    size_t i = 0;
    char *end = NULL;
    long long value;

    if (text[0] == '+' || text[0] == '-') {
        ++i;
    }
    if (text[i] == '\0') {
        return false;
    }
    for (; text[i] != '\0'; ++i) {
        if (text[i] < '0' || text[i] > '9') {
            return false;
        }
    }
    value = strtoll(text, &end, 10);
    if (end == text || *end != '\0') {
        return false;
    }
    *out = value;
    return true;
}

/*
 * iNav CLI accepts either a number or a lookup-table name for MODE_LOOKUP
 * settings (iNav/6.0/src/main/fc/cli.c:3620-3640, sl_strcasecmp).  The local
 * parameter table already owns the names, so resolve through it instead of
 * duplicating a per-setting parser.
 */
static bool parseEnumValue(const paramDef_t *p, const char *text,
                           long long *out)
{
    const paramEnum_t *enums = paramEnumByName(p->name);

    if (enums == NULL || enums->values == NULL) {
        return false;
    }
    for (uint16_t i = 0; i < enums->count; ++i) {
        if (enums->values[i] != NULL &&
            asciiEqualsIgnoreCase(enums->values[i], text)) {
            *out = (long long)i;
            return true;
        }
    }
    return false;
}

static bool parseRangeStep(const char *text, uint8_t *step)
{
    long long value;

    if (!parseNumeric(text, &value)) {
        return false;
    }
    if (value >= CHANNEL_RANGE_MIN && value <= CHANNEL_RANGE_MAX) {
        *step = (uint8_t)((value - CHANNEL_RANGE_MIN) /
                          CHANNEL_RANGE_STEP_WIDTH);
        return true;
    }
    if (value >= MIN_MODE_RANGE_STEP && value <= MAX_MODE_RANGE_STEP) {
        *step = (uint8_t)value;
        return true;
    }
    return false;
}

static void writeAuxCondition(uint8_t index,
                              const modeActivationCondition_t *condition)
{
    char line[80];
    uint8_t permanentId = rcModesBoxPermanentId(condition->modeId);
    uint16_t startUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(
        condition->range.startStep);
    uint16_t endUs = (uint16_t)MODE_STEP_TO_CHANNEL_VALUE(
        condition->range.endStep);
    bool active = (unsigned)condition->modeId < RC_MODES_BOX_COUNT &&
                  IS_RANGE_USABLE(&condition->range) &&
                  isRangeActive(condition->auxChannelIndex,
                                &condition->range);
    int n = snprintf(line, sizeof(line), "aux %u %u %u %u %u %s\r\n",
                     (unsigned)index, (unsigned)permanentId,
                     (unsigned)condition->auxChannelIndex,
                     (unsigned)startUs, (unsigned)endUs,
                     active ? "active" : "idle");

    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static bool cmdAux(int argc, char **argv)
{
    modeActivationCondition_t condition;
    long long index;
    long long permanentId;
    long long auxChannel;
    uint8_t startStep;
    uint8_t endStep;

    if (argc == 1) {
        for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
            if (rcModesGetCondition(i, &condition)) {
                writeAuxCondition(i, &condition);
            }
        }
        writeStr(rcModesGetOperator() == MODE_OPERATOR_AND
                     ? "aux operator AND\r\n" : "aux operator OR\r\n");
        return true;
    }

    if (asciiEqualsIgnoreCase(argv[1], "operator")) {
        if (argc == 2) {
            writeStr(rcModesGetOperator() == MODE_OPERATOR_AND
                         ? "aux operator AND\r\n" : "aux operator OR\r\n");
            return true;
        }
        if (argc == 3) {
            modeOperator_e op;
            if (asciiEqualsIgnoreCase(argv[2], "OR")) {
                op = MODE_OPERATOR_OR;
            } else if (asciiEqualsIgnoreCase(argv[2], "AND")) {
                op = MODE_OPERATOR_AND;
            } else {
                writeStr("### ERROR: aux operator expects OR or AND\r\n");
                return false;
            }
            (void)rcModesSetOperator(op);
            return true;
        }
        writeStr("### ERROR: aux operator expects OR or AND\r\n");
        return false;
    }

    if (argc != 6 || !parseNumeric(argv[1], &index) ||
        index < 0 || index >= MAX_MODE_ACTIVATION_CONDITION_COUNT) {
        writeStr("### ERROR: aux expects <index 0..39> <permanentId> "
                 "<auxChannel 0..11> <start> <end>\r\n");
        return false;
    }

    if (!parseNumeric(argv[2], &permanentId) ||
        permanentId < 0 || permanentId > UINT8_MAX ||
        !rcModesBoxFromPermanentId((uint8_t)permanentId,
                                   &condition.modeId) ||
        !parseNumeric(argv[3], &auxChannel) ||
        auxChannel < 0 ||
        auxChannel >= RC_CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT ||
        !parseRangeStep(argv[4], &startStep) ||
        !parseRangeStep(argv[5], &endStep)) {
        (void)rcModesClearCondition((uint8_t)index);
        writeStr("### ERROR: invalid aux argument, slot cleared\r\n");
        return false;
    }

    condition.auxChannelIndex = (uint8_t)auxChannel;
    condition.range.startStep = startStep;
    condition.range.endStep = endStep;
    if (!rcModesSetCondition((uint8_t)index, &condition)) {
        writeStr("### ERROR: invalid aux argument, slot cleared\r\n");
        return false;
    }
    return true;
}

static bool cmdMixer(int argc, char **argv)
{
    char line[96];
    uint16_t pulses[MAX_SUPPORTED_SERVOS];
    uint8_t pulseCount = 0;
    int n;

    (void)argc;
    (void)argv;

    if (pwmOutputGetPulses != NULL) {
        pulseCount = pwmOutputGetPulses(pulses, MAX_SUPPORTED_SERVOS);
    }

    /*
     * Fixed 16 rows (MAX_SUPPORTED_SERVOS), never the effective rule count, so
     * an empty table still prints one row per rule slot with default fields.
     * "pulse" is the measured output when the PWM layer reports one, otherwise
     * the servo slot's midpoint from servoParams[].
     */
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        servoMixer_t rule;
        uint8_t target;
        unsigned pulse;

        memset(&rule, 0, sizeof(rule));
        rule.conditionId = -1;
        (void)servoMixerGet(i, &rule);
        target = rule.targetChannel < MAX_SUPPORTED_SERVOS ? rule.targetChannel
                                                           : 0;
        pulse = i < pulseCount ? pulses[i] : (unsigned)servoParams[target].middle;

        n = snprintf(line, sizeof(line), "mixer %u %s %ld %u %d %u\r\n",
                     (unsigned)target, inputSourceName(rule.inputSource),
                     (long)rule.rate, (unsigned)rule.speed,
                     (int)rule.conditionId, pulse);
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }
    return true;
}

static const char *outputModeName(outputMode_t mode)
{
    switch (mode) {
    case OUTPUT_MODE_STAB:
        return "STAB";
    case OUTPUT_MODE_NAV:
        return "NAV";
    case OUTPUT_MODE_MANUAL:
    default:
        return "MANUAL";
    }
}

static bool cmdMode(int argc, char **argv)
{
    char line[128];
    bool haveActiveBox = false;
    bool armed = (rcOutputIsArmed != NULL) && rcOutputIsArmed();
    bool rearm = (rcOutputRearmRequired != NULL) && rcOutputRearmRequired();
    int n;

    (void)argc;
    (void)argv;

    n = snprintf(line, sizeof(line), "output_mode %s\r\n",
                 outputModeName(s_modeOutputMode));
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    n = snprintf(line, sizeof(line), "nav_valid %u\r\n",
                 s_modeNavValid ? 1u : 0u);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    n = snprintf(line, sizeof(line), "attitude_valid %u\r\n",
                 s_modeAttitudeValid ? 1u : 0u);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    n = snprintf(line, sizeof(line), "armed %u\r\n", armed ? 1u : 0u);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    n = snprintf(line, sizeof(line), "rearm_required %u\r\n", rearm ? 1u : 0u);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }

    writeStr("active_boxes ");
    for (uint8_t box = 0; box < RC_MODES_BOX_COUNT; box++) {
        if (!IS_RC_MODE_ACTIVE((boxId_e)box)) {
            continue;
        }
        if (haveActiveBox) {
            writeStr(",");
        }
        writeStr(rcModesBoxName((boxId_e)box));
        haveActiveBox = true;
    }
    if (!haveActiveBox) {
        writeStr("none");
    }
    writeStr("\r\n");

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t condition;

        if (!rcModesGetCondition(i, &condition) ||
            (unsigned)condition.modeId >= RC_MODES_BOX_COUNT ||
            !IS_RANGE_USABLE(&condition.range) ||
            !isRangeActive(condition.auxChannelIndex, &condition.range)) {
            continue;
        }
        n = snprintf(line, sizeof(line), "aux %u %s %u %u %u\r\n",
                     (unsigned)i, rcModesBoxName(condition.modeId),
                     (unsigned)condition.auxChannelIndex,
                     (unsigned)MODE_STEP_TO_CHANNEL_VALUE(
                         condition.range.startStep),
                     (unsigned)MODE_STEP_TO_CHANNEL_VALUE(
                         condition.range.endStep));
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }
    return true;
}

static char *trimTrailingSpaces(char *text)
{
    size_t len = strlen(text);

    while (len > 0 && text[len - 1] == ' ') {
        text[--len] = '\0';
    }
    return text;
}

static bool cmdSet(int argc, char **argv)
{
    char cmdline[128];
    size_t pos = 0;
    char *eq;
    char *name;
    char *valueText;
    const paramDef_t *p;
    long long value;
    int32_t applied = 0;

    if (argc <= 1) {
        writeCurrentSettings(false);
        return true;
    }

    for (int i = 1; i < argc && pos + 2 < sizeof(cmdline); ++i) {
        size_t len = strlen(argv[i]);

        if (i > 1) {
            cmdline[pos++] = ' ';
        }
        if (len > sizeof(cmdline) - 2 - pos) {
            len = sizeof(cmdline) - 2 - pos;
        }
        memcpy(&cmdline[pos], argv[i], len);
        pos += len;
    }
    cmdline[pos] = '\0';

    if (strcmp(cmdline, "*") == 0) {
        writeCurrentSettings(true);
        return true;
    }

    eq = strchr(cmdline, '=');
    if (eq == NULL) {
        return printParamsContaining(cmdline);
    }

    *eq = '\0';
    name = trimTrailingSpaces(cmdline);
    valueText = eq + 1;
    while (*valueText == ' ') {
        ++valueText;
    }

    p = findParam(name);
    if (p == NULL) {
        writeStr("### ERROR: Invalid name\r\n");
        return false;
    }
    if (strncmp(p->name, "serial_port_", 12) == 0) {
        writeStr("### ERROR: ");
        writeStr(p->name);
        writeStr(" is read-only, use 'serial'\r\n");
        return false;
    }
    if (!parseNumeric(valueText, &value) &&
        !parseEnumValue(p, valueText, &value)) {
        writeStr("### ERROR: Invalid value. ");
        writeParamRange(p);
        writeStr("\r\n");
        return false;
    }
    if (value < (long long)p->min || value > (long long)p->max) {
        writeStr("### ERROR: Invalid value. ");
        writeParamRange(p);
        writeStr("\r\n");
        return false;
    }
    if (!paramSet(p->name, (int32_t)value, &applied)) {
        writeStr("### ERROR: Invalid name\r\n");
        return false;
    }
    if (strncmp(p->name, "mix_", 4) == 0) {
        loadCustomServoMixer();
    }
    writeStr(p->name);
    writeStr(" set to ");
    writeParamValue(p, applied, false);
    return true;
}

static bool startDump(bool isDiff, int argc, char **argv)
{
    bool showDefaults = false;

    for (int i = 1; i < argc; ++i) {
        if (asciiEqualsIgnoreCase(argv[i], "master")) {
            continue;
        }
        if (asciiEqualsIgnoreCase(argv[i], "showdefaults")) {
            showDefaults = true;
            continue;
        }
        writeStr(CLI_UNAVAILABLE);
        return false;
    }

    s_dumpActive = true;
    s_dumpIsDiff = isDiff;
    s_dumpShowDefaults = showDefaults;
    s_dumpIndex = 0;
    s_dumpStage = 0;
    return true;
}

static bool cmdDump(int argc, char **argv)
{
    return startDump(false, argc, argv);
}

static bool cmdDiff(int argc, char **argv)
{
    return startDump(true, argc, argv);
}

static void serviceDump(void)
{
    int lines = 0;

    while (s_dumpActive && lines < 4) {
        if (s_dumpStage == 0) {
            writeStr("\r\n# version\r\n");
            writeVersion("# ");
            lines += 3;
            s_dumpStage = 1;
        } else if (s_dumpStage == 1) {
            writeStr("\r\n# master\r\n");
            lines += 1;
            s_dumpStage = 2;
        } else if (s_dumpStage == 2) {
            const paramDef_t *p;
            bool equalsDefault;
            int need;
            int32_t value = 0;

            if (s_dumpIndex >= (unsigned)paramCount()) {
                s_dumpStage = 3;
                continue;
            }
            p = paramAt((int)s_dumpIndex);
            if (p == NULL || p->name == NULL) {
                ++s_dumpIndex;
                continue;
            }
            equalsDefault = paramEqualsDefault(p);
            if (s_dumpIsDiff && equalsDefault) {
                ++s_dumpIndex;
                continue;
            }
            need = (s_dumpShowDefaults && !equalsDefault) ? 2 : 1;
            if (lines + need > 4) {
                break;
            }
            if (!paramGet(p->name, &value)) {
                ++s_dumpIndex;
                continue;
            }
            if (s_dumpShowDefaults && !equalsDefault) {
                writeStr("#set ");
                writeStr(p->name);
                writeStr(" = ");
                writeParamValue(p, p->defaultValue, false);
                writeStr("\r\n");
            }
            writeStr("set ");
            writeStr(p->name);
            writeStr(" = ");
            writeParamValue(p, value, false);
            writeStr("\r\n");
            lines += need;
            ++s_dumpIndex;
        } else {
            if (lines + 3 > 4) {
                break;
            }
            writeStr("\r\n# save configuration\r\nsave\r\n");
            lines += 3;
            s_dumpActive = false;
            s_promptPending = true;
        }
    }
}

static bool cmdDefaults(int argc, char **argv)
{
    bool noreboot = (argc > 1 && asciiEqualsIgnoreCase(argv[1], "noreboot"));

    (void)paramDefaults();
    writeStr("Resetting to defaults");
    if (noreboot) {
        return true;
    }
    writeStr("\r\nRebooting");
    leaveCli();
    return true;
}

static bool cmdSave(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    /* iNav's `save` commits immediately.  storageSave() is debounced for
     * periodic/disarm saves; using it here can return success without writing
     * and then this function reboots, silently discarding the CLI changes. */
    if (!storageSaveForce()) {
        ++s_errors;
        writeStr(CLI_UNAVAILABLE);
        return false;
    }
    writeStr("Saving\r\nRebooting");
    leaveCli();
    return true;
}

static void writeSerialError(const char *text)
{
    writeStr("### ERROR: ");
    writeStr(text);
    writeStr("\r\n");
}

static bool cmdSerialBad(const char *text)
{
    writeSerialError(text);
    return false;
}

static bool cmdSerial(int argc, char **argv)
{
    portConfig_t cfg;
    char err[96];
    char line[96];

    if (argc <= 1) {
        if (!portConfigResolve(&cfg, err, sizeof(err))) {
            writeSerialError(err);
            return false;
        }
        for (uint8_t port = 0; port < PORT_CONFIG_PORT_COUNT; ++port) {
            if (portConfigDescribe(&cfg, port, line, sizeof(line))) {
                writeStr("serial ");
                writeStr(line);
                writeStr("\r\n");
            }
        }
        return true;
    }

    if (argc < 3 || argc > 7) {
        return cmdSerialBad("Parse error");
    }

    long long portValue = -1;
    if (!parseNumeric(argv[1], &portValue) ||
        portValue < 0 || portValue >= PORT_CONFIG_PORT_COUNT) {
        writeStr("### ERROR: Invalid port ID ");
        writeStr(argv[1]);
        writeStr("\r\n");
        return false;
    }
    if (portValue >= PORT_CONFIG_RUNTIME_PORT_COUNT) {
        return cmdSerialBad("Port 3 is fixed by the TARGET");
    }

    serialConfig_t candidate;
    uint8_t port = (uint8_t)portValue;
    uint32_t mask;

    if (!portConfigGetSerialConfig(&candidate)) {
        return cmdSerialBad("Serial configuration unavailable");
    }

    const char *maskText = argv[2];
    if (maskText[0] == '+' || maskText[0] == '-') {
        long long bit = -1;

        if (!parseNumeric(&maskText[1], &bit) || bit < 0 || bit > 31) {
            return cmdSerialBad("Parse error");
        }
        mask = candidate.portConfigs[port].functionMask;
        if (maskText[0] == '+') {
            mask |= (uint32_t)1u << (uint32_t)bit;
        } else {
            mask &= ~((uint32_t)1u << (uint32_t)bit);
        }
    } else {
        char *endp = NULL;
        unsigned long parsed = strtoul(maskText, &endp, 0);

        if (endp == maskText || *endp != '\0') {
            return cmdSerialBad("Invalid/unknown mask");
        }
        mask = (uint32_t)parsed;
    }

    if ((mask & ~SERIAL_FUNCTION_KNOWN_MASK) != 0u) {
        return cmdSerialBad("Invalid/unknown mask");
    }
    {
        uint32_t primary = mask & SERIAL_FUNCTION_PRIMARY_MASK;

        if ((primary & (primary - 1u)) != 0u) {
            return cmdSerialBad("Invalid mask: multiple primary functions");
        }
    }

    for (int i = 3; i < argc; ++i) {
        long long rate = -1;
        uint8_t index;

        if (!parseNumeric(argv[i], &rate) || rate < 0) {
            return cmdSerialBad("Parse error");
        }
        index = serialBaudIndex((uint32_t)rate);
        if (index == SERIAL_BAUD_AUTO && rate != 0) {
            writeStr("### ERROR: Baud ");
            writeStr(argv[i]);
            writeStr(" not in table\r\n");
            return false;
        }
        candidate.portConfigs[port].baudIndex[(uint8_t)(i - 3)] = index;
    }

    candidate.portConfigs[port].functionMask = mask;
    if (!portConfigApplySerialConfig(&candidate, err, sizeof(err))) {
        writeSerialError(err);
        return false;
    }

    return true;
}

#ifndef CONSOLE_NO_SENSOR_TASKS
static const char *rxProviderText(rxProvider_e provider)
{
    switch (provider) {
    case RX_PROVIDER_CRSF:
        return "CRSF";
    case RX_PROVIDER_IBUS:
        return "IBUS";
    case RX_PROVIDER_SBUS:
        return "SBUS";
    case RX_PROVIDER_NONE:
    default:
        return "NONE";
    }
}

static bool cmdRx(int argc, char **argv)
{
    const rxRuntimeState_t *state = rxGetRuntimeState();
    const rcChannels_t *channels = rxGetChannels();
    char line[64];
    uint32_t age;
    uint8_t count;

    (void)argc;
    (void)argv;

    age = platformMillis() - state->lastUpdateMs;
    count = state->channelCount;
    if (count > RC_CHANNEL_COUNT) {
        count = RC_CHANNEL_COUNT;
    }

    snprintf(line, sizeof(line), "provider %s\r\n",
             rxProviderText(state->provider));
    writeStr(line);
    snprintf(line, sizeof(line), "uart %u\r\n", (unsigned)state->uartPort);
    writeStr(line);
    snprintf(line, sizeof(line), "baud %lu\r\n",
             (unsigned long)state->baud);
    writeStr(line);
    snprintf(line, sizeof(line), "valid %u\r\n", state->valid ? 1u : 0u);
    writeStr(line);
    snprintf(line, sizeof(line), "age_ms %lu\r\n", (unsigned long)age);
    writeStr(line);
    snprintf(line, sizeof(line), "link_quality %u\r\n",
             (unsigned)state->linkQuality);
    writeStr(line);
    snprintf(line, sizeof(line), "channels %u\r\n", (unsigned)count);
    writeStr(line);

    if (state->provider == RX_PROVIDER_IBUS) {
        snprintf(line, sizeof(line), "ibus_bytes %lu\r\n",
                 (unsigned long)ibusSlaveByteCount);
        writeStr(line);
        snprintf(line, sizeof(line), "ibus_servo %lu\r\n",
                 (unsigned long)ibusSlaveServoCount);
        writeStr(line);
        snprintf(line, sizeof(line), "ibus_requests %lu\r\n",
                 (unsigned long)ibusSlaveRequestCount);
        writeStr(line);
        snprintf(line, sizeof(line), "ibus_last_len %u\r\n",
                 (unsigned)ibusSlaveLastLen);
        writeStr(line);
    } else {
        writeStr("ibus_bytes -\r\n");
        writeStr("ibus_servo -\r\n");
        writeStr("ibus_requests -\r\n");
        writeStr("ibus_last_len -\r\n");
    }

    for (uint8_t ch = 0; ch < count; ch++) {
        snprintf(line, sizeof(line), "ch %u %u\r\n", (unsigned)ch,
                 (unsigned)channels->us[ch]);
        writeStr(line);
    }
    return true;
}

static bool cmdPitot(int argc, char **argv)
{
    char line[256];

    (void)argc;
    (void)argv;

    snprintf(line, sizeof(line), "status %s\r\n",
             mspSensorGetStatusString());
    writeStr(line);
    snprintf(line, sizeof(line), "diff_pa %.1f\r\n",
             (double)mspSensorGetDiffPressure());
    writeStr(line);
    snprintf(line, sizeof(line), "temp_cdeg %d\r\n",
             (int)mspSensorGetTemperature());
    writeStr(line);
    snprintf(line, sizeof(line), "age_ms %lu\r\n",
             (unsigned long)mspSensorGetAgeMs());
    writeStr(line);
    snprintf(line, sizeof(line), "valid %u\r\n",
             mspSensorIsValid() ? 1u : 0u);
    writeStr(line);
    snprintf(line, sizeof(line), "calibrated %u\r\n",
             mspSensorIsCalibrated() ? 1u : 0u);
    writeStr(line);
    snprintf(line, sizeof(line), "frames %lu\r\n",
             (unsigned long)mspSensorGetFrameCount());
    writeStr(line);
    snprintf(line, sizeof(line), "rejected %lu\r\n",
             (unsigned long)mspSensorGetRejectedFrameCount());
    writeStr(line);
    snprintf(line, sizeof(line), "checksum_errors %lu\r\n",
             (unsigned long)mspSensorGetChecksumErrorCount());
    writeStr(line);
    return true;
}
#endif

static void flushPrompt(void)
{
    if (!s_promptPending) {
        return;
    }
    s_promptPending = false;
    writeStr(CLI_PROMPT);
    if (s_promptRedraw) {
        s_promptRedraw = false;
        (void)consoleWrite((const uint8_t *)s_line, (int)s_lineLen);
    }
}

static void enterCli(void)
{
    s_cliPending = false;
    s_mode = CONSOLE_MODE_CLI;
    s_lineLen = 0;
    s_line[0] = '\0';
    s_promptPending = false;
    s_promptRedraw = false;
    writeStr(CLI_BANNER);
    s_promptPending = true;
}

static void serviceCliPending(void)
{
    if (s_cliPending &&
        (uint32_t)(platformMillis() - s_lastByteMs) >= CLI_ENTRY_QUIET_MS) {
        enterCli();
    }
}

static void completeLine(void)
{
    size_t prefixLen = s_lineLen;
    int matchCount = 0;
    int matchIndex = -1;

    for (int i = 0; i < s_cmdCount; i++) {
        if (prefixMatches(s_cmds[i].name, s_line, prefixLen)) {
            matchCount++;
            matchIndex = i;
        }
    }
    if (matchCount == 0) {
        return;
    }
    if (matchCount > 1) {
        writeStr("\r\n\033[K");
        for (int i = 0; i < s_cmdCount; i++) {
            if (prefixMatches(s_cmds[i].name, s_line, prefixLen)) {
                writeStr(s_cmds[i].name);
                writeStr("\t");
            }
        }
        s_promptPending = true;
        s_promptRedraw = true;
        return;
    }

    const char *name = s_cmds[matchIndex].name;
    size_t nameLen = strlen(name);
    for (size_t i = prefixLen; i < nameLen && s_lineLen < LINE_DATA_MAX; i++) {
        s_line[s_lineLen++] = name[i];
        (void)consoleWrite((const uint8_t *)&name[i], 1);
    }
    if (s_lineLen < LINE_DATA_MAX) {
        s_line[s_lineLen++] = ' ';
        (void)consoleWrite((const uint8_t *)" ", 1);
    }
    s_line[s_lineLen] = '\0';
}

static void dispatchLine(void)
{
    int argc = 0;
    char *argv[MAX_ARGS];
    char *p = s_line;
    int command = -1;

    for (int i = 0; i < s_cmdCount; i++) {
        if (commandMatches(s_line, s_cmds[i].name)) {
            command = i;
            break;
        }
    }
    if (command < 0) {
        writeStr(CLI_UNKNOWN);
        return;
    }

    while (*p != '\0' && argc < MAX_ARGS) {
        while (*p == ' ' || *p == '\t') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t') {
            p++;
        }
        if (*p != '\0') {
            *p++ = '\0';
        }
    }
    (void)s_cmds[command].fn(argc, argv);
}

static void executeLine(void)
{
    writeStr("\r\n");

    for (uint8_t i = 0; i < s_lineLen; i++) {
        if (s_line[i] == '#') {
            s_lineLen = i;
            break;
        }
    }
    while (s_lineLen > 0 && s_line[s_lineLen - 1] == ' ') {
        s_lineLen--;
    }
    if (s_lineLen > 0) {
        s_line[s_lineLen] = '\0';
        dispatchLine();
    }
    s_lineLen = 0;
    s_line[0] = '\0';
    if (s_mode == CONSOLE_MODE_CLI && !s_dumpActive) {
        s_promptPending = true;
    }
}

static void handleCliByte(uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (s_lineLen > 0) {
            executeLine();
        }
        return;
    }
    if (byte == 0x7F) {
        if (s_lineLen > 0) {
            s_lineLen--;
            s_line[s_lineLen] = '\0';
            writeStr("\010 \010");
        }
        return;
    }
    if (byte == 0x04) {
        if (s_lineLen == 0) {
            (void)cmdExit(0, NULL);
        }
        return;
    }
    if (byte == 0x0C) {
        writeStr("\033[2J\033[1;1H");
        s_promptPending = true;
        return;
    }
    if (byte == '\t' || byte == '?') {
        completeLine();
        return;
    }
    if (byte < 32 || byte > 126) {
        return;
    }
    if (s_lineLen == 0 && byte == ' ') {
        return;
    }
    if (s_lineLen >= LINE_DATA_MAX) {
        return;
    }
    s_line[s_lineLen++] = (char)byte;
    s_line[s_lineLen] = '\0';
    (void)consoleWrite(&byte, 1);
}

static void enterMsp(uint8_t byte)
{
    s_mode = CONSOLE_MODE_MSP;
    mspPacketReset();
    mspProcessByte(byte);
}

static void finishMspFrame(void)
{
    handleMsp();
    mspPacketReset();
    s_mode = s_cliPending ? CONSOLE_MODE_CLI_PENDING : CONSOLE_MODE_IDLE;
    serviceCliPending();
}

static int encodeV1(uint8_t cmd, const uint8_t *payload, int len, uint8_t *out)
{
    int pos = 0;
    uint8_t checksum = 0;

    out[pos++] = '$';
    out[pos++] = 'M';
    out[pos++] = '>';
    out[pos++] = (uint8_t)len;
    out[pos++] = cmd;
    checksum ^= (uint8_t)len;
    checksum ^= cmd;
    for (int i = 0; i < len; i++) {
        out[pos++] = payload[i];
        checksum ^= payload[i];
    }
    out[pos++] = checksum;
    return pos;
}

static void handleMsp(void)
{
    const mspPacket_t *packet = mspGetPacket();
    uint8_t reply[MSP_PORT_OUTBUF_SIZE];
    uint8_t frame[MSP_PORT_OUTBUF_SIZE];
    int replyLen = 0;

    if (!mspFcHandle(packet, reply, sizeof(reply), &replyLen)) {
        /* iNav never stays silent on a rejected command: it sends the same
         * header version with '!' in the direction byte and an empty payload
         * (iNav/6.0/src/main/msp/msp_serial.c:300-340).  Silence makes the
         * Configurator wait for its reply timeout and retry the unsupported
         * command forever. */
        int errLen = mspEncodeErrorPacket(packet->cmd, packet->version, frame,
                                          sizeof(frame));
        if (errLen > 0) {
            (void)consoleWrite(frame, errLen);
        }
        return;
    }
    /* Reply with the framing the request used: iNav answers in the version it
     * parsed the request from, not the version implied by the command id
     * (iNav/6.0/src/main/msp/msp_serial.c:410-416). */
    if (packet->version == 2) {
        mspPacket_t out = { .cmd = packet->cmd, .dataSize = (uint16_t)replyLen };
        memcpy(out.payload, reply, (size_t)replyLen);
        int n = mspEncodePacket(&out, frame, sizeof(frame));
        if (n > 0) {
            (void)consoleWrite(frame, n);
        }
        return;
    }
    int n = encodeV1((uint8_t)packet->cmd, reply, replyLen, frame);
    (void)consoleWrite(frame, n);
}

void consoleProcess(void)
{
    uint8_t buf[32];
    int n;

    serviceCliPending();
    serviceDump();
    if (s_dumpActive) {
        flushPrompt();
        return;
    }

    n = halConsoleRead(buf, sizeof(buf));
    if (n <= 0) {
        flushPrompt();
        return;
    }

    for (int i = 0; i < n; i++) {
        uint8_t byte = buf[i];

        s_lastByteMs = platformMillis();

        if (s_mode == CONSOLE_MODE_MSP) {
            mspProcessByte(byte);
            if (mspGetState() == MSP_STATE_COMMAND_RECEIVED) {
                finishMspFrame();
            } else if (mspGetState() == MSP_STATE_IDLE && byte != '$') {
                s_errors++;
                s_mode = s_cliPending ? CONSOLE_MODE_CLI_PENDING
                                      : CONSOLE_MODE_IDLE;
            }
            continue;
        }

        if (byte == '$' &&
            (s_mode == CONSOLE_MODE_IDLE ||
             s_mode == CONSOLE_MODE_CLI_PENDING)) {
            enterMsp(byte);
            continue;
        }

        if (s_mode == CONSOLE_MODE_CLI_PENDING) {
            continue;
        }

        if (s_mode == CONSOLE_MODE_IDLE) {
            if (byte == '#') {
                s_cliPending = true;
                s_mode = CONSOLE_MODE_CLI_PENDING;
                s_lastByteMs = platformMillis();
            }
            continue;
        }

        handleCliByte(byte);
    }

    serviceDump();
    flushPrompt();
}

int consoleWrite(const uint8_t *buf, int len)
{
    int n;

    if (len <= 0) {
        return 0;
    }
    n = halConsoleWrite(buf, len);
    if (n != len) {
        s_errors++;
    }
    return n;
}

bool consoleRegisterCommand(const char *name, consoleCmdFn fn, const char *help)
{
    if (name == NULL || fn == NULL || s_cmdCount >= MAX_COMMANDS) {
        return false;
    }
    for (int i = 0; i < s_cmdCount; i++) {
        if (strcmp(name, s_cmds[i].name) == 0) {
            return false;
        }
    }
    s_cmds[s_cmdCount].name = name;
    s_cmds[s_cmdCount].fn = fn;
    s_cmds[s_cmdCount].help = help;
    s_cmdCount++;
    return true;
}

consoleMode_t consoleMode(void)
{
    return s_mode;
}

bool consolePromptPending(void)
{
    return s_promptPending;
}

uint32_t consoleErrorCount(void)
{
    return s_errors;
}

void consoleSetModeStatus(outputMode_t mode, bool navValid,
                          bool attitudeValid)
{
    s_modeOutputMode = mode;
    s_modeNavValid = navValid;
    s_modeAttitudeValid = attitudeValid;
}

bool consoleInit(void)
{
    s_cmdCount = 0;
    s_lineLen = 0;
    s_line[0] = '\0';
    s_mode = CONSOLE_MODE_IDLE;
    s_cliPending = false;
    s_promptPending = false;
    s_promptRedraw = false;
    s_resetRequested = false;
    s_lastByteMs = 0;
    s_errors = 0;
    s_modeOutputMode = OUTPUT_MODE_MANUAL;
    s_modeNavValid = false;
    s_modeAttitudeValid = false;
    s_dumpActive = false;
    s_dumpIsDiff = false;
    s_dumpShowDefaults = false;
    s_dumpIndex = 0;
    s_dumpStage = 0;
    mspPacketReset();

    for (size_t i = 0; i < sizeof(s_defaultCommands) / sizeof(s_defaultCommands[0]);
         i++) {
        if (!consoleRegisterCommand(s_defaultCommands[i].name,
                                    s_defaultCommands[i].fn,
                                    s_defaultCommands[i].help)) {
            return false;
        }
    }
    (void)rcModesInit();
    return true;
}
