/*
 * iNav-compatible console router: CLI line editor plus MSP framing.
 *
 * Contract: docs/fc/components/p2-console-router.md (segment P2a).
 * Literals are taken from docs/fc/evidence/P2/inav-cli-facts.md.
 */

#include "console.h"

#include "target_config.h"
#include "config/feature_map.h"
#include "config/param.h"
#include "config/pg.h"
#include "config/port_config.h"
#include "control/control.h"
#include "control/pid_autotune.h"
#include "fc/runtime_config.h"
#include "control/mixer.h"
#include "config/pin_plan.h"
#include "fc/controlrate_profile.h"
#include "fc/legacy_config.h"
#include "fc/logic_conditions.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "config/storage.h"
#include "hal_boot_record.h"
#include "hal_console.h"
#ifdef CONFIG_BT_ENABLED
#include "hal_ble.h"
#endif
#include "hal_i2c.h"
#include "led/led_config.h"
#include "led/led_effect.h"
#include "nav/fw_autoland.h"
#include "nav/mission.h"
#include "nav/nav.h"
#include "nav/safehome.h"
#include "nav/gnss_uart.h"
#include "nav/ubx_parse.h"
#include "nav/waypoint.h"
#include "platform.h"
#include "pwm/output_slot.h"
#include "pwm/output_model.h"
#include "pwm/pwm_output.h"
#include "sched/scheduler.h"
#include "sensors/battery.h"
#include "sensors/calibration.h"
#include "sensors/driver_registry.h"
#include "sensors/sensor_bus.h"
#include "rx/rx.h"
#include "../protocol/ibus/ibus_slave.h"
#include "../protocol/msp/msp_fc.h"
#include "../protocol/msp/msp_protocol.h"
#include "../protocol/msp/msp_sensor.h"
#include "../protocol/msp/msp_serial.h"
#include "uart/serial_port.h"
#include "uart/uart_manager.h"

/*
 * Some host targets compile this file without linking nav/waypoint.c, so the
 * N4 symbols are referenced weakly. Firmware links the strong definitions.
 */
extern uint16_t waypointCount(void) __attribute__((weak));
extern void waypointClear(void) __attribute__((weak));
extern bool waypointListValid(void) __attribute__((weak));
extern bool waypointSlotGet(uint8_t slot, waypoint_t *out)
    __attribute__((weak));
extern bool waypointSet(uint8_t number, const waypoint_t *wp)
    __attribute__((weak));
extern bool loadNonVolatileWaypointList(bool clearIfLoaded)
    __attribute__((weak));
extern bool saveNonVolatileWaypointList(void) __attribute__((weak));

/* Host console targets do not link the output layer. */
extern bool rcOutputIsArmed(void) __attribute__((weak));
extern void failsafeOnRxSuspend(void) __attribute__((weak));
extern void failsafeOnRxResume(void) __attribute__((weak));
extern uint32_t autotuneUpdateCount(uint8_t axis) __attribute__((weak));
/* Host console targets do not link fc_main.c. */
extern uint32_t fcControlLateTicks(void) __attribute__((weak));
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
extern bool statusLedSetFeatureEnabled(bool enabled) __attribute__((weak));
#endif

/* Host console targets may compile this file without nav/safehome.c. */
extern void safehomeReset(void) __attribute__((weak));
extern const navSafeHome_t *safeHomeConfigAt(uint8_t index)
    __attribute__((weak));
extern navSafeHome_t *safeHomeConfigMutable(uint8_t index)
    __attribute__((weak));

/* Host console targets do not link the platform boot-record backend. */
extern bool halBootRecordGet(hal_boot_record_t *out) __attribute__((weak));

/* Host console targets do not link the GNSS transport or UBX parser. */
extern bool gnssUartIsReady(void) __attribute__((weak));
extern bool gnssPassthroughStart(const cliPassthroughIo_t *cli)
    __attribute__((weak));
extern bool gnssUbxGetSatellite(uint8_t slot, gnssUbxSatellite_t *out)
    __attribute__((weak));

/* Host console targets do not link nav.c or the arming snapshot owner. */
extern uint32_t navArmingBlockerMask(void) __attribute__((weak));
extern uint32_t mspFcSnapshotArmingFlags(void) __attribute__((weak));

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
#define MAX_COMMANDS        74
#define MAX_ARGS            16
#define CLI_ENTRY_QUIET_MS  100U
/*
 * Bytes drained per 100 Hz control slot.  A 67-byte MSP_SIMULATOR request
 * (HITL) used to need three 10 ms slots at 32 bytes and capped the console at
 * 3.2 KB/s; the HITL plugin sends one frame per FPS tick, so the batch is the
 * design's 128-byte minimum.  The batch is fixed, not "until empty", to bound
 * the time the console pump can spend in one control slot.
 */
#define CONSOLE_READ_BATCH  128

#define CLI_BANNER \
    "\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n"
#define CLI_PROMPT          "\r\n# "
#define CLI_EXIT_TEXT \
    "\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting"
#define CLI_UNKNOWN \
    "### ERROR: Unknown command, try 'help'"
#define CLI_UNAVAILABLE \
    "### ERROR: unavailable\r\n"
#define CLI_Q15_SCALE 32768u
#define CLI_Q16_SCALE 65536u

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
static int s_uartCliIdentifier = SERIAL_PORT_NONE;
static bool s_promptPending;
static bool s_promptRedraw;
static bool s_resetRequested;
static bool s_passthroughActive;
static uint32_t s_lastByteMs;
static uint32_t s_errors;
static uint32_t s_mspDrops;
static uint32_t s_cliGeneration;
#ifndef CONSOLE_NO_SENSOR_TASKS
/* Deferred i2cscan: the CLI command only records the request and
 * consoleI2cService() runs the scan from the housekeeping slot. Both slots
 * share the scheduler task, so the flag needs no cross-task lock. */
static bool s_i2cScanPending;
static uint32_t s_i2cScanGeneration;
#endif
static outputMode_t s_modeOutputMode = OUTPUT_MODE_MANUAL;
static bool s_modeNavValid;
static bool s_modeAttitudeValid;

/* P2b streaming dump/diff state (contract section 4.8). */
typedef enum {
    DUMP_BLOCK_VERSION = 0,
    DUMP_BLOCK_MASTER,
    DUMP_BLOCK_CONTROL_PROFILE,
    DUMP_BLOCK_RATEPROFILE,
    DUMP_BLOCK_MIXER_PROFILE,
    DUMP_BLOCK_MIXER_CONFIG,
    DUMP_BLOCK_MMIX,
    DUMP_BLOCK_LED,
    DUMP_BLOCK_LED_COLOR,
    DUMP_BLOCK_LED_MODE_COLOR,
    DUMP_BLOCK_SERIAL,
    DUMP_BLOCK_AUX,
    DUMP_BLOCK_MAP,
    DUMP_BLOCK_RXRANGE,
    DUMP_BLOCK_LOGIC,
    DUMP_BLOCK_GVAR,
    DUMP_BLOCK_ADJRANGE,
    DUMP_BLOCK_SMIX,
    DUMP_BLOCK_SERVO,
    DUMP_BLOCK_SAFEHOME,
    DUMP_BLOCK_WP,
    DUMP_BLOCK_FWAPPROACH,
    DUMP_BLOCK_OSD_LAYOUT,
    DUMP_BLOCK_BATTERY_PROFILE,
    DUMP_BLOCK_SET,
    DUMP_BLOCK_SAVE,
    DUMP_BLOCK_COUNT
} dumpBlock_t;

typedef enum {
    DUMP_SCOPE_MASTER = 0,
    DUMP_SCOPE_CONTROL_PROFILE,
    DUMP_SCOPE_MIXER_PROFILE,
    DUMP_SCOPE_BATTERY_PROFILE,
    DUMP_SCOPE_ALL
} dumpScope_t;

typedef enum {
    DUMP_STEP_WROTE = 0,
    DUMP_STEP_DONE,
    DUMP_STEP_PAUSED
} dumpStep_t;

static bool s_dumpActive;
static bool s_dumpIsDiff;
static bool s_dumpShowDefaults;
static dumpScope_t s_dumpScope = DUMP_SCOPE_MASTER;
static uint8_t s_dumpBlock;
static unsigned s_dumpIndex;
static bool s_dumpBlockStarted;

static bool cmdHelp(int argc, char **argv);
static bool cmdVersion(int argc, char **argv);
static bool cmdBoot(int argc, char **argv);
static bool cmdStatus(int argc, char **argv);
static bool cmdPid(int argc, char **argv);
static bool cmdWp(int argc, char **argv);
static bool parseNumeric(const char *text, long long *out);
static bool asciiEqualsIgnoreCase(const char *a, const char *b);
static int formatFixedQ(char *text, size_t size, int32_t raw, uint32_t scale);
static void writeSerialError(const char *text);
static bool cmdExit(int argc, char **argv);
static bool cmdStub(int argc, char **argv);
static bool cmdGpsPassthrough(int argc, char **argv);
static bool cmdGpsSats(int argc, char **argv);
static bool cmdGet(int argc, char **argv);
static bool cmdFeature(int argc, char **argv);
static bool cmdLed(int argc, char **argv);
static bool cmdColor(int argc, char **argv);
static bool cmdModeColor(int argc, char **argv);
static bool cmdFwApproach(int argc, char **argv);
static bool cmdOsdLayout(int argc, char **argv);
static bool cmdSet(int argc, char **argv);
static bool cmdDump(int argc, char **argv);
static bool cmdDiff(int argc, char **argv);
static bool cmdDefaults(int argc, char **argv);
static bool cmdSave(int argc, char **argv);
static bool cmdSerial(int argc, char **argv);
#ifdef CONFIG_BT_ENABLED
static bool cmdBle(int argc, char **argv);
#endif
static bool cmdResource(int argc, char **argv);
#ifndef CONSOLE_NO_SENSOR_TASKS
static bool cmdRx(int argc, char **argv);
#endif
static bool cmdCalib(int argc, char **argv);
static bool cmdPitot(int argc, char **argv);
static bool cmdAux(int argc, char **argv);
static bool cmdLogic(int argc, char **argv);
static bool cmdGvar(int argc, char **argv);
static bool cmdAdjRange(int argc, char **argv);
static bool cmdProfile(int argc, char **argv);
static bool cmdControlProfile(int argc, char **argv);
static bool cmdShowDebug(int argc, char **argv);
static bool cmdTestDelay(int argc, char **argv);
static bool cmdRateProfile(int argc, char **argv);
static bool cmdBatteryProfile(int argc, char **argv);
static bool cmdMixerProfile(int argc, char **argv);
static bool cmdSmix(int argc, char **argv);
static bool cmdServo(int argc, char **argv);
static bool cmdSafehome(int argc, char **argv);
static bool cmdMap(int argc, char **argv);
static bool cmdRxRange(int argc, char **argv);
static bool cmdMixer(int argc, char **argv);
static bool cmdMotorMix(int argc, char **argv);
static bool cmdMotor(int argc, char **argv);
static bool cmdMode(int argc, char **argv);
#ifndef CONSOLE_NO_SENSOR_TASKS
static bool cmdSensors(int argc, char **argv);
static bool cmdTasks(int argc, char **argv);
static bool cmdI2cScan(int argc, char **argv);
static bool cmdI2cRead(int argc, char **argv);
#endif
static void handleCliByte(uint8_t byte);

static mspPort_t s_consoleMsp;
/* MSP frames still arriving on the LP UART while CLI is active.  They are
 * parsed only to find their end, then discarded: a binary payload may contain
 * printable bytes that would otherwise be interpreted as CLI completion keys. */
static mspPort_t s_cliMspDiscard;
static bool s_cliMspDiscarding;

static const consoleCmdDef_t s_defaultCommands[] = {
    { "adjrange", cmdAdjRange, " - configure adjustment ranges" },
    { "assert", cmdStub, " - " },
    { "aux", cmdAux,
      " - configure modes\r\n\t"
      "[<index> <permanentId> <auxChannel> <start> <end>]\r\n\t"
      "[operator [OR|AND]]" },
    { "batch", cmdStub, " - start or end a batch of commands\r\n\tstart | end" },
    { "beeper", cmdStub, " - turn on/off beeper\r\n\tlist\r\n\t<+|->[name]" },
    { "bind_rx", cmdStub, " - initiate binding for RX SPI or SRXL2" },
#ifdef CONFIG_BT_ENABLED
    { "ble", cmdBle,
      " - control the BLE connect window\r\n\t"
      "[status|enable|on|disable|off]" },
#endif
    { "boot", cmdBoot, " - show the persistent boot/reset record" },
    { "bootlog", cmdStub, " - show boot events" },
    { "calib", cmdCalib,
      " - run sensor calibration\r\n\t[accel|gyro|mag|abort|status]" },
    { "color", cmdColor, " - configure colors" },
    { "mode_color", cmdModeColor, " - configure mode and special colors" },
    { "cli_delay", cmdStub, " - CLI Delay\r\n\tDelay in ms" },
    { "control_profile", cmdControlProfile,
      " - change control profile\r\n\t[<index>]" },
    { "defaults", cmdDefaults, " - reset to defaults and reboot" },
    { "dfu", cmdStub, " - DFU mode on reboot" },
    { "diff", cmdDiff,
      " - list configuration changes from default\r\n\t"
      "[master|control_profile|mixer_profile|battery_profile|profile|rates|all] "
      "{showdefaults}" },
    { "dump", cmdDump,
      " - dump configuration\r\n\t"
      "[master|control_profile|mixer_profile|battery_profile|profile|rates|all] "
      "{showdefaults}" },
    { "eleres_bind", cmdStub, "" },
    { "exit", cmdExit, "" },
    { "feature", cmdFeature, " - configure features\r\n\tlist\r\n\t<+|->[name]" },
    { "blackbox", cmdStub,
      " - configure blackbox fields\r\n\tlist\r\n\t<+|->[name]" },
    { "flash_erase", cmdStub, " - erase flash chip" },
    { "flash_info", cmdStub, " - show flash chip info" },
    { "flash_read", cmdStub, "\r\n\t<length> <address>" },
    { "flash_write", cmdStub, "\r\n\t<address> <message>" },
    { "fwapproach", cmdFwApproach, " - Fixed Wing Approach Settings" },
    { "get", cmdGet, " - get variable value\r\n\t[name]" },
    { "gpspassthrough", cmdGpsPassthrough, " - passthrough gps to serial" },
    { "gpssats", cmdGpsSats, " - show GPS satellites" },
    { "help", cmdHelp, "" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "i2cread", cmdI2cRead,
      " - read I2C registers (project extension; no iNav counterpart)\r\n\t"
      "<addr> <reg> [len]" },
    { "i2cscan", cmdI2cScan, " - scan the I2C bus for devices" },
#endif
    { "led", cmdLed, " - configure leds" },
    { "ledpinpwm", cmdStub,
      " - start/stop PWM on LED pin, 0..100 duty ratio\r\n\t[<value>]\r\n" },
    { "map", cmdMap, " - configure rc channel order\r\n\t[<map>]" },
    { "memory", cmdStub, " - view memory usage" },
    { "mixer", cmdMixer,
      " - show the 16-servo mixer table\r\n\t"
      "<target> <source> <rate> <speed> <condition>" },
    { "mmix", cmdMotorMix, " - custom motor mixer" },
    { "mode", cmdMode,
      " - show output mode, validity, arm and active modes" },
    { "motor", cmdMotor, " - get/set motor\r\n\t<index> [<value>]" },
    { "msc", cmdStub, " - switch into msc mode" },
    { "play_sound", cmdStub, "\r\n\t[<index>]\r\n" },
    { "profile", cmdProfile, " - change profile\r\n\t[<index>]" },
    { "battery_profile", cmdBatteryProfile,
      " - change battery profile\r\n\t[<index>]" },
    { "mixer_profile", cmdMixerProfile,
      " - change mixer profile\r\n\t[<index>]" },
    { "rateprofile", cmdRateProfile,
      " - change rate profile\r\n\t[<index>]" },
    { "resource", cmdResource,
      " - list GPIO pin ownership\r\n\t[<pin>]" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "rx", cmdRx,
      " - show receiver provider, link state and channels" },
#endif
    { "rxrange", cmdRxRange, " - configure rx channel ranges" },
    { "safehome", cmdSafehome, " - safe home list" },
    { "save", cmdSave, " - save and reboot" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "sensors", cmdSensors, " - show sensor status" },
#endif
    { "serial", cmdSerial, " - configure serial ports" },
    { "serialpassthrough", cmdStub,
      " - passthrough serial data to port\r\n\t"
      "<id> [baud] [mode] : passthrough to serial" },
    { "servo", cmdServo,
      " - configure servo output travel\r\n\t"
      "<index> <min> <max> <middle> <rate>\r\n\treset" },
    { "logic", cmdLogic,
      " - configure logic conditions\r\n\t"
      "<rule> <enabled> <activatorId> <operation> <operand A type> "
      "<operand A value> <operand B type> <operand B value> <flags>\r\n"
      "\treset\r\n" },
    { "gvar", cmdGvar,
      " - configure global variables\r\n\t"
      "[<index> <value>]\r\n\treset" },
    { "pid", cmdPid,
      " - show PID gains and live runtime state\r\n\t[roll|pitch|yaw]" },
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
    { "smix", cmdSmix,
      " - servo mixer\r\n\t"
      "<rule> <servo> <source> <rate> <speed> <conditionId>\r\n\treset\r\n" },
    { "showdebug", cmdShowDebug, " - Show debug fields." },
    { "sd_info", cmdStub, " - sdcard info" },
    { "status", cmdStatus, " - show status" },
#ifndef CONSOLE_NO_SENSOR_TASKS
    { "tasks", cmdTasks, " - show task stats" },
#endif
    { "test_delay", cmdTestDelay, " - delay test\r\n\t<ms>" },
    { "temp_sensor", cmdStub, " - change temp sensor settings" },
    { "version", cmdVersion, " - show version" },
    { "wp", cmdWp, " - waypoint list" },
    { "osd_layout", cmdOsdLayout,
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

static const char *bootResetReasonName(uint32_t reason)
{
    switch (reason) {
    case 0:  return "unknown";
    case 1:  return "poweron";
    case 2:  return "external";
    case 3:  return "software";
    case 4:  return "panic";
    case 5:  return "int-wdt";
    case 6:  return "task-wdt";
    case 7:  return "wdt";
    case 8:  return "deepsleep";
    case 9:  return "brownout";
    case 10: return "sdio";
    case 11: return "usb";
    case 12: return "jtag";
    case 13: return "efuse";
    case 14: return "pwr-glitch";
    case 15: return "cpu-lockup";
    default: return NULL;
    }
}

static bool cmdBoot(int argc, char **argv)
{
    hal_boot_record_t record;
    const char *reason;
    char line[128];
    int n;

    (void)argc;
    (void)argv;

    if (halBootRecordGet == NULL || !halBootRecordGet(&record)) {
        writeStr("BOOT: record unavailable\r\n");
        return true;
    }

    reason = bootResetReasonName(record.resetReason);
    if (reason != NULL) {
        n = snprintf(line, sizeof(line), "BOOT: count=%lu reset=%s (%lu)\r\n",
                     (unsigned long)record.bootCount, reason,
                     (unsigned long)record.resetReason);
    } else {
        n = snprintf(line, sizeof(line), "BOOT: count=%lu reset=%lu\r\n",
                     (unsigned long)record.bootCount,
                     (unsigned long)record.resetReason);
    }
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }

    n = snprintf(line, sizeof(line),
                 "BOOT: last-on=%lus min-stack=%luB\r\n",
                 (unsigned long)record.lastOnTimeS,
                 (unsigned long)record.minStackFree);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }

    n = snprintf(line, sizeof(line),
                 "BOOT: hil-timeouts=%lu msp-drops=%lu\r\n",
                 (unsigned long)record.hilTimeoutCount,
                 (unsigned long)record.mspDropCount);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    return true;
}

static bool schedulerTaskRateHz(const char *name, unsigned long *hz)
{
    uint32_t count = schedulerTaskCount();

    for (uint32_t i = 0U; i < count; i++) {
        schedulerTaskInfo_t info;

        if (!schedulerGetTaskInfo(i, &info) || info.name == NULL ||
            strcmp(info.name, name) != 0) {
            continue;
        }
        *hz = (unsigned long)info.hz;
        return true;
    }
    return false;
}

static void formatSchedulerRate(char *out, size_t size, const char *taskName)
{
    unsigned long hz;

    if (schedulerTaskRateHz(taskName, &hz)) {
        snprintf(out, size, "%lu", hz);
    } else {
        snprintf(out, size, "n/a");
    }
}

/*
 * iNav fc/cli.c:4172-4201 and the io/osd.h:63-70 strings: one line per set
 * flag, resolved through the same mask the arm decision used.  The nav flag
 * expands into the blocker-specific message, as iNav cli.c:4188-4201 does.
 */
static void writeArmingDisabledReasons(uint32_t flags)
{
    if ((flags & ARMING_DISABLED_NAVIGATION_UNSAFE) != 0u) {
        uint32_t navMask = navArmingBlockerMask != NULL
                               ? navArmingBlockerMask()
                               : 0u;

        if ((navMask & NAV_ARMING_BLOCKER_MISSING_GPS_FIX) != 0u) {
            writeStr("  WAITING FOR GPS FIX\r\n");
        }
        if ((navMask & NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE) != 0u) {
            writeStr("  DISABLE NAVIGATION FIRST\r\n");
        }
        if ((navMask & NAV_ARMING_BLOCKER_FIRST_WAYPOINT_TOO_FAR) != 0u) {
            writeStr("  FIRST WP TOO FAR\r\n");
        }
    }
    if ((flags & ARMING_DISABLED_NOT_LEVEL) != 0u) {
        writeStr("  AIRCRAFT IS NOT LEVEL\r\n");
    }
    if ((flags & ARMING_DISABLED_SENSORS_CALIBRATING) != 0u) {
        writeStr("  SENSORS CALIBRATING\r\n");
    }
    if ((flags & ARMING_DISABLED_SYSTEM_OVERLOADED) != 0u) {
        writeStr("  SYSTEM OVERLOADED\r\n");
    }
    if ((flags & ARMING_DISABLED_COMPASS_NOT_CALIBRATED) != 0u) {
        writeStr("  COMPASS NOT CALIBRATED\r\n");
    }
    if ((flags & ARMING_DISABLED_ACCELEROMETER_NOT_CALIBRATED) != 0u) {
        writeStr("  ACCELEROMETER NOT CALIBRATED\r\n");
    }
    if ((flags & ARMING_DISABLED_ARM_SWITCH) != 0u) {
        writeStr("  DISABLE ARM SWITCH FIRST\r\n");
    }
    if ((flags & ARMING_DISABLED_HARDWARE_FAILURE) != 0u) {
        writeStr("  HARDWARE FAILURE\r\n");
    }
    if ((flags & ARMING_DISABLED_ROLLPITCH_NOT_CENTERED) != 0u) {
        writeStr("  ROLLPITCH NOT CENTERED\r\n");
    }
    if ((flags & ARMING_DISABLED_SERVO_AUTOTRIM) != 0u) {
        writeStr("  AUTOTRIM IS ACTIVE\r\n");
    }
    if ((flags & ARMING_DISABLED_CLI) != 0u) {
        writeStr("  CLI IS ACTIVE\r\n");
    }
    if ((flags & ARMING_DISABLED_NO_PREARM) != 0u) {
        writeStr("  NO PREARM\r\n");
    }
    if ((flags & ARMING_DISABLED_LANDING_DETECTED) != 0u) {
        writeStr("  LANDING\r\n");
    }
    if ((flags & ARMING_DISABLED_THROTTLE) != 0u) {
        writeStr("  THROTTLE IS NOT LOW\r\n");
    }
    if ((flags & ARMING_DISABLED_RC_LINK) != 0u) {
        writeStr("  NO RC LINK\r\n");
    }
    if ((flags & ARMING_DISABLED_BOXFAILSAFE) != 0u) {
        writeStr("  FAILSAFE MODE ENABLED\r\n");
    }
    if ((flags & ARMING_DISABLED_FAILSAFE_SYSTEM) != 0u) {
        writeStr("  DISABLED BY FAILSAFE\r\n");
    }
    if (flags == 0u) {
        writeStr("  none\r\n");
    }
}

static bool cmdStatus(int argc, char **argv)
{
    char text[128];
    char cycle[8];
    char pidRate[8];
    char rxRate[8];
    char systemRate[8];
    uint16_t cycleUs = mspFcSnapshotCycleTimeUs();

    (void)argc;
    (void)argv;
    writeVersion("");
    snprintf(text, sizeof(text), "System Uptime: %lu seconds\r\n",
             (unsigned long)(platformMillis() / 1000U));
    writeStr(text);

    /*
     * The control loop carries both PID processing and the RX bridge pass, so
     * all three rates come from that one registered slot; a missing slot has
     * no measurement and prints n/a. System load is the scheduler's busy
     * percentage for the last completed averaging window.
     */
    if (cycleUs != 0U) {
        snprintf(cycle, sizeof(cycle), "%u", (unsigned)cycleUs);
    } else {
        snprintf(cycle, sizeof(cycle), "n/a");
    }
    formatSchedulerRate(pidRate, sizeof(pidRate), "control+console");
    formatSchedulerRate(rxRate, sizeof(rxRate), "control+console");
    formatSchedulerRate(systemRate, sizeof(systemRate), "control+console");
    snprintf(text, sizeof(text),
             "System load: %lu%%, cycle time: %s, PID rate: %s, RX rate: %s, "
             "System rate: %s\r\n",
             (unsigned long)schedulerGetSystemLoadPercent(), cycle, pidRate,
             rxRate, systemRate);
    writeStr(text);
    {
        uint32_t flags = mspFcSnapshotArmingFlags != NULL
                             ? (mspFcSnapshotArmingFlags() &
                                (uint32_t)ARMING_DISABLED_ALL_FLAGS)
                             : 0u;

        snprintf(text, sizeof(text), "Arming disabled flags: 0x%08lx\r\n",
                 (unsigned long)flags);
        writeStr(text);
        writeArmingDisabledReasons(flags);
    }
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

/* Q16.16 -> "-12.50": integer-only split, truncating the fraction to 2 digits. */
static void writeQ16(char *out, size_t size, q16_t value)
{
    long raw = (long)value;
    bool negative = raw < 0;
    unsigned long magnitude = negative ? 0UL - (unsigned long)raw
                                       : (unsigned long)raw;
    unsigned long whole = magnitude >> 16;
    unsigned long frac = ((magnitude & 0xFFFFUL) * 100UL) >> 16;

    snprintf(out, size, "%s%lu.%02lu", negative ? "-" : "", whole, frac);
}

static void writePidAxisDebug(const char *name, const controlPidAxisDebug_t *axis)
{
    char sp[16];
    char meas[16];
    char output[16];
    char integ[16];
    char line[128];
    int n;

    writeQ16(sp, sizeof(sp), axis->rateSp);
    writeQ16(meas, sizeof(meas), axis->rateMeasured);
    writeQ16(output, sizeof(output), axis->output);
    writeQ16(integ, sizeof(integ), axis->integ);
    n = snprintf(line, sizeof(line), "%-6s sp=%s meas=%s out=%s integ=%s\r\n",
                 name, sp, meas, output, integ);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static void writePidLiveState(int first, int last)
{
    controlPidDebug_t debug;
    const controlPidAxisDebug_t *axes[PID_AXIS_COUNT];

    if (!controlGetPidDebug(&debug) || !debug.valid) {
        writeStr("pid: invalid\r\n");
        return;
    }
    axes[0] = &debug.roll;
    axes[1] = &debug.pitch;
    axes[2] = &debug.yaw;
    for (int axis = first; axis <= last; ++axis) {
        writePidAxisDebug(s_pidAxisNames[axis], axes[axis]);
    }
}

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
            char valueText[48];
            int n;

            (void)formatFixedQ(valueText, sizeof(valueText), angleKp,
                               CLI_Q16_SCALE);
            n = snprintf(line, sizeof(line), "angle_kp %s\r\n", valueText);

            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
    }
    writePidLiveState(first, last);
    return true;
}

/*
 * iNav printWaypoints (fc/cli.c:1593-1632): one header plus one line per
 * waypointList[] slot, format "wp %u %u %d %d %d %d %d %d %u".
 */
static void writeWaypointHeader(void)
{
    char line[48];
    uint16_t count = (waypointCount != NULL) ? waypointCount() : 0U;
    bool valid = (waypointListValid != NULL) && waypointListValid();
    int n = snprintf(line, sizeof(line), "#wp %u %svalid\r\n",
                     (unsigned)count, valid ? "" : "in");

    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static void writeWaypointLine(uint8_t slot)
{
    char line[96];
    waypoint_t wp;
    int n;

    memset(&wp, 0, sizeof(wp));
    if (waypointSlotGet != NULL) {
        (void)waypointSlotGet(slot, &wp);
    }
    n = snprintf(line, sizeof(line), "wp %u %u %ld %ld %ld %d %d %d %u\r\n",
                 (unsigned)slot, (unsigned)wp.action, (long)wp.lat,
                 (long)wp.lon, (long)wp.alt, (int)wp.p1, (int)wp.p2,
                 (int)wp.p3, (unsigned)wp.flag);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static void printWaypoints(void)
{
    writeWaypointHeader();
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        writeWaypointLine(i);
    }
}

static bool waypointActionSaved(uint8_t action)
{
    return action == NAV_WP_ACTION_WAYPOINT ||
           action == NAV_WP_ACTION_JUMP ||
           action == NAV_WP_ACTION_RTH ||
           action == NAV_WP_ACTION_HOLD_TIME ||
           action == NAV_WP_ACTION_LAND ||
           action == NAV_WP_ACTION_SET_POI ||
           action == NAV_WP_ACTION_SET_HEAD;
}

/*
 * iNav cliWaypoints "save" (fc/cli.c:1651-1676) validates the array up to the
 * NAV_WP_FLAG_LAST record before persisting it.  This model derives the count
 * and validity from the stored list itself, so the scan only gates the save.
 */
static void saveWaypoints(void)
{
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; i++) {
        waypoint_t wp;

        memset(&wp, 0, sizeof(wp));
        if (waypointSlotGet == NULL || !waypointSlotGet(i, &wp) ||
            !waypointActionSaved(wp.action)) {
            writeStr("### ERROR: Parse error\r\n");
            return;
        }
        if (wp.flag == NAV_WP_FLAG_LAST) {
            if (saveNonVolatileWaypointList != NULL) {
                (void)saveNonVolatileWaypointList();
            }
            return;
        }
    }
    writeStr("### ERROR: Parse error\r\n");
}

#define CLI_WP_ERROR                                                          \
    "### ERROR: wp expects <slot> <action> <lat> <lon> <alt> <p1> <p2> "      \
    "<p3> <flag>\r\n"

/* True when a dumped slot holds no mission point (all fields zero). */
static bool waypointRecordEmpty(const waypoint_t *wp)
{
    return wp->action == 0 && wp->lat == 0 && wp->lon == 0 && wp->alt == 0 &&
           wp->p1 == 0 && wp->p2 == 0 && wp->p3 == 0 && wp->flag == 0;
}

static bool cmdWp(int argc, char **argv)
{
    if (argc < 2) {
        printWaypoints();
        return true;
    }
    if (asciiEqualsIgnoreCase(argv[1], "reset")) {
        if (waypointClear != NULL) {
            waypointClear();
        }
        return true;
    }
    if (asciiEqualsIgnoreCase(argv[1], "load")) {
        if (loadNonVolatileWaypointList != NULL) {
            (void)loadNonVolatileWaypointList(true);
        }
        return true;
    }
    if (asciiEqualsIgnoreCase(argv[1], "save")) {
        saveWaypoints();
        return true;
    }
    {
        long long firstArgument;

        if (!parseNumeric(argv[1], &firstArgument) && argc != 10) {
            return true;
        }
    }

    {
        long long slotValue;
        long long actionValue;
        long long latValue;
        long long lonValue;
        long long altValue;
        long long p1Value;
        long long p2Value;
        long long p3Value;
        long long flagValue;
        waypoint_t wp;

        if (argc != 10 ||
            !parseNumeric(argv[1], &slotValue) ||
            !parseNumeric(argv[2], &actionValue) ||
            !parseNumeric(argv[3], &latValue) ||
            !parseNumeric(argv[4], &lonValue) ||
            !parseNumeric(argv[5], &altValue) ||
            !parseNumeric(argv[6], &p1Value) ||
            !parseNumeric(argv[7], &p2Value) ||
            !parseNumeric(argv[8], &p3Value) ||
            !parseNumeric(argv[9], &flagValue) ||
            slotValue < 0 || slotValue >= NAV_MAX_WAYPOINTS ||
            actionValue < 0 || actionValue > UINT8_MAX ||
            latValue < -900000000LL || latValue > 900000000LL ||
            lonValue < -1800000000LL || lonValue > 1800000000LL ||
            altValue < INT32_MIN || altValue > INT32_MAX ||
            p1Value < INT16_MIN || p1Value > INT16_MAX ||
            p2Value < INT16_MIN || p2Value > INT16_MAX ||
            p3Value < INT16_MIN || p3Value > INT16_MAX ||
            flagValue < 0 || flagValue > UINT8_MAX) {
            writeStr(CLI_WP_ERROR);
            return false;
        }

        memset(&wp, 0, sizeof(wp));
        wp.action = (uint8_t)actionValue;
        wp.lat = (int32_t)latValue;
        wp.lon = (int32_t)lonValue;
        wp.alt = (int32_t)altValue;
        wp.p1 = (int16_t)p1Value;
        wp.p2 = (int16_t)p2Value;
        wp.p3 = (int16_t)p3Value;
        wp.flag = (uint8_t)flagValue;

        /*
         * A full dump prints every mission slot.  Trailing slots are all-zero
         * records; storing them would extend the mission, so they are ignored.
         */
        if (wp.action == 0) {
            if (!waypointRecordEmpty(&wp)) {
                writeStr(CLI_WP_ERROR);
                return false;
            }
            return true;
        }
        if (!waypointActionSaved(wp.action)) {
            writeStr(CLI_WP_ERROR);
            return false;
        }
        if (waypointSet == NULL ||
            !waypointSet((uint8_t)(slotValue + 1), &wp)) {
            writeStr(CLI_WP_ERROR);
            return false;
        }
    }
    return true;
}

void consoleAbortCli(void)
{
    s_cliGeneration++;
    s_mode = CONSOLE_MODE_IDLE;
    s_uartCliIdentifier = SERIAL_PORT_NONE;
    s_cliPending = false;
    s_lineLen = 0;
    s_line[0] = '\0';
    s_promptPending = false;
    s_promptRedraw = false;
}

static void leaveCli(void)
{
    consoleAbortCli();
    /* iNav reboots on `exit` and Ctrl-D as well (cli.c:3252-3269). */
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

static int consoleReadUsb(uint8_t *buf, int cap)
{
    return serialRead(SERIAL_PORT_USB, buf, cap, 0);
}

static bool cmdGpsPassthrough(int argc, char **argv)
{
    static const cliPassthroughIo_t io = { consoleReadUsb, consoleWrite };

    (void)argc;
    (void)argv;

    if (gnssUartIsReady == NULL || !gnssUartIsReady() ||
        gnssPassthroughStart == NULL || !gnssPassthroughStart(&io)) {
        writeStr(CLI_UNAVAILABLE);
        return false;
    }
    s_passthroughActive = true;
    return true;
}

static const char *ubloxSigIdName(uint8_t gnssId, uint8_t sigId)
{
    switch (gnssId) {
    case 0:
        switch (sigId) {
        case 0: return "GPS L1C/A";
        case 3: return "GPS L2 CL";
        case 4: return "GPS L2 CM";
        case 6: return "GPS L5 I";
        case 7: return "GPS L5 Q";
        default: return "GPS Unknown";
        }
    case 1:
        return sigId == 0 ? "SBAS L1C/A" : "SBAS Unknown";
    case 2:
        switch (sigId) {
        case 0: return "Galileo E1 C";
        case 1: return "Galileo E1 B";
        case 3: return "Galileo E5 al";
        case 4: return "Galileo E5 aQ";
        case 5: return "Galileo E5 bl";
        case 6: return "Galileo E5 bQ";
        default: return "Galileo Unknown";
        }
    case 3:
        switch (sigId) {
        case 0: return "BeiDou B1I D1";
        case 1: return "BeiDou B1I D2";
        case 2: return "BeiDou B2I D1";
        case 3: return "BeiDou B2I D2";
        case 5: return "BeiDou B1C";
        case 7: return "BeiDou B2a";
        default: return "BeiDou Unknown";
        }
    case 5:
        switch (sigId) {
        case 0: return "QZSS L1C/A";
        case 1: return "QZSS L1S";
        case 4: return "QZSS L2 CM";
        case 5: return "QZSS L2 CL";
        case 8: return "QZSS L5 I";
        case 9: return "QZSS L5 Q";
        default: return "QZSS Unknown";
        }
    case 6:
        switch (sigId) {
        case 0: return "GLONASS L1 OF";
        case 2: return "GLONASS L2 OF";
        default: return "GLONASS Unknown";
        }
    default:
        return "Unknown GNSS/SigId";
    }
}

static const char *ubloxQualityName(uint8_t quality)
{
    switch (quality) {
    case 0: return "No signal";
    case 1: return "Searching signal...";
    case 2: return "Signal acquired";
    case 3: return "Signal detected but unusable";
    case 4: return "Code locked and time sync";
    case 5:
    case 6:
    case 7:
        return "Code and carrier locked and time sync";
    default:
        return "Unknown";
    }
}

static bool cmdGpsSats(int argc, char **argv)
{
    int32_t provider = -1;
    char line[128];

    (void)argc;
    (void)argv;

    if (gnssUartIsReady == NULL || !gnssUartIsReady() ||
        !paramGet("gps_provider", &provider) ||
        provider != (int32_t)GPS_PROVIDER_UBLOX) {
        writeStr("GPS is not UBLOX or does not report satelites.");
        return false;
    }

    writeStr("UBLOX Satelites\r\n");
    for (uint8_t slot = 0; slot < GNSS_UBX_MAX_SATELLITES; slot++) {
        gnssUbxSatellite_t sat;
        uint16_t health;

        if (gnssUbxGetSatellite == NULL || !gnssUbxGetSatellite(slot, &sat)) {
            continue;
        }
        snprintf(line, sizeof(line), "satelite[%d]: %d:%d\r\n",
                 (int)slot + 1, (int)sat.gnssId, (int)sat.svId);
        writeStr(line);
        snprintf(line, sizeof(line), "sigId: %d (%s)\r\n", (int)sat.sigId,
                 ubloxSigIdName(sat.gnssId, sat.sigId));
        writeStr(line);
        snprintf(line, sizeof(line), "signal strength: %i dbHz\r\n",
                 (int)sat.cno);
        writeStr(line);
        snprintf(line, sizeof(line), "quality: %i (%s)\r\n", (int)sat.quality,
                 ubloxQualityName(sat.quality));
        writeStr(line);
        snprintf(line, sizeof(line), "signal flags: 0x%02X\r\n",
                 (unsigned)sat.sigFlags);
        writeStr(line);
        health = (uint16_t)(sat.sigFlags & 0x03U);
        if (health == 1U) {
            writeStr("signal: Healthy\r\n");
        } else if (health == 2U) {
            writeStr("signal: Unhealthy\r\n");
        } else {
            snprintf(line, sizeof(line), "signal: Unknown (0x%X)\r\n",
                     (unsigned)health);
            writeStr(line);
        }
        writeStr("\r\n");
    }
    return true;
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

    if (asciiEqualsIgnoreCase(arg, "mag")) {
        if (calibStart(CALIB_MAG)) {
            writeStr("Calibration started: mag\r\n");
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
        if (state == CALIB_GYRO || state == CALIB_ACCEL ||
            state == CALIB_MAG) {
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
    case SENSOR_DEVICE_MAG: {
        magRawSample_t raw;

        if (!sensorBusGetMagPhysical(&mag)) {
            n = snprintf(data, sizeof(data), "no sample");
        } else if (sensorBusGetMagRaw(&raw)) {
            n = snprintf(data, sizeof(data), "mag %d %d %d raw %d %d %d",
                         (int)mag.mx, (int)mag.my, (int)mag.mz,
                         (int)raw.mx, (int)raw.my, (int)raw.mz);
        } else {
            n = snprintf(data, sizeof(data), "mag %d %d %d",
                         (int)mag.mx, (int)mag.my, (int)mag.mz);
        }
        break;
    }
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
    (void)argc;
    (void)argv;

    if (s_i2cScanPending) {
        writeStr("### ERROR: i2cscan already pending\r\n");
        return false;
    }
    s_i2cScanPending = true;
    s_i2cScanGeneration = s_cliGeneration;
    return true;
}

void consoleI2cService(void)
{
#ifndef CONSOLE_NO_SENSOR_TASKS
    char line[64];
    unsigned found = 0;

    if (!s_i2cScanPending) {
        return;
    }
    if (!consoleIsActive() || s_passthroughActive || s_dumpActive ||
        s_i2cScanGeneration != s_cliGeneration) {
        s_i2cScanPending = false;
        return;
    }
    s_i2cScanPending = false;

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
#endif
}

/*
 * Project extension (no iNav counterpart): read one or more registers from a
 * 7-bit I2C address. The number is hexadecimal when prefixed 0x, decimal
 * otherwise; a leading sign is rejected so "-1" cannot wrap into the range.
 */
static bool parseI2cNumber(const char *text, unsigned long *out)
{
    const char *digits = text;
    char *end = NULL;
    int base = 10;
    unsigned long value;

    if (text == NULL || text[0] == '\0') {
        return false;
    }
    if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        base = 16;
        digits = text + 2;
        if (digits[0] == '\0') {
            return false;
        }
    }
    for (const char *p = digits; *p != '\0'; ++p) {
        bool hexDigit = (*p >= '0' && *p <= '9') ||
                        (*p >= 'a' && *p <= 'f') ||
                        (*p >= 'A' && *p <= 'F');

        if (base == 16 ? !hexDigit : (*p < '0' || *p > '9')) {
            return false;
        }
    }
    value = strtoul(digits, &end, base);
    if (end == digits || *end != '\0') {
        return false;
    }
    *out = value;
    return true;
}

static bool cmdI2cRead(int argc, char **argv)
{
    char line[64];
    uint8_t data[16];
    unsigned long addr;
    unsigned long reg;
    unsigned long len = 1UL;

    if (argc < 3 || argc > 4) {
        writeStr("Usage: i2cread <addr> <reg> [len]\r\n");
        return false;
    }
    if (!parseI2cNumber(argv[1], &addr) || addr > 0x7FUL) {
        writeStr("### ERROR: i2cread address must be 0x00..0x7F\r\n");
        return false;
    }
    if (!parseI2cNumber(argv[2], &reg) || reg > 0xFFUL) {
        writeStr("### ERROR: i2cread register must be 0x00..0xFF\r\n");
        return false;
    }
    if (argc == 4 &&
        (!parseI2cNumber(argv[3], &len) || len < 1UL || len > sizeof(data))) {
        writeStr("### ERROR: i2cread length must be 1..16\r\n");
        return false;
    }

    if (!halI2cRead((uint8_t)addr, (uint8_t)reg, data, (size_t)len)) {
        snprintf(line, sizeof(line), "i2cread: 0x%02X [0x%02X] failed\r\n",
                 (unsigned)addr, (unsigned)reg);
        writeStr(line);
        return false;
    }
    for (unsigned long i = 0UL; i < len; ++i) {
        snprintf(line, sizeof(line), "i2cread: 0x%02X [0x%02X] = 0x%02X\r\n",
                 (unsigned)addr, (unsigned)(reg + i), (unsigned)data[i]);
        writeStr(line);
    }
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

    writeStr("Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)  Blk%(1s)\r\n");
    for (uint32_t i = 0U; i < count; i++) {
        schedulerTaskInfo_t info;
        uint32_t blockedPermille;
        int n;

        if (!schedulerGetTaskInfo(i, &info) || info.name == NULL) {
            continue;
        }
        /* Phase 0 split: loadPermille is CPU time of the last window and
         * blockedUs is the wall-time remainder, so the two shares together
         * reproduce the old wall-clock busy share. */
        blockedPermille = info.loadWindowUs != 0U
                              ? (uint32_t)(((uint64_t)info.blockedUs * 1000U) /
                                           info.loadWindowUs)
                              : 0U;
        if (blockedPermille > 1000U) {
            blockedPermille = 1000U;
        }
        n = snprintf(line, sizeof(line),
                     "%-20s %4lu  %8lu  %8lu  %8lu  %lu.%lu%%  %lu.%lu%%\r\n",
                     info.name, (unsigned long)info.hz,
                     (unsigned long)info.runs, (unsigned long)info.overruns,
                     (unsigned long)info.lastIntervalUs,
                     (unsigned long)(info.loadPermille / 10U),
                     (unsigned long)(info.loadPermille % 10U),
                     (unsigned long)(blockedPermille / 10U),
                     (unsigned long)(blockedPermille % 10U));
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }

    {
        uint32_t stackFreeBytes;
        uint32_t priority;

        if (platformPeriodicTaskInfo(&stackFreeBytes, &priority)) {
            int n = snprintf(line, sizeof(line),
                             "%-20s stack free: %lu B  priority: %lu\r\n",
                             "sched_periodic",
                             (unsigned long)stackFreeBytes,
                             (unsigned long)priority);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
    }
    if (fcControlLateTicks != NULL) {
        uint32_t lateTicks = fcControlLateTicks();

        if (lateTicks != 0U) {
            int n = snprintf(line, sizeof(line),
                             "control late ticks: %lu\r\n",
                             (unsigned long)lateTicks);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
    }
    return true;
}
#else
void consoleI2cService(void)
{
}
#endif

static uint32_t fixedQScale(const paramDef_t *p)
{
    return (p->type == PARAM_Q16) ? CLI_Q16_SCALE : CLI_Q15_SCALE;
}

/*
 * Q15 is stored as int16_t, so its representable range is INT16_MIN..INT16_MAX
 * even when a legacy table row carries INT32_MIN/INT32_MAX.  Do not derive the
 * CLI range from those wider bounds: att_accel_lpf is such a row and would
 * otherwise print a nonsensical -65536.000000..65535.999969.
 */
static int32_t fixedQMin(const paramDef_t *p)
{
    if (p->type != PARAM_Q15) {
        return p->min;
    }
    return (p->min > INT16_MIN) ? p->min : INT16_MIN;
}

static int32_t fixedQMax(const paramDef_t *p)
{
    if (p->type != PARAM_Q15) {
        return p->max;
    }
    return (p->max < INT16_MAX) ? p->max : INT16_MAX;
}

static bool isFixedQParam(const paramDef_t *p)
{
    return p != NULL && (p->type == PARAM_Q15 || p->type == PARAM_Q16);
}

static int formatFixedQ(char *text, size_t size, int32_t raw, uint32_t scale)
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

static bool parseFixedQ(const char *text, uint32_t scale, long long *out)
{
    static const uint32_t k_pow10[] = {
        1u, 10u, 100u, 1000u, 10000u, 100000u, 1000000u,
    };
    const char *cursor = text;
    uint64_t whole = 0;
    uint64_t frac = 0;
    uint32_t fracDigits = 0;
    uint64_t denom;
    uint64_t numerator;
    uint64_t rounded;
    bool negative = false;
    bool sawDigit = false;
    bool sawDot = false;

    if (*cursor == '+' || *cursor == '-') {
        negative = (*cursor == '-');
        ++cursor;
    }
    for (; *cursor != '\0'; ++cursor) {
        unsigned digit;

        if (*cursor == '.') {
            if (sawDot) {
                return false;
            }
            sawDot = true;
            continue;
        }
        if (*cursor < '0' || *cursor > '9') {
            return false;
        }
        sawDigit = true;
        digit = (unsigned)(*cursor - '0');
        if (!sawDot) {
            if (whole > (UINT64_MAX - 9u) / 10u) {
                return false;
            }
            whole = whole * 10u + digit;
        } else {
            if (fracDigits >= 6u) {
                return false;
            }
            frac = frac * 10u + digit;
            ++fracDigits;
        }
    }
    if (!sawDigit) {
        return false;
    }

    denom = k_pow10[fracDigits];
    if (whole > (uint64_t)INT64_MAX / denom) {
        return false;
    }
    numerator = whole * denom + frac;
    if (numerator > ((uint64_t)INT64_MAX - denom / 2u) / scale) {
        return false;
    }
    rounded = (numerator * scale + denom / 2u) / denom;
    *out = negative ? -(long long)rounded : (long long)rounded;
    return true;
}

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

    /*
     * iNav prints the lookup name for MODE_LOOKUP and never the raw index
     * (cli.c:490-503).  dump/get/set therefore all show "BMP085", not "2".
     */
    if (p->enumTable != NULL && p->enumTable->count > 0) {
        const char *name = paramEnumValueName(p->enumTable, value);

        if (name != NULL) {
            writeStr(name);
        } else {
            n = snprintf(text, sizeof(text), "%d", (int)value);
            writeStr("### ERROR: VALUE ");
            if (n > 0 && n < (int)sizeof(text)) {
                writeStr(text);
            }
            writeStr(" OUT OF RANGE FOR ");
            writeStr(p->name);
            writeStr("\r\n");
        }
        return;
    }

    if (isFixedQParam(p)) {
        n = formatFixedQ(text, sizeof(text), value, fixedQScale(p));
    } else {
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
    }
    if (n > 0 && n < (int)sizeof(text)) {
        writeStr(text);
    }
    if (!full) {
        return;
    }
    if (isFixedQParam(p)) {
        char minText[48];
        char maxText[48];

        (void)formatFixedQ(minText, sizeof(minText), fixedQMin(p), fixedQScale(p));
        (void)formatFixedQ(maxText, sizeof(maxText), fixedQMax(p), fixedQScale(p));
        n = snprintf(text, sizeof(text), " %s %s", minText, maxText);
    } else {
        n = snprintf(text, sizeof(text), " %d %u", (int)p->min,
                     (unsigned)p->max);
    }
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
     * (inav-6.0/src/main/fc/cli.c:534-556).  The separator is a comma followed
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

    if (isFixedQParam(p)) {
        char minText[48];
        char maxText[48];

        (void)formatFixedQ(minText, sizeof(minText), fixedQMin(p), fixedQScale(p));
        (void)formatFixedQ(maxText, sizeof(maxText), fixedQMax(p), fixedQScale(p));
        writeStr("Allowed range: ");
        writeStr(minText);
        writeStr(" - ");
        writeStr(maxText);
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

/*
 * The mixer-profile and battery-profile settings below are PG-owned fields,
 * not C1 parameters.  iNav exposes them through settings.yaml; this CLI
 * resolves them explicitly so dump/get/set keep the same spelling.
 */
typedef enum {
    PG_SETTING_NONE = 0,
    PG_SETTING_PLATFORM_TYPE,
    PG_SETTING_HAS_FLAPS,
    PG_SETTING_MOTORSTOP_ON_LOW,
    PG_SETTING_MODEL_PREVIEW_TYPE,
    PG_SETTING_MIXER_SWITCH_TRANS_TIMER,
    PG_SETTING_THROTTLE_IDLE,
    PG_SETTING_THROTTLE_SCALE
} pgSetting_t;

#define CLI_THROTTLE_IDLE_MAX_BITS    0x41F00000u /* 30.0f */
#define CLI_THROTTLE_SCALE_MAX_BITS   0x3F800000u /* 1.0f */
#define CLI_THROTTLE_IDLE_DEFAULT_BITS 0x41000000u /* 8.0f */
#define CLI_THROTTLE_SCALE_DEFAULT_BITS 0x3F800000u /* 1.0f */

static const char *const s_platformTypeNames[] = {
    "MULTIROTOR", "AIRPLANE", "HELICOPTER", "TRICOPTER",
    "ROVER", "BOAT", "OTHER"
};

static mixerConfig_t *activeMixerConfigMutable(void)
{
    uint8_t index = systemConfig.current_mixer_profile_index;

    if (index >= MAX_MIXER_PROFILE_COUNT) {
        index = 0;
    }
    return &mixerProfiles[index].mixer_config;
}

static const mixerConfig_t *activeMixerConfigConst(void)
{
    return activeMixerConfigMutable();
}

static batteryProfile_t *activeBatteryProfileMutable(void)
{
    uint8_t index = systemConfig.current_battery_profile_index;

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }
    return &batteryProfiles[index];
}

static const batteryProfile_t *activeBatteryProfileConst(void)
{
    return activeBatteryProfileMutable();
}

static uint32_t batteryProfileFloatBits(const batteryProfile_t *profile,
                                        bool idle)
{
    uint32_t bits;
    const void *source = idle
        ? (const void *)&profile->motor.throttleIdle
        : (const void *)&profile->motor.throttleScale;

    memcpy(&bits, source, sizeof(bits));
    return bits;
}

static void batteryProfileSetFloatBits(batteryProfile_t *profile, bool idle,
                                       uint32_t bits)
{
    void *target = idle
        ? (void *)&profile->motor.throttleIdle
        : (void *)&profile->motor.throttleScale;

    memcpy(target, &bits, sizeof(bits));
}

static const char *platformTypeName(uint8_t value)
{
    if (value >= sizeof(s_platformTypeNames) / sizeof(s_platformTypeNames[0])) {
        return NULL;
    }
    return s_platformTypeNames[value];
}

static pgSetting_t pgSettingByName(const char *name)
{
    if (strcmp(name, "platform_type") == 0) {
        return PG_SETTING_PLATFORM_TYPE;
    }
    if (strcmp(name, "has_flaps") == 0) {
        return PG_SETTING_HAS_FLAPS;
    }
    if (strcmp(name, "motorstop_on_low") == 0) {
        return PG_SETTING_MOTORSTOP_ON_LOW;
    }
    if (strcmp(name, "model_preview_type") == 0) {
        return PG_SETTING_MODEL_PREVIEW_TYPE;
    }
    if (strcmp(name, "mixer_switch_trans_timer") == 0) {
        return PG_SETTING_MIXER_SWITCH_TRANS_TIMER;
    }
    if (strcmp(name, "throttle_idle") == 0) {
        return PG_SETTING_THROTTLE_IDLE;
    }
    if (strcmp(name, "throttle_scale") == 0) {
        return PG_SETTING_THROTTLE_SCALE;
    }
    return PG_SETTING_NONE;
}

static const char *pgSettingName(pgSetting_t setting)
{
    switch (setting) {
    case PG_SETTING_PLATFORM_TYPE:
        return "platform_type";
    case PG_SETTING_HAS_FLAPS:
        return "has_flaps";
    case PG_SETTING_MOTORSTOP_ON_LOW:
        return "motorstop_on_low";
    case PG_SETTING_MODEL_PREVIEW_TYPE:
        return "model_preview_type";
    case PG_SETTING_MIXER_SWITCH_TRANS_TIMER:
        return "mixer_switch_trans_timer";
    case PG_SETTING_THROTTLE_IDLE:
        return "throttle_idle";
    case PG_SETTING_THROTTLE_SCALE:
        return "throttle_scale";
    default:
        return "";
    }
}

static int32_t pgSettingGetValue(pgSetting_t setting)
{
    const mixerConfig_t *config = activeMixerConfigConst();
    const batteryProfile_t *battery = activeBatteryProfileConst();

    switch (setting) {
    case PG_SETTING_PLATFORM_TYPE:
        return (int32_t)config->platformType;
    case PG_SETTING_HAS_FLAPS:
        return (int32_t)config->hasFlaps;
    case PG_SETTING_MOTORSTOP_ON_LOW:
        return (int32_t)config->motorstopOnLow;
    case PG_SETTING_MODEL_PREVIEW_TYPE:
        return (int32_t)(int16_t)config->appliedMixerPreset;
    case PG_SETTING_MIXER_SWITCH_TRANS_TIMER:
        return (int32_t)config->switchTransitionTimer;
    case PG_SETTING_THROTTLE_IDLE:
        return (int32_t)batteryProfileFloatBits(battery, true);
    case PG_SETTING_THROTTLE_SCALE:
        return (int32_t)batteryProfileFloatBits(battery, false);
    default:
        return 0;
    }
}

static bool parseOnOff(const char *text, long long *out)
{
    if (asciiEqualsIgnoreCase(text, "ON")) {
        *out = 1;
        return true;
    }
    if (asciiEqualsIgnoreCase(text, "OFF")) {
        *out = 0;
        return true;
    }
    return false;
}

/*
 * Float-profile CLI precision contract:
 * parseDecimalFloatBits() accepts a no-exponent non-negative decimal with at
 * most four fractional digits (an optional leading '-' is parsed to signed
 * bits and rejected by the range check).  It rejects NaN/Inf, empty strings,
 * invalid characters, exponents and >4 fractional digits, and converts the
 * 10^-4-scaled integer to IEEE-754 binary32 with integer-only
 * round-to-nearest-even math (no %f/strtof/float/double).
 * formatFloatBits() prints an integer without a decimal point, otherwise up
 * to four fractional digits with trailing zeros trimmed; finer MSP values are
 * displayed rounded to the 10^-4 grid.  CLI set/dump/replay is therefore
 * exact on 10^-4 grid values and normalizes finer values when rewritten.
 */
static bool parseDecimalFloatBits(const char *text, uint32_t *outBits)
{
    const char *p;
    uint64_t intPart = 0u;
    uint32_t fracPart = 0u;
    int fracDigits = 0;
    bool negative = false;
    bool sawDigit = false;
    uint64_t scaled;
    int highestBit = 0;
    int exponent;
    int shift;
    uint64_t numerator;
    uint64_t denominator;
    uint64_t quotient;
    uint64_t remainder;
    uint32_t bits;

    if (text == NULL || outBits == NULL) {
        return false;
    }
    p = text;
    if (*p == '-') {
        negative = true;
        ++p;
    }
    while (*p >= '0' && *p <= '9') {
        uint32_t digit = (uint32_t)(*p - '0');

        if (intPart > (UINT64_MAX - (uint64_t)digit) / 10u) {
            return false;
        }
        intPart = intPart * 10u + digit;
        sawDigit = true;
        ++p;
    }
    if (*p == '.') {
        ++p;
        while (*p >= '0' && *p <= '9') {
            if (fracDigits >= 4) {
                return false;
            }
            fracPart = fracPart * 10u + (uint32_t)(*p - '0');
            ++fracDigits;
            sawDigit = true;
            ++p;
        }
    }
    if (!sawDigit || *p != '\0') {
        return false;
    }
    while (fracDigits < 4) {
        fracPart *= 10u;
        ++fracDigits;
    }
    if (intPart > (UINT64_MAX - (uint64_t)fracPart) / 10000u) {
        return false;
    }
    scaled = intPart * 10000u + (uint64_t)fracPart;
    if (scaled == 0u) {
        *outBits = negative ? 0x80000000u : 0u;
        return true;
    }

    {
        uint64_t probe = scaled;

        while (probe > 1u) {
            probe >>= 1;
            ++highestBit;
        }
    }
    exponent = highestBit - 13;
    if (exponent >= 51) {
        return false;
    }
    if (exponent >= 0) {
        if (scaled < (10000ULL << exponent)) {
            --exponent;
        }
    } else if ((scaled << (-exponent)) < 10000ULL) {
        --exponent;
    }
    if (exponent > 127 || exponent < -126) {
        return false;
    }

    shift = 23 - exponent;
    if (shift >= 0) {
        if (shift >= 64 || scaled > (UINT64_MAX >> shift)) {
            return false;
        }
        numerator = scaled << shift;
        denominator = 10000u;
    } else {
        int rightShift = -shift;

        if (rightShift >= 64 || 10000u > (UINT64_MAX >> rightShift)) {
            return false;
        }
        numerator = scaled;
        denominator = 10000ULL << rightShift;
    }
    quotient = numerator / denominator;
    remainder = numerator % denominator;
    if (remainder > denominator - remainder ||
        (remainder == denominator - remainder && (quotient & 1u) != 0u)) {
        ++quotient;
    }
    if (quotient >= (1ULL << 24)) {
        quotient >>= 1;
        ++exponent;
        if (exponent > 127) {
            return false;
        }
    }
    if (quotient < (1ULL << 23)) {
        return false;
    }
    bits = ((uint32_t)(exponent + 127) << 23) |
           (uint32_t)(quotient - (1ULL << 23));
    if (negative) {
        bits |= 0x80000000u;
    }
    *outBits = bits;
    return true;
}

static bool formatFloatBits(uint32_t bits, char *out, size_t outSize)
{
    uint32_t exponent = (bits >> 23) & 0xFFu;
    uint32_t mantissa = bits & 0x7FFFFFu;
    bool negative = (bits & 0x80000000u) != 0u;
    uint64_t scaled = 0u;
    uint64_t whole;
    uint64_t fraction;
    char fractionText[8];
    size_t length;
    int written;

    if (out == NULL || outSize == 0u || exponent == 0xFFu) {
        return false;
    }
    if (exponent != 0u) {
        uint64_t significand = (1ULL << 23) | mantissa;
        uint64_t numerator = significand * 10000u;
        int shift = 150 - (int)exponent;

        if (shift <= 0) {
            int leftShift = -shift;

            if (leftShift >= 64 ||
                numerator > (UINT64_MAX >> leftShift)) {
                return false;
            }
            scaled = numerator << leftShift;
        } else if (shift < 64) {
            uint64_t quotient = numerator >> shift;
            uint64_t remainder = numerator - (quotient << shift);
            uint64_t half = 1ULL << (shift - 1);

            if (remainder > half ||
                (remainder == half && (quotient & 1u) != 0u)) {
                ++quotient;
            }
            scaled = quotient;
        }
    }
    whole = scaled / 10000u;
    fraction = scaled % 10000u;
    if (fraction == 0u) {
        written = snprintf(out, outSize, "%s%llu",
                           negative && scaled != 0u ? "-" : "",
                           (unsigned long long)whole);
        return written > 0 && (size_t)written < outSize;
    }
    (void)snprintf(fractionText, sizeof(fractionText), "%04llu",
                   (unsigned long long)fraction);
    length = strlen(fractionText);
    while (length > 0u && fractionText[length - 1u] == '0') {
        fractionText[--length] = '\0';
    }
    written = snprintf(out, outSize, "%s%llu.%s",
                       negative && scaled != 0u ? "-" : "",
                       (unsigned long long)whole, fractionText);
    return written > 0 && (size_t)written < outSize;
}

static bool floatBitsInRange(uint32_t bits, uint32_t maxBits)
{
    if ((bits & 0x80000000u) != 0u) {
        return false;
    }
    if ((bits & 0x7F800000u) == 0x7F800000u) {
        return false;
    }
    return bits <= maxBits;
}

static bool pgSettingParseValue(pgSetting_t setting, const char *text,
                                long long *out)
{
    long long value;

    if (setting == PG_SETTING_THROTTLE_IDLE ||
        setting == PG_SETTING_THROTTLE_SCALE) {
        uint32_t bits;

        if (!parseDecimalFloatBits(text, &bits)) {
            return false;
        }
        *out = (long long)bits;
        return true;
    }
    if (setting == PG_SETTING_PLATFORM_TYPE) {
        for (size_t i = 0;
             i < sizeof(s_platformTypeNames) / sizeof(s_platformTypeNames[0]);
             ++i) {
            if (asciiEqualsIgnoreCase(text, s_platformTypeNames[i])) {
                *out = (long long)i;
                return true;
            }
        }
    }
    if ((setting == PG_SETTING_HAS_FLAPS ||
         setting == PG_SETTING_MOTORSTOP_ON_LOW) &&
        parseOnOff(text, &value)) {
        *out = value;
        return true;
    }
    if (!parseNumeric(text, &value)) {
        return false;
    }
    *out = value;
    return true;
}

static bool pgSettingSetValue(pgSetting_t setting, long long value)
{
    mixerConfig_t *config = activeMixerConfigMutable();
    batteryProfile_t *battery = activeBatteryProfileMutable();

    switch (setting) {
    case PG_SETTING_PLATFORM_TYPE:
        if (value < PLATFORM_MULTIROTOR || value > PLATFORM_OTHER) {
            return false;
        }
        config->platformType = (uint8_t)value;
        mixerUpdateStateFlags();
        return true;
    case PG_SETTING_HAS_FLAPS:
        if (value < 0 || value > 1) {
            return false;
        }
        config->hasFlaps = (uint8_t)value;
        return true;
    case PG_SETTING_MOTORSTOP_ON_LOW:
        if (value < 0 || value > 1) {
            return false;
        }
        config->motorstopOnLow = (uint8_t)value;
        return true;
    case PG_SETTING_MODEL_PREVIEW_TYPE:
        if (value < -1 || value > 32767) {
            return false;
        }
        config->appliedMixerPreset = (uint16_t)(int16_t)value;
        return true;
    case PG_SETTING_MIXER_SWITCH_TRANS_TIMER:
        if (value < 0 || value > 200) {
            return false;
        }
        config->switchTransitionTimer = (uint16_t)value;
        return true;
    case PG_SETTING_THROTTLE_IDLE: {
        uint32_t bits;

        if (value < 0 || value > 0xFFFFFFFFLL) {
            return false;
        }
        bits = (uint32_t)value;
        if (!floatBitsInRange(bits, CLI_THROTTLE_IDLE_MAX_BITS)) {
            return false;
        }
        batteryProfileSetFloatBits(battery, true, bits);
        return true;
    }
    case PG_SETTING_THROTTLE_SCALE: {
        uint32_t bits;

        if (value < 0 || value > 0xFFFFFFFFLL) {
            return false;
        }
        bits = (uint32_t)value;
        if (!floatBitsInRange(bits, CLI_THROTTLE_SCALE_MAX_BITS)) {
            return false;
        }
        batteryProfileSetFloatBits(battery, false, bits);
        return true;
    }
    default:
        return false;
    }
}

static void writePgSettingValue(pgSetting_t setting)
{
    char text[32];

    if (setting == PG_SETTING_PLATFORM_TYPE) {
        const char *name =
            platformTypeName((uint8_t)pgSettingGetValue(setting));

        if (name != NULL) {
            writeStr(name);
            return;
        }
    }
    if (setting == PG_SETTING_THROTTLE_IDLE ||
        setting == PG_SETTING_THROTTLE_SCALE) {
        if (formatFloatBits((uint32_t)pgSettingGetValue(setting), text,
                            sizeof(text))) {
            writeStr(text);
        } else {
            writeStr("0");
        }
        return;
    }
    (void)snprintf(text, sizeof(text), "%d", (int)pgSettingGetValue(setting));
    writeStr(text);
}

static void writePgSettingRange(pgSetting_t setting)
{
    if (setting == PG_SETTING_PLATFORM_TYPE) {
        writeStr("Allowed values:");
        for (size_t i = 0;
             i < sizeof(s_platformTypeNames) / sizeof(s_platformTypeNames[0]);
             ++i) {
            writeStr(i == 0 ? " " : ", ");
            writeStr(s_platformTypeNames[i]);
        }
        writeStr("\r\n");
        return;
    }
    writeStr("Allowed range: ");
    switch (setting) {
    case PG_SETTING_HAS_FLAPS:
    case PG_SETTING_MOTORSTOP_ON_LOW:
        writeStr("0 - 1\r\n");
        break;
    case PG_SETTING_MODEL_PREVIEW_TYPE:
        writeStr("-1 - 32767\r\n");
        break;
    case PG_SETTING_MIXER_SWITCH_TRANS_TIMER:
        writeStr("0 - 200\r\n");
        break;
    case PG_SETTING_THROTTLE_IDLE:
        writeStr("0 - 30\r\n");
        break;
    case PG_SETTING_THROTTLE_SCALE:
        writeStr("0 - 1\r\n");
        break;
    default:
        writeStr("0 - 0\r\n");
        break;
    }
}

static void writePgSettingLine(pgSetting_t setting, bool full)
{
    writeStr(pgSettingName(setting));
    writeStr(" = ");
    writePgSettingValue(setting);
    writeStr("\r\n");
    if (full) {
        writePgSettingRange(setting);
        writeStr("\r\n");
    }
}

static void writeCraftNameGet(void)
{
    writeStr("name = ");
    if (systemConfig.craftName[0] == ' ') {
        writeStr("\"");
        writeStr(systemConfig.craftName);
        writeStr("\"");
    } else {
        writeStr(systemConfig.craftName);
    }
    writeStr("\r\nMax. length: 16\r\n\r\n");
}

static bool printParamsContaining(const char *filter)
{
    int count = paramCount();
    int matched = 0;

    if (filter[0] == '\0' || strcmp(filter, "name") == 0) {
        writeCraftNameGet();
        if (filter[0] != '\0') {
            return true;
        }
    }

    for (int i = 0; i < count; ++i) {
        const paramDef_t *p = paramAt(i);
        const char *displayName;
        int32_t value = 0;

        if (p == NULL || p->name == NULL) {
            continue;
        }
        displayName = p->name;
        if (strstr(displayName, filter) == NULL) {
            continue;
        }
        if (!paramGet(p->name, &value)) {
            continue;
        }
        writeStr(displayName);
        writeStr(" = ");
        writeParamValue(p, value, false);
        writeStr("\r\n");
        writeParamRange(p);
        writeStr("\r\n");
        ++matched;
    }

    if (filter[0] != '\0') {
        static const pgSetting_t specials[] = {
            PG_SETTING_PLATFORM_TYPE,
            PG_SETTING_HAS_FLAPS,
            PG_SETTING_MOTORSTOP_ON_LOW,
            PG_SETTING_MODEL_PREVIEW_TYPE,
            PG_SETTING_MIXER_SWITCH_TRANS_TIMER,
            PG_SETTING_THROTTLE_IDLE,
            PG_SETTING_THROTTLE_SCALE
        };

        for (size_t i = 0; i < sizeof(specials) / sizeof(specials[0]); ++i) {
            if (strstr(pgSettingName(specials[i]), filter) == NULL) {
                continue;
            }
            writePgSettingLine(specials[i], true);
            ++matched;
        }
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

/*
 * Supported feature names in print order.  LED_STRIP owns the iNav mask bit;
 * BEEPER and STATUS_LED are CLI-only project extensions with no iNav bit and
 * are read and written through their own parameters
 * (docs/fc/inav-cli-compat.md).
 */
typedef struct {
    const char *name;
    uint32_t mask;
    const char *param;
} featureNameDef_t;

static const featureNameDef_t s_featureNames[] = {
    { "RX_PPM", FEATURE_RX_PPM, NULL },
    { "VBAT", FEATURE_VBAT, NULL },
    { "GPS", FEATURE_GPS, NULL },
    { "TELEMETRY", FEATURE_TELEMETRY, NULL },
    { "CURRENT_METER", FEATURE_CURRENT_METER, NULL },
    { "REVERSIBLE_MOTORS", FEATURE_REVERSIBLE_MOTORS, NULL },
    { "RSSI_ADC", FEATURE_RSSI_ADC, NULL },
    { "LED_STRIP", FEATURE_LED_STRIP, NULL },
    { "DASHBOARD", FEATURE_DASHBOARD, NULL },
    { "BLACKBOX", FEATURE_BLACKBOX, NULL },
    { "TRANSPONDER", FEATURE_TRANSPONDER, NULL },
    { "AIRMODE", FEATURE_AIRMODE, NULL },
    { "SUPEREXPO_RATES", FEATURE_SUPEREXPO_RATES, NULL },
    { "VTX", FEATURE_VTX, NULL },
    { "PWM_OUTPUT_ENABLE", FEATURE_PWM_OUTPUT_ENABLE, NULL },
    { "OSD", FEATURE_OSD, NULL },
    { "FW_LAUNCH", FEATURE_FW_LAUNCH, NULL },
    { "FW_AUTOTRIM", FEATURE_FW_AUTOTRIM, NULL },
    { "STATUS_LED", 0, "feature_status_led" },
    { "BEEPER", 0, "feature_beeper" },
};

#define FEATURE_NAME_COUNT \
    (sizeof(s_featureNames) / sizeof(s_featureNames[0]))

static bool featureNameEnabled(const featureNameDef_t *feature)
{
    int32_t value = 0;

    if (feature->param == NULL) {
        return (featureMask() & feature->mask) != 0;
    }
    return paramGet(feature->param, &value) && value != 0;
}

static bool featureNameSet(const featureNameDef_t *feature, bool enabled)
{
    uint32_t mask;

    if (feature->param != NULL) {
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
        if (strcmp(feature->param, "feature_status_led") == 0 &&
            statusLedSetFeatureEnabled != NULL) {
            return statusLedSetFeatureEnabled(enabled);
        }
#endif
        return paramSet(feature->param, enabled ? 1 : 0, NULL);
    }
    mask = featureMask();
    mask = enabled ? (mask | feature->mask) : (mask & ~feature->mask);
    if (!featureApplyMask(mask)) {
        return false;
    }
    rcModesRebuildActiveBoxes();
    return true;
}

static void writeFeatureList(const char *label, bool enabledOnly)
{
    writeStr(label);
    for (size_t i = 0; i < FEATURE_NAME_COUNT; ++i) {
        if (enabledOnly && !featureNameEnabled(&s_featureNames[i])) {
            continue;
        }
        writeStr(" ");
        writeStr(s_featureNames[i].name);
    }
    writeStr("\r\n");
}

static bool cmdFeature(int argc, char **argv)
{
    const char *name;
    bool enable = true;

    if (argc <= 1) {
        writeFeatureList("Enabled:", true);
        return true;
    }
    if (asciiEqualsIgnoreCase(argv[1], "list")) {
        writeFeatureList("Available:", false);
        return true;
    }

    name = argv[1];
    if (*name == '+') {
        ++name;
    } else if (*name == '-') {
        enable = false;
        ++name;
    }

    for (size_t i = 0; i < FEATURE_NAME_COUNT; ++i) {
        if (asciiEqualsIgnoreCase(name, s_featureNames[i].name)) {
            return featureNameSet(&s_featureNames[i], enable);
        }
    }

    writeStr("### ERROR: Invalid name\r\n");
    return false;
}

static void writeCurrentSettings(bool full)
{
    int count = paramCount();

    writeStr("Current settings:\r\n");
    writeStr("name = ");
    writeStr(systemConfig.craftName);
    writeStr("\r\n");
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

static void writeLedConfigLine(uint16_t index)
{
    const ledConfig_t *config = ledConfigGet(index);
    char serialized[32];
    char line[64];

    ledEffectGenerateConfig(config, serialized, sizeof(serialized));
    (void)snprintf(line, sizeof(line), "led %u %s\r\n", (unsigned)index,
                   serialized);
    writeStr(line);
}

static bool cmdLed(int argc, char **argv)
{
    long long index;

    if (argc <= 1) {
        for (uint16_t i = 0; i < LED_CONFIG_MAX_STRIP_LENGTH; ++i) {
            writeLedConfigLine(i);
        }
        return true;
    }

    if (!parseNumeric(argv[1], &index) || index < 0 ||
        index >= (long long)LED_CONFIG_MAX_STRIP_LENGTH) {
        writeStr("### ERROR: led index 0..127\r\n");
        return false;
    }

    if (argc == 2) {
        writeLedConfigLine((uint16_t)index);
        return true;
    }
    if (argc != 3) {
        writeStr("### ERROR: led expects <index> <x>,<y>:<dirs>:<funcs>"
                 ":<color>\r\n");
        return false;
    }
    if (!ledEffectParseConfig((uint16_t)index, argv[2])) {
        writeStr("### ERROR: Invalid LED config\r\n");
        return false;
    }
    return true;
}

static void writeColorLine(uint8_t index)
{
    const ledHsv_t *color = ledConfigColor(index);
    char line[48];

    if (color == NULL) {
        return;
    }
    (void)snprintf(line, sizeof(line), "color %u %d,%u,%u\r\n",
                   (unsigned)index, (int)color->h, (unsigned)color->s,
                   (unsigned)color->v);
    writeStr(line);
}

static bool cmdColor(int argc, char **argv)
{
    long long index;

    if (argc <= 1) {
        for (uint8_t i = 0; i < LED_CONFIG_COLOR_COUNT; ++i) {
            writeColorLine(i);
        }
        return true;
    }

    if (!parseNumeric(argv[1], &index) || index < 0 ||
        index >= (long long)LED_CONFIG_COLOR_COUNT) {
        writeStr("### ERROR: color index 0..15\r\n");
        return false;
    }

    if (argc == 2) {
        writeColorLine((uint8_t)index);
        return true;
    }
    if (argc != 3 || !ledEffectParseColor((uint8_t)index, argv[2])) {
        writeStr("### ERROR: Invalid color\r\n");
        return false;
    }
    return true;
}

static void writeModeColorLine(uint8_t mode, uint8_t function)
{
    char line[48];
    uint8_t color = (mode == LED_CONFIG_SPECIAL_MODE)
                        ? ledConfigSpecialColor(function)
                        : ledConfigModeColor(mode, function);

    (void)snprintf(line, sizeof(line), "mode_color %u %u %u\r\n",
                   (unsigned)mode, (unsigned)function, (unsigned)color);
    writeStr(line);
}

static void printModeColors(void)
{
    for (uint8_t mode = 0; mode < LED_CONFIG_MODE_COUNT; mode++) {
        for (uint8_t function = 0; function < LED_CONFIG_DIRECTION_COUNT;
             function++) {
            writeModeColorLine(mode, function);
        }
    }
    for (uint8_t special = 0; special < LED_CONFIG_SPECIAL_COLOR_COUNT;
         special++) {
        writeModeColorLine(LED_CONFIG_SPECIAL_MODE, special);
    }
}

static bool cmdModeColor(int argc, char **argv)
{
    long long mode;
    long long function;
    long long color;

    if (argc <= 1) {
        printModeColors();
        return true;
    }
    if (argc != 4 ||
        !parseNumeric(argv[1], &mode) ||
        !parseNumeric(argv[2], &function) ||
        !parseNumeric(argv[3], &color) ||
        mode < 0 || mode > LED_CONFIG_SPECIAL_MODE ||
        color < 0 || color >= (long long)LED_CONFIG_COLOR_COUNT) {
        writeStr("### ERROR: mode_color expects <mode 0..6> <function> "
                 "<color 0..15>\r\n");
        return false;
    }

    if (mode == LED_CONFIG_SPECIAL_MODE) {
        if (function < 0 ||
            function >= (long long)LED_CONFIG_SPECIAL_COLOR_COUNT ||
            !ledConfigSetSpecialColor((uint8_t)function, (uint8_t)color)) {
            writeStr("### ERROR: mode_color expects <mode 0..6> <function> "
                     "<color 0..15>\r\n");
            return false;
        }
    } else if (function < 0 ||
               function >= (long long)LED_CONFIG_DIRECTION_COUNT ||
               !ledConfigSetModeColor((uint8_t)mode, (uint8_t)function,
                                      (uint8_t)color)) {
        writeStr("### ERROR: mode_color expects <mode 0..6> <function> "
                 "<color 0..15>\r\n");
        return false;
    }

    writeModeColorLine((uint8_t)mode, (uint8_t)function);
    return true;
}

static void writeFwApproachLine(uint8_t index)
{
    const navFwAutolandApproach_t *approach = fwAutolandApproach(index);
    char line[96];
    int n;

    if (approach == NULL) {
        return;
    }
    n = snprintf(line, sizeof(line), "fwapproach %u %d %d %u %d %d %u\r\n",
                 (unsigned)index, (int)approach->approachAlt,
                 (int)approach->landAlt,
                 (unsigned)approach->approachDirection,
                 (int)approach->landApproachHeading1,
                 (int)approach->landApproachHeading2,
                 (unsigned)approach->isSeaLevelRef);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static void printFwApproaches(void)
{
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; ++i) {
        writeFwApproachLine(i);
    }
}

static bool cmdFwApproach(int argc, char **argv)
{
    if (argc <= 1) {
        printFwApproaches();
        return true;
    }
    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        resetFwAutolandApproach(-1);
        return true;
    }
    if (argc == 8) {
        long long index;
        long long approachAlt;
        long long landAlt;
        long long direction;
        long long heading1;
        long long heading2;
        long long seaLevel;
        navFwAutolandApproach_t approach;

        if (parseNumeric(argv[1], &index) &&
            parseNumeric(argv[2], &approachAlt) &&
            parseNumeric(argv[3], &landAlt) &&
            parseNumeric(argv[4], &direction) &&
            parseNumeric(argv[5], &heading1) &&
            parseNumeric(argv[6], &heading2) &&
            parseNumeric(argv[7], &seaLevel) &&
            index >= 0 && index < FW_AUTOLAND_APPROACH_COUNT &&
            approachAlt >= INT32_MIN && approachAlt <= INT32_MAX &&
            landAlt >= INT32_MIN && landAlt <= INT32_MAX &&
            (direction == 0 || direction == 1) &&
            heading1 >= -360 && heading1 <= 360 &&
            heading2 >= -360 && heading2 <= 360 &&
            (seaLevel == 0 || seaLevel == 1)) {
            approach.approachAlt = (int32_t)approachAlt;
            approach.landAlt = (int32_t)landAlt;
            approach.approachDirection =
                (fwAutolandApproachDirection_e)direction;
            approach.landApproachHeading1 = (int16_t)heading1;
            approach.landApproachHeading2 = (int16_t)heading2;
            approach.isSeaLevelRef = seaLevel != 0;
            if (fwAutolandSetApproach((uint8_t)index, &approach)) {
                return true;
            }
        }
    }

    writeStr("### ERROR: fwapproach expects <index> <approachAlt> <landAlt> "
             "<direction> <heading1> <heading2> <isSeaLevelRef>\r\n");
    return false;
}

static void writeOsdLayoutLine(uint8_t layout, uint8_t item)
{
    uint16_t position = osdLayouts()->item_pos[layout][item];
    char line[64];
    int n;

    n = snprintf(line, sizeof(line), "osd_layout %u %u %u %u %c\r\n",
                 (unsigned)layout, (unsigned)item, (unsigned)OSD_X(position),
                 (unsigned)OSD_Y(position),
                 (position & OSD_VISIBLE_FLAG) != 0 ? 'V' : 'H');
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static void printOsdLayout(int layout, int item)
{
    for (int currentLayout = 0; currentLayout < OSD_LAYOUT_COUNT;
         ++currentLayout) {
        if (layout >= 0 && layout != currentLayout) {
            continue;
        }
        for (int currentItem = 0; currentItem < OSD_ITEM_COUNT; ++currentItem) {
            if (item >= 0 && item != currentItem) {
                continue;
            }
            writeOsdLayoutLine((uint8_t)currentLayout, (uint8_t)currentItem);
        }
    }
}

static bool cmdOsdLayout(int argc, char **argv)
{
    long long layout;
    long long item;
    long long col;
    long long row;

    if (argc <= 1) {
        printOsdLayout(-1, -1);
        return true;
    }
    if (!parseNumeric(argv[1], &layout) || layout < 0 ||
        layout >= OSD_LAYOUT_COUNT) {
        writeStr("### ERROR: osd_layout expects <layout 0..3> "
                 "[<item 0..166> [<col 0..29> <row 0..15> [V|H]]]\r\n");
        return false;
    }
    if (argc == 2) {
        printOsdLayout((int)layout, -1);
        return true;
    }
    if (!parseNumeric(argv[2], &item) || item < 0 ||
        item >= OSD_ITEM_COUNT) {
        writeStr("### ERROR: osd_layout expects <layout 0..3> "
                 "[<item 0..166> [<col 0..29> <row 0..15> [V|H]]]\r\n");
        return false;
    }
    if (argc == 3) {
        printOsdLayout((int)layout, (int)item);
        return true;
    }
    if ((argc == 5 || argc == 6) &&
        parseNumeric(argv[3], &col) && parseNumeric(argv[4], &row) &&
        col >= 0 && col < OSD_COLS && row >= 0 && row < OSD_ROWS) {
        uint16_t position;
        bool visible;

        position = osdLayouts()->item_pos[layout][item];
        visible = (position & OSD_VISIBLE_FLAG) != 0;
        if (argc == 6) {
            if (asciiEqualsIgnoreCase(argv[5], "V")) {
                visible = true;
            } else if (asciiEqualsIgnoreCase(argv[5], "H")) {
                visible = false;
            } else {
                writeStr("### ERROR: osd_layout visibility expects V or H\r\n");
                return false;
            }
        }
        osdLayouts()->item_pos[layout][item] =
            (uint16_t)(OSD_POS(col, row) |
                       (visible ? OSD_VISIBLE_FLAG : 0));
        return true;
    }

    writeStr("### ERROR: osd_layout expects <layout 0..3> "
             "[<item 0..166> [<col 0..29> <row 0..15> [V|H]]]\r\n");
    return false;
}

/*
 * iNav CLI accepts either a number or a lookup-table name for MODE_LOOKUP
 * settings (inav-6.0/src/main/fc/cli.c:3620-3640, sl_strcasecmp).  The local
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
    int n;

    n = snprintf(line, sizeof(line), "aux %u %u %u %u %u\r\n",
                 (unsigned)index, (unsigned)permanentId,
                 (unsigned)condition->auxChannelIndex,
                 (unsigned)startUs, (unsigned)endUs);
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

    /*
     * Older dump output appended the runtime state word; accept and ignore it
     * so those saved line sets still load.
     */
    bool hasLegacyState = argc == 7 &&
                          (asciiEqualsIgnoreCase(argv[6], "idle") ||
                           asciiEqualsIgnoreCase(argv[6], "active"));
    if ((argc != 6 && !hasLegacyState) ||
        !parseNumeric(argv[1], &index) ||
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
    int n;

    (void)argc;
    (void)argv;

    /*
     * iNav stops the servo mixer dump at the first rule whose rate is zero
     * (cli.c:1951-1957), so an empty table prints the header only.
     */
    for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
        servoMixer_t rule;

        memset(&rule, 0, sizeof(rule));
        rule.conditionId = -1;
        (void)servoMixerGet(i, &rule);
        if (rule.rate == 0) {
            break;
        }
        n = snprintf(line, sizeof(line), "mixer %u %s %ld %u %d\r\n",
                     (unsigned)rule.targetChannel,
                     inputSourceName(rule.inputSource), (long)rule.rate,
                     (unsigned)rule.speed, (int)rule.conditionId);
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
    }
    return true;
}

/*
 * mmix unit chain (see docs/archive/fc/PLAN-full-alignment.md):
 *   CLI thousandths -> storage  q16 = milli * 65536 / 1000
 *   storage -> CLI              milli = q16 * 1000 / 65536
 *   storage -> MSP wire         wire = clamp(q16 * 1000 / 65536 + 2000, 0, 4000)
 * "mmix 0 1500 0 0 0" stores 98304, reads back 1500 and encodes wire 3500.
 */
#define CLI_MMIX_VALUE_MAX 2000
#define CLI_MMIX_ERROR                                                         \
    "### ERROR: mmix expects <index 0..11> <throttle> <roll> <pitch> <yaw> "   \
    "(-2000..2000)\r\n"
#define CLI_MOTOR_ERROR                                                        \
    "### ERROR: motor expects <index 0..11> [<value 1000..2000>]\r\n"

static int32_t mmixMilliToQ16(int32_t milli)
{
    return (int32_t)(((int64_t)milli * Q16_ONE) / 1000);
}

static int32_t mmixQ16ToMilli(int32_t value)
{
    return (int32_t)(((int64_t)value * 1000) / Q16_ONE);
}

static void printMotorMixTable(void)
{
    char line[96];

    for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
        motorMixer_t entry;
        int n;

        if (!motorMixerGet(i, &entry)) {
            continue;
        }
        n = snprintf(line, sizeof(line), "mmix %u %ld %ld %ld %ld\r\n",
                     (unsigned)i, (long)mmixQ16ToMilli(entry.throttle),
                     (long)mmixQ16ToMilli(entry.roll),
                     (long)mmixQ16ToMilli(entry.pitch),
                     (long)mmixQ16ToMilli(entry.yaw));
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
        }
        if (entry.throttle == 0) {
            break;
        }
    }
}

static bool cmdMotorMix(int argc, char **argv)
{
    if (argc == 1) {
        printMotorMixTable();
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
            motorMixer_t entry;

            if (motorMixerGet(i, &entry)) {
                entry.throttle = 0;
                (void)motorMixerSet(i, &entry);
            }
        }
        return true;
    }

    if (argc == 6) {
        long long indexValue;
        long long throttleValue;
        long long rollValue;
        long long pitchValue;
        long long yawValue;
        motorMixer_t entry;

        if (parseNumeric(argv[1], &indexValue) &&
            parseNumeric(argv[2], &throttleValue) &&
            parseNumeric(argv[3], &rollValue) &&
            parseNumeric(argv[4], &pitchValue) &&
            parseNumeric(argv[5], &yawValue) &&
            indexValue >= 0 && indexValue < MAX_SUPPORTED_MOTORS &&
            throttleValue >= -CLI_MMIX_VALUE_MAX &&
            throttleValue <= CLI_MMIX_VALUE_MAX &&
            rollValue >= -CLI_MMIX_VALUE_MAX &&
            rollValue <= CLI_MMIX_VALUE_MAX &&
            pitchValue >= -CLI_MMIX_VALUE_MAX &&
            pitchValue <= CLI_MMIX_VALUE_MAX &&
            yawValue >= -CLI_MMIX_VALUE_MAX &&
            yawValue <= CLI_MMIX_VALUE_MAX &&
            motorMixerGet((uint8_t)indexValue, &entry)) {
            entry.throttle = mmixMilliToQ16((int32_t)throttleValue);
            entry.roll = mmixMilliToQ16((int32_t)rollValue);
            entry.pitch = mmixMilliToQ16((int32_t)pitchValue);
            entry.yaw = mmixMilliToQ16((int32_t)yawValue);
            if (motorMixerSet((uint8_t)indexValue, &entry)) {
                printMotorMixTable();
                return true;
            }
        }
    }

    writeStr(CLI_MMIX_ERROR);
    return false;
}

static bool cmdMotor(int argc, char **argv)
{
    char line[64];
    long long indexValue;
    long long motorValue;
    int32_t *slot;
    int n;

    if (argc == 1) {
        for (uint8_t i = 0; i < MAX_SUPPORTED_MOTORS; i++) {
            slot = motorDisarmedMutable(i);
            if (slot == NULL) {
                continue;
            }
            n = snprintf(line, sizeof(line), "motor %u: %d\r\n",
                         (unsigned)i, (int)*slot);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
        return true;
    }

    if ((argc != 2 && argc != 3) || !parseNumeric(argv[1], &indexValue) ||
        indexValue < 0 || indexValue >= MAX_SUPPORTED_MOTORS) {
        writeStr(CLI_MOTOR_ERROR);
        return false;
    }

    slot = motorDisarmedMutable((uint8_t)indexValue);
    if (slot == NULL) {
        writeStr(CLI_MOTOR_ERROR);
        return false;
    }

    if (argc == 3) {
        if (!parseNumeric(argv[2], &motorValue) ||
            motorValue < (long long)MIXER_MIN_US ||
            motorValue > (long long)MIXER_MAX_US) {
            writeStr(CLI_MOTOR_ERROR);
            return false;
        }
        *slot = (int32_t)motorValue;
    }

    n = snprintf(line, sizeof(line), "motor %lld: %d\r\n", indexValue,
                 (int)*slot);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    return true;
}

/*
 * Same bounds the MSP2_INAV_SET_SERVO_MIXER handler enforces
 * (main/protocol/msp/msp_fc.c handleInavServoMixerSet): target < the logical
 * servo ceiling, input < INPUT_SOURCE_COUNT, the signed wire rate within
 * +-MIXER_WIRE_RATE_MAX and conditionId -1..MAX_LOGIC_CONDITIONS-1.  Wire 0xFF
 * is the same value as -1, so both spellings are accepted.
 */
#define CLI_SMIX_ERROR                                                        \
    "### ERROR: smix expects <rule 0..31> <servo 0..15> <source 0..38> "     \
    "<rate -1000..1000> <speed 0..255> <condition -1..63>\r\n"

static bool parseSmixCondition(long long value, int8_t *out)
{
    if (value == 0xFF) {
        value = -1;
    }
    if (value < -1 || value >= (long long)MAX_LOGIC_CONDITIONS) {
        return false;
    }
    *out = (int8_t)value;
    return true;
}

static bool cmdSmix(int argc, char **argv)
{
    char line[96];

    if (argc == 1) {
        uint8_t count = mixerLoadTable();

        for (uint8_t i = 0; i < count; i++) {
            servoMixer_t rule;
            int n;

            if (!servoMixerGet(i, &rule)) {
                continue;
            }
            n = snprintf(line, sizeof(line), "smix %d %d %d %d %d %d\r\n",
                         (int)i, (int)rule.targetChannel,
                         (int)rule.inputSource, (int)rule.rate,
                         (int)rule.speed, (int)rule.conditionId);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        servoMixer_t zeroed;

        memset(&zeroed, 0, sizeof(zeroed));
        for (uint8_t i = 0; i < MAX_SERVO_RULES; i++) {
            (void)servoMixerSet(i, &zeroed);
        }
        loadCustomServoMixer();
        return true;
    }

    if (argc == 6 || argc == 7) {
        long long ruleValue;
        long long targetValue;
        long long inputValue;
        long long rateValue;
        long long speedValue;
        long long conditionValue = -1;
        servoMixer_t rule;

        if (parseNumeric(argv[1], &ruleValue) &&
            parseNumeric(argv[2], &targetValue) &&
            parseNumeric(argv[3], &inputValue) &&
            parseNumeric(argv[4], &rateValue) &&
            parseNumeric(argv[5], &speedValue) &&
            (argc == 6 || parseNumeric(argv[6], &conditionValue)) &&
            ruleValue >= 0 && ruleValue < MAX_SERVO_RULES &&
            targetValue >= 0 && targetValue < MAX_SUPPORTED_SERVOS &&
            inputValue >= 0 && inputValue < INPUT_SOURCE_COUNT &&
            rateValue >= -MIXER_WIRE_RATE_MAX &&
            rateValue <= MIXER_WIRE_RATE_MAX &&
            speedValue >= 0 && speedValue <= UINT8_MAX &&
            parseSmixCondition(conditionValue, &rule.conditionId)) {
            rule.targetChannel = (uint8_t)targetValue;
            rule.inputSource = (uint8_t)inputValue;
            rule.rate = (int16_t)rateValue;
            rule.speed = (uint8_t)speedValue;
            if (servoMixerSet((uint8_t)ruleValue, &rule)) {
                loadCustomServoMixer();
                return true;
            }
        }
    }

    writeStr(CLI_SMIX_ERROR);
    return false;
}

/*
 * iNav cliServo() bounds (cli.c:1934-1943): min/max inside the servo output
 * range, middle inside min..max and the trim rate inside +-125.
 */
#define CLI_SERVO_MIN_US   500
#define CLI_SERVO_MAX_US   2500
#define CLI_SERVO_RATE_MAX 125
#define CLI_SERVO_ERROR                                                       \
    "### ERROR: servo expects <index 0..15> <min> <max> <middle> "            \
    "<rate -125..125>\r\n"

static bool cmdServo(int argc, char **argv)
{
    char line[96];

    if (argc == 1) {
        for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
            int n = snprintf(line, sizeof(line), "servo %u %d %d %d %d\r\n",
                             (unsigned)i, (int)servoParams[i].min,
                             (int)servoParams[i].max,
                             (int)servoParams[i].middle,
                             (int)servoParams[i].rate);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        servoParamsReset();
        return true;
    }

    if (argc == 6) {
        long long indexValue;
        long long minValue;
        long long maxValue;
        long long middleValue;
        long long rateValue;

        if (parseNumeric(argv[1], &indexValue) &&
            parseNumeric(argv[2], &minValue) &&
            parseNumeric(argv[3], &maxValue) &&
            parseNumeric(argv[4], &middleValue) &&
            parseNumeric(argv[5], &rateValue) &&
            indexValue >= 0 && indexValue < MAX_SUPPORTED_SERVOS &&
            minValue >= CLI_SERVO_MIN_US &&
            minValue <= CLI_SERVO_MAX_US &&
            maxValue >= CLI_SERVO_MIN_US &&
            maxValue <= CLI_SERVO_MAX_US &&
            middleValue >= minValue && middleValue <= maxValue &&
            rateValue >= -CLI_SERVO_RATE_MAX &&
            rateValue <= CLI_SERVO_RATE_MAX) {
            servoParam_t *param = &servoParams[(uint8_t)indexValue];

            param->min = (int16_t)minValue;
            param->max = (int16_t)maxValue;
            param->middle = (int16_t)middleValue;
            param->rate = (int8_t)rateValue;
            return true;
        }
    }

    writeStr(CLI_SERVO_ERROR);
    return false;
}

static bool parseBounded(const char *text, long long min, long long max,
                         long long *out)
{
    long long value;

    if (!parseNumeric(text, &value) || value < min || value > max) {
        return false;
    }
    *out = value;
    return true;
}

/*
 * Safehome rows, ported from iNav 8.0.0 fc/cli.c:1504-1519 (`printSafeHomes`)
 * and 1521-1563 (`cliSafeHomes`).  Row format is the official
 * "safehome %u %u %d %d" (index, enabled, lat, lon).
 */
#define CLI_SAFEHOME_ERROR                                                    \
    "### ERROR: safehome expects <index 0..7> <enabled 0|1> <lat> <lon>, "    \
    "or reset\r\n"

static void writeSafehomeLine(uint8_t index)
{
    const navSafeHome_t *home =
        safeHomeConfigAt != NULL ? safeHomeConfigAt(index) : NULL;
    char line[80];
    int n;

    if (home == NULL) {
        return;
    }
    n = snprintf(line, sizeof(line), "safehome %u %u %d %d\r\n",
                 (unsigned)index, (unsigned)home->enabled, (int)home->lat,
                 (int)home->lon);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static bool cmdSafehome(int argc, char **argv)
{
    navSafeHome_t *home;
    long long index;
    long long enabled;
    long long lat;
    long long lon;

    if (safeHomeConfigAt == NULL || safeHomeConfigMutable == NULL) {
        writeStr(CLI_UNAVAILABLE);
        return false;
    }
    if (argc == 1) {
        for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
            writeSafehomeLine(i);
        }
        return true;
    }
    if (asciiEqualsIgnoreCase(argv[1], "reset")) {
        if (safehomeReset == NULL) {
            writeStr(CLI_UNAVAILABLE);
            return false;
        }
        safehomeReset();
        return true;
    }
    if (argc != 5 ||
        !parseBounded(argv[1], 0, MAX_SAFE_HOMES - 1, &index) ||
        !parseBounded(argv[2], 0, 1, &enabled) ||
        !parseBounded(argv[3], INT32_MIN, INT32_MAX, &lat) ||
        !parseBounded(argv[4], INT32_MIN, INT32_MAX, &lon)) {
        writeStr(CLI_SAFEHOME_ERROR);
        return false;
    }
    home = safeHomeConfigMutable((uint8_t)index);
    if (home == NULL) {
        writeStr(CLI_SAFEHOME_ERROR);
        return false;
    }
    home->enabled = (uint8_t)enabled;
    home->lat = (int32_t)lat;
    home->lon = (int32_t)lon;
    return true;
}

/*
 * Receiver map vocabulary in iNav's canonical AERT order: AERT1234.  The
 * string is indexed by raw receiver slot and names the function on that slot,
 * matching iNav printMap()/parseRcChannels() (rx/rx.c:72,800).
 */
static const char s_mapVocab[] = "AERT1234";

#define CLI_MAP_USAGE "map <7-char-or-8-char string>\r\n"
#define CLI_MAP_ERROR                                                        \
    "### ERROR: map expects a 4-8 character AERT1234 permutation\r\n"
#define CLI_RXRANGE_ERROR                                                    \
    "### ERROR: rxrange expects <channel 0..15> <min> <max>\r\n"

static bool mapStringIsDefault(void)
{
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        if (rxInputConfig.channelMap[i] != (uint8_t)(i + 1u)) {
            return false;
        }
    }
    return true;
}

static bool rxRangeChannelIsDefault(uint8_t channel)
{
    return rxInputConfig.rxrangeMin[channel] == 1000u &&
           rxInputConfig.rxrangeMax[channel] == 2000u;
}

static bool rxRangeIsDefault(void)
{
    for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
        if (!rxRangeChannelIsDefault(i)) {
            return false;
        }
    }
    return true;
}

static bool mapStringFromConfig(char *out, size_t capacity)
{
    bool placed[RX_MAP_COUNT] = {false};

    if (out == NULL || capacity < (size_t)RX_MAP_COUNT + 1u) {
        return false;
    }

    memset(out, 0, (size_t)RX_MAP_COUNT + 1u);
    for (uint8_t i = 0; i < RX_MAP_COUNT; i++) {
        uint8_t slot = rxInputConfig.channelMap[i];

        if (slot >= 1u && slot <= RX_MAP_COUNT) {
            out[slot - 1u] = s_mapVocab[i];
            placed[slot - 1u] = true;
        }
    }

    uint8_t next = 0;
    for (uint8_t slot = 0; slot < RX_MAP_COUNT; slot++) {
        if (placed[slot]) {
            continue;
        }
        while (next < RX_MAP_COUNT &&
               memchr(out, s_mapVocab[next], RX_MAP_COUNT) != NULL) {
            ++next;
        }
        if (next >= RX_MAP_COUNT) {
            return false;
        }
        out[slot] = s_mapVocab[next++];
    }
    out[RX_MAP_COUNT] = '\0';
    return true;
}

/*
 * Build the re-importable "map <string>\r\n" line.  Single source for both the
 * standalone `map` read-back and the `dump` block so they cannot disagree.
 */
static bool formatMapString(char *out, size_t capacity)
{
    char map[RX_MAP_COUNT + 1u];
    int n;

    if (out == NULL || capacity == 0u ||
        !mapStringFromConfig(map, sizeof(map))) {
        return false;
    }
    n = snprintf(out, capacity, "map %s\r\n", map);
    return n > 0 && (size_t)n < capacity;
}

static bool parseMapString(const char *text, uint8_t map[RX_MAP_COUNT])
{
    bool usedLogical[RX_MAP_COUNT] = {false};
    size_t length;

    if (text == NULL) {
        return false;
    }
    length = strlen(text);
    if (length < 4u || length > RX_MAP_COUNT) {
        return false;
    }

    for (size_t pos = 0; pos < length; pos++) {
        char c = text[pos];
        const char *found;

        if (c >= 'a' && c <= 'z') {
            c = (char)(c - 'a' + 'A');
        }
        found = strchr(s_mapVocab, c);
        size_t logical;

        if (found == NULL) {
            return false;
        }
        logical = (size_t)(found - s_mapVocab);
        if (usedLogical[logical]) {
            return false;
        }
        usedLogical[logical] = true;
        map[logical] = (uint8_t)(pos + 1u);
    }

    uint8_t next = (uint8_t)(length + 1u);
    for (uint8_t logical = 0; logical < RX_MAP_COUNT; logical++) {
        if (!usedLogical[logical]) {
            map[logical] = next++;
        }
    }
    return true;
}

static bool cmdMap(int argc, char **argv)
{
    if (argc == 1) {
        char line[32];

        if (formatMapString(line, sizeof(line))) {
            writeStr(line);
        }
        return true;
    }
    if (argc == 2) {
        uint8_t map[RX_MAP_COUNT];

        if (parseMapString(argv[1], map)) {
            memcpy(rxInputConfig.channelMap, map, sizeof(map));
            return true;
        }
    }
    writeStr(CLI_MAP_ERROR);
    return false;
}

static bool cmdRxRange(int argc, char **argv)
{
    if (argc == 1) {
        char line[64];

        for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
            if (rxRangeChannelIsDefault(i)) {
                continue;
            }
            int n = snprintf(line, sizeof(line), "rxrange %u %u %u\r\n",
                             (unsigned)i,
                             (unsigned)rxInputConfig.rxrangeMin[i],
                             (unsigned)rxInputConfig.rxrangeMax[i]);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
        return true;
    }
    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        for (uint8_t i = 0; i < RX_RANGE_CHANNEL_COUNT; i++) {
            rxInputConfig.rxrangeMin[i] = 1000u;
            rxInputConfig.rxrangeMax[i] = 2000u;
        }
        return true;
    }
    if (argc == 4) {
        long long channel;
        long long minUs;
        long long maxUs;

        if (parseNumeric(argv[1], &channel) &&
            parseNumeric(argv[2], &minUs) &&
            parseNumeric(argv[3], &maxUs) &&
            channel >= 0 && channel < (long long)RX_RANGE_CHANNEL_COUNT &&
            minUs >= 1000 && maxUs <= 2000 && minUs < maxUs) {
            rxInputConfig.rxrangeMin[channel] = (uint16_t)minUs;
            rxInputConfig.rxrangeMax[channel] = (uint16_t)maxUs;
            return true;
        }
    }
    writeStr(CLI_RXRANGE_ERROR);
    return false;
}

/*
 * Logic-condition records mirror the 14-byte MSP2_INAV_SET_LOGIC_CONDITIONS
 * payload field order (main/protocol/msp/msp_fc.c handleLogicConditionSet):
 * enabled, activatorId, operation, A.type, A.value, B.type, B.value, flags.
 * Operand types are the six values logic_condition_engine.c understands
 * (VALUE 0 .. GVAR 5); every other operation is rejected by
 * logicConditionOperationSupported().
 */
#define CLI_LOGIC_OPERAND_TYPE_COUNT 6
#define CLI_LOGIC_ERROR                                                       \
    "### ERROR: logic expects <rule 0..63> <enabled 0|1> <activator -1..63> " \
    "<operation> <aType 0..5> <aValue> <bType 0..5> <bValue> "                \
    "<flags 0..255>\r\n"

static bool logicConditionIsDefault(const logicCondition_t *condition)
{
    return condition->enabled == 0 &&
           condition->activatorId == -1 &&
           condition->operation == 0 &&
           condition->operandA.type == 0 &&
           condition->operandA.value == 0 &&
           condition->operandB.type == 0 &&
           condition->operandB.value == 0 &&
           condition->flags == 0;
}

/* Index of the last non-default rule plus one; 0 when every rule is default. */
static unsigned logicConditionsLastNonDefault(void)
{
    for (unsigned i = MAX_LOGIC_CONDITIONS; i > 0; --i) {
        logicCondition_t condition;

        if (logicConditionsGet((uint8_t)(i - 1), &condition) &&
            !logicConditionIsDefault(&condition)) {
            return i;
        }
    }
    return 0;
}

static bool logicConditionsHaveNonDefault(void)
{
    return logicConditionsLastNonDefault() > 0;
}

static void writeLogicCondition(uint8_t index,
                                const logicCondition_t *condition)
{
    char line[96];
    int n = snprintf(line, sizeof(line),
                     "logic %u %u %d %u %u %ld %u %ld %u\r\n",
                     (unsigned)index, (unsigned)condition->enabled,
                     (int)condition->activatorId,
                     (unsigned)condition->operation,
                     (unsigned)condition->operandA.type,
                     (long)condition->operandA.value,
                     (unsigned)condition->operandB.type,
                     (long)condition->operandB.value,
                     (unsigned)condition->flags);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

static bool cmdLogic(int argc, char **argv)
{
    if (argc == 1) {
        unsigned last = logicConditionsLastNonDefault();

        for (unsigned i = 0; i < last; ++i) {
            logicCondition_t condition;

            if (logicConditionsGet((uint8_t)i, &condition) &&
                !logicConditionIsDefault(&condition)) {
                writeLogicCondition((uint8_t)i, &condition);
            }
        }
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        logicConditionsInit();
        return true;
    }

    if (argc == 10) {
        long long rule;
        long long enabled;
        long long activator;
        long long operation;
        long long aType;
        long long aValue;
        long long bType;
        long long bValue;
        long long flags;
        logicCondition_t condition;

        if (parseNumeric(argv[1], &rule) &&
            parseNumeric(argv[2], &enabled) &&
            parseNumeric(argv[3], &activator) &&
            parseNumeric(argv[4], &operation) &&
            parseNumeric(argv[5], &aType) &&
            parseNumeric(argv[6], &aValue) &&
            parseNumeric(argv[7], &bType) &&
            parseNumeric(argv[8], &bValue) &&
            parseNumeric(argv[9], &flags) &&
            rule >= 0 && rule < MAX_LOGIC_CONDITIONS &&
            (enabled == 0 || enabled == 1) &&
            activator >= -1 && activator < MAX_LOGIC_CONDITIONS &&
            operation >= 0 && operation <= UINT8_MAX &&
            logicConditionOperationSupported((uint8_t)operation) &&
            aType >= 0 && aType < CLI_LOGIC_OPERAND_TYPE_COUNT &&
            aValue >= INT32_MIN && aValue <= INT32_MAX &&
            bType >= 0 && bType < CLI_LOGIC_OPERAND_TYPE_COUNT &&
            bValue >= INT32_MIN && bValue <= INT32_MAX &&
            flags >= 0 && flags <= UINT8_MAX) {
            memset(&condition, 0, sizeof(condition));
            condition.enabled = (uint8_t)enabled;
            condition.activatorId = (int8_t)activator;
            condition.operation = (uint8_t)operation;
            condition.operandA.type = (uint8_t)aType;
            condition.operandA.value = (int32_t)aValue;
            condition.operandB.type = (uint8_t)bType;
            condition.operandB.value = (int32_t)bValue;
            condition.flags = (uint8_t)flags;
            if (logicConditionsSet((uint8_t)rule, &condition)) {
                return true;
            }
        }
    }

    writeStr(CLI_LOGIC_ERROR);
    return false;
}

/* Same +-1000 clamp logic_condition_engine.c gvarWrite() applies. */
#define CLI_GVAR_LIMIT 1000
#define CLI_GVAR_ERROR \
    "### ERROR: gvar expects <index 0..7> <value -1000..1000>\r\n"

static bool cmdGvar(int argc, char **argv)
{
    char line[64];

    if (argc == 1) {
        for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; ++i) {
            int n = snprintf(line, sizeof(line), "gvar %u %ld\r\n",
                             (unsigned)i,
                             (long)mspLegacyConfig()->globalVariables[i]);
            if (n > 0 && n < (int)sizeof(line)) {
                writeStr(line);
            }
        }
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; ++i) {
            mspLegacyConfig()->globalVariables[i] = 0;
        }
        return true;
    }

    if (argc == 3) {
        long long index;
        long long value;

        if (parseNumeric(argv[1], &index) &&
            parseNumeric(argv[2], &value) &&
            index >= 0 && index < MSP_LEGACY_GVAR_COUNT &&
            value >= INT32_MIN && value <= INT32_MAX) {
            if (value > CLI_GVAR_LIMIT) {
                value = CLI_GVAR_LIMIT;
            } else if (value < -CLI_GVAR_LIMIT) {
                value = -CLI_GVAR_LIMIT;
            }
            mspLegacyConfig()->globalVariables[index] = (int32_t)value;
            return true;
        }
    }

    writeStr(CLI_GVAR_ERROR);
    return false;
}

/*
 * Only the five fields this CLI projects are compared, so a slot holding a
 * non-zero auxChannelIndex (MSP-only today) is not mistaken for an empty one.
 */
static bool adjustmentRangeIsEmpty(const adjustmentRange_t *range)
{
    return range->adjustmentConfigIndex == 0 &&
           range->auxChannelIndex == 0 &&
           range->range_startStep == 0 &&
           range->range_endStep == 0 &&
           range->adjustmentFunction == 0 &&
           range->auxSwitchChannelIndex == 0;
}

static bool adjustmentRangesHaveNonEmpty(void)
{
    for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; ++i) {
        if (!adjustmentRangeIsEmpty(&adjustmentRanges[i])) {
            return true;
        }
    }
    return false;
}

/* The implemented adjustmentFunction_e ids; the executor ignores any other. */
static bool adjustmentFunctionSupported(uint8_t function)
{
    switch (function) {
    case ADJUSTMENT_NONE:
    case ADJUSTMENT_RC_EXPO:
    case ADJUSTMENT_PITCH_ROLL_P:
    case ADJUSTMENT_PITCH_ROLL_I:
    case ADJUSTMENT_PITCH_ROLL_D:
    case ADJUSTMENT_YAW_P:
    case ADJUSTMENT_YAW_I:
        return true;
    default:
        return false;
    }
}

static void writeAdjustmentRange(uint8_t index,
                                 const adjustmentRange_t *range)
{
    char line[80];
    int n = snprintf(line, sizeof(line), "adjrange %u %u %u %u %u %u\r\n",
                     (unsigned)index,
                     (unsigned)MODE_STEP_TO_CHANNEL_VALUE(
                         range->range_startStep),
                     (unsigned)MODE_STEP_TO_CHANNEL_VALUE(
                         range->range_endStep),
                     (unsigned)range->adjustmentConfigIndex,
                     (unsigned)range->adjustmentFunction,
                     (unsigned)range->auxSwitchChannelIndex);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
}

#define CLI_ADJRANGE_ERROR                                                    \
    "### ERROR: adjrange expects <index 0..19> <rangeStart> <rangeEnd> "      \
    "<adjustmentConfigIndex 0..3> <adjustmentFunction> "                      \
    "<auxSwitchChannelIndex>\r\n"

static bool cmdAdjRange(int argc, char **argv)
{
    if (argc == 1) {
        for (uint8_t i = 0; i < MAX_ADJUSTMENT_RANGE_COUNT; ++i) {
            if (!adjustmentRangeIsEmpty(&adjustmentRanges[i])) {
                writeAdjustmentRange(i, &adjustmentRanges[i]);
            }
        }
        return true;
    }

    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "reset")) {
        adjustmentRangesReset();
        return true;
    }

    if (argc == 7) {
        long long index;
        uint8_t startStep;
        uint8_t endStep;
        long long configIndex;
        long long function;
        long long switchChannel;

        if (parseNumeric(argv[1], &index) &&
            parseRangeStep(argv[2], &startStep) &&
            parseRangeStep(argv[3], &endStep) &&
            parseNumeric(argv[4], &configIndex) &&
            parseNumeric(argv[5], &function) &&
            parseNumeric(argv[6], &switchChannel) &&
            index >= 0 && index < MAX_ADJUSTMENT_RANGE_COUNT &&
            configIndex >= 0 &&
            configIndex < MAX_SIMULTANEOUS_ADJUSTMENT_COUNT &&
            function >= 0 && function <= UINT8_MAX &&
            adjustmentFunctionSupported((uint8_t)function) &&
            switchChannel >= 0 &&
            switchChannel < RC_CHANNEL_COUNT - NON_AUX_CHANNEL_COUNT) {
            adjustmentRange_t *range = &adjustmentRanges[index];

            /* auxChannelIndex is not part of the CLI line; leave it intact. */
            range->adjustmentConfigIndex = (uint8_t)configIndex;
            range->range_startStep = startStep;
            range->range_endStep = endStep;
            range->adjustmentFunction = (uint8_t)function;
            range->auxSwitchChannelIndex = (uint8_t)switchChannel;
            return true;
        }
    }

    writeStr(CLI_ADJRANGE_ERROR);
    return false;
}

#define CLI_PROFILE_ERROR \
    "### ERROR: profile expects <index 0..2>\r\n"
#define CLI_RATEPROFILE_ERROR \
    "### ERROR: rateprofile expects <index 0..2>\r\n"
#define CLI_MIXER_PROFILE_ERROR \
    "### ERROR: mixer_profile expects <index 0..1>\r\n"

static bool cmdProfile(int argc, char **argv)
{
    char line[32];

    if (argc == 1) {
        snprintf(line, sizeof(line), "profile %u\r\n",
                 (unsigned)systemConfig.current_profile_index);
        writeStr(line);
        return true;
    }
    if (argc == 2) {
        long long index;

        if (parseNumeric(argv[1], &index) &&
            index >= 0 && index < MAX_PROFILE_COUNT) {
            setConfigProfile((uint8_t)index);
            return true;
        }
    }
    writeStr(CLI_PROFILE_ERROR);
    return false;
}

/*
 * iNav cliControlProfile (cli.c:3519-3532): the index is 1-based and selects
 * the profile that binds both PID and rate settings, then echoes it back.
 */
static bool cmdControlProfile(int argc, char **argv)
{
    char line[32];

    if (argc == 1) {
        snprintf(line, sizeof(line), "control_profile %u\r\n",
                 (unsigned)(systemConfig.current_profile_index + 1));
        writeStr(line);
        return true;
    }
    if (argc == 2) {
        long long index;

        if (parseNumeric(argv[1], &index) &&
            index >= 1 && index <= MAX_PROFILE_COUNT) {
            setConfigProfile((uint8_t)(index - 1));
            if (index - 1 < MAX_CONTROL_RATE_PROFILE_COUNT) {
                setControlRateProfile((uint8_t)(index - 1));
            }
            return true;
        }
    }
    writeStr(CLI_PROFILE_ERROR);
    return false;
}

/* iNav cliCmdDebug (cli.c:4609-4620) in its DEBUG_NONE branch. */
static bool cmdShowDebug(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    writeStr("Debug mode is disabled\r\n");
    return true;
}

/* iNav cliTestDelay (cli.c:4192): delay then print the elapsed time. */
static bool cmdTestDelay(int argc, char **argv)
{
    char line[64];
    long long ms;
    uint32_t start;
    uint32_t elapsed;

    if (argc != 2 || !parseNumeric(argv[1], &ms) || ms < 0 || ms > 10000) {
        writeStr("Usage: test_delay <ms>  (max 10000ms)\r\n");
        return false;
    }
    start = platformMicros();
    platformDelayMs((uint32_t)ms);
    elapsed = platformMicros() - start;
    snprintf(line, sizeof(line), "delay %lldms -> %luus\r\n", ms,
             (unsigned long)elapsed);
    writeStr(line);
    return true;
}

static bool cmdRateProfile(int argc, char **argv)
{
    char line[32];

    if (argc == 1) {
        snprintf(line, sizeof(line), "rateprofile %u\r\n",
                 (unsigned)controlRateProfileIndex());
        writeStr(line);
        return true;
    }
    if (argc == 2) {
        long long index;

        if (parseNumeric(argv[1], &index) &&
            index >= 0 && index < MAX_CONTROL_RATE_PROFILE_COUNT) {
            setControlRateProfile((uint8_t)index);
            return true;
        }
    }
    writeStr(CLI_RATEPROFILE_ERROR);
    return false;
}

/* Mirrors MSP2_INAV_SELECT_BATTERY_PROFILE: the CLI index is 1-based. */
static bool cmdBatteryProfile(int argc, char **argv)
{
    char line[32];

    if (argc == 1) {
        snprintf(line, sizeof(line), "battery_profile %u\r\n",
                 (unsigned)(systemConfig.current_battery_profile_index + 1u));
        writeStr(line);
        return true;
    }
    if (argc == 2) {
        long long index;

        if (parseNumeric(argv[1], &index) && index >= 1 &&
            index <= MAX_BATTERY_PROFILE_COUNT) {
            systemConfig.current_battery_profile_index =
                (uint8_t)(index - 1);
            snprintf(line, sizeof(line), "battery_profile %lld\r\n", index);
            writeStr(line);
            return true;
        }
    }
    writeStr("### ERROR: battery_profile expects <index 1..3>\r\n");
    return false;
}

/* Mirrors MSP2_INAV_SELECT_MIXER_PROFILE: switch the index and reload. */
static bool cmdMixerProfile(int argc, char **argv)
{
    char line[32];

    if (argc == 1) {
        snprintf(line, sizeof(line), "mixer_profile %u\r\n",
                 (unsigned)systemConfig.current_mixer_profile_index + 1u);
        writeStr(line);
        return true;
    }
    if (argc == 2) {
        long long index;

        if (parseNumeric(argv[1], &index) && index >= 1 &&
            index <= MAX_MIXER_PROFILE_COUNT) {
            systemConfig.current_mixer_profile_index = (uint8_t)(index - 1);
            loadCustomServoMixer();
            if (!storageSaveForce()) {
                return false;
            }
            snprintf(line, sizeof(line), "mixer_profile %lld\r\n", index);
            writeStr(line);
            return true;
        }
    }
    writeStr(CLI_MIXER_PROFILE_ERROR);
    return false;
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
    n = snprintf(line, sizeof(line), "auto_tune %u\r\n",
                 FLIGHT_MODE(AUTO_TUNE) ? 1u : 0u);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
    }
    n = snprintf(line, sizeof(line), "autotune_samples %lu %lu %lu\r\n",
                 (unsigned long)(autotuneUpdateCount != NULL
                                     ? autotuneUpdateCount(0)
                                     : 0u),
                 (unsigned long)(autotuneUpdateCount != NULL
                                     ? autotuneUpdateCount(1)
                                     : 0u),
                 (unsigned long)(autotuneUpdateCount != NULL
                                     ? autotuneUpdateCount(2)
                                     : 0u));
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

static void upperAscii(char *text, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        if (text[i] >= 'a' && text[i] <= 'z') {
            text[i] = (char)(text[i] - 'a' + 'A');
        }
    }
}

static bool setCraftName(char *value)
{
    size_t len = strlen(value);

    if (len >= 2 && value[0] == '"' && value[len - 1] == '"') {
        ++value;
        len -= 2;
    }
    if (len > MAX_NAME_LENGTH) {
        len = MAX_NAME_LENGTH;
    }
    upperAscii(value, len);
    memcpy(systemConfig.craftName, value, len);
    memset(&systemConfig.craftName[len], 0,
           (size_t)(MAX_NAME_LENGTH + 1) - len);
    return true;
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
    const char *reason = NULL;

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

    if (strcmp(name, "name") == 0) {
        return setCraftName(valueText);
    }

    {
        pgSetting_t setting = pgSettingByName(name);

        if (setting != PG_SETTING_NONE) {
            long long specialValue;

            if (!pgSettingParseValue(setting, valueText, &specialValue) ||
                !pgSettingSetValue(setting, specialValue)) {
                writeStr("### ERROR: Invalid value. ");
                writePgSettingRange(setting);
                writeStr("\r\n");
                return false;
            }
            writeStr(name);
            writeStr(" set to ");
            writePgSettingValue(setting);
            writeStr("\r\n");
            return true;
        }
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
    if (strcmp(p->name, "ledstrip_length") == 0) {
        writeStr("### ERROR: ledstrip_length is derived from the LED "
                 "configuration\r\n");
        return false;
    }
    {
        bool validValue;

        if (isFixedQParam(p)) {
            validValue = parseFixedQ(valueText, fixedQScale(p), &value);
        } else if (p->enumTable != NULL) {
            /* Lookup values are printed as their names (for example the baud
             * lookup prints 921600), so accept the name before a raw index. */
            validValue = parseEnumValue(p, valueText, &value) ||
                         parseNumeric(valueText, &value);
        } else {
            validValue = parseNumeric(valueText, &value);
        }
        if (!validValue) {
            writeStr("### ERROR: Invalid value. ");
            writeParamRange(p);
            writeStr("\r\n");
            return false;
        }
    }
    if (isFixedQParam(p)) {
        /* Q15 stores unity as 32767 (saturated), so accept 1.0 as unity. */
        if (p->type == PARAM_Q15 && value == CLI_Q15_SCALE &&
            fixedQMax(p) == INT16_MAX) {
            value = INT16_MAX;
        }
        if (value < (long long)fixedQMin(p) ||
            value > (long long)fixedQMax(p)) {
            writeStr("### ERROR: Invalid value. ");
            writeParamRange(p);
            writeStr("\r\n");
            return false;
        }
    } else if (value < (long long)p->min || value > (long long)p->max) {
        writeStr("### ERROR: Invalid value. ");
        writeParamRange(p);
        writeStr("\r\n");
        return false;
    }
    if (!paramSetChecked(p->name, (int32_t)value, &applied, &reason)) {
        if (reason != NULL) {
            writeStr("### ERROR: ");
            writeStr(reason);
            writeStr("\r\n");
        } else {
            writeStr("### ERROR: Invalid name\r\n");
        }
        return false;
    }
    if (strncmp(p->name, "mix_", 4) == 0) {
        loadCustomServoMixer();
    }
    if (strcmp(p->name, "motor_direction_inverted") == 0) {
        mixerConfigParamsStore();
    }
    if (strncmp(p->name, "mode_activation_", 16) == 0) {
        (void)rcModesApplyParam(p->name);
    }
    if (strcmp(p->name, "pid_type") == 0) {
        pidProfilesSyncControllerTypeFromParam();
    }
    if (strncmp(p->name, "max_angle_inclination_", 22) == 0) {
        pidProfilesSyncLimitsFromParams();
    }
    pidProfilesSyncGainsFromParams();
    if (controlRateProfileParamIsRate(p->name)) {
        controlRateProfileParamsStore(controlRateProfileIndex());
        setControlRateProfile(controlRateProfileIndex());
    }
    writeStr(p->name);
    writeStr(" set to ");
    writeParamValue(p, applied, false);
    return true;
}

static int32_t dumpParamOrDefault(const char *name, int32_t fallback)
{
    int32_t value = fallback;

    (void)paramGet(name, &value);
    return value;
}

/* True when the resolved serial table equals this TARGET's defaults. */
static bool serialConfigIsDefault(void)
{
    portConfig_t live;
    portConfig_t defaults;
    char err[96];

    if (!portConfigResolve(&live, err, sizeof(err))) {
        return false;
    }
    portConfigDefaults(&defaults);
    for (uint8_t i = 0; i < PORT_CONFIG_PORT_COUNT; i++) {
        if (live.ports[i].functionMask != defaults.ports[i].functionMask ||
            live.ports[i].baud != defaults.ports[i].baud) {
            return false;
        }
    }
    return live.serialRxProvider == defaults.serialRxProvider &&
           live.serialRxUart == defaults.serialRxUart;
}

static bool auxConditionDumpable(uint8_t index,
                                 const modeActivationCondition_t *condition)
{
    if ((unsigned)condition->modeId >= RC_MODES_BOX_COUNT ||
        !IS_RANGE_USABLE(&condition->range)) {
        return false;
    }
    if (s_dumpIsDiff && rcModesConditionIsDefault(index)) {
        return false;
    }
    return true;
}

static bool auxDumpHasLines(void)
{
    modeActivationCondition_t condition;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        if (rcModesGetCondition(i, &condition) &&
            auxConditionDumpable(i, &condition)) {
            return true;
        }
    }
    return false;
}

/* Mirrors servoParamsReset() in main/config/pg.c. */
static bool servoParamIsDefault(const servoParam_t *param)
{
    int32_t minUs = dumpParamOrDefault("pwm_min_us", MIXER_MIN_US);
    int32_t maxUs = dumpParamOrDefault("pwm_max_us", MIXER_MAX_US);

    return param->min == (int16_t)minUs &&
           param->max == (int16_t)maxUs &&
           param->middle == (int16_t)MIXER_DEFAULT_NEUTRAL_US &&
           param->rate == 100;
}

static bool servoDumpHasLines(void)
{
    for (uint8_t i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        if (!servoParamIsDefault(&servoParams[i])) {
            return true;
        }
    }
    return false;
}

static dumpStep_t dumpNextVersion(int *lines)
{
    if (s_dumpBlockStarted) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 3 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeStr("\r\n# version\r\n");
    writeVersion("# ");
    s_dumpBlockStarted = true;
    *lines += 3;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextMaster(int *lines)
{
    char line[40];

    if (s_dumpBlockStarted) {
        return DUMP_STEP_DONE;
    }
    writeStr("\r\n# master\r\n");
    *lines += 1;
    if (!s_dumpIsDiff || systemConfig.craftName[0] != '\0') {
        snprintf(line, sizeof(line), "set name = %s\r\n",
                 systemConfig.craftName);
        writeStr(line);
        *lines += 1;
    }
    s_dumpBlockStarted = true;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextControlProfile(int *lines)
{
    char line[32];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && systemConfig.current_profile_index == 0) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# control_profile\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= 1) {
        return DUMP_STEP_DONE;
    }
    snprintf(line, sizeof(line), "control_profile %u\r\n",
             (unsigned)(systemConfig.current_profile_index + 1u));
    writeStr(line);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextRateProfile(int *lines)
{
    char line[32];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && controlRateProfileIndex() == 0) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# rateprofile\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= 1) {
        return DUMP_STEP_DONE;
    }
    snprintf(line, sizeof(line), "rateprofile %u\r\n",
             (unsigned)controlRateProfileIndex());
    writeStr(line);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextMixerProfile(int *lines)
{
    char line[32];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && systemConfig.current_mixer_profile_index == 0) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# mixer_profile\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= 1) {
        return DUMP_STEP_DONE;
    }
    snprintf(line, sizeof(line), "mixer_profile %u\r\n",
             (unsigned)systemConfig.current_mixer_profile_index + 1u);
    writeStr(line);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static bool mixerConfigIsDefault(void)
{
    const mixerConfig_t *config = activeMixerConfigConst();

    return config->platformType == PLATFORM_AIRPLANE &&
           config->hasFlaps == 0 && config->motorstopOnLow == 0 &&
           config->appliedMixerPreset == 0xFFFFu &&
           config->switchTransitionTimer == 0;
}

static dumpStep_t dumpNextMixerConfig(int *lines)
{
    const mixerConfig_t *config = activeMixerConfigConst();
    char line[64];
    const char *platformName;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && mixerConfigIsDefault()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# mixer_config\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= 5) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }

    switch (s_dumpIndex) {
    case 0:
        platformName = platformTypeName(config->platformType);
        snprintf(line, sizeof(line), "set platform_type = %s\r\n",
                 platformName != NULL ? platformName : "OTHER");
        break;
    case 1:
        snprintf(line, sizeof(line), "set has_flaps = %u\r\n",
                 (unsigned)(config->hasFlaps != 0 ? 1u : 0u));
        break;
    case 2:
        snprintf(line, sizeof(line), "set motorstop_on_low = %u\r\n",
                 (unsigned)(config->motorstopOnLow != 0 ? 1u : 0u));
        break;
    case 3:
        snprintf(line, sizeof(line), "set model_preview_type = %d\r\n",
                 (int)(int16_t)config->appliedMixerPreset);
        break;
    default:
        snprintf(line, sizeof(line),
                 "set mixer_switch_trans_timer = %u\r\n",
                 (unsigned)config->switchTransitionTimer);
        break;
    }
    writeStr(line);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextMmix(int *lines)
{
    char line[96];
    uint8_t count;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && motorMixerRuleCount() == 0) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# Mixer: motor mixer\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex == 0) {
        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        writeStr("mmix reset\r\n");
        ++s_dumpIndex;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }

    count = motorMixerRuleCount();
    while (s_dumpIndex - 1u < count) {
        uint8_t index = (uint8_t)(s_dumpIndex - 1u);
        motorMixer_t entry;
        int n;

        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        if (!motorMixerGet(index, &entry)) {
            ++s_dumpIndex;
            continue;
        }
        n = snprintf(line, sizeof(line), "mmix %u %ld %ld %ld %ld\r\n",
                     (unsigned)index,
                     (long)mmixQ16ToMilli(entry.throttle),
                     (long)mmixQ16ToMilli(entry.roll),
                     (long)mmixQ16ToMilli(entry.pitch),
                     (long)mmixQ16ToMilli(entry.yaw));
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
            *lines += 1;
        }
        ++s_dumpIndex;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextLed(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# LEDs\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= LED_CONFIG_MAX_STRIP_LENGTH) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeLedConfigLine((uint16_t)s_dumpIndex);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextLedColor(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# LED color\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= LED_CONFIG_COLOR_COUNT) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeColorLine((uint8_t)s_dumpIndex);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextLedModeColor(int *lines)
{
    unsigned total = (unsigned)LED_CONFIG_MODE_COUNT *
                     LED_CONFIG_DIRECTION_COUNT +
                     LED_CONFIG_SPECIAL_COLOR_COUNT;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# LED mode_color\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= total) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }
    if (s_dumpIndex < (unsigned)LED_CONFIG_MODE_COUNT *
                          LED_CONFIG_DIRECTION_COUNT) {
        uint8_t mode = (uint8_t)(s_dumpIndex /
                                 LED_CONFIG_DIRECTION_COUNT);
        uint8_t function = (uint8_t)(s_dumpIndex %
                                     LED_CONFIG_DIRECTION_COUNT);

        writeModeColorLine(mode, function);
    } else {
        writeModeColorLine(
            LED_CONFIG_SPECIAL_MODE,
            (uint8_t)(s_dumpIndex -
                      (unsigned)LED_CONFIG_MODE_COUNT *
                          LED_CONFIG_DIRECTION_COUNT));
    }
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static bool waypointDumpHasData(void)
{
    if (waypointCount != NULL && waypointCount() > 0) {
        return true;
    }
    for (uint8_t i = 0; i < NAV_MAX_WAYPOINTS; ++i) {
        waypoint_t wp;

        memset(&wp, 0, sizeof(wp));
        if (waypointSlotGet != NULL && waypointSlotGet(i, &wp) &&
            !waypointRecordEmpty(&wp)) {
            return true;
        }
    }
    return false;
}

static dumpStep_t dumpNextWaypoints(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !waypointDumpHasData()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# Mission Control Waypoints [wp]\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex == 0) {
        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        writeWaypointHeader();
        ++s_dumpIndex;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex <= NAV_MAX_WAYPOINTS) {
        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        writeWaypointLine((uint8_t)(s_dumpIndex - 1u));
        ++s_dumpIndex;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static bool fwApproachHasData(void)
{
    for (uint8_t i = 0; i < FW_AUTOLAND_APPROACH_COUNT; ++i) {
        const navFwAutolandApproach_t *approach = fwAutolandApproach(i);

        if (approach != NULL &&
            (approach->approachAlt != 0 || approach->landAlt != 0 ||
             approach->approachDirection != FW_AUTOLAND_APPROACH_DIRECTION_LEFT ||
             approach->landApproachHeading1 != 0 ||
             approach->landApproachHeading2 != 0 ||
             approach->isSeaLevelRef)) {
            return true;
        }
    }
    return false;
}

static dumpStep_t dumpNextFwApproach(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !fwApproachHasData()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# Fixed Wing Approach\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= FW_AUTOLAND_APPROACH_COUNT) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeFwApproachLine((uint8_t)s_dumpIndex);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextOsdLayout(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# OSD [osd_layout]\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= (unsigned)OSD_LAYOUT_COUNT * OSD_ITEM_COUNT) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 1 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeOsdLayoutLine((uint8_t)(s_dumpIndex / OSD_ITEM_COUNT),
                       (uint8_t)(s_dumpIndex % OSD_ITEM_COUNT));
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextBatteryProfile(int *lines)
{
    const batteryProfile_t *profile = activeBatteryProfileConst();
    uint32_t idleBits = batteryProfileFloatBits(profile, true);
    uint32_t scaleBits = batteryProfileFloatBits(profile, false);
    bool idleDefault = idleBits == CLI_THROTTLE_IDLE_DEFAULT_BITS;
    bool scaleDefault = scaleBits == CLI_THROTTLE_SCALE_DEFAULT_BITS;
    uint8_t index = systemConfig.current_battery_profile_index;
    char line[64];
    char valueText[32];

    if (index >= MAX_BATTERY_PROFILE_COUNT) {
        index = 0;
    }
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && index == 0 && idleDefault && scaleDefault) {
            return DUMP_STEP_DONE;
        }
        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        writeStr("\r\n# battery_profile\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }

    while (s_dumpIndex < 3) {
        if (s_dumpIndex == 1 && s_dumpIsDiff && idleDefault) {
            ++s_dumpIndex;
            continue;
        }
        if (s_dumpIndex == 2 && s_dumpIsDiff && scaleDefault) {
            ++s_dumpIndex;
            continue;
        }
        if (*lines + 1 > 4) {
            return DUMP_STEP_PAUSED;
        }
        if (s_dumpIndex == 0) {
            snprintf(line, sizeof(line), "battery_profile %u\r\n",
                     (unsigned)(index + 1u));
            writeStr(line);
        } else {
            const char *name = s_dumpIndex == 1 ? "throttle_idle"
                                                : "throttle_scale";
            uint32_t bits = s_dumpIndex == 1 ? idleBits : scaleBits;

            snprintf(line, sizeof(line), "set %s = ", name);
            writeStr(line);
            if (formatFloatBits(bits, valueText, sizeof(valueText))) {
                writeStr(valueText);
            } else {
                writeStr("0");
            }
            writeStr("\r\n");
        }
        ++s_dumpIndex;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextSerial(int *lines)
{
    char line[96];
    char err[96];
    portConfig_t cfg;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && serialConfigIsDefault()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# serial\r\n");
        s_dumpIndex = SERIAL_ROW_UART0;
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= SERIAL_CONFIG_ROW_COUNT) {
        return DUMP_STEP_DONE;
    }
    if (!portConfigResolve(&cfg, err, sizeof(err))) {
        s_dumpIndex = SERIAL_CONFIG_ROW_COUNT;
        writeSerialError(err);
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (portConfigDescribe(&cfg, (uint8_t)s_dumpIndex, line, sizeof(line))) {
        writeStr("serial ");
        writeStr(line);
        writeStr("\r\n");
        *lines += 1;
    }
    ++s_dumpIndex;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextAux(int *lines)
{
    modeActivationCondition_t condition;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !auxDumpHasLines()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# aux\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    while (s_dumpIndex < MAX_MODE_ACTIVATION_CONDITION_COUNT) {
        uint8_t index = (uint8_t)s_dumpIndex;

        ++s_dumpIndex;
        if (!rcModesGetCondition(index, &condition) ||
            !auxConditionDumpable(index, &condition)) {
            continue;
        }
        writeAuxCondition(index, &condition);
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextMap(int *lines)
{
    char line[32];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && mapStringIsDefault()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# map\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= 1) {
        return DUMP_STEP_DONE;
    }
    if (formatMapString(line, sizeof(line))) {
        writeStr(line);
        *lines += 1;
    }
    ++s_dumpIndex;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextRxRange(int *lines)
{
    char line[64];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && rxRangeIsDefault()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# rxrange\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    while (s_dumpIndex < RX_RANGE_CHANNEL_COUNT) {
        uint8_t channel = (uint8_t)s_dumpIndex;
        int n;

        ++s_dumpIndex;
        if (s_dumpIsDiff && rxRangeChannelIsDefault(channel)) {
            continue;
        }
        n = snprintf(line, sizeof(line), "rxrange %u %u %u\r\n",
                     (unsigned)channel,
                     (unsigned)rxInputConfig.rxrangeMin[channel],
                     (unsigned)rxInputConfig.rxrangeMax[channel]);
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
            *lines += 1;
        }
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextLogic(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !logicConditionsHaveNonDefault()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# logic\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    while (s_dumpIndex < logicConditionsLastNonDefault()) {
        uint8_t index = (uint8_t)s_dumpIndex;
        logicCondition_t condition;

        ++s_dumpIndex;
        if (!logicConditionsGet(index, &condition) ||
            logicConditionIsDefault(&condition)) {
            continue;
        }
        writeLogicCondition(index, &condition);
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextGvar(int *lines)
{
    char line[64];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff) {
            bool allZero = true;

            for (uint8_t i = 0; i < MSP_LEGACY_GVAR_COUNT; ++i) {
                if (mspLegacyConfig()->globalVariables[i] != 0) {
                    allZero = false;
                    break;
                }
            }
            if (allZero) {
                return DUMP_STEP_DONE;
            }
        }
        writeStr("\r\n# gvar\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= MSP_LEGACY_GVAR_COUNT) {
        return DUMP_STEP_DONE;
    }
    snprintf(line, sizeof(line), "gvar %u %ld\r\n", (unsigned)s_dumpIndex,
             (long)mspLegacyConfig()->globalVariables[s_dumpIndex]);
    writeStr(line);
    ++s_dumpIndex;
    *lines += 1;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextAdjRange(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !adjustmentRangesHaveNonEmpty()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# adjrange\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    while (s_dumpIndex < MAX_ADJUSTMENT_RANGE_COUNT) {
        uint8_t index = (uint8_t)s_dumpIndex;

        ++s_dumpIndex;
        if (adjustmentRangeIsEmpty(&adjustmentRanges[index])) {
            continue;
        }
        writeAdjustmentRange(index, &adjustmentRanges[index]);
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextSmix(int *lines)
{
    char line[96];
    servoMixer_t rule;
    int n;

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && mixerLoadTable() == 0) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# smix\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex >= mixerLoadTable() ||
        !servoMixerGet((uint8_t)s_dumpIndex, &rule)) {
        return DUMP_STEP_DONE;
    }
    n = snprintf(line, sizeof(line), "smix %u %u %u %d %u %d\r\n",
                 (unsigned)s_dumpIndex, (unsigned)rule.targetChannel,
                 (unsigned)rule.inputSource, (int)rule.rate,
                 (unsigned)rule.speed, (int)rule.conditionId);
    if (n > 0 && n < (int)sizeof(line)) {
        writeStr(line);
        *lines += 1;
    }
    ++s_dumpIndex;
    return DUMP_STEP_WROTE;
}

static dumpStep_t dumpNextServo(int *lines)
{
    char line[96];

    if (!s_dumpBlockStarted) {
        if (s_dumpIsDiff && !servoDumpHasLines()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# servo\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    while (s_dumpIndex < MAX_SUPPORTED_SERVOS) {
        uint8_t index = (uint8_t)s_dumpIndex;
        int n;

        ++s_dumpIndex;
        if (s_dumpIsDiff && servoParamIsDefault(&servoParams[index])) {
            continue;
        }
        n = snprintf(line, sizeof(line), "servo %u %d %d %d %d\r\n",
                     (unsigned)index, (int)servoParams[index].min,
                     (int)servoParams[index].max,
                     (int)servoParams[index].middle,
                     (int)servoParams[index].rate);
        if (n > 0 && n < (int)sizeof(line)) {
            writeStr(line);
            *lines += 1;
            return DUMP_STEP_WROTE;
        }
    }
    return DUMP_STEP_DONE;
}

static bool safehomeDumpHasRows(void)
{
    for (uint8_t i = 0; i < MAX_SAFE_HOMES; i++) {
        const navSafeHome_t *home =
            safeHomeConfigAt != NULL ? safeHomeConfigAt(i) : NULL;

        if (home == NULL) {
            return false;
        }
        if (home->enabled != 0 || home->lat != 0 || home->lon != 0) {
            return true;
        }
    }
    return false;
}

/*
 * iNav prints all eight safehome rows (fc/cli.c:4449-4451); `diff` skips the
 * block when every row is at the factory zero, which keeps `diff all`
 * idempotent while replaying a configured block reproduces the same load.
 */
static dumpStep_t dumpNextSafehome(int *lines)
{
    if (!s_dumpBlockStarted) {
        if (safeHomeConfigAt == NULL) {
            return DUMP_STEP_DONE;
        }
        if (s_dumpIsDiff && !safehomeDumpHasRows()) {
            return DUMP_STEP_DONE;
        }
        writeStr("\r\n# safehome\r\n");
        s_dumpBlockStarted = true;
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    if (s_dumpIndex < MAX_SAFE_HOMES) {
        uint8_t index = (uint8_t)s_dumpIndex;

        ++s_dumpIndex;
        if (*lines + 1 > 4) {
            --s_dumpIndex;
            return DUMP_STEP_PAUSED;
        }
        writeSafehomeLine(index);
        *lines += 1;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextSet(int *lines)
{
    while (s_dumpIndex < (unsigned)paramCount()) {
        const paramDef_t *p = paramAt((int)s_dumpIndex);
        bool equalsDefault;
        int need;
        int32_t value = 0;

        if (p == NULL || p->name == NULL ||
            strncmp(p->name, "serial_port_", 12) == 0 ||
            strcmp(p->name, "ledstrip_length") == 0) {
            ++s_dumpIndex;
            continue;
        }
        equalsDefault = paramEqualsDefault(p);
        if (s_dumpIsDiff && equalsDefault) {
            ++s_dumpIndex;
            continue;
        }
        need = (s_dumpShowDefaults && !equalsDefault) ? 2 : 1;
        if (*lines + need > 4) {
            return DUMP_STEP_PAUSED;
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
        *lines += need;
        ++s_dumpIndex;
        return DUMP_STEP_WROTE;
    }
    return DUMP_STEP_DONE;
}

static dumpStep_t dumpNextSave(int *lines)
{
    if (s_dumpBlockStarted) {
        return DUMP_STEP_DONE;
    }
    if (*lines + 3 > 4) {
        return DUMP_STEP_PAUSED;
    }
    writeStr("\r\n# save configuration\r\nsave\r\n");
    s_dumpBlockStarted = true;
    *lines += 3;
    return DUMP_STEP_WROTE;
}

static bool dumpBlockSelected(dumpBlock_t block)
{
    switch (s_dumpScope) {
    case DUMP_SCOPE_MASTER:
    case DUMP_SCOPE_ALL:
        return true;
    case DUMP_SCOPE_CONTROL_PROFILE:
        return block == DUMP_BLOCK_CONTROL_PROFILE ||
               block == DUMP_BLOCK_RATEPROFILE ||
               block == DUMP_BLOCK_SET;
    case DUMP_SCOPE_MIXER_PROFILE:
        return block == DUMP_BLOCK_MIXER_PROFILE ||
               block == DUMP_BLOCK_MIXER_CONFIG ||
               block == DUMP_BLOCK_MMIX ||
               block == DUMP_BLOCK_SMIX ||
               block == DUMP_BLOCK_SET;
    case DUMP_SCOPE_BATTERY_PROFILE:
        return block == DUMP_BLOCK_BATTERY_PROFILE ||
               block == DUMP_BLOCK_SET;
    default:
        return false;
    }
}

static bool startDump(bool isDiff, int argc, char **argv)
{
    bool showDefaults = false;

    s_dumpScope = DUMP_SCOPE_MASTER;
    for (int i = 1; i < argc; ++i) {
        if (asciiEqualsIgnoreCase(argv[i], "master")) {
            s_dumpScope = DUMP_SCOPE_MASTER;
        } else if (asciiEqualsIgnoreCase(argv[i], "control_profile") ||
                   asciiEqualsIgnoreCase(argv[i], "profile") ||
                   asciiEqualsIgnoreCase(argv[i], "rates")) {
            s_dumpScope = DUMP_SCOPE_CONTROL_PROFILE;
        } else if (asciiEqualsIgnoreCase(argv[i], "mixer_profile")) {
            s_dumpScope = DUMP_SCOPE_MIXER_PROFILE;
        } else if (asciiEqualsIgnoreCase(argv[i], "battery_profile")) {
            s_dumpScope = DUMP_SCOPE_BATTERY_PROFILE;
        } else if (asciiEqualsIgnoreCase(argv[i], "all")) {
            s_dumpScope = DUMP_SCOPE_ALL;
        } else if (asciiEqualsIgnoreCase(argv[i], "showdefaults")) {
            showDefaults = true;
        } else {
            writeStr(CLI_UNAVAILABLE);
            return false;
        }
    }

    s_dumpActive = true;
    s_dumpIsDiff = isDiff;
    s_dumpShowDefaults = showDefaults;
    s_dumpBlock = (uint8_t)DUMP_BLOCK_VERSION;
    s_dumpIndex = 0;
    s_dumpBlockStarted = false;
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
        dumpStep_t step;

        if (s_dumpBlock >= (uint8_t)DUMP_BLOCK_COUNT) {
            s_dumpActive = false;
            s_promptPending = true;
            break;
        }
        if (!dumpBlockSelected((dumpBlock_t)s_dumpBlock)) {
            ++s_dumpBlock;
            s_dumpIndex = 0;
            s_dumpBlockStarted = false;
            continue;
        }

        switch ((dumpBlock_t)s_dumpBlock) {
        case DUMP_BLOCK_VERSION:
            step = dumpNextVersion(&lines);
            break;
        case DUMP_BLOCK_MASTER:
            step = dumpNextMaster(&lines);
            break;
        case DUMP_BLOCK_CONTROL_PROFILE:
            step = dumpNextControlProfile(&lines);
            break;
        case DUMP_BLOCK_RATEPROFILE:
            step = dumpNextRateProfile(&lines);
            break;
        case DUMP_BLOCK_MIXER_PROFILE:
            step = dumpNextMixerProfile(&lines);
            break;
        case DUMP_BLOCK_MIXER_CONFIG:
            step = dumpNextMixerConfig(&lines);
            break;
        case DUMP_BLOCK_MMIX:
            step = dumpNextMmix(&lines);
            break;
        case DUMP_BLOCK_LED:
            step = dumpNextLed(&lines);
            break;
        case DUMP_BLOCK_LED_COLOR:
            step = dumpNextLedColor(&lines);
            break;
        case DUMP_BLOCK_LED_MODE_COLOR:
            step = dumpNextLedModeColor(&lines);
            break;
        case DUMP_BLOCK_SERIAL:
            step = dumpNextSerial(&lines);
            break;
        case DUMP_BLOCK_AUX:
            step = dumpNextAux(&lines);
            break;
        case DUMP_BLOCK_MAP:
            step = dumpNextMap(&lines);
            break;
        case DUMP_BLOCK_RXRANGE:
            step = dumpNextRxRange(&lines);
            break;
        case DUMP_BLOCK_LOGIC:
            step = dumpNextLogic(&lines);
            break;
        case DUMP_BLOCK_GVAR:
            step = dumpNextGvar(&lines);
            break;
        case DUMP_BLOCK_ADJRANGE:
            step = dumpNextAdjRange(&lines);
            break;
        case DUMP_BLOCK_SMIX:
            step = dumpNextSmix(&lines);
            break;
        case DUMP_BLOCK_SERVO:
            step = dumpNextServo(&lines);
            break;
        case DUMP_BLOCK_SAFEHOME:
            step = dumpNextSafehome(&lines);
            break;
        case DUMP_BLOCK_WP:
            step = dumpNextWaypoints(&lines);
            break;
        case DUMP_BLOCK_FWAPPROACH:
            step = dumpNextFwApproach(&lines);
            break;
        case DUMP_BLOCK_OSD_LAYOUT:
            step = dumpNextOsdLayout(&lines);
            break;
        case DUMP_BLOCK_BATTERY_PROFILE:
            step = dumpNextBatteryProfile(&lines);
            break;
        case DUMP_BLOCK_SET:
            step = dumpNextSet(&lines);
            break;
        case DUMP_BLOCK_SAVE:
            step = dumpNextSave(&lines);
            break;
        default:
            step = DUMP_STEP_DONE;
            break;
        }

        if (step == DUMP_STEP_PAUSED) {
            break;
        }
        if (step == DUMP_STEP_DONE) {
            if ((dumpBlock_t)s_dumpBlock == DUMP_BLOCK_SAVE) {
                s_dumpActive = false;
                s_promptPending = true;
                break;
            }
            ++s_dumpBlock;
            s_dumpIndex = 0;
            s_dumpBlockStarted = false;
        }
    }
}

static bool cmdDefaults(int argc, char **argv)
{
    bool noreboot = (argc > 1 && asciiEqualsIgnoreCase(argv[1], "noreboot"));

    /*
     * iNav cliDefaults() is resetEEPROM(), which resets every parameter group
     * and then writes the result.  Resetting only the parameter table would
     * leave every PG block (rate profiles, servo travel, mixer, LED, modes,
     * serial) at its old value and persist that drift; the reset order follows
     * storageLoad()'s reject path, with pgResetAll() last because it seeds
     * servo/mixer from the parameters.
     */
    (void)paramDefaults();
    logicConditionsInit();
    ledConfigInit();
    mspLegacyConfigInit();
    portConfigInit();
    pgResetAll();
    writeStr("Resetting to defaults");
    if (noreboot) {
        return true;
    }
    if (!storageSaveForce()) {
        ++s_errors;
        writeStr("\r\n");
        writeStr(CLI_UNAVAILABLE);
        return false;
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
     * and then this function reboots, silently discarding the CLI changes.
     * The RX detector is suspended across the blocking flash write. */
    if (failsafeOnRxSuspend != NULL) {
        failsafeOnRxSuspend();
    }
    if (!storageSaveForce()) {
        if (failsafeOnRxResume != NULL) {
            failsafeOnRxResume();
        }
        ++s_errors;
        writeStr(CLI_UNAVAILABLE);
        return false;
    }
    if (failsafeOnRxResume != NULL) {
        failsafeOnRxResume();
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

/*
 * `resource` - read-only GPIO ownership listing.
 *
 * iNav prints its IO resource table (fc/cli.c:cliResource).  Not every target
 * here carries a pin table (targetPinResources() returns NULL for
 * FC_C6_GY87), so the listing is rebuilt on every call from the TARGET
 * bindings plus the live serialConfig and beeper state.  It is compile-time
 * state, so it is deliberately absent from dump/diff.
 */
extern const pinPlan_t *pinPlanGet(void) __attribute__((weak));
extern int8_t pinPlanPwmSlotPin(uint8_t slot) __attribute__((weak));

#define RESOURCE_NAME_MAX  24
#define RESOURCE_LINE_MAX  96

#ifdef TARGET_GPIO_COUNT
#define RESOURCE_PIN_COUNT TARGET_GPIO_COUNT
#elif defined(TARGET_ESP32C6)
#define RESOURCE_PIN_COUNT 31
#else
#define RESOURCE_PIN_COUNT 16
#endif

typedef struct {
    char owner[RESOURCE_NAME_MAX];
    char resource[RESOURCE_NAME_MAX];
    int index;
    bool claimed;
    bool conflict;
} resourceClaim_t;

static void resourceAddClaim(resourceClaim_t *claim, const char *owner,
                             int index, const char *resource)
{
    if (!claim->claimed) {
        (void)snprintf(claim->owner, sizeof(claim->owner), "%s", owner);
        (void)snprintf(claim->resource, sizeof(claim->resource), "%s",
                       resource);
        claim->index = index;
        claim->claimed = true;
        return;
    }
    claim->conflict = true;
}

static void resourceAddUartClaim(resourceClaim_t *claim, uint8_t port, bool tx)
{
    /* iNav resource indices are 1-based, so UART0 is SERIAL1. */
    resourceAddClaim(claim, "SERIAL", (int)port + 1, tx ? "UART TX" : "UART RX");
}

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
/*
 * Candidate resource reports are read-only and use the cached output-model
 * plan/claims; they never resolve, reconfigure or write GPIO/storage state.
 * Fixed UART pins outside the candidate pool (GPIO16/17) are checked against
 * the live serialConfig because the candidate claim table covers only S1..S15.
 */
static const char *resourceCandidateClaimName(uint8_t claim)
{
    switch (claim) {
    case OUTPUT_CANDIDATE_CLAIM_UART_TX:
        return "UART_TX";
    case OUTPUT_CANDIDATE_CLAIM_UART_RX:
        return "UART_RX";
    case OUTPUT_CANDIDATE_CLAIM_LED_STRIP:
        return "LED_STRIP";
    case OUTPUT_CANDIDATE_CLAIM_STATUS_LED:
        return "STATUS_LED";
    case OUTPUT_CANDIDATE_CLAIM_ADC:
        return "ADC";
    case OUTPUT_CANDIDATE_CLAIM_I2C:
        return "I2C";
    case OUTPUT_CANDIDATE_CLAIM_FREE:
        return "FREE";
    default:
        return "CONFLICT";
    }
}

static int resourceCandidatePortPin(uint8_t port, bool tx)
{
    int rxPin = -1;
    int txPin = -1;

    switch (port) {
    case 0u:
#if defined(TARGET_PORT0_RX)
        rxPin = TARGET_PORT0_RX;
#endif
#if defined(TARGET_PORT0_TX)
        txPin = TARGET_PORT0_TX;
#endif
        break;
    case 1u:
#if defined(TARGET_PORT1_RX)
        rxPin = TARGET_PORT1_RX;
#endif
#if defined(TARGET_PORT1_TX)
        txPin = TARGET_PORT1_TX;
#endif
        break;
    case 2u:
#if defined(TARGET_LP_UART) && TARGET_LP_UART
#if defined(TARGET_LP_UART_RX)
        rxPin = TARGET_LP_UART_RX;
#endif
#if defined(TARGET_LP_UART_TX) && defined(TARGET_LP_UART_TX_ENABLE) && \
    TARGET_LP_UART_TX_ENABLE
        txPin = TARGET_LP_UART_TX;
#endif
#elif defined(TARGET_PORT2_ENABLE) && TARGET_PORT2_ENABLE
#if defined(TARGET_PORT2_RX)
        rxPin = TARGET_PORT2_RX;
#endif
#if defined(TARGET_PORT2_TX)
        txPin = TARGET_PORT2_TX;
#endif
#endif
        break;
    default:
        break;
    }
    return tx ? txPin : rxPin;
}

static bool resourceCandidateSerialClaim(int pin, uint8_t *portOut, bool *txOut)
{
    for (uint8_t port = 0u; port < PORT_CONFIG_PORT_COUNT; ++port) {
        int row = serialPortToRow(port);
        uint32_t mask;
        portFunction_t fn;
        portProvider_t provider;
        serialCommMode_t mode;
        int rxPin;
        int txPin;

        if (row < 0) {
            continue;
        }
        mask = serialConfig.portConfigs[row].functionMask;
        if (!portFunctionFromMask(mask, &fn) || fn == PORT_FUNCTION_NONE) {
            continue;
        }
        provider = portConfigMaskProvider(mask, serialConfig.serialRxProvider);
        if (!portConfigCommMode(mask, provider, &mode, NULL, 0)) {
            continue;
        }
        rxPin = resourceCandidatePortPin(port, false);
        txPin = resourceCandidatePortPin(port, true);
        if (mode != SERIAL_COMM_SIMPLEX_TX && rxPin >= 0 && rxPin == pin) {
            *portOut = port;
            *txOut = false;
            return true;
        }
        if (mode != SERIAL_COMM_SIMPLEX_RX && txPin >= 0 && txPin == pin) {
            *portOut = port;
            *txOut = true;
            return true;
        }
    }
    return false;
}

static bool resourceCandidatePinInTable(int pin)
{
    const outputCandidateTable_t *table = outputModelCandidateTable();

    if (table == NULL || table->descriptors == NULL) {
        return false;
    }
    for (uint8_t i = 0u; i < table->count; ++i) {
        if (table->descriptors[i].pin == pin) {
            return true;
        }
    }
    return false;
}

static void resourceClaimCandidatePin(int pin, resourceClaim_t *claim)
{
    const outputCandidatePlan_t *plan = outputModelPlan();
    uint8_t claimCode = outputModelCandidatePinClaim((int8_t)pin);
    uint8_t port;
    bool tx;

    if (plan != NULL) {
        for (uint8_t i = 0u; i < plan->activeCount &&
                             i < OUTPUT_CANDIDATE_MAX_ACTIVE; ++i) {
            const outputCandidateOutput_t *output = &plan->outputs[i];

            if (output->pin == pin) {
                resourceAddClaim(
                    claim,
                    output->domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR ? "MOTOR"
                                                                     : "SERVO",
                    (int)output->sourceS + 1, "OUT");
                return;
            }
        }
    }

    switch (claimCode) {
    case OUTPUT_CANDIDATE_CLAIM_UART_TX:
    case OUTPUT_CANDIDATE_CLAIM_UART_RX:
        if (resourceCandidateSerialClaim(pin, &port, &tx) &&
            ((claimCode == OUTPUT_CANDIDATE_CLAIM_UART_TX) == tx)) {
            resourceAddUartClaim(claim, port, tx);
        }
        return;
    case OUTPUT_CANDIDATE_CLAIM_LED_STRIP:
        resourceAddClaim(claim, "LED STRIP", 0, "");
        return;
    case OUTPUT_CANDIDATE_CLAIM_STATUS_LED:
        resourceAddClaim(claim, "STATUS LED", 0, "");
        return;
    case OUTPUT_CANDIDATE_CLAIM_ADC:
        for (uint8_t ch = ADC_CHN_1; ch < ADC_CHN_COUNT; ++ch) {
            if (adcChannelPin(ch) == pin) {
                resourceAddClaim(claim, "ADC", (int)ch, "IN");
                return;
            }
        }
        resourceAddClaim(claim, "ADC", 0, "");
        return;
    case OUTPUT_CANDIDATE_CLAIM_I2C:
#ifdef TARGET_I2C_SDA
        if (pin == TARGET_I2C_SDA) {
            resourceAddClaim(claim, "I2C", 1, "SDA");
            return;
        }
#endif
#ifdef TARGET_I2C_SCL
        if (pin == TARGET_I2C_SCL) {
            resourceAddClaim(claim, "I2C", 1, "SCL");
            return;
        }
#endif
        resourceAddClaim(claim, "I2C", 1, "");
        return;
    default:
        break;
    }

    if (resourceCandidateSerialClaim(pin, &port, &tx)) {
        resourceAddUartClaim(claim, port, tx);
        return;
    }
    if (claimCode == 0xFFu && resourceCandidatePinInTable(pin)) {
        resourceAddClaim(claim, "CONFLICT", 0, "");
    }
}

static void resourceWriteCandidates(void)
{
    const outputCandidateTable_t *table = outputModelCandidateTable();
    const outputCandidatePlan_t *plan = outputModelPlan();
    char line[RESOURCE_LINE_MAX];

    if (table == NULL || table->descriptors == NULL) {
        return;
    }
    for (uint8_t index = 0u; index < table->count; ++index) {
        int8_t pin = table->descriptors[index].pin;
        bool assigned = false;

        if (plan != NULL) {
            for (uint8_t i = 0u; i < plan->activeCount &&
                                 i < OUTPUT_CANDIDATE_MAX_ACTIVE; ++i) {
                const outputCandidateOutput_t *output = &plan->outputs[i];

                if (output->sourceS != index) {
                    continue;
                }
                (void)snprintf(
                    line, sizeof(line), "S%02u: GPIO%d ASSIGNED %s CH%u %luHz\r\n",
                    (unsigned)(index + 1u), (int)pin,
                    output->domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR ? "MOTOR"
                                                                    : "SERVO",
                    (unsigned)output->hardwareChannel,
                    (unsigned long)output->frequencyHz);
                writeStr(line);
                assigned = true;
                break;
            }
        }
        if (assigned) {
            continue;
        }
        {
            uint8_t claim = outputModelCandidatePinClaim(pin);

            if (claim == OUTPUT_CANDIDATE_CLAIM_FREE) {
                (void)snprintf(line, sizeof(line), "S%02u: GPIO%d FREE\r\n",
                               (unsigned)(index + 1u), (int)pin);
            } else if (claim == 0xFFu) {
                (void)snprintf(
                    line, sizeof(line), "S%02u: GPIO%d CLAIMED CONFLICT\r\n",
                    (unsigned)(index + 1u), (int)pin);
            } else {
                (void)snprintf(line, sizeof(line),
                               "S%02u: GPIO%d CLAIMED %s\r\n",
                               (unsigned)(index + 1u), (int)pin,
                               resourceCandidateClaimName(claim));
            }
            writeStr(line);
        }
    }
}
#endif

static void resourceClaimPin(int pin, resourceClaim_t *claim)
{
    memset(claim, 0, sizeof(*claim));

#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    resourceClaimCandidatePin(pin, claim);
#else
    const pinPlan_t *plan = pinPlanGet != NULL ? pinPlanGet() : NULL;
    bool usePlan = plan != NULL && plan->valid && pinPlanPwmSlotPin != NULL;

    if (usePlan) {
        for (uint8_t i = 0; i < outputSlotCount(); ++i) {
            if (pinPlanPwmSlotPin(i) == pin) {
                const char *owner = outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR
                                        ? "MOTOR"
                                        : "SERVO";
                resourceAddClaim(claim, owner, (int)i + 1, "OUT");
            }
        }
        for (uint8_t i = 0; i < PIN_PLAN_UART_COUNT; ++i) {
            if (plan->uartTxEnabled[i] && plan->uartTx[i] == pin) {
                resourceAddUartClaim(claim, i, true);
            }
            if (plan->uartRxEnabled[i] && plan->uartRx[i] == pin) {
                resourceAddUartClaim(claim, i, false);
            }
        }
        if (plan->i2cSda == pin) {
            resourceAddClaim(claim, "I2C", 1, "SDA");
        }
        if (plan->i2cScl == pin) {
            resourceAddClaim(claim, "I2C", 1, "SCL");
        }
        for (uint8_t i = ADC_CHN_1; i < ADC_CHN_COUNT; ++i) {
            if (plan->adcPins[i] == pin) {
                resourceAddClaim(claim, "ADC", (int)i, "IN");
            }
        }
        if (plan->statusLed == pin) {
            resourceAddClaim(claim, "STATUS LED", 0, "");
        }
        if (plan->ledStrip == pin) {
            resourceAddClaim(claim, "LED STRIP", 0, "");
        }
    } else {
        for (uint8_t i = 0; i < outputSlotCount(); ++i) {
            if (outputSlotPin(i) == pin) {
                const char *owner = outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR
                                        ? "MOTOR"
                                        : "SERVO";
                resourceAddClaim(claim, owner, (int)i + 1, "OUT");
            }
        }
#ifdef TARGET_PORT0_TX
        if (pin == TARGET_PORT0_TX) {
            resourceAddUartClaim(claim, 0, true);
        }
#endif
#ifdef TARGET_PORT0_RX
        if (pin == TARGET_PORT0_RX) {
            resourceAddUartClaim(claim, 0, false);
        }
#endif
#ifdef TARGET_PORT1_TX
        if (pin == TARGET_PORT1_TX) {
            resourceAddUartClaim(claim, 1, true);
        }
#endif
#ifdef TARGET_PORT1_RX
        if (pin == TARGET_PORT1_RX) {
            resourceAddUartClaim(claim, 1, false);
        }
#endif
#ifdef TARGET_PORT2_TX
        if (pin == TARGET_PORT2_TX) {
            resourceAddUartClaim(claim, 2, true);
        }
#endif
#ifdef TARGET_PORT2_RX
        if (pin == TARGET_PORT2_RX) {
            resourceAddUartClaim(claim, 2, false);
        }
#endif
#ifdef TARGET_I2C_SDA
        if (pin == TARGET_I2C_SDA) {
            resourceAddClaim(claim, "I2C", 1, "SDA");
        }
#endif
#ifdef TARGET_I2C_SCL
        if (pin == TARGET_I2C_SCL) {
            resourceAddClaim(claim, "I2C", 1, "SCL");
        }
#endif
#ifdef TARGET_LP_UART_TX
        if (TARGET_LP_UART_TX_ENABLE && TARGET_LP_UART_TX >= 0 &&
            pin == TARGET_LP_UART_TX) {
            resourceAddClaim(claim, "SERIAL", 3, "UART TX");
        }
#endif
#ifdef TARGET_LP_UART_RX
        if (TARGET_LP_UART_RX >= 0 && pin == TARGET_LP_UART_RX) {
            resourceAddClaim(claim, "SERIAL", 3, "UART RX");
        }
#endif
#ifdef TARGET_STATUS_LED_GPIO
        if (pin == TARGET_STATUS_LED_GPIO) {
            resourceAddClaim(claim, "STATUS LED", 0, "");
        }
#endif
#ifdef TARGET_LED_STRIP_GPIO
        if (pin == TARGET_LED_STRIP_GPIO) {
            resourceAddClaim(claim, "LED STRIP", 0, "");
        }
#endif
    }
#endif

    {
        int32_t beeperEnabled = 0;
        int32_t beeperPin = 255;

        if (paramGet("feature_beeper", &beeperEnabled) &&
            beeperEnabled != 0 &&
            paramGet("beeper_pin", &beeperPin) &&
            beeperPin >= 0 && beeperPin <= 254 && pin == (int)beeperPin) {
            resourceAddClaim(claim, "BEEPER", 1, "OUT");
        }
    }
}

/* iNav fc/cli.c:cliResource picks the form with "if (index > 0)":
 * "%c%02d: %s%d %s" for an indexed resource and "%c%02d: %s %s" otherwise
 * (only FREE reaches that path, with an empty resource name).  Owner and
 * index share a single "%s%d" conversion, so the missing space between them
 * is structural rather than a formatting accident. */
static void resourceWritePin(int pin)
{
    resourceClaim_t claim;
    char line[RESOURCE_LINE_MAX];
    const char *owner;
    const char *resource;
    const char *conflict;

    resourceClaimPin(pin, &claim);
    owner = claim.claimed ? claim.owner : "FREE";
    resource = claim.claimed ? claim.resource : "";
    conflict = claim.conflict ? " !CONFLICT" : "";

    if (claim.index > 0) {
        (void)snprintf(line, sizeof(line), "A%02d: %s%d %s%s\r\n", pin,
                       owner, claim.index, resource, conflict);
    } else {
        (void)snprintf(line, sizeof(line), "A%02d: %s %s%s\r\n", pin,
                       owner, resource, conflict);
    }
    writeStr(line);
}

/*
 * `resource output` - one diagnostic line with the TARGET's output slot ->
 * GPIO mapping, in TARGET_OUTPUT_SLOTS order.  This is the table the output
 * layer builds its servo list from; `resource` itself prints the same pins
 * per pin number.
 */
static void resourceWriteOutputMap(void)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    const outputCandidatePlan_t *plan = outputModelPlan();
    char token[RESOURCE_LINE_MAX];
    uint8_t count = 0u;

    writeStr("OUT:");
    if (plan != NULL) {
        count = plan->activeCount;
        if (count > OUTPUT_CANDIDATE_MAX_ACTIVE) {
            count = OUTPUT_CANDIDATE_MAX_ACTIVE;
        }
        for (uint8_t i = 0u; i < count; ++i) {
            const outputCandidateOutput_t *output = &plan->outputs[i];

            (void)snprintf(
                token, sizeof(token), "%sS%u=GPIO%d %s CH%u %luHz",
                i == 0u ? " " : "; ", (unsigned)(output->sourceS + 1u),
                (int)output->pin,
                output->domain == OUTPUT_CANDIDATE_DOMAIN_MOTOR ? "MOTOR"
                                                               : "SERVO",
                (unsigned)output->hardwareChannel,
                (unsigned long)output->frequencyHz);
            writeStr(token);
        }
    }
    writeStr("\r\nUNASSIGNED: servo=");
    (void)snprintf(token, sizeof(token), "%u",
                   (unsigned)(plan != NULL ? plan->unassignedServoCount : 0u));
    writeStr(token);
    writeStr("\r\n");
#else
    char token[16];

    writeStr("OUT:");
    for (uint8_t slot = 0; slot < outputSlotCount(); ++slot) {
        const char *domain =
            outputSlotDomain(slot) == OUTPUT_DOMAIN_MOTOR ? "MOTOR" : "SERVO";

        (void)snprintf(token, sizeof(token), " %d=", (int)outputSlotPin(slot));
        writeStr(token);
        writeStr(domain);
    }
    writeStr("\r\n");
#endif
}

static bool cmdResource(int argc, char **argv)
{
#if TARGET_OUTPUT_MODEL_CANDIDATE_S
    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "candidates")) {
        resourceWriteCandidates();
        return true;
    }
#endif
    if (argc == 2 && asciiEqualsIgnoreCase(argv[1], "output")) {
        resourceWriteOutputMap();
        return true;
    }

    if (argc == 2 && !asciiEqualsIgnoreCase(argv[1], "list")) {
        long long pin = -1;

        if (!parseNumeric(argv[1], &pin) || pin < 0 ||
            pin >= RESOURCE_PIN_COUNT) {
            writeStr("### ERROR: resource expects a pin number\r\n");
            return false;
        }
        resourceWritePin((int)pin);
        return true;
    }

    if (argc > 2) {
        writeStr("### ERROR: resource expects a pin number\r\n");
        return false;
    }

    writeStr("IO:\r\n----------------------\r\n");
    for (int pin = 0; pin < RESOURCE_PIN_COUNT; ++pin) {
        resourceWritePin(pin);
    }
    return true;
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
        for (uint8_t row = 0; row < SERIAL_CONFIG_ROW_COUNT; ++row) {
            if (portConfigDescribe(&cfg, row, line, sizeof(line))) {
                writeStr("serial ");
                writeStr(line);
                writeStr("\r\n");
            }
        }
#ifdef CONFIG_BT_ENABLED
        writeStr("BLE: MSP (");
        if (halBleIsConnected()) {
            writeStr("connected");
        } else if (halBleIsAdvertising()) {
            writeStr("advertising");
        } else {
            writeStr("closed");
        }
        writeStr(")\r\n");
#endif
        return true;
    }

    if (argc < 3 || argc > 7) {
        return cmdSerialBad("Parse error");
    }

    long long idValue = -1;
    int rowValue;

    if (!parseNumeric(argv[1], &idValue) ||
        idValue < 0 || idValue > (long long)SERIAL_IDENTIFIER_USB_VCP) {
        writeStr("### ERROR: Invalid port ID ");
        writeStr(argv[1]);
        writeStr("\r\n");
        return false;
    }
    rowValue = serialRowFromIdentifier((uint8_t)idValue);
    if (rowValue < 0) {
        writeStr("### ERROR: Invalid port ID ");
        writeStr(argv[1]);
        writeStr("\r\n");
        return false;
    }

    if ((uint8_t)rowValue == SERIAL_ROW_USB_VCP) {
        return cmdSerialBad("USB VCP row is read-only");
    }

    serialConfig_t candidate;
    uint8_t row = (uint8_t)rowValue;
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
        mask = candidate.portConfigs[row].functionMask;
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

    if ((mask & ~SERIAL_FUNCTION_WIRE_MASK) != 0u) {
        return cmdSerialBad("Invalid/unknown mask");
    }
    if (!portConfigMaskAllowed(mask, NULL, 0, (uint8_t)row)) {
        return cmdSerialBad("Invalid mask: disallowed sharing");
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
        candidate.portConfigs[row].baudIndex[(uint8_t)(i - 3)] = index;
    }

    candidate.portConfigs[row].functionMask = mask;
    if (!portConfigApplySerialConfig(&candidate, err, sizeof(err))) {
        writeSerialError(err);
        return false;
    }

    return true;
}

#ifdef CONFIG_BT_ENABLED
static bool cmdBle(int argc, char **argv)
{
    hal_ble_status_t status;
    const char *arg = (argc > 1) ? argv[1] : "status";
    char line[192];

    if (argc > 2) {
        writeStr("Usage: ble [status|enable|on|disable|off]\r\n");
        return false;
    }
    if (asciiEqualsIgnoreCase(arg, "enable") ||
        asciiEqualsIgnoreCase(arg, "on")) {
        if (!halBleSetAdvertising(true)) {
            writeStr("### ERROR: BLE enable refused\r\n");
            return false;
        }
        writeStr("BLE: advertising enabled\r\n");
        return true;
    }
    if (asciiEqualsIgnoreCase(arg, "disable") ||
        asciiEqualsIgnoreCase(arg, "off")) {
        if (!halBleSetAdvertising(false)) {
            writeStr("### ERROR: BLE disable refused\r\n");
            return false;
        }
        writeStr("BLE: advertising disabled\r\n");
        return true;
    }
    if (!asciiEqualsIgnoreCase(arg, "status")) {
        writeStr("Usage: ble [status|enable|on|disable|off]\r\n");
        return false;
    }
    if (!halBleGetStatus(&status)) {
        writeStr("BLE: unavailable\r\n");
        return true;
    }

    snprintf(line, sizeof(line),
             "BLE: ready=%u connected=%u advertising=%u adv_active=%u "
             "generation=%lu\r\n",
             status.ready ? 1u : 0u, status.connected ? 1u : 0u,
             status.advertising ? 1u : 0u, status.adv_active ? 1u : 0u,
             (unsigned long)status.generation);
    writeStr(line);
    {
        uint32_t remainingMs = 0;
        uint32_t remainingSeconds = 0u;

        if (status.advertising) {
            remainingMs = status.window_deadline_ms - platformMillis();
            if ((int32_t)remainingMs > 0) {
                remainingSeconds = (remainingMs + 999u) / 1000u;
            }
        }
        snprintf(line, sizeof(line),
                 "window: deadline=%lums remaining=%lus\r\n",
                 (unsigned long)status.window_deadline_ms,
                 (unsigned long)remainingSeconds);
        writeStr(line);
    }
    {
        const char *name = systemConfig.craftName[0] != '\0'
                               ? systemConfig.craftName
                               : P2_TARGET_NAME;

        snprintf(line, sizeof(line), "name: %s\r\n", name);
        writeStr(line);
    }
    snprintf(line, sizeof(line), "drops: tx=%lu rx=%lu\r\n",
             (unsigned long)status.tx_drop_bytes,
             (unsigned long)status.rx_drop_bytes);
    writeStr(line);
    return true;
}
#endif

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
    if (state->uartPort < UART_PORT_COUNT) {
        snprintf(line, sizeof(line), "uart_rx %lu\r\n",
                 (unsigned long)uartPortRxBytes(state->uartPort));
        writeStr(line);
        snprintf(line, sizeof(line), "uart_dropped %lu\r\n",
                 (unsigned long)uartPortRxDropped(state->uartPort));
        writeStr(line);
    } else {
        writeStr("uart_rx -\r\n");
        writeStr("uart_dropped -\r\n");
    }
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
                 (unsigned)channels->channel[ch].data);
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
    s_cliGeneration++;
    s_cliPending = false;
    s_mode = CONSOLE_MODE_CLI;
    s_lineLen = 0;
    s_line[0] = '\0';
    s_promptPending = false;
    s_promptRedraw = false;
    s_cliMspDiscarding = false;
    mspPortReset(&s_cliMspDiscard);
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
                /* No TAB here: a UART adapter that echoes TX would feed the
                 * separator back as another completion request. */
                writeStr("  ");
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
    if (s_mode == CONSOLE_MODE_CLI && !s_dumpActive && !s_passthroughActive) {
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
    mspPortReset(&s_consoleMsp);
    mspPortProcessByte(&s_consoleMsp, byte);
}

static void finishMspFrame(void)
{
    mspSerialProcessCommand(&s_consoleMsp);
    mspPortReset(&s_consoleMsp);
    s_mode = s_cliPending ? CONSOLE_MODE_CLI_PENDING : CONSOLE_MODE_IDLE;
    serviceCliPending();
}

static bool discardCliMspByte(uint8_t byte)
{
    if (!s_cliMspDiscarding) {
        if (byte != '$') {
            return false;
        }
        s_cliMspDiscarding = true;
        mspPortReset(&s_cliMspDiscard);
    }

    mspPortProcessByte(&s_cliMspDiscard, byte);
    if (s_cliMspDiscard.c_state == MSP_STATE_COMMAND_RECEIVED) {
        mspPortReset(&s_cliMspDiscard);
        s_cliMspDiscarding = false;
    } else if (s_cliMspDiscard.c_state == MSP_STATE_IDLE && byte != '$') {
        /* Not an MSP frame after all.  Replay the byte as CLI text. */
        s_cliMspDiscarding = false;
        handleCliByte(byte);
    }
    return true;
}

void consoleProcess(void)
{
    uint8_t buf[CONSOLE_READ_BATCH];
    int n;

    if (s_passthroughActive) {
        return;
    }

    serviceCliPending();
    serviceDump();
    if (s_dumpActive) {
        flushPrompt();
        return;
    }

    if (s_uartCliIdentifier != SERIAL_PORT_NONE) {
        n = serialRead((uint8_t)s_uartCliIdentifier, buf, sizeof(buf), 0);
    } else {
        n = serialRead(SERIAL_PORT_USB, buf, sizeof(buf), 0);
    }
    if (n <= 0) {
        flushPrompt();
        return;
    }

    for (int i = 0; i < n; i++) {
        uint8_t byte = buf[i];

        s_lastByteMs = platformMillis();

        if (s_mode == CONSOLE_MODE_CLI && discardCliMspByte(byte)) {
            continue;
        }

        if (s_mode == CONSOLE_MODE_MSP) {
            mspPortProcessByte(&s_consoleMsp, byte);
            if (s_consoleMsp.c_state == MSP_STATE_COMMAND_RECEIVED) {
                finishMspFrame();
            } else if (s_consoleMsp.c_state == MSP_STATE_IDLE && byte != '$') {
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
        if (s_passthroughActive) {
            return;
        }
    }

    if (s_passthroughActive) {
        return;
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
    if (s_uartCliIdentifier != SERIAL_PORT_NONE) {
        n = serialWrite((uint8_t)s_uartCliIdentifier, buf, len);
    } else {
        n = serialWrite(SERIAL_PORT_USB, buf, len);
    }
    if (n != len) {
        s_errors++;
    }
    return n;
}

bool consoleEnterUart(int identifier)
{
    uint8_t discard[32];

    if (identifier < 0 || s_mode != CONSOLE_MODE_IDLE) {
        return false;
    }
    /*
     * The LP-core RX ring may still contain MSP frames that arrived before
     * the '#' quiet window.  If they are parsed as CLI text, a binary 0x3F
     * ('?') or TAB triggers completion and can look like a self-sustaining
     * prompt cache.  Drop the pre-CLI transport backlog first.
     */
    while (serialRead((uint8_t)identifier, discard, sizeof(discard), 0) > 0) {
    }
    s_uartCliIdentifier = identifier;
    s_cliPending = false;
    enterCli();
    flushPrompt();
    return true;
}

bool consoleIsActive(void)
{
    return s_mode == CONSOLE_MODE_CLI || s_mode == CONSOLE_MODE_CLI_PENDING;
}

/*
 * Non-blocking console MSP transport.  Used for MSP_SIMULATOR replies so a
 * full USB TX ring cannot stall the 100 Hz control slot.  The HAL contract is
 * all-or-nothing: the whole frame is queued or nothing is; a short result is
 * counted and the frame is discarded whole.
 */
static int consoleMspTryWrite(const uint8_t *buf, int len)
{
    int n;

    if (len <= 0) {
        return 0;
    }
    n = serialTryWrite(SERIAL_PORT_USB, buf, len);
    if (n != len) {
        s_mspDrops++;
    }
    return n;
}

uint32_t consoleMspDropCount(void)
{
    return s_mspDrops;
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

bool consoleResetRequested(void)
{
    return s_resetRequested || mspFcRebootPending();
}

void consoleResetComplete(void)
{
    s_resetRequested = false;
    mspFcRebootPendingClear();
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
    s_uartCliIdentifier = SERIAL_PORT_NONE;
    s_cliPending = false;
    s_promptPending = false;
    s_promptRedraw = false;
    s_resetRequested = false;
    s_passthroughActive = false;
    mspFcRebootPendingClear();
    s_lastByteMs = 0;
    s_errors = 0;
    s_mspDrops = 0;
    s_cliGeneration = 0;
#ifndef CONSOLE_NO_SENSOR_TASKS
    s_i2cScanPending = false;
    s_i2cScanGeneration = 0;
#endif
    s_modeOutputMode = OUTPUT_MODE_MANUAL;
    s_modeNavValid = false;
    s_modeAttitudeValid = false;
    s_dumpActive = false;
    s_dumpIsDiff = false;
    s_dumpShowDefaults = false;
    s_dumpBlock = (uint8_t)DUMP_BLOCK_VERSION;
    s_dumpIndex = 0;
    s_dumpBlockStarted = false;
    {
        uartFrameFormat_t usbFrame = {
            (uint8_t)HAL_UART_DATA_BITS_8,
            (uint8_t)HAL_UART_PARITY_NONE,
            (uint8_t)HAL_UART_STOP_BITS_1,
        };

        (void)serialOpen(SERIAL_PORT_USB, PORT_FUNCTION_MSP, 0u, usbFrame,
                         false, false, SERIAL_COMM_FULL_DUPLEX, NULL);
    }
    mspPortInit(&s_consoleMsp, SERIAL_PORT_USB, MSP_TRANSPORT_CONSOLE,
                consoleWrite);
    s_consoleMsp.tryWrite = consoleMspTryWrite;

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
