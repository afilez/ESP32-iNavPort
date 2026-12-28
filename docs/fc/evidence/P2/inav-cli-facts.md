# iNav 7.1.0-RC1 CLI contract facts (evidence)

Source tree: `tools/reference/inav-7.1.0-rc1`
Files read:

- `src/main/fc/cli.c` (4557 lines)
- `src/main/fc/cli.h`
- `src/main/fc/settings.c` (350 lines)
- `src/main/msp/msp_serial.c`
- `src/main/rx/rx.h`, `src/main/rx/rx.c`, `src/main/fc/rc_modes.h`, `src/main/flight/mixer.h`

Path correction: the task named `src/main/cli/`, but that directory does not
exist in this source tree. `ls src/main/cli/` returned "No such file or
directory"; `find src/main -iname 'cli*.c'` returned
`src/main/fc/cli.c` and `src/main/fc/cli.h`. All references below use
`src/main/fc/cli.c`.

Notation: `\r\n`, `\r`, `\n`, `\t`, `\010`, `\033` in quoted strings are the
literal C escape sequences from the source, not visible characters. "Rendered"
means the bytes after C escape expansion.

---

## 1. Entry, banner, prompt, exit

### 1.1 Entry byte / sequence

- CLI entry is a single byte `'#'` (`0x23`) received as non-MSP data on an
  MSP-enabled serial port:
  `if (receivedChar == '#') { mspPort->pendingRequest = MSP_PENDING_CLI; return; }`
  - `src/main/msp/msp_serial.c:423-428`
- A `pendingRequest` is only acted on after at least 100 ms without activity:
  `if ((mspPort->pendingRequest == MSP_PENDING_NONE) || (millis() - mspPort->lastActivityMs < 100)) { return; }`
  - `src/main/msp/msp_serial.c:437-441`
- Entry then calls `cliEnter(mspPort->port)` and disables the MSP port:
  - `src/main/msp/msp_serial.c:448-453`
- No other CLI entry byte or key sequence was found in `cli.c` / `msp_serial.c`.
  The serial `reboot_character` enters the bootloader, not the CLI:
  `src/main/msp/msp_serial.c:430-433`.

### 1.2 Banner

Normal build (`CLI_MINIMAL_VERBOSITY` not defined):

```c
cliPrintLine("\r\nEntering CLI Mode, type 'exit' to return, or 'help'");
```

- Source: `src/main/fc/cli.c:4541`
- Rendered: `\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n`
  (`cliPrintLine` appends `\r\n`, `src/main/fc/cli.c:247-251`)

Minimal build (`CLI_MINIMAL_VERBOSITY` defined):

```c
cliPrintLine("\r\nCLI");
```

- Source: `src/main/fc/cli.c:4543-4544`
- Rendered: `\r\nCLI\r\n`

### 1.3 Prompt

```c
static void cliPrompt(void)
{
    cliPrint("\r\n# ");
    bufWriterFlush(cliWriter);
}
```

- Source: `src/main/fc/cli.c:601-605`
- Rendered prompt: `\r\n# `
- There is no `cliSetPrompt()` function in this tree. The prompt is the fixed
  literal `# ` preceded by CRLF.

### 1.4 Exit command and Ctrl-D

- Command table entry `exit`: `src/main/fc/cli.c:4308`
  (`CLI_COMMAND_DEF("exit", NULL, NULL, cliExit)`)
- Handler: `src/main/fc/cli.c:3252-3270`
- Ctrl-D exits only when the line buffer is empty:
  `else if (!bufferIndex && c == 4) { cliExit(cliBuffer); return; }`
  - `src/main/fc/cli.c:4467-4469`

Normal-build output:

```c
cliPrintLine("\r\nLeaving CLI mode, unsaved changes lost.");
```

- Source: `src/main/fc/cli.c:3257`
- Rendered: `\r\nLeaving CLI mode, unsaved changes lost.\r\n`

Then `cliReboot()` -> `cliRebootEx(false)` prints:

```c
cliPrint("\r\nRebooting");
```

- Source: `src/main/fc/cli.c:3210-3217`
- Rendered: `\r\nRebooting` (no trailing CRLF; reboot follows)

So normal `exit` on the wire ends with:

```text
\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting
```

With `CLI_MINIMAL_VERBOSITY` the leaving line is omitted; only
`\r\nRebooting` is printed.

---

## 2. Line length and line editing

### 2.1 Buffer and maximum line length

```c
static char cliBuffer[64];
static uint32_t bufferIndex = 0;
```

- Source: `src/main/fc/cli.c:137-138`

Accepted characters are appended only while:

```c
} else if (bufferIndex < sizeof(cliBuffer) && c >= 32 && c <= 126) {
```

- Source: `src/main/fc/cli.c:4520`
- `sizeof(cliBuffer)` is 64, so up to 64 bytes can be stored
  (`bufferIndex` 0..63, incremented to 64 after the last accepted byte).
- On Enter the handler writes `cliBuffer[bufferIndex] = 0;`
  (`src/main/fc/cli.c:4492`). With 64 accepted bytes this writes index 64,
  one byte past the 64-byte array. There is no explicit line-length macro or
  runtime guard; tab completion separately caps at `sizeof(cliBuffer) - 2`
  (`src/main/fc/cli.c:4446`).
- No "max line length" string or constant exists; the only source fact is the
  `char cliBuffer[64]` declaration.

### 2.2 Input processing

- Only printable ASCII `32..126` is appended.
  - `src/main/fc/cli.c:4520`
- Leading spaces are ignored while the buffer is empty.
  - `src/main/fc/cli.c:4521-4522`
- Tab (`\t`) or `?` performs command-name completion. Ambiguous matches are
  printed separated by tabs and followed by a fresh prompt.
  - `src/main/fc/cli.c:4430-4466`
- Ctrl-D (`4`) exits only if the buffer is empty.
  - `src/main/fc/cli.c:4467-4469`
- Ctrl-L (`12`) clears the screen and reprompts:
  `cliPrint("\033[2J\033[1;1H")`.
  - `src/main/fc/cli.c:4470-4473`
- Enter is CR (`\r`) or LF (`\n`) and is processed only when
  `bufferIndex != 0`; an empty Enter produces no output and no new prompt.
  - `src/main/fc/cli.c:4474`
- On Enter:
  - the first `#` and everything after it is stripped as a comment
    (`src/main/fc/cli.c:4478-4483`);
  - trailing spaces are stripped (`src/main/fc/cli.c:4486-4488`);
  - the buffer is NUL-terminated and matched against `cmdTable`
    (`src/main/fc/cli.c:4491-4504`);
  - the buffer is zeroed after execution (`src/main/fc/cli.c:4507`);
  - a prompt is printed unless `cliMode` became false (`exit`)
    (`src/main/fc/cli.c:4509-4513`).

### 2.3 Backspace

```c
} else if (c == 127) {
    // backspace
    if (bufferIndex) {
        cliBuffer[--bufferIndex] = 0;
        cliPrint("\010 \010");
    }
}
```

- Source: `src/main/fc/cli.c:4514-4519`
- Only `0x7F` (DEL) is treated as backspace.
- It removes one byte, emits backspace-space-backspace (`\010 \010`), and does
  nothing when the buffer is empty.
- `0x08` (Ctrl-H) is not handled specially and is outside the accepted
  `32..126` range, so it is ignored.

### 2.4 Command matching and aliases

- The command table is scanned linearly. A line matches when the line starts
  with the command name, case-insensitively, and the next character is not
  alphanumeric:

```c
if (!sl_strncasecmp(cliBuffer, cmd->name, strlen(cmd->name))
   && !sl_isalnum((unsigned)cliBuffer[strlen(cmd->name)]))
    break;
```

- Source: `src/main/fc/cli.c:4496-4498`
- Full command name must be present; e.g. `ge` does not match `get`.
- Case is ignored (`sl_strncasecmp`).
- The command handler receives `cliBuffer + strlen(cmd->name) + 1`:
  `cmd->func(cliBuffer + strlen(cmd->name) + 1);`
  - `src/main/fc/cli.c:4500-4501`
- The command struct has only `name`, `description`, `args`, `func`; there is
  no alias field and no alias lookup:
  - `src/main/fc/cli.c:4247-4254` (struct), `4256-4270` (macro)
- Therefore: **no command aliases exist in this version.**

---

## 3. Full command table

Source: `const clicmd_t cmdTable[]` at `src/main/fc/cli.c:4275-4400`.
All rows have **no aliases**. "Condition" is the compile-time guard around the
row; rows with "none" are always compiled.

| Name | Aliases | Argument grammar (source literal) | Condition | Line |
|---|---|---|---|---|
| `adjrange` | none | none declared (`NULL`) | none | 4276 |
| `assert` | none | none declared (`NULL`) | `USE_ASSERT` | 4278 |
| `aux` | none | none declared (`NULL`) | none | 4280 |
| `batch` | none | `start \| end` | `USE_CLI_BATCH` | 4282 |
| `beeper` | none | `list\r\n\t<+\|->[name]` | `BEEPER` or `USE_DSHOT` | 4285 |
| `bind_rx` | none | none declared (`NULL`) | `USE_SERIALRX_SRXL2` | 4289 |
| `bootlog` | none | none declared (`NULL`) | `USE_BOOTLOG` | 4292 |
| `color` | none | none declared (`NULL`) | `USE_LED_STRIP` | 4295 |
| `mode_color` | none | none declared (`NULL`) | `USE_LED_STRIP` | 4296 |
| `cli_delay` | none | `Delay in ms` | none | 4298 |
| `defaults` | none | none declared (`NULL`) | none | 4299 |
| `dfu` | none | none declared (`NULL`) | none | 4300 |
| `diff` | none | `[master\|battery_profile\|profile\|rates\|all] {showdefaults}` | none | 4301 |
| `dump` | none | `[master\|battery_profile\|profile\|rates\|all] {showdefaults}` | none | 4303 |
| `eleres_bind` | none | none declared (`NULL`) | `USE_RX_ELERES` | 4306 |
| `exit` | none | none declared (`NULL`) | none | 4308 |
| `feature` | none | `list\r\n\t<+\|->[name]` | none | 4309 |
| `blackbox` | none | `list\r\n\t<+\|->[name]` | `USE_BLACKBOX` | 4313 |
| `flash_erase` | none | none declared (`NULL`) | `USE_FLASHFS` | 4318 |
| `flash_info` | none | none declared (`NULL`) | `USE_FLASHFS` | 4319 |
| `flash_read` | none | `<length> <address>` | `USE_FLASHFS` + `USE_FLASH_TOOLS` | 4321 |
| `flash_write` | none | `<address> <message>` | `USE_FLASHFS` + `USE_FLASH_TOOLS` | 4322 |
| `fwapproach` | none | none declared (`NULL`) | `USE_FW_AUTOLAND` | 4326 |
| `get` | none | `[name]` | none | 4328 |
| `gpspassthrough` | none | none declared (`NULL`) | `USE_GPS` | 4330 |
| `help` | none | none declared (`NULL`) | none | 4332 |
| `led` | none | none declared (`NULL`) | `USE_LED_STRIP` | 4334 |
| `ledpinpwm` | none | `[<value>]\r\n` | `USE_LED_STRIP` | 4335 |
| `map` | none | `[<map>]` | none | 4337 |
| `memory` | none | none declared (`NULL`) | none | 4338 |
| `mmix` | none | none declared (`NULL`) | none | 4339 |
| `motor` | none | `<index> [<value>]` | none | 4340 |
| `msc` | none | none declared (`NULL`) | `USE_USB_MSC` | 4342 |
| `play_sound` | none | `[<index>]\r\n` | none | 4344 |
| `profile` | none | `[<index>]` | none | 4345 |
| `battery_profile` | none | `[<index>]` | none | 4347 |
| `mixer_profile` | none | `[<index>]` | none | 4349 |
| `resource` | none | none declared (`NULL`) | none | 4351 |
| `rxrange` | none | none declared (`NULL`) | none | 4352 |
| `safehome` | none | none declared (`NULL`) | `USE_SAFE_HOME` | 4354 |
| `save` | none | none declared (`NULL`) | none | 4356 |
| `serial` | none | none declared (`NULL`) | none | 4357 |
| `serialpassthrough` | none | `<id> [baud] [mode] : passthrough to serial` | `USE_SERIAL_PASSTHROUGH` | 4359 |
| `servo` | none | none declared (`NULL`) | none | 4361 |
| `logic` | none | `<rule> <enabled> <activatorId> <operation> <operand A type> <operand A value> <operand B type> <operand B value> <flags>\r\n\treset\r\n` | `USE_PROGRAMMING_FRAMEWORK` | 4363 |
| `gvar` | none | `<gvar> <default> <min> <max>\r\n\treset\r\n` | `USE_PROGRAMMING_FRAMEWORK` | 4367 |
| `pid` | none | `<#> <enabled> <setpoint type> <setpoint value> <measurement type> <measurement value> <P gain> <I gain> <D gain> <FF gain>\r\n\treset\r\n` | `USE_PROGRAMMING_FRAMEWORK` | 4371 |
| `osd_custom_elements` | none | `<#> <part0 type> <part0 value> <part1 type> <part1 value> <part2 type> <part2 value> <visibility type> <visibility value> <text>\r\n` | `USE_PROGRAMMING_FRAMEWORK` + `USE_OSD` | 4375 |
| `set` | none | `[<name>=<value>]` | none | 4380 |
| `smix` | none | `<rule> <servo> <source> <rate> <speed> <conditionId>\r\n\treset\r\n` | none | 4381 |
| `sd_info` | none | none declared (`NULL`) | `USE_SDCARD` | 4385 |
| `status` | none | none declared (`NULL`) | none | 4387 |
| `tasks` | none | none declared (`NULL`) | none | 4388 |
| `temp_sensor` | none | none declared (`NULL`) | `USE_TEMPERATURE_SENSOR` | 4390 |
| `version` | none | none declared (`NULL`) | none | 4392 |
| `wp` | none | none declared (`NULL`) | `NAV_NON_VOLATILE_WAYPOINT_STORAGE` + `NAV_NON_VOLATILE_WAYPOINT_CLI` | 4394 |
| `osd_layout` | none | `[<layout> [<item> [<col> <row> [<visible>]]]]` | `USE_OSD` | 4397 |
| `timer_output_mode` | none | `[<timer> [<AUTO\|MOTORS\|SERVOS>]]` | none | 4399 |

Factual discrepancy in the declared grammar: `diff`/`dump` advertise
`rates`, but `printConfig()` recognizes only `master`, `profile`,
`battery_profile`, `mixer_profile`, `all`, and `showdefaults`.
`src/main/fc/cli.c:3999-4017`. An unrecognized token is treated as an option
string and produces a full dump; no error is printed.

---

## 4. Per-command success and error output

Error framing helper:

```c
static void cliPrintError(const char *str)
{
    cliPrint("### ERROR: ");
    cliPrint(str);
}
static void cliPrintErrorLine(const char *str)
{
    cliPrint("### ERROR: ");
    cliPrintLine(str);
}
```

- Source: `src/main/fc/cli.c:253-268`
- Prefix is exactly `### ERROR: ` (three hashes, space, `ERROR`, colon,
  space).
- `cliPrintLine` appends `\r\n` (`src/main/fc/cli.c:247-251`).

### 4.1 `get`

Source: `src/main/fc/cli.c:3520-3554`; helpers `534-561`; value printer
`390-449`.

Success, per matching setting:

```c
cliPrintf("%s = ", name);
...
cliPrintLinefeed();
cliPrintVarRange(val);
cliPrintLinefeed();
```

- `"%s = "`: `src/main/fc/cli.c:3531`
- First line ending: `src/main/fc/cli.c:3539`
- Range call: `src/main/fc/cli.c:3540`, printed by `cliPrintVarRange`
- Extra line ending after the range: `src/main/fc/cli.c:3541`

Range literals:

- String: `Max. length: %u` + CRLF — `src/main/fc/cli.c:546`
- Direct numeric: `Allowed range: %d - %u` + CRLF — `src/main/fc/cli.c:549`
- Lookup: `Allowed values:` then for each value `, %s` (comma only after the
  first), then CRLF — `src/main/fc/cli.c:554-560`

Wire examples (literal escape notation):

```text
thr_mid = 50\r\nAllowed range: 0 - 100\r\n\r\n
name = CRAFT\r\nMax. length: 16\r\n\r\n
receiver_type = CRSF\r\nAllowed values: NONE, PPM, SERIAL, MSP, ...\r\n\r\n
```

- A leading-space craft name is printed quoted:
  `cliPrintf(v[0] == ' ' ? "\"%s\"" : "%s", v);`
  - `src/main/fc/cli.c:3532-3535` (quote call at `3535`)
- Matching uses `strstr(name, cmdline) != NULL` and is case-sensitive:
  `src/main/fc/settings.c:102-106`.
- No argument: `cmdline` is empty, and every setting name contains the empty
  string, so `get` with no argument prints **all** settings.
- No match error:

```text
### ERROR: Invalid name\r\n
```

- Source: `src/main/fc/cli.c:3552` with helper `264-268`.

### 4.2 `set`

Source: `src/main/fc/cli.c:3556-3662`.

No argument, or the single argument `*`:

```c
cliPrintLine("Current settings:");
```

- Source: `src/main/fc/cli.c:3568`
- Rendered: `Current settings:\r\n`
- Then for every setting `name = value` + CRLF
  (`src/main/fc/cli.c:3572-3574`). With `*` (`len == 1`) the value printer is
  called with `full = 1`, so numeric values append their min and max:
  `"%d %u"` — `src/main/fc/cli.c:437`.

`set <name>=<value>` exact-match success:

```c
cliPrintf("%s set to ", name);
cliPrintVar(val, 0);
```

- Source: `src/main/fc/cli.c:3647-3648`
- Rendered (the handler itself emits no newline):
  `<name> set to <value>`
- The next prompt supplies `\r\n# `.
- Exact name match is case-insensitive and requires the full name:
  `src/main/fc/settings.c:108-112`.
- `VAR_STRING` values are uppercased before storing
  (`src/main/fc/cli.c:3596-3598`); for `name` / `pilot_name`, surrounding
  quotes are removed (`src/main/fc/cli.c:3599-3604`).
- Direct numeric values may contain only `0123456789.+-`
  (`src/main/fc/cli.c:3612`) and must be within min/max.
- Lookup values are matched case-insensitively against the lookup table
  (`src/main/fc/cli.c:3629-3642`).

Invalid value:

```c
cliPrintError("Invalid value. ");
cliPrintVarRange(val);
cliPrintLinefeed();
```

- Source: `src/main/fc/cli.c:3649-3652`
- Rendered for a direct numeric setting:
  `### ERROR: Invalid value. Allowed range: <min> - <max>\r\n\r\n`
- Rendered for a lookup setting:
  `### ERROR: Invalid value. Allowed values: <v1>, <v2>, ...\r\n\r\n`
- Note: there is no newline between `Invalid value. ` and the range text.

Invalid name:

```text
### ERROR: Invalid name\r\n
```

- Source: `src/main/fc/cli.c:3658`

No `=` in the argument:

```c
} else {
    // no equals, check for matching variables.
    cliGet(cmdline);
}
```

- Source: `src/main/fc/cli.c:3659-3662`
- Therefore `set <substring>` behaves exactly like `get <substring>`.

### 4.3 `dump`

Source: `src/main/fc/cli.c:4209-4212` -> `printConfig()` `3996-4207`.

Success is a generated transcript. Exact fixed literals:

- For the default (master) path and for `all`, the first header is
  `cliPrintHashLine("version")`
  - `src/main/fc/cli.c:4038`
  - `cliPrintHashLine` output is `\r\n# ` + string + `\r\n`
    (`src/main/fc/cli.c:278-282`).
  - Rendered: `\r\n# version\r\n`
  - For `dump profile` / `dump battery_profile` / `dump mixer_profile`, this
    header is not printed; output starts with the corresponding section.
- Then `cliVersion(NULL)`:
  - `# %s/%s %s %s / %s (%s)\r\n` and `# GCC-%s\r\n`
    (`src/main/fc/cli.c:3926-3936`)
- Optional batch header/command when `USE_CLI_BATCH`:
  `\r\n# start the command batch\r\nbatch start\r\n`
  (`src/main/fc/cli.c:4041-4044`)
- Section headers use the same `cliPrintHashLine` form. Literal header strings,
  in order, from `src/main/fc/cli.c:4038-4197`:
  `version`, `start the command batch`, `reset configuration to default
  settings\r\ndefaults noreboot` (diff + all only), `resources`,
  `Timer overrides`, `Outputs [servo]`, `safehome`, `Fixed Wing Approach`,
  `features`, `beeper`, `blackbox`, `Receiver: Channel map`, `Ports`, `LEDs`,
  `LED color`, `LED mode_color`, `Modes [aux]`, `Adjustments [adjrange]`,
  `Receiver rxrange`, `temp_sensor`, `Mission Control Waypoints [wp]`,
  `OSD [osd_layout]`, `Programming: logic`, `Programming: global variables`,
  `Programming: PID controllers`, `OSD: custom elements`, `master`,
  `mixer_profile`, `Mixer: motor mixer`, `Mixer: servo mixer`, `profile`,
  `battery_profile`, `restore original profile selection`,
  `save configuration\r\nsave`, `end the command batch`.
- Setting lines are `set %s = <value>\r\n`
  (`src/main/fc/cli.c:508-519`); with `showdefaults`, changed values are
  preceded by a commented default line `#set %s = <value>\r\n`
  (`src/main/fc/cli.c:509-516`).
- Profile selection lines:
  - `profile %d\r\n` via a format that itself already ends in `\r\n`, so the
    rendered line has two CRLF pairs — `src/main/fc/cli.c:3381`
  - `battery_profile %d\r\n` — `src/main/fc/cli.c:3409`
  - `mixer_profile %d\r\n` — `src/main/fc/cli.c:3436`
- Tail (master/all only): `cliPrintHashLine("save configuration\r\nsave")`
  - `src/main/fc/cli.c:4195`
  - Rendered: `\r\n# save configuration\r\nsave\r\n`
- Optional batch tail: `\r\n# end the command batch\r\nbatch end\r\n`
  - `src/main/fc/cli.c:4198-4202`

Malformed/unknown option: no error. `printConfig()` falls back to
`options = cmdline` (`src/main/fc/cli.c:4010-4012`) and still prints the dump.

### 4.4 `diff`

Source: `src/main/fc/cli.c:4214-4217` -> same `printConfig(cmdline, true)`.

The fixed output and headers are the same as `dump`. Differences:

- `dumpMask` gets `DO_DIFF` (`src/main/fc/cli.c:4014-4016`).
- `cliDumpPrintLinef()` suppresses a line only when it equals the default:
  `if (!((dumpMask & DO_DIFF) && equalsDefault))`
  (`src/main/fc/cli.c:314-322`).
- With `all`, the reset header
  `\r\n# reset configuration to default settings\r\ndefaults noreboot\r\n`
  is printed (`src/main/fc/cli.c:4047-4052`).
- For master/all, headers and the final `save` line are still printed even
  when nothing differs; only the per-setting lines are filtered.
- No error strings are emitted for bad options.

### 4.5 `defaults`

Source: `src/main/fc/cli.c:3502-3518`.

```c
cliPrint("Resetting to defaults");
```

- Source: `src/main/fc/cli.c:3506`
- Rendered: `Resetting to defaults`
- Then `cliReboot()` prints `\r\nRebooting`
  (`src/main/fc/cli.c:3210-3217`).
- Full normal output: `Resetting to defaults\r\nRebooting`
- `defaults noreboot` is recognized by `checkCommand(cmdline, "noreboot")`
  (`src/main/fc/cli.c:3516`); then only `Resetting to defaults` is printed.
- No error strings.

### 4.6 `save`

Source: `src/main/fc/cli.c:3482-3500`.

```c
cliPrint("Saving");
```

- Source: `src/main/fc/cli.c:3494`
- Then `cliReboot()` prints `\r\nRebooting`.
- Full normal output: `Saving\r\nRebooting`
- Batch-only error (when `USE_CLI_BATCH` and a prior batch command failed):

```text
### ERROR: ERRORS WERE DETECTED - PLEASE REVIEW BEFORE CONTINUING\r\n
### ERROR: PLEASE FIX ERRORS THEN 'SAVE'\r\n
```

- Source: `src/main/fc/cli.c:3487-3491`; literals at `3447-3454`.
- No batch: no error path.

### 4.7 `feature`

Source: `src/main/fc/cli.c:2905-2969`.

No argument:

```text
Enabled: <name> <name> ... \r\n
```

- Literal `Enabled: ` at `src/main/fc/cli.c:2911`; each enabled feature is
  printed as `%s ` (`2918`); CRLF at `2920`.

`feature list` (or any prefix of `list` of matching length, because the test is
`sl_strncasecmp(cmdline, "list", len)`):

```text
Available: <name> <name> ... \r\n
```

- Literal `Available: ` at `src/main/fc/cli.c:2922`; each feature at
  `2928`; CRLF at `2930`.

Enable:

```text
Enabled <name>
```

- Literals `Enabled` (`src/main/fc/cli.c:2961`) and ` %s`
  (`src/main/fc/cli.c:2963`). No newline; the prompt supplies `\r\n# `.

Disable (`-<name>`):

```text
Disabled <name>
```

- Literal `Disabled` at `src/main/fc/cli.c:2958`; ` %s` at `2963`.

Errors:

- Unknown feature: `### ERROR: Invalid name\r\n`
  — `src/main/fc/cli.c:2943`
- GPS feature requested when `USE_GPS` is not compiled in:
  `### ERROR: unavailable\r\n` — `src/main/fc/cli.c:2952`
- Feature matching is case-insensitive and prefix-based on the supplied
  argument length; the first table match wins (`src/main/fc/cli.c:2938-2966`).

### 4.8 `map`

Source: `src/main/fc/cli.c:3168-3202`.

Every invocation that reaches the end of the handler prints the current map:

```c
cliPrint("Map: ");
...
cliPrintLinef("%s", out);
```

- Literals: `Map: ` at `src/main/fc/cli.c:3191`, `"%s"` + CRLF at `3197`.
- Rendered: `Map: <four letters>\r\n`. The four letters come from
  `rcChannelLetters[] = "AERT"` (`src/main/rx/rx.c:68`) and
  `MAX_MAPPABLE_RX_INPUTS = 4` (`src/main/rx/rx.h:97`).
- Valid argument: exactly 4 characters (`len == MAX_MAPPABLE_RX_INPUTS`), each
  in `AERT`, no duplicates (`src/main/fc/cli.c:3173-3186`).
- Invalid or duplicate letter:
  `### ERROR: Parse error\r\n` (`src/main/fc/cli.c:3184`) **and return**, so
  the `Map:` line is not printed (`3185`).
- Wrong length (non-zero, not 4):
  `### ERROR: Parse error\r\n` (`src/main/fc/cli.c:3189`), then execution
  continues and the `Map:` line is printed.
- `map` with no argument is valid: it skips parsing and prints the map
  (`src/main/fc/cli.c:3188-3197`).

### 4.9 `aux`

Source: `src/main/fc/cli.c:712-753`; printer `678-709`.

No argument:

```text
aux <index> <permanent mode id> <aux channel> <start> <end>\r\n
```

- Format literal `aux %u %u %u %u %u` at `src/main/fc/cli.c:680`; one line
  per `MAX_MODE_ACTIVATION_CONDITION_COUNT` entry (40,
  `src/main/fc/rc_modes.h:91`).
- Range start/end are printed as channel values via
  `MODE_STEP_TO_CHANNEL_VALUE()` (`src/main/fc/cli.c:701-707`).

Set form (derived from the handler): `<index> <permanent mode id> <aux
channel> <range start> <range end>`.

- All four values must be valid (`validArgumentCount == 4`).
- Success: **no output**; the prompt follows.
- If fewer/invalid values are supplied, the entry is zeroed silently:

```c
if (validArgumentCount != 4) {
    memset(mac, 0, sizeof(modeActivationCondition_t));
}
```

- Source: `src/main/fc/cli.c:745-747`
- No `### ERROR` is printed for this malformed case.
- Index `>= MAX_MODE_ACTIVATION_CONDITION_COUNT`:
  `### ERROR: index must be between 0 and 39\r\n`
  - `cliShowArgumentRangeError("index", 0, MAX_MODE_ACTIVATION_CONDITION_COUNT - 1)`
    at `src/main/fc/cli.c:750-751`; format `%s must be between %d and %d` at
    `src/main/fc/cli.c:614`.
  - `MAX_MODE_ACTIVATION_CONDITION_COUNT` is 40 (`src/main/fc/rc_modes.h:91`).

### 4.10 `mixer`

**Absent.** There is no command named `mixer` in this version. Evidence:

- `grep -n 'CLI_COMMAND_DEF("mixer"' src/main/fc/cli.c` -> exit 1, no match.
- The table contains `mmix` (`src/main/fc/cli.c:4339`), `smix`
  (`4381`), and `mixer_profile` (`4349`), but not `mixer`.
- No success or error strings for a `mixer` command exist.

Related `mmix` facts (source `src/main/fc/cli.c:1098-1140`; printer
`1059-1092`):

- No argument: prints `mmix %d %s %s %s %s` lines until the first motor with
  zero throttle (`src/main/fc/cli.c:1061-1091`).
- `mmix reset`: silently zeroes all motor throttles
  (`src/main/fc/cli.c:1105-1109`).
- Set form: `<index> <throttle> <roll> <pitch> <yaw>`; all four values are
  required (`check == 4`); success prints the full `mmix` table
  (`src/main/fc/cli.c:1134-1138`).
- Malformed number of values: `### ERROR: Parse error\r\n`
  (`src/main/fc/cli.c:1134-1136`; helper `609`).
- Index `>= MAX_SUPPORTED_MOTORS`:
  `### ERROR: index must be between 0 and <MAX_SUPPORTED_MOTORS-1>\r\n`
  - `cliShowArgumentRangeError("index", 0, MAX_SUPPORTED_MOTORS - 1)` at
    `src/main/fc/cli.c:1140`.
  - `MAX_SUPPORTED_MOTORS` is `TARGET_MOTOR_COUNT`, or 12 when that is not
    defined (`src/main/flight/mixer.h:25-28`).

### 4.11 `resource`

Source: `src/main/fc/cli.c:3953-3970`.

`cmdline` is unused (`UNUSED(cmdline)`), so any argument is ignored.

Success output:

```c
cliPrintLinef("IO:\r\n----------------------");
```

- Source: `src/main/fc/cli.c:3956`
- Rendered: `IO:\r\n----------------------\r\n`
- Then one line per used IO record:

```c
cliPrintLinef("%c%02d: %s%d %s", ...);   // index > 0
cliPrintLinef("%c%02d: %s %s", ...);      // index == 0
```

- Source: `src/main/fc/cli.c:3964-3968`
- The first `%c%02d` is the GPIO port letter and two-digit pin; the remaining
  fields are the owner name, optional index, and resource name.
- No error strings.

### 4.12 `serial`

Source: `src/main/fc/cli.c:791-880`; printer `755-788`.

No argument:

```text
serial <id> <functionMask> <mspBaud> <gpsBaud> <telemetryBaud> <peripheralBaud>\r\n
```

- Format literal `serial %d %d %ld %ld %ld %ld` at
  `src/main/fc/cli.c:757`; one line per available port.

Set form (derived from handler):

```text
serial <id> [<functionMask> | +<function> | -<function>] [mspBaud] [gpsBaud] [telemetryBaud] [peripheralBaud]
```

- Port ID must resolve via `serialFindPortConfiguration(val)`.
- Invalid port ID:

```text
### ERROR: Invalid port ID <val>\r\n
```

- Source: `src/main/fc/cli.c:809` (`"Invalid port ID %d"`).
- At least the port ID and function argument are required
  (`validArgumentCount < 2`):

```text
### ERROR: Parse error\r\n
```

- Source: `src/main/fc/cli.c:874-877`; helper `609`.
- Success: **no output**; the prompt follows
  (`src/main/fc/cli.c:881`).
- A baud value not present in the baud table silently stops further parsing
  (`src/main/fc/cli.c:842-845`).

### 4.13 `board_name`

**Absent in this version.** Evidence:

- `grep -rn 'board_name' src/main` -> exit 1, zero matches.
- No `CLI_COMMAND_DEF("board_name", ...)` exists in `cmdTable`
  (`src/main/fc/cli.c:4275-4400`).
- No success or error strings exist for this command.

### 4.14 `board_align`

**Absent in this version.** Evidence:

- `grep -rn 'board_align' src/main` -> exit 1, zero matches.
- No `CLI_COMMAND_DEF("board_align", ...)` exists in `cmdTable`.
- No success or error strings exist for this command.

Board orientation in this tree is a setting, not a CLI command; no
`board_name`/`board_align` setting name was found either.

### 4.15 `battery_profile`

Source: `src/main/fc/cli.c:3386-3399`; dump variant `3401-3411`.

- Index is 1-based: printed value is `getConfigBatteryProfile() + 1`.
- No argument:

```c
cliPrintLinef("battery_profile %d", getConfigBatteryProfile() + 1);
```

- Source: `src/main/fc/cli.c:3389-3391` (call at `3390`)
- Rendered: `battery_profile <n>\r\n`

- Valid argument: sets the profile and then calls itself with `""`, printing
  the same line.
  - `src/main/fc/cli.c:3393-3398`
- Out-of-range or non-numeric argument: **silent**, no output and no error
  (`src/main/fc/cli.c:3394-3398`).
- No error strings.

### 4.16 `flash`

**Absent as a bare command.** There is no `CLI_COMMAND_DEF("flash", ...)`.
Evidence: `grep -n 'CLI_COMMAND_DEF("flash"' src/main/fc/cli.c` -> exit 1.
The flash-related commands are `flash_erase`, `flash_info`, `flash_read`,
`flash_write` (all conditional, see table).

#### `flash_info` (`src/main/fc/cli.c:2570-2603`)

No flash:

```text
Flash not available\r\n
```

- Source: `src/main/fc/cli.c:2577`

Present:

```text
Flash sectors=%u, sectorSize=%u, pagesPerSector=%u, pageSize=%u, totalSize=%u\r\n
Paritions:\r\n
  %d: %s %u %u\r\n
FlashFS size=%u, usedSize=%u\r\n
```

- Source: `src/main/fc/cli.c:2581-2600`
- `Paritions:` is the exact misspelling in the source (`2587`).

#### `flash_erase` (`src/main/fc/cli.c:2605-2624`)

No flash:

```text
Flash not available\r\n
```

- Source: `src/main/fc/cli.c:2612`

Present:

```text
Erasing...\r\n
Done.\r\n
```

- Source: `src/main/fc/cli.c:2616`, `2623`

#### `flash_read` (`src/main/fc/cli.c:2644-2675`, `USE_FLASH_TOOLS`)

- Missing second argument: `### ERROR: Parse error\r\n`
  (`src/main/fc/cli.c:2650-2651`; helper `609`)
- Success:

```text
Reading %u bytes at %u:\r\n
<raw bytes>
\r\n
```

- Source: `src/main/fc/cli.c:2655`, then raw bytes via `cliWrite`
  (`2661-2663`), final CRLF `2673`.

#### `flash_write` (`src/main/fc/cli.c:2628-2642`, `USE_FLASH_TOOLS`)

- Missing message argument: `### ERROR: Parse error\r\n`
  (`src/main/fc/cli.c:2634-2636`)
- Success:

```text
Wrote %u bytes at %u.\r\n
```

- Source: `src/main/fc/cli.c:2640`

### 4.17 `boot`

**Absent.** There is no `CLI_COMMAND_DEF("boot", ...)`.
Evidence: `grep -n '"boot"\|cliBoot' src/main/fc/cli.c` finds only
`bootlog` at `src/main/fc/cli.c:4292`; `CLI_COMMAND_DEF("boot",` has no match.

`bootlog` exists only under `USE_BOOTLOG`:

- Table row: `CLI_COMMAND_DEF("bootlog", "show boot events", NULL, cliBootlog)`
  — `src/main/fc/cli.c:4292`
- No success/error strings for a `boot` command exist.
- A reboot can be requested indirectly by `exit`, `save`, `defaults`, or `dfu`,
  or the serial `reboot_character` path (`src/main/msp/msp_serial.c:430-433`).

### 4.18 `dfu`

Source: `src/main/fc/cli.c:3224-3232`.

```c
cliPrint("\r\nRestarting in DFU mode");
cliRebootEx(true);
```

- `\r\nRestarting in DFU mode` at `src/main/fc/cli.c:3228`
  (suppressed by `CLI_MINIMAL_VERBOSITY`).
- Then `\r\nRebooting` from `cliRebootEx` (`src/main/fc/cli.c:3210-3217`).
- Full normal output: `\r\nRestarting in DFU mode\r\nRebooting`
- No error strings.

### 4.19 `version`

Source: `src/main/fc/cli.c:3922-3937`.

```c
cliPrintLinef("# %s/%s %s %s / %s (%s)", FC_FIRMWARE_NAME, targetName,
              FC_VERSION_STRING, buildDate, buildTime, shortGitRevision);
cliPrintLinef("# GCC-%s", compilerVersion);
```

- First format at `src/main/fc/cli.c:3926-3934`
- Second format at `src/main/fc/cli.c:3934-3936`
- Rendered:

```text
# <firmware>/<target> <version> <buildDate> / <buildTime> (<git rev>)\r\n
# GCC-<compilerVersion>\r\n
```

- No error strings; arguments are ignored.
- `dump`/`diff` call the same function, so their first lines carry the same
  `# ` prefix.

### 4.20 `status`

Source: `src/main/fc/cli.c:3674-3890`.

Arguments are ignored (`UNUSED(cmdline)`). Success is a multi-line report.
Exact literal formats (line numbers are in `cli.c`):

| Literal | Line |
|---|---|
| `%s/%s %s %s / %s (%s)` (no `# ` prefix) | 3681 |
| `GCC-%s` | 3689 |
| `System Uptime: %d seconds` | 3692 |
| `Current Time: %s` | 3695 |
| `Voltage: %d.%02dV (%dS battery - %s)` | 3696 |
| `CPU Clock=%dMHz` | 3697 |
| `, %s=%s` (sensor suffix, appended to CPU line) | 3708 |
| `AT32 system clocks:` | 3715 |
| `STM32 system clocks:` | 3724 |
| `  SYSCLK = %d MHz` | 3726 (HAL) / 3733 (non-HAL) |
| `  HCLK   = %d MHz` | 3727 (HAL) / 3734 (non-HAL) |
| `  PCLK1  = %d MHz` | 3728 (HAL) / 3735 (non-HAL) |
| `  PCLK2  = %d MHz` | 3729 (HAL) / 3736 (non-HAL) |
| `  ABH    = %d MHz` / `  ABP1   = %d MHz` / `  ABP2   = %d MHz` (AT32) | 3720-3722 |
| `Sensor status: GYRO=%s, ACC=%s, MAG=%s, BARO=%s, RANGEFINDER=%s, OPFLOW=%s, GPS=%s` | 3741 |
| `Stack size: %d, Stack address: 0x%x, Heap available: %d` | 3776 |
| `I2C Errors: %d, config size: %d, max available config: %d` | 3778 |
| `ADC channel usage:` | 3782 |
| `  %8s :` | 3784 |
| ` configured = ` | 3786 |
| `none` | 3788 |
| `ADC %d` | 3791 (configured) / 3799 (allocated) |
| `, used = ` | 3794 |
| `System load: %d` | 3804 |
| `, cycle time: %d, PID rate: %d, RX rate: %d, System rate: %d` | 3809 |
| `Arming disabled flags:` | 3811 |
| `Arming disabled flags: 0x%lx` (minimal build) | 3827 |
| `Invalid setting: %s` (error line) | 3823 |
| `OSD: ` | 3831 |
| `%s [%u x %u]` | 3835 |
| `not enabled` | 3837 |
| `not used` | 3840 |
| `VTX: ` | 3844 |
| `band: %c, chan: %s, power: %c` | 3849 |
| ` (%d mW)` | 3852 |
| `, freq: %d MHz` | 3856 |
| `not detected` | 3860 |
| `no VTX control` | 3864 |
| `GPS: ` | 3870 |
| `HW Version: %s Proto: %d.%02d Baud: %d` | 3871 |
| `  GNSS Capabilities:` | 3874 |
| `    GNSS Provider active/default` | 3875 |
| `    GPS 1/1` | 3876 |
| `    Galileo %d/%d` | 3878 |
| `    BeiDou %d/%d` | 3880 |
| `    Glonass %d/%d` | 3882 |
| `    Max concurrent: %d` | 3883 |
| `PWM output init error: %s` | 3888 |

- Section presence is compile-time and hardware-dependent (ESC, SD card, I2C,
  ADC, OSD, VTX, GPS, PWM error).
- `System load:` / `Arming disabled flags:` are printed with `cliPrint` (no
  newline) and completed by a following `cliPrintLinef` / `cliPrintLinefeed`.
- The only error line in `status` is `### ERROR: Invalid setting: %s\r\n`
  (`src/main/fc/cli.c:3823-3824`), printed when
  `ARMING_DISABLED_INVALID_SETTING` is set and validation fails.
- The `OSD:`, `VTX:` and minimal-vs-normal `Arming disabled flags:` blocks are
  inside `#if !defined(CLI_MINIMAL_VERBOSITY)` (`src/main/fc/cli.c:3810-3867`).

### 4.21 `help`

Source: `src/main/fc/cli.c:4402-4418`.

`cmdline` is unused. Output is the whole table in definition order:

```c
cliPrint(cmdTable[i].name);
if (cmdTable[i].description) cliPrintf(" - %s", cmdTable[i].description);
if (cmdTable[i].args) cliPrintf("\r\n\t%s", cmdTable[i].args);
cliPrintLinefeed();
```

- Source: `src/main/fc/cli.c:4407-4416`
- Rendered per row:
  - with description and args:
    `<name> - <description>\r\n\t<args>\r\n`
  - with description, no args: `<name> - <description>\r\n`
  - no description (`NULL`) and no args: `<name>\r\n`
    (rows: `exit`, `help`, `eleres_bind`)
  - no description (`NULL`) but args: `<name>\r\n\t<args>\r\n`
    (rows: `play_sound`, `flash_read`, `flash_write`)
  - `assert` has an empty description string, which is non-NULL, so it prints
    `<name> - \r\n` (trailing `" - "`).
- `SKIP_CLI_COMMAND_HELP` removes description and args from both the struct
  and the macro, leaving `name` only (`src/main/fc/cli.c:4249-4270`,
  `4407-4415`).
- No error strings; `help <anything>` prints the same list.

### 4.22 Unknown command

```c
cliPrintError("Unknown command, try 'help'");
```

- Source: `src/main/fc/cli.c:4503`
- Rendered: `### ERROR: Unknown command, try 'help'`
- No newline is emitted by the error call. The following `cliPrompt()`
  supplies `\r\n# `, so on the wire it appears as
  `### ERROR: Unknown command, try 'help'\r\n# `.

### 4.23 Malformed arguments (shared strings)

| Situation | Exact text (literal or format string) | Source |
|---|---|---|
| Generic parse failure | `### ERROR: Parse error\r\n` | `cli.c:609` |
| Numeric index/range failure | `### ERROR: %s must be between %d and %d\r\n` (e.g. `index must be between 0 and 39`, `channel must be between 0 and 3`) | `cli.c:614` |
| Unknown setting/feature name | `### ERROR: Invalid name\r\n` | `cli.c:2943`, `3552`, `3658` |
| Setting value rejected | `### ERROR: Invalid value. ` + range text + CRLF | `cli.c:3650-3652` |
| Lookup value out of range while printing | `### ERROR: VALUE %d OUT OF RANGE FOR %s\r\n` | `cli.c:448` |
| Invalid serial port | `### ERROR: Invalid port ID %d\r\n` | `cli.c:809` |
| Feature not compiled | `### ERROR: unavailable\r\n` | `cli.c:2952` |
| Batch failures before save | `### ERROR: ERRORS WERE DETECTED - PLEASE REVIEW BEFORE CONTINUING\r\n` then `### ERROR: PLEASE FIX ERRORS THEN 'SAVE'\r\n` | `cli.c:3447-3454` |

Notes:

- `cliShowParseError()` calls `cliPrintErrorLinef("Parse error")`
  (`src/main/fc/cli.c:607-610`).
- `cliShowArgumentRangeError()` calls
  `cliPrintErrorLinef("%s must be between %d and %d", name, min, max)`
  (`src/main/fc/cli.c:612-615`).
- The `get` / `set` invalid-name path is case-sensitive for `get` and
  case-insensitive exact-match for `set`.
- `set` with no `=` delegates to `get`; it is not a malformed-argument error.

---

## 5. Cannot verify

The following cannot be established from this source tree alone:

1. **Runtime output capture.** Every quoted string above is a source literal or
   format string. No UART transcript from a running iNav 7.1.0-RC1 board was read, so
   actual byte output (including prompt timing, echo ordering, and CRLF
   placement around reboot) is reconstructed from code, not observed.
2. **Which conditional commands exist in a given binary.** `cmdTable` rows are
   guarded by `USE_*` / `BEEPER` / platform macros. Which of `assert`, `batch`,
   `beeper`, `bind_rx`, `bootlog`, `color`, `mode_color`, `eleres_bind`,
   `blackbox`, `flash_*`, `fwapproach`, `gpspassthrough`, `led`, `ledpinpwm`,
   `msc`, `safehome`, `serialpassthrough`, `logic`, `gvar`, `pid`,
   `osd_custom_elements`, `sd_info`, `temp_sensor`, `wp`, `osd_layout` are
   present depends on the build flags, which were not determined.
3. **Exact `dump` / `diff` transcript.** Only the fixed headers, line formats,
   and filtering rule were verified. The actual set lines depend on the
   settings table and on the target's stored configuration.
4. **Exact `status` transcript.** Dynamic values (`FC_FIRMWARE_NAME`,
   `targetName`, `FC_VERSION_STRING`, `buildDate`, `buildTime`, git revision,
   compiler version), sensor detection, ESC/SD/I2C/ADC/OSD/VTX/GPS sections
   are runtime- and build-dependent. Only the literal format strings are
   verified.
5. **Line-length edge behaviour.** The 64-byte buffer and the index-64 NUL
   write on Enter are source facts, but the resulting overflow was not executed
   or observed. No documented maximum line length exists beyond the array size.
6. **`board_name`, `board_align`, `boot`, `flash`, `mixer`.** These command
   names are absent in this tree. No success/error strings can be quoted
   because no such handlers exist. The grep evidence is:
   - `grep -rn 'board_name' src/main` -> 0 matches, exit 1
   - `grep -rn 'board_align' src/main` -> 0 matches, exit 1
   - `grep -n '"boot"\|cliBoot' src/main/fc/cli.c` -> only `bootlog` (4292)
   - `grep -n 'CLI_COMMAND_DEF("flash"' src/main/fc/cli.c` -> 0 matches,
     exit 1
   - `grep -n 'CLI_COMMAND_DEF("mixer"' src/main/fc/cli.c` -> 0 matches,
     exit 1
7. **Aliases.** No alias mechanism or alias table exists in `cli.c` or
   `cli.h`; `grep -rn 'alias' src/main/fc/cli.c src/main/fc/cli.h` returned no
   matches. Therefore no alias output can be verified because aliases do not
   exist.
8. **`cliSetPrompt()`.** No such function exists. The prompt is the fixed
   `\r\n# ` in `cliPrompt()` (`src/main/fc/cli.c:601-605`).
9. **Source path named by the task.** `src/main/cli/` does not exist in this
   checkout; all evidence uses `src/main/fc/cli.c`. If the intended source was
   a different iNav revision, these facts may not apply.
10. **Timing of the `#` entry guard.** The 100 ms guard is read from
    `msp_serial.c:437-441`; no measurement of entry latency was made.
