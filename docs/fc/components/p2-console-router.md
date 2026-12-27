# P2 — Console Router

Status: implemented; HIL verified
Layer: L2
Milestone: V0 (P2a), V2 (P2b)
Depends on: H2, P1; P2b also depends on C1 and (for `save`) C2

> Appendix A is a **V1 snapshot**, not the current command matrix. Several
> rows marked "stub" have since been implemented (`safehome`, `serial`, `smix`,
> `servo`, `calib`, and others). Use the command table in
> `main/cli/console.c` and the current tests as the authority.

This document is self-contained. A generation session must be able to implement
a segment from this file alone.

## 1. Purpose

Share one physical console between the iNav-compatible text CLI and MSP, without
duplicating buffers or dropping MSP frames.

The console has two jobs:

1. Keep the existing `$M` (MSP v1) and `$X` (MSP v2) routing unchanged.
2. Provide an iNav 8.0.0-compatible CLI surface on the same byte stream.

The CLI contract in this document is derived from the local iNav 8.0.0 source
(`src/main/fc/cli.c`) as recorded in
`docs/fc/evidence/P2/inav-cli-facts.md`. Every output literal below is taken
from that facts file; the iNav source line is cited in Appendix A. Values marked
as build inputs (`P2_FW_NAME`, version, date, revision, compiler) are project
identity, not iNav CLI literals.

## 2. Responsibilities

- Read bytes from `halConsoleRead` in `consoleProcess`.
- Detect MSP `$M` / `$X` streams and forward them to the existing MSP parser.
- Detect the iNav CLI entry byte `#` and the 100 ms entry guard.
- Run the iNav line editor when CLI mode is active.
- Dispatch a line through the registered command table.
- Format iNav-compatible replies through `consoleWrite`.
- Keep prompt state and CLI mode explicit and testable.
- Use C1 parameter accessors for parameter commands; never duplicate parameter
  storage in P2.

Non-responsibilities:

- MSP framing, CRC, and command semantics (P1).
- Parameter storage and lookup (C1).
- Persistence (C2).
- Hardware reset (platform/H3; open question).

## 3. Interface

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| CLI line buffer | bytes | 0 | 64 | 1 byte | 64-byte array; at most 63 data bytes + NUL. The 64th and later printable bytes are ignored silently (deliberate safe deviation from iNav's index-64 NUL write at `cli.c:4492`) |
| Line buffer data bytes | bytes | 0 | 63 | 1 byte | Appended only while `s_lineLen < 63`; at 63 the byte is ignored silently; the 64th byte of `s_line` is always NUL |
| Accepted input byte | `uint8`, code | 32 | 126 | 1 | Bytes outside `32..126` are ignored, except `0x04` (Ctrl-D), `0x0C` (Ctrl-L), and `0x7F` (backspace) which have dedicated actions; `0x08` is ignored |
| `consoleWrite` `len` | `int`, bytes | 0 | `INT_MAX` | 1 byte | `len <= 0` writes nothing and returns 0 |
| Command table | entries | 0 | 72 | 1 entry | 72-entry capacity, 65 registered. `consoleRegisterCommand` returns false when full; no overwrite |
| Command table entries used | entries | 0 | 65 | 1 entry | 43 permanent stubs plus 22 real handlers, of which 6 are the deferred names P2a stubs and P2b completes; total 65 |
| CLI entry guard | ms | 100 | 100 | 1 ms | compare with unsigned subtraction; wraparound safe |
| Prompt | bytes | 4 | 4 | 1 byte | fixed literal `\r\n# ` (`cli.c:601-605`); written directly, not buffered |
| `get` / `set` name | bytes | 1 | 63 | 1 byte | names longer than 63 bytes cannot be entered |
| `consoleProcess` read | bytes | 1 | 32 | 1 byte | fixed 32-byte stack read, as today |
| MSP reply buffer | bytes | 0 | 512 | 1 byte | existing `MSP_PORT_OUTBUF_SIZE` (P1-owned); P2 adds no buffer, and `mspFcHandle` rejects a reply larger than the buffer |

### 3.2 Existing public functions (kept)

`main/cli/console.h`:

```c
typedef bool (*consoleCmdFn)(int argc, char **argv);

bool consoleInit(void);
void consoleProcess(void);              /* called from the 100 Hz serial task */
int  consoleWrite(const uint8_t *buf, int len);
bool consoleRegisterCommand(const char *name, consoleCmdFn fn,
                            const char *help);
```

The four functions above are normative and must not be renamed or repurposed.

`consoleWrite` returns the number of bytes written. `len <= 0` writes nothing
and returns 0. A short write is counted, not retried.

`consoleRegisterCommand` rejects `NULL` names/functions, duplicate names, and a
full table. Registration happens once during `consoleInit` and is not used at
run time by feature code.

### 3.3 CLI additions (only what the CLI needs)

```c
typedef enum {
    CONSOLE_MODE_IDLE = 0,      /* text bytes are not CLI commands */
    CONSOLE_MODE_CLI_PENDING,   /* '#' seen; waiting for 100 ms of quiet */
    CONSOLE_MODE_CLI,           /* line editor active; MSP disabled */
    CONSOLE_MODE_MSP            /* receiving one MSP frame */
} consoleMode_t;

consoleMode_t consoleMode(void);
bool consolePromptPending(void);
```

- `consoleMode()` returns the current routing state. It exists so host tests can
  assert entry, MSP routing, and exit without reading private statics.
- `consolePromptPending()` returns the prompt state. The prompt is pending after
  CLI entry and after every command response; `consoleProcess` emits exactly one
  prompt (`\r\n# `) at the end of the call that produced it, or at the start of
  the next call if the byte loop ended first.
- Prompt state is not a second output buffer. It is a boolean; the prompt bytes
  are written directly.

### 3.4 Command help strings

`consoleRegisterCommand` keeps its three arguments. The `help` argument is the
exact text that `help` appends after the command name:

- If iNav has a description: `" - "` + description.
- If iNav also has arguments: append `"\r\n\t"` + the table's argument string.
- If iNav has no description but has arguments: `"\r\n\t"` + the argument
  string.
- If iNav has no description and no arguments: `""`.
- `assert` has an empty description string in iNav, which is non-NULL; its help
  suffix is `" - "`.

`help` prints, for each table row in registration order:

```text
<name><help suffix>\r\n
```

Appendix B lists the exact suffix for all 65 commands of the full build; a few
entries are compiled out under `CONSOLE_NO_SENSOR_TASKS`. `MAX_COMMANDS` (72) is a
hard limit, not a hint: `consoleRegisterCommand()` returns false when the table is
full and `consoleInit()` then fails. This matches the iNav `help` format at
`cli.c:4402-4418`.

### 3.5 C1 parameter backend (P2b only)

P2b must use exactly these C1 entry points and no other parameter store:

| Call | Required semantics | Used by |
|---|---|---|
| `paramCount()` | number of parameters in the table | `get` with no name, `set` with no `=`, `dump`, `diff` |
| `paramAt(index)` | descriptor for index `0..paramCount()-1`: name, current value, default value, type, min/max | `get` all, `set` all, `dump`, `diff` |
| `paramGet(name, out)` | read one parameter by exact name, case-insensitive; false if unknown | `set` name validation |
| `paramSet(name, text)` | set one parameter from text, exact name case-insensitive; false on unknown, invalid text, or out-of-range | `set <name>=<value>` |
| `paramDefaults()` | reset every parameter to its default; does not reboot | `defaults` |
| `paramVersion()` | monotonic change counter, bumped by `paramSet` and `paramDefaults`; `save` records the version it persisted | `save` |

The C1 types and exact prototypes are owned by C1. P2 is normative only about
the six names and the semantics above. P2 must not keep a parallel parameter
table or a parallel defaults table.

If C1 is not present, P2b must not be generated. P2a must compile with no C1
header.

## 4. Behaviour

### 4.1 One-console arbitration

The console has four states. Exactly one applies at a time.

```text
IDLE --'$'--> MSP --complete frame--> IDLE
IDLE --'#'--> CLI_PENDING --100 ms quiet--> CLI
CLI --exit/Ctrl-D--> IDLE
```

Rules:

- While in `CONSOLE_MODE_MSP`, every byte goes to `mspProcessByte` until the
  parser reports a complete frame (`MSP_STATE_COMMAND_RECEIVED`) or returns to
  idle. This is the existing behaviour in `main/cli/console.c` and must remain.
  A completed frame is handled by `mspFcHandle` and encoded as today.
- A `$` byte in `IDLE` starts `CONSOLE_MODE_MSP`; it is not passed to the line
  editor.
- A `#` byte in `IDLE` sets `CLI_PENDING` and records `s_lastByteMs`.
- Every received byte updates `s_lastByteMs`. `CLI_PENDING` is serviced only
  when `(uint32_t)(platformMillis() - s_lastByteMs) >= 100`; this mirrors iNav's
  100 ms guard (`msp_serial.c:437-441`). iNav does not clear `pendingRequest` on
  other bytes; P2 does not clear it either. If MSP traffic starts inside the
  window, the pending entry remains and is serviced after the quiet period. The
  pending flag is independent of `CONSOLE_MODE_MSP`; after a frame completes,
  `consoleProcess` re-checks pending and enters CLI when the guard has expired.
- Once `CONSOLE_MODE_CLI` is entered, MSP routing is disabled until `exit` or
  Ctrl-D. `$` is an ordinary printable byte inside the line editor. This mirrors
  iNav disabling the MSP port on CLI entry (`msp_serial.c:448-453`).
- `CONSOLE_MODE_CLI_PENDING` accepts no line editing; bytes other than `$`/`#`
  are discarded. This avoids accidental text commands before the CLI exists.
- `consoleProcess` drains at most 32 bytes per call. It never blocks and never
  waits for the 100 ms guard; it only checks `platformMillis()`. It checks the
  pending guard before the `halConsoleRead` early return, so a call that reads
  zero bytes can still enter CLI when the guard has expired.

### 4.2 CLI entry

On entry (`CLI_PENDING` + 100 ms quiet):

1. Set mode `CONSOLE_MODE_CLI`.
2. Clear the line buffer and prompt-pending flag.
3. Write exactly:

```text
\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n
```

4. Set prompt pending. The current `consoleProcess` call writes, after the byte
   loop:

```text
\r\n# 
```

The banner literal is `cli.c:4541`; the prompt literal is `cli.c:601-605`.
The normal (non-`CLI_MINIMAL_VERBOSITY`) form is required. P2 does not implement
the minimal-banner variant.

### 4.3 Line editor

State: `static char s_line[64]; static uint8_t s_lineLen;`

Byte handling in `CONSOLE_MODE_CLI`:

- `\r` or `\n`: execute the line only if `s_lineLen > 0`; an empty Enter produces
  no output and no prompt. On execution:
  1. Write `\r\n` (iNav echoes the line terminator).
  2. Strip the first `#` and everything after it (comment).
  3. Strip trailing spaces.
  4. If `s_lineLen > 0`, NUL-terminate and dispatch; if it became zero after
     stripping, do not dispatch. Reset `s_lineLen`.
  5. Set prompt pending unless the command was `exit`. iNav still prompts after
     a comment-only or spaces-only line.
- Backspace `0x7F` only: if `s_lineLen > 0`, decrement, NUL-terminate, and write
  `\010 \010` (backspace, space, backspace). `0x08` is not special and is
  ignored because it is outside `32..126`.
- `0x04` (Ctrl-D) with an empty buffer: execute `exit`. With a non-empty buffer
  it is ignored.
- `0x0C` (Ctrl-L): write `\033[2J\033[1;1H`, then set prompt pending. Do not
  clear the line buffer.
- `\t` or `?`: complete the command name against the registered table. If one
  command matches, replace the line with the name + one space. If several match,
  write `\r\n\033[K`, then each candidate name followed by `\t`, then set prompt
  pending and redraw the typed prefix. If none match, leave the line unchanged.
- Printable `32..126`: if the buffer is empty and the byte is a space, ignore
  it. Otherwise append if `s_lineLen < 63`; if `s_lineLen == 63`, ignore the byte
  silently. Echo every appended byte with `consoleWrite`.
- All other bytes: ignore.

The line buffer size and the 63-byte limit are P2's safe version of iNav's
64-byte array. The overflow test asserts that no `error: line too long` string
exists.

### 4.4 Command dispatch

- Names are matched case-insensitively against the full registered name. The
  line must contain the full name followed by NUL, space, or tab. There are no
  aliases and no prefix abbreviations.
- The argument string starts after the first space or tab. It may be empty.
- `argc`/`argv` splitting uses spaces and tabs; `argv[0]` is the command name.
  `set a=b` reaches the handler as `argv[1] == "a=b"`.
- A recognized command runs its handler. A handler returns `false` to indicate
  it already emitted an error; the dispatcher still sets prompt pending.
- An unrecognized name writes exactly `### ERROR: Unknown command, try 'help'`
  and then sets prompt pending. The error string itself has no newline; the
  prompt's leading `\r\n` terminates the line (`cli.c:4503`).

### 4.5 Exit

`exit` and Ctrl-D produce exactly:

```text
\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting
```

Then:

- Clear CLI mode and line buffer.
- Set prompt pending false.
- Return to `IDLE`; MSP routing is enabled again.
- Do not print another prompt.
- Hardware reset is platform-owned. This repository has no reboot API; P2 must
  not invent one. It records that a reset was requested and leaves the console
  in `IDLE` (open question 1).

The first line is `cli.c:3257`; the `Rebooting` line is `cli.c:3212`. The reboot
text is emitted even though the actual reset is deferred.

### 4.6 MSP routing unchanged

- `$M` (v1) and `$X` (v2) go through the existing `mspProcessByte` /
  `mspGetPacket` / `mspFcHandle` path.
- The existing v1 `encodeV1` and v2 `mspEncodePacket` reply paths are kept.
- A failed `consoleWrite` increments `consoleErrorCount` and drops the reply.
- MSP parse errors increment the error count, abandon the frame, and return to
  the previous text/idle state. They never print CLI text.
- In CLI mode MSP is not parsed, matching iNav disabling the MSP port.

### 4.7 V1 scope decision

Real commands required by the iNav Configurator CLI tab:

```text
help version status get set dump diff defaults save exit
```

Split by dependency:

| Class | Commands | Implementation |
|---|---|---|
| Implemented now (P2a, no C1) | `help`, `version`, `status`, `exit` | real |
| Deferred to C1 (P2b) | `get`, `set`, `dump`, `diff`, `defaults`, `save` | real after C1 |
| Stub (P2a) | every other actual iNav command in Appendix A | always `### ERROR: unavailable\r\n` |

Stub policy:

- A stub is registered in the command table so `help` lists it and so the name
  is recognized.
- A stub ignores all arguments.
- A stub never emits a success line.
- A stub emits exactly `### ERROR: unavailable\r\n` (`cli.c:2952`), then the
  normal prompt.
- This is the only accepted "no data model" response. It is an iNav error
  literal, not an invented success.

In P2a the six deferred names (`get`, `set`, `dump`, `diff`, `defaults`,
`save`) are registered with the same stub handler so the table and `help` are
stable from the first segment. P2b replaces those six handlers with the real
implementations. Until P2b they return `### ERROR: unavailable\r\n`.

Commands not present in iNav 8.0.0 (`board_name`, `board_align`, `boot`, `flash`,
`mixer`) are **not registered**. Typing one produces the unknown-command error.
They must not be invented.

### 4.8 Streaming `dump` and `diff`

`dump` and `diff` must not block `consoleProcess` for a whole parameter table.
P2b keeps:

```c
static bool s_dumpActive;
static bool s_dumpIsDiff;
static bool s_dumpShowDefaults;
static unsigned s_dumpIndex;
```

The command handler validates the scope and sets these fields; it does not print
the whole transcript. At the end of each `consoleProcess` call, while
`s_dumpActive`, emit at most four lines:

1. Version header + version lines once (`# version`, `# <fw>/...`, `# GCC-...`).
2. `# master`.
3. Parameter lines from `s_dumpIndex` (skip equal defaults in diff mode;
   prepend `#set` for `showdefaults`).
4. `# save configuration` + `save`, then clear `s_dumpActive` and set prompt
   pending.

The dispatcher must not set prompt pending while `s_dumpActive`. This keeps the
per-call budget and preserves iNav ordering.

## 5. Exact output and errors

### 5.1 `help`

For each command in registration order, output:

```text
<name><help suffix>\r\n
```

Where the help suffix is defined in §3.4. Examples:

```text
help\r\n
version - show version\r\n
status - show status\r\n
exit\r\n
get - get variable value\r\n\t[name]\r\n
set - change setting\r\n\t[<name>=<value>]\r\n
```

No header, no blank line between rows, no trailing blank line. The last row is
followed by the prompt.

### 5.2 `version` and `status`

Build macros (overridable by the test build):

```c
#define P2_FW_NAME     "INAV"
#define P2_FW_VERSION  "0.1.0"
#define P2_BUILD_DATE  "2026-01-01"
#define P2_BUILD_TIME  "00:00:00"
#define P2_GIT_REV     "test"
#define P2_COMPILER    "test"
#define P2_TARGET_NAME TARGET_NAME
```

`version` writes exactly:

```text
# INAV/<P2_TARGET_NAME> 0.1.0 <P2_BUILD_DATE> / <P2_BUILD_TIME> (<P2_GIT_REV>)\r\n
# GCC-<P2_COMPILER>\r\n
```

Format sources: `cli.c:3926-3936`.

`status` writes the deterministic V1 subset, with exactly these lines:

```text
INAV/<P2_TARGET_NAME> 0.1.0 <P2_BUILD_DATE> / <P2_BUILD_TIME> (<P2_GIT_REV>)\r\n
GCC-<P2_COMPILER>\r\n
System Uptime: <platformMillis()/1000> seconds\r\n
System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, System rate: 0\r\n
Arming disabled flags:\r\n
```

- The first line has no `#` prefix; `version` does (`cli.c:3681` vs `3926`).
- `System Uptime`, `System load`, `Arming disabled flags` literals are at
  `cli.c:3692`, `3804`, `3809`, `3811`.
- Sensor/ADC/OSD/VTX/GPS/ESC sections are omitted until their providers exist.
  This is the only status shape P2a tests.
- No `console errors` line. The old line is removed (see §11).

### 5.3 `get`

Iterate all parameters with `paramCount`/`paramAt`. For every parameter whose
name contains the argument (case-sensitive substring, as iNav
`settingNameContains` does):

```text
<name> = <value>\r\n
<range line>\r\n
\r\n
```

Range lines:

- numeric: `Allowed range: <min> - <max>\r\n`
- string: `Max. length: <n>\r\n`
- lookup: `Allowed values: <v1>, <v2>, ...\r\n`

Literals: `"%s = "` at `cli.c:3531`; range lines at `546`, `549`, `554-560`;
extra newline at `3541`. A leading-space craft `name` value is quoted with
`"%s"` (`cli.c:3532-3535`).

- `get` with no argument prints every parameter, because every name contains
  the empty string (`cli.c:351-352`).
- No match: `### ERROR: Invalid name\r\n` (`cli.c:3552`).

### 5.4 `set`

No argument, or `*`:

```text
Current settings:\r\n
<name> = <value>\r\n
...
```

`*` also appends the numeric min/max to each value (`cli.c:3568-3574`).

`<name>=<value>` success:

```text
<name> set to <value>
```

No newline from the handler; the prompt supplies `\r\n# `
(`cli.c:3647-3648`).

Errors:

- unknown name: `### ERROR: Invalid name\r\n` (`cli.c:3658`)
- invalid/out-of-range value:
  `### ERROR: Invalid value. ` + range line + `\r\n`
  (`cli.c:3649-3652`); the range line is `Allowed range: <min> - <max>\r\n`
  or `Allowed values: ...\r\n`
- `set <substring>` with no `=` behaves exactly like `get <substring>`
  (`cli.c:3659-3662`).

### 5.5 `dump` and `diff` (P2b)

V1 supports the `master` scope only. `master` is the default. `showdefaults`
adds commented default lines.

Exact `dump` skeleton:

```text
\r\n# version\r\n
# INAV/<P2_TARGET_NAME> 0.1.0 <P2_BUILD_DATE> / <P2_BUILD_TIME> (<P2_GIT_REV>)\r\n
# GCC-<P2_COMPILER>\r\n
\r\n# master\r\n
set <name> = <value>\r\n
...
\r\n# save configuration\r\n
save\r\n
```

`diff` uses the same skeleton but omits every `set` line whose value equals its
default. `showdefaults` inserts `#set <name> = <default>\r\n` before a changed
`set` line.

Header literals: `version` at `cli.c:4038`, `master` at `cli.c:4146`,
`save configuration\r\nsave` at `cli.c:4195`. `set` line format is
`cli.c:508-519`.

Unsupported scope tokens (`profile`, `battery_profile`, `mixer_profile`, `all`,
`rates`) return exactly:

```text
### ERROR: unavailable\r\n
```

No partial dump is emitted for an unsupported scope.

### 5.6 `defaults`

```text
Resetting to defaults\r\nRebooting
```

`defaults noreboot`:

```text
Resetting to defaults
```

`noreboot` stays in CLI and then prints the prompt; normal `defaults` ends in
`IDLE` with no prompt. Literals: `cli.c:3506`, `cli.c:3212`; `noreboot` check
at `cli.c:3516`.

### 5.7 `save`

```text
Saving\r\nRebooting
```

Literals: `cli.c:3494`, `cli.c:3212`. `save` ends in `IDLE` with no prompt.
Persistence is C2. P2 must not fake it: P2b is generated only when the C2
persist call exists, and the bytes above are emitted only after that call
succeeds. If the persist call fails, return false without printing a success
line; the prompt follows because the CLI remains active.

Batch warnings are unreachable because `batch` is a stub:
`### ERROR: ERRORS WERE DETECTED - PLEASE REVIEW BEFORE CONTINUING\r\n` and
`### ERROR: PLEASE FIX ERRORS THEN 'SAVE'\r\n` (`cli.c:3447-3454`).

### 5.8 Stubs

Every stub emits exactly:

```text
### ERROR: unavailable\r\n
```

Then the prompt. No argument parsing, no success text.

### 5.9 Unknown, malformed, and shared errors

| Situation | Exact bytes before prompt | Source |
|---|---|---|
| Unknown command | `### ERROR: Unknown command, try 'help'` (no newline) | `cli.c:4503` |
| Generic parse failure | `### ERROR: Parse error\r\n` | `cli.c:609` |
| Unknown setting/feature name | `### ERROR: Invalid name\r\n` | `cli.c:2943`, `3552`, `3658` |
| Rejected value | `### ERROR: Invalid value. ` + range + `\r\n` | `cli.c:3650-3652` |
| Stub / no model | `### ERROR: unavailable\r\n` | `cli.c:2952` |
| Invalid serial port | `### ERROR: Invalid port ID %d\r\n` | `cli.c:809` |
| Lookup value out of range | `### ERROR: VALUE %d OUT OF RANGE FOR %s\r\n` | `cli.c:448` |
| Index range (aux) | `### ERROR: index must be between 0 and 39\r\n` | `cli.c:614`, `750` |
| Index range (mmix) | `### ERROR: index must be between 0 and <MAX_SUPPORTED_MOTORS-1>\r\n` | `cli.c:614`, `1140` |
| Channel range | `### ERROR: channel must be between 0 and 3\r\n` | `cli.c:614` |

Prompt rule:

- Every response that remains in CLI is followed by `\r\n# `. `exit`, normal
  `defaults`, and normal `save` end in `IDLE` (reboot paths) and have no prompt.
  `defaults noreboot` stays in CLI and does get a prompt.
- An error line already ends in `\r\n`; the prompt therefore appears after a
  blank line. Example unknown-command wire bytes:
  `### ERROR: Unknown command, try 'help'\r\n# `.
- Example error-line wire bytes:
  `### ERROR: Invalid name\r\n\r\n# `.

### 5.10 `aux`

Input grammar is unchanged (slot index plus five numeric arguments, or the
operator form):

```text
aux <index 0..11> <permanentId> <auxChannel 0..11> <start> <end>
aux operator [OR|AND]
```

The listing prints one line per slot, all 12 slots, then the operator line:

```text
aux <slot> <permanentId> <auxChannel> <rangeStartUs> <rangeEndUs> <state>
aux operator OR|AND
```

- `<state>` is `active` when that slot's aux channel currently lies inside its
  range and `idle` otherwise. The test is iNav's `isRangeActive`: the low end is
  inclusive and the high end is exclusive (`startUs <= value < endUs`). A slot
  with no box assigned or an unusable range is always `idle`.
- `<slot>` and `<auxChannel>` are 0-based, `<permanentId>` is the box permanent
  id (255 = none), and the range endpoints are printed in microseconds as
  `900 + step * 25`.
- The printed line is **read-only**. The trailing state token makes it seven
  words wide, so it is not a valid `aux` command and must not be pasted back
  into the CLI. To change a slot, type the five-argument input grammar above.

## 6. Resource budget

| Item | Value | Notes |
|---|---|---|
| Line buffer | 64 B | `char s_line[64]`, max 63 data bytes + NUL |
| Prompt state | 1 B | boolean |
| Mode state | 1 B | `consoleMode_t` |
| Line length | 1 B | `uint8_t s_lineLen` |
| Last-byte timestamp | 4 B | `uint32_t s_lastByteMs` |
| Command table | 72 entries max, 65 used | 3 pointers per entry = 12 B on 32-bit, 864 B total |
| MSP state | existing | no new buffers |
| Process stack read | 32 B | unchanged |
| Dynamic allocation | 0 | forbidden |
| Latency per byte | < 100 us | dispatch is O(65) pointer/string compare |
| Latency per `consoleProcess` | < 1 ms | at most 32 bytes; no blocking |
| `dump`/`diff` | streaming | emit at most 4 parameter lines per `consoleProcess` call; no unbounded loop |

Help strings are `const` and live in flash, not RAM.

## 7. Tests

All tests are host tests with a fake `halConsole` and a fake clock. `P` below
means the exact prompt bytes `\r\n# `.

Command tests assert the full wire, not just the reply. The full wire is:

```text
echoed input + "\r\n" + response shown in the table
```

`echoed input` is what the line editor echoes for the printable bytes; T4 shows
the editor case explicitly. The tables below show the response only. The prompt
is included unless the row says no prompt. This convention is what makes every
row byte-exact.

### 7.1 Entry and editor

| ID | Input / action | Expected bytes / state |
|---|---|---|
| T1 | send `#`, `consoleProcess`, advance 99 ms, `consoleProcess` | no output; mode `CLI_PENDING` |
| T2 | after T1, advance 1 ms, `consoleProcess` | `\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\nP`; mode `CLI` |
| T3 | in CLI, send `\r\n` (empty line) | no output; no prompt |
| T4 | send `helx` + `0x7F` + `p` + `\r\n` | `helx\010 \010p\r\n` + `help` output + `P`; mode `CLI` |
| T5 | send `0x04` with empty line | `\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting`; mode `IDLE`; no prompt |
| T6 | send `0x0C` | `\033[2J\033[1;1H` + `P`; mode `CLI`; buffer unchanged |
| T7 | send `he\t` | `he` + `lp ` (completion); buffer `help ` |
| T8 | send `zzz\t` | no output; buffer unchanged (iNav prints nothing when no completion matches) |

### 7.2 Implemented commands (P2a)

| Command | Input | Exact expected bytes |
|---|---|---|
| `help` | `help\r\n` | golden `p2_help.txt` + `P`; golden is the concatenation of all Appendix A names and Appendix B suffixes |
| `version` | `version\r\n` | `# INAV/TEST 0.1.0 2026-01-01 / 00:00:00 (test)\r\n# GCC-test\r\n` + `P` |
| `status` | `status\r\n` | `INAV/TEST 0.1.0 2026-01-01 / 00:00:00 (test)\r\nGCC-test\r\nSystem Uptime: 0 seconds\r\nSystem load: 0, cycle time: 0, PID rate: 0, RX rate: 0, System rate: 0\r\nArming disabled flags:\r\n` + `P` |
| `exit` | `exit\r\n` | `\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting`; mode `IDLE`; no prompt |

The test build defines `P2_TARGET_NAME "TEST"`, `P2_BUILD_*`, and the fake clock
returns 0 for the status test.

### 7.3 Parameter commands (P2b)

Use a fake C1 table with exactly three parameters:

```text
foo   uint16  current 1   default 1   range 0..100
bar   uint16  current 2   default 0   range 0..100
name  string  current TEST default "" max 16
```

| Command | Input | Exact expected bytes |
|---|---|---|
| `get` | `get foo\r\n` | `foo = 1\r\nAllowed range: 0 - 100\r\n\r\nP` |
| `get` | `get name\r\n` | `name = TEST\r\nMax. length: 16\r\n\r\nP` |
| `get` | `get\r\n` | `foo = 1\r\nAllowed range: 0 - 100\r\n\r\nbar = 2\r\nAllowed range: 0 - 100\r\n\r\nname = TEST\r\nMax. length: 16\r\n\r\n` + `P` |
| `get` | `get nope\r\n` | `### ERROR: Invalid name\r\nP` |
| `set` | `set foo=42\r\n` | `foo set to 42` + `P` |
| `set` | `set foo\r\n` | same as `get foo` |
| `set` | `set foo=999\r\n` | `### ERROR: Invalid value. Allowed range: 0 - 100\r\n\r\nP` |
| `set` | `set nope=1\r\n` | `### ERROR: Invalid name\r\nP` |
| `set` | `set\r\n` | `Current settings:\r\nfoo = 1\r\nbar = 2\r\nname = TEST\r\n` + `P` |
| `dump` | `dump\r\n` | exact master skeleton in §5.5 with the three `set` lines + `P` |
| `dump` | `dump showdefaults\r\n` | skeleton with `#set name = ...` lines for changed values + `P` |
| `dump` | `dump all\r\n` | `### ERROR: unavailable\r\nP` |
| `diff` | `diff\r\n` | skeleton with only changed `set` lines (bar 0->2, name ""->TEST) + `P` |
| `diff` | `diff all\r\n` | `### ERROR: unavailable\r\nP` |
| `defaults` | `defaults\r\n` | `Resetting to defaults\r\nRebooting`; fake C1 records one `paramDefaults()`; mode `IDLE`; no prompt |
| `defaults` | `defaults noreboot\r\n` | `Resetting to defaults` + `P`; no reboot text; mode stays `CLI` |
| `save` | `save\r\n` | `Saving\r\nRebooting`; fake C1/C2 records one persist; mode `IDLE`; no prompt |

### 7.4 Stub sweep

One test per stub command. For every stub row in Appendix A:

```text
input:  <name>\r\n
output: ### ERROR: unavailable\r\nP
```

The sweep must cover all 43 permanent stub names, not a sample. P2a also
asserts that the six deferred names return the same stub response before P2b
replaces them. The command table must contain each name exactly once.

### 7.5 Unknown, malformed, overflow, MSP

| ID | Input | Expected |
|---|---|---|
| T20 | `nope\r\n` | `### ERROR: Unknown command, try 'help'\r\n# ` |
| T21 | `map\r\n` | `### ERROR: unavailable\r\n\r\n# ` (stub) |
| T22 | 64 printable `A` + `\r\n` | `A` x 63 + `\r\n` + `### ERROR: Unknown command, try 'help'\r\n# `; no `error: line too long` |
| T23 | `$M<...>` complete v1 frame | unchanged MSP reply; mode returns to `IDLE`; no CLI banner |
| T24 | `$X<...>` complete v2 frame | unchanged MSP reply; mode returns to `IDLE`; no CLI banner |
| T25 | `#`, then `$M` frame after 50 ms, then 100 ms quiet | frame handled first; then banner + `P`; mode `CLI` |
| T26 | `consoleWrite` fake short write | reply dropped; `consoleErrorCount()` increments; no retry |
| T27 | 65th `consoleRegisterCommand` | returns false; table unchanged |
| T28 | duplicate `consoleRegisterCommand("help", ...)` | returns false |
| T29 | `consolePromptPending()` after entry and after a command; call `consoleProcess` twice with no input | false after each return (prompt flushed exactly once); no extra prompt on the second call |

## 8. Acceptance evidence

- Host test binary output showing T1-T8, every §7.3 case, and T20-T29 pass.
- Byte trace for T2, T4, T5, T20, T22.
- HIL session: iNav Configurator CLI tab connects, `help`/`version`/`status`
  answer, `get`/`set` work after C1, MSP polling still works on the same port.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | No platform reboot API exists. Who owns the reset requested by `exit`, `save`, and `defaults`? | Print the exact iNav text, leave `IDLE`; actual reset deferred to H3/platform. Do not invent a reset call |
| 2 | `save` needs C2 persistence. Is C2 in the same batch as C1? | Yes for the save path; P2b is not generated until the C2 persist call exists |
| 3 | `status` cannot source sensors/ADC/OSD/VTX/GPS in V1. Is the deterministic subset acceptable? | Yes; only the §5.2 lines are normative |
| 4 | Should `dump`/`diff` support profile scopes before profiles exist? | No; unsupported scopes return `### ERROR: unavailable\r\n` |
| 5 | Should the 64th printable byte be accepted as iNav does? | No; cap at 63 data bytes to avoid the iNav index-64 NUL write |

## 10. Segments

One segment = one subagent session. Each segment must write its evidence record.

### P2a — CLI core, no C1

Scope:

- Rewrite `main/cli/console.c` / `console.h` for the state machine, 64-byte line
  editor, prompt state, command table (72 entries), and `help`/`version`/
  `status`/`exit`.
- Register all 58 iNav-derived commands: 43 permanent stubs plus 15 with real
  handlers, six of which (`get`, `set`, `dump`, `diff`, `defaults`, `save`) start
  as temporary stubs in P2a. P2b replaces those six handlers.
- Keep MSP routing unchanged.
- Add the host tests T1-T8, T20-T29 and the stub sweep. The `help` golden is
  generated from the table.
- Do not include C1 headers; no real parameter commands (the six deferred names
  are placeholders).
- Do not register `board_name`, `board_align`, `boot`, `flash`; these four are
  absent from iNav 8.0.0 and from the command table. `mixer` is project-specific and
  IS registered (`cmdMixer`); see Appendix B.

Acceptance: `test_console` passes; no C1 dependency; MSP regression passes.

### P2b — parameter commands, gated on C1

Scope:

- Add `get`, `set`, `dump`, `diff`, `defaults`, `save`.
- Use only `paramCount`, `paramAt`, `paramGet`, `paramSet`, `paramDefaults`,
  `paramVersion`.
- Stream `dump`/`diff` at most 4 lines per `consoleProcess` call.
- Add every case in the §7.3 table.
- `save` requires C2 persistence; P2b is not generated until that call exists.

Acceptance: `test_console` passes with the fake C1 table and fake C2 persist;
no parallel parameter store; C1 is the only parameter dependency, C2 the only
persistence dependency.

## 11. Required changes to the current `main/cli/console.c`

The current file is the old console, not the iNav CLI. These are the required
old-string -> new-string changes. Old strings are quoted from the current file;
new strings are from §5 and the facts file.

| Current old string / behaviour | Required new string / behaviour |
|---|---|
| `"help\r\nversion\r\nstatus\r\n#  enter CLI, exit  leave CLI\r\n"` hardcoded in `cmdHelp` | Remove the hardcoded list. `help` iterates the 65-entry table and prints `<name><help suffix>\r\n` (§5.1) |
| `"INAV 0.1.0\r\n"` | `"# INAV/<P2_TARGET_NAME> 0.1.0 <P2_BUILD_DATE> / <P2_BUILD_TIME> (<P2_GIT_REV>)\r\n# GCC-<P2_COMPILER>\r\n"` (§5.2) |
| `"console errors %lu\r\n"` | `status` writes the five-line iNav subset in §5.2; no `console errors` line |
| `"\r\nCLI\r\n# "` on the `#` command | Entry is the byte `#` + 100 ms quiet; output `\r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n` then `\r\n# ` (§4.2) |
| `"\r\nleaving CLI\r\n"` | `"\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting"` (§4.5) |
| `"error: unknown command\r\n"` | `"### ERROR: Unknown command, try 'help'"` + prompt `\r\n# ` (§5.9) |
| `"error: line too long\r\n"` | Remove. The 64th and later printable bytes are ignored silently; no error string (§4.3) |
| Line editor appends bytes but does not echo them | Echo every appended printable byte with `consoleWrite`; backspace echoes `"\010 \010"` (§4.3) |
| Printable text lines execute immediately without CLI entry | Before CLI, printable text is discarded. Only `#` + 100 ms enters CLI; only then does text reach the line editor (§4.1) |
| `writeStr("# ")` after commands | `writeStr("\r\n# ")`; exactly one prompt per response (§3.3) |
| `strcmp(argv[0], name)` | Case-insensitive full-name match; no aliases (§4.4) |
| `#define LINE_MAX 96` | `#define LINE_MAX 64` and a 63-data-byte cap (§4.3) |
| `#define MAX_COMMANDS 16` | `#define MAX_COMMANDS 72` (65 used) (§6) |
| `char s_line[LINE_MAX + 1]` | `char s_line[64]` with `uint8_t s_lineLen` (§4.3) |
| Backspace accepts `byte == 8 \|\| byte == 127` and no echo | Accept only `0x7F`; echo `"\010 \010"`; ignore `0x08` (§4.3) |
| `if (strcmp(argv[0], "#") == 0)` enters CLI as a text line | No `#` text command. `#` is handled at byte level before line editing (§4.1) |
| `s_mspMode` enters on any `$` and leaves only on complete frame | Keep `$M`/`$X` routing, but CLI mode disables MSP until exit (§4.6) |
| `consoleInit` registers only `help`, `version`, `status` | Register all 65 commands: 58 iNav-derived plus 7 project-specific; 43 are `cmdStub` placeholders and 22 have real handlers; names in the "Absent in iNav 8.0.0" table are not registered, except `mixer` (Appendix A) |
| `consoleRegisterCommand` help strings `"list commands"`, `"show version"`, `"show status"` | Store the iNav help suffix, e.g. `""` for `help`, `" - show version"` for `version`, `" - show status"` for `status` (§3.4) |

## Appendix A — Full command matrix

Status values are exactly: `implemented now`, `stub: iNav-style error`,
`deferred to C1`.

Scope: this matrix covers the 58 iNav-derived commands; the other seven
registered commands (`calib`, `i2cscan`, `mixer`, `mode`, `pitot`, `rx`,
`sensors`) have no iNav counterpart and are documented in Appendix B, which is
the authoritative list of all 65 registered commands.

Convention: the Success and Error columns show the command's own output; append
the prompt `P = "\r\n# "` unless the row says "no prompt". `—` means the stub
emits no success output. Error `E` is exactly
`### ERROR: unavailable\r\n`.

| Command | Syntax | Success output | Error output | Data dependency | Status | Segment | iNav source |
|---|---|---|---|---|---|---|---|
| `adjrange` | no table grammar (`NULL`) | — | `E` | none in V1 (adjustment model absent) | stub: iNav-style error | P2a | `cli.c:4758` |
| `assert` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4760` |
| `aux` | `<index> <permanent mode id> <aux channel> <range start> <range end>` or `operator [OR\|AND]` | 12 lines `aux <slot> <permanentId> <auxChannel> <startUs> <endUs> <active\|idle>` then `aux operator OR\|AND` (§5.10) | `### ERROR: invalid aux argument, slot cleared\r\n` (§5.10) | `fc/rc_modes.h` activation table | implemented now | P2a | `cli.c:4762`, `712-753` |
| `batch` | `start \| end` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4764` |
| `beeper` | `list` or `<+\|->[name]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4767` |
| `bind_rx` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4771` |
| `bootlog` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4774` |
| `color` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4777` |
| `mode_color` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4778` |
| `cli_delay` | `Delay in ms` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4780` |
| `defaults` | none; optional `noreboot` | normal: `Resetting to defaults\r\nRebooting` (IDLE, no prompt); `noreboot`: `Resetting to defaults` + `P` | none | `C1 paramDefaults` | deferred to C1 | P2b | `cli.c:4781`, `3506`, `3516` |
| `dfu` | none | — | `E` | none in V1 (reset hook absent) | stub: iNav-style error | P2a | `cli.c:4782` |
| `diff` | `[master\|battery_profile\|profile\|rates\|all] {showdefaults}` | master skeleton §5.5, only changed `set` lines | `E` for unsupported scope | `C1 paramCount/paramAt` | deferred to C1 | P2b | `cli.c:4783`, `4214` |
| `dump` | `[master\|battery_profile\|profile\|rates\|all] {showdefaults}` | master skeleton §5.5 | `E` for unsupported scope | `C1 paramCount/paramAt` | deferred to C1 | P2b | `cli.c:4785`, `4209` |
| `eleres_bind` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4788` |
| `exit` | none | `\r\nLeaving CLI mode, unsaved changes lost.\r\n\r\nRebooting` | none | none | implemented now | P2a | `cli.c:4790`, `3252-3270` |
| `feature` | `list` or `<+\|->[name]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4791`, `2905` |
| `blackbox` | `list` or `<+\|->[name]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4795` |
| `flash_erase` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4800` |
| `flash_info` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4801` |
| `flash_read` | `<length> <address>` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4804` |
| `flash_write` | `<address> <message>` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4805` |
| `fwapproach` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4819` |
| `get` | `[name]`; no name = all | `<name> = <value>\r\n<range>\r\n\r\n` | `### ERROR: Invalid name\r\n` | `C1 paramCount/paramAt` | deferred to C1 | P2b | `cli.c:4821`, `3520-3554` |
| `gpspassthrough` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4823` |
| `help` | none; args ignored | `<name><help suffix>\r\n` for all rows | none | command table | implemented now | P2a | `cli.c:4828`, `4402-4418` |
| `led` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4830` |
| `ledpinpwm` | `[<value>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4831` |
| `map` | `[<map>]` (4 chars from `AERT`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4833`, `3168-3197` |
| `memory` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4834` |
| `mmix` | `reset` or `<index> <throttle> <roll> <pitch> <yaw>` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4835`, `1098-1140` |
| `motor` | `<index> [<value>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4836` |
| `msc` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4838` |
| `play_sound` | `[<index>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4840` |
| `profile` | `[<index>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | no `CLI_COMMAND_DEF` in 8.0 `cli.c` |
| `battery_profile` | `[<index>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4843` |
| `mixer_profile` | `[<index>]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4842` |
| `resource` | none; args ignored | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4844` |
| `rxrange` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4845` |
| `safehome` | `<index> <enabled> <lat> <lon>` / `reset` | safehome rows | `### ERROR` | `nav/safehome.c` | implemented now | P2a | `cli.c:4847` |
| `save` | none | `Saving\r\nRebooting` (IDLE, no prompt) | none (batch warnings unreachable) | `C1 paramVersion`; `C2` persist | deferred to C1 | P2b | `cli.c:4849`, `3482` |
| `serial` | `<id> [<functionMask>\|+<function>\|-<function>] [mspBaud] [gpsBaud] [telemetryBaud] [peripheralBaud]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4850`, `791-880` |
| `serialpassthrough` | `<id> [baud] [mode] : passthrough to serial` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4852` |
| `servo` | no table grammar (`NULL`) | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4854` |
| `logic` | `<rule> <enabled> <activatorId> <operation> <operand A type> <operand A value> <operand B type> <operand B value> <flags>` or `reset` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4856` |
| `gvar` | `<gvar> <default> <min> <max>` or `reset` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4860` |
| `pid` | `<#> <enabled> <setpoint type> <setpoint value> <measurement type> <measurement value> <P gain> <I gain> <D gain> <FF gain>` or `reset` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4864` |
| `osd_custom_elements` | `<#> <part0 type> <part0 value> <part1 type> <part1 value> <part2 type> <part2 value> <visibility type> <visibility value> <text>` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4869` |
| `set` | `[<name>=<value>]`; no arg or `*` = all | `<name> set to <value>`; no arg: `Current settings:\r\n...` | `### ERROR: Invalid value. <range>\r\n\r\n` or `### ERROR: Invalid name\r\n` | `C1 paramGet/paramSet` | deferred to C1 | P2b | `cli.c:4874`, `3556-3662` |
| `smix` | `<rule> <servo> <source> <rate> <speed> <conditionId>` or `reset` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4875` |
| `sd_info` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4879` |
| `status` | none; args ignored | five-line subset §5.2 | none | build macros, `platformMillis()` | implemented now | P2a | `cli.c:4882`, `3674-3890` |
| `tasks` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4883` |
| `temp_sensor` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4886` |
| `version` | none; args ignored | exact two lines in §5.2 | none | build macros | implemented now | P2a | `cli.c:4888`, `3922-3937` |
| `wp` | none | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4891` |
| `osd_layout` | `[<layout> [<item> [<col> <row> [<visible>]]]]` | — | `E` | none in V1 | stub: iNav-style error | P2a | `cli.c:4895` |
| `timer_output_mode` | `[<timer> [<AUTO\|MOTORS\|SERVOS\|LED>]]` | prints `timer_output_mode %u %s` lines from PG 1032 config view; 2 tokens set config view and echo | PG 1032 `timerOverrides` (storage block 60) via `outputModelVirtualTimerCount()` and `outputTimerModeSetConfig()` | `output_config_guard` on armed write; parse error for bad timer/mode | implemented; armed -> `### ERROR: unavailable`, invalid -> `### ERROR: Parse error`; boot snapshot changes only after reboot | P2a | `cli.c:4900`, `main/cli/console.c` |

### Absent in iNav 8.0.0 — do not register

| Name | iNav evidence | Contract action |
|---|---|---|
| `board_name` | no match in `src/main`; no `CLI_COMMAND_DEF("board_name", ...)` | not registered; unknown-command error |
| `board_align` | no match in `src/main`; no `CLI_COMMAND_DEF("board_align", ...)` | not registered; unknown-command error |
| `boot` | no `CLI_COMMAND_DEF` in 8.0 `cli.c` | not registered; unknown-command error |
| `flash` | only `flash_erase`/`flash_info`/`flash_read`/`flash_write`; no bare `flash` | not registered; unknown-command error |
| `mixer` | only `mmix`/`smix`/`mixer_profile`; no bare `mixer` | registered anyway as a project-specific command (` - show per-channel mixer table`); see Appendix B |

## Appendix B — Exact help suffixes

`help` output is `<command><suffix>\r\n` for every registered command, in
registration order. The suffix below is the exact C string registered with
`consoleRegisterCommand`. Rows marked `†` are compiled out when
`CONSOLE_NO_SENSOR_TASKS` is defined. iNav-derived suffixes are built from the
iNav `description` and `args` columns in the facts file; the project-specific
commands carry their own strings.

| Command | Exact `help` suffix |
|---|---|
| `adjrange` | `" - configure adjustment ranges"` |
| `assert` | `" - "` |
| `aux` | `" - configure modes\r\n\t[<index> <permanentId> <auxChannel> <start> <end>]\r\n\t[operator [OR\|AND]]"` |
| `batch` | `" - start or end a batch of commands\r\n\tstart \| end"` |
| `beeper` | `" - turn on/off beeper\r\n\tlist\r\n\t<+\|->[name]"` |
| `bind_rx` | `" - initiate binding for RX SPI or SRXL2"` |
| `bootlog` | `" - show boot events"` |
| `calib` | `" - run sensor calibration\r\n\t[accel\|gyro\|mag\|abort\|status]"` |
| `color` | `" - configure colors"` |
| `mode_color` | `" - configure mode and special colors"` |
| `cli_delay` | `" - CLI Delay\r\n\tDelay in ms"` |
| `defaults` | `" - reset to defaults and reboot"` |
| `dfu` | `" - DFU mode on reboot"` |
| `diff` | `" - list configuration changes from default\r\n\t[master\|battery_profile\|profile\|rates\|all] {showdefaults}"` |
| `dump` | `" - dump configuration\r\n\t[master\|battery_profile\|profile\|rates\|all] {showdefaults}"` |
| `eleres_bind` | `""` |
| `exit` | `""` |
| `feature` | `" - configure features\r\n\tlist\r\n\t<+\|->[name]"` |
| `blackbox` | `" - configure blackbox fields\r\n\tlist\r\n\t<+\|->[name]"` |
| `flash_erase` | `" - erase flash chip"` |
| `flash_info` | `" - show flash chip info"` |
| `flash_read` | `"\r\n\t<length> <address>"` |
| `flash_write` | `"\r\n\t<address> <message>"` |
| `fwapproach` | `" - Fixed Wing Approach Settings"` |
| `get` | `" - get variable value\r\n\t[name]"` |
| `gpspassthrough` | `" - passthrough gps to serial"` |
| `help` | `""` |
| `i2cscan` † | `" - scan the I2C bus for devices"` |
| `led` | `" - configure leds"` |
| `ledpinpwm` | `" - start/stop PWM on LED pin, 0..100 duty ratio\r\n\t[<value>]\r\n"` |
| `map` | `" - configure rc channel order\r\n\t[<map>]"` |
| `memory` | `" - view memory usage"` |
| `mixer` | `" - show per-channel mixer table"` |
| `mmix` | `" - custom motor mixer"` |
| `mode` | `" - show output mode, validity, arm and active modes"` |
| `motor` | `" - get/set motor\r\n\t<index> [<value>]"` |
| `msc` | `" - switch into msc mode"` |
| `play_sound` | `"\r\n\t[<index>]\r\n"` |
| `profile` | `" - change profile\r\n\t[<index>]"` |
| `battery_profile` | `" - change battery profile\r\n\t[<index>]"` |
| `mixer_profile` | `" - change mixer profile\r\n\t[<index>]"` |
| `resource` | `" - view currently used resources"` |
| `rx` † | `" - show receiver provider, link state and channels"` |
| `rxrange` | `" - configure rx channel ranges"` |
| `safehome` | `" - safe home list"` |
| `save` | `" - save and reboot"` |
| `sensors` † | `" - show sensor status"` |
| `serial` | `" - configure serial ports"` |
| `serialpassthrough` | `" - passthrough serial data to port\r\n\t<id> [baud] [mode] : passthrough to serial"` |
| `servo` | `" - configure servos"` |
| `logic` | `" - configure logic conditions\r\n\t<rule> <enabled> <activatorId> <operation> <operand A type> <operand A value> <operand B type> <operand B value> <flags>\r\n\treset\r\n"` |
| `gvar` | `" - configure global variables\r\n\t<gvar> <default> <min> <max>\r\n\treset\r\n"` |
| `pid` | `" - show PID controller gains\r\n\t[roll\|pitch\|yaw]"` |
| `pitot` † | `" - show MSP pitot pressure, temperature, age and counters"` |
| `osd_custom_elements` | `" - configurable OSD custom elements\r\n\t<#> <part0 type> <part0 value> <part1 type> <part1 value> <part2 type> <part2 value> <visibility type> <visibility value> <text>\r\n"` |
| `set` | `" - change setting\r\n\t[<name>=<value>]"` |
| `smix` | `" - servo mixer\r\n\t<rule> <servo> <source> <rate> <speed> <conditionId>\r\n\treset\r\n"` |
| `sd_info` | `" - sdcard info"` |
| `status` | `" - show status"` |
| `tasks` † | `" - show task stats"` |
| `temp_sensor` | `" - change temp sensor settings"` |
| `version` | `" - show version"` |
| `wp` | `" - waypoint list"` |
| `osd_layout` | `" - get or set the layout of OSD items\r\n\t[<layout> [<item> [<col> <row> [<visible>]]]]"` |
| `timer_output_mode` | `" - get or set the outputmode for a given timer.\r\n\t[<timer> [<AUTO\|MOTORS\|SERVOS\|LED>]]"` |

## `serial` runtime rows (r72)

Listing: `serial <virtual-id> <mask> <mspBaud> <gpsBaud> <telemetryBaud>
<peripheralBaud>` with rates, using the virtual identifiers `20` (USB VCP) and
`0`, `1`, `2` for the three runtime UARTs (including the C6 LP UART on
identifier 2). Set:
`serial <virtual-id> <mask> [<msp> <gps> <telemetry> <peripheral>]`, plus iNav-style
`+<bit>` / `-<bit>` on the mask. The mask is numeric only: decimal, `0x`-prefixed
hex (the `strtoul` base is 0) or the `+bit` / `-bit` form. Function names are
not accepted. The whole table is validated before commit, so an invalid row
leaves both RAM and the legacy mirrors unchanged. Errors use the existing
`### ERROR:` prefix: parse error, invalid port ID, read-only USB VCP row,
invalid/unknown mask (including more than two functions), disallowed sharing,
duplicate function, baud not in table. There is no success ACK; changes stay in
RAM until `save`. `set serial_port_*` is rejected as read-only and must use
`serial`.

The r71 host importer (`tools/inav_import.py`) emits exactly this row:
`serial <virtual-id> <mask> <msp> <gps> <telemetry> <peripheral>` with decimal
mask and table baud rates. It emits no inversion field because this CLI has
none; inversion is fixed by the RX provider. Virtual port 2 is an ordinary
runtime row: a line for it is applied like any other port. Baud rates come only
from the table in `main/config/port_config.c`. See
`docs/fc/inav-cli-compat.md` section 3.3 for the full map.

`consoleProcess()` runs in the 100 Hz `serial` task (`serialSlot()` in
`main/fc_main.c`), which also owns `mspSerialProcess()`; the control slot does
not pump MSP or the console.
