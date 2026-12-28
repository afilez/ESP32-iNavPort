> Historical record. Superseded; not a current source.

# CLI Compatibility Issues

Recorded: 2026-10-29
Target: `FC_C6_GY87`
Cause category: **自作聪明** — 未逐字对照 iNav 源码就自行设计输出/校验。

These are deviations from iNav 7.1.0-RC1 (`tools/reference/inav-7.1.0-rc1`) found while
answering "does this CLI match iNav?". They are recorded, not fixed.

## 三类偏离，不能混为一谈

**1. 必然不兼容（硬件差异，不是缺陷）**

iNav 跑在 STM32 上，本树跑在 ESP32-C6 上，有些输出形式不可能一致：

- 端口表示：C6 没有 STM32 的 PA/PB 分组，`resource` 只能用 `A00..A30`。
- PWM owner：LEDC/MCPWM 没有 iNav 的 timer 编号语义，`resource` 用
  `SERVO<n> OUT`，而不是 `TIMER<n>`。
- 没有 `MOTOR` 资源：固定翼目标没有电机混控。
- LP UART 只能作为 `SERIAL4` 呈现。

这些不应该被"修成 iNav"，因为目标硬件上没有对应物。记录它们是为了说明
为什么某些行看起来不同，而不是把它们当成待修项。

**2. 计划遗漏（该做没做）**

- `resource` 命令：`grep -c -i resource .sisyphus/plans/kernel-inav-alignment.md`
  = **0**。计划从未提到它，执行阶段它一直是 `cmdStub`，直到后来才补。
  错在没做，不在做得不像。
- CLI parity 验收：计划的 Definition of Done 只有命令计数
  （68 命令 / 43 stub），没有"逐字格式与校验范围对照 iNav"这一项，所以
  格式层面的偏差在验收时不会暴露。
- `smix`/`servo`/`map`/`rxrange`/`logic`/`gvar`/`adjrange`：计划第 101 行写
  "不新增 CLI 命令、不实现 cmdStub"，这些属于计划外的需求变更，实现时也没
  有先读 iNav 源码。

**3. 自作聪明（可避免）**

CLI-001、CLI-002、CLI-003、CLI-005、CLI-006、CLI-008。这些在 iNav 里有明确
对照物，本树却自行设计或放宽，属于应当避免的偏差。

## Summary

| ID | Command | Deviation | iNav reference | Severity |
|---|---|---|---|---|
| CLI-001 | `aux` | interactive output appends ` idle` / ` active` | `printAux()` `cli.c:678-708` prints 5 fields only | Medium |
| CLI-002 | `aux` | prints an extra `aux operator OR` line | no such line in `printAux()` | Medium |
| CLI-003 | `servo` | accepts `min`/`max` outside `[500, 2500]` and `rate` outside `[-125, 125]` | `cliServo()` `cli.c:1934-1943` enforces both | High |
| CLI-004 | `resource` | plan omission: appears **0 times** in the plan, stayed `cmdStub`; the first implementation then invented a format | `cliResource()` `cli.c:3953-3971` | Fixed |
| CLI-005 | `smix` | format string mixes `%u`/`%d` | `printServoMix()` uses `%d` for all six fields | Low |
| CLI-006 | `status` | `System load / cycle time / PID rate / RX rate / System rate` are constant zeros | iNav computes them from the scheduler | Medium |
| CLI-007 | `i2cscan` | reads only register `0x00`, cannot identify a part; resolved by extension command (`i2cread`, I6), `i2cscan` unchanged | n/a (project extension) | Medium |
| CLI-008 | `mixer` | command does not exist in iNav; its `pulse` column is a channel value (`pulses[i]`) attached to a rule row | iNav has only `mixer_profile`, no `mixer` | High |
| CLI-009 | output values | no CLI command shows live PWM outputs; neither does iNav | iNav exposes them only through `MSP_SERVO` (120) → Configurator | Info |

## Details

### CLI-001 — `aux` appends ` idle` / ` active`

Current output:

```
aux 0 0 0 1500 2100 idle
```

iNav `printAux()` uses `const char *format = "aux %u %u %u %u %u";` and prints
nothing after the end value. The two extra words make the interactive line
non-parseable by tools that expect the iNav field count.

Note: the `dump`/`diff` block already drops the suffix and is compatible; only
the interactive listing deviates.

### CLI-002 — `aux` prints `aux operator OR`

`cmdAux()` appends `aux operator OR\r\n` after the 40 lines. iNav has a
`mode_operator` setting but `printAux()` never emits this line, so the count of
lines differs from an iNav `aux` capture.

### CLI-003 — `servo` validation is looser than iNav

iNav `cliServo()` rejects unless:

```c
arguments[MIN] >= SERVO_OUTPUT_MIN (500) && arguments[MIN] <= SERVO_OUTPUT_MAX (2500)
arguments[MAX] >= 500 && arguments[MAX] <= 2500
arguments[MIDDLE] >= arguments[MIN] && arguments[MIDDLE] <= arguments[MAX]
arguments[RATE] >= -125 && arguments[RATE] <= 125
```

Local `cmdServo()` (`main/cli/console.c:1419-1432`) only checks:

```c
minValue >= INT16_MIN && minValue <= INT16_MAX
maxValue >= INT16_MIN && maxValue <= INT16_MAX
rateValue >= INT8_MIN && rateValue <= INT8_MAX   /* -128..127 */
maxValue - middleValue > 0 && <= CLI_SERVO_TRAVEL_MAX_US
```

Consequence: `servo 0 0 5000 2500 127` is accepted here and rejected by iNav.
The stored `servoParams[]` then disagrees with the PWM layer, which clamps to
`pwm_min_us`/`pwm_max_us`.

### CLI-004 — `resource` was invented, then corrected

First implementation printed:

```
GPIO0  PWM0               fixed
```

iNav `cliResource()` prints:

```
IO:
----------------------
A00: SERVO1 OUT
A16: SERIAL1 UART TX
A08: FREE 
```

with formats `"%c%02d: %s%d %s\r\n"` (index > 0) and `"%c%02d: %s %s\r\n"`
(index == 0), where owner and index are concatenated with **no space**
(`%s%d`). The current code matches iNav; this entry records the mistake so it
is not repeated.

### CLI-005 — `smix` format specifiers

iNav: `const char *format = "smix %d %d %d %d %d %d";`
Local: `"smix %u %u %u %d %u %d\r\n"`.

The rendered text is identical for every valid field value, so this is cosmetic
only, but the format strings are not literally the same.

### CLI-006 — `status` fabricated statistics

`console.c` prints a constant string:

```
System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, System rate: 0
```

These are not measured values. `tasks` prints real scheduler numbers, so the
two commands disagree. Also tracked as P2-1 in
`.sisyphus/notepads/fc-bringup/backlog.md`.

### CLI-007 — `i2cscan` cannot identify devices

It reads register `0x00` only (`console.c` `cmdI2cScan`), which is not a
WHO_AM_I on most parts. `i2cscan` has no iNav counterpart and stays a project
extension with that behaviour unchanged. Device identification is served by a
separate project extension, `i2cread <addr> <reg> [len]` (I6), which reads an
arbitrary register and can therefore read a real WHO_AM_I. Blocking the 0x2C
identification in backlog P1-2.

### CLI-008 — `mixer` is an invented command, and its `pulse` column is misaligned

iNav 7.1.0-RC1 has **no** `mixer` command. `grep 'CLI_COMMAND_DEF("mixer' src/main/fc/cli.c`
matches only `mixer_profile`. Mixer rules are configured through `smix` and
`mixer_profile`; there is no table-display command.

This tree added `mixer` (`console.c:1237`) that prints 16 rows:

```
mixer <target> <source> <rate> <speed> <condition> <pulse>
```

Two defects in that command:

1. `pulse = i < pulseCount ? pulses[i] : servoParams[target].middle;` uses the
   **rule row index** `i`, not `rule.targetChannel`. After `smix 0 3 ...` the row
   prints `target 3` but a pulse belonging to slot 0.
2. `pulseCount` is `TARGET_PWM_CHANNELS` (5). Rows 5..15 fall back to
   `servoParams[target].middle` (1500), which is not an output anywhere.

Observed on the bench (`FC_C6_GY87`):

```
mixer 0 ROLL     100 0 -1 1500
mixer 1 PITCH    100 0 -1 1500
mixer 2 THROTTLE 100 0 -1 1000
mixer 3 YAW      100 0 -1 1500
mixer 0 ROLL       0 0 -1 1500   <- empty rule, pulse taken from slot 4
```

If the command is kept, **remove the `pulse` column entirely**. It is a
channel-level value (`pwmOutputGetPulses()` → `s_pulseUs[]`) after
accumulation and scaling:

```c
servo[rule->targetChannel] += limited * rule->rate / 100;   /* mixer.c:197 */
```

Consequences of printing it per rule row:

- the value belongs to the output channel, not to that rule;
- two rules with the same `targetChannel` would print the same number twice;
- it cannot be used to judge whether a single rule is working.

A previous suggestion in this file (`pulses[rule.targetChannel]`) only fixed
which channel the number came from; it still attaches a channel value to a rule
row. That is wrong. Live outputs belong to `MSP_SERVO` (CLI-009), addressed by
channel.

### CLI-009 — no CLI command exposes live PWM output, in this tree or in iNav

iNav's CLI cannot show live outputs either:

- `mixer` does not exist (see CLI-008).
- `servo` prints configuration (`printServo`), not the current pulse.
- `smix` prints rules, not outputs.

iNav exposes the live values only over MSP: `MSP_SERVO` (120) returns
`servo[]`, `MAX_SUPPORTED_SERVOS * 2` bytes of current pulse widths
(`fc_msp.c:491-493`), which the Configurator's Servos tab reads.

This tree already implements that path correctly:

```
MSP_FC_SERVO (120) -> writeServo() -> mspFcSnapshotServo()
                   -> pwmOutputGetPulses() -> s_pulseUs[]
```

So "see the theoretical output in the CLI" is not an iNav feature to match, and
no new command is added for it. The supported path is `MSP_SERVO` (120), which
this tree already implements. During bring-up, read it over MSP or read
`s_pulseUs[]` over JTAG. Do not invent a CLI command for this.

CLI-008 stays a defect to fix on its own terms: the `mixer` pulse column is a
channel value attached to a rule row and must be removed (see above), not
re-pointed at another index. A row without a real output slot must not print a
fabricated midpoint.

## Rule going forward

Before adding or changing any CLI command, read the corresponding function in
`tools/reference/inav-7.1.0-rc1/src/main/fc/cli.c` and copy the exact format string, field order,
validation range and line count. Do not "improve" the output with extra
columns, suffixes, summaries or friendlier wording.
