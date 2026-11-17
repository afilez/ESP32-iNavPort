# Post-erase Bench Provisioning Checklist (FC_C6_GY87)

Status: bench prerequisite for the geozone/control-chain remediation plan
(`.sisyphus/plans/fc-control-config-geozone-remediation.md`, Task 0.2,
referenced by its §4 bench prerequisite). Written 2026-11-17.

Every CLI command name and syntax below was verified against the command
table in `main/cli/console.c` (row cited in §8). Commands that are `cmdStub`
in this firmware are marked **STUB — do not rely on them**. No command, MSP
id or pin below is invented; anything the firmware cannot do yet is marked
`UNKNOWN`.

Trigger for this checklist: `idf.py -p /dev/ttyACM0 erase-flash` (required
whenever the partition table changes — the 4 MiB layout landed in `71737c3`),
or the CLI `defaults` command (`main/cli/console.c:291`). The storage decision
in the plan is **no configuration preservation**: after erase the board boots
with factory defaults and an **empty mixer rule table**
(`resetMixerFactory()`, `main/config/pg.c`, "iNav Reset_servoMixers() leaves
the rule table empty"), so there is no servo output until provisioned.

## 0. Transport rules

- Console is the USB Serial/JTAG CDC-ACM device, normally `/dev/ttyACM0`
  (`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG`; see `README.md` Hardware section).
- **Opening the port toggles DTR/RTS and resets the chip**
  (`tools/tcp_serial_bridge.py` docstring). Use one session for the whole
  checklist; do not reopen per command.
- **The console boots in MSP mode, not CLI.** A `#` byte in
  `CONSOLE_MODE_IDLE` moves it to `CONSOLE_MODE_CLI_PENDING` and prints the
  `# ` prompt (`main/cli/console.c` `consoleProcess` / `consoleEnterUart`); a
  bare newline is ignored. Send `#\r\n` once after the open-reset before the
  first command, as `tools/provision_bench.sh` does.
- **`save` reboots the board** (`{ "save", cmdSave, " - save and reboot" }`,
  `main/cli/console.c:348`). Run it once at the end, then reopen the port for
  the readback in §6.
- A Python CLI/MSP readback helper exists: `tools/msp_probe/msp_probe.py`
  (per `docs/fc/engineering-rules.md` §3.1). Use it for captures; do not
  duplicate protocol code in shell tools.
- Steps tagged **[BENCH]** need physical observation and are never automatic.

## 1. Serial ports (idempotent assert)

Row model (`main/config/port_config.h:41-45`): row `0` = USB VCP
(read-only, fixed MSP @115200; writes are rejected — `console.c:4370-4372`
and `port_config.c:608`), row `1` = UART0, row `2` = UART1, row `3` = LP UART.

Factory defaults after erase already bind the bench links
(`main/config/port_config_defaults.h` + `main/targets/FC_C6_GY87.h`); the
commands below assert them explicitly so the sequence is deterministic
regardless of prior state. Masks are `serialConfig_t` function bits
(`port_config.h:131-158`): MSP = 1, GPS = 2, RX_SERIAL = 64.
Baud arguments fill the slots msp, gps, telemetry, peripheral in order
(`console.c:4412-4427`, slots at `port_config.h:199-202`).

```
serial 1 64
serial 2 2 0 9600
serial 3 1 115200
```

| Row | Binding | Baud note |
|---|---|---|
| 1 (UART0) | receiver, RX_SERIAL | CRSF 420000 comes from `serialrx_provider` (`effectiveBaud()` → `providerBaud()`, `port_config.c:489-502`); 420000 is **not** in the CLI baud table and must not be passed to `serial` (`console.c:4419-4425` rejects it) |
| 2 (UART1) | GNSS | gps-slot 9600 = `TARGET_PORT1_BAUD` (`FC_C6_GY87.h:35`) |
| 3 (LP UART) | MSP airspeed | msp-slot 115200 = `TARGET_LP_UART_BAUD` (`FC_C6_GY87.h:57`) |

Readback: bare `serial` prints one `serial <row> 0x<mask> <msp> <gps> <telem>
<periph>` line per row (`console.c:4342-4355`, format in
`portConfigDescribe()`, `port_config.c`). Expect masks `0x1` (row 0), `0x40`,
`0x2`, `0x1`.

## 2. Mixer rules for the bench surfaces

There is **no CLI mixer-preset command**: `mixer` only dumps the rule table
(`cmdMixer` ignores its arguments, `console.c:2165-2171`). Rules are written
with `smix <rule 0..31> <servo 0..15> <source 0..38> <rate -1000..1000>
<speed 0..255> [condition -1..63]` (`cmdSmix`, `console.c:2379-2450`, ranges
from `CLI_SMIX_ERROR` and `parseSmixCondition`, `console.c:2363-2377`; table
size 32 = `MAX_SERVO_RULES`, `main/control/mixer.h`). `smix reset` zeroes the
whole table (`console.c:2404-2413`).

Source values are `inputSource_e` indices (`main/control/mixer.h:78-119`,
names in `inputSourceName()`, `main/control/mixer.c:582+`):
`0`=ROLL, `1`=PITCH, `2`=YAW, `3`=THROTTLE (stabilized inputs; in MANUAL mode
they pass the RC sticks through — `docs/fc/evidence/integration/manual-rc.md`
§8). Rate `100` = one full 500 us deflection (`mixer.h:46-49`); `speed 0` =
no slew limit; the condition argument is **omitted**, which stores `-1` =
"always true" (`cmdSmix` defaults `conditionValue = -1` when argc is 6,
`console.c:2421/2429`; only `< 0` short-circuits to true in
`servoConditionAllows()`, `main/control/mixer.c:187-193` — condition `0`
would evaluate logic-condition slot 0, so do not append a `0`).

Bench surface map — from the recorded bench table
(`docs/fc/evidence/integration/manual-rc.md` §8: PWM0 roll, PWM1 roll
inverted, PWM2 throttle, PWM3 pitch, PWM4 yaw):

```
smix 0 0 0 100 0
smix 1 1 0 -100 0
smix 2 2 3 100 0
smix 3 3 1 100 0
smix 4 4 2 100 0
```

| rule | servo out | source | effect |
|---|---|---|---|
| 0 | 0 | 0 ROLL | aileron (or first aileron half) |
| 1 | 1 | 0 ROLL rate −100 | opposite aileron half |
| 2 | 2 | 3 THROTTLE | motor/ESC stick-linear |
| 3 | 3 | 1 PITCH | elevator |
| 4 | 4 | 2 YAW | rudder |

**[BENCH]** Physical surface attachment (which PWM wire drives which hinge)
is verified by the direction check in §6; this table is the recorded bench
assignment, not a claim about a newly wired model. The receiver channel plan
used on the bench (ch1 roll, ch2 pitch, ch3 throttle, ch4 yaw, ch5 ARM
switch >1500 us, ch6 aux link-validity, ch7 mode switch) is documented in the
same evidence file (§4, §7); ch5/ch7 handling is firmware logic, not a CLI
setting.

## 3. PWM range and servo travel

- Runtime pulse range parameters: `set pwm_min_us=1000`,
  `set pwm_max_us=2000` (names and defaults at
  `main/config/param_defaults.c:94-95`; the pair is validated by
  `pwmOutputSetRange()` — an invalid stored pair is rejected, same comment
  block; valid window 500..2500 us, `docs/fc/components/o2-mixer.md` §4).
- Per-servo travel: `servo <index 0..15> <min> <max> <middle> <rate>`
  (`cmdServo`, `console.c:2463-2518`; bounds min/max 500..2500,
  middle inside min..max, rate ±125, `console.c:2456-2458`). Factory values
  are already `min=pwm_min_us max=pwm_max_us middle=1500 rate=100`
  (`servoParamsReset()`, `main/config/pg.c:451-463`); assert explicitly for
  the five bench outputs:

```
servo 0 1000 2000 1500 100
servo 1 1000 2000 1500 100
servo 2 1000 2000 1500 100
servo 3 1000 2000 1500 100
servo 4 1000 2000 1500 100
```

Reverse a mis-angled servo with its `rate` sign (per-surface trim stays a
**[BENCH]** decision).

- Output enable: `feature +PWM_OUTPUT_ENABLE`
  (name in `s_featureNames`, `console.c:1794-1815`; bit 28,
  `main/config/feature_map.h:28`). It is on in the factory seed
  (`FEATURE_LOCAL_DEFAULT`, `feature_map.h:42`); the assert is for
  idempotent determinism.

## 4. Calibration and board alignment

Calibration CLI: `calib [accel|gyro|mag|abort|status]`
(`cmdCalib`, `console.c:1058-1120`). A successful run persists through the
same save path `MSP_EEPROM_WRITE` uses (`main/sensors/calibration.c:23-27`,
`persistCalibration()`), so calibration does not depend on the final `save`.

Order on a fresh board (each is **[BENCH]** — physical positioning and
waiting for `calib status` to report done):

1. `calib gyro` — board still; refuses on motion or missing IMU samples
   ("motion detected" / "no imu sample", `calibration.c:1225-1232`).
2. `calib accel` — level placement; the firmware picks the position set from
   the detected face ("face undetectable" refusal,
   `calibration.c:1150-1165`); run every required face, then check
   `calib status`.
3. `calib mag` — rotate through all axes. **Bench note:** the 2026-11-02
   session recorded **no magnetometer on the bus** (`i2cscan` showed no
   `0x1E`/`0x0D`; `docs/fc/evidence/BENCH-PENDING.md` items I3/I4). Until an
   external mag is wired, treat mag calibration as **N/A on this bench
   board**; do not declare it done.

Board alignment is parameter, not gesture
(`main/config/param_defaults.c:344-350`, iNav PG_BOARD_ALIGNMENT analogue):

```
set align_board_roll=0
set align_board_pitch=0
set align_board_yaw=0
set align_mag=0
```

`align_mag` default derives from `TARGET_MAG_ALIGN` (`main/targets/FC_C6_GY87.h:25`).
Non-zero values are **[BENCH]** decisions from how the board is actually
mounted (cdeg units, range −1800..3600).

## 5. Safehome slots and geozone zones

- **Safehome**: CLI `safehome` is `cmdStub` (`console.c:347`) — **UNKNOWN /
  not implemented**; plan workstream G6 replaces it. After erase the store is
  empty, which is the expected provisioning state; do not script
  `safehome` writes.
- **Geozone zones**: there is **no `geozone` CLI command** in this firmware
  (verified absent from the table at `console.c:272-398`). Zone create/edit
  paths arrive with plan workstream G4/G5 (MSP/Configurator). After erase the
  zone set is **empty by design** — that is the correct bench starting state
  (plan §4: zones "start empty").
- The seven `geozone_*` parameters already exist with all-zero defaults
  (`param_defaults.c:641-647`); plan Fact F9 defers default correction to
  workstream G1. **Leave them untouched in provisioning** — do not pre-set
  values that G1 will redefine. `feature` list does not include `GEOZONE`
  yet (feature table `console.c:1794-1815`); the gate arrives with G-work.

## 6. Final verification

Same console session, then `save` and a readback session:

```
serial
smix
servo
mixer
feature
status
mode
rx
calib status
diff
```

- `serial` / `smix` / `servo` dumps must equal the tables in §1–§3
  (`mixer` prints the same rules with source names, `console.c:2165-2195`).
- `status` shows version, uptime, rates and arming-disable flags
  (`cmdStatus`, `console.c:566+`); `mode` shows output mode and active/arm
  modes (`console.c:328-329`); `rx` shows receiver provider, link state and
  channels (`console.c:4454+`).
- **Servo direction check [BENCH]**: inject with the recorded bench kit
  (`docs/fc/evidence/integration/manual-rc.md` §6) — e.g.
  `python3 tools/crsf_host/main.py --profile aileron-pos` — and confirm the
  §8 expectations of that record (servo numbering there is 1-based, PWM
  indices 0-based): ch1 2000 us → PWM0 2000 us and PWM1 1000 us; ch4 extremes
  move only PWM4; throttle extreme moves only PWM2, and PWM2 sits at 1000 us
  while disarmed (channel 5 <= 1500 us, `manual-rc.md` §7); neutral sticks
  leave PWM0/1/3/4 at 1500 us. This is the same direction gate as plan §4
  "ch4 1000/1500/2000 → same signed input and same servo direction".
- `save` (reboot), reopen the console, then `dump` (or `diff`) must read back
  the identical configuration (`dump`/`diff` registered at
  `console.c:293-298`). Re-running `tools/provision_bench.sh` after this must
  produce zero changes — that is the idempotency proof required by Task 0.2.

## 7. Automated path

`tools/provision_bench.sh` applies §1–§3 (ports, rules, travel, output
feature) and the §6 readback asserts over the console port, ends with `save`,
and never touches §4 calibration or any erase operation. Usage:

```bash
tools/provision_bench.sh                 # /dev/ttyACM0
tools/provision_bench.sh --port /dev/ttyACM1
tools/provision_bench.sh --dry-run       # print, send nothing
```

Calibration (§4) and direction checks remain manual **[BENCH]** steps; the
script prints the reminder instead of pretending to perform them.

## 8. Command evidence table

| Command | `main/cli/console.c` row | State |
|---|---|---|
| `serial` | :352 `cmdSerial` | implemented (§1) |
| `smix` | :379 `cmdSmix` | implemented (§2) |
| `servo` | :356 `cmdServo` | implemented (§3) |
| `mixer` | :324 `cmdMixer` | read-only dump (§2) |
| `set` / `get` | :378 / :309 | implemented (§3–§4) |
| `feature` | :301 `cmdFeature` | implemented (§3) |
| `calib` | :284 `cmdCalib` | implemented (§4) |
| `map` | :322 `cmdMap` | implemented; factory `channelMap` is the identity permutation printed as `AETR1234` (`mapStringIsDefault()`, `console.c:2533-2541`; `RX_MAP_COUNT` 8, `main/config/pg.h:54`) — assert only if the transmitter disagrees |
| `status` / `mode` / `rx` | :384 / :328 / :343 | implemented (§6; `rx`/`sensors` hidden in `CONSOLE_NO_SENSOR_TASKS` debug-cut builds) |
| `dump` / `diff` | :296 / :293 | implemented (§6) |
| `save` | :348 `cmdSave` | implemented (save + reboot) |
| `defaults` | :291 | implemented (wipes back to this checklist's start state) |
| `safehome` | :347 | **STUB** — UNKNOWN, wait for G6 (§5) |
| geozone CLI | absent from :272-398 | **UNKNOWN** — arrives with G4/G5 (§5) |
| mixer preset CLI | absent (`cmdMixer` arg-less) | not available — explicit `smix` only (§2) |
