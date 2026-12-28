# iNav CLI Compatibility — Decision

Status: accepted 2026-10-27. This is a compatibility policy, not a claim of full
iNav parity.

## 1. Decision

- Import and export the iNav CLI text format (`diff all` / Configurator backup).
- Compatibility is best-effort. Incompatible settings are expected and must be
  reported, never silently defaulted.
- Core flight semantics must transfer between platforms:
  RC modes, mixer, programming logic, and PID/rate tuning.
- Platform-specific behaviour is expressed as project CLI settings, not as
  fake iNav settings. This includes the onboard status LED, BEEPER, WS2812 pin,
  BEEPER pin and indicator-LED pin.
- STM32 timer/DMA/resource configuration is not applicable on ESP32 and is
  ignored with a report. Sensor calibration and sensor hardware configuration
  are out of scope.
- The target fixes the physical UART pins and electrical capabilities at build
  time. Protocol/function binding is runtime configuration: `serial` is applied
  at runtime, subject only to baud, inversion, FIFO, half-duplex and pin-mux
  capability.

## 2. Priority

| Priority | Configuration | Rule |
|---|---|---|
| P0 | RC modes (`aux`), mixer (`mmix`/`smix`), logic conditions (`logic`), PID/rates, UART function/baud/inversion (`serial`) | Must transfer; a rejected core item rejects the import |
| P1 | Receiver map/failsafe, output mapping, battery | Transfer where the target capability allows |
| P2 | Features, LED/OSD data | Transfer or store only when the hardware exists |
| P3 | Pin/feature choices (`plat_*`) | Project-specific; never presented as iNav core |

## 3. Command classification

| iNav input | Handling | Notes |
|---|---|---|
| `aux` | core | Mode id, channel and 900..2100 range are validated |
| `mmix` / `smix` | core | Reject if the mixer needs more outputs than the target drives; keep configured rules explicit |
| `logic` | core | 64 slots; version-gated record layout |
| `set` PID/rates | core | Only the active profile is mapped; multi-profile differences are reported |
| `set` failsafe/rx | core | Uses the existing receiver/failsafe parameters |
| `serial` | core/runtime | Apply function, baud and inversion at runtime; validate hardware capability only. Save/reboot may be required to reinitialise a port safely |
| `feature` | map supported bits | Unsupported feature bits are reported and dropped, not faked |
| `led` / `osd_layout` | P2 | Store only if the hardware exists; otherwise report as unsupported |
| `timer` / `resource` / `dma` | ignore with report | STM32-specific; no ESP32 equivalent is invented |
| sensor hardware / accel-gyro calibration `set` | reject | Hardware differs by board; MAG raw `magzero`/`maggain` is imported separately |
| unknown command/setting | warn and skip | If it is a core item, reject the whole core transaction |

## 3.1 iNav runtime serial model (reference)

The local iNav 8.0 tree uses one runtime usage table, not a per-port protocol
compiled into the target:

- `src/main/io/serial.c`: `serialPortUsageList[SERIAL_PORT_COUNT]` holds
  `identifier`, `serialPort` and the currently active `function`.
- `serialConfig.portConfigs[]` stores `functionMask` plus four baud-rate indexes
  (`msp`, `gps`, `telemetry`, `peripheral`); `serialInit()` only seeds the
  available identifiers.
- The CLI form is
  `serial <port> <functionMask> <mspBaud> <gpsBaud> <telemetryBaud> <peripheralBaud>`,
  with `+`/`-` support for individual function bits.
- `openSerialPort(identifier, function, callback, baud, mode, options)` refuses
  a port already in use; `closeSerialPort()` clears the usage entry. Protocol
  consumers (MSP, GPS, CRSF/SBUS/IBUS RX, telemetry, VTX) open and close their
  own instance at runtime.
- RX protocol selection is `rxConfig.receiverType` plus
  `rxConfig.serialrx_provider`; the selected driver opens `FUNCTION_RX_SERIAL`.
- The local fork enables several serial RX drivers in `src/main/target/common.h`
  (SBUS, IBUS, FPORT, SRXL2, JETIEXBUS, MAVLINK); the choice remains a runtime
  setting. The serial core files themselves are not forked.
- One function is active per port at a time. MSP sharing is governed by
  `determinePortSharing()` / `isSerialPortShared()`; there is no simultaneous
  multi-protocol stream on one UART.

The project must mirror this model: target supplies identifiers, pins and
capabilities; `serial` writes the runtime function/baud map; the selected
protocol driver opens the port. A save/reboot is allowed to reinitialise a port,
but it is not a build-time restriction.

### 3.2 Local iNav multi-RX extension (hot standby)

`/home/felix/Downloads/inav` (branch `feature/rx-runtime-data-unified`) adds a
separate two-receiver hot-standby path:

- Targets define `USE_MULTI_RX` and `MAX_RC_COUNT 2`.
- `rxConfig` and `rxConfig_2` are separate PG groups (`PG_RX2_CONFIG`);
  settings use the `receiver2_type`, `serialrx_provider_rx2`,
  `failsafe_channel_rx2` names.
- `rxRuntimeConfig` and `rxRuntimeConfig_2` each carry protocol runtime data;
  protocol drivers keep per-instance arrays (for example
  `crsfInstances[MAX_RC_COUNT]`). Both instances may run the same protocol.
- Each RX instance opens its own UART with `FUNCTION_RX_SERIAL`;
  `findSerialPortConfig()` skips a port already in use, so two RX ports are
  needed. There is no explicit instance-to-UART field.
- `rxUpdateCheck()` polls both instances. `calculateRxChannelsAndUpdateFailsafe()`
  selects a valid instance by index priority, uses the per-receiver
  `failsafe_channel` + min/max window to mark an instance invalid, and applies
  a 200 ms anti-flap guard before a lower-priority instance may take over.
- Failsafe is raised only when every instance is invalid.
- Caveats in that tree: `protocolInstanceIndex` is declared but never assigned;
  3-instance macros exist but `MAX_RC_COUNT` is 2 and `rxRuntimeConfig_3` is
  absent. Treat it as an experimental reference, not finished code.

#### Project implementation (r73)

`main/rx` implements the useful semantics with an explicit binding:

- `rxRuntimeConfig` / `rxRuntimeConfig_2` and one `multi_rx_data_t` per
  instance; provider init sets `rcReadRawFn` / `rcFrameStatusFn` /
  `rcProcessFrameFn` (iNav 8.0.0 shape, no driver vtable).
- `rxApplyConfig()` collects the `FUNCTION_RX_SERIAL` ports from the resolved
  `portConfig_t` and binds instance 0 to the lowest identifier, instance 1 to
  the next. There is no `serialrx_uart_rx2` setting and no first-free-port
  lookup. `serialRxUart` is a legacy hint only.
- `receiver2_type != 0` plus a second RX port enables the back-up;
  `serialrx_provider_rx2` selects its provider (the setting reuses the
  `serialrx_provider` value table). `receiver2_type == 0` keeps the exact
  single-RX behaviour.
- `failsafe_channel` / `failsafe_min` / `failsafe_max` drive the primary
  instance and the `_rx2` names drive the back-up. The channel is zero-based
  like the fork, and the window marks an instance ineligible while its channel
  sits strictly inside `[min, max]`; the iNav defaults (channel 0, min = max =
  0) keep it inert. The settings persist through the parameter payload and do
  not change the storage version.
- Selection is index-priority with the fork's 200 ms anti-flap guard
  (`DELAY_5_HZ`); returning to the primary is immediate. All instances invalid
  publishes `valid == false` (global failsafe). Takeover never closes or
  reinitialises the other instance.
- iBUS shares one static decoder bound to `TARGET_IBUS_SLAVE_PORT`; only CRSF
  and S.BUS have demonstrated independent same-protocol state. The storage/PG
  plumbing for the three r74 settings predates the window parameters; the five
  appended failsafe window names are the only later parameter additions.
  `rx.c` reads every field through a weak `paramGet()` so the host RX tests can
  supply their own stub.
- Host ctest covers two CRSF instances (binding, takeover, anti-flap, return,
  re-takeover) and two S.BUS decoders. Hardware/HIL is pending.

`TARGET_MAX_RC_COUNT` is the only build switch. The RX layer defaults it to 1
and to 2 in host tests; a target with two RX ports must define it to 2.

`duplicateIsAllowed()` in `port_config.c` allows a repeated
`PORT_FUNCTION_SERIAL_RX` on distinct virtual ports. The three virtual runtime
ports (0, 1, 2) all have serial rows; port 2 maps to the target's third UART
(LP UART on C6, third HP UART on S3).


### 3.3 r71 host tool: exact maps and skips

`tools/inav_import.py` implements this policy as a host-only parser/validator/
exporter. Tests live in `tools/tests/` (unittest, no hardware). Run:

```bash
python3 -m unittest discover -s tools/tests -v
python3 tools/inav_import.py import dump.txt --script project.txt --report report.json
python3 tools/inav_import.py export project.txt --scope inav
```

The parameter names below are the only ones the tool may emit. A host test
cross-checks every emitted name against `main/config/param_defaults.c`, the
serial bits against `main/config/port_config.h` and the baud table against
`main/config/port_config.c`.

| iNav input | Local output | Rule |
|---|---|---|
| `aux <i> <pid> <ch> <start> <end>` | `aux <i> <pid> <ch> <start> <end>` | 12 local slots; permanent id must be in the local 11-box table; channel 0..11; range 900..2100 us with start < end; duplicate index rejects |
| `aux` with start == end | nothing | Inert iNav default entry, reported as skipped; the local slot is left untouched |
| `aux` index >= 12 | nothing | Inert entry skipped; a usable entry rejects (core) |
| `aux operator OR\|AND` | `aux operator OR\|AND` | Maps to `mode_operator` 0/1 |
| `smix <i> <servo> <src> <rate> <speed> <cond>` | `set mix_<servo>_src/rate/offset/reverse/neutral` | Only `src` 0..3 (stabilized roll/pitch/yaw/throttle) maps to the post-mode control axes; local rate is Q16.16 us, iNav 100 == 500 us; negative rate becomes `reverse=1` |
| `smix` target > 8 | nothing | Reported: the local 9-slot table cannot hold it |
| `smix` with `speed != 0` or `cond != -1` | nothing | Reported: the local rule has no speed/condition field; the rule is not applied |
| second `smix` rule for the same servo | nothing | Reported: the local mixer has one rule per output and cannot accumulate |
| `mmix <i> <throttle> <roll> <pitch> <yaw>` | `mmix ...` | Implemented; coefficients are integer thousandths (`1000` = `1.0`, `q16 = milli * 65536 / 1000`), not iNav's float; `mmix reset` clears the throttle row only |
| `logic <i> <en> <act> <op> <At> <Av> <Bt> <Bv> <flags>` | `logic ...` | 64 records; all field ranges from iNav master; emitted with a warning because the local `logic` CLI handler is a stub, records apply through MSP |
| `set fw_{p,i,d,ff}_{roll,pitch,yaw} = <0..255>` | `set pid_*` | Q16.16 = value * 65536 / 100; only the active profile (`profile <n>` sections, last selection wins) transfers; other profiles are reported |
| `set mc_*`, programming `pid ...` | nothing | Reported: no multicopter/programming PID bank |
| rate settings (`roll_rc_rate`, `rates_*`, expo, throttle curve) | nothing | Reported: this firmware has no rate/expo parameter |
| `serial <port> <mask> <msp> <gps> <telem> <periph>` | same, decimal mask | Virtual serial identifiers: `0`/`1`/`2` for the three runtime UARTs (the Configurator's three UART rows) and `20` for the read-only USB VCP; mask bits 0/1/6/9/13/18 (MSP, GPS, RX_SERIAL, TELEMETRY_IBUS, IBUS_MASTER on iNav UNUSED_1, ESCSERIAL); bit 9 is auxiliary with RX_SERIAL or standalone TELEMETRY_IBUS; bit 13 is CLI-only because the Configurator has no id 13; one primary per mask and per table; baud must be in the iNav table; port 2 is the third UART (LP UART on C6), a runtime port whose factory-default binding is MSP |
| `set serialrx_provider = <name>` | `set serialrx_provider = <local index>` | Local enum order is CRSF, IBUS, SBUS, JETIEXBUS (local values 0, 1, 2, 3); iNav table order is not reused numerically. JETIEXBUS local 3 maps to iNav/MSP value 5 (`MSP_FC_SERIALRX_JETIEXBUS`); numeric project input is a local enum index |
| `set serialrx_inverted = ON\|OFF` | nothing | Provider-fixed: SBUS is always inverted locally; CRSF/IBUS have no inversion setting; JETIEXBUS is non-inverted only (iNav `serialrx_inverted` default OFF), so inverted EX Bus is unsupported (deviation); mismatches are reported |
| `set receiver_type = ...` | nothing | Reported: local RX selection is FUNCTION_RX_SERIAL plus the provider |
| `map AERT...` | `set rx_map_0..3` | First four letters A/E/R/T; duplicates/non-AERT reject |
| `set failsafe_*`, `set rssi_channel` | same names | Only the local parameter ranges from `param_defaults.c`; `failsafe_procedure` also accepts LAND/DROP/RTH/NONE |
| `feature LED_STRIP` / `feature -LED_STRIP` | `set feature_led_strip = 1/0` | Last occurrence wins, as iNav's dump disables then enables |
| other iNav `feature` names | nothing | Reported: no local feature bit |
| `feature BEEPER` / `feature STATUS_LED` | `set feature_beeper` / `set feature_status_led` | Mapped to the project extension parameter, reported as a project extension; not an iNav feature bit |
| `set feature_beeper/feature_status_led/beeper_pin` | same, with warning | Project extensions only; `feature_beeper=1` with `beeper_pin=255` rejects |
| `set receiver2_type/serialrx_provider_rx2/failsafe_channel_rx2` | same, with warning | r73 fork extension, not iNav 8.0.0 |
| `resource`, `timer`, `dma`, `timer_output_mode` | nothing | P3 platform lines; every line is reported |
| `led`, `color` | `led`, `color` | Implemented; the config chunk order follows `ledstrip.c` |
| `mode_color` | nothing | No local CLI surface — still `cmdStub` (`console.c:214`); the effect engine's default colour table is not the `mode_color` surface |
| `set magzero_x/y/z` / `maggain_x/y/z` | same | Imported verbatim as I16 raw counts; `magzero` -32768..32767, `maggain` 1..32767 (1024 unity) |
| `calib`, `set acczero_*/accgain_*/gyrozero_*`, sensor `*_hardware`, `i2c_speed` | nothing | Accel/gyro/hardware migration is out of scope; reported |
| other known iNav commands (`gvar`, `adjrange`, `rxrange`, `osd_*`, `wp`, `beeper`, `blackbox`, `flash_*`, ...) | nothing | Reported with a reason |
| unknown command | nothing | Reported; no default is applied |
| unknown member of a core setting family | nothing | Rejects the whole core transaction (no guessed local name) |

Core atomicity: any `rejected` diagnostic makes `ok=false`, `exit_code=2` and
`script=null`; no partial script is written. Valid-but-unsupported constructs
are `skipped`, not rejected, and always appear in the report.

Known local gaps the tool must not paper over:

- `mmix` uses integer thousandths; iNav's `cliMotorMix` parses floats.
- The `logic` CLI handler is a stub (records are stored, MSP is the apply path).
- There is no rate/expo parameter table; only PID gains transfer.
- The local `mix_*` table is one axis rule per output, not a motor mixer.
- `serial` has no inversion field; inversion is fixed by the provider.
- The local `feature` CLI handler is still `cmdStub` (`console.c:226`); the
  importer therefore expresses `feature BEEPER` / `feature STATUS_LED` through
  the project extension parameters, not through the command.

## 4. Project CLI extensions

Names are reserved with the `plat_` prefix so they cannot collide with an iNav
setting:

- `plat_led_strip_enable`, `plat_led_strip_pin`
- `plat_status_led_enable`, `plat_status_led_pin`
- `plat_beeper_enable`, `plat_beeper_pin`
- `plat_uart<N>_pins` (physical pin selection; function/baud/inversion belong to `serial`)
- `plat_pwm_pins` / the resolved free-pin list

BEEPER and the indicator LED are TARGET features in stock iNav. In this project
they may be promoted to configuration features (r70), but that is explicitly a
project extension and must be documented as a deviation. WS2812 strip enable is
an iNav feature (`FEATURE_LED_STRIP`); disabling it may return GPIO8 to the PWM
pool. Pin/feature changes take effect after save/reboot and are not applied
while armed.

## 5. Import algorithm

1. Detect the iNav version header. iNav 8.0.0 is the baseline; unknown
   versions are parsed only in a best-effort mode and are reported.
2. Parse commands into typed records; reject malformed core records.
3. Build the core transaction (P0/P1). Validate PWM count, UART binding,
   profile count and feature availability against the target capability.
4. Apply the core transaction atomically. If any core item is invalid, apply
   nothing.
5. Apply optional/platform items only when supported; record every skip and
   rejection. No silent defaults.
6. Save once. Reboot if a pin or target-feature change was applied.
7. Emit a machine-readable report: applied, skipped, rejected, reason.

## 6. Export

`tools/inav_import.py export <project.txt> --scope inav|project` implements the
two forms:

- `--scope inav` (default): only iNav-compatible lines (PID as `fw_*`, `aux`,
  `smix`, `logic`, `serial`, `feature LED_STRIP`, `map`, failsafe/`rx` settings).
  Project-only settings are written as `# set name = value` comments so an iNav
  Configurator can load the file.
- `--scope project`: the same core block plus a clearly marked
  `# PROJECT-ONLY EXTENSIONS` block with real `set feature_beeper`,
  `set feature_status_led`, `set beeper_pin`, `set receiver2_type`,
  `set serialrx_provider_rx2`, `set failsafe_channel_rx2` lines. The importer
  reads that block back, which makes parser -> exporter -> parser round trips
  preserve project settings.
- The exporter never emits an iNav command that the current target cannot
  honour. Mixer `offset`/`neutral` differences that iNav smix cannot express are
  emitted as `# PROJECT-ONLY mixer field:` comments.
- The exporter emits iNav PID values as `fw_*` integers (local Q16 gain / 100),
  so the 0..255 range round-trips exactly.

## 7. Non-goals

- Full iNav feature parity, binary blob import, or runtime protocol switching.
- Accel/gyro calibration and sensor-hardware migration (MAG raw
  `magzero`/`maggain` is imported; CLI prints it as an I16 integer and `save`
  persists it).
- OSD hardware emulation or LED modes without the hardware.
- STM32 timer/DMA/resource parity on ESP32.

## 8. Acceptance

Implemented by `tools/tests/test_inav_import.py` (65 host tests, unittest):

- Parse/validate the fixed-wing sample in `tools/tests/data/`, including `aux`,
  `smix`, `mmix`, `logic`, `serial`, `feature`, PID profile sections, STM32
  `resource`/`timer`/`dma` lines, LED records and calibration settings.
- Round-trip core settings parser -> exporter -> parser: aux, smix, logic,
  serial mask/bauds, active-profile PID and `feature LED_STRIP` survive.
- Round-trip `--scope project` and preserve the r70/r73 project extensions.
- Import C6 and STM32 project fixtures; platform lines are reported while core
  settings transfer.
- Invalid, duplicate and out-of-range core records reject the whole transaction
  with an empty script.
- Surface cross-checks pin the emitted names/bits/bauds/counts to
  `param_defaults.c`, `port_config.h`, `port_config.c`, `rc_modes.h`,
  `mixer.h` and `logic_conditions.h`.
- Unsupported hardware features produce a report, never a fake success.
- Host tests only; no hardware claim without HIL.

## 9. Consequences

- r65b restores the LED strip feature and its configuration.
- r72 makes UART function/baud/inversion a runtime binding; the build-time
  target supplies defaults and pin capabilities only.
- r68 binds SBUS on the four-UART target.
- r69 reclaims free UART/I2C/WS2812 pins for PWM in the iNav style.
- r70 is the explicit project extension that makes BEEPER and the indicator LED
  configurable; it is not part of the iNav-compatible core.
- r71 adds the host importer/exporter. It changes no firmware behaviour and adds
  no parameter; the project script it emits uses the existing `aux`, `serial`,
  `logic` and `set` grammar exactly as `main/cli/console.c` accepts it.
