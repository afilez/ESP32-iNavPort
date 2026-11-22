> Historical record. Superseded; not a current source.

# FC Repair Plan — 2026-11-07

Status: active. Read-only audits completed for UART, HIL, OSD, system messages,
QMC5883P and the fixed-wing control/navigation review is tracked separately.
This document is the correction/acceptance source for the current work; it
does not replace the component docs or the iNav references.

## 0. Provenance

The reference is the local **iNav 8.0.0** tree at
`/home/felix/Downloads/inav` and the **iNav Configurator 8.0.1** tree at
`/home/felix/Downloads/inav-configurator`. Every behavioral claim below must
carry a source location before code is changed. If a source is missing, the
item stays `UNRESOLVED`; it is not invented.

Corrections to earlier assumptions:

- ESP32-C6 PWM has **no pin-to-timer mapping**. The GPIO is output routing; the
  LEDC channel selects one of four timers and the MCPWM channel selects an
  operator/timer. Timer groups are derived from channel and base frequency.
- C6 has **two HP UARTs + one LP UART**, not three HP UARTs. UART2 is not a
  physical C6 resource; logical port 2 stays unavailable.
- The LP UART TX pad exists (GPIO5), but the **software TX path is not
  implemented** and `TARGET_LP_UART_TX_ENABLE` is 0. A configured pad is not a
  working transmitter.
- iNav 8.0.0 has **no OSD system-message queue** and no `osdSetMessage` /
  `osdAddMessage` symbols. `osdGetSystemMessage()` derives messages on demand
  from current state.
- `FUNCTION_ESCSERIAL` is **ESC telemetry**, not IBUS master/ESC-bus. The
  current project aliases `SERIAL_FUNCTION_ESCSERIAL` to
  `PORT_FUNCTION_IBUS_ESC`; that is a wrong model and must not be preserved.
- The QMC5883P CTRL1/CTRL2/scale values currently in the driver match the
  Rev E datasheet. Do not "fix" 0x99/0x0C/15000 blindly; the observed defect is
  in the read/health/MSP path.

## 1. Requirement matrix

| ID | Contract | Current state | Primary evidence |
|---|---|---|---|
| U1 | Three agreed UART resources, fixed pins, runtime function, independent half/full duplex | PARTIAL | `main/config/port_config.h:30`, `main/config/port_config.c:426`, `main/uart/uart_manager.c:409` |
| U2 | Any available UART may be selected as receiver input | PARTIAL/WRONG | `main/rx/rx.h:49`, `main/config/port_config.c:454`, `main/rx/rx.c` |
| U3 | Two serial-RX instances, same or different protocol | WRONG | `main/config/port_config.c:454` rejects duplicate RX; `TARGET_MAX_RC_COUNT` defaults to 1 |
| U4 | GNSS may use any available UART | PARTIAL | `main/nav/gnss_uart.c` finds the first GNSS usage; LP port 3 is fixed MSP and LP TX is absent |
| U5 | MSP airspeed may use any available UART | PARTIAL | MSP function works on ports 0/1/3, but only one MSP UART is accepted |
| U6 | IBUS master may use any receiver-capable UART | WRONG | `ibusEscProcess()` is never called; `ibus_master` is target-gated and uses `TARGET_IBUS_PORT` |
| U7 | iNav-standard ESC_SENSOR telemetry | WRONG/MISSING | `SERIAL_FUNCTION_ESCSERIAL` maps to IBUS ESC; no BLHeli 10-byte parser or CRC8 |
| U8 | MSP on USB and multiple arbitrary UARTs | PARTIAL | USB console MSP works; duplicate MSP is rejected by `validateSerialConfig()` |
| F1 | Fixed-wing STAB/ANGLE/HORIZON closed loop | REVIEW | `main/control/control.c`; HIL-specific defects H1/H2 affect it |
| F2 | Fixed-wing navigation completeness | REVIEW | `main/nav/*`, `docs/fc/port-deviations.md` |
| H1 | HIL attitude can be observed and held in STAB | WRONG | `main/attitude/attitude.c:411`, `main/attitude/mahony.c:116` |
| H2 | HIL can run without starving/corrupting USB MSP | WRONG | `main/cli/console.c:4243`, `esp32c6/hal_console.c:38-51` |
| H3 | HIL lifecycle distinguishes reset, timeout and disarm | PARTIAL | `main/fc/hil.c:32`, `main/protocol/msp/msp_fc.c:3495-3503` |
| H4 | HIL has an in-band input/output diagnostic | MISSING | `main/protocol/msp/msp_fc.c:3579-3598` writes a zero debug word |
| H5 | HIL does not drive real outputs | PARTIAL | `main/fc_main.c:643` bypasses `rcOutputWriteChannel()` |
| O1 | OSD yaw/roll/pitch elements render | PARTIAL | `main/osd/osd.c:384-395`; defaults hide them at `main/osd/osd_layouts.c:33-37` |
| O2 | OSD layout preview maps the correct item | REVIEW | `main/protocol/msp/msp_fc.c:3976-4034`; Configurator `tabs/osd.js` |
| O3 | SYSTEM MESSAGE is rendered | WRONG | `main/osd/osd.c:423-424` has no `case OSD_MESSAGES`; `osd_layouts.c` leaves it hidden |
| Q1 | QMC5883P values visible in Configurator | WRONG | `main/protocol/msp/msp_fc.c:1034-1035` sends zero mag |
| Q2 | QMC5883P survives a DRDY miss | WRONG | `main/sensors/sensor_bus.c:878-881`, `main/sensors/mag.c:246` latch `healthy=false` |
| Q3 | QMC5883P scale/axis is correct | FIXED | QMC5883P 2 G / 15000 LSB/G unchanged; QMC5883L 8 G corrected to 3000 LSB/G and HMC5883L 1.3 Ga to 1090 LSB/G (2026-11-11) |

## 2. UART / serial model

### U1a — Per-port serial configuration

Current `serialConfig` stores one function mask and four baud indices per port,
but not a provider or duplex mode. `serialApplyConfig()` uses the resolved
view; `serialOpen()` returns an already-open slot without reconfiguring the
frame/baud (`main/uart/serial_port.c:94`). This makes a second RX port with a
different protocol silently use the first protocol's framing.

Required:

- Add per-port provider and duplex (full / RX-only unidirectional) to the
  runtime/persisted model **only after** confirming the iNav wire shape.
- Do not infer provider from a global `serialrx_provider` when two RX ports are
  configured.
- Make `serialOpen()` compare and reconfigure baud/frame/inversion when the
  slot is already open, or close first.

### U1b — Validation and iNav parity

iNav 8.0 `isSerialConfigValid()` (`src/main/io/serial.c:294-336`) checks
only the per-port bit count, the allowed sharing combinations, and that there
is at least one MSP port (maximum `MAX_MSP_PORT_COUNT`). It does **not**
require a serial-RX port, and it does not reject duplicate RX/GNSS the way the
earlier local rule did.

The local `No port is bound to SERIAL_RX` rejection was an invention. It made
the Configurator's port-role save fail whenever the only RX role was removed
or moved. It has been removed; no-RX is now a runtime "receiver unavailable"
condition, not a configuration-save failure.

Current local rules:

- Allow more than one MSP UART (bounded by `MAX_MSP_PORT_COUNT`; VCP row 0 is
  fixed MSP).
- Allow two `SERIAL_RX` ports, same or different provider.
- Do not require an RX port for a valid table.
- Keep one primary mask per port; only implemented sharing bits are accepted.
- Keep the VCP row fixed MSP/115200 and non-physical.
- Keep the project's capability limit: functions with no local consumer are
  still rejected rather than silently stored.

### U1c — LP UART

Current facts:

- Port 3 is fixed to MSP by `PORT_CFG_LP_MSP` and is not writable.
- `lpMspInitPins()` can configure TX GPIO5, but `serialPlatformWrite()` returns
  0 for `identifier >= UART_PORT_LP`; `uartWriteIBUSPort()` also returns 0.
- The LP baud is hard-coded to `TARGET_LP_UART_BAUD` (115200).
- `TARGET_LP_UART_TX_ENABLE` is 0.

Required before claiming three full-duplex UARTs:

1. Implement the LP UART TX path, including FIFO-full/short-write handling.
2. Pass the requested baud/frame to the LP path instead of the fixed 115200.
3. Remove the fixed port-3 MSP restriction and make port 3 a normal runtime
   port, preserving the default MSP airspeed request.
4. Set `TARGET_LP_UART_TX_ENABLE=1` only after the write path and tests pass.

### U1d — GNSS / MSP airspeed / IBUS

- GNSS: bind through `serialFindFirstByFunction(PORT_FUNCTION_GNSS)` and use the
  port's actual baud/TX; no target-bound accessor. LP support depends on U1c.
- MSP airspeed: it is the existing MSP function, not a second protocol. Keep
  the sensor-message dispatch but verify the port is the one selected by the
  new per-port model.
- IBUS master:
  - `ibusEscProcess()` must be called from the scheduler; it is currently dead.
  - `ibus_master` must use a runtime port, not `TARGET_IBUS_PORT`.
  - Define which iNav function owns the IBUS chain; do not reuse
    `FUNCTION_ESCSERIAL`.

### U1e — ESC_SENSOR

Implement the iNav BLHeli/KISS telemetry shape:

- `FUNCTION_ESCSERIAL`, 115200, RX unidirectional, no TX.
- 10-byte frame, CRC8, temperature/voltage/current/consumption/RPM.
- 5 s startup delay, 50 ms request timeout, data age limit.
- Feed battery voltage/current and the telemetry surfaces that iNav feeds.
- Remove `SERIAL_FUNCTION_ESCSERIAL -> PORT_FUNCTION_IBUS_ESC` and the
  `IBUS_ESC` provider alias.

The current `ibusEscGetVoltage()` consumer is an IBUS EXTV voltage sensor, not
ESC telemetry; it must not be presented as ESC_SENSOR.

## 3. HIL diagnosis and fixes

HIL manual testing is last. Code and host tests come first.

### H1 — Attitude dt / truth

- `attitudeUpdate()` clamps any `dtUs > 10 ms` to 2 ms
  (`main/attitude/attitude.c:411`); `mahonyUpdate()` repeats the clamp
  (`main/attitude/mahony.c:116`). At a 25 ms plugin cadence the quaternion
  integrates only 2 ms per sample, approximately 12.5x slow. This alone can
  prevent STAB from holding level.
- Fix: use the actual HIL dt or a HIL-specific valid range; keep the hardware
  path's anti-glitch clamp.
- The injected roll/pitch/yaw at MSP payload offset 26 are ignored; the code
  always consumes 6 bytes and runs Mahony on accel/gyro. Add the
  `HITL_USE_IMU` branch: use injected truth when the flag is clear, and only
  run Mahony when the flag requests it.

### H2 — USB console throughput and blocking

- `consoleProcess()` reads 32 bytes per 10 ms control slot
  (`main/cli/console.c:4243`); a 67-byte HIL request needs three slots
  (30 ms), and 60 FPS needs ~4 KB/s while the path provides 3.2 KB/s. Increase
  the drain batch (design says >=128 bytes) or drain until empty.
- `halConsoleWrite()` loops 64-byte chunks with a 20 ms timeout
  (`esp32c6/hal_console.c:38-51`); a 424-byte HIL reply can block the control
  slot for up to ~140 ms. Use a non-blocking HIL write path, drop incomplete
  replies, and count the drops.
- Do not let console logs interleave with HIL MSP frames; mute or count them
  during HIL.

### H3 — Session lifecycle

- `HIL_SAMPLE_TIMEOUT_MS` is 200 ms (`main/fc/hil.h:32`), while the design
  calls for a shorter exit timeout. Implement an explicit HIL timeout in a
  periodic slot; on timeout clear/invalidate, force disarm/rearm latch and
  stop HIL output.
- `handleSimulator()` rejects a non-version-2 frame before `hilSetActive()`
  (`main/protocol/msp/msp_fc.c:3495-3503`), so a version-1/flags-0 disconnect
  never exits HIL. Treat it as an exit.
- When HIL is active but samples are stale, sensor accessors must not silently
  fall back to the physical IMU; report the source explicitly.

### H4 — Debug word

`reply[9..12]` is always zero. Encode the designed debug word: output mode,
attitude valid, IMU fresh, failsafe, rearm-required, plus a rotating diagnostic
index. This is the zero-wire-change observation path.

### H5 — Output suppression

`controlMotorOutputs()` calls `pwmOutputSetSlotUs()` directly
(`main/fc_main.c:643`), bypassing the HIL early return in
`rcOutputWriteChannel()`. On a board with a motor slot this can drive a real
ESC during HIL and can cause current/brownout. Suppress both servo and motor
paths when HIL is active; test `halPwmSetPulseUs` call count is zero.

### H6 — Reset evidence

- The boot banner prints the reset reason but does not persist it
  (`main/fc_main.c:1244-1271`, `esp32c6/hal_console.c:55-58`).
- `MSP2_INAV_MISC2` on-time resets only on a real reboot; the flight-time field
  is not a reliable FC reset signal. Add a persistent boot record: boot count,
  reset reason, last on-time, minimum free stack, last HIL counters. Read it
  after the session.
- Distinguish real reset (`RESET: usb (11)`, brownout, panic/WDT) from HIL
  timeout or disarm. Opening the USB-Serial/JTAG port can itself reset the C6
  (`docs/fc/uart-use-cases.md:258`); do not attribute that to the flight loop.

## 4. OSD / SYSTEM MESSAGE

### O1 — Element renderer and defaults

- `OSD_MESSAGES` is index 30 and has no `case`; `renderItem()` falls through to
  `default` (`main/osd/osd.c:423-424`).
- The factory layout leaves it at 0 (hidden); iNav sets
  `OSD_POS(1, 13) | OSD_VISIBLE_FLAG`. Roll/pitch/heading defaults are also
  hidden (`main/osd/osd_layouts.c:33-37`), so the Configurator may show no
  preview until placed.
- The renderer is only invoked from `writeSimulatorOsd()`; there is no
  periodic OSD render. Tests must call `osdRender()` explicitly.
- Add the missing renderer cases and make the factory defaults match iNav
  without silently migrating existing stored layouts.

### O2 — Layout preview aliasing

Inspect the exact `MSP2_INAV_OSD_LAYOUTS` request/response shape and
`MSP_OSD_CONFIG` offsets against Configurator `OSD.msp.encodeLayoutItem` and
`decodeLayout`. The read path treats an item as `u16` (`payload[1..2]`), while
the setter treats the item as `u8` and the position as `u16`
(`payload[1]` + `payload[2..3]`). Confirm the Configurator's request form and
remove the mismatch. This is the leading candidate for "multiple previews
modify the same element".

### O3 — System messages

iNav 8.0 derives messages on demand; there is no queue. Minimal implementation:

1. Add `OSD_MESSAGE_LENGTH 28` and a `osdSystemMessage()`/format helper.
2. Add `case OSD_MESSAGES` using a 28-char buffer; center the current message.
3. Add the iNav default position `(1, 13)` with visible flag.
4. Derive messages from available state: failsafe, rearm-required,
   BOXFAILSAFE, emergency landing/autoland, nav mode, mission loaded. Do not
   add a persistent queue or an event log; arm/disarm splash screens are a
   separate iNav feature and are out of scope.
5. Add tests for default visibility, centering/padding, hidden layout, and
   failsafe/rearm text.

## 5. QMC5883P

### Q1 — MSP visibility

`writeRawImu()` hard-codes the three magnetometer fields to zero
(`main/protocol/msp/msp_fc.c:1034-1035`). The Configurator Sensors tab divides
these bytes by 1090, so the displayed value is always 0. Add a weak
`mspFcSnapshotMag()` (or equivalent) and publish a scaled sample. The correct
target domain is about 1090 units per Gauss, matching the Configurator;
q15 (32768/G) must not be copied raw.

### Q2 — Health latch

`magService()` sets `dev.healthy=false` on any read failure
(`main/sensors/sensor_bus.c:878-881`), and `magReadDevice()` refuses all future
reads while unhealthy (`main/sensors/mag.c:246`). A single DRDY-not-ready (the
first poll can race the first 10 ms conversion) kills the compass until reboot.
A transient failure must count an error and recover; only init failure should
latch.

### Q3 — Scale and axes

- QMC5883P CTRL1 0x99, CTRL2 0x0C, 2 G / 15000 LSB/G, ID 0x80, address 0x2C
  match the datasheet; keep them.
- Verify whether the 0x29 axis-sign register needs the documented 0x06 value
  for the board's expected axis convention.
- The separate QMC5883L path now uses the datasheet `3000 LSB/G` for its
  configured 8 G range, and the HMC5883L path uses `1090 LSB/G` for its
  configured 1.3 Ga range. The `compass_qmc5883l.c` sibling also writes the
  same 8 G CTRL1 value (`0x1D`). QMC5883P stays 2 G / 15000 LSB/G; this audit
  item is corrected without changing the P driver.

## 6. Fixed-wing control and navigation review

The control path exists: STAB/NAV cascade, fixed-wing PIFF, coordinated turn,
limits and failsafe. The review must compare each to iNav and record declared
deviations, not add new features. Known review points:

- HIL dt/truth/validity defects above directly invalidate STAB evidence.
- Nav: NMEA and UBX config paths; UBX parser is not implemented and autobaud is
  not implemented (`main/nav/gnss_uart.c:175`, `main/nav/ubx_cfg.c:654`).
- `docs/fc/port-deviations.md` P10 lists known fixed-wing/nav deviations
  (no AGL/rangefinder, landing disarm, 2D hold, etc.); do not treat those as
  new requirements without a user decision.
- Produce a per-mode matrix: MANUAL, STAB/ANGLE/HORIZON, NAV WP/RTH/LOITER/
  LAND/LAUNCH, failsafe; mark algorithm evidence vs HIL-only evidence.

### 6.1 Review result (current tree)

| Area | Present | Declared gap / risk |
|---|---|---|
| MANUAL | RC -> mixer -> PWM, manual-first defaults | HIL RC source must be a real receiver; the X-Plane plugin does not inject RC |
| STAB / ANGLE / HORIZON | fixed-wing PIFF, level trim, coordinated turn, limits, PID reset paths | HIL truth/dt/validity defects above were invalidating evidence; now code-fixed, not yet bench-proven |
| NAV WP / RTH / LOITER | `nav.c` four-state FSM, waypoint advance, home/RTH, loiter, GNSS-loss fallback | no separate NAV_POSHOLD / NAV_ALTHOLD state; N6 altitude hold is described as not implemented in this generation; mission/altitude behavior must be reviewed mode by mode |
| LAND / AUTOLAND / EMERGENCY | `fw_autoland`, `fw_emergency`, landing detector | no real landing disarm (`nav_auto_disarm_delay` only extends detection); AGL/rangefinder absent |
| LAUNCH | `fw_launch` | HIL/bench evidence only; no flight claim |
| GNSS | NMEA parser, UBX configuration, position/waypoint | UBX parser not implemented; autobaud not implemented (`gnss_uart.c:175`, `ubx_cfg.c:654`) |
| Failsafe | O4 parameters/state, output override | HIL/arming interaction needs the manual test |
| Evidence | host/SIL tests and component docs | HIL evidence is incomplete; do not claim flight readiness |

The fixed-wing review must not add modes or parameters that iNav does not have.
If a gap is an iNav feature that the user wants, it needs a separate explicit
requirement; otherwise record it as a declared deviation.

## 7. Implementation snapshot

Done in the current tree (host/IDF verified, not hardware-proven):

- U1a–U1e: two RX instances, multiple MSP ports, no-RX MSP-only config, LP
  UART TX ring and runtime port 3, ESC_SENSOR decoder/battery consumer, IBUS
  ESC periodic call.
- H1–H5: HIL truth, HIL dt/freshness, 128-byte console drain, non-blocking HIL
  reply, 100 ms HIL timeout/disconnect, disarm/rearm on HIL exit, full
  servo+motor output suppression, HIL debug word.
- O1–O3: OSD layout copy/active layout, SYSTEM MESSAGE renderer and default.
- Q1–Q3: QMC5883P MSP exposure, transient-failure recovery, verified 0x29
  axis-sign init.
- F1–F2: review matrix above; no new nav modes or invented parameters.

Still open:

- H6 persistent boot/reset record (boot count, reset reason, last on-time,
  minimum stack, HIL counters) and the second-MSP/UDP observation workflow.
- Generic per-port half/full-duplex selection (ESC telemetry is RX-only and LP
  is now full-duplex, but there is no user-facing per-port duplex control).
- Generic `ibusMaster` remains target-gated; `ibusEscProcess` is wired.
- Hardware verification: LP TX/GPIO5, ESC telemetry wire, SBUS inversion,
  multi-UART simultaneous traffic, HIL reset cause and flight evidence.
- Manual HIL is last; do not claim it from host tests.

## 8. Execution order

1. **U1a–U1d** serial model and LP TX; tests.
2. **U1e–U1f** ESC_SENSOR and IBUS master.
3. **H1–H5** HIL code fixes and host tests.
4. **O1–O3** OSD and system messages.
5. **Q1–Q3** QMC5883P.
6. **F1–F2** fixed-wing/nav review and corrections.
7. **H6** reset record, then manual HIL last.

Each gate: `tools/target.sh test`, `tools/verify.sh`, `git diff --check`, and
FC IDF build. No commit/push/checkout.

## 9. Non-goals and forbidden inventions

- Do not add a third HP UART or claim UART2 exists on C6.
- Do not claim LP full duplex on hardware until the LP TX ring and GPIO5 are
  bench-verified; the host/IDF path is implemented, not hardware-proven.
- Do not add an OSD message queue; iNav 8.0 has none.
- Do not reuse `FUNCTION_ESCSERIAL` for IBUS.
- Do not change QMC5883P 0x99/0x0C/15000 without a datasheet contradiction.
- Do not treat Configurator preview placeholders as firmware capability.
- Do not silently migrate existing persisted OSD layouts or serial tables.
