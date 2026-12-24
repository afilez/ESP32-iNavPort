> Historical record. Superseded; not a current source.

# Remaining Issues Repair Plan — 2026-11-08

> **For agentic workers:** execute one work package per task copy; do not merge
> a package until its focused tests and `tools/verify.sh` pass. Do not push.

**Goal:** Fix the eight issue groups recorded in `docs/fc/fix-list.md`
(`OPEN-028`..`OPEN-034`, including `OPEN-033a`..`d`) without collapsing
independent causes into one boolean or one port assumption.

**Architecture:** Split by owner and file boundary. The RX/failsafe chain is
serial because it owns `main/fc_main.c`, `main/rc/failsafe.*`, `main/rx/*`,
`main/control/control.c` and `main/rc/rc_output.c`. The Mission and sensor
calibration packages share `main/protocol/msp/msp_fc.c` and therefore cannot
edit it concurrently. Auto Tune, CLI and IBUS telemetry are otherwise
file-disjoint and can run in parallel. RTH quality is evidence-first: do not
change navigation gains until the NAV setpoint and estimator are captured.

**Tech stack:** C11, ESP-IDF, host Unity/CTest, iNav 8.0 local reference
(`/home/felix/Downloads/inav`), Configurator 8.0.1.

## Global Constraints

- Every reference behavior must cite local iNav 8.0 source. An unsupported
  behavior is `UNKNOWN`, not a design rule.
- Receiver failsafe is not an IBUS-only concept. iNav's generic pulse validity
  (`src/main/rx/rx.c:237-240`, `:715-725`) applies across serial protocols;
  `failsafe_channel` is `USE_MULTI_RX` (`settings.yaml:786-806`), not a primary
  receiver failsafe setting.
- Keep `main/` platform-independent; no new direct UART/I2C includes.
- Preserve data and logic integrity. No "safe fallback" invented outside iNav.
- No git push. Do not commit a task until its acceptance gate passes.
- Hardware-only claims require board or HIL evidence. Host tests alone are
  labelled `host-tested`, not `verified`.

## Work Packages

| ID | Issue | Deliverable | Files (owner) | Depends on | Parallel |
|---|---|---|---|---|---|
| WP-01 | OPEN-028 | Auto Tune OSD active message; state/restart behavior aligned to iNav; math audit with vectors | `main/osd/osd.c`, `main/control/pid_autotune.*`, `test/spec/test_osd.c`, `test/spec/test_control.c` | none | Wave 1 |
| WP-02 | OPEN-029 | RTH quality evidence package; no gain change without data | `main/fc_main.c` diagnostics, `main/nav/*`, `test/spec/test_nav.c`, HIL log | WP-07b/c | Wave 3 |
| WP-03 | OPEN-030 | Configurator Mission Controller capture + missing MSP surface; HIL WP mission | `main/protocol/msp/msp_fc.c`, `main/nav/mission.*`, `main/nav/waypoint.*`, `test/spec/test_msp_fc.c` | capture | Wave 2 |
| WP-04 | OPEN-031 | CLI works on every runtime MSP port, not only USB VCP | `main/cli/console.*`, `main/protocol/msp/msp_serial.*`, `test/spec/test_console.c`, `test/spec/test_msp_serial.c` | none | Wave 1 |
| WP-05 | OPEN-032 | IBUS telemetry loss/rate diagnosis and fix; receiver polling evidence | `main/bridge/ibus_telemetry.c`, `main/protocol/ibus/ibus_slave.*`, `test/spec/test_rx_ibus.c` | capture | Wave 1 |
| WP-06a | OPEN-033a | Six-face accel calibration completes and persists | `main/sensors/calibration.*`, `main/protocol/msp/msp_fc.c` calibration only, tests | none | Wave 1 (calibration files) |
| WP-06b | OPEN-033b | Mag calibration `saveConfigAndNotify`/persistence parity | `main/sensors/calibration.c`, `main/sensors/mag_cal.*`, tests | none | Wave 1 (sensor files) |
| WP-06c | OPEN-033c | Baro pressure/altitude MSP scaling and visible response | `main/protocol/msp/msp_fc.c`, `main/sensors/sensor_bus.c`, `main/sensors/baro_*`, tests | WP-03 releases `msp_fc.c` | Wave 2 |
| WP-06d | OPEN-033d | Airspeed PT1 filter decision/implementation after raw-noise capture | `main/protocol/msp/msp_sensor.*`, bridge airspeed tests | noise capture | Wave 1 (sensor file) |
| WP-07a | OPEN-034 | Generic receiver pulse validity + invalid-pulse expiry; source tag | `main/rx/rx.*`, `main/rx/rx_ibus.c`, `main/rx/rx_sbus.c`, `main/rx/rx_crsf.c`, `test/spec/test_rx*.c` | none | Wave 1 |
| WP-07b | OPEN-034 | Procedure dispatch: LAND/DROP/RTH/NONE, min-distance, off-delay, stick recovery | `main/rc/failsafe.*`, `main/fc_main.c`, `main/control/control.c`, `main/rc/rc_output.c`, tests | WP-07a | Wave 2/3 |
| WP-07c | OPEN-034 | RTH requester/owner: RC-mode RTH vs failsafe RTH; OSD/state recording | `main/fc_main.c`, `main/nav/nav.*`, `main/osd/osd.c`, tests | WP-07b | Wave 3 |

## Parallel Schedule

### Wave 1 — independent edits

Run these in parallel only after each task copy has its own file list. No two
Wave-1 task copies may edit the same file.

- **WP-01 Auto Tune** — `main/control/pid_autotune.*`, `main/osd/osd.c`.
- **WP-04 CLI** — `main/cli/console.*`, `main/protocol/msp/msp_serial.*`.
  Do not touch `main/fc_main.c`; attach the UART CLI from the MSP port service.
- **WP-05 IBUS telemetry** — `main/bridge/ibus_telemetry.c`,
  `main/protocol/ibus/ibus_slave.*`.
- **WP-06a/WP-06b** — calibration files only.
- **WP-06d** — `main/protocol/msp/msp_sensor.*` only.
- **WP-07a** — RX files only. This is the prerequisite for the failsafe
  procedure work.

### Wave 2 — shared `msp_fc.c` / `fc_main.c`

- **WP-03 Mission** owns `main/protocol/msp/msp_fc.c` first.
- **WP-06c Baro** follows WP-03; it may edit the same file only after WP-03 is
  merged or its `msp_fc.c` hunk is rebased.
- **WP-07b Failsafe procedure** owns `main/fc_main.c`,
  `main/control/control.c`, `main/rc/rc_output.c`.
- **WP-04** must not edit `main/fc_main.c`; if its integration needs a call
  site, defer that one hunk to WP-07b's owner.

### Wave 3 — evidence and precedence

- **WP-07c** RTH ownership after WP-07b.
- **WP-02** RTH quality only after WP-07b/c; capture first, then compare with
  iNav `navigation.c:576-740` and `navigation_fixedwing.c`.
- Mission HIL waypoint run after WP-03.
- Board/HIL evidence for WP-06a/b/c and WP-05 after host tests.

## Shared-file Queue

| File | Owner | Rule |
|---|---|---|
| `main/fc_main.c` | WP-07b | No other Wave-1 task edits it. |
| `main/protocol/msp/msp_fc.c` | WP-03 | WP-06c edits after WP-03; WP-06a calibration hunk is restricted to the calibration command block. |
| `main/control/control.c` | WP-07b | WP-01 does not change it; autotune math stays in `pid_autotune.c`. |
| `main/rc/failsafe.*` | WP-07 | Single owner; WP-04 and WP-05 do not touch it. |
| `main/rx/*` | WP-07a | Single owner; CLI/IBUS tasks do not edit it. |
| `test/CMakeLists.txt` | integration owner | Add only after source targets exist; avoid four concurrent edits. |

## Acceptance Gates

Each WP must run its focused tests plus the full host suite:

```sh
ctest --test-dir test/build --output-on-failure
```

The integration owner then runs:

```sh
tools/verify.sh
idf.py -D SDKCONFIG=sdkconfig.fc_c6_gy87 build
```

Hardware/HIL evidence is separate:

- WP-01: OSD shows `(AUTOTUNE)`; switch on/off restarts; before/after PID
  values captured.
- WP-03: Configurator Mission Controller opens; upload/download/save/reload;
  HIL waypoint mission.
- WP-04: `#` CLI works on the third virtual UART and LP while USB VCP remains functional.
- WP-05: receiver request/response timestamps; lost addresses identified.
- WP-06a: six faces complete; `MSP_CALIBRATION_DATA` masks; reboot persistence.
- WP-06b: mag parameters survive `MSP_EEPROM_WRITE` + reboot.
- WP-06c: Configurator Sensor page visibly responds to pressure change.
- WP-06d: raw noise and step response before/after PT1.
- WP-07a/b/c: source, procedure, requester, output/NAV mode, OSD and PWM for
  each of LAND/DROP/RTH/NONE and both RTH requesters.

## iNav Provenance Anchors

- Auto Tune: `src/main/flight/pid_autotune.c:118-259`,
  `src/main/flight/pid.c:827-830`, `src/main/io/osd.c:5938-5941`.
- RTH: `src/main/navigation/navigation.c:132-181`, `:576-740`;
  `src/main/navigation/navigation_fixedwing.c:594-602,795`.
- Mission: `src/main/fc/fc_msp.c:1447-1452`, `:2814-2845`, `:3068-3080`.
- CLI: `src/main/msp/msp_serial.c:425-460`,
  `src/main/fc/cli.c:5030-5045`.
- IBUS telemetry: `src/main/telemetry/ibus.c:187-318`,
  `src/main/telemetry/ibus_shared.c:200-240`.
- Calibration: `src/main/fc/fc_msp.c:1389,2591-2600`,
  `src/main/sensors/acceleration.c:365-508`,
  `src/main/sensors/compass.c:440-456`.
- Baro: `src/main/fc/fc_msp.c:634-643`,
  `src/main/sensors/barometer.c:323-335`.
- Airspeed: `src/main/sensors/pitotmeter.c:266,298`,
  `src/main/fc/fc_msp.c:1526-1528`.
- Failsafe/RX: `src/main/rx/rx.h:61`, `src/main/rx/rx.c:237-240,553-565,715-725,858-859`,
  `src/main/rx/ibus.c:175-196`, `src/main/rx/sbus_channels.c:77,123`,
  `src/main/fc/settings.yaml:786-806`,
  `src/main/flight/failsafe.c:103-145,460-495`.

## Non-goals

- Do not invent an IBUS-specific failsafe protocol.
- Do not change PID/nav gains for OPEN-029 before logging.
- Do not enable unsupported hardware or add unrelated features.
- Do not treat host tests as hardware verification.
