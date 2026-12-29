# Interface Index, Acceptance Matrix and Decisions

Status: current acceptance ledger
Parent: `docs/archive/fc_development_scheme.md` (programme scheme, historical)
Component documents: `docs/fc/components/*.md`

This document is the single lookup for three things that were previously
scattered: the normative interfaces, the acceptance evidence, and the decisions
that must not be re-litigated during generation.

---

## 1. Interface index

| ID | Header | Key entry points | Owner layer |
|---|---|---|---|
| F1 | `main/math/fixed.h` | mul/mac/div, mixed-format, four roots, `radSinCos`, `radAtan2`, `radWrapPi`, `cdegToRad`, `q30Normalize`, `q30To*Cdeg` | L-1 |
| B1 | `main/target_config.h`, `main/platform_def.h` | macros only | L0 |
| B2 | `test/CMakeLists.txt` | `add_test`, `test_<slug>` targets | L0 |
| H1 | `hw/hal_i2c.h` | `halI2cInit`, `halI2cProbe`, `halI2cRead`, `halI2cWrite` | L1 |
| H2 | `hw/hal_console.h` | `halConsoleInit`, `halConsoleRead`, `halConsoleWrite`, `halConsoleResetReason` | L1 |
| H3 | `hw/platform.h` | `platformPeriodicStart/Stop`, `platformMicros`, `platformMillis` | L1 |
| H4 | `main/uart/uart_manager.h` | `uartReadGNSS`, `uartWriteGNSS` | L1 |
| H5 | `hw/hal_pwm.h` | `halPwmInit`, `halPwmSetPulseUs`, `halPwmDeinit` | L1 |
| H6 | `hw/hal_ws2812.h`, `main/led/status_led.h` | `halWs2812Init`, `halWs2812WriteGrb`, `halWs2812Deinit`, `statusLedInit`, `statusLedSetState`, `statusLedSetBrightness`, `statusLedSetEnabled`, `statusLedUpdate` | L1 |
| S1 | `main/sensors/mpu6050.h` | `mpu6050Init`, `mpu6050Read`, `mpu6050ErrorCount` | L2 |
| S2 | `main/sensors/bmp180.h` | `bmp180Init`, `bmp180StartConversion`, `bmp180Poll` | L2 |
| S3 | `main/sensors/mag.h` | `magInit`, `magGetType`, `magRead` | L2 |
| S4 | `main/sensors/sensor_bus.h` | `sensorBusInit`, `sensorBusProcessImu`, `sensorBusProcessSlow`, `sensorBusProcess500Hz` (compatibility), `sensorBusProcess10Hz`, getters | L3 |
| M1 | `main/math/attitude_math.h` | `q15Lpf`, `q15RateLimit`, `cdegWrap180`, `cdegWrap360` | L1 |
| M2 | `main/attitude/quat.h` | `quatIdentity`, `quatNormalize`, `quatRotate`, `quatIntegrate`, `quatToEuler` | L2 |
| M3 | `main/attitude/mahony.h` | `mahonyInit`, `mahonyUpdate`, `mahonyReset` | L2 |
| M4 | `main/attitude/attitude.h` | `attitudeInit`, `attitudeUpdate`, `attitudeGetSnapshot`, `attitudeApplyCalibration` | L3 |
| M5 | `main/attitude/gyro_analysis.h` | `gyroAnalysisInit`, `gyroAnalysisPush`, `gyroAnalysisStep`, `gyroAnalysisGetPeaks`, `gyroAnalysisApply` | L2 |
| P1 | `main/protocol/msp/msp_fc.h` | `mspFcHandle` | L4 |
| P2 | `main/cli/console.h` | `consoleInit`, `consoleProcess`, `consoleWrite` | L2 |
| P3 | `main/bridge/*` | existing bridge entry points | L2 |
| P4 | `main/bridge/crsf_bridge.h` | `crsfBuildAttitudeFrame`, `crsfBuildPositionFrame` | L4 |
| R4 | `main/rx/rx_jetiexbus.h`, `main/protocol/jeti/jeti_exbus_protocol.h`, `main/rx/rx.h` | `jetiExbusRxInit`, `rxServiceJeti`, `jetiExbusPortId`, `jetiExbusTakeRequest`, `jetiExbusMarkProcessed`, `jetiExbusResetRequest`, `jetiExBusCalcCRC16`, `calcCRC8` | L2 |
| P5 | `main/telemetry/jeti_telem.h` | `jetiTelemInit`, `jetiTelemProcess`, `getSensorValue`, `calcGpsDDMMmmm`, `createExTelemetryTextMessage`, `createExTelemetryValueMessage`, `createExBusMessage` | L4 |
| C1 | `main/config/param.h` | `paramInit`, `paramGet`, `paramSet`, `paramDefaults`, `paramCount`, `paramAt` | L1 |
| C2 | `main/config/storage.h` | `storageInit`, `storageLoad`, `storageSave`, `storageErase` | L2 |
| C3 | `main/calibration/calib.h` | `calibInit`, `calibStart`, `calibProcess`, `calibGetState`, `calibGetResult` | L3 |
| C4 | `main/calibration/mag_calib.h` | `magCalibStart`, `magCalibSample`, `magCalibFinish`, `magCalibApply` | L3 |
| O1 | `main/control/pid.h` | `pidReset`, `pidUpdate` | L1 |
| O2 | `main/control/mixer.h` | `mixerInit`, `mixerApply` | L1 |
| O3 | `main/rc/rc_output.h` | `rcOutputInit`, `rcOutputProcess(rc, ctl, mode)`, `rcOutputBuildManualSetpoint` | L2 |
| O4 | `main/control/failsafe.h` | `failsafeEvaluate` | L2 |
| O5 | `main/control/control.h` | `controlInit`, `controlProcess`, `controlSetMode`, `controlGetMode` | L3 |
| N1 | `main/nav/gnss.h` | `gnssInit`, `gnssProcess`, `gnssGetFix` | L1 |
| N2 | `main/nav/gnss_ubx.h` | `gnssUbxStart`, `gnssUbxProcess`, `gnssUbxIsConfigured` | L2 |
| N3 | `main/nav/position.h` | `positionInit`, `positionSetOrigin`, `positionUpdate`, `positionGet` | L1 |
| N4 | `main/nav/waypoint.h` | `waypointBearingCdeg`, `waypointDistanceCm`, `waypointCrossTrackCm`, `waypointReached` | L1 |
| N5 | `main/nav/nav.h` | `navInit`, `navSetMode`, `navUpdate`, `navLoadWaypoints` | L4 |
| N6 | `main/nav/altitude.h` | `altitudeInit`, `altitudeSetHome`, `altitudeUpdate` | L4 |
| T1 | `test/spec/mocks/mock_i2c.h` | mock I2C control | L0 |
| T2 | `test/spec/mocks/fake_clock.h` | fake time control | L0 |
| T3 | `test/sil/sil.h` | `silRun` | L4 |
| T4 | `test/sil/attitude_ref.h` | float reference | L4 |

Type ownership:

| Type | Header | Producer |
|---|---|---|
| `imuSample_t` | `main/sensors/mpu6050.h` | S1 |
| `baroSample_t` | `main/sensors/bmp180.h` | S2 |
| `magSample_t` | `main/sensors/mag.h` | S3 |
| `quat_t` | `main/attitude/quat.h` | M2 |
| `attitudeSnapshot_t` | `main/attitude/attitude.h` | M4 |
| `rcChannels_t` | `main/rc/rc_channels.h` | existing |
| `controlSetpoint_t` | `main/control/setpoint.h` | L0 |
| `outputMode_t` | `main/control/setpoint.h` | L0 |
| `rad_t` | `main/math/fixed.h` | F1 |
| `paramDef_t` | `main/config/param.h` | C1 |
| `calibResult_t` | `main/calibration/calib.h` | C3 |
| `gnssFix_t` | `main/nav/gnss.h` | N1 |
| `position_t` | `main/nav/position.h` | N3 |
| `waypoint_t` | `main/nav/waypoint.h` | N4 |
| `navState_t` | `main/nav/nav.h` | N5 |

---

## 2. Acceptance matrix

Evidence types: `UT` unit test output, `HIL` bench capture, `SCOPE`
oscilloscope, `CFG` Configurator, `SIL` simulation report, `LOG` flight log,
`BLD` build output.

The matrix has 59 rows: the original 48 items, with V1-1, V1-2, V1-7, V4-4 and
V4-6 each split into an `a` (algorithm) and a `b` (hardware) half, plus V1-1c
for the mounting-matrix check and four V6 landing items. Section 3 below is a
different table of 43 commit-sized rows and is not this count.

Absolute levelling is never an acceptance gate. Mounting orientation is the
user's choice (upright, inverted, sideways or tilted) and is expressed by the
board-alignment parameters, then verified by a delta rather than an absolute
angle; see "Acceptance tracks are independent" below.

### G-F1a (host, before L0)

| Item | Criterion | Evidence |
|---|---|---|
| F1a-1 | primitives: exhaustive boundaries, 10^7 random pairs, <= 1 LSB | UT |
| F1a-2 | mixed format: 10^6 random triples, <= 1 LSB | UT |
| F1a-3 | division: random pairs, zero denominator, no trap | UT |
| F1a-4 | roots: four domains, <= 2 LSB | UT |
| F1a-5 | trig identity over 4096 radian inputs, <= 2 LSB | UT |
| F1a-6 | atan2 quadrants and axes, <= 1 LSB | UT |
| F1a-7 | normalise 10^6 quaternions, norm error < 1e-4 | UT |
| F1a-8 | Euler golden vectors, +-0.5 deg | UT |
| F1a-9 | no soft-float or libm symbols in F1 objects | BLD |

### G-F1b (board, before V1)

| Item | Criterion | Evidence |
|---|---|---|
| F1b-1 | cycle budget per function, measured | HIL |
| F1b-2 | linked image has integer-only F1 symbols | BLD |

### V0

| Item | Criterion | Evidence |
|---|---|---|
| V0-1 | menuconfig lists `FC_C6_GY87`; boot prints target, reset reason, banner | BLD, HIL |
| V0-2 | three device IDs and the magnetometer type are reported | HIL |
| V0-3 | `sensors` prints counters and last raw sample | HIL |
| V0-4 | 10-minute soak: `sensors` I2C error count stays 0; `tasks` shows 0 overruns for the `imu` task (250 Hz, 4 ms) and the `sensor-slow` task (50 Hz); the largest gap between consecutive IMU sample timestamps stays under 6 ms (1.5 x the 4 ms period); the stream stays live (gyro noise non-zero, accel not constant) | HIL, UT |
| V0-5 | `pwm` drives 1000/1500/2000 us | SCOPE |
| V0-6 | bridge regression: CRSF channels, MSP airspeed, 0x0A at 10 Hz, safe PWM | HIL |

### V1

| Item | Criterion | Evidence |
|---|---|---|
| V1-1a | static gravity vector through the attitude pipeline, error <= 2 deg | UT |
| V1-1b | static attitude stability at any mounting angle: roll and pitch peak-to-peak <= 0.5 deg over a 10 s still period | HIL |
| V1-1c | board-alignment correctness: with standard `align_board_roll/pitch/yaw` set, a known board rotation produces the same reported rotation within 2 deg | HIL |
| V1-2a | +-90 deg step sequence returns within 3 deg | UT, SIL |
| V1-2b | +-90 deg physical rotations return within 3 deg (optional HIL evidence) | HIL |
| V1-3 | SIL vs float: peak < 5 deg, RMS < 2 deg | SIL, UT |
| V1-4 | attitude task CPU < 10% at 250 Hz | HIL |
| V1-5 | Configurator shows correct orientation for 10 min | CFG |
| V1-6 | **C6 only**: no `float`/`double` in math and attitude; no libm symbols. S3 keeps a separate float baseline (D18) | BLD, UT |
| V1-7a | gyro filtering + dynamic notch: 64-point Q15 FFT finds at least 2 of the 3 peaks within +-1 bin of the float reference; the notch centre update does not wind up | UT, SIL |
| V1-7b | on-target: single FFT step <= 20 us, gyro-cycle budget <= 3%; the notch centre follows a synthetic tone without sustained oscillation | HIL |

V1-7 belongs to the `attitude` track and is accepted at the attitude stage,
before any control loop consumes the filtered rate. The `a` half is host/SIL
work and never waits on the `b` half.

### V2

| Item | Criterion | Evidence |
|---|---|---|
| V2-1 | set/save/power-cycle/get round-trip | HIL |
| V2-2 | `defaults` restores and is idempotent | HIL, UT |
| V2-3 | unknown name returns an error, no crash | UT |
| V2-4 | out-of-range rejected with the range | UT |
| V2-5 | version mismatch loads defaults with a warning | UT |

### V3

| Item | Criterion | Evidence |
|---|---|---|
| V3-1 | stationary gyro < 0.5 deg/s over 60 s | HIL |
| V3-2 | six-face residual < 0.05 g, scale within 2% | HIL, UT |
| V3-3 | results survive a power cycle | HIL |
| V3-4 | mag field magnitude within 10% when present | HIL, UT |
| V3-5 | calibration refuses to start while moving | UT |

### V4

| Item | Criterion | Evidence |
|---|---|---|
| V4-1 | SIL step response recorded per axis, no windup | SIL, UT |
| V4-2 | every source x channel and both rate signs verified | UT |
| V4-3 | PWM 50 Hz, 1000-2000 us on all active outputs (historical r64 capture covered the fixed seven-output GY87 layout; current mappings use the candidate S plan) | SCOPE |
| V4-4a | ARM off keeps throttle at 1000 us, ARM on follows the RC throttle, and the aux table switches MANUAL/STAB/NAV | UT, SIL |
| V4-4b | ARM and mode switch verified on a live RC receiver (optional HIL evidence) | HIL |
| V4-5 | RC loss and IMU failure to safe output within 100 ms + 20 ms | HIL, UT |
| V4-6a | bridge passthrough unchanged; MANUAL equals the mixer on RC axes | UT |
| V4-6b | passthrough and MANUAL mixer equality on a live RC receiver (optional HIL evidence) | HIL |
| V4-7 | bench and ground stabilised flight | LOG |

### V5

| Item | Criterion | Evidence |
|---|---|---|
| V5-1 | GGA/RMC/VTG parse; 30 min at 5 Hz without error | UT, HIL |
| V5-2 | UBX ACKs and NAV-PVT at 5 Hz; NAK falls back without reboot | HIL, UT |
| V5-3 | 1 km track within 2 m | SIL, UT |
| V5-4 | four waypoints, 2 km legs, cross-track < 10 m | SIL |
| V5-5 | RTH within 15 m, enters loiter | SIL, LOG |
| V5-6 | GNSS loss switches to RTH-hold within 1 s | SIL, UT |
| V5-7 | altitude hold +-5 m; baro timeout degrades to zero climb | SIL |
| V5-8 | flight mission and RTH completed | LOG |

### V6

| Item | Criterion | Evidence |
|---|---|---|
| V6-1 | mission action semantics (WP/LOITER/LAND) survive load and dispatch | UT, SIL |
| V6-2 | descending leg holds the glide-slope height band | SIL |
| V6-3 | touchdown cuts throttle within one control period, latched until disarm | SIL, HIL |
| V6-4 | minimum airspeed (pitot or wind estimate) or ground-speed floor violation aborts the approach and climbs away | SIL |

### Optional peripherals

Acceptance is conditional on the fitted hardware; it is not a development gate.
The firmware must build and run regardless of which optional peripheral is
fitted.

- GNSS is optional for non-navigation use. V5-1 and V5-2 are bench captures
  that require a receiver; with no GNSS configured they are marked
  `applicable: false` in `docs/fc/acceptance.yaml` and reported as "not
  applicable" rather than blocked. The SIL navigation items (V5-3 through
  V5-7) do not require a receiver; V5-5 and V5-8 still need a flight log.
- ESC telemetry is optional. No acceptance item in this matrix requires ESC
  telemetry or a bidirectional ESC chain, so there is no ESC-telemetry gate to
  remove. An ESC without a telemetry chain is a bench configuration, not an
  acceptance failure.
- The barometer and the magnetometer are optional. V0-2 needs a barometer and a
  magnetometer, and V3-4 needs a magnetometer; with neither configured they are
  `applicable: false` and reported as "not applicable", never as blocked. V3-4
  is written "when present" for the same reason.
- The IMU is chosen by configuration (GY-87 on this instance). IMU-dependent
  items stay applicable; they are `missing`/`blocked` only because the specific
  bench capture has not been recorded yet.

Strict progress is measured over applicable items only. Achievable progress
also excludes items blocked by an externally unavailable condition: a flight
that has not happened, or hardware that has not arrived. A capture that has not
been taken yet, a defect under investigation, and a protocol or device the
current configuration does not use are not blockers; they stay in the
denominator as `missing`. See `docs/fc/acceptance.yaml`.

### Runtime configuration is not a gate

Protocol and device binding is a build-time choice that the runtime may leave
unused. The current instance binds iBUS as the receiver and selects one IMU;
the other receiver protocols (SBUS, CRSF input), the CRSF ESC chain and the
iBUS sensor chain are not exercised by it.

An unexercised protocol or device is recorded as unverified in its component
document. It creates no acceptance row, it is never `blocked`, and it never
holds back an item in another track. Binding a protocol later adds its
acceptance rows in the same change that binds it.

### Acceptance tracks are independent

Every acceptance item carries a `track` in `docs/fc/acceptance.yaml`. Tracks
are independent: an item in one track never waits on the hardware or the
progress of another track.

The same rule applies inside a split checkpoint: a criterion that mixes a
decidable algorithm property with a physical capture is split into an `a` half
and a `b` half, and the algorithm half never waits on the hardware half. Only
an externally unavailable condition may be `blocked`; an uncaptured `b` half is
`missing` and stays in the achievable denominator. A peripheral that is not
configured is `applicable: false` (not applicable), not blocked.

Mounting orientation is never a gate. A controller may be mounted upright,
inverted, sideways or tilted; every one is a different reference frame, not an
acceptance failure. No sensor alignment is applied, so the intentional inverted chip mounting is
preserved; the airframe/board rotation uses the standard iNav
`align_board_roll/pitch/yaw` in `main/attitude/attitude.c`. The invented
`imu_axis_*` layer was removed on 2026-11-11. It is verified by a delta: a
known board rotation must produce the same reported rotation (V1-1c), and
static stability is measured as peak-to-peak at whatever angle the board rests
at (V1-1b). Absolute levelling is never required.

| Track | Covers | Depends on | Must never be reported as downstream of |
|---|---|---|---|
| `foundation` | F1 fixed-point numbers, V0 build and bring-up | host toolchain, board | nothing (it is the base) |
| `manual` | RC source -> mixer -> PWM: V4-2, V4-3, V4-4a, V4-6a | an RC source, the mixer, the PWM outputs | attitude, GNSS, ESC telemetry |
| `attitude` | IMU, attitude estimation, IMU calibration: V1-*, V3-*, V4-1 | the IMU and its calibration | RC wiring, PWM output, mixer |
| `navigation` | GNSS, position, waypoints, RTH: V5-* | a GNSS receiver | attitude, RC, PWM |
| `config` | parameters and persistence: V2-* | storage | attitude, GNSS |
| `integration` | bridge and telemetry end-to-end: V0-6, V4-7 | the full chain | (by definition it consumes the others) |

- Manual control requires only an RC source, the mixer and PWM. It requires no
  IMU, no GNSS and no ESC telemetry. Receiver wiring, PWM output and mixer
  configuration are independent bench work; they are not downstream of
  attitude or sensor work, and attitude work does not gate them.
- Attitude requires the IMU and calibration. It does not require an RC source,
  a receiver, PWM output or an ESC.
- Navigation requires GNSS. Without a GNSS receiver those items are
  `applicable: false` (not applicable), not blocking; they never hold back a
  non-navigation build.
- ESC telemetry is not an acceptance dependency anywhere: no item in this
  matrix requires ESC telemetry or a bidirectional ESC chain.
- V4-5 is one checkpoint spanning two tracks: the RC-loss half is `manual` and
  the IMU-freshness half is `attitude`. Each half is judged on its own track
  and neither gates the other.
- V1-1, V1-2, V4-4 and V4-6 are split the same way: the `a` half is host/SIL
  work in its own track and the `b` half is the optional bench capture. The `a`
  half never waits on the `b` half, and the `b` half never changes the `a`
  half's status.

---

## 3. Checkpoint traceability (43 rows)

Each row is a commit-sized unit and a dispatchable segment. The second column
names the segment(s): one segment = one subagent session
(`docs/archive/fc/05-single-session-generation.md`). The main session only dispatches and
verifies; it never implements a row.

H6 (WS2812 status LED) has no dedicated row here: it is an indicator with no
acceptance item of its own, so its evidence is the host unit tests and the
target build recorded in `docs/fc/components/h6-ws2812-status-led.md` §10,
verified through the V0.1 build gate. Keeping it out of this table leaves the
existing checkpoint ids unchanged.

| Checkpoint | Segments / components | Acceptance items |
|---|---|---|
| V0.0 | B1, B2 | V0-1 (build) |
| V0.1 | H2 (`console`), `fc_main` | V0-1 |
| V0.2 | H1 (`i2c`), B1 (`i2cscan` CLI hook) | V0-2 (I2C part) |
| V0.3 | S1 | V0-2 (IMU), V0-3 |
| V0.4 | S2 | V0-2 (baro), V0-3 |
| V0.5 | S3 | V0-2 (mag) |
| V0.6 | H3, S4 | V0-3, V0-4 (counters) |
| V0.7 | none (run only) | V0-4 |
| V0.8 | O3a, P3 | V0-6 |
| V1.1 | F1a, F1b, F1c, M1 | V1-3 (reference), V1-6 |
| V1.2 | M2 | V1-3 |
| V1.3 | M3 | V1-3 |
| V1.4 | M4, M5 | V1-4, V1-7a, V1-7b |
| V1.5 | P1 | V1-5 |
| V1.6 | T3, T4 | V1-1a, V1-1b, V1-1c, V1-2a, V1-2b, V1-3 |
| V2.1 | C1 | V2-2, V2-3 |
| V2.2 | P2, `cli` | V2-2 |
| V2.3 | C2 | V2-1 |
| V2.4 | C1, C2 | V2-5 |
| V2.5 | none (run only) | V2-1 |
| V3.1 | C3 | V3-1 |
| V3.2 | C3, M4 | V3-1 |
| V3.3 | C3 | V3-2, V3-5 |
| V3.4 | C4 | V3-4 |
| V3.5 | C1, C3 | V3-3 |
| V4.1 | O1 | V4-1 |
| V4.2 | O2 | V4-2 |
| V4.3 | O3b, O5 | V4-3 |
| V4.4 | O5 | V4-4a, V4-4b |
| V4.5 | O4 | V4-5 |
| V4.6 | none (bench/flight) | V4-6a, V4-6b, V4-7 |
| V5.1 | N1, H4 | V5-1 |
| V5.2 | N2a, N2b | V5-2 |
| V5.3 | N3 | V5-3 |
| V5.4 | N4 | V5-4 |
| V5.5 | N5a, N5b | V5-5, V5-6 |
| V5.6 | N6 | V5-7 |
| V5.7 | T3 | V5-4, V5-5, V5-6, V5-7 (SIL) |
| V5.8 | none (flight) | V5-8 |
| V6.0 | N4 (extended), N5 | V6-1 |
| V6.1 | N5, N6 | V6-2 |
| V6.2 | O5, O3 | V6-3 |
| V6.3 | O4, N6 | V6-4 |

---

## 4. Decision record

| # | Decision | Rationale | Must not be re-opened without a scheme change |
|---|---|---|---|
| D1 | ESP32-C6 only | fixed-point design targets a core without an FPU | yes |
| D2 | Target name `FC_C6_GY87` | fixed by the project owner | yes |
| D3 | GNSS 9600 8N1 NMEA, UBX auto-config | field default; iNav behaviour as reference | yes |
| D4 | `rc_output.c` evolved into the single output layer | one ARM/failsafe state machine | yes |
| D15 | FC MANUAL is RC -> axes -> mixer; `NULL` passthrough remains available | one physical layout, no servo jump | yes |
| D16 | One segment per subagent session, 10k input budget | prevents truncated contracts and cross-session drift | yes |
| D17 | Provenance rule is binding: every public symbol cites `tools/reference/inav/<path>:<line>` from the local iNav 8.0.0 tree | iNav-shaped, ported from iNav; prevents invented names and invented behaviour such as `arm_channel` | yes |
| D5 | IBUS master not bound on `FC_C6_GY87` | iNav has no IBUS master; UART1 is GNSS | yes |
| D6 | `FC_C6_GY87` is the only target | single production build | yes |
| D7 | LP program not extended | 8 KB reserve full | yes |
| D8 | Free per-channel mixer with a default table | airframe change is a parameter change | yes |
| D9 | Magnetometer auto-enabled when detected | no manual switch question | yes |
| D10 | Attitude loop at 250 Hz | I2C bus load and DLPF delay | yes |
| D11 | Fixed-point formats in `02-coordinate-and-units.md` | single source for units and signs | yes |
| D12 | GPL-3.0 (`COPYING`); iNav is GPL-3.0 as well, so porting is permitted | licence decision taken 2026-11; supersedes the earlier MIT/clean-room row | yes |
| D13 | Bridge is a subset of the flight controller | capability superset, instance subset | yes |
| D14 | Transcendental functions from libfixmath (MIT), vendored | do not reimplement proven math; Q15/Q30 adapters are the only hand-written layer | yes |
| D18 | Acceptance is split by platform: V1-6 applies to C6 only; S3 uses a float baseline | S3 has an FPU and C6 does not, so one numeric gate cannot cover both; keeping V1-6 on C6 preserves the fixed-point proof where it matters | yes |
| D19 | The gyro FFT and dynamic notch run in fixed point on C6 (Q15 first, Q31 fallback) | C6 has no FPU; iNav's CMSIS-DSP float path is not portable, and V1-7 is a C6 acceptance item | yes |
| D20 | Landing is staged after basic navigation: V6 owns action semantics, glide slope, flare and go-around | V5's mission model has no action field and its navigation output carries no pitch command or airspeed reference; mixing landing into V5 would invalidate the V5 acceptance that already passed | yes |
| D21 | The go-around guard has a three-tier airspeed source: pitot, GPS/attitude wind estimate, ground-speed floor | The project already parses a pitot source and the HIL frame carries one; iNav's wind estimator needs only GPS but needs manoeuvring, which a straight approach does not provide | yes |
| D22 | `blocked` is reserved for externally unavailable conditions (a flight, undelivered hardware); uncaptured evidence, defects under investigation and unused runtime protocols are not blockers | Only blocked items leave the achievable denominator, so a mislabelled blocker inflates progress; the 2026-10 audit reclassified seven labels | yes |
| D23 | Port `JETIEXBUS` RX and Ex Telemetry as a pair; binding is only `FUNCTION_RX_SERIAL` + `serialrx_provider=JETIEXBUS` (no new serial function bit); primary instance only, `serialrx_provider_rx2=JETIEXBUS` is rejected by the backup-invalid path with an error log and keeps single RX | iNav shares one 125000-baud half-duplex link for receive and telemetry; a separate telemetry function bit or a second telemetry instance would invent configuration surface, and JETIEXBUS is not in the fork's dual-RX migration list | yes |
| D24 | ESP32 uses an ordinary duplex UART with both TX/RX pads and the same external diode OR/isolation circuit as IBUS; no native single-wire/RS485/direction GPIO; TX is driven open-drain at runtime by the shared-bus provider predicate; no local echo is assumed and RX is never dropped by TX length | ESP32 has no native one-wire half-duplex UART; the physical single-wire bus is formed by the external circuit, and the iBUS shared-line history proves push-pull TX is destructive | yes |
| D25 | Polled UART cannot obtain per-byte ISR timestamps: keep iNav's strict `>1000 us` gap interface, and let `rxServiceJeti()` assert `gapBefore` only from a detected service-idle interval (record `lastByteReadUs` when a batch reads bytes; only when the previous service call read zero bytes and the current call is strictly `>1000 us` since `lastByteReadUs` before its bytes, pass `gapBefore=true`; byte-bearing consecutive calls pass false; a short gap between services with no idle tick is unobservable). Record the deviation and verify with 500 Hz chunked tests and bench timing | Polling replaces iNav's byte ISR (`rx/jetiexbus.c:155-235`); treating raw tick deltas as byte gaps would falsely reset a 3.2 ms 40-byte frame split across 2 ms service ticks, and no dedicated ISR/task is added | yes |
| D26 | Trip Distance outputs 0 (no total-travel data source; separate deviation). `hasActiveValueSensor` is computed from `exSensorEnabled` as any index `i` with `jetiExSensors[i].exDataType != EX_TYPE_DES` and bit `i` set (excludes description indices 0 and 16); recompute after GPS toggles. Description phase still sends 255 times. Each value-phase request first runs iNav's `allSensorsActive`/GPS recovery check (`telemetry/jetiexbus.c:577-585`: on GPS communication/estimated fix, re-enable GPS telemetry and recompute `hasActiveValueSensor`). If `hasActiveValueSensor == false` after the check, do not call `createExTelemetryValueMessage`, write no serial bytes, do not index `jetiExSensors[0]`, return the request state from `RECEIVED` directly to `ZERO` and keep RX state (never enter TX); `item` stays at the no-value sentinel (`firstActiveSensor` is not used as a valid value index). Tests assert no UART write, cleared request state, no out-of-bounds/crash and identical next-request behaviour; GPS-only enabled with a fix arriving after the description phase must re-enable and send value messages | Without a value sensor, iNav's `firstActiveSensor = 0` enters value mode and indexes `exDataTypeLen[EX_TYPE_DES]` out of bounds; Trip Distance has no project source (`navigation.c:3258-3276,4624,4750-4780`), so a safe no-sensor boundary and zero output are recorded deviations | yes |
| D27 | Append `report_cell_voltage` as an iNav MIRROR (default OFF, range 0..1), bound once in `jetiTelemInit()` with `paramBind()` to the `jetiTelemContext_t` RAM field (`reportCellVoltage`); the value-message path reads only that field (no `paramGet()`/string scan in the hot path), and `paramSet`/storage/CLI/MSP writes update the bound field so a CLI change after boot takes effect on the next value message; a failed bind keeps default OFF (0). Bump `STORAGE_VERSION` 38 -> 39. Freeze a new append-only local PG group `{id=2039, name="telemetry_report_cell_voltage", prefix="report_cell_voltage"}` without splitting existing groups. `serialrx_inverted` is not supported this time (non-inverted EX Bus) | `report_cell_voltage` exists in iNav `telemetry/jetiexbus.c:330` and `settings.yaml:3251-3254`; project policy accepts only current storage version with no migration, and adding `serialrx_inverted` would affect every provider and is a separate MIRROR project | yes |
| D28 | `rx-jeti` is a 500 Hz HIGH task (bench over-window may evaluate 1 kHz with recorded CPU/timing); JETI parser is driven only by `rxServiceJeti()`, and `rxProcess()` skips the JETI parser while still publishing channels; runtime enable of JETI requires a reboot (`"JETIEXBUS RX requires a reboot"`). Freeze `jetiTelemInit()` as the only telemetry reset/init API; boot calls it after `batteryInit()` (only with `feature(FEATURE_TELEMETRY)` on and the existing `SIL_HOST` gate), and `serialRuntimeApply` calls it after successful `rxInit()` when JETI is still active and `feature(FEATURE_TELEMETRY)` is on | `TASK_TELEMETRY` is 500 Hz in iNav (`fc_tasks.c:740-747`) while byte parsing is its ISR; two parser drivers would double-consume bytes, and calling init before `batteryInit()` binds battery config after the enable mask is computed | yes |
| D29 | HP `serialTxIdle` is frozen to `uart_wait_tx_done((uart_port_t)identifier, 0) == ESP_OK` (non-blocking; hardware TX FIFO/transmit-done is idle), registered as a safety deviation from iNav's `isUartTransmitBufferEmpty()` software TX-ring-empty semantics; LP uses `lpUartTxIdle()` (TX ring head==tail, not last-bit-on-wire); unopened/unknown -> false; USB/BLE/STM32 not-applicable paths -> true. Ex Telemetry writes whole frames with non-blocking `serialTryWrite()`; only a full-length return commits encoder/request state, and a 0 return preserves old encoder state and `RECEIVED` for retry in the next tick/window | LP `serialWrite` can block up to 2 s on a full ring and software ring-empty can end TX state too early; non-blocking transactional writes keep the scheduler callback safe and record the platform semantic deviation | yes |
| D30 | `FEATURE_TELEMETRY` runtime toggle: `jetiTelemProcess()` checks the feature first; when off it clears request/TX state and marks telemetry uninitialized; when turned on (including boot with feature off followed by CLI `feature +TELEMETRY`) it lazily calls `jetiTelemInit()` while the JETI provider is active to rebuild the enable table/description counters before handling requests; 1 -> 0 -> 1 does not reply to old requests. The `rx-jeti` slot always calls `jetiTelemProcess()` while the provider is active, and the function gates on the feature internally; boot `jetiTelemInit()` still runs only after `batteryInit()` with the feature on | `featureApplyMask()` changes the feature without `serialRuntimeApply()`; lazy init/reset prevents stale enable masks, description counters and request timestamps from leaking across a feature toggle | yes |

### 4.1 Provenance gate (blocking)

No interface listed in §1 may be merged until every public symbol in it has a
provenance row in its component document (`docs/fc/components/README.md` §0).

- A public symbol with no iNav citation is `INVENTED` and
  must not be merged. Align it with iNav, or record it as `CUSTOM` with an
  `AGENTS.md` line or a `D<n>` row in this decision record.
- A `NOT_APPLICABLE` component is exempt, but must say so with the exact
  sentence in `README.md` §0.
- The gate is checked at L0 contract freeze and re-checked at every layer
  acceptance. A missing row fails the layer.

---

## 5. Open questions summary

| # | Question | Owner | Needed by | Default |
|---|---|---|---|---|
| 1 | Barometric altitude hold required for the first mission | N6 | V5 | enabled, parameter disable |
| 2 | Parameter names beyond the P0/P1 subset | C1 | V2 | only used parameters |
| 3 | I2C pull-ups on the GY-87 board | H1 | V0.2 | assumed present |
| 4 | Magnetometer variant on the module | S3 | V0.5 | ACK probe both |
| 5 | BMP180 oversampling in flight | S2 | V0.4 | oss=0 |
| 6 | IMU mounting rotation | M4 | V1 bench | no sensor alignment; intentional inverted mounting preserved; standard `align_board_*` only for airframe rotation |
| 7 | Mahony gain defaults | M3 | V1.3 | kp 0.5, ki 0.02 |
| 8 | Mode channel and switch positions | O5 | V4.4 | channel 6 |
| 9 | Rate/angle PID defaults | O5 | V4.1 | conservative |
| 10 | GNSS module model | N2 | V5.2 | NMEA only if no UBX |
| 11 | Waypoint radius, loiter radius, timeout | N5 | V5.5 | 15 m, 50 m, 30 s |
| 12 | Altitude-hold gains | N6 | V5.6 | conservative |
| 13 | libfixmath commit hash | F1 | L-1 | pin at vendor time |

---

## 6. Build and verification commands

Host tests:

```bash
cmake -S test -B test/build
cmake --build test/build
ctest --test-dir test/build --output-on-failure
```

Firmware:

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32c6
idf.py menuconfig          # select FC_C6_GY87
idf.py build
```

STM32 regression (must stay green):

```bash
mkdir -p stm32f401/build && cd stm32f401/build
cmake .. && make
```

Static gate:

```bash
grep -rn "\bfloat\b\|\bdouble\b" main/math main/attitude main/control main/nav
```

No output is a pass. A hit is a defect, except in comments that explain the
reason for fixed point.
