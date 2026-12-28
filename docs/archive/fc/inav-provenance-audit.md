> Historical record. Superseded; not a current source.

# iNav Provenance Audit — Planning Layer

Status: **proposal only**. No existing document and no source file was modified.
Scope: the planning layer, i.e. `docs/fc/**/*.md` and `docs/fc/acceptance.yaml`
        descriptions. Code behaviour is out of scope (separate audit).
Date: 2026-10-23
Reference tree: `tools/reference/inav-7.1.0-rc1/src/main/`
> **Withdrawn rule.** The rule audited here — "iNav-shaped, independently
> implemented; only the implementation is original" — was withdrawn in 2026-11.
> Both trees are GPL-3.0 (`COPYING`); the implementation is ported from iNav,
> and behaviour, not only the public surface, has to be traceable. See
> `docs/fc/port-fidelity-findings.md` §0. The findings below remain valid as a
> record of which names are traced; they are not a licence to re-implement.

Rule as audited: **iNav-shaped, independently implemented** — public surface
(type names, struct field names, parameter names, CLI grammar, MSP message
layouts, enum spellings) traceable to iNav 7.1.0-RC1; only the implementation is
original.

The single question for every symbol is not "is the algorithm the same" but
"would an iNav Configurator, `set` command or MSP client built against iNav 7.1.0-RC1
recognise this name or layout". Algorithms are out of scope by design; a symbol
may be `rename` even when the implementation underneath is entirely original.

---

## 0. Method and measurement

### 0.1 What was read

- `docs/fc/components/README.md` (template and index), `01-component-plan.md`,
  `02-coordinate-and-units.md`, `03-interface-and-acceptance.md`, `TASKS.md`.
- §3 "Interface" of all 40 component documents, plus §4/§5/§9 where a payload,
  unit or grammar was defined outside §3.
- iNav 7.1.0-RC1 headers: `flight/pid.h`, `flight/pid.c`, `flight/mixer.h`,
  `flight/mixer_profile.h`, `flight/servos.h`, `flight/failsafe.h`,
  `flight/imu.h`, `common/quaternion.h`, `config/parameter_group.h`,
  `fc/settings.h`, `fc/cli.c`, `fc/rc_modes.h`, `fc/fc_msp.c`,
  `msp/msp_protocol.h`, `msp/msp_protocol_v2_inav.h`,
  `msp/msp_protocol_v2_common.h`, `navigation/navigation.h`,
  `navigation/navigation_private.h`, `io/gps.h`, `io/serial.h`, `rx/rx.h`,
  `rx/crsf.h`, `telemetry/crsf.c`, `drivers/accgyro/accgyro.h`,
  `drivers/compass/compass.h`, `sensors/acceleration.h`,
  `sensors/compass.h`, `fc/settings.yaml`.
- `.c` files only where a header does not settle semantics: `fc/cli.c`
  (handler grammars), `fc/fc_msp.c` (payload order), `telemetry/crsf.c`
  (frame units), `fc/settings.c` (name matching).

### 0.2 The measurement in the brief is wrong, and the correction matters

The brief states "of 115 markdown files under `docs/fc/`, only 4 mention iNav".
Measured on this tree (`grep -rli inav docs/fc --include=*.md`):

| Measure | Value |
|---|---|
| Markdown files under `docs/fc/` | **120**, not 115 |
| Files mentioning iNav, excluding `docs/fc/evidence/` | **6** |
| Files mentioning iNav, including evidence | 16 |
| Component documents (of 40) mentioning iNav | **2** (`p1`, `p2`) |
| Component documents citing an iNav `file:line` | **1** (`p2`) |

The six non-evidence mentions are
`03-interface-and-acceptance.md:292,296`, `components/p1-msp-fc.md:10`,
`components/p2-console-router.md` (many), `TASKS.md:41`,
`v1-attitude.md:20,144`, `v5-navigation.md:109`.

So the root cause is *worse* than the brief assumed in one respect and *better*
in another: worse, because only **one of 40** component contracts cites iNav by
file and line; better, because `p1` does mention iNav and `v1`/`v5` cite it for
behaviour. The brief's claim "all four are the P2 console line" is not
supported by the tree and is not repeated here.

### 0.3 The template defect

`docs/fc/components/README.md:18-32` fixes the section list as
`1 Purpose / 2 Responsibilities / 3 Interface / 4 Behaviour / 5 Error handling /
6 Resource budget / 7 Tests / 8 Acceptance evidence / 9 Open questions /
10 Generation segments`. There is no provenance section, and
`README.md:36-37` makes §3 normative ("A generated implementation that differs
from it is rejected even if its tests pass") without requiring a reference
point. A normative interface with no external anchor is exactly the mechanism
that let `r17` add `arm_channel` / `mode_channel` (`TASKS.md:35`) with no
document objecting.

### 0.4 Verdict vocabulary used below

| Verdict | Meaning |
|---|---|
| `PROVENANCED` | The document already cites iNav with `file:line` for its public surface. |
| `ALIGNED` | Names match iNav; the document simply never says so, and gaps are additive (missing metadata, not wrong names). |
| `INVENTED` | Name, grammar or layout has no iNav counterpart, or the counterpart exists and the project chose a different spelling without a recorded decision. |
| `CUSTOM` | Deliberate deviation with a recorded justification. The justification is named in the row. |
| `NOT_APPLICABLE` | Platform or engineering layer with no iNav user-visible surface. |

### 0.5 Work in flight that this audit must not invent findings for

- `main/rx/` (receiver abstraction, `r21-rx`) — directory does not exist;
  `NEW, no document`.
- `main/fc/rc_modes.*` and `components/rc-modes.md` (pending `r23-rc-modes`) (`r23-rc-modes`,
  `TASKS.md:41`) — neither exists; `NEW, no document`.
- `r17-channels` is recorded as `MERGED (superseded)` in `TASKS.md:35`; the
  invented symbols it introduced are audited as *planning* evidence only.

---

## 1. Summary table

"Public surface" means the part of the document that another component, the
CLI, the Configurator or a ground station can observe.

| Component | Public surface exposed | iNav counterpart | Verdict | Invented symbols | Blocking? |
|---|---|---|---|---|---|
| F1 fixed-point core | `q15_t`, `q16_t`, `q30_t`, `rad_t`, arithmetic API | none — iNav is float-based (`common/quaternion.h:28-31`) | NOT_APPLICABLE | — | no |
| B1 target binding | compile-time `TARGET_*` macro block | `timerHardware_t.usageFlags` (`drivers/timer.h:101-110`) for pins; runtime `servoConfig`/`servoParams` for channel function | CUSTOM | `TARGET_ARM_CHANNEL`, `TARGET_ARM_THRESHOLD_US`, `TARGET_THROTTLE_CHANNEL`, `TARGET_PWM_CHANNEL_MAP` | **yes** |
| B2 test registration | CMake target names | none | NOT_APPLICABLE | — | no |
| H1 I2C HAL | `halI2c*` | `busDevice_t` API (`drivers/bus.h`) — different layer | NOT_APPLICABLE | — | no |
| H2 console HAL | `halConsole*` | none (iNav CLI owns a serial port) | NOT_APPLICABLE | — | no |
| H3 scheduler | `platformPeriodic*`, `platformMicros` | `scheduler/scheduler.h` — different layer | NOT_APPLICABLE | — | no |
| H4 GNSS UART | `TARGET_PORT1_*`, `uartReadGNSS`, `UART_BUF_GNSS_SIZE` | `serialConfig_t` / `serialPortConfig_t` (`io/serial.h:123-135`) | INVENTED | port function/baud fixed at build time instead of the `serial` command | no |
| H5 PWM HAL | `hal_pwm_config_t`, `halPwm*` | `timerHardware_t` + `servoParams` | NOT_APPLICABLE | — | no |
| H6 WS2812 LED | `statusLedState_t`, `statusLed*` | none | NOT_APPLICABLE | — | no |
| S1 MPU6050 | `imuSample_t` | `gyroDev_t` / `accDev_t` | NOT_APPLICABLE | sample type audited under S4 | no |
| S2 BMP180 | `baroSample_t` | `baroDev_t` | NOT_APPLICABLE | sample type audited under S4 | no |
| S3 magnetometer | `magSample_t`, `magType_t` | `magDev_t` (`drivers/compass/compass.h:24-37`) | NOT_APPLICABLE | sample type audited under S4 | no |
| S4 sensor bus | `imuSample_t`, `baroSample_t`, `magSample_t`, `magRawSample_t`, `magNormalizedSample_t`, `sensorHealth_t` | `gyroDev_t`, `accDev_t`, `magDev_t` | INVENTED | sample/health types; MAG has raw, Q15 physical and int32 normalized views | no |
| M1 attitude math | `cdegWrap*`, `q15Lpf`, `q15RateLimit` | none | NOT_APPLICABLE | — | no |
| M2 quaternion | `quat_t` | `fpQuaternion_t { q0..q3 }` (`common/quaternion.h:28-31`) | NOT_APPLICABLE | field spelling `w/x/y/z` | no |
| M3 Mahony | `mahonyState_t`, `mahonyUpdate` | `imuConfig_t.dcm_kp_acc/dcm_ki_acc` (`flight/imu.h:47-58`) | NOT_APPLICABLE | gain names never reach a parameter | no |
| M4 attitude service | `attitudeSnapshot_t` | `attitudeEulerAngles_t.values.roll/pitch/yaw` (`flight/imu.h:31-41`) | INVENTED | `rollCentideg`, `pitchCentideg`, `yawCentideg`, type name | no |
| P1 MSP FC | `mspFcHandle` + 5 message layouts | `mspFcProcessOutCommand` (`fc/fc_msp.c:349`) | INVENTED | `MSP_ATTITUDE` yaw unit, partial `MSP_STATUS`/`MSP_RAW_IMU` layouts (variant aligned to `INAV` on 2026-10-27) | **yes** |
| P2 console router | `console*`, CLI grammar, 58 commands | `fc/cli.c` | **PROVENANCED** | — (see §3.9 for the gaps it still leaves) | no |
| P3 bridge base | `rcChannels_t` | `rcChannel_t` (`rx/rx.h:171-175`) | INVENTED | `us[16]`, `count`, `valid`, `lastUpdateMs` | no |
| P4 CRSF telemetry | `crsfBuild*Frame` | `crsfFrameAttitude` / `crsfFrameGps` (`telemetry/crsf.c:318,211`) | INVENTED | both function names; 0x1E payload documented in 0.1 deg | no |
| C1 parameter table | `paramDef_t`, `param*`, 83 names | `setting_t` (`fc/settings.h:65-71`) + `settings.yaml` + `PG_REGISTER` | ALIGNED | `serial_port_N_function`, `serial_port_N_baud`, `serialrx_uart` | **yes** |
| C2 storage | `storage*`, blob version | `pgRegistry_t` / config streamer — different layer | NOT_APPLICABLE | — | no |
| C3 calibration | `calibResult_t` | `gyroZero`, `accZero`, `accGain`, `magZero`, `magGain` | INVENTED | `gyroBias`, `accelOffset`, `accelScale`; MAG is raw `magZero[3]`/`magGain[3]` | no |
| C4 mag calibration | `magCalib_t` | `compassConfig_t.magZero/magGain` (`sensors/compass.h:64-65`) | ALIGNED | raw `zero[3]`/`gain[3]`, 1024 unity | no |
| O1 PID | `pid_t`, `pidUpdate` | `pid8_t {P,I,D,FF}` + `pidProfile_t` + `pidState_t` | INVENTED | `pid_t`, `kp/ki/kd`, no FF, no item bank | **yes** |
| O2 mixer | `mixerChannel_t`, `mixerApply`, `mix_*` | `servoMixer_t` + `servoParam_t` | **CUSTOM** | `src`, `offset`, `reverse`, `neutral`, per-row merge | **yes** |
| O3 output layer | `rcOutputProcess`, compile-time channel map | `mixTable`/`writeMotors`/`writeServos` + runtime `servoParams` | INVENTED | `rcOutput*`; no runtime servo configuration | **yes** |
| O4 failsafe | `failsafeRequest_t`, `failsafeEvaluate` | `failsafeConfig_t` (`flight/failsafe.h:32-46`) | INVENTED | no `failsafe_*` parameter; 100 ms hard-coded delay | **yes** |
| O5 control service | `controlSetpoint_t`, `outputMode_t` | `rcCommand` setpoint + `boxId_e` mode activation | INVENTED | `outputMode_t { MANUAL, STAB, NAV }` (defined by no document) | no |
| N1 NMEA | `gnssFix_t` | `gpsLocation_t` + `gpsSolutionData_t` (`io/gps.h:117-151`) | INVENTED | `latE7`, `lonE7`, `altMm`, `speedCms`, `courseCdeg` | no |
| N2 UBX config | `gnssUbx*` | `io/gps_ublox.c` (u-blox wire spec) | NOT_APPLICABLE | — | no |
| N3 position | `position_t` | `fpVector3_t` nav position — no common public surface | NOT_APPLICABLE | — | no |
| N4 waypoint | `waypoint_t` | `navWaypoint_t` (`navigation/navigation.h:424-432`) | INVENTED | `latE7`, `lonE7`, `altMm`; no `action`/`flag` | no |
| N5 nav FSM | `navState_t` 4 states | `MW_NAV_STATE_*` (`navigation.h:487-505`) and `NAV_STATE_*` (`navigation_private.h:246-300`) | INVENTED | `NAV_MANUAL`, `NAV_WP`, `NAV_RTH`, `NAV_LOITER` | no |
| N6 altitude hold | `altitudeHold_t` | `NAV_STATE_ALTHOLD_*` + `alt_hold_deadband` | INVENTED | `targetAltMm`, `climbCmd`, `homeAltMm` | no |
| T1 mock I2C | mock API | none | NOT_APPLICABLE | — | no |
| T2 fake clock | fake clock API | none | NOT_APPLICABLE | — | no |
| T3 SIL harness | `silScenario_t` | none | NOT_APPLICABLE | — | no |
| T4 float reference | `attitudeRef_t` | none | NOT_APPLICABLE | — | no |

Totals: 1 `PROVENANCED`, 1 `ALIGNED`, 2 `CUSTOM`, 20 `NOT_APPLICABLE`,
16 `INVENTED`. 7 rows block a Configurator / CLI / parameter contract.

---

## 2. Per-component findings

Only components judged `INVENTED` or `ALIGNED` are expanded. `CUSTOM` is
expanded where the shape still diverges (O2). Every row names the smallest
alignment, not a redesign.

### 2.1 H4 — GNSS UART accessors (`INVENTED`)

Project contract: `docs/fc/components/h4-uart-gnss.md:22-33` (accessors),
`:39-43` (build-time baud). The document itself says "Fixed at build time"
(`h4-uart-gnss.md:43`).

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `uartReadGNSS`, `uartWriteGNSS` (`h4:25-26`) | `serialPortConfig_t` + `FUNCTION_GPS` (`io/serial.h:34-40`, `:123-130`) | name only; iNav selects the port by function mask, not by a GNSS-named accessor | keep the accessors as an internal alias, and document them as derived from `serial_port_N_function = GNSS` | no |
| `TARGET_PORT1_BAUD` (`h4:43`) | `serialPortConfig_t.gps_baudrateIndex` (`io/serial.h:127`) | compile-time constant vs runtime port setting | point at `serial_port_1_baud` (`c1-param-table.md:122`), which already exists in C1 §10; mark `TARGET_PORT1_BAUD` as the boot default only, as O3 does for PWM | no |
| `TARGET_PORT1_ENABLE`, `TARGET_PORT1_TX/RX` (`h4:15`) | `serialPortConfig_t.functionMask` / `identifier` (`io/serial.h:124-125`) | iNav still fixes pins in the target; only the function is runtime | pins stay `CUSTOM` (fine); function should be `serial_port_1_function` | no |
| `UART_BUF_GNSS_SIZE` (`h4:32`) | no iNav symbol | engineering constant | none needed; keep, but it is not a "public surface" and should not appear in §3 | no |

Note: `C1 §10` (added by C5) already provides a runtime port model, so H4's §3
now contradicts the newer planning layer. That contradiction, not the H4
symbols themselves, is the defect to close.

### 2.2 S4 — sensor bus (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `imuSample_t { ax..az, gx..gz, tempCentiC, timestampMs }` (`s4:59-60`, declared `s1-mpu6050.md:25-30`) | `gyroDev_t.gyroADCRaw[3]`, `.gyroZero[3]` (`drivers/accgyro/accgyro.h:44-55`); `accDev_t.accADCRaw[3]` (`accgyro.h:57+`) | field set and units: iNav keeps raw ADC floats per device, project normalises to Q15 and merges acc+gyro into one struct | rename to `acc[3]`/`gyro[3]` and state in §0 that Q15 normalisation is a `CUSTOM` representation of `gyroADCRaw`/`accADCRaw` | no (internal; test-only) |
| `baroSample_t { pressurePa, temperatureCentiC, timestampMs }` (`s4:61-62`, declared `s2-bmp180.md:26-30`) | `baroDev_t` (`sensors/barometer.h`) | iNav exposes calibrated altitude, project exposes pressure | document `pressurePa` as a raw quantity and name the calibrated output where N6 consumes it | no |
| `magRawSample_t { mx,my,mz }` / `magSample_t` / `magNormalizedSample_t` (`s3`) | `magDev_t.magADCRaw[3]` (`drivers/compass/compass.h:35`) | iNav keeps `int16_t magADCRaw`; project keeps raw counts, then derives Q15 physical and int32 normalized views | cite `magADCRaw` for the raw view and mark the derived views `CUSTOM` | no |
| `sensorHealth_t { imuSamples … magPresent }` (`s4:28-38`) | no iNav counterpart (iNav uses `sensorsMask()` / `detectedSensorsMask`) | invented type | keep; mark `CUSTOM` — it is diagnostics, not a protocol surface | no |

### 2.3 M4 — attitude service (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `attitudeSnapshot_t` (`m4:26-33`) | `attitudeEulerAngles_t` union (`flight/imu.h:31-41`) | name only | rename to `attitudeEulerAngles_t` or document `attitudeSnapshot_t` as a seqlock wrapper around it | no |
| `rollCentideg`, `pitchCentideg`, `yawCentideg` (`m4:27-29`) | `.values.roll`, `.values.pitch`, `.values.yaw` (`flight/imu.h:34-39`), units 0.1 deg | field names and unit scale (project 0.01 deg, iNav 0.1 deg) | rename to `roll`/`pitch`/`yaw` and state "0.1 deg, as `attitudeEulerAngles_t`"; keep centidegree only as an internal temporary | no for the struct; **yes** if a C1 parameter is renamed |
| `q` of type `quat_t { w,x,y,z }` (`m4:30`) | `fpQuaternion_t { q0,q1,q2,q3 }` (`common/quaternion.h:28-31`) | field names and numeric type (float vs Q30) | document `quat_t` as the fixed-point `fpQuaternion_t` with `q0..q3` spelling | no |
| `timestampMs`, `valid` (`m4:31-32`) | no iNav field (iNav uses task cadence and `sensorsMask`) | additive | keep, mark `CUSTOM` (seqlock/validity is an engineering extension) | no |

The unit issue is not cosmetic for the wire: `02-coordinate-and-units.md:47-49`
declares "0.1 deg (MSP)" for all three angles, but iNav sends yaw on
`MSP_ATTITUDE` in whole degrees — see §3.10.2.

### 2.4 P1 — MSP flight-controller handlers (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `mspFcHandle` (`p1:25-26`) | `mspFcProcessOutCommand` (`fc/fc_msp.c:349`) | name only | optional rename; keep as alias | no |
| `MSP_FC_VARIANT` payload `"INAV"` (`p1:34`) | `INAV_IDENTIFIER` = `"INAV"` (`msp/msp_protocol.h:70`), emitted at `fc/fc_msp.c:358-360` | aligned since 2026-10-27 (a 4-character firmware family identifier) | none | no — a stock Configurator keys on this and now accepts it |
| `MSP_ATTITUDE` yaw range `0..3599` (`p1:48`) | `attitude.values.yaw` is 0..3599 but the payload is `DECIDEGREES_TO_DEGREES(...)` = `yaw / 10` (`fc/fc_msp.c:612-616`) | **unit**: iNav ships yaw in whole degrees on this message; project ships 0.1 deg | divide yaw by 10 as iNav does, and correct `p1:48` + `02:49` + `v1-attitude.md:144` | **yes** — yaw reads 10x |
| `MSP_ATTITUDE` roll/pitch (`p1:46-47`) | `sbufWriteU16(attitude.values.roll/pitch)` (`fc/fc_msp.c:613-614`), 0.1 deg | aligned | none | no |
| `MSP_STATUS` payload "cycle time, sensor mask, mode flags" (`p1:35`) | cycleTime u16, i2c error count u16, sensor status u16, 4-byte box flags, profile u8 (`fc/fc_msp.c:429-442`) | **field set**: two fields omitted and the flag width unspecified | quote the five fields in order | **yes** — layout cannot be implemented byte-exactly from this |
| `MSP_RAW_IMU` "accel, gyro, mag from the last sample" (`p1:36`) | accel = `accADCf * 512`, gyro = dps, mag = normalized magADC (`fc/fc_msp.c:473-488`) | **units**: MAG is the project physical Q15 gauss view (`round(q15*1090/32768)`), not iNav normalized magADC | documented intentional deviation in `msp-conformance.md` | no (diagnostic), but byte-exactness is lost |
| `MSP_API_VERSION` 0 / 2.5 (`p1:33`) | `MSP_PROTOCOL_VERSION` 0, `API_VERSION_MAJOR` 2, `API_VERSION_MINOR` 5 (`msp/msp_protocol.h:59-62`; handler `fc/fc_msp.c:352-356`) | aligned | cite the source lines | no |
| missing: `MSP_MODE_RANGES` | `msp/msp_protocol.h:127`, payload at `fc/fc_msp.c:734-743` | absent from P1 | add; this is the wire form of `modeActivationCondition_t` | **yes** |
| missing: `MSP_SERVO_CONFIGURATIONS` / `MSP_SET_SERVO_CONFIGURATION` | `msp/msp_protocol.h:256`, `:276`; payload `fc/fc_msp.c:494-505` | absent | add; this is the runtime servo contract O3 lacks | **yes** |
| missing: `MSP2_PID` / `MSP2_SET_PID` | `msp/msp_protocol_v2_inav.h:73-74`; payload `PID_ITEM_COUNT × 4 × u8` at `fc/fc_msp.c:716-726`, `:1815-1827` | absent | add; this is the PID contract O1 lacks | **yes** |
| missing: `MSP2_COMMON_SETTING` / `_SET_SETTING` / `_SETTING_INFO` | `msp/msp_protocol_v2_common.h:20-29` | absent | add; this is how an iNav Configurator reads/writes the C1 table | **yes** |
| missing: `MSP_ACC_CALIBRATION`, `MSP_MAG_CALIBRATION` | `msp/msp_protocol.h:269-270` | absent | add; C3/C4 have no trigger command | no |

Planning drift that must be closed before P1 is re-read as a contract:
`TASKS.md:14` (`r1-msp`, MERGED) and `TASKS.md:36` (`r18-msp-set`, BLOCKED)
record handlers named `PID`, `MOTOR_CONFIG`, `FEATURE_CONFIG`,
`BOARD_ALIGNMENT` and a write path called `MSP_SET_PID`. None of these appear in
`p1-msp-fc.md`, and **iNav 7.1.0-RC1 has no `MSP_SET_PID`** (the v1 command does not
exist anywhere under `msp/`; only `MSP2_SET_PID` at
`msp/msp_protocol_v2_inav.h:74`). `r18` therefore plans an invented message.

### 2.5 P3 — bridge base (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `rcChannels_t.us[0..15]` (`p3:36`) | `rcChannel_t { raw, data, expiresAt }` (`rx/rx.h:171-175`) | field name and semantics: iNav separates received (`raw`) from processed (`data`) and stores an expiry per channel | document `us[]` as the `raw` field of `rcChannel_t`; add `data[]` only if a processed value is needed | no |
| `rcChannels_t.count` (`p3:37`) | `rxRuntimeConfig.channelData` + `MAX_SUPPORTED_RX_CHANNELS` (`rx/rx.h:167`) | iNav does not carry a per-frame count | keep, mark `CUSTOM` | no |
| `valid`, `lastUpdateMs` (`p3:36`, consumed by `o4:41-42`) | `rcChannel_t.expiresAt` (`rx/rx.h:174`) | time model: one link-wide timestamp vs per-channel expiry | document the mapping; no rename required | no |

### 2.6 P4 — CRSF attitude telemetry (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `crsfBuildAttitudeFrame` (`p4:25`) | `crsfFrameAttitude` (`telemetry/crsf.c:318`) | name only | rename or alias | no |
| `crsfBuildPositionFrame` (`p4:27`) | `crsfFrameGps` (`telemetry/crsf.c:211`) | name only | rename or alias | no |
| 0x1E payload "roll, pitch, yaw … int16, 0.1 deg" (`p4:37`) | 0x1E is `CRSF_FRAMETYPE_ATTITUDE` (`rx/crsf.h:93`), size 6 (`rx/crsf.h:51`), payload = **pitch, roll, yaw**, each `int16` = radians × 10 000, computed as `RAD * 1000 * decidegrees` (`telemetry/crsf.c:310-327`) | **unit, order, encoding** | fix the row: order pitch→roll→yaw; unit radians×10 000; quote the conversion | **yes for the ground station** (a 0.1-deg payload is not decodable) |
| position frame field widths "TBD" (`p4:42-46`, `p4:91-93`) | 0x02 GPS: lat/lon int32 E7, ground speed u16 = km/h×10, course u16 = deg×100, altitude u16 = m+1000, sats u8 (`telemetry/crsf.c:200-220`) | iNav layout exists but the project leaves it undefined | quote the 0x02 layout; it is fully specified by iNav | **yes** — an undefined frame cannot be implemented |
| `gnssFix_t.altMm` in the frame (`p4:42`) | altitude = `getEstimatedActualPosition(Z)/100 + 1000` metres (`telemetry/crsf.c:217`) | unit mm vs m+offset | define the conversion in the row | no |

### 2.7 C1 — parameter table (`ALIGNED`, with invented §10 names)

iNav 7.1.0-RC1 has two layers that the brief collapses into one: `PG_REGISTER`
storage groups (`config/parameter_group.h:148-159`) and a generated flat
`setting_t` table for CLI/MSP (`fc/settings.h:65-71`, source
`fc/settings.yaml`). The project's flat `name/value/min/max` model is the
**CLI layer**, and that layer is genuinely iNav-shaped: `cliGet` prints
`<name> = <value>` + range (`fc/cli.c:3520-3554`), `cliSet` matches names
case-insensitively and exactly (`fc/settings.c:108-112`). C1 is therefore
`ALIGNED`, not invented — the gaps are *missing metadata*, and they are what
blocks the Configurator.

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `paramDef_t { name, type, value, min, max, defaultValue, unit }` (`c1:30-38`) | `setting_t` packed struct (`fc/settings.h:65-71`), built from `fc/settings.yaml` | **field set**: no lookup table, no PG id, no section, no flags | add `lookup` (const char *const *) and `pgn`/`section` fields; this is additive | no for storage; version bump for the table |
| `paramType_t { PARAM_U8 … PARAM_BOOL }` (`c1:26-28`) | `setting_type_e` (`VAR_UINT8`, `VAR_UINT16`, `VAR_UINT32`, `VAR_INT32`, `VAR_FLOAT`, `VAR_STRING`) + `MODE_LOOKUP` (`fc/settings.h:20-28`, `:46-47`) | missing string and lookup modes | add `PARAM_STRING` and a lookup variant | no |
| `paramGet(name,out)` (`c1:41`) | `settingFind` (exact, case-sensitive, `fc/settings.c:114-125`) and `settingNameContains` (substring, case-sensitive, `:102-106`) | iNav has **two** lookups; C1 has one | document `paramGet` as `settingFind`; `get <substring>` is served by `paramAt` iteration (P2 already does this, `p2:422-424`) | no |
| `paramSet(name, in, applied)` (`c1:42`) | `cliSet` parses text per `setting_type_e` and calls `cliSetIntFloatVar` (`fc/cli.c:3560-3656`, setter at `:572-599`, call at `:3645`) | iNav accepts text and lookup names; C1 takes `int32_t` | keep `int32_t` and add a text wrapper for CLI, or document the conversion in P2 | no |
| `unit` field (`c1:37`) | not a field; units live in the parameter name (`*_us`, `*_hz`, `*_deg`) | additive | keep, `CUSTOM` | no |
| `serial_port_0_function` … `serial_port_2_baud` (`c1:118-123`) | `serial <id> <functionMask> [bauds]` CLI (`fc/cli.c:789-880`) and `serialPortConfig_t` (`io/serial.h:123-130`); **no such setting exists in `fc/settings.yaml`** | name and model: iNav configures ports by command and function bitmask, not by per-port settings | keep the runtime capability, but rename to the iNav surface: one `serial_port_N_function_mask` (u32 bitmask) and four baud indices; or mark `CUSTOM` with a decision row | **yes** if renamed (blob + tests) |
| `serialrx_uart` (`c1:125`) | no such setting; the RX port is the one with `FUNCTION_RX_SERIAL` (`io/serial.h:40`) | invented name and model | delete; derive from the `SERIAL_RX` function mask | no |
| `serialrx_provider` (`c1:124`) | `serialrx_provider` (`fc/settings.yaml:673-675`, `table: serial_rx`) | name aligned; **missing lookup table** | add the `serial_rx` lookup so `set serialrx_provider = CRSF` works | no (additive), but blocking for symbolic CLI |

Direct answer to the brief's question: **`MSP_PID` is not expressible because it
does not exist in iNav 7.1.0-RC1.** The real message is `MSP2_PID`
(`msp/msp_protocol_v2_inav.h:73`), a packed bank of `PID_ITEM_COUNT` items ×
`{P,I,D,FF}` as four `u8` (`fc/fc_msp.c:716-726`). A flat `name/value` table can
carry the *values* (`pid_roll_p = …`) only if a mapping table from item index to
parameter name is added; it cannot produce the packed payload without that
mapping. That mapping is absent from every planning document.

### 2.8 C3 — calibration (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `calibResult_t.gyroBias[3]` (`c3:31`) | `gyroDev_t.gyroZero[3]` (`drivers/accgyro/accgyro.h:48`) | name only | rename to `gyroZero` | no |
| `calibResult_t.accelOffset[3]` (`c3:32`) | `accelerometerConfig_t.accZero` (`sensors/acceleration.h:74`) | name only | rename to `accZero` | no |
| `calibResult_t.accelScale[3]` (`c3:33`) | `accelerometerConfig_t.accGain` (`sensors/acceleration.h:75`) | name only | rename to `accGain` | no |
| `calibResult_t.magZero[3]`, `.magGain[3]` (`c3:34-35`) | `compassConfig_t.magZero` / `magGain` (`sensors/compass.h:64-65`) | aligned raw-count shape; C3 carries the C4 result through the MSP tail | none | no (struct is internal) |
| `calibState_t { CALIB_IDLE … CALIB_ERROR }` (`c3:26-28`) | no iNav enum; iNav runs `accStartCalibration()` synchronously and reports via `accGetCalibrationAxisFlags()` (`fc/fc_msp.c:447`) | invented FSM | keep, mark `CUSTOM` (non-blocking state machine is an engineering requirement) | no |

### 2.9 C4 — magnetometer calibration (`ALIGNED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `magCalib_t.zero[3]` (`c4:27`) | `compassConfig_t.magZero` (`sensors/compass.h:64`) | aligned spelling and raw-count unit | none | no |
| `magCalib_t.gain[3]` (`c4:28`) | `compassConfig_t.magGain[3]` (`sensors/compass.h:65`) | aligned: one raw `int16` gain per axis, 1024 unity | none | no |
| `magCalibIsNeutral` / `magCalibLoadParams` / `magCalibStoreParams` (`c4:38`) | iNav applies `magZero`/`magGain` in `compass.c:455-475` | helper names only | optional rename | no |

### 2.10 O1 — PID (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `pid_t { kp, ki, kd }` (`o1:25-31`) | `pid8_t { P, I, D, FF }` (`flight/pid.h:82-87`) | **field set**: no `FF`; naming `kp` vs `P` | rename to `P`,`I`,`D` and add `FF` | **yes** for any C1 parameter name |
| `pid_t` merges configuration and runtime state (`integ`, `prevError`) | iNav splits `pidProfile_t` (config, `flight/pid.h:99-159`) from `pidState_t` (runtime, `flight/pid.c:68-110`) | **shape**: one struct for two lifetimes | split into `pidProfile_t`-shaped config and `pidState_t`-shaped state, or document the merge and keep `P/I/D/FF` names | **yes** — the wire reads a profile bank |
| no item/axis index | `pidBank_t.pid[PID_ITEM_COUNT]` (`flight/pid.h:89-91`), two banks `bank_fw`/`bank_mc` (`:101-102`) | **missing dimension** | add an item index to the type or the parameter names (`pid_roll_*`, `pid_pitch_*`, `pid_yaw_*`) | no |
| gains `q16_t` Q16.16 int32 (`o1:41`) | `u16` stored, `u8` on the wire (`fc/fc_msp.c:718-721`) | **width**: 65536× finer than the transport | keep Q16.16 internally; document the u8 mapping and clamp | no |
| `pidUpdate(p, error, rate, dtUs)` (`o1:34`) | no single function; `pidController` per axis, P/I/D/FF terms separately (`flight/pid.c:688-741`) | name and decomposition | keep; algorithms are out of scope | no |
| "Whether to add a feed-forward term — no in V4" (`o1:98`) | `FF` is mandatory in `pid8_t` and in `MSP2_PID` | **explicitly declined an iNav field** | reverse the decision: `FF` is part of the public surface even if it stays zero | **yes** |

### 2.11 O2 — mixer (`CUSTOM`, shape still divergent)

The per-channel freedom is a deliberate owner decision: `03-interface-and-acceptance.md:299`
(`D8 Free per-channel mixer with a default table | airframe change is a parameter
change`). It is **not** justified by a line in `AGENTS.md`. `AGENTS.md:85-92`
only fixes the build-time port/protocol binding and the PWM pin budget, which O2
does not violate. So: `CUSTOM`, justified by `03` §4 `D8`, with the provenance
rule in §5 allowing a `D<n>` row — but the *shape* below should still be
aligned, which is cheap and does not remove the freedom.

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `mixerSource_t { NONE, ROLL, PITCH, YAW, THROTTLE }` (`o2:25-28`) | `inputSource_e { INPUT_STABILIZED_ROLL … }` (`flight/servos.h:27-67`) | spelling and coverage: iNav enumerates ~60 sources (stabilised, RC, mix, programming) | rename to `inputSource_t` with `INPUT_*` values; keep the four axes as the project subset and document the subset | **yes** if `mix_*_src` values are persisted (numeric values change) |
| `mixerChannel_t.src` (`o2:31`) | `servoMixer_t.inputSource` (`flight/servos.h:108`) | name only | rename `src` → `inputSource` | **yes** for the `mix_<n>_src` parameter name only if the parameter is renamed too (recommended) |
| `mixerChannel_t.rate` as "microseconds at full deflection" (`o2:32`) | `servoMixer_t.rate` = −1000..+1000 (`flight/servos.h:109`); `servoParam_t.rate` = −125..+125 (`:127`) | **unit**: project mixes in µs, iNav mixes in a ratio | keep µs internally, document `rate_us = rate_inav × 0.5` (for ±1000) and state it in the row | no |
| `mixerChannel_t.neutral` (`o2:35`) | `servoParam_t.middle` (`flight/servos.h:126`) | name only | rename to `middle` | no |
| `mixerChannel_t.offset`, `.reverse` (`o2:33-34`) | no direct field: iNav has `min`/`max` around `middle`, direction via `rate` sign | **field set**: iNav has no offset/reverse; it has min/max | replace `offset`+`reverse` with `min`/`max` (offset is derivable; reverse is `rate` sign), or keep as `CUSTOM` and document the mapping | **yes** if parameters are renamed |
| one merged row (mix + limits) (`o2:30-36`) | two tables: `customServoMixers` (mix) and `servoParams` (limits) (`flight/servos.h:107-129`) | **shape**: iNav splits "where does it come from" from "what are its endpoints" | split §3 into `mixerRule_t` and `servoLimit_t`, or add a §3 note that the project row is the join of both | **yes** for the Configurator Servos tab, which speaks `min/max/middle/rate` |
| `mixerApply` (`o2:39`) | `servoMixer(float dT)` (`flight/servos.h:163`) | name only | optional | no |

### 2.12 O3 — output layer (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `rcOutputProcess(rc, ctl, mode)` (`o3:33-35`) | `mixTable()` + `writeMotors()` (`flight/mixer.h:123-124`) + `writeServos()` (`flight/servos.h:158`) | name and decomposition | keep the single entry point (engineering choice), document the three iNav steps it performs | no |
| `rcOutputBuildManualSetpoint` (`o3:38-39`) | no iNav function; RC → `rcCommand` happens in `fc/rc_controls` | invented helper | keep; mark `CUSTOM` | no |
| passthrough via `TARGET_PWM_CHANNEL_MAP` (`o3:72`; macro `b1-target-binding.md:75`, code `main/target_config.h:74,157`) | compile-time only for **pins** (`timerHardware_t.usageFlags`, `drivers/timer.h:101-110`); channel function/limits are runtime (`servoParams`, `customServoMixers`, `MSP_SET_SERVO_CONFIGURATION` `msp/msp_protocol.h:276`) | **conflates pin assignment with channel function** | keep the pin map (matches `timerHardware[]`), but move "which channel does what and its min/max/middle" to C1 parameters and `MSP_SERVO_CONFIGURATIONS` | **yes** |
| ARM on a compile-time channel: `TARGET_ARM_CHANNEL` (`o3:82`; `b1:68`), ARM threshold `TARGET_ARM_THRESHOLD_US` (`b1:69`), rearm ladder | `modeActivationCondition_t { modeId, auxChannelIndex, range }` (`fc/rc_modes.h:115-119`), `BOXARM = 0` (`fc/rc_modes.h:29`), `MSP_MODE_RANGES` (`fc/fc_msp.c:734-743`) | **model**: one hard-coded channel vs a table of activation conditions | delete the three macros from the control path; use `BOXARM` + an activation condition row | **yes** — this is the `r17` defect |
| throttle fixed by `TARGET_THROTTLE_CHANNEL` (`b1:70`; the manual mapping hard-codes ch3 at `o3:78-79`) | no iNav field: throttle is axis 2 of `rcCommand`, mapped by `rcmap` (`rx/rx.h:113`) and the `map` command (`fc/cli.c:3168-3198`) | invented macro | derive throttle from the channel map (`AERT`), do not add a channel constant | **yes** |
| failsafe preset 1500 µs / zero throttle (`o3:86-88`) | `failsafe_procedure` = LAND / DROP / RTH (`flight/failsafe.h:37`, `settings.yaml:808-811`) | **model**: a fixed pulse vs a procedure | keep the safe pulse as the LAND equivalent, but make the procedure a parameter (see O4) | **yes** |
| no runtime servo limits anywhere in §3 | `servoParam_t { min, max, middle, rate }` (`flight/servos.h:124-129`), `servoConfig_t.servoCenterPulse` (`:133-143`) | **absent contract** | add four parameters per output and the corresponding MSP message | **yes** |

This is the second confirmed structural defect after `r17`: the document's only
notion of "which channel is what" is a compile-time array, while iNav's
Configurator edits `min/max/middle/rate` at runtime.

### 2.13 O4 — failsafe (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `failsafeRequest_t { rcLost, imuUnhealthy, navFault }` (`o4:25-29`) | `failsafeConfig_t` (`flight/failsafe.h:32-46`) + `FAILSAFE_*` phase enum (`:50+`) | project models *inputs*; iNav models *configuration* and *phases* | keep the request as an internal evaluation, but add the config surface below | no |
| `failsafeEvaluate(rc, nowMs, imuValid, imuTimestampMs)` (`o4:31-34`) | `failsafeUpdate()`; RC-loss timing `PERIOD_RXDATA_FAILURE` (`flight/failsafe.h:26`) | name only | optional | no |
| `TARGET_RC_FAILSAFE_MS = 100` (`o4:44`; `b1:49`) | `failsafe_delay` in 0.1 s steps (`flight/failsafe.h:34`), `PERIOD_RXDATA_FAILURE = 200` (`:26`) | **value and model**: 100 ms compile-time vs 0.1 s-step parameter, iNav default detector 200 ms | make it a parameter `failsafe_delay`; document the boot default | **yes** |
| IMU age limit 200 ms (`o4:47`) | no iNav equivalent (IMU health handled by `sensorsMask`/task) | invented constant | mark `CUSTOM` | no |
| no `failsafe_*` parameters at all | `failsafe_procedure`, `failsafe_throttle_low_delay`, `failsafe_stick_threshold`, `failsafe_fw_roll_angle`, `failsafe_fw_pitch_angle`, `failsafe_fw_yaw_rate` (`fc/settings.yaml:800-830`), struct `flight/failsafe.h:32-46` | **absent contract** | add the parameter group; it is the Configurator Failsafe tab | **yes** |
| open question "different failures get different delays — no; one delay" (`o4:98`) | iNav separates RC-loss delay, recovery delay, off delay (`flight/failsafe.h:34-36`) | declined an iNav field | reverse: at minimum `failsafe_delay` + `failsafe_recovery_delay` | no |

### 2.14 O5 — control service (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `outputMode_t` (`o5:37-38`; declared "owned by `main/control/setpoint.h`" at `03:69`; enumerators `MANUAL`/`STAB`/`NAV` only appear as prose at `o3:70-76`) | `boxId_e` modes: `BOXARM`, `BOXANGLE`, `BOXNAVPOSHOLD`, `BOXNAVRTH`, `BOXNAVWP` (`fc/rc_modes.h:29-48`) | **model**: three exclusive internal modes vs an OR/AND set of activated boxes; additionally the type is referenced by two documents but **defined by none** | define it once (in `setpoint.h`) and rename to the iNav mode vocabulary; let `r23-rc-modes` own activation | no code break; **yes** for the Modes contract |
| `controlSetpoint_t { rollDeg, pitchDeg, yawRateDps, throttle }` (`o5:27-33`) | `rcCommand[4]` (roll/pitch/yaw setpoint, throttle) — iNav's setpoint vector | name only; units are deg / dps / normalized throttle in both | document `controlSetpoint_t` as `rcCommand` with named fields | no |
| angle limits roll 45 / pitch 30 (`o5:96`) | `pidProfile_t.max_angle_inclination[ANGLE_INDEX_COUNT]` (`flight/pid.h:118`) | invented parameter location | express as `max_angle_inclination_roll/pitch` parameters | no |
| rate limits 200/100 dps (`o5:97`) | `controlRateConfig_t.stabilized.rates[3]` (`fc/controlrate_profile_config_struct.h:37-41`) | invented names | use `rates` / `manual.rates` naming | no |

### 2.15 N1 — NMEA parser (`INVENTED`)

GPS rows below were re-checked against iNav 8.0.0
(`tools/reference/inav`) on 2026-11-13; non-GPS history keeps the
original 7.1.0-RC1 reference tree.

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `gnssFix_t.latE7` / `.lonE7` (`n1:27-28`) | `gpsLocation_t.lat` / `.lon`, E7 (`io/gps.h:118-119`) | name only | rename to `lat`/`lon` | no |
| `gnssFix_t.altMm` (`n1:29`) | `gpsLocation_t.alt`, **centimetres** (`io/gps.h:120`) | **unit**: mm vs cm | rename to `alt` and either store cm or document the ×10; do not keep a third unit in the chain | no (internal), but it feeds P4 |
| `speedCms` (`n1:30`) | `gpsSolutionData_t.groundSpeed`, cm/s (`io/gps.h:141`) | name only | rename to `groundSpeed` | no |
| `courseCdeg` (`n1:31`) | `gpsSolutionData_t.groundCourse`, 0.1 deg (`io/gps.h:142`; CRSF converts with `DECIDEGREES_TO_CENTIDEGREES`, `telemetry/crsf.c:216`) | **unit**: centideg vs decideg | rename to `groundCourse` and store decideg, or document the conversion at every use | no |
| `fixType` (`n1:32`) | `gpsFixType_e fixType` (`io/gps.h:135`) | aligned spelling, different type width | cite `gpsFixType_e` | no |
| `satellites` (`n1:33`) | `numSat` (`io/gps.h:136`) | name only | rename to `numSat` | no |
| `hdop` `uint16` "scale TBD" (`n1:34`, open question `n1:113`) | `hdop` with `HDOP_SCALE = 100` (`io/gps.h:123`, `:147`) | **undefined scale** that iNav already fixes | set `HDOP_SCALE` to 100 and cite the line | no |
| `valid` (`n1:36`) | `flags.hasNewData` / `validVelNE` etc. (`io/gps.h:126-133`) | iNav uses a flag set, not one bool | keep `valid` as a derived summary, mark `CUSTOM` | no |

### 2.16 N4 — waypoint math (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `waypoint_t { latE7, lonE7, altMm }` (`n4:27-31`) | `navWaypoint_t { lat, lon, alt, p1, p2, p3, action, flag }` (`navigation/navigation.h:424-432`) | **field set and names**: no `action`/`flag`, so a mission cannot be uploaded | rename `latE7`→`lat`, `lonE7`→`lon`; add `action` and `flag`; state `alt` in cm like iNav | no for code; **yes** for mission upload |
| `NAV_MAX_WAYPOINTS 16` (`n4:25`) | `NAV_MAX_WAYPOINTS 15` (`navigation/navigation.h:120`) | **name aligned, value differs** | adopt the iNav value or record a `CUSTOM` decision for 16 | no |
| `radiusM` in metres (`n4:38`) | `navConfig()->waypoint_radius` in metres | aligned | none | no |

### 2.17 N5 — navigation FSM (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `navState_t { NAV_MANUAL, NAV_WP, NAV_RTH, NAV_LOITER }` (`n5:26-28`) | two real enums: telemetry/status `MW_NAV_STATE_*` (`navigation.h:487-505`) and the internal FSM `NAV_STATE_*` (`navigation_private.h:246-300`, e.g. `NAV_STATE_RTH_TRACKBACK`, `NAV_STATE_WAYPOINT_IN_PROGRESS`) | **spelling and granularity**: no iNav symbol is called `NAV_MANUAL`, `NAV_WP`, `NAV_RTH` or `NAV_LOITER` | rename to `NAV_STATE_*` and either adopt the iNav substates or document a 4-state projection with an explicit mapping table | no (internal FSM) |
| mode selection `navSetMode(navState_t)` (`n5:31`) | no runtime setter; modes come from `boxId_e` activation (`fc/rc_modes.h:37-48`) | **model**: direct setter vs activated boxes | keep as an internal command, but the *user* mode names must be `BOXNAVRTH`/`BOXNAVWP`/`BOXNAVPOSHOLD` | no |
| no mapping to `MW_NAV_STATE_*` | `MSP2_INAV_STATUS` exposes nav state (`fc/fc_msp.c:452+`) | missing | add a mapping table `NAV_STATE_* → MW_NAV_STATE_*` in §3 | no |

The enum spelling matters because `MSP2_INAV_STATUS` and the OSD consume
`MW_NAV_STATE_*`; a telemetry consumer cannot decode `NAV_LOITER`.

### 2.18 N6 — altitude hold (`INVENTED`)

| Project symbol (doc:line) | iNav symbol (path:line) | Differs | Smallest alignment | Breaking change? |
|---|---|---|---|---|
| `altitudeHold_t { targetAltMm, climbCmd, homeAltMm }` (`n6:25-29`) | `NAV_STATE_ALTHOLD_INITIALIZE` / `_IN_PROGRESS` (`navigation_private.h:251-252`); `alt_hold_deadband` (`fc/settings.yaml:1703`) | name only; iNav has almost no alt-hold parameter surface | rename fields to `targetAlt`, `climbCmd`, `homeAlt` and state the unit; mark the struct `CUSTOM` | no |
| gains "conservative, tuned in SIL" (`n6:89`) | no named iNav gain (altitude hold reuses nav PIDs) | invented parameter | do not introduce `alt_*` gain parameters without a `CUSTOM` row | no |

---

## 3. Cross-cutting defects

Each item names the planning line that states the decision, so it can be fixed
by editing that line rather than by re-litigating architecture.

### 3.1 The template has no provenance section (root cause)

`docs/fc/components/README.md:18-32` lists ten mandatory sections; none is
provenance. `README.md:36-37` then makes §3 normative. Consequence: 40 contracts
were written with no reference point, and only `p2` cites iNav by line. Fixing
this single file prevents the next generation from reintroducing `r17`.

### 3.2 `r17` invented `arm_channel` / `mode_channel` (confirmed)

- Origin: `TASKS.md:35` — "Configurable ARM and mode channels (`arm_channel`,
  `mode_channel`) instead of hardcoded 5/7".
- Seed in the planning layer: `03-interface-and-acceptance.md:320` — open
  question 8, "Mode channel and switch positions | O5 | V4.4 | channel 6". A
  single mode channel is a planning decision, not a code accident.
- Correct model: `modeActivationCondition_t { boxId_e modeId; uint8_t
  auxChannelIndex; channelRange_t range; }` (`fc/rc_modes.h:110-119`), with
  `range` in 25 µs steps from 900 to 2100 (`fc/rc_modes.h:96-109`), plus
  `MODE_OPERATOR_OR` / `MODE_OPERATOR_AND` (`:121-124`), `BOXARM = 0`
  (`:29`), and the wire form `MSP_MODE_RANGES` (`fc/fc_msp.c:734-743`).
- Status: `TASKS.md:41` (`r23-rc-modes`) already plans the replacement, and
  `components/rc-modes.md` (pending `r23-rc-modes`) does not exist → **NEW, no document**. This
  audit records the gap, it does not design that document.

### 3.3 Compile-time channel map vs runtime servo configuration

- Project: `TARGET_ARM_CHANNEL` (`main/target_config.h:67,146`),
  `TARGET_THROTTLE_CHANNEL` (`:69,148`), `TARGET_PWM_CHANNEL_MAP`
  (`:74,157`), restated as normative in `b1-target-binding.md:68-75` and used
  by `o3-output-layer.md:72`.
- iNav: pins are compile-time (`timerHardware_t.usageFlags`,
  `drivers/timer.h:101-110`), but everything a user configures is runtime:
  `servoParams` min/max/middle/rate (`flight/servos.h:124-129`),
  `customServoMixers` (`:107-115`), `MSP_SERVO_CONFIGURATIONS` /
  `MSP_SET_SERVO_CONFIGURATION` (`msp/msp_protocol.h:256,276`), and mode
  activation (`fc/rc_modes.h:115-119`).
- `o3-output-layer.md` never mentions runtime servo configuration at all: §3
  (`o3:26-40`) has three functions and no limit/centre parameters, and §4
  (`o3:66-89`) routes MANUAL through `TARGET_PWM_CHANNEL_MAP`.
- Verdict: the pin map is `CUSTOM` and acceptable (`AGENTS.md:85-92`); the
  channel function is `INVENTED` and blocks the Servos/Modes tabs.
- Adjacent hole: `outputMode_t` is referenced at `o5-control-service.md:37-38`
  and declared "owned by `main/control/setpoint.h`" at
  `03-interface-and-acceptance.md:69`, but **no document defines its
  enumerators**. The words MANUAL/STAB/NAV exist only as prose in
  `o3-output-layer.md:70-76`. A type with no defining document cannot be
  provenance-checked at all, which is the same template defect as §3.1
  expressed at the type level.

### 3.4 O1 vs the P/I/D/FF set and the profile/state split

`o1-pid.md:25-31` defines one `pid_t` with `kp/ki/kd`, and
`o1-pid.md:98` explicitly declines feed-forward ("Whether to add a
feed-forward term | no in V4"). iNav's public gain type is
`pid8_t { uint16_t P, I, D, FF; }` (`flight/pid.h:82-87`), stored per item in
two banks (`bank_fw`, `bank_mc`, `flight/pid.h:101-102`) and exposed as
`PID_ITEM_COUNT × {P,I,D,FF}` u8 on `MSP2_PID` (`fc/fc_msp.c:716-726`).
Configuration and runtime state are separate types: `pidProfile_t`
(`flight/pid.h:99-159`) and `pidState_t` (`flight/pid.c:68-110`). Declining `FF`
removes a field the wire requires; merging the two lifetimes makes a profile
bank unrepresentable.

### 3.5 O4 defines behaviour but no failsafe parameters

`o4-failsafe.md:20-35` is the whole interface: one request struct and one
function. There is no `failsafe_*` name anywhere. iNav's
`failsafeConfig_t` (`flight/failsafe.h:32-46`) carries twelve fields, all
exposed in `fc/settings.yaml:800-830`, and the procedure is an enum
(`failsafe_procedure`, LAND/DROP/RTH). The project substitutes a compile-time
100 ms constant (`o4:44`) for `failsafe_delay` (0.1 s steps, iNav detector
200 ms at `flight/failsafe.h:26`) and a fixed 1500 µs pulse for the procedure.
The Configurator Failsafe tab is therefore unimplementable from this contract.

### 3.6 C1: flat `name/value` vs `PG_REGISTER`, and the `MSP_PID` question

The comparison in the brief needs one correction: iNav's *CLI* surface is
already a flat `name = value` table generated from `fc/settings.yaml`
(`setting_t`, `fc/settings.h:65-71`), so the flat model is **not** the defect.
The defects are the two things `settings.yaml` carries that `paramDef_t` does
not:

1. `table:` — a lookup table, required for the `Allowed values:` range line
   (`p2-console-router.md:436`) and for symbolic `set` values. The project's
   `serialrx_provider` (`c1:124`) is a `U8 0..255` with no table, so
   `set serialrx_provider = CRSF` cannot work, while iNav's is a lookup
   (`fc/settings.yaml:673-675`).
2. PG identity — `PG_REGISTER` groups and versions
   (`config/parameter_group.h:148-159`) are what `MSP2_COMMON_SETTING_INFO`
   reports (`msp/msp_protocol_v2_common.h:26`). C1 has one global version
   (`c1:46`) and no per-group id.

`MSP_PID` itself does not exist in iNav 7.1.0-RC1; `MSP2_PID` does
(`msp/msp_protocol_v2_inav.h:73`). The flat table can hold the values, but it
cannot emit the packed `PID_ITEM_COUNT × 4 × u8` payload without an explicit
item→name map, which no document contains. Section 2.7 also records the
invented §10 names (`serial_port_N_function`, `serial_port_N_baud`,
`serialrx_uart`): none of them exists in `fc/settings.yaml`.

### 3.7 N5 enum spelling

`n5-nav-fsm.md:26-28` invents `NAV_MANUAL/NAV_WP/NAV_RTH/NAV_LOITER`. iNav has
two real spellings: `MW_NAV_STATE_*` for telemetry (`navigation.h:487-505`) and
`NAV_STATE_*` for the FSM (`navigation_private.h:246-300`). Neither contains
`NAV_MANUAL` or `NAV_LOITER`. Because `MSP2_INAV_STATUS` publishes
`MW_NAV_STATE_*`, an invented spelling is not decodable by an iNav consumer.

### 3.8 P1: every message, and which payload was written without quoting iNav

`p1-msp-fc.md:29-38` lists five messages. Status per message:

| Message | Payload defined in the doc? | iNav quoted? | Finding |
|---|---|---|---|
| `MSP_API_VERSION` | yes, 0 / 2.5 | no, but correct (`msp_protocol.h:59-62`) | cite the lines |
| `MSP_FC_VARIANT` | yes, `INAV` | n/a (aligned) | correct; iNav `INAV` (`msp_protocol.h:70`) |
| `MSP_STATUS` | partial ("cycle time, sensor mask, mode flags") | no | **field set incomplete** (`fc_msp.c:429-442`) |
| `MSP_RAW_IMU` | partial ("accel, gyro, mag") | no | **units unspecified** (`fc_msp.c:473-488`) |
| `MSP_ATTITUDE` | yes, 0.1 deg for all three | no | **yaw unit wrong** (`fc_msp.c:612-616`) |

Four of five payloads were defined without quoting iNav, which is precisely the
failure mode the brief predicts. Additionally, `TASKS.md:14` records five more
handlers (`RC_TUNING`, `PID`, `MOTOR_CONFIG`, `FEATURE_CONFIG`,
`BOARD_ALIGNMENT`) that have **no** planning-level payload specification at all,
and `TASKS.md:36` plans `MSP_SET_PID`, a message that does not exist in iNav 7.1.0-RC1.

### 3.9 P2: the one provenanced document — verification result

`p2-console-router.md:21-26` states the facts come from
`fc/cli.c` via `docs/fc/evidence/P2/inav-cli-facts.md`, and Appendix A
(`:780-849`) carries an `iNav source` column. Spot-checking the quoted literals
and grammars against `fc/cli.c`:

| Claim (doc:line) | Source | Result |
|---|---|---|
| prompt `"\r\n# "` (`:60`, `:207`) | `cli.c:601-605` (`cliPrompt`) | **matches** |
| entry banner (`:200`, `:210`) | `cli.c:4541` | **matches** (non-minimal form) |
| exit text + `Rebooting` (`:268`, `:281-282`) | `cli.c:3252-3270`, `cli.c:3212` | **matches** |
| `### ERROR: unavailable` (`:316`, `:549`) | `cli.c:2952` | **matches** |
| `### ERROR: Unknown command, try 'help'` (`:259`, `:558`) | `cli.c:4503` | **matches** |
| `version` two lines (`:397-399`, `:401`) | `cli.c:3922-3937` | **matches** (0.1 deg irrelevant here) |
| `status` first line without `#` (`:406`, `:413`) | `cli.c:3681-3684` | **matches**; the doc's `#`-prefix distinction is real |
| `status` load/cycle/rates line (`:409`, `:414-415`) | `cli.c:3804-3806` | **matches** word order |
| `help` format (`:111-131`, `:358-378`) | `cli.c:4402-4418` | **matches**; NULL description + args → `\r\n\t<args>` |
| `get` substring semantics (`:422-424`) | `fc/settings.c:102-106` (`strstr`) + `cli.c:3520-3554` | **matches** |
| `get` range literals (`:434-438`) | `cli.c:546-560` | **matches** |
| `set` exact match, case-insensitive (`:142`, `:469-475`) | `fc/settings.c:108-112`, `cli.c:3560-3662` | **matches** |
| `defaults noreboot` (`:524-526`) | `cli.c:3502-3519` (`checkCommand(cmdline,"noreboot")`) | **matches** |
| `save` = `Saving` + reboot (`:530-534`) | `cli.c:3482-3499` | **matches** |
| `dump` / `diff` skeleton (`:482-501`) | `cli.c:4038`, `:4146`, `:4195`, `:508-519` | **matches** |
| `aux` grammar (`:794`) | `cli.c:712-753` (index + 4 validated args) | **matches** |
| `mmix` grammar (`:822`) | `cli.c:1098-1143` (`reset` or index + 4 floats) | **matches** |
| `smix` grammar (`:841`) | `cli.c:1951-2010` (`<rule> <servo> <source> <rate> <speed> <conditionId>`) | **matches** |
| `map` "4 chars from AERT" (`:820`) | `rcChannelLetters = "AERT"` (`rx/rx.c:68`), length 4 | **matches** |
| `pid` grammar (`:838`) | `cli.c:4371-4374` (programming-framework PID) | **matches verbatim** |
| `serial` grammar (`:833`) | `cli.c:789-885` | **partially matches**: the handler takes `<id> <functionMask \| +func \| -func> [4 bauds]` and requires at least 2 args; the doc's `[mspBaud]…` sequence is a summary, not a grammar |
| commands absent in iNav (`:851-859`) | no `board_name`/`board_align`/`boot`/`flash`/`mixer` in `cmdTable` (`cli.c:4276-4400`) | **matches** |

Promised commands whose **grammar is still undefined** in the document (the
`iNav source` column points at a handler, but no syntax is given):

| Command | iNav grammar exists at | Doc state |
|---|---|---|
| `servo` | `cli.c:1880-1948` — `<index> <min> <max> <middle> <rate>` (rate ±125) | Appendix A says "no table grammar (NULL)" and gives no syntax → **undefined**, and it is exactly the command that would carry the runtime servo limits O3 lacks |
| `adjrange` | `cli.c:998-1040` — index + adjustmentIndex + auxChannelIndex + range | **undefined** |
| `rxrange` | `cli.c:1167-1200` — `reset` or `<index> <min> <max>` | **undefined** |
| `feature`, `beeper` | `cli.c:2905+`, `:1600+` — `list` or `+/-name` | syntax given, value names not |
| `led`, `color`, `mode_color`, `bootlog`, `bind_rx`, `dfu`, `eleres_bind`, `flash_*`, `fwapproach`, `gpspassthrough`, `msc`, `resource`, `memory`, `safehome`, `tasks`, `temp_sensor`, `sd_info`, `wp` | defined in `cli.c` | **undefined** (stubs today, but the document claims the stub grammar is inherited from iNav) |

Verbatim source for the three grammars above, because the difference between
"in the table" and "only in the handler" is the whole finding:

```c
/* fc/cli.c:4371-4374 — the one grammar P2 reproduces exactly */
CLI_COMMAND_DEF("pid", "configurable PID controllers",
    "<#> <enabled> <setpoint type> <setpoint value> <measurement type> <measurement value> <P gain> <I gain> <D gain> <FF gain>\r\n"
    "\treset\r\n", cliPid),

/* fc/cli.c:4357 and 4361 — args are NULL, so the CLI has no grammar string */
CLI_COMMAND_DEF("serial", "configure serial ports", NULL, cliSerial),
CLI_COMMAND_DEF("servo", "configure servos", NULL, cliServo),
```

```c
/* fc/cli.c:1920 — where the servo grammar actually lives */
enum {INDEX = 0, MIN, MAX, MIDDLE, RATE};
```

`help` therefore prints `serial - configure serial ports` and
`servo - configure servos` with no argument line, exactly as P2's Appendix B
suffixes claim; but a caller cannot learn the grammar from `help`. That is why
Appendix A's "no table grammar (NULL)" is true about the table and still leaves
the grammar undefined.

One contract mismatch inside P2: `p2:142` requires
`paramSet(name, text)` with text semantics, while `c1-param-table.md:42`
declares `paramSet(const char *name, int32_t in, int32_t *applied)`. Two
planning documents disagree about the same function signature; P2 must not be
generated against a function that C1 does not own.

### 3.10 Units that diverge before the wire

Three unit decisions propagate into MSP/CRSF and are therefore public.

#### 3.10.1 Altitude: millimetres vs centimetres

`02-coordinate-and-units.md:123-125` fixes altitude in millimetres, positive up.
iNav's `gpsLocation_t.alt` is centimetres (`io/gps.h:120`), CRSF altitude is
metres + 1000 (`telemetry/crsf.c:217`), and `MSP_ALTITUDE` uses centimetres
(`fc/fc_msp.c:634-639`). Consequences: `n1:29` (`altMm`), `n4:30`, `n6:26,28`,
`p4:42`. This is not a reason to abandon millimetres internally; it is a reason
to require an explicit conversion row at each wire boundary (the document
currently says "TBD" at `p4:42`).

#### 3.10.2 `MSP_ATTITUDE` yaw

`p1-msp-fc.md:48` and `02-coordinate-and-units.md:49` state yaw is 0.1 deg on
the MSP wire, and `v1-attitude.md:144` calls that "iNav wire format". iNav
writes `DECIDEGREES_TO_DEGREES(attitude.values.yaw)` = `yaw / 10`
(`fc/fc_msp.c:612-616`, macro `common/maths.h:45`), i.e. **whole degrees**. A
0.1-deg yaw is 10× too large for a stock consumer. This is the clearest
single-line unit error in the planning layer.

#### 3.10.3 CRSF 0x1E attitude

`p4-crsf-attitude.md:37` states `int16, 0.1 deg`. iNav sends
`CRSF_FRAMETYPE_ATTITUDE` (`rx/crsf.h:93`, payload size 6 at `rx/crsf.h:51`) as
**pitch, roll, yaw** in radians × 10 000, via `decidegrees2Radians10000`
(`telemetry/crsf.c:310-327`). Wrong unit, wrong order, wrong encoding.

### 3.11 Field names in the public snapshots (m4 / s4 / c3 / c4)

Summary of §2.3, §2.2, §2.8, §2.9 against the types the brief named:

- `imu_t` **does not exist in iNav 7.1.0-RC1**. The nearest real types are
  `gyroDev_t` (`drivers/accgyro/accgyro.h:44-55`), `accDev_t` (`:57+`),
  `magDev_t` (`drivers/compass/compass.h:24-37`) and
  `attitudeEulerAngles_t` (`flight/imu.h:31-41`). Any finding written against
  `imu_t` would be an invented comparison; this audit does not make one.
- `gyroDev_t` fields that the project renamed: `gyroADCRaw`→`gx/gy/gz`,
  `gyroZero`→`gyroBias`, `accADCRaw`→`ax/ay/az`.
- `compassDev_t` does not exist either; the type is `magDev_t` and its field is
  `magADCRaw` (`drivers/compass/compass.h:35`). The project's `magSample_t`
  audited under S4.
- Calibration fields are the clearest rename-only defects:
  `gyroZero`→`gyroBias`, `accZero`→`accelOffset`, `accGain`→`accelScale`,
  the MAG fields are now aligned: `magZero`→`zero[3]` and
  `magGain[3]`→`gain[3]`, both raw counts.

---

## 4. Ranked fix list

Severity 1 = a Configurator / CLI / parameter contract cannot be expressed and
must change before more code is written. Severity 2 = confusing divergence,
cosmetic or migration-only, but on a wire or a user path. Severity 3 = naming
only, internal.

| # | Sev | Owning document | Symbol / decision | Fix |
|---|---|---|---|---|
| 1 | 1 | `components/README.md` | template §1 (`README.md:18-32`) | add `## 0. Provenance` (text in §5.1) |
| 2 | 1 | `components/p1-msp-fc.md` | `MSP_FC_VARIANT = "INAV"` (`p1:34`) | done 2026-10-27: emits `"INAV"` (`msp/msp_protocol.h:70`) |
| 3 | 1 | `components/p1-msp-fc.md`, `02-coordinate-and-units.md`, `v1-attitude.md` | `MSP_ATTITUDE` yaw range (`p1:48`, `02:49`, `v1:144`) | yaw in whole degrees (`fc/fc_msp.c:612-616`) |
| 4 | 1 | `components/p1-msp-fc.md` | `MSP_STATUS` / `MSP_RAW_IMU` payloads (`p1:35-36`) | quote the iNav field order and units (`fc/fc_msp.c:429-442`, `:473-488`) |
| 5 | 1 | `components/p1-msp-fc.md` | missing `MSP_MODE_RANGES`, `MSP_SERVO_CONFIGURATIONS`, `MSP2_PID`, `MSP2_COMMON_SETTING*` | add the five messages with quoted layouts |
| 6 | 1 | `components/c1-param-table.md` | `paramDef_t` (`c1:30-38`) | add lookup table + PG id/version; unblocks `Allowed values:` and `MSP2_COMMON_SETTING_INFO` |
| 7 | 1 | `components/c1-param-table.md` | `serial_port_N_function/baud`, `serialrx_uart` (`c1:118-125`) | rename to `serial_port_N_function_mask` + baud indices, or record a `D<n>`; delete `serialrx_uart` |
| 8 | 1 | `components/o1-pid.md` | `pid_t { kp, ki, kd }` (`o1:25-31`), FF declined (`o1:98`) | rename to `P/I/D/FF`, add item index, split profile/state |
| 9 | 1 | `components/o3-output-layer.md`, `b1-target-binding.md` | `TARGET_ARM_CHANNEL`, `TARGET_ARM_THRESHOLD_US`, `TARGET_THROTTLE_CHANNEL` (`o3:82`, `b1:68-70`) | replace with `modeActivationCondition_t` (`fc/rc_modes.h:110-119`); owner: `r23-rc-modes` |
| 10 | 1 | `components/o3-output-layer.md` | no runtime servo limits (`o3:26-40`) | add `min/max/middle/rate` parameters + `MSP_SERVO_CONFIGURATIONS` |
| 11 | 1 | `components/o4-failsafe.md` | no `failsafe_*` parameters (`o4:20-35`) | add the `failsafeConfig_t` parameter group (`flight/failsafe.h:32-46`) |
| 12 | 1 | `components/o2-mixer.md` | merged mix+limits row (`o2:30-36`) | split `mixerRule_t` / `servoLimit_t`; rename `src`→`inputSource`, `neutral`→`middle` |
| 13 | 2 | `components/p4-crsf-attitude.md` | 0x1E payload (`p4:37`) | pitch,roll,yaw in rad×10 000 (`telemetry/crsf.c:318-327`) |
| 14 | 2 | `components/p4-crsf-attitude.md` | position frame widths TBD (`p4:42-46`, `:91-93`) | quote the 0x02 GPS layout (`telemetry/crsf.c:200-220`) |
| 15 | 2 | `components/c4-mag-calibration.md` | `matrix[9]` (`c4:28`) | done: reduced to raw `zero[3]`/`gain[3]` |
| 16 | 2 | `components/c3-calibration.md` | `gyroBias`/`accelOffset`/`accelScale`, mag fields (`c3:31-35`) | rename to `gyroZero`/`accZero`/`accGain`; drop mag from C3 |
| 17 | 2 | `components/n1-nmea-parser.md` | `latE7`/`lonE7`/`altMm`/`speedCms`/`courseCdeg`/`hdop` (`n1:27-34`) | adopt `gpsLocation_t`/`gpsSolutionData_t` names and `HDOP_SCALE` 100 |
| 18 | 2 | `components/n4-waypoint.md` | `waypoint_t` (`n4:27-31`) | rename fields, add `action`/`flag` (`navigation.h:424-432`) |
| 19 | 2 | `components/n5-nav-fsm.md` | `navState_t` (`n5:26-28`) | use `NAV_STATE_*` spelling + `MW_NAV_STATE_*` mapping |
| 20 | 2 | `components/n6-altitude-hold.md` | `altitudeHold_t` (`n6:25-29`) | rename fields and unit; no invented `alt_*` gains |
| 21 | 2 | `components/o5-control-service.md`, `03-interface-and-acceptance.md` | `outputMode_t`: referenced at `o5:37-38`/`03:69`, defined nowhere | define it once in `setpoint.h`; use `boxId_e` vocabulary (`fc/rc_modes.h:29-48`) |
| 22 | 2 | `components/o4-failsafe.md` | 100 ms constant, single delay (`o4:44`, `:98`) | `failsafe_delay` + `failsafe_recovery_delay`; document default |
| 23 | 2 | `components/h4-uart-gnss.md` | port fixed at build time (`h4:43`) | mark macros as boot defaults; runtime from `serial_port_*` |
| 24 | 2 | `components/p3-bridge-base.md` | `rcChannels_t.us/count` (`p3:36-37`) | document as `rcChannel_t.raw` + count |
| 25 | 2 | `TASKS.md` | `r18-msp-set` "`MSP_SET_PID`" (`TASKS.md:36`) | `MSP2_SET_PID` (`msp/msp_protocol_v2_inav.h:74`) |
| 26 | 3 | `components/s4-sensor-bus.md` | `imuSample_t`/`baroSample_t`/`magSample_t`/`sensorHealth_t` | rename to `acc[]`/`gyro[]`/`mag[]`; `CUSTOM` note |
| 27 | 3 | `components/m4-attitude-service.md` | `rollCentideg`/`pitchCentideg`/`yawCentideg`, `attitudeSnapshot_t` | rename to `roll/pitch/yaw`, `attitudeEulerAngles_t` |
| 28 | 3 | `components/m2-quaternion.md` | `quat_t { w,x,y,z }` (`m2:23-25`) | document `q0..q3` spelling (`common/quaternion.h:28-31`) |
| 29 | 3 | `components/p1-msp-fc.md` | `mspFcHandle` (`p1:25`) | optional alias to `mspFcProcessOutCommand` |
| 30 | 3 | `components/p4-crsf-attitude.md` | `crsfBuild*Frame` (`p4:25-27`) | optional alias to `crsfFrameAttitude`/`crsfFrameGps` |

Ordering note: fixes 2-5 are the minimum to let a stock Configurator connect and
display attitude; fixes 6-7 are the minimum to read/write a parameter; fixes
8-12 are the minimum for the PID, Servos, Modes and Failsafe tabs. Nothing
below #12 unblocks a tab.

---

## 5. Proposed provenance rule text

Both blocks are drafts; neither is applied.

### 5.1 New mandatory section for `docs/fc/components/README.md`

Insert `## 0. Provenance` immediately before the `## 1. Naming and template`
heading (`README.md:12`), and add `## 0. Provenance` to the section list at
`README.md:18-32`.

```markdown
## 0. Provenance

This project is **iNav-shaped and ported from iNav**. Every public name —
type, struct field, enum value, parameter, CLI token, MSP field — must be
traceable to iNav 7.1.0-RC1 under `tools/reference/inav-7.1.0-rc1/src/main/`.
(The "independently implemented" wording that this block used to carry is
withdrawn; see the note at the top of this document.)

Every component document starts with this table, before §1:

| Public symbol | iNav file:line | Relation | Note |
|---|---|---|---|
| `pid8_t.P` | `flight/pid.h:83` | same | `u8` on the `MSP2_PID` wire |
| `mixerChannel_t` | — | CUSTOM | `03` §4 `D8`; no iNav counterpart |
| `quat_t` | `common/quaternion.h:29` | rename | iNav spells the fields `q0..q3` |

`Relation` is one of:

- `same` — identical spelling and meaning.
- `rename` — the iNav spelling is adopted; the project name is an alias.
- `reshape` — same concept, different field set, units or order; the difference
  is written in `Note`.
- `CUSTOM` — deliberate deviation, justified by an `AGENTS.md` line or a
  numbered decision in `03-interface-and-acceptance.md` §4 (`D<n>`).

Rules:

1. A public symbol with no row in this table is a contract defect. The §3
   interface is not accepted, even if its tests pass.
2. `iNav file:line` must define or document the symbol, not merely call it.
3. A component with no iNav-visible surface writes exactly:
   `Provenance: NOT_APPLICABLE — engineering layer, no iNav-visible symbol.`
4. Renaming a shipped parameter or MSP field also requires a `C2` blob version
   bump and a migration note in §10.
```

### 5.2 New subsection for `docs/fc/03-interface-and-acceptance.md`

Append as `### 4.1` under `## 4. Decision record` (`03:286`), and extend the L0
exit line in `01-component-plan.md:184` with the gate clause.

```markdown
### 4.1 Provenance gate (blocking)

No interface in §1 is frozen until every public symbol in it has a provenance
row in its component document (`docs/fc/components/README.md` §0).

- A `NOT_APPLICABLE` component is exempt, but must say so with the exact
  sentence in `README.md` §0 rule 3.
- A `CUSTOM` symbol requires an `AGENTS.md` line or a `D<n>` row in §4.
- An MSP command, CLI command, parameter name or enum value without an
  `tools/reference/inav-7.1.0-rc1/src/main/...:line` citation does not ship.
- The gate is checked at L0 contract freeze and re-checked at every layer
  acceptance. A missing row fails the layer.
```

Enforcement consequence: with this text in place, `arm_channel` /
`mode_channel` would have failed at L0, because neither has an
`tools/reference/inav-7.1.0-rc1/src/main/...:line` row and no `D<n>` records them.

---

## 6. What this audit did not cover

- Code behaviour, including whether a doc and its implementation already
  disagree. That is the parallel code-level audit. Where `TASKS.md` shows the
  code has moved ahead of the plan (`r1-msp`, `r18-msp-set`), this document
  records the *planning* gap only.
- `main/rx/` (`r21-rx`): `NEW, no document`. No receiver-abstraction findings
  are invented here.
- `main/fc/rc_modes.*` and `components/rc-modes.md` (pending `r23-rc-modes`) (`r23-rc_modes`):
  `NEW, no document`. The audit only cites the iNav model that the new document
  must follow (`fc/rc_modes.h:110-119`).
- IBUS/CRSF frame specs outside iNav (`tools/ibus_host`, `tools/crsf_host`)
  are treated as external protocol references, not as iNav surface, except
  where iNav also implements them (`telemetry/crsf.c`).
- Any fix. Every recommendation in §4 is a proposal; nothing was applied.
