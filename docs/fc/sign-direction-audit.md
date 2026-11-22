# Sign and Direction Audit — 2026-11-09

Status: **iNav-native sign contract implemented in the working tree
(2026-11-11)** — host-tested and firmware-build-tested; hardware motion
verification pending.

Authority: **iNav 8.0.0** source in `/home/felix/Downloads/inav`.
The project's own comments and `docs/fc/02-coordinate-and-units.md` are
treated as *claims to verify*, not as the reference.

This document covers every sign-bearing value found in the current tree:
sensor axes, attitude, RC input, control, mixer, servo/PWM output, navigation,
altitude, launch/autoland/failsafe, MSP/CRSF/IBUS/OSD, HIL, parameters and
storage.

The INAV-X-Plane-HITL plugin signs quoted in this document
(`simData.cpp:318-337`) are the **simulator wire protocol**, not iNav's internal
body frame. They describe a protocol boundary and are not used as the internal
contract.

---

## 0. Implementation status (2026-11-11)

The 2026-11-11 correction replaces the A2 pitch-boundary patches with the
iNav-native internal contract. The custom `imu_axis_perm` / `imu_axis_sign`
mount layer was also removed on 2026-11-11. The standard iNav sensor alignment
is not automatic: the intentional inverted mounting is preserved and only the
airframe `align_board_roll/pitch/yaw` layer remains. Sections §1-§10 below are the original
2026-11-09 audit record and keep their audit-time wording; §11 is the current
resolution.

### 0.1 iNav-native internal contract

- Body frame: **X forward, Y left, Z up**, right-handed.
- Euler signs: roll positive **right-wing-down**; pitch positive
  **nose-down**; yaw is the **compass heading**, clockwise positive,
  0..35999 centidegrees.
- iNav `imuUpdateEulerAngles()` (`src/main/flight/imu.c:566-568`, yaw wrap
  `:570-571`) extracts
  `roll = atan2(R21, R22)`,
  `pitch = pi/2 - acos(-R20)`,
  `yaw = -atan2(R10, R00)`, then adds 3600 to a negative yaw.
- `quatToEuler()` extracts exactly that iNav Euler triple, including the
  compass yaw wrap. `quatFromEuler()` builds the half-angles with
  `-yaw / 2` (`src/main/flight/imu.c:246-247`), so the stored quaternion and
  the published Euler angles share one iNav-native convention.
- Publication is direct: `publishSnapshot()` and `publishInvalidSnapshot()`
  publish `quatToEuler()` unchanged. There is **no** `-roll`, `-pitch` or
  `36000 - yaw` reflection. `publishTruthSnapshot()` passes the HIL truth
  Euler through unchanged.
- Sensor preparation: `main/attitude/attitude.c` stores the exact sample handed
  to Mahony after gyro bias, accelerometer calibration and board rotation
  (`s_preparedImu`), matching iNav `gyroADCf` after
  `applySensorAlignment()`/`applyBoardAlignment()`
  (`src/main/sensors/gyro.c:476-483`). `main/control/control.c` reads that
  sample through `attitudeGetPreparedImu()`.
- Control rates: `rollRate = +gx`, `pitchRate = +gy`, `yawRate = +gz` from the
  prepared sample. iNav copies `gyro.gyroADCf[axis]` into
  `pidState[axis].gyroRate` with no negation
  (`src/main/flight/pid.c:1191-1192`). In the right-handed X-forward/Y-left/
  Z-up frame, `+gx` is right roll, `+gy` is nose-down pitch and `+gz` turns
  left (clockwise-decreasing heading).
- `MSP_RAW_IMU` and HIL transmit the internal body values with no extra axis
  negation (`src/main/fc/fc_msp.c:480-495` for `MSP_RAW_IMU`,
  `:4040-4050` for the HIL sample). Only the unit conversion remains
  (accel `/4`, gyro `/16`).
- Mount: only signed permutations with `det(M) = +1` are accepted, matching
  the proper rotations available in iNav
  `applySensorAlignment()` (`src/main/sensors/boardalignment.c:112-160`).
  A `det = -1` reflection is rejected to identity with a warning; no
  determinant factor is applied to the gyro.

Removed patches (do not reintroduce):

| Removed patch | Former location |
|---|---|
| `-roll`, `-pitch`, `36000 - yaw` publication reflection | `publishSnapshot()`, `publishInvalidSnapshot()` |
| `pitchRate = -gy`, `yawRate = -gz` | `controlRunAttitudeLoop()` |
| `ay`, `gy`, `gz` negations | `MSP_RAW_IMU` and HIL sample ingest |
| `det(M)` gyro factor | mount/attitude path |
| reflection mount maps | `imuMountLoad()` |

### 0.2 Finding status

Rows below are the original 2026-11-09 findings kept as history. "Superseded"
means the 2026-11-11 correction removed the boundary patch that row describes;
the current verdict is in §11.

| ID | Status | Fix / evidence |
|---|---|---|
| S-01 | **Superseded by §11** | The `-pitch` publication patch was removed; `publishSnapshot()` now publishes `quatToEuler()` directly. |
| S-02 | **Retained** | `main/control/pid.c` `pidLevelComputeTarget()` subtracts positive-up trim in the nose-down target; `test_pid` asserts the negative trim target. This is iNav parameter semantics, not one of the removed boundary patches. |
| S-03 | **Fixed (host-tested)** | `main/fc/input_table.c` writes iNav angle pitch directly; `test_control` `test_stab_nose_up_attitude_commands_nose_down`. |
| S-04 | **Fixed (host-tested)** | Manual yaw negated in `main/fc/input_table.c`; `test_input_table` `test_manual_pitch_and_yaw_follow_inav_sign`. |
| S-05 | **Superseded by §11** | The HIL accel Y negation was removed; the HIL virtual sensor now feeds the internal body value directly. Real board accel Y still unverified. |
| S-06 | **Superseded by §11** | The HIL gyro Y/Z negation was removed; the real MPU gyro and accel physical axes remain **unverified**. Do not read this as a hardware fix. |
| S-07 | **Superseded by §11** | `MSP_RAW_IMU` now reports the prepared internal body vector with no negation; only `/4` and `/16` scaling remains. |
| S-08 | **Fixed (host-tested)** | `MSP_COMP_GPS` whole-degree direction; `test_msp_fc` `test_comp_gps_payload`. |
| S-09 | **Superseded by §11** | Publication is direct, so the old wire-side pitch adaptation is gone. `attitudePitchToInavCdeg()`/`attitudePitchFromInavCdeg()` remain identity helpers. |
| S-10 | **Fixed (host-tested)** | Tests were updated to the iNav-native signs; see `test_attitude`, `test_control`, `test_input_table`, `test_pid`, `test_msp_fc`, `test_crsf_telem`, `test_nav`, `test_fw_autoland`, `test_quat`, `test_fixed_composition`. |
| S-11 | **Retained** | `main/fc_main.c` and `main/nav/nav.c` negate positive-climb/positive-up values when writing `pitchDeg`; `test_nav` asserts the direct positive-dive failsafe pitch. Cross-track direction and the full land/dive path remain open. |
| S-12 | **Superseded by §11** | HIL truth and control are direct; the accel Y and gyro Y/Z protocol adapters were removed. |

### 0.3 Verification evidence (2026-11-11)

- host tests: `ctest` in `test/build` → **89/89 passed, 0 failed**;
- firmware builds: C6 `598672` bytes, S3 `576064` bytes;
- the C6 image with no sensor alignment was flashed and the boot banner
  `TARGET: FC_C6_GY87` was observed; the intentional inverted mounting is
  preserved. Attitude truthfulness at startup remains the open Mahony
  initialization issue.

Not verified — these remain open and must not be marked fixed:

- physical roll/pitch/yaw motion directions after the final build;
- Configurator motion checks;
- real MPU accel/gyro and magnetometer physical axis mapping after mount and
  board alignment;
- `fc_main.c fcBuildLaunchInput()` still reads `s_imu` without board rotation
  (a source mismatch with the prepared sample, not a sign inversion; unchanged);
- navigation cross-track left/right and the traditional `nav_fw_land_dive_angle`
  path;
- HIL RTH/elevator re-flight beyond the fixtures;
- remaining raw telemetry fields not listed in §6.

---

## 1. Executive summary

At audit time, the problem was larger than one missing inversion.

The current firmware contains **two pitch conventions at once**:

```text
iNav / manual RC / mixer / HIL wire:
    positive pitch = nose-down

project attitude / control / navigation:
    positive pitch = nose-up
```

The manual path happens to match iNav because it uses the raw stick value.
The angle path does not: `control.c` produces a nose-up-positive target and
`input_table.c` feeds it directly into the iNav-shaped mixer input.

A second, previously hidden class exists in the **yaw manual path** and in the
**raw-IMU telemetry**:

- `control.c` applies iNav's negative yaw stick for STAB, but the manual path
  does not.
- `MSP_RAW_IMU` sends project raw counts and project signs, while iNav sends
  `accADCf * 512` and gyro rates in dps.

The audit found the following confirmed or strongly evidenced errors:

| ID | Severity | Area | Finding |
|---|---|---|---|
| S-01 | Critical | attitude | Internal pitch is positive nose-up; iNav is positive nose-down |
| S-02 | Critical | control | STAB pitch target is not converted to the internal/control contract; `pidLevelComputeTarget()` comment claims a conversion that is not implemented |
| S-03 | Critical | mixer/HIL | Angle path sends positive-nose-up into a positive-nose-down mixer/HIL input |
| S-04 | High | manual yaw | Manual `INPUT_STABILIZED_YAW` lacks iNav's `-getAxisRcCommand()` negation |
| S-05 | High | HIL sensors | HIL `accel_y` is injected without the iNav-to-project sign conversion |
| S-06 | High | sensor axes | Gyro Y/Z and accel Y project conventions differ from the iNav HIL wire contract; hardware and HIL need one explicit mapping |
| S-07 | High | MSP | `MSP_RAW_IMU` scale and sign are not iNav-compatible |
| S-08 | High | MSP | `MSP_COMP_GPS` direction is centidegrees; iNav sends whole degrees |
| S-09 | Medium | boundary | MSP/OSD/CRSF pitch conversions are boundary patches, not a resolved internal contract |
| S-10 | Medium | tests | Tests encode the invented positive-up pitch convention |
| S-11 | Medium | navigation | Navigation pitch is internally consistent positive-up, but depends on the broken control boundary; parameter conversions must be re-audited after the core fix |
| S-12 | Medium | HIL | HIL truth/gyro conversions are patches; they must be removed or retained only as explicit protocol adapters |

Unresolved or not fully proven: magnetometer axes, board-alignment transpose,
raw accelerometer X/Z vs iNav, GPS course/heading semantics, and the complete
list of signed navigation parameters.

---

## 2. Sign domains that must not be conflated

| Domain | Owner | Examples |
|---|---|---|
| Physical body axes | board + airframe | right wing down, nose up, clockwise yaw |
| Sensor chip axes | MPU/QMC/HMC driver | raw `ax/ay/az`, `gx/gy/gz`, `mx/my/mz` |
| Mounting map | `align_mag`, `align_mag_roll/pitch/yaw` | 90-degree step alignment or continuous external mount |
| Board rotation | `align_board_roll/pitch/yaw` | continuous deci-degree rotation |
| iNav flight semantics | iNav `attitude.values`, `rcCommand`, `axisPID` | pitch positive nose-down |
| iNav parameter semantics | iNav `settings.yaml` | trim positive nose-up; failsafe pitch positive-dive |
| Project internal flight semantics | current `attitudeSnapshot_t`, control, nav | pitch positive nose-up |
| Protocol wire semantics | MSP/CRSF/IBUS/OSD | iNav wire signs/units |
| HIL wire semantics | X-Plane plugin ↔ FC | iNav signs in both truth and control |
| Storage | parameter blob | parameter's own documented unit/sign |

A sign difference is only acceptable when the domain boundary is explicit and
tested. The current tree has implicit boundaries.

---

## 3. Attitude and sensor chain

### 3.1 iNav internal reference

- iNav `src/main/flight/imu.c:566-568` computes the internal Euler triple:
  roll `atan2(R21, R22)`, pitch `pi/2 - acos(-R20)`, yaw
  `-atan2(R10, R00)`; a negative yaw gets `+3600` (`:570-571`).
- The resulting internal frame is X forward, Y left, Z up, right-handed:
  roll positive right-wing-down, pitch positive nose-down, yaw clockwise
  compass heading.
- The **HIL plugin wire protocol** (`simData.cpp:318-337`) sends the same
  iNav signs across the simulator boundary: roll left-wing-down negative,
  pitch nose-up negative, yaw clockwise positive; accel Y right-negative,
  gyro Y pitch-up-negative, gyro Z clockwise-negative. This is a protocol
  boundary, not a second internal frame. iNav `fc_msp.c:4040-4050` consumes
  those wire values directly into the internal body vector.

### 3.2 Historical mismatch (resolved 2026-11-11)

At audit time `main/attitude/attitude.h` and
`docs/fc/02-coordinate-and-units.md` defined project internal pitch as
nose-up positive. `main/attitude/attitude.c` then published a negated
quaternion pitch, and `main/protocol/msp/msp_fc.c` converted HIL truth back to
positive-up. That was **S-01**, an invented internal convention.

The 2026-11-11 correction removed the reflection: `quatToEuler()` is now the
iNav extraction itself and the snapshot publishes it unchanged. See §11.

### 3.3 Axis audit table

The table is stated in the iNav internal frame. "Code verdict" only judges the
source contract and host tests; it is not proof against the physical chip.

| Value | iNav internal frame | Project code (2026-11-11) | Verdict |
|---|---|---|---|
| accel X | forward positive; level 0; nose-up -1 | raw MPU sample through `imuMountApply()` and board rotation (`sensor_bus.c`) | **UNVERIFIED (hardware)** |
| accel Y | left positive; right-wing-down -1 | same | **UNVERIFIED (hardware)** |
| accel Z | up positive; level +1 | same | **UNVERIFIED (hardware)** |
| gyro X | `+gx` = right roll | same prepared sample, no control negation | **UNVERIFIED (hardware)** |
| gyro Y | `+gy` = nose-down pitch | same | **UNVERIFIED (hardware)** |
| gyro Z | `+gz` = left turn, heading decreasing | same | **UNVERIFIED (hardware)** |
| mag X | north component, body | `magReadDevice()` raw; `align_mag` / external mount | **UNVERIFIED** |
| mag Y | east component, body | same | **UNVERIFIED** |
| mag Z | vertical component, body | same | **UNVERIFIED** |
| roll | right-wing-down positive | `quatToEuler()`; `q30ToRollCdeg()` | MATCH (host-tested) |
| pitch | nose-down positive | `quatToEuler()`; `q30ToPitchCdeg()` | MATCH (host-tested) |
| yaw | clockwise compass heading, 0..35999 | `q30ToYawCdeg()` negates `atan2(R10, R00)`; `quatToEuler()` wraps | MATCH (host-tested) |
| baro altitude | scalar | scalar | no sign |

Important: the real MPU chip raw axes are read without negation in
`main/sensors/accgyro_mpu_common.c:229-235`. The mount layer in
`main/sensors/sensor_bus.c` is the only place that may invert them. Any axis
verdict above remains **UNVERIFIED** until the physical mapping is measured;
host tests demonstrate arithmetic consistency, not chip orientation.

Runtime MAG mounting is iNav's `align_mag` 90-degree step alignment, or the
continuous `align_mag_roll/pitch/yaw` external mount when any is non-zero. The
old project mount map was dead code and was removed in storage v29; its
previous default Z negation is not evidence that the body frame matches iNav.

### 3.4 HIL sensor injection (resolved 2026-11-11)

The former HIL path left `ax`/`gx` unchanged, negated `gy`/`gz` and later
negated `ay`; those were project-frame patches at a protocol boundary. They
are removed. `main/protocol/msp/msp_fc.c` now converts only units:
`accADCf = wire / 1000`, `gyroADCf = wire / 16`, and injects the body values
directly, exactly as iNav `fc_msp.c:4040-4050` does. No axis is negated.

Because `main/attitude/attitude.c` bypasses calibration and board rotation in
HIL, HIL still is not a substitute for hardware-axis verification.

---

## 4. RC input, control, mixer, servo output

### 4.1 iNav reference

- `src/main/fc/fc_core.c:391`: `rcCommand[PITCH] = getAxisRcCommand(...)`.
  High pitch stick is positive; positive is nose-down.
- `src/main/fc/fc_core.c:392`: `rcCommand[YAW] = -getAxisRcCommand(...)`.
  High yaw stick produces a negative command.
- `src/main/flight/servos.c:281-289`: in manual mode the mixer receives
  `rcCommand` directly; in assisted modes it receives `axisPID`.
- `src/main/flight/servos.c:298-303`: the plus/minus split preserves the sign
  of `INPUT_STABILIZED_PITCH`.

### 4.2 Project path

Manual:

```text
rcChannels_t.us[] -> rc_output.c rcOutputBuildManualSetpoint()
-> controlSetpoint_t.axis[]
-> input_table.c inputBuildStabilized(ctl->axesValid == true)
-> INPUT_STABILIZED_*
-> mixer/HIL reply
```

Angle/NAV:

```text
attitudeSnapshot_t + desiredPitch
-> control.c controlRunAttitudeLoop()
-> controlSetpoint_t.pitchDeg
-> input_table.c inputBuildStabilized(ctl->axesValid == false)
-> INPUT_STABILIZED_PITCH
-> mixer/HIL reply
```

### 4.3 Confirmed and likely errors

| ID | Path | Evidence | Result |
|---|---|---|---|
| S-02 | STAB pitch target | `main/control/control.c:758-772`; `main/control/pid.c:279-301`; iNav `fc_core.c:391`, `pid.c:602,629` | `pidRcCommandToAngle()` returns positive for high stick, but project internal pitch is positive-up. `pid.h:248-257` claims a conversion; the implementation does not negate. High pitch stick is mapped to a nose-up target while iNav maps it to nose-down. |
| S-03 | Angle path to mixer/HIL | `main/fc/input_table.c:125-131`; iNav `servos.c:281-289` | `pitchDeg` is positive-up and is sent unchanged into an input whose iNav meaning is positive-down. STAB/NAV/HIL angle corrections are inverted relative to manual. |
| S-04 | Manual yaw | `main/rc/rc_output.c:89-92`; `main/fc/input_table.c:120-123`; iNav `fc_core.c:392` | Manual yaw sends high-stick positive; iNav manual yaw command is negative. STAB yaw (`control.c:774`) does negate. Manual and STAB yaw therefore use opposite conventions. |
| S-10 | Tests | `test/spec/test_control.c:335-375`, `test/spec/test_msp_fc.c:6675-6697` | Tests assert “positive pitch stick pitches up” and “HIL reply keeps project sign”. These are tests of the invented convention, not iNav behavior. |

### 4.4 What is probably correct

| Path | Evidence | Verdict |
|---|---|---|
| Manual roll | `rc_output.c:81-84`; `input_table.c:121`; iNav `servos.c:282` | MATCH in sign |
| Manual pitch (behavior only) | `rc_output.c:85-88`; `input_table.c:122`; iNav `fc_core.c:391` | MATCH in sign; test comment is wrong |
| STAB yaw stick sign | `control.c:774`; iNav `fc_core.c:392` | MATCH |
| Roll angle path | `control.c` roll measured/desired; `input_table.c:126`; iNav positive-right | likely MATCH; no direct physical test |
| Throttle | `input_table.c:133`; iNav `servos.c:327` | MATCH in domain |
| Servo mixer/PWM | manual path is empirically correct | MATCH for manual; angle path inherits S-03 |

### 4.5 Why `servoParams.rate = -100` is not a fix

`servoParams[].rate` is applied in the servo mixer after
`INPUT_STABILIZED_PITCH`. It flips **manual and angle** paths together.
Relative direction remains wrong. The HIL reply reads
`INPUT_STABILIZED_PITCH` directly and bypasses the servo mixer, so `rate=-100`
has no effect on HIL at all.

---

## 5. Navigation, altitude, launch, autoland, failsafe

Navigation uses project positive-up pitch consistently in several places.
That does not make it correct against iNav; it means these paths currently
depend on the same invented internal convention.

| Value | iNav | Project | Evidence | Verdict |
|---|---|---|---|---|
| `nav_fw_pitch2thr` | positive climb increases throttle | positive `pitchDdeg` increases throttle | `main/nav/fw_throttle.c:71-112,192-193`; iNav `navigation_fixedwing.c:583-610` | logically MATCH under positive-up; re-audit after migration |
| altitude controller | positive climb -> positive climb/pitch | positive climb -> positive pitch | `main/nav/fw_altitude.c:117-237`; `main/fc_main.c:165-177` | MATCH internally |
| `failsafe_fw_pitch_angle` | positive = dive (settings negative = climb) | project negates into positive-up `pitchDeg` | `main/nav/nav.c:752-761`; iNav `settings.yaml`/`navigation_fixedwing.c:795` | MATCH semantically |
| `fw_level_pitch_trim` | positive = nose-up; iNav subtracts in nose-down frame | positive added in positive-up frame | `main/control/pid.c:279-301`; iNav `pid.c:621-629` | MATCH under current convention; must change with migration |
| `nav_fw_launch_climb_angle` | positive climb | positive `pitchAngle` | `main/nav/fw_launch.c:306,388-390` | likely MATCH |
| glide/flare pitch | positive nose-up, iNav negates to `rcCommand` | project uses positive-up override directly | `main/nav/fw_autoland.c:675-676,705-714`; iNav `navigation_fixedwing.c:669-675` | MATCH under positive-up; boundary-sensitive |
| `nav_fw_land_dive_angle` | positive dive | parameter exists but traditional LAND path is not ported | `main/config/param_defaults.c:560`; `docs/fc/port-deviations.md` P10 | **UNUSED / OPEN** |
| GPS north/east | north/east positive | `northCm/eastCm` positive | `main/nav/position.c`, `waypoint.c:176-199` | likely MATCH; no source-level iNav comparison completed |
| course/heading | clockwise positive | clockwise positive | `position.c`, `nav.c:590-595` | likely MATCH |
| cross-track | iNav turns toward course | project `bearing - correction` | `main/nav/nav.c:555-566`; iNav `navigation_fixedwing.c:404-447` | likely MATCH; needs a left/right unit test |
| emergency fallback attitude | positive-dive parameter | negated into positive-up | `main/nav/nav.c:755-761` | MATCH symptom, but only because of the invented convention |

No navigation sign can be declared final until S-01/S-02/S-03 are resolved.
The fixes must not simply add more `-` signs in navigation; they must define
which convention navigation uses after the core migration.

---

## 6. Protocol and telemetry

| Command | iNav wire | Project | Evidence | Verdict |
|---|---|---|---|---|
| `MSP_ATTITUDE` | roll/pitch deci-deg, iNav pitch positive-down | snapshot already iNav-native; no conversion | `main/fc_main.c:295-313`; `msp_fc.c:1136-1160`; iNav `fc_msp.c:627-631` | MATCH (host-tested) |
| `MSP_RAW_IMU` | accel `accADCf*512`; gyro dps; iNav signs | prepared body vector; accel `/4`, gyro `/16`; no axis negation | `main/protocol/msp/msp_fc.c:1087-1131`; iNav `fc_msp.c:480-495` | MATCH (host-tested) |
| `MSP_RAW_GPS` | alt m, speed cm/s, course cdeg | same fields; course cdeg | `msp_fc.c:2987-3004`; iNav `fc_msp.c:913-920` | likely MATCH |
| `MSP_COMP_GPS` | direction u16 degrees | direction whole degrees | `msp_fc.c:3027-3050`; iNav `fc_msp.c:923-926` | MATCH (host-tested) |
| `MSP_ALTITUDE` | Z cm down-positive; velocity down-positive | altMm negated to down; `vDown` direct | `msp_fc.c:2956-2977`; iNav `fc_msp.c:634-641` | likely MATCH |
| `MSP_RC` | raw channel pulse widths, wire order A,E,R,T | canonical `rcChannels_t.us[]` is also A,E,R,T; no MSP conversion | `msp_fc.c` `writeRc()`; iNav `fc_msp.c:621-625`; Configurator `tabs/receiver.js` | MATCH (host-tested) |
| `MSP_SERVO` | servo pulses | servo pulses | `msp_fc.c` | MATCH |
| CRSF attitude | iNav pitch positive-down | snapshot pitch sent unchanged | `main/telemetry/crsf_telem.c:102-104` | MATCH (host-tested) |
| CRSF GPS | lat/lon/speed/course/alt | likely same | `crsf_telem.c:114-135` | likely MATCH |
| OSD AHI | iNav-facing attitude | uses `mspFcSnapshotAttitude()` | `main/osd/osd.c:39,407-408` | wire MATCH |
| HIL truth | iNav wire signs (**protocol boundary**, not internal frame) | wire values injected with unit conversion only; no axis negation | `msp_fc.c` `handleSimulator()`; iNav `fc_msp.c:4040-4050` | MATCH (host-tested) |
| HIL control | iNav `INPUT_STABILIZED_*` | direct `INPUT_STABILIZED_PITCH` | `msp_fc.c:3840-3859`; iNav `fc_msp.c:4085-4089` | direct (host-tested) |

---

## 7. Parameters and storage

Directional parameters must keep their own semantics. They must not be
blanket-inverted when the internal flight convention is migrated.

| Parameter | iNav meaning | Current project handling | Verdict |
|---|---|---|---|
| `fw_level_pitch_trim` | + nose-up | + adds to positive-up target | MATCH now; must change if internal becomes nose-down |
| `fw_level_pitch_gain` | gain | gain | no sign |
| `failsafe_fw_roll_angle` | bank angle | direct | likely MATCH |
| `failsafe_fw_pitch_angle` | + dive | negated into positive-up | semantically MATCH |
| `failsafe_fw_yaw_rate` | rate | direct | unverified |
| `nav_fw_launch_climb_angle` | + climb | + pitch | likely MATCH |
| `nav_fw_land_glide_pitch` | + nose-up | + override | likely MATCH |
| `nav_fw_land_flare_pitch` | + nose-up | + override | likely MATCH |
| `nav_fw_land_dive_angle` | + dive | unused | OPEN |
| `nav_fw_pitch2thr` | + climb -> throttle | + pitch -> throttle | MATCH under positive-up |
| `nav_fw_climb_angle` | + climb | + clamp | MATCH |
| `nav_fw_dive_angle` | + dive | negated to internal negative | MATCH |
| `max_angle_inclination_*` | magnitude | magnitude | no sign |
| `align_board_*` | deci-deg rotation | transpose matrix | **UNVERIFIED** |
| `imu_axis_perm/sign` | mount map | bit i flips body axis i | **UNVERIFIED** |
| `align_mag` / external mount | iNav mount rules | step or continuous rotation | **UNVERIFIED** |
| `motor_direction_inverted` | motor direction | stored | no aero sign |
| `servoParams[].rate/reverse` | surface direction | applies in mixer | manual path empirically correct; not a HIL fix |

Storage is not inherently wrong. The risk is that stored parameters with
directional semantics are interpreted under the wrong internal convention
after a future migration.

---

## 8. Verification gaps

These are not yet proven either way:

1. **Hardware sensor axes**: raw MPU accel X/Y/Z, gyro X/Y/Z and mag X/Y/Z
   against iNav after `imu_axis_perm/sign` and `align_board_*`.
2. **Board alignment transpose**: `boardRotationApply()` claims iNav
   `rotationMatrixRotateVector()`; no test with a non-identity rotation.
3. **Accel calibration signs**: offsets and scales in `calibFillAttitude()`;
   the current calibration defect is separately recorded as `OPEN-035`.
4. **Manual yaw physical direction**: source differs from iNav; needs a bench
   test, not an assumption.
5. **Manual roll/pitch physical direction after mixer/servo settings**:
   currently empirically reported correct only for pitch/elevator.
6. **Mag driver axes**: QMC/HMC chip axes plus runtime `align_mag` / external mount rules.
7. **HIL `USE_IMU` full path**: accel X/Y/Z and gyro X/Y/Z beyond the one
   `accel_x=1000` fixture.
8. **Navigation cross-track left/right unit test**.
9. **`nav_fw_land_dive_angle`**: parameter is present but the path is unused.
10. **`MSP_RAW_IMU` / `MSP_COMP_GPS` decode on the Configurator side**:
    verify against a real iNav frame, not only the project's own tests.
11. **`MSP2_INAV_MISC` / `MSP_NAV_STATUS`** and any other signed telemetry
    field not listed in this document.
12. **IBUS telemetry** attitude/altitude fields: no sign-bearing frame was
    found in the current path, but the protocol module still needs a check.

---

## 9. Parallel fix groups (after this document is reviewed)

These are **proposed groups**, not applied changes.

### Group A — Core pitch contract (blocking)

Files: `main/attitude/*`, `main/control/control.c`, `main/control/pid.c`,
`main/fc/input_table.c`, `main/fc_main.c`, `main/nav/*`, relevant tests.

Decision required first: either

- **A1 (minimal boundary)**: keep project positive-up, negate angle pitch at
  `input_table.c` and negate the pitch stick target; this is still two
  conventions; or
- **A2 (recommended)**: migrate internal attitude/control/navigation to iNav
  positive-down, remove boundary conversions, then re-derive parameter signs.

Given the user's rejection of invented conventions, **A2 is the only
architecturally valid target**. A1 is only a temporary symptom fix.

### Group B — Sensor axes and HIL

Files: `main/sensors/accgyro_mpu_common.c`, `main/sensors/sensor_bus.c`,
`main/sensors/mag.c`, `main/sensors/compass_ak8963.c`, `main/attitude/attitude.c`,
`main/protocol/msp/msp_fc.c`, `test/spec/test_attitude.c`,
`test/spec/test_msp_fc.c`.

Deliverable: a physical-axis test matrix and one explicit mapping table for
chip → mount → board → body. Do not fix HIL accel Y alone and declare hardware
correct.

### Group C — RC/manual and mixer output

Files: `main/rc/rc_output.c`, `main/fc/input_table.c`, `main/control/control.c`,
`main/control/mixer.c`, `test/spec/test_control.c`.

Deliverable: manual roll/pitch/yaw and STAB roll/pitch/yaw all use the same
iNav input contract; add per-axis test vectors.

### Group D — Protocol units and raw telemetry

Files: `main/protocol/msp/msp_fc.c`, `main/telemetry/crsf_telem.c`,
`main/osd/osd.c`, `test/spec/test_msp_fc.c`, `test/spec/test_crsf_telem.c`.

Deliverable: `MSP_RAW_IMU` scale/sign, `MSP_COMP_GPS` units, and any other
wire-level directional field match iNav. Keep protocol adapters explicit.

### Group E — Navigation/parameter semantics

Files: `main/nav/*`, `main/control/level_trim.c`, `main/control/pid.c`,
`main/config/param_defaults.c`, navigation tests.

Deliverable: after Group A, re-derive `fw_level_pitch_trim`,
`failsafe_fw_pitch_angle`, launch, autoland, `pitch2thr`, climb/dive and RTH
signs. Do not blanket-invert parameters.

### Group F — Tests and documentation

Files: `test/spec/*`, `docs/fc/02-coordinate-and-units.md`,
`docs/fc/fix-list.md`, this document.

Deliverable: every sign has a source citation and a test vector; delete
comments that assert the old invented convention.

Dependency: Group A and Group F must agree on the final convention before
Group E lands. Groups B/C/D can be audited in parallel, but their fixes must
not land against two different pitch contracts.

---

## 10. Acceptance criteria for the eventual correction

1. A nose-up physical attitude produces:
   - negative iNav pitch;
   - correct manual pull direction;
   - correct STAB correction (elevator nose-down);
   - correct NAV/RTH climb correction;
   - correct HIL truth and HIL control.
2. A right yaw stick produces the same physical yaw in manual and STAB/HIL.
3. A right roll stick produces the same physical roll in manual and STAB/HIL.
4. `MSP_ATTITUDE` and CRSF/OSD report iNav signs.
5. `MSP_RAW_IMU` matches iNav scale and sign.
6. `MSP_COMP_GPS` direction is in iNav units.
7. All sensor axes have a physical test vector; no axis is accepted because a
   comment says so.
8. All signed parameters have a documented domain and a boundary conversion,
   or share the internal convention explicitly.
9. No hidden `-1` remains; every inversion is named, cited and tested.
10. Host tests, SIL/HIL, and hardware bench results are recorded separately;
    host tests alone do not close a sign defect.

---

## 11. Resolution (2026-11-11)

The A2 boundary patches are removed. The firmware now uses the iNav-native
internal contract in §0.1 end to end. Evidence is recorded in
`docs/fc/evidence/integration/iNav-sign-contract-2026-11-11.md`.

### 11.1 Exact changes

| Area | Change | iNav reference |
|---|---|---|
| Yaw extraction | `q30ToYawCdeg()` returns `-atan2(R10, R00)`; `quatToEuler()` wraps yaw into 0..35999 | `flight/imu.c:566-571` |
| Quaternion build | `quatFromEuler()` uses the `-yaw / 2` half-angle | `flight/imu.c:246-247` |
| Publication | `publishSnapshot()` / `publishInvalidSnapshot()` publish `quatToEuler()` unchanged; HIL truth passes through unchanged | `flight/imu.c:566-571` |
| Sensor preparation | `sensor_bus.c` publishes the driver sample; `attitude.c` stores `s_preparedImu` after gyro bias, accel calibration and board rotation; `attitudeGetPreparedImu()` exposes it | `sensors/gyro.c:476-483` |
| Control rates | `rollRate = +gx`, `pitchRate = +gy`, `yawRate = +gz` from the prepared sample | `flight/pid.c:1191-1192` |
| `MSP_RAW_IMU` | `mspFcSnapshotImu()` reports the prepared sample; only accel `/4`, gyro `/16`; no axis negation | `fc/fc_msp.c:480-495` |
| HIL ingest | accel `/1000`, gyro `/16`; no axis negation | `fc/fc_msp.c:4040-4050` |
| Mount | the invented `imu_axis_perm/sign` layer was removed (storage v28); no sensor alignment is applied, so the intentional inverted mounting is preserved; only `align_board_roll/pitch/yaw` in `attitude.c` remains | `sensors/boardalignment.c:112-160` |

Removed patches, in the exact former form:

- publication reflection `-roll`, `-pitch`, `36000 - yaw`;
- `pitchRate = -gy`, `yawRate = -gz` in `controlRunAttitudeLoop()`;
- `ay`, `gy`, `gz` negations in `MSP_RAW_IMU` and HIL sample ingest;
- `det(M)` factor on the gyro;
- reflection mount maps.

### 11.2 Evidence

- `ctest` in `test/build`: **89/89 passed, 0 failed**.
- ESP-IDF C6 build: `598672` bytes (`build_fc/sensor_converter.bin`).
- ESP-IDF S3 build: `576064` bytes (`build_s3/sensor_converter.bin`).
- The C6 image with no sensor alignment was flashed; the boot banner
  `TARGET: FC_C6_GY87` was observed. The intentional inverted mounting is
  preserved; attitude startup truthfulness remains the open Mahony
  initialization issue.
- Storage v28 drops the two old mount rows and keeps every other parameter;
  a real v27 blob load is covered by `test_storage`.

### 11.3 Not verified

- Physical roll/pitch/yaw motion directions after the final build. The board
  has not been checked for correct motion response, and no Configurator motion
  check has been performed.
- Real sensor axis mapping: the custom `imu_axis_*` layer is gone and no
  sensor alignment is applied; the intentional inverted mounting is preserved.
  Attitude data at startup is still not trustworthy because Mahony starts at
  identity; this remains the open implementation defect. A measured multi-axis
  motion check is also outstanding.
- `main/fc_main.c` `fcBuildLaunchInput()` still reads `s_imu` without board
  rotation. That is a source mismatch with the prepared sample, **not** a sign
  inversion, and it is unchanged by this correction.
