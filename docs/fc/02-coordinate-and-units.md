# Coordinate Frames, Signs and Units

Status: current contract.
Parent: `docs/archive/fc_development_scheme.md` (programme scheme, historical)
Applies to: every component document under `docs/fc/components/`

This document is the single source for axes, signs and units. A component that
disagrees with it is wrong, even if its own tests pass.

---

## 1. Body frame

Right-handed, iNav-native convention:

```
        z (up)
        |
        |
        +------ y (left)
       /
      x (forward, nose)
```

- `x`: forward, along the fuselage.
- `y`: left.
- `z`: up, completing the right-handed set.
- Origin: the IMU mounting point; lever arms are ignored in V1-V5.

The invented `imu_axis_perm` / `imu_axis_sign` layer was removed on 2026-11-11.
No sensor alignment is applied: the intentional inverted chip mounting is
preserved, so attitude data must follow the measured sensor orientation.
`align_board_roll/pitch/yaw` is the only rotation layer and remains 0 unless
the board itself is rotated relative to the airframe.

---

## 2. Attitude angles

Euler angles in the order yaw (Z) -> pitch (Y) -> roll (X), matching the
quaternion convention in `M2`.

| Angle | Positive direction | Range | Unit on the wire |
|---|---|---|---|
| roll | right wing down | -180..+180 | 0.1 deg (MSP), centideg internal |
| pitch | nose down | -90..+90 | 0.1 deg (MSP), centideg internal |
| yaw / heading | clockwise compass heading (right turn) | 0..359.9 | whole degrees (MSP), centideg internal |

### 2.1 iNav-native Euler and rate contract

The internal flight values use iNav's own conventions; there is no project
boundary conversion.

| Layer | Pitch positive direction | Users |
|---|---|---|
| Internal flight semantics | **nose-down** | `attitudeSnapshot_t.pitchCentideg`, `controlSetpoint_t.pitchDeg`, `controlAngleCommand_t.desiredPitch`, navigation pitch setpoints, `INPUT_STABILIZED_PITCH` |
| Quaternion helper (M2) | **nose-down** (iNav extraction) | `quatFromEuler()` / `quatToEuler()` |
| iNav wire / X-Plane plugin | **nose-down** (protocol boundary only) | `MSP_ATTITUDE`, OSD, CRSF telemetry, HIL truth input, HIL control reply |

`quatToEuler()` computes iNav `imuUpdateEulerAngles()` directly:
`roll = atan2(R21, R22)`, `pitch = pi/2 - acos(-R20)`,
`yaw = -atan2(R10, R00)`, with yaw wrapped into 0..35999
(`flight/imu.c:566-571`). `quatFromEuler()` builds the half-angles with
`-yaw / 2` (`flight/imu.c:246-247`). `publishSnapshot()`,
`publishInvalidSnapshot()` and `publishTruthSnapshot()` publish the Euler
triple unchanged; there is no `-roll`, `-pitch` or `36000 - yaw` reflection.
`attitudePitchToInavCdeg()` and `attitudePitchFromInavCdeg()` remain identity
helpers for source compatibility.

Gyroscope: `main/control/control.c` reads the prepared sample (gyro bias,
accelerometer calibration and board rotation applied) through
`attitudeGetPreparedImu()` and uses every rate unchanged:
`rollRate = +gx`, `pitchRate = +gy`, `yawRate = +gz`. This matches iNav
`pidState[axis].gyroRate = gyro.gyroADCf[axis]` (`flight/pid.c:1191-1192`)
after the alignment in `sensors/gyro.c:476-483`. In the X-forward/Y-left/Z-up
frame these mean right roll, nose-down pitch and left turn
(clockwise-decreasing heading).

Manual input follows iNav (`fc_core.c:391-392`): a high pitch stick is positive
nose-down, and `INPUT_STABILIZED_YAW = -inputStickToDomain(axis[2])` makes a
high yaw stick negative. STAB/NAV angle pitch is written directly with no extra
inversion.

Protocol adapters:

- `MSP_RAW_IMU`: the prepared internal body vector is reported with no axis
  negation. Project accel counts (2048 LSB/g) are divided by 4 to iNav's
  `accADCf * 512`; project gyro counts (16 LSB/dps) are divided by 16 to dps.
- HIL sample ingest: accel wire units are divided by 1000 (1 g units) and gyro
  by 16 (dps), matching iNav `fc_msp.c:4040-4050`; no axis is negated. The
  X-Plane plugin's signs are a protocol boundary, not the internal frame.
- `MSP_COMP_GPS`: direction home is whole degrees, not centidegrees.

Parameter domains are unchanged and converted only where a parameter has its
own documented direction: `fw_level_pitch_trim` is positive nose-up and is
subtracted from the nose-down target; `failsafe_fw_pitch_angle` is
positive-dive and is written directly; launch/glide/flare/climb parameters keep
their positive up/climb meaning and are negated only when written to a
nose-down setpoint.

The custom `imu_axis_*` mount layer was removed. No sensor alignment is
applied, so the intentional inverted chip mounting is preserved;
`align_board_roll/pitch/yaw` in `main/attitude/attitude.c` is the only
rotation layer and remains 0 unless the board is rotated relative to the
airframe. See `docs/fc/sign-direction-audit.md` §0.3 and §11.3.

Internal attitude values are `int32` centidegrees. `MSP_ATTITUDE` sends roll
and pitch in 0.1 deg (centidegrees divided by 10) and yaw in whole degrees,
matching `DECIDEGREES_TO_DEGREES(attitude.values.yaw)` in
`tools/reference/inav/src/main/fc/fc_msp.c:627-631`: centidegree yaw is divided by 100 and
truncated, so 35999 cdeg becomes 359. The snapshot pitch is already iNav
nose-down, so no further pitch conversion is applied on the wire.

Quaternion: `q = (w, x, y, z)` rotates a body vector into the earth frame.
Identity is level, nose north.

---

## 3. Sensor signs

### 3.1 Accelerometer

Specific force, body frame, in g.

| Condition | Expected reading |
|---|---|
| level, stationary | (0, 0, +1.000) |
| right wing down 90 deg | (0, -1.000, 0) |
| nose up 90 deg | (-1.000, 0, 0) |
| inverted | (0, 0, -1.000) |

### 3.2 Gyroscope

Angular rate, body frame, deg/s, right-hand rule about each axis.

| Motion | Expected reading |
|---|---|
| roll right (right wing down) | gx > 0 |
| pitch down (nose down) | gy > 0 |
| yaw left (heading decreasing) | gz > 0 |

These are the iNav internal rates and `main/control/control.c` uses them
unchanged (§2.1). The custom `imu_axis_*` mount loader was removed. No sensor
alignment is applied, so the intentional inverted chip mounting is preserved;
`align_board_roll/pitch/yaw` remains the only rotation layer. Host tests do not
prove the physical chip orientation.

### 3.3 Magnetometer

Earth field in body frame, arbitrary units, normalized by the driver.

| Condition | Expected direction |
|---|---|
| level, nose north (northern hemisphere) | +x, small -z |
| level, nose east | +y |

The magnetometer vector is a body-frame field sample, not a heading. M3 feeds
the normalized view to the iNav-style Mahony yaw correction (earth-frame Z
removed, crossed with the corrected magnetic north reference); the correction
is a rate, never a direct yaw assignment. `mag_declination` (centi-degrees,
positive east) supplies the reference and is applied with iNav's
`-DEGREES_TO_RADIANS(deg + min/60)` sign; zero declination keeps the legacy
`(32767, 0)` north reference.

---

## 4. Actuator signs

A positive control axis must produce the named body motion. Pitch follows the
iNav internal convention, so a positive pitch command is nose-down:

| Axis | Positive command | Surface result |
|---|---|---|
| roll | right roll | right aileron up, left aileron down |
| pitch | nose down (iNav) | elevator trailing edge down for a standard elevator |
| yaw | nose right | rudder trailing edge right |
| throttle | more thrust | pulse width increases |

Servo mounting direction is handled by `mixer_rate` sign or `mixer_reverse`.
The mixer never assumes a servo orientation; the default table in
`O2` is the starting point and is adjusted per airframe by parameters.
`test_control` confirms the iNav direction: a high pitch stick commands
nose-down and drives a pulse above neutral in the default table.

Pulse width: 1000 us = minimum, 1500 us = neutral for surfaces, 2000 us =
maximum. Throttle neutral is 1000 us (`TARGET_THROTTLE_ZERO_US`).

---

## 5. Navigation frame

Local tangent plane at the home point:

- `north` = +x, `east` = +y, `down` = +z.
- Position: `int32` centimetres, north and east positive.
- Velocity: `Q16.16` metres per second.
- Altitude: `int32` millimetres, **positive up**, relative to the home
  barometric reading. This is the opposite sign of the NED `down` axis and is
  converted explicitly at the boundary. Altitude and throttle controllers keep
  positive-up/positive-climb internals; only the pitch setpoint written to
  control is negated to the iNav nose-down convention (§2.1).
- Pitch setpoint: iNav **positive nose-down**. `fwAltitudeUpdate()`,
  `fwAutoland` overrides and launch climb angle stay positive up/climb and are
  negated at the boundary; `failsafe_fw_pitch_angle` is already positive-dive
  and is written directly.
- Heading: centidegrees clockwise from north, 0..35999.
- Distances: centimetres; squared distances use `int64`.

GNSS coordinates are stored as `int32` degrees x 1e7 (E7). A fix is converted
to the local frame once per update, not per waypoint.

---

## 6. Units and fixed-point formats

| Quantity | Type | Format | Resolution |
|---|---|---|---|
| Quaternion component | `int32` | Q1.30 | ~9.3e-10 |
| Radian (trig boundary only) | `int32` `rad_t` | Q16.16 rad | 1.5e-5 rad |
| Gyro sample | `int16` | Q15 normalized: `dps / GYRO_FS_DPS` | raw LSB at full scale |
| Accel sample | `int16` | Q15 normalized: `g / ACCEL_FS_G` | raw LSB at full scale |
| MAG raw sample | `int16` | chip-native counts | 1 count; LSB/G per part (QMC5883L 3000, QMC5883P 15000, HMC5883L 1090, AK8963 667) |
| MAG physical sample | `int16` | Q15 gauss: `q15FromRat(raw-zero, lsb)` | 1 / 32768 G |
| MAG normalized sample | `int32` | `(raw-zero)*1024/gain` | 1; 1024 unity, no per-axis int16 clamp |
| Attitude angle | `int32` | centidegrees | 0.01 deg |
| Position | `int32` | centimetres | 1 cm |
| Velocity | `int32` | Q16.16 m/s | 1.5e-5 m/s |
| Altitude | `int32` | millimetres | 1 mm |
| Distance squared | `int64` | cm^2 | 1 cm^2 |
| Heading | `int32` | centidegrees | 0.01 deg |
| PID gain / integrator | `int32` | Q16.16 | 1.5e-5 |
| Small gain | `int32` | Q20.12 | 2.4e-4 |
| PWM pulse | `uint16` | microseconds | 1 us |
| Time | `uint32` | milliseconds / microseconds | 1 ms / 1 us |
| Latitude / longitude | `int32` | E7 | 1e-7 deg |
| Pressure | `int32` | pascals | 1 Pa |
| Temperature | `int16` | centi-degrees C | 0.01 C |

Rules:

- `Q15` means `int16` with 15 fractional bits, range [-1, 1). It is a
  **normalized ratio only**: never a physical angle, rate or acceleration.
- `rad_t` is `int32` Q16.16 radians. `RAD_PI = 205887`, `RAD_2PI = 411775`.
  A Q15 or Q30 radian cannot represent pi and must not be used for angles.
- `Q16.16` means `int32` with 16 fractional bits, 1.0 = 65536.
- `Q1.30` means `int32` with 30 fractional bits, 1.0 = 2^30.
- A physical attitude angle is `int32` centidegrees; conversion to `rad_t`
  happens only at a trigonometric boundary.
- No `float` or `double` in `main/math`, `main/attitude`, `main/control` or
  `main/nav`. Floats are allowed only in tests and in the existing bridge
  airspeed path.

---

## 7. Conversion rules

| From | To | Rule |
|---|---|---|
| raw gyro LSB | Q15 normalized | at the configured full scale, `q15 = raw`; `dps = q15 * GYRO_FS_DPS / 32768` |
| raw accel LSB | Q15 normalized | at +-16 g, `q15 = raw`; `g = q15 * ACCEL_FS_G / 32768` |
| raw MAG LSB | Q15 physical gauss | `q15FromRat(raw - magZero, lsbPerGauss)` (half-away rounding, int16 clamp) |
| raw MAG LSB | int32 normalized | `((raw - magZero) * 1024) / magGain`, int64 truncation toward zero, int32 clamp after mount |
| E7 degrees | `rad_t` | `(int64)e7 * DEG_TO_RAD_Q16 / 10000000`, rounded once |
| centidegrees | `rad_t` | `(int64)cdeg * DEG_TO_RAD_Q16 / 100`, rounded once |
| `rad_t` | centidegrees | `(int64)rad * RAD_TO_DEG_Q16 / 6553600`, rounded once |
| centidegrees | 0.1 deg (roll, pitch) | integer divide by 10 |
| centidegrees | whole degrees (MSP yaw) | integer divide by 100 |
| MSP attitude roll/pitch | centidegrees | multiply by 10 |
| MSP attitude yaw | centidegrees | multiply by 100 |
| cm | m Q16.16 | multiply by 65536/100, rounded once |
| altitude mm (up) | NED down | negate at the navigation boundary |

`DEG_TO_RAD_Q16 = 1144` and `RAD_TO_DEG_Q16 = 3754936` live in
`main/math/units.h`. No other file defines a degree/radian constant.

Every conversion is rounded once. Chained conversions that round twice are a
review defect.

---

## 8. Ownership

| Concern | Owner component |
|---|---|
| Raw sensor scaling | S1, S2, S3 |
| Attitude math and sign conventions | M1-M4 |
| Actuator sign | O2 |
| Navigation frame and altitude sign | N3, N6 |
| Wire conversions (MSP, CRSF) | P1, P4 |
| Unit constants | this document |

---

## 9. Reference vectors for tests

These values are fixed; component tests use them as golden data.

| Case | Accel (g) | Gyro (dps) | Expected roll/pitch |
|---|---|---|---|
| level | (0, 0, 1) | (0, 0, 0) | 0 / 0 |
| right roll 90 | (0, -1, 0) | (0, 0, 0) | +90 / 0 |
| nose up 90 | (-1, 0, 0) | (0, 0, 0) | 0 / -90 |
| inverted | (0, 0, -1) | (0, 0, 0) | +180 / 0 (or -180) |
| roll right 90 dps for 1 s | (0, 0, 1) | (+90, 0, 0) | +90 / 0 |

Tolerance for the fixed-point implementations: +-0.5 deg for these vectors
unless a component document states otherwise.

The expected pitch column is iNav nose-down positive: a nose-up attitude reads
`-90`. `quatToEuler()` and `attitudeSnapshot_t.pitchCentideg` use the same
sign, with no estimator-boundary negation.

---

## 10. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Actual IMU mounting rotation on the airframe | V1 bench | no sensor alignment; intentional inverted mounting is preserved; `align_board_roll/pitch/yaw` is 0 unless the board is rotated relative to the airframe |
| 2 | Whether the magnetometer is rotated on the GY-87 board | V3 | none |
| 3 | Northern/southern hemisphere magnetic inclination | V3 | northern, +65 deg |
