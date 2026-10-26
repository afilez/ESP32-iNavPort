# Coordinate Frames, Signs and Units

Status: draft for approval
Parent: `docs/fc_development_scheme.md`
Applies to: every component document under `docs/fc/components/`

This document is the single source for axes, signs and units. A component that
disagrees with it is wrong, even if its own tests pass.

---

## 1. Body frame

Right-handed, aerospace convention:

```
        x forward (nose)
        y right (starboard)
        z down (belly)

        y
        |
        |
        +------ x
       /
      z (into the page, down)
```

- `x`: forward, along the fuselage.
- `y`: right wing.
- `z`: down, completing the right-handed set.
- Origin: the IMU mounting point; lever arms are ignored in V1-V5.

The GY-87 board is mounted with its silkscreen axes aligned to the airframe
axes. If the board is rotated, the correction is a build-time constant in the
sensor layer, not a runtime transform.

---

## 2. Attitude angles

Euler angles in the order yaw (Z) -> pitch (Y) -> roll (X), matching the
quaternion convention in `M2`.

| Angle | Positive direction | Range | Unit on the wire |
|---|---|---|---|
| roll | right wing down | -180..+180 | 0.1 deg (MSP), centideg internal |
| pitch | nose up | -90..+90 | 0.1 deg (MSP), centideg internal |
| yaw / heading | clockwise seen from above (right turn) | 0..359.9 | whole degrees (MSP), centideg internal |

Internal attitude values are `int32` centidegrees. `MSP_ATTITUDE` sends roll
and pitch in 0.1 deg (centidegrees divided by 10) and yaw in whole degrees,
matching `DECIDEGREES_TO_DEGREES(attitude.values.yaw)` in
`inav-6.0/src/main/fc/fc_msp.c:612-616`: centidegree yaw is divided by 100 and
truncated, so 35999 cdeg becomes 359.

Quaternion: `q = (w, x, y, z)` rotates a body vector into the earth frame.
Identity is level, nose north.

---

## 3. Sensor signs

### 3.1 Accelerometer

Specific force, body frame, in g.

| Condition | Expected reading |
|---|---|
| level, stationary | (0, 0, +1.000) |
| right wing down 90 deg | (0, +1.000, 0) |
| nose up 90 deg | (-1.000, 0, 0) |
| inverted | (0, 0, -1.000) |

### 3.2 Gyroscope

Angular rate, body frame, deg/s, right-hand rule about each axis.

| Motion | Expected reading |
|---|---|
| roll right | gx > 0 |
| pitch up | gy > 0 |
| yaw right | gz > 0 |

### 3.3 Magnetometer

Earth field in body frame, arbitrary units, normalized by the driver.

| Condition | Expected direction |
|---|---|
| level, nose north (northern hemisphere) | +x, small -z |
| level, nose east | +y |

The magnetometer is not used for attitude before V3 and is optional
afterwards.

---

## 4. Actuator signs

A positive control axis must produce a positive body motion:

| Axis | Positive command | Surface result |
|---|---|---|
| roll | right roll | right aileron up, left aileron down |
| pitch | nose up | elevator trailing edge up |
| yaw | nose right | rudder trailing edge right |
| throttle | more thrust | pulse width increases |

Servo mounting direction is handled by `mixer_rate` sign or `mixer_reverse`.
The mixer never assumes a servo orientation; the default table in
`O2` is the starting point and is adjusted per airframe by parameters.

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
  converted explicitly at the boundary.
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
| right roll 90 | (0, 1, 0) | (0, 0, 0) | +90 / 0 |
| nose up 90 | (-1, 0, 0) | (0, 0, 0) | 0 / +90 |
| inverted | (0, 0, -1) | (0, 0, 0) | +180 / 0 (or -180) |
| roll right 90 dps for 1 s | (0, 0, 1) | (+90, 0, 0) | +90 / 0 |

Tolerance for the fixed-point implementations: +-0.5 deg for these vectors
unless a component document states otherwise.

---

## 10. Open questions

| # | Question | Needed by | Default |
|---|---|---|---|
| 1 | Actual IMU mounting rotation on the airframe | V1 bench | none (axes aligned) |
| 2 | Whether the magnetometer is rotated on the GY-87 board | V3 | none |
| 3 | Northern/southern hemisphere magnetic inclination | V3 | northern, +65 deg |
