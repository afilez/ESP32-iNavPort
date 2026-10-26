# N6 — Altitude Hold

Status: draft
Layer: L4
Milestone: V5
Depends on: S2, O5

## 1. Purpose

Hold barometric altitude by producing a climb command and a throttle
adjustment, without touching attitude.

## 2. Responsibilities

- Track a target altitude relative to home.
- First-order loop from altitude error to climb rate.
- Clamp climb rate and throttle.
- Degrade gracefully on barometer timeout.

## 3. Interface

`main/nav/altitude.h`:

```c
typedef struct {
    int32_t targetAltMm;
    q16_t   climbCmd;      /* m/s Q16.16 */
    int32_t homeAltMm;
} altitudeHold_t;

void altitudeInit(altitudeHold_t *a, int32_t targetAltMm);
void altitudeSetHome(altitudeHold_t *a, int32_t homeAltMm);
void altitudeUpdate(altitudeHold_t *a, const baroSample_t *baro,
                    q16_t *throttleOut);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `a->targetAltMm` | `int32` mm | -2147483648 | 2147483647 | 1 mm | saturates at the int32 limits; the error term is clamped to +-500 m before the gain |
| `a->climbCmd` | `q16_t` Q16.16 m/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 m/s | saturates at +-3 m/s (loop clamp) |
| `a->homeAltMm` | `int32` mm | -2147483648 | 2147483647 | 1 mm | relative subtraction, then the +-500 m clamp; see `targetAltMm` |
| `baro->pressurePa` | `int32` Pa | -2147483648 | 2147483647 | 1 Pa | input only; the physical range is S2's contract |
| `baro->temperatureCentiC` | `int16` centi-degrees C | -32768 (-327.68 C) | 32767 (327.67 C) | 0.01 C | input only |
| `baro->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `*throttleOut` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | clamped to 0..1 before return |

## 4. Behaviour

- Altitude is relative to `homeAltMm`, not sea level.
- `error = target - current`; `climbCmd = kp * error`, clamped to +-3 m/s.
- Throttle: base throttle plus `ki * climbCmd`, clamped 0..1.
- A first-order low-pass on the barometric altitude reduces noise.
- On barometer timeout (> 2 s), `climbCmd = 0`, throttle holds the base.
- The loop runs at 10 Hz with the navigation task.

## 5. Error handling

- No barometer: hold base throttle, no climb command.
- Target not set: hold current altitude at init.
- Extreme error (> 500 m): clamp, do not dive or climb at full rate.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 16 B |
| CPU | < 0.2% at 10 Hz |

## 7. Tests

- `test_altitude`: step response, clamp, timeout, base throttle hold.
- SIL: +-5 m in calm air.
- Barometer dropout: climb command goes to zero.
- Failure: barometer timeout (no new sample for more than 2 s): `climbCmd = 0`,
  throttle holds the base value.
- Failure: invalid altitude (zero pressure, or a sample whose timestamp is
  stale): treated as no barometer, `climbCmd = 0`, base throttle held.

## 8. Acceptance evidence

Test output and a SIL altitude trace.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Gains | conservative, tuned in SIL |
| 2 | Whether altitude hold can be disabled | yes, by parameter |
