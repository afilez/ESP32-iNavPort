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

`main/nav/alt_hold.h`:

```c
typedef struct {
    int32_t targetAltCm;   /* cm above home */
    q16_t   climbCmd;      /* cm/s Q16.16 */
    int32_t homeAltCm;
    /* filter/integrator/base-throttle state follows */
} altitudeHold_t;

void altitudeInit(altitudeHold_t *a, int32_t targetAltCm);
void altitudeSetHome(altitudeHold_t *a, int32_t homeAltCm);
void altitudeSetTarget(altitudeHold_t *a, int32_t targetAltCm);
void altitudeUpdate(altitudeHold_t *a, const baroSample_t *baro,
                    q16_t *throttleOut);
```

The navigation state exposes its target through `navGetAltitudeTargetCm()`;
`fc_main` calls `altitudeSetTarget()` before `altitudeUpdate()`, then
`fwAltitudeUpdate()` turns `climbCmd` into pitch.  `ALT_HOLD_TARGET_UNSET`
means "capture the first valid altitude".

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `a->targetAltCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | `INT32_MIN` means unset; error is clamped to +-50000 cm before the gain |
| `a->climbCmd` | `q16_t` Q16.16 cm/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 cm/s | saturates at +-300 cm/s (loop clamp) |
| `a->homeAltCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | first valid baro sample becomes home; loop uses relative altitude |
| `baro->pressurePa` | `int32` Pa | -2147483648 | 2147483647 | 1 Pa | input only; the physical range is S2's contract |
| `baro->temperatureCentiC` | `int16` centi-degrees C | -32768 (-327.68 C) | 32767 (327.67 C) | 0.01 C | input only |
| `baro->timestampMs` | `uint32` ms | 0 | 4294967295 | 1 ms | wraps modulo 2^32 ms (49.7 days) |
| `*throttleOut` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | clamped to 0..1 before return |

## 4. Behaviour

- Altitude is relative to `homeAltCm`, not sea level.
- `error = target - current`; `climbCmd = kp * error`, clamped to +-300 cm/s.
- Throttle: base throttle plus `ki * climbCmd`, clamped 0..1.
- A first-order low-pass on the barometric altitude reduces noise.
- On barometer timeout (> 2 s), `climbCmd = 0`, throttle holds the base.
- `navGetAltitudeTargetCm()` supplies the RTH/WP/loiter target; the loop runs
  in the housekeeping slot with the navigation task.

## 5. Error handling

- No barometer: hold base throttle, no climb command.
- Target not set: hold current altitude at init.
- Extreme error (> 500 m): clamp, do not dive or climb at full rate.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | < 128 B |
| CPU | < 0.2% at 10 Hz |

## 7. Tests

- `test_alt_hold`: step response, clamp, timeout, base throttle hold.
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
