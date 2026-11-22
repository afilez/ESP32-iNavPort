# N6 — Altitude Hold

Status: implemented; current contract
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
void altitudeUpdate(altitudeHold_t *a, const altEstimate_t *estimate,
                    q16_t *throttleOut);
```

The altitude and climb measurements are the fused `altEstimate_t` from
`nav/alt_estimator.h`; the loop no longer owns a private pressure height.
`altitudeCm` and `climbCms` are already positive up and relative to home, so
`homeAltCm` is zero in the normal frame.  An invalid estimate (baro and GNSS
both stale) disables the loop exactly like the old barometer timeout.  The
navigation state exposes its target through `navGetAltitudeTargetCm()`;
`fc_main` calls `altitudeSetTarget()` before `altitudeUpdate()`, then
`fwAltitudeUpdate()` turns `climbCmd` into pitch.  `ALT_HOLD_TARGET_UNSET`
means "capture the first valid altitude".

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `a->targetAltCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | `INT32_MIN` means unset; error is clamped to +-50000 cm before the gain |
| `a->climbCmd` | `q16_t` Q16.16 cm/s | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 cm/s | saturates at +-300 cm/s (loop clamp) |
| `a->homeAltCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | first valid baro sample becomes home; loop uses relative altitude |
| `estimate->altitudeCm` | `int32` cm | -2147483648 | 2147483647 | 1 cm | input only; already relative to home |
| `estimate->climbCms` | `q16_t` Q16.16 cm/s | -32768 | 32767.99998 | 1.526e-5 cm/s | input only |
| `estimate->valid` | `bool` | false | true | — | false disables the loop and holds base throttle |
| `*throttleOut` | `q16_t` Q16.16 | -32768 | 32767.99998 (32768 exclusive) | 1.526e-5 | clamped to 0..1 before return |

## 4. Behaviour

- Altitude is relative to `homeAltCm`, not sea level.
- `error = target - current`; `climbCmd = kp * error`, clamped to +-300 cm/s.
- Throttle: base throttle plus `ki * climbCmd`, clamped 0..1.
- A first-order low-pass on the barometric altitude reduces noise.
- On an invalid estimate (both baro and GNSS stale, see
  `alt_estimator.h`), `climbCmd = 0`, throttle holds the base.
- `navGetAltitudeTargetCm()` supplies the RTH/WP/loiter target; the loop runs
  in the 100 Hz `nav` slot with the navigation task.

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
- Failure: invalid `altEstimate_t` (baro older than 200 ms and GNSS older than
  1500 ms): `climbCmd = 0`, base throttle held.
- Failure: a stale or absent barometer alone does not disable the loop while
  the fused GNSS Z is valid.

## 8. Acceptance evidence

Test output and a SIL altitude trace.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Gains | conservative, tuned in SIL |
| 2 | Whether altitude hold can be disabled | yes, by parameter |
