# O2 — Mixer

Status: draft
Layer: L1
Milestone: V4
Depends on: F1, L0 `setpoint.h`

## 1. Purpose

Map control axes to PWM channels through a per-channel table, so any airframe
is a parameter change rather than a code change.

## 2. Responsibilities

- Hold the per-channel parameters: source, rate, offset, reverse, neutral.
- Compute pulse widths from a control setpoint.
- Clamp to the active PWM range (default 1000..2000 us, valid 500..2500 us).
- Ship the conventional fixed-wing default table.

## 3. Interface

`main/control/mixer.h` (includes the L0 `setpoint.h` type):

```c
typedef enum {
    MIXER_SRC_NONE, MIXER_SRC_ROLL, MIXER_SRC_PITCH,
    MIXER_SRC_YAW, MIXER_SRC_THROTTLE
} mixerSource_t;

typedef struct {
    mixerSource_t src;
    q16_t rate;        /* microseconds at full deflection, signed, Q16.16 */
    q16_t offset;      /* microseconds, Q16.16 */
    bool  reverse;
    uint16_t neutral;  /* microseconds */
} mixerChannel_t;

void mixerInit(mixerChannel_t *table, uint8_t count);
void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rate` | `q16_t`, Q16.16 us | -32768 | 32768 (exclusive) | 1.5e-5 us | Final pulse clamped to the active range |
| `offset` | `q16_t`, Q16.16 us | -32768 | 32768 (exclusive) | 1.5e-5 us | Final pulse clamped to the active range |
| `neutral` | `uint16`, us | 500 | 2500 | 1 us | Values outside the active range clamped before use |
| `outUs[]` | `uint16`, us | active range min (500..2500) | active range max (500..2500) | 1 us | Clamped at both ends; no wrap |

Range rule: the pulse range is a runtime, validated setting, not a fixed
physical band. `minUs` / `maxUs` below denote the active range supplied by the
output layer: default 1000..2000 us, valid 500..2500 us. A 90-degree servo uses
about 1000..2000 us, while a 180-degree servo typically needs about 500..2500 us,
so the endpoints belong to the airframe setting. The failsafe 1500 us pulse is
an input to this clamp like any other pulse. The 50 Hz frame is 20000 us, so a
2500 us pulse still fits.

## 4. Behaviour

Axis source: if `ctl->axesValid`, use `ctl->axis[]` directly (MANUAL); otherwise
normalize `rollDeg`/`pitchDeg`/`yawRateDps` by the configured limits and take
throttle from the setpoint (STAB/NAV).

Formula:

```
effectiveRate = reverse ? -rate : rate
outUs = clamp(neutral + effectiveRate * axis + offset, minUs, maxUs)
```

`minUs` / `maxUs` are the active range (default 1000/2000, valid 500..2500);
the mixer does not carry its own 1000..2000 constant.

- Axis values: roll/pitch in degrees normalized by the angle limit (so full
  deflection is +-1.0), yaw rate normalized by the rate limit, throttle 0..1.
- Default table:

| PWM | Source | Rate | Offset | Reverse | Neutral |
|---|---|---|---|---|---|
| 0 | roll | +500 | 0 | false | 1500 |
| 1 | roll | -500 | 0 | false | 1500 |
| 2 | throttle | +1000 | 0 | false | 1000 |
| 3 | pitch | +500 | 0 | false | 1500 |
| 4 | yaw | +500 | 0 | false | 1500 |

- `MIXER_SRC_NONE` outputs the neutral.
- Servo direction is a parameter, never an assumption.

## 5. Error handling

- `channelCount` larger than the table: extra channels output neutral.
- Invalid neutral outside the active range: clamped to the nearest endpoint.
- Invalid active range (outside 500..2500, or `min >= max`): rejected by the
  owner of the range setting; the mixer never sees it.
- Inactive/unarmed throttle is zeroed by the output layer, not here.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 40 per channel |
| RAM | table in the parameter group |

## 7. Tests

- `test_mixer`: every source x channel, both rate signs, reverse flag,
  clamp at both ends.
- Default table reproduces aileron L/R, elevator, rudder, throttle.
- Full deflection produces the expected delta.
- Failing input: `neutral` set to 499 and to 2501 is clamped to the active
  endpoints, and full deflection never produces a pulse outside the active
  range; with 1000..2000 active the bounds are 1000 us and 2000 us, with
  500..2500 active they are 500 us and 2500 us.
- Failing input: `channelCount` larger than the table outputs neutral for the
  surplus channels instead of reading past the table.

## 8. Acceptance evidence

Test output and a scope capture of the five outputs at neutral and full
deflection.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to support expo curves | no in V4 |
| 2 | Throttle idle offset | 0 |
| 3 | How the mixer receives the active range (it is not a compile-time constant) | pass `minUs`/`maxUs` into the mixer call |
