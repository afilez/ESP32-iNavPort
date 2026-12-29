# H5 — PWM HAL (Existing, Contract Only)

Status: implemented (existing driver); current contract
Layer: L1
Milestone: V0
Depends on: B1

## 1. Purpose

Record the contract of the existing `hal_pwm` implementation so the flight
controller can rely on it without modifying it.

## 2. Responsibilities

Contract (existing behaviour, plus the range setting):

- LEDC channels 0..5 at 50 Hz, 16-bit duty.
- MCPWM channels 6..11 at 1 MHz tick, 20 ms period.
- Per-channel pulse width in microseconds, clamped to the active
  `[minPulseUs, maxPulseUs]` supplied in the configuration. The HAL never
  assumes 1000..2000 us; that pair is only the default value of the setting.
- `halPwmInit` / `halPwmSetPulseUs` / `halPwmStart` / `halPwmDeinit`.
- `halPwmInit` configures pins/peripherals with generation inactive: LEDC
  channels are disabled with idle low and timers paused; MCPWM generators are
  forced low and timers remain disabled. `halPwmSetPulseUs` preloads desired
  values without emitting pulses; `halPwmStart` enables/starts all active
  timers after the output layer has preloaded its disarmed values.
- `halPwmInit` validates the configured range against 500..2500 us.

## 3. Interface

`hw/hal_pwm.h` (existing):

```c
#define HAL_PWM_MAX_CHANNELS 12

typedef struct {
    int8_t pin;           /* -1 = unused channel */
    uint16_t frequencyHz;
} hal_pwm_output_t;

typedef struct {
    uint8_t channels;     /* number of valid entries in outputs */
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const hal_pwm_output_t *outputs;
} hal_pwm_config_t;

bool halPwmInit(const hal_pwm_config_t *cfg);
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
bool halPwmStart(void);
void halPwmDeinit(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `channels` | `uint8`, channels | 1 | 12 (7 used here) | 1 channel | 0, or above `HAL_PWM_MAX_CHANNELS` (12), makes `halPwmInit` return `false` |
| `outputs` | `const hal_pwm_output_t *` | — | — | 1 slot | `NULL` returns `false`; each slot carries one pin and its frequency |
| `outputs[i].frequencyHz` | `uint16`, Hz | 1 | 500 | 1 Hz | 0 returns `false`; if `1000000 / frequencyHz < maxPulseUs` the init returns `false`. LEDC slots are grouped by frequency onto up to four timers; MCPWM channels that share an operator (6/9, 7/10, 8/11) must share one frequency. A group that cannot be expressed is rejected |
| `outputs[i].pin` | `int8`, GPIO | -1 | — | 1 pin | `-1` marks an unused channel; its frequency is ignored |
| `minPulseUs` | `uint16`, us | 500 | 2500 | 1 us | Below 500, above 2500, or `minPulseUs >= maxPulseUs` returns `false` |
| `maxPulseUs` | `uint16`, us | 500 | 2500 | 1 us | Above 2500, or above the `1000000 / frequencyHz` period, returns `false` |
| `pulseUs` (set) | `uint16`, us | 0 | 65535 | 1 us | Clamped to the active `[minPulseUs, maxPulseUs]`, never rejected |
| `channel` (set) | `uint8`, index | 0 | 11 | 1 channel | `>= channels`, or a channel with no pin, is a no-op |
| Frame period (50 Hz) | `uint32`, us | 20000 | 20000 | 1 us | Fixed by `frequencyHz`; LEDC uses 16-bit duty, MCPWM a 1 us tick |

Range rule: the pulse range is a runtime, validated setting, not a fixed
physical band. The HAL accepts `minPulseUs` / `maxPulseUs` from the
configuration and validates `500 <= minPulseUs < maxPulseUs <= 2500`; the
default is 1000..2000 us. A 90-degree servo uses about 1000..2000 us, while a
180-degree servo typically needs about 500..2500 us, so the endpoints belong to
the airframe setting rather than to the driver. The failsafe pulse stays
1500 us and is clamped into the active range by the output layer. The 50 Hz
frame is 20000 us, so a 2500 us pulse still fits.

## 4. Behaviour

- The HAL exposes 12 channels: LEDC channels 0..5 and MCPWM channels 6..11.
  Current TARGETs use the candidate S output model: `FC_C6_GY87` has 12
  candidates (S1..S12, 12 active cap), `FC_C6_NOGYRO` has 14 candidates
  (S1..S14, 12 active cap), and `FC_S3_GY87` has 7 candidates (S1..S7). The
  active output count and pins come from the boot-resolved candidate plan,
  not from a fixed seven-output list. See `docs/fc/candidate-output-model-design.md`.
- The active range is the `minPulseUs`/`maxPulseUs` pair from the configuration;
  the HAL does not carry its own 1000..2000 constant.
- The HAL clamps out-of-range pulses instead of rejecting them.
- Range validation (500..2500) is part of this contract; the current driver only
  rejects `minPulseUs > maxPulseUs` and `maxPulseUs > periodUs`.
- No PWM pulses are generated between `halPwmInit` and `halPwmStart`; the
  compare value used by the first MCPWM period is the value preloaded through
  `halPwmSetPulseUs`, never an initial `minPulseUs` placeholder.
- `halPwmStart` is idempotent; failure stops and deinitializes all channels.
- `halPwmDeinit` stops channels, clears timers/generators and resets pins.

## 5. Error handling

`halPwmInit` returns `false` on invalid config or driver error. Per-channel
set is a no-op for an uninitialised channel. `halPwmStart` returns `false` when
not initialized or when a timer/channel start fails; a failed start leaves the
outputs deinitialized and inactive.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | existing static state, ~200 B |
| Channels available | 12 (`HAL_PWM_MAX_CHANNELS`); active use is TARGET/plan-dependent |

## 7. Tests

- Existing behaviour covered by scope measurement: historical GY87 7-output
  scope capture at 50 Hz and the default 1000..2000 us range; current candidate
  mappings are host-tested, with board/scope re-validation pending.
- `test_rc_output` exercises the output path through `pwm_output`, including
  LEDC/MCPWM remaining disabled while pulses are preloaded and starting only
  after `rcOutputStart()` / `halPwmStart()`.
- Contract: `halPwmInit` accepts 500/2500 and rejects 499/2501 and 500/2500
  swapped.
- Failing input: `halPwmSetPulseUs` with 0 us or 3000 us produces the active
  minimum / maximum (1000 us / 2000 us with the default range), not a
  rejection.
- Failing input: a channel index at or above `channels` is a no-op and leaves the other channels untouched.
- Failing input: `halPwmInit` with `channels = 0`, `channels = 13`, `outputs = NULL`, `outputs[i].frequencyHz = 0`, `minPulseUs > maxPulseUs`, `minPulseUs < 500`, `maxPulseUs > 2500`, or `maxPulseUs > periodUs` returns `false`.

## 8. Acceptance evidence

Scope capture on slots 0..6; existing tests green.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether two MCPWM generators are needed on this airframe | TARGET-dependent; C6 candidate pool can use up to 12 channels (LEDC 0..5 + MCPWM 6..11) |
