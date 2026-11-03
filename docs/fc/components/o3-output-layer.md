# O3 — Output Layer

Status: draft
Layer: L2
Milestone: V0 (MANUAL) / V4 (STAB/NAV)
Depends on: F1, O2, H5, `rc_channels.h`, L0 `setpoint.h`

## 1. Purpose

Be the only module that writes PWM. It selects between passthrough, manual
axis mixing and stabilised mixing, and owns ARM, rearm and failsafe output.

## 2. Responsibilities

- Passthrough: reproduce the existing bridge mapping exactly (`ctl == NULL`
  and `TARGET_MANUAL_MIXER == 0`).
- Manual mixing: build axes from RC and run the mixer (`TARGET_MANUAL_MIXER
  == 1`), so MANUAL and STAB share one physical channel layout.
- STAB/NAV: take a `controlSetpoint_t`, mix it, write PWM.
- ARM gating on channel 5; rearm after failsafe.
- Apply failsafe: surfaces centre, throttle zero, disarm.
- Clamp every output to the active PWM range (default 1000..2000 us, valid
  500..2500 us).
- Keep one ARM/failsafe state machine for the whole program.
- Report the target's usable output count (`TARGET_PWM_CHANNELS`) to MSP: the
  nine mixer rule slots are not an output count (see §4).

## 3. Interface

`main/rc/rc_output.h`:

```c
bool rcOutputInit(void);

void rcOutputProcess(const rcChannels_t *rc,
                     const controlSetpoint_t *ctl,
                     outputMode_t mode);

/* Pure conversion used by MANUAL on the FC target and reusable by O5. */
void rcOutputBuildManualSetpoint(const rcChannels_t *rc,
                                 controlSetpoint_t *out);
```

`outputMode_t` and `controlSetpoint_t` are owned by the L0 header
`main/control/setpoint.h`.

### 3.1 Numeric ranges

| Parameter | Type | Range | Meaning |
|---|---|---|---|
| `rc->channels[i]` | `uint16_t` | 800..2200 us | failsafe if outside |
| `ctl->axis[i]` | `q15_t` | [-1, 1) | roll, pitch, yaw, throttle |
| `ctl->rollDeg` | `q16_t` | +-45 deg | STAB/NAV only |
| `ctl->throttle` | `q15_t` | [0, 1) | 0..32767 |
| output | `uint16_t` | active range: default 1000..2000 us, valid 500..2500 us | clamped to the active range |

Range rule: the pulse range is a runtime, validated setting, not a fixed
physical band. The output layer reads the active range (default 1000..2000 us,
valid 500..2500 us) and uses it for every clamp; no 1000/2000 constant is built
into the output path. A 90-degree servo uses about 1000..2000 us, while a
180-degree servo typically needs about 500..2500 us, so the endpoints belong to
the airframe setting. `TARGET_PWM_MIN_US` / `TARGET_PWM_MAX_US` only supply the
boot default. An invalid pair (outside 500..2500, or `min >= max`) passed to
`pwmOutputSetRange` is rejected and the previous range is kept, which
`pwmOutputGetRange` then reports. The 50 Hz frame is 20000 us, so a 2500 us pulse
still fits.

## 4. Behaviour

Mode dispatch:

| Mode | `ctl` | `TARGET_MANUAL_MIXER` | Path |
|---|---|---|---|
| MANUAL | NULL | 0 | passthrough via `TARGET_PWM_CHANNEL_MAP` (bridge) |
| MANUAL | NULL | 1 | build axes from RC, mixer (FC) |
| MANUAL | non-NULL | any | use `ctl` axes, mixer |
| STAB/NAV | NULL or `!valid` | any | failsafe |
| STAB/NAV | valid | any | mixer with axes or angle/rate fields |

- `rcOutputBuildManualSetpoint`: ch1 -> roll axis, ch2 -> pitch axis,
  ch4 -> yaw axis, ch3 -> throttle; centre 1500 us maps to 0, full deflection
  to +-32767; `axesValid = true`, `valid = rc->valid`.
- MANUAL never runs a PID; the axes go straight to the mixer.
- ARM: `armUs > TARGET_ARM_THRESHOLD_US`. After failsafe, a low ARM channel is
  required before arming again.
- Throttle is forced to `TARGET_THROTTLE_ZERO_US` when disarmed.
- Failsafe request (from O4) overrides the mode.
- Failsafe pulses: surfaces centre at 1500 us, throttle zero, disarm. The
  1500 us failsafe pulse is clamped into the active range, and so is every
  other preset; a narrow range therefore never emits a pulse outside it.
- Only this module calls `pwmOutputSetChannelUs`.
- Output capability (r64/r69): the driven channel count is
  `rcOutputCount()`, installed at init from the target pin-resource table
  (`config/port_config.c`). Targets without a table keep
  `TARGET_PWM_CHANNELS` as before (5 on FC_C6_GY87, 9 on the CRSF/IBUS PWM
  builds). The four-UART target starts at its six baseline pins and grows to
  the 12-output C6 ceiling as UART/I2C/WS2812 resources are released; see
  `b1-target-binding.md`. `mixerInit()` receives the same count, so the
  mixer's nine rule slots are never mistaken for nine outputs. The MSP servo
  report is `MIXER_USABLE_OUTPUTS`, which follows the installed pool but is
  clamped to the nine-rule C1 table (`o2-mixer.md` §4.2).
- Reconfiguration: a committed serial configuration asks the output layer to
  recompute the pool. While armed the request is refused and the HAL is not
  touched; while disarmed the pool is reinstalled and every output returns to
  the safe pulse. A build with no reclaimable table never remaps.

## 5. Error handling

- No RC link: failsafe.
- Invalid setpoint: failsafe.
- Invalid range setting (outside 500..2500 or `min >= max`): rejected, the
  previous range stays active.
- `rcOutputBuildManualSetpoint(NULL, out)` sets `valid = false`.
- PWM init failure: `rcOutputInit` returns `false`; `fcMain` logs and stops.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 120 per 100 Hz call |
| RAM | state flags and mixer table pointer |

## 7. Tests

- `test_rc_output` (existing): passthrough unchanged, ARM, failsafe, output
  count follows the installed pool, no remap while armed.
- `test_output_manual`: RC axes at centre, full deflection both signs, ARM
  off throttle zero, mode switch without a servo jump.
- `test_output_stab`: STAB applies the mixer; invalid setpoint fails safe.
- Range: with 500..2500 active, full deflection and failsafe pulses stay inside
  it; with 1000..2000 active, the same input is clamped to 1000/2000; an
  invalid pair leaves the previous range unchanged and the failsafe 1500 us is
  clamped into the active range.
- Parity: bridge target passthrough equals the pre-change output; FC MANUAL
  equals the mixer applied to the RC axes.
- Fault injection: `rc->valid = false`, stale `lastUpdateMs`, `ctl->valid =
  false`, ARM toggled mid-frame, PWM write failure counter; each must reach
  safe output within the configured delay and must not re-arm by itself.

## 8. Acceptance evidence

Existing tests green, parity table, scope capture in MANUAL and STAB.

r64 capability evidence: `FC_C6_GY87` drives and reports 5 outputs
(`MSP2_INAV_MIXER` byte 8 = 5, `MSP_SERVO_CONFIGURATIONS` = 70 bytes); the three
9-PWM targets drive and report 9 (byte 8 = 9, 126 bytes). `test_mixer` and
`test_msp_fc` assert both shapes; the 5-output path is the compiled FC_C6_GY87 test
binary, and the 9-channel wire shape goes through the same writer
(`mspFcWriteInavMixer()`).

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether NAV may be selected before V5 | rejected until V5 |
| 2 | Stick expo on the manual axes | no in V4 |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| O3a | init, ARM/rearm, failsafe, passthrough, manual setpoint | `rc_channels.h`, `hal_pwm.h`, `setpoint.h` | `test_rc_output`, `test_output_manual` | 260 |
| O3b | STAB/NAV mixer path, mode dispatch guard | O3a header, `mixer.h`, `setpoint.h` | `test_output_stab`, parity | 220 |
