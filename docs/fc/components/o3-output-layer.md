# O3 — Output Layer

Status: implemented; current contract
Layer: L2
Milestone: V0 (MANUAL) / V4 (STAB/NAV)
Depends on: F1, O2, H5, `rc_channels.h`, L0 `setpoint.h`

## 1. Purpose

Be the only module that writes PWM. It selects between passthrough, manual
axis mixing and stabilised mixing. The arm gate is the `BOXARM` mode, read the
way iNav reads it; the armed/disarmed output policy and every failsafe reaction
belong to `docs/fc/failsafe-chain-design.md`.

## 2. Responsibilities

- Passthrough: reproduce the existing bridge mapping exactly (`ctl == NULL`
  and `TARGET_MANUAL_MIXER == 0`).
- Manual mixing: build axes from RC and run the mixer (`TARGET_MANUAL_MIXER
  == 1`), so MANUAL and STAB share one physical channel layout.
- STAB/NAV: take a `controlSetpoint_t`, mix it, write PWM.
- Honour `BOXARM` as the arm switch (`src/main/fc/rc_modes.h:29`,
  `src/main/fc/rc_controls.c:213`); there is no channel-5 gate and no
  `TARGET_ARM_THRESHOLD_US` threshold.
- Refuse to arm while a blocker is active: `BOXFAILSAFE`, the failsafe arming
  latch or a navigation blocker.
- Apply the disarmed output policy (this document §12); it is not a failsafe
  pulse table.
- Clamp every output to the active PWM range (default 1000..2000 us, valid
  500..2500 us).
- Low-pass filter each servo output with `servo_lpf_hz` (default 20 Hz, 0
  disables) after the mixer and before the PWM/SBUS write; motor slots bypass
  the filter.
- Report the logical servo ceiling (`MAX_SUPPORTED_SERVOS`, 16) to MSP; neither
  the wired output count nor the mixer rule slots are that number (see §4).

References: `src/main/fc/rc_modes.h:29` (`BOXARM`),
`src/main/fc/rc_controls.c:213`, `src/main/fc/fc_core.c:359-364`;
`docs/fc/failsafe-chain-design.md` §§6.5, 6.9.

## 3. Interface

`main/rc/rc_output.h`:

```c
bool rcOutputInit(void);
bool rcOutputStart(void);
void rcOutputStop(void);

void rcOutputProcess(const rcChannels_t *rc,
                     const controlSetpoint_t *ctl,
                     outputMode_t mode,
                     uint32_t dtUs);

/* Pure conversion used by MANUAL on the FC target and reusable by O5. */
void rcOutputBuildManualSetpointFromCommand(const failsafeRcCommand_t *cmd,
                                            controlSetpoint_t *out);
```

`dtUs` is the measured control-loop period and drives the mixer speed limiter.
The legacy `rcOutputReconfigurePwm()` remains only as a side-effect-free stub
that returns `false`: output mapping is frozen after boot.

`outputMode_t` and `controlSetpoint_t` are owned by the L0 header
`main/control/setpoint.h`.

### 3.1 Numeric ranges

| Parameter | Type | Range | Meaning |
|---|---|---|---|
| `rc->channels[i]` | `uint16_t` | 800..2200 us | failsafe if outside |
| `ctl->axis[i]` | `q15_t` | [-1, 1) | roll, pitch, yaw, throttle |
| `ctl->rollDeg` | `q16_t` | +-45 deg | STAB/NAV only |
| `ctl->throttle` | `q15_t` | [0, 1) | 0..32767 |
| `servo_lpf_hz` | `uint16_t` | 0..400 Hz | servo LPF cutoff; 0 disables, default 20 |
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
- Arm switch: `IS_RC_MODE_ACTIVE(BOXARM)` (`src/main/fc/rc_modes.h:29`). The
  arm request is refused while any blocker is active: `BOXFAILSAFE`, the
  failsafe service's arming latch, or `navigationIsBlockingArming()`. iNav's
  arming gate is
  `src/main/fc/fc_core.c:359-364`; the latch's set/clear points are
  `src/main/flight/failsafe.c:585-611`, adopted in `docs/fc/failsafe-chain-design.md`
  §6.9. There is no channel-5 threshold and no safe-pulse/rearm cycle: the
  former `s_rearmRequired` latch is an iNav "Extra" and is removed
  (`docs/fc/failsafe-chain-design.md` §§3, 6.9).
- Arming-disable report: the armed/disarmed state and the reported reason share
  one flag word. iNav `updateArmingStatus()` returns immediately once
  `ARMING_FLAG(ARMED)` is set (`src/main/fc/fc_core.c:200-204`), so blockers are
  computed only while disarmed and the reported mask is empty while armed. The
  Configurator therefore cannot show ARMED together with
  `ARMING_DISABLED_THROTTLE`; the throttle stick is still sampled while armed
  because the disarm rule needs `throttleLow` (`src/main/fc/fc_core.c:361-364`,
  `src/main/fc/rc_controls.c:213-242`).
- Failsafe output is owned by the failsafe chain, not by this layer:
  `failsafeProcedureLogic` selects roll/pitch/yaw/throttle per procedure
  (`src/main/flight/failsafe.c:101-144`, adopted in
  `docs/fc/failsafe-chain-design.md` §6.10) and the armed/disarmed slot policy
  is the table in §12 below. This layer never emits a private "failsafe pulse
  table"; a narrower active range clamps whatever the chain commands.
- While disarmed, an output fed by `INPUT_STABILIZED_THROTTLE` is set to
  `mincommand` on every TARGET; `INPUT_RC_THROTTLE` keeps its normal mixed
  value. This is a project deviation from iNav's `servos.c:464-475`, which
  also overrides `INPUT_RC_THROTTLE` on gyro-enabled builds.
- Servo LPF: `main/control/servo_filter.c` implements iNav `filterServos()`
  (`src/main/flight/servos.c:230-247`) with the biquad section from
  `src/main/common/filter.c:208-224` and `:266-283`, using
  `BIQUAD_Q = 1/sqrt(2)` (`src/main/common/filter.h:94`) and
  `servo_lpf_hz` (`src/main/fc/settings.yaml:1472-1477`). The section is a
  second-order Butterworth LPF in Q1.30; coefficients come from the parameter
  and the output call's `dtUs`, the first sample after initialisation seeds the
  state, and a cutoff of 0 or at/above Nyquist is a passthrough. The filtered
  pulse is clamped to the active range, then the existing `rcOutputClampUs()`
  clamp runs. `s_servoSlots[]` excludes `OUTPUT_DOMAIN_MOTOR`, so motor slots
  never enter the filter.
- Only this module calls `pwmOutputSetChannelUs`.
- Boot output gating: `rcOutputInit()` validates the frozen plan, calls
  `pwmOutputInit()` with the HAL held inactive, and preloads the disarmed
  motor/servo pulses. Hardware PWM timers are started only by
  `rcOutputStart()`, which `fcMain()` calls after all boot initialization and
  scheduler task registration, immediately before `schedulerStart()`. If
  `schedulerStart()` fails, `fcMain()` calls `rcOutputStop()` so no PWM is
  emitted while the system is not running. A failed `rcOutputStart()` leaves
  all outputs disabled and keeps arming blocked through `PWM_OUTPUT_ERROR`.
- Output capability: all current TARGETs use the **candidate S output model**
  (`TARGET_OUTPUT_MODEL_CANDIDATE_S = 1`, `main/pwm/output_candidate.*` and
  `output_model.*`). The boot-resolved `outputCandidatePlan_t` is frozen for
  the power cycle; `rcOutputCount()` returns its `activeCount`. The plan
  allocates motor first, then the servo span (including gaps), subtracts
  runtime UART/ADC/LED/I2C claims, enforces the 12-channel active hardware PWM
  cap (`OUTPUT_CANDIDATE_MAX_ACTIVE == 12`), and reports `motorMissing` /
  `unassignedServoCount` / frequency-group failure as `PWM_OUTPUT_ERROR`
  arming blockers. The legacy `TARGET_OUTPUT_SLOTS` table remains a
  compatibility/fallback path, not the active mapping on these TARGETs.
  `mixerSetUsableOutputs()` receives the installed servo slot count, so rule
  slots are never mistaken for physical outputs. The MSP servo report remains
  the logical `MAX_SUPPORTED_SERVOS` (16) (`o2-mixer.md` §4.2).
- Reconfiguration: **runtime output remapping/reinitialisation is removed**.
  Mapping-related configuration writes are rejected while armed; while
  disarmed they update only the config view and the new mapping takes effect
  after reboot. `rcOutputReconfigurePwm()` is a false-returning stub and never
  touches the HAL. A boot-plan hole is skipped; shortage, missing motor or
  frequency-group exhaustion prevents arming with `PWM_OUTPUT_ERROR`.
- Current candidate counts: `FC_C6_GY87` = 12 candidates (S1..S12, 12 active
  cap), `FC_C6_NOGYRO` = 14 candidates (S1..S14, 12 active cap),
  `FC_S3_GY87` = 7 candidates (S1..S7, 7 outputs). See
  `docs/fc/candidate-output-model-design.md`.

References: `src/main/fc/rc_modes.h:29`, `src/main/fc/rc_controls.c:213`,
`src/main/fc/fc_core.c:359-364`, `src/main/flight/failsafe.c:101-144`,
`:585-611`, `src/main/flight/servos.c:458-471`;
`docs/fc/failsafe-chain-design.md` §§3, 6.9, 6.10.

## 5. Error handling

- No RC link: failsafe.
- Invalid setpoint: failsafe.
- Invalid range setting (outside 500..2500 or `min >= max`): rejected, the
  previous range stays active.
- `rcOutputBuildManualSetpoint(NULL, out)` sets `valid = false`.
- PWM init failure: `rcOutputInit` returns `false`; `fcMain` logs and continues
  with output writes disabled. PWM start failure: `rcOutputStart` returns
  `false`, deinitializes the HAL and leaves outputs disabled.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 120 per control-slot call (configured `looptime`, default 200 Hz) |
| RAM | state flags and mixer table pointer |

## 7. Tests

- `test_rc_output` (existing): passthrough unchanged, the `BOXARM` gate, the
  arm blockers, the failsafe service's held command, output count follows the
  candidate/boot output plan, a plan hole keeps later slots, no remap while armed. The
  servo LPF rows cover zero-cutoff passthrough, 20 Hz step smoothing and
  convergence, and the motor-slot bypass.
- `test_servo_filter`: zero-cutoff and Nyquist/above-Nyquist passthrough,
  first-sample initialisation, 25 Hz square-wave attenuation at a 20 Hz
  cutoff, step convergence, and the Butterworth coefficient/DC-gain check.
- `test_output_manual`: RC axes at centre, full deflection both signs, `BOXARM`
  off throttle at `mincommand`, mode switch without a servo jump.
- `test_output_stab`: STAB applies the mixer; invalid setpoint fails safe.
- Range: with 500..2500 active, full deflection and the failsafe command stay
  inside it; with 1000..2000 active, the same input is clamped to 1000/2000; an
  invalid pair leaves the previous range unchanged.
- Parity: bridge target passthrough equals the pre-change output; FC MANUAL
  equals the mixer applied to the RC axes.
- Fault injection: `rc->valid = false`, stale `lastUpdateMs`, `ctl->valid =
  false`, `BOXARM` toggled mid-frame, PWM write failure counter; each must reach
  the failsafe chain's output within the configured delay. Arming stays refused
  while the failsafe latch is set, and a link glitch that never reaches
  `FAILSAFE_LANDED` does not force a rearm cycle
  (`docs/fc/failsafe-chain-design.md` §6.9).

References: `src/main/fc/rc_modes.h:29`, `src/main/flight/servos.c:458-471`,
`src/main/flight/failsafe.c:585-611`;
`docs/fc/failsafe-chain-design.md` §§6.9, 6.10.

## 8. Acceptance evidence

Existing tests green, parity table, scope capture in MANUAL and STAB.

Historical r64 evidence (pre-candidate model): `FC_C6_GY87` drove 7 wired
outputs (`TARGET_OUTPUT_SLOT_COUNT` = 7). The current TARGETs use the candidate
S model with counts listed in §4; board/HIL validation of the current candidate
mappings remains pending for NOGYRO/S3. The MSP servo reports remain the logical
`MAX_SUPPORTED_SERVOS` ceiling on every target: `MSP2_INAV_MIXER` byte 8 = 16
and `MSP_SERVO_CONFIGURATIONS` = 224 bytes (16 × 14). `test_mixer` and
`test_msp_fc` assert that shape; active candidate outputs and the sixteen
logical servo slots are separate facts.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether NAV may be selected before V5 | rejected until V5 |
| 2 | Stick expo on the manual axes | no in V4 |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| O3a | init, `BOXARM` gate and blockers, failsafe-service command plumbing, passthrough, manual setpoint | `rc_channels.h`, `hal_pwm.h`, `setpoint.h` | `test_rc_output`, `test_output_manual` | 260 |
| O3b | STAB/NAV mixer path, mode dispatch guard | O3a header, `mixer.h`, `setpoint.h` | `test_output_stab`, parity | 220 |

## 12. 2026-11-17 changes

- One setpoint domain: `axis[0..2]` carry the signed iNav command domain
  ±500 and `axis[3]` is Q15 throttle. `controlComputeRcCommand()` is the only
  stick-to-axis conversion; the old public `rcOutputBuildManualSetpoint()` is
  gone, and the `ctl == NULL` path (link-guard targets only) uses a weak seam
  with a static raw-µs fallback.
- The default mixer rule table is empty (`resetMixerFactory()`), so bench
  servo output requires the provisioning checklist
  (`docs/fc/provisioning.md`).
- The disarmed policy is a fixed table: motor slots get
  `mixerMotorZeroUs()` (`3d_neutral` with `FEATURE_REVERSIBLE_MOTORS`,
  otherwise `min_command`) then `mixerApplyDisarmedOverride()`, servo slots
  keep the normal `mixerApply()` output, and only
  `INPUT_STABILIZED_THROTTLE`-fed servo targets use `mincommand`;
  `INPUT_RC_THROTTLE` keeps its normal value on every TARGET.  Arming sets
  `SET_REVERSIBLE_MOTORS_FORWARD` so the first 3D pass starts forward.
