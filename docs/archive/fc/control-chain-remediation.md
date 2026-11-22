> Historical record. Superseded; not a current source.

# Control chain remediation plan

Status: remediation plan derived from
`docs/fc/control-chain-audit.md`. No code in this document.
Scope: fixed-wing `rxCommand -> PID -> input table -> mixer -> PWM` chain for
`FC_C6_GY87` / `FC_S3_GY87`.
Authority: iNav 8.0.0; every decision below names the iNav source it restores.

The plan has one rule: **restore iNav behaviour or remove the invented
behaviour**. It does not add a third convention.

## 1. Decisions at a glance

| Audit item | Defect | Decision | iNav source | Phase |
|---|---|---|---|---|
| A2 | Compiled 4-rule default mixer | Empty reset; presets only on explicit user load + save | `flight/servos.c:80-95` `Reset_servoMixers()` | P0 |
| Turn assistant | Unconditional yaw-only assist in STAB | Remove the unconditional call now; port the full feature behind `TURN_ASSISTANT` later | `flight/pid.c` `pidTurnAssistant()` | P0 / P5 |
| A1 | Two channel maps | `channelMap` is the only owner; `MSP_RX_MAP` converts 0<->1; `map` CLI writes it; `rx_map_*` frozen mirror; one-time migration | `rx/rx.h:97`, `fc/settings.yaml:634-638` | P1 |
| A4/A5/A9 | Raw-stick setpoint domain + asymmetric yaw negation + duplicate manual builder | One `rcCommand`-domain setpoint for manual and STAB; delete the extra flip and the duplicate builder | `fc/fc_core.c:390-414`, `flight/servos.c:276-305` | P2 |
| A6/A7/A8 | PID limited/normalized by angle, then re-scaled | PID sum limit 500, `axisPID[]` mixer domain, no `inputAngleToDomain()` re-scaling, gains normalized by 500 | `flight/pid.c:812-819,1455-1461` | P3 |
| A3 | `applyRateDynamics` missing | Port `rate_dynamics.c` and apply it to non-manual R/P/Y | `fc/fc_core.c:401-409`, `flight/rate_dynamics.c:49-95` | P4 |
| Arm/disarm | Project-specific arm policy | Align to iNav `ARMING_FLAG` / `motor_disarmed` / `writeServos`; keep the project failsafe integration | `flight/mixer.c`, `flight/servos.c` | P6 |
| Target/slot | Surface assignment can look like an axis cross | No chain change; add a target->GPIO validation and a test | `flight/servos.c` `mixerUsesServos` | P6 |

## 2. Phase P0 — stop the invented behaviour

### 2.1 Empty default mixer

`main/config/pg.c:resetMixerFactory()` must not write rules. iNav
`Reset_servoMixers()` sets every rule to `targetChannel=0, inputSource=0,
rate=0, speed=0` and only `conditionId=-1` under the programming framework.

Implementation:

```c
memset(mixerProfiles, 0, sizeof(mixerProfiles));
primary->mixer_config.platformType = PLATFORM_AIRPLANE;
primary->mixer_config.appliedMixerPreset = 0xFFFF;  /* iNav -1 */
for (i = 0; i < MAX_SERVO_RULES; i++) {
    primary->ServoMixers[i].conditionId = -1;
    mixerProfiles[1].ServoMixers[i].conditionId = -1;
}
```

Remove the four `targetChannel/inputSource/rate` assignments. Keep the
`conditionId=-1` default because the project has logic conditions.

Presets stay a user action: the Configurator/MSP preset load or `smix` writes
the rules, then `save` persists them. No compiled preset.

Test: after `mixerProfilesReset()`, `mixerLoadTable() == 0`; after a user
`smix` + save + reboot, the rules persist.

Migration: existing stored `mixerProfiles` are preserved. Only `defaults` /
`erase` produce an empty table. No silent wipe of a user table.

### 2.2 Remove the unconditional turn assistant

`controlApplyCoordinatedTurn()` currently runs for every `OUTPUT_MODE_STAB`
airplane. iNav gates it on `FLIGHT_MODE(TURN_ASSISTANT)` and modifies
`pidState[ROLL/PITCH/YAW].rateTarget` after `imuTransformVectorEarthToBody()`.

Decision: remove the call from `controlBuildStabSetpoint()` in P0. The feature
returns in P5 only with a `TURN_ASSISTANT` mode box and the full iNav path. This
removes invented behaviour without pretending the feature exists.

Test: STAB airplane with no turn-assistant mode produces no yaw offset from a
roll input; the existing roll/pitch/yaw PIDs are the only contributors.

## 3. Phase P1 — single channel map

### 3.1 Owner

`rxInputConfig.channelMap` (PG `rx_range`, 1-based) is the only owner.
`rx_map_0..3` become a read-only mirror or are removed. iNav has one `rcmap`
(`rxConfig.rcmap`, 0-based).

### 3.2 MSP

`MSP_RX_MAP` (`msp_fc.c:3280-3310`):

- read: `reply[i] = channelMap[i] - 1` for `i < RX_MAP_COUNT`;
- write: `channelMap[i] = payload[i] + 1`, range-check `payload[i] < 4`;
- the write goes through `rxInputConfig` and persists on `save`.

### 3.3 CLI

`map` (`console.c:2662-2675`) keeps the `AETR1234` syntax and writes
`channelMap`; it must not be a separate store. `dump`/`diff` read the same
`channelMap`.

### 3.4 Migration

Add one storage-version step:

- If `rx_map_*` differs from the default `0,1,2,3`, copy it to
  `channelMap[i] = rx_map_i + 1` (the Configurator was writing that surface).
- Else keep the existing `channelMap`.
- Log the chosen map once; then mark `rx_map_*` read-only (or remove them).
- Never keep the two writable.

Test: set the map through MSP, read it through `map`, read the channel display,
reboot, and verify all three agree. Test the migration with a stored
non-default `rx_map_*` and a default `channelMap`.

## 4. Phase P2 — one rcCommand / setpoint domain

### 4.1 Manual

`controlComputeRcCommand()` already produces `cmd` in the iNav `rcCommand`
domain (`control.c:177-215`). `controlSetpoint_t.axis[]` must carry that value
directly:

- `rcOutputBuildManualSetpointFromCommand()`: `axis[1] = pitch`,
  `axis[2] = yaw` (no `-cmd->yaw` flip), `axis[3] = throttle`;
- `rcOutputBuildManualSetpoint()` (from `rc`) is deleted or rebuilt through
  `controlComputeRcCommand()`; do not keep two manual conventions;
- `inputBuildStabilized()` manual branch uses `axis[]` directly, no extra yaw
  negation.

iNav `servos.c:276-286`: `input[INPUT_STABILIZED_*] = rcCommand[*]`.

### 4.2 Stabilized

`controlRunAttitudeLoop()` writes the PID outputs into the same `axis[]` in
mixer units (P3), not into `rollDeg/pitchDeg/yawRateDps` angle fields.
`inputBuildStabilized()` has one branch: `input[INPUT_STABILIZED_*]` from
`axis[]`.

iNav `servos.c:288-290`: `input[INPUT_STABILIZED_*] = axisPID[*]`.

### 4.3 Result

Manual and STAB feed the same sign convention and the same domain. A +100 yaw
rule is the only thing that decides the surface direction; it is the same rule
in both modes.

Test: ch4 1000/1500/2000 -> the same signed `input[INPUT_STABILIZED_YAW]` in
manual and in STAB (with the aircraft stationary), and the same servo
direction.

## 5. Phase P3 — iNav PID units

### 5.1 Limit

`pidStateSetLimit()` must receive the mixer sum limit, not
`max_angle_inclination`:

- ROLL/PITCH: 500;
- YAW: 500 for fixed-wing (`getPidSumLimit`, `pid.c:1455-1461`);
- the I-term limit, anti-windup, TPA and autotune all use this limit.

`max_angle_inclination` remains the **angle target** limit for
`pidLevelComputeTarget()`; it is not the PID output limit.

### 5.2 Output

`pidUpdate()` / `pidApplyFixedWingRateControllerEx()` return `axisPID[]` in
mixer units (+-500). `controlRunAttitudeLoop()` writes them to `axis[]`
directly. `inputAngleToDomain()` is removed from the stabilization path.

### 5.3 Gains

`pidFixedWingGainsUpdate()` normalizes by the 500 mixer limit, not by
`s_rollLimit/s_pitchLimit/s_yawRateLimit`. The gain multipliers stay iNav's.

This changes the effective loop gain. The migration must either:

- rescale the existing `pid_*` parameters by the ratio that preserves the old
  output, or
- require a bench retune.

Do not silently keep the old numbers under a new limit. Document the chosen
path in the release note and `docs/fc/fix-list.md`.

Test: known PID error -> known `axisPID` in mixer units; the 500 clamp; the
I-term limit; a manual/STAB end-to-end vector.

## 6. Phase P4 — applyRateDynamics

Port `flight/rate_dynamics.c:49-95`:

- per-axis `lastRcCommandData` and `iterm[]`;
- sensitivity center/end, weight center/end, correction center/end;
- call it for ROLL/PITCH/YAW only in non-manual modes, exactly
  `fc_core.c:401-409`;
- the rate profile carries the fields with iNav defaults (100/100, 0/0, 0/0).

If the project does not expose the fields yet, add them at the control-rate
profile tail and keep the iNav defaults (the function is a no-op at defaults).
Test: defaults -> identity; non-default sensitivity -> the iNav curve.

## 7. Phase P5 — turn assistant (optional, behind a mode)

Only after P2/P3. Port iNav `pidTurnAssistant()`:

- trigger on a `TURN_ASSISTANT` mode box + airplane state;
- compute the coordinated turn rate, `imuTransformVectorEarthToBody()`;
- add x to ROLL, y to PITCH (`fixedWingCoordinatedPitchGain`), z to YAW
  (`fixedWingCoordinatedYawGain`), each clamped to the rate profile's
  `stabilized.rates[axis] * 10`;
- apply before the PID rate loop.

Do not run it in STAB without the mode. If the project does not want the
feature, leave it out and delete `controlApplyCoordinatedTurn()`.

Test: box off -> no offset; box on + bank -> the expected roll/pitch/yaw rate
targets.

## 8. Phase P6 — arm/output and target mapping

### 8.1 Arm/disarm

Align `rcOutputProcess()`/`controlMotorOutputs()` with iNav:

- `ARMING_FLAG(ARMED)` as the arm source;
- `motor_disarmed[]` and `writeServos()` for the disarmed policy;
- keep the project failsafe integration (`rcOutputForceDisarm`,
  `failsafeApplyControlInput`) as the project wrapper.

Verify the disarmed throttle and motor-zero branches against
`flight/mixer.c` and `flight/servos.c`.

### 8.2 Target -> GPIO

No chain change. Keep the deterministic C6 map:

| target | GPIO |
|---|---|
| 0 | 19 |
| 1 | 18 |
| 2 | 14 |
| 3 | 9 |
| 4 | 6 |
| 5 | 7 |
| motor 0 | 20 |

Add a host test that `TARGET_OUTPUT_SLOTS` -> `s_servoSlots[]` produces this
order. Add the map to the `resource` output (or a `mixer` diagnostic) so a
surface wired to the wrong target is visible. If the user's roll surface is on
GPIO14, it is target2 (YAW) by the table; that is an assignment, not an axis
cross.

## 9. Persistence and migration

| Item | Action |
|---|---|
| Map | One storage step: non-default `rx_map_*` -> `channelMap`; then freeze the params. Never two writable owners. |
| Default mixer | Existing `mixerProfiles` preserved; `defaults`/`erase` produce an empty table. No wipe on upgrade. |
| PID gains | Unit change is behavioral; rescale or retune, documented. No silent number reuse. |
| Rate dynamics | New fields default to the iNav no-op values. |
| Turn assistant | Removed in P0; re-added only with the mode in P5. |

## 10. Acceptance matrix

| Audit ID | Phase | Test |
|---|---|---|
| A2 default mixer | P0 | `mixerProfilesReset()` -> `mixerLoadTable()==0`; user `smix` + save + reboot persists |
| Turn assistant unconditional | P0 | STAB without the mode -> no assist offset |
| A1 map | P1 | MSP write -> `map` read -> channel display -> reboot all agree; migration test |
| A4/A5/A9 setpoint | P2 | Same signed `INPUT_STABILIZED_YAW` in manual/STAB; one builder |
| A6/A7/A8 PID units | P3 | `axisPID` 500 clamp; no `inputAngleToDomain`; gain normalization |
| A3 rate dynamics | P4 | Defaults identity; non-default iNav curve |
| Turn assistant full | P5 | Box off/on vectors |
| Arm/output | P6 | Disarmed throttle/motor zero; target->GPIO map |
| End-to-end | P2/P3 | ch4 1000/1500/2000 -> expected servo in both modes |

## 11. Non-goals

- NAV channel/box assignment: RC-mode application config.
- SBUS driver: output encoding of the same `pulses[]`.
- Servo autotrim, RC adjustments, stick commands: application features.
- Failsafe command generation and HIL: separate services.
- MSP2 mixer/telemetry reporting: protocol surfaces.

## 12. Order and risk

Order: **P0 -> P1 -> P2 -> P3 -> P4 -> P5 -> P6**.

- P0 is low-risk and removes the fabricated default/unconditional assist.
- P1 is independent and fixes the map ownership.
- P2/P3 are coupled; P3 changes loop gain, so bench retune is mandatory.
- P4 depends on P2/P3.
- P5/P6 are feature/output follow-ups.

Stop conditions: a phase is not accepted until its host tests pass and the
relevant bench check in `docs/fc/fix-list.md` is re-run. No phase may keep a
second writable owner or a second sign convention "for compatibility".
