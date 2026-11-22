> Historical record. Superseded; not a current source.

# Control chain audit — RX input → rcCommand → setpoint → PID → input table → mixer → output

Status: audit result, 2026-11-13. No code changes in this pass.
Scope: the fixed-wing control path used by `FC_C6_GY87` / `FC_S3_GY87`.
Authority: iNav 8.0.0 (`/home/felix/Downloads/inav`) plus the project tree.

The audit follows the data, not the module names:

```
RX raw channels
  -> channel map / rxrange / provider
  -> rcCommand (getAxisRcCommand, expo, deadband, yaw sign, rates, rate dynamics)
  -> mode + controlSetpoint_t
  -> attitude/rate PID (axisPID)
  -> input table (INPUT_STABILIZED_*, INPUT_RC_*)
  -> servo mixer rules + servoParams
  -> motor mixer
  -> PWM / SBUS / telemetry output
```

Verdicts:

| Verdict | Meaning |
|---|---|
| ALIGNED | Source-level behaviour matches iNav for the audited item. |
| WRONG | Source-level behaviour differs from iNav and changes the output. |
| INVENTED | The project added behaviour/defaults with no iNav source. |
| MISSING | iNav behaviour is absent. |
| UNVERIFIED | Not yet proven either way; the exact next check is named. |

## 1. RX input and channel map

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| rcmap storage | `rxConfig.rcmap`, one owner, 0-based (`rx/rx.h:97`, `fc/settings.yaml:634-638`) | Two owners: `rxInputConfig.channelMap` PG `rx_range` (1-based, `pg.c:505`) and `rx_map_0..3` params group 2011 (0-based, `param_defaults.c:213-216`) | WRONG | The runtime map and the MSP/Configurator map can disagree. |
| MSP_RX_MAP | Reads/writes `rcmap` | Reads/writes `rx_map_*` only (`msp_fc.c:3280-3310`); runtime `rx.c:446` uses `channelMap` | WRONG | Configurator writes the params; the channel path keeps the stale PG. |
| CLI `map` | Writes `rcmap` | Writes `channelMap` only (`console.c:2669`); does not update `rx_map_*` | WRONG | CLI readback changes; Configurator map page keeps the old params. |
| Channel display | `MSP_RC` = mapped `rcData` | `mspFcSnapshotRc` -> `fcBridgeGetChannels` -> `rxGetChannels` = mapped (`fc_main.c:327-345`, `rx.c:939`) | ALIGNED | The display follows `channelMap`, so a Configurator-only map write does not move it. |
| rxrange | Applied in the input map | `mapAndCalibrate()` applies `rxrangeMin/Max` (`rx.c:432-455`) | ALIGNED | — |
| Provider/baud | Per receiver type | `commModeForProvider()` + provider baud (`rx.c:769-812`) | ALIGNED | — |

Conclusion: the map is a dual-owner implementation defect. It can make a logical axis (including roll) read a different physical channel, which is a plausible source of the observed YAW→ROLL cross, but the exact board map still has to be read.

## 2. rcCommand generation

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Stick -> +-500 | `getAxisRcCommand()` | `getAxisRcCommand()` (`rc_curves.c:81-93`) | ALIGNED | — |
| Yaw sign | `rcCommand[YAW] = -getAxisRcCommand(YAW)` (`fc_core.c:392`) | Same (`control.c:194`) | ALIGNED | — |
| Manual rates | `rcCommand[] *= manual.rates[]/100` | Same (`control.c:196-202`) | ALIGNED | — |
| Rate dynamics | `applyRateDynamics()` on R/P/Y in non-manual (`fc_core.c:401-409`) | Absent | MISSING | Rate-dynamics sensitivity/correction/weight are not applied. |
| Yaw expo/deadband | `rcYawExpo8` + `yaw_deadband` | Same inputs (`control.c:194`) | ALIGNED | — |
| `cmd` -> manual setpoint | Manual uses `rcCommand[]` directly | `cmd` is converted back to a raw-stick `axis[]` (`rc_output.c:117-160`), then the input table flips it again (`input_table.c:121-124`) | INVENTED | Net sign happens to match, but the value crosses two sign domains and is fragile. |
| Duplicate manual builder | None | `rcOutputBuildManualSetpoint(rc)` and `rcOutputBuildManualSetpointFromCommand(cmd)` coexist (`rc_output.c:63-115`, `:117-160`) | INVENTED | Two manual paths with different yaw handling. |

## 3. Mode and setpoint

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Manual domain | `rcCommand[]` +-500 | `controlSetpoint_t.axis[]` = raw AETR stick, Q15 | WRONG | A second, non-iNav domain is introduced. |
| Stabilized domain | `axisPID[]` = mixer units, +-500 (`pid.c:819,1455-1461`) | `rollDeg`/`pitchDeg`/`yawRateDps` = PID output in Q16 degrees / deg/s | WRONG | The field names claim angle/rate, but they carry PID outputs. |
| Yaw sign between modes | Both modes feed the same `rcCommand`/`axisPID` sign | Manual flips in `inputBuildStabilized`; stabilized does not (`input_table.c:121-134`) | WRONG | Two sign rules for the same axis; the user's "manual vs stabilized opposite" concern is structurally valid. |
| Throttle | `rcCommand[THROTTLE]` domain, later `inputThrottleToDomain()` | `axis[3]` + `inputThrottleToDomain()` (`input_table.c:136-152`) | WRONG (documented) | Battery-profile throttle scale is applied in the input domain; iNav applies it in the microsecond domain. |

## 4. PID

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| PID sum limit | `getPidSumLimit()` = 500 (fixed-wing yaw 500) (`pid.c:1455-1461`) | `pidStateSetLimit()` gets `max_angle_inclination` (Q16 degrees, e.g. 45) (`control.c:1045-1054`); `PID_TERM_LIMIT_Q16 = 100` (`pid.h:100`) | WRONG | The PID output limit is an angle, not the 500 mixer authority. Anti-windup/clamping semantics differ. |
| Gain normalization | `pidFixedWingGainsUpdate()` normalized by the mixer limit | Normalized by `s_rollLimit`/`s_pitchLimit`/`s_yawRateLimit` (angle/rate) (`control.c:660-664`) | WRONG | Same gains produce a different loop because the normalization base is wrong. |
| PID -> input | `axisPID[]` is already in the mixer domain | `ctl->*` values are re-scaled by `inputAngleToDomain(value, limit)` (`input_table.c:127-133`) | INVENTED | A second scaling stage that iNav does not have. |
| TPA | `pidFixedWingGainsUpdate()` with TPA | Same shape (`control.c:653-664`) | ALIGNED (shape) | Values still depend on the wrong limit above. |
| PIFF | iNav PIFF controller | `pidApplyFixedWingRateControllerEx` (`control.c:672-687`) | WRONG (inherits A6) | Ported shape, but the limit/gain base is the angle limit, not 500. |
| I-term lock/attenuation | `fwRateAttenuation()` | `pidFixedWingRateAttenuation()` (`pid.c:550+`) | WRONG (inherits A6) | Same shape, but `config->maxRate`/limit comes from the angle/rate limit chain. |
| Turn assistant | `pidTurnAssistant()`: earth-frame yaw rate, `imuTransformVectorEarthToBody()`, adds x to ROLL and y to PITCH (`fixedWingCoordinatedPitchGain`), z to YAW (`fixedWingCoordinatedYawGain`) (`pid.c`) | `controlApplyCoordinatedTurn()` adds only a yaw rate (`control.c:745-810`); no earth->body transform, no roll/pitch terms, no pitch/yaw gains | WRONG / MISSING | A banked airplane does not get iNav's body-frame roll/pitch correction; the yaw-only term is a simplification. |

## 5. Input table

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Manual stabilized inputs | `input[STAB_ROLL/PITCH/YAW] = rcCommand[]` (`servos.c:276-286`) | `axis[]` raw stick, yaw negated in the table (`input_table.c:121-124`) | WRONG | Same net only if the raw-stick convention is preserved everywhere. |
| Assisted inputs | `input[STAB_*] = axisPID[]` (`servos.c:289`) | `rollDeg/pitchDeg/yawRateDps` scaled by angle/rate limits (`input_table.c:127-133`) | WRONG | The PID output is re-scaled; this is the second unit conversion. |
| RC inputs | `input[INPUT_RC_*]` from `rcData` | `inputBuildRc()` AETR (`input_table.c:95-105`) | ALIGNED | — |
| Plus/minus and MAX | `constrain()` and `INPUT_MAX_VALUE` | Same (`input_table.c:139-150`) | ALIGNED | — |
| GVARs | `input[GVAR_n]` 0..1000 | Same from `mspLegacyConfig` (`input_table.c:154-170`) | ALIGNED | — |
| ConditionId | `logicConditionGetValue()` | Same (`mixer.c:187-193`) | ALIGNED | — |

## 6. Servo mixer

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Default table | `Reset_servoMixers()` sets every rule rate=0 (empty) (`servos.c:80-95`) | `resetMixerFactory()` writes four +100 rules (`pg.c:333-357`); the comment claims it matches iNav | INVENTED | A fresh/default/config-reset machine has a fabricated mixer. The observed +100 YAW direction comes from here, not from the user. |
| Rule count | Stop at first rate==0 (`servos.c:214-226`) | `mixerLoadTable()` same (`mixer.c:94-105`) | ALIGNED | — |
| Rule accumulation | `servo[target] += input * rate / 100` with speed limit | Same (`mixer.c:270-281`), `mixerLimitRate` = `rateLimitFilterApply4(speed*10)` (`mixer.c:211-235`; iNav `servos.c:420-426`) | ALIGNED | — |
| Servo scaling | `servoParams` min/max/middle/rate | Same (`mixer.c:282-305`; `pg.c:469-473`) | ALIGNED | — |
| Target -> output slot | iNav `mixerUsesServos`, `minServoIndex`, `maxServoIndex`, `computeServoCount()` | `s_servoSlots[]` collects non-motor slots in slot order (`rc_output.c:309-325`); the C6 map is deterministic (6.1) | ALIGNED (deterministic) | If a surface is physically wired to another target, the output follows the rule, not the label. |
| MSP_SERVO_MIX_RULES | 8-byte rule (target, input, rate u16, speed, 0, 100, 0) (`fc_msp.c:521-531`) | Same (`msp_fc.c:4196-4216`) | ALIGNED | — |
| MSP_SET_SERVO_MIX_RULE | 9-byte rule (`fc_msp.c:2229-2241`) | Same (`msp_fc.c:4219-4245`) | ALIGNED | — |
| MSP2_INAV_MIXER | Platform/preset fields | Same documented layout (`msp_fc.c:1268-1298`) | ALIGNED (layout) | — |

### 6.1 Physical slot map (FC_C6_GY87)

`TARGET_OUTPUT_SLOTS` = motor GPIO20, then servo slots GPIO19, 18, 14, 9, 6, 7.
`s_servoSlots[]` therefore maps:

| Mixer `targetChannel` | `s_servoSlots[]` index | GPIO |
|---|---|---|
| 0 | 0 | 19 |
| 1 | 1 | 18 |
| 2 | 2 | 14 |
| 3 | 3 | 9 |
| 4 | 4 | 6 |
| 5 | 5 | 7 |

The board's `smix` table has target0=ROLL, target1=PITCH, target2=YAW,
target3=ROLL. A roll surface wired to GPIO14 is driven by target2 (YAW), not
target0. That is a table/physical-assignment issue, not an axis cross in the
input table; the firmware is doing exactly what the table says. The source
audit cannot see the physical wiring, so the table above is the check to apply.

## 7. Motor mixer

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Default motor table | PG motor mixer | `motorProfileReset()` zeroes it (`pg.c:526-530`) | ALIGNED | A fresh reset has no motor mixer. |
| Board `mmix 0 1000 0 0 0` | n/a | `motorProfileReset()` zeroes the table (`pg.c:526-530`); `motorMixerSet()` is the only writer (`mixer.c:164-170`), so the board value comes from storage/CLI/MSP, not a compiled default | ALIGNED (no compiled default) | There is no invented motor default; the stored value must be checked against the user's intent. |
| Fixed-wing manual motor input | `rcCommand[]` in MANUAL (`mixer.c:523-526`) | `input[INPUT_STABILIZED_*]` always (`mixer.c:399-412`) | ALIGNED (manual) / A6 (STAB) | In manual the input table holds the sticks; in STAB it inherits the unit defect. |
| Throttle/rpy normalization | iNav mixer normalization and clipping (`mixer.c:531-650`) | `mmixApply()` (`mixer.c:356-510`) | ALIGNED (shape) | Clipping/normalization follows iNav; input domain inherits A5/A6. |
| Failsafe clamp / motor stop | iNav `failsafeIsActive()` and `currentMixer[i].throttle<=0` | Same (`mixer.c:463-495`) | ALIGNED | — |

## 8. Output layer

| Item | iNav 8.0 | Project | Verdict | Impact |
|---|---|---|---|---|
| Servo low-pass | `filterServos()` biquad (`servos.c:230-247`) | `servoFilterApply()` (`servo_filter.h/.c`) | ALIGNED (contract) | Numeric equivalence not re-derived in this pass. |
| Constrain to min/max | `servoParams` min/max | `rcOutputClampUs()` | ALIGNED | — |
| Arming/disarm | `ARMING_FLAG(ARMED)`, `motor_disarmed`, `tri_unarmed_servo` | `s_armed`, `TARGET_THROTTLE_ZERO_US`, `rcOutputForceDisarm()` (`rc_output.c:636-730`) | WRONG / PROJECT | The arm state and disarmed policy are reimplemented; verify against iNav's mixer/servos arm path. |

## 9. MSP / CLI / persistence

| Item | Verdict | Evidence |
|---|---|---|
| `MSP_RX_MAP` vs `channelMap` | WRONG | Section 1. |
| `map` CLI vs `rx_map_*` | WRONG | `console.c:2669` only writes `channelMap`. |
| `MSP_SERVO_MIX_RULES` / `MSP_SET_SERVO_MIX_RULE` | ALIGNED | 8-byte/9-byte wire. |
| `MSP2_INAV_MIXER` | ALIGNED (layout) | `msp_fc.c:1268-1298`. |
| `MSP_SIMULATOR` input exposure | ALIGNED | `msp_fc.c:4009-4023`. |

## 10. Tests

| Item | Verdict | Evidence |
|---|---|---|
| Input table tests | ALIGNED to the project's invented domain | `test/spec/test_input_table.c:206-208` asserts the angle/rate scaling, not iNav's `axisPID`. |
| Mixer default tests | Missing | No test asserts a fresh `mixerProfilesReset()` has zero rules. |
| End-to-end vectors | Missing | No test drives a fixed input -> rcCommand -> PID -> input -> servo vector against iNav. |
| Map ownership tests | Missing | No test proves `map` CLI and `MSP_RX_MAP` see the same map. |

## 11. Outside this chain by definition

These are RC-mode application configuration or output/input drivers, not part
of the fixed-wing `rcCommand -> PID -> input -> mixer` logic:

| Item | Why it is not a chain gap |
|---|---|
| NAV mode/channel | RC-mode application config (AUX/box); it selects a mode, it does not change the manual/STAB sign or unit chain. |
| SBUS output | Driver fed by the same `pulses[]` / `s_servoSlots[]`; it does not change the mixer math. |
| Servo autotrim / RC adjustments / stick commands | Application features that write parameters or setpoints. |
| Failsafe command generation | Separate service; only its `cmd` boundary is consumed by this chain. |
| HIL injection | Test input source feeding the same attitude/RC inputs. |
| MSP2 mixer/telemetry side effects | Protocol/reporting surfaces, not the output path. |

There is no unresolved requirement in these items; they are not part of the
chain being audited.

## 12. Systemic conclusion

The audit reduces to two failures, not a list of isolated bugs.

### 12.1 Required iNav behaviour that was not implemented (MISSING)

- `applyRateDynamics()` on R/P/Y in non-manual modes.
- iNav's 500-unit PID sum limit and `axisPID[]` mixer domain (`getPidSumLimit`).
- The manual path feeding `rcCommand[]` directly into `INPUT_STABILIZED_*`.
- The turn assistant's earth->body transform and its roll/pitch/yaw rate-target
  terms.
- A single `rcmap` owner and iNav's empty `Reset_servoMixers()` default.
- iNav's arm/disarm policy for the output layer.

### 12.2 Behaviour/semantics the project invented (INVENTED)

- A second channel map (`rx_map_*`) beside `channelMap`.
- A raw-stick `controlSetpoint_t.axis[]` domain plus an asymmetric yaw negation
  in the input table.
- `inputAngleToDomain()` re-scaling of PID outputs.
- A compiled four-rule servo mixer table.
- A yaw-only turn assistant without the `TURN_ASSISTANT` mode gate.
- A duplicate manual setpoint builder (`rcOutputBuildManualSetpoint` vs
  `...FromCommand`).
- Project-specific arm/disarm and disarmed-throttle policy.

This is not a port with a few bugs; it is a reimplementation that both omitted
iNav constraints and added semantics iNav does not have. The tests assert the
reimplementation, so CI cannot see the divergence. The observed YAW->ROLL cross
is consistent with the map/slot ownership defects; the input table itself does
not cross axes.

## 13. Rework order (no code in this pass)

1. **Single map owner**: `channelMap` as the only persisted/runtime map; `MSP_RX_MAP` converts 0<->1; CLI `map` writes it; remove/freeze `rx_map_*`; add a host test.
2. **Single rcCommand/setpoint domain**: `rcCommand[]` -> `controlSetpoint_t` without the raw-stick round trip; manual and stabilized both feed `INPUT_STABILIZED_*` with the same sign; remove the input-table yaw negation.
3. **iNav PID units**: PID limit = 500 mixer authority; remove `inputAngleToDomain()` re-scaling; align `pidFixedWingGainsUpdate()` normalization.
4. **Port `applyRateDynamics`** or explicitly declare it out of scope.
5. **Empty default mixer**: `motorProfilesReset`/`mixerProfilesReset` leave all rules at rate=0; presets only on explicit user load + save; add a reset test.
6. **Port the turn assistant** (earth->body transform, roll/pitch/yaw terms) or declare the simplification.
7. **Verify target->slot mapping** against iNav `mixerUsesServos`/`minServoIndex`/`maxServoIndex`; add a per-surface test.
8. **End-to-end host vectors** for manual and stabilized: ch4 1000/1500/2000 -> expected servo direction, with the selected rule sign.
