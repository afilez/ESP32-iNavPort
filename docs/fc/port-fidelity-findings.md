# Port fidelity findings

Status: analysis + remediation record, 2026-11-17. The findings below were
fixed in the sections marked "Remediation applied"; sections 6 and 7 are the
current state.
Scope: control chain, navigation, storage, HIL, parameter surface.

This file records why the port drifted, what changed, and what has to change in
the process. It is not a plan.

## 0. The withdrawn directive

The directive this analysis was written against was recorded in
`docs/fc/components/README.md:14-16` at the time. Its text was:

> "This project is **iNav-shaped, independently implemented**. The public
> surface follows the iNav 8.0.0 public surface; the implementation underneath
> is clean-room and original (**this repository is MIT, iNav is GPL**). Only the
> public surface has to be traceable."

That paragraph has since been replaced: `components/README.md` §0 now states
that the implementation is ported from iNav, that both trees are GPL-3.0, and
that there is no clean-room rule. The three facts below explain why the old
directive was wrong.

1. The license claim is false. The repository is GPL-3.0: `COPYING` exists and
   `README.md` §License says the firmware is GPL-3.0 because it contains code
   derived from iNav.
2. iNav is GPL-3.0 as well. Same license, no legal barrier to porting code or
   parameter tables, with attribution.
3. "Only the public surface has to be traceable" licenses re-implementing
   behaviour. Combined with the absence of a behaviour requirement (section 1),
   it is the origin of every invented implementation listed in section 2.

Disposition: clean-room / independent implementation is **not** a project goal
and has been withdrawn from the documentation. Porting from iNav under GPL-3.0
is the intended method.

## 1. Structural cause: no behaviour requirements

No artifact in the repository states, per behaviour:

- inputs, outputs, units and signs;
- where each gain comes from and how it is scaled;
- the effect of every tunable parameter on the output;
- boundary, degenerate and fallback behaviour;
- the iNav reference symbol and line;
- the test criterion that decides equivalence.

With that missing, acceptance could only measure names and defaults, which is
exactly what the remediation plan did (Task 3: "names, defaults and ranges
match"). A parameter can therefore be listed, documented, shown in the
Configurator and never read by any code, and every gate stays green.

## 2. Findings

| # | Finding | Evidence |
|---|---|---|
| F1 | **Fixed-wing heading law is an invention.** iNav flies toward a speed-proportional look-ahead point (`trackingDistance = trackingPeriod * max(velXY,100)`, `navigation_fixedwing.c:274,342-343`) and its cross-track correction is conditional on `nav_fw_wp_tracking_accuracy` (default 0 = off), dead-banded, angle-limited and rate-based (`:426-450`). The project flies to the direct bearing of the waypoint and subtracts an unconditional `crossTrackCm * 2` clamped to ±9000 cdeg (`main/nav/nav.c:58,1053-1057`). At iNav defaults the project applies a correction iNav does not apply at all. | `navigation_fixedwing.c:274,342-343,405,426-450`; `main/nav/nav.c:58,1053-1057` |
| F2 | **Navigation gains never reach the controller.** `s_pidGainParams[]` (`main/config/pg.c`) maps only `mc_*`/`fw_*` PITCH/ROLL/YAW/LEVEL. No `nav_fw_pos_xy_*`, `nav_fw_pos_z_*`, `nav_fw_pos_hdg_*` entry exists, so `bank_fw.pid[PID_POS_XY/POS_Z/POS_HEADING]` always keeps the hard-coded defaults from `pidProfilesReset()`; changing the parameters has no effect. | `main/config/pg.c` (`s_pidGainParams`), `main/nav/fw_position.c:142-145`, `main/nav/fw_altitude.c:120-123` |
| F3 | **Altitude loop is missing terms and mis-scaled.** `nav_fw_pos_z_ff` does not exist in the parameter table and no feed-forward is applied; the official default is 10 (`settings.yaml:2150-2155`) and it is used (`navigation.c:4964`). The altitude D gain is converted as `wire/100` (`fw_altitude.c:126`) while iNav uses `wire/300` for PID_POS_Z (`navigation.c:4961`). | `settings.yaml:2150-2155`; `navigation.c:4959-4968`; `main/nav/fw_altitude.c:121-126` |
| F4 | **Safety parameters are inert.** `nav_wp_max_safe_distance` (iNav refuses arming when the first waypoint is beyond it, `navigation.c:4716`) and `nav_max_altitude` have no consumer. | inert audit, Appendix A |
| F5 | **Inert parameter surface: 64 of 323.** 54 of them are navigation / fixed-wing / multicopter names; the whole `nav_fw_pos_*` and `nav_fw_wp_tracking_*` families are among them. Method and list: Appendix A. | audit script, Appendix B |
| F6 | **Weak references hid unlinked modules.** `rate_dynamics.c` was compiled into `libmain.a` but absent from the image; the host tests link `.c` files directly and could not notice. Patched with `-Wl,-u` anchors; the weak seams in production sources remain. | `docs/fc/evidence/storage/p02-firmware-linkage.md` |
| F7 | **The HIL session has a 500 ms watchdog that iNav does not have.** `hil.c:128-144` ends the session when MSP simulator frames pause; the RX state then reports link loss after 200 ms + `failsafe_delay`, which is what triggered failsafe when entering AutoTune over the console. iNav keeps `SIMULATOR_MODE_HITL` until a disconnect frame. | `main/fc/hil.c:128-144`, `main/rx/rx.c:611-627,704-708`, `main/rc/failsafe.c:255-259` |
| F8 | **Mission load semantics match iNav, but one load path is missing.** `nav_wp_load_on_boot` default OFF matches iNav (`settings.yaml:2577`-family); without it the mission must be loaded per session (`wp load`, MSP 18/19). iNav additionally offers a stick gesture (throttle low, yaw centre, pitch high, roll right = load; roll left = save, `rc_controls.c:266-280`); this tree has no such command. | `rc_controls.c:266-280`; `main/rc/stick_commands.c` |
| F9 | **Yaw sign is reconciled, not a defect.** iNav negates the manual yaw channel once (`fc_core.c:399` tag, `:392` local tree); `INPUT_STABILIZED_YAW` carries the negated value while `INPUT_RC_YAW` is raw. An executable probe on the tag measured `rcData[YAW]=1000 -> rcCommand[YAW]=+500`; the STM32 target comparison and `test_control.c:355,517` agree. Surface direction is therefore a mixer-rule/servo convention. | `docs/fc/inav-oracle-verification.md` §2.3 |

## 3. Attribution

| Layer | Responsibility | Concrete defect |
|---|---|---|
| Scheme | Primary | The withdrawn clean-room paragraph (section 0) plus the absence of any behaviour requirement (section 1) |
| Plan | Contributing | Acceptance measured names/defaults only; CMake frozen after B1 forced weak seams; no parameter-sensitivity or equivalence criterion; behaviour verification deferred to a bench that cannot see inert parameters |
| Execution | Contributing | Kept gates green with weak-symbol copies and link anchors instead of stopping at the first "parameter has no effect" finding |

The clean-room choice itself is not the root cause — an independent
implementation is legitimate when the requirements are specified. The root
cause is that they never were, while the same document told implementers not to
trace behaviour.

## 4. What replaces the withdrawn method

1. **Port under GPL-3.0 by default.** Copy the reference implementation, keep
   the reference symbol and line in the file header, and record every deviation
   with its reason and effect. No clean-room.
2. **Behaviour requirements before code.** Per chain (heading, altitude,
   throttle, failsafe, mission), a table of inputs/outputs/units/gain
   source/parameter effect/boundaries/fallback/reference/test criterion, reviewed
   before implementation.
3. **Executable reference.** `docs/fc/inav-oracle-verification.md`: run the
   reference tree (unit probe) or SITL, record numbers, compare; no hardware
   required for either.
4. **Parameter-effect gate.** A test fails when a navigation/control parameter
   has no consumer unless it appears in an explicit allowlist with a reason
   (for example multicopter parameters on a fixed-wing-only build).
5. **Evidence**: `docs/fc/evidence/inav-probe/<behaviour>.md`.

## 5. Open decisions recorded at analysis time (historical)

1. Remove or rewrite the clean-room paragraph in `docs/fc/components/README.md`
   and record that independent implementation is not a goal.
2. Approve the behaviour-requirement document for the heading/altitude/throttle
   chain before any code edit.
3. Decide the order: safety parameters (`nav_wp_max_safe_distance`,
   `nav_max_altitude`) and the inert-parameter gate first, or the heading law
   first.
4. Decide whether the weak seams in production sources are refactored now or
   recorded as a separate task.

## 6. Remediation applied on 2026-11-17 (port to the iNav law)

| Finding | Code change | iNav reference |
|---|---|---|
| F2 nav gains inert | `main/config/pg.c` `s_pidGainParams[]` now maps `nav_fw_pos_xy_*`, `nav_fw_pos_z_*` (incl. new `nav_fw_pos_z_ff`) and `nav_fw_pos_hdg_*` into `bank_fw`; `nav_fw_pos_z_ff` added to `param_defaults.c` and the index (default 10) | settings.yaml:2132-2180; navigation.c:4949-4972 |
| F3 altitude loop | `fw_altitude.c` D scale is `wire/300` and the FF term `setpoint * kFF` is applied | navigation.c:4961-4966; common/fp_pid.c:36-130 |
| F1 heading law | `nav.c`: cross-track only when `nav_fw_wp_tracking_accuracy > 0`, with iNav's 20 Hz rate filter, deadband, `crossTrack/3` convergence and `nav_fw_wp_tracking_max_angle` clip; the invented `NAV_CROSS_TRACK_GAIN 2` and its unconditional ±90° correction are deleted. Loiter uses the 45-degree circle target and `fw_loiter_direction` now actually selects the side | navigation_fixedwing.c:264-343, 396-463 |
| F1 altitude owner | `fc_main.c` uses `navGetAltitudeTargetCm()` + `FW_ALT_TARGET` (iNav `getDesiredClimbRate` law) instead of the local alt-hold PI for navigation; the PI remains only as the non-navigation fallback | navigation.c:3610-3651 |
| F4 safety params | `nav_wp_max_safe_distance` blocks arming (with yaw bypass), `nav_max_altitude` clamps targets and constant climbs (RTH / WP-enforced exempt); `NAV_ARMING_BLOCKER_NAV_IS_ALREADY_ACTIVE` added | navigation.c:3674-3689, 4708-4721 |
| F4 arming | `rc_output.c`: ARM box evaluated every loop (tryArm), throttle-low gate (`fixed_wing_auto_arm` bypass), switch disarm delay, suppression while a failsafe is active, `disarm_always`; new parameters `fixed_wing_auto_arm`, `disarm_always`, `switch_disarm_delay` | fc_core.c:201-368, 530-612; rc_controls.c:213-242 |
| F6 HIL | `hil.c` forces a disarm on session timeout; a resume cannot inherit an armed state | iNav has no HIL timeout; session end disarms |
| F9 yaw control | `fw_position.c` implements `processHeadingYawController` behind `nav_use_fw_yaw_control` (default OFF), with the yaw deadband and the pidsum limit | navigation_fixedwing.c:364-392 |
| — | `attitude.c` gains changed to iNav `ahrs_dcm_kp/ki` 0.20/0.005; `nav_fw_pos_z_p` 30 and `nav_fw_alt_control_response` 40 defaults | settings.yaml:1488-1497, 2132-2136, 2156-2161 |
| — | `failsafe.c` RTH_IDLE fallback now starts the forced emergency landing instead of dropping | flight/failsafe.c:534-536 |
| — | `fw_autoland` FINISHED stays landed (no LOITER/cruise), LOITER flies the circular target, roll/pitch stick aborts the approach | navigation.c:1188-1192, 2351-2355, 2459-2462 |
| — | new defaults and RTH behaviour: `nav_min_rth_distance` short-RTH (block pilot RTH on an airplane, reset home and land for a forced RTH), climb overshoot +100 cm, proportional descent over `initialDistance - loiterRadius` | navigation.c:80, 1510-1531, 1700-1712, 1629 |

Verification: host tests 103/103; `FC_C6_GY87` builds. The S3 build and the bench/HIL rerun are outstanding.

### Second pass (2026-11-18, host-verified)

| Area | Change | Reference |
|---|---|---|
| RTH landing | FW landing state machine and autoland handover, RTH_FINISHING/FINISHED | navigation.c:1803-1880 |
| Geozone coupling | Zone ceiling cap on the climb target, safe-altitude distance on the enroute target | navigation.c:2710-2758 |
| Waypoint turn smoothing | OFF/ON/ON-CUT, 60-degree passed-by limit, turn-start cut | navigation.c:3047-3056 |
| RTH sanity | 10 Hz sampling, minimum-distance rule | navigation.c:1597-1600, 3148-3156 |
| Angle-mode throttle->pitch | Pitch-down stage below cruise throttle when the ANGLE box is active | flight/pid.c:604-612 |
| GNSS estimator | Prediction, `INAV_W_XY_RES_V` decay, acceleration term under heading validity | navigation_pos_estimator.c:534-547 |
| Autoland flare | Hardware-rangefinder gate; no FLARE without the sensor | navigation.c:2526-2529 |

Verification (2026-11-18 snapshot; the sizes are historical): 104/104 host
tests, C6 image `0xa4390` (674144 bytes, chip id 13), S3 image
640656 bytes with chip id 9.

## 7. Deviation resolution status

Every behaviour deviation found by the audit and its disposition. "Ported"
means the code now follows the cited iNav implementation and is covered by a
host test; "hardware" means no code change can close it on this board.

| Item | Status |
|---|---|
| RTH landing | PORTED. RTH_LANDING hands over to the FW autoland state machine with the `landAborted` gate, SUCCESS -> RTH_FINISHING -> RTH_FINISHED, plus the no-autoland descent fallback (`navigation.c:1803-1880`). Tested in `test/spec/test_nav.c`. |
| FW autoland flare | PORTED. GLIDE->FLARE requires the hardware-rangefinder status exactly as `navigation.c:2526-2529`; this board has no rangefinder, so the gate never opens and the glide continues to LANDING_DETECTED, which is iNav's own behaviour without a rangefinder. A rangefinder driver is a hardware addition, not a port gap. Tested in `test/spec/test_fw_autoland.c`. |
| Dead reckoning | PORTED. `position.c` follows the iNav GNSS estimator: velocity propagation, `INAV_W_XY_RES_V` decay, validity window, and the acceleration term gated on IMU heading validity (`navigation_pos_estimator.c:534-547`). Tests in `test/spec/test_position.c`. |
| Waypoint turn smoothing | PORTED. OFF/ON/ON-CUT, the 60-degree passed-by limit and the turn-start cut (`navigation.c:3047-3056`). Tests in `test/spec/test_nav.c`. |
| RTH sanity checker | PORTED. 10 Hz sampling and the minimum-distance rule (`navigation.c:1597-1600, 3148-3156`). Tests in `test/spec/test_nav.c`. |
| Multicopter parameters | DECIDED. Surface kept for iNav Configurator/CLI parity; marked `NOT_APPLICABLE` with the reason in Appendix A. Removing them would shift the stored blob layout. |
| `nav_fw_cruise_thr` / `fw_min_throttle_down_pitch` | PORTED. The angle-mode throttle->pitch stage (`flight/pid.c:604-612`) is wired in `main/control/control.c`; `fw_min_throttle_down_pitch` and `nav_fw_cruise_thr` are its consumers. Tests in `test/spec/test_control.c`. |
| RTH sanity / energy / battery rows | DECIDED. Per-name disposition in Appendix A. |

## Appendix A — inert parameter disposition (2026-11-17 audit set)

Method: extract every name from `main/config/param_defaults.c`, then search all
`main/**/*.c` except `param_defaults.c`, `param_inav_index.c` and `param.c` for
a quoted use of the name. The audit that produced this set found 323 names, 64
without a consumer. The rows are kept even when a later change wired them, so
the audit set stays auditable; the disposition below was re-checked against the
working tree on 2026-11-18. Re-run Appendix B before treating a `RESERVED` row
as still inert.

Verdicts: `WIRED` means a consumer of the name exists (the consumer is named);
`RESERVED` means no consumer exists yet and the module that must grow one is
named; `NOT_APPLICABLE` means iNav restricts the setting to a platform this
target does not implement, or the name has no iNav counterpart.

### Decisions (2026-11-17)

1. **Multicopter navigation (`nav_mc_*`, `nav_mc_braking_*`) is
   `NOT_APPLICABLE`, and the surface is kept.** The tree has no multicopter
   controller: `main/control/control.c` implements only the fixed-wing outer
   loop, and `main/nav/` has no multicopter bank/braking/speed path, so nothing
   can consume these names. They stay in the table for iNav
   Configurator/CLI parity because removing a row is not a local edit: the
   stored blob is a dense 4-byte row per `paramAt(i)` in index order
   (`main/config/storage.c:428-436`), and a blob whose stored row count differs
   from `paramCount()` is rejected wholesale (`main/config/storage.c:884`).
   Removing any row shifts every later index and invalidates every persisted
   blob. The `mc_*` PID gains are a separate group already mapped to
   `bank_mc` by `main/config/pg.c`; they are not in this appendix.
2. **`inav_allow_dead_reckoning` and the battery/energy parameters are
   `RESERVED`.** The owning modules exist or are the named porting target:
   `main/nav/position.c` (`deadReckonPosition()` runs ungated today),
   `main/sensors/battery.c` (the C1 current/voltage names have no projection to
   `batteryMetersConfig`, and the power/energy fields there have no reader),
   and the RTH energy estimator (iNav `flight/rth_estimator.c`, no local
   counterpart). They are not `NOT_APPLICABLE`: iNav defines them for the
   fixed-wing/general navigation surface this port implements, not for a
   platform the target lacks.
3. **The remainder is classified by evidence, not by name.** A name is `WIRED`
   only when a consumer was found and is quoted in this table; otherwise it is
   `RESERVED` with the absent module, or `NOT_APPLICABLE` when iNav itself says
   the setting is multicopter-only or the name has no iNav counterpart.

No code was changed with these decisions.

| Parameter | Group | Disposition | Consumer / reason |
|---|---|---|---|
| `nav_mc_althold_throttle` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_auto_climb_rate` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_bank_angle` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_hover_thr` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_manual_climb_rate` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_wp_slowdown` | Multicopter navigation | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_bank_angle` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_boost_disengage_speed` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_boost_factor` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_boost_speed_threshold` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_boost_timeout` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_disengage_speed` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_speed_threshold` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_mc_braking_timeout` | Multicopter braking | `NOT_APPLICABLE` | No multicopter controller; surface kept (rule 1). |
| `nav_fw_pos_hdg_d` | FW position gains | `WIRED` | `bank_fw.pid[PID_POS_HEADING]` via `s_pidGainParams[]` (`main/config/pg.c`), read by `fwPositionUpdate()` (`main/nav/fw_position.c`). |
| `nav_fw_pos_hdg_i` | FW position gains | `WIRED` | Same as `nav_fw_pos_hdg_d`. |
| `nav_fw_pos_hdg_p` | FW position gains | `WIRED` | Same as `nav_fw_pos_hdg_d`. |
| `nav_fw_pos_hdg_pidsum_limit` | FW position gains | `WIRED` | `paramOr()` in `fwPositionUpdate()` (`main/nav/fw_position.c:280`). |
| `nav_fw_pos_xy_d` | FW position gains | `WIRED` | `bank_fw.pid[PID_POS_XY]` via `s_pidGainParams[]` (`main/config/pg.c`), read by `fwPositionUpdate()`. |
| `nav_fw_pos_xy_i` | FW position gains | `WIRED` | Same as `nav_fw_pos_xy_d`. |
| `nav_fw_pos_xy_p` | FW position gains | `WIRED` | Same as `nav_fw_pos_xy_d`. |
| `nav_fw_pos_z_d` | FW position gains | `WIRED` | `bank_fw.pid[PID_POS_Z]` via `s_pidGainParams[]` (`main/config/pg.c`), read by `fwAltitudeUpdate()` (`main/nav/fw_altitude.c`). |
| `nav_fw_pos_z_i` | FW position gains | `WIRED` | Same as `nav_fw_pos_z_d`. |
| `nav_fw_pos_z_p` | FW position gains | `WIRED` | Same as `nav_fw_pos_z_d`. |
| `nav_fw_wp_tracking_accuracy` | FW waypoint tracking | `WIRED` | `navWaypointHeading()` (`main/nav/nav.c:895`). |
| `nav_fw_wp_tracking_max_angle` | FW waypoint tracking | `WIRED` | `navWaypointHeading()` (`main/nav/nav.c:917`). |
| `nav_fw_wp_turn_smoothing` | FW waypoint tracking | `RESERVED` | Waypoint turn smoothing is absent from `main/nav/nav.c` (section 7). |
| `nav_fw_heading_p` | FW heading | `RESERVED` | iNav reads `bank_fw.pid[PID_HEADING]` as the heading-hold rate term (`flight/pid.c:1000`); `PID_HEADING` has no reader in `main/control/pid.c`. |
| `nav_fw_yaw_deadband` | FW heading | `WIRED` | `paramOr()` in `fwPositionUpdate()` (`main/nav/fw_position.c:269`). |
| `fw_min_throttle_down_pitch` | FW control | `WIRED` | `s_fwMinThrottleDownPitch`, loaded by `controlRefreshLimits()` and consumed by `pidLevelThrottlePitchDown()` from `controlBuildStabSetpoint()` (`main/control/control.c`, `main/control/pid.c`). |
| `fw_yaw_iterm_freeze_bank_angle` | FW control | `WIRED` | `s_fwYawItermFreezeBankAngle`, loaded by `controlRefreshLimits()` and used by `controlRunAttitudeLoop()` (`main/control/control.c`). |
| `nav_fw_cruise_speed` | FW control | `RESERVED` | iNav uses it only in the RTH energy estimator (`flight/rth_estimator.c`), which has no local counterpart; the name has no other reader. |
| `nav_fw_land_dive_angle` | FW control | `RESERVED` | `main/nav/fw_autoland.c` has glide/flare pitch constants and no dive-angle input. |
| `nav_fw_manual_climb_rate` | FW control | `RESERVED` | `main/nav/alt_hold.c` has no stick->climb-rate mapping. |
| `nav_fw_soaring_motor_stop` | FW soaring | `RESERVED` | No soaring module in `main/nav/`. |
| `nav_fw_soaring_pitch_deadband` | FW soaring | `RESERVED` | No soaring module in `main/nav/`. |
| `nav_max_altitude` | Navigation safety | `WIRED` | `navLimitClimbRateCms()` and `navLimitTargetAltitude()` (`main/nav/nav.c`). |
| `nav_wp_max_safe_distance` | Navigation safety | `WIRED` | `navFirstWaypointTooFar()` (`main/nav/nav.c:1834`), arming blocker. |
| `nav_auto_speed` | Navigation speed | `NOT_APPLICABLE` | iNav's `getActiveSpeed()` is multicopter-only (`navigation.c:4211`) and the setting is documented as such. |
| `nav_manual_speed` | Navigation speed | `NOT_APPLICABLE` | Multicopter POSHOLD/CRUISE speed limit (iNav settings description). |
| `nav_max_auto_speed` | Navigation speed | `NOT_APPLICABLE` | Multicopter autonomous speed limit (iNav settings description). |
| `nav_cruise_yaw_rate` | Navigation modes | `RESERVED` | The project has no NAVCRUISE/NAVCOURSEHOLD box, so the course-hold yaw limit has no caller. |
| `nav_overrides_motor_stop` | Navigation modes | `RESERVED` | `main/config/feature_map.h` has no `FEATURE_MOTOR_STOP` bit; `main/fc/rc_modes.c:649` records the absence. |
| `nav_user_control_mode` | Navigation modes | `NOT_APPLICABLE` | Multicopter POSHOLD control mode (iNav settings description); no multicopter controller. |
| `nav_rth_climb_ignore_emerg` | RTH / mission | `RESERVED` | RTH initial-climb phase in `main/nav/nav.c` does not read it. |
| `nav_rth_tail_first` | RTH / mission | `NOT_APPLICABLE` | iNav applies it only when not fixed-wing (`navigation.c:1607`). |
| `nav_rth_trackback_distance` | RTH / mission | `RESERVED` | iNav `navigation/rth_trackback.c` has no local counterpart; `main/nav/` has no trackback module. |
| `nav_rth_trackback_mode` | RTH / mission | `RESERVED` | Same as `nav_rth_trackback_distance`. |
| `nav_wp_mission_restart` | RTH / mission | `RESERVED` | `main/nav/mission.c` / `main/nav/nav.c` implement no mission-restart policy. |
| `nav_land_maxalt_vspd` | RTH landing | `PORTED` | Upper clamp of the no-approach RTH landing descent ramp (`main/nav/nav.c`, iNav `navigation.c:1699-1783`), cached per `paramChangeCount()`; the rangefinder-gated FLARE stage is unchanged. |
| `nav_land_minalt_vspd` | RTH landing | `PORTED` | Lower clamp of the same no-approach RTH landing descent ramp (`main/nav/nav.c`, `navigation.c:1699-1783`); the rangefinder-gated FLARE stage is unchanged. |
| `nav_land_slowdown_maxalt` | RTH landing | `PORTED` | Altitude above home where the no-approach RTH landing descent ramp reaches the max descent speed (`main/nav/nav.c`, `navigation.c:1699-1783`); FLARE unchanged. |
| `nav_land_slowdown_minalt` | RTH landing | `PORTED` | Altitude above home at which the no-approach RTH landing descent ramp reaches the min descent speed (`main/nav/nav.c`, `navigation.c:1699-1783`); FLARE unchanged. |
| `nav_landing_bump_detection` | RTH landing | `NOT_APPLICABLE` | iNav uses it only in `navigation_multicopter.c:832`. |
| `bat_voltage_src` | Battery / energy | `RESERVED` | `main/sensors/battery.c` reads `voltageSource` only as configured/nonzero; RAW/SAG_COMP selection and the ADC path are not ported. |
| `cruise_power` | Battery / energy | `RESERVED` | RTH energy estimator (iNav `flight/rth_estimator.c`) absent; the `batteryMetersConfig` field has no reader. |
| `current_meter_offset` | Battery / energy | `RESERVED` | `main/sensors/battery.c`: the PG field exists and the ESC path is read, but there is no C1->PG projection for this name. |
| `current_meter_scale` | Battery / energy | `RESERVED` | Same as `current_meter_offset`. |
| `current_meter_type` | Battery / energy | `RESERVED` | Same as `current_meter_offset`. |
| `idle_power` | Battery / energy | `RESERVED` | RTH energy estimator absent; the `batteryMetersConfig` field has no reader. |
| `rth_energy_margin` | Battery / energy | `RESERVED` | RTH energy estimator absent; the `batteryMetersConfig` field has no reader. |
| `inav_allow_dead_reckoning` | Dead reckoning | `RESERVED` | `main/nav/position.c` `deadReckonPosition()` runs ungated; the flag has no reader. |
| `att_yaw_ref` | Local-only / legacy | `NOT_APPLICABLE` | Local scaffold name with no iNav counterpart; board alignment is `align_board_yaw` (`main/attitude/attitude.c:129`). |
| `serialrx_uart` | Local-only / legacy | `NOT_APPLICABLE` | No iNav setting; the RX port is derived from the serial function mask (`main/config/port_config.c:892`, `main/bridge/fc_bridge.h:68-70`). |

Counts: 17 `WIRED`, 4 `PORTED`, 21 `RESERVED`, 22 `NOT_APPLICABLE` (14
multicopter navigation, 8 other). The table is the audit set; it is not a list
of defects to remove.

## Appendix B — audit command

```bash
python3 - <<'EOF'
import re, glob, os
names = sorted(set(re.findall(r'\{\s*"([a-z0-9_]+)"\s*,',
                              open('main/config/param_defaults.c').read())))
body = "\n".join(open(p, errors='ignore').read()
                 for p in glob.glob('main/**/*.c', recursive=True)
                 if os.path.basename(p) not in
                 ('param_defaults.c', 'param_inav_index.c', 'param.c'))
inert = [n for n in names if f'"{n}"' not in body]
print(len(names), "params,", len(inert), "without a consumer")
print("\n".join(inert))
EOF
```