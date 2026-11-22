> Historical record. Superseded; not a current source.

# iNav 8.0 port — audit findings (2026-11-06)

Read-only Oracle audit of commits `1951b03`, `628f502`, `a59b9a2`, `9207e86`,
`4bf0810`, `91781c7` and the current tree, against `/home/felix/Downloads/inav`
(iNav 8.0.0). No code was changed by the audit.

Status: the 12.3 "close the acceptance matrix" result (`91781c7`) is
**overclaimed**. The plan's 12.3 and Final Checklist were reopened. The
`DONE` result is withdrawn until F1/F2/F3/F12 and the register corrections land.

## Findings

| # | Class | Severity | Location | Finding | iNav reference | Suggested correction |
|---|---|---|---|---|---|---|
| F1 | INVENTED | critical | `main/nav/fw_autoland.c:617,647,655`; `main/fc_main.c:1176-1179`; `main/nav/fw_throttle.c:167-171` | GLIDE/FLARE set `landThrottle=true` -> `FW_NAV_CTL_LAND`, so the traditional-landing `[min_thr,0]` clamp keeps ~1200-1400 us. iNav has no `NAV_CTL_ALT` in these states; it forces `NAV_MOTOR_STOP_OR_IDLE`. With the default `nav_fw_land_glide_pitch=0` the aircraft flies level at the glide altitude and never reaches the flare gate. | `navigation_fixedwing.c:627,663-669`; `navigation.c:1121,1143` | In GLIDE/FLARE output idle/0 throttle and skip `fwApplyThrottle`; add a test asserting the idle pulse. Restore the SIL fixture's default glide/flare pitch and assert descent/touchdown. |
| F2 | INVENTED | medium | `main/nav/nav.c:365-370` | The emergency fallback writes `failsafe_fw_pitch_angle` directly as `pitchDeg`. This tree's `pitchDeg` is positive-up; iNav's setting is positive-dive ("Negative values = climb"). Default 100 commands +10 deg climb instead of -10 deg dive. The failsafe O4/O5 override currently hides it in production. | `navigation_fixedwing.c:795`; `settings.yaml:1046-1050` | Negate when writing `pitchDeg`; add a fallback unit test. |
| F3 | MISRECORDED | medium | `main/nav/fw_autoland.c:391-393`; `main/nav/fw_throttle.c:71-108` | `nav_fw_land_final_approach_pitch2throttle_mod` is loaded but never consumed. iNav applies it in FINAL_APPROACH when pitch<0. P10 claims all seven config fields are ported. | `navigation_fixedwing.c:596-601` | Pass the autoland sub-state into the throttle module and apply `mod/100`; add a test. |
| F4 | MISRECORDED | medium | `main/nav/fw_autoland.c:205-212,546,608,637` | GLIDE/FLARE altitude gates compare `pos->altMm/10` (home-relative), not AGL. P10 says "same AGL fallback"; there is no AGL estimate. | `navigation.c:5043-5060,2374,2418` | Correct P10 to "home-relative altitude instead of AGL", or add a landing-elevation offset. |
| F5 | MISRECORDED | medium | `main/fc_main.c:910-913` | The landing detector runs only in emergency/autoland. iNav's `updateLandingStatus()` always runs and also covers failsafe and manual low-throttle. The `failsafeMode` input is dead. | `navigation.c:3335-3341,3374`; `navigation_fixedwing.c:726-732` | Record this in P10 (manual/plain-failsafe low-throttle path does not reach the detector); if iNav auto-disarm is wanted, add `nav_disarm_on_landing`. |
| F6 | MISRECORDED | medium | `docs/fc/port-deviations.md:23` | P12 says the 10 Hz slot is "iNav's task rate". iNav runs the launch controller at the PID/main-loop rate. At 10 Hz the 40 ms `launch_detect_time` transient can be missed. The learnings text is correct; the register contradicts it. | `fc_core.c:939`; `navigation.c:4121`; `navigation_fixedwing.c:825` | Replace "iNav's task rate" with "iNav PID rate -> project 10 Hz; transient detection can be missed". |
| F7 | MISRECORDED | low | `main/config/param_defaults.c:552` | `nav_fw_pos_hdg_pidsum_limit` is `0..1000`; iNav's `PID_SUM_LIMIT_MIN=100`. | `settings.yaml:2370-2373`; `flight/pid.h:25-26` | Change the minimum to 100. |
| F8 | MISRECORDED | low | `docs/fc/port-deviations.md:21`; `tools/check_deviations.sh` groups | P10's groups omit `nav_emerg_landing_speed` and `nav_auto_disarm_delay`; the group gate never validates them. `nav_auto_disarm_delay` only extends the landing-detection timer; there is no actual landing disarm. | `settings.yaml:2804-2810,2968-2973` | Add the two names (or `nav_emerg`/`nav_auto` groups) to P10; record that landing disarm is not implemented. |
| F9 | MISRECORDED | low | `main/config/param_defaults.c:549-560,585` | Beyond the recorded `nav_fw_pos_*` bank mirrors, these 8.4 names have no consumer: `nav_fw_land_dive_angle`, `nav_fw_cruise_speed`, `nav_fw_wp_tracking_*`, `nav_fw_wp_turn_smoothing`, `nav_fw_soaring_*`, `nav_fw_yaw_deadband`, `nav_fw_heading_p`, `nav_fw_pos_hdg_*`. | `navigation_fixedwing.c:679-684,420-460`; `navigation.c:5069` | Add a "name layer present, behaviour not wired" list to P8/P10; mark `nav_fw_land_dive_angle` inert because the traditional LAND path is not ported. |
| F10 | INVENTED | low | `main/nav/fw_autoland.c:565,571,587-588` | The 30 s LOITER timer restarts on LOITER entry; iNav starts it at the first CLIMB_TO_LOITER onEntry and resets only on sequence reset or invalid heading/wind, so iNav's LOITER wait is 30 s minus climb time. | `navigation.c:2247-2248,2276,2345,2348` | Do not reset at line 571; keep the CLIMB start time. |
| F11 | INVENTED | low | `main/fc_main.c:742-745` | Emergency abort fires on link recovery alone; iNav requires `receivingRxDataAndNotFailsafeMode && sticksAreMoving`. | `failsafe.c:548-553` | Add the stick-motion condition, or record the intentional relaxation. |
| F12 | MISRECORDED | medium | `main/nav/nav.c:517-547` vs `:346-352` | `navEmergencyLandingRequest`'s `failsafe_fw_*` attitude fallback requires `pos==NULL/!valid`, but `navUpdate()` returns early on an invalid fix/position, so the roll fallback is unreachable; only "baro invalid but GNSS valid" reaches pitch. The register/learnings claim the fallback is ported. | `navigation_fixedwing.c:794-811` | Keep attitude output on an invalid fix, or state in P10 that the emergency controller does not run on GNSS loss. |
| F13 | MISRECORDED | low | `.sisyphus/notepads/inav-port/learnings.md` [8.3] shrink wording | The note says the shrink-integrator/2 Hz monitor is "the P8 scheme's explicit detail, not in the iNav call site". iNav does pass `PID_SHRINK_INTEGRATOR` at `navigation_fixedwing.c:481`; the implementation matches iNav. | `navigation_fixedwing.c:481`; `common/fp_pid.c:114-119` | Correct the note; do not change the code. |

## Suspicions cleared (not findings)

- The 8.3 final roll smoothness `milliHz = 10*cube + 100` is exact: iNav's
  `NAV_FW_BASE_ROLL_CUTOFF_FREQUENCY_HZ` is 10 Hz and the 2 Hz base applies
  only to pitch (`navigation_fixedwing.c:62,83-87,489-490`). `fw_altitude`
  (`2*cube+100`) and the pitch2thr filter (`2*cube+10`) are also correct.
- The 8.3 shrink-integrator and 2 Hz monitor match iNav
  (`navigation_fixedwing.c:481`; `fp_pid.c:114-119`). `fw_altitude` correctly
  does not shrink (iNav passes only `PID_DTERM_FROM_ERROR`).
- `kT`, D-term and PT1 match `navPidInit`/`navPidApply3`.
- The landing detector thresholds/boundaries are numerically equivalent
  (`fw_emergency.c:44-87`; `test_fw_emergency` 49/50, 99/100, 1/2 dps,
  4/5 ddeg).
- P12 box/feature: id 36, feature bit 30, AIRPLANE-only, box hidden when the
  feature is on (`fc_msp_box.c:271-274`; `fc/config.h:68`;
  `navigation.c:4946`).
- 10.1 geometry: 9-entry approach array, first index 8, int8 `flarePitch`,
  15 m + 100 deg miss, U32 approach length, `launch_timeout` min 0,
  `wp_turn_smoothing` 0..2, 17 launch defaults/ranges (except F7's min).
- P8's bank-mirror record is accurate: `nav_fw_pos_*` writes do not move the
  controller; the gains live in `bank_fw`.

## TEST-ONLY deviations

- `test/sil/sil.c:477-478` overrides `nav_fw_land_glide_pitch`/`flare_pitch`
  to -5/-2 and `flare_alt` to 100; `sil_plant.c:259-261` makes climb a
  function of pitch only, with no thrust coupling. This masks F1: with the
  default `glide_pitch=0` the aircraft never descends. The learnings [10.1]
  records the negative-pitch override but not that it masks the throttle bug.
- SIL skips autoland/emergency peak/RMS attitude and `altitude_error`
  (`sil.c:1502-1512,1574-1577`); the autoland `altitude_error` skip is
  recorded, the emergency peak/RMS skip is not.
- `nav_emergency` calls `navEmergencyLandingRequest()` directly
  (`sil.c:456-458`), not through the failsafe trigger; it asserts the
  emergency state FINISHED, not the failsafe AUTO_LANDING path.

## Top 3 to fix

1. **F1 (critical)**: GLIDE/FLARE idle/motor-stop throttle; restore the SIL
   default glide pitch and assert descent/touchdown.
2. **F2 + F12 (medium)**: emergency fallback pitch sign; decide and implement
   or record the GNSS-loss behaviour with a test.
3. **F3 + register corrections (medium)**: wire
   `final_approach_pitch2throttle_mod`; correct F4-F9 in
   `docs/fc/port-deviations.md` and the learnings; fix F7's minimum.

## Resolution (2026-11-06)

| # | Status | Change | Evidence |
|---|---|---|---|
| F1 | fixed | `fw_autoland.c:557,617,647,655` emits `throttleIdle` for GLIDE/FLARE and the landing-detected FINISHED edge; `fw_throttle.c:161-189` forces 1000 us and bypasses the composition; `fc_main.c:1180-1184` replays the latch. SIL fixture no longer overrides glide/flare pitch or flare altitude; `sil_plant.c` adds the throttle-deficit sink. | `test_fw_throttle` idle pulse, `test_fw_autoland` idle flags, `test_sil_plant` idle sink; SIL `nav_autoland` PASS with default pitch, touchdown 67.7 m along / 6.3 m lateral, `final_throttle_us=1000` |
| F2 | fixed | `nav.c:370-379` negates `failsafe_fw_pitch_angle` into the positive-up `pitchDeg`. | `test_nav` `test_emergency_fallback_runs_without_a_fix` asserts -10 deg |
| F3 | fixed | `fw_throttle.c:187-192` applies `nav_fw_land_final_approach_pitch2throttle_mod/100` in FINAL_APPROACH dives; `fc_main.c:1184` passes the sub-state. | `test_fw_throttle` `test_final_approach_scales_the_dive_correction` |
| F4 | recorded | P10 now says the gates use home-relative altitude, not AGL. | `docs/fc/port-deviations.md` P10 |
| F5 | recorded | P10 states the detector runs only in emergency/autoland; manual/non-emergency failsafe low throttle does not reach it. | P10 |
| F6 | recorded | P12 now says iNav runs the launch controller at PID rate and this tree at 10 Hz, so the 40 ms transient can be missed. | P12 |
| F7 | fixed | `param_defaults.c:552` minimum is 100. | `test_console` range line |
| F8 | recorded | P10 lists `nav_emerg`/`nav_auto_disarm` groups and records that no landing disarm exists. | `check_deviations.sh` group gate |
| F9 | recorded | P8 lists the consumer-less 8.4 names; P10 marks `nav_fw_land_dive_angle` inert (traditional LAND not ported). | P8/P10 |
| F10 | fixed | `fw_autoland.c` no longer restarts the LOITER timer on entry. | `test_fw_autoland` `test_loiter_timer_starts_at_the_climb_stage` |
| F11 | fixed | `failsafe.c:219` adds `failsafeSticksMoving`; `fc_main.c:743` requires it before aborting the emergency landing. | `test_failsafe` stick-motion test |
| F12 | fixed | `nav.c:535-551` evaluates the emergency controller before the fix-validity early returns and emits the failsafe attitude. | `test_nav` `test_emergency_fallback_runs_without_a_fix` |
| F13 | recorded | Learnings [8.3] now cites iNav `PID_SHRINK_INTEGRATOR`; no code change. | `.sisyphus/notepads/inav-port/learnings.md` |
