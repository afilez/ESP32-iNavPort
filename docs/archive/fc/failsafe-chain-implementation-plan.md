> Historical record. Superseded; not a current source.

# Failsafe Chain — Implementation Plan

- Date: 2026-11-13
- Target design: `docs/fc/failsafe-chain-design.md`
- Rules: `docs/fc/round-2026-11-13-rules-and-scope.md`
- Status: implemented through F5; F6 bench in progress

## 0. Constraints

- Port iNav 8.0 behavior; no invented state, timing or fallback.
- The estimated-fix branch and the navigation producer are in scope.
- Each numbered checkpoint is committed only after host tests and the applicable
  build pass. Bench evidence is recorded, not assumed.
- No push, no checkout-style rollback.

## 1. Checkpoints

### F1 — State substrate and ownership — DONE (`817c718`)

- Add `flightModeFlags` with `FAILSAFE_MODE = 1 << 9`, `AUTO_TUNE = 1 << 10`
  and the ENABLE/DISABLE/FLIGHT_MODE macros.
- Move every `STATE(AUTO_TUNE)` to `FLIGHT_MODE(AUTO_TUNE)`.
- Add `GPS_FIX_HOME = 1 << 0`, `GPS_FIX = 1 << 1`,
  `GPS_ESTIMATED_FIX = 1 << 10`, `LANDING_DETECTED = 1 << 26`.
- Add `WAS_EVER_ARMED = 1 << 3` and the
  `ARMING_DISABLED_FAILSAFE_SYSTEM` / `ARMING_DISABLED_RC_LINK` accessors.
- Replace the MSP box mask with `rcModesPackBoxModeFlags()`: every bit from the
  pilot mask except `BOXFAILSAFE`, which comes only from `FAILSAFE_MODE`.
- Add `rcOutputForceDisarm()` and remove the safe-pulse/rearm-required extras.

Verification: `test_runtime_state`, `test_pid_autotune`, `test_msp_fc`,
`test_rc_output`, C6/S3 build.

### F2 — RX judgement and failsafe service — DONE (`ab7e643`)

- Port `failsafeConfig_t`, phases, link state and `failsafeState_t` exactly.
- Port `failsafeReset/Init/StartMonitoring/UpdateState`, RX hooks, suspend/resume,
  procedure selection, procedure logic and the two periods.
- Remove the four-state/request/verdict API and all `navFault`/`imuUnhealthy`
  inputs.
- Add both `checkGPSFixFailsafe()` insertion points and the min-distance
  estimated-fix alternative.
- Add live config reload on `paramChangeCount()`.

Verification: rewritten `test_failsafe`, RX aggregation tests, C6/S3 build.

### F3 — Navigation and control bindings — DONE (`ab7e643`, `5ca0cd7`)

- Add forced-RTH and forced-emergency-landing state and cause distinction.
- Add `LANDING_DETECTED` producer, `NAV_MOTOR_STOP_OR_IDLE` query and the
  original-home distance path.
- Add the N3 estimated-fix producer, sentinel fields and timeout freshness.
- Add `failsafeRcCommand_t`, `controlComputeRcCommand()`, hold/neutral
  application and `failsafeRequiresAngleMode()` / `failsafeBypassNavigation()`.
- Route `failsafeIsActive()` into the mixer and output layer.

Verification: `test_nav`, `test_gps_fix_estimator`, `test_gnss_solution`,
`test_control`, C6/S3 build.

### F4 — Publication and consumers — DONE (`ab7e643`)

- Route MSP_STATUS, MSP_STATUS_EX, MSP2_INAV_STATUS and MSP_ACTIVEBOXES through
  the single box packer.
- Route OSD `!FS!`, phase messages and arming-disabled text through the service.
- Route LED, IBUS telemetry and HIL debug through `failsafeIsActive()` /
  `FAILSAFE_MODE`.
- Add suspend/resume around MSP EEPROM/reset and CLI save.

Verification: `test_msp_fc`, `test_osd`, `test_led_effect`,
`test_ibus_telemetry`, C6/S3 build.

### F5 — Configuration, defaults and documentation — DONE (`e25d671`)

- Set delay/recovery defaults to 5, min-distance procedure to DROP.
- Add `failsafe_gps_fix_estimation_delay` default 7 (-1..600) and
  `inav_allow_gps_fix_estimation` default OFF.
- Make `failsafe_throttle` read from the active battery profile; keep the MSP
  payload at 20 bytes.
- Rewrite `docs/fc/components/o4-failsafe.md` as a pointer to the target design.

Verification: `test_param_defaults`, `test_msp_fc`, CLI/MSP readback.

### F6 — Bench — IN PROGRESS

- Box, link-loss, RTH, LAND, JustDisarm, NONE, persistence and MSP-surface
  scenarios from design §10.2.
- Use OpenOCD for live state/task inspection where the serial console cannot
  expose the failure.
- Record raw evidence under `docs/fc/evidence/`.

## 2. Commit discipline

- F1, F2, F3, F4, F5 each get a commit.
- F6 evidence is committed with the fixes it proves.
- A checkpoint that cannot pass its tests stays open; no partial claim.
