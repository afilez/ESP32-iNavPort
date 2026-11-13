# O4 — Failsafe

Status: **implemented; bench validation in progress**
Target design: `docs/fc/failsafe-chain-design.md`
Implementation: `main/rc/failsafe.c/.h`

## Ownership

Failsafe owns the RX-link judgement, the eight-phase machine, procedure
selection/execution, the arming latch, and the published phase/active views.
It does not own GNSS providers, position estimation, `GPS_ESTIMATED_FIX`, or
PWM writing.

The navigation data-provision and estimated-fix producer contract is in
`docs/fc/components/n3-position.md` §2.1. The GNSS provider documents cover
measured data and transport only.

## Implemented surface

- `failsafeOnValidDataReceived()` / `failsafeOnValidDataFailed()` from the RX
  aggregation; failure and recovery periods are `200 ms + configured delay`.
- `FAILSAFE_IDLE`, `RX_LOSS_DETECTED`, `RX_LOSS_IDLE`, `RETURN_TO_HOME`,
  `LANDING`, `LANDED`, `RX_LOSS_MONITORING`, `RX_LOSS_RECOVERED`.
- `BOXFAILSAFE` as a trigger, JustDisarm, stick-motion recovery, RTH/landing
  forced-navigation bindings, `failsafe_off_delay` and `!armed` exits.
- `FAILSAFE_MODE`, `ARMING_DISABLED_FAILSAFE_SYSTEM`,
  `ARMING_DISABLED_RC_LINK`, and `rcOutputForceDisarm()`.
- Both `checkGPSFixFailsafe()` insertion points and the min-distance
  estimated-fix branch.
- Procedure control policy: hold/neutral per axis, `forceAngleMode`,
  `bypassNavigation`, and last-good capture while inactive.
- MSP, OSD, LED, IBUS and HIL consume the service; no second failsafe state.

## Verification

- Host: `test_failsafe`, `test_control`, `test_rc_output`, `test_msp_fc`,
  `test_osd`, `test_ibus_telemetry`, `test_rx`, `test_rx_sbus`.
- Firmware build: `FC_C6_GY87` passes.
- Bench: see `docs/fc/evidence/FAILSAFE/`.
