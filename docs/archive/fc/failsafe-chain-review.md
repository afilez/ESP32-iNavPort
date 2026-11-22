> Historical record. Superseded; not a current source.

# Failsafe Chain Review

- Date: 2026-11-13
- Status: **analysis memo; open questions closed by the target design**
- Scope: `FC_C6_GY87` against iNav 8.0 (`/home/felix/Downloads/inav`)
- Resolution: §7 is closed by `docs/fc/failsafe-chain-design.md`
  §4.4/§4.5/§9.2/§9.7/§12. This memo remains the analysis record, not the
  target.
- Note: the GNSS **code** is committed (`89cafc5`); the GNSS plan remains
  **返工中** for its own bench/Configurator acceptance. This memo does not
  touch GNSS files, does not depend on that work, and records no GNSS decision.

## 1. Why this memo

The user asked for two things:

1. Clarify the iNav 8.0 failsafe chain end-to-end — where the failsafe condition
   is **judged** (protocol drivers and RX core) and where it is **handled**
   (flight core, navigation, output), and how the current firmware maps onto
   that chain.
2. Explain why the iNav Configurator shows the arming-disabled text for the
   current firmware but does not light the failsafe icon.

This memo is the documentary basis for a later solution discussion. It does not
choose or implement a solution.

## 2. iNav 8.0 chain — judgement

### 2.1 Protocol level

The receiver driver reports a frame status byte. `RX_FRAME_FAILSAFE` is
`(1 << 1)` and is only meaningful together with `RX_FRAME_COMPLETE`
(`src/main/rx/rx.h:58-64`).

- **SBUS** decodes the receiver flags byte. `SBUS_FLAG_FAILSAFE_ACTIVE` (bit 2)
  returns `RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE`, with the comment that the
  receiver still sends usable channel data; `SBUS_FLAG_SIGNAL_LOSS` returns
  `RX_FRAME_COMPLETE | RX_FRAME_DROPPED`
  (`src/main/rx/sbus_channels.c:73-85`, repeated for the second decoder at
  `:119-131`).
- **SUMD** returns `RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE` on its failsafe
  status (`src/main/rx/sumd.c:123`). **GHST** derives
  `RX_FRAME_FAILSAFE` from `ghstDetectFailsafe()` (`src/main/rx/ghst.c:248`).
  **SRXL2** sets the bit for its failsafe/hold conditions
  (`src/main/rx/srxl2.c:180,211,394-419`).
- **CRSF** returns `RX_FRAME_COMPLETE` for a valid RC frame and has no
  protocol failsafe bit (`src/main/rx/crsf.c:218`). **IBUS** returns
  `RX_FRAME_COMPLETE` only after a checksum-valid frame and has no failsafe
  bit (`src/main/rx/ibus.c:169-196`). For these two, loss is inferred by the
  RX core from *no frame within the instance timeout* plus the invalid-pulse
  and `failsafe_channel` window logic.

### 2.2 RX core

Entry points in the scheduler (`src/main/fc/fc_core.c:1011-1024`):

- `taskUpdateRxCheck()` → `rxUpdateCheck()` (`src/main/fc/fc_core.c:1011-1017`,
  `src/main/rx/rx.c:522-580`).
- `taskUpdateRxMain()` → `processRx()` → `calculateRxChannelsAndUpdateFailsafe()`
  (`src/main/fc/fc_core.c:1019-1024`, `:625-628`,
  `src/main/rx/rx.c:597`).

`rxUpdateCheck()` per instance:

- If `rxSignalReceived` and `needRxSignalBefore` has passed, clear it
  (`rx.c:545-550`).
- On `RX_FRAME_COMPLETE`, set `rxSignalReceived = !(status & RX_FRAME_FAILSAFE)`,
  extend `needRxSignalBefore` by `rxSignalTimeout`, require data processing,
  and record the update (`rx.c:553-561`).
- A driver may additionally report `RX_FRAME_FAILSAFE` without
  `RX_FRAME_COMPLETE` to drop an already-received link, but may not raise it
  (`rx.c:562-566`).
- `RX_FRAME_PROCESSING_REQUIRED` sets the auxiliary-processing flag
  (`rx.c:568-571`).
- An elapsed `rxNextUpdateAtUs` also demands processing, which is what turns a
  silent CRSF/IBUS link into a failsafe decision (`rx.c:573-578`).

`calculateRxChannelsAndUpdateFailsafe()` then:

- Remaps, scales (`rx_min_usec`/`rx_max_usec`) and clamps each channel to
  `PWM_PULSE_MIN..PWM_PULSE_MAX` before judging validity (`rx.c:704-717`).
- Applies the invalid-pulse hold: an out-of-range pulse is replaced by the last
  good value; if a primary channel's hold has expired (`MAX_INVALID_RX_PULSE_TIME`,
  300 ms, `src/main/rx/rx.h:100`), `rxFlightChannelsValid` becomes false
  (`rx.c:718-732`).
- Rejects the instance when the configured `failsafe_channel` lies inside
  `failsafe_min..failsafe_max`, or when a lower-priority instance is still
  inside the 0.2 s anti-flap window (`rx.c:735-747`).
- Only updates `rcChannels[].data` while the instance is valid and not in
  failsafe; otherwise the last good inputs are retained (`rx.c:734-754`).
- Calls `failsafeOnValidDataReceived()` when **any** instance is valid and not
  failsafe, otherwise `failsafeOnValidDataFailed()` (`rx.c:770-781`). The
  per-instance hook at `:764-768` is commented out.

`failsafeOnValidDataReceived/Failed()` are the core's link-state inputs
(`src/main/flight/failsafe.c:311-325`):

- Failure period = `PERIOD_RXDATA_FAILURE` (200 ms) + `failsafe_delay × 100 ms`.
- Recovery period = `PERIOD_RXDATA_RECOVERY` (200 ms) + `failsafe_recovery_delay × 100 ms`.
- They set `failsafeState.rxLinkState` (`FAILSAFE_RXLINK_UP/DOWN`), exposed by
  `failsafeIsReceivingRxData()` (`failsafe.c:289-292`).
- `failsafeOnRxSuspend/Resume` gate the whole detector while RX processing is
  suspended (for example during CLI) (`failsafe.c:294-309`;
  `src/main/rx/rx.c:511`).

Constants are in `src/main/flight/failsafe.h:22-29` and the RX core's
`PERIOD_RXDATA_*` are the fixed 200 ms terms.

### 2.3 Core state machine

`failsafeUpdateState()` runs from `processRx()` after a 5 s power-on delay
(`FAILSAFE_POWER_ON_DELAY_US = 5 s`, `failsafe.h:22`;
`src/main/fc/fc_core.c:637-643`) and returns immediately while suspended
(`failsafe.c:402-406`).

Phases (`failsafe.h:53-114`): `FAILSAFE_IDLE`, `FAILSAFE_RX_LOSS_DETECTED`,
`FAILSAFE_RX_LOSS_IDLE`, `FAILSAFE_RETURN_TO_HOME`, `FAILSAFE_LANDING`,
`FAILSAFE_LANDED`, `FAILSAFE_RX_LOSS_MONITORING`, `FAILSAFE_RX_LOSS_RECOVERED`.

Inputs and transitions (`failsafe.c:406-640`):

- `receivingRxDataAndNotFailsafeMode = failsafeIsReceivingRxData() && !IS_RC_MODE_ACTIVE(BOXFAILSAFE)`.
  `BOXFAILSAFE` is therefore a **pilot trigger** for the same chain, not only an
  arming flag.
- **IDLE, armed**: tracks the throttle-low period. If
  `failsafe_throttle_low_delay` is non-zero and the throttle has been low for
  that period (or `NAV_MOTOR_STOP_OR_IDLE` is set), it selects `DROP_IT` and
  jumps straight to `LANDED` ("JustDisarm"); otherwise it moves to
  `RX_LOSS_DETECTED` (`failsafe.c:424-459`).
- **IDLE, disarmed**: `FAILSAFE_MODE` is enabled while the RX link is not
  receiving (or `BOXFAILSAFE` is active) and disabled otherwise. This is the
  iNav behaviour that lights the Configurator icon while disarmed
  (`failsafe.c:446-456`).
- **RX_LOSS_DETECTED**: if the link is back, go to `RECOVERED`; otherwise
  select the procedure with `failsafeChooseFailsafeProcedure()` and activate
  the corresponding phase (`failsafe.c:461-495`).
- **Procedure selection** (`failsafe.c:344-374`):
  - WP mission active and `failsafe_mission_delay != 0` → `NONE` for the
    configured delay (or forever when `-1`).
  - manual emergency landing or `LANDING_DETECTED` → `NONE`.
  - non-zero `failsafe_min_distance`, GPS fix/estimated fix, home set, and
    distance below the minimum → `failsafe_min_distance_procedure`.
  - otherwise → `failsafe_procedure`.
- **RX_LOSS_IDLE** (`NONE`): waits for valid data **and** stick motion, then
  `RECOVERED`; it can also restart the procedure if selection changes
  (`failsafe.c:497-524`).
- **RETURN_TO_HOME**: waits for `getStateOfForcedRTH()`; a landed RTH or a
  disarm moves to `LANDED` with a 30 s recovery preset; if RTH was aborted,
  falls back to `LANDING` (`failsafe.c:515-549`).
- **LANDING**: waits for forced emergency landing; landed, off-delay expired,
  or disarmed moves to `LANDED` with a 30 s preset; an aborted emergency
  landing falls back to `DROP_IT` (`failsafe.c:551-584`).
- **LANDED**: sets `ARMING_DISABLED_FAILSAFE_SYSTEM`, `disarm(DISARM_FAILSAFE)`,
  arms the valid-data monitoring period, sets `controlling = false`, and moves
  to `MONITORING` (`failsafe.c:586-593`).
- **MONITORING**: requires continuous valid RX for the preset (3 s for
  JustDisarm/DROP, 30 s for RTH/LAND) **and** `BOXARM` off before clearing the
  arming flag and moving to `RECOVERED` (`failsafe.c:597-612`).
- **RECOVERED**: re-arms the throttle-low timer, clears `active`/`controlling`,
  disables `FAILSAFE_MODE`, and returns to `IDLE` (`failsafe.c:614-625`).

`failsafeActivate()` sets `active`, `controlling`, the phase, the
`FAILSAFE_MODE` flight mode and the landing deadline (`failsafe.c:239-252`).

## 3. iNav 8.0 chain — handling

### 3.1 Control-input behaviour per procedure

`failsafeApplyControlInput()` replays a per-procedure channel policy
(`failsafe.c:263-282`) taken from `failsafeProcedureLogic`
(`failsafe.c:92-146`):

| Procedure | Roll/Pitch/Yaw | Throttle | `forceAngleMode` | `bypassNavigation` |
|---|---|---|---|---|
| `AUTO_LANDING` (LAND) | neutral | hold last good | true | false |
| `DROP_IT` | neutral | neutral (idle/zero) | true | true |
| `RTH` | neutral | hold last good | true | false |
| `NONE` | hold last good | hold last good | false | false |

Only the last good command while not active is tracked
(`failsafeUpdateRcCommandValues()`, `failsafe.c:254-261`); recovery is gated by
`failsafeSticksMoving()` (`failsafe.c:327-341`).

`failsafeRequiresAngleMode()` requires active && controlling && the procedure's
`forceAngleMode` (`failsafe.c:217-222`); `failsafeBypassNavigation()` is the
same shape around `bypassNavigation` (`failsafe.c:184-189`).
`failsafeMayRequireNavigationMode()` is true when either `failsafe_procedure`
or `failsafe_min_distance_procedure` is RTH (`failsafe.c:191-195`).

### 3.2 Navigation ownership

- `activateForcedRTH()` sets `posControl.flags.forcedRTHActivated` and drives
  the NAV FSM (`src/main/navigation/navigation.c:4821-4829`);
  `abortForcedRTH()` clears it and switches NAV to IDLE (`:4831-4839`).
- `activateForcedEmergLanding()` / `abortForcedEmergLanding()` do the same for
  emergency landing (`navigation.c:4861-4873`).
- `getStateOfForcedRTH()` / `getStateOfForcedEmergLanding()` report
  IN_PROGRESS / HAS_LANDED / IDLE and are what the failsafe phases poll
  (`navigation.c:4842-4859`, `:4876-4887`).
- RTH and landing are aborted when the RX link returns **and** the sticks move;
  a `NONE` procedure additionally requires stick motion to leave
  `RX_LOSS_IDLE`.

### 3.3 Disarm and rearm gate

- `LANDED` performs `disarm(DISARM_FAILSAFE)` and raises
  `ARMING_DISABLED_FAILSAFE_SYSTEM` (`failsafe.c:586-593`).
- The flag is cleared only after `MONITORING` sees the required continuous link
  period and `BOXARM` is off (`failsafe.c:597-612`).
- `failsafeReset()` recomputes the two periods, clears timers and the last good
  command, and returns the phase to IDLE (`failsafe.c:152-180`).

### 3.4 Configuration and MSP

`failsafeConfig_t` (`failsafe.h:32-49`) holds the delays, procedure, fixed-wing
attitude, stick threshold, minimum distance, minimum-distance procedure,
mission delay and (conditionally) GPS-fix-estimation delay.

`MSP_FAILSAFE_CONFIG` is a fixed 20-byte frame
(`src/main/fc/fc_msp.c:1070-1084`, write path `:2940-2956`):

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `failsafe_delay` |
| 1 | 1 | `failsafe_off_delay` |
| 2 | 2 | `failsafe_throttle` (battery profile) |
| 4 | 1 | unused (was `failsafe_kill_switch`) |
| 5 | 2 | `failsafe_throttle_low_delay` |
| 7 | 1 | `failsafe_procedure` |
| 8 | 1 | `failsafe_recovery_delay` |
| 9 | 2 | `failsafe_fw_roll_angle` |
| 11 | 2 | `failsafe_fw_pitch_angle` |
| 13 | 2 | `failsafe_fw_yaw_rate` |
| 15 | 2 | `failsafe_stick_motion_threshold` |
| 17 | 2 | `failsafe_min_distance` |
| 19 | 1 | `failsafe_min_distance_procedure` |

`failsafe_throttle` is **not** in `failsafeConfig_t`; it lives in the battery
profile (`currentBatteryProfile->failsafe_throttle`).

Defaults (`src/main/fc/settings.yaml:1008-1073`): `failsafe_delay = 5`,
`failsafe_recovery_delay = 5`, `failsafe_off_delay = 200`,
`failsafe_throttle_low_delay = 0`, `failsafe_procedure = LAND`,
`failsafe_stick_threshold = 50`, FW roll/pitch/yaw `-200/100/-45`,
`failsafe_min_distance = 0`, `failsafe_min_distance_procedure = DROP`,
`failsafe_mission_delay = 0`, `failsafe_gps_fix_estimation_delay = 7`
(`USE_GPS_FIX_ESTIMATION`).

## 4. Current firmware mapping and deviations

The firmware's own source comments name iNav 7.1.0-RC1 as the porting reference. This
memo compares the implemented behaviour against the iNav 8.0 tree, as
instructed; where the two trees agree (the failsafe config layout, the
procedure enum and the SBUS flag) the mapping is unaffected.

### 4.1 Protocol layer

| Aspect | Current tree | iNav 8.0 | Status |
|---|---|---|---|
| SBUS bit 2 | `RX_SBUS_FLAG_FAILSAFE (1u << 2)`; decoded and returned as `RX_FRAME_COMPLETE \| RX_FRAME_FAILSAFE` (`main/rx/rx_sbus.c:34,106,169-173`) | same (`sbus_channels.c:73-85`) | aligned |
| CRSF | no flag; timeout returns `RX_FRAME_FAILSAFE` (`main/rx/rx_crsf.c:101-119`) | no flag; timeout in RX core | aligned in shape |
| IBUS | no driver failsafe flag or timeout; the generic RX timeout owns loss (`main/rx/rx_ibus.c`) | no flag; timeout in RX core | aligned |
| SBUS stale frame | timeout also returns `RX_FRAME_FAILSAFE` (`rx_sbus.c:174-179`) | relies on RX core timeout | equivalent |

### 4.2 RX core

| Aspect | Current tree | iNav 8.0 | Status |
|---|---|---|---|
| `rxUpdateCheck` | `main/rx/rx.c:588-624` mirrors `rx.c:522-580`: `needRxSignalBefore`, `rxSignalTimeoutMs`, COMPLETE/FAILSAFE bookkeeping, processing-required | same | aligned |
| `calculateRxChannelsAndUpdateFailsafe` | channel acquisition plus failsafe judgement inside `calculateChannels()` (`rx.c:626-717`) | dedicated function (`rx.c:597-782`) | equivalent, different name |
| Pulse validity / hold | `applyPulseValidity()` uses `mincheck..maxUs` and `RX_INVALID_PULSE_HOLD_MS = 300`; only the first four channels invalidate (`rx.c:74,480-506`) | `isRxPulseValid()`, `MAX_INVALID_RX_PULSE_TIME = 300`, primary channels only (`rx.c:237-244,718-732`) | aligned |
| `failsafe_channel` window | `windowMatches()` (`rx.c:577-586`), anti-flap 200 ms (`rx.c:67,680-684`) | same semantics (`rx.c:735-747`) | aligned |
| `failsafeOnValidDataReceived/Failed` | **absent**; no `rxLinkState` and no `failsafeIsReceivingRxData()` | present (`failsafe.c:311-325`) | missing |
| Who judges RC loss | `failsafeEvaluate()` reads `rc->valid`, `rc->count` and the age of `rc->lastUpdateMs` (`main/rc/failsafe.c:160-183`) | RX core hooks + `failsafe_delay` | different input path, similar result |

The `failsafeEvaluate()` age gate uses `failsafe_delay` itself
(`main/rc/failsafe.c:134-138,169-173`). iNav adds a fixed 200 ms term on top
(`failsafe.c:156-157`); the current tree deliberately does not, as recorded in
`docs/fc/components/o4-failsafe.md:31-33`.

### 4.3 Core state machine

Current states are only four: `OK`, `LINK_LOST`, `RECOVERING`, `FAILSAFE`
(`main/rc/failsafe.h:88-93`). Transitions are in `failsafeUpdate()`
(`main/rc/failsafe.c:290-359`): `OK→LINK_LOST` on the request,
`LINK_LOST→FAILSAFE` after `failsafe_delay`, `LINK_LOST/FAILSAFE→RECOVERING`
on the first fresh frame, `RECOVERING→OK` after `failsafe_recovery_delay`,
and back to `LINK_LOST` if freshness is lost.

Missing relative to iNav:

- No `BOXFAILSAFE` trigger into the state machine. `BOXFAILSAFE` is only an
  arming blocker and an arming-flag reason (`main/rc/rc_output.c:658-678`,
  `main/fc_main.c:549-551`).
- No JustDisarm (`failsafe_throttle_low_delay` is stored, never consumed).
- No `LANDED`, `MONITORING`, `RECOVERED` phases and therefore no 3 s/30 s
  rearm gate, no `DISARM_FAILSAFE`, no landing detection.
- No stick-motion recovery gate. `failsafeSticksMoving()` exists
  (`main/rc/failsafe.c:271-288`) but is used only to abort a forced emergency
  landing (`main/fc_main.c:847-852`), not to leave the failsafe state.
- No procedure selection: `failsafeGetActiveProcedure()` latches the configured
  value at the confirm transition (`main/rc/failsafe.c:313-318`). There is no
  mission delay, landing-detected bypass, minimum-distance alternate, or GPS
  fix-estimation branch.
- No 5 s power-on delay and no suspend/resume. `failsafeInit()` runs once at
  boot (`main/fc_main.c:1725`) and `failsafeUpdate()` runs from the first
  control tick.
- No `failsafe_off_delay` timer (stored only).

### 4.4 Handling

| Aspect | Current tree | iNav 8.0 |
|---|---|---|
| RTH | confirmed RTH sets `navSetMode(NAV_RTH)` (`fc_main.c:853-866`); `failsafeResolveNavOwner()` gives failsafe RTH precedence over `BOXNAVRTH` (`failsafe.c:245-263`) | `activateForcedRTH()` + NAV FSM |
| LAND | confirmed `AUTO_LANDING` calls `navEmergencyLandingRequest()` (`fc_main.c:840-846`) | `activateForcedEmergLanding()` |
| DROP | not NAV-owned; `controlProcess()` resets the loop and `rcOutputProcess()` writes safe pulses (`control.c:917-919`, `rc_output.c:624-628`) | forced `DROP_IT`, neutral inputs |
| NONE | output layer returns early and holds the last written pulses and arm state (`rc_output.c:601-609`) | holds last good RC command |
| Forced ANGLE | absent; invalid STAB/NAV setpoints fall back to MANUAL (`control.c:904-919`, `rc_output.c:611-620`) | `failsafeRequiresAngleMode()` forces ANGLE |
| `failsafe_fw_*` | already consumed by `navBuildEmergencyOutput()` when the position/altitude estimate is unavailable (`main/nav/nav.c:850-875`); `failsafe_throttle` at `:840` | used by the fixed-wing LAND procedure (`navigation_fixedwing.c:795-807`); the mapping is present and must be retained; only the `failsafe_throttle` owner needs correction |
| Arming flag | `ARMING_DISABLED_FAILSAFE_SYSTEM` set whenever state != OK (`fc_main.c:552-554`) | set at `LANDED`, cleared after `MONITORING` |
| Rearm | safe pulses set `s_rearmRequired`; `BOXARM` must go low then high (`rc_output.c:640-678`) | additionally requires the monitored link period |

### 4.5 Configuration

- `failsafe_min_distance_procedure` is registered with default **0 (LAND)**
  (`main/config/param_defaults.c:139`); iNav defaults to **1 (DROP)**
  (`settings.yaml:1062-1064`).
- `failsafe_gps_fix_estimation_delay` does not exist in
  `main/config/param_defaults.c` (no `gps_fix_estimation` symbol anywhere under
  `main/`). iNav has it at `settings.yaml:1070-1073` under
  `USE_GPS_FIX_ESTIMATION`.
- `docs/fc/components/o4-failsafe.md` is stale on the delay defaults: its table
  says `failsafe_delay = 1` and `failsafe_recovery_delay = 1` (`:60-61`) and
  `failsafe_min_distance_procedure = 1 (DROP)` (`:70`), while
  `param_defaults.c:129-130,139` registers 5, 5 and 0. The same document
  describes 5 as the iNav default and 1 as the project deviation (`:73-78`),
  which is now inverted.
- MSP layout is byte-identical: 20 bytes, `failsafe_throttle` in the battery
  profile (`main/protocol/msp/msp_fc.c:261-262,3288-3375,5335,5374`), with
  range/enum validation before the first write (`:3327-3343`).
- A config write is **not** applied live: `failsafe.c` loads the parameters
  once behind `s_configLoaded` (`main/rc/failsafe.c:124-132`), and neither the
  MSP write path nor any other code calls `failsafeInit()` again.

### 4.6 Dead input

`navFault` is declared `false` in `controlSlot()` and never assigned
(`main/fc_main.c:784`); the only use passes `mode == OUTPUT_MODE_NAV && navFault`
to `failsafeUpdate()` (`:830-831`). NAV faults therefore never trigger a
failsafe in the current tree, although `failsafeRequestActive()` and
`rcOutputLinkValid()` both honour the flag.

### 4.7 Already aligned

- SBUS failsafe flag handling.
- Generic pulse-validity window (885/2115 µs), 300 ms invalid-pulse hold, and
  the `failsafe_channel`/min/max window with a 200 ms anti-flap delay.
- All four failsafe procedures and the complete `failsafeConfig_t` field set.
- 20-byte `MSP_FAILSAFE_CONFIG` read/write layout, including
  `failsafe_throttle` from the battery profile.
- Confirmed RTH/AUTO_LANDING ownership of NAV, with failsafe precedence over a
  simultaneous `BOXNAVRTH`.
- `BOXFAILSAFE` is reported as `ARMING_DISABLED_BOXFAILSAFE` (0x00010000),
  matching the Configurator's `(1 << 16)` mapping.
- Safe pulse output, disarm and the low-then-high rearm requirement.

### 4.8 Extra (current-only) items

The first two classes above are "missing" and "wrong". This table lists the
third class: behavior or structure that exists only in the current tree. The
default disposition is removal or replacement; a current-only item may remain
only when it is behavior-neutral integration plumbing, and a hardware-forced
item must be declared as a deviation with TARGET/schematic/test evidence.

| Current-only item | Where | Why it is extra | Disposition |
|---|---|---|---|
| `failsafeRequest_t` / `failsafeVerdict_t` and the four `FAILSAFE_STATE_*` states | `main/rc/failsafe.h:70-93`, `main/rc/failsafe.c:160-359` | iNav has no request/verdict wrapper and uses `failsafePhase_e` with eight phases; the four-state model is a second state machine | Replace the behavior with the iNav phase machine; keep only a thin derived view if another module needs one |
| `navFault` input | `main/fc_main.c:784,830` | iNav has no generic nav-fault failsafe trigger; the current input is never assigned | Remove; port iNav's GPS-fix-estimation / position-timeout path instead if nav health must affect failsafe |
| `imuUnhealthy` inside the failsafe request | `main/rc/failsafe.h:71-75`, `main/rc/failsafe.c:160-183` | iNav failsafe does not consume IMU health; it is advisory and never triggers | Remove from the failsafe chain; keep IMU health in the control/attitude layer |
| `FAILSAFE_NAV_OWNER_*` / `failsafeResolveNavOwner()` | `main/rc/failsafe.h:155-172`, `main/rc/failsafe.c:245-263` | iNav uses `failsafeBypassNavigation()` and forced RTH/emergency-landing state, not a NAV-owner enum | Replace with iNav's query/forced-state model; keep only a mechanical mapping if it is behavior-identical |
| `rcOutputWriteFailsafe()` safe-pulse policy, `TARGET_PWM_FAILSAFE_US`, `s_rearmRequired` | `main/rc/rc_output.c:434-521,590-678` | iNav applies hold/neutral control input and disarms at LANDED; it has no separate safe-PWM policy | Replace with iNav neutral/hold + LANDED disarm; if the board needs a safe pulse, declare a TARGET deviation |
| `failsafe_throttle` as a standalone parameter | `main/config/param_defaults.c:217`, `main/protocol/msp/msp_fc.c:3302,3357` | iNav keeps `failsafe_throttle` in the battery profile; the current tree has both a standalone parameter and a battery-profile field, and MSP reads the parameter | Make the battery-profile field the single owner (or make the parameter a read-only mirror); do not keep two writable sources |
| `failsafeEvaluate()` split with `rc->valid`/age and `TARGET_RC_FAILSAFE_MS` / `FAILSAFE_CONFIRM_MS` / `FAILSAFE_RECOVERY_MS` | `main/rc/failsafe.c:160-183`, `main/rc/failsafe.h:27-39` | iNav judges link state through `failsafeOnValidDataReceived/Failed` and `rxLinkState` with fixed 200 ms terms plus configured delays; the current input path and fixed macros are a different model | Replace with iNav's hooks/periods; if a project-specific window is retained, declare it as a deviation |
| `failsafeGetState()` four-state exposure to OSD/LED/IBUS | `main/fc_main.c`, `main/osd/osd.c`, `main/led/led_effect.c`, `main/bridge/ibus_telemetry.c` | iNav exposes `failsafePhase()` / `failsafeIsActive()`; the current enum is a second state model | Derive a view from the iNav phase if needed; do not expose a second state machine |
| `failsafeProcedureActive()` / `failsafeNavigationActive()` gating only on `FAILSAFE_STATE_FAILSAFE` | `main/rc/failsafe.c:230-257` | iNav procedure queries are phase-based; the current gate omits LANDED/MONITORING and the RTH/LANDING recovery semantics | Replace with iNav phase-based queries |
| `failsafeInit()` one-shot config snapshot behind `s_configLoaded` | `main/rc/failsafe.c:124-132,195-199` | iNav's PG is live and `failsafeReset()` recomputes periods; the snapshot is a current-only lifecycle | Replace with live PG / `failsafeReset`; no snapshot |

## 5. Configurator visibility — exact surface

The Configurator's status-bar failsafe icon and its arming text come from two
different MSP messages.

### 5.1 The icon

- `js/periodicStatusUpdater.js:51-57` sets the active icon **only** when
  `FC.isModeEnabled('FAILSAFE')`; otherwise it uses the grey icon.
- `js/fc.js:986-988`: `isModeEnabled(name)` → `isModeBitSet(getModeId(name))`.
- `js/fc.js:975-981`: `getModeId` linearly scans `FC.AUX_CONFIG` for the exact
  string `FAILSAFE` and returns its index, or `-1`.
- `js/fc.js:983-985`: `isModeBitSet(i)` reads
  `FC.CONFIG.mode[Math.trunc(i / 32)]` bit `i % 32`.
- `FC.CONFIG.mode` is filled **only** from `MSP_ACTIVEBOXES`
  (`js/msp/MSPHelper.js:117-123`), which `periodicStatusUpdater.js:109`
  requests every status cycle.
- `FC.AUX_CONFIG` is built by `FC.generateAuxConfig()` from `AUX_CONFIG_IDS`
  (the `MSP_BOXIDS` reply) by looking up each id in `FLIGHT_MODES`
  (`js/fc.js:204-215`, `js/msp/MSPHelper.js:429-435`). `FAILSAFE` has
  permanent id 27 in `js/flightModes.js:94-97`.

So the icon is driven by the `MSP_ACTIVEBOXES` bit at the `FAILSAFE` position,
and by nothing else.

### 5.2 iNav's source of that bit

- `packBoxModeFlags()` sets the `BOXFAILSAFE` bit from the **flight mode**:
  `CHECK_ACTIVE_BOX(IS_ENABLED(FLIGHT_MODE(FAILSAFE_MODE)), BOXFAILSAFE);`
  (`src/main/fc/fc_msp_box.c:386,409`).
- `failsafeActivate()` enables that flight mode
  (`src/main/flight/failsafe.c:239-244`); the disarmed-IDLE branch also
  enables it when the RX link is not receiving or `BOXFAILSAFE` is active, and
  disables it otherwise (`failsafe.c:446-456`); `RECOVERED` disables it
  (`failsafe.c:614-625`).
- `MSP_ACTIVEBOXES`, `MSP_STATUS/STATUS_EX` and `MSP2_INAV_STATUS` all call
  `packBoxModeFlags()` (`src/main/fc/fc_msp.c:427-433,435-444,459-465`).

### 5.3 Current firmware

- `writeActiveBoxes()` returns `mspFcSnapshotActiveBoxes()`
  (`main/protocol/msp/msp_fc.c:1010-1014`); the FC build supplies it from
  `rcModesGetActiveBoxMask()` (`main/fc_main.c:534-540`).
- `rcModesGetActiveBoxMask()` packs only the pilot-configurable box activation
  mask (`main/fc/rc_modes.c:320-330`). Its `FAILSAFE` entry is the user box
  `BOXFAILSAFE` (`rc_modes.c:56-74`); by default only `ARM` has an activation
  condition (`rc_modes.c:84-87`).
- The failsafe **service state** (`failsafeGetState()`) is never folded into
  that mask. `MSP_STATUS` (`msp_fc.c:847`) and `MSP2_INAV_STATUS`
  (`msp_fc.c:996`) use the same snapshot; `MSP_STATUS_EX` uses
  `mspFcSnapshotStatusFlags()`, which also returns `rcModesGetActiveBoxMask()`
  (`main/fc_main.c:382-387`). All three therefore publish the pilot box state
  only.
- Separately, `mspFcSnapshotArmingFlags()` sets
  `MSP_FC_ARMING_DISABLED_FAILSAFE_SYSTEM` whenever
  `failsafeGetState() != FAILSAFE_STATE_OK` (`main/fc_main.c:542-558`,
  constant `0x00000080` in `main/protocol/msp/msp_fc.h:192`).
- `MSP2_INAV_STATUS` carries those arming flags at offset 9
  (`msp_fc.c:983-999`), the Configurator parses them into
  `FC.CONFIG.armingFlags` (`js/msp/MSPHelper.js:100`), and `gui.js:229`
  maps `(1 << 7)` to `ARMING_DISABLED_FAILSAFE_SYSTEM`, which
  `GUI.updateStatusBar()` renders (`js/gui.js:258-259`).

### 5.4 Conclusion

- **Arming text: yes.** The link-loss/confirmation state sets
  `ARMING_DISABLED_FAILSAFE_SYSTEM`, so the status bar shows a failsafe
  arming-disable reason.
- **Icon: no.** The icon reads only the `MSP_ACTIVEBOXES` `FAILSAFE` bit, and
  the current firmware publishes only the pilot `BOXFAILSAFE` box there, never
  the service state.
- This is a **state-publication mismatch**, not a Configurator bug. The
  Configurator is doing exactly what iNav tells it to do.
- Live Configurator rendering was not observed in this analysis. That is a
  bench acceptance item (`docs/fc/failsafe-chain-design.md` §10.2), not a
  design unknown; the source path above is complete and self-consistent.

## 6. Disposition policy and port plan (adopted by the target design)

Every difference in section 4 falls into one of three classes:

| Class | Meaning | Action |
|---|---|---|
| Missing | iNav has it; the current tree does not | Port the iNav behavior |
| Wrong | iNav has it; the current tree implements it differently | Correct it to the iNav behavior; do not redesign |
| Extra | The current tree has it; iNav does not | Remove or replace; keep only behavior-neutral integration plumbing, or declare a hardware-forced deviation with evidence |

There is no fourth "equivalent" class. The only non-invented target for the
icon is iNav's actual `FAILSAFE_MODE` flight mode; a project-local
"equivalent" bit or a surface-only mask shim is an Extra and must be declared
as a deviation if retained.

**Port order (extras first, then missing, then wrong):**

1. Remove or replace the Extra items in §4.8; do not build the port on top of
   the four-state model.
2. Port the iNav phase machine and the `failsafeOnValidDataReceived/Failed` +
   `rxLinkState` input path; this also removes the need for
   `failsafeRequest_t`/`failsafeVerdict_t` as behavior.
3. Port `BOXFAILSAFE`, `FAILSAFE_MODE`, `packBoxModeFlags()`, JustDisarm,
   `failsafe_off_delay`, the stick-motion gate, procedure selection,
   `failsafeApplyControlInput`, `failsafeRequiresAngleMode`,
   `failsafeBypassNavigation`, LANDED/MONITORING/rearm.
4. Correct the Wrong items: `failsafe_min_distance_procedure` default,
   `failsafe_delay` fallback, `ARMING_DISABLED_FAILSAFE_SYSTEM` timing,
   `failsafe_throttle` ownership, and the stale `o4-failsafe.md`.
5. Add host tests per ported item and a live Configurator/bench check; the
   icon is a side effect of step 3, not a separate change.

### A. Minimal MSP mask shim (declared deviation, not iNav behavior)

OR the `BOXFAILSAFE` bit into the MSP box mask when
`failsafeGetState() == FAILSAFE_STATE_FAILSAFE`.

- Pros: small; the icon appears without a state-model change.
- Cons: this is a project-local deviation, not iNav behavior. It does not
  reproduce iNav's `FAILSAFE_MODE` lifecycle (including the disarmed no-link
  case) and does not fix the chain. The MSP box surfaces (`MSP_STATUS`,
  `MSP_STATUS_EX`, `MSP2_INAV_STATUS`/`MSP_ACTIVEBOXES`) must be kept
  consistent. If adopted, it must be documented as a deviation, not presented
  as a port.

### B. Port iNav's `FAILSAFE_MODE` (the non-invented direction)

Port the existing iNav symbol and its exact lifecycle, not an "equivalent"
state:

- `FAILSAFE_MODE = (1 << 9)` in `fc/runtime_config.h:99`;
- `failsafeActivate()` enables it (`flight/failsafe.c:239-244`);
- the disarmed `FAILSAFE_IDLE` branch enables/disables it from
  `receivingRxDataAndNotFailsafeMode` (`flight/failsafe.c:446-456`);
- `FAILSAFE_RX_LOSS_RECOVERED` disables it (`flight/failsafe.c:614-625`);
- `packBoxModeFlags()` maps it to `BOXFAILSAFE`
  (`fc/fc_msp_box.c:386,409`).

Implementing this requires the corresponding failsafe phases/lifecycle in the
current tree; where those phases are missing, the phase must be ported first,
not simulated with a display bit.

- Pros: behavior and visibility are both extracted from iNav; the same flag can
  drive OSD, logic conditions and telemetry.
- Cons: touches the failsafe state model and lifecycle; needs host tests for
  the flag and the MSP mask; no shortcut.

### C. Activate the user `BOXFAILSAFE` box on link loss

- Not recommended: it conflates the pilot trigger with the state indication,
  and `BOXFAILSAFE` already has side effects (arming blocker in
  `rc_output.c:658-678`), so the aircraft's arm/mode logic would change as a
  side effect of a display fix.

### D. Configurator-side change

- Not appropriate: the external Configurator is not ours to change and it
  already implements iNav's contract (icon = `BOXFAILSAFE` bit from
  `packBoxModeFlags()`).

**Recommendation adopted by the target design:** B is the only non-invented
direction. A is a declared deviation/stopgap, not a solution. The icon is a
symptom; the larger chain gaps (`BOXFAILSAFE` trigger, JustDisarm,
`LANDED`/`MONITORING`, stick-motion gate, live config reload) are ported as
well. See `docs/fc/failsafe-chain-design.md` §2.2/§11.

**Acceptance for the chosen option (specified in the design §10; implementation
not started):**

- Host test: the active-box mask contains the `FAILSAFE` bit exactly when the
  chosen state predicate is true, for every MSP surface that publishes a box
  mask.
- Live Configurator: the icon lights only in the intended state(s), clears on
  recovery, and the pilot `FAILSAFE` switch still lights it and still blocks
  arming.
- Arming text continues to appear for the same conditions.

## 7. Open questions — resolved

The target design closes all five items below. This section is retained as the
decision record and points to the authoritative sections.

1. **Which states light the icon.** Resolved by iNav's `FAILSAFE_MODE`
   lifecycle: set on activation for all four procedures, set/cleared by the
   disarmed `IDLE` branch, held through `LANDED`/`MONITORING`, cleared at
   `RECOVERED`. No synthetic display bit. See design §4.4.
2. **Mask consistency.** Resolved by one `rcModesPackBoxModeFlags()` packer
   used by `MSP_ACTIVEBOXES`, `MSP_STATUS`, `MSP_STATUS_EX` and
   `MSP2_INAV_STATUS`; the `BOXFAILSAFE` bit comes only from
   `FLIGHT_MODE(FAILSAFE_MODE)`. See design §4.5/§9.2.
3. **Index alignment.** Resolved by preserving the box order and `FAILSAFE`
   permanent id 27; no Configurator change. Live rendering/index verification
   remains a bench acceptance item, not a design unknown. See design
   §4.5/§10.2.
4. **Priority versus the GNSS plan.** Resolved: the GNSS **code** is committed
   (`89cafc5`); the GNSS plan is still **返工中** for bench/Configurator
   acceptance. The failsafe port follows the committed code; the overlapping
   edit regions are a merge-order constraint, not a semantic dependency. See
   design §9.7/§12.2.
5. **Scope of the first change.** Resolved: port the full chain, not an
   icon-only shim. The extras are removed/replaced first, then the phase
   machine, RX hooks, execution and publication. See design §2.2/§11.
6. **Estimated fix.** Resolved as in-scope internal failsafe logic, not a
   GNSS-plan exclusion: producer, state, both insertion points and tests are
   required. See design §9.8/§12.1.

## 8. References

Local firmware:

- `docs/fc/components/o4-failsafe.md:10-78` — current contract and its stale
  default table.
- `main/rc/failsafe.h:32-56` (`failsafeConfig_t`), `:58-64`
  (`failsafeProcedure_e`), `:88-93` (states), `:100-172` (service API).
- `main/rc/failsafe.c:124-183` (config load, delay math, evaluation),
  `:195-263` (init, state, procedure latch, NAV owner), `:271-359`
  (stick motion, state machine).
- `main/rx/rx.c:66-79` (timeouts), `:480-506` (pulse validity),
  `:577-624` (window, `rxUpdateCheck`), `:626-717` (channel processing).
- `main/rx/rx_sbus.c:34,106,161-180`; `main/rx/rx_crsf.c:101-119`;
  `main/rx/rx_ibus.c:65-91`.
- `main/fc_main.c:382-387` (status flags), `:534-559` (MSP snapshots),
  `:778-866` (control slot, procedure handling), `:908` (motor output),
  `:1725` (`failsafeInit`).
- `main/control/control.c:860-948` (failsafe dispatch into the output layer).
- `main/rc/rc_output.c:434-521` (link gate, NAV failsafe, safe pulses),
  `:590-678` (NONE hold, arm/rearm).
- `main/fc/rc_modes.c:56-74` (box table), `:84-87` (default conditions),
  `:320-330` (active-box mask).
- `main/protocol/msp/msp_fc.c:261-262` (20-byte size), `:840-869`
  (`MSP_STATUS`/`MSP_STATUS_EX`), `:968-1014` (`MSP2_INAV_STATUS`,
  `MSP_ACTIVEBOXES`), `:3288-3375` (`MSP_FAILSAFE_CONFIG` read/write),
  `:5335,5374` (battery `failsafe_throttle`).
- `main/protocol/msp/msp_fc.h:191-194` (arming flag bits).
- `main/config/param_defaults.c:125-140` (failsafe parameter defaults),
  `:204-217` (`failsafe_throttle`).

iNav 8.0 (`/home/felix/Downloads/inav/src/main/`):

- `flight/failsafe.h:22-29` (periods, power-on delay), `:32-49`
  (`failsafeConfig_t`), `:66-113` (phases).
- `flight/failsafe.c:92-146` (procedure logic table), `:152-180`
  (`failsafeReset`), `:184-222` (bypass/angle/navigation queries), `:239-282`
  (activate, control input), `:288-341` (link-state hooks, stick motion),
  `:344-374` (procedure selection), `:402-640` (state machine).
- `fc/fc_core.c:625-643` (`processRx`, power-on delay, `failsafeUpdateState`),
  `:1011-1024` (`rxUpdateCheck`, `taskUpdateRxMain`).
- `rx/rx.c:522-580` (`rxUpdateCheck`), `:597-782`
  (`calculateRxChannelsAndUpdateFailsafe`, invalid pulse, aggregate
  `failsafeOnValidDataReceived/Failed`), `rx/rx.h:58-64` (frame status),
  `:100` (`MAX_INVALID_RX_PULSE_TIME`).
- `rx/sbus_channels.c:73-85,119-131`; `rx/crsf.c:218`; `rx/ibus.c:169-196`;
  `rx/sumd.c:123`; `rx/ghst.c:248`; `rx/srxl2.c:180,211,394-419`.
- `fc/fc_msp_box.c:71,326,386-409` (`BOXFAILSAFE`, `packBoxModeFlags`).
- `fc/fc_msp.c:427-465` (box masks in MSP replies), `:1070-1084`
  (`MSP_FAILSAFE_CONFIG` reply), `:2940-2956` (write).
- `fc/settings.yaml:1008-1073` (failsafe defaults and ranges).
- `navigation/navigation.c:4821-4887` (forced RTH/emergency landing and
  state queries).

iNav Configurator 8.0.1 (`/home/felix/Downloads/inav-configurator/js/`):

- `periodicStatusUpdater.js:43-57` (icon conditions), `:109`
  (`MSP_ACTIVEBOXES` poll).
- `fc.js:204-215` (`generateAuxConfig`), `:975-988`
  (`getModeId`/`isModeBitSet`/`isModeEnabled`).
- `msp/MSPHelper.js:76-104` (`MSPV2_INAV_STATUS`, arming flags),
  `:117-123` (`MSP_ACTIVEBOXES` → `FC.CONFIG.mode`), `:429-435`
  (`MSP_BOXIDS` → `AUX_CONFIG_IDS`).
- `flightModes.js:94-97` (`FAILSAFE` permanent id 27).
- `gui.js:222-259` (arming-flag map, `(1 << 7)` =
  `ARMING_DISABLED_FAILSAFE_SYSTEM`, status-bar rendering).
