# Failsafe Chain — Target Design

- Date: 2026-11-13
- Status: **implemented; host/build verified, bench validation in progress**
- Scope: `FC_C6_GY87` (the target instance; the code path is shared with
  `FC_S3_GY87` and is not platform-specific)
- Source of truth: **iNav 8.0.0** at `tools/reference/inav`
- Analysis input: `docs/archive/fc/failsafe-chain-review.md` (the differences memo,
  including §4.8 Extra items and §6 disposition policy)
- Downstream: a separate implementation plan is derived from this document.
  This document is not that plan: it contains no task IDs, no file-by-file
  commits, and no time estimates.

## 1. Header, relationships and working-tree constraints

- The analysis memo records *what differs*. This document records *what the
  target is* and *where the project must bind to it*. It does not repeat the
  whole memo; it cites it where the evidence is already collected.
- The memo's §4.8 table is the authoritative list of current-only (Extra)
  items; §6 is the authoritative disposition policy. Both are adopted unchanged.
- The GNSS code is committed before this design is implemented (`89cafc5`); the
  GNSS plan itself remains **返工中** for its remaining bench/Configurator
  acceptance items. This design does **not** use that plan's scope exclusions to
  shrink failsafe logic. The `USE_GPS_FIX_ESTIMATION` branch is in scope (§9.8,
  §12.1); the remaining GNSS acceptance items are independent. §9.7 lists the
  files where the two efforts can collide and records the sequencing constraint.
- This document changes no code and no configuration.
- Every behavioral statement below is traceable to an iNav 8.0 path. Statements
  that are not in iNav are marked `PROJECT_INTEGRATION` (a mechanical binding
  choice for this tree) or `UNKNOWN` (the source/tree does not establish it).
  There is no "equivalent" difference class and no invented behavior.

### 1.1 Module ownership and document boundary

Failsafe is a consumer of two separate modules; it owns neither their data
source nor their position estimation.

| Module | Owns | Does not own |
|---|---|---|
| GNSS driver | UART/provider selection, NMEA/UBX/MSP/FAKE parsing, measured `gnssFix_t`, communication/timeout, provider capability; HIL is an alternate GNSS source, not a second writer to the real driver buffer | `GPS_FIX`, `GPS_FIX_HOME`, `GPS_ESTIMATED_FIX`, estimated fix, failsafe |
| Navigation | Position/altitude estimation, measured-vs-estimated fix selection, `GPS_FIX`/`GPS_FIX_HOME`/`GPS_ESTIMATED_FIX`, home, nav mode, forced RTH | GNSS protocol parsing, failsafe phase machine |
| Failsafe | RX judgement, eight-phase machine, procedure selection/execution, arming latch, `FAILSAFE_MODE`, publication views | Estimator, GNSS provider, position estimation |
| Shared kernel state | `flightModeFlags`, arming flags, W10 state migration | Module-private logic |

Document ownership:

- GNSS provider documents (`h4-uart-gnss.md`, `n1-nmea-parser.md`,
  `n2-ubx-config.md`, `gps-provider-8.0-alignment-plan.md`) cover measured data
  and transport only.
- Navigation data-provision and estimator requirements belong in
  `docs/fc/components/n3-position.md` §2.1; `n5-nav-fsm.md` consumes the
  selected fix; `n6-altitude-hold.md` consumes altitude.
- This document covers the failsafe side: the consumer contract, phase
  machine, procedures and publication.
- `o4-failsafe.md` is the component pointer to this design, not a second
  source of truth.
- `docs/archive/fc/failsafe-chain-review.md` remains the difference analysis, not the target.


## 2. Problem and goals

### 2.1 Current state

`main/rc/failsafe.c` is a four-state monitor (`OK`, `LINK_LOST`, `RECOVERING`,
`FAILSAFE`, `main/rc/failsafe.h:88-93`). It evaluates RC loss from
`rc->valid` plus the age of `rc->lastUpdateMs` (`failsafe.c:160-183`), and the
same configured `failsafe_delay` is applied twice: once as the age gate and
again as the `LINK_LOST → FAILSAFE` confirmation window
(`failsafe.c:169-173,312-318`). It has no `BOXFAILSAFE` trigger, no JustDisarm,
no `LANDED`/`MONITORING`/`RECOVERED`, no stick-motion recovery, no procedure
selection and no live configuration reload.

The visibility symptoms follow from the state model, not from the Configurator:

- `MSP_ACTIVEBOXES` / `MSP_STATUS` / `MSP_STATUS_EX` / `MSP2_INAV_STATUS`
  publish only the pilot box mask (`main/fc_main.c:382-387,536-540`,
  `main/fc/rc_modes.c:320-330`). iNav publishes
  `FLIGHT_MODE(FAILSAFE_MODE)` as the `BOXFAILSAFE` bit through
  `packBoxModeFlags()` (`fc/fc_msp_box.c:386-409`), and every one of those
  replies calls it (`fc/fc_msp.c:427-433,435-444,459-465`). The Configurator
  icon reads exactly that bit (`js/periodicStatusUpdater.js:51-57`,
  `js/fc.js:975-988`, `js/msp/MSPHelper.js:117-123`).
- `ARMING_DISABLED_FAILSAFE_SYSTEM` is raised whenever the four-state monitor
  is not `OK` (`main/fc_main.c:552-554`), while iNav raises it only at
  `FAILSAFE_LANDED` and clears it in `FAILSAFE_RX_LOSS_MONITORING`
  (`flight/failsafe.c:586-612`). The arming text therefore appears at the
  wrong time.
- `BOXFAILSAFE` is only an arming blocker (`main/rc/rc_output.c:658-678`) and
  never enters the failsafe chain, although iNav treats it as a pilot trigger
  (`flight/failsafe.c:406,446-456`).

### 2.2 Goals

1. Port the iNav 8.0 failsafe chain faithfully: RX-level judgement, the
   eight-phase core state machine, procedure selection, procedure execution,
   disarm/rearm, publication, and the `USE_GPS_FIX_ESTIMATION` branch. No
   internal-logic branch is deferred; hardware, protocol and peripheral support
   may vary by TARGET, but the failsafe logic itself must be complete.
2. Make the Configurator icon and the arming text follow from the ported
   `FAILSAFE_MODE` lifecycle, without any Configurator-side change and without
   a synthetic display bit.
3. Remove or replace every Extra item in the memo §4.8 in the same effort, so
   the port is not built on top of the four-state model.
4. Leave a traceability/acceptance matrix from which an implementation plan can
   be derived mechanically.

### 2.3 Non-goals

- No new failsafe feature beyond iNav 8.0.
- No Configurator change. The external Configurator already implements iNav's
  contract (memo §5.4).
- No protocol change beyond what iNav 8.0 defines. Protocol drivers keep their
  current wire formats; only the status semantics are checked against iNav.
- No hardware change. Hardware-forced deviations require TARGET/schematic/test
  evidence (memo §4.8 default disposition) and are not proposed here.
- No GNSS change (see §1 and §9.7).
- No reduction of internal failsafe logic. Protocol/peripheral/ADC support and
  performance may be TARGET-selected; missing hardware is not a reason to drop
  a failsafe state, branch or recovery path. `USE_GPS_FIX_ESTIMATION` is ported
  (§9.8), not excluded.

## 3. Principles and difference policy

Adopted from the memo §6, with no additional class:

| Class | Meaning | Action |
|---|---|---|
| Missing | iNav has it; this tree does not | Port the iNav behavior |
| Wrong | iNav has it; this tree differs | Correct it to the iNav behavior; do not redesign |
| Extra | This tree has it; iNav does not | Remove or replace; keep only behavior-neutral integration plumbing, or declare a hardware-forced deviation with evidence |

Ordering rule: **extras first**. The four-state model, the request/verdict
wrapper, the NAV-owner enum, the safe-pulse policy and the four-state exposures
are removed or replaced as part of the first change, so the new phase machine
does not sit on top of the old model and no new behavior is layered on it.

Rules for this document:

- Every behavior cites an iNav 8.0 path:line. A behavior without such a
  citation is not specified.
- A project-specific binding (container, file placement, function name,
  type representation) is labeled `PROJECT_INTEGRATION`. The label never
  excuses a behavior change; it only records where the same behavior is
  attached to this tree.
- Where the source is silent, or where this tree cannot express the source
  state, the item is `UNKNOWN` and the required resolution is stated. It is
  never filled in with a plausible design.
- No "equivalent" bit, no surface-only mask, no Configurator-side workaround.
  The icon is a consequence of `FAILSAFE_MODE`, not a target of its own.

## 4. Target architecture

### 4.1 Component responsibilities and data flow

```
protocol driver (SBUS/CRSF/IBUS)                 main/rx/rx_*.c
        | frame status byte
        v
RX core  rxUpdateCheck() / calculateChannels()    main/rx/rx.c
        | failsafeOnValidDataReceived/Failed()
        | rxLinkState (service-owned)
        v
failsafe service  failsafeUpdateState()           main/rc/failsafe.c
        | phase, active, controlling, procedures
        | FAILSAFE_MODE (flight mode), arming latch
        v
core / navigation / control                       main/fc_main.c, main/control,
        | forced RTH / emergency landing          main/nav
        v
output / OSD / MSP / telemetry                    main/rc/rc_output.c,
                                                  main/osd, main/protocol/msp,
                                                  main/bridge, main/led
```

Direction rules:

- Protocol drivers never call the failsafe service. They only return
  `RX_FRAME_*` status (`rx/rx.h:58-64`).
- The RX core (`main/rx/rx.c`) is the only caller of
  `failsafeOnValidDataReceived/Failed()`.
- The failsafe service is driven from the control slot, immediately after the
  RX bridge has processed a frame. It does not read UARTs and does not write
  PWM.
- The output layer, OSD, MSP and telemetry read the service's published state
  (`phase`, `active`, `FAILSAFE_MODE`, procedure queries). They do not keep a
  second failsafe state.

### 4.2 RX layer hooks

Target public hooks (names from `flight/failsafe.h:183-188`):

| Hook | iNav semantics | Project caller |
|---|---|---|
| `failsafeOnValidDataReceived()` | Record the receive time; if now minus the last failure time exceeds `rxDataRecoveryPeriod`, set `rxLinkState = FAILSAFE_RXLINK_UP` (`failsafe.c:311-317`) | `calculateChannels()` when at least one instance is `rxFlightChannelsValid && rxSignalReceived` (`rx/rx.c:770-781`) |
| `failsafeOnValidDataFailed()` | Record the failure time; if now minus the last receive time exceeds `rxDataFailurePeriod`, set `rxLinkState = FAILSAFE_RXLINK_DOWN` (`failsafe.c:319-325`) | `calculateChannels()` otherwise |
| `failsafeOnRxSuspend()` / `failsafeOnRxResume()` | Gate the detector while RX processing is suspended; resume restarts the link-up state (`failsafe.c:294-309`) | `MSP_EEPROM_WRITE` (`main/protocol/msp/msp_fc.c:1668-1681`), `MSP_RESET_CONF` (`msp_fc.c:4139`), and the CLI save path (`main/cli/console.c:3914`) — `PROJECT_INTEGRATION` (§9.6) |
| `failsafeIsReceivingRxData()` | `rxLinkState == FAILSAFE_RXLINK_UP` (`failsafe.c:289-292`) | OSD, arming-latch input, RX-core diagnostics; replaces the `rc->valid`/age judgment outside the RX core |

`rxLinkState` is service state, not RX state. The RX core must not keep a
second link boolean; `rxSignalReceived` and `rxFlightChannelsValid` remain
per-instance driver bookkeeping (`rx/rx.c:515-578,718-754`).

### 4.3 Failsafe service

The service owns, in one place:

- the phase machine (`failsafePhase_e`, eight phases);
- `active`, `controlling`, `monitoring`, `suspended`;
- the two derived periods and all timers;
- `activeProcedure`, `lastGoodRcCommand[4]`;
- `FAILSAFE_MODE` set/clear;
- the `ARMING_DISABLED_FAILSAFE_SYSTEM` latch lifecycle;
- the procedure queries (`failsafeRequiresAngleMode`,
  `failsafeBypassNavigation`, `failsafeMayRequireNavigationMode`,
  `failsafeShouldApplyControlInput`).

It does not own the RC frame, the PWM values or the navigation FSM.

Public API (adapted from `flight/failsafe.h:170-188`; see §5.3 for the
signature adaptations):

```
void failsafeInit(void);
void failsafeReset(void);
void failsafeStartMonitoring(void);
void failsafeUpdateState(void);
failsafePhase_e failsafePhase(void);
bool failsafeIsMonitoring(void);
bool failsafeIsActive(void);
bool failsafeIsReceivingRxData(void);
void failsafeOnRxSuspend(void);
void failsafeOnRxResume(void);
bool failsafeMayRequireNavigationMode(void);
void failsafeApplyControlInput(failsafeRcCommand_t *out);
bool failsafeRequiresAngleMode(void);
bool failsafeShouldApplyControlInput(void);
bool failsafeBypassNavigation(void);
void failsafeUpdateRcCommandValues(const rcChannels_t *rc);
void failsafeOnValidDataReceived(void);
void failsafeOnValidDataFailed(void);
```

### 4.4 Flight-mode substrate (`FAILSAFE_MODE`)

This tree has `stateFlags` (`main/fc/runtime_config.h:23-33`) but **no**
`flightModeFlags` word. `FAILSAFE_MODE` must not be added to `stateFlags`:
iNav keeps the two words separate (`fc/runtime_config.h:88-115`), and a
`stateFlags` bit would collide with the iNav state-bit numbering.

The existing `AUTO_TUNE = (1 << 10)` in `stateFlags` is a concrete collision:
iNav puts `AUTO_TUNE` in `flightModeFlags` bit 10 (`fc/runtime_config.h:100`),
while `GPS_ESTIMATED_FIX` occupies `stateFlags` bit 10
(`fc/runtime_config.h:128-130`). This design therefore includes the migration
(W10): move `AUTO_TUNE` to `flightModeFlags`, replace every
`STATE(AUTO_TUNE)` with `FLIGHT_MODE(AUTO_TUNE)`, and remove the state bit.

Target: port the iNav flight-mode substrate subset into
`main/fc/runtime_config.h/.c`:

- `flightModeFlags_e` with iNav's exact values for the ported bits:
  `FAILSAFE_MODE = (1 << 9)` and `AUTO_TUNE = (1 << 10)`
  (`fc/runtime_config.h:99-100`);
- `extern uint32_t flightModeFlags;` (`fc/runtime_config.h:111`);
- `ENABLE_FLIGHT_MODE(mask)`, `DISABLE_FLIGHT_MODE(mask)`,
  `FLIGHT_MODE(mask)` (`fc/runtime_config.h:113-115`).

`FAILSAFE_MODE` is owned by the failsafe service; `AUTO_TUNE` remains owned by
`pid_autotune.c` (already produced). The other iNav flight-mode bits are **not**
declared until their iNav producers are ported; declaring unproduced bits would
be invented state. This subset is `PROJECT_INTEGRATION`: declaration order and
file placement only; behavior and bit positions are iNav's.

Set/clear points (exhaustive, from the source):

| Point | Action | Source |
|---|---|---|
| `failsafeActivate(newPhase)` (all four procedures, including `NONE`) | `ENABLE_FLIGHT_MODE(FAILSAFE_MODE)` | `flight/failsafe.c:239-244` |
| Disarmed `FAILSAFE_IDLE` branch, `!receivingRxDataAndNotFailsafeMode` | `ENABLE_FLIGHT_MODE(FAILSAFE_MODE)` | `flight/failsafe.c:446-451` |
| Disarmed `FAILSAFE_IDLE` branch, `receivingRxDataAndNotFailsafeMode` | `DISABLE_FLIGHT_MODE(FAILSAFE_MODE)` | `flight/failsafe.c:452-454` |
| `FAILSAFE_RX_LOSS_RECOVERED` | `DISABLE_FLIGHT_MODE(FAILSAFE_MODE)` | `flight/failsafe.c:614-625` |

Consequences that the design accepts because they are the source behavior:

- `FAILSAFE_MODE` is on for the whole active chain: from
  `RX_LOSS_DETECTED`/JustDisarm through `LANDED`/`MONITORING` until
  `RECOVERED`. The OSD therefore shows `!FS!` for `NONE` too.
- While disarmed, an absent RX link or an active pilot `BOXFAILSAFE` lights
  the icon before any procedure runs. This is the iNav case the memo §5.2
  described; it is not a coincidental side effect.
- Before `failsafeStartMonitoring()` (first 5 s), `failsafeUpdateState()`
  returns, so no branch sets the mode — exactly as iNav
  (`fc/fc_core.c:637-643`, `flight/failsafe.c:402-406`).

### 4.5 MSP publication

Target: one box-mode packer, used by every surface. `PROJECT_INTEGRATION`:
the project-side name is `rcModesPackBoxModeFlags()` in
`main/fc/rc_modes.c`; the behavior is `packBoxModeFlags()`
(`fc/fc_msp_box.c:386-409`), reduced to this tree's box set.

Rules:

- For every box except `BOXFAILSAFE`, the bit is the current pilot-condition
  result (`rcModesGetActiveBoxMask()`, `main/fc/rc_modes.c:320-330`). The
  design does not change the computation of the other bits.
- The `BOXFAILSAFE` position is set **only** from
  `FLIGHT_MODE(FAILSAFE_MODE)`:
  `CHECK_ACTIVE_BOX(IS_ENABLED(FLIGHT_MODE(FAILSAFE_MODE)), BOXFAILSAFE)`
  (`fc/fc_msp_box.c:409`). The pilot condition must not be ORed in as well.
- `mspFcSnapshotStatusFlags()` (`main/fc_main.c:382-387`) and
  `mspFcSnapshotActiveBoxes()` (`main/fc_main.c:536-540`) both return the
  packer result, so `MSP_STATUS` (`msp_fc.c:840-850`), `MSP_STATUS_EX`
  (`msp_fc.c:856-869`), `MSP2_INAV_STATUS` (`msp_fc.c:983-999`) and
  `MSP_ACTIVEBOXES` (`msp_fc.c:1010-1014`) cannot diverge.
- The box order and the `FAILSAFE` permanent id 27 do not change
  (`main/fc/rc_modes.c:56-74`; Configurator `js/flightModes.js:94-97`). No
  Configurator change is needed or allowed.

Observation, explicitly out of scope: iNav sets the `BOXARM` bit from
`ARMING_FLAG(ARMED)` (`fc/fc_msp_box.c:407`), while this tree's mask derives
`BOXARM` from the pilot switch condition. The design preserves the current
computation for all non-`BOXFAILSAFE` bits to avoid an unrelated behavior
change. Aligning the `BOXARM` bit source is a separate parity item
(`PROJECT_INTEGRATION`, out of this design's scope; not part of the guarantee).

Separately, `MSP_STATUS_EX` offset 13 should carry `armingFlags`
(`fc/fc_msp.c:435-444`); the project currently writes a single ARM bit derived
from the box mask (`main/protocol/msp/msp_fc.c:867`). That is a pre-existing
MSP surface gap; this design only guarantees that the box-mode bytes are
consistent.

### 4.6 OSD

- Flight mode: `!FS!` when `FLIGHT_MODE(FAILSAFE_MODE)` (`io/osd.c:2385`),
  checked before the manual/RTH/WP branches. This replaces
  `failsafeGetState() == FAILSAFE_STATE_FAILSAFE`
  (`main/osd/osd.c:145-148`).
- System message: phase-driven, not four-state-driven. Target mapping is in
  §6.12. The project-only branch
  `!osdArmed() && (box mask & BOXFAILSAFE) → "FAILSAFE MODE ENABLED"`
  (`main/osd/osd.c:446-448`) is removed. The string exists in iNav
  (`io/osd.h:77`) but only as the arming-disabled reason for
  `ARMING_DISABLED_BOXFAILSAFE` (`io/osd.c:847`), not as a failsafe-phase
  system message; this tree's branch duplicates it in the wrong channel.

## 5. Data model and interfaces

### 5.1 Types (ported with iNav's names, order and units)

`failsafeConfig_t` (`flight/failsafe.h:32-50`) — the existing project struct
already matches iNav's field order (`main/rc/failsafe.h:43-56`). Target
additions:

- `int16_t failsafe_gps_fix_estimation_delay;` is added under
  `USE_GPS_FIX_ESTIMATION` (`flight/failsafe.h:47-49`), default `7`, range
  `-1..600` (`fc/settings.yaml:1070-1075`). It is a settings-only field: the
  fixed 20-byte `MSP_FAILSAFE_CONFIG` layout does not grow (`fc/fc_msp.c:1070-1084`).
  The producer and the branch are part of this design (§9.8).

`failsafeState_t` (`flight/failsafe.h:141-168`):

```
int16_t events;
bool monitoring;
bool suspended;
bool active;
bool controlling;
uint32_t rxDataFailurePeriod;        /* PROJECT_INTEGRATION: platformMillis */
uint32_t rxDataRecoveryPeriod;
uint32_t validRxDataReceivedAt;
uint32_t validRxDataFailedAt;
uint32_t throttleLowPeriod;
uint32_t landingShouldBeFinishedAt;
uint32_t receivingRxDataPeriod;
uint32_t receivingRxDataPeriodPreset;
uint32_t wpModeDelayedFailsafeStart;
#ifdef USE_GPS_FIX_ESTIMATION
uint32_t wpModeGPSFixEstimationDelayedFailsafeStart;
#endif
failsafeProcedure_e activeProcedure;
failsafePhase_e phase;
failsafeRxLinkState_e rxLinkState;
int16_t lastGoodRcCommand[4];
```

`PROJECT_INTEGRATION`: iNav's `timeMs_t` becomes `uint32_t` and all time
sources become `platformMillis()` (`hw/platform.h:49`). All comparisons use the
project's wrap-safe elapsed form (signed delta, non-positive → 0) so the
behavior matches iNav's monotonic `millis()` comparisons without depending on
49.7-day monotonicity.

`failsafePhase_e` (`flight/failsafe.h:53-114`): eight values, exact names and
order: `FAILSAFE_IDLE`, `FAILSAFE_RX_LOSS_DETECTED`, `FAILSAFE_RX_LOSS_IDLE`,
`FAILSAFE_RETURN_TO_HOME`, `FAILSAFE_LANDING`, `FAILSAFE_LANDED`,
`FAILSAFE_RX_LOSS_MONITORING`, `FAILSAFE_RX_LOSS_RECOVERED`.

`failsafeProcedure_e` (`flight/failsafe.h:121-126`): four values, exact order
(`AUTO_LANDING = 0`, `DROP_IT`, `RTH`, `NONE`). The project enum already
matches (`main/rc/failsafe.h:59-64`).

`failsafeRxLinkState_e` (`flight/failsafe.h:116-119`): `FAILSAFE_RXLINK_DOWN =
0`, `FAILSAFE_RXLINK_UP`.

`failsafeProcedureLogic_t` (`flight/failsafe.c:97-101`): `bypassNavigation`,
`forceAngleMode`, `channelBehavior[4]`, and the four-entry table
(`flight/failsafe.c:103-146`).

`failsafeChannelBehavior_e` (`flight/failsafe.c:92-95`): `HOLD`, `NEUTRAL`.
This is file-local in iNav; keep it file-local.

`rthState_e` / `emergLandState_e` (`flight/failsafe.h:128-139`) are consumed by
the phase machine but belong to navigation in this tree; see §9.3. They are not
declared in the failsafe module.

### 5.2 Constants

| Constant | Value | Source |
|---|---|---|
| `FAILSAFE_POWER_ON_DELAY_US` | 5 s | `flight/failsafe.h:22` |
| `PERIOD_RXDATA_FAILURE` | 200 ms | `flight/failsafe.h:27` |
| `PERIOD_RXDATA_RECOVERY` | 200 ms | `flight/failsafe.h:28` |
| `MILLIS_PER_TENTH_SECOND` | 100 | `flight/failsafe.h:23` |
| `PERIOD_OF_3_SECONDS` | 3000 ms | `flight/failsafe.h:25` |
| `PERIOD_OF_30_SECONDS` | 30000 ms | `flight/failsafe.h:26` |
| `MAX_INVALID_RX_PULSE_TIME` | 300 ms | `rx/rx.h:100` |

`TARGET_RC_FAILSAFE_MS`, `FAILSAFE_CONFIRM_MS`, `FAILSAFE_RECOVERY_MS`,
`FAILSAFE_IMU_TIMEOUT_MS` are project-only and are removed (§8).

Two existing consumers of `TARGET_RC_FAILSAFE_MS` are not failsafe decisions
and must be re-bound, not deleted blindly:

- `mspFcSnapshotRawRc()` returns 0 when the frame is stale
  (`main/fc_main.c:338-350`); iNav's `MSP_RC` writes `rxGetChannelValue()` with
  no freshness gate (`fc/fc_msp.c:621-625`). Target: report the retained
  channel values.
- `fcTelemetryLinkUp()` (`main/fc_main.c:945-949`); iNav's telemetry gate is
  `rxIsReceivingSignal()` (`telemetry/mavlink.c:448`). Target:
  `failsafeIsReceivingRxData()`.

Both are `PROJECT_INTEGRATION` mappings of the same link state; neither keeps a
private timeout.

### 5.3 Adaptation table

| iNav call / type | Project target | Label |
|---|---|---|
| `millis()`, `timeMs_t` | `platformMillis()`, `uint32_t` | `PROJECT_INTEGRATION` |
| `rcCommand[ROLL..THROTTLE]` (int16; RPY `-500..+500`, throttle `1000..2000`; `fc/rc_controls.c:76`) | `failsafeRcCommand_t { int16_t roll, pitch, yaw; uint16_t throttleUs; }`, same units; computed once per control tick by `controlComputeRcCommand()` and stored/applied by the service (§9.4) | `PROJECT_INTEGRATION` |
| `failsafeApplyControlInput(void)` writes the global | `failsafeApplyControlInput(failsafeRcCommand_t *out)` | `PROJECT_INTEGRATION` |
| `failsafeUpdateRcCommandValues(void)` reads the global | `failsafeUpdateRcCommandValues(const failsafeRcCommand_t *cmd)`; the control slot's `controlComputeRcCommand()` is the single capture point (§9.4) | `PROJECT_INTEGRATION` |
| `rxGetChannelValue(axis)` | `rxGetChannelValue()` (`main/rx/rx.c:952-967`) | same name, same role |
| `throttleStickIsLow()` | `rxGetChannelValue(THROTTLE) < rxConfigMincheck()`; the exact predicate already exists at `main/fc/rc_modes.c:551-564` and must be shared, not duplicated | `PROJECT_INTEGRATION` |
| `IS_RC_MODE_ACTIVE(BOXFAILSAFE/BOXARM)` | existing `main/fc/rc_modes.h:139` | same |
| `ARMING_FLAG(ARMED)` | `rcOutputIsArmed()` (`main/rc/rc_output.h:46`) | same role |
| `getThrottleIdleValue()` (`flight/mixer.c:110-116`) | `rcOutputThrottleIdleUs()`: `min_command + ((pwm_max_us - min_command)/100) * batteryProfiles[active].motor.throttleIdle`, clamped; `rcOutputMotorZeroUs()` remains motor stop (§9.4) | `PROJECT_INTEGRATION` |
| `disarm(DISARM_FAILSAFE)` (`flight/failsafe.c:588`) | `rcOutputForceDisarm()` — new public output-layer entry that clears the arm state through the existing ARM state machine | `PROJECT_INTEGRATION` |
| `ENABLE/DISABLE_ARMING_FLAG(ARMING_DISABLED_FAILSAFE_SYSTEM)` | one service-owned latch with the same lifecycle, exposed as `failsafeArmingDisabledBySystem()`; consumed by the MSP arming snapshot and the output arm gate | `PROJECT_INTEGRATION` |
| `activateForcedRTH()` / `abortForcedRTH()` / `getStateOfForcedRTH()` | navigation forced-RTH entry points, `s_forcedRth`, and the `RTH_IDLE/IN_PROGRESS/HAS_LANDED` query (§9.3) | `PROJECT_INTEGRATION` |
| `activateForcedEmergLanding()` / `abortForcedEmergLanding()` / `getStateOfForcedEmergLanding()` | existing `navEmergencyLandingRequest/Abort/Active/GetState` (`main/nav/nav.h:159-162`) | same role, except the manual/forced distinction (§9.3) |
| `STATE(NAV_MOTOR_STOP_OR_IDLE)` | derived from `navAutolandThrottleIdleLatched()` (`main/nav/nav.h:145-149`); the tree has no separate motor-stop box, so the autoland idle latch is the single producer (§9.3) | `PROJECT_INTEGRATION` |
| `STATE(LANDING_DETECTED)` | add `LANDING_DETECTED = (1 << 26)` to `stateFlags_t` (`fc/runtime_config.h:146`) and set it from the single `fcUpdateLandingDetector()` result (`main/fc_main.c:1046-1078`); navigation may read the state instead of receiving a copy | `PROJECT_INTEGRATION` |
| `STATE(GPS_FIX)` / `STATE(GPS_FIX_HOME)` | add `GPS_FIX = (1 << 1)` / `GPS_FIX_HOME = (1 << 0)`; producers are the published 3D fix and `positionGetOrigin()` (`main/nav/position.h:88-99`) | `PROJECT_INTEGRATION` |
| `ARMING_FLAG(WAS_EVER_ARMED)` | add `WAS_EVER_ARMED = (1 << 3)` to the arming flags; latch on the first `ARMED`, clear only on explicit reset, not on disarm | `PROJECT_INTEGRATION` (§6.13, §9.8) |
| `STATE(GPS_ESTIMATED_FIX)` | add `GPS_ESTIMATED_FIX = (1 << 10)`; producer is the estimator in §9.8, set only when the estimate is published | `PROJECT_INTEGRATION` (§9.8) |
| `calculateDistanceToDestination(&posControl.rthState.originalHomePosition)` | `positionDistanceSqCm()` (`main/nav/position.h:110-115`) compared against `failsafe_min_distance²`, with saturation handled | `PROJECT_INTEGRATION` |
| `FLIGHT_MODE(NAV_WP_MODE)` / `isWaypointMissionRTHActive()` | `navGetMode() == NAV_WP`; mission-RTH has no project state, so the second disjunct is unreachable today. Declared scope boundary (§9.3 item 4) | `PROJECT_INTEGRATION` |

## 6. Behavior design

### 6.1 Protocol judgement

The RX core's decision input is the status byte (`rx/rx.h:58-64`):

| Protocol | Failsafe indication | Frame status returned | Project support |
|---|---|---|---|
| SBUS | flags bit 2 `SBUS_FLAG_FAILSAFE_ACTIVE` | `RX_FRAME_COMPLETE \| RX_FRAME_FAILSAFE`; bit 3 signal loss is `COMPLETE \| DROPPED`, not failsafe (`rx/sbus_channels.c:73-85`; second decoder `:119-131`) | failsafe bit implemented (`main/rx/rx_sbus.c:34,106`); the signal-loss `DROPPED` status is not returned yet (`rx_sbus.c:167-173`) — target is `COMPLETE \| DROPPED`, see W9 |
| SUMD | status byte `SUMD_FRAME_STATE_FAILSAFE` | `RX_FRAME_COMPLETE \| RX_FRAME_FAILSAFE` (`rx/sumd.c:123`) | not linked; reference only |
| GHST | `ghstDetectFailsafe()` | adds `RX_FRAME_FAILSAFE` to the frame result (`rx/ghst.c:248`) | not linked; reference only |
| SRXL2 | `FailsafeChannelData`, empty channel mask, and frame timeouts | sets `RX_FRAME_FAILSAFE` (`rx/srxl2.c:180,211,394-419`) | not linked; reference only |
| CRSF | none | `RX_FRAME_COMPLETE` only on a valid RC frame (`rx/crsf.c:218`) | implemented, same shape (`main/rx/rx_crsf.c:101-119`) |
| IBUS | none | `RX_FRAME_COMPLETE` only after a checksum-valid frame (`rx/ibus.c:169-196`) | implemented, same shape (`main/rx/rx_ibus.c:65-91`) |

For CRSF/IBUS (and any future protocol without an explicit bit), loss is
inferred by the RX core: no `RX_FRAME_COMPLETE` within the instance timeout,
plus invalid-pulse expiry and the `failsafe_channel` window. A driver may
report `RX_FRAME_FAILSAFE` without `RX_FRAME_COMPLETE` to drop an
already-received link, but may not raise it (comment at `rx/rx.c:562-566`).
The project's SBUS/CRSF timeout returns `RX_FRAME_FAILSAFE` without
`COMPLETE` (`main/rx/rx_sbus.c:174-179`, `rx_crsf.c:113-118`), which is
exactly that permitted "drop" shape; keep it. IBUS has no driver-level
timeout: the generic `rxSignalTimeoutMs` (100 ms) in `rxUpdateCheck()` owns
the loss, so `rx_ibus.c` never returns `RX_FRAME_FAILSAFE`.

### 6.2 RX core aggregation

Target sequence in `calculateChannels()`:

1. Per instance, process only when `rxDataProcessingRequired`; set
   `rxFlightChannelsValid = true` at the start (`rx/rx.c:702`).
2. Read, remap, scale to `PWM_PULSE_MIN..PWM_PULSE_MAX`, clamp
   (`rx/rx.c:704-717`).
3. Invalid-pulse hold: an out-of-range pulse is replaced by the last good
   value; if a primary channel's hold has expired
   (`MAX_INVALID_RX_PULSE_TIME`, 300 ms), `rxFlightChannelsValid = false`
   (`rx/rx.c:718-732`). Already aligned
   (`main/rx/rx.c:480-506`); keep.
4. `failsafe_channel` window: reject the instance when the configured channel
   lies inside `failsafe_min..failsafe_max`, and apply the 0.2 s anti-flap
   window for a lower-priority instance (`rx/rx.c:735-747`; project
   `rx.c:577-586,680-684`). Keep.
5. Publish the last good inputs only while
   `rxFlightChannelsValid && rxSignalReceived`; otherwise the last good
   `rcChannels[].data` is retained (`rx/rx.c:750-761`).
6. After **all** instances have been considered, compute
   `system_not_failsafe` as the OR of `rxFlightChannelsValid &&
   rxSignalReceived` (`rx/rx.c:770-781`) and call
   `failsafeOnValidDataReceived()` or `failsafeOnValidDataFailed()` once.

Periods (service side, `flight/failsafe.c:156-158,311-325`):

- `rxDataFailurePeriod = 200 ms + failsafe_delay × 100 ms`
- `rxDataRecoveryPeriod = 200 ms + failsafe_recovery_delay × 100 ms`

These are the **only** delay applications. The project's second application
(age gate plus confirmation) is removed (W3, §8).

`PROJECT_INTEGRATION` notes:

- The project's publication currently re-reads stale raw data when an instance
  is invalid (`publishInstance(..., false, ...)`, `main/rx/rx.c:538-551`).
  Target: an invalid instance must not overwrite the last good published
  values; the retained values are what iNav's `rcChannels[].data` provides.
  `rcChannels_t.valid` may remain as "a receiver instance was valid this
  aggregation", but it is no longer a failsafe trigger.
- The HIL shortcut (`main/rx/rx.c:635-638`) returns before the aggregation.
  HIL injects a valid RC frame, so it must call
  `failsafeOnValidDataReceived()` (test-only path; `PROJECT_INTEGRATION`).

### 6.3 Core phase machine

Entry: `failsafeUpdateState()` returns immediately when
`!failsafeIsMonitoring() || failsafeIsSuspended()` (`flight/failsafe.c:402-406`).
It runs on a 1 ms-scale monotonic clock; in this tree it is called from the
`control` slot after the RX bridge (`main/fc_main.c`), at the configured
`looptime` (default 200 Hz).

Local definitions (`flight/failsafe.c:407-412`):

- `receivingRxDataAndNotFailsafeMode =
  failsafeIsReceivingRxData() && !IS_RC_MODE_ACTIVE(BOXFAILSAFE)`
- `armed = rcOutputIsArmed()`
- `sticksAreMoving = failsafeCheckStickMotion()`

The loop reprocesses the state after a transition (`do { … } while
(reprocessState)`, `flight/failsafe.c:415-416,630-632`).

| Phase | Condition | Action | Exit |
|---|---|---|---|
| `FAILSAFE_IDLE` (armed) | throttle not low | `throttleLowPeriod = now + failsafe_throttle_low_delay × 100` | stay |
| `FAILSAFE_IDLE` (armed) | `!receivingRxDataAndNotFailsafeMode` and (`failsafe_throttle_low_delay != 0 && now > throttleLowPeriod`) or `STATE(NAV_MOTOR_STOP_OR_IDLE)` | `setActiveProcedure(DROP_IT)`; `activate(LANDED)`; `receivingRxDataPeriodPreset = 3 s` (JustDisarm) | `LANDED`, reprocess (`failsafe.c:424-459`) |
| `FAILSAFE_IDLE` (armed) | `!receivingRxDataAndNotFailsafeMode` otherwise | `phase = RX_LOSS_DETECTED`; `wpModeDelayedFailsafeStart = 0` | `RX_LOSS_DETECTED`, reprocess |
| `FAILSAFE_IDLE` (disarmed) | `!receivingRxDataAndNotFailsafeMode` | `ENABLE_FLIGHT_MODE(FAILSAFE_MODE)` | stay |
| `FAILSAFE_IDLE` (disarmed) | otherwise | `DISABLE_FLIGHT_MODE(FAILSAFE_MODE)`; `throttleLowPeriod = 0` | stay (`failsafe.c:446-456`) |
| `FAILSAFE_RX_LOSS_DETECTED` | receiving | `phase = RECOVERED` | `RECOVERED`, reprocess |
| `FAILSAFE_RX_LOSS_DETECTED` | not receiving | `activeProcedure = chooseProcedure()`; then per procedure (below) | procedure phase, reprocess (`failsafe.c:461-495`) |
| `FAILSAFE_RX_LOSS_IDLE` | receiving and sticks moving | `phase = RECOVERED` | `RECOVERED`, reprocess |
| `FAILSAFE_RX_LOSS_IDLE` | `chooseProcedure() != NONE` | `phase = RX_LOSS_DETECTED` | `RX_LOSS_DETECTED`, reprocess (`failsafe.c:497-524`) |
| `FAILSAFE_RETURN_TO_HOME` | receiving and sticks moving | `abortForcedRTH()`; `phase = RECOVERED` | `RECOVERED`, reprocess |
| `FAILSAFE_RETURN_TO_HOME` | not receiving | `getStateOfForcedRTH()`: `IN_PROGRESS` → stay; `HAS_LANDED` → landed; `IDLE` → `abortForcedRTH()`, `setActiveProcedure(AUTO_LANDING)`, `activate(LANDING)` | `LANDED` when landed or `!armed` with preset 30 s; `LANDING` on the IDLE fallback (`failsafe.c:515-549`) |
| `FAILSAFE_LANDING` | receiving and sticks moving | `abortForcedEmergLanding()`; `phase = RECOVERED` | `RECOVERED`, reprocess |
| `FAILSAFE_LANDING` | not receiving | `getStateOfForcedEmergLanding()`: `IN_PROGRESS` → stay; `HAS_LANDED` → landed; `IDLE` → `abortForcedEmergLanding()`, `setActiveProcedure(DROP_IT)`, `activate(LANDED)` | `LANDED` when landed, `failsafeShouldHaveCausedLandingByNow()`, or `!armed`; preset 30 s (`failsafe.c:551-584`) |
| `FAILSAFE_LANDED` | entry | set `ARMING_DISABLED_FAILSAFE_SYSTEM`; `disarm(DISARM_FAILSAFE)`; `receivingRxDataPeriod = now + preset`; `controlling = false` | `MONITORING`, reprocess (`failsafe.c:586-593`) |
| `FAILSAFE_RX_LOSS_MONITORING` | receiving, `now > receivingRxDataPeriod`, `!IS_RC_MODE_ACTIVE(BOXARM)` | clear the arming latch | `RECOVERED`, reprocess |
| `FAILSAFE_RX_LOSS_MONITORING` | not receiving | `receivingRxDataPeriod = now + preset` | stay (`failsafe.c:595-612`) |
| `FAILSAFE_RX_LOSS_RECOVERED` | entry | `throttleLowPeriod = now + low_delay × 100`; `active = false`; `controlling = false`; `DISABLE_FLIGHT_MODE(FAILSAFE_MODE)` | `IDLE`, reprocess (`failsafe.c:614-625`) |

`failsafeActivate(newPhase)` (`flight/failsafe.c:239-252`):

```
active = true;
controlling = true;
phase = newPhase;
ENABLE_FLIGHT_MODE(FAILSAFE_MODE);
landingShouldBeFinishedAt = now + failsafe_off_delay × 100;
events++;
```

`failsafeShouldHaveCausedLandingByNow()` is
`failsafe_off_delay != 0 && now > landingShouldBeFinishedAt`
(`flight/failsafe.c:229-232`); with wrap-safe time the comparison is
`elapsed(now, landingShouldBeFinishedAt) > 0`.

`failsafe_off_delay == 0` means "no timeout" and must never satisfy the
predicate.

Conditional and platform elements, stated explicitly:

- Under `USE_GPS_FIX_ESTIMATION`, the armed `FAILSAFE_IDLE` branch and
  `FAILSAFE_RX_LOSS_IDLE` additionally call `checkGPSFixFailsafe()`, which can
  activate forced RTH directly (`flight/failsafe.c:376-399,431-435,505-511`).
  Both insertion points are required (§9.8). Do not omit or replace them with a
  timeout-only path.
- iNav's beeper calls (`BEEPER_RX_LOST` / `BEEPER_RX_LOST_LANDING`, gated by
  `ARMING_FLAG(WAS_EVER_ARMED)`, `flight/failsafe.c:409-413,519-523,556-560`)
  are omitted: this firmware has no beeper subsystem
  (`main/sensors/battery.c:363-364` records the same omission). No substitute
  is defined, because that would be a new feature.

### 6.4 Power-on delay and monitoring/suspend

- `failsafeInit()` sets `events = 0`, `monitoring = false`, `suspended =
  false` (`flight/failsafe.c:177-181`). It is called once at boot
  (`main/fc_main.c:1725`). iNav requires `failsafeReset()` before the other
  methods are used, in either order with init (`flight/failsafe.c:58-62`);
  the target boot sequence is `failsafeInit(); failsafeReset();`. The
  current tree calls only `failsafeInit()`, which leaves the two periods
  zero until a reset happens.
- `failsafeStartMonitoring()` sets `monitoring = true`
  (`flight/failsafe.c:224-227`). The caller starts it when
  `now > FAILSAFE_POWER_ON_DELAY_US` (5 s) and it is not already monitoring
  (`fc/fc_core.c:637-641`). Target: the same check in the control slot before
  `failsafeUpdateState()` (`PROJECT_INTEGRATION`: the project has no
  `processRx()` task; its RX bridge runs in the control slot).
- `failsafeOnRxSuspend/Resume` gate the detector only. Resume clears
  `suspended`, sets `validRxDataReceivedAt = now`, then sets
  `rxLinkState = UP` (`flight/failsafe.c:294-309`).

### 6.5 `BOXFAILSAFE` as a trigger

`BOXFAILSAFE` is part of `receivingRxDataAndNotFailsafeMode`, so an active
pilot box is treated exactly like a missing link in every phase
(`flight/failsafe.c:406`). It is therefore:

- a trigger: armed → `RX_LOSS_DETECTED` → procedure;
- a JustDisarm trigger when the throttle is low;
- a display cause while disarmed (the IDLE-disarmed branch sets
  `FAILSAFE_MODE`);
- an arming blocker, unchanged and independent of `FAILSAFE_MODE`
  (`main/rc/rc_output.c:658-678`).

It must not be "activated" by the service. The service only reads it; the
pilot owns the switch. This is the explicit rejection of memo §6 option C.

### 6.6 JustDisarm

Armed `FAILSAFE_IDLE` tracks the throttle-low timer:

- on a tick where the throttle is not low,
  `throttleLowPeriod = now + failsafe_throttle_low_delay × 100`;
- when the link drops (or the pilot box is active) and
  `failsafe_throttle_low_delay != 0 && now > throttleLowPeriod`, the service
  selects `DROP_IT`, activates `LANDED` directly and presets 3 s;
- `STATE(NAV_MOTOR_STOP_OR_IDLE)` triggers the same branch regardless of the
  timer;
- `failsafe_throttle_low_delay == 0` disables the throttle-low timer path
  (`flight/failsafe.c:437`); the `STATE(NAV_MOTOR_STOP_OR_IDLE)` alternative
  still applies. The iNav comment "Don't disarm at all if ... zero" is about
  the timer term only.

`RECOVERED` re-arms the timer before returning to `IDLE`, so an intermittent
link cannot immediately JustDisarm again (`flight/failsafe.c:614-618`).

### 6.7 Procedure selection

`failsafeChooseFailsafeProcedure()` (`flight/failsafe.c:343-374`), in order:

1. WP mission active (`FLIGHT_MODE(NAV_WP_MODE)` or
   `isWaypointMissionRTHActive()`) and `failsafe_mission_delay != 0`:
   on the first evaluation record `wpModeDelayedFailsafeStart` and return
   `NONE`; return `NONE` while elapsed is below
   `1000 × failsafe_mission_delay`, or forever when the delay is `-1`.
2. `posControl.flags.manualEmergLandActive` or `STATE(LANDING_DETECTED)`:
   return `NONE`.
3. `failsafe_min_distance > 0` and (GPS fix or `GPS_ESTIMATED_FIX`) and
   `GPS_FIX_HOME` set and distance to the original home below the minimum:
   return `failsafe_min_distance_procedure`.
4. otherwise return `failsafe_procedure`.

Project bindings:

- step 1: `navGetMode() == NAV_WP`; mission-RTH is a declared scope boundary
  (§9.3 item 4), not a missing state. `failsafe_mission_delay` is `int16_t`
  seconds with `-1` meaning "never"; the comparison must use the configured
  value, not its absolute value.
- step 2: `LANDING_DETECTED` is the new state bit (§5.3). The manual cause is
  recorded by `NAV_EMERG_CAUSE_MANUAL` (§9.3); use
  `navManualEmergLandingActive()`, not `navEmergencyLandingActive()`, so a
  forced LAND does not self-inhibit.
- step 3: distance is compared in squared form; home is the captured origin
  (`positionGetOrigin()`), which is the project's closest thing to
  `originalHomePosition`. Whether the project ever moves home (iNav safe-home)
  is not ported; the origin is fixed by `positionInit/positionSetOrigin`
  (`main/nav/position.h:57-72`).
- step 3's `sensors(SENSOR_GPS)` term maps to a valid `gnssGetFix()`; the
  project has no separate provider-active flag, and the design does not add a
  second fix-validity source. This is a declared project binding.
- step 3 includes the `GPS_ESTIMATED_FIX` alternative. The project condition is
  `(gnssSolutionHasCommunication() && gnssGetFix().valid) ||
  STATE(GPS_ESTIMATED_FIX)`, with `GPS_FIX_HOME` from `positionGetOrigin()`
  (§9.8).

### 6.8 Activation, RTH, LANDING, LANDED, MONITORING, RECOVERED

Per procedure at `RX_LOSS_DETECTED` (`flight/failsafe.c:461-495`):

| Selected procedure | Activation | Forced navigation |
|---|---|---|
| `AUTO_LANDING` | `activate(LANDING)` | `activateForcedEmergLanding()` |
| `DROP_IT` | `activate(LANDED)`, preset 3 s | none; `bypassNavigation = true` |
| `RTH` | `activate(RETURN_TO_HOME)` | `activateForcedRTH()` |
| `NONE` | `activate(RX_LOSS_IDLE)` | none |

Phase exits are in §6.3. Additional required behavior:

- `RETURN_TO_HOME`: a `getStateOfForcedRTH() == RTH_IDLE` fallback aborts RTH,
  switches the active procedure to `AUTO_LANDING` and enters `LANDING`
  (`flight/failsafe.c:526-544`). This is a "shouldn't happen" guard and is
  ported as written.
- `LANDING`: a `getStateOfForcedEmergLanding() == EMERG_LAND_IDLE` fallback
  aborts emergency landing, switches the active procedure to `DROP_IT` and
  enters `LANDED` (`flight/failsafe.c:560-578`).
- `LANDED` disarms and blocks rearming; it does not clear `FAILSAFE_MODE`.
- `MONITORING` requires the preset period of continuous valid data **and**
  `BOXARM` off. Any link loss restarts the period
  (`flight/failsafe.c:595-612`). Presets: 3 s for JustDisarm/DROP, 30 s for
  RTH/LAND and for `!armed` exits.
- `RECOVERED` clears `active`, `controlling` and `FAILSAFE_MODE`, re-arms the
  throttle-low timer and returns to `IDLE`.

### 6.9 Disarm, arming flag and rearm gate

- The `ARMING_DISABLED_FAILSAFE_SYSTEM` bit is enabled at `LANDED` and
  disabled only in `MONITORING` after the preset and with `BOXARM` off
  (`flight/failsafe.c:586-612`; bit value `(1 << 7)` in
  `fc/runtime_config.h:27`, Configurator mapping `js/gui.js:229`).
- Disarm at `LANDED` is `disarm(DISARM_FAILSAFE)`
  (`flight/failsafe.c:588`; reason enum `fc/fc_core.h:30`).
- While the latch is set, arming must be refused by the same latch that MSP
  publishes. In this tree that means:
  - `mspFcSnapshotArmingFlags()` reports the latch instead of
    `failsafeGetState() != OK` (`main/fc_main.c:552-554`);
  - `rcOutputProcess()`'s arm gate consults the latch in addition to
    `BOXFAILSAFE` and `navigationIsBlockingArming()`
    (`main/rc/rc_output.c:655-670`);
  - OSD's `TURN ARM SWITCH OFF` path is emitted only for
    `MONITORING && receiving && BOXARM`
    (`io/osd.c:778-791`; project `main/osd/osd.c:442-444`).
- The current `s_rearmRequired` safe-pulse latch
  (`main/rc/rc_output.c:520,640-646`) is an Extra and is removed. Its
  user-visible effect (a rearm cycle) is now produced by the
  `ARMING_DISABLED_FAILSAFE_SYSTEM` + `BOXARM`-off gate at `LANDED`. A link
  glitch that never reaches `LANDED` therefore no longer forces a rearm cycle,
  matching iNav.

### 6.10 Control input per procedure

`failsafeProcedureLogic` (`flight/failsafe.c:103-146`), exact:

| Procedure | Roll | Pitch | Yaw | Throttle | `forceAngleMode` | `bypassNavigation` |
|---|---|---|---|---|---|---|
| `AUTO_LANDING` | neutral | neutral | neutral | hold | true | false |
| `DROP_IT` | neutral | neutral | neutral | neutral | true | true |
| `RTH` | neutral | neutral | neutral | hold | true | false |
| `NONE` | hold | hold | hold | hold | false | false |

- `failsafeApplyControlInput()` runs only when
  `failsafeShouldApplyControlInput()` (`controlling`) is true
  (`fc/fc_core.c:384-386`); otherwise the pilot command is computed and
  `failsafeUpdateRcCommandValues()` stores the last good values
  (`fc/fc_core.c:388-418`; `flight/failsafe.c:254-261`).
- `neutral` for RPY is `0` in `rcCommand` units; for throttle it is
  `getThrottleIdleValue()` (`flight/failsafe.c:263-282`). The project's
  neutral throttle is the output layer's motor-zero value (§5.3).
- `failsafeUpdateRcCommandValues()` only records while `!active`, so the
  "last good" command is the pre-activation pilot command, not a held failsafe
  value (`flight/failsafe.c:254-258`).
- `failsafeRequiresAngleMode()` = `active && controlling &&
  logic[activeProcedure].forceAngleMode` (`flight/failsafe.c:217-222`). In this
  tree the effect is the control-mode decision: choose the STAB path (the
  project's ANGLE substitute) for the axes the service supplies, exactly where
  iNav's `autoEnableAngle` consumes the predicate (`fc/fc_core.c:676`).
  `PROJECT_INTEGRATION`: no `ANGLE_MODE` flight-mode bit is added.
- `failsafeBypassNavigation()` = `active && controlling &&
  logic[activeProcedure].bypassNavigation` (`flight/failsafe.c:184-189`); the
  NAV FSM must switch to IDLE when it is true
  (`navigation/navigation.c:4222-4223`). In this tree the binding is
  `fcApplyModeSwitch()`/`navSetMode(NAV_MANUAL)` for `DROP_IT`, which the
  current code already does through `failsafeProcedureActive(DROP_IT)`
  (`main/fc_main.c:697-701`); it must be re-derived from
  `failsafeBypassNavigation()`, not from the four-state.
- `failsafeMayRequireNavigationMode()` = configured `failsafe_procedure` or
  `failsafe_min_distance_procedure` is RTH
  (`flight/failsafe.c:191-195`), used by the arming check
  (`navigation/navigation.c:4472`). The project currently re-implements it in
  `nav.c:1010-1019`; target: call the service function.

### 6.11 Forced navigation and stick motion

- `failsafeCheckStickMotion()` sums `ABS(rxGetChannelValue(ROLL/PITCH/YAW) -
  PWM_RANGE_MIDDLE)`; a zero threshold returns true; the sum must reach
  `failsafe_stick_motion_threshold` (`flight/failsafe.c:327-341`). The project
  implementation already matches (`main/rc/failsafe.c:271-288`) and is kept,
  but becomes an internal helper rather than a public four-state adjunct.
- RTH and LANDING abort on `receiving && sticksAreMoving`; `NONE` leaves
  `RX_LOSS_IDLE` only under the same condition
  (`flight/failsafe.c:497-524,515-521,551-557`).
- Abort calls the forced-navigation abort, which returns the NAV FSM to IDLE
  (`navigation/navigation.c:4831-4839` for RTH, `:4873-4879` for emergency
  landing). The project binding is §9.3.

### 6.12 Publication

| Surface | Target source | iNav source |
|---|---|---|
| `MSP_ACTIVEBOXES` FAILSAFE bit | `FLIGHT_MODE(FAILSAFE_MODE)` via the box packer | `fc/fc_msp_box.c:409`, `fc/fc_msp.c:427-433` |
| `MSP_STATUS` / `MSP_STATUS_EX` / `MSP2_INAV_STATUS` box bytes | same packer | `fc/fc_msp.c:435-444,459-465` |
| Arming flag `ARMING_DISABLED_FAILSAFE_SYSTEM` | service latch: set in `FAILSAFE_LANDED`; cleared only in `FAILSAFE_RX_LOSS_MONITORING` when `failsafeIsReceivingRxData() && !IS_RC_MODE_ACTIVE(BOXFAILSAFE) && millis() > receivingRxDataPeriod && !IS_RC_MODE_ACTIVE(BOXARM)`; `failsafeReset()` is a no-op while the latch is active (no reset-side clearing) | `flight/failsafe.c:586-612` (set/clear), `:408` (condition), `:152-184` (reset) |
| OSD flight mode | `!FS!` from `FAILSAFE_MODE` | `io/osd.c:2385` |
| OSD system message | phase mapping (below) | `io/osd.c:772-791,893-925,928-936` |
| LED warning | `failsafeIsActive()` | `io/ledstrip.c:533-534` |
| IBUS telemetry flight mode | `FLIGHT_MODE(FAILSAFE_MODE)` (priority ahead of MANUAL/RTH) | `fc/runtime_config.c:125-131`, `telemetry/ibus_shared.c:232` |
| Landing-detector input `failsafeMode` | `FLIGHT_MODE(FAILSAFE_MODE)` | `navigation/navigation_fixedwing.c:720-728` |
| HIL debug word bit 0x04 (test-only) | `failsafeIsActive()` or `FAILSAFE_MODE`; one derivation, not a protocol surface | `PROJECT_INTEGRATION` |

OSD system message target mapping (from `io/osd.c:893-936`):

| Phase | Target text | Source |
|---|---|---|
| `FAILSAFE_RETURN_TO_HOME` | `(RTH)` | `OSD_MSG_RTH_FS`, `io/osd.h:88` |
| `FAILSAFE_LANDING` | `(EMERGENCY LANDING)` | `OSD_MSG_EMERG_LANDING_FS`, `io/osd.h:89` |
| `MONITORING` (and `LANDED`) | arming-disabled path, below | `io/osd.c:778-791` |
| `RX_LOSS_IDLE` / `RX_LOSS_DETECTED` / `RECOVERED` / `IDLE` | phase message is `NULL`; the info message applies | `io/osd.c:900-925,928-936` |
| any active phase, receiving (not FW autoland) | `!MOVE STICKS TO EXIT FS!` | `OSD_MSG_MOVE_EXIT_FS`, `io/osd.h:90`, `io/osd.c:928-933` |
| any active phase, not receiving | `!RC RX LINK LOST!` | `OSD_MSG_RC_RX_LINK_LOST`, `io/osd.h:57`, `io/osd.c:935` |

Arming-disabled text for the latch (`io/osd.c:778-791`):

- `MONITORING` and receiving and `BOXARM` active → `TURN ARM SWITCH OFF`;
- `MONITORING` and not receiving → `!RC RX LINK LOST!`;
- otherwise → `DISABLED BY FAILSAFE` (`io/osd.h:59`).

**String decision: adopt iNav's strings verbatim; no mapping table.** The
project's `"EN ROUTE TO HOME"` and `"EMERGENCY LANDING"` are not conflicts:
iNav uses them for pilot NAV-RTH enroute and NAV emergency landing, while the
failsafe phases use `(RTH)` and `(EMERGENCY LANDING)`. Source:
`io/osd.h:57-59,77-78,88-90,94,103-104`; renderer `io/osd.c:778-936`.

Renderer order (project `main/osd/osd.c:415-455`):

1. `failsafePhase() == FAILSAFE_RETURN_TO_HOME` → `(RTH)`;
2. `FAILSAFE_LANDING` → `(EMERGENCY LANDING)`;
3. `FAILSAFE_RX_LOSS_MONITORING` / `FAILSAFE_LANDED` → the arming-disabled
   text below;
4. any active phase with `failsafeIsReceivingRxData()` and without
   `FLIGHT_MODE(NAV_FW_AUTOLAND)` → `!MOVE STICKS TO EXIT FS!`;
5. any active phase otherwise → `!RC RX LINK LOST!`;
6. nav emergency landing → `EMERGENCY LANDING`;
7. nav autoland landing → `LANDING`;
8. pilot NAV-RTH enroute → `EN ROUTE TO HOME` (`OSD_MSG_HEADING_HOME`);
9. `ARMING_DISABLED_BOXFAILSAFE` → `FAILSAFE MODE ENABLED` (as an
   arming-disabled reason, not a system message);
10. `ARMING_DISABLED_RC_LINK` → `NO RC LINK`;
11. `ARMING_DISABLED_FAILSAFE_SYSTEM` → phase-dependent
    `TURN ARM SWITCH OFF` / `!RC RX LINK LOST!` / `DISABLED BY FAILSAFE`
    (`io/osd.c:778-791`).

No third string and no `UNKNOWN` remain.

### 6.13 Arming flags (`armingFlags`)

iNav keeps one 32-bit bitfield (`fc/runtime_config.h:21-40`): arm-state bits
(OK_TO_ARM 0, PREVENT_ARMING 1, ARMED 2, WAS_EVER_ARMED 3) plus
`ARMING_DISABLED_*` (7-30). `ARMED` is `(1 << 2)` within the same field, not
a separate field.

| Surface | iNav 8.0 | Project target |
|---|---|---|
| `MSP_STATUS_EX` | `sbufWriteU16(dst, armingFlags)` — low 16 bits (`fc/fc_msp.c:435-444`) | `putU16(&reply[13], (uint16_t)mspFcSnapshotArmingFlags())`; bit 16+ truncates, as in iNav |
| `MSP2_INAV_STATUS` | `sbufWriteU32(dst, armingFlags)` — full 32 bits (`fc/fc_msp.c:459-465`) | already `putU32(&reply[9], mspFcSnapshotArmingFlags())` (`msp_fc.c:957-991`) |
| Configurator 8.0.1 | `FC.CONFIG.armingFlags = getUint32` from `MSP2_INAV_STATUS` (`MSPHelper.js:76-100`) | unaffected by the `MSP_STATUS_EX` defect |

`ARMING_DISABLED_RC_LINK` (bit 18) is live, not latched: set while
`!failsafeIsReceivingRxData()` in the disarmed state (`fc/fc_core.c:222-227`),
cleared as soon as RX data returns; `failsafeIsReceivingRxData()` is
`rxLinkState == FAILSAFE_RXLINK_UP` (`flight/failsafe.c:289-292`). It is an
arming blocker independent of the `ARMING_DISABLED_FAILSAFE_SYSTEM` latch. It
does not fit `MSP_STATUS_EX`'s 16-bit field; `MSP2_INAV_STATUS` (U32) and the
OSD (`"NO RC LINK"`, `OSD_MSG_NO_RC_LINK`, `io/osd.c:849`) carry it.
`isArmingDisabledReason()` ranks it above NAVIGATION_UNSAFE/BOXFAILSAFE
(`fc/runtime_config.c:44-90`); an arming-disabled renderer must follow that
checklist order. The current OSD folds these into `osdSystemMessage()`
instead (§6.12, item 10).

## 7. Extra removal / replacement

Table from memo §4.8, with the target replacement. Extras are removed or
replaced as part of the first change (memo §6).

| # | Current-only item | Where | Target replacement |
|---|---|---|---|
| E1 | `failsafeRequest_t` / `failsafeVerdict_t` and the four `FAILSAFE_STATE_*` states | `main/rc/failsafe.h:70-98`, `main/rc/failsafe.c:160-359` | iNav `failsafePhase_e` + `failsafeState_t`; `failsafeRequestActive()` disappears with the request wrapper. Consumers use `failsafeIsReceivingRxData()`, `failsafePhase()`, `failsafeIsActive()`, the procedure queries, or `FAILSAFE_MODE` |
| E2 | `navFault` input | `main/fc_main.c:784,830` | Remove. iNav has no generic nav-fault failsafe trigger. If nav health must affect failsafe, port the GPS-fix-estimation / position-timeout path (`flight/failsafe.c:376-399`), never a generic bool |
| E3 | `imuUnhealthy` in the failsafe request | `main/rc/failsafe.h:84`, `main/rc/failsafe.c:175-180` | Remove from the failsafe chain. IMU health stays in the attitude/control layer; it is not a failsafe input (`flight/failsafe.c` has no IMU dependency) |
| E4 | `FAILSAFE_NAV_OWNER_*` / `failsafeResolveNavOwner()` | `main/rc/failsafe.h:155-161`, `main/rc/failsafe.c:245-263` | iNav `failsafeBypassNavigation()` + forced-RTH/forced-emergency-landing flags and state queries (`navigation/navigation.c:4821-4887`) |
| E5 | `rcOutputWriteFailsafe()` safe pulses, `TARGET_PWM_FAILSAFE_US`, `s_rearmRequired` | `main/rc/rc_output.c:434-521,590-678` | iNav hold/neutral control input + disarm at `LANDED`. No separate safe-PWM policy. A board-specific safe pulse may remain only as a declared TARGET deviation with evidence; none is proven here |
| E6 | `failsafe_throttle` as a second writable source | `main/config/param_defaults.c:217`, `main/protocol/msp/msp_fc.c:3302,3357` | Battery profile owns `failsafe_throttle` (`sensors/battery.h:35`); the parameter becomes a frozen read-only mirror (`paramIsDeprecated()`, `main/config/param.h:90`) or is removed; MSP reads/writes the profile field (§9.4) |
| E7 | `failsafeEvaluate()` with `rc->valid`/age and `TARGET_RC_FAILSAFE_MS` / `FAILSAFE_CONFIRM_MS` / `FAILSAFE_RECOVERY_MS` | `main/rc/failsafe.c:160-183`, `main/rc/failsafe.h:27-39` | RX hooks + `rxLinkState` + the two 200 ms-plus-config periods (§6.2). No fixed project window; a retained window would be a declared deviation with evidence |
| E8 | Four-state exposure to OSD/LED/IBUS/HIL | `main/osd/osd.c:145-148,440-448`, `main/led/led_effect.c:807-808`, `main/bridge/ibus_telemetry.c:68`, `main/protocol/msp/msp_fc.c:4029-4031` | Derived views: `FAILSAFE_MODE` (OSD, IBUS), `failsafeIsActive()` (LED, HIL), phase (system message). One state machine |
| E9 | `failsafeProcedureActive()` gating only on the confirmed state | `main/rc/failsafe.c:227-243` | Phase-based queries: procedure-active semantics are the phase/`controlling` combination used by iNav's logic table and the forced-navigation state. A procedure is not "active" merely because it is configured |
| E10 | `failsafeInit()` one-shot config snapshot (`s_configLoaded`) | `main/rc/failsafe.c:98-132,195-202` | Live config view refreshed by `failsafeReset()`; no snapshot flag (§9.5) |
| E11 | `main/rc/failsafe.h` module comment and `o4-failsafe.md` describing IMU/nav aggregation | `main/rc/failsafe.h:1-18`, `docs/fc/components/o4-failsafe.md` | Replace with the iNav service contract; the O4 document must be rewritten to point at this design (documentation correction, §8) |

## 8. Wrong corrections

| # | Item | Current | Target | Source |
|---|---|---|---|---|
| W1 | `failsafe_min_distance_procedure` default | `0` (LAND), `main/config/param_defaults.c:139`; MSP reply fallback `1`, `msp_fc.c:3341`; built-in fallback `1`, `failsafe.c:31` | `1` (DROP) everywhere | `fc/settings.yaml:1062-1064` (`default_value: "DROP"`) |
| W2 | `failsafe_delay` / `failsafe_recovery_delay` built-in fallback | `1` and `1` (`main/rc/failsafe.c:22-23`); MSP reply fallback `1` (`msp_fc.c:3296,3304`) | `5` and `5`, matching the registered defaults (`param_defaults.c:129-130`) and iNav | `fc/settings.yaml:1008-1019` (`default_value: 5` each) |
| W3 | Delay application | `failsafe_delay` used as the age gate and again as the confirmation window (`failsafe.c:169-173,312-318`) | one failure period = 200 ms + `failsafe_delay` × 100 ms; one recovery period = 200 ms + `failsafe_recovery_delay` × 100 ms | `flight/failsafe.c:156-158,311-325`; `flight/failsafe.h:27-28` |
| W4 | `ARMING_DISABLED_FAILSAFE_SYSTEM` timing | reported while `state != OK` (`main/fc_main.c:552-554`) | set at `LANDED`, cleared at `MONITORING` with `BOXARM` off | `flight/failsafe.c:586-612` |
| W5 | `failsafe_throttle` owner | standalone parameter (`param_defaults.c:217`) and battery-profile field (`sensors/battery.h:35`); MSP reads the parameter (`msp_fc.c:3302`); nav reads the parameter (`nav/nav.c:840`) | one owner: `currentBatteryProfile()->failsafe_throttle`; MSP and nav read it | `fc/fc_msp.c:1073,2943`; `navigation/navigation_fixedwing.c:785`; `navigation/navigation_multicopter.c:951`; `navigation/navigation_rover_boat.c:143` |
| W6 | `MSP2_INAV_MISC` offset 8 | `TARGET_PWM_FAILSAFE_US` (`msp_fc.c:2478-2484`) | `currentBatteryProfile()->failsafe_throttle` | `fc/fc_msp.c:820-833` |
| W7 | Fallback values in the MSP replies | `failsafe_min_distance_procedure` reply fallback `1` while the registered default was `0` (`msp_fc.c:3341`); delay fallbacks `1` (`msp_fc.c:3296,3304`) | every reply/mirror fallback equals the registered default after W1/W2 (`1`, `5`, `5`), so a missing parameter store cannot re-introduce the old values | `fc/fc_msp.c:1070-1084` |
| W8 | Stale `docs/fc/components/o4-failsafe.md` | says `failsafe_delay = 1`, `failsafe_recovery_delay = 1`, `failsafe_min_distance_procedure = 1`, and describes "1 vs iNav 5" as a deviation (`o4-failsafe.md:60-78`) | rewritten to the iNav values and to this design | `fc/settings.yaml:1008-1073`; `main/config/param_defaults.c:125-140` |
| W9 | SBUS signal-loss frame status | returns `RX_FRAME_COMPLETE` only; `RX_SBUS_FLAG_FRAME_LOST` is decoded (`rx_sbus.c:106-107`) but not returned | return `RX_FRAME_COMPLETE \| RX_FRAME_DROPPED` for signal loss, leaving the failsafe bit untouched | `rx/sbus_channels.c:81-85` |
| W10 | `AUTO_TUNE` is in `stateFlags` bit 10, colliding with `GPS_ESTIMATED_FIX` | `main/fc/runtime_config.h:25`; consumers use `STATE(AUTO_TUNE)` (`main/control/pid_autotune.c:190,207-217`, `main/control/control.c:619`, `main/cli/console.c:3209`, `main/protocol/msp/msp_fc.c:4012`) | move `AUTO_TUNE` to `flightModeFlags` bit 10; all consumers use `FLIGHT_MODE(AUTO_TUNE)`; remove the state bit | `fc/runtime_config.h:100`; `flight/pid_autotune.c:137-149` |

## 9. Integration decisions (`PROJECT_INTEGRATION`)

### 9.1 Flight-mode flags and `FAILSAFE_MODE`

Decision: `main/fc/runtime_config.h/.c` gains `flightModeFlags`,
`FAILSAFE_MODE = (1 << 9)`, `AUTO_TUNE = (1 << 10)` and the three macros (§4.4).
There is no second container and no `stateFlags` reuse. The failsafe service
owns `FAILSAFE_MODE`; `pid_autotune.c` remains the `AUTO_TUNE` producer. W10
migrates the existing state bit and all consumers.

### 9.2 Box packer and MSP snapshots

Decision: `rcModesPackBoxModeFlags()` in `main/fc/rc_modes.c` produces the
published mask; `mspFcSnapshotStatusFlags()` and
`mspFcSnapshotActiveBoxes()` both return it. The `BOXFAILSAFE` position comes
only from `FLIGHT_MODE(FAILSAFE_MODE)`. The pilot condition is not ORed in;
the pilot switch's effect on the icon comes from the disarmed-IDLE branch
(§4.4), which is iNav's path.

### 9.3 Navigation forced RTH / emergency landing

Project state (investigated, not assumed):

- `navState_t` is `MANUAL/WP/RTH/LOITER`; `navRthPhase_t` exposes
  INITIALIZE/CLIMB/HEAD_HOME/LOITER/LANDING. `navSetMode(NAV_RTH)` exists, but
  there is no forced flag: a pilot `BOXNAVRTH` and a failsafe RTH are the same
  mode.
- `navRthStickOverride()` suppresses pilot override by calling
  `failsafeNavigationActive()` (`main/nav/nav.c:577-583`), which is an Extra
  dependency (E4).
- `navEmergencyLandingRequest/Abort/Active/GetState/SetLandingDetected` exist
  (`main/nav/nav.h:159-168`); the state enum already matches iNav's
  INITIALIZE/IN_PROGRESS/FINISHED. There is no cause: `navRthLand()` calls
  `navEmergencyLandingRequest()` (`main/nav/nav.c:561-568`), the pilot path
  would use the same call, and `fc_main.c` keeps `s_emergencyFromFailsafe` as a
  local flag.
- `navBuildEmergencyOutput()` already applies iNav's fixed-wing emergency
  landing fallbacks: `failsafe_throttle` (`main/nav/nav.c:840`),
  `failsafe_fw_roll_angle`/`failsafe_fw_yaw_rate` (`:850-851`) and
  `failsafe_fw_pitch_angle` (`:875`), matching
  `navigation_fixedwing.c:785-807`. This is an existing dependency and must be
  retained; the memo's earlier "never applied" row is corrected.
- `navigationIsBlockingArming()` already calls
  `navFailsafeMayRequireNavigationMode()`, which reads
  `s_failsafeConfig.failsafe_procedure`/`failsafe_min_distance_procedure`
  (`main/nav/nav.c:1011-1056`). It becomes correct automatically when the
  config is live (§9.5).

Design (all names project-side; behavior and state values iNav's):

1. Add nav state:
   - `s_forcedRth` — iNav `posControl.flags.forcedRTHActivated`;
   - `s_forcedEmergLanding` — iNav `forcedEmergLandingActivated`;
   - `s_manualEmergLandActive` — iNav `manualEmergLandActive`;
   - `s_emergencyCause` — `NAV_EMERG_CAUSE_NONE/MANUAL/RTH/FAILSAFE`;
   - `LANDING_DETECTED = (1 << 26)` in `stateFlags_t`; the single producer is
     the existing `navEmergencyLandingSetLandingDetected()`/
     `fcUpdateLandingDetector()` path; it is cleared by nav mode entry/reset.
   - `NAV_MOTOR_STOP_OR_IDLE` is derived from the existing
     `navAutolandThrottleIdleLatched()` (the tree has no separate motor-stop
     box); the service uses that derived query. This is a project integration
     choice, not a new producer.
2. Add the iNav entry points:
   - `navActivateForcedRth()`: `s_forcedRth = true`; `navSetMode(NAV_RTH)`;
     no pilot override.
   - `navAbortForcedRth()`: `s_forcedRth = false`; `navSetMode(NAV_MANUAL)`;
     reset the RTH phase. Aborted and never-started both yield `RTH_IDLE`.
   - `navGetForcedRthState()`:
     - `RTH_IDLE` when `!s_forcedRth`;
     - `RTH_HAS_LANDED` when `s_forcedRth && STATE(LANDING_DETECTED)` or the
       RTH cause reached `NAV_STATE_EMERGENCY_LANDING_FINISHED`;
     - `RTH_IN_PROGRESS` otherwise.
   - `navActivateForcedEmergLanding()`: `s_forcedEmergLanding = true`;
     `navEmergencyLandingRequest(NAV_EMERG_CAUSE_FAILSAFE)`.
   - `navAbortForcedEmergLanding()`: clear the flag, abort the request.
   - `navGetForcedEmergLandingState()`: `IDLE` when
     `!s_forcedEmergLanding`; `IN_PROGRESS` for INITIALIZE/IN_PROGRESS;
     `HAS_LANDED` for FINISHED.
   - `navEmergencyLandingRequest(cause)`: `MANUAL` from the pilot path, `RTH`
     from `navRthLand()`, `FAILSAFE` from the failsafe service.
     `navEmergencyLandingAbort()` clears the cause; a getter exposes it.
     `navManualEmergLandingActive()` is `cause == MANUAL && active`.
3. Wire the callers:
   - `navRthLand()` requests `NAV_EMERG_CAUSE_RTH`, so
     `navGetForcedRthState()` reports `RTH_HAS_LANDED` when it finishes.
   - `fc_main.c`'s `s_emergencyFromFailsafe` is removed. The failsafe service
     calls `navActivateForcedRth()` on `RETURN_TO_HOME` entry and
     `navActivateForcedEmergLanding()` on `LANDING` entry; `fcApplyModeSwitch()`
     only maps the phase to `OUTPUT_MODE_NAV`.
   - `navRthStickOverride()` reads `navGetForcedRthState() != RTH_IDLE`, not
     `failsafeNavigationActive()`.
   - `navBuildEmergencyOutput()` keeps its existing `failsafe_throttle`/
     `failsafe_fw_*` fallbacks; only the `failsafe_throttle` value owner moves
     to the battery profile (§9.4).
4. Mission-RTH: the current tree has no mission-RTH state. Procedure selection
   maps iNav's `FLIGHT_MODE(NAV_WP_MODE) || isWaypointMissionRTHActive()` to
   `navGetMode() == NAV_WP` only; a future mission-RTH state is a separate
   feature, not part of this port. This is a declared scope boundary, not an
   `UNKNOWN`.

### 9.4 Control input and output mapping

Project state (investigated, not assumed):

- `controlBuildStabSetpoint()` computes `rollCmd`/`pitchCmd`/yaw with
  `getAxisRcCommand()` and the stabilized expo (`main/control/control.c:768-789`);
  `controlThrottleUs()` clamps `rc->us[2]` to 1000..2000 (`:152-166`).
- `rcOutputBuildManualSetpoint()` maps sticks to Q15 without expo/rates
  (`main/rc/rc_output.c:61-101`).
- There is no persistent `rcCommand` store. The rate profile has
  `manual.rcExpo8/rcYawExpo8/rates[3]` and `stabilized.*`
  (`main/fc/controlrate_profile.h:28-42`), and `rateDynamics` fields, but the
  tree has no `applyRateDynamics()` implementation.
- `controlMotorOutputs(bool failsafeActive)` already exists and calls
  `mmixApply(failsafeActive, ...)` (`main/fc_main.c:745-770`); only the caller
  passes `failsafeRequestActive()`.
- `batteryProfile_t` already has `motor.throttleIdle` and `failsafe_throttle`
  (`main/sensors/battery.h:30-35`); `nav.c:840` still reads the standalone
  `failsafe_throttle` parameter.
- `rcOutputProcess()` has `rcOutputLinkValid()`/`s_requestLatched` as the link
  gate and `rcOutputWriteFailsafe()` as a separate safe-pulse policy
  (`main/rc/rc_output.c:431-521,590-678`).

Design:

1. Add `failsafeRcCommand_t { int16_t roll, pitch, yaw; uint16_t throttleUs; }`
   in iNav units (RPY -500..+500, throttle 1000..2000).
2. Add `controlComputeRcCommand(const rcChannels_t *rc, outputMode_t mode,
   failsafeRcCommand_t *out)` in the control service:
   - RPY: `getAxisRcCommand` with `rateProfile->manual.*` for MANUAL and
     `rateProfile->stabilized.*` otherwise; yaw is negated; MANUAL multiplies
     by `manual.rates[i] / 100`, exactly `fc_core.c:393-413` (the current
     manual path does not yet do this; porting it is a dependency, not an
     invention).
   - Throttle: `controlThrottleUs(rc)`.
   - The command is captured after expo/manual-rate, the same domain the
     current control law consumes. `applyRateDynamics()` is absent in this
     tree; the design does not invent it and records the omission as an
     existing control-layer gap. If rate dynamics are ported later, the
     capture point moves after them. No `UNKNOWN`.
3. `controlProcess()` calls `controlComputeRcCommand()` once per tick before
   mode dispatch. If `failsafeShouldApplyControlInput()`, it calls
   `failsafeApplyControlInput(&cmd)`; otherwise it calls
   `failsafeUpdateRcCommandValues(&cmd)` (iNav `flight/failsafe.c:255-282`).
4. `controlBuildStabSetpoint()` consumes `cmd.roll/pitch/yaw` instead of
   re-reading `rc->us[]`; `rcOutputBuildManualSetpoint()` consumes the command
   converted to Q15 (RPY `cmd*32767/500`; throttle
   `(throttleUs-1000)*32767/1000`) so pilot and failsafe share one domain.
   The conversion is `PROJECT_INTEGRATION`; the command values are iNav's.
5. RTH/AUTO_LANDING with a fresh NAV setpoint still use `s_navSetpoint`; the
   command store serves hold/neutral and DROP/NONE. iNav's NAV controller owns
   the trajectory; the failsafe override does not replace a valid NAV setpoint.
6. Neutral throttle uses iNav `getThrottleIdleValue()`:
   `min_command + ((pwm_max_us - min_command) / 100) *
   batteryProfiles[active].motor.throttleIdle`, clamped; add
   `rcOutputThrottleIdleUs()`. `rcOutputMotorZeroUs()` remains motor stop.
   This resolves the previous owner/neutral-value `UNKNOWN`.
7. `rcOutputForceDisarm()` is a public output entry: clear `s_armed`,
   `s_armPrevious = false`, set `s_rearmRequired = true`, and let the next
   `rcOutputProcess()` write the existing disarmed outputs. No
   `TARGET_PWM_FAILSAFE_US` and no separate safe-pulse policy.
8. `controlMotorOutputs(bool)` keeps its signature; the caller passes
   `failsafeIsActive()` instead of `failsafeRequestActive()`. iNav's mixer
   clamps motors from `failsafeIsActive()` (`flight/mixer.c:636,686-692`).
9. Remove `rcOutputSetFailsafeRequest()`, `s_requestLatched`,
   `rcOutputLinkValid()` and `rcOutputFailsafeNavigation()`. The output maps
   the RX core's retained `rcChannels_t.us[]` and the service's
   phase/procedure/control override; `rcChannels_t.valid` stays an RX
   diagnostic. Boot behavior is the existing `rcOutputInit()` disarmed output;
   before the first frame the retained channels are the RX core's initial
   values and the service is in IDLE (5 s power-on delay), so no separate
   failsafe policy is invented.
10. `failsafe_throttle` owner: `currentBatteryProfile()->failsafe_throttle` is
    the single writable source; `nav.c:840` and MSP read it; the standalone
    parameter becomes a frozen read-only mirror (`paramIsDeprecated`) or is
    removed.

### 9.5 Live config reload

Decision:

- Remove `s_configLoaded`. `failsafeReset()` reads the live parameters into
  `s_failsafeConfig`, recomputes the two periods, clears the timers and the
  last good command, sets `phase = FAILSAFE_IDLE`,
  `rxLinkState = FAILSAFE_RXLINK_DOWN`, `activeProcedure = configured`,
  `controlling = false`, and sets `lastGoodRcCommand[] = {0, 0, 0, 1000}`
  (`flight/failsafe.c:152-175`), returning early when `active`
  (`flight/failsafe.c:154-156`). The initial throttle value is 1000, not 0.
- Trigger points: boot (`failsafeInit`), and whenever
  `paramChangeCount()` differs from the service's cached value
  (`main/config/param.h:98-99`; the project's established cache-invalidation
  convention, e.g. `main/control/control.c:224-229`). The `active` guard
  keeps a mid-flight write from resetting the chain, exactly like iNav.
  iNav calls `failsafeReset()` from `activateConfig()`
  (`fc/config.c:332-340`); this tree has no equivalent single activation
  hook, so the param-change watch is the mechanical binding.
- **Resolved — reset cannot leave the latch stuck.** iNav's reset does not
  clear `ARMING_DISABLED_FAILSAFE_SYSTEM`, and it does not touch the phase
  while the latch is set: the reset returns early when
  `failsafeState.active` is true (`flight/failsafe.c:154-156`), and the
  latch is set only in `FAILSAFE_LANDED` / `FAILSAFE_RX_LOSS_MONITORING`,
  where `active` is true. A reset during that window is a no-op (phase and
  latch preserved; nothing is set to `IDLE`). A reset that actually runs
  (`active` false) never sees the latch set, because the latch is cleared in
  `MONITORING` before the phase reaches `IDLE`
  (`flight/failsafe.c:595-625`). Hence "phase == `IDLE` with the latch
  set" is unreachable — no deadlock and no reset-side latch clearing to
  port. The latch persists until the `MONITORING` recovery condition is met
  (RX good, 30 s, AUX `BOXFAILSAFE` off, ARM switch off) — intentional
  ("To prevent accidently rearming by an intermittent rx link").

### 9.6 Suspend/resume

Decision: call `failsafeOnRxSuspend()` before and `failsafeOnRxResume()` after
the blocking persistence operations: `MSP_EEPROM_WRITE`
(`main/protocol/msp/msp_fc.c:1668-1681`), `MSP_RESET_CONF`
(`msp_fc.c:4139`), and the CLI `save` (`main/cli/console.c:3914`). iNav wraps
the two MSP operations (`fc/fc_msp.c:2580-2590,2614-2621`) and the sensor-init
block (`sensors/initialisation.c:112-114`); it does not wrap CLI save. The CLI
binding is `PROJECT_INTEGRATION`: call it defensively; the project does not
measure the flash-write duration, so no separate timing claim is made. The
sensor-init wrap is not needed: this tree does not block on sensor init in the
RX path.

### 9.7 GNSS overlap and sequencing

The GNSS work touches `main/fc_main.c` (the control slot and the navigation
call), `main/protocol/msp/msp_fc.c` (status/arming snapshots), and the
navigation/arming path (`main/nav/nav.c`, `main/nav/gnss_*`). This design also
touches the first two files. The overlapping edit regions are:

- `controlSlot()`: failsafe update placement vs GNSS-fix fed into `navUpdate`;
- `mspFcSnapshotArmingFlags()` / `mspFcSnapshotStatusFlags()`: the arming latch
  and box packer vs GNSS/nav arming flags;
- `fcApplyModeSwitch()` / `fcNavSolutionValid()`: forced RTH vs GNSS health.

Sequencing decision: the GNSS **code** is already committed (`89cafc5`), so the
failsafe port starts from that result. Where the files overlap, the failsafe
change is based on the committed GNSS code; the failsafe work confines itself
to the new service files plus the packer and latch functions and makes no
GNSS-region edit. The GNSS plan's remaining acceptance items are independent;
no semantic blocker remains for this design.

### 9.8 GPS fix estimation — failsafe consumer contract

Ownership: the estimator, the selected fix and `GPS_FIX` /
`GPS_FIX_HOME` / `GPS_ESTIMATED_FIX` belong to the navigation module and are
specified in `docs/fc/components/n3-position.md` §2.1. This section defines only
what failsafe consumes.

Required failsafe behavior:

- `checkGPSFixFailsafe()` is called at exactly two points: armed
  `FAILSAFE_IDLE` and `FAILSAFE_RX_LOSS_IDLE`
  (`flight/failsafe.c:380-399,431-435,505-511`).
- It acts only when `GPS_ESTIMATED_FIX` is set, the vehicle is in
  `NAV_WP`/mission-RTH, and `failsafe_gps_fix_estimation_delay >= 0`
  (`flight/failsafe.c:383-386`). A configured delay below 7 uses 7; `-1`
  disables the trigger.
- On activation it sets `RTH`, enters `RETURN_TO_HOME`, and requests forced RTH
  once; it must not duplicate an already forced RTH
  (`flight/failsafe.c:387-392`).
- Procedure selection includes the estimated-fix alternative in the
  min-distance gate (`flight/failsafe.c:364-375`).
- Failsafe never creates or synthesizes `GPS_ESTIMATED_FIX`, never calls the
  estimator, and never treats `gnssSolutionHasCommunication()` as a fix.

Configuration consumed by failsafe:

- `failsafe_gps_fix_estimation_delay` default 7, range -1..600, settings-only;
  the fixed 20-byte MSP failsafe layout does not change.
- The source and state transitions are in N3 §2.1; the host tests for the
  producer live there, while the two insertion points are tested in
  `test_failsafe`.


## 10. Acceptance and verification

### 10.1 Host tests

Test targets are derived from the ported items, not from the old four-state
contract. The existing `test/spec/test_failsafe.c` (old contract) is replaced.

Required coverage:

- **RX judgement**: each protocol status combination (SBUS explicit
  failsafe, SBUS signal loss, CRSF/IBUS complete, CRSF/IBUS timeout,
  `FAILSAFE` without `COMPLETE`), per-instance invalid pulse, expiry at
  exactly 300 ms, `failsafe_channel` window and anti-flap.
- **Aggregation**: any-valid → Received; all-invalid → Failed; period math
  at the exact 200 ms + configured boundary; recovery period; no double
  delay.
- **Phases**: each transition in §6.3, including the reprocess loop;
  `off_delay == 0`; JustDisarm; `NAV_MOTOR_STOP_OR_IDLE`; `!armed` exits;
  the RTH/LANDING fallbacks.
- **Procedure selection**: mission delay (including `-1` and the first-call
  timestamp), landing detected, manual emergency landing, min distance
  (below/equal/above, no home, no fix), configured fallback.
- **Control input**: all four procedures × four channels; hold vs neutral;
  `forceAngleMode`; `bypassNavigation`; last-good capture only while inactive.
- **Stick motion**: zero threshold, boundary, roll/pitch/yaw sum.
- **`FAILSAFE_MODE`**: set at activation for all four procedures; set/clear
  in the disarmed IDLE branch; clear at `RECOVERED`; never set before 5 s.
- **Arming**: latch set at `LANDED`, clear only at `MONITORING` + preset +
  `BOXARM` off; disarm; rearm blocked while set.
- **MSP mask**: the `FAILSAFE` bit equals `FAILSAFE_MODE` in
  `MSP_ACTIVEBOXES`, `MSP_STATUS`, `MSP_STATUS_EX`, `MSP2_INAV_STATUS`; the
  other bits are unchanged; the pilot switch still blocks arming.
- **OSD/telemetry views**: `!FS!` from `FAILSAFE_MODE`; phase message mapping;
  IBUS mode priority; LED active flag; removal of the project-only
  `BOXFAILSAFE` branch.
- **Config**: `failsafeReset()` recomputes periods and clears state; refuses
  while active; live reload applies the new procedure/delay; the MSP write
  path validates before the first write (existing behavior,
  `msp_fc.c:3327-3343`).
- **GPS fix estimation**: `canEstimateGPSFix()` prerequisites; measured 3D
  fix pass-through; timeout estimate; the exact sentinel fields
  (`numSat=99`, `hdop=99`, `eph/epv=100`, `validVelNE/EPE=true`,
  `validVelD/time=false`); lat/lon integration and home scale; airspeed vs
  `fw_reference_airspeed`; wind addition; landing/RTH-landing zero velocity;
  measured-fix clear; `GPS_FIX`/`GPS_ESTIMATED_FIX` mutual exclusion.
- **Estimated-fix failsafe**: `checkGPSFixFailsafe()` at armed IDLE and
  `RX_LOSS_IDLE`; min delay 7 when configured lower; `-1` never triggers;
  timer reset when the condition clears; no duplicate forced-RTH activation;
  min-distance selection includes `GPS_ESTIMATED_FIX` (§9.8).
- **State/arming substrate**: W10 moves `AUTO_TUNE` to `flightModeFlags` bit 10;
  `GPS_FIX_HOME`/`GPS_FIX`/`GPS_ESTIMATED_FIX` values and producers;
  `WAS_EVER_ARMED` latches on first arm.

### 10.2 Bench

1. Disarmed, assert `BOXFAILSAFE` via an AUX channel: OSD shows `!FS!`, the
   Configurator icon lights, no arm is possible. Deassert: both clear.
2. Armed, assert `BOXFAILSAFE`: the chain enters the procedure; `LANDED`
   disarms; the arming text appears; `BOXARM` off then on does not rearm until
   the 30 s monitored period (for RTH/LAND) completes.
3. Pull the physical RX link: after 200 ms + `failsafe_delay`, the procedure
   runs; OSD `!FS!`; icon on; recovery with stick motion enters `RECOVERED`
   and clears both.
4. RTH procedure: verify forced RTH owns NAV, stick override is suppressed,
   and the RTH phase query reaches `HAS_LANDED`; then `LANDED` disarm.
5. LAND procedure: emergency landing runs; `failsafe_off_delay` expiry reaches
   `LANDED`; disarm.
6. JustDisarm: throttle low for `failsafe_throttle_low_delay` → `LANDED`
   without a flight procedure; 3 s monitoring; rearm gate.
7. `NONE`: the chain does not take control; sticks must move to recover.
8. Persistence during a live link: `MSP_EEPROM_WRITE` does not trigger a
   false failsafe (suspend/resume).
9. All MSP surfaces read the same `FAILSAFE` bit in the same session.

### 10.3 Traceability / acceptance matrix

`PI` marks a project integration point. There are no `UNKNOWN` rows; the
estimated-fix branch is in scope (§12.1) and is implemented by the N3 producer.

| ID | Requirement | iNav 8.0 source | Project integration point | Verification |
|---|---|---|---|---|
| FS-RX-01 | SBUS explicit failsafe flag → `COMPLETE\|FAILSAFE` | `rx/sbus_channels.c:73-85` | `main/rx/rx_sbus.c:34,106,169-173` | host `test_rx_sbus` |
| FS-RX-02 | SBUS signal loss is `COMPLETE\|DROPPED`, not failsafe | `rx/sbus_channels.c:81-85` | needs correction: `main/rx/rx_sbus.c:167-173` (W9) | host `test_rx_sbus` |
| FS-RX-03 | CRSF/IBUS have no protocol failsafe bit; loss is core-inferred | `rx/crsf.c:218`, `rx/ibus.c:169-196` | `main/rx/rx_crsf.c:101-119`, `rx_ibus.c:65-91` | host `test_rx`, `test_rx_ibus` |
| FS-RX-04 | `FAILSAFE` without `COMPLETE` may drop but not raise a link | `rx/rx.c:562-566` | `main/rx/rx.c:607-616` | host `test_rx` |
| FS-RX-05 | Invalid pulse hold 300 ms, primary channels only | `rx/rx.c:718-732`, `rx/rx.h:100` | `main/rx/rx.c:480-506` (already aligned) | host `test_rx` |
| FS-RX-06 | `failsafe_channel` window + 200 ms anti-flap | `rx/rx.c:735-747` | `main/rx/rx.c:577-586,680-684` | host `test_rx` |
| FS-RX-07 | Any-instance-valid → `failsafeOnValidDataReceived`, else Failed | `rx/rx.c:770-781` | PI: `main/rx/rx.c` aggregation after the instance loop | host `test_rx`, `test_failsafe` |
| FS-RX-08 | Failure period = 200 ms + delay×100; recovery = 200 ms + recovery×100 | `flight/failsafe.c:156-158,311-325` | service; remove the double delay | host `test_failsafe` |
| FS-RX-09 | Suspend/resume gate the detector; resume forces link-up | `flight/failsafe.c:294-309` | PI: MSP EEPROM/RESET_CONF, CLI save | host `test_failsafe`; bench 8 |
| FS-CORE-01 | 5 s power-on delay before monitoring | `flight/failsafe.h:22`, `fc/fc_core.c:637-643` | PI: control slot | host `test_failsafe` |
| FS-CORE-02 | Eight phases, exact names/order | `flight/failsafe.h:53-114` | `main/rc/failsafe.h` | host `test_failsafe` |
| FS-CORE-03 | IDLE armed: throttle-low tracking and JustDisarm | `flight/failsafe.c:424-445` | service + shared throttle-low predicate | host `test_failsafe` |
| FS-CORE-04 | IDLE disarmed: `FAILSAFE_MODE` from `receivingRxDataAndNotFailsafeMode` | `flight/failsafe.c:446-456` | `flightModeFlags` substrate | host `test_failsafe` |
| FS-CORE-05 | `RX_LOSS_DETECTED` selects the procedure and activates it | `flight/failsafe.c:461-495` | service | host `test_failsafe` |
| FS-CORE-06 | `RX_LOSS_IDLE` requires receiving + stick motion; restarts on procedure change | `flight/failsafe.c:497-524` | service | host `test_failsafe` |
| FS-CORE-07 | RTH phase polling, fallback to LANDING, landed/!armed exit | `flight/failsafe.c:515-549` | PI: forced-RTH state query | host `test_failsafe`; bench 4 |
| FS-CORE-08 | LANDING phase polling, fallback to DROP, off-delay/landed/!armed exit | `flight/failsafe.c:551-584` | PI: emergency state query | host `test_failsafe`; bench 5 |
| FS-CORE-09 | LANDED: latch, disarm, preset, `controlling=false` | `flight/failsafe.c:586-593` | PI: arming latch + `rcOutputForceDisarm()` | host `test_failsafe` |
| FS-CORE-10 | MONITORING: latch clears only when RX good + 30 s + `!BOXFAILSAFE` + `!BOXARM` | `flight/failsafe.c:408,595-612` | PI: latch + box/RX query | host `test_failsafe`; bench 2/3 |
| FS-CORE-11 | RECOVERED clears active/controlling/`FAILSAFE_MODE`, re-arms timer | `flight/failsafe.c:614-625` | service | host `test_failsafe` |
| FS-TRIG-01 | `BOXFAILSAFE` is part of the link predicate in every phase | `flight/failsafe.c:406` | PI: `IS_RC_MODE_ACTIVE` | host `test_failsafe`; bench 1/2 |
| FS-TRIG-02 | `BOXFAILSAFE` remains an independent arming blocker | `main/rc/rc_output.c:658-678` (current, unchanged) | output arm gate | host `test_rc_output`; bench 1 |
| FS-PROC-01 | Mission delay, including `-1` and first-call timestamp | `flight/failsafe.c:343-363` | PI: `navGetMode()==NAV_WP`; no mission-RTH state (§9.3) | host `test_failsafe` |
| FS-PROC-02 | Landing-detected/manual emergency → `NONE` | `flight/failsafe.c:365-368` | PI: `LANDING_DETECTED` + `NAV_EMERG_CAUSE_MANUAL` (§9.3) | host `test_failsafe`; bench |
| FS-PROC-03 | Min distance + fix + home → alternate procedure | `flight/failsafe.c:370-378` | PI: squared distance, origin | host `test_failsafe` |
| FS-PROC-04 | Fallback to configured procedure | `flight/failsafe.c:380` | service | host `test_failsafe` |
| FS-PROC-05 | `checkGPSFixFailsafe()`: estimated fix + WP/RTH + delay >= 0; min 7; forced RTH once | `flight/failsafe.c:380-399,431-435,505-511` | PI: estimator state, `failsafe_gps_fix_estimation_delay`, `navActivateForcedRth()` (§9.8) | host `test_failsafe` |
| FS-PROC-06 | Min-distance selection includes real or estimated fix | `flight/failsafe.c:364-375` | PI: `GPS_FIX` or `GPS_ESTIMATED_FIX` + `GPS_FIX_HOME` (§9.8) | host `test_failsafe` |
| FS-GPS-01 | `canEstimateGPSFix()` prerequisites and measured-fix pass-through | `io/gps.c:226-242,273-293` | PI: `allow_gps_fix_estimation`, AIRPLANE, baro, `WAS_EVER_ARMED`, `GPS_FIX_HOME` | host `test_gps_fix_estimator` |
| FS-GPS-02 | Estimated solution fields and sentinel | `io/gps.c:295-349,368-391` | PI: `gnssFix_t` fields; `GPS_ESTIMATED_FIX` bit | host `test_gps_fix_estimator` |
| FS-GPS-03 | Timeout estimation path | `io/gps.c:430-444` | PI: `gnssSolutionTick()` timeout branch | host `test_gps_fix_estimator`, `test_gnss_solution` |
| FS-GPS-04 | Timeout estimate freshness survives the project 1 s age gate; communication remains false | PI: `gnssGetFix()` age gate (`main/nav/gnss_solution.c:119-129`) | timestamp = now on estimated timeout publish | host `test_gnss_solution`, `test_gps_fix_estimator` |
| FS-STATE-01 | `AUTO_TUNE` removed from `stateFlags` bit 10; `GPS_ESTIMATED_FIX` takes that iNav bit | `fc/runtime_config.h:100,128-130` | W10 migration; all `STATE(AUTO_TUNE)` consumers become `FLIGHT_MODE(AUTO_TUNE)` | host `test_pid_autotune`, `test_msp_fc`, `test_runtime_state` |
| FS-STATE-02 | `GPS_FIX_HOME`, `GPS_FIX`, `GPS_ESTIMATED_FIX`, `WAS_EVER_ARMED` values and producers | `fc/runtime_config.h:118-130`; arming flag bit 3 | PI: position origin, published fix, estimator, arming latch | host `test_gps_fix_estimator`, `test_nav`, `test_msp_fc` |
| FS-EXEC-01 | Per-procedure RPY/throttle policy | `flight/failsafe.c:103-146,263-282` | PI: `failsafeRcCommand_t` + setpoint map | host `test_failsafe`, `test_control` |
| FS-EXEC-02 | Last-good capture only while inactive | `flight/failsafe.c:254-261` | PI: `controlComputeRcCommand()` capture (§9.4) | host `test_failsafe`, `test_control` |
| FS-EXEC-03 | `forceAngleMode` selects the angle path | `flight/failsafe.c:217-222`, `fc/fc_core.c:676` | PI: STAB mode decision | host `test_control` |
| FS-EXEC-04 | `bypassNavigation` forces NAV IDLE | `flight/failsafe.c:184-189`, `navigation/navigation.c:4222-4223` | PI: `fcApplyModeSwitch()` | host `test_failsafe`, `test_nav` |
| FS-EXEC-05 | `failsafeMayRequireNavigationMode` from configured procedure/min-distance | `flight/failsafe.c:191-195` | service; nav calls it instead of reading config | host `test_nav` |
| FS-EXEC-06 | Stick motion threshold, zero disables | `flight/failsafe.c:327-341` | service helper | host `test_failsafe` |
| FS-EXEC-07 | Forced RTH/emergency start/abort/state | `navigation/navigation.c:4821-4887` | PI: nav forced flags + state query (§9.3) | host `test_nav`; bench 4/5 |
| FS-EXEC-08 | Motor mixer uses `failsafeIsActive()` | `flight/mixer.c:636,686-692` | PI: `controlMotorOutputs()` → `mmixApply()` | host `test_control`; bench 3 |
| FS-PUB-01 | `packBoxModeFlags` maps `FAILSAFE_MODE` → `BOXFAILSAFE` | `fc/fc_msp_box.c:386-409` | PI: `rcModesPackBoxModeFlags()` | host `test_msp_fc` |
| FS-PUB-02 | All four MSP surfaces use the packer | `fc/fc_msp.c:427-433,435-444,459-465` | PI: both snapshots | host `test_msp_fc`; bench 9 |
| FS-PUB-03 | OSD `!FS!` from `FAILSAFE_MODE` | `io/osd.c:2385` | `main/osd/osd.c:145-148` | host `test_osd`; bench 1/3 |
| FS-PUB-04 | OSD phase/system message mapping | `io/osd.c:772-791,893-936` | `main/osd/osd.c:415-455` | host `test_osd`; bench 3 |
| FS-PUB-05 | LED warning from `failsafeIsActive()` | `io/ledstrip.c:533-534` | `main/led/led_effect.c:807-808` | host `test_led_effect` |
| FS-PUB-06 | IBUS telemetry failsafe priority | `fc/runtime_config.c:125-131`, `telemetry/ibus_shared.c:232` | `main/bridge/ibus_telemetry.c:68` | host `test_ibus_telemetry` |
| FS-ARM-01 | `ARMING_DISABLED_FAILSAFE_SYSTEM` set at LANDED, cleared at MONITORING | `flight/failsafe.c:586-612` | PI: arming latch; MSP snapshot; output arm gate | host `test_failsafe`, `test_msp_fc`, `test_rc_output` |
| FS-ARM-02 | Disarm at LANDED | `flight/failsafe.c:588` | PI: `rcOutputForceDisarm()` | host `test_rc_output`; bench 2 |
| FS-ARM-03 | Reset is a no-op while the latch is active; latch persists across reset until MONITORING recovery | `flight/failsafe.c:154-156,595-625` | PI: `failsafeReset()` active guard + latch | host `test_failsafe`; bench 2/3 |
| FS-ARM-04 | `ARMING_DISABLED_RC_LINK` is live (not latched) while disarmed; clears on RX return | `fc/fc_core.c:222-227`, `flight/failsafe.c:289-292` | PI: armingFlags + `rc_output.c:658-678` arm gate; OSD `NO RC LINK` | host `test_failsafe`, `test_msp_fc`, `test_rc_output` |
| FS-ARM-05 | `MSP_STATUS_EX` carries the low 16 bits of `armingFlags`; `MSP2_INAV_STATUS` the full 32 | `fc/fc_msp.c:435-444,459-465` | `msp_fc.c:856-872,957-991` | host `test_msp_fc` |
| FS-CFG-01 | `failsafeConfig_t` field set, units, ranges | `flight/failsafe.h:32-50` | add `failsafe_gps_fix_estimation_delay` (7, -1..600); `inav_allow_gps_fix_estimation` default OFF | host `test_param_defaults` |
| FS-CFG-02 | Defaults: delay/recovery 5, min-distance procedure DROP | `fc/settings.yaml:1008-1073` | `param_defaults.c`, service/MSP fallbacks | host `test_param_defaults`, `test_msp_fc` |
| FS-CFG-03 | 20-byte MSP layout, `failsafe_throttle` from the profile | `fc/fc_msp.c:1070-1084,2940-2956` | `main/protocol/msp/msp_fc.c:3288-3375` | host `test_msp_fc` |
| FS-CFG-04 | Live reload; reset refused while active | `flight/failsafe.c:152-180` | PI: `paramChangeCount()` + `failsafeReset()` | host `test_failsafe` |
| FS-CFG-05 | `failsafe_throttle` single owner | `sensors/battery.c:133`, `navigation/navigation_fixedwing.c:785` | PI: profile + frozen mirror | host `test_param_defaults`, `test_nav` |
| FS-EXTRA-01 | Four-state/request/verdict removed | memo §4.8 | service rewrite | host: no symbol in any test |
| FS-EXTRA-02 | `navFault` and `imuUnhealthy` removed from failsafe | memo §4.8 | service + callers | host: no symbol |
| FS-EXTRA-03 | NAV-owner enum replaced by forced/bypass state | memo §4.8 | PI: §9.3 | host `test_nav` |
| FS-EXTRA-04 | Safe-pulse policy and `s_rearmRequired` removed | memo §4.8 | output layer | host `test_rc_output`; bench 2/3 |
| FS-EXTRA-05 | Four-state exposures replaced by derived views | memo §4.8 | OSD/LED/IBUS/HIL | host `test_osd`, `test_led_effect`, `test_ibus_telemetry` |
| FS-EXTRA-06 | `TARGET_RC_FAILSAFE_MS` consumers re-bound | `fc/fc_msp.c:621-625`; `telemetry/mavlink.c:448` | PI: `main/fc_main.c:338-350,945-949` → retained channels / `failsafeIsReceivingRxData()` | host `test_msp_fc`, `test_telemetry` |

## 11. Migration phases

Dependencies are ordered; a phase is not accepted until its tests and any
required bench evidence exist. No task IDs, commits or estimates.

### Phase A — Extras removed/replaced first

- Introduce the `flightModeFlags` substrate, the arming latch, the box packer,
  the forced-navigation entry points and `rcOutputForceDisarm()`. Migrate
  `AUTO_TUNE` to `flightModeFlags` bit 10 (W10) before adding
  `GPS_ESTIMATED_FIX` to state bit 10.
- Replace the four-state machine with the eight-phase machine **in the same
  phase** (the extras cannot be deleted before their replacement exists), then
  delete `failsafeRequest_t`/`failsafeVerdict_t`, `navFault`,
  `imuUnhealthy`, `FAILSAFE_NAV_OWNER_*`, the safe-pulse policy,
  `s_rearmRequired`, the fixed delay macros and `rcOutputSetFailsafeRequest()`.
- Move OSD/LED/IBUS/HIL consumers to `FAILSAFE_MODE`/`failsafeIsActive()`/
  phase.
- Risk: a partial delete leaves a broken build or a double state source. The
  replacement must land atomically with the deletion; tests must assert the
  old symbols are gone.

### Phase B — RX hooks and periods

- Call `failsafeOnValidDataReceived/Failed()` from the RX aggregation;
  implement `rxLinkState` and the two periods; remove the age gate and the
  double delay.
- Fix the retained-last-good publication so an invalid instance cannot
  overwrite it.
- Add suspend/resume around the persistence operations.
- Risk: the current output layer treats `rc->valid == false` as "write safe
  pulses"; it must be moved to phase-based behavior before the link gate is
  removed, or the intermediate behavior will be incoherent.

### Phase C — Triggers, procedure selection and execution

- `BOXFAILSAFE` into the predicate; JustDisarm; the full procedure selection;
  activation/RTH/LANDING/LANDED/MONITORING/RECOVERED; disarm; arming latch;
  rearm gate.
- Control input per procedure; forced ANGLE; bypass navigation.
- Forced RTH/emergency navigation bindings (§9.3: forced flags, cause enum,
  `RTH_IDLE/IN_PROGRESS/HAS_LANDED`, `LANDING_DETECTED`).
- Risk: mission-RTH is a declared scope boundary; do not simulate it. The
  forced-RTH/emergency exits are defined by §9.3. GPS fix estimation is in
  scope (§9.8): add the producer, `GPS_ESTIMATED_FIX`, the two
  `checkGPSFixFailsafe()` insertion points, the min-distance alternative and the
  timeout freshness rule in this phase, not a synthetic substitute.

### Phase D — Publication

- `FAILSAFE_MODE` set/clear points; box packer in all MSP snapshots; OSD
  `!FS!`; OSD system message; LED; IBUS; landing-detector input.
- Risk: a surface that keeps a second derivation will diverge. Every surface
  must read the single owner; the matrix `FS-PUB-*` is the check.

### Phase E — Wrong defaults, config and documentation

- Defaults (W1/W2/W7), `failsafe_throttle` ownership (W5/W6), arming timing
  (W4), live reload (E10/§9.5), the `o4-failsafe.md` rewrite (W8), and the
  estimation parameters (`inav_allow_gps_fix_estimation` default OFF,
  `failsafe_gps_fix_estimation_delay` default 7) with W10 migration.
- Risk: changing the parameter backing store affects stored blobs and the
  Configurator's capability list. The MSP wire layout does not change; only
  the source of `failsafe_throttle` does. Verify the read path returns the
  profile value and the old parameter cannot be written independently.

### Phase F — Tests and bench

- Replace `test_failsafe` with the §10.1 matrix; add MSP/OSD/IBUS/LED cases;
  run the bench sequence §10.2.
- Risk: the icon and the arming text are the visible acceptance, but they are
  side effects of Phase A/D; do not treat a green icon as chain acceptance.

## 12. Resolved scope decisions

All former open items are resolved. No implementation row remains `UNKNOWN`.

### 12.1 `USE_GPS_FIX_ESTIMATION` — in scope

Decision: port the complete iNav 8.0 estimated-fix branch. It is internal
failsafe/position logic, not a TARGET peripheral or protocol selection.
iNav compiles it by default (`target/common.h:75`); the project must define it
as well. The runtime setting `inav_allow_gps_fix_estimation` defaults OFF
(`fc/settings.yaml:2539-2544`), which disables estimation by configuration, not
by deleting the logic.

Required implementation basis (§9.8):

- `canEstimateGPSFix()` prerequisites and the measured-fix pass-through
  (`io/gps.c:226-293`).
- The estimator output and sentinel values (`io/gps.c:295-349`).
- Driver-data and timeout call sites (`io/gps.c:353-360,430-444`).
- `GPS_FIX` / `GPS_ESTIMATED_FIX` selection (`io/gps.c:368-391`).
- `failsafe_gps_fix_estimation_delay` default 7, range -1..600; minimum 7 s
  when configured lower; `-1` never triggers (`fc/settings.yaml:1070-1075`,
  `flight/failsafe.c:380-399`).
- Both `checkGPSFixFailsafe()` insertion points
  (`flight/failsafe.c:431-435,505-511`).
- Min-distance selection includes `GPS_ESTIMATED_FIX`
  (`flight/failsafe.c:364-375`).
- W10 migration of `AUTO_TUNE` to `flightModeFlags` bit 10 so
  `GPS_ESTIMATED_FIX` can occupy state bit 10 without collision.

Consequences:

- `GPS_ESTIMATED_FIX`, `GPS_FIX`, `GPS_FIX_HOME`, `WAS_EVER_ARMED`,
  `failsafe_gps_fix_estimation_delay` and the estimator are mandatory design
  elements.
- `gnssSolutionHasCommunication()` remains the `SENSOR_GPS` equivalent and is
  never a fix substitute.
- The GNSS plan's §2.6 exclusion (`.sisyphus/plans/gnss-8.0-alignment.md:177`)
  does **not** apply to failsafe completeness; a plan cannot override the iNav
  source of truth.
- The implementation plan must carry the producer, state wiring, both failsafe
  insertion points, min-distance alternative, timeout freshness rule and their
  tests; no completion claim is allowed before they exist.

### 12.2 GNSS scheduling — resolved

The GNSS **code** is committed as `89cafc5`; the GNSS plan still reports
**返工中** because its full bench/Configurator acceptance is not complete. That
remaining work is independent of this design. The failsafe port follows the
committed code. The overlapping regions (`fc_main.c`, `msp_fc.c`, `nav.c`) are
still a merge-order concern, not a semantic dependency; no GNSS behavior is
changed by this design. "GNSS scheduling resolved" means edit ordering, not a
claim that the GNSS plan is fully complete.

### 12.3 Other previously resolved items

- Forced RTH/emergency landing state mapping, the manual/RTH/failsafe cause
  distinction, `LANDING_DETECTED` and `NAV_MOTOR_STOP_OR_IDLE` producers:
  §9.3.
- OSD strings are exact iNav strings, including the phase/nav/arming order
  (§6.12); no mapping table and no new string.
- `lastGoodRcCommand` domain, manual expo/rate capture, neutral throttle,
  `rcOutputForceDisarm`, link-gate removal, motor failsafe clamp and
  `failsafe_throttle` ownership: §9.4. The absence of `applyRateDynamics()` is
  a recorded existing control-layer gap, not an unresolved failsafe decision.
- Which states light `FAILSAFE_MODE`: resolved by iNav source (§4.4).
- The reset-latch question (§9.5): `ARMING_DISABLED_FAILSAFE_SYSTEM` is a
  service latch set in `FAILSAFE_LANDED`, cleared only in `MONITORING` under
  the full recovery condition (RX good + 30 s + `!BOXFAILSAFE` + `!BOXARM`);
  `failsafeReset()` is a no-op while the latch is active, so "IDLE + latch
  set" is unreachable — no deadlock, no reset-side clearing to port.
- **`ARMING_DISABLED_RC_LINK` (bit 18).** Live, not latched: set while
  disarmed and `!failsafeIsReceivingRxData()`, cleared as soon as RX data
  returns (`fc/fc_core.c:222-227`, `flight/failsafe.c:289-292`). Add
  `MSP_FC_ARMING_DISABLED_RC_LINK = 0x00040000u`; add the same predicate to
  the `rc_output.c:658-678` arm gate; map it to `"NO RC LINK"`
  (`OSD_MSG_NO_RC_LINK`, `io/osd.c:849`). It is independent of the
  `ARMING_DISABLED_FAILSAFE_SYSTEM` latch and does not fit
  `MSP_STATUS_EX`'s 16-bit field; `MSP2_INAV_STATUS` (U32) carries it.
  Depends on W4's `failsafeIsReceivingRxData()`; §6.13.
- **`MSP_STATUS_EX` armingFlags.** iNav writes the low 16 bits of the full
  `armingFlags` (`sbufWriteU16(dst, armingFlags)`, `fc/fc_msp.c:435-444`);
  the project writes only ARMED (`msp_fc.c:867`). One-line fix:
  `putU16(&reply[13], (uint16_t)mspFcSnapshotArmingFlags())`. The cast drops
  bit 16 (`BOXFAILSAFE`) and above exactly as iNav does;
  `MSP2_INAV_STATUS` already writes the full U32 and needs no change.
  Configurator 8.0.1 reads `MSP2_INAV_STATUS` (`MSPHelper.js:76-100`), so
  its arming text is unaffected by the `MSP_STATUS_EX` defect. §6.13.

## 13. Prohibited designs

- No synthetic `FAILSAFE` mask bit, and no surface-only shim that ORs
  `BOXFAILSAFE` into MSP replies (memo §6 option A). The only source is
  `FLIGHT_MODE(FAILSAFE_MODE)`.
- No activating the pilot `BOXFAILSAFE` box as a state indicator
  (memo §6 option C). The service reads the box; it never writes it.
- No four-state equivalent, no second state machine, no "request/verdict"
  wrapper, no NAV-owner enum.
- No new configuration fields or procedures. The field set stays iNav's
  (`flight/failsafe.h:32-50`); the procedures stay the four iNav values.
- No Configurator change (memo §6 option D).
- No unverified hardware claim: no `TARGET_PWM_FAILSAFE_US` policy, no
  safe-pulse deviation, and no TARGET/schematic assertion without evidence.
- No invented estimated-fix substitute. The producer and both failsafe
  insertion points are ported from iNav (§9.8); `gnssSolutionHasCommunication()`
  is not a fix and must never be promoted to one.
- No reuse of `stateFlags` for `FAILSAFE_MODE`; `flightModeFlags` is ported
  explicitly at bit 9.

## 14. References

Local firmware (line numbers as of 2026-11-13):

- `main/rc/failsafe.h:27-39` (fixed macros), `:43-56` (`failsafeConfig_t`),
  `:59-64` (procedures), `:70-98` (request/verdict/four states), `:100-118`
  (evaluate/update), `:120-146` (getters, procedure/nav queries), `:155-172`
  (NAV owner, stick motion, request-active).
- `main/rc/failsafe.c:21-32` (built-in defaults), `:98-144` (config load and
  periods), `:160-183` (evaluate), `:195-263` (init, procedure queries, NAV
  owner), `:271-288` (stick motion), `:290-359` (four-state update).
- `main/rx/rx.c:66-79` (timeouts/constants), `:480-506` (pulse hold), `:538-551`
  (invalid-instance publication), `:577-586` (window), `:588-625`
  (`rxUpdateCheck`), `:627-717` (aggregation), `:907-929` (`rxProcess`).
- `main/rx/rx_sbus.c:34,106,169-179`; `main/rx/rx_crsf.c:101-119`;
  `main/rx/rx_ibus.c:65-91`.
- `main/fc_main.c:239-252` (status LED), `:382-387` (status flags snapshot),
  `:536-540` (active-box snapshot), `:542-558` (arming snapshot), `:660-706`
  (mode switch/procedures), `:778-866` (control slot), `:908` (motor output),
  `:945-949` (telemetry link gate), `:1046-1078` (landing detector), `:1064`
  (`failsafeMode` input), `:1725` (`failsafeInit`).
- `main/control/control.c:883-919` (failsafe dispatch).
- `main/rc/rc_output.c:434-521` (link gate/safe pulses), `:590-678`
  (NONE hold, arm/rearm), `:61-101` (manual setpoint map).
- `main/fc/rc_modes.c:56-74` (box table), `:320-330` (mask), `:427-434`
  (activation), `:551-564` (throttle-low predicate).
- `main/fc/runtime_config.h:23-33` (`stateFlags_t`).
- `main/osd/osd.c:145-148` (`!FS!`), `:415-455` (system message).
- `main/led/led_effect.c:807-808`; `main/bridge/ibus_telemetry.c:68`.
- `main/protocol/msp/msp_fc.c:840-869` (`MSP_STATUS`/`_EX`), `:983-1014`
  (`MSP2_INAV_STATUS`, `MSP_ACTIVEBOXES`), `:1668-1681` (EEPROM write),
  `:2474-2490` (`MSP2_INAV_MISC`), `:3288-3375` (`MSP_FAILSAFE_CONFIG`),
  `:4029-4031` (HIL debug), `:4139` (`MSP_RESET_CONF`).
- `main/protocol/msp/msp_fc.h:190-194` (arming bits).
- `main/config/param_defaults.c:125-140` (failsafe defaults), `:217`
  (`failsafe_throttle`); `main/config/param.h:90,98-99` (`paramIsDeprecated`,
  `paramChangeCount`).
- `main/sensors/battery.h:35` (`failsafe_throttle` field).
- `main/nav/nav.h:90-91` (`navSetMode`), `:145-149` (`NAV_MOTOR_STOP_OR_IDLE`
  latch), `:159-163` (emergency landing pair).
- `main/nav/nav.c:555-556,561-568,571-583,840,1010-1019,1188-1191`.
- `main/nav/position.h:57-115` (origin, distance).
- `main/nav/gnss_solution.c:90-129` (published fix, age gate, communication),
  `:163-199` (`RUNNING`/`LOST`/`INITIALIZING` timeout path).
- `main/attitude/attitude.h:66` (`attitudeGetSnapshot`);
  `main/attitude/quat.h:22-30` (`quatRotate` body->earth).
- `main/sensors/barometer.h:58` (`baroIsHealthy`);
  `main/sensors/sensor_bus.h:161-165` (`sensorBusGetBaro`,
  `sensorBusBaroDetected`).
- `main/bridge/msp_to_crsf.h:11-14` (`bridgeHasValidReading`,
  `bridgeGetAirspeedCms`); `main/control/pid.h:325,351`
  (`fixedWingReferenceAirspeed`); `main/nav/wind_estimator.h:47-50`
  (`windEstimatorValid/Speed`).
- `main/control/control.c:152-166` (`controlThrottleUs`);
  `main/nav/nav.h:53-60` (`navRthPhase_t`).
- `main/cli/console.c:2983,3895,3914` (save paths).

iNav 8.0 (`tools/reference/inav/src/main/`):

- `flight/failsafe.h:22-29` (periods), `:32-50` (`failsafeConfig_t`),
  `:53-114` (phases), `:116-119` (link state), `:121-126` (procedures),
  `:128-139` (RTH/emergency states), `:141-168` (`failsafeState_t`),
  `:170-188` (API).
- `io/gps.c:226-242` (`canEstimateGPSFix`), `:273-344`
  (`updateEstimatedGPSFix`), `:368-391` (`GPS_ESTIMATED_FIX` marker).
- `fc/settings.yaml:1070-1075` (`failsafe_gps_fix_estimation_delay`),
  `:2539-2544` (`inav_allow_gps_fix_estimation`); `target/common.h:75`
  (`USE_GPS_FIX_ESTIMATION`).
- `flight/failsafe.c:72-89` (PG/defaults), `:92-146` (procedure logic),
  `:152-180` (`failsafeReset`), `:177-181` (`failsafeInit`), `:184-195`
  (bypass/may-require), `:197-227` (phase/monitoring/active/control queries),
  `:229-232` (off-delay predicate), `:234-252` (set procedure/activate),
  `:254-282` (last good/apply input), `:289-325` (link state and hooks),
  `:327-341` (stick motion), `:343-374` (procedure selection), `:376-399`
  (`checkGPSFixFailsafe`), `:402-640` (state machine).
- `fc/fc_core.c:222-227` (`ARMING_DISABLED_RC_LINK`), `:384-418` (pilot vs
  failsafe command), `:625-643` (RX processing, power-on delay,
  `failsafeUpdateState`), `:676` (auto angle), `:1011-1024` (RX tasks).
- `fc/fc_core.h:30` (`DISARM_FAILSAFE`).
- `fc/runtime_config.h:27,33,99,111-115,146` (arming bits, `FAILSAFE_MODE`,
  macros, `LANDING_DETECTED`).
- `fc/runtime_config.c:125-131` (`getFlightModeForTelemetry`).
- `fc/config.c:332-340` (`failsafeReset` on activation).
- `fc/fc_msp_box.c:386-409` (`packBoxModeFlags`).
- `fc/fc_msp.c:427-465` (box surfaces), `:621-625` (`MSP_RC`), `:820-833`
  (`MSP2_INAV_MISC`), `:1070-1084` (`MSP_FAILSAFE_CONFIG` reply),
  `:2580-2621` (EEPROM suspend/resume), `:2940-2956` (write).
- `fc/settings.yaml:1008-1073` (failsafe defaults/ranges).
- `rx/rx.h:58-64` (frame status), `:100` (`MAX_INVALID_RX_PULSE_TIME`).
- `rx/rx.c:509-580` (suspend, `rxUpdateCheck`), `:597-782`
  (`calculateRxChannelsAndUpdateFailsafe`).
- `rx/sbus_channels.c:73-85,119-131`; `rx/sumd.c:123`; `rx/ghst.c:248`;
  `rx/srxl2.c:180,211,394-419`; `rx/crsf.c:218`; `rx/ibus.c:169-196`.
- `navigation/navigation.c:4222-4223` (`failsafeBypassNavigation` in the NAV
  FSM), `:4402-4406` (`navigationRequiresAngleMode`), `:4454-4481`
  (navigation health/arming), `:4821-4887` (forced RTH/emergency and state
  queries).
- `navigation/navigation_fixedwing.c:775-810` (`failsafe_throttle`,
  `failsafe_fw_*`); `navigation/navigation_multicopter.c:951`;
  `navigation/navigation_rover_boat.c:143`.
- `sensors/battery.c:133` (`failsafe_throttle` default).
- `flight/mixer.c:110-116` (`getThrottleIdleValue`), `:636,686-692`
  (`failsafeIsActive` in the motor mixer).
- `telemetry/mavlink.c:448` (`rxIsReceivingSignal` telemetry gate).
- `target/common.h:75` (`USE_GPS_FIX_ESTIMATION`).
- `io/osd.c:772-791` (arming-disabled text), `:893-936` (phase/info
  messages), `:2385` (`!FS!`); `io/osd.h:57-59,77,88-90` (strings).
- `io/ledstrip.c:533-534` (LED warning).
- `telemetry/ibus_shared.c:232` (mode priority).

iNav Configurator 8.0.1 (`tools/reference/inav-configurator/js/`), for
surface confirmation only:

- `periodicStatusUpdater.js:51-57` (icon condition), `:109` (poll).
- `fc.js:975-988` (`getModeId`/`isModeBitSet`/`isModeEnabled`).
- `msp/MSPHelper.js:95-123` (`MSPV2_INAV_STATUS` arming flags, box mask;
  `MSP_ACTIVEBOXES` → `FC.CONFIG.mode`).
- `flightModes.js:94-97` (`FAILSAFE` permanent id 27).
- `gui.js:224-259` (arming-flag map, status-bar text).
