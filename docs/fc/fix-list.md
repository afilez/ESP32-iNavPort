# Fix List — OSD, mixer, HIL, tooling

Recorded: 2026-11-04
Target: `FC_C6_GY87` (ESP32-C6), firmware commit `5604e8b`
Status values: **fixed+verified** = re-tested and evidence recorded;
**fixed, bench pending** = code and host tests pass, hardware re-test not done;
**reverted** = proposal withdrawn after source review.

## Summary

| ID | Area | Symptom | Status | Evidence |
|---|---|---|---|---|
| FIX-001 | OSD layout read | Configurator OSD page had no layout data | fixed+verified | `msp_fc.c:3816-3825` returns `(OSD_LAYOUT_COUNT, OSD_ITEM_COUNT)` for an empty payload; hardware read-back `04 9f` recorded in this document, no serial log archived |
| FIX-002 | OSD layout save | `EEPROM SAVED`, then the page showed factory elements after reboot | fixed+verified | PG block 57 (`pg.h:143`), storage v21 (`storage.h:41`), `osdInit()` before `storageLoad()` (`fc_main.c:885-889`); item 15 `c5 21` write -> save -> reboot -> read-back recorded here, no serial log archived |
| FIX-003 | Mixer table | Output 3 pinned to throttle; `mix_*` params duplicated the servo mixer | fixed+verified | Mechanism in `docs/fc/components/o2-mixer.md` §4.3; `mix_*` (54 params) and `importMixerFromParams()` removed; MSP `0x2021` write -> save -> reboot kept `target=2 input=ROLL`; ctest 72/72 |
| FIX-004 | HIL reply | X-Plane received attitude angles where it expects control values | fixed, XP12 pending | reply `[0..7]` now `INPUT_STABILIZED_*` (`msp_fc.c:3432-3437`), throttle `-500` when disarmed. Code path verified; no test asserts the returned values (the earlier `-300/+100/-200/+300` claim had no supporting test) |
| FIX-005 | HIL outputs | Servos still driven while HIL owns the simulator | fixed, bench pending | `rcOutputWriteChannel()` returns early when `hilIsActive()`; mirrors iNav `fc_core.c:955-968` |
| FIX-006 | Build/verify | Every change rebuilt every target and platform | fixed+verified | `tools/target.sh` (one TARGET per build) and `tools/verify-change.sh` (set derived from `git diff`) |
| FIX-007 | Serial bridge | Unplug/replug left the bridge on a stale device path | fixed+verified | `--device '/dev/ttyACM*'` re-resolved after loss; pty plug/unplug test passed all six checks |
| FIX-008 | Legacy/PG defaults | Ten defaults were self-chosen rather than taken from iNav 8.0 | fixed, bench pending | `legacy_config.c:59,63,66,75` and `param_defaults.c:168,169,178,391-393` now hold the `settings.yaml` values; `idf.py build` passes; no hardware read-back yet |
| FIX-009 | Mixer/servo/motor MSP+CLI | 0x2010 reported the wired output count and a constant motorstop; 0x2021 used a 6-byte no-index frame; 0x2080 rejected out-of-range and armed requests; `mmix`/`motor`/`smix`/`mixer_profile` diverged | fixed, bench pending | 0x2010 now returns MAX_SUPPORTED_MOTORS and the stored motorstopOnLow; 0x2021 takes the 7-byte indexed record; 0x2080 clamps to 0; CLI mmix stops at the first zero throttle, motor lists all slots, mixer_profile is 1-based and persists, smix condition is optional; `idf.py build` and ctest 72/72 pass |

## Reverted cleanup proposals — do not repeat

These were proposed as "shadow parameter" removals and withdrawn after source
review. Each would have broken a live path.

| Proposal | Why reverted | Evidence |
|---|---|---|
| Delete `mode_activation_*` parameters | They are the 1..12 read/write interface, not a mirror; PG 41 is the 1..39 runtime array | `main/fc/rc_modes.c` `loadCondition()` uses `paramGet("mode_activation_<n>_*")`; `main/fc/rc_modes.h` states the table owns twelve conditions and slots 12..39 come from PG 41 |
| Delete `serial_port_N_function/baud` | Compatibility mirrors still read by the port layer | `main/config/port_config.c:44-46`; AGENTS.md "read-only mirror" |
| Delete `rx_map_0..3` | Mapped to PG 44 by the registry; duplication not proven | `main/config/pg_registry.c:167`; `main/rx/rx.c` uses `channelMap` |
| Delete `feature_beeper/status_led/led_strip` | Direct runtime sources, not derived from `feature_mask` | `main/beep/feature_config.c` `readBool`/`paramSet`; `main/led/led_config.c` |

## Open

| ID | Item | Note |
|---|---|---|
| OPEN-001 | HIL end-to-end on X-Plane 12 | XP12 must open `/dev/ttyACM0` directly; the TCP bridge is for Configurator/MSP only and was ruled out for HIL testing |
| OPEN-002 | CRC deduplication | `main/bridge/msp_to_crsf.c:calculate_crc` and `mspCrc8DvbS2` are both CRC8-DVB-S2 (0xD5); consolidate under `main/common/`, not `hw/` |
| OPEN-003 | IBUS header duplication | `ibus_api.h` and `ibus_protocol.h` declare the same four functions |
| OPEN-004 | Python surface tests | 2 pre-existing drifts unrelated to this work: `MAX_MODE_ACTIVATION_CONDITION_COUNT` is 40 vs `iv.AUX_SLOTS` 12; `MIXER_MAX_CHANNELS` no longer exists in `mixer.h` |
| OPEN-005 | OSD renderer coverage | The element enum matches iNav 8.0.0 index for index (160 entries, 0 differences), but `renderItem()` implements only **14 of 159** items. `OSD_ROLL_PIDS`/`OSD_PITCH_PIDS`/`OSD_YAW_PIDS` (16-18) and `OSD_MESSAGES` (55) have no data source and are never drawn; the same applies to the remaining 145 items. This is renderer coverage, not an element-table mismatch. |
| OPEN-006 | `dump` omits `mmix` | iNav 8.0 emits `mmix reset` plus `printMotorMix()` inside the mixer_profile block (`src/main/fc/cli.c:3599-3606`, format at `:1156-1160`, stops at the first `throttle == 0.0`). The project's `dumpBlock_t` has no `DUMP_BLOCK_MMIX` (`main/cli/console.c:124-141`) and `dumpNextMixerProfile()` writes only `mixer_profile N` (`console.c:2977-2999`). A `dump` backup therefore loses all 12 motor-mixer rules. |
| OPEN-007 | `dump` omits `mixer_config` values | iNav dumps `platform_type`, `model_preview_type`, `has_flaps`, `motorstop_on_low` and `motor_direction_inverted` via `dumpAllValues(MIXER_CONFIG_VALUE)` (`cli.c:3604`). The project writes none of them in the mixer_profile block, so backup/restore silently resets the platform. |
| OPEN-008 | FIXED 2026-11-04: `MSP2_COMMON_MOTOR_MIXER` second segment now carries the neutral wire value 2000 | Zero bytes in the second segment decoded to `-2.0` in the Configurator and were counted as real motor rules, which broke the mixer page render. `writeCommonMotorMixer()` now fills segment 2 with `motorMixerToWire(0)` = 2000; ctest asserts every second-segment word is 2000. |
| OPEN-009 | `appliedMixerPreset` hard-coded to 24 | iNav 8.0 defaults `model_preview_type` to `-1` and documents it as Configurator-preview only (`src/main/fc/settings.yaml:1396-1401`). The project sets 24 in `pg.c:183` and exposes it through `MSP2_INAV_MIXER`; a Configurator may then render a preset view instead of the stored table. |
| OPEN-010 | FIXED 2026-11-04: Outputs motor table row offset | `MSP2_INAV_MIXER` (0x2010) now reports `MAX_SUPPORTED_MOTORS` (12) in the motorCount byte — iNav `fc_msp.c:1541`. The project previously reported the physical MOTOR slot count (1 on `FC_C6_GY87`); it now reports 12. The Configurator combines that field with the fixed 0x1005 dump, so the row count and entry position cannot match. `mmix 0 1000 0 0 0` confirms the rule itself is stored at index 0, so the write path is not at fault. OPEN-008 (second segment zeroed) and OPEN-009 (preset 24) are additional deviations on the same reply. |
| OPEN-011 | feature storage and `dump` are not iNav-shaped | iNav keeps a `featureConfig` bitmask, configures it through `feature [+/-]NAME`, and dumps one line per feature (`cli.c:3042-3054`, block at `:4409`). The project stores a `feature_mask` parameter (`param_defaults.c:455`), has no `feature` dump lines (`# master` is header-only, `console.c:2916-2925`), and routes BEEPER/STATUS_LED through separate parameters. Under `HANDOFF-2026-11-02-surface-alignment.md` §1 (data model, storage location, naming, three-axis rule) this is a defect, not a format preference; the value surviving as `set feature_mask` does not make it aligned. |
| OPEN-012 | `dump` omits the LED strip and colors | iNav dumps `led` rows (`cli.c:1796`, block at `:4429`), `color` rows (`:1834`, block at `:4432`) and `mode_color` (`:1868`, block at `:4435`). The project stores `ledConfig` (geometry, colors, mode colors) in its own blob, not in the parameter table (`param_defaults.c:289-297`; blob at `storage.c:442-458,491-495`), and `dumpBlock_t` has no LED block (`console.c:124-141`). `led_enable`, `led_brightness` and `feature_led_strip` are parameters and survive, but the geometry and colors are lost on backup. |
| OPEN-013 | `dump` omits the OSD layout | iNav dumps `osd_layout` (`cli.c:4461`). The project has PG block 57 and MSP 0x2012/0x2013, but `osd_layout` is registered as `cmdStub` (`console.c:329`-ish) and there is no dump block, so a backup cannot restore layouts. |
| OPEN-014 | `dump` omits battery/control profiles, resources, timer overrides and waypoints | iNav emits `control_profile` (`cli.c:3541`), `battery_profile` (`:3570`), `resources` (`:4389`), timer overrides (`:4392`) and `wp` (`:4455`). The project's `dumpBlock_t` (`console.c:124-141`) has none of these; `cmdWp` exists without a dump block. `beeper` is not listed: the project has no beeper-sound table, and `feature_beeper`/`beeper_pin` are parameters already emitted by `dumpNextSet()`. |
| OPEN-015 | `MSP_FEATURE` bit layout is legacy, not iNav 8 | The project uses `FEATURE_RX_PPM = 1<<0` and `FEATURE_VBAT = 1<<6` (`main/config/feature_map.h:17-18`). iNav 8.0 uses `THR_VBAT_COMP = 1<<0`, `VBAT = 1<<1`, `SOFTSERIAL = 1<<6` (`src/main/fc/config.h:38-44`). The project default sets bit 6, so an iNav-8 host decodes it as SOFTSERIAL enabled; bit 0 decodes as THR_VBAT_COMP. This is independent of the storage-model defect in OPEN-011. |
| OPEN-016 | `MSP_ADVANCED_CONFIG` protocol default | The project reports `motor_pwm_protocol = 0` (STANDARD, `param_defaults.c:406`); iNav's setting default is `ONESHOT125` (`src/main/fc/settings.yaml:995-999`). The same reply also carries `motor_pwm_rate`, which the project stores but never consumes (`pwm_output.c` resolves a fixed rate). |
| OPEN-017 | `MSP_MODE_RANGES` factory default | Project slot 0 defaults to `{BOXARM, 0, {24,48}}` (`main/fc/rc_modes.c:50-52` and its param mirror); iNav's PG array has no reset template, so the reference default wire record is `{0,0,0,0}` (`src/main/fc/rc_modes.c:55`). Out of the box the two replies differ in slot 0. |
| OPEN-018 | Feature-disabled branches stand in for enabled features | `USE_MR_BRAKING_MODE` (`src/main/target/common.h:84`) and `USE_OPFLOW` (`:107`) are enabled in the reference build; the only `#undef`s are inside the `QSPI_BOOT_LOADER` block. The project implements the disabled branch for 0x200B (0 bytes vs 14) and 0x200C (always ERROR vs stored ACK), and a zero fill for 0x2001 (9 zero bytes vs live `rawQuality` + four u16 rates). The earlier "none found" verdicts for these three ids are refuted in `alignment-report.md`. |
| OPEN-019 | `MSP_SET_RESET_CURR_PID` is undone by the legacy mirror | `pidProfileResetActive()` restores defaults and then calls `pidProfileApplyLegacyParams(..., false)` (`main/config/pg.c:162-169`, `:136-150`), overwriting the restored gains with the 12 `pid_*` parameters. Those parameters are writable via `MSP2_COMMON_SET_SETTING`/CLI `set` and are loaded from storage, so after an imported or edited config a "reset" restores the imported values instead of the compiled defaults. iNav's `PG_RESET_CURRENT` restores the template only. |
| OPEN-020 | `MSP2_INAV_SET_RATE_PROFILE` writes the wrong profile when CLI has switched it | The handler uses `systemConfig.current_profile_index` (`msp_fc.c:4276`); `rateprofile N` moves only the live index through `setControlRateProfile()` (`console.c:2560`, see `controlrate_profile.h:71-78`). 0x2007 then reads profile N while 0x2008 writes and activates profile `current_profile_index`. iNav has a single `currentControlRateProfile` pointer. |
| OPEN-021 | Logic-condition STATUS lacks latch and CLI gating | iNav freezes a latched condition (`LOGIC_CONDITION_FLAG_LATCH`, `logic_condition.c:526`, `:542-543`) and forces all values to 0 while the CLI is active. The project has no `latch` handling under `main/fc` and no CLI gate, so 0x2026 reports different status bits for latched conditions and during console sessions. |
| OPEN-022 | `MSP_SET_LED_STRIP_CONFIG` derived length floor | After a slot change the project recomputes `ledstrip_length` with `count == 0 ? 1 : count` (`main/led/led_config.c:85`) and a 1..128 range (`param_defaults.c:299`); iNav's `updateLedCount()` can return 0 and additionally rebuilds grid/orientation/ring state. Clearing the first slot therefore leaves a length of 1 instead of 0. |
| OPEN-023 | Multiple motor-mix profiles | Deferred feature, not an implementation error. iNav's 0x1005 second segment carries the next mixer profile's motor rules; this firmware stores one motor profile (`motorProfile`, PG 4). Revisit when multi-profile motor mixers are adopted. |
| OPEN-024 | OSD attitude scaling | ROLL/PITCH were displayed 10x too large (Configurator ROLL 0.6 deg vs OSD 6), and the artificial-horizon pitch/roll were also 10x. Status: **Fixed (host-tested, 2026-11-08)** — OSD roll/pitch and AHI now use centidegrees; roll/pitch display one decimal; `test_osd` covers `0.6` not `6`. AHI visual validation on the HIL/OSD display is still pending. |
| OPEN-025 | OSD heading/compass | The OSD had no heading/compass rendering. Status: **Fixed for the board's enabled heading graph (host-tested, 2026-11-08)** — numeric heading uses centidegrees; `OSD_HEADING_GRAPH` implements the iNav `osd_grid.c:197-240` window with `0xC8..0xCD` symbols and invalid-pattern fallback. Board readback on `/dev/ttyACM0`: `layout_count=4`, `item_count=159`, layout 0 item 24 `raw=0x008C visible=false`, item 34 `raw=0x208A visible=true`; layouts 1..3 empty. HIL/visual OSD validation is pending. |
| OPEN-026 | IBUS telemetry in the bridge | The IBUS telemetry implemented inside the bridge conflicts with iNav's native implementation; it cannot transmit the FC's other telemetry values. Status: **Partially fixed (host-tested, 2026-11-08)** — 16-address iNav default type table, 2/4-byte responses, runtime `ibusTelemetryProcess()` call, address 2 temperature, address 15 `SPE` GNSS ground speed. No real IBUS receiver/ESC hardware validation yet. |
| OPEN-027 | Fixed-wing navigation | Non-functional. Launch assist ("抛飞辅助") does not enter automatic launch; RTH does not work; failsafe RTH does not work; selecting FAILSAFE mode only shows FAILSAFE in the OSD when throttle is minimum/disarmed, and it only displays, never executes RTH; the launch-assist flow differs from iNav (no OSD prompt on entry, wrong unlock response/throttle behaviour, and 4G acceleration does not enter auto-launch). Status: **Partially fixed (host/build-tested, 2026-11-08)** — launch now selects NAV while launch owns the output; `navigationIsBlockingArming()`/`ARMING_DISABLED_NAVIGATION_UNSAFE`/yaw-high bypass added; confirmed failsafe RTH keeps NAV output and AUTO_LANDING still overrides. 2026-11-08 X-Plane HIL >1 h: HIL navigation health no longer blocked, launch assist effective, RTH effective, attitude loop normal, no false HIL timeout. Real flight and real GNSS hardware still pending. Still `UNKNOWN`: post-arm GNSS loss with both position and attitude invalid cannot produce a valid NAV setpoint in the current state machine. |

### OPEN-026 — IBUS feasibility correction (2026-11-08)

The earlier statement that IBUS cannot be made to behave like iNav is withdrawn.
The protocol, UART and memory budgets do not prevent it. The current tree simply
does not contain the iNav-shaped telemetry layer.

Pre-fix implementation gaps (2026-11-08):
The current tree has the 16-address table, 2/4-byte responses and the runtime call; the bullets below are the pre-fix analysis.

- `FC_C6_GY87` defines only `TARGET_RC_SOURCE_CRSF`; therefore
  `main/bridge/ibus_telemetry.c` compiles its empty branch on this target.
- `ibusTelemetryProcess()` has no caller in `main/fc_main.c`.
- `main/protocol/ibus/ibus_slave.c` serves only addresses 1 and 2. Address 2 was
  previously misused for airspeed; iNav uses address 2 for temperature. iNav's
  default address 15 row is `SPE` (GNSS ground speed km/h), not a pitot airspeed
  row; pitot airspeed is not in the default iNav IBUS address table.
- `main/protocol/ibus/ibus_protocol.c` is a second, dead sensor path with only
  address 1.
- There is no `ibusTelemetryType`/address-type table and no 4-byte measurement
  response path.
- Only voltage and airspeed are populated.

Feasible iNav-shaped implementation:

- one receiver/telemetry slave with the 16-entry address/type/value table;
- runtime `FUNCTION_TELEMETRY_IBUS` binding, not `TARGET_RC_SOURCE_IBUS`;
- call the telemetry refresh from the scheduler/telemetry slot;
- source values from attitude, position, battery, GNSS, armed state and flight mode;
- extend the response path to support 4-byte measurements;
- retire or remove the duplicate `ibus_protocol.c` sensor path.

Remaining limits are data availability, not protocol capability. Values with no
sensor source must be reported invalid/zero exactly as iNav does. Memory and UART
bandwidth are not blockers. No hardware change is required.

Reference: iNav `src/main/telemetry/ibus_shared.c:74-90` defines the full address
table; `src/main/telemetry/ibus.c:185-240` selects the address/type map at
runtime. Project facts: `main/protocol/ibus/ibus_slave.c:141-175`,
`main/bridge/ibus_telemetry.c:32-67`, `main/targets/FC_C6_GY87.h:38`.

### OPEN-027 — Failsafe RTH arming-gate correction (2026-11-08)

The earlier P0 note "when GNSS is absent, retain a safe fallback" is self-invented
and is withdrawn.

iNav does not wait for an in-flight RTH failure. It blocks arming before flight:

- `navigationIsBlockingArming()` evaluates
  `(isUsingNavigationModes() || failsafeMayRequireNavigationMode()) &&
  !navigationPositionEstimateIsHealthy()`.
- `failsafeMayRequireNavigationMode()` is true when `failsafe_procedure` or
  `failsafe_min_distance_procedure` is RTH.
- `navigationPositionEstimateIsHealthy()` requires `estPosStatus >= EST_USABLE`,
  `estAltStatus >= EST_USABLE` and `GPS_FIX_HOME`.
- `fc_core.c` then sets `ARMING_DISABLED_NAVIGATION_UNSAFE`.
- `nav_extra_arming_safety` controls the optional bypass. iNav's default is
  `ALLOW_BYPASS` (yaw-high bypass); `ON` disables bypass. Without the bypass
  input, arming is blocked.

If sensors are lost after arming, the existing iNav RTH state machine switches
to emergency landing when heading/altitude/home are missing or when
`checkForPositionSensorTimeout()` fires. That is iNav's existing RTH state
behaviour, not a new project fallback.

Pre-fix implementation gaps (2026-11-08):
The current tree has the arming gate, ARMING_DISABLED_NAVIGATION_UNSAFE, launch NAV ownership and confirmed failsafe RTH; the bullets below are the pre-fix analysis and the remaining UNKNOWN subcase is recorded in the OPEN-027 row.

- no `navigationIsBlockingArming()`, `navigationPositionEstimateIsHealthy()` or
  `failsafeMayRequireNavigationMode()`;
- no `ARMING_DISABLED_NAVIGATION_UNSAFE` arming flag;
- no `nav_extra_arming_safety` parameter or bypass state;
- no `nav_position_timeout` / position-sensor timeout equivalent;
- `fcNavSolutionValid()` only selects output mode; it is not an arming gate;
- `navFault` is always `false` in `controlSlot()`.

Required correction: implement the iNav pre-arm navigation-health gate first.
Do not add a self-designed "no GNSS safe fallback". The in-flight emergency
landing path must also follow iNav's existing RTH state transitions, not a new
invented policy.

Reference: iNav `src/main/navigation/navigation.c:4457-4481`,
`src/main/fc/fc_core.c:264-269`, `src/main/flight/failsafe.c:191-195`,
`src/main/fc/settings.yaml:2688-2692`.
Project evidence: `main/fc_main.c:640-658`, `main/fc_main.c:707`,
`main/protocol/msp/msp_fc.c:519-532`.

### HIL GPS and MSP airspeed correction (2026-11-08)

Symptom: HIL with RTH/WP configured still blocks arming; X-Plane GPS did not reach the navigation health check. MSP airspeed bridge could stay stale when the passive stream arrived on a non-first/changed MSP port.
Reference behavior: iNav fc_msp.c:3996-4030 parses the HITL GPS block; MSP serial dispatches sensor messages on every FUNCTION_MSP port; the bridge must not own a fixed sensor port.
Current implementation: HIL GPS is parsed and injected via gnssInjectFix(); mspSerialProcess() accepts the passive airspeed stream on any FUNCTION_MSP port; fcBridgeProcess() refreshes bridgeMspToCrsfProcess() unconditionally once per control cycle.
Evidence: host tests 85/85; focused tests named above; firmware build 0x8e600; synthetic board HIL GPS validated (`MSP_RAW_GPS` fix=3, satellites=11); bench hardware: UART2 and LP both MSP; Configurator on LP; RX-only airspeed sensor on the other MSP port; both normal; X-Plane 12 HIL >1 h on 2026-11-08: navigation health no longer falsely blocks, launch assist effective, RTH effective, attitude closed loop normal, continuous run without a false HIL timeout.
Gap: none in the host path, MSP airspeed hardware path, or X-Plane 12 HIL path; real GNSS hardware and real flight remain.
Verification required: real GNSS hardware and real flight. (MSP airspeed hardware capture and X-Plane 12 HIL are done.)

### Verification evidence (2026-11-08)

- host `ctest`: **85/85 passed**;
- focused: `test_osd`, `test_rx_ibus`, `test_nav`, `test_rc_output`,
  `test_control`, `test_failsafe` passed;
- added coverage: `test_nmea` (`gnssInjectFix`), `test_msp_fc` (HIL GPS block
  parse), `test_msp_serial` (non-first/shared MSP port) and
  `test_fc_bridge_airspeed` passed;
- firmware build: `idf.py -D SDKCONFIG=sdkconfig.fc_c6_gy87 build` success,
  `sensor_converter.bin` `0x8e600`, 44% free after the airspeed/HIL changes;
- flashed at the time of this evidence: the latest image was flashed to
  `/dev/ttyACM0` over ESP32-C6FH4 USB-Serial/JTAG; the app, bootloader and
  partition-table hashes were verified after the write;
- board startup readback: `MSP_API_VERSION` `0x0002`, `MSP_FC_VARIANT`
  `"INAV"`, `MSP_FC_VERSION` `8.0.0`;
- synthetic HIL GPS: a `MSP_SIMULATOR` v2 frame carrying
  `HITL_HAS_NEW_GPS_DATA` was sent to `/dev/ttyACM0`; immediately after,
  `MSP_RAW_GPS` returned `fix=3`, `satellites=11` and the injected
  latitude/longitude, validating the HIL GPS parse -> `gnssInjectFix()` ->
  `gnssGetFix()` path on the board without a real X-Plane session;
- hardware: UART2 and LP UART both MSP; Configurator on LP; RX-only MSP
  airspeed sensor on the other MSP port; both normal (2026-11-08).
  `TEST_EVIDENCE`: live `MSP2_COMMON_SERIAL_CONFIG` readback gives UART2
  (row id=1) mask `0x00000001` MSP and LP UART (row id=2) mask `0x00000001`
  MSP. `USER_FACT`: Configurator is connected through the LP UART; the MSP
  airspeed sensor is wired RX-only on the other MSP port; both work normally.
  This does not validate a real X-Plane 12 session or GNSS hardware.
- X-Plane 12 HIL: **>1 h continuous** on 2026-11-08; navigation health no
  longer falsely blocked; launch assist effective; RTH effective; attitude
  closed loop normal; no false HIL timeout or HIL interruption.
- committed as `12b4c04`;
- board readback command used: `tools/msp_probe/msp_probe.py` against
  `/dev/ttyACM0`.

## Alignment debt — software model choices, not hardware limits

These are self-invented structures. No hardware constraint requires any of them.
Per `HANDOFF-2026-11-02-surface-alignment.md` §1, the declared version's
contract must match in data model, storage location, naming, ranges, defaults,
wire bytes, timing and error behaviour; "it works" is not the criterion.

The order matters: each step is a prerequisite for the next, so filling in the
surface first would produce another invented layer.

| Step | Change | iNav 8.0 reference | Local defect |
|---|---|---|---|
| 1 | Move motor rules from the standalone `motorProfile` into `mixerProfiles[].MotorMixers`; update `mmixApply`, CLI `mmix`, MSP 0x1005/0x1006 and the storage blob. `MSP2_INAV_MIXER` must report `MAX_SUPPORTED_MOTORS` in the motorCount byte, not the physical MOTOR slot count | `src/main/flight/mixer_profile.h:25`; `src/main/fc/fc_msp.c:1533-1544` | `main/config/pg.c:40`, `main/control/mixer.c:330`, `main/protocol/msp/msp_fc.c:1117-1124` |
| 2 | Replace the `feature_mask` parameter with the `featureConfig` bitmask model; make `feature` and `dump` behave like iNav | `src/main/config/feature.h:22-26`; `src/main/fc/cli.c:3042-3054`, `:4409` | `main/config/feature_map.c:74`; `console.c:2916-2925` |
| 3 | Add dump blocks: `mmix`, `mixer_config`, `LED`, `color`, `mode_color`, `osd_layout`, `battery_profile`, `control_profile`, `resources`, timer overrides, `wp` | `src/main/fc/cli.c:4372-4461` | `main/cli/console.c:124-141` |
| 4 | Implement `osd_layout` CLI (currently `cmdStub`) and the missing `renderItem()` cases | `src/main/io/osd.c`, `src/main/fc/cli.c:4461` | `console.c` stub; `main/osd/osd.c` 14/159 |
| 5 | `appliedMixerPreset = -1`; encode the second 0x1005 segment with `(v + 2.0) * 1000` | `src/main/fc/settings.yaml:1396-1401`; `src/main/fc/fc_msp.c:605-611` | `main/config/pg.c:183`; `main/protocol/msp/msp_fc.c:1065-1076` |

## Reference correction

| Fact | Value |
|---|---|
| Authoritative tree | `/home/felix/Downloads/inav`, `CMakeLists.txt` declares `project(INAV VERSION 8.0.0)` |
| `inav-6.0` tree | actually **iNav 7.1.0-RC1** (`git describe`), despite the directory name |
| Project OSD enum vs iNav 8.0.0 | 160 entries each, **0 index differences** |
| Configurator OSD element table | not in this repository; page-side mapping still needs a live check against the 8.0.1 build |


## Environment notes

- XP12 HIL: direct `/dev/ttyACM0`, 115200 8N1. Do not insert the bridge.
- Configurator/MSP: `python3 tools/tcp_serial_bridge.py --device '/dev/ttyACM*'`
  survives unplug/replug.
- Build one board: `tools/target.sh build FC_C6_GY87`.
- Verify a change: `tools/verify-change.sh` (host ctest + the changed platform
  only; `build-all` is the release gate).