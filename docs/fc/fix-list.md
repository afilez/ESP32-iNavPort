# Fix List — OSD, mixer, HIL, tooling

> Historical defect log, not current status. Measurements, line numbers and
> build sizes are as recorded at the time; current behaviour lives in the code
> and in the component contracts.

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

## Servo autotrim rate (2026-11-18)

`processServoAutotrim()` moved out of the 100 Hz control slot into its own
10 Hz `servo-trim` task: the function's own update interval is 500 ms, so
100 ms steps are 5× finer than its cadence.

## Servo output low-pass filter (2026-11-13)

Status: fixed, bench pending.  iNav 8.0 runs every servo through
`filterServos()` (`src/main/flight/servos.c:230-247`), a second-order
Butterworth biquad initialised by `biquadFilterInitLPF()`
(`src/main/common/filter.c:208-224`, apply/reset at `:266-283`) with
`BIQUAD_Q = 1/sqrt(2)` (`src/main/common/filter.h:94`).  The setting is
`servo_lpf_hz` (`src/main/fc/settings.yaml:1472-1477`, default 20 Hz,
0..400 Hz, 0 disables).

Local implementation:

- `servo_lpf_hz` is a `PARAM_DEF_U16` at the parameter-table tail
  (`main/config/param_defaults.c`), default 20, range 0..400, so earlier
  storage indexes do not move.
- `main/control/servo_filter.c` is the fixed-point Q1.30 DF1 core; it uses
  `radSinCosQ30()` from `main/math/fixed.c` and contains no floating-point
  operation.
- `main/rc/rc_output.c` applies one filter state per logical servo after the
  mixer and before PWM/SBUS writing, from the output call's `dtUs`; motor slots
  never enter `s_servoSlots[]` and therefore bypass the filter.  The existing
  `rcOutputClampUs()` clamp remains after the filter.
- `PG_SERVO_CONFIG` id 52 is registered in `main/config/pg_registry.c` so the
  appended row is covered by `MSP2_COMMON_PG_LIST`.

Verification: host `ctest` 98/98 passed; `FC_C6_GY87` build passes.  Bench
response and the effect on real servo jitter are not measured (`UNKNOWN`).

## Firmware deviations — v31 raw MAG contract (2026-11-12)

These are deliberate local deviations from iNav 8.0.  They are recorded here,
not as new P13/P14 register rows.

| Area | iNav | Local | Reason |
|---|---|---|---|
| `maggain_*` range | `INT16_MIN..INT16_MAX` | `1..32767` | a zero gain would divide by zero; `magCalibLoadParams()` additionally repairs a corrupt 0 to 1024 |
| `MSP_SET_CALIBRATION_DATA` lengths | 18..27 accepted, mag gain written from 22 | 18/20/22/24 update raw mag zero, validate-and-ignore opflow and preserve persisted gain; 26/27 update zero+gain (27 ignores the trailing byte); other lengths rejected | the Configurator sends both 26- and 27-byte forms; short writes must never reset gain to 1024, and no field past `dataSize` is read |
| `MSP_RAW_IMU` MAG | normalized `magADC` | physical Q15 gauss -> `round(q15*1090/32768)` | the Configurator Sensors tab divides by 1090 and must show gauss; this is a diagnostic telemetry deviation, not an iNav-exact physical claim |

## Closed: sign contract (2026-11-09)

OPEN-036 is closed as a sign defect.  Internal attitude, control, navigation and
HIL use iNav nose-down-positive pitch; manual, STAB, NAV and HIL share that
contract; `MSP_RAW_IMU` scale/sign and `MSP_COMP_GPS` units are fixed.  Evidence:
host `ctest` 85/85 and the `FC_C6_GY87` build.  Real-axis checks and the HIL
RTH/elevator re-flight are verification gaps after the fix, not a reopening.

OPEN-029's pitch-response component is separately closed: the pitch-rate
feedback **ratio (scale)** was wrong, not its sign.  Correcting the ratio
restored the normal response; HIL confirms (`USER_FACT`, 2026-11-09).  This is
not the OPEN-036 sign defect.  The RTH landing-sequence deviation remains a
separate item.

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
| OPEN-011 | feature storage and `dump` are not iNav-shaped | iNav keeps a `featureConfig` bitmask, configures it through `feature [+/-]NAME`, and dumps one line per feature (`cli.c:3042-3054`, block at `:4409`). The project stores a `feature_mask` parameter (`param_defaults.c:455`), has no `feature` dump lines (`# master` is header-only, `console.c:2916-2925`), and routes BEEPER/STATUS_LED through separate parameters. Under `docs/archive/fc/HANDOFF-2026-11-02-surface-alignment.md` §1 (data model, storage location, naming, three-axis rule) this is a defect, not a format preference; the value surviving as `set feature_mask` does not make it aligned. |
| OPEN-012 | `dump` omits the LED strip and colors | iNav dumps `led` rows (`cli.c:1796`, block at `:4429`), `color` rows (`:1834`, block at `:4432`) and `mode_color` (`:1868`, block at `:4435`). The project stores `ledConfig` (geometry, colors, mode colors) in its own blob, not in the parameter table (`param_defaults.c:289-297`; blob at `storage.c:442-458,491-495`), and `dumpBlock_t` has no LED block (`console.c:124-141`). `led_enable`, `led_brightness` and `feature_led_strip` are parameters and survive, but the geometry and colors are lost on backup. |
| OPEN-013 | `dump` omits the OSD layout | iNav dumps `osd_layout` (`cli.c:4461`). The project has PG block 57 and MSP 0x2012/0x2013, but `osd_layout` is registered as `cmdStub` (`console.c:329`-ish) and there is no dump block, so a backup cannot restore layouts. |
| OPEN-014 | `dump` omits battery/control profiles, resources, timer overrides and waypoints | iNav emits `control_profile` (`cli.c:3541`), `battery_profile` (`:3570`), `resources` (`:4389`), timer overrides (`:4392`) and `wp` (`:4455`). The project's `dumpBlock_t` (`console.c:124-141`) has none of these; `cmdWp` exists without a dump block. `beeper` is not listed: the project has no beeper-sound table, and `feature_beeper`/`beeper_pin` are parameters already emitted by `dumpNextSet()`. |
| OPEN-015 | `MSP_FEATURE` bit layout is legacy, not iNav 8 | The project uses `FEATURE_RX_PPM = 1<<0` and `FEATURE_VBAT = 1<<6` (`main/config/feature_map.h:17-18`). iNav 8.0 uses `THR_VBAT_COMP = 1<<0`, `VBAT = 1<<1`, `SOFTSERIAL = 1<<6` (`src/main/fc/config.h:38-44`). The project default sets bit 6, so an iNav-8 host decodes it as SOFTSERIAL enabled; bit 0 decodes as THR_VBAT_COMP. This is independent of the storage-model defect in OPEN-011. |
| OPEN-016 | `MSP_ADVANCED_CONFIG` protocol default | The project reports `motor_pwm_protocol = 0` (STANDARD, `param_defaults.c:406`); iNav's setting default is `ONESHOT125` (`src/main/fc/settings.yaml:995-999`). The same reply also carries `motor_pwm_rate`, which the project stores but never consumes (`pwm_output.c` resolves a fixed rate). |
| OPEN-017 | `MSP_MODE_RANGES` factory default | Project slot 0 defaults to `{BOXARM, 0, {24,48}}` (`main/fc/rc_modes.c:50-52` and its param mirror); iNav's PG array has no reset template, so the reference default wire record is `{0,0,0,0}` (`src/main/fc/rc_modes.c:55`). Out of the box the two replies differ in slot 0. |
| OPEN-018 | Feature-disabled branches stand in for enabled features | `USE_MR_BRAKING_MODE` (`src/main/target/common.h:84`) and `USE_OPFLOW` (`:107`) are enabled in the reference build; the only `#undef`s are inside the `QSPI_BOOT_LOADER` block. The project implements the disabled branch for 0x200B (0 bytes vs 14) and 0x200C (always ERROR vs stored ACK), and a zero fill for 0x2001 (9 zero bytes vs live `rawQuality` + four u16 rates). The earlier "none found" verdicts for these three ids are refuted in `docs/archive/fc/alignment-report.md`. |
| OPEN-019 | `MSP_SET_RESET_CURR_PID` is undone by the legacy mirror | `pidProfileResetActive()` restores defaults and then calls `pidProfileApplyLegacyParams(..., false)` (`main/config/pg.c:162-169`, `:136-150`), overwriting the restored gains with the 12 `pid_*` parameters. Those parameters are writable via `MSP2_COMMON_SET_SETTING`/CLI `set` and are loaded from storage, so after an imported or edited config a "reset" restores the imported values instead of the compiled defaults. iNav's `PG_RESET_CURRENT` restores the template only. |
| OPEN-020 | `MSP2_INAV_SET_RATE_PROFILE` writes the wrong profile when CLI has switched it | The handler uses `systemConfig.current_profile_index` (`msp_fc.c:4276`); `rateprofile N` moves only the live index through `setControlRateProfile()` (`console.c:2560`, see `controlrate_profile.h:71-78`). 0x2007 then reads profile N while 0x2008 writes and activates profile `current_profile_index`. iNav has a single `currentControlRateProfile` pointer. |
| OPEN-021 | Logic-condition STATUS lacks latch and CLI gating | iNav freezes a latched condition (`LOGIC_CONDITION_FLAG_LATCH`, `logic_condition.c:526`, `:542-543`) and forces all values to 0 while the CLI is active. Status: **Fixed (host-tested, 2026-11-13)** — `main/fc/logic_condition_engine.c` now implements `logicConditionProcess()` exactly: `LOGIC_CONDITION_FLAG_LATCH` in the record freezes a true value until an inactive activator, a disabled record or the CLI forces the value to 0 (the state latch flag is not cleared), and `logicConditionUpdateTask()` gates on `consoleIsActive()` so every cached status value is 0 during a session. `test_logic_conditions` covers latch-freeze, activator-off, CLI zeroing and the STATUS cache; full `ctest` 97/97; `FC_C6_GY87` builds (0x98880). |
| OPEN-022 | `MSP_SET_LED_STRIP_CONFIG` derived length floor | After a slot change the project recomputes `ledstrip_length` with `count == 0 ? 1 : count` (`main/led/led_config.c:85`) and a 1..128 range (`param_defaults.c:299`); iNav's `updateLedCount()` can return 0 and additionally rebuilds grid/orientation/ring state. Clearing the first slot therefore leaves a length of 1 instead of 0. |
| OPEN-023 | Multiple motor-mix profiles | Deferred feature, not an implementation error. iNav's 0x1005 second segment carries the next mixer profile's motor rules; this firmware stores one motor profile (`motorProfile`, PG 4). Revisit when multi-profile motor mixers are adopted. |
| OPEN-024 | OSD attitude scaling | ROLL/PITCH were displayed 10x too large (Configurator ROLL 0.6 deg vs OSD 6), and the artificial-horizon pitch/roll were also 10x. Status: **Fixed (host-tested, 2026-11-08)** — OSD roll/pitch and AHI now use centidegrees; roll/pitch display one decimal; `test_osd` covers `0.6` not `6`. AHI visual validation on the HIL/OSD display is still pending. |
| OPEN-025 | OSD heading/compass | The OSD had no heading/compass rendering. Status: **Fixed for the board's enabled heading graph (host-tested, 2026-11-08)** — numeric heading uses centidegrees; `OSD_HEADING_GRAPH` implements the iNav `osd_grid.c:197-240` window with `0xC8..0xCD` symbols and invalid-pattern fallback. Board readback on `/dev/ttyACM0`: `layout_count=4`, `item_count=159`, layout 0 item 24 `raw=0x008C visible=false`, item 34 `raw=0x208A visible=true`; layouts 1..3 empty. HIL/visual OSD validation is pending. |
| OPEN-026 | IBUS telemetry in the bridge | The IBUS telemetry implemented inside the bridge conflicts with iNav's native implementation; it cannot transmit the FC's other telemetry values. Status: **Partially fixed (host-tested, 2026-11-20)** — iNav `SENSOR_ADDRESS_TYPE_LOOKUP` table and `initIbusTelemetry()` type 0..8 branches ported to `bridge/ibus_telemetry.c`, selected by the `ibus_telemetry_type` parameter (0..255, bit7 speed); 2- and 4-byte rows; runtime `ibusTelemetryProcess()` from the 1 kHz rx-ibus service. No real IBUS receiver/ESC hardware validation yet. |
| OPEN-027 | Fixed-wing navigation | Non-functional. Launch assist ("抛飞辅助") does not enter automatic launch; RTH does not work; failsafe RTH does not work; selecting FAILSAFE mode only shows FAILSAFE in the OSD when throttle is minimum/disarmed, and it only displays, never executes RTH; the launch-assist flow differs from iNav (no OSD prompt on entry, wrong unlock response/throttle behaviour, and 4G acceleration does not enter auto-launch). Status: **Partially fixed (host/build-tested, 2026-11-08)** — launch now selects NAV while launch owns the output; `navigationIsBlockingArming()`/`ARMING_DISABLED_NAVIGATION_UNSAFE`/yaw-high bypass added; confirmed failsafe RTH keeps NAV output and AUTO_LANDING still overrides. 2026-11-08 X-Plane HIL >1 h: HIL navigation health no longer blocked, launch assist effective, RTH effective, attitude loop normal, no false HIL timeout. Real flight and real GNSS hardware still pending. Still `UNKNOWN`: post-arm GNSS loss with both position and attitude invalid cannot produce a valid NAV setpoint in the current state machine. |
| OPEN-028 | Auto Tune incomplete | Auto Tune was run without an OSD system message showing that it was active; the user could not confirm the run or reliably restart it. Gain calculation was suspect. Status: **Partially fixed (host-tested, 2026-11-08)** — `(AUTOTUNE)` OSD message added; box-off/box-on restart regression test proves fresh accumulation; HORIZON was incorrectly treated as ANGLE and now uses `BOXANGLE` explicitly; fixed-wing gain comparison still needs HIL capture. `SWITCH TO ACRO` remains `UNKNOWN` because this tree has no first-class iNav `FLIGHT_MODE(MANUAL_MODE)`. The self-invented MANUAL veto was removed (2026-11-09): `AUTO_TUNE` now latches like iNav and only the per-axis sample is skipped in MANUAL. Parameter-surface and save-path defect found and fixed (2026-11-09): Auto Tune wrote only the live PG arrays, never the parameter table, so settings reads stayed old, a later pid/rate write copied the old parameters back, and `pidProfilesStorageBlob()` would have persisted the stale parameters at save; `autotuneUpdateGains()` now mirrors both. This does **not** explain a zero flight effect: a setting GET is read-only, and HIL sends only MSP_SIMULATOR. HIL confirmation of `STATE(AUTO_TUNE)`/`updateCount` and live-bank FF is still pending. |
| OPEN-029 | RTH control quality | HIL RTH returned home, but the automatic pitch response looked unnatural and unstable. Confirmed cause (2026-11-09): a pitch-rate feedback **ratio (scale) error**, not a sign error. Status: **Fixed (2026-11-09)** — the feedback ratio is corrected; host 85/85, C6 build, and `USER_FACT` HIL confirms the pitch response is normal. The RTH altitude block (modes, climb-first, home altitude, linear descent, landing gate, abort, stick override) is implemented and host-tested. Remaining: the landing phase uses forced emergency landing rather than iNav's descent-rate/landing-detector sequence; that is a separate deviation, not a pitch-response defect. |
| OPEN-030 | Mission Controller / waypoint planning | iNav Configurator could not open Mission Controller, so waypoint planning and mission navigation could not be exercised in HIL. Root cause confirmed: `mission_control` starts with `loadFwApproach` (0x204A/0x204B) before `MSP_WP`, and the project had no handlers. Status: **Fixed on host/board prerequisites (2026-11-08)** — 0x204A/0x204B implemented, 17-slot approach array aligned, the missing `safehome_max_distance` setting is present, and `nav_fw_land_approach_length` setting-info works. Live Configurator page and HIL waypoint mission still require validation. **2026-11-13 update:** mission actions are no longer ignored by navigation — passed-by arrival, HOLD_TIME, JUMP (p1 target / p2 repeats, p3 user flags preserved), RTH, LAND and fixed-wing SET_HEAD/SET_POI skip are implemented and host-tested (`test_nav`, `test_waypoint`); flight/HIL evidence remains pending. |
| OPEN-031 | CLI only on VCP | CLI worked on USB VCP/JTAG but not on third-UART/LP MSP ports. iNav can enter CLI from an MSP port (`msp_serial.c:460`), while this project’s `consoleProcess()` read only `halConsoleRead()`. Status: **Fixed (host-tested + CH340 third-UART check, 2026-11-08)** — `#` on a runtime MSP UART enters one CLI session; the UART parser is disabled until reboot; USB console remains functional; armed MSP `#` entry is gated. CH340/115200 test showed banner, command responses and reboot on `exit`. The user-visible symptom is Configurator's CLI input box filling while its autocomplete cache is built. `tabs/cli.js` calls `setPrompt(cliBuffer)` unconditionally, and `cliBuffer` only clears on CR/LF. On LP UART, `serialPlatformWrite()` accepted a single `lpMspWrite()` short write; a `help`/`dump`/`get` burst fills the 512-byte LP TX ring and drops the tail, including CR/LF. The resulting concatenated buffer is written into the input box. The LP write path now retries until all bytes are queued (2 s bound). A defensive CLI-mode MSP-frame discard was also added separately. Real LP CLI retest is pending; the CH340 was absent from `/dev/ttyUSB0` after the last flash. |
| OPEN-032 | IBUS telemetry loss and low rate | IBUS telemetry frequently reports sensor loss, and the visible update rate is too low. `ibusTelemetryProcess()` runs in the 100 Hz telemetry slot, but the IBUS slave parser was also serviced only from that 100 Hz control bridge. Status: **Partially fixed (host/build-tested, 2026-11-08)** — added a 1 kHz `ibus-service` task that services the slave parser/requests without republishing channels; receiver capture and actual poll cadence still need validation. |
| OPEN-033 | Real-sensor / Configurator support | Real-sensor support still has independent failures. Status: **Partially fixed (host-tested, 2026-11-08)** — six-face accel calibration now accepts any face order, accel/mag calibration requests forced persistence, and `MSP_ALTITUDE` reports pressure-derived barometric cm. Airspeed PT1 (iNav default 350 mHz) and live Configurator/board evidence remain open. **2026-11-10 update:** airspeed PT1, iNav six-face accelerometer calibration (500 ms / 5% stddev per face, top-up reset, per-face bitMap) and iNav `CALIBRATE_MAG` parity (30 s, 8-degree gate, Gauss LR, 1024-unity gain) are implemented and host-tested — `ctest` 89/89; `FC_C6_GY87` 599072 B, `FC_S3_GY87` 576464 B. Physical six-face/mag runs, the Configurator GUI flow and hardware verification remain pending; nothing was flashed. See `docs/fc/evidence/integration/calibration-airspeed-parity-2026-11-10.md`. |
| OPEN-034 | Failsafe causal chain / RTH source precedence | A confirmed failsafe and the RC-mode RTH selection appear to conflict instead of composing. Required causal chain: (1) failsafe trigger source — physical receiver loss or a receiver/protocol failsafe indication; (2) configured procedure — LAND / DROP / RTH / NONE; (3) RTH request source — pilot-selected RC mode RTH vs failsafe-requested RTH. The result may be the same RTH mode, but the causes are different and must not be merged into one boolean. Status: **Partially fixed (RX + procedure/RTH host-tested, 2026-11-08)** — generic 885/2115 µs pulse validity and 300 ms invalid-pulse expiry now exist and protocol drivers preserve out-of-range pulses; the four configured procedures and RTH/NAV ownership are implemented and host-tested. Trigger-source tagging above the RX boundary, minimum-distance alternate procedure, stick-motion recovery, held-RC replay for `NONE`, and hardware/HIL evidence remain open. |
| OPEN-035 | Calibration state is inferred from in-range default values | Configurator reports the six-face accelerometer calibration as complete and `MSP_CALIBRATION_DATA` returns axis flags `0x3F`, while `accel_ofs=0` and `accel_scale=32767` (wire gain `4096`) are the neutral defaults. The firmware has no independent persisted "accelerometer calibrated" state; `calibLoadParams()` marks the parameter group valid whenever the stored numbers are in range, and `calibAccelFaceMask()` turns that valid bit into `0x3F`. iNav uses `STATE(ACCELEROMETER_CALIBRATED)` and `accGetCalibrationAxisFlags()`. Status: **Fixed (host-tested, 2026-11-09)** — the premise was corrected against iNav 8.0: iNav has no separate persisted flag either; `accSetCalibrationValues()` (`src/main/sensors/acceleration.c:652-661`) disables the state exactly when the stored trim is neutral (zero offsets, unity gain). `calibLoadParams()` now applies that neutral rule, `calibSetAccelCalibration()` recomputes it after a write (a neutral `MSP_SET_CALIBRATION_DATA` still stores the values but reports not calibrated), and `calibAccelFaceMask()` reports partial faces with iNav's `accGetCalibrationAxisFlags()` bit order (`acceleration.c:324-339`) instead of `1 << face`. Host: `test_calibration` 20 cases including `test_neutral_defaults_are_not_reported_as_calibrated` and `test_msp_neutral_write_clears_calibration_state`; full ctest 85/85; `FC_C6_GY87` build `0x90fa0`. Board (`/dev/ttyACM0`, flashed 2026-11-09): neutral defaults return flags `00`; a non-neutral `MSP_SET_CALIBRATION_DATA` (offset X 100) returns `3f` with `64 00`; a neutral write still stores the values and returns `00`. A physical six-face run remains pending. |
| OPEN-036 | HIL pitch sign mismatch | X-Plane HIL RTH commanded nose-down instead of climbing. The plugin uses iNav signs for its truth input (pitch positive nose-down; gyro y/z negated; control pitch negated again before X-Plane), while the firmware stored the truth unchanged. `USER_FACT`: engaging RTH in HIL pitches the aircraft nose-down. A first fix also inverted the HIL control reply; `USER_FACT` then showed the manual elevator reversed, and a servo `rate=-100` could not correct it because HIL bypasses the servo mixer. Status: **Fixed (host-tested, 2026-11-09)** — completed as the A2 migration: internal flight pitch is iNav nose-down, `publishSnapshot()` negates the quaternion pitch at the estimator boundary, control/nav setpoints and `INPUT_STABILIZED_PITCH` are nose-down, manual yaw is negated, HIL truth and HIL stabilized control pitch are direct iNav, HIL accel Y and gyro Y/Z are negated to the unchanged project sensor frame, `MSP_RAW_IMU` scale/sign and `MSP_COMP_GPS` whole-degree direction are corrected. Host tests **85/85** and the `FC_C6_GY87` build pass. Closed as a sign defect; the real MPU/mag axes, manual-yaw physical direction, nav cross-track and HIL RTH/elevator re-flight are separate verification gaps, not a reopening of this item. |
| OPEN-037 | MSP_ALTITUDE sign | Mission Controller altitude fell and went negative while the aircraft climbed because `writeAltitude()` negated `position->altMm` and forwarded NED `vDown` unchanged, while iNav's `getEstimatedActualPosition(Z)` / `getEstimatedActualVelocity(Z)` are positive up (`fc_msp.c:618-626`). Status: **Fixed (host-tested, 2026-11-09)** — field 0 is `altMm / 10`, field 1 is `-vDown` in cm/s; `test_altitude_payload` covers both climb and descent. Full ctest 87/87; C6 build `0x918f0`. Board verification pending because `/dev/ttyACM0` was absent. |
| OPEN-038 | Altitude Z-axis estimator missing | HIL: baro pressure changes but the system altitude does not follow; closed loop can descend to make altitude rise. The project has three unrelated heights: GPS-only `position.altMm`, private `altHold.filteredAltCm`, and absolute ISA baro. iNav instead ground-calibrates the baro and fuses GPS/baro into `posEstimator.est.pos.z`, then publishes `posControl.actualState.abs.pos.z`; `MSP_ALTITUDE` field 0 and navigation consume that one value. Status: **Implemented (2026-11-09)** — `main/nav/alt_estimator.c/.h` fuses ground-relative baro and GNSS Z at 10 Hz; `position.altMm`, NAV targets, `alt_hold`/`fwAltitudeUpdate` inputs, `MSP_ALTITUDE` fields 0/1, OSD and IBUS now read the same estimate, and `MSP_ALTITUDE` field 2 is the ground-relative baro altitude. Host tests `test_alt_estimator`/`test_alt_hold`/`test_msp_fc`/`test_nav`/`test_ibus_telemetry` pass and `FC_C6_GY87` builds. Remaining work is flight/HIL acceptance and the recorded deviations (no IMU accel term, default GNSS EPV, merged baro ground reference) in `docs/fc/altitude-z-estimator-gap.md`. The earlier MSP_ALTITUDE sign correction is a real conformance fix but is not the altitude-loop fix. 2026-11-10 follow-up: the iNav velocity prediction (`est.pos.z += est.vel.z * dt`) is now present before the corrections and covered by `test_velocity_prediction_moves_position`; the missing IMU acceleration term remains a recorded deviation. The SIL `closed_loop_nav`/`nav_4wp_2km` failures are a pre-existing SIL-harness gap (`SIL_HOST` skips the serial port open, so `gnssUartInit()` returns false with `serialFindFirstByFunction(PORT_FUNCTION_GNSS) == NULL`); evidence is in `docs/fc/altitude-z-estimator-gap.md`. |
| OPEN-039 | MAG custom mount map is dead debt | `mag_axis_perm` / `mag_axis_sign` and the `magMount*` API were project inventions. `magPipelineApply()` did not call `magMountApply()`, so the parameters did not affect runtime MAG data; only tests exercised them. Status: **Fixed (host-tested, 2026-11-11)** — the two parameter rows and the `magMount_t`/`magMount*`/`magCalibApplyMounted` API were removed; `pg_registry` group 40 now lists the raw tail run `magzero_*`/`maggain_*`. Runtime MAG mounting remains iNav-exact in `sensor_bus.c`: `align_mag` 90-degree steps when no external angles are set, continuous `align_mag_roll/pitch/yaw` when any is non-zero (overriding `align_mag` and board alignment), board alignment only for the on-board case. Storage was **v29** (`STORAGE_VERSION 29u`) for that migration (current v30, see OPEN-045); v28 blobs drop the two mag rows, v27/v26 blobs drop the mag and IMU rows, and v25-and-older blobs keep the existing PID/IMU mapping plus the new mag-run offset. Tests: `test_storage` v28/v27/v25 mappings and v29 round-trip, `test_param*`, `test_mag_cal`, `test_pg`; full `ctest` 90/90. `FC_C6_GY87` 0x93580 (603520 B), `FC_S3_GY87` 0x8d9e0 (580064 B) on 2026-11-11. |
| OPEN-040 | MAG yaw is direct heading, not iNav Mahony mag correction | `attitudeHeadingFromMag()` computed a tilt-compensated heading and rebuilt yaw from it every update. iNav instead feeds `measuredMagBF` into `imuMahonyAHRSupdate()` as a yaw error (BF/EF rotation, Z removed, cross product) and lets the filter integrate it. Status: **Fixed (host-tested, 2026-11-11)** — `attitudeUpdate()` now passes the normalized `sensorBusGetMagNormalized()` body sample to `mahonyUpdateWithMag()` with iNav defaults `kp_mag=0.20`, `ki_mag=0.005`, earth-frame Z removed, `vMag x (1,0,0)` error rotated back to body, and a 0.4 dps anti-windup clamp. The direct heading helper and its tests were removed. Config layer keeps iNav `align_mag`/external mount and storage (the old `mag_axis_*` rows were removed in v29); magnetic declination is now implemented (`m3-mahony.md` §4.1). Host: `test_quat`, `test_mahony`, `test_attitude` cover north/east/west, drift cancellation, zero/absent mag and HIL truth. |
| OPEN-041 | MAG target default install angle is not modeled | The normal target used no MAG rotation (`align_mag=0`, external angles 0) but had no `TARGET_MAG_ALIGN` equivalent. Status: **Fixed (host-tested, 2026-11-11)** — both `FC_C6_GY87` and `FC_S3_GY87` now declare `TARGET_MAG_ALIGN`, `TARGET_MAG_ALIGN_ROLL`, `TARGET_MAG_ALIGN_PITCH` and `TARGET_MAG_ALIGN_YAW` explicitly as 0, with a comment that these are iNav's defaults and not a measured install angle. `param_defaults.c` uses the macros with `#ifndef` zero fallbacks for targetless host builds. No angle was guessed; runtime `sensor_bus` mount/override behavior is unchanged and storage remains v30. Tests: `test_param_defaults` static-asserts the four target macros are zero and verifies the four default rows use them; full `ctest` 90/90. `FC_C6_GY87` 0x93c40 (605248 B), `FC_S3_GY87` 0x8dfe0 (581600 B) on 2026-11-11. |
| OPEN-042 | MAG heading / install-angle bench verification missing | The board reports a mag vector and `MSP_ATTITUDE` yaw consistent with `atan2(-my, mx)` at near-level attitude, but there is no test with a known heading, a known non-zero installation angle, or a known tilt. Per requirement, wrong install/calibration must remain visible, not corrected or blocked. Status: **OPEN** (hardware capture). |
| OPEN-043 | IMU gravity initialization hardware verification | `attitudeInit` initialized roll/pitch from the first prepared accelerometer sample, which was project-invented rather than iNav behavior. Status: **Fixed by removal (host-tested, 2026-11-11)** — `attitudeInitFromAccel()` and both call sites were deleted. `attitudeInit()` now keeps `quatIdentity(&s_q)` as the only startup orientation; the first all-zero accel sample still publishes invalid, while the first non-zero sample opens the validity gate, calls `mahonyReset()` and runs the normal Mahony update without writing roll/pitch/yaw into `s_q`. The same gate applies to the HIL branch. This is not a physical multi-axis claim and does not add a replacement orientation estimate. Tests: `test_attitude` covers inverted gravity, forward gravity and zero-accel invalid-then-valid all starting at identity; full `ctest` 90/90. `FC_C6_GY87` 0x93ab0 (604848 B), `FC_S3_GY87` 0x8dec0 (581312 B) on 2026-11-11. |
| OPEN-044 | MAG calibration q15 scale mismatch | The pre-v31 path converted raw counts to q15 gauss/scale and applied a q15 matrix, so raw fields above 1 G were clipped before calibration. Status: **Superseded by the v31 raw contract (host-tested, 2026-11-12)** — `magCalib_t` is raw `{zero[3], gain[3]}`; the hard-iron solve stores `magZero` raw counts, `magGain = ABS(deviation - zero)` clamped to 32767, rejects non-finite/`gain <= 0` and restores the persisted trim. Physical `q15FromRat(raw-zero, lsb)` and normalized `(raw-zero)*1024/gain` are derived in `sensor_bus`. Tests: `test_calibration` T3/T4, `test_mag_cal`, full `ctest` 91/91. |
| OPEN-045 | MAG magnetic declination has no source | The ported iNav mag correction used `(1,0,0)` as corrected magnetic north because the project had no declination parameter. Status: **Fixed (host-tested, 2026-11-11)** — `mag_declination` is appended at the parameter-table tail (`PARAM_DEF_I32`, default 0, -18000..18000 cdeg, storage **v30**). `mahonyState_t` carries the Q15 north reference; `mahonySetMagDeclination()` follows iNav's `-DEGREES_TO_RADIANS(deg + min/60)` sign with integer `radSinCos()`, and `magBodyError()` uses `unit.x*north.y - unit.y*north.x`. Zero declination keeps the legacy `-unit.y` path bit-identical. Yaw is not seeded from the first magnetometer sample: iNav starts from unit-quaternion identity (roll/pitch/yaw 0) and Mahony converges. v29 blobs load with all existing rows unchanged and `mag_declination=0`. Host: `test_mahony` covers +1000/-1000 cdeg sign shifts and zero reference; `test_attitude` verifies the first valid mag sample still publishes yaw 0 and that subsequent Mahony steps converge to 90 deg; `test_storage` covers v29->v30 and v30 round-trip; full `ctest` 90/90. `FC_C6_GY87` 0x93b70 (605040 B), `FC_S3_GY87` 0x8df50 (581456 B) on 2026-11-11. |
| OPEN-046 | MAG host-write unit hazard | The pre-v31 MSP/CLI surface exposed q15 scale/offset aliases, so a Configurator write could be mis-scaled. Status: **Fixed by the v31 raw contract (host-tested, 2026-11-12)** — `magzero_*`/`maggain_*` are real I16 settings (raw counts, 1024 unity); MSP2 reads/writes them directly, the CLI prints integers, and the old q15 names are unknown. Tests: `test_msp_fc` T8, `test_mag_gain_cli`, `test_param` T8, full `ctest` 91/91. |
| OPEN-047 | MSP2 setting-info still exposes internal Q15/Q16 values | `MSP2_COMMON_SETTING_INFO`/`MSP2_COMMON_SETTING`/`MSP2_COMMON_SET_SETTING` used to publish project Q15/Q16 integer values for `att_kp`, `att_ki`, `att_accel_lpf`, `gyro_bias_*`, `accel_ofs_*`, `accel_scale_*`, `angle_kp` and `fw_turn_assist_*_gain`. Status: **Fixed (host-tested, 2026-11-11)** — after the raw MAG I16 migration, any remaining `PARAM_Q15`/`PARAM_Q16` setting is intentionally unavailable over MSP2: info/read/write return the normal `-1` error and never emit a partial reply or raw Q value. CLI remains the decimal surface; no float/decimal MSP2 encoding was added and storage/parameter types are unchanged. `maggain_*` / `magzero_*` are real I16 settings and continue to work. Tests: `test_msp_fc` rejects `att_kp`/`fw_turn_assist_yaw_gain` info and `gyro_bias_x` read/write while verifying the internal parameter is unchanged; MAG alias and non-Q `pwm_min_us`/`align_mag` tests remain green; full `ctest` 90/90. `FC_C6_GY87` 0x93c40 (605248 B), `FC_S3_GY87` 0x8dfe0 (581600 B) on 2026-11-11. |
| OPEN-048 | IBUS UART0 TX open-drain lost in the unified target | The shared IBUS RX/telemetry single-wire bus runs UART0 TX push-pull, so the receiver cannot pull the bus low; 32-byte servo frames are never parsed while 4-byte telemetry requests still work. Correction: runtime per-port open-drain when the port carries IBUS; no compile-time UART macro and no half-duplex setting. | IMPLEMENTED (build-verified); hardware retest pending. Fix below. |

### OPEN-048 — IBUS UART0 TX open-drain lost in the unified target

Status: **FIXED (firmware, build-verified, 2026-11-13).** Bench note: the observed `ibus_servo=0` was a disconnected SERVO wire, not the push-pull mode. The runtime IBUS open-drain is the correct electrical mode and restores the pre-unification behavior.

Observed on `FC_C6_GY87`, `/dev/ttyACM0`:

```
serial 0 0x240 0 0 0 0      # virtual port 0 / UART0: RX_SERIAL | TELEMETRY_IBUS
get serialrx_provider       # IBUS
rx: uart 0, baud 115200, valid 0
    ibus_requests 1854, ibus_servo 0, ibus_last_len 4
```

- `USER_FACT`: the same single-wire circuit and IA10B receiver work with the old firmware; only the core board/firmware changed. No circuit defect.
- Root cause: the old IBUS target carried `TARGET_PORT0_OPEN_DRAIN 1` (`a9cee40:main/targets/BRG_C6_LP_MSP_IBUS2_PWM.h:23`). The unified `FC_C6_GY87` target has no such define, and `main/uart/uart_manager.c:76-77` defaults it to 0. UART0 TX is therefore push-pull. On the shared single-wire bus the FC actively drives the line high, so the receiver cannot pull it low; 4-byte requests can still pass, but every 32-byte servo frame fails its checksum.
- Reference: iNav 8.0 configures `SERIAL_BIDIR` as `IOCFG_AF_OD_UP` (`src/main/drivers/serial_uart_stm32f4xx.c:293-301`), and the IBUS RX and telemetry paths select `SERIAL_BIDIR` (`src/main/rx/ibus.c:237`, `src/main/telemetry/ibus.c:313`). iNav therefore uses open-drain for this shared link, not push-pull.
- Correction direction: do not check half-duplex at all; use the **IBUS protocol** as the evidence and decide open-drain at runtime per port. No compile-time UART macro (the user may bind IBUS to UART0, UART1 or the LP UART), and no half-duplex setting (the project has no CLI/MSP surface for it).
- Re-test with `rx` and require `ibus_servo` to increase on the same circuit after the fix.

#### Fix (2026-11-13)

- Evidence rule: the **IBUS protocol** is the open-drain evidence. IBUS is the
  shared single-wire bus in this project (RX + telemetry, or the ESC chain),
  so the TX pad must only pull low. No half-duplex setting is involved, and no
  compile-time port macro decides it.
- `main/uart/uart_manager.c`: `portIsIbus(identifier)` reads the runtime
  serial table (`portConfigGetSerialConfig` + `portConfigMaskProvider`) and
  returns true when that port's functionMask/provider is IBUS.
  `serialPlatformOpen()` uses it for UART0, UART1 and the LP UART, so the same
  firmware handles IBUS on any of them. The `TARGET_PORTx_OPEN_DRAIN` macros
  and the `commMode` gate are removed.
- `esp32c6/lp_uart_msp.c`: `lpMspInitPins()` takes the same `openDrain` flag
  and applies `gpio_od_enable()` to the LP TX pad; failure aborts the open
  instead of silently falling back to push-pull.
- Build verification: host tests 96/96; `FC_C6_GY87` builds at `0x97080`.
- Bench result: the channel stream returned after reconnecting the receiver's
  SERVO wire. The open-drain change is the correct IBUS electrical mode on the
  shared bus, not the cause of the original zero counter. CRSF remains
  push-pull because `portIsIbus()` is false for a CRSF port.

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
- There was no `ibusTelemetryType`/address-type table and no 4-byte measurement
  response path (fixed 2026-11-20; see the post-fix note below).
- Only voltage and airspeed were populated.

Feasible iNav-shaped implementation:

- one receiver/telemetry slave with the 16-entry address/type/value table;
- runtime `FUNCTION_TELEMETRY_IBUS` binding, not `TARGET_RC_SOURCE_IBUS`;
- call the telemetry refresh from the scheduler/telemetry slot;
- source values from attitude, position, battery, GNSS, armed state and flight mode;
- extend the response path to support 4-byte measurements;
- retire or remove the duplicate `ibus_protocol.c` sensor path.

Post-fix status (2026-11-20):

- `ibus_telemetry_type` is a persisted parameter (default 0, 0..255); bit7 is
  the iNav speed flag and bits 0..6 select the type branch.
- `main/bridge/ibus_telemetry.c` owns the iNav `SENSOR_ADDRESS_TYPE_LOOKUP`
  `{type,size,value}` rows and the `changeTypeIbusTelemetry()` size rules;
  types 0..8 match `telemetry/ibus.c:185-286`.
- ARMED/MODE, ACC_Z, CURRENT/FUEL, STATUS, ALT/ALT4, GALT/GALT4, HEADING,
  DIST, COG, GPS_STATUS, GPS_LAT/LON, GPS_LAT1/LON1/LAT2/LON2, SPE/SPEED,
  CLIMB, PRES and VSPEED are dispatched from project sources; missing sources
  write 0.  Type 4 address 11 and type 6 address 9 select VSPEED when the
  runtime `pitot_hardware` is MSP or a fresh HIL airspeed exists, else PRES
  (iNav telemetry/ibus.c:210-214,250-254).
- `GPS_LAT/GPS_LON/ALT4/GALT4` rows use size 4 (8-byte response).
- `test_ibus_telemetry` compares the type 0/3/5/7/8 rows against iNav and proves
  type 5 ARMED@2/MODE@3 and type 7/8 ARMED@9/MODE@15.
- Still open: real receiver/transmitter validation for non-default types,
  hardware capture of the iBUS poll cadence, and the duplicate
  `ibus_protocol.c` sensor path (not the active RX parser).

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

Resolution (2026-11-13): `nav_position_timeout` (U8, default 5, range 0..10 s)
is appended at the parameter-table tail.  N3 dead-reckons the horizontal
position for that window after the last valid fix, and N5 requests forced
emergency landing when it expires; the invented 30 s RTH -> LOITER rule is
removed.  See `components/n3-position.md` §4 and `components/n5-nav-fsm.md` §4.

Reference: iNav `src/main/navigation/navigation.c:4457-4481`,
`src/main/fc/fc_core.c:264-269`, `src/main/flight/failsafe.c:191-195`,
`src/main/fc/settings.yaml:2688-2692`.
Project evidence: `main/fc_main.c:640-658`, `main/fc_main.c:707`,
`main/protocol/msp/msp_fc.c:519-532`.

### HIL GPS and MSP airspeed correction (2026-11-08)

Symptom: HIL with RTH/WP configured still blocks arming; X-Plane GPS did not reach the navigation health check. MSP airspeed bridge could stay stale when the passive stream arrived on a non-first/changed MSP port.
Reference behavior: iNav fc_msp.c:3996-4030 parses the HITL GPS block; MSP serial dispatches sensor messages on every FUNCTION_MSP port; the bridge must not own a fixed sensor port.
Current implementation: HIL GPS is parsed and injected via gnssInjectFix(); mspSerialProcess() accepts the passive airspeed stream on any FUNCTION_MSP port; fcBridgeProcess() refreshes bridgeMspToCrsfProcess() unconditionally once per control cycle.
Evidence: host tests 85/85; focused tests named above; firmware build 0x8e600; synthetic board HIL GPS validated (`MSP_RAW_GPS` fix=3, satellites=11); bench hardware: virtual port 1 and LP both MSP; Configurator on LP; RX-only airspeed sensor on the other MSP port; both normal; X-Plane 12 HIL >1 h on 2026-11-08: navigation health no longer falsely blocks, launch assist effective, RTH effective, attitude closed loop normal, continuous run without a false HIL timeout.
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
- hardware: virtual port 1 and LP UART both MSP; Configurator on LP; RX-only MSP
  airspeed sensor on the other MSP port; both normal (2026-11-08).
  `TEST_EVIDENCE`: live `MSP2_COMMON_SERIAL_CONFIG` readback gives virtual port 1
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

## Remaining issues from the 2026-11-08 HIL run

Source: user report after the >1 h X-Plane 12 HIL run. Unless explicitly tagged
`TEST_EVIDENCE`, these are `USER_FACT` observations. Words such as "may",
"estimate" and "suspect" remain `UNKNOWN`; they are not root-cause findings.
No code fix is included in this record.

Provenance rule for this section: every claimed reference behavior must cite
the local iNav 8.0 tree (`/home/felix/Downloads/inav`, `project(INAV VERSION
8.0.0)`). If a behavior has no iNav source reference, it stays `UNKNOWN` and is
not promoted into a rule. A protocol-specific assumption is not evidence.

### OPEN-028 — Auto Tune state, indication and gain calculation

`USER_FACT`:

- Auto Tune can run without an OSD system message saying it is in progress.
- The user could not reliably restart Auto Tune; without an indicator it was
  also unclear whether a run was already active.

Current code:

- Pre-fix `osdSystemMessage()` mapped emergency landing, autoland and failsafe,
  but had no `BOXAUTOTUNE` branch (`main/osd/osd.c:424` onward). The
  `OSD_MESSAGES` item was rendered, but its source string could not report Auto
  Tune.
- `autotuneUpdateState()` starts only when `BOXAUTOTUNE`, airplane mode and
  armed are all true; leaving the box saves the accumulated gains and disables
  the state (`main/control/pid_autotune.c:179-204`).
- The gain update is fed from the roll/pitch/yaw rate controllers
  (`main/control/control.c:604-615`).

iNav reference:

- `osdGetSystemMessage()` emits `OSD_MSG_AUTOTUNE` and
  `OSD_MSG_AUTOTUNE_ACRO` for the active switch
  (`/home/felix/Downloads/inav/src/main/io/osd.c:5938-5941`).
- Fixed-wing autotune is part of the iNav PID path
  (`src/main/flight/pid_autotune.c:118-259`, called from
  `src/main/flight/pid.c:827-830` and
  `src/main/fc/fc_core.c:818-819`); compare the complete state transitions and
  gain math, not only the OSD string.

Static comparison (2026-11-09, `pid_autotune.c` vs iNav
`flight/pid_autotune.c`):

- constants match: FF 10..255, roll/pitch min 40 dps, yaw min 10 dps, max rate
  720, convergence 10%, sample interval 20 ms, 1000 samples, 250 minimum,
  5 s save period, FF multiplier 31;
- the state machine, 20 ms sample gate, moving-average accumulators, rate
  discovery (`FIXED` / `LIMIT` / `AUTO`), FF update and 5 s saved-gain restore
  match field by field; the enum order is `FIXED, LIMIT, AUTO`;
- the rate samples are fed from the same P+FF and measured rate the controller
  uses (`control.c` -> `autotuneFixedWingUpdate`), matching iNav
  `pid.c:829`;
- the invented MANUAL veto was removed (2026-11-09).  `autotuneUpdateState()`
  no longer forces the state off in `OUTPUT_MODE_MANUAL`; the state latches
  like iNav and the per-axis sample is skipped at the `control.c` call site
  (`pid.c:828-829`).  `test_pid_autotune` now asserts the latch instead of the
  veto.

`UNKNOWN`:

- whether the gain calculation is wrong (no code-level difference found in the
  static comparison);
- whether the run is actually restarting when the switch is toggled;
- whether the absence of a message is the only reason the state is unclear;
- `SWITCH TO ACRO` is omitted: this tree has no first-class iNav
  `FLIGHT_MODE(MANUAL_MODE)`, and `OUTPUT_MODE_MANUAL` also covers ACRO, so it
  is not a reliable manual-mode query.

Next verification: capture the Auto Tune switch, `STATE(AUTO_TUNE)`, OSD text,
saved gains and a before/after PID dump in HIL; compare the calculation with
iNav `pid.c`. Define a visible active state and an unambiguous restart action.

### OPEN-028 — parameter-mirror defect (2026-11-09)

`USER_FACT`: after several minutes of HIL flight, both the PIFF gains and the
rate parameters were unchanged.

Cause: `autotuneUpdateGains()` wrote `pidProfiles[].bank_fw[].FF` and
`controlRateProfiles[].stabilized.rates[]` only.  The CLI/Configurator read the
parameter table, and every later `set`/MSP write calls
`pidProfilesSyncGainsFromParams()` / `controlRateProfileParamsStore()`, which
copied the stale parameters back over the live arrays.  The tune was therefore
invisible and could be reverted by the next write.

Fix: `autotuneUpdateGains()` now mirrors the bank with
`pidProfilesGainsStoreToParam()` and the rates with
`controlRateProfileParamsLoad(rateIndex)` after `setControlRateProfile()`.

Scope correction (2026-11-09): a setting GET is read-only and HIL sends only
`MSP_SIMULATOR`, so no GET reverts the PG arrays.  Only an explicit
`set`/MSP write, a profile activation/reset, or `pidProfilesStorageBlob()`
(which syncs parameters -> PG before serialising) overwrites them.  Without
such a write the controller uses the tuned PG values even while the parameter
table is stale, so a zero control effect still requires
`STATE(AUTO_TUNE)`/`updateCount` evidence at the live bank, not the parameter
values.  The save-path case is real: without the mirror, saving after a run
would persist the stale parameters and lose the tune.

iNav basis: `autotuneUpdateGains()` writes the live `pidBankMutable()` and
`currentControlRateProfile` (`flight/pid_autotune.c:95-102`); `pidBankMutable()`
is `&pidProfileMutable()->bank_fw` (`flight/pid.c:1382-1384`), and settings/MSP
read those same PG fields (`fc/settings.c:250-254`) and persist the same PG
(`fc/config.c:380-381`).  iNav has no second store, so it needs no mirror.
This tree duplicates the values into the parameter table and syncs that table
back over the PG arrays on every `set` (`cli/console.c:3028-3031`,
`msp/msp_fc.c:712-718`); the mirror therefore reproduces the iNav-visible
result.  It is a declared adapter for the dual store, not a new behaviour; it
must be removed if the parameter table stops being authoritative.

Evidence: host `ctest` 85/85; `test_pid_autotune` 7/7 including
`test_updates_reach_the_parameter_mirror`; `FC_C6_GY87` build `0x90fa0`.

Diagnostic (2026-11-09): the `MSP_SIMULATOR` reply now rotates `debugIndex`
over `debug[0..7]` like iNav `fc_msp.c:4097-4108`, so the X-Plane plugin's
`debug[8]` graph shows: 0 `STATE(AUTO_TUNE)`, 1..3 accepted Auto Tune samples
r/p/y, 4..6 PIFF FF wire r/p/y, 7 the `(outputMode << 8) | bits` word.  The OSD
`(AUTOTUNE)` message does **not** prove the state: it is
`STATE(AIRPLANE) && isFwAutoModeActive(BOXAUTOTUNE)`, the box gate, matching
iNav `io/osd.c:5938-5941`.  The CLI `mode` lines (`auto_tune`,
`autotune_samples`) remain available on the bench but are not usable in flight:
CLI is an exclusive session and drops the MSP stream.

Still to verify: HIL `STATE(AUTO_TUNE)` and sample accumulation (the HIL entry
force-disarms, so ARM must be cycled low->high after the session starts; 250
qualifying samples at >50% stick are required before any gain changes).

### OPEN-028 — save-config stick gesture (2026-11-09)

iNav does not auto-save the Auto Tune result.  The documented sequence
(`inav/docs/Autotune - fixedwing.md:59`) is: leave AUTOTUNE, disarm, then hold
the save-config stick command.  iNav `rc_controls.c:338` defines that command
as `THR_LO + YAW_LO + PIT_LO + ROL_HI` (left stick bottom-left, right stick
bottom-right, the "outer eight") and calls `saveConfigAndNotify()`.

Implementation:

- `main/rc/stick_commands.c`, called from the control slot after
  `controlProcess()` so the arm state is current.
- 20 identical positions 20 ms apart (400 ms hold), evaluated at the 50 Hz
  gate, matching iNav's `rcDelayCommand == 20`; the command fires once per
  hold and is blocked while armed or in CLI.
- On fire: `storageSaveForce()` plus a `stick: save config ok|failed` log.
  There is no beeper on this board, so no iNav beep.
- Channel order is the canonical iNav AERT (roll/pitch/yaw/throttle); the save
  combo therefore reads roll `us[0]`, pitch `us[1]`, yaw `us[2]`, throttle
  `us[3]`.
- Thresholds are the iNav `min_check`/`max_check` settings
  (`fc/settings.yaml:675-687`), now exposed as parameters and read through
  `rxConfigMincheck()`/`rxConfigMaxcheck()`.  `rx_min_usec`/`rx_max_usec`
  remain the separate pulse-validity window (`settings.yaml:757-766`) and are
  never reused as stick-command thresholds.
- Only save-config is implemented.  iNav's other stick commands (arming,
  gyro/accel/mag calibration, profile selection) remain on their existing
  project paths or are not present.

Tests: `test_stick_commands` covers the 20-tick hold, repeat suppression,
armed/CLI blocking, invalid frames and a position change reset.

### OPEN-028 — IBUS address 3 is the flight-controller status word (2026-11-09)

iNav's default IBUS table gives address 3 the RPM type with
`IBUS_MEAS_VALUE_STATUS`; `dispatchMeasurementRequest()` packs
`mode1 + satellites*1000 + fix*100 + home*500 + HDOP*10`
(`telemetry/ibus_shared.c:231-245`).  The project bridge was writing throttle
percent there, so the receiver never saw flight mode, satellite count, fix or
home status.

Fix: `bridge/ibus_telemetry.c` now builds the status word from
`rcModesGetBoxMask()`, `failsafeGetState()`, `navGetMode()`, the GNSS fix and
the captured origin, using iNav's `flightModeToIBusTelemetryMode1` values
(`ibus_shared.c:145`).  `gnssGetFix()` is still queried when the fix is
invalid, so the satellite/fix fields are reported as `fix=1` like iNav
instead of dropping the whole word.

Tests: new `test_ibus_telemetry` covers ACRO/ANGLE/RTH mode values, failsafe
precedence, satellite/fix/home/HDOP packing and the no-fix case.  Host
`ctest` 87/87; `FC_C6_GY87` build 0x918f0.

### OPEN-028 — NAV mission boot load and altitude targets (2026-11-09)

`USER_FACT`: the two remaining checks were whether the waypoint list survives a
reboot and whether NAV WP / NAV RTH / loiter actually control altitude.  The
port follows iNav 8.0 rather than new local rules.

**Mission persistence**

- iNav stores the mission as the `PG_WAYPOINT_MISSION_STORAGE` PG array
  (`navigation.c:121`), copies live 1..15 into it and calls
  `saveConfigAndNotify()` (`navigation.c:3903-3917`), and loads it explicitly
  through `loadNonVolatileWaypointList()` (`:3855-3901`).
- On boot iNav loads only when `nav_wp_load_on_boot` is ON
  (`navigation.c:4798-4801`); default is OFF (`settings.yaml:2704-2708`).
- The project's id-58 storage block already matches the PG save/load semantics
  (`storage.c:204-207`, `mission.c:64-157`, MSP 18/19, CLI `wp load/save`).
  The missing piece was the boot call: `navInit()` now performs exactly the
  iNav conditional load.

**Altitude**

- iNav's fixed-wing altitude controller uses `posControl.desiredState.pos.z`
  (`navigation_fixedwing.c:138`); navigation writes it through
  `setDesiredPosition(..., NAV_POS_UPDATE_Z)`.
- NAV WP maps the waypoint `alt` to local Z
  (`navigation.c:3928-3971`) and ramps from the entry altitude to the waypoint
  altitude over the last 90% of the leg (`:1918-1940`).  At arrival,
  `nav_wp_enforce_altitude` (default 0) holds the WP until the altitude
  tolerance is met (`:1968-2033`).
- NAV RTH uses the RTH phase Z from `rthGetHomeTargetPosition()`
  (`navigation.c:2530-2590`, calls at `:1621`, `:1694`).
- Non-RTH loiter holds the altitude captured at entry; RTH loiter keeps the RTH
  target (`navigation.c:1234`, `:1694`).

Project changes:

- `navGetAltitudeTargetCm()` exposes the active state's desired Z.  `fc_main`
  now feeds it into `altitudeSetTarget()` for every NAV state, not just RTH.
- WP entry captures `wpInitialAltitude`/`wpInitialDistance`; `navUpdate()`
  computes the iNav linear Z profile and implements `nav_wp_enforce_altitude`.
- LOITER captures the entry altitude and keeps it; RTH loiter continues to use
  the RTH phase target.  `navEnterLoiter()` no longer discards altitude.
- Arrival uses `nav_wp_radius` (default 100 cm) and loiter geometry uses
  `nav_fw_loiter_radius` (default 7500 cm) instead of the previous hardcoded
  15 m / 50 m constants.

Tests: `test_nav` now covers the WP altitude ramp, the enforce-altitude hold,
loiter entry altitude, the `nav_wp_radius` setting and the boot load setting.
Host `ctest` 86/86; `FC_C6_GY87` build 0x917f0 (595952 bytes).  Flight/HIL
confirmation of WP/RTH/loiter altitude is still pending.

### OPEN-028 — HORIZON rate command was 10x low (2026-11-09)

`USER_FACT`: manual maneuvering is far faster than the rate Auto Tune detects in
HORIZON, and ANGLE pitch FF saturates easily even after the rate setting has
been driven very low.

Confirmed math error: `controlBuildStabSetpoint()` built the HORIZON raw rate
target with the angle map:

```c
pidRcCommandToAngle(stick, stabilized.rates[axis] * 10) * Q16_ONE / 10
```

`stabilized.rates[]` is in tens of deg/s and `pidRcCommandToAngle()` already
returns that value in deg/s here, so the trailing `/10` asked for **one tenth**
of the configured rate.  iNav uses a separate `pidRcCommandToRate()` for this
quantity (`flight/pid.c:438-442`); only `pidRcCommandToAngle()` is in
decidegrees.  At full stick this made HORIZON command `rate` instead of
`rate * 10` deg/s, so the aircraft flew slowly and Auto Tune's
`stickInput = |desired| / maxDesired` stayed around 0.1, below the default
`fw_autotune_min_stick` of 50.  HORIZON samples therefore rarely qualified and
rate discovery could not converge to a sensible rate.

Fix: add `pidRcCommandToRate(stick, rate)` (full stick = `rate * 10` deg/s) and
use it for `rawRollRateDps` / `rawPitchRateDps`.  Regression:
`test_rate_command_maps_full_stick_to_ten_times_the_rate` and
`test_piff_horizon_full_stick_uses_the_rate_command` (the latter observes the
live roll `rateSp` at full HORIZON stick).

Second deviation found in the same path: every Auto Tune gain mirror called
`controlLoadPidProfile()`, and `controlApplyPidTerms()` reset the PID state
through `controlConfigurePid()`.  With a 500 ms gain update that cleared the
integrator and the previous measurement ten times per second, unlike iNav's
`schedulePidGainsUpdate()` which only recomputes coefficients.  The periodic
transient made P+FF and the measured-rate lag larger, which feeds the FF target
upward.  Added `controlReloadPidGains()` (term cache only, no reset) and the
Auto Tune mirror now uses it; the resetting profile-switch path and the
MSP/CLI bank-write contract are unchanged.

Remaining ANGLE mechanism: iNav disables rate discovery in ANGLE by design, so
only FF is learned there.  If the angle loop's rate target is not achievable,
`FF_target = 31 * |P+FF| / |reached|` exceeds the current FF and the 255 clamp
is reached; that is the formula's behaviour, not a separate unit error.  With
the HORIZON rate fixed, the intended sequence is to fly Auto Tune in HORIZON
(with ANGLE off) long enough to discover a reachable rate, then use ANGLE for
the landing phase.

Flight verification (`USER_FACT`, 2026-11-09): with this build the HORIZON
behaviour no longer degrades over the run, the discovered performance matches
the airframe, and FF stays out of saturation.  Measured maxima were about
**80 deg/s roll** and **60 deg/s pitch**, which the user accepts as correct for
this model.

Verification: host `ctest` 86/86; `FC_C6_GY87` build 0x91350 (594768 bytes);
flashed and booted on `/dev/ttyACM0` (application hash verified).

Status: **closed** — the 10x HORIZON rate error and the 500 ms PID-state reset
were the causes; no further math change is planned without new evidence.

### OPEN-028 — mode, rate feedback and FF recurrence (2026-11-09)

- Mode model: `rc_modes.c:863-868` maps ANGLE/HORIZON to `OUTPUT_MODE_STAB` and
  everything else to `OUTPUT_MODE_MANUAL` (ACRO).  `control.c` runs the
  attitude/rate loop only for STAB/NAV, and the autotune sample gate excludes
  MANUAL.  ACRO therefore never samples, matching iNav `!MANUAL_MODE`.
- ANGLE vs HORIZON: `autotuneAngleMode()` is true in ANGLE only, and the rate
  discovery branch is skipped there; only FF is updated.  HORIZON is the
  assisted mode where rate discovery can run.  With only ANGLE configured,
  Rate cannot change by design.
- Only FF and Rate are written.  `autotuneUpdateGains()` writes
  `pidBank[axis].FF` and `stabilized.rates[axis]`; P/I/D are never touched.
  Rate is written only when rate discovery runs (HORIZON and
  `fw_autotune_rate_adjustment != FIXED`).  `LIMIT` never raises the initial
  rate, `AUTO` may go up to 720 dps, `FIXED` leaves the rate alone.
- Rate discovery is not the absolute airframe limit: it targets
  `fw_autotune_max_rate_deflection` (default 80%) of full PID authority.
  `rateFullStick = pidSumTarget / |P+FF| * |reached|`, then the rate moves by
  +/-10 dps per update within the LIMIT/AUTO bound.
- `reachedRate` is the measured gyro rate (`controlGyroToQ16(imu.g*)`, Q16
  dps), averaged over the accepted 20 ms samples; `desiredRate` is the
  angle-loop rate target.
- 500 is `PID_MIXER_FULL_AUTHORITY` (iNav `getPidSumLimit`), the P+FF clamp in
  the normalized mixer domain, not a stick value.  The local `pff` is clamped
  to the angle/rate limit and normalized to 500 by `pidItermToMixerUnits()`.
- FF recurrence: with `kFF = FF/31`,
  `FF_target = 31P/reached + (desired/reached) FF`.  If `reached < desired`
  the coefficient exceeds one and FF diverges to the 255 clamp; if
  `reached > desired` it converges to `31P/(reached-desired)`.  ANGLE disables
  rate discovery, so an unachievable ANGLE target makes FF run away by
  construction.  HORIZON lowers `desired` toward the achievable rate.
- FF is a gain, not a fixed full-stick offset: `FF_term = desired * FF/31`.
  The update uses `|P+FF|`, so it tunes the total output and does not subtract
  P.  At steady state the target is set by the airframe effectiveness
  (`total output / reached * 31`), largely independent of P; a larger P can
  inflate the measured numerator during maneuvers.  The commonly expected
  "raise P, lower FF" is not what this implementation computes.
- Unit chain: `kP' = kP*limit/500`, `pff' = pff*limit/500`, and
  `pidItermToMixerUnits()` multiplies back by `500/limit`; an integer sweep
  over wire 0..255, limits 10..90 deg and error +/-500 dps has a worst error of
  0.39/500 mixer units.  The FF input is iNav-equivalent; the angle-unit
  intermediate is an invented structure to remove in a controller refactor,
  not the cause of saturation.
- Real edge defect: `pidStateSetLimit()` rejects limits above
  `PID_TERM_LIMIT_Q16` (100).  `yaw_rate` can reach 180, so a value above 100
  sets the state limit to 0 and `pidItermToMixerUnits()` returns 0 for yaw
  (autotune yaw input frozen, not saturated).  Roll/pitch limits are at most
  90 deg and are accepted.
- OSD: `renderPidLine()` prints four `%3u` fields with no separator, so D and
  FF abut (D=25, FF=255 -> ` 25255`).  This is a formatting defect, not a
  calculation error; P/I do not change during Auto Tune.

### OPEN-029 — RTH pitch response and navigation quality

`USER_FACT`: HIL RTH returned home, but the pitch response looked unnatural and
unstable.

Resolved (2026-11-09): the pitch-rate feedback **ratio (scale)** was wrong, not
its sign.  With the corrected ratio the loop responds normally.  This is a
separate defect from the OPEN-036 sign contract.  Host `ctest` 85/85 and the
`FC_C6_GY87` build pass, and `USER_FACT` from HIL confirms the pitch response is
normal.  The earlier candidate list (navigation/estimator, default parameters,
user configuration, PID masking) is withdrawn as the cause of this symptom.

Current path: `fcApplyModeSwitch()` and `controlSlot()` select NAV/RTH
(`main/fc_main.c`), `main/nav/nav.c` builds the setpoint, and the fixed-wing
controller consumes it. The >1 h HIL run proved the path executes.

iNav evidence: the RTH state table is
`/home/felix/Downloads/inav/src/main/navigation/navigation.c:576-740`; RTH
parameters and defaults are `:132-181`; fixed-wing navigation/control is
`src/main/navigation/navigation_fixedwing.c` (pitch/throttle coupling at
`:594-602`, failsafe pitch at `:795`). These are the comparison points for the
setpoint and pitch response.

RTH altitude flow (host-tested, 2026-11-08): `main/nav/nav.c` now owns the
INITIALIZE -> CLIMB/HEAD_HOME -> home LOITER/LANDING sequence
(`navigation.c:1425-1697`) and exposes the altitude target through
`navRthGetAltitudeTarget()`. `fc_main.c` consumes that API instead of latching
a local `AT_LEAST` value. Implemented iNav settings (`settings.yaml:2825-2915`):
`nav_rth_alt_mode` CURRENT/EXTRA/FIXED/MAX/AT_LEAST,
`nav_rth_climb_first` OFF/ON/ON_FW_SPIRAL,
`nav_rth_climb_first_stage_mode` AT_LEAST/EXTRA,
`nav_rth_climb_first_stage_altitude`, `nav_rth_home_altitude`,
`nav_rth_use_linear_descent` + `nav_rth_linear_descent_start_distance`, and
`nav_rth_allow_landing` NEVER/ALWAYS/FS_ONLY. The appended block is the local
PG 2028 `nav_rth` group. `nav_rth_alt_control_override` and
`nav_rth_abort_threshold` are stored for Configurator parity but are not acted
on.

Documented deviation: iNav's `NAV_STATE_RTH_LANDING` autoland/descent-rate and
landing-detector sequence (`navigation.c:1699-1783`) is not representable in
this tree. When the landing gate allows a landing, the new LANDING phase
instead targets home altitude (0 cm) through the existing altitude-hold loop;
`nav_rth_allow_landing=NEVER` holds the home-loiter altitude
(`nav_rth_home_altitude`, or the final enroute altitude when 0). The host tests
`test_nav` cover every altitude mode, both climb-first states, both stage
modes, home altitude, the landing gate and linear descent. With
`nav_rth_linear_descent_start_distance > 0` the target descends linearly from
the enroute altitude at that distance to home altitude, rather than iNav's
`rthFinalAltitude` switch plus proportional interpolation
(`navigation.c:1600-1616`, `:2548-2558`).

Next verification: high-rate HIL log of NAV mode, target bearing/distance,
cross-track, altitude target, estimator validity, attitude, pitch setpoint,
pitch rate and pitch output; dump `fw_*` navigation parameters; compare the
navigation math with iNav `navigation.c` and the fixed-wing position/altitude
controllers. Do not tune PIDs to hide a navigation error before that comparison.

### OPEN-030 — Configurator Mission Controller and waypoint planning

`USER_FACT`: iNav Configurator cannot open Mission Controller; waypoint
planning is therefore not testable in HIL.

Confirmed root cause (2026-11-08): Configurator `mission_control` starts with
`mspHelper.loadFwApproach` (`tabs/mission_control.js:97`), which reads
`MSP2_INAV_FW_APPROACH` 0x204A for indices 0..16 before it loads waypoints. The
project command table had no 0x204A/0x204B, so the chain stopped before
`MSP_WP_GETINFO`/`MSP_WP`.

Resolution (host-tested): `MSP2_INAV_FW_APPROACH` and
`MSP2_INAV_SET_FW_APPROACH` are implemented in `main/protocol/msp/msp_fc.c`
with iNav's 15-byte field order; `FW_AUTOLAND_APPROACH_COUNT` is 17, safehome
slots 0..7 return zero (no safehome store), and mission slots 8..16 reach
`fwAutolandSetApproach()`. `MSP_WP`/`MSP_SET_WP`/load/save/getinfo are unchanged.
The test drives the Configurator's read-0..16 -> SET -> read-back sequence.

Next verification: live Configurator Mission Controller open/load/save/reload,
then a HIL waypoint mission. Host tests are not evidence that the GUI chain is
fully live.

Mission-action follow-up (2026-11-13): the previous `nav.c` treated every
waypoint as a geographic target, so HOLD_TIME/JUMP/RTH/SET_HEAD/SET_POI were
silently flown as normal points.  They now follow iNav 8.0
`navigation/navigation.c:1857-1910` (PRE_ACTION), `:1940-2000`
(REACHED/HOLD_TIME), `:2826-2835` (JUMP) and `:2852-2875` (passed-by
`isWaypointReached`).  The volatile jump counter lives in nav state because
project `p3` is the user-flag field.  HIL still needs a mission containing each
action.

### OPEN-031 — CLI on UART MSP ports

`USER_FACT`: CLI currently works only on the USB VCP/JTAG console, not on the
third-UART or LP MSP ports.

Current code: `consoleProcess()` reads `halConsoleRead()` and writes
`halConsoleWrite()` (`main/cli/console.c:4324-4336`, `:4386` onward), and it is
called only from the control slot (`main/fc_main.c:859`). The UART MSP path is
`mspSerialProcess()`/`mspSerialProcessOnePort()`; it does not route text CLI
bytes into the console state machine.

iNav behavior: `mspSerialProcessReceivedCommand()` schedules
`MSP_PENDING_CLI`, then `mspProcessPendingRequest()` calls
`cliEnter(mspPort->port)` on that MSP port
(`/home/felix/Downloads/inav/src/main/msp/msp_serial.c:460`). In other words,
iNav’s CLI is not VCP-only.

Resolution (host-tested): every runtime `PORT_FUNCTION_MSP` port can enter the
single CLI session with `#`; the selected UART owns CLI input/output, its MSP
parser is disabled until reboot, and other MSP ports keep processing. The USB
console path remains unchanged. The implementation is in
`main/cli/console.*` and `main/protocol/msp/msp_serial.c`; board validation is
still pending.

### OPEN-032 — IBUS telemetry loss and low update rate

`USER_FACT`: IBUS telemetry frequently reports sensor loss, and the visible
update rate is too low.

Current code: `telemetrySlot()` runs at `FC_TELEMETRY_HZ` (100 Hz) and calls
`ibusTelemetryProcess()` (`main/fc_main.c:110`, `:927-945`);
`ibusTelemetryProcess()` refreshes all 16 measurement values
(`main/bridge/ibus_telemetry.c:197-223`); `ibus_slave.c` answers discovery,
type and measurement requests. A refresh rate in the FC does not guarantee the
receiver polling cadence or that every address/type is accepted.

`UNKNOWN`: which values are lost, whether the receiver polls all addresses, the
actual request/response interval, and whether a value is zeroed by a missing
source rather than by link loss.

iNav evidence: `src/main/telemetry/ibus.c:187-318` selects the address/type map
and enables/disable/reschedules `TASK_TELEMETRY`; `ibus_shared.c:200-240`
implements the measurement value mapping. Compare request/response cadence and
the 4-byte measurement path, not just the FC refresh rate.

Rate resolution (host/build-tested, 2026-11-08): a dedicated `ibus-service`
scheduler task runs at 1000 Hz (scheduler maximum) and calls `rxServiceIbus()`,
which pumps the IBUS slave parser/requests without republishing channels.
iNav reschedules `TASK_TELEMETRY` to 500 us for IBUS; the project scheduler
cannot reach 2 kHz, so 1 kHz is the closest supported cadence.

Next verification: capture raw IBUS request/response frames with timestamps over
at least several minutes; identify the lost addresses and intervals; compare the
address/type/value table and scheduling with iNav `ibus.c`/`ibus_shared.c`;
then repeat with the real receiver. Do not raise the FC refresh rate further
before the receiver polling rate is known.

### OPEN-033 — Real-sensor / Configurator failures

These are separate observations. A single scaling bug is not assumed.

#### OPEN-033a — Accelerometer calibration does not finish

`USER_FACT`: the Configurator six-face accelerometer calibration never
completes.

Current path: `MSP_ACC_CALIBRATION` starts `calibStart(CALIB_ACCEL)` and ACKs
(`main/protocol/msp/msp_fc.c:4648-4670`); the Configurator polls
`MSP_CALIBRATION_DATA` for the face bitmap; `calibProcess()` advances the state.
The start can fail when no IMU sample exists, the IMU is not stationary, or a
run is already busy (`main/sensors/calibration.c:580-630`).

iNav evidence: `MSP_ACC_CALIBRATION` and `MSP_CALIBRATION_DATA` are
`src/main/fc/fc_msp.c:2591-2596` and `:1389`; the six-face state machine is
`src/main/sensors/acceleration.c:365-508`, including `saveConfigAndNotify()`
only after all six orientations solve (`:506-508`).

Next verification: capture the `MSP_ACC_CALIBRATION` ACK, each
`MSP_CALIBRATION_DATA` face mask, `calibGetState()` and `calibLastReason()` on
the board. Compare with iNav `fc_msp.c:2591-2601` and the iNav acceleration
calibration state machine. Do not infer a scale error from an unfinished flow.

**Resolution (2026-11-10, host-tested):** the six-face flow now follows iNav
8.0 `accStartCalibration()` (`src/main/sensors/acceleration.c:358-512`):
`getPrimaryAxisIndex()` face detection with the `/1.5` tolerance, a 500 ms
`zeroCalibrationStartV()` window per face (`sensors/sensors.h:45`), a 5% of 1 g
standard-deviation limit with `allowFailure=true`, no motion gate, a +Z start
that clears all faces and the calibrated state (top-up), and a repeated start
accepted while a run is active. The offset/scale solve uses iNav's Gauss LR
(`common/calibration.c:25-110`, `common/maths.c:392-535`).
`MSP_CALIBRATION_DATA` byte 0 now uses the per-face
`accGetCalibrationAxisFlags()` bitMap `{0,1,3,5,2,4}`;
`MSP_ACC_CALIBRATION` has the armed guard and no payload length gate;
`MSP_STATUS_EX` byte 15 carries the face mask. The beeper is omitted because
the project has no beeper subsystem (the same omission as battery beeps).
Tested: `test_calibration` 29/29, `test_msp_fc` 272/272, full `ctest` 89/89;
`FC_C6_GY87` build 599072 B (`0x92420`), `FC_S3_GY87` build 576464 B
(`0x8cbd0`). Bench-pending: the physical six-face run, the Configurator GUI
flow and all runtime behaviour; nothing was flashed.

#### OPEN-033b — Magnetometer calibration is not saved

`USER_FACT`: magnetometer calibration is performed but is not persisted.

Current path: `completeMagCalibration()` copies the fitted offsets/matrix and
calls `magCalibStoreParams()` (`main/sensors/calibration.c:355-372`);
`magCalibStoreParams()` writes the parameter table (`main/sensors/mag_cal.c`).
A successful in-RAM calibration is not proof that the values reached storage or
that a reboot reloads them.

iNav evidence: `MSP_MAG_CALIBRATION` is `src/main/fc/fc_msp.c:2598-2600`; the
compass calibration writes `magZero`/`magGain` and calls
`saveConfigAndNotify()` at `src/main/sensors/compass.c:440-456`. Persistence is
part of the reference behavior, not an optional add-on.

Next verification: read `compass`/mag parameters before and after calibration,
send `MSP_EEPROM_WRITE`, reboot, and read them again; also inspect the
Configurator’s save/reboot sequence. Compare with iNav `fc_msp.c:2598-2601` and
its compass calibration persistence.

**Resolution (2026-11-10, host-tested):** magnetometer calibration now follows
iNav `CALIBRATE_MAG` (`src/main/sensors/compass.c:360-470`,
`src/main/fc/fc_msp.c:2598-2602`): a 30 s window (iNav default
`mag_calibration_time`, `settings.yaml:606-611`; kept as a fixed default, no new
parameter), the 8-degree rotation gate
`avgMag > 0.01 && diffMag / avgMag > 0.14^2`, the Gauss LR offset solve,
`magGain = ABS(deviation - zero)`, 1024 unity, raw `magzero_*`/`maggain_*`
persistence, `MSP_CALIBRATION_DATA` reporting the raw zero/gain, the neutral
rule (zero 0 plus 1024 gains means not calibrated), and persistence on
completion through the existing C1/C2 path.
Tested: `test_mag_cal` 13/13, full `ctest` 89/89; `FC_C6_GY87` build 599072 B,
`FC_S3_GY87` build 576464 B. Bench-pending: a physical magnetometer run; the
bench has no magnetometer configured per `acceptance.yaml` V3-4. Nothing was
flashed.

#### OPEN-033c — Barometer response is barely visible

`USER_FACT`: barometer readings change only a tiny amount, and blowing on the
sensor does not produce an obvious change in the Configurator Sensor page.
A scaling error is suspected but not established.

Current code: `MSP_ALTITUDE` explicitly reports zero for the barometric-altitude
field because the local baro sample carries pressure only
(`main/protocol/msp/msp_fc.c:2841-2860`); the sensor-bus sample path is
`main/sensors/sensor_bus.c:1013`. If the Configurator’s sensor page uses that
field, it cannot show a live barometric altitude even when the pressure sensor
is working.

iNav evidence: `MSP_ALTITUDE` writes `baroGetLatestAltitude()`
(`src/main/fc/fc_msp.c:634-643`), whose value is
`pressureToAltitude(pressure) - baroGroundAltitude`
(`src/main/sensors/barometer.c:323-335`). `MSP2_SENSOR_BAROMETER` (`0x1F05`) is
handled at `fc_msp.c:4194`. Compare the exact field the Configurator polls.

Resolution (host-tested): `main/sensors/barometer.c` is the iNav
`sensors/barometer.c` service.  `sensorBus` feeds every raw sample through
`baroUpdate()`, `baroStartCalibration()` opens the 2000 ms ground window, and
`baroCalculateAltitude()` applies the iNav ISA relation relative to
`baroGroundAltitude`.  `main/protocol/msp/msp_fc.c::writeAltitude()` calls
`baroGetLatestAltitude()` directly for the MSP_ALTITUDE barometer-altitude
word, exactly as `fc_msp.c:638` does; the absolute-ISA `baro_altitude.h`
accessor is removed.  Live Configurator scaling and board pressure response
remain to be captured.

#### OPEN-033d — Airspeed noise and low-pass filtering (blocked on raw data)

`USER_FACT`: airspeed readings fluctuate significantly.

Current code stores the raw differential pressure from each
`MSP2_SENSOR_AIRSPEED` frame and derives airspeed from it; there is no PT1/low-
pass stage in `main/protocol/msp/msp_sensor.c`. iNav evidence: the PT1 filter is
applied to pitot pressure at `src/main/sensors/pitotmeter.c:266`, the estimate
is produced by `getAirspeedEstimate()` at `:298`, and
`MSP2_INAV_AIR_SPEED` exports it at `src/main/fc/fc_msp.c:1526-1528`.

`UNKNOWN`: whether the fluctuation is pressure-sensor noise, timestamp jitter,
zero-calibration drift or the expected Bernoulli amplification near zero
airspeed.

Recommendation to evaluate, not a committed change: add the iNav-style PT1
filter on differential pressure and retest zero stability plus step response.
Do not filter before measuring the raw noise and the calibration residual; a
filter adds lag and must not hide a bad zero.

**Resolution (2026-11-10, host-tested):** the iNav PT1 is implemented
(`src/main/sensors/pitotmeter.c:73-74,213,253-271`,
`src/main/common/filter.c:86-91`): cutoff `pitot_lpf_milli_hz` default 350 mHz
as a constant, recurrence `state += dt/(RC+dt)*(input-state)` on the
differential pressure at the 100 Hz `bridgeMspToCrsfProcess()` path, applied
only after the existing zero calibration. The HIL pressure bypass is unchanged.
`pitot_scale` and iNav's retain-last-value behavior remain open: the project
still zeroes the airspeed after 500 ms without a fresh sample. Tested:
`test_msp_sensor_pt1_filters_after_calibration` plus the updated bridge/serial
convergence tests, full `ctest` 89/89; `FC_C6_GY87` build 599072 B,
`FC_S3_GY87` build 576464 B. No hardware capture; nothing was flashed.

### OPEN-034 — Failsafe causal chain and RTH source precedence

`USER_FACT`: with an RC-mode RTH selection and a confirmed failsafe in play, the
two paths look like they conflict rather than compose. The correct model is a
three-level causal chain, not one boolean and not two mutually exclusive modes:

1. **Who triggered the failsafe?**
   - Physical receiver/link absence: no valid frames for the protocol timeout.
   - Receiver-reported failsafe: the receiver asserts a protocol failsafe flag
     or a defined failsafe channel condition, while the physical link may still
     carry frames.
   Both end as a failed RC state, but they are different causes and need
   different evidence.

   Protocol differences:
   - **SBUS** has receiver flags for frame lost/failsafe; the FC can receive a
     frame that is explicitly marked failsafe.
   - **IBUS has no air-link status in the frame stream.** It can expose signal
     strength and a receiver failsafe decision only through RSSI/failsafe
     channel conventions; with no such convention the FC falls back to the
     no-valid-frame timeout. A valid IBUS frame is not by itself proof that the
     RF link is healthy.
   - CRSF carries link statistics/quality separately from channel frames.

2. **What does the FC do after failsafe?**
   - It selects exactly one configured `failsafe_procedure`:
     `AUTO_LANDING`, `DROP_IT`, `RTH` or `NONE` (plus the minimum-distance
     alternate procedure where iNav applies it).
   - The procedure is the decision; the RC mode that was selected before the
     failsafe is not the procedure.

3. **Who requests RTH?**
   - The pilot can select RC-mode RTH on a channel.
   - A confirmed failsafe can independently request RTH by procedure.
   - Both may converge on NAV/RTH, but the requester/source must remain
     distinguishable for precedence, OSD, recovery and logging.

Expected layering:

- RC-mode RTH works normally with no failsafe active.
- A later failsafe executes the configured procedure; it may override the
  current mode, but it must not reinterpret RC-mode RTH as the failsafe
  procedure or require the pilot to select `BOXFAILSAFE` to “arm” RTH.
- If both RTH sources are active, the output owner is deterministic and
  recorded; the other source is not silently discarded.

Current implementation points that can produce the observed conflict:

- `failsafeRequest_t` carries only `rcLost`, `imuUnhealthy` and `navFault`
  (`main/rc/failsafe.h:82-86`); it has no trigger-source tag, so “physical link
  absent” and “receiver-reported failsafe” collapse into one request.
- `RX_FRAME_FAILSAFE` is also a single status bit. iNav maps receiver frame
  status at `rx.c:553-565`; SBUS emits the flag from the receiver frame
  (`sbus_channels.c:77` and `:123`), while iNav's IBUS parser returns only
  `RX_FRAME_COMPLETE`/`RX_FRAME_PENDING` and has no IBUS-specific failsafe bit
  (`ibus.c:175-196`). That is not an IBUS-only gap: iNav's generic path rejects
  invalid receiver pulse values for every serial protocol through
  `isRxPulseValid()` (`rx.c:237-240`) and `MAX_INVALID_RX_PULSE_TIME`
  (`rx.c:715-725`), independent of protocol.
- RX-side resolution (host-tested, 2026-11-08): `main/rx/rx.c` now applies the
  generic `rx_min_usec`/`rx_max_usec` window, holds the last good pulse for
  300 ms, and invalidates only the first four channels after expiry. The
  protocol readers (`rx_ibus.c`, `rx_crsf.c`, `rx_sbus.c`) preserve
  out-of-range pulses instead of clamping them before validity. This is the
  iNav generic path, not an IBUS-specific rule.
- Remaining RX/source gap: the request still has no trigger-source tag, so
  “physical link absent” and “receiver-reported failsafe” are not distinguishable
  above the RX boundary.
- Procedure dispatch resolution (host-tested, 2026-11-08): `main/rc/failsafe.c`
  now latches the configured procedure at `LINK_LOST -> FAILSAFE` (iNav
  `failsafeSetActiveProcedure()`, `flight/failsafe.c:234-236`) and exposes it
  through `failsafeGetActiveProcedure()` / `failsafeProcedureActive()`.
  `main/fc_main.c` dispatches by procedure: `AUTO_LANDING` requests forced
  emergency landing and selects NAV, `RTH` forces NAV RTH, `DROP_IT` selects
  MANUAL/neutral pulses, `NONE` leaves the mode alone. `main/control/control.c`
  and `main/rc/rc_output.c` use the same procedure values instead of treating
  every active failsafe as RTH.
- RTH requester resolution (host-tested, 2026-11-08): `failsafeResolveNavOwner()`
  records the NAV owner. A confirmed failsafe `RTH` or `AUTO_LANDING` owns NAV
  and takes precedence over a simultaneous `BOXNAVRTH`; `DROP_IT` never owns
  NAV; `NONE` does not take control. RC-mode RTH therefore works with no
  failsafe, and a later confirmed failsafe RTH owns the output deterministically.
- `NONE` deviation: iNav replays the last good RC command
  (`failsafeApplyControlInput()`, `flight/failsafe.c:263-282`). This output model
  has no held-RC replay path, so after confirmation `rcOutputProcess()` holds
  the last written pulses and arm state instead of emitting new safe pulses,
  disarming, or entering RTH. Because the required `LINK_LOST` hold already
  writes safe output during the confirmation window, the held state can be the
  safe-pulse state rather than the pre-loss flight inputs. Replaying the last
  good RC command is the remaining missing piece; see
  `docs/fc/components/o4-failsafe.md`.
- `rssi_channel` is an RSSI source in iNav (`rx.c:858-859`), not a failsafe
  trigger. iNav's `failsafe_channel`/`failsafe_min`/`failsafe_max` are guarded
  by `USE_MULTI_RX` (`settings.yaml:786-806`) and used for multi-receiver
  takeover (`rx.c:741`); they are not a primary receiver failsafe setting. Do
  not invent a primary meaning for them.
- The current project exposes `rssi_channel` but does not consume it in the RX
  path; its only `failsafe_channel` field is `failsafe_channel_rx2`, used for
  backup-instance takeover (`main/rx/rx.c:485-493`,
  `main/config/param_defaults.c:299-309`). Primary receiver failsafe output is
  therefore not modeled at all.
- `failsafeProcedure_e` already has all four iNav values
  (`main/rc/failsafe.h:58-63`).
- `failsafeNavigationActive()` intentionally remains the RTH-only query; the
  procedure dispatcher now uses `failsafeProcedureActive(FAILSAFE_PROCEDURE_*)`
  for the other three cases. Minimum-distance alternate procedure selection and
  the stick-motion recovery gate are still not implemented.
- Pre-fix `fc_main.c` had only the `AUTO_LANDING` branch and no
  `DROP_IT`/`NONE` procedure branch; the post-fix dispatcher handles all four.
- Pre-fix `s_failsafeNavActive` was a bool with no recorded requester. The
  post-fix `failsafeResolveNavOwner()` records a confirmed failsafe
  RTH/AUTO_LANDING owner over a simultaneous `BOXNAVRTH`.
- `BOXFAILSAFE` is currently an arming blocker in this tree
  (`main/fc_main.c:528-532`, `main/rc/rc_output.c:650`); it does not select a
  failsafe procedure by itself. Do not treat "FAILSAFE mode" and
  `failsafe_procedure` as the same setting.
- Remaining contract gap: `failsafe_off_delay`,
  `failsafe_throttle_low_delay`, fixed-wing landing attitude,
  `failsafe_stick_motion_threshold`, `failsafe_min_distance` and
  `failsafe_min_distance_procedure` are stored but not executed
  (`docs/fc/components/o4-failsafe.md:25-32`). In particular, the
  minimum-distance alternate procedure is not selected, and the stick-motion
  recovery gate is absent. The four primary procedures are now dispatched.

iNav reference for the generic receiver path:

- `RX_FRAME_FAILSAFE` is a receiver frame-status bit (`src/main/rx/rx.h:61`).
- iNav maps it and the “no complete frame” state at `src/main/rx/rx.c:553-565`.
- Generic invalid-pulse/expiry handling is `isRxPulseValid()`
  (`src/main/rx/rx.c:237-240`) and `MAX_INVALID_RX_PULSE_TIME`
  (`:715-725`); it is protocol-independent.
- IBUS frame status has no failsafe bit (`src/main/rx/ibus.c:175-196`);
  SBUS reports its receiver flags through `src/main/rx/sbus_channels.c:77` and
  `:123`.
- `rssi_channel` is RSSI input (`src/main/rx/rx.c:858-859`);
  `failsafe_channel`/`failsafe_min`/`failsafe_max` are `USE_MULTI_RX`
  multi-receiver fields (`src/main/fc/settings.yaml:786-806`,
  `src/main/rx/rx.c:741`), not a primary receiver failsafe setting.
- Receiver-side failsafe output configuration is external to IBUS/SBUS; the FC
  sees its result as frame status and/or invalid pulse values. It must not
  invent a protocol-specific “IBUS failsafe channel”.

iNav reference for the procedure layer: the procedure logic table is
`/home/felix/Downloads/inav/src/main/flight/failsafe.c:103-145`; the confirmed
activation/control sequence is `:460-495`. The project document
`docs/fc/components/o4-failsafe.md:25` already admits that only the
`AUTO_LANDING` output is executed, which is incomplete for the configured
procedure set.

`UNKNOWN`: whether the visible conflict is output ownership, mode selection,
OSD display, or all three; no single root cause is asserted yet.

Next verification: in HIL, hold `BOXNAVRTH` on and off, then force RC loss with
each of the four `failsafe_procedure` values. Log `BOXNAVRTH`, `BOXFAILSAFE`,
`failsafeGetState()`, `s_failsafeConfig.failsafe_procedure`, output mode, NAV
mode, arm state, OSD message and pulses. Required invariant: RC-mode RTH works
with no failsafe; confirmed failsafe executes exactly the configured procedure;
`NONE` does not accidentally become RTH or a safe-pulse override; `DROP_IT`
does not become a landing/RTH path.

### OPEN-035 — Calibration state conflated with parameter-range validity

`USER_FACT`: the accelerometer calibration flow can report completion while
`MSP_CALIBRATION_DATA` still contains the neutral defaults.

Observed board response (uncalibrated, 2026-11-08):

```text
3f 00 00 00 00 00 00 00 10 00 10 00 10
00 00 00 00 00 00 00 00
00 10 00 10 00 10
```

Decoded by the iNav 27-byte layout:

- axis flags `0x3F` (all six)
- accel zero `0, 0, 0`
- accel gain `4096, 4096, 4096` (little-endian `00 10`)
- mag zero `0, 0, 0`
- opflow scale `0`
- mag gain `4096, 4096, 4096`

The neutral transform is `corrected = raw`; `0x3F` therefore cannot be used as
proof that six-face calibration ran.

Local cause:

- `main/sensors/calibration.c:457-520`: `calibLoadParams()` treats every
  readable, in-range `accel_ofs_*` and `accel_scale_*` value as
  `CALIB_VALID_ACCEL`; the compiled defaults are in range.
- `main/sensors/calibration.c:727-742`: `calibAccelFaceMask()` returns `0x3F`
  whenever `CALIB_VALID_ACCEL` is set, not when a calibration event completed.
- `main/sensors/calibration.h:36-41`: the valid mask also covers the
  gyro/accel groups; there is no separate persisted calibration-complete bit.
- The defaults are `accel_ofs_*=0`, `accel_scale_*=32767`
  (`main/config/param_defaults.c:50-58`); mapped to the MSP wire they are zero
  offset and `4096` gain.

iNav reference:

- `src/main/sensors/acceleration.c:324-339`: `accGetCalibrationAxisFlags()`
  returns `0x3F` from `STATE(ACCELEROMETER_CALIBRATED)`; otherwise it reports
  per-face progress.
- `src/main/fc/fc_msp.c:1389-1424`: `MSP_CALIBRATION_DATA` writes the axis
  flags, zero/gain values and mag fields; the wire fields are the same, but the
  flags are state-driven, not range-driven.
- `src/main/sensors/acceleration.c:652-661`: `accSetCalibrationValues()` is
  the state source after a load.  It *disables*
  `STATE(ACCELEROMETER_CALIBRATED)` when the stored trim is exactly neutral
  (`accZero == 0` and `accGain == 4096`); there is no separate persisted
  calibrated flag.  The state is therefore derived from the stored values,
  but neutral means not calibrated, which is the rule this firmware lacked.

Acceptance gate for a fix:

- fresh defaults report axis flags `0` and neutral values;
- a real six-face run reports `0x3F` and the fitted zero/gain;
- the calibrated state and values survive `save`, reboot and mission load;
- defaults/reset clears the calibrated state but does not erase unrelated
  parameters;
- host tests must cover both the uncalibrated-default and calibrated states,
  and `MSP_CALIBRATION_DATA` must agree with `calibGetState()`.

Fix (2026-11-09, host-tested): `calibLoadParams()` marks the accel group
calibrated only when the stored trim is non-neutral;
`calibSetAccelCalibration()` re-evaluates the neutral rule after a write while
still storing the written values; `calibAccelFaceMask()` reports partial-run
faces with the iNav wire bit order (`0x01, 0x02, 0x04, 0x10, 0x08, 0x20` for
this module's +Z, -Z, +Y, -Y, +X, -X face order).  Host evidence:
`test_calibration` 20 cases (`test_neutral_defaults_are_not_reported_as_calibrated`,
`test_msp_neutral_write_clears_calibration_state`), full ctest 85/85,
`FC_C6_GY87` build `0x90fa0`.  Board evidence after flashing `/dev/ttyACM0`
(2026-11-09): neutral defaults return flags `00` and the neutral values; an
18-byte `MSP_SET_CALIBRATION_DATA` with offset X 100 returns flags `3f` and
`64 00`; a neutral 18-byte write stores the values and returns `00` again.  A
physical six-face calibration run is still pending.

### OPEN-036 — HIL pitch sign mismatch (2026-11-09)

`USER_FACT`: in X-Plane HIL, engaging RTH makes the aircraft pitch nose-down
instead of climbing.

`TEST_EVIDENCE` (plugin contract, `/tmp/opencode/hitl/src/simData.cpp`):

- `:318-320`: the truth frame sends `data.pitch = -theta * 10`, with the plugin
  comment "expected by inav: ... nose up - negative pitch";
- `:335-337`: `gyro_y = -gyro_y * 16` and `gyro_z = -gyro_z * 16`;
- `:160-166`: X-Plane controls are written as `-(control_pitch / 500.0f)` and
  `-(control_yaw / 500.0f)`.

`TEST_EVIDENCE` (iNav flight convention): iNav `attitude.values.pitch` and
`rcCommand[PITCH]` are positive nose-down (`flight/imu.c:555-568`,
`fc_core.c:391-392`). The project now uses that convention for every internal
flight value, while `quatToEuler()` keeps the project nose-up Euler helper and
the snapshot negates only at the estimator boundary
(`docs/fc/02-coordinate-and-units.md` §2.1).

Root cause: `main/protocol/msp/msp_fc.c` stored the plugin's iNav truth pitch
unchanged while the internal snapshot still used the project nose-up sign, so a
plugin nose-up report became internal nose-down. That produced positive feedback
and the reported RTH nose-down behaviour.

The first fix also inverted the HIL stabilized control reply. `USER_FACT`: after
that change the transmitter elevator input in HIL was reversed, and setting the
elevator servo output rate to -100% did not fix it. HIL does not use the servo
mixer or PWM: the reply reads `INPUT_STABILIZED_PITCH` directly, so no servo
`rate` can change it. The reply inversion was over-reach and has been reverted.
With the A2 migration `INPUT_STABILIZED_PITCH` is iNav nose-down, exactly the
domain iNav sends at `fc_msp.c:4085-4089`, so the reply is now direct and does
not flip the manual elevator.

Fix (A2 migration, whole sign contract):

- `main/attitude/attitude.c` + `.h`: `publishSnapshot()` and
  `publishInvalidSnapshot()` negate the quaternion pitch; `publishTruthSnapshot()`
  stores the iNav truth pitch directly and rebuilds `quatFromEuler()` with the
  negated pitch; `attitudePitchToInavCdeg()` / `attitudePitchFromInavCdeg()` are
  identity compatibility helpers;
- `main/control/control.c` + `pid.c`: project gyro maps to iNav rates with
  `pitchRate = -gy`, `yawRate = -gz`; `pidLevelComputeTarget()` subtracts the
  positive-up level trim; `controlSetpoint_t.pitchDeg` is nose-down;
- `main/fc/input_table.c`: manual yaw is negated
  (`INPUT_STABILIZED_YAW = -inputStickToDomain(axis[2])`), matching
  `fc_core.c:392`;
- `main/fc_main.c` + `main/nav/nav.c`: climb, launch and autoland pitch
  setpoints are negated at the boundary; `failsafe_fw_pitch_angle`
  (positive-dive) is written directly;
- `main/protocol/msp/msp_fc.c`: HIL truth and HIL control pitch are direct;
  HIL accel Y and gyro Y/Z are negated to the unchanged project sensor frame;
  `MSP_RAW_IMU` divides accel counts by 4 and gyro counts by 16 and negates
  `ay`, `gy`, `gz`; `MSP_COMP_GPS` direction is whole degrees;
- `main/telemetry/crsf_telem.c` + `main/fc_main.c`: MSP/OSD/CRSF export the
  snapshot pitch directly.

Tests updated or added:

- `test_attitude`: snapshot pitch is `-quatToEuler()` pitch, HIL truth is
  direct, and the boundary helpers are identity;
- `test_control`: a nose-up attitude commands nose-down; gyro rate sign; manual
  pitch/yaw direction;
- `test_input_table`: manual pitch and yaw follow iNav signs;
- `test_pid`: the level trim is subtracted from the nose-down target;
- `test_msp_fc`: `MSP_RAW_IMU` scale/sign, `MSP_COMP_GPS` degrees, HIL accel Y
  and gyro Y/Z, and the direct HIL control reply;
- `test_crsf_telem`, `test_nav`, `test_fw_autoland`: iNav-facing pitch and
  failsafe/autoland boundaries.

Verification (2026-11-09): host `ctest` **85/85 passed**; the
`tools/target.sh build FC_C6_GY87` firmware build succeeds.

Closed as a sign defect (see "Closed defects"). The following are separate
verification gaps, not a reopening of this item: real MPU accel/gyro physical
axes and magnetometer axes/board alignment, manual yaw physical direction on
the radio/airframe, navigation cross-track direction, the traditional
`nav_fw_land_dive_angle` path, remaining raw telemetry fields, and the HIL
RTH/elevator re-flight.

## Alignment debt — software model choices, not hardware limits

These are self-invented structures. No hardware constraint requires any of them.
Per `docs/archive/fc/HANDOFF-2026-11-02-surface-alignment.md` §1, the declared version's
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
| Project OSD enum vs iNav 8.0.0 | 160 entries each, **0 index differences** |
| Configurator OSD element table | not in this repository; page-side mapping still needs a live check against the 8.0.1 build |


## Environment notes

- XP12 HIL: direct `/dev/ttyACM0`, 115200 8N1. Do not insert the bridge.
- Configurator/MSP: `python3 tools/tcp_serial_bridge.py --device '/dev/ttyACM*'`
  survives unplug/replug.
- Build one board: `tools/target.sh build FC_C6_GY87`.
- Verify a change: `tools/verify-change.sh` (host ctest + the changed platform
  only; `build-all` is the release gate).
---

## 2026-11-17 — control-config remediation round (historical)

The feature this round added has since been removed from the tree; the rows
below are retained as a historical defect log, not current guidance.

| ID | Area | Symptom | Status | Evidence |
|---|---|---|---|---|
| GZ-01 | build/link | `rate_dynamics.c` compiled into `libmain.a` but absent from the image: every reference went through a weak extern, which does not pull an archive member, so the firmware ran without rate dynamics while host tests passed | fixed+verified (`47c77ca`) | `docs/fc/evidence/storage/p02-firmware-linkage.md` (linker-map audit, `nm` before/after) |
| GZ-03 | tools | `tools/provision_bench.sh` waited 30 s for a prompt: the console boots in MSP mode and needs a `#` byte to enter the CLI | fixed+verified (`abd0d97`) | `docs/fc/evidence/bench/` provisioning rows |
| GZ-04 | storage | `STORAGE_BLOB_MAX` 8192 and 18 PG blocks could not hold the round's configuration; `PG_BLOCK_BLOB_SIZE_TOTAL` 4416 was stale after the OSD block grew to 1336 | fixed+verified (`a118a75`) | `docs/fc/evidence/storage/p01-container-freeze.md` |
| GZ-05 | GNSS/HIL | Injected GNSS solutions were cleared by the protocol timeout because `gnssSolutionTick()` lacked the official HIL bypass (`gps.c:541-553`) | fixed+verified (`b8323d3`): HIL keeps the solution | `docs/fc/task-scheduling-remediation.md` HIL/GNSS notes |
| GZ-06 | build rule | Host targets list `.c` files directly, so "builds + tests pass" never proved the firmware links the module. B1's single-writer CMake rule allowed only a `-Wl,-u` anchor as the remedy | open (policy), recorded | `docs/fc/evidence/storage/p02-firmware-linkage.md` §Remaining orphan objects |


## Port fidelity round (2026-11-17)

The control/navigation chain was re-ported from iNav 8.0.0; the invented laws
were removed. Record: `docs/fc/port-fidelity-findings.md` §6 and
`docs/fc/evidence/port/2026-11-17-inav-port.md`.

Closed:

- heading law (virtual look-ahead target, gated cross-track, 45-degree loiter,
  loiter direction) — `navigation_fixedwing.c:264-343,396-463`;
- nav PID wiring, altitude D/300 + FF, altitude owner `getDesiredClimbRate`;
- `nav_wp_max_safe_distance`, `nav_max_altitude`, `NAV_IS_ALREADY_ACTIVE`;
- arming throttle gate, continuous tryArm, switch-disarm delay/suppression,
  `disarm_always`, `fixed_wing_auto_arm`;
- failsafe RTH_IDLE -> forced emergency landing;
- HIL timeout disarm;
- autoland FINISHED/LOITER/abort;
- short RTH, climb overshoot, proportional descent;
- `fw_yaw_iterm_freeze_bank_angle` (control PID);
- Mahony gain defaults.

Second pass closed every remaining behaviour item: RTH landing, autoland flare
(iNav's hardware-rangefinder gate), INS dead reckoning (acceleration term under
heading validity), waypoint turn smoothing, angle-mode
throttle->pitch, RTH sanity sampling, parameter disposition (Appendix A of the
findings). An independent oracle review of the second-pass diffs found one HIGH
(pilot RTH cancelled at home arrival by a per-tick minimum-distance test), two
MEDIUM (mission-abort latch, landing heading) and three citation defects; all
are fixed and the HIGH has a regression test.

## Rangefinder (2026-11-18)

The autoland flare gate previously used a local stub (`fwAutolandRangefinderHealthy`
returning false) because no rangefinder existed. iNav's subsystem is now ported
verbatim: `sensors/rangefinder`, `drivers/rangefinder/rangefinder_virtual`,
`io/rangefinder_msp`, `io/rangefinder_fake` and `getHwRangefinderStatus`.
GLIDE -> FLARE is `navigation.c:2526-2529` unchanged. `rangefinder_median_filter`
is appended to the parameter table; PG group 1006; MSP command 0x1F01.
Record: `docs/fc/evidence/port/2026-11-18-rangefinder.md`.

Remaining hardware item: no physical rangefinder is wired on either target, so
FLARE is unreachable outside SIL unless a device or the HIL MSP sensor feed is
provided. This is iNav's own no-rangefinder behaviour, not a port gap.

## Arming reasons, the HIL arm block, and IBUS load (2026-11-18)

Three defects shared one root cause: the arm decision and the reported reason
lived in different modules.  `main/rc/rc_output.c` now owns the whole
`ARMING_DISABLED_*` mask (iNav `fc/runtime_config.h:21-40`,
`fc/fc_core.c:201-368`), `rcOutputArmingDisableFlags()` exports it, and
`mspFcSnapshotArmingFlags()` is `ARMED | mask`; the mask is empty while
armed: iNav `updateArmingStatus()` returns before the blocker checks once
`ARMING_FLAG(ARMED)` is set (`fc/fc_core.c:200-204`), so the reasons are
evaluated only while disarmed.  `ARMING_DISABLED_THROTTLE`
(1<<19) was missing; the throttle check is now iNav's
`!fixed_wing_auto_arm && !throttleStickIsLow()` (`fc_core.c:228-236`).  CLI
`status` and `osdSystemMessage()` print the iNav `io/osd.h` strings, one per
set flag, in iNav's priority order.

HIL could not arm because `rcModesThrottleStickIsLow()` reused `rx_min_usec`
(885, the pulse-validity window) as iNav's `mincheck` (the `min_check` setting,
default 1100, `fc/settings.yaml:675-680`).  A throttle at 1000 therefore read
as "not low" and `ARMING_DISABLED_THROTTLE` blocked arming with no message.
`test_hil_arming` reproduces it: pre-fix the mask after the 700 ms recovery
window is `0x000C0000` (`RC_LINK | THROTTLE`), post-fix `0x00000000`.

Correction (2026-11-18): the first fix hardcoded 1100 in `rc_modes.c` because
this tree had collapsed iNav's two threshold pairs into one field.  The
receiver/config port now carries all four iNav fields: `mincheck` (min_check,
1100), `maxcheck` (max_check, 1900), `rx_min_usec` (885) and `rx_max_usec`
(2115).  `rcModesThrottleStickIsLow()` reads `rxConfigMincheck()`, the stick
commands read both check getters, and MSP_RX_CONFIG/MS_SET_RX_CONFIG use the
iNav layout `[1..2] maxcheck, [5..6] mincheck, [8..9] rx_min_usec,
[10..11] rx_max_usec`.  `test_hil_throttle_low_follows_min_check_parameter`
sets `min_check` to 1200 and verifies 1150 is low while 1250 is not.

The same HIL test found a second path: `rxProcess()` only ran from a
configured SERIAL_RX bridge endpoint, so a HIL session without such a port
never published its frames.  The receiver is now pumped from the control slot
like iNav `TASK_RX` (`fc_tasks.c:528-534`).

IBUS masters, ESC polling and telemetry ran at 100 Hz/1000 Hz with no IBUS
port configured.  `main/protocol/ibus/ibus_service.c` caches the ESC/RX
activity from the resolved port table and each slot returns after one branch
when neither is set (`telemetry/ibus.c:266-269`).

Record: `docs/fc/evidence/port/2026-11-18-arming-ibus.md`.

## IBUS load, second pass (2026-11-18)

Bench `tasks` before: `ibus-service 1000 Hz, 87.8% CPU, 639 overruns`, control
37.7%. Two causes, both fixed:

- `ibus_slave.c` waited for TX-done after every response inside the 1 kHz
  service, blocking ~0.9 ms per response. iNav's `transmitIbusPacket()`
  (`telemetry/ibus_shared.c:96-101`) only enqueues; the wait is removed and the
  echo-ignore count is armed immediately, as iNav does.
- `ibusServiceProcess()/Init()` ran the ESC master and telemetry whenever an
  IBUS **RX** provider existed. `telemetry/ibus.c:266` ties those to a
  TELEMETRY_IBUS port; they required the then-named
  `PORT_FUNCTION_IBUS_ESC` (now `PORT_FUNCTION_IBUS_MASTER`). An RX-only
  configuration runs only the 1 kHz poll.

Bench `tasks` after: `ibus-service 0.7% CPU, 1 overrun`; the slot is registered
only when an IBUS serial RX port exists, so a board without one keeps the
scheduler at 250 Hz instead of forcing the 1 kHz tick.

## IBUS receiver / accessory master split (2026-11-18)

The merged `ibus_service` gate conflated two components.  The IBUS receiver
(decode receiver frames and answer sensor requests on the RX link) and the
IBUS accessory master (discover/poll a FlySky sensor or ESC chain) now have
separate UART usages, separate 1 kHz tasks and separate modules.

- `PORT_FUNCTION_IBUS_ESC` became `PORT_FUNCTION_IBUS_MASTER` at the same
  runtime enum value 3.  The wire value is iNav `SERIAL_FUNCTION_UNUSED_1`,
  `1 << 13` (`/home/felix/Downloads/inav/src/main/io/serial.h:47`, former
  UAV_INTERCONNECT).  The persisted `serialConfig_t.functionMask` format is
  unchanged; the new enum is listed in `SERIAL_FUNCTION_LOCAL_PRIMARY_MASK`.
- `TELEMETRY_IBUS` (bit 9) is no longer a master binding.  `RX_SERIAL |
  TELEMETRY_IBUS` decodes to `PORT_FUNCTION_SERIAL_RX`; `TELEMETRY_IBUS` alone
  decodes to `PORT_FUNCTION_NONE` (stored, no consumer).
- `main/protocol/ibus/ibus_service.{c,h}` is deleted.  The receiver side is
  the `rx-ibus` task in `fc_main.c`, registered only for an IBUS provider and
  calling `rxServiceIbus()` directly.  The accessory side is the `ibus-master`
  task calling `ibus_master_service.c`.  Its 1 kHz rate is required by the
  2 ms gap / 10 ms timeout in `ibus_master.c:20-21`; the 100 Hz telemetry slot
  cannot meet it.
- A runtime remap that newly enables IBUS RX or IBUS_MASTER without the task
  having been registered at boot is refused with "requires a reboot".
- `main/uart/serial_port.c` no longer shares MSP with the old master function;
  no runtime function pair is shared.
- Configurator limitation (verified): the external 8.0.1
  `js/serialPortHelper.js` keeps a static function list at line 15 and the
  name-to-bit map at lines 138-168.  The map jumps from id 12 to id 14, and
  `maskToFunctions()` only iterates that map, so bit 13 is neither offered nor
  named.  There is no firmware registration hook.  Configuration is therefore
  CLI-only with a numeric mask: `serial <row> 0x2000 0 0 0 115200` (bit 13;
  decimal, `0x` hex and `+13`/`-13` bit edits are accepted).  The firmware
  prints the name `IBUS_MASTER`.  Offering it in the Configurator requires
  patching that fork to add `'IBUS_MASTER': 13`; the fork was not modified.
- Host tests: `UNUSED_1` encode/decode and storage round-trip, RX_SERIAL |
  TELEMETRY_IBUS → SERIAL_RX, TELEMETRY_IBUS alone → NONE, ambiguous double
  primary rejected, name parse, accessory gating call counts, and the fc_main
  wiring/remap guard.  `/tmp/sc_build_t2`: 106/106 pass.
- Firmware sizes: `FC_C6_GY87` 0xa4be0 (674784 B), `FC_S3_GY87` 0x9c980
  (641408 B).  Both targets build; no hardware was flashed.

## Task cost and fixed-rate control (2026-11-18)

### Analysis (pre-fix baseline)

Measured on the bench with a temporary per-section profiler (removed with the
fix): a 100 Hz control run costs ~3.4 ms. Servo PWM through the ESP-IDF LEDC
API is ~1.04 ms of that (~150 us per channel), servo-filter coefficient
recompute ~140 us, and the rest is pre/mixer/motor/autotrim. Short-circuiting
the LEDC calls drops that section to 94 us, so the cost is the platform API,
not control math.

Agreed work (no frequency change): nominal-period coefficients instead of
per-tick dt, a bounded/register-level LEDC write with unchanged-duty skip,
autotrim early-out before the mixer scan, and removal of the temporary
profiler. Acceptance: control under 15% at 100 Hz, zero overruns over 60 s,
CLI/MSP unchanged. Plan: `docs/fc/task-scheduling-remediation.md`.

### Applied result (bench, 2026-11-18)

Status: fixed and measured. The scheduler now runs
iNav-style priorities; the sensor bucket is `imu` (250 Hz, REALTIME) plus
`sensor-slow` (50 Hz, MEDIUM) and MSP runs in `serial` (100 Hz, LOW). The
control slot uses the nominal `1/FC_CONTROL_HZ` period, so gains and the servo
filter no longer follow tick jitter; a late run (`dt > 1.5·T`) only increments
`control late ticks:`. `halPwmSetPulseUs()` writes the LEDC registers directly
(`duty.duty = duty << 4`, `conf0.para_up = 1`, ESP-IDF
`hal/esp32c6/include/hal/ledc_ll.h:330,285`) and skips an unchanged duty.
`ledc_set_duty_and_update()` was rejected: the board logs `Fade service not
installed` on every call and the duty never updates. Autotrim moved out of the
control slot to the 10 Hz `servo-trim` task; its disabled path also tests
`STATE(AIRPLANE)` before `mixerLoadTable()`.

Initial capture, pre-autotrim (`FC_C6_GY87`, MAC `c8:da:29:0b:54:54`):
`System load: 50%` (was 71%), `control` 17.5% (was ~38.5%) with **0** overruns,
`imu` 22.8%, `sensor-slow` 2.2%, `rx-ibus` 1 overrun. That image was
`FC_C6_GY87` 0xa4c60 (674912 B), `FC_S3_GY87` 0x9c920 (641312 B); host tests
106/106. Evidence: `docs/fc/evidence/port/2026-11-18-scheduler.md`.

Historical gap: at this pre-autotrim capture control was 17.5%, not
below the 15% acceptance target. The autotrim move then brought it to 14.7% /
14.8% on the historical pre-nav-rate `-Og` image (10 Hz nav), so the < 15%
target was met in that single capture, not guaranteed. The historical
post-nav-rate `-Og` image read 15.3–15.5% (see below), so the target was not met
there. Raising the rate (250–400 Hz) stays deferred and unauthorised.

Follow-up: `processServoAutotrim()` (130 µs measured per control run) moved to
the 10 Hz `servo-trim` task. Current image sizes: `FC_C6_GY87` 651200 B,
`FC_S3_GY87` 605728 B. The two-window `-Og` capture read
`control` 14.7% / 14.8% on the pre-nav-rate image (10 Hz nav); the historical
post-nav-rate `-Og` image read 15.3–15.5%. The current `-O2` image reads
12.6–12.9% (below), so the < 15% target is met there.

### Post-nav-rate capture — historical (`-Og`, 2026-11-18)

The 100 Hz-nav `-Og` image `0xa4ee0` (675552 B) was captured after flashing
(`/dev/ttyACM0`, MAC `c8:da:29:0b:54:54`). `status`: `System load: 61%,
cycle time: 4689`. Three 1 s `tasks` windows read `nav` 12.4–12.6% (9.23–10.72
ms), `control` 15.3–15.5% (9.15–10.93 ms), `imu` 24.0–24.2%, `rx-ibus` 3.0–3.2%
with 1 cumulative overrun; zero `nav` and zero `control` overruns;
`sched_periodic` stack free 4788 B. **`control` 15.3–15.5% is above the < 15%
target, so the target is NOT met on this historical `-Og` image** — the 14.7% /
14.8% figure belongs to the pre-nav-rate image (10 Hz nav). The nav-rate
behaviour change is flashed but **not HIL- or flight-verified** (no HIL RTH
run). Record: `docs/fc/evidence/port/2026-11-18-nav-rate.md`.

### O2 default capture — current image (2026-11-18)

The application now builds at `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y` in
`sdkconfig.defaults` and both target sdkconfigs); the bootloader remains `-Os`
(`CONFIG_BOOTLOADER_COMPILER_OPTIMIZATION_SIZE=y`). Current images:
`FC_C6_GY87` 651200 B, `FC_S3_GY87` 605728 B.

The C6 image `0xa8590` was captured after flashing (`/dev/ttyACM0`, MAC
`c8:da:29:0b:54:54`). `status`: `System load: 56%, cycle time: ~4186`. Three
1 s `tasks` windows read `imu` 23.8–24.0%, `nav` 9.4–9.5%, `control` 12.6–12.9%,
`serial` 0.6%, `servo-trim` 0.1–0.2%, `battery` 1.1–1.3%, `telemetry` 0.2%,
`rx-ibus` 4.8–5.1% with 2 cumulative overruns, `housekeeping` 1.3–1.4%;
zero `nav` and zero `control` overruns; `sched_periodic` stack
free 4648–6004 B; `control late ticks` 0. **Control 12.6–12.9% is below the
< 15% target, so the target is met on the current O2 image.** The O2 build
initially exposed an OSD `formatWindSpeed` range warning; a defensive
`if (ptr > 0)` guard was added and host tests pass 103/103. The image is
flashed but **not HIL- or flight-verified** (no HIL RTH run). Record:
`docs/fc/evidence/port/2026-11-18-o2.md`.

## Motor configuration exposure and ESC RPM alignment (2026-12-25)

Status: host-tested and dual-TARGET built; C6 CLI/MSP bench round-trip verified;
iNav Configurator 8.0.1 Outputs GUI verification is **BENCH-PENDING** (headless
session: `DISPLAY` and `WAYLAND_DISPLAY` unset, so the GUI cannot be driven).

Implementation summary (Tasks 1–5; no firmware code changed in Task 6):

- C1 `motor_poles`: appended at the table tail as `PARAM_DEF_U8`, default 14,
  range 4..255, index 1132, PG tail group 2037 `motor_params`; single owner
  `main/fc/legacy_config.c` (`legacyMotorPoles()`), weak fallback 14 in
  `main/sensors/esc_sensor.c`. `PARAM_TABLE_VERSION` 15 -> 16 and
  `STORAGE_VERSION` 35 -> 36; current table 385 rows. Older blobs are rejected
  wholesale, with no migration path; re-provision per `docs/fc/provisioning.md`.
- `throttle_idle` default 8.0f; `throttle_scale` default 1.0f;
  `motorstop_on_low` default 0. Virtual MSP settings: `0xF002`/`0xF003` float
  wire type 5, section 24, pgId 11, battery profile current/3, ranges 0..30 and
  0..1; `0xF004` U8 type 0, section 32, mode 0x40, lookup `OFF\0ON\0`, pgId 20,
  mixer profile current/2. `motor_poles` goes through C1 (pgId 2037).
- Mixer: `input_table.c` retains raw ±500 throttle domain; `mmixApply()` maps
  idle..max and applies `throttle_scale` around idle, with the low-stick
  `motorstop_on_low` gate for non-reversible manual paths (NAV/AIRMODE/failsafe/
  disarmed/reversible exceptions). ESC_SENSOR converts mechanical RPM with
  configured `motor_poles / 2` and half-to-even rounding; IBUS sends
  `esc->rpm / 100` on address 3/sensor 4 via `USE_SPD_RPM` (see the
  2026-12-25 IBUS RPM follow-up correction below).
- Docs updated: `components/c1-param-table.md`, `components/c2-storage.md`,
  `components/p1-msp-fc.md`, `components/o2-mixer.md`, `msp-conformance.md`
  §20, `surface-matrix.md`.

Verification commands and exact results (host, run from repository root):

```text
cmake -S test -B test/build && cmake --build test/build -j        exit 0
(cd test/build && ctest --output-on-failure)                       exit 0: 108/108 passed (0 failed)
python3 tools/param_inav_index_check.py                            exit 0: 296 rows, unique, 685 names from 2 settings reference(s), round-trip clean
python3 tools/param_inav_index_check.py --self-test                exit 0: self-test: OK (mutations detected, 8 project-only and 1 official-only names resolve through the union)
git diff --check                                                   exit 0
bash tools/check_fixed.sh                                          exit 1 (pre-existing baseline, unchanged)
bash tools/check_plan.sh                                           exit 1 (pre-existing baseline O4 doc gaps)
bash tools/verify.sh                                               exit 1: PASS host ctest; FAIL check_fixed; stopped before IDF steps
```

`check_fixed.sh` exit 1 is the existing baseline: `FAIL: float/double in
main/sensors` (unchanged barometer/calibration float code), and `FAIL: pi or
2*pi defined outside units.h` at `main/protocol/msp/msp_sensor.c:35` and
`main/nav/fw_position.c:116` (comment). No Task 1–5 file introduced a new
match; unrelated baseline files were not modified.

`check_plan.sh` exit 1 is also pre-existing: `GAP O4 SECTION missing section
1..9`, `GAP O4 DEPENDENCY missing Depends on`, `GAP O4 RANGES missing §3.1`,
`GAP O4 FAILURE-TEST no failing-input case in §7`, with
`SUMMARY components=45 checkpoints=43 sessions=45 gaps=12` (and 34 advisory
provenance warnings). The script generated `docs/archive/fc/PLAN-STATUS.md`,
and `verify.sh`'s progress summary regenerated the timestamp line of
`docs/archive/fc/PROGRESS.md`; both tracked generated files were left as
produced.

Target builds (IDF sourced from `~/esp/esp-idf/export.sh`):

```text
tools/target.sh build FC_C6_GY87    exit 0: sensor_converter.bin 0x123820 bytes (1194016 B), app partition 0x3e0000, 71% free
tools/target.sh build FC_S3_GY87    exit 0: sensor_converter.bin 0xe7770 bytes (948080 B), app partition 0x3e0000, 77% free
```

`bash tools/verify.sh` stops at `check_fixed`; the remaining independent IDF
steps were run separately and passed:
`idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build` exit 0 and
`idf.py build` (default C6) exit 0, in addition to the two `tools/target.sh`
builds above.

C6 board acceptance (`/dev/ttyACM0`, ESP32-C6FH4, 4 MB flash; identity read by
`esptool.py flash_id`, `usb-Espressif_USB_JTAG_serial_debug_unit_7C:0C:5F:CE:DA:50-if00`):

- Flashed with `idf.py -B build-targets/FC_C6_GY87 -p /dev/ttyACM0 flash` ->
  exit 0, wrote 1194016 bytes at 0x20000, hash verified; boot log
  `FW: INAV/FC_C6_GY87 8.0.0 built Dec 25 2026`. No full erase was performed
  and motors were not armed.
- After flash, board reported compiled defaults, consistent with the v35 blob
  rejection covered by `test_storage` (the old NVS blob itself was not read):
  CLI `get motor_poles` = 14, `throttle_idle` = 8, `throttle_scale` = 1,
  `motorstop_on_low` = 0; MSP `0x1003` reads `0E`, `00 00 00 41`, `00 00 80 3f`,
  `00`; `0x1007` INFO bytes matched the documented layouts; `0x2010` returned
  `00 00 00 01 00 ff ff 0c 10`.
- CLI round-trip: `set motor_poles = 6`, `set throttle_idle = 8.5`, `set
  throttle_scale = 0.5`, `set motorstop_on_low = ON`, then `save` (reboot).
  After reboot CLI readback gave 6, 8.5, 0.5, 1; MSP `0x1003` reads
  `06`, `00 00 08 41`, `00 00 00 3f`, `01`; `0x1007` INFO for
  `motorstop_on_low` ended in value `01`; `0x2010` byte 2 was `01`.
- MSP shared-field check: `MSP2_COMMON_SET_SETTING (0x1004)` wrote
  `motorstop_on_low = 0`; same-session `0x2010` byte 2 became `00`; `0x00FA`
  saved; after reboot CLI/MSP readback showed 0 for `motorstop_on_low` while the
  other values remained persisted.
- Restored compiled defaults via MSP `0x1004` writes for `motor_poles = 14`,
  `throttle_idle = 8.0f` (`00 00 00 41`), `throttle_scale = 1.0f`
  (`00 00 80 3f`), each followed by `0x00FA`; final CLI/MSP readback matched
  defaults and `0x2010` returned `00 00 00 01 00 ff ff 0c 10`. Board left with
  defaults saved.
- **BENCH-PENDING (headless/no DISPLAY): Configurator 8.0.1 Outputs page GUI
  display/toggle/save/restart verification.** Host tests cover the wire
  contracts; no GUI session is claimed.

Known baseline outside Task 6: `tools/sil_run.sh` was not rerun in Task 6; the
pre-existing `test/sil/sil_self_test.c:202` failure (expected 3, was 2)
recorded in Task 5 remains unrelated. Full host ctest still reports 108/108.

### 2026-12-25 correction: IBUS RPM address mapping (`USE_SPD_RPM`)

The Task 2 note above ("IBUS keeps `esc->rpm / 100`") described only
`rpmValue()` and missed the table mapping: `buildTable()` mapped no IBUS
address to `IBUS_MEAS_VALUE_RPM`, so address 3 (sensor 4) never sent RPM. The
old `test_ibus_telemetry` probe called only the static `rpmValue()` helper and
accepted a throttle-percent fallback for stale ESC data.

Follow-up fix:
- Enabled iNav `USE_SPD_RPM` in `main/targets/FC_C6_GY87.h` and
  `main/targets/FC_S3_GY87.h` (iNav `telemetry/ibus.c:191-193`,
  `targets/FYH750`, `targets/MATEKH743`).
- `main/bridge/ibus_telemetry.c::buildTable()` now applies
  `changeType(3, IBUS_MEAS_TYPE_RPM, IBUS_MEAS_VALUE_RPM)` after copying
  `kBaseTable` and before the type 3/4/5/6/7/8 branches, so type 0 maps
  address 3 (sensor 4) to fresh ESC `rpm / 100`. Absent or stale ESC data
  (`escSensorGetData() == NULL` or `dataAge > ESC_DATA_MAX_AGE`) returns `0`;
  the throttle-percent fallback and unused `rx/rx.h` include were removed.
- `test_ibus_telemetry` now compiles `main/bridge/ibus_telemetry.c` directly
  with `USE_SPD_RPM` instead of `test/spec/ibus_telemetry_test_probe.c`
  (deleted), exercising `ibusTelemetryInit()`/`ibusTelemetryProcess()`/
  `ibusSlaveDefaultState()` end to end: type-0 row 3 type/size, ESC RPM
  vectors (200→2, 257→2, 3333→33, 12→0, 150→1, 99→0, 100→1), age limit
  (`ESC_DATA_MAX_AGE` → `rpm/100`, `+1` → 0), `s_escPtr == NULL` → 0, and
  type 3/5/7 branch overrides of address 3. Status-word tests now run under
  type 3, restoring type 0 for type-0 GNSS field assertions.

Exact follow-up verification (host, run from repository root):
```text
cmake -S test -B test/build && cmake --build test/build -j                 exit 0
(cd test/build && ctest -R '^test_ibus_telemetry$' --output-on-failure)     exit 0: 1/1 passed
(cd test/build && ctest --output-on-failure)                               exit 0: 108/108 passed (0 failed)
bash tools/check_fixed.sh                                                  exit 1 (pre-existing baseline, unchanged)
tools/target.sh build FC_C6_GY87                                           exit 0: sensor_converter.bin 0x1237e0 bytes, 71% free
tools/target.sh build FC_S3_GY87                                           exit 0: sensor_converter.bin 0xe7730 bytes, 77% free
git diff --check                                                           exit 0
```

`check_fixed.sh` still fails only on the pre-existing baseline:
`FAIL: float/double in main/sensors` and `FAIL: pi or 2*pi defined outside
units.h` matches at `main/protocol/msp/msp_sensor.c:35` and
`main/nav/fw_position.c:116`.

TDD red before the fix (test target compiling `ibus_telemetry.c` with
`USE_SPD_RPM`): build exit 0; `ctest -R '^test_ibus_telemetry$'` exit 8 with
3/31 failures (`test_type0_representative_values`: Expected 0 Was 12801;
`test_esc_rpm_reports_mechanical_rpm_div_100`: Expected 2 Was 12801;
`test_missing_sources_write_zero`: Expected 0 Was 1). After the fix the same
command passed 1/1. No board flash was performed in this follow-up.
