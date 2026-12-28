# 2026-11-18 — arming reasons, the HIL arm block, and IBUS service gating

Scope: three HIL/arming defects and one load defect on `FC_C6_GY87` and
`FC_S3_GY87`.  Every ported flag, string and ordering below cites
`third_party/inav-8.0.0/src/main`.

## Defect A — arming blockers were not surfaced

Root cause: `main/rc/rc_output.c` blocked arming with a private boolean while
`mspFcSnapshotArmingFlags()` recomposed a different mask in `main/fc_main.c`
from nav/failsafe only.  `ARMING_DISABLED_THROTTLE` did not exist, so
the throttle rule could block arming without any surface reporting it.

Implementation:

- `ARMING_DISABLED_*` bits now live in `main/fc/runtime_config.h` at iNav's
  positions (iNav `fc/runtime_config.h:21-40`; `ARMED` = 1<<2,
  `FAILSAFE_SYSTEM` = 1<<7, `NAVIGATION_UNSAFE` = 1<<11, `BOXFAILSAFE`
  = 1<<16, `RC_LINK` = 1<<18, `THROTTLE` = 1<<19).  `main/protocol/msp/msp_fc.h`
  keeps the `MSP_FC_*` aliases and adds `MSP_FC_ARMING_DISABLED_THROTTLE`.
- `mspFcComposeArmingFlags()` takes a `throttle` argument with iNav semantics
  (`fc/fc_core.c:228-236`): blocked iff `!fixed_wing_auto_arm &&
  !throttleStickIsLow()`.
- `main/rc/rc_output.c` is the single owner: every `rcOutputProcess()` call
  refreshes `s_armingDisableFlags` from the eight checks of
  `fc/fc_core.c:208-300` **before** the `rc == NULL` early return, and the arm
  decision is `blocked = s_armingDisableFlags != 0`.  `rcOutputArmingDisableFlags()`
  exports the cache.  `mspFcSnapshotArmingFlags()` returns `ARMED | mask`.
- CLI `status` prints `Arming disabled flags: 0x%08lx`, then one line per set
  flag using the iNav `io/osd.h` strings; the navigation flag expands through
  `navArmingBlockerMask()` (`fc/cli.c:4188-4201`).  With no flag it prints
  `none`.
- OSD `osdSystemMessage()` maps the mask when disarmed, in the required order:
  BOXFAILSAFE → `FAILSAFE MODE ENABLED` (`osd.c:866`, `osd.h:77`),
  RC_LINK → `NO RC LINK` (`osd.c:868`, `osd.h:78`),
  THROTTLE → `THROTTLE IS NOT LOW` (`osd.c:870`, `osd.h:79`),
  NAVIGATION_UNSAFE → `WAITING FOR GPS FIX` / `DISABLE NAVIGATION FIRST` /
  `FIRST WP TOO FAR` (`osd.c:800-816`, `osd.h:63-64`),
  FAILSAFE_SYSTEM → `DISABLED BY FAILSAFE` (`osd.c:794`, `osd.h:59`).
  `FIRST WP TOO FAR` drops iNav's distance suffix (`osd.c:809-811`) because
  the 28-character field has no room.

## Defect B — HIL could not arm

Measured with `test_hil_arming` (real `rx/rx.c` HIL branch + `failsafe.c` +
`rc_output.c`): the session injects 8 channels
`{1500,1500,1000,1500,2000,...}` at 100 Hz after `hilSetActive(true)`.

Two defects were reproduced:

1. **Throttle threshold.**  `rcModesThrottleStickIsLow()` reused
   `rxConfigMincheck()`, which this tree fills from `rx_min_usec`
   (default 885, iNav `settings.yaml:757-761`), as iNav's `mincheck`
   (PG field, `rx/rx.h:122-125`, from `min_check`, default 1100,
   `settings.yaml:676-680`).  With throttle 1000 the predicate read
   `1000 < 885 == false`, so arming was blocked by `ARMING_DISABLED_THROTTLE`
   (mask `0x00080000`) and no surface said why.  The first fix hardcoded the
   iNav default 1100 in `rc_modes.c`, which was still fabricated.  Correction
   (2026-11-18): `rxConfig_t` now carries iNav's four fields — `mincheck`
   (`min_check`, 1100), `maxcheck` (`max_check`, 1900), `rxMinUs`
   (`rx_min_usec`, 885) and `rxMaxUs` (`rx_max_usec`, 2115) — read from
   parameters appended at the table tail (`fc/settings.yaml:675-687`,
   `757-766`).  `rcModesThrottleStickIsLow()` reads `rxConfigMincheck()` and
   `rx_min_usec` keeps its own job as the pulse-validity window.
   `fixed_wing_auto_arm` still skips the check.  Pre-fix measurement after the
   700 ms recovery window: mask `0x000C0000` = `RC_LINK | THROTTLE`; post-fix:
   mask `0x00000000`, armed.
2. **The HIL pump depended on a serial RX port.**  `rxProcess()` was only
   called from `fcBridgeInit()`'s CHANNELS endpoint, which is registered only
   when a `PORT_FUNCTION_SERIAL_RX` usage exists.  A HIL session without such
   a port (e.g. `receiver_type = MSP`) never published its frames, so the link
   stayed DOWN forever.  iNav runs `TASK_RX` every scheduler cycle
   (`fc/fc_tasks.c:528-534` → `fc/fc_core.c:1017-1021` → `processRx`), so the
   pump moved to `fc_main.c`'s control slot and the bridge endpoint now only
   reads the snapshot.

The recovery window itself (`failsafe_recovery_delay` + 200 ms, default
700 ms) is iNav behaviour and is now covered by a test instead of being
mistaken for a HIL block.

## Defect C — IBUS services ran with no configured port

`main/protocol/ibus/ibus_service.{c,h}` caches two booleans from the resolved
port table (`PORT_FUNCTION_IBUS_ESC` and a `PORT_FUNCTION_SERIAL_RX` with
`PORT_PROVIDER_IBUS`), recomputed at boot and on every `serialRuntimeApply()`.
`ibusServiceInit()`, `ibusServiceProcess()` and the 1000 Hz slot body return
after one branch when neither is set, so no UART is polled.  iNav models this
as `handleIbusTelemetry()` returning before the UART while the service is
disabled (`telemetry/ibus.c:266-269`), and `rxServiceIbus()` is only
meaningful for an IBUS provider (`rx/rx.c:923-937`).

## Files

| File | Change |
|---|---|
| `main/fc/runtime_config.h` | iNav `armingFlag_e` subset at the upstream bit positions |
| `main/protocol/msp/msp_fc.h` | `MSP_FC_*` aliases + `THROTTLE`; `mspFcComposeArmingFlags(..., throttle)` |
| `main/rc/rc_output.c/.h` | mask owner, `rcOutputArmingDisableFlags()`, decision from the mask |
| `main/fc_main.c` | snapshot = `ARMED | mask`; `rxProcess()` each control cycle; IBUS service wiring |
| `main/fc/rc_modes.c` | throttle-low threshold = `rxConfigMincheck()` (`min_check`) |
| `main/rx/rx.c`, `main/rx/rx.h` | iNav four-field threshold split and getters/setters |
| `main/config/param_defaults.c` | appended `min_check`, `max_check`, `rx_max_usec` |
| `main/protocol/msp/msp_fc.c` | MSP_RX_CONFIG per-field layout |
| `main/cli/console.c` | status hex line + one iNav string per set flag |
| `main/osd/osd.c/.h` | arming-reason mapping, new `OSD_MSG_*` strings |
| `main/bridge/fc_bridge.c` | CHANNELS endpoint no longer pumps the receiver |
| `main/protocol/ibus/ibus_service.c/.h` | new IBUS service gate |
| `main/CMakeLists.txt`, `test/CMakeLists.txt` | new sources and test targets |

## Verification

Host (`build/sc_build_t2`): `100% tests passed, 0 tests failed out of 106`.

New tests:

- `test_rc_output`: `test_arming_flags_throttle_bit_is_inav_bit_19`,
  `test_arming_disable_mask_is_empty_when_armed`,
  `test_arming_disable_mask_reports_non_low_throttle`,
  `test_arming_disable_mask_reports_boxfailsafe`,
  `test_arming_disable_mask_reports_rc_link`.
- `test_console`: `test_status_prints_each_producible_reason` (throttle, RC
  link, box failsafe, failsafe system, three navigation blockers).
- `test_osd`: `test_messages_throttle_shows_not_low`,
  `test_messages_navigation_unsafe_maps_each_blocker`,
  `test_messages_arming_reasons_follow_inav_priority`,
  `test_messages_arming_reasons_hidden_when_armed`; the box-failsafe
  expectation changed from blank to `FAILSAFE MODE ENABLED`.
- `test_hil_arming` (new target): `test_hil_arms_with_low_throttle`,
  `test_hil_link_waits_for_the_recovery_window`,
  `test_hil_mid_throttle_reports_the_throttle_flag`,
  `test_hil_without_arm_switch_stays_disarmed`, and the correction test
  `test_hil_throttle_low_follows_min_check_parameter` (min_check 1200:
  1150 low, 1250 not low).
- `test_ibus_service` (new target): no-port/no call, ESC-only runs the master
  and telemetry but not the RX poll, RX-only runs the RX poll, arm state is
  forwarded, re-configure disables again.
- `check_target_port_bindings`: asserts the RX pump and the IBUS service
  wiring in `fc_main.c`.

Firmware (`tools/target.sh build`):

| Target | Binary | Size |
|---|---|---|
| `FC_C6_GY87` | `sensor_converter.bin` | `0xa4960` (673424 B) |
| `FC_S3_GY87` | `sensor_converter.bin` | `0x9c690` (640096 B) |

Both build clean.  No hardware was flashed; the HIL result is the host
reproduction, not a bench capture.

## Follow-up (2026-11-18): the merged service was split

The `ibus_service` gate described under Defect C was removed.  The receiver
side is now the `rx-ibus` task in `fc_main.c` (IBUS provider only) and the
accessory master is `PORT_FUNCTION_IBUS_MASTER` on iNav wire bit 13, driven by
`main/protocol/ibus/ibus_master_service.c` on its own `ibus-master` task.  See
`docs/fc/fix-list.md`, "IBUS receiver / accessory master split", and
`docs/fc/uart-port-decoupling.md` §7.6.