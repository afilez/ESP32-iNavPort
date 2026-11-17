# G8 / Configurator 8.0.1 page acceptance

Date: 2026-11-17
Board: ESP32-C6FH4 on `/dev/ttyACM0`, firmware `INAV/FC_C6_GY87 8.0.0 built Nov 17 2026`
Configurator: `/home/felix/Downloads/inav-configurator` (tag `8.0.1`, commit `6f3b20f`)
Plan: `.sisyphus/plans/fc-control-config-geozone-remediation.md` Task G8

## Verdict

**NOT RUN (BLOCKED)**. No Configurator session was opened in this round, so no
page is claimed to pass. The plan forbids modifying the upstream Configurator
and forbids claiming a pass that was not observed.

Known open defects are unchanged from `docs/fc/configurator-issues.md`:
CFG-006 (Tuning page disconnects immediately) and CFG-010 (Mission Control
disconnects with `Offset is outside the bounds of the DataView`). Neither was
re-tested here; they remain **open**, not resolved.

## Evidence that does not depend on the Configurator

The data the two pages read has been verified at the byte level on the board
(`docs/fc/evidence/bench/2026-11-17-c6-geozone-bringup.md`):

| Page | Data path | Observed |
|---|---|---|
| Mission Control | CLI `geozone` / `geozone vertex` write, then `save`, then reboot, then read | zone 0 = `1 1 0 30000 0 1 3`, vertices `(480000000,110000000)`, `(480001000,110000000)`, `(480000000,110001000)` survived the reboot |
| Mission Control | MSP2 `0x2210` zone read | `00 01 01 00 00 00 00 30 75 00 00 00 01 03` — index 0, INCLUSIVE, POLYGON, minAlt 0, maxAlt 30000, seaLevelRef 0, fenceAction AVOID(1), vertexCount 3 |
| Mission Control | MSP2 `0x2212` vertex read (0..2) | `00 00 | 00 38 9c 1c | 80 77 8e 06` and the two following records, matching the CLI values |
| Tuning | CLI `feature` | `GEOZONE` toggles with the feature command; the geozone block is gated on `FEATURE_GEOZONE` |
| Tuning | CLI `get geozone_*` / advanced-tuning listing | 7 geozone defaults and enum names are covered by `test_console` / `test_param_defaults` on the host; not re-read as a page |

## Why this is blocked

- The Configurator is a desktop application; this session has no interactive
  display and the plan excludes scripted modification of the upstream tree.
- `tools/tcp_serial_bridge.py` is available and the board port works, so the
  remaining step is a human-driven page run. CFG-006/CFG-010 may abort it; in
  that case the log must be attached here and the page stays BLOCKED per
  `docs/fc/configurator-issues.md`.

## Next action

Run Configurator 8.0.1 through `tools/tcp_serial_bridge.py` (port 3001):
1. Advanced Tuning: confirm the geozone block appears only with `FEATURE_GEOZONE`
   and the nine selects show names.
2. Mission Control: create a circular and a polygon zone, save, reboot, read
   back, and compare with the MSP bytes above.
3. If a page disconnects, attach the log and mark it BLOCKED; do not edit the
   Configurator.