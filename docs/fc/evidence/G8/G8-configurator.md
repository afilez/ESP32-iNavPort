# G8 / Configurator 8.0.1 page acceptance

> **Historical record (2026-11-17).** This page verified a feature that has
> since been removed from the firmware. The captures below are retained as
> historical quotations; they are not current behaviour. The record remains
> BLOCKED as stated.

Date: 2026-11-17
Board: ESP32-C6FH4 on `/dev/ttyACM0`, firmware `INAV/FC_C6_GY87 8.0.0 built Nov 17 2026`
Configurator: `/home/felix/Downloads/inav-configurator` (tag `8.0.1`, commit `6f3b20f`)

## Verdict

**NOT RUN (BLOCKED)**. No Configurator session was opened in this round, so no
page is claimed to pass. The plan forbids modifying the upstream Configurator
and forbids claiming a pass that was not observed.

Known open defects are unchanged from `docs/archive/fc/configurator-issues.md`:
CFG-006 (Tuning page disconnects immediately) and CFG-010 (Mission Control
disconnects with `Offset is outside the bounds of the DataView`). Neither was
re-tested here; they remain **open**, not resolved.

## Evidence that does not depend on the Configurator

The data the two pages read was verified at the byte level on the board in the
historical bring-up capture:

| Page | Data path | Observed |
|---|---|---|
| Mission Control | MSP2 `0x2210` zone read | `00 01 01 00 00 00 00 30 75 00 00 00 01 03` — index 0, INCLUSIVE, POLYGON, minAlt 0, maxAlt 30000, seaLevelRef 0, fenceAction AVOID(1), vertexCount 3 |
| Mission Control | MSP2 `0x2212` vertex read (0..2) | `00 00 | 00 38 9c 1c | 80 77 8e 06` and the two following records, matching the CLI values |

## Why this is blocked

- The Configurator is a desktop application; this session has no interactive
  display and the plan excludes scripted modification of the upstream tree.
- `tools/tcp_serial_bridge.py` is available and the board port works, so the
  remaining step is a human-driven page run. CFG-006/CFG-010 may abort it; in
  that case the log must be attached here and the page stays BLOCKED per
  `docs/archive/fc/configurator-issues.md`.

## Next action

None. The feature these pages exercised has been removed from the firmware;
the record stays BLOCKED and historical. CFG-006/CFG-010 remain open in
`docs/archive/fc/configurator-issues.md` for any future page run.
