# iNav Configurator Compatibility Issues

Recorded: 2026-10-28
Target: `ESP32C6_4UART`
Transport: `tools/tcp_serial_bridge.py`, `/dev/ttyACM0` 115200 -> TCP 3001
Configurator: iNav Configurator, English UI, firmware API reported as `2.5`
Status: all entries below are open unless explicitly marked otherwise

This file records observed Configurator page behaviour. A page is only closed
when the same page has been re-tested after the fix and the result is recorded
here. Do not treat a successful MSP reply alone as page verification.

## Summary

| ID | Page / area | Observed result | Severity |
|---|---|---|---|
| CFG-001 | Status | First load sometimes stays blank; while stuck, other tabs cannot be opened. Retry/reconnect sometimes works. | High |
| CFG-002 | Mixer | Four mixer rules show activation `Logic Condition 0`; changing to `Always`, saving and rebooting still shows `Logic Condition 0`. | High |
| CFG-003 | Outputs | Page hangs; only manual disconnect/reconnect recovers. | High |
| CFG-004 | Receiver / IBUS | IBUS setting saves, but the UART0 IBUS receiver is not recognised; FC also does not enter failsafe. Old firmware responded to the same receiver. | Critical |
| CFG-005 | Programming | Page opens, but an always-true condition does not activate. | High |
| CFG-006 | Tuning | Clicking the page disconnects immediately. | High |
| CFG-007 | Modes | New mode entry reports `EEPROM Saved`, but disappears after reboot. | High |
| CFG-008 | GPS | Page opens; no GPS connected, so configuration is untested. | Test gap |
| CFG-009 | Alignment | Page hangs; only manual disconnect/reconnect recovers. | High |
| CFG-010 | Mission Control | Opens and disconnects immediately; log reports `Offset is outside the bounds of the DataView`. | High |
| CFG-011 | OSD | Loads slowly but opens; layout editing untested. | Medium |
| CFG-012 | LED Strip | Page hangs. | High |
| CFG-013 | Sensors | Page opens and displays sensor data normally. | Pass |
| CFG-014 | Logs / Blackbox | Not exercised; no expected function yet. | Test gap |

## Details

### CFG-001 — Status page first load can remain blank

Observed on the first connection after opening Configurator. A retry or a
manual reconnect sometimes makes the page load.

Bridge evidence from one failing first connection:

```
0x24   MSP_FEATURE       request -> 4-byte reply
0x2010 MSP2_INAV_MIXER   request -> 9-byte reply
(no 0x2003 MSP2_INAV_MISC)
(no 0x1009 MSP2_CF_SERIAL_CONFIG)
```

On a later successful attempt the same sequence contained the missing commands:

```
0x2010 MSP2_INAV_MIXER   -> 9 bytes
0x2003 MSP2_INAV_MISC    -> 41 bytes
0x1009 MSP2_CF_SERIAL_CONFIG -> 36 bytes
```

The `0x2010` reply was byte-identical in both cases:

```
00 00 00 01 00 18 00 00 08
```

No `$X!` error frame was emitted. The Status page load chain therefore stopped
after `MSP2_INAV_MIXER` before it requested `MSP2_INAV_MISC` and the serial
configuration. Root cause is not yet established; it is not a malformed
`MSP2_INAV_MIXER` payload. While this happens the tab is stuck and other
function pages cannot be opened.

### CFG-002 — Mixer activation condition reports Logic Condition 0

The Mixer page eventually opens, but four rules show activation condition
`Logic Condition 0`. Changing them to `Always`, saving and rebooting returns
them to `Logic Condition 0`.

Expected: `Always` survives a save/reboot cycle.
Actual: the condition reverts to `Logic Condition 0`.

Likely area: `MSP2_INAV_SERVO_MIXER` condition byte and its persistence path.
Do not close until the value is read back after `MSP_EEPROM_WRITE` and a real
reboot.

### CFG-003 — Outputs page hangs

Opening Outputs leaves the page stuck. Manual disconnect and reconnect is the
only recovery. No root cause recorded yet.

### CFG-004 — IBUS receiver is not recognised and failsafe is not asserted

The Receiver page opens. Changing the provider from CRSF to IBUS saves.
UART0 is connected to an IBUS receiver. The previous firmware responded to the
same receiver; the current firmware does not recognise it.

Root cause found on 2026-10-28: the firmware had no `receiver_type` parameter
(iNav `PG_RX_CONFIG.receiverType`). Configurator read `receiver_type`, received
`$X!`, and could not put the receiver into `SERIAL` mode. Only
`receiver2_type` existed. This also meant the pre-existing `serialrx_provider`
value was not tied to a valid primary receiver type.

Fix applied (not yet a closed issue):
- added `receiver_type` (`NONE/SERIAL/MSP/SIM`, iNav values 0..3) with a
  target-derived `SERIAL` default when a port is `FUNCTION_RX_SERIAL`;
- `rxApplyConfig()` now opens the primary serial receiver only for `SERIAL`;
  `NONE`/`MSP`/`SIM` leave it idle instead of pretending to be serial;
- `MSP_RX_CONFIG` byte 23 now reads and writes `receiver_type`, byte 0 remains
  `serialrx_provider`;
- old storage blobs load as parameter prefixes after the append;
- `get receiver_type` now returns `1` and `rx` now reports
  `provider IBUS / uart 0 / baud 115200`.

Remaining defect: with the IBUS receiver connected, `rx` still reports
`valid 0`, `ibus_bytes 0`, `ibus_servo 0`, `ibus_requests 0`; no channel frame
has been observed. The FC also does not enter failsafe while the link is
invalid. The receiver-type selection is fixed, but the physical IBUS link and
failsafe behaviour remain unverified and open.

Expected:
- `rx` reports the IBUS provider and a valid link with channel values.
- Loss of receiver frames eventually activates the configured failsafe.

This remains the highest-priority entry because it affects RC input and
failsafe safety, not only Configurator presentation.

### CFG-005 — Programming always-true condition does not activate

The Programming page opens. A condition configured as always true does not
become active.

Expected: an always-true condition activates without any other operand.
Actual: no activation.

Likely area: logic-condition evaluation/activator handling, or the Programming
page's condition-to-status mapping.

### CFG-006 — Tuning page disconnects immediately

Clicking Tuning disconnects the Configurator immediately. Capture the last
MSP requests before the disconnect before changing code. Candidate commands
include the rate-dynamics and EZ-tune paths; the exact failing command is not
yet recorded.

### CFG-007 — New Modes entries are not persisted

The Modes page opens. Adding an entry reports `EEPROM Saved`, but after a
reboot the new entry is absent.

Expected: the new mode range survives save and reboot.
Actual: only the pre-existing entries remain.

Likely area: mode-range write path and its storage block. Verify read-back
before reboot, then after reboot, and record both payloads.

### CFG-008 — GPS page configuration untested

The page opens. No GPS is connected, so no configuration result is claimed.

### CFG-009 — Alignment page hangs

Opening Alignment leaves the page stuck. Manual disconnect and reconnect is
required. No root cause recorded yet.

### CFG-010 — Mission Control disconnects with a DataView error

Opening Mission Control disconnects immediately. Configurator log:

```
Unexpected error: Offset is outside the bounds of the DataView
```

This is a response-length/parser mismatch. Capture the last command and its
reply length before the disconnect; do not patch by padding an arbitrary
payload.

### CFG-011 — OSD page loads slowly

The OSD page eventually opens, but loading is slow. Layout definition and
saving are untested. Record the commands and timings before deciding whether
this is a timeout, a missing response, or simply a large payload.

### CFG-012 — LED Strip page hangs

Opening LED Strip leaves the page stuck. Manual disconnect and reconnect is
required. The firmware already has LED-strip MSP handlers; check the page's
actual command sequence before changing them.

### CFG-013 — Sensors page works

The Sensors page opens and displays sensor data normally.

### CFG-014 — Logs and Blackbox not exercised

No functional expectation was established for these pages, so no result is
claimed. Treat them as untested, not as passing.

## 2026-11-04 update (firmware `5604e8b`)

CFG-011 is still open; its page re-test is not recorded. CFG-002's code path is
fixed, but its page re-test is also still unrecorded.

### CFG-002 — Mixer rules and Logic Condition 0

Two defects were recorded as one. The output-binding defect is fixed: the
`mix_N_*` table set `targetChannel` to the rule index, and default rule 2
(`src = 4`, throttle) pinned output index 2. `5604e8b` removed `mix_*` so PG 20
/ MSP `0x2021` / CLI `smix` is the only source; a rule-2 write (`target=2`,
`input=ROLL`) survived save and reboot over MSP.

The `Logic Condition 0` display is a separate, still-unresolved item. Firmware
reproduction is ruled out: factory reset writes `conditionId = -1` on all
slots (`pg.c:196-202`), 0x2020 reads that back as wire `0xFF`
(`msp_fc.c:1172-1175`), the setter accepts `-1..63` (`msp_fc.c:1219-1223`), and
the 400-byte PG 20 blob has a `_Static_assert` against `sizeof(mixerProfiles)`.
The remaining suspect is the Configurator's interpretation of entry[5], which
is not in this repository. Page re-test pending.

### CFG-011 — OSD page and layout editing

Two defects were fixed:

1. `MSP2_INAV_OSD_LAYOUTS` (`0x2012`) with an empty payload returned an MSP
   error frame; it now returns `(layoutCount, itemCount)` = `04 9f`.
2. Layout positions lived only in RAM and `osdInit()` ran after
   `storageLoad()`, so every `EEPROM SAVED` reverted the layout. The layout is
   now PG block 57 (storage v21), and the factory table is installed before the
   load.

Hardware check: item 15 (`OSD_ALTITUDE`) written as `c5 21`, saved, rebooted,
read back as `c5 21`. Page re-test pending.

Follow-up (2026-11-04, after the page was re-examined): the layout transfers but
the renderer draws only 14 of 159 declared items. `OSD_ROLL_PIDS`,
`OSD_PITCH_PIDS`, `OSD_YAW_PIDS` and `OSD_MESSAGES` are declared in the enum
and can be placed in a layout, yet `renderItem()` has no case for them and no
data source behind them, so they stay blank forever. The enum itself matches
iNav 8.0.0 index for index (160 entries, 0 differences); the gap is renderer
coverage, not the element table.


