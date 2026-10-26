# Evidence Store

Every claim in `03-interface-and-acceptance.md` points here. A gate is closed
only when the file exists and its command reproduces the stated result.

## Layout

```
evidence/
├── baseline/                 L-1 snapshot: sizes, boot log, ctest summary
├── F1/
│   ├── F1a-record.md         G-F1a numerical gate
│   ├── F1b-record.md         G-F1b cycle gate
│   └── F1c-record.md
├── <COMPONENT>/              one record per segment
│   └── <seg>-record.md
├── integration/              records that cross components or bind hardware
│   ├── console-hil.md        console, MSP and CLI against the board
│   └── ibus2-hardware.md     IBUS2 receiver slave, PWM path, bench limits
├── V0/ … V5/                 milestone acceptance captures
└── <batch>/open.md           deviations carried forward
```

## Segment record template

```
# <component> / <seg>
Input revision: <header hash or doc date>
Produced: <paths>
Build: <command> -> exit <code>
Tests: <command> -> <pass>/<fail>
Deviations: none | <list>
Next: <seg id> | component complete
Open questions: none | <list>
```

## Integration records

`integration/` holds records that bind the build to real hardware instead of
producing a code segment. They obey the rules below but replace the segment
template with a verified / not-verified table, so an observation is never
promoted into a timing or fidelity claim it did not measure.

## Rules

- No record means the segment is not complete.
- A record is written by the segment that produced the work, not later.
- A record is immutable; a re-run creates a new record with a date suffix.
- Evidence may be a log, a capture file or a plot; a claim without a file is
  not evidence.
- The baseline directory is filled before any L0 change, so a regression has a
  reference.
