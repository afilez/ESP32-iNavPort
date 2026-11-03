# Alignment audit report — implementation logic

Recorded: 2026-11-04
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0)
Scope: every MSP command and CLI command present on both sides.

## Method

Eight parallel audits, each reading both implementations and comparing state
owner, payload order/units, defaults, clamps, side effects, error behaviour and
update timing. Wire-byte equality was not used as the criterion.

The per-shard detail is in `docs/fc/alignment/<shard>-result.md`. This report
is the index, the counts and the items that need attention. Every detail row
cites both sides as `path:line`.

## Counts

| Shard | Rows | `none found` | `UNVERIFIED` |
|---|---|---|---|
| `msp-a1` | 58 | 18 | 0 |
| `msp-a2` | 57 | 7 | 0 |
| `msp-c` | 11 | 1 | 0 |
| `msp-d1` | 26 | 8 | 0 |
| `msp-d2` | 25 | 7 | 0 |
| `msp-e` | 4 | 0 | 0 |
| `cli-a` | 30 | 1 | 2 |
| `cli-b` | 30 | 1 | 0 |
| **total** | **241** | **43** | **2** |

Rows with a difference: **%d**. The detailed wording is in the shard files.

## Items verified by the orchestrator

These were re-opened in the source after the subagents finished, because they
contradict existing notes in the tree.

### 0x2021 `MSP2_INAV_SET_SERVO_MIXER`

| Version | Payload |
|---|---|
| iNav 8.0 | 7 bytes: rule index u8 + one 6-byte rule (`src/main/fc/fc_msp.c:2243-2258`) |
| iNav 7.1 | 7 bytes, same shape (`/home/felix/Downloads/inav-6.0/src/main/fc/fc_msp.c:2135-2149`) |
| Project | N × 6 bytes, no index; the frame position is the rule index, 1..32 rules per frame |

The project's own comment (`main/protocol/msp/msp_fc.c:383-396`) claims iNav
carries 32 × 6 = 192 bytes. That is wrong for both 7.1 and 8.0. This is an
invented wire format, not a version difference.

### 0x1005 `MSP2_COMMON_MOTOR_MIXER`

Segment 2 is the next profile in iNav; the project zeroes it. Already recorded
as OPEN-008.

### 0x2010 `MSP2_INAV_MIXER`

motorCount is `MAX_SUPPORTED_MOTORS` in iNav and the physical MOTOR slot count
in the project. Already recorded as OPEN-010.

## Unverified rows

| Shard | Command | Reason |
|---|---|---|
| `cli-a` | `bootlog` | table entry is compiled only with `USE_BOOTLOG`; the referenced handler `cliBootlog` is not defined anywhere under `src/` (the only occurrence is the table line), so this tree cannot execute it |
| `cli-a` | `eleres_bind` | table entry is compiled only with `USE_RX_ELERES`; the referenced handler `cliEleresBind` is not defined anywhere under `src/` (only the table line exists) |

## Shard index


- `docs/fc/alignment/msp-a1-result.md` — MSP 0x0001-0x00FF (part 1)
- `docs/fc/alignment/msp-a2-result.md` — MSP 0x0000-0x00FF (part 2)
- `docs/fc/alignment/msp-c-result.md` — MSP 0x1000-0x1FFF
- `docs/fc/alignment/msp-d1-result.md` — MSP 0x2000-0x20FF (part 1)
- `docs/fc/alignment/msp-d2-result.md` — MSP 0x2000-0x20FF (part 2)
- `docs/fc/alignment/msp-e-result.md` — MSP 0x2100+
- `docs/fc/alignment/cli-a-result.md` — CLI (part 1)
- `docs/fc/alignment/cli-b-result.md` — CLI (part 2)

## Limits

- Subagent findings were spot-checked, not re-derived line by line. The three
  items above were re-opened by the orchestrator; the rest carries the
  subagent's citations.
- No wire capture exists. This report compares logic from source.
- The `none found` rows mean both handlers were opened and judged equivalent;
  they do not mean the surrounding data model is aligned (see the alignment
  debt in `docs/fc/fix-list.md`).
