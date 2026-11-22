> Historical record. Superseded; not a current source.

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

## Re-verification of the 43 `none found` rows

The original shard text was treated as the object under test: six independent
batches reopened both implementations and re-derived every claim, and the
orchestrator re-checked each newly surfaced discrepancy against the source.

| Verdict | Count |
|---|---|
| CONFIRMED | 27 |
| PARTIAL | 13 |
| REFUTED | 3 |

### Refuted rows

| Id | Name | Why the "none found" claim fails |
|---|---|---|
| 0x2001 | MSP2_INAV_OPTICAL_FLOW | iNav 8.0 defines `USE_OPFLOW` unconditionally (`src/main/target/common.h:107`); the only `#undef` is inside the `QSPI_BOOT_LOADER` block (`common.h:330`, `:372`). The reference build therefore emits `opflow.rawQuality` plus four u16 rates, while the project always returns nine zero bytes. The bytes coincide only when the sensor data is zero. |
| 0x200B | MSP2_INAV_MC_BRAKING | `USE_MR_BRAKING_MODE` is defined unconditionally at `src/main/target/common.h:84`, so iNav emits the 14-byte nav-braking record (`fc_msp.c:1636-1643`); the project answers with zero bytes. |
| 0x200C | MSP2_INAV_SET_MC_BRAKING | Same flag: iNav accepts a 14-byte request and stores it (`fc_msp.c:3219-3227`); the project returns ERROR for every request (`msp_fc.c:3951-3958`). |

### Partial rows

| Id | Concrete difference |
|---|---|
| 0x0022 | Factory default differs: project slot 0 is `{BOXARM, 0, {24,48}}` (`main/fc/rc_modes.c:50-52`); iNav's PG array has no reset template, so the default wire record is `{0,0,0,0}` (`src/main/fc/rc_modes.c:55`). |
| 0x0024 | Feature-bit meaning differs: project `FEATURE_RX_PPM = 1<<0`, `FEATURE_VBAT = 1<<6` (`main/config/feature_map.h:17-18`); iNav 8.0 has `THR_VBAT_COMP = 1<<0`, `VBAT = 1<<1`, `SOFTSERIAL = 1<<6` (`src/main/fc/config.h:38-44`). The project default sets bit 6, which an iNav-8 host reads as SOFTSERIAL. |
| 0x0031 | Derived strip length is floored at 1 (`main/led/led_config.c:85`; mirror range 1..128 at `param_defaults.c:299`) while iNav's `updateLedCount()` can return 0; grid/orientation/ring state is not rebuilt. |
| 0x005A | `motor_pwm_protocol` default is 0 (STANDARD, `param_defaults.c:406`) vs iNav `ONESHOT125` (`src/main/fc/settings.yaml:995-999`); `motor_pwm_rate` has no consumer in the project output layer. |
| 0x00DB | After restoring defaults the project re-applies the 12 `pid_*` mirror parameters (`main/config/pg.c:162-169`, `:136-150`), so values written through `MSP2_COMMON_SET_SETTING` or storage import survive a "reset"; iNav `PG_RESET_CURRENT` restores the compiled template only. |
| 0x1001 | An out-of-range TZ written via 0x1002 is clamped by `paramSet` and reads back clamped; iNav stores verbatim and reads back the original. |
| 0x2008 | The write target is `controlRateProfiles[systemConfig.current_profile_index]` (`msp_fc.c:4276`), not the live rate-profile index; `rateprofile N` (`console.c:2560`) moves only the live index, so 0x2007 and 0x2008 can address different profiles. |
| 0x2014 | Baro/adsb fields are conditional on `USE_BARO`/`USE_ADSB` in iNav (`fc_msp.c:1558-1571`) but unconditional in the project; gforce is stored as an integer milli value instead of `float * 1000`. |
| 0x2026 | iNav latches conditions carrying `LOGIC_CONDITION_FLAG_LATCH` (`logic_condition.c:526`, `:542-543`) and forces 0 in CLI mode; the project has no latch handling and no CLI gate. |
| 0x2028 | State owner is the shared legacy block (`legacy_config.h:123`) instead of a dedicated PG, and the records have no runtime consumer. |
| 0x2029 | Same owner difference plus `int16_t` storage vs iNav `pid8_t` `uint16_t` (`pid.h:82-87`); wire bits are identical. |
| cli `get` | The project matches only `argv[1]` (`console.c:1228-1232`); iNav matches the whole remainder of the line, so `get a b` selects different entries. |
| cli `help` | Rendering shape matches, but text does not: `aux` has no args in iNav (`cli.c:4762`), the project prints two extra argument lines (`console.c:211-214`). |

### Confirmed rows

0x0001, 0x0002, 0x0003, 0x0005, 0x0026, 0x002A, 0x002E, 0x002F, 0x0030,
0x0032, 0x0034, 0x0050, 0x0058, 0x0059, 0x006C, 0x006F, 0x0075, 0x007F,
0x00D6, 0x00DD, 0x2007, 0x2012, 0x2016, 0x2022, 0x2023, 0x2048, 0x2060.

## Citation check

All 632 `.c`/`.h` citations in the eight shard files were resolved mechanically
against the two trees after the run:

| Result | Count |
|---|---|
| Resolved, line range valid | 630 |
| Out of range | 0 |
| Missing | 0 |
| Ambiguous | 0 |
| Build-generated file absent from a clean tree | 2 (`build/.../settings_generated.c`) |

The five names that exist in both trees (`battery.c`, `mixer.c`, `mixer.h`,
`rx.c`, `rx.h`) now carry an explicit repository path, and the shard headers
state the convention.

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

- All 632 source citations were resolved mechanically against both trees after
  the run (see "Citation check"); two point at iNav's build-generated
  `settings_generated.c`, which is absent from a clean tree.
- The 43 `none found` rows were re-derived independently in six batches, with
  the shard text treated as the object under test: 27 confirmed, 13 partial,
  3 refuted. The refutations and partial rows are listed above with source
  evidence.
- No wire capture exists. This report compares logic from source.
- The `none found` rows mean both handlers were opened and judged equivalent;
  they do not mean the surrounding data model is aligned (see the alignment
  debt in `docs/fc/fix-list.md`).
