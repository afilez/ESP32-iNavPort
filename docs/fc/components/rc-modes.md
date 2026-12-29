# R2 — RC Mode Activation

Status: implemented; host-tested (26 cases, r58 semantics audit); defaults keep power-on MANUAL
Layer: L2
Milestone: V4
Depends on: R1, C1, O3, O5, N5

## 0. Provenance

iNav 8.0.0 is the reference for this component. The project keeps the same
table shape and the same 25 us wire representation; runtime parameter storage
and the derived output mode are local additions.

| Symbol | iNav reference | Difference |
|---|---|---|
| `boxId_e` | `tools/reference/inav/src/main/fc/rc_modes.h` (`boxId_e`) | 16 boxes are represented (ARM, ANGLE, HORIZON, NAV ALTHOLD, NAV RTH, NAV POSHOLD, MANUAL, FAILSAFE, NAV WP, AIR MODE, NAV LAUNCH, SERVO AUTOTRIM, AUTO TUNE, AUTO LEVEL TRIM, TURN ASSIST, PREARM); internal values are 0..15 in table order, not iNav's full 60-box enum; `BOXID_NONE` stays 255. KILLSWITCH is absent because iNav 8.0 removed it. |
| `channelRange_t` | `tools/reference/inav/src/main/fc/rc_modes.h:113-116` | identical (`startStep`, `endStep`) |
| `MODE_STEP_TO_CHANNEL_VALUE` / `CHANNEL_VALUE_TO_STEP` | `tools/reference/inav/src/main/fc/rc_modes.h:101-102` | same 25 us step and truncating conversion; the value-to-step direction clamps to `[0, 48]` exactly like iNav's `constrain()` |
| `modeActivationCondition_t` | `tools/reference/inav/src/main/fc/rc_modes.h:113-121` | identical field order (`modeId`, `auxChannelIndex`, `range`) |
| `MAX_MODE_ACTIVATION_CONDITION_COUNT` | `tools/reference/inav/src/main/fc/rc_modes.h` | 40 runtime slots; 12 slots are mirrored through the parameter table (`RC_MODES_PARAM_CONDITION_COUNT`) |
| `MODE_OPERATOR_*` | `tools/reference/inav/src/main/fc/rc_modes.h:124-127` | name `MODE_OPERATOR_OR/AND` kept; the operator is a parameter (`mode_operator`) instead of a parameter-group struct |
| `isRangeActive` | `tools/reference/inav/src/main/fc/rc_modes.c:154-166` | same half-open comparison over `rxGetChannelValue(auxChannelIndex + NON_AUX_CHANNEL_COUNT)`; an index beyond the published channel count returns false explicitly, and the offset is computed unsigned so a large index cannot wrap onto a non-aux channel |
| `updateActivatedModes` | `tools/reference/inav/src/main/fc/rc_modes.c:168-209` | same per-box specified/active counting and OR/AND rule; the mask is a `uint32_t` box mask instead of a bit array |
| `IS_RC_MODE_ACTIVE` | `tools/reference/inav/src/main/fc/rc_modes.h:136-139` | a function rather than a macro; reads the stored mask |
| `aux` CLI grammar | `tools/reference/inav/src/main/fc/cli.c:763-804` | same `aux <index> <permanentId> <auxChannel> <start> <end>`; `start`/`end` accept 900..2100 us or 0..48 steps; `aux operator` is a project extension |
| `MSP_MODE_RANGES` (34) | `tools/reference/inav/src/main/fc/fc_msp.c:746-755` | same 4-byte records `{permanentId, auxChannelIndex, startStep, endStep}`; unused slots are omitted |
| `MSP_SET_MODE_RANGE` (35) | `tools/reference/inav/src/main/fc/fc_msp.c` | 5-byte request (`slotIndex` + `{permanentId, auxChannelIndex, startStep, endStep}`), same as iNav; the handler validates the slot, permanent id, auxiliary index and both steps. |
| default mode activation table | `tools/reference/inav/src/main/fc/rc_modes.h` (table shape) | the project default binds only `BOXARM` on aux 0; every other slot is `BOXID_NONE`, so power-on cannot select an attitude mode |
| manual-first derivation guard | project addition (no iNav symbol) | `rcModesDeriveOutputMode()` returns STAB only for an active ANGLE/HORIZON box (plus NAV for an active NAV box with a valid solution); ARM, FAILSAFE, AIR MODE, MANUAL or no box all derive MANUAL |

## 1. Purpose

Replace the invented single-channel mode ladders introduced by `r17-channels`
with iNav's table of mode activation conditions. One table drives ARM, the
flight mode and the MSP/CLI view, so the bench behaviour and the Configurator
cannot disagree about which channel or range means what.

## 2. Responsibilities

- Store 40 runtime `modeActivationCondition_t` rows (12 parameter-backed) and one OR/AND operator.
- Evaluate a row against the receiver snapshot at 25 us resolution.
- Combine rows per box with the configured operator and publish a 32-bit mask.
- Map the mask onto `outputMode_t` and the NAV state using the documented
  project priority.
- Persist the table through C1 parameters and expose it through MSP and CLI.
- Own the 15-box name/permanent-id table used by `MSP_BOXNAMES`/`MSP_BOXIDS`.

It does not parse RC protocols (R1), run the navigation algorithms (N5) or
write PWM (O3).

## 3. Interface

`main/fc/rc_modes.h`:

```c
#define CHANNEL_RANGE_MIN        900
#define CHANNEL_RANGE_MAX        2100
#define CHANNEL_RANGE_STEP_WIDTH 25
#define MIN_MODE_RANGE_STEP 0
#define MAX_MODE_RANGE_STEP 48

typedef struct { uint8_t startStep, endStep; } channelRange_t;
typedef struct {
    boxId_e         modeId;
    uint8_t         auxChannelIndex;
    channelRange_t  range;
} modeActivationCondition_t;

typedef enum { MODE_OPERATOR_OR = 0, MODE_OPERATOR_AND = 1 } modeOperator_e;

bool rcModesInit(void);
void rcModesLoadConfig(void);
bool isRangeActive(uint8_t auxChannelIndex, const channelRange_t *range);
void updateActivatedModes(void);
void rcModesUpdateActivated(const rcChannels_t *rc);
bool IS_RC_MODE_ACTIVE(boxId_e boxId);
const char *rcModesBoxName(boxId_e boxId);
uint8_t rcModesBoxPermanentId(boxId_e boxId);
bool rcModesBoxFromPermanentId(uint8_t permanentId, boxId_e *out);
bool rcModesGetCondition(uint8_t index, modeActivationCondition_t *out);
bool rcModesSetCondition(uint8_t index, const modeActivationCondition_t *condition);
bool rcModesClearCondition(uint8_t index);
uint8_t rcModesUsedConditionCount(void);
modeOperator_e rcModesGetOperator(void);
bool rcModesSetOperator(modeOperator_e op);
uint32_t rcModesGetBoxMask(void);
boxId_e rcModesSelectedNavBox(void);
outputMode_t rcModesDeriveOutputMode(bool navValid);
```

The box table, in order, is also the `MSP_BOXIDS` order and the
`MSP_STATUS` flag bit order:

| Internal id | Name | `permanentId` |
|---|---|---|
| `BOXARM` (0) | `ARM` | 0 |
| `BOXANGLE` (1) | `ANGLE` | 1 |
| `BOXHORIZON` (2) | `HORIZON` | 2 |
| `BOXNAVALTHOLD` (3) | `NAV ALTHOLD` | 3 |
| `BOXNAVRTH` (4) | `NAV RTH` | 10 |
| `BOXNAVPOSHOLD` (5) | `NAV POSHOLD` | 11 |
| `BOXMANUAL` (6) | `MANUAL` | 12 |
| `BOXFAILSAFE` (7) | `FAILSAFE` | 27 |
| `BOXNAVWP` (8) | `NAV WP` | 28 |
| `BOXAIRMODE` (9) | `AIR MODE` | 29 |
| `BOXNAVLAUNCH` (10) | `NAV LAUNCH` | 36 |
| `BOXSERVOAUTOTRIM` (11) | `SERVO AUTOTRIM` | 37 |
| `BOXAUTOTUNE` (12) | `AUTO TUNE` | 21 |
| `BOXAUTOLEVELTRIM` (13) | `AUTO LEVEL TRIM` | 54 |
| `BOXTURNASSIST` (14) | `TURN ASSIST` | 35 |

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Out-of-range behaviour |
|---|---|---|---|---|---|
| `startStep` | `uint8_t` | 0 | 48 | 1 step = 25 us | values above 48 make the range unusable |
| `endStep` | `uint8_t` | 0 | 48 | 1 step = 25 us | values above 48 make the range unusable |
| channel value for `startStep` | `uint16_t` us | 900 | 2100 | 25 us | the row is active at `900 + startStep * 25` and above |
| channel value for `endStep` | `uint16_t` us | 900 | 2100 | 25 us | the row is active below `900 + endStep * 25`; the upper bound is exclusive |
| `auxChannelIndex` | `uint8_t` | 0 | 11 | 1 | maps to channel `4 + N`; `N >= channelCount - 4` is inactive |
| `modeId` | `boxId_e` | 0 | 14 | 1 | `BOXID_NONE` (255) marks an unused slot |
| `mode_operator` | `modeOperator_e` | 0 (OR) | 1 (AND) | 1 | anything else falls back to OR when loaded |
| `START`/`END` CLI and MSP input | integer | 0 | 48 steps, or 900 | 2100 us | invalid input clears the addressed slot |

Ranges are half-open: `[start, end)`. A row with `startStep >= endStep` is
unusable and never active. Steps are kept internally; conversion to and from
microseconds happens only at the CLI and MSP boundaries.

`CHANNEL_VALUE_TO_STEP()` truncates to the containing step
(`900 -> 0`, `924 -> 0`, `925 -> 1`, `2100 -> 48`) and clamps values outside
`[900, 2100]` to steps 0 or 48, matching iNav's `constrain()`. Clamping the
value is not clamping a live channel: evaluation compares the raw pulse against
`MODE_STEP_TO_CHANNEL_VALUE()`, so 899 is outside a range starting at step 0 and
2100 is outside a range ending at step 48.

## 4. Behaviour

Evaluation runs over the raw receiver snapshot. Each usable row whose channel
falls inside its range increments the active count for its box; each usable
row increments the specified count. For every box with at least one specified
row:

| Operator | Box active when |
|---|---|
| `MODE_OPERATOR_OR` | at least one specified row is active |
| `MODE_OPERATOR_AND` | every specified row is active |

The result is a 32-bit mask indexed by the internal `boxId_e` (15 bits used).
`IS_RC_MODE_ACTIVE()` reads that mask. `rcModesUpdateActivated()` evaluates a
caller-supplied frame (the O3 path); `updateActivatedModes()` evaluates the
current receiver snapshot.

The flight mode is a project choice, not an iNav symbol:

| Priority | Condition | Result |
|---|---|---|
| 2 | a NAV box active *and* `navValid` | `OUTPUT_MODE_NAV` (RTH > WP > POSHOLD > ALTHOLD) |
| 3 | `BOXMANUAL` active | `OUTPUT_MODE_MANUAL`; a pilot override over ANGLE/HORIZON |
| 4 | `BOXANGLE` or `BOXHORIZON` active | `OUTPUT_MODE_STAB` |
| 5 | otherwise (no box, ARM, FAILSAFE or AIR MODE only) | `OUTPUT_MODE_MANUAL` |

KILLSWITCH no longer exists in iNav 8.0 and is not part of this table. Navigation stays above `BOXMANUAL`
because iNav only enables manual passthrough while
`navigationRequiresAngleMode()` is false (`tools/reference/inav/src/main/fc/fc_core.c:740`);
`BOXMANUAL` still wins over ANGLE/HORIZON. `BOXFAILSAFE` is deliberately not
read by the derivation: on its own it falls through to MANUAL, and output
override during a link loss belongs to the failsafe layer (O4). Only ARM,
FAILSAFE and AIR MODE can be active without reaching STAB; STAB requires ANGLE
or HORIZON explicitly.

### 4.1 Manual-first contract

Power-on is MANUAL. The attitude loop has not been validated, so RC ->
mixer -> PWM must be a direct passthrough by default. Attitude and NAV modes
are opt-in: they are reachable only through an activation condition that the
operator configured explicitly. A default table that merely happens to leave
ANGLE inactive is not the guarantee; `rcModesDeriveOutputMode()` returns STAB
only when `BOXANGLE` or `BOXHORIZON` is active, and `OUTPUT_MODE_NAV` only for
an active NAV box with a valid solution. Everything else, including an active
`BOXARM`, `BOXFAILSAFE`, `BOXAIRMODE` or `BOXMANUAL`, derives MANUAL.
Re-enabling ANGLE/HORIZON/NAV in the compiled table is therefore not sufficient
to put an unvalidated PID on the outputs.

NAV box priority is RTH, then WP, then POSHOLD, then ALTHOLD. `navSetMode()` is
driven from the selected box: `NAV_RTH`, `NAV_WP`, `NAV_LOITER` for POSHOLD and
ALTHOLD, and `NAV_MANUAL` when no NAV box is active. Without a valid navigation
solution a NAV box does not reach `OUTPUT_MODE_NAV`: the mode falls back to
STAB while ANGLE or HORIZON is active, otherwise to MANUAL.

O3 consumes `BOXARM` only. The ARM box is evaluated on every output tick; a
held-high switch can arm as soon as the blockers clear. `s_armPrevious` is
written but not read, so there is no enforced low-to-high edge. A failsafe
clears the arm state; throttle gating and failsafe pulses are unchanged.

The compiled defaults are manual-first:

| Slot | Box | Aux | Start | End | Meaning |
|---|---|---|---|---|---|
| 1 | `BOXARM` | 0 (channel 5) | 24 (1500 us) | 48 (2100 us) | arm above 1500 us |
| 2..40 | `BOXID_NONE` | 0 | 0 | 0 | unused; no attitude or NAV mode |

Nothing except ARM is active out of the box, and the derivation guard keeps
MANUAL even if an unused slot is later given a range without an attitude box.

## 5. Error handling

- A NULL range, an unusable range, or an `endStep` above 48 returns false.
- An auxiliary index beyond the published channel count returns false; the
  `auxChannelIndex + NON_AUX_CHANNEL_COUNT` offset is computed unsigned, so an
  index near 255 cannot wrap onto a low channel.
- A row whose `modeId` is `BOXID_NONE` (or outside the 15-box table) is never
  specified and contributes no bit; a box with no conditions is inactive.
- A parameter that is absent leaves the compiled default in place; a value
  outside the box table loads as `BOXID_NONE`.
- `rcModesSetCondition()` rejects an index at or above 40 and a NULL condition.
- `MSP_SET_MODE_RANGE` rejects a payload that is not 5 bytes, an unknown
  permanent id, an auxiliary index outside the published channel count, or a step above 48.
- An invalid CLI `aux` argument clears the addressed slot and prints the
  reason.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 40 conditions (120 bytes) + operator + mask |
| Flash | 15 name/id rows, one evaluation loop |
| CPU | O(40) comparisons per control-slot tick (configured `looptime`, default 200 Hz) |

No allocation, no floating point.

## 7. Tests

`test_rc_modes` runs 26 cases and covers the table, the numeric boundaries and
the priority:

- box order/name/permanent-id table extended with PREARM (16 boxes, no renumbering);
- default table: one ARM condition, `rcModesUsedConditionCount() == 1`, and
  power-on with every auxiliary channel at 2000 us derives MANUAL (never STAB);
- range boundaries 899/900/1299/1300/1699/1700/2099/2100 us on both
  `isRangeActive()` and the snapshot path;
- `startStep == endStep` and `startStep > endStep` unusable, including a
  `{32, 16}` row that must set no mask bit;
- an auxiliary index beyond the channel count (aux 11 with a count of 15) and
  the wrap cases aux 255 / aux 252, which must not alias channel 3 / channel 0;
- `CHANNEL_VALUE_TO_STEP` truncation and clamping (0, 899, 900, 924, 925, 2075,
  2099, 2100, 2101 us);
- OR and AND with two and three conditions on the same box, duplicate rows,
  and the operator applied per box (one satisfied box active, one not);
- an unused `BOXID_NONE` slot with a usable range setting no bit;
- NAV priority RTH > WP > POSHOLD > ALTHOLD, and `BOXID_NONE` when none is active;
- NAV with a valid solution overriding ANGLE/HORIZON, falling back to STAB
  without one;
- `BOXMANUAL` overriding ANGLE/HORIZON while NAV still wins over MANUAL;
- `BOXFAILSAFE` behaviour (failsafe alone is MANUAL, not STAB);
- ARM-only and no-condition tables derive MANUAL;
- slot clearing.

`test_rc_output` covers a first-frame-active ARM input, a held ARM input,
a moved ARM aux channel and the unchanged failsafe
paths. `test_param`, `test_param_defaults`, `test_console` and `test_msp_fc`
cover the 49 new parameters, the `aux` grammar and the MSP wire form.

Failing-input cases required from these tests:

| Input | Expected |
|---|---|
| channel 899 us against a 900..2100 range | inactive |
| channel 2100 us against a 900..2100 range | inactive |
| `startStep == endStep` at 1500 us | inactive |
| `startStep > endStep` (`{32, 16}`) at 1500 us | inactive |
| aux 0 with a published count of 4 | inactive |
| aux 255 with all 16 channels published | inactive (no wrap onto channel 3) |
| `MANUAL` and `ANGLE` both active | MANUAL, not STAB |
| `MANUAL` + `ANGLE` + valid `NAV RTH` | NAV (iNav keeps navigation above manual passthrough) |
| `FAILSAFE` active alone | MANUAL, not STAB |
| unused `BOXID_NONE` slot with range 0..48 | no bit set |
| AND with one of two conditions active | inactive |
| `CHANNEL_VALUE_TO_STEP(0)` | 0 (clamped) |
| ARM active on the first frame | may arm once blockers clear; no edge latch |
| NAV valid but `navValid == false` with ANGLE active | STAB |
| `MSP_SET_MODE_RANGE` with start 49 | rejected |
| `MSP_SET_MODE_RANGE` with unknown permanent id | rejected |
| `aux 0 999 ...` | slot 0 cleared, error printed |

## 8. Acceptance evidence

- `test_rc_modes` (26 cases), `test_rc_output`, `test_param`, `test_param_defaults`,
  `test_console` and `test_msp_fc` pass under host ctest; the current
  host ctest run is 106/106. This document does not claim warning-free build status.
- `idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build` exits 0.
- Production code, tests and the current component contracts contain no
  reference to the removed single-channel parameters. Historical audit and
  evidence records still name them when describing the defect.
- The bench ARM range and channel still match the old behaviour: channel 5,
  active at 1500 us and above.

## 9. Open questions

- **Closed (2026-11-19):** `MSP_SET_MODE_RANGE` now takes the 5-byte iNav
  form `{slot, permanentId, auxChannelIndex, startStep, endStep}` and writes
  the addressed slot (`main/protocol/msp/msp_fc.c`). The old 4-byte
  derivation is no longer current.
- `BOXFAILSAFE` is a table box but plays no part in mode derivation; the
  failsafe layer (O4) owns output override. If a future failsafe policy needs
  to force MANUAL in the derivation, it must be specified there rather than
  inferred here.
- NAV ALTHOLD maps to `NAV_LOITER` because N5 has no altitude-hold state; N6
  currently only informs the throttle axis.
- The 25 us resolution means a 2100 us endpoint is never reachable through
  `rxGetChannelValue()`, which clamps to 2000 us. End 48 is therefore an
  upper bound, not an observable pulse.
