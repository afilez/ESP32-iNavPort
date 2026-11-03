# O2 — Mixer

Status: draft
Layer: L1
Milestone: V4
Depends on: F1, L0 `setpoint.h`

## 1. Purpose

Map control axes to PWM channels through a per-channel table, so any airframe
is a parameter change rather than a code change.

## 2. Responsibilities

- Hold the per-channel parameters: source, rate, offset, reverse, neutral.
- Compute pulse widths from a control setpoint.
- Clamp to the active PWM range (default 1000..2000 us, valid 500..2500 us).
- Ship the conventional fixed-wing default table.

## 3. Interface

`main/control/mixer.h` (includes the L0 `setpoint.h` type):

```c
typedef enum {
    MIXER_SRC_NONE, MIXER_SRC_ROLL, MIXER_SRC_PITCH,
    MIXER_SRC_YAW, MIXER_SRC_THROTTLE
} mixerSource_t;

typedef struct {
    mixerSource_t src;
    q16_t rate;        /* microseconds at full deflection, signed, Q16.16 */
    q16_t offset;      /* microseconds, Q16.16 */
    bool  reverse;
    uint16_t neutral;  /* microseconds */
} mixerChannel_t;

void mixerInit(mixerChannel_t *table, uint8_t count);
void mixerApply(const controlSetpoint_t *ctl, uint16_t outUs[],
                uint8_t channelCount);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rate` | `q16_t`, Q16.16 us | -32768 | 32768 (exclusive) | 1.5e-5 us | Final pulse clamped to the active range |
| `offset` | `q16_t`, Q16.16 us | -32768 | 32768 (exclusive) | 1.5e-5 us | Final pulse clamped to the active range |
| `neutral` | `uint16`, us | 500 | 2500 | 1 us | Values outside the active range clamped before use |
| `outUs[]` | `uint16`, us | active range min (500..2500) | active range max (500..2500) | 1 us | Clamped at both ends; no wrap |

Range rule: the pulse range is a runtime, validated setting, not a fixed
physical band. `minUs` / `maxUs` below denote the active range supplied by the
output layer: default 1000..2000 us, valid 500..2500 us. A 90-degree servo uses
about 1000..2000 us, while a 180-degree servo typically needs about 500..2500 us,
so the endpoints belong to the airframe setting. The failsafe 1500 us pulse is
an input to this clamp like any other pulse. The 50 Hz frame is 20000 us, so a
2500 us pulse still fits.

## 4. Behaviour

Axis source: if `ctl->axesValid`, use `ctl->axis[]` directly (MANUAL); otherwise
normalize `rollDeg`/`pitchDeg`/`yawRateDps` by the configured limits and take
throttle from the setpoint (STAB/NAV).

Formula:

```
effectiveRate = reverse ? -rate : rate
outUs = clamp(neutral + effectiveRate * axis + offset, minUs, maxUs)
```

`minUs` / `maxUs` are the active range (default 1000/2000, valid 500..2500);
the mixer does not carry its own 1000..2000 constant.

- Axis values: roll/pitch in degrees normalized by the angle limit (so full
  deflection is +-1.0), yaw rate normalized by the rate limit, throttle 0..1.
- Default table:

| PWM | Source | Rate | Offset | Reverse | Neutral |
|---|---|---|---|---|---|
| 0 | roll | +500 | 0 | false | 1500 |
| 1 | pitch | +500 | 0 | false | 1500 |
| 2 | throttle | +1000 | 0 | false | 1000 |
| 3 | yaw | +500 | 0 | false | 1500 |
| 4..8 | none | 0 | 0 | false | 1500 |

- `MIXER_SRC_NONE` outputs the neutral.
- Servo direction is a parameter, never an assumption.

### 4.1 MSP2_INAV_SERVO_MIXER mapping

The Configurator mixer page exchanges one six-byte rule per output
(`MSP2_INAV_SERVO_MIXER` 0x2020 read, `MSP2_INAV_SET_SERVO_MIXER` 0x2021
write): `targetChannel i8`, `inputSource i8`, `rate i16`, `speed u8`,
`conditionId i8` (iNav 6.0 `src/main/flight/servos.h:107-115`).

- `targetChannel` is the output index 0..15; the 32 rules of each profile are
  emitted in output order.
- `inputSource` maps onto the project enum as
  `0 = stabilized roll = MIXER_SRC_ROLL`,
  `1 = stabilized pitch = MIXER_SRC_PITCH`,
  `2 = stabilized yaw = MIXER_SRC_YAW`,
  `3 = stabilized throttle = MIXER_SRC_THROTTLE`.
  `MIXER_SRC_NONE` has no iNav input source; the read emits input 0 with rate
  0, which the Configurator shows as an unused row.
- `speed` accepts 0..255 and `conditionId` accepts -1..63 (`-1` = always,
  wire `0xFF`).

Rate scale. iNav applies `input * rate / 100`, where a 500 us input swing is
one full deflection, so wire rate 100 is exactly the project's 500 us half
range. With `rate_us` the Q16.16 project rate and `wire` the iNav rate:

```
wire   = sign * round(abs(rate_us) * 100 / 500)   clamp 0..1000
rate_us = wire * 500 * 65536 / 100                = wire * 5 us in Q16.16
```

Equivalently, one wire unit is 5 us and 500 us reads as 100. The defaults
therefore read 100 on roll, pitch and yaw, and 200 on the 1000 us throttle.
The read clamps an out-of-range stored rate to the wire range; the setter
rejects `|wire| > 1000`.

Offsets, reverse and neutral deviation. iNav's six-byte rule carries none of
the project's `offset`, `reverse` or `neutral` fields. A write keeps the
existing offset and neutral of the target rule and encodes direction in the
sign of the rate: negative wire rate sets `reverse = true` and stores the
absolute rate. A read re-applies `reverse` as the sign of the rate and keeps
the offset/neutral in the parameter store. The project rule is authoritative;
the Configurator edits only source and rate through this command.

### 4.2 Rule slots versus usable outputs

Each mixer profile holds `MAX_SERVO_RULES` = 32 rule slots
(`mixer.h:59-60`: `MAX_SUPPORTED_SERVOS` 16, two rules per servo). The slot
count is a table size, not an output count. The usable output count is the
target's PWM capability:

```c
#define MIXER_USABLE_OUTPUTS(pwmChannels) mixerUsableOutputs(pwmChannels)
```

| Target | `TARGET_PWM_CHANNELS` | Usable outputs | Rule slots per profile |
|---|---|---|---|
| `FC_C6_GY87` (LEDC GPIO0/1/2/3/5) | 5 | 5 | 32 |
| `BRG_C6_LP_MSP_CRSF2_PWM` | 9 | 9 | 32 |
| `BRG_C6_LP_MSP_CRSF_IBUS_PWM` | 9 | 9 | 32 |
| `BRG_C6_LP_MSP_IBUS2_PWM` | 9 | 9 | 32 |
| no PWM HAL (bridge/STM32 targets) | undefined | 9 (legacy) | 32 |

Rules:

- `mixerInit(NULL, n)` installs at most `MIXER_USABLE_OUTPUTS(n)` rules for
  driving; the output layer passes the usable count (`TARGET_PWM_CHANNELS`), so
  a 5-output target drives five channels and leaves the tail rules unused.
- The tail rules are never deleted. `mixerLoadTable()` reads all 32 slots of
  the active profile, and `MSP2_INAV_SERVO_MIXER` (0x2020) reports two profiles
  of 32 rows each (384 bytes), so the mapping stays explicit.
- `MSP2_INAV_MIXER` (0x2010) reports `MAX_SUPPORTED_MOTORS` (12) and
  `MAX_SUPPORTED_SERVOS` (16); `mspFcServoCount()` returns 16
  (`msp_fc.c:628-633`). See `p1-msp-fc.md` §3.2.

### 4.3 The `mix_*` parameter mirror was removed (5604e8b)

The old model kept two sources for the same table: the PG 20 `mixerProfiles`
block and a nine-rule `mix_0..mix_8` parameter table. `importMixerFromParams()`
(`main/config/pg.c:233` before removal) copied the parameters into
`mixerProfiles[0]` on every `mixerProfilesReset()`, which `pgResetAll()` calls
during `storageLoad()`.

Mechanism of the symptoms:

1. The parameter macro `MIX_CHANNEL(n, src, rate, offset, reverse, neutral)`
   stored `targetChannel` implicitly as the rule index: `rule->targetChannel =
   i`. Rule 2 carried `src = 4` (throttle), so output index 2 — the third
   output in the 1-based Configurator view — was pinned to throttle.
2. `pgResetAll()` runs inside `storageLoad()` before `loadPGBlockRegion()`.
   When the PG 20 block was missing or rejected, `loadPGBlockRegion()` reset
   the block, and the reset path re-imported `mix_*` over whatever the
   Configurator had written through MSP `0x2021`.
3. The Configurator's condition column showed `Logic Condition 0` and reverted
   after save/reboot. This is a **separate defect from the output binding** and
   is not explained by `mix_*`: the parameter default was `-1`, the factory
   reset writes `conditionId = -1` on all 32 slots of both profiles
   (`pg.c:196-202`), the 0x2020 read emits wire `0xFF` for that value
   (`msp_fc.c:1172-1175`), and the 0x2021 setter accepts `-1..63`
   (`msp_fc.c:1219-1223`). The PG 20 blob is 400 bytes with a
   `_Static_assert` against `sizeof(mixerProfiles)` (`pg.c:47-48`), so the
   field is not truncated on save/load. Firmware-side reproduction is
   therefore ruled out; the remaining suspect is the Configurator's
   interpretation of entry[5], and that table is not in this repository.
   Treat the earlier "mix_* duplication caused Logic Condition 0" note as an
   unverified attribution.

Fix: `5604e8b` deleted the `mix_*` table and `importMixerFromParams()`. PG 20,
MSP `0x2021` and CLI `smix` are the only writers. Regression coverage:
`test/spec/test_msp_fc.c:2685` (wire 0 names logic condition 0, `0xFF` is the
always sentinel); `ctest` 72/72.

## 5. Error handling

- `channelCount` larger than the table: extra channels output neutral.
- Invalid neutral outside the active range: clamped to the nearest endpoint.
- Invalid active range (outside 500..2500, or `min >= max`): rejected by the
  owner of the range setting; the mixer never sees it.
- Inactive/unarmed throttle is zeroed by the output layer, not here.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 40 per channel |
| RAM | table in the parameter group |

## 7. Tests

- `test_mixer`: every source x channel, both rate signs, reverse flag,
  clamp at both ends.
- Default table reproduces aileron L/R, elevator, rudder, throttle.
- Full deflection produces the expected delta.
- Failing input: `neutral` set to 499 and to 2501 is clamped to the active
  endpoints, and full deflection never produces a pulse outside the active
  range; with 1000..2000 active the bounds are 1000 us and 2000 us, with
  500..2500 active they are 500 us and 2500 us.
- Failing input: `channelCount` larger than the table outputs neutral for the
  surplus channels instead of reading past the table.
- MSP rate scale: 500 us maps to wire 100, 1000 us to 200 and 5000 us to
  1000; negative and oversized wire rates are rejected by the inverse helper.
- MSP read/write round-trip: a written source/rate/reverse appears unchanged
  in `mixerRuleGet()` and in the 0x2020 reply, while offset and neutral keep
  their stored values.
- Capability: `MIXER_USABLE_OUTPUTS(5) == 5` and `(9) == 9`; on FC_C6_GY87
  `mixerGetChannelCount()` is 5 after
  `mixerInit(NULL, MIXER_USABLE_OUTPUTS(TARGET_PWM_CHANNELS))` while
  `mixerLoadTable()` still returns all 32 slots, so no configured rule is
  dropped.

## 8. Acceptance evidence

Test output and a scope capture of the five outputs at neutral and full
deflection. `MSP2_INAV_MIXER` byte 8 reports `MAX_SUPPORTED_SERVOS` (16) on
every target (`msp_fc.c:628-633`); `MSP_SERVO_CONFIGURATIONS` follows the same
16-slot ceiling. `test_mixer` covers the 5/9 usable-output derivation and the
32-slot rule table.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to support expo curves | no in V4 |
| 2 | Throttle idle offset | 0 |
| 3 | How the mixer receives the active range (it is not a compile-time constant) | pass `minUs`/`maxUs` into the mixer call |
