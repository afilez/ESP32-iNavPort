# O2 — Mixer

Status: implemented; current contract
Layer: L1
Milestone: V4
Depends on: F1, L0 `setpoint.h`

## 0. Provenance

References in this document are to `/home/felix/Downloads/inav/src/main/`
(iNav 8.0.0, `CMakeLists.txt` `project(INAV VERSION 8.0.0)`).

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `servoMixer_t` | `src/main/flight/servos.h:128-136` | `same`: `targetChannel u8`, `inputSource u8`, `rate i16`, `speed u8`, `conditionId i8` |
| `inputSource_e` | `src/main/flight/servos.h:23-88` | `reshape`: identical 0..38 values; the port stops at `INPUT_MIXER_TRANSITION` (38) and `INPUT_SOURCE_COUNT`, iNav continues to `INPUT_RC_CH34` (59) |
| `servoParam_t` | `src/main/flight/servos.h:145-150` | `same` fields and order; defaults `min`/`middle`/`max` = 1000/1500/2000 (`src/main/rx/rx.h:44-46`) supplied per TARGET |
| `MAX_SERVO_RULES` | `src/main/flight/servos.h:138` | `reshape`: 32 = 2 x 16; iNav is 36 = 2 x 18. The 16 ceiling is `CUSTOM` and no `D<n>`/`AGENTS.md` line records it — `UNRESOLVED` (§9) |
| `mixerProfile_t` | `src/main/flight/mixer_profile.h:23-27` | `reshape`: servo rules plus `mixer_config` only; iNav also carries `MotorMixers[]` here, the motor table lives in the project's `motorProfile` |
| `mixerConfig_t` | `src/main/flight/mixer_profile.h:13-23` | `reshape`: only `platformType`, `hasFlaps`, `motorstopOnLow`, `motorDirectionInverted`, `appliedMixerPreset`, `switchTransitionTimer` |
| `mixerApply` | `src/main/flight/servos.c:273-471` (`servoMixer()`) | `rename`; `reshape` signature: `(rc, ctl, outUs, count, dtUs)`; the rule loop and output scaling are `:401-455` |
| factory rule table | `src/main/flight/servos.c:76-87` (`Reset_servoMixers`) | `same`: every slot zero, `conditionId` -1; no default mixer is shipped |

## 1. Purpose

Map mixer inputs (`inputSource_e`) to PWM outputs through a per-profile rule
table, so any airframe is a parameter change rather than a code change.

## 2. Responsibilities

- Hold the per-output parameters: `min`, `max`, `middle`, `rate`
  (`servoParam_t`, one per `MAX_SUPPORTED_SERVOS`).
- Hold the per-profile rule table: 32 `servoMixer_t` rules, each naming a
  `targetChannel`, an `inputSource`, a `rate`, a `speed` and a `conditionId`.
- Accumulate every effective rule into the target output, scale the sum through
  the output's `servoParam_t`, and clamp it to `min`/`max`.
- Ship **no** default mixer: the factory table is empty and the airframe is
  provisioned by the operator.

References: `src/main/flight/servos.h:128-150`,
`src/main/flight/servos.c:76-87`, `:401-455`.

## 3. Interface

`main/control/mixer.h`, iNav-shaped:

```c
typedef struct {
    uint8_t targetChannel;   /* output index 0..MAX_SUPPORTED_SERVOS-1 */
    uint8_t inputSource;     /* inputSource_e value */
    int16_t rate;            /* [-1000, +1000]; 100 = full half throw */
    uint8_t speed;           /* 1 unit = 10 us/s; 0 = no limiting */
    int8_t  conditionId;     /* -1 = always true */
} servoMixer_t;

typedef struct {
    int16_t min;             /* us */
    int16_t max;             /* us */
    int16_t middle;          /* us */
    int8_t  rate;            /* [-125, +125] percent */
} servoParam_t;

void mixerApply(const rcChannels_t *rc, const controlSetpoint_t *ctl,
                uint16_t outUs[], uint8_t count, uint32_t dtUs);
```

`mixerApply` is the project's name for iNav `servoMixer()`; the input table it
reads is `inputSource_e`-indexed and carries the iNav mixer units (stabilised
and RC slots +-500, GVAR +-1000). `servoParams[]` is the per-output parameter
array.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `rule->targetChannel` | `uint8` | 0 | `MAX_SUPPORTED_SERVOS` - 1 (15) | 1 output | a rule with a higher target is skipped (`PROJECT_INTEGRATION`, `main/control/mixer.c:271-273`) |
| `rule->inputSource` | `uint8` (`inputSource_e`) | `INPUT_STABILIZED_ROLL` (0) | `INPUT_SOURCE_COUNT` - 1 (38) | 1 source | an id with no input slot contributes 0 (`PROJECT_INTEGRATION`, `main/control/mixer.c:274-277`) |
| `rule->rate` | `int16` | -1000 | 1000 | 1 % of half throw | sum saturates through the output clamp |
| `rule->speed` | `uint8` | 0 | 255 | 10 us/s | 0 disables the limiter |
| `rule->conditionId` | `int8` | -1 | 63 | 1 condition | -1 = always true; 0..63 index a logic condition (`src/main/programming/logic_condition.h:29`) |
| `servoParams->min`/`middle`/`max` | `int16` us | 500 | 2500 | 1 us | the effective output is constrained to `[min, max]` |
| `servoParams->rate` | `int8` % | -125 | 125 | 1 % | the scaled sum may exceed `min`/`max` and is then constrained |

The factory `servoParam_t` values are `min` 1000, `middle` 1500, `max` 2000
(`src/main/rx/rx.h:44-46`); a TARGET may supply a wider band per output.

References: `src/main/flight/servos.h:128-150`, `src/main/rx/rx.h:44-46`,
`src/main/flight/servos.c:412-422` (`speed * 10` us/s).

## 4. Behaviour

The loop is iNav `servoMixer()` (`src/main/flight/servos.c:401-455`), verbatim
in shape:

```
for every effective rule i (i < servoRuleCount):
    inputRaw     = inputTable[rule.inputSource]
    inputLimited = rateLimitFilterApply4(state[i], inputRaw, rule.speed * 10, dT)
    servo[rule.targetChannel] += (inputLimited * rule.rate) / 100

for every output j:
    servo[j]  = (servoParams[j].rate * servo[j]) / 100
    servo[j] *= (servo[j] > 0) ? (max - middle) / 500 : (middle - min) / 500
    servo[j] += servoParams[j].middle
    servo[j]  = constrain(servo[j], servoParams[j].min, servoParams[j].max)
```

- `servoRuleCount` is the index of the first rule whose `rate` is 0: the table
  is a prefix, not a sparse array (`src/main/flight/servos.c:208-224`).
- The rule sum is in +-500 mixer units per stabilized slot, so `rate` 100 is
  one full half throw and `servoParams.rate` 100 leaves it unchanged.
- `conditionId` -1 is "always true"; any other id must be set, otherwise the
  rule's input is forced to 0 (`src/main/flight/servos.c:410-413`,
  `src/main/programming/logic_condition.c:1018-1024`).
- While disarmed, every output fed by `INPUT_STABILIZED_THROTTLE` or
  `INPUT_RC_THROTTLE` is replaced by `motorConfig()->mincommand`
  (`src/main/flight/servos.c:458-471`).
- **No default mixer is shipped.** `Reset_servoMixers()` zeroes all rules
  (`targetChannel` 0, `inputSource` 0, `rate` 0, `speed` 0, `conditionId` -1,
  `src/main/flight/servos.c:76-87`), and the empty table makes every output
  read `servoParams[j].middle` (1500 us by default). The airframe is
  provisioned through MSP `0x2021`, CLI `smix` or the PG 20 block; the project
  factory reset is `resetMixerFactory()` (`main/config/pg.c:342-359`), which
  keeps the two profile shells and zero rules — a project integration binding,
  not a behaviour change.

References: `src/main/flight/servos.c:76-87`, `:208-224`, `:401-455`,
`:458-471`; `src/main/flight/servos.h:128-150`.

### 4.1 MSP2_INAV_SERVO_MIXER mapping

The Configurator mixer page exchanges one rule at a time:
`MSP2_INAV_SERVO_MIXER` 0x2020 read (`src/main/fc/fc_msp.c:532-556`) and
`MSP2_INAV_SET_SERVO_MIXER` 0x2021 write (`src/main/fc/fc_msp.c:2281-2296`).
The read emits `MAX_SERVO_RULES` six-byte rules per profile, the write takes a
7-byte payload whose first byte is the rule index.

- `targetChannel` is the output index; rule order is the table order, not the
  output order — two rules may feed one output.
- `inputSource` is an `inputSource_e` value. The four stabilized slots are
  0 = roll, 1 = pitch, 2 = yaw, 3 = throttle; the raw stick slots follow at
  4..7 (`src/main/flight/servos.h:23-31`). An empty rule reads
  `inputSource` 0 with `rate` 0.
- `rate` is written as the signed 16-bit value, [-1000, 1000]; the sign is the
  direction. `speed` 0..255, `conditionId` -1..63 (`0xFF` on the wire = -1 =
  always true).
- Output geometry (`min`, `max`, `middle`, `rate`) is **not** part of this
  command; it lives in `servoParams` and is exchanged by
  `MSP_SERVO_CONFIGURATIONS` (`src/main/flight/servos.h:145-150`).
- Rate scale: one wire unit is 1 % of half throw, and a full half throw is
  500 us, so one wire unit is 5 us. `rate = 100` is 500 us.

References: `src/main/fc/fc_msp.c:532-556`, `:2281-2296`;
`src/main/flight/servos.h:23-31`, `:128-150`.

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
| `FC_C6_GY87` (7 output slots) | 7 | 7 | 32 |
| no PWM HAL | undefined | 9 (legacy) | 32 |

Rules:

- `mixerSetUsableOutputs(n)` fixes how many mixes are driven; the output layer
  installs the runtime PWM count, so a 7-output target drives seven channels and
  leaves the tail rules unused.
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
Fix: `5604e8b` deleted the `mix_*` table and `importMixerFromParams()`. PG 20,
MSP `0x2021` and CLI `smix` are the only writers. Regression coverage:
`test/spec/test_msp_fc.c:2685` (wire 0 names logic condition 0, `0xFF` is the
always sentinel); `ctest` 72/72.

### 4.4 Reversible motors (3D)

`mmixApply()` ports iNav 8.0 `mixTable()` plus the analog `writeMotors()`
branch when `FEATURE_REVERSIBLE_MOTORS` is set (`src/main/flight/mixer.c:225-267,
562-594, 422-445`).  The direction deadband is 1500 +/- `3d_deadband_throttle`;
`rc >= high` selects forward and `rc <= low` selects reverse while the centre
band retains the previous direction.  Forward output maps
`throttleDeadbandHigh..2000` onto `3d_deadband_high..2000`; reverse maps
`min_command..throttleDeadbandLow` onto `min_command..3d_deadband_low`.
Stabilization gains are halved (`mixerScale = 0.5`).  `SET_REVERSIBLE_MOTORS_FORWARD`
forces the first pass after arming to forward, and disarmed/stopped motors use
`3d_neutral`.  The four C1 parameters are appended at the parameter-table tail
and mirrored by MSP_3D/MSP_SET_3D (0x007C/0x00D9); `paramVersion()` is 15 and
`STORAGE_VERSION` is 35.

## 5. Error handling

- `count` larger than the output parameter array: the surplus slots are not
  written; no rule target beyond `MAX_SUPPORTED_SERVOS` exists.
- `servoParams.min` / `max` outside 500..2500, or `min >= max`: rejected by the
  owner of the output range; the mixer never sees it.
- A rule whose `conditionId` names a false logic condition contributes 0.
- Unarmed throttle outputs are replaced by `mincommand` in the mixer itself
  (`src/main/flight/servos.c:458-471`); the disarmed override for the remaining
  slots is the output layer's policy (`o3-output-layer.md` §12).

References: `src/main/flight/servos.c:409-413`, `:458-471`.

## 6. Resource budget

| Item | Value |
|---|---|
| Cycles | < 40 per rule |
| RAM | table in the parameter group |

## 7. Tests

- `test_mixer`: every `inputSource_e` slot x target, both rate signs, the
  per-rule speed limiter, and the `min`/`max` clamp at both ends.
- Empty table: every output equals `servoParams[i].middle` and the rule count
  is 0 (`src/main/flight/servos.c:208-224`).
- Provoke: a first rule with `rate == 0` terminates the table, so a later rule
  with a non-zero rate is not applied.
- Failing input: `servoParams.rate` above 125 is rejected; `min` 500 and `max`
  2500 produce the widest band, and full deflection never leaves `[min, max]`.
- Failing input: `count` larger than the output array writes nothing past the
  last slot.
- MSP rate scale: `rate` 100 is 500 us, 200 is 1000 us, 1000 is 5000 us; the
  signed 16-bit value round-trips unchanged.
- MSP read/write round-trip: a written `targetChannel`/`inputSource`/`rate`/
  `speed`/`conditionId` appears unchanged in the 0x2020 reply.
- Capability: `MIXER_USABLE_OUTPUTS(5) == 5` and `(9) == 9`;
  `mixerSetUsableOutputs()` shortens the driven count while
  `mixerLoadTable()` still returns all 32 slots, so no configured rule is
  dropped.

## 8. Acceptance evidence

Test output and a scope capture of the driven outputs at `middle` and full
deflection. `MSP2_INAV_MIXER` byte 8 reports `MAX_SUPPORTED_SERVOS` (16) on
every target (`msp_fc.c:628-633`); `MSP_SERVO_CONFIGURATIONS` follows the same
16-slot ceiling. `test_mixer` covers the 5/9 usable-output derivation and the
32-slot rule table.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to support expo curves | no in V4 |
| 2 | `MAX_SUPPORTED_SERVOS` is 16 where iNav 8.0.0 has 18 (`src/main/flight/servos.h:23`); no `D<n>` decision records the narrower ceiling | `UNRESOLVED`: either raise to 18 or add the decision row |
| 3 | How the mixer receives the active output range (it is not a compile-time constant) | `servoParams[]`, installed per TARGET before `mixerApply()` |
