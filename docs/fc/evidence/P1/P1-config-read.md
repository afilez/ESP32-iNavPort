# P1 / config-read (2026-10-23)

Input revision: `docs/fc/components/p1-msp-fc.md` (unchanged) plus the
Configurator read-only configuration request.
Produced:
- `main/protocol/msp/msp_fc.c`
- `main/protocol/msp/msp_fc.h`
- `test/spec/test_msp_fc.c`
- `docs/fc/evidence/P1/P1-config-read.md`

No `fc_main.c`, config, CLI, CMake or other test file changed.

## Commands

```
cd /home/felix/Downloads/sensor_converter/.work/r1-msp
cmake -S test -B test/build          -> exit 0
cmake --build test/build -j          -> exit 0
ctest --test-dir test/build --output-on-failure
                                     -> 49/49 passed, 0 failed
./test/build/test_msp_fc             -> 48 Unity tests, 0 failures
```

`gcc -std=c11 -Wall -Wextra -Wpedantic -c main/protocol/msp/msp_fc.c` -> exit 0.
No IDF build was run in this copy (forbidden by the task).

## Payloads

Little endian for every multi-byte field.

| Command | Value | Bytes | Layout |
|---|---|---|---|
| `MSP_FEATURE_CONFIG` | 36 | 4 | feature bitmask u32 |
| `MSP_BOARD_ALIGNMENT` | 38 | 6 | roll, pitch, yaw int16 (deci-degrees) |
| `MSP_RC_TUNING` | 111 | 11 | u8 rcRate = 100, u8 rcExpo, u8 rates[3] (R,P,Y), u8 dynThrPID, u8 thrMid, u8 thrExpo, u16 tpa breakpoint, u8 yaw expo |
| `MSP_PID` | 112 | 12 | 4 slots x (P u8, I u8, D u8): roll, pitch, yaw, level |
| `MSP_MOTOR_CONFIG` | 131 | 7 | minthrottle u16, maxthrottle u16, mincommand u16, motor count u8 |

`MSP_PID` slot order is roll, pitch, yaw, level (`MSP_FC_PID_ROLL..LEVEL`).
Each Q16 gain is converted with `byte = round(Q16 * 100 / 65536)`, clamped to
0..255, so 0.05 -> 5 and 1.00 -> 100: the byte carries hundredths of the unit
gain. `MSP_RC_TUNING` rcRate8 is the iNav compatibility constant 100, not a
snapshot field.

Reference citations:
- iNav 7.1.0-RC1 `src/main/fc/fc_msp.c:681-691` (`MSP_RC_TUNING`: u8 100, u8 rcExpo,
  3 x u8 rates, u8 dynPID, u8 rcMid8, u8 rcExpo8, u16 pa_breakpoint, u8 yawExpo)
- iNav 7.1.0-RC1 `src/main/fc/fc_msp.c:978-982` (`MSP_BOARD_ALIGNMENT`: 3 x u16 from
  `boardAlignment()->*DeciDegrees`)
- iNav 7.1.0-RC1 `src/main/fc/fc_msp.c:974-976` (`MSP_FEATURE`: u32 `featureMask()`)
- iNav 7.1.0-RC1 `src/main/msp/msp_protocol.h:130,133,248` (command numbers 36, 38, 111)
- Cleanflight `src/main/msp/msp.c:1249-1255` (`MSP_PID`: 3 x u8 per PID item),
  `src/main/msp/msp_protocol.h:257` (112)
- Cleanflight `src/main/msp/msp.c:1303-1310` (`MSP_MOTOR_CONFIG`: u16 min/max/
  mincommand, then u8 motor count), `src/main/msp/msp_protocol.h:278` (131)
- Cleanflight `src/main/msp/msp.c:718-719` (`MSP_FEATURE_CONFIG`: u32),
  `src/main/msp/msp_protocol.h:116` (36)
- Cleanflight `src/main/msp/msp.c:1208-1212` (board alignment, 3 x u16),
  `src/main/msp/msp_protocol.h:119` (38)

iNav 7.1.0-RC1 no longer implements `MSP_PID` (112) or `MSP_MOTOR_CONFIG` (131), so
their byte layout is taken from Cleanflight, which shares the MultiWii lineage
and the same command numbers.

## Weak hooks

Added to `msp_fc.h`, with zero/default implementations in `msp_fc.c`; no
production override and no `fc_main.c` edit.

| Hook | Default |
|---|---|
| `mspFcSnapshotRcTuning` | false -> rcRate 100, all other fields 0 |
| `mspFcSnapshotPid` | false -> 12 zero bytes |
| `mspFcSnapshotMotorConfig` | false -> min/max/mincommand 0, motor count 0 |
| `mspFcSnapshotFeatureConfig` | 0 -> 4 zero bytes |
| `mspFcSnapshotBoardAlignment` | false -> 0/0/0 deci-degrees |

## Tests

`test_msp_fc.c` grows from 36 to 48 Unity tests. New cases:

- `test_rc_tuning_default_source`, `test_rc_tuning_values`,
  `test_rc_tuning_reply_too_small`
- `test_pid_default_source`, `test_pid_q16_to_byte`,
  `test_pid_q16_clamped_to_byte`
- `test_motor_config_default_source`, `test_motor_config_values`
- `test_feature_config_default_source`, `test_feature_config_bitmask`
- `test_board_alignment_default_source`, `test_board_alignment_values`

They assert exact payload length, byte order, the absent-source default and the
Q16->byte clamp (negative and `INT32_MIN` -> 0, `INT32_MAX` and > 2.55 -> 255).

## Deviations

- `MSP_RC_TUNING` follows iNav's 11-byte v1 layout; the task text mentions
  "3 x int16", which does not exist in the iNav 7.1.0-RC1 serializer. Only the TPA
  breakpoint is 16-bit; yaw expo follows it as in `fc_msp.c:690`.
- `MSP_BOARD_ALIGNMENT` carries deci-degrees (iNav `*DeciDegrees`), not whole
  degrees.
- `MSP_MOTOR_CONFIG` reports only the four fields requested (7 bytes); the
  Cleanflight API 1.42 pole-count and DShot bytes are omitted.
- `MSP_PID` uses 4 slots (roll, pitch, yaw, level); iNav's larger PID item
  table is not exposed.

Next: component complete for this extension
Open questions: none.
