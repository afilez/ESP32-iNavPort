# P1 — MSP Flight Controller Handlers

Status: implemented; HIL verified
Layer: L4
Milestone: V1
Depends on: P2 (transport), M4, B2

## 0. Provenance

Line numbers refer to the iNav 6.0 tree named in the root `AGENTS.md`
(`/home/felix/Downloads/inav-6.0`). The dispatcher is
`inav-6.0/src/main/fc/fc_msp.c`; `mspFcHandle()` corresponds to its
`mspFcProcessOutCommand()`.

| Message | Id | iNav 6.0 reference | Difference |
|---|---|---|---|
| `MSP_API_VERSION` | 1 | `src/main/fc/fc_msp.c:352-356` | None: protocol 0, API 2.5 |
| `MSP_FC_VARIANT` | 2 | `src/main/fc/fc_msp.c:358-360`, `src/main/msp/msp_protocol.h:70` (`INAV_IDENTIFIER`) | None: four bytes `INAV`, no NUL |
| `MSP_FC_VERSION` | 3 | `src/main/fc/fc_msp.c:362-366` | Same layout; the version values are project-defined (8.0.0) |
| `MSP_BOARD_INFO` | 4 | `src/main/fc/fc_msp.c:368-395` | 6 bytes only (board name + hardware revision); iNav appends the OSD flag, communication capabilities and the target name |
| `MSP_BUILD_INFO` | 5 | `src/main/fc/fc_msp.c:402-406` | Same 26-byte layout (11-byte date, 8-byte time, 7-byte revision); the values are build-time constants |
| `MSP_NAME` | 10 | `src/main/fc/fc_msp.c:1512-1520`, `src/main/msp/msp_protocol.h:104` | One NUL byte: this firmware has no craft-name parameter, so the name is empty rather than invented |
| `MSP_SET_NAME` | 11 | `src/main/fc/fc_msp.c:3107-3114`, `src/main/msp/msp_protocol.h:105` | Validates `dataSize <= 16` and ACKs; the name is not persisted |
| `MSP_DATAFLASH_SUMMARY` | 70 | `src/main/fc/fc_msp.c:312-324`, `src/main/msp/msp_protocol.h:174` | 13 bytes; the board has no dataflash, so flags are 0 and all three sizes are zero |
| `MSP_MODE_RANGES` | 34 | `src/main/fc/fc_msp.c:734-743` | Only configured slots are emitted (4 bytes each); iNav always emits all `MAX_MODE_ACTIVATION_CONDITION_COUNT` slots |
| `MSP_SET_MODE_RANGE` | 35 | `src/main/fc/fc_msp.c:1829-1852` | 4-byte request (permanent id, aux, start, end); iNav uses 5 bytes with a leading slot index |
| `MSP_MIXER` | 42 | `src/main/fc/fc_msp.c:1005-1007` | Sends 24 (custom airplane) instead of iNav's fallback 3 (quad X) |
| `MSP_STATUS` | 101 | `src/main/fc/fc_msp.c:429-449`, `src/main/fc/fc_msp_box.c:448-467` | Same 11-byte layout; `i2cErrorCount` is always 0 and `sensorStatus` sets only bit 0 (accelerometer present) |
| `MSP_RAW_IMU` | 102 | `src/main/fc/fc_msp.c:473-488` | Same order and wire scale; accel is converted from the +-16 g raw counts to 1 g = 512 and gyro from +-2000 dps raw counts to deg/s; the magnetometer is always zero |
| `MSP_SERVO` | 103 | `src/main/fc/fc_msp.c:491-493` | Length follows the outputs present (max 12); iNav sends a fixed `MAX_SUPPORTED_SERVOS` array |
| `MSP_MOTOR` | 104 | `src/main/fc/fc_msp.c:600-604` | Same 8 x `uint16` |
| `MSP_RC` | 105 | `src/main/fc/fc_msp.c:606-610` | 16 x `uint16` plus a trailing RSSI byte; iNav sends `channelCount` channels and no RSSI |
| `MSP_ATTITUDE` | 108 | `src/main/fc/fc_msp.c:612-616` | Same 6 bytes; roll/pitch are 0.1 deg, yaw is whole degrees (iNav `DECIDEGREES_TO_DEGREES(attitude.values.yaw)`) |
| `MSP_ANALOG` | 110 | `src/main/fc/fc_msp.c:652-657` | 6 bytes (vbat `uint8`, mAh `uint16`, RSSI `uint8`, amps `uint16`); iNav sends RSSI as `uint16`, so its reply is 7 bytes |
| `MSP_BOXNAMES` | 116 | `src/main/fc/fc_msp.c:757-761`, `src/main/fc/fc_msp_box.c:139-166` | Same encoding: every name is followed by `;` and there is no NUL byte; the box set is fixed at build time. `msp_protocol.h:252` defines 116; 117 is `MSP_PIDNAMES` (`msp_protocol.h:253`) and is not answered |
| `MSP_BOXIDS` | 119 | `src/main/fc/fc_msp.c:763-765`, `src/main/fc/fc_msp_box.c:168-177` | Same: one `uint8` permanent id per box, in the same order as the names and the status bits |
| `MSP_UID` | 160 | `src/main/fc/fc_msp.c:968-973` | Same 3 x `uint32` |
| `MSP_EEPROM_WRITE` | 250 | `src/main/fc/fc_msp.c:2496-2503` | Writes the parameter store through the storage hook; iNav also refuses the request while armed |

The reported `MSP_FC_VERSION` is a compatibility claim, currently 8.0.0 because
that is the inclusive lower bound of the range iNav Configurator 8.0.1 accepts
(`>= 8.0.0 && < 9.0.0`); the layouts implemented here were taken from a tree
labelled 6.0 but actually iNav 7.1.0-RC1, so a mismatch on any page should be
diffed against the version the client claims to speak.

## 1. Purpose

Answer iNav Configurator requests using the existing MSP parser and encoder.
This component only dispatches commands and fills payloads.

## 2. Responsibilities

- Map command IDs to handlers.
- Read attitude, raw IMU and status from the services.
- Produce payload bytes; framing and CRC belong to `msp_protocol.c`.
- Reply with an error result for unknown commands.

## 3. Interface

`main/protocol/msp/msp_fc.h`:

```c
bool mspFcHandle(const mspPacket_t *request, uint8_t *reply, int replySize,
                 int *replyLen);
```

Commands in V1 (payload bytes, no framing):

| Command | Value | Bytes | Payload |
|---|---|---|---|
| `MSP_API_VERSION` | 1 | 3 | protocol 0, API major 2, minor 5 |
| `MSP_FC_VARIANT` | 2 | 4 | `INAV`, no NUL |
| `MSP_FC_VERSION` | 3 | 3 | version major, minor, patch |
| `MSP_BOARD_INFO` | 4 | 6 | 4-character board name, `uint16` hardware revision |
| `MSP_BUILD_INFO` | 5 | 26 | 11-character date, 8-character time, 7-character revision |
| `MSP_NAME` | 10 | 1 | single NUL byte (empty craft name) |
| `MSP_SET_NAME` | 11 | 0 (ACK) | request: up to 16 name bytes, validated but not persisted |
| `MSP_DATAFLASH_SUMMARY` | 70 | 13 | flags `uint8` 0, sectors/totalSize/usedSize `uint32` 0 |
| `MSP_MODE_RANGES` | 34 | 4 per used slot | permanent id, aux index, start step, end step |
| `MSP_SET_MODE_RANGE` | 35 | 0 (ACK) | request: permanent id, aux index, start step, end step |
| `MSP_MIXER` | 42 | 1 | mixer id 24 (custom airplane) |
| `MSP_STATUS` | 101 | 11 | see §3.1 and §4 |
| `MSP_RAW_IMU` | 102 | 18 | 9 x `int16`: accel X, Y, Z, gyro X, Y, Z, mag X, Y, Z |
| `MSP_SERVO` | 103 | 2 per output | pulse width, microseconds |
| `MSP_MOTOR` | 104 | 16 | 8 x `uint16` pulse width |
| `MSP_RC` | 105 | 33 | 16 x `uint16` microseconds, then RSSI `uint8` |
| `MSP_ATTITUDE` | 108 | 6 | roll, pitch in 0.1 deg; yaw in whole degrees |
| `MSP_ANALOG` | 110 | 6 | vbat `uint8` 0.1 V, mAh `uint16`, RSSI `uint8`, amps `uint16` 0.01 A |
| `MSP_BOXNAMES` | 116 | `sum(strlen(name) + 1)` | active box names, each followed by `;` |
| `MSP_BOXIDS` | 119 | 11 | one permanent id per active box |
| `MSP_UID` | 160 | 12 | 3 x `uint32` |
| `MSP_EEPROM_WRITE` | 250 | 0 (ACK) | persists the parameter store |

`MSP_STATUS` layout, in order: `uint16 cycleTime`, `uint16 i2cErrorCount`,
`uint16 sensorStatus`, `uint32 modeFlags`, `uint8 currentProfile`.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| Command id (`mspPacket_t::cmd`) | `uint16` | 0 | 65535 | 1 | Unknown id: `*replyLen = 0`, return `false` |
| `replySize` | `int`, bytes | 0 | `INT_MAX` | 1 byte | Payload larger than `replySize`: return `false`, write nothing |
| `replyLen` | `int`, bytes | 0 | `replySize` | 1 byte | Never exceeds `replySize`; 0 on error |
| `MSP_ATTITUDE` roll | `int16`, 0.1 deg | -1800 | 1800 | 0.1 deg | Source is +-18000 cdeg; integer division by 10 |
| `MSP_ATTITUDE` pitch | `int16`, 0.1 deg | -899 | 899 | 0.1 deg | Source is +-8999 cdeg; integer division by 10 |
| `MSP_ATTITUDE` yaw | `int16`, whole deg | 0 | 359 | 1 deg | Source is 0..35999 cdeg; integer division by 100, wrapped modulo 360 |
| `MSP_RAW_IMU` accel | `int16`, 1 g = 512 | -16384 | 16384 | 4 raw LSB per wire LSB | Source is +-16 g (2048 LSB/g); saturates at `INT16_MIN`/`INT16_MAX` |
| `MSP_RAW_IMU` gyro | `int16`, deg/s | -2000 | 2000 | 16.384 raw LSB per deg/s | Source is +-2000 dps (32768 counts); saturates at `INT16_MIN`/`INT16_MAX` |
| `MSP_RAW_IMU` mag | `int16` | 0 | 0 | - | No magnetometer in the sample; always zero |

## 4. Behaviour

- Handlers read snapshots, never block.
- `MSP_FC_VARIANT` sends the iNav family identifier: four bytes `INAV`, no
  terminator (`msp_protocol.h:70`).
- `MSP_ATTITUDE` sends roll and pitch in 0.1 deg (centidegrees / 10) and yaw
  in whole degrees (centidegrees / 100, truncated, 0..359). This mirrors
  `DECIDEGREES_TO_DEGREES(attitude.values.yaw)` in `fc_msp.c:612-616`, where
  iNav's yaw is stored in 0.1 deg.
- `MSP_RAW_IMU` converts the raw sensor counts to iNav's wire scale instead of
  dumping the internal representation: accel 1 g = 512 (`fc_msp.c:476`), gyro
  in deg/s (`fc_msp.c:479`). Magnetometer fields are zero because
  `imuSample_t` carries no magnetometer.
- `MSP_STATUS` sends cycle time 2000 us (the 2 ms loop), `i2cErrorCount` 0,
  `sensorStatus` bit 0 set while an IMU sample exists, the box bitmask as
  `modeFlags`, and profile 0.
- Derived-mode bitmask contract: `modeFlags` is
  `rcModesGetBoxMask()` (`main/fc/rc_modes.h`), a 32-bit mask indexed by
  `boxId_e`. Bit N is the box whose permanent id is at index N of the
  `MSP_BOXIDS` reply and whose name is at index N of the `MSP_BOXNAMES`
  reply, because both replies are emitted in `boxId_e` order directly from
  the single table in `main/fc/rc_modes.c`. Bit 0 is `BOXARM` (permanent id
  0). The task layer must not rebuild or reorder this table.
- `MSP_BOXNAMES` and `MSP_BOXIDS` read `rcModesBoxName()` and
  `rcModesBoxPermanentId()`; there is no second box table. Names are
  semicolon-separated with a trailing `;` and no NUL byte, matching
  `serializeBoxNamesReply()`.
- A missing IMU or attitude sample is not an error: the handler still replies,
  with zeros, as iNav does when a sensor is absent.
- `MSP_NAME` replies one NUL byte because no craft-name parameter exists; the
  Configurator's `readString()` then sees `""` and skips assigning the name.
- `MSP_SET_NAME` accepts 0..16 payload bytes and returns an empty ACK; it does
  not persist the value because there is no craft-name parameter.
- `MSP_DATAFLASH_SUMMARY` mirrors iNav's `!USE_FLASHFS` branch: flags 0 and
  zero sectors, total size and used size.
- Unknown command: `*replyLen = 0` and return `false`; the transport sends a
  short error or nothing.
- No allocation; reply buffer is caller-owned.

## 5. Error handling

- Small reply buffer: return `false`, write nothing.
- Invalid snapshot (attitude not valid): `MSP_ATTITUDE` still replies with the
  last values; a missing sample is not an error.
- A handler never calls `printf`.

## 6. Resource budget

| Item | Value |
|---|---|
| Flash | < 3 KB |
| RAM | none beyond the reply buffer |
| Latency | < 100 us per request |

## 7. Tests

- `test_msp_fc`: byte-exact reply frames for each command.
- `MSP_FC_VARIANT`: the four bytes are `I`, `N`, `A`, `V` with no terminator.
- Attitude conversion: 9000 centideg -> 900 (90.0 deg) for pitch; 1234
  centideg yaw -> 12 whole degrees.
- Attitude yaw boundary: 35999 centideg -> 359 degrees and 3599 centideg -> 35
  degrees (the wire unit is whole degrees, not 0.1 deg).
- `MSP_STATUS`: reply length is exactly 11 bytes and cycle time, sensor status,
  mode flags and profile sit at offsets 0, 4, 6 and 10.
- Arm-bit mapping: with the default table and aux 0 at 1500 us,
  `updateActivatedModes()` sets `BOXARM`; the `MSP_STATUS` bit then maps back
  through the `MSP_BOXIDS` index to permanent id 0 (`BOXARM`).
- `MSP_RAW_IMU`: 2048 raw accel counts -> 512 (1 g = 512) and 164 raw gyro
  counts -> 10 deg/s.
- `MSP_BOXNAMES`: names in `boxId_e` order, each followed by `;`, payload
  length equal to the sum of `strlen(name) + 1`, last byte `;`.
- `MSP_BOXIDS`: permanent ids in `boxId_e` order; index N matches bit N of the
  status mask.
- Id 117 (`MSP_PIDNAMES`) is not answered with the box names.
- `MSP_NAME`: exactly one NUL byte.
- `MSP_DATAFLASH_SUMMARY`: exactly 13 zero bytes.
- `MSP_SET_NAME`: 16-byte and empty payloads ACK; 17 bytes are rejected with
  `*replyLen == 0` and no reply write.
- Configurator connect chain: `MSP_API_VERSION`, `MSP_FC_VARIANT`,
  `MSP_FC_VERSION`, `MSP_NAME`, `MSP_BUILD_INFO`, `MSP_BOARD_INFO`, `MSP_UID`,
  `MSP_BOXIDS` and `MSP_DATAFLASH_SUMMARY` are each fed through
  `mspProcessByte()` and every one produces a `$X>` reply.
- Reply buffer of 2 bytes does not overflow.
- Failing input: `replySize == 0` returns `false` and writes nothing.
- Failing input: a command id outside the table (for example 109) leaves
  `*replyLen == 0` and returns `false`.
- Failing input: `MSP_RAW_IMU` without a sample returns 18 zero bytes instead of
  rejecting the request.

## 8. Acceptance evidence

Test output and a Configurator session showing orientation and status.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | API version to advertise | 2.5 |
| 2 | Whether `MSP_STATUS` exposes ARM state | yes, bit 0 of the box mask (`BOXARM`) |
