# P1 — MSP Flight Controller Handlers

Status: implemented; HIL verified
Layer: L4
Milestone: V1
Depends on: P2 (transport), M4, B2

## 0. Provenance

The dispatcher is `tools/reference/inav/src/main/fc/fc_msp.c` in the local iNav 8.0.0 tree.
Line references below are 8.0.0 references.

| Message | Id | iNav 8.0.0 reference | Difference |
|---|---|---|---|
| `MSP_API_VERSION` | 1 | `src/main/fc/fc_msp.c:359` | None: protocol 0, API 2.5 |
| `MSP_FC_VARIANT` | 2 | `src/main/fc/fc_msp.c:365`, `src/main/msp/msp_protocol.h:96` (`INAV_IDENTIFIER`) | None: four bytes `INAV`, no NUL |
| `MSP_FC_VERSION` | 3 | `src/main/fc/fc_msp.c:369` | Same layout; the version values are project-defined (8.0.0) |
| `MSP_BOARD_INFO` | 4 | `src/main/fc/fc_msp.c:375` | 6 bytes only (board name + hardware revision); iNav appends the OSD flag, communication capabilities and the target name |
| `MSP_BUILD_INFO` | 5 | `src/main/fc/fc_msp.c:409` | Same 26-byte layout (11-byte date, 8-byte time, 7-byte revision); the values are build-time constants |
| `MSP_NAME` | 10 | `src/main/fc/fc_msp.c:1512`, `src/main/msp/msp_protocol.h:104` | Streams `systemConfig.craftName` bytes up to the NUL (0 bytes for the empty default) |
| `MSP_SET_NAME` | 11 | `src/main/fc/fc_msp.c:3107`, `src/main/msp/msp_protocol.h:105` | Validates `dataSize <= 16`, stores the payload verbatim and NUL-pads `craftName[17]` |
| `MSP_DATAFLASH_SUMMARY` | 70 | `src/main/fc/fc_msp.c:1163`, `src/main/msp/msp_protocol.h:174` | 13 bytes; the board has no dataflash, so flags are 0 and all three sizes are zero |
| `MSP_MODE_RANGES` | 34 | `src/main/fc/fc_msp.c:746` | All `MAX_MODE_ACTIVATION_CONDITION_COUNT` slots are emitted, 4 bytes each, as iNav does |
| `MSP_SET_MODE_RANGE` | 35 | `tools/reference/inav/src/main/fc/fc_msp.c` | 5-byte request `{slot, permanent id, aux, start, end}`, matching iNav; current handler is `main/protocol/msp/msp_fc.c` |
| `MSP_MIXER` | 42 | `src/main/fc/fc_msp.c:1043` | Sends 24 (custom airplane) instead of iNav's fallback 3 (quad X) |
| `MSP_STATUS` | 101 | `src/main/fc/fc_msp.c:436`, `src/main/fc/fc_msp_box.c:479` | Same 11-byte layout; `i2cErrorCount` is always 0 and `sensorStatus` sets only bit 0 (accelerometer present) |
| `MSP_RAW_IMU` | 102 | `src/main/fc/fc_msp.c:480` | Same order and wire scale; accel is converted from the +-16 g raw counts to 1 g = 512 and gyro from +-2000 dps raw counts to deg/s; the magnetometer is the physical Q15 gauss view converted with `round(q15*1090/32768)` (intentional deviation from iNav's normalized magADC) |
| `MSP_SERVO` | 103 | `src/main/fc/fc_msp.c:498` | Length follows the live output count (`TARGET_PWM_CHANNELS`, max 12); iNav sends a fixed `MAX_SUPPORTED_SERVOS` array |
| `MSP_MOTOR` | 104 | `src/main/fc/fc_msp.c:615` | Same 8 x `uint16`; a fixed-wing mixer has no motors, so every slot is zero |
| `MSP_SERVO_CONFIGURATIONS` | 120 | `src/main/fc/fc_msp.c:501` | 14 bytes per logical servo, `MAX_SUPPORTED_SERVOS` (16) entries on every target, the same shape iNav sends |
| `MSP_SET_SERVO_CONFIGURATION` | 212 | `src/main/fc/fc_msp.c:2193` | 1 + 14 bytes; the channel must be below `MAX_SUPPORTED_SERVOS` (16) |
| `MSP_RC` | 105 | `src/main/fc/fc_msp.c:621` | 16 x `uint16`, 32 bytes; iNav sends `channelCount` channels and no RSSI. The earlier 33-byte form made Configurator compute 16.5 channels and throw a DataView bounds error |
| `MSP_ATTITUDE` | 108 | `src/main/fc/fc_msp.c:627` | Same 6 bytes; roll/pitch are 0.1 deg, yaw is whole degrees (iNav `DECIDEGREES_TO_DEGREES(attitude.values.yaw)`) |
| `MSP_ANALOG` | 110 | `src/main/fc/fc_msp.c:669` | Same 7 bytes: vbat `uint8`, mAh `uint16`, RSSI `uint16`, amps `int16` |
| `MSP_BOXNAMES` | 116 | `src/main/fc/fc_msp.c:769` | Same encoding: every name is followed by `;` and there is no NUL byte; the box set is fixed at build time. `msp_protocol.h:247` defines 116; 117 is `MSP_PIDNAMES` (`msp_protocol.h:253`) and is not answered |
| `MSP_BOXIDS` | 119 | `src/main/fc/fc_msp.c:775` | Same: one `uint8` permanent id per box, in the same order as the names and the status bits |
| `MSP_UID` | 160 | `src/main/fc/fc_msp.c:1006` | Same 3 x `uint32` |
| `MSP_CALIBRATION_DATA` | 14 | `src/main/fc/fc_msp.c:1389`, `src/main/msp/msp_protocol.h:110` | Same 27-byte layout; the accel zero/gain come from C3, the mag zero/gain are the raw `magZero[3]`/`magGain[3]` (1024 unity), and the opflow scale has no source and reads zero |
| `MSP_SET_CALIBRATION_DATA` | 15 | `src/main/fc/fc_msp.c:2525`, `src/main/msp/msp_protocol.h:111` | Lengths 18/20/22/24 update the raw mag zero, ignore opflow and preserve the persisted gain; 26/27 update zero and gain; other lengths are rejected; no save, `MSP_EEPROM_WRITE` persists |
| `MSP_SET_REBOOT` | 68 | `tools/reference/inav/src/main/msp/msp_protocol.h:178`; no `case` in `fc_msp.c` | ACK only: this platform layer has no reboot hook, so the host must power-cycle or pulse RST |
| `MSP_EEPROM_WRITE` | 250 | `src/main/fc/fc_msp.c:2614` | Writes the parameter store through the forced storage hook; iNav also refuses the request while armed |
| `MSP_SELECT_SETTING` | 210 | `src/main/fc/fc_msp.c:1849`, `src/main/msp/msp_protocol.h:269` | Only profile 0 exists; any other index or a payload longer than one byte is rejected, and a valid request returns an empty ACK |
| `MSP_CURRENT_METER_CONFIG` | 40 | `src/main/fc/fc_msp.c:1036`, `src/main/msp/msp_protocol.h:136` | 7 bytes: scale i16, offset i16, type u8, capacity i16; read from the meter and battery parameters, not from a sensor |
| `MSP_SET_CURRENT_METER_CONFIG` | 41 | `src/main/fc/fc_msp.c:2896`, `src/main/msp/msp_protocol.h:137` | Same 7-byte request; writes scale/offset/type and maps the 16-bit capacity onto `battery_capacity` |
| `MSP_SENSOR_CONFIG` | 96 | `src/main/fc/fc_msp.c:1322`, `src/main/msp/msp_protocol.h:210` | Same 6-byte order; every byte is the sensor-hardware parameter of that class, so the reply is not a compile-time constant |
| `MSP_SET_SENSOR_CONFIG` | 97 | `src/main/fc/fc_msp.c:2438`, `src/main/msp/msp_protocol.h:211` | Same 6-byte request; validates every id before writing, then persists all six through `paramSet` |
| `MSP_RX_CONFIG` | 44 | `src/main/fc/fc_msp.c:1048` | 24 bytes; byte 0 is `serialrx_provider`, byte 23 is iNav `receiverType` (`0..3`). `maxcheck/mincheck` use iNav defaults, and `rx_min_usec`/`rx_max_usec` report the accepted band |
| `MSP_SET_RX_CONFIG` | 45 | `src/main/fc/fc_msp.c:2914` | 24 bytes; writes `serialrx_provider` and `receiver_type` together. The pulse/stick fields are validated but have no local parameter store |
| `MSP_RSSI_CONFIG` | 50 | `src/main/fc/fc_msp.c:1086`, `src/main/msp/msp_protocol.h:151` | One byte `rssi_channel` from the parameter; 0 disables channel RSSI |
| `MSP_SET_RSSI_CONFIG` | 51 | `src/main/fc/fc_msp.c:2958`, `src/main/msp/msp_protocol.h:152` | One-byte request 0..18 (`MAX_SUPPORTED_RC_CHANNEL_COUNT`, `rx/rx.h:88`); persisted through `paramSet` |
| `MSP_RX_MAP` | 64 | `src/main/fc/fc_msp.c:1090`, `src/main/msp/msp_protocol.h:169` | Four bytes from `rxInputConfig.channelMap`; the iNav AETR default is `00 01 03 02` |
| `MSP_SET_RX_MAP` | 65 | `src/main/fc/fc_msp.c:2968`, `src/main/msp/msp_protocol.h:170` | Exactly four bytes, each 0..3; validated as a whole before writing |
| `MSP_FAILSAFE_CONFIG` | 75 | `src/main/fc/fc_msp.c:1070`, `src/main/msp/msp_protocol.h:181` | 20-byte iNav layout mapped to the `failsafe_*` parameters plus `failsafe_throttle` |
| `MSP_SET_FAILSAFE_CONFIG` | 76 | `src/main/fc/fc_msp.c:2939`, `src/main/msp/msp_protocol.h:182` | 20-byte request; every enum and range is validated before the first write |
| `MSP2_INAV_MISC` | 0x2003 | `src/main/fc/fc_msp.c:820`, `src/main/msp/msp_protocol_v2_inav.h:24` | 41 bytes; the battery range at 16..40 comes from the battery parameters, the measured voltage/current stay zero |
| `MSP2_INAV_SET_MISC` | 0x2004 | `src/main/fc/fc_msp.c:2060`, `src/main/msp/msp_protocol_v2_inav.h:25` | Validates rssi channel, voltage source, capacity unit and PWM range before writing; the battery range is persisted through the C1 table |
| `MSP2_INAV_BATTERY_CONFIG` | 0x2005 | `src/main/fc/fc_msp.c:883`, `src/main/msp/msp_protocol_v2_inav.h:26` | 29 bytes from the active battery profile and the meter parameters |
| `MSP2_INAV_SET_BATTERY_CONFIG` | 0x2006 | `src/main/fc/fc_msp.c:2133`, `src/main/msp/msp_protocol_v2_inav.h:27` | 29-byte request; validates length, voltage source 0/1 and capacity unit 0/1 before touching any parameter |
| `MSP2_INAV_SELECT_BATTERY_PROFILE` | 0x2018 | `src/main/fc/fc_msp.c:3233`, `src/main/msp/msp_protocol_v2_inav.h:49` | One-byte index 0..2 sets `systemConfig.current_battery_profile_index` and persists through the save hook; out-of-range or longer payloads are rejected |
| `MSP_BATTERY_CONFIG` / `MSP_SET_BATTERY_CONFIG` | 32 / 33 | no iNav 8.0.0 handler | Not registered; iNav 8.0.0 has no handler, so an unregistered request gets the transport error frame instead of an empty ACK |
| `MSP_FEATURE` | 36 | `src/main/fc/fc_msp.c:1012`, `src/main/fc/config.h:50-68` | One `uint32` mask; bit 16 `FEATURE_LED_STRIP` follows the `feature_led_strip` parameter (project extension, default ON) |
| `MSP_LED_COLORS` | 46 | `src/main/fc/fc_msp.c:1109`, `src/main/io/ledstrip.h:25` | 16 × `{h u16, s u8, v u8}` = 64 bytes from `led_config.c`; defaults are iNav's 14-colour palette plus two black entries |
| `MSP_SET_LED_COLORS` | 47 | `src/main/fc/fc_msp.c:3006` | Exactly 64 bytes; all 16 colours are stored |
| `MSP_LED_STRIP_CONFIG` | 48 | `src/main/fc/fc_msp.c:1118`, `src/main/io/ledstrip.h:24` | 128 × legacy `uint32` = 512 bytes serialised from the stored fields; all-zero default |
| `MSP_SET_LED_STRIP_CONFIG` | 49 | `src/main/fc/fc_msp.c:3018` | 5-byte request (index u8 + legacy `uint32`); index < 128; fields are stored |
| `MSP_LED_STRIP_MODECOLOR` | 127 | `src/main/fc/fc_msp.c:1146`, `src/main/io/ledstrip.h:26-30` | 45 triples = 135 bytes: 6 modes × 6 directions, then 9 special colours, read from `led_config.c` |
| `MSP_SET_LED_STRIP_MODECOLOR` | 221 | `src/main/fc/fc_msp.c:3053`, `src/main/io/ledstrip.c:1042-1059` | 3-byte `{mode, direction, color}` validated like `setModeColor()` and stored |
| `MSP2_INAV_LED_STRIP_CONFIG_EX` | 0x2048 | `src/main/fc/fc_msp.c:1138`, `src/main/msp/msp_protocol_v2_inav.h:94` | 128 packed 5-byte `ledConfig_t` records = 640 bytes, serialised from the stored fields |
| `MSP2_INAV_SET_LED_STRIP_CONFIG_EX` | 0x2049 | `src/main/fc/fc_msp.c:3040`, `src/main/msp/msp_protocol_v2_inav.h:95` | 6-byte request (index u8 + packed 5-byte `ledConfig_t`); index < 128; fields are stored |
| `MSP2_COMMON_SERIAL_CONFIG` | 0x1009 | `src/main/fc/fc_msp.c:1094`, `src/main/msp/msp_protocol_v2_common.h:29` | 27 bytes: three 9-byte records for identifiers 0..2, built from `serial_port_N_function`/`serial_port_N_baud` |
| `MSP2_COMMON_SET_SERIAL_CONFIG` | 0x100A | `src/main/fc/fc_msp.c:2977`, `src/main/msp/msp_protocol_v2_common.h:30` | 9 bytes per entry; requires one supported function bit per port and validates the whole request before writing |
| `MSP2_PID` | 0x2030 | `src/main/fc/fc_msp.c:728`, `src/main/msp/msp_protocol_v2_inav.h:74` | Same 44-byte `PID_ITEM_COUNT × {P,I,D,FF}` u8 layout; the source is the live bank through `mspFcSnapshotPidBank` |
| `MSP2_SET_PID` | 0x2031 | `src/main/fc/fc_msp.c:1888`, `src/main/msp/msp_protocol_v2_inav.h:75` | Same request layout and `dataSize` check; the sink is `mspFcStorePidBank`, which applies the live axes and persists only the `pid_<axis>_<term>` parameters |
| `MSP2_INAV_SERVO_MIXER` | 0x2020 | `src/main/fc/fc_msp.c:532`, `src/main/flight/servos.h:107-115` | 384 bytes: two mixer profiles × 32 rules × 6-byte {targetChannel u8, inputSource u8, rate i16 LE, speed u8, conditionId i8}; active profile first |
| `MSP2_INAV_SET_SERVO_MIXER` | 0x2021 | `src/main/fc/fc_msp.c:2243` | Requests are 6-byte rules without iNav's leading rule index; `targetChannel` selects the rule; offset and neutral are preserved and reverse comes from the rate sign |
| `MSP2_INAV_MIXER` | 0x2010 | `src/main/fc/fc_msp.c:1534` | 9 bytes; byte 2 is the stored `mixerProfiles[active].mixer_config.motorstopOnLow` (shared with the `motorstop_on_low` setting and `0x2011`), byte 7 is `MAX_SUPPORTED_MOTORS` (12), byte 8 is `MAX_SUPPORTED_SERVOS` (16) |
| `MSP2_INAV_SET_MIXER` | 0x2011 | `src/main/fc/fc_msp.c:3127` | Stores the writable fields of the 9-byte descriptor including byte 2 `motorstopOnLow` and ignores the two trailing counts |
| `MSP2_COMMON_MOTOR_MIXER` | 0x1005 | `src/main/fc/fc_msp.c:599` | Empty payload: a fixed wing has no motor rules |
| `MSP2_COMMON_SET_MOTOR_MIXER` | 0x1006 | `src/main/fc/fc_msp.c:2291` | Accepts only an empty payload; any rule bytes are rejected |
| `MSP2_INAV_TIMER_OUTPUT_MODE` | 0x200E | `src/main/fc/fc_msp.c:4118`, `src/main/msp/msp_protocol_v2_inav.h:35` | Candidate targets return one `{timerId u8, outputMode u8}` per virtual timer (NOGYRO 7, GY87 6, S3 3) for an empty request; one-byte timer index returns that pair; longer or out-of-range requests are rejected. Output modes are iNav `AUTO/MOTORS/SERVOS/LED` from PG 1032 |
| `MSP2_INAV_SET_TIMER_OUTPUT_MODE` | 0x200F | `src/main/fc/fc_msp.c:4138`, `src/main/msp/msp_protocol_v2_inav.h:36` | Exactly 2 bytes `{timerId, outputMode}`; validates timer/mode and the shared armed output-mapping guard, then updates the timer config view; persists through save + reboot |
| `MSP2_INAV_OUTPUT_MAPPING_EXT2` | 0x210D | `src/main/fc/fc_msp.c:1608` (iNav 8.x EXT2) | Candidate targets return N fixed physical-slot records in sourceS order `{timerId=virtualTimer u8, usageFlags u32 LE, pinLabel u8}` (holes `0x00` included), followed by G Configurator 8.0.1 compatibility padding records `{0xFF, 0x04, 0}` where G is the hole count; legacy targets keep their existing output list |
| `MSP2_INAV_LOGIC_CONDITIONS_SINGLE` | 0x203B | iNav master `fc_msp.c` `mspFcLogicConditionCommand`, `msp_protocol_v2_inav.h:89` | One-byte index 0..63 returns that PG record (14 bytes); index >= 64 is an error |
| `MSP2_INAV_SET_LOGIC_CONDITIONS` | 0x2023 | iNav master `fc_msp.c` case `MSP2_INAV_SET_LOGIC_CONDITIONS`, `msp_protocol_v2_inav.h:65` | 15-byte request (index u8 + 14-byte record) writes the PG; invalid length or index is an error; `MSP_EEPROM_WRITE` persists |
| `MSP2_INAV_LOGIC_CONDITIONS_STATUS` | 0x2026 | iNav master `fc_msp.c` case `MSP2_INAV_LOGIC_CONDITIONS_STATUS`, `msp_protocol_v2_inav.h:68` | 64 × u32 condition values (256 bytes) from `logicConditionGetValue(i)`; the cache is filled by the per-frame `logicConditionUpdateTask()` |
| `MSP2_INAV_LOGIC_CONDITIONS` | 0x2022 | deprecated upstream | Not registered; the request receives the transport error frame |

The reported `MSP_FC_VERSION` is a compatibility claim, currently 8.0.0 because
that is the inclusive lower bound of the range iNav Configurator 8.0.1 accepts
(`>= 8.0.0 && < 9.0.0`); the layouts implemented here were taken from a tree
the local iNav 8.0.0 tree, so a mismatch on any page should be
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
| `MSP_NAME` | 10 | N | `craftName` bytes up to the NUL (0 for the empty default) |
| `MSP_SET_NAME` | 11 | 0 (ACK) | request: up to 16 name bytes, persisted in `systemConfig.craftName` |
| `MSP_DATAFLASH_SUMMARY` | 70 | 13 | flags `uint8` 0, sectors/totalSize/usedSize `uint32` 0 |
| `MSP_MODE_RANGES` | 34 | 4 per used slot | permanent id, aux index, start step, end step |
| `MSP_SET_MODE_RANGE` | 35 | 0 (ACK) | request: slot u8 + permanent id, aux index, start step, end step (5 bytes) |
| `MSP_MIXER` | 42 | 1 | mixer id 24 (custom airplane) |
| `MSP_FEATURE` | 36 | 4 | feature mask `uint32`; bit 16 follows `feature_led_strip` (default ON) |
| `MSP_LED_COLORS` | 46 | 64 | 16 × `{h u16, s u8, v u8}` from `led_config.c` |
| `MSP_SET_LED_COLORS` | 47 | 0 (ACK) | request: exactly 64 bytes, stored |
| `MSP_LED_STRIP_CONFIG` | 48 | 512 | 128 × legacy `uint32`; zero until a slot is written |
| `MSP_SET_LED_STRIP_CONFIG` | 49 | 0 (ACK) | request: index u8 0..127 + legacy `uint32` (5 bytes), stored |
| `MSP_LED_STRIP_MODECOLOR` | 127 | 135 | 45 × `{mode u8, direction u8, color u8}` from `led_config.c` |
| `MSP_SET_LED_STRIP_MODECOLOR` | 221 | 0 (ACK) | request: 3 bytes `{mode, direction, color}`, validated and stored |
| `MSP2_INAV_LED_STRIP_CONFIG_EX` | 0x2048 | 640 | 128 packed 5-byte `ledConfig_t` records |
| `MSP2_INAV_SET_LED_STRIP_CONFIG_EX` | 0x2049 | 0 (ACK) | request: index u8 0..127 + packed 5-byte `ledConfig_t` (6 bytes), stored |
| `MSP_STATUS` | 101 | 11 | see §3.1 and §4 |
| `MSP_RAW_IMU` | 102 | 18 | 9 x `int16`: accel X, Y, Z, gyro X, Y, Z, mag X, Y, Z |
| `MSP_SERVO` | 103 | 2 per output | pulse width, microseconds |
| `MSP_MOTOR` | 104 | 16 | 8 x `uint16` pulse width |
| `MSP_RC` | 105 | 33 | 16 x `uint16` microseconds, then RSSI `uint8` |
| `MSP_ATTITUDE` | 108 | 6 | roll, pitch in 0.1 deg; yaw in whole degrees |
| `MSP_ANALOG` | 110 | 7 | vbat `uint8` 0.1 V, mAh `uint16`, RSSI `uint16`, amps `int16` 0.01 A |
| `MSP_BOXNAMES` | 116 | `sum(strlen(name) + 1)` | active box names, each followed by `;` |
| `MSP_BOXIDS` | 119 | 11 | one permanent id per active box |
| `MSP_UID` | 160 | 12 | 3 x `uint32` |
| `MSP_CALIBRATION_DATA` | 14 | 27 | axis flags u8, 3 x accel zero i16, 3 x accel gain u16, 3 x mag zero u16, opflow scale u16, 3 x mag gain u16 |
| `MSP_SET_CALIBRATION_DATA` | 15 | 0 (ACK) | request: 18/20/22/24/26/27 bytes (3 x accel zero i16, 3 x accel gain u16, raw mag zero, opflow, raw mag gain when present) |
| `MSP_SET_REBOOT` | 68 | 0 (ACK) | request: 0 or 1 byte; the host must reset the board itself |
| `MSP_EEPROM_WRITE` | 250 | 0 (ACK) | persists the parameter store through the forced save |
| `MSP_SELECT_SETTING` | 210 | 0 (ACK) | request: 0 or 1 byte; profile 0 only |
| `MSP_CURRENT_METER_CONFIG` | 40 | 7 | scale i16, offset i16, type u8, capacity i16 |
| `MSP_SET_CURRENT_METER_CONFIG` | 41 | 0 (ACK) | request: scale i16, offset i16, type u8, capacity i16 |
| `MSP_RSSI_CONFIG` | 50 | 1 | `rssi_channel` u8; 0 = disabled |
| `MSP_SET_RSSI_CONFIG` | 51 | 0 (ACK) | request: one byte 0..18 |
| `MSP_RX_MAP` | 64 | 4 | `rxInputConfig.channelMap[0..3] - 1`, each 0..3; AETR by default |
| `MSP_SET_RX_MAP` | 65 | 0 (ACK) | request: exactly 4 bytes, each 0..3 |
| `MSP_FAILSAFE_CONFIG` | 75 | 20 | see §4 for the field order |
| `MSP_SET_FAILSAFE_CONFIG` | 76 | 0 (ACK) | request: the same 20-byte layout, validated as a whole |
| `MSP2_INAV_MISC` | 0x2003 | 41 | throttle/GPS/RSSI fields, then the battery range at 16..40 |
| `MSP2_INAV_SET_MISC` | 0x2004 | 0 (ACK) | request: 41 bytes, validated as a whole before writing |
| `MSP2_INAV_BATTERY_CONFIG` | 0x2005 | 29 | vbatscale u16, source u8, cells u8, four cell thresholds u16, current offset/scale u16, three capacities u32, unit u8 |
| `MSP2_INAV_SET_BATTERY_CONFIG` | 0x2006 | 0 (ACK) | request: the 29-byte layout above, validated as a whole |
| `MSP2_INAV_SELECT_BATTERY_PROFILE` | 0x2018 | 0 (ACK) | request: one-byte index 0..2 |
| `MSP2_COMMON_SERIAL_CONFIG` | 0x1009 | 27 | 3 x {identifier u8, functionMask u32 LE, msp/gps/telemetry/peripheral baud index u8} |
| `MSP2_COMMON_SET_SERIAL_CONFIG` | 0x100A | 0 (ACK) | request: 9 bytes per port; validates every record before writing |
| `MSP2_PID` | 0x2030 | 44 | 11 × {P, I, D, FF} u8, `pidIndex_e` order |
| `MSP2_SET_PID` | 0x2031 | 0 (ACK) | request: 44 × u8 as above; applies the live axes, persists the implemented ones |
| `MSP2_INAV_SERVO_MIXER` | 0x2020 | 384 | two profiles x 32 rules x {targetChannel u8, inputSource u8, rate i16 LE, speed u8, conditionId i8}; active profile first |
| `MSP2_INAV_SET_SERVO_MIXER` | 0x2021 | 0 (ACK) | request: one 7-byte record, rule index first then the 6-byte read layout; validated as a whole before writing |
| `MSP_SERVO_CONFIGURATIONS` | 120 | 14 per logical servo | 224 bytes (16 × 14) on every target (`MAX_SUPPORTED_SERVOS`); min, max, middle, rate, two unused bytes, legacy 255, zero `u32` |
| `MSP_SET_SERVO_CONFIGURATION` | 212 | 0 (ACK) | request: channel `u8` + the 14-byte record above; channel must be below `MAX_SUPPORTED_SERVOS` (16) |
| `MSP2_INAV_MIXER` | 0x2010 | 9 | `motorDirectionInverted u8`, padding, `motorstopOnLow u8`, `platformType u8`, `hasFlaps u8`, `appliedMixerPreset u16`, motor count u8, servo count u8 |
| `MSP2_INAV_SET_MIXER` | 0x2011 | 0 (ACK) | request: 9-byte mixer descriptor; the six writable fields are stored, the two trailing counts are ignored |
| `MSP2_COMMON_MOTOR_MIXER` | 0x1005 | 0 | no motor rules on a fixed wing |
| `MSP2_COMMON_SET_MOTOR_MIXER` | 0x1006 | 0 (ACK) | request must be empty |
| `MSP2_INAV_TIMER_OUTPUT_MODE` | 0x200E | `2 × virtual timer count` (NOGYRO 14, GY87 12, S3 6) on empty request; 2 on one-byte index | one `{timerId u8, outputMode u8}` pair per virtual timer; out-of-range index or length > 1 rejected |
| `MSP2_INAV_SET_TIMER_OUTPUT_MODE` | 0x200F | 0 (ACK) | request exactly `{timerId u8, outputMode u8}`; timer < virtual timer count and mode in `AUTO(0)/MOTORS(1)/SERVOS(2)/LED(3)`; armed mapping guard rejects |
| `MSP2_INAV_OUTPUT_MAPPING_EXT2` | 0x210D | `6 × (TARGET_OUTPUT_CANDIDATE_COUNT + G)` (max 168 / 144 / 84 B for NOGYRO/GY87/S3); G = physical holes | request ignored; first N 6-byte records are physical sourceS slots (holes `0x00`), trailing G padding records are `timerId=0xFF, usageFlags=0x04, pinLabel=0` for Configurator 8.0.1 `getOutputCount()` compatibility |
| `MSP2_INAV_LOGIC_CONDITIONS_SINGLE` | 0x203B | 14 | request: index u8 0..63; `{enabled u8, activatorId i8, operation u8, A.type u8, A.value u32 LE, B.type u8, B.value u32 LE, flags u8}` from PG 1016 |
| `MSP2_INAV_SET_LOGIC_CONDITIONS` | 0x2023 | 0 (ACK) | request: index u8 + the 14-byte record above; validated as a whole before writing |
| `MSP2_INAV_LOGIC_CONDITIONS_STATUS` | 0x2026 | 256 | 64 × u32 cached condition values; latched conditions keep reporting 1 and a CLI session forces every value to 0 (iNav `logic_condition.c:520,546-547`) |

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
| `MSP_RAW_IMU` mag | `int16`, ~1090 LSB/G | -1090 | 1090 | 1 wire LSB | Physical Q15 gauss -> `round(q15*1090/32768)`; intentional deviation from iNav normalized magADC; zero in HIL |
| `MSP_CALIBRATION_DATA` accel zero | `int16`, raw count | -2048 | 2048 | 1 LSB = 1/2048 g | C3 stores the same unit as q15 normalised g, so the mapping is the identity; a write outside the range is rejected |
| `MSP_CALIBRATION_DATA` accel gain | `uint16`, unity 4096 | 1 | 4096 | 1 wire LSB = 8 q15 units | mapped to `accelScale` q15 (unity 32767); wire 0 and values above 4096 are rejected |
| `MSP_CALIBRATION_DATA` mag zero | `int16` raw counts | -32768 | 32767 | 1 count | raw `magZero[3]`, cast to uint16 on the wire |
| `MSP_CALIBRATION_DATA` mag gain | `int16` raw counts | 1 | 32767 | 1 | raw `magGain[3]`, 1024 unity |
| `MSP_CALIBRATION_DATA` opflow | `uint16` | 0 | 0 | - | no source in this firmware; reads zero and is ignored on write |

### 3.2 Reported output capability (r64)

The MSP servo counts are not the physical output count; they are the logical
`MAX_SUPPORTED_SERVOS` ceiling, as in iNav. Current TARGETs use the candidate S
output model; `rcOutputCount()` reports the boot-resolved active candidate
plan, not the fixed legacy slot count:

| Target | candidate S / active cap | `MSP2_INAV_MIXER` byte 8 | `MSP_SERVO_CONFIGURATIONS` |
|---|---|---|---|
| `FC_C6_GY87` | 12 / 12 | 16 (`MAX_SUPPORTED_SERVOS`) | 224 bytes (16 × 14) |
| `FC_C6_NOGYRO` | 14 / 12 | 16 | 224 bytes |
| `FC_S3_GY87` | 7 / 7 | 16 | 224 bytes |
| targets without the PWM HAL | undefined | 16 | 224 bytes |

Historical r64 note: before the candidate model, `FC_C6_GY87` reported a fixed
7 wired outputs (`TARGET_OUTPUT_SLOT_COUNT` = 7). That count is superseded by
the candidate plan.

- `mspFcServoCount()` returns `MAX_SUPPORTED_SERVOS` (16,
  `main/control/mixer.h`), not the board's PWM count. Both `MSP2_INAV_MIXER`
  byte 8 and `MSP_SERVO_CONFIGURATIONS` use it, matching iNav's
  `MAX_SUPPORTED_SERVOS` source (`fc_msp.c:494-505`, `:1501`), so the two agree
  on every target. `mixerSetUsableOutputs()` does not change this value.
- `MSP2_INAV_SERVO_MIXER` dumps two mixer profiles of 32 rules each
  (`MAX_SERVO_RULES` = 2 × 16), 6 bytes per rule = 384 bytes. Rule slots are not
  an output count and the frame size never follows the wired count.
- `MSP_SET_SERVO_CONFIGURATION` accepts channels `0..15` only; `16` and above
  are rejected. `MSP2_INAV_SET_MIXER` accepts the 9-byte payload and ignores the
  two trailing counts that byte 8 carries on read, so a Configurator round-trip
  of the read value is accepted.
- `MSP_SERVO` length follows the live outputs (`pwmOutputGetPulses()` is
  bounded by the active candidate plan, max 12). `MSP_MOTOR` keeps its fixed
  eight zero slots because the fixed-wing mixer has no motors, and `MSP_RC`
  reports receiver channels, which are unrelated to output capability.

### 3.3 LED page

The LED page reads and writes the configuration held by
`main/led/led_config.c`: 128 iNav `ledConfig_t` records, 16 HSV colours, 45
mode-colour indexes and the visual-beeper flag. Values survive through the
version-12 LED block in `storage.c`; they are not part of the C1 table. The
counts are iNav's (`io/ledstrip.h:24-30`):

| Item | Count | Bytes each | Reply bytes |
|---|---|---|---|
| configurable colours | 16 | 4 (`h u16`, `s u8`, `v u8`) | 64 |
| strip slots | 128 | 4 (legacy packed `uint32`) | 512 |
| mode colours | 6 × 6 | 3 (`mode`, `direction`, `color`) | 108 |
| special colours | 9 | 3 (`LED_SPECIAL`, index, `color`) | 27 |
| mode-colour total | 45 triples | 3 | 135 |

Strip slots default to zero. Colours and mode colours default to
`pgResetFn_ledStripConfig()` (`io/ledstrip.c:112-158`): the first 14 HSV
entries are iNav's palette and the two remaining slots are black. The writes
are validated and stored in RAM (`MSP_EEPROM_WRITE` persists them):

- `MSP_SET_LED_COLORS` (47) requires exactly 64 bytes.
- `MSP_SET_LED_STRIP_CONFIG` (49) requires 5 bytes with `index < 128`.
- `MSP2_INAV_SET_LED_STRIP_CONFIG_EX` (0x2049) requires 6 bytes: `index < 128`
  plus iNav's packed `ledConfig_t` (8+8+8+4+6+6 bit fields = 5 bytes).
- `MSP_SET_LED_STRIP_MODECOLOR` (221) requires one 3-byte triple and applies
  `setModeColor()`'s bounds: `color < 16`; for `mode < 6` the index is a
  direction (`< 6`), for `mode == 6` (`LED_SPECIAL`) it is a special-colour
  index (`< 9`), and any other mode index is rejected.

`MSP2_INAV_LED_STRIP_CONFIG_EX` (0x2048) replies with all 128 × 5-byte records
(640 bytes), matching iNav's raw `ledConfig_t` serialisation. The project has no
LED effect engine that paints pixels from these records; the feature flag gates
the driver through `ledConfigStripWrite()`, and `ledstrip_length` re-inits the
driver through `ledConfigSetStripLength()`.

### 3.4 Transport limit

`MSP_PORT_OUTBUF_SIZE` is 768 bytes, so both `MSP_LED_STRIP_CONFIG` (512-byte
payload) and `MSP2_INAV_LED_STRIP_CONFIG_EX` (640-byte payload) fit with the
header and checksum. The MSPv1 length byte cannot represent either size, so
both are MSPv2-only replies.

### 3.5 Common setting API: profile-backed virtual settings and `motor_poles` (2026-12-25)

`MSP2_COMMON_SETTING_INFO` (0x1007), `MSP2_COMMON_SETTING` (0x1003) and
`MSP2_COMMON_SET_SETTING` (0x1004) accept either a NUL-terminated setting name
or `00 <index u16 LE>`; the four iNav Outputs settings are exposed as follows
(`main/protocol/msp/msp_fc.c` virtual table; `motor_poles` through C1):

| Setting | Index | Wire type | Section | Mode | Min..Max | pgId | Profile / count |
|---|---|---|---|---|---|---|---|
| `throttle_idle` | 0xF002 | 5 (VAR_FLOAT) | 24 (`3 << 3`, `BATTERY_CONFIG_VALUE`) | 0 (`DIRECT`) | 0..30 | 11 | active battery profile / 3 (`MAX_BATTERY_PROFILE_COUNT`) |
| `throttle_scale` | 0xF003 | 5 (VAR_FLOAT) | 24 (`3 << 3`) | 0 (`DIRECT`) | 0..1 | 11 | active battery profile / 3 |
| `motorstop_on_low` | 0xF004 | 0 (VAR_UINT8) | 32 (`4 << 3`, `MIXER_CONFIG_VALUE`) | 0x40 (`MODE_LOOKUP`) | 0..1 | 20 | active mixer profile / 2 (`MAX_MIXER_PROFILE_COUNT`) |
| `motor_poles` | C1 index 1132 | 0 (VAR_UINT8) | 0 (`MASTER_VALUE`) | 0 (`DIRECT`) | 4..255 | 2037 (`motor_params`) | 0 / 0 |

- The `INFO` reply layout is iNav's: name NUL, `pgId` u16 LE, type u8, section
  u8, mode u8, min u32 LE, max u32 LE, index u16 LE, profile byte, count byte,
  then for a lookup setting each NUL-terminated name (`OFF\0ON\0` for
  `motorstop_on_low`), then the raw value. `MSP2_COMMON_SETTING` reads the same
  name/index forms and emits only the raw value: 4 bytes little-endian
  IEEE-754 bits for float settings, 1 byte for `motorstop_on_low` and
  `motor_poles`.
- Default raw values and wire vectors: `throttle_idle` 8.0f = `00 00 00 41`;
  `throttle_scale` 1.0f = `00 00 80 3F`; `0.5f` = `00 00 00 3F`; `0.0f` =
  `00 00 00 00`; `8.5f` = `00 00 08 41`; `30.0f` = `00 00 F0 41`;
  `motorstop_on_low` default 0; `motor_poles` default 14 = `0E`. The INFO
  `throttle_idle` layout is exactly `... 0B 00 05 18 00 00000000 1E000000 02F0
  00 03 00000041`; `throttle_scale` is `... 0B 00 05 18 00 00000000 01000000
  03F0 00 03 0000803F`; `motorstop_on_low` is `... 1400 00 20 40 00000000
  01000000 04F0 00 02 4F464600 4F4E00 00`; `motor_poles` is `... F507 00 00 00
  04000000 FF000000 6C04 00 00 0E`.
- Float writes require exactly 4 payload bytes and validate integer bit
  patterns without FPU operations: `-0.0` (`00 00 00 80`) normalizes to
  `+0.0`, NaN/Inf and negative non-zero values are rejected, and values above
  the setting maximum (`30.0f` / `1.0f`) are rejected; `motorstop_on_low` and
  `motor_poles` require 1 byte and reject out-of-range values (lookup accepts
  only 0/1; `motor_poles` rejects 3 and 256). A rejected request returns `-1`
  (transport error frame) and changes nothing. Successful settings writes are
  RAM-only and return 0; `MSP_EEPROM_WRITE` (250) is the explicit save.
- Ownership is single-source: `throttle_idle` and `throttle_scale` read/write
  `batteryProfiles[active].motor.throttleIdle` / `.throttleScale` directly;
  `motorstop_on_low` reads/writes
  `mixerProfiles[active].mixer_config.motorstopOnLow`, the same byte reported
  by `MSP2_INAV_MIXER` (0x2010 byte 2) and written by
  `MSP2_INAV_SET_MIXER` (0x2011 byte 2). Out-of-range active profile indices
  normalize to 0. `motor_poles` is the C1 parameter owned by
  `main/fc/legacy_config.c` (index 1132, tail group 2037, default 14,
  range 4..255); `MSP2_COMMON_SET_SETTING` rejects out-of-range values, while
  the C1 `paramSet()` path clamps (3 -> 4, 256 -> 255).
- CLI parity: `get`/`set`/`dump`/`diff` support `throttle_idle` and
  `throttle_scale` (4-decimal grid, active battery profile), `motor_poles`
  automatically through C1, and the existing `motorstop_on_low` CLI path; see
  `main/cli/console.c` and `test_console` tests
  `test_get_and_set_throttle_profile_settings`,
  `test_set_throttle_settings_rejects_bad_values`,
  `test_dump_battery_profile_round_trip`,
  `test_get_and_set_motor_poles_and_motorstop`.
- iNav references: `fc/settings.yaml:1000-1005` (`motor_poles`),
  `:1260-1271` (`throttle_scale`/`throttle_idle`), `:1402-1406`
  (`motorstop_on_low`); wire metadata `fc_msp.c:3603-3645` and
  `fc/settings.h:16-45`. Evidence: `test_msp_fc`
  `test_virtual_settings_info_layout_and_section`,
  `test_virtual_float_round_trip_and_bounds`,
  `test_virtual_settings_profile_isolation`,
  `test_virtual_settings_write_requires_explicit_save`,
  `test_motor_poles_c1_msp_round_trip`.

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
  in deg/s (`fc_msp.c:479`). The MAG fields publish the physical Q15 gauss view
  as `round(q15*1090/32768)`; this is an intentional deviation from iNav's
  normalized magADC and is zero in HIL.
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
- `MSP_NAME` streams `systemConfig.craftName` up to its NUL; the empty default
  yields a zero-length payload, which the Configurator treats as `""`.
- `MSP_SET_NAME` accepts 0..16 payload bytes, copies them verbatim into
  `systemConfig.craftName` and NUL-pads the rest; it returns an empty ACK.
- `MSP_DATAFLASH_SUMMARY` mirrors iNav's `!USE_FLASHFS` branch: flags 0 and
  zero sectors, total size and used size.
- `MSP2_PID` / `MSP2_SET_PID` are wired to the control service through the weak
  hooks in `msp_fc.c`. The production strong implementations live in
  `main/fc_main.c`:
  `mspFcSnapshotPidBank()` returns `controlGetPidBank()` and
  `mspFcStorePidBank()` returns `controlSetPidBank()`. The weak defaults stay
  untouched, so a target without a control service still answers 44 zero bytes
  and ACKs the write.
- `MSP2_SET_PID` applies the whole parsed bank to the control service, which
  updates the three axes it runs (`PID_ROLL`, `PID_PITCH`, `PID_YAW`) and
  ignores the other eight `pidIndex_e` items. An axis whose terms changed has
  its runtime state reset, so the ACK means the gains are live before the reply
  is sent. The wire bank carries 11 axes, but only 3 are live control axes and
  only those 3 persist: the storage layer serialises `pid_roll_*`,
  `pid_pitch_*` and `pid_yaw_*`, so the remaining 8 are lost on reboot until
  their controllers and parameters exist. `MSP_EEPROM_WRITE` remains the only
  save command; `MSP2_SET_PID` does not persist by itself.
- `MSP_CALIBRATION_DATA` (14) reads the C3 result. The axis-flag byte is `0x3F`
  while the accelerometer group is loaded and in effect and `0` otherwise:
  iNav sets the six face bits individually (`accGetCalibrationAxisFlags`,
  `acceleration.c:323-336`), but C3 stores the accel trim as one group.
  Accel zero is `calibResult_t::accelOffset` and accel gain is
  `calibResult_t::accelScale`; the mag zero/gain are the raw
  `calibResult_t::magZero`/`magGain` (1024 unity), and the opflow scale reads
  zero because this firmware has no source for it.
- Calibration unit conversion: iNav's `accZero.raw` is the raw count at the
  configured +-16 g scale, i.e. 2048 LSB/g, and C3's `accelOffset` is q15
  normalised g with the same 1/2048 g LSB, so the zero maps one to one.
  iNav's `accGain.raw` has unity 4096 (`acceleration.c:495`) and C3's
  `accelScale` has unity 32767, so the gain maps as
  `scale = round(wire * 32767 / 4096)` and
  `wire = round(scale * 4096 / 32767)`.
- `MSP_SET_CALIBRATION_DATA` (15) requires at least 18 bytes and validates the
  whole frame before either setter: every accel zero must be within +-2048,
  every accel gain within 1..4096, and every mag gain at least 1. Lengths
  18/20/22/24 update the raw mag zero, validate-and-ignore opflow when present,
  and preserve the persisted `maggain_*`; 26/27 update zero and gain (27 ignores
  the trailing byte). Other lengths are rejected and no field past `dataSize`
  is read. The write updates the live C3 result and the C1 parameters but never
  saves; `MSP_EEPROM_WRITE` (250) commits them.
- `MSP_SET_REBOOT` (68) accepts 0 or 1 payload bytes and returns an empty ACK.
  There is no platform reboot hook in this layer, so the ACK does not reset the
  board; the host must power-cycle or pulse RST. Saves must be completed with
  `MSP_EEPROM_WRITE` before that.
- `MSP_EEPROM_WRITE` (250) uses the forced save, so a second request inside
  the 1 s storage debounce window still reaches the backend and its ACK is
  truthful. Periodic and disarm saves keep the debounce.
- `MSP2_PID` reads the same live bank, so a write is visible in the readback
  immediately. Axes without a controller read as zero.
- `MSP2_COMMON_SERIAL_CONFIG` returns three 9-byte records, one per
  `portConfig` port, with identifiers 0, 1 and 2 (`SERIAL_PORT_USART1..3`,
  `io/serial.h:90-104`). A record is `identifier u8`, `functionMask u32` little
  endian, then `msp_baudrateIndex`, `gps_baudrateIndex`,
  `telemetry_baudrateIndex` and `peripheral_baudrateIndex` as u8
  (`fc_msp.c:1055-1066`). The FC_C6_GY87 defaults therefore read
  `00 40 00 00 00 00 00 00 00 | 01 02 00 00 00 00 04 00 00 |
  02 01 00 00 00 08 00 00 00`.
- Function mask mapping, one bit per port because this firmware has one
  function per port:

  | `portFunction_t` | iNav `serialPortFunction_e` | Mask |
  |---|---|---|
  | `PORT_FUNCTION_NONE` | `FUNCTION_NONE` | 0 |
  | `PORT_FUNCTION_MSP` | `FUNCTION_MSP` | `1 << 0` |
  | `PORT_FUNCTION_GNSS` | `FUNCTION_GPS` | `1 << 1` |
  | `PORT_FUNCTION_SERIAL_RX` | `FUNCTION_RX_SERIAL` | `1 << 6` |
  | `PORT_FUNCTION_IBUS_MASTER` | `FUNCTION_UNUSED_1` (project extension) | `1 << 13` |
  | `PORT_FUNCTION_ESC_SENSOR` | `FUNCTION_ESCSERIAL` | `1 << 18` |

  `PORT_FUNCTION_IBUS_MASTER` is the IBUS accessory master/ESC chain and maps
  iNav `FUNCTION_UNUSED_1` (`1 << 13`, `io/serial.h:47`) as a project
  extension. `PORT_FUNCTION_ESC_SENSOR` is the
  iNav BLHeli/KISS ESC telemetry function (`FUNCTION_ESCSERIAL`, `1 << 18`),
  115200 receive-only. The Configurator labels bit 18 `ESC`, so the split
  keeps that bit on the real ESC telemetry link instead of the IBUS chain.
- The baud index table is Configurator 6.1 `BAUD_RATES_post1_6_3`
  (`script.js:24259-24273`): 0 AUTO, 1 1200, 2 2400, 3 4800, 4 9600,
  5 19200, 6 38400, 7 57600, 8 115200, 9 230400, 10 250000, 11 460800,
  12 921600. Only the slot belonging to the function is filled and the other
  three are zero: MSP uses the MSP slot, GNSS the GPS slot, and both IBUS_MASTER
  and ESC_SENSOR use the peripheral slot. ESC_SENSOR is fixed at 115200 like
  iNav `escSensorInitialize()`, so its slot value does not change the runtime
  rate. A `PORT_FUNCTION_SERIAL_RX` port reports all four slots as
  AUTO because the Configurator table has no 420000 and the provider fixes the
  RX baud. Any project baud without an exact index (420000) reports 0.
- `MSP2_COMMON_SET_SERIAL_CONFIG` requires `dataSize % 9 == 0` and validates
  every record before touching a parameter: the identifier must be 0..2, the
  mask must be 0 or exactly one supported bit (two primary functions or an
  unsupported bit are rejected), and every baud index must be at most 12.
  Index 0 stores 0 (AUTO); the matching slot supplies the baud and a
  `PORT_FUNCTION_SERIAL_RX` port stores 0. After the write the handler calls
  `portConfigResolve()` on the resulting table. If that fails, every changed
  `serial_port_N_function`/`serial_port_N_baud` is restored, `serialrx_uart`
  is restored when it moved, and the request returns an error. The write does
  not reconfigure a running UART: the new table is applied on the next boot,
  and `MSP_EEPROM_WRITE` remains the save command.
- `MSP_SELECT_SETTING` accepts a 0- or 1-byte payload. Profile 0 is the only
  profile; any other index or a longer payload is rejected. A valid request
  returns an empty ACK.
- `MSP2_INAV_BATTERY_CONFIG` reads the active battery profile and the meter
  calibration parameters. The 29 bytes are, in order, `vbat_scale` u16,
  `bat_voltage_src` u8, `bat_cells` u8, `vbat_cell_detect_voltage`,
  `vbat_min_cell_voltage`, `vbat_max_cell_voltage`,
  `vbat_warning_cell_voltage` (four u16), `current_meter_offset` u16,
  `current_meter_scale` u16, `battery_capacity`, `battery_capacity_warning`,
  `battery_capacity_critical` (three u32) and `battery_capacity_unit` u8.
  With the compiled defaults the reply is
  `00 00 00 00 A9 01 4A 01 A4 01 5E 01 00 00 00 00 00 00 00 00 00 00 00 00
  00 00 00 00 00`.
- `MSP2_INAV_SET_BATTERY_CONFIG` checks `dataSize == 29`, `bat_voltage_src`
  0..1 and `battery_capacity_unit` 0..1 before it writes anything, then persists
  every field through `paramSet`. A rejected frame leaves all fifteen battery
  parameters unchanged; the current fields are read as signed 16-bit values to
  match the iNav struct fields they represent.
- `MSP2_INAV_MISC` carries the same battery data at offsets 16..40 (no current
  calibration) and `MSP2_INAV_SET_MISC` updates that range through `paramSet`
  after the existing rssi/PWM validation. Fields outside the battery range stay
  unsaved and report zero, as before.
- Battery-profile selection: `MSP2_INAV_SELECT_BATTERY_PROFILE` accepts a
  one-byte index 0..2, stores it in `systemConfig.current_battery_profile_index`
  and persists the systemConfig PG through the save hook; an out-of-range index
  or a different length is rejected. `MAX_BATTERY_PROFILE_COUNT` is 3, and the
  battery/misc commands and the `throttle_idle`/`throttle_scale` settings read
  and write the active profile (an out-of-range stored index normalizes to 0).
  The CLI `battery_profile` command uses the same 1-based 1..3 selector.
- `MSP_CURRENT_METER_CONFIG` reports the meter parameters and the 16-bit
  projection of `battery_capacity` (clamped by the writer).
  `MSP_SET_CURRENT_METER_CONFIG` writes scale/offset/type and maps the 16-bit
  capacity field onto `battery_capacity`.
- `MSP_SENSOR_CONFIG` (96) is six bytes, one per class: `acc`, `baro`, `mag`,
  `pitot`, `rangefinder`, `opflow`. Each byte is read from the parameter of the
  same class (`acc_hardware`, `baro_hardware`, `mag_hardware`,
  `pitot_hardware`, `rangefinder_hardware`, `opflow_hardware`), so the
  Configurator's Sensors page shows the persisted choice. The compiled
  defaults give `01 01 01 06 00 00` (autodetect for acc/baro/mag, MSP pitot,
  none for the two classes without a driver).
- `MSP_SET_SENSOR_CONFIG` (97) accepts exactly six bytes. The supported ids are
  acc 0/1/2/3/4/11 (none, autodetect, MPU6000, MPU6500, MPU9250, MPU6050),
  baro 0/1/2 (none, autodetect, BMP180/BMP085), mag 0/1/2/7 (none, autodetect,
  HMC5883, QMC5883), pitot 0/1/6 (none, autodetect, MSP) and 0 only for
  rangefinder and opflow, which have no driver. The whole frame is validated
  first, so an unsupported id leaves all six parameters unchanged and returns
  the error frame; a valid frame writes all six and reads back through 96.
  `MSP_EEPROM_WRITE` (250) remains the save command.
- `MSP_RSSI_CONFIG` (50) is one byte, iNav's `rxConfig()->rssi_channel`
  (`fc_msp.c:1047-1049`). `MSP_SET_RSSI_CONFIG` (51) requires exactly one byte
  in 0..18; 0 disables channel RSSI. The parameter bounds encode the same
  window, and a rejected frame changes nothing.
- `MSP_RX_MAP` (64) is `MAX_MAPPABLE_RX_INPUTS` = 4 bytes (`rx/rx.h:97`), read
  from `rxInputConfig.channelMap[0..3]` with the 1-based bias removed. Byte N
  is the input mapped to output channel N and the default is iNav's AETR map
  `00 01 03 02` (`rx/rx.c:128,173`). `MSP_SET_RX_MAP` (65) requires
  exactly four bytes, each 0..3, and validates all four before writing;
  a rejected frame changes nothing.
- `MSP_FAILSAFE_CONFIG` (75) is the 20-byte iNav layout (`fc_msp.c:1031-1045`):
  delay u8, off delay u8, throttle u16, was-kill-switch u8 (always 0),
  throttle low delay u16, procedure u8, recovery delay u8, fw roll angle i16,
  fw pitch angle i16, fw yaw rate i16, stick motion threshold u16, minimum
  distance u16, minimum-distance procedure u8. Every field maps to the existing
  `failsafe_*` parameters; `failsafe_throttle` is new (r60). With compiled
  defaults the reply is
  `01 C8 E8 03 00 00 00 00 01 38 FF 64 00 D3 FF 32 00 00 00 01`.
  `MSP_SET_FAILSAFE_CONFIG` (76) requires exactly 20 bytes and validates the
  procedure enums (0..3) and every field range (delay/off/recovery 0..200,
  throttle 1000..2000, low delay 0..300, fw angles +-800, yaw rate +-1000,
  stick threshold 0..500, minimum distance 0..65000) before mutating anything;
  a rejected frame leaves all twelve failsafe parameters unchanged. The
  kill-switch byte is consumed and ignored, matching iNav.
- Requests 32/33 (`MSP_BATTERY_CONFIG` / `MSP_SET_BATTERY_CONFIG`) are not in
  the command table any more. The dispatcher returns `false`, the transport
  answers with the `!` error frame, and `mspFcCommandName()` returns NULL. This
  stops the Configurator from parsing an empty ACK as a battery payload.
- The measurement path is untouched: this board has no voltage or current
  sensor, so `MSP_ANALOG` and `MSP2_INAV_ANALOG` keep reporting zero volts and
  zero amps. The battery parameters are configuration only.
- `MSP2_INAV_STATUS` byte 8 is `0x00`: the Configurator reads the low nibble
  as a 0-based control-profile index and the high nibble as a 0-based
  battery-profile index, then displays `index + 1`. The status byte is
  hard-coded to 0, so the page loads "profile 1"; the active battery/mixer
  indexes used by the configuration commands and virtual settings are carried
  by `systemConfig.current_battery_profile_index` / `current_mixer_profile_index`.
  The trailing mixer-profile byte is unchanged.
- `MSP2_INAV_SERVO_MIXER` emits two mixer profiles of 32 six-byte rule slots
  each (active profile first), independent of the target's wired output count,
  so a configured rule is never silently dropped. `targetChannel` is the
  destination servo slot; `inputSource` is the iNav `inputSource_e` value. A
  `MIXER_SRC_NONE` rule reads as input 0 with rate 0, i.e. an unused row.
- Rate scale: iNav's mixer multiplies a 500 us input swing by `rate / 100`,
  so wire 100 is the project's full 500 us deflection and one wire unit is
  5 us. The read computes `round(abs(rate_us) * 100 / 500)` and carries
  direction in the sign; the write inverts it with
  `rate_us = abs(wire) * 5` in Q16.16.
- `MSP2_INAV_SET_SERVO_MIXER` takes one 7-byte record: rule index first, then
  the read layout. It rejects an index `>= MAX_SERVO_RULES` (32),
  `targetChannel >= MAX_SUPPORTED_SERVOS` (16), `inputSource >=
  INPUT_SOURCE_COUNT`, `conditionId < -1` or `>= MAX_LOGIC_CONDITIONS`, and
  `|rate| > 1000`; a rejected record leaves the table unchanged. The existing
  offset and neutral are preserved and negative rate means `reverse = true`.
- `MSP2_INAV_SET_MIXER` accepts the 9-byte descriptor, stores the six writable
  fields (`platformType` as sent, preset included) and ignores the two trailing
  counts, so a round-trip of the `MSP2_INAV_MIXER` read value is accepted.
  `MSP2_INAV_SELECT_MIXER_PROFILE` (0x2080) then chooses the active profile.
- `MSP2_COMMON_MOTOR_MIXER` returns an empty payload: a fixed wing has no
  motor rules. `MSP2_COMMON_SET_MOTOR_MIXER` ACKs only an empty request and
  rejects any rule bytes.
- `MSP2_INAV_TIMER_OUTPUT_MODE` (0x200E) returns `{timerId, outputMode}` pairs
  for the candidate model's virtual timer groups (`outputModelVirtualTimerCount()`):
  NOGYRO 7, GY87 6, S3 3. An empty request returns all pairs; a one-byte
  request returns one pair if in range; longer requests and out-of-range
  indices return the transport error frame. Modes come from the PG 1032 config
  view (`AUTO=0`, `MOTORS=1`, `SERVOS=2`, `LED=3`).
- `MSP2_INAV_SET_TIMER_OUTPUT_MODE` (0x200F) accepts exactly `{timerId, mode}`;
  invalid length/timer/mode or an armed mapping write is rejected without
  changing state. A disarmed write updates only the config view; the boot
  snapshot and active mapping remain frozen until reboot.
- `MSP2_INAV_OUTPUT_MAPPING_EXT2` (0x210D) ignores the request payload and
  returns `TARGET_OUTPUT_CANDIDATE_COUNT` fixed physical-slot records in
  sourceS order: `{timerId = descriptor.virtualTimer u8, usageFlags u32 LE,
  pinLabel u8}`. `usageFlags` reflect effective usage after timer-mode
  overrides; holes (UART/ADC claims, disabled slots) stay at their physical
  slot as `0x00`; `pinLabel` marks the active effective LED pin (0 for S3's
  non-candidate GPIO48 unless an explicit LED timer group selects a candidate
  pin). `G` trailing compatibility records `{0xFF, 0x04, 0}` are appended so
  Configurator 8.0.1 `getOutputCount()` equals N and its raw-index header loop
  keeps S1..SN aligned with physical sourceS slots. `0x200A`/`0x200D` keep the
  N physical records only.
- Logic-condition PG: `main/fc/logic_conditions.c` holds the static
  64-entry `logicCondition_t` array, registered as PG 1016
  `logic_conditions` (`parameter_group_ids.h:106`). Every record defaults to
  `enabled = 0`, `activatorId = -1`, `operation = 0`, both operands
  `type = 0, value = 0`, `flags = 0`, exactly iNav's
  `pgResetFn_logicConditions`. The struct and 14-byte wire order follow iNav
  master `logic_condition.h:218-229`; `activatorId` is signed and serialised as
  `0xFF` when it is `-1`.
- `MSP2_INAV_LOGIC_CONDITIONS_SINGLE` (0x203B) takes a one-byte index. For
  index 0..63 it serialises that PG record; there is no hardcoded zero record.
  Index >= 64, an empty request or a request longer than one byte is rejected.
- `MSP2_INAV_SET_LOGIC_CONDITIONS` (0x2023) takes exactly 15 bytes: the index
  byte followed by the same 14-byte record. Length and index are validated
  before the PG is touched, so a rejected request changes nothing. The handler
  never saves; `MSP_EEPROM_WRITE` (250) persists the block.
- `MSP2_INAV_LOGIC_CONDITIONS_STATUS` (0x2026) returns the standard 256 bytes,
  64 × u32. iNav writes `logicConditionGetValue(i)` per record; here that is
  the per-frame cache filled by `logicConditionUpdateTask()`
  (`main/fc/logic_condition_engine.c`). A latched condition keeps reporting 1
  after its input falls, and while a CLI session is active every value is 0
  with the latch state flag left untouched (`logic_condition.c:520,546-547`).
  This is not a condition record and does not read the PG.
- `MSP2_INAV_LOGIC_CONDITIONS` (0x2022) is deprecated upstream and is not
  registered, so it gets the transport error frame.
- Remaining mixer-page deviation: this firmware has two mixer profiles
  (`MAX_MIXER_PROFILE_COUNT` = 2, selectable through 0x2080 and CLI
  `mixer_profile`) and models virtual timer groups from the candidate table
  rather than STM32 hardware timers. 0x200E/0x200F/0x210D operate on real
  per-target virtual timer groups, PG 1032 modes, and candidate mapping;
  0x203B/0x2023/0x2026 operate on persisted PG 1016 storage. None of these
  commands allocates or reads a sensor.
- LED page commands read the compile-time empty configuration: `MSP_FEATURE`
  keeps bit 16 clear and 46/48/127 return all-zero payloads of the iNav
  lengths (64/512/135). The setters validate length, index and mode-colour
  bounds and then ACK; they never touch `hal_ws2812` or the status LED.
- Unknown command: `*replyLen = 0` and return `false`; the transport sends a
  short error or nothing.
- No allocation; reply buffer is caller-owned.

## 5. Error handling

- Small reply buffer: return `false`, write nothing.
- Invalid snapshot (attitude not valid): `MSP_ATTITUDE` still replies with the
  last values; a missing sample is not an error.
- Invalid serial-config write: the whole request is validated before any
  parameter changes. A rejected request applies nothing; a coherent-looking
  table that `portConfigResolve()` rejects is rolled back before the error
  reply.
- Invalid `MSP_SET_CALIBRATION_DATA`: a frame shorter than 18 bytes or an
  accel zero/gain outside the representable range is rejected as a whole; the
  calibration result and the C1 parameters are unchanged and nothing is saved.
- Out-of-range `MSP2_INAV_TIMER_OUTPUT_MODE` timer index or payload longer
  than one byte, invalid `MSP2_INAV_SET_TIMER_OUTPUT_MODE` length/timer/mode or
  armed mapping write, `MSP2_INAV_LOGIC_CONDITIONS_SINGLE` condition index, and
  `MSP2_INAV_SET_LOGIC_CONDITIONS` index or request length return `false` with
  `*replyLen == 0`; no PG record is modified and the transport sends the error
  frame.
- A handler never calls `printf`.

## 6. Resource budget

| Item | Value |
|---|---|
| Flash | < 4 KB |
| RAM | 1.25 KiB static (64 x 20-byte `logicCondition_t`), plus the reply buffer |
| Latency | < 100 us per request |

## 7. Tests

- `MSP2_COMMON_SETTING_INFO` virtual settings (`test_msp_fc`): byte-exact
  INFO for OSD virtual entries plus `throttle_idle` (0xF002), `throttle_scale`
  (0xF003), `motorstop_on_low` (0xF004, lookup `OFF\0ON\0`) and C1
  `motor_poles` (index 1132, pgId 2037, default 14, range 4..255); name and
  `00 <index u16>` request forms produce identical descriptor bytes, and short
  reply buffers are rejected.
- Virtual float/lookup round-trip: name/index reads of default 8.0f `00 00 00
  41` and 1.0f `00 00 80 3F`; accepting 0/0.5/8.5/30 and 0/0.5/1.0; rejecting
  lengths 0..3/5, NaN, ±Inf, negative non-zero, >30/>1, lookup 2/255 and
  `motor_poles` 3/256/wrong length without changing the stored value. Profile
  isolation across battery profiles 0/1/2 and mixer profiles 0/1, out-of-range
  index fallback, and sharing of byte 2 with `MSP2_INAV_MIXER`/`SET_MIXER`.
- `test_virtual_settings_write_requires_explicit_save`: successful writes are
  RAM-only; only `MSP_EEPROM_WRITE` (250) invokes the save hook.
- CLI parity (`test_console`): `test_get_and_set_throttle_profile_settings`,
  `test_set_throttle_settings_rejects_bad_values`,
  `test_dump_battery_profile_round_trip`,
  `test_get_and_set_motor_poles_and_motorstop` cover `get/set/dump/diff`,
  profile switching, out-of-range rejection and C1 `motor_poles`/shared
  `motorstop_on_low`.
- `test_msp_fc`: byte-exact reply frames for each command.
- `MSP_CALIBRATION_DATA`: 27 default bytes (`3F` then zero accel zero, gains
  `00 10` per axis, raw mag zero 0 and mag gain `00 04` per axis, opflow 0);
  an 18-byte write updates mag zero and preserves gain; 20/22/24 ignore
  opflow; 26/27 update zero+gain; invalid lengths 0/17/19/21/23/25/28 are
  rejected with no change; a zero outside +-2048, an accel gain outside
  1..4096, or a mag gain below 1 is rejected.
- `MSP_SET_REBOOT`: 0- and 1-byte requests ACK, a 2-byte request is rejected.
- `MSP_FC_VARIANT`: the four bytes are `I`, `N`, `A`, `V` with no terminator.
- Attitude conversion: 9000 centideg -> 900 (90.0 deg) for pitch; 1234
  centideg yaw -> 12 whole degrees.
- Attitude yaw boundary: 35999 centideg -> 359 degrees and 3599 centideg -> 35
  degrees (the wire unit is whole degrees, not 0.1 deg).
- `MSP_STATUS`: reply length is exactly 11 bytes and cycle time, sensor status,
  mode flags and profile sit at offsets 0, 4, 6 and 10.
- `MSP_ANALOG`: reply length is exactly 7 bytes; RSSI is the `uint16` at offset
  3 and amperage the `int16` at offset 5, matching `fc_msp.c:652-657` and
  Configurator `script.js:24446`.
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
- `MSP_NAME`: `craftName` bytes up to the NUL; zero bytes for the empty default.
- `MSP_DATAFLASH_SUMMARY`: exactly 13 zero bytes.
- `MSP_SET_NAME`: 16-byte and empty payloads ACK and persist; 17 bytes are
  rejected with `*replyLen == 0` and no reply write.
- Configurator connect chain: `MSP_API_VERSION`, `MSP_FC_VARIANT`,
  `MSP_FC_VERSION`, `MSP_NAME`, `MSP_BUILD_INFO`, `MSP_BOARD_INFO`, `MSP_UID`,
  `MSP_BOXIDS` and `MSP_DATAFLASH_SUMMARY` are each fed through
  `mspProcessByte()` and every one produces a `$X>` reply.
- `test_control` covers the strong-hook target: `controlSetPidBank` →
  `controlGetPidBank` round-trips the live axes, the written gain changes the
  next control step, a gain change clears that axis' integrator, an unchanged
  bank keeps it, and a NULL bank is rejected without a change. `test_msp_fc`
  keeps the wire-level 44-byte read/write and the wrong-length rejection.
- `MSP2_COMMON_SERIAL_CONFIG`: the FC_C6_GY87 defaults produce exactly
  `00 40 00 00 00 00 00 00 00 01 02 00 00 00 00 04 00 00
  02 01 00 00 00 08 00 00 00`. `test_port_config_*` repeats the check for
  every target from that target's expected defaults.
- `MSP2_COMMON_SET_SERIAL_CONFIG`: writing port 2 as NONE and then as MSP with
  baud index 8 reads back as mask `1 << 0` and MSP index 8, and
  `portConfigResolve()` accepts the table. A request with a wrong length, an
  unknown identifier, a conflicting mask (`MSP | GPS`), an unsupported bit or
  baud index 13 is rejected with `*replyLen == 0` and leaves every parameter
  unchanged.
- `MSP2_COMMON_SET_SERIAL_CONFIG` rollback: a request that would leave no
  `SERIAL_RX` port is rejected by `portConfigResolve()` and every changed
  function/baud parameter is restored. Covered for all five
  `test_port_config_*` targets.
- `MSP_SELECT_SETTING`: 0-byte and 1-byte profile-0 requests ACK with
  `*replyLen == 0`; profile 1 and a 2-byte payload are rejected.
- Output capability (r64): `MSP2_INAV_MIXER` byte 8 is 16 on FC_C6_GY87 and
  `MSP_SERVO_CONFIGURATIONS` is 224 bytes, both equal to
  `MAX_SUPPORTED_SERVOS`; the payload is the logical servo ceiling, so the
  active candidate output count does not shrink it. `MSP_SET_SERVO_CONFIGURATION` accepts
  channels 0..15 but rejects channel 16 and slot 8. `mspFcWriteInavMixer()` has
  no per-target shape.
- `MSP2_INAV_SERVO_MIXER`: both factory profiles are empty, so the 384-byte
  reply is all-zero rules with the `conditionId` sentinel on the wire as `0xFF`
  (`00 00 00 00 00 FF` per rule). A written source/rate/reverse round-trips
  through `mixerRuleGet()`/`mixerRuleSet()` and the 0x2020 reply while offset
  and neutral survive.
- `MSP2_INAV_SET_SERVO_MIXER`: bad target, input source, speed, condition,
  negative-beyond-range, oversized/undersized rate, wrong length and an
  out-of-range rule index are rejected and leave the table untouched.
- `MSP2_INAV_SET_MIXER`: the custom-airplane descriptor ACKs and changes
  nothing; a short or long frame is rejected, and the two trailing counts are
  ignored as sent.
- `MSP2_COMMON_MOTOR_MIXER` is zero bytes; `MSP2_COMMON_SET_MOTOR_MIXER`
  ACKs an empty payload and rejects one byte or nine bytes.
- Mixer-page load path: `MSP2_INAV_TIMER_OUTPUT_MODE` (0x200E) returns one
  `{timerId, mode}` pair per virtual timer and one pair for an in-range
  one-byte timer index; out-of-range index and payload > 1 are rejected.
  `MSP2_INAV_SET_TIMER_OUTPUT_MODE` (0x200F) round-trips a disarmed write
  through 0x200E, rejects invalid length/timer/mode and armed writes, and
  leaves state unchanged on rejection. `MSP2_INAV_OUTPUT_MAPPING_EXT2`
  (0x210D) returns the N physical sourceS records in fixed order (holes kept
  in place) plus trailing Configurator compatibility padding records, with
  timer IDs according to virtual timer groups; NOGYRO sparse-slot tests cover
  UART1 and LP UART ESC_SENSOR scenarios. CLI `timer_output_mode` exposes the
  same config view and armed/unavailable guard.
- `MSP2_INAV_LOGIC_CONDITIONS_SINGLE` (0x203B): index 0 and index 63 return the
  default 14-byte record `00 FF 00 00 00 00 00 00 00 00 00 00 00 00`; index 64,
  an empty payload and a two-byte payload are rejected. `mspFcCommandName()`
  reports all five command names.
- `MSP2_INAV_SET_LOGIC_CONDITIONS` (0x2023): a write at index 9 reads back
  byte-exact through 0x203B and does not touch index 10; a 14- or 16-byte
  request, index 64 and an empty request are rejected with no PG change.
- `MSP2_INAV_LOGIC_CONDITIONS_STATUS` (0x2026): exactly 256 zero bytes on a
  fresh engine; a 255-byte reply buffer is rejected.
- `test_logic_conditions`: every one of the 64 defaults has `activatorId == -1`;
  get/set bounds reject index 64 and NULL; the serialiser emits the iNav byte
  order including `0xFF` for `-1` and little-endian signed `i32` values. The
  same target covers the operand map (flight-mode numbering 0..16, flight
  operands and waypoint operands), LATCH and the CLI gate; the STATUS cache is
  asserted through the same `logicConditionGetValue(i)` loop the handler uses.
- `test_storage`: version 10 round-trips a logic record and every parameter;
  a version-9 blob loads the parameters and resets all conditions; a
  0x2023-equivalent write survives save and reload byte-exact.
- `MSP2_INAV_STATUS` byte 8 is `0x00` (control profile 0, battery profile 0).
- `MSP2_INAV_BATTERY_CONFIG`: the default reply is the byte-exact 29-byte
  frame above; a written frame reads back field for field through 0x2005.
- `MSP2_INAV_SET_BATTERY_CONFIG`: a wrong length, `voltage_source` 2 or 0xFF and
  `unit` 2 or 0xFF are rejected, and every battery parameter keeps its previous
  value.
- `MSP2_INAV_MISC`: the default battery range is byte-exact and a 0x2004 write
  round-trips into both 0x2005 and the parameters; an invalid battery source or
  unit leaves all fifteen battery parameters unchanged.
- `MSP2_INAV_SELECT_BATTERY_PROFILE`: indexes 0, 1 and 2 ACK; 3, an empty
  payload and a two-byte payload are rejected.
- `MSP_CURRENT_METER_CONFIG` 40/41: a 7-byte write of scale 400, offset -500,
  type 2 and capacity 1500 reads back byte for byte and updates the four
  parameters.
- `MSP_RSSI_CONFIG` 50/51: the default reply is one zero byte; channel 18 is
  accepted and reads back; 19, a two-byte frame and an empty frame are rejected
  with the stored value unchanged.
- `MSP_RX_MAP` 64/65: the default reply is `00 01 03 02`; the reverse mapping
  `03 02 01 00` round-trips; a byte above 3 and three-/five-byte frames are
  rejected with the stored map unchanged.
- `MSP_FAILSAFE_CONFIG` 75: the default reply is the 20 bytes shown in §4.
- `MSP_SET_FAILSAFE_CONFIG` 76: a full 20-byte frame round-trips byte-exact
  through 75 and updates all twelve parameters; 19/21-byte frames, an empty
  frame, delay 201, off delay 201, throttle 999/2001, low delay 301, procedure
  4, recovery delay 201, roll +-801, pitch -801, yaw 1001, stick threshold 501,
  minimum distance 65001 and minimum-distance procedure 4 are each rejected
  with no parameter change.
- `MSP_SENSOR_CONFIG` 96: the default reply is byte-exact
  `01 01 01 06 00 00`; setting the parameters to 11/2/7/6/0/0 changes the reply
  to `0B 02 07 06 00 00`.
- `MSP_SET_SENSOR_CONFIG` 97: a 6-byte frame 11/2/7/6/0/0 persists all six and
  reads back through 96; a 5-byte frame, acc 12, baro 3, mag 5, pitot 2,
  rangefinder 1 and opflow 1 are each rejected with every parameter unchanged.
  The test also pins `pgRegistryFindByParam()` and one contiguous 2003 range for
  all seven sensor parameters.
- `MSP_BATTERY_CONFIG` / `MSP_SET_BATTERY_CONFIG`: ids 32/33 are absent from the
  command table, the dispatcher returns `false`, and the encoded error frames
  are `$M! 00 20 20` and `$M! 00 21 21`.
- Reply buffer of 2 bytes does not overflow.
- Failing input: `replySize == 0` returns `false` and writes nothing.
- Failing input: a command id outside the table (for example 109) leaves
  `*replyLen == 0` and returns `false`.
- Failing input: `MSP_RAW_IMU` without a sample returns 18 zero bytes instead of
  rejecting the request.

- LED page read shape: `MSP_FEATURE` replies 4 bytes with bit 16 clear;
  `MSP_LED_COLORS` is exactly 64 zero bytes, `MSP_LED_STRIP_CONFIG` exactly
  512 zero bytes and `MSP_LED_STRIP_MODECOLOR` exactly 135 zero bytes, each
  followed by an unwritten sentinel byte; 0x2048 is an empty ACK.
- LED page writes: 47 accepts 64 bytes and rejects 63/65; 49 accepts index 127
  and rejects index 128 and 4/6-byte frames; 221 accepts a mode triple, the
  last direction with the last colour and `LED_SPECIAL` with the last special
  index, and rejects 2/4-byte frames, colour 16, mode 7, direction 6 and
  special index 9; 0x2049 accepts 6 bytes at index 127 and rejects index 128
  and 5/7-byte frames.

## 8. Acceptance evidence

Test output and a Configurator session showing orientation and status.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | API version to advertise | 2.5 |
| 2 | Whether `MSP_STATUS` exposes ARM state | yes, bit 0 of the box mask (`BOXARM`) |
