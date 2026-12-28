# MSP conformance matrix — page by page

Recorded: 2026-11-02
Width rows for `MSP_ACTIVEBOXES` and `MSP2_INAV_STATUS` were rechecked against the current code on 2026-11-19; the capture below remains historical.
Later recheck (2026-12-27): candidate output mapping (`0x210D`, `0x200A`, `0x200D`), timer output mode (`0x200E`/`0x200F`), and candidate-based `0x2010`/`0x2011` are implemented and host-tested; use `docs/fc/candidate-output-model-design.md` Rev 4 and `docs/fc/components/p1-msp-fc.md` for the current contract. Rows below preserve the 2026-11-02 capture.
Board: ESP32-C6FH4, `/dev/ttyACM1`, `FW: INAV/FC_C6_GY87 8.0.0 built Nov  2 2026`
Client basis: iNav Configurator **8.0.1** (`tabs/*.js`, `js/msp/MSPHelper.js`,
tag `8.0.1`), plus a locally installed 6.1.0 bundle where a check
needed a second client generation.
Firmware authority: **`tools/reference/inav` (iNav 8.0.0)**, verified by
`CMakeLists.txt:54 project(INAV VERSION 8.0.0)` and branch
`feature/rx-runtime-data-unified`. All line references in this document use
that tree; no legacy tree is used as the byte authority.

Verdicts below are therefore relative to **8.0.0**, which is also the version
this firmware advertises (`MSP_FC_VERSION 8.0.0`).  Rows below use the iNav 8.0.0 comparison tree; section 19 records the corrected
status of each defect.

## 0. How the command sets were derived

Per page, the set is the union of:

1. the page's own `MSP.send_message()` calls and `mspHelper.load*` chain in the
   8.0.1 client (authoritative for *what the page needs*);
2. the shared connect chain (`js/serial_backend.js`) and the global status poll
   (`js/periodicStatusUpdater.js`), because a failure there blocks every page;
3. the commands `fc_msp.c` implements for the same data (authoritative for the
   *reply bytes*).

`docs/archive/fc/requirements-msp.md` supplied the earlier command list; it is a
requirements-history document and is not the byte authority.

No dedicated **Battery** or **Servos** tab exists in 8.0.1. Battery settings are
the battery/voltage group of the Configuration tab; servo configuration is the
Outputs tab plus the Mixer → Servos sub-view. Those pages are covered where
their commands live, with that noted.

Bench helper: binary MSP polling used out-of-tree helper scripts `sweep.py`
(same port settings as `lib.py`: 115200, DTR/RTS low); `lib.py` only offers a text
`send()` and cannot parse binary frames.

Bench method: every read-only command was polled with a native v2 request
(`$X<`), because Configurator 6.1/8.0.1 set `MSP.protocolVersion = V2` on
connect (`serial_backend.js:396`). `declared len` is the length field of the
`$X>` reply; CRC-8/DVB-S2 was verified over `flags..payload` for every frame
above 255 bytes. Write commands were exercised only as read-back echoes of
their own current value, never with an invented payload.

---

## 1. Setup

Basis: `tabs/setup.js` chain (`loadFeatures`, `queryFcStatus`,
`loadMixerConfig`, `loadMiscV2`, `loadSerialPorts`), the connect chain in
`serial_backend.js:280-467`, and `periodicStatusUpdater.js:107-110`.

| page | cmd id | name | iNav request/reply bytes | local reply bytes (measured) | verdict | defect |
|---|---|---|---|---|---|---|
| Setup | 1 | MSP_API_VERSION | 0/3 (fc_msp.c:352) | 0/3 `00 02 05` | match | — |
| Setup | 2 | MSP_FC_VARIANT | 0/4 (:365) | 0/4 `INAV` | match | — |
| Setup | 3 | MSP_FC_VERSION | 0/3 (:369) | 0/3 `08 00 00` | match | — |
| Setup | 4 | MSP_BOARD_INFO | 0/9+name (:375) | 0/16 `GY87 0100 00 01 07 "FC_C6_GY87"` | match | iNav 8.0+/8.0 shape (`msp_protocol.h` board info with commCaps + targetName) |
| Setup | 5 | MSP_BUILD_INFO | 0/27 (:409) | 0/27 | match | — |
| Setup | 10 | MSP_NAME | 0/N (:1512) | 0/N `craftName` (0 bytes for the empty default) | match | byte stream up to the NUL, no terminator; local `handleNameRead` |
| Setup | 70 | MSP_DATAFLASH_SUMMARY | 0/13 (:1163) | 0/13 zero | match | hardware: no flash fs; iNav `!USE_FLASHFS` branch |
| Setup | 119 | MSP_BOXIDS | 0/N (:775) | 0/11 `000102030a0b0c1b1c1d26` | match | shape matches; N is the target box table (11 boxes) |
| Setup | 160 | MSP_UID | 0/12 (:1006) | 0/12 zero | match | no MCU UID plumbed; documented zero |
| Setup | 36 | MSP_FEATURE | 0/4 (:1012) | 0/4 `00 04 01 10` | match | bits 10/16/28; 8.0 `PWM_OUTPUT_ENABLE = 1<<28` |
| Setup | 0x2000 | MSP2_INAV_STATUS | 0/22 (:459-477) | 0/22 | match (width) | both sides carry 22 B; local writes the 4-byte active mask and four zero high bytes because 16 boxes fit one u32. Client reads the last byte as mixer profile; high box bits are correctly zero. |
| Setup | 0x2010 | MSP2_INAV_MIXER | 0/9 (:1534) | 0/9 `000000 01 00 1800 0c 10` | match | byte 7 = 12 motors, byte 8 = 16 servos |
| Setup | 0x2003 | MSP2_INAV_MISC | 0/41 (:820) | 0/41 | match | — |
| Setup | 0x1009 | MSP2_COMMON_SERIAL_CONFIG | 0/9·ports (:1094) | 0/36 (4 ports) | match | target has 4 ports incl. the LP UART |
| Setup | 151 | MSP_SENSOR_STATUS | 0/9 (:415) | 0/9 | match | — |
| Setup | 113 | MSP_ACTIVEBOXES | 0/8 (:427) | 0/8 | match (width) | both sides write two u32 words. iNav has `CHECKBOX_ITEM_COUNT` 60; local has 16 boxes, so its second word is zero. |
| Setup | 0x2002 | MSP2_INAV_ANALOG | 0/24 (:676) | 0/24 | match | no battery/current sensor on this board: values zero |
| Setup | 101/150 | MSP_STATUS / STATUS_EX | 0/11, 0/16 (:436) | 0/11, 0/16 | match | iNav hardcodes a 4-byte mask in these two even in 8.0 |
| Setup | 108 | MSP_ATTITUDE | 0/6 (:627) | 0/6 | match | — |
| Setup | 102 | MSP_RAW_IMU | 0/18 (:480) | 0/18 | deviation (MAG) | accel/gyro match; MAG is physical Q15 gauss (`round(q15*1090/32768)`), not iNav normalized magADC. Intentional, see §13.1. |
| Setup | 105 | MSP_RC | 0/channels·2 (:621) | 0/32 (16 ch) | match | 8.0 CRSF channel count 16 |

## 2. Ports

Basis: `tabs/ports.js` (`loadSerialPorts`, `saveSerialPorts`).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Ports | 0x1009 | MSP2_COMMON_SERIAL_CONFIG | 0/9·N (:1094) | 0/36 | match | `identifier u8, functionMask u32 LE, 4 baud indexes`; N = 4 (3 HP + LP) |
| Ports | 0x100A | MSP2_COMMON_SET_SERIAL_CONFIG | 9·N/0 (:2977) | 9·N/0 ACK | match | — |

## 3. Configuration (incl. the battery/voltage panel)

Basis: `tabs/configuration.js` chain (`loadFeatures`, `loadSensorAlignment`,
`loadAdvancedConfig`, `loadVTXConfig`, `loadBoardAlignment`,
`loadCurrentMeterConfig`, `loadMiscV2`) and its save chain; battery and sensor
fields are read/written through the settings API (`MSP2_COMMON_SETTING*`).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Configuration | 36 | MSP_FEATURE | 0/4 (:1012) | 0/4 | match | — |
| Configuration | 37 | MSP_SET_FEATURE | 4/0 (:2861) | 4/0 ACK | match | unknown bits logged and ignored; `feature_led_strip` applied |
| Configuration | 126 | MSP_SENSOR_ALIGNMENT | 0/4 (:1245) | 0/4 | match | gyro/acc/opflow bytes are a recorded capability gap (MSP-007) |
| Configuration | 220 | MSP_SET_SENSOR_ALIGNMENT | 4/0 (:2325) | — | missing | not registered locally; 8.0.1 does not send it (no save function), so no page impact |
| Configuration | 90 | MSP_ADVANCED_CONFIG | 0/9 (:1260) | 0/9 `01 01 01 00 803e 3200 00` | match | — |
| Configuration | 91 | MSP_SET_ADVANCED_CONFIG | 9/0 (:2343) | 9/0 ACK | match | — |
| Configuration | 88 | MSP_VTX_CONFIG | 0/1 or 0/7 (:1479) | 0/1 `ff` | match | `VTXDEV_UNKNOWN`, no VTX hardware |
| Configuration | 89 | MSP_SET_VTX_CONFIG | 15 or 13/0 (:2706) | /0 ACK | match | syntactically valid request ACKed, nothing stored |
| Configuration | 38 | MSP_BOARD_ALIGNMENT | 0/6 (:1016) | 0/6 | match | — |
| Configuration | 39 | MSP_SET_BOARD_ALIGNMENT | 6/0 (:2870) | 6/0 ACK | match | — |
| Configuration | 40 | MSP_CURRENT_METER_CONFIG | 0/7 (:1036) | 0/7 | match | config only; no current sensor |
| Configuration | 41 | MSP_SET_CURRENT_METER_CONFIG | 7/0 (:2896) | 7/0 ACK | match | — |
| Configuration | 0x2003 | MSP2_INAV_MISC | 0/41 (:820) | 0/41 | match | — |
| Configuration | 0x2004 | MSP2_INAV_SET_MISC | 41/0 (:2060) | 41/0 ACK | match | — |
| Configuration | 96 | MSP_SENSOR_CONFIG | 0/6 (:1322) | 0/6 `01 01 01 06 00 00` | match | — |
| Configuration | 97 | MSP_SET_SENSOR_CONFIG | 6/0 (:2438) | 6/0 ACK | match | validated as a whole |
| Configuration | 240 | MSP_ACC_TRIM | 0/4 (id only; no case in fc_msp.c) | 0/4 | extra | iNav 8.0.0/8.0 define the id but implement no handler; 8.0.1 still sends it from the Configuration save chain, so answering is required for the client and harmless |
| Configuration | 239 | MSP_SET_ACC_TRIM | 4/0 (id only) | 4/0 ACK | extra | same as above |
| Configuration | 61 | MSP_ARMING_CONFIG | 0/2 (no case in 8.0 fc_msp.c) | 0/2 | match | 8.0 removed the read and write; 8.0.1 does not request it. Harmless. |
| Configuration | 73 | MSP_LOOP_TIME | 0/2 (:689) | — | missing | 8.0.1 Configuration page does not request it; scheduler period is not a parameter |
| Configuration | 56 | MSP_VOLTAGE_METER_CONFIG | 0/4 (:1022) | — | missing | superseded by MSP2_INAV_BATTERY_CONFIG in 8.0.1 |

Battery/voltage panel (same tab):

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Battery | 0x2005 | MSP2_INAV_BATTERY_CONFIG | 0/29 (:883) | 0/29 | match | — |
| Battery | 0x2006 | MSP2_INAV_SET_BATTERY_CONFIG | 29/0 (:2133) | 29/0 ACK | match | — |
| Battery | 0x2002 | MSP2_INAV_ANALOG | 0/24 (:676) | 0/24 zero | match | no measurement source (recorded) |
| Battery | 0x2018 | MSP2_INAV_SELECT_BATTERY_PROFILE | 1/0 (:3233) | 1/0 ACK | match | single profile: index accepted, not persisted (documented) |
| Battery | 40 | MSP_CURRENT_METER_CONFIG | 0/7 (:1036) | 0/7 | match | — |

## 4. Failsafe

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Failsafe | 75 | MSP_FAILSAFE_CONFIG | 0/20 (:1070) | 0/20 `01 c8 e803 00 0000 01 38 ff64 00 d3ff 3200 0000 01` | match | — |
| Failsafe | 76 | MSP_SET_FAILSAFE_CONFIG | 20/0 (:2939) | 20/0 ACK | match | whole frame validated first |

## 5. PID Tuning

Basis: `tabs/pid_tuning.js:29-35` chain (`loadPidData`, `loadRateDynamics`,
`loadRateProfileData`, `loadEzTune`, `loadMixerConfig`); the page's other
fields are settings-API driven.

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| PID Tuning | 0x2030 | MSP2_PID | 0/44 (:728) | 0/44 | match | 11 × `{P,I,D,FF}` u8 |
| PID Tuning | 0x2060 | MSP2_INAV_RATE_DYNAMICS | 8.0: 0/6 (:1718) | **error frame** | missing | **PID page blocker.** 8.0.1 asks for it before `loadRateProfileData`; the error reply is dispatched with an empty DataView and `MSPHelper.js:1525` throws on `getUint8(0)`, aborting the chain, so `pid_tuning.html` never loads. No local rate-dynamics store (`main/control/` has no sensitivity/correction/weight). |
| PID Tuning | 0x2061 | MSP2_INAV_SET_RATE_DYNAMICS | 8.0: 6/0 (:3380) | — | missing | page save chain; would fail after the page is reachable |
| PID Tuning | 0x2007 | MSP2_INAV_RATE_PROFILE | 0/15 (:706) | 0/15 `32 00 00 dc 05 46 14 14 14 14 23 14 64 64 64` | match | — |
| PID Tuning | 0x2008 | MSP2_INAV_SET_RATE_PROFILE | 15/0 (:1973) | 15/0 ACK | match | — |
| PID Tuning | 0x2070 | MSP2_INAV_EZ_TUNE | 0/11 (:1700) | 0/11 | match | — |
| PID Tuning | 0x2071 | MSP2_INAV_EZ_TUNE_SET | 11/0 (:3352) | 11/0 ACK | match | — |
| PID Tuning | 0x2010 | MSP2_INAV_MIXER | 0/9 (:1534) | 0/9 | match | — |
| PID Tuning | 117 | MSP_PIDNAMES | 0/47 (:740) | 0/47 | match | `ROLL;PITCH;YAW;ALT;Pos;PosR;NavR;LEVEL;MAG;VEL;` no NUL — identical, do not "fix" |
| PID Tuning | 6 | MSP_INAV_PID | 0/15 (:1307) | 0/15 | match | — |
| PID Tuning | 94 | MSP_PID_ADVANCED | 0/17 (:1288) | 0/17 | match | — |
| PID Tuning | 92 | MSP_FILTER_CONFIG | 0/23 (:1270) | 0/23 | match | — |
| PID Tuning | 111 | MSP_RC_TUNING | 0/11 (:693) | 0/11 | match | — |
| PID Tuning | 125 | MSP_RC_DEADBAND | 0/5 (:1238) | 0/5 | match | — |
| PID Tuning | 0x2031 | MSP2_SET_PID | 44/0 (:1888) | 44/0 ACK | match | — |
| PID Tuning | 7 | MSP_SET_INAV_PID | 15/0 (:2420) | 15/0 ACK | match | — |
| PID Tuning | 95 | MSP_SET_PID_ADVANCED | 17/0 (:2397) | 17/0 ACK | match | — |
| PID Tuning | 93 | MSP_SET_FILTER_CONFIG | 23/0 (:2356) | 23/0 ACK | match | — |
| PID Tuning | 204 | MSP_SET_RC_TUNING | 11/0 (:1944) | 11/0 ACK | match | — |
| PID Tuning | 218 | MSP_SET_RC_DEADBAND | 5/0 (:2311) | 5/0 ACK | match | — |
| PID Tuning | 219 | MSP_SET_RESET_CURR_PID | 0/0 (:2321) | — | missing | the page's "reset PIDs" button; no handler locally |

## 6. Receiver

Basis: `tabs/receiver.js:30-38`.

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Receiver | 0x2003 | MSP2_INAV_MISC | 0/41 (:820) | 0/41 | match | — |
| Receiver | 105 | MSP_RC | 0/ch·2 (:621) | 0/32 | match | direct: canonical and wire are both A,E,R,T |
| Receiver | 64 | MSP_RX_MAP | 0/4 (:1090) | 0/4 `00 01 03 02` | match | direct: internal `channelMap` is iNav AERT rcmap (1-based bias only) |
| Receiver | 44 | MSP_RX_CONFIG | 0/24 (:1048) | 0/24 | match | provider 6 = CRSF |
| Receiver | 125 | MSP_RC_DEADBAND | 0/5 (:1238) | 0/5 | match | — |
| Receiver | 0x2007 | MSP2_INAV_RATE_PROFILE | 0/15 (:706) | 0/15 | match | — |
| Receiver | 65 | MSP_SET_RX_MAP | 4/0 (:2968) | 4/0 ACK | match | — |
| Receiver | 45 | MSP_SET_RX_CONFIG | 24/0 (:2914) | 24/0 ACK | match | — |
| Receiver | 51 | MSP_SET_RSSI_CONFIG | 1/0 (:2958) | 1/0 ACK | match | — |
| Receiver | 218 | MSP_SET_RC_DEADBAND | 5/0 (:2311) | 5/0 ACK | match | — |
| Receiver | 200 | MSP_SET_RAW_RC | 16·2/0 (:1864) | — | missing | only used by the receiver test; no local RC injection path |

`MSP_RC` and `MSP_RX_MAP` are direct. The application now keeps iNav's
canonical AERT order (`rcChannels_t.us[2]` is yaw, `us[3]` is throttle; iNav
`rx/rx.c:72` `rcChannelLetters[] = "AERT"`), which is also the Configurator
order (`tabs/receiver.js` bar labels; `js/fc.js:getRcMapLetters()`).
`msp_fc.c` performs no order conversion; `MSP_RX_MAP` only removes the 1-based
bias of the persisted `channelMap`. The `00 01 03 02` capture above is iNav's
factory AETR map (`rx/rx.c:128,173`), matching the factory CLI `map AETR1234`
(aux slots 5..8 stay identity).


## 7. Modes

Basis: `tabs/auxiliary.js` (MSP_BOXIDS + MSP_MODE_RANGES; save via
MSP_SET_MODE_RANGE).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Modes | 119 | MSP_BOXIDS | 0/N (:775) | 0/11 | match | 11-box target table |
| Modes | 34 | MSP_MODE_RANGES | 0/160 (:746) | 0/160 | match | `MAX_MODE_ACTIVATION_CONDITION_COUNT` 40 both sides |
| Modes | 35 | MSP_SET_MODE_RANGE | 5/0 (:1903) | 5/0 ACK | match | — |
| Modes | 113 | MSP_ACTIVEBOXES | 0/8 (:427) | 0/8 | match (width) | see Setup row; local second word is zero |

## 8. Adjustments

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Adjustments | 52 | MSP_ADJUSTMENT_RANGES | 0/120 (:757) | 0/120 | match | 20 × 6 B |
| Adjustments | 53 | MSP_SET_ADJUSTMENT_RANGE | 7/0 (:1924) | 7/0 ACK | match | — |

## 9. Servos

Basis: Mixer → Servos (`loadServoMixRules`) and Outputs (`loadServoConfiguration`,
`sendServoConfigurations`).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Servos | 0x2020 | MSP2_INAV_SERVO_MIXER | 0/384 (:532) | 0/384 | match | 2 profiles × 32 rules × 6 B |
| Servos | 0x2021 | MSP2_INAV_SET_SERVO_MIXER | 6·n/0 (:2243) | 6·n/0 ACK | match | 1..32 rules, validated as a whole |
| Servos | 0x2200 | MSP2_INAV_SERVO_CONFIG | 8.0: 0/112 (:513) | **error frame** | missing | 8.0.1 replaced `MSP_SERVO_CONFIGURATIONS` with this command in `loadServoConfiguration`. The parser guards on `byteLength % 7`, so the 0-byte error frame yields an **empty servo table** rather than an exception: the Outputs page opens with no servo rows and every save of that table fails (0x2201 also missing). Layout: 16 × `{min u16, max u16, middle u16, rate u8}` = 112 B, a strict subset of the local 14-byte servo record. |
| Servos | 0x2201 | MSP2_INAV_SET_SERVO_CONFIG | 8.0: 1+7·n/0 (:2213) | — | missing | Outputs page save path |
| Servos | 120 | MSP_SERVO_CONFIGURATIONS | 0/224 (:501) | 0/224 | match | 16 × 14 B; still sent by nothing in 8.0.1, kept for older clients |
| Servos | 212 | MSP_SET_SERVO_CONFIGURATION | 15/0 (:2193) | 15/0 ACK | match | superseded by 0x2201 in 8.0.1 |
| Servos | 103 | MSP_SERVO | 0/32 (:498) | 0/32 all 1500 | match | — |
| Servos | 241 | MSP_SERVO_MIX_RULES | 0/224 (:521) | — | not-applicable | legacy MultiWii rule dump; 8.0.1 uses 0x2020 |

## 10. Mixer

Basis: `tabs/mixer.js:39-48` chain (`loadMixerConfig`, `loadMotors`,
`loadServoMixRules`, `loadMotorMixRules`, `loadOutputMappingExt`,
`loadTimerOutputModes`, `loadLogicConditions`, `loadEzTune`).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Mixer | 0x2010 | MSP2_INAV_MIXER | 0/9 (:1534) | 0/9 | match | — |
| Mixer | 0x2011 | MSP2_INAV_SET_MIXER | 9/0 (:3127) | 9/0 ACK | match | 8.0 ignores bytes 7/8; local requires motors 0 and servos 16. The client sends `0,0` as filler, so the save is accepted; a raw read-back echo is not. |
| Mixer | 104 | MSP_MOTOR | 0/16 (:615) | 0/16 all 1000 | match | — |
| Mixer | 0x2020 | MSP2_INAV_SERVO_MIXER | 0/384 (:532) | 0/384 | match | — |
| Mixer | 0x1005 | MSP2_COMMON_MOTOR_MIXER | 0/192 (:599) | 0/192 | match | 2 segments; second all zero (one motor profile) |
| Mixer | 0x1006 | MSP2_COMMON_SET_MOTOR_MIXER | 9/0 (:2291) | 9/0 ACK | match | — |
| Mixer | 0x210D | MSP2_INAV_OUTPUT_MAPPING_EXT2 | 8.0: 0/6·outputs (:1608) | 0/0 ACK | layout-differs | 8.0 emits 6 B per output (`timerId u8, usageFlags u32, specialLabels u8`) = **30 B** for this target; local answers an empty ACK (msp_fc.c:2480-2493). The client parses 0 records, so pin labels and timer overrides are missing; the page still opens. |
| Mixer | 0x200E | MSP2_INAV_TIMER_OUTPUT_MODE | 0/2·timers (:4118) | 0/0 | not-applicable (hardware) | no timer model; zero timers → empty, which is iNav's own zero-count result |
| Mixer | 0x200F | MSP2_INAV_SET_TIMER_OUTPUT_MODE | 8.0: 2/0 (:4138) | — | missing | mixer/outputs save of pin overrides |
| Mixer | 0x203B | MSP2_INAV_LOGIC_CONDITIONS_SINGLE | 1/14 (:3905) | 1/14 | match | 64-record PG read loop |
| Mixer | 0x2022 | MSP2_INAV_LOGIC_CONDITIONS | 0/896 (:558) | 0/896 | match | 64 × 14; required the transport fix in §12 |
| Mixer | 0x2070 | MSP2_INAV_EZ_TUNE | 0/11 (:1700) | 0/11 | match | — |

## 11. Outputs

Basis: `tabs/outputs.js:40-55` chain.

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Outputs | 0x2003, 36, 124, 104, 0x1005, 0x2020, 0x2010, 105, 90 | (see their page rows) | — | all match | match | — |
| Outputs | 0x2200 | MSP2_INAV_SERVO_CONFIG | 8.0: 0/112 (:513) | **error frame** | missing | page opens with an empty servo table, see Servos |
| Outputs | 0x2201 | MSP2_INAV_SET_SERVO_CONFIG | 8.0: 8/0 per servo (:2213) | — | missing | page save |
| Outputs | 0x210D | MSP2_INAV_OUTPUT_MAPPING_EXT2 | 8.0: 0/30 (:1608) | 0/0 | layout-differs | see Mixer |
| Outputs | 124 | MSP_3D | 0/6 (:1232) | 0/6 | match | — |
| Outputs | 217 | MSP_SET_3D | 6/0 (:2302) | 6/0 ACK | match | — |
| Outputs | 214 | MSP_SET_MOTOR | 8·2/0 (:2181) | — | missing | motor test sliders; no motor slot on this target, so the UI has nothing to drive |
| Outputs | 0x200A | MSP2_INAV_OUTPUT_MAPPING | 0/outputs·1 (:1588) | 0/5 `08 08 08 08 08` | match | obsolete in 8.0.1 (`loadOutputMapping` alerts) |
| Outputs | 115 | MSP_MOTOR_PINS | 0/8 (no case in 8.0 fc_msp.c) | — | not-applicable | removed in 8.0; never requested by 8.0.1 |

## 12. LED Strip

Basis: `tabs/led_strip.js:33-46` (`0x2048` → `46` → `127` → load HTML).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| LED Strip | 0x2048 | MSP2_INAV_LED_STRIP_CONFIG_EX | 0/640 (:1138) | 0/640, CRC valid after fix | match (fixed) | before the fix the 640-byte frame carried a CRC computed over a different payload tail; the client dropped it and the page never loaded. Root cause and fix in §13. |
| LED Strip | 46 | MSP_LED_COLORS | 0/64 (:1109) | 0/64 | match | 16 × `{h u16, s u8, v u8}`; defaults are iNav's palette |
| LED Strip | 47 | MSP_SET_LED_COLORS | 64/0 (:3006) | 64/0 ACK | match | — |
| LED Strip | 48 | MSP_LED_STRIP_CONFIG | 0/512 (:1118) | 0/512 | match | 128 × legacy u32 |
| LED Strip | 49 | MSP_SET_LED_STRIP_CONFIG | 5/0 (:3018) | 5/0 ACK | match | — |
| LED Strip | 127 | MSP_LED_STRIP_MODECOLOR | 0/135 (:1146) | 0/135 | match | 6·6 + 9 triples |
| LED Strip | 221 | MSP_SET_LED_STRIP_MODECOLOR | 3/0 (:3053) | 3/0 ACK | match | — |
| LED Strip | 0x2049 | MSP2_INAV_SET_LED_STRIP_CONFIG_EX | 6/0 (:3040) | 6/0 ACK | match | — |

The LED *data path* is still a stub: the records are persisted configuration
only; no LED effect engine paints pixels from them (documented in
`docs/fc/components/p1-msp-fc.md` §3.3).

## 13. Sensors

Basis: `tabs/sensors.js` loads no MSP data at open; it polls the graph sources
from intervals (`sensors.js:451-475`).

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| Sensors | 102 | MSP_RAW_IMU | 0/18 (:480) | 0/18 | deviation (MAG) | accel/gyro match; MAG is physical Q15 gauss, not iNav normalized magADC. Intentional, see §13.1. |
| Sensors | 109 | MSP_ALTITUDE | 0/10 (:634) | 0/10 | match | — |
| Sensors | 58 | MSP_SONAR | 0/4 (no case in 8.0 fc_msp.c) | 0/4 | match | no rangefinder: zero |
| Sensors | 0x2009 | MSP2_INAV_AIR_SPEED | 0/4 (:1526) | 0/4 | match | — |
| Sensors | 0x201E | MSP2_INAV_TEMPERATURES | 0/16 (:1664) | 0/16 zero | match | no temperature sensor; neutral `-1000` vs zero is a documented value difference |
| Sensors | 0x2019 | MSP2_INAV_DEBUG | 8.0: 0/32 (:1000) | **error frame** | missing | only polled when the Debug graph is enabled; the error reply makes the poll handler throw, so the debug graph stays empty. No impact on page open. |
| Sensors | 96 | MSP_SENSOR_CONFIG | 0/6 (:1322) | 0/6 | match | sensor selection panel |
| Sensors | 254 | MSP_DEBUG | 0/8 (:991) | — | missing | superseded by 0x2019; not requested |

### 13.1 MAG deviations (v31 raw contract)

- **`MSP_RAW_IMU` MAG** is the physical Q15 gauss view converted with
  `round(q15*1090/32768)`, so the Configurator Sensors tab divides by 1090 and
  shows gauss.  iNav publishes normalized `magADC` (`fc_msp.c:488-490`); this
  is a deliberate diagnostic-telemetry deviation and is zero in HIL.
- **`MSP_CALIBRATION_DATA`** carries raw `magZero[3]`/`magGain[3]` (1024
  unity), not a q15 scale (`fc_msp.c:1350-1388`).
- **`MSP_SET_CALIBRATION_DATA`** accepts 18/20/22/24/26/27 bytes.  18/20/22/24
  update raw mag zero, validate-and-ignore opflow and preserve the persisted
  gain; 26/27 update zero and gain (27 ignores the trailing byte); other
  lengths are rejected.  iNav writes mag gain from `>= 22` and is less strict
  about the accepted lengths (`fc_msp.c:2525-2563`); the local semantics are a
  recorded deviation in `fix-list.md`.

## 14. GPS

Basis: `tabs/gps.js:252-266` polling chain.

| page | cmd id | name | iNav request/reply bytes | local | verdict | defect |
|---|---|---|---|---|---|---|
| GPS | 106 | MSP_RAW_GPS | 0/18 (:912) | 0/18 | match | no fix yet |
| GPS | 107 | MSP_COMP_GPS | 0/5 (:923) | 0/5 | match | — |
| GPS | 166 | MSP_GPSSTATISTICS | 0/20 (:950) | **error frame** | missing | **GPS data panel blocker.** The chain is 106 → 107 → 166 → `update_gps_ui`; the error reply makes the `MSP_GPSSTATISTICS` parser read past a zero-length buffer, so lat/lon/sats/speed never render. Layout: `u16 dt, u32 errors, u32 timeouts, u32 packets, u16 hdop, u16 eph, u16 epv` = 20 B. |
| GPS | 0x2090 | MSP2_ADSB_VEHICLE_LIST | 8.0: 1+10·n (:960) | **error frame** | missing | only polled when the ADSB feature/overlay is enabled; empty list would be `00`. |
| GPS | 0x2050 | MSP2_INAV_GPS_UBLOX_COMMAND | 8.0: 6+n/0 (:3339) | — | missing | GPS configuration save (UBX CFG injection) |
| GPS | 121 | MSP_NAV_STATUS | 0/8 (:928) | — | missing | not requested by 8.0.1 GPS tab; used by OSD/mission views |
| GPS | 20 | MSP_WP_GETINFO | 0/4 (:1447) | — | missing | mission view (out of scope) |

---

## 15. Defect list, ordered by blast radius

| # | defect | pages broken | measured proof | source |
|---|---|---|---|---|
| D1 | **Fixed.** Outbound relay packet was sized for inputs (512 B), so the 640 B LED-EX and 896 B logic-condition replies were corrupted: the `$X>` header written into the overlapping `frame[]` landed in payload bytes 518..525, and the transmitted CRC no longer matched | LED Strip (never opened); also 0x2022 | before: `0x2048` 649 B, payload[518..]=`24 58 3e 00 48 20 80 02`, CRC `0x68` vs computed `0x7b`; after: payload[512..640]=0, CRC valid | console.c:4027-4040, msp_protocol.h:89 |
| D2 | **MSP2_INAV_RATE_DYNAMICS (0x2060) missing** | PID Tuning (never opened; save also needs 0x2061) | `$X! 00 60 20 00 00 7c` (local 0 B, iNav 6 B) | iNav 8.0 fc_msp.c:1718-1727; local: no row in `msp_fc.c:3884-4105` |
| D3 | **MSP2_INAV_SERVO_CONFIG (0x2200) missing** (+ setter 0x2201) | Outputs: opens with an empty servo table; servo configuration cannot be read or saved | `$X! 00 00 22 00 00 e1` (local 0 B, iNav 112 B reply / 8 B per-servo write) | iNav 8.0 :513-520, :2213; local: no row in `msp_fc.c:3884-4105` |
| D4 | **MSP_GPSSTATISTICS (166) missing** | GPS data panel (lat/lon/sats never update) | `$M! 00 a6 a6` (local 0 B, iNav 20 B) | iNav 8.0.0 :950; local: no row in `msp_fc.c:3884-4105` |
| D5 | `MSP2_INAV_OUTPUT_MAPPING_EXT2` replies empty instead of 6 B/output | Mixer + Outputs: no pin labels, no timer overrides | expected 42 B for 7 outputs (6 B x 7), measured 0 | iNav 8.0 :1608; local msp_fc.c:2480-2493 |
| D6 | `MSP2_INAV_SET_TIMER_OUTPUT_MODE` (0x200F) missing | Mixer/Outputs save of pin overrides | error frame (local 0 B, iNav 2 B request) | iNav 8.0 :4138; local: no row |
| D7 | `MSP_ACTIVEBOXES` / `MSP2_INAV_STATUS` box-mask width | none: 16 boxes fit 32 bits; high word is zero by definition | 8 B / 22 B, high box word zero | iNav 8.0.0 :427-433, :459-477; local msp_fc.c:1018-1035 |
| D8 | `MSP_SET_RESET_CURR_PID` (219) and `MSP2_INAV_SET_RATE_DYNAMICS` (0x2061) missing | PID Tuning save/reset | error frame (219 = 0-byte ACK, 0x2061 = 6-byte ACK) | iNav 8.0.0 :2321, :3380; local: no rows |
| D9 | `MSP_SET_MOTOR` (214) missing | Outputs motor test (no motor slot on this target) | error frame (local 0 B, iNav 16 B request) | iNav 8.0.0 :2181; local: no row |
| D10 | `MSP_SET_RAW_RC` (200) missing | Receiver test | error frame (local 0 B, iNav 32 B request) | iNav 8.0.0 :1864; local: no row |
| D11 | `MSP2_ADSB_VEHICLE_LIST` (0x2090) missing | GPS page, only with ADSB enabled | error frame (local 0 B, iNav 1+10·n) | iNav 8.0 :960; local: no row |
| D12 | `MSP2_INAV_DEBUG` (0x2019) missing | Sensors debug graph, only when enabled | error frame (local 0 B, iNav 32 B) | iNav 8.0 :1000; local: no row |
| D13 | **Fixed.** `MSP_NAME` now streams `systemConfig.craftName` bytes up to the NUL, and `MSP_SET_NAME` persists them | none (Configurator round-trips the name) | empty default replies 0 B; set-then-read returns the stored bytes | iNav 8.0.0 :1512, :3107; local `handleNameRead` / `handleSetName` |
| D14 | `MSP2_COMMON_PG_LIST` takes 1.74 s | settings UI (all tabs using `Settings`), and any 8.x tab enumeration; close to a reply timeout | measured 1.74 s, 168 B | local msp_fc.c:1749-1808 |
| D15 | missing read-only ids unused by 8.0.1: `MSP_LOOP_TIME` (73), `MSP_VOLTAGE_METER_CONFIG` (56), `MSP_NAV_STATUS` (121), `MSP_WP_GETINFO` (20), `MSP_DEBUG` (254), `MSP_SERVO_MIX_RULES` (241), `MSP_MOTOR_PINS` (115, removed in 8.0) | none in the 15 pages | error frames | see page rows |
| D16 | extra ids vs iNav 8.0: `MSP_ARMING_CONFIG` (61), `MSP_SET_ACC_TRIM` (239) | none — the 8.0.1 Configuration save chain still sends 239 | both ACK | iNav has the ids but no 8.0 cases |

## 16. Mechanical fixes applied

**F1 — outbound relay buffer (D1).** `mspPacket_t.payload` was
`MSP_PORT_INBUF_SIZE` (512 B) while `handleMsp()` copies the handler reply
into it before encoding. Replies larger than 512 B overflowed the struct and
the `frame[]` scratch buffer overwrote the payload tail. The array is now
`MSP_PORT_OUTBUF_SIZE` (1024 B), the same bound `mspFcHandle()` enforces on
every reply, with a compile-time assertion
(`msp_protocol.h:89` and the assertion at `:93-94`). The v2 oversize rule, EEPROM write and reboot
flow are untouched.

Wire proof (after flashing `build_fc`):

```
0x2048 framesize=649 declared=640 crc_ok=True  payload[512..640] all zero
0x0030 framesize=521 declared=512 crc_ok=True
0x2022 framesize=905 declared=896 crc_ok=True
```

Host proof: new `test_msp_led_strip_config_ex_reply_crc` in the existing
`test_console` executable (no new executable): requests 0x2048 through
`consoleProcess()`, asserts a 649-byte `$X>` frame, that payload bytes
512..639 are zero, and that the CRC verifies. Note: the host build does not
reproduce the stack aliasing (different layout), so this test locks the
frame contract while the authoritative before/after evidence is the wire
measurement above.

Gates after the fix:

```
ctest --test-dir test/build --output-on-failure   72/72 passed
tools/check_fixed.sh                              OK
build_fc    sensor_converter.bin 0x74930
build_4uart sensor_converter.bin 0x73980
stm32f401/build                                   text 39431
```

No other fix was applied. D2..D16 need new data sources or new
validation semantics and are reported, not patched, per the task plan.

## 17. Bench evidence

Read-only sweep, 73 registered read commands, all answered:

```
1   MSP_API_VERSION        3   000205
2   MSP_FC_VARIANT         4   494e4156
3   MSP_FC_VERSION         3   080000
4   MSP_BOARD_INFO         16  47593837010000010746435f47593837
5   MSP_BUILD_INFO         27  4f6374203232203230323631353a30303a30306c6f63616c303030
10  MSP_NAME               0   (empty craftName; pre-D13-fix sweep measured 1 NUL)
36  MSP_FEATURE            4   00040110
38  MSP_BOARD_ALIGNMENT    6   000000000000
42  MSP_MIXER              1   03
44  MSP_RX_CONFIG          24  066c07dc054c0400e803d007000000000000000000000001
64  MSP_RX_MAP             4   00010203
75  MSP_FAILSAFE_CONFIG    20  01c8e803000000000138ff6400d3ff3200000001
96  MSP_SENSOR_CONFIG      6   010101060000
101 MSP_STATUS             11  bc31000001000000000000
113 MSP_ACTIVEBOXES        4   00000000
119 MSP_BOXIDS             11  000102030a0b0c1b1c1d26
150 MSP_STATUS_EX          16  af310000010000000000000000000000
160 MSP_UID                12  000000000000000000000000
117 MSP_PIDNAMES           47  524f4c4c3b50495443483b...56454c3b
120 MSP_SERVO_CONFIGURATIONS 224
6   MSP_INAV_PID           15  000000000050020000001e00000000
92  MSP_FILTER_CONFIG      23  0000000000000001000000010000000100000000000000
94  MSP_PID_ADVANCED       17  00000000000000000000f4010000000000
111 MSP_RC_TUNING          11  6446141414003200dc0514
125 MSP_RC_DEADBAND        5   0000000000
103 MSP_SERVO              32  16 x 05dc
104 MSP_MOTOR              16  8 x 03e8
8192  MSP2_INAV_STATUS     18  cb3100004380000000000000000000000000
8194  MSP2_INAV_ANALOG     24  (zero)
8195  MSP2_INAV_MISC       41  dc050000d007e803dc0504000000000000000000a9014a01a4015e01...
8197  MSP2_INAV_BATTERY_CONFIG 29  00000000a9014a01a4015e01...
8199  MSP2_INAV_RATE_PROFILE 15  320000dc0546141414142314646464
8202  MSP2_INAV_OUTPUT_MAPPING 5  0808080808
8208  MSP2_INAV_MIXER      9   000000010018000c10
8224  MSP2_INAV_SERVO_MIXER 384
8240  MSP2_PID             44  3264000032640000ff640000...
8250  MSP2_INAV_MISC2      10  01000000000000000000
4101  MSP2_COMMON_MOTOR_MIXER 192
4103  MSP2_COMMON_SETTING_INFO 28 6174745f6b7000d10704000000000080ffffff7f0000000000800000
4105  MSP2_COMMON_SERIAL_CONFIG 36 00 40 00000000 00 00 00 00 | 01 02 00000000 04 00 00 | ...
```

Problem frames (before the fixes in §16, or still present):

```
0x2048  before: 649 B, CRC invalid, payload[518] = '$'   (D1)
0x2048  after:  649 B, CRC valid,  payload[512..] = 0    (D1 fixed)
0x2022  before: 905 B, CRC invalid                       (D1)
0x2022  after:  905 B, CRC valid                         (D1 fixed)
0x2060  $X! 00 60 20 00 00 7c                            (D2)
0x2200  $X! 00 00 22 00 00 e1                            (D3)
166     $M! 00 a6 a6                                     (D4)
0x210D  $X> 00 0d 21 00 00 62   (0 B, expected 30 B)     (D5)
0x2019  $X! 00 19 20 00 00 8e                            (D12)
0x2090  $X! 00 90 20 00 00 c7                            (D11)
PG_LIST 168 B after 1.74 s                              (D14)
```

Page chains replayed exactly as 8.0.1 requests them (all v2 frames):
Setup, Ports, Configuration, Battery, Failsafe, PID, Receiver, Modes,
Adjustments, Servos, Mixer, Outputs, LED Strip, Sensors, GPS. Every reply
used the request's framing version; every reply above 255 B was a `$X>`
frame with a verified CRC after fix F1.

Two page loads were re-run end to end after F1: the LED chain
(`0x2048` → `46` → `127`) is now byte-clean, and the PID chain still stops at
`0x2060` with the error frame described in D2.

## 18. Not claimed

- No page is claimed "working" from the wire alone. PID (D2) and the GPS data
  panel (D4) are blocked by missing commands; Outputs (D3) opens with an empty
  servo table and cannot save it. None was exercised in a GUI.
- The LED page's *transport* is conformant after F1, but the LED effect engine
  is still a stub; the page renders configuration, not pixels.
- The battery and current pages report configuration only; the board has no
  measurement source.
- D2/D3/D4 (and the saves D6/D8/D9/D10/D11) need new handlers or data sources;
  they are not mechanical and were deliberately not patched.

---

## 19. 2026-11-02 surface alignment (r76)

Base correction: the authority is `tools/reference/inav` (8.0.0).
Everything below was re-measured on
`/dev/ttyACM1` after the r76 build.

### 19.1 Defects closed

| Id | Item | Local implementation | Bench measurement |
|---|---|---|---|
| D2 | `MSP2_INAV_RATE_DYNAMICS` 0x2060 / 0x2061 | PG 12 `rateDynamics` (6 u8), storage v20, CLI `rate_dynamics_*` | read 6 B `64 64 0a 0a 00 00`; 0x2061 write -> read same; CLI `set` -> `save` -> read `7b … 07`; 0x2061 -> `MSP_EEPROM_WRITE` -> CLI `get` 130 / 45 |
| D3 | `MSP2_INAV_SERVO_CONFIG` 0x2200 / 0x2201 | `servoParams[]`, 7 B per servo, setter index+7 | read 112 B; CLI `servo 3 1100 1900 1500 80` -> save -> MSP entry 3 `4c 04 6c 07 dc 05 50`; 0x2201 index 5 -> save -> CLI `servo 5 1200 1800 1550 55` |
| D4 | `MSP_GPSSTATISTICS` 166 | 20 B layout, counters zero (no GPS driver) | len 20, all zero |
| D5 | `MSP2_INAV_OUTPUT_MAPPING_EXT2` 0x210D | 6 B per output; `MSP_FC_OUTPUT_MAPPING_COUNT` = `TARGET_PWM_CHANNELS` = 7, so the reply size is 42 B | earlier bench run at 5 outputs: len 30, `TIM_USE_SERVO` (0x08), label 0; 42 B at the current 7 outputs not re-measured |
| D7 | `MSP_ACTIVEBOXES` / `MSP2_INAV_STATUS` width | `MSP_ACTIVEBOXES` is two u32 words; `MSP2_INAV_STATUS` is 22 B but the local box-mode high word is zero | 8 B / 22 B (high box word zero) |
| D8 | `MSP_SET_RESET_CURR_PID` 219, 0x2061 | `pidProfileResetActive()` + rate-dynamics setter | 219 ACK (unit test), 0x2061 measured above |
| D9 | `MSP_SET_MOTOR` 214 | 16 B request -> `motor_disarmed[]` | unit test, ACK on bench |
| D12 | `MSP2_INAV_DEBUG` 0x2019 | 32 B, slots zero (no debug collector) | len 32 |
| D13 | `MSP_NAME` craft-name stream | `systemConfig.craftName[17]`, persisted in PG 18; empty default | len 0 for the empty default, N bytes after `MSP_SET_NAME` |

### 19.2 Deviations kept (with reason)

| Id | Item | Why it stays different |
|---|---|---|
| D6 | `MSP2_INAV_SET_TIMER_OUTPUT_MODE` 0x200F | **Superseded 2026-12-27:** implemented with PG 1032 config view, virtual timer groups, armed guard and storage block 60; see `candidate-output-model-design.md` Rev 4 §4.7. |
| D10 | `MSP_SET_RAW_RC` 200 | There is no MSP receiver provider; the receiver is a serial protocol (CRSF/iBUS).  Accepting channel frames would invent a receiver. |
| D11 | `MSP2_ADSB_VEHICLE_LIST` 0x2090 | No ADSB receiver. |
| D15 | unused read-only ids | Not referenced by the 8.0.1 pages this firmware targets. |
| D16 | extra ids 61 / 239 | Kept for the 8.0.1 Configuration save chain; they ACK without state, as iNav does. |

### 19.3 CLI semantics that look like failures

`exit` and Ctrl-D request a reboot (`main/cli/console.c:629-630`, following
iNav `cli.c:3252-3269`).  Unsaved changes are therefore lost when a CLI session
ends, and a cross-surface readback must go through `save`:

* CLI `set` -> `save` -> reboot -> MSP read
* MSP write -> `MSP_EEPROM_WRITE` -> reboot -> CLI `get`

Both directions were exercised above; an "immediate" CLI-to-MSP read without a
save is not a valid check on this firmware or on iNav.

### 19.4 Persistence

`STORAGE_VERSION` is 20.  PG 12 grew from 60 to 78 bytes (26 per profile).  A
version 19 container still loads: the version gate accepts 19, PG 12 accepts the
60-byte record and copies only the pre-`rateDynamics` prefix, so every existing
rate value survives and the six new bytes take their factory defaults
(`test_pg.c:test_control_rate_profiles_v19_width_migrates`,
`test_storage_v17.c:test_v19_container_still_loads`).

## 20. 2026-12-25 motor configuration settings (current update)

Recorded: 2026-12-25. The earlier 2026-11-02 capture above remains historical;
this section records the current four Outputs settings and their evidence.

The generic settings API (`MSP2_COMMON_SETTING_INFO` 0x1007,
`MSP2_COMMON_SETTING` 0x1003, `MSP2_COMMON_SET_SETTING` 0x1004) now exposes:

| Setting | Index | Wire type | Section | Mode | Range | pgId | Profile / count |
|---|---|---|---|---|---|---|---|
| `throttle_idle` | 0xF002 | 5 (float) | 24 (`3 << 3`) | 0 (DIRECT) | 0..30 | 11 | active battery profile / 3 |
| `throttle_scale` | 0xF003 | 5 (float) | 24 (`3 << 3`) | 0 (DIRECT) | 0..1 | 11 | active battery profile / 3 |
| `motorstop_on_low` | 0xF004 | 0 (U8) | 32 (`4 << 3`) | 0x40 (LOOKUP) | 0..1 | 20 | active mixer profile / 2 |
| `motor_poles` | C1 index 1132 | 0 (U8) | 0 (MASTER) | 0 (DIRECT) | 4..255 | 2037 | 0 / 0 |

Defaults are `throttle_idle = 8.0f` (`00 00 00 41`), `throttle_scale = 1.0f`
(`00 00 80 3f`), `motorstop_on_low = 0` (lookup `OFF\0ON\0`), and `motor_poles =
14`. Host evidence: `test_msp_fc` (`test_virtual_settings_info_layout_and_section`,
`test_virtual_float_round_trip_and_bounds`,
`test_virtual_settings_profile_isolation`,
`test_virtual_settings_write_requires_explicit_save`,
`test_motor_poles_c1_msp_round_trip`) and `test_console` CLI parity tests all
pass in the 108/108 host ctest run. C6 bench readback after flashing the
2026-12-25 image verified the INFO/read bytes and a CLI/MSP save/reboot
round-trip, including `motorstop_on_low` agreement with `MSP2_INAV_MIXER`
(0x2010 byte 2); details and commands are in `fix-list.md` under
"Motor configuration exposure and ESC RPM alignment (2026-12-25)".

Still **BENCH-PENDING**: iNav Configurator 8.0.1 Outputs-page GUI display,
toggle/save and restart verification (headless environment: `DISPLAY` and
`WAYLAND_DISPLAY` unset). This section does not claim a GUI pass.
