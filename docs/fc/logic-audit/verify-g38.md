### 0x201A MSP2_BLACKBOX_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSPv2 frame for 0x201A with an empty payload. iNav 8.0 built with USE_BLACKBOX replies a 10-byte payload `01 <device> <rate_num le16> <rate_denom le16> <includeFlags le32>`; iNav 8.0 built without USE_BLACKBOX replies 6 zero bytes. Project replies 10 zero bytes. No iNav build yields the project's 10-zero-byte payload.
- Evidence: iNav `src/main/fc/fc_msp.c:1177` (`sbufWriteU8(dst, blackboxConfig()->device);`) and `src/main/fc/fc_msp.c:1182` (`sbufWriteU8(dst, 0); // Blackbox not supported`); project `main/protocol/msp/msp_fc.c:3657` (`memset(reply, 0, 10);`) with the 10-byte row at `main/protocol/msp/msp_fc.c:5394`.

### 0x201E MSP2_INAV_TEMPERATURES
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSPv2 frame for 0x201E with an empty payload on a board with no temperature sensor configured. iNav built with USE_TEMPERATURE_SENSOR replies 16 bytes `18 FC 18 FC 18 FC 18 FC 18 FC 18 FC 18 FC 18 FC` (eight u16 equal to -1000, because temperatureSensorValueIsValid() reads an all-zero sensorStatus); project replies 16 bytes of `00`. In a build without USE_TEMPERATURE_SENSOR the iNav case is absent and the answer is the MSP error frame, which also is not 16 zero bytes.
- Evidence: iNav `src/main/fc/fc_msp.c:1668` (`sbufWriteU16(dst, valid ? temperature : -1000);`), `src/main/sensors/temperature.c:152-155`; project `main/protocol/msp/msp_fc.c:4897` (`memset(reply, 0, MSP_FC_TEMPERATURES_SIZE);`) with the 16-byte row at `main/protocol/msp/msp_fc.c:5364`.

### 0x201F MSP_SIMULATOR
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: payload `02 01` (version 2, HITL_ENABLE). iNav on a build without USE_OSD: version passes, HITL is enabled, dataSize 2 is below 14 so no sample block is parsed, and the reply is 8 input bytes + 1 status byte + 4 debug bytes + 6 attitude bytes + the 2-byte OSD block `FF 00` = 21 bytes with result ACK. Project: version passes, hilSetActive(true), reply is 424 bytes. Second input: payload `00 01`; iNav breaks at the version check before writing any byte and sends an ACK frame with a 0-byte payload, project returns -1 and the console emits the error frame whose direction byte is `!` with a 0-byte payload. Third input, payload `02 01` twice on a PLATFORM_MULTIROTOR config: the iNav status byte has bit 7 clear and the debug-index field advances 0 then 1, the project status byte is always `80` and the debug field is always 0.
- Evidence: iNav `src/main/fc/fc_msp.c:3945` (`if (tmp_u8 != SIMULATOR_MSP_VERSION) {`), `src/main/fc/fc_msp.c:4089`, `src/main/fc/fc_msp.c:4112`; project `main/protocol/msp/msp_fc.c:3370` (`if (p[0] != MSP_FC_SIMULATOR_VERSION) {`), `main/protocol/msp/msp_fc.c:3445` (`return MSP_FC_SIMULATOR_REPLY_SIZE;`), `main/cli/console.c:4154` (`mspEncodeErrorPacket(...)`) and `main/protocol/msp/msp_protocol.c:126` (`buf[pos++] = '!';`).

### 0x2020 MSP2_INAV_SERVO_MIXER
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSPv2 frame for 0x2020 with an empty payload, mixer profile index 0, every rule at its reset value. iNav serializes MAX_SERVO_RULES = 36 six-byte records per profile: 432 bytes when MAX_MIXER_PROFILE_COUNT is 2, 216 bytes when it is 1. Project serializes 32 records per profile for 2 profiles = 384 bytes. The payload length separates the two for this zero-payload request before any rule content is considered, and the iNav-only records 32..35 occupy bytes 192..215, which the project uses for profile 1 record 0.
- Evidence: iNav `src/main/flight/servos.h:23` (`#define MAX_SUPPORTED_SERVOS 18`), `src/main/flight/servos.h:138` (`#define MAX_SERVO_RULES (2 * MAX_SUPPORTED_SERVOS)`), `src/main/fc/fc_msp.c:544` (`if(MAX_MIXER_PROFILE_COUNT==1) break;`); project `main/protocol/msp/msp_fc.c:391-393` (READ_SIZE = 32 * 6 * 2), `main/control/mixer.h:59-60`.

### 0x2021 MSP2_INAV_SET_SERVO_MIXER
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: payload `00 01 01 E8 03 64 00` (7 bytes: rule index 0, targetChannel 1, inputSource 1, rate 1000, speed 100, conditionId 0). iNav: dataSize is 7 and index 0 < 36, so rule 0 is written, loadCustomServoMixer() runs and the reply is ACK; the next 0x2020 read carries `01` at rule 0 byte 0. Project: 7 % 6 = 1, the request returns -1, the error frame is emitted and rule 0 keeps its previous value.
- Evidence: iNav `src/main/fc/fc_msp.c:2245` (`if ((dataSize == 7) && (tmp_u8 < MAX_SERVO_RULES)) {`); project `main/protocol/msp/msp_fc.c:1197-1198` (`if (request->dataSize == 0 ||` / `request->dataSize % MSP_FC_INAV_SERVO_MIXER_RULE_SIZE != 0 ||`).

### 0x2022 MSP2_INAV_LOGIC_CONDITIONS
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: CLI line `logic 0 1 -1 21 0 0 0 0 0`, then MSPv2 frame for 0x2022 with an empty payload. iNav accepts operation 21 (below LOGIC_CONDITION_LAST 55) with operand types 0, stores enabled=1 and operation=21 and the reply slot 0 is `01 FF 15 00 00 00 00 00 00 00 00 00 00 00`. Project cmdLogic rejects operation 21 because logicConditionOperationSupported(21) is false, prints CLI_LOGIC_ERROR and leaves s_conditions[0] untouched, so slot 0 of the 896-byte reply is 14 zero bytes.
- Evidence: iNav `src/main/fc/cli.c:2243` (`args[OPERATION] >= 0 && args[OPERATION] < LOGIC_CONDITION_LAST &&`), `src/main/programming/logic_condition.h:87` (`LOGIC_CONDITION_LAST = 55`), `src/main/fc/fc_msp.c:559-560`; project `main/cli/console.c:2263` (`logicConditionOperationSupported((uint8_t)operation) &&`), `main/fc/logic_conditions.c:110-124`, `main/protocol/msp/msp_fc.c:4903` (`return (int)logicConditionsCount() * (int)LOGIC_CONDITION_WIRE_SIZE;`).
