### 0x200C MSP2_INAV_SET_MC_BRAKING

> Historical audit evidence. The referenced BRG target was removed;
> `FC_C6_GY87` is the only current target.
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x200C, payload = `34 12 00 00 00 00 00 00 00 00 00 00 00 00` (14 bytes). iNav (USE_MR_BRAKING_MODE is on: `src/main/target/common.h:84`) takes the `dataSize == 14` branch, stores `navConfigMutable()->mc.braking_speed_threshold = 0x1234` and returns ACK: reply frame `$X>` with a zero-length payload; a later cmd=0x200B read returns 14 bytes starting `34 12`. Project: `handleSetMcBraking` ignores the request and returns -1 for every length, so that frame is answered with the `$X!` error frame and a later 0x200B read (table row 5440, `writeNothing`, fixedSize 0) returns a zero-length payload.
- Evidence: iNav `src/main/fc/fc_msp.c:3220` `navConfigMutable()->mc.braking_speed_threshold = sbufReadU16(src);` (guard at 3218, read case at 1634); project `main/protocol/msp/msp_fc.c:3957` `return -1;`

### 0x200D MSP2_INAV_OUTPUT_MAPPING_EXT
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x200D, zero-length payload. iNav build for MATEKF405 (`timerHardware[]` at `src/main/target/MATEKF405/target.c:24-35` has 7 entries, all `TIM_USE_OUTPUT_AUTO` = 0x0C, none with PPM/PWM) replies with a 14-byte payload `02 0C 07 0C 07 0C 07 0C 01 0C 00 0C 03 0C` (timer2id of TIM3/TIM8/TIM8/TIM8/TIM2/TIM1/TIM4, then the low usage byte). Project build BRG_C6_LP_MSP_CRSF2_PWM (TARGET_OUTPUT_SLOT_COUNT 9, all slots `OUTPUT_DOMAIN_SERVO`) replies with an 18-byte payload `00 08 01 08 02 08 03 08 04 08 05 08 06 08 07 08 08 08`. The reply length and every second byte differ.
- Evidence: iNav `src/main/fc/fc_msp.c:1602` `sbufWriteU8(dst, timer2id(timerHardware[i].tim));` (case at 1596, usage byte at 1604); project `main/protocol/msp/msp_fc.c:4044` `entry[1] = (uint8_t)(outputSlotDomain(i) == OUTPUT_DOMAIN_MOTOR` (slot count from `main/targets/esp32c6_common.h:31`, slots at `main/targets/BRG_C6_LP_MSP_CRSF2_PWM.h:43-51`)

### 0x200E MSP2_INAV_TIMER_OUTPUT_MODE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x200E, zero-length payload. iNav STM32F4 build (`HARDWARE_TIMER_DEFINITION_COUNT` = 14, `src/main/drivers/timer.h:53-54`) takes `dataSize == 0`, writes 14 `{index, outputMode}` pairs = 28 bytes, and returns ACK; with every `outputMode` initialised to 0 the payload is `00 00 01 00 02 00 03 00 04 00 05 00 06 00 07 00 08 00 09 00 0A 00 0B 00 0C 00 0D 00`. Project `handleTimerOutputMode` returns 0 for that frame, so the ACK frame carries a zero-length payload.
- Evidence: iNav `src/main/fc/fc_msp.c:4122` `sbufWriteU8(dst, timerOverrides(i)->outputMode);` (case at 4118); project `main/protocol/msp/msp_fc.c:2610` `return request->dataSize == 0 ? 0 : -1;`

### 0x200F MSP2_INAV_SET_TIMER_OUTPUT_MODE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x200F, payload `00 01` (timer 0, outputMode 1). iNav checks `timer < HARDWARE_TIMER_DEFINITION_COUNT` (0 < 14), writes `timerOverridesMutable(0)->outputMode = 1`, returns ACK with a zero-length payload; a follow-up cmd=0x200E with payload `00` returns `00 01`. Project `handleSetTimerOutputMode` returns -1 for every payload, so that frame is answered with the `$X!` error frame and the follow-up 0x200E with payload `00` is answered with the `$X!` error frame (dataSize != 0).
- Evidence: iNav `src/main/fc/fc_msp.c:4143` `timerOverridesMutable(timer)->outputMode = outputMode;` (case at 4138); project `main/protocol/msp/msp_fc.c:4028` `return -1;`

### 0x2010 MSP2_INAV_MIXER
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x2010, zero-length payload. iNav MATEKF405 build (`MAX_SUPPORTED_MOTORS` = 12 because `TARGET_MOTOR_COUNT` is undefined, `src/main/flight/mixer.h:25-27`; `MAX_SUPPORTED_SERVOS` = 18, `src/main/flight/servos.h:23`) replies with 9 bytes whose bytes 7 and 8 are `0C 12` and whose byte 2 is the stored `mixerConfig()->motorstopOnLow` (set `motorstop_on_low = ON` in config and byte 2 reads `01`). Project replies with 9 bytes whose bytes 7 and 8 are `00 10` (zero motor-domain slots on this target, `MAX_SUPPORTED_SERVOS` 16 at `main/control/mixer.h:59`) and whose byte 2 is the literal 0.
- Evidence: iNav `src/main/fc/fc_msp.c:1537` `sbufWriteU8(dst, mixerConfig()->motorstopOnLow);` and `src/main/fc/fc_msp.c:1541-1542` `sbufWriteU8(dst, MAX_SUPPORTED_MOTORS);` / `sbufWriteU8(dst, MAX_SUPPORTED_SERVOS);`; project `main/protocol/msp/msp_fc.c:1126` `reply[2] = 0;` and `main/protocol/msp/msp_fc.c:1130-1131` `reply[7] = motorCount;` / `reply[8] = MSP_FC_SERVO_COUNT;`

### 0x2011 MSP2_INAV_SET_MIXER
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP v2 request cmd=0x2011, payload `01 00 01 01 00 00 00 00 00` (motorDirectionInverted=1, ignored byte=0, motorstopOnLow=1, platformType=1, hasFlaps=0, preset=0, two ignored counts). iNav accepts `dataSize == 9`, stores `motorstopOnLow = 1`, `motorDirectionInverted = 1`, calls `mixerUpdateStateFlags()`, returns ACK with a zero-length payload; a follow-up cmd=0x2010 returns byte0 = `01` and byte2 = `01`. Project rejects the frame because `payload[2] != 0` (`01`), answers with the `$X!` error frame, changes nothing, and a follow-up cmd=0x2010 still returns byte0/byte2 from the previous configuration (byte2 = `00`).
- Evidence: iNav `src/main/fc/fc_msp.c:3131` `mixerConfigMutable()->motorstopOnLow = sbufReadU8(src);` and `src/main/fc/fc_msp.c:3137` `mixerUpdateStateFlags();`; project `main/protocol/msp/msp_fc.c:1297` `if (payload[2] != 0 || payload[3] != config->platformType) {` returning -1 at 1298
