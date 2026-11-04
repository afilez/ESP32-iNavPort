# verify-g28 — counterexample verification

### MSP_SELECT_SETTING (0x00D2)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request payload `{0x01, 0x00}` (profile 1 plus one trailing byte). iNav `sbufReadU8Safe` consumes 0x01, ignores the trailing byte, and with ARMED clear calls `setConfigProfileAndWriteEEPROM(1)`: `current_profile_index` becomes 1, PG profile 1 is activated, control-rate profile 1 is selected, EEPROM is written then re-read, confirmation beeps are emitted, then a zero-payload ACK. Project sees `dataSize > 1` and returns -1, so `console.c` emits an error frame for command 210; profile index, PG state and storage are untouched. Reply bytes differ and stored state differs.
- Evidence: iNav `src/main/fc/fc_msp.c:1850`-`1851`, `src/main/fc/config.c:462`-`471` (`suspendRxSignal()` at 466); project `main/protocol/msp/msp_fc.c:2019`-`2028`, `main/cli/console.c:4147`, table row `main/protocol/msp/msp_fc.c:5248`.

### MSP_SET_HEAD (0x00D3)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request payload `{0x01, 0x2C, 0xFF}` (3 bytes). iNav `sbufReadU16Safe` reads 300, ignores the third byte, stores 300 in `headingHoldTarget` (later read as the yaw heading-hold reference at `flight/pid.c:961`), then ACKs. Project rejects `dataSize != 2` with -1 and emits an error frame; no heading state is stored. Reply bytes and stored state differ.
- Evidence: iNav `src/main/fc/fc_msp.c:1857`-`1858`, `src/main/flight/pid.c:916`-`918`, `src/main/flight/pid.c:961`; project `main/protocol/msp/msp_fc.c:3554`-`3556`, `main/cli/console.c:4147`, table row `main/protocol/msp/msp_fc.c:5380`.

### MSP_SET_SERVO_CONFIGURATION (0x00D4)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 15-byte payload with channel index 16, min=1000, max=2000, middle=1500, rate=100, seven filler bytes. iNav: 16 < `MAX_SUPPORTED_SERVOS` (18), so it writes `servoParams(16)` and recomputes `servoMetadata[16].scaleMax/scaleMin`, then ACKs. Project: `channel >= MSP_FC_SERVO_COUNT` (16) returns -1 and emits an error frame; no servo parameter is written. Reply bytes and stored state differ. A second concrete case: channel 0 with middle=1000, min=1000, max=2000 is ACKed and stored by iNav, while project rejects `travel <= 0` with an error frame.
- Evidence: iNav `src/main/fc/fc_msp.c:2197`-`2210`, `src/main/flight/servos.c:147`-`149`, `src/main/flight/servos.h:23`; project `main/protocol/msp/msp_fc.c:1561`-`1582`, `main/control/mixer.h:59`, `main/control/mixer.c:261`-`269`.

### MSP_SET_MOTOR (0x00D6)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 16-byte payload whose first two bytes are `0xFF 0xFF` and the remaining six values are zero. iNav `const int16_t disarmed = sbufReadU16(src)` stores -1 in `motor_disarmed[0]`; project `(int32_t)readU16(...)` stores 65535 in `s_motorDisarmed[0]`. On the next disarmed output pass iNav feeds -1 into the motor write path, while project emits `mixerConstrain(65535, 0, 65535)`; the motor pulse differs and the stored table differs.
- Evidence: iNav `src/main/fc/fc_msp.c:2184`-`2186`, `src/main/flight/mixer.c:66`; project `main/protocol/msp/msp_fc.c:5022`-`5032`, `main/control/mixer.c:480`-`512`, `main/fc_main.c:597`.

### MSP_SET_3D (0x00D9)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 6-byte payload `{0x00,0x64,0x00,0xC8,0x05,0xDC}` (deadband_low=100, deadband_high=200, neutral=1500). With FEATURE_REVERSIBLE_MOTORS enabled and throttle forward, iNav writes `reversibleMotorsConfig` and `writeMotors()` uses `deadband_high` and `neutral` to shape the output, so the emitted motor pulses change on the next output pass or mixer init. Project writes the three fields into `mspLegacyConfig_t`; the feature bit has no consumer (`mixer.c` states there is no reversible-motor feature), so the motor output is unchanged. The stored configuration target and the downstream output differ.
- Evidence: iNav `src/main/fc/fc_msp.c:2303`-`2306`, `src/main/flight/mixer.c:247`, `src/main/flight/mixer.c:430`, `src/main/flight/mixer.c:442`; project `main/protocol/msp/msp_fc.c:4588`-`4593`, `main/fc/legacy_config.h:64`-`72`, `main/control/mixer.c:37`, `main/config/feature_map.h:22`.

### MSP_SET_RC_DEADBAND (0x00DA)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 5-byte payload `{0x32,0x0A,0x14,0x00,0x64}` (deadband=50, yaw_deadband=10, alt_hold_deadband=20, mid_throttle_deadband=100). iNav writes `rcControlsConfig`; with the roll channel at 1490 us, `fc_core.c:390` applies deadband 50 and yields `rcCommand[ROLL] = 0`. Project writes only the legacy blob; `control.c` calls `getAxisRcCommand(..., 0)` with a fixed deadband of 0, so that 1490 us roll yields a nonzero command. Stored configuration and the downstream command differ.
- Evidence: iNav `src/main/fc/fc_msp.c:2312`-`2317`, `src/main/fc/fc_core.c:390`-`392`, `src/main/flight/mixer.c:230`-`231`; project `main/protocol/msp/msp_fc.c:4612`-`4618`, `main/control/control.c:446`-`464`, `main/fc/legacy_config.h:69`-`72`.
