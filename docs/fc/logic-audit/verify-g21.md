### 0x005B MSP_SET_ADVANCED_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_ADVANCED_CONFIG with dataSize=9 and payload bytes 4..5 = 0x000A (motorPwmRate=10), then read MSP_ADVANCED_CONFIG. iNav assigns motorConfig()->motorPwmRate = 10 and the read reply carries bytes 4..5 = 0x000A; project paramSet clamps to the table minimum 50, so the read reply carries bytes 4..5 = 0x0032. A second 9-byte frame with payload[3]=200: iNav stores 200 and reads back 0xC8, project clamps to 6 and reads back 0x06.
- Evidence: iNav `src/main/fc/fc_msp.c:2344`, `src/main/fc/fc_msp.c:2349`; project `main/protocol/msp/msp_fc.c:2428`, `main/protocol/msp/msp_fc.c:2431`, `main/config/param_defaults.c:407` (min 50, max 32000), `main/config/param.c:367` (clampForEntry)

### 0x005C MSP_FILTER_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_FILTER_CONFIG with an empty payload on a freshly initialised image. iNav reply bytes 19..20 = 0x0001 because accelerometerConfig()->acc_notch_cutoff defaults to 1; project reply bytes 19..20 = 0x0000 because s_config.accNotchCutoff defaults to 0. A second input makes the notch slots differ too: first send MSP_SET_FILTER_CONFIG (23 bytes) with bytes 5..6 = 100 and 21..22 = 200, then read MSP_FILTER_CONFIG; iNav emits bytes 5..6 = 0x0000 and 21..22 = 0x0000 (constants), project emits 0x0064 and 0x00C8 (persisted struct).
- Evidence: iNav `src/main/fc/fc_msp.c:1274`, `src/main/fc/fc_msp.c:1282`, `src/main/fc/fc_msp.c:1283`, `src/main/fc/fc_msp.c:1285`, `src/main/fc/settings.yaml:458` (acc_notch_cutoff default 1); project `main/protocol/msp/msp_fc.c:4698`, `main/protocol/msp/msp_fc.c:4704`, `main/fc/legacy_config.c:71`, `main/fc/legacy_config.c:75`

### 0x005D MSP_SET_FILTER_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_FILTER_CONFIG with dataSize=22 and payload bytes 1..2 = 0x03E8 (dterm_lpf_hz=1000). iNav passes every length gate through `>= 22`, returns ACK and stores dterm_lpf_hz = 500 (constrain); project rejects the frame because 22 != 23, returns -1 -> error packet and stores nothing. With dataSize=23 and the value 1000 both accept, but a following MSP_FILTER_CONFIG read gives iNav bytes 1..2 = 0x01F4 and project bytes 1..2 = 0x03E8 (no clamp).
- Evidence: iNav `src/main/fc/fc_msp.c:2357`, `src/main/fc/fc_msp.c:2359` (constrain 0..500), `src/main/fc/fc_msp.c:2370` (pidInitFilters), `src/main/fc/fc_msp.c:2388`; project `main/protocol/msp/msp_fc.c:4718`, `main/protocol/msp/msp_fc.c:4721`, `main/fc/legacy_config.c:294`

### 0x005E MSP_PID_ADVANCED
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_PID_ADVANCED with an empty payload on a freshly initialised image. iNav emits literal 0 at bytes 10..11 (retired pidsum limit); project emits the persisted s_config.pidSumLimit default 500, so bytes 10..11 = 0x01F4. A second input: after MSP_SET_PID_ADVANCED with payload[9]=50, iNav still emits byte 9 = 0 (field discarded), project emits byte 9 = 0x32 (stored struct).
- Evidence: iNav `src/main/fc/fc_msp.c:1296`, `src/main/fc/fc_msp.c:1303`; project `main/protocol/msp/msp_fc.c:4665`, `main/protocol/msp/msp_fc.c:4668`, `main/fc/legacy_config.c:59` (pidSumLimit = 500), `main/fc/legacy_config.c:281`

### 0x005F MSP_SET_PID_ADVANCED
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SET_PID_ADVANCED with dataSize=17, payload[9]=50 and payload[13..14]=0x0064, then read MSP_PID_ADVANCED. iNav discards byte 9 and stores axisAccelerationLimitRollPitch = 100*10 = 1000, so the read reply gives byte 9 = 0x00 and bytes 13..14 = 0x0064; project stores byte 9 = 0x32 and axisAccelerationLimitRollPitch = 100, so the read reply gives byte 9 = 0x32 and bytes 13..14 = 0x0064, while its stored config field holds 100 rather than 1000.
- Evidence: iNav `src/main/fc/fc_msp.c:2398`, `src/main/fc/fc_msp.c:2406`, `src/main/fc/fc_msp.c:2414`; project `main/protocol/msp/msp_fc.c:4678`, `main/protocol/msp/msp_fc.c:4687`, `main/protocol/msp/msp_fc.c:4690`, `main/protocol/msp/msp_fc.c:4691`

### 0x0060 MSP_SENSOR_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: Send MSP_SENSOR_CONFIG with an empty payload on a freshly initialised image. iNav reply byte 3 = 0x00 because pitotmeterConfig()->pitot_hardware defaults to NONE (and the slot is also 0 when USE_PITOT is absent); project reply byte 3 = 0x06 because the parameter table stores pitot_hardware default 6 (SENSOR_PITOT_MSP). Bytes 0..2 and 4..5 agree at 0x01/0x01/0x01/0x00/0x00.
- Evidence: iNav `src/main/fc/fc_msp.c:1322`, `src/main/fc/fc_msp.c:1325`, `src/main/fc/settings.yaml:658` (pitot_hardware default NONE), `src/main/sensors/pitotmeter.c:72`; project `main/protocol/msp/msp_fc.c:2513`, `main/protocol/msp/msp_fc.c:2516`, `main/config/param_defaults.c:233`, `main/sensors/sensor_bus.h:46`
