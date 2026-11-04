### MSP2_INAV_SET_LED_STRIP_CONFIG_EX (0x2049)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input payload `03 01 00 00 00 00` (slot 3, position 1, remainder zero). iNav answers ACK, writes the five raw bytes into `ledStripConfigMutable()->ledConfigs[3]`, and `reevaluateLedConfig()` sets `ledCounts.count = 4` inside the handler; its generated settings table has no `ledstrip_length` entry, so a later CLI `get ledstrip_length` prints `### ERROR: Invalid name`. Project answers ACK and writes the same five bytes into `s_configs[3]`, but `ledConfigSet()` also runs `paramSet("ledstrip_length", 4)`, so CLI `get ledstrip_length` prints `ledstrip_length = 4` and MSP2_COMMON_SETTING returns 4. Stored state and later CLI/setting reply bytes differ. Not a target-hardware difference.
- Evidence: iNav `src/main/fc/fc_msp.c:3041`, `src/main/fc/fc_msp.c:3048`, `src/main/io/ledstrip.h:35-40`, `src/main/io/ledstrip.h:136-142`, `src/main/io/ledstrip.c:210-216`, `src/main/fc/cli.c:3719`; project `main/protocol/msp/msp_fc.c:4476-4485`, `main/led/led_config.c:266-283`, `main/led/led_config.c:72-89`, `main/cli/console.c:1228-1235`

### MSP2_INAV_RATE_DYNAMICS (0x2060)
- Verdict: FORM-ONLY
- Counterexample: input 0x2060 with an empty payload after boot. iNav replies six bytes `64 64 0A 0A 00 00` from the PG reset template; project replies six bytes `64 64 0A 0A 00 00` from the parameter defaults loaded into `controlRateProfiles[]`. After an in-range 0x2061 write both read paths return the stored field bytes. No reply byte, stored byte, or timing divergence is exposed: `controlRateDynamicsLoad()` is a raw six-byte `memcpy` with no clamp, so the audit's "sanitized store path" does not apply to this read command.
- If FORM-ONLY: entry (switch arm in `mspFcProcessOutCommand` vs `s_commands[]` row resolved by `findCommand`), source/ownership (PG pointer via `currentControlRateProfile` vs `controlRateProfiles[]` reached through `controlRateProfileActive()`), and call order (six `sbufWriteU8` vs `controlRateDynamicsLoad()` plus `memcpy`) are dispatch/ownership/call-site differences. The fixed-size-versus-`replySize` check is a dispatch guard, not a value transform.
- Evidence: iNav `src/main/fc/fc_msp.c:1718-1730`, `src/main/fc/settings.yaml:1603-1643`; project `main/protocol/msp/msp_fc.c:5270-5271`, `main/protocol/msp/msp_fc.c:4972-4977`, `main/fc/controlrate_profile.c:160-166`, `main/config/param_defaults.c:436-441`

### MSP2_INAV_SET_RATE_DYNAMICS (0x2061)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input payload `00 00 00 00 00 00`. iNav answers ACK and stores all six zeros; a following 0x2060 replies `00 00 00 00 00 00`. Project answers ACK but `clampRange` rewrites the six bytes to `19 19 0A 0A 00 00` (25,25,10,10,0,0); a following 0x2060 replies `19 19 0A 0A 00 00`. Stored profile bytes and the next read reply differ. Not a target-hardware difference.
- Evidence: iNav `src/main/fc/fc_msp.c:3382-3391`; project `main/protocol/msp/msp_fc.c:4983-4990`, `main/fc/controlrate_profile.c:168-196`

### MSP2_INAV_EZ_TUNE (0x2070)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input 0x2070 with an empty payload after boot. iNav replies eleven bytes `00 6E 00 6E 64 64 64 64 64 64 00` (enabled 0, filterHz 110, axisRatio 110, response/damping/stability/aggressiveness/rate/expo 100, snappiness 0). Project replies eleven zero bytes `00 00 00 00 00 00 00 00 00 00 00` because `s_ezTune` is a zero-initialised file-scope array with no loader. Reply bytes differ. Not a target-hardware difference.
- Evidence: iNav `src/main/fc/fc_msp.c:1700-1713`, `src/main/flight/ez_tune.c:41-53`, `src/main/fc/settings.yaml:1753-1812`; project `main/protocol/msp/msp_fc.c:4326-4330`, `main/protocol/msp/msp_fc.c:5366-5367`

### MSP2_INAV_EZ_TUNE_SET (0x2071)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input ten-byte payload `01 6E 00 6E 64 64 64 64 64` (enabled 1, filterHz 110). iNav answers ACK, `ezTuneUpdate()` sets `rxConfig.autoSmooth = 1`, `pidProfile.dterm_lpf_hz = 105`, `dterm_lpf_type = FILTER_PT2`, `gyro_main_lpf_hz = 110`, `smithPredictorDelay`, and the roll/pitch/yaw PID terms, so a following MSP_RX_CONFIG / MSP_PID read reflects the new values. Project answers an error frame (`$M!`, empty payload) because `dataSize != 11`, and no PID, filter, or RC state changes. With an eleven-byte payload project answers ACK but only replaces `s_ezTune`; the PID/filter/RC state remains at its prior values. Not a target-hardware difference.
- Evidence: iNav `src/main/fc/fc_msp.c:3352-3373`, `src/main/flight/ez_tune.c:75-140`; project `main/protocol/msp/msp_fc.c:4332-4343`, `main/protocol/msp/msp_fc.c:5368-5369`, `main/cli/console.c:4147-4158`

### MSP2_INAV_SELECT_MIXER_PROFILE (0x2080)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: input payload `02` with `MAX_MIXER_PROFILE_COUNT = 2` on both sides. iNav: `sbufReadU8Safe` succeeds, `setConfigMixerProfileAndWriteEEPROM(2)` clamps the index to 0, the handler answers ACK (`$M>`), and `beeperConfirmationBeeps(3)` fires; the EEPROM write/read is skipped when the clamped index equals the current one. Project: `payload[0] >= MAX_MIXER_PROFILE_COUNT` returns -1, `mspFcHandle` returns false, and the host receives an error frame (`$M!`, empty payload) with no index change, no storage write, and no beep. A two-byte payload `01 FF` is a second divergence: iNav consumes one byte and answers ACK, project rejects with `dataSize != 1`. Not a target-hardware difference.
- Evidence: iNav `src/main/fc/fc_msp.c:3240-3246`, `src/main/fc/config.c:510-533`, `src/main/msp/msp_serial.c:311`; project `main/protocol/msp/msp_fc.c:1245-1265`, `main/control/mixer.c:93-97`, `main/fc_main.c:456-462`, `main/cli/console.c:4147-4158`
