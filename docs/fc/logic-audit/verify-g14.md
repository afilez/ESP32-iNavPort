### 0x0017 MSP_FC_FW_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_FW_CONFIG, empty payload. iNav replies with a 12-byte payload carrying the live nav values, leading with `78 05` (1400 cruise_throttle), `B0 04` (1200 min_throttle), `A4 06` (1700 max_throttle), then the angle and loiter fields. Project replies with 12 bytes of `00`.
- Evidence: iNav `src/main/fc/fc_msp.c:1378-1386` writes `currentBatteryProfile->nav.fw.*` and `navConfig()->fw.*`; project `main/protocol/msp/msp_fc.c:3883-3886` `writeFwConfig` does `memset(reply, 0, 12)` and `main/protocol/msp/msp_fc.c:5415` registers that row with fixed size 12.

### 0x0018 MSP_FC_SET_FW_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_SET_FW_CONFIG, dataSize 12, payload `DC 05 4C 04 08 07 28 19 0A 0F 70 17`. iNav stores cruise_throttle=1500, min_throttle=1100, max_throttle=1800, max_bank_angle=40, max_climb_angle=25, max_dive_angle=10, pitch_to_throttle=15, loiter_radius=6000 into `currentBatteryProfileMutable`/`navConfigMutable`. Project acknowledges with a zero-length payload and stores none of the eight fields, so its stored nav state has no such values.
- Evidence: iNav `src/main/fc/fc_msp.c:2511-2522`; project `main/protocol/msp/msp_fc.c:3916-3921` (`handleSetFwConfig` only checks `dataSize == 12`) and `main/protocol/msp/msp_fc.c:5423-5424`.

### 0x0022 MSP_FC_MODE_RANGES
- Verdict: FORM-ONLY
- Counterexample: no input reaches a divergent reply; the read-failure substitution cannot execute and every modeId the project can store maps to a published permanent id.
- If FORM-ONLY: switch case versus dynamic-size table row is dispatch; direct PG array versus `rcModesGetCondition` accessor is ownership; inline serialization versus sizeFn-then-fillFn is call-site/order. The permanent-id tables publish `0,1,2,3,10,11,12,27,28,29,38` for the 11 boxes; a stored `BOXID_NONE` (255) emits `0`, which is the byte iNav emits for a zeroed slot. `rcModesGetCondition` fails only for index >= 40 or a NULL output, so the `{BOXID_NONE,0,0,0}` branch stays dead under the `i < 40` loop.
- Evidence: iNav `src/main/fc/fc_msp.c:746-756`, `src/main/fc/fc_msp_box.c:53-102`; project `main/protocol/msp/msp_fc.c:1359-1380`, `main/fc/rc_modes.c:169-186,303-310`, `main/fc/rc_modes.h:42,88`.

### 0x0023 MSP_FC_SET_MODE_RANGE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_SET_MODE_RANGE, dataSize 5, payload `00 00 C8 0A 14` (slot 0, permanent id 0, auxChannelIndex 200, startStep 10, endStep 20). iNav accepts and acknowledges: slot 0 < 40, `findBoxByPermanentId(0)` returns the ARM box, and the four fields are stored. Project returns -1 from `applyModeRange` because `payload[2]=200 >= 16-4`, so `mspFcHandle` returns false, no acknowledgement is produced, and the slot is left unwritten.
- Evidence: iNav `src/main/fc/fc_msp.c:1903-1918`; project `main/protocol/msp/msp_fc.c:1390-1418` and `main/protocol/msp/msp_fc.c:1493-1499`.

### 0x0024 MSP_FC_FEATURE
- Verdict: FORM-ONLY
- Counterexample: MSP_FEATURE, empty payload. A preceding MSP_SET_FEATURE leaves both stores holding the requested mask, and the four reply bytes come from `featureMask()` on the reference and from `featureMask()` on the project. A fresh-boot reply can differ from the two sides' target feature defaults, and that seed is target configuration rather than the listed dispatch/ownership difference.
- If FORM-ONLY: switch case versus fixed-size table row is dispatch; `featureConfig` PG versus `feature_mask` parameter store is ownership; inline `sbufWriteU32` versus size-then-fillFn is call-site/order. The `replySize < 4` refusal is not client-reachable because `replySize` is the transport reply buffer.
- Evidence: iNav `src/main/fc/fc_msp.c:1012-1014`, `src/main/config/feature.c:58-61`; project `main/protocol/msp/msp_fc.c:1078-1082`, `main/config/feature_map.c:74-79`.

### 0x0025 MSP_FC_SET_FEATURE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: sequence MSP_SET_FEATURE with dataSize 4 and payload `00 00 00 00`, then MSP_SET_FEATURE with payload `00 00 01 00` (FEATURE_LED_STRIP). On the second command iNav sets `enabledFeatures=0x00010000`, recomputes `activeRssiSource` in `rxUpdateRSSISource()`, and leaves the LEDSTRIP gate reading the boot-time latch (`feature(FEATURE_LED_STRIP)`); on a target whose `DEFAULT_FEATURES` omits FEATURE_LED_STRIP (e.g. `MATEKF405TE`) the strip stays idle for the running session. Project writes `feature_mask=0x00010000` and `feature_led_strip=1`, and `ledConfigFeatureEnabled()` reads the parameter live, so the strip runs immediately.
- Evidence: iNav `src/main/fc/fc_msp.c:2861-2866`, `src/main/fc/fc_tasks.c:410`, `src/main/config/feature.c:27-30,41-45`, `src/main/target/MATEKF405TE/target.h:163`; project `main/protocol/msp/msp_fc.c:1091-1099`, `main/config/feature_map.c:82-92`, `main/led/led_config.c:89-91`, `main/led/led_effect.c:1022`.
