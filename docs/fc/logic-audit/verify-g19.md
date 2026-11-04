### 0x004A MSP_FC_SET_LOOP_TIME (MSP_SET_LOOP_TIME)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: One MSP v1 SET_LOOP_TIME frame carrying a 2-byte payload `0xFF 0xFF` (65535). iNav's `sbufReadU16Safe` succeeds and assigns 65535 to `gyroConfigMutable()->looptime`; a later MSP_LOOP_TIME request returns payload `0xFF 0xFF`. The project's `handleSetLoopTime` accepts the 2-byte size and `paramSet("looptime", 65535)` clamps at the row bound 9000, so the later read returns `0x23 0x28` (9000). Stored state and reply bytes diverge. A second divergence: a 4-byte payload is accepted by `sbufReadU16Safe` (first two bytes read) and rejected by the project's `dataSize != 2` check.
- Evidence: iNav `src/main/fc/fc_msp.c:1880-1882` and `src/main/fc/fc_msp.c:689-691`; project `main/protocol/msp/msp_fc.c:3464-3467`, `main/protocol/msp/msp_fc.c:3453-3454`; bound `main/config/param_defaults.c:447`; clamp `main/config/param.c:619`.

### 0x004B MSP_FC_FAILSAFE_CONFIG (MSP_FAILSAFE_CONFIG)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_FAILSAFE_CONFIG request with no payload from a fresh default state. iNav serializes `failsafeConfig()->failsafe_delay`, whose generated default is 5, so data byte 0 is `0x05`; `failsafe_recovery_delay` has default 5 and sits at data byte 8 as `0x05`. The project's `writeFailsafeConfig` reads the `failsafe_delay` and `failsafe_recovery_delay` parameter rows whose embed defaults are 1, so bytes 0 and 8 are `0x01`. Both replies are 20 bytes and differ at offsets 0 and 8.
- Evidence: iNav `src/main/fc/fc_msp.c:1070-1071` and `src/main/fc/fc_msp.c:1077`; iNav defaults `src/main/fc/settings.yaml:1011-1015` and `src/main/fc/settings.yaml:1016-1020`; project `main/protocol/msp/msp_fc.c:2936-2952`; project defaults `main/config/param_defaults.c:168-169`.

### 0x004C MSP_FC_SET_FAILSAFE_CONFIG (MSP_SET_FAILSAFE_CONFIG)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: A 20-byte MSP_SET_FAILSAFE_CONFIG payload with byte 0 (`failsafe_delay`) = 201 and every other byte inside the project's ranges. iNav checks only `dataSize == 20`, assigns 201 to `failsafeConfigMutable()->failsafe_delay`, and returns ACK; a later MSP_FAILSAFE_CONFIG request reports byte 0 = `0xC9`. The project's `failsafeConfigValid` rejects 201 (allowed 0..200) before the first write, so `handleFailsafeConfigSet` returns -1 and `mspFcHandle` returns false (error reply); the stored parameter is left untouched. Reply status (ACK versus error) and stored state both diverge.
- Evidence: iNav `src/main/fc/fc_msp.c:2939-2944`; project `main/protocol/msp/msp_fc.c:2967`, `main/protocol/msp/msp_fc.c:2989-2991`, `main/protocol/msp/msp_fc.c:5498-5503`.

### 0x004F MSP_FC_SDCARD_SUMMARY (MSP_SDCARD_SUMMARY)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_SDCARD_SUMMARY request with no payload against an iNav build with `USE_SDCARD` compiled and no card inserted. iNav writes 11 bytes: byte 0 = `MSP_SDCARD_FLAG_SUPPORTTED` (`0x01`), byte 1 = `MSP_SDCARD_STATE_NOT_PRESENT` (`0x00`), bytes 2..10 zero. The project's `writeSdCardSummary` returns 11 bytes with every byte `0x00`, so byte 0 diverges (`0x01` versus `0x00`). The divergence is conditional on the `USE_SDCARD` build, i.e. it is the compared target hardware difference (flight controller with SD support versus the C6 bridge without one); without `USE_SDCARD` iNav reaches the zero-fill branch and the 11 reply bytes match the project.
- Evidence: iNav `src/main/fc/fc_msp.c:265-309`, `src/main/fc/fc_msp.c:1189-1190`, `src/main/fc/fc_msp.c:161-169`; project `main/protocol/msp/msp_fc.c:3645-3648`, `main/protocol/msp/msp_fc.c:5390`.

### 0x0050 MSP_FC_BLACKBOX_CONFIG (MSP_BLACKBOX_CONFIG)
- Verdict: FORM-ONLY
- Counterexample: MSP_BLACKBOX_CONFIG request with no payload. iNav writes four `0x00` bytes (`fc_msp.c:1168-1171`); the project's `writeBlackboxConfig` writes four `0x00` bytes (`msp_fc.c:3650-3653`). The 4-byte reply payload and its length coincide; no stored state is touched and no timing difference is exposed.
- If FORM-ONLY: the differences are dispatch into the out-command `case` body versus a table row with `fillFn`, writer ownership (`fc_msp.c` versus `msp_fc.c`), and the fixed-size check performed in `mspFcHandle` before the fill call. None of these alter the four reply bytes.
- Evidence: iNav `src/main/fc/fc_msp.c:1167-1172`; project `main/protocol/msp/msp_fc.c:3650-3653`, `main/protocol/msp/msp_fc.c:5392-5393`, `main/protocol/msp/msp_fc.c:5512-5516`.

### 0x0054 MSP_FC_OSD_CONFIG (MSP_OSD_CONFIG)
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_OSD_CONFIG request with no payload while the project's OSD module is linked. iNav's `osd_units` default is METRIC, whose enum value is 1, so byte 2 of its 332-byte reply is `0x01`. The project's `writeOsdConfig` writes `0x00` at byte 2 regardless of the stored `osdConfig.units` (the source comment labels 0 as METRIC, but the emitted byte is 0). Likewise, after MSP2_INAV_OSD_SET_PREFERENCES sets `video_system` = NTSC (2), iNav byte 1 is `0x02` while the project keeps byte 1 at `0x00`; the five alarm words are live in iNav and zero in the project. Reply length 332 on both when `osdLayouts` is non-NULL.
- Evidence: iNav `src/main/fc/fc_msp.c:1212-1226`; iNav `src/main/fc/settings.yaml:3433-3435`; iNav `src/main/io/osd.h:299-300`; project `main/protocol/msp/msp_fc.c:3666-3687`, `main/protocol/msp/msp_fc.c:3785-3804`, `main/protocol/msp/msp_fc.c:5396-5397`.
