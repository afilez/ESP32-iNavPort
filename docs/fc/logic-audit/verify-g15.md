## Counterexample verification for docs/fc/logic-audit/g15.md

### 0x0026 MSP_FC_BOARD_ALIGNMENT / MSP_BOARD_ALIGNMENT
- Verdict: FORM-ONLY
- Counterexample: the frame is a zero-payload read, so no input can steer it. With align_board_roll = -1800 (the project's stored floor and iNav's own setting floor) iNav emits `F8 F8` and the project emits `F8 F8`; the only way the six bytes diverge is state written earlier through MSP_SET_BOARD_ALIGNMENT, which is block 0x0027.
- If FORM-ONLY: dispatch (switch case in `mspFcProcessOutCommand` vs `s_commands[]` row lookup + `fillFn`), accessor (`boardAlignment()` vs three `paramGet` calls), ownership (`PG_BOARD_ALIGNMENT` vs the parameter store), call order (reply->cmd earlier vs `findCommand` earlier), and timing (inside `mspFcProcessOutCommand` vs inside `mspFcHandle`) only. The byte-building itself does the identical int16 -> u16 narrowing on both sides, and every value reachable through the project's writer lies inside [-1800, 3600], i.e. the range iNav's own loader enforces.
- Evidence: iNav `tools/reference/inav/src/main/fc/fc_msp.c:1017-1019`, field declared `int16_t rollDeciDegrees` at `tools/reference/inav/src/main/sensors/boardalignment.h:24`, range `-1800..3600` at `tools/reference/inav/src/main/fc/settings.yaml:1104-1112`; project `main/protocol/msp/msp_fc.c:2352-2364`, range `-1800..3600` at `main/config/param_defaults.c:383-385`.

### 0x0027 MSP_FC_SET_BOARD_ALIGNMENT / MSP_SET_BOARD_ALIGNMENT
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: send MSP_SET_BOARD_ALIGNMENT (0x0027) with the six-byte payload `A0 8C 00 00 00 00` (roll = -30000 deci-degrees). iNav assigns -30000 straight into the `int16_t` field, so the following MSP_BOARD_ALIGNMENT reply carries `A0 8C` for roll. The project routes the value through `paramSet("align_board_roll", ...)`, which clamps to the table minimum -1800, so the following MSP_BOARD_ALIGNMENT reply carries `F8 F8`.
- Evidence: iNav unmetered assignment after the length check at `tools/reference/inav/src/main/fc/fc_msp.c:2870-2874`; project length check + three `paramSet` calls at `main/protocol/msp/msp_fc.c:3169-3187`, clamping in `clampForEntry` at `main/config/param.c:367-376` reached from `storeParam` at `main/config/param.c:619`, limits at `main/config/param_defaults.c:383`.

### 0x0028 MSP_FC_CURRENT_METER_CONFIG / MSP_CURRENT_METER_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: with the active profile's `capacity.value` holding 100000 (reachable on both firmwares: project via MSP2_INAV_SET_BATTERY_CONFIG `readU32`, iNav via `set battery_capacity = 100000`, whose declared maximum is 4294967295), an MSP_CURRENT_METER_CONFIG request makes iNav emit capacity bytes `FF FF` because `constrain(100000, 0, 0xFFFF)` yields 65535, while the project emits `7F FF` because `putI16` clamps 100000 to INT16_MAX (32767). The three preceding fields carry identical bytes.
- Evidence: iNav `tools/reference/inav/src/main/fc/fc_msp.c:1040`; project writer `main/protocol/msp/msp_fc.c:2495-2502`, clamp in `putI16` at `main/protocol/msp/msp_fc.c:667-675`, 32-bit field at `main/sensors/battery.h:71`, `battery_capacity` limits at `main/config/param_defaults.c:213`, iNav limit at `tools/reference/inav/src/main/fc/settings.yaml:1235-1240`.

### 0x0029 MSP_FC_SET_CURRENT_METER_CONFIG / MSP_SET_CURRENT_METER_CONFIG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: send MSP_SET_CURRENT_METER_CONFIG (0x0029) with the seven-byte payload `00 00 00 00 00 FF FF`. iNav takes `sbufReadU16` = 65535 and stores 65535 in the 32-bit `capacity.value`, so a later MSP2_INAV_BATTERY_CONFIG reply carries `FF FF 00 00` in the capacity slot. The project sign-extends `readI16` = -1 through `(uint32_t)(int32_t)`, stores 0xFFFFFFFF, and the following MSP2_INAV_BATTERY_CONFIG reply carries `FF FF FF FF`. The MSP_CURRENT_METER_CONFIG reply hides this because `putI16(-1)` emits `FF FF` on the project side and iNav's `constrain` emits `FF FF` as well.
- Evidence: iNav `tools/reference/inav/src/main/fc/fc_msp.c:2896-2902` and the 32-bit read-back at `tools/reference/inav/src/main/fc/fc_msp.c:905`; project `main/protocol/msp/msp_fc.c:3125-3140`, 32-bit read-back at `main/protocol/msp/msp_fc.c:2210` via `putBatteryCapacity` at `main/protocol/msp/msp_fc.c:2205-2212`.

### 0x002A MSP_FC_MIXER / MSP_MIXER
- Verdict: FORM-ONLY
- Counterexample: zero-payload read, no input exists. iNav emits the single byte `03`; the project emits the single byte `03` (`reply[0] = 3`). No stored state, no timing, no error condition is touched on either side.
- If FORM-ONLY: dispatch (switch case vs `s_commands[]` row with fixedSize 1), ownership of the literal (constant in `fc_msp.c` vs constant in `writeMixer`), and call site (byte written inside `mspFcProcessOutCommand` vs inside `writeMixer` after the fixedSize check) only.
- Evidence: iNav `tools/reference/inav/src/main/fc/fc_msp.c:1043-1045`; project `main/protocol/msp/msp_fc.c:1060-1063` and table row `main/protocol/msp/msp_fc.c:5167`.

### 0x002B MSP_FC_SET_MIXER / MSP_SET_MIXER
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: run `set nav_fw_useFwNavYawControl = ON` at the iNav CLI (writes the navConfig PG field through the pointer with no state refresh), then send MSP_SET_MIXER with the one-byte payload `00`. iNav discards the byte and runs `mixerUpdateStateFlags()`, which re-derives STATE flags from `currentMixerConfig` and `navConfig()->fw.useFwNavYawControl`, enabling FW_HEADING_USE_YAW; that flag is read by `navigation_fixedwing.c:499` and changes fixed-wing heading behaviour. The project's handler only checks the length, returns 0, and leaves every state variable untouched, so the flag-driven behaviour stays as it was before the frame. Both sides answer with an ACK, so the divergence is stored state rather than reply bytes; it does not appear when the flags were already current, because the iNav call then recomputes the values already in place.
- Evidence: iNav `tools/reference/inav/src/main/fc/fc_msp.c:2906-2911`, flag derivation `tools/reference/inav/src/main/flight/mixer.c:160-215`, flag consumer `tools/reference/inav/src/main/navigation/navigation_fixedwing.c:499`, unrefreshed config write `tools/reference/inav/src/main/fc/cli.c:623-650`; project `main/protocol/msp/msp_fc.c:1534-1539` and table row `main/protocol/msp/msp_fc.c:5168`.
