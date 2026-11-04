### 0x1007 — MSP2_COMMON_SETTING_INFO

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request payload `72 6F 6C 6C 5F 72 61 74 65 00` (`"roll_rate\0"`). iNav resolves it to the PG_CONTROL_RATE_PROFILES setting and writes section byte `0x10` (CONTROL_RATE_VALUE) plus `getConfigProfile()` / `MAX_PROFILE_COUNT` in the two profile bytes. Project resolves it to param row `roll_rate` (PARAM_DEF_I32, min 4, max 180, assigned group 12) and writes section byte `0x00` (MSP_SETTING_SECTION_MASTER) plus `0x00 0x00`. The reply bytes at the section offset and the two bytes after the absolute index differ; the absolute index also differs because iNav reports `settingGetIndex()` and project reports the param-table index.
- If FORM-ONLY: n/a (verdict is BEHAVIOUR-DIFFERENT)
- Evidence: iNav `src/main/fc/fc_msp.c:3604` writes `SETTING_SECTION(setting)`; `src/main/fc/fc_msp.c:3630-3632` writes profile/count for CONTROL_RATE_VALUE; `src/main/fc/settings.yaml:1496` and `:1547` put `roll_rate` under `value_type: CONTROL_RATE_VALUE`. Project `main/protocol/msp/msp_fc.c:1782` writes `MSP_SETTING_SECTION_MASTER`; `main/protocol/msp/msp_fc.c:1790-1791` writes two zero profile bytes; `main/config/param_defaults.c:427` defines `roll_rate`.

### 0x1008 — MSP2_COMMON_PG_LIST

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request payload empty. iNav sets `first=PG_ID_FIRST=1`, `last=PG_ID_LAST=1042` and emits a 6-byte triple only for ids in that window that have settings, so no triple has an id above 1042. Project leaves `filtered=false` and walks every registry entry with a contiguous parameter run, emitting triples for invented ids including `2001,2002,2003,2004,2011,2012,2013,2014,2015,2016,2017,2018,2019,2020`, each above 1042. The project reply therefore contains `(2001,start,end)`-style triples that the iNav reply cannot contain, and its total length differs.
- If FORM-ONLY: n/a (verdict is BEHAVIOUR-DIFFERENT)
- Evidence: iNav `src/main/fc/fc_msp.c:3672` sets `first = PG_ID_FIRST`; `src/main/fc/fc_msp.c:3677` loops `settingsGetParameterGroupIndexes`; `src/main/config/parameter_group_ids.h:152-153` sets the window to 1..1042. Project `main/protocol/msp/msp_fc.c:1884` computes `filtered`; `main/protocol/msp/msp_fc.c:1892` and `:1908` walk `pgRegistryCount()`; `main/config/pg_registry.c:112` onward declares ids through 2020.

### 0x1009 — MSP2_COMMON_SERIAL_CONFIG

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request payload empty. iNav iterates `i < SERIAL_PORT_COUNT`, skips each port whose `serialIsPortAvailable(identifier)` is false, and writes the stored identifier byte per surviving port. Project always writes exactly `PORT_CONFIG_RUNTIME_PORT_COUNT` = 3 records (27 bytes) with `entry[0]` forced to `0,1,2`, and the third record reads internal `UART_PORT_LP`. On an iNav build with 7 ports of which 4 are available the iNav reply is 36 bytes with table identifiers (for example USB_VCP / USART1..), while the project reply is 27 bytes with identifiers 0,1,2. The difference is partly the compared target hardware (iNav FC port table versus the C6 bridge's three runtime ports), but the unconditional three-record renumbering and the absent availability test are logic differences as well.
- If FORM-ONLY: n/a (verdict is BEHAVIOUR-DIFFERENT)
- Evidence: iNav `src/main/fc/fc_msp.c:1094` case, `:1096` availability skip, `:1099` writes stored identifier. Project `main/protocol/msp/msp_fc.c:1943` handler, `:1957` internal-port remap, `:1962` writes `entry[0] = i`.

### 0x100A — MSP2_COMMON_SET_SERIAL_CONFIG

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: one 9-byte record `00 00 00 00 00 FF FF FF FF` (identifier 0, functionMask 0, all four baud bytes `0xFF`). iNav resolves the row through `serialFindPortConfiguration(0)`, applies `constrain(0xFF, BAUD_MIN=0, BAUD_MAX=14)`, stores baud index 14 in all four slots, and replies ACK with an empty `>` payload. Project sees `entry[5+b]=255 >= serialBaudCount()=17`, returns `-1`, and the dispatcher emits an empty `!` error packet without touching `serialConfig`. Stored state differs (baud slots 14,14,14,14 versus unchanged) and the reply direction byte differs (`>` versus `!`). With two records where the second identifier is unknown, iNav keeps the first record applied and then errors, while project commits nothing.
- If FORM-ONLY: n/a (verdict is BEHAVIOUR-DIFFERENT)
- Evidence: iNav `src/main/fc/fc_msp.c:2977` case, `:2997-3000` `constrain(..., BAUD_MIN, BAUD_MAX)`; `src/main/io/serial.h:85-86` fixes `BAUD_MIN`/`BAUD_MAX`. Project `main/protocol/msp/msp_fc.c:1969` handler, `:1999` rejects `>= serialBaudCount()`, `:2008` applies the whole candidate; `main/config/port_config.c:30-37` defines the 17-entry baud table.

### 0x100B — MSP2_COMMON_SET_RADAR_POS

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 19-byte payload `00 01 2A000000 2B000000 2C000000 0100 0200 03` (radar index 0, state 1, lat 42, lon 43, alt 44, heading 1, speed 2, lq 3). iNav clamps the index with `MIN(..., RADAR_MAX_POIS-1)` and stores `radar_pois[0] = {state=1, gps.lat=42, gps.lon=43, gps.alt=44, heading=1, speed=2, lq=3}`; the reply payload is empty. Project's `handleSetRadarPos` reads only `request->dataSize` and returns 0 without accessing the payload, so no radar state is stored; the reply payload is empty on each side, but stored state differs and any later consumer of `radar_pois` observes iNav's values versus project's untouched values.
- If FORM-ONLY: n/a (verdict is BEHAVIOUR-DIFFERENT)
- Evidence: iNav `src/main/fc/fc_msp.c:2847` case, `:2849-2856` index clamp and field writes. Project `main/protocol/msp/msp_fc.c:3942` handler, `:3947` returns `request->dataSize == 19 ? 0 : -1` without reading `request->payload`.
