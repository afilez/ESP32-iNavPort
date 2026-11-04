# verify-g26 — counterexample verification

### 0x0097 MSP_SENSOR_STATUS

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 0x0097 request with no payload, `rangefinder_hardware=AUTO`, no rangefinder on the bus: iNav returns byte 6 = 2 (`HW_SENSOR_UNAVAILABLE`) and byte 8 = 0, 9 bytes total; project returns byte 6 = 0 (literal) and byte 8 = 0. Second input: `feature GPS` enabled with `gpsStats.timeouts > 4` and no fix: iNav returns byte 5 = 2; project's `gpsStatusCode()` can only return 0 or 1. The compared target hardware accounts for part of the gap (project has no rangefinder/opflow driver), but the project has no code path producing 2 or 3 at all, so wiring a matching part would not change the reply.
- Evidence: iNav `src/main/fc/fc_msp.c:415-424` (`case MSP_SENSOR_STATUS`, nine `sbufWriteU8` incl. `getHwRangefinderStatus()`); iNav `src/main/sensors/diagnostics.c:130-151` (rangefinder returns 2 when selected but absent); iNav `src/main/sensors/diagnostics.c:178-199` (GPS returns 2 after timeouts); project `main/protocol/msp/msp_fc.c:831` `reply[6] = 0;`, `main/protocol/msp/msp_fc.c:833` `reply[8] = 0;`; project `main/protocol/msp/msp_fc.c:798-807` (`gpsStatusCode` returns 0/1 only); project `main/fc_main.c:381-396` (`mspFcSnapshotSensorHealth` builds codes from probe status)

### 0x00A0 MSP_UID

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 0x00A0 request with no payload: iNav returns 12 bytes holding the three MCU UID words (e.g. `0x12345678 0x9ABCDEF0 0x0F1E2D3C` read from `UID_BASE`); project, with the production link set (no non-test override of the weak hook), returns 12 bytes of `0x00`. This is not merely the compared target hardware: the project reads no UID register at all — the weak hook returns false and `uid[3]` stays zero-initialised, so the reply is constant on every MCU.
- Evidence: iNav `src/main/fc/fc_msp.c:1006-1010` (`case MSP_UID`, three `sbufWriteU32`), iNav `src/main/platform.h:46` (`#define U_ID_0 (*(uint32_t*)UID_BASE)`); project `main/protocol/msp/msp_fc.c:538-542` (weak `mspFcSnapshotUid` returns false), `main/protocol/msp/msp_fc.c:1030-1038` (`uid[3] = {0, 0, 0}` then `putU32`), `main/protocol/msp/msp_fc.c:5223` (table row)

### 0x00A6 MSP_GPSSTATISTICS

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: after the GPS driver has decoded 100 messages, a 0x00A6 request: iNav returns `lastMessageDt`, `errors`, `timeouts`, `packetCount = 100`, `gpsSol.hdop`, `eph`, `epv` (20 bytes carrying live counters); project returns 20 bytes of `0x00` and the payload never changes with received GPS traffic. The project has no GPS receiver driver, but this gap is not only the compared target hardware: even with GPS frames arriving on a UART, `writeGpsStatistics` unconditionally memsets the region.
- Evidence: iNav `src/main/fc/fc_msp.c:950-958` (`case MSP_GPSSTATISTICS`, `gpsStats.*` and `gpsSol.*` writes), iNav `src/main/fc/fc_msp.c:911` (`#ifdef USE_GPS`); project `main/protocol/msp/msp_fc.c:5306-5307` (table row compiled unconditionally), `main/protocol/msp/msp_fc.c:5007-5010` (`memset(reply, 0, MSP_FC_GPS_STATISTICS_SIZE)`)

### 0x00BA MSP_SET_TX_INFO

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 0x00BA request with a 1-byte payload `0xC8` (200) and `rxConfig()->rssi_source = RSSI_SOURCE_MSP`: iNav reads byte 0, sets `rssi = 800`, stamps `lastMspRssiUpdateUs = micros()`, and sets `activeRssiSource = RSSI_SOURCE_MSP` (stored state readable through the RSSI/status replies); project reads no payload byte and writes no state, so the RSSI source, value and timestamp stay at their previous values. Second input: 0x00BA with a zero-length payload: iNav still ACKs (the failed `sbufReadU8Safe` is not an error); project returns −1 and `handleMsp` emits an error frame with `!`.
- Evidence: iNav `src/main/fc/fc_msp.c:3095-3103` (`case MSP_SET_TX_INFO`, `sbufReadU8Safe` + `setRSSIFromMSP`), iNav `src/main/rx/rx.c:845-855` (`rssi = ((uint16_t)newMspRssi) << 2;`, timestamp, source selection); project `main/protocol/msp/msp_fc.c:4000-4005` (`return request->dataSize >= 1 ? 0 : -1;`), `main/protocol/msp/msp_fc.c:5437` (table row), `main/cli/console.c:4147-4159` (error frame on false)

### 0x00BB MSP_TX_INFO

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 0x00BB request with no payload, `rxConfig()->rssi_source = RSSI_SOURCE_MSP` and the RTC date/time already set: iNav returns 2 bytes `{2, 1}` (`getRSSISource()` and the `rtcGetDateTime()` flag); project returns `{0, 0}` regardless of configuration. The RTC byte is tied to the compared target hardware (project has no RTC), but byte 0 is configuration-derived and the project has no RSSI-source state to report, so the reply stays 0.
- Evidence: iNav `src/main/fc/fc_msp.c:1455-1464` (`case MSP_TX_INFO`, `sbufWriteU8(dst, getRSSISource())`, `rtcGetDateTime`); project `main/protocol/msp/msp_fc.c:3994-3998` (`reply[0] = 0;`, `reply[1] = 0;`), `main/protocol/msp/msp_fc.c:5436` (table row)

### 0x00C8 MSP_SET_RAW_RC

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 0x00C8 request with a 34-byte payload (17 channels): iNav accepts it (`channelCount = 17`, not greater than `MAX_SUPPORTED_RC_CHANNEL_COUNT` 34), stores 17 channel words, zero-fills indices 17..33, sets `rxMspFrameDone`, and ACKs; project computes `count = 17`, rejects it because `HIL_RC_CHANNELS` is 16, and `handleMsp` replies with an error frame (`!`, empty payload). Second input: zero-length payload — iNav ACKs and zero-fills all 34 slots, project returns −1 and sends the error frame. Third input: an 8-channel frame followed by a 2-channel frame — iNav zeroes slots 3..33 for the next RX poll, while project's `s_rc[2..15]` keep the earlier values and only slots 0..1 are refreshed (visible through `hilGetRc`/`publishAppChannels` when HIL is active).
- Evidence: iNav `src/main/fc/fc_msp.c:1864-1878` (`case MSP_SET_RAW_RC`, `channelCount > MAX_SUPPORTED_RC_CHANNEL_COUNT` guard, `rxMspFrameReceive`); iNav `src/main/rx/rx.h:91` (`#define MAX_SUPPORTED_RC_CHANNEL_COUNT 34`); iNav `src/main/rx/msp.c:39-54` (`mspFrame[i] = 0;` for i >= channelCount, `rxMspFrameDone = true`); project `main/protocol/msp/msp_fc.c:4084-4101` (`count > HIL_RC_CHANNELS` rejection, `readLeU16`, `hilInjectRc`), `main/protocol/msp/msp_fc.c:5199` (table row); project `main/fc/hil.h:29` (`#define HIL_RC_CHANNELS 16`); project `main/fc/hil.c:123-132` (`memcpy(s_rc, us, count * sizeof(uint16_t))`, no clear of higher slots); project `main/rx/rx.c:537-539` (`hilGetRc` → `publishAppChannels`)
