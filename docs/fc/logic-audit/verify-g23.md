### MSP_FC_RAW_GPS (0x006A) / MSP_RAW_GPS
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: a 3D fix is acquired at lat 480000000 (E7), lon 110000000 (E7), alt 500 m with 9 satellites, then the receiver stops transmitting and the GPS timeout fires. iNav clears only `gpsSol.fixType` to GPS_NO_FIX and leaves `gpsSol.llh.lat/lon/alt` and `gpsSol.numSat` at their last values, so its reply is byte0=0x00, byte1=0x09, bytes[2..5]=0x1C9C3800, bytes[6..9]=0x068F4B80, bytes[10..11]=0x01F4. The project's `gnssGetFix()` age gate sets `fix.valid=false` and `writeRawGps` memsets the frame, so its reply is 18 bytes of 0x00.
- Evidence: iNav `src/main/io/gps.c:583-587` (fixType cleared, llh untouched), `src/main/io/gps_nmea.c:203-218`, `src/main/fc/fc_msp.c:912-921`. Project `main/nav/nmea.c:729-742`, `main/protocol/msp/msp_fc.c:2750-2761`, `main/protocol/msp/msp_fc.c:5206-5207`.

### MSP_FC_COMP_GPS (0x006B) / MSP_COMP_GPS
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: home captured at start-up, aircraft 100 m due east (`northCm=0`, `eastCm=10000`, `valid=true`, `originSet=true`). iNav reply: distance u16=100 (GPS_distanceToHome = homeDistance*0.01, centimetres to metres), direction u16=90 (GPS_directionToHome is in degrees), heartbeat=0x00. Project reply: distance u16=100, direction u16=9000 (bearingDeg*100, centidegrees), heartbeat=0x00; bytes[2..3] read 0x005A from iNav and 0x2328 from the project. A second divergence: when `gpsSol.flags.gpsHeartbeat` is set iNav byte[4]=0x01, while the project keeps byte[4]=0x00 (literal).
- Evidence: iNav `src/main/navigation/navigation.h:37-38`, `src/main/navigation/navigation.c:2885-2886`, `src/main/fc/fc_msp.c:923-927`. Project `main/protocol/msp/msp_fc.c:2772-2801` (bearingCdeg at 2795, reply[4]=0 at 2801), `main/protocol/msp/msp_fc.c:5208-5209`.

### MSP_FC_ATTITUDE (0x006C) / MSP_ATTITUDE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: MSP_ATTITUDE is polled at t=0 with roll=0 deg (project stores `s_lastRollCdeg=0`). The airframe rolls to +20 deg and the IMU keeps reporting until t=900 ms (iNav `attitude.values.roll` becomes 200, the project publishes a snapshot of 200 centideg but the MSP cache stays 0 because no request arrived). The IMU then delivers no sample for 25 ms (beyond `ATTITUDE_SAMPLE_MAX_AGE_MS`=20) and a second MSP_ATTITUDE request arrives at t=925 ms; on the project side `snap.valid` is false, so `writeAttitude` re-emits the t=0 cache. iNav reply roll field = 0x00C8; project reply roll field = 0x0000. The roll/pitch/yaw arithmetic lands on decidegrees and degrees respectively on the iNav and project sides, so the cache fallback is the divergence, not the serialization scale.
- Evidence: iNav `src/main/flight/imu.c:566-572`, `src/main/fc/fc_msp.c:627-631`. Project `main/attitude/attitude.c:281-292`, `main/fc_main.c:206-227`, `main/protocol/msp/msp_fc.c:1004-1027` (cache write at 1011-1014), `main/protocol/msp/msp_fc.c:5210`.

### MSP_FC_ALTITUDE (0x006D) / MSP_ALTITUDE
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: with a barometer compiled in (iNav uses `#if defined(USE_BARO)`, e.g. `target/FLYWOOH743PRO/target.h`) reporting 12345 cm, iNav reply bytes[6..9]=0x00003039; the project reply bytes[6..9]=0x00000000 because `writeAltitude` always writes the constant 0 in the barometric field. Independently of the baro: after a valid fix sets `altMm=50000` (z = -5000 cm) and the NMEA timeout fires, `position.valid` becomes false while `altMm` is retained, so the project reply bytes[0..3]=0x00000000 while iNav reply bytes[0..3]=0xFFFFEC78 (`lrintf` of the retained estimator z).
- Evidence: iNav `src/main/fc/fc_msp.c:634-643`, `src/main/navigation/navigation.c:4811-4815`, `src/main/target/FLYWOOH743PRO/target.h` (USE_BARO). Project `main/protocol/msp/msp_fc.c:2719-2738` (validity gate at 2727), `main/nav/position.c:209-221`, `main/protocol/msp/msp_fc.c:5211-5212`.

### MSP_FC_ANALOG (0x006E) / MSP_ANALOG
- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: battery at 12.6 V (`getBatteryVoltage()`=126), 500 mAh drawn, RSSI 80, current 15.00 A (1500). iNav reply: byte0=0x0C, bytes[1..2]=0x01F4, bytes[3..4]=0x0050, bytes[5..6]=0x05DC. Project reply: seven 0x00 bytes, because no translation unit in the tree defines a strong `mspFcSnapshotAnalog`; the weak default returns false and `writeAnalog` keeps the zeroed struct. If a provider is added later, `rssi` is `uint8_t`, so an RSSI of 300 (0x012C) is stored as 44 and serialized as 0x002C in bytes[3..4], while iNav writes 0x012C.
- Evidence: iNav `src/main/fc/fc_msp.c:669-674`. Project `main/protocol/msp/msp_fc.c:532-536` (weak default), `main/protocol/msp/msp_fc.c:970-981` (writeAnalog), `main/protocol/msp/msp_fc.c:5213`.

### MSP_FC_RC_TUNING (0x006F) / MSP_RC_TUNING
- Verdict: FORM-ONLY
- Counterexample: active profile with `stabilized.rcExpo8`=60, `rates`={30,30,20}, `throttle.dynPID`=40, `rcMid8`=50, `rcExpo8`=55, `pa_breakpoint`=1400, `rcYawExpo8`=15. iNav reply: 64 3C 1E 1E 14 28 32 37 78 05 0F. Project reply: 64 3C 1E 1E 14 28 32 37 78 05 0F. No input separates the two replies.
- If FORM-ONLY: entry (`switch` case vs table row found by linear scan) is dispatch only; source/ownership (iNav dereferences the global `currentControlRateProfile`, the project calls `controlRateProfileActive()` which returns a private copy refreshed by `setControlRateProfile` on every writer) is ownership only; call order (case body vs `findCommand`, `fixedSize` check, `fillFn`) and the loop-vs-indexed byte writes are call-site only.
- Evidence: iNav `src/main/fc/fc_msp.c:693-704`. Project `main/protocol/msp/msp_fc.c:4741-4756`, `main/protocol/msp/msp_fc.c:5345-5346`, `main/fc/controlrate_profile.c:36-42`.
