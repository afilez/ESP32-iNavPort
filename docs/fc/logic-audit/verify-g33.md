# Counterexample verification of g33.md

Baseline: iNav 8.0.0 (`/home/felix/Downloads/inav`) vs project
(`/home/felix/Downloads/sensor_converter`). Observable = reply bytes, stored
state, timing, error frame.

### 0x2000 MSP2_INAV_STATUS

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: empty-payload request 0x2000, after the iNav scheduler has run
  (averageSystemLoadPercent = 23), control profile 1, battery profile 2, mixer
  profile 1, no boxes active. iNav payload: `[6..7]=0x0017`, `[8]=0x21`,
  `[13..20]=00 00 00 00 00 00 00 00`, `[21]=0x01`. Project payload for the
  matching stored state (single control/battery profile, `mixer_profile 1`
  accepted by the CLI and stored in `systemConfig.current_mixer_profile_index`):
  `[6..7]=0x0000`, `[8]=0x00`, `[13..16]` = box mask (0 here), `[17..20]=00 00 00
  00`, `[21]=0x00`. The reply is 22 bytes on both sides, so the divergence is in
  payload values, not in frame length. A second concrete case: with an aux range
  enabling FPV angle mix on iNav, `packBoxModeFlags()` sets bit 39, i.e. byte
  `[17]` bit 7 = 0x80; the project's 32-bit box mask cannot reach that bit and
  `[17..20]` stay zero. The i2c-counter byte `[2..3]` also diverges only on an
  iNav target that compiles USE_I2C and has logged I2C errors; the project has
  no I2C bus, so that sub-difference is bound to the compared target hardware.
- Evidence: iNav `src/main/fc/fc_msp.c:472` `sbufWriteU16(dst, averageSystemLoadPercent);`,
  `src/main/fc/fc_msp.c:473` `sbufWriteU8(dst, (getConfigBatteryProfile() << 4) | getConfigProfile());`,
  `src/main/fc/fc_msp.c:475` `sbufWriteData(dst, &mspBoxModeFlags, sizeof(mspBoxModeFlags));`,
  `src/main/fc/fc_msp.c:476` `sbufWriteU8(dst, getConfigMixerProfile());`,
  `src/main/fc/rc_modes.h:92` + `src/main/common/bitarray.h:28,31`
  (`uint32_t bits[(60+31)/32]` = 8 bytes). Project
  `main/protocol/msp/msp_fc.c:895` `putU16(&reply[6], 0);`,
  `main/protocol/msp/msp_fc.c:896` `reply[8] = 0;`,
  `main/protocol/msp/msp_fc.c:898` `putU32(&reply[13], mspFcSnapshotActiveBoxes());`,
  `main/protocol/msp/msp_fc.c:899-900` `putU32(&reply[17], 0); reply[21] = 0;`,
  size `main/protocol/msp/msp_fc.c:246` (`MSP_FC_INAV_STATUS_SIZE 22`),
  CLI store `main/cli/console.c:2614`.
- Notes: table lookup vs switch, weak-snapshot ownership, and the split
  32+32-bit store vs one 8-byte store do not by themselves alter bytes; the
  literal zeros do.

### 0x2001 MSP2_INAV_OPTICAL_FLOW

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: iNav 8.0 built with USE_OPFLOW (default, `common.h:107`) plus an
  opflow source reporting `rawQuality=200`, `flowRate[X]=0.1 rad/s`,
  `flowRate[Y]=0`, `bodyRate=0`, then request 0x2001. iNav payload = `C8 05 00 00
  00 00 00 00 00` (`RADIANS_TO_DEGREES(0.1)=5.7` truncated to 5). Project payload
  = nine `00` bytes for every input, because `writeOpticalFlow()` clears the
  buffer and no opflow state exists in the firmware. Without a flow source the
  iNav side also emits nine zero bytes; the divergence therefore needs flow data
  on the iNav side. The iNav build can obtain it in firmware (CXOF or MSP_OPFLOW
  input), so this is a missing ingest/state path in the project rather than only
  a difference in the compared target hardware; the project board has no flow
  sensor attached.
- Evidence: iNav `src/main/fc/fc_msp.c:653-659` (`case MSP2_INAV_OPTICAL_FLOW`,
  `sbufWriteU8(dst, opflow.rawQuality)` ... `bodyRate[Y]`),
  `src/main/target/common.h:107` `#define USE_OPFLOW`. Project
  `main/protocol/msp/msp_fc.c:4008-4011` `static void writeOpticalFlow(...) {
  memset(reply, 0, 9); }`, table `main/protocol/msp/msp_fc.c:5438`.

### 0x2002 MSP2_INAV_ANALOG

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: battery source reporting 12.34 V, 10.50 A, 4 cells, 0.01 W
  power, state OK; request 0x2002. iNav payload: `[0]=0x40` (cell count 4 in
  bits 4..7), `[1..2]=0x04D2` (1234), `[3..4]=0x041A` (1050),
  `[5..8]=0x0000323D` (12957 cW), `[9..12]`, `[13..16]`, `[17..20]` from the
  battery counters, `[21]=percentage`, `[22..23]=RSSI`. Project payload: 24
  bytes of `00`, because the only `mspFcSnapshotAnalog` in the firmware build is
  the weak stub returning false, so voltage, amperage, power, mAh, RSSI are all
  zero; `[0]`, `[13..16]`, `[17..20]`, `[21]` are literal zeros even if a strong
  snapshot is linked. With a strong snapshot the voltage granularity alone still
  diverges: 12.34 V arrives as 123 decivolts, times 10 = 1230, against iNav's
  1234.
- Evidence: iNav `src/main/fc/fc_msp.c:678-686` (flags byte, `getBatteryVoltage()`,
  `getAmperage()`, `getPower()`, `getMWhDrawn()`,
  `getBatteryRemainingCapacity()`, `calculateBatteryPercentage()`), power
  formula `src/main/sensors/battery.c:621` `power = (int32_t)amperage * vbat / 100;`.
  Project `main/protocol/msp/msp_fc.c:2099-2113` (`* 10` rescale at 2099,
  `power = amps * vbat / 100` at 2103, literal 0 at 2105/2110/2111/2112), weak
  stub `main/protocol/msp/msp_fc.c:532-536`.

### 0x2003 MSP2_INAV_MISC

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: request 0x2003 (empty payload) on a unit where the CLI/param
  `gps_provider` holds 0 and `failsafe_throttle` holds 1200. iNav payload:
  `[8..9]=0x04B0` (currentBatteryProfile->failsafe_throttle = 1200),
  `[10]=0x00` (GPS_UBLOX), `[13]=0x00`, `[14..15]=0x0000`, and offsets 16..27
  from the active battery profile. Project payload: `[8..9]=0x05DC`
  (TARGET_PWM_FAILSAFE_US = 1500, unaffected by the `failsafe_throttle` param),
  `[10]=0x04` (MSP_FC_GPS_PROVIDER_NMEA), `[13]=0x00`, `[14..15]=0x0000`,
  offsets 16..27 from the global `vbat_*`/`bat_cells` params. On iNav 8.0 the
  provider byte can only be 0..3 (`GPS_UBLOX=0 ... GPS_NMEA=3`), so byte 10
  differs for every iNav configuration; the project's `gps_provider` parameter
  (range 0..4) is not read by this handler. A second concrete case: battery
  profile 1 selected with `cellMin=300` while profile 0 has `cellMin=330` gives
  iNav `[6..7]=0x012C`, project `[6..7]` from the single global
  `vbat_min_cell_voltage` param.
- Evidence: iNav `src/main/fc/fc_msp.c:824` `getMaxThrottle()`, `:827`
  `currentBatteryProfile->failsafe_throttle`, `:830` `gpsConfig()->provider`,
  `:832` `gpsConfig()->sbasMode`, `:838` `rxConfig()->rssi_channel`, `:841`
  `compassConfig()->mag_declination / 10`, `:847-853` battery-meter/profile
  fields, `:867` `batteryMetersConfig()->capacity_unit`; provider enum
  `src/main/io/gps.h:35-41`. Project `main/protocol/msp/msp_fc.c:2269-2282`
  (`paramValue("pwm_max_us", ...)`, TARGET_PWM_FAILSAFE_US,
  `reply[10] = MSP_FC_GPS_PROVIDER_NMEA`), constant
  `main/protocol/msp/msp_fc.c:334`, helper `main/protocol/msp/msp_fc.c:2190-2203`,
  param defaults `main/config/param_defaults.c:203,390`,
  `main/targets/esp32c6_common.h:29`.

### 0x2004 MSP2_INAV_SET_MISC

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: 41-byte request, `[4..5]=0x07D0` (2000), `[6..7]=0x0190` (400),
  `[8..9]=0x04B0` (1200), `[10]=0`, `[11]=0`, `[12]=0`, `[13]=5`, `[14..15]=100`,
  `[16..]=valid battery block`, `[40]=0`. iNav: mincommand =
  constrain(400,0,2000) = 400 stored, failsafe_throttle = 1200 stored,
  rssi_channel = 5 stored, mag_declination = 1000 stored, reply is the ACK frame
  (`$X>` with zero-length payload). Project: `[6..7]=400` fails
  `minCommand < 500`, `handleInavMiscSet` returns -1, `mspFcHandle` returns
  false and the console emits `$X!` (error frame); no parameter is written.
  Second concrete case: `[6..7]=1000`, `[13]=5`; both sides ACK, but the project
  never stores `payload[13]`, so a later 0x2003 has `[13]=0x00` against iNav
  `[13]=0x05`, and the stored `rxConfig()->rssi_channel` is 0 against 5.
- Evidence: iNav `src/main/fc/fc_msp.c:2066` mincommand constrain, `:2068`
  failsafe_throttle constrain, `:2071-2073` gps provider/sbas, `:2080-2082`
  rssi channel assignment, `:2085` declination, `:2091-2097` battery block,
  `:2111-2119` post-assignment validation and field reset. Project
  `main/protocol/msp/msp_fc.c:3036-3043` length/rssi/battery validation,
  `:3045-3052` `minCommand < 500 || minCommand >= maxThrottle` rejection,
  `:3054-3063` parameter/battery writes (offsets 8 and 10..14 never read),
  error frame path `main/cli/console.c:4147-4159`.

### 0x2005 MSP2_INAV_BATTERY_CONFIG

- Verdict: BEHAVIOUR-DIFFERENT
- Counterexample: sequence 0x2018(0) -> 0x2006 with `cells=3`, `cellDetect=425`,
  `cellMin=330`, `cellMax=420`, `cellWarning=350`, `unit=0` -> 0x2018(1) ->
  0x2006 with `cells=6`, `cellMin=300`, `unit=1` -> 0x2018(0) -> request 0x2005.
  iNav payload: `[3]=0x03` (profile 0 cells), `[6..7]=0x014A` (330),
  `[8..9]=0x01A4` (420), `[28]=0x01` (batteryMetersConfig->capacity_unit, a
  global written by the last 0x2006). Project payload: `[3]=0x06` and
  `[6..7]=0x012C` (300), because cells/cellMin/cellMax are global parameters
  (`bat_cells`, `vbat_min_cell_voltage`) that the battery-profile selection does
  not touch, and `[28]=0x00` from `batteryProfiles[0].capacity.unit`. The reply
  is 29 bytes on both sides; offsets 3, 6..7 and 28 differ.
- Evidence: iNav `src/main/fc/fc_msp.c:885-891` (meter scale/source plus
  `currentBatteryProfile->cells` / `voltage.*`), `:902-903` current
  offset/scale, `:905-908` profile capacity triple plus
  `batteryMetersConfig()->capacity_unit`; write path
  `src/main/fc/fc_msp.c:2133-2142` (cells and cell voltages into the profile)
  and `:2160` (`batteryMetersConfigMutable()->capacity_unit = sbufReadU8(src);`);
  profile shape `src/main/sensors/battery_config_structs.h:83-102`. Project
  `main/protocol/msp/msp_fc.c:2327-2333`, helper `:2190-2203` (voltage section
  from params; `batteryMetersConfig.voltageSource` at 2193),
  `:2205-2214` (capacity triple + unit from `batteryProfiles[currentBatteryProfileIndex()]`),
  setter `:2216-2244`, reduced structs `main/sensors/battery.h:43-66` (profile
  has no cells/voltage fields, meters config has no voltage.scale or
  capacity_unit).
