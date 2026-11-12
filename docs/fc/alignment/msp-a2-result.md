# MSP shard a2 — implementation logic comparison (57 commands)

Recorded: 2026-11-04
Reference: iNav 8.0.0 at `/home/felix/Downloads/inav`.
Project: `/home/felix/Downloads/sensor_converter`.

Paths in this document:

- iNav citations are relative to the iNav root, e.g. `src/main/fc/fc_msp.c:435`.
- Project citations are relative to the project root, e.g.
  `main/protocol/msp/msp_fc.c:752`.
- `msp_fc.c` below is short for `main/protocol/msp/msp_fc.c`; `fc_msp.c` is
  short for `src/main/fc/fc_msp.c`.

Method: every id in `msp-a2.txt` was matched by numeric id to a row in the
static `s_commands[]` table (`msp_fc.c:5116-5447`) and to a `case` in
`mspFcProcessInCommand` / `mspFcProcessOutCommand` of `fc_msp.c`. Both handler
bodies and the state owner they read or write were opened. The comparison is
data model, ordering, units, defaults, clamps, side effects, error behaviour and
update timing; reply-byte equality was not used.

Legend:

- `none found` — the two implementations were read and no logical difference
  was found.
- `UNVERIFIED` — a handler or code path could not be located. None in this
  shard; every one of the 57 ids has a handler on both sides.

## Command table

| Id | Name | iNav logic | Project logic | Logical difference | Evidence |
|---|---|---|---|---|---|
| 0x005B | MSP_SET_ADVANCED_CONFIG | requires dataSize 9; ignores bytes 0-2 and 8; stores byte 3 as motorPwmProtocol, u16@4 as motorPwmRate, u16@6 as servoPwmRate in motorConfig/servoConfig | requires dataSize 9; ignores bytes 0-2 and 8; writes motor_pwm_protocol, motor_pwm_rate, servo_pwm_rate through setParameterValue (paramSet plus read-back verification) | same fields and order; project fails the whole request when a parameter range rejects a value, iNav writes unconditionally | `fc_msp.c:2343`; `msp_fc.c:2423` |
| 0x005C | MSP_FILTER_CONFIG | writes gyro_main_lpf_hz, dterm_lpf_hz, yaw_lpf_hz, then fixed neutral values 0/1/0/1/0/1 for the retired notch fields, the acc notch hz/cutoff from accelerometerConfig, then 0 for stage2 | writes stored legacy fields gyroSoftLpfHz, dtermLpfHz, yawLpfHz, gyroNotchHz1/cutoff1, dtermNotch hz/cutoff, gyroNotch2 hz/cutoff, acc notch hz/cutoff, stage2 | iNav reports constants for the retired notch fields; project reports persisted values, so read-back differs after a SET | `fc_msp.c:1270`; `msp_fc.c:4695` |
| 0x005D | MSP_SET_FILTER_CONFIG | accepts dataSize >= 22 (progressive checks at 5/9/13/17/21/22); clamps dterm_lpf 0..500, yaw_lpf 0..255, acc notch hz 0..255 and cutoff 1..255; discards the retired notch fields; calls pidInitFilters | requires exactly 23; stores all 12 fields in mspLegacyConfig verbatim; no clamps, no filter re-initialisation | length acceptance (>=22 vs ==23), clamps, filter re-init; project makes the retired notch fields live state | `fc_msp.c:2356`; `msp_fc.c:4712` |
| 0x005E | MSP_PID_ADVANCED | emits 0 for rollPitchItermIgnoreRate, yawItermIgnoreRate, yaw_p_limit, deltaMethod, vbatPidCompensation, setpointRelaxRatio, dterm weight, pidSumLimit and itermThrottleGain; emits only axisAccelerationLimitRollPitch and Yaw divided by 10 | emits all eleven fields from mspLegacyConfig, no division | iNav is a compatibility stub for this block; project round-trips real stored values, so the read differs after a SET | `fc_msp.c:1288`; `msp_fc.c:4656` |
| 0x005F | MSP_SET_PID_ADVANCED | requires dataSize 17; reads and discards the first 13 bytes; applies only axisAccelerationLimitRollPitch and Yaw as wire value times 10 | requires dataSize 17; stores all eleven fields in mspLegacyConfig | iNav applies two fields, project applies eleven; a write to any of the other nine changes project state but is a no-op in iNav | `fc_msp.c:2397`; `msp_fc.c:4672` |
| 0x0060 | MSP_SENSOR_CONFIG | reads acc_hardware, baro_hardware, mag_hardware, pitot_hardware, rangefinder_hardware, opflow_hardware from their PG blocks | reads the same six C1 parameters via paramValue, with defaults AUTODETECT/AUTODETECT/AUTODETECT/SENSOR_PITOT_MSP/NONE/NONE | same six ids and order; state owner is a parameter table instead of six PG blocks | `fc_msp.c:1322`; `msp_fc.c:2511` |
| 0x0061 | MSP_SET_SENSOR_CONFIG | requires dataSize 6; assigns the six hardware ids to their PG blocks with no validation | requires dataSize 6; validates every id with sensorHardware*Supported first, then writes the six parameters | project is transactional and rejects unsupported ids; iNav accepts any byte | `fc_msp.c:2438`; `msp_fc.c:4103` |
| 0x0065 | MSP_STATUS | cycleTime, i2c error counter (0 when USE_I2C is off), packSensorStatus() bitmap, box mode mask (4 bytes), config profile | cycle time from the scheduler task interval, 0 for i2c, only the IMU bit of the sensor bitmap, box mode mask, config profile | sensor bitmap is reduced to IMU; i2c counter always 0; cycle time comes from last task interval rather than a loop counter | `fc_msp.c:435`; `msp_fc.c:752` |
| 0x0066 | MSP_RAW_IMU | acc in g scaled by 512, gyro in dps, mag in ADC counts (`USE_MAG`) | raw MPU ADC counts from imuSample_t, uncalibrated; mx/my/mz forced to 0 | different units (raw LSB vs 512 LSB/g and dps) and no magnetometer source | `fc_msp.c:480`; `msp_fc.c:985`; `main/sensors/mpu6050.h:15`; `main/sensors/accgyro_mpu_common.c:229` |
| 0x0067 | MSP_SERVO | writes the whole servo[] array, MAX_SUPPORTED_SERVOS (18) u16; undriven slots hold servoParams middle because servosInit seeds them | writes MSP_FC_MAX_SERVO_CHANNELS (16) u16, undriven slots explicitly servoParams[i].middle | servo count is 18 in iNav and 16 in the project, so the fixed payload is 36 vs 32 bytes; the middle-padding rule is the same | `fc_msp.c:498`; `src/main/flight/servos.h:23`; `src/main/flight/servos.c:183`; `msp_fc.c:924`; `main/control/mixer.h:59` |
| 0x0068 | MSP_MOTOR | writes 8 u16: motor[i] when i < MAX_SUPPORTED_MOTORS, else 0 | writes 8 u16 from the cached control-pass outputs; every slot beyond the driven count is padded with min_command | same width; unused slots read min_command in the project and 0 in iNav | `fc_msp.c:615`; `msp_fc.c:1040`; `main/fc_main.c:271` |
| 0x0069 | MSP_RC | writes rxRuntimeConfig.channelCount u16 values, unmodified | always writes MSP_FC_RC_CHANNELS (16) u16; missing channels are 0; non-zero values are clamped to 1000..2000 us; all zeros when the channel snapshot is stale | payload length is variable in iNav and fixed in the project; project adds clamping and a staleness gate | `fc_msp.c:621`; `msp_fc.c:944`; `main/fc_main.c:232` |
| 0x006A | MSP_RAW_GPS | always writes gpsSol fields, including the last solution when fixType is 0 | writes the neutral zero frame unless gnssGetFix returns a valid fix | project discards the last known solution when the fix is invalid; iNav forwards it | `fc_msp.c:912`; `msp_fc.c:2745` |
| 0x006B | MSP_COMP_GPS | distance in metres (`homeDistance * 0.01`), direction in degrees (`homeDirection * 0.01`, homeDirection is deg*100), heartbeat flag; distance is an unclamped uint32 narrowed to u16 | distance in metres saturated at UINT16_MAX, bearing in centidegrees (`bearingDeg * 100`), heartbeat always 0 | bearing is 100 times the iNav value; distance saturates instead of truncating; heartbeat has no source | `fc_msp.c:923`; `src/main/navigation/navigation.c:2885`; `src/main/navigation/navigation_private.h:442`; `msp_fc.c:2772` |
| 0x006C | MSP_ATTITUDE | attitude.values roll/pitch in deci-degrees, yaw converted from deci-degrees to degrees | control snapshot in centidegrees; roll/pitch divided by 10, yaw wrapped to 0..35999 then divided by 100; last valid sample held when the estimator is invalid | none found; both emit deci-degree roll/pitch and degree yaw, project merely caches the last valid value | `fc_msp.c:627`; `msp_fc.c:1004` |
| 0x006D | MSP_ALTITUDE | position Z in cm and velocity Z in cm/s from the estimator, both NEU (positive up); barometric altitude u32 | Z from altMm/10 negated, velocity from vDown*100/65536, baro altitude 0 | project negates an altitude the position layer documents as positive up and leaves vDown channel-down positive, so both fields have the opposite sign to iNav; no barometric altitude | `fc_msp.c:634`; `src/main/navigation/navigation_pos_estimator.c:245`; `msp_fc.c:2719`; `main/nav/position.h:39` |
| 0x006E | MSP_ANALOG | battery voltage/10 clamped to 255, mAh u16, RSSI u16, amperage i16 | same layout, but the mspFcSnapshotAnalog weak hook has no firmware definition (only a test stub), so all fields are 0 | project has no battery/RSSI/current source behind this command | `fc_msp.c:669`; `msp_fc.c:970`; `msp_fc.c:532` |
| 0x006F | MSP_RC_TUNING | 11 bytes from the active control-rate profile; byte 0 is the constant 100 (retired rcRate8) | 11 bytes from the active control-rate profile; byte 0 is the constant 100 | none found | `fc_msp.c:693`; `msp_fc.c:4741` |
| 0x0071 | MSP_ACTIVEBOXES | packBoxModeFlags() over boxBitmask_t, 8 bytes for 60 box ids | u32 active-box mask followed by a zero u32 | same 8-byte width; project only fills the low word, which is equivalent while the box table has 11 entries | `fc_msp.c:427`; `src/main/fc/rc_modes.h:92`; `msp_fc.c:912` |
| 0x0072 | MSP_MISC | midrc is the constant 1500, min_throttle is the constant 0, max throttle and mincommand are live, failsafe throttle is from the battery profile, gps provider/sbas live, baud and multiwii byte ignored, rssi_channel live, mag declination/10, vbat scale and cell thresholds /10 | every byte comes from the persisted mspLegacyConfig, except max_throttle/min_command which are overridden from parameters; mag declination and vbat thresholds are emitted raw | iNav derives most fields from live config and hard-codes midrc/min_throttle; project replays a legacy block with different units, e.g. min_throttle reads 1000 instead of 0 and the default vbat scale/cells read 110/33/42/35 instead of 11/3/4/3 | `fc_msp.c:779`; `msp_fc.c:4507`; `main/fc/legacy_config.c:31`; `main/fc/legacy_config.c:46` |
| 0x0074 | MSP_BOXNAMES | serialises the active box list built by initActiveBoxIds(): membership depends on features and detected sensors | serialises all RC_MODES_BOX_COUNT entries of the static s_boxes table (11 boxes) | box membership is dynamic in iNav and static in the project | `src/main/fc/fc_msp_box.c:145`; `src/main/fc/fc_msp_box.c:185`; `msp_fc.c:1337`; `main/fc/rc_modes.c:36` |
| 0x0075 | MSP_PIDNAMES | writes the constant pidnames string ROLL;PITCH;YAW;ALT;Pos;PosR;NavR;LEVEL;MAG;VEL; | writes the same constant string | none found | `fc_msp.c:740`; `msp_fc.c:4502` |
| 0x0076 | MSP_WP | reads one waypoint number, getWaypoint() resolves the stored nav waypoint, returns 21 bytes with action, lat, lon, alt, p1..p3 and flag | reads one waypoint number, returns 21 bytes whose number is echoed and every other field is 0 | project has no waypoint store, so a stored mission cannot be read back | `fc_msp.c:3843`; `fc_msp.c:1802`; `msp_fc.c:4050` |
| 0x0077 | MSP_BOXIDS | serialises permanent ids of the active box list, same membership as MSP_BOXNAMES | serialises permanent ids of the static s_boxes table | box membership is dynamic in iNav and static in the project | `src/main/fc/fc_msp_box.c:174`; `msp_fc.c:1351`; `main/fc/rc_modes.c:36` |
| 0x0078 | MSP_SERVO_CONFIGURATIONS | MAX_SUPPORTED_SERVOS (18) entries of 14 bytes from servoParams: min, max, middle, rate, two zero bytes, 255, zero u32 | 16 entries of the same 14-byte layout from servoParams | entry count is 18 in iNav and 16 in the project; field layout and source are the same | `fc_msp.c:501`; `src/main/flight/servos.h:23`; `msp_fc.c:1477`; `main/control/mixer.h:59` |
| 0x007C | MSP_3D | reversibleMotorsConfig deadband_low, deadband_high, neutral | mspLegacyConfig deadbandLow, deadbandHigh, neutral | same wire layout and units; state owner differs (PG vs legacy blob) | `fc_msp.c:1232`; `msp_fc.c:4574` |
| 0x007D | MSP_RC_DEADBAND | rcControlsConfig deadband, yaw_deadband, alt_hold_deadband, mid_throttle_deadband | the same four values from mspLegacyConfig | same wire layout; state owner differs | `fc_msp.c:1238`; `msp_fc.c:4597` |
| 0x007E | MSP_SENSOR_ALIGNMENT | bytes are 0, 0, compassConfig mag_align, opflow_align | bytes are 0, 0, align_mag parameter, 0 | project has no opflow alignment and the mag byte is parameter-backed | `fc_msp.c:1245`; `msp_fc.c:2377` |
| 0x007F | MSP_LED_STRIP_MODECOLOR | LED_MODE_COUNT x LED_DIRECTION_COUNT triples followed by LED_SPECIAL_COLOR_COUNT triples, from ledStripConfig | the same loop order and triples from the led_config module | none found | `fc_msp.c:1146`; `msp_fc.c:4382` |
| 0x0096 | MSP_STATUS_EX | MSP_STATUS body plus averageSystemLoadPercent, armingFlags and accGetCalibrationAxisFlags | MSP_STATUS body plus 0 load, an arming word carrying only the ARMED bit, and 0 calibration flags | project reports no CPU load, only one arming bit and no accelerometer face mask even though calibAccelFaceMask() exists | `fc_msp.c:451`; `msp_fc.c:768` |
| 0x0097 | MSP_SENSOR_STATUS | isHardwareHealthy() then getHwGyro/Accelerometer/Compass/Barometer/GPS/Rangefinder/Pitotmeter/OpticalFlowStatus | isHardwareHealthy equivalent from probe results, probe codes for gyro/acc/mag/baro/pitot, GPS status from GNSS fix validity, 0 for rangefinder and opflow | gyro and acc share one probe result, GPS is reported from a solution rather than hardware status, rangefinder/opflow always 0 | `fc_msp.c:415`; `msp_fc.c:818`; `main/fc_main.c:381` |
| 0x00A0 | MSP_UID | writes U_ID_0, U_ID_1, U_ID_2 from the MCU unique id | writes the result of mspFcSnapshotUid, whose only definition is a test stub; the weak default returns false and the three words are 0 | project has no UID source in the firmware | `fc_msp.c:1006`; `msp_fc.c:1030`; `msp_fc.c:538` |
| 0x00A6 | MSP_GPSSTATISTICS | gpsStats lastMessageDt, errors, timeouts, packetCount, then gpsSol hdop, eph, epv | all 20 bytes zero | project tracks no GPS statistics and does not forward the available fix hdop | `fc_msp.c:950`; `msp_fc.c:5007` |
| 0x00BA | MSP_SET_TX_INFO | reads one RSSI byte and calls setRSSIFromMSP(); an empty request is silently accepted | requires at least one byte, then ACKs without changing any state | project does not update the RSSI source, and rejects the zero-length request iNav accepts | `fc_msp.c:3095`; `msp_fc.c:4000` |
| 0x00BB | MSP_TX_INFO | getRSSISource() and a flag telling whether the RTC date/time is set | 0 and 0 | project has no RSSI-source or RTC state to report | `fc_msp.c:1455`; `msp_fc.c:3994` |
| 0x00C8 | MSP_SET_RAW_RC | splits the payload into u16 channels, rejects more than MAX_SUPPORTED_RC_CHANNEL_COUNT or a trailing half word, then calls rxMspFrameReceive() (compiled only with USE_RX_MSP) | splits into u16 channels, rejects empty, odd-length or more than HIL_RC_CHANNELS, then calls hilInjectRc() | project feeds the HITL RC buffer, not the receiver; channel limit and empty-frame handling differ | `fc_msp.c:1864`; `msp_fc.c:4084`; `main/fc/hil.c:123` |
| 0x00CC | MSP_SET_RC_TUNING | accepts dataSize 10 or 11; ignores rcRate8; stores expo and rates with yaw/roll-pitch constraints; clamps dynPID to SETTING_TPA_RATE_MAX; writes yaw expo only when present; calls schedulePidGainsUpdate | requires exactly 11; ignores rcRate8; stores expo and rates with the same constraints; stores dynPID unclamped; reloads the rate profile into the control law | length 10 is rejected by the project; dynPID is clamped in iNav and not in the project; the post-write hook is a rate-profile reload instead of a PID-gain update | `fc_msp.c:1944`; `msp_fc.c:4757` |
| 0x00CD | MSP_ACC_CALIBRATION | refuses while armed, otherwise starts the six-face accelerometer calibration; payload is not inspected | requires an empty payload; starts calibStart(CALIB_ACCEL); treats a busy calibration as ACK; no armed check | project has no armed guard and rejects a non-empty payload; it also converts a concurrent start from error to ACK | `fc_msp.c:2591`; `msp_fc.c:4215` |
| 0x00CE | MSP_MAG_CALIBRATION | refuses while armed, otherwise sets CALIBRATE_MAG; payload is not inspected | accepts 0 or 1 payload byte; starts calibStart(CALIB_MAG); treats busy as ACK; no armed check | project has no armed guard and accepts the configurator's one-byte form instead of ignoring the payload | `fc_msp.c:2598`; `msp_fc.c:4237` |
| 0x00CF | MSP_SET_MISC | requires dataSize 22; discards midrc, min/max throttle, gps baud and the multiwii byte; clamps mincommand 0..PWM_RANGE_MAX; clamps failsafe throttle; applies gps provider/sbas, rssi_channel with rxUpdateRSSISource(), mag declination times 10, vbat scale and cells times 10 | requires dataSize 22; rejects when min_command >= max_throttle; writes max_throttle and min_command through paramSetChecked; stores midrc, min_throttle, gps type/baud/sbas, multiwii byte, rssi channel, mag declination and vbat fields in mspLegacyConfig | project applies max_throttle (iNav ignores it), relates min_command to max_throttle, keeps midrc/min_throttle/gps baud/multiwii in a legacy block, does not rescale declination/vbat, and does not update the RSSI source | `fc_msp.c:2012`; `msp_fc.c:4534` |
| 0x00D0 | MSP_RESET_CONF | refuses while armed; suspends the RX signal, resetEEPROM, writeEEPROM, readEEPROM, resumes | refuses while armed; paramDefaults, logicConditionsInit, ledConfigInit, mspLegacyConfigInit, portConfigInit, pgResetAll, then storageSaveForce | both restore defaults and persist; project resets more stores and saves directly instead of reset-write-read, and has no RX suspend | `fc_msp.c:2580`; `msp_fc.c:3530` |
| 0x00D1 | MSP_SET_WP | requires dataSize 21; parses number, action, lat, lon, alt, p1..p3 and flag; stores via setWaypoint and resets the FW autoland approach state | requires dataSize 21 and ACKs; nothing is parsed or stored | project has no waypoint store or autoland state, so the write is lost | `fc_msp.c:2814`; `msp_fc.c:3934` |
| 0x00D2 | MSP_SELECT_SETTING | reads one byte; refuses while armed; setConfigProfileAndWriteEEPROM() switches the control profile and writes it to EEPROM | accepts zero or one byte; rejects an index above 2; ACKs otherwise; no profile switch, no save, no armed check | single-profile project accepts indices 0..2 without changing or persisting anything; iNav switches and persists the requested profile | `fc_msp.c:1849`; `msp_fc.c:2014` |
| 0x00D3 | MSP_SET_HEAD | reads one u16 and calls updateHeadingHoldTarget() | requires 2 bytes and ACKs; no state change | project has no heading-hold target | `fc_msp.c:1856`; `msp_fc.c:3549` |
| 0x00D4 | MSP_SET_SERVO_CONFIGURATION | requires dataSize 15; rejects an index at or above MAX_SUPPORTED_SERVOS (18); stores min, max, middle, rate; ignores the legacy bytes; recomputes that servo's scaling factors | requires dataSize 15; rejects an index at or above 16; additionally rejects middle outside min..max and travel above 2000 us; stores the four fields; no scaling cache to update (scaling is recomputed on apply) | index space is 0..17 in iNav and 0..15 in the project; project adds range validation iNav does not perform; the scaling side effect is unnecessary because the project computes scaling per apply | `fc_msp.c:2193`; `src/main/flight/servos.h:23`; `msp_fc.c:1548`; `main/control/mixer.c:266` |
| 0x00D6 | MSP_SET_MOTOR | requires dataSize 16; writes the first MAX_SUPPORTED_MOTORS values to motor_disarmed[] | requires dataSize 16; writes through motorDisarmedMutable() into the disarmed override array | none found; both drive the same kind of disarmed override slot | `fc_msp.c:2181`; `msp_fc.c:5017`; `main/control/mixer.c:476` |
| 0x00D9 | MSP_SET_3D | requires dataSize 6; stores the three u16 in reversibleMotorsConfig | requires dataSize 6; stores the three u16 in mspLegacyConfig | same fields and units; state owner differs | `fc_msp.c:2302`; `msp_fc.c:4582` |
| 0x00DA | MSP_SET_RC_DEADBAND | requires dataSize 5; stores three u8 and one u16 in rcControlsConfig | requires dataSize 5; stores the same four values in mspLegacyConfig | same fields and order; state owner differs | `fc_msp.c:2311`; `msp_fc.c:4606` |
| 0x00DB | MSP_SET_RESET_CURR_PID | PG_RESET_CURRENT(pidProfile) restores the active PID profile defaults | controlResetPidProfile() resets the active PID profile and reloads the control-law copy | none found | `fc_msp.c:2321`; `msp_fc.c:5039`; `main/control/control.c:659` |
| 0x00DC | MSP_SET_SENSOR_ALIGNMENT | requires dataSize 4; ignores gyro and acc bytes; assigns mag_align and (with USE_OPFLOW) opflow_align, no validation | requires dataSize 4; calls sensorBusSetMagAlign(payload[2]) and fails when the hook is absent; gyro, acc and opflow bytes ignored | project applies only the magnetometer byte and writes it through a validated parameter; iNav also applies the opflow byte and accepts any value | `fc_msp.c:2325`; `msp_fc.c:3975`; `main/sensors/sensor_bus.c:445` |
| 0x00DD | MSP_SET_LED_STRIP_MODECOLOR | requires dataSize 3; setModeColor() checks color, direction and special index bounds and returns an error when invalid | requires dataSize 3; ledConfigSetModeColor() applies the same bounds and error behaviour | none found | `fc_msp.c:3053`; `src/main/io/ledstrip.c:1042`; `msp_fc.c:4453`; `main/led/led_config.c:302` |
| 0x00F1 | MSP_SERVO_MIX_RULES | MAX_SERVO_RULES (36) rules from the customServoMixers PG array that loadCustomServoMixer reads, 8 bytes each, with the legacy 0/100/0 tail | 32 rules from mixerProfiles[active].ServoMixers, 8 bytes each, same legacy tail | rule slot count is 36 in iNav and 32 in the project, so the fixed payload is 288 vs 256 bytes | `fc_msp.c:521`; `src/main/flight/servos.h:138`; `src/main/flight/servos.c:220`; `msp_fc.c:3562`; `msp_fc.c:388` |
| 0x00F2 | MSP_SET_SERVO_MIX_RULE | requires dataSize 9 and index < MAX_SERVO_RULES (36); stores targetChannel, inputSource, rate, speed; reads and ignores the u16 min/max and the box byte; leaves conditionId unchanged; calls loadCustomServoMixer | requires dataSize 9 and index < 32; validates targetChannel, inputSource and rate range; stores the four fields; forces conditionId = -1; calls servoMixerSet and loadCustomServoMixer | index space is 0..35 in iNav and 0..31 in the project; project adds field validation and clears conditionId, which iNav preserves | `fc_msp.c:2229`; `src/main/flight/servos.h:138`; `msp_fc.c:3584`; `main/control/mixer.c:109` |
| 0x00F6 | MSP_RTC | rtcGet(); writes seconds u32 and millis u16, or zeros when no RTC answers | writes six zero bytes | project has no RTC driver, so it cannot report time even if one existed | `fc_msp.c:1465`; `msp_fc.c:3471` |
| 0x00F7 | MSP_SET_RTC | requires dataSize 6; rtcTimeMake(secs, millis) and rtcSet() | requires dataSize 6 and ACKs; no state change | project has no RTC to set | `fc_msp.c:3082`; `msp_fc.c:3477` |
| 0x00FA | MSP_EEPROM_WRITE | refuses while armed; suspendRxSignal, writeEEPROM, readEEPROM, resumeRxSignal; no reboot | calls mspFcSaveConfig() and sets s_rebootPending, which the console turns into a reset after the ACK; no armed check | project reboots after saving and does not refuse while armed; iNav does not reboot and re-reads the EEPROM after writing | `fc_msp.c:2614`; `msp_fc.c:1501`; `main/cli/console.c:4288` |
| 0x00FE | MSP_DEBUG | writes debug[0..3] as four u16 | writes four u16 zeros | project has no published debug values | `fc_msp.c:991`; `msp_fc.c:3486` |

## Cross-references to existing records

These items were already recorded elsewhere; the rows above only add the
command-level evidence.

- Servo scaling lifetime and output-range behaviour: `docs/fc/alignment-audit.md`
  rows "Servo rule loading", "Servo scaling" and "Output range".
- `MSP2_INAV_DEBUG` (0x2019) is a different id from shard row 0x00FE
  `MSP_DEBUG`; its absence is D12 in `docs/fc/msp-conformance.md`.
- `MSP_EEPROM_WRITE` reboot behaviour is a project extension; the console
  consumer is `main/cli/console.c:4288`.

## Not verified

- iNav build flags were not resolved. `MSP_SET_RAW_RC` (USE_RX_MSP),
  `MSP_RAW_GPS`/`MSP_COMP_GPS`/`MSP_GPSSTATISTICS` (USE_GPS),
  `MSP_SENSOR_ALIGNMENT` opflow byte (USE_OPFLOW), LED mode colours
  (USE_LED_STRIP) and `MSP_UID` are conditional in iNav; their case bodies were
  compared where present, not the configured target.
- No iNav runtime or SITL capture exists here, so none of the above is confirmed
  on the wire.
- The project's weak hooks (`mspFcSnapshotAnalog`, `mspFcSnapshotUid`) were
  checked across the repository; only `test/spec/test_msp_fc.c` defines them.
- Values produced by helper functions were read, but no numeric output was
  generated or measured.

## Resolution (2026-11-10)

- 0x00CD `MSP_ACC_CALIBRATION`: the iNav armed guard is implemented (refuses
  while armed) and the payload length is no longer inspected, matching iNav. A
  repeated start while the accel run is active is accepted as a top-up, not
  returned as busy.
- 0x00CE `MSP_MAG_CALIBRATION`: the armed guard is present, the Configurator's
  one-byte form is accepted, and a repeated start re-arms the 30 s window.
- 0x0096 `MSP_STATUS_EX`: byte 15 now carries `calibAccelFaceMask()` in iNav's
  `accGetCalibrationAxisFlags()` bit order instead of zero.

Host-tested: `test_msp_fc` 272/272, `test_calibration` 29/29, full `ctest`
89/89. Physical accel/mag runs and the Configurator GUI flow remain pending;
nothing was flashed. See `docs/fc/fix-list.md` OPEN-033 and
`docs/fc/evidence/integration/calibration-airspeed-parity-2026-11-10.md`. The
historical table above is unchanged.
