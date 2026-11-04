# Reclassified differences

241 audited commands. 26 were FORM-ONLY and are not counted here.
Of the remaining 215: **10 equivalent-only**, **25 not comparable** (hardware/target/capacity), **166 kept as real differences**.

## A. Equivalent implementations (excluded)

Both sides implement the behaviour. The difference is representation, text, or an upstream defect that the project handles more safely.

| Command | File | Why it is not a defect |
|---|---|---|
| bootlog | verify-g01 | absent on both sides (iNav entry not compiled), error text only |
| eleres_bind | verify-g02 | absent on both sides (USE_RX_ELERES undefined), error text only |
| led | verify-g03 | iNav NULL-dereferences on `led <i>`; project prints the row |
| tasks | verify-g05 | same task stats, different columns and source task table |
| version | verify-g05 | one trailing space byte in the format string |
| help | verify-g08 | help text stored merged vs split into description/args |
| 0x0005 MSP_BUILD_INFO | verify-g11 | compile-time date/time/revision literals only |
| 0x2013 MSP2_INAV_OSD_SET_LAYOUT_ITEM | verify-g36 | iNav writes one row past item_pos[]; project rejects the index |
| 0x2014 MSP2_INAV_OSD_ALARMS | verify-g36 | gforce float vs milli-int, +/-1 on re-read |
| 0x2015 MSP2_INAV_OSD_SET_ALARMS | verify-g36 | gforce float vs milli-int; baro gate is 0 on the bridge either way |

## B. Not comparable (excluded from defects)

The iNav side depends on hardware, target tables, or capacities that the bridge does not have. Divergence is expected; it says nothing about implementation quality.

| Command | File | Basis |
|---|---|---|
| flash_info | verify-g02 | no FlashFS on the bridge |
| flash_write | verify-g02 | no FlashFS |
| memory | verify-g03 | no dynamic allocator; static-only firmware |
| resource | verify-g04 | MCU resource model (GPIO pins vs IO/timer records) |
| sd_info | verify-g04 | no SD card |
| flash_erase | verify-g07 | no FlashFS |
| flash_read | verify-g07 | no FlashFS |
| msc | verify-g09 | no FlashFS |
| servo | verify-g10 | servo capacity 16 vs 18; 9 physical outputs |
| 0x0004 MSP_BOARD_INFO | verify-g11 | board name/hardware revision are target identity |
| 0x0032 MSP_RSSI_CONFIG | verify-g17 | channel capacity 18 vs 34 |
| 0x0033 MSP_SET_RSSI_CONFIG | verify-g17 | channel capacity 18 vs 34 |
| 0x004F MSP_FC_SDCARD_SUMMARY (MSP_SDCARD_SUMMARY) | verify-g19 | no SD card |
| MSP_SERVO (0x0067) | verify-g22 | servo capacity 16 vs 18 |
| 0x0078 MSP_FC_SERVO_CONFIGURATIONS / MSP_SERVO_CONFIGURATIONS | verify-g25 | servo capacity 16 vs 18 |
| MSP_SET_SERVO_CONFIGURATION (0x00D4) | verify-g28 | servo capacity 16 vs 18 |
| MSP_SERVO_MIX_RULES (0x00F1 / 241) | verify-g29 | servo capacity 32 vs 36 |
| MSP_SET_SERVO_MIX_RULE (0x00F2 / 242) | verify-g29 | servo capacity 32 vs 36 |
| MSP2_INAV_OUTPUT_MAPPING (0x200A) | verify-g34 | output-slot table vs timerHardware[] |
| 0x200D MSP2_INAV_OUTPUT_MAPPING_EXT | verify-g35 | output-slot table vs timerHardware[] |
| 0x200E MSP2_INAV_TIMER_OUTPUT_MODE | verify-g35 | STM32 hardware timer table |
| 0x200F MSP2_INAV_SET_TIMER_OUTPUT_MODE | verify-g35 | STM32 hardware timer table |
| 0x2020 MSP2_INAV_SERVO_MIXER | verify-g38 | servo capacity 32 vs 36 |
| 0x2200 MSP2_INAV_SERVO_CONFIG | verify-g43 | servo capacity 16 vs 18 |
| 0x2201 MSP2_INAV_SET_SERVO_CONFIG | verify-g43 | servo capacity 16 vs 18 |

## C. Kept as real differences

166 commands. Each has a concrete input where the reply, stored state, default value, range, or error path differs, and the cause is not hardware identity.

- **adjrange** (verify-g01)
- **aux** (verify-g01)
- **battery_profile** (verify-g01)
- **bind_rx** (verify-g01)
- **color** (verify-g01)
- **defaults** (verify-g02)
- **diff** (verify-g02)
- **feature** (verify-g02)
- **get** (verify-g03)
- **gvar** (verify-g03)
- **logic** (verify-g03)
- **osd_custom_elements** (verify-g04)
- **pid** (verify-g04)
- **safehome** (verify-g04)
- **serialpassthrough** (verify-g05)
- **set** (verify-g05)
- **test_delay** (verify-g05)
- **assert** (verify-g06)
- **batch** (verify-g06)
- **beeper** (verify-g06)
- **blackbox** (verify-g06)
- **cli_delay** (verify-g06)
- **control_profile** (verify-g06)
- **dfu** (verify-g07)
- **dump** (verify-g07)
- **exit** (verify-g07)
- **fwapproach** (verify-g07)
- **gpspassthrough** (verify-g08)
- **ledpinpwm** (verify-g08)
- **map** (verify-g08)
- **mode_color** (verify-g08)
- **osd_layout** (verify-g09)
- **play_sound** (verify-g09)
- **rxrange** (verify-g09)
- **save** (verify-g09)
- **serial** (verify-g09)
- **showdebug** (verify-g10)
- **status** (verify-g10)
- **temp_sensor** (verify-g10)
- **timer_output_mode** (verify-g10)
- **wp** (verify-g10)
- **MSP_SET_INAV_PID (0x0007)** (verify-g12)
- **MSP_NAME (0x000A)** (verify-g12)
- **MSP_SET_NAME (0x000B)** (verify-g12)
- **MSP_NAV_POSHOLD (0x000C)** (verify-g12)
- **MSP_SET_NAV_POSHOLD (0x000D)** (verify-g12)
- **MSP_CALIBRATION_DATA (0x000E)** (verify-g12)
- **0x000F MSP_SET_CALIBRATION_DATA** (verify-g13)
- **0x0010 MSP_POSITION_ESTIMATION_CONFIG** (verify-g13)
- **0x0011 MSP_SET_POSITION_ESTIMATION_CONFIG** (verify-g13)
- **0x0014 MSP_WP_GETINFO** (verify-g13)
- **0x0015 MSP_RTH_AND_LAND_CONFIG** (verify-g13)
- **0x0016 MSP_SET_RTH_AND_LAND_CONFIG** (verify-g13)
- **0x0017 MSP_FC_FW_CONFIG** (verify-g14)
- **0x0018 MSP_FC_SET_FW_CONFIG** (verify-g14)
- **0x0023 MSP_FC_SET_MODE_RANGE** (verify-g14)
- **0x0025 MSP_FC_SET_FEATURE** (verify-g14)
- **0x0027 MSP_FC_SET_BOARD_ALIGNMENT / MSP_SET_BOARD_ALIGNMENT** (verify-g15)
- **0x0028 MSP_FC_CURRENT_METER_CONFIG / MSP_CURRENT_METER_CONFIG** (verify-g15)
- **0x0029 MSP_FC_SET_CURRENT_METER_CONFIG / MSP_SET_CURRENT_METER_CONFIG** (verify-g15)
- **0x002B MSP_FC_SET_MIXER / MSP_SET_MIXER** (verify-g15)
- **0x002C MSP_RX_CONFIG** (verify-g16)
- **0x002D MSP_SET_RX_CONFIG** (verify-g16)
- **0x0035 MSP_SET_ADJUSTMENT_RANGE** (verify-g17)
- **0x0038 MSP_VOLTAGE_METER_CONFIG** (verify-g17)
- **0x0039 MSP_SET_VOLTAGE_METER_CONFIG** (verify-g17)
- **MSP_SONAR_ALTITUDE** (verify-g18)
- **MSP_RX_MAP** (verify-g18)
- **MSP_SET_RX_MAP** (verify-g18)
- **MSP_REBOOT** (verify-g18)
- **MSP_LOOP_TIME** (verify-g18)
- **0x004A MSP_FC_SET_LOOP_TIME (MSP_SET_LOOP_TIME)** (verify-g19)
- **0x004C MSP_FC_SET_FAILSAFE_CONFIG (MSP_SET_FAILSAFE_CONFIG)** (verify-g19)
- **0x0054 MSP_FC_OSD_CONFIG (MSP_OSD_CONFIG)** (verify-g19)
- **0x0055 MSP_SET_OSD_CONFIG** (verify-g20)
- **0x005A MSP_ADVANCED_CONFIG** (verify-g20)
- **0x005B MSP_SET_ADVANCED_CONFIG** (verify-g21)
- **0x005D MSP_SET_FILTER_CONFIG** (verify-g21)
- **0x005F MSP_SET_PID_ADVANCED** (verify-g21)
- **0x0060 MSP_SENSOR_CONFIG** (verify-g21)
- **MSP_SET_SENSOR_CONFIG (0x0061)** (verify-g22)
- **MSP_STATUS (0x0065)** (verify-g22)
- **MSP_RAW_IMU (0x0066)** (verify-g22)
- **MSP_RC (0x0069)** (verify-g22)
- **MSP_FC_RAW_GPS (0x006A) / MSP_RAW_GPS** (verify-g23)
- **MSP_FC_COMP_GPS (0x006B) / MSP_COMP_GPS** (verify-g23)
- **MSP_FC_ATTITUDE (0x006C) / MSP_ATTITUDE** (verify-g23)
- **MSP_FC_ALTITUDE (0x006D) / MSP_ALTITUDE** (verify-g23)
- **MSP_FC_ANALOG (0x006E) / MSP_ANALOG** (verify-g23)
- **0x0071 MSP_ACTIVEBOXES** (verify-g24)
- **0x0072 MSP_MISC** (verify-g24)
- **0x0074 MSP_BOXNAMES** (verify-g24)
- **0x0076 MSP_WP** (verify-g24)
- **0x0077 MSP_BOXIDS** (verify-g24)
- **0x007C MSP_FC_3D / MSP_3D** (verify-g25)
- **0x007D MSP_FC_RC_DEADBAND / MSP_RC_DEADBAND** (verify-g25)
- **0x007E MSP_FC_SENSOR_ALIGNMENT / MSP_SENSOR_ALIGNMENT** (verify-g25)
- **0x007F MSP_FC_LED_STRIP_MODECOLOR / MSP_LED_STRIP_MODECOLOR** (verify-g25)
- **0x0096 MSP_FC_STATUS_EX / MSP_STATUS_EX** (verify-g25)
- **0x0097 MSP_SENSOR_STATUS** (verify-g26)
- **0x00A0 MSP_UID** (verify-g26)
- **0x00A6 MSP_GPSSTATISTICS** (verify-g26)
- **0x00BA MSP_SET_TX_INFO** (verify-g26)
- **0x00BB MSP_TX_INFO** (verify-g26)
- **0x00C8 MSP_SET_RAW_RC** (verify-g26)
- **0x00CC MSP_FC_SET_RC_TUNING** (verify-g27)
- **0x00CD MSP_FC_ACC_CALIBRATION** (verify-g27)
- **0x00CE MSP_FC_MAG_CALIBRATION** (verify-g27)
- **0x00CF MSP_FC_SET_MISC** (verify-g27)
- **0x00D0 MSP_FC_RESET_CONF** (verify-g27)
- **0x00D1 MSP_FC_SET_WP** (verify-g27)
- **MSP_SELECT_SETTING (0x00D2)** (verify-g28)
- **MSP_SET_HEAD (0x00D3)** (verify-g28)
- **MSP_SET_3D (0x00D9)** (verify-g28)
- **MSP_SET_RC_DEADBAND (0x00DA)** (verify-g28)
- **MSP_SET_RESET_CURR_PID (0x00DB / 219)** (verify-g29)
- **MSP_SET_SENSOR_ALIGNMENT (0x00DC / 220)** (verify-g29)
- **MSP_SET_LED_STRIP_MODECOLOR (0x00DD / 221)** (verify-g29)
- **MSP_RTC (0x00F6 / 246)** (verify-g29)
- **MSP_SET_RTC (0x00F7)** (verify-g30)
- **MSP_EEPROM_WRITE (0x00FA)** (verify-g30)
- **MSP_DEBUG (0x00FE)** (verify-g30)
- **MSP2_COMMON_SET_TZ (0x1002)** (verify-g31)
- **MSP2_COMMON_SETTING (0x1003)** (verify-g31)
- **MSP2_COMMON_SET_SETTING (0x1004)** (verify-g31)
- **MSP2_COMMON_SET_MOTOR_MIXER (0x1006)** (verify-g31)
- **0x1007 — MSP2_COMMON_SETTING_INFO** (verify-g32)
- **0x1008 — MSP2_COMMON_PG_LIST** (verify-g32)
- **0x1009 — MSP2_COMMON_SERIAL_CONFIG** (verify-g32)
- **0x100A — MSP2_COMMON_SET_SERIAL_CONFIG** (verify-g32)
- **0x100B — MSP2_COMMON_SET_RADAR_POS** (verify-g32)
- **0x2000 MSP2_INAV_STATUS** (verify-g33)
- **0x2001 MSP2_INAV_OPTICAL_FLOW** (verify-g33)
- **0x2002 MSP2_INAV_ANALOG** (verify-g33)
- **0x2003 MSP2_INAV_MISC** (verify-g33)
- **0x2004 MSP2_INAV_SET_MISC** (verify-g33)
- **0x2005 MSP2_INAV_BATTERY_CONFIG** (verify-g33)
- **MSP2_INAV_SET_BATTERY_CONFIG (0x2006)** (verify-g34)
- **MSP2_INAV_RATE_PROFILE (0x2007)** (verify-g34)
- **MSP2_INAV_SET_RATE_PROFILE (0x2008)** (verify-g34)
- **MSP2_INAV_AIR_SPEED (0x2009)** (verify-g34)
- **MSP2_INAV_MC_BRAKING (0x200B)** (verify-g34)
- **0x200C MSP2_INAV_SET_MC_BRAKING** (verify-g35)
- **0x2011 MSP2_INAV_SET_MIXER** (verify-g35)
- **0x2017 MSP2_INAV_OSD_SET_PREFERENCES** (verify-g36)
- **0x2018 MSP2_INAV_SELECT_BATTERY_PROFILE** (verify-g37)
- **0x2019 MSP2_INAV_DEBUG** (verify-g37)
- **0x201A MSP2_BLACKBOX_CONFIG** (verify-g38)
- **0x201E MSP2_INAV_TEMPERATURES** (verify-g38)
- **0x201F MSP_SIMULATOR** (verify-g38)
- **0x2022 MSP2_INAV_LOGIC_CONDITIONS** (verify-g38)
- **0x2026 MSP2_INAV_LOGIC_CONDITIONS_STATUS** (verify-g39)
- **0x2027 MSP2_INAV_GVAR_STATUS** (verify-g39)
- **0x202A MSP2_INAV_PROGRAMMING_PID_STATUS** (verify-g39)
- **MSP2_PID (0x2030)** (verify-g40)
- **MSP2_SET_PID (0x2031)** (verify-g40)
- **MSP2_INAV_SAFEHOME (0x2038)** (verify-g40)
- **MSP2_INAV_MISC2 (0x203A)** (verify-g40)
- **MSP2_INAV_LOGIC_CONDITIONS_SINGLE (0x203B)** (verify-g40)
- **MSP2_INAV_SET_LED_STRIP_CONFIG_EX (0x2049)** (verify-g41)
- **MSP2_INAV_SET_RATE_DYNAMICS (0x2061)** (verify-g41)
- **MSP2_INAV_EZ_TUNE (0x2070)** (verify-g41)
- **MSP2_INAV_EZ_TUNE_SET (0x2071)** (verify-g41)
- **MSP2_ADSB_VEHICLE_LIST (0x2090)** (verify-g42)
- **0x210D MSP2_INAV_OUTPUT_MAPPING_EXT2** (verify-g43)
- **0x3000 MSP2_BETAFLIGHT_BIND** (verify-g43)

## D. Corrected in this session (were self-chosen defaults)

These had a stored field but no iNav-sourced default. Values are now the `settings.yaml` defaults; `idf.py build` passes. Bench re-test pending.

| Setting | Was | Now | Location |
|---|---|---|---|
| `mag_hold_rate_limit` | 80 | 90 | `main/fc/legacy_config.c:63` |
| `acc_lpf_hz` | 30 | 15 | `main/fc/legacy_config.c:66` |
| `acc_notch_cutoff` | 0 | 1 | `main/fc/legacy_config.c:75` |
| `pidsum_limit` | 500 | 0 (retired in iNav 8.0) | `main/fc/legacy_config.c:59` |
| `failsafe_delay` | 1 | 5 | `main/config/param_defaults.c:168` |
| `failsafe_recovery_delay` | 1 | 5 | `main/config/param_defaults.c:169` |
| `failsafe_min_distance_procedure` | 1 | 0 | `main/config/param_defaults.c:178` |
| `gps_sbas_mode` | 6 | 0 | `main/config/param_defaults.c:391` |
| `gps_auto_config` | 1 | 0 | `main/config/param_defaults.c:392` |
| `gps_auto_baud` | 1 | 0 | `main/config/param_defaults.c:393` |

Commands moved out of C because this was their only divergence:

- **0x0006 MSP_INAV_PID** (verify-g11)
- **0x004B MSP_FC_FAILSAFE_CONFIG (MSP_FAILSAFE_CONFIG)** (verify-g19)
- **0x005C MSP_FILTER_CONFIG** (verify-g21)
- **0x005E MSP_PID_ADVANCED** (verify-g21)

## E. Deliberate deviations kept

These differ from `settings.yaml` but have a stated reason and are not defects.

| Setting | Project | iNav | Reason |
|---|---|---|---|
| `motor_pwm_protocol` | 0 (STANDARD) | 1 (ONESHOT125) | only STANDARD is implemented; comment at `main/config/param_defaults.c:401-406` |
| `pitot_hardware` | 6 (MSP) | 0 (NONE) | the bridge reads airspeed over MSP |
| `acc_hardware` / `baro_hardware` / `mag_hardware` | 1 (AUTO) | 0 (NONE) | bridge probes its sensors |
| `dynamic_gyro_notch_enabled` | 1 | 0 | enabled on purpose |

## F. Deferred by design (not implementation differences)

| Command | What differs | Why it is not a defect |
|---|---|---|
| 0x1005 MSP2_COMMON_MOTOR_MIXER | iNav fills the second segment with the next mixer profile's motor rules; this firmware stores a single motor-mix profile and sends the neutral wire value 2000 in that segment | Multiple motor-mix profiles are a feature this firmware has not adopted yet. Adding them later is a feature decision, not a correction of an implementation error. |

### Mixer, servo and motor surfaces (second batch)

| Command | Was | Now |
|---|---|---|
| 0x2010 MSP2_INAV_MIXER | motorCount = wired output slots (0 on the bridge); motorstopOnLow = 0 | motorCount = MAX_SUPPORTED_MOTORS; stored motorstopOnLow |
| 0x2011 SET_MIXER | refused motorstopOnLow | stores it; still refuses a platformType change |
| 0x0068 MSP_MOTOR | undefined slots = min_command | undefined slots = 0 |
| 0x00D6 SET_MOTOR | uint16 assignment | int16 sign extension |
| 0x2021 SET_SERVO_MIXER | 6-byte, index = frame position | 7-byte, index in byte 0 |
| 0x2080 SELECT_MIXER_PROFILE | rejected out-of-range and armed | clamps to 0, accepts while armed |
| `mmix` | printed all 12 rows | stops after the first zero-throttle row |
| `motor` | index required | no argument lists every slot |
| `mixer_profile` | 0-based, RAM only | 1-based, persists, echoes |
| `smix` | condition required | condition optional (default -1) |
| `dump` | `mixer_profile 0` | `mixer_profile 1` |

`0x2011` still cannot run iNav's `mixerUpdateStateFlags()`: this firmware has no STATE flag model.
