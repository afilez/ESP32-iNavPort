# FAILSAFE / 2026-11-13 final integration smoke

Input revision: `4b21a82-dirty`
Target: `FC_C6_GY87`
Board: ESP32-C6FH4, `/dev/ttyACM0`

## Build and flash

- Host: **98/98 tests passed**.
- `idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build`: pass,
  `sensor_converter.bin` 0x99300.
- `idf.py -p /dev/ttyACM0 flash`: pass.
- Boot: `FW: INAV/FC_C6_GY87 8.0.0`, reset reason `usb`.

## Live readback

```
servo_lpf_hz = 20 (0..400)
nav_position_timeout = 5 (0..10)
i2cscan: 0x0D, 0x68, 0x77; i2cscan: 3 device(s)
```

`i2cscan` returned before the scan output; the scan ran in housekeeping.

## Failsafe smoke

HIL injection (`MSP_SIMULATOR` flags 0x09 + `MSP_SET_RAW_RC`, 12 channels,
AETR; arm index 8, failsafe index 10) with saved `failsafe_procedure=0`
(AUTO_LANDING) and `failsafe_off_delay=1`:

- ARM high: `MSP2_INAV_STATUS` armingFlags `0x00000004`, box mask `0x01`.
- FAILSAFE high: armingFlags `0x00010080` (BOXFAILSAFE | FAILSAFE_SYSTEM,
  ARMED clear), box mask `0x81` (ARM + FAILSAFE in the active-list order).
- This confirms the phase machine reached LANDED/disarmed and
  `FAILSAFE_MODE`/the MSP box packer agree.

## Remaining verification

- Real receiver cable loss, RTH with GNSS/home, and Configurator icon.
- `NAV_ALTHOLD`, programming PID runtime, and full control parity are not
  claimed by this smoke.
