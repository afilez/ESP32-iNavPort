# MAG pre-flash board capture, 2026-11-12

Read-only serial evidence taken before flashing the v31 raw `magzero`/`maggain`
firmware. Nothing was written to the board: no parameter was set, no `save`
was issued, and no image was flashed.

## Environment

| Item | Value |
|---|---|
| Port | `/dev/ttyACM0` (USB Serial/JTAG console) |
| Baud | 115200 |
| Console entry | `#` |
| Firmware identity | `INAV/FC_C6_GY87 8.0.0 2026-01-01 / 00:00:00 (test)` |
| Uptime at capture | 13 s |

Commands issued: `version`, `sensors`, `status`, `get mag_hardware`,
`get align_mag`, `get magzero`, `get maggain`, `get mag_scale`, `get mag_ofs`.

## Capture

```
# get mag_hardware
mag_hardware = AUTO
Allowed values: NONE, AUTO, HMC5883, AK8975, MAG3110, AK8963, IST8310,
QMC5883, MPU9250, IST8308, LIS3MDL, MSP, RM3100, VCM5883, MLX90393, FAKE

# get align_mag
align_mag = DEFAULT
align_mag_roll = 0
align_mag_pitch = 0
align_mag_yaw = 0

# get magzero
### ERROR: Invalid name

# get maggain
maggain_x = 1024
Allowed range: -32768 - 32767
maggain_y = 1024
Allowed range: -32768 - 32767
maggain_z = 1024
Allowed range: -32768 - 32767

# get mag_scale
### ERROR: mag_scale is internal, use maggain_x/y/z

# get mag_ofs
mag_ofs_x = 0.000000
Allowed range: -1.000000 - 0.999969
mag_ofs_y = 0.000000
Allowed range: -1.000000 - 0.999969
mag_ofs_z = 0.000000
Allowed range: -1.000000 - 0.999969

# sensors
Device  Part       Addr  Id    Status      Present Errors Age(ms)  Data
IMU     MPU6050    0x68  0x68  ok          yes          0       6  accel 145 -115 2205 gyro -69 -6 6
baro    BMP085     0x77  0x55  ok          yes          0      28  pressure 109072 Pa temp 23610 cC
mag     QMC5883L   0x0D  0xFF  ok          yes          0      14  mag -17007 11119 -5603
IMU samples: 2163
IMU max gap: 8160 us, frozen: no
```

## Interpretation

- The flashed image is the **pre-v31** firmware. The CLI still exposes the
  `mag_ofs_*`/`mag_scale_*` surface, `maggain_*` is only an alias, and
  `magzero_*` does not exist. The v31 raw surface is therefore not on the
  board and Task 4 (T11) cannot be evaluated against it yet.
- Detected magnetometer: **QMC5883L at 0x0D**, id register `0xFF`
  (3000 LSB/G, 8 G range). The part is healthy and producing samples.
- Magnetometer calibration is **neutral on this boot**: `align_mag = DEFAULT`,
  `maggain = 1024/1024/1024`, `mag_ofs = 0/0/0`. The old Context values
  (`maggain 5448/7974/8560`, non-zero `mag_ofs`) are not present, so the
  Configurator/G readings in `mag-bench-2026-11-11.md` no longer describe the
  current NVS state.
- Physical conversion of the old Q15 snapshot for this part:
  `mag = -17007 11119 -5603` -> `-0.519 / 0.339 / -0.171 G`,
  `|B| = 0.645 G`. The v31 firmware will report the same field through
  `sensorBusGetMagPhysical()` as
  `q15FromRat(raw - magzero, 3000)` with `magzero = 0`.

## Not T11 evidence

This capture proves what is on the board and that the new surface is absent.
It does not satisfy T11, which requires: flash the v31 image, run the
Configurator MAG calibration through all axes, and capture
`(raw - magzero)/LSB`, physical gauss, Configurator gauss,
`MSP_CALIBRATION_DATA`, three headings/tilts, the fixed offset from a wrong
`align_mag`, and reboot persistence.

## Post-flash capture checklist

1. Flash the C6 v31 image; confirm `version`.
2. `get magzero` / `get maggain` -> expect `0/0/0` and `1024/1024/1024`.
3. `sensors` -> record the new `mag <physical> raw <raw>` line. Compute
   `(raw - magzero)/3000` by hand and confirm it equals the physical triple
   within `1/1090 G`.
4. Run Configurator MAG calibration through all axes. Record the persisted
   `magzero`/`maggain`.
5. Read `MSP_CALIBRATION_DATA`; the mag zero/gain fields must equal the
   persisted values.
6. Three headings and two tilts: Configurator gauss must match the hand
   calculation within `1/1090 G`.
7. Set a deliberately wrong `align_mag` (for example CW90 for a chip that is
   aligned): the heading must be wrong by a fixed 90 degrees and stay fixed.
   Restore the correct value and confirm the offset disappears.
8. Reboot and confirm `magzero`/`maggain` persist and Configurator still
   matches.
