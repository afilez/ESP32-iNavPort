# MAG bench capture, 2026-11-12, post-flash v31

Evidence taken after flashing the v31 raw `magzero`/`maggain` image to the
C6 board. Read-only commands plus reversible RAM-only alignment changes and a
temporary signed parameter write that was restored and re-saved.

## Flash record

```
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 -p /dev/ttyACM0 flash
Wrote 604320 bytes (322221 compressed) at 0x00010000
Hash of data verified.
Leaving... Hard resetting via RTS pin... Done
```

App image: `sensor_converter.bin` `0x938a0` bytes.

## Board state after the v30 -> v31 migration

CLI, immediately after boot:

```
get magzero
magzero_x = 0        Allowed range: -32768 - 32767
magzero_y = 0        Allowed range: -32768 - 32767
magzero_z = 0        Allowed range: -32768 - 32767

get maggain
maggain_x = 1024     Allowed range: 1 - 32767
maggain_y = 1024     Allowed range: 1 - 32767
maggain_z = 1024     Allowed range: 1 - 32767

get mag_scale  -> ### ERROR: Invalid name
get mag_ofs    -> ### ERROR: Invalid name
get align_mag  -> align_mag = DEFAULT (roll/pitch/yaw 0)
```

The old Q15 MAG rows are dropped by the migration, the new rows are neutral,
and `align_mag` survives. This is the v31 migration running on the real NVS
blob that previously held the v30 surface.

## Raw, physical, and the Configurator division

```
sensors
mag  QMC5883L  0x0D  0xFF  ok  yes  0  7  mag -16843 11119 -5439 raw -1542 1018 -498
```

Hand calculation for the QMC5883L (3000 LSB/G):

| axis | raw | `raw*32768/3000` | reported physical | delta |
|---|---|---|---|---|
| x | -1542 | -16843 | -16843 | 0 |
| y | 1018 | 11119 | 11119 | 0 |
| z | -498 | -5439 | -5439 | 0 |

`|B| = sqrt(1542^2+1018^2+498^2)/3000 = 0.619 G`, inside the T11 window
0.25-0.65 G. The Configurator divides the MSP wire value by 1090:
`physical/32768 = -0.514 / 0.339 / -0.166 G`, and the wire values below give
the same numbers after `/1090`.

## MSP_RAW_IMU (cmd 102) and MSP_CALIBRATION_DATA (cmd 14)

```
MSP_RAW_IMU payload 2500e2ff2702fcff00000000d0fd720148ff
  accel (36, -30, 551)  gyro (-4, 0, 0)  mag (-560, 370, -184)

MSP_CALIBRATION_DATA payload 00 0000 0000 0000 1000 1000 1000 0000 0000 0000 0000 0400 0400 0400
  facemask 0x00, accel zero (0,0,0), accel gain (4096,4096,4096)
  magzero (0,0,0), opflow 0, maggain (1024,1024,1024)
```

The MAG wire triple equals `round(physical*1090/32768)` for x and y exactly
(`-16843*1090/32768 = -560`, `11119*1090/32768 = 370`); z differs by a few
counts because the CLI and MSP samples are taken about a second apart in a
slowly drifting field (`-5439*1090/32768 = -181` vs observed -184). The
calibration reply carries the raw values verbatim, so Configurator sees
physical gauss and raw `magZero`/`magGain`.

## MSP2_COMMON_SETTING_INFO (0x1007)

```
maggain_x: pg=40 type=3 (I16) min=1     max=32767 inav_index=149 value=1024 (2 bytes)
maggain_z: pg=40 type=3 (I16) min=1     max=32767 inav_index=151 value=1024 (2 bytes)
magzero_x: pg=40 type=3 (I16) min=-32768 max=32767 inav_index=146 value=0    (2 bytes)
magzero_z: pg=40 type=3 (I16) min=-32768 max=32767 inav_index=148 value=0    (2 bytes)
mag_declination: pg=2031 type=4 (U32) min=-18000 max=18000 inav_index=131 value=0 (4 bytes)
```

The internal `PARAM_I16` type is reported as MSP type 3 with a 2-byte payload,
and the group-40 membership and iNav indices are the designed ones.

## Signed round-trip, gain rejection, and persistence

```
write magzero_x = -1234 via MSP2_COMMON_SET_SETTING -> reply success
readback                                            -> -1234
write maggain_x = 0                                 -> reply MSP error
readback maggain_x                                  -> 1024 (unchanged)
CLI save -> "Saving" -> "Rebooting" (SW_CPU reset)
after reboot magzero_x                              -> -1234 (persisted)
restore magzero_x = 0 + save
after reboot magzero_x                              -> 0
```

This exercises the signed I16 wire path, the gain lower bound on the wire, and
a full v31 NVS write/read cycle. The board is left at neutral MAG
(`magzero 0/0/0`, `maggain 1024/1024/1024`) and `align_mag = DEFAULT`.

## Mount behaviour: physical view

Changing `align_mag` at runtime and reading `sensors` in the same CLI session:

| `align_mag` | physical | raw |
|---|---|---|
| DEFAULT | -16930, 11065, -5713 | -1550, 1013, -523 |
| CW90 | 11152, 16843, -5418 | -1542, 1021, -496 |
| CW270 | -11097, -16952, -5581 | -1552, 1016, -511 |
| DEFAULT (restored) | -17007, 11152, -5549 | -1557, 1021, -508 |

CW90 maps `(x, y) -> (y, -x)` and CW270 maps `(x, y) -> (-y, x)`, matching
iNav `applySensorAlignment()` exactly. The mount is applied once to the
physical view.

## Mount behaviour: attitude and fixed wrong heading

The CLI deliberately reboots on exit:

```
Leaving CLI mode, unsaved changes lost.
RebootingESP-ROM:esp32c6-20220919
rst:0xc (SW_CPU)
```

so a `set align_mag` made in the CLI is discarded before the heading can be
observed, which is why an earlier CLI-based attempt showed the heading return
to the same value. The alignment was therefore changed through
`MSP_SET_SENSOR_ALIGNMENT` (cmd 220, 4-byte payload, RAM only) on one
continuously open port:

```
DEFAULT yaw (decideg) : 149 149 149 149 149 149 149 149
set align_mag = CW90   -> success
CW90 yaw              : 140 109 87 73 64 60 57 56 55 54 54 54 54 55 55 55
set align_mag = DEFAULT -> success
DEFAULT yaw           : 64 94 116 129 138 142 145 147 147 148 148 148 148 149 149
```

CW90 holds a fixed offset of about -94 degrees (149 -> 55) and does not decay
back over the 30 s window; restoring the alignment returns the heading to 149.
No parameter is written by the attitude path (the change was made explicitly
through MSP, and nothing was saved). This is the "wrong mounting stays fixed
wrong" behaviour, with no auto-correction.

## Not covered here

- The Configurator MAG calibration through all axes is still a manual step.
  Its persisted result must be read back from `magzero`/`maggain` and checked
  against the physical line as above.
- Three headings and two tilts with Configurator gauss readout.
- `MSP_SET_CALIBRATION_DATA` write semantics are pinned by host tests; the
  bench capture above only reads `MSP_CALIBRATION_DATA`.
