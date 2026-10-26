# Console / MSP / CLI HIL

Board: ESP32-C6 rev v0.2, `/dev/ttyACM0` USB Serial/JTAG
Firmware: `build_fc/sensor_converter.bin` (0x2f700, FC_GY87)
Date: 2026-10-22

Requests are MSPv1 `$M<` frames sent with pyserial at 115200; the console
driver ignores the baud rate.

| Command | Reply (hex) | Decode |
|---|---|---|
| MSP_API_VERSION (1) | `244d3e030100020505` | protocol 0, API 2.5 |
| MSP_FC_VARIANT (2) | `244d3e040253494e5604` | `SINV` |
| MSP_FC_VERSION (3) | `244d3e030300010001` | 0.1.0 |
| MSP_BOARD_INFO (4) | `244d3e060447593837010012` | `GY87`, hw rev 1 |
| MSP_STATUS (101) | `244d3e0b65d007000000000000000000b9` | cycle 2000 us, 0 i2c errors, sensor mask 0, flags 0, profile 0 |
| MSP_ATTITUDE (108) | `244d3e066c0000000000006a` | 0 / 0 / 0 (no attitude source yet) |
| MSP_RAW_IMU (102) | `244d3e126600...0074` | nine zero int16 (no IMU detected on I2C) |

Back-to-back frames in one write produced all three replies without loss.

CLI on the same port:

```
#\r\nversion\r\nexit\r\n
-> \r\nCLI\r\n# SINV 0.1.0\r\n# \r\nleaving CLI\r\n
```

Known limits:
- `MSP_FC_VARIANT` reports `SINV`. iNav Configurator may require `INAV`; that
  is a one-line change in P1 and was not made without approval.
- `MSP_STATUS` sensor mask is 0 because the I2C scan found no MPU6050. Once the
  GY-87 is wired, `fc_main` polls it at 100 Hz and the mask becomes 0x0001.
- Attitude is zeros until M3/M4 exist.

## iNav CLI (P2a/P2b, C1/C2)

Entry, banner and prompt observed on the board:

```
#  ->  \r\nEntering CLI Mode, type 'exit' to return, or 'help'\r\n\r\n# 
```

| Command | Observed |
|---|---|
| `version` | `SINV/FC_GY87 0.1.0 2026-01-01 / 00:00:00 (test)` + `GCC-test` |
| `get att_kp` | `att_kp = 32768` + `Allowed range: -2147483648 - 2147483647` |
| `set att_yaw_ref = 100` | `att_yaw_ref set to 100` |
| `diff` | `# version` block, `# master`, `set att_yaw_ref = 100`, `# save configuration` + `save` |
| `save` | `Saving` + `Rebooting` |
| `defaults` | `Resetting to defaults` + `Rebooting` |

Persistence: `att_yaw_ref = 100` survived the reboot caused by `save`;
`defaults` + `save` restored `0`. MSP still answers after reboot
(`$M> 03 01 00 02 05`).

Known limits:
- `version` date/time/hash are build placeholders (`2026-01-01`, `00:00:00`,
  `test`, `GCC-test`), not real build metadata.
- Commands without a data model return the iNav error string; they are not
  silent successes.
