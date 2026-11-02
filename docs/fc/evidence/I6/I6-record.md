# I6 / i2cread (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

CLI is entered with a leading `#`. `i2cscan`; then `i2cread 0x68 0x75`; then
`i2cread 0x1E 0x0A`.

## Output

```text
0x2C: 80 00 00 00
0x68: 85 7F 81 30
0x77: 00 00 00 00
i2cscan: 3 device(s)
i2cread 0x68 0x75 → i2cread: 0x68 [0x75] = 0x68
i2cread 0x1E 0x0A → i2cread: 0x1E [0x0A] failed
```

## Verdict

(b) met: `i2cread 0x68 0x75` returns 0x68, the MPU6050 id the `sensors` table
reports. `i2cscan` sees three devices; 0x1E does not answer.
