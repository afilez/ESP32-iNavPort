# G2 / MSP_STATUS real values (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v1 host probe, `$M<` framing: `MSP_STATUS`.

## Output

```text
MSP_STATUS:            len=11  bytes cd 31 00 00 01 00 00 00 00 00 00
```

Decoded: cycleTime = 0x31cd = 12749 us, i2c 0, sensorStatus 1, flags 0,
profile 0.

## Verdict

(b) met: `MSP_STATUS` carries a real cycle time of 12749 us.
