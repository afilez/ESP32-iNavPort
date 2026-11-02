# G7 / MSP_MOTOR real outputs (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v1 host probe, `$M<` framing: `MSP_MOTOR`.

## Output

```text
MSP_MOTOR:             len=16  eight u16, all 1000 us (= min_command)
```

## Verdict

(b) met: `MSP_MOTOR` returns 16 bytes (eight channels), all at `min_command`
(1000 us).
