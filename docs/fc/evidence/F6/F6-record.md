# F6 / MSP2_INAV_MIXER motor count (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v2 host probe, `$X<` / `$X>` framing, CRC-8/DVB-S2: `MSP2_INAV_MIXER`
(0x2010).

## Output

```text
MSP2_INAV_MIXER:       cmd=0x2010 len=9   byte7 = 12
```

## Verdict

(b) met: byte 7 of the 9-byte reply is 12, the real motor count.
