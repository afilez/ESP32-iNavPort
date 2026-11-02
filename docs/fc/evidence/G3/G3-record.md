# G3 / MSP2_COMMON_MOTOR_MIXER (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v2 host probe, `$X<` / `$X>` framing, CRC-8/DVB-S2: read
`MSP2_INAV_MIXER` (0x2010), read `MSP2_COMMON_MOTOR_MIXER` (0x1005), write
`MSP2_COMMON_SET_MOTOR_MIXER` (0x1006) with a 9-byte request, read back, then
restore.

## Output

```text
MSP2_INAV_MIXER            cmd=0x2010 len=9   byte7 = 12
MSP2_COMMON_MOTOR_MIXER    cmd=0x1005 len=192 second 96-byte segment all zero
                           motor 0 wires [2000,2000,2000,2000]
MSP2_COMMON_SET_MOTOR_MIXER cmd=0x1006 9-byte request → empty reply, accepted
                           read back motor 0 wires [3500,2000,2000,2000]
                           (3500 ↔ 98304 Q16.16 round trip), then restored to [2000 x4]
```

## Verdict

(b) met: the 192-byte read and the 9-byte write round trip. The second
96-byte segment is all zero; motor 0 wires take the written value and are
restored.
