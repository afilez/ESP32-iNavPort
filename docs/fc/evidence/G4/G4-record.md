# G4 / MSP_MIXER and MSP_SET_MIXER (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v1 host probe, `$M<` framing: `MSP_MIXER`; then `MSP_SET_MIXER` with a
1-byte payload (value 3); then `MSP_SET_MIXER` with an empty payload.

## Output

```text
MSP_MIXER: len=1 value 3
MSP_SET_MIXER dataSize=1 value=3 → accepted (empty reply)
MSP_SET_MIXER dataSize=0         → no reply (rejected)
```

## Verdict

(b) met: `MSP_MIXER` returns 3; the 1-byte write is accepted and the 0-byte
write is rejected.
