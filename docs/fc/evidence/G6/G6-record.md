# G6 / MSP_SET_FEATURE (bench)

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

## Command

MSP v1 host probe, `$M<` framing: `MSP_SET_FEATURE` with mask `0x00010000`,
then `MSP_FEATURE`; then `MSP_SET_FEATURE` with mask 0, then `MSP_FEATURE`.

## Output

```text
MSP_SET_FEATURE mask=0x00010000  → accepted; MSP_FEATURE reads 0x10010400
MSP_SET_FEATURE mask=0           → accepted; MSP_FEATURE reads 0x10000400
```

## Verdict

(b) met: clear-then-set works. Bit 16 is set by the first write and cleared by
the second; both writes are accepted and the read reflects each state.
