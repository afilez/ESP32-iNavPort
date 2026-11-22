> Historical record. Superseded; not a current source.

# Bench Hardware Issues

Recorded: 2026-10-28
Target: `FC_C6_GY87`

## Summary

| ID | Area | Observed | Severity |
|---|---|---|---|
| HW-001 | I2C bus | `i2cscan` finds an unidentified device at `0x2C` in addition to the known `0x68` and `0x77`. | Medium |

## Details

### HW-001 — unidentified I2C device at 0x2C

CLI capture:

```
# i2cscan
0x2C: 80 00 00 00
0x68: 85 7F 81 30
0x77: 00 00 00 00
i2cscan: 3 device(s)
```

Known devices on this bench: MPU6050 at `0x68`, BMP180 at `0x77`.
`0x2C` has not been identified. Do not assume it is a supported sensor and do
not add a driver merely from this address; first identify the part from the
board/module and read its WHO_AM_I/ID register with a targeted transaction.

Open questions:
- Which physical device/module owns `0x2C`?
- Is it present on the same GY-87 module or an additional board?
- Does `0x2C` respond consistently across resets and bus speeds?

No code change is recorded for this issue.
