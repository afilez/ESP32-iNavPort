# S3 / magnetometer

Produced: `main/sensors/mag.h/.c`, `qmc5883l.h/.c`, `hmc5883l.h/.c`,
`test/spec/test_mag.c`
Build: host and `idf.py build` exit 0
Tests: 5 passed
- QMC5883L at 0x0D decodes 6 LE bytes and normalises with 24000 LSB/G
- HMC5883L at 0x1E decodes the X/Z/Y byte order and normalises with 1417 LSB/G
- NACK at 0x0D falls back to 0x1E without aborting init
- neither device: init false, type NONE, read false
- read timeout keeps the previous sample and the detected type

Axis mapping: x and y as wired, z negated because both chips report z up while
the body frame is z down. This matches `02` §3.3 but needs a bench check.
HIL: not executed; no device ACKed on the bus.

## Superseding observation (2026-10-23)

The earlier `HIL: not executed; no device ACKed on the bus` claim is superseded
by a measurement on the assembled GY-87 board. The host bus is healthy: the
MPU6050 answers at `0x68`. `INT_PIN_CFG (0x37)` was set to `BYPASS_EN` and
verified `pre=0x02 post=0x02`, and separately driven to `0x00` and verified
`0x00`; both states scanned identically:

```
i2cscan
0x68: FB 79 7E 10
i2cscan: 1 device(s)
```

Neither `0x0D` (QMC5883L) nor `0x1E` (HMC5883L) acknowledged, so neither chip
ID could be read and the fallback order is unchanged. 100 kHz produced the
same scan. Raw captures: `docs/fc/evidence/integration/gy87-bus.md`.
