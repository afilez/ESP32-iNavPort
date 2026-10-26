# S2 / BMP180

Produced: `main/sensors/bmp180.h/.c`, `test/spec/test_bmp180.c`
Build: host and `idf.py build` exit 0
Tests: 6 passed
- datasheet calibration words with UT=27898, UP=23843 give 69964 Pa and
  15.00 C within 1 Pa / 1 centi-degree
- first cycle uses oss=0, the next cycle waits for oss=2
- early poll emits nothing; poll after 9 ms abandons the cycle, increments the
  error counter and returns to IDLE
- wrong chip ID 0x56 fails init; probe NACK fails init

Note: the pressure register is 3 bytes left-aligned by (8-oss); the test writes
`up << 8` for oss=0 and `up << 6` for oss=2.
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

No address in `0x08..0x77` other than `0x68` acknowledged, so `0x77` is not
present and no BMP180/BMP280/BME280 chip ID could be read. 100 kHz produced
the same scan. Raw captures: `docs/fc/evidence/integration/gy87-bus.md`.
