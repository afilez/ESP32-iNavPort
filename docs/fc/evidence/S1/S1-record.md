# S1 / MPU6050

Produced: `main/sensors/mpu6050.h/.c`, `test/spec/test_mpu6050.c`
Build: host and `idf.py build` exit 0
Tests: 5 passed
- correct WHO_AM_I detects, wrong ID fails and increments the counter
- burst decode: 0x4000 / -0x4000 / 0x7FFF and gyro extremes map to the
  documented Q15 values, temperature 0 raw -> 36.53 C
- read timeout returns false, leaves the caller struct untouched
- read before init fails

Deviation: the mock injects a timeout instead of a 12-of-14 byte burst; the
observable contract (false, unchanged output, error counter) is identical.
HIL: not executed; the I2C scan found no device on either pin pair.
Next: HIL sample with the board level at (0,0,+1 g).

## HIL update (2026-10-22, after rewiring)

Bus on GPIO20 (SDA) / GPIO19 (SCL), 400 kHz. The first wiring had an unstable
supply: `0x08` phantom ACKs, intermittent reads, `PWR_MGMT_1` back at 0x40.
After fixing power and ground:

```
found=1 [0x68] mpu=1
whoami=0x68
pwr_mgmt_1=0x01
imu ax=632 ay=-2005 az=-636 gx=-55 gy=20 gz=-13 t=3268
```

MSP on the same board:

- `MSP_STATUS` sensor mask = 0x0001, 0 i2c errors, cycle 2000 us.
- `MSP_RAW_IMU` payload: ax=623, ay=-2005, az=-635, gx=-55, gy=20, gz=-10,
  mag = 0/0/0.
- `MSP_ATTITUDE` still 0/0/0 (M3/M4 not implemented).

The vector is not level: |a| ~ 1.07 g with most of gravity on Y. Either the
module is mounted on its side or the body-axis mapping needs a bench check;
this is a mounting question, not a decode error.

## Superseding observation (2026-10-23)

The earlier "I2C scan found no device on either pin pair" note described the
first wiring. On the current board the MPU6050 answers at `0x68` and streams
without errors. The GY-87 auxiliary-bus question was measured on the same bus:

```
MPU6050 INT_PIN_CFG pre=0x02 post=0x02
i2cscan
0x68: FB 79 7E 10
i2cscan: 1 device(s)
```

`INT_PIN_CFG (0x37)` was also driven to `0x00` and read back as `0x00`; the
scan stayed at one device in both states. 100 kHz gave the same result. No
barometer or magnetometer address appeared. Details and raw captures:
`docs/fc/evidence/integration/gy87-bus.md`.
