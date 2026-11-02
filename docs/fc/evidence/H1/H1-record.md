# H1 / HAL I2C

Produced: `hw/hal_i2c.h`, `esp32c6/hal_i2c.c`, `test/spec/mocks/mock_i2c.h/.c`
Build: `idf.py build` -> exit 0
Tests: exercised by `test_mpu6050`, `test_bmp180`, `test_mag` through the mock
Board: `bench/i2c_probe` scanned 0x08..0x77 on GPIO21/22 and GPIO10/11; no
device ACKed, so the ESP-IDF transfer path has not seen a real peripheral yet.
Next: re-run the probe when the GY-87 is wired; then record found addresses.
Open questions: none.

---

## 2026-11-02 bench record — FC full-alignment H1 (LED strip / status LED)

This directory holds two records: the original HAL I2C record above and the
full-alignment H1 task below (the two plans reuse the H1 id).

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

Command: CLI entered with a leading `#`; `resource`.

Output:

```text
A00: SERVO1 OUT
A01: SERVO2 OUT
A02: SERVO3 OUT
A03: SERVO4 OUT
A04: SERIAL4 UART RX
A05: SERVO5 OUT
A06: SERIAL2 UART TX
A07: SERIAL2 UART RX
A08: LED STRIP 
A15: STATUS LED 
A16: SERIAL1 UART TX
A17: SERIAL1 UART RX
A19: I2C1 SCL
A20: I2C1 SDA
```

No `!CONFLICT` anywhere. Both LED claims render with the trailing space and no
index suffix.

Verdict: (b) met. A08 is `LED STRIP`, A15 is `STATUS LED`, and the two claims
do not conflict with any UART, servo or I2C resource.
