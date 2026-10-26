# H1 / HAL I2C

Produced: `hw/hal_i2c.h`, `esp32c6/hal_i2c.c`, `test/spec/mocks/mock_i2c.h/.c`
Build: `idf.py build` -> exit 0
Tests: exercised by `test_mpu6050`, `test_bmp180`, `test_mag` through the mock
Board: `bench/i2c_probe` scanned 0x08..0x77 on GPIO21/22 and GPIO10/11; no
device ACKed, so the ESP-IDF transfer path has not seen a real peripheral yet.
Next: re-run the probe when the GY-87 is wired; then record found addresses.
Open questions: none.
