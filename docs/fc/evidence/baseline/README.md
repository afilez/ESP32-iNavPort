# Baseline snapshot (before L0)

Captured 2026-10-22 on the default target `ESP32C6_LP_MSP_CRSF_IBUS_PWM`,
ESP-IDF v5.5.6, ESP32-C6 rev v0.2.

| File | Source |
|---|---|
| `idf-size.txt` | `idf.py size` |
| `stm32-size.txt` | `arm-none-eabi-size stm32f401/build/sensor_converter.elf` |
| `ctest.txt` | `ctest` in `test/build` (6 binaries) |
| `boot.log` | `idf.py -p /dev/ttyACM0 flash monitor`, ANSI colour codes preserved |

Reference values:

- IDF image: 226206 bytes (`.bin` 0x37500).
- STM32: text 11476, data 2140, bss 648.
- Host tests: 6/6 passed.
- Boot ends with `TARGET: ESP32C6_LP_MSP_CRSF_IBUS_PWM`.

A later size or boot difference is reported, not silently accepted.
