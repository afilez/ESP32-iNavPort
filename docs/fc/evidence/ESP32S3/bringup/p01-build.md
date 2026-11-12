# ESP32-S3 / P0.1 build bring-up

Date: 2026-11-10
Target: **FC_S3_GY87** (ESP32-S3 SuperMini, ESP32-S3FH4R2-class: 4 MiB flash,
2 MiB quad PSRAM, 240 MHz)
Input revision: working tree of 2026-11-10; this record covers the wiring and
the build only.

## Build

S3 build:

```
idf.py -B build_s3 -D SDKCONFIG=sdkconfig.fc_s3_gy87 build
```

Exit 0. Produced `build_s3/sensor_converter.bin` = **577120 bytes**
(`0x8ce60`).

S3 configuration confirmed in `sdkconfig.fc_s3_gy87`:

| Symbol | Value |
|---|---|
| `CONFIG_IDF_TARGET` | `"esp32s3"` |
| `CONFIG_IDF_TARGET_ESP32S3` | `y` |
| `CONFIG_ESPTOOLPY_FLASHSIZE_4MB` | `y` |
| `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240` | `y` |
| `CONFIG_FREERTOS_HZ` | `1000` |
| `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG` | `y` |
| `CONFIG_SPIRAM` | not set (`n`) |
| `CONFIG_ULP_COPROC_ENABLED` | not set (`n`) |
| `CONFIG_TARGET_FC_S3_GY87` | `y` |

C6 regression:

```
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 build
```

Exit 0. Produced `build_fc/sensor_converter.bin` = **598448 bytes**
(`0x921b0`). The size is unchanged from the pre-dual-core wiring build.

Host tests: **89/89 passed**
(`cmake -S test -B test/build && cmake --build test/build -j &&
(cd test/build && ctest --output-on-failure)`).

## Scheduler placement

- S3 uses `esp32s3/sched_dual.c` (341 lines).
- C6 keeps `main/sched/scheduler.c` (187 lines).
- `nm build_s3/esp-idf/main/libmain.a | grep 'T scheduler'` shows exactly one
  `schedulerTick` and all 9 scheduler symbols.

Dual-core split:

- Only the task named `control` runs on core 1.
- All other tasks run on core 0.
- Core 0 shard rate is 1000 Hz, driven by `ibus-service`.
- Core 1 shard rate is 100 Hz, driven by `control`.

## Additional platform file

`esp32s3/hal_boot_record.c` (137 lines) was copied from the C6 implementation to
satisfy the linker. It is pure NVS and platform-independent.

New untracked files at the time of writing:

- `esp32s3/hal_boot_record.c`
- `esp32s3/sched_dual.c`

`build_s3/` was added to `.gitignore`.

## Pin and port binding

| Link | Protocol | Pins | Rate |
|---|---|---|---|
| UART0 | CRSF receiver | TX GPIO43, RX GPIO44 | 420000 |
| UART1 | GNSS | TX GPIO3, RX GPIO4 | 9600 |
| I2C | GY-87 IMU / baro / compass | SCL GPIO5, SDA GPIO6 | 400 kHz |
| UART2 | MSP airspeed | TX GPIO7, RX GPIO8 | 115200 |
| PWM 0..6 | Actuator output | GPIO9, 10, 11, 12, 13, 1, 2 | 50 Hz |
| WS2812 | Onboard strip | GPIO48 | — |

No discrete status LED. No LP UART on S3.

## Not flashed / runtime unverified

Nothing was flashed and no serial port was opened. The following are
**not verified**:

- boot
- console output
- NVS read/write
- 500 Hz periodic counter
- CRSF / GNSS / MSP / I2C / PWM / WS2812 behaviour
- dual-core timing
- watchdog behaviour

This record asserts only that the S3 and C6 builds and the host test suite
succeed. It does not assert that the S3 firmware boots or passes any runtime
or HAL self-test.
