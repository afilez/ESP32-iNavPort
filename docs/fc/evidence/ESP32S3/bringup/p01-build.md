# ESP32-S3 / P0.1 build bring-up

Date: 2026-11-10
Target: **FC_S3_GY87** (ESP32-S3 SuperMini, ESP32-S3FH4R2-class: 4 MiB flash,
2 MiB quad PSRAM, 240 MHz)
Input revision: working tree of 2026-11-10; this record covers the wiring and
the build only.

> **2026-11-19 update:** the S3 target was flashed and booted to the CLI at
> 240 MHz. See `p02-flash-240.md`. The "Not flashed / runtime unverified"
> section below is the historical state of this 2026-11-10/18 record.

> ## Re-verification 2026-11-18 — original S3 size claim NOT VERIFIED
>
> The 2026-11-10 S3 build record below (`build_s3`, 577120 bytes) could not be
> reproduced. `build_s3/CMakeCache.txt` now holds `IDF_TARGET:STRING=esp32c6`
> and `build_s3/config/sdkconfig.h` defines `CONFIG_IDF_TARGET "esp32c6"`, so
> that tree is an ESP32-C6 build. The recorded 577120-byte esp32s3 image and
> the sdkconfig symbol table below are therefore **NOT VERIFIED**.
>
> Root cause: on a tree without `sdkconfig.fc_s3_gy87`, `tools/target.sh build
> FC_S3_GY87` let CMake guess the target from the first default file that
> carries `CONFIG_IDF_TARGET` (`tools/cmake/targets.cmake:__target_guess` reads
> `SDKCONFIG_DEFAULTS` in order, so `sdkconfig.defaults` -> esp32c6 wins over
> `sdkconfig.defaults.fc_s3_gy87`). The build then exits 0 but emits an
> esp32c6 image into `build-targets/FC_S3_GY87/`.
>
> Verified instead on 2026-11-18, after regenerating `sdkconfig.fc_s3_gy87`
> with `IDF_TARGET=esp32s3`, then rebuilding with the documented command:
>
> ```
> tools/target.sh build FC_S3_GY87
> ```
>
> Exit 0. Log: `-- Building ESP-IDF components for target esp32s3`,
> `Successfully created esp32s3 image`, `sensor_converter.bin binary size
> 0x9acb0 bytes` = **634032 bytes** (rebuild on 2026-11-18 01:03 after a
> concurrent edit to `main/nav/position.c`). `sdkconfig.fc_s3_gy87`:
> `CONFIG_IDF_TARGET="esp32s3"`, `CONFIG_IDF_TARGET_ESP32S3=y`,
> `CONFIG_TARGET_FC_S3_GY87=y`. Note that `sdkconfig.fc_s3_gy87` is gitignored
> (`.gitignore:52`), so this fix is not carried by a fresh checkout.
>
> Nothing was flashed; all runtime items under "Not flashed / runtime
> unverified" below still apply.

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
| UART1 | GNSS | TX GPIO1, RX GPIO2 | 9600 |
| I2C | GY-87 IMU / baro / compass | SCL GPIO3, SDA GPIO4 | 400 kHz |
| third HP UART | MSP airspeed | TX GPIO5, RX GPIO6 | 115200 |
| PWM 0..6 | Actuator output | GPIO9, 10, 11, 12, 13, 8, 7 | 50 Hz |
| WS2812 | Onboard strip | GPIO48 | — |

No discrete status LED. No LP UART on S3.

The pin table was corrected on 2026-11-19 to match
`docs/fc/s3-platform-float-kernel-plan.md` §3.3.2. The digital-side 9P mapping
is UART0 43/44, UART1 1/2, I2C 3/4, third HP UART on 5/6, high-index PWM 7; the right-side
header GPIO8..13 provides the other six PWM slots. The back-side solder pads
remain reserved and are not part of this binding.

## Not flashed / runtime unverified (historical 2026-11-10/18)

Nothing was flashed at the time of this record; see `p02-flash-240.md` for the
2026-11-19 flash. The following were **not verified by this record**:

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
