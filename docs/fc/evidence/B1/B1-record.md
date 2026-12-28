# B1 / 1

Input revision: `docs/fc/components/b1-target-binding.md` (status: draft, doc date 2026-10-22)
Produced:
- `main/Kconfig.projbuild` (added choice entry `TARGET_FC_GY87`)
- `main/platform_def.h` (explicit `CONFIG_TARGET_FC_GY87` branch: defines
  `TARGET_FC_GY87` and `TARGET_ESP32C6`)
- `main/target_config.h` (new first branch, macro block from §3)
- `main/uart/uart_config.h` (`UART_BUF_GNSS_SIZE 256`)
- `main/CMakeLists.txt` (FC_GY87 is an ESP32-C6 platform target; excludes
  `lp_uart_msp.c`; adds `fc_main.c`; adds `esp_driver_usb_serial_jtag`)
- `main/fc_main.c` (new: `fcMain()`, strong `mspFcSnapshotImu` /
  `mspFcSnapshotAttitude`)
- `esp32c6/platform.c` (`platformDelayMs(uint32_t ms)` via
  `vTaskDelay(pdMS_TO_TICKS(ms))`, returns immediately for `ms == 0`)
- `main/main.c` (`app_main()` dispatches to `fcMain()` for FC_GY87 only)
- `sdkconfig.fc_gy87` (temporary build config; not the default `sdkconfig`)
- `build_fc/sensor_converter.bin`

## Builds

Default target (existing `sdkconfig`: `TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM`):

```bash
. tools/reference/esp-idf/export.sh
idf.py build
```

Exit code: 0

```text
Project build complete. To flash, run:
...
sensor_converter.bin binary size 0x37500 bytes. Smallest app partition is 0x100000 bytes. 0xc8b00 bytes (78%) free.
```

FC_GY87 target (separate build directory, default `build/` untouched):

```bash
cp sdkconfig sdkconfig.fc_gy87
# in sdkconfig.fc_gy87: CONFIG_TARGET_FC_GY87=y,
# CONFIG_TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM commented out
. tools/reference/esp-idf/export.sh
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
```

Exit code: 0

```text
Project build complete. To flash, run:
...
sensor_converter.bin binary size 0x2f700 bytes. Smallest app partition is 0x100000 bytes. 0xd0900 bytes (81%) free.
```

`build_fc/sensor_converter.bin` is 194304 bytes (0x2f700).

`platformDelayMs` lives in `esp32c6/platform.c` and blocks with
`vTaskDelay(pdMS_TO_TICKS(ms))`, so the FC loop yields to the idle task and
does not trip the idle-task watchdog. `main/fc_main.c` only calls the function
declared in `hw/platform.h`.

Object/symbol checks:
- `build_fc/.../main.c.obj` contains `U fcMain`, so the FC branch of
  `app_main()` is compiled in.
- `fc_main.c.obj` defines `T fcMain`, `T mspFcSnapshotImu`,
  `T mspFcSnapshotAttitude` (strong) and references `U platformDelayMs`.
- `esp32c6/platform.c.obj` defines `T platformDelayMs`; the ELF contains a
  single strong symbol.
- No `lp_uart_msp.c.obj` is built for FC_GY87.
- `build_fc/config/sdkconfig.h` contains `#define CONFIG_TARGET_FC_GY87 1`.

## Deviations

1. **§5.1 compile-time capability checks are not implemented.** The session
   scope was the §3 macro block only; `target_config.h` has no
   `_Static_assert`/`#if` chain for duplicate pins, supported baud rates or
   PWM-map/ARM exclusion yet.
2. **LP core stays enabled in the FC build config.** `sdkconfig.fc_gy87` is a
   copy of the current default config, so `CONFIG_ULP_COPROC_ENABLED` remains
   set and the LP core binary is still embedded; only the HP-side
   `lp_uart_msp.c` is excluded from `main`. `fcMain()` does not consume the LP
   UART airspeed ring yet.
3. **FC path prints no target banner.** The legacy `printf("TARGET: %s")` in
   `app_main()` is unreachable for FC_GY87 and is optimized away; `TARGET_NAME`
   remains available to later components.
4. **Default `sdkconfig` is not target-modified.** Kconfig regeneration added
   `# CONFIG_TARGET_FC_GY87 is not set`; the selected instance is still
   `TARGET_ESP32C6_LP_MSP_CRSF_IBUS_PWM`. `diff` of `sdkconfig` against
   `sdkconfig.fc_gy87` shows only the `TARGET_*` choice lines differ.

## Evidence gaps

- Hardware not tested: USB Serial/JTAG console enumeration, MSP replies via
  the Configurator, MPU-6050 probe on GPIO21/22, GNSS and CRSF wiring.
- `TARGET_PORT1_ENABLE 1` (GNSS 9600) is bound but `fcMain()` does not call
  `uartInit()`, so no GNSS driver runs in this milestone.

Next: component complete (build matrix green); hardware bring-up pending.

---

## 2026-11-02 bench record — scheduler high-water

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

Command: CLI entered with a leading `#`; `tasks`.

Output:

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%
sensor-bus+attitude   250       525         0      8000  19.6%
control+console       100       361         0      7301  4.2%
housekeeping           10        36         0     99985  0.3%
sched_periodic       stack free: 6004 B  priority: 5
```

Verdict: (b) met. Stack high-water 8192 - 6004 = 2188 B = 26.7 % used, below
the 70 % budget; `sched_periodic` runs at priority 5.
