# r76 — configuration surface alignment (bench evidence)

Date: 2026-11-02
Board: ESP32-C6FH4, `/dev/ttyACM1`, `FW: INAV/FC_GY87 8.0.0`
Reference: `/home/felix/Downloads/inav` (iNav 8.0.0)

## Build and host gates

```
ctest --test-dir test/build          72/72 passed (212 MSP assertions)
tools/check_fixed.sh                 OK
idf.py -B build_fc build             sensor_converter.bin 0x75740
idf.py -B build_4uart build          ok
cmake --build stm32f401/build        sensor_converter.elf 39431 text
```

## New commands, measured with tools/msp_probe/msp_probe.py

```
0x2000 len=22 head=e7 31 00 00 43 80 00 00 00 00 00 00 00 00 00 00
0x2200 len=112 head=e8 03 d0 07 dc 05 64 e8 03 d0 07 dc 05 64 e8 03
0x210D len=30  head=00 08 00 00 00 00 01 08 00 00 00 00 02 08 00 00
166    len=20  head=00 ... (all zero)
0x2060 len=6   head=64 64 0a 0a 00 00      (factory 100/100/10/10/0/0)
0x2019 len=32  head=00 ... (all zero)
```

`MSP_ACTIVEBOXES` = 8 bytes.

## Three-way readback

Rate dynamics, CLI -> MSP:

```
cli> set rate_dynamics_center_sensitivity = 123
cli> set rate_dynamics_end_weight = 7
cli> save            (reboot)
0x2060 -> 7b 64 0a 0a 00 07
```

Rate dynamics, MSP -> CLI:

```
0x2061 = 82 8c 0f 19 23 2d
MSP_EEPROM_WRITE (250)   (reboot)
cli> get rate_dynamics_center_sensitivity -> 130
cli> get rate_dynamics_end_weight        -> 45
```

Servo travel, CLI -> MSP:

```
cli> servo 3 1100 1900 1500 80
cli> save
0x2200 entry 3 -> 4c 04 6c 07 dc 05 50
```

Servo travel, MSP -> CLI:

```
0x2201 = 05 b0 04 08 07 0e 06 37      (index 5, 1200/1800/1550/55)
MSP_EEPROM_WRITE (250)
cli> servo
servo 5 1200 1800 1550 55
```

## Restored state

```
0x2060 -> 64 64 0a 0a 00 00
servo 3 -> 1000 2000 1500 100
```

## Notes

* `exit` and Ctrl-D reboot the board (iNav `cli.c:3252-3269`), so an unsaved
  change is gone at the end of a CLI session.  Cross-surface checks always used
  `save` / `MSP_EEPROM_WRITE` + reboot.
* Storage v19 migration is covered by
  `test_pg.c:test_control_rate_profiles_v19_width_migrates` and
  `test_storage_v17.c:test_v19_container_still_loads`.

## Restore path (`defaults`)

Before r76 the command reset only the parameter table, so every PG block kept
its old contents and `save` persisted the drift.  It now resets parameters,
logic conditions, LED config, legacy config, port config and every PG block, in
the same order as `storageLoad()`'s reject path, then saves and reboots.

```
cli> set rate_dynamics_center_sensitivity = 170
cli> servo 2 900 2100 1400 70
cli> defaults          (reboot)
0x2060 -> 64 64 0a 0a 00 00
cli> servo -> servo 2 1000 2000 1500 100
```
