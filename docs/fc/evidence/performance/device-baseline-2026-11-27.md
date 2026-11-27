# Device baseline freeze — FC_C6_GY87 — 2026-11-27

Status: pre-change baseline record for the performance remediation
([`../../performance-remediation-plan.md`](../../performance-remediation-plan.md)).
Captured read-only over the USB-Serial/JTAG console. No firmware or
configuration was written by this capture.

## 0. Identity

| Item | Value | Source |
|---|---|---|
| Port | `/dev/ttyACM0` | bench |
| Chip | ESP32-C6 | `esptool.py flash_id` |
| Flash | 4 MB, manufacturer 0x46, device 0x4016 | `esptool.py flash_id` |
| BASE MAC | `c8:da:29:0b:54:54` | `esptool.py read_mac` |
| CLI version | `INAV/FC_C6_GY87 8.0.0 2026-01-01 / 00:00:00 (test)` | `version` |
| CLI compiler line | `GCC-test` | `version` |
| Running app ELF SHA-256 | `bb703b4ad9f2ff661b2f4cdefd7c53327990c8e09e14513cafeef880e528694c` | device app descriptor `esp_app_desc_t.app_elf_sha256` @ image offset 168 |
| Local ELF | `build_fc/sensor_converter.elf` SHA-256 `bb703b4a…` | `sha256sum` |
| Local app bin | `build_fc/sensor_converter.bin` SHA-256 `3c185f411204b0c0f2d96938c9cfa47c15eedf8d31cc201c912454d3856a4a8a` | `sha256sum` |

The device image's embedded `app_elf_sha256` equals the local ELF hash, so the
running application was built from `build_fc/sensor_converter.elf`. The first
256 bytes of the app partition were also read back byte-identical.

Caveat: a full 689,024-byte app read over USB-Serial/JTAG did not complete —
both the stub and `--no-stub` paths stopped after ~3 KiB with
`Packet content transfer stopped`. This is a transport limitation of the
capture method, not evidence about the image. The build-embedded ELF SHA-256
is the authoritative identity. Full-image byte comparison is `UNVERIFIED` and
not required: reflashing `build_fc/sensor_converter.bin` restores the frozen
image exactly.

## 1. Stable runtime capture

Single-open session (port closed only once, at the end), settled 8 s after
boot. `tasks` sampled three times; two consistent full-window samples:

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250      2035         0      5647  27.5%
sensor-slow            50       391         0     20000  2.7%
nav                   100       822         0      9942   8.4%
control               100       822         1      9961  16.3%
serial                100       697         0     11288   0.4%
servo-trim             10        80         0    101074   0.0%
battery                50       391         0     21932   9.3%
telemetry             100       697         0     11284   0.2%
rx-ibus              1000      3086         3      6260  11.3%
housekeeping           10        82         0    102127   0.8%
sched_periodic       stack free: 5948 B  priority: 5
control late ticks: 1
```

```text
Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250      2436         0      2798  27.8%
sensor-slow            50       467         0     22193   2.5%
nav                   100       982         0      9046   8.3%
control               100       982         1      9167  16.3%
serial                100       835         0     14323   0.5%
servo-trim             10        96         0    104518   0.0%
battery                50       467         0     20848   9.1%
telemetry             100       835         0     11791   0.2%
rx-ibus              1000      3688         3      1000  11.4%
housekeeping           10        98         0    100557   0.8%
sched_periodic       stack free: 5948 B  priority: 5
control late ticks: 1
```

`status` at the same session:

```text
System Uptime: 7 seconds
System load: 77%, cycle time: 4678, PID rate: n/a, RX rate: n/a, System rate: n/a
Arming disabled flags: 0x00140800
  WAITING FOR GPS FIX
  CLI IS ACTIVE
  NO RC LINK
```

This 77% is the pre-remediation image; it is **CPU-vs-blocked ambiguous**
because `lastRunUs` includes blocking waits (audit §6.4). Phase 0 of the plan
adds the cycle-counter split.

## 2. Frozen configuration

- Full CLI dump, replayable: [`device-config-20261127.cfg`](device-config-20261127.cfg)
  (1,394 lines, 376 `set` lines + `mmix`/`led`/profile blocks, ends with `save`).
- Raw single-session capture (version/status/tasks/serial/resource/feature/dump):
  [`device-baseline-20261127.txt`](device-baseline-20261127.txt) (36,262 B).

Actual serial binding (differs from the provisioning example; record, do not
substitute defaults):

```text
serial 0 0x1 115200 0 0 0      # USB VCP, MSP
serial 1 0x240 0 0 0 0         # UART0: RX_SERIAL (0x40) + TELEMETRY_IBUS (0x200)
serial 2 0x2 0 9600 0 0        # UART1: GPS
serial 3 0x40 115200 9600 0 0  # LP UART: RX_SERIAL (0x40)
```

`tasks` shows `rx-ibus` at 1 kHz, consistent with the UART0 RX_SERIAL +
IBUS-telemetry binding.

Feature list:

```text
Available: RX_PPM VBAT GPS TELEMETRY CURRENT_METER REVERSIBLE_MOTORS RSSI_ADC
LED_STRIP DASHBOARD BLACKBOX TRANSPONDER AIRMODE SUPEREXPO_RATES VTX
PWM_OUTPUT_ENABLE OSD FW_LAUNCH FW_AUTOTRIM STATUS_LED BEEPER
```

## 3. Observations (not conclusions)

- The `sensors` CLI command was **not** captured. It was not included in the
  stable session, so its effect is `UNKNOWN`. Do not attribute any reset to it
  without a dedicated capture.
- Opening/closing the USB-Serial/JTAG CDC port resets the chip (DTR/RTS). This
  is why per-command invocations showed the device re-enumerating; it is not
  evidence of a firmware fault. All baseline reads were done in a single open
  session for this reason.

## 4. Restore / freeze statement

To return to this frozen baseline:

1. Flash `build_fc/sensor_converter.bin` (SHA-256 `3c185f41…`) with
   `idf.py -B build_fc -p /dev/ttyACM0 app-flash` (app partition only; NVS is
   untouched).
2. Replay `device-config-20261127.cfg` over the CLI (it ends with `save`,
   which reboots the board).
