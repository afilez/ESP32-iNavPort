# B1 / boot banner

Input: `docs/fc/components/b1-target-binding.md`, `docs/fc/components/h2-hal-console.md`
Produced: `main/fc_main.c` (banner only)
Build: none in this copy (FC image is built and flashed at merge)
Tests: host syntax + banner probe, `ctest` 51/51

Identity note: the firmware identity was later corrected to `INAV` (the value
iNav Configurator keys on, `tools/reference/inav-7.1.0-rc1/src/main/build/version.h:21`). The banner
lines below show the current value.

## Format

Printed once from `fcMain()` immediately after `halConsoleInit()`, before the
scheduler starts. One console write of at most three lines, through
`halConsoleWrite()` (USB Serial/JTAG driver), CRLF line endings:

```text
TARGET: FC_GY87
RESET: poweron (1)
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
```

- `TARGET` is `TARGET_NAME`, unchanged from `main/target_config.h`.
- `RESET` is `halConsoleResetReason()` mapped to a short name plus the raw
  value. An unmapped raw value prints only the number, never a guessed name.
- `FW` carries the same identity fields as the CLI `version` command
  (firmware name, target, version); the date is the compiler build date.

## Reset reason mapping

| Raw | Name | ESP-IDF symbol |
|---|---|---|
| 0 | `unknown` | `ESP_RST_UNKNOWN` |
| 1 | `poweron` | `ESP_RST_POWERON` |
| 2 | `external` | `ESP_RST_EXT` |
| 3 | `software` | `ESP_RST_SW` |
| 4 | `panic` | `ESP_RST_PANIC` |
| 5 | `int-wdt` | `ESP_RST_INT_WDT` |
| 6 | `task-wdt` | `ESP_RST_TASK_WDT` |
| 7 | `wdt` | `ESP_RST_WDT` |
| 8 | `deepsleep` | `ESP_RST_DEEPSLEEP` |
| 9 | `brownout` | `ESP_RST_BROWNOUT` |
| 10 | `sdio` | `ESP_RST_SDIO` |
| 11 | `usb` | `ESP_RST_USB` |
| 12 | `jtag` | `ESP_RST_JTAG` |
| 13 | `efuse` | `ESP_RST_EFUSE` |
| 14 | `pwr-glitch` | `ESP_RST_PWR_GLITCH` |
| 15 | `cpu-lockup` | `ESP_RST_CPU_LOCKUP` |
| other | numeric only, e.g. `RESET: 16` | none |

The numbers follow `esp_reset_reason_t` in ESP-IDF v5.x
(`components/esp_system/include/esp_system.h`). The mapping lives in
`main/fc_main.c`; `main/` never includes an IDF header.

## V0-1 mapping

| V0-1 clause | Status after this change |
|---|---|
| menuconfig lists `FC_GY87` | already proven by B1 (`Kconfig.projbuild`, BLD) |
| boot prints target | code path added: `TARGET: <TARGET_NAME>`; host probe below |
| boot prints reset reason | code path added: `RESET: <name> (<raw>)`; host probe below |
| banner appears on the board | **not yet captured**; requires flash + HIL log |

This record does not claim HIL. `docs/fc/evidence/B1/B1-record.md` deviation 3
("FC path prints no target banner") is superseded for the code, not for the
board capture.

## Verification in this copy

Host probe: `fc_main.c` built with `CONFIG_TARGET_FC_GY87=1`, the banner
functions exposed, and `halConsoleResetReason` / `halConsoleWrite` stubbed.
Raw values 1, 9, 0, 16, 255 produced:

```text
TARGET: FC_GY87
RESET: poweron (1)
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
TARGET: FC_GY87
RESET: brownout (9)
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
TARGET: FC_GY87
RESET: unknown (0)
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
TARGET: FC_GY87
RESET: 16
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
TARGET: FC_GY87
RESET: 255
FW: INAV/FC_GY87 0.1.0 built Oct 23 2026
```

Firmware branch syntax: `gcc -std=c11 -Wall -Wextra -Werror -fsyntax-only
-DCONFIG_TARGET_FC_GY87=1` -> exit 0.

Host tests: `ctest` in an out-of-tree build of `test/` -> 51/51 passed.

## Limits

- `SIL_HOST` builds exclude the banner because the SIL stubs provide neither
  `halConsoleResetReason` nor `halConsoleWrite`; keeping the call would break
  the host link. The exclusion changes no production decision.
- One `halConsoleWrite()` call can block up to the H2 5 ms write timeout; the
  banner does not wait for a host or retry.
- `FW` version `0.1.0` is a local constant mirroring `P2_FW_VERSION` in
  `main/cli/console.c`; the two must change together.
- The `version` CLI command still reports the documented placeholder date
  (`2026-01-01`); the banner uses the real build date. Both are identity
  fields, not a version bump.
