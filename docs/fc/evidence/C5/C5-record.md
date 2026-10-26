# C5 Record — Runtime Serial-Port Configuration (Step 1)

Status: implemented and host-verified; runtime wiring deferred
Date: 2026-10-23
Scope: schema, per-target defaults, validation and CLI only

## 1. Scope

This step adds the configuration model only. It does **not** change
`uart_manager`, `rc_source` or the bridge; those consume the resolved view in a
later step.

Delivered:

| File | Change |
|---|---|
| `main/config/port_config.h` | `portFunction_t`, `portProvider_t`, `portConfig_t`, API |
| `main/config/port_config_defaults.h` | per-TARGET default macros derived from the binding |
| `main/config/port_config.c` | defaults, resolve, validation, set, describe, name parsing |
| `main/config/param.h` / `param.c` | `PARAM_DEF_U8` mapping, capacity 96, table version 5 |
| `main/config/param_defaults.h` / `.c` | eight new C1 rows with per-TARGET defaults |
| `main/config/storage.c` | capacity 96, prefix-blob load (new parameters take defaults) |
| `main/cli/console.c` | real `serial` command replaces the stub |
| `test/spec/test_port_config.c` | 16 cases, built once per TARGET |
| `test/CMakeLists.txt` | five `test_port_config_<TARGET>` executables |

## 2. Types

```c
typedef enum {
    PORT_FUNCTION_NONE = 0,
    PORT_FUNCTION_MSP,
    PORT_FUNCTION_SERIAL_RX,
    PORT_FUNCTION_IBUS_ESC,
    PORT_FUNCTION_GNSS,
    PORT_FUNCTION_COUNT
} portFunction_t;

typedef enum {
    PORT_PROVIDER_CRSF = 0,
    PORT_PROVIDER_IBUS,
    PORT_PROVIDER_COUNT
} portProvider_t;

typedef struct {
    portFunction_t function;
    portProvider_t provider;
    uint32_t       baud;
} portConfigPort_t;

typedef struct {
    portConfigPort_t ports[PORT_CONFIG_PORT_COUNT];   /* 3 */
    portProvider_t   serialRxProvider;
    uint8_t          serialRxUart;
} portConfig_t;
```

Port numbers are logical UARTs: 0 = UART0, 1 = UART1, 2 = LP UART.

## 3. C1 parameters

All are `PARAM_DEF_U8`/`I32`, persisted by C2, reset by `paramDefaults()`.

| Name | Type | Range | Unit |
|---|---|---|---|
| `serial_port_0_function` | U8 | 0..255 | enum |
| `serial_port_1_function` | U8 | 0..255 | enum |
| `serial_port_2_function` | U8 | 0..255 | enum |
| `serial_port_0_baud` | I32 | 0..10000000 | bps |
| `serial_port_1_baud` | I32 | 0..10000000 | bps |
| `serial_port_2_baud` | I32 | 0..10000000 | bps |
| `serialrx_provider` | U8 | 0..255 | enum |
| `serialrx_uart` | U8 | 0..255 | index |

The stored ranges are wider than the valid set on purpose: an out-of-range
persisted value must be rejected by `portConfigResolve()` with a readable
error, not silently clamped by `paramSet()`.

`0` baud means auto and resolves to the compiled TARGET rate for that port.

## 4. Per-target defaults

Reported as `function / provider / baud`. `NONE` baud is `0` and its provider
is irrelevant, shown as `-`.

| TARGET | port 0 | port 1 | port 2 | serialrx_provider | serialrx_uart |
|---|---|---|---|---|---|
| `ESP32C6_LP_MSP_0_IBUS` | SERIAL_RX / IBUS / 115200 | NONE / - / 0 | MSP / - / 115200 | IBUS | 0 |
| `ESP32C6_LP_MSP_CRSF2_PWM` | SERIAL_RX / CRSF / 420000 | SERIAL_RX / CRSF / 420000 | MSP / - / 115200 | CRSF | 0 |
| `ESP32C6_LP_MSP_CRSF_IBUS_PWM` | SERIAL_RX / CRSF / 420000 | IBUS_ESC / IBUS / 115200 | MSP / - / 115200 | CRSF | 0 |
| `ESP32C6_LP_MSP_IBUS2_PWM` | SERIAL_RX / IBUS / 115200 | IBUS_ESC / IBUS / 115200 | MSP / - / 115200 | IBUS | 0 |
| `FC_GY87` | SERIAL_RX / CRSF / 420000 | GNSS / - / 9600 | MSP / - / 115200 | CRSF | 0 |
| `ESP32C6` (generic), `STM32F401` | MSP / - / 115200 | SERIAL_RX / CRSF / 420000 | NONE / - / 0 | CRSF | 1 |

Derivation inputs, in `port_config_defaults.h`:

- MSP: `TARGET_MSP_PORT` when `>= 0`; otherwise the LP UART (port 2) when
  `TARGET_LP_UART == 1 && TARGET_MSP_PORT < 0`.
- Receiver: `TARGET_CRSF_PORT`, `TARGET_IBUS_SLAVE_PORT` when defined, or
  `TARGET_IBUS_PORT` with `TARGET_IBUS_MASTER == 0` → `SERIAL_RX` on that port.
- ESC: `TARGET_IBUS_ESC_PORT` or `TARGET_IBUS_PORT` with
  `TARGET_IBUS_MASTER == 1` → `IBUS_ESC`.
- CRSF ESC: `TARGET_CRSF_ESC_PORT` → `SERIAL_RX` (no separate CRSF-ESC enum;
  the port carries a receiver-class CRSF stream).
- GNSS: an enabled port (`TARGET_PORT1_ENABLE`) left unassigned.
- Provider: `TARGET_RC_SOURCE_IBUS` → IBUS, else `TARGET_RC_SOURCE_CRSF` →
  CRSF; otherwise inferred from the receiver port.

The CSRF2 target is the only one with two `SERIAL_RX` ports. The duplicate rule
therefore permits `SERIAL_RX` to repeat only when one of the two occurrences is
`TARGET_CRSF_ESC_PORT`.

## 5. Validation

`portConfigResolve(&cfg, err, errLen)` reads the eight parameters, substitutes
auto baud, then validates. On failure it returns `false` and writes a
human-readable `err`; the output struct must be considered invalid.

| Rule | Message |
|---|---|
| provider enum outside `0..1` | `Invalid serialrx_provider <n>` |
| `serialrx_uart` outside `0..2` | `Invalid serialrx_uart <n>` |
| function enum outside `0..4` | `Invalid function <n> on port <p>` |
| baud non-zero outside 1200..5000000 | `Invalid baud <n> on port <p>` |
| serialrx port is `IBUS_ESC` with non-IBUS provider | `serialrx_provider <name> does not match IBUS_ESC on port <p>` |
| serialrx port is neither `SERIAL_RX` nor the above | `serialrx_uart <n> is <FN>, expected SERIAL_RX` |
| duplicate function (except `NONE`; `SERIAL_RX` only for CRSF2) | `Duplicate <FN> on ports <a> and <b>` |

`portConfigSetFunction()` refuses an unknown port (`Invalid port ID <n>`) or an
unknown function (`Invalid function <n>`) before touching C1, and runs the same
validation on the candidate view. A rejected candidate changes no parameter.

## 6. CLI contract

```
serial                     -> serial <port> <FUNCTION> <baud>\r\n x3
serial <port> <function>   -> sets serial_port_<port>_function, no success text
```

`<function>` accepts `NONE`, `MSP`, `SERIAL_RX`, `IBUS_ESC`, `GNSS`
(case-insensitive) or the matching numeric value. Errors:

```
### ERROR: Invalid port ID 9\r\n
### ERROR: Invalid function BOGUS\r\n
### ERROR: Parse error\r\n
```

Invalid input changes nothing. The command does not save; `save` remains the
explicit C2 persist step.

Byte-exact example from `test_cli_serial_output` (IBUS2 target):

```
serial
serial 0 SERIAL_RX 115200
serial 1 IBUS_ESC 115200
serial 2 MSP 115200
```

## 7. C2 compatibility

- `PARAM_TABLE_VERSION` is now `5`; a different version still loads defaults.
- Capacity is `96` in `param.c`, `storage.c` and `test_storage.c`.
- A stored blob whose payload is a 4-byte-aligned prefix of the current table
  is accepted: `paramDefaults()` runs first, then the stored entries are
  applied. New parameters therefore get their compiled default while stored
  values are preserved; the blob is not rewritten during load.
- Payload for 83 parameters is 332 bytes; blob with the 12-byte header is 344
  bytes.

## 8. Verification

Host, from `test/build`:

```
cmake --build . -j 8
ctest
...
100% tests passed, 0 tests failed out of 49
```

49 executables = 44 baseline + 5 new `test_port_config_<TARGET>` builds of the
same 16-case source. `test_port_config` covers: per-macro defaults, parameter
defaults, resolve defaults, auto baud, invalid baud, invalid enums, duplicate
function, `serialrx_uart` mismatch, provider mismatch, bad set-function port,
bad set-function enum, C2 round-trip, prefix-blob fallback, CLI listing, CLI
set+save, CLI invalid input.

IDF (exit code captured with `pipefail`):

```
idf.py -B build build                                          -> 0
idf.py -B build_fc  -D SDKCONFIG=sdkconfig.fc_gy87 build       -> 0
idf.py -B build_ibus2 -D SDKCONFIG=sdkconfig.ibus2 build       -> 0
```

Binary sizes: default `0x377d0`, `FC_GY87` `0x51730`, `IBUS2` `0x378f0`.

## 9. Findings and limits

- Nothing consumes the resolved view yet; `uart_manager`, `rc_source` and the
  bridge still use the compile-time binding. Changing a parameter at runtime
  therefore has no effect until the next step.
- The `serial` setter does not verify that the resulting port graph is
  physically supported by the platform (pin mux, half-duplex, DMA); that check
  belongs to the binding step.
- `serialrx_provider` has no CLI setter yet; it is reachable through
  `set serialrx_provider=<n>`.
- `stm32f401/CMakeLists.txt` is outside this change set, so `port_config.c` is
  not yet linked into the STM32 image. The defaults header already covers
  `TARGET_STM32F401`; adding the source to that list is a one-line follow-up.
