# C5 Apply — Runtime Serial-Port Configuration (Step 2)

Status: implemented and host-verified; hardware not exercised in this copy
Date: 2026-10-23
Scope: apply the resolved C1 view at startup and consume it in `uart_manager`,
`rc_source` and the FC bridge

## 1. Startup sequence

Both entry points resolve the persisted view once, before any UART is opened:

1. `paramInit()` → `storageInit()` → `storageLoad()` (already present on FC;
   added to the legacy ESP32-C6 `app_main`).
2. `portConfigResolve(&cfg, err, sizeof(err))`.
3. On success: `uartSetPortConfig(&cfg)`, `rcSourceApplyConfig(&cfg)`,
   `fcBridgeSetPortConfig(&cfg)`.
4. On failure: the error text is logged and all three calls receive `NULL`,
   which restores the compile-time TARGET binding. The board still boots.

`fc_main.c` (FC_GY87) and `main.c` (`app_main` on non-FC ESP32-C6 targets) both
follow this order. The STM32 `main()` is unchanged: the STM32 image does not
link C1/C2/`port_config.c` and has no persisted parameters.

## 2. `uart_manager`

- New `uartSetPortConfig(const portConfig_t *)`; `NULL` clears the view.
- New pure view in `uart_config.h` (`uartRuntimeConfig_t` plus inline helpers)
  projects function/baud per logical port. `uart_manager.c` stores one static
  copy — no allocation.
- `uartInit()` per port:
  - `PORT_FUNCTION_NONE` → the UART is not initialised at all (port 0, port 1
    when the TARGET enables it, and the LP UART at port 3).
  - baud = resolved value; `0` (auto) and an unresolved view keep
    `TARGET_PORTx_BAUD`. Pins, RX/TX buffers and open-drain stay target-fixed.
- `uartReadCRSFReceiver()` / `uartWriteCRSFReceiver()` address the resolved
  receiver port when the view is installed and the provider is CRSF (port 0 or
  1 only). Otherwise they keep `TARGET_CRSF_PORT`.
- `uartReadPort()` / `uartWritePort()` are port-addressed inline aliases of the
  existing per-port driver calls, for runtime-bound sources.
- LP UART baud remains `TARGET_LP_UART_BAUD`: `lpMspInit()` has no baud
  parameter and `esp32c6/` is outside this change set. Only its enable state is
  applied.

## 3. `rc_source`

- `rcSourceApplyConfig(const portConfig_t *)` selects the provider from
  `serialrx_provider` and the CRSF read port from `serialrx_uart`; `NULL`
  restores `TARGET_RC_SOURCE_*`.
- Both protocol paths live in one translation unit where the drivers exist:
  CRSF is always available; IBUS is compiled when `TARGET_RC_SOURCE_IBUS` is 1.
- Requests the build cannot serve are refused and the previous (compile-time)
  source stays active:
  - IBUS requested but the slave driver is not compiled;
  - IBUS requested on a UART other than `TARGET_IBUS_SLAVE_PORT`;
  - provider enum out of range.

  The LP UART (physical port 3) is not rejected at configuration time: it is a
  runtime serial receiver like any other port, and the actual runtime open
  result decides availability.
- `rawToUs()`/`clampToUs()` mapping is unchanged; no float was added.

## 4. Bridge

- `fcBridgeSetPortConfig(const portConfig_t *)` stores the resolved view;
  `NULL` keeps the previous compile-time endpoint table verbatim.
- With a view installed, `fcBridgeInit()` builds endpoints from roles:
  - `SENSOR` → the port whose function is `MSP` (omitted when disabled);
  - `CHANNELS` / `TELEMETRY` → `serialrx_uart` when that port is
    `SERIAL_RX`.
- `fcBridgeFindRolePort()` (header-inline) is the routing predicate and is
  unit-tested per TARGET.
- Protocol callbacks are still the compile-time implementations; only port
  selection and endpoint presence come from the view.

## 5. Tests

Host, inside the copy:

```bash
cmake -S test -B test/build
cmake --build test/build -j
ctest --test-dir test/build --output-on-failure
```

Result:

```
100% tests passed, 0 tests failed out of 50
Total Test time (real) =   2.83 sec
```

50 executables = previous 49 + `rc_source_dispatch_tests`.

New/changed cases:

| Test | Cases | Covers |
|---|---|---|
| `test_rc_source_dispatch` | 7 | compile-time IBUS default; resolved CRSF on a chosen UART (other UART untouched); resolved IBUS; IBUS UART mismatch refused; generic invalid provider refused; `NULL` restores the compile-time source. The former LP/port-2 rejection assertion is retired: LP is accepted at config time and runtime open is authoritative |
| `test_port_config_<TARGET>` | 16 → 21 each | previous 16 plus disabled port, baud override/auto fallback, invalid-config fallback to compile-time, bridge role resolution, disabled sensor role |

`rc_source_ibus_tests` and `ibus_dual_endpoint_tests` now also link
`protocol/crsf/crsf_protocol.c` because both providers are compiled into
`rc_source.c`; their assertions are unchanged.

Mutation check: patching a throwaway copy of `rc_source.c` to ignore
`serialrx_uart` makes `test_apply_crsf_reads_selected_uart` fail
(`Expected 26 Was 0`), so the test does exercise port selection.

No IDF or STM32 build was run in this copy (out of scope for this task).

## 6. What still depends on compile-time binding

- **Pins, buffers, open-drain, port 1 presence**: `TARGET_PORTx_*` and
  `TARGET_PORT1_ENABLE`. Runtime can disable a port but cannot enable a port
  the TARGET did not wire.
- **LP UART baud**: `TARGET_LP_UART_BAUD` (driver takes no baud argument).
- **IBUS receiver port**: `ibus_slave.c` reads `TARGET_IBUS_SLAVE_PORT`.
  `rc_source` therefore refuses an IBUS selection on another UART.
- **Protocol-to-port accessors**: `uartRead/WriteMSP`, `uartWriteIBUS`,
  `uartRead/WriteCRSFEsc` and GNSS remain bound to their `TARGET_*_PORT`; only
  the receiver CRSF accessors and the explicit port API follow the view.
- **Bridge callbacks**: the process/read functions behind each role are the
  compile-time implementations (MSP sensor pump, CRSF telemetry, RC source).
- **STM32**: no C1 parameters in the image, so `portConfigResolve()` is not
  called; behaviour is unchanged.
- **SIL**: `SIL_HOST` builds stub the bridge/UART plumbing and skip the apply
  block; production builds always run it.
