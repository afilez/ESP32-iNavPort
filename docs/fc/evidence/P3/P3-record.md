# P3 / 1

Input revision: `docs/fc/components/p3-bridge-base.md` (status: draft, read 2026-10-23)

Produced:
- `main/bridge/fc_bridge.h`
- `main/bridge/fc_bridge.c`
- `test/spec/test_fc_bridge.c` (10 Unity tests)
- `test/CMakeLists.txt` (added `test_fc_bridge` target and ctest entry)
- `main/CMakeLists.txt` (added `bridge/fc_bridge.c`)
- `main/fc_main.c` (bridge init at boot; `fcBridgeProcess` in the 500 Hz sensor
  slot; the 100 Hz control slot reads `fcBridgeGetChannels()`)

## Behaviour implemented

- The routing table is role-based and protocol-agnostic: `CHANNELS`, `SENSOR`
  and `TELEMETRY` endpoints. No protocol names appear in the routing logic.
- Every endpoint's `process` hook runs once per `fcBridgeProcess()` in
  registration order. A `CHANNELS` endpoint is read after its own process hook.
- Channel arbitration: only sources whose read hook returns true and whose
  `rcChannels_t.valid` is true are candidates. The freshest `lastUpdateMs`
  wins (wrap-safe signed difference); an equal timestamp is resolved by the
  lower port, then by registration order. With no valid candidate the routed
  frame is invalid, `count = RC_CHANNEL_COUNT`, and all channels are zero.
- `fcBridgeConfigure` validates role and role-specific callbacks, copies at
  most `FC_BRIDGE_MAX_ENDPOINTS` entries, and rejects a malformed table.
- FC build wiring: the sensor endpoint drains the LP MSP ring at 2 ms
  (`MSP_RX_POLL_MS`) and calls `bridgeMspToCrsfProcess`; the channel endpoint
  calls `rcSourceProcess` / `rcSourceGetChannels`; the telemetry endpoint calls
  `crsfBridgeProcess`. `fcBridgeInit` initialises those existing modules.
- The existing bridge modules, protocols, drivers, config, CLI, target/Kconfig,
  `hw/*`, `esp32c6/*` and every other test are unchanged.

## Build and test evidence

```text
$ cmake -S test -B test/build && cmake --build test/build -j
[100%] Built target test_fc_bridge
```

```text
$ cd test/build && ctest --output-on-failure
...
33/33 Test #33: test_alt_hold ....................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 33
```

32 pre-existing tests plus the new `test_fc_bridge` (10 tests, 0 failures).

```text
test_channel_role_routes_whole_channel_set:PASS
test_sensor_and_telemetry_endpoints_run_in_registration_order:PASS
test_freshest_valid_source_wins:PASS
test_timestamp_wrap_selects_newer_source:PASS
test_equal_timestamp_prefers_lower_port:PASS
test_invalid_source_is_skipped:PASS
test_lost_sources_clear_output:PASS
test_empty_configuration_is_invalid:PASS
test_process_callback_precedes_channel_read:PASS
test_configure_rejects_malformed_tables:PASS
```

```text
$ . $IDF_PATH/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
sensor_converter.bin binary size 0x4e930 bytes. Smallest app partition is
0x100000 bytes. 0xb16d0 bytes (69%) free.
Project build complete.
```

Exit code 0.

Non-FC regression build (current default target
`ESP32C6_LP_MSP_CRSF_IBUS_PWM`):

```text
$ idf.py -B build build
Project build complete.
```

Exit code 0.

## Deviations

- The component document describes P3 as an unchanged existing contract with
  "no new interface". The generation task additionally requires an additive
  protocol-agnostic routing facade, so `fc_bridge.h/.c` were added. It only
  delegates to the existing entry points; it does not change their behaviour.
- The MSP airspeed pump runs in the 500 Hz sensor slot (2 ms, matching
  `MSP_RX_POLL_MS`) rather than the 100 Hz control slot. The control slot reads
  the arbitrated channel snapshot, so no routing decision is duplicated.
- The document's numeric ranges are preserved: 2 ms pump, 10 Hz airspeed
  telemetry (inside `crsfBridgeProcess`), 16 channels in microseconds,
  saturation and suppression policies remain in the existing modules.
- Arbitration policy is defined by this implementation because the component
  document does not specify one: freshest valid `lastUpdateMs`, then lower
  port, then registration order.

## Next

Component complete for V0 host and FC build. The I1 regression capture
(CRSF channels, MSP airspeed, 0x0A at 10 Hz, PWM safe) still needs the target
hardware run; no hardware was available in this session.

Open questions:
- Should arbitration reject stale but `valid` channel snapshots, or leave
  staleness to O4? It is currently left to the failsafe layer.
