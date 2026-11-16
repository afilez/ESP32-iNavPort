# S1 / Receiver input abstraction

Produced: `main/rx/rx.h`, `main/rx/rx.c`, `main/rx/rx_crsf.c`,
`main/rx/rx_ibus.c`, `main/rx/rx_sbus.c`; `main/rc/rc_source.c` reduced to an
adapter; `main/config/port_config.c/.h` gains `PORT_PROVIDER_SBUS`;
`test/spec/test_rx.c`, `test_rx_ibus.c`, `test_rx_sbus.c`.

Build: host tests exit 0. No IDF build was run in this worktree; the ESP-IDF
source list was extended in `main/CMakeLists.txt` and the FC build is verified
at merge.

Tests: 52/52 ctest executables pass, including the three new ones
(`test_rx` 11 cases, `test_rx_ibus` 4, `test_rx_sbus` 6).

## Interface

| Element | Contract |
|---|---|
| `rxProvider_t` | `NONE`, `CRSF`, `IBUS`, `SBUS` |
| `rxConfig_t` | `provider`, `uart` (0/1), `baud` (recorded expectation), `inverted` (SBUS request, not applied) |
| `rxRuntimeState_t` | `channels[16]` in 1000..2000 us, `channelCount`, `rssi`, `linkQuality`, `frameValid`, `lastFrameMs`, `frames`, `errors` |
| `rxDriver_t` | `init(const rxConfig_t *)`, `process(void)`, `reset(void)` |
| `rxInit(cfg)` | selects the driver at runtime; NULL/NONE/invalid provider or UART leaves the receiver idle |
| `rxProcess()` | polls the selected driver; safe while idle |
| `rxGetState()` | shared state, never NULL |
| `rxIsReceivingSignal(now, timeout)` | wrap-safe: a valid frame arrived within `timeout` ms |
| `rxRuntimeStateMutable()` | driver-only publication accessor; application code uses `rxGetState()` |

`rc_source.c` resolves `serialrx_provider`, `serialrx_uart` and the port baud
into `rxConfig_t`, calls `rxInit`, and maps the runtime state onto
`rcChannels_t` (`us`, `count`, `valid`, `lastUpdateMs`, `linkQuality`). It
contains no protocol code and no protocol `#if`. A missing or rejected runtime
view falls back to the compiled TARGET binding.

## Provider table

| Provider | Frame | Read path | Notes |
|---|---|---|---|
| CRSF | 0x16, 16 x 11 bit | `crsfParser_t` + `uartReadPort` | 172..1811 -> 1000..2000 us; 0x14 updates RSSI/LQ |
| IBUS | 32-byte `0x20 0x40`, 14 LE + ch15/16 nibbles | own decoder via `uartReadPort`, or the existing slave singleton when `TARGET_RC_SOURCE_IBUS` | receive-only; no telemetry answers |
| SBUS | 25-byte, 0x0F, 16 x 11 bit, flags, end byte | own decoder via `uartReadPort` | 172..1811 -> 1000..2000 us; flags bit3 failsafe, bit2 loss -> LQ 0 |

Selection is runtime-only; all three drivers are linked unconditionally.
Compile-time TARGET macros still supply the default provider, UART and baud.

## iNav correspondence (concepts, implemented independently)

| iNav 7.1.0-RC1 | Local |
|---|---|
| `rxConfig_t` (`serialrx_provider`, `serialrx_inverted`) | `rxConfig_t` |
| `rxRuntimeConfig_s` / channel data | `rxRuntimeState_t` |
| `rxFrameState_e` (`RX_FRAME_COMPLETE`, failsafe/dropped) | `frameValid`, `frames`, `errors`, `linkQuality` |
| `rxInit` -> per-provider `xxxInit` | `rxInit` -> `rxDriver_t.init` |
| `xxxFrameStatus` polling | `rxDriver_t.process` |
| `sbusChannelsDecode` / IBUS 14-slot unpack | local decoder loops in `rx_sbus.c` / `rx_ibus.c` |
| `rxIsReceivingSignal`-style timeout | `rxIsReceivingSignal` |

No iNav code text was copied; only the public concepts and wire-format facts
were used.

## Preserved behaviour

- CRSF 172..1811 to us conversion is identical to the previous adapter.
- IBUS raw values are already microseconds and are clamped to 1000..2000 us,
  matching the old `clampToUs` path.
- `lastFrameMs` still comes from the frame's receive/hand-over time, so the
  100 ms `TARGET_RC_FAILSAFE_MS` policy in `main/rc/failsafe` is unchanged.
- All providers publish 16 channels, so `rcChannels_t.count` and the channel
  map (ARM = 5, throttle = 3) are unchanged.

## Limitations

- **SBUS inversion is not applied.** The HAL has no UART inversion control;
  `rxConfig_t.inverted` is recorded and ignored. S.BUS also needs 100000 baud,
  8E2, inverted, which the binding must supply externally for now.
- **IBUS telemetry TX is out of scope.** `rx_ibus` only receives. On
  `TARGET_RC_SOURCE_IBUS` targets it reuses `ibus_slave` so there is one UART
  reader and the slave keeps answering receiver polls; on other targets it
  decodes servo frames itself and does not answer telemetry requests.
- **IBUS errors on the slave-reuse path are not counted** (the slave exposes no
  error counter); the standalone decoder counts checksum failures.
- The old `test_rc_source_ibus.c` / `test_rc_source_dispatch.c` targets were
  superseded by the rx tests and are no longer registered; their source files
  were not modified.
- Hardware bench validation of SBUS frames has not been performed.
