# RX — Receiver Abstraction

Status: implemented; host-tested; SBUS has no bench coverage
Layer: L2
Milestone: V0
Depends on: H4, P3, C1, O3

## 1. Purpose

One runtime-selected receiver provider feeds a protocol-neutral channel
snapshot. The layer replaces the former `main/rc/rc_source.c`, which chose a
provider behind `#if defined(TARGET_RC_SOURCE_*)` and which could refuse a
runtime request when the build had not compiled that protocol in.

`main/rx` owns provider selection, the provider vtable and the conversion of
wire values to microseconds. It does not own any protocol parser: CRSF, IBUS
and SBUS decoding stay in their protocol or driver modules.

## 2. Responsibilities

- Install the resolved receiver view (`rxApplyConfig()`) and select one of the
  linked providers at runtime.
- Reject a view that names an unknown provider, a UART above port 1, or an
  SBUS request with inversion, and restore the compiled TARGET binding.
- Drain the selected provider's UART once per `rxProcess()` call.
- Publish a `rcChannels_t` snapshot in 1000..2000 us.
- Clamp channel reads and report an index beyond the published count as 0.
- Keep AETR on channel indices 0..3 and map auxiliary index `N` onto channel
  `NON_AUX_CHANNEL_COUNT + N`.

## 3. Interface

`main/rx/rx.h`:

| Type | Members | Meaning |
|---|---|---|
| `rxProvider_e` | `RX_PROVIDER_NONE`, `RX_PROVIDER_CRSF`, `RX_PROVIDER_IBUS`, `RX_PROVIDER_SBUS` | runtime provider id |
| `rxConfig_t` | `provider`, `uartPort`, `invertRx` | resolved receiver configuration |
| `rxRuntimeState_t` | `channelCount`, `valid`, `lastUpdateMs`, `linkQuality` | summary of the published snapshot |
| `rxDriver_t` | `name`, `init()`, `process()`, `read()` | provider vtable (`read()` converts wire data to microseconds) |
| `rcChannels_t` | `us[16]`, `count`, `valid`, `lastUpdateMs`, `linkQuality` | shared snapshot (`main/rc/rc_channels.h`) |

```c
bool rxApplyConfig(const portConfig_t *cfg);
bool rxInit(void);
void rxProcess(void);
const rcChannels_t *rxGetChannels(void);
uint16_t rxGetChannelValue(uint8_t channel);
const rxRuntimeState_t *rxGetRuntimeState(void);
```

`rxGetChannelValue()` is 0-based: values below 1000 us read as 1000, values
above 2000 us read as 2000, and an index at or beyond the published channel
count reads as 0. `rxGetChannels()` and `rxGetRuntimeState()` never return
`NULL`.

`NON_AUX_CHANNEL_COUNT` is 4. AETR occupy channel indices 0..3; auxiliary
channel `N` (0-based) is channel `NON_AUX_CHANNEL_COUNT + N`, so aux 0 is
channel 4.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Clamp / out-of-range behaviour |
|---|---|---|---|---|---|
| `rxConfig_t.provider` | `rxProvider_e` | `RX_PROVIDER_CRSF` (1) | `RX_PROVIDER_SBUS` (3) | 1 enum value | `RX_PROVIDER_NONE` and any value outside the enum are rejected by `rxApplyConfig()`; the compiled TARGET binding is installed and the call returns false |
| `rxConfig_t.uartPort` | `uint8_t` business UART index | 0 | 1 | 1 port | above 1 (port 2 is the receive-only LP UART) is rejected; the compiled TARGET binding is installed and the call returns false |
| `rxConfig_t.invertRx` | `bool` | false | true | 1 | `true` with `RX_PROVIDER_SBUS` is rejected (the HAL has no invert control); `true` with CRSF or IBUS is accepted and ignored |
| `channelCount` | `uint8_t` channels | 0 | 16 | 1 channel | every provider publishes 16 after a successful init; with no driver selected the count stays 0. IBUS is clamped to 16 (`count == 0` from the slave defaults to 16, a larger count is clamped). An index `>= channelCount` reads as 0 |
| channel value | `uint16_t` us | 1000 | 2000 | 1 us | values below 1000 read as 1000, values above 2000 read as 2000; `rc_output` therefore never sees a pulse outside 1000..2000 us |
| CRSF raw channel | `uint16_t` 11-bit wire value | 172 | 1811 | 1 raw unit (linear, rounded) | the wire carries 0..2047; `<= 172` maps to 1000 us, `>= 1811` maps to 2000 us, otherwise linear onto 1000..2000 us with rounding |
| SBUS raw channel | `uint16_t` 11-bit wire value | 172 | 1811 | 1 raw unit (linear, rounded) | identical band and clamp as CRSF; a frame that delivers fewer than 16 channels fills the rest with 1000 us |
| auxChannelIndex | `uint8_t` aux index | 0 | 11 | 1 | maps to channel `4 + N`, i.e. 4..15. `N > 11` maps to an index `>= 16`, which `rxGetChannelValue()` reports as 0 |
| IBUS raw servo | `uint16_t` us | 1000 | 2000 | 1 us | IBUS already carries microseconds; below 1000 is clamped to 1000, above 2000 to 2000 |

`CRSF_FRAMETYPE_RC_CHANNELS_PACKED` (0x16) carries 16 x 11-bit channels;
`CRSF_FRAMETYPE_LINK_STATISTICS` (0x14) carries the link-quality byte that
`rxRuntimeState_t.linkQuality` reports.

## 4. Behaviour

Every driver is linked into the image. Selection happens only when
`rxApplyConfig()` runs, from the resolved `portConfig_t`. There is no
compile-time capability gating: a build that never used IBUS still accepts an
IBUS request at runtime, and the same holds for CRSF and SBUS.

`rxApplyConfig()` rules:

| Input | Result |
|---|---|
| `NULL` view | compiled TARGET binding is installed; returns true |
| CRSF, IBUS or SBUS on UART 0 or 1 | provider selected; returns true |
| unknown provider enum | rejected, compiled binding restored, returns false |
| UART above 1 (port 2 is the receive-only LP UART) | rejected, compiled binding restored, returns false |
| SBUS with `invertRx == true` | rejected, compiled binding restored, returns false |

Falling back to the compiled binding keeps a corrupted parameter blob from
leaving the vehicle without a receiver.

`rxProcess()` drains the selected provider's UART until the port reports no
more bytes and refreshes the published snapshot in the same call. A frame that
completes inside a read is consumed immediately; the byte that starts the next
frame is not discarded.

Provider wire formats:

| Provider | Baud | Frame | Physical layer |
|---|---|---|---|
| CRSF | 420000 | variable-length, type `0x16` carries 16 x 11-bit channels; type `0x14` carries link statistics | 8N1, non-inverted, full duplex |
| IBUS | 115200 | 32-byte `0x20 0x40`, 14 little-endian channels plus channels 15/16 in high nibbles, 16-bit checksum | 8N1, non-inverted, half duplex at the receiver |
| SBUS | 100000 | 25 bytes, `0x0F` sync, 16 x 11-bit channels LSB-first from byte 1, flags byte 23, footer byte 24 | 8E2, **inverted** |

Parser ownership:

| Provider | Parser |
|---|---|
| CRSF | `main/protocol/crsf/crsf_protocol.c` (CRC8/DVB-S2 and 11-bit unpack are reused, not reimplemented) |
| IBUS | `main/protocol/ibus/ibus_slave.c` (`ibusSlaveProcess()` / `ibusSlaveGetChannels()` are reused) |
| SBUS | `main/rx/rx_sbus.c` (new decoder) |

CRSF raw channel values 172..1811 map linearly onto 1000..2000 us with
rounding and clamping; SBUS uses the same 172..1811 band. IBUS raw servo values
are already microseconds and are clamped to the same band.

SBUS flags: byte 23 bit 1 (`0x02`) is frame lost, bit 2 (`0x04`) is receiver
failsafe. A failsafe frame still carries channel data but publishes
`valid == false`, so the output layer failsafes. Frame lost keeps the frame
valid and sets `linkQuality` to 0. The accepted footer set is `0x00`, `0x04`,
`0x14`, `0x24`, `0x34`.

IBUS publishes `linkQuality = 0` unconditionally until the slave exposes a
link metric; CRSF publishes the `0x14` link-quality byte (0 when no such frame
has been seen).

### 4.1 SBUS inverter caveat

SBUS is inverted at the physical layer. `hal_uart_config_t` has no invert
field, so the driver cannot configure the UART for SBUS polarity. A request
with `rxConfig_t.invertRx == true` (fed from `portConfig_t.serialRxInvert`) is
rejected at `rxApplyConfig()` and logged. An SBUS receiver must be wired
through an external inverter, or configured for a non-inverted output, until
the HAL grows an invert capability. The rejection is deliberate: silently
accepting the request would produce a receiver that never decodes a frame.

### 4.2 No compile-time capability gating

`main/rx` contains no `#if defined(TARGET_RC_SOURCE_*)` and no protocol
conditionals. All three drivers are always compiled and always registered.
Compile-time TARGET macros only supply the default binding that is used when
the runtime view is `NULL` or rejected. Adding a provider is a new vtable
registration, not a new build switch.

## 5. Error handling

- `rxApplyConfig()` returns `false` for an unknown provider, a `uartPort`
  above 1, or SBUS with inversion; the reason is logged through
  `fcLogPrintf()` and the compiled TARGET binding is installed before the
  function returns.
- A rejected provider is never left installed: `selectProvider()` clears the
  published snapshot and runtime summary when the driver cannot be resolved or
  its `init()` returns false.
- `rxInit()` returns false when no driver is selected; `rxProcess()` is a
  no-op in that state and the snapshot keeps `valid == false`.
- `rxGetChannelValue()` returns 0 for an unknown index, so a stale aux read
  cannot wrap onto a valid channel.
- A malformed wire frame is dropped by its parser and does not refresh
  `lastUpdateMs`: CRSF rejects a bad CRC8/DVB-S2 and an impossible length,
  SBUS discards bytes until a `0x0F` sync and discards a frame with an
  unaccepted footer, IBUS rejects a bad 16-bit checksum and keeps the previous
  snapshot.
- An SBUS failsafe frame is published with `valid == false`; the output layer
  is responsible for the failsafe action.
- There is no error code and no global errno; failure is a return value plus a
  logged reason.

## 6. Resource budget

| Item | Value |
|---|---|
| Heap | none; all state is static |
| RAM | 44 B published snapshot, 12 B runtime summary, 8 B receiver config, 25 B SBUS assembly buffer, 32 B SBUS channel buffer; CRSF and IBUS keep their own parser state in their modules |
| Cycles | O(bytes available) per `rxProcess()`; one linear pass per byte, no per-byte allocation |
| Blocking | `rxProcess()` reads with a zero timeout and never waits |

## 7. Tests

Host test binaries (registered in `test/CMakeLists.txt`):

| Binary | Covers |
|---|---|
| `test_rx` | runtime provider acceptance on ports 0 and 1, rejection paths, CRSF 16-channel unpack, CRSF link statistics, channel clamp, runtime provider switch, aux base index |
| `test_rx_sbus` | 11-bit unpack, all accepted footers, failsafe flag, frame-lost flag, bad footer, leading noise, inverted-request rejection |
| `test_rx_ibus` | microsecond clamp, fragmented frame reassembly, checksum error keeps the previous frame, initial state with 16 channels |

Failing-input cases that must be rejected or must leave the previous snapshot:

- unknown provider enum (`PORT_PROVIDER_COUNT`) rejected by `rxApplyConfig()`,
  return false, compiled binding restored.
- `uartPort = 2` rejected by `rxApplyConfig()`, return false; port 2 is the
  receive-only LP UART.
- SBUS with `invertRx == true` rejected by `rxApplyConfig()`, return false.
- SBUS bad header: a byte that is not `0x0F` at frame start is discarded and
  does not start a frame; the decoder resynchronises on the next `0x0F`.
- SBUS invalid footer: a complete 25-byte frame whose byte 24 is outside
  `0x00`, `0x04`, `0x14`, `0x24`, `0x34` is discarded and leaves the snapshot
  untouched.
- SBUS failsafe bit (`0x04`): channels are published but `valid` is false and
  `linkQuality` is 0.
- CRSF CRC mismatch: the parser sets `frame.valid == false`, `rxProcess()`
  does not mark a channel frame and `lastUpdateMs` is not refreshed; a
  truncated or over-long length field is dropped the same way.
- IBUS invalid checksum: the slave keeps the previous snapshot, so `valid`,
  `lastUpdateMs` and channel values are unchanged.
- channel index beyond `channelCount`: `rxGetChannelValue(16)` and
  `rxGetChannelValue(200)` return 0, not a clamped 1000 us.
- `rxApplyConfig(NULL)` is not a failure: it installs the compiled TARGET
  binding and returns true.

Current coverage: every rejection and clamp case above is exercised in
`test_rx`, `test_rx_sbus` or `test_rx_ibus`, except the CRSF bad-CRC drop at
this layer (the parser rejects it, but no rx-level test asserts that
`lastUpdateMs` stays stale) and the SBUS bad-header case, which is covered only
indirectly by the leading-noise test.

## 8. Acceptance evidence

- `test_rx`, `test_rx_sbus` and `test_rx_ibus` pass on the host.
- `rxApplyConfig()` rejection of an unknown provider, of `uartPort = 2` and of
  an SBUS inversion request is visible in the host tests and in the
  `fcLogPrintf()` line.
- A CRSF 0x16 frame with 172/1811/991 raw values yields 1000/2000/1500 us;
  the same frame on port 1 after a port 0 selection still decodes, which
  demonstrates the runtime provider switch.
- Not yet covered: SBUS on real hardware (inverted physical layer, external
  inverter), IBUS on a real receiver chain, and the CRSF bad-CRC drop at the
  rx layer. These remain bench items.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Add an invert capability to `hal_uart_config_t` so SBUS no longer needs an external inverter | not in V0 |
| 2 | Give IBUS a real link-quality metric instead of the constant 0 | V1 |
| 3 | Accept the LP UART (port 2) as an SBUS input once the LP core can decode 100000 baud 8E2 | no |
| 4 | Should `auxChannelIndex > 11` be an error rather than a silent 0 read | silent 0 |
| 5 | Should a receiver-invalid snapshot also zero `linkQuality`, or keep the last value | keep last value |
