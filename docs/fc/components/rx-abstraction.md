# RX — Receiver Abstraction

Status: implemented; host-tested; two-instance hot standby is host-tested with
limited bench observation, no full HIL/oscilloscope validation
Layer: L2
Milestone: V0
Depends on: H4, P3, C1, O3

## 1. Purpose

One runtime-selected receiver provider feeds a protocol-neutral channel
snapshot. The layer replaces the former `main/rc/rc_source.c`, which chose a
provider behind `#if defined(TARGET_RC_SOURCE_*)` and which could refuse a
runtime request when the build had not compiled that protocol in.

`main/rx` owns provider selection, the iNav-shaped `rxRuntimeConfig_t` and the
conversion of wire values to microseconds. It does not own any protocol
parser: CRSF, IBUS, SBUS and JETIEXBUS decoding stay in their protocol or driver
modules.
There is no driver vtable: `serialRxInit()` switches on the provider and the
provider init installs `rcReadRawFn` / `rcFrameStatusFn` / `rcProcessFrameFn`
on that instance's runtime (iNav 7.1.0-RC1 `src/main/rx/rx.c:183-265`).

## 2. Responsibilities

- Install the resolved receiver view (`rxApplyConfig()`) and select one of the
  linked providers at runtime.
- Reject a view that names an unknown provider, a UART id outside the port
  model, or an SBUS request whose port does not support RX inversion, and
  restore the compiled TARGET binding.
- Drain every open instance's UART once per `rxProcess()` call.
- Publish one `rcChannels_t` snapshot in 1000..2000 us from the selected
  instance; all instances invalid means `valid == false` (global failsafe).
- Run up to two receiver instances, optionally the same protocol, with the
  local fork's priority, failsafe-channel window and 200 ms anti-flap rule.
- Clamp channel reads; a zero or missing slot resolves to the iNav neutral
  default (1500 us; throttle 1000 us).
- Keep the canonical AERT order on channel indices 0..3 and map auxiliary
  index `N` onto channel `NON_AUX_CHANNEL_COUNT + N`.

The pump rate is not uniform. `rxProcess()` is called from the `control` slot
(`main/fc_main.c`), whose rate follows `looptime` (default 5000 us = 200 Hz),
and that call is what drains every open instance's UART and refreshes the
snapshot. `rxServiceIbus()` is a separate conditional 1 kHz task (scheduler
slot `rx-ibus`/`ibus-telemetry`, registered at boot only when an IBUS RX or
telemetry port is active) that polls the IBUS slave decoder and telemetry
output. `rxServiceJeti()`/`jetiTelemProcess()` run in the conditional 500 Hz
`rx-jeti` task when `JETIEXBUS` is the boot receiver provider.

## 3. Interface

`main/rx/rx.h`:

| Type | Members | Meaning |
|---|---|---|
| `rxProvider_e` | `RX_PROVIDER_NONE`, `RX_PROVIDER_CRSF`, `RX_PROVIDER_IBUS`, `RX_PROVIDER_SBUS`, `RX_PROVIDER_JETIEXBUS` | runtime provider id |
| `rxConfig_t` | `provider`, `uartPort`, `baud`, `invertRx`, `invertSupported`, `failsafeChannel`, `failsafeMinUs`, `failsafeMaxUs` | resolved per-instance configuration |
| `rxRuntimeConfig_t` | `channelCount`, `rxSignalTimeoutMs`, `rcReadRawFn`, `rcFrameStatusFn`, `rcProcessFrameFn`, `rcGetLinkQualityFn`, `instanceIndex`, `provider`, `uartPort`, `baud`, `frameData` | per-instance runtime (iNav 7.1.0-RC1 `rx.h:167-180` plus the fork's `protocolInstanceIndex`) |
| `rxRuntimeState_t` | `provider`, `uartPort`, `baud`, `channelCount`, `valid`, `lastUpdateMs`, `linkQuality`, `activeInstance` | summary of the published snapshot |
| `rcChannels_t` | `channel[16]` (`rcChannel_t{raw,data,expiresAt}`), `count`, `valid`, `lastUpdateMs`, `linkQuality` | shared snapshot (`main/rc/rc_channels.h`) |

```c
bool rxApplyConfig(const portConfig_t *cfg);
bool rxInit(void);
void rxProcess(void);
bool serialRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
bool rxUpdateCheck(uint32_t nowMs);
const rcChannels_t *rxGetChannels(void);
uint16_t rxGetChannelValue(uint8_t channel);
const rxRuntimeState_t *rxGetRuntimeState(void);
```

`rxRuntimeConfig` and (when `RX_INSTANCE_MAX == 2`) `rxRuntimeConfig_2` are
the two static instances, mirroring the fork's `rxRuntimeConfig` /
`rxRuntimeConfig_2` pair. Frame status bits are the iNav set
`RX_FRAME_COMPLETE`, `RX_FRAME_FAILSAFE`, `RX_FRAME_DROPPED`, and
`RX_FRAME_PROCESSING_REQUIRED`.

`rxGetChannelValue()` is 0-based: values below 1000 us read as 1000, values
above 2000 us read as 2000, and a zero/missing slot resolves to the iNav
neutral default (1500 us; throttle 1000 us). `rxGetChannels()` and
`rxGetRuntimeState()` never return `NULL`.

`NON_AUX_CHANNEL_COUNT` is 4. AERT occupy channel indices 0..3; auxiliary
channel `N` (0-based) is channel `NON_AUX_CHANNEL_COUNT + N`, so aux 0 is
channel 4.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Clamp / out-of-range behaviour |
|---|---|---|---|---|---|
| `rxConfig_t.provider` | `rxProvider_e` | `RX_PROVIDER_CRSF` (1) | `RX_PROVIDER_SBUS` (3) | 1 enum value | `RX_PROVIDER_NONE` and any value outside the enum are rejected by `rxApplyConfig()`; the compiled TARGET binding is installed and the call returns false |
| `rxConfig_t.uartPort` | `uint8_t` virtual UART port | 0 | 2 | 1 port | virtual ids 0..2 are accepted (0/1 = first/second UART, 2 = target third UART: LP UART on C6); only `>= PORT_CONFIG_PORT_COUNT` is rejected. Whether the port can open and carry the provider stream is decided by the runtime open result |
| `rxConfig_t.invertRx` | `bool` | false | true | 1 | `true` with `RX_PROVIDER_SBUS` is rejected when the resolved port reports `invertSupported == false`; `true` with CRSF or IBUS is accepted and ignored |
| `channelCount` | `uint8_t` channels | 0 | 16 | 1 channel | every provider publishes 16 after a successful init; with no driver selected the count stays 0. IBUS is clamped to 16 (`count == 0` from the slave defaults to 16, a larger count is clamped). An index `>= channelCount` reads the neutral default (1500 us; throttle 1000 us) |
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
IBUS request at runtime, and the same holds for CRSF, SBUS and JETIEXBUS
(subject to the single-instance/back-end restrictions in §4.3).

`rxApplyConfig()` rules:

| Input | Result |
|---|---|
| `NULL` view | compiled TARGET binding is installed; returns true |
| CRSF, IBUS, SBUS or JETIEXBUS on any valid virtual UART id 0..2 | provider selected; returns true. Acceptance is provider-independent; runtime open decides availability |
| unknown provider enum | rejected, previous view kept, returns false |
| virtual UART id `>= PORT_CONFIG_PORT_COUNT` (0..2 valid) | rejected, previous view kept, returns false |
| SBUS with `invertRx == true` | rejected, previous view kept, returns false |
| `receiver2Type != 0` and a second `FUNCTION_RX_SERIAL` port | back-up instance added; returns true |
| `receiver2Type != 0` but only one RX port | single-RX behaviour; returns true |
| `receiver2Type == 0` | single-RX behaviour even when two RX ports exist |
| back-up provider or port invalid | logged, back-up dropped, primary kept; returns true. `JETIEXBUS` is rejected as RX2 and keeps single RX |

Falling back to the previous view keeps a corrupted parameter blob from leaving
the vehicle without a receiver.

`rxProcess()` drains every open instance's UART until the port reports no more
bytes, then polls frame status and refreshes the published snapshot in the same
call. A frame that completes inside a read is consumed immediately; the byte
that starts the next frame is not discarded.

Provider wire formats:

| Provider | Baud | Frame | Physical layer |
|---|---|---|---|
| CRSF | 420000 | variable-length, type `0x16` carries 16 x 11-bit channels; type `0x14` carries link statistics | 8N1, non-inverted, full duplex |
| IBUS | 115200 | 32-byte `0x20 0x40`, 14 little-endian channels plus channels 15/16 in high nibbles, 16-bit checksum | 8N1, non-inverted, half duplex at the receiver |
| SBUS | 100000 | 25 bytes, `0x0F` sync, 16 x 11-bit channels LSB-first from byte 1, flags byte 23, footer byte 24 | 8E2, **inverted** |
| JETIEXBUS | 125000 | `0x3E` channel frames / `0x3D` telemetry request frames, CRC16, strict `>1000 us` byte gap | 8N1, non-inverted, half-duplex at the receiver (paired Ex Telemetry) |

Parser ownership:

| Provider | Parser |
|---|---|
| CRSF | `main/protocol/crsf/crsf_protocol.c` (CRC8/DVB-S2 and 11-bit unpack are reused, not reimplemented) |
| IBUS | `main/protocol/ibus/ibus_slave.c` (`ibusSlaveProcess()` / `ibusSlaveGetChannels()` are reused; one static decoder, see 4.3) |
| SBUS | `main/rx/rx_sbus.c` (one decoder state per instance) |

CRSF raw channel values 172..1811 map linearly onto 1000..2000 us with
rounding and clamping; SBUS uses the same 172..1811 band. IBUS raw servo values
are already microseconds and are clamped to the same band.

SBUS flags: byte 23 bit 1 (`0x02`) is frame lost, bit 2 (`0x04`) is receiver
failsafe. A failsafe frame still carries channel data but publishes
`valid == false`, so the output layer failsafes. Frame lost keeps the frame
valid and sets `linkQuality` to 0. The accepted footer set is `0x00`, `0x04`,
`0x14`, `0x24`, `0x34`.

IBUS has no link-quality metric; `rx_ibus.c` leaves the generic null
link-quality callback, and CRSF publishes the `0x14` link-quality byte (0 when
no such frame has been seen).

### 4.1 SBUS inverter caveat

SBUS is inverted at the physical layer. Since r72 the HAL can invert a UART
line (`uart_set_line_inverse()`), and `rxInit()` opens SBUS with RX inversion
set. `rxConfig_t.invertRx` is true for SBUS by construction; when the resolved
port reports `invertSupported == false`, `rxApplyConfig()` rejects the view and
logs it instead of installing a receiver that can never decode a frame. On the
C6 both HP and LP UARTs report inversion support, and on S3 the HP UARTs do, so
no external inverter is needed on ESP32 targets; the retained STM32 sources
report no support and would still need one.

### 4.2 No compile-time capability gating

`main/rx` contains no `#if defined(TARGET_RC_SOURCE_*)` and no protocol
conditionals. All providers are always compiled and always reachable through
the `serialRxInit()` switch. Compile-time TARGET macros only supply the
default binding that is used when the runtime view is `NULL` or rejected.
Adding a provider is a new `case` plus its init/read/frame-status functions,
not a new build switch.

`TARGET_MAX_RC_COUNT` gates the number of runtime instances. `rx.h` includes
`target_config.h` before applying the fallback, so every translation unit sees
the target's value: otherwise a target definition arrives after `rx.h` has
already defaulted and the protocol arrays and runtime configs would disagree.
The fallback is 1, and 2 in host test builds so the multi-RX path is exercised.
Targets that expose two RX ports must define `TARGET_MAX_RC_COUNT 2`; r68 adds
that to another target. This change does not edit `main/target_config.h`.

### 4.3 Two-instance hot standby (r73)

Mirrors the local iNav fork (`tools/reference/inav`
`src/main/rx/rx.c:88-124`, `522-660`, `720-780`) with one deliberate change:
the instance-to-UART binding is explicit.

- `rxApplyConfig()` collects every `PORT_FUNCTION_SERIAL_RX` port from the
  resolved `portConfig_t` and assigns instance 0 to the **lowest numeric port
  identifier**, instance 1 to the next one. It never scans for the first free
  port and there is no `serialrx_uart_rx2` setting. `serialRxUart` in the view
  is only a legacy hint and does not override the identifier order.
- Instance 0 uses `receiver_type` and `serialrx_provider`; instance 1 uses
  `receiver2_type` and `serialrx_provider_rx2`. `receiver_type` must be
  `SERIAL` (1) before the primary serial receiver is opened; `NONE` (0)
  deliberately leaves the primary idle. `MSP` (2) and `SIM` (3) are stored for
  iNav/Configurator parity but have no backend here, so they also leave the
  serial path idle. `receiver2_type` must be non-zero and a second RX port must
  exist; otherwise behaviour is unchanged single-RX.
- Each instance has its own `rxRuntimeConfig_t`, `multi_rx_data_t` and static
  protocol data. CRSF, S.BUS and IBUS decode independently on two ports; the
  iBUS path keeps `ibusSlaveState_t` inside its per-instance `rx_ibus_data_t`.
  The legacy contextless iBUS compatibility API still binds one default context
  to `TARGET_IBUS_SLAVE_PORT` for the bridge and old tests; it is not the RX
  instance state.
- `rxUpdateCheck()` polls both instances. Selection walks instances by index;
  a valid higher-priority instance always wins. A lower-priority instance may
  only take over after the selected instance has been silent for 200 ms
  (`RX_ANTI_FLAP_MS`, the fork's `DELAY_5_HZ`). Returning to a higher-priority
  instance is immediate, matching the fork.
- `failsafe_channel` / `failsafe_min` / `failsafe_max` drive the primary
  instance and `failsafe_channel_rx2` / `failsafe_min_rx2` / `failsafe_max_rx2`
  drive the back-up. The channel is zero-based, matching the fork's
  `rcStaging[select_config->failsafe_channel]` lookup; the window marks an
  instance ineligible while its selected channel sits strictly inside
  `[min, max]`. The iNav defaults (channel 0, min = max = 0) never match, so
  the window stays inert until bounds are configured.
- All instances ineligible or stale means the published snapshot is
  `valid == false`; the output layer applies global failsafe. A rejected frame
  keeps the last good channel values (the SBUS failsafe frame is the one
  exception: it publishes its decoded values with `valid == false`).
- Takeover/return is pure selection: it never closes a port or reinitialises
  the other instance. `rxInit()` only closes a port whose binding changed.

Limitations:

- `JETIEXBUS` is single-instance only: a `serialrx_provider_rx2=JETIEXBUS`
  backup is rejected by the back-up validation path and the firmware keeps
  single RX. JETI parser/telemetry state is not a dual-RX backend.
- `receiver2_type` values 2 (MSP) and 3 (SIM) are not separate backends here.
  Any non-zero value enables the serial back-up, as required by r73.
- `receiver_type` values 2 (MSP) and 3 (SIM) are not separate backends here.
  Only `SERIAL` opens the serial receiver; `NONE`, `MSP` and `SIM` keep the
  primary serial instance idle rather than silently treating it as `SERIAL`.
- No full HIL, oscilloscope or dual-receiver hardware validation exists. A
  2026-11-22 bench report observed UART0=iBUS + UART1=CRSF failover, but that
  is an observation, not a comprehensive bench matrix.

## 5. Error handling

- `rxApplyConfig()` returns `false` for an unknown provider, a `uartPort`
  outside `0..PORT_CONFIG_PORT_COUNT - 1`, or SBUS on a port without inversion
  support; the reason is logged through `fcLogPrintf()` and the previous view
  is kept before the function returns.
- A back-up that fails validation is logged and dropped; the primary keeps
  running. A protocol init failure closes that instance's port and leaves the
  other instance untouched.
- `rxInit()` returns false when no instance can be opened; `rxProcess()` is a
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
| RAM | 40 B published snapshot, 16 B runtime summary, one `rxConfig_t` per enabled instance, one `multi_rx_data_t` per instance, one `rxRuntimeConfig_t` per instance, plus per-instance protocol state. Protocol state is static: two CRSF parsers, two SBUS assembly/decoded buffers, and one `ibusSlaveState_t` per IBUS RX instance; exact struct sizes follow the current headers |
| Cycles | O(bytes available) per instance per `rxProcess()`; one linear pass per byte, no per-byte allocation, at most two instances |
| Blocking | `rxProcess()` reads with a zero timeout and never waits |

## 7. Tests

Host test binaries (registered in `test/CMakeLists.txt`):

| Binary | Covers |
|---|---|
| `test_rx` | runtime provider acceptance on ports 0, 1 and 3 (LP), rejection paths, CRSF 16-channel unpack, CRSF link statistics, channel clamp, runtime provider switch, aux base index, two CRSF instances bound by ascending port, takeover/return and 200 ms anti-flap, `receiver2_type` gating, missing second port, back-up provider rate/frame, invalid back-up provider, inert default failsafe window |
| `test_rx_sbus` | 11-bit unpack, all accepted footers, failsafe flag, frame-lost flag, bad footer, leading noise, inverted-request rejection, two independent S.BUS decoders with takeover/return |
| `test_rx_ibus` | microsecond clamp, fragmented frame reassembly, checksum error keeps the previous frame, initial state with 16 channels, two IBUS instances keeping independent channels |
| `test_rx_jeti` | JETIEXBUS frame/request decode, CRC/gap boundaries, single-instance RX2 rejection |

Failing-input cases that must be rejected or must leave the previous snapshot:

- unknown provider enum (`PORT_PROVIDER_COUNT`) rejected by `rxApplyConfig()`,
  return false, compiled binding restored.
- `uartPort >= PORT_CONFIG_PORT_COUNT` rejected by `rxApplyConfig()`, return
  false. Virtual port 2 (LP UART on C6) is accepted; only the runtime open
  result decides whether it can carry the stream.
- virtual port 0 (UART0) idle and virtual port 1 (UART1) set to
  `PORT_FUNCTION_SERIAL_RX`: `rxApplyConfig()` succeeds and `rxInit()` opens
  virtual port 1, not virtual port 0.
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
- `rxApplyConfig()` rejection of an unknown provider, of an out-of-range
  `uartPort` and of an SBUS inversion request is visible in the host tests and
  in the `fcLogPrintf()` line. Virtual port 2 (LP UART on C6) is accepted and opens in the
  host mock at the provider baud, which proves configuration acceptance is
  independent of runtime throughput capability.
- A CRSF 0x16 frame with 172/1811/991 raw values yields 1000/2000/1500 us;
  the same frame on port 1 after a port 0 selection still decodes, which
  demonstrates the runtime provider switch.
- Two CRSF instances on ports 0 and 1 bind by ascending identifier even when
  the legacy `serialRxUart` hint names port 1. A back-up frame inside the
  200 ms guard does not take over; after the guard the back-up publishes, and
  a primary frame returns the snapshot immediately. A second back-up takeover
  after another 200 ms proves neither instance was reset.
- Two S.BUS instances decode 1000 us and 2000 us frames on separate ports and
  swap the published snapshot on takeover/return.
- Two IBUS instances keep independent channels (`test_rx_ibus`).
- Failsafe channel/window parameters (`failsafe_channel`, `failsafe_min`,
  `failsafe_max` and the `_rx2` twins) are present in the parameter/PG surface;
  default 0/0/0 leaves the window inert (host tests cover the inert default).
- Not yet covered: a full HIL or oscilloscope run of the two-instance path and
  the CRSF bad-CRC drop at the rx layer. These remain bench/follow-up items.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Add an invert capability to `hal_uart_config_t` so SBUS no longer needs an external inverter | not in V0 |
| 2 | IBUS has no protocol link-quality metric; synthesize one from frame timing if needed | V1 |
| 3 | Can the LP UART (virtual port 2) sustain a given SBUS/CRSF stream once accepted as a runtime serial receiver | runtime open/throughput decides, no config ban |
| 4 | Should `auxChannelIndex > 11` be an error rather than a silent 0 read | silent 0 |
| 5 | Should a receiver-invalid snapshot also zero `linkQuality`, or keep the last value | keep last value |

Bench note for question 3 (2026-11-22, bench report — not a code guarantee): the
bench ran UART0 = IBUS receiver, UART1 = CRSF receiver and LP UART = GNSS, all
three decoding, with dual-receiver failover working: either receiver took over
after the other dropped. The LP UART at CRSF 420000 baud is still unmeasured and
LP ring/FIFO throughput is still unproven, so question 3 stays open.

## Runtime binding (r72)

`rxApplyConfig()` is side-effect free: it validates and stores the view.
`rxInit()` opens each configured serial port through `uart/serial_port.c` with
`FUNCTION_RX_SERIAL`, closing only a port whose provider, baud, inversion or
identifier changed, and refuses a port already owned by another function.
Provider rates are fixed: CRSF 420000 8N1, SBUS 100000 8E2 with RX inversion
(rejected only when the resolved port reports `invertSupported == false`),
IBUS 115200 8N1. No build-time protocol macro participates in the binding.

The r73 back-up adds a second open on the next `FUNCTION_RX_SERIAL` identifier.
`main/rx/rx.c` reads `receiver_type`, `receiver2_type`,
`serialrx_provider_rx2`, `failsafe_channel_rx2`, `failsafe_min_rx2`,
`failsafe_max_rx2` and the primary `failsafe_channel` / `failsafe_min` /
`failsafe_max` directly through a weak `paramGet()` reference: the firmware
links `main/config/param.c`, while the host RX test executables provide a local
stub. `receiver_type` gates the primary serial instance exactly as iNav's
`switch (rxConfig()->receiverType)` does; the other fields gate the optional
second instance as before. This keeps the parameter, storage and port-config
owners untouched.

`duplicateIsAllowed()` in `port_config.c` allows repeated
`PORT_FUNCTION_SERIAL_RX`, so two `SERIAL_RX` requests on distinct virtual
ports pass validation. All three virtual runtime ports have serialConfig rows:
0/1 are the two HP UARTs, and 2 is the target third UART (LP UART on C6, third
HP UART on S3).
