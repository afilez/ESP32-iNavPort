# UART Half-Duplex — Design Preparation

Status: authoritative design decision for communication mode vs physical layer.
Date: 2026-11-07.
Scope: UART/port configuration, protocol consumers, TARGET capability, and the
C6 implementation strategy. This is a design constraint, not a new protocol
or a new hardware feature.

Implementation note 2026-11-07: the core communication-mode model and the
SBUS servo output are implemented in the working tree. See section 12 for the
implemented surface and remaining verification gaps.

Currentness note 2026-12-29: the design remains authoritative for the
communication-mode/physical-layer split. Later additions include JETIEXBUS RX
plus paired Ex Telemetry on the same 125000 8N1 half-duplex model and the
external diode/isolation circuit; current host suite is 127/127, while bench
waveform/echo checks remain unverified. See `jeti-exbus-telemetry-design.md`
and `docs/fc/components/r4-rx-jetiexbus.md`.

This document exists because previous reviews repeatedly conflated three
independent things:

1. **communication mode** — simplex TX, simplex RX, half-duplex, full-duplex;
2. **controller mode** — native RS485 auto-direction, normal UART, etc.;
3. **physical layer / external circuit** — single wire, separate TX/RX,
   RS485 transceiver, CAN bridge, back-to-back wiring, etc.

They must not be collapsed into one "port direction" property.

## 1. Decisions

### D1. Half-duplex is a protocol/communication mode

Half-duplex means both directions exist but are not used simultaneously:
the sender does not process inbound data as normal traffic while transmitting,
and a receiver does not transmit while the peer owns the bus. It is a property
of the protocol/consumer pairing, not of the UART pin count.

### D2. Configuration must accept and propagate half-duplex

A configuration surface that supports half-duplex must:

- accept a half-duplex request;
- preserve it and pass it to the consumer/protocol implementation;
- reject only when a required physical capability is absent;
- never reject merely because the chip has no native half-duplex controller;
- never silently ignore the request and fall back to full-duplex semantics.

"Accept and pass" is mandatory. "Ignore but still allow the port" is not
acceptable because the protocol layer may then transmit while receiving or
parse its own echo as peer traffic.

### D3. Full-duplex UART hardware can implement half-duplex communication

A normal full-duplex UART with independent TX and RX is sufficient:

- TX phase: write the frame, ignore/drain local echo, do not treat inbound
  bytes as a peer request;
- RX phase: do not transmit, parse the peer frame;
- turnaround: protocol timing/frame boundary; optional guard time;
- if the external circuit does not loop TX back into RX, no echo exists and
  the implementation must still work;
- if the external circuit is single-wire and loops TX into RX, the local echo
  is filtered.

This is already demonstrated by the current IBUS implementation; see section 3.

### D4. Native half-duplex is an optional optimization, not a prerequisite

Native support (for example HP UART RS485 half-duplex with RTS/DE control)
may be used when the board provides the required direction/transceiver
hardware. It is not a configuration gate. The absence of native support on
LP UART does not make protocol-level half-duplex invalid.

### D5. Physical layer belongs to TARGET and the external circuit

The firmware must not force a single-wire physical implementation. The
physical layer may be:

- one wire with external half-duplex circuitry;
- separate TX/RX wires wired back-to-back externally;
- an RS485 transceiver/bridge;
- a CAN bridge that presents a UART-facing interface;
- any other external implementation.

The firmware sees UART behavior. Whether the external circuit loops TX to RX,
adds a direction buffer, or uses a transceiver is outside the protocol model.
If the external circuit needs a direction-control GPIO, TARGET must expose
that capability; if it does not, echo filtering and protocol timing are
enough.

### D6. Half-duplex is not TX-only and not RX-only

Half-duplex uses both TX and RX over time. `TX_ONLY` and `RX_ONLY` are
simplex communication modes. Neither may be used as a substitute for
`HALF_DUPLEX`.

In particular:

- IBUS receiver + telemetry is half-duplex; it is not TX-only.
- ESC telemetry is simplex RX.
- SBUS servo output is simplex TX.
- SBUS receiver plus SBUS servo output is full-duplex simultaneous
  (separate directions), not half-duplex.

### D7. Only physical insufficiency may reject a half-duplex request

Examples of valid rejection causes:

- the target exposes no TX pad and no external path for TX;
- the target exposes no RX pad and no external path for RX;
- the requested pins conflict with another required function and no
  alternative exists;
- the target explicitly declares the port non-bidirectional.

Invalid rejection causes:

- "LP UART has no RS485 mode";
- "the chip has no native half-duplex controller";
- "the board has no single-wire transceiver";
- "SBUS is not implemented yet";
- "the config tool does not have a native field for it".

### D8. Same-UART RX_SERIAL | SERVO_SERIAL requires SBUS provider

`RX_SERIAL` is a port function, not a receiver protocol.  The project
extension `RX_SERIAL | SERVO_SERIAL` is accepted and persisted only when the
resolved `serialrx_provider` is `SBUS`; both RX and TX then use 100000 8E2 with
inversion, so the single UART can receive SBUS and transmit SBUS servo frames
simultaneously.  A CRSF 420000 or IBUS 115200 receiver cannot share the same
UART with 100000-baud SBUS output: those combinations are rejected by mask and
serial-config validation instead of being stored as a latent invalid view.

Standalone `SBUS_OUTPUT` remains valid at its own 100000-baud rate and is
independent of `serialrx_provider`.  The active runtime still checks the live
usage record (FULL_DUPLEX, TX inversion, 100000 baud) before transmitting.

## 2. Vocabulary and layer boundaries

| Term | Meaning | Owner |
|---|---|---|
| Simplex TX | one direction only, transmit | protocol/consumer |
| Simplex RX | one direction only, receive | protocol/consumer |
| Half-duplex | both directions, alternating; no simultaneous use | protocol/consumer |
| Full-duplex | both directions simultaneously | protocol/consumer |
| Native half-duplex | controller-assisted direction/turnaround | UART/TARGET implementation detail |
| Single-wire | one physical conductor | external circuit / TARGET |
| Differential / RS485 | electrical physical layer | external circuit / TARGET |
| Echo | local TX observed on RX | external circuit; handled by implementation |

A port is a resource. Its physical pads and optional direction capability are
TARGET facts. The required communication mode comes from the protocol/consumer
request. Runtime behavior is the result of those two, never a pre-declared
"this port is RX-only" or "this port is TX-only" label.

## 3. Current IBUS evidence

The current IBUS RX path already implements software half-duplex on a normal
UART; this is the reference implementation for the model.

- `main/rx/rx_ibus.c` binds the IBUS receiver instance to `ibusSlaveState_t`
  and reads through the serial usage table.
- `main/protocol/ibus/ibus_slave.c`:
  - `sendFrame()` writes through `serialWrite()` (enqueue only) and arms no
    RX state; telemetry is best-effort and the firmware never retries;
  - `ibusSlaveProcessState()` reads one byte at a time and feeds every byte to
    the parser; no received byte is dropped because the slave transmitted a
    response;
  - a hardware half-duplex UART does not necessarily loop its own TX back into
    RX; whether an echo exists depends on the board circuit and must not be
    assumed;
  - no count-based discard, content matching or prefix replay exists, and the
    firmware adds no fixed turnaround delay; bus direction/turnaround belongs
    to the external circuit and TARGET;
  - the parser handles both the 32-byte servo frame and the 4-byte telemetry
    request, resynchronising after response-shaped noise.
- `main/protocol/ibus/ibus_protocol.c` (a separate sensor path, not the active
  RX parser) writes through `uartWriteIBUS()` and then does exact-match echo
  handling.  That is a circuit-specific heuristic for that path; it is not
  evidence that the hardware echoes, and it is not the active RX model.
- `main/uart/uart_manager.c` `uartWriteIBUS()` waits for TX done before the
  caller inspects RX; the `ibus_slave` RX path does not use it.
- `main/config/pin_plan.c` requests TX for `SERIAL_RX` when the provider is
  IBUS, because telemetry responses need TX even though the primary traffic is
  RX. This is not TX-only.

No `UART_MODE_RS485_HALF_DUPLEX` is used by this path. The behavior is
protocol-level half-duplex over a full-duplex UART, exactly as described in
D3 and D5.

Therefore, "the current firmware has no half-duplex" is false. The correct
statement is:

> The IBUS protocol already implements half-duplex in software. What is
> missing is a general, configurable half-duplex mechanism and an explicit
> configuration surface, not the basic ability to do half-duplex at all.

## 4. C6 platform notes

### HP UART0 / UART1

- ESP-IDF exposes `UART_MODE_RS485_HALF_DUPLEX` for HP UARTs.
- It is a controller-assisted half-duplex mode controlled by an RTS/DE path;
  it requires a suitable external transceiver/direction circuit.
- It is optional. If the board does not provide the direction path, use normal
  full-duplex UART plus software half-duplex.

### LP UART (virtual port 2)

- The LP UART is a cut-down controller and does not provide RS485/IrDA modes;
  ESP-IDF accepts only normal UART mode on it.
- This is not a reason to reject half-duplex configuration. A normal LP UART
  with TX and RX plus protocol-level echo/turnaround is sufficient, subject to
  the physical circuit.
- If the external circuit needs a direction GPIO and the target has no such
  pin, that is a physical/TARGET limitation, not a "no native half-duplex
  mode" limitation.

### External bridge

RS485, CAN, or other external bridges may change the electrical layer. The
firmware model applies only when the bridge presents a UART-facing endpoint.
A native CAN controller is not a UART and is outside this document.

## 5. Required direction model (design target)

The eventual implementation should expose three independent facts:

```text
communication_mode:
  SIMPLEX_TX | SIMPLEX_RX | HALF_DUPLEX | FULL_DUPLEX

port_capability (TARGET):
  tx_pad, rx_pad, direction_pad, native_half_duplex_hint,
  external_circuit_notes

runtime:
  active TX consumers, active RX consumers,
  echo policy, turnaround policy
```

The exact C types and configuration storage are open; iNav's
`serialConfig_t` has no half-duplex field, and this project must not pretend
that it does. If a local extension is needed, it must be documented as a
project extension and must preserve iNav wire compatibility for the serial
function mask.

## 6. Required behavior

For a half-duplex consumer:

1. Allocate both TX and RX for the port; do not set `txOnly` or `rxOnly`.
2. Transmit only when the protocol allows the local side to own the bus.
3. During local transmission, drain or ignore local echo; do not parse it as
   a peer request.
4. After transmission, restore receive processing at the protocol-defined
   turnaround point; optionally flush a bounded echo/turnaround tail.
5. If no echo exists, do not wait for echo; parse real traffic normally.
6. If a real peer frame arrives during local transmission, the protocol's
   framing/timing rules decide whether it is queued, discarded, or treated as
   a collision. Do not assume echo filtering alone is a full bus arbitration
   scheme.
7. The protocol layer may call a reusable helper, but the helper must support
   both echo and no-echo circuits.

## 7. Anti-patterns (do not repeat)

The following are explicitly rejected:

1. Treating half-duplex as equivalent to single-wire.
2. Treating single-wire as equivalent to half-duplex.
3. Rejecting a half-duplex request because the SoC lacks native RS485 mode.
4. Silently ignoring a half-duplex request and opening a normal full-duplex
   port without telling the consumer.
5. Modeling half-duplex as `TX_ONLY` or `RX_ONLY`.
6. Requiring an external RS485 transceiver when the protocol only needs
   UART-level half-duplex behavior.
7. Assuming local echo always exists; full-duplex wiring may have none.
8. Assuming a full-duplex circuit can carry simultaneous SBUS RX and SBUS
   servo TX *and* that this is the same as IBUS half-duplex; they are
   different communication modes.
9. Claiming "current firmware has no half-duplex" while IBUS already filters
   echo and implements request/response timing.
10. Inventing a new native-mode capability gate instead of accepting the
    protocol request and selecting an implementation.

## 8. Open decisions (must be settled before implementation)

1. **Configuration surface**: where the half-duplex flag lives. `serialConfig`
   has no such field; a local per-port extension or a consumer-level setting
   must be chosen and documented. Do not add a fake iNav field.
2. **Reusable helper boundary**: whether echo/turnaround lives in
   `main/uart/serial_port.c`, a protocol helper, or both. IBUS already works;
   avoid duplicating it for each protocol.
3. **Native optimization policy**: when to use HP RS485 half-duplex
   automatically versus always use software half-duplex. Native use must not
   change protocol semantics.
4. **SBUS extension**: SBUS RX plus SBUS servo output on one UART is
   full-duplex simultaneous and is not supported by iNav.  It is a project
   extension (D8): the mask is accepted only when `serialrx_provider` is
   `SBUS` (100000 8E2 both directions); CRSF/IBUS combinations are rejected
   at configuration validation.  It is not half-duplex.
5. **Pin-plan behavior**: half-duplex must allocate both TX and RX; identify
   how a freed direction is returned when a simplex function is selected.
6. **Tests**: echo/no-echo, turnaround, config acceptance, LP/HP capability
   behavior, and the existing IBUS regression.

## 9. Acceptance criteria for a future implementation

- A half-duplex request is accepted on an LP UART and on an HP UART when the
  required pads exist.
- A half-duplex request is not rejected solely for lack of native controller
  mode.
- IBUS RX + telemetry keeps parsing every received byte on a no-echo circuit;
  the design does not assume a local echo and does not drop bytes by a
  transmitted-length count.
- Half-duplex uses both TX and RX; no `txOnly`/`rxOnly` shortcut is introduced.
- Simplex TX and simplex RX still work without allocating an unused direction.
- Existing serial function masks and iNav wire behavior remain unchanged.
- The external physical layer is not hard-coded in protocol code.

## 10. References

- Current IBUS implementation: `main/protocol/ibus/ibus_slave.c`,
  `main/protocol/ibus/ibus_protocol.c`, `main/rx/rx_ibus.c`,
  `main/config/pin_plan.c`.
- Platform UART: `main/uart/uart_manager.c`, `main/uart/serial_port.c`,
  `main/uart/serial_port.h`.
- iNav mode model: `tools/reference/inav/src/main/drivers/serial.h` (`MODE_TX`, `MODE_RX`,
  `MODE_RXTX`, `SERIAL_BIDIR`), `tools/reference/inav/src/main/rx/ibus.c`,
  `tools/reference/inav/src/main/io/servo_sbus.c`.
- ESP-IDF: `components/hal/include/hal/uart_types.h`
  (`UART_MODE_RS485_HALF_DUPLEX`), `components/esp_driver_uart/src/uart.c`
  (LP UART accepts only normal mode), and the LP UART documentation.
- Related project docs: `docs/fc/uart-port-decoupling.md`,
  `docs/fc/uart-use-cases.md`, `docs/fc/pin-resource-architecture.md`.

## 11. One-sentence rule

> Half-duplex is a protocol/communication mode; accept and propagate it,
> implement it on a normal full-duplex UART with echo/turnaround handling if
> needed, and leave single-wire/RS485/CAN to the external circuit.

## 12. Implementation status (2026-11-07)

Implemented in the working tree:

- `serialCommMode_t` (`FULL_DUPLEX`, `HALF_DUPLEX`, `SIMPLEX_TX`,
  `SIMPLEX_RX`) is carried by `portConfigPort_t` and `serialPortUsage_t`.
- `serialOpen()` and `serialPlatformOpen()` take the mode instead of a
  receive-only boolean. `serialRead()` rejects a SIMPLEX_TX port and
  `serialWrite()` rejects a SIMPLEX_RX port.
- Direction-aware pin allocation: TX-only does not request RX, RX-only does
  not request TX, half/full duplex requests both.
- Function/provider derivation:
  - ESC_SENSOR and SBUS RX: SIMPLEX_RX;
  - IBUS RX and IBUS_MASTER: HALF_DUPLEX;
  - CRSF RX, MSP, GNSS: FULL_DUPLEX;
  - SBUS_OUTPUT alone: SIMPLEX_TX;
  - RX_SERIAL + SBUS_OUTPUT: FULL_DUPLEX only with provider SBUS
    (100000 8E2 both ways); CRSF/IBUS combinations rejected with an explicit
    error.
- `PORT_FUNCTION_SBUS_OUTPUT` maps iNav `SERIAL_FUNCTION_SERVO_SERIAL`
  (bit 22). The raw iNav mask remains the persisted form.
- `RX_SERIAL | SERVO_SERIAL` is accepted as a documented project extension
  only when `serialrx_provider` is `SBUS`; it is not an iNav sharing rule.
  This is the full-duplex SBUS RX + SBUS servo TX case, not half-duplex.
- `main/protocol/sbus/sbus_output.[ch]` builds 25-byte V1 frames (16 x
  11-bit LSB-first channels, flags, end byte) and uses the non-blocking
  `serialTryWrite()` when the TX buffer accepts the whole frame.  Standalone
  `SBUS_OUTPUT` records are validated as 100000 baud, 8E2, inverted TX,
  simplex TX.  The RX+SBUS extension remains supported.
- `servo_protocol` (PWM/SBUS/SBUS_PWM) selects the output mode.  Pure SBUS
  allocates no servo PWM slots and sends the 16-channel servo span directly;
  SBUS_PWM drives both PWM and SBUS; PWM does not update or send SBUS.
- `rc_output` updates SBUS channels from the servo list (not motor slots) and
  sets the failsafe flag/channel values; `fc_main` initializes and processes
  the module only when the selected mode uses SBUS.
- Host suite: 125 tests pass, including SBUS frame/encoding/clamp/backpressure
  tests and protocol mode tests. `tools/verify.sh` passes and the
  FC_C6_GY87 IDF build passes.

Remaining gaps:

- No bench verification of the 100000 8E2 inverted TX waveform, external
  single-wire circuit, or a real SBUS servo.
- The IBUS RX path's no-echo parsing and bus-turnaround ownership are still
  protocol-specific; a generic reusable half-duplex helper was not extracted.
- No explicit user-facing persisted duplex field; mode is derived from the
  function/provider, preserving iNav wire compatibility. A local explicit
  override remains an open extension.
- Native HP UART RS485 auto-direction is not used; software mode is the current
  implementation.
