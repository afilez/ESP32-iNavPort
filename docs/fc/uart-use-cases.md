# UART Use Cases — Three Business Ports as a Deployment Tradeoff

Status: reference for deployment profiles only. The runtime port/protocol
binding, per-instance parser state and multi-instance model are defined in
`docs/fc/uart-port-decoupling.md`; that document supersedes the boot-time
single-provider statements and the "MSP = receive-only airspeed" wording below
where they conflict.

Half-duplex semantics are defined in
`docs/fc/uart-half-duplex-design.md`. The direction labels in this deployment
table are shorthand; half-duplex is a communication mode, not a single-wire or
native-controller requirement. Protocol half-duplex may run on any port with
the required TX/RX pads, using software echo/turnaround handling.
Applies to: ESP32-C6 (ESP-IDF); `FC_C6_GY87` is the only target
Related: `docs/fc/components/rx-abstraction.md`,
`docs/crsf_pwm_target_design.md` §2.2

The firmware has three business UARTs on ESP32-C6 and two on STM32F401/F411.
Which role each port carries is a deployment choice made from persisted
parameters at boot, or from a committed runtime remap while disarmed, not a
property of the firmware image. The protocol drivers
are compiled in and the receiver provider is selected at runtime. The tradeoff
is real because the port count is finite, not because a role is missing from
the implementation.

## 1. Hardware resources

| Platform | Business port | Peripheral | Pins | Direction | Default use |
|---|---|---|---|---|---|
| ESP32-C6 | 0 | `UART0` | GPIO16 TX / GPIO17 RX | full duplex | receiver link |
| ESP32-C6 | 1 | `UART1` | GPIO6 TX / GPIO7 RX | full duplex | ESC, GNSS or second receiver |
| ESP32-C6 | 3 | `LP UART` | GPIO4 RX; GPIO5 TX pad (capability, not requested by default) | RX by default; duplex when the TX pad is requested | MSP airspeed input (default RX-only) |
| STM32F401/F411 | 0 | `USART1` (`HAL_UART_NUM_0`) | PA9 TX / PA10 RX (AF7) | full duplex | MSP or receiver |
| STM32F401/F411 | 1 | `USART2` (`HAL_UART_NUM_1`) | PA2 TX / PA3 RX (AF7) | full duplex | receiver or telemetry |

The ESP32-C6 has exactly two high-performance UARTs plus the LP UART. The
implementation numbers logical ports 0..3: 0/1/2 are the HP UARTs and 3 is the
LP UART. The LP UART has fixed LP IO MUX pads RX=GPIO4 and TX=GPIO5. On the
LP-MSP targets `TARGET_LP_UART_TX` is `5` because the TX pad exists and is
configurable, while `TARGET_LP_UART_TX_ENABLE` is `0` because the default
airspeed request is receive-only. GPIO5 therefore stays a default PWM candidate
slot until a duplex request enables the TX pad; the allocator then marks that
slot unavailable by UART priority. `TARGET_LP_UART_TX = -1` would mean the board
has no TX pad or cannot configure one, not that GPIO5 is PWM4. The deployment
tables below label it `LP UART`; on the LP-MSP targets port 3 is fixed to MSP and
has no writable `serial_port_N_*` mirror.

STM32F401/F411 has only these two business UARTs; both are full duplex on AF7 pins.

### 1.1 Console cost

| Platform | Console path | Business UART cost |
|---|---|---|
| ESP32-C6 | USB Serial/JTAG | none |
| STM32F401/F411 | `_write()` to USART2 | `_write()` occupies USART2, also business port 1 |

On ESP32-C6 the console is USB Serial/JTAG (`hal_console.c`), so it does not
consume UART0, UART1 or the LP UART. On STM32F401/F411 `_write()` transmits on
USART2, which is also business port 1; console output and that port's device
traffic cannot be independent. A profile that needs port 1 for a device must
accept the console sharing it.

## 2. Role vocabulary and parameters

The live binding is the iNav-shaped `serialConfig` table: one function mask per
port, owned by `main/config/port_config.c`. The six `serial_port_N_*`
parameters are read-only mirrors of ports 0..2; writes are rejected. On the
LP-MSP targets logical port 3 is the LP UART and is fixed to MSP.

| Value | Function | Direction | Typical rate | Carries |
|---|---|---|---|---|
| 0 | `NONE` | — | 0 | port disabled |
| 1 | `MSP` | bidirectional | 115200 | MSP airspeed sensor input or Configurator link |
| 2 | `SERIAL_RX` | full/half/simplex RX by provider | provider rate | RC channels; telemetry in-band where supported |
| 3 | `IBUS_ESC` | half duplex | 115200 | IBUS ESC chain (master) |
| 4 | `GNSS` | full duplex | 9600 8N1 | NMEA in, UBX configuration out |
| 5 | `ESC_SENSOR` | simplex RX | 115200 | ESC telemetry input |
| 6 | `SBUS_OUTPUT` | simplex TX | 100000 8E2 | SBUS servo output |

The legacy parameters below are defined in `main/config/param_defaults.c` and
remain as read-only mirrors of the live table; `portConfigResolve()` derives
the runtime view from `serialConfig`:

| Parameter | Type | Values | Meaning |
|---|---|---|---|
| `serial_port_0_function` | U8 | 0..6 | mirror of the UART0 function |
| `serial_port_1_function` | U8 | 0..6 | mirror of the UART1 function |
| `serial_port_2_function` | U8 | 0..6 | mirror of the HP UART2 function |
| `serial_port_0_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serial_port_1_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serial_port_2_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serialrx_provider` | U8 | 0 = CRSF, 1 = IBUS, 2 = SBUS | primary receiver protocol |
| `serialrx_uart` | U8 | 0 or 1 | legacy fallback when no port carries `SERIAL_RX` |

`serialrx_provider` selects the primary provider. The optional second receiver
uses `receiver2_type` and `serialrx_provider_rx2`; production targets keep
`TARGET_MAX_RC_COUNT` at 1, so only the host tests exercise two independent
instances. The LP UART cannot be a channel source: `rx.c` accepts UART ports
0..1, and the LP-MSP targets fix port 3 to MSP, because the LP UART is
receive-only and carries the airspeed sensor.

Telemetry is not a separate function. CRSF and IBUS telemetry is in-band on the
receiver link and costs no extra port. A separate downlink would have to spend
one of the two full-duplex ports.

## 3. Deployment profiles

The three stock profiles below spend the same three ports differently. Each is
a complete parameter set; "what is lost" is the consequence of the finite port
count, not a disabled feature in the image.

### Profile A — single receiver, telemetry, airspeed

| Port | Function | Role | Baud |
|---|---|---|---|
| UART0 | 2 `SERIAL_RX` | receiver: CRSF, IBUS or SBUS | 420000 / 115200 / 100000 |
| UART1 | 3 `IBUS_ESC` or 0 `NONE` | ESC chain, or spare for a separate telemetry downlink | 115200 / 0 |
| LP UART | 1 `MSP` | MSP airspeed input | 115200 |

Lost: the second receiver, GNSS/navigation, and a spare full-duplex port when
UART1 carries the ESC chain. CRSF and IBUS telemetry is in-band on UART0, so
the telemetry feed itself costs no port.

SBUS needs 100000 baud, 8E2 and inverted signalling. The ESP32-C6 HP/LP UARTs
invert RX in software, so no external inverter is needed there; the
STM32F401/F411 HAL has no inversion control and needs an external inverter.
SBUS RX is receive-only and has no in-band telemetry. SBUS servo output is a separate simplex-TX function (100000 8E2, inverted).

The ESC-chain row is a deployment option: bind UART1 to `IBUS_ESC` through
runtime configuration. The `FC_C6_GY87` default binds UART1 to GNSS.

### Profile B — two receivers, telemetry in-band, airspeed

| Port | Function | Role | Baud |
|---|---|---|---|
| UART0 | 2 `SERIAL_RX` | primary receiver | provider rate |
| UART1 | 2 `SERIAL_RX` | secondary receiver | provider rate |
| LP UART | 1 `MSP` | MSP airspeed input | 115200 |

Lost: GNSS/navigation, the ESC chain, a dedicated telemetry port, and hot
failover between the two receivers. Both receivers must use the same provider.
The selected receiver is polled; the other is a cold spare. Telemetry, if used,
is in-band on the selected receiver link.

The current validator admits a duplicate `SERIAL_RX` only on a target that
binds a second receiver-class port (`TARGET_CRSF_ESC_PORT >= 0`, e.g. the CRSF2
image). On the IBUS2 image UART1 is the ESC master, so the same parameter set
is rejected with "Duplicate SERIAL_RX". That is a target-binding check, not a
missing receiver driver.

### Profile C — single receiver, GNSS, airspeed

| Port | Function | Role | Baud |
|---|---|---|---|
| UART0 | 2 `SERIAL_RX` | receiver: CRSF, IBUS or SBUS | 420000 / 115200 / 100000 |
| UART1 | 4 `GNSS` | NMEA in, UBX configuration out | 9600 8N1 |
| LP UART | 1 `MSP` | MSP airspeed input | 115200 |

Lost: the telemetry feed, the ESC chain, the second receiver, and the spare
port. UART1 is spent on GNSS. A CRSF receiver can still carry telemetry
in-band, but this profile does not provision a telemetry feed.

### 3.1 Parameter sets

| Parameter | A | B | C |
|---|---|---|---|
| `serial_port_0_function` | 2 (`SERIAL_RX`) | 2 (`SERIAL_RX`) | 2 (`SERIAL_RX`) |
| `serial_port_0_baud` | 420000 / 115200 / 100000 | 420000 | 420000 / 115200 / 100000 |
| `serial_port_1_function` | 3 (`IBUS_ESC`) or 0 (`NONE`) | 2 (`SERIAL_RX`) | 4 (`GNSS`) |
| `serial_port_1_baud` | 115200 or 0 | 420000 | 9600 |
| LP UART (port 3, fixed) | MSP | MSP | MSP |
| `serialrx_provider` | 0 / 1 / 2 | 0 (CRSF) | 0 / 1 / 2 |
| `serialrx_uart` | 0 | 0 (primary) or 1 (secondary) | 0 |

## 4. Why a profile change is not a rebuild

Every driver is compiled into the image. `main/CMakeLists.txt` lists the MSP,
CRSF, IBUS and GNSS sources unconditionally; the receiver abstraction links the
CRSF, IBUS and SBUS drivers unconditionally. A profile does not select source
files, and no `#if` gates a capability. The `#if` guards that remain describe
platform facts (which pads exist, whether the LP UART is present) and the
target's compiled defaults; they do not choose a profile or remove a driver.

At boot the firmware reads the persisted table, resolves it, installs it, and
then initialises the ports:

```
paramInit -> storageLoad -> portConfigResolve -> uartSetPortConfig
          -> serialInit -> portConfigSetRuntimeApply -> rxApplyConfig
          -> uartInit -> mspSerialInit -> rxInit -> crsfTelemInit(NULL)
```

`portConfigResolve` validates the live `serialConfig` table. `uartSetPortConfig`
installs the resolved view; `serialInit` clears the usage table; `uartInit`
opens the non-RX runtime ports; `mspSerialInit` allocates one MSP context per
`FUNCTION_MSP` record; `rxInit` opens the receiver ports. An invalid table
prints the reason and falls back to the compiled TARGET defaults instead of
refusing to boot.

A committed table is no longer deferred to a reboot. The commit hook closes and
reopens only the changed usage records and reinitialises the MSP, RX, GNSS,
ESC and CRSF consumers while disarmed; an armed remap is refused. `save`
persists the table for the next boot. The `serial` command takes a port, a
function mask (or `+`/`-` bit) and optional baud indices; run `serial` with no
arguments to print the live table. Leaving a port at `NONE` with baud 0 is the
supported way to disable it.

## 5. What is genuinely impossible

Two things are hardware or boot-configuration facts, not missing code:

1. **Automatic primary/secondary receiver failover.** Production images keep
   `TARGET_MAX_RC_COUNT` at 1, so only one receiver instance is polled. A
   committed serial-table change can rebind the provider/port at runtime while
   disarmed (the commit hook re-runs `rxApplyConfig`/`rxInit`), but that is a
   deliberate rebind, not autonomous failover. Two independent instances are
   exercised only by the host tests and by targets that raise the limit.
2. **A fourth full-duplex port on ESP32-C6.** The chip exposes UART0, UART1 and
   the LP UART. The LP UART has only the GPIO4 receive pad wired and its TX is
   disabled, so there is no third full-duplex pair. A fourth full-duplex link
   needs another MCU, an external UART, or a mux that shares an existing port.

## 6. Verification status

| Profile / variant | Status | Evidence |
|---|---|---|
| A — IBUS 115200 + IBUS ESC | historical bench evidence | Earlier IBUS bridge bench run (target since removed); not reproducible with the `FC_C6_GY87` default |
| A — CRSF 420000 | verified with host injector | `tools/crsf_host` on a CH340 at 420000; occasional CRC errors, valid frames still decode |
| A — SBUS 100000 inverted | host-test only | `test_rx_sbus`; no hardware capture; external inverter required |
| B — two receivers | unverified | parameter set only; needs a target that admits a second receiver-class port |
| C — GNSS NMEA | unverified | parameter set only; GNSS role not yet exercised on the C6 PWM images |

The receiver provider selection and the `rxInit` binding are described in
`docs/fc/components/rx-abstraction.md` (S1 evidence draft:
`docs/fc/evidence/S1/rx-abstraction.md`). The pin budget is in
`docs/crsf_pwm_target_design.md` §2.2. The parallel worktree and gate process
that produced the host and bench evidence was retired on 2026-11-03; its
records remain in the `docs/fc/TASKS.md` history and in git history.

## 7. Host-side TCP bridge for the Configurator

The desktop Configurator talks to the board over TCP `192.168.64.18:3001` and
reconnects on tab switches and request timeouts. `tools/tcp_serial_bridge.py`
multiplexes those TCP sessions onto one USB-Serial/JTAG handle:

```bash
python3 tools/tcp_serial_bridge.py \
  --device /dev/ttyACM0 --baud 115200 \
  --listen-port 3001 --bind 0.0.0.0 \
  --log /tmp/msp_bridge.log
```

Those are the defaults, so `python3 tools/tcp_serial_bridge.py` is equivalent.
The device is the ESP32-C6 console (CLI and MSP on USB-Serial/JTAG), not one of
the three business UARTs in §1. Every connected client receives every serial
byte from one reader thread; client writes are serialized with a lock, so
several Configurator sessions can share the link. A client disconnect removes
only that client. The log is append-only, one line per direction with a
millisecond timestamp and the raw bytes in hex (`->` host to board, `<-` board
to host), which keeps MSP captures usable.

### 7.1 Why the serial port is opened once

Opening the USB-Serial/JTAG CDC-ACM device toggles DTR/RTS, and the ESP32-C6
treats that transition as a reset request: every open costs one reboot, visible
as a fresh `rst:0x15 (USB_UART_HPSYS)` boot banner. A bridge that opens the port
per TCP client therefore resets the board on every Configurator reconnect, and
the reconnect appears as a disconnect loop. This bridge opens the port once at
startup with `dsrdtr=False` and `rtscts=False`, then explicitly deasserts
`dtr` and `rts`; connect and disconnect of a TCP client never touch the serial
device.

The limit is explicit rather than hidden: pyserial does deassert both lines
during `open()`, but it does so after the tty is activated, so the observed
reset pulse still occurs once per open. The bridge's own startup therefore may
reset the board once and logs that boot banner; nothing downstream of the
single open does. On a pseudo-terminal the modem-control ioctls are rejected,
and the bridge logs that instead of failing, which allows a PTY smoke test.

Verification (2026-10-27, ESP32-C6 on USB-Serial/JTAG): five consecutive TCP
connect/disconnect cycles each answered `$M<\x00\x01\x01` (MSP_API_VERSION)
with `$M>\x03\x01\x00\x02\x05\x05` (protocol 0, API 2.5); no `ESP-ROM`,
`cpu_start` or `app_main` line appeared in the log during those reconnects.
