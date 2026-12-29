# UART Use Cases — Three Business Ports as a Deployment Tradeoff

Status: reference for deployment profiles only. The runtime port/protocol
binding, per-instance parser state and multi-instance model are defined in
`docs/fc/uart-port-decoupling.md`; that document supersedes the boot-time
single-provider statements below where they conflict.

Half-duplex semantics are defined in
`docs/fc/uart-half-duplex-design.md`. The direction labels in this deployment
table are shorthand; half-duplex is a communication mode, not a single-wire or
native-controller requirement. Protocol half-duplex may run on any port with
the required TX/RX pads, using software echo/turnaround handling.
Applies to: ESP32-C6 / ESP32-S3 (ESP-IDF); current targets `FC_C6_GY87`,
`FC_C6_NOGYRO` (ESP32-C6) and `FC_S3_GY87` (ESP32-S3)
Related: `docs/fc/components/rx-abstraction.md`,
`docs/archive/crsf_pwm_target_design.md` §2.2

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
| ESP32-C6 | 2 | `LP UART` | GPIO5 TX / GPIO4 RX | full duplex | factory default: MSP airspeed input; runtime-selectable |
| STM32F401/F411 | 0 | `USART1` (`HAL_UART_NUM_0`) | PA9 TX / PA10 RX (AF7) | full duplex | MSP or receiver |
| STM32F401/F411 | 1 | `USART2` (`HAL_UART_NUM_1`) | PA2 TX / PA3 RX (AF7) | full duplex | receiver or telemetry |

The ESP32-C6 has exactly two high-performance UARTs plus the LP UART. The
runtime model has three virtual UART ports, addressed by the same identifiers
the Configurator and MSP use:
- virtual port 0 / identifier 0 -> target first UART (UART0 on C6)
- virtual port 1 / identifier 1 -> target second UART (UART1 on C6)
- virtual port 2 / identifier 2 -> target third UART (LP UART on C6; the
  third HP UART on ESP32-S3)
USB VCP is the non-port identifier 20 and is not one of the three UARTs. The
LP UART has fixed LP IO MUX pads RX=GPIO4 and TX=GPIO5. On `FC_C6_GY87`
`TARGET_LP_UART_TX` is `5` and `TARGET_LP_UART_TX_ENABLE` is `1`, so GPIO5 is
claimed as the UART TX pad and the LP path is full duplex. `TARGET_LP_UART_TX
= -1` would mean the board has no TX pad or cannot configure one, not that
GPIO5 is PWM4. The deployment tables below label virtual port 2 `LP UART`; it
is an ordinary runtime port in `serialConfig_t`, and its factory default is
MSP.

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
port, owned by `main/config/port_config.c`. The legacy `serial_port_N_*` parameters are read-only mirrors; writes are rejected. Virtual port 2 (the C6 LP UART) is an ordinary runtime port whose factory default is MSP.

| Value | Function | Direction | Typical rate | Carries |
|---|---|---|---|---|
| 0 | `NONE` | — | 0 | port disabled |
| 1 | `MSP` | bidirectional | 115200 | MSP airspeed sensor input or Configurator link |
| 2 | `SERIAL_RX` | full/half/simplex RX by provider | provider rate | RC channels; telemetry in-band where supported |
| 3 | `IBUS_MASTER` | half duplex | 115200 | IBUS accessory master: sensor/ESC chain on iNav wire bit 13 |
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
| `serial_port_2_function` | U8 | 0..6 | mirror of virtual port 2 (LP UART on C6) function |
| `serial_port_0_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serial_port_1_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serial_port_2_baud` | I32 | 0, or 1200..5000000 | 0 = auto (target rate) |
| `serialrx_provider` | U8 | 0 = CRSF, 1 = IBUS, 2 = SBUS | primary receiver protocol |
| `serialrx_uart` | U8 | 0..2, or 3 when no port carries `SERIAL_RX` | legacy hint; RX instances bind by ascending `PORT_FUNCTION_SERIAL_RX` identifier |

`serialrx_provider` selects the primary provider. The optional second receiver
uses `receiver2_type` and `serialrx_provider_rx2`. The RX layer defaults
`TARGET_MAX_RC_COUNT` to 1, but all current targets (`FC_C6_GY87`,
`FC_C6_NOGYRO`, `FC_S3_GY87`) set it to 2, so both instances are polled and
selection takes
over after the 200 ms anti-flap window. The 2026-11-22 bench report had
UART0 = IBUS and UART1 = CRSF, with either receiver taking over when the other
disconnected — a bench observation, not HIL or oscilloscope proof. The LP UART
is not the default receiver source; it carries the airspeed sensor.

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
| UART1 | 3 `IBUS_MASTER` or 0 `NONE` | ESC chain, or spare for a separate telemetry downlink | 115200 / 0 |
| LP UART | 1 `MSP` | factory default: MSP airspeed input; runtime-selectable | 115200 |

Lost: the second receiver, GNSS/navigation, and a spare full-duplex port when
UART1 carries the ESC chain. CRSF and IBUS telemetry is in-band on UART0, so
the telemetry feed itself costs no port.

SBUS needs 100000 baud, 8E2 and inverted signalling. The ESP32-C6 HP/LP UARTs
and ESP32-S3 HP UARTs invert lines in hardware (`uart_set_line_inverse`), so no
external inverter is needed on those ESP32 targets; the retained STM32F401/F411
sources have no inversion control and would need an external inverter.
SBUS RX is receive-only and has no in-band telemetry. SBUS servo output is a separate simplex-TX function (100000 8E2, inverted).

The accessory-master row is a deployment option: bind UART1 to `IBUS_MASTER`
(function value 3, iNav wire bit 13) through runtime configuration. The
`FC_C6_GY87` default binds UART1 to GNSS.

### Profile B — two receivers, telemetry in-band, airspeed

| Port | Function | Role | Baud |
|---|---|---|---|
| UART0 | 2 `SERIAL_RX` | primary receiver | provider rate |
| UART1 | 2 `SERIAL_RX` | secondary receiver | provider rate |
| LP UART | 1 `MSP` | factory default: MSP airspeed input; runtime-selectable | 115200 |

Lost: GNSS/navigation, the ESC chain and a dedicated telemetry port. Both
receivers must use the same provider. The primary is selected and the back-up
is polled; selection takes over after the 200 ms anti-flap window. The
2026-11-22 bench report had UART0 = IBUS and UART1 = CRSF, and either receiver
took over when the other disconnected; HIL and oscilloscope validation are still
pending. Telemetry, if used, is in-band on the selected receiver link.

The validator accepts a duplicate `SERIAL_RX`: `duplicateIsAllowed()` in
`port_config.c` allows a repeated `PORT_FUNCTION_SERIAL_RX` on any of the three
virtual ports, so this profile is not rejected by the duplicate rule.
`FC_C6_GY87` has all three virtual ports available (UART0, UART1, LP UART), so
it can carry the primary and the back-up receiver plus the airspeed sensor.

### Profile C — single receiver, GNSS, airspeed

| Port | Function | Role | Baud |
|---|---|---|---|
| UART0 | 2 `SERIAL_RX` | receiver: CRSF, IBUS or SBUS | 420000 / 115200 / 100000 |
| UART1 | 4 `GNSS` | NMEA in, UBX configuration out | 9600 8N1 |
| LP UART | 1 `MSP` | factory default: MSP airspeed input; runtime-selectable | 115200 |

Lost: the telemetry feed, the ESC chain, the second receiver, and the spare
port. UART1 is spent on GNSS. A CRSF receiver can still carry telemetry
in-band, but this profile does not provision a telemetry feed.

### 3.1 Parameter sets

| Parameter | A | B | C |
|---|---|---|---|
| `serial_port_0_function` | 2 (`SERIAL_RX`) | 2 (`SERIAL_RX`) | 2 (`SERIAL_RX`) |
| `serial_port_0_baud` | 420000 / 115200 / 100000 | 420000 | 420000 / 115200 / 100000 |
| `serial_port_1_function` | 3 (`IBUS_MASTER`) or 0 (`NONE`) | 2 (`SERIAL_RX`) | 4 (`GNSS`) |
| `serial_port_1_baud` | 115200 or 0 | 420000 | 9600 |
| virtual port 2 (LP UART, runtime) | MSP | MSP | MSP |
| `serialrx_provider` | 0 / 1 / 2 | 0 (CRSF) | 0 / 1 / 2 |
| `serialrx_uart` | 0 | 0 (legacy hint) | 0 |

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

Two constraints that are configuration or behaviour facts, not missing code:

1. **A rebind without a second configured instance.** The RX layer defaults
   `TARGET_MAX_RC_COUNT` to 1, but all three current targets set it to 2, so two
   receiver instances are polled and selection takes over after the 200 ms
   anti-flap window. The 2026-11-22 bench report had UART0 = IBUS and
   UART1 = CRSF, and either receiver took over when the other disconnected (a
   bench observation; HIL and oscilloscope validation are still pending). What
   remains non-automatic is rebinding a port when only one instance is
   configured: a committed serial-table change can rebind the provider/port at
   runtime while disarmed (the commit hook re-runs `rxApplyConfig`/`rxInit`),
   but that is a deliberate rebind, not failover.
2. **A fourth full-duplex port on ESP32-C6.** The chip exposes UART0, UART1 and
   the LP UART, and `FC_C6_GY87` claims all three: `TARGET_LP_UART_TX` is `5`
   and `TARGET_LP_UART_TX_ENABLE` is `1`, so the LP UART is a full-duplex pair
   on GPIO4/GPIO5. A fourth full-duplex link needs another MCU, an external
   UART, or a mux that shares an existing port.

## 6. Verification status

| Profile / variant | Status | Evidence |
|---|---|---|
| A — IBUS 115200 + IBUS ESC | historical bench evidence | Earlier IBUS bridge bench run (target since removed); not reproducible with the `FC_C6_GY87` default |
| A — CRSF 420000 | verified with host injector | `tools/crsf_host` on a CH340 at 420000; occasional CRC errors, valid frames still decode |
| A — SBUS 100000 inverted | host-test only | `test_rx_sbus`; no hardware capture; external inverter required |
| B — two receivers | bench-observed 2026-11-22 | UART0 = IBUS and UART1 = CRSF; either receiver took over when the other disconnected; HIL and oscilloscope pending |
| C — GNSS NMEA | unverified | parameter set only; GNSS role not yet exercised on the C6 PWM images |

The receiver provider selection and the `rxInit` binding are described in
`docs/fc/components/rx-abstraction.md` (S1 evidence draft:
`docs/fc/evidence/S1/rx-abstraction.md`). The pin budget is in
`docs/archive/crsf_pwm_target_design.md` §2.2. The parallel worktree and gate process
that produced the host and bench evidence was retired on 2026-11-03; its
records remain in the `docs/archive/fc/TASKS.md` history and in git history.

## 7. Host-side TCP bridge for the Configurator

The desktop Configurator talks to the board over TCP `192.168.64.18:3001` and
reconnects on tab switches and request timeouts. `tools/tcp_serial_bridge.py`
multiplexes those TCP sessions onto one USB-Serial/JTAG handle:

```bash
python3 tools/tcp_serial_bridge.py \
  --device /dev/ttyACM0 --baud 115200 \
  --listen-port 3001 --bind 0.0.0.0 \
  --log msp_bridge.log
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
