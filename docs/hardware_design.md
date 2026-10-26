# Serial Port Architecture

## Purpose

Sensor Converter is a three-way protocol bridge:

- **Two sensor inputs**: airspeed sensor, and an external sensor / ESC telemetry chain
- **One receiver output**: telemetry downlink

Ports are resources, not protocol identities. Any protocol driver may be bound to
any port at build time.

## Design rules

1. Ports are numbered resources (0..2) with a role (sensor input / receiver output)
   and a capability profile.
2. Protocol binding is a **build-time (TARGET) decision**. There is no runtime
   protocol switching.
3. The protocol set is **open**. Protocols listed in this document are known
   instances, not an exhaustive list.
4. A binding is valid only if the port capability satisfies the link requirements
   (baud rate, buffering/DMA, half-duplex or inverted signalling, available pins).
5. Console output is a **debug build option**, not a business port allocation.

## Known protocol instances (not exhaustive)

| Link | Known protocols | Notes |
|---|---|---|
| Airspeed sensor | MSP | Fixed for this sensor; current firmware uses 115200 8N1 |
| Sensor / ESC chain | IBUS, CRSF, ESC_SENSOR | Voltage telemetry is already implemented for these three |
| Sensor chain (vendor buses) | FlySky IBUS sensor chain (voltage sensor and optical tachometer on the same chain), JETI EXBUS voltage sensor | Additional vendor protocols may be added as drivers |
| Receiver output | CRSF, IBUS | The CRSF telemetry list has no airspeed; other readings can substitute. SBUS2 and JETI EXBUS are candidates for future support |

This table records current knowledge. It does not restrict future protocol support.

## Port model

```
Port    = { index, role, capability, binding }
Binding = { protocol_driver, baud, pins, mode }
```

- `role`: sensor input or receiver output.
- `capability`: platform description (max baud, FIFO size, DMA, half-duplex
  support, fixed pins, owning core).
- `binding`: build-time configuration.

The bridge core routes data by role, not by protocol name. Protocol drivers
declare their requirements; the build configuration is validated against the
port capability.

## TARGET instances

A TARGET instance fixes the platform and the protocol bound to each link. The
first implemented instance is selected with
`CONFIG_TARGET_ESP32C6_LP_MSP_0_IBUS` (default in `sdkconfig.defaults`).

The board-level pin map (which GPIOs have header pins, which are pads only, and
the pin budget) is in `docs/crsf_pwm_target_design.md` §2.2 "Board pinout and
pin budget".

### ESP32C6_LP_MSP_0_IBUS

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX GPIO5 (unused) | receive only |
| UART0 | iBUS sensor bus | TX GPIO16, RX GPIO17 | request/response |

- Both links run 115200 8N1.
- The PC is the iBUS master: it discovers addresses, requests the sensor type
  and polls measurements; the device answers. Host tool: `tools/ibus_host/`.
- The device answers address 1 (first position in the chain; address 0 is
  reserved for the receiver's internal voltage) with type 0x7E (SPE, 2 bytes,
  km/h).
- Airspeed sensor TX goes to GPIO4; sensor GND must be common with board GND.
- UART0 goes to a CH341 USB-UART bridge: C6 GPIO16 (TX) to CH341 RXD, CH341 TXD
  to C6 GPIO17 (RX).
- Console output is routed to USB Serial/JTAG, so UART0 is free for IBUS.
- The LP UART is read by the LP core: the LP program copies received bytes into
  an LP SRAM ring buffer, and the HP core drains it through `uartReadMSP()`.
- GPIO4/GPIO5 are MTMS/MTDI strapping pins; they are sampled at reset, so the
  sensor idle level and any external pull must match the board's strapping
  requirement (see the board schematic and Datasheet Section 2.3.5).

### ESP32C6_LP_MSP_CRSF_IBUS_PWM

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX disabled | receive only |
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | ESC IBUS chain | TX GPIO6, RX GPIO7 | full duplex master, 115200 |
| PWM 0..8 | Actuator output | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, pulse range configurable (default 1000–2000 µs) |

| PWM | GPIO | Source channel |
|---|---|---|
| PWM0 | GPIO0 | CRSF 1 |
| PWM1 | GPIO1 | CRSF 2 |
| PWM2 | GPIO2 | CRSF 3 (throttle) |
| PWM3 | GPIO3 | CRSF 4 |
| PWM4 | GPIO5 | CRSF 6 |
| PWM5 | GPIO14 | CRSF 7 |
| PWM6 | GPIO18 | CRSF 8 |
| PWM7 | GPIO19 | CRSF 9 |
| PWM8 | GPIO20 | CRSF 10 |

CRSF channel 5 is the ARM switch, not an output. GPIO8 (WS2812), GPIO9
(BOOT), GPIO15 (LED), GPIO13 (USB D+) are reserved; GPIO21/22/23 are spare pads
without header pins. Only the LED's DIN pad is routed to GPIO8; DOUT is not
routed to any pad or header, so the onboard LED cannot drive an external WS2812
strip. An external strip needs a separate GPIO or a flywire from the LED's DOUT
pad.

- The bridge is the upstream IBUS master; it scans addresses 1..15 and stores
  type/measurement frames from any address because chain sensors aggregate
  downstream sensors.
- 9 PWM and the MSP airspeed path are retained from the CRSF+PWM target.
- CRSF channel-to-PWM mapping, ARM gating and failsafe are implemented.
- IBUS data forwarding to CRSF telemetry is not implemented yet.

### ESP32C6_LP_MSP_IBUS2_PWM

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX disabled | receive only |
| UART0 | Receiver IBUS slave | TX GPIO16 (open drain, SENSOR only), RX GPIO17 (SERVO + SENSOR, diode-OR) | receive both; transmit SENSOR |
| UART1 | ESC IBUS master | TX GPIO6, RX GPIO7 (open drain) | half-duplex, 115200 |
| PWM 0..8 | Actuator output | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, pulse range configurable (default 1000–2000 µs) |

| PWM | GPIO | Source channel | Notes |
|---|---|---|---|
| PWM0 | GPIO0 | IBUS 1 | LEDC |
| PWM1 | GPIO1 | IBUS 2 | LEDC |
| PWM2 | GPIO2 | IBUS 3 | throttle, gated by ARM |
| PWM3 | GPIO3 | IBUS 4 | LEDC |
| PWM4 | GPIO5 | IBUS 6 | LEDC; LP UART TX disabled |
| PWM5 | GPIO14 | IBUS 7 | LEDC |
| PWM6 | GPIO18 | IBUS 8 | MCPWM |
| PWM7 | GPIO19 | IBUS 9 | MCPWM |
| PWM8 | GPIO20 | IBUS 10 | MCPWM |

IBUS channel 5 is the ARM switch and has no PWM output. GPIO8 (WS2812; only DIN
is routed, DOUT is not), GPIO9 (BOOT), GPIO15 (LED), GPIO13 (USB D+) are
reserved; GPIO21/22/23 are spare pads without header pins.

#### Receiver wiring (architecture A)

The receiver exposes SERVO and SENSOR as physically separate ports. Both feed
UART0 RX through a 1N4148 active-low OR:

```text
receiver SERVO TX  ----|>|----+
                       D1     |
                              +---- ESP32-C6 GPIO17 (UART0 RX)
receiver SENSOR TX ----|>|----+
                       D2     |
                       10 kΩ pull-up to 3.3 V at the GPIO17 node
```

- Diode anode at the GPIO17 node, cathode at each source TX. Either source can
  pull the node low; the pull-up restores idle high.
- UART0 TX (GPIO16) is open drain and drives **only** the SENSOR bus.
- UART1 (GPIO6/7) is the ESC-only link; its TX is open drain and the bus needs
  its own 10 kΩ pull-up.
- Pull up to **3.3 V only, never 5 V**. All devices share a common ground.
- Do not connect a push-pull TX directly to either shared bus.
- SERVO carries the 32-byte IA6B channel frames; SENSOR carries the 4-byte
  telemetry requests and the slave responses.

Why: the two receiver outputs cannot be observed on one PC serial port at the
same time. The user's scope observation after connecting the C6 showed
additional low pulses beyond discovery-only traffic, so both streams can
coexist on the UART0 RX node. This project has not performed its own
simultaneous dual-channel capture; the waveform and timing remain bench items.

#### PWM pulse range (all PWM targets)

The pulse range is a runtime, validated setting, not a fixed physical band. The
default is 1000–2000 µs, which suits a 90-degree servo; a 180-degree servo
typically needs about 500–2500 µs, so the endpoints are an airframe setting
rather than a property of the pin or the timer. Accepted values are
500–2500 µs. The failsafe pulse stays 1500 µs and is clamped into the active
range. The 50 Hz frame is 20000 µs, so a 2500 µs pulse still fits. Pin and
peripheral assignments in the tables above are unchanged by this setting.

### iBUS sensor semantics

- Address 1 is the first position in the chain; address 0 is reserved for the
  receiver's internal voltage. Addresses are assigned by chain position, not
  chosen freely.
- Type 0x7E (SPE) carries 2 bytes in km/h; EdgeTX maps this id to ASPD
  (airspeed).
- Discover `0x8X` -> echo the 4-byte request. Type `0x9X` -> 6-byte reply
  `[0x06, 0x90|addr, type, size, chk]`. Measurement `0xA0|addr` -> 6-byte reply
  `[0x06, 0xA0|addr, lo, hi, chk]`.
- Checksum is `0xFFFF - sum(preceding bytes)`, little endian.
- The receiver polls about every 7-8 ms. The device answers on the 2 ms main
  loop tick. Half-duplex turnaround (~712 us) is not implemented; this instance
  uses separate TX/RX wires.

## Platform resources

| Platform | Serial resources |
|---|---|
| ESP32-C6 | HP UART0, HP UART1, LP UART |
| STM32F401 / F411 | USART1, USART2, USART6 |

### ESP32-C6 capability profile

| Property | HP UART | LP UART |
|---|---|---|
| Pins | GPIO matrix, any usable GPIO | fixed: RX=GPIO4, TX=GPIO5, RTS=GPIO2, CTS=GPIO3 |
| FIFO | 128 x 8 bit TX/RX | 32 x 8 bit TX/RX |
| GDMA | supported | not supported |
| Clock sources | APB / XTAL / RC_FAST | XTAL_D2 / LP_FAST_CLK |
| RS485 / IrDA | supported | not supported |
| Driver | `uart_driver_install()` | `ulp/lp_core` `lp_core_uart` (LP-core driver) |
| Deep-sleep wake | no | yes |

References: ESP32-C6 Datasheet v1.5 Table 2-3/2-6/2-7, Section 2.3.5, Section 3;
ESP32-C6 TRM v1.2 Table 7.11-1/7.13-1, Sections 7.7.1-7.7.2, Table 27.2-1.

The LP UART is usable as the third port, but its capability differs from the HP
UARTs. A link assigned to it must fit its baud/FIFO/pin/driver constraints.

### STM32F401 / F411

USART1/2/6 are symmetric. USART6 shares PA11/PA12 with USB OTG FS
(USART6 AF8, USB AF10); on packages that expose PC6/PC7, USART6 can use those
pins instead. If PA11/PA12 are the only option, USB and USART6 are mutually
exclusive: the choice must be made at build time, or arbitrated at startup from a
VBUS/ID detect signal.

## Pin facts (chip level)

| Item | Fact |
|---|---|
| UART0 | IO MUX default TX=GPIO16, RX=GPIO17; also routable via GPIO matrix |
| UART1 | no IO MUX pins; GPIO matrix only |
| LP UART | LP IO MUX: RX=GPIO4, TX=GPIO5, RTS=GPIO2, CTS=GPIO3; `LP_AON_GPIO_MUX_SEL` defaults to 0, so these pads are normal GPIO unless LP IO MUX is selected |
| GPIO4/5 | MTMS/MTDI, strapping pins (SDIO sampling/driving clock edge at reset) |
| GPIO6/7 | MTCK/MTDO, no strapping role |
| QFN32 in-package flash | SPI0/1 pins are not routed out; the GPIO24-30 flash assignment applies to off-package flash variants |

Board-level pin maps (which GPIO is broken out where) are board-specific and must
be taken from the board schematic.

## Console

Console output is a debug-only build option (`none | usb_cdc | swo | uart(...)`).
It is not part of the port table and must not consume a business port in release
builds.

## Current implementation status

This section describes status, not design:

- `uart_manager.c` initializes the ports and protocols named by the selected
  TARGET. The previous two-port layout remains available as `TARGET_ESP32C6`.
- `ESP32C6_LP_MSP_0_IBUS` is implemented: LP core program reads LP UART, HP
  core drains an LP SRAM ring buffer.
- Console is on USB Serial/JTAG for this instance; UART0 carries IBUS.
- The PC-side iBUS master tool is implemented (`tools/ibus_host/`); the device
  answers discovery, type and measurement requests at address 1.
- `ESP32C6_LP_MSP_0_IBUS` is verified on hardware: the LP UART receives valid
  MSP airspeed frames and UART0 answers the PC master (type 0x7E, live values,
  zero checksum errors).
- `ESP32C6_LP_MSP_IBUS2_PWM` is implemented in software: receiver slave, ESC
  master, IBUS telemetry policy and IBUS channel source are in place. The
  target builds and its host tests pass. A 2026-10-23 bench run with an IA10B
  receiver on UART0 (IBUS slave) verified the functional path: the receiver
  displays airspeed (device answers on SENSOR) and a servo on output channel 1
  follows aileron (SERVO frames decode to a PWM output). Neither observation is
  a capture. Still **not yet verified on hardware**: the LP UART airspeed live
  value, the UART1 ESC chain, PWM 50 Hz/pulse timing, failsafe timing, the
  diode-OR waveform, and the 16-channel frame path.

Remaining gaps against the port model:

- The STM32 HAL implements USART1/USART2 only; USART6 is not implemented.
- On STM32, USART2 still carries console output (`_write`), so it collides with
  a business port.
