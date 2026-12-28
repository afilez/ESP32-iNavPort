# Serial Port Architecture

## Purpose

ESP32-iNavPort is an ESP32 flight controller (FC) firmware. The build-time
TARGETs are `FC_C6_GY87` (ESP32-C6), `FC_C6_NOGYRO` (ESP32-C6, no sensors/I2C)
and `FC_S3_GY87` (ESP32-S3).

Ports are resources, not protocol identities. Any protocol driver may be bound to
any port at runtime.

## Design rules

1. Ports are virtual resources (0..2) with a role (sensor input / receiver
   output) and a capability profile; USB VCP identifier 20 is not one of the
   three UART resources.
2. The target fixes physical pins and electrical capabilities; the protocol
   function on a port is **runtime configuration**.
3. The protocol set is **open**. Protocols listed in this document are known
   instances, not an exhaustive list.
4. A binding is valid only if the port capability satisfies the link requirements
   (baud rate, buffering/DMA, half-duplex or inverted signalling, available pins).
5. Console output is a dedicated USB Serial/JTAG service, not a business port allocation; it is present in release/`-O2` builds.

## Known protocol instances (not exhaustive)

| Link | Known protocols | Notes |
|---|---|---|
| Airspeed sensor | MSP | Fixed for this sensor; current firmware uses 115200 8N1 |
| Sensor / ESC chain | IBUS, CRSF, ESC_SENSOR | IBUS EXTV voltage and CRSF telemetry exist; ESC_SENSOR is the iNav BLHeli/KISS 10-byte receive-only link |
| Sensor chain (vendor buses) | FlySky IBUS sensor chain (voltage sensor and optical tachometer on the same chain) | Additional vendor protocols may be added as drivers |
| Receiver output | CRSF, IBUS, JETIEXBUS | JETI EXBUS is supported as `FUNCTION_RX_SERIAL` provider `JETIEXBUS` plus the paired Ex Telemetry responder at 125000 8N1 half-duplex; non-inverted only, ordinary duplex UART with an external diode combining/isolation circuit on the single-wire bus, and no independent telemetry function bit. The CRSF telemetry list has no airspeed; other readings can substitute. SBUS2 is a candidate for future support |

This table records current knowledge. It does not restrict future protocol support.

## Port model

```
Port    = { index, role, capability, binding }
Binding = { protocol_driver, baud, pins, mode }
```

- `role`: sensor input or receiver output.
- `capability`: platform description (max baud, FIFO size, DMA, half-duplex
  support, fixed pins, owning core).
- `binding`: runtime configuration; the TARGET supplies the default.

The bridge core routes data by role, not by protocol name. Protocol drivers
declare their requirements; the build configuration is validated against the
port capability.

## TARGET instances

A TARGET instance fixes the board pins and the default pins/capabilities for
each link; the protocol function is assigned at runtime. The
`TARGET_INSTANCE` Kconfig choice contains `FC_C6_GY87`
(`CONFIG_TARGET_FC_C6_GY87`) and `FC_S3_GY87` (`CONFIG_TARGET_FC_S3_GY87`).

The board-level pin map (which GPIOs have header pins, which are pads only, and
the pin budget) is in `docs/archive/crsf_pwm_target_design.md` §2.2 "Board pinout and
pin budget".

### FC_C6_GY87

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | GNSS | TX GPIO6, RX GPIO7 | full duplex, 9600 |
| ADC | Battery voltage / current | ADC input 1 GPIO0, input 2 GPIO1 | ADC1_CH0/ADC1_CH1, 12-bit, 12 dB |
| LP UART | virtual port 2 (factory default: MSP airspeed) | TX GPIO5, RX GPIO4 | full duplex, runtime-selectable |
| I2C | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| PWM 0..8 (candidates) | Actuator output | GPIO20, 19, 18, 14, 9, 0, 1, 6, 7 | 50 Hz, pulse range configurable; 0/1/6/7 only when their ADC/UART1 functions are not active |

C6 uses GPIO0/GPIO1 for the two ADC channels and GPIO6/GPIO7 for UART1 because GPIO7 is not ADC-capable. GPIO0/1/6/7 remain default PWM candidates; active ADC or UART1 functions take priority and the corresponding PWM slots become unavailable.

ESP32-C6 SuperMini 20-pin header (USB up, component side to viewer, top to bottom):

| Side | Position | GPIO | Board function / notes |
|---|---:|---|---|
| Left | 1 | TX (GPIO16) | UART0 TX (U0TXD default pad) |
| Left | 2 | RX (GPIO17) | UART0 RX (U0RXD default pad) |
| Left | 3 | GPIO0 | ADC input 1 (ADC1_CH0); default PWM slot 5 candidate when ADC inactive; non-strapping |
| Left | 4 | GPIO1 | ADC input 2 (ADC1_CH1); default PWM slot 6 candidate when ADC inactive; non-strapping |
| Left | 5 | GPIO2 | I2C SCL (400 kHz) |
| Left | 6 | GPIO3 | I2C SDA (400 kHz) |
| Left | 7 | GPIO4 | LP UART RX (fixed LP IO MUX pad); MTMS strapping |
| Left | 8 | GPIO5 | LP UART TX (fixed LP IO MUX pad); MTDI strapping |
| Left | 9 | GPIO6 | UART1 TX; default PWM slot 7 candidate when UART1 inactive; ADC1_CH6 capable (not used as ADC); MTCK/JTAG |
| Left | 10 | GPIO7 | UART1 RX; default PWM slot 8 candidate when UART1 inactive; not ADC; MTDO/JTAG |
| Right | 1 | 5V | power |
| Right | 2 | GND | ground |
| Right | 3 | 3.3V | power |
| Right | 4 | GPIO20 | PWM slot 0 / motor |
| Right | 5 | GPIO19 | PWM slot 1 / servo |
| Right | 6 | GPIO18 | PWM slot 2 / servo |
| Right | 7 | GPIO15 | status LED |
| Right | 8 | GPIO14 | PWM slot 3 / servo |
| Right | 9 | GPIO9 | PWM slot 4 / servo; BOOT strapping at reset |
| Right | 10 | GPIO8 | WS2812 DIN |

GPIO13 (USB D+), GPIO21, GPIO22 and GPIO23 exist only as extra pads and are not on the 2.54 mm header; GPIO10/11/12 are not present on this board.

- The receiver link is bound at runtime through the serial usage table: CRSF at
  420000, SBUS at 100000 8E2 with RX inversion, IBUS at 115200.
- GPIO8 carries the WS2812 DIN net; GPIO15 is the discrete status LED; GPIO13 is
  USB D+. GPIO21/22/23 are spare pads without header pins.
- `TARGET_LP_UART_TX_ENABLE=1` claims GPIO5 as the LP UART TX pad, so the LP
  path is dual-duplex.
- The LP UART is read by the LP core: the LP program copies received bytes into
  an LP SRAM ring buffer, and the HP core drains it through `lpUartRead()`.
- GPIO4/GPIO5 are MTMS/MTDI strapping pins; they are sampled at reset, so the
  sensor idle level and any external pull must match the board's strapping
  requirement (see the board schematic and Datasheet Section 2.3.5).
- Console output is routed to USB Serial/JTAG and does not consume a business
  port.

## Console

Console I/O is initialized unconditionally by `fcMain()` and routed to the USB
Serial/JTAG peripheral on this target; it is not gated by the optimization level
and is not part of the port table. It must not consume a business UART. Platform
console backends may differ (`usb_cdc | swo | uart(...)`); log verbosity is
independent of console availability.

## Current implementation status

This section describes status, not design:

- `FC_C6_GY87` and `FC_S3_GY87` are both build targets; `FC_C6_GY87` is the
  bench-validated one. `main/main.c` calls `fcMain()`;
  sensor, attitude, control, navigation, OSD, logging, MSP/CRSF telemetry and
  PWM output run from the FC scheduler.
- `uart_manager.c` initialises the three-port virtual runtime view from `serialConfig`;
  the selected TARGET only supplies pins and default bindings, and the port
  functions themselves are runtime configuration.
- The LP core program reads the LP UART and the HP core drains an LP SRAM ring
  buffer. The LP program text+data+bss is about 2.7 KiB inside the 8192-byte
  reserve (`CONFIG_ULP_COPROC_RESERVE_MEM`).
- Console is on USB Serial/JTAG.
- The `stm32f401/` platform sources are retained for reference, but there is no
  STM32 target selector and they are not part of the ESP-IDF build.

## Runtime serial configuration (r72)

Each virtual UART port is a resource; its function and baud slots are runtime
configuration owned by `serialConfig_t` (`main/config/port_config.h`), not
compile-time protocol macros. The legacy `serial_port_N_*` parameters are
read-only mirrors for `get`/`dump`/MSP settings. Virtual port 2 (LP UART on C6) is an
ordinary runtime port whose factory default is the MSP airspeed input. Opens
go through
`main/uart/serial_port.c` and the platform `serialPlatformOpen/Close`
(`uart_manager`); the LP path always uses `lpUartInitPins`/`lpUartRead`, never
`uart_driver_install`. CLI edits are RAM-only until `save`. Storage version 31
is the only accepted container; every other version is rejected wholesale and
the parameter table, PG blocks and serial block return to compiled defaults
(`main/config/storage.h`).
