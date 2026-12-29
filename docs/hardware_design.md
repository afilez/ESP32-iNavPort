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
(`CONFIG_TARGET_FC_C6_GY87`), `FC_C6_NOGYRO` (`CONFIG_TARGET_FC_C6_NOGYRO`) and
`FC_S3_GY87` (`CONFIG_TARGET_FC_S3_GY87`).

CLI/Configurator UART names are FC logical indices `UART1`/`UART2`/`UART3`
(virtual port IDs `0/1/2`); the chip peripheral is listed separately below.
The historical board pin budget is in
`docs/archive/crsf_pwm_target_design.md` §2.2; the current output candidates
and allocation rules are in `docs/fc/candidate-output-model-design.md`.

### FC_C6_GY87

| Logical port / function | Chip peripheral | Default protocol / use | Pins | Direction / rate |
|---|---|---|---|---|
| Logical UART1 (virtual ID 0) | UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| Logical UART2 (virtual ID 1) | UART1 | GNSS | TX GPIO6, RX GPIO7 | full duplex, 9600 |
| Logical UART3 (virtual ID 2) | LP UART | MSP airspeed | TX GPIO5, RX GPIO4 | full duplex, 115200 |
| ADC | ADC1 | Battery voltage / current | logical input 1 GPIO0, input 2 GPIO1 | ADC1_CH0/ADC1_CH1, 12-bit, 12 dB |
| I2C | I2C0 | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| Candidate S1..S12 | LEDC/MCPWM | Actuator output | GPIO20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6, 7 | 12-channel active hardware PWM cap; 50 Hz default, pulse range configurable |

Candidate mapping: S1=GPIO20, S2=GPIO19, S3=GPIO18, S4=GPIO14, S5=GPIO9
(BOOT strapping), S6=GPIO0 (ADC1_CH0), S7=GPIO1 (ADC1_CH1), S8=GPIO8
(WS2812 DIN), S9=GPIO4 (logical UART3 RX), S10=GPIO5 (logical UART3 TX),
S11=GPIO6 (logical UART2 TX), S12=GPIO7 (logical UART2 RX). GPIO2/3 (I2C)
and GPIO15 (status LED) are statically excluded; GPIO16/17 (logical UART1)
are not in the candidate pool. C6 uses GPIO0/1 for ADC because GPIO7 is not
ADC-capable, and GPIO6/7 for logical UART2. S candidates remain available only
while their shared ADC/UART/LED functions are inactive; the active mapping is
frozen at boot.

ESP32-C6 SuperMini 20-pin header (USB up, component side to viewer, top to bottom):

| Side | Position | GPIO | Board function / notes |
|---|---:|---|---|
| Left | 1 | TX (GPIO16) | chip UART0 TX / logical UART1 TX (U0TXD default pad) |
| Left | 2 | RX (GPIO17) | chip UART0 RX / logical UART1 RX (U0RXD default pad) |
| Left | 3 | GPIO0 | ADC input 1 (ADC1_CH0) / S6 when ADC inactive; non-strapping |
| Left | 4 | GPIO1 | ADC input 2 (ADC1_CH1) / S7 when ADC inactive; non-strapping |
| Left | 5 | GPIO2 | I2C SCL (400 kHz) |
| Left | 6 | GPIO3 | I2C SDA (400 kHz) |
| Left | 7 | GPIO4 | LP UART RX / S9; MTMS strapping |
| Left | 8 | GPIO5 | LP UART TX / S10; MTDI strapping |
| Left | 9 | GPIO6 | chip UART1 TX / S11 when UART1 inactive; MTCK/JTAG |
| Left | 10 | GPIO7 | chip UART1 RX / S12 when UART1 inactive; not ADC; MTDO/JTAG |
| Right | 1 | 5V | power |
| Right | 2 | GND | ground |
| Right | 3 | 3.3V | power |
| Right | 4 | GPIO20 | S1 / motor candidate |
| Right | 5 | GPIO19 | S2 / servo candidate |
| Right | 6 | GPIO18 | S3 / servo candidate |
| Right | 7 | GPIO15 | status LED (statically excluded from S pool) |
| Right | 8 | GPIO14 | S4 / servo candidate |
| Right | 9 | GPIO9 | S5 / servo candidate; BOOT strapping at reset |
| Right | 10 | GPIO8 | S8 / WS2812 DIN |

GPIO13 (USB D+), GPIO21, GPIO22 and GPIO23 exist only as extra pads and are not on the 2.54 mm header; GPIO10/11/12 are not present on this board.

- The receiver link is bound at runtime through the serial usage table: CRSF at
  420000, SBUS at 100000 8E2 with RX inversion, IBUS at 115200, JETIEXBUS at
  125000 8N1 half-duplex with paired Ex Telemetry.
- GPIO8 carries the WS2812 DIN net (S8); GPIO15 is the discrete status LED;
  GPIO13 is USB D+. GPIO21/22/23 are spare pads without header pins.
- `TARGET_LP_UART_TX_ENABLE=1` claims GPIO5 as the LP UART TX pad, so the LP
  path is full duplex.
- The LP UART is read by the LP core: the LP program copies received bytes into
  an LP SRAM ring buffer, and the HP core drains it through `lpUartRead()`.
- GPIO4/GPIO5 are MTMS/MTDI strapping pins; they are sampled at reset, so the
  sensor idle level and any external pull must match the board's strapping
  requirement (see the board schematic and Datasheet Section 2.3.5).
- Console output is routed to USB Serial/JTAG and does not consume a business
  port.

### FC_C6_NOGYRO

20-pin SuperMini layout with no physical sensors and no I2C. Fixed serial pads
are logical UART1 / chip UART0 (TX GPIO16, RX GPIO17), logical UART2 / chip
UART1 (TX GPIO6, RX GPIO7), logical UART3 / LP UART (TX GPIO5, RX GPIO4).
ADC capability pins are retained as logical inputs 1/2 = GPIO0/1, with factory
meter defaults `NONE`. Factory serial default: logical UART1 = `SERIAL_RX`
with SBUS 100000 8E2 inverted (simplex RX uses RX GPIO17 only and releases
GPIO16); logical UART2/3 default to `NONE`.

Candidate S outputs are S1..S14 on GPIO20, 19, 18, 14, 9, 0, 1, 8, 4, 5, 6,
7, 2, 3 with a 12-channel active hardware PWM cap. S5=GPIO9 (BOOT), S6/S7=GPIO0/1
(ADC), S8=GPIO8 (WS2812), S9..S12=logical UART3/2 RX/TX, S13/S14=GPIO2/3
(plain PWM; no I2C on this target). GPIO15 (status LED) is statically excluded;
GPIO16/17 are reserved for logical UART1. See `main/targets/FC_C6_NOGYRO.h` and
`docs/fc/candidate-output-model-design.md`.

### FC_S3_GY87

Logical UART1 / chip UART0 = GPIO43 TX / GPIO44 RX (CRSF 420000); logical
UART2 / chip UART1 = GPIO1 TX / GPIO2 RX (GNSS 9600); logical UART3 / third HP
UART = GPIO5 TX / GPIO6 RX (MSP 115200); I2C = SCL GPIO3 / SDA GPIO4; S1..S7 =
GPIO9, 10, 11, 12, 13, 8, 7; WS2812 = GPIO48. No LP UART, no discrete status
LED, no confirmed ADC mapping (defaults `NONE`). S3 runtime claims remain
unverified.

## Console

Console I/O is initialized unconditionally by `fcMain()` and routed to the USB
Serial/JTAG peripheral on this target; it is not gated by the optimization level
and is not part of the port table. It must not consume a business UART. Platform
console backends may differ (`usb_cdc | swo | uart(...)`); log verbosity is
independent of console availability.

## Current implementation status

This section describes status, not design:

- `FC_C6_GY87`, `FC_C6_NOGYRO` and `FC_S3_GY87` are build targets;
  `FC_C6_GY87` is the production/bench-validated target, `FC_C6_NOGYRO` has
  board-validation items pending, and S3 runtime claims are unverified.
  `main/main.c` calls `fcMain()`; sensor, attitude, control, navigation, OSD,
  logging, MSP/CRSF/JETI telemetry and PWM output run from the FC scheduler.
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
`uart_driver_install`. CLI edits are RAM-only until `save`. The current
`STORAGE_VERSION` is 39 and it is the only accepted container; every other
version is rejected wholesale and the parameter table, PG blocks and serial
block return to compiled defaults (`main/config/storage.h`,
`docs/fc/components/c2-storage.md`).
