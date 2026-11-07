# Serial Port Architecture

## Purpose

Sensor Converter is an ESP32-C6 flight controller (FC) firmware. The only
build-time TARGET is `FC_C6_GY87`.

Ports are resources, not protocol identities. Any protocol driver may be bound to
any port at runtime.

## Design rules

1. Ports are numbered resources (0..3) with a role (sensor input / receiver
   output) and a capability profile.
2. The target fixes physical pins and electrical capabilities; the protocol
   function on a port is **runtime configuration**.
3. The protocol set is **open**. Protocols listed in this document are known
   instances, not an exhaustive list.
4. A binding is valid only if the port capability satisfies the link requirements
   (baud rate, buffering/DMA, half-duplex or inverted signalling, available pins).
5. Console output is a **debug build option**, not a business port allocation.

## Known protocol instances (not exhaustive)

| Link | Known protocols | Notes |
|---|---|---|
| Airspeed sensor | MSP | Fixed for this sensor; current firmware uses 115200 8N1 |
| Sensor / ESC chain | IBUS, CRSF, ESC_SENSOR | IBUS EXTV voltage and CRSF telemetry exist; ESC_SENSOR is the iNav BLHeli/KISS 10-byte receive-only link |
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
- `binding`: runtime configuration; the TARGET supplies the default.

The bridge core routes data by role, not by protocol name. Protocol drivers
declare their requirements; the build configuration is validated against the
port capability.

## TARGET instances

A TARGET instance fixes the board pins and the default pins/capabilities for
each link; the protocol function is assigned at runtime. `FC_C6_GY87` is the
only entry in the `TARGET_INSTANCE` Kconfig choice and is selected by
`CONFIG_TARGET_FC_C6_GY87`.

The board-level pin map (which GPIOs have header pins, which are pads only, and
the pin budget) is in `docs/crsf_pwm_target_design.md` §2.2 "Board pinout and
pin budget".

### FC_C6_GY87

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | GNSS | TX GPIO0, RX GPIO1 | full duplex, 9600 |
| LP UART | MSP airspeed sensor | RX GPIO4; TX pad GPIO5 (capability, not requested) | receive only |
| I2C | GY-87 IMU / baro / compass | SCL GPIO2, SDA GPIO3 | 400 kHz |
| PWM 0..6 | Actuator output | GPIO20, 19, 18, 14, 9, 6, 7 | 50 Hz, pulse range configurable (default 1000–2000 µs) |

- The receiver link is bound at runtime through the serial usage table: CRSF at
  420000, SBUS at 100000 8E2 with RX inversion, IBUS at 115200.
- GPIO8 carries the WS2812 DIN net; GPIO15 is the discrete status LED; GPIO13 is
  USB D+. GPIO21/22/23 are spare pads without header pins.
- `TARGET_LP_UART_TX_ENABLE=0` leaves GPIO5 unrequested by the LP UART driver.
- The LP UART is read by the LP core: the LP program copies received bytes into
  an LP SRAM ring buffer, and the HP core drains it through `lpMspRead()`.
- GPIO4/GPIO5 are MTMS/MTDI strapping pins; they are sampled at reset, so the
  sensor idle level and any external pull must match the board's strapping
  requirement (see the board schematic and Datasheet Section 2.3.5).
- Console output is routed to USB Serial/JTAG and does not consume a business
  port.

## Console

Console output is a debug-only build option (`none | usb_cdc | swo | uart(...)`).
It is not part of the port table and must not consume a business port in release
builds.

## Current implementation status

This section describes status, not design:

- `FC_C6_GY87` is the only production target. `main/main.c` calls `fcMain()`;
  sensor, attitude, control, navigation, OSD, logging, MSP/CRSF telemetry and
  PWM output run from the FC scheduler.
- `uart_manager.c` initializes the four-port view and the protocols named by
  the selected TARGET; the port functions themselves are runtime configuration.
- The LP core program reads the LP UART and the HP core drains an LP SRAM ring
  buffer. The LP program currently fills the 8192-byte reserve.
- Console is on USB Serial/JTAG.
- The `stm32f401/` platform sources are retained for reference, but there is no
  STM32 target selector and they are not part of the ESP-IDF build.

## Runtime serial configuration (r72)

Each physical port is a resource; its function and baud slots are runtime
configuration owned by `serialConfig_t` (`main/config/port_config.h`), not
compile-time protocol macros. The six `serial_port_N_*` parameters are
read-only mirrors for `get`/`dump`/MSP settings. Port 3 (LP UART) is
TARGET-fixed as the MSP airspeed input. Opens go through
`main/uart/serial_port.c` and the platform `serialPlatformOpen/Close`
(`uart_manager`); the LP path always uses `lpMspInit`/`lpMspRead`, never
`uart_driver_install`. CLI edits are RAM-only until `save`. Storage v13 appends
a 32-byte serial block after the LED block; v12 and older blobs rebuild it from
the legacy mirrors once, and a corrupt serial block resets only that block.
