# Sensor Converter

Three-port protocol bridge: two sensor inputs and one receiver telemetry output.
Ports are protocol-agnostic; protocols are bound at build time and the supported
set is open-ended.
Multi-platform support: ESP32-C6 and STM32F401/F411.

## Hardware

Known protocol instances (not exhaustive):
- Sensor input 1: MSP airspeed sensor (current firmware: 115200 baud, 8N1)
- Sensor input 2: ESC / external sensor chain. Known: IBUS, CRSF, ESC_SENSOR;
  vendor buses such as FlySky IBUS sensor chains (voltage sensor, optical
  tachometer) and JETI EXBUS voltage sensors are candidates.
- Receiver output: CRSF (420000 baud) or IBUS (115200 baud). SBUS2 and JETI
  EXBUS are candidates for future support.

## TARGET instances

A TARGET instance fixes the platform and the protocol bound to each link.
Selection is a Kconfig choice in `main/Kconfig.projbuild`.

### ESP32C6_LP_MSP_0_IBUS (default)

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX GPIO5 (unused) | receive only |
| UART0 | iBUS sensor bus | TX GPIO16, RX GPIO17 | PC asks, device answers |

```
airspeed sensor TX  ->  ESP32-C6 GPIO4   (LP UART RX)
airspeed sensor GND ->  ESP32-C6 GND
ESP32-C6 GPIO16     ->  CH341 RXD
CH341 TXD           ->  ESP32-C6 GPIO17  (UART0 RX)
ESP32-C6 GND        ->  CH341 GND
```

Both links run 115200 8N1. Console output (and flashing) use the ESP32-C6
USB-Serial/JTAG port, so UART0 stays free for iBUS. The LP UART is read by the
LP core and handed to the HP core through an LP SRAM ring buffer.

The PC is the iBUS master: it discovers sensor addresses, requests the sensor
type and polls measurements. Host tool:

```bash
python3 tools/ibus_host/main.py --port /dev/ttyUSB0
python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --once --json
python3 tools/ibus_host/main.py --help   # full parameter reference
```

`tools/ibus_host/` implements discovery, type request, measurement polling,
checksum validation and per-address statistics.

### ESP32C6_LP_MSP_CRSF2_PWM (CRSF airspeed path)

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX disabled | receive only |
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex |
| UART1 | ESC CRSF | TX GPIO6, RX GPIO7 | full duplex |
| PWM 0..8 | Actuator output | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, pulse range configurable (default 1000-2000 us) |

The target binds all three UARTs and the PWM HAL (LEDC channels 0..5, MCPWM
channels 6..8). All outputs start at `TARGET_PWM_SAFE_US` (throttle zero).
The CRSF receive path validates 0x16 channel frames and sends 0x0A airspeed
telemetry at 10 Hz; the PC host tool reads ASPD:

```bash
python3 tools/crsf_host/main.py --port /dev/ttyUSB0
python3 tools/crsf_host/main.py --port /dev/ttyUSB0 --once
python3 tools/crsf_host/main.py --self-test
```

Channel-to-PWM mapping and ARM/failsafe are implemented in `main/rc/`; ESC
telemetry is still pending. The 9 PWM outputs were verified with an
oscilloscope at 50 Hz over the default range. Select the target in
`menuconfig`; see `docs/crsf_pwm_target_design.md`.

PWM pulse range (all PWM targets below): the endpoints are a runtime setting,
not a fixed physical band. Accepted values are 500-2500 us; the default is
1000-2000 us, which is the nominal 90-degree servo band, and a 180-degree servo
typically uses about 500-2500 us. Failsafe stays at 1500 us and is clamped into
the active range. The range does not change the pin or timer assignments.

### ESP32C6_LP_MSP_CRSF_IBUS_PWM

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX disabled | receive only |
| UART0 | Receiver CRSF | TX GPIO16, RX GPIO17 | full duplex, 420000 |
| UART1 | ESC IBUS chain | TX GPIO6, RX GPIO7 | full duplex master, 115200 |
| PWM 0..8 | Actuator output | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, pulse range configurable (default 1000-2000 us) |

| PWM | GPIO | Source channel | Notes |
|---|---|---|---|
| PWM0 | GPIO0 | CRSF 1 | LEDC |
| PWM1 | GPIO1 | CRSF 2 | LEDC |
| PWM2 | GPIO2 | CRSF 3 | throttle, gated by ARM |
| PWM3 | GPIO3 | CRSF 4 | LEDC |
| PWM4 | GPIO5 | CRSF 6 | LEDC; LP UART TX disabled |
| PWM5 | GPIO14 | CRSF 7 | LEDC |
| PWM6 | GPIO18 | CRSF 8 | MCPWM |
| PWM7 | GPIO19 | CRSF 9 | MCPWM |
| PWM8 | GPIO20 | CRSF 10 | MCPWM |

CRSF channel 5 is ARM and has no PWM output. Reserved board pins: GPIO8
(WS2812), GPIO9 (BOOT), GPIO15 (LED), GPIO13 (USB D+); GPIO21/22/23 are spare.
The board routes only the LED's DIN pad to GPIO8: DOUT is not routed to any pad
or header, so the onboard LED cannot drive an external WS2812 strip. An external
strip needs a separate GPIO or a flywire from the LED's DOUT pad.

The bridge is the upstream IBUS master: it discovers addresses 1..15, requests
sensor type and measurements, and stores frames from any address because a
chain sensor can aggregate downstream sensors. The 9 PWM outputs and MSP
airspeed path are retained from the CRSF+PWM target. The IBUS master is
covered by a simulated chain test; an actual ESC chain still needs bench
verification.

### ESP32C6_LP_MSP_IBUS2_PWM

IBUS receiver slave + IBUS ESC master + MSP airspeed + 9 PWM.

| Link | Protocol | Pins | Direction |
|---|---|---|---|
| LP UART | MSP airspeed sensor | RX GPIO4, TX disabled | receive only |
| UART0 | Receiver IBUS slave | TX GPIO16 (open drain, SENSOR only), RX GPIO17 (SERVO + SENSOR, diode-OR) | receive both; transmit SENSOR |
| UART1 | ESC IBUS master | TX GPIO6, RX GPIO7 (open drain) | half-duplex, 115200 |
| PWM 0..8 | Actuator output | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, pulse range configurable (default 1000-2000 us) |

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

IBUS channel 5 is the ARM switch and has no PWM output. GPIO8 (WS2812; only its
DIN is routed, DOUT is not, so it cannot feed an external strip), GPIO9 (BOOT),
GPIO15 (LED), GPIO13 (USB D+) are reserved; GPIO21/22/23 are spare.

The receiver's SERVO and SENSOR ports are physically separate. Wire both into
UART0 RX through two 1N4148 diodes (active-low OR), and pull the RX node to
3.3 V through 10 kOhm:

```text
receiver SERVO TX  ----|>|----+
                       D1     |
                              +---- ESP32-C6 GPIO17 (UART0 RX)
receiver SENSOR TX ----|>|----+
                       D2     |
                       10 kOhm pull-up to 3.3 V at the GPIO17 node
```

Diode anode at the GPIO17 node, cathode at each source TX. UART0 TX (GPIO16,
open drain) drives only the SENSOR bus. UART1 is ESC-only. Pull up to 3.3 V,
never 5 V, and keep a common ground. Do not connect a push-pull TX to either
bus.

Build and flash:

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32c6
idf.py menuconfig     # Component config -> Sensor Converter -> Target instance
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

The read-only monitor classifies receiver frames without writing to the bus:

```bash
python3 tools/ibus_host/monitor.py --port /dev/ttyUSB0 --duration 5
```

Status: builds and passes host tests (including a dual-endpoint receiver/ESC
test). A 2026-10-23 bench run with an IA10B receiver on UART0 (IBUS slave)
confirmed the receiver displays airspeed and that the servo on output channel 1
follows aileron. Still pending: the LP UART airspeed live value, the UART1 ESC
chain, PWM timing on an oscilloscope and failsafe timing. See
`docs/fc/evidence/integration/ibus2-hardware.md` and
`docs/ibus_master_slave_target_design.md`.

### iBUS device semantics

The device implements the FlySky iBUS sensor side (Cleanflight/Betaflight
reverse-engineered protocol, used by FlySky receivers and EdgeTX):

- Address 1 (chain position; address 0 is reserved for the receiver's internal
  voltage).
- Type 0x7E (SPE), 2 bytes, km/h; EdgeTX maps this id to ASPD (airspeed).
- Discovery `0x8X` -> echo the 4-byte request; type `0x9X` -> 6-byte type
  frame; measurement `0xA0|addr` -> 6-byte value frame.
- Checksum `0xFFFF - sum(preceding bytes)`, little endian.
- The receiver polls about every 7-8 ms; the main loop runs at 2 ms.

## Build

### ESP32-C6 (ESP-IDF)

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32c6
idf.py build
```

`sdkconfig.defaults` selects `ESP32C6_LP_MSP_0_IBUS` and enables the LP core.
The previous two-port layout is still selectable with `TARGET_ESP32C6`.

### STM32F401

```bash
mkdir -p stm32f401/build && cd stm32f401/build
cmake ..
make
```

## Flash

### ESP32-C6

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

No BOOT press is needed: the USB-Serial/JTAG port enters download mode
automatically. The app starts from flash after flashing; if the console stays
silent, press RST/EN once (not BOOT).

### STM32F401

```bash
openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
  -c "program sensor_converter.elf verify reset exit"
```

## Status

`ESP32C6_LP_MSP_0_IBUS` verified on hardware:

- MSP airspeed input on the LP UART: valid reading (about 4.5 km/h at rest).
- iBUS host sees address 1, type 0x7E, live SPE values, zero checksum errors.
- STM32F401 build remains green.

`ESP32C6_LP_MSP_CRSF2_PWM` CRSF path verified on hardware:

- CRSF host sends 0x16 at 50 Hz and receives 0x0A at 10 Hz over UART0.
- ASPD follows the MSP airspeed reading (0.6-4.3 km/h at rest).
- `--once` exits 0 after the first ASPD frame. The CH340 link can show occasional CRC errors at 420k; valid ASPD frames still decode and the host counts bad frames.

`ESP32C6_LP_MSP_CRSF_IBUS_PWM`:

- Builds and boots; CRSF airspeed path works on hardware.
- IBUS master state machine passes a simulated chain test (address 1 reports a
  downstream address-2 voltage sensor; both values are collected).
- Channel-to-PWM mapping, ARM gating and failsafe are implemented in
  `main/rc/rc_output.c`; the mapping/ARM/failsafe policy is unit-tested.
- 9 PWM outputs verified with an oscilloscope: 50 Hz at the default
  1000-2000 us range.
- Actual FlySky ESC/sensor chain and ESC-to-CRSF telemetry forwarding still
  need bench work.

`ESP32C6_LP_MSP_IBUS2_PWM`:

- Builds with a temporary sdkconfig (`sensor_converter.bin` 0x375d0, 226768
  bytes); the legacy CRSF+IBUS target still builds.
- 7 host test executables pass, including `ibus_dual_endpoint_tests` (5 tests)
  which links the production slave/ESC/telemetry/RC modules and the fake UART.
- The dual-endpoint test defines only `CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=1`,
  not `TEST_MODE`.
- Verified on hardware with an IA10B receiver on UART0 (IBUS slave): the
  receiver shows airspeed, so the device answers on the SENSOR side, and a
  servo on output channel 1 follows aileron, so the receive/decode/PWM path
  runs. These are functional observations, not captures.
- Pending: LP UART airspeed live value, UART1 ESC master and telemetry, PWM
  50 Hz/pulse timing on an oscilloscope, failsafe timing, the diode-OR
  waveform, and channels other than channel 1. No oscilloscope capture of this
  target exists.

## Platform
- Default: ESP32-C6
- Alternative: STM32F401 / F411 (compile flag TARGET_STM32F401)

## License
MIT
