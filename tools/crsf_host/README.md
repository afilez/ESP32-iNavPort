# CRSF host

PC-side CRSF receiver for the `ESP32C6_LP_MSP_CRSF2_PWM` bridge.

The host sends CRSF RC channel frames (`0x16`) to the bridge and decodes the
bridge's airspeed telemetry (`0x0A`, ASPD, 0.1 km/h). The bridge emits
telemetry only after it has received a valid channel frame and has a valid
airspeed reading, so the host is also a link-liveness and sensor test.

## Wiring

| PC adapter | ESP32-C6 |
|---|---|
| TXD | GPIO17 (UART0 RX) |
| RXD | GPIO16 (UART0 TX) |
| GND | GND |

UART0 runs at 420000 baud, 8N1. The ESP32-C6 console is on USB Serial/JTAG, so
the CRSF link and the console do not share a port.

## Usage

```bash
python3 tools/crsf_host/main.py --port /dev/ttyUSB0
python3 tools/crsf_host/main.py --port /dev/ttyUSB0 --once
python3 tools/crsf_host/main.py --port /dev/ttyUSB0 --duration 10 --json
python3 tools/crsf_host/main.py --self-test
```

`--once` waits for one airspeed frame; the default deadline is 5 s. The bridge
needs about 4 s of stable MSP airspeed data to finish pitot zero calibration,
so the first useful ASPD may appear after that.

## Protocol notes

- Frame: `address | length | type | payload | CRC`.
- `length` counts type + payload + CRC; CRC8/DVB-S2 covers type + payload.
- Bridge address: `0xC8`; RC channels: `0x16`, 16 x 11-bit LSB-first.
- Airspeed: `0x0A`, uint16 big-endian, 0.1 km/h; EdgeTX maps it to ASPD.
- A malformed frame or bad CRC is dropped and counted in the final stats.
- CH340 adapters can be marginal at 420k. Keep wires short and use a 3.3V
  adapter; occasional CRC errors do not prevent valid ASPD frames from being
  decoded.
