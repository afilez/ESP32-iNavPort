# CRSF host

PC-side CRSF receiver for the `ESP32C6_LP_MSP_CRSF2_PWM` bridge.

The host sends CRSF RC channel frames (`0x16`) to the bridge and decodes the
bridge's telemetry: airspeed (`0x0A`, ASPD, 0.1 km/h), attitude (`0x1E`,
pitch/roll/yaw, radians x 10000 on the wire) and GPS (`0x02`). The bridge emits
telemetry only after it has received a valid channel frame and has valid
sensor data, so the host is also a link-liveness and sensor test.

## Decoded telemetry

| Type | Wire payload | Printed |
|---|---|---|
| `0x0A` airspeed | `uint16` big-endian, 0.1 km/h | `ASPD` in km/h, one decimal |
| `0x1E` attitude | three `int16` big-endian, pitch then roll then yaw, radians x 10000 | pitch/roll/yaw in degrees; `--json` also keeps the radian fields |
| `0x02` GPS | `int32` lat E7, `int32` lon E7, `uint16` groundspeed 0.1 km/h, `uint16` course 0.01 deg, `uint16` altitude (metres + 1000), `uint8` satellites | latitude/longitude with 7 decimals, speed in km/h, course in degrees, altitude in metres after removing the 1000 offset, satellite count |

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
python3 tools/crsf_host/main.py --port /dev/ttyUSB0 --profile aileron-pos --set 5=2000
python3 tools/crsf_host/main.py --list-profiles
python3 tools/crsf_host/main.py --self-test
```

`--profile` and `--set CHANNEL=US` select the channel set sent at `--rate-hz`.
Profiles and the 1000..2000 us <-> CRSF 172..1811 raw mapping live in
`rc_profiles.py`, which is also used by `bench/crsf_inject/crsf_inject.py`;
there is one frame builder and one mapping implementation. Channel 5 is ARM
(above 1500 us), channel 7 selects MANUAL/STAB/NAV, and the FC itself decides
whether arming is allowed.

`--once` waits for one telemetry frame of any type (airspeed, attitude or GPS)
and exits 0 when it arrives; the default deadline is 5 s. The bridge needs
about 4 s of stable MSP airspeed data to finish pitot zero calibration, so the
first useful ASPD may appear after that.

## Protocol notes

- Frame: `address | length | type | payload | CRC`.
- `length` counts type + payload + CRC; CRC8/DVB-S2 covers type + payload.
- Bridge address: `0xC8`; RC channels: `0x16`, 16 x 11-bit LSB-first.
- Airspeed: `0x0A`, uint16 big-endian, 0.1 km/h; EdgeTX maps it to ASPD.
- Attitude: `0x1E`, pitch/roll/yaw int16 big-endian in radians x 10000.
- GPS: `0x02`, E7 degrees, 0.1 km/h, 0.01 deg course, metres + 1000 offset,
  satellite count.
- A malformed frame or bad CRC is dropped and counted in the final stats.
- CH340 adapters can be marginal at 420k. Keep wires short and use a 3.3V
  adapter; occasional CRC errors do not prevent valid ASPD frames from being
  decoded.
