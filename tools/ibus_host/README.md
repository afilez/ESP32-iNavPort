# iBUS Host

PC-side iBUS telemetry master. The host asks, the device answers: it scans
addresses, requests the sensor type, then polls measurements.

Protocol reference: Cleanflight/Betaflight `ibus_shared.c` and the Betaflight
iBUS telemetry wiki; type ids cross-checked with EdgeTX `flysky_ibus.cpp`.

## Usage

```bash
# scan addresses 1..15, then poll every discovered sensor
python3 tools/ibus_host/main.py --port /dev/ttyUSB0

# one address only, one measurement, then exit
python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --address 1 --once

# JSON lines for scripting
python3 tools/ibus_host/main.py --port /dev/ttyUSB0 --once --json
```

Example:

```
ibus_host: port=/dev/ttyUSB0 baud=115200 timeout=30ms period=10ms scope=scan 1..15
scan: addr=01 type=0x7E (SPE) size=2
[03:49:48.036] addr=01 SPE=1 km/h raw=0100
stats: sent=17 recv=3 timeout=14 invalid=0 unsolicited=0
```

`--help` prints the full parameter reference, protocol notes, examples and exit
codes. The first stderr line always shows the active parameters.

The 14 timeouts are the scanned addresses 2..15 that did not respond.

## Options

| Option | Default | Meaning |
|---|---|---|
| `--port` | required | serial port, e.g. `/dev/ttyUSB0` |
| `--baud` | 115200 | iBUS is fixed at 115200 8N1 |
| `--address N` | scan 1..15 | poll only this address |
| `--stop-on-miss` | off | stop scanning at the first silent address |
| `--period-ms` | 10 | delay between two requests |
| `--timeout-ms` | 30 | response timeout per request |
| `--duration S` | 0 (forever) | stop after S seconds |
| `--once` | off | one measurement per sensor, then exit |
| `--json` | off | emit one JSON object per measurement |

## Wire format

```
request      04 cmd|addr chk_lo chk_hi
discover     0x8X -> echo the request
sensor type  0x9X -> 06 90|addr type size chk_lo chk_hi
measurement  0xA0|addr -> 06 A0|addr lo hi chk_lo chk_hi
checksum     0xFFFF - sum(bytes before the checksum), little endian
```

Address 0 is reserved for the receiver's internal voltage; a single sensor
belongs at address 1. The tool deasserts DTR/RTS after opening the port so it
does not hold a board in reset.
