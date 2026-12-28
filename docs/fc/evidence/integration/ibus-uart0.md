# IBUS receiver on UART0 — diagnosis

Board: ESP32-C6, `/dev/ttyACM0` USB Serial/JTAG
Firmware: `build_fc/sensor_converter.bin` (0x59740, `CONFIG_TARGET_FC_GY87`)
Base revision: `e8a348b` (task copy `r39-rx-diag`)
Date: 2026-10-23

Identity note: the identity was later corrected to `INAV`
(`tools/reference/inav-7.1.0-rc1/src/main/build/version.h:21`); the banner lines below show the
current value.

## What was made observable

`rx` prints the selected provider, the resolved port view, the published
snapshot and, for IBUS, the slave counters. Every printed counter is a real
increment site:

| Field | Increment site |
|---|---|
| `ibus_bytes` | `main/protocol/ibus/ibus_slave.c:292` — `ibusSlaveByteCount += (uint32_t)len` in `ibusSlaveProcess()` |
| `ibus_servo` | `main/protocol/ibus/ibus_slave.c:114` — `ibusSlaveServoCount++` in `storeServoFrame()` |
| `ibus_requests` | `main/protocol/ibus/ibus_slave.c:153` — `ibusSlaveRequestCount++` in `handleRequest()` |
| `ibus_last_len` | `main/protocol/ibus/ibus_slave.c:204` — `ibusSlaveLastLen = frameLen` in `parserByte()` |

`ibus_last_len` is the length byte at the head of the parser buffer, not a
counter: 32 or 4 for a complete frame, any other value means the parser is
resynchronising. The declaration and this meaning are in
`main/protocol/ibus/ibus_slave.h:22-25`.

The runtime snapshot gains `provider`, `uartPort` and `baud`
(`main/rx/rx.h`), filled from the resolved port view in `main/rx/rx.c:125-127`.
`rx_ibus` now calls `ibusSlaveInit()` on selection (`main/rx/rx_ibus.c:30`).

`ibus_slave.c` previously compiled the implementation only for `TEST_MODE` or
`TARGET_RC_SOURCE_IBUS`; `FC_GY87` defines neither, so the build linked the
empty `#else` stub and `rx_ibus` had no reader. The file now compiles the
implementation for every target, so a runtime IBUS selection reaches the
existing parser. No parser logic, provider selection, pin assignment or baud
default was changed.

## 1. IBUS selected — three samples 2 s apart

Configuration read back before the samples. CRLF is rendered as LF; no other
edit.

```
status
INAV/FC_GY87 0.1.0 2026-01-01 / 00:00:00 (test)
GCC-test
System Uptime: 14 seconds
System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, System rate: 0
Arming disabled flags:

#
get serialrx_provider
serialrx_provider = 1
Allowed range: 0 - 255


#
get serialrx_uart
serialrx_uart = 0
Allowed range: 0 - 255


#
get serial_port_0_function
serial_port_0_function = 2
Allowed range: 0 - 255


#
get serial_port_0_baud
serial_port_0_baud = 115200
Allowed range: 0 - 10000000


#
```

Sample 1, `rx`:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 9
link_quality 0
channels 16
ibus_bytes 93641
ibus_servo 2111
ibus_requests 2223
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

Sample 2, `rx` 2 s later:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 2
link_quality 0
channels 16
ibus_bytes 107466
ibus_servo 2424
ibus_requests 2549
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

Sample 3, `rx` 2 s later:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 2
link_quality 0
channels 16
ibus_bytes 121174
ibus_servo 2725
ibus_requests 2875
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

## 2. After `set serial_port_0_baud=115200` and a hard reset

The value was re-applied:

```
set serial_port_0_baud=115200
serial_port_0_baud set to 115200
#
```

The board was then hard-reset through the USB Serial/JTAG bootloader
(`esptool.py --after hard_reset chip_id`) and the CLI was re-entered. Uptime
proves the samples come from a fresh boot:

```
status
INAV/FC_GY87 0.1.0 2026-01-01 / 00:00:00 (test)
GCC-test
System Uptime: 3 seconds
System load: 0, cycle time: 0, PID rate: 0, RX rate: 0, System rate: 0
Arming disabled flags:

#
get serialrx_provider
serialrx_provider = 1
Allowed range: 0 - 255


#
get serialrx_uart
serialrx_uart = 0
Allowed range: 0 - 255


#
get serial_port_0_function
serial_port_0_function = 2
Allowed range: 0 - 255


#
get serial_port_0_baud
serial_port_0_baud = 115200
Allowed range: 0 - 10000000


#
```

Sample 1:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 2
link_quality 0
channels 16
ibus_bytes 31070
ibus_servo 599
ibus_requests 740
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

Sample 2, 2 s later:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 1
link_quality 0
channels 16
ibus_bytes 44872
ibus_servo 864
ibus_requests 1066
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

Sample 3, 2 s later:

```
rx
provider IBUS
uart 0
baud 115200
valid 1
age_ms 9
link_quality 0
channels 16
ibus_bytes 58597
ibus_servo 1126
ibus_requests 1392
ibus_last_len 4
ch 0 1509
ch 1 1522
ch 2 1000
ch 3 1450
ch 4 1000
ch 5 1270
ch 6 1500
ch 7 1500
ch 8 1000
ch 9 1510
ch 10 1500
ch 11 1000
ch 12 1000
ch 13 1411
ch 14 1000
ch 15 1000

#
```

## 3. MSP_RC hex dump

MSP v1 on the console: `$M<` + length + command + payload + XOR of length,
command and payload. Request, then response, then `MSP_STATUS` for context.
The dump was taken after `exit` returned the console to idle MSP routing.

```
MSP_RC_TX_HEX 244d3c006969
MSP_RC_RX_HEX 244d3e2169e505f205e803aa05e803f604dc05dc05e803e605dc05e803e8038305e803e8030055
MSP_STATUS_TX_HEX 244d3c006565
MSP_STATUS_RX_HEX 244d3e0b65d007000001000200000000ba
```

`MSP_RC` response: length `0x21` (33), command `0x69` (105), payload is
16 little-endian microseconds plus one RSSI byte, checksum `0x55`
(XOR of `21 69` and the 33 payload bytes). Decoded payload:

```
1509 1522 1000 1450 1000 1270 1500 1500 1000 1510 1500 1000 1000 1411 1000 1000 rssi=0
```

`MSP_STATUS` response: length `0x0b` (11), command `0x65` (101), cycle
2000 us, 0 I2C errors, sensor mask 1, mode flags 2, profile 0, checksum
`0xba`.

## Conclusion

The third case applies: `valid == true` on every sample, with `ibus_bytes > 0`
and the servo counter increasing.

| Sample set | `ibus_bytes` | `ibus_servo` | `ibus_requests` | `valid` |
|---|---|---|---|---|
| before reset, 14 s uptime | 93641 → 121174 | 2111 → 2725 | 2223 → 2875 | 1 |
| after reset, 3 s uptime | 31070 → 58597 | 599 → 1126 | 740 → 1392 | 1 |

The receiver is delivering 32-byte servo frames and 4-byte telemetry requests
on UART0 at 115200; the channel snapshot exists:

```
ch 0..15 = 1509 1522 1000 1450 1000 1270 1500 1500 1000 1510 1500 1000 1000 1411 1000 1000
```

`MSP_RC` independently returns the same 16 values, so the publication path
(`ibus_slave` → `rx` → bridge → `MSP_RC`) is consistent.

V4-4 now has HIL evidence: the receiver input was observed on the board, not
only in a host test.

The earlier all-zero `MSP_RC` is explained by the firmware that produced it:
`ibus_slave.c` guarded the implementation behind `TEST_MODE` or
`TARGET_RC_SOURCE_IBUS`, and `FC_GY87` defined neither, so the empty `#else`
stub was linked. `rx_ibus` had no other reader, so selecting IBUS could not
consume a single UART byte. The link was never silent; the parser was not
linked. This change removes that guard; the parser itself is unchanged.

No wiring assumption was changed, no retry was added, and no baud or pin
default was modified.
