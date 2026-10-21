# IBUS Master + Slave + MSP + PWM Target — Design Scheme

Status: design approved, implementation not started
Date: 2026-10-21
Platform: ESP32-C6 SuperMini (20-pin board)
Related: `docs/hardware_design.md`, `docs/crsf_pwm_target_design.md`,
`main/protocol/ibus/`, `main/rc/`, `main/uart/`, `main/target_config.h`,
`main/Kconfig.projbuild`

## 1. Purpose

This target is a build-time instance with **two independent IBUS links**:

- **Upstream / slave link** to the receiver: receive iBUS servo channel frames
  and answer the receiver's telemetry sensor requests.
- **Downstream / master link** to the ESC: forward RC channels as iBUS servo
  frames and poll the ESC's EXTV (external voltage) telemetry.
- MSP airspeed sensor on the LP UART.
- Nine PWM outputs driven from the received channels.

The receiver's channel frames and telemetry requests share one physical
single-wire IBUS bus. The ESC link is a separate single-wire IBUS bus. The two
links are independent: downstream scan results do not block upstream telemetry
responses, and upstream channel loss does not stop downstream failsafe frames.

Proposed target name:

```text
ESP32C6_LP_MSP_IBUS2_PWM
```

`IBUS2` means one IBUS master port plus one IBUS slave port. Existing targets
are not modified.

## 2. Port model

ESP32-C6 has two HP UARTs and one LP UART. The target uses all three:

| Resource | Role | Protocol | Pins | Rate / mode |
|---|---|---|---|---|
| HP UART0 | Receiver slave | IBUS servo + telemetry | TX GPIO16, RX GPIO17, tied single-wire | 115200 8N1, half-duplex |
| HP UART1 | ESC master | IBUS servo + telemetry | TX GPIO6, RX GPIO7, tied single-wire | 115200 8N1, half-duplex |
| LP UART | Airspeed sensor | MSP | RX GPIO4, TX disabled | 115200 8N1, RX only |
| PWM 0..8 | Actuator output | — | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, 1000–2000 µs |

CRSF channel 5 is the ARM switch by default. It is consumed internally and is
not mapped to PWM. The PWM mapping is unchanged from
`ESP32C6_LP_MSP_CRSF_IBUS_PWM`.

### 2.1 Single-wire electrical model

Each IBUS bus follows the iNav `SERIAL_BIDIR` model:

- one data wire with a 10 kΩ pull-up to 3.3 V;
- UART TX is open-drain, so it can only pull the bus low;
- UART RX listens on the same wire;
- the other device on the bus is also open-drain;
- no device drives the bus high while another device is transmitting.

The board must provide the pull-up and open-drain behavior. If it does not, add
an external Schottky diode from TX to the bus and a 10 kΩ pull-up; do not tie a
push-pull TX directly to a shared bus.

## 3. Protocol details

### 3.1 Upstream: IA6B servo frame

The receiver sends 32-byte IA6B frames:

```text
0x20 0x40 [14 x uint16 LE channel] [checksum LE]
```

- Byte 0: `0x20` frame length.
- Byte 1: `0x40` servo command.
- Bytes 2..29: 14 channels, 12-bit values in 1000..2000 µs.
- Bytes 30..31: `0xFFFF - sum(bytes[0..29])`, little endian.
- Frame period is approximately 7 ms.
- Channels 15..18 use high nibbles of the channel bytes; they are parsed but
  only channels 1..14 are exposed through `rcChannels_t`.

The target consumes IA6B frames. The older `0x55` IA6 frame is not supported.

### 3.2 Upstream: telemetry requests

The receiver polls the slave with 4-byte requests:

```text
0x04 [command | address] [checksum LE]
```

Commands:

```text
0x80  discovery
0x90  sensor type
0xA0  measurement
```

The slave responds with:

```text
discovery    0x04 [0x80 | address] checksum
sensor type  0x06 [0x90 | address] type size checksum
measurement  0x06 [0xA0 | address] value_le16 checksum
```

Checksum is `0xFFFF - sum(bytes before checksum)`, little endian.

The slave exposes two logical sensors:

| Address | Type | Value | Invalid value |
|---|---|---|---|
| 1 | `0x03` EXTV | ESC voltage, 0.01 V per count | `0x8000` (N/A) |
| 2 | `0x7E` SPE | airspeed, km/h | `0` |

Requests for other addresses are ignored. Address constants are build-time
macros so a receiver that requires a different order can be accommodated.

### 3.3 Downstream: ESC servo and telemetry

The master sends the same 32-byte IA6B servo frame to the ESC every
`TARGET_IBUS_ESC_FRAME_MS`, default **7 ms**. The frame is built from the latest
received channels, or from failsafe values when channels are stale.

Between servo frames the master scans addresses 1..15 for EXTV (`type 0x03`):

1. discovery request;
2. sensor type request;
3. measurement request;
4. store the first discovered EXTV address and value;
5. poll the stored address at `TARGET_IBUS_ESC_POLL_MS`, default 100 ms.

If no EXTV sensor is found, the voltage is N/A. The master keeps sending servo
frames while scanning and polling.

## 4. Architecture

```text
receiver --0x20 servo--> UART0 ibus_slave --> rc_source_ibus --> rc_output --> 9 PWM
                                              |
                                              +--> ibus_esc --0x20 servo--> ESC
ESC --EXTV response--> UART1 ibus_esc --> voltage --+
MSP airspeed --> LP UART --> msp_sensor/bridge ------+
                                                     |
receiver --0x04 telemetry--> UART0 ibus_slave <------+ voltage / airspeed
```

### 4.1 `ibus_slave`

Responsibilities:

- own the UART0 parser and responder;
- parse both 32-byte servo frames and 4-byte telemetry requests;
- validate checksums;
- expose channel data through `ibusSlaveGetChannels()`;
- accept the latest voltage and airspeed through a small measurement setter;
- respond independently to receiver discovery, type and measurement requests;
- drop the local echo of its own responses by expected length;
- keep a 500 µs frame gap and a resynchronizing byte parser.

`ibus_slave` does not know about the ESC link, PWM, or MSP. Its measurement
inputs are plain values.

### 4.2 `ibus_esc`

Responsibilities:

- own the UART1 parser and transmitter;
- send 32-byte servo frames at the configured period;
- scan and poll EXTV;
- expose the latest valid voltage and its age;
- send failsafe channel values when the upstream channel data is stale;
- keep scan/poll traffic inside the gap between servo frames.

`ibus_esc` does not know about the receiver protocol or PWM mapping.

### 4.3 `rc_source_ibus`

Responsibilities:

- bind `ibusSlaveGetChannels()` to the common `rc_source` interface;
- convert raw 12-bit IBUS channels to `rcChannels_t` microsecond values;
- set `valid` and `lastUpdateMs` on each valid servo frame;
- leave failsafe timing to `rc_output` and `ibus_esc`.

`rc_output` and `pwm_output` remain unchanged.

### 4.4 `ibus_telemetry`

Responsibilities:

- copy the latest ESC voltage and MSP airspeed into `ibus_slave`;
- apply invalid-value policy (`0x8000` for voltage, `0` for airspeed);
- never block on either link.

This module is deliberately small; it is the only place that connects the two
IBUS links and the MSP source.

### 4.5 Main loop

The loop stays non-blocking:

```c
mspRxPump();
bridgeMspToCrsfProcess();
rcSourceProcess();
rcOutputProcess(rcSourceGetChannels());
ibusEscProcess(rcSourceGetChannels());
ibusSlaveProcess();
ibusTelemetryProcess();
```

No link blocks waiting for a response. Timeouts advance state machines on
subsequent iterations.

## 5. Timing

At 115200 8N1, one byte is about 86.8 µs:

| Transfer | Bytes | Approximate time |
|---|---|---|
| Servo frame | 32 | 2.78 ms |
| Telemetry request | 4 | 0.35 ms |
| Telemetry response | 6 | 0.52 ms |

A 7 ms master tick leaves about 3.3 ms for one request/response exchange after
the servo frame. The master performs at most one telemetry exchange per tick.
If the exchange does not finish before the next tick, the next servo frame has
priority and the exchange is abandoned.

The slave responds immediately to a valid receiver request. Receiver servo
frames and telemetry requests are separated by the normal IBUS frame gap; the
parser uses the length byte rather than assuming a fixed frame size.

## 6. Failsafe and error handling

| Condition | Behavior |
|---|---|
| No valid receiver servo frame for `TARGET_RC_FAILSAFE_MS` | PWM outputs `TARGET_PWM_FAILSAFE_US`; throttle output `TARGET_THROTTLE_ZERO_US`; master sends failsafe channel frame |
| Receiver recovers after failsafe | PWM requires ARM low-to-high before throttle is enabled; master forwards live channels again |
| No EXTV sensor found on ESC link | Slave voltage response is `0x8000` |
| EXTV stale for `TARGET_IBUS_ESC_TIMEOUT_MS` | Slave voltage response is `0x8000`; last value is not reported as valid |
| MSP airspeed invalid | Slave airspeed response is `0` |
| Bad checksum | Frame discarded; parser advances one byte and resynchronizes |
| Local echo | Discarded by expected response length |
| Bus timeout | State machine advances; no blocking wait |

Failsafe channel frame values:

- throttle channel: `TARGET_THROTTLE_ZERO_US`;
- all other channels: `TARGET_PWM_FAILSAFE_US` (1500 µs);
- ARM channel: low (disarmed).

## 7. Build-time configuration

The target adds these macros to `main/target_config.h`:

```c
#define TARGET_IBUS_SLAVE_PORT        0
#define TARGET_IBUS_MASTER_PORT       1
#define TARGET_RC_SOURCE_IBUS         1
#define TARGET_IBUS_SLAVE_VOLTAGE_ADDR 1
#define TARGET_IBUS_SLAVE_AIRSPEED_ADDR 2
#define TARGET_IBUS_ESC_FRAME_MS      7
#define TARGET_IBUS_ESC_POLL_MS       100
#define TARGET_IBUS_ESC_TIMEOUT_MS    500
```

The target also sets:

- `TARGET_IBUS_MASTER = 1`
- `TARGET_CRSF_TELEMETRY = 0`
- `TARGET_RC_SOURCE_CRSF = 0`
- `TARGET_RC_FAILSAFE_MS = 100`
- the existing 9-PWM mapping and failsafe values

Kconfig gets a new choice entry:

```text
ESP32-C6: LP MSP airspeed + IBUS receiver slave + IBUS ESC master + 9 PWM
```

## 8. Testing

### 8.1 Unit tests

- IA6B servo frame checksum and 14-channel extraction;
- rejection of truncated, oversized and bad-checksum frames;
- telemetry discovery, type and measurement responses for addresses 1 and 2;
- voltage scaling (0.01 V) and invalid value `0x8000`;
- airspeed scaling and invalid value `0`;
- master servo frame encoding and 7 ms scheduling;
- EXTV scan result selection and polling timeout;
- failsafe channel frame contents;
- `rc_source_ibus` raw-to-microsecond conversion and validity timestamps.

### 8.2 Host integration test

A host test uses two serial endpoints:

- endpoint A emulates the receiver: sends 32-byte servo frames and 4-byte
  telemetry requests, checks the slave responses;
- endpoint B emulates the ESC: receives servo frames, checks channel values,
  responds to EXTV discovery/type/measurement requests.

The test verifies:

- 9 PWM values follow receiver channels;
- ESC receives forwarded channels;
- receiver receives voltage from the ESC and airspeed from the MSP source;
- failsafe frames are sent to the ESC when receiver frames stop;
- no blocking and no duplicate/lost frames across the two links.

### 8.3 Hardware verification

- scope both single-wire buses for idle high, open-drain low pulses, echo and
  bus release;
- verify 7 ms servo frame period and 100 ms voltage polling;
- verify receiver discovers both sensors and displays voltage and airspeed;
- verify ESC accepts forwarded channels and stops on failsafe;
- verify 9 PWM outputs with a scope.

## 9. Non-goals

- No CRSF support in this target.
- No IBUS current, capacity, RPM or temperature forwarding in this version.
- No runtime protocol switching.
- No older IA6 (`0x55`) servo frame support.
- No automatic ESC address assignment; the master discovers EXTV by scanning.
- No changes to the existing CRSF/PWM targets.

## 10. Acceptance criteria

The target is accepted when:

1. It builds for ESP32-C6 with the new Kconfig target.
2. Host tests cover the protocol, mapping and failsafe cases and pass.
3. A receiver's servo frames drive all 9 PWM outputs.
4. The ESC receives forwarded channels at the configured period.
5. The receiver discovers voltage at address 1 and airspeed at address 2.
6. With the ESC disconnected, voltage reports N/A and airspeed still works.
7. With receiver frames stopped, PWM and ESC outputs enter failsafe.
8. Both single-wire buses show clean idle-high and no bus contention on a scope.
