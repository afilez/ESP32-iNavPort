> Historical record. Superseded; not a current source.

# IBUS Master + Slave + MSP + PWM Target — Design Scheme

> Historical design record. The BRG_* bridge targets referenced below were
> removed; `FC_C6_GY87` is the only current target. Details are kept as
> implementation evidence, not as a description of the current build.

> **Correction (2026-11-09):** the current `FC_C6_GY87` IBUS slave does not use
> the two-address table below. It answers iNav 8.0's 16-address table
> (`main/protocol/ibus/AGENTS.md`): voltage, temperature, flight-controller
> status at address 3, attitude, current, baro/home/GNSS data and ground speed.
> `main/bridge/ibus_telemetry.c` fills that table from the project's sensors,
> GNSS and navigation state. The old two-address description and the §11
> bullets below are kept as historical implementation evidence for the removed
> BRG_* target.

Status: design approved; implemented and verified by build + host tests;
hardware bench verification pending (see §11)
Date: 2026-10-21 (design), 2026-10-22 (implementation update)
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

The receiver's channel frames and telemetry requests arrive on two physically
separate receiver ports (SERVO and SENSOR); architecture A combines both into
the UART0 RX node while UART0 TX drives only SENSOR (§2.2). The original design
assumed one shared single-wire bus. The ESC link is a separate single-wire IBUS
bus. The two links are independent: downstream scan results do not block
upstream telemetry responses, and upstream channel loss does not stop
downstream failsafe frames.

Target name:

```text
BRG_C6_LP_MSP_IBUS2_PWM
```

`IBUS2` means one IBUS master port plus one IBUS slave port. Existing targets
are not modified.

## 2. Port model

ESP32-C6 has two HP UARTs and one LP UART. The target uses all three:

| Resource | Role | Protocol | Pins | Rate / mode |
|---|---|---|---|---|
| HP UART0 | Receiver slave | IBUS servo + telemetry | TX GPIO16 (open drain, SENSOR only), RX GPIO17 (SERVO + SENSOR, diode-OR) | 115200 8N1, shared RX |
| HP UART1 | ESC master | IBUS servo + telemetry | TX GPIO6, RX GPIO7, tied single-wire | 115200 8N1, half-duplex |
| LP UART | Airspeed sensor | MSP | RX GPIO4; TX pad GPIO5 is capability only, default request off | 115200 8N1, RX only by default |
| PWM 0..8 | Actuator output | — | GPIO0,1,2,3,5,14,18,19,20 | 50 Hz, 1000–2000 µs |

The UART0 row reflects the implemented wiring (architecture A, §2.2). The
original design assumed one tied single-wire receiver bus; §2.2 records why the
receiver's separate SERVO and SENSOR ports required a different front end.

CRSF channel 5 is the ARM switch by default. It is consumed internally and is
not mapped to PWM. The PWM mapping is unchanged from
`BRG_C6_LP_MSP_CRSF_IBUS_PWM`.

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

The ESC link (UART1) uses this model. The receiver-facing UART0 front end uses
the diode-OR wiring in §2.2 because the receiver exposes SERVO and SENSOR as
physically separate ports.

### 2.2 Implemented receiver wiring (architecture A)

The receiver's SERVO output and SENSOR bus each feed UART0 RX (GPIO17) through
a 1N4148 active-low OR:

```text
receiver SERVO TX ----|>|----+
                      D1     |
                             +---- UART0 RX (GPIO17)
receiver SENSOR TX ---|>|----+
                      D2     |
                      10 kΩ pull-up to 3.3 V at the GPIO17 node
```

- Diode anode at the GPIO17 node, cathode at each source TX. A low level on
  either source pulls the node low; a high level lets the pull-up hold it high.
- UART0 TX (GPIO16) is open drain and drives **only** the SENSOR bus.
- UART1 (GPIO6/7) is the ESC-only link.
- 10 kΩ pull-up to 3.3 V, never 5 V. All devices share a common ground.
- No device may drive the bus high; open drain plus the pull-up sets idle high.

Why this architecture: the two receiver outputs are physically separate. A
single-port PC capture sees only one frame type at a time, whereas the user's
scope observation after connecting the C6 showed additional low pulses beyond
the discovery-only traffic, indicating that both streams can coexist on the
UART0 RX node. That observation is the basis for choosing architecture A; this
project has **not** performed its own simultaneous dual-channel capture.

Known limits (pending bench verification):

- receiver SERVO/SENSOR timing when both streams are present;
- diode-OR waveform integrity (forward drop, edge shape, crosstalk);
- telemetry request/response turnaround on the SENSOR bus;
- actual receiver 14/16-channel frame timing;
- real ESC chain discovery and polling;
- ARM/failsafe behaviour on hardware.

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
- Channels 15/16 are carried in the high nibbles of the first six channel high
  bytes, so the parser exposes **16** channels: 14 full `uint16` values plus
  channels 15/16 from nibble packing (iNav `src/main/rx/ibus.c:171-178`).
  Channels 17/18 use further nibbles but are **not parsed**, because the shared
  `rcChannels_t` has only 16 slots.
- Correction (2026-10-22): the original text said channels 15..18 were parsed
  but only 1..14 were exposed. The implementation parses channels 1..16 and
  exposes all 16 through `ibusSlaveChannels_t`; 17/18 are ignored.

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

The historical BRG target exposed two logical sensors:

| Address | Type | Value | Invalid value |
|---|---|---|---|
| 1 | `0x03` EXTV | ESC voltage, 0.01 V per count | `0x8000` (N/A) |
| 2 | `0x7E` SPE | airspeed, km/h | `0` |

This is no longer the implementation: current firmware answers addresses 0..15
with the iNav 8.0 default table; see the correction note above and
`main/protocol/ibus/AGENTS.md`.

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
receiver SERVO --0x20 servo--> UART0 ibus_slave --> rc_source_ibus --> rc_output --> 9 PWM
                                                      |
                                                      +--> ibus_esc --0x20 servo--> ESC
ESC --EXTV response--> UART1 ibus_esc --> voltage --+
MSP airspeed --> LP UART --> msp_sensor/bridge -----+
                                                     |
receiver SENSOR --0x04 telemetry--> UART0 ibus_slave <------+ voltage / airspeed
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
- respond to a valid telemetry request immediately in the same call, without a
  fixed turnaround delay, and keep a resynchronizing byte parser.

Correction (2026-10-22): the original design required a 500 µs frame gap before
answering. The implementation answers immediately: the receiver's poll interval
and the 7 ms servo frame period leave no room for a fixed extra delay, and the
16-channel mode makes the telemetry window tighter. Bench timing of the real
receiver is still pending.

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
/* implemented order (2026-10-22) */
ibusSlaveProcess();
rcSourceProcess();
rcOutputProcess(rcSourceGetChannels());
ibusEscProcess(rcSourceGetChannels(), rcOutputIsArmed());
ibusTelemetryProcess();
```

The original design put `ibusEscProcess` before `ibusSlaveProcess`. The
implementation runs the slave first so that PWM and the ESC frame consume the
same tick's freshly parsed channels. `mspRxPump()` and
`bridgeMspToCrsfProcess()` stay at the top of the loop, and `rcOutputProcess`
still receives `rcSourceGetChannels()`.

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

Implemented ESC scheduling (2026-10-22):

| Parameter | Value | Meaning |
|---|---|---|
| `TARGET_IBUS_ESC_FRAME_MS` | 7 ms | servo frame period |
| `TARGET_IBUS_ESC_REQUEST_DELAY_MS` | 3 ms | wait after a servo frame before the next request |
| `TARGET_IBUS_ESC_REQUEST_TIMEOUT_MS` | 4 ms | abandon a request and advance the scan |
| `TARGET_IBUS_ESC_POLL_MS` | 100 ms | poll interval for the discovered EXTV address |
| `TARGET_IBUS_ESC_TIMEOUT_MS` | 500 ms | voltage becomes N/A after this age |
| `TARGET_IBUS_ESC_RX_IDLE_US` | 300 µs | bus-idle gate before starting an exchange |

The timeout values are upper bounds for the state machine; no link blocks.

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

- `TARGET_IBUS_MASTER = 0` (deviation from the design's `1`)
- `TARGET_IBUS_ESC = 1`
- `TARGET_CRSF_TELEMETRY = 0`
- `TARGET_RC_SOURCE_CRSF = 0`
- `TARGET_RC_SOURCE_IBUS = 1`
- `TARGET_RC_FAILSAFE_MS = 100`
- the existing 9-PWM mapping and failsafe values

Implemented macro deviations (2026-10-22):

- The design used `TARGET_IBUS_MASTER_PORT`; the implementation uses
  `TARGET_IBUS_ESC_PORT` to make the ESC-master role explicit.
- `TARGET_IBUS_MASTER` is `0` because the legacy `ibus_master` module is not
  used by this target; `TARGET_IBUS_ESC` selects the new ESC master instead.
- Additional scheduling macros exist: `TARGET_IBUS_ESC_REQUEST_DELAY_MS` (3),
  `TARGET_IBUS_ESC_REQUEST_TIMEOUT_MS` (4) and `TARGET_IBUS_ESC_RX_IDLE_US`
  (300).
- UART0/UART1 use 256-byte TX buffers and open-drain TX.

Kconfig gets a new choice entry:

```text
ESP32-C6: LP MSP airspeed + IBUS receiver slave + IBUS ESC master + 9 PWM
```

## 8. Testing

### 8.1 Unit tests

- IA6B servo frame checksum and 16-channel extraction (14 `uint16` plus
  channels 15/16 nibbles; channels 17/18 ignored);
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

The implemented test is `ibus_dual_endpoint_tests` (5 tests). It defines only
`CONFIG_TARGET_BRG_C6_LP_MSP_IBUS2_PWM=1`; it does **not** define `TEST_MODE`,
so the production conditional compilation is exercised. It links the fake UART,
`ibus_slave`, `ibus_esc`, `ibus_telemetry`, `rc_source` and `rc_output`, and
mirrors the `main.c` loop order.

The test verifies:

- 9 PWM values follow receiver channels;
- ESC receives forwarded channels;
- receiver receives voltage from the ESC and airspeed from the MSP source;
- failsafe frames are sent to the ESC when receiver frames stop;
- no blocking and no duplicate/lost frames across the two links.

### 8.3 Hardware verification

Status: **pending bench verification**. None of the items below has been
measured by this project on hardware.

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

As of 2026-10-22, criteria 1 and 2 pass; criteria 3..8 are pending bench
verification.

## 11. Implementation status (2026-10-22)

Status: **build- and host-test-verified; hardware bench verification pending.**

### 11.1 What is implemented

- `main/protocol/ibus/ibus_slave.c` — UART0 receiver slave: parses 32-byte
  servo frames and 4-byte telemetry requests, exposes 16 channels, answers
  telemetry addresses 0..15 immediately.
- `main/protocol/ibus/ibus_esc.c` — UART1 ESC master: 7 ms servo frames,
  address scan, EXTV discovery/type/measurement polling.
- `main/bridge/ibus_telemetry.c` — fills the iNav 8.0 16-address table from
  battery, baro, attitude, current, home/GNSS and navigation state, including
  the address-3 status word.
- `main/rc/rc_source.c` — IBUS source selected by `TARGET_RC_SOURCE_IBUS`;
  converts 16 raw channels to 1000..2000 µs.
- `main/rc/rc_output.c` — `rcOutputIsArmed()` added so the ESC frame can force
  throttle to idle while disarmed.
- `main/uart/uart_manager.c` — port-scoped `uartWriteIBUSPort()` /
  `uartReadIBUSPort()`, 256-byte TX buffers and open-drain TX.
- `tools/ibus_host/monitor.py` — read-only frame classifier for receiver
  SERVO output; it never writes to the bus.

### 11.2 Verified facts

| Check | Result |
|---|---|
| New target build | `BRG_C6_LP_MSP_IBUS2_PWM` builds with a temporary sdkconfig; `sensor_converter.bin` = 0x375d0 (226768 bytes) |
| Legacy target build | `BRG_C6_LP_MSP_CRSF_IBUS_PWM` still builds; bin = 0x374f0 |
| Host tests | 7 executables, 0 failures: sensor_converter 14, ibus_master 1, rc_output 2, ibus_slave 14, ibus_esc 15, rc_source_ibus 4, ibus_dual_endpoint 5 |
| Dual-endpoint test config | Defines `CONFIG_TARGET_BRG_C6_LP_MSP_IBUS2_PWM=1` only; no `TEST_MODE` |

### 11.3 Slave response and 16-channel rationale

The receiver polls about every 7–8 ms and its servo frames occupy most of that
window. At 115200 a 32-byte servo frame takes about 2.78 ms, so a fixed 500 µs
delay before answering would push the response into the next frame. The slave
therefore writes the response in the same call that consumes the request. The
parser uses the frame-length byte, not a fixed frame size.

The IA6B frame carries 14 full channels plus channels 15/16 in packed nibbles.
The implementation parses all 16 because the shared `rcChannels_t` has 16
slots; channels 17/18 are ignored. In 16-channel mode the receiver's telemetry
window is tighter, which is the second reason for immediate responses.

### 11.4 Deviations from the original design

| Item | Original design | Implementation |
|---|---|---|
| Master enable | `TARGET_IBUS_MASTER = 1` | `TARGET_IBUS_MASTER = 0`, `TARGET_IBUS_ESC = 1`, `TARGET_RC_SOURCE_IBUS = 1` |
| ESC port macro | `TARGET_IBUS_MASTER_PORT` | `TARGET_IBUS_ESC_PORT` |
| Loop order | `ibusEscProcess` before `ibusSlaveProcess` | `ibusSlaveProcess -> rcSourceProcess -> rcOutputProcess -> ibusEscProcess -> ibusTelemetryProcess` |
| Slave turnaround | 500 µs frame gap | immediate response in the same call |
| Receiver front end | one tied single-wire UART0 bus | architecture A: SERVO + SENSOR diode-OR into RX, TX only SENSOR |
| Channel count | design text implied 14 exposed | 16 parsed/exposed, 17/18 ignored |

The loop order change ensures the slave consumes a frame before PWM and the ESC
frame are built, so all outputs use the same tick's data.

### 11.5 Pending bench verification

The following are **not** verified and must not be claimed:

- real receiver SERVO/SENSOR timing with both streams connected;
- actual 14- or 16-channel receiver frame timing;
- receiver address discovery/poll order; no address adjustment has been made;
- diode-OR waveform integrity and bus contention;
- real ESC chain discovery, polling and voltage readings;
- ARM/failsafe behaviour on hardware;
- PWM waveforms for this target.

### 11.6 Change log

- 2026-10-21: design approved.
- 2026-10-22: implementation completed; architecture A selected from the user's
  scope observation; build + host tests pass; documentation corrected for
  16-channel parsing, immediate slave response, `TARGET_IBUS_ESC_PORT`, and the
  implemented loop order. Original design text retained with correction notes.
