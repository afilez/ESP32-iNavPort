# P3 — Bridge Base (Existing, Contract Only)

Status: implemented; current contract
Layer: L2
Milestone: V0
Depends on: none (existing code)

## 1. Purpose

Record the existing bridge behaviour that `FC_C6_GY87` must preserve: MSP
airspeed input, CRSF receiver decoding, CRSF airspeed telemetry, and the
`rcChannels_t` source.

## 2. Responsibilities

Existing, unchanged:

- `mspSensorInit/Process`: airspeed frames from the LP UART.
- `bridgeMspToCrsfInitialize/Process`: differential pressure to km/h.
- `rcSourceInit/Process/GetChannels`: CRSF 0x16 to `rcChannels_t`.
- `crsfBridgeInit/Process`: 0x0A airspeed telemetry at 10 Hz.
- `msp_protocol.c`: MSP parse and encode.

## 3. Interface

No new interface. The flight controller calls the existing entry points from
`fcMain()`, as listed in the program scheme §3.2.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `MSP_RX_POLL_MS` | `uint32` ms (build-time constant) | 2 | 2 | 1 ms | fixed constant; no runtime arithmetic and the pump period never changes |
| CRSF airspeed telemetry period | `uint32` ms | 100 | 100 | 1 ms | fixed constant: one 0x0A frame per 100 ms (10 Hz) |
| CRSF 0x0A airspeed field | `uint16`, 0.1 km/h | 0 | 6553.5 (0xFFFF) | 0.1 km/h | saturates at 0xFFFF; an invalid or uncalibrated reading suppresses the frame instead of sending zero |
| `rcChannels_t.us[0..15]` | `uint16` us | 800 | 2200 | 1 us | O3 treats a value outside 800..2200 as a failed link; the CRSF 0x16 path saturates its own output to 1000..2000 us |
| `rcChannels_t.count` | `uint8` | 0 | 16 | 1 channel | fixed at 16 by the 0x16 payload; no runtime arithmetic |

## 4. Behaviour

- `MSP_RX_POLL_MS = 2` is preserved: the LP ring must be drained before it
  wraps.
- CRSF airspeed telemetry stays at 10 Hz and only when the airspeed reading
  and RC link are valid.
- `rcChannels_t` is the only RC type; 16 channels in microseconds.
- No bridge file changes are required by this program, except the output layer
  which is owned by O3.

## 5. Error handling

Existing behaviour is kept: invalid airspeed suppresses telemetry, invalid RC
link suppresses telemetry, parser CRC errors are counted by the host tools.

## 6. Resource budget

| Item | Value |
|---|---|
| CPU | < 0.3% at the 100 Hz control-slot pump |
| RAM | existing buffers |

## 7. Tests

- Existing `sensor_converter_tests`, `ibus_master_tests`, `rc_output_tests`
  stay green.
- I1 regression: CRSF channels, MSP airspeed, 0x0A at 10 Hz, PWM safe on the
  FC target.
- Failure: an invalid or uncalibrated airspeed reading suppresses the 0x0A
  frame; no zero-speed frame is emitted and the 0x16 channel output is
  unchanged.
- Failure: an absent or invalid RC link suppresses the 0x0A frame; the emitted
  frame count stays at zero.

## 8. Acceptance evidence

Existing test output plus the I1 regression capture from `FC_C6_GY87`.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to convert the airspeed path to fixed point | no; it is 0.2% CPU and telemetry-only |
