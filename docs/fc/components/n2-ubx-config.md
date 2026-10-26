# N2 — UBX Auto-Configuration

Status: draft
Layer: L2
Milestone: V5
Depends on: H4, N1

## 1. Purpose

When a u-blox module is present, configure it once per boot for 5 Hz NAV-PVT
and minimal NMEA, with a clean fallback to NMEA if any step is rejected.

## 2. Responsibilities

- Poll the protocol version and identify u-blox.
- Send a minimal configuration sequence.
- Handle ACK/NAK.
- Fall back to NMEA parsing without a reboot.
- Never block the navigation loop.

## 3. Interface

`main/nav/gnss_ubx.h`:

```c
bool gnssUbxStart(void);
void gnssUbxProcess(void);
bool gnssUbxIsConfigured(void);
void gnssUbxAbort(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| UBX frame length | `uint16_t` | 8 | 128 | 1 byte | a header length above 128 exceeds the buffer and the frame is discarded before the payload is read |
| Sync / class / id | `uint8_t` | 0 | 255 | 1 | a bad sync pair or an unknown class/id rejects the frame without advancing the step |
| Checksum (CK_A, CK_B) | `uint8_t` | 0 | 255 | 1 | a mismatch rejects the frame; the sum is computed modulo 256 |
| Step timeout | `uint32_t` | 200 | 200 | 1 ms | elapsed > 200 ms triggers one retry; the sequence aborts when retries are exhausted |
| Retry count | `uint8_t` | 0 | 3 | 1 | a fourth timeout aborts; the counter never wraps because the sequence ends |
| Measurement period (`CFG-RATE`) | `uint16_t` | 200 | 200 | 1 ms | 5 Hz; the frame field is `uint16`, so 200 encodes exactly |
| `CFG-RATE` payload length | `uint16_t` | 6 | 6 | 1 byte | fixed; any other length is a malformed frame |
| `CFG-PRT` baud rate | `uint32_t` | 9600 | 9600 | 1 baud | 9600 8N1 is the only value sent |
| `CFG-MSG` payload length | `uint16_t` | 3 | 3 | 1 byte | fixed; any other length is a malformed frame |

## 4. Behaviour

Sequence:

1. `UBX-MON-VER` poll, identify generation.
2. `CFG-PRT` (UART1, 9600, 8N1).
3. `CFG-RATE` (200 ms measurement period, 5 Hz).
4. `CFG-NAV5` (airborne 2g dynamic model).
5. `CFG-MSG` (NAV-PVT on, NMEA GGA/RMC/VTG off if the module supports it).

Rules:

- One step at a time, driven by `gnssUbxProcess`; timeout 200 ms per step.
- ACK advances; NAK aborts the sequence and leaves NMEA running.
- No response after three retries aborts.
- On success, N1 stops seeing NMEA and the UBX NAV-PVT decoder is used.

## 5. Error handling

- NAK: abort, `gnssUbxIsConfigured` false, NMEA continues.
- Timeout: retry up to 3, then abort.
- Non-u-blox module: version poll fails, sequence never starts.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 128 B frame buffers |
| Flash | < 4 KB |
| CPU | negligible after configuration |

## 7. Tests

- `test_ubx`: scripted ACK sequence, NAK at each step, timeout, retry.
- Frame encoding: byte-exact CFG-RATE and CFG-NAV5 frames.
- Failure paths: a frame with a bad sync pair, a wrong class/id, a payload
  length that disagrees with the header and a bad checksum are each rejected
  without advancing the step; a header length of 129 is discarded before the
  payload is read; a non-hex version string aborts the version poll; a fourth
  timeout on one step aborts the sequence (`gnssUbxIsConfigured` false) while
  NMEA keeps running; `gnssUbxAbort` mid-step returns to the NMEA path.
- HIL with a real u-blox module: NAV-PVT at 5 Hz.
- HIL with a non-u-blox module: NMEA unaffected.

## 8. Acceptance evidence

Test output and a HIL log showing ACKs and NAV-PVT rate.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to keep NMEA enabled after UBX | off, NAV-PVT only |
| 2 | GNSS constellation configuration | module default in V5 |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| N2a | version poll, frame encoder for CFG-PRT/RATE/NAV5/MSG | `gnss.h` | `test_ubx` byte-exact frames | 260 |
| N2b | step sequence, ACK/NAK, retry and abort | N2a header | `test_ubx` state cases, HIL ACK log | 240 |
