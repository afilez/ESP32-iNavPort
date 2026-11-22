# N2 — UBX Auto-Configuration

Status: implemented; current contract
Layer: L2
Milestone: V5
Depends on: H4, N1

## 1. Purpose

When a u-blox module is present, configure it once per boot for the requested
navigation rate and minimal NMEA, with a clean fallback to NMEA if any step is
rejected.  This tree has no UBX navigation decoder: NMEA keeps running after
configuration and a UBX provider logs that fact once per stream.

## 2. Responsibilities

- Poll the protocol version and identify u-blox.
- Send a minimal configuration sequence.
- Handle ACK/NAK.
- Fall back to NMEA parsing without a reboot.
- Never block the navigation loop.

## 3. Interface

`main/nav/ubx_cfg.h`:

```c
bool gnssUbxInitFromParams(void);
bool gnssUbxStart(void);
void gnssUbxProcess(void);
bool gnssUbxIsConfigured(void);
void gnssUbxAbort(void);

uint16_t ubxCfgBuildRate(uint8_t *out, uint16_t navHz);
uint16_t ubxCfgBuildSbas(uint8_t *out, uint8_t mode);
uint16_t ubxCfgBuildGnss(uint8_t *out, bool galileo, bool beidou, bool glonass);
```

`gnssParserSelect(gpsProvider_e)` in `main/nav/gnss_uart.h` chooses the byte
consumer at the `gnssFeedBytes` dispatch in `main/fc_main.c`: NMEA, UBLOX and
UBLOX7 feed the NMEA parser; MSP and FAKE drop the bytes.

### 3.0 Parameter consumers

| Parameter | Consumer |
|---|---|
| `gps_auto_config` | `gnssUbxInitFromParams()`; `0` starts nothing and emits no UBX byte |
| `gps_auto_baud` | logs `gps: autobaud not implemented, using the port baud` once when `1`; no scan exists on this port |
| `gps_ublox_nav_hz` | `CFG-RATE` `measRate = 1000 / navHz`, clamped to 5..200 Hz |
| `gps_sbas_mode` | `CFG-SBAS` mode and scan mask |
| `gps_ublox_use_galileo/beidou/glonass` | the matching `CFG-GNSS` enable bit |
| `gps_provider` | parser selection; writes of MSP (2) / FAKE (4) are rejected by `s_paramChecks[]` |

Baud itself comes from the serial-port baud index; there is no `gps_baud`
parameter.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| UBX frame length | `uint16_t` | 8 | 128 | 1 byte | a header length above 128 exceeds the buffer and the frame is discarded before the payload is read |
| Sync / class / id | `uint8_t` | 0 | 255 | 1 | a bad sync pair or an unknown class/id rejects the frame without advancing the step |
| Checksum (CK_A, CK_B) | `uint8_t` | 0 | 255 | 1 | a mismatch rejects the frame; the sum is computed modulo 256 |
| Step timeout | `uint32_t` | 200 | 200 | 1 ms | elapsed > 200 ms triggers one retry; the sequence aborts when retries are exhausted |
| Retry count | `uint8_t` | 0 | 3 | 1 | a fourth timeout aborts; the counter never wraps because the sequence ends |
| Measurement period (`CFG-RATE`) | `uint16_t` | 5 | 200 | 1 ms | `1000 / navHz`; `navHz` is clamped to 5..200, so the period stays 5..200 ms and can never be 0 |
| `CFG-RATE` payload length | `uint16_t` | 6 | 6 | 1 byte | fixed; any other length is a malformed frame |
| `CFG-SBAS` payload length | `uint16_t` | 8 | 8 | 1 byte | `mode, usage, maxSBAS, scanmode2, scanmode1` (u-blox field order) |
| `CFG-GNSS` payload length | `uint16_t` | 60 | 60 | 1 byte | 4-byte header plus seven 8-byte blocks (GPS, SBAS, Galileo, BeiDou, IMES, QZSS, GLONASS) |
| `CFG-PRT` baud rate | `uint32_t` | 9600 | 9600 | 1 baud | 9600 8N1 is the only value sent |
| `CFG-MSG` payload length | `uint16_t` | 3 | 3 | 1 byte | fixed; any other length is a malformed frame |

## 4. Behaviour

Sequence:

1. `UBX-MON-VER` poll, identify generation.
2. `CFG-PRT` (UART1, 9600, 8N1).
3. `CFG-RATE` (measurement period from `gps_ublox_nav_hz`).
4. `CFG-SBAS` (mode and scan mask from `gps_sbas_mode`).
5. `CFG-GNSS` (Galileo/BeiDou/GLONASS bits from the three `gps_ublox_use_*`
   parameters).
6. `CFG-NAV5` (airborne 2g dynamic model).
7. `CFG-MSG` GGA, then `CFG-MSG` RMC.

`gnssUbxInitFromParams()` starts the sequence at boot only when
`gps_auto_config` is 1.

Rules:

- One step at a time, driven by `gnssUbxProcess`; timeout 200 ms per step.
- ACK advances; NAK aborts the sequence and leaves NMEA running.
- No response after three retries aborts.
- NMEA remains the only navigation decoder in this tree; the sequence only
  configures the receiver.  A `UBLOX`/`UBLOX7` provider still feeds the NMEA
  parser and logs the missing UBX parser once per stream.

## 5. Error handling

- NAK: abort, `gnssUbxIsConfigured` false, NMEA continues.
- Timeout: retry up to 3, then abort.
- Non-u-blox module: version poll fails, sequence never starts.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 128 B RX frame buffer, 136 B TX frame buffer (largest frame is CFG-GNSS) |
| Flash | < 4 KB |
| CPU | negligible after configuration |

## 7. Tests

- `test_ubx`: scripted ACK sequence, NAK at each step, timeout, retry.
- Frame encoding: byte-exact CFG-RATE and CFG-NAV5 frames.
- Parameter capture through the fake UART: `gps_auto_config = 0` emits zero
  bytes; `= 1` sends MON-VER/CFG-PRT/CFG-RATE/CFG-SBAS/CFG-GNSS; `nav_hz` 5
  and 10 give `measRate` 200 and 100; `gps_sbas_mode = WAAS` is visible in the
  CFG-SBAS payload; each `gps_ublox_use_*` flips its CFG-GNSS bit; the autobaud
  notice appears once; `gps_provider` MSP/FAKE writes are rejected.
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
| 1 | Whether to keep NMEA enabled after UBX | on; there is no UBX decoder |
| 2 | GNSS constellation configuration | CFG-GNSS from the three `gps_ublox_use_*` parameters |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| N2a | version poll, frame encoder for CFG-PRT/RATE/NAV5/MSG | `gnss.h` | `test_ubx` byte-exact frames | 260 |
| N2b | step sequence, ACK/NAK, retry and abort | N2a header | `test_ubx` state cases, HIL ACK log | 240 |
