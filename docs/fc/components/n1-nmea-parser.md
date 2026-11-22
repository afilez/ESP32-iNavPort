# N1 — NMEA Parser

Status: implemented; current contract
Layer: L1
Milestone: V5
Depends on: H4

## 1. Purpose

Parse NMEA 0183 GGA, RMC and VTG into a single GNSS fix at 5 Hz.

## 2. Responsibilities

- Accumulate a sentence until `\r\n`, max 128 bytes.
- Validate the `*hh` checksum.
- Parse GGA (position, altitude, fix quality, satellites, HDOP).
- Parse RMC (date/time, speed, course, status).
- Parse VTG (course and speed).
- Publish one `gnssFix_t` with a timestamp.

## 3. Interface

`main/nav/gnss.h`:

```c
typedef struct {
    int32_t latE7;
    int32_t lonE7;
    int32_t altMm;
    int32_t speedCms;
    int32_t courseCdeg;
    uint8_t fixType;
    uint8_t satellites;
    uint16_t hdop;
    uint32_t timestampMs;
    bool valid;
} gnssFix_t;

bool gnssInit(void);
void gnssProcess(void);
bool gnssGetFix(gnssFix_t *out);
uint32_t gnssChecksumErrors(void);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `latE7` | `int32_t` | -900000000 | 900000000 | 1e-7 deg | a field outside +-90 deg is rejected and the last fix is kept |
| `lonE7` | `int32_t` | -1800000000 | 1800000000 | 1e-7 deg | a field outside +-180 deg is rejected and the last fix is kept |
| `altMm` | `int32_t` | -2147483648 | 2147483647 | 1 mm | int32 headroom; an NMEA altitude field cannot reach the limit |
| `speedCms` | `int32_t` | -2147483648 | 2147483647 | 1 cm/s | knots are scaled through an `int64` intermediate and saturated to `int32` |
| `courseCdeg` | `int32_t` | 0 | 35999 | 0.01 deg | wrapped to [0, 35999] by `cdegWrap360`; 360.0 deg maps to 0 |
| `fixType` | `uint8_t` | 0 | 255 | 1 | a field above 255 is rejected; `valid` requires >= 2 |
| `satellites` | `uint8_t` | 0 | 255 | 1 | a field above 255 is rejected |
| `hdop` | `uint16_t` | 0 | 65535 | TBD | saturates at 65535; the scale is undecided (open question 3) |
| `timestampMs` | `uint32_t` | 0 | 4294967295 | 1 ms | wraps; age is computed by subtraction |
| `valid` | `bool` | 0 | 1 | — | forced to 0 when `fixType < 2` or the fix is older than 2000 ms |
| Sentence length | `uint16_t` | 1 | 128 | 1 byte | bytes past 128 are discarded and the sentence is dropped at `\r\n` |
| Checksum field | `uint8_t` | 0 | 255 | 1 | a non-hex digit or a mismatch drops the sentence and increments the counter |
| `gnssChecksumErrors` | `uint32_t` | 0 | 4294967295 | 1 error | wraps modulo 2^32; diagnostic only |
| Fix age | `uint32_t` | 0 | 2000 | 1 ms | above 2000 ms the fix becomes invalid; the age is not stored |

## 4. Behaviour

- Default port: UART1 at 9600 8N1.
- Accept only `$GPGGA`, `$GNRMC`, `$GNVTG` and their `xx` variants; other
  sentences are ignored.
- A fix is `valid` when fixType >= 2 and the last update is younger than 2 s.
- Altitude: geoid separation is ignored in V5; altitude is MSL as reported.
- Speed: RMC knots converted to cm/s; VTG km/h is a fallback.
- Course: RMC/VTG true course in centidegrees.
- The parser never blocks; `gnssProcess` drains available bytes.

## 5. Error handling

- Bad checksum: drop the sentence, increment the counter.
- Truncated sentence: drop.
- Unknown sentence: ignore.
- No data for 2 s: `valid = false`, keep the last fix for diagnostics.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | 128 B sentence buffer + fix |
| CPU | < 1% at 5 Hz |
| Latency | < 200 ms |

## 7. Tests

- `test_gnss`: recorded GGA/RMC/VTG, mixed talkers, checksum failure,
  truncated sentence, 30-minute replay.
- Coordinate conversion: known sentence -> known E7 values.
- Timeout: 2 s without data invalidates the fix.
- Failure paths: a sentence of 129 bytes without `\r\n` is dropped at the
  buffer limit and no byte past 128 is written; a checksum field containing a
  non-hex digit is rejected; a GGA with too few fields or an empty field
  between two commas is dropped and the published fix is unchanged; a latitude
  field of 91 deg and a longitude field of 181 deg are rejected instead of
  overflowing; `fixType = 0` yields `valid = false`.

## 8. Acceptance evidence

Test output and a 30-minute replay with zero parse errors.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Whether to support GLONASS/BeiDou talkers | yes, `xx` wildcard |
| 2 | Whether altitude uses geoid separation | no in V5 |
| 3 | Scale of `gnssFix_t.hdop` (`uint16`): hundredths or tenths | TBD; parsed and stored only, no consumer in V5 |
