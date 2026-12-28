# N1 / NMEA parser

Input revision: `docs/fc/components/n1-nmea-parser.md` (draft, read 2026-10-23),
`main/nav/gnss_uart.h` (H4), `docs/fc/02-coordinate-and-units.md` section 5;
component document sections 3, 4, 5 and 7.
The requested `main/nav/position.h` does not exist yet.

## Produced

- `main/nav/nmea.h` (new)
- `main/nav/nmea.c` (new)
- `test/spec/test_nmea.c` (new)
- `test/CMakeLists.txt` (`test_nmea`)
- `main/CMakeLists.txt` (`nav/nmea.c` in SRCS)
- `main/fc_main.c` (`gnssInit()`, 10 Hz `uartReadGNSS()` drain into
  `gnssFeedBytes()`)
- `docs/fc/evidence/N1/N1-record.md`

No change to the GNSS transport, position/nav modules, drivers, config,
protocol, CLI, target/Kconfig, `hw/*`, `esp32c6/*`, `main/math/*` or other
tests.

## Interface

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
    uint32_t utcMsOfDay;   /* extension, see deviations */
} gnssFix_t;

bool     gnssInit(void);
void     gnssProcess(void);
int      gnssFeedBytes(const uint8_t *data, int len); /* extension */
bool     gnssGetFix(gnssFix_t *out);
uint32_t gnssChecksumErrors(void);
```

The `gnssFix_t` fields follow section 3 in order; `utcMsOfDay` is appended.

## Behaviour

- Sentence buffer: 128 bytes. A `$` starts a sentence; bytes are stored up
  to 128 and any further bytes set an overflow flag. The sentence is
  discarded at the next newline, so a 129-byte sentence never writes past the
  buffer.
- Framing: `\n` terminates; one trailing `\r` is stripped. Both CRLF and LF
  work. A new `$` abandons the current partial sentence. Bytes before the
  first `$` are ignored.
- Checksum: `*hh` (two hex digits) with XOR over the bytes between `$` and
  `*`. A missing/short/extra checksum field drops the sentence without a
  counter increment. A non-hex digit or a mismatch drops it and increments
  `gnssChecksumErrors`.
- Field splitting is a linear scan over the sentence body into a fixed
  20-entry array; no `strtok`, no allocation, no `sscanf`.
- Talkers: any two upper-case characters followed by `GGA`, `RMC` or `VTG`
  (GP/GN/GL/GA/GB/BD/...). Other types are ignored.
- GGA: UTC, lat/lon, fix quality, satellites, HDOP, MSL altitude. A fix with
  quality >= 2 requires time, position, hemisphere and altitude; a missing or
  out-of-range field drops the whole sentence and keeps the previous fix.
  Quality < 2 updates fix type/satellites/HDOP/time, keeps the last position
  and forces `valid = false`.
- RMC: UTC, status, position, speed (knots), true course, date. Status `A`
  merges into the fix and keeps the GGA fix type. Status `V` sets
  `fixType = 0` and `valid = false` without touching the last position.
- VTG: true course, speed. Knots are the primary source, km/h is the
  fallback. VTG does not create a fix type of its own.
- Units: E7 degrees, millimetres, cm/s, centidegrees, milliseconds. No
  float/double. Coordinates use the exact `ddmm.mmmm` / `dddmm.mmmm` width,
  up to seven fraction digits, with the eighth digit used for one rounding.
- Speed: knots * 463 / 9000 (milli-knots to cm/s), km/h / 36 (milli-km/h to
  cm/s), both through int64 and saturated to int32.
- Course: centidegrees wrapped to 0..35999; 360.00 maps to 0.
- HDOP: stored as hundredths, saturated at 65535 (open question 3).
- Fix age: `valid` requires `fixType >= 2`, `valid` from the last sentence,
  and `(now - timestamp) <= 2000 ms`. No data for 2 s keeps the last fix but
  returns `valid = false`.
- `gnssProcess()` drains `uartReadGNSS()` with a zero timeout and feeds the
  bytes to the same state machine; it never blocks.

## FC_GY87 wiring

`fcMain()` calls `gnssInit()` after `gnssUartInit()`.

`housekeepingSlot()` (10 Hz) loops `uartReadGNSS(buf, 64, 0)` and passes every
non-empty chunk to `gnssFeedBytes()`. The H4 read pumps the transport itself,
so no separate `gnssUartPump()` call remains. The parser keeps the last fix in
its static `gnssFix_t`; `gnssGetFix()` is the consumer entry point.

## Deviations

1. **File name.** The generation task requires `main/nav/nmea.h/.c`; section
   3 names `main/nav/gnss.h`. The public symbols stay `gnss*` as specified in
   section 3.
2. **`gnssFeedBytes` added.** Section 3 has no byte-feed entry point but the
   task requires the 10 Hz slot to drain `uartReadGNSS()` into the parser and
   section 7 requires partial/interleaved reads. The extra function is a thin
   wrapper over the state machine; `gnssProcess()` remains the contract path.
3. **`utcMsOfDay` added.** Section 3 has no UTC field, while the task requires
   UTC time. The field is appended after `valid`, so section 3 field order is
   unchanged.
4. **Altitude unit.** Section 3/3.1 and the field name `altMm` require
   millimetres, so altitude is stored in mm. The task checklist's "altitude in
   cm" is not applied; changing it would violate the normative interface and
   the field name.
5. **HDOP scale.** Section 9 question 3 leaves the scale open. This session
   stores hundredths (0.9 -> 90) and saturates at 65535.
6. **Validity boundary.** "Younger than 2 s" is implemented as age
   <= 2000 ms, matching section 3.1 ("above 2000 ms ... invalid").
7. **Coordinate precision.** At most seven fraction digits are used, with the
   eighth digit for rounding; NMEA receivers emit at most seven. This avoids a
   wider intermediate without double rounding.
8. **RMC-only fixes.** RMC status `A` sets the position but does not invent a
   GGA quality; `valid` therefore still requires a GGA/RMC-derived fix type
   >= 2.
9. **Checksum counter reset.** `gnssInit()` resets the counter, matching the
   init-resets-diagnostics convention.
10. **No 30-minute replay.** Section 7 asks for a replay; no recorded NMEA
    stream or receiver was available in this session. The host tests cover the
    parse, framing, checksum, range, timeout and multi-sentence paths.

## Tests

`test_nmea` (25 tests, linked with the H4 fake UART and fake clock):

- valid GGA -> known E7 lat/lon (481173000 / 115166667), 545400 mm,
  fixType 2, 8 satellites, HDOP 90, UTC 45319000 ms, timestamp 1000 ms;
- valid RMC -> 10 knots = 514 cm/s, course 9000 cdeg, UTC update;
- VTG knots and km/h fallback -> 514 cm/s, course 9000 cdeg;
- bad checksum and non-hex checksum -> counter 1, sentence dropped;
- truncated sentence -> no counter, no fix;
- LF-only and CRLF termination;
- interleaved garbage and an unknown type are ignored;
- byte-by-byte partial chunks assemble one sentence;
- empty required field and a short GGA keep the previous fix;
- S/W hemisphere -> negative E7;
- high-precision fraction `4807.0381234` -> 481173021;
- eight-digit fraction carry `01131.99999995` -> 115333333;
- no-fix GGA -> `valid = false`, last position kept;
- RMC `V` -> `fixType = 0`, `valid = false`;
- timeout: age 2000 ms valid, age 2001 ms invalid, last fix kept;
- GGA + RMC + VTG merge -> fixType 2, 8 satellites, HDOP 90, merged
  position/speed/course;
- latitude 91 deg and longitude 181 deg rejected, previous fix kept;
- 129-byte sentence without a newline dropped, then a valid sentence parses;
- NULL/zero-length feed is safe;
- `gnssProcess()` drains the H4 transport into the parser.

## Build and test evidence

Host:

```text
$ cmake .. && make -j$(nproc)
[100%] Built target test_nmea

$ ./test_nmea
25 Tests 0 Failures 0 Ignored
OK

$ ctest --output-on-failure
100% tests passed, 0 tests failed out of 27
Total Test time (real) =   1.92 sec
```

Baseline was 26 tests; `test_nmea` is the 27th and all 26 existing tests still
pass.

FC_GY87 build:

```text
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/nmea.c.obj
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x4a7f0 bytes. Smallest app partition is
0x100000 bytes. 0xb5810 bytes (71%) free.
Project build complete.
```

Exit code 0.

## Open questions

- Hardware is not verified: no NMEA receiver was attached and no 30-minute
  replay was recorded.
- HDOP scaling remains undecided (section 9 question 3); hundredths is a
  parser-local choice with no consumer in V5.
- `utcMsOfDay` is an extension to section 3; N2/N3 consumers should agree on
  whether the date is needed.
- `gnssFeedBytes` is an extension for the FC slot; it should be folded into
  section 3 if the transport-integration split is kept.

Next: component complete.
