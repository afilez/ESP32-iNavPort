# N2 / UBX auto-configuration

Input revision: `docs/fc/components/n2-ubx-config.md` (draft, read 2026-10-23),
`main/nav/gnss_uart.h` (H4), `main/nav/nmea.h` (N1),
`docs/fc/02-coordinate-and-units.md` section 4; component document sections
3, 4, 5 and 7.

## Produced

- `main/nav/ubx_cfg.h` (new)
- `main/nav/ubx_cfg.c` (new)
- `test/spec/test_ubx_cfg.c` (new)
- `test/CMakeLists.txt` (`test_ubx_cfg`)
- `main/CMakeLists.txt` (`nav/ubx_cfg.c` in SRCS)
- `main/fc_main.c` (`gnssUbxStart()` after `gnssInit()`; the 10 Hz
  `housekeepingSlot()` feeds received chunks to `gnssUbxFeedBytes()` before
  `gnssFeedBytes()` and calls `gnssUbxProcess()` once per slot)
- `docs/fc/evidence/N2/N2-record.md`

No change to the GNSS transport, NMEA parser, position/nav modules, drivers,
config, protocol, CLI, target/Kconfig, `hw/*`, `esp32c6/*`, `main/math/*` or
other tests.

## Interface

```c
bool gnssUbxStart(void);
void gnssUbxProcess(void);
bool gnssUbxIsConfigured(void);
void gnssUbxAbort(void);

int gnssUbxFeedBytes(const uint8_t *data, int len);   /* extension */
```

The four contract functions keep the names and signatures from section 3.
`gnssUbxFeedBytes` is the shared-port routing hook required by the generation
task; it consumes UBX frames and ignores every other byte, so the same chunk
can be passed to N1 unchanged.

## Behaviour

- Sequence: MON-VER poll, CFG-PRT (UART1, 9600 8N1, UBX+NMEA in/out),
  CFG-RATE (200 ms, 5 Hz), CFG-NAV5 (airborne 2 g, dynamic model 7),
  CFG-MSG GGA on, CFG-MSG RMC on.
- UBX framing: `B5 62`, class, id, little-endian payload length, payload,
  Fletcher CK_A/CK_B over class/id/length/payload. The encoder emits one
  message per `gnssUbxProcess()` call.
- Frame vectors (fixed in the test): MON-VER poll, CFG-PRT 28 bytes,
  CFG-RATE 14 bytes (`... DE 6A`), CFG-NAV5 44 bytes, CFG-MSG GGA 11 bytes,
  CFG-MSG RMC 11 bytes.
- Receive parser: streaming state machine with a 128-byte payload buffer.
  A payload length above 128 is discarded at the length field, before any
  payload byte is stored. Bad sync, unknown class/id, wrong ACK/NAK payload
  length and bad checksum frames are dropped without advancing the step.
- MON-VER response: class `0x0A`, id `0x04`, at least 30 payload bytes; the
  30-byte software version must be printable ASCII, NUL-terminated inside the
  30 bytes, and contain at least one hex digit. A poll ACK does not advance
  the step; only a valid MON-VER response does. A non-u-blox response aborts.
- ACK (`0x05/0x01`) with an echoed class/id advances one step. NAK
  (`0x05/0x00`) with a matching echo aborts immediately. ACK/NAK for another
  step is ignored.
- Timing: 200 ms per-step timeout. A timeout retries the same message up to
  three times; the fourth timeout aborts. A 20 ms inter-message gap follows
  an ACK/MON-VER before the next frame. No call blocks.
- `gnssUbxAbort()` stops TX and leaves NMEA parsing untouched.
  `gnssUbxIsConfigured()` is true only after the final CFG-MSG ACK.

## Deviations

1. **File name.** The generation task requires `main/nav/ubx_cfg.h/.c`;
   section 3 names `main/nav/gnss_ubx.h`. Public symbols stay `gnssUbx*`.
2. **`gnssUbxFeedBytes` added.** The section 3 interface has no byte-feed
   entry point, while the task requires ACK/NAK bytes on the shared GNSS port
   to reach N2 before NMEA. The parser exposes no second transport or port.
3. **CFG-MSG content.** Section 4 says NAV-PVT on and NMEA off; the task
   requires CFG-MSG to enable GGA/RMC. The task wording is applied: GGA and
   RMC output rates are set to 1 on the current port. NAV-PVT is not enabled
   and NMEA is not disabled, so NMEA remains available as the fallback.
4. **CFG-CFG omitted.** Section 4 does not document a save command, so no
   CFG-CFG frame is sent.
5. **Inter-message delay.** Section 3/4 specify only the 200 ms step timeout,
   not a gap between messages. This session uses 20 ms after an ACK/valid
   MON-VER before the next frame.
6. **Version-string test.** Section 7 says a non-hex version string aborts
   the poll. The validator accepts printable ASCII with at least one hex
   digit; the test feeds `ZZZZ` (no hex digit) and expects an abort.
7. **NAK echo.** A NAK aborts only when its two payload bytes equal the
   current step's class/id; a NAK for another message is ignored like a
   mismatched ACK.

## Tests

`test_ubx_cfg` (19 tests, linked with the H4 fake UART/clock and N1):

- no TX before `gnssUbxStart()`, and NULL/empty feed is safe;
- MON-VER poll and CFG-PRT byte-exact vectors; valid MON-VER response
  advances to CFG-PRT;
- byte-exact CFG-RATE, CFG-NAV5, CFG-MSG GGA and CFG-MSG RMC vectors;
- full scripted ACK sequence reaches `gnssUbxIsConfigured() == true` and then
  stays silent;
- NAK at every CFG step aborts and stops TX;
- three timeout retries each resend the same frame; the fourth timeout aborts;
- ACK for the wrong step and an ACK for the MON-VER poll do not advance;
- bad sync pair, wrong class/id, wrong ACK payload length, bad checksum and a
  length field of 129 are each rejected before a later valid MON-VER is
  accepted;
- a non-hex MON-VER version abort leaves NMEA working;
- `gnssUbxAbort()` mid-step returns to NMEA and ignores later ACKs;
- the fourth timeout aborts the UBX sequence while GGA parsing still
  produces a valid fix.

## Build and test evidence

Host:

```text
$ cmake .. -DCMAKE_BUILD_TYPE=Debug && make -j$(nproc)
[100%] Built target test_ubx_cfg

$ ./test_ubx_cfg
19 Tests 0 Failures 0 Ignored
OK

$ ctest --output-on-failure
100% tests passed, 0 tests failed out of 28
Total Test time (real) =   2.01 sec
```

Baseline was 27 tests; `test_ubx_cfg` is the 28th and all 27 existing tests
still pass.

FC_GY87 build:

```text
$ source tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/ubx_cfg.c.obj
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x4b560 bytes. Smallest app partition is
0x100000 bytes. 0xb4aa0 bytes (71%) free.
Project build complete.
BUILD_EXIT=0
```

## Open questions

- No u-blox module was attached: ACK timing, the MON-VER ASCII layout and the
  5 Hz NAV-PVT/NMEA behaviour still need HIL evidence.
- The task enables GGA/RMC while section 4 describes NAV-PVT and NMEA off;
  the final navigation consumer (N3/N5) will decide whether NMEA or NAV-PVT
  is the production path.
- 20 ms is a session-local inter-message gap because the document has no
  numeric value; it should be frozen if a later segment depends on it.
- CFG-CFG persistence is not sent; the module configuration is re-applied
  every boot.

Next: component complete.
