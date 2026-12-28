# H4 / GNSS UART transport

Input revision: `docs/fc/components/h4-uart-gnss.md` (draft, read 2026-10-23),
`main/target_config.h` (`CONFIG_TARGET_FC_GY87` branch), `hw/hal_uart.h`,
`main/uart/uart_manager.{h,c}`, `main/uart/uart_config.h`, `main/fc_main.c`.

## Produced

- `main/nav/gnss_uart.h` (new)
- `main/nav/gnss_uart.c` (new)
- `test/spec/test_gnss_uart.c` (new)
- `test/CMakeLists.txt` (`test_gnss_uart`, `main/nav` include path)
- `main/CMakeLists.txt` (`nav/gnss_uart.c` in SRCS)
- `main/fc_main.c` (GNSS init after `uartInit()`, pump in the 10 Hz slot)
- `docs/fc/evidence/H4/H4-record.md`

No change to `main/uart/*`, drivers, `main/target_config.h`, `hw/*`,
`esp32c6/*`, Kconfig or any other test. `UART_BUF_GNSS_SIZE` (256) was already
added by B1 and is reused as the ring size.

## Interface

```c
#define GNSS_UART_PORT 1
bool gnssUartInit(bool uartReady);
int  gnssUartPump(void);
int  uartReadGNSS(uint8_t *buf, int maxLen, int timeoutMs);
int  uartWriteGNSS(const uint8_t *data, int len);
int  gnssUartAvailable(void);
uint32_t gnssUartOverflowCount(void);
```

`uartReadGNSS` / `uartWriteGNSS` keep the §3 signatures and map to port 1.
`gnssUartInit` takes the result of `uartInit()` so the manager failure path is
observable at runtime; it returns false and never touches the port when the
manager failed or the build binds no GNSS port.

## Behaviour

- Port: UART1 at 9600 8N1 (GPIO6 TX / GPIO7 RX), configured by the existing
  `uartInit()` from `TARGET_PORT1_*`; no runtime protocol switching.
- Ring: 256 bytes (`UART_BUF_GNSS_SIZE`), static, no allocation.
- Pump: reads with `timeoutMs = 0` on every driver call, so it never blocks.
  A call is bounded to 8 reads of at most 64 bytes. Returns bytes appended.
- Overflow: when the ring is full, the pump keeps reading the driver and
  discards the newest bytes, adding the discarded count to the overflow
  counter. Old bytes already buffered are never corrupted.
- Read: pumps first, then returns buffered bytes. `maxLen <= 0`, NULL buffer
  or a failed init returns 0 and consumes nothing. `maxLen` is clamped to 256.
  With an empty ring and `timeoutMs > 0` the call delegates to the port-level
  driver for at most `timeoutMs`; with `timeoutMs <= 0` it returns 0
  immediately.
- Write: `len <= 0` or NULL returns 0 and writes nothing; `len` is clamped to
  256. The FC poll path never calls it, so TX stays idle.
- No NMEA/UBX parsing in this component.

## FC_GY87 wiring

`fcMain()` stores the `uartInit()` result, calls `gnssUartInit(uartReady)` once,
and `housekeepingSlot()` (10 Hz) calls `gnssUartPump()` before
`sensorBusProcess10Hz()`. No faster pump is required by the document: at
9600 baud the link carries about 96 bytes per 100 ms slot, below the 256-byte
ring. `uartReadGNSS` also pumps on demand for N1.

## Deviations

1. **Manager vs. path conflict.** §3 puts the GNSS accessors in
   `main/uart/uart_manager.h`, but the task's MUST NOT forbids modifying the
   UART manager. The GNSS-named transport therefore lives in
   `main/nav/gnss_uart.c` and delegates to the existing port-level
   `uartReadIBUSPort()` / `uartWriteIBUSPort()` on port 1. No second driver is
   created and navigation code still does not use IBUS names directly.
2. **Pump, ring and overflow are not specified by §3/§4.** They are required
   by the generation task and implemented with the documented 256-byte bound.
   The document does not state which side is dropped; this session keeps the
   oldest bytes and drops the newest, and records it here.
3. **Init signature.** The document has no component init function (it relies
   on `uartInit()`). `gnssUartInit(bool uartReady)` was added to expose the
   "init failure" test path without test-only hooks.
4. **Numeric clamp.** `maxLen`/`len` above 256 are clamped rather than
   rejected, matching the §3.1 note that a value above the ring size cannot be
   satisfied in one call.
5. **No HIL NMEA capture.** §7 asks for a host-sent NMEA sentence; no board
   was attached in this session. The mock test covers byte integrity instead.

## Tests

`test_gnss_uart` (15 tests, existing `fake_uart` mock and clock):

- init binds and clears state; init failure when `uartReady` is false;
  init failure clears buffered state and does not consume driver bytes;
- pump moves queued bytes into the ring; read pumps without an explicit pump;
- ring wraps across cycles; a straddled head/tail preserves both segments;
- overflow keeps the oldest 256 bytes, counts the newest 44 of a 300-byte
  burst and leaves the driver empty;
- `maxLen <= 0` and a NULL buffer consume nothing; `maxLen = 4096` clamps to
  256;
- empty ring with `timeoutMs = 0` or `-1` returns 0 without advancing the fake
  clock (non-blocking);
- write with `len <= 0`, negative length or NULL writes nothing; a valid write
  returns the byte count and appears on the TX side;
- init + pump + read leave the TX side empty (TX pin idle).

## Build and test evidence

Host:

```text
$ cmake .. && make -j$(nproc)
[100%] Built target test_gnss_uart

$ ./test_gnss_uart
15 Tests 0 Failures 0 Ignored
OK

$ ctest --output-on-failure
26/26 Test #26: test_gnss_uart ...................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 26
Total Test time (real) =   2.01 sec
```

Baseline was 25 tests; `test_gnss_uart` is the 26th and all 25 existing tests
still pass.

FC_GY87 build:

```text
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/nav/gnss_uart.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
[7/9] Linking CXX executable sensor_converter.elf
sensor_converter.bin binary size 0x49410 bytes. Smallest app partition is 0x100000 bytes. 0xb6bf0 bytes (71%) free.
Project build complete.
BUILD_EXIT=0
```

## Open questions

- Hardware is not tested: no GNSS receiver, no NMEA capture and no check of
  GPIO6/7 levels on the bench.
- The TX path exists for future UBX configuration (§9 Q1) but is untested on
  hardware; FC_GY87 never calls it.
- No consumer drains the ring yet. In a transport-only build the 10 Hz pump
  fills 256 bytes in about three slots and then counts overflow by design;
  N1 must call `uartReadGNSS()` to drain it. This is expected until N1 lands.

Next: component complete.

---

## 2026-11-02 bench record — FC full-alignment H4 (`feature` command)

This directory holds two records: the original GNSS UART transport record above
and the full-alignment H4 task below (the two plans reuse the H4 id).

Board: ESP32-C6FH4 on `/dev/ttyACM1`
Firmware: `FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`
Flash: `idf.py -D SDKCONFIG=sdkconfig.fc_gy87 -B build_fc flash`
Date: 2026-11-02

Command: CLI entered with a leading `#`; `feature list`, then `feature`.

Output:

```text
# feature list
Available: LED_STRIP STATUS_LED BEEPER
# feature
Enabled: LED_STRIP STATUS_LED
```

Verdict: (b) met. `feature list` prints exactly the three supported names and
`feature` reports the two enabled ones.
