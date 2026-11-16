# MSP airspeed read path — diagnosis and fix

Input revision: baseline `d8f82b5` (`.work/task-c`)
Produced: `main/protocol/msp/msp_protocol.{c,h}`, `main/protocol/msp/msp_sensor.{c,h}`,
`test/spec/test_msp_sensor.c`, `test/CMakeLists.txt`
Build: `cd test && cmake -S . -B build && cmake --build build -j4` -> exit 0
Tests: `ctest --test-dir build --output-on-failure` -> 56/56 passed (tail below)
Hardware: none. No airspeed sensor was connected for this record.

## Question

The MSP airspeed read path was reported broken ("no reading"). The claim was
checked against the iNav 7.1.0-RC1 wire format, not against the report.

## Six-point verdict

| # | Point | Verdict | Citation | Action |
|---|-------|---------|----------|--------|
| 1 | Frame type | The sensor frames are **MSPv2 native** (`$X<`, CRC8-DVB-S2), and the parser already had a v2-native state machine. It can receive iNav-shaped airspeed frames. The report's premise ("parser expects v1 `$M<`") is false. | iNav `src/main/msp/msp_serial.c:96-131` (`$`/`X`/`<` states), `:219-255` (v2-native body); project `main/protocol/msp/msp_protocol.c:193-233`; measured stream documented in `main/protocol/msp/AGENTS.md` ("MSP v2 native with direction byte `<`") | No framing rewrite. Left v2 native as-is; added a v2-only gate in the sensor layer so v1 cannot alias into the airspeed id. |
| 2 | Checksum | The v2 checksum was already correct: CRC8-DVB-S2 starts at 0 and covers `flags`, 16-bit `cmd` (LE), 16-bit `size` (LE) and payload. The v1 XOR path was **wrong**: it recomputed the checksum from an overwritten payload buffer and included one stale byte. | iNav `msp_serial.c:361-363` (v2 CRC over `mspHeaderV2_t` + payload), `src/main/common/crc.c:58-78` (poly 0xD5); iNav v1 `msp_serial.c:134-176` (running XOR of size+cmd+payload); project `msp_protocol.c:179-191` (v1) and `:222-233` (v2) | v2 untouched. v1 changed to the running `s_checksum1` that iNav uses; v1 size now bounded by `MSP_PORT_INBUF_SIZE`. |
| 3 | Payload layout | Matches field by field: `uint8_t instance`, `uint32_t timeMs`, `float diffPressurePa`, `int16_t temp` (centi-°C), packed, little-endian, 11 bytes. Only the field spelling differs (`temperature` vs iNav `temp`); offset and width are identical. | iNav `src/main/msp/msp_protocol_v2_sensor_msg.h:71-76`; project `main/protocol/msp/msp_sensor.h:13-21` | No layout change. Accessor names unchanged (`mspSensorGetDiffPressure`, `mspSensorGetTemperature`). |
| 4 | Command id and direction | `MSP2_SENSOR_AIRSPEED` is `0x1F06`. In iNav the **sensor sends it to the FC** and the FC consumes it in `mspProcessSensorCommand`; the frame direction is `<` (to FC). The project matches: `<` accepted, command `0x1F06` consumed by the sensor layer. | iNav `src/main/msp/msp_protocol_v2_sensor.h:25`; `src/main/fc/fc_msp.c:3978-4016` and `:4035-4037`; `src/main/drivers/pitotmeter/pitotmeter_msp.c:75-82`; project `msp_protocol.c:193-233`, `msp_sensor.c:99-117` | No direction change. |
| 5 | Buffer size | `MSP_PORT_INBUF_SIZE` is 192, same as iNav (`msp_serial.h:59`). A max v2 native payload is 192 bytes, so the payload buffer is exactly sufficient and cannot overflow. A jumbo header is a v1-only construct and is not needed for v2. The parser could **not** wedge, but a frame whose tail (checksum) was lost consumed the next frame's `$` as its checksum, losing one good frame. The v1 path had **no size bound** and could write past `s_inbuf`. | iNav `msp_serial.h:59`, `msp_serial.c:219-255`; project `msp_protocol.h:46`, `msp_protocol.c:145-233` | Added v1 size bound (`msp_protocol.c:152`). On a rejected checksum the parser now re-arms on the rejected byte, so a following `$` immediately starts the next frame (`mspRestartFromIdle`, `msp_protocol.c:51-59`, used at `:188-189`, `:230-231`, `:236`). `HEADER_START/M/X` also re-arm on `$` (`:108-143`). Mid-payload truncation still costs at most one following frame, exactly as iNav; the stream resumes at the next `$`. |
| 6 | Wiring on `FC_GY87` | **Bound.** `CONFIG_TARGET_FC_GY87` declares the LP UART as MSP receive: RX GPIO4, TX disabled, 115200 8N1. `uartInit()` starts `lpMspInit()`, `uartReadMSP()` reads `lpMspRead()`, and `fcBridgeSensorProcess()` feeds every byte to `mspProcessByte()` and calls `mspSensorProcess()` on `COMMAND_RECEIVED`. The bridge registers the sensor endpoint whenever the resolved port config has `PORT_FUNCTION_MSP` (port 2 default). So the port is not the fault. | `main/target_config.h:24`, `:40-41`, `:56-59`; `main/uart/uart_manager.c:110-116`, `:197-208`; `esp32c6/lp_uart_msp.c:20-96`; `main/bridge/fc_bridge.c:21-35`, `:184-211`; `main/config/port_config_defaults.h:13-18`, `:83-85`, `:120-121` | None. Reported as bound; no fabricated binding. |

## What was actually wrong

The v2-native path was already able to decode iNav's airspeed frame; the
report's root-cause hypothesis (v1 framing / XOR checksum for the sensor) is
not supported by the source. The defects found and fixed are:

1. **v1 was misparsed and could alias the airspeed id.** The old code built
   the command as `payload[1] | (size << 8)`, so a v1 frame with `size=0x1F`,
   `cmd=0x06` produced `0x1F06`. Its checksum also read one byte past the
   payload. Fixed to iNav's running XOR and 8-bit command
   (`msp_protocol.c:145-191`). The sensor layer now additionally requires
   `packet->version == 2` (`msp_sensor.c:87-98`).
2. **v1 could overflow `s_inbuf`.** A v1 size up to 255 was accepted into a
   192-byte buffer. Bounded at `msp_protocol.c:152`.
3. **A lost checksum byte swallowed the next frame's `$`.** Rejected
   checksum bytes are re-examined from IDLE (`msp_protocol.c:51-59`).
4. **Age was reported as 0 before the first frame**, which hid a dead link.
   `mspSensorGetAgeMs()` now grows from `mspSensorInit()` until the first
   accepted frame, then from that frame (`msp_sensor.c:143-148`).
5. **No diagnostic surface.** Added `mspSensorGetFrameCount()`,
   `mspSensorGetRejectedFrameCount()`, `mspSensorGetChecksumErrorCount()` and
   `mspSensorGetStatusString()` (`msp_sensor.h:44-59`,
   `msp_sensor.c:150-186`). The status string is the intended source for a
   console `pitot` line; `main/cli/console.c` is owned by another change and
   was not touched. Console wiring is a follow-up.

No reading is zeroed on staleness. `mspSensorIsValid()` returns false after
500 ms (`PITOT_STREAM_TIMEOUT_MS`) while the last pressure and temperature stay
intact, and the age keeps growing. `mspSensorCalculateAirspeedCms()` was not
changed.

## Test coverage

`test/spec/test_msp_sensor.c` (new executable `msp_sensor_tests`):

| Test | What it proves |
|---|---|
| `accepts_inav_v2_airspeed_frame` | A well-formed `$X<` frame with the 11-byte iNav payload updates pressure and temperature and is reported valid. |
| `rejects_bad_checksum_keeps_reading` | A corrupted CRC rejects the frame, increments the checksum counter, and preserves the previous reading. |
| `truncated_tail_recovers_next_frame` | A frame missing its CRC does not wedge the parser; the next good frame is accepted (checksum error counted once). |
| `rejects_v1_framing_instead_of_misparsing` | A valid v1 `$M<` frame carrying the same payload is parsed as v1 and refused by the sensor layer; pressure stays untouched. |
| `rejects_barometer_command` | Interleaved `0x1F05` frames are not mistaken for airspeed. |
| `age_grows_when_stale` | Age grows before the first frame and after the 500 ms stale timeout; data is preserved. |
| `status_string_reports_state` | Status reports `no-frame` / `valid` / `stale`. |

## ctest tail

```text
      Start 55: test_alt_hold
55/56 Test #55: test_alt_hold ...................................   Passed    0.01 sec
      Start 56: test_float_ref
56/56 Test #56: test_float_ref ..................................   Passed    0.63 sec

100% tests passed, 0 tests failed out of 56
```

Note: `ctest` must be run against the build tree (`ctest --test-dir build`, or
from `test/build`); running plain `ctest` in `test/` finds no `CTestTestfile`
because CMake writes it under `build/`. This is the pre-existing harness
layout, unchanged.

## Remaining hardware question

The parser now provably accepts the frames iNav's encoder produces, but no
airspeed sensor was on the bench: **live LP UART readings on `FC_GY87` remain
unverified on hardware**, as does the eventual console `pitot` line.
