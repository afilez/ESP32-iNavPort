# P4 / 1

Input revision: `docs/fc/components/p4-crsf-attitude.md` (status: draft, read 2026-10-23)

Produced:
- `main/telemetry/crsf_telem.h`
- `main/telemetry/crsf_telem.c`
- `test/spec/test_crsf_telem.c` (14 Unity tests)
- `test/CMakeLists.txt` (`test_crsf_telem` target and ctest entry)
- `main/CMakeLists.txt` (`telemetry/crsf_telem.c`)
- `main/fc_main.c` (10 Hz telemetry call in the housekeeping slot, RC-link
  gate derived from `fcBridgeGetChannels()`); the existing 0x0A airspeed path
  is untouched
- `tools/crsf_host/crsf_protocol.py` and `tools/crsf_host/main.py` (decode and
  print 0x1E attitude and 0x02 GPS so the new frames are observable)
- this record

## Behaviour implemented

- `crsfBuildAttitudeFrame()` emits address 0xC8, type 0x1E, length field 8 and
  a 6-byte payload in the CRSF order pitch, roll, yaw.  Units are
  `radians * 10000`, as used by iNav/EdgeTX; M4 centidegrees are converted via
  decidegrees and wrapped to [-1800, 1800] decidegrees before scaling.
- `crsfBuildPositionFrame()` emits address 0xC8, type 0x02 (GPS), length field
  17 and the 15-byte iNav payload: latitude/longitude E7, ground speed in
  0.1 km/h, course in 0.01 deg, altitude in metres with the +1000 offset, and
  satellites.  Latitude/longitude outside the geodetic ranges are rejected.
- Both builders delegate framing, length and CRC8/DVB-S2 to
  `crsfBuildFrame()`; no framing code is duplicated.
- The service writes at most one frame per `CRSF_TELEMETRY_PERIOD_MS` (100 ms,
  10 Hz), alternating attitude and position.  A frame is consumed from the
  schedule even when the source is invalid or the sink is busy, so there is no
  retry burst.  The sink is a single-shot callback; a short/zero write drops
  the frame.  No dynamic allocation; the frame buffer is 64 bytes.
- FC wiring: `crsfTelemInit(uartWriteCRSFReceiver)` at boot; the 10 Hz
  housekeeping slot passes the latest attitude snapshot and GNSS fix plus a
  link-up flag.  Link-up requires a valid channel snapshot no older than
  `TARGET_RC_FAILSAFE_MS`.

## Build and test evidence

```text
$ cmake -S test -B test/build && cmake --build test/build -j
...
[100%] Built target test_crsf_telem
```

```text
$ cd test/build && ctest --output-on-failure
...
25/34 Test #25: test_crsf_telem ..................   Passed    0.00 sec
...
100% tests passed, 0 tests failed out of 34
```

34 tests: the 33 pre-existing tests plus `test_crsf_telem` (14 Unity cases,
0 failures).  `test_crsf_telem` covers byte-exact attitude and position frames,
length/CRC, angle wrap and sign, speed/altitude/course scaling, invalid/NULL
sources, short and negative buffers, geodetic bounds, airspeed isolation,
10 Hz rotation, busy-sink drop and link/source gating.

```text
$ . tools/reference/esp-idf/export.sh
$ idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
...
[3/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/telemetry/crsf_telem.c.obj
[4/9] Building C object esp-idf/main/CMakeFiles/__idf_main.dir/fc_main.c.obj
...
sensor_converter.bin binary size 0x4ee20 bytes. Smallest app partition is
0x100000 bytes. 0xb11e0 bytes (69%) free.
Project build complete.
```

Exit code 0.

```text
$ python3 tools/crsf_host/main.py --self-test
crsf_host self-test: ok
```

Exit code 0.

## Deviations

- Path: the task allows `main/telemetry/crsf_telem.h/.c`; this was used instead
  of adding the declarations to `main/bridge/crsf_bridge.h`.
- §3.1 lists the 0x1E fields as `int16, 0.1 deg`.  CRSF 0x1E (iNav 7.1.0-RC1
  `telemetry/crsf.c` and EdgeTX) carries `radians * 10000`; the implementation
  uses that wire format so a stock receiver and ground station decode it.  The
  source ranges in §3.1 still fit after wrapping to ±180°.
- §3.1 calls the 0x1E frame 8 bytes.  Eight is the length-field value
  (type + payload + CRC); the frame on the wire is 10 bytes including address
  and length.  The builder requires the complete 10-byte buffer.
- §9 position frame type and field widths were TBD.  Resolved to the standard
  CRSF 0x02 GPS payload (15 bytes, 19-byte frame) with iNav's speed, course
  and altitude-offset encodings.
- The sink contract is a single callback with a short-write drop.  The
  production sink is `uartWriteCRSFReceiver()`; the scheduler is cooperative,
  so no concurrent writer exists on the port.
- No hardware capture was possible in this session; §8 still needs a receiver
  or `tools/crsf_host` capture from the FC_GY87 target.

## Next

Component complete for host and FC builds.  Hardware verification of the
attitude/position frames on the CRSF receiver link is pending.

Open questions:
- None beyond the §8 hardware capture.
