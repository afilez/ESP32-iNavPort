# Bench-pending evidence (2026-11-02)

The 2026-11-02 bench session (ESP32-C6FH4 on `/dev/ttyACM1`,
`FW: INAV/FC_GY87 8.0.0 built Nov  2 2026`) could not measure the items below.
Each is listed with the hardware reason; none of them has a (b) record, and
none is claimed.

| Item | Why it was not measured |
|---|---|
| C1/C2 | requires an oscilloscope on GPIO0; not available in this session |
| E4(b) | "all five outputs move with smix" needs a scope or servos observed by a human |
| H1(b) patterns | the five LED patterns need visual observation |
| H2/H3(b) | LED strip visuals need a human looking at the strip; the host round-trip test is green |
| I3(b) | `calib mag` cannot run: `i2cscan` shows no magnetometer (no `0x1E`/`0x0D`), the board has none |
| I4(b) | 90° mag rotation needs a magnetometer, same reason |
| I5(b) | no GNSS receiver is connected; only the boot-time notice and the host `fake_uart` capture exist |
| G1(b) | "Configurator shows 16 channels" needs the GUI; the wire length (32) is measured |
