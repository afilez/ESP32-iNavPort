# Bench / FC_C6_GY87 geozone bring-up, 2026-11-17

Board: ESP32-C6FH4 (QFN32, rev v0.2), MAC `c8:da:29:ff:fe:0b:54:54`, `/dev/ttyACM0`
Firmware: `INAV/FC_C6_GY87 8.0.0 built Nov 17 2026` (source `d70f2f3` + the
uncommitted `fc_main.c` runtime-flag wiring described below)
Plan: `.sisyphus/plans/fc-control-config-geozone-remediation.md` §4 Bench

## Verified

| Item | Command | Observed |
|---|---|---|
| Chip and flash size | `esptool.py --port /dev/ttyACM0 flash_id` | `ESP32-C6FH4 (QFN32) (revision v0.2)`, `Embedded Flash 4MB`, `Detected flash size: 4MB` |
| Partition table on target | `idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_c6_gy87 partition-table` | `nvs,data,nvs,0x9000,64K` / `phy_init,data,phy,0x19000,4K` / `factory,app,factory,0x20000,3968K` |
| Erase + flash | `idf.py -p /dev/ttyACM0 erase-flash` then `flash` | `Chip erase completed successfully`; `Wrote 663392 bytes ... at 0x00020000`; `Hash of data verified` |
| Boot after erase (factory defaults) | serial capture | `TARGET: FC_C6_GY87` / `RESET: usb` / `FW: INAV/FC_C6_GY87 8.0.0` / `mixer: 1 motor slot(s), 11 entry(ies) not written` (empty mixer, as designed by C0) |
| Factory serial bindings | CLI `serial` | `serial 0 0x1 115200 0 0 0` / `serial 1 0x40` / `serial 2 0x2 0 9600` / `serial 3 0x1 115200` |
| Provisioning | `tools/provision_bench.sh --port /dev/ttyACM0` | 16 commands accepted; 9 readbacks matched (`smix 0..4 ... -1`, `servo 0/4`, `0x40`, `ROLL`) |
| Provisioning idempotent | second run after `save` reboot | all commands re-accepted, same readbacks |
| Config survives reboot | CLI read without any write | `smix 0 0 0 100 0 -1` … `servo 0 1000 2000 1500 100`, `feature` shows `PWM_OUTPUT_ENABLE`, `OSD`, `LED_STRIP` |
| `FEATURE_GEOZONE` toggle | CLI `feature +GEOZONE` then `feature` | `Enabled: GEOZONE VBAT TELEMETRY ...` |
| Geozone create/readback | CLI `geozone 0 1 1 0 30000 0 1 3` + 3 `geozone vertex` | `geozone 0 1 1 0 30000 0 1 3`; `# 123 vertices free (Used 3 of 126)` |
| Geozone store survives reboot | `save` → reboot → CLI read with no write | `geozone 0 1 1 0 30000 0 1 3`, 3 vertices intact, `GEOZONE` still enabled |
| MSP readback matches CLI | MSP2 `0x2210` (zone 0) | `00 01 01 00 00 00 00 30 75 00 00 00 01 03` = index 0, type 1 INCLUSIVE, shape 1 POLYGON, minAlt 0, maxAlt 30000, seaLevelRef 0, fenceAction 1 AVOID, vertexCount 3 |
| MSP vertex readback | MSP2 `0x2212` (zone 0, vertex 0..2) | `00 00 | 00 38 9c 1c | 80 77 8e 06` = zone 0, idx 0, lat 480000000, lon 110000000 (and idx 1/2 as written) |
| Geozone task schedule | CLI `tasks` | `geozone 5 69 0 198784 0.0%` — 5 Hz, no overruns, no CPU load; `sched_periodic stack free: 5864 B` |
| Sensors present | CLI `sensors` | MPU6050 `ok`, BMP085 `ok`, QMC5883L `ok`, `IMU samples: 11240`, `frozen: no` |

## Not verified (BLOCKED)

| Item | Reason |
|---|---|
| Geozone avoid / pos-hold / RTH execution and the OSD fence messages | Need an armed flight state with attitude and an active navigation mode; the bench is disarmed, has no receiver (`RX rate: n/a`) and no attitude truth. |
| Turn-assistant rate comparison, manual-vs-STAB yaw direction | Needs a receiver link and physical surface observation. |

The two position-dependent items that used to be listed here (arming block
`0x40`, zone entry/exit) are now verified through HIL; see the next section.

## HIL GNSS path and the geozone arming gate (verified)

Reference (project authority, `/home/felix/Downloads/inav`):

- `src/main/io/gps.c:541-553`: under `ARMING_FLAG(SIMULATOR_MODE_HITL)` the GPS
  task forces `GPS_RUNNING`/`SENSOR_GPS` and returns; the protocol timeout and
  every reset are skipped. `HITL_GPS_TIMEOUT` selects the timeout path instead.
- `src/main/io/gps.c:566-573`: without HIL, a solution older than the protocol
  timeout is cleared (`fixType = GPS_NO_FIX`).
- `src/main/fc/fc_msp.c:2783-2810`: `MSP_SET_RAW_GPS` writes the solution
  directly and leaves the timeout clock alone.

The project had the HIL source (`s_hilOwns`) and the state machine, but
`gnssSolutionTick()` ran `RUNNING -> LOST -> INITIALIZING -> gnssSolutionReset()`
unconditionally, so an injected solution was wiped. Fixed by porting the
`gps.c:541-553` branch (`main/nav/gnss_solution.c`), with the HIL flag bits moved
next to the other runtime flags (`main/fc/runtime_config.h`, official values from
`runtime_config.h:185-194`).

Test procedure (one serial session per phase):

1. Enable the feature: CLI `feature +GPS`, `save` (also keeps `GEOZONE` from the
   earlier provisioning round).
2. Drive HIL at 30 Hz with MSP_SIMULATOR (0x201F), format 2, flags
   `0x11` (`HITL_ENABLE | HITL_HAS_NEW_GPS_DATA`), 54-byte payload; the 24-byte
   GPS block is `fix u8 = 2` (project convention: 2 = 3D), `sats = 10`,
   `lat/lon i32`, `altCm = 5000`, speed 0.
3. Zone 0 from the earlier round: polygon, INCLUSIVE, AVOID, minAlt 0,
   maxAlt 30000 cm, vertices `(48.0000,11.0000)`, `(48.0001,11.0000)`,
   `(48.0000,11.0001)`.
4. Move the injected position in 60 interpolation steps (≈9 m each) so the
   position layer's 100 m per-sample glitch limit is not tripped
   (`main/nav/position.c:29`, `GLITCH_LIMIT_CM 10000`).
5. Read the arming word from MSP2_INAV_STATUS (0x2000), offset 9.

Result (production build, no debug logging):

```text
outside inclusive zone : arming=0x00040040 GEOZONE=1
after flying inside    : arming=0x00040000 GEOZONE=0
after flying back out  : arming=0x00040040 GEOZONE=1
```

`0x40000` is `ARMING_DISABLED_RC_LINK` (no receiver wired); `0x40` is
`ARMING_DISABLED_GEOZONE` and it follows the official inclusive-zone rule:
outside blocks, inside clears.

Two test-side corrections made during this round, not firmware defects:

- an inclusive zone farther than `GEOZONE_INCLUSE_IGNORE_DISTANCE` (2 km,
  official `navigation_geozone.c:62,1696-1712`) is disabled at init, so the
  first attempt at a zone 111 km away could never block;
- teleporting the position between samples is rejected by the glitch filter, so
  the position must be walked continuously.

### Earlier attempt for the GPS prerequisite (superseded)

`MSP_SET_RAW_GPS` (201) injections were used to create a synthetic fix.

- The handler is reached: a 13-byte payload is rejected (no reply), a 14-byte
  payload is accepted (empty `$M>` reply).
- One capture immediately after an injection read
  `MSP_RAW_GPS` (106) as `fix=2 sats=10`, proving the publish path writes the
  published solution.
- Every later capture (same command, same board, 6 s after the port-open reset)
  read the neutral frame `fix=0 sats=0`. The neutral frame is what
  `gnssSolutionTick()` writes while `s_communication` is false.

Mechanism **not proven**: `gnssSolutionTick()` cycles
`RUNNING -> LOST (1 s without a driver message) -> INITIALIZING (500 ms) ->
RUNNING`, and the `INITIALIZING -> RUNNING` transition calls
`gnssSolutionReset()`, which clears `s_communication` and the published
solution (`main/nav/gnss_solution.c:274-337`). A one-sample capture is
consistent with that reset but does not demonstrate it; no log capture was
taken. This is GNSS-pipeline behaviour, outside this plan.

A candidate change that stamped the protocol time inside `MSP_SET_RAW_GPS` was
written and then **reverted**: `publishSource()` already calls
`gnssSolutionSetProtocolTimeout()` on the non-timeout path, so the change was
redundant and the hypothesis that produced it was wrong. `main/protocol/msp/`
is unchanged.

## Defects found on the bench (fixes recorded)

1. `control/rate_dynamics.c`, `nav/geozone.c`, `nav/geozone_math.c` and
   `nav/geozone_config.c` were compiled into `libmain.a` but absent from the
   image: every reference site used a weak extern, and a weak reference does
   not pull an archive member. Fixed with `-Wl,-u` anchors
   (`47c77ca`, evidence `docs/fc/evidence/storage/p02-firmware-linkage.md`).
2. `fc_main.c` never called `geozoneSetRuntimeFlags()`; `s_flags` stayed zero,
   so `geozoneInit()` never ran and the feature was inert while the task kept
   ticking. Fixed by publishing armed / positionHealthy / launchActive /
   rthActive once per task tick. Verified statically (the setter had no
   caller) and by build; behavioural verification stays BLOCKED above.
3. `tools/provision_bench.sh` waited for a CLI prompt that never appears from a
   bare newline: the console boots in MSP mode and needs a `#` byte
   (`main/cli/console.c` `consoleEnterUart`). Fixed in the script and in
   `docs/fc/provisioning.md` §0; the fixed script is what produced the
   provisioning evidence above.

## Verdict

Storage, partition, provisioning, persistence, the geozone configuration
surface (CLI + MSP byte-level) and the geozone scheduler task are verified on
the board. Every position-dependent geozone behaviour, the `0x40` arming flag,
the OSD fence messages and the turn-assistant rate check remain BLOCKED on a
valid GNSS fix; that prerequisite belongs to the `gnss-8.0-alignment` plan.