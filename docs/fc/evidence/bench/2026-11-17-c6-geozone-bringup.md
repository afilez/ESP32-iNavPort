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
| Geozone enters/exits a zone, avoid/pos-hold/RTH action, OSD fence messages | Requires a healthy position estimate. `gpssats` reports one satellite, `quality: 3 (Signal detected but unusable)`; `sensors`/`GPS` reports no fix, so `navigationPositionEstimateIsHealthy()` is false and `geozoneInit()` has no origin. |
| Arming blocked by geozone (`0x40`) | Same prerequisite. Observed arming flags with HIL injection attempts stayed `0x00040000` (`RC_LINK`, no receiver wired). |
| Turn-assistant rate comparison, manual-vs-STAB yaw direction | Needs a receiver link (no receiver attached: `RX rate: n/a`) and physical surface observation. |

### What was tried for the GPS prerequisite (and what it proved)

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