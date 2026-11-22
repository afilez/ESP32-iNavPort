# Evidence index — control-config remediation

Last updated: 2026-11-19

The layout and rules are in `README.md`. This file lists only the records that
close (or explicitly block) items of this plan.

| Record | Closes | Verdict |
|---|---|---|
| `partition/p01-c6-4mb.md` | Task 0.1 (C6) | partition table and 4 MiB flash verified on the board |
| `partition/p02-s3-4mb.md` | Task 0.1 (S3) | partition table verified by build at the time of that record; S3 was later flashed (see `ESP32S3/bringup/p02-flash-240.md`) |
| `ESP32S3/bringup/p02-flash-240.md` | S3 flash/runtime smoke test | board MAC `1c:29:04:c8:45:68`; image 605728 B, `-O2`; flash hash verified; boot at 240 MHz; CLI `status`/`tasks` read; `resource output` = GPIO9/10/11/12/13/8/7; single-core S3 load accounting: CLI `System load 64%`, MSP status load **31**; deadline anchoring restored `control` to 10 ms intervals, residual `control late ticks: 143`; no RC link, no HIL/bench/flight |
| `port/2026-11-18-rangefinder.md` | rangefinder subsystem | iNav sensors/drivers/io rangefinder ported verbatim (MSP + FAKE drivers); 104/104 host tests; C6/S3 builds |
| `port/2026-11-18-scheduler.md` | scheduler priorities and control-slot cost | historical `-Og` pre-nav-rate capture (10 Hz nav): priorities + `imu`/`sensor-slow` split applied; two-window capture: system load 48%, control 14.7% / 14.8%, 0 control overruns, `servo-trim` 0.2% and 0 overruns, 1 cumulative `rx-ibus` overrun, no `Fade service` log; historical 17.5% before the autotrim move; superseded by the O2 record `port/2026-11-18-o2.md`; rate increase still deferred |
| `port/2026-11-18-nav-rate.md` | post-nav-rate load capture | historical `-Og` 100 Hz-nav image `0xa4ee0` (675552 B); `status` system load 61%, cycle time 4689; three 1 s windows: `imu` 24.0–24.2%, `nav` 12.4–12.6% (9.23–10.72 ms), `control` 15.3–15.5% (9.15–10.93 ms), `rx-ibus` 3.0–3.2% with 1 cumulative overrun; 0 `nav`/0 `control` overruns; `sched_periodic` stack free 4788 B; **control > 15% target NOT met on this `-Og` image**; superseded by the O2 record `port/2026-11-18-o2.md`; nav-rate behaviour not HIL/flight-verified |
| `port/2026-11-18-o2.md` | O2 default load capture (current image) | C6 image 651200 B, S3 605728 B; application `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`), bootloader `-Os`; `status` system load 56%, cycle time ~4186; three 1 s windows: `imu` 23.8–24.0%, `nav` 9.4–9.5%, `control` 12.6–12.9%, `rx-ibus` 4.8–5.1% with 2 cumulative overruns; 0 `nav`/0 `control` overruns; `sched_periodic` stack free 4648–6004 B; `control late ticks` 0; **control < 15% target met**; OSD `formatWindSpeed` guard added, host 103/103; not HIL/flight-verified |
| `port/2026-11-18-arming-ibus.md` | arming reasons, HIL arm block, IBUS service load | arming-disable mask owned by rc_output, throttle flag (1<<19) + parameter-backed min_check/max_check/rx_min_usec/rx_max_usec split, RX pumped every control cycle, IBUS gated on port functions; 103/103 host tests; sizes not re-measured on the O2 image: C6 651200 B, S3 605728 B (current figures in `port/2026-11-18-o2.md`) |
| `port/2026-11-17-inav-port.md` | port-fidelity findings F1-F6 | control/nav/failsafe/arming/autoland ported to the iNav 8.0.0 law; host 103/103; C6 670768 B (chip 13) and S3 636512 B (chip 9) builds |
| `G8/G8-configurator.md` | G8 | page acceptance NOT RUN (no Configurator session); byte-level CLI/MSP readback attached; CFG-006/CFG-010 remain open |
| `G2/` .. `G5/` | G2–G5 | host/SIL records from the implementation round |

## Open items with a named owner

| Item | Owner plan |
|---|---|
| Configurator Advanced Tuning / Mission Control page acceptance (CFG-006, CFG-010) | this plan, Task G8 |
