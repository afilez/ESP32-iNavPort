# ESP32-S3 / P0.1 flash and 240 MHz boot

Date: 2026-11-19
Target: `FC_S3_GY87`
Board: ESP32-S3 QFN56 revision v0.2, 4 MiB flash, 2 MiB PSRAM
MAC: `1c:29:04:c8:45:68`
Host port: `/dev/ttyACM0` (native USB-Serial/JTAG)

## Build

Application `-O2` (`CONFIG_COMPILER_OPTIMIZATION_PERF=y`), bootloader `-Os`.
`tools/target.sh build FC_S3_GY87` exited 0.

```
sensor_converter.bin binary size 0x9bf30 bytes (638768 B)
```

CPU frequency configuration in `sdkconfig.fc_s3_gy87`:

```
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=240
CONFIG_ESP32S3_DEFAULT_CPU_FREQ_240=y
CONFIG_ESP32S3_DEFAULT_CPU_FREQ_MHZ=240
```

The tracked overlay `sdkconfig.defaults.fc_s3_gy87` now requests 240 MHz as
well.

## Flash

```
idf.py -B build-targets/FC_S3_GY87 -p /dev/ttyACM0 flash
```

`Wrote 638768 bytes ... Hash of data verified.` The board reset and entered the
application.

## Boot

```
I (164) cpu_start: cpu freq: 240000000 Hz
TARGET: FC_S3_GY87
RESET: usb (11)
FW: INAV/FC_S3_GY87 8.0.0 built Nov 19 2026
BOOT: count=187 last-on=60s min-stack=0B
```

CLI is reachable. `status`:

```
INAV/FC_S3_GY87 8.0.0 2026-01-01 / 00:00:00 (test)
System Uptime: 4 seconds
System load: 64%, cycle time: 4000, PID rate: n/a, RX rate: n/a, System rate: n/a
Arming disabled flags: 0x00040000
  NO RC LINK
```

`tasks`:

```
Task                 Rate  Runs      Overruns  Int(us)  CPU%(1s)
imu                   250      1574         0      4686  34.9%
sensor-slow            50       314         0     20682  4.9%
nav                   100       629         0     10466  6.9%
control               100       518         0     10000  12.7%
serial                100       605         0     10261  1.4%
servo-trim             10        65         0    101082  0.0%
battery                50       314         0     20380  0.8%
telemetry             100       598         0     11736  0.4%
rx-ibus              1000      3129         0      1788  2.5%
housekeeping           10        65         0    100602  0.4%
control late ticks: 143
```

The S3 scheduler now uses single-core accounting: both shards contribute their
measured run time to one busy total, and the 1 s window reports the total as a
0..100 percentage. The per-task column is the same busy time divided by the
window. `System load 64%` and the task percentages therefore describe one
virtual core's occupancy, not two independent core loads. `Int(us)` is the
start-to-start interval, not execution time. MSP `STATUS_EX` and
`MSP2_INAV_STATUS` divide this aggregate by two for the Configurator; the CLI
figures above remain the raw aggregate.

Verified on the flashed image: CLI `System load: 64%`, `MSP_STATUS_EX` load
field **31**, and `MSP2_INAV_STATUS` load field **31**.

## Pin mapping verification

After the 2026-11-19 rebinding, the CLI `resource output` read:

```
OUT: 9=MOTOR 10=SERVO 11=SERVO 12=SERVO 13=SERVO 8=SERVO 7=SERVO
```

Selected `resource` rows:

```
A01: SERIAL2 UART TX    A02: SERIAL2 UART RX
A03: I2C1 SCL           A04: I2C1 SDA
A05: SERIAL3 UART TX    A06: SERIAL3 UART RX
A07: SERVO7 OUT         A08: SERVO6 OUT
A09: MOTOR1 OUT         A10: SERVO2 OUT
A11: SERVO3 OUT         A12: SERVO4 OUT
A13: SERVO5 OUT
A43: SERIAL1 UART TX    A44: SERIAL1 UART RX
```

This matches `docs/fc/s3-platform-float-kernel-plan.md` §3.3.2: UART0 on
GPIO43/44, UART1 on GPIO1/2, I2C on GPIO3/4, third HP UART on GPIO5/6, and PWM on
GPIO9/10/11/12/13/8/7. The right-side header supplies GPIO8..13; the back-side
solder pads remain reserved.

The same capture shows `control` at 10 ms intervals (`Int(us) = 10000`) after
the S3 deadline fix. The residual `control late ticks: 143` is not zero and is
still under observation; it is separate from the pin mapping and load
accounting.

### S3 control 50 Hz root cause

The core-1 shard woke every 10 ms, but `schedulerStart()` had seeded `nextUs`
with a phase offset relative to the shard's first wake. `runShardTasks()`
advanced that old deadline by whole periods, preserving the offset. When a wake
landed a few hundred microseconds before the deadline, the realtime check
skipped it; the next wake ran the task, and the deadline retained the same
phase, so `control` settled at every second wake (20 ms). The trace showed
`start=552215 next=542547`, then `start=562215` with no selection, then
`start=572215` selecting control.

Fix: after a run, set `nextUs = startUs + periodUs` (then skip over any still
due periods), and treat `nowUs == nextUs` as due. `control` now runs at 100 Hz;
residual late ticks remain.

## Not verified

- No RC receiver: `NO RC LINK` is expected.
- No NVS read/write, peripheral loopback, PWM, UART or I2C bench test.
- No HIL or flight test.
- The fresh-checkout S3 target-selection issue recorded in `p01-build.md` still
  applies; this record used the existing `sdkconfig.fc_s3_gy87`.
