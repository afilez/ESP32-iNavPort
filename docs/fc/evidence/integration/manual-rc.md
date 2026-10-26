# Manual RC path verification (sensor-free)

Target: `FC_GY87` (ESP32-C6)
Bench kit: `bench/crsf_inject/crsf_inject.py` + `tools/crsf_host/`
Date: 2026-10-23

Goal: prove the path **CRSF receiver input -> manual mixer -> PWM** without an
airspeed sensor, IMU or GNSS, by injecting CRSF `0x16` channel frames from a
USB-UART adapter and reading `MSP_RC`, `MSP_SERVO` and `MSP_STATUS` over the
console.

This runbook is the only source of expected values. Do not record a PASS
without the matching command output.

## 1. What is verified and what is not

| Layer | Observable | Tool |
|---|---|---|
| CRSF framing / channel mapping | injected frame bytes, FC's `MSP_RC` in us | `--self-test`, `MSP_RC` |
| Manual mixer | `MSP_SERVO` pulse shadow (PWM0..4) | `MSP_SERVO` |
| ARM / rearm state machine | `MSP_STATUS` bit 0 | `MSP_STATUS` |
| Failsafe (100 ms RC staleness) | `MSP_SERVO` after the injector stops | `MSP_SERVO` |
| Physical PWM waveform | not measured here | oscilloscope |

`MSP_SERVO` returns `pwmOutputGetPulses()`, the last pulse commanded by
software. It proves the mixer and the output-layer decision, not the actual
GPIO waveform. A scope capture is still required for a waveform claim.

## 2. Wiring

The FC must be powered normally; the adapter only carries the CRSF link.

| CH340 adapter | ESP32-C6 | Notes |
|---|---|---|
| TXD | GPIO17 (UART0 RX) | CRSF frames into the FC |
| RXD | GPIO16 (UART0 TX) | optional; telemetry only |
| GND | GND | common ground, mandatory |
| VCC | not connected | do not power the FC from the adapter |

- UART0 is 420000 baud, 8N1. The adapter must be a **3.3 V logic** type (set
  the module's 3.3 V jumper); the ESP32-C6 pins are not 5 V tolerant.
- Disconnect the real receiver before injecting. Two drivers on one UART will
  corrupt frames.
- Console/MSP is the separate USB Serial/JTAG port `/dev/ttyACM0`. It does not
  share pins with GPIO16/17.
- Terminal commands in this document use `/dev/ttyUSB0` for the CH340 and
  `/dev/ttyACM0` for the console. Check `ls /dev/serial/by-id/` on the bench.

MSP is MSPv1 on the console: `$M<` size cmd payload crc (XOR of size, cmd and
payload). The console ignores the nominal 115200 baud.

## 3. Firmware prerequisite

The board must run a build with `CONFIG_TARGET_FC_GY87`, which binds:

| Resource | Binding |
|---|---|
| UART0 | receiver CRSF, 420000, TX GPIO16 / RX GPIO17 |
| PWM0..4 | GPIO0, 1, 2, 3, 5, 50 Hz, 1000..2000 us |
| Console | USB Serial/JTAG, MSP + CLI |

Build and flash (not part of this kit; run only when the bench state allows
replacing the current firmware):

```bash
. $IDF_PATH/export.sh
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 build
idf.py -B build_fc -D SDKCONFIG=sdkconfig.fc_gy87 -p /dev/ttyACM0 flash
```

Confirm the target on the console boot log: it must print
`TARGET: FC_GY87`.

## 4. Channel map and CRSF encoding

| CRSF channel | Function | FC constant |
|---|---|---|
| 1 | roll / aileron | mixer source ROLL |
| 2 | pitch / elevator | mixer source PITCH |
| 3 | throttle | `TARGET_THROTTLE_CHANNEL` |
| 4 | yaw / rudder | mixer source YAW |
| 5 | ARM switch | `TARGET_ARM_CHANNEL`, threshold 1500 us |
| 6 | aux (link-validity only) | checked by the output layer, no PWM in mixer mode |
| 7 | mode switch | `<1300` MANUAL, `1300..1699` STAB, `>=1700` NAV |
| 8..16 | unused | reported by `MSP_RC`, no PWM |

CRSF raw 172..1811 maps to 1000..2000 us:
`us = 1000 + floor(((raw - 172) * 1000 + 819) / 1639)` (the `+ 819` is the
firmware's rounding term). The injector uses the inverse and the self-test
pins both directions.

| us | raw | us | raw |
|---|---|---|---|
| 1000 | 172 | 1700 | 1319 |
| 1300 | 664 | 1800 | 1483 |
| 1500 | 992 | 2000 | 1811 |

Frame: `0xC8 | length | 0x16 | 22 payload bytes | CRC8/DVB-S2`, length 24,
16 channels x 11 bit LSB-first. Link statistics are `0x14`, payload
`rssi, lq, snr, antenna, mode, power, dl_rssi, dl_lq, dl_snr`.

## 5. Built-in profiles

`python3 bench/crsf_inject/crsf_inject.py --list-profiles`

| Profile | Channels set (us) |
|---|---|
| `neutral` | sticks 1500, throttle 1000, ARM 1000, mode 1000 |
| `aileron-pos` | ch1 2000 |
| `aileron-neg` | ch1 1000 |
| `throttle-low` | ch3 1000 |
| `throttle-high` | ch3 2000 |
| `mode-manual` | ch7 1000 |
| `mode-stab` | ch7 1500 |
| `mode-nav` | ch7 1800 |
| `armed` | ch5 2000 |
| `disarmed` | ch5 1000 |

`--set CHANNEL=US` overrides any channel after the profile, e.g.
`--set 5=2000 --set 3=1800`.

## 6. Commands

All commands run from the project root.

```bash
# 1. no hardware: framing, CRC, channel mapping, MSP framing
python3 bench/crsf_inject/crsf_inject.py --self-test
python3 tools/crsf_host/main.py --self-test

# 2. baseline: observe the FC with no valid RC link (servo failsafe)
python3 bench/crsf_inject/crsf_inject.py \
  --msp-port /dev/ttyACM0 --no-send --duration 3

# 3. link up + neutral, 50 Hz injection, MSP snapshot at 10 Hz
python3 bench/crsf_inject/crsf_inject.py \
  --port /dev/ttyUSB0 --msp-port /dev/ttyACM0

# 4. scripted sweep: 2 s per profile, CSV evidence
python3 bench/crsf_inject/crsf_inject.py \
  --port /dev/ttyUSB0 --msp-port /dev/ttyACM0 --csv \
  --sequence neutral,aileron-pos,aileron-neg,throttle-high,armed,neutral \
  --step-seconds 2 | tee manual-rc-run.csv

# 5. single profile with an explicit throttle, optional link statistics
python3 bench/crsf_inject/crsf_inject.py \
  --port /dev/ttyUSB0 --msp-port /dev/ttyACM0 \
  --profile armed --set 3=1800 --link-stats --duration 5

# 6. failsafe: Ctrl-C stops the frame stream, MSP observation continues
python3 bench/crsf_inject/crsf_inject.py \
  --port /dev/ttyUSB0 --msp-port /dev/ttyACM0 --hold-after-ms 1500
```

`tools/crsf_host/main.py` shares the same profile builder
(`tools/crsf_host/rc_profiles.py`) and also accepts `--profile`, `--set` and
`--list-profiles`; it additionally decodes `0x0A` airspeed telemetry.

On Ctrl-C the injector prints

```
[   12.345] stopped sending (Ctrl-C); failsafe expected within 100 ms,
            observing MSP for 1500 ms
```

and then stops writing to the adapter; it does not resume on its own. A
second Ctrl-C exits immediately. `--duration N` produces the same stop path.

## 7. Arming: no MSP override, no stick gesture

There is no MSP write command in this build (`MSP_SET_RAW_RC` is not
implemented). Injection is the only way to move RC channels, and the FC
derives ARM from channel 5 only.

**The implemented arming gesture is the channel-5 switch, not a stick
gesture.** A stick gesture (e.g. yaw-left + pitch-down) is *not* implemented
in this firmware. Do not expect one.

Sequence:

1. Channel 5 <= 1500 us: disarmed. Throttle PWM2 is forced to 1000 us.
2. Channel 5 > 1500 us: armed (bit 0 of `MSP_STATUS` flags). PWM2 follows the
   mixer.
3. Any failsafe (RC staleness > 100 ms) forces disarm and sets the rearm
   latch.
4. After failsafe, channel 5 must be seen **<= 1500 us first**; only then does
   a value > 1500 us arm again. Setting it high immediately after failsafe
   does not arm.

Mode is separate: channel 7 selects MANUAL/STAB/NAV. STAB and NAV need a
valid attitude/nav source. On a sensor-free bench, `mode-stab` sets the ANGLE
flag but the output layer fails safe (invalid setpoint); `mode-nav` falls back
to MANUAL without a valid nav source. Leave channel 7 at 1000 for manual-path
measurements.

## 8. Expected values

`MSP_RC` reports 16 channels in us (0 when the RC frame is stale).

In mixer mode (`TARGET_MANUAL_MIXER=1`, the FC target) the PWM outputs do not
follow `TARGET_PWM_CHANNEL_MAP`; they follow the mixer table:

| MSP_SERVO | PWM | Mixer source |
|---|---|---|
| servo1 | PWM0 GPIO0 | roll (CRSF ch1) |
| servo2 | PWM1 GPIO1 | roll inverted (CRSF ch1) |
| servo3 | PWM2 GPIO2 | throttle (CRSF ch3) |
| servo4 | PWM3 GPIO3 | pitch (CRSF ch2) |
| servo5 | PWM4 GPIO5 | yaw (CRSF ch4) |

CRSF ch6 still has to be a valid pulse (800..2200 us) or the output layer
declares the link invalid; it has no PWM output in this mode.

| Test | Injector setting | MSP_RC ch1..7 | MSP_SERVO PWM0..4 | MSP_STATUS |
|---|---|---|---|---|
| A | `--no-send` (no link) | 0,0,0,0,0,0,0 | 1500,1500,1000,1500,1500 | ARM=0, MANUAL |
| B | `neutral` | 1500,1500,1000,1500,1000,1500,1000 | 1500,1500,1000,1500,1500 | ARM=0, MANUAL |
| C | `aileron-pos` | 2000,1500,1000,1500,1000,1500,1000 | 2000,1000,1000,1500,1500 | ARM=0 |
| D | `aileron-neg` | 1000,1500,1000,1500,1000,1500,1000 | 1000,2000,1000,1500,1500 | ARM=0 |
| E | `throttle-high` (disarmed) | 1500,1500,2000,1500,1000,1500,1000 | 1500,1500,1000,1500,1500 | ARM=0 |
| F | `armed` | 1500,1500,1000,1500,2000,1500,1000 | 1500,1500,1000,1500,1500 | ARM=1 |
| G | `armed --set 3=2000` | 1500,1500,2000,1500,2000,1500,1000 | 1500,1500,2000,1500,1500 | ARM=1 |
| H | `mode-stab` (no IMU) | 1500,1500,1000,1500,1000,1500,1500 | 1500,1500,1000,1500,1500 | ARM=0, STAB |
| I | `mode-nav` (no nav) | 1500,1500,1000,1500,1000,1500,1800 | 1500,1500,1000,1500,1500 | ARM=0, MANUAL |
| J | Ctrl-C from B | all 0 after 100 ms | 1500,1500,1000,1500,1500 | ARM=0 |
| K | `neutral --set 4=2000` | 1500,1500,1000,2000,1000,1500,1000 | 1500,1500,1000,1500,2000 | ARM=0 |

Channels 8..16 are 1500 in every row (0 in row A/J). The `MSP_RC` RSSI byte
stays 0 until a `0x14` frame is received; with `--link-stats` it reports the
injected link-quality value (100).

Mixer defaults that produce the table (`main/config/param_defaults.c`,
channel map `{1,2,3,4,6}`):

| Output | Source | Rate | Neutral | Formula |
|---|---|---|---|---|
| PWM0 | roll | +500 us | 1500 | 1500 + 500 x roll |
| PWM1 | roll | -500 us | 1500 | 1500 - 500 x roll |
| PWM2 | throttle | +1000 us | 1000 | 1000 + 1000 x throttle |
| PWM3 | pitch | +500 us | 1500 | 1500 + 500 x pitch |
| PWM4 | yaw | +500 us | 1500 | 1500 + 500 x yaw |

Stick axes are `(us - 1500) / 500` clamped to [-1, +1]; throttle is
`(us - 1000) / 1000` clamped to [0, 1] and forced to 0 while disarmed.

## 9. Failsafe timing

- Firmware threshold: `TARGET_RC_FAILSAFE_MS` = 100 ms without a valid frame.
- Snapshot cadence: 100 ms (default), each snapshot is three MSP round trips.
- PASS if the first snapshot after the stop line shows
  `SERVO=1500,1500,1000,1500,1500` and `ARM=0`, and that snapshot is no later
  than ~250 ms after the stop line. A failsafe that only appears after more
  than two snapshots fails the timing check.
- On recovery the FC stays disarmed until channel 5 goes low then high.

## 10. PASS/FAIL table

Fill the Result column from the actual output; leave it empty when the test
was not run. Never mark a row PASS without the command output.

| # | Check | Setup | Expected | Result |
|---|---|---|---|---|
| 1 | Frame bytes and CRC | `crsf_inject.py --self-test` | `ok (27 checks)`, exit 0 | |
| 2 | Host self-test unchanged | `tools/crsf_host/main.py --self-test` | `ok`, exit 0 | |
| 3 | No-link baseline | row A | `MSP_RC` all 0, servo failsafe | |
| 4 | CRSF link up | run 3 | `MSP_RC` row B, `crc` counter 0 in injector stats | |
| 5 | Aileron +100% | row C | PWM0 2000, PWM1 1000 | |
| 6 | Aileron -100% | row D | PWM0 1000, PWM1 2000 | |
| 7 | Throttle gated while disarmed | row E | `MSP_RC` ch3 2000, PWM2 1000 | |
| 8 | ARM via channel 5 | row F | `MSP_STATUS` bit 0 set | |
| 9 | Throttle follows when armed | row G | PWM2 2000 | |
| 10 | Mode switch observable | row H | ANGLE flag set; outputs failsafe without IMU | |
| 11 | NAV falls back | row I | mode MANUAL | |
| 12 | Failsafe on stream stop | Ctrl-C, hold 1500 ms | servo failsafe within ~250 ms, ARM=0 | |
| 13 | No auto re-arm | after 12, `--set 5=2000` | stays disarmed until 5=1000 then 5=2000 | |
| 14 | Link statistics frames | `--link-stats` | injector stats `link_stats > 0`, no CRC errors | |
| 15 | Yaw axis reaches PWM4 | row K | PWM4 2000 | |

## 11. Hardware attempt log (2026-10-23)

Ports present:

```
/dev/ttyACM0  usb-Espressif_USB_JTAG_serial_debug_unit_...  (console)
/dev/ttyUSB0  usb-1a86_USB_Serial-if00-port0                (CH340 adapter)
```

Observed on the console boot log:

```
TARGET: ESP32C6_LP_MSP_IBUS2_PWM
```

That target binds UART0 as an iBUS receiver slave at 115200 (not CRSF
420000), and its console has no `MSP_RC`/`MSP_SERVO` handler. The console also
did not answer MSP requests during the attempt; writes timed out.

Command run and result:

```bash
python3 bench/crsf_inject/crsf_inject.py \
  --no-send --msp-port /dev/ttyACM0 \
  --msp-interval-ms 100 --msp-timeout-ms 150 --duration 2
# [    1.568] MSP did not answer; stopping the observer (frame injection continues)
# stats: rc_frames=0 link_stats=0 msp_snapshots=0 stop=duration 2 s
```

No CRSF frames were injected into the board and no `MSP_RC`/`MSP_SERVO`
values were claimed. **Hardware run: not possible in this firmware state.**
Only the self-test and the host-loopback (pty) checks were executed.

To complete the hardware verification:

1. Flash the `FC_GY87` build (§3) and confirm `TARGET: FC_GY87` on boot.
2. Wire the CH340 to GPIO17/GND per §2, with the receiver disconnected and
   the adapter set to 3.3 V logic.
3. Run §6 command 1 (self-test), then command 6.2 (no-link baseline) and
   confirm row A.
4. Run §6 command 3 and confirm row B; then run the sweep in §6 command 4.
5. Repeat §6 command 6 and confirm rows J, 12 and 13.
6. Fill the PASS/FAIL table and attach the CSV.

## 12. Known limits

- `MSP_SERVO` is a software pulse shadow, not a scope measurement.
- The console is shared with the CLI; a CLI session can hold MSP replies.
- `MSP_RC` returns zeros, not the last values, once the link is stale.
- STAB/NAV are only observable as flags on a sensor-free bench; their control
  paths need the IMU/GNSS.
- The CH340 at 420 k can produce occasional CRC errors on long wires. The FC
  drops bad frames; the injector counts its own transmissions, not FC
  reception, so a CRC error at the FC is only visible as a missing update.
