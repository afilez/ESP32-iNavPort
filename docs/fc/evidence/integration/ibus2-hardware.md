# IBUS2 receiver/ESC target, bench record

Board: ESP32-C6 rev v0.2, console on USB Serial/JTAG
Target: `ESP32C6_LP_MSP_IBUS2_PWM`
Image: `build_ibus2/sensor_converter.bin`, 0x37880 bytes
Date: 2026-10-23

This is the first hardware run of `ESP32C6_LP_MSP_IBUS2_PWM`. It exercises the
UART0 receiver-slave link end to end. It does not exercise the LP UART airspeed
input, the UART1 ESC master, or any waveform or timing limit.

## Build and flash

```bash
. $IDF_PATH/export.sh
idf.py -B build_ibus2 -D SDKCONFIG=sdkconfig.ibus2 build
idf.py -B build_ibus2 -p /dev/ttyACM0 flash
```

`sdkconfig.ibus2` selects the target (`CONFIG_TARGET_ESP32C6_LP_MSP_IBUS2_PWM=y`,
all other target choices unset), so the build needs no `menuconfig` step.
`/dev/ttyACM0` is the USB Serial/JTAG port; it is the console, not a business
port.

Image size from the build: `sensor_converter.bin` = 0x37880 bytes.

## Boot banner

```text
TARGET: ESP32C6_LP_MSP_IBUS2_PWM
```

The banner is `printf("TARGET: %s\n", TARGET_NAME)` in `main/main.c`, so it
confirms that the flashed image is the IBUS2 target rather than the fallback.

## Bench wiring

| Link | Bound as | Bench state |
|---|---|---|
| UART0, GPIO16 TX (open drain) / GPIO17 RX, 115200 | IBUS receiver slave | IA10B receiver connected, bidirectional half-duplex |
| UART1, GPIO6 TX / GPIO7 RX (open drain), 115200 | IBUS ESC master | no ESC connected |
| LP UART, RX GPIO4 | MSP airspeed input | not confirmed in this run |
| PWM0..PWM8, GPIO0/1/2/3/5/14/18/19/20 | 9 actuator outputs, 50 Hz | servo on output channel 1 |

## Observed behaviour

1. The image flashed and booted; the banner reported the IBUS2 target name.
2. With the IA10B receiver on UART0, the receiver displays airspeed. The device
   therefore answers the receiver on the SENSOR side; the slave TX (GPIO16, open
   drain) and the receive path both work against a real master.
3. A servo on output channel 1 responds to aileron input. The chain from the
   receiver's servo frames on GPIO17, through IBUS channel decode, to a PWM
   output runs on a target that binds no I2C bus: `TARGET_I2C_PORT`/`SDA`/`SCL`
   exist only in the `FC_GY87` branch of `main/target_config.h`, so no IMU,
   barometer or magnetometer can contribute to this path.
4. No ESC was connected on UART1, so the master side was idle.

## Interpretation limits

- "Output channel 1" was not disambiguated as IBUS channel 1 (PWM0, GPIO0) or
  as the second PWM line; `TARGET_PWM_CHANNEL_MAP` maps IBUS channels
  1,2,3,4,6,7,8,9,10 to PWM0..PWM8. No waveform was captured, so the record
  claims the channel path, not a specific pin.
- The airspeed field on the receiver is populated, which proves the slave
  answers the airspeed address. It does not prove a live airspeed value: the
  LP UART MSP sensor is one of the links not confirmed in this run, so the
  source of the displayed number is not established here.
- The servo response is a functional observation, not a timing measurement.
  PWM frequency, pulse width limits and failsafe delay were not measured.

## PASS / FAIL

### Verified

| # | Check | Result | Observation |
|---|---|---|---|
| 1 | Image builds for `ESP32C6_LP_MSP_IBUS2_PWM` | PASS | `build_ibus2/sensor_converter.bin`, 0x37880 bytes |
| 2 | Flash and boot on the C6 | PASS | banner `TARGET: ESP32C6_LP_MSP_IBUS2_PWM` |
| 3 | UART0 receiver-slave link, SENSOR direction (device answers the receiver) | PASS | the IA10B displays airspeed |
| 4 | UART0 receiver-slave link, SERVO direction (device receives servo frames) | PASS | aileron input reaches the channel path |
| 5 | IBUS channel -> PWM output, no sensor input bound | PASS | servo on output channel 1 follows aileron |
| 6 | RC -> PWM path runs with no sensor input available | PASS | the IBUS2 branch binds no I2C bus; items 3-5 above |

### Not verified

| # | Check | Result | Why it is open |
|---|---|---|---|
| 7 | LP UART MSP airspeed input, live value | NOT VERIFIED | sensor link not confirmed in this run; the displayed airspeed has no established source |
| 8 | UART1 IBUS ESC master and ESC telemetry | NOT VERIFIED | no ESC connected; address scan, type request and measurement poll never ran against a real chain |
| 9 | SENSOR-side discovery (`0x8X`) / type (`0x9X`) frames at frame level | NOT VERIFIED | only observed indirectly through the receiver's airspeed display; no logic-analyser capture was taken |
| 10 | PWM 50 Hz and pulse timing on this target (default 1000-2000 us range) | NOT VERIFIED | no oscilloscope capture of `ESP32C6_LP_MSP_IBUS2_PWM` was taken |
| 11 | Channel 5 ARM gating and failsafe timing | NOT VERIFIED | not exercised; needs channel 5 above `TARGET_ARM_THRESHOLD_US` and the RC link pulled |
| 12 | Decode of channels other than the one used, and the 16-channel frame path | NOT VERIFIED | only the channel 1 servo was driven |
| 13 | Diode-OR waveform on GPIO17 | NOT VERIFIED | link works functionally; no capture of the OR node |

Rows 1-6 are functional observations, not captures: no log, trace or plot
accompanies them. Rows 7-13 are open, not failed: nothing was measured and found
out of spec.

## What this record proves / does not prove

Proves: `ESP32C6_LP_MSP_IBUS2_PWM` builds, flashes and boots; the UART0
receiver-slave link answers the IA10B on the SENSOR side (the receiver displays
airspeed); the SERVO side receives aileron frames; the IBUS channel -> PWM path
runs on a target that binds no I2C bus, with a servo on output channel 1
following aileron.

Does not prove: a live LP UART airspeed value, the UART1 ESC master or
telemetry, frame-level discovery/type traffic, PWM frequency or pulse timing,
ARM gating or failsafe timing, channels other than the one used, or the
diode-OR waveform. Rows 1-6 are functional observations, not captures.

## Open

- UART1 ESC chain, rows 8 and 9.
- LP UART airspeed sensor, row 7.
- Scope work, rows 10, 11 and 13.
