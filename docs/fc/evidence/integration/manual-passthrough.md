# Manual passthrough on a live receiver (2026-10-26)

Board: ESP32-C6 rev v0.2, `/dev/ttyACM0` (USB Serial/JTAG)
Firmware: `bd06a50` (`base rev 38`), built 2026-10-26
Receiver: FlySky iBUS on UART0 (GPIO16/17), 115200
Parameters: `defaults` applied, then `serialrx_provider=1` and
`serial_port_0_baud=115200`, hard reset before sampling

## Raw capture

```
mode
output_mode MANUAL
nav_valid 0
attitude_valid 1
armed 0
rearm_required 0
active_boxes none

MSP_RC    ch0..4 = 1507 1521 1000 1448 1000
MSP_SERVO PWM0..4 = 1507 1521 1000 1449 1500
MSP_STATUS modeFlags = 0x0
```

## Channel to output correspondence

| RC channel | Value | Output | Value | Delta | Mixer source |
|---|---|---|---|---|---|
| ch0 | 1507 | PWM0 | 1507 | 0 | `mix_0_src = ROLL` |
| ch1 | 1521 | PWM1 | 1521 | 0 | `mix_1_src = PITCH` |
| ch2 | 1000 | PWM2 | 1000 | 0 | `mix_2_src = THROTTLE` |
| ch3 | 1448 | PWM3 | 1449 | 1 us | `mix_3_src = YAW` |
| ch4 (ARM switch) | 1000 | PWM4 | 1500 | — | `mix_4_src = NONE` |

`PWM4` is the unused channel and holds its neutral, so the ARM channel is
not copied to an output. The 1 us delta on PWM3 is integer rounding in
`mixerPulse()`.

## What this proves

- `output_mode MANUAL` with `active_boxes none` on default parameters:
  the board boots in passthrough, not in an attitude mode.
- Each RC stick value appears on exactly one output. There is no PID
  contribution: a 507 us aileron offset and a 21 us elevator offset are
  reproduced verbatim, which an attitude loop could not do.
- The compile-time channel map no longer influences the FC output path:
  the mapping is entirely `mix_<n>_src`.
- Unarmed with a low throttle stick leaves PWM2 at 1000 us, consistent
  with the throttle-zero path finding the `MIXER_SRC_THROTTLE` channel.

## What this does not prove

- ARM edge behaviour: the ARM switch was at 1000 us (disarmed) for the
  whole capture. Toggling ARM and moving the throttle with ARM on has
  not been observed on the bench yet, so `V4-4b` stays open.
- Direction reversal under a stick reversal: values were captured with
  the sticks near centre; both directions of travel were not swept.
- Servo mechanics: the pulses were read from `MSP_SERVO`, not measured
  with an oscilloscope on the pins.

## Comparison with the previous firmware state

Before `r40`, with the same receiver:

```
MSP_RC    ch0..4 = 1506 1522 1000 1451 1000
MSP_SERVO PWM0..4 = 1875 1125 1000 1750 1528
MSP_STATUS modeFlags = 0x2   (BOXANGLE active)
```

The outputs were driven by the attitude loop because the default mode
table bound ANGLE to a centred aux channel. `PWM0` and `PWM1` were
mirrored because both defaulted to the roll axis.
