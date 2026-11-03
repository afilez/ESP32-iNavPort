# B1 — Target Binding

Status: implemented; HIL verified
Layer: L0
Milestone: V0
Depends on: none

## 1. Purpose

Make `FC_C6_GY87` exist as a build-time target: a Kconfig choice, a macro block,
a platform mapping, and CMake conditions. No runtime code.

## 2. Responsibilities

- Add `TARGET_FC_C6_GY87` to the `TARGET_INSTANCE` choice.
- Define the target macro block: ports, pins, baud rates, PWM, ARM channel,
  throttle channel, failsafe delay.
- Map `CONFIG_TARGET_FC_C6_GY87` to `TARGET_ESP32C6` in `platform_def.h`.
- Add the target to the ESP32-C6 platform condition and source list in
  `main/CMakeLists.txt`.
- Keep every existing target untouched.

## 3. Interface

This component exposes macros only.

```c
/* main/target_config.h */
#define TARGET_NAME             "FC_C6_GY87"
#define TARGET_PORT0_BAUD       420000
#define TARGET_PORT0_TX         16
#define TARGET_PORT0_RX         17
#define TARGET_PORT0_RX_BUF     UART_BUF_CRSF_SIZE

#define TARGET_PORT1_ENABLE     1
#define TARGET_PORT1_BAUD       9600
#define TARGET_PORT1_TX         6
#define TARGET_PORT1_RX         7
#define TARGET_PORT1_RX_BUF     UART_BUF_GNSS_SIZE

#define TARGET_MSP_PORT         (-1)
#define TARGET_CRSF_PORT        0
#define TARGET_CRSF_ESC_PORT    (-1)
#define TARGET_CRSF_TELEMETRY   1
#define TARGET_IBUS_PORT        (-1)
#define TARGET_IBUS_MASTER      0
#define TARGET_RC_SOURCE_CRSF   1
#define TARGET_MANUAL_MIXER     1   /* FC: RC -> axes -> mixer; 0 = passthrough */
#define TARGET_RC_FAILSAFE_MS   100
#define TARGET_PWM_FAILSAFE_US  1500

#define TARGET_I2C_PORT         0
#define TARGET_I2C_SDA          20
#define TARGET_I2C_SCL          19
#define TARGET_I2C_HZ           400000

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       (-1)
#define TARGET_LP_UART_RX       4

#define TARGET_PWM_CHANNELS     5
#define TARGET_PWM_FREQ_HZ      50
#define TARGET_PWM_MIN_US       1000
#define TARGET_PWM_MAX_US       2000
#define TARGET_PWM_PINS         { 0, 1, 2, 3, 5 }

#define TARGET_ARM_CHANNEL      5
#define TARGET_ARM_THRESHOLD_US 1500
#define TARGET_THROTTLE_CHANNEL 3
#define TARGET_ESC_BIDIRECTIONAL 0
#define TARGET_THROTTLE_ZERO_US (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
#define TARGET_PWM_SAFE_US      TARGET_THROTTLE_ZERO_US
/* ch5 is ARM and is skipped, as on the existing targets */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6 }
```

### 3.1 Numeric ranges

Every row is a build-time constant, so Min and Max are the single value the
binding fixes; choosing another value is a different target, chosen at compile
time, not a runtime range.

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `TARGET_PORT0_BAUD` | `uint32_t` | 420000 | 420000 | 1 bit/s | no runtime arithmetic; a value outside the platform's supported set fails `_Static_assert` |
| `TARGET_PORT1_BAUD` | `uint32_t` | 9600 | 9600 | 1 bit/s | same, checked against the platform's supported set |
| `TARGET_LP_UART_BAUD` | `uint32_t` | 115200 | 115200 | 1 bit/s | same, checked against the platform's supported set |
| `TARGET_I2C_HZ` | `uint32_t` | 400000 | 400000 | 1 Hz | no runtime arithmetic; a clock the HAL cannot produce fails the build |
| `TARGET_PWM_FREQ_HZ` | `uint32_t` | 50 | 50 | 1 Hz | fits `uint32_t`; the binding fixes 50 Hz for every PWM channel |
| `TARGET_PWM_MIN_US` | `uint16_t` | 1000 | 1000 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_PWM_MAX_US` | `uint16_t` | 2000 | 2000 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_ARM_THRESHOLD_US` | `uint16_t` | 1500 | 1500 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_PWM_FAILSAFE_US` | `uint16_t` | 1500 | 1500 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_THROTTLE_ZERO_US` | `uint16_t` | 1000 | 1000 | 1 us | derived from `TARGET_ESC_BIDIRECTIONAL` (0 here, so 1000); always fits `uint16_t` |
| `TARGET_PWM_SAFE_US` | `uint16_t` | 1000 | 1000 | 1 us | alias of `TARGET_THROTTLE_ZERO_US`; no separate range |
| `TARGET_RC_FAILSAFE_MS` | `uint32_t` | 100 | 100 | 1 ms | fits `uint32_t`; no wrap at the documented value |

### 3.2 Board pin constraints

The binding above is limited by the SuperMini 20-pin header. Source:
`docs/crsf_pwm_target_design.md` §2.2 "Board pinout and pin budget".

| Side | Pins |
|---|---|
| Left | TX, RX, GPIO0..GPIO7 |
| Right | 5V, GND, 3.3V, GPIO20..GPIO18, GPIO15..GPIO14, GPIO9..GPIO8 |

GPIO21/22/23 exist only as pads: they are not on the 2.54 mm grid and have no
header pins, so nothing can be plugged into them. GPIO10/11/12 are not present
on this board at all. The original I2C choice of 21/22 was therefore unusable
and the binding now uses header pins.

FC_C6_GY87 pin budget:

| Function | Pins | Location |
|---|---|---|
| UART0 (CRSF receiver) | 16 / 17 | TX / RX header |
| UART1 (GNSS) | 6 / 7 | GPIO6 / GPIO7 |
| LP UART (MSP airspeed) | 4 | GPIO4, receive only |
| PWM 0..4 | 0 / 1 / 2 / 3 / 5 | header |
| I2C0 (GY-87) | 20 (SDA) / 19 (SCL) | header |
| Reserved board functions | 8 / 9 / 15 / 13 | WS2812, BOOT, LED, USB D+ |
| Remaining free header pins | 14 / 18 | available for PWM 5..6 or a future link |

## 4. Behaviour

- All TARGET values are compile-time; protocol assignment is runtime. The
  target supplies only pins, baud defaults, capabilities and the default
  function.
- `TARGET_PWM_CHANNEL_MAP` exists because `main/rc/rc_output.c` is compiled
  unconditionally and uses it for the MANUAL path.
- `TARGET_IBUS_MASTER 0` and `TARGET_IBUS_PORT (-1)` keep the IBUS master out
  of this target while leaving the code for other targets.

## 5. Error handling

A missing macro is a compile error, not a runtime fallback. The
`platform_def.h` mapping is mandatory; the file's fallback must not be the
only reason the target compiles.

### 5.1 Compile-time capability checks

The target block ends with checks that fail the build, not the boot:

- the baud rate of every enabled port is in the platform's supported set;
- no pin is assigned twice across UART, I2C and PWM;
- `TARGET_PWM_CHANNELS` is <= the HAL channel count and every pin is in the
  HAL table;
- I2C pins are not strapping pins (GPIO8, GPIO9, GPIO15);
- `TARGET_PWM_CHANNEL_MAP` skips `TARGET_ARM_CHANNEL`;
- `TARGET_MANUAL_MIXER` is 0 or 1.

Implementation is `_Static_assert` plus a small `#if` chain in
`target_config.h`, so the check travels with the macros.

## 6. Resource budget

No runtime cost. Flash impact is the macro block only.

## 7. Tests

- Build matrix: `FC_C6_GY87` and the four existing targets all build.
- Static check: `platform_def.h` contains an explicit
  `CONFIG_TARGET_FC_C6_GY87` branch.
- `idf.py menuconfig` lists the target.
- Capability check: a duplicated pin, an unsupported baud or a PWM map that
  includes the ARM channel fails the build with a named diagnostic.
- Reject: `TARGET_MANUAL_MIXER` set to 2 and `TARGET_PWM_CHANNELS` above
  `HAL_PWM_MAX_CHANNELS` each fail the build with a named diagnostic.

## 8. Acceptance evidence

`idf.py build` exit 0 for every target; menuconfig screenshot or log line;
grep showing the explicit mapping.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Final pin choice for I2C | GPIO20 (SDA) / GPIO19 (SCL), both on the header |

## 10. Runtime port configuration defaults (C5)

`main/config/port_config_defaults.h` derives the runtime serial-port defaults
from the existing binding macros. It adds no target values and does not change
any macro in this document.

Logical port mapping:

| Port | Resource | Runtime assignable |
|---|---|---|
| 0 | HP UART0 | yes (`serial_port_0_*`) |
| 1 | HP UART1 | yes (`serial_port_1_*`) |
| 2 | HP UART2 | no on C6; disabled by every current target |
| 3 | LP UART | no; fixed by the TARGET |

`PORT_CONFIG_PORT_COUNT` is 4 and `PORT_CONFIG_RUNTIME_PORT_COUNT` is 3. Port 3
has no C1 parameter, so it does not take part in the duplicate-function check
and `serial` writes to it are rejected as target-fixed.

ESP32-C6 exposes two HP UART controllers plus the LP UART
(`SOC_UART_HP_NUM == 2`). Every current target keeps logical port 2 disabled
(`TARGET_PORT2_ENABLE` 0, unassigned pins). A four-UART board attempt
enabled it at TX GPIO2 / RX GPIO3 and asserted in `lp_uart_ll_set_source_clk`
because numeric port 2 aliases the LP UART controller used by the port-3 MSP
path. It must not be described as a third HP UART.

| Target | port0 | port1 | port2 | port3 | provider | serialrx_uart |
|---|---|---|---|---|---|---|
| `BRG_C6_LP_MSP_IBUS2_PWM` | SERIAL_RX/IBUS 115200 | IBUS_ESC/IBUS 115200 | NONE 0 | MSP 115200 | IBUS | 0 |
| `BRG_C6_LP_MSP_CRSF_IBUS_PWM` | SERIAL_RX/CRSF 420000 | IBUS_ESC/IBUS 115200 | NONE 0 | MSP 115200 | CRSF | 0 |
| `BRG_C6_LP_MSP_CRSF2_PWM` | SERIAL_RX/CRSF 420000 | SERIAL_RX/CRSF 420000 | NONE 0 | MSP 115200 | CRSF | 0 |
| `BRG_C6_LP_MSP_0_IBUS` | SERIAL_RX/IBUS 115200 | NONE 0 | NONE 0 | MSP 115200 | IBUS | 0 |
| `FC_C6_GY87` | SERIAL_RX/CRSF 420000 | GNSS 9600 | NONE 0 | MSP 115200 | CRSF | 0 |

Derivation rules:

- otherwise port 0 function from `TARGET_MSP_PORT`, `TARGET_IBUS_SLAVE_PORT`,
  `TARGET_CRSF_ESC_PORT`, `TARGET_CRSF_PORT` or a non-master
  `TARGET_IBUS_PORT`;
- port 1 function as before, otherwise GNSS when `TARGET_PORT1_ENABLE` is set;
- port 2 is disabled on every current C6 target; the slot remains in the
  model for hardware with a third HP UART, and defaults to NONE here;
- port 3 is MSP when `TARGET_LP_UART` is enabled and `TARGET_MSP_PORT` is
  negative; otherwise NONE. There is no generic LP protocol binding;
- receiver provider from `TARGET_RC_SOURCE_IBUS` / `TARGET_RC_SOURCE_CRSF`,
  falling back to the port 0 provider for the IBUS-slave-only target;
- `serialrx_uart` is the first port whose function is SERIAL_RX.

`BRG_C6_LP_MSP_CRSF2_PWM` intentionally carries SERIAL_RX on both HP UARTs
(receiver and ESC). NONE may repeat; the only other allowed repeat is that
build-time `TARGET_CRSF_ESC_PORT` SERIAL_RX pair. Every other duplicate
function is rejected; port 3 is excluded because it is target-fixed.

Every port advertises line-inversion capability on ESP32-C6. The resolved view
carries per-port `rxInvert`/`txInvert` plus the frame format: SBUS selects
8E2 (the 100000 baud rate comes from the port binding), every other provider
keeps 8N1. `uart_manager` applies the view at
init time (HP ports through `uart_set_line_inverse()` and the LP UART through
its `conf0` register before the LP core starts).

## Runtime serial binding (r72)

The persisted shape is the iNav 6.0 `serialConfig_t`
(`src/main/io/serial.h:123-135`): per port a `functionMask` plus four baud
indices (msp, gps, telemetry, peripheral). `main/config/port_config.c` owns the
live table, validates the whole table atomically and writes the legacy
`serial_port_N_function` / `serial_port_N_baud` parameters as read-only mirrors.
Port 3 stays TARGET-fixed as MSP and is never writable. Baud rates come only
from iNav `baudRates[]` (`src/main/io/serial.c:104-105`); CRSF/SBUS use the
provider-fixed rates 420000/100000, IBUS 115200. `serial` CLI edits RAM only;
`save` persists. Storage v13 appends the 32-byte serial block after the LED
block (`docs/fc/components/c2-storage.md`).

## Runtime pin-resource reclaim (r69)

`main/config/port_config.c` carries a small per-target pin-resource table and
the PWM-pool computation. It is a project-shaped adapter of iNav's IO ownership
(`src/main/drivers/io.c`: `IOInit(io, resourceOwner_e, resourceType_e)` plus the
`TIM_USE_PWM`/`TIM_USE_SERVO` flags in `src/main/drivers/timer.h`), not an iNav
public type.

| Pin | Owner | Reclaimable as PWM |
|---|---|---|
| 5 / 9 / 14 / 18 / 19 / 20 | PWM | baseline |
| 8 | WS2812 | yes, while `feature_led_strip` is off |
| 6 / 7 | I2C0 SDA / SCL | yes, while the I2C bus is not initialised |
| 0 / 1 | UART1 TX / RX | yes, while port 1 `functionMask` is 0 |

| 16 / 17 | UART0 TX / RX | yes, while port 0 `functionMask` is 0 |
| 4 | LP UART RX (MSP) | no, target-fixed |
| 15 | status LED | yes, while `feature_status_led` is off (r70) |
| 9 | BOOT strapping | no, but GPIO9 is already PWM1 after boot |
| 13 | USB D+ | no |

The pool is computed at boot and after a committed serial configuration
(`commit()` in `port_config.c` calls the output layer's recompute hook). The
output layer refuses the remap while armed. Reclaim priority after the
baseline is WS2812, I2C, UART1, UART2, UART0; the C6 PWM peripheral drives at
most 12 outputs (6 LEDC + 6 MCPWM generators), so the lowest-priority pins stay
unassigned when every resource is free.

Counts on this target (host tests cover the pure table computation):

| Configuration | Pool |
|---|---|
| UART0 bound, UART1/UART2 unbound, I2C idle, strip on, status LED on (default) | 12 |
| previous + status LED off | 13 candidates, capped to 12 (GPIO15 is the last reclaimable entry and stays unassigned at the cap) |
| all UARTs bound, I2C initialised, strip on, status LED on | 6 |
| previous + status LED off | 7 (GPIO15 included) |
| previous + strip off | 8 |
| previous + I2C idle | 10 |

| previous + UART1 unbound | 14 candidates, capped to 12 |
| every resource free, strip off, status LED off | 16 candidates, capped to 12 |

The achievable count is still bounded by the C6 PWM peripheral: 12 outputs
(6 LEDC + 6 MCPWM generators). Adding GPIO15 to the reclaimable set raises the
candidate count in configurations below that cap; it does not raise the
achievable maximum. A beeper bound to a baseline PWM pin (for example
`beeper_pin 5`) removes that pin from the pool while `feature_beeper` is on; a
spare pin such as GPIO21 does not change the PWM pool. `beeper_pin` is 255
(unbound) on this board because no beeper is fitted.

`TARGET_PWM_CHANNEL_MAP` in the four-UART block carries twelve entries so the
passthrough path can drive the reclaimed pool; the tail continues the
"skip the ARM channel" rule. The 6/7/8/9/10/12 list in the task row is not
reproducible from this table: the real progression is 6, 7, 9, 11 and the
12-output default (8 and 10 need a half-port resource, which this model does
not have). No pin was invented to force those numbers. Host tests only; bus
timing and the real PWM/MCPWM pin waveforms remain HIL-pending.

## Runtime annunciation features (r70, project extension)

`feature_beeper`, `beeper_pin` and `feature_status_led` are **project
extensions**, not iNav settings. iNav 6.0 keeps both resources as TARGET
features: `featureConfig_e` (`src/main/fc/config.h:40-71`) has
`FEATURE_LED_STRIP` (bit 16) but no `FEATURE_BEEPER` or `FEATURE_STATUS_LED`,
and each target owns the pins with `BEEPER` / `BEEPER_PIN` plus
`TIM_USE_BEEPER` (for example `src/main/target/MATEKF405TE/target.h:32` and
`target.c:43`) and with `LED0` (`src/main/target/AIKONF4/target.h:26`). This
project promotes them to runtime configuration features so the pins can return
to the PWM pool.

`TARGET_STATUS_LED_GPIO` is 15 and `TARGET_BEEPER_GPIO` is -1 on the
GY-87 bench board. The indicator LED is the discrete GPIO15 LED, not the WS2812
pixel-0 path (see `h6-ws2812-status-led.md`). The escape hatch is deliberately
absent: there is no beeper pin on this board, so instead of inventing one the
parameter defaults to 255 and enabling the feature without a pin is a reported
error.

Ownership rules:

- `feature_status_led` on owns GPIO15; off returns it to the pool below the
  12-output cap.
- `feature_beeper` off (or `beeper_pin` 255) claims nothing. On with a pin
  claims that pin; the pin must not be owned by an active UART/I2C/WS2812/
  status LED resource.
- Both changes are applied at boot and at save (`storageSave*` calls the
  feature owner), never live while armed. `featureConfigService()` restores the
  parameters to the applied state while armed so a `set` cannot take effect;
  a disarmed `save` recomputes the pool through `rcOutputReconfigurePwm()`.
- `feature_status_led` is independent of `led_enable` / `feature_led_strip`;
  the LED strip block keeps its own path. Since H1 the runtime state indicator
  is the plain-GPIO status LED on GPIO15, not a WS2812 pixel (see
  `h6-ws2812-status-led.md`).

CLI/MSP expose the state through the existing parameter surface
(`set feature_beeper`, `set beeper_pin`, `set feature_status_led`, and
`MSP2_COMMON_SETTING`); there is no `feature` CLI command. Tests:
`test_features` (defaults, armed rejection, unbound beeper error, beeper pin
ownership, GPIO15 reclaim), `test_storage` (v15 block), `test_param*` (types/defaults/enums) and
`test_msp_fc` (PG 19 ownership/ranges). Host tests only; HIL pending.
