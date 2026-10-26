# B1 — Target Binding

Status: implemented; HIL verified
Layer: L0
Milestone: V0
Depends on: none

## 1. Purpose

Make `FC_GY87` exist as a build-time target: a Kconfig choice, a macro block,
a platform mapping, and CMake conditions. No runtime code.

## 2. Responsibilities

- Add `TARGET_FC_GY87` to the `TARGET_INSTANCE` choice.
- Define the target macro block: ports, pins, baud rates, PWM, ARM channel,
  throttle channel, failsafe delay.
- Map `CONFIG_TARGET_FC_GY87` to `TARGET_ESP32C6` in `platform_def.h`.
- Add the target to the ESP32-C6 platform condition and source list in
  `main/CMakeLists.txt`.
- Keep every existing target untouched.

## 3. Interface

This component exposes macros only.

```c
/* main/target_config.h */
#define TARGET_NAME             "FC_GY87"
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

FC_GY87 pin budget:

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

- All values are compile-time; runtime code only reads them.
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

- Build matrix: `FC_GY87` and the four existing targets all build.
- Static check: `platform_def.h` contains an explicit
  `CONFIG_TARGET_FC_GY87` branch.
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

Logical port mapping: 0 = UART0, 1 = UART1, 2 = LP UART.

| Target | port0 | port1 | port2 | provider | serialrx_uart |
|---|---|---|---|---|---|
| `ESP32C6_LP_MSP_IBUS2_PWM` | SERIAL_RX/IBUS 115200 | IBUS_ESC/IBUS 115200 | MSP 115200 | IBUS | 0 |
| `ESP32C6_LP_MSP_CRSF_IBUS_PWM` | SERIAL_RX/CRSF 420000 | IBUS_ESC/IBUS 115200 | MSP 115200 | CRSF | 0 |
| `ESP32C6_LP_MSP_CRSF2_PWM` | SERIAL_RX/CRSF 420000 | SERIAL_RX/CRSF 420000 | MSP 115200 | CRSF | 0 |
| `ESP32C6_LP_MSP_0_IBUS` | SERIAL_RX/IBUS 115200 | NONE 0 | MSP 115200 | IBUS | 0 |
| `FC_GY87` | SERIAL_RX/CRSF 420000 | GNSS 9600 | MSP 115200 | CRSF | 0 |

Derivation rules:

- port 0 function from `TARGET_MSP_PORT`, `TARGET_IBUS_SLAVE_PORT`,
  `TARGET_CRSF_ESC_PORT`, `TARGET_CRSF_PORT` or a non-master
  `TARGET_IBUS_PORT`;
- port 1 function from `TARGET_MSP_PORT`, `TARGET_CRSF_ESC_PORT` /
  `TARGET_CRSF_PORT`, `TARGET_IBUS_ESC_PORT` / `TARGET_IBUS_PORT`, otherwise
  GNSS when `TARGET_PORT1_ENABLE` is set;
- port 2 is MSP when `TARGET_LP_UART` is enabled and `TARGET_MSP_PORT` is
  negative, or when `TARGET_MSP_PORT` is 2;
- receiver provider from `TARGET_RC_SOURCE_IBUS` / `TARGET_RC_SOURCE_CRSF`,
  falling back to the port 0 provider for the IBUS-slave-only target;
- `serialrx_uart` is the first port whose function is SERIAL_RX.

`ESP32C6_LP_MSP_CRSF2_PWM` intentionally carries SERIAL_RX on both HP UARTs
(receiver and ESC). NONE may repeat; the only other allowed repeat is that
build-time `TARGET_CRSF_ESC_PORT` SERIAL_RX pair. Every other duplicate
function is rejected.

These defaults are persisted as C1 parameters and are not applied to
`uart_manager`/`rc_source` yet. That wiring is step 2.
