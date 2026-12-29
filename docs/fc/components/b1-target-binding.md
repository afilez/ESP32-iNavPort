# B1 — Target Binding

Status: implemented; current target binding summary (historical V0/PWM-slot
sections marked below)
Layer: L0
Milestone: V0
Depends on: none

## 1. Purpose

Record the build-time TARGET bindings selected by `TARGET_INSTANCE`:
`FC_C6_GY87` and `FC_C6_NOGYRO` on ESP32-C6, and `FC_S3_GY87` on ESP32-S3.
A TARGET defines pins, default port bindings, baud rates, arm/throttle
configuration and output candidates; no runtime code is added by the binding.

## 2. Responsibilities

- Add the target to the `TARGET_INSTANCE` choice and `platform_def.h` mapping.
- Define the target macro block: ports, pins, baud rates, PWM candidates, ARM
  channel and throttle channel.
- Add the target to the matching ESP-IDF platform condition/source list in
  `main/CMakeLists.txt`.
- Keep all three targets selectable: `FC_C6_GY87`, `FC_C6_NOGYRO`, `FC_S3_GY87`.

## 3. Interface

This component exposes macros only.

```c
/* main/targets/FC_C6_GY87.h; ARM/throttle/ESC macros are shared with the other
 * ESP32-C6 target in main/targets/esp32c6_common.h. */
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
#define TARGET_MAX_RC_COUNT     2   /* primary + back-up receiver instance */
#define TARGET_MANUAL_MIXER     1   /* FC: RC -> axes -> mixer; 0 = passthrough */

#define TARGET_I2C_PORT         0
#define TARGET_I2C_SDA          3
#define TARGET_I2C_SCL          2
#define TARGET_I2C_HZ           400000

#define TARGET_LP_UART          1
#define TARGET_LP_UART_BAUD     115200
#define TARGET_LP_UART_TX       5      /* capability: LP IO MUX TX pad */
#define TARGET_LP_UART_TX_ENABLE 1     /* duplex request: the LP driver claims GPIO5 */
#define TARGET_LP_UART_RX       4

#define ADC_CHANNEL_1_PIN          0   /* ADC input 1, ADC1_CH0 */
#define ADC_CHANNEL_1_UNIT         0
#define ADC_CHANNEL_1_ADC_CHANNEL  0
#define ADC_CHANNEL_2_PIN          1   /* ADC input 2, ADC1_CH1 */
#define ADC_CHANNEL_2_UNIT         0
#define ADC_CHANNEL_2_ADC_CHANNEL  1

#define TARGET_OUTPUT_SLOT_COUNT 9
#define TARGET_MOTOR_OUTPUT_COUNT 1
#define TARGET_OUTPUT_SLOTS { \
    { 20, OUTPUT_DOMAIN_MOTOR, 0, 0 }, \
    { 19, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 18, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    { 14, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  9, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  0, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  1, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  6, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
    {  7, OUTPUT_DOMAIN_SERVO, 0, 0 }, \
}

/* ch5 is ARM and is skipped, as on the existing targets */
#define TARGET_PWM_CHANNEL_MAP  { 1, 2, 3, 4, 6, 7, 8, 9, 10 }
```

The current `FC_C6_GY87.h` also enables the candidate S output model:
`TARGET_OUTPUT_MODEL_CANDIDATE_S 1`, `TARGET_OUTPUT_CANDIDATE_COUNT 12`,
`TARGET_OUTPUT_CANDIDATES` for S1..S12 (GPIO20,19,18,14,9,0,1,8,4,5,6,7) and
`TARGET_MOTOR_PWM_HZ 400`. `TARGET_OUTPUT_SLOTS` above is retained as the
legacy frozen table, not the active mapping. `FC_C6_NOGYRO` defines 14
candidates with a 12-active-channel cap; `FC_S3_GY87` defines 7 candidates.
The TARGET headers in `main/targets/` are authoritative for exact values.

C6 uses GPIO0/1 for ADC and GPIO6/7 for UART1 because GPIO7 is not ADC-capable. GPIO0/1/6/7 remain default PWM candidates and yield to active ADC/UART1 requests. Mapping-related changes take effect after reboot; runtime remapping is removed.

The pulse range (`TARGET_PWM_MIN_US` / `TARGET_PWM_MAX_US`), the arm threshold
and the ESC zero (`TARGET_ARM_CHANNEL`, `TARGET_ARM_THRESHOLD_US`,
`TARGET_THROTTLE_CHANNEL`, `TARGET_ESC_BIDIRECTIONAL`, `TARGET_THROTTLE_ZERO_US`)
come from `main/targets/esp32c6_common.h`. The PWM
frequency is not a target macro: the output layer resolves it at runtime from
`servo_pwm_rate` and the motor slot's standard PWM rate.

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
| `TARGET_PWM_MIN_US` | `uint16_t` | 1000 | 1000 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_PWM_MAX_US` | `uint16_t` | 2000 | 2000 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_ARM_THRESHOLD_US` | `uint16_t` | 1500 | 1500 | 1 us | fits `uint16_t`; a wider literal is a compile diagnostic |
| `TARGET_THROTTLE_ZERO_US` | `uint16_t` | 1000 | 1000 | 1 us | derived from `TARGET_ESC_BIDIRECTIONAL` (0 here, so 1000); always fits `uint16_t` |

### 3.2 Board pin constraints

The binding above is limited by the SuperMini 20-pin header. Source:
`docs/archive/crsf_pwm_target_design.md` §2.2 "Board pinout and pin budget".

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
| UART1 (GNSS) | 6 / 7 | TX / RX header |
| ADC battery monitor | 0 / 1 | ADC input 1/2, ADC1_CH0/CH1 |
| LP UART (MSP airspeed) | 5 (TX) / 4 (RX) | GPIO5 TX claimed by `TARGET_LP_UART_TX_ENABLE = 1`; GPIO4 RX |
| Candidate S1..S12 | 20 / 19 / 18 / 14 / 9 / 0 / 1 / 8 / 4 / 5 / 6 / 7 | S5=GPIO9 BOOT, S6/S7=ADC, S8=WS2812, S9..S12=logical UART3/2; 12 active PWM cap |
| I2C0 (GY-87) | 3 (SDA) / 2 (SCL) | header; statically excluded from S candidates |
| Reserved board functions | 15 / 13 | status LED (statically excluded), USB D+ |
| BOOT strapping | 9 | S5 after boot; strapping only applies at reset |
| Remaining free header pins | — | every 20-pin header GPIO is assigned |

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

- Build matrix: `FC_C6_GY87` builds.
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
| 1 | Final pin choice for I2C | resolved: SCL GPIO2 / SDA GPIO3, both on the header |

## 10. Runtime port configuration defaults (C5)

`main/config/port_config_defaults.h` derives the runtime serial-port defaults
from the existing binding macros. It adds no target values and does not change
any macro in this document.

Virtual port mapping (CLI / MSP / Configurator identifiers):

| Virtual port | Identifier | Resource | Runtime assignable |
|---|---:|---|---|
| 0 | 0 | target first UART (UART0 on C6) | yes (serialConfig row 1) |
| 1 | 1 | target second UART (UART1 on C6) | yes (serialConfig row 2) |
| 2 | 2 | target third UART (LP UART on C6; third HP UART on S3) | yes (serialConfig row 3); C6 factory default MSP 115200 |

USB VCP is identifier 20 and is not one of the three runtime UART ports.
`PORT_CONFIG_PORT_COUNT` is 3 and `PORT_CONFIG_RUNTIME_PORT_COUNT` is 3. Every
virtual port participates in the duplicate-function check; there is no
target-fixed port. The old `serial_port_N_*` parameters are read-only mirrors
of the live table (`serial_port_2_*` mirrors virtual port 2; deprecated
`serial_port_3_*` is an alias of it), and every write path rejects them.

ESP32-C6 exposes two HP UART controllers plus the LP UART
(`SOC_UART_HP_NUM == 2`). Virtual port 2 maps to the LP UART on C6 and to the
target's third HP UART on S3; there is no fourth runtime port.

| Target | virtual port 0 | virtual port 1 | virtual port 2 | provider | serialrx_uart |
|---|---|---|---|---|---|
| `FC_C6_GY87` | SERIAL_RX/CRSF 420000 | GNSS 9600 | MSP 115200 | CRSF | 0 |
| `FC_C6_NOGYRO` | SERIAL_RX/SBUS 100000 (simplex RX) | NONE | NONE | SBUS | 0 |
| `FC_S3_GY87` | SERIAL_RX/CRSF 420000 | GNSS 9600 | MSP 115200 | CRSF | 0 |

Derivation rules:

- virtual port 0 function from `TARGET_MSP_PORT`, `TARGET_IBUS_SLAVE_PORT`,
  `TARGET_CRSF_ESC_PORT`, `TARGET_CRSF_PORT` or a non-master `TARGET_IBUS_PORT`;
- virtual port 1 function as before, otherwise GNSS when `TARGET_PORT1_ENABLE`
  is set;
- virtual port 2 function is MSP when `TARGET_MSP_PORT == 2` or the C6 LP UART
  default applies (`TARGET_LP_UART` enabled and `TARGET_MSP_PORT` negative);
  otherwise the target port-2 default or NONE;
- receiver provider from `TARGET_RC_SOURCE_IBUS` / `TARGET_RC_SOURCE_CRSF`,
  falling back to the port 0 provider for the IBUS-slave-only target;
- `serialrx_uart` is the first virtual port whose function is SERIAL_RX.

`FC_C6_GY87` carries SERIAL_RX on virtual port 0, GNSS on virtual port 1, and
MSP on virtual port 2 (LP UART). NONE may repeat; every other duplicate
function is rejected on every virtual port.

Every port advertises line-inversion capability on ESP32-C6. The resolved view
carries per-port `rxInvert`/`txInvert` plus the frame format: SBUS selects
8E2 (the 100000 baud rate comes from the port binding), every other provider
keeps 8N1. `uart_manager` applies the view at
init time (HP ports through `uart_set_line_inverse()` and the LP UART through
its `conf0` register before the LP core starts).

## Runtime serial binding (r72)

The persisted shape is the iNav 8.0.0 `serialConfig_t`
(`src/main/io/serial.h:123-135`): per port a `functionMask` plus four baud
indices (msp, gps, telemetry, peripheral). `main/config/port_config.c` owns the
live table, validates the whole table atomically and writes the legacy
`serial_port_N_function` / `serial_port_N_baud` parameters as read-only mirrors.
Virtual port 2 (the C6 LP UART) is an ordinary runtime row with MSP/115200 as its factory default. Baud rates come only from iNav `baudRates[]`
(`src/main/io/serial.c:104-105`); CRSF/SBUS use the provider-fixed rates
420000/100000, IBUS 115200, JETIEXBUS 125000. `serial` CLI edits RAM only;
`save` persists. The serial block's historical v31 introduction is recorded in
`docs/fc/components/c2-storage.md`; the current storage version is 39 and only
the exact current blob is accepted.

## Runtime pin-resource reclaim (r69)

`main/config/port_config.c` carries a small per-target pin-resource table and
the PWM-pool computation. It is a project-shaped adapter of iNav's IO ownership
(`src/main/drivers/io.c`: `IOInit(io, resourceOwner_e, resourceType_e)` plus the
`TIM_USE_PWM`/`TIM_USE_SERVO` flags in `src/main/drivers/timer.h`), not an iNav
public type.

**Superseded by the candidate S output model (2026-12-27).** All current
TARGETs set `TARGET_OUTPUT_MODEL_CANDIDATE_S=1`; the active pool is resolved at
boot by `outputModelBootResolve()` from the TARGET candidate table plus the
active serial/ADC/LED/mixer claims and is frozen for the power cycle.
`TARGET_OUTPUT_SLOTS` is retained as the legacy frozen table; it is not the
active mapping on these TARGETs. The ownership table, reclaim priority and
9-slot counts below are historical design records from the pre-candidate
model, not current behavior. Current mapping authority is
`docs/fc/candidate-output-model-design.md`; `resource output`/MSP output
mapping report the boot-resolved plan.

Historical pin-resource-table model:

| Pin | Owner | Reclaimable as PWM |
|---|---|---|
| 20 / 19 / 18 / 14 / 9 | base PWM | always candidates while no higher-priority request claims them |
| 0 / 1 | ADC input 1 / 2 | ADC claims them only while `vbat_adc_channel`/`current_adc_channel` selects them; otherwise PWM |
| 6 / 7 | UART1 TX / RX | yes, while port 1 `functionMask` is 0 |
| 2 / 3 | I2C0 SCL / SDA | yes, while the I2C bus is not initialised |
| 5 | LP UART TX / PWM | GPIO5 is claimed when `TARGET_LP_UART_TX_ENABLE = 1`; otherwise a PWM candidate |
| 8 | WS2812 | yes, while `feature_led_strip` is off |
| 16 / 17 | UART0 TX / RX | yes, while port 0 `functionMask` is 0 |
| 4 | LP UART RX (MSP) | no, target-fixed |
| 15 | status LED | yes, while `feature_status_led` is off (r70) |
| 9 | BOOT strapping | no, but GPIO9 is already PWM1 after boot |
| 13 | USB D+ | no |

The pool is computed at boot and after a committed serial configuration
(`commit()` in `port_config.c` calls the output layer's recompute hook). The
output layer refuses the remap while armed. Reclaim priority is
UART (3) > ADC (4) > motor (5) > servo (6); the 9 candidate slots are fixed,
never compacted.

Counts on this target (host tests cover the pure table computation):

| Configuration | Accepted PWM slots |
|---|---|
| UART0+UART1+ADC default, I2C active (full-function budget) | 5 |
| ADC channels disabled | 7 |
| ADC disabled and UART1 unbound | 9 |
| ADC enabled and UART1 simplex | 6 |
| ADC disabled and UART1 simplex | 8 |

The exact count is always the number of `pwmSlotPins[]` entries that are not
`-1`; do not hard-code these values in firmware or tests. The C6 PWM peripheral
still caps the physical channels at 12 (6 LEDC + 6 MCPWM generators), well above
the 9 candidate slots. A beeper bound to a baseline PWM pin (for example
`beeper_pin 5`) removes that pin from the pool while `feature_beeper` is on; a
spare pin such as GPIO21 does not change the PWM pool. `beeper_pin` is 255
(unbound) on this board because no beeper is fitted.

`TARGET_PWM_CHANNEL_MAP` now has one entry per output slot (nine entries,
`{1,2,3,4,6,7,8,9,10}`), following the same "skip the ARM channel" rule. The
accepted count is the runtime plan result, not a fixed task-row progression.
Host tests cover the pure table computation; bus timing and the real
PWM/MCPWM pin waveforms remain HIL-pending.

## Runtime annunciation features (r70, project extension)

`feature_beeper`, `beeper_pin` and `feature_status_led` are **project
extensions**, not iNav settings. iNav 8.0.0 keeps both resources as TARGET
features: `featureConfig_e` (`src/main/fc/config.h:40-71`) has
`FEATURE_LED_STRIP` (bit 16) but no `FEATURE_BEEPER` or `FEATURE_STATUS_LED`,
and each target owns the pins with `BEEPER` / `BEEPER_PIN` plus
`TIM_USE_BEEPER` (for example `src/main/target/MATEKF405TE/target.h:32` and
`target.c:43`) and with `LED0` (`src/main/target/AIKONF4/target.h:26`). This
project promotes them to runtime configuration features so the pins can return
to the PWM pool.

`TARGET_STATUS_LED_GPIO` is 15 and no `TARGET_BEEPER_GPIO` is defined on the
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
- Mapping-affecting feature changes are applied at boot/reboot; `feature` CLI
  and MSP write the config view, armed writes are rejected, and mapping-related
  changes take effect after reboot. `rcOutputReconfigurePwm()` is now a
  false-returning compatibility stub (runtime remapping removed).
- `feature_status_led` is independent of `led_enable` / `feature_led_strip`;
  the LED strip block keeps its own path. Since H1 the runtime state indicator
  is the plain-GPIO status LED on GPIO15, not a WS2812 pixel (see
  `h6-ws2812-status-led.md`). On candidate TARGETs GPIO8/LED strip claims
  participate in the boot plan, not a live remap.

CLI/MSP expose the state through the parameter surface (`set feature_beeper`,
`set beeper_pin`, `set feature_status_led`), the `feature` command and
`MSP2_COMMON_SETTING`. Tests: `test_features` (defaults, armed rejection,
unbound beeper error, beeper pin ownership, GPIO15 reclaim), `test_storage`
(current storage version 39), `test_param*` (types/defaults/enums) and
`test_msp_fc` (PG 19 ownership/ranges). Host tests only; HIL pending.
