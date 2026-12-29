# Pin Resource Architecture — Capability, Request, Allocation

Status: Stage A+B contract plus Stage C/D implementation notes and historical
Stage E fixed-slot PWM output. **Current output allocation is the candidate S
model** (`docs/fc/candidate-output-model-design.md`, 2026-12-27); the fixed-slot
statements below describe the earlier model unless explicitly referring to the
legacy `TARGET_OUTPUT_SLOTS` fallback. Defines the resource model and the split between pin
capability and the default request; Stage C implements the priority allocator,
Stage D wires it into the UART and PWM consumers, and Stage E removes the
compacted PWM pin pool in favour of fixed output slots. Applies to the ESP32-C6
and ESP32-S3 targets. The STM32F401/F411 platform sources are retained but are
not a build target or design constraint; they may be removed if the project
becomes ESP32-only. For now this design reserves no STM32 compatibility
mechanism. `pin_plan`, fixed PWM slots and the LEDC/MCPWM model are
ESP32-specific. If STM32 support is revived, it requires a separate
`timerHardware`/AF/timer allocator; do not extend this model to STM32.

## 1. Why this document exists

Pin allocation is a consequence of functional requirements, not a property of
a pin. The same pad can be a UART TX, a PWM output, an SPI clock or an
I2C line depending on what the build and the runtime configuration ask for.
Earlier code encoded the answer ("GPIO5 is PWM4", "the LP UART has no TX pad")
directly in a capability macro, which made the hardware fact and the current
default indistinguishable.

This document freezes four layers and the invariants that keep them separate.
Stage C implements the priority allocator and Stage D wires the UART and PWM
consumers to it; target macros remain capability declarations and fallbacks,
not ownership.

## 2. Layers

```
board pin capability      what the SoC/board can physically route
        |
functional requests       what the firmware/configuration wants
        |
priority allocation       who wins when requests overlap
        |
consumers                 UART, I2C, SPI, ADC, PWM, LED drivers
```

### 2.1 Board pin capability

Capability answers only: *does this pad exist, and can the peripheral be
routed to it?* It never answers *who owns it now*.

- `TARGET_PORTn_TX` / `TARGET_PORTn_RX`: the HP UART pad numbers for logical
  port `n` when the target enables that port.
- `TARGET_LP_UART_TX` / `TARGET_LP_UART_RX`: the LP IO MUX pad numbers.
- `TARGET_I2C_SDA` / `TARGET_I2C_SCL`, `TARGET_STATUS_LED_GPIO`,
  `TARGET_LED_STRIP_GPIO`: pad numbers for those functions.
- `TARGET_OUTPUT_SLOTS`: **not** a capability list. It is the target's
  default PWM request (see 2.2).

A capability value of `-1` means "no such pad exists or the peripheral cannot
be routed there on this board". It does not mean "the pin is used by something
else", "this target is receive-only" or "a request is impossible".

### 2.2 Functional requests

A request is a desire to use a function. It is separate from the pad and can
be enabled or disabled without changing the board.

- Runtime serial function mask: `serialConfig.portConfigs[n].functionMask`
  (`main/config/port_config.c`), derived from iNav `serialConfig_t`.
- Feature parameters: `feature_status_led`, `feature_led_strip`,
  `feature_beeper`, and an I2C device being configured/present.
- Build-time defaults: `TARGET_LP_UART_TX_ENABLE`,
  `TARGET_OUTPUT_SLOTS`, `TARGET_PORTn_ENABLE`.
- A duplex LP UART link is a request for both the RX pad and the TX pad. It is
  expressed by `TARGET_LP_UART_TX_ENABLE=1`, not by redefining
  `TARGET_LP_UART_TX`.

### 2.2.1 Active output demand is the request source

`TARGET_OUTPUT_SLOTS` is a candidate/default request table. It is **not** a
request for every candidate to become an active servo or motor output.

The pin plan must derive the PWM request set from the active mixer:

- motor requests = effective motor mixer rules;
- servo requests = highest configured servo `targetChannel + 1`;
- only those active slots are claimed;
- every unused candidate slot remains `FREE` and does not participate in an
  ADC/UART conflict.

If an active PWM output loses its pin to a higher-priority request, the fixed
slot stays unavailable and is not compacted or replaced by an extra candidate.
If the accepted motor/servo slots are fewer than the active mixer requires,
set `ARMING_DISABLED_PWM_OUTPUT_ERROR` and refuse arming. The `resource`
command must render the pin plan and active output set, not the compile-time
candidate table.

### 2.3 Priority allocation

When two requests want the same pad, the allocator decides the owner. The
priority order, highest first:

| Rank | Function | Rule |
|---|---|---|
| 1 | SPI | bus pins win; a device on the bus makes the request real |
| 2 | I2C | only when a device is configured or present |
| 3 | UART | any UART function that is actually requested |
| 4 | ADC | analog channel request |
| 5 | Motor mixer | motor outputs are safety-critical |
| 6 | Servo mixer | servo outputs |
| — | Status LED | exclusive/rarely-reusable reservation; not part of the PWM pool |
| — | LED strip | a timer-channel request, allocated like other timer outputs |

Notes:

- SPI is listed for completeness; this project has no SPI driver.  The ADC
  driver and `PIN_OWNER_ADC` requests now exist for the C6 battery monitor, and
  an I2C request is only real when a bus is initialised.
- The status LED is an exclusive reservation. It may be reclaimed only by an
  explicit rare policy, never by normal output-slot allocation.
- The LED strip is a timer-channel request (WS2812 needs a timer/RMT-style
  channel); it is not a plain GPIO claim.
- UART outranks motor/servo because a missing serial link loses the control or
  telemetry path entirely, while a motor/servo slot that loses its pin simply
  remains unavailable.  PWM output is a **fixed candidate slot table**, not a
  dynamic pool: slots are never shifted or compacted, and a rejected pin leaves
  that slot at `-1` while later slots keep their original index and pin.

On ESP32-C6, a **slot is a fixed PWM channel slot, not a pin-to-timer
binding**.  LEDC channels `0..5` select one of four timers through
`timer_sel`; MCPWM channels `6..11` map to an operator and its timer.  The
GPIO is only the output route through the GPIO matrix and does not choose a
timer.  A pin may be moved without changing the timer group, and a channel
may remain unusable even when its pin is free when the channel's LEDC timer
group or MCPWM operator cannot express the requested base frequency.  Timer
groups are derived from the fixed channel slot and requested frequency by
`halPwmInit()`.  For contrast, on STM32 a pin's alternate function selects
`TIMx_CHy`; that model is out of scope for this ESP32-only contract. Do not
carry either model to the other platform.

### 2.4 Consumers

Consumers ask the allocator for a function; they do not read board macros to
decide ownership. `main/uart/uart_manager.c` is plan-first and uses target pin
macros only as a fallback when no valid plan exists. `main/pwm/output_slot.c`
still supplies the default request, which the plan consumes. A `SERIAL_RX`
port requests TX optionally for CRSF/IBUS telemetry or slave replies; SBUS is
RX-only.

### 2.5 Platform scope

This contract is ESP32-only: ESP32-C6 and ESP32-S3. The STM32F401/F411 sources
under `stm32f401/` are retained but are not a build target and are not a design
constraint. No STM32 compatibility mechanism is reserved for now: no
`timerHardware` table, no AF/timer-channel allocator, no STM32 `hal_pwm`
backend, and `pin_plan` does not claim to be platform-neutral.

If STM32 support is revived, it must be designed separately with its own
`timerHardware`/AF/timer-channel allocator; the fixed PWM slot model and the
LEDC/MCPWM channel grouping must not be reused as if they were universal.

## 3. iNav mapping

iNav expresses the same four layers with a compile-time mask, a tag type and a
runtime owner record.

> The STM32 examples below are iNav reference material, not a project
> compatibility commitment. This project currently has no STM32 target
> selector and reserves no STM32 portability layer.

### 3.1 `TARGET_IO_PORTx` masks — capability

`TARGET_IO_PORTA..K` are bitmasks of pins that the board actually exposes.
`io_def_generated.h` turns them into `DEFIO_PORT_x_USED_MASK` and
`DEFIO_PORT_x_USED_COUNT`; a pin not present in the mask cannot be tagged.
See `tools/reference/inav/src/main/drivers/io_def_generated.h:9-40`.

### 3.2 `IO_TAG` — compile-time availability

```c
// preprocessor is used to convert pinid to requested C data value
// compile-time error is generated if requested pin is not available (not set in TARGET_IO_PORTx)
#define IO_TAG(pinid) DEFIO_TAG(pinid)
```

`tools/reference/inav/src/main/drivers/io.h:24-30`. `IO_TAG` is a
capability assertion: if the pad is absent, the build fails. It does not claim
the pin.

### 3.3 `IOInit` / `IORelease` — ownership

```c
void IOInit(IO_t io, resourceOwner_e owner, resourceType_e resource, uint8_t index)
{
    if (!io) { return; }
    ioRec_t *ioRec = IO_Rec(io);
    ioRec->owner = owner;
    ioRec->resource = resource;
    ioRec->index = index;
}

void IORelease(IO_t io)
{
    if (!io) { return; }
    ioRec_t *ioRec = IO_Rec(io);
    ioRec->owner = OWNER_FREE;
}
```

`tools/reference/inav/src/main/drivers/io.c:260-278`. `IOInit` is the
allocation act; `IORelease` returns the pin to the free pool. The tag alone
does not allocate.

### 3.4 UART device record — tag vs allocation

`serial_uart_stm32f7xx.c` stores `ioTag_t rx` and `ioTag_t tx` in the device
record and fills them from `IO_TAG(UART1_RX_PIN)` / `IO_TAG(UART1_TX_PIN)`:

`tools/reference/inav/src/main/drivers/serial_uart_stm32f7xx.c:38-55`.

The tag says the pad exists and is routable; opening the UART is what claims
it. This project mirrors that split with `TARGET_LP_UART_TX` (tag/capability)
and `TARGET_LP_UART_TX_ENABLE` (default request), with actual ownership still
tracked by the resource/PWM layer.

## 4. Invariants

1. `TARGET_LP_UART_TX` is **capability only**.
   - It is the LP IO MUX TX pad number when the pad exists and is
     configurable.
   - It is `-1` only when there is no pad or it cannot be configured.
2. `TARGET_LP_UART_TX` must never mean:
   - "allocated to PWM",
   - "this target is RX-only by default",
   - "a TX request is impossible".
3. `TARGET_LP_UART_TX_ENABLE` is the default TX request (0/1). `0` leaves the
   pad free for its default PWM candidate slot; `1` asks the LP UART driver to
   claim it.
4. Actual ownership is decided by allocation, and must be reported by the
   `resource` command only when the request is enabled.
5. A capability conflict is reported when a request cannot be satisfied
   because the board has no such pad (for example `TARGET_LP_UART_TX == -1`
   while a duplex LP link is requested).

## 5. LP UART worked example (ESP32-C6)

The C6 LP UART has fixed LP IO MUX pads: RX=GPIO4, TX=GPIO5 (RTS=GPIO2,
CTS=GPIO3). See `docs/hardware_design.md` "Pin facts (chip level)" and
`esp32c6/hal_lp_uart.c`.

Case A — airspeed sensor, receive-only default:

```
TARGET_LP_UART_TX        5    /* capability: the TX pad exists */
TARGET_LP_UART_TX_ENABLE 0    /* default request: do not claim it */
TARGET_OUTPUT_SLOTS      ... 5 ... /* GPIO5 stays a default PWM request */
```

`hal_lp_uart.c` computes `tx_io_num = -1`, so the LP UART configures only RX.
`resource 5` reports the PWM owner (or FREE), never `SERIAL3 UART TX`.

Case B — duplex request on the same board:

```
TARGET_LP_UART_TX        5    /* unchanged capability */
TARGET_LP_UART_TX_ENABLE 1    /* new functional request */
```

The allocator must mark the GPIO5 PWM slot unavailable because UART outranks
the servo mixer; later slots keep their pins. `hal_lp_uart.c` passes `tx_io_num = 5`, and `resource 5` reports
`SERIAL3 UART TX`. The target header does not change, because the pad did not
change.

Case C — board truly has no TX pad:

```
TARGET_LP_UART_TX        -1   /* capability: no pad / not configurable */
TARGET_LP_UART_TX_ENABLE 1    /* request that cannot be met */
```

The build must surface a board capability conflict instead of silently
pretending GPIO5 is PWM4 or that the request is impossible. No current C6
target is in this case.

### 5.1 Stage D/E status

- `pinPlanRefresh()`/`pinPlanGet()` are wired into the platform UART paths
  (`main/uart/uart_manager.c`, including `esp32c6/hal_lp_uart.c`) and the PWM
  consumer (`main/pwm/pwm_output.c`, used by `main/rc/rc_output.c`). `port_config`
  commits refresh the plan and reject a configuration the allocator cannot
  satisfy.
- UART and PWM consumers prefer the plan result and fall back to the target
  macros only when no valid plan exists (weak hooks, for fixtures that do not
  link `pin_plan.c`).
- PWM is a fixed candidate slot table read with
  `pinPlanPwmSlotPin(slot)`: slot `0..outputSlotCount()-1` always keeps its
  TARGET position.  An absent pad, a lost priority conflict or a refused motor
  protocol leaves that slot at `-1`; later slots keep their original index and
  pin.  `pwm_output` passes `-1` through to `halPwmInit()` (the C6 HAL skips
  it) and does not shift later channels.
- `halPwmInit()` owns frequency/timer grouping.  A slot table can be valid while
  the LEDC/MCPWM timer groups cannot express the requested frequencies; the
  HAL rejects the whole configuration in that case.  There is no second timer
  allocator in the pin plan.
- On C6 the timer resource is a **channel/frequency-group resource, not a pin
  resource**.  The plan stores a pin per fixed slot for GPIO routing; it must
  not claim that a GPIO selects a timer.  A free pin does not rescue a slot
  whose channel's LEDC timer group (four distinct frequencies) or MCPWM
  operator (three distinct frequencies) is exhausted.
- `rc_output` drives fixed slots: `s_outputCount` is the candidate slot count,
  and `s_servoSlots[]` skips slots whose planned pin is `-1`.  A hole does not
  fail PWM init.  Writes to a hole are harmless no-ops.
- The dynamic PWM pool remains disabled (`RC_OUTPUT_DYNAMIC_POOL` is 0); no
  consumer appends, compacts or reindexes slots.
- LP UART TX is implemented but not bench-verified: `lpUartInitPins()` can leave
  TX unconfigured (`txPin < 0`); when the pad is claimed,
  `lpUartWrite()`/`lpUartTryWrite()` enqueue into the 512-byte LP TX ring, the
  LP core drains it into the LP UART FIFO, and `lpUartWaitTxDone()` observes
  ring drain. There is no wire-level TX-done observation and no bench run at
  420000 baud.
- `targetPinResource_t` and its `pinResource*` compatibility helpers still
  exist for old consumers; they are not the plan and must not be treated as
  the allocation result.

## 6. Migration table (current debt)

| Concern | Current representation | Conflation | Direction |
|---|---|---|---|
| LP UART TX pad | `TARGET_LP_UART_TX` in `main/targets/*.h` | used to be `-1` with comment "GPIO5 is PWM4" | now `5` = capability; `TARGET_LP_UART_TX_ENABLE` = request |
| LP UART TX claim | `main/cli/console.c` `resourceClaimPin()` | claimed the pin whenever `TARGET_LP_UART_TX >= 0` | now gated by `TARGET_LP_UART_TX_ENABLE` |
| LP UART driver | `esp32c6/hal_lp_uart.c` | passed `TARGET_LP_UART_TX` straight to the driver | now gated by `TARGET_LP_UART_TX_ENABLE` |
| Pin resource table | `targetPinResource_t` + `port_config` helpers (`pinResourcePwmPins`, `pinResourcePinAvailable`) | table mixes capability, active-resource state and PWM reclaim; currently compiled out (`PIN_RESOURCE_TABLE_AVAILABLE 0`) | compatibility only; `pin_plan` is the allocator |
| UART platform layer | `main/uart/uart_manager.c` reads `TARGET_PORTn_*` / `TARGET_LP_UART_*` | target macros are capability/fallback after the plan is valid | implemented: plan-first, macro fallback |
| PWM default | `main/pwm/output_slot.c` + `TARGET_OUTPUT_SLOTS` | a default request is stored where capability is sometimes expected | keep as the default request; allocator consumes it |
| Status LED / LED strip | `TARGET_STATUS_LED_GPIO`, `TARGET_LED_STRIP_GPIO`, `feature_*` | ownership checked ad hoc in `resource` | implemented: exclusive reservation vs timer-channel request in the plan |

## 7. Remaining gaps

- LP UART TX software write exists but is not bench-verified; the
  capability/request split is in place, and the write path
  (`lpUartWrite()`/`lpUartTryWrite()` -> 512-byte LP TX ring -> LP core -> LP
  UART FIFO) has no bench run and no wire-level TX-done evidence.
- PWM uses a fixed candidate slot table; a slot that loses its pin stays `-1`
  and is not replaced.  The plan does not track timer groups: `halPwmInit()`
  reports a timer/frequency-group shortage as an init failure because the
  channel's LEDC timer group or MCPWM operator cannot express the requested
  base frequencies.  This shortage is independent of GPIO availability; a
  free pin does not make a timer group available.
- The old `targetPinResource_t` compatibility helpers still exist; they are not
  the plan and must not be treated as the allocation result.
- No hardware verification of the plan-driven pin selection yet.
