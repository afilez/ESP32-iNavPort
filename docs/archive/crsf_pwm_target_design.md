> Historical record. Superseded; not a current source.

# CRSF + MSP + PWM Target — Design Scheme

> Historical design record. The BRG_* bridge targets referenced below were
> removed; `FC_C6_GY87` is the only current target. Details are kept as
> implementation evidence, not as a description of the current build.

Status: CRSF 0x16 parser, 0x0A airspeed telemetry, channel-to-PWM, ARM/failsafe implemented; ESC telemetry pending
Date: 2026-10-21
Platform: ESP32-C6 SuperMini (20-pin board)
Related: `docs/hardware_design.md`, `main/protocol/crsf/`, `main/uart/`,
`hw/hal_uart.h`, `main/target_config.h`, `main/Kconfig.projbuild`

## 1. Purpose and scenario

This target turns the board into a **flight-controller-lite bridge** for the
case where the receiver outputs CRSF only and there is **no flight controller**:

- receive CRSF RC channels from the receiver and output 9 PWM channels;
  CRSF channel 5 is the ARM switch and is not an output;
- read airspeed from an MSP airspeed sensor;
- read voltage / current / RPM / temperature telemetry from a CRSF ESC;
- send aggregated telemetry back to the receiver, so the radio (EdgeTX) shows
  ASPD, RPM, battery voltage/current and temperature.

The existing verified target `BRG_C6_LP_MSP_0_IBUS` is not modified. This is a
separate build-time TARGET.

Proposed target name: `BRG_C6_LP_MSP_CRSF2_PWM`
Alternative: `ESP32C6_CRSF2_MSP_PWM`

## 2. Target definition

### 2.1 Ports and resources

| Resource | Role | Protocol | Rate / mode |
|---|---|---|---|
| HP UART0 | Receiver link | CRSF | 420000, full duplex |
| HP UART1 | ESC / sensor link | CRSF | 420000, full duplex or RX-only |
| LP UART | Airspeed sensor | MSP | 115200, RX only by default (TX pad GPIO5 not requested) |
| PWM 0..8 | Actuator output | — | 50 Hz, pulse range configurable (default 1000–2000 µs) |
| Power | 5V / GND / 3.3V | — | — |

CRSF channel 5 is the ARM switch by default. It is consumed as an internal
state and is **not** mapped to a PWM output. The 9 PWM outputs are assigned to
CRSF channels 1-4 and 6-10 (configurable via `TARGET_PWM_CHANNEL_MAP`).

Port roles extend the current model:

- **receiver_link**: RC channels in, telemetry out (bidirectional CRSF).
- **sensor_input**: ESC CRSF telemetry in (optional command out), MSP airspeed in.
- **actuator_output**: PWM channels, not a UART port.

### 2.2 Board pinout and pin budget

SuperMini 20-pin header:

| Side | Pins |
|---|---|
| Left | TX, RX, GPIO0..GPIO7 |
| Right | 5V, GND, 3.3V, GPIO20..GPIO18, GPIO15..GPIO14, GPIO9..GPIO8 |

Additional pads, not on the 2.54 mm grid and without header pins:
GPIO13, GPIO21, GPIO22, GPIO23.

On-board reuse / reserved:

| GPIO | On-board function | Use in this target |
|---|---|---|
| GPIO8 | WS2812 DIN | reserved |
| GPIO9 | boot strapping / BOOT button | reserved |
| GPIO15 | LED indicator | reserved |
| GPIO13 | USB D+ (console/flash) | reserved |

Pin budget:

| Function | Pins | Location |
|---|---:|---|
| Power (5V, GND, 3.3V) | 3 | header |
| CRSF receiver TX/RX | 2 | TX/RX header (UART0) |
| CRSF ESC TX/RX | 2 | GPIO6 / GPIO7 (UART1) |
| MSP airspeed RX | 1 | GPIO4 (LP UART) |
| PWM on header | 9 | GPIO0,1,2,3,5,14,18,19,20 |
| Reserved board functions | 3 | GPIO8 / GPIO9 / GPIO15 |
| **Header total** | **20** | |
| Spare pads | 3 | GPIO21 / GPIO22 / GPIO23 |
| **PWM total** | **9** | all on the header |

Proposed pin map:

| Signal | GPIO | Location | Notes |
|---|---|---|---|
| CRSF receiver TX | 16 | TX header | UART0 |
| CRSF receiver RX | 17 | RX header | UART0 |
| CRSF ESC TX | 6 | GPIO6 | UART1 |
| CRSF ESC RX | 7 | GPIO7 | UART1 |
| MSP airspeed RX | 4 | GPIO4 | LP UART |
| PWM0 | 0 | GPIO0 | LEDC |
| PWM1 | 1 | GPIO1 | LEDC |
| PWM2 | 2 | GPIO2 | LEDC |
| PWM3 | 3 | GPIO3 | LEDC |
| PWM4 | 5 | GPIO5 | LEDC; LP UART TX pad not requested; strapping pin |
| PWM5 | 14 | GPIO14 | LEDC |
| PWM6 | 18 | GPIO18 | MCPWM |
| PWM7 | 19 | GPIO19 | MCPWM |
| PWM8 | 20 | GPIO20 | MCPWM |
| Spare | 21 | pad | not used |
| Spare | 22 | pad | not used |
| Spare | 23 | pad | not used |
| Reserved | 8 | GPIO8 | WS2812 DIN |
| Reserved | 9 | GPIO9 | boot |
| Reserved | 15 | GPIO15 | LED |
| Reserved | 13 | pad | USB D+ |

Notes:

- TX/RX header pins are assumed to be UART0 GPIO16/17; confirm against the
  board schematic.
- GPIO4 is the LP UART RX and GPIO5 is the LP UART TX pad. The LP UART driver
  accepts `tx_io_num = -1` (`lp_uart_config_io` skips negative pins), so the
  default receive-only airspeed request keeps GPIO5 free for PWM4 by setting
  `TARGET_LP_UART_TX_ENABLE` to 0. `TARGET_LP_UART_TX` stays 5 because it is
  the pad capability; it is not set to -1. A duplex request sets
  `TARGET_LP_UART_TX_ENABLE` to 1 and GPIO5 leaves the PWM pool by UART
  priority.
- GPIO5 is MTDI strapping; at reset the PWM output is high-Z and the board's
  strapping network defines the level. Verify against the schematic and boot
  tests.
- GPIO8/9/15 are reserved for the onboard WS2812, boot button/strapping and LED.
  Using them as PWM sacrifices those functions; GPIO9 in particular can affect
  boot.
- GPIO8 drives one WS2812 LED and only the LED's DIN pad is routed. DOUT is not
  routed to any pad or header, so the onboard LED cannot feed an external
  WS2812 strip; an external strip needs a separate GPIO or a flywire from the
  LED's DOUT pad.
- GPIO13 is USB D+; using it as PWM would break the USB Serial/JTAG console and
  flashing path. Do not use it.
- All 9 PWM outputs are on the 2.54 mm header. GPIO21/22/23 are spare pads and
  are not needed for this configuration.
- Channel 5 is ARM and has no PWM output; the 9 outputs are channels 1-4 and
  6-10.
- If the MSP sensor needs a TX line, GPIO5 becomes the LP UART TX; the header
  PWM count drops to 8. GPIO21 can then be used as a ninth PWM pad, or GPIO15
  (LED) / the ESC TX pin can be sacrificed.
- If the ESC CRSF is telemetry-only, its TX pin can be freed (GPIO6 or GPIO7),
  leaving one spare header pin.

### 2.3 PWM peripheral budget

ESP32-C6 hardware PWM available:

- LEDC: 6 channels;
- MCPWM: 1 group, 3 operators, 2 generators per operator → 6 outputs;
- total: 12 hardware PWM channels available; this target uses 9.

This target uses 9 of them, but still requires **two** peripherals:

- LEDC for 6 channels (simple PWM);
- MCPWM for 3 channels (servo-style 50 Hz); 3 MCPWM outputs remain spare.

RMT is not used (only 2 TX candidates on C6). If the MCPWM driver is not
integrated, only 6 hardware channels are available; the fallback is an
external PWM driver (e.g., PCA9685 over I2C), software PWM for the remaining
channels, or a different platform (STM32F401 timers).

## 3. Data flow

```
Receiver CRSF (UART0)
  0x16 RC channels ──→ channel unpack ──→ 9 PWM outputs
                    └─→ channel 5 ──→ ARM state
  0x14 link stats  ──→ link quality / timeout ──→ PWM failsafe

ESC CRSF (UART1)
  0x08 battery (V/I/capacity/remaining) ─┐
  0x0C RPM (sensor id + 24-bit values)  ├─→ telemetry aggregator
  0x0D temperature                      ─┘

MSP airspeed (LP UART)
  0x1F06 diff pressure ──→ airspeed km/h ──→ telemetry aggregator

Telemetry aggregator ──→ Receiver CRSF TX
  0x0A AIRSPEED (0.1 km/h)
  0x0C RPM
  0x08 BATTERY (voltage/current)
  0x0D TEMPERATURE
```

No GPS frame, no vario frame, no baro frame: those sensors do not exist in
this scenario. Do not repurpose their fields.

## 4. CRSF protocol work

### 4.1 Parser: one context per port

The current parser uses file-scope static state (`s_frame`, `s_framePosition`,
`s_channelData`). Two CRSF ports cannot share it. Replace with:

```c
typedef struct {
    crsfFrame_t frame;
    uint16_t channels[16];
    uint8_t  framePosition;
    uint32_t payloadPosition;
    bool     frameDone;
    bool     haveChannels;
    uint32_t lastChannelFrameMs;
    uint8_t  linkQuality;
    uint8_t  rssi;
    int8_t   snr;
    uint8_t  expectedAddress;   /* 0 = accept any */
} crsfParser_t;

void crsfParserInit(crsfParser_t *p, uint8_t expectedAddress);
void crsfParserProcessByte(crsfParser_t *p, uint8_t byte);
bool crsfParserFrameDone(const crsfParser_t *p);
const crsfFrame_t *crsfParserGetFrame(const crsfParser_t *p);
const uint16_t *crsfParserGetChannels(const crsfParser_t *p);
```

Required fixes while refactoring:

- validate CRC over type + payload; set `frame.valid`;
- bound `payloadPosition` by `CRSF_PAYLOAD_SIZE_MAX` and frame length;
- validate frame length against the type (at least type + CRC);
- do not use the packed 11-bit bitfield struct; unpack manually, LSB-first;
- decode 0x16 into 16 channels;
- decode 0x14 into link quality/RSSI/SNR;
- accept the address(es) actually used by the receiver and ESC. For this
  link, iNav telemetry and receiver channel frames both use 0xC8; the receiver
  parser filters on 0xC8 and the ESC parser accepts any address until its
  convention is confirmed.

### 4.2 Channel decode and mapping

CRSF 0x16 payload: 16 channels x 11 bits, LSB-first, 22 bytes.

Manual unpacker:

```c
uint32_t acc = 0;
int bits = 0, ch = 0;
for (int i = 0; i < 22 && ch < 16; i++) {
    acc |= (uint32_t)payload[i] << bits;
    bits += 8;
    while (bits >= 11 && ch < 16) {
        channels[ch++] = (uint16_t)(acc & 0x7FF);
        acc >>= 11;
        bits -= 11;
    }
}
```

Mapping to PWM:

- CRSF channel value 172..1811 → the active output range (default 1000..2000 µs);
  confirm endpoints against the receiver/EdgeTX, some systems use 988..2012;
- the active range is a runtime, validated setting: default 1000..2000 µs,
  valid 500..2500 µs, see §6;
- 9 PWM outputs map to CRSF channels 1-4 and 6-10 (1-based), i.e. indices
  0-3 and 5-9;
- **channel 5 (index 4) is the ARM switch** and is not mapped to PWM;
- channels 11-16 are unused by default;
- configurable min/max pulse and channel reverse in `target_config.h`; the
  min/max pair is the boot default of the runtime range;
- update the PWM pulse width when a new 0x16 frame is decoded.

### 4.3 Frame encoder

Add a generic encoder:

```c
int crsfBuildFrame(uint8_t address, uint8_t type,
                   const uint8_t *payload, uint8_t payloadLen,
                   uint8_t *out, size_t outSize);
```

Layout: `address | length | type | payload | crc`, with
`length = type + payload + crc`, CRC over `type + payload`.

Telemetry frames to implement:

| Frame | ID | Payload | EdgeTX sensor |
|---|---|---|---|
| AIRSPEED | 0x0A | uint16, 0.1 km/h, big-endian | ASPD |
| RPM | 0x0C | sensor id + N x 24-bit RPM | RPM |
| BATTERY | 0x08 | uint16 0.1 V, uint16 0.1 A, uint24 mAh, uint8 % | RxBt / Curr / Cap |
| TEMPERATURE | 0x0D | sensor id + N x uint16 | Tmp |

`0x0A` is the native airspeed frame; do **not** use GPS groundspeed for
airspeed. `0x0C` is the native RPM frame; do **not** put RPM into the battery
capacity field. EdgeTX maps these frames to ASPD and RPM respectively.

### 4.4 ESC telemetry normalization

The ESC may send:

- 0x08 battery: voltage, current, capacity, remaining;
- 0x0C RPM: native; use directly;
- 0x0D temperature: native; use directly.

If a particular ESC firmware puts RPM into the 0x08 capacity field instead of
sending 0x0C, add a build-time/config flag:

```c
#define TARGET_ESC_RPM_IN_CAPACITY 0/1
```

When enabled:

- parse 0x08 capacity as RPM;
- emit a 0x0C RPM frame with that value;
- emit the battery frame with capacity 0 (or a real integrated value if
  available), never with the RPM value.

This keeps the radio labels correct.

## 5. MSP airspeed

Reuse the verified LP UART path:

- LP core program reads GPIO4 and fills the LP SRAM ring;
- HP side drains via `uartReadMSP()` and feeds `mspSensorProcess()`;
- airspeed is derived from differential pressure as in the current target;
- zero calibration remains one-shot at boot; stream gaps only expire freshness;
- the airspeed value feeds the 0x0A frame at 0.1 km/h resolution; telemetry is sent only while the reading is valid.

No MSP passthrough to EdgeTX is used: EdgeTX does not turn MSP frames into
telemetry sensors. The 0x0A CRSF frame is the radio-facing path.

## 6. PWM output

The pulse range is a runtime, validated setting, not a fixed physical band. The
default is 1000–2000 µs, which suits a 90-degree servo; a 180-degree servo
typically needs about 500–2500 µs, so the endpoints are an airframe setting
rather than a property of the protocol or the timer. Accepted values are
500–2500 µs. The failsafe pulse stays 1500 µs and is clamped into the active
range. The 50 Hz frame is 20000 µs, so a 2500 µs pulse still fits. The pin map
in §2.2 is unchanged by the setting.

### 6.1 HAL

Add a platform-independent PWM interface:

```c
typedef struct {
    uint8_t  channels;
    uint32_t frequencyHz;
    uint16_t minPulseUs;
    uint16_t maxPulseUs;
    const int8_t *pins;      /* channel -> GPIO, -1 = unused */
} hal_pwm_config_t;

bool halPwmInit(const hal_pwm_config_t *cfg);
void halPwmSetPulseUs(uint8_t channel, uint16_t pulseUs);
void halPwmDeinit(void);
```

Platform implementation: `esp32c6/hal_pwm.c`.

- channels 0..5: LEDC;
- channels 6..11: MCPWM (3 operators x 2 generators);
- 50 Hz, 1 µs target resolution;
- `minPulseUs` / `maxPulseUs` come from the configuration; `halPwmInit`
  validates `500 <= minPulseUs < maxPulseUs <= 2500`, and the pulse setter
  clamps to that active pair. The HAL carries no 1000..2000 constant;
- pins via GPIO matrix;
- MCPWM driver (`driver/mcpwm_prelude.h` or the IDF component) must be added
  to the build dependencies;
- STM32 implementation is out of scope for this target; the HAL keeps the
  door open for timer-based PWM later.

### 6.2 Failsafe

ARM gate (CRSF channel 5 by default):

- ARM is asserted when channel 5 is above `TARGET_ARM_THRESHOLD_US`
  (default 1500 µs), with hysteresis to avoid chatter;
- disarmed: throttle PWM is forced to `TARGET_THROTTLE_ZERO_US` (1000 µs
  unidirectional, 1500 µs bidirectional); other channels pass through or use
  their preset;
- armed: throttle passes through;
- link loss: force disarmed and apply the PWM failsafe preset.

Receiver link loss detection:

- no valid 0x16 frame for `TARGET_CRSF_FAILSAFE_MS` (default 100 ms), or
- 0x14 link quality == 0 for a sustained period, or
- 0x14 link-stats frames themselves go stale.

Receiver-internal failsafe is **not** a CRSF signal. A receiver configured for
PWM failsafe may, on link loss, stop sending 0x16, keep sending the last
channel values, or send preset channel values; the 0x16 frame has no failsafe
flag. The bridge must not rely on the receiver's internal failsafe: it is the
failsafe authority for the actuators. Verify the actual receiver behavior
(no-pulses / hold / preset, LQ value, 0x14 cadence) on the bench and tune the
timeouts accordingly.

On failsafe:

- set all PWM channels to configured failsafe pulses;
- throttle (CRSF channel 3 / PWM2 by default) forced to
  `TARGET_THROTTLE_ZERO_US`; other channels hold or center, configured per
  channel in `target_config.h`;
- stay disarmed until valid 0x16 frames return **and** the ARM channel has been
  low; require a fresh low-to-high ARM transition before passing throttle again
  (no auto-rearm);
- log/telemetry may report the failsafe state later (not required for M1).

Failsafe pulses are inputs to the same clamp as normal output: surfaces centre
at 1500 µs, and that 1500 µs pulse is clamped into the active range along with
every other preset, so no failsafe value can exceed the airframe setting.

**Bidirectional ESC**: `TARGET_ESC_BIDIRECTIONAL` is a per-TARGET build-time
macro. When set to 1, the throttle zero/failsafe/disarmed pulse is 1500 µs
(neutral), not 1000 µs; the active PWM range is unchanged by the flag and keeps
its default of 1000–2000 µs. Confirm the ESC endpoints and reverse range on the
bench. The receiver's own failsafe, if it sends preset channel values, should
also use 1500 µs for a bidirectional ESC.

ESC link loss only affects telemetry: mark voltage/RPM/temperature stale and
send zero or the last value according to policy. It must not change PWM.

MSP airspeed loss only affects the 0x0A value (zero or stale); it must not
change PWM.

## 7. Firmware architecture

### 7.1 Modules

| Module | Responsibility |
|---|---|
| `main/protocol/crsf/crsf_protocol.*` | per-port parser, channel unpack, CRC, link stats |
| `main/protocol/crsf/crsf_telemetry.*` | frame builder and 0x0A/0x0C/0x08/0x0D encoders |
| `main/bridge/crsf_to_pwm.*` | channels → 9 PWM + ARM + failsafe |
| `main/bridge/esc_crsf.*` | ESC telemetry parse and normalization |
| `main/bridge/telemetry_tx.*` | aggregation and 10–20 Hz CRSF telemetry send |
| `hw/hal_pwm.h`, `esp32c6/hal_pwm.c` | PWM HAL and C6 implementation |
| `main/pwm/pwm_output.*` | channel mapping and pulse output policy |
| `main/main.c` | init and scheduling |
| `main/target_config.h`, `main/Kconfig.projbuild`, `main/platform_def.h` | target binding |

### 7.2 Scheduling

Baseline: keep the existing 2 ms cooperative loop.

Rationale:

- the ESP-IDF UART driver is interrupt-backed (RX ISR + ring buffer); the
  application cadence is not byte-level polling;
- CRSF channel frames arrive every ~4–6.7 ms at 150–250 Hz;
- ESC telemetry is sparse (typically 10–50 Hz);
- MSP airspeed is 31 fps and already buffered by the LP core ring;
- the 9 PWM channels are hardware-generated and hold their pulse width; the
  loop only updates them on new channel frames.

The loop performs:

1. drain/parse the receiver CRSF ring; update channels and link stats;
2. drain/parse the ESC CRSF ring; update telemetry;
3. drain/parse the MSP ring; update airspeed;
4. update PWM pulses (on new channels or periodically);
5. run the telemetry scheduler (10–20 Hz);
6. check failsafe.

Upgrade path: if measurements show frame loss, PWM jitter or loop overrun,
move the two CRSF RX paths to dedicated tasks using the IDF UART event queue
(`uart_driver_install` with a queue, `UART_DATA` events). The parser and
bridge APIs are designed to be callable from tasks, so this is a scheduling
change, not a protocol rewrite. Do not add tasks preemptively.

### 7.3 Buffers

- Receiver CRSF RX ring: >= 256 bytes (several 26-byte frames; 420k);
- ESC CRSF RX ring: >= 256 bytes;
- LP MSP ring: existing 256 bytes, unchanged;
- CRSF TX: frame-sized writes; 0x0A/0x0C/0x08/0x0D at 10–20 Hz.

### 7.4 Target binding

`main/Kconfig.projbuild`:

- add `TARGET_BRG_C6_LP_MSP_CRSF2_PWM`;
- keep `TARGET_BRG_C6_LP_MSP_0_IBUS` as the existing default in
  `sdkconfig.defaults`; the new target is selected explicitly;
- `platform_def.h` maps the new Kconfig symbol to `TARGET_ESP32C6`.

`main/target_config.h` (values TBD where marked):

```c
#define TARGET_NAME "BRG_C6_LP_MSP_CRSF2_PWM"

#define TARGET_CRSF_RX_PORT        0
#define TARGET_CRSF_RX_BAUD        420000
#define TARGET_CRSF_RX_TX_PIN      16
#define TARGET_CRSF_RX_RX_PIN      17

#define TARGET_CRSF_ESC_PORT       1
#define TARGET_CRSF_ESC_BAUD       420000
#define TARGET_CRSF_ESC_TX_PIN     6
#define TARGET_CRSF_ESC_RX_PIN     7

#define TARGET_LP_UART             1
#define TARGET_LP_UART_TX          5      /* capability: LP IO MUX TX pad */
#define TARGET_LP_UART_TX_ENABLE   0      /* default RX-only; GPIO5 stays PWM4 */
#define TARGET_LP_UART_RX          4
#define TARGET_MSP_PORT           (-1)    /* LP UART */
#define TARGET_MSP_BAUD            115200

#define TARGET_PWM_CHANNELS        9
#define TARGET_PWM_FREQ_HZ         50
/* Boot default of the runtime range; the active range is a validated setting.
 * Default 1000..2000 us suits a 90-degree servo; valid 500..2500 us covers a
 * 180-degree servo. */
#define TARGET_PWM_MIN_US          1000
#define TARGET_PWM_MAX_US          2000

#define TARGET_ARM_CHANNEL         5      /* 1-based CRSF channel */
#define TARGET_ARM_THRESHOLD_US    1500
#define TARGET_THROTTLE_CHANNEL    3      /* 1-based CRSF channel */

/* Build-time ESC type. 0 = unidirectional (zero 1000 µs),
 * 1 = bidirectional (zero/neutral 1500 µs). */
#define TARGET_ESC_BIDIRECTIONAL   0
#define TARGET_THROTTLE_ZERO_US    (TARGET_ESC_BIDIRECTIONAL ? 1500 : 1000)
/* PWM index -> 1-based CRSF channel; channel 5 is ARM, not an output. */
#define TARGET_PWM_CHANNEL_MAP     { 1, 2, 3, 4, 6, 7, 8, 9, 10 }
/* All 9 PWM on the header; GPIO21/22/23 spare. */
#define TARGET_PWM_PINS            { 0, 1, 2, 3, 5, 14, 18, 19, 20 }
```

The current single-port CRSF accessors (`uartReadCRSF`, `uartWriteCRSF`) must
become port-aware, or gain receiver/ESC variants. Protocol code must not call
platform UART APIs directly.

### 7.5 Configuration (optional, not baseline)

Configuration over USB (or WiFi) is an **open option**, not part of the
baseline. The TARGET selection remains authoritative for:

- UART protocol per port (receiver CRSF, ESC CRSF, MSP airspeed);
- baud rate, pins and port bindings;
- PWM channel count, peripherals and pin map;
- ESC type (`TARGET_ESC_BIDIRECTIONAL`) and throttle zero.

A future configuration interface may only adjust explicitly runtime-safe
parameters (for example ARM channel/threshold, failsafe presets, PWM endpoints
or channel map, telemetry rates) and must not switch protocols, ports or the
ESC type. TARGET macros remain the defaults and the source of truth.

If the option is taken:

- transport: USB Serial/JTAG CDC-ACM (primary); WiFi SoftAP + HTTP (optional,
  phase 2, requires antenna verification);
- protocol: line JSON with a `CFG` prefix; commands info/get/set/save/defaults/
  reboot; versioned;
- storage: NVS with version + CRC; factory reset to TARGET defaults;
- host: `tools/bridge_config.py` CLI; same schema for a future web UI;
- safety: writes only while disarmed; no protocol/ESC-type changes.

This is not part of M1–M5.

## 8. Telemetry policy

- Airspeed: 0x0A, native ASPD; 0.1 km/h.
- RPM: 0x0C, native RPM; 24-bit; sensor id 0 for the single ESC.
- Battery: 0x08 voltage/current from ESC; capacity = 0 or integrated mAh;
  remaining = 0/unknown (no pack capacity configured) — do not fake 100%.
- Temperature: 0x0D if the ESC provides it.
- No GPS (0x02), vario (0x07) or baro (0x09) frames.
- Send rate: 10–20 Hz; stagger frames to avoid bursts.
- No GSpd substitution, no RPM-in-capacity on the radio-facing side.

## 9. Test plan

Host tests:

- CRC and frame encode/decode for 0x0A/0x0C/0x08/0x0D;
- channel pack/unpack against known vectors;
- link stats decode;
- failsafe timeout logic;
- RPM-in-capacity normalization.

Hardware tests:

- CRSF receiver + EdgeTX: channels move, ASPD/RPM/voltage/temp appear;
- ESC CRSF: voltage/RPM correct; if RPM-in-capacity, normalized on the radio;
- MSP airspeed: 0x0A tracks the sensor; zero policy unchanged;
- oscilloscope/servo: 9 PWM outputs, 50 Hz, inside the active range (default
  1000–2000 µs, 180-degree case 500–2500 µs), correct channel map;
- ARM: channel 5 low forces throttle to `TARGET_THROTTLE_ZERO_US`
  (bidirectional target: 1500 µs); high passes throttle; link loss forces
  disarm;
- failsafe: power off transmitter/receiver, verify PWM preset and recovery;
  bidirectional target: failsafe/disarmed throttle = 1500 µs, not 1000 µs;
- dual-port soak: both CRSF links active, no frame loss or parser corruption;
- 2 ms loop timing measurement (worst-case loop time, UART ring high-water).

## 10. Risks and open questions

1. **GPIO5 strapping**: the LP UART driver accepts `tx_io_num = -1` (verified
   in IDF `lp_core_uart.c`), so GPIO5 is free for PWM4. Confirm MTDI strapping
   is not disturbed by the PWM/servo load at reset.
2. **MCPWM integration**: `esp_driver_mcpwm` is in the build, 3 operators
   initialize and start on hardware; waveform/timing still needs a scope check.
3. **CRSF address/direction**: resolved for this link. iNav telemetry frames
   and receiver channel frames both use 0xC8; the host tool and bridge use
   that address and interoperate. ESC address remains to be confirmed.
4. **ESC CRSF behavior**: full-duplex vs RX-only, native 0x0C vs
   RPM-in-capacity, telemetry rate.
5. **Failsafe policy**: per-channel preset values; throttle low; recover
   behavior; receiver's own failsafe frames.
6. **ARM policy**: threshold/hysteresis, throttle gate, whether ARM state is
   exposed in telemetry, recovery behavior.
7. **Scheduling**: 2 ms loop may be sufficient; switch to RX tasks if
   measurements show loss/latency.
8. **Telemetry rate**: 10–20 Hz; receiver forwarding; EdgeTX discovery.
9. **Battery capacity/remaining**: no pack capacity; 0/unknown vs optional
   current integration.
10. **Target name**: `BRG_C6_LP_MSP_CRSF2_PWM` vs `ESP32C6_CRSF2_MSP_PWM`.
11. **9 PWM resolution**: 1 µs target; LEDC/MCPWM configuration at 50 Hz.

## 11. Milestones

| Milestone | Content | Exit criteria |
|---|---|---|
| M1 | Target skeleton: Kconfig, target_config, UART init, PWM HAL/init, pin map | Builds; 9 PWM smoke test at 50 Hz. Implemented 2026-10-21: both builds green, boot log shows `TARGET: BRG_C6_LP_MSP_CRSF2_PWM` with no UART/PWM init failure; scope check pending. |
| M2 | CRSF multi-port parser + encoder + host tests | CRC/channels/encode tests pass. Implemented: per-port parser, 0x16 unpack, 0x0A encoder, 14 host tests pass. |
| M3 | Receiver CRSF → 9 PWM + ARM + failsafe | Implemented in `main/rc/rc_output.c`: map/ARM/failsafe unit tests pass; 9 PWM waveform verified with an oscilloscope (50 Hz at the default 1000–2000 µs range). |
| M4 | ESC telemetry + MSP airspeed + telemetry TX | EdgeTX shows ASPD/RPM/voltage/temp. Partial: 0x0A ASPD path verified with `tools/crsf_host`; ESC frames pending. |
| M5 | Hardware soak + docs | Dual-port soak, no loss; docs updated |

## 12. Out of scope

- The flight-controller scenario (receiver + FC + bridge); CRC/MSP passthrough
  to EdgeTX is not a telemetry solution there.
- iBUS changes; the verified `BRG_C6_LP_MSP_0_IBUS` target.
- GPS, vario, barometer, OSD.
- Battery capacity estimation with a configured pack capacity.
- STM32F401 dual-CRSF/PWM implementation.
- Runtime configuration interface (optional future; the baseline uses TARGET
  macros only).
- CRSF parameter/command/device-info protocol (beyond what telemetry needs).
