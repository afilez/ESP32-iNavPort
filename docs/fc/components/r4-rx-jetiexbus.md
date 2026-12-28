# R4 — JETIEXBUS Receiver Provider

Status: implemented; host tests and target builds verified, bench items unverified (bench evidence missing; see `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md`)
Layer: L2
Milestone: V5
Depends on: H4 (`serial_port`/UART manager and the RX-pending/TX-idle queries), R1 (RX provider dispatch, per-instance runtime and channel publication), C1 (port/provider configuration and parameter names)
Target design: `docs/fc/jeti-exbus-telemetry-design.md` §1.1, §4.1, §5.2-§5.4, §10.1
Implementation: `main/rx/rx_jetiexbus.c/.h`, `main/protocol/jeti/jeti_exbus_protocol.c/.h`

## 0. Provenance

This provider ports iNav 8.0.0 `tools/reference/inav/src/main/rx/jetiexbus.c` and
`tools/reference/inav/src/main/rx/jetiexbus.h`. Every public symbol in §3 is listed below.
Project-only request-mailbox and polled-service symbols are `CUSTOM` and carry
the D23-D30 decision that justifies them (see
`docs/fc/03-interface-and-acceptance.md` §4).

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `EXBUS_HEADER_LEN` | `tools/reference/inav/src/main/rx/jetiexbus.h:20` | same (6) |
| `EXBUS_CRC_LEN` | `tools/reference/inav/src/main/rx/jetiexbus.h:21` | same (2) |
| `EXBUS_OVERHEAD` | `tools/reference/inav/src/main/rx/jetiexbus.h:22` | same (header + CRC) |
| `EXBUS_MAX_CHANNEL_FRAME_SIZE` | `tools/reference/inav/src/main/rx/jetiexbus.h:23` | same (40 with 16 channels) |
| `EXBUS_MAX_REQUEST_FRAME_SIZE` | `tools/reference/inav/src/main/rx/jetiexbus.h:24` | same (9) |
| `EXBUS_EX_REQUEST` | `tools/reference/inav/src/main/rx/jetiexbus.h:26` | same (`0x3A`) |
| `EXBUS_HEADER_SYNC` | `tools/reference/inav/src/main/rx/jetiexbus.h:29` | same enum spelling and value (0) |
| `EXBUS_HEADER_REQ` | `tools/reference/inav/src/main/rx/jetiexbus.h:30` | same |
| `EXBUS_HEADER_MSG_LEN` | `tools/reference/inav/src/main/rx/jetiexbus.h:31` | same |
| `EXBUS_HEADER_PACKET_ID` | `tools/reference/inav/src/main/rx/jetiexbus.h:32` | same |
| `EXBUS_HEADER_DATA_ID` | `tools/reference/inav/src/main/rx/jetiexbus.h:33` | same |
| `EXBUS_HEADER_SUBLEN` | `tools/reference/inav/src/main/rx/jetiexbus.h:34` | same |
| `EXBUS_HEADER_DATA` | `tools/reference/inav/src/main/rx/jetiexbus.h:35` | same |
| `EXBUS_STATE_ZERO` | `tools/reference/inav/src/main/rx/jetiexbus.h:39` | same (0) |
| `EXBUS_STATE_IN_PROGRESS` | `tools/reference/inav/src/main/rx/jetiexbus.h:40` | same (1) |
| `EXBUS_STATE_RECEIVED` | `tools/reference/inav/src/main/rx/jetiexbus.h:41` | same (2) |
| `EXBUS_STATE_PROCESSED` | `tools/reference/inav/src/main/rx/jetiexbus.h:42` | same (3) |
| `JETIEXBUS_CHANNEL_COUNT` | `tools/reference/inav/src/main/rx/jetiexbus.c:70` | same (16 without `USE_34CHANNELS`) |
| `JETIEXBUS_BAUDRATE` | `tools/reference/inav/src/main/rx/jetiexbus.c:63` | same (125000) |
| `EXBUS_MIN_FRAME_GAP_US` | `tools/reference/inav/src/main/rx/jetiexbus.c:65` | `rename` of `JETIEXBUS_MIN_FRAME_GAP`; same value (1000 us) and strict `>` compare |
| `EXBUS_START_CHANNEL_FRAME` | `tools/reference/inav/src/main/rx/jetiexbus.c:74` | same (`0x3E`) |
| `EXBUS_START_REQUEST_FRAME` | `tools/reference/inav/src/main/rx/jetiexbus.c:75` | same (`0x3D`) |
| `EXBUS_JETIBOX_REQUEST` | `tools/reference/inav/src/main/rx/jetiexbus.c:76` | same (`0x3B`) |
| `EXBUS_CHANNELDATA` | `tools/reference/inav/src/main/rx/jetiexbus.c:78` | same (`0x3E03` header word) |
| `EXBUS_CHANNELDATA_DATA_REQUEST` | `tools/reference/inav/src/main/rx/jetiexbus.c:79` | same (`0x3E01` header word) |
| `EXBUS_TELEMETRY_REQUEST` | `tools/reference/inav/src/main/rx/jetiexbus.c:80` | same (`0x3D01` header word) |
| `jetiExBusCalcCRC16` | `tools/reference/inav/src/main/rx/jetiexbus.c:101-114` | same algorithm and name |
| `calcCRC8` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:195-203` | same algorithm; single implementation lives in `main/protocol/jeti/jeti_exbus_protocol.c` and is shared with P5 |
| `RX_PROVIDER_JETIEXBUS` | `tools/reference/inav/src/main/rx/rx.h:79` (`SERIALRX_JETIEXBUS`) | `rename`; local provider enum value 3 (appended), MSP value 5 (`design §4.1`) |
| `jetiExBusRxContext_t` | `tools/reference/inav/src/main/rx/jetiexbus.c:84-98` | `CUSTOM`; D23/D28, per-instance parser context replaces iNav file-scope single-instance statics |
| `jetiExbusRxInit` | `tools/reference/inav/src/main/rx/jetiexbus.c:263-288` (`jetiExBusInit`) | `rename`; D23/D28, project `serialRxInit()` dispatch; port is opened by R1 `openInstance()` through `serial_port`, not inside the provider; `invertRx` fixed false (D27) |
| `jetiExbusPortId` | — | `CUSTOM`; D23/D28, returns the active JETIEXBUS RX identifier or `-1`, replacing the iNav global `jetiExBusPort` pointer |
| `jetiExbusTakeRequest` | `tools/reference/inav/src/main/rx/jetiexbus.c:86-96` | `CUSTOM`; D23/D28, non-destructive copy of `jetiExBusRequestFrame` + `jetiTimeStampRequest` while request state is `RECEIVED` (iNav telemetry reads the globals directly) |
| `jetiExbusMarkProcessed` | `tools/reference/inav/src/main/rx/jetiexbus.h:42` | `CUSTOM`; D28, sets the request state to `EXBUS_STATE_PROCESSED` |
| `jetiExbusResetRequest` | `tools/reference/inav/src/main/rx/jetiexbus.h:39` | `CUSTOM`; D25/D28, sets the request state to `EXBUS_STATE_ZERO` |
| `rxServiceJeti` | `tools/reference/inav/src/main/rx/jetiexbus.c:155-235` (ISR parser) | `CUSTOM`; D25/D28, project 500 Hz polled service entry on `rx.h`; batch-reads and drives the per-instance parser, does not publish channels |

## 1. Purpose

R4 is the `JETIEXBUS` serial receiver provider on the shared 125000-baud 8N1
half-duplex Jeti EX Bus link. It decodes `0x3E` channel frames into 16
microsecond channels and captures `0x3D` telemetry request frames for P5. It
owns parser frames, request state and timestamp only; it does not encode Ex
Telemetry responses, open the physical UART, configure pins, or publish the
global channel snapshot.

Layer gate: L2 (composite tests and bridge regression).

## 2. Responsibilities

Owned:

- Per-instance RX parser context (`jetiExBusRxContext_t`), one entry per
  `RX_INSTANCE_MAX` in `main/rx/rx_jetiexbus.c`, referenced through
  `rxRuntimeConfig_t.frameData`; no file-level cross-instance parser state.
  Runtime configuration still enforces the iNav single-instance rule (primary
  only; `serialrx_provider_rx2=JETIEXBUS` is rejected and keeps single RX).
- Frame framing per iNav `jetiExBusDataReceive()`: 6-byte header, message length
  limits (`<= EXBUS_MAX_CHANNEL_FRAME_SIZE` for `0x3E`, `<=
  EXBUS_MAX_REQUEST_FRAME_SIZE` for `0x3D`), the preserved `0x3D`
  `frameMaxSize = EXBUS_MAX_CHANNEL_FRAME_SIZE` quirk, CRC16-valid (`== 0`)
  completion, reset on gap/overrun/bad header.
- Channel decode: 16 little-endian `uint16_t` values at `EXBUS_HEADER_LEN +
  i * 2`, each stored as `value >> 3`; `rcReadRaw` returns 0 for
  `chan >= channelCount`; a valid channel frame reports `RX_FRAME_COMPLETE` and
  never `RX_FRAME_FAILSAFE` (generic RX timeout owns loss).
- Request mailbox: state `ZERO -> IN_PROGRESS -> RECEIVED -> PROCESSED -> ZERO`,
  request timestamp on completion, and the telemetry accessors
  `jetiExbusPortId()`/`jetiExbusTakeRequest()`/`jetiExbusMarkProcessed()`/
  `jetiExbusResetRequest()`.
- Polled service (D25/D28): `rxServiceJeti()` batch-reads every pending byte of
  the open JETIEXBUS RX instance through `serial_port`, feeds all bytes
  (including echo/noise) to the parser, and applies the frozen idle-tick gap
  heuristic. It does not publish channels.
- Single parser path (D28): only `rxServiceJeti()` drives the JETI parser;
  `rxProcess()` skips the JETI `rcProcessFrameFn` while still running
  `rxUpdateCheck()`/channel publication. Runtime enabling after boot requires a
  reboot (owned jointly with FC integration).

Not owned:

- Ex Telemetry encoding, 3000 us request-window timeout, TX state machine,
  `serialTxIdle()` completion and sensor data mapping (P5).
- Physical UART open/close, pin budget, half-duplex/open-drain configuration
  (H4/C1/R1; the shared-bus open-drain predicate in `uart_manager.c` is
  extended from IBUS to IBUS + JETIEXBUS).
- Channel selection, failsafe timing, output PWM (R1/O3/O4).

## 3. Interface

Wire/protocol header `main/protocol/jeti/jeti_exbus_protocol.h`:

```c
#define EXBUS_HEADER_LEN                6
#define EXBUS_CRC_LEN                   2
#define EXBUS_OVERHEAD                  (EXBUS_HEADER_LEN + EXBUS_CRC_LEN)
#define EXBUS_MAX_CHANNEL_FRAME_SIZE    (EXBUS_HEADER_LEN + JETIEXBUS_CHANNEL_COUNT * 2 + EXBUS_CRC_LEN)
#define EXBUS_MAX_REQUEST_FRAME_SIZE    9
#define EXBUS_EX_REQUEST                0x3A
#define JETIEXBUS_CHANNEL_COUNT         16
#define JETIEXBUS_BAUDRATE              125000
#define EXBUS_MIN_FRAME_GAP_US          1000
#define EXBUS_START_CHANNEL_FRAME       0x3E
#define EXBUS_START_REQUEST_FRAME       0x3D
#define EXBUS_JETIBOX_REQUEST           0x3B
#define EXBUS_CHANNELDATA               0x3E03
#define EXBUS_CHANNELDATA_DATA_REQUEST  0x3E01
#define EXBUS_TELEMETRY_REQUEST         0x3D01

enum exBusHeader_e {
    EXBUS_HEADER_SYNC = 0,
    EXBUS_HEADER_REQ,
    EXBUS_HEADER_MSG_LEN,
    EXBUS_HEADER_PACKET_ID,
    EXBUS_HEADER_DATA_ID,
    EXBUS_HEADER_SUBLEN,
    EXBUS_HEADER_DATA
};

enum {
    EXBUS_STATE_ZERO = 0,
    EXBUS_STATE_IN_PROGRESS,
    EXBUS_STATE_RECEIVED,
    EXBUS_STATE_PROCESSED
};

uint16_t jetiExBusCalcCRC16(uint8_t *pt, uint8_t msgLen);
uint8_t calcCRC8(uint8_t *pt, uint8_t msgLen);
```

RX provider header `main/rx/rx_jetiexbus.h`:

```c
typedef struct jetiExBusRxContext jetiExBusRxContext_t; /* opaque; one per RX instance */

bool jetiExbusRxInit(const rxConfig_t *cfg, rxRuntimeConfig_t *runtime);
int jetiExbusPortId(void);
bool jetiExbusTakeRequest(uint8_t frame[EXBUS_MAX_REQUEST_FRAME_SIZE],
                          uint32_t *timeUs);
void jetiExbusMarkProcessed(void);
void jetiExbusResetRequest(void);
```

`main/rx/rx.h` additions (R1 integration):

```c
/* RX_PROVIDER_JETIEXBUS appended to rxProvider_e (local value 3). */
void rxServiceJeti(void);
```

The context is opaque; `rx_jetiexbus.c` owns a static
`jetiExBusRxContext_t s_context[RX_INSTANCE_MAX]` and each
`rxRuntimeConfig_t.frameData` points at its instance entry. The active
JETIEXBUS instance is the only source for `jetiExbusPortId()` and the request
mailbox; `takeRequest()` is non-destructive and returns the same frame and
timestamp on repeated calls until `markProcessed()` or `resetRequest()`.
`jetiTelemProcess()` (P5) consumes this mailbox only.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution / unit | Boundary / overflow behaviour |
|---|---|---|---|---|---|
| Link rate/format | `JETIEXBUS_BAUDRATE` | 125000 | 125000 | bit/s, 8N1 | fixed; no fallback to IBUS 115200 or another rate |
| Byte time at 125000 8N1 | derived | 80 | 80 | us/byte (10 bits) | 40-byte channel frame ~3.2 ms; 9-byte request frame ~0.72 ms; a 40-byte frame spans two 500 Hz service ticks |
| `EXBUS_HEADER_LEN` | constant | 6 | 6 | bytes | header is `[SYNC, REQ, MSG_LEN, PACKET_ID, DATA_ID, SUBLEN]`; data starts at index 6 |
| `EXBUS_CRC_LEN` / `EXBUS_OVERHEAD` | constant | 2 / 8 | 2 / 8 | bytes | CRC16 is two bytes, little-endian low byte first on transmit; validation over `frame[MSG_LEN]` must equal 0 |
| `EXBUS_MAX_CHANNEL_FRAME_SIZE` | constant | 40 | 40 | bytes | 6 header + 16 x 2 channel + 2 CRC; channel `MSG_LEN` accepted `<= 40` |
| `EXBUS_MAX_REQUEST_FRAME_SIZE` | constant | 9 | 9 | bytes | request `MSG_LEN` accepted `<= 9`; standard EX request is 8 bytes |
| `0x3D` request `frameMaxSize` quirk | uint8_t | 40 | 40 | bytes | iNav sets `frameMaxSize = EXBUS_MAX_CHANNEL_FRAME_SIZE` (40) for `0x3D` while the header check remains `<= 9`; preserved, never "fixed" to 9 |
| `JETIEXBUS_CHANNEL_COUNT` | constant | 16 | 16 | channels | `MSG_LEN` < 40 still decodes 16 channel slots; unused/truncated slots retain previous values |
| Channel wire value | uint16_t little-endian | 0 | 65535 | raw 16-bit | right shift by 3 gives 0..8191; lower 3 bits discarded; no extra clamp in the provider |
| `chan` argument of `rcReadRaw` | uint8_t | 0 | 15 | index | `chan >= channelCount` (16) returns 0 |
| `EXBUS_MIN_FRAME_GAP_US` | constant | 1000 | 1000 | us | strict `>` only: 1000 us does **not** reset; 1001 us resets frame position/length and both channel/request states |
| `jetiExbusTakeRequest` time | uint32_t | 0 | 4294967295 | us (wrapping) | request timestamp captured at frame completion; wraps modulo 2^32 us (~71.6 min); P5 compares `now - time` with `> 3000` |
| Request frame layout | bytes | — | — | 8 bytes standard | `[0]=0x3D [1]=0x01 [2]=0x08 [3]=packetID [4]=0x3A [5]=0x00 [6]=CRC16_lo [7]=CRC16_hi`; `MSG_LEN` up to 9 accepted; packetID 0..255 |
| Channel frame layout | bytes | — | — | up to 40 | `[0]=0x3E [1]=0x01 or 0x03 [2]=MSG_LEN [3]=packetID [4]=0x31 [5]=SUBLEN [6..37]=16 x LE uint16 [38..39]=CRC16` (standard 40-byte frame) |
| Request state | enum | `EXBUS_STATE_ZERO` (0) | `EXBUS_STATE_PROCESSED` (3) | enum | transitions `ZERO->IN_PROGRESS->RECEIVED->PROCESSED->ZERO`; gap/overrun resets to `ZERO` |
| Service cadence (D28) | `rx-jeti` task | 500 | 500 (1 kHz only after bench evidence) | Hz | 2000 us period; bench over-window escalation is recorded with CPU/timing before changing |
| Frame gap visibility (D25) | polled heuristic | 1000 (exclusive) | 4294967295 | us | gaps between services with no idle tick are unobservable; only an idle tick followed by a strict `>1000 us` since `lastByteReadUs` sets `gapBefore=true` |
| `serialRxPending` return | uint32_t | 0 | 4294967295 | bytes | 0 when closed/unknown; platform HP uses buffered length, LP shared-ring used count |
| `serialTxIdle` return | bool | false | true | — | closed/unknown false; USB/BLE/STM32 not-applicable true; HP uses non-blocking `uart_wait_tx_done(..., 0)`, LP TX ring empty (D29) |

## 4. Behaviour

- `jetiExbusRxInit()` validates `cfg`/`runtime`, selects the per-instance
  context by `runtime->instanceIndex`, resets parser and request state, stores
  the resolved UART identifier/baud, installs `rcReadRawFn`,
  `rcFrameStatusFn` and `rcProcessFrameFn` on that runtime, sets
  `channelCount = 16`, and returns true. `cfg->invertRx` is false by contract
  (D27 non-inverted EX Bus). The port itself was opened by R1 before dispatch;
  runtime rejection of an rx2 JETIEXBUS backup belongs to R1/C1 and logs while
  keeping single RX.
- Parser per byte (iNav `jetiExBusDataReceive()` semantics):
  - If the D25 parser input has `gapBefore && gapUs > 1000`, reset frame
    position to 0, frame length to 40, channel state to `ZERO` and request
    state to `ZERO`, then process the byte.
  - At `framePosition == 0`, `0x3E` enters channel `IN_PROGRESS` with
    `frameMaxSize = 40` and channel buffer; `0x3D` enters request
    `IN_PROGRESS` with `frameMaxSize = 40` (quirk) and request buffer; any other
    byte is ignored.
  - If `framePosition == frameMaxSize`, treat as overrun: reset frame
    position/length and both states to `ZERO`, return without storing the byte.
  - Store the byte and increment position. At position 6: channel
    `IN_PROGRESS` and `MSG_LEN <= 40` -> `frameLength = MSG_LEN`; request
    `IN_PROGRESS` and `MSG_LEN <= 9` -> `frameLength = MSG_LEN`; otherwise reset
    position/length and both states to `ZERO`.
  - When `framePosition == frameLength`: channel `IN_PROGRESS` becomes
    `RECEIVED`; request `IN_PROGRESS` becomes `RECEIVED` and records the
    completion timestamp; then reset position=0/length=40 for the next frame.
- Frame status:
  - When channel state is `RECEIVED`, compute
    `jetiExBusCalcCRC16(frame, frame[MSG_LEN])`; `== 0` decodes 16 channels
    little-endian `>> 3` and returns `RX_FRAME_COMPLETE`; otherwise returns
    pending. The channel state always returns to `ZERO` after the check. No
    protocol failsafe bit is ever set (generic RX timeout handles loss).
  - `jetiExBusReadRaw()` returns the stored channel for `chan < channelCount`
    and 0 otherwise.
- Request mailbox: on a completed `0x3D` frame, request state is `RECEIVED` and
  the timestamp is the detection time; the request remains available until P5
  calls `jetiExbusMarkProcessed()` (after a full successful TX) or
  `jetiExbusResetRequest()` (timeout/invalid/no active value). If RX pending is
  non-zero, P5 keeps request state `RECEIVED` for the next tick; R4 does not
  silently consume or resend the request. `takeRequest()` is non-destructive
  and returns false when no active instance, request state is not `RECEIVED`,
  or a NULL output pointer was supplied.
- `rxServiceJeti()` (D25/D28):
  - Iterates open RX instances whose provider is `RX_PROVIDER_JETIEXBUS` and
    whose `rcProcessFrameFn` is installed; it never publishes channels.
  - Batch-reads all currently pending bytes from the active port via the
    project `serial_port` API, recording `nowUs = platformMicros()`. For the
    first byte of the batch it passes `gapBefore=true` only if the previous
    service call read zero bytes and
    `(uint32_t)(nowUs - lastByteReadUs) > EXBUS_MIN_FRAME_GAP_US`; otherwise it
    passes `gapBefore=false`. Subsequent bytes in the same batch pass
    `gapBefore=false` (they have no per-byte timestamps).
  - If the batch read any byte, update `lastByteReadUs = nowUs` and mark the
    last service call as byte-bearing; if it read zero bytes, mark it idle and
    do not update `lastByteReadUs`.
  - All received bytes, including echo/noise and TX-loopback bytes, are fed to
    the parser; the parser ignores non-`0x3E/0x3D` bytes at frame start. There
    is no RX commit by TX length and no echo content matching.
  - `rxProcess()` skips the JETI `rcProcessFrameFn` (single service path);
    `rxServiceJeti()` is the sole parser driver. Runtime switching to JETI
    when the `rx-jeti` slot was not registered at boot is rejected with a
    reboot-required log by FC integration.

## 5. Error handling

- Init failure: `jetiExbusRxInit(NULL, ...)` or `(..., NULL)` returns false;
  an out-of-range instance index is not accepted; no runtime callback is
  installed on failure.
- Bad header/noise: bytes that do not start `0x3E` or `0x3D` at position 0 are
  ignored and the parser resynchronises on the next valid start byte.
- Length overflow: channel `MSG_LEN > 40` or request `MSG_LEN > 9` resets frame
  position/length and both states to `ZERO`; a frame reaching `frameMaxSize`
  before completion is treated as overrun and resets the same way.
- CRC mismatch: `jetiExBusCalcCRC16() != 0` discards the channel frame, returns
  pending, clears channel state, and preserves the last decoded channel array;
  invalid requests are not promoted beyond R4 (P5 validates DATA_ID/CRC and
  resets; R4 keeps the globals/state semantics).
- Gap: strict `>1000 us` gap resets in-progress frame and request/channel
  states; exactly 1000 us does not. The D25 idle-tick heuristic may miss a
  short wire gap between two byte-bearing service calls; this is the registered
  deviation, not a resync heuristic.
- Request access: `jetiExbusTakeRequest(NULL, ...)` / `(..., NULL)` returns
  false; `jetiExbusPortId()` returns `-1` when no JETIEXBUS instance is active;
  `jetiExbusMarkProcessed()`/`jetiExbusResetRequest()` are no-ops without an
  active context.
- Single instance: `serialrx_provider_rx2=JETIEXBUS` is rejected by the
  `configFromPort` backup-invalid path with an error log; primary JETI keeps
  running single RX. No second telemetry instance is created.
- Echo/TX: no RX byte is dropped by TX length; a full TX ring or failed
  non-blocking write affects P5's state transaction (D29) only, never the RX
  parser.
- No dynamic allocation, no weak symbols, no `TARGET_*` port macros, and no
  platform UART headers in `main/rx` or `main/protocol`.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | Per context: 40 B channel frame buffer + 9 B request frame + 16 x 2 B channels + parser/request state/timestamps/port metadata (order 100 B); array of `RX_INSTANCE_MAX` (2 in host tests), no heap |
| Flash | Protocol constants/CRC and parser well under 4 KB |
| CPU | O(bytes available) per `rxServiceJeti()` call; one linear pass per byte and CRC16 over at most 40 bytes; no per-byte allocation |
| Blocking | None in the parser/service; `serial_port` reads use a zero timeout; `serialTryWrite` is P5 non-blocking; service task is 500 Hz HIGH (one slot) |
| Symbols | Strong references only; no new weak declarations |

## 7. Tests

Host test binary `test_rx_jeti` (plus integration coverage in `test_rx`,
`test_port_config`, `test_pin_plan`, `test_serial_config` and the guard test):

- CRC16 known vectors; a full valid frame yields CRC16 0; 16-channel
  byte-exact decode including ch0 and ch15, little-endian, `>>3`, lower bits
  dropped.
- 40-byte channel frame fed in a 500 Hz batched model (batches every 2 ms,
  spanning two service ticks) decodes completely; no spurious gap reset.
- Request frame `[0x3D 0x01 0x08 packetID 0x3A 0x00 CRC16]` capture,
  timestamp, state transitions; repeated `jetiExbusTakeRequest()` is
  non-destructive; `markProcessed()` and `resetRequest()` transition states.
- Gap boundary: exactly 1000 us does not reset; 1001 us resets. D25 idle-tick
  heuristic passes `gapBefore=true` only after an idle service call with a
  strict `>1000 us` elapsed interval; consecutive byte-bearing calls pass
  false; a short unobservable gap between services is asserted as the recorded
  deviation.
- Failure: invalid/bad header noise is ignored and the parser resynchronises on
  the next `0x3E`/`0x3D`; `MSG_LEN > 40` for channel and `> 9` for request
  resets state; frame overrun at `frameMaxSize` resets both states; the `0x3D`
  quirk (`frameMaxSize = 40`, header length `<= 9`) is preserved and asserted;
  CRC mismatch discards the frame and leaves the previous channels and pending
  status; truncated frames and zero-length fields do not complete frames or
  overflow buffers.
- Failure/null: `chan >= channelCount` (including 16 and 200) returns 0;
  `jetiExbusTakeRequest(NULL, ...)` and `(..., NULL)` return false;
  `jetiExbusPortId()` returns `-1` with no active instance;
  `jetiExbusRxInit(NULL, ...)` returns false; unopened or non-JETI instance
  makes `rxServiceJeti()` a no-op.
- Single-path integration: `rxProcess()` does not consume JETI RX bytes and
  does not call the JETI parser; `rxServiceJeti()` consumes them; channels are
  published only through the RX abstraction. Echo/noise bytes injected into
  RX are parsed safely and never dropped by TX length.
- Per-instance isolation: two contexts with different frame buffers do not
  cross-talk; the runtime config rejects `serialrx_provider_rx2=JETIEXBUS`
  with an error log while keeping single RX; primary JETIEXBUS is accepted with
  baud 125000, HALF_DUPLEX, two pad requests and the shared-bus open-drain
  predicate; MSP mapping value 5 and provider name round-trip are covered by
  their owning tests.
- Host `test_rx_jeti` and `test_rx` must pass; the `test_no_target_port_bindings.py`
  guard must pass with no `TARGET_*` port macro in the new sources.

## 8. Acceptance evidence

- Implemented (2026-12-28): host tests `test_rx_jeti`, `test_rx`,
  `test_port_config_FC_C6_GY87`/`test_port_config_FC_C6_NOGYRO`,
  `test_pin_plan`, `test_serial_config`, `test_msp_fc` and
  `python3 tools/tests/test_no_target_port_bindings.py` pass; full host ctest
  127/127; `FC_C6_GY87`, `FC_S3_GY87`, `FC_C6_NOGYRO` builds and `sil_core`
  pass.
- Evidence record:
  `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md` (actual
  command outputs and residual baseline failure recorded there).
- Bench evidence (missing / not verified; no "verified" claim is made): 125000
  8N1 half-duplex waveform, open-drain TX + external diode OR shared
  single-wire waveform, 500 Hz request-to-response timing, real receiver/EX Bus
  simulator request, channel decode and failsafe. Missing constraints are
  listed in the evidence record.
- Evidence records live under `docs/fc/evidence/jeti/` using the evidence
  template; see `docs/fc/evidence/README.md`.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Does the 500 Hz `rx-jeti` service meet the 3 ms request / 4 ms answer window on C6/S3 bench hardware? | 500 Hz; escalate to 1 kHz only with recorded CPU/timing and a deviation record (D28) |
| 2 | Does the LP UART sustain 125000 baud with D25 polling gaps and D29 ring-empty TxIdle? | Unverified; allowed by the runtime capability contract, bench evidence required before claims |
| 3 | Does the external diode circuit echo local TX back onto RX on both targets? | Firmware assumes neither presence nor absence of echo: all bytes enter the parser, no TX-length RX drop; bench confirms |
| 4 | `0x3D` request `frameMaxSize=40` quirk and 9-byte length check | Preserved exactly as iNav; no "fix" without a new scheme change |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| R4 | `main/protocol/jeti/jeti_exbus_protocol.c/.h`, `main/rx/rx_jetiexbus.c/.h`, `test/spec/test_rx_jeti.c` | `rx/rx.h`, `uart/serial_port.h`, `rx/rx_ibus.c` per-instance pattern, `mocks/mock_serial_platform.h` | `test_rx_jeti`, `test_rx`, `test_port_config`, `test_pin_plan`, guard | frozen; implemented (host/build); bench missing |
