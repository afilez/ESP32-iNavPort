# RX SBUS Parser

Status: implemented; host tests pass. Integrated into the runtime RX path via
`main/rx/rx_sbus.c`; board/HIL revalidation remains pending.
Layer: L1 protocol driver
Milestone: R67/R68
Depends on: r66 four-UART model

## 1. Purpose

Decode an SBUS serial-receiver stream into 16 PWM-width channels plus link
flags, independently of the UART driver. The parser consumes bytes and a caller
supplied millisecond timestamp only.

Reference: `tools/reference/inav/src/main/rx/sbus.c`, `tools/reference/inav/src/main/rx/sbus_channels.c` and
`tools/reference/inav/src/main/rx/sbus_channels.h` in the local iNav 8.0.0 tree.

## 2. Responsibilities

- Accumulate a 25-byte frame from a byte stream.
- Validate the `0x0F` start byte and the SBUS/SBUS2 footer set.
- Unpack 16 channels of 11 bits, LSB first.
- Scale raw values with the iNav safe-value formula and clamp to 1000..2000 us.
- Publish frame-lost (flag bit 2) and failsafe (flag bit 3) state.
- Keep valid-frame, frame-error, failsafe-frame, lost-frame and resync counters.
- Preserve the previous channel array when a frame is rejected.
- Resynchronise without losing a later `0x0F` inside a corrupted candidate.

The module does not initialise a UART, invert a line, bind a target or call
`main/rx`.

## 3. Interface

`main/protocol/sbus/sbus.h`:

```c
typedef struct {
    uint16_t channels[SBUS_CHANNEL_COUNT];
    uint8_t flags;
    bool valid;
    bool failsafe;
    bool frameLost;
} sbusFrame_t;

typedef struct {
    uint32_t validFrames;
    uint32_t frameErrors;
    uint32_t failsafeFrames;
    uint32_t lostFrames;
    uint32_t resyncs;
} sbusStats_t;
```

| Function | Behaviour |
|---|---|
| `void sbusInit(void)` | Reset parser, channels, flags and counters |
| `void sbusPushByte(uint8_t byte, uint32_t nowMs)` | Feed one byte; `nowMs` stamps a completed frame |
| `bool sbusParseFrame(const uint8_t *frame, sbusFrame_t *out)` | Pure whole-frame helper; parser state untouched |
| `uint16_t sbusRawToUs(uint16_t raw)` | iNav scaling plus 1000..2000 clamp |
| `const uint16_t *sbusGetChannels(void)` | Last accepted 16-channel array |
| `uint16_t sbusGetChannel(uint8_t index)` | One channel; out-of-range index returns 0 |
| `bool sbusHasFrame(void)` | At least one accepted frame exists |
| `bool sbusIsValid(void)` | Last accepted frame is not a failsafe frame |
| `bool sbusIsFailsafe(void)` | Last accepted frame carries flag bit 3 |
| `bool sbusIsFrameLost(void)` | Last accepted frame carries flag bit 2 |
| `uint32_t sbusGetLastFrameMs(void)` | Timestamp of the last accepted frame |
| `uint32_t sbusGetLastFrameAgeMs(uint32_t nowMs)` | Wrap-safe age; `UINT32_MAX` before the first frame |
| `bool sbusIsTimedOut(uint32_t nowMs)` | No frame, or age > `SBUS_FRAME_TIMEOUT_MS` |
| `void sbusGetStats(sbusStats_t *out)` | Copy the diagnostic counters |

`validFrames` counts frames with accepted delimiters, including frames that
also set failsafe or frame-lost. `resyncs` counts frame-boundary recovery
events: a discarded noise run before a start byte, or a rejected candidate that
triggered a rescan.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| Frame length | `uint8_t` | 25 | 25 | 1 byte | short input never publishes; fixed buffer |
| Start byte | `uint8_t` | 0x0F | 0x0F | — | any other byte is discarded while idle |
| Raw channel | `uint16_t` (11 used bits) | 0 | 2047 | 1 LSB | masked with `0x7FF` |
| Scaling clamp | `uint32_t` | 173 | 1812 | 1 LSB | values below/above clamp to the endpoint |
| Channel output | `uint16_t` | 1000 | 2000 | 1 us | final clamp after the iNav formula |
| Flags byte | `uint8_t` | 0 | 255 | 1 bit | bits 0/1 ignored; bits 2/3 exported |
| Last-frame stamp | `uint32_t` | 0 | 4294967295 | 1 ms | wraps; age uses unsigned subtraction |
| Timeout | `uint32_t` (macro) | 1 | 4294967295 | 1 ms | default 100 ms; `SBUS_FRAME_TIMEOUT_MS` overridable |
| Counters | `uint32_t` | 0 | 4294967295 | 1 event | wrap modulo 2^32; diagnostic only |
| Frame buffer | `uint8_t[25]` | — | — | 1 byte | static; no heap |

## 4. Behaviour

Frame layout, 25 bytes, no checksum beyond delimiters and flags:

| Offset | Size | Content |
|---|---|---|
| 0 | 1 | Start byte `0x0F` |
| 1..22 | 22 | 16 channels x 11 bits, LSB first |
| 23 | 1 | Flags |
| 24 | 1 | Footer |

Flags: bit 0 channel 17 and bit 1 channel 18 are ignored; bit 2 is frame lost;
bit 3 is failsafe. Accepted footers are `0x00` (classic SBUS) and the iNav 8.0.0
SBUS2 telemetry markers `0x04`, `0x14`, `0x24`, `0x34`.

Channel scaling uses iNav 8.0.0 `sbusDecodeChannelValue(value, true)`:

```text
us = (5 * clamp(raw, 173, 1812) / 8) + 880
```

The native safe endpoints are 173 -> 988 us, 993 -> 1500 us and
1812 -> 2012 us. This parser then clamps to 1000..2000 us:

| Raw input | iNav safe result | Published us |
|---|---|---|
| 0..192 | 880..1000 | 1000 |
| 193 | 1000 | 1000 |
| 993 | 1500 | 1500 |
| 1772 | 1987 | 1987 |
| 1791 | 1999 | 1999 |
| 1792..2047 | 2000..2159 | 2000 |

The constants come from iNav's commented OpenTX-ppmus linear fit. Some
receivers emit 172..1811 rather than 173..1812; endpoints saturate at
1000/2000 us.

A failsafe frame is structurally valid, so its channel data is published
(matching iNav) while `sbusIsValid()` reports false. A frame-lost frame keeps
`valid` true and sets the lost flag.

## 5. Error handling

- Idle: discard bytes until `0x0F`; a non-empty discarded run counts as one
  resync when the next start arrives.
- Complete candidate with a bad start/footer: increment `frameErrors`, keep the
  previous channels unchanged, clear `valid`, and rescan bytes 1..24 for the
  next `0x0F`. Bytes after that start are retained, so a truncated or corrupted
  frame does not swallow the next frame's start.
- No later `0x0F` in the candidate: return to idle.
- Short frame: never completes, so no channel update and no frame counter.
- No accepted frame, or age over `SBUS_FRAME_TIMEOUT_MS`: `sbusIsTimedOut()`
  returns true. This is a parser health threshold, not a flight failsafe timer.
- A bad frame never partially updates the published channel array.

## 6. Resource budget

- Static state: 25-byte frame buffer, one `sbusFrame_t`, one `sbusStats_t`, a
  few booleans and counters.
- No heap, no floating point, no UART or platform-clock dependency.
- Per-byte work is bounded: append, and on a completed/failed frame a bounded
  25-byte scan.
- RAM cost is independent of the number of channels/frames.

## 7. Tests

`test/spec/test_sbus.c`, executable `sbus_parser_tests` (19 tests):

| Test | Coverage |
|---|---|
| `test_all_channels_min` | All 16 channels at raw 173 -> 1000 us |
| `test_all_channels_center` | All 16 channels at raw 993 -> 1500 us |
| `test_all_channels_max` | All 16 channels at raw 1812 -> 2000 us |
| `test_known_bit_packing` | 16 distinct raw values across byte/bit boundaries |
| `test_raw_scaling_clamps` | Invalid/low/high raw clamps and formula endpoints |
| `test_failsafe_flag` | Bit 3: channels update, `valid` false, counter |
| `test_frame_lost_flag` | Bit 2: channels update, `valid` true, counter |
| `test_bad_footer_keeps_previous_channels` | Invalid frame does not update channels |
| `test_bad_start_is_rejected_by_whole_frame_parser` | Helper rejects a wrong start byte |
| `test_bad_start_byte_stream_is_ignored` | Byte path never publishes a wrong-start frame |
| `test_short_frame_publishes_nothing` | Truncated input, timeout before first frame |
| `test_byte_by_byte_frame` | 25 single-byte pushes publish only on the last byte |
| `test_garbage_then_frame_resyncs` | Leading noise, one resync, clean frame |
| `test_truncated_frame_preserves_next_start` | Rejected candidate recovers the next `0x0F` |
| `test_timeout_and_age` | Age values, 100 ms boundary and timeout |
| `test_timeout_wraps` | 32-bit millisecond wrap |
| `test_whole_frame_helper` | Valid/invalid frames, flags and untouched output |
| `test_footer_set` | Five accepted footers, two rejected |
| `test_stats_and_init_reset` | All counters, then `sbusInit` reset |

The failure-focused cases are the bad start/footer, short-frame, garbage,
truncated-frame and timeout tests.

## 8. Acceptance evidence

- `sbus_parser_tests`: 19 tests, 0 failures.
- Full host ctest in the task copy: 62/62 tests pass (base 61).
- `tools/check_fixed.sh`: OK.
- Build: host build is warning-free with `-Wall -Wextra -Werror` on the parser
  test target.
- Hardware: not tested. No UART, inversion or target binding is part of this
  component.

## 9. Open questions

- r68 must confirm the C6 HP UART RX inversion and 8E2 framing on the bench.
- The iNav 173..1812 fit versus receivers that emit 172..1811 is handled by
  endpoint clamping; no per-receiver calibration is planned.
- The footer set follows iNav 8.0.0. A receiver using an unlisted SBUS2 marker
  would be rejected until the set is extended.
- The 100 ms parser timeout is a health threshold; the flight failsafe remains
  in the RC/output layer.
