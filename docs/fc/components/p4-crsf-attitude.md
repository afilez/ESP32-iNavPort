# P4 — CRSF Attitude Telemetry

Status: implemented; current contract
Layer: L4
Milestone: V5
Depends on: P3, M4, N3

## 0. Provenance

Reference tree: `tools/reference/inav/src/main` (iNav 8.0.0). The line
numbers below are that working tree, matching the citation style of the other
component documents.

| Public symbol / field | iNav 8.0.0 reference | Difference |
|---|---|---|
| `crsfBuildAttitudeFrame` | `tools/reference/inav/src/main/telemetry/crsf.c:303-310` (`crsfFrameAttitude`) | iNav reads already-quantised decidegrees from `attitude.values`; this copy reads the M4 snapshot in centidegrees. The bytes on the wire are identical. |
| 0x1E field order | `tools/reference/inav/src/main/telemetry/crsf.c:307-309` | Same order: **pitch, roll, yaw**, one big-endian int16 each in radians x 10000. The first payload field is pitch, not roll. |
| `crsfAngleRadians10000` | `tools/reference/inav/src/main/telemetry/crsf.c:292-301` (`decidegrees2Radians10000`) | Same +/-1800 decidegree wrap and same radians x 10000 scale. Internal attitude is centidegrees while iNav keeps decidegrees; the conversion is `centideg / 10` before wrapping, so the result is identical on the wire with one extra decimal of internal resolution. |
| `crsfBuildPositionFrame` | `tools/reference/inav/src/main/telemetry/crsf.c:208-220` (`crsfFrameGps`) | Same 15-byte payload and the same `(source * 36 + 50) / 100` ground-speed conversion; iNav's `gpsSol.groundSpeed` is cm/s as here. |
| 0x02 field list | `tools/reference/inav/src/main/telemetry/crsf.c:199-206` (comment) and `:213-219` (serialisation) | Same order: int32 latitude E7, int32 longitude E7, uint16 groundspeed (0.1 km/h), uint16 course (0.01 deg), uint16 altitude (metres + 1000 offset), uint8 satellites. |
| `crsfTelemWriteFn` | none | Local single-shot sink; iNav finalises every frame into its shared telemetry port instead. |
| `crsfTelemInit` | none | Local install of the sink above; no iNav counterpart. |
| `crsfTelemProcess` | `tools/reference/inav/src/main/telemetry/crsf.c:448-487` (`processCrsf` schedule) | iNav emits the frame types named by a rotating schedule mask; this copy alternates attitude and position every 100 ms behind one link-up gate. |

## 1. Purpose

Send attitude and position to the ground station over the existing CRSF
telemetry link, alongside the airspeed frame.

## 2. Responsibilities

- Build a CRSF attitude frame from the attitude snapshot.
- Build a GNSS/position frame from the fix.
- Keep the 10 Hz telemetry cadence.
- Reuse `crsf_protocol.c` framing and CRC.

## 3. Interface

`main/telemetry/crsf_telem.h`:

```c
#define CRSF_TELEMETRY_PERIOD_MS 100U

typedef int (*crsfTelemWriteFn)(const uint8_t *data, int len);

int crsfBuildAttitudeFrame(const attitudeSnapshot_t *att, uint8_t *buf,
                           int bufSize);
int crsfBuildPositionFrame(const gnssFix_t *fix, uint8_t *buf, int bufSize);
bool crsfTelemInit(crsfTelemWriteFn write);
void crsfTelemProcess(uint32_t nowMs, const attitudeSnapshot_t *att,
                      const gnssFix_t *fix, bool linkUp);
```

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution | Overflow behaviour |
|---|---|---|---|---|---|
| `att->rollCentideg` | `int32_t` centidegrees | -18000 | 18000 | 0.01 deg | M4 publishes the value wrapped to [-18000, 18000) (`main/attitude/quat.c:138-142`); a caller outside that window is still accepted and folded by the decidegree window below |
| `att->pitchCentideg` | `int32_t` centidegrees | -8999 | 8999 | 0.01 deg | clamped by M4 before publication (`main/attitude/quat.c:144-148`) |
| `att->yawCentideg` | `int32_t` centidegrees | 0 | 35999 | 0.01 deg | M4 takes the value modulo 36000 (`main/attitude/quat.c:150-153`); the conversion below still folds it to +/-180 deg |
| decidegree used by the 0x1E conversion | `int32_t` decidegrees | -1800 | 1800 | 0.1 deg | `centideg / 10` truncates toward zero, then `% 3600`; a value above +1800 subtracts 3600 and a value below -1800 adds 3600, so +1800 stays +1800 (the bound is inclusive) |
| 0x1E pitch/roll/yaw field | `int16`, radians x 10000 | -31415 | 31415 | 1e-4 rad | the +/-1800 decidegree window bounds the product to +/-31415, inside `int16`; no saturation path is needed |
| `fix->latE7` | `int32_t` E7 degrees | -900000000 | 900000000 | 1e-7 deg | inclusive window; outside it `crsfBuildPositionFrame` returns 0 and no frame is sent |
| `fix->lonE7` | `int32_t` E7 degrees | -1800000000 | 1800000000 | 1e-7 deg | as `latE7` |
| 0x02 latitude/longitude fields | `int32`, big-endian E7 | -900000000 / -1800000000 | 900000000 / 1800000000 | 1e-7 deg | carried as `int32` into the frame, so no narrowing |
| 0x02 groundspeed field | `uint16`, 0.1 km/h | 0 | 65535 | 0.1 km/h | `speedCms <= 0` maps to 0; otherwise `(cm/s * 36 + 50) / 100`, and inputs of 182044 cm/s or more saturate at 65535 |
| `fix->courseCdeg` / 0x02 course field | `int32_t` cdeg / `uint16` 0.01 deg | 0 | 35999 | 0.01 deg | `% 36000` with a negative correction; 36000 wraps to 0 and -1 to 35999 |
| 0x02 altitude field | `uint16`, metres + 1000 offset | 0 (-1000 m) | 65535 (64535 m) | 1 m | `altMm / 1000 + 1000` saturated to 0..65535; `altMm <= -1000000` clamps to -1000 m and `altMm >= 64536000` clamps to 64535 m; sub-metre negatives truncate toward zero |
| `fix->satellites` | `uint8` | 0 | 255 | 1 | copied as-is |
| 0x1E frame length / total frame | `uint8` length byte / bytes | 8 / 10 | 8 / 10 | 1 byte | the length byte counts type + payload + CRC; a `bufSize` below 10 returns 0 and no frame is sent |
| 0x02 frame length / total frame | `uint8` length byte / bytes | 17 / 19 | 17 / 19 | 1 byte | the length byte counts type + 15 payload bytes + CRC; a `bufSize` below 19 returns 0 and no frame is sent |
| `CRSF_TELEMETRY_PERIOD_MS` | `uint32` ms | 100 | 100 | 1 ms | fixed 10 Hz alternation; no runtime arithmetic and no wrap |

## 4. Behaviour

- Attitude frame: CRSF 0x1E with pitch, roll and yaw in that order, each an
  `int16` big-endian in radians x 10000, wrapped to +/-180 deg.
- Position frame: CRSF 0x02 GPS with latitude/longitude in E7 degrees,
  groundspeed in 0.1 km/h, course in 0.01 deg, altitude in metres with a
  +1000 offset, and the satellite count.
- Frames are only sent when the source is valid and the RC link is up.
- The existing 0x0A airspeed frame keeps its slot.
- Cadence: one frame per 100 ms, alternating attitude and position.

## 5. Error handling

- Invalid snapshot: skip the frame, keep the airspeed frame.
- Buffer too small: return 0, do not send.
- CRC is computed by the existing helper.

## 6. Resource budget

| Item | Value |
|---|---|
| Flash | < 2 KB |
| RAM | 64 B frame buffer |
| UART duty | negligible at 10 Hz |

## 7. Tests

- `test_crsf_telem`: byte-exact frames for known attitude and fix.
- `test_crsf_telem` boundaries: +/-1800 decidegree wrap, zero, the 3599
  centidegree rounding step, exact +/-90 deg / +/-180 deg, groundspeed zero
  and saturation, course 35999 and 36000, altitude -1000 m and a positive
  value, and satellites 0 and 255.
- Host tool decodes 0x1E and 0x02; `--once` exits successfully on any of the
  three telemetry frame types.
- Invalid source suppresses the frame.
- Failure: NULL `att`, NULL `fix` or NULL `buf` returns 0 and sends no frame;
  `valid == false` returns 0 bytes.
- Failure: a `bufSize` of 9 (one byte short of the 10-byte 0x1E frame) returns
  0; no truncated frame is emitted and the airspeed slot is unaffected.
- Failure: an out-of-range fix (`|latE7| > 900000000`) suppresses the position
  frame while the attitude frame still sends.

## 8. Acceptance evidence

Test output and a `tools/crsf_host` capture showing attitude and position.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Frame type for attitude | resolved: 0x1E (`CRSF_FRAMETYPE_ATTITUDE`), see §0 |
| 2 | Whether to interleave or send both per tick | resolved: alternate one frame per 100 ms tick |
| 3 | Position frame type and field widths (frame length, altitude and ground-speed encoding) | resolved: 0x02 GPS, 19-byte frame, altitude metres + 1000 saturated to 0..65535, groundspeed 0.1 km/h saturated to 65535; see §3.1 |
