# P5 — Jeti Ex Telemetry Responder

Status: implemented; host tests and target builds verified, bench items unverified (bench evidence missing; see `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md`)
Layer: L4
Milestone: V5
Depends on: R4 (JETIEXBUS request mailbox and active port id), H4 (`serialRxPending`, `serialTxIdle`, `serialTryWrite`), C1 (`report_cell_voltage` parameter and `paramBind`), S4 (sensor health / baro / IMU / mag), M4 (attitude snapshot), N3 (GNSS solution and position), N4 (waypoint home distance/bearing), O2 (`mixerGetRequiredMotorOutputs`), plus the battery, ESC and runtime-state getters listed in §4
Target design: `docs/fc/jeti-exbus-telemetry-design.md` §1.2, §3, §4.2, §5.2-§5.4, §10.1
Implementation: `main/telemetry/jeti_telem.c/.h`

## 0. Provenance

This responder ports iNav 8.0.0 `tools/reference/inav/src/main/telemetry/jetiexbus.c` (and the
public names from `tools/reference/inav/src/main/telemetry/jetiexbus.h` where applicable).
The 24-entry sensor table, label strings, units, types, decimal masks and
encoding math are ported byte-for-byte. Shared EX Bus constants and both CRC
helpers live in the R4 protocol module `main/protocol/jeti/jeti_exbus_protocol.c/.h`
(one implementation; not duplicated here). Every public symbol in §3 is listed
below; `CUSTOM` rows cite the D23-D30 decision in
`docs/fc/03-interface-and-acceptance.md` §4.

| Public symbol | iNav reference (path:line) | Difference |
|---|---|---|
| `JETI_EX_SENSOR_COUNT` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:184` (`ARRAYLEN(jetiExSensors)`) | `rename` to a public macro; value 24 (indices 0..23: 2 `EX_TYPE_DES` + 22 value items) |
| `DECIMAL_MASK` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:120` | same (`decimals << 5`) |
| `EX_TYPE_6b` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:95` | same (0, 1 wire byte) |
| `EX_TYPE_14b` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:96` | same (1, 2 wire bytes) |
| `EX_TYPE_22b` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:97` | same (4, 3 wire bytes) |
| `EX_TYPE_DT` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:98` | same (5, 3 wire bytes) |
| `EX_TYPE_30b` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:99` | same (8, 4 wire bytes) |
| `EX_TYPE_GPS` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:100` | same (9, 4 wire bytes; special GPS format) |
| `EX_TYPE_DES` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:101` | same (255, description-only; never a value item) |
| `jetiExSensor_t` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:113-118` (`exBusSensor_t`) | `rename`; same four fields and order (`label`, `unit`, `exDataType`, `decimals`) |
| `jetiExSensor_t.label` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:114` | same |
| `jetiExSensor_t.unit` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:115` | same |
| `jetiExSensor_t.exDataType` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:116` | same |
| `jetiExSensor_t.decimals` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:117` | same |
| `jetiExSensors` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:124-149` | same 24 entries, order, labels (`"INAV D1"`, `"INAV D2"`), units, types and decimal masks |
| `jetiTelemContext_t` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:186-189,508-509,548-550` | `CUSTOM`; D28/D30, one explicit single-instance context replaces file-scope per-field statics; one static instance in `jeti_telem.c` |
| `jetiTelemInit` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:235-287` (`initJetiExBusTelemetry`) | `rename`; D28/D30, the only reset/init API; rebuilds the template, enable table and description/value state, including the D26 no-value sentinel |
| `jetiTelemProcess` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:506-544` (`handleJetiExBusTelemetry`) | `rename`; D28/D29/D30, 500 Hz service entry; feature gate/lazy init, R4 request mailbox, non-blocking `serialTryWrite` transactional write and `serialTxIdle` completion |
| `getSensorValue` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:321-428` | same name; project data sources per §4 table; Trip Distance returns 0 per D26; no-source items return 0 |
| `calcGpsDDMMmmm` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:305-318` | same name, formula and flags (`GPS_DEGREES_DIVIDER`, `0x2000`, `0x4000`) |
| `createExTelemetryTextMessage` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:289-303` | same name; same message layout, CRC8 via shared `calcCRC8` |
| `createExTelemetryValueMessage` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:443-486` | same name and byte layout; 15-item grouping and `EXTEL_MAX_PAYLOAD` truncation preserved |
| `createExBusMessage` | `tools/reference/inav/src/main/telemetry/jetiexbus.c:488-499` | same name; `SUBLEN`, `MSG_LEN` and CRC16 little-endian exactly as iNav |
| `report_cell_voltage` | `tools/reference/inav/src/main/fc/settings.yaml:3251-3254` | same iNav parameter name; D27 MIRROR (default OFF, 0..1), bound to a context RAM field via `paramBind()` in `jetiTelemInit()` and read from that field per value message (no runtime `paramGet()`) |
| `rxServiceJeti` | `tools/reference/inav/src/main/rx/jetiexbus.c:155-235` | `CUSTOM`; D25/D28, R4-owned 500 Hz service called before `jetiTelemProcess()`; P5 does not drive the parser |
| `serialRxPending` | `tools/reference/inav/src/main/drivers/serial.h:112` (`serialRxBytesWaiting`) | `CUSTOM`; D29/design §5.4, H4 query returning currently readable bytes (0 for closed/unknown) |
| `serialTxIdle` | `tools/reference/inav/src/main/drivers/serial.h:119` (`isSerialTransmitBufferEmpty`) | `CUSTOM`; D29, H4 query; HP uses non-blocking `uart_wait_tx_done(..., 0)`, LP uses ring-empty, differing from iNav software TX-ring-empty (registered safety deviation) |
| `serialTryWrite` | `tools/reference/inav/src/main/drivers/serial.h:114` (`serialWriteBuf`) | `CUSTOM`; D29, existing local whole-frame non-blocking write returning full length or 0; P5 commits state only on full length |

## 1. Purpose

P5 is the Ex Telemetry responder for the JETIEXBUS link. It consumes a `0x3D`
EX Telemetry request captured by R4 on the same 125000-baud half-duplex serial
receiver port, sends the 255-request description phase and subsequent
multi-sensor value messages, and returns the link to RX when the platform
reports TX idle. It does not own a serial port, a serial function bit, the RX
parser, the scheduler slot or any target pin. Ex Telemetry is paired with the
`JETIEXBUS` RX provider (D23); it is not a `bridge/*` module and not part of
the 100 Hz `telemetry` slot.

Layer gate: L4 (Configurator/SIL and integration acceptance; host encoder and
state-machine tests plus the target build gates).

## 2. Responsibilities

Owned:

- One explicit single-instance telemetry context `jetiTelemContext_t` in
  `main/telemetry/jeti_telem.c`: Ex Bus reply template, transmit/receive
  transceiver state, sensor enable bitmask, `firstActiveSensor`/no-value
  sentinel, `hasActiveValueSensor`, `sensorDescriptionCounter`, `requestLoop`,
  `allSensorsActive`, current `item`, and the `initialized` flag. There is no
  second instance and no file-scope per-field cross-protocol globals;
  `jetiTelemInit()` resets the context (D28).
- Initialization per iNav `initJetiExBusTelemetry()`: Ex Bus reply header
  (`0x3B`, `0x01`, DATA_ID `0x3A`) and Ex Telemetry header (`0x9F`, USN
  `0x1E, 0xA4`, LSN `0x00, 0x00`, reserved `0x00`); enable mask rules exactly
  as §4; GPS enable/disable; first active value/no-value sentinel.
- Encoding exactly as iNav: the 24-entry sensor table (2 `EX_TYPE_DES` at
  indices 0 and 16, 22 value items 1..15 and 17..23); device description text
  messages; value messages (little-endian int22, last-byte mask
  `(value & 0x9F) | (decimals << 5)`, `EX_TYPE_GPS` raw 4-byte special);
  GPS coordinate compression `calcGpsDDMMmmm()`; Ex Bus wrapper with
  `SUBLEN = (type & 0x3F) + 2`, `MSG_LEN = EXBUS_OVERHEAD + SUBLEN`, CRC16 low
  byte first; single shared `calcCRC8()` from `jeti_exbus_protocol.h`.
- Preserved reference quirks: 255 description requests (`requestLoop` and
  `sensorDescriptionCounter` start at `0xFF`), `"INAV D1"`/`"INAV D2"` labels,
  15 sensors per description group, `EXTEL_MAX_PAYLOAD` truncation, GPS
  disable at the end of the 255-loop and re-enable on GPS communication or
  estimated fix.
- Request/answer state machine (D26/D29): validate the R4 mailbox request
  (DATA_ID `0x3A`, CRC16 zero, `timeDiff > 3000` drops), require
  `serialRxPending(port) == 0`, build the response into a temporary state copy,
  write it with non-blocking `serialTryWrite()`; only a full-length return
  commits state and marks the request `PROCESSED`; zero returns keep old
  encoder state and request `RECEIVED` for retry within the 3000 us window;
  wait for `serialTxIdle(port)` before returning to RX and clearing the request
  to `ZERO`.
- D26 no-active-value boundary: `hasActiveValueSensor` predicate, value-phase
  recovery check before encoding, no value write / no `jetiExSensors[0]`
  indexing when false, request `RECEIVED` to `ZERO`, stay in RX; GPS-only
  recovery after description must work.
- D27 `report_cell_voltage` RAM-bound in `jetiTelemInit()` (`paramBind()`; value path reads only the context field); D30 feature toggle
  gate/clear/lazy init; D28 single init API and boot/runtime apply ordering;
  D29 transactional write and `serialTxIdle` completion semantics.
- Data mapping for every value item per §4; no-source items write 0; Trip
  Distance writes 0 (D26); no float/double.

Not owned:

- RX parser, request frame capture/timestamp/state storage and port id lookup
  (R4).
- Serial platform queries and writes (`serialRxPending`/`serialTxIdle`/
  `serialTryWrite` in H4); port/provider configuration and `report_cell_voltage`
  table/storage version (C1/Task 5).
- `rx-jeti` scheduler registration, reboot-required rejection, `batteryInit()`
  ordering and `serialRuntimeApply()` (FC integration, Task 9).
- Open-drain shared-bus electrical configuration and pin requests (H4/C1/R1).

## 3. Interface

`main/telemetry/jeti_telem.h`:

```c
#define JETI_EX_SENSOR_COUNT 24
#define DECIMAL_MASK(decimals) ((uint8_t)((decimals) << 5))

typedef enum {
    EX_TYPE_6b  = 0,
    EX_TYPE_14b = 1,
    EX_TYPE_22b = 4,
    EX_TYPE_DT  = 5,
    EX_TYPE_30b = 8,
    EX_TYPE_GPS = 9,
    EX_TYPE_DES = 255
} exDataType_e;

typedef struct {
    const char *label;
    const char *unit;
    uint8_t exDataType;
    uint8_t decimals;
} jetiExSensor_t;

extern const jetiExSensor_t jetiExSensors[JETI_EX_SENSOR_COUNT];

void jetiTelemInit(void);
void jetiTelemProcess(void);

int32_t getSensorValue(uint8_t sensor);
uint32_t calcGpsDDMMmmm(int32_t value, bool isLong);
void createExTelemetryTextMessage(uint8_t *exMessage, uint8_t messageID,
                                  const jetiExSensor_t *sensor);
uint8_t createExTelemetryValueMessage(uint8_t *exMessage, uint8_t item);
void createExBusMessage(uint8_t *exBusMessage, uint8_t *exMessage,
                        uint8_t packetID);
```

Required interfaces owned by other components (called by P5, not declared by
`jeti_telem.h`):

| Interface | Owner | Contract used by P5 |
|---|---|---|
| `rxServiceJeti()` | R4 | Driven by the `rx-jeti` slot immediately before `jetiTelemProcess()`; P5 never drives the RX parser |
| `jetiExbusPortId()` / request mailbox API | R4 | Active JETIEXBUS RX identifier and non-destructive request take/mark/reset |
| `uint32_t serialRxPending(uint8_t identifier)` | H4 | Real pending RX bytes; 0 means clear to answer, non-zero keeps `RECEIVED` for retry |
| `bool serialTxIdle(uint8_t identifier)` | H4 | HP: non-blocking TX-done; LP: TX-ring-empty (not last bit on wire); closed/unknown false |
| `int serialTryWrite(uint8_t identifier, const uint8_t *data, int len)` | H4 | Whole-frame non-blocking write; returns `len` only when accepted, 0 leaves no partial frame |

Single-instance context: the module-private `jetiTelemContext_t` is held as one
static instance `s_telem` in `jeti_telem.c`. It holds the Ex Bus/Ex telemetry
frame buffer, `exBusTransceiveState` (`ZERO`/`RX_READY`/`RX`/`IS_TX_COMPLETED`/
`TX`), `exSensorEnabled` bitmask, `firstActiveSensor`, `hasActiveValueSensor`,
`requestLoop`, `sensorDescriptionCounter`, `allSensorsActive`, `item`,
`initialized`, `reportCellVoltage` (the RAM field bound to C1
`report_cell_voltage` by `jetiTelemInit()`), and the cached enable data.
`jetiTelemInit()` is the only function that resets and rebuilds this context;
there is no second reset API (D28) and no dynamic allocation.

### 3.1 Numeric ranges

| Parameter | Type | Min | Max | Resolution / unit | Boundary / overflow behaviour |
|---|---|---|---|---|---|
| `JETI_EX_SENSOR_COUNT` | constant | 24 | 24 | entries | indices 0..23; index 0 and 16 are `EX_TYPE_DES`, 22 indices are value items |
| `jetiExSensors[].label` / `.unit` | NUL-terminated strings | — | `EXTEL_MAX_PAYLOAD` constrained | bytes | copied verbatim; label length/unit length are packed as `(labelLength << 3) + unitLength` in the text message; `"INAV D1"`/`"INAV D2"` are description entries |
| `DECIMAL_MASK(decimals)` | macro | 0 | 3 | 2 bits at bits 6..5 | `decimals << 5`; stored in the last value byte; decimals 0, 1, 2 or 3 |
| `EX_TYPE_6b` value | int6 | -31 | 31 | raw | 1 wire byte; generic type length table entry |
| `EX_TYPE_14b` value | int14 | -8191 | 8191 | raw | 2 wire bytes |
| `EX_TYPE_22b` value | int22 | -2097151 | 2097151 | raw | 3 wire bytes, low byte first; last byte `(value & 0x9F) | decimals`; inactive/no-source value 0 |
| `EX_TYPE_DT` value | special | — | — | 3 wire bytes | table entry only; no sensor in the 24-item table uses it |
| `EX_TYPE_30b` value | int30 | -536870911 | 536870911 | raw | 4 wire bytes; table entry only |
| `EX_TYPE_GPS` value | special 4-byte | -180 / -90 | +180 / +90 | degrees E7 input | `GPS_DEGREES_DIVIDER = 10000000`; longitude flag `0x2000`, negative flag `0x4000`; minutes `(abs - deg*10000000) * 6 / 1000`; 0..59999 minutes; wire value stored raw with no `0x9F` mask |
| `EXTEL_MAX_LEN` | constant | 26 | 26 | bytes | maximum Ex Telemetry message length; `EXTEL_OVERHEAD = 8` (sync 1 + header 6 + CRC 1) |
| `EXTEL_MAX_PAYLOAD` | constant | 18 | 18 | bytes | `EXTEL_MAX_LEN - EXTEL_OVERHEAD`; value builder stops before exceeding payload |
| `EXBUS_MAX_REQUEST_BUFFER_SIZE` | constant | 34 | 34 | bytes | `EXBUS_OVERHEAD (8) + EXTEL_MAX_LEN (26)`; full reply frame buffer is 40 bytes |
| `EXBUS_MAX_CHANNEL_FRAME_SIZE` / `EXBUS_MAX_REQUEST_FRAME_SIZE` | constants | 40 / 9 | 40 / 9 | bytes | request frame passed to P5 is the R4 9-byte buffer; standard request 8 bytes; reply `MSG_LEN <= 34` |
| Devices per description message | count | 1 | 15 | sensors | a new header (`INAV D2`, index 16) separates device IDs 0 and 1; group by `(item & 0xF0) + 0x10`; 15 sensors maximum |
| Description phase quirk | requests | 255 | 255 | requests | `requestLoop` and `sensorDescriptionCounter` start `0xFF`; 255 text messages are sent before the first value message; at `requestLoop == 0` GPS is disabled when `feature(FEATURE_GPS)` is true and `allSensorsActive = false` |
| Request answer window | `timeDiff` | 0 | 3000 | us | `timeDiff = now - requestTime`; `> 3000` drops (reset request, increment debug lost counter); exactly 3000 is still accepted; code comment targets answer within 4 ms |
| Service cadence | `rx-jeti` slot | 500 | 500 (1 kHz only after bench evidence) | Hz | 2000 us period; `jetiTelemProcess()` runs after `rxServiceJeti()` on every slot while JETI is active |
| `serialTryWrite` result | int | 0 | frame length (`MSG_LEN`, max 34) | bytes | only `== MSG_LEN` commits; 0 keeps state/request for retry; partial frames never leave the encoder |
| `report_cell_voltage` | bool/U8 | 0 | 1 | — | default 0 (OFF); registered range 0..1; bound via `paramBind()` to `jetiTelemContext_t.reportCellVoltage` in `jetiTelemInit()`; value messages read only that RAM field (no `paramGet()`/string scan) |
| Trip Distance (index 23) | output value | 0 | 0 | 0.1 m (wire) | D26: output 0 because no total-travel source exists |
| Voltage | output value | 0 | 2097151 (int22) | 0.01 V | `report_cell_voltage ? getBatteryAverageCellVoltage() : getBatteryVoltage()`; no source 0 |
| Current | output value | 0 | 2097151 (int22) | 0.01 A | `getAmperage()`; no source 0 |
| Altitude / GPS Altitude | output value | -2097151 | 2097151 (int22) | 0.01 m (1 cm) | `positionGet()->altMm / 10`; no position 0 |
| Capacity | output value | 0 | 2097151 (int22) | mAh | `getMAhDrawn()`; no source 0 |
| Power | output value | 0 | 2097151 (int22) | W | `(getBatteryVoltage() * getAmperage() / 10000)` in int32; no source 0 |
| Roll / Pitch / Heading | output value | -1800 / -900 / 0 | 1800 / 900 / 3599 | 0.1 deg | `attitudeSnapshot.*Centideg / 10`; no attitude 0 |
| Vario | output value | -2097151 | 2097151 (int22) | 0.01 m/s | `altEstimatorGet()->climbCms / Q16_ONE`; no estimate 0 |
| GPS Sats | output value | 0 | 255 (uint8 source) | count | `fix.satellites`; no fix 0 |
| GPS Speed | output value | 0 | 2097151 (int22) | 0.01 m/s | `fix.speedCms`; no fix 0 |
| GPS H-Distance | output value | 0 | 2097151 (int22) | m | `waypointDistanceCm(pos, home) / 100`; guard position/home valid; no source 0 |
| GPS H-Direction | output value | 0 | 359 | 1 deg source (wire decimals=1) | `waypointBearingCdeg(pos, home) / 100`; guard position/home valid; no source 0 |
| GPS Heading | output value | 0 | 3599 | 0.1 deg | `fix.courseCdeg / 10`; no fix 0 |
| G-Force X/Y/Z | output value | -16000 | 16000 | 0.001 g (milli-g) | `attitudeGetPreparedImu()->ax/ay/az * 1000 / 2048`; ±16 g scale; no IMU 0 |
| RPM | output value | 0 | 2097151 (int22) | rpm | `escSensorGetData()` only if `dataAge <= ESC_DATA_MAX_AGE`, else 0; no ESC 0 |
| Value int22 effective range | int32 to wire | -2097151 | 2097151 | raw | iNav `EX_TYPE_22b` comment range; encoder writes low 3 bytes with last-byte mask `(value & 0x9F) | decimals` |

Sensor table (exact iNav table; unit/type/decimals copied from
`tools/reference/inav/src/main/telemetry/jetiexbus.c:124-149`):

| Idx | Label | Unit | Type | Decimals | Project value unit / range |
|---|---|---|---|---|---|
| 0 | `INAV D1` | `""` | `EX_TYPE_DES` | 0 | description only |
| 1 | `Voltage` | `V` | `EX_TYPE_22b` | 2 (0.01 V) | battery average |
| 2 | `Current` | `A` | `EX_TYPE_22b` | 2 (0.01 A) | amperage |
| 3 | `Altitude` | `m` | `EX_TYPE_22b` | 2 (0.01 m) | position altMm / 10 |
| 4 | `Capacity` | `mAh` | `EX_TYPE_22b` | 0 | mAh drawn |
| 5 | `Power` | `W` | `EX_TYPE_22b` | 0 | V * A / 10000 |
| 6 | `Roll angle` | `\xB0` (degree) | `EX_TYPE_22b` | 1 (0.1 deg) | attitude roll centideg / 10 |
| 7 | `Pitch angle` | `\xB0` | `EX_TYPE_22b` | 1 (0.1 deg) | attitude pitch centideg / 10 |
| 8 | `Heading` | `\xB0` | `EX_TYPE_22b` | 1 (0.1 deg) | attitude yaw centideg / 10 |
| 9 | `Vario` | `m/s` | `EX_TYPE_22b` | 2 (0.01 m/s) | climbCms / Q16_ONE |
| 10 | `GPS Sats` | `""` | `EX_TYPE_22b` | 0 | fix.satellites |
| 11 | `GPS Long` | `""` | `EX_TYPE_GPS` | 0 | calcGpsDDMMmmm(fix.lonE7, true) |
| 12 | `GPS Lat` | `""` | `EX_TYPE_GPS` | 0 | calcGpsDDMMmmm(fix.latE7, false) |
| 13 | `GPS Speed` | `m/s` | `EX_TYPE_22b` | 2 (0.01 m/s) | fix.speedCms |
| 14 | `GPS H-Distance` | `m` | `EX_TYPE_22b` | 0 | home distance cm / 100 |
| 15 | `GPS H-Direction` | `\xB0` | `EX_TYPE_22b` | 1 (0.1 deg) | home bearing cdeg / 100 |
| 16 | `INAV D2` | `""` | `EX_TYPE_DES` | 0 | description only |
| 17 | `GPS Heading` | `\xB0` | `EX_TYPE_22b` | 1 (0.1 deg) | fix.courseCdeg / 10 |
| 18 | `GPS Altitude` | `m` | `EX_TYPE_22b` | 2 (0.01 m) | position altMm / 10 |
| 19 | `G-Force X` | `""` | `EX_TYPE_22b` | 3 (0.001 g) | prepared Imu ax * 1000 / 2048 |
| 20 | `G-Force Y` | `""` | `EX_TYPE_22b` | 3 (0.001 g) | prepared Imu ay * 1000 / 2048 |
| 21 | `G-Force Z` | `""` | `EX_TYPE_22b` | 3 (0.001 g) | prepared Imu az * 1000 / 2048 |
| 22 | `RPM` | `""` | `EX_TYPE_22b` | 0 | ESC rpm if fresh, else 0 |
| 23 | `Trip Distance` | `m` | `EX_TYPE_22b` | 1 (0.1 m) | 0 (D26) |

## 4. Behaviour

- **Init (`jetiTelemInit`, D28/D30):**
  - Reply template bytes: `jetiExBusTelemetryFrame[EXBUS_HEADER_SYNC] = 0x3B`,
    `[EXBUS_HEADER_REQ] = 0x01`, `[EXBUS_HEADER_DATA_ID] = 0x3A` (i.e. offsets
    0, 1, 4); Ex Telemetry subheader starts at `EXBUS_HEADER_DATA` (offset 6):
    sync `0x9F`, USN bytes `0x1E, 0xA4`, LSN bytes `0x00, 0x00`, reserved
    `0x00`. `createExBusMessage()` later fills packet ID, sublen, msg length
    and CRC16; `createExTelemetry*Message()` fills type/length, IDs, payload
    and CRC8.
  - Clear `exSensorEnabled` and build the mask exactly as iNav:
    - `isBatteryVoltageConfigured()` -> Voltage (EX_VOLTAGE = 1);
    - `isAmperageConfigured()` -> Current (EX_CURRENT = 2);
    - both voltage and amperage configured -> Power (EX_POWER = 5) and Capacity
      (EX_CAPACITY = 4);
    - `sensorBusBaroDetected()` -> Altitude (3) and Vario (9);
    - `sensorBusHealth()->imuPresent` -> Roll (6), Pitch (7), G-Force X/Y/Z
      (19, 20, 21);
    - `sensorBusHealth()->magPresent` -> Heading (8);
    - `feature(FEATURE_GPS)` -> all 9 GPS items via `enableGpsTelemetry(true)`:
      GPS Sats (10), GPS Long (11), GPS Lat (12), GPS Speed (13), GPS
      H-Distance (14), GPS H-Direction (15), GPS Heading (17), GPS Altitude
      (18), Trip Distance (23);
    - `serialFindFirstByFunction(PORT_FUNCTION_ESC_SENSOR) != NULL &&
      mixerGetRequiredMotorOutputs() > 0` -> RPM (22).
    `enableGpsTelemetry(false)` clears the same 9 bits. GPS toggle recomputes
    `hasActiveValueSensor`.
  - `firstActiveSensor = getNextActiveSensor(0)` over the enable bits excluding
    description entries; compute `hasActiveValueSensor` with the D26 predicate
    (any enabled index whose `exDataType != EX_TYPE_DES`, excluding 0 and 16).
    With no active value item, the context uses the no-value sentinel (index
    equal to `JETI_EX_SENSOR_COUNT`) for `item` and never treats
    `firstActiveSensor` as a valid value index; description requests still
    send 255 times using the description items.
  - Bind `report_cell_voltage` to `ctx->reportCellVoltage` with `paramBind()`
    after the context clear (D27); a failed bind leaves 0 (OFF). The value
    message path reads only this RAM field, never `paramGet()`.
  - Set `sensorDescriptionCounter = 0xFF`, `requestLoop = 0xFF`,
    `allSensorsActive = true` (as iNav), `item` initialized per the first
    value/sentinel rule, transceive state RX, `initialized = true`.
- **Text (description) message (`createExTelemetryTextMessage`):**
  `TYPE_LEN = EXTEL_OVERHEAD + labelLength + unitLength`;
  `LSN_LB = messageID & 0xF0` (device ID), `ID = messageID & 0x0F` (sensor ID),
  `DATA[0] = (labelLength << 3) + unitLength`, label bytes, unit bytes, CRC8 at
  `[TYPE_LEN + 1]` computed over `[TYPE_LEN]` bytes. Labels and units are
  verbatim copies; no created sensor strings or new descriptions.
- **Value message (`createExTelemetryValueMessage`):**
  - Starts at `item`, device group end `(item & 0xF0) + 0x10`; each enabled
    next item is included in the group; stops when the next item wraps
    (`startItem >= item`) or the next item would reach/exceed
    `EXTEL_MAX_PAYLOAD` (iNav boundary condition uses
    `(p - &exMessage[EXTEL_HEADER_ID]) + exDataTypeLen[...] + 1 >=
    EXTEL_MAX_PAYLOAD`).
  - For each item writes `((item & 0x0F) << 4) | exDataType`, then
    `exDataTypeLen[type]` bytes low byte first; for non-GPS the last byte is
    `(sensorValue & 0x9F) | decimals`; for `EX_TYPE_GPS` the 4-byte special
    value is written raw without the mask. Writes CRC8 over `messageSize`.
  - Returns the next `item` exactly as iNav; D26 ensures the sentinel is never
    passed into this function and `jetiExSensors[0]` is never indexed as a
    value.
- **GPS compression (`calcGpsDDMMmmm`):** `abs = ABS(value)`, `deg16 =
  abs / 10000000`, `min16 = (abs - deg16 * 10000000) * 6 / 1000`, union
  `vWord[0] = min16`, `vWord[1] = deg16 | (isLong ? 0x2000 : 0) | (value < 0
  ? 0x4000 : 0)`. E7 inputs are latitude/longitude; positive/negative and
  longitude flag are byte-exact tested.
- **Description/value phase (`jetiTelemProcess`, D26/D29/D30):**
  - Entry order fixed: (1) if `!feature(FEATURE_TELEMETRY)`, clear request/TX
    state, mark uninitialized and return with no UART write; (2) if JETI
    provider is not active, return; (3) if not initialized, call
    `jetiTelemInit()` (lazy init for boot-off then feature-on / 1->0->1) and
    then continue; (4) fetch the R4 request mailbox/port id.
  - Active request: only state `RECEIVED`; compute wrap-safe
    `timeDiff = nowUs - requestTime`; `> 3000` resets request state to `ZERO`
    and returns; validate `frame[EXBUS_HEADER_DATA_ID] == 0x3A` and
    `jetiExBusCalcCRC16(frame, frame[EXBUS_HEADER_MSG_LEN]) == 0` (invalid
    resets to `ZERO`); require `serialRxPending(portId) == 0` (non-zero keeps
    `RECEIVED` for retry, no write); set transceive state TX in the temporary
    copy.
  - In description phase (`requestLoop != 0`): advance
    `sensorDescriptionCounter` through indices until an enabled bit or
    `EX_TYPE_DES` entry is found (wrap at `JETI_EX_SENSOR_COUNT` to 0); build
    text message + Ex Bus wrapper with the request packet ID; decrement
    `requestLoop`; when it reaches 0 set `item = firstActiveSensor`; if
    `feature(FEATURE_GPS)` call `enableGpsTelemetry(false)`, recompute
    `hasActiveValueSensor`, set `allSensorsActive = false`. This still runs for
    all 255 requests even if no value sensor is enabled.
  - In value phase (`requestLoop == 0`): **before** encoding execute the iNav
    `allSensorsActive`/GPS recovery check: if `!allSensorsActive` and
    (`gnssSolutionHasCommunication()` or `STATE(GPS_ESTIMATED_FIX)`), call
    `enableGpsTelemetry(true)`, set `allSensorsActive = true`, recompute
    `firstActiveSensor`/`hasActiveValueSensor`; if the previous item was the
    no-value sentinel and a value item is now active, set `item` to the first
    active value sensor before encoding. Then if `hasActiveValueSensor ==
    false`: do **not** call `createExTelemetryValueMessage`, write **no** UART
    bytes, do **not** index `jetiExSensors[0]`, keep `item` at the no-value
    sentinel, reset request state from `RECEIVED` directly to `ZERO`, keep RX
    state (never enter TX) and return. If active, build the value message and
    Ex Bus wrapper with the request packet ID and update `item` from the
    return value.
  - Transactional write (D29): all phase/state changes above are computed into
    a temporary copy of the context; call
    `serialTryWrite(portId, replyFrame, replyFrame[EXBUS_HEADER_MSG_LEN])`.
    Only a return equal to the full frame length commits the copied context,
    sets `jetiExBusTransceiveState = EXBUS_TRANS_IS_TX_COMPLETED` and calls
    `jetiExbusMarkProcessed()`. A 0 return discards the temporary frame, leaves
    the encoder context and request state `RECEIVED` unchanged for retry on the
    next tick (within the 3000 us window), and never writes a partial frame or
    uses blocking `serialWrite()`.
  - Completion branch (runs after request handling): if transceive state is
    `EXBUS_TRANS_IS_TX_COMPLETED` and `serialTxIdle(portId)` is true, set
    transceive state RX and call `jetiExbusResetRequest()` (request `ZERO`).
    This is the only point that releases the request after a successful send.
  - D30 toggle: when feature turns off, clear request/TX state (including
    pending TX completion), mark `initialized = false`, and never write; when
    it turns on again, lazy `jetiTelemInit()` rebuilds enable table and
    description counters, so old request timestamps/counters cannot be replayed.
  - No `cliMode` gate: the project has no equivalent signal; only
    `feature(FEATURE_TELEMETRY)`, active JETI provider and the 500 Hz slot gate
    the process (recorded deviation in design/plan; do not invent a fake flag).
- **Data sources (`getSensorValue`):** exactly the §3.1 sensor mapping:
  Voltage uses `report_cell_voltage` bound to
  `jetiTelemContext_t.reportCellVoltage` by `jetiTelemInit()` (value messages
  read only that RAM field, no `paramGet()`; CLI/MSP/storage writes update the
  bound field and take effect on the next value message, D27);
  Altitude/GPS Altitude `positionGet()->altMm / 10`; Vario
  `altEstimatorGet()->climbCms / Q16_ONE`; Roll/Pitch/Heading
  `attitudeSnapshot.*Centideg / 10`; GPS Sats/Long/Lat/Speed/Heading/Altitude
  from `gnssGetFix()` (`lonE7`/`latE7` via `calcGpsDDMMmmm`, `speedCms`,
  `courseCdeg / 10`, `satellites`); H-Distance/H-Direction via
  `waypointDistanceCm()`/`waypointBearingCdeg()` / 100 with position/home
  guard; G-Force from `attitudeGetPreparedImu()` `axis * 1000 / 2048`; RPM
  only if `esc->dataAge <= ESC_DATA_MAX_AGE`; Trip Distance returns 0 (D26).
  Any absent source returns 0; unknown sensor returns -1 (iNav default).
- **Boot/runtime ordering (D28):** FC integration calls `jetiTelemInit()` in
  boot only after `batteryInit()` and only when
  `serialRxProviderActive(..., PORT_PROVIDER_JETIEXBUS)` and
  `feature(FEATURE_TELEMETRY)` are true (`SIL_HOST` gate as existing); the
  `rx-jeti` slot calls `rxServiceJeti()` then always `jetiTelemProcess()` while
  provider active; `serialRuntimeApply()` calls `jetiTelemInit()` after
  successful `rxInit()` only while JETI is still active and feature is on.

## 5. Error handling

- `jetiTelemProcess()` feature off: clears request and transceive state, marks
  uninitialized, writes no bytes; feature back on triggers lazy
  `jetiTelemInit()` and 1 -> 0 -> 1 never replies to an old request.
- Request timeout: `timeDiff > 3000` us drops the request (state `ZERO`, debug
  lost counter increments); exactly 3000 us is accepted; the 3001 us boundary
  is tested.
- Invalid request: wrong `DATA_ID`, CRC16 non-zero, or NULL/invalid request
  frame from the mailbox resets the request state to `ZERO`, writes nothing and
  returns. `serialRxPending(portId) != 0` keeps `RECEIVED` and writes nothing
  until the next tick (or timeout).
- TX busy/failure: `serialTxIdle(portId)` false keeps the request in
  `PROCESSED`/TX state and sends no new reply; `serialTryWrite()` returning 0
  in either description or value phase leaves encoder state (`requestLoop`,
  `sensorDescriptionCounter`, `item`, `allSensorsActive`, transceive state) and
  request `RECEIVED` unchanged, discarding the temporary frame; a later retry
  within the 3000 us window must not skip or duplicate an item, and an expired
  window resets request status.
- No active value sensor (D26 failure path): value-phase request after GPS
  recovery check finds `hasActiveValueSensor == false` -> no call to
  `createExTelemetryValueMessage`, no UART write, no `jetiExSensors[0]` access,
  request state `RECEIVED -> ZERO`, stay in RX, item stays no-value sentinel;
  next request repeats the same safe behaviour. Only-GPS enabled with a fix
  arriving after description must re-enable and send. No value data source
  writes 0; Trip Distance always 0.
- Missing/absent data sources: position/attitude/altitude/ESC/IMU/GNSS/home
  guards return 0; stale ESC age returns 0; no origin/home returns 0 for
  distance/bearing; G-force uses integer truncation toward zero.
- Invalid parameter: `report_cell_voltage` out-of-range writes are rejected by
  C1 (0..1); a failed `paramBind()` leaves the field at 0 (OFF). The single
  bound context field is the runtime authority; there is no separate cache to
  go stale.
- Buffer/encoder limits: value payload truncates before `EXTEL_MAX_PAYLOAD`;
  description labels/units and 15-item grouping preserve reference bounds; no
  dynamic allocation, no weak symbols, no `TARGET_*` port macros, no platform
  UART headers.
- Feature-off/missing provider: `jetiTelemProcess()` returns no-op without
  writing; no `cliMode` fake gate is introduced.

## 6. Resource budget

| Item | Value |
|---|---|
| RAM | One static `jetiTelemContext_t`: 40 B reply frame, enabled mask/indices/counters/transceive state/init flag (order 100-150 B); no heap, no second context |
| Flash | One 24-entry table and encoder/state functions; shared CRC/protocol code in R4; expected < 4 KB |
| CPU | Per request: O(15 sensors in group + payload copy + CRC8/CRC16); idle ticks O(1) feature/provider checks; no per-tick allocation |
| Blocking | None; `serialTryWrite()` is non-blocking, `serialRxPending()`/`serialTxIdle()` are queries, no `serialWrite()` or wait loop |
| Tasks | No new task; runs inside the R4/FC `rx-jeti` 500 Hz HIGH slot |
| Symbols | Strong references only; host/SIL link-time doubles instead of weak |

## 7. Tests

Host binary `test_jeti_telem` (with mock serial platform) plus integration
coverage in `test_rx_jeti`, `test_console`, `test_param*`, `test_storage` and
final target builds:

- Init template/USN/header byte-exact; 24-entry table labels, units, types and
  decimal masks byte-exact (indices 0..23, 2 DES + 22 value items, `"INAV D1"`,
  `"INAV D2"`, Trip Distance at 23); description messages byte-exact; 15-item
  grouping and payload truncation; packet ID echo.
- CRC8 known vectors and CRC16 wrapper (shared protocol implementation); value
  messages int22 little-endian, decimals mask `(value & 0x9F) | decimals`,
  GPS raw 4-byte special, negative/positive values and truncation.
- GPS compression boundaries: positive/negative latitude/longitude, longitude
  `0x2000`, negative `0x4000`, minute truncation, division boundaries.
- Description quirk: 255 description requests before value phase;
  `requestLoop`/`sensorDescriptionCounter` start 0xFF; at end GPS disable and
  `allSensorsActive=false`; only description entries when no value sensor is
  enabled; next requests still behave.
- Request boundaries: exactly 3000 us accepted, 3001 us timeout/rejected;
  wrong DATA_ID rejected; bad CRC16 rejected; `serialRxPending() != 0` keeps
  request and writes no bytes; `serialTxIdle() == false` holds completion until
  idle; `serialTryWrite()` returns 0 in description phase and separately in
  value phase: no UART bytes accepted, encoder state/request unchanged, retry
  sends the same item, timeout resets request; full-length write commits state
  and marks processed, later TX idle clears.
- D26 failure: no enabled value sensor -> no UART write, no call into
  `createExTelemetryValueMessage`/no access to `jetiExSensors[0]` (guard or
  double), request `RECEIVED -> ZERO`, stays RX, item sentinel, no
  out-of-bounds/crash, next request identical; only-GPS enabled + fix after
  description re-enables and sends value; no fix keeps no write; only
  description boundary.
- D30 failure/toggle: boot feature off + provider active -> first process no
  write/clears state and marks uninitialized; feature off -> clears
  request/TX, no write, no lazy init; off -> on lazy `jetiTelemInit()` rebuilds
  enable mask/counters; on -> off -> on does not reply to old request/timestamp;
  feature off during TX completion clears pending state without write.
- D27: `report_cell_voltage` OFF/ON selects `getBatteryVoltage()` vs
  `getBatteryAverageCellVoltage()`; the parameter is RAM-bound in
  `jetiTelemInit()`, so `paramSet` after init changes the next value message
  with no `paramGet()`/string scan; invalid/out-of-range is owned by C1 tests.
- Data mapping: battery/ESC/sensor-health enable conditions (voltage only,
  current only, both for power/capacity; baro; IMU; mag; GPS 9 items; ESC +
  motor count); all 22 data source units/signs/zero defaults; home
  distance/bearing guard; G-force ±16 g and truncation; ESC stale age -> 0;
  Trip Distance = 0; unknown sensor = -1; no-source = 0; echo injection into
  the R4 link does not corrupt telemetry state.
- Integration: scheduler calls `rxServiceJeti()` then `jetiTelemProcess()`;
  initialization order test (`batteryInit()` before `jetiTelemInit()` so
  battery enable bits are valid); boot/runtime apply only call
  `jetiTelemInit()`; feature-toggle path without `serialRuntimeApply`;
  `test_crsf_telem`/`test_ibus_telemetry` remain green.
- Build/link gates: host `test_jeti_telem`/`test_rx_jeti`, no new weak, no
  float/double, guard script pass, `sil_core` link and C6/S3 builds.

## 8. Acceptance evidence

- Implemented (2026-12-28): `test_jeti_telem` (encoder, data mapping, D26,
  D27, D29, D30 and boundary cases), `test_rx_jeti` integration, `test_console`,
  parameter/storage tests, `python3 tools/tests/test_no_target_port_bindings.py`
  pass; full host ctest 127/127; `sil_core` and `FC_C6_GY87`,
  `FC_S3_GY87`, `FC_C6_NOGYRO` builds pass.
- Evidence record:
  `docs/fc/evidence/jeti/2026-12-28-jeti-exbus-implementation.md` (actual
  command outputs and residual baseline failure recorded there).
- Bench evidence (missing / not verified; no "verified" wording is used):
  125000 8N1 half-duplex reply waveform, external diode OR single-wire
  waveform, request-to-response latency at 500 Hz, real receiver/EX Bus request
  simulator, channel decode and failsafe. Missing constraints are listed in
  the evidence record.
- Evidence format follows `docs/fc/evidence/README.md`.

## 9. Open questions

| # | Question | Default |
|---|---|---|
| 1 | Does 500 Hz processing answer inside the 3 ms window on both targets? | 500 Hz; escalate to 1 kHz only with recorded CPU/timing and a deviation record (D28) |
| 2 | Does LP UART 125000 with D29 ring-empty TxIdle and D25 polling gaps support Jeti reliably? | Contract allows it; hardware remains unverified (Task 10 bench evidence missing) |
| 3 | Does the external diode circuit echo TX bytes to RX, and does the parser/telemetry handle them without state loss? | Firmware assumes no echo behavior and feeds all RX bytes; echo injection test must pass; bench confirms |
| 4 | Real Trip Distance source (total travel) in the future | 0 until a separate task ports iNav `navigation.c` total-travel with its own tests (D26) |
| 5 | `cliMode` suppression of telemetry | Project has no equivalent signal; omitted and recorded; only feature/provider/slot gate (design D23-D30) |

## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| P5 | `main/telemetry/jeti_telem.c/.h`, `test/spec/test_jeti_telem.c` | `rx/rx_jetiexbus.h`, `protocol/jeti/jeti_exbus_protocol.h`, `uart/serial_port.h`, `config/param.h`, `sensors/battery.h`, `sensors/sensor_bus.h`, `sensors/esc_sensor.h`, `attitude/attitude.h`, `nav/gnss_solution.h`, `nav/position.h`, `nav/alt_estimator.h`, `nav/waypoint.h`, `control/mixer.h`, `fc/runtime_config.h`, `config/feature_map.h` | `test_jeti_telem`, `test_rx_jeti`, `test_crsf_telem`, `test_ibus_telemetry`, host/target builds | frozen; implemented (host/build); bench missing |
