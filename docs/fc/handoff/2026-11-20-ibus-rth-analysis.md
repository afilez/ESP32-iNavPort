# Handoff: autonomous waypoint RTH, iBUS RX path

Date: 2026-11-20
Status: analysis completed; predictive iBUS RX-byte dropping removed (see §1b).
Scope: ESP32-C6 FC, iBUS receiver input, autonomous waypoint flight, occasional RTH while sticks are untouched.

## 1. User-observed facts

- HIL is active and GPS is injected by HIL. HIL GPS loss is considered very unlikely.
- The receiver has a dedicated link-loss failsafe output on CH11.
- Receiver/transmitter RF link is reported as healthy.
- CH11 only rises when the receiver itself declares RF loss.
- The receiver's own RF-loss delay is in the 200..500 ms range; CH11 would therefore have to stay in the failsafe window longer than its delay before FC failsafe can act.
- Sticks are not moved for long periods in autonomous waypoint flight.
- RTH is occasional, not a permanent state from power-on.
- Telemetry updates are abnormally slow/low.

These facts must be treated as inputs, not as proof of any particular FC cause.

## 1a. Hardware/bus model correction (2026-11-20)

The earlier "echo was not received" wording was too narrow. The actual bus model is:

1. The IA6B/IA10B `SENSOR` port is an internal half-duplex master. It polls slave sensors; the FC telemetry slave must answer only when polled.
2. The `SERVO` port is effectively transmit-only. It sends the 32-byte servo/RX frames.
3. When `SENSOR` and `SERVO` are combined onto the FC UART, the `SENSOR` side is resistively coupled so the `SERVO` port can pull the bus low with priority. The `SERVO`/RX traffic is the highest-priority user of the wire.
4. An STM32F4 iBUS telemetry UART uses its TX pin in hardware half-duplex mode. A true hardware half-duplex UART does not put its own transmitted bytes into the RX FIFO.
5. The FC is an answer-only slave: it sends only after a valid `SENSOR` request, never unsolicited.

The resistor network guarantees that `SERVO` wins a **low** level; it is not collision detection and it does not make collisions harmless. If the FC pulls low while `SERVO` is trying to signal a high bit, the RX frame can still be corrupted. The FC must not treat the resistor as permission to transmit at arbitrary times.

Consequences:

- `ignoreRxBytes` could not be justified by the iNav count model on this hardware (and has been removed, §1b). iNav's `respondToIbusRequest()` return value is a hardware/circuit-specific model, not an iBUS protocol invariant.
- If the hardware half-duplex UART does not loop TX back into RX, the count unconditionally drops real servo/request bytes after every telemetry response.
- If the response is preempted by the `SERVO` port, the response may never be fully transmitted, but the count is still armed.
- If a full-duplex/echo circuit is used, the count is still wrong when real traffic interleaves with the echo.
- At 12-channel and 16-channel modes the iBUS servo frame is still 32 bytes (`IBUS_SERIAL_RX_PACKET_LENGTH` in iNav). IB16 telemetry loss cannot be explained by frame length; it must come from frame period, receiver polling scheduling, or collision, and must be measured. The earlier "12 has a gap / 16 has no gap" shorthand was not evidence.
- The dangerous combination is: telemetry response arms a blind RX-byte drop, the next servo frame loses 6/8 bytes, the RX timeout expires, and failsafe requests RTH.

The C6/S3 implementation is not the STM32F4 single-wire `HDSEL` path: `main/uart/uart_manager.c` opens a normal UART with both pads and open-drain TX, while the external circuit owns direction. Whether the C6/S3 UART sees its own TX therefore depends on the actual board circuit and must be measured, not inferred from the STM32 behavior.

## 1b. Fix applied (2026-11-20)

`main/protocol/ibus/ibus_slave.c` no longer predicts or discards an echo:

- `ignoreRxBytes` was removed from `ibusSlaveState_t`; `sendFrame()` only calls
  `serialWrite()` and arms no RX state;
- `ibusSlaveProcessState()` feeds every received byte to `parserByte()`;
- telemetry remains answer-only and best-effort: no unsolicited sends, no
  immediate retry of a lost response, no new timing/TX-gap heuristic.

New invariant:

> No received byte may be dropped merely because the slave transmitted a
> response. Telemetry is best-effort on the shared bus, SERVO/RX frames have
> priority, and a hardware half-duplex UART does not necessarily loop TX into
> RX.

Host regression: `test_rx_ibus` covers a telemetry response followed directly
by a 32-byte servo frame with no echo, response-shaped 8-byte noise before a
servo frame, a partial response prefix, and `servoCount` advancing across
repeated telemetry responses. The sections below describe the pre-fix state
and remain the analysis record.

## 1c. Timing audit: fixed defects vs remaining deviations

The data-destruction defect is fixed, and two timing defects found by this
audit are fixed in code.  The implementation is still **not proven equivalent**
to iNav's iBUS service timing; the remaining differences are listed below.

### Fixed in code (2026-11-20)

1. **Parser inter-byte gap.** iNav resets the frame position when the gap since
   the last byte is greater than `IBUS_FRAME_GAP = 500 us`
   (`src/main/rx/ibus.c:56,79`).  `ibus_slave.c` now tracks `lastByteUs` per
   `ibusSlaveState_t` with the wrap-safe unsigned microsecond difference and
   clears only `rxLen`; channels, `servoCount`, `lastUpdateMs` and telemetry
   measurements are untouched.  `test_rx_ibus` covers a stalled partial frame
   followed by a valid servo frame, the strict `>` boundary at exactly 500 us,
   and the existing length/checksum resynchronisation inside the window.
2. **Measurement-refresh ownership.** `ibusTelemetryProcess()` is no longer
   called from `ibusMasterServiceProcess()`.  It now runs from the 1 kHz
   `rx-ibus` service (`main/rx/rx.c` `rxServiceIbus()`) whenever an iBUS RX
   instance is open, regardless of `PORT_FUNCTION_IBUS_MASTER`.
   `ibusMasterServiceProcess()` owns only `ibusMasterProcess()` and
   `ibusEscProcess()`.  Host regression: `test_rx_ibus` calls the RX service
   with no master compiled in and observes the refresh; the master-service
   test observes zero telemetry calls with the master both active and idle.

### Remaining deviations (not fixed)

| Aspect | iNav 8.0 | Current project | Status |
|---|---|---|---|
| iBUS telemetry service period | `IBUS_TASK_PERIOD_US = 500 us` (2 kHz) after `rescheduleTask(TASK_TELEMETRY, ...)` (`src/main/telemetry/ibus.c:296`, `ibus_shared.h:22`) | `rx-ibus` is 1000 Hz (`FC_IBUS_SERVICE_HZ 1000`); `SCHEDULER_MAX_HZ` is 1000 | **deviation** (2x slower); explicitly admitted in `main/rx/rx.h:196-198` |
| Measurement refresh rate | `handleIbusTelemetry()` runs inside `TASK_TELEMETRY` (base 500 Hz, `fc_tasks.c:741-745`; rescheduled to 500 us while enabled) | `ibusTelemetryProcess()` now runs on `rx-ibus` at 1 kHz; the other `telemetry` task stays at `FC_TELEMETRY_HZ 100` | **deviation**: same order as the service-period gap, but not 500 us and not iNav's task |
| RX request/response opportunity | iNav responds while servicing serial bytes inside the rescheduled telemetry task | `rxServiceIbus()` at 1 kHz parses and responds; `rxProcess()` also runs at control rate | **rate/path not proven equivalent** |
| iBUS sensor cycle | `IBUS_CYCLE_TIME_MS = 8` | bridge source values have their own 10-50 Hz/250 Hz update cadences; the table is now assembled at 1 kHz | **deviation/unproven** |
| Frame length | 12/16 channel modes both use 32-byte servo frames | same 32-byte parser | aligned on frame length only |

Direct evidence that the remaining timing is still a compromise:

- `main/rx/rx.h:196-198` says iNav reschedules iBUS telemetry to 500 us, but
  the project scheduler caps at 1000 Hz, so 1 kHz is "the closest supported
  rate".
- Moving the refresh to `rx-ibus` removes the master gate but does not change
  any task rate.  `SCHEDULER_MAX_HZ`, `FC_IBUS_SERVICE_HZ` and
  `FC_TELEMETRY_HZ` were deliberately left unchanged; a rate change needs
  timed hardware evidence, not an assumption.
- `main/fc_main.c:147` still carries "iNav TASK_TELEMETRY checks at 500 Hz;
  100 Hz is enough for the 33 ms slot spacing" for the other telemetry task.
  That remains an assumption about that task, not a measured equivalence.

Therefore:

> Removing `ignoreRxBytes`, adding the 500 us parser gap, and un-gating the
> measurement refresh fixed the identified defects.  They do not make the
> current 1 kHz RX service / 100 Hz telemetry task equal to iNav's 500 us
> reschedule; no timed evidence supports an equivalence claim.

Still required before claiming timing robustness:

1. Instrument request-parse time, response enqueue time, TX-done time, and
   inter-byte gap in both 12- and 16-channel modes.
2. Either demonstrate that 1 kHz response latency fits every telemetry window,
   or adopt a higher-rate/event-driven RX path and document the change.
3. Capture the receiver's 12/16 mode frame period and telemetry request timing;
   do not infer them from the 32-byte frame length.

## 1d. All-zero telemetry: missing bridge link (2026-11-20)

After the refresh owner moved to `rxServiceIbus()`, every iBUS measurement read
back as zero while discovery/type responses stayed correct.  Root cause was
link inclusion, not field mapping:

- `bridge/ibus_telemetry.c` was present in `libmain.a` with a strong
  `T ibusTelemetryProcess`, but the C6 ELF had no such symbol.
- `main/rx/rx.c` declares it `__attribute__((weak))` so RX-only host fixtures
  can omit the bridge.  A weak undefined symbol does **not** extract an archive
  member, and after `ibusTelemetryProcess()` was removed from
  `ibusMasterServiceProcess()` no strong reference remained.
- `rx_ibus.c` still initialised the address/type table, so discovery and type
  rows worked; only the measurement values were never written.

Fix: `main/fc_main.c` (always linked through `main/main.c` -> `fcMain()`) now
calls `ibusTelemetryInit()` unconditionally during init, outside any
`PORT_FUNCTION_IBUS_MASTER` gate.  The function is a no-op returning true
today; the call exists both as initialization ownership and as the strong
reference that retains `bridge/ibus_telemetry.c`.  The weak reference in
`main/rx/rx.c` stays, so `test_rx` and `test_rx_ibus` remain bridge-free.

Build evidence (`nm`, 2026-11-20):

- before: C6/S3 ELF had no `ibusTelemetryProcess` and no
  `ibusSlaveDefaultState`, while `libmain.a` listed
  `T ibusTelemetryProcess`;
- after: C6 `T ibusSlaveDefaultState`, `T ibusTelemetryInit`,
  `T ibusTelemetryProcess`; S3 the same three symbols;
- app sizes after the link: C6 `0xa22f0`, S3 `0x96850`.

This fixes the empty measurement table only.  Measurement assembly still runs
from the 1 kHz `rx-ibus` service (see §1c), so the remaining rate deviation is
unchanged.

## 2. Verified code facts

### 2.1 Every RTH entry point

| Entry | Location | Current status |
|---|---|---|
| Pilot `BOXNAVRTH` | `main/fc_main.c:739-740` | Requires the NAV RTH mode box to be active. Current dump maps NAV RTH to aux 5; no proof it was active. |
| Mission action `NAV_WP_ACTION_RTH` | `main/nav/nav.c:2840-2842` | Current dumped mission ends in `LAND` (`wp 6` action 8), not RTH; no proof for the current mission. |
| GNSS loss -> NAV_WP to RTH | `main/nav/nav.c:871-885` | HIL GPS is expected valid; not proven for this event. |
| GPS-estimated-fix failsafe | `main/rc/failsafe.c:558-590` | HIL GPS is expected valid; not proven for this event. |
| Failsafe RTH | `main/rc/failsafe.c:696-699` | Remaining automatic RTH entry if the four items above are excluded. |

The failsafe RTH is requested through `navActivateForcedRth()`:

- `main/rc/failsafe.c:696-700`
- `main/nav/nav.c:3046-3051`

### 2.2 Stick-motion check is not an RTH trigger

`main/rc/failsafe.c:474-495` implements `failsafeCheckStickMotion()`.

It mirrors iNav:

- `/home/felix/Downloads/inav/src/main/flight/failsafe.c:327-341`

It is used only after failsafe is already active, to decide whether to leave:

- `FAILSAFE_RX_LOSS_IDLE`
- `FAILSAFE_RETURN_TO_HOME`
- `FAILSAFE_LANDING`

See `main/rc/failsafe.c:712-734` and `:774-780`.

Therefore:

- No stick movement does **not** trigger RTH.
- A non-zero `failsafe_stick_threshold` can keep an already-triggered RTH active until Roll/Pitch/Yaw move.
- The threshold is iNav behavior, not a project invention.

Current dumped config:

```text
failsafe_procedure = 2          # RTH
failsafe_delay = 5              # 0.5 s
failsafe_stick_threshold = 50
failsafe_mission_delay = 0
failsafe_channel = 11
failsafe_min = 1750
failsafe_max = 2100
receiver2_type = NONE
```

The failure timer is:

```text
PERIOD_RXDATA_FAILURE 200 ms + failsafe_delay 5 * 100 ms = 700 ms
```

A 200..500 ms CH11 pulse alone should not satisfy that timer. This is why CH11 was not accepted as the proven cause.

## 3. What is not proven

- There is no evidence that CH11 entered 1750..2100 during the flight.
- There is no evidence that HIL GPS was invalid or that GPS estimation triggered failsafe.
- There is no evidence that `BOXNAVRTH` was active.
- There is no evidence that the mission executed an RTH action.
- The current code has no RTH-source tag and no RX-reject-reason record, so the event cannot be attributed from current logs alone.

## 4. Previous internal candidate: iBUS blind echo accounting (removed, see §1b)

### 4.1 Active path

`main/rx/rx_ibus.c:36-44` calls `ibusSlaveProcessState()` for the active iBUS receiver.

The iBUS slave is therefore the active receiver parser and telemetry responder.

### 4.2 Pre-fix echo model (removed)

`main/protocol/ibus/ibus_slave.c:101-123`:

```c
int written = serialWrite(state->identifier, frame, (int)len);
...
state->ignoreRxBytes = (uint16_t)written;
```

`main/protocol/ibus/ibus_slave.c:313-318`:

```c
while (serialRead(state->identifier, &byte, 1, 0) > 0) {
    ...
    if (state->ignoreRxBytes > 0u) {
        state->ignoreRxBytes--;
        continue;
    }
    parserByte(state, byte);
}
```

This assumes:

1. every response produces an echo;
2. the echo arrives before real data;
3. the echo is exactly the response length and does not interleave.

None of those is guaranteed on a shared bus/transceiver.

At analysis time the comment at `ibus_slave.c:15-22` said the slave waited for TX completion before arming the count, but `sendFrame()` did neither. Both the comment and the count have since been removed (§1b).

### 4.3 Correcter implementation already exists in the tree

`main/protocol/ibus/ibus_protocol.c:41-61` writes the response, reads bytes back, and only discards them if they exactly match the sent frame. Otherwise those bytes are queued as pending parser data.

This is still a heuristic on a bus where another device can transmit identical bytes, but it is strictly safer than blind counting.

The current receiver path does **not** use this implementation; `rx_ibus.c` uses `ibus_slave.c`.

### 4.4 Half-duplex direction is not an echo guarantee

"Transmit without receiving, receive without transmitting" describes direction control, not the data boundary seen by the application.

Even with a half-duplex bus:

- a transceiver may loop local TX back into RX;
- the RX enable/disable window may be late or early;
- another device may drive the bus at the same time;
- the echo may be truncated, delayed, or interleaved with the next servo/request frame;
- a full-duplex wiring has no echo at all.

Because any device on the bus may transmit at any time, the application cannot predict that the next N bytes are the echo of its own response. iBUS has no source address, transaction ID, or arbitration field to disambiguate identical bytes. A reliable request/response protocol therefore cannot be guaranteed at the application layer on an arbitrary shared bus.


### 4.4 Why this fits both symptoms

If an echoed response is absent, truncated, delayed, or interleaved:

```text
telemetry response sent
  -> ignoreRxBytes = 6 or 8
  -> next real servo/request bytes are dropped
  -> iBUS servo frame checksum/boundary breaks
  -> ibusFrameStatus() stays PENDING
  -> rxUpdateCheck() times out
  -> failsafe enters after 200 + 500 ms
  -> RTH
```

The same dropped bytes can also consume telemetry requests, explaining the abnormally low telemetry update rate.

This path does not depend on CH11, GPS, or stick movement.

Important distinction: at 16-channel RX frames, some telemetry loss is expected even after the code is fixed, because the RX/SERVO traffic has priority and the bus gap is insufficient. Do not use low telemetry alone as proof of the RX defect. The RTH-relevant failure is loss/parsing failure of servo frames, not the absence of some telemetry values.

## 5. iBUS parser details to inspect next

- `main/rx/rx_ibus.c:69-87`: `ibusFrameStatus()` returns `RX_FRAME_COMPLETE` only when `servoCount` changed.
- `main/protocol/ibus/ibus_slave.c:125-143`: `storeServoFrame()` increments `servoCount`.
- `main/protocol/ibus/ibus_slave.c:230-281`: byte-stream parser accepts only 32-byte servo frames and 4-byte requests; any other length consumes one byte.
- `main/protocol/ibus/ibus_slave.c:145-221`: response construction, including discover echo.

Key question: does the physical bus/transceiver loop TX back into RX, and does the FC disable RX during TX? The code currently assumes a byte-count echo regardless of wiring.

## 6. Recommended direction

### P0: remove predictive echo dropping

Do not keep `ignoreRxBytes` as a blind counter. The application must not predict how many RX bytes belong to an echo.

At minimum:

- feed every received byte into the parser;
- suppress a self-echo only after exact frame comparison;
- if comparison fails or is partial, feed the bytes back to the parser;
- resynchronize on checksum/type failure.

If the bus can carry traffic from any device at any time, exact matching is still only a heuristic; iBUS has no source address or transaction ID. Do not claim it is absolute.

### P1: decide the bus model

Choose one:

1. hardware direction control that genuinely disables RX during TX;
2. full-duplex/separate telemetry link;
3. shared bus with collision loss accepted, parser resynchronizes, telemetry retries on the next request;
4. no telemetry responses on the receiver bus.

A reliable request/response protocol cannot be guaranteed on a shared bus with arbitrary transmitters and no arbitration.

### P2: tests

Add host tests around `ibus_slave`:

- no echo/full-duplex: telemetry response followed immediately by a servo frame; servo frame must parse and `servoCount` increase;
- exact half-duplex echo: response echo is dropped, no parser corruption;
- partial echo: remaining bytes must be fed to the parser, not dropped;
- echo/real-frame interleave: no servo frame loss;
- repeated telemetry responses: `ibus_servo` continues to advance and RX stays valid.

### P3: verify on hardware

- Capture `rx` iBUS counters during a normal autonomous run:
  - `ibus_bytes`
  - `ibus_servo`
  - `ibus_requests`
  - `ibus_last_len`
  - `age_ms`
  - `valid`
- If `ibus_servo` stops advancing around RTH while `ibus_bytes` continues, the parser/echo path is confirmed.
- If `ibus_requests` continues but telemetry values do not update, the response/echo path is confirmed.
- If neither stops, revisit `BOXNAVRTH`, GNSS loss, and mission action.

## 7. Explicit non-conclusions

- Do not claim CH11 caused this event.
- Do not claim HIL GPS loss caused this event.
- Do not add a "no stick movement" detector; none exists as a trigger.
- Do not change `failsafe_stick_threshold` as the primary fix; it is iNav recovery behavior.
- Do not treat the `ibus_protocol.c` exact-echo path as a complete proof of correctness on an arbitrary multi-transmitter bus.

## 8. Working tree / handoff notes

- Do not revert or reset the dirty working tree. It contains unrelated prior work.
- The iBUS fix is applied (see §1b); the analysis in §4 describes the pre-fix
  code and is kept as the record.
- Previous work already changed HIL reply length/transport and HIL boot-calibration handling; those are unrelated to this iBUS analysis.
- The current C6 build and test state should be rechecked by the next owner before flashing.

## 9. Reference paths

- `main/rx/rx.c`: RX aggregation, 100 ms signal timeout, failsafe callbacks.
- `main/rx/rx_ibus.c`: active iBUS receiver instance.
- `main/protocol/ibus/ibus_slave.c`: active iBUS parser/telemetry slave;
  predictive `ignoreRxBytes` drop removed (§1b).
- `main/protocol/ibus/ibus_protocol.c`: separate echo-verifying/pending implementation.
- `main/rc/failsafe.c`: failsafe state machine and RTH requests.
- `main/nav/nav.c`: GNSS loss and mission RTH entries.
- `main/fc_main.c`: pilot NAV mode selection and control-slot calls.
- `docs/fc/fix-list.md:1038-1047`: documented distinction between iBUS/RX and failsafe trigger sources.
- `/home/felix/Downloads/inav/src/main/rx/ibus.c`: iNav iBUS RX parser.
- `/home/felix/Downloads/inav/src/main/telemetry/ibus.c`: iNav telemetry request/response model.
- `/home/felix/Downloads/inav/src/main/telemetry/ibus_shared.c`: iNav response construction.
- `/tmp/opencode/fc_dump_new.txt`: board config dump used for the values above (verify against the current board before use).

Stale documentation already corrected with this fix:

- `docs/fc/uart-half-duplex-design.md` §3, §9 and §12 no longer claim
  `sendFrame()` waits for TX completion or that count-based echo filtering is
  validated.
- `main/protocol/ibus/AGENTS.md` no longer presents the count-based echo model
  as current behavior.
