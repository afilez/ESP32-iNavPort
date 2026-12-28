# UART Port / Protocol Decoupling and Multi-Instance

Status: design decision and parallel workstream plan.  WS1-WS5 are implemented
in the working tree; WS6 (integration/verification) is wired as described in
section 7.  Hardware and HIL acceptance remain separate items.
Date: 2026-11-06; implementation note 2026-11-07.
Scope: the FC application (`main/fc_main.c`) and the common serial layer.
The bridge application (`main/main.c`) is a peer consumer and must use the same
runtime bindings; its fixed defaults are not a contract for the FC.
Related: `docs/fc/uart-use-cases.md`, `docs/archive/fc/sensor-transport.md`,
`docs/fc/port-deviations.md`, `docs/archive/fc/port-audit-2026-11-06.md`,
`docs/fc/uart-half-duplex-design.md`.

Half-duplex is a protocol/communication mode, not a port direction or
single-wire/native-controller capability. See
`docs/fc/uart-half-duplex-design.md`; it is authoritative where this document
or any deployment profile implies otherwise.

## 0. Decision

A UART port is a resource. The target supplies pins, capability data and
defaults; it does not own a protocol identity. The runtime `serialConfig`
function mask is the only binding source. Every consumer (receiver protocol,
MSP, GNSS, airspeed, ESC/telemetry, bridge) requests a port by function and
owns its parser/state. `TARGET_*` port macros must not appear in drivers.

The state machines are contextual, not file-scope globals. A single-instance
protocol is one context; a multi-instance protocol is an array of contexts.
This makes a later extra instance an extension, not a rewrite.

Decisions fixed by the user:

| Item | Decision |
|---|---|
| IBUS master (`ibus_master`, `ibus_esc`) | single instance; FlySky sensors hang upstream on the master chain; multi-instance deferred |
| IBUS slave / receiver path | dual-instance, following iNav; per-instance parser state |
| MSP | multi-instance (`mspPort_t mspPorts[]`); the USB console is one instance |
| Standalone `src/main/telemetry/` equivalent | stays single-instance (the local iNav branch is also single); RX-embedded telemetry is per RX instance |
| Port/protocol binding | runtime (`serialConfig` function mask), not boot-time role or compile-time target macro |
| State model | context structs; single instance = one context, multi = array of contexts |

This is a debt payment. The following are explicitly out of scope and would be
new debt:

- no new protocols or sensors;
- no new serial-function bit without an iNav citation and explicit confirmation;
- no second transport abstraction parallel to `docs/archive/fc/sensor-transport.md`;
- no `TARGET_*` port macro in a driver;
- no mutable file-scope parser state;
- no "temporary" duplicated parser in a new module.

## 1. iNav local reference survey

Repository: `/home/felix/Downloads/inav` (remote `afilez/inav`).
Checked-out branch: `feature/rx-runtime-data-unified`.

Relevant commits:

- `63c581071` IBUS Phase 2, inline runtime union
- `b2e07c8dc` CRSF Phase 3
- `d6ddce116` SBUS Phase 4
- `65e628d35` SUMD Phase 5
- `d8270a6f4` / `d54d03e6f` / `b979baa1e` FPORT / FPORT2
- `468314537` CRSF multi-instance ISR state fix
- `a6316296b` SBUS multi-instance, ISR global-config removal
- `9ee31baaa` / `f33f70c7c` FPORT / FPORT2 compatibility
- `87c503bce` remove the obsolete `frameData`

### 1.1 Receiver protocols

- `src/main/rx/rx.c:99` `multi_rx_data_t rc_data[MAX_RC_COUNT];`
- `src/main/rx/rx.c:116-118` `rxRuntimeConfig` and `rxRuntimeConfig_2`;
  `rx.c:157-158` `rxConfig_3` (`USE_MULTI_RX_3`).
- `src/main/rx/rx.h:30-31` `MAX_RC_COUNT`; `rx.h:140-153` the
  `rxConfig` / `rxConfig_2` / `rxConfig_3` declarations.
- `src/main/rx/rx.h:371-390` `rxRuntimeConfig_t` with
  `protocolInstanceIndex` and `runtimeData`.
- `src/main/rx/rx.h:352-367` the per-instance union members:
  `ibus`, `crsf`, `sbus`, `sumd`, `fport`, `fport2`.

Migrated to per-instance state:

| Protocol | Evidence |
|---|---|
| IBUS | `src/main/rx/ibus.c:60-68` ("runtime data is now embedded in `rxRuntimeConfig_t.runtimeData.ibus`"), `ibus.c:205` `ibusInit` |
| CRSF | `src/main/rx/crsf.c:55-56` `crsfInstances[MAX_RC_COUNT]` / `crsfInstanceCount`; state in `runtimeData.crsf` |
| SBUS | `sbus.c` uses `runtimeData.sbus`; `a6316296b` removed the ISR global dependency |
| SUMD | `sumd.c` uses `runtimeData.sumd` |
| FPORT | `fport.c` uses `runtimeData.fport` |
| FPORT2 | `fport2.c` uses `runtimeData.fport2` |

Targets that enable dual RX include `FYH750/target.h:393-394`,
`MATEKH743/target.h:127-128`, `FYF411/target.h:38-39`,
`SPEEDYBEEF405MINI`, `OMNIBUSF4` and `SPEEDYBEEF405WING`
(`USE_MULTI_RX`, `MAX_RC_COUNT 2`).

Not migrated (still static, single-instance in this branch):

- `src/main/rx/ghst.c:83-88`
- `src/main/rx/jetiexbus.c:88-98`
- `src/main/rx/mavlink.c:34`
- `src/main/rx/msp.c:32`
- `src/main/rx/spektrum.c:57-72`
- `src/main/rx/srxl2.c:89-112`

So "almost most" means the six mainstream serial receiver protocols above.
It does not include GHST, JetiExBus, MAVLink, MSP, Spektrum or SRXL2.

### 1.2 Telemetry

The standalone `src/main/telemetry/` module is still single-instance in this
branch:

- `src/main/telemetry/telemetry.c:59` registers one `telemetryConfig`.
- `src/main/telemetry/telemetry.h:87` declares one `telemetryConfig`.
- Protocol state is file-scope static, for example
  `telemetry/crsf.c:77-80`, `telemetry/ibus.c:170-176`,
  `telemetry/smartport.c:136-149`, `telemetry/mavlink.c:160-166`,
  `telemetry/hott.c:115-128`.
- The local branch has no multi-instance telemetry commit.

The telemetry carried inside an RX protocol (CRSF, IBUS, SBUS2, FPORT) is
per-instance because it lives in that RX instance's `runtimeData`. This is not
the same as the standalone telemetry module.

### 1.3 Consequence for this project

The project implements CRSF, IBUS and SBUS receivers, all in the six migrated
protocols. The receiver layer must therefore become per-instance. The existing
`main/rx/rx.c` already has per-instance scaffolding (`RX_INSTANCE_MAX`,
`s_openPort[]`, runtime `FUNCTION_RX_SERIAL` + `serialOpen`); the missing part is
per-instance protocol state, starting with IBUS.

## 2. Project debt at design time

This table is the pre-WS1 audit snapshot.  Section 7 records what WS1-WS6
actually wired and which compatibility wrappers remain.

| Area | State at audit | Evidence |
|---|---|---|
| Protocol accessors | `uartRead/WriteMSP/CRSF/CRSFEsc/IBUS` and `uartGet*` are compile-time `TARGET_*` | `main/uart/uart_manager.c:315-492`, `:655-792`; `main/uart/uart_manager.h:22-35` |
| Generic port access | `uartReadPort`/`uartWritePort` are only IBUS-named inline aliases | `main/uart/uart_manager.h:42-53` |
| GNSS | port hardcoded to 1 and uses the IBUS accessor as a generic serial port | `main/nav/gnss_uart.h:21`; `main/nav/gnss_uart.c:68,76,109,130` |
| CRSF telemetry | bound to `uartWriteCRSFReceiver` (`TARGET_CRSF_PORT`) | `main/fc_main.c:1355` |
| Airspeed | `uartReadMSP` (`TARGET_MSP_PORT`) feeds only `mspSensorFeedByte` | `main/fc_main.c:691` |
| FC bridge | fixed sensor port 0 and `TARGET_CRSF_PORT` | `main/bridge/fc_bridge.c:19-20,26` |
| CRSF bridge | `uartReadCRSFEsc` (`TARGET_CRSF_ESC_PORT`) | `main/bridge/crsf_bridge.c:22` |
| IBUS slave | static decoder bound to `TARGET_IBUS_SLAVE_PORT` | `main/protocol/ibus/ibus_slave.c:31-32,92,290` |
| IBUS RX instance | `main/rx/rx_ibus.c:1-12` says two instances cannot be independent; the decoder is static | `main/rx/rx_ibus.c`; `main/rx/rx.c:664-705` |
| IBUS ESC master | `TARGET_IBUS_ESC_PORT` | `main/protocol/ibus/ibus_esc.c:26-27,293,375,398` |
| IBUS master/protocol | `uartReadIBUS`/`uartWriteIBUS` (`TARGET_IBUS_PORT`) | `main/protocol/ibus/ibus_protocol.c:43,184`; `ibus_master.c:95,237` |
| Bridge MSP pump | singleton parser | `main/main.c:49` |
| MSP parser | singleton file-scope state; only the USB console calls `mspFcHandle` | `main/protocol/msp/msp_protocol.c:12-22`; `main/cli/console.c:4264` |
| MSP reply path | `uartWriteMSP` has no caller | `main/uart/uart_manager.c:315`, `:655` |
| Runtime apply | `portConfig` commit stores the table but does not reopen ports | `main/config/port_config.c:450-463` |
| Console pin checks | pin allocation reads `TARGET_PORT1_*` / `TARGET_LP_UART_*` | `main/cli/console.c:3694-3732` |
| Good reference | RX already uses runtime `FUNCTION_RX_SERIAL` + `serialOpen` | `main/rx/rx.c:664-705` |

The old `docs/fc/uart-use-cases.md` statements "MSP is receive-only airspeed",
"two receivers must use the same provider" and "boot-time role binding" describe
the old bridge-era model and are superseded by this document.

## 3. Target model

```
port_config (iNav serialConfig: function mask + baud)
        |
serial_port (usage table: identifier, function, handle; open/close/read/write)
        |
uart_manager (platform UART only; no protocol accessors)
        |
HAL / IDF UART
```

Drivers sit above `serial_port`:

- receiver: `rxRuntimeConfig_t.runtimeData.<protocol>`, one context per RX
  instance;
- MSP: `mspPort_t mspPorts[MAX_MSP_PORT_COUNT]`, one context per MSP port plus
  the USB console instance;
- GNSS/CRSF telemetry/ESC: one context each, bound to a runtime-selected port;
- airspeed: an `MSP2_SENSOR_AIRSPEED` message on an MSP instance; it is not a
  private port type.

Port capability data (pins, UART number, FIFO, DMA, half-duplex, inversion,
baud range) is validated by `serialOpen`; a binding that cannot work is
rejected before the driver starts. Runtime `portConfigApply...` closes and
reopens the affected instances; it must refuse to remap while armed. `save`
persists the table; the runtime apply is not deferred to a reboot.

Pin numbers in a target header are capability declarations, not ownership.
`TARGET_LP_UART_TX` is the LP IO MUX TX pad number (`5` on every C6 target
with LP IO MUX) or `-1` only when the board has no such pad. The default
request is the separate `TARGET_LP_UART_TX_ENABLE` flag: `0` leaves GPIO5 as a
default PWM candidate slot, `1` asks the LP UART driver to claim it. Allocation,
not the capability macro, decides the owner; the full model is in
`docs/fc/pin-resource-architecture.md`.

WS1 freezes the runtime-apply contract:

```c
/* port_config.h: invoked exactly once after a committed table. */
void portConfigSetRuntimeApply(void (*apply)(const serialConfig_t *config));

/* serial_port.h: close/reopen only the changed usage records. */
bool serialApplyConfig(const portConfig_t *view);

/* serial_port.h: live lookup by function. */
serialPortUsage_t *serialFindFirstByFunction(portFunction_t function);
serialPortUsage_t *serialFindNextByFunction(portFunction_t function,
                                            uint8_t afterIdentifier);
```

`portConfigStorageLoad()` deliberately does not invoke the hook: it restores
the table at boot, and the caller opens the ports afterwards. The FC
integration owns the armed check (`rcOutputIsArmed()` in `main/fc_main.c`),
the `uartSetPortConfig()` update and consumer re-initialisation; `serial_port`
owns the usage table and the platform open/close calls only.

## 4. Parallel workstreams

The interface between workstreams must be frozen before parallel work starts.
The dependency graph is:

```
WS0 (contract / tests)
  -> WS1 (serial foundation)
       -> WS2 (receiver: IBUS -> CRSF/SBUS)
       -> WS3 (MSP multi-instance + console)
       -> WS4 (peripherals/sensors; GNSS/CRSF/ESC part after WS1,
               airspeed part after WS3)
       -> WS5 (bridge application; after WS2's ibus_slave context API)
            -> WS6 (integration / verification)
```

| WS | Deliverable | Files owned | Depends on | Acceptance |
|---|---|---|---|---|
| WS0 | Frozen serial contract, capability fields, test stubs, grep guard | `docs/fc/uart-port-decoupling.md`, test headers | - | contract reviewed; baseline tests pass |
| WS1 | Generic per-identifier read/write, function lookup, remove `TARGET_*` protocol accessors, runtime apply | `main/uart/serial_port.*`, `main/uart/uart_manager.*`, `main/config/port_config.*` | WS0 | host tests; no `TARGET_*` in `serial_port`/drivers |
| WS2 | Per-instance RX state; IBUS first, then CRSF/SBUS; remove `TARGET_IBUS_SLAVE_PORT` from RX | `main/rx/*`, `main/protocol/ibus/ibus_slave.*` (RX context), RX protocol files | WS1 | two RX instances with independent parsers |
| WS3 | `mspPort_t mspPorts[]`, `mspSerialInit/AllocatePorts/Process`, console instance, port reply path | `main/protocol/msp/*`, `main/cli/console.*` | WS1 | MSP request/reply on a runtime port; USB + UART concurrently |
| WS4 | GNSS, CRSF telemetry, IBUS ESC and airspeed bound by function | `main/nav/gnss_uart.*`, `main/telemetry/crsf_telem.*`, `main/protocol/ibus/ibus_esc.*`, airspeed handler entry point (`fc_main.c` wiring by WS1/WS6) | WS1; airspeed also WS3 | each consumer moves to a non-default capable port |
| WS5 | Bridge application uses the runtime serial manager; fixed values only as defaults | `main/main.c`, `main/bridge/fc_bridge.c`, `main/bridge/crsf_bridge.c` | WS1; WS2 for the shared `ibus_slave` context API | bridge build/tests; no FC target macro dependency |
| WS6 | Integration, grep guards, HIL/bench handoff | `test/*`, `tools/*` | WS2-WS5 | `tools/target.sh test`, `tools/verify.sh`; guard checks |

Recommended parallel batches:

1. WS0 alone.
2. WS1 alone (one writer; it defines the interface the others compile against).
3. WS2 and WS3 in parallel. WS4 can split: GNSS/CRSF telemetry/IBUS ESC
   after WS1, airspeed after WS3. WS5 starts after WS2 merges the
   `ibus_slave` context API; it must not touch `ibus_slave` before that.
4. WS4 remaining, WS5 and WS6.

Parallelization rules:

- one writer per file; shared-file changes (WS1) are not made from a feature
  workstream;
- `main/fc_main.c` is the integration file; feature workstreams expose
  `init/process` entry points and do not edit it. WS1/WS6 own its wiring;
- `main/protocol/ibus/ibus_slave.*` is owned by WS2 (RX context); WS5 consumes
  the merged context API and does not edit the file;
- no workstream adds a protocol, sensor or function bit;
- no workstream creates a second state machine or parser; it moves the existing
  one into a context;
- every workstream adds its own tests and the grep guard proves no new
  `TARGET_*` in driver code;
- the bridge workstream (WS5) runs after WS2's `ibus_slave` API merge; its fixed
  port values are defaults, never a contract for the FC;
- `docs/archive/fc/sensor-transport.md` remains the sensor transport contract; WS1/WS4
  reuse or extend it, they do not clone it.

## 5. Verification

- Host: `cmake -S test -B test/build && cmake --build test/build`.
- Repo: `tools/target.sh test`, `tools/verify.sh`.
- Grep guard: no `TARGET_*` in `main/rx`, `main/protocol`, `main/nav`,
  `main/telemetry`, `main/uart/serial_port.c`; no file-scope mutable parser
  state in those directories.  Implemented by
  `tools/tests/test_no_target_port_bindings.py` (ctest
  `check_target_port_bindings`), with the waivers listed in section 7.4.
- Functional: two RX instances, two MSP instances, runtime port rebind without
  a rebuild, GNSS/CRSF telemetry/ESC on a non-default capable port.
- Hardware: HIL and bench checks remain separate acceptance items; this
  document does not claim them.

## 6. Deferred / open

- IBUS master multi-instance: deferred; FlySky sensors are chained upstream.
- Standalone telemetry module multi-instance: not present in the local iNav
  branch; not in scope unless explicitly requested.
- A dedicated CRSF telemetry function bit: use the receiver port if sufficient;
  adding a new bit requires an iNav citation and confirmation.
- Capability-profile field set: align with `docs/archive/fc/sensor-transport.md`
  `sensorTransportCaps_t` where the concepts overlap; do not create a second
  capability type without a mapping.
- The non-migrated iNav RX protocols (GHST/MAVLink/MSP/Spektrum/SRXL2) are not
  implemented in this project; no work is planned for them. JetiExBus is
  implemented via the `FUNCTION_RX_SERIAL` provider `JETIEXBUS` (single
  instance; no independent telemetry function bit; paired Ex Telemetry
  responder on the same 125000 8N1 half-duplex link), with ordinary duplex
  UART + external diode combining and non-inverted signalling only. See
  `jeti-exbus-telemetry-design.md`,
  `components/r4-rx-jetiexbus.md` and `components/p5-jeti-ex-telemetry.md`.

## 7. Implementation status (WS6, 2026-11-07)

### 7.1 FC application wiring

Boot order in `main/fc_main.c`:

```
portConfigResolve -> uartSetPortConfig -> serialInit
                  -> portConfigSetRuntimeApply -> rxApplyConfig
                  -> uartInit
                  -> mspSerialInit -> rxInit -> crsfTelemInit(NULL)
                  -> gnssUartInit(s_uartReady)
```

- `uartInit()` opens every non-RX runtime port through `serialOpen()`;
  `mspSerialInit()` then allocates one `mspPort_t` per live `FUNCTION_MSP`
  record.
- `serialSlot()` calls `mspSerialProcess()`.  It dispatches
  `MSP2_SENSOR_AIRSPEED` to `mspSensorProcessPacket()` and Configurator
  requests to `mspFcHandle()`; the old `uartReadMSP()` pitot loop is gone.
  The USB console keeps its own `MSP_TRANSPORT_CONSOLE` context, so console
  MSP and UART MSP are independent.
- `crsfTelemInit(NULL)` binds the telemetry writer from the runtime
  `FUNCTION_RX_SERIAL` record (420000 baud) instead of the target callback.
  A failed re-init clears the previous binding so a remap cannot write CRSF
  frames on a port that no longer carries a CRSF receiver.
- `serialRuntimeApply()` keeps the armed refusal, applies the serial usage
  table, then reallocates MSP contexts and re-runs `rxApplyConfig`/`rxInit`,
  `gnssUartInit()`, `ibusEscInit()` and the CRSF runtime bind.  Consumers do
  not reopen target ports; they consume the WS1 usage table.
- `main/bridge/fc_bridge.c` no longer reads the MSP UART.  Its sensor
  endpoint only refreshes the airspeed cache from the shared sensor store, so
  `mspSerialProcess()` is the single reader of that port.  `mspSensorFeedByte()`
  remains for the bridge application path; the FC does not call it.

### 7.2 Removed accessors

`uartReadMSP`, `uartWriteMSP`, `uartReadCRSF`, `uartWriteCRSF`,
`uartReadCRSFReceiver`, `uartWriteCRSFReceiver`, `uartReadCRSFEsc`,
`uartWriteCRSFEsc` and `uartGetMSP/CRSF/CRSFEsc/IBUS` had no caller after the
WS6 wiring and were removed from `uart_manager.*`.

The IBUS accessors (`uartReadIBUS`, `uartWriteIBUS`, `uartReadIBUSExact`) and
the port-addressed wrappers (`uartReadIBUSPort`, `uartWriteIBUSPort`,
`uartReadPort`, `uartWritePort`) still have bridge/legacy callers
(`ibus_protocol`, `ibus_master`, `rx_crsf`, `rx_sbus`, host tests) and remain
marked in `uart_manager.h`.

### 7.3 Remaining compatibility/default fallbacks

- `main/bridge/crsf_bridge.c` still uses `TARGET_CRSF_ESC_PORT`.  iNav has no
  serial-function bit for a CRSF ESC link, so this is a documented bridge
  default, and the read itself goes through the runtime usage table.
- `main/protocol/ibus/ibus_slave.c` keeps `TARGET_IBUS_SLAVE_PORT` as the
  default identifier for the bridge/shared context; the RX path binds its own
  per-instance context at runtime.
- The FC bridge endpoint table is built once at boot.  The runtime apply
  reinitialises the RX/MSP/GNSS/ESC/CRSF consumers, but it does not rebuild the
  endpoint table; the sensor endpoint is only an airspeed-cache refresh and the
  channel endpoint reads `rxGetChannels()` rather than a stored port.
- `main/uart/uart_manager.c` is plan-first for pin selection: it reads
  `pinPlanGet()` and falls back to `TARGET_PORTn_*` / `TARGET_LP_UART_*` only
  when no valid plan exists. The target macros remain capability
  declarations, not ownership. The LP UART TX claim is gated by
  `TARGET_LP_UART_TX_ENABLE` and the plan, so `TARGET_LP_UART_TX = 5` alone
  does not make GPIO5 a UART-owned pin.
- CRSF telemetry and IBUS slave replies still write on the `SERIAL_RX` port;
  the plan now carries an optional TX pin for those providers (SBUS stays
  RX-only), so the platform UART keeps the old TX behaviour when the pad is
  free.
- `main/rc/rc_output.c` and `main/pwm/pwm_output.c` prefer the fixed-slot plan
  (`pinPlanPwmSlotPin()`) with the same fallback. A rejected slot keeps `-1`;
  later slots keep their original index and pin, and PWM init does not fail
  solely because a slot is unavailable. Timer/frequency-group exhaustion is
  still reported by `halPwmInit()`. `RC_OUTPUT_DYNAMIC_POOL` is 0, so no
  consumer appends, compacts or reindexes slots.

### 7.4 Grep-guard waivers

`tools/tests/test_no_target_port_bindings.py` (ctest
`check_target_port_bindings`) scans `main/rx`, `main/protocol`, `main/nav`,
`main/telemetry`, `main/bridge` and `main/uart/serial_port.c` for
`TARGET_*PORT`/`TARGET_PORTn_*`/`TARGET_LP_UART_*` macros.  Its explicit
waiver list is:

- `main/bridge/crsf_bridge.c`: `TARGET_CRSF_ESC_PORT`
- `main/protocol/ibus/ibus_slave.c`: `TARGET_IBUS_SLAVE_PORT`

Target headers and `main/config/port_config_defaults.h` are outside the scan
roots; they legitimately own the pins and compiled defaults.

### 7.5 Not claimed

The host suite and both IDF builds prove the wiring and the absence of the old
singleton read path.  They do not prove hardware timing: LP UART airspeed,
CRSF/IBUS links, GNSS, the IBUS ESC chain and the armed-refusal bench behaviour
remain hardware/HIL acceptance items.  The FC target still builds with
`TARGET_MAX_RC_COUNT == 1` outside `TEST_MODE`, so two independent RX instances
are exercised only by the host tests and targets that raise the limit.

### 7.6 IBUS receiver and accessory master are separate usages

The IBUS receiver ("slave": decode receiver frames and answer sensor requests
on that RX link) and the IBUS accessory master ("master": discover and poll a
FlySky sensor/ESC chain) are different components on different ports.  iNav has
only the receiver side; the master is a project extension.  The split is a
runtime configuration choice, not a target default.

- **Receiver.** `SERIAL_RX` plus provider `IBUS` on a port.  `fc_main.c`
  registers the 1 kHz `rx-ibus` task only when such a port exists and the task
  body calls `rxServiceIbus()` directly.  `SERIAL_FUNCTION_TELEMETRY_IBUS`
  (bit 9) is only an auxiliary capability of that port: with `RX_SERIAL` it
  decodes to `PORT_FUNCTION_SERIAL_RX`, alone it decodes to
  `PORT_FUNCTION_NONE` and is stored without a consumer.
- **Accessory master.** `PORT_FUNCTION_IBUS_MASTER` is its own UART usage.  It
  encodes the already-reserved iNav wire bit `SERIAL_FUNCTION_UNUSED_1`,
  `1 << 13` (`/home/felix/Downloads/inav/src/main/io/serial.h:47`, the former
  UAV_INTERCONNECT), and is listed in `SERIAL_FUNCTION_LOCAL_PRIMARY_MASK`
  (`main/config/port_config.h`), which is the project rule that a local
  consumer must name an existing iNav bit; no bit above 27 is invented and no
  parameter selects the port.  `fc_main.c` registers a second 1 kHz
  `ibus-master` task only when that usage exists; the task body is
  `ibus_master_service.c` (`configure/init/process`), which runs
  `ibusMasterInit`, `ibusMasterProcess` and `ibusEscProcess`.  It must run at
  1 kHz because `ibus_master.c:20-21` uses a 2 ms inter-action gap and a 10 ms
  reply timeout; the 100 Hz telemetry slot cannot meet that timing.
  `ibusTelemetryProcess()` is not part of this slot: it runs from
  `rxServiceIbus()` while an iBUS RX instance is open.
- **Remap safety.**  Both tasks are registered once at boot.  A committed
  `serialRuntimeApply()` that newly enables IBUS RX or IBUS_MASTER while its
  task was never registered is refused with "requires a reboot"; moving away
  from IBUS is always allowed.

#### Configurator limitation (verified, not modified)

The Configurator function list is static: `/home/felix/Downloads/inav-configurator`
tag `8.0.1`, `js/serialPortHelper.js:15` (`privateScope.rules`, the offered
names) and `:138-168` (`privateScope.functionIDs`, the name-to-bit map).
`functionIDs` jumps from `'IRC_TRAMP': 12` to `'OPFLOW': 14`; there is no id 13,
and `maskToFunctions()` (same file, around line 272) only iterates that map, so
an unknown bit is dropped when a mask is displayed.  There is no
firmware-side registration mechanism: the firmware cannot add the enum to the
Configurator.  With bit 13 set the Configurator will not offer or name
`IBUS_MASTER`, so configuration is CLI-only and uses the existing numeric
mask grammar, which this project does not extend with names:

```
serial <port> 0x2000          # set bit 13 (IBUS master), resolver uses the
                              # IBUS 115200 fallback for the peripheral slot
serial <port> -13             # clear it
```

The `serial` listing prints numeric masks; the name `IBUS_MASTER` appears only
in diagnostics that decode a function.  An edit to another function on the
same port in the Configurator rebuilds the mask from its known ids and would
drop bit 13; use the CLI or patch the fork.  Offering the
entry requires patching the fork to add `'IBUS_MASTER': 13` to both tables;
the external repository is read-only for this project.
