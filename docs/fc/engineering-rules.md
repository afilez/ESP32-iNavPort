# Engineering Rules — Evidence, Behavior and No Invention

Status: mandatory
Applies to: every agent and every implementation task in this repository.

## 0. Prime rule: no self-invention

Every behavior, timing, electrical property, configuration field, wire format
or hardware capability must be extracted from one of the allowed evidence
sources. A plausible design is not evidence. When the reference is silent,
mark the item `UNKNOWN` and resolve it; never fill the gap with an invented
assumption.

Self-invention is not a shortcut; it is a defect class with catastrophic
potential. Treat any unsourced behavior or hardware assumption as a P0
blocker. A refactor that drops a `TARGET_*` electrical contract is incomplete,
even if the code still compiles and the runtime configuration looks correct.

### Case: IBUS shared-link open-drain regression

The IBUS-specific target carried `TARGET_PORT0_OPEN_DRAIN 1`. The target
refactor merged it into `FC_C6_GY87` without carrying that property, and the
UART TX became push-pull. iNav's STM32F4 driver uses `IOCFG_AF_OD_UP`
(open-drain with pull-up) for `SERIAL_BIDIR`
(`src/main/drivers/serial_uart_stm32f4xx.c:293-301`), and iNav selects
`SERIAL_BIDIR` for the shared IBUS RX/telemetry port
(`src/main/rx/ibus.c:225-238`, `src/main/telemetry/ibus.c:313`). The result:
4-byte telemetry requests still passed, 32-byte servo frames were corrupted,
and the receiver showed no channel input. The invented assumption "push-pull
is fine because the port is runtime-configurable" was the defect.

### Case: candidate output table mistaken for active mixer demand

A target lists PWM-capable candidate pins. The active mixer may use only a
subset. Treating every candidate as an active SERVO request made a four-output
airframe reserve eight servo slots, reported false ADC/UART conflicts, and made
`resource` print candidate pins as allocated outputs.

Rule: a candidate is not an allocation. PWM pin requests come from the active
motor/servo mixer demand; unused candidates stay FREE and do not conflict. A
conflict on an active output is resolved by priority, and if the accepted output
count becomes insufficient the firmware sets `ARMING_DISABLED_PWM_OUTPUT_ERROR`
and refuses arming. It must not invent extra outputs, move/compact slots, or
silently ignore the shortage.

## 1. Purpose

These rules exist because unsupported assumptions have repeatedly been turned
into requirements. A claim is not acceptable merely because it sounds plausible.
Every behavioral claim must come from the reference implementation, from the
user's explicit report, from TARGET documentation, or from test evidence.

This is not a clean-room process. The iNav tree is an allowed and authoritative
reference. Clean-room isolation is not required. Behavioral fidelity is required.

## 2. Source of truth

Use these sources in this order:

1. User-reported observable behavior and configuration.
2. iNav 8.0 reference behavior for protocol, state machines, units, timing and
   error handling.
3. TARGET documentation, pin/capability definitions and schematic facts.
4. Test output, HIL logs and bench captures.
5. Current project implementation.

The current project implementation is not evidence for what the target behavior
should be. It only describes what currently exists.

## 3. User statements are facts

If the user says a setting is enabled, a page is configured, a signal is present
or an observation occurred, do not replace that statement with an assumption
such as "the default is invisible", "the user probably did not configure it", or
"the hardware probably differs".

When a user fact conflicts with a code-path expectation, report the conflict and
trace the code. Do not dismiss the user fact.

## 3.1 Connected hardware is primary evidence

When the board is connected, read the live configuration before analysis.
Do not infer configuration from defaults, from the Configurator UI, from an
earlier session, or from an assumption about what the user probably configured.

Use the existing tools in the tree, for example:

- `tools/msp_probe/msp_probe.py` for MSP and CLI readback;
- `tools/tcp_serial_bridge.py` only when a Configurator needs the port;
- direct CLI commands for parameters and runtime state.

Record the raw reply, the layout index and the item index. A claim such as
"the user did not enable it" or "the default is invisible" is prohibited when
the board is available and the actual value can be read.

If the board is not connected, say `BOARD_UNAVAILABLE`; do not replace the
missing readback with an assumption.

## 4. Behavior must be extracted, not invented

Before implementation, extract the reference behavior into an explicit record:

- states and state owners;
- entry and exit conditions;
- guards and preconditions;
- inputs, outputs, units and ranges;
- timing and scheduling;
- failure, recovery and abort behavior;
- arming and safety gates.

The extraction may cite iNav file and symbol names. It must not add behavior that
the reference does not define.

If the reference is silent or ambiguous, mark the item `UNKNOWN` and resolve it
by reading the reference or asking the user. Do not fill the gap with a design
invention.

## 5. Evidence classes

Every nontrivial claim must be classifiable as one of:

| Class | Meaning |
|---|---|
| `USER_FACT` | Explicit user report or configuration statement |
| `REFERENCE_BEHAVIOR` | Derived from iNav 8.0 source behavior |
| `TARGET_FACT` | TARGET define, schematic, datasheet or capability table |
| `TEST_EVIDENCE` | Host test, SIL, HIL, bench capture or flash log |
| `IMPLEMENTATION` | What the current project code actually does |
| `UNKNOWN` | Not established |

A conclusion without a class and a citation is not a conclusion.

## 6. Prohibited unsupported claims

The following are prohibited unless supported by exact evidence:

- "The user did not configure it."
- "The default is invisible/disabled, so the user is wrong."
- "The hardware does not support it."
- "This is a hardware difference."
- "It is impossible to implement iNav behavior."
- "There is no data."
- "The sensor is absent" when the source of the claim is not TARGET evidence.
- "A safe fallback is needed" when the reference defines an arming gate or a
  different state transition.

Use "current implementation lacks X" instead of "X is impossible" when X is a
software gap. A physical limitation requires a TARGET/schematic/test citation.

## 7. Implementation gap versus target behavior

Keep these separate:

- **Target behavior**: what the reference requires.
- **Current implementation**: what this tree currently does.
- **Gap**: the concrete difference.

Never let a current implementation gap redefine the target behavior. For
example, a compile-time stub, a missing caller, a two-entry address table or a
missing OSD case describes the gap; it does not define what the feature should
do.

## 8. Required issue record

Every issue analysis must use this shape:

```text
Symptom:
Reference behavior:
Current implementation:
Evidence:
Gap:
Verification required:
```

`Reference behavior` and `Evidence` may not be empty. If either is unknown, the
record must say `UNKNOWN` and must not proceed to implementation.

## 9. Orchestrator duties

The orchestrator must:

- reject a task that asks for a behavior not present in the reference or user
  requirement;
- require source citations for behavior claims;
- require TARGET evidence for hardware claims;
- distinguish a software gap from a protocol or hardware limitation;
- verify test evidence before accepting a completion claim;
- never use "user did not configure", "hardware difference" or "impossible" as
  a substitute for investigation.

## 10. Scope

These rules apply to OSD, IBUS telemetry, fixed-wing launch, RTH, failsafe,
arming gates, MSP/CLI surfaces and every future feature. They do not require a
clean-room rewrite and they do not prohibit reading iNav source.
