> Historical record. Superseded; not a current source.

# Single-Session Generation Protocol

Status: draft for approval
Parent: `docs/fc/01-component-plan.md`
Applies to: every generation task under `docs/fc/components/`

## 1. Rule

One **segment** per subagent session. A segment is the smallest unit that
produces a compilable, testable increment. A component has one or more
segments; a segment never spans two components.

A session is not allowed to "continue from memory". If a segment cannot finish,
it is split and the split is written into the component document before the
next attempt.

The main session never implements a segment. It dispatches, verifies the
record, and closes the batch. Development happens only inside subagent
sessions; a plan that assumes one main session writes the tree is invalid.

## 2. Context budget

| Input | Limit |
|---|---|
| Component document | <= 200 lines |
| Contract files (units + dependency headers) | <= 4 files, <= 400 lines |
| Task prompt | <= 60 lines |
| Total input | <= 10k tokens |
| Output (code + tests) | <= 1500 lines |

If a segment would exceed the budget, split the segment. Do not extend the
session.

## 3. Required reading (whitelist)

A segment reads only:

1. its component document `<id>-<slug>.md` (whole file);
2. `docs/fc/02-coordinate-and-units.md` §6, §7 and, for golden vectors, §9;
   or the frozen `main/math/units.h` once it exists;
3. the frozen headers it includes, and nothing else from those modules;
4. its own test file and the mocks it uses.

Forbidden in a segment session:

- `docs/fc_development_scheme.md`;
- `docs/fc/v0-*.md` … `docs/fc/v5-*.md`;
- `docs/fc/01-component-plan.md`, `03-interface-and-acceptance.md`,
  `04-foundation-bootstrap.md`;
- any other component document.

Rationale: the program documents are for humans and for contract freezes. A
generation session that reads them spends tokens on restatement and risks
picking a stale copy of a fact.

## 4. Segment definition

Every multi-segment component document ends with the §10 table. A
single-segment component may omit it and use the default row in README §6.

```
## 10. Generation segments

| Seg | Produces | Reads (beyond §3) | Acceptance | Est. lines |
|---|---|---|---|---|
| 1 | ... | ... | ... | ... |
```

Most components have one segment. A component is split when one of these holds:

- more than 20 public functions;
- more than 600 lines of implementation;
- two independent algorithms (e.g. parser and configuration protocol);
- acceptance requires two different environments (host and board).

Known multi-segment components:

| Component | Segments | Reason |
|---|---|---|
| F1 | 3 | primitives, transcendental wrappers, composition |
| O3 | 2 | MANUAL parity, STAB/NAV mixing |
| N5 | 2 | state machine, RTH/loiter logic |
| N2 | 2 | version poll, CFG sequence |

## 5. Mandatory session output

A segment returns exactly these five items:

1. files changed (paths);
2. build command and exit code;
3. test command, pass/fail counts;
4. deviations from the component document (none, or a list);
5. next segment id, or `component complete`.

No evidence means the segment is not complete.

## 6. Handoff record

Each completed segment writes
`docs/fc/evidence/<component>/<seg>-record.md`:

```
# <component> / <seg>
Input revision: <header hash or doc date>
Produced: <paths>
Build: <command> -> exit <code>
Tests: <command> -> <pass>/<fail>
Deviations: none | <list>
Next: <seg id> | component complete
Open questions: none | <list>
```

A later session reads only the component document, the last record, and the
headers. It never reads an earlier session transcript.

## 7. Anti-drift rules

- A task prompt references paths; it never restates units or signatures.
- Every segment ends with a record; "continue from memory" is not allowed.
- If a fact is needed by two components, it lives in a contract header or in
  `02-coordinate-and-units.md`, never in a prompt.
- A component document must be self-contained for its segments: a reader with
  only §3 and §10 must be able to implement it. If not, the document is
  incomplete.
- A change to a frozen header invalidates the records of every segment that
  included it; those segments are re-run, not patched.

## 8. Component document size

| Section | Target lines |
|---|---|
| Header + purpose + responsibilities | <= 25 |
| Interface + numeric ranges | <= 70 |
| Behaviour + errors | <= 40 |
| Budget + tests + evidence | <= 40 |
| Open questions + segments | <= 25 |
| Total | <= 200 |

A document over 200 lines is split by segment, not by trimming the contract.

## 9. No separate task plan

The component document is the implementation plan. Do not create a second
task-plan document per component. A gap is fixed in §3, §4 or §7 of the
component document, never restated in a new file. A second copy of a fact is a
future drift.

Exception: F1 may reach 280 lines because it carries the call-site inventory
that proves the operator set is complete. It is read once per F1 segment, not
once per component.
