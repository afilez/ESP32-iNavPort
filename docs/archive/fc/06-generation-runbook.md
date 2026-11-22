> Historical record. Superseded; not a current source.

# Generation Runbook — Parallel Dispatch

Status: draft for approval
Parent: `docs/fc/01-component-plan.md`
Rules: `docs/fc/05-single-session-generation.md`

This document is the operator manual. It says how to hand one segment to one
subagent, in parallel, and how to accept the result without reading the whole
plan.

---

## 1. Unit of dispatch

One row of a component document §10 = one segment = one subagent session.
44 segments total. Dispatch only: the main session implements nothing; a
segment that needs clarification returns a question instead of guessing.

| Batch | Segments |
|---|---|
| 0 | F1a, F1b, F1c + L-1 bootstrap items |
| 1 | B1, B2, T1, T2 |
| 2 | M1, H1, H2, H3, H4, H5, C1, O1, O2, N1, N3, N4 |
| 3 | M2, M3, S1, S2, S3, C2, O3a, O3b, O4, N2a, N2b, P2, P3 |
| 4 | M4, S4, C3, C4, O5 |
| 5 | P1, N5a, N5b, N6, P4, T3, T4 |
| 6 | integration and acceptance |

A segment is ready when every header it reads is frozen and every dependency
segment has a `component complete` or `segment complete` record.

## 2. Parallelism rules

- Within a batch, all segments may run at the same time.
- A later batch may **generate** as soon as its headers are frozen, but its
  **acceptance** waits for the previous layer.
- Two segments must not edit the same file. The conflict surface is owned as
  in `01` §7: `main/CMakeLists.txt` and Kconfig by B1, `rc_output.c` by O3,
  `test/CMakeLists.txt` by B2, `main/main.c`/`fc_main.c` by integration.
- A segment that needs a change outside its ownership stops and returns a
  contract gap; it does not patch.

## 3. Task prompt template

Use this exactly; do not add facts (units, signatures) to the prompt, only
paths.

```
Generate segment <ID><seg> of component <ID>.

Read only:
- docs/fc/components/<ID>-<slug>.md
- docs/fc/02-coordinate-and-units.md §6, §7, §9 (or main/math/units.h)
- <frozen headers listed in §10 "Reads">
- <own test file>
Do not read the program scheme, milestone documents, 01/03/04/05/06, or any
other component document.

Produce: <files from §10>.
Constraints: no float/double in main/math, main/attitude, main/control,
main/nav; no libm; all arithmetic through F1; do not edit a frozen header;
static state only; no dynamic allocation.

Acceptance: <command from §10>.
Output exactly: files changed; build command and exit code; test command and
pass/fail counts; deviations; next segment.

Write docs/fc/evidence/<ID>/<seg>-record.md using the template in 05 §6.
```

## 4. Acceptance loop

1. Read the record, not the transcript.
2. Re-run the two commands from the record.
3. Check the diff against §3 of the component document (interface is
   normative).
4. Reject on any of: interface drift, missing test for a failure path, a new
   `float`, a frozen header edit, or no record.

A rejected segment is regenerated alone. Two failures on the same segment
means the component document is ambiguous: stop, fix the document, then
regenerate.

## 5. Failure and escalation

| Failure | Action |
|---|---|
| Build fails | fix inside the segment; if the cause is a contract, stop and report |
| Test fails on the intended behaviour | fix the segment, never weaken the test |
| Test fails because the spec is wrong | stop, report the contradiction with both sections |
| Two segments need the same change | one owns it, the other waits for the next batch |
| Three attempts fail | escalate as a contract defect; L0 review; do not continue |
| A parameter has no numeric range in §3 | return a document defect; do not guess a range |

No `git checkout`-style rollback. A failed segment is replaced by a new
commit on top, with the record naming the failure.

## 6. Evidence

All evidence lives under `docs/fc/evidence/` (see its README):

- `<component>/<seg>-record.md` per segment;
- `baseline/` for the L-1 snapshot;
- `G-F1a/`, `G-F1b/` for the numerical and cycle gates;
- `V0/` … `V5/` for milestone acceptance captures.

A gate is closed only when the referenced files exist and the commands in them
reproduce the stated result.

## 7. Batch close

After every batch:

1. every segment has a record;
2. `tools/verify.sh` exits 0;
3. the layer exit from `01` §8 is captured;
4. the next batch's headers are frozen.

If a batch closes with an open deviation, the deviation is listed in
`docs/fc/evidence/<batch>/open.md` and carried into the next batch as a named
risk. It is never silently dropped.

## 8. Do not

- Do not send a second component into a session "while it is warm".
- Do not paste a contract into a prompt; link the path.
- Do not let a segment edit `main/CMakeLists.txt`; submit a source-list patch.
- Do not accept "tests pass" without the command and the count.
- Do not start L0 before G-F1a, or V1 before G-F1b.
