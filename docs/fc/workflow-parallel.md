# Parallel Work — Isolated Task Copies and Automatic Merge

Status: operational
Tool: `tools/work.sh`
Board: `docs/fc/TASKS.md`
Progress: `tools/progress.sh` → `docs/fc/PROGRESS.md`

This is the operator manual for running several task agents at the same time on
one working tree. Each task works on its own copy inside the project. Merging
is automatic: `tools/work.sh enqueue` gates a finished task and queues it, and
`tools/work.sh daemon` merges queued tasks in the background (dry-run, apply,
integration gate, `patch -R` rollback). There is no per-batch merge barrier:
dispatch and merge run at the same time, and the orchestrator never has to come
back to merge a batch. No human merge step and no `git checkout`-style rollback
is used.

Related: `docs/fc/06-generation-runbook.md` (dispatch, prompts, evidence),
`docs/fc/07-plan-convergence.md` (gap loop).

---

## 1. Roles

| Role | Does | Does not |
|---|---|---|
| Orchestrator | dispatch tasks, keep `tools/work.sh daemon` running, read `.work/daemon.log` and `.work/failures.log`, refresh the shared-file queue, report progress | write code inside a claimed task; merge by hand |
| Task agent | claim one task, edit only its claimed files, self-test inside its copy, run `diff` and `enqueue`, report | edit files it did not claim, run IDF builds, touch the integration tree, merge |
| `tools/work.sh enqueue` | stale-check the patch, run `gate`, queue the id, mark the row `IN_REVIEW` | queue a stale or failing patch |
| `tools/work.sh daemon` | pick queued ids in board order, `rebase` after a base advance, `gate`, `merge`; mark failures `BLOCKED` and keep going | dispatch work, edit a task copy, stop on a single failure |
| `tools/work.sh merge` | dry-run, apply, integration gate, rollback on failure, base refresh, `MERGED` state | run while the daemon is active, bypass the gate or a stale-gate check |

No agent edits outside its claimed files. A task that needs a file it did not
claim stops and reports a claim request; it does not patch around it.

## 2. Directory layout

```text
.work/
├── base/                    # snapshot of the integration tree (source only)
├── <task-id>/               # one full source copy per active task
├── patches/<task-id>.patch  # claim-filtered diff base -> task, made by `diff`
├── gates/<task-id>.gate     # last gate result and the patch/base it tested
├── queue/<task-id>          # enqueued ids waiting for the daemon
├── logs/                    # gate, merge, verify and rebase logs
├── failures.log             # append-only failure records
├── daemon.log               # daemon transcript: every rebase/gate/merge line
├── daemon.pid               # daemon pid; its flock is the single-instance lock
├── daemon.run               # run flag, removed on clean shutdown
├── base.rev                 # monotonic base revision (stale-gate marker)
├── integration.lock         # serializes merge/gate access to the base
└── idf-build.lock           # serializes IDF builds (1 at a time)
```

`.work/base` is the merge base. Task copies are never converted into git
worktrees: the repository carries large uncommitted and untracked state, so the
copy is taken with `rsync` from the filesystem, not from git. The merge base
advances only after a merge passes `tools/verify.sh`.

## 3. Disk budget and why /tmp is banned

The filesystem is ext2/ext3-like: no reflink, no copy-on-write. Every copy is a
full physical copy.

| Item | Size |
|---|---|
| Source tree, no build dirs | ~7 MB |
| One task copy | ~7 MB + `test/build` ~26 MB |
| One IDF build tree | ~200 MB |

The snapshot excludes `build/` and `build_*/` (any depth), `.git/`, `.work/`,
`.cache/` and `bench/` (local bench scratch, untracked). A fresh `base` measures
about 7 MB; if it is larger, something large is being copied that should not be.

Rules:

- Task copies live at `.work/<task-id>/`. Never in `/tmp`: `/tmp` is on the
  small root filesystem and a 200 MB build there fills it.
- Only host tests are built inside a task copy (`test/build`). IDF builds
  (200 MB each) run only in the integration tree, one at a time.
- Keep at most 4 task copies alive (§6). Reclaim with `tools/work.sh clean`.

## 4. Task lifecycle

```text
claim -> work -> self-test -> diff -> enqueue -> (daemon: rebase -> diff -> gate)* -> merge -> cleanup
```

| Step | Owner | Command / action |
|---|---|---|
| claim | orchestrator | `tools/work.sh claim <id>`; record the row as CLAIMED |
| work | task agent | edit only claimed files inside `.work/<id>/` |
| self-test | task agent | `cmake -S test -B test/build && cmake --build test/build -j` then `ctest` in the task copy; report command, exit code, pass/fail counts |
| diff | orchestrator or task agent | `tools/work.sh diff <id>` writes `.work/patches/<id>.patch`, filtered to the row's `Claimed files` |
| gate | `work.sh` | `tools/work.sh gate <id>`: recompute the filtered diff, refuse a stale patch, then host build + ctest in the copy, compared with the recorded base test count |
| enqueue | task agent | `tools/work.sh enqueue <id>`: stale-check, `gate`, write `.work/queue/<id>`, mark the row `IN_REVIEW`. This is the task agent's last step |
| rebase | daemon | `tools/work.sh rebase <id>`: only after the merged base advanced; stale-check the patch, re-copy base, re-apply, regenerate the patch |
| merge | daemon | `tools/work.sh merge <id>`: re-check the patch sha and base rev, dry-run, apply, `tools/verify.sh`, rollback on failure |
| cleanup | orchestrator | `tools/work.sh clean <id>` after the merged tree passes and the patch is archived |

The loop is `claim -> work -> enqueue -> daemon merges`. `enqueue` is the
hand-off point: after it returns 0, the task agent reports and is free to take
another task while the daemon works. No orchestrator call is needed between a
task finishing and its merge.

The order is fixed: `diff` before `enqueue`, and `rebase` before the next
`diff`.

- `diff` after `rebase`, never before: the patch is a claim-filtered diff against
  the **current** base, so a patch produced before the base moved carries base
  drift.
- `enqueue` runs `gate` itself, so a task agent never has to call `gate`
  separately. A gate is bound to one patch hash and one base revision; both must
  still match at `merge` time.
- `rebase` only when a merge advanced the base. The daemon detects that from the
  gate's `base_rev` and runs `rebase -> diff -> gate -> merge` on its own. A
  rebase always invalidates the gate, so a `gate` must follow it.

A task agent never writes the integration tree. The patch is the only channel
into it. `tools/work.sh apply` still exists for a deliberate manual apply, but
`merge` is the normal path and is owned by the daemon.

## 5. File claims and shared files

- A claim names the files the task will touch. The claim is exclusive: two
  active tasks may not list the same file.
- `TASKS.md` carries the claim in `Claimed files`.
- A needed change to a file nobody claimed is requested from the orchestrator.
- A needed change to a file claimed by another active task is a conflict:

| Situation | Action |
|---|---|
| Shared file, change is small and independent | orchestrator makes the change in the integration tree, runs `tools/verify.sh`, then each task runs `tools/work.sh rebase <id>`; the patch is preserved and re-applied if clean |
| Shared file, change is entangled | serialize: the second task waits, state stays BLOCKED with `Depends on` naming the first |
| New file, no owner | orchestrator adds it to the claimant's list; the claimant is the only writer |

Shared-file queue lives in `TASKS.md`; the queue is the ordered list of
serialized changes to files with more than one interested task.

### 5.1 Why the patch is claim-filtered

`base` advances after every successful merge. A task claimed at base rev N but
merged after rev N+1 has, in its copy, all the changes the other tasks merged
meanwhile. A raw `diff -ruN base <id>` therefore reports those unrelated base
changes as part of the task patch. `rebase` re-applies the patch on a base that
already contains them, so the stale hunks revert newer integration content —
this is what happened to `r1-msp` and `r1-pwm` in round 1.

`diff` avoids that at the source: it reads the `Claimed files` column of the
task row, normalizes the entries to repo-relative paths, and diffs only those
paths.

- Entries are backtick-quoted and comma-separated; `*` globs are allowed.
- Globs are expanded against both `.work/base` and the task copy, so additions
  and deletions still appear; matching directories are walked and `build/`,
  `build_*/` are skipped.
- Duplicate paths are collapsed and the order is deterministic.
- When the row or its `Claimed files` cell is missing or matches nothing, `diff`
  warns on stderr and falls back to the unfiltered tree diff. A patch produced
  that way is still accepted, but it carries base drift, so fix the row instead
  of relying on the fallback.

Because filtering is applied when the patch is written and again whenever it is
recomputed (`gate`, `rebase`, `merge`), a patch that only touches unclaimed
files is reported as "no changes in the claimed files" rather than merged.

## 6. Concurrency policy

| Limit | Value | Reason |
|---|---|---|
| Active task copies | 4 | disk; 4 × ~33 MB is comfortable |
| IDF builds | 1 at a time | 200 MB per build tree, slow; `merge` holds `idf-build.lock` while `tools/verify.sh` runs, and `build-lock` is the manual form |
| Host tests | per task copy | independent `test/build` per copy, no shared state |
| Integration access | 1 at a time | `merge`, `gate` and `rebase` hold `integration.lock`; the base is read and advanced under it |
| Merge | serial, daemon only | one daemon, one merge at a time; `merge`, `queue` and `round` refuse to run while the daemon is active |
| Merge order | `TASKS.md` dependency order | the daemon walks the queue in table order plus `Depends on`; an id whose dependency is not MERGED waits |
| Dispatch | parallel with merge | `claim`, edit and `diff` take no merge lock; `enqueue` gates under `integration.lock` and waits its turn, then returns |

Merging is serial, because the base and the integration tree are shared. Dispatch
is not: task copies, host test builds and gates on separate copies run in
parallel, and the queue lets a finished task step aside instead of waiting for a
batch merge.

An IDF build is required for a task only when the change is target- or
hardware-specific. Otherwise host tests plus `tools/verify.sh` in the
integration tree are the gate.

## 7. Gate

`tools/work.sh gate <id>`:

1. Recomputes the claim-filtered diff of the task copy to a temporary file and
   compares its hash with the stored patch. A stale patch is refused with
   `stale patch: the task copy no longer matches <patch>; run: bash tools/work.sh
   diff <id>` and no test is run.
2. Builds the host tests inside the copy and runs
   `ctest --output-on-failure`.
3. Compares the `tests failed out of N` count with the base count recorded in
   `.work/base.testcount` (measured once per base revision). Fewer tests is a
   regression and fails the gate; more is allowed.
4. Writes `.work/gates/<id>.gate` with `result`, `patch_sha`, `base_rev`,
   `tests`, `base_tests` and `time`. `patch_sha` is the hash of the
   claim-filtered patch the copy produced at gate time.

A gate is stale when the patch file hash changes, when a freshly recomputed
filtered diff no longer matches the recorded `patch_sha`, or when `base.rev`
advances (another merge). A merge refuses a stale gate and prints the required
`rebase`/`diff`/`gate` command. `merge` never repairs a stale gate itself; the
daemon repairs it explicitly by running those three steps, in that order, before
it retries the merge.

The gate is a test-set regression check, not an acceptance claim. Acceptance
evidence stays in `docs/fc/evidence/` and is summarised by
`tools/progress.sh`.

## 8. Automatic merge

The normal path is `tools/work.sh daemon`, running next to the task agents. It
is the only merger. `tools/work.sh merge` refuses to run while the daemon is
active (the refusal names the running pid), and so do `queue` and `round`;
stop the daemon first if a manual merge is really needed.

The daemon holds `.work/daemon.pid` with `flock` (single instance, no stale-pid
false positive), touches `.work/daemon.run`, and loops. One pass:

1. Reads the queue and orders the ids by `TASKS.md` row order.
2. Skips an id whose `Depends on` entry is not MERGED (it stays queued) and
   drops an id that is already MERGED.
3. If the gate is current (passed, same patch hash, same `base.rev`), merges
   directly. Otherwise the base advanced: runs `rebase`, then `diff`, then
   `gate`, and merges if the gate passes.
4. On success, deletes the queue entry and marks the row MERGED.
5. On failure, logs it, removes the queue entry, marks the row BLOCKED, and
   continues with the next id.
6. Sleeps `interval` seconds (default 5, `daemon [--once] [interval-seconds]`),
   so the loop never busy-spins. `--once` runs a single pass and exits, which
   drains the queue by hand without leaving a process behind.

One merge at a time is enforced by `integration.lock`, and one IDF build at a
time by `idf-build.lock`, exactly as for a manual merge. `merge` therefore keeps
its semantics:

1. Re-checks the gate: present, passed, `patch_sha` equal to the patch file
   hash, `patch_sha` equal to a freshly recomputed claim-filtered diff, and
   `base_rev` equal to the current base revision. A patch/base mismatch is
   reported as `rebase required: ...` with the exact command to run, not as a
   raw `patch` failure.
2. Dry-runs the patch against the integration tree; a conflict writes a failure
   record and leaves the tree unchanged.
3. Applies the patch with `-p1 --forward --fuzz=0`.
4. Runs `tools/verify.sh` in the integration tree; the log is
   `.work/logs/verify-<id>.log`.
5. On failure: reverses **only this task's patch** with `patch -R`, records the
   failure in `.work/failures.log`, and exits non-zero. Nothing else is rolled
   back, no git command is used.
6. On success: refreshes `.work/base` with `rsync`, increments `base.rev`,
   clears the cached base test count, deletes the gate, and marks the row
   MERGED in `TASKS.md`.

`merge` is idempotent: a row already marked MERGED is a no-op.

## 9. Failure policy — a failure does not block the queue

- A gate, rebase or merge failure is recorded and the queue continues to the
  next eligible task. The daemon never exits because of a task failure.
- `.work/failures.log` is tab-separated: `time`, `stage`
  (`enqueue`, `gate`, `merge`, `refresh`, `daemon`), `task`, `detail`. The
  daemon adds a `daemon` record when it drops a queue entry.
- `tools/work.sh failures` prints the summary and the records.
- `tools/work.sh round` clears the log at the start, processes every
  TODO/IN_REVIEW row synchronously, and prints `<n> merged, <m> failed
  (<k> skipped)` plus the failure summary. It is the old batch path; use it
  only with the daemon stopped.
- A failure also marks the row `BLOCKED` and drops its queue entry, so the same
  broken patch is not retried every five seconds. Fix the copy, run `diff`,
  `enqueue` again; the daemon picks it up on the next pass.
- A failed task keeps its copy and its patch for inspection. Do not delete the
  copy to "clean up" a failure and do not retry blindly: read the failure and
  the verify log first.
- Three failures on one task means the task is underspecified: stop, fix the
  task description, then re-claim.
- No `git checkout`-style rollback and no commits are used to undo work. A bad
  merge is corrected by `patch -R` of that patch (automatic) or by a reviewed
  follow-up patch.

## 10. Run workflow

```bash
# once, after the integration tree passes tools/verify.sh
bash tools/work.sh init

# orchestrator: start the merger once per session, then dispatch tasks
nohup bash tools/work.sh daemon 5 >/dev/null 2>&1 &   # 5 s between passes
bash tools/work.sh daemon-status

# each task agent, in its own copy
bash tools/work.sh claim <id>
# ... edit only claimed files, build and run host tests ...
bash tools/work.sh diff <id>       # claim-filtered patch against the current base
bash tools/work.sh enqueue <id>    # stale-check + gate + queue; last step

# orchestrator, any time (no barrier, no batch)
bash tools/work.sh daemon-status   # pid, run flag, queued ids, base rev
bash tools/work.sh daemon-log 40   # what the daemon did; 0 = whole log
bash tools/work.sh failures        # inspect what failed
bash tools/work.sh status          # copies, patches, gate state, queue
bash tools/work.sh daemon-stop     # clean SIGTERM shutdown
```

A task cycle is `diff -> enqueue`, and the daemon turns an enqueued id into
`(rebase -> diff -> gate)* -> merge`. The rebase group repeats once per base
advance and is run by the daemon, never manually before it is needed. It is
never `diff` before `rebase`: that captures base drift into the patch (see
§5.1).

`enqueue` walks nothing; it handles exactly one id. The daemon walks the queue in
`TASKS.md` table order, and an id is selectable when every task id named in its
`Depends on` is MERGED. An id that is queued but blocked stays queued and is
logged as `skip <id>: waiting on <dep>` once per pass.

After a successful merge the base advances, so every other gate becomes stale.
The daemon handles that: for the next queued id it runs `rebase`, `diff` and
`gate` against the new base before merging. A patch that cannot be re-applied is
`BLOCKED` and dropped from the queue; re-enqueue it after fixing the copy.

`queue` and `round` still exist for a manual, synchronous drain (for example
before a release when the daemon is stopped). They walk the board instead of the
queue and merge eligible TODO/IN_REVIEW rows. Do not run them while the daemon
is active.

## 11. Rebase

`tools/work.sh rebase <id>`:

1. Recomputes the claim-filtered diff of the current copy and requires it to
   match `.work/patches/<id>.patch`. On mismatch it refuses with `rebase:
   refusing: the stored patch is stale relative to the task copy`, keeps the
   copy untouched and exits non-zero. Run `diff` first.
2. Invalidates the gate.
3. Replaces the copy with a fresh copy of `.work/base`.
4. Re-applies the preserved patch inside the copy if it applies cleanly;
   otherwise it keeps the clean copy and reports the patch path. Re-run `diff`
   and edit the copy to resolve the conflict; the original patch is not lost.
5. On success, regenerates the claim-filtered diff from the re-applied copy and
   overwrites the patch, so the stored patch is clean for the new base. Run
   `gate` afterwards; the gate was invalidated.

The daemon runs this automatically (then `diff` and `gate`) when a queued gate
was recorded against an older `base.rev`. Run it by hand only with the daemon
stopped.

## 12. Progress

`tools/progress.sh` reads `docs/fc/acceptance.yaml`, computes strict and
achievable progress, and writes `docs/fc/PROGRESS.md`.

```bash
bash tools/progress.sh            # human table
bash tools/progress.sh --json     # machine output
bash tools/progress.sh --summary  # one line, used by tools/verify.sh
```

Rules:

- Strict PASS means every required evidence type is `pass`; any `missing` or
  `fail` keeps the checkpoint out of the strict numerator.
- A blocked checkpoint needs hardware that is not on the bench (no IMU,
  barometer/magnetometer, GNSS, ESC, or flight). It is excluded from the
  achievable denominator and reported separately.
- Progress never fails a build. `tools/verify.sh` appends the one-line summary
  and still fails only on its own gates.
- `tools/progress.sh` exits non-zero only on a malformed ledger.

## 13. Snapshot rule

`.work/base` is created by `init` and refreshed automatically by `merge` after
`tools/verify.sh` passes. It is never refreshed from a tree that has not passed
the gate, and never while another merge holds `integration.lock`.

A stale `base` produces patches with false context. If `base` is older than the
last verified merge, run `init` manually only after the integration tree passes
`tools/verify.sh`; otherwise `rebase` the task onto the current base.

## 14. Command reference

```bash
bash tools/work.sh init                    # create .work/ and snapshot base
bash tools/work.sh claim <id>
bash tools/work.sh diff <id>               # claim-filtered patch -> .work/patches/<id>.patch
bash tools/work.sh gate <id>               # stale-patch check + host ctest + base test count
bash tools/work.sh enqueue <id>            # stale-check + gate + .work/queue/<id>, row IN_REVIEW
bash tools/work.sh daemon [--once] [s]     # background merge loop, default 5 s between passes
bash tools/work.sh daemon-stop             # SIGTERM, wait, clear daemon.pid/daemon.run
bash tools/work.sh daemon-status           # running/stopped, pid, run flag, queue, base rev
bash tools/work.sh daemon-log [lines]      # daemon transcript tail (default 40, 0 = all)
bash tools/work.sh merge <id>              # gate re-check, dry-run, apply, verify, rollback
bash tools/work.sh queue                   # manual drain: merge eligible rows in board order
bash tools/work.sh round                   # queue + reset/report failures
bash tools/work.sh failures                # failure summary
bash tools/work.sh rebase <id>             # stale-check, re-copy base, re-apply, regenerate patch
bash tools/work.sh status
bash tools/work.sh clean <id>
bash tools/work.sh build-lock idf.py build # one IDF build at a time
bash tools/progress.sh [--json|--summary]
```

`init` refuses to overwrite an existing `base`. `clean` refuses `base` and only
removes `.work/<task-id>`. `enqueue` is idempotent: an id already queued, or
already MERGED, is a no-op. `merge` refuses a stale gate and refuses to run
while the daemon is active; `apply` remains a manual, unreviewed path and prints
a warning.

## 15. Do not

- Do not let a task agent write the integration tree.
- Do not merge without a passing, current gate.
- Do not let the orchestrator merge a batch by hand: `enqueue` and the daemon are
  the path.
- Do not run `merge`, `queue`, `round` or `rebase` while the daemon is active;
  they are refused, and forcing them would fight the daemon over the base.
- Do not run `diff` before `rebase`; rebase first, then diff and gate.
- Do not rely on the unfiltered `diff` fallback; add the missing
  `Claimed files` entry instead.
- Do not edit a copy after `enqueue`; the gate is bound to the queued patch, so
  run `diff` and `enqueue` again (an enqueue for an already queued id is a
  no-op, so use `daemon-status` to see whether it is still queued).
- Do not run two IDF builds.
- Do not put `.work/` content on `/tmp`.
- Do not refresh `base` from a tree that has not passed `tools/verify.sh`.
- Do not delete a task copy to "clean up" a failure.
- Do not hand-edit `docs/fc/PROGRESS.md`; regenerate it with `tools/progress.sh`.
- Do not mark a checkpoint `pass` in `acceptance.yaml` without a record in
  `docs/fc/evidence/` that proves it.
