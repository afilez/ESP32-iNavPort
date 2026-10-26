#!/usr/bin/env bash
#
# work.sh - isolated parallel task copies and automatic merge inside the
# project tree.
#
# Copies live in .work/ (never /tmp: /tmp sits on the small root filesystem and
# a 200 MB IDF build there fills it). `merge` is the only writer of the
# integration tree; it is gated, locked, and rolled back with `patch -R`.
# A finished task calls `enqueue`; `daemon` drains the queue, so the
# orchestrator never has to come back to merge a batch.
# See docs/fc/workflow-parallel.md.
#
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# WORK_DIR is overridable so smoke tests never touch the real .work/.
WORK_DIR=${WORK_DIR:-$ROOT/.work}
BASE_DIR=$WORK_DIR/base
PATCH_DIR=$WORK_DIR/patches
GATE_DIR=$WORK_DIR/gates
LOG_DIR=$WORK_DIR/logs
QUEUE_DIR=$WORK_DIR/queue
LOCK_FILE=$WORK_DIR/idf-build.lock
INTEGRATION_LOCK=$WORK_DIR/integration.lock
FAILURES_LOG=$WORK_DIR/failures.log
BASE_REV_FILE=$WORK_DIR/base.rev
BASE_COUNT_FILE=$WORK_DIR/base.testcount
BASE_COUNT_REV=$WORK_DIR/base.testcount.rev
DAEMON_PID=$WORK_DIR/daemon.pid
DAEMON_RUN=$WORK_DIR/daemon.run
DAEMON_LOG=$WORK_DIR/daemon.log
TASKS_FILE=${TASKS_FILE:-$ROOT/docs/fc/TASKS.md}
INTEGRATION_LOCK_HELD=0
IDF_LOCK_HELD=0
DAEMON_SLEEP_PID=

die() {
    printf 'work: %s\n' "$*" >&2
    exit 1
}

usage() {
    cat <<'EOF'
usage: bash tools/work.sh <command> [args]

  init                 create .work/ and snapshot the integration tree to .work/base
  claim <id>           copy .work/base to .work/<id>
  diff <id>            write .work/patches/<id>.patch (claim-filtered) and summarize
  gate <id>            refuse a stale patch; run host ctest; fail on test-count regression
  enqueue <id>         stale-check + gate, then queue the task for the daemon (IN_REVIEW)
  merge <id>           gate-checked dry-run, apply, verify, rollback on failure
  daemon [--once] [s]  background merge loop (default 5 s between passes)
  daemon-stop          SIGTERM the daemon and wait for a clean shutdown
  daemon-status        daemon pid/run flag and the queued task ids
  daemon-log [lines]   print the daemon log tail (0 = whole log)
  queue                gate+merge TODO/IN_REVIEW rows in dependency order
  round                same as queue, resets and prints the round failure summary
  rebase <id>          stale-check, re-copy base, re-apply, regenerate the patch
  failures             print the recorded round failures
  apply <id>           manual apply of a patch (merge is the normal path)
  clean <id>           remove .work/<id> only (refuses base)
  status               list task copies, gates and patches
  build-lock [cmd...]  hold the exclusive IDF build lock, optionally running cmd

Merge order is the row order of docs/fc/TASKS.md, filtered by the Depends on
column. Failures are recorded in .work/failures.log and do not stop a round.
A task agent finishes with `enqueue`; `daemon` merges queued tasks in the
background, so no orchestrator call is needed between completion and merge.
Run `init` only after `tools/verify.sh` exits 0 in the integration tree.
EOF
}

require_id() {
    local id=${1:-}
    [ -n "$id" ] || die "missing task id"
    case "$id" in
        base|patches|gates|logs|queue|.) die "reserved task id: $id" ;;
    esac
    if ! [[ $id =~ ^[A-Za-z0-9_][A-Za-z0-9._-]*$ ]]; then
        die "invalid task id '$id' (allowed: letters, digits, '_', '.', '-')"
    fi
    printf '%s\n' "$id"
}

require_base() {
    [ -d "$BASE_DIR" ] || die "no snapshot at $BASE_DIR (run: bash tools/work.sh init)"
}

rsync_excludes() {
    printf '%s\n' \
        "--exclude=/.git/" \
        "--exclude=build/" \
        "--exclude=/build_*/" \
        "--exclude=/$(basename "$WORK_DIR")/" \
        "--exclude=/.cache/" \
        "--exclude=/bench/"
}

rsync_opts() {
    RSYNC_OPTS=()
    local line
    while IFS= read -r line; do RSYNC_OPTS+=("$line"); done < <(rsync_excludes)
}

sha_of() {
    sha256sum "$1" | cut -d' ' -f1
}

base_rev() {
    if [ -f "$BASE_REV_FILE" ]; then
        tr -d '[:space:]' < "$BASE_REV_FILE"
    else
        printf '0'
    fi
}

integration_lock() {
    [ "$INTEGRATION_LOCK_HELD" -eq 1 ] && return 0
    mkdir -p "$WORK_DIR"
    exec 8>"$INTEGRATION_LOCK"
    if ! flock -w "${WORK_LOCK_TIMEOUT:-600}" 8; then
        die "integration lock is held ($INTEGRATION_LOCK)"
    fi
    INTEGRATION_LOCK_HELD=1
}

idf_lock() {
    [ "$IDF_LOCK_HELD" -eq 1 ] && return 0
    mkdir -p "$WORK_DIR"
    exec 9>"$LOCK_FILE"
    if ! flock -w "${WORK_IDF_LOCK_TIMEOUT:-900}" 9; then
        die "IDF build lock is held ($LOCK_FILE); builds are serialized, one at a time"
    fi
    IDF_LOCK_HELD=1
}

append_failure() {
    local stage=$1 id=$2 detail=$3
    mkdir -p "$WORK_DIR"
    printf '%s\t%s\t%s\t%s\n' \
        "$(date -u '+%Y-%m-%dT%H:%M:%SZ')" "$stage" "$id" "$detail" \
        >> "$FAILURES_LOG"
}

# Unfiltered diff: fallback only.
task_diff() {
    ( cd "$WORK_DIR" && diff -ruN --exclude=build --exclude='build_*' base "$1" )
}

normalize_diff() {
    sed -E '/^(---|\+\+\+) / s/\t.*$//'
}

# Print the claim patterns of a task row (repo-relative, one per line).
# Returns 1 when the row or its `Claimed files` column is unavailable.
claim_patterns() {
    local id=$1 raw pat
    [ -f "$TASKS_FILE" ] || return 1
    raw=$(awk -F'|' -v target="\`$id\`" '
        {
            f=$2
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", f)
            if (f == target) { print $6; found=1; exit }
        }
        END { if (!found) exit 1 }
    ' "$TASKS_FILE") || return 1
    printf '%s\n' "$raw" \
        | tr ',' '\n' \
        | sed -E 's/`//g; s/^[[:space:]]+//; s/[[:space:]]+$//' \
        | while IFS= read -r pat; do
              [ -n "$pat" ] || continue
              pat=${pat#./}
              case $pat in
                  /*|*..*) continue ;;
              esac
              printf '%s\n' "$pat"
          done
}

# Expand claim patterns to concrete repo-relative file paths, taken from both
# the base snapshot and the task copy so deletions and additions are kept.
# Directories are walked and build trees are skipped.
claim_paths() {
    local id=$1 dir=$WORK_DIR/$1 pat f tree pats
    pats=$(claim_patterns "$id" 2>/dev/null || true)
    [ -n "$pats" ] || return 0
    printf '%s\n' "$pats" | while IFS= read -r pat; do
        [ -n "$pat" ] || continue
        for tree in "$BASE_DIR" "$dir"; do
            [ -d "$tree" ] || continue
            (
                cd "$tree" || exit 0
                shopt -s nullglob
                for f in $pat; do
                    if [ -d "$f" ]; then
                        find "$f" \( -name build -o -name 'build_*' \) -prune \
                            -o -type f -print
                    elif [ -f "$f" ]; then
                        printf '%s\n' "$f"
                    fi
                done
            )
        done
    done | awk '!seen[$0]++'
}

# Claim-filtered diff base -> task, printed on stdout.
# Returns 0 even when there are differences, and >1 only on a real diff error.
# Falls back to the unfiltered diff with a warning when no claim list exists.
filtered_diff() {
    local id=$1
    local -a paths=()
    local p d rc=0

    mapfile -t paths < <(claim_paths "$id")
    if [ "${#paths[@]}" -eq 0 ]; then
        printf 'work: warning: no usable Claimed files list for %s; using the unfiltered diff\n' \
            "$id" >&2
        task_diff "$id" || rc=$?
        [ "$rc" -le 1 ] || return "$rc"
        return 0
    fi
    (
        cd "$WORK_DIR" || exit 2
        for p in "${paths[@]}"; do
            d=0
            diff -ruN --exclude=build --exclude='build_*' "base/$p" "$id/$p" || d=$?
            if [ "$d" -gt 1 ]; then
                printf 'work: diff failed for %s (exit %s)\n' "$p" "$d" >&2
                exit "$d"
            fi
        done
        exit 0
    )
}

# Hash of the claim-filtered patch the task copy would produce right now.
fresh_patch_sha() {
    local id=$1 raw norm sha rc=0
    raw=$(mktemp "$WORK_DIR/.sha.XXXXXX")
    norm=$(mktemp "$WORK_DIR/.sha.XXXXXX")
    filtered_diff "$id" > "$raw" || rc=$?
    if [ "$rc" -gt 1 ]; then
        rm -f "$raw" "$norm"
        return 1
    fi
    normalize_diff < "$raw" > "$norm"
    sha=$(sha_of "$norm")
    rm -f "$raw" "$norm"
    printf '%s\n' "$sha"
}

host_test_count() {
    local dir=$1 log=$2 count
    if ! ( cd "$dir" && cmake -S test -B test/build ) > "$log" 2>&1; then
        return 1
    fi
    if ! ( cd "$dir" && cmake --build test/build -j ) >> "$log" 2>&1; then
        return 1
    fi
    if ! ( cd "$dir" && ctest --test-dir test/build --output-on-failure ) >> "$log" 2>&1; then
        return 1
    fi
    count=$(grep -oE 'tests failed out of [0-9]+' "$log" | tail -n 1 | grep -oE '[0-9]+$' || true)
    [ -n "$count" ] || return 1
    printf '%s\n' "$count"
}

base_test_count() {
    local rev count rc=0 scratch=$WORK_DIR/.base-test
    rev=$(base_rev)
    if [ -f "$BASE_COUNT_FILE" ] && [ -f "$BASE_COUNT_REV" ] \
            && [ "$(tr -d '[:space:]' < "$BASE_COUNT_REV")" = "$rev" ]; then
        tr -d '[:space:]' < "$BASE_COUNT_FILE"
        printf '\n'
        return 0
    fi
    mkdir -p "$WORK_DIR" "$LOG_DIR"
    rm -rf -- "$scratch"
    rsync -a "$BASE_DIR"/ "$scratch"/
    count=$(host_test_count "$scratch" "$LOG_DIR/base-test.log") || rc=$?
    rm -rf -- "$scratch"
    [ "$rc" -eq 0 ] || die "could not measure the base test count (see $LOG_DIR/base-test.log)"
    printf '%s\n' "$count" > "$BASE_COUNT_FILE"
    printf '%s\n' "$rev" > "$BASE_COUNT_REV"
    printf '%s\n' "$count"
}

board_rows() {
    [ -f "$TASKS_FILE" ] || die "task board not found: $TASKS_FILE"
    awk -F'|' '
        /^\|[[:space:]]*`/ {
            id=$2; state=$4; deps=$7
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", id)
            gsub(/`/, "", id)
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", state)
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", deps)
            print id "\t" state "\t" deps
        }
    ' "$TASKS_FILE"
}

task_state() {
    local id=$1
    awk -F'|' -v target="\`$id\`" '
        {
            f=$2
            gsub(/^[[:space:]]+|[[:space:]]+$/, "", f)
            if (f == target) {
                s=$4
                gsub(/^[[:space:]]+|[[:space:]]+$/, "", s)
                print s
                found=1
                exit
            }
        }
        END { if (!found) exit 1 }
    ' "$TASKS_FILE"
}

mark_state() {
    local id=$1 state=$2
    local tmp
    tmp=$(mktemp "$WORK_DIR/.tasks.XXXXXX")
    awk -F'|' -v target="\`$id\`" -v state="$state" 'BEGIN{OFS="|"} {
        f=$2
        gsub(/^[[:space:]]+|[[:space:]]+$/, "", f)
        if (f == target) $4=" " state " "
        print
    }' "$TASKS_FILE" > "$tmp"
    mv "$tmp" "$TASKS_FILE"
}

depends_ready() {
    local id=$1 deps=$2 other other_state
    while IFS=$'\t' read -r other _; do
        [ -n "$other" ] || continue
        [ "$other" = "$id" ] && continue
        if printf '%s' "$deps" | grep -qF "$other"; then
            other_state=$(task_state "$other" || true)
            if [ "$other_state" != "MERGED" ]; then
                printf '%s' "$other"
                return 1
            fi
        fi
    done < <(board_rows)
    return 0
}

refresh_base() {
    local next
    rsync_opts
    if ! rsync -a --delete "${RSYNC_OPTS[@]}" "$ROOT"/ "$BASE_DIR"/; then
        append_failure refresh base "rsync of the integration tree failed"
        die "base refresh failed; the integration tree was not rolled back"
    fi
    next=$(( $(base_rev) + 1 ))
    printf '%s\n' "$next" > "$BASE_REV_FILE"
    rm -f -- "$BASE_COUNT_FILE" "$BASE_COUNT_REV"
    printf 'base refreshed (rev %s)\n' "$next"
}

cmd_init() {
    if [ -d "$BASE_DIR" ]; then
        die "snapshot already exists at $BASE_DIR; remove it by hand only after tools/verify.sh passes"
    fi
    mkdir -p "$WORK_DIR" "$PATCH_DIR" "$GATE_DIR" "$LOG_DIR"
    rsync_opts
    printf 'snapshotting %s -> %s\n' "$ROOT" "$BASE_DIR"
    rsync -a "${RSYNC_OPTS[@]}" "$ROOT"/ "$BASE_DIR"/
    printf '1\n' > "$BASE_REV_FILE"
    rm -f -- "$BASE_COUNT_FILE" "$BASE_COUNT_REV"
    printf 'base size: %s\n' "$(du -sh "$BASE_DIR" | cut -f1)"
    printf 'task copies allowed: 4   IDF builds: 1 at a time\n'
}

cmd_claim() {
    local id dir
    id=$(require_id "${1:-}")
    require_base
    dir=$WORK_DIR/$id
    if [ -e "$dir" ]; then
        die "task copy already exists: $dir (clean it first, or pick another id)"
    fi
    printf 'copying base -> %s\n' "$dir"
    rsync -a "$BASE_DIR"/ "$dir"/
    printf 'claimed %s (%s)\n' "$id" "$(du -sh "$dir" | cut -f1)"
    printf 'now: add the row claim to docs/fc/TASKS.md, then edit only claimed files\n'
}

cmd_diff() {
    local id dir patch raw norm rc=0 files adds dels claims
    id=$(require_id "${1:-}")
    require_base
    dir=$WORK_DIR/$id
    [ -d "$dir" ] || die "no task copy at $dir (run: bash tools/work.sh claim $id)"
    mkdir -p "$PATCH_DIR"
    patch=$PATCH_DIR/$id.patch
    raw=$(mktemp "$WORK_DIR/.patch.XXXXXX")
    norm=$(mktemp "$WORK_DIR/.patch.XXXXXX")
    filtered_diff "$id" > "$raw" || rc=$?
    if [ "$rc" -gt 1 ]; then
        rm -f "$raw" "$norm" "$patch"
        die "diff failed (exit $rc) for $id"
    fi
    if [ ! -s "$raw" ]; then
        rm -f "$raw" "$norm" "$patch"
        printf 'no changes in the claimed files of %s (edits outside the claim are ignored)\n' "$id"
        return 0
    fi
    normalize_diff < "$raw" > "$norm"
    mv "$norm" "$patch"
    rm -f "$raw"
    files=$(grep -c '^--- ' "$patch" || true)
    adds=$(grep -c '^+' "$patch" || true)
    dels=$(grep -c '^-' "$patch" || true)
    adds=$((adds - files))
    dels=$((dels - files))
    claims=$(claim_patterns "$id" 2>/dev/null || true)
    printf 'patch: %s\n' "$patch"
    printf 'files: %s   +%s -%s\n' "$files" "$adds" "$dels"
    if [ -n "$claims" ]; then
        printf 'filtered by claimed files: %s\n' "$(printf '%s\n' "$claims" | tr '\n' ' ')"
    else
        printf 'filtered by claimed files: none (unfiltered fallback)\n'
    fi
    printf 'review: bash tools/work.sh gate %s\n' "$id"
}

gate_field() {
    local id=$1 key=$2
    sed -n "s/^$key=//p" "$GATE_DIR/$id.gate" 2>/dev/null | tail -n 1
}

clear_gate() {
    rm -f -- "$GATE_DIR/$1.gate"
}

cmd_gate() {
    local id dir patch patch_sha fresh_sha base_count tests rc=0 log raw norm
    id=$(require_id "${1:-}")
    require_base
    dir=$WORK_DIR/$id
    patch=$PATCH_DIR/$id.patch
    [ -d "$dir" ] || { printf 'gate: %s has no task copy\n' "$id" >&2; return 1; }
    if [ ! -s "$patch" ]; then
        append_failure gate "$id" "no non-empty patch (run: work.sh diff $id)"
        printf 'gate: %s has no patch\n' "$id" >&2
        return 1
    fi
    integration_lock
    mkdir -p "$GATE_DIR" "$LOG_DIR"
    raw=$(mktemp "$WORK_DIR/.gate.XXXXXX")
    norm=$(mktemp "$WORK_DIR/.gate.XXXXXX")
    if ! filtered_diff "$id" > "$raw"; then
        rm -f "$raw" "$norm"
        append_failure gate "$id" "could not recompute the filtered diff"
        printf 'gate: diff failed for %s\n' "$id" >&2
        return 1
    fi
    normalize_diff < "$raw" > "$norm"
    rm -f "$raw"
    if [ ! -s "$norm" ]; then
        rm -f "$norm"
        clear_gate "$id"
        append_failure gate "$id" "no changes within the claimed files"
        printf 'gate: FAIL %s (no changes within the claimed files)\n' "$id" >&2
        return 1
    fi
    patch_sha=$(sha_of "$patch")
    fresh_sha=$(sha_of "$norm")
    rm -f "$norm"
    if [ "$fresh_sha" != "$patch_sha" ]; then
        clear_gate "$id"
        append_failure gate "$id" "stale patch: the filtered diff changed after diff was run"
        printf 'gate: FAIL %s (stale patch: the task copy no longer matches %s; run: bash tools/work.sh diff %s)\n' \
            "$id" "$patch" "$id" >&2
        return 1
    fi
    base_count=$(base_test_count)
    log=$LOG_DIR/gate-$id.log
    tests=$(host_test_count "$dir" "$log") || rc=$?
    if [ "$rc" -ne 0 ]; then
        clear_gate "$id"
        append_failure gate "$id" "host build/ctest failed; log $log"
        printf 'gate: FAIL %s (host build or ctest; see %s)\n' "$id" "$log" >&2
        return 1
    fi
    if [ "$tests" -lt "$base_count" ]; then
        clear_gate "$id"
        append_failure gate "$id" "test count regression: $tests < base $base_count"
        printf 'gate: FAIL %s (test count %s < base %s)\n' "$id" "$tests" "$base_count" >&2
        return 1
    fi
    {
        printf 'result=pass\n'
        printf 'patch_sha=%s\n' "$patch_sha"
        printf 'base_rev=%s\n' "$(base_rev)"
        printf 'tests=%s\n' "$tests"
        printf 'base_tests=%s\n' "$base_count"
        printf 'time=%s\n' "$(date -u '+%Y-%m-%dT%H:%M:%SZ')"
    } > "$GATE_DIR/$id.gate"
    printf 'gate: PASS %s (%s tests, base %s)\n' "$id" "$tests" "$base_count"
}

require_gate() {
    local id=$1 patch=$PATCH_DIR/$1.patch gate=$GATE_DIR/$1.gate
    local recorded patch_now fresh base_now gate_base
    [ -s "$patch" ] || die "no patch at $patch (run: bash tools/work.sh diff $id)"
    [ -f "$gate" ] || die "no gate record for $id (run: bash tools/work.sh gate $id)"
    [ "$(gate_field "$id" result)" = "pass" ] || die "last gate for $id did not pass"
    recorded=$(gate_field "$id" patch_sha)
    patch_now=$(sha_of "$patch")
    if [ "$recorded" != "$patch_now" ]; then
        die "gate is stale: patch changed after the gate (re-run: bash tools/work.sh gate $id)"
    fi
    fresh=$(fresh_patch_sha "$id") \
        || die "could not recompute the filtered diff for $id"
    if [ "$recorded" != "$fresh" ]; then
        die "rebase required: the stored patch is stale relative to the task copy (run: bash tools/work.sh rebase $id, or diff $id then gate $id)"
    fi
    gate_base=$(gate_field "$id" base_rev)
    base_now=$(base_rev)
    if [ "$gate_base" != "$base_now" ]; then
        die "rebase required: base advanced from rev $gate_base to rev $base_now (run: bash tools/work.sh rebase $id, then diff $id and gate $id)"
    fi
}

do_merge() {
    local id=$1 patch=$PATCH_DIR/$1.patch log rc rb
    integration_lock
    idf_lock
    log=$LOG_DIR/verify-$id.log
    printf 'merge: dry-run %s\n' "$id"
    if ! patch -p1 --dry-run --forward --fuzz=0 --no-backup-if-mismatch \
            -d "$ROOT" -i "$patch" > "$LOG_DIR/merge-dryrun-$id.log" 2>&1; then
        append_failure merge "$id" "dry-run rejected; integration tree unchanged"
        printf 'merge: FAIL %s (dry-run rejected)\n' "$id" >&2
        return 1
    fi
    if ! patch -p1 --forward --fuzz=0 --no-backup-if-mismatch \
            -d "$ROOT" -i "$patch" >> "$LOG_DIR/merge-dryrun-$id.log" 2>&1; then
        append_failure merge "$id" "apply failed after a clean dry-run"
        printf 'merge: FAIL %s (apply failed)\n' "$id" >&2
        return 1
    fi
    printf 'merge: applied %s; running tools/verify.sh\n' "$id"
    if bash "$ROOT/tools/verify.sh" > "$log" 2>&1; then
        refresh_base
        mark_state "$id" MERGED
        clear_gate "$id"
        printf 'merge: PASS %s (verify green, base refreshed)\n' "$id"
        return 0
    else
        rc=$?
    fi
    rb=ok
    if ! patch -R -E -p1 --forward --fuzz=0 --no-backup-if-mismatch \
            -d "$ROOT" -i "$patch" >> "$LOG_DIR/merge-dryrun-$id.log" 2>&1; then
        rb=FAILED
    fi
    append_failure merge "$id" "verify failed (exit $rc), rollback $rb; log $log"
    printf 'merge: FAIL %s (verify exit %s, rollback %s; see %s)\n' \
        "$id" "$rc" "$rb" "$log" >&2
    return 1
}

cmd_merge() {
    local id state
    id=$(require_id "${1:-}")
    require_base
    refuse_while_daemon_runs merge
    state=$(task_state "$id" || true)
    [ -n "$state" ] || die "task $id is not on the board ($TASKS_FILE)"
    if [ "$state" = "MERGED" ]; then
        printf 'merge: %s is already MERGED\n' "$id"
        return 0
    fi
    require_gate "$id"
    do_merge "$id"
}

cmd_rebase() {
    local id dir patch raw norm rc=0
    id=$(require_id "${1:-}")
    require_base
    dir=$WORK_DIR/$id
    patch=$PATCH_DIR/$id.patch
    [ -d "$dir" ] || die "no task copy at $dir (run: bash tools/work.sh claim $id)"
    integration_lock
    mkdir -p "$PATCH_DIR" "$GATE_DIR" "$LOG_DIR"
    raw=$(mktemp "$WORK_DIR/.rebase.XXXXXX")
    norm=$(mktemp "$WORK_DIR/.rebase.XXXXXX")
    filtered_diff "$id" > "$raw" || rc=$?
    if [ "$rc" -gt 1 ]; then
        rm -f "$raw" "$norm"
        die "rebase: cannot recompute the filtered diff for $id (exit $rc); the copy is kept"
    fi
    normalize_diff < "$raw" > "$norm"
    rm -f "$raw"
    if [ -s "$patch" ]; then
        if [ "$(sha_of "$norm")" != "$(sha_of "$patch")" ]; then
            rm -f "$norm"
            die "rebase: refusing: the stored patch is stale relative to the task copy (run: bash tools/work.sh diff $id first); the copy is kept"
        fi
    elif [ -s "$norm" ]; then
        rm -f "$norm"
        die "rebase: refusing: no patch exists but the copy has changes within the claimed files (run: bash tools/work.sh diff $id first); the copy is kept"
    fi
    rm -f "$norm"
    clear_gate "$id"
    rm -rf -- "$dir"
    rsync -a "$BASE_DIR"/ "$dir"/
    printf 'rebase: %s now matches base rev %s\n' "$id" "$(base_rev)"
    if [ ! -s "$patch" ]; then
        printf 'rebase: %s has no preserved patch; nothing to re-apply\n' "$id"
        return 0
    fi
    if ! patch -p1 --dry-run --forward --fuzz=0 --no-backup-if-mismatch \
            -d "$dir" -i "$patch" > "$LOG_DIR/rebase-$id.log" 2>&1; then
        printf 'rebase: patch did not re-apply; it is preserved at %s (task copy is clean)\n' \
            "$patch" >&2
        return 1
    fi
    patch -p1 --forward --fuzz=0 --no-backup-if-mismatch \
        -d "$dir" -i "$patch" >> "$LOG_DIR/rebase-$id.log" 2>&1
    raw=$(mktemp "$WORK_DIR/.rebase.XXXXXX")
    norm=$(mktemp "$WORK_DIR/.rebase.XXXXXX")
    filtered_diff "$id" > "$raw"
    normalize_diff < "$raw" > "$norm"
    rm -f "$raw"
    if [ -s "$norm" ]; then
        mv "$norm" "$patch"
        printf 'rebase: patch regenerated for base rev %s: %s\n' "$(base_rev)" "$patch"
    else
        rm -f "$norm" "$patch"
        printf 'rebase: warning: the re-applied copy shows no change in the claimed files; patch removed\n' >&2
    fi
    printf 'rebase: run: bash tools/work.sh gate %s\n' "$id"
}

run_eligible() {
    local reset=$1 merged=0 failed=0 skipped=0
    local id state deps dir gate_ok blocked_by
    [ "$reset" = "yes" ] && : > "$FAILURES_LOG"
    mkdir -p "$WORK_DIR" "$PATCH_DIR" "$GATE_DIR" "$LOG_DIR"
    while IFS=$'\t' read -r id state deps; do
        [ -n "$id" ] || continue
        case "$state" in
            TODO|IN_REVIEW) ;;
            *) continue ;;
        esac
        dir=$WORK_DIR/$id
        if [ ! -d "$dir" ] || [ ! -s "$PATCH_DIR/$id.patch" ]; then
            printf 'queue: skip %s (no task copy or patch)\n' "$id"
            skipped=$((skipped + 1))
            continue
        fi
        if blocked_by=$(depends_ready "$id" "$deps"); then
            blocked_by=""
        fi
        if [ -n "$blocked_by" ]; then
            printf 'queue: skip %s (waiting on %s)\n' "$id" "$blocked_by"
            skipped=$((skipped + 1))
            continue
        fi
        printf 'queue: %s\n' "$id"
        if ! cmd_gate "$id"; then
            failed=$((failed + 1))
            continue
        fi
        if do_merge "$id"; then
            merged=$((merged + 1))
        else
            failed=$((failed + 1))
        fi
    done < <(board_rows)
    printf '%s merged, %s failed' "$merged" "$failed"
    [ "$skipped" -eq 0 ] || printf ' (%s skipped)' "$skipped"
    printf '\n'
}

cmd_queue() {
    refuse_while_daemon_runs queue
    run_eligible no
}

cmd_round() {
    refuse_while_daemon_runs round
    run_eligible yes
    cmd_failures
}

#
# Queue and daemon: a finished task enqueues itself, the daemon merges it.
#

queue_file() {
    printf '%s/%s\n' "$QUEUE_DIR" "$1"
}

queue_ids() {
    local f
    [ -d "$QUEUE_DIR" ] || return 0
    for f in "$QUEUE_DIR"/*; do
        [ -f "$f" ] || continue
        basename "$f"
    done
}

queue_count() {
    queue_ids | wc -l | tr -d '[:space:]'
}

daemon_pid_value() {
    [ -f "$DAEMON_PID" ] || return 1
    tr -d '[:space:]' < "$DAEMON_PID"
}

# True while the daemon holds the exclusive lock on .work/daemon.pid. The
# kernel drops that lock when the process dies, so a stale pid file is not a
# false positive.
daemon_running() {
    [ -f "$DAEMON_PID" ] || return 1
    exec 6<"$DAEMON_PID"
    if flock -n 6 2>/dev/null; then
        flock -u 6 2>/dev/null || true
        exec 6<&-
        return 1
    fi
    exec 6<&-
    return 0
}

refuse_while_daemon_runs() {
    local owner=$1
    [ "${WORK_DAEMON_CHILD:-0}" = "1" ] && return 0
    if daemon_running; then
        die "$owner: the merge daemon is running (pid $(daemon_pid_value)); it owns merging. Inspect: daemon-status / daemon-log. Stop it: daemon-stop"
    fi
}

enqueue_fail() {
    local id=$1 reason=$2
    printf 'enqueue: FAIL %s (%s)\n' "$id" "$reason" >&2
    append_failure enqueue "$id" "$reason"
    mark_state "$id" BLOCKED
}

cmd_enqueue() {
    local id state dir patch fresh out rc=0 reason
    id=$(require_id "${1:-}")
    require_base
    state=$(task_state "$id" || true)
    [ -n "$state" ] || die "enqueue: task $id is not on the board ($TASKS_FILE)"
    if [ "$state" = "MERGED" ]; then
        printf 'enqueue: %s is already MERGED (no-op)\n' "$id"
        return 0
    fi
    if [ -f "$(queue_file "$id")" ]; then
        printf 'enqueue: %s is already queued (no-op)\n' "$id"
        return 0
    fi
    dir=$WORK_DIR/$id
    if [ ! -d "$dir" ]; then
        enqueue_fail "$id" "no task copy at $dir (run: bash tools/work.sh claim $id)"
        return 1
    fi
    patch=$PATCH_DIR/$id.patch
    if [ ! -s "$patch" ]; then
        enqueue_fail "$id" "no non-empty patch (run: bash tools/work.sh diff $id)"
        return 1
    fi
    fresh=$(fresh_patch_sha "$id") || {
        enqueue_fail "$id" "could not recompute the claim-filtered diff"
        return 1
    }
    if [ "$fresh" != "$(sha_of "$patch")" ]; then
        enqueue_fail "$id" "stale patch: the task copy no longer matches $patch (run: bash tools/work.sh diff $id)"
        return 1
    fi
    mkdir -p "$QUEUE_DIR" "$LOG_DIR"
    out=$(mktemp "$WORK_DIR/.enqueue.XXXXXX")
    if ( cmd_gate "$id" ) > "$out" 2>&1; then
        rc=0
    else
        rc=$?
    fi
    cat "$out"
    if [ "$rc" -ne 0 ]; then
        reason=$(tail -n 1 "$out")
        rm -f -- "$out"
        [ -n "$reason" ] || reason="gate failed (see $LOG_DIR/gate-$id.log)"
        enqueue_fail "$id" "$reason"
        return 1
    fi
    rm -f -- "$out"
    {
        printf 'id=%s\n' "$id"
        printf 'time=%s\n' "$(date -u '+%Y-%m-%dT%H:%M:%SZ')"
        printf 'patch_sha=%s\n' "$(gate_field "$id" patch_sha)"
        printf 'base_rev=%s\n' "$(gate_field "$id" base_rev)"
        printf 'tests=%s\n' "$(gate_field "$id" tests)"
        printf 'base_tests=%s\n' "$(gate_field "$id" base_tests)"
    } > "$QUEUE_DIR/.$id.tmp"
    mv "$QUEUE_DIR/.$id.tmp" "$(queue_file "$id")"
    mark_state "$id" IN_REVIEW
    printf 'enqueue: PASS %s (gate recorded, queued at %s)\n' "$id" "$(queue_file "$id")"
    printf 'enqueue: the daemon merges it; no orchestrator call needed (see: bash tools/work.sh daemon-status)\n'
}

daemon_say() {
    local line
    line=$(printf '%s daemon[%s] %s' "$(date -u '+%Y-%m-%dT%H:%M:%SZ')" "$$" "$*")
    printf '%s\n' "$line" >> "$DAEMON_LOG"
    printf '%s\n' "$line"
}

daemon_shutdown() {
    local why=${1:-signal}
    trap - TERM INT
    if [ -n "${DAEMON_SLEEP_PID:-}" ]; then
        kill "$DAEMON_SLEEP_PID" 2>/dev/null || true
    fi
    daemon_say "stopping ($why)"
    rm -f -- "$DAEMON_RUN" "$DAEMON_PID"
    exit 0
}

daemon_acquire() {
    local other=""
    mkdir -p "$WORK_DIR" "$QUEUE_DIR" "$LOG_DIR"
    other=$(daemon_pid_value || true)
    exec 7>>"$DAEMON_PID"
    if ! flock -n 7; then
        exec 7>&-
        die "daemon already running${other:+ (pid $other)}; one instance only (stop it: bash tools/work.sh daemon-stop)"
    fi
    printf '%s\n' "$$" > "$DAEMON_PID"
    : > "$DAEMON_RUN"
}

# Log one work.sh step line by line, so the daemon log reads like a transcript.
# The step runs in a subshell: work.sh steps abort with `exit`, and that must
# end the step, not the daemon.
daemon_step() {
    local stage=$1 id=$2 out rc=0 line
    out=$(mktemp "$WORK_DIR/.daemon.XXXXXX")
    if ( "cmd_$stage" "$id" ) > "$out" 2>&1; then
        rc=0
    else
        rc=$?
    fi
    while IFS= read -r line; do
        daemon_say "  [$stage] $line"
    done < "$out"
    rm -f -- "$out"
    return "$rc"
}

# A queued gate can be merged as-is only when it passed for this patch, this
# base revision and the copy as it is right now; otherwise rebase first.
gate_current() {
    local id=$1 gate patch recorded
    gate=$GATE_DIR/$id.gate
    patch=$PATCH_DIR/$id.patch
    [ -f "$gate" ] || return 1
    [ -s "$patch" ] || return 1
    [ "$(gate_field "$id" result)" = "pass" ] || return 1
    [ "$(gate_field "$id" base_rev)" = "$(base_rev)" ] || return 1
    recorded=$(gate_field "$id" patch_sha)
    [ "$recorded" = "$(sha_of "$patch")" ] || return 1
    [ "$recorded" = "$(fresh_patch_sha "$id")" ] || return 1
    return 0
}

daemon_block() {
    local id=$1 reason=$2
    daemon_say "BLOCKED $id: $reason"
    append_failure daemon "$id" "$reason"
    mark_state "$id" BLOCKED
    rm -f -- "$(queue_file "$id")"
}

daemon_handle() {
    local id=$1 gate_base
    if gate_current "$id"; then
        daemon_say "merge $id (gate current at base rev $(base_rev))"
    else
        gate_base=$(gate_field "$id" base_rev 2>/dev/null || true)
        daemon_say "rebase $id (gate base rev ${gate_base:-none}, base rev $(base_rev))"
        if ! daemon_step rebase "$id"; then
            daemon_block "$id" "rebase failed; copy and patch kept"
            return 0
        fi
        if ! daemon_step diff "$id"; then
            daemon_block "$id" "diff failed after rebase"
            return 0
        fi
        if ! daemon_step gate "$id"; then
            daemon_block "$id" "gate failed after rebase"
            return 0
        fi
    fi
    if daemon_step merge "$id"; then
        rm -f -- "$(queue_file "$id")"
        daemon_say "merged $id; base rev is now $(base_rev)"
    else
        daemon_block "$id" "merge step failed; see $DAEMON_LOG and $LOG_DIR/verify-$id.log"
    fi
}

# Queued ids in board order; ids that are queued but not on the board follow.
queue_board_order() {
    local id state deps f name
    while IFS=$'\t' read -r id state deps; do
        [ -n "$id" ] || continue
        [ -f "$(queue_file "$id")" ] || continue
        printf '%s\t%s\n' "$id" "$deps"
    done < <(board_rows)
    for f in "$QUEUE_DIR"/*; do
        [ -f "$f" ] || continue
        name=$(basename "$f")
        task_state "$name" >/dev/null 2>&1 || printf '%s\t\n' "$name"
    done
}

daemon_pass() {
    local id deps state blocked_by
    [ -d "$QUEUE_DIR" ] || return 0
    while IFS=$'\t' read -r id deps; do
        [ -n "$id" ] || continue
        [ -f "$(queue_file "$id")" ] || continue
        state=$(task_state "$id" || true)
        if [ -z "$state" ]; then
            daemon_say "skip $id: queued id is not on the board ($TASKS_FILE)"
            rm -f -- "$(queue_file "$id")"
            continue
        fi
        if [ "$state" = "MERGED" ]; then
            daemon_say "skip $id: already MERGED; dropping the stale queue entry"
            rm -f -- "$(queue_file "$id")"
            continue
        fi
        if blocked_by=$(depends_ready "$id" "$deps"); then
            blocked_by=""
        fi
        if [ -n "$blocked_by" ]; then
            daemon_say "skip $id: waiting on $blocked_by"
            continue
        fi
        daemon_handle "$id"
    done < <(queue_board_order)
}

cmd_daemon() {
    local interval=5 once=0 arg
    for arg in "$@"; do
        case $arg in
            --once)     once=1 ;;
            ''|*[!0-9]*) die "daemon: invalid argument '$arg' (usage: daemon [--once] [interval-seconds])" ;;
            *)          interval=$arg ;;
        esac
    done
    [ "$interval" -ge 1 ] || die "daemon: interval must be at least 1 second"
    require_base
    daemon_acquire
    export WORK_DAEMON_CHILD=1
    trap 'daemon_shutdown SIGTERM' TERM
    trap 'daemon_shutdown SIGINT' INT
    daemon_say "started (pid $$, interval ${interval}s, base rev $(base_rev), queue $(queue_count), once $once)"
    if [ "$once" -eq 1 ]; then
        daemon_pass
        daemon_say "once pass done (queue $(queue_count))"
        daemon_shutdown once
    fi
    while :; do
        daemon_pass
        daemon_say "pass done (queue $(queue_count)); sleeping ${interval}s"
        sleep "$interval" &
        DAEMON_SLEEP_PID=$!
        wait "$DAEMON_SLEEP_PID" || true
        DAEMON_SLEEP_PID=
    done
}

cmd_daemon_stop() {
    local pid i
    if ! daemon_running; then
        printf 'daemon: not running\n'
        rm -f -- "$DAEMON_RUN" "$DAEMON_PID"
        return 0
    fi
    pid=$(daemon_pid_value)
    printf 'daemon: SIGTERM -> pid %s\n' "$pid"
    kill -TERM "$pid" 2>/dev/null || true
    for ((i = 0; i < 60; i++)); do
        daemon_running || break
        sleep 0.5
    done
    if daemon_running; then
        printf 'daemon: pid %s is still finishing the current step; it will clean up when the step ends (see %s)\n' \
            "$pid" "$DAEMON_LOG" >&2
        return 1
    fi
    rm -f -- "$DAEMON_RUN" "$DAEMON_PID"
    printf 'daemon: stopped\n'
}

cmd_daemon_status() {
    local pid running=no ids
    [ -d "$WORK_DIR" ] || die "no $WORK_DIR (run: bash tools/work.sh init)"
    if daemon_running; then
        running=yes
        pid=$(daemon_pid_value)
    fi
    printf 'daemon: %s%s\n' "$running" "${pid:+ (pid $pid)}"
    printf 'run flag: %s   pid file: %s   log: %s\n' \
        "$([ -f "$DAEMON_RUN" ] && printf present || printf absent)" \
        "$([ -f "$DAEMON_PID" ] && printf present || printf absent)" \
        "$DAEMON_LOG"
    ids=$(queue_ids | paste -sd ' ' -)
    printf 'queue: %s%s\n' "$(queue_count)" "${ids:+ ($ids)}"
    printf 'base rev: %s\n' "$(base_rev)"
}

cmd_daemon_log() {
    local lines=${1:-40}
    [ -f "$DAEMON_LOG" ] || die "no daemon log at $DAEMON_LOG (the daemon creates it on start)"
    if ! [[ $lines =~ ^[0-9]+$ ]]; then
        die "daemon-log: line count must be a number (0 = whole log)"
    fi
    if [ "$lines" -eq 0 ]; then
        cat "$DAEMON_LOG"
    else
        tail -n "$lines" "$DAEMON_LOG"
    fi
}

cmd_failures() {
    local total by_stage
    if [ ! -s "$FAILURES_LOG" ]; then
        printf 'failures: none recorded\n'
        return 0
    fi
    total=$(wc -l < "$FAILURES_LOG")
    by_stage=$(awk -F'\t' '{count[$2]++} END {
        for (key in count) printf "%s=%s ", key, count[key]
    }' "$FAILURES_LOG")
    printf 'failures: %s (%s)\n' "$total" "${by_stage% }"
    printf '%-21s %-8s %-24s %s\n' TIME STAGE TASK DETAIL
    while IFS=$'\t' read -r ts stage id detail; do
        printf '%-21s %-8s %-24s %s\n' "$ts" "$stage" "$id" "$detail"
    done < "$FAILURES_LOG"
}

cmd_apply() {
    local id patch
    id=$(require_id "${1:-}")
    patch=$PATCH_DIR/$id.patch
    [ -f "$patch" ] || die "no patch at $patch (run: bash tools/work.sh diff $id)"
    [ -s "$patch" ] || die "patch is empty: $patch"
    integration_lock
    printf 'dry-run against %s\n' "$ROOT"
    if ! patch -p1 --dry-run --forward --fuzz=0 --no-backup-if-mismatch \
            -d "$ROOT" -i "$patch"; then
        die "patch does not apply cleanly to $ROOT; refusing to write (conflict reported above)"
    fi
    patch -p1 --forward --fuzz=0 --no-backup-if-mismatch -d "$ROOT" -i "$patch"
    printf 'applied %s; now run tools/verify.sh in the integration tree\n' "$id"
    printf 'note: apply is manual; merge is the normal path\n'
}

cmd_clean() {
    local id dir
    id=$(require_id "${1:-}")
    dir=$WORK_DIR/$id
    if [ ! -e "$dir" ]; then
        die "nothing to clean at $dir"
    fi
    if [ "$dir" = "$BASE_DIR" ]; then
        die "refusing to remove the base snapshot: $BASE_DIR"
    fi
    case "$dir" in
        "$WORK_DIR"/*) ;;
        *) die "refusing to remove $dir: outside $WORK_DIR" ;;
    esac
    rm -rf -- "$dir"
    clear_gate "$id"
    printf 'removed %s\n' "$dir"
    if [ -f "$PATCH_DIR/$id.patch" ]; then
        printf 'kept patch %s (delete by hand if the task is closed)\n' "$PATCH_DIR/$id.patch"
    fi
}

cmd_status() {
    [ -d "$WORK_DIR" ] || die "no $WORK_DIR (run: bash tools/work.sh init)"
    local found=0 dir name patch gate
    if [ -d "$BASE_DIR" ]; then
        printf 'base: %s (%s, rev %s)\n' "$BASE_DIR" "$(du -sh "$BASE_DIR" | cut -f1)" "$(base_rev)"
    else
        printf 'base: MISSING (run init)\n'
    fi
    printf '%-24s %-7s %-7s %-6s %s\n' TASK PATCH SIZE GATE PATCH_FILE
    for dir in "$WORK_DIR"/*/; do
        [ -d "$dir" ] || continue
        name=$(basename "$dir")
        [ "$name" = base ] && continue
        [ "$name" = patches ] && continue
        [ "$name" = gates ] && continue
        [ "$name" = logs ] && continue
        [ "$name" = queue ] && continue
        found=1
        patch=$PATCH_DIR/$name.patch
        gate=$GATE_DIR/$name.gate
        if [ -f "$patch" ]; then
            printf '%-24s %-7s %-7s %-6s %s\n' "$name" yes \
                "$(du -sh "$dir" | cut -f1)" \
                "$([ -f "$gate" ] && printf pass || printf none)" "$patch"
        else
            printf '%-24s %-7s %-7s %-6s %s\n' "$name" no \
                "$(du -sh "$dir" | cut -f1)" \
                "$([ -f "$gate" ] && printf pass || printf none)" -
        fi
    done
    [ "$found" -eq 1 ] || printf '(no task copies)\n'
    local qids
    qids=$(queue_ids | paste -sd ' ' -)
    printf 'daemon: %s   queue: %s%s\n' \
        "$(daemon_running && printf running || printf stopped)" \
        "$(queue_count)" "${qids:+ ($qids)}"
    printf 'failures: %s\n' "$([ -s "$FAILURES_LOG" ] && wc -l < "$FAILURES_LOG" || printf 0)"
}

cmd_build_lock() {
    [ -d "$WORK_DIR" ] || die "no $WORK_DIR (run: bash tools/work.sh init)"
    exec 9>"$LOCK_FILE"
    if ! flock -n 9; then
        die "IDF build lock is held ($LOCK_FILE); builds are serialized, one at a time"
    fi
    if [ "$#" -gt 0 ]; then
        printf 'build lock acquired; running: %s\n' "$*"
        "$@"
    else
        printf 'build lock acquired by pid %s; Ctrl-C to release\n' "$$"
        while :; do sleep 60; done
    fi
}

main() {
    [ "$#" -gt 0 ] || { usage; exit 1; }
    local cmd=$1
    shift
    case "$cmd" in
        init)       cmd_init "$@" ;;
        claim)      cmd_claim "$@" ;;
        diff)       cmd_diff "$@" ;;
        gate)       cmd_gate "$@" ;;
        enqueue)    cmd_enqueue "$@" ;;
        merge)      cmd_merge "$@" ;;
        daemon)     cmd_daemon "$@" ;;
        daemon-stop)   cmd_daemon_stop "$@" ;;
        daemon-status) cmd_daemon_status "$@" ;;
        daemon-log)    cmd_daemon_log "$@" ;;
        queue)      cmd_queue "$@" ;;
        round)      cmd_round "$@" ;;
        rebase)     cmd_rebase "$@" ;;
        failures)   cmd_failures "$@" ;;
        apply)      cmd_apply "$@" ;;
        clean)      cmd_clean "$@" ;;
        status)     cmd_status "$@" ;;
        build-lock) cmd_build_lock "$@" ;;
        -h|--help|help) usage ;;
        *) die "unknown command '$cmd' (try: bash tools/work.sh help)" ;;
    esac
}

main "$@"
