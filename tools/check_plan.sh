#!/usr/bin/env bash
# Plan convergence checker. Read-only. Writes docs/archive/fc/PLAN-STATUS.md.
# Exit 0 when the plan is structurally complete, 1 otherwise.

set -u
cd "$(dirname "$0")/.." || exit 2

DOCS="docs/fc"
COMP="$DOCS/components"
TMP="$(mktemp)"
trap 'rm -f "$TMP"' EXIT

gaps=0
gap() {
    printf 'GAP %-6s %-14s %s\n' "$1" "$2" "$3" | tee -a "$TMP"
    gaps=$((gaps + 1))
}

# Counts are derived from the README index, not hardcoded: a new component must
# add its index row, and the three counts must then agree with each other.
comps=$(find "$COMP" -name '*.md' ! -name 'README.md' | wc -l | tr -d ' ')
sessions=$(grep -cE '^\| [A-Z][0-9] \| .* \| (1|2 \(a/b\)|3 \(a/b/c\)) \|$' "$COMP/README.md")
[ "$comps" -eq "$sessions" ] \
    || gap COUNT components "$comps documents but $sessions README index rows"

# §3 commit-sized rows only. The §2 acceptance matrix has a different count
# (59 after the V1-1/V1-2/V4-4/V4-6 splits and the V6 landing items) and is
# checked by tools/progress.sh.
checkpoints=$(grep -c '^| V[0-9]\.[0-9]' "$DOCS/03-interface-and-acceptance.md")
[ "$checkpoints" -eq 43 ] || gap COUNT checkpoints "expected 43, found $checkpoints"

for f in "$COMP"/*.md; do
    base=$(basename "$f")
    [ "$base" = "README.md" ] && continue
    id=$(printf '%s' "${base%%-*}" | tr '[:lower:]' '[:upper:]')

    for s in 1 2 3 4 5 6 7 8 9; do
        grep -q "^## $s\." "$f" || gap "$id" SECTION "missing section $s"
    done

    grep -q '^Depends on:' "$f" || gap "$id" DEPENDENCY "missing Depends on"

    grep -qi '^### 3\.1 Numeric ranges' "$f" || gap "$id" RANGES "missing §3.1"

    awk '/^## 7\./,/^## 8\./' "$f" \
        | grep -qiE 'fail|invalid|null|zero|timeout|overflow|reject|missing' \
        || gap "$id" FAILURE-TEST "no failing-input case in §7"
done

for id in f1-fixed-point-core o3-output-layer n5-nav-fsm n2-ubx-config; do
    grep -q '^## 10\. Generation segments' "$COMP/$id.md" \
        || gap "$(printf '%s' "${id%%-*}" | tr '[:lower:]' '[:upper:]')" SEGMENTS "missing §10"
done

stale=$(grep -rnE 'per mille|deg/s Q15|g Q15|rad Q30|38 component' \
        "$DOCS" docs/archive/fc_development_scheme.md 2>/dev/null)
[ -z "$stale" ] || gap DOC STALE "$(printf '%s' "$stale" | head -1)"

# TASKS.md is a board, not a contract: it names files that later tasks create.
# PLAN-STATUS.md is this script's own output; scanning it self-locks on old gaps.
# Every other document must only reference files that already exist.
# The programme scheme lives in docs/archive/ and is historical; it is not
# scanned for references, only for stale wording above.
# Historical/archived subtrees are frozen records, not active documentation:
# alignment/, evidence/, logic-audit/ and any archive/ directory still name
# paths that were valid when written, so they are excluded from this scan.
missing_refs=$(grep -rho --exclude=TASKS.md --exclude=PLAN-STATUS.md \
        --exclude-dir=alignment --exclude-dir=evidence \
        --exclude-dir=logic-audit --exclude-dir=archive \
        'docs/fc/[A-Za-z0-9/._-]*\.md' \
        "$DOCS" \
    | sort -u \
    | while read -r p; do
        case "$p" in docs/fc/evidence/*) continue ;; esac
        [ -f "$p" ] || printf '%s\n' "$p"
      done)
if [ -n "$missing_refs" ]; then
    while read -r p; do [ -n "$p" ] && gap DOC REF "$p"; done <<< "$missing_refs"
fi

# Deviation register gate: every P-item row, a non-none deviation's equivalence
# test, and settings-group completeness once its contributors are implemented.
if ! deviations_out=$(bash tools/check_deviations.sh 2>&1); then
    printf '%s\n' "$deviations_out" >&2
    gap DEVIATION register "docs/fc/port-deviations.md has gaps"
fi

# Provenance pass: advisory only, never touches gaps or the exit code.
# A §3 that declares a type, a macro, an MSP symbol, a CLI token or a
# parameter-like identifier without a single iNav citation is exactly the
# defect described in docs/fc/inav-provenance-audit.md §3.1. The 8.0 tree is
# `tools/reference/inav/`; `tools/reference/inav-7.1.0-rc1/` is the legacy
# 7.1.0-RC1 tree.
provenance_warnings=0
for f in "$COMP"/*.md; do
    base=$(basename "$f")
    [ "$base" = "README.md" ] && continue
    id=$(printf '%s' "${base%%-*}" | tr '[:lower:]' '[:upper:]')

    grep -Eq 'tools/reference/inav(-7\.1\.0-rc1)?/' "$f" && continue

    # §3 runs from "## 3." to the next "## " heading. Bounded by the heading,
    # not by fence state, so a missing or unbalanced fence cannot swallow the
    # rest of the document.
    sec3=$(awk '
        /^## 3\./ { inside = 1; next }
        inside && /^## / { exit }
        inside
    ' "$f")
    [ -n "$sec3" ] || continue

    # Fenced code under §3 only; a fence left open simply runs to the end of
    # the region, which is harmless for a warning.
    sec3_code=$(printf '%s\n' "$sec3" | awk '
        /^[[:space:]]*```/ { fence = !fence; next }
        fence
    ')

    surfaced=0
    printf '%s\n' "$sec3" | grep -qE 'typedef|#define|MSP_' && surfaced=1
    printf '%s\n' "$sec3" | grep -qE '(^|[^A-Za-z0-9_])[a-z][a-z0-9]*_[a-z0-9_]+' && surfaced=1
    if [ -n "$sec3_code" ]; then
        printf '%s\n' "$sec3_code" \
            | grep -qE '^[[:space:]]*[a-z][a-z0-9_]*([[:space:]]|$)' && surfaced=1
    fi

    [ "$surfaced" -eq 1 ] || continue
    printf 'WARN PROVENANCE %s %s\n' "$id" "$COMP/$base"
    provenance_warnings=$((provenance_warnings + 1))
done
echo "provenance warnings: $provenance_warnings"

{
    echo "# Plan Status (generated)"
    echo
    echo "Generated: $(date -u '+%Y-%m-%dT%H:%M:%SZ')"
    echo "Components: $comps   Checkpoints: $checkpoints   Session rows: $sessions"
    echo "Gaps: $gaps"
    echo
    if [ "$gaps" -eq 0 ]; then
        echo "No gaps. The plan is structurally complete."
    else
        echo "| Class | Component | Detail |"
        echo "|---|---|---|"
        awk '{printf "| %s | %s | %s |\n", $3, $2, substr($0, index($0,$4))}' "$TMP"
    fi
} > docs/archive/fc/PLAN-STATUS.md

echo "SUMMARY components=$comps checkpoints=$checkpoints sessions=$sessions gaps=$gaps"
[ "$gaps" -eq 0 ]
