#!/usr/bin/env bash
#
# verify-change.sh - pick the smallest verification set from the changed files.
#
# The failure this prevents: rebuilding every platform and every TARGET after a
# shared-code edit, which is slow and proves nothing extra.  iNav builds one
# board for daily work and reserves the matrix for CI; this script applies the
# same rule by deriving the set from `git diff` instead of memory.
#
# Usage:
#   tools/verify-change.sh            # report the plan and run it
#   tools/verify-change.sh --plan     # report only
#
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"

PLAN_ONLY=0
[ "${1:-}" = "--plan" ] && PLAN_ONLY=1

changed=$( { git diff --name-only HEAD; git ls-files --others --exclude-standard; } | sort -u )
[ -n "$changed" ] || { echo "verify-change: no changes"; exit 0; }

need_all_targets=0
need_c6=0
need_stm32=0
need_ctest=0
need_docs=0

while IFS= read -r f; do
    [ -n "$f" ] || continue
    case "$f" in
        main/targets/*|main/target_config.h|main/Kconfig.projbuild|main/platform_def.h)
            need_all_targets=1 ;;
        main/CMakeLists.txt)
            # Only a target-conditional edit needs the matrix; adding a shared
            # source file does not.
            if git diff HEAD -- "$f" | grep -q 'CONFIG_TARGET_'; then
                need_all_targets=1
            else
                need_ctest=1; need_c6=1
            fi ;;
        docs/*|*.md)
            need_docs=1 ;;
        esp32c6/*)
            need_c6=1 ;;
        stm32f401/*)
            need_stm32=1 ;;
        hw/*)
            need_c6=1; need_stm32=1 ;;
        test/*)
            need_ctest=1 ;;
        main/*)
            need_ctest=1; need_c6=1 ;;
        bench/*|tools/*|.gitignore)
            : ;;
        *)
            need_ctest=1 ;;
    esac
done <<< "$changed"

current_target() {
    local t
    t=$(grep -E '^CONFIG_TARGET_[A-Za-z0-9_]+=y$' sdkconfig 2>/dev/null | head -1 | sed 's/^CONFIG_TARGET_//; s/=y$//')
    printf '%s\n' "${t:-FC_C6_GY87}"
}

CURRENT=$(current_target)

echo "verify-change: plan"
echo "  current TARGET : $CURRENT"
echo "  all TARGETs    : $need_all_targets"
echo "  C6 target      : $need_c6"
echo "  STM32 target   : $need_stm32"
echo "  host ctest     : $need_ctest"
echo "  doc checks     : $need_docs"
echo "  (changed files)"
printf '    %s\n' $changed

[ "$PLAN_ONLY" -eq 1 ] && exit 0

run() {
    echo
    echo "== $* =="
    "$@"
}

[ "$need_ctest" -eq 1 ] && run tools/target.sh test
[ "$need_all_targets" -eq 1 ] && run tools/target.sh build-all
[ "$need_all_targets" -eq 0 ] && [ "$need_c6" -eq 1 ] && run tools/target.sh build "$CURRENT"
[ "$need_stm32" -eq 1 ] && run bash -c 'mkdir -p stm32f401/build && cd stm32f401/build && cmake .. && make -j'
[ "$need_docs" -eq 1 ] && run bash tools/check_plan.sh && run bash tools/check_fixed.sh

echo
echo "verify-change: PASS"
