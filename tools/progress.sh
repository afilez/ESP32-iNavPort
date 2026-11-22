#!/usr/bin/env bash
#
# progress.sh - strict acceptance progress from docs/fc/acceptance.yaml.
#
# Default output is a human table; --json is machine-readable; --summary prints
# one line for tools/verify.sh. The same numbers are written to
# docs/archive/fc/PROGRESS.md on every run. Low progress exits 0; only a malformed
# ledger (or missing PyYAML) exits non-zero.
#
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"

exec python3 - "$@" <<'PY'
import argparse
import datetime
import json
import os
import re
import sys

try:
    import yaml
except ImportError:
    print("progress: PyYAML is required (apt install python3-yaml)", file=sys.stderr)
    sys.exit(3)

PHASES = ["F1", "V0", "V1", "V2", "V3", "V4", "V5", "V6"]
TRACKS = ["foundation", "manual", "attitude", "navigation", "config", "integration"]
STATUSES = {"pass", "missing", "fail"}


def fail(message):
    print(f"progress: {message}", file=sys.stderr)
    sys.exit(2)


def pct(num, den):
    return 0.0 if den == 0 else 100.0 * num / den


def all_pass(cp):
    return all(cp["status"][t] == "pass" for t in cp["required"])


# Evidence types that only a bench or flight can produce. A split `b` half is
# excluded from the achievable denominator only when every non-passing type is
# one of these; a host/simulation gap stays in the denominator as work.
HARDWARE_TYPES = {"HIL", "SCOPE", "CFG", "LOG"}


def hardware_only_gap(cp):
    missing = [t for t in cp["required"] if cp["status"][t] != "pass"]
    return cp["blocked"] and bool(missing) and all(t in HARDWARE_TYPES for t in missing)


def achievable(cp):
    return cp["applicable"] and not hardware_only_gap(cp)


def cp_tracks(cp):
    return cp.get("tracks") or [cp["track"]]


def load_ledger(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except FileNotFoundError:
        fail(f"ledger not found: {path}")
    except yaml.YAMLError as exc:
        fail(f"malformed YAML in {path}: {exc}")

    if not isinstance(data, dict):
        fail("ledger root must be a mapping")
    cps = data.get("checkpoints")
    if not isinstance(cps, list) or not cps:
        fail("ledger needs a non-empty 'checkpoints' list")

    seen = set()
    for index, cp in enumerate(cps):
        where = f"checkpoint #{index + 1}"
        if not isinstance(cp, dict):
            fail(f"{where} must be a mapping")
        for key in ("id", "phase", "group", "criterion", "required", "status", "blocked"):
            if key not in cp:
                fail(f"{where} missing '{key}'")
        cid = cp["id"]
        if not isinstance(cid, str) or not re.fullmatch(r"[A-Za-z0-9_.-]+", cid):
            fail(f"{where} has invalid id {cid!r}")
        if cid in seen:
            fail(f"duplicate checkpoint id {cid}")
        seen.add(cid)
        if cp["phase"] not in PHASES:
            fail(f"{cid}: unknown phase {cp['phase']!r}")
        if not isinstance(cp["group"], str) or not cp["group"]:
            fail(f"{cid}: group must be a non-empty string")
        required = cp["required"]
        if not isinstance(required, list) or not required:
            fail(f"{cid}: required must be a non-empty list")
        for ev in required:
            if ev not in data.get("evidence_types", []):
                fail(f"{cid}: required evidence {ev!r} is not in evidence_types")
        if len(set(required)) != len(required):
            fail(f"{cid}: duplicate required evidence type")
        status = cp["status"]
        if not isinstance(status, dict):
            fail(f"{cid}: status must be a mapping")
        for ev in required:
            if ev not in status:
                fail(f"{cid}: status missing required type {ev}")
            if status[ev] not in STATUSES:
                fail(f"{cid}: status[{ev}] must be pass, missing or fail")
        for ev in status:
            if ev not in required:
                fail(f"{cid}: status has unexpected type {ev}")
        if not isinstance(cp["blocked"], bool):
            fail(f"{cid}: blocked must be true or false")
        if cp["blocked"] and not str(cp.get("reason", "")).strip():
            fail(f"{cid}: blocked checkpoint needs a reason")
        applicable = cp.get("applicable", True)
        if not isinstance(applicable, bool):
            fail(f"{cid}: applicable must be true or false")
        cp["applicable"] = applicable
        applicable_reason = cp.get("applicable_reason")
        if applicable_reason is not None and not isinstance(applicable_reason, str):
            fail(f"{cid}: applicable_reason must be a string")
        if not applicable and not str(applicable_reason or "").strip():
            fail(f"{cid}: non-applicable checkpoint needs an applicable_reason")
        track = cp.get("track")
        if track is None:
            fail(f"{cid}: missing 'track'")
        if track not in TRACKS:
            fail(f"{cid}: unknown track {track!r}")
        tracks = cp.get("tracks")
        if tracks is not None:
            if not isinstance(tracks, list) or not tracks:
                fail(f"{cid}: tracks must be a non-empty list")
            if len(set(tracks)) != len(tracks):
                fail(f"{cid}: duplicate value in tracks")
            for item in tracks:
                if item not in TRACKS:
                    fail(f"{cid}: unknown track {item!r} in tracks")
            if track not in tracks:
                fail(f"{cid}: tracks {tracks} must include the primary track {track!r}")
    return data, cps


def summarize(cps):
    total = len(cps)
    applicable = [cp for cp in cps if cp["applicable"]]
    not_applicable = total - len(applicable)
    blocked = [cp for cp in applicable if cp["blocked"]]
    reachable = [cp for cp in cps if achievable(cp)]
    strict_passed = sum(1 for cp in applicable if all_pass(cp))
    achievable_passed = sum(1 for cp in reachable if all_pass(cp))
    return {
        "total": total,
        "applicable": len(applicable),
        "not_applicable": not_applicable,
        "blocked": len(blocked),
        "strict_passed": strict_passed,
        "strict_pct": pct(strict_passed, len(applicable)),
        "achievable_denominator": len(reachable),
        "achievable_passed": achievable_passed,
        "achievable_pct": pct(achievable_passed, len(reachable)),
    }


def phase_rows(cps):
    rows = []
    for phase in PHASES:
        subset = [cp for cp in cps if cp["phase"] == phase]
        if not subset:
            continue
        blocked = sum(1 for cp in subset if cp["applicable"] and cp["blocked"])
        passed = sum(1 for cp in subset if cp["applicable"] and all_pass(cp))
        applicable = sum(1 for cp in subset if cp["applicable"])
        reachable = sum(1 for cp in subset if achievable(cp))
        achievable_passed = sum(1 for cp in subset if achievable(cp) and all_pass(cp))
        rows.append({
            "phase": phase,
            "total": len(subset),
            "applicable": applicable,
            "not_applicable": len(subset) - applicable,
            "blocked": blocked,
            "passed": passed,
            "strict_pct": pct(passed, applicable),
            "achievable_denominator": reachable,
            "achievable_passed": achievable_passed,
            "achievable_pct": pct(achievable_passed, reachable),
        })
    return rows


def track_rows(cps):
    rows = []
    for track in TRACKS:
        subset = [cp for cp in cps if track in cp_tracks(cp)]
        if not subset:
            continue
        blocked = sum(1 for cp in subset if cp["applicable"] and cp["blocked"])
        passed = sum(1 for cp in subset if cp["applicable"] and all_pass(cp))
        applicable = sum(1 for cp in subset if cp["applicable"])
        reachable = sum(1 for cp in subset if achievable(cp))
        achievable_passed = sum(1 for cp in subset if achievable(cp) and all_pass(cp))
        rows.append({
            "track": track,
            "total": len(subset),
            "applicable": applicable,
            "not_applicable": len(subset) - applicable,
            "blocked": blocked,
            "passed": passed,
            "strict_pct": pct(passed, applicable),
            "achievable_denominator": reachable,
            "achievable_passed": achievable_passed,
            "achievable_pct": pct(achievable_passed, reachable),
        })
    return rows


def group_rows(cps):
    order = []
    for cp in cps:
        if cp["group"] not in order:
            order.append(cp["group"])
    rows = []
    for group in order:
        subset = [cp for cp in cps if cp["group"] == group]
        blocked = sum(1 for cp in subset if cp["applicable"] and cp["blocked"])
        passed = sum(1 for cp in subset if cp["applicable"] and all_pass(cp))
        applicable = sum(1 for cp in subset if cp["applicable"])
        reachable = sum(1 for cp in subset if achievable(cp))
        achievable_passed = sum(1 for cp in subset if achievable(cp) and all_pass(cp))
        rows.append({
            "group": group,
            "total": len(subset),
            "applicable": applicable,
            "not_applicable": len(subset) - applicable,
            "blocked": blocked,
            "passed": passed,
            "strict_pct": pct(passed, applicable),
            "achievable_denominator": reachable,
            "achievable_passed": achievable_passed,
            "achievable_pct": pct(achievable_passed, reachable),
        })
    return rows


def evidence_rows(cps, types):
    rows = []
    for ev in types:
        with_type = [cp for cp in cps if ev in cp["required"]]
        if not with_type:
            continue
        required = [cp for cp in with_type if cp["applicable"]]
        passed = sum(1 for cp in required if cp["status"][ev] == "pass")
        missing = sum(1 for cp in required if cp["status"][ev] == "missing")
        failed = sum(1 for cp in required if cp["status"][ev] == "fail")
        rows.append({
            "type": ev,
            "required": len(required),
            "not_applicable": len(with_type) - len(required),
            "passed": passed,
            "missing": missing,
            "fail": failed,
            "pct": pct(passed, len(required)),
        })
    return rows


def render_text(report):
    totals = report["totals"]
    lines = [
        f"Progress report - {report['generated_at']}",
        f"Ledger: {report['ledger']}",
        f"Checkpoints: {totals['total']}   applicable: {totals['applicable']}   "
        f"not applicable: {totals['not_applicable']}   blocked: {totals['blocked']}",
        f"Strict: {totals['strict_passed']}/{totals['applicable']} ({totals['strict_pct']:.1f}%)",
        f"Achievable: {totals['achievable_passed']}/{totals['achievable_denominator']} "
        f"({totals['achievable_pct']:.1f}%)",
        "Split: an 'a' half is judged on host/SIL evidence; a 'b' half is a hardware "
        "capture and leaves the achievable denominator only while it is blocked by "
        "externally unavailable hardware.",
        "",
        "Per track:",
        f"  {'track':<12} {'pass':>4} {'appl':>4} {'blocked':>7} {'strict':>7} {'achv':>5} {'achv%':>6}",
    ]
    for row in report["by_track"]:
        lines.append(
            f"  {row['track']:<12} {row['passed']:>4} {row['applicable']:>4} "
            f"{row['blocked']:>7} {row['strict_pct']:>6.1f}% "
            f"{row['achievable_passed']:>2}/{row['achievable_denominator']:<2} "
            f"{row['achievable_pct']:>5.1f}%"
        )
    lines += [
        "",
        "Per phase:",
        f"  {'phase':<6} {'pass':>4} {'appl':>4} {'n/a':>3} {'strict':>7} {'achv':>5} {'achv%':>6} {'blocked':>7}",
    ]
    for row in report["by_phase"]:
        lines.append(
            f"  {row['phase']:<6} {row['passed']:>4} {row['applicable']:>4} "
            f"{row['not_applicable']:>3} {row['strict_pct']:>6.1f}% "
            f"{row['achievable_passed']:>2}/{row['achievable_denominator']:<2} "
            f"{row['achievable_pct']:>5.1f}% {row['blocked']:>7}"
        )
    lines += ["", "Per evidence type:",
              f"  {'type':<6} {'pass':>4} {'req':>4} {'n/a':>4} {'missing':>7} {'fail':>5} {'pass%':>6}"]
    for row in report["by_evidence"]:
        lines.append(
            f"  {row['type']:<6} {row['passed']:>4} {row['required']:>4} "
            f"{row['not_applicable']:>4} {row['missing']:>7} {row['fail']:>5} "
            f"{row['pct']:>5.1f}%"
        )
    lines += ["", "Per component group:",
              f"  {'group':<7} {'pass':>4} {'appl':>4} {'n/a':>3} {'strict':>7} {'achv':>5} {'achv%':>6} {'blocked':>7}"]
    for row in report["by_group"]:
        lines.append(
            f"  {row['group']:<7} {row['passed']:>4} {row['applicable']:>4} "
            f"{row['not_applicable']:>3} {row['strict_pct']:>6.1f}% "
            f"{row['achievable_passed']:>2}/{row['achievable_denominator']:<2} "
            f"{row['achievable_pct']:>5.1f}% {row['blocked']:>7}"
        )
    if report["blocked"]:
        lines += ["", "Blocked checkpoints:"]
        for item in report["blocked"]:
            lines.append(f"  {item['id']}: {item['reason']}")
    if report["not_applicable"]:
        lines += ["", "Not applicable checkpoints:"]
        for item in report["not_applicable"]:
            lines.append(f"  {item['id']}: {item['reason']}")
    return "\n".join(lines) + "\n"


def render_markdown(report):
    totals = report["totals"]
    lines = [
        "# Acceptance Progress (generated)",
        "",
        f"Generated: {report['generated_at']}",
        f"Ledger: `{report['ledger']}`",
        "",
        f"- Checkpoints: {totals['total']}",
        f"- Applicable: {totals['applicable']}",
        f"- Not applicable: {totals['not_applicable']}",
        f"- Blocked: {totals['blocked']}",
        f"- Strict: {totals['strict_passed']}/{totals['applicable']} ({totals['strict_pct']:.1f}%)",
        f"- Achievable: {totals['achievable_passed']}/{totals['achievable_denominator']} "
        f"({totals['achievable_pct']:.1f}%)",
        "",
        "Split checkpoints: an `a` half is judged on its own host/SIL evidence; a `b`",
        "half is hardware-only and excluded from the achievable denominator.",
        "`strict` counts a checkpoint only when every type in `required` passes.",
        "",
        "## Per track",
        "",
        "Tracks are independent. A checkpoint listed in two tracks (V4-5) counts in",
        "each of them, so the track columns do not sum to the ledger total.",
        "",
        "| Track | Pass | Applicable | Blocked | Strict | Achievable | Achievable % |",
        "|---|---|---|---|---|---|---|",
    ]
    for row in report["by_track"]:
        lines.append(
            f"| {row['track']} | {row['passed']} | {row['applicable']} | "
            f"{row['blocked']} | {row['strict_pct']:.1f}% | "
            f"{row['achievable_passed']}/{row['achievable_denominator']} | "
            f"{row['achievable_pct']:.1f}% |"
        )
    lines += [
        "",
        "## Per phase",
        "",
        "| Phase | Pass | Applicable | N/A | Strict | Achievable | Achievable % | Blocked |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for row in report["by_phase"]:
        lines.append(
            f"| {row['phase']} | {row['passed']} | {row['applicable']} | "
            f"{row['not_applicable']} | {row['strict_pct']:.1f}% | "
            f"{row['achievable_passed']}/{row['achievable_denominator']} | "
            f"{row['achievable_pct']:.1f}% | {row['blocked']} |"
        )
    lines += [
        "",
        "## Per evidence type",
        "",
        "| Type | Pass | Required | N/A | Missing | Fail | Pass % |",
        "|---|---|---|---|---|---|---|",
    ]
    for row in report["by_evidence"]:
        lines.append(
            f"| {row['type']} | {row['passed']} | {row['required']} | "
            f"{row['not_applicable']} | {row['missing']} | {row['fail']} | {row['pct']:.1f}% |"
        )
    lines += [
        "",
        "## Per component group",
        "",
        "| Group | Pass | Applicable | N/A | Strict | Achievable | Achievable % | Blocked |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for row in report["by_group"]:
        lines.append(
            f"| {row['group']} | {row['passed']} | {row['applicable']} | "
            f"{row['not_applicable']} | {row['strict_pct']:.1f}% | "
            f"{row['achievable_passed']}/{row['achievable_denominator']} | "
            f"{row['achievable_pct']:.1f}% | {row['blocked']} |"
        )
    if report["blocked"]:
        lines += [
            "",
            "## Blocked checkpoints",
            "",
            "| Checkpoint | Reason |",
            "|---|---|",
        ]
        for item in report["blocked"]:
            lines.append(f"| {item['id']} | {item['reason']} |")
    if report["not_applicable"]:
        lines += [
            "",
            "## Not applicable checkpoints",
            "",
            "| Checkpoint | Reason |",
            "|---|---|",
        ]
        for item in report["not_applicable"]:
            lines.append(f"| {item['id']} | {item['reason']} |")
    lines += ["", "Generated by `tools/progress.sh`; do not edit by hand.", ""]
    return "\n".join(lines)


def write_atomic(path, content):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(content)
    os.replace(tmp, path)


def main():
    parser = argparse.ArgumentParser(description="Acceptance progress from docs/fc/acceptance.yaml")
    parser.add_argument("--json", action="store_true", help="print machine-readable JSON")
    parser.add_argument("--summary", action="store_true", help="print one line (used by verify.sh)")
    parser.add_argument("--ledger", default="docs/fc/acceptance.yaml")
    parser.add_argument("--out", default="docs/archive/fc/PROGRESS.md")
    args = parser.parse_args()

    data, cps = load_ledger(args.ledger)
    types = data.get("evidence_types", [])
    totals = summarize(cps)
    report = {
        "generated_at": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "ledger": args.ledger,
        "totals": totals,
        "by_phase": phase_rows(cps),
        "by_track": track_rows(cps),
        "by_group": group_rows(cps),
        "by_evidence": evidence_rows(cps, types),
        "blocked": [
            {"id": cp["id"], "reason": cp.get("reason", "")}
            for cp in cps if cp["applicable"] and cp["blocked"]
        ],
        "not_applicable": [
            {"id": cp["id"], "reason": cp.get("applicable_reason", "")}
            for cp in cps if not cp["applicable"]
        ],
    }

    write_atomic(args.out, render_markdown(report))

    if args.summary:
        print(
            f"progress: strict {totals['strict_passed']}/{totals['applicable']} "
            f"({totals['strict_pct']:.1f}%), achievable "
            f"{totals['achievable_passed']}/{totals['achievable_denominator']} "
            f"({totals['achievable_pct']:.1f}%), blocked {totals['blocked']}, "
            f"not applicable {totals['not_applicable']}"
        )
    elif args.json:
        print(json.dumps(report, indent=2))
    else:
        sys.stdout.write(render_text(report))


if __name__ == "__main__":
    main()
PY
