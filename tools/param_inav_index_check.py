#!/usr/bin/env python3
"""Verify main/config/param_inav_index.c against iNav 8.0 settings.yaml.

The setting index is the firmware's own key: MSP2_COMMON_SETTING_INFO reports
it and the Configurator echoes it back verbatim.  It must be unique and
round-trip through both lookups.  It is not required to equal iNav's
target-specific settingsTable position, so a unique index cannot be validated
against an external ordering; the detectable corruption is a collision or an
unknown name.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_TABLE = REPO_ROOT / "main" / "config" / "param_inav_index.c"
DEFAULT_SETTINGS_YAML = Path("/home/felix/Downloads/inav/src/main/fc/settings.yaml")

ROW_RE = r'\{\s*(\d+)u\s*,\s*"([^"]+)"\s*\}'
NAME_RE = r"^( +)- name: (\S+)"


def parse_table(text: str) -> List[Tuple[int, str]]:
    return [(int(index), name) for index, name in re.findall(ROW_RE, text)]


def parse_setting_names(text: str) -> List[str]:
    """Setting names in file order; `tables:` entries and PG group names are not settings."""
    lines = text.splitlines()
    try:
        start = lines.index("groups:")
    except ValueError:
        return []
    names: List[str] = []
    for line in lines[start + 1 :]:
        match = re.match(NAME_RE, line)
        if match is not None and len(match.group(1)) >= 4:
            names.append(match.group(2))
    return names


def validate(text: str, setting_names: Sequence[str]) -> List[str]:
    problems: List[str] = []
    rows = parse_table(text)
    if not rows:
        return ["no {index, name} rows parsed from the table"]

    known = set(setting_names)
    name_by_index: Dict[int, str] = {}
    index_by_name: Dict[str, int] = {}
    for index, name in rows:
        if index in name_by_index:
            problems.append(
                f"duplicate index {index}: {name_by_index[index]!r} and {name!r}"
            )
        name_by_index[index] = name
        if name in index_by_name:
            problems.append(
                f"duplicate name {name!r}: indices "
                f"{index_by_name[name]} and {index}"
            )
        index_by_name[name] = index
        if name not in known and not name.startswith("geozone_"):
            problems.append(f"{name!r} is not a setting in settings.yaml")

    for index, name in rows:
        resolved_index = index_by_name.get(name)
        if resolved_index != index:
            problems.append(
                f"round-trip name->index for {name!r}: expected {index}, "
                f"got {resolved_index}"
            )
        resolved_name = name_by_index.get(index)
        if resolved_name != name:
            problems.append(
                f"round-trip index->name for {index}: expected {name!r}, "
                f"got {resolved_name!r}"
            )

    return problems


def mutated_shift(text: str) -> str:
    """Shift one row's index onto its predecessor's, which must be rejected."""
    rows = parse_table(text)
    if len(rows) < 2:
        return text
    target = len(rows) // 2
    old = rows[target]
    new_index = rows[target - 1][0]
    old_text = f'{{{old[0]}u, "{old[1]}"}}'
    new_text = f'{{{new_index}u, "{old[1]}"}}'
    if old_text not in text:
        return text
    return text.replace(old_text, new_text, 1)


def mutated_name(text: str) -> str:
    rows = parse_table(text)
    if not rows:
        return text
    index, name = rows[0]
    old_text = f'{{{index}u, "{name}"}}'
    new_text = f'{{{index}u, "no_such_setting_xyz"}}'
    if old_text not in text:
        return text
    return text.replace(old_text, new_text, 1)


def run_self_test(text: str, setting_names: Sequence[str]) -> int:
    failures: List[str] = []

    if validate(text, setting_names):
        failures.append("the unmutated table does not validate")

    shifted = validate(mutated_shift(text), setting_names)
    if not any("duplicate index" in problem for problem in shifted):
        failures.append("a shifted index was not reported as a duplicate")

    renamed = validate(mutated_name(text), setting_names)
    if not any("is not a setting in settings.yaml" in problem for problem in renamed):
        failures.append("an unknown setting name was not reported")

    if failures:
        for failure in failures:
            print(f"self-test: FAIL: {failure}", file=sys.stderr)
        return 1
    print("self-test: OK (shifted index and unknown name are detected)")
    return 0


def main(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--table", type=Path, default=DEFAULT_TABLE)
    parser.add_argument(
        "--settings-yaml",
        type=Path,
        default=Path(
            os.environ.get("INAV_SETTINGS_YAML", str(DEFAULT_SETTINGS_YAML))
        ),
    )
    parser.add_argument(
        "--group",
        metavar="PREFIX",
        help="report settings.yaml names with this prefix missing from the table",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="prove that a mutated copy of the table is rejected",
    )
    args = parser.parse_args(argv)

    try:
        text = args.table.read_text(encoding="utf-8")
        settings_text = args.settings_yaml.read_text(encoding="utf-8")
    except OSError as error:
        print(f"param_inav_index_check: {error}", file=sys.stderr)
        return 2

    setting_names = parse_setting_names(settings_text)
    if not setting_names:
        print(
            f"param_inav_index_check: no settings found in {args.settings_yaml}",
            file=sys.stderr,
        )
        return 2

    if args.self_test:
        return run_self_test(text, setting_names)

    problems = validate(text, setting_names)
    if problems:
        for problem in problems:
            print(f"param_inav_index_check: {problem}", file=sys.stderr)
        return 1

    rows = parse_table(text)
    if args.group is not None:
        table_names = {name for _, name in rows}
        missing = [
            name
            for name in setting_names
            if name.startswith(args.group) and name not in table_names
        ]
        for name in missing:
            print(f"param_inav_index_check: missing {name}", file=sys.stderr)
        if missing:
            print(
                f"group {args.group}: {len(missing)} missing setting(s)",
                file=sys.stderr,
            )
            return 1
        print(f"group {args.group}: all settings present")
        return 0

    print(
        f"param_inav_index_check: {len(rows)} rows, unique, "
        "names known to settings.yaml, round-trip clean"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
