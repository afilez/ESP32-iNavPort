#!/usr/bin/env python3
"""Verify main/config/param_inav_index.c against the vendored iNav settings.

The setting index is the firmware's own key: MSP2_COMMON_SETTING_INFO reports
it and the Configurator echoes it back verbatim.  It must be unique and
round-trip through both lookups.  It is not required to equal iNav's
target-specific settingsTable position, so a unique index cannot be validated
against an external ordering; the detectable corruption is a collision or an
unknown name.

Two references are unioned because neither tree is complete:

* ``tools/reference/project-authority-settings.yaml`` - copy of the declared
  local authority (``/home/felix/Downloads/inav``), which knows the
  receiver2/failsafe names but has no geozone code at all.
* ``tools/reference/inav-8.0.0-settings.yaml`` - copy of the official
  iNavFlight/inav tag 8.0.0, the only source of the 7 ``geozone_*`` names.

There is no name-only allowlist: a name must appear in one of the references.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_TABLE = REPO_ROOT / "main" / "config" / "param_inav_index.c"
REFERENCE_DIR = REPO_ROOT / "tools" / "reference"
PROJECT_REFERENCE = REFERENCE_DIR / "project-authority-settings.yaml"
OFFICIAL_REFERENCE = REFERENCE_DIR / "inav-8.0.0-settings.yaml"
DEFAULT_SETTINGS_YAMLS: Tuple[Path, ...] = (PROJECT_REFERENCE, OFFICIAL_REFERENCE)

# Names that only the project-authority reference knows; they never appear in
# the official tag.  The self-test proves the project reference resolves them.
PROJECT_ONLY_NAMES: Tuple[str, ...] = (
    "receiver2_type",
    "failsafe_channel",
    "failsafe_min",
    "failsafe_max",
    "serialrx_provider_rx2",
    "failsafe_channel_rx2",
    "failsafe_min_rx2",
    "failsafe_max_rx2",
)

# Names that only the official tag 8.0.0 knows; the project authority has no
# geozone code.  The self-test proves the official reference resolves them.
OFFICIAL_ONLY_NAMES: Tuple[str, ...] = (
    "geozone_detection_distance",
    "geozone_avoid_altitude_range",
    "geozone_safe_altitude_distance",
    "geozone_safehome_as_inclusive",
    "geozone_safehome_zone_action",
    "geozone_mr_stop_distance",
    "geozone_no_way_home_action",
)

ROW_RE = r"\{\s*(\d+)u\s*,\s*\"([^\"]+)\"\s*\}"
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


def load_reference(path: Path) -> List[str]:
    return parse_setting_names(path.read_text(encoding="utf-8"))


def union_names(per_reference: Iterable[Sequence[str]]) -> List[str]:
    """Ordered union: first reference wins, duplicates dropped."""
    seen: Dict[str, None] = {}
    for names in per_reference:
        for name in names:
            seen.setdefault(name, None)
    return list(seen)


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
        if name not in known:
            problems.append(f"{name!r} is not a setting in the settings references")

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


def mutated_name(text: str, replacement: str = "no_such_setting_xyz") -> str:
    rows = parse_table(text)
    if not rows:
        return text
    index, name = rows[0]
    old_text = f'{{{index}u, "{name}"}}'
    new_text = f'{{{index}u, "{replacement}"}}'
    if old_text not in text:
        return text
    return text.replace(old_text, new_text, 1)


def check_name_sets(
    names_by_source: Dict[str, set],
    union: Sequence[str],
) -> List[str]:
    """Assert each reference resolves its exclusive names and the union covers both."""
    problems: List[str] = []
    project = names_by_source.get(str(PROJECT_REFERENCE), set())
    official = names_by_source.get(str(OFFICIAL_REFERENCE), set())
    union_set = set(union)

    for name in PROJECT_ONLY_NAMES:
        if name not in project:
            problems.append(
                f"{name!r} is missing from {PROJECT_REFERENCE.name}"
            )
        if name not in union_set:
            problems.append(f"{name!r} is missing from the reference union")
        if name in official:
            problems.append(
                f"{name!r} unexpectedly appears in {OFFICIAL_REFERENCE.name}; "
                "the references are no longer expected to be disjoint"
            )

    for name in OFFICIAL_ONLY_NAMES:
        if name not in official:
            problems.append(
                f"{name!r} is missing from {OFFICIAL_REFERENCE.name}"
            )
        if name not in union_set:
            problems.append(f"{name!r} is missing from the reference union")
        if name in project:
            problems.append(
                f"{name!r} unexpectedly appears in {PROJECT_REFERENCE.name}; "
                "the references are no longer expected to be disjoint"
            )

    return problems


def run_self_test(
    text: str,
    setting_names: Sequence[str],
    names_by_source: Dict[str, set],
) -> int:
    failures: List[str] = []

    if validate(text, setting_names):
        failures.append("the unmutated table does not validate")

    shifted = validate(mutated_shift(text), setting_names)
    if not any("duplicate index" in problem for problem in shifted):
        failures.append("a shifted index was not reported as a duplicate")

    renamed = validate(mutated_name(text), setting_names)
    if not any("is not a setting" in problem for problem in renamed):
        failures.append("an unknown setting name was not reported")

    geozone_renamed = validate(
        mutated_name(text, "geozone_no_such_setting_xyz"), setting_names
    )
    if not any("is not a setting" in problem for problem in geozone_renamed):
        failures.append(
            "a geozone_-prefixed unknown name was not reported (exemption regressed)"
        )

    project_names = names_by_source.get(str(PROJECT_REFERENCE), set())
    project_surface = [name for name in setting_names if name in project_names]
    missing_nav_fw = missing_group_names(text, project_surface, "nav_fw")
    if missing_nav_fw:
        failures.append(
            "the nav_fw group gate is not scoped to the project authority: "
            + ", ".join(missing_nav_fw)
        )

    failures.extend(check_name_sets(names_by_source, setting_names))

    if failures:
        for failure in failures:
            print(f"self-test: FAIL: {failure}", file=sys.stderr)
        return 1
    print(
        "self-test: OK (mutations detected, no geozone_ exemption, "
        f"{len(PROJECT_ONLY_NAMES)} project-only and "
        f"{len(OFFICIAL_ONLY_NAMES)} official-only names resolve through the union)"
    )
    return 0


def missing_group_names(
    table_text: str, setting_names: Sequence[str], prefix: str
) -> List[str]:
    table_names = {name for _, name in parse_table(table_text)}
    return [
        name
        for name in setting_names
        if name.startswith(prefix) and name not in table_names
    ]


def explicit_settings_given(args: argparse.Namespace) -> bool:
    return bool(
        args.settings_yamls
        or args.extra_settings_yamls
        or os.environ.get("INAV_SETTINGS_YAML")
    )


def resolve_group_settings_paths(args: argparse.Namespace) -> List[Path]:
    # Group completeness is measured against the project's declared authority;
    # official-only settings (geozone) live outside these project groups.
    if explicit_settings_given(args):
        return resolve_settings_paths(args)
    return [PROJECT_REFERENCE]


def resolve_settings_paths(args: argparse.Namespace) -> List[Path]:
    if args.settings_yamls:
        paths = list(args.settings_yamls)
    elif os.environ.get("INAV_SETTINGS_YAML"):
        paths = [Path(os.environ["INAV_SETTINGS_YAML"])]
    else:
        paths = list(DEFAULT_SETTINGS_YAMLS)
    paths.extend(args.extra_settings_yamls or [])
    ordered: List[Path] = []
    for path in paths:
        if path not in ordered:
            ordered.append(path)
    return ordered


def main(argv: Sequence[str]) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--table", type=Path, default=DEFAULT_TABLE)
    parser.add_argument(
        "--settings-yaml",
        dest="settings_yamls",
        action="append",
        type=Path,
        default=None,
        metavar="PATH",
        help=(
            "settings.yaml to read; repeatable. Default: the two vendored "
            "references (project authority + official 8.0.0)"
        ),
    )
    parser.add_argument(
        "--extra-settings-yaml",
        dest="extra_settings_yamls",
        action="append",
        type=Path,
        default=[],
        metavar="PATH",
        help="additional settings.yaml appended to the defaults; repeatable",
    )
    parser.add_argument(
        "--group",
        metavar="PREFIX",
        help=(
            "report settings names with this prefix missing from the table; "
            "defaults to tools/reference/project-authority-settings.yaml "
            "(explicit --settings-yaml/--extra-settings-yaml overrides)"
        ),
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="prove mutations are rejected and both name sets resolve",
    )
    args = parser.parse_args(argv)

    settings_paths = resolve_settings_paths(args)
    try:
        text = args.table.read_text(encoding="utf-8")
        per_reference = [load_reference(path) for path in settings_paths]
    except OSError as error:
        print(f"param_inav_index_check: {error}", file=sys.stderr)
        return 2

    for path, names in zip(settings_paths, per_reference):
        if not names:
            print(
                f"param_inav_index_check: no settings found in {path}",
                file=sys.stderr,
            )
            return 2

    setting_names = union_names(per_reference)
    names_by_source = {
        str(path): set(names) for path, names in zip(settings_paths, per_reference)
    }

    if args.self_test:
        return run_self_test(text, setting_names, names_by_source)

    problems = validate(text, setting_names)
    if problems:
        for problem in problems:
            print(f"param_inav_index_check: {problem}", file=sys.stderr)
        return 1

    rows = parse_table(text)
    if args.group is not None:
        group_paths = resolve_group_settings_paths(args)
        try:
            group_per_reference = [load_reference(path) for path in group_paths]
        except OSError as error:
            print(f"param_inav_index_check: {error}", file=sys.stderr)
            return 2
        for path, names in zip(group_paths, group_per_reference):
            if not names:
                print(
                    f"param_inav_index_check: no settings found in {path}",
                    file=sys.stderr,
                )
                return 2
        group_setting_names = union_names(group_per_reference)
        missing = missing_group_names(text, group_setting_names, args.group)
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
        f"{len(setting_names)} names from {len(settings_paths)} settings "
        "reference(s), round-trip clean"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
