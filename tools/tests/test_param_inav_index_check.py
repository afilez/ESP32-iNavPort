#!/usr/bin/env python3
"""Tests for tools/param_inav_index_check.py's two-reference union."""

from __future__ import annotations

import importlib.util
import io
import os
import sys
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

TOOLS = Path(__file__).resolve().parent.parent
CHECKER_PATH = TOOLS / "param_inav_index_check.py"

spec = importlib.util.spec_from_file_location("param_inav_index_check", CHECKER_PATH)
assert spec is not None and spec.loader is not None
checker = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = checker
spec.loader.exec_module(checker)


class ReferenceUnionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.project_names = checker.load_reference(checker.PROJECT_REFERENCE)
        cls.official_names = checker.load_reference(checker.OFFICIAL_REFERENCE)
        cls.union = checker.union_names([cls.project_names, cls.official_names])
        cls.table_text = checker.DEFAULT_TABLE.read_text(encoding="utf-8")

    def test_both_default_references_exist(self) -> None:
        self.assertEqual(
            tuple(checker.DEFAULT_SETTINGS_YAMLS),
            (checker.PROJECT_REFERENCE, checker.OFFICIAL_REFERENCE),
        )
        for path in checker.DEFAULT_SETTINGS_YAMLS:
            self.assertTrue(path.is_file(), f"missing vendored reference {path}")

    def test_project_only_names_resolve_from_project_reference(self) -> None:
        project = set(self.project_names)
        for name in checker.PROJECT_ONLY_NAMES:
            self.assertIn(name, project)

    def test_official_only_names_resolve_from_official_reference(self) -> None:
        official = set(self.official_names)
        for name in checker.OFFICIAL_ONLY_NAMES:
            self.assertIn(name, official)

    def test_union_resolves_both_name_sets(self) -> None:
        union = set(self.union)
        for name in checker.PROJECT_ONLY_NAMES + checker.OFFICIAL_ONLY_NAMES:
            self.assertIn(name, union)

    def test_table_validates_against_union(self) -> None:
        self.assertEqual(checker.validate(self.table_text, self.union), [])

    def test_geozone_prefix_is_not_exempt(self) -> None:
        mutated = checker.mutated_name(self.table_text, "geozone_no_such_setting_xyz")
        problems = checker.validate(mutated, self.union)
        self.assertTrue(
            any("is not a setting" in problem for problem in problems),
            f"geozone_-prefixed unknown name was accepted: {problems}",
        )

    def test_group_gate_is_scoped_to_the_project_authority(self) -> None:
        self.assertIn("nav_fw_pos_z_ff", set(self.official_names))
        self.assertNotIn("nav_fw_pos_z_ff", set(self.project_names))
        stderr = io.StringIO()
        with redirect_stdout(io.StringIO()), redirect_stderr(stderr):
            rc = checker.main(["--group", "nav_fw"])
        self.assertEqual(rc, 0, stderr.getvalue())

    def test_group_paths_default_and_explicit_override(self) -> None:
        with mock.patch.dict(os.environ, {"INAV_SETTINGS_YAML": ""}):
            default = SimpleNamespace(settings_yamls=None, extra_settings_yamls=[])
            self.assertEqual(
                checker.resolve_group_settings_paths(default),
                [checker.PROJECT_REFERENCE],
            )
            explicit = SimpleNamespace(
                settings_yamls=[checker.OFFICIAL_REFERENCE],
                extra_settings_yamls=[],
            )
            self.assertEqual(
                checker.resolve_group_settings_paths(explicit),
                [checker.OFFICIAL_REFERENCE],
            )
            extra = SimpleNamespace(
                settings_yamls=None,
                extra_settings_yamls=[checker.OFFICIAL_REFERENCE],
            )
            self.assertEqual(
                checker.resolve_group_settings_paths(extra),
                [checker.PROJECT_REFERENCE, checker.OFFICIAL_REFERENCE],
            )

    def test_validate_mode_still_unions_both_references(self) -> None:
        stdout = io.StringIO()
        with redirect_stdout(stdout), redirect_stderr(io.StringIO()):
            rc = checker.main([])
        self.assertEqual(rc, 0)
        self.assertIn("from 2 settings reference(s)", stdout.getvalue())

    def test_every_table_name_is_in_the_union(self) -> None:
        union = set(self.union)
        for _, name in checker.parse_table(self.table_text):
            self.assertIn(name, union)


if __name__ == "__main__":
    unittest.main()
