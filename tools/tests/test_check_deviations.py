"""Fixture tests for tools/check_deviations.sh.

The deviation register is the plan gate: a P-item without a row, a non-none
deviation without an equivalence test, or a group whose settings are incomplete
when every contributor claims to be implemented must all fail.
"""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parent.parent
ROOT = TOOLS.parent
SCRIPT = TOOLS / "check_deviations.sh"
REGISTER = ROOT / "docs" / "fc" / "port-deviations.md"


def run(register=None, table=None):
    command = ["bash", str(SCRIPT)]
    if register is not None:
        command.append(str(register))
        if table is not None:
            command.append(str(table))
    return subprocess.run(command, text=True, capture_output=True, cwd=ROOT)


def copy_register_replace(old, new):
    """Write a temp copy of the real register with one literal substitution."""
    text = REGISTER.read_text(encoding="utf-8")
    assert old in text, f"fixture precondition: {old!r} not in register"
    handle = tempfile.NamedTemporaryFile(
        "w", suffix=".md", delete=False, encoding="utf-8"
    )
    with handle:
        handle.write(text.replace(old, new, 1))
    return Path(handle.name)


def truncated_param_table(missing_name):
    """Copy the real parameter table with one row removed.

    The table still validates (unique indices, known names) but the named
    setting is absent, so the group gate must fail without depending on any
    real group still being incomplete.
    """
    table = ROOT / "main" / "config" / "param_inav_index.c"
    text = table.read_text(encoding="utf-8")
    needle = f'"{missing_name}"'
    lines = text.splitlines(keepends=True)
    kept = [line for line in lines if needle not in line]
    assert len(kept) == len(lines) - 1, f"fixture precondition: {needle} not in table"
    handle = tempfile.NamedTemporaryFile(
        "w", suffix=".c", delete=False, encoding="utf-8"
    )
    with handle:
        handle.write("".join(kept))
    return Path(handle.name)


class TestDeviationRegister(unittest.TestCase):
    def test_real_register_passes(self):
        proc = run()
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("deviations: OK", proc.stdout)

    def test_missing_item_fails_and_names_it(self):
        text = REGISTER.read_text(encoding="utf-8")
        lines = [line for line in text.splitlines() if not line.startswith("| P7 |")]
        handle = tempfile.NamedTemporaryFile(
            "w", suffix=".md", delete=False, encoding="utf-8"
        )
        with handle:
            handle.write("\n".join(lines) + "\n")
        proc = run(Path(handle.name))
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn("P7", proc.stdout)

    def test_empty_deviation_cell_fails(self):
        handle = copy_register_replace("| P1 | none |", "| P1 |  |")
        proc = run(handle)
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)

    def test_empty_register_fails(self):
        handle = tempfile.NamedTemporaryFile(
            "w", suffix=".md", delete=False, encoding="utf-8"
        )
        handle.close()
        proc = run(Path(handle.name))
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)

    def test_implemented_contributor_runs_the_group_gate(self):
        # Any implemented contributor runs param_inav_index_check for its
        # groups.  The group is now complete, so the gate passes; the
        # incomplete-table case below proves the gate still detects a gap.
        handle = copy_register_replace(
            "| nav_fw, nav_fw_land, nav_land | pending |",
            "| nav_fw, nav_fw_land, nav_land | implemented |",
        )
        proc = run(handle)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("deviations: OK", proc.stdout)

    def test_implemented_contributor_fails_for_incomplete_table(self):
        # A truncated table is a fixture, not a pending real group: removing
        # one nav_land row must still trip the group gate once P10 is
        # implemented.
        handle = copy_register_replace(
            "| nav_fw, nav_fw_land, nav_land | pending |",
            "| nav_fw, nav_fw_land, nav_land | implemented |",
        )
        table = truncated_param_table("nav_land_detect_sensitivity")
        proc = run(handle, table)
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn("nav_land", proc.stdout)


if __name__ == "__main__":
    unittest.main()
