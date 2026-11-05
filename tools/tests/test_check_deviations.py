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


def run(register=None):
    command = ["bash", str(SCRIPT)]
    if register is not None:
        command.append(str(register))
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

    def test_implemented_contributor_triggers_group_gate(self):
        # Any implemented contributor runs param_inav_index_check for its
        # groups.  The generic `nav_land` group is the P10 surface that is
        # still pending; task 10.3 completes it and will move this assertion.
        handle = copy_register_replace(
            "| nav_fw, nav_fw_land, nav_land | pending |",
            "| nav_fw, nav_fw_land, nav_land | implemented |",
        )
        proc = run(handle)
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn("nav_land", proc.stdout)


if __name__ == "__main__":
    unittest.main()
