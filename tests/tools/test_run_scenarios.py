# SPDX-License-Identifier: Apache-2.0
"""run_scenarios.py's pass/fail rules."""

import sys
import unittest
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2] / "tools"))
from run_scenarios import verdict  # noqa: E402

DOCKED = {"docked": True, "aborted": False, "link_ok": True, "sim_errors": 0, "contact_t": 400.0}
ABORTED = {"docked": False, "aborted": True, "link_ok": True, "sim_errors": 0}


class Verdict(unittest.TestCase):

    def test_expected_endings_pass(self):
        self.assertIsNone(verdict("dock", DOCKED))
        self.assertIsNone(verdict("abort", ABORTED))

    def test_the_other_ending_fails(self):
        self.assertEqual(verdict("dock", ABORTED), "aborted")
        self.assertEqual(verdict("abort", DOCKED), "touched the ISS")

    def test_neither_ending_fails(self):
        drifting = dict(ABORTED, aborted=False)
        self.assertEqual(verdict("dock", drifting), "did not reach hard mate")
        self.assertEqual(verdict("abort", drifting), "did not abort")

    def test_a_broken_run_never_passes(self):
        for change in ({"link_ok": False}, {"link_ok": None}, {"sim_errors": 1}, {"error": "did not run"}):
            with self.subTest(change):
                self.assertIsNotNone(verdict("dock", dict(DOCKED, **change)))


if __name__ == "__main__":
    unittest.main()
