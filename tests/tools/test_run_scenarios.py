# SPDX-License-Identifier: Apache-2.0
"""run_scenarios.py's pass/fail rules."""

import sys
import unittest
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2] / "tools"))
from run_scenarios import FDIR_HOLD, PHASE_HOLD, PHASE_IDLE, verdict  # noqa: E402

DOCKED = {"docked": True, "aborted": False, "link_ok": True, "sim_errors": 0, "contact_t": 400.0}
ABORTED = {"docked": False, "aborted": True, "link_ok": True, "sim_errors": 0}


class Verdict(unittest.TestCase):

    def test_expected_endings_pass(self):
        self.assertIsNone(verdict("dock", DOCKED))
        self.assertIsNone(verdict("abort", ABORTED))

    def test_the_other_ending_fails(self):
        self.assertEqual(verdict("dock", ABORTED), "aborted")
        self.assertEqual(verdict("abort", DOCKED), "touched the ISS")

    def test_hold_must_come_from_fault_protection_and_last(self):
        held = dict(ABORTED, aborted=False, fdir_hold=True, final_phase=PHASE_HOLD)
        self.assertIsNone(verdict("hold", held))
        self.assertIsNone(verdict("hover", held))
        self.assertIsNotNone(verdict("hover", dict(held, contact_t=300.0)))
        for change in ({"fdir_hold": False}, {"final_phase": 1}, {"aborted": True}, {"contact_t": 400.0}):
            with self.subTest(change):
                self.assertIsNotNone(verdict("hold", dict(held, **change)))
        self.assertTrue(FDIR_HOLD.search("66/1/LC 1001: Axial under-delivery: HOLD : AP = 1, FailCount = 1, RTS = 3"))
        self.assertFalse(FDIR_HOLD.search("66/1/GNC_APP 21: GNC_APP: HOLD POINT 1 - braking to 20.00 m"))

    def test_undocking_must_leave_and_stay_away(self):
        """Verifies: MSN-011"""
        left = dict(ABORTED, aborted=False, docked=True, release_t=12.0, departed_t=260.0, departed_axial_m=22.0,
                    undock_cone_deg=2.0, drift_closest_m=22.0, final_phase=PHASE_IDLE)
        self.assertIsNone(verdict("depart", left))
        for change in ({"aborted": True}, {"final_phase": PHASE_HOLD}, {"undock_cone_deg": 16.0},
                       {"drift_closest_m": 9.0}):
            with self.subTest(change):
                self.assertIsNotNone(verdict("depart", dict(left, **change)))
        self.assertEqual(verdict("depart", DOCKED), "did not undock")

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
