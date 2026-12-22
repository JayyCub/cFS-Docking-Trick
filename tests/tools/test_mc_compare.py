# SPDX-License-Identifier: Apache-2.0
"""tools/mc_compare.py: the Monte Carlo regression gate."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import mc_compare  # noqa: E402


def run(n=20, speed=0.10, sd=0.001, **extra):
    rows = []
    for i in range(n):
        r = {"seed": i + 1, "docked": True, "aborted": False, "link_ok": True, "sim_errors": 0,
             "contact_speed_mps": speed + sd * ((i % 5) - 2), "prop_used_kg": 19.0 + (i % 3)}
        r.update(extra)
        rows.append(r)
    return rows


class Compare(unittest.TestCase):

    def test_same_run_matches(self):
        _, fails = mc_compare.compare(run(), run(), 1.0, 2.0)
        self.assertEqual(fails, [])

    def test_lost_docking_fails(self):
        new = run()
        new[3]["docked"] = False
        _, fails = mc_compare.compare(run(), new, 1.0, 2.0)
        self.assertTrue(any("did not dock" in f for f in fails))

    def test_abort_fails(self):
        new = run()
        new[0]["aborted"] = True
        _, fails = mc_compare.compare(run(), new, 1.0, 2.0)
        self.assertTrue(any("aborted" in f for f in fails))

    def test_link_error_fails(self):
        new = run()
        new[0]["link_ok"] = False
        _, fails = mc_compare.compare(run(), new, 1.0, 2.0)
        self.assertTrue(any("errors" in f for f in fails))

    def test_mean_shift_flagged(self):
        _, fails = mc_compare.compare(run(), run(speed=0.11), 1.0, 2.0)
        self.assertTrue(any(f.startswith("contact_speed_mps: mean") for f in fails))

    def test_spread_growth_flagged(self):
        _, fails = mc_compare.compare(run(), run(sd=0.003), 1.0, 2.0)
        self.assertTrue(any(f.startswith("contact_speed_mps: spread") for f in fails))

    def test_missing_metric_ignored(self):
        new = run()
        for r in new:
            del r["prop_used_kg"]
        _, fails = mc_compare.compare(run(), new, 1.0, 2.0)
        self.assertEqual(fails, [])


if __name__ == "__main__":
    unittest.main()
