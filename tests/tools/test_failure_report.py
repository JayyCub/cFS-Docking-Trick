# SPDX-License-Identifier: Apache-2.0
"""failure_report.py's verdicts, and the random draws behind them."""

import math
import runpy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT / "tools"))
import failure_report as fr  # noqa: E402

DATA = ROOT / "sim/SIM_rpod/Modified_data"
CONTACT = {"contact_t": 510.0, "contact_speed_mps": 0.08, "contact_lateral_rate_mps": 0.001,
           "contact_lateral_m": 0.01, "contact_pitchyaw_deg": 0.5, "contact_roll_deg": 0.3,
           "contact_pitchyaw_rate_dps": 0.02, "contact_roll_rate_dps": 0.01}
FLOWN = {"seed": 1, "failure": {"kind": "thruster_dead", "t": 300.0, "thrusters": [4]}, "link_ok": True,
         "sim_errors": 0, "docked": False, "min_clearance_m": 9.0, "end_clearance_m": 9.0, "end_drift_m": 0.1,
         "held_last_minute": True}
DOCKED = dict(FLOWN, docked=True, held_last_minute=False, min_clearance_m=0.4, **CONTACT)


class Verdicts(unittest.TestCase):
    def verdict(self, base, **change):
        return fr.judge(dict(base, **change))[0]

    def test_safe_endings(self):
        self.assertEqual(self.verdict(DOCKED), "DOCKED")
        self.assertEqual(self.verdict(FLOWN), "HELD")
        self.assertEqual(self.verdict(FLOWN, held_last_minute=False, abort_t=310.0, abort_clearance_m=9.0,
                                      end_clearance_m=150.0), "BACKED OFF")

    def test_unsafe_endings(self):
        self.assertEqual(self.verdict(DOCKED, contact_speed_mps=0.3), "UNSAFE")
        self.assertEqual(self.verdict(DOCKED, contact_roll_deg=None), "UNSAFE")
        self.assertEqual(self.verdict(DOCKED, docked=False), "UNSAFE")
        self.assertEqual(self.verdict(DOCKED, abort_t=400.0), "UNSAFE")
        self.assertEqual(self.verdict(FLOWN, min_clearance_m=-0.1), "UNSAFE")

    def test_loose_endings(self):
        self.assertEqual(self.verdict(FLOWN, held_last_minute=False), "LOOSE")
        self.assertEqual(self.verdict(FLOWN, end_drift_m=8.0), "LOOSE")
        self.assertEqual(self.verdict(FLOWN, abort_t=310.0, abort_clearance_m=9.0), "LOOSE")

    def test_flights_that_tested_nothing(self):
        for change in ({"error": "x"}, {"failure": None}, {"link_ok": False}, {"link_ok": None}, {"sim_errors": 1}):
            with self.subTest(change):
                self.assertEqual(self.verdict(FLOWN, **change), "NOT TESTED")
        self.assertEqual(self.verdict(DOCKED, contact_t=290.0), "NOT TESTED")

    def test_wilson_interval(self):
        low, high = fr.wilson(20, 20)
        self.assertAlmostEqual(low, 0.8389, places=3)
        self.assertAlmostEqual(high, 1.0)
        low, high = fr.wilson(50, 100)
        self.assertAlmostEqual(low, 0.4038, places=3)
        self.assertAlmostEqual(high, 0.5962, places=3)

    def test_the_report_counts_only_tested_flights(self):
        rows = [dict(FLOWN, verdict="HELD", reason="", prop_used_kg=20.0),
                dict(DOCKED, verdict="UNSAFE", reason="too fast"), dict(FLOWN, verdict="NOT TESTED", reason="x")]
        text = fr.report(rows)
        self.assertIn("Safe: 1 of 2 flights (50.0 %", text)
        self.assertIn("thruster dead T04", text)


# Verifies: SIM-010 (random failures per seed)
class Draws(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        g = runpy.run_path(str(DATA / "geometry.py"))
        cls.nominal = {k: v for k, v in g.items() if k.isupper()}
        cls.source = compile((DATA / "dispersions.py").read_text(), "dispersions.py", "exec")

    def draw(self, seed):
        ns = dict(self.nominal)
        exec(self.source, ns)
        return ns

    def test_random_failures_are_complete_and_only_touch_known_switches(self):
        ns = self.draw(1)
        kinds = set()
        for seed in range(400):
            f = ns["random_failure"](ns["dispersion_rng"]("failure", seed))
            kinds.add(f["kind"])
            self.assertTrue(60.0 <= f["t"] <= 500.0)
            self.assertTrue(f["events"])
            for t, change in f["events"]:
                self.assertRegex(change, r"^hw\.(rcs\.(health|stuck_open|(open|close)_delay_s)\[([4-9]|1[0-5])\]"
                                         r"|sensors\.(imu|st|rps|gps|iss_link)_fail) = [\d.]+$")
                self.assertGreaterEqual(t, f["t"])
            self.assertTrue(fr.describe(f))
        self.assertEqual(kinds, {k for k, _ in ns["FAILURE_KINDS"]})


if __name__ == "__main__":
    unittest.main()
