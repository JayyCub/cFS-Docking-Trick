# SPDX-License-Identifier: Apache-2.0
"""tools/mc_verify.py: mission requirements checked over a Monte Carlo run."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import mc_verify  # noqa: E402


def case(seed=1, **over):
    r = {"seed": seed, "docked": True, "aborted": False, "sim_errors": 0, "link_ok": True, "timeouts": 0,
         "contact_t": 500.0, "soft_capture_t": 500.5, "hard_mate_t": 560.0,
         "contact_speed_mps": 0.08, "contact_lateral_rate_mps": 0.005, "contact_pitchyaw_rate_dps": 0.05,
         "contact_roll_rate_dps": 0.05, "contact_lateral_m": 0.01, "contact_pitchyaw_deg": 0.5,
         "contact_roll_deg": 0.5, "prop_used_kg": 20.0}
    r.update(over)
    return r


def verdicts(rows):
    return {req: (v, detail) for req, _, v, detail in mc_verify.verify(rows)}


class Verify(unittest.TestCase):

    def test_nominal_all_pass(self):
        v = verdicts([case(i) for i in range(1, 6)])
        self.assertEqual({k: x[0] for k, x in v.items() if x[0] != "PASS"}, {})
        self.assertEqual(len(v), len(mc_verify.LIMITS) + 3)

    def test_a_longer_scenario_has_its_own_propellant_limit(self):
        rows = [case(prop_used_kg=60.0)]
        self.assertEqual(verdicts(rows)["MSN-010"][0], "FAIL")
        out = {req: v for req, _, v, _ in mc_verify.verify(rows, mc_verify.limits("long_approach"))}
        self.assertEqual(out["MSN-012"], "PASS")
        self.assertNotIn("MSN-010", out)
        self.assertEqual(mc_verify.limits("nominal"), mc_verify.LIMITS)

    def test_every_limit_has_a_requirement_id(self):
        for req, _, field, lo, hi, _ in mc_verify.LIMITS:
            self.assertRegex(req, r"^MSN-\d{3}$")
            self.assertLess(lo, hi, field)

    def test_closing_rate_band_is_two_sided(self):
        self.assertEqual(verdicts([case(contact_speed_mps=0.04)])["MSN-002"][0], "FAIL")
        self.assertEqual(verdicts([case(contact_speed_mps=0.101)])["MSN-002"][0], "FAIL")
        self.assertEqual(verdicts([case(contact_speed_mps=0.10)])["MSN-002"][0], "PASS")

    def test_one_failing_seed_fails_and_is_named(self):
        v = verdicts([case(1), case(7, contact_lateral_m=0.12), case(3)])
        self.assertEqual(v["MSN-006"][0], "FAIL")
        self.assertIn("1/3", v["MSN-006"][1])
        self.assertIn("seed 7", v["MSN-006"][1])

    def test_worst_case_reported_for_upper_only_limit(self):
        # with no lower bound the worst case is the largest value, not the one nearest 0
        v = verdicts([case(1, contact_roll_deg=0.0), case(2, contact_roll_deg=3.0)])
        self.assertIn("seed 2", v["MSN-008"][1])

    def test_missing_field_is_not_a_pass(self):
        r = case()
        del r["contact_roll_rate_dps"]
        self.assertEqual(verdicts([r])["MSN-005"][0], "MISSING")

    def test_not_docked_or_aborted_fails_msn001(self):
        self.assertEqual(verdicts([case(docked=False)])["MSN-001"][0], "FAIL")
        self.assertEqual(verdicts([case(aborted=True)])["MSN-001"][0], "FAIL")
        self.assertEqual(verdicts([case(sim_errors=2)])["MSN-001"][0], "FAIL")

    def test_capture_sequence_order(self):
        self.assertEqual(verdicts([case(soft_capture_t=499.0)])["MSN-009"][0], "FAIL")
        self.assertEqual(verdicts([case(hard_mate_t=500.2)])["MSN-009"][0], "FAIL")
        self.assertEqual(verdicts([case(contact_t=None)])["MSN-009"][0], "MISSING")

    def test_link_checks(self):
        self.assertEqual(verdicts([case(timeouts=1)])["IF-003"][0], "FAIL")
        self.assertEqual(verdicts([case(link_ok=False)])["IF-003"][0], "FAIL")
        r = case()
        del r["link_ok"]
        self.assertEqual(verdicts([r])["IF-003"][0], "MISSING")


if __name__ == "__main__":
    unittest.main()
