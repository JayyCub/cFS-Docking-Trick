# SPDX-License-Identifier: Apache-2.0
"""thruster_failures.py: when a failure is due, and how a flight is judged."""

import sys
import unittest
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[2] / "tools"))
import thruster_failures as tf  # noqa: E402
from auto_go import asks_for_go  # noqa: E402
from viewer_bridge import geometry, parse_thrusters  # noqa: E402

DOCKED = {"link_ok": True, "sim_errors": 0, "missed": 0, "docked": True, "contact_t": 500.0, "contact_speed_mps": 0.08,
          "contact_lateral_rate_mps": 0.01, "contact_pitchyaw_rate_dps": 0.05, "contact_roll_rate_dps": 0.05,
          "contact_lateral_m": 0.02, "contact_pitchyaw_deg": 0.5, "contact_roll_deg": 0.5}
FAILED = {"judge_control": True, "at_hold": True, "failed_t": 250.0, "failed_phase": tf.HOLD,
          "max_att_deg": 2.0, "max_lateral_m": 0.1, "min_clearance_m": 5.0}
HELD = dict(FAILED, link_ok=True, final_phase=tf.HOLD, reaction="HOLD", hold_kgps=0.01, hold_drift_m=0.3)
ABORTED = dict(FAILED, link_ok=True, expects_abort=True, at_hold=False, abort_axial_m=10.0, abort_clearance_m=11.0,
               abort_min_clearance_m=10.8, abort_end_clearance_m=60.0)


class Triggers(unittest.TestCase):

    def test_hold_points_and_fault_holds_are_told_apart(self):
        t = tf.Trigger()
        t.update(100.0, tf.APPROACH, 24.0)
        self.assertFalse(t.due("hold1", 200.0, 20.2))
        t.update(218.0, tf.HOLD, 20.3)
        self.assertFalse(t.due("hold1", 218.0 + tf.SETTLE_S - 1, 20.2))
        self.assertTrue(t.due("hold1", 218.0 + tf.SETTLE_S, 20.2))
        self.assertFalse(t.due("fault_hold", 300.0, 20.2))
        t.update(300.0, tf.APPROACH, 20.2)
        self.assertFalse(t.due(18.0, 310.0, 18.5))
        self.assertTrue(t.due(18.0, 320.0, 17.9))
        t.update(330.0, tf.HOLD, 14.0)
        self.assertTrue(t.due("fault_hold", 330.0 + tf.RESTORE_AFTER_S, 14.0))
        self.assertFalse(t.due("hold1", 400.0, 14.0))
        self.assertFalse(t.due("hold2", 400.0, 14.0))
        t.update(400.0, tf.APPROACH, 14.0)
        t.update(500.0, tf.HOLD, 3.05)
        self.assertTrue(t.due("hold2", 500.0 + tf.SETTLE_S, 3.0))
        self.assertFalse(t.due("fault_hold", 600.0, 3.0))

    def test_every_case_asks_for_something_the_console_accepts(self):
        for name, (_, runs, steps) in tf.CASES.items():
            self.assertGreater(runs, 0)
            for _, action in steps:
                for i, percent in action.get("set", {}).items():
                    with self.subTest(name, thruster=i):
                        parse_thrusters('{"thruster": %d, "percent": %g}' % (i, percent))


class Stops(unittest.TestCase):

    def test_only_unplanned_holds_count(self):
        A, C, H = tf.APPROACH, tf.CORRECT, tf.HOLD
        phase = [A, H, H, C, A, H, C, A, H, C, A, H]
        axial = [21, 20.3, 20, 20, 19, 14.0, 14, 5, 3.05, 3, 2.95, 2.4]
        self.assertEqual(tf.fault_stops(phase, axial), {5, 11})


class AutoGo(unittest.TestCase):

    def test_strict_never_answers_nav_once_guidance_runs(self):
        nav, point = "NAV 11: NAV: relative nav VALID", "HOLD POINT 1 - braking to 20.00 m - awaiting GO"
        for line, started, strict, want in ((nav, False, True, True), (nav, True, True, False),
                                            (point, True, True, True), (nav, True, False, True)):
            with self.subTest(line=line, started=started, strict=strict):
                self.assertEqual(asks_for_go(line, started, strict), want)


class Judging(unittest.TestCase):

    def verdict(self, row, **change):
        return tf.judge(dict(row, **change))[0]

    def test_docking(self):
        self.assertEqual(self.verdict(DOCKED), "OK")
        self.assertEqual(self.verdict(DOCKED, **FAILED), "GAP")                         # nobody noticed
        self.assertEqual(self.verdict(DOCKED, **FAILED, reaction="HOLD"), "OK")
        self.assertEqual(self.verdict(DOCKED, **FAILED, rcs_alerts=["high propellant use"]), "OK")
        self.assertEqual(self.verdict(DOCKED, contact_speed_mps=0.2), "UNSAFE")
        self.assertEqual(self.verdict(DOCKED, docked=False), "UNSAFE")

    def test_hold(self):
        self.assertEqual(self.verdict(HELD), "OK")
        self.assertEqual(self.verdict(HELD, hold_kgps=0.27), "GAP")
        self.assertEqual(self.verdict(HELD, final_phase=tf.CORRECT), "GAP")
        self.assertEqual(self.verdict(HELD, hold_drift_m=8.0), "UNSAFE")
        self.assertEqual(self.verdict(HELD, max_att_deg=170.0), "UNSAFE")
        self.assertEqual(self.verdict(HELD, max_lateral_m=3.0), "UNSAFE")
        self.assertEqual(self.verdict(HELD, min_clearance_m=-0.1), "UNSAFE")

    def test_abort(self):
        self.assertEqual(self.verdict(ABORTED), "OK")
        self.assertEqual(self.verdict(ABORTED, abort_end_clearance_m=15.0), "UNSAFE")
        self.assertEqual(self.verdict(ABORTED, abort_min_clearance_m=6.0), "UNSAFE")

    def test_a_flight_that_did_not_test_the_failure_is_an_error(self):
        for change in ({"link_ok": False}, {"sim_errors": 1}, {"error": "did not run"}, {"missed": 1},
                       {"failed_phase": tf.APPROACH}, {"stray_go_t": 500.0}):
            with self.subTest(change):
                self.assertEqual(self.verdict(HELD, **change), "ERROR")
        self.assertEqual(self.verdict(dict(ABORTED, abort_axial_m=None, link_ok=False)), "ERROR")

    def test_restore_is_not_missed_when_nothing_was_noticed(self):
        self.assertEqual(self.verdict(DOCKED, **FAILED, missed=1, needs_reaction=True), "GAP")


class Clearance(unittest.TestCase):

    def record(self, axial, lateral=0.0):
        """Both vehicles level, ports facing: Dragon's CoM 3.93 m behind its port."""
        g = geometry()
        # Port axes (columns) in ISS structural = LVLH here, and Dragon turned to
        # face the port: T_iss_port * diag(-1, 1, -1) as a quaternion
        T = g["ISS_PORT_T"]
        R = [[-T[i][0], T[i][1], -T[i][2]] for i in range(3)]
        port = [g["ISS_PORT_POS"][i] + T[i][0] * lateral + T[i][2] * axial for i in range(3)]
        cm = [port[i] - R[i][2] * 3.93 for i in range(3)]
        d = {}
        for name, v in (("hw.truth.q_L_B", quaternion(R)), ("hw.truth.q_L_T", [0, 0, 0, 1]),
                        ("hw.truth.chaser_cm_L", cm), ("hw.truth.cp_pos_tp", [lateral, 0.0, axial]),
                        ("dragon.dyn_body.mass.composite_properties.position", [0, 0, -4.0])):
            d.update({"%s[%d]" % (name, i): [x] for i, x in enumerate(v)})
        return tf.hull_clearance(d, 0, g)

    def test_gap_follows_the_range_and_turns_negative_inside_the_hull(self):
        self.assertAlmostEqual(self.record(20.0) - self.record(10.0), 10.0, places=6)
        self.assertGreater(self.record(0.0), 0.0)               # docked: hulls do not touch
        self.assertLess(self.record(-3.0), 0.0)
        self.assertGreater(self.record(-3.0, lateral=60.0), 10.0)


def quaternion(R):
    """[x, y, z, w] of a rotation matrix (body -> LVLH), by its largest term."""
    t = [1 + R[0][0] - R[1][1] - R[2][2], 1 - R[0][0] + R[1][1] - R[2][2],
         1 - R[0][0] - R[1][1] + R[2][2], 1 + R[0][0] + R[1][1] + R[2][2]]
    k = t.index(max(t))
    q = [[t[0], R[0][1] + R[1][0], R[0][2] + R[2][0], R[2][1] - R[1][2]],
         [R[0][1] + R[1][0], t[1], R[1][2] + R[2][1], R[0][2] - R[2][0]],
         [R[0][2] + R[2][0], R[1][2] + R[2][1], t[2], R[1][0] - R[0][1]],
         [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1], t[3]]][k]
    n = sum(x * x for x in q) ** 0.5
    return [x / n for x in q]


if __name__ == "__main__":
    unittest.main()
