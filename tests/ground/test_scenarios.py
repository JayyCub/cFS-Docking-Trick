# SPDX-License-Identifier: Apache-2.0
"""The scenario list the sim and the ground share, and the console's request
to run.sh to fly another one."""

import os
import re
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import support  # noqa: F401  (puts ground/ on the path)
import scenarios

ROOT = Path(__file__).resolve().parents[2]
HEADERS = {"hw.sensors": "sensors", "hw.rcs": "rcs"}


def namespace():
    ns = {}
    exec(scenarios.SCENARIOS_PY.read_text(), ns)
    return ns


class ScenarioData(unittest.TestCase):

    def test_entries_are_complete(self):
        for name, s in scenarios.load().items():
            with self.subTest(name):
                self.assertRegex(name, r"^[a-z][a-z0-9_]*$")
                self.assertTrue(s["title"] and s["summary"])
                self.assertIn(s["expect"], ("dock", "hold", "abort", "hover", "depart"))

    def test_faults_name_real_hardware_switches(self):
        for name, s in scenarios.load().items():
            for variable, start, duration in s.get("faults", []):
                with self.subTest(name, variable=variable):
                    owner, field = variable.rsplit(".", 1)
                    text = "".join(p.read_text() for p in
                                   (ROOT / "sim/models/rpod" / HEADERS[owner] / "include").glob("*.hh"))
                    self.assertRegex(text, r"\b(int|double) %s\b" % re.escape(field.split("[")[0]))
                    self.assertGreater(start, 0)
                    self.assertTrue(duration is None or duration > 0)

    def test_nominal_changes_nothing(self):
        ns = namespace()
        self.assertEqual(ns["scenario_start"]("nominal", [28.3, -0.6, 0.1], [0.0, 0.0, 0.0]),
                         ([28.3, -0.6, 0.1], [0.0, 0.0, 0.0]))
        self.assertEqual(ns["scenario_events"]("nominal"), [])

    def test_long_approach_starts_on_the_docking_axis_in_lidar_range(self):
        g = {}
        exec((ROOT / "sim/SIM_rpod/Modified_data/geometry.py").read_text(), g)
        start = namespace()["scenario_start"]("long_approach", g["DRAGON_CM_FROM_PORT_L"], [0.0] * 3)[0]
        docked = g["docked_pose"]()[0]
        axis = g["mat_vec"](g["transpose"](g["ypr_T_T_L"](g["ISS_TEA_YAW"], g["ISS_TEA_PITCH"], g["ISS_TEA_ROLL"])),
                            [1.0, 0.0, 0.0])
        d = [s - c for s, c in zip(start, docked)]
        along = sum(a * b for a, b in zip(d, axis))
        off = sum((a - along * b) ** 2 for a, b in zip(d, axis)) ** 0.5
        self.assertAlmostEqual(along, 235.0, delta=1.0)
        self.assertLess(off, 1.0)

    def test_events_fail_then_recover(self):
        ns = namespace()
        ns["SCENARIOS"]["t"] = {"faults": [("hw.sensors.rps_fail", 10.0, 5.0), ("hw.rcs.enabled[4]", 2.0, None)]}
        self.assertEqual(ns["scenario_events"]("t"), [(2.0, "hw.rcs.enabled[4] = 0"),
                                                       (10.0, "hw.sensors.rps_fail = 1"),
                                                       (15.0, "hw.sensors.rps_fail = 0")])


class ScenarioRequest(unittest.TestCase):

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.file = Path(d.name) / "request"

    def supervised(self):
        return mock.patch.dict(os.environ, {"RPOD_SCENARIO_FILE": str(self.file)})

    def test_request_reaches_run_sh(self):
        with self.supervised():
            self.assertEqual(scenarios.request("gps_outage"), "OK")
            self.assertEqual(self.file.read_text(), "gps_outage\n")
            self.assertTrue(scenarios.state()["pending"])

    def test_unknown_names_are_refused(self):
        with self.supervised():
            for bad in ("nope", "", None, 3, ["nominal"], "nominal; rm"):
                with self.subTest(bad=bad):
                    self.assertTrue(scenarios.request(bad).startswith("ERROR"))
        self.assertFalse(self.file.exists())

    def test_without_run_sh_nothing_can_restart(self):
        with mock.patch.dict(os.environ):
            os.environ.pop("RPOD_SCENARIO_FILE", None)
            self.assertTrue(scenarios.request("nominal").startswith("ERROR"))
            self.assertFalse(scenarios.state()["can_restart"])

    def test_state_names_the_scenario_being_flown(self):
        Path(f"{self.file}.current").write_text("far_start\n")
        with self.supervised():
            self.assertEqual(scenarios.state()["current"], "far_start")


if __name__ == "__main__":
    unittest.main()
