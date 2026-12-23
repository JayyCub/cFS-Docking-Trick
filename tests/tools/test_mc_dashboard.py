# SPDX-License-Identifier: Apache-2.0
"""tools/mc_dashboard.py: what the page is told about a run."""

import http.client
import json
import os
import re
import sys
import tempfile
import threading
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import mc_dashboard as dash  # noqa: E402

T0 = 1_800_000_000.0
BASE = [json.loads(line) for line in dash.BASELINE.read_text().splitlines()]


class RunDir(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.logs = Path(tmp.name)
        self.run_dir = self.logs / "mc_20261223_120000"
        self.run_dir.mkdir()

    def fly(self, rows, last=20, current=None, meta=True):
        """A run directory as monte_carlo.sh leaves it: 100 s per case."""
        if meta:
            (self.run_dir / "run.json").write_text(json.dumps(
                {"first": 1, "last": last, "pid": 1, "started": T0 - 30, "baseline": None}))
        self.touch("fsw_build.log", T0)
        for i, r in enumerate(rows):
            (self.run_dir / f"seed_{r['seed']}").mkdir()
            self.touch(f"closed_loop_{r['seed']}.out", T0 + 100 * (i + 1))
        (self.run_dir / "results.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
        if current:
            (self.run_dir / f"seed_{current}").mkdir()

    def touch(self, name, t, text=""):
        path = self.run_dir / name
        path.write_text(text)
        os.utime(path, (t, t))

    def state(self, now=T0, alive=True):
        return dash.run_state(self.run_dir, now=now, alive=lambda pid: alive)


class State(RunDir):
    def test_building(self):
        self.fly([])
        self.assertEqual(self.state()["state"], "building")

    def test_running_with_estimate(self):
        self.fly(BASE[:5], current=6)
        s = self.state(now=T0 + 540)
        self.assertEqual((s["state"], s["total"], s["current"]["seed"]), ("running", 20, 6))
        self.assertAlmostEqual(s["typical_s"], 100)
        self.assertAlmostEqual(s["remaining_s"], 15 * 100 - 40)

    def test_finished(self):
        self.fly(BASE)
        s = self.state(alive=False)
        self.assertEqual(s["state"], "finished")
        self.assertIsNone(s["current"])
        self.assertEqual(s["baseline"]["state"], "matches")

    def test_killed_run_is_stopped(self):
        self.fly(BASE[:5], current=6)
        self.assertEqual(self.state(alive=False)["state"], "stopped")

    def test_container_run_is_judged_by_its_files(self):
        # its pid is the container's: never looked up here
        self.fly(BASE[:5], current=6)
        meta = self.run_dir / "run.json"
        meta.write_text(json.dumps(dict(json.loads(meta.read_text()), container=True)))
        now = max(p.stat().st_mtime for p in self.run_dir.iterdir())
        self.assertEqual(self.state(now=now + 60, alive=False)["state"], "running")
        self.assertEqual(self.state(now=now + 3600, alive=True)["state"], "stopped")

    def test_run_from_before_run_json(self):
        self.fly(BASE, meta=False)
        s = dash.run_state(self.run_dir)
        self.assertEqual((s["state"], s["total"]), ("finished", 20))

    def test_half_written_row_is_left_for_later(self):
        self.fly(BASE[:2], current=3)
        with open(self.run_dir / "results.jsonl", "a") as f:
            f.write('{"docked": tr')
        self.assertEqual(len(self.state()["rows"]), 2)

    def test_nan_becomes_valid_json(self):
        self.fly([dict(BASE[0], contact_speed_mps=float("nan"))], current=2)
        json.dumps(self.state(), allow_nan=False)

    def test_failed_case_counts(self):
        self.fly([BASE[0], {"docked": False, "seed": 2, "error": "did not start"}], current=3)
        s = self.state()
        self.assertEqual((s["outcomes"]["docked"], s["outcomes"]["cases"]), (1, 2))
        self.assertEqual([r["good"] for r in s["rows"]], [True, False])


    def test_case_outside_a_limit_is_a_problem(self):
        self.fly([dict(BASE[0], contact_speed_mps=0.104)], current=2)
        r = self.state()["rows"][0]
        self.assertEqual((r["good"], r["outside"]), (False, ["MSN-002"]))


    def test_missing_value_does_not_hide_a_broken_limit(self):
        self.fly([dict(BASE[0], contact_speed_mps=0.104), {"docked": False, "seed": 2, "error": "x"}], current=3)
        verdicts = {r[0]: r[2] for r in self.state()["requirements"]}
        self.assertEqual((verdicts["MSN-002"], verdicts["MSN-003"]), ("FAIL", "MISSING"))


class Baseline(RunDir):
    def test_no_verdict_from_a_few_seeds(self):
        self.fly(BASE[:dash.MIN_COMPARE - 1], current=dash.MIN_COMPARE)
        self.assertEqual(self.state()["baseline"]["state"], "early")

    def test_short_finished_run_is_not_judged(self):
        self.fly([dict(r, contact_speed_mps=r["contact_speed_mps"] + 0.01) for r in BASE[:2]], last=2)
        s = self.state(alive=False)
        self.assertEqual((s["state"], s["baseline"]["state"]), ("finished", "early"))

    def test_partial_run_is_compared_on_its_own_seeds(self):
        self.fly(BASE[:12], current=13)
        b = self.state()["baseline"]
        self.assertEqual((b["state"], b["used"]), ("matches", 12))

    def test_shift_is_reported(self):
        self.fly([dict(r, contact_speed_mps=r["contact_speed_mps"] + 0.01) for r in BASE])
        b = self.state()["baseline"]
        self.assertEqual(b["state"], "differs")
        self.assertTrue(b["fails"][0].startswith("contact_speed_mps"))


class Pieces(RunDir):
    def test_wilson(self):
        lo, hi = dash.wilson(20, 20)
        self.assertAlmostEqual(lo, 0.839, places=3)
        self.assertAlmostEqual(hi, 1.0)
        self.assertIsNone(dash.wilson(0, 0))

    def test_events(self):
        self.fly([], current=4)
        self.touch("seed_4/closed_loop_seed_4_cfs.log", T0,
                   "..EVS Port1 1980-012-14:03:49.8 66/1/GNC_APP 11: GNC mode: CORRECT → APPROACH (lat=0.05m)\n"
                   "EVS Port1 1980-012-14:03:51.1 66/1/GNC_APP 21: GNC_APP: HOLD POINT 1 — braking\n"
                   "EVS Port1 1980-012-14:03:51.1 66/1/NAV 3: something else\n")
        self.touch("seed_4/closed_loop_seed_4_sim.log", T0,
                   "DockingMechanism: t=508.25 latch 0 engaged (axial 0.0044 m)\n"
                   "DockingMechanism: t=588.46 HARD MATE (axial 0.0001 m)\n")
        self.assertEqual(dash.case_events(self.run_dir, 4),
                         ["GNC mode: CORRECT → APPROACH (lat=0.05m)", "HOLD POINT 1 — braking",
                          "t=588.46 HARD MATE (axial 0.0001 m)"])

    def test_host_names(self):
        for host in ("localhost:8090", "127.0.0.1:8090", "192.168.1.20:8090", "[::1]:8090"):
            self.assertTrue(dash.host_ok(host), host)
        for host in ("evil.example:8090", "", "localhost.evil.example"):
            self.assertFalse(dash.host_ok(host), host)

    def test_runner_records_what_the_dashboard_reads(self):
        script = (ROOT / "tools" / "monte_carlo.sh").read_text()
        self.assertIn('>"$OUT/run.json"', script)
        for key in ("first", "last", "pid", "started", "baseline"):
            self.assertRegex(script, re.escape(f'"{key}":'))


class Server(RunDir):
    def setUp(self):
        super().setUp()
        self.fly(BASE)
        handler = type("H", (dash.Handler,), {"run_logs": self.logs})
        server = dash.Server(("127.0.0.1", 0), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.port = server.server_address[1]

    def get(self, path, **headers):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        self.addCleanup(c.close)
        c.request("GET", path, headers=headers)
        r = c.getresponse()
        return r.status, r.read()

    def test_page_and_state(self):
        for path in ("/", "/dashboard.js", "/dashboard.css"):
            self.assertEqual(self.get(path)[0], 200, path)
        status, body = self.get("/api/state")
        self.assertEqual((status, json.loads(body)["run"]), (200, self.run_dir.name))

    def test_case(self):
        status, body = self.get(f"/api/case?run={self.run_dir.name}&seed=3")
        self.assertEqual((status, json.loads(body)["row"]["seed"]), (200, 3))
        self.assertEqual(self.get(f"/api/case?run={self.run_dir.name}&seed=99")[0], 404)

    def test_nothing_outside_the_runs_is_served(self):
        for path in ("/api/state?run=../..", "/api/case?run=..&seed=1", "/../console/index.html",
                     f"/api/case?run={self.run_dir.name}&seed=../1", "/%2e%2e/console/index.html"):
            self.assertEqual(self.get(path)[0], 404, path)

    def test_foreign_host_is_refused(self):
        self.assertEqual(self.get("/api/state", Host="evil.example")[0], 403)


if __name__ == "__main__":
    unittest.main()
