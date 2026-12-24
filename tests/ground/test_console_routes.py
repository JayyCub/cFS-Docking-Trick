# SPDX-License-Identifier: Apache-2.0
"""The console server's pages and routes over real HTTP: the Monte Carlo
dashboard under /montecarlo/, the scenario restart and what may not do it."""

import http.client
import json
import os
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock

import support  # noqa: F401  (puts ground/ on the path)

os.environ.setdefault("RPOD_VS_PORT", "1")   # never the real variable server
import console_server as cs  # noqa: E402
import mission_db as db  # noqa: E402
import scenarios  # noqa: E402


class Served(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.logs = self.tmp / "run_logs"
        (self.logs / "mc_20261223_120000").mkdir(parents=True)
        (self.tmp / "secret.json").write_text("{}")
        self.request_file = self.tmp / "scenario"
        for patch in (mock.patch.object(cs, "MC_RUN_LOGS", self.logs),
                      mock.patch.object(cs, "_restart", scenarios.Restart()),
                      mock.patch.dict(os.environ, {"RPOD_SCENARIO_FILE": str(self.request_file)}),
                      mock.patch.dict(cs._gnc_state, {"restart": None}),
                      mock.patch("builtins.print")):
            patch.start()
            self.addCleanup(patch.stop)
        server = cs.ConsoleHTTPServer(("127.0.0.1", 0), cs.ConsoleHandler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.port = server.server_address[1]

    def request(self, method, path, body=None, **headers):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        self.addCleanup(c.close)
        c.request(method, path, body=body, headers={k.replace("_", "-"): v for k, v in headers.items()})
        r = c.getresponse()
        return r.status, r.headers, r.read()

    def get(self, path, **headers):
        return self.request("GET", path, **headers)

    def post_scenario(self, name, **headers):
        headers = {"Content_Type": "application/json", **headers}
        status, _, body = self.request("POST", "/scenario", json.dumps({"name": name}), **headers)
        return status, json.loads(body)["status"]


class Pages(Served):
    def test_every_page_links_to_the_others(self):
        for path in ("/", "/viewer/", "/viewer/?embed=1", "/montecarlo/"):
            status, _, body = self.get(path)
            self.assertEqual(status, 200, path)
            for href in (b'href="/"', b'href="/viewer/"', b'href="/montecarlo/"'):
                self.assertIn(href, body, path)

    def test_only_the_console_may_frame_a_page(self):
        for path in ("/", "/viewer/", "/montecarlo/", "/state"):
            headers = self.get(path)[1]
            self.assertEqual(headers["X-Frame-Options"], "SAMEORIGIN", path)
            self.assertEqual(headers["Content-Security-Policy"], "frame-ancestors 'self'", path)

    def test_new_page_modules(self):
        for path in ("/view3d.js", "/scenario.js", "/thrusters.js", "/viewer/thruster_marks.js", "/viewer/keys.js"):
            self.assertEqual(self.get(path)[0], 200, path)


class MonteCarlo(Served):
    def test_dashboard_under_its_own_root(self):
        status, headers, _ = self.get("/montecarlo?x=1")
        self.assertEqual((status, headers["Location"]), (301, "/montecarlo/?x=1"))
        for path in ("/montecarlo/", "/montecarlo/dashboard.js", "/montecarlo/dashboard.css"):
            self.assertEqual(self.get(path)[0], 200, path)
        status, _, body = self.get("/montecarlo/api/state")
        self.assertEqual((status, json.loads(body)["runs"]), (200, ["mc_20261223_120000"]))
        self.assertEqual(self.get("/montecarlo/api/case?run=mc_20261223_120000&seed=1")[0], 404)

    def test_nothing_outside_the_dashboard_is_served(self):
        for path in ("/montecarlo/../console/index.html", "/montecarlo/%2e%2e/console/index.html",
                     "/montecarlo//etc/passwd", "/montecarlo/../../console_server.py",
                     "/montecarlo/api/state?run=..", "/montecarlo/api/state?run=../run_logs",
                     "/montecarlo/api/case?run=..&seed=1", "/montecarlo/api/case?run=mc_20261223_120000&seed=../1",
                     "/montecarlo/secret.json"):
            self.assertEqual(self.get(path)[0], 404, path)

    def test_foreign_host_is_refused(self):
        for path in ("/montecarlo/", "/montecarlo/api/state", "/scenarios"):
            self.assertEqual(self.get(path, Host="evil.example")[0], 403, path)

    def test_the_dashboard_takes_no_posts(self):
        self.assertEqual(self.request("POST", "/montecarlo/api/state", "{}", Content_Type="application/json")[0], 404)


class Scenario(Served):
    def test_restart_is_requested_and_shown(self):
        self.assertEqual(self.post_scenario("gps_outage"), (200, "OK"))
        self.assertEqual(self.request_file.read_text(), "gps_outage\n")
        state = json.loads(self.get("/scenarios")[2])
        self.assertEqual((state["restarting"], state["pending"]), ({"name": "gps_outage"}, True))
        self.assertEqual(json.loads(self.get("/state")[2])["restart"], {"name": "gps_outage"})
        status, text = self.post_scenario("nominal")
        self.assertIn("already under way", text)
        self.assertEqual(self.request_file.read_text(), "gps_outage\n")

    def test_refused_name_starts_nothing(self):
        self.assertTrue(self.post_scenario("no_such")[1].startswith("ERROR"))
        self.assertIsNone(json.loads(self.get("/scenarios")[2])["restarting"])

    def test_other_sites_cannot_restart(self):
        for headers, code in (({"Origin": "http://evil.example"}, 403),
                              ({"Sec_Fetch_Site": "cross-site"}, 403),
                              ({"Sec_Fetch_Site": "same-site"}, 403),
                              ({"Content_Type": "text/plain"}, 415),
                              ({"Host": "evil.example"}, 403)):
            with self.subTest(headers):
                self.assertEqual(self.post_scenario("nominal", **headers)[0], code)
        self.assertFalse(self.request_file.exists())

    def test_the_console_page_may(self):
        origin = f"http://127.0.0.1:{self.port}"
        self.assertEqual(self.post_scenario("nominal", Origin=origin, Sec_Fetch_Site="same-origin"), (200, "OK"))


# Verifies: GND-008 (thruster failures: only from this console)
class Thrusters(Served):
    BODY = json.dumps({"thruster": 4, "percent": 0})

    def setUp(self):
        super().setUp()
        self.sent = []
        patch = mock.patch.object(cs.viewer_bridge, "_send", lambda cmd: self.sent.append(cmd) or True)
        patch.start()
        self.addCleanup(patch.stop)

    def post(self, **headers):
        return self.request("POST", "/viewer/thrusters", self.BODY, **{"Content_Type": "application/json", **headers})[0]

    def test_other_sites_cannot_fail_a_thruster(self):
        for headers, code in (({"Origin": "http://evil.example"}, 403), ({"Sec_Fetch_Site": "cross-site"}, 403),
                              ({"Content_Type": "text/plain"}, 415), ({"Host": "evil.example"}, 403)):
            with self.subTest(headers):
                self.assertEqual(self.post(**headers), code)
        self.assertEqual(self.sent, [])

    def test_the_console_page_may(self):
        self.assertEqual(self.post(Origin=f"http://127.0.0.1:{self.port}", Sec_Fetch_Site="same-origin"), 200)
        self.assertEqual(self.sent, ['trick.var_set("hw.rcs.health[4]", 0.0000)'])


class Restart(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.restart = scenarios.Restart(clock=lambda: self.now)

    def state(self, sim_time, after=0.2, pending=False):
        self.now += after
        return self.restart.on_state(sim_time, pending)

    def test_old_flight_packets_do_not_end_it(self):
        self.state(50.0)
        self.restart.begin("nominal")
        self.assertFalse(self.state(50.2, pending=True))
        self.assertFalse(self.state(50.4))
        self.assertEqual(self.restart.current(), {"name": "nominal"})

    def test_ends_when_sim_time_goes_back(self):
        self.state(50.0)
        self.restart.begin("nominal")
        self.assertTrue(self.state(0.2))
        self.assertIsNone(self.restart.current())

    def test_ends_after_a_silence_however_early_the_restart(self):
        self.state(0.2)
        self.restart.begin("nominal")
        self.assertTrue(self.state(0.4, after=30.0))

    def test_ends_on_the_first_packet_ever(self):
        self.restart.begin("nominal")
        self.assertFalse(self.state(0.2, pending=True))
        self.assertTrue(self.state(0.4, after=10.0))

    def test_gives_up(self):
        self.restart.begin("nominal")
        self.now += scenarios.RESTART_EXPIRY_S + 1
        self.assertIsNone(self.restart.current())

    def test_console_clears_it_from_state_packets(self):
        pkt = db.GNC_STATE.pack({"sim_time": 0.2}, seq=0)
        with mock.patch.object(cs, "_restart", self.restart), mock.patch.object(cs, "RECORD_STATE", False), \
                mock.patch.dict(cs._gnc_state, {}), mock.patch("builtins.print"):
            self.restart.begin("nominal")
            cs.handle_packet(pkt)
            self.assertIsNone(cs._gnc_state["restart"])


if __name__ == "__main__":
    unittest.main()
