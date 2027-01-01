# SPDX-License-Identifier: Apache-2.0
"""viewer_bridge: hand-controller and thruster-failure requests and the stick watchdog,
against a socket pair standing in for the Trick variable server."""

import io
import json
import math
import os
import re
import socket
import sys
import time
import unittest

from support import GROUND

os.environ.setdefault("RPOD_VS_PORT", "1")   # never the real variable server
sys.path.insert(0, str(GROUND))
import viewer_bridge as vb  # noqa: E402


class FakeHandler:
    def __init__(self, path):
        self.path = path
        self.code = None
        self.wfile = io.BytesIO()

    def send_response(self, code):
        self.code = code

    def send_header(self, *_):
        pass

    def end_headers(self):
        pass


class WithSim(unittest.TestCase):
    def setUp(self):
        self.sim, ours = socket.socketpair()
        self.sim.settimeout(1.0)
        vb._sock = ours
        vb._hc_deflected = False

    def tearDown(self):
        vb._sock.close()
        vb._sock = None
        self.sim.close()

    def sim_reads(self):
        return self.sim.recv(65536).decode()


# Verifies: GND-007 (hand-controller relay)
class HandControllers(WithSim):
    def post(self, body):
        h = FakeHandler("/viewer/hc")
        self.assertTrue(vb.handle_post(h, body))
        return h

    def test_parse(self):
        self.assertEqual(vb.parse_hc(b'{"thc": [2, -0.5, 0], "rhc": [0, 0, 1]}'),
                         ([1.0, -0.5, 0.0], [0.0, 0.0, 1.0]))
        self.assertEqual(vb.parse_hc(b"{}"), ([0.0] * 3, [0.0] * 3))
        for bad in (b"[1]", b'{"thc": [1, 2]}', b'{"thc": ["a", 0, 0]}', b"nope",
                    b'{"rhc": [NaN, 0, 0]}', b'{"thc": null}'):
            with self.subTest(bad), self.assertRaises(ValueError):
                vb.parse_hc(bad)

    def test_bad_payload_is_400_and_sets_nothing(self):
        h = self.post(b'{"thc": [1, 2]}')
        self.assertEqual(h.code, 400)
        self.sim.settimeout(0.1)
        with self.assertRaises(socket.timeout):
            self.sim.recv(1)

    def test_deflection_sets_sim_vars(self):
        h = self.post(b'{"thc": [0, 0, 1], "rhc": [0, 0, 0]}')
        self.assertEqual(h.code, 200)
        self.assertIn(b'"OK"', h.wfile.getvalue())
        self.assertIn('trick.var_set("hw.simlink.thc[2]", 1.0000)', self.sim_reads())

    def test_watchdog_centres_a_silent_deflection(self):
        self.post(b'{"thc": [0, 0, 1], "rhc": [0, 0, 0]}')
        self.sim_reads()
        t = vb._hc_last
        self.assertFalse(vb.hc_check(t + vb.HC_TIMEOUT_S - 0.1))
        self.assertTrue(vb.hc_check(t + vb.HC_TIMEOUT_S + 0.1))
        self.assertIn('trick.var_set("hw.simlink.thc[2]", 0.0000)', self.sim_reads())
        self.assertFalse(vb.hc_check(t + 100))     # once

    def test_watchdog_leaves_centred_sticks_alone(self):
        self.post(b'{"thc": [0, 0, 0], "rhc": [0, 0, 0]}')
        self.sim_reads()
        self.assertFalse(vb.hc_check(time.monotonic() + 100))

    def test_no_sim(self):
        vb._sock.close()
        vb._sock = None
        h = self.post(b'{"thc": [0, 0, 1]}')
        self.assertIn(b"sim not connected", h.wfile.getvalue())
        self.assertFalse(vb._hc_deflected)
        vb._sock = socket.socket()    # for tearDown


# Verifies: GND-008 (thruster failures: what is relayed and what is refused)
class ThrusterFailures(WithSim):
    def post(self, body):
        h = FakeHandler("/viewer/thrusters")
        self.assertTrue(vb.handle_post(h, body))
        return h

    def assert_sim_got_nothing(self):
        self.sim.settimeout(0.05)
        with self.assertRaises(socket.timeout):
            self.sim.recv(1)

    def test_sets_one_thruster(self):
        for body, want in ((b'{"thruster": 4, "percent": 70}', "[4]\", 0.7000)"),
                           (b'{"thruster": 15, "percent": 0}', "[15]\", 0.0000)"),
                           (b'{"thruster": 9, "percent": 12.5}', "[9]\", 0.1250)")):
            with self.subTest(body):
                h = self.post(body)
                self.assertEqual((h.code, h.wfile.getvalue()), (200, b'{"status": "OK"}'))
                self.assertEqual(self.sim_reads(), 'trick.var_set("hw.rcs.health' + want + "\n")

    def test_restore_sets_every_settable_thruster_and_only_health(self):
        self.assertEqual(self.post(b'{"restore": true}').code, 200)
        self.assertEqual(self.sim_reads().splitlines(),
                         ['trick.var_set("hw.rcs.health[%d]", 1.0000)' % i for i in range(4, 16)])

    def test_bad_requests_are_400_and_set_nothing(self):
        bad = [b'{"thruster": %s, "percent": 50}' % t
               for t in (b"0", b"3", b"16", b"-1", b"4.0", b"true", b'"4"', b"null", b"[4]", b"NaN")]
        bad += [b'{"thruster": 4, "percent": %s}' % p
                for p in (b"-1", b"101", b"NaN", b"Infinity", b"-Infinity", b"true", b'"50"', b"null", b"1e999", b"[0]")]
        bad += [b"", b"nope", b"[]", b"4", b"{}", b'{"thruster": 4}', b'{"percent": 4}', b'{"restore": false}',
                b'{"restore": 1}', b'{"restore": true, "thruster": 4}',
                b'{"thruster": 4, "percent": 0, "var": "hw.rcs.thrust_N"}']
        for body in bad:
            with self.subTest(body):
                self.assertEqual(self.post(body).code, 400)
        self.assert_sim_got_nothing()

    def test_a_failure_is_not_undone_by_the_stick_watchdog(self):
        self.post(b'{"thruster": 4, "percent": 0}')
        self.sim_reads()
        self.assertFalse(vb.hc_check(time.monotonic() + 100))
        self.assert_sim_got_nothing()

    def test_no_sim(self):
        vb._sock.close()
        vb._sock = None
        self.assertIn(b"sim not connected", self.post(b'{"thruster": 4, "percent": 0}').wfile.getvalue())
        vb._sock = socket.socket()    # for tearDown

    def test_the_stream_reports_health_and_enable(self):
        snap = vb.snapshot_from_vars({"hw.rcs.health[4]": 0.7, "hw.rcs.enabled[5]": 0})
        self.assertEqual((snap["rcs_health"][4], snap["rcs_enabled"][5]), (0.7, 0.0))
        self.assertIsNone(snap["rcs_health"][6])


# Verifies: GND-009 (the score's data and limits: what the bridge streams and serves)
class ManualScore(unittest.TestCase):
    def test_the_stream_reports_the_contact_conditions(self):
        snap = vb.snapshot_from_vars({"docking.mech.first_contact_t": 812.5, "docking.mech.contact_speed_mps": 0.08,
                                      "docking.mech.contact_lateral_m": 0.02, "docking.mech.contact_angle_rad": 0.01,
                                      "docking.mech.soft_capture_t": -1, "docking.mech.hard_mate_t": -1,
                                      "hw.truth.cp_vel_tp[0]": 0.01, "hw.truth.att_err[2]": 0.02})
        self.assertEqual([snap[k] for k in ("contact_t", "contact_speed", "contact_lateral", "contact_angle",
                                            "soft_capture_t", "hard_mate_t")], [812.5, 0.08, 0.02, 0.01, -1, -1])
        self.assertEqual((snap["cp_vel"], snap["att_vec"]), ([0.01, None, None], [None, None, 0.02]))

    def test_a_recording_without_them_gives_none(self):
        snap = vb.snapshot_from_vars({})
        self.assertIsNone(snap["contact_t"])
        self.assertEqual(snap["att_vec"], [None] * 3)

    def test_limits_are_mc_verifys(self):
        sys.path.insert(0, str(GROUND.parent / "tools"))
        import mc_verify
        h = FakeHandler("/viewer/limits.json")
        self.assertTrue(vb.handle_get(h))
        self.assertEqual(h.code, 200)
        want = {f: {"low": lo, "high": hi, "unit": u} for _, _, f, lo, hi, u in mc_verify.LIMITS
                if f.startswith("contact_")}
        self.assertEqual(json.loads(h.wfile.getvalue()), want)
        # the page judges exactly these, by the same names
        score = (GROUND / "viewer" / "score.js").read_text()
        self.assertEqual(set(re.findall(r"field: '(contact_\w+)'", score)), set(want))


class ViewerPaths(unittest.TestCase):
    def test_redirect_keeps_query(self):
        h = FakeHandler("/viewer?cam=dock")
        headers = {}
        h.send_header = lambda k, v: headers.__setitem__(k, v)
        self.assertTrue(vb.handle_get(h))
        self.assertEqual(h.code, 301)
        self.assertEqual(headers["Location"], "/viewer/?cam=dock")

    def test_not_ours(self):
        self.assertFalse(vb.handle_get(FakeHandler("/state")))
        self.assertFalse(vb.handle_post(FakeHandler("/cmd"), b"{}"))


class EarthPlacement(unittest.TestCase):
    # The sim's own ISS state (J2000) at sim times 0 and 30 s, and the point
    # below it by JEOD's Earth rotation (earth.planet.pfix), recorded 2026-12-30
    R = "iss.dyn_body.composite_body.state.trans.position[%d]"
    V = "iss.dyn_body.composite_body.state.trans.velocity[%d]"
    CASES = [
        (0.0, [-4444566.229, 1158484.808, 5005918.930], [-3941.647, -6240.062, -2053.467], 47.317, -174.828),
        (30.0, [-4560257.137, 970657.529, 4941462.203], [-3770.344, -6280.566, -2243.241], 46.517, -172.368),
    ]

    def snap(self, t, r, v):
        values = {"trick_sys.sched.time_tics": t, "trick_sys.sched.time_tic_value": 1.0}
        for i in range(3):
            values[self.R % i], values[self.V % i] = r[i], v[i]
        return vb.snapshot_from_vars(values)

    def test_the_station_is_over_the_place_jeod_says(self):
        for t, r, v, lat, lon in self.CASES:
            x, y, z, w = self.snap(t, r, v)["ground_q"]
            up = [-2 * (x * z + w * y), -2 * (y * z - w * x), 2 * (x * x + y * y) - 1]    # LVLH -Z
            self.assertAlmostEqual(math.degrees(math.asin(up[2])), lat, delta=0.01)
            self.assertAlmostEqual(math.degrees(math.atan2(up[1], up[0])), lon, delta=0.01)

    def test_quaternion_is_a_rotation_all_round_the_orbit(self):
        for deg in range(0, 360, 15):
            a = math.radians(deg)
            r = [7e6 * math.cos(a), 4e6 * math.sin(a), 5.7e6 * math.sin(a)]
            v = [-7e3 * math.sin(a), 4e3 * math.cos(a), 5.7e3 * math.cos(a)]
            x, y, z, w = vb.ground_quaternion(r, v, vb.sim_epoch())
            up = [-2 * (x * z + w * y), -2 * (y * z - w * x), 2 * (x * x + y * y) - 1]
            want = vb.earth_fixed(vb._unit(r), vb.sim_epoch())
            for got, expected in zip(up, want):
                self.assertAlmostEqual(got, expected, places=9)

    def test_no_orbit_no_placement(self):
        self.assertNotIn("ground_q", vb.snapshot_from_vars({}))


if __name__ == "__main__":
    unittest.main()
