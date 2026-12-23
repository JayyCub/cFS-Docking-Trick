# SPDX-License-Identifier: Apache-2.0
"""viewer_bridge: hand-controller payload checks and the stick watchdog,
against a socket pair standing in for the Trick variable server."""

import io
import os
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


# Verifies: GND-007 (hand-controller relay)
class HandControllers(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
