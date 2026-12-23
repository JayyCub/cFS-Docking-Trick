# SPDX-License-Identifier: Apache-2.0
"""Console configuration (defaults < environment < options) and the TO_LAB
destination choice."""

import io
import os
import socket
import sys
import unittest
from unittest import mock

from support import GROUND

os.environ.setdefault("RPOD_VS_PORT", "1")   # never the real variable server
sys.path.insert(0, str(GROUND))
import console_server as cs  # noqa: E402
import mission_db as db  # noqa: E402


class Config(unittest.TestCase):
    def parse(self, argv, env=None):
        with mock.patch.dict(os.environ, env or {}, clear=False):
            for k in ("RPOD_HTTP_HOST", "RPOD_HTTP_PORT", "RPOD_TLM_PORT", "RPOD_CI_ADDR", "RPOD_TLM_DEST"):
                if env is None or k not in env:
                    os.environ.pop(k, None)
            return cs.parse_args(argv)

    # Verifies: GND-004
    def test_defaults(self):
        c = self.parse([])
        self.assertEqual((c.http_host, c.http_port, c.tlm_port, c.ci_host, c.ci_port, c.tlm_dest, c.tlm_enable),
                         ("127.0.0.1", 8080, 2234, "127.0.0.1", 1234, None, True))

    def test_environment_then_options(self):
        env = {"RPOD_HTTP_PORT": "9000", "RPOD_CI_ADDR": "10.0.0.5", "RPOD_TLM_DEST": "10.0.0.9"}
        c = self.parse([], env)
        self.assertEqual((c.http_port, c.ci_host, c.ci_port, c.tlm_dest), (9000, "10.0.0.5", 1234, "10.0.0.9"))
        c = self.parse(["--http-port", "9100", "--ci-addr", "10.0.0.6:1300", "--no-tlm-enable"], env)
        self.assertEqual((c.http_port, c.ci_host, c.ci_port, c.tlm_enable), (9100, "10.0.0.6", 1300, False))

    def test_demo(self):
        c = self.parse(["--demo"], {"RPOD_HTTP_PORT": "9000"})
        self.assertEqual((c.demo, c.http_port, c.tlm_enable), (True, cs.DEMO_HTTP_PORT, False))
        self.assertEqual(self.parse(["--demo", "--http-port", "8097"]).http_port, 8097)

    def test_bad_ci_addr(self):
        with mock.patch("sys.stderr", io.StringIO()), self.assertRaises(SystemExit):
            self.parse(["--ci-addr", "host:port"])


class TlmDest(unittest.TestCase):
    def test_docker_name_used_when_it_resolves(self):
        with mock.patch("socket.gethostbyname", return_value="192.168.65.2"):
            self.assertEqual(db.resolve_tlm_dest()[0], "192.168.65.2")

    def test_fallback_when_unresolvable(self):
        with mock.patch("socket.gethostbyname", side_effect=socket.gaierror(8, "nope")):
            self.assertEqual(db.resolve_tlm_dest()[0], db.TLM_DEST_FALLBACK)

    def test_fallback_when_loopback(self):
        """The container's own loopback would swallow the downlink."""
        with mock.patch("socket.gethostbyname", return_value="127.0.0.1"):
            self.assertEqual(db.resolve_tlm_dest()[0], db.TLM_DEST_FALLBACK)

    def test_explicit(self):
        self.assertEqual(db.resolve_tlm_dest("10.1.2.3"), ("10.1.2.3", "10.1.2.3"))
        with mock.patch("socket.gethostbyname", side_effect=socket.gaierror(8, "nope")):
            with self.assertRaises(ValueError):
                db.resolve_tlm_dest("no-such-host.invalid")


if __name__ == "__main__":
    unittest.main()
