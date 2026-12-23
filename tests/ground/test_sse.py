# SPDX-License-Identifier: Apache-2.0
"""SSEBroker: snapshot on connect, and what each overflow policy does with a
page that stops reading."""

import sys
import threading
import time
import unittest

from support import GROUND

sys.path.insert(0, str(GROUND))
import sse  # noqa: E402


class PageStub:
    """Enough of a BaseHTTPRequestHandler for SSEBroker.serve()."""

    def __init__(self, block=False):
        self.wfile = self
        self.out = []
        self.gate = threading.Event()
        if not block:
            self.gate.set()

    def send_response(self, code):
        pass

    def send_header(self, *_):
        pass

    def end_headers(self):
        pass

    def write(self, b):
        self.gate.wait()
        self.out.append(b)

    def flush(self):
        pass


class Broker(unittest.TestCase):
    def serve(self, broker, page):
        t = threading.Thread(target=broker.serve, args=(page,), daemon=True)
        t.start()
        for _ in range(100):
            if broker.client_count:
                break
            time.sleep(0.01)
        return t

    def test_snapshot_first_then_events(self):
        b = sse.SSEBroker("gnc", snapshot=lambda: {"phase": "IDLE"}, keepalive_s=0.05)
        page = PageStub()
        self.serve(b, page)
        b.publish("evs", {"msg": "hi"})
        time.sleep(0.1)
        self.assertEqual(page.out[0], b'event: gnc\ndata: {"phase":"IDLE"}\n\n')
        self.assertIn(b'event: evs\ndata: {"msg":"hi"}\n\n', page.out)

    def test_drop_disconnects_a_stuck_page(self):
        b = sse.SSEBroker("gnc", queue_size=2, on_full="drop")
        page = PageStub(block=True)        # never finishes a write
        t = self.serve(b, page)
        for i in range(4):
            b.publish("gnc", {"i": i})
        self.assertEqual(b.client_count, 0)
        page.gate.set()
        t.join(1.0)
        self.assertFalse(t.is_alive(), "serve() should return once dropped")

    def test_skip_keeps_a_slow_page(self):
        b = sse.SSEBroker("truth", queue_size=2, on_full="skip")
        page = PageStub(block=True)
        t = self.serve(b, page)
        for i in range(10):
            b.publish("truth", {"i": i})
        self.assertEqual(b.client_count, 1)
        page.gate.set()
        time.sleep(0.1)
        self.assertTrue(t.is_alive())
        self.assertLess(len(page.out), 10)    # frames were skipped, not queued


if __name__ == "__main__":
    unittest.main()
