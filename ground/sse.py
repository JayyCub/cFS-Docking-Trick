# SPDX-License-Identifier: Apache-2.0
"""
Server-sent events fan-out, shared by the console's /events and the 3D
view's /viewer/stream.

Each connected page gets its own bounded queue, so one slow page never
holds up the receive threads or the other pages. What happens when a
page's queue is full depends on the stream:

    "drop"  the page is disconnected. Its EventSource reconnects by itself
            and starts again from a fresh snapshot, so it never shows a
            picture with events silently missing (the console).
    "skip"  the new message is discarded for that page only. For streams
            where the next frame supersedes this one (the truth stream).

Usage, from a BaseHTTPRequestHandler:
    broker = SSEBroker("gnc", snapshot=lambda: dict(state))
    broker.publish("gnc", {"phase": "APPROACH"})       # any thread
    broker.serve(handler)                              # blocks until the page goes
"""

import json
import queue
import threading

DISCONNECTS = (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError)


def format_event(event: str, payload) -> bytes:
    return f"event: {event}\ndata: {json.dumps(payload, separators=(',', ':'))}\n\n".encode()


class _Client:
    __slots__ = ("q", "closed")

    def __init__(self, size):
        self.q = queue.Queue(maxsize=size)
        self.closed = False


class SSEBroker:
    def __init__(self, event: str, snapshot=None, queue_size=50, on_full="drop", keepalive_s=15.0):
        """event: the event name of the snapshot sent on connect.
        snapshot: callable returning the payload a page gets first, or None."""
        assert on_full in ("drop", "skip")
        self.event = event
        self.snapshot = snapshot
        self.queue_size = queue_size
        self.on_full = on_full
        self.keepalive_s = keepalive_s
        self._clients = []
        self._lock = threading.Lock()

    @property
    def client_count(self) -> int:
        with self._lock:
            return len(self._clients)

    def publish(self, event: str, payload):
        self.publish_raw(format_event(event, payload))

    def publish_raw(self, msg: bytes):
        with self._lock:
            clients = list(self._clients)
        for c in clients:
            try:
                c.q.put_nowait(msg)
            except queue.Full:
                if self.on_full == "drop":
                    self._close(c)

    def _close(self, c):
        """Wake the page's serve() so it hangs up now, not at the next keepalive."""
        c.closed = True
        with self._lock:
            if c in self._clients:
                self._clients.remove(c)
        try:
            while True:
                c.q.get_nowait()
        except queue.Empty:
            pass
        try:
            c.q.put_nowait(None)
        except queue.Full:
            pass

    def serve(self, h):
        """Stream to one page until it disconnects (or is dropped)."""
        c = _Client(self.queue_size)
        with self._lock:
            self._clients.append(c)
        try:
            h.send_response(200)
            h.send_header("Content-Type", "text/event-stream")
            h.send_header("Cache-Control", "no-cache")
            h.end_headers()
            if self.snapshot is not None:
                h.wfile.write(format_event(self.event, self.snapshot()))
                h.wfile.flush()
            while not c.closed:
                try:
                    msg = c.q.get(timeout=self.keepalive_s)
                except queue.Empty:
                    msg = b": keepalive\n\n"
                if msg is None:
                    break
                h.wfile.write(msg)
                h.wfile.flush()
        except DISCONNECTS:
            pass
        finally:
            with self._lock:
                if c in self._clients:
                    self._clients.remove(c)
        h.close_connection = True
