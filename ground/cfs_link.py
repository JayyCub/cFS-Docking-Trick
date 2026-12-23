# SPDX-License-Identifier: Apache-2.0
"""A minimal command-and-telemetry link to a running cFS, for ground tools.

Commands go to CI_LAB over UDP; telemetry comes back from TO_LAB over UDP.
TO_LAB downlinks to a single port. If the ground console already holds it, the
link listens on the console's relay (mission_db.TLM_TAP_PORT) instead and
leaves TO_LAB's destination to the console. The link keeps the event log as it reads, so a tool can send a command and wait for
the event that confirms it. Every layout comes from mission_db.

    link = CfsLink(host="127.0.0.1")
    link.enable_telemetry("127.0.0.1")
    link.send(db.MM_CMD_MID, db.MM_LOOKUP_SYM_CC, db.mm_symbol_payload("GNC_APP_Data"))
    msg = link.wait_event("MM", "Symbol Lookup", 5.0)

Standard library only.
"""

import errno
import socket
import time

import mission_db as db


class CfsLink:
    def __init__(self, host="127.0.0.1", ci_port=db.CI_LAB_PORT, tlm_port=db.TO_LAB_TLM_PORT,
                 verbose=False, tap_port=db.TLM_TAP_PORT):
        self.host, self.ci_port, self.verbose = host, ci_port, verbose
        self.via_console = False
        self.rx = self._bind(("0.0.0.0", tlm_port))
        if self.rx is None and tap_port:
            self.rx = self._bind(("127.0.0.1", tap_port))
            self.via_console = self.rx is not None
        if self.rx is None:
            raise SystemExit(f"cannot receive telemetry: UDP {tlm_port} is taken and so is the ground "
                             f"console's relay on {tap_port}. Is another tool running?")
        if self.via_console and verbose:
            print(f"    telemetry via the ground console's relay on UDP {tap_port}")
        self.rx.settimeout(0.2)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.events = []         # (app, message) in arrival order
        self.latest = {}         # mid -> latest packet bytes

    @staticmethod
    def _bind(addr):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        try:
            s.bind(addr)
            return s
        except OSError as e:
            s.close()
            if e.errno == errno.EADDRINUSE:
                return None
            raise

    def close(self):
        self.rx.close()
        self.tx.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def send(self, mid, cc, payload=b""):
        self.tx.sendto(db.build_cmd(mid, cc, payload), (self.host, self.ci_port))

    def enable_telemetry(self, dest=None, settle_s=0.5):
        """Point TO_LAB's downlink at this machine: dest if given (a name or
        address), else where the console would point it (db.resolve_tlm_dest:
        the Docker host as seen from the cFS container). Nothing to do when
        the console's relay is feeding this link: the console already did it."""
        if self.via_console:
            return
        ip, _how = db.resolve_tlm_dest(dest)
        self.send(db.TO_LAB_CMD_MID, db.TO_LAB_OUTPUT_ENABLE_CC, db.to_enable_payload(ip))
        time.sleep(settle_s)

    def read_one(self):
        """One telemetry packet as (mid, data), or (None, None) after 0.2 s."""
        return self._read_one()

    def _read_one(self):
        try:
            data, _ = self.rx.recvfrom(65536)
        except socket.timeout:
            return None, None
        mid = db.packet_mid(data)
        self.latest[mid] = data
        if mid == db.CFE_EVS_LONG_EVENT_MID and len(data) >= db.EVS_LONG.size:
            e = db.EVS_LONG.decode(data)
            app = e["app_name"].split(b"\x00")[0].decode(errors="replace")
            msg = e["message"].split(b"\x00")[0].decode(errors="replace")
            self.events.append((app, msg))
            if self.verbose:
                print(f"    EVS {app}: {msg}")
        return mid, data

    def pump(self, until, timeout):
        """Read telemetry until until(mid, data) returns something other than
        None, and return that; None on timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            mid, data = self._read_one()
            if mid is None:
                continue
            r = until(mid, data)
            if r is not None:
                return r
        return None

    def wait_event(self, app, text, timeout, since=None):
        """The first event from app containing text, received after index
        `since` of the event log (default: from now), or None on timeout."""
        start = len(self.events) if since is None else since

        def seen(_mid, _data):
            for a, m in self.events[start:]:
                if a == app and text in m:
                    return m
            return None
        return seen(None, None) or self.pump(seen, timeout)

    def wait_packet(self, mid, timeout, accept=lambda data: True):
        """The next packet with this MID that accept() takes, or None."""
        return self.pump(lambda m, d: d if m == mid and accept(d) else None, timeout)
