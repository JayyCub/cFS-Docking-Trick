#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Stand-in operator for unattended runs: watches the cFS console log and sends
GNC GO when guidance is waiting for it (at boot once NAV is valid, and at each
hold point), the way a flight controller would after a quick look.

    tools/auto_go.py run_logs/run_..._cfs.log [--timeout 3600] [--max-go 10] [--ci-addr HOST[:PORT]]

NAV losing and regaining its solution also asks for a GO. With --strict (or
RPOD_STRICT_GO=1) that counts only until guidance first starts: after that GO
is sent at hold points alone, never out of an automatic HOLD or after an abort.

Exits 0 when GNC reports DOCKED, 2 on an ABORT, 1 on timeout.
"""

import argparse
import os
import re
import socket
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402

CI_ADDR = os.environ.get("RPOD_CI_ADDR", f"127.0.0.1:{db.CI_LAB_PORT}")   # as console_server.py

READY = re.compile(r"relative nav VALID|INHIBITED — send GO|awaiting GO")
AT_HOLD_POINT = re.compile(r"awaiting GO")
STARTED = re.compile(r"GO — guidance ENABLED")
DOCKED = re.compile(r"→ DOCKED|-> DOCKED|DOCKED \(")
ABORT = re.compile(r"\*\*\* ABORT \*\*\*")


def asks_for_go(line, started, strict):
    """Whether this log line is guidance waiting for the operator."""
    return bool((AT_HOLD_POINT if strict and started else READY).search(line))


def ci_addr(text):
    host, sep, port = text.rpartition(":")
    return (host, int(port)) if sep else (text, db.CI_LAB_PORT)


def send_go(addr):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(db.command("GNC_GO").build(), addr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--timeout", type=float, default=3600.0)
    ap.add_argument("--max-go", type=int, default=10)
    ap.add_argument("--delay", type=float, default=1.0, help="seconds to 'look' before each GO")
    ap.add_argument("--ci-addr", type=ci_addr, default=ci_addr(CI_ADDR),
                    help=f"CI_LAB uplink host[:port] (RPOD_CI_ADDR; default {CI_ADDR})")
    ap.add_argument("--strict", action="store_true", default=os.environ.get("RPOD_STRICT_GO") == "1",
                    help="once guidance has started, GO at hold points only")
    a = ap.parse_args()

    t0 = time.time()
    while not os.path.exists(a.log):
        if time.time() - t0 > a.timeout:
            return 1
        time.sleep(0.5)

    gos = 0
    pending = started = False
    with open(a.log, "r", errors="replace") as f:
        while time.time() - t0 < a.timeout:
            line = f.readline()
            if not line:
                if pending and gos < a.max_go:
                    time.sleep(a.delay)
                    send_go(a.ci_addr)
                    gos += 1
                    pending = False
                    print("auto_go: GO #%d (%.0f s)" % (gos, time.time() - t0), flush=True)
                time.sleep(0.2)
                continue
            if DOCKED.search(line):
                print("auto_go: DOCKED: " + line.strip(), flush=True)
                return 0
            if ABORT.search(line):
                print("auto_go: ABORT: " + line.strip(), flush=True)
                return 2
            if STARTED.search(line):
                started = True
                pending = pending and not a.strict      # a request that this GO answered
            if asks_for_go(line, started, a.strict):
                pending = True
    return 1


if __name__ == "__main__":
    sys.exit(main())
