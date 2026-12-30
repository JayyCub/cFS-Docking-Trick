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

With --undock (the default if RPOD_SCENARIO starts docked) it sends UNDOCK_ARM and
UNDOCK once GNC reports DOCKED instead.

Exits 0 when GNC reports DOCKED (--undock: the undocking complete, on a safe
drift), 2 on an ABORT, 1 on timeout.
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
import scenarios  # noqa: E402

CI_ADDR = os.environ.get("RPOD_CI_ADDR", f"127.0.0.1:{db.CI_LAB_PORT}")   # as console_server.py

READY = re.compile(r"relative nav VALID|INHIBITED — send GO|awaiting GO")
AT_HOLD_POINT = re.compile(r"awaiting GO")
STARTED = re.compile(r"GO — guidance ENABLED")
DOCKED = re.compile(r"→ DOCKED|-> DOCKED|DOCKED \(")
ABORT = re.compile(r"\*\*\* ABORT \*\*\*")
ATTITUDE = re.compile(r"NAV: attitude VALID")
UNDOCKED = re.compile(r"undocking complete .*passively safe")


def asks_for_go(line, started, strict):
    """Whether this log line is guidance waiting for the operator."""
    return bool((AT_HOLD_POINT if strict and started else READY).search(line))


def ci_addr(text):
    host, sep, port = text.rpartition(":")
    return (host, int(port)) if sep else (text, db.CI_LAB_PORT)


def send(addr, *mnemonics):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for m in mnemonics:
            s.sendto(db.command(m).build(), addr)


def starts_docked(name):
    return bool(scenarios.load().get(name or "", {}).get("docked"))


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
    ap.add_argument("--undock", action="store_true", default=starts_docked(os.environ.get("RPOD_SCENARIO")),
                    help="undock once docked, rather than fly an approach")
    a = ap.parse_args()

    t0 = time.time()
    while not os.path.exists(a.log):
        if time.time() - t0 > a.timeout:
            return 1
        time.sleep(0.5)

    gos = 0
    pending = started = docked = attitude = False
    with open(a.log, "r", errors="replace") as f:
        while time.time() - t0 < a.timeout:
            line = f.readline()
            if not line:
                if a.undock and docked and attitude:
                    # Together: at full speed the arming runs out in a second or two
                    send(a.ci_addr, "GNC_UNDOCK_ARM", "GNC_UNDOCK")
                    docked = False
                    print("auto_go: UNDOCK (%.0f s)" % (time.time() - t0), flush=True)
                if pending and not a.undock and gos < a.max_go:
                    time.sleep(a.delay)
                    send(a.ci_addr, "GNC_GO")
                    gos += 1
                    pending = False
                    print("auto_go: GO #%d (%.0f s)" % (gos, time.time() - t0), flush=True)
                time.sleep(0.2)
                continue
            attitude = attitude or bool(ATTITUDE.search(line))
            if a.undock and DOCKED.search(line):
                docked = True
                continue
            if a.undock and UNDOCKED.search(line):
                print("auto_go: undocked: " + line.strip(), flush=True)
                return 0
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
