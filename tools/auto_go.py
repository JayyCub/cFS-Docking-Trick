#!/usr/bin/env python3
"""
Stand-in operator for unattended runs: watches the cFS console log and sends
GNC GO when guidance is waiting for it (at boot once NAV is valid, and at each
hold point), the way a flight controller would after a quick look.

    tools/auto_go.py run_logs/run_..._cfs.log [--timeout 3600] [--max-go 10]

Exits 0 when GNC reports DOCKED, 2 on an ABORT, 1 on timeout.
"""

import argparse
import os
import re
import socket
import struct
import sys
import time

CI_ADDR = ("127.0.0.1", 1234)
GNC_APP_CMD_MID = 0x1893
GNC_GO_CC = 3

READY = re.compile(r"relative nav VALID|INHIBITED — send GO|awaiting GO")
DOCKED = re.compile(r"→ DOCKED|-> DOCKED|DOCKED \(")
ABORT = re.compile(r"\*\*\* ABORT \*\*\*")


def send_go():
    pkt = bytearray(struct.pack(">HHHBB", GNC_APP_CMD_MID, 0xC000, 1, GNC_GO_CC, 0))
    cks = 0xFF
    for b in pkt:
        cks ^= b
    pkt[7] = cks
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(bytes(pkt), CI_ADDR)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--timeout", type=float, default=3600.0)
    ap.add_argument("--max-go", type=int, default=10)
    ap.add_argument("--delay", type=float, default=1.0, help="seconds to 'look' before each GO")
    a = ap.parse_args()

    t0 = time.time()
    while not os.path.exists(a.log):
        if time.time() - t0 > a.timeout:
            return 1
        time.sleep(0.5)

    gos = 0
    pending = False
    with open(a.log, "r", errors="replace") as f:
        while time.time() - t0 < a.timeout:
            line = f.readline()
            if not line:
                if pending and gos < a.max_go:
                    time.sleep(a.delay)
                    send_go()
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
            if READY.search(line):
                pending = True
    return 1


if __name__ == "__main__":
    sys.exit(main())
