#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Ground command sender: builds a command from the mission database
(ground/mission_db.py) and sends it to the CI_LAB uplink port of the running
cFS instance.

Usage:
    python3 ground/gnc_cmd.py noop
    python3 ground/gnc_cmd.py reset
    python3 ground/gnc_cmd.py hold
    python3 ground/gnc_cmd.py go
    python3 ground/gnc_cmd.py abort
    python3 ground/gnc_cmd.py undock-arm  # docked: allow undock for 30 s
    python3 ground/gnc_cmd.py undock      # open the hooks and leave
    python3 ground/gnc_cmd.py rearm       # SC RTS 4: re-arm the LC FDIR actionpoints
    python3 ground/gnc_cmd.py trace-on    # show the per-cycle "GNC #" line in the cFS console
    python3 ground/gnc_cmd.py trace-off
    python3 ground/gnc_cmd.py nav-reset   # NAV: drop the filter, re-initialise on the next LIDAR fix
    python3 ground/gnc_cmd.py thruster-out 8   # RCS: stop using T08 (thruster-in 8: use it again)
    python3 ground/gnc_cmd.py isolate 8        # RCS: close T08's isolation valve (deisolate 8: open it)
    python3 ground/gnc_cmd.py tlm-enable [--dest HOST]   # TO_LAB: downlink to HOST
    python3 ground/gnc_cmd.py --list      # every command in the dictionary

Any mnemonic (GNC_GO, ...) or alias from the dictionary is accepted, in any
case. CI_LAB listens on 127.0.0.1:1234 by default (cpu1, no port offset).

CCSDS packet layout (big-endian primary header):
  [0-1]  StreamId  = command MID (type=cmd, secondary-hdr=present)
  [2-3]  Sequence  = 0xC000  (standalone packet, count=0)
  [4-5]  PDLength  = total length - 7
  [6]    FcnCode   = command function code (bits 6-0)
  [7]    Checksum  = XOR checksum (all bytes XOR to 0xFF); CI_LAB doesn't check
                     it, but commands relayed by SC (RTSs) must carry a valid one
  [8-]   payload (little-endian, as the flight software reads it)
"""

import argparse
import socket
import sys

import mission_db as db

CI_LAB_HOST = "127.0.0.1"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Send one command from the RPOD command dictionary to CI_LAB.")
    ap.add_argument("command", nargs="?", help="mnemonic or alias, e.g. go, GNC_GO, rearm")
    ap.add_argument("arg", nargs="?", help="thruster-out, thruster-in, isolate, deisolate: the thruster number")
    ap.add_argument("--host", default=CI_LAB_HOST, help=f"CI_LAB address (default {CI_LAB_HOST})")
    ap.add_argument("--port", type=int, default=db.CI_LAB_PORT, help=f"CI_LAB UDP port (default {db.CI_LAB_PORT})")
    ap.add_argument("--dest", help="tlm-enable: where TO_LAB sends telemetry (default "
                                   f"{db.TLM_DEST_HOST} if it resolves, else {db.TLM_DEST_FALLBACK})")
    ap.add_argument("--list", action="store_true", help="list the command dictionary and exit")
    a = ap.parse_args(argv)

    if a.list or not a.command:
        for c in db.COMMANDS:
            print(f"{c.mnemonic:<24} {', '.join(c.aliases):<24} {c.hazard:<8} {c.description}")
        return 0 if a.list else 1

    c = db.command(a.command)
    if c is None:
        names = ", ".join(n for c in db.COMMANDS for n in c.aliases[:1])
        print(f"Unknown command '{a.command}'. Valid: {names} (or --list)")
        return 1

    if bool(c.arg) != (a.arg is not None):
        print(f"{a.command}: " + (f"needs a {c.arg}" if c.arg else "takes no argument"))
        return 1
    arg = a.arg
    if c.payload_fn is db.to_enable_payload:
        try:
            arg, _ = db.resolve_tlm_dest(a.dest)
        except ValueError as e:
            print(f"tlm-enable: {e}")
            return 1
    try:
        pkt = c.build(arg)
    except ValueError as e:
        print(f"{a.command}: {e}")
        return 1
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(pkt, (a.host, a.port))

    extra = f" {arg}" if arg else ""
    print(f"Sent {c.mnemonic}{extra} (MID=0x{c.mid:04X} FC={c.cc}) -> {a.host}:{a.port} ({len(pkt)} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
