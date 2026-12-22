#!/usr/bin/env python3
"""
GNC ground command sender — builds a minimal CCSDS command packet and
sends it to the CI_LAB uplink port on the running cFS instance.

Usage:
    python3 ground/gnc_cmd.py noop
    python3 ground/gnc_cmd.py reset
    python3 ground/gnc_cmd.py hold
    python3 ground/gnc_cmd.py go
    python3 ground/gnc_cmd.py abort
    python3 ground/gnc_cmd.py rearm       # SC RTS 4: re-arm the LC FDIR actionpoints
    python3 ground/gnc_cmd.py trace-on    # show the per-cycle "GNC #" line in the cFS console
    python3 ground/gnc_cmd.py trace-off
    python3 ground/gnc_cmd.py nav-reset   # NAV: drop the filter, re-initialise on the next LIDAR fix

CI_LAB listens on 127.0.0.1:1234 by default (cpu1, no port offset).

CCSDS packet layout (big-endian primary header):
  [0-1]  StreamId  = command MID (type=cmd, secondary-hdr=present)
  [2-3]  Sequence  = 0xC000  (standalone packet, count=0)
  [4-5]  PDLength  = total length - 7
  [6]    FcnCode   = command function code (bits 6-0)
  [7]    Checksum  = XOR checksum (all bytes XOR to 0xFF); CI_LAB doesn't check
                     it, but commands relayed by SC (RTSs) must carry a valid one
  [8-]   payload (little-endian, as the flight software reads it)
"""

import socket
import sys

import mission_db as db

# name: (MID, function code, payload, what it does) — GNC codes match gnc_app_msg.h
COMMANDS = {
    "noop":      (db.GNC_APP_CMD_MID, db.GNC_APP_NOOP_CC, b"", "GNC NOOP"),
    "reset":     (db.GNC_APP_CMD_MID, db.GNC_APP_RESET_COUNTERS_CC, b"", "GNC RESET_COUNTERS"),
    "hold":      (db.GNC_APP_CMD_MID, db.GNC_APP_HOLD_CC, b"", "GNC HOLD"),
    "go":        (db.GNC_APP_CMD_MID, db.GNC_APP_GO_CC, b"", "GNC GO"),
    "abort":     (db.GNC_APP_CMD_MID, db.GNC_APP_ABORT_CC, b"", "GNC ABORT"),
    "rearm":     (db.SC_CMD_MID, db.SC_START_RTS_CC, db.sc_rts_payload(db.RTS_FDIR_REARM),
                  "SC START_RTS 4 (re-arm LC FDIR actionpoints)"),
    "trace-on":  (db.CFE_EVS_CMD_MID, db.CFE_EVS_ENABLE_APP_EVENT_TYPE_CC,
                  db.evs_app_type_payload("GNC_APP", db.CFE_EVS_DEBUG_BIT),
                  "EVS enable GNC_APP DEBUG events (per-cycle GNC # line)"),
    "trace-off": (db.CFE_EVS_CMD_MID, db.CFE_EVS_DISABLE_APP_EVENT_TYPE_CC,
                  db.evs_app_type_payload("GNC_APP", db.CFE_EVS_DEBUG_BIT), "EVS disable GNC_APP DEBUG events"),
    "nav-reset": (db.NAV_CMD_MID, db.NAV_RESET_FILTER_CC, b"", "NAV RESET_FILTER (re-initialise from the next LIDAR fix)"),
}

CI_LAB_HOST = "127.0.0.1"
CI_LAB_PORT = 1234


def send_cmd(name: str) -> None:
    entry = COMMANDS.get(name.lower())
    if entry is None:
        print(f"Unknown command '{name}'. Valid: {', '.join(COMMANDS)}")
        sys.exit(1)

    mid, fc, payload, what = entry
    pkt = db.build_cmd(mid, fc, payload)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(pkt, (CI_LAB_HOST, CI_LAB_PORT))

    print(f"Sent {what} (MID=0x{mid:04X} FC={fc}) -> {CI_LAB_HOST}:{CI_LAB_PORT} ({len(pkt)} bytes)")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(f"Usage: {sys.argv[0]} <{'|'.join(COMMANDS)}>")
        sys.exit(1)
    send_cmd(sys.argv[1])
