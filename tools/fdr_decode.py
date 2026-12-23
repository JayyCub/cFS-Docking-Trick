#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Decode DS flight-data-recorder files into CSV and text.

DS writes each recorder file as: cFE file header (64 B, big-endian) + DS file
header + the recorded CCSDS packets back to back. This splits the packets by
their CCSDS length field and writes one output per packet type:

  <file>.gnc_state.csv     GNC STATE, one row per lock-step cycle
  <file>.nav_solution.csv  NAV solution (estimate, sigmas, status), one row per cycle
  <file>.nav_hk.csv        NAV HK (1 Hz): LIDAR accept/reject counts, filter inits
  <file>.thruster_cmd.csv  RCS valve on-times + achieved impulse per cycle
  <file>.gnc_hk.csv        GNC HK (1 Hz)
  <file>.events.txt        EVS events (from the fdr_evs file)

Other MIDs are counted and skipped. DS writes the recorder files onboard as
/cf/fdr_gnc<seq>.dat and fdr_evs<seq>.dat (fsw/rpod_defs/cpu1/tables/ds_file_tbl.c);
tools/cfdp_get.py --close-ds --fdr downlinks them to run_logs/downlink/. Layouts
mirror gnc_app_msg.h, nav_msg.h, sim_io_msg.h and the cFE EVS long event packet.

    python3 tools/fdr_decode.py run_logs/downlink/fdr_gnc00000001.dat [more files...]
"""
import argparse
import csv
import struct
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402

CFE_FS_HDR_LEN = 64
TLM_HDR_LEN = db.TLM_HDR_LEN

GNC_HK_MID = db.GNC_APP_HK_TLM_MID
GNC_STATE_MID = db.GNC_APP_STATE_TLM_MID
THRUSTER_CMD_MID = db.SIM_IO_THRUSTER_CMD_MID
NAV_HK_MID = db.NAV_HK_TLM_MID
NAV_SOLUTION_MID = db.NAV_SOLUTION_MID
EVS_LONG_MID = db.CFE_EVS_LONG_EVENT_MID

PHASES = db.PHASES

GNC_STATE = db.GNC_STATE.struct
GNC_STATE_FIELDS = list(db.GNC_STATE.fields)
GNC_HK = db.GNC_HK.struct
GNC_HK_FIELDS = list(db.GNC_HK.fields)
NAV_SOLUTION = db.NAV_SOLUTION.struct
NAV_SOLUTION_FIELDS = list(db.NAV_SOLUTION.fields)
NAV_HK = db.NAV_HK.struct
NAV_HK_FIELDS = list(db.NAV_HK.fields)
THRUSTER_CMD = db.THRUSTER_CMD.struct
THRUSTER_CMD_FIELDS = list(db.THRUSTER_CMD.fields)
EVS = db.EVS_LONG.struct
EVS_TYPES = db.EVS_TYPES


def packets(buf, start):
    """Yield (mid, packet bytes) walking CCSDS lengths from start; stop at the first bad length."""
    off = start
    while off + 6 <= len(buf):
        mid, _, length = struct.unpack_from(">HHH", buf, off)
        size = length + 7
        if size < TLM_HDR_LEN or off + size > len(buf):
            return
        yield mid, buf[off:off + size]
        off += size


def find_first_packet(buf):
    """The DS header size depends on the platform's max path length, so find the
    offset after the cFE header from which the packet stream parses cleanly to EOF."""
    known = {GNC_HK_MID, GNC_STATE_MID, THRUSTER_CMD_MID, NAV_SOLUTION_MID, NAV_HK_MID, EVS_LONG_MID}
    for start in range(CFE_FS_HDR_LEN, min(len(buf), CFE_FS_HDR_LEN + 512)):
        mid = struct.unpack_from(">H", buf, start)[0] if start + 2 <= len(buf) else None
        if mid not in known and (mid is None or mid & 0xF800 != 0x0800):
            continue
        end = start
        for _, pkt in packets(buf, start):
            end += len(pkt)
        if end == len(buf):
            return start
    return None


def decode(path: Path):
    buf = path.read_bytes()
    if len(buf) < CFE_FS_HDR_LEN or buf[:4] != b"cFE1":
        print(f"{path}: not a cFE file (no cFE1 header)")
        return
    start = find_first_packet(buf)
    if start is None:
        print(f"{path}: could not find a clean packet stream after the headers")
        return

    counts = Counter()
    writers = {}

    def writer(suffix, fields):
        if suffix not in writers:
            f = open(path.with_suffix(path.suffix + suffix), "w", newline="", encoding="utf-8")
            w = csv.writer(f)
            w.writerow(["pkt_time"] + fields)
            writers[suffix] = (f, w)
        return writers[suffix][1]

    events = []
    for mid, pkt in packets(buf, start):
        counts[mid] += 1
        secs, subsecs = struct.unpack_from(">IH", pkt, 6)
        t = f"{secs + subsecs / 65536.0:.4f}"
        body = pkt[TLM_HDR_LEN:]
        if mid == GNC_STATE_MID and len(body) >= GNC_STATE.size:
            row = list(GNC_STATE.unpack_from(body))
            row[2] = PHASES.get(row[2], row[2])
            writer(".gnc_state.csv", GNC_STATE_FIELDS).writerow([t] + row)
        elif mid == THRUSTER_CMD_MID and len(body) >= THRUSTER_CMD.size:
            writer(".thruster_cmd.csv", THRUSTER_CMD_FIELDS).writerow([t] + list(THRUSTER_CMD.unpack_from(body)))
        elif mid == NAV_SOLUTION_MID and len(body) >= NAV_SOLUTION.size:
            writer(".nav_solution.csv", NAV_SOLUTION_FIELDS).writerow([t] + list(NAV_SOLUTION.unpack_from(body)))
        elif mid == NAV_HK_MID and len(body) >= NAV_HK.size:
            writer(".nav_hk.csv", NAV_HK_FIELDS).writerow([t] + list(NAV_HK.unpack_from(body)))
        elif mid == GNC_HK_MID and len(body) >= GNC_HK.size:
            row = list(GNC_HK.unpack_from(body))
            row[4] = PHASES.get(row[4], row[4])
            writer(".gnc_hk.csv", GNC_HK_FIELDS).writerow([t] + row)
        elif mid == EVS_LONG_MID and len(body) >= EVS.size:
            app, eid, etype, _, _, msg = EVS.unpack_from(body)
            app, msg = (b.split(b"\0")[0].decode(errors="replace") for b in (app, msg))
            events.append(f"{t}  {EVS_TYPES.get(etype, etype):<5} {app} {eid}: {msg}")

    for f, _ in writers.values():
        f.close()
    if events:
        path.with_suffix(path.suffix + ".events.txt").write_text("\n".join(events) + "\n", encoding="utf-8")

    summary = ", ".join(f"0x{m:04X}={n}" for m, n in sorted(counts.items()))
    outs = [path.name + s for s in writers] + ([path.name + ".events.txt"] if events else [])
    print(f"{path}: {sum(counts.values())} packets ({summary}) -> {', '.join(outs) or 'nothing decoded'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("files", nargs="+", type=Path, help="DS recorder files (fdr_gnc*.dat, fdr_evs*.dat)")
    a = ap.parse_args()
    missing = [f for f in a.files if not f.is_file()]
    if missing:
        ap.error("no such file: " + ", ".join(map(str, missing)))
    for f in a.files:
        decode(f)
    return 0


if __name__ == "__main__":
    sys.exit(main())
