#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Ground front end for FM, the cFS File Manager: list an onboard directory or
show one file's state, size and CRC.

    tools/fm.py ls            # /cf: tables, startup script, flight-recorder files
    tools/fm.py ls /cf --sort size
    tools/fm.py info /cf/fdr_gnc00000001.dat --crc

The listing comes back in FM's directory-list packets (20 entries each), which
this tool pages through. Each reply arrives over TO_LAB, which it enables for
this machine. Fetch a file with tools/cfdp_get.py.
"""

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402
from cfs_link import CfsLink  # noqa: E402

def list_dir(link, path, timeout):
    """Every entry of an onboard directory: [{name, size, mtime, mode}], or None."""
    entries, total, first = [], None, 0
    while total is None or first < total:
        link.send(db.FM_CMD_MID, db.FM_GET_DIR_LIST_PKT_CC, db.fm_dir_list_payload(path, first))
        data = link.wait_packet(db.FM_DIR_LIST_TLM_MID, timeout,
                                accept=lambda d: db.decode_fm_dir_list(d)["directory"].rstrip("/") == path.rstrip("/")
                                and db.decode_fm_dir_list(d)["first"] == first)
        if data is None:
            return None
        page = db.decode_fm_dir_list(data)
        total = page["total"]
        entries += page["entries"]
        if not page["entries"]:
            break
        first += len(page["entries"])
    return entries


def file_info(link, path, crc, timeout):
    link.send(db.FM_CMD_MID, db.FM_GET_FILE_INFO_CC, db.fm_file_info_payload(path, db.CFE_ES_CRC_16_ARC if crc else db.CFE_ES_CRC_NONE))
    data = link.wait_packet(db.FM_FILE_INFO_TLM_MID, timeout,
                            accept=lambda d: db.decode_fm_file_info(d)["name"] == path)
    return None if data is None else db.decode_fm_file_info(data)


def fmt_time(t):
    """FM reports modification times in seconds since the cFE epoch as the
    filesystem sees them; on the Linux PSP that is the Unix epoch."""
    return time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(t)) if t else "-"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--host", default="127.0.0.1", help="cFS host (CI_LAB)")
    ap.add_argument("--ci-port", type=int, default=db.CI_LAB_PORT)
    ap.add_argument("--tlm-port", type=int, default=db.TO_LAB_TLM_PORT)
    ap.add_argument("--tlm-dest", default=os.environ.get("RPOD_TLM_DEST"),
                    help="address TO_LAB is told to send telemetry to (RPOD_TLM_DEST; default: as the "
                         "ground console picks it; ignored while the console runs)")
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("-v", "--verbose", action="store_true", help="print every event")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("ls", help="list a directory")
    p.add_argument("path", nargs="?", default="/cf")
    p.add_argument("--sort", choices=("name", "size", "time"), default="name")
    p = sub.add_parser("info", help="one file's state, size and time")
    p.add_argument("path")
    p.add_argument("--crc", action="store_true", help="also have FM compute the file's CRC-16")
    a = ap.parse_args()

    with CfsLink(a.host, a.ci_port, a.tlm_port, a.verbose) as link:
        link.enable_telemetry(a.tlm_dest)
        if a.cmd == "ls":
            entries = list_dir(link, a.path, a.timeout)
            if entries is None:
                fm = [m for app, m in link.events if app == "FM"]
                print(f"{a.path}: no listing ({fm[-1] if fm else 'no reply from FM'})")
                return 1
            key = {"name": lambda e: e["name"], "size": lambda e: -e["size"], "time": lambda e: -e["mtime"]}[a.sort]
            print(f"{a.path}: {len(entries)} entries")
            for e in sorted(entries, key=key):
                print(f"  {db.fm_mode_str(e['mode'])}  {e['size']:>10}  {fmt_time(e['mtime'])}  {e['name']}")
        else:
            info = file_info(link, a.path, a.crc, max(a.timeout, 30.0 if a.crc else 0.0))
            if info is None:
                print(f"{a.path}: no reply from FM")
                return 1
            if info["status"] in ("invalid name", "not found"):
                print(f"{info['name']}: {info['status']}")
                return 1
            print(f"{info['name']}: {info['status']}, {info['size']} bytes, modified {fmt_time(info['mtime'])}, "
                  f"{db.fm_mode_str(info['mode'])}" + (f", CRC-16/ARC 0x{info['crc']:04x}" if info["crc"] is not None else ""))
            if a.crc and info["crc"] is None:
                fm = [m for app, m in link.events if app == "FM" and "CRC" in m]
                print(f"  no CRC: {fm[-1] if fm else 'FM computed none'}")
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
