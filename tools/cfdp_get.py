#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Downlink onboard files with CFDP: ask the cFS CF app to send them (class 1,
keeping the onboard copy), receive the PDUs over TO_LAB, reassemble and verify
each file against the sender's size and checksum.

    tools/cfdp_get.py /cf/fdr_gnc00000001.dat /cf/fdr_evs00000001.dat
    tools/cfdp_get.py --close-ds --fdr          # every flight-recorder file
    tools/cfdp_get.py --out run_logs/downlink/pass3 /cf/fdr_gnc00000002.dat

Files land in --out (default run_logs/downlink/). --close-ds first has DS close
its open recorder files so they are complete; DS opens new ones as data
arrives. --fdr lists /cf with FM and fetches every fdr_* file DS has closed,
skipping the ones it is still recording (FM reports them open).

Class 1 is unacknowledged, as a real downlink pass without an uplink would
be: a dropped PDU shows up as a gap and the file is reported incomplete
(fetch it again).
"""

import argparse
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ground"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cfdp  # noqa: E402
import mission_db as db  # noqa: E402
from cfs_link import CfsLink  # noqa: E402
import fm  # noqa: E402


def fetch(link, rx, remote, out_dir, timeout):
    """Ask CF to send one file and receive it. Returns (ok, message)."""
    dst = Path(remote).name
    since = len(link.events)
    link.send(db.CF_CMD_MID, db.CF_TX_FILE_CC, db.cf_tx_payload(remote, dst))
    t = None
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        mid, data = link.read_one()
        if mid == db.CF_CH0_TX_MID:
            try:
                got = rx.feed(data[db.TLM_HDR_LEN:])
            except ValueError as e:
                print(f"    dropped a bad PDU: {e}")
                continue
            if got is not None and (t is None and got.src_name == remote or got is t):
                t = got
            if t is not None and t.eof is not None:
                break
        refused = [m for a, m in link.events[since:] if a == "CF" and "failed" in m]
        if refused:
            return False, refused[-1]
    if t is None:
        cf = [m for a, m in link.events[since:] if a == "CF"]
        return False, cf[-1] if cf else "no PDUs from CF (is TO_LAB subscribed to CF's channel 0 output?)"
    ok, why = t.verdict()
    if ok is None:
        return False, f"timed out after {t.received()} bytes: {why}"
    if ok:
        path = out_dir / (t.dst_name or dst)
        path.write_bytes(t.assemble())
        return True, f"{path} ({t.eof['size']} bytes, {why})"
    return False, why


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("files", nargs="*", help="onboard paths, e.g. /cf/fdr_gnc00000001.dat")
    ap.add_argument("--fdr", action="store_true", help="fetch every fdr_* file in /cf")
    ap.add_argument("--close-ds", action="store_true", help="have DS close its recorder files first")
    ap.add_argument("--out", type=Path, default=ROOT / "run_logs" / "downlink")
    ap.add_argument("--host", default="127.0.0.1", help="cFS host (CI_LAB)")
    ap.add_argument("--ci-port", type=int, default=db.CI_LAB_PORT)
    ap.add_argument("--tlm-port", type=int, default=db.TO_LAB_TLM_PORT)
    ap.add_argument("--tlm-dest", default=os.environ.get("RPOD_TLM_DEST"),
                    help="address TO_LAB is told to send telemetry to (RPOD_TLM_DEST; default: as the "
                         "ground console picks it; ignored while the console runs)")
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds per file")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every event")
    a = ap.parse_args()
    if not a.files and not a.fdr:
        ap.error("name the files to fetch, or --fdr")

    a.out.mkdir(parents=True, exist_ok=True)
    rx = cfdp.Receiver(db.CF_GROUND_EID)
    fails = 0
    with CfsLink(a.host, a.ci_port, a.tlm_port, a.verbose) as link:
        link.enable_telemetry(a.tlm_dest)
        if a.close_ds:
            link.send(db.DS_CMD_MID, db.DS_CLOSE_ALL_CC)
            print("DS:", link.wait_event("DS", "", 5.0) or "no reply")
        files = list(a.files)
        if a.fdr:
            entries = fm.list_dir(link, "/cf", 5.0)
            if entries is None:
                print("could not list /cf with FM")
                return 1
            for e in sorted(entries, key=lambda e: e["name"]):
                if not e["name"].startswith("fdr_"):
                    continue
                remote = f"/cf/{e['name']}"
                info = fm.file_info(link, remote, False, 5.0)
                if info is not None and info["status"] == "open":
                    print(f"  skip  {remote}: still being recorded")
                else:
                    files.append(remote)
        for remote in files:
            ok, msg = fetch(link, rx, remote, a.out, a.timeout)
            print(("  ok    " if ok else "  FAIL  ") + f"{remote}: {msg}")
            fails += 0 if ok else 1
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
