#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Table integrity end-to-end check: corrupt one byte of a live table, watch
the flight software catch it, put the byte back.

The path it exercises is the one a radiation upset or a stray write would take:

  1. cFE TBL telemeters the table's registry entry (its RAM address)
  2. CS has a reference checksum for the table (CS "report baseline")
  3. MM pokes one byte of the active buffer (value XOR 0xFF), bypassing the
     owning app's table validation, as a memory fault would
  4. CS's background pass miscompares: CS error event, TablesCSErrCounter++
  5. LC WP 9 / AP 6 (monitor only) fails: "AP failed while passive: AP = 6"
  6. MM pokes the original byte back

It needs cFS running with CI_LAB on --ci-port and TO_LAB able to reach this
machine on --tlm-port (it sends TO_LAB "enable output" itself). No sim is
needed. Run it on a vehicle that is not flying: the poke changes the table
the owning app is using until step 6. The checksum counter it raises clears
only on a CS reset or a restart.

Usage:
    python3 tools/table_integrity_check.py [--table GNC_APP.ParamTbl] [--offset 0]
"""

import argparse
import os
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402
from cfs_link import CfsLink  # noqa: E402


def table_registry(link, table, tries=5):
    """(size, address) of a loaded table's active buffer, from cFE TBL's
    registry telemetry, or None."""
    def entry(mid, data):
        if mid != db.CFE_TBL_REG_TLM_MID or len(data) < db.TBL_REG_OFF_NAME + db.TBL_NAME_LEN:
            return None
        name = data[db.TBL_REG_OFF_NAME:db.TBL_REG_OFF_NAME + db.TBL_NAME_LEN].split(b"\x00")[0].decode()
        if name != table:
            return None
        return (struct.unpack_from("<I", data, db.TBL_REG_OFF_SIZE)[0],
                struct.unpack_from("<Q", data, db.TBL_REG_OFF_ADDR)[0])
    name = table.encode("ascii")[: db.TBL_NAME_LEN - 1]
    for _ in range(tries):
        link.send(db.CFE_TBL_CMD_MID, db.CFE_TBL_SEND_REGISTRY_CC, name + bytes(db.TBL_NAME_LEN - len(name)))
        reg = link.pump(entry, 3.0)
        if reg:
            return reg
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1", help="cFS host (CI_LAB)")
    ap.add_argument("--ci-port", type=int, default=1234)
    ap.add_argument("--tlm-port", type=int, default=db.TO_LAB_TLM_PORT)
    ap.add_argument("--tlm-dest", default=os.environ.get("RPOD_TLM_DEST"),
                    help="address TO_LAB is told to send telemetry to (RPOD_TLM_DEST; default: as the "
                         "ground console picks it; ignored while the console runs)")
    ap.add_argument("--table", default="GNC_APP.ParamTbl")
    ap.add_argument("--offset", type=int, default=0, help="byte offset into the table to corrupt")
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds to wait for CS to notice")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every event")
    a = ap.parse_args()
    L = CfsLink(a.host, a.ci_port, a.tlm_port, a.verbose)

    def cs_tables_err():
        """TablesCSErrCounter from the latest CS housekeeping packet."""
        data = L.latest.get(db.CS_HK_TLM_MID)
        if data is None or len(data) < db.CS_HK_OFF_TABLES_ERR + 2:
            return None
        return struct.unpack_from("<H", data, db.CS_HK_OFF_TABLES_ERR)[0]

    def pump_cs(seconds):
        L.pump(lambda *_: None, seconds)
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(("  ok    " if ok else "  FAIL  ") + what)
        fails += 0 if ok else 1
        return ok

    L.enable_telemetry(a.tlm_dest)

    # 1. Where the table lives
    reg = table_registry(L, a.table)
    if not check(reg is not None, f"TBL registry entry for {a.table}"):
        return 1
    size, base = reg
    if not check(0 <= a.offset < size, f"{a.table}: {size} bytes at 0x{base:x}"):
        return 1
    addr = base + a.offset

    # 2. CS holds a reference checksum (its first full pass after boot sets it)
    baseline = None
    end = time.monotonic() + a.timeout
    while baseline is None and time.monotonic() < end:
        tname = a.table.encode("ascii")[: db.TBL_NAME_LEN - 1]
        L.send(db.CS_CMD_MID, db.CS_REPORT_BASELINE_TABLE_CC, tname + bytes(db.TBL_NAME_LEN - len(tname)))
        m = L.wait_event("CS", a.table, 3.0)
        if m and "has not been computed" not in m:
            baseline = m
        elif m:
            time.sleep(2.0)
    if not check(baseline is not None, f"CS baseline: {baseline}"):
        return 1
    pump_cs(8.0)                              # one CS housekeeping period
    err_before = cs_tables_err()

    # Verifies: FSW-SVC-005 (table integrity: MM reads and writes flight memory)
    # 3. Read the byte, then flip every bit of it
    L.send(db.MM_CMD_MID, db.MM_PEEK_CC, db.mm_peek_payload(8, offset=addr))
    m = L.wait_event("MM", "Peek Command", 5.0)
    if not check(m is not None, f"MM peek: {m}"):
        return 1
    try:
        orig = int(m.split("Data = 0x")[1].split()[0], 16) & 0xFF
    except (IndexError, ValueError):
        check(False, "could not read the peeked value")
        return 1
    L.send(db.MM_CMD_MID, db.MM_POKE_CC, db.mm_poke_payload(8, orig ^ 0xFF, offset=addr))
    check(L.wait_event("MM", "Poke Command", 5.0) is not None, f"MM poke 0x{orig:02X} -> 0x{orig ^ 0xFF:02X}")

    # Verifies: FSW-FDP-007, FSW-SVC-001 (table integrity: CS detects a corrupted table, LC alerts)
    # 4-5. CS miscompare and the LC alert
    try:
        m = L.wait_event("CS", "Checksum Failure", a.timeout)
        check(m is not None and a.table in m, f"CS: {m}")
        m = L.wait_event("LC", "AP = 6", 15.0)
        check(m is not None, f"LC: {m}")
        pump_cs(8.0)                          # one CS housekeeping period
        err_after = cs_tables_err()
        check(err_after is not None and err_after > (err_before or 0),
              f"CS TablesCSErrCounter {err_before} -> {err_after}")
    finally:
        # 6. Put the byte back
        L.send(db.MM_CMD_MID, db.MM_POKE_CC, db.mm_poke_payload(8, orig, offset=addr))
        check(L.wait_event("MM", "Poke Command", 5.0) is not None, f"MM poke restores 0x{orig:02X}")

    print("PASS" if fails == 0 else f"FAILED ({fails})")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
