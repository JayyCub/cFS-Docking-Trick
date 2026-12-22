#!/usr/bin/env python3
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
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402

# Message IDs, function codes and layouts (native build, little-endian),
# from cfe_tbl_msg.h, mm_msg.h and cs_msgstruct.h
TBL_CMD_MID, TBL_SEND_REGISTRY_CC = 0x1804, 7
TBL_REG_TLM_MID = 0x080C
TBL_NAME_LEN = 40                    # CFE_MISSION_TBL_MAX_FULL_NAME_LEN
REG_OFF_SIZE, REG_OFF_ADDR, REG_OFF_NAME = 16, 32, 76
MM_CMD_MID, MM_PEEK_CC, MM_POKE_CC = 0x1888, 2, 3
MM_RAM, MM_SYM_LEN = 1, 64          # MM_MemType_RAM, OS_MAX_SYM_LEN
CS_CMD_MID, CS_REPORT_BASELINE_TABLE_CC = 0x189F, 30
CS_HK_TLM_MID, CS_OFF_TABLES_ERR = 0x08A4, 34


def name_payload(name: str, size: int = TBL_NAME_LEN) -> bytes:
    enc = name.encode("ascii")[: size - 1]
    return enc + b"\x00" * (size - len(enc))


def peek_payload(addr: int) -> bytes:
    """MM_PeekCmd_Payload_t: DataSize (bits), MemType, then the symbolic
    address {Offset, SymName}; an empty SymName makes Offset absolute."""
    return struct.pack("<IIQ", 8, MM_RAM, addr) + b"\x00" * MM_SYM_LEN


def poke_payload(addr: int, value: int) -> bytes:
    """MM_PokeCmd_Payload_t: DataSize (bits), MemType, Data, padding, address."""
    return struct.pack("<IIIIQ", 8, MM_RAM, value, 0, addr) + b"\x00" * MM_SYM_LEN


class Link:
    def __init__(self, a):
        self.a = a
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", a.tlm_port))
        self.rx.settimeout(0.2)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.events = []
        self.cs_tables_err = None

    def send(self, mid, cc, payload=b""):
        self.tx.sendto(db.build_cmd(mid, cc, payload), (self.a.host, self.a.ci_port))

    def pump(self, until, timeout):
        """Read telemetry until until(pkt_mid, data) returns a value, or time out."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                data, _ = self.rx.recvfrom(2048)
            except socket.timeout:
                continue
            mid = db.packet_mid(data)
            if mid == db.CFE_EVS_LONG_EVENT_MID and len(data) >= db.EVS_LONG.size:
                e = db.EVS_LONG.decode(data)
                app = e["app_name"].split(b"\x00")[0].decode(errors="replace")
                msg = e["message"].split(b"\x00")[0].decode(errors="replace")
                self.events.append((app, msg))
                if self.a.verbose:
                    print(f"    EVS {app}: {msg}")
            elif mid == CS_HK_TLM_MID and len(data) >= CS_OFF_TABLES_ERR + 2:
                self.cs_tables_err = struct.unpack_from("<H", data, CS_OFF_TABLES_ERR)[0]
            r = until(mid, data)
            if r is not None:
                return r
        return None

    def wait_event(self, app, text, timeout):
        start = len(self.events)

        def seen(_mid, _data):
            for a, m in self.events[start:]:
                if a == app and text in m:
                    return m
            return None
        return self.pump(seen, timeout)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1", help="cFS host (CI_LAB)")
    ap.add_argument("--ci-port", type=int, default=1234)
    ap.add_argument("--tlm-port", type=int, default=db.TO_LAB_TLM_PORT)
    ap.add_argument("--tlm-dest", default="127.0.0.1", help="address TO_LAB sends telemetry to")
    ap.add_argument("--table", default="GNC_APP.ParamTbl")
    ap.add_argument("--offset", type=int, default=0, help="byte offset into the table to corrupt")
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds to wait for CS to notice")
    ap.add_argument("-v", "--verbose", action="store_true", help="print every event")
    a = ap.parse_args()
    L = Link(a)
    fails = 0

    def check(ok, what):
        nonlocal fails
        print(("  ok    " if ok else "  FAIL  ") + what)
        fails += 0 if ok else 1
        return ok

    L.send(db.TO_LAB_CMD_MID, db.TO_LAB_OUTPUT_ENABLE_CC, db.to_enable_payload(a.tlm_dest))
    time.sleep(0.5)

    # 1. Where the table lives
    def registry(mid, data):
        if mid != TBL_REG_TLM_MID or len(data) < REG_OFF_NAME + TBL_NAME_LEN:
            return None
        if data[REG_OFF_NAME:REG_OFF_NAME + TBL_NAME_LEN].split(b"\x00")[0].decode() != a.table:
            return None
        return struct.unpack_from("<I", data, REG_OFF_SIZE)[0], struct.unpack_from("<Q", data, REG_OFF_ADDR)[0]
    reg = None
    for _ in range(5):
        L.send(TBL_CMD_MID, TBL_SEND_REGISTRY_CC, name_payload(a.table))
        reg = L.pump(registry, 3.0)
        if reg:
            break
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
        L.send(CS_CMD_MID, CS_REPORT_BASELINE_TABLE_CC, name_payload(a.table))
        m = L.wait_event("CS", a.table, 3.0)
        if m and "has not been computed" not in m:
            baseline = m
        elif m:
            time.sleep(2.0)
    if not check(baseline is not None, f"CS baseline: {baseline}"):
        return 1
    err_before = L.cs_tables_err

    # 3. Read the byte, then flip every bit of it
    L.send(MM_CMD_MID, MM_PEEK_CC, peek_payload(addr))
    m = L.wait_event("MM", "Peek Command", 5.0)
    if not check(m is not None, f"MM peek: {m}"):
        return 1
    try:
        orig = int(m.split("Data = 0x")[1].split()[0], 16) & 0xFF
    except (IndexError, ValueError):
        check(False, "could not read the peeked value")
        return 1
    L.send(MM_CMD_MID, MM_POKE_CC, poke_payload(addr, orig ^ 0xFF))
    check(L.wait_event("MM", "Poke Command", 5.0) is not None, f"MM poke 0x{orig:02X} -> 0x{orig ^ 0xFF:02X}")

    # 4-5. CS miscompare and the LC alert
    try:
        m = L.wait_event("CS", "Checksum Failure", a.timeout)
        check(m is not None and a.table in m, f"CS: {m}")
        m = L.wait_event("LC", "AP = 6", 15.0)
        check(m is not None, f"LC: {m}")
        L.pump(lambda *_: None, 8.0)          # one CS housekeeping period
        check(L.cs_tables_err is not None and L.cs_tables_err > (err_before or 0),
              f"CS TablesCSErrCounter {err_before} -> {L.cs_tables_err}")
    finally:
        # 6. Put the byte back
        L.send(MM_CMD_MID, MM_POKE_CC, poke_payload(addr, orig))
        check(L.wait_event("MM", "Poke Command", 5.0) is not None, f"MM poke restores 0x{orig:02X}")

    print("PASS" if fails == 0 else f"FAILED ({fails})")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
