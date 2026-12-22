#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Ground front end for MM, the cFS Memory Manager: look up a symbol, peek,
dump and (deliberately) poke flight-software memory by symbol name or address.

    tools/mm.py lookup GNC_APP_Data
    tools/mm.py peek GNC_APP_Data+0x10 --bits 32
    tools/mm.py dump GNC_APP_Data 64
    tools/mm.py poke 0x7f0012345678 0xAB --bits 8 --confirm

Addresses are SYMBOL, SYMBOL+OFFSET or an absolute address (0x...). MM resolves
symbols through OSAL's symbol table, so any exported global works (GNC_APP_Data,
NAV_Data, RCS_Data, SIM_IO_Data, ...). Each reply arrives as an MM event over
TO_LAB, which this tool enables for this machine.

A poke writes straight into the running flight software, bypassing every
table validator: it is the ground's last resort (and how
tools/table_integrity_check.py simulates a memory upset). It needs --confirm.
"""

import argparse
import os
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402
from cfs_link import CfsLink  # noqa: E402


def parse_address(text):
    """'SYM', 'SYM+OFF' or '0xADDR' -> (symbol, offset)."""
    text = text.strip()
    if re.fullmatch(r"(0x[0-9a-fA-F]+|\d+)", text):
        return "", int(text, 0)
    m = re.fullmatch(r"([A-Za-z_]\w*)(?:\+(0x[0-9a-fA-F]+|\d+))?", text)
    if not m:
        raise argparse.ArgumentTypeError(f"not SYMBOL, SYMBOL+OFFSET or an address: {text!r}")
    return m.group(1), int(m.group(2) or "0", 0)


def describe(sym, off):
    return f"{sym}+0x{off:x}" if sym else f"0x{off:x}"


def lookup(link, sym, timeout):
    link.send(db.MM_CMD_MID, db.MM_LOOKUP_SYM_CC, db.mm_lookup_payload(sym))
    m = link.wait_event("MM", "Symbol Lookup", timeout)
    if m is None:
        return None, link.events[-1][1] if link.events and link.events[-1][0] == "MM" else None
    a = re.search(r"Addr = (0x[0-9a-fA-F]+|\(nil\))", m)
    return (int(a.group(1), 16) if a and a.group(1) != "(nil)" else None), m


def peek(link, sym, off, bits, timeout):
    since = len(link.events)
    link.send(db.MM_CMD_MID, db.MM_PEEK_CC, db.mm_peek_payload(bits, sym, off))
    m = link.wait_event("MM", "Peek Command", timeout, since=since)
    if m is None:
        return None, mm_error(link, since)
    v = re.search(r"Data = 0x([0-9a-fA-F]+)", m)
    return int(v.group(1), 16) & ((1 << bits) - 1), m


def dump(link, sym, off, nbytes, timeout):
    """Bytes read through MM's dump-in-event command, MM_MAX_DUMP_IN_EVENT at a time."""
    out = bytearray()
    while len(out) < nbytes:
        n = min(db.MM_MAX_DUMP_IN_EVENT, nbytes - len(out))
        since = len(link.events)
        link.send(db.MM_CMD_MID, db.MM_DUMP_IN_EVENT_CC, db.mm_dump_in_event_payload(n, sym, off + len(out)))
        m = link.wait_event("MM", "Memory Dump", timeout, since=since)
        if m is None:
            raise RuntimeError(mm_error(link, since) or "no reply from MM")
        body = m.split("Memory Dump:", 1)[1].split("from address", 1)[0]
        got = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", body))
        if len(got) != n:
            raise RuntimeError(f"MM returned {len(got)} bytes for {n}: {m}")
        out += got
    return bytes(out)


def mm_error(link, since):
    errs = [m for a, m in link.events[since:] if a == "MM"]
    return errs[-1] if errs else None


def hexdump(sym, start, data):
    for i in range(0, len(data), 16):
        row = data[i:i + 16]
        hx = " ".join(f"{b:02x}" for b in row)
        asc = "".join(chr(b) if 32 <= b < 127 else "." for b in row)
        where = f"{sym}+0x{start + i:04x}" if sym else f"0x{start + i:x}"
        print(f"  {where}  {hx:<47}  {asc}")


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
    p = sub.add_parser("lookup", help="address of a symbol")
    p.add_argument("symbol")
    p = sub.add_parser("peek", help="read 8, 16 or 32 bits")
    p.add_argument("address", type=parse_address)
    p.add_argument("--bits", type=int, choices=(8, 16, 32), default=32)
    p = sub.add_parser("dump", help="read N bytes as a hex dump")
    p.add_argument("address", type=parse_address)
    p.add_argument("nbytes", type=lambda t: int(t, 0))
    p = sub.add_parser("poke", help="write 8, 16 or 32 bits (needs --confirm)")
    p.add_argument("address", type=parse_address)
    p.add_argument("value", type=lambda t: int(t, 0))
    p.add_argument("--bits", type=int, choices=(8, 16, 32), default=32)
    p.add_argument("--confirm", action="store_true", help="really write to flight-software memory")
    a = ap.parse_args()

    with CfsLink(a.host, a.ci_port, a.tlm_port, a.verbose) as link:
        link.enable_telemetry(a.tlm_dest)
        if a.cmd == "lookup":
            addr, m = lookup(link, a.symbol, a.timeout)
            if addr is None:
                print(f"{a.symbol}: not found ({m or 'no reply from MM'})")
                return 1
            print(f"{a.symbol} = 0x{addr:x}")
        elif a.cmd == "peek":
            sym, off = a.address
            v, m = peek(link, sym, off, a.bits, a.timeout)
            if v is None:
                print(f"peek {describe(sym, off)} failed: {m or 'no reply from MM'}")
                return 1
            print(f"{describe(sym, off)} ({a.bits} bits) = 0x{v:0{a.bits // 4}x} = {v}")
        elif a.cmd == "dump":
            sym, off = a.address
            try:
                data = dump(link, sym, off, a.nbytes, a.timeout)
            except RuntimeError as e:
                print(f"dump {describe(sym, off)} failed: {e}")
                return 1
            hexdump(sym, off, data)
        elif a.cmd == "poke":
            sym, off = a.address
            if not a.confirm:
                print(f"refusing to write 0x{a.value:x} to {describe(sym, off)} without --confirm")
                return 2
            if a.value >= 1 << a.bits:
                print(f"0x{a.value:x} does not fit in {a.bits} bits")
                return 2
            since = len(link.events)
            link.send(db.MM_CMD_MID, db.MM_POKE_CC, db.mm_poke_payload(a.bits, a.value, sym, off))
            m = link.wait_event("MM", "Poke Command", a.timeout, since=since)
            if m is None:
                print(f"poke {describe(sym, off)} failed: {mm_error(link, since) or 'no reply from MM'}")
                return 1
            print(m)
    return 0


if __name__ == "__main__":
    sys.exit(main())
