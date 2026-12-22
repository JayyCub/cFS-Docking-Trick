#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Reader for Trick binary data recordings (*.trk, DRBinary).

    from trk import read_trk
    data = read_trk("sim/SIM_rpod/RUN_nominal/log_rpod.trk")
    t = data["sys.exec.out.time"]; r = data["hw.truth.axial_m"]

Command line: print the channel list, or dump channels as CSV:
    tools/trk.py FILE.trk                 # list channels
    tools/trk.py FILE.trk chan1 chan2 ... # CSV to stdout

Format (Trick 7+ "Trick-XX-L"): 10-byte magic, int32 parameter count, then per
parameter: int32 name length + name, int32 units length + units, int32 Trick type,
int32 size; then fixed-size records of all parameters back to back.
"""

import argparse
import struct
import sys

# Trick TRICK_TYPE enum (trick/parameter_types.h) -> struct code
_TYPES = {
    1: "c",   # TRICK_CHARACTER
    2: "B",   # TRICK_UNSIGNED_CHARACTER
    3: None,  # TRICK_STRING (not recordable)
    4: "h",   # TRICK_SHORT
    5: "H",   # TRICK_UNSIGNED_SHORT
    6: "i",   # TRICK_INTEGER
    7: "I",   # TRICK_UNSIGNED_INTEGER
    8: "l",   # TRICK_LONG (size decides below)
    9: "L",   # TRICK_UNSIGNED_LONG
    10: "f",  # TRICK_FLOAT
    11: "d",  # TRICK_DOUBLE
    14: "q",  # TRICK_LONG_LONG
    15: "Q",  # TRICK_UNSIGNED_LONG_LONG
    17: "?",  # TRICK_BOOLEAN
    21: "i",  # TRICK_ENUMERATED
}


def read_trk(path):
    with open(path, "rb") as f:
        buf = f.read()
    magic = buf[:10].decode("ascii", "replace")
    if not magic.startswith("Trick-"):
        raise ValueError("%s: not a Trick binary recording (%r)" % (path, magic))
    endian = "<" if magic.endswith("L") else ">"
    off = 10
    (n,) = struct.unpack_from(endian + "i", buf, off)
    off += 4
    names, fmts, sizes = [], [], []
    for _ in range(n):
        (ln,) = struct.unpack_from(endian + "i", buf, off)
        off += 4
        name = buf[off:off + ln].decode()
        off += ln
        (lu,) = struct.unpack_from(endian + "i", buf, off)
        off += 4 + lu
        typ, size = struct.unpack_from(endian + "ii", buf, off)
        off += 8
        code = _TYPES.get(typ)
        if code in ("l", "L"):
            code = {4: "i", 8: "q"}[size] if code == "l" else {4: "I", 8: "Q"}[size]
        if code is None or struct.calcsize(code) != size:
            code = "%ds" % size
        names.append(name)
        fmts.append(code)
        sizes.append(size)
    rec_fmt = endian + "".join(fmts)
    rec_size = struct.calcsize(rec_fmt)
    nrec = (len(buf) - off) // rec_size
    cols = {name: [] for name in names}
    if len(cols) != len(names):
        # A channel recorded twice: keep the interleaved per-record order.
        for k in range(nrec):
            vals = struct.unpack_from(rec_fmt, buf, off + k * rec_size)
            for name, v in zip(names, vals):
                cols[name].append(v)
        return cols
    # Every record in one unpack call, then one strided slice per channel (a
    # trailing partial record, from a run killed mid-write, is ignored).
    flat = struct.unpack_from(endian + "".join(fmts) * nrec, buf, off)
    for k, name in enumerate(names):
        cols[name] = list(flat[k::n])
    return cols


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("file", help="Trick binary recording (*.trk)")
    ap.add_argument("chans", nargs="*", help="channels to dump as CSV (omit to list the channels)")
    a = ap.parse_args(argv[1:])
    data = read_trk(a.file)
    if not a.chans:
        for name in data:
            print(name)
        return 0
    missing = [c for c in a.chans if c not in data]
    if missing:
        ap.error("no such channel: " + ", ".join(missing))
    chans = a.chans
    print(",".join(chans))
    for row in zip(*(data[c] for c in chans)):
        print(",".join("%.10g" % v for v in row))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
