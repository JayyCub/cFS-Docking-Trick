# SPDX-License-Identifier: Apache-2.0
"""Shared helpers for the ground tests: repository paths and a small reader
for the flight software's C headers and tables (#defines, struct layouts)."""

import re
import struct
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
GROUND = REPO / "ground"
FSW = REPO / "fsw"
APPS = FSW / "apps"
TABLES = FSW / "rpod_defs" / "cpu1" / "tables"

if str(GROUND) not in sys.path:
    sys.path.insert(0, str(GROUND))


def read(path):
    return Path(path).read_text(encoding="utf-8", errors="replace")


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def defines(path):
    """{NAME: int} for every '#define NAME <integer literal>' in a C file."""
    out = {}
    for m in re.finditer(r"^\s*#define\s+(\w+)\s+\(?\s*(0x[0-9A-Fa-f]+|\d+)[uUlL]*\s*\)?", strip_comments(read(path)), re.M):
        out[m.group(1)] = int(m.group(2), 0)
    return out


def compile_time_asserts(path):
    """{(kind, Struct[, Field]): value} from CompileTimeAssert(sizeof(T) == N, ...) and
    CompileTimeAssert(offsetof(T, F) == N, ...)."""
    out = {}
    text = strip_comments(read(path))
    for m in re.finditer(r"CompileTimeAssert\(\s*sizeof\((\w+)\)\s*==\s*(\d+)", text):
        out[("sizeof", m.group(1))] = int(m.group(2))
    for m in re.finditer(r"CompileTimeAssert\(\s*offsetof\((\w+),\s*(\w+)\)\s*==\s*(\d+)", text):
        out[("offsetof", m.group(1), m.group(2))] = int(m.group(3))
    return out


C_TYPES = {"uint8": "B", "int8": "b", "uint16": "H", "int16": "h", "uint32": "I", "int32": "i",
           "uint64": "Q", "float": "f", "double": "d", "char": "s"}


def struct_format(path, name, consts=None, types=None):
    """struct format ('<...', little-endian, no implicit padding) of the
    payload of typedef struct {...} name in a C header, skipping the CCSDS
    header member. consts resolves array sizes given by macros; types maps
    extra typedef names to C base types. Raises if a member type is unknown."""
    consts = dict(consts or {})
    types = {**C_TYPES, **{k: C_TYPES[v] for k, v in (types or {}).items()}}
    text = strip_comments(read(path))
    m = re.search(r"typedef\s+struct\s*\w*\s*\{([^{}]*)\}\s*" + re.escape(name) + r"\s*;", text)
    if not m:
        raise LookupError(f"{name} not found in {path}")
    fmt = "<"
    for decl in m.group(1).split(";"):
        decl = " ".join(decl.split())
        if not decl or decl.startswith(("CFE_MSG_TelemetryHeader_t", "CFE_MSG_CommandHeader_t")):
            continue
        dm = re.fullmatch(r"(\w+)\s+(\w+)\s*(?:\[([^\]]+)\])?", decl)
        if not dm:
            raise ValueError(f"cannot parse member '{decl}' of {name}")
        ctype, _, dim = dm.groups()
        if ctype not in types:
            raise KeyError(f"{name}: unknown member type {ctype}")
        n = 1
        if dim:
            # simple integer expressions of macros, with C's integer division
            n = eval(dim.replace("/", "//"), {"__builtins__": {}}, consts)
        code = types[ctype]
        fmt += (f"{n}s" if code == "s" else (f"{n}{code}" if n > 1 else code))
    return fmt


def same_layout(fmt_a, fmt_b):
    """True if two struct formats describe the same byte layout and value types."""
    def expand(fmt):
        out = []
        for count, code in re.findall(r"(\d*)([a-zA-Z?])", fmt.lstrip("<>=!@")):
            n = int(count) if count else 1
            out += [f"{n}s"] if code == "s" else ["x"] * n if code == "x" else [code] * n
        return out
    return expand(fmt_a) == expand(fmt_b) and struct.calcsize(fmt_a) == struct.calcsize(fmt_b)
