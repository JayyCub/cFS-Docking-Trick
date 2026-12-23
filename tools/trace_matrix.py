#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build the requirements verification matrix from the requirements and the
"Verifies:" tags in the tests, tools, CI and documents.

docs/REQUIREMENTS.md defines every requirement (its tables: ID, requirement,
source, method). Evidence declares what it verifies with a tag next to it:

    # Verifies: FSW-GNC-014            (Python, shell, YAML)
    /* Verifies: FSW-RCS-002 */        (C unit tests)
    <!-- Verifies: FSW-NAV-009 -->     (an analysis or inspection in the docs)

Each tag is attributed to the test function, smoke-test step, CI step or
document section it sits in. The matrix is written to
docs/VERIFICATION_MATRIX.md.

    tools/trace_matrix.py              # write the matrix
    tools/trace_matrix.py --check      # CI: fail if it is stale, a tag names an
                                       # unknown ID, or a requirement has no evidence
    tools/trace_matrix.py --check --allow-gaps   # tolerate requirements without evidence

Exit status 1 when a check fails.
"""
import argparse
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
REQS = ROOT / "docs" / "REQUIREMENTS.md"
MATRIX = ROOT / "docs" / "VERIFICATION_MATRIX.md"
ID = r"(?:MSN|SAF|IF|GND|SIM|FSW-[A-Z]{3})-\d{3}"
TAG = re.compile(r"Verifies:\s*(" + ID + r"(?:\s*,\s*" + ID + r")*)")
METHODS = {"T": "Test", "A": "Analysis", "I": "Inspection", "D": "Demonstration"}
SCAN = ("tests/", "tools/", "fsw/apps/gnc_app/unit-test/", "fsw/apps/nav/unit-test/",
        "fsw/apps/rcs/unit-test/", "fsw/apps/sim_io/unit-test/", "docs/", ".github/workflows/")
SKIP = {"docs/REQUIREMENTS.md", "docs/VERIFICATION_MATRIX.md", "tools/trace_matrix.py"}
SUFFIXES = {".py", ".c", ".h", ".sh", ".yml", ".yaml", ".md"}


def requirements(text=None):
    """[(id, text, method, area heading)] in document order, from REQUIREMENTS.md or the given text."""
    out, area = [], ""
    for line in (REQS.read_text() if text is None else text).splitlines():
        if line.startswith("## "):
            area = line[3:].strip()
        m = re.match(r"\|\s*(" + ID + r")\s*\|(.*)\|(.*)\|\s*([TAID])\s*\|\s*$", line)
        if m:
            out.append((m.group(1), m.group(2).strip(), m.group(4), area))
    return out


def files():
    r = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", *SCAN],
                       cwd=ROOT, capture_output=True, text=True, check=True)
    return sorted({f for f in r.stdout.split("\n")
                   if f and f not in SKIP and Path(f).suffix in SUFFIXES and (ROOT / f).is_file()})


def owner(path, lines, i):
    """What the tag on line i belongs to: the test, step or section around it."""
    suffix = Path(path).suffix
    if suffix == ".md":
        for j in range(i, -1, -1):
            if lines[j].startswith("#"):
                return lines[j].lstrip("#").strip()
        return Path(path).name
    if suffix in (".yml", ".yaml"):
        for j in range(i, min(i + 6, len(lines))):
            m = re.match(r"\s*-?\s*name:\s*(.+)", lines[j])
            if m:
                return "CI: " + m.group(1).strip()
        return "CI"
    m = re.search(r"Verifies:[^(]*\(([^)]*)\)", lines[i])      # "Verifies: X (step 5: ABORT)"
    if m:
        return m.group(1).strip()
    for j in range(i, min(i + 8, len(lines))):                  # the definition below the tag
        m = (re.match(r"\s*(?:async\s+)?def\s+(\w+)", lines[j])
             or re.match(r"\s*(?:static\s+)?void\s+(\w+)\s*\(", lines[j])
             or re.match(r"\s*\(\s*\"(MSN|IF|SAF|FSW)[^\"]*\",\s*\"([^\"]+)\"", lines[j]))
        if m:
            return m.group(m.lastindex)
    for j in range(i, -1, -1):                                  # else the enclosing one
        m = re.match(r"(?:async\s+)?def\s+(\w+)|\s+def\s+(\w+)|(?:static\s+)?void\s+(\w+)\s*\(", lines[j])
        if m:
            return next(g for g in m.groups() if g)
    return Path(path).name


def kind(path):
    if "/unit-test/" in path:
        return "FSW unit test"
    if path.startswith("tests/"):
        return "ground test"
    if path.startswith(".github/"):
        return "CI"
    if path.startswith("docs/"):
        return "document"
    return "tool"


def collect():
    """{id: [(kind, path, owner)]} and [(path, line, unknown id)]."""
    known = {r[0] for r in requirements()}
    ev, unknown = defaultdict(list), []
    for f in files():
        lines = (ROOT / f).read_text(errors="replace").splitlines()
        for i, line in enumerate(lines):
            for m in TAG.finditer(line):
                who = owner(f, lines, i)
                for rid in re.findall(ID, m.group(1)):
                    if rid not in known:
                        unknown.append((f, i + 1, rid))
                    elif (kind(f), f, who) not in ev[rid]:
                        ev[rid].append((kind(f), f, who))
    return ev, unknown


def render(reqs, ev):
    n = len(reqs)
    covered = sum(1 for r in reqs if ev.get(r[0]))
    by_method = defaultdict(lambda: [0, 0])
    for rid, _, method, _ in reqs:
        by_method[method][0] += 1
        by_method[method][1] += bool(ev.get(rid))
    out = ["# Verification matrix", "",
           "Generated by `tools/trace_matrix.py` from [REQUIREMENTS.md](REQUIREMENTS.md) and the "
           "`Verifies:` tags in the tests, tools, CI and documents. Do not edit by hand.", "",
           f"**{covered} of {n} requirements have verification evidence.**", "",
           "| Method | Requirements | With evidence |", "|---|---|---|"]
    out += [f"| {METHODS[m]} | {by_method[m][0]} | {by_method[m][1]} |" for m in "TAID" if m in by_method]
    gaps = [r for r in reqs if not ev.get(r[0])]
    if gaps:
        out += ["", "## Not yet verified", ""] + [f"- **{r[0]}** ({METHODS[r[2]]}): {r[1]}" for r in gaps]
    area = None
    for rid, text, method, a in reqs:
        if a != area:
            area = a
            out += ["", f"## {a}", "", "| ID | Method | Evidence |", "|---|---|---|"]
        items = sorted(ev.get(rid, []))
        cell = "<br>".join(f"{k}: [{Path(p).name}](../{p}) `{who}`" for k, p, who in items) or "**none**"
        out.append(f"| {rid} | {METHODS[method]} | {cell} |")
    return "\n".join(out) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--check", action="store_true", help="verify instead of writing the matrix")
    ap.add_argument("--allow-gaps", action="store_true", help="with --check: requirements without evidence pass")
    a = ap.parse_args()
    reqs = requirements()
    ids = [r[0] for r in reqs]
    dup = sorted({i for i in ids if ids.count(i) > 1})
    ev, unknown = collect()
    text = render(reqs, ev)
    gaps = [r[0] for r in reqs if not ev.get(r[0])]
    problems = [f"duplicate requirement ID {d}" for d in dup]
    problems += [f"{f}:{ln}: tag names unknown requirement {rid}" for f, ln, rid in unknown]
    if a.check:
        if not MATRIX.exists() or MATRIX.read_text() != text:
            problems.append(f"{MATRIX.relative_to(ROOT)} is stale: run tools/trace_matrix.py")
        if gaps and not a.allow_gaps:
            problems.append("no evidence for: " + ", ".join(gaps))
    else:
        MATRIX.write_text(text)
    for p in problems:
        print(p)
    print(f"{len(reqs)} requirements, {len(reqs) - len(gaps)} with evidence, {len(gaps)} without")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
