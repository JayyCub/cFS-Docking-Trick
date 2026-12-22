#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check the repository's Markdown for broken relative links.

Every [text](target) and <img src="target"> in the project's own Markdown is
checked: a relative path must exist (relative to the file), and a #anchor must
name a heading in the target file (GitHub's slug rules). Web links are not
fetched. NASA's components (fsw/cfe, fsw/osal, fsw/psp, fsw/tools/*, NASA apps
under fsw/apps) and generated or third-party trees are skipped.

    tools/check_docs_links.py [files...]      (default: every *.md in the repo)

Exit status 1 if anything is broken.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OWN_APPS = {"gnc_app", "nav", "rcs", "sim_io"}
LINK = re.compile(r"(?<!!)\[(?:[^\]\[]|\[[^\]]*\])*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)|"
                  r"!\[[^\]]*\]\(\s*<?([^)\s>]+)>?\s*\)|"
                  r"<img[^>]+src=\"([^\"]+)\"")
FENCE = re.compile(r"^(```|~~~)")


def own_markdown():
    out = subprocess.run(["git", "ls-files", "*.md"], cwd=ROOT, capture_output=True, text=True, check=True)
    for line in out.stdout.splitlines():
        p = Path(line)
        if p.parts[0] == "fsw" and len(p.parts) > 1 and p.parts[1] in ("cfe", "osal", "psp", "tools"):
            continue
        if p.parts[:2] == ("fsw", "apps") and len(p.parts) > 2 and p.parts[2] not in OWN_APPS:
            continue
        yield ROOT / p


def slug(heading: str) -> str:
    """GitHub's anchor for a heading: lower case, punctuation dropped, spaces to hyphens."""
    h = re.sub(r"<[^>]+>", "", heading).strip().lower()
    h = re.sub(r"[`*~]", "", h)
    h = re.sub(r"(?<!\w)_+|_+(?!\w)", "", h)  # _emphasis_ markers, not snake_case
    h = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", h)
    h = re.sub(r"[^\w\- ]", "", h)
    return h.replace(" ", "-")


def anchors(path: Path):
    seen, out, in_fence = {}, set(), False
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if FENCE.match(line.strip()):
            in_fence = not in_fence
            continue
        m = None if in_fence else re.match(r"^#{1,6}\s+(.*?)\s*#*\s*$", line)
        if m:
            s = slug(m.group(1))
            n = seen.get(s, 0)
            seen[s] = n + 1
            out.add(s if n == 0 else f"{s}-{n}")
        for a in re.findall(r"<a\s+(?:name|id)=\"([^\"]+)\"", line):
            out.add(a)
    return out


def links(path: Path):
    in_fence = False
    for no, line in enumerate(path.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
        if FENCE.match(line.strip()):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        line = re.sub(r"`[^`]*`", "", line)
        for m in LINK.finditer(line):
            yield no, next(g for g in m.groups() if g)


def check(path: Path):
    problems, cache = [], {}
    for no, target in links(path):
        if re.match(r"^[a-z][a-z0-9+.-]*:", target, re.I):    # http:, mailto:, ...
            continue
        file_part, _, anchor = target.partition("#")
        dest = path if not file_part else (path.parent / file_part).resolve()
        rel = path.relative_to(ROOT)
        if file_part and not dest.exists():
            problems.append(f"{rel}:{no}: missing {file_part}")
            continue
        if anchor and dest.suffix == ".md" and dest.is_file():
            if dest not in cache:
                cache[dest] = anchors(dest)
            if anchor not in cache[dest]:
                problems.append(f"{rel}:{no}: no heading #{anchor} in {dest.relative_to(ROOT)}")
    return problems


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("files", nargs="*", type=Path, help="Markdown files (default: every *.md in the repo)")
    a = ap.parse_args(argv)
    files = [f.resolve() for f in a.files] or list(own_markdown())
    problems = [p for f in files for p in check(f)]
    for p in problems:
        print(p)
    print(f"{len(files)} files, {len(problems)} broken link(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
