#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Make ground/viewer/nasa_insignia.js, the NASA insignia on the Dragon model's
hull, from the artwork on nasa.gov. Needs ImageMagick 7 (magick).

    ground/viewer/tools/nasa_insignia.py [--svg already_downloaded.svg]

The insignia is not under this project's licence: see THIRD_PARTY.md.
"""

import argparse
import itertools
import subprocess
import tempfile
import urllib.request
from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "nasa_insignia.js"
URL = "https://www.nasa.gov/wp-content/themes/nasa/assets/images/nasa-logo.svg"
WIDTH = 256
COLOURS = {"b": (11, 61, 145), "w": (255, 255, 255), "r": (252, 61, 33)}     # "." is clear

HEADER = """// SPDX-License-Identifier: LicenseRef-NASA-insignia
// The NASA insignia, as the real capsule wears it. NASA's mark, protected by
// law (14 CFR 1221) and not under this project's licence; see THIRD_PARTY.md.
// Made by tools/nasa_insignia.py from the artwork on nasa.gov: runs of one
// colour, row by row from the top (b blue, w white, r red, . clear).
"""


def nearest(rgba):
    if rgba[3] < 128:
        return "."
    return min(COLOURS, key=lambda k: sum((a - b) ** 2 for a, b in zip(COLOURS[k], rgba)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip(), formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--svg", type=Path, help="a local copy of the artwork")
    a = ap.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        svg = a.svg
        if svg is None:
            svg = Path(tmp) / "nasa.svg"
            urllib.request.urlretrieve(URL, svg)
        raw = subprocess.run(["magick", "-background", "none", "-density", "600", str(svg), "-trim", "+repage",
                              "-resize", "%dx" % WIDTH, "-depth", "8", "rgba:-"], check=True, capture_output=True).stdout
    height = len(raw) // (4 * WIDTH)
    pixels = "".join(nearest(raw[i:i + 4]) for i in range(0, len(raw), 4))
    runs = "".join("%s%d" % (k, len(list(g))) for k, g in itertools.groupby(pixels))
    lines = [runs[i:i + 110] for i in range(0, len(runs), 110)]
    OUT.write_text(HEADER + "export const WIDTH = %d, HEIGHT = %d;\nexport const RUNS = `\n%s\n`.replaceAll('\\n', '');\n"
                   % (WIDTH, height, "\n".join(lines)), encoding="utf-8")
    print("%s: %d x %d, %d bytes" % (OUT.name, WIDTH, height, OUT.stat().st_size))


if __name__ == "__main__":
    main()
