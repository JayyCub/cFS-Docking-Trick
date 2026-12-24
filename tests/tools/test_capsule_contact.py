#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The docking ring's contact arithmetic (sim/models/rpod/docking/include/
capsule_contact.hh), compiled by itself and checked against brute force."""

import math
import random
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CXX = shutil.which("g++") or shutil.which("clang++")
MAIN = r"""
#include "docking/include/capsule_contact.hh"
#include <cstdio>
int main()
{
    double v[21], n[3], x[3], f[3];
    for(;;)
    {
        for(double & c : v)
            if(std::scanf("%lf", &c) != 1) return 0;
        n[0] = n[1] = n[2] = x[0] = x[1] = x[2] = f[0] = f[1] = f[2] = 0.0;
        const double o = rpod::capsule_overlap(v, v + 3, v[6], v + 7, v + 10, v[13], n, x);
        if(o > 0.0) rpod::contact_force(o, n, v + 14, v[17], v[18], v[19], v[20], f);
        std::printf("%.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g\n",
                    o, n[0], n[1], n[2], x[0], x[1], x[2], f[0], f[1], f[2]);
    }
}
"""
LAW = [5.0e4, 12.0, 0.1, 0.002]


def run(cases):
    with tempfile.TemporaryDirectory() as d:
        src, exe = Path(d, "t.cc"), Path(d, "t")
        src.write_text(MAIN)
        subprocess.run([CXX, "-std=c++11", "-O1", "-Wall", "-Wextra", "-Werror", "-I", ROOT / "sim/models/rpod", "-o", exe, src],
                       check=True)
        out = subprocess.run([exe], input="\n".join(" ".join(map(repr, c)) for c in cases), text=True,
                             capture_output=True, check=True).stdout
    return [[float(x) for x in line.split()] for line in out.splitlines()]


def brute(p1, p2, q1, q2):
    """Distance between two segments: a convex function of the place along each."""
    def to_q(s):
        a = [p1[i] + s * (p2[i] - p1[i]) for i in range(3)]
        d = [q2[i] - q1[i] for i in range(3)]
        t = sum((a[i] - q1[i]) * d[i] for i in range(3)) / sum(x * x for x in d)
        return math.dist(a, [q1[i] + min(1.0, max(0.0, t)) * d[i] for i in range(3)])
    lo, hi = 0.0, 1.0
    for _ in range(100):
        a, b = lo + (hi - lo) / 3, hi - (hi - lo) / 3
        lo, hi = (lo, b) if to_q(a) < to_q(b) else (a, hi)
    return to_q((lo + hi) / 2)


@unittest.skipUnless(CXX, "no C++ compiler")
class CapsuleContact(unittest.TestCase):
    def test_overlap_matches_brute_force_ends_and_parallels_included(self):
        rng = random.Random(4)
        cases = []
        for k in range(600):
            p1, p2, q1 = ([rng.uniform(-0.3, 0.3) for _ in range(3)] for _ in range(3))
            q2 = [q1[i] + p2[i] - p1[i] for i in range(3)] if k % 5 == 0 else [rng.uniform(-0.3, 0.3) for _ in range(3)]
            cases.append(p1 + p2 + [0.05] + q1 + q2 + [0.08] + [0.0] * 3 + LAW)
        hits = 0
        for c, r in zip(cases, run(cases)):
            want = 0.13 - brute(c[0:3], c[3:6], c[7:10], c[10:13])
            self.assertAlmostEqual(r[0], min(want, 0.0) if want <= 0 else want, places=6)
            if want > 1e-6:
                hits += 1
                self.assertAlmostEqual(math.hypot(*r[1:4]), 1.0, places=9)
        self.assertGreater(hits, 100)

    def test_force_pushes_apart_without_a_jump_and_never_pulls(self):
        def case(gap, v):       # crossed at right angles, the first capsule above
            return [-1.0, 0, gap, 1.0, 0, gap, 0.01, 0, -1.0, 0, 0, 1.0, 0, 0.01] + v + LAW
        apart, touch, press, leave, slide = run([
            case(0.021, [0, 0, -0.1]), case(0.02 - 1e-7, [0, 0, -0.1]), case(0.018, [0, 0, 0]),
            case(0.018, [0, 0, 0.2]), case(0.018, [0.05, 0, 0])])
        self.assertEqual(apart[7:], [0.0, 0.0, 0.0])
        self.assertLess(touch[9], 0.02)                       # no kick at first touch
        self.assertAlmostEqual(press[9], 100.0, places=6)     # k * overlap
        self.assertEqual(leave[7:], [0.0, 0.0, 0.0])          # parting fast: no pull
        self.assertAlmostEqual(slide[7], -10.0, places=6)     # friction against the slide
        self.assertAlmostEqual(press[6], 0.009, places=9)     # acts midway through the overlap


if __name__ == "__main__":
    unittest.main()
