#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The sim's docking interface against the IDSS (IDD Rev F, 3.2.2)."""

import math
import runpy
import unittest
from pathlib import Path

GEOMETRY = Path(__file__).resolve().parents[2] / "sim/SIM_rpod/Modified_data/geometry.py"


def mated(p):
    """A point in Dragon's port frame, in the station's, docked."""
    return (-p[0], p[1], -p[2])


def segment_distance(p, q, n=200):
    """Least distance between two segments, by sampling one of them."""
    (a, b), (c, d) = p, q
    cd = [d[i] - c[i] for i in range(3)]
    best = math.inf
    for k in range(n + 1):
        x = [a[i] + (b[i] - a[i]) * k / n for i in range(3)]
        s = sum((x[i] - c[i]) * cd[i] for i in range(3)) / sum(v * v for v in cd)
        s = min(1.0, max(0.0, s))
        best = min(best, math.dist(x, [c[i] + s * cd[i] for i in range(3)]))
    return best


class DockingInterface(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = runpy.run_path(str(GEOMETRY))

    def segments(self, side):
        segs = self.g["interface_segments"](self.g[side + "_PETALS_DEG"])
        n = self.g["RIM_SEGMENTS"]
        return segs[:n], segs[n:]

    def test_petals_match_the_photographs_and_interleave(self):
        chaser, target = self.g["CHASER_PETALS_DEG"], self.g["TARGET_PETALS_DEG"]
        self.assertEqual(sorted(chaser), [60.0, 180.0, 300.0])
        self.assertEqual(sorted(target), sorted(chaser), "the interface is androgynous")
        gaps = sorted((a + 60.0) % 360.0 for a in target)
        self.assertEqual(sorted((180.0 - a) % 360.0 for a in chaser), gaps)

    def test_latches_are_on_the_petals_and_meet_the_strikers(self):
        g = self.g
        self.assertEqual(g["CHASER_LATCH_DEG"], g["CHASER_PETALS_DEG"])
        self.assertAlmostEqual(g["LATCH_RADIUS"] + g["LATCH_HEIGHT"], g["PETAL_BASE_R"])
        for a, b in zip(g["CHASER_LATCH_DEG"], g["TARGET_STRIKER_DEG"]):
            a, b, r, h = math.radians(a), math.radians(b), g["LATCH_RADIUS"], g["LATCH_HEIGHT"]
            latch = mated((r * math.cos(a), r * math.sin(a), h))
            self.assertLess(math.dist(latch, (r * math.cos(b), r * math.sin(b), -h)), 1e-9)

    def test_contact_capsules_stay_inside_the_real_outline(self):
        g = self.g
        for p0, p1, r in self.segments("CHASER")[1]:
            for p in (p0, p1):
                # the 45 deg face: radius + height = 0.6 m
                out = (math.hypot(p[0], p[1]) + p[2] - g["PETAL_BASE_R"]) / math.sqrt(2.0) + r
                self.assertLessEqual(out, 1e-9)
                self.assertGreater(out, -0.015, "too far inside")
                self.assertLessEqual(p[2] + r, g["PETAL_HEIGHT"] + 1e-9)
                self.assertGreaterEqual(math.hypot(p[0], p[1]) - r, 0.36)

    def test_docked_ports_do_not_touch_except_ring_on_ring(self):
        (rim_c, petals_c), (rim_t, petals_t) = self.segments("CHASER"), self.segments("TARGET")
        gap = math.inf
        for mine, theirs in ((petals_c, petals_t), (petals_c, rim_t), (rim_c, petals_t)):
            for p0, p1, r in mine:
                for q0, q1, s in theirs:
                    gap = min(gap, segment_distance((mated(p0), mated(p1)), (q0, q1)) - r - s)
        self.assertGreater(gap, 0.0, "docked petals overlap the other side")
        self.assertLess(gap, 0.004, "petals fit too loosely to line the ports up")
        for p0, _, r in rim_c:
            self.assertAlmostEqual(p0[2] + r, 0.0)      # the rings meet on the mating plane


if __name__ == "__main__":
    unittest.main()
