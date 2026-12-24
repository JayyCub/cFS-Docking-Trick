#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The Draco thruster model's failure injection (sim/models/rpod/rcs),
compiled by itself: what a thruster's health does to its thrust."""

import math
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODELS = ROOT / "sim/models/rpod"
CXX = shutil.which("g++") or shutil.which("clang++")
# Two thrusters off the centre of mass, dispersions on, one 0.1 s pulse each
# at t = 0. Arguments: the health of thruster 0 before and after t = 0.05, or
# "-" to leave it alone. Prints one line per 5 ms step.
MAIN = r"""
#include "rcs/include/draco_rcs.hh"
#include <cstdio>
#include <cstdlib>
int main(int, char ** argv)
{
    rpod::DracoRcs r;
    r.num_thrusters = 2;
    r.thrust_scale_sigma = 0.02;
    r.misalign_sigma_rad = 0.005;
    r.pos_struct[0][0] = 1.5;
    r.pos_struct[1][1] = -1.5;
    r.initialize();
    r.enabled[1] = std::atoi(argv[3]);
    const double on[RPOD_RCS_MAX_THRUSTERS] = {0.1, 0.1};
    const double com[3] = {0.1, 0.2, -4.0};
    r.command(on, 0.0);
    for(int k = 0; k < 24; ++k)
    {
        const char * h = argv[k < 10 ? 1 : 2];
        if(h[0] != '-' || h[1] != 0) r.health[0] = std::strtod(h, nullptr);
        r.update(0.005 * k, 0.005, com);
        std::printf("%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n",
                    r.level[0], r.level[1], r.force_struct[0], r.force_struct[1], r.force_struct[2],
                    r.torque_struct[0], r.torque_struct[1], r.torque_struct[2], r.mdot_kgs, r.health[0]);
    }
}
"""


# Verifies: SIM-008 (a thruster's thrust follows its injected health)
@unittest.skipUnless(CXX, "no C++ compiler")
class ThrusterHealth(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        src, cls.exe = Path(tmp.name, "t.cc"), Path(tmp.name, "t")
        src.write_text(MAIN)
        subprocess.run([CXX, "-std=c++11", "-O1", "-Wall", "-Wextra", "-I", MODELS, "-o", cls.exe, src,
                        MODELS / "rcs/src/draco_rcs.cc"], check=True)

    def fly(self, before, after=None, other=0):
        """Rows of [level0, level1, force x3, torque x3, flow, health0]; `other`
        enables the second thruster."""
        out = subprocess.run([self.exe, str(before), str(before if after is None else after), str(other)],
                             capture_output=True, text=True, check=True).stdout
        return [[float(x) for x in line.split()] for line in out.splitlines()]

    def test_a_new_thruster_is_healthy_and_flies_exactly_as_at_1(self):
        untouched = self.fly("-", other=1)
        self.assertEqual(untouched, self.fly(1, other=1))
        self.assertEqual(untouched[5][9], 1.0)
        self.assertEqual(untouched[5][0], 1.0)              # full thrust mid-pulse

    def test_reduced_health_scales_force_torque_and_propellant(self):
        full, weak = self.fly(1), self.fly(0.7)
        self.assertGreater(math.hypot(*full[5][2:5]), 350.0)
        for f, w in zip(full, weak):
            for a, b in zip(f[:9], w[:9]):
                self.assertAlmostEqual(b, 0.7 * a, delta=1e-9 * max(1.0, abs(a)))

    def test_only_the_thruster_set_is_affected(self):
        both, one_dead = self.fly(1, other=1), self.fly(0, other=1)
        self.assertEqual([r[1] for r in both], [r[1] for r in one_dead])
        self.assertEqual(one_dead[5][0], 0.0)
        self.assertGreater(one_dead[5][8], 0.0)

    def test_death_and_recovery_take_effect_mid_pulse(self):
        full, dies, recovers = self.fly(1), self.fly(1, 0), self.fly(0, 1)
        self.assertEqual(dies[:10], full[:10])
        self.assertEqual(recovers[10:], full[10:])
        for row in dies[10:] + recovers[:10]:
            self.assertEqual(row[:9], [0.0] * 9)

    def test_values_that_make_no_sense_are_limited(self):
        for value, health in ((1.5, 1.0), (-0.2, 0.0), ("nan", 0.0), ("inf", 0.0), ("-inf", 0.0)):
            with self.subTest(value):
                self.assertEqual(self.fly(value), self.fly(health))


if __name__ == "__main__":
    unittest.main()
