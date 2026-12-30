#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The Draco thruster model's failure injection (sim/models/rpod/rcs),
compiled by itself: what a thruster's health does to its thrust."""

import math
import os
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


# One thruster, commanded every 0.2 s with the on-times given. Arguments: opening
# delay, closing delay, stuck open from step 20 to step 60, enabled, on-times.
# ISOL (environment) = "close open stuck": the steps at which the isolation valve
# is told to close and to open again, and whether it is jammed.
VALVE_MAIN = r"""
#include "rcs/include/draco_rcs.hh"
#include <cstdio>
#include <cstdlib>
int main(int argc, char ** argv)
{
    rpod::DracoRcs r;
    r.num_thrusters = 1;
    r.initialize();
    r.open_delay_s[0] = std::strtod(argv[1], nullptr);
    r.close_delay_s[0] = std::strtod(argv[2], nullptr);
    r.enabled[0] = std::atoi(argv[4]);
    int shut = -1, reopen = -1;
    if(const char * e = std::getenv("ISOL")) std::sscanf(e, "%d %d %d", &shut, &reopen, &r.isol_stuck[0]);
    const double com[3] = {0.0, 0.0, 0.0};
    for(int k = 0; k < 40 * (argc - 5) + 40; ++k)
    {
        if(k % 40 == 0 && k / 40 < argc - 5)
        {
            const double on[RPOD_RCS_MAX_THRUSTERS] = {std::strtod(argv[5 + k / 40], nullptr)};
            r.command(on, 0.005 * k);
        }
        if(k == shut) r.isolate(1u, 0.005 * k);
        if(k == reopen) r.isolate(0u, 0.005 * k);
        r.stuck_open[0] = std::atoi(argv[3]) && k >= 20 && k < 60;
        r.update(0.005 * k, 0.005, com);
        std::printf("%.17g %.17g\n", r.level[0], r.prop_used_kg);
    }
    std::printf("%.17g %.17g\n", r.open_delay_s[0], r.close_delay_s[0]);
}
"""


# Verifies: SIM-009 (stuck-open thrusters and slow valves)
@unittest.skipUnless(CXX, "no C++ compiler")
class ValveFaults(unittest.TestCase):
    STEP = 0.005

    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        src, cls.exe = Path(tmp.name, "v.cc"), Path(tmp.name, "v")
        src.write_text(VALVE_MAIN)
        subprocess.run([CXX, "-std=c++11", "-O1", "-Wall", "-Wextra", "-I", MODELS, "-o", cls.exe, src,
                        MODELS / "rcs/src/draco_rcs.cc"], check=True)

    def fly(self, *on, opening=0, closing=0, stuck=0, enabled=1, isol=None):
        """(level each 5 ms step, propellant used, the delays as limited)"""
        rows = [[float(x) for x in line.split()] for line in subprocess.run(
            [self.exe, *map(str, (opening, closing, stuck, enabled, *on))],
            capture_output=True, text=True, check=True,
            env=dict(os.environ, ISOL=isol) if isol else None).stdout.splitlines()]
        return [r[0] for r in rows[:-1]], rows[-2][1], rows[-1]

    def seconds(self, levels):
        return sum(levels) * self.STEP

    def test_a_late_opening_shortens_the_pulse_and_moves_it(self):
        good, late = self.fly(0.1)[0], self.fly(0.1, opening=0.05)[0]
        self.assertEqual(late[:10], [0.0] * 10)
        self.assertAlmostEqual(self.seconds(good) - self.seconds(late), 0.05, places=9)

    def test_a_late_closing_lengthens_the_pulse(self):
        good, late = self.fly(0.1)[0], self.fly(0.1, closing=0.03)[0]
        self.assertEqual(late[:20], good[:20])
        self.assertAlmostEqual(self.seconds(late) - self.seconds(good), 0.03, places=9)

    def test_equal_delays_only_move_the_pulse(self):
        good, late = self.fly(0.1, 0.05)[0], self.fly(0.1, 0.05, opening=0.05, closing=0.05)[0]
        for a, b in zip(good, late[10:]):
            self.assertAlmostEqual(a, b, places=9)

    def test_a_pulse_too_short_for_the_valve_never_fires(self):
        self.assertEqual(self.seconds(self.fly(0.02, opening=0.05)[0]), 0.0)

    def test_a_valve_still_open_at_the_next_command_stays_open(self):
        levels = self.fly(0.2, 0.1, closing=0.05)[0]
        self.assertEqual(levels[1:60], [1.0] * 59)
        self.assertEqual(levels[72:], [0.0] * len(levels[72:]))

    def test_a_pulse_in_progress_is_not_lost_when_the_next_is_commanded(self):
        # 0.15 s commanded, 0.1 s late: still firing when the second command comes
        good = self.seconds(self.fly(0.15, 0.05)[0])
        late = self.seconds(self.fly(0.15, 0.05, opening=0.1, closing=0.1)[0])
        self.assertAlmostEqual(good, late, places=9)

    def test_stuck_open_fires_uncommanded_and_burns_propellant(self):
        levels, prop, _ = self.fly(0, stuck=1)
        self.assertEqual(levels, [0.0] * 20 + [1.0] * 40 + [0.0] * 20)
        self.assertAlmostEqual(prop, 400.0 * 0.2 / (300.0 * 9.80665), places=9)

    def test_a_disabled_thruster_cannot_stick_open(self):
        self.assertEqual(self.seconds(self.fly(0.1, stuck=1, enabled=0)[0]), 0.0)

    # Verifies: SIM-013 (the four below)
    def test_the_isolation_valve_stops_a_stuck_open_thruster(self):
        """Told at step 30, shut 0.05 s later; no more propellant after that."""
        levels, prop, _ = self.fly(0, stuck=1, isol="30 -1 0")
        self.assertEqual(levels, [0.0] * 20 + [1.0] * 20 + [0.0] * 40)
        self.assertAlmostEqual(prop, 400.0 * 0.1 / (300.0 * 9.80665), places=9)

    def test_an_isolated_thruster_ignores_its_commands(self):
        self.assertEqual(self.seconds(self.fly(0, 0.1, 0.1, isol="0 -1 0")[0]), 0.0)

    def test_the_isolation_valve_opens_again(self):
        levels = self.fly(0, stuck=1, isol="22 40 0")[0]
        self.assertEqual(levels, [0.0] * 20 + [1.0] * 12 + [0.0] * 18 + [1.0] * 10 + [0.0] * 20)

    def test_a_jammed_isolation_valve_does_not_move(self):
        self.assertEqual(self.fly(0, stuck=1, isol="30 -1 1"), self.fly(0, stuck=1))

    def test_delays_that_make_no_sense_are_limited(self):
        for value, limited in ((-1, 0.0), (5, 0.1), ("nan", 0.0), ("inf", 0.0)):
            with self.subTest(value):
                self.assertEqual(self.fly(0.1, opening=value, closing=value)[2], [limited, limited])


if __name__ == "__main__":
    unittest.main()
