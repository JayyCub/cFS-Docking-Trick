# SPDX-License-Identifier: Apache-2.0
"""tools/nav_accuracy.py: the port as someone holding the drawing sees it."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import nav_accuracy as na  # noqa: E402

PARTS = ("dragon_port", "iss_port", "reflector", "lidar")
POS, ATT = (0.3, -0.2, 20.0), (0.02, -0.01, 0.03)


def ports(**errors):
    """Building errors, zero but for the parts given as (mm, deg)."""
    return {p: dict(zip(("mm", "deg"), errors.get(p, ([0, 0, 0], [0, 0, 0])))) for p in PARTS}


class DrawingView(unittest.TestCase):
    def near(self, got, want, tol):
        for g, w in zip(got, want):
            self.assertAlmostEqual(g, w, delta=tol)

    def test_perfect_hardware_shows_the_truth(self):
        pos, att = na.drawing_view(ports())(POS, ATT)
        self.near(pos, POS, 1e-9)
        self.near(att, ATT, 1e-9)

    def test_an_error_of_the_whole_station_port_is_seen(self):
        """The reflectors are surveyed against the port, so the LIDAR sees the port move with them."""
        pos, att = na.drawing_view(ports(iss_port=([10, -5, 3], [0.1, 0.2, -0.1])))(POS, ATT)
        self.near(pos, POS, 1e-9)
        self.near(att, ATT, 1e-9)

    def test_a_reflector_shift_moves_the_port_the_other_way(self):
        pos, att = na.drawing_view(ports(reflector=([10, 0, 0], [0, 0, 0])))(POS, ATT)
        self.near(pos, (POS[0] - 0.010, POS[1], POS[2]), 1e-9)
        self.near(att, ATT, 1e-9)

    def test_a_tilted_lidar_swings_the_attitude_and_not_the_position_it_is_mounted_at(self):
        """LIDAR and port share a place on Dragon: tilted, it reads as Dragon tilted the same way about the port."""
        pos, att = na.drawing_view(ports(lidar=([0, 0, 0], [0.1, 0, 0])))(POS, (0.0, 0.0, 0.0))
        self.near(pos, POS, 1e-6)
        self.near([math.degrees(a) for a in att], (0.1, 0, 0), 1e-6)

    def test_dragons_port_turned_on_its_mount_is_not_seen(self):
        """Dragon's port turned by +0.1 deg: the drawing's port is 0.1 deg behind the real one."""
        _, att = na.drawing_view(ports(dragon_port=([0, 0, 0], [0, 0.1, 0])))(POS, (0.0, 0.0, 0.0))
        self.near([math.degrees(a) for a in att], (0, -0.1, 0), 1e-6)

    def test_rotation_vector_round_trip(self):
        self.near(na._rotvec(na._rot([0.3, -0.5, 0.2])), [0.3, -0.5, 0.2], 1e-12)


if __name__ == "__main__":
    unittest.main()
