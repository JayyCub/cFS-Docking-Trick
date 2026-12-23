# SPDX-License-Identifier: Apache-2.0
"""Repository rules that keep NASA's code NASA's."""
import configparser
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


class NasaSubmodules(unittest.TestCase):
    # Verifies: FSW-GEN-003
    def test_every_submodule_is_nasa_upstream(self):
        """Every submodule is one of NASA's own repositories, so NASA's code
        can only change by moving to another NASA commit, never by a fork."""
        cfg = configparser.ConfigParser()
        cfg.read(ROOT / ".gitmodules")
        subs = {cfg[s]["path"]: cfg[s]["url"] for s in cfg.sections()}
        self.assertTrue(subs, "no submodules found")
        for path, url in subs.items():
            with self.subTest(path=path):
                self.assertRegex(url, r"^https://github\.com/nasa/[\w.-]+?(\.git)?$")
                self.assertTrue(path.startswith(("fsw/cfe", "fsw/osal", "fsw/psp", "fsw/apps/", "fsw/tools/")))

    # Verifies: FSW-GEN-003
    def test_mission_apps_are_not_submodules(self):
        """The mission's own apps and configuration live in this repository."""
        cfg = configparser.ConfigParser()
        cfg.read(ROOT / ".gitmodules")
        paths = {cfg[s]["path"] for s in cfg.sections()}
        for own in ("fsw/apps/gnc_app", "fsw/apps/nav", "fsw/apps/rcs", "fsw/apps/sim_io", "fsw/rpod_defs"):
            self.assertNotIn(own, paths)
            self.assertTrue((ROOT / own).is_dir())


if __name__ == "__main__":
    unittest.main()
