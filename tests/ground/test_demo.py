# SPDX-License-Identifier: Apache-2.0
"""The --demo vehicle: every packet it makes decodes cleanly through the
console's own path, the story reaches its states, and commands are counted."""

import os
import sys
import unittest

from support import GROUND

os.environ.setdefault("RPOD_VS_PORT", "1")   # never the real variable server
sys.path.insert(0, str(GROUND))
import console_server as cs  # noqa: E402
import demo_tlm  # noqa: E402
import mission_db as db  # noqa: E402


class Demo(unittest.TestCase):
    def setUp(self):
        self.state = {}
        self.events = []
        self._broadcast = cs._broadcast
        cs._broadcast = lambda t, p: (self.state.update(p) if t == "gnc" else self.events.append(p))
        self._record, cs.RECORD_STATE = cs.RECORD_STATE, False
        with cs._rx_lock:
            cs._rx_stats.update(packets=0, runts=0, decode_errors={})
        self.v = demo_tlm.DemoVehicle(cs.handle_packet)

    def tearDown(self):
        cs._broadcast = self._broadcast
        cs.RECORD_STATE = self._record

    def run_loop(self):
        seen = {"phase": set(), "stale": set(), "ap4": set()}
        for _ in range(demo_tlm.FRAMES):
            self.v.step()
            seen["phase"].add(self.state.get("phase"))
            seen["stale"].add(self.state.get("stale_sec"))
            ap4 = [a for a in self.state.get("fdir", []) if a["ap"] == 4]
            if ap4:
                seen["ap4"].add((ap4[0]["state"], ap4[0]["result"]))
        return seen

    def test_one_loop_decodes_cleanly_and_tells_the_story(self):
        seen = self.run_loop()
        st = cs.rx_stats()
        self.assertEqual((st["runts"], st["decode_errors"]), (0, {}))
        self.assertGreater(st["packets"], demo_tlm.FRAMES)
        self.assertTrue({"CORRECT", "APPROACH", "HOLD", "DOCKED"} <= seen["phase"])
        self.assertTrue({0, 2, 6} <= seen["stale"])                 # stale escalation
        self.assertIn(("ACTIVE", "FAIL"), seen["ap4"])               # overspeed AP fails ...
        self.assertIn(("PASSIVE", "PASS"), seen["ap4"])              # ... and goes passive
        for key in ("rcs", "sim_io", "sc", "hs", "ds", "evs_hk", "to_lab_hk"):
            self.assertIn(key, self.state)
        self.assertTrue(any("LIDAR measurement rejected" in e["msg"] for e in self.events))

    def test_commands_are_counted(self):
        self.v.step()                                   # HK baseline
        self.v.uplink(db.command("GNC_GO").build())
        bad = bytearray(db.command("GNC_NOOP").build())
        bad[7] ^= 0xFF                                  # break the checksum
        self.v.uplink(bytes(bad))
        self.assertEqual(self.v.cmds["gnc"], [4, 1])
        self.v.uplink(db.command("GNC_RESET_COUNTERS").build())
        self.assertEqual(self.v.cmds["gnc"], [0, 0])


if __name__ == "__main__":
    unittest.main()
