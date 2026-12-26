# SPDX-License-Identifier: Apache-2.0
"""console_server's telemetry path, driven through handle_packet() with no
sockets: what reaches the page, and what happens to packets that don't decode."""

import os
import struct
import sys
import unittest

from support import GROUND

os.environ.setdefault("RPOD_VS_PORT", "1")   # never the real variable server
sys.path.insert(0, str(GROUND))
import console_server as cs  # noqa: E402
import mission_db as db  # noqa: E402


def tlm(mid: int, payload: bytes) -> bytes:
    """A cFS telemetry packet: 16-byte header (MID, sequence, length, time), then payload."""
    hdr = struct.pack(">HHH", mid, 0xC000, 16 + len(payload) - 7) + bytes(10)
    return hdr + payload


# Verifies: GND-001 (console receive path)
class Rx(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self._broadcast, cs._broadcast = cs._broadcast, lambda t, p: self.sent.append((t, p))
        with cs._rx_lock:
            cs._rx_stats.update(packets=0, runts=0, decode_errors={})

    def tearDown(self):
        cs._broadcast = self._broadcast

    def test_gnc_hk_published_and_stamped(self):
        values = dict.fromkeys(db.GNC_HK.fields, 0)
        values["phase"] = 2
        payload = db.GNC_HK.struct.pack(*values.values())
        cs.handle_packet(tlm(db.GNC_APP_HK_TLM_MID, payload))
        self.assertEqual(len(self.sent), 1)
        event, d = self.sent[0]
        self.assertEqual(event, "gnc")
        self.assertEqual(d["phase"], "APPROACH")
        self.assertTrue(d["last_rx"])
        self.assertIsInstance(d["rx_epoch"], float)

    def test_short_packet_counted_not_published(self):
        cs.handle_packet(tlm(db.GNC_APP_HK_TLM_MID, b"\x01\x02"))
        self.assertEqual(self.sent, [])
        self.assertEqual(cs.rx_stats()["decode_errors"], {"0x0893": 1})

    def test_runt_and_unknown_mid(self):
        cs.handle_packet(b"\x08")
        cs.handle_packet(tlm(0x0999, bytes(8)))
        st = cs.rx_stats()
        self.assertEqual((st["packets"], st["runts"], st["decode_errors"]), (2, 1, {}))
        self.assertEqual(self.sent, [])

    def test_handler_exception_does_not_escape(self):
        def boom(_):
            raise RuntimeError("decoder bug")
        saved = cs._HANDLERS[db.NAV_HK_TLM_MID]
        cs._HANDLERS[db.NAV_HK_TLM_MID] = boom
        try:
            cs.handle_packet(tlm(db.NAV_HK_TLM_MID, bytes(80)))
        finally:
            cs._HANDLERS[db.NAV_HK_TLM_MID] = saved
        self.assertEqual(cs.rx_stats()["decode_errors"], {"0x08D0": 1})



def hk(pkt_def, **values) -> bytes:
    """A whole packet of pkt_def: zeros except the fields given."""
    vals = [values.get(f, zero) for f, zero in zip(pkt_def.fields, pkt_def.struct.unpack(bytes(pkt_def.struct.size)))]
    return tlm(pkt_def.mid, pkt_def.struct.pack(*vals))


class SubsystemViews(unittest.TestCase):
    def setUp(self):
        self.sent = {}
        self._broadcast, cs._broadcast = cs._broadcast, lambda t, p: self.sent.update(p)

    def tearDown(self):
        cs._broadcast = self._broadcast

    def test_rcs_firing_strip(self):
        cs.handle_packet(hk(db.RCS_HK, last_fired_mask=0x8005, saturated_count=3,
                               prop_alert=1, prop_used_kg=12.5, prop_window_kg=9.25, out_of_use_mask=0x0110, weak_mask=0x0100, thrust_pct_T08=3,
                               open_mask=0x0200, isol_mask=0x0201))
        self.assertEqual(self.sent["rcs"]["fired"], [0, 2, 15])
        self.assertEqual(self.sent["rcs"]["saturated_count"], 3)
        self.assertEqual([self.sent["rcs"][k] for k in ("prop_alert", "prop_used_kg", "prop_window_kg")], [1, 12.5, 9.25])
        self.assertEqual(self.sent["rcs"]["out_of_use"], [4, 8])
        self.assertEqual((self.sent["rcs"]["weak"], self.sent["rcs"]["thrust_pct"][7:9]), ([8], [0, 3]))
        self.assertEqual(self.sent["rcs"]["stuck_open"], [9])
        self.assertEqual(self.sent["rcs"]["isolated"], [0, 9])

    def test_sc_rts_bits(self):
        """Bit n-1 of the status bytes is RTS n."""
        cs.handle_packet(hk(db.SC_HK, cmd_ctr=7, rts_executing_bits=0b0010, rts_disabled_bits=0b1001))
        sc = self.sent["sc"]
        self.assertEqual((sc["cmd_count"], sc["rts_executing"], sc["rts_disabled"]), (7, [2], [1, 4]))

    def test_hs_apps_and_cpu(self):
        enables = sum(1 << b for b in db.HS_MONITORED_APPS) & ~(1 << 8)   # LC declared hung
        cs.handle_packet(hk(db.HS_HK, app_mon_enables=enables, util_cpu_avg=1234,
                            util_cpu_peak=db.HS_UTIL_UNAVAILABLE))
        hs = self.sent["hs"]
        self.assertEqual([n for n, alive in hs["apps"].items() if not alive], ["LC"])
        self.assertEqual((hs["cpu_avg_pct"], hs["cpu_peak_pct"]), (12.34, None))

    def test_ds(self):
        cs.handle_packet(hk(db.DS_HK, app_enable_state=1, file_writes=4, filter_tbl_filename=b"/cf/ds_filter_tbl.tbl"))
        ds = self.sent["ds"]
        self.assertEqual((ds["enabled"], ds["file_writes"], ds["filter_tbl"]), (True, 4, "/cf/ds_filter_tbl.tbl"))

    def test_sim_io_and_counters(self):
        cs.handle_packet(hk(db.SIM_IO_HK, rx_good=5, rx_bad_crc=1))
        cs.handle_packet(hk(db.EVS_HK, cmd_count=9))
        cs.handle_packet(hk(db.TO_LAB_HK, cmd_count=2, cmd_err_count=1))
        self.assertEqual((self.sent["sim_io"]["rx_good"], self.sent["sim_io"]["rx_bad_crc"]), (5, 1))
        self.assertEqual(self.sent["evs_hk"], {"cmd_count": 9, "cmd_err_count": 0})
        self.assertEqual(self.sent["to_lab_hk"], {"cmd_count": 2, "cmd_err_count": 1})


if __name__ == "__main__":
    unittest.main()
