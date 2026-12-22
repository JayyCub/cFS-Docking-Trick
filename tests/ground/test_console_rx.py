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


if __name__ == "__main__":
    unittest.main()
