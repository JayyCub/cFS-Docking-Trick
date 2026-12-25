# SPDX-License-Identifier: Apache-2.0
"""Telemetry decoders: pack known values with struct, decode them back, both
through the mission database and through the console's view of them."""

import math
import struct
import unittest

import support  # noqa: F401
import mission_db as db
import console_server as cs


def tlm_packet(mid, payload, seq=0):
    """A telemetry packet as cFS puts it on the wire: primary header, 6-byte
    time, 4 spare bytes, payload."""
    length = db.TLM_HDR_LEN + len(payload) - 7
    return struct.pack(">HHH", mid, 0xC000 | seq, length) + struct.pack(">IH", 1234, 0x8000) + bytes(4) + payload


def sample_values(pkt):
    """Distinct, exactly representable values for every field of a packet."""
    vals = []
    unpacked = pkt.struct.unpack(bytes(pkt.struct.size))
    for i, zero in enumerate(unpacked):
        if isinstance(zero, bytes):
            vals.append(b"X" * len(zero))
        elif isinstance(zero, float):
            vals.append(float(i) + 0.5)
        else:
            vals.append(i + 1)
    return vals


# Verifies: GND-001 (telemetry decode round trips)
class RoundTrip(unittest.TestCase):

    def test_every_packet(self):
        for pkt_def in db.PACKETS:
            with self.subTest(pkt_def.name):
                vals = sample_values(pkt_def)
                raw = tlm_packet(pkt_def.mid, pkt_def.struct.pack(*vals))
                self.assertEqual(len(raw), pkt_def.size)
                self.assertEqual(db.packet_mid(raw), pkt_def.mid)
                self.assertEqual(pkt_def.decode(raw), dict(zip(pkt_def.fields, vals)))

    def test_pack(self):
        """TlmPacket.pack() builds what tlm_packet() does (time aside), and
        decodes back; fields not given are zero."""
        for pkt_def in db.PACKETS:
            with self.subTest(pkt_def.name):
                values = dict(zip(pkt_def.fields, sample_values(pkt_def)))
                raw = pkt_def.pack(values, seq=5)
                self.assertEqual(raw[:6], tlm_packet(pkt_def.mid, pkt_def.struct.pack(*values.values()), seq=5)[:6])
                self.assertEqual(pkt_def.decode(raw), values)
        self.assertEqual(db.GNC_HK.decode(db.GNC_HK.pack(phase=3))["cmd_count"], 0)
        with self.assertRaises(KeyError):
            db.GNC_HK.pack(no_such_field=1)

    def test_lc_ap_results(self):
        """lc_ap_results() packs what the console's LC view unpacks."""
        aps = {0: (1, 0), 1: (1, 1), 2: (2, 1), 3: (3, 3), 4: (1, 2), 5: (0, 0), 6: (2, 1), 7: (1, 1)}
        d = cs._decode_lc_hk(db.LC_HK.pack(lc_state=1, ap_results=db.lc_ap_results(aps)))
        self.assertEqual([(a["state"], a["result"]) for a in d["fdir"]],
                         [(db.LC_AP_STATES[st], db.LC_AP_RESULTS[r]) for st, r in aps.values()])

    def test_short_packet(self):
        for pkt_def in db.PACKETS:
            with self.subTest(pkt_def.name):
                self.assertIsNone(pkt_def.decode(bytes(pkt_def.size - 1)))

    def test_packets_by_mid(self):
        for pkt_def in db.PACKETS:
            self.assertIs(db.PACKETS_BY_MID[pkt_def.mid], pkt_def)
        self.assertEqual(db.packet_mid(b"\x08"), 0)


class ConsoleViews(unittest.TestCase):

    def test_gnc_hk(self):
        payload = db.GNC_HK.struct.pack(7, 1, 500, 501, 2, 0x41, 0, 3)
        d = cs._decode_gnc_hk(tlm_packet(db.GNC_APP_HK_TLM_MID, payload))
        self.assertEqual(d["phase"], "APPROACH")
        self.assertEqual(d["cmd_cnt"], 7)
        self.assertEqual(d["cmd_err"], 1)
        self.assertEqual(d["stale_sec"], 3)
        self.assertEqual(d["flags"], ["ABORT_LATCH", "LINK_UP"])

    def test_unknown_phase(self):
        payload = db.GNC_HK.struct.pack(0, 0, 0, 0, 9, 0, 0, 0)
        self.assertEqual(cs._decode_gnc_hk(tlm_packet(db.GNC_APP_HK_TLM_MID, payload))["phase"], "UNK(9)")

    def test_gnc_state(self):
        vals = sample_values(db.GNC_STATE)
        vals[2] = 3     # phase
        raw = tlm_packet(db.GNC_APP_STATE_TLM_MID, db.GNC_STATE.struct.pack(*vals))
        d = cs._decode_gnc_state(raw)
        self.assertEqual(d["phase"], 3)
        self.assertEqual(d["sim_time"], vals[0])
        self.assertEqual(d["cam_dv_ms"], vals[-3])
        self.assertEqual(d["nav_lost_streak"], vals[-2])

    def test_nav_hk(self):
        status = 0x01 | 0x04 | 0x80 | 0x1000
        vals = [1, 0, 99, 40, 2, 5, 1, 0, status, 1.5, 0.25, 0.125, 0.0625,
                1e-5, -2e-5, 3e-5, 1e-4, -1e-4, 2e-4, 6]
        raw = tlm_packet(db.NAV_HK_TLM_MID, db.NAV_HK.struct.pack(*vals))
        d = cs._decode_nav_hk(raw)
        self.assertTrue(d["nav_relnav"])
        self.assertTrue(d["nav_att"])
        self.assertTrue(d["nav_st"])
        self.assertFalse(d["nav_filter"])
        self.assertFalse(d["nav_pose"])
        self.assertTrue(d["nav_cam"])
        self.assertFalse(d["nav_lidar"])
        self.assertIn("RELNAV", d["nav_status"])   # run.sh's NAV-valid check greps for it
        self.assertEqual(d["nav_rps"], [40, 2, 5])
        self.assertEqual(d["nav_att_rej"], 6)
        self.assertEqual(d["nav_sigma"], [0.25, 0.125])
        self.assertTrue(math.isclose(d["nav_gyro_bias"][1], -2e-5, rel_tol=1e-6))

    def test_lc_hk_nibbles(self):
        # AP n uses the low nibble of byte n//2 when even, the high nibble when odd;
        # in a nibble, bits 0-1 are the result and bits 2-3 the state.
        ap = bytearray(db.LC_AP_RESULT_BYTES)
        ap[0] = (1 << 2 | 0) | (1 << 2 | 1) << 4        # AP0 ACTIVE/PASS, AP1 ACTIVE/FAIL
        ap[1] = (2 << 2 | 1) | (3 << 2 | 3) << 4        # AP2 PASSIVE/FAIL, AP3 DISABLED/STALE
        ap[2] = (1 << 2 | 2) | (0 << 2 | 0) << 4        # AP4 ACTIVE/ERROR, AP5 UNUSED/PASS
        ap[3] = (2 << 2 | 1) | (1 << 2 | 1) << 4        # AP6 PASSIVE/FAIL (monitor only), AP7 ACTIVE/FAIL
        payload = struct.pack("<BBBB", 3, 0, 1, 0) + bytes(db.LC_WP_RESULT_BYTES) + bytes(ap) + bytes(20)
        d = cs._decode_lc_hk(tlm_packet(db.LC_HK_TLM_MID, payload))
        self.assertEqual(d["lc_state"], "ACTIVE")
        got = [(a["ap"], a["state"], a["result"]) for a in d["fdir"]]
        self.assertEqual(got, [(0, "ACTIVE", "PASS"), (1, "ACTIVE", "FAIL"), (2, "PASSIVE", "FAIL"),
                               (3, "DISABLED", "STALE"), (4, "ACTIVE", "ERROR"), (5, "UNUSED", "PASS"),
                               (6, "PASSIVE", "FAIL"), (7, "ACTIVE", "FAIL")])
        self.assertEqual([a["monitor"] for a in d["fdir"]], [False] * 6 + [True, False])
        self.assertEqual([a["label"] for a in d["fdir"]], list(db.FDIR_APS.values()))

    def test_evs_long(self):
        payload = struct.pack("<20sHHII122s", b"GNC_APP", 42, 4, 66, 1, "Phase -> HOLD ✓".encode())
        d = cs._decode_evs_long(tlm_packet(db.CFE_EVS_LONG_EVENT_MID, payload))
        self.assertEqual(d, {"app": "GNC_APP", "id": 42, "type": "CRIT", "msg": "Phase -> HOLD ✓"})


if __name__ == "__main__":
    unittest.main()
