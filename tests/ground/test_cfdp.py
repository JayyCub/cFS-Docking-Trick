# SPDX-License-Identifier: Apache-2.0
"""The ground CFDP receiver (ground/cfdp.py): class 1 reassembly and
verification against the sender's size and modular checksum."""

import random
import struct
import unittest

import support  # noqa: F401  (puts ground/ on the path)
import cfdp

SC, GROUND = 25, 23


def send(rx, payload, src="/cf/fdr_gnc00000001.dat", dst="fdr_gnc00000001.dat", seq=7, chunk=480,
         drop=(), checksum=None, eid_len=1, tsn_len=1, order=None):
    """Feed rx the PDUs CF would send for payload; returns the Transfer."""
    pdus = [cfdp.encode_pdu(SC, seq, GROUND, cfdp.metadata_data(len(payload), src, dst), eid_len=eid_len,
                            tsn_len=tsn_len)]
    offsets = list(range(0, len(payload), chunk))
    for i, off in enumerate(order(offsets) if order else offsets):
        if i in drop:
            continue
        pdus.append(cfdp.encode_pdu(SC, seq, GROUND, cfdp.file_data(off, payload[off:off + chunk]), file_data=True,
                                    eid_len=eid_len, tsn_len=tsn_len))
    ck = cfdp.modular_checksum(payload) if checksum is None else checksum
    pdus.append(cfdp.encode_pdu(SC, seq, GROUND, cfdp.eof_data(ck, len(payload)), eid_len=eid_len, tsn_len=tsn_len))
    t = None
    for p in pdus:
        t = rx.feed(p) or t
    return t


class ModularChecksum(unittest.TestCase):

    def test_words_are_big_endian_and_summed(self):
        self.assertEqual(cfdp.modular_checksum(b"\x00\x00\x00\x01\x00\x00\x00\x02"), 3)
        self.assertEqual(cfdp.modular_checksum(b"\x01"), 0x01000000)          # a short tail is left-aligned
        self.assertEqual(cfdp.modular_checksum(b"\xff\xff\xff\xff\x00\x00\x00\x02"), 1)   # modulo 2^32

    def test_alignment_follows_the_file_offset(self):
        data = bytes(range(1, 40))
        whole = cfdp.modular_checksum(data)
        parts = (cfdp.modular_checksum(data[:13]) + cfdp.modular_checksum(data[13:], start=13)) & 0xFFFFFFFF
        self.assertEqual(whole, parts)


# Verifies: GND-005, FSW-SVC-003 (CFDP class 1 receiver)
class Receive(unittest.TestCase):

    def setUp(self):
        self.payload = bytes(random.Random(1).randrange(256) for _ in range(5000))

    def test_complete_transfer(self):
        t = send(cfdp.Receiver(GROUND), self.payload)
        ok, why = t.verdict()
        self.assertTrue(ok, why)
        self.assertEqual(t.assemble(), self.payload)
        self.assertEqual((t.src_name, t.dst_name, t.size), ("/cf/fdr_gnc00000001.dat", "fdr_gnc00000001.dat", 5000))

    def test_out_of_order_file_data(self):
        t = send(cfdp.Receiver(GROUND), self.payload, order=lambda offs: list(reversed(offs)))
        self.assertTrue(t.verdict()[0])
        self.assertEqual(t.assemble(), self.payload)

    def test_dropped_pdu_is_a_gap(self):
        t = send(cfdp.Receiver(GROUND), self.payload, drop={2})
        ok, why = t.verdict()
        self.assertFalse(ok)
        self.assertEqual(t.missing(), [(960, 1440)])
        self.assertIn("480 bytes missing", why)

    def test_checksum_mismatch(self):
        t = send(cfdp.Receiver(GROUND), self.payload, checksum=0x12345678)
        ok, why = t.verdict()
        self.assertFalse(ok)
        self.assertIn("sender's 0x12345678", why)

    def test_no_verdict_before_eof(self):
        rx = cfdp.Receiver(GROUND)
        t = rx.feed(cfdp.encode_pdu(SC, 1, GROUND, cfdp.metadata_data(10, "/cf/a", "a")))
        self.assertIsNone(t.verdict()[0])

    def test_sender_cancelled(self):
        rx = cfdp.Receiver(GROUND)
        rx.feed(cfdp.encode_pdu(SC, 1, GROUND, cfdp.metadata_data(4, "/cf/a", "a")))
        t = rx.feed(cfdp.encode_pdu(SC, 1, GROUND, cfdp.eof_data(0, 4, condition=9)))
        ok, why = t.verdict()
        self.assertFalse(ok)
        self.assertIn("condition code 9", why)

    def test_other_destination_ignored(self):
        rx = cfdp.Receiver(GROUND)
        self.assertIsNone(rx.feed(cfdp.encode_pdu(SC, 1, 99, cfdp.metadata_data(4, "/cf/a", "a"))))
        self.assertEqual(rx.transfers, {})

    def test_concurrent_transfers_kept_apart(self):
        rx = cfdp.Receiver(GROUND)
        a = send(rx, self.payload[:1000], src="/cf/a", dst="a", seq=1)
        b = send(rx, self.payload[1000:3000], src="/cf/b", dst="b", seq=2)
        self.assertEqual(a.assemble(), self.payload[:1000])
        self.assertEqual(b.assemble(), self.payload[1000:3000])

    def test_wide_entity_ids_and_sequence_numbers(self):
        t = send(cfdp.Receiver(GROUND), self.payload, eid_len=4, tsn_len=4, seq=0x01020304)
        self.assertTrue(t.verdict()[0])
        self.assertEqual(t.seq, 0x01020304)

    def test_empty_file(self):
        t = send(cfdp.Receiver(GROUND), b"")
        self.assertEqual(t.verdict(), (True, "complete, checksum 0x00000000"))


class Decode(unittest.TestCase):

    def test_crc_trailer_removed(self):
        raw = bytearray(cfdp.encode_pdu(SC, 1, GROUND, cfdp.eof_data(5, 6) + b"\xAA\xBB"))
        raw[0] |= 0x02
        pdu = cfdp.decode_pdu(bytes(raw))
        self.assertEqual(pdu.data, cfdp.eof_data(5, 6))

    def test_rejects_other_versions_and_truncation(self):
        raw = bytearray(cfdp.encode_pdu(SC, 1, GROUND, cfdp.eof_data(0, 0)))
        with self.assertRaises(ValueError):
            cfdp.decode_pdu(bytes(raw[:-1]))
        raw[0] = (raw[0] & 0x1F) | (2 << 5)
        with self.assertRaises(ValueError):
            cfdp.decode_pdu(bytes(raw))

    def test_header_fields(self):
        pdu = cfdp.decode_pdu(cfdp.encode_pdu(SC, 300, GROUND, struct.pack(">I", 0) + b"x", file_data=True,
                                              tsn_len=2))
        self.assertEqual((pdu.file_data, pdu.to_sender, pdu.unacknowledged), (True, False, True))
        self.assertEqual((pdu.src_eid, pdu.seq, pdu.dst_eid), (SC, 300, GROUND))


if __name__ == "__main__":
    unittest.main()
