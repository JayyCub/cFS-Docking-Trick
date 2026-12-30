# SPDX-License-Identifier: Apache-2.0
"""Command building: golden bytes for every command in the dictionary, and the
checksum and header properties every command packet must have."""

import struct
import unittest

import support  # noqa: F401  (puts ground/ on sys.path)
import mission_db as db

# The bytes each command produced before the ground code was consolidated
# (gnc_cmd.build_ccsds_cmd, ground_console send_cmd, auto_go.send_go,
# simlink_smoke.ccsds_cmd all agreed). A change here changes what goes to the
# spacecraft: update it only together with the flight software.
GOLDEN = {
    "GNC_NOOP": "1893c000000100b5",
    "GNC_RESET_COUNTERS": "1893c000000101b4",
    "GNC_HOLD": "1893c000000102b7",
    "GNC_GO": "1893c000000103b6",
    "GNC_ABORT": "1893c000000104b1",
    "GNC_UNDOCK_ARM": "1893c000000105b0",
    "GNC_UNDOCK": "1893c000000106b3",
    "SC_START_RTS_FDIR_REARM": "18a9c0000005048b04000000",
    "NAV_RESET_FILTER": "18d0c000000102f4",
    "EVS_GNC_DEBUG_ON": "1801c00000170561474e435f415050000000000000000000000000000100",
    "EVS_GNC_DEBUG_OFF": "1801c00000170662474e435f415050000000000000000000000000000100",
}

# TO_LAB OUTPUT_ENABLE, keyed by destination (whole-packet checksum)
GOLDEN_TO_ENABLE = {
    "192.168.65.254": "1880c000001106ab3139322e3136382e36352e3235340000",
    "127.0.0.1": "1880c0000011069b3132372e302e302e3100000000000000",
}

# Names the console (/cmd) and the CLI (ground/gnc_cmd.py) have always accepted
LEGACY_NAMES = {
    "noop": "GNC_NOOP", "gnc_noop": "GNC_NOOP",
    "reset": "GNC_RESET_COUNTERS", "gnc_reset": "GNC_RESET_COUNTERS",
    "hold": "GNC_HOLD", "gnc_hold": "GNC_HOLD",
    "go": "GNC_GO", "gnc_go": "GNC_GO",
    "abort": "GNC_ABORT", "gnc_abort": "GNC_ABORT",
    "rearm": "SC_START_RTS_FDIR_REARM", "fdir_rearm": "SC_START_RTS_FDIR_REARM",
    "nav-reset": "NAV_RESET_FILTER",
    "trace-on": "EVS_GNC_DEBUG_ON", "trace-off": "EVS_GNC_DEBUG_OFF",
    "to_enable": "TO_ENABLE_OUTPUT",
}


def xor_all(pkt):
    x = 0
    for b in pkt:
        x ^= b
    return x


# Verifies: GND-003 (command golden bytes)
class GoldenBytes(unittest.TestCase):

    def test_every_fixed_command_has_a_golden(self):
        fixed = {c.mnemonic for c in db.COMMANDS if c.payload_fn is None}
        self.assertEqual(fixed, set(GOLDEN))

    def test_golden_bytes(self):
        for name, hexbytes in GOLDEN.items():
            with self.subTest(name):
                self.assertEqual(db.command(name).build().hex(), hexbytes)

    def test_to_enable_golden(self):
        for ip, hexbytes in GOLDEN_TO_ENABLE.items():
            with self.subTest(ip):
                self.assertEqual(db.command("TO_ENABLE_OUTPUT").build(ip).hex(), hexbytes)

    # Verifies: FSW-RCS-007 (command bytes)
    def test_thruster_use_golden(self):
        self.assertEqual(db.command("thruster-out").build(8).hex(), "1899c000000502b108000000")
        self.assertEqual(db.command("thruster-in").build("15").hex(), "1899c000000502b70f010000")
        for bad in (-1, 16, "x", ""):
            with self.assertRaises(ValueError):
                db.command("thruster-out").build(bad)

    # Verifies: FSW-RCS-010 (command bytes)
    def test_isolation_golden(self):
        self.assertEqual(db.command("isolate").build(8).hex(), "1899c000000503b108010000")
        self.assertEqual(db.command("deisolate").build("15").hex(), "1899c000000503b70f000000")
        with self.assertRaises(ValueError):
            db.command("isolate").build(16)

    def test_legacy_names(self):
        for alias, mnemonic in LEGACY_NAMES.items():
            with self.subTest(alias):
                self.assertIs(db.command(alias), db.command(mnemonic))
                self.assertIs(db.command(alias.upper()), db.command(mnemonic))

    def test_unknown_name(self):
        self.assertIsNone(db.command("self_destruct"))

    def test_names_are_unambiguous(self):
        """No name (compared case-insensitively) refers to two different commands."""
        owner = {}
        for c in db.COMMANDS:
            for n in c.names:
                self.assertIs(owner.setdefault(n.lower(), c), c, n)


# Verifies: GND-003 (command packet headers and checksums)
class PacketProperties(unittest.TestCase):

    def packets(self):
        for c in db.COMMANDS:
            yield c, c.build(8 if c.arg else "192.168.65.254" if c.payload_fn else None)

    def test_checksum_covers_whole_packet(self):
        for c, pkt in self.packets():
            with self.subTest(c.mnemonic):
                self.assertEqual(xor_all(pkt), 0xFF)
                self.assertTrue(db.checksum_ok(pkt))
                self.assertEqual(pkt[7], db.checksum(pkt))

    def test_header(self):
        for c, pkt in self.packets():
            with self.subTest(c.mnemonic):
                mid, seq, length, fc = struct.unpack_from(">HHHB", pkt)
                self.assertEqual(mid, c.mid)
                self.assertEqual(mid & 0x1000, 0x1000, "command bit")
                self.assertEqual(seq, 0xC000, "standalone sequence flags, count 0")
                self.assertEqual(length, len(pkt) - 7, "CCSDS length = total - 7")
                self.assertEqual(fc, c.cc & 0x7F)

    def test_corrupted_packet_fails_checksum(self):
        pkt = bytearray(db.command("GNC_GO").build())
        pkt[3] ^= 0x01
        self.assertFalse(db.checksum_ok(bytes(pkt)))

    def test_function_code_is_seven_bits(self):
        self.assertEqual(db.build_cmd(0x1893, 0x83)[6], 0x03)

    def test_to_enable_address_field(self):
        p = db.to_enable_payload("192.168.65.254")
        self.assertEqual(len(p), 16)
        self.assertEqual(p, b"192.168.65.254\x00\x00")
        # longest IPv4 literal fills 15 bytes and keeps its NUL terminator
        self.assertEqual(db.to_enable_payload("255.255.255.255"), b"255.255.255.255\x00")
        self.assertEqual(len(db.to_enable_payload("x" * 40)), 16)

    def test_hazard_classes(self):
        for c in db.COMMANDS:
            self.assertIn(c.hazard, (db.ROUTINE, db.CAUTION, db.CRITICAL))
        self.assertEqual(db.command("GNC_GO").hazard, db.CRITICAL)
        self.assertEqual(db.command("GNC_ABORT").hazard, db.CRITICAL)


if __name__ == "__main__":
    unittest.main()
