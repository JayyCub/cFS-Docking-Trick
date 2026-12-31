# SPDX-License-Identifier: Apache-2.0
"""tools/make_replay.py on a small synthetic recording: the values it derives,
what it leaves out, and the static site it assembles."""

import contextlib
import io
import json
import math
import re
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "ground"))
import make_replay  # noqa: E402
import mission_db as db  # noqa: E402
import viewer_bridge  # noqa: E402

G = viewer_bridge.geometry()
SETTINGS = make_replay.sim_settings()
CM = [0.0, 0.0, -4.0]
IDENTITY = [0.0, 0.0, 0.0, 1.0]
CP = [0.1, -0.2, 3.0]
# STOWED, then one record each of CONTACT and SOFT CAPTURE, RETRACTING from
# t = 0.6, HARD MATED from t = 30
TIMES = [0.0, 0.2, 0.4, 0.6, 20.0, 30.0, 40.0, 200.0]
MODES = [0, 1, 2, 3, 3, 4, 4, 4]


def recording(**changes):
    """{channel: column}, as read_trk returns."""
    n = len(TIMES)
    data = {"sys.exec.out.time": TIMES, "docking.mech.mode": MODES,
            "docking.mech.hard_mate_t": [-1.0] * 5 + [30.0] * 3,
            "docking.mech.mate_axial_m": [0.0] * n, "docking.mech.mate_lateral_m": [0.0] * n,
            "docking.mech.mate_angle_rad": [0.0] * n,
            "hw.truth.axial_m": [CP[2]] * n, "hw.truth.mean_motion": [float("nan")] + [0.0011] * (n - 1),
            "hw.simlink.seq": [int(round(t / 0.2)) + 1 for t in TIMES]}
    for name, value in (("hw.truth.chaser_cm_L", [20.0, 1.0, 2.0]), ("hw.truth.cp_pos_tp", CP),
                        ("dragon.dyn_body.mass.composite_properties.position", CM),
                        ("hw.truth.q_L_B", IDENTITY), ("hw.truth.q_L_T", IDENTITY)):
        for i, v in enumerate(value):
            data["%s[%d]" % (name, i)] = [v] * n
    for i, v in enumerate([6.8e6, 0.0, 0.0]):
        data["iss.dyn_body.composite_body.state.trans.position[%d]" % i] = [v] * n
    data["iss.dyn_body.composite_body.state.trans.position[1]"] = [7660.0 * t for t in TIMES]
    data.update(changes)
    return data


def write_trk(path, data):
    n = len(data["sys.exec.out.time"])
    out = bytearray(b"Trick-10-L") + struct.pack("<i", len(data))
    fmt = ""
    for name, col in data.items():
        integral = all(isinstance(v, int) for v in col)
        out += struct.pack("<i", len(name)) + name.encode() + struct.pack("<i", 2) + b"--"
        out += struct.pack("<ii", 6 if integral else 11, 4 if integral else 8)
        fmt += "i" if integral else "d"
    for k in range(n):
        out += struct.pack("<" + fmt, *(col[k] for col in data.values()))
    path.write_bytes(bytes(out))


def write_fdr(path, commands):
    """A DS recorder file holding one THRUSTER_CMD per (seq, on-times)."""
    buf = bytearray(b"cFE1".ljust(64, b"\0"))
    for seq, on in commands:
        body = db.THRUSTER_CMD.struct.pack(seq, 0, len(on), 2, *on, 0, 0, *([0.0] * 6))
        head = struct.pack(">HHH", db.SIM_IO_THRUSTER_CMD_MID, 0xC000, db.TLM_HDR_LEN + len(body) - 7)
        buf += head.ljust(db.TLM_HDR_LEN, b"\0") + body
    path.write_bytes(bytes(buf))


def build(data=None, **kw):
    kw.setdefault("tail_s", None)
    return make_replay.build_replay(data or recording(), G, SETTINGS, **kw)


class Messages(unittest.TestCase):
    def test_recorded_values_go_through_the_viewer_bridge(self):
        t, f = build()
        self.assertEqual(t, TIMES)
        self.assertEqual(f["axial"], [3.0] * len(TIMES))
        self.assertEqual(f["mech"], MODES)
        self.assertEqual(f["n"][:2], [None, 0.0011])        # not a number -> null, as live
        self.assertLessEqual(set(f), set(make_replay.FIELDS))

    def test_what_is_not_recorded_is_absent(self):
        _, f = build()
        for key in ("ring_disp", "ring_tilt", "rcs", "prop", "st_head", "rtt"):
            self.assertNotIn(key, f)

    def test_vehicle_origins(self):
        _, f = build()
        self.assertEqual(f["dragon_p"][0], [20.0, 1.0, 6.0])        # CoM less the CoM's offset
        T, port = G["ISS_PORT_T"], G["ISS_PORT_POS"]
        # both attitudes are identity: Dragon's port is at ISS port + T * cp_pos_tp
        for i in range(3):
            dragon_port = f["dragon_p"][0][i] + G["DRAGON_PORT_POS"][i]
            iss_port = f["iss_p"][0][i] + port[i]
            self.assertAlmostEqual(dragon_port - iss_port, sum(T[i][k] * CP[k] for k in range(3)), places=4)

    def test_origins_turn_with_the_vehicles(self):
        half = math.sqrt(0.5)
        yaw90 = [0.0, 0.0, half, half]
        for got, want in zip(make_replay.rotate(yaw90, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]):
            self.assertAlmostEqual(got, want)

    def test_ring_extension_and_latches_follow_the_mechanism(self):
        _, f = build()
        full = G["RING_EXTEND"]
        moving = 20.0 - 0.6 - SETTINGS["gain_ramp_s"]
        self.assertEqual(f["extend"][:4], [full] * 4)       # the gains ramp before the ring moves
        self.assertAlmostEqual(f["extend"][4], full - SETTINGS["retract_rate_mps"] * moving, places=4)
        self.assertEqual(f["extend"][5:], [0.0] * 3)
        on, off = [1, 1, 1], [0, 0, 0]
        self.assertEqual(f["latched"], [off, None, on, on, on, off, off, off])

    def test_sun(self):
        # the March equinox: the Sun is along the inertial X axis
        x = make_replay.sun_inertial(make_replay.datetime.datetime(2026, 3, 20, 14, 46))
        self.assertGreater(x[0], 0.9999)
        _, f = build()
        for sun in f["sun"]:
            self.assertAlmostEqual(math.hypot(*sun), 1.0, places=4)
        # position +X, velocity +Y: LVLH nadir is inertial -X
        down = make_replay.lvlh_from_inertial([7e6, 0, 0], [0, 7e3, 0], [-1, 0, 0])
        self.assertEqual([round(v, 9) for v in down], [0.0, 0.0, 1.0])

    def test_plumes_are_the_mean_commanded_duty(self):
        on = [0.0] * db.N_THRUSTERS
        half, full = list(on), list(on)
        half[4], full[4] = 0.1, 0.2
        _, f = build(cmds={1: half, 2: full}, rate_hz=2.5)  # seq 1 and 2 share the first sample
        self.assertAlmostEqual(f["rcs"][0][4], 0.75)
        self.assertEqual(f["rcs"][0][0], 0.0)
        self.assertIsNone(f["rcs"][-1])                     # no command recorded there

    def test_plumes_shrink_with_the_recorded_health(self):
        on = [0.2] * db.N_THRUSTERS
        n = len(TIMES)
        changes = {"hw.rcs.health[%d]" % i: [1.0] * n for i in range(db.N_THRUSTERS)}
        healthy = build(recording(**changes), cmds={1: on, 2: on})[1]
        self.assertEqual(healthy, build(cmds={1: on, 2: on})[1])        # as without the channel
        self.assertNotIn("rcs_health", healthy)
        changes["hw.rcs.health[4]"] = [1.0, 0.0] + [0.0] * (n - 2)
        changes["hw.rcs.health[9]"] = [0.7] * n
        f = build(recording(**changes), cmds={1: on, 2: on}, rate_hz=2.5)[1]     # seq 1 and 2 share a sample
        self.assertEqual([f["rcs"][0][i] for i in (4, 9, 5)], [0.5, 0.7, 1.0])
        self.assertEqual((f["rcs_health"][0][4], f["rcs_health"][1][4], f["rcs_health"][1][9]), (1.0, 0.0, 0.7))

    def test_downsampling_and_trimming(self):
        self.assertEqual(build(rate_hz=2.5)[0], [0.0, 0.4, 20.0, 30.0, 40.0, 200.0])
        self.assertEqual(build(tail_s=60.0)[0][-1], 40.0)   # hard mate at 30, so up to 90
        undocked = recording(**{"docking.mech.hard_mate_t": [-1.0] * len(TIMES)})
        self.assertEqual(build(undocked, tail_s=60.0)[0][-1], 200.0)

    def test_missing_channel_is_an_error(self):
        data = recording()
        del data["hw.truth.cp_pos_tp[0]"]
        with self.assertRaisesRegex(ValueError, "cp_pos_tp"):
            build(data)


def run_tool(argv):
    """make_replay.main(argv) without its report on the test output."""
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return make_replay.main(argv)


class Files(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.dir = Path(self.tmp.name)
        self.trk = self.dir / "log_rpod.trk"
        write_trk(self.trk, recording())

    def test_document_finds_the_log_and_recorder_beside_the_recording(self):
        (self.dir / "closed_loop_sim.log").write_text('RPOD_DISPERSIONS seed=7 {"a": 1}\n')
        (self.dir / "closed_loop_fdr").mkdir()
        write_fdr(self.dir / "closed_loop_fdr" / "fdr_gnc00000001.dat", [(1, [0.2] * db.N_THRUSTERS)])
        doc = make_replay.make_replay(self.trk)
        self.assertEqual((doc["format"], doc["version"]), ("rpod-replay", 1))
        self.assertEqual((doc["run"]["seed"], doc["run"]["hard_mate_t"]), (7, 30.0))
        self.assertEqual(doc["phases"]["2"], "APPROACH")
        self.assertEqual(doc["fields"]["rcs"][0], [1.0] * db.N_THRUSTERS)
        self.assertNotIn("rcs", make_replay.make_replay(self.trk, fdr=[])["fields"])

    def test_thruster_commands_read_from_every_packet_version(self):
        on = [0.01 * i for i in range(db.N_THRUSTERS)]
        start = struct.pack("<IIIi%df" % db.N_THRUSTERS, 9, 0, len(on), 2, *on)
        for name, rest in (("SimLink v6", 24), ("v7, mech_cmd", 28), ("v9, isol_mask", 32)):
            with self.subTest(name):
                size = db.TLM_HDR_LEN + len(start) + rest
                head = struct.pack(">HHH", db.SIM_IO_THRUSTER_CMD_MID, 0xC000, size - 7).ljust(db.TLM_HDR_LEN, b"\0")
                path = self.dir / "fdr_gnc.dat"
                path.write_bytes(b"cFE1".ljust(64, b"\0") + head + start + bytes(rest))
                cmds = make_replay.commanded_levels([path])
                self.assertEqual(list(cmds), [9])
                for got, want in zip(cmds[9], on):
                    self.assertAlmostEqual(got, want, places=6)

    def test_site_is_self_contained(self):
        site = self.dir / "site"
        self.assertEqual(run_tool([str(self.trk), "--site", str(site)]), 0)
        for name in ("index.html", "viewer.js", "replay.js", "geometry.json", "replay.json", "assets/iss.glb",
                     "vendor/three/build/three.module.js", "vendor/three/LICENSE", "LICENSE", "NOTICE",
                     "THIRD_PARTY.md"):
            self.assertTrue((site / name).is_file(), name)
        page = (site / "index.html").read_text(encoding="utf-8")
        self.assertIn('<meta name="rpod-replay" content="replay.json">', page)
        self.assertIn("simulation replay", page)
        self.assertNotIn("Console", page)
        # relative URLs only: the site may be served from a sub-path
        self.assertIsNone(re.search(r"""(?:src|href)=["']/""", page))
        self.assertEqual(json.loads((site / "geometry.json").read_text())["RING_EXTEND"], G["RING_EXTEND"])

    def test_bad_input_is_reported(self):
        bad = self.dir / "bad.trk"
        bad.write_bytes(b"not a recording")
        self.assertEqual(run_tool([str(bad), "-o", str(self.dir / "r.json")]), 1)
        with self.assertRaises(SystemExit):
            run_tool([str(self.trk)])


if __name__ == "__main__":
    unittest.main()
