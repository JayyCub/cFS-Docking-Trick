#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Flight software's navigation against simulation truth, from a closed-loop run.

Pairs every NAV_SOLUTION in the flight recorder (DS fdr_gnc files) with the
truth recording at the same simulation time, and reports the error of NAV's
docking-port position (per docking-frame axis) and of its attitude error,
over the cycles where NAV declares relative navigation and attitude valid, up
to first contact. Truth is the sim's RpodTruth (hw.truth.*), which flight
software never sees.

    tools/nav_accuracy.py run_logs/mc_<stamp>                 # every seed_<n>/ of a Monte Carlo
    tools/nav_accuracy.py run_logs/mc_<stamp>/seed_3          # one case
    tools/nav_accuracy.py --fdr <dir with fdr_gnc*.dat> --trk <log_rpod.trk>

A Monte Carlo case builds the ports, the station's reflectors and the LIDAR
slightly off the drawing. Flight software keeps the drawing's values and has no
sensor that could tell it otherwise, so NAV is judged against the port as a
perfect LIDAR would show it to someone holding the drawing. That view is worked
out from truth and the building errors the simulation logged (RPOD_DISPERSIONS),
never from what NAV reported. The attitude error against the real port is printed
too ("real port"); what the building errors do to a docking is judged at contact,
by tools/mc_verify.py. A run with no building errors is judged against plain truth.

Limits (docs/REQUIREMENTS.md FSW-NAV-009), from 60 s after the first LIDAR pose NAV
uses: position 1 cm + 0.3 % of range on each axis, attitude 0.1 deg. A relative
sensor's error grows with range, and what docking needs is centimetres close in.
The pose works within 30 m. Before it has averaged down nothing on board can tell how
the station's port is really aligned, and an unknown angle of up to 0.5 deg (the most
NAV will correct) moves the port sideways by 0.9 % of range: until then position may
be off by 1 cm + 1.2 % of range, and attitude is not judged. Exit status 1 if any case
exceeds the limits or has no valid samples.
"""
import argparse
import json
import math
import re
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ground"))
import mission_db as db  # noqa: E402
from fdr_decode import CFE_FS_HDR_LEN, find_first_packet, packets  # noqa: E402
from trk import read_trk  # noqa: E402

POS_FLOOR_M = 0.01           # position limit per axis: POS_FLOOR_M + POS_PER_RANGE * range
POS_PER_RANGE = 0.003
POS_PER_RANGE_UNALIGNED = 0.012  # until the alignment is known: 0.3 % + 0.5 deg
ATT_LIMIT_DEG = 0.1
SETTLE_S = 60.0              # the alignment counts as known this long after the first LIDAR pose used
CLOSE_RANGE_M = 2.0          # also reported: the worst position error inside this range
VALID = 0x01 | 0x04          # NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID (nav_status.h)
POSE_USED = 0x100            # NAV_STATUS_POSE_USED


MODIFIED_DATA = Path(__file__).resolve().parent.parent / "sim/SIM_rpod/Modified_data"
# Docked, the chaser port's axes are the station port's turned 180 deg about Y
FLIP = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _t(A):
    return [list(r) for r in zip(*A)]


def _apply(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def _rot(v):
    """Rotation matrix of a rotation vector (rad)."""
    a = math.sqrt(sum(x * x for x in v))
    x, y, z = v
    s, c = (math.sin(a) / a, (1.0 - math.cos(a)) / (a * a)) if a > 1e-9 else (1.0, 0.5)
    K = [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]]
    K2 = _mul(K, K)
    return [[(i == j) + s * K[i][j] + c * K2[i][j] for j in range(3)] for i in range(3)]


def _rotvec(R):
    v = [(R[2][1] - R[1][2]) / 2, (R[0][2] - R[2][0]) / 2, (R[1][0] - R[0][1]) / 2]
    s, c = math.sqrt(sum(x * x for x in v)), (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2
    k = math.atan2(s, c) / s if s > 1e-12 else 1.0
    return [k * x for x in v]


# A frame is (T, pos): its axes as columns, and its origin, in the parent's axes.
def _chain(a, b):
    return _mul(a[0], b[0]), [p + q for p, q in zip(_apply(a[0], b[1]), a[1])]


def _inverse(a):
    T = _t(a[0])
    return T, [-x for x in _apply(T, a[1])]


def drawing_view(ports):
    """What the building errors make of the truth, for someone who holds the drawing.

    ports is the "ports" entry of the simulation's RPOD_DISPERSIONS line. Returns a
    function from the true (chaser port position in station-port axes, attitude error
    as a rotation vector) to the same two as a perfect LIDAR shows them. With C, L the
    chaser port and LIDAR in Dragon's axes, I, R the station port and reflectors in the
    station's, b as built and d as drawn, and X the station as seen from Dragon: the
    LIDAR measures Lb^-1 X Rb, which the drawing turns into Cd^-1 (Ld Lb^-1 X Rb Rd^-1) Id."""
    g = {}
    for f in ("geometry.py", "dispersions.py"):
        exec(compile((MODIFIED_DATA / f).read_text(), f, "exec"), g)  # the sim's own input files

    def built(frame, part):
        pos, T = g["_built"](frame[1], frame[0], [x / 1000.0 for x in ports[part]["mm"]], ports[part]["deg"])
        return T, pos

    Cd, Ld = (g["DRAGON_PORT_T"], g["DRAGON_PORT_POS"]), (g["LIDAR_T"], g["LIDAR_POS"])
    Id = (g["ISS_PORT_T"], g["ISS_PORT_POS"])
    Cb, Lb, Ib = built(Cd, "dragon_port"), built(Ld, "lidar"), built(Id, "iss_port")
    near = _chain(_chain(_inverse(Cb), Lb), _chain(_inverse(Ld), Cd))   # drawn chaser port, from the real one
    far = _chain(_inverse(built(Ib, "reflector")), Ib)                  # real station port, from its reflectors

    def view(pos_tp, att):
        T, pos = _chain(_chain(far, (_mul(FLIP, _rot(att)), list(pos_tp))), near)
        return pos, _rotvec(_mul(_t(FLIP), T))
    return view


def building_errors(case_dir):
    """The "ports" building errors a case's simulation log records, or None."""
    for log in sorted(Path(case_dir).glob("*sim.log")):
        m = re.search(r"RPOD_DISPERSIONS seed=\d+ (\{.*\})", log.read_text(errors="replace"))
        if m:
            return json.loads(m.group(1)).get("ports")
    return None


def nav_solutions(fdr_dir):
    """Every NAV_SOLUTION in the directory's fdr_gnc files, as dicts."""
    out = []
    names = db.NAV_SOLUTION.fields
    for f in sorted(Path(fdr_dir).glob("fdr_gnc*.dat")):
        buf = f.read_bytes()
        if len(buf) < CFE_FS_HDR_LEN or buf[:4] != b"cFE1":
            continue
        start = find_first_packet(buf)
        if start is None:
            continue
        for mid, pkt in packets(buf, start):
            body = pkt[db.TLM_HDR_LEN:]
            if mid == db.NAV_SOLUTION_MID and len(body) >= db.NAV_SOLUTION.struct.size:
                out.append(dict(zip(names, db.NAV_SOLUTION.struct.unpack_from(body))))
    return out


def compare(fdr_dir, trk_path, ports=None):  # Verifies: FSW-NAV-009
    """{samples, pos_max[3], pos_rms[3], pos_ratio, close_max, att_max_deg, att_real_deg} over the
    valid cycles before contact; pos_ratio is the largest per-axis error over its
    range-dependent limit (pass <= 1), close_max the largest inside CLOSE_RANGE_M.
    With the building errors in ports, all but att_real_deg are against drawing_view."""
    view = drawing_view(ports) if ports else lambda pos, att: (pos, att)
    d = read_trk(str(trk_path))
    t = d["sys.exec.out.time"]
    index = {round(tk, 3): i for i, tk in enumerate(t)}
    contacts = [c for c in d.get("docking.mech.first_contact_t", []) if c >= 0]
    t_contact = contacts[0] if contacts else math.inf
    err_sq, err_max, att_real, n = [0.0] * 3, [0.0] * 3, 0.0, 0
    att_max = math.nan           # stays so, and fails, if attitude was never judged
    ratio, close_max, t_pose = 0.0, 0.0, None
    for s in nav_solutions(fdr_dir):
        if (s["status"] & VALID) != VALID or s["sim_time"] >= t_contact:
            continue
        i = index.get(round(s["sim_time"], 3))
        if i is None:
            continue
        if t_pose is None and s["status"] & POSE_USED:
            t_pose = s["sim_time"]
        # truth: chaser port relative to the ISS port, in ISS-port axes (TP); the docking
        # frame D is TP turned 180 deg about Y, so x and z change sign
        real = [d["hw.truth.att_err[%d]" % k][i] for k in range(3)]
        tp, te = view([d["hw.truth.cp_pos_tp[%d]" % k][i] for k in range(3)], real)
        truth_d = (-tp[0], tp[1], -tp[2])
        nav_d = (s["port_pos_x"], s["port_pos_y"], s["port_pos_z"])
        rng = math.sqrt(sum(v * v for v in truth_d))
        aligned = t_pose is not None and s["sim_time"] - t_pose >= SETTLE_S
        limit = POS_FLOOR_M + (POS_PER_RANGE if aligned else POS_PER_RANGE_UNALIGNED) * rng
        for k in range(3):
            e = nav_d[k] - truth_d[k]
            err_sq[k] += e * e
            err_max[k] = max(err_max[k], abs(e))
            ratio = max(ratio, abs(e) / limit)
            if rng < CLOSE_RANGE_M:
                close_max = max(close_max, abs(e))
        # attitude error, small rotation vectors in chaser-port (= body) axes: truth's turns
        # the docked attitude into the chaser's, NAV's (AttErr_B) the chaser's into the
        # docked one, so the two are equal and opposite when NAV is right
        ne = (s["atterr_x_rad"], s["atterr_y_rad"], s["atterr_z_rad"])
        if aligned:
            e = math.degrees(math.sqrt(sum((ne[k] + te[k]) ** 2 for k in range(3))))
            att_max = e if math.isnan(att_max) else max(att_max, e)
        att_real = max(att_real, math.degrees(math.sqrt(sum((ne[k] + real[k]) ** 2 for k in range(3)))))
        n += 1
    rms = [math.sqrt(v / n) for v in err_sq] if n else [math.nan] * 3
    return {"samples": n, "pos_max": err_max, "pos_rms": rms, "pos_ratio": ratio,
            "close_max": close_max, "att_max_deg": att_max, "att_real_deg": att_real}


def cases(path):
    p = Path(path)
    seeds = sorted(p.glob("seed_*"), key=lambda q: int(q.name.split("_")[1])) if p.is_dir() else []
    for c in seeds or [p]:
        fdr = next(c.glob("*_fdr"), None)
        trk = c / "log_rpod.trk"
        if fdr is not None and trk.exists():
            yield c.name, fdr, trk


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("run", nargs="?", help="a Monte Carlo directory, or one seed_<n>/ case")
    ap.add_argument("--fdr", help="directory holding fdr_gnc*.dat")
    ap.add_argument("--trk", help="the run's truth recording")
    a = ap.parse_args()
    if a.fdr and a.trk:
        runs = [("run", Path(a.fdr), Path(a.trk), building_errors(Path(a.trk).parent))]
    elif a.run:
        runs = [(*c, building_errors(c[2].parent)) for c in cases(a.run)]
    else:
        ap.error("give a run directory, or --fdr and --trk")
    if not runs:
        ap.error("no case with a flight recorder directory and log_rpod.trk found")
    worst, bad = [0.0, 0.0, 0.0], 0
    worst_att = worst_real = worst_ratio = worst_close = 0.0
    print(f"{'case':<10} {'samples':>7}  {'max |err| x y z (cm)':>23}  {'rms x y z (cm)':>20}"
          f"  {'/limit':>6}  {'<2 m (cm)':>9}  {'att (deg)':>9}  {'real port':>9}")
    for name, fdr, trk, ports in runs:
        r = compare(fdr, trk, ports)
        ok = r["samples"] > 0 and r["pos_ratio"] <= 1.0 and r["att_max_deg"] <= ATT_LIMIT_DEG
        bad += not ok
        worst = [max(w, e) for w, e in zip(worst, r["pos_max"])]
        worst_att = max(worst_att, r["att_max_deg"])
        worst_real = max(worst_real, r["att_real_deg"])
        worst_ratio = max(worst_ratio, r["pos_ratio"])
        worst_close = max(worst_close, r["close_max"])
        print(f"{name:<10} {r['samples']:>7}  " + " ".join(f"{100 * e:7.2f}" for e in r["pos_max"])
              + "  " + " ".join(f"{100 * e:6.2f}" for e in r["pos_rms"])
              + f"  {r['pos_ratio']:6.2f}  {100 * r['close_max']:9.2f}  {r['att_max_deg']:9.3f}  {r['att_real_deg']:9.3f}"
              + ("" if ok else "  FAIL"))
    print(f"\nworst over {len(runs)} case(s): {', '.join(f'{100 * w:.2f}' for w in worst)} cm per axis, "
          f"{worst_ratio:.2f} of the limit ({100 * POS_FLOOR_M:.0f} cm + {100 * POS_PER_RANGE:.1f} % of range once aligned), "
          f"{100 * worst_close:.2f} cm inside {CLOSE_RANGE_M:.0f} m; attitude {worst_att:.3f} deg "
          f"(limit {ATT_LIMIT_DEG}; {worst_real:.3f} against the real port): " + ("PASS" if not bad else f"{bad} case(s) FAIL"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
