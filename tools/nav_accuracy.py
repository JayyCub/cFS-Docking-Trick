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

Limits (docs/REQUIREMENTS.md FSW-NAV-009): position 1 cm + 0.3 % of range on each
axis, attitude 0.1 deg. A relative sensor's error grows with range, and what
docking needs is centimetres close in. Exit status 1 if any case exceeds them
or has no valid samples.
"""
import argparse
import math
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
ATT_LIMIT_DEG = 0.1
CLOSE_RANGE_M = 2.0          # also reported: the worst position error inside this range
VALID = 0x01 | 0x04          # NAV_STATUS_ATT_VALID | NAV_STATUS_RELNAV_VALID (nav_status.h)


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


def compare(fdr_dir, trk_path):  # Verifies: FSW-NAV-009
    """{samples, pos_max[3], pos_rms[3], pos_ratio, close_max, att_max_deg} over the
    valid cycles before contact; pos_ratio is the largest per-axis error over its
    range-dependent limit (pass <= 1), close_max the largest inside CLOSE_RANGE_M."""
    d = read_trk(str(trk_path))
    t = d["sys.exec.out.time"]
    index = {round(tk, 3): i for i, tk in enumerate(t)}
    contacts = [c for c in d.get("docking.mech.first_contact_t", []) if c >= 0]
    t_contact = contacts[0] if contacts else math.inf
    err_sq, err_max, att_max, n = [0.0] * 3, [0.0] * 3, 0.0, 0
    ratio, close_max = 0.0, 0.0
    for s in nav_solutions(fdr_dir):
        if (s["status"] & VALID) != VALID or s["sim_time"] >= t_contact:
            continue
        i = index.get(round(s["sim_time"], 3))
        if i is None:
            continue
        # truth: chaser port relative to the ISS port, in ISS-port axes (TP); the docking
        # frame D is TP turned 180 deg about Y, so x and z change sign
        tp = [d["hw.truth.cp_pos_tp[%d]" % k][i] for k in range(3)]
        truth_d = (-tp[0], tp[1], -tp[2])
        nav_d = (s["port_pos_x"], s["port_pos_y"], s["port_pos_z"])
        rng = math.sqrt(sum(v * v for v in truth_d))
        limit = POS_FLOOR_M + POS_PER_RANGE * rng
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
        te = [d["hw.truth.att_err[%d]" % k][i] for k in range(3)]
        ne = (s["atterr_x_rad"], s["atterr_y_rad"], s["atterr_z_rad"])
        att_max = max(att_max, math.degrees(math.sqrt(sum((ne[k] + te[k]) ** 2 for k in range(3)))))
        n += 1
    rms = [math.sqrt(v / n) for v in err_sq] if n else [math.nan] * 3
    return {"samples": n, "pos_max": err_max, "pos_rms": rms, "pos_ratio": ratio,
            "close_max": close_max, "att_max_deg": att_max}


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
        runs = [("run", Path(a.fdr), Path(a.trk))]
    elif a.run:
        runs = list(cases(a.run))
    else:
        ap.error("give a run directory, or --fdr and --trk")
    if not runs:
        ap.error("no case with a flight recorder directory and log_rpod.trk found")
    worst, bad = [0.0, 0.0, 0.0], 0
    worst_att = worst_ratio = worst_close = 0.0
    print(f"{'case':<10} {'samples':>7}  {'max |err| x y z (cm)':>23}  {'rms x y z (cm)':>20}"
          f"  {'/limit':>6}  {'<2 m (cm)':>9}  {'att (deg)':>9}")
    for name, fdr, trk in runs:
        r = compare(fdr, trk)
        ok = r["samples"] > 0 and r["pos_ratio"] <= 1.0 and r["att_max_deg"] <= ATT_LIMIT_DEG
        bad += not ok
        worst = [max(w, e) for w, e in zip(worst, r["pos_max"])]
        worst_att = max(worst_att, r["att_max_deg"])
        worst_ratio = max(worst_ratio, r["pos_ratio"])
        worst_close = max(worst_close, r["close_max"])
        print(f"{name:<10} {r['samples']:>7}  " + " ".join(f"{100 * e:7.2f}" for e in r["pos_max"])
              + "  " + " ".join(f"{100 * e:6.2f}" for e in r["pos_rms"])
              + f"  {r['pos_ratio']:6.2f}  {100 * r['close_max']:9.2f}  {r['att_max_deg']:9.3f}"
              + ("" if ok else "  FAIL"))
    print(f"\nworst over {len(runs)} case(s): {', '.join(f'{100 * w:.2f}' for w in worst)} cm per axis, "
          f"{worst_ratio:.2f} of the limit ({100 * POS_FLOOR_M:.0f} cm + {100 * POS_PER_RANGE:.1f} % of range), "
          f"{100 * worst_close:.2f} cm inside {CLOSE_RANGE_M:.0f} m; attitude {worst_att:.3f} deg "
          f"(limit {ATT_LIMIT_DEG}): " + ("PASS" if not bad else f"{bad} case(s) FAIL"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
