#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Sim vs flight-software consistency check (read-only, standard library only).

The simulation (sim/SIM_rpod/Modified_data: the "as-built" vehicle) and the
flight software (fsw/apps/*/fsw/tables: the vehicle as FSW believes it to be)
keep deliberately separate copies of the vehicle model. This tool never merges
or edits them. It

  FAILS  on what must agree for the closed loop to be meaningful: thruster
         count, order and enable flags, array sizes on the SimLink, link
         ports, the GNC cycle against FSW's accepted range, the longest valve
         pulse against the cycle, the ISS broadcast period against NAV's
         maximum age;
  REPORTS the deliberate modelling differences (geometry, mass properties,
         sensor noise FSW assumes vs the hardware's) as a table, so drift is
         visible, and the C++ constructor fallbacks that differ from the input
         files (the input files win).

    tools/check_consistency.py            # exit status 1 if a must-match item fails
"""

import argparse
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIM = ROOT / "sim" / "SIM_rpod"
MODELS = ROOT / "sim" / "models" / "rpod"
FSW = ROOT / "fsw" / "apps"

NUM = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"


# ---------------------------------------------------------------------------
# C sources: comments stripped, then designated initializers / #defines by regex
# ---------------------------------------------------------------------------
def c_text(path):
    s = Path(path).read_text(errors="replace")
    s = re.sub(r"/\*.*?\*/", " ", s, flags=re.S)
    return re.sub(r"//[^\n]*", " ", s)


def c_num(tok):
    return float(tok.strip().rstrip("fFuUlL"))


def c_field(text, name):
    """Value of a '.Name = x' or '.Name = {a, b, ...}' designated initializer."""
    m = re.search(r"\.%s\s*=\s*(\{[^{}]*\}|[^,}\n]+)" % re.escape(name), text)
    if not m:
        raise KeyError(name)
    v = m.group(1).strip()
    if v.startswith("{"):
        return [c_num(x) for x in v.strip("{}").split(",") if x.strip()]
    if v.startswith('"'):
        return v.strip('"')
    return c_num(v)


def c_define(text, name):
    m = re.search(r"#\s*define\s+%s\s+\(?(%s)[uUfFlL]*\)?" % (re.escape(name), NUM), text)
    if not m:
        raise KeyError(name)
    return c_num(m.group(1))


def rcs_thrusters(text):
    f = r"\s*" + NUM + r"[fF]?\s*"
    row = r"\{\s*\{(%s),(%s),(%s)\}\s*,\s*\{(%s),(%s),(%s)\}\s*,\s*(\d+)[uU]?\s*\}" % ((f,) * 6)
    out = []
    for m in re.finditer(row, text):
        g = [c_num(x) for x in m.groups()]
        out.append((g[0:3], g[3:6], int(g[6])))
    return out


# ---------------------------------------------------------------------------
# Sim input files: exec'd against recording stand-ins for the Trick objects
# ---------------------------------------------------------------------------
class Rec:
    """Accepts any attribute, item or call the input files make and records
    every assignment under its Trick path (e.g. 'hw.rcs.thrust_N')."""

    def __init__(self, path, log):
        object.__setattr__(self, "_path", path)
        object.__setattr__(self, "_log", log)

    def __getattr__(self, name):
        return Rec("%s.%s" % (self._path, name), self._log)

    def __setattr__(self, name, value):
        self._log["%s.%s" % (self._path, name)] = value

    def __getitem__(self, i):
        return Rec("%s[%s]" % (self._path, i), self._log)

    def __setitem__(self, i, value):
        self._log["%s[%s]" % (self._path, i)] = value

    def __call__(self, *a, **k):
        return Rec(self._path + "()", self._log)


def load_sim():
    log = {}
    ns = {"__name__": "rpod_input"}
    for obj in ("trick", "hw", "docking", "ring", "dynamics", "contact", "iss", "dragon", "prop", "earth",
                "jeod_time", "sun", "moon"):
        ns[obj] = Rec(obj, log)
    for f in ("geometry.py", "time_environment.py", "vehicles.py", "hardware.py", "docking.py"):
        p = SIM / "Modified_data" / f
        exec(compile(p.read_text(), str(p), "exec"), ns)
    return ns, log


# ---------------------------------------------------------------------------
# small math
# ---------------------------------------------------------------------------
def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def norm(a):
    return math.sqrt(sum(x * x for x in a))


def q_from_T(T):
    """Hamilton (x, y, z, w) for T_a_b (same algorithm as rpod_math.hh)."""
    tr = T[0][0] + T[1][1] + T[2][2]
    if tr > 0.0:
        s = 2.0 * math.sqrt(1.0 + tr)
        return [(T[2][1] - T[1][2]) / s, (T[0][2] - T[2][0]) / s, (T[1][0] - T[0][1]) / s, 0.25 * s]
    i = max(range(3), key=lambda k: T[k][k])
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + T[i][i] - T[j][j] - T[k][k])
    q = [0.0] * 4
    q[i] = 0.25 * s
    q[j] = (T[j][i] + T[i][j]) / s
    q[k] = (T[k][i] + T[i][k]) / s
    q[3] = (T[k][j] - T[j][k]) / s
    return q if q[3] >= 0.0 else [-x for x in q]


def q_angle_deg(a, b):
    na, nb = norm(a[:3] + [0.0]) ** 2 + a[3] ** 2, norm(b[:3] + [0.0]) ** 2 + b[3] ** 2
    d = abs(sum(a[i] * b[i] for i in range(4))) / math.sqrt(na * nb)
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def fmt_vec(v, f="%.4g"):
    return "(" + ", ".join(f % x for x in v) + ")"


# ---------------------------------------------------------------------------
fails = []


def must(name, ok, detail):
    print("  %-4s %-34s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok:
        fails.append(name)


def table(title, rows):
    print("\n" + title)
    w = [max(len(str(r[c])) for r in rows) for c in range(len(rows[0]))]
    for k, r in enumerate(rows):
        print("  " + "  ".join(str(r[c]).ljust(w[c]) for c in range(len(r))).rstrip())
        if k == 0:
            print("  " + "  ".join("-" * w[c] for c in range(len(r))))


def ctor_scalars(cc_path, cls):
    """name -> value for the numeric scalars in a constructor's init list."""
    s = c_text(cc_path)
    m = re.search(r"%s::%s\(\)\s*:(.*?)\{" % (cls, cls), s, flags=re.S)
    if not m:
        return {}
    out = {}
    for name, val in re.findall(r"(\w+)\(\s*(%s)\s*\)" % NUM, m.group(1)):
        out[name] = c_num(val)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.parse_args()
    ns, rec = load_sim()
    rcs_c = c_text(FSW / "rcs/fsw/tables/rcs_thr_tbl.c")
    rcs_h = c_text(FSW / "rcs/fsw/inc/rcs_tbl.h")
    nav_c = c_text(FSW / "nav/fsw/tables/nav_cfg_tbl.c")
    gnc_c = c_text(FSW / "gnc_app/fsw/tables/gnc_param_tbl.c")
    gnc_h = c_text(FSW / "gnc_app/fsw/src/gnc_app.h")
    nav_h = c_text(FSW / "nav/fsw/src/nav.h")
    sio_c = c_text(FSW / "sim_io/fsw/tables/sim_io_cfg_tbl.c")
    icd = c_text(FSW / "sim_io/fsw/inc/simlink_icd.h")
    rcs_hh = c_text(MODELS / "rcs/include/draco_rcs.hh")
    sdef = c_text(SIM / "S_define")

    print("check_consistency: sim (sim/SIM_rpod) vs flight software (fsw/apps)\n")
    print("MUST MATCH")

    # Verifies: SIM-005 (consistency: sim vs FSW must-match items; deliberate differences reported)
    # ---- thrusters ------------------------------------------------------------------
    draco = ns["DRACO"]
    fsw_thr = rcs_thrusters(rcs_c)
    n_tbl = int(c_field(rcs_c, "NumThrusters"))
    must("thruster count", n_tbl == len(draco) == len(fsw_thr),
         "FSW NumThrusters %d (%d rows), sim DRACO %d" % (n_tbl, len(fsw_thr), len(draco)))
    sizes = {"SIMLINK_NUM_THRUSTERS": c_define(icd, "SIMLINK_NUM_THRUSTERS"),
             "RCS_MAX_THRUSTERS": c_define(rcs_h, "RCS_MAX_THRUSTERS"),
             "RPOD_RCS_MAX_THRUSTERS": c_define(rcs_hh, "RPOD_RCS_MAX_THRUSTERS")}
    must("thruster array sizes", len(set(sizes.values())) == 1 and len(draco) <= min(sizes.values()),
         ", ".join("%s %d" % (k, v) for k, v in sizes.items()))
    n = min(len(draco), len(fsw_thr))
    en_bad = [i for i in range(n) if bool(draco[i][2]) != bool(fsw_thr[i][2])]
    must("thruster enable flags", n > 0 and not en_bad,
         "%d/%d agree" % (n - len(en_bad), n) + ("; differ: " + ", ".join("T%02d" % i for i in en_bad) if en_bad else ""))
    ddir = [norm(sub([x / norm(draco[i][1]) for x in draco[i][1]], [x / norm(fsw_thr[i][1]) for x in fsw_thr[i][1]]))
            for i in range(n)]
    # Order: after removing the common CoM offset, each FSW thruster's nearest
    # sim nozzle must be the one with the same index (survives small deliberate
    # position errors, catches swapped rows).
    offs = [sub(draco[i][0], fsw_thr[i][0]) for i in range(n)]
    mean_off = [sum(o[k] for o in offs) / n for k in range(3)] if n else [0.0] * 3
    swapped = []
    for i in range(n):
        p = [fsw_thr[i][0][k] + mean_off[k] for k in range(3)]
        j = min(range(len(draco)), key=lambda jj: norm(sub(draco[jj][0], p)) + norm(sub(draco[jj][1], fsw_thr[i][1])))
        if j != i:
            swapped.append("T%02d->T%02d" % (i, j))
    must("thruster order and directions", n > 0 and not swapped and max(ddir or [0.0]) < 0.01,
         "max direction difference %.1e; nearest-nozzle match %s" % (max(ddir or [0.0]),
                                                                   "ok" if not swapped else ", ".join(swapped)))

    # ---- link and timing --------------------------------------------------------------
    sim_cfs_port = rec.get("hw.simlink.cfs_port")
    sim_listen = rec.get("hw.simlink.listen_port")
    must("SimLink ports", c_field(sio_c, "ListenPort") == sim_cfs_port and c_field(sio_c, "DestPort") == sim_listen,
         "SIM_IO ListenPort %d / sim cfs_port %s; SIM_IO DestPort %d / sim listen_port %s"
         % (c_field(sio_c, "ListenPort"), sim_cfs_port, c_field(sio_c, "DestPort"), sim_listen))
    cycle = c_define(sdef, "GNC_CYCLE")
    lo = max(c_define(gnc_h, "GNC_MIN_CYCLE_DT_S"), c_define(nav_h, "NAV_MIN_CYCLE_DT_S"))
    hi = min(c_define(gnc_h, "GNC_MAX_CYCLE_DT_S"), c_define(nav_h, "NAV_MAX_CYCLE_DT_S"))
    must("GNC cycle in FSW's accepted range", lo <= cycle <= hi,
         "S_define GNC_CYCLE %g s; GNC/NAV accept %g..%g s" % (cycle, lo, hi))
    max_on = c_field(rcs_c, "MaxOnTime_s")
    tail = rec.get("hw.rcs.tail_off_s")
    must("longest pulse ends inside a cycle", max_on + tail <= cycle,
         "MaxOnTime %.3f s + sim tail-off %.3f s <= %g s (the Draco model restarts a valve's"
         " pulse at each command)" % (max_on, tail, cycle))
    period = rec.get("hw.sensors.iss_link_period")
    max_age = c_field(nav_c, "IssLinkMaxAge_s")
    must("ISS broadcast within NAV's max age", period < max_age,
         "sim broadcast every %g s; NAV IssLinkMaxAge %g s" % (period, max_age))

    # ---- deliberate differences -------------------------------------------------------
    dry_cm = ns["DRAGON_DRY_CM"]
    wet_mass = ns["DRAGON_DRY_MASS"] + ns["DRAGON_PROP_MASS"]
    wet_cm = [(ns["DRAGON_DRY_MASS"] * dry_cm[i] + ns["DRAGON_PROP_MASS"] * ns["DRAGON_PROP_CM"][i]) / wet_mass
              for i in range(3)]
    rows = [("item", "sim (as built)", "FSW (believed)", "difference")]
    pos_err = [norm(sub(sub(draco[i][0], dry_cm), fsw_thr[i][0])) for i in range(n)]
    rows.append(("thruster positions rel. dry CoM", "DRACO - DRAGON_DRY_CM", "rcs_thr_tbl Pos_m",
                 "max %.1e m" % max(pos_err or [0.0])))
    rows.append(("  rel. loaded CoM at start", fmt_vec(wet_cm, "%.3f") + " m CoM", "dry CoM " + fmt_vec(dry_cm, "%.3f"),
                 "%.3f m" % norm(sub(wet_cm, dry_cm))))
    rows.append(("thrust per Draco", "%g N, %.0f %% scale, %.2f deg misalign (1-sigma)"
                 % (rec["hw.rcs.thrust_N"], 100 * rec["hw.rcs.thrust_scale_sigma"],
                    math.degrees(rec["hw.rcs.misalign_sigma_rad"])),
                 "%g N, exact" % c_field(rcs_c, "Thrust_N"), "%g N nominal" % (rec["hw.rcs.thrust_N"] -
                                                                              c_field(rcs_c, "Thrust_N"))))
    fsw_mass = c_field(gnc_c, "VehicleMass")
    if c_field(gnc_c, "HoldPoint0_m") >= rec["hw.sensors.rps_range_max"]:
        fails.append("HoldPoint0_m is beyond the LIDAR's range: Dragon would have to stop there without it")
    rows.append(("Dragon mass", "%g kg (dry %g + prop %g)" % (wet_mass, ns["DRAGON_DRY_MASS"], ns["DRAGON_PROP_MASS"]),
                 "%g kg" % fsw_mass, "%+.1f %%" % (100 * (fsw_mass - wet_mass) / wet_mass)))
    fsw_I = c_field(gnc_c, "Inertia_kgm2")
    if c_field(rcs_c, "Mass_kg") != fsw_mass or list(c_field(rcs_c, "Inertia_kgm2")) != list(fsw_I):
        fails.append("rcs_thr_tbl.c and gnc_param_tbl.c disagree on the vehicle's mass or inertia")
    rows.append(("Dragon inertia", "dry %s kg m2 + propellant" % fmt_vec(ns["DRAGON_DRY_INERTIA"], "%g"),
                 fmt_vec(fsw_I, "%g") + " kg m2",
                 "%+.0f %% (dry, max axis)" % max((100 * (fsw_I[i] - ns["DRAGON_DRY_INERTIA"][i]) /
                                                   ns["DRAGON_DRY_INERTIA"][i] for i in range(3)), key=abs)))
    for label, sim_p, fsw_name in (("chaser port position", ns["DRAGON_PORT_POS"], "ChaserPortPos_B"),
                                   ("LIDAR position", ns["LIDAR_POS"], "RpsPos_B"),
                                   ("camera position", ns["CAMERA_POS"], "CamPos_B")):
        sp = sub(sim_p, dry_cm)
        fp = c_field(nav_c, fsw_name)
        rows.append((label + " (body)", fmt_vec(sp, "%.3f") + " m", fmt_vec(fp, "%.3f") + " m",
                     "%.1e m" % norm(sub(sp, fp))))
    # The camera names each feature by its number, so both sides must list the same ones in the same order
    m = re.search(r"\.CamFeature_TP\s*=\s*\{(.*?)\}\s*\}", nav_c, re.S)
    feats = [[c_num(x) for x in t.split(",")] for t in re.findall(r"\{([^{}]*)\}?", m.group(1) + "}")] if m else []
    sim_feats = ns["PORT_FEATURES_TP"]
    if len(feats) != len(sim_feats) or c_field(nav_c, "CamNumFeatures") != len(sim_feats):
        fails.append("NAV's table and the simulation list a different number of camera features")
    elif max(norm(sub(a, b)) for a, b in zip(sim_feats, feats)) > 0.02:
        fails.append("NAV's camera features are not the simulation's, in the same order")
    sp = sub(ns["ISS_PORT_POS"], ns["ISS_CM"])
    fp = c_field(nav_c, "TargetPortPos_T")
    rows.append(("ISS port rel. ISS CoM", fmt_vec(sp, "%.3f") + " m", fmt_vec(fp, "%.3f") + " m",
                 "%.1e m" % norm(sub(sp, fp))))
    for label, T, fsw_name in (("ISS port attitude q_T_TP", ns["ISS_PORT_T"], "TargetPortQuat_T"),
                               ("chaser port attitude q_B_CP", ns["DRAGON_PORT_T"], "ChaserPortQuat_B"),
                               ("LIDAR mount q_B_S", ns["LIDAR_T"], "RpsQuat_B"),
                               ("camera mount q_B_C", ns["CAMERA_T"], "CamQuat_B")):
        q = q_from_T(T)
        fq = c_field(nav_c, fsw_name)
        rows.append((label, fmt_vec(q, "%.3f"), fmt_vec(fq, "%.3f"), "%.2g deg" % q_angle_deg(q, fq)))
    noise = [
        ("LIDAR range sigma", rec["hw.sensors.rps_range_sigma"], c_field(nav_c, "RpsRangeSigma_m"), "m"),
        ("LIDAR range sigma, fraction", rec["hw.sensors.rps_range_sigma_frac"], c_field(nav_c, "RpsRangeSigmaFrac"), ""),
        ("LIDAR az / el sigma", rec["hw.sensors.rps_angle_sigma"], c_field(nav_c, "RpsAngleSigma_rad"), "rad"),
        ("LIDAR pose sigma", rec["hw.sensors.rps_pose_sigma"], c_field(nav_c, "RpsPoseSigma_rad"), "rad"),
        ("camera feature sigma", rec["hw.sensors.cam_sigma"], c_field(nav_c, "CamSigma"), ""),
        ("star tracker sigma (cross / roll)", (rec["hw.sensors.st_noise_cross"], rec["hw.sensors.st_noise_roll"]),
         c_field(nav_c, "AttSigma_rad"), "rad"),
        ("gyro noise per sample", rec["hw.sensors.gyro_noise"], c_field(nav_c, "GyroNoise_rads"), "rad/s"),
        ("accelerometer dv noise per cycle", rec["hw.sensors.dv_noise"], c_field(nav_c, "DeltaVNoise_ms"), "m/s"),
        ("ISS attitude jitter per broadcast", rec["hw.sensors.iss_att_white"], c_field(nav_c, "IssAttNoise_rad"), "rad"),
        ("ISS attitude drift sigma", rec["hw.sensors.iss_att_sigma"], c_field(nav_c, "IssAttErrSigma_rad"), "rad"),
        ("ISS attitude drift time", rec["hw.sensors.iss_att_tau"], c_field(nav_c, "IssAttErrTau_s"), "s"),
        ("relative GPS sigma (per axis)", rec["hw.sensors.gps_indep_sigma"] * math.sqrt(2.0),
         c_field(nav_c, "RelGpsSigma_m"), "m"),
        ("relative GPS drift time", rec["hw.sensors.gps_tau"], c_field(nav_c, "RelGpsTau_s"), "s"),
    ]
    for label, s, f, unit in noise:
        if isinstance(s, tuple):
            sim_s, ratio = " / ".join("%.3g" % x for x in s), "x%.2g / x%.2g" % (f / s[0], f / s[1])
        else:
            sim_s, ratio = "%.3g" % s, "x%.2g" % (f / s)
        rows.append((label, ("%s %s" % (sim_s, unit)).strip(), ("%.3g %s" % (f, unit)).strip(), "FSW " + ratio))
    table("DELIBERATE MODEL DIFFERENCES (reported, not checked; FSW's copy is its own)", rows)

    # ---- constructor fallbacks --------------------------------------------------------
    rows = [("model parameter", "constructor", "input file")]
    for cc, cls, prefix in (("docking/src/docking_mechanism.cc", "DockingMechanism", "docking.mech"),
                            ("sensors/src/chaser_sensors.cc", "ChaserSensors", "hw.sensors"),
                            ("rcs/src/draco_rcs.cc", "DracoRcs", "hw.rcs"),
                            ("simlink/src/simlink_bridge.cc", "SimLinkBridge", "hw.simlink"),
                            ("iss/src/iss_attitude_control.cc", "IssAttitudeControl", "hw.iss_acs")):
        for name, v in sorted(ctor_scalars(MODELS / cc, cls).items()):
            key = "%s.%s" % (prefix, name)
            if key not in rec or isinstance(rec[key], (list, tuple, Rec, str)):
                continue
            iv = float(rec[key])
            if abs(iv - v) > 1e-12 * max(1.0, abs(iv)):
                rows.append((key, "%.6g" % v, "%.6g" % iv))
    if len(rows) > 1:
        table("CONSTRUCTOR FALLBACKS THAT DIFFER FROM THE INPUT FILES (the input files win)", rows)

    print("\n%s: %d must-match item(s) failed" % ("FAIL" if fails else "PASS", len(fails)) if fails
          else "\nPASS: every must-match item agrees")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
