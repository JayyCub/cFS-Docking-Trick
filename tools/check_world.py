#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
World-model verification: runs (or reads) sim/SIM_rpod/RUN_checks and checks

  1. Free drift vs Clohessy-Wiltshire. Dragon coasts (valves closed) from its
     start pose; JEOD's full model (GGM05C, Sun/Moon, ISS drag, eccentricity)
     should stay close to the closed-form CW solution over 10 minutes.
  2. Angular momentum. With Dragon's external torques off, the only torque on
     the Dragon + capture-ring pair about its CoM is gravity gradient across
     the ring's 4 m offset. The change in the pair's inertial angular momentum
     must match that tidal torque integrated from the recorded positions.
  3. Sensor statistics vs the hardware spec in docs/SIMLINK_ICD.md: gyro bias
     and noise, accelerometer bias and noise, star tracker cross / roll noise,
     LIDAR range and angle noise, GPS error size.

    tools/check_world.py            # run the sim, then check
    tools/check_world.py --no-run   # check the last recording

Exit status 0 if every check passes.
"""

import argparse
import math
import os
import statistics as st
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from trk import read_trk  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
SIM = ROOT / "sim" / "SIM_rpod"

# Hardware spec (docs/SIMLINK_ICD.md, Modified_data/hardware.py)
GYRO_BIAS = (1.5e-6, -1.0e-6, 2.0e-6)
GYRO_NOISE = 1.0e-5
ACCEL_BIAS = (2.0e-5, -1.5e-5, 3.0e-5)
DV_NOISE = 1.0e-5
CYCLE = 0.2
ST_CROSS, ST_ROLL = 5.0e-5, 4.0e-4
ST_BORESIGHTS = ((0.6, 1.0, 0.0), (-0.6, 1.0, 0.0))
RPS_RANGE_SIGMA, RPS_RANGE_FRAC, RPS_ANGLE_SIGMA = 0.005, 0.001, 5.0e-4
CAM_SIGMA, CAM_FOV, CAM_RANGE = 2.0e-4, math.radians(25.0), 50.0


def q2m(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def mT(M):
    return [[M[j][i] for j in range(3)] for i in range(3)]


def mm(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def mv(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rotvec(R):
    c = max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1) / 2))
    ang = math.acos(c)
    if ang < 1e-12:
        return [0.0, 0.0, 0.0]
    k = ang / (2 * math.sin(ang))
    return [k * (R[2][1] - R[1][2]), k * (R[0][2] - R[2][0]), k * (R[1][0] - R[0][1])]


def cw(x0, v0, n, t):
    """Closed-form CW in NASA LVLH (+X V-bar, +Y -orbit normal, +Z nadir) via Hill
    coordinates x_h = -Z (radial), y_h = X (along-track), z_h = -Y (normal)."""
    xh, yh, zh = -x0[2], x0[0], -x0[1]
    vx, vy, vz = -v0[2], v0[0], -v0[1]
    s, c, nt = math.sin(n * t), math.cos(n * t), n * t
    x = (4 - 3 * c) * xh + s / n * vx + 2 / n * (1 - c) * vy
    y = 6 * (s - nt) * xh + yh - 2 / n * (1 - c) * vx + (4 * s - 3 * nt) / n * vy
    z = c * zh + s / n * vz
    return [y, -z, -x]


results = []


def check(name, ok, detail):
    results.append(ok)
    print("%-4s %-44s %s" % ("PASS" if ok else "FAIL", name, detail))


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--no-run", action="store_true", help="check the last recording instead of running the sim")
    a = ap.parse_args()
    if not a.no_run:
        exe = next(SIM.glob("S_main_*.exe"), None)
        if exe is None:
            print("build the sim first: sim/build.sh")
            return 1
        env = dict(os.environ, RPOD_NO_CFS="1")
        print("running RUN_checks (600 s of sim time, no flight software)...")
        r = subprocess.run([str(exe), "RUN_checks/input.py"], cwd=SIM, env=env, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT)
        if r.returncode != 0:
            print(r.stdout.decode(errors="replace")[-2000:])
            return 1
    d = read_trk(str(SIM / "RUN_checks" / "log_checks.trk"))
    t = d["sys.exec.out.time"]
    N = len(t)
    g = lambda name, i: d[name][i]
    vec = lambda base, i: [d["%s[%d]" % (base, k)][i] for k in range(3)]
    mat = lambda base, i: [[d["%s[%d][%d]" % (base, a, b)][i] for b in range(3)] for a in range(3)]

    # ---- 1. free drift vs CW ---------------------------------------------------------
    n = g("hw.truth.mean_motion", 0)
    x0, v0 = vec("hw.truth.chaser_cm_L", 0), vec("hw.truth.chaser_cm_vel_L", 0)
    worst, drift = 0.0, 0.0
    for i in range(N):
        p = cw(x0, v0, n, t[i] - t[0])
        x = vec("hw.truth.chaser_cm_L", i)
        worst = max(worst, math.dist(p, x))
        drift = max(drift, math.dist(x, x0))
    # Verifies: SIM-001 (world check: free drift vs Clohessy-Wiltshire)
    check("free drift vs Clohessy-Wiltshire", worst < 0.5,
          "max difference %.3f m over %.0f s (drift itself %.2f m)" % (worst, t[-1] - t[0], drift))

    # ---- 2. angular momentum of Dragon + ring -----------------------------------------
    def H(i):
        tot = [0.0, 0.0, 0.0]
        ms, rs, vs = [], [], []
        for b in ("dragon", "ring"):
            m = g("%s.dyn_body.mass.composite_properties.mass" % b, i)
            ms.append(m)
            rs.append(vec("%s.dyn_body.composite_body.state.trans.position" % b, i))
            vs.append(vec("%s.dyn_body.composite_body.state.trans.velocity" % b, i))
        M = sum(ms)
        rc = [sum(ms[k] * rs[k][j] for k in range(2)) / M for j in range(3)]
        vc = [sum(ms[k] * vs[k][j] for k in range(2)) / M for j in range(3)]
        for k, b in enumerate(("dragon", "ring")):
            T = mat("%s.dyn_body.structure.state.rot.T_parent_this" % b, i)
            Ib = mat("%s.dyn_body.mass.composite_properties.inertia" % b, i)
            w = vec("%s.dyn_body.structure.state.rot.ang_vel_this" % b, i)
            spin = mv(mT(T), mv(Ib, w))
            orb = cross([rs[k][j] - rc[j] for j in range(3)], [ms[k] * (vs[k][j] - vc[j]) for j in range(3)])
            tot = [tot[j] + spin[j] + orb[j] for j in range(3)]
        return tot

    MU = 3.986004418e14

    def tidal_torque(i):
        ms = [g("%s.dyn_body.mass.composite_properties.mass" % b, i) for b in ("dragon", "ring")]
        rs = [vec("%s.dyn_body.composite_body.state.trans.position" % b, i) for b in ("dragon", "ring")]
        M = sum(ms)
        rc = [sum(ms[k] * rs[k][j] for k in range(2)) / M for j in range(3)]
        R = math.hypot(*rc)
        u = [x / R for x in rc]
        tq = [0.0, 0.0, 0.0]
        for k in range(2):
            dd = [rs[k][j] - rc[j] for j in range(3)]
            ud = sum(u[j] * dd[j] for j in range(3))
            a = [-MU / R ** 3 * (dd[j] - 3 * ud * u[j]) for j in range(3)]
            c = cross(dd, [ms[k] * x for x in a])
            tq = [tq[j] + c[j] for j in range(3)]
        return tq

    H0 = H(0)
    pred = [0.0, 0.0, 0.0]
    prev = tidal_torque(0)
    worst_res, actual_end = 0.0, 0.0
    for i in range(1, N):
        cur = tidal_torque(i)
        dt = t[i] - t[i - 1]
        pred = [pred[j] + 0.5 * dt * (prev[j] + cur[j]) for j in range(3)]
        prev = cur
        Hi = H(i)
        dH = [Hi[j] - H0[j] for j in range(3)]
        actual_end = math.hypot(*dH)
        worst_res = max(worst_res, math.dist(dH, pred))
    Hm = math.hypot(*H0)
    # Verifies: SIM-002 (world check: angular momentum vs tidal torque)
    check("angular momentum, Dragon + ring (vs tidal torque)", worst_res / Hm < 1e-4,
          "|H| %.1f N m s; change %.2f, unexplained %.2e (%.1e relative)" % (Hm, actual_end, worst_res,
                                                                            worst_res / Hm))

    # Verifies: SIM-003 (world check: sensor bias and noise statistics vs the spec)
    # ---- 3. sensors --------------------------------------------------------------------
    valid = d["hw.sensors.valid"]
    # gyro
    for a in range(3):
        e = [g("hw.sensors.gyro_B[%d]" % a, i) - g("dragon.dyn_body.structure.state.rot.ang_vel_this[%d]" % a, i)
             for i in range(N)]
        mu, sd = st.mean(e), st.stdev(e)
        se = GYRO_NOISE / math.sqrt(N)
        check("gyro axis %d bias / noise" % a, abs(mu - GYRO_BIAS[a]) < 4 * se and abs(sd / GYRO_NOISE - 1) < 0.1,
              "bias %.2e (spec %.1e), sigma %.2e (spec %.0e)" % (mu, GYRO_BIAS[a], sd, GYRO_NOISE))
    # accelerometer delta-v (first sample has no full cycle behind it)
    for a in range(3):
        e = [g("hw.sensors.dv_B[%d]" % a, i) - g("hw.sensors.true_dv_B[%d]" % a, i) for i in range(1, N)]
        mu, sd = st.mean(e), st.stdev(e)
        se = DV_NOISE / math.sqrt(len(e))
        check("accelerometer axis %d bias / noise" % a,
              abs(mu - ACCEL_BIAS[a] * CYCLE) < 4 * se and abs(sd / DV_NOISE - 1) < 0.1,
              "bias*dt %.2e (spec %.1e), sigma %.2e (spec %.0e)" % (mu, ACCEL_BIAS[a] * CYCLE, sd, DV_NOISE))
    # star tracker: error rotation in body axes, split along the head's boresight
    roll, cross_e = [], []
    for i in range(N):
        h = int(g("hw.sensors.st_head_used", i))
        if not (int(valid[i]) & 0x2) or h < 0:
            continue
        T = mat("dragon.dyn_body.structure.state.rot.T_parent_this", i)        # T_B_I
        Rm = q2m([g("hw.sensors.st_q_I_B[%d]" % k, i) for k in range(4)])      # T_I_Bmeas
        e = rotvec(mm(T, Rm))                                                  # T_B_I T_I_Bmeas, body axes
        b = ST_BORESIGHTS[h]
        nb = math.hypot(*b)
        b = [x / nb for x in b]
        r = sum(e[k] * b[k] for k in range(3))
        roll.append(r)
        cross_e.append(math.sqrt(max(0.0, sum(x * x for x in e) - r * r)) / math.sqrt(2))
    if roll:
        sr = math.sqrt(st.mean([x * x for x in roll]))
        sc = math.sqrt(st.mean([x * x for x in cross_e]))
        check("star tracker roll / cross noise", abs(sr / ST_ROLL - 1) < 0.15 and abs(sc / ST_CROSS - 1) < 0.15,
              "roll %.2e (spec %.0e), cross %.2e (spec %.0e), %d samples" % (sr, ST_ROLL, sc, ST_CROSS, len(roll)))
    else:
        check("star tracker roll / cross noise", False, "no valid star-tracker samples")
    # LIDAR
    rr, aa, ee = [], [], []
    for i in range(N):
        if not (int(valid[i]) & 0x4):
            continue
        R = g("hw.sensors.true_range", i)
        rr.append((g("hw.sensors.rps_range", i) - R) / math.hypot(RPS_RANGE_SIGMA, RPS_RANGE_FRAC * R))
        aa.append(g("hw.sensors.rps_az", i) - g("hw.sensors.true_az", i))
        ee.append(g("hw.sensors.rps_el", i) - g("hw.sensors.true_el", i))
    if rr:
        check("LIDAR range noise (normalized)", abs(st.stdev(rr) - 1) < 0.1 and abs(st.mean(rr)) < 0.15,
              "sigma %.3f of spec, mean %.3f, %d samples" % (st.stdev(rr), st.mean(rr), len(rr)))
        sa, se_ = st.stdev(aa), st.stdev(ee)
        check("LIDAR az / el noise", abs(sa / RPS_ANGLE_SIGMA - 1) < 0.1 and abs(se_ / RPS_ANGLE_SIGMA - 1) < 0.1,
              "az %.2e, el %.2e (spec %.0e)" % (sa, se_, RPS_ANGLE_SIGMA))
    else:
        check("LIDAR noise", False, "no valid LIDAR samples")
    # Verifies: SIM-012 (world check: camera readings vs the port projected from truth)
    # Docking camera: project the port's features from truth, with the drawing's geometry
    geo = {"math": math}
    exec(compile((SIM / "Modified_data" / "geometry.py").read_text(), "geometry.py", "exec"), geo)
    err, wrong, seen = [], 0, 0
    for i in range(N):
        mask, blind = int(g("hw.sensors.cam_mask", i)), int(g("hw.sensors.cam_blind", i))
        TD, TI = (mat("%s.dyn_body.structure.state.rot.T_parent_this" % b, i) for b in ("dragon", "iss"))
        rd, ri = (vec("%s.dyn_body.structure.state.trans.position" % b, i) for b in ("dragon", "iss"))
        cam = [rd[k] + mv(mT(TD), geo["CAMERA_POS"])[k] for k in range(3)]
        for f, p_tp in enumerate(geo["PORT_FEATURES_TP"]):
            on_iss = mv(geo["ISS_PORT_T"], p_tp)
            p_i = mv(mT(TI), [geo["ISS_PORT_POS"][k] + on_iss[k] for k in range(3)])
            c = mv(mT(geo["CAMERA_T"]), mv(TD, [ri[k] + p_i[k] - cam[k] for k in range(3)]))
            R = math.hypot(*c)
            inside = c[2] >= R * math.cos(CAM_FOV) and R <= CAM_RANGE
            if mask >> f & 1:
                seen += 1
                wrong += blind or not inside
                err += [g("hw.sensors.cam_xy[%d][%d]" % (f, k), i) - c[k] / c[2] for k in (0, 1)]
            else:
                wrong += inside and not blind
    if len(err) > 200:
        check("docking camera noise", abs(st.stdev(err) / CAM_SIGMA - 1) < 0.1 and abs(st.mean(err)) < 0.15 * CAM_SIGMA,
              "sigma %.2e (spec %.0e), mean %.1e, %d samples" % (st.stdev(err), CAM_SIGMA, st.mean(err), len(err)))
        check("docking camera field of view and range", wrong == 0,
              "%d features seen, %d wrongly seen or missed" % (seen, wrong))
    else:
        check("docking camera noise", False, "only %d samples" % len(err))
    # GPS: correlated (Gauss-Markov, tau 300 s), so check size, not a sample sigma
    ge = [math.dist(vec("hw.sensors.gps_pos_I", i), vec("dragon.dyn_body.composite_body.state.trans.position", i))
          for i in range(N)]
    rms = math.sqrt(st.mean([x * x for x in ge]))
    check("GPS position error size", 0.3 < rms < 12.0,
          "rms %.2f m (3D; spec 3 m shared + 0.5 m own per axis, correlated over 300 s)" % rms)

    print("\n%d / %d checks passed" % (sum(results), len(results)))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
