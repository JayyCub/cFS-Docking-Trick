#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Checks the simulated undocking without flight software: runs (or reads)
sim/SIM_rpod/RUN_undock, where Dragon starts docked, the hooks open at 20 s and
springs push it off, and checks that

  1. nothing jumps when the two vehicles come apart (relative position and
     velocity of their centres of mass, 5 ms step by step);
  2. the springs push both equally: the pair's motion and its angular momentum
     go on as before;
  3. each vehicle has its own mass again;
  4. Dragon leaves at the intended speed, hardly turning, and the petals come no
     closer to each other than they were when docked;
  5. the free drift afterwards follows the Clohessy-Wiltshire solution.

    tools/check_undocking.py            # run the sim (about a minute), then check
    tools/check_undocking.py --no-run   # check the last recording

Exit status 0 if every check passes.
"""

import argparse
import math
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_world as cw  # noqa: E402
from trk import read_trk  # noqa: E402

RUN = cw.SIM / "RUN_undock"
SPEED, SPEED_TOL = 0.05, 0.005      # m/s
SEPARATING, SEPARATED = 6, 7


def total(d, i, bodies):
    """Velocity of the common centre of mass of some bodies, and their angular
    momentum about it, inertial."""
    def vec(b, what):
        return [d["%s.dyn_body.composite_body.state.%s[%d]" % (b, what, c)][i] for c in range(3)]

    def mat(b, what):
        return [[d["%s.dyn_body.%s[%d][%d]" % (b, what, r, c)][i] for c in range(3)] for r in range(3)]

    m = [d["%s.dyn_body.mass.composite_properties.mass" % b][i] for b in bodies]
    r, v = [vec(b, "trans.position") for b in bodies], [vec(b, "trans.velocity") for b in bodies]
    r0, v0 = ([sum(mb * xb[c] for mb, xb in zip(m, x)) / sum(m) for c in range(3)] for x in (r, v))
    h = [0.0, 0.0, 0.0]
    for k, b in enumerate(bodies):
        spin = cw.mv(cw.mT(mat(b, "composite_body.state.rot.T_parent_this")),
                     cw.mv(mat(b, "mass.composite_properties.inertia"), vec(b, "rot.ang_vel_this")))
        orbit = cw.cross([r[k][c] - r0[c] for c in range(3)], [v[k][c] - v0[c] for c in range(3)])
        h = [h[c] + spin[c] + m[k] * orbit[c] for c in range(3)]
    return v0, h


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--no-run", action="store_true", help="check the last recording instead of running the sim")
    if not ap.parse_args().no_run:
        exe = next(cw.SIM.glob("S_main_*.exe"), None)
        if exe is None:
            print("build the sim first: sim/build.sh")
            return 1
        r = subprocess.run([str(exe), "RUN_undock/input.py"], cwd=cw.SIM, env=dict(os.environ, RPOD_NO_CFS="1"),
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        text = r.stdout.decode(errors="replace")
        print("\n".join(line for line in text.splitlines() if "DockingMechanism" in line))
        if r.returncode != 0:
            print(text[-2000:])
            return 1
    d, drift = read_trk(str(RUN / "log_undock_steps.trk")), read_trk(str(RUN / "log_undock_drift.trk"))
    t, mode = d["sys.exec.out.time"], d["docking.mech.mode"]
    k = next((i for i in range(len(t)) if mode[i] == SEPARATING), None)
    cw.check("the vehicles come apart", k is not None and not d["docking.mech.detach_errors"][-1],
             "release at %.3f s" % t[k] if k else "never")
    if k is None:
        return 1

    # The same matter before and after: one stack (the station's composite), then two bodies
    own = {b: d["%s.dyn_body.mass.composite_properties.mass" % b] for b in ("dragon", "iss")}
    stack = own["iss"][k - 100]
    near = range(k - 40, k + 40)
    v, h = zip(*[total(d, i, ("iss",) if own["iss"][i] > stack - 1.0 else ("dragon", "iss")) for i in near])
    acc = [[(v[j + 1][c] - v[j][c]) / 0.005 for c in range(3)] for j in range(len(v) - 1)]
    jerk = max(math.dist(acc[j + 1], acc[j]) for j in range(len(acc) - 1))
    # Verifies: SIM-011 (undocking: momentum kept, masses, speed, clearance, drift)
    cw.check("the pair's motion does not change", jerk < 1.0e-4, "largest step in its acceleration %.1e m/s2" % jerk)
    dh = max(math.dist(h[j + 1], h[j]) for j in range(len(h) - 1))
    cw.check("angular momentum goes on", dh < 10.0, "largest step %.2f N m s of %.3g" % (dh, math.hypot(*h[0])))
    cw.check("each vehicle has its own mass", abs(own["iss"][-1] + own["dragon"][-1] - stack) < 0.01,
             "station %.0f + Dragon %.0f = stack %.0f kg" % (own["iss"][-1], own["dragon"][-1], stack))

    # Relative motion at the port, from truth
    ax = d["hw.truth.axial_m"]
    step = max(abs(ax[i + 1] - ax[i]) for i in range(k - 200, min(k + 1000, len(ax) - 1)))
    cw.check("no jump at the port", step < 0.2 * SPEED * 1.5, "largest change of the port gap %.5f m a sample" % step)
    speed, rate = d["docking.mech.separation_speed_mps"][-1], math.degrees(d["docking.mech.separation_rate_rads"][-1])
    cw.check("separation speed", abs(speed - SPEED) < SPEED_TOL, "%.4f m/s" % speed)
    cw.check("hardly turning", rate < 0.05, "%.4f deg/s" % rate)
    at, least = d["docking.mech.release_clearance_m"][-1], d["docking.mech.min_clearance_m"][-1]
    cw.check("petals keep their distance", least > at - 1.0e-4, "%.1f mm when released, %.1f mm at least" % (1000 * at, 1000 * least))
    cw.check("clear of the petals", mode[-1] == SEPARATED, "port gap %.2f m, %.3f m to the side at %.0f s" % (ax[-1], d["hw.truth.lateral_m"][-1], t[-1]))

    # Free drift
    T = drift["sys.exec.out.time"]
    s = next(i for i in range(len(T)) if drift["docking.mech.mode"][i] == SEPARATED)
    x = [[drift["hw.truth.chaser_cm_L[%d]" % c][i] for c in range(3)] for i in range(len(T))]
    v0 = [drift["hw.truth.chaser_cm_vel_L[%d]" % c][s] for c in range(3)]
    n = drift["hw.truth.mean_motion"][s]
    off = max(math.dist(cw.cw(x[s], v0, n, T[i] - T[s]), x[i]) for i in range(s, len(T)))
    cw.check("free drift vs Clohessy-Wiltshire", off < 0.5, "%.3f m over %.0f s; %.1f m from the port at the end" % (
        off, T[-1] - T[s], math.hypot(drift["hw.truth.axial_m"][-1], drift["hw.truth.lateral_m"][-1])))
    return 0 if all(cw.results) else 1


if __name__ == "__main__":
    sys.exit(main())
