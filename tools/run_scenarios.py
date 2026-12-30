#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Flies each scenario (sim/SIM_rpod/Modified_data/scenarios.py) once, unattended,
through tools/closed_loop.sh, and checks that it ended as the scenario expects:
"dock" is a hard mate with no abort, "hold" is fault protection's HOLD (LC's
under-delivery, LIDAR or overspeed response) still in force at the end, "abort"
is an abort with no contact, "depart" is an undocking that stays inside the
corridor and ends coasting away, "hover" means no contact and no docking: flight
software cannot finish, and the operator would have to end it.

    tools/run_scenarios.py                   all of them, about two minutes each
    tools/run_scenarios.py gps_outage ...    only these
    tools/run_scenarios.py --list

Logs, the truth recording and results.jsonl (one row per scenario) go to
run_logs/scenarios_<stamp>/. Exit status: 0 if every scenario passed.
Runs one after another: there is one cFS. Do not start it next to a Monte Carlo.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ground"))
sys.path.insert(0, str(ROOT / "tools"))
import mission_db as db  # noqa: E402
import scenarios  # noqa: E402
from run_summary import summarize  # noqa: E402

PHASE_IDLE, PHASE_HOLD = (next(k for k, v in db.PHASES.items() if v == n) for n in ("IDLE", "HOLD"))
CORRIDOR_DEG = 15.0     # GNC's approach cone (ConeHalfAngle_deg)
RUN_DIR = ROOT / "sim" / "SIM_rpod" / "RUN_nominal"


# LC's own event when an actionpoint whose response is HOLD fires
FDIR_HOLD = re.compile(r"LC \d+: [^\n]*: HOLD : AP = \d+")


def verdict(expect, row, max_prop_kg=None):
    """None if the run ended as expected, else what was wrong."""
    if row.get("error"):
        return row["error"]
    if row.get("sim_errors"):
        return "%d errors in the sim log" % row["sim_errors"]
    if row.get("link_ok") is not True:
        return "link or actuator errors, or no recording"
    if expect == "dock":
        if row.get("aborted"):
            return "aborted"
        if not row.get("docked"):
            return "did not reach hard mate"
        if max_prop_kg is not None and row["prop_used_kg"] > max_prop_kg:
            return "used more than %.0f kg of propellant" % max_prop_kg
        return None
    if expect == "hold":
        if "contact_t" in row or row.get("aborted"):
            return "touched the ISS" if "contact_t" in row else "aborted"
        if not row.get("fdir_hold"):
            return "fault protection did not command HOLD"
        return None if row.get("final_phase") == PHASE_HOLD else "did not stay in HOLD"
    if expect == "abort":
        if "contact_t" in row:
            return "touched the ISS"
        return None if row.get("aborted") else "did not abort"
    if expect == "hover":
        return "touched the ISS" if "contact_t" in row else "aborted" if row.get("aborted") else None
    if expect == "depart":
        if "release_t" not in row or "departed_t" not in row:
            return "did not undock"
        if row.get("aborted") or row.get("final_phase") != PHASE_IDLE:
            return "aborted" if row.get("aborted") else "did not end coasting"
        if row["undock_cone_deg"] > CORRIDOR_DEG:
            return "left the corridor (%.0f deg off the axis)" % row["undock_cone_deg"]
        return None if row["drift_closest_m"] >= 0.9 * row["departed_axial_m"] else "drifted back toward the station"
    return "unknown expectation %r" % expect


def fly(name, out, stop_s):
    case = out / name
    case.mkdir()
    for old in RUN_DIR.glob("log_rpod.*"):      # never summarize a stale recording
        old.unlink()
    env = dict(os.environ, RPOD_SCENARIO=name, CLOSED_LOOP_DIR=str(case), CLOSED_LOOP_STAMP=name)
    with open(case / "closed_loop.out", "w") as f:
        rc = subprocess.run([str(ROOT / "tools" / "closed_loop.sh"), "RUN_nominal", str(stop_s)],
                            env=env, stdout=f, stderr=subprocess.STDOUT).returncode
    for rec in RUN_DIR.glob("log_rpod.*"):
        shutil.copy(rec, case)
    log, trk = case / f"closed_loop_{name}_sim.log", case / "log_rpod.trk"
    if not log.exists() or not trk.exists():
        return {"docked": False, "auto_go_rc": rc, "error": "did not run (closed_loop exit %d)" % rc}
    if f"RPOD_SCENARIO {name}\n" not in log.read_text(errors="replace"):
        return {"docked": False, "auto_go_rc": rc, "error": "the sim did not fly this scenario"}
    cfs = (case / f"closed_loop_{name}_cfs.log").read_text(errors="replace")
    return dict(summarize(log, trk), auto_go_rc=rc, fdir_hold=FDIR_HOLD.search(cfs) is not None)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="scenarios to fly (default: all)")
    ap.add_argument("--list", action="store_true", help="list the scenarios and stop")
    ap.add_argument("--stop", type=float, help="sim stop time, s (default: the scenario's own, else 1300)")
    a = ap.parse_args()
    known = scenarios.load()
    if a.list:
        for name, s in known.items():
            print(f"{name:<20} {s['title']} (expected: {s['expect']})")
        return 0
    unknown = [n for n in a.names if n not in known]
    if unknown:
        ap.error("no such scenario: " + ", ".join(unknown))

    out = ROOT / "run_logs" / time.strftime("scenarios_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    failed = []
    for name in a.names or known:
        print(f"{name:<20} ", end="", flush=True)
        row = fly(name, out, a.stop or known[name].get("stop_s", 1300.0))
        why = verdict(known[name]["expect"], row, known[name].get("max_prop_kg"))
        row.update(scenario=name, expect=known[name]["expect"], failure=why)
        with open(out / "results.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
        detail = ""
        if "contact_t" in row:
            detail = "  contact %.3f m/s, %.1f cm, %.2f deg at t=%.0f" % (
                row["contact_speed_mps"], 100 * row["contact_lateral_m"], row["contact_angle_deg"], row["contact_t"])
        if "departed_t" in row:
            detail = "  left at %.3f m/s, burn done at %.1f m (t=%.0f), at most %.1f deg off the axis" % (
                row["separation_speed_mps"], row["departed_axial_m"], row["departed_t"], row["undock_cone_deg"])
        print(("PASS" if why is None else "FAIL: " + why) + f"  ({known[name]['expect']})" + detail
              + "  prop %.1f kg" % row.get("prop_used_kg", float("nan")), flush=True)
        if why:
            failed.append(name)
    print(f"\n{'FAILED: ' + ', '.join(failed) if failed else 'every scenario ended as expected'}\nresults: {out}/results.jsonl")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
