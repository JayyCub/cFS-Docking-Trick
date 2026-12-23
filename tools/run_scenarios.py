#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Flies each scenario (sim/SIM_rpod/Modified_data/scenarios.py) once, unattended,
through tools/closed_loop.sh, and checks that it ended as the scenario expects:
"dock" is a hard mate with no abort, "abort" is an abort with no contact.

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
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ground"))
sys.path.insert(0, str(ROOT / "tools"))
import scenarios  # noqa: E402
from run_summary import summarize  # noqa: E402

RUN_DIR = ROOT / "sim" / "SIM_rpod" / "RUN_nominal"


def verdict(expect, row):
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
        return None if row.get("docked") else "did not reach hard mate"
    if expect == "abort":
        if "contact_t" in row:
            return "touched the ISS"
        return None if row.get("aborted") else "did not abort"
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
    return dict(summarize(log, trk), auto_go_rc=rc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="scenarios to fly (default: all)")
    ap.add_argument("--list", action="store_true", help="list the scenarios and stop")
    ap.add_argument("--stop", type=float, default=1300.0, help="sim stop time, s (default %(default)s)")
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
        row = fly(name, out, a.stop)
        why = verdict(known[name]["expect"], row)
        row.update(scenario=name, expect=known[name]["expect"], failure=why)
        with open(out / "results.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
        detail = ""
        if "contact_t" in row:
            detail = "  contact %.3f m/s, %.1f cm, %.2f deg at t=%.0f" % (
                row["contact_speed_mps"], 100 * row["contact_lateral_m"], row["contact_angle_deg"], row["contact_t"])
        print(("PASS" if why is None else "FAIL: " + why) + f"  ({known[name]['expect']})" + detail
              + "  prop %.1f kg" % row.get("prop_used_kg", float("nan")), flush=True)
        if why:
            failed.append(name)
    print(f"\n{'FAILED: ' + ', '.join(failed) if failed else 'every scenario ended as expected'}\nresults: {out}/results.jsonl")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
