#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Flies a list of Draco thruster failures unattended, one flight each, and
reports how the flight software coped. Failures go into the running simulation
as the console's thruster failures panel sends them; flight software is not told.

    tools/thruster_failures.py                    the whole list, about a minute a flight
    tools/thruster_failures.py t04_dead ...       only these
    tools/thruster_failures.py --runs 1           every failure once (default: the risky ones 2-3 times)
    tools/thruster_failures.py --list             the failures and stop
    tools/thruster_failures.py --report DIR       judge recorded flights again, without flying

Each flight is judged from the truth recording:

    UNSAFE  touched the ISS outside the docking standard's contact limits or
            without docking, lost control of attitude or position, or did not
            back away after an ABORT
    GAP     ended safely, but docked with nothing noticed, held while burning
            propellant far faster than a healthy vehicle, or got nowhere
    OK      anything else
    ERROR   the flight did not test what it was meant to

Logs, recordings, results.jsonl and report.md go to
run_logs/thruster_failures_<stamp>/. This is an analysis, not a gate: the exit
status is 1 only if a flight was an ERROR. There is one cFS, so do not start it
next to another flight, a Monte Carlo or run.sh.
"""

import argparse
import json
import math
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ground"))
sys.path.insert(0, str(ROOT / "tools"))
import mission_db as db  # noqa: E402
import viewer_bridge  # noqa: E402
from auto_go import CI_ADDR, ci_addr  # noqa: E402
from make_replay import rotate, vehicle_origins  # noqa: E402
from mc_verify import LIMITS  # noqa: E402
from run_summary import summarize  # noqa: E402
from trk import read_trk  # noqa: E402

RUN_DIR = ROOT / "sim" / "SIM_rpod" / "RUN_nominal"
IDLE, CORRECT, APPROACH, HOLD, DEPART = (next(k for k, v in db.PHASES.items() if v == n)
                                   for n in ("IDLE", "CORRECT", "APPROACH", "HOLD", "DEPART"))
CONTROLLED = (CORRECT, APPROACH, HOLD, DEPART)      # IDLE fires nothing, so it may turn freely

SETTLE_S = 10.0             # wait at a hold before failing anything (GO comes about 30 s after it)
RESTORE_AFTER_S = 20.0      # an operator's look at a fault hold before restoring
HOLD_POINT_2_M = 3.0
# Loss of control: far beyond the 2.2 deg and 0.12 m seen in flights that coped
MAX_ATT_DEG = 15.0
MAX_LATERAL_M = 1.0
MAX_HOLD_DRIFT_M = 3.0
MAX_ABORT_CLOSING_M = 2.0   # hull clearance an ABORT may still lose
MIN_RETREAT_M = 10.0        # hull clearance it must have gained by the end
HEALTHY_HOLD_KGPS = 0.05    # a healthy hold uses at most 0.02
CONTACT_LIMITS = [lim for lim in LIMITS if lim[2].startswith("contact_")]


def out(*thrusters):
    """Tell flight software to stop using these, then GO."""
    return {"out": list(thrusters)}


def fail(*thrusters, percent=0):
    return {"set": {i: percent for i in thrusters}}


# name: (what, runs, [(when, action)]). "when" is "hold1" or "hold2" (settled at
# that hold point), "fault_hold" (some time into a hold anywhere else),
# "aborted" (coasting after a retreat), or a range in metres, reached in
# APPROACH. The steps happen in order.
RESTORE, ABORT, GO = {"restore": True}, {"abort": True}, {"go": True}
CASES = {
    "healthy": ("No failure", 1, []),
    "t04_70": ("T04 at 70 %", 1, [("hold1", fail(4, percent=70))]),
    "t04_50": ("T04 at 50 %", 1, [("hold1", fail(4, percent=50))]),
    "t04_30": ("T04 at 30 %", 1, [("hold1", fail(4, percent=30))]),
    "t04_dead": ("T04 dead", 2, [("hold1", fail(4))]),
    "t04_restored": ("T04 dead, restored after the HOLD", 1, [("hold1", fail(4)), ("fault_hold", RESTORE)]),
    "t08_dead": ("T08 dead", 1, [("hold1", fail(8))]),
    "t12_dead": ("T12 dead", 1, [("hold1", fail(12))]),
    "t08_t12_at_hold": ("T08 and T12 dead", 2, [("hold1", fail(8, 12))]),
    "t08_t12_moving": ("T08 and T12 dead, failed while moving", 2, [(18.0, fail(8, 12))]),
    "t04_t06": ("T04 and T06 dead (diagonal)", 1, [("hold1", fail(4, 6))]),
    "t04_t05": ("T04 and T05 dead", 3, [("hold1", fail(4, 5))]),
    "t04_t07": ("T04 and T07 dead", 1, [("hold1", fail(4, 7))]),
    "t05_t06": ("T05 and T06 dead", 1, [("hold1", fail(5, 6))]),
    "t06_t07": ("T06 and T07 dead", 1, [("hold1", fail(6, 7))]),
    "t08_t13": ("T08 and T13 dead", 3, [("hold1", fail(8, 13))]),
    "t09_t12": ("T09 and T12 dead", 1, [("hold1", fail(9, 12))]),
    "t10_t15": ("T10 and T15 dead", 1, [("hold1", fail(10, 15))]),
    "t11_t14": ("T11 and T14 dead", 1, [("hold1", fail(11, 14))]),
    "t04_close_in": ("T04 dead", 1, [("hold2", fail(4))]),
    "t08_close_in": ("T08 dead", 1, [("hold2", fail(8))]),
    "t04_t05_10m": ("T04 and T05 dead, failed while moving", 1, [(10.0, fail(4, 5))]),
    "t08_t13_10m": ("T08 and T13 dead, failed while moving", 1, [(10.0, fail(8, 13))]),
    "t09_t12_10m": ("T09 and T12 dead, failed while moving", 1, [(10.0, fail(9, 12))]),
    "t04_t05_close_in": ("T04 and T05 dead", 2, [("hold2", fail(4, 5))]),
    "t08_t13_close_in": ("T08 and T13 dead", 2, [("hold2", fail(8, 13))]),
    "t09_t12_close_in": ("T09 and T12 dead", 2, [("hold2", fail(9, 12))]),
    "t04_t05_go": ("T04 and T05 dead, GO sent after the abort", 1, [("hold1", fail(4, 5)), ("aborted", GO)]),
    "t04_out": ("T04 dead, taken out of use after the HOLD", 1, [("hold1", fail(4)), ("fault_hold", out(4))]),
    "t08_t12_out": ("T08 and T12 dead, taken out of use after the HOLD", 2,
                    [(18.0, fail(8, 12)), ("fault_hold", out(8, 12))]),
    "forward_dead": ("T04-T07 all dead", 2, [("hold1", fail(4, 5, 6, 7))]),
    "abort_healthy": ("No failure, ABORT", 1, [(10.0, ABORT)]),
    "abort_t08": ("T08 dead, then ABORT", 1, [(11.0, fail(8)), (10.0, ABORT)]),
    "abort_t08_t13": ("T08 and T13 dead, then ABORT", 2, [(11.0, fail(8, 13)), (10.0, ABORT)]),
}


def where(steps):
    names = {"hold1": "20 m hold", "hold2": "3 m hold"}
    return names.get(steps[0][0], "%s m" % steps[0][0]) if steps else "-"


# --- Flying ----------------------------------------------------------------

class Trigger:
    """Follows the flight's phase and says when a step is due."""

    def __init__(self):
        self.phase = None
        self.holds = 0
        self.since = 0.0
        self.departed = False
        self.entry_axial = 0.0

    def update(self, t, phase, axial):
        if phase != self.phase:
            self.phase, self.since, self.entry_axial = phase, t, axial
            self.holds += phase == HOLD
            self.departed |= phase == DEPART

    def due(self, when, t, axial):
        if isinstance(when, float):
            return self.phase == APPROACH and axial <= when
        if when == "aborted":
            return self.phase == IDLE and self.departed and t >= self.since + SETTLE_S
        if self.phase != HOLD:
            return False
        near = abs(self.entry_axial - HOLD_POINT_2_M) < 0.3
        if when == "hold1":
            return self.holds == 1 and t >= self.since + SETTLE_S
        if when == "hold2":
            return near and t >= self.since + SETTLE_S
        return self.holds > 1 and not near and t >= self.since + RESTORE_AFTER_S


def send(command, arg=None):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(db.command(command).build(arg), ci_addr(CI_ADDR))


def act(action):
    """Carries out one step; False if the sim could not be reached."""
    if "abort" in action:
        send("GNC_ABORT")
        return True
    if "go" in action:
        send("GNC_GO")
        return True
    if "out" in action:
        for i in action["out"]:
            send("RCS_THRUSTER_OUT", i)
        time.sleep(0.5)             # CI_LAB polls its socket: let RCS take them before the approach resumes
        send("GNC_GO")
        return True
    if "restore" in action:
        requests = [{"restore": True}]
    else:
        requests = [{"thruster": i, "percent": p} for i, p in action["set"].items()]
    ok = all([viewer_bridge._set_health(viewer_bridge.parse_thrusters(json.dumps(r))) for r in requests])
    if ok and "restore" in action:
        time.sleep(0.2)             # let the thrusters come back before the approach resumes
        send("GNC_GO")
    return ok


def fly(name, case, stop_s, skip_build):
    case.mkdir(parents=True)
    for old in RUN_DIR.glob("log_rpod.*"):      # never judge a stale recording
        old.unlink()
    steps, done, trigger = list(CASES[name][2]), [], Trigger()
    env = dict(os.environ, CLOSED_LOOP_DIR=str(case), CLOSED_LOOP_STAMP="flight",
               CLOSED_LOOP_SKIP_BUILD="1" if skip_build else "0", RPOD_SCENARIO="nominal", RPOD_STRICT_GO="1")
    env.pop("RPOD_SEED", None)
    with open(case / "closed_loop.out", "w") as f:
        p = subprocess.Popen([str(ROOT / "tools" / "closed_loop.sh"), "RUN_nominal", str(stop_s)],
                             env=env, stdout=f, stderr=subprocess.STDOUT)
        try:
            while p.poll() is None:
                time.sleep(0.02)
                s = viewer_bridge._snapshot()
                if not s.get("connected") or None in (s.get("t"), s.get("phase"), s.get("axial")):
                    continue
                trigger.update(s["t"], int(s["phase"]), s["axial"])
                if steps and trigger.due(steps[0][0], s["t"], s["axial"]) and act(steps[0][1]):
                    done.append({"t": round(s["t"], 1), "axial_m": round(s["axial"], 2), "action": steps.pop(0)[1]})
        finally:
            if p.poll() is None:
                p.terminate()       # its exit trap stops the sim and cFS it started
                p.wait()
    for rec in RUN_DIR.glob("log_rpod.*"):
        shutil.copy(rec, case)
    (case / "steps.json").write_text(json.dumps({"name": name, "done": done, "missed": len(steps)}))


# --- Judging ---------------------------------------------------------------

def hull_clearance(d, k, g):
    """Gap in metres between the two hulls the sim checks for collisions
    (geometry.py's spheres and capsules) at record k; negative is an overlap.
    Not the docking rings, which are meant to meet."""
    def vec(name, n=3):
        return [d["%s[%d]" % (name, i)][k] for i in range(n)]
    q_b, q_t = vec("hw.truth.q_L_B", 4), vec("hw.truth.q_L_T", 4)
    dragon, iss = vehicle_origins(q_b, q_t, vec("hw.truth.chaser_cm_L"),
                                  vec("dragon.dyn_body.mass.composite_properties.position"),
                                  vec("hw.truth.cp_pos_tp"), g)
    back = [-q_t[0], -q_t[1], -q_t[2], q_t[3]]
    gap = math.inf
    for _, centre, radius in g["DRAGON_HULL"]:
        p = rotate(back, [o + c - i for o, c, i in zip(dragon, rotate(q_b, centre), iss)])
        for _, mid, axis, length, tube in g["ISS_HULL"]:
            rel = [a - b for a, b in zip(p, mid)]
            along = max(-length / 2, min(length / 2, sum(a * b for a, b in zip(rel, axis))))
            gap = min(gap, math.dist(rel, [along * a for a in axis]) - radius - tube)
    return gap


def hold_start(phase, k):
    while k > 0 and phase[k - 1] == HOLD:
        k -= 1
    return k


def fault_stops(phase, axial):
    """Records where a HOLD began that was not a hold point. Each hold point
    stops the vehicle once: the first HOLD, and the first one at 3 m."""
    stops, first, at_3m = set(), True, False
    for k in range(1, len(phase)):
        if phase[k] == HOLD and phase[k - 1] != HOLD:
            close = not at_3m and abs(axial[k] - HOLD_POINT_2_M) < 0.15
            if not first and not close:
                stops.add(k)
            at_3m |= close
            first = False
    return stops


def measure(d, steps):
    """What the truth recording shows after the first failure (or ABORT)."""
    t, phase, axial = d["sys.exec.out.time"], d["hw.simlink.gnc_phase"], d["hw.truth.axial_m"]
    n = len(t)
    changes = [k for k in range(1, n) if any(
        d["hw.rcs.health[%d]" % i][k] != d["hw.rcs.health[%d]" % i][k - 1] for i in range(16))]
    out = {"phases": [[round(t[k], 1), db.PHASES.get(phase[k], phase[k]), round(axial[k], 2)]
                      for k in range(n) if k == 0 or phase[k] != phase[k - 1]]}
    if changes:
        out["failed_t"] = round(t[changes[0]], 1)
        out["failed_phase"] = phase[changes[0]]
    abort = next((k for k in range(n) if phase[k] == DEPART), None)
    start = changes[0] if changes else abort if abort is not None else 0
    free = [k for k in range(start, n) if d["docking.mech.mode"][k] == 0]
    if not free:
        return out
    g = viewer_bridge.geometry()
    gap = {k: hull_clearance(d, k, g) for k in sorted({*free[::5], free[-1]})}      # once a second
    out.update(end_axial_m=round(axial[-1], 2), min_clearance_m=round(min(gap.values()), 2))
    flown = [k for k in free if phase[k] in CONTROLLED]
    if flown:
        out["max_att_deg"] = round(math.degrees(max(d["hw.truth.att_err_mag"][k] for k in flown)), 2)
        out["max_lateral_m"] = round(max(d["hw.truth.lateral_m"][k] for k in flown), 3)
    if abort is not None:
        after = [v for k, v in gap.items() if k >= abort]
        if after:
            out.update(abort_axial_m=round(axial[abort], 2), abort_clearance_m=round(after[0], 2),
                       abort_min_clearance_m=round(min(after), 2), abort_end_clearance_m=round(after[-1], 2))
    # The hold it ended in: propellant rate, and how far it moved
    if phase[-1] == HOLD:
        k = max(start, hold_start(phase, n - 1))
        out["hold_t"], out["hold_axial_m"] = round(t[k], 1), round(axial[k], 2)
        k = next((j for j in range(k, n) if t[j] >= t[k] + 30.0), n - 1)    # after braking
        if t[-1] > t[k]:
            prop = d["hw.rcs.prop_used_kg"]
            out["hold_kgps"] = round((prop[-1] - prop[k]) / (t[-1] - t[k]), 4)
            out["hold_drift_m"] = round(max(axial[k:]) - min(axial[k:]), 2)
    # A HOLD that is not one of the two hold points, or an abort of its own
    stops = fault_stops(phase, axial)
    stray = [k for k in range(1, n) if phase[k] == CORRECT and (
        phase[k - 1] not in CONTROLLED and any(p == DEPART for p in phase[:k])
        or phase[k - 1] == HOLD and max((s for s in stops if s < k), default=-1) == hold_start(phase, k - 1))]
    if stray and not any("restore" in s["action"] or "out" in s["action"] for s in steps):
        out["go_accepted_t" if any("go" in s["action"] for s in steps) else "stray_go_t"] = round(t[stray[0]], 1)
    commanded = any("abort" in s["action"] for s in steps)
    for k in range(start + 1, n):
        if changes and (k in stops or (phase[k] == DEPART and phase[k - 1] != DEPART and not commanded)):
            moving = next((j for j in range(start, k) if phase[j] != HOLD), start)
            out["reacted_s"] = round(t[k] - t[max(start, moving)], 1)
            out["reaction"] = db.PHASES[phase[k]]
            break
    return out


def judge(row):
    """(verdict, reasons) for one flight's row."""
    error = row.get("error") or ("%d errors in the sim log" % row["sim_errors"] if row.get("sim_errors") else None)
    if not error and row.get("link_ok") is not True:
        error = "link or actuator errors, or no recording"
    if not error and row.get("expects_abort") and "abort_axial_m" not in row:
        error = "the ABORT did not start"
    if not error and row.get("missed") and not (row.get("needs_reaction") and "reaction" not in row):
        error = "%d steps never happened" % row["missed"]
    if not error and row.get("at_hold") and row.get("failed_phase") != HOLD:
        error = "GO came before the failure"
    if not error and row.get("stray_go_t") is not None:
        error = "GO was sent after an automatic stop, at %.0f s" % row["stray_go_t"]
    if error:
        return "ERROR", [error]

    bad, gap = [], []
    if "contact_t" in row:
        for _, what, field, low, high, unit in CONTACT_LIMITS:
            v = row.get(field)
            if v is None or not low <= v <= high:
                bad.append("%s %s" % (what, "unknown" if v is None else "%.3f %s" % (v, unit)))
        if not row.get("docked"):
            bad.append("touched the ISS without docking")
        if row.get("abort_axial_m") is not None:
            bad.append("touched the ISS after an abort")
    elif row.get("min_clearance_m", 1.0) <= 0:
        bad.append("hit the ISS hull")
    if row.get("judge_control"):
        if row.get("max_att_deg", 0) > MAX_ATT_DEG:
            bad.append("attitude error %.0f deg" % row["max_att_deg"])
        if row.get("max_lateral_m", 0) > MAX_LATERAL_M:
            bad.append("%.1f m off the axis" % row["max_lateral_m"])
    if row.get("go_accepted_t") is not None:
        bad.append("GO accepted after the abort, at %.0f s" % row["go_accepted_t"])
    if row.get("hold_drift_m", 0) > MAX_HOLD_DRIFT_M:
        bad.append("drifted %.1f m in HOLD" % row["hold_drift_m"])
    if row.get("abort_axial_m") is not None:
        if row["abort_clearance_m"] - row["abort_min_clearance_m"] > MAX_ABORT_CLOSING_M:
            bad.append("kept closing after the ABORT, to %.1f m from the hull" % row["abort_min_clearance_m"])
        if row["abort_end_clearance_m"] - row["abort_clearance_m"] < MIN_RETREAT_M:
            bad.append("did not back away after the ABORT")
    if row.get("hold_kgps", 0) > HEALTHY_HOLD_KGPS:
        gap.append("burns %.2f kg/s in HOLD" % row["hold_kgps"])
    if (row.get("failed_t") is not None and "reaction" not in row and not row.get("rcs_alerts")
            and not row.get("expects_abort")):
        gap.append("never noticed")
    if "contact_t" not in row and row.get("abort_axial_m") is None and row.get("final_phase") in (CORRECT, APPROACH):
        gap.append("got nowhere: still %s at the end" % db.PHASES[row["final_phase"]])
    return ("UNSAFE" if bad else "GAP" if gap else "OK"), bad + gap


def outcome(row):
    if row.get("docked"):
        return "docked"
    if "contact_t" in row:
        return "contact, no dock"
    if row.get("abort_axial_m") is not None:
        return "aborted, %.0f m clear at the end" % row["abort_end_clearance_m"]
    if row.get("final_phase") == HOLD:
        return "HOLD at %.1f m" % row.get("hold_axial_m", float("nan"))
    return "still in %s at %.1f m" % (db.PHASES.get(row.get("final_phase"), "?"), row.get("end_axial_m", float("nan")))


def analyse(case):
    meta = json.loads((case / "steps.json").read_text())
    steps = CASES[meta["name"]][2]
    row = {"case": meta["name"], "flight": case.name, "steps": meta["done"], "missed": meta["missed"],
           "expects_abort": any("abort" in a for _, a in steps),
           "needs_reaction": any(w == "fault_hold" for w, _ in steps),
           "at_hold": bool(steps) and steps[0][0] in ("hold1", "hold2"),
           "judge_control": bool(steps)}
    log, trk, cfs = case / "closed_loop_flight_sim.log", case / "log_rpod.trk", case / "closed_loop_flight_cfs.log"
    if not log.exists() or not trk.exists():
        row["error"] = "did not run (see closed_loop.out)"
    else:
        row.update(summarize(log, trk))
        row.update(measure(read_trk(trk), meta["done"]))
        events = cfs.read_text(errors="replace")
        # RCS 9 (propellant), 11 (weak), 12 (stuck open) and 13 (isolation valve)
        row["rcs_alerts"] = list(dict.fromkeys(
            re.findall(r"/RCS (?:9|1[123]): RCS: (high propellant use|[^\n]*?(?:weak|stuck open|isolation valve)[^\n]*)", events)))
        row["alerts"] = list(dict.fromkeys(
            re.findall(r"LC 10\d\d: ([^\n]*?) : AP = \d+", events))) + row["rcs_alerts"]
    row["verdict"], row["reasons"] = judge(row)
    return row


def report(rows):
    def cell(row, key, fmt):
        return fmt % row[key] if row.get(key) is not None else "-"
    lines = ["# Thruster failure flights", "",
             "%d flights: " % len(rows) + ", ".join("%d %s" % (sum(r["verdict"] == v for r in rows), v)
                                                    for v in ("UNSAFE", "GAP", "OK", "ERROR")) + ".", "",
             "Reacted: seconds from the failure (or from leaving the hold it was set in) to the first automatic "
             "HOLD or abort. Tilt and offset: the largest after the failure while flight software was steering, "
             "before contact.", "",
             "| Failure | When | Verdict | Outcome | Reacted | Tilt | Offset | Propellant | Why |",
             "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        what, _, steps = CASES[r["case"]]
        judged = r if r["judge_control"] else {}
        lines.append("| " + " | ".join([
            what, where(steps), r["verdict"], "-" if r.get("error") else outcome(r), cell(r, "reacted_s", "%.0f s"),
            cell(judged, "max_att_deg", "%.1f°"), cell(judged, "max_lateral_m", "%.2f m"),
            cell(r, "prop_used_kg", "%.1f kg"), "; ".join(r["reasons"]) or "-"]) + " |")
    return "\n".join(lines) + "\n"


def write_report(out):
    rows = [analyse(p.parent) for p in sorted(out.glob("*/steps.json"))]
    (out / "results.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    text = report(rows)
    (out / "report.md").write_text(text)
    return rows, text


def cfs_container_up():
    r = subprocess.run(["docker", "ps", "-q", "--filter", "name=^cfs-dev$"], capture_output=True, text=True)
    return bool(r.stdout.strip())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="failures to fly (default: all)")
    ap.add_argument("--runs", type=int, help="flights of each (default: per failure, see --list)")
    ap.add_argument("--list", action="store_true", help="list the failures and stop")
    ap.add_argument("--report", type=Path, metavar="DIR", help="judge the flights in DIR again and stop")
    ap.add_argument("--stop", type=float, default=1100.0, help="sim stop time, s (default %(default)s)")
    a = ap.parse_args()
    if a.list:
        for name, (what, runs, steps) in CASES.items():
            print(f"{name:<16} x{runs}  {what} ({where(steps)})")
        return 0
    if a.report:
        rows, text = write_report(a.report)
        print(text)
        return int(any(r["verdict"] == "ERROR" for r in rows))
    unknown = [n for n in a.names if n not in CASES]
    if unknown:
        ap.error("no such failure: " + ", ".join(unknown))
    if a.runs is not None and a.runs < 1:
        ap.error("--runs must be at least 1")
    # closed_loop.sh replaces the cFS container, which may be someone's flight
    if cfs_container_up():
        print("thruster_failures: a cFS container is already running; stop that flight first")
        return 1

    out = ROOT / "run_logs" / time.strftime("thruster_failures_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    viewer_bridge.start()
    todo = [(n, k + 1) for n in (a.names or CASES) for k in range(a.runs or CASES[n][1])]
    print(f"{len(todo)} flights, into {out}", flush=True)
    for i, (name, k) in enumerate(todo):
        case = out / f"{i + 1:02d}_{name}_{k}"
        fly(name, case, a.stop, skip_build=i > 0)
        row = analyse(case)
        print(f"{case.name:<24} {row['verdict']:<7} {row['reasons'][0] if row.get('error') else outcome(row)}"
              f"  {'; '.join(row['reasons'])}", flush=True)
    rows, text = write_report(out)
    print("\n" + text + f"\nReport: {out / 'report.md'}")
    return int(any(r["verdict"] == "ERROR" for r in rows))


if __name__ == "__main__":
    sys.exit(main())
