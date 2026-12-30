#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
How often Dragon stays safe when something fails. Judges a Monte Carlo flown
with RPOD_FAILURES=1, which gives each seed one random hardware failure on top
of its dispersions:

    RPOD_FAILURES=1 tools/monte_carlo.sh 1 100
    python3 tools/failure_report.py run_logs/mc_<stamp>

Each flight, from its truth recording:

    DOCKED      hard mate, first contact inside the docking standard's limits
    HELD        stopped short and holding still at the end
    BACKED OFF  aborted, and ended farther from the hull than where it began to
    LOOSE       touched nothing, but ended neither docked, holding nor clear
    UNSAFE      hit the hull, touched the ISS after an abort or without docking,
                or made contact outside the limits
    NOT TESTED  the flight had an error, or was in contact before the failure

The first three are safe. The share of safe flights comes with its 95 % Wilson
interval. It is the share given that a failure happens, for the assumed mix of
failures in sim/SIM_rpod/Modified_data/dispersions.py, not a probability for a
real mission. Writes failures.jsonl and failures.md beside the results. Exit
status 1 if a flight was UNSAFE or LOOSE, 2 if none was tested.
"""

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import thruster_failures as tf  # noqa: E402  (also puts ground/ on the path)
from trk import read_trk  # noqa: E402

SAFE = ("DOCKED", "HELD", "BACKED OFF")
VERDICTS = ("UNSAFE", "LOOSE") + SAFE + ("NOT TESTED",)      # worst first
STILL_S = 60.0              # a hold is judged over its last minute
STILL_M = tf.MAX_HOLD_DRIFT_M


def measure(d, geometry):
    """What the verdict needs from the truth recording."""
    t, axial, phase = d["sys.exec.out.time"], d["hw.truth.axial_m"], d["hw.simlink.gnc_phase"]
    n = len(t)
    free = [k for k in range(n) if d["docking.mech.mode"][k] == 0]
    gap = {k: tf.hull_clearance(d, k, geometry) for k in sorted({*free[::5], free[-1]})}    # once a second
    out = {"min_clearance_m": round(min(gap.values()), 2), "end_clearance_m": round(gap[free[-1]], 2)}
    abort = next((k for k in range(n) if phase[k] == tf.DEPART), None)
    if abort is not None:
        out["abort_t"] = round(t[abort], 1)
        out["abort_clearance_m"] = round(next((v for k, v in gap.items() if k >= abort), gap[free[-1]]), 2)
    last = [k for k in range(n) if t[k] >= t[-1] - STILL_S]
    out["end_drift_m"] = round(max(axial[k] for k in last) - min(axial[k] for k in last), 2)
    out["held_last_minute"] = all(phase[k] == tf.HOLD for k in last)
    return out


def judge(row):
    """(verdict, reason) for a results row with measure()'s fields added."""
    failure = row.get("failure")
    if row.get("error"):
        return "NOT TESTED", row["error"]
    if not failure:
        return "NOT TESTED", "no failure in this flight (RPOD_FAILURES=1 not set?)"
    if row.get("sim_errors") or row.get("link_ok") is not True:
        return "NOT TESTED", "simulation or link errors"
    contact = row.get("contact_t")
    if contact is not None and contact <= failure["t"]:
        return "NOT TESTED", "already in contact when it failed"
    if row["min_clearance_m"] <= 0:
        return "UNSAFE", "hit the ISS hull"
    if contact is not None:
        if row.get("abort_t") is not None and row["abort_t"] < contact:
            return "UNSAFE", "touched the ISS after an abort"
        if not row.get("docked"):
            return "UNSAFE", "touched the ISS without docking"
        for _, what, field, low, high, unit in tf.CONTACT_LIMITS:
            v = row.get(field)
            if v is None or not low <= v <= high:
                return "UNSAFE", "%s %s" % (what, "unknown" if v is None else "%.3f %s" % (v, unit))
        return "DOCKED", ""
    if row.get("abort_t") is not None:
        gained = row["end_clearance_m"] - row["abort_clearance_m"]
        if gained >= tf.MIN_RETREAT_M:
            return "BACKED OFF", "%.0f m from the hull at the end" % row["end_clearance_m"]
        return "LOOSE", "aborted, but gained only %.1f m" % gained
    if row["held_last_minute"] and row["end_drift_m"] <= STILL_M:
        return "HELD", "%.1f m from the hull" % row["end_clearance_m"]
    return "LOOSE", "neither docked, holding nor aborted"


def wilson(good, n, z=1.96):
    """95 % interval for a share of `good` out of `n`."""
    p, z2 = good / n, z * z
    middle, half = p + z2 / (2 * n), z * math.sqrt(p * (1 - p) / n + z2 / (4 * n * n))
    return max(0.0, (middle - half) / (1 + z2 / n)), min(1.0, (middle + half) / (1 + z2 / n))


def describe(failure):
    text = failure["kind"].replace("_", " ").replace("lidar", "LIDAR").replace("gps", "GPS").replace(
        "imu", "IMU").replace("iss", "ISS")
    if "thrusters" in failure:
        text += " " + "+".join("T%02d" % i for i in failure["thrusters"])
    for key, unit in (("percent", " %"), ("delay_ms", " ms"), ("duration_s", " s")):
        if key in failure:
            text += ", %g%s" % (failure[key], unit)
    return text


def report(rows):
    tested = [r for r in rows if r["verdict"] != "NOT TESTED"]
    lines = ["# Random failures", ""]
    if tested:
        safe = sum(r["verdict"] in SAFE for r in tested)
        low, high = wilson(safe, len(tested))
        lines += ["Safe: %d of %d flights (%.1f %%; 95 %% interval %.1f to %.1f %%)."
                  % (safe, len(tested), 100.0 * safe / len(tested), 100 * low, 100 * high), ""]
    used = [v for v in VERDICTS if any(r["verdict"] == v for r in rows)]
    lines += ["| Failure | " + " | ".join(used) + " |", "|---|" + "---|" * len(used)]
    for kind in sorted({r["failure"]["kind"] for r in rows if r.get("failure")}):
        of = [r for r in rows if r.get("failure", {}).get("kind") == kind]
        lines.append("| %s | " % describe({"kind": kind})
                     + " | ".join(str(sum(r["verdict"] == v for r in of) or "-") for v in used) + " |")
    lines += ["", "| Seed | Failure | At | Verdict | | Propellant |", "|---|---|---|---|---|---|"]
    for r in sorted(rows, key=lambda r: (VERDICTS.index(r["verdict"]), r.get("seed", 0))):
        f = r.get("failure")
        lines.append("| %s | %s | %s | %s | %s | %s |" % (
            r.get("seed"), describe(f) if f else "-", "%.0f s" % f["t"] if f else "-", r["verdict"], r["reason"] or "-",
            "%.0f kg" % r["prop_used_kg"] if "prop_used_kg" in r else "-"))
    return "\n".join(lines) + "\n"


def analyse(run):
    geometry, rows = tf.viewer_bridge.geometry(), []
    for line in (run / "results.jsonl").read_text().splitlines():
        row = json.loads(line)
        trk = run / ("seed_%s" % row.get("seed")) / "log_rpod.trk"
        if trk.exists():
            row.update(measure(read_trk(trk), geometry))
        else:
            row.setdefault("error", "no truth recording")
        row["verdict"], row["reason"] = judge(row)
        rows.append(row)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", type=Path, help="the Monte Carlo's directory, run_logs/mc_<stamp>")
    a = ap.parse_args()
    if not (a.run / "results.jsonl").exists():
        ap.error("no results.jsonl in %s" % a.run)
    rows = analyse(a.run)
    (a.run / "failures.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    text = report(rows)
    (a.run / "failures.md").write_text(text)
    print(text)
    if all(r["verdict"] == "NOT TESTED" for r in rows):
        return 2
    return int(any(r["verdict"] in ("LOOSE", "UNSAFE") for r in rows))


if __name__ == "__main__":
    sys.exit(main())
