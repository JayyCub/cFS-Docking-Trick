#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare a Monte Carlo run against a baseline run, statistically.

Closed-loop runs are not bit-repeatable (the ground's GO goes out on wall-clock
time), so a change to flight software or the simulation is judged against a
baseline's distribution, not its exact numbers. A metric is flagged when its
mean moves by more than --sigma baseline standard deviations, or its spread
grows by more than --spread times. Any lost docking, any abort or any case
with link or sim errors fails the comparison outright.

    tools/mc_compare.py BASELINE.jsonl NEW.jsonl [--sigma 1.0] [--spread 2.0]

Both files are tools/monte_carlo.sh results (run_logs/mc_<stamp>/results.jsonl).
Exit status 0 when the new run matches the baseline, 1 when it does not.
"""

import argparse
import json
import math
import statistics
import sys

# Outcome metrics, in report order; lower is not necessarily better, so the
# check is two-sided.
METRICS = (
    ("contact_speed_mps", "m/s", 4),
    ("contact_lateral_m", "m", 4),
    ("contact_angle_deg", "deg", 2),
    ("mate_lateral_m", "m", 5),
    ("mate_angle_deg", "deg", 3),
    ("peak_ring_load_N", "N", 0),
    ("prop_used_kg", "kg", 2),
    ("contact_t", "s", 1),
    ("hard_mate_t", "s", 1),
)


def load(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def summary(rows, key):
    vals = [r[key] for r in rows if isinstance(r.get(key), (int, float)) and math.isfinite(r[key])]
    if len(vals) < 2:
        return None
    return statistics.mean(vals), statistics.stdev(vals), len(vals)


def outcomes(rows):
    return {
        "cases": len(rows),
        "docked": sum(1 for r in rows if r.get("docked")),
        "aborted": sum(1 for r in rows if r.get("aborted")),
        "errors": sum(1 for r in rows if r.get("error") or r.get("sim_errors") or not r.get("link_ok", True)),
    }


def compare(base, new, sigma, spread):
    """Returns (report lines, list of failures)."""
    lines, fails = [], []
    ob, on = outcomes(base), outcomes(new)
    lines.append(f"{'':22s} {'baseline':>22s} {'new':>22s}")
    for k in ("cases", "docked", "aborted", "errors"):
        lines.append(f"{k:22s} {ob[k]:>22d} {on[k]:>22d}")
    if on["docked"] < on["cases"]:
        fails.append(f"{on['cases'] - on['docked']} case(s) did not dock")
    if on["aborted"]:
        fails.append(f"{on['aborted']} case(s) aborted")
    if on["errors"]:
        fails.append(f"{on['errors']} case(s) with link, sim or summary errors")
    lines.append("")
    lines.append(f"{'metric':22s} {'baseline mean ± sd':>22s} {'new mean ± sd':>22s}  shift/sd  spread")
    for key, unit, dec in METRICS:
        sb, sn = summary(base, key), summary(new, key)
        if sb is None or sn is None:
            continue
        (mb, db, _), (mn, dn, _) = sb, sn
        shift = abs(mn - mb) / db if db > 0 else (0.0 if mn == mb else math.inf)
        ratio = dn / db if db > 0 else (1.0 if dn == 0 else math.inf)
        flag = ""
        if shift > sigma:
            flag += "  MEAN"
            fails.append(f"{key}: mean moved {shift:.2f} sd ({mb:.{dec}f} -> {mn:.{dec}f} {unit})")
        if ratio > spread:
            flag += "  SPREAD"
            fails.append(f"{key}: spread grew {ratio:.2f}x ({db:.{dec}f} -> {dn:.{dec}f} {unit})")
        lines.append(f"{key:22s} {f'{mb:.{dec}f} ± {db:.{dec}f}':>22s} {f'{mn:.{dec}f} ± {dn:.{dec}f}':>22s}"
                     f"  {shift:8.2f}  {ratio:6.2f}{flag}")
    return lines, fails


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("baseline")
    ap.add_argument("new")
    ap.add_argument("--sigma", type=float, default=1.0, help="largest mean shift, in baseline sd (default 1)")
    ap.add_argument("--spread", type=float, default=2.0, help="largest sd growth factor (default 2)")
    a = ap.parse_args(argv)
    lines, fails = compare(load(a.baseline), load(a.new), a.sigma, a.spread)
    print("\n".join(lines))
    print()
    if fails:
        print("DIFFERS from the baseline:")
        for f in fails:
            print("  " + f)
        return 1
    print(f"MATCHES the baseline (means within {a.sigma:g} sd, spread within {a.spread:g}x)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
