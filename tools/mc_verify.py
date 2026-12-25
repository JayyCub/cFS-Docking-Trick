#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify the mission requirements against a Monte Carlo run.

Each check below is a requirement from docs/REQUIREMENTS.md evaluated on every
case of a results.jsonl (tools/monte_carlo.sh, one tools/run_summary.py
verdict per seed). A requirement passes only if every case meets it; the
report gives the worst case and its margin.

    tools/mc_verify.py run_logs/mc_<stamp>/results.jsonl
    tools/mc_verify.py tests/mc_baseline/seeds_1_20.jsonl     # the committed baseline
    tools/mc_verify.py --scenario long_approach <results.jsonl>   # with its own propellant limit

Exit status 1 if any requirement fails or a case lacks the fields it needs.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ground"))
import scenarios  # noqa: E402

# (requirement, what, field, low, high, unit). A case passes if low <= value <= high.
# The first-contact limits are IDSS IDD Rev F, Table 3.3.1.1-2.
LIMITS = [
    # Verifies: MSN-002
    ("MSN-002", "closing rate at first contact", "contact_speed_mps", 0.05, 0.10, "m/s"),
    # Verifies: MSN-003
    ("MSN-003", "lateral rate at first contact", "contact_lateral_rate_mps", 0.0, 0.04, "m/s"),
    # Verifies: MSN-004
    ("MSN-004", "pitch/yaw rate at first contact", "contact_pitchyaw_rate_dps", 0.0, 0.20, "deg/s"),
    # Verifies: MSN-005
    ("MSN-005", "roll rate at first contact", "contact_roll_rate_dps", 0.0, 0.20, "deg/s"),
    # Verifies: MSN-006
    ("MSN-006", "lateral misalignment at first contact", "contact_lateral_m", 0.0, 0.10, "m"),
    # Verifies: MSN-007
    ("MSN-007", "pitch/yaw misalignment at first contact", "contact_pitchyaw_deg", 0.0, 4.0, "deg"),
    # Verifies: MSN-008
    ("MSN-008", "roll misalignment at first contact", "contact_roll_deg", 0.0, 4.0, "deg"),
    # Verifies: MSN-010
    ("MSN-010", "propellant used", "prop_used_kg", 0.0, 30.0, "kg"),
]


def limits(scenario="nominal"):
    """LIMITS, with the propellant a longer scenario is allowed instead of the nominal approach's."""
    allowed = scenarios.load()[scenario].get("max_prop_kg")
    if allowed is None:
        return LIMITS
    # Verifies: MSN-012
    return [("MSN-012", what, field, lo, allowed, unit) if field == "prop_used_kg" else (req, what, field, lo, hi, unit)
            for req, what, field, lo, hi, unit in LIMITS]


def flag_checks(row):
    """Boolean requirements: (requirement, what, passed or None if unknown)."""
    soft = row.get("soft_capture_t")
    hard = row.get("hard_mate_t")
    contact = row.get("contact_t")
    return [
        # Verifies: MSN-001
        ("MSN-001", "hard mate, no abort, no sim errors",
         bool(row.get("docked")) and not row.get("aborted") and row.get("sim_errors", 1) == 0),
        # Verifies: MSN-009
        ("MSN-009", "soft capture before hard mate, after first contact",
         None if contact is None else soft is not None and contact <= soft <= (hard if hard is not None else soft)),
        # Verifies: IF-003
        ("IF-003", "no lock-step timeouts, corrupt frames or rejected commands",
         None if "link_ok" not in row else row.get("timeouts", 1) == 0 and bool(row["link_ok"])),
    ]


def verify(rows, checks=LIMITS):
    """[(requirement, what, verdict, detail)]; verdict is PASS, FAIL or MISSING."""
    out = []
    for req, what, field, lo, hi, unit in checks:
        vals = [(r.get(field), r.get("seed")) for r in rows]
        missing = [s for v, s in vals if not isinstance(v, (int, float))]
        if missing:
            out.append((req, what, "MISSING", f"no {field} for seed(s) {missing}"))
            continue
        bad = [(v, s) for v, s in vals if not lo <= v <= hi]

        def margin(v):          # distance inside the band; a limit of 0 below is not a bound
            return hi - v if lo <= 0 else min(v - lo, hi - v)
        worst_v, worst_s = min(bad or vals, key=lambda b: margin(b[0]))
        rng = f"{lo:g}-{hi:g}" if lo > 0 else f"<= {hi:g}"
        detail = (f"{len(bad)}/{len(rows)} outside {rng} {unit}; worst {worst_v:.4g} (seed {worst_s})" if bad
                  else f"all {len(rows)} within {rng} {unit}; worst {worst_v:.4g} (seed {worst_s})")
        out.append((req, what, "FAIL" if bad else "PASS", detail))
    per = {}
    for r in rows:
        for req, what, ok in flag_checks(r):
            per.setdefault((req, what), []).append((ok, r.get("seed")))
    for (req, what), res in per.items():
        unknown = [s for ok, s in res if ok is None]
        failed = [s for ok, s in res if ok is False]
        if unknown:
            out.append((req, what, "MISSING", f"not recorded for seed(s) {unknown}"))
        elif failed:
            out.append((req, what, "FAIL", f"{len(failed)}/{len(res)} failed: seed(s) {failed}"))
        else:
            out.append((req, what, "PASS", f"all {len(res)}"))
    return sorted(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("results", help="results.jsonl from tools/monte_carlo.sh")
    ap.add_argument("--scenario", default="nominal", choices=sorted(scenarios.load()), metavar="NAME",
                    help="the scenario flown (default %(default)s)")
    a = ap.parse_args()
    with open(a.results) as f:
        rows = [json.loads(line) for line in f if line.strip()]
    if not rows:
        ap.error(f"{a.results}: no cases")
    report = verify(rows, limits(a.scenario))
    for req, what, verdict, detail in report:
        print(f"{verdict:<8} {req:<8} {what:<44} {detail}")
    bad = sum(v != "PASS" for _, _, v, _ in report)
    print(f"\n{len(rows)} cases, {len(report)} requirements: "
          + ("all verified" if not bad else f"{bad} not verified"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
