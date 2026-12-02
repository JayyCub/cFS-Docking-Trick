#!/usr/bin/env python3
"""
One-line JSON verdict for a closed-loop run, from the sim's console log and its
truth recording:

    tools/run_summary.py <sim log> [sim/SIM_rpod/RUN_nominal/log_rpod.trk]

Fields: docked (hard mate reached), first-contact conditions (closing speed,
lateral miss, angle), soft-capture and hard-mate times, hard-mate alignment,
propellant used, peak ring load, aborts seen, lock-step timeouts, and the
Monte Carlo dispersions if the run had RPOD_SEED set.
"""

import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from trk import read_trk  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
FLOAT = r"(-?[\d.]+(?:e-?\d+)?)"


def summarize(sim_log, trk_path):
    text = Path(sim_log).read_text(errors="replace")
    out = {"docked": False}

    m = re.search(r"RPOD_DISPERSIONS seed=(\d+) (\{.*\})", text)
    if m:
        out["seed"] = int(m.group(1))
        out["dispersions"] = json.loads(m.group(2))

    m = re.search(r"t=" + FLOAT + r" STOWED -> COMPLIANT \(port axial " + FLOAT + r" m, lateral " + FLOAT +
                  r" m, angle " + FLOAT + r" deg, rel speed " + FLOAT, text)
    if m:
        out.update(contact_t=float(m.group(1)), contact_lateral_m=float(m.group(3)),
                   contact_angle_deg=float(m.group(4)), contact_speed_mps=float(m.group(5)))
    m = re.search(r"t=" + FLOAT + r" COMPLIANT -> SOFT_CAPTURE", text)
    if m:
        out["soft_capture_t"] = float(m.group(1))
    m = re.search(r"t=" + FLOAT + r" HARD MATE \(axial " + FLOAT + r" m, lateral " + FLOAT + r" m, angle " + FLOAT,
                  text)
    if m:
        out.update(docked=True, hard_mate_t=float(m.group(1)), mate_axial_m=float(m.group(2)),
                   mate_lateral_m=float(m.group(3)), mate_angle_deg=float(m.group(4)))
    out["sim_errors"] = len(re.findall(r"Traceback \(most recent call last\)", text)) + len(
        re.findall(r"DIAGNOSTIC: (?!Reached termination)", text))

    if trk_path and Path(trk_path).exists():
        d = read_trk(trk_path)
        phases = d.get("hw.simlink.gnc_phase", [])
        out["aborted"] = 6 in phases
        out["final_phase"] = phases[-1] if phases else None
        out["prop_used_kg"] = round(max(d.get("hw.rcs.prop_used_kg", [0])), 3)
        out["timeouts"] = max(d.get("hw.simlink.timeouts", [0]))
        out["sim_end_t"] = d["sys.exec.out.time"][-1]
    return out


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    trk = sys.argv[2] if len(sys.argv) > 2 else ROOT / "sim/SIM_rpod/RUN_nominal/log_rpod.trk"
    print(json.dumps(summarize(sys.argv[1], trk)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
