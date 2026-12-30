#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
One-line JSON verdict for a closed-loop run, from the sim's console log and its
truth recording:

    tools/run_summary.py <sim log> [sim/SIM_rpod/RUN_nominal/log_rpod.trk]

Fields: docked (hard mate reached), first-contact conditions (closing speed,
lateral miss, angle; and lateral rate, pitch/yaw and roll misalignment and
rates, the rest of the IDSS initial contact conditions), soft-capture and hard-mate times, hard-mate alignment,
undocking (release_t; separation_speed_mps; undock_cone_deg, the widest angle
off the docking axis from 1 m out until the departure burn is done;
drift_closest_m, the nearest the ports came after it), propellant used, peak ring load, aborts seen, lock-step timeouts, link and
actuator health (rx_bad: corrupt frames from cFS, rx_stale: answers to an
older cycle, commands_rejected: invalid valve on-times; link_ok is false if
rx_bad or commands_rejected is nonzero), and the Monte Carlo dispersions if
the run had RPOD_SEED set (and its random failure, with RPOD_FAILURES=1).

The docking events come from the recording's docking.mech.* channels. For a
recording made before those were logged, they are parsed from the sim's
DockingMechanism console messages instead.
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from trk import read_trk  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
UNDOCK = 7      # GNC_APP_PHASE_UNDOCK
FLOAT = r"(-?[\d.]+(?:e-?\d+)?)"


def _mech_from_log(text, out):
    """Docking events from the DockingMechanism console messages (recordings
    made before docking.mech.* was logged)."""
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


def _mech_from_trk(d, out):
    """Docking events from the recorded docking.mech.* channels (latched at
    each event, -1 times until it happens), last record."""
    last = {k: v[-1] for k, v in d.items() if k.startswith("docking.mech.") and v}
    if last.get("docking.mech.first_contact_t", -1.0) >= 0.0:
        out.update(contact_t=last["docking.mech.first_contact_t"],
                   contact_lateral_m=last["docking.mech.contact_lateral_m"],
                   contact_angle_deg=math.degrees(last["docking.mech.contact_angle_rad"]),
                   contact_speed_mps=last["docking.mech.contact_speed_mps"])
    if last.get("docking.mech.soft_capture_t", -1.0) >= 0.0:
        out["soft_capture_t"] = last["docking.mech.soft_capture_t"]
    if last.get("docking.mech.hard_mate_t", -1.0) >= 0.0:
        out.update(docked=True, hard_mate_t=last["docking.mech.hard_mate_t"],
                   mate_axial_m=last["docking.mech.mate_axial_m"],
                   mate_lateral_m=last["docking.mech.mate_lateral_m"],
                   mate_angle_deg=math.degrees(last["docking.mech.mate_angle_rad"]))


def _contact_state(d, out):
    """The IDSS initial contact conditions (IDSS IDD Rev F, Table 3.3.1.1-2) at
    first contact, from the truth channels' last record at or before it:
    lateral rate of the chaser port in the ISS port frame, and the attitude
    error and relative angular rate in chaser-port axes, split into pitch/yaw
    (the vector sum about X and Y) and roll (about the docking axis, Z)."""
    t = d.get("sys.exec.out.time")
    if not t or "contact_t" not in out or "hw.truth.rel_rate_cp[2]" not in d:
        return
    i = max(0, max((k for k, tk in enumerate(t) if tk <= out["contact_t"] + 1e-9), default=0))
    v = [d["hw.truth.cp_vel_tp[%d]" % k][i] for k in range(3)]
    e = [d["hw.truth.att_err[%d]" % k][i] for k in range(3)]
    w = [d["hw.truth.rel_rate_cp[%d]" % k][i] for k in range(3)]
    out.update(contact_lateral_rate_mps=math.hypot(v[0], v[1]),
               contact_pitchyaw_deg=math.degrees(math.hypot(e[0], e[1])),
               contact_roll_deg=math.degrees(abs(e[2])),
               contact_pitchyaw_rate_dps=math.degrees(math.hypot(w[0], w[1])),
               contact_roll_rate_dps=math.degrees(abs(w[2])))


def _undocking(d, phases, out):
    """How an undocking went, port to port: inside the corridor on the way out,
    and never back near the port afterwards."""
    release = max(d.get("docking.mech.release_t", [-1.0]))
    if release < 0.0:
        return
    out.update(release_t=release, separation_speed_mps=max(d["docking.mech.separation_speed_mps"]))
    t, axial, lateral = d["sys.exec.out.time"], d["hw.truth.axial_m"], d["hw.truth.lateral_m"]
    done = next((k for k in range(1, len(t)) if phases[k - 1] == UNDOCK and phases[k] != UNDOCK), None)
    if done is None:
        return
    out["undock_cone_deg"] = max((math.degrees(math.atan2(lateral[k], axial[k])) for k in range(done)
                                  if t[k] > release and axial[k] > 1.0), default=0.0)
    out["departed_t"] = t[done]
    out["departed_axial_m"] = axial[done]
    out["drift_closest_m"] = min(math.hypot(axial[k], lateral[k]) for k in range(done, len(t)))


def summarize(sim_log, trk_path):
    text = Path(sim_log).read_text(errors="replace")
    out = {"docked": False}

    m = re.search(r"RPOD_DISPERSIONS seed=(\d+) (\{.*\})", text)
    if m:
        out["seed"] = int(m.group(1))
        out["dispersions"] = json.loads(m.group(2))

    m = re.search(r"^RPOD_FAILURE (\{.*\})", text, re.M)
    if m:
        out["failure"] = json.loads(m.group(1))

    d = read_trk(trk_path) if trk_path and Path(trk_path).exists() else None
    if d is not None and "docking.mech.hard_mate_t" in d:
        _mech_from_trk(d, out)
    else:
        _mech_from_log(text, out)
    if d is not None:
        _contact_state(d, out)
    out["sim_errors"] = len(re.findall(r"Traceback \(most recent call last\)", text)) + len(
        re.findall(r"DIAGNOSTIC: (?!Reached termination)", text))

    if d is not None:
        phases = d.get("hw.simlink.gnc_phase", [])
        out["aborted"] = 6 in phases
        out["final_phase"] = phases[-1] if phases else None
        _undocking(d, phases, out)
        out["prop_used_kg"] = round(max(d.get("hw.rcs.prop_used_kg", [0])), 3)
        out["timeouts"] = max(d.get("hw.simlink.timeouts", [0]))
        out["sim_end_t"] = d["sys.exec.out.time"][-1]
        if "docking.mech.peak_ring_load_N" in d:
            out["peak_ring_load_N"] = round(max(d["docking.mech.peak_ring_load_N"]), 1)
        if "hw.simlink.rx_bad" in d:
            for k in ("hw.simlink.rx_bad", "hw.simlink.rx_stale", "hw.rcs.commands_rejected"):
                out[k.split(".")[-1]] = max(d.get(k, [0]))
            out["link_ok"] = out["rx_bad"] == 0 and out["commands_rejected"] == 0
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("log", help="the sim's console log")
    ap.add_argument("trk", nargs="?", default=ROOT / "sim/SIM_rpod/RUN_nominal/log_rpod.trk",
                    help="the truth recording (default: %(default)s)")
    a = ap.parse_args()
    print(json.dumps(summarize(a.log, a.trk)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
