#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Turn a truth recording (log_rpod.trk) into a replay of the 3D view, and
optionally a static web site that plays it with no server code.

    tools/make_replay.py run_logs/mc_<stamp>/seed_1/log_rpod.trk --site /tmp/site
    python3 -m http.server -d /tmp/site 8765       # then open http://localhost:8765/

The replay holds the messages the viewer gets live (built by
ground/viewer_bridge.py), at --rate samples a second, plus the run's verdict
from tools/run_summary.py. The sim log and the flight recorder files that
tools/closed_loop.sh leaves beside the recording are picked up by themselves.

Recorded as is: ranges, attitudes, rates, propellant, ring loads, docking
mode, GNC phase, star tracker head, link state, ISS attitude and CMG momentum.

Derived from recorded values:
  vehicle positions   from the CoM position, attitudes and port offset
  ring extension      from the docking mode and the mechanism's retraction
                      rate (sim/SIM_rpod/Modified_data/docking.py)
  capture latches     from the docking mode (not shown during first contact)
  Sun direction       low-precision solar ephemeris at the sim's epoch
                      (time_environment.py) in the recorded orbit frame
  thruster plumes     the valve on-times the flight software COMMANDED, from
                      the flight recorder; none without recorder files

Not in a recording, so not shown: soft-capture ring deflection, ISS attitude
control saturation and desaturation flags, hand controllers, and everything
the flight software believed (the live view's right-hand column).

The sim's scripts (geometry, docking settings, epoch) are read from this
checkout, so convert a recording with the version that made it.
"""

import argparse
import datetime
import json
import math
import os
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "ground"))
import fdr_decode  # noqa: E402
import mission_db as db  # noqa: E402
import viewer_bridge  # noqa: E402
from run_summary import summarize  # noqa: E402
from trk import read_trk  # noqa: E402

VIEWER = ROOT / "ground" / "viewer"
SIM_DATA = ROOT / "sim" / "SIM_rpod" / "Modified_data"

# The message keys the viewer reads, with the decimals kept for each
FIELDS = {
    "axial": 4, "lateral": 4, "closing": 5, "att_err": 5, "rate_cp": 6, "alt": 0, "n": 9, "prop": 3,
    "phase": 0, "mech": 0, "engaged": 0, "rtt": 1, "st_head": 0, "ring_load": 1, "peak_load": 1,
    "extend": 4, "latched": 0, "rcs": 3, "rcs_health": 3, "cmg_h": 1, "iss_att_err": 6, "sun": 5,
    "dragon_p": 4, "dragon_q": 6, "iss_p": 4, "iss_q": 6, "ring_disp": 4, "ring_tilt": 5,
}
# Run facts taken from run_summary's verdict
RUN_FACTS = ("docked", "seed", "contact_t", "contact_speed_mps", "contact_lateral_m", "contact_angle_deg",
             "soft_capture_t", "hard_mate_t", "mate_lateral_m", "mate_angle_deg", "prop_used_kg",
             "peak_ring_load_N", "aborted")
MODE_COMPLIANT, MODE_SOFT, MODE_RETRACTING, MODE_MATED = 1, 2, 3, 4      # past MATED: undocking
REQUIRED = ["sys.exec.out.time", "docking.mech.mode", "dragon.dyn_body.mass.composite_properties.position[2]"] + [
    "hw.truth.%s[%d]" % (name, i) for name, n in (("chaser_cm_L", 3), ("cp_pos_tp", 3), ("q_L_B", 4), ("q_L_T", 4))
    for i in range(n)]


def rotate(q, v):
    """v turned by the Hamilton quaternion [x, y, z, w] (body -> LVLH)."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return [v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx]


def vehicle_origins(q_b, q_t, chaser_cm_l, dragon_cm, cp_pos_tp, g):
    """Structural origins of Dragon and the ISS in LVLH (what the live view
    gets as hw.truth.chaser_origin_L / iss_origin_L). Dragon's follows from
    its CoM; the ISS's from where its port is relative to Dragon's, which
    holds whatever the ISS's mass properties are (they change at hard mate)."""
    dragon = [c - r for c, r in zip(chaser_cm_l, rotate(q_b, dragon_cm))]
    port = [p + r for p, r in zip(dragon, rotate(q_b, g["DRAGON_PORT_POS"]))]
    T = g["ISS_PORT_T"]
    # ISS structural vector from the ISS origin to Dragon's port
    rel = [g["ISS_PORT_POS"][i] + sum(T[i][k] * cp_pos_tp[k] for k in range(3)) for i in range(3)]
    iss = [p - r for p, r in zip(port, rotate(q_t, rel))]
    return dragon, iss


def sun_inertial(when):
    """Unit vector to the Sun, Earth-centred inertial, at UTC datetime `when`
    (Astronomical Almanac low-precision formula, about half a degree here)."""
    n = (when - datetime.datetime(2000, 1, 1, 12)).total_seconds() / 86400.0
    g = math.radians(357.528 + 0.9856003 * n)
    lam = math.radians(280.460 + 0.9856474 * n + 1.915 * math.sin(g) + 0.020 * math.sin(2 * g))
    eps = math.radians(23.439 - 4e-7 * n)
    return [math.cos(lam), math.cos(eps) * math.sin(lam), math.sin(eps) * math.sin(lam)]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(a):
    m = math.sqrt(sum(x * x for x in a))
    return [x / m for x in a]


def lvlh_from_inertial(r, v, vector):
    """`vector` (inertial) in the LVLH frame of a body at position r, velocity v."""
    z = _unit([-x for x in r])
    y = _unit([-x for x in _cross(r, v)])
    x = _cross(y, z)
    return [sum(a * b for a, b in zip(axis, vector)) for axis in (x, y, z)]


def _setting(path, pattern):
    m = re.search(pattern, path.read_text(), re.MULTILINE)
    if not m:
        raise ValueError("%s: could not find %r" % (path, pattern))
    return m.groups()


def sim_settings():
    """The docking mechanism's retraction timing and the scenario's epoch, from
    the sim's own scripts."""
    number = r"\s*=\s*([\d.]+)"
    y, mo, d, h, mi, s = _setting(SIM_DATA / "time_environment.py",
                                  r"set_date_and_time\(\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*([\d.]+)")
    return {
        "gain_ramp_s": float(_setting(SIM_DATA / "docking.py", r"^m\.gain_ramp_s" + number)[0]),
        "retract_rate_mps": float(_setting(SIM_DATA / "docking.py", r"^m\.retract_rate_mps" + number)[0]),
        "epoch": datetime.datetime(int(y), int(mo), int(d), int(h), int(mi)) +
                 datetime.timedelta(seconds=float(s)),
    }


def commanded_levels(fdr_files):
    """{SimLink seq: [on-time in seconds per thruster]} from the flight
    recorder's THRUSTER_CMD packets."""
    cmds = {}
    for path in fdr_files:
        buf = Path(path).read_bytes()
        start = fdr_decode.find_first_packet(buf) if buf[:4] == b"cFE1" else None
        if start is None:
            raise ValueError("%s: not a flight recorder file" % path)
        for mid, pkt in fdr_decode.packets(buf, start):
            if mid == db.SIM_IO_THRUSTER_CMD_MID and len(pkt) - db.TLM_HDR_LEN >= db.THRUSTER_CMD.struct.size:
                row = db.THRUSTER_CMD.struct.unpack_from(pkt, db.TLM_HDR_LEN)
                cmds[row[0]] = row[4:4 + db.N_THRUSTERS]
    return cmds


def _round(value, digits):
    if value is None:
        return None
    if isinstance(value, list):
        out = [_round(v, digits) for v in value]
        return None if None in out else out
    return int(round(value)) if digits == 0 else round(value, digits)


def build_replay(data, g, settings, rate_hz=5.0, tail_s=60.0, cmds=None):
    """(sample times, {field: column}) from a recording. tail_s: seconds kept
    after a docking's hard mate (None = all)."""
    missing = [c for c in REQUIRED if c not in data]
    if missing:
        raise ValueError("the recording has no " + ", ".join(missing))
    t = data["sys.exec.out.time"]
    if not t:
        raise ValueError("the recording is empty")
    end = len(t)
    mate = data.get("docking.mech.hard_mate_t", [-1.0])[-1]
    mode = data["docking.mech.mode"]
    if tail_s is not None and mate >= 0.0 and max(mode) <= MODE_MATED:       # an undocking is kept whole
        end = next((k for k, tk in enumerate(t) if tk > mate + tail_s), end)

    # every rate_hz-th of a second, and always the last record
    picks, due = [], t[0]
    for k in range(end):
        if t[k] >= due - 1e-6:
            picks.append(k)
            due = t[k] + 1.0 / rate_hz
    if picks[-1] != end - 1:
        picks.append(end - 1)

    cycle = t[1] - t[0] if len(t) > 1 else 0.2
    retract_start = next((t[k] for k in range(len(t)) if mode[k] == MODE_RETRACTING), None)
    vec = lambda name, k, n=3: [data["%s[%d]" % (name, i)][k] for i in range(n)]
    iss_r = "iss.dyn_body.composite_body.state.trans.position"
    has_orbit = iss_r + "[0]" in data and len(t) > 1

    # recordings made before failures could be injected have no health channel
    healthy = [1.0] * len(t)
    channels = [data.get("hw.rcs.health[%d]" % i, healthy) for i in range(db.N_THRUSTERS)]

    def health(k):
        return [c[k] for c in channels]

    columns = {key: [] for key in FIELDS}
    for n, k in enumerate(picks):
        values = {v: data[v][k] for v in viewer_bridge._VARS if v in data}
        values.update({"trick_sys.sched.time_tics": t[k], "trick_sys.sched.time_tic_value": 1.0})

        def put(name, seq):
            values.update({"%s[%d]" % (name, i): v for i, v in enumerate(seq)})

        dragon, iss = vehicle_origins(
            vec("hw.truth.q_L_B", k, 4), vec("hw.truth.q_L_T", k, 4), vec("hw.truth.chaser_cm_L", k),
            vec("dragon.dyn_body.mass.composite_properties.position", k), vec("hw.truth.cp_pos_tp", k), g)
        put("hw.truth.chaser_origin_L", dragon)
        put("hw.truth.iss_origin_L", iss)

        m = mode[k]
        if m >= MODE_MATED:
            values["docking.mech.extend_now_m"] = 0.0
        elif m == MODE_RETRACTING:
            moving = max(0.0, t[k] - retract_start - settings["gain_ramp_s"])
            values["docking.mech.extend_now_m"] = max(0.0, g["RING_EXTEND"] - settings["retract_rate_mps"] * moving)
        else:
            values["docking.mech.extend_now_m"] = g["RING_EXTEND"]
        if m != MODE_COMPLIANT:
            # all three must hold to reach soft capture; the hooks take over at hard mate
            put("docking.mech.latched", [1 if m in (MODE_SOFT, MODE_RETRACTING) else 0] * 3)

        if has_orbit:
            a, b = max(k - 1, 0), min(k + 1, len(t) - 1)
            vel = [(q - p) / (t[b] - t[a]) for p, q in zip(vec(iss_r, a), vec(iss_r, b))]
            sun = sun_inertial(settings["epoch"] + datetime.timedelta(seconds=t[k]))
            put("hw.truth.sun_dir_L", lvlh_from_inertial(vec(iss_r, k), vel, sun))

        if cmds:
            # mean commanded duty over the cycles this sample stands for, less
            # what an injected failure took away
            stop = picks[n + 1] if n + 1 < len(picks) else k + 1
            on = [(cmds.get(data["hw.simlink.seq"][i]), i) for i in range(k, stop)]
            on = [[s * h for s, h in zip(c, health(i))] for c, i in on if c]
            if on:
                put("hw.rcs.level", [min(1.0, sum(c[i] for c in on) / len(on) / cycle)
                                     for i in range(len(on[0]))])

        snap = viewer_bridge.snapshot_from_vars(values)
        for key, digits in FIELDS.items():
            columns[key].append(_round(snap.get(key), digits))

    if all(v is None or set(v) == {1.0} for v in columns["rcs_health"]):
        del columns["rcs_health"]       # nothing failed: the viewer takes a missing one as healthy
    fields = {key: col for key, col in columns.items() if any(v is not None for v in col)}
    return [round(t[k], 3) for k in picks], fields


def beside(trk, pattern):
    """The files matching pattern next to the recording."""
    return sorted(Path(trk).resolve().parent.glob(pattern))


def make_replay(trk, sim_log=None, fdr=None, rate_hz=5.0, tail_s=60.0):
    """The replay document. sim_log None: look beside the recording. fdr None:
    likewise; an empty list: no thruster plumes."""
    if sim_log is None:
        logs = beside(trk, "closed_loop*_sim.log")
        sim_log = logs[0] if len(logs) == 1 else None
    if fdr is None:
        fdr = beside(trk, "closed_loop*_fdr/fdr_gnc*.dat")
    data = read_trk(trk)
    cmds = commanded_levels(fdr)
    t, fields = build_replay(data, viewer_bridge.geometry(), sim_settings(), rate_hz, tail_s, cmds)
    verdict = summarize(sim_log if sim_log else os.devnull, trk)
    run = {k: round(v, 4) if isinstance(v, float) else v for k, v in verdict.items() if k in RUN_FACTS}
    return {"format": "rpod-replay", "version": 1, "run": run,
            "phases": {str(k): v for k, v in db.PHASES.items()}, "t": t, "fields": fields}


def replay_page(html):
    """The live viewer's page marked as a replay of replay.json."""
    for old, new in (('<meta charset="utf-8">',
                      '<meta charset="utf-8">\n<meta name="rpod-replay" content="replay.json">\n'
                      '<meta name="description" content="Replay of a simulated Dragon docking to the ISS.">'),
                     ("<title>Dragon / ISS — 3D view</title>",
                      "<title>Dragon / ISS docking — simulation replay</title>")):
        if old not in html:
            raise ValueError("ground/viewer/index.html no longer has %r" % old)
        html = html.replace(old, new)
    # no console behind a static page
    return re.sub(r"\s*<nav class=\"nav\">.*?</nav>", "", html, flags=re.DOTALL)


def write_json(path, doc):
    Path(path).write_text(json.dumps(doc, separators=(",", ":"), allow_nan=False), encoding="utf-8")
    return Path(path).stat().st_size


def build_site(site, doc):
    """Write everything a static host needs into site/. Returns its bytes."""
    site = Path(site).resolve()
    if site == VIEWER or VIEWER in site.parents:
        raise ValueError("--site must not be inside ground/viewer")
    site.mkdir(parents=True, exist_ok=True)
    (site / "index.html").write_text(replay_page((VIEWER / "index.html").read_text(encoding="utf-8")),
                                     encoding="utf-8")
    for js in VIEWER.glob("*.js"):
        shutil.copyfile(js, site / js.name)
    for folder in ("vendor", "assets"):
        shutil.copytree(VIEWER / folder, site / folder, dirs_exist_ok=True)
    for name in ("LICENSE", "NOTICE", "THIRD_PARTY.md"):
        shutil.copyfile(ROOT / name, site / name)
    write_json(site / "geometry.json", viewer_bridge.geometry())
    write_json(site / "replay.json", doc)
    (site / ".nojekyll").write_text("")     # GitHub Pages: serve the files as they are
    return sum(p.stat().st_size for p in site.rglob("*") if p.is_file())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.strip(), formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("trk", type=Path, help="truth recording (log_rpod.trk)")
    ap.add_argument("-o", "--out", type=Path, help="write the replay JSON here")
    ap.add_argument("--site", type=Path, help="assemble a static web site in this directory")
    ap.add_argument("--log", type=Path, help="the run's sim console log (default: closed_loop*_sim.log beside trk)")
    ap.add_argument("--fdr", type=Path, nargs="*",
                    help="flight recorder fdr_gnc*.dat files (default: those beside trk); "
                         "give none to leave out thruster plumes")
    ap.add_argument("--rate", type=float, default=5.0, help="samples per sim second (default: %(default)s)")
    ap.add_argument("--tail", type=float, default=60.0,
                    help="seconds kept after hard mate (default: %(default)s); negative keeps everything")
    a = ap.parse_args(argv)
    if not a.out and not a.site:
        ap.error("give --out, --site or both")
    if not a.rate > 0:
        ap.error("--rate must be positive")
    missing = [f for f in [a.trk, a.log] + (a.fdr or []) if f and not f.is_file()]
    if missing:
        ap.error("no such file: " + ", ".join(map(str, missing)))
    try:
        doc = make_replay(a.trk, a.log, a.fdr, a.rate, None if a.tail < 0 else a.tail)
        if a.out:
            print("%s: %d samples, %.0f kB" % (a.out, len(doc["t"]), write_json(a.out, doc) / 1e3))
        if a.site:
            total = build_site(a.site, doc)
            print("%s: site %.1f MB, replay.json %d samples, %.0f kB" %
                  (a.site, total / 1e6, len(doc["t"]), (a.site / "replay.json").stat().st_size / 1e3))
    except (ValueError, OSError) as e:
        print("make_replay: %s" % e, file=sys.stderr)
        return 1
    if "rcs" not in doc["fields"]:
        print("note: no flight recorder commands, so the replay shows no thruster plumes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
