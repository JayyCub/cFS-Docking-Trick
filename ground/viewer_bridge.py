# SPDX-License-Identifier: Apache-2.0
"""
Viewer side of the ground console: connects to the Trick simulation's
variable server and streams the truth state the 3D viewer draws, serves the
viewer's static files, and passes the crew hand controllers and the operator's
injected thruster failures back to the sim.

Truth only goes to the viewer. Flight software never sees any of this; it
gets sensor readings over SimLink. The viewer shows both, side by side.

Used by console_server.py:
    viewer_bridge.start()                      # background thread
    viewer_bridge.handle_get(handler)          # True if the path was ours
    viewer_bridge.handle_post(handler, body)   # True if the path was ours
"""

import datetime
import functools
import json
import math
import os
import re
import socket
import threading
import time
from pathlib import Path

import http_static
import sse

ROOT = Path(__file__).resolve().parent.parent      # repository root
VIEWER_DIR = Path(__file__).resolve().parent / "viewer"
GEOMETRY_PY = ROOT / "sim" / "SIM_rpod" / "Modified_data" / "geometry.py"
EPOCH_PY = ROOT / "sim" / "SIM_rpod" / "Modified_data" / "time_environment.py"
MC_VERIFY_PY = ROOT / "tools" / "mc_verify.py"      # the contact limits

TRICK_HOST = os.environ.get("RPOD_VS_HOST", "127.0.0.1")
TRICK_PORT = int(os.environ.get("RPOD_VS_PORT", "7777"))
CYCLE_S = 0.05
# The viewer re-sends a deflected stick every second; one not heard about
# for this long is centred, so a closed tab or lost release can't leave
# the crew stick held over in the sim.
HC_TIMEOUT_S = 2.5
# Thrusters whose health may be set: T00-T03 are disabled in the sim and in
# flight software.
SETTABLE_THRUSTERS = range(4, 16)

# name in the JSON -> Trick variable (arrays expanded below)
_SCALARS = {
    "tics": "trick_sys.sched.time_tics",
    "tic_value": "trick_sys.sched.time_tic_value",
    "axial": "hw.truth.axial_m",
    "lateral": "hw.truth.lateral_m",
    "closing": "hw.truth.closing_mps",
    "lat_rate": "hw.truth.lateral_rate_mps",
    "att_err": "hw.truth.att_err_mag",
    "alt": "hw.truth.altitude_m",
    "n": "hw.truth.mean_motion",
    "prop": "hw.rcs.prop_used_kg",
    "mass": "dragon.dyn_body.mass.composite_properties.mass",
    "phase": "hw.simlink.gnc_phase",
    "engaged": "hw.simlink.engaged",
    "seq": "hw.simlink.seq",
    "rtt": "hw.simlink.last_rtt_ms",
    "timeouts": "hw.simlink.timeouts",
    "valid": "hw.sensors.valid",
    "st_head": "hw.sensors.st_head_used",
    "mech": "docking.mech.mode",
    "mech_flags": "docking.mech.mech_flags",
    "ring_load": "docking.mech.ring_load_N",
    "peak_load": "docking.mech.peak_ring_load_N",
    "extend": "docking.mech.extend_now_m",
    "iss_sat": "hw.iss_acs.saturated",
    "iss_desat": "hw.iss_acs.desat_active",
    # latched by the mechanism at each docking event (-1 times until then)
    "contact_t": "docking.mech.first_contact_t",
    "contact_speed": "docking.mech.contact_speed_mps",
    "contact_lateral": "docking.mech.contact_lateral_m",
    "contact_angle": "docking.mech.contact_angle_rad",
    "soft_capture_t": "docking.mech.soft_capture_t",
    "hard_mate_t": "docking.mech.hard_mate_t",
}
_ARRAYS = {
    "dragon_p": ("hw.truth.chaser_origin_L", 3),
    "dragon_q": ("hw.truth.q_L_B", 4),
    "iss_p": ("hw.truth.iss_origin_L", 3),
    "iss_q": ("hw.truth.q_L_T", 4),
    "sun": ("hw.truth.sun_dir_L", 3),
    "iss_r_I": ("iss.dyn_body.composite_body.state.trans.position", 3),
    "iss_v_I": ("iss.dyn_body.composite_body.state.trans.velocity", 3),
    "cp_tp": ("hw.truth.cp_pos_tp", 3),
    "rate_cp": ("hw.truth.rel_rate_cp", 3),
    "cp_vel": ("hw.truth.cp_vel_tp", 3),
    "att_vec": ("hw.truth.att_err", 3),
    "ring_disp": ("docking.mech.ring_disp", 3),
    "ring_tilt": ("docking.mech.ring_tilt", 3),
    "latched": ("docking.mech.latched", 3),
    "rcs": ("hw.rcs.level", 16),
    "rcs_health": ("hw.rcs.health", 16),
    "rcs_enabled": ("hw.rcs.enabled", 16),
    "cmg_h": ("hw.iss_acs.cmg_momentum", 3),
    "iss_att_err": ("hw.iss_acs.att_err", 3),
    "thc": ("hw.simlink.thc", 3),
    "rhc": ("hw.simlink.rhc", 3),
}


def _variable_list():
    names, layout = [], []
    for key, var in _SCALARS.items():
        names.append(var)
        layout.append((key, None))
    for key, (var, n) in _ARRAYS.items():
        for i in range(n):
            names.append("%s[%d]" % (var, i))
            layout.append((key, i))
    return names, layout


_VARS, _LAYOUT = _variable_list()

_latest = {"connected": False}
_latest_lock = threading.Lock()
_sock = None
_sock_lock = threading.Lock()
_hc_lock = threading.Lock()
_hc_deflected = False       # the last sticks set through us were off centre
_hc_last = 0.0              # time.monotonic() of the last /viewer/hc


def _snapshot():
    with _latest_lock:
        return dict(_latest)


# /viewer/stream at the variable-server rate; a slow page skips frames
# rather than stalling everyone (the next frame supersedes)
_stream = sse.SSEBroker("truth", snapshot=_snapshot, queue_size=8, on_full="skip", keepalive_s=10.0)


def _publish(snapshot):
    _stream.publish("truth", snapshot)


def _send(cmd):
    with _sock_lock:
        if _sock is None:
            return False
        try:
            _sock.sendall((cmd + "\n").encode())
            return True
        except OSError:
            return False


def _parse(line):
    parts = line.rstrip("\n").split("\t")
    if not parts or parts[0] != "0" or len(parts) - 1 != len(_LAYOUT):
        return None
    values = []
    for raw in parts[1:]:
        try:
            values.append(float(raw.split(" ")[0]))
        except ValueError:
            values.append(float("nan"))
    return _snapshot_from_values(values)


def snapshot_from_vars(values):
    """The viewer message for {Trick variable name, "[i]" included: number};
    an absent variable is None. tools/make_replay.py builds recorded runs'
    messages with this, so a replay and the live view cannot differ."""
    return _snapshot_from_values([float(values.get(v, float("nan"))) for v in _VARS])


def _snapshot_from_values(values):
    """One number per _LAYOUT entry -> the viewer message."""
    snap = {"connected": True}
    for (key, idx), v in zip(_LAYOUT, values):
        if not math.isfinite(v):
            v = None
        if idx is None:
            snap[key] = v
        else:
            snap.setdefault(key, []).append(v)
    # sim time from the scheduler's tick counter (sys.exec.out.time is not
    # visible to the variable server)
    if snap.get("tics") is not None and snap.get("tic_value"):
        snap["t"] = snap["tics"] / snap["tic_value"]
    # only the Earth in the picture needs the orbit: send its attitude instead
    r, v = snap.pop("iss_r_I"), snap.pop("iss_v_I")
    if None not in r + v and "t" in snap:
        snap["ground_q"] = ground_quaternion(r, v, sim_epoch() + datetime.timedelta(seconds=snap["t"]))
    return snap


# ---------------------------------------------------------------------------
# Where on Earth the station is
# ---------------------------------------------------------------------------

@functools.lru_cache(maxsize=1)
def sim_epoch():
    """UTC at sim time 0, from the sim's own script."""
    m = re.search(r"set_date_and_time\(\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*([\d.]+)",
                  EPOCH_PY.read_text())
    if not m:
        raise ValueError("%s: could not find the epoch" % EPOCH_PY)
    return (datetime.datetime(*(int(x) for x in m.groups()[:5])) +
            datetime.timedelta(seconds=float(m.group(6))))


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _unit(a):
    m = math.sqrt(sum(x * x for x in a))
    return [x / m for x in a]


def _turn(v, angle, axis):
    """v in axes turned by angle about axis 1 (y) or 2 (z)."""
    c, s = math.cos(angle), math.sin(angle)
    if axis == 2:
        return [c * v[0] + s * v[1], c * v[1] - s * v[0], v[2]]
    return [c * v[0] - s * v[2], v[1], c * v[2] + s * v[0]]


def earth_fixed(vector, when):
    """`vector` (J2000) in Earth-fixed axes at UTC datetime `when`: IAU 1976
    precession and mean sidereal time. Without nutation and UT1 - UTC it is
    within about 1 km on the ground of the sim's own Earth."""
    days = (when - datetime.datetime(2000, 1, 1, 12)).total_seconds() / 86400.0
    c = days / 36525.0
    arcsec = math.radians(1 / 3600.0)
    zeta = (2306.2181 * c + 0.30188 * c * c) * arcsec
    z = (2306.2181 * c + 1.09468 * c * c) * arcsec
    theta = (2004.3109 * c - 0.42665 * c * c) * arcsec
    gmst = math.radians((280.46061837 + 360.98564736629 * days + 0.000387933 * c * c) % 360.0)
    return _turn(_turn(_turn(vector, -zeta, 2), theta, 1), gmst - z, 2)


def ground_quaternion(r, v, when):
    """[x, y, z, w] turning LVLH vectors into Earth-fixed ones, for a station
    at position r with velocity v (J2000)."""
    down = _unit([-x for x in r])
    right = _unit([-x for x in _cross(r, v)])
    X, Y, Z = (earth_fixed(a, when) for a in (_cross(right, down), right, down))    # columns of the matrix
    # the largest component first keeps it well conditioned
    w4, x4, y4, z4 = (1 + X[0] + Y[1] + Z[2], 1 + X[0] - Y[1] - Z[2], 1 - X[0] + Y[1] - Z[2], 1 - X[0] - Y[1] + Z[2])
    best = max(w4, x4, y4, z4)
    if best == w4:
        q = [Y[2] - Z[1], Z[0] - X[2], X[1] - Y[0], w4]
    elif best == x4:
        q = [x4, Y[0] + X[1], Z[0] + X[2], Y[2] - Z[1]]
    elif best == y4:
        q = [Y[0] + X[1], y4, Z[1] + Y[2], Z[0] - X[2]]
    else:
        q = [Z[0] + X[2], Z[1] + Y[2], z4, X[1] - Y[0]]
    return _unit(q)


def _run():
    global _sock
    while True:
        try:
            s = socket.create_connection((TRICK_HOST, TRICK_PORT), timeout=2.0)
        except OSError:
            with _latest_lock:
                _latest["connected"] = False
            time.sleep(2.0)
            continue
        s.settimeout(5.0)
        with _sock_lock:
            _sock = s
        print("[VIEWER] connected to the Trick variable server at %s:%d" % (TRICK_HOST, TRICK_PORT), flush=True)
        _send('trick.var_set_client_tag("rpod_viewer")')
        _send("trick.var_pause()")
        _send("trick.var_ascii()")
        for v in _VARS:
            _send('trick.var_add("%s")' % v)
        _send("trick.var_cycle(%g)" % CYCLE_S)
        _send("trick.var_unpause()")
        buf = b""
        try:
            while True:
                chunk = s.recv(65536)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    snap = _parse(line.decode(errors="replace"))
                    if snap is not None:
                        with _latest_lock:
                            _latest.clear()
                            _latest.update(snap)
                        _publish(snap)
        except OSError:
            pass
        with _sock_lock:
            _sock = None
        try:
            s.close()
        except OSError:
            pass
        with _latest_lock:
            _latest["connected"] = False
        _publish({"connected": False})
        print("[VIEWER] Trick variable server disconnected; retrying", flush=True)
        time.sleep(1.0)


def _set_sticks(thc, rhc):
    ok = True
    for i in range(3):
        ok &= _send('trick.var_set("hw.simlink.thc[%d]", %.4f)' % (i, thc[i]))
        ok &= _send('trick.var_set("hw.simlink.rhc[%d]", %.4f)' % (i, rhc[i]))
    return ok


def hc_check(now):
    """Centre the sticks if they were left deflected and the viewer has gone
    quiet. Returns True when it centred them."""
    global _hc_deflected
    with _hc_lock:
        if not _hc_deflected or now - _hc_last < HC_TIMEOUT_S:
            return False
        if not _set_sticks([0.0] * 3, [0.0] * 3):
            return False
        _hc_deflected = False
    print("[VIEWER] hand controllers silent for %.1f s: centred" % HC_TIMEOUT_S, flush=True)
    return True


def _set_health(health):
    """{thruster: 0..1} to the sim. Unlike the sticks these have no timeout:
    a failure stays until it is changed or the flight ends."""
    ok = True
    for i, value in health.items():
        ok &= _send('trick.var_set("hw.rcs.health[%d]", %.4f)' % (i, value))
    return ok


def _hc_watchdog():
    while True:
        time.sleep(0.5)
        hc_check(time.monotonic())


def start():
    threading.Thread(target=_run, daemon=True, name="trick-vs").start()
    threading.Thread(target=_hc_watchdog, daemon=True, name="hc-watchdog").start()


def geometry():
    """Vehicle geometry for the viewer, read from the sim's own geometry.py so
    the two can never disagree."""
    ns = {"math": math}
    exec(compile(GEOMETRY_PY.read_text(), str(GEOMETRY_PY), "exec"), ns)
    keys = ["DRAGON_PORT_POS", "DRAGON_PORT_T", "DRACO", "LIDAR_POS", "ISS_PORT_POS", "ISS_PORT_T", "ISS_CM",
            "DRAGON_DRY_CM", "RING_EXTEND", "ISS_HULL", "DRAGON_HULL", "CHASER_PETALS_DEG", "TARGET_PETALS_DEG",
            "RIM_RADIUS", "PETAL_BASE_R", "PETAL_HALF_SPAN", "PETAL_HEIGHT", "PETAL_TIP_HALF_WIDTH",
            "LATCH_RADIUS", "LATCH_HEIGHT", "CHASER_LATCH_DEG", "TARGET_STRIKER_DEG"]
    g = {k: ns[k] for k in keys}
    g["chaser_interface"] = ns["interface_segments"](ns["CHASER_PETALS_DEG"])
    g["target_interface"] = ns["interface_segments"](ns["TARGET_PETALS_DEG"])
    return g


def contact_limits():
    """The first-contact limits the manual docking score judges against, read
    from tools/mc_verify.py LIMITS, so the page holds no copy of them."""
    ns = {"__name__": "mc_verify", "__file__": str(MC_VERIFY_PY)}
    exec(compile(MC_VERIFY_PY.read_text(), str(MC_VERIFY_PY), "exec"), ns)
    return {field: {"low": low, "high": high, "unit": unit}
            for _, _, field, low, high, unit in ns["LIMITS"] if field.startswith("contact_")}


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

def _json(h, obj, code=200):
    body = json.dumps(obj).encode()
    h.send_response(code)
    h.send_header("Content-Type", "application/json")
    h.send_header("Content-Length", str(len(body)))
    h.end_headers()
    h.wfile.write(body)


# Produced by tools/vendor_three.sh and tools/convert_models.sh, not edited by hand
CACHEABLE = ("vendor/", "assets/")


def _serve_file(h, rel):
    http_static.serve_file(h, VIEWER_DIR, rel, max_age=86400 if rel.startswith(CACHEABLE) else 0)


def _redirect(h, location):
    h.send_response(301)
    h.send_header("Location", location)
    h.send_header("Content-Length", "0")
    h.end_headers()


def handle_get(h):
    p, sep, query = h.path.partition("?")
    if p == "/viewer":
        # The page loads viewer.js, geometry.json and stream relative to
        # itself, which only resolves under /viewer/.
        _redirect(h, "/viewer/" + sep + query)
    elif p == "/viewer/":
        _serve_file(h, "index.html")
    elif p == "/viewer/stream":
        _stream.serve(h)
    elif p == "/viewer/state":
        with _latest_lock:
            _json(h, dict(_latest))
    elif p == "/viewer/geometry.json":
        try:
            _json(h, geometry())
        except Exception as e:  # report, don't kill the console
            _json(h, {"error": str(e)}, 500)
    elif p == "/viewer/limits.json":
        try:
            _json(h, contact_limits())
        except Exception as e:
            _json(h, {"error": str(e)}, 500)
    elif p.startswith("/viewer/"):
        _serve_file(h, p[len("/viewer/"):])
    else:
        return False
    return True


def handle_post(h, body):
    global _hc_deflected, _hc_last
    if h.path == "/viewer/thrusters":
        try:
            health = parse_thrusters(body)
        except ValueError as e:
            _json(h, {"status": "ERROR: bad thruster request (%s)" % e}, 400)
            return True
        _json(h, {"status": "OK" if _set_health(health) else "ERROR: sim not connected"})
        return True
    if h.path != "/viewer/hc":
        return False
    try:
        thc, rhc = parse_hc(body)
    except ValueError as e:
        _json(h, {"status": "ERROR: bad hand-controller payload (%s)" % e}, 400)
        return True
    with _hc_lock:
        ok = _set_sticks(thc, rhc)
        if ok:
            _hc_deflected = any(thc) or any(rhc)
            _hc_last = time.monotonic()
    _json(h, {"status": "OK" if ok else "ERROR: sim not connected"})
    return True


def parse_thrusters(body):
    """{"thruster": 4..15, "percent": 0..100} or {"restore": true} -> {thruster:
    health 0..1}. Raises ValueError for anything else; nothing is clamped."""
    try:
        req = json.loads(body)
    except ValueError:
        raise ValueError("not JSON")
    if not isinstance(req, dict):
        raise ValueError("not an object")
    if set(req) == {"restore"} and req["restore"] is True:
        return {i: 1.0 for i in SETTABLE_THRUSTERS}
    if set(req) != {"thruster", "percent"}:
        raise ValueError("give thruster and percent, or restore: true")
    i, percent = req["thruster"], req["percent"]
    if type(i) is not int or i not in SETTABLE_THRUSTERS:       # bool is an int subclass
        raise ValueError("thruster must be a whole number from %d to %d"
                         % (SETTABLE_THRUSTERS[0], SETTABLE_THRUSTERS[-1]))
    if type(percent) not in (int, float) or not 0 <= percent <= 100:    # NaN fails the comparison
        raise ValueError("percent must be a number from 0 to 100")
    return {i: percent / 100.0}


def parse_hc(body):
    """{"thc": [x, y, z], "rhc": [x, y, z]} -> two lists of 3 floats clamped
    to [-1, 1]. Raises ValueError for anything else."""
    try:
        hc = json.loads(body)
    except ValueError:
        raise ValueError("not JSON")
    if not isinstance(hc, dict):
        raise ValueError("not an object")
    out = []
    for key in ("thc", "rhc"):
        v = hc.get(key, [0, 0, 0])
        if not isinstance(v, list) or len(v) != 3:
            raise ValueError("%s must be 3 numbers" % key)
        try:
            vals = [float(x) for x in v]
        except (TypeError, ValueError):
            raise ValueError("%s must be 3 numbers" % key)
        if not all(math.isfinite(x) for x in vals):
            raise ValueError("%s must be finite" % key)
        out.append([max(-1.0, min(1.0, x)) for x in vals])
    return out[0], out[1]
