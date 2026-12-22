"""
Viewer side of the ground console: connects to the Trick simulation's
variable server and streams the truth state the 3D viewer draws, serves the
viewer's static files, and passes the crew hand controllers back to the sim.

Truth only goes to the viewer. Flight software never sees any of this; it
gets sensor readings over SimLink. The viewer shows both, side by side.

Used by console_server.py:
    viewer_bridge.start()                      # background thread
    viewer_bridge.handle_get(handler)          # True if the path was ours
    viewer_bridge.handle_post(handler, body)   # True if the path was ours
"""

import json
import math
import mimetypes
import os
import queue
import socket
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent      # repository root
VIEWER_DIR = Path(__file__).resolve().parent / "viewer"
GEOMETRY_PY = ROOT / "sim" / "SIM_rpod" / "Modified_data" / "geometry.py"

TRICK_HOST = os.environ.get("RPOD_VS_HOST", "127.0.0.1")
TRICK_PORT = int(os.environ.get("RPOD_VS_PORT", "7777"))
CYCLE_S = 0.05
# The viewer re-sends a deflected stick every second; one not heard about
# for this long is centred, so a closed tab or lost release can't leave
# the crew stick held over in the sim.
HC_TIMEOUT_S = 2.5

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
}
_ARRAYS = {
    "dragon_p": ("hw.truth.chaser_origin_L", 3),
    "dragon_q": ("hw.truth.q_L_B", 4),
    "iss_p": ("hw.truth.iss_origin_L", 3),
    "iss_q": ("hw.truth.q_L_T", 4),
    "sun": ("hw.truth.sun_dir_L", 3),
    "cp_tp": ("hw.truth.cp_pos_tp", 3),
    "rate_cp": ("hw.truth.rel_rate_cp", 3),
    "ring_disp": ("docking.mech.ring_disp", 3),
    "ring_tilt": ("docking.mech.ring_tilt", 3),
    "latched": ("docking.mech.latched", 3),
    "rcs": ("hw.rcs.level", 16),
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

_clients = []
_clients_lock = threading.Lock()
_latest = {"connected": False}
_latest_lock = threading.Lock()
_sock = None
_sock_lock = threading.Lock()
_hc_lock = threading.Lock()
_hc_deflected = False       # the last sticks set through us were off centre
_hc_last = 0.0              # time.monotonic() of the last /viewer/hc


def _publish(snapshot):
    msg = "event: truth\ndata: %s\n\n" % json.dumps(snapshot, separators=(",", ":"))
    with _clients_lock:
        for q in list(_clients):
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass  # a slow page skips frames rather than stalling everyone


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
    snap = {"connected": True}
    for (key, idx), raw in zip(_LAYOUT, parts[1:]):
        tok = raw.split(" ")[0]
        try:
            v = float(tok)
        except ValueError:
            v = float("nan")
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
    return snap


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
            "RIM_RADIUS", "LATCH_RADIUS", "CHASER_LATCH_DEG", "TARGET_STRIKER_DEG"]
    g = {k: ns[k] for k in keys}
    g["chaser_interface"] = ns["interface_segments"](ns["CHASER_PETALS_DEG"])
    g["target_interface"] = ns["interface_segments"](ns["TARGET_PETALS_DEG"])
    return g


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


def _serve_stream(h):
    h.send_response(200)
    h.send_header("Content-Type", "text/event-stream")
    h.send_header("Cache-Control", "no-cache")
    h.end_headers()
    q = queue.Queue(maxsize=8)
    with _clients_lock:
        _clients.append(q)
    try:
        with _latest_lock:
            first = dict(_latest)
        h.wfile.write(("event: truth\ndata: %s\n\n" % json.dumps(first)).encode())
        h.wfile.flush()
        while True:
            try:
                msg = q.get(timeout=10)
            except queue.Empty:
                msg = ": keepalive\n\n"
            h.wfile.write(msg.encode())
            h.wfile.flush()
    except OSError:
        pass
    finally:
        with _clients_lock:
            if q in _clients:
                _clients.remove(q)


def _serve_file(h, rel):
    path = (VIEWER_DIR / rel).resolve()
    if VIEWER_DIR.resolve() not in path.parents or not path.is_file():
        h.send_error(404)
        return
    ctype = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
    if path.suffix in (".js", ".mjs"):
        ctype = "text/javascript"
    elif path.suffix == ".glb":
        ctype = "model/gltf-binary"
    data = path.read_bytes()
    h.send_response(200)
    h.send_header("Content-Type", ctype)
    h.send_header("Content-Length", str(len(data)))
    h.send_header("Cache-Control", "no-cache" if path.suffix in (".html", ".js") else "max-age=3600")
    h.end_headers()
    h.wfile.write(data)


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
        _serve_stream(h)
    elif p == "/viewer/state":
        with _latest_lock:
            _json(h, dict(_latest))
    elif p == "/viewer/geometry.json":
        try:
            _json(h, geometry())
        except Exception as e:  # report, don't kill the console
            _json(h, {"error": str(e)}, 500)
    elif p.startswith("/viewer/"):
        _serve_file(h, p[len("/viewer/"):])
    else:
        return False
    return True


def handle_post(h, body):
    global _hc_deflected, _hc_last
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
