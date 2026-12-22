#!/usr/bin/env python3
"""
Ground Console — cFS / GNC Docking Mission Controller
"""

import csv
import ipaddress
import json
import os
import queue
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import mission_db as db
import viewer_bridge

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

TLM_LISTEN_PORT = 2234
HTTP_PORT = 8080
# The console commands the vehicle: serve this machine only unless asked
HTTP_HOST = os.environ.get("RPOD_HTTP_HOST", "127.0.0.1")
MAX_POST_BYTES = 4096

CI_HOST = "localhost"
CI_PORT = 1234

REPO_ROOT = Path(__file__).resolve().parent.parent
RUN_LOG_DIR = REPO_ROOT / "run_logs"

# CFE_EVS_LongEventTlm_t after the 16-byte tlm header: AppName[20], EventID,
# EventType (native little-endian uint16s), SpacecraftID, ProcessorID, Message[122]
EVS_LONG_MIN_LEN = db.EVS_LONG.size

# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------

_sse_clients = []
_sse_lock = threading.Lock()

_gnc_state = {
    "phase": "---",
    "wakeup": 0,
    "cmd_cnt": 0,
    "cmd_err": 0,
    "udp_pkts": 0,
    "flags": [],
    "closing_ms": 0.0,
    "lateral_m": 0.0,
    "range_m": 0.0,
    "att_err_deg": [0.0, 0.0, 0.0],
    "stale_sec": 0,
    "streak": 0,
    "lc_state": "---",
    "fdir": [],
    "nav_status": [],
    "last_rx": None,
    "rx_epoch": None,
}

_gnc_lock = threading.Lock()

# ---------------------------------------------------------------------------
# Telemetry decoding
# ---------------------------------------------------------------------------

def _flag_names(flags: int):
    return db.bit_names(flags, db.GNC_FLAGS)


def _phase_name(phase: int):
    return db.PHASES.get(phase, f"UNK({phase})")


def _decode_gnc_hk(data: bytes):
    hk = db.GNC_HK.decode(data)
    if hk is None:
        return None

    return {
        "phase": _phase_name(hk["phase"]),
        "wakeup": hk["cycle_count"],
        "cmd_cnt": hk["cmd_count"],
        "cmd_err": hk["cmd_err_count"],
        "udp_pkts": hk["sim_state_count"],
        "flags": _flag_names(hk["flags"]),
        "stale_sec": hk["tlm_stale_sec"],
    }


def _decode_gnc_state(data: bytes):
    return db.GNC_STATE.decode(data)


def _decode_lc_hk(data: bytes):
    if len(data) < db.LC_OFF_APRESULTS + 1:
        return None
    fdir = []
    for ap, label in db.FDIR_APS.items():
        byte = data[db.LC_OFF_APRESULTS + ap // 2]
        shift = 0 if ap % 2 == 0 else 4           # even AP in the low nibble
        fdir.append({
            "ap": ap,
            "label": label,
            "state": db.LC_AP_STATES[(byte >> (shift + 2)) & 0x3],
            "result": db.LC_AP_RESULTS[(byte >> shift) & 0x3],
        })
    return {"lc_state": db.LC_STATES.get(data[db.LC_OFF_STATE], "?"), "fdir": fdir}


def _decode_nav_hk(data: bytes):
    nav = db.NAV_HK.decode(data)
    if nav is None:
        return None
    status = nav["status"]
    return {
        "nav_status": db.bit_names(status, db.NAV_STATUS),
        "nav_relnav": bool(status & 0x04),
        "nav_filter": bool(status & 0x08),
        "nav_att": bool(status & 0x01),
        "nav_st": bool(status & 0x80),
        "nav_rps": [nav["rps_accepted"], nav["rps_rejected"], nav["rps_unavailable"]],
        "nav_inits": nav["filter_inits"],
        "nav_sensor_rej": nav["sensor_rejects"],
        "nav_innov": nav["last_innov_sigma"],
        "nav_sigma": [nav["pos_sigma_m"], nav["vel_sigma_ms"]],
        "nav_att_sigma": nav["att_sigma_rad"],
        "nav_att_rej": nav["att_rejected"],
        "nav_pose": bool(status & 0x100),
        "nav_lvlh": bool(status & 0x400),
        "nav_gps": bool(status & 0x800),
        "nav_gyro_bias": [nav["gyro_bias_x"], nav["gyro_bias_y"], nav["gyro_bias_z"]],
        "nav_accel_bias": [nav["accel_bias_x"], nav["accel_bias_y"], nav["accel_bias_z"]],
    }


class StateRecorder:
    """Writes every GNC STATE packet to run_logs/gnc_state_<time>.csv — the
    ground-side copy of what DS records onboard (tools/fdr_decode.py reads that)."""

    def __init__(self):
        self._writer = None
        self._file = None

    def write(self, row: dict):
        if self._writer is None:
            RUN_LOG_DIR.mkdir(exist_ok=True)
            path = RUN_LOG_DIR / f"gnc_state_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self._file = open(path, "w", newline="")
            self._writer = csv.DictWriter(self._file, fieldnames=["rx_time"] + list(db.GNC_STATE.fields))
            self._writer.writeheader()
            print(f"[LOG] GNC STATE -> {path}")
        self._writer.writerow({"rx_time": f"{time.time():.3f}", **row})
        self._file.flush()


_recorder = StateRecorder()


def _decode_evs_long(data: bytes):
    evs = db.EVS_LONG.decode(data)
    if evs is None:
        return None

    app_name = evs["app_name"].rstrip(b"\x00").decode("utf-8", errors="replace")
    message = evs["message"].rstrip(b"\x00").decode("utf-8", errors="replace")
    evt_type = evs["event_type"]

    return {
        "app": app_name,
        "id": evs["event_id"],
        "type": db.EVS_TYPES_SHORT.get(evt_type, f"T{evt_type}"),
        "msg": message,
    }

# ---------------------------------------------------------------------------
# SSE
# ---------------------------------------------------------------------------

def _broadcast(event_type: str, payload: dict):
    msg = f"event: {event_type}\ndata: {json.dumps(payload)}\n\n"

    with _sse_lock:
        dead = []

        for q in _sse_clients:
            try:
                q.put_nowait(msg)
            except queue.Full:
                dead.append(q)

        for q in dead:
            _sse_clients.remove(q)

# ---------------------------------------------------------------------------
# UDP receiver
# ---------------------------------------------------------------------------

_seen_mids = set()


def _publish_gnc(decoded: dict):
    with _gnc_lock:
        _gnc_state.update(decoded)
    _broadcast("gnc", decoded)


def _stamp(decoded: dict) -> dict:
    """Receive time on GNC HK and STATE: the console's freshness markers."""
    decoded["last_rx"] = time.strftime("%H:%M:%S")
    decoded["rx_epoch"] = time.time()
    return decoded


def _state_view(st: dict) -> dict:
    """The console's view of one GNC STATE packet."""
    return {
        "phase": _phase_name(st["phase"]),
        "flags": _flag_names(st["flags"]),
        "range_m": st["range_m"],
        "closing_ms": st["closing_ms"],
        "lateral_m": st["lateral_m"],
        "att_err_deg": [st["pitch_err_deg"], st["yaw_err_deg"], st["roll_err_deg"]],
        "ang_vel": [st["angvel_x"], st["angvel_y"], st["angvel_z"]],
        "rel_pos": [st["relpos_x"], st["relpos_y"], st["relpos_z"]],
        "rel_vel": [st["relvel_x"], st["relvel_y"], st["relvel_z"]],
        "streak": st["under_delivery_streak"],
        "overspeed": st["overspeed_streak"],
        "corridor": st["corridor_streak"],
        "drift_safe_m": st["drift_safe_range_m"],
        "cam_dv": st["cam_dv_ms"],
        "sim_time": st["sim_time"],
    }


# Each handler returns False for a packet too short to decode.

def _on_gnc_hk(data: bytes):
    decoded = _decode_gnc_hk(data)
    if decoded is None:
        return False
    _publish_gnc(_stamp(decoded))
    return True


def _on_gnc_state(data: bytes):
    st = _decode_gnc_state(data)
    if st is None:
        return False
    _recorder.write(st)
    _publish_gnc(_stamp(_state_view(st)))
    return True


def _on_lc_hk(data: bytes):
    decoded = _decode_lc_hk(data)
    if decoded is None:
        return False
    _publish_gnc(decoded)
    return True


def _on_nav_hk(data: bytes):
    decoded = _decode_nav_hk(data)
    if decoded is None:
        return False
    _publish_gnc(decoded)
    return True


def _on_evs_long(data: bytes):
    decoded = _decode_evs_long(data)
    if decoded is None:
        return False
    decoded["ts"] = time.strftime("%H:%M:%S")
    _broadcast("evs", decoded)
    return True


# Telemetry the console decodes, by MID; anything else is counted and dropped
_HANDLERS = {
    db.GNC_APP_HK_TLM_MID: _on_gnc_hk,
    db.GNC_APP_STATE_TLM_MID: _on_gnc_state,
    db.LC_HK_TLM_MID: _on_lc_hk,
    db.NAV_HK_TLM_MID: _on_nav_hk,
    db.CFE_EVS_LONG_EVENT_MID: _on_evs_long,
}


# Receive statistics, served in /state as "rx": a packet that fails to decode
# is dropped, counted by MID, and logged on the 1st and every Nth time.
ERROR_LOG_EVERY = 100
_rx_lock = threading.Lock()
_rx_stats = {"packets": 0, "runts": 0, "decode_errors": {}}


def _count_error(mid: int, data: bytes, why: str):
    key = f"0x{mid:04X}"
    with _rx_lock:
        n = _rx_stats["decode_errors"].get(key, 0) + 1
        _rx_stats["decode_errors"][key] = n
    if n == 1 or n % ERROR_LOG_EVERY == 0:
        print(f"[UDP] MID {key} len={len(data)} dropped: {why} ({n} so far)", flush=True)


def rx_stats() -> dict:
    with _rx_lock:
        return {**_rx_stats, "decode_errors": dict(_rx_stats["decode_errors"])}


def handle_packet(data: bytes):
    """Decode one telemetry packet and publish what the console shows of it.
    Never raises: a bad packet is counted and logged, not fatal to the loop."""
    with _rx_lock:
        _rx_stats["packets"] += 1
        if len(data) < 6:
            _rx_stats["runts"] += 1
            return

    mid = db.packet_mid(data)

    if mid not in _seen_mids:
        _seen_mids.add(mid)
        print(f"[UDP] first MID seen: 0x{mid:04X} (len={len(data)})")

    handler = _HANDLERS.get(mid)
    if handler is None:
        return
    try:
        if not handler(data):
            _count_error(mid, data, "shorter than the packet definition")
    except Exception as e:     # one bad packet must not stop telemetry
        _count_error(mid, data, f"{type(e).__name__}: {e}")


def open_tlm_socket(port: int) -> socket.socket:
    """Bind the telemetry port. No SO_REUSEADDR: on Linux it would let a
    second console bind the same UDP port and silently take the packets."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(2.0)
    return sock


def udp_recv_thread(sock: socket.socket):
    print(f"[UDP] Listening on :{sock.getsockname()[1]}")
    recv_errors = 0

    while True:
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            continue
        except OSError as e:
            recv_errors += 1
            if recv_errors == 1 or recv_errors % ERROR_LOG_EVERY == 0:
                print(f"[UDP] recv error: {e} ({recv_errors} so far)", flush=True)
            time.sleep(0.1)
            continue

        handle_packet(data)

# ---------------------------------------------------------------------------
# Command sender
# ---------------------------------------------------------------------------

_cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

def send_cmd(cmd: db.Command):
    pkt = cmd.build()

    try:
        _cmd_sock.sendto(pkt, (CI_HOST, CI_PORT))
        return "OK"

    except Exception as e:
        return f"ERROR: {e}"


def send_to_enable(dest_ip: str | None = None) -> str:
    """
    Send TO_LAB OUTPUT_ENABLE command.

    TO_LAB only supports a 16-byte char array for dest_IP,
    so we MUST send a literal IPv4 string and NOT a hostname.
    """
    if dest_ip is None:
        dest_ip = "192.168.65.254"

    # Resolve hostname → IPv4 string; TO_LAB cannot do DNS resolution.
    try:
        resolved = socket.gethostbyname(dest_ip)
        if resolved != dest_ip:
            print(f"[CMD] Resolved {dest_ip!r} → {resolved}")
            dest_ip = resolved
    except socket.gaierror as e:
        print(f"[CMD] WARNING: could not resolve {dest_ip!r}: {e} — sending as-is")

    pkt = db.command("to_enable").build(dest_ip)

    try:
        _cmd_sock.sendto(pkt, (CI_HOST, CI_PORT))
        print(
            f"[CMD] TO_LAB OUTPUT_ENABLE sent → "
            f"{CI_HOST}:{CI_PORT} "
            f"dest_IP={dest_ip} "
            f"pkt_len={len(pkt)}"
        )
        return "OK"
    except Exception as e:
        print(f"[CMD] TO_LAB enable failed: {e}")
        return f"ERROR: {e}"

# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

CONSOLE_DIR = Path(__file__).resolve().parent / "web" / "console"
CONSOLE_TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css"}

def _is_loopback(host: str) -> bool:
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


class ConsoleHandler(BaseHTTPRequestHandler):

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):

        refusal = self._host_refusal()
        if refusal:
            self._refuse(*refusal)
            return

        if viewer_bridge.handle_get(self):
            return

        if self.path in ("/", "/index.html"):
            self._serve_console_file("index.html")

        elif self.path == "/events":
            self._serve_sse()

        elif self.path == "/state":
            self._serve_state()

        elif self.path == "/defs.json":
            self._json(db.defs())

        elif self.path.lstrip("/").endswith((".js", ".css")):
            self._serve_console_file(self.path.lstrip("/"))

        else:
            self.send_error(404)

    def _post_refusal(self):
        """Why this POST may not command anything, or None. A POST here sends
        a command to the vehicle (or moves a hand controller), so it must
        come from this console's own pages or a local tool such as curl:
        JSON only, same origin, a bounded body. Returns (code, reason)."""
        ctype = self.headers.get("Content-Type", "").split(";")[0].strip().lower()
        if ctype != "application/json":
            return 415, "Content-Type must be application/json"
        # Browsers send these; a tool like curl or run-mac.sh sends neither
        site = self.headers.get("Sec-Fetch-Site")
        if site is not None and site not in ("same-origin", "none"):
            return 403, f"cross-site request ({site})"
        origin = self.headers.get("Origin")
        if origin is not None and origin != f"http://{self.headers.get('Host', '')}":
            return 403, f"cross-origin request from {origin}"
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            return 411, "Content-Length required"
        if not 0 <= length <= MAX_POST_BYTES:
            return 413, f"body over {MAX_POST_BYTES} bytes"
        return None

    def _host_refusal(self):
        """Bound to loopback, answer only to loopback names: a page on some
        other site can't reach us through DNS rebinding."""
        if not _is_loopback(self.server.server_address[0]):
            return None
        host = self.headers.get("Host", "")
        name = host.rsplit(":", 1)[0] if not host.endswith("]") else host
        if name.strip("[]") in ("localhost", "") or _is_loopback(name.strip("[]")):
            return None
        return 403, f"Host {host!r} is not this machine"

    def _refuse(self, code, reason):
        body = json.dumps({"status": f"ERROR: {reason}"}).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)
        self.close_connection = True

    def do_POST(self):

        refusal = self._host_refusal() or self._post_refusal()
        if refusal:
            print(f"[HTTP] refused POST {self.path} from {self.client_address[0]}: {refusal[1]}", flush=True)
            self._refuse(*refusal)
            return

        body = self.rfile.read(int(self.headers["Content-Length"]))

        if viewer_bridge.handle_post(self, body):
            return

        if self.path != "/cmd":
            self.send_error(404)
            return

        try:
            payload = json.loads(body)
            cmd = payload.get("cmd", "")

            c = db.command(cmd)

            if c is None:
                self._json({"status": "ERROR: unknown command"})

            elif c.payload_fn is db.to_enable_payload:
                self._json({"status": send_to_enable(), "mnemonic": c.mnemonic})

            else:
                self._json({"status": send_cmd(c), "mnemonic": c.mnemonic})

        except Exception as e:
            self._json({"status": f"ERROR: {e}"})

    def _serve_console_file(self, rel):
        """The console page and its modules, re-read on every request so an
        edit shows on the next browser refresh."""
        path = (CONSOLE_DIR / rel).resolve()
        if CONSOLE_DIR.resolve() not in path.parents or not path.is_file():
            self.send_error(404)
            return

        body = path.read_bytes()

        self.send_response(200)
        self.send_header("Content-Type", CONSOLE_TYPES.get(path.suffix, "application/octet-stream"))
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        self.wfile.write(body)

    def _serve_sse(self):

        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()

        q = queue.Queue(maxsize=50)

        with _sse_lock:
            _sse_clients.append(q)

        with _gnc_lock:
            init = dict(_gnc_state)

        try:
            self.wfile.write(
                f"event: gnc\ndata: {json.dumps(init)}\n\n".encode()
            )
            self.wfile.flush()

            while True:
                try:
                    msg = q.get(timeout=15)

                    self.wfile.write(msg.encode())
                    self.wfile.flush()

                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()

        except Exception:
            pass

    def _serve_state(self):

        with _gnc_lock:
            state = dict(_gnc_state)
        state["rx"] = rx_stats()

        self._json(state)

    def _json(self, obj):

        body = json.dumps(obj).encode()

        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()

        self.wfile.write(body)

# ---------------------------------------------------------------------------
# Threaded server
# ---------------------------------------------------------------------------

class ThreadedHTTPServer(HTTPServer):

    def process_request(self, request, client_address):

        t = threading.Thread(
            target=self._handle,
            args=(request, client_address),
        )

        t.daemon = True
        t.start()

    def _handle(self, request, client_address):

        try:
            self.finish_request(request, client_address)

        except Exception:
            pass

def _check_port_free(host: str, port: int):
    """The HTTP server sets SO_REUSEADDR (fast restarts), and with it macOS
    lets 127.0.0.1:port bind under another server's 0.0.0.0:port and take
    its local traffic. Refuse to start if anything already answers there."""
    probe_host = "127.0.0.1" if host in ("", "0.0.0.0") else host
    try:
        with socket.create_connection((probe_host, port), timeout=0.5):
            pass
    except OSError:
        return
    raise OSError(f"something is already listening on {probe_host}:{port}")

# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():

    # Bind both ports before anything starts: a console that cannot hear
    # telemetry must not come up looking healthy.
    try:
        tlm_sock = open_tlm_socket(TLM_LISTEN_PORT)
    except OSError as e:
        sys.exit(f"[UDP] cannot listen for telemetry on UDP {TLM_LISTEN_PORT}: {e}\n"
                 f"      Is another ground console running?")
    try:
        _check_port_free(HTTP_HOST, HTTP_PORT)
        server = ThreadedHTTPServer((HTTP_HOST, HTTP_PORT), ConsoleHandler)
    except OSError as e:
        sys.exit(f"[HTTP] cannot serve on TCP {HTTP_HOST}:{HTTP_PORT}: {e}")

    t_udp = threading.Thread(
        target=udp_recv_thread,
        args=(tlm_sock,),
        daemon=True,
    )

    t_udp.start()

    def _enable():
        time.sleep(1.5)

        send_to_enable()

    threading.Thread(
        target=_enable,
        daemon=True,
    ).start()

    viewer_bridge.start()

    print(f"[HTTP] Ground console at http://localhost:{HTTP_PORT}")
    print(f"[HTTP] 3D viewer at      http://localhost:{HTTP_PORT}/viewer/")
    print("[HTTP] Press Ctrl-C to stop")

    try:
        server.serve_forever()

    except KeyboardInterrupt:
        print("\n[HTTP] Shutting down.")

if __name__ == "__main__":
    main()