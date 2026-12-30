#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""
Ground console for the RPOD docking simulator.

Receives the TO_LAB telemetry downlink, decodes it with the mission
database (mission_db.py) and serves it to a browser: the console page at /
(live state over server-sent events at /events, a snapshot at /state), the 3D
view at /viewer/ (viewer_bridge.py), also shown inside the console page, and
the Monte Carlo results at /montecarlo/ (tools/mc_dashboard.py, read only).
Commands from the page go to CI_LAB through /cmd, and a scenario chosen there
to run.sh through /scenario. Every GNC STATE packet is also written to
run_logs/gnc_state_<time>.csv.

Do not run it during a Monte Carlo (it listens on ports the run uses): use
tools/mc_dashboard.py then.

Run: python3 ground/console_server.py [--help]
     python3 ground/console_server.py --demo    (no cFS or sim needed: scripted telemetry)
"""

import argparse
import csv
import ipaddress
import json
import os
import socket
import sys
import textwrap
import threading
import time
import traceback
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))

import cmd_verify
import http_static
import mc_dashboard
import mission_db as db
import scenarios
import sse
import viewer_bridge

# ---------------------------------------------------------------------------
# Configuration: defaults, overridden by environment, overridden by options
# ---------------------------------------------------------------------------

MAX_POST_BYTES = 4096
DEMO_HTTP_PORT = 8081


@dataclass
class Config:
    http_host: str = "127.0.0.1"     # the console commands the vehicle: this machine only unless asked
    http_port: int = 8080
    tlm_port: int = db.TO_LAB_TLM_PORT
    tap_port: int = db.TLM_TAP_PORT  # relay of every telemetry packet to 127.0.0.1, for tools; 0 = off
    ci_host: str = "127.0.0.1"
    ci_port: int = db.CI_LAB_PORT
    tlm_dest: str | None = None      # None: db.resolve_tlm_dest() picks
    tlm_enable: bool = True          # send TO_LAB OUTPUT_ENABLE at startup
    demo: bool = False               # scripted telemetry (demo_tlm.py); nothing on the network


CFG = Config()


def _host_port(text: str, default_port: int) -> tuple[str, int]:
    host, sep, port = text.rpartition(":")
    if not sep:
        return text, default_port
    return host, int(port)


def parse_args(argv=None) -> Config:
    env = os.environ.get
    ap = argparse.ArgumentParser(
        description="RPOD ground console: TO_LAB telemetry in, CI_LAB commands out, browser pages on HTTP.",
        epilog="Each option's environment variable is read first; the option wins.\n\n" + textwrap.fill(
               "--demo serves the console with a scripted, looping 30 s approach built as real packets "
               "(ground/demo_tlm.py) and fed through the same decoders, for working on the pages without "
               "cFS or the simulation. It opens no telemetry socket, sends nothing to CI_LAB (commands go "
               "to a pretend vehicle that counts them), does not connect the 3D view to Trick, and writes "
               "nothing to run_logs. Default HTTP port 8081 in demo, so it can run beside a real console.", 78),
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=env("RPOD_HTTP_HOST", Config.http_host),
                    help="address the HTTP server binds (RPOD_HTTP_HOST; default %(default)s, this machine "
                         "only; 0.0.0.0 serves every interface: anyone who can reach it can command the vehicle)")
    ap.add_argument("--http-port", type=int, default=None,
                    help=f"HTTP port (RPOD_HTTP_PORT; default {Config.http_port}, {DEMO_HTTP_PORT} with --demo)")
    ap.add_argument("--tlm-port", type=int, default=int(env("RPOD_TLM_PORT", Config.tlm_port)),
                    help="UDP port TO_LAB telemetry arrives on (RPOD_TLM_PORT; default %(default)s)")
    ap.add_argument("--tap-port", type=int, default=int(env("RPOD_TAP_PORT", Config.tap_port)),
                    help="relay every telemetry packet to this UDP port on 127.0.0.1, where ground tools "
                         "(tools/mm.py, fm.py, cfdp_get.py, ...) listen while the console runs "
                         "(RPOD_TAP_PORT; default %(default)s; 0 turns it off)")
    ap.add_argument("--ci-addr", default=env("RPOD_CI_ADDR", f"{Config.ci_host}:{Config.ci_port}"),
                    help="CI_LAB command uplink, host[:port] (RPOD_CI_ADDR; default %(default)s)")
    ap.add_argument("--tlm-dest", default=env("RPOD_TLM_DEST"),
                    help="address TO_LAB is told to send telemetry to (RPOD_TLM_DEST; default "
                         f"{db.TLM_DEST_HOST} if it resolves, else {db.TLM_DEST_FALLBACK})")
    ap.add_argument("--no-tlm-enable", action="store_true",
                    help="don't send TO_LAB OUTPUT_ENABLE at startup")
    ap.add_argument("--demo", action="store_true", help="scripted telemetry, nothing on the network (below)")
    a = ap.parse_args(argv)
    if a.http_port is None:
        a.http_port = DEMO_HTTP_PORT if a.demo else int(env("RPOD_HTTP_PORT", Config.http_port))
    try:
        ci_host, ci_port = _host_port(a.ci_addr, db.CI_LAB_PORT)
    except ValueError:
        ap.error(f"--ci-addr {a.ci_addr!r}: expected host[:port]")
    return Config(http_host=a.host, http_port=a.http_port, tlm_port=a.tlm_port, tap_port=a.tap_port,
                  ci_host=ci_host, ci_port=ci_port, tlm_dest=a.tlm_dest or None,
                  tlm_enable=not a.no_tlm_enable and not a.demo, demo=a.demo)

REPO_ROOT = Path(__file__).resolve().parent.parent
RUN_LOG_DIR = REPO_ROOT / "run_logs"

# CFE_EVS_LongEventTlm_t after the 16-byte tlm header: AppName[20], EventID,
# EventType (native little-endian uint16s), SpacecraftID, ProcessorID, Message[122]
EVS_LONG_MIN_LEN = db.EVS_LONG.size

# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------

_gnc_state = {
    "phase": "---",
    "cycle_count": 0,
    "cmd_cnt": 0,
    "cmd_err": 0,
    "sim_state_count": 0,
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
    "cmd_history": [],
    "restart": None,       # {"name": scenario} while run.sh replaces the flight
}

_gnc_lock = threading.Lock()


def _gnc_snapshot() -> dict:
    with _gnc_lock:
        return dict(_gnc_state)


# /events: every page gets the merged state on connect, then each update
_events = sse.SSEBroker("gnc", snapshot=_gnc_snapshot, queue_size=50, on_full="drop")

_restart = scenarios.Restart()
_restart_lock = threading.Lock()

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
        "cycle_count": hk["cycle_count"],
        "cmd_cnt": hk["cmd_count"],
        "cmd_err": hk["cmd_err_count"],
        "sim_state_count": hk["sim_state_count"],
        "flags": _flag_names(hk["flags"]),
        "stale_sec": hk["tlm_stale_sec"],
        "undock_step": db.UNDOCK_STEPS.get(hk["undock_step"], "?"),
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
            "monitor": ap in db.FDIR_MONITOR_APS,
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
        "nav_lidar": bool(status & 0x10),
        "nav_cam": bool(status & 0x1000),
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
RECORD_STATE = True     # off in --demo


# Subsystem housekeeping: each becomes one object in the console state,
# keyed by app, replaced whole by every packet.

def _bits(value: int, numbers) -> list:
    """The numbers whose bit (number - first) is set."""
    numbers = list(numbers)
    return [n for i, n in enumerate(numbers) if value >> i & 1]


def _decode_sim_io_hk(data: bytes):
    hk = db.SIM_IO_HK.decode(data)
    return None if hk is None else {"sim_io": hk}


def _decode_rcs_hk(data: bytes):
    hk = db.RCS_HK.decode(data)
    if hk is None:
        return None
    hk["thrust_pct"] = [hk.pop(f"thrust_pct_T{i:02d}") for i in range(db.N_THRUSTERS)]
    hk["isolated"] = _bits(hk.pop("isol_mask"), range(db.N_THRUSTERS))
    hk["stuck_open"] = _bits(hk.pop("open_mask"), range(db.N_THRUSTERS))
    hk["weak"] = _bits(hk.pop("weak_mask"), range(db.N_THRUSTERS))
    hk["out_of_use"] = _bits(hk.pop("out_of_use_mask"), range(db.N_THRUSTERS))
    hk["fired"] = _bits(hk["last_fired_mask"], range(db.N_THRUSTERS))
    return {"rcs": hk}


def _decode_sc_hk(data: bytes):
    hk = db.SC_HK.decode(data)
    if hk is None:
        return None
    rts = range(1, db.SC_NUMBER_OF_RTS + 1)
    return {"sc": {
        "cmd_count": hk["cmd_ctr"], "cmd_err_count": hk["cmd_err_ctr"],
        "num_rts_active": hk["num_rts_active"],
        "rts_started": hk["rts_active_ctr"], "rts_start_errs": hk["rts_active_err_ctr"],
        "rts_cmds": hk["rts_cmd_ctr"], "rts_cmd_errs": hk["rts_cmd_err_ctr"],
        "last_rts_err": [hk["last_rts_err_seq"], hk["last_rts_err_cmd"]],
        "rts_executing": _bits(hk["rts_executing_bits"], rts),
        "rts_disabled": _bits(hk["rts_disabled_bits"], rts),
    }}


def _decode_hs_hk(data: bytes):
    hk = db.HS_HK.decode(data)
    if hk is None:
        return None
    pct = lambda v: None if v == db.HS_UTIL_UNAVAILABLE else v / 100.0   # noqa: E731
    return {"hs": {
        "cmd_count": hk["cmd_count"], "cmd_err_count": hk["cmd_err_count"],
        "monitors": {"apps": hk["app_mon_state"], "events": hk["event_mon_state"],
                     "aliveness": hk["aliveness_state"], "cpu_hog": hk["cpu_hog_state"]},
        "resets": [hk["resets_performed"], hk["max_resets"]],
        "apps": {name: bool(hk["app_mon_enables"] >> bit & 1) for bit, name in db.HS_MONITORED_APPS.items()},
        "msg_actions": hk["msg_act_exec"],
        "cpu_avg_pct": pct(hk["util_cpu_avg"]), "cpu_peak_pct": pct(hk["util_cpu_peak"]),
    }}


def _decode_ds_hk(data: bytes):
    hk = db.DS_HK.decode(data)
    if hk is None:
        return None
    return {"ds": {
        "cmd_count": hk["cmd_accepted"], "cmd_err_count": hk["cmd_rejected"],
        "enabled": hk["app_enable_state"] == 1,     # DS_ENABLED
        "file_writes": hk["file_writes"], "file_write_errs": hk["file_write_errs"],
        "file_updates": hk["file_updates"], "file_update_errs": hk["file_update_errs"],
        "passed": hk["passed_pkts"], "filtered": hk["filtered_pkts"],
        "ignored": hk["ignored_pkts"], "disabled": hk["disabled_pkts"],
        "filter_tbl": hk["filter_tbl_filename"].rstrip(b"\0").decode("utf-8", errors="replace"),
    }}


def _decode_cs_hk(data: bytes):
    hk = db.CS_HK.decode(data)
    if hk is None:
        return None
    return {"cs": {
        "cmd_count": hk["cmd_count"], "cmd_err_count": hk["cmd_err_count"],
        "enabled": hk["checksum_state"] == 1 and hk["tables_state"] == 1,     # CS_ChecksumState_ENABLED
        "tables_state": db.CS_STATES.get(hk["tables_state"], str(hk["tables_state"])),
        "tables_err": hk["tables_err"], "passes": hk["pass_counter"],
    }}


def _decode_counters(key, pkt_def):
    def decode(data: bytes):
        hk = pkt_def.decode(data)
        return None if hk is None else {key: hk}
    return decode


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

def _broadcast(event_type: str, payload: dict):
    _events.publish(event_type, payload)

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
        "nav_lost": st["nav_lost_streak"],
        "att_loss": st["att_loss_streak"],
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
    if RECORD_STATE:
        _recorder.write(st)
    view = _state_view(st)
    with _restart_lock:
        _restart.on_state(st["sim_time"], scenarios.pending())
        view["restart"] = _restart.current()
    _publish_gnc(_stamp(view))
    return True


def request_scenario(name) -> str:
    """POST /scenario: ask run.sh for a new flight, once at a time."""
    with _restart_lock:
        if _restart.current():
            return "ERROR: a restart is already under way"
        status = scenarios.request(name)
        if status == "OK":
            _restart.begin(name)
        current = _restart.current()
    if current:
        _publish_gnc({"restart": current})
    return status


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


def _on_view(decode):
    """Handler for a packet whose decoded view just merges into the state."""
    def handler(data: bytes):
        decoded = decode(data)
        if decoded is None:
            return False
        _publish_gnc(decoded)
        return True
    return handler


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
    db.SIM_IO_HK_TLM_MID: _on_view(_decode_sim_io_hk),
    db.RCS_HK_TLM_MID: _on_view(_decode_rcs_hk),
    db.SC_HK_TLM_MID: _on_view(_decode_sc_hk),
    db.HS_HK_TLM_MID: _on_view(_decode_hs_hk),
    db.DS_HK_TLM_MID: _on_view(_decode_ds_hk),
    db.CS_HK_TLM_MID: _on_view(_decode_cs_hk),
    db.CFE_EVS_HK_TLM_MID: _on_view(_decode_counters("evs_hk", db.EVS_HK)),
    db.TO_LAB_HK_TLM_MID: _on_view(_decode_counters("to_lab_hk", db.TO_LAB_HK)),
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
        print(f"[TLM] MID {key} len={len(data)} dropped: {why} ({n} so far)", flush=True)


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
        print(f"[TLM] first MID seen: 0x{mid:04X} (len={len(data)})", flush=True)

    handler = _HANDLERS.get(mid)
    if handler is None:
        return
    try:
        if not handler(data):
            _count_error(mid, data, "shorter than the packet definition")
            return
        counters = _COUNTER_SOURCES.get(mid)
        if counters:
            target, pkt_def, cmd_field, err_field = counters
            hk = pkt_def.decode(data)
            _verifier.counters(target, hk[cmd_field], hk[err_field])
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
    tap = None
    if CFG.tap_port:
        tap = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        print(f"[UDP] Relaying telemetry to 127.0.0.1:{CFG.tap_port} for ground tools")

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
        if tap is not None:
            try:
                tap.sendto(data, ("127.0.0.1", CFG.tap_port))
            except OSError:
                pass        # nobody listening is the normal case

# ---------------------------------------------------------------------------
# Command sender
# ---------------------------------------------------------------------------

_cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# Every command sent is verified against its app's HK command counters;
# the history goes to the page with the rest of the state.
_verifier = cmd_verify.CommandVerifier(on_change=lambda history: _publish_gnc({"cmd_history": history}))

# HK packets carrying command counters: MID -> (app, packet, executed, refused)
_COUNTER_SOURCES = {
    db.GNC_APP_HK_TLM_MID: ("GNC_APP", db.GNC_HK, "cmd_count", "cmd_err_count"),
    db.NAV_HK_TLM_MID: ("NAV", db.NAV_HK, "cmd_count", "cmd_err_count"),
    db.SC_HK_TLM_MID: ("SC", db.SC_HK, "cmd_ctr", "cmd_err_ctr"),
    db.CFE_EVS_HK_TLM_MID: ("CFE_EVS", db.EVS_HK, "cmd_count", "cmd_err_count"),
    db.TO_LAB_HK_TLM_MID: ("TO_LAB", db.TO_LAB_HK, "cmd_count", "cmd_err_count"),
}


_demo_uplink = None     # --demo: the pretend vehicle's uplink() instead of CI_LAB


def send_cmd(cmd: db.Command, arg=None) -> tuple[str, int]:
    """Send one dictionary command to CI_LAB: (status, verification id)."""
    pkt = cmd.build(arg)
    try:
        if _demo_uplink is not None:
            _demo_uplink(pkt)
        else:
            _cmd_sock.sendto(pkt, (CFG.ci_host, CFG.ci_port))
        status = "OK"
    except OSError as e:
        status = f"ERROR: {e}"
    return status, _verifier.sent(cmd.mnemonic, cmd.target, status)


def send_to_enable(dest: str | None = None) -> tuple[str, int | None]:
    """TO_LAB OUTPUT_ENABLE: start the downlink to dest (default CFG.tlm_dest,
    else db.resolve_tlm_dest()'s pick). TO_LAB takes a literal IPv4 address."""
    c = db.command("TO_ENABLE_OUTPUT")
    try:
        dest_ip, how = db.resolve_tlm_dest(dest or CFG.tlm_dest)
    except ValueError as e:
        print(f"[CMD] TO_LAB OUTPUT_ENABLE not sent: {e}", flush=True)
        status = f"ERROR: {e}"
        return status, _verifier.sent(c.mnemonic, c.target, status)
    status, vid = send_cmd(c, dest_ip)
    print(f"[CMD] TO_LAB OUTPUT_ENABLE dest_IP={dest_ip} ({how}) -> {CFG.ci_host}:{CFG.ci_port}: {status}",
          flush=True)
    return status, vid


def _verify_timeouts():
    while True:
        time.sleep(1.0)
        _verifier.tick()

# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

CONSOLE_DIR = Path(__file__).resolve().parent / "web" / "console"
MC_RUN_LOGS = mc_dashboard.RUN_LOGS     # the Monte Carlo runs /montecarlo/ shows

def _is_loopback(host: str) -> bool:
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


class ConsoleHandler(BaseHTTPRequestHandler):

    def log_message(self, fmt, *args):
        pass

    def end_headers(self):
        # Only the console's own pages may frame these: another site must not
        # be able to put a command button under the operator's pointer.
        self.send_header("X-Frame-Options", "SAMEORIGIN")
        self.send_header("Content-Security-Policy", "frame-ancestors 'self'")
        super().end_headers()

    def do_GET(self):

        refusal = self._host_refusal()
        if refusal:
            self._refuse(*refusal)
            return

        if viewer_bridge.handle_get(self):
            return

        url = urlsplit(self.path)
        if url.path == "/montecarlo":
            # its files and JSON are addressed relative to /montecarlo/
            self.send_response(301)
            self.send_header("Location", "/montecarlo/" + ("?" + url.query if url.query else ""))
            self.send_header("Content-Length", "0")
            self.end_headers()

        elif url.path.startswith("/montecarlo/"):
            mc_dashboard.handle_get(self, url.path[len("/montecarlo"):], url.query, MC_RUN_LOGS)

        elif self.path in ("/", "/index.html"):
            self._serve_console_file("index.html")

        elif self.path == "/events":
            _events.serve(self)

        elif self.path == "/state":
            self._serve_state()

        elif self.path == "/defs.json":
            self._json(db.defs())

        elif self.path == "/scenarios":
            with _restart_lock:
                restarting = _restart.current()
            self._json(dict(scenarios.state(), restarting=restarting))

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
        # Browsers send these; a tool like curl or run.sh sends neither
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

        if self.path == "/scenario":
            try:
                status = request_scenario(json.loads(body).get("name"))
            except (ValueError, AttributeError) as e:
                status = f"ERROR: {e}"
            print(f"[SCN] restart with {body[:80]!r}: {status}", flush=True)
            self._json({"status": status})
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

            else:
                status, vid = send_to_enable() if c.payload_fn is db.to_enable_payload else send_cmd(
                    c, payload.get("arg"))
                self._json({"status": status, "mnemonic": c.mnemonic, "id": vid})

        except Exception as e:
            self._json({"status": f"ERROR: {e}"})

    def _serve_console_file(self, rel):
        """The console page and its modules, re-validated on every load
        (Last-Modified / 304) so an edit shows on the next browser refresh."""
        http_static.serve_file(self, CONSOLE_DIR, rel)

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

class ConsoleHTTPServer(ThreadingHTTPServer):
    """One thread per request (daemon, so Ctrl-C doesn't wait for open
    event streams). A page closing its connection is normal; anything else
    is a server bug and is logged with its traceback."""

    daemon_threads = True

    def handle_error(self, request, client_address):
        if isinstance(sys.exc_info()[1], sse.DISCONNECTS):
            return
        print(f"[HTTP] error serving {client_address[0]}:", file=sys.stderr, flush=True)
        traceback.print_exc()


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

def print_config(cfg: Config):
    local = _is_loopback(cfg.http_host)
    if cfg.demo:
        print(f"[CFG] DEMO      http://localhost:{cfg.http_port}/  scripted telemetry (demo_tlm.py): "
              "no telemetry socket, nothing sent to CI_LAB, no Trick connection, nothing written to run_logs",
              flush=True)
        return
    try:
        dest, how = db.resolve_tlm_dest(cfg.tlm_dest)
    except ValueError as e:
        dest, how = "?", str(e)
    print(f"[CFG] console   http://{'localhost' if local else cfg.http_host}:{cfg.http_port}/"
          f"{'  (this machine only)' if local else '  (served to the network)'}")
    print(f"[CFG] 3D view   http://localhost:{cfg.http_port}/viewer/  "
          f"(Trick variable server {viewer_bridge.TRICK_HOST}:{viewer_bridge.TRICK_PORT})")
    print(f"[CFG] Monte Carlo http://localhost:{cfg.http_port}/montecarlo/  (past runs; "
          "during a run use tools/mc_dashboard.py)")
    print(f"[CFG] telemetry UDP :{cfg.tlm_port}  (TO_LAB downlink)")
    print(f"[CFG] commands  UDP {cfg.ci_host}:{cfg.ci_port}  (CI_LAB uplink)")
    print(f"[CFG] TO_LAB -> {dest}  ({how})"
          f"{'' if cfg.tlm_enable else '  [not enabled at startup]'}")
    print(f"[CFG] run logs  {RUN_LOG_DIR}", flush=True)


def main_demo():
    global RECORD_STATE, _demo_uplink
    try:
        _check_port_free(CFG.http_host, CFG.http_port)
        server = ConsoleHTTPServer((CFG.http_host, CFG.http_port), ConsoleHandler)
    except OSError as e:
        sys.exit(f"[HTTP] cannot serve on TCP {CFG.http_host}:{CFG.http_port}: {e}")
    import demo_tlm
    RECORD_STATE = False
    _demo_uplink = demo_tlm.start(handle_packet).uplink
    threading.Thread(target=_verify_timeouts, daemon=True, name="cmd-verify").start()
    print("[HTTP] Press Ctrl-C to stop", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[HTTP] Shutting down.")


def main(argv=None):
    global CFG
    CFG = parse_args(argv)
    print_config(CFG)
    if CFG.demo:
        return main_demo()

    # Bind both ports before anything starts: a console that cannot hear
    # telemetry must not come up looking healthy.
    try:
        tlm_sock = open_tlm_socket(CFG.tlm_port)
    except OSError as e:
        sys.exit(f"[UDP] cannot listen for telemetry on UDP {CFG.tlm_port}: {e}\n"
                 f"      Is another ground console running?")
    try:
        _check_port_free(CFG.http_host, CFG.http_port)
        server = ConsoleHTTPServer((CFG.http_host, CFG.http_port), ConsoleHandler)
    except OSError as e:
        sys.exit(f"[HTTP] cannot serve on TCP {CFG.http_host}:{CFG.http_port}: {e}")

    threading.Thread(target=udp_recv_thread, args=(tlm_sock,), daemon=True, name="tlm-rx").start()
    threading.Thread(target=_verify_timeouts, daemon=True, name="cmd-verify").start()

    if CFG.tlm_enable:
        def _enable():
            time.sleep(1.5)
            send_to_enable()
        threading.Thread(target=_enable, daemon=True, name="to-enable").start()

    viewer_bridge.start()

    print("[HTTP] Press Ctrl-C to stop", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[HTTP] Shutting down.")


if __name__ == "__main__":
    main()
