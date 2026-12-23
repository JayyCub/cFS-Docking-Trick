#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Watch a Monte Carlo run in the browser, on this machine or on a phone.

    tools/mc_dashboard.py            # http://localhost:8090, this machine only
    tools/mc_dashboard.py --lan      # also for phones and tablets on the same network

Start it before, during or after tools/monte_carlo.sh: it follows the newest
run_logs/mc_<stamp>, and earlier runs can be opened from the page. It shows
progress and the estimated finish, the case being flown, each metric per seed
against its requirement limit (tools/mc_verify.py), and how the run compares
with its baseline so far (tools/mc_compare.py).

It only reads files. It sends nothing to cFS or Trick and uses none of their
ports, so unlike the other ground tools it is safe to run during a Monte Carlo.
With --lan, anyone on the network can read the results; there is nothing on
the page that can change or stop a run.

The ground console serves the same page under /montecarlo/, for reading past
runs. Use this command during a Monte Carlo: the console listens on ports the
run's flight software needs.
"""

import argparse
import ipaddress
import json
import math
import os
import re
import socket
import statistics
import subprocess
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "ground"))
import mc_compare  # noqa: E402
import mc_verify  # noqa: E402
from http_static import serve_file  # noqa: E402

RUN_LOGS = ROOT / "run_logs"
WEB = ROOT / "ground" / "web" / "montecarlo"
BASELINE = ROOT / "tests" / "mc_baseline" / "seeds_1_20.jsonl"
PORT = 8090

RUN_NAME = re.compile(r"mc_[\w-]+")
# A run whose process can't be looked up counts as running while its files keep
# changing: one flown in a container (docker/sim.Dockerfile), whose pid means
# nothing out here, or one without a run.json (from before monte_carlo.sh wrote it).
QUIET_S = 15 * 60
# Below this many cases a mean or spread says too little to compare.
MIN_COMPARE = 10

# The charts, in page order: (field, title, unit, decimals)
CHARTS = (
    ("contact_speed_mps", "Contact speed", "m/s", 4),
    ("contact_lateral_m", "Lateral miss at contact", "m", 4),
    ("contact_pitchyaw_deg", "Pitch/yaw error at contact", "deg", 2),
    ("contact_roll_deg", "Roll error at contact", "deg", 2),
    ("prop_used_kg", "Propellant used", "kg", 2),
    ("hard_mate_t", "Time to hard mate", "s", 1),
)
# "EVS Port1 <time> 66/1/GNC_APP <id>: [GNC_APP: ]<text>"
EVENT = re.compile(r"GNC_APP \d+: (?:GNC_APP: )?(.*(?:GNC mode|HOLD POINT|ABORT).*)")
MECH = re.compile(r"DockingMechanism: (t=.*)")


def finite(x):
    """x with NaN and infinities as None: JSON.parse accepts neither."""
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if isinstance(x, dict):
        return {k: finite(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [finite(v) for v in x]
    return x


def mtime(path):
    try:
        return path.stat().st_mtime
    except OSError:
        return None


def read_rows(path):
    """The rows of a results.jsonl that may be mid-write: a line that does
    not parse yet is left for the next poll."""
    rows = []
    try:
        text = path.read_text(errors="replace")
    except OSError:
        return rows
    for line in text.splitlines():
        try:
            row = json.loads(line)
        except ValueError:
            continue
        if isinstance(row, dict):
            rows.append(row)
    return rows


def list_runs(run_logs):
    """Run names, newest first (the stamp sorts by date)."""
    try:
        return sorted((p.name for p in run_logs.iterdir() if p.is_dir() and RUN_NAME.fullmatch(p.name)),
                      reverse=True)
    except OSError:
        return []


def wilson(k, n, z=1.96):
    """95 % Wilson score interval for k successes in n: unlike the normal
    approximation it stays meaningful at 20 out of 20."""
    if n == 0:
        return None
    p = k / n
    d = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / d
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return [max(0.0, mid - half), min(1.0, mid + half)]


def is_monte_carlo(pid):
    """Is pid a live monte_carlo.sh? The name is checked because a pid is
    reused after its process ends."""
    try:
        out = subprocess.run(["ps", "-p", str(int(pid)), "-o", "command="],
                             capture_output=True, text=True, timeout=5).stdout
    except (OSError, ValueError, TypeError, subprocess.SubprocessError):
        return False
    return "monte_carlo" in out


def read_meta(run):
    try:
        meta = json.loads((run / "run.json").read_text())
        return meta if isinstance(meta, dict) else {}
    except (OSError, ValueError):
        return {}


def case_events(run, seed):
    """GNC mode changes, hold points and aborts from the case's cFS log, then
    the docking mechanism's steps from its sim log."""
    out = []
    for suffix, pattern in (("cfs", EVENT), ("sim", MECH)):
        path = run / f"seed_{seed}" / f"closed_loop_seed_{seed}_{suffix}.log"
        try:
            text = path.read_text(errors="replace")
        except OSError:
            continue
        for line in text.splitlines():
            m = pattern.search(line)
            if m and " latch " not in line:
                out.append(m.group(1).strip())
    return out


def outside(row):
    """The requirements whose limits this case broke."""
    return [req for req, _, f, lo, hi, _ in mc_verify.LIMITS
            if isinstance(row.get(f), (int, float)) and not lo <= row[f] <= hi]


def requirements(rows):
    """mc_verify.py's report, except that a limit some case broke shows as
    FAIL even while another case lacks the value (mc_verify says MISSING)."""
    out = []
    for req, what, verdict, detail in mc_verify.verify(rows):
        field = next((x[2] for x in mc_verify.LIMITS if x[0] == req), None)
        if verdict == "MISSING" and field:
            have = [r for r in rows if isinstance(r.get(field), (int, float))]
            again = next(r for r in mc_verify.verify(have) if r[0] == req) if have else None
            if again and again[2] == "FAIL":
                verdict, detail = "FAIL", f"{again[3]}; {detail}"
        out.append((req, what, verdict, detail))
    return out


def is_good(row):
    return bool(row.get("docked")) and not outside(row) and not (
        row.get("aborted") or row.get("error") or row.get("sim_errors") or not row.get("link_ok", True))


def timing(run, meta, rows):
    """(run start, [case durations], end of the last finished case), from the
    file times monte_carlo.sh leaves behind."""
    ends = sorted(t for t in (mtime(run / f"closed_loop_{r.get('seed')}.out") for r in rows) if t)
    built = mtime(run / "fsw_build.log")
    start = meta.get("started")
    if not isinstance(start, (int, float)):
        try:
            start = time.mktime(time.strptime(run.name[3:18], "%Y%m%d_%H%M%S"))
        except ValueError:
            start = built
    marks = ([built] if built else []) + ends
    return start, [b - a for a, b in zip(marks, marks[1:]) if b > a], ends[-1] if ends else built


def chart(field, title, unit, dec, rows, base):
    points = [[r.get("seed"), r[field]] for r in rows
              if isinstance(r.get(field), (int, float)) and math.isfinite(r[field])]
    vals = [v for _, v in points]
    limit = next(((lo, hi) for _, _, f, lo, hi, _ in mc_verify.LIMITS if f == field), None)
    b = mc_compare.summary(base, field)
    return {
        "field": field, "title": title, "unit": unit, "dec": dec, "points": points,
        # A lower limit of 0 bounds nothing: these quantities are magnitudes
        "lo": limit[0] if limit and limit[0] > 0 else None, "hi": limit[1] if limit else None,
        "mean": statistics.mean(vals) if vals else None,
        "sd": statistics.stdev(vals) if len(vals) > 1 else None,
        "min": min(vals) if vals else None, "max": max(vals) if vals else None,
        "base_mean": b[0] if b else None, "base_sd": b[1] if b else None,
    }


def baseline_check(meta, rows, complete):
    """The mc_compare.py gate on the cases so far. Until the run is complete
    the baseline is cut to the same seeds, so both sides flew the same
    dispersions; the complete run is judged as the gate itself judges it."""
    path = Path(meta.get("baseline") or BASELINE)
    if meta.get("container"):       # the container's path; the same file is here
        path = BASELINE.parent / path.name
    base = read_rows(path)
    out = {"name": path.name, "cases": len(base), "min": MIN_COMPARE}
    if not base:
        return dict(out, state="none"), base
    used = base
    if not complete:
        seeds = {r.get("seed") for r in rows}
        used = [r for r in base if r.get("seed") in seeds]
    # A finished run is judged however short only if it asked for the gate
    if min(len(rows), len(used)) < MIN_COMPARE and not (complete and meta.get("baseline")):
        return dict(out, state="early"), base
    _, fails = mc_compare.compare(used, rows, 1.0, 2.0)
    return dict(out, state="differs" if fails else "matches", fails=fails, used=len(used)), base


def run_state(run, now=None, alive=is_monte_carlo):
    """Everything the page shows about one run."""
    now = time.time() if now is None else now
    meta = read_meta(run)
    rows = read_rows(run / "results.jsonl")
    done = {r.get("seed") for r in rows}
    started_seeds = {int(p.name[5:]) for p in run.glob("seed_*") if p.name[5:].isdigit()}
    first, last = meta.get("first"), meta.get("last")
    if isinstance(first, int) and isinstance(last, int):
        seeds = list(range(first, last + 1))
    else:
        seeds = sorted(started_seeds | {s for s in done if isinstance(s, int)})
    open_seeds = sorted(started_seeds - done)
    start, durations, last_end = timing(run, meta, rows)

    complete = bool(meta) and len(rows) >= len(seeds)
    if complete:
        live = False
    elif meta and not meta.get("container"):
        live = alive(meta.get("pid"))
    else:
        times = [mtime(p) for p in (run, run / "results.jsonl", *run.glob("closed_loop_*.out"),
                                    *(q for s in open_seeds for q in (run / f"seed_{s}").glob("*.log")))]
        live = now - max((t for t in times if t), default=0) < QUIET_S and bool(open_seeds or not rows)
        # Total unknown: a quiet run with every started case finished is complete
        complete = not meta and not live and bool(rows) and not open_seeds
    if complete:
        state = "finished"
    elif live:
        state = "running" if started_seeds else "building"
    else:
        state = "stopped"

    typical = statistics.median(durations) if durations else None
    current = None
    if state == "running" and open_seeds:
        seed = open_seeds[-1]
        events = case_events(run, seed)
        current = {"seed": seed, "elapsed": max(0.0, now - last_end) if last_end else None, "events": events}
    remaining = None
    if state == "running" and meta and typical:
        flown = min(current["elapsed"] or 0.0, typical) if current else 0.0
        remaining = max(0.0, (len(seeds) - len(rows)) * typical - flown)

    base_check, base = baseline_check(meta, rows, complete)
    docked = sum(1 for r in rows if r.get("docked"))
    keep = ("seed", "docked", "aborted", "error", "link_ok", "sim_errors", *(c[0] for c in CHARTS))
    return finite({
        "run": run.name, "state": state, "now": now, "started": start,
        "ended": None if live else last_end, "total": len(seeds) if meta or complete else None,
        "seeds": seeds, "typical_s": typical, "remaining_s": remaining, "current": current,
        "outcomes": dict(mc_compare.outcomes(rows), docked=docked, interval=wilson(docked, len(rows))),
        "rows": [dict({k: r[k] for k in keep if k in r}, good=is_good(r), outside=outside(r)) for r in rows],
        "charts": [chart(*c, rows, base) for c in CHARTS],
        "requirements": requirements(rows) if rows else [],
        "baseline": base_check,
    })


def case_detail(run, seed):
    """One case: its result row, its events, where its logs are, and the end
    of its output if it produced no clean result."""
    row = next((r for r in read_rows(run / "results.jsonl") if r.get("seed") == seed), None)
    case = run / f"seed_{seed}"
    if row is None and not case.is_dir():
        return None
    tail = []
    if row is not None and not is_good(row):
        try:
            text = (run / f"closed_loop_{seed}.out").read_text(errors="replace")
            tail = text.replace(str(ROOT) + "/", "").splitlines()[-15:]
        except OSError:
            pass
    return finite({"seed": seed, "row": row, "good": row is not None and is_good(row),
                   "outside": outside(row or {}),
                   "events": case_events(run, seed), "tail": tail,
                   "logs": f"run_logs/{run.name}/seed_{seed}/"})


def host_ok(host):
    """Answer only to an IP address, localhost or this machine's own name, so
    a web site can't read the page's data through DNS rebinding."""
    name = urlsplit("//" + host).hostname or ""
    try:
        ipaddress.ip_address(name)
        return True
    except ValueError:
        own = socket.gethostname().lower()
        return name in ("localhost", own, own.split(".")[0] + ".local")


def _json(h, payload):
    body = json.dumps(payload, separators=(",", ":")).encode()
    h.send_response(200)
    h.send_header("Content-Type", "application/json")
    h.send_header("Content-Length", str(len(body)))
    h.send_header("Cache-Control", "no-store")
    h.end_headers()
    h.wfile.write(body)


def _state(h, q, run_logs):
    runs = list_runs(run_logs)
    name = q.get("run", [""])[0] or (runs[0] if runs else "")
    if not runs:
        _json(h, {"runs": [], "state": "none"})
    elif name not in runs:
        h.send_error(404)
    else:
        _json(h, dict(run_state(run_logs / name), runs=runs))


def _case(h, q, run_logs):
    name, seed = q.get("run", [""])[0], q.get("seed", [""])[0]
    detail = None
    if name in list_runs(run_logs) and re.fullmatch(r"[0-9]{1,9}", seed):
        detail = case_detail(run_logs / name, int(seed))
    if detail is None:
        h.send_error(404)
    else:
        _json(h, detail)


def handle_get(h, path, query, run_logs):
    """Answer one GET of the dashboard through BaseHTTPRequestHandler h: the
    page, its files and its JSON. path is relative to where the dashboard is
    mounted ("/" for the page itself), so the ground console can serve it under
    /montecarlo/. The caller checks the Host header first."""
    if path == "/":
        serve_file(h, WEB, "index.html")
    elif path == "/api/state":
        _state(h, parse_qs(query), run_logs)
    elif path == "/api/case":
        _case(h, parse_qs(query), run_logs)
    else:
        serve_file(h, WEB, path.lstrip("/"))


class Handler(BaseHTTPRequestHandler):
    run_logs = RUN_LOGS

    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        if not host_ok(self.headers.get("Host", "")):
            self.send_error(403, "Unknown host name")
            return
        url = urlsplit(self.path)
        handle_get(self, url.path, url.query, self.run_logs)


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], (ConnectionError, TimeoutError)):  # a page going away is normal
            super().handle_error(request, client_address)


def lan_address():
    """This machine's address on the local network, or None. Connecting a UDP
    socket only picks a route: nothing is sent."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.strip().split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--lan", action="store_true", help="serve to the local network, to watch from a phone")
    ap.add_argument("--port", type=int, default=PORT, help="TCP port (default %(default)s)")
    a = ap.parse_args(argv)

    # SO_REUSEADDR lets macOS bind under another server's port: look first
    try:
        socket.create_connection(("127.0.0.1", a.port), timeout=0.5).close()
        sys.exit(f"mc_dashboard: something is already listening on port {a.port} (use --port)")
    except OSError:
        pass
    try:
        server = Server(("0.0.0.0" if a.lan else "127.0.0.1", a.port), Handler)
    except (OSError, OverflowError) as e:
        sys.exit(f"mc_dashboard: cannot serve on port {a.port}: {e}")
    print(f"Monte Carlo dashboard: http://localhost:{a.port}/")
    if a.lan:
        addr = lan_address()
        print(f"  on your phone:       http://{addr}:{a.port}/  (same Wi-Fi)" if addr
              else "  no network address found: is this machine connected?")
    else:
        print("  this machine only; add --lan to watch from a phone")
    print("Ctrl-C stops the dashboard, not the run.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
