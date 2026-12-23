# SPDX-License-Identifier: Apache-2.0
"""
The simulation's selectable scenarios, for the ground tools: read from the sim's
own Modified_data/scenarios.py, so there is one list.

The console cannot restart the simulation itself; run.sh can. When run.sh starts
the console it names a request file in RPOD_SCENARIO_FILE. The console writes the
scenario the operator picked there, run.sh notices, restarts the flight software
and the simulation with it, and keeps the scenario being flown in <file>.current.
Without RPOD_SCENARIO_FILE the list can be shown but not chosen from.

    python3 ground/scenarios.py            list the scenarios
    python3 ground/scenarios.py --check N  exit 0 if N is a scenario
"""

import argparse
import os
import sys
from pathlib import Path

SCENARIOS_PY = Path(__file__).resolve().parent.parent / "sim" / "SIM_rpod" / "Modified_data" / "scenarios.py"
DEFAULT = "nominal"


def load(path=SCENARIOS_PY) -> dict:
    """{name: {title, summary, expect, ...}} in the file's order."""
    ns = {}
    exec(compile(Path(path).read_text(), str(path), "exec"), ns)
    return ns["SCENARIOS"]


def _request_file():
    name = os.environ.get("RPOD_SCENARIO_FILE")
    return Path(name) if name else None


def state() -> dict:
    """What the console shows: the list, what is flying, and whether it can change."""
    request = _request_file()
    current = None
    if request:
        try:
            current = Path(f"{request}.current").read_text().strip() or None
        except OSError:
            pass
    return {"scenarios": [{"name": n, "title": s["title"], "summary": s["summary"], "expect": s["expect"]}
                          for n, s in load().items()],
            "current": current, "can_restart": request is not None,
            "pending": bool(request and request.exists())}


def request(name) -> str:
    """Ask run.sh to restart with this scenario: "OK" or "ERROR: why"."""
    if not isinstance(name, str) or name not in load():
        return f"ERROR: no scenario {name!r}"
    target = _request_file()
    if target is None:
        return "ERROR: only a console started by run.sh can restart the simulation"
    tmp = Path(f"{target}.tmp")
    try:
        tmp.write_text(name + "\n")
        os.replace(tmp, target)       # run.sh never reads half a name
    except OSError as e:
        return f"ERROR: {e}"
    return "OK"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", metavar="NAME", help="exit 0 if NAME is a scenario, 1 if not; print nothing")
    a = ap.parse_args()
    if a.check is not None:
        return 0 if a.check in load() else 1
    for name, s in load().items():
        print(f"{name:<20} {s['title']} (expected: {s['expect']})\n{'':<20} {s['summary']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
