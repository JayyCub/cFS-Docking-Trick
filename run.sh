#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# One-command launch on macOS or Linux: the flight software (cFS, in Docker),
# the NASA Trick/JEOD simulation (the world), the ground console and the 3D
# viewer. Ctrl+C stops it all.
#
# Usage: ./run.sh [--fast] [--scenario NAME]
#   --fast   don't pace the simulation to wall-clock time (it then runs as fast
#            as cFS answers, ~18x real time; the viewer still follows along)
#   --scenario NAME   start pose and failures to fly (--list-scenarios shows
#            them; default nominal). The console can also pick one: run.sh then
#            restarts the flight software and the simulation, and the console
#            stays up.
#   RPOD_NO_BROWSER=1 ./run.sh   don't open the console / viewer tabs
#
# Each stage waits for a real signal from the one before it, because the order
# matters:
#   1. cFS first. The sim holds at t=0 until cFS answers, but cFS must be up for
#      the ground console's telemetry enable to land.
#   2. Ground console once CI_LAB is listening (it also serves the viewer).
#   3. The Trick sim (built first if needed), then wait for lock-step and NAV.
#
# Guidance stays inhibited until you press GO on the console.
# Logs for each run go to run_logs/.

set -uo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
CONSOLE_URL="http://localhost:8080"
REALTIME=1
SCENARIO="${RPOD_SCENARIO:-nominal}"
while [ $# -gt 0 ]; do
    case "$1" in
        --fast) REALTIME=0 ;;
        --scenario) SCENARIO="${2:-}"; shift ;;
        --list-scenarios) exec python3 "$ROOT/ground/scenarios.py" ;;
        *) echo "usage: ./run.sh [--fast] [--scenario NAME] [--list-scenarios]" >&2; exit 2 ;;
    esac
    [ $# -gt 0 ] && shift
done

BUILD_TIMEOUT_S=900      # a first flight-software build takes about 1.5 minutes
DOCKER_TIMEOUT_S=120
TELEMETRY_TIMEOUT_S=30
ENGAGE_TIMEOUT_S=120
NAV_TIMEOUT_S=60

LOG_DIR="$ROOT/run_logs"
STAMP="$(date +%Y%m%d_%H%M%S)"
FLIGHT=1                 # counts restarts from the console
CFS_LOG="$LOG_DIR/run_${STAMP}_cfs.log"
CONSOLE_LOG="$LOG_DIR/run_${STAMP}_console.log"
SIM_LOG="$LOG_DIR/run_${STAMP}_sim.log"
SIM_BUILD_LOG="$LOG_DIR/run_${STAMP}_sim_build.log"
# The console asks for another scenario through this file (ground/scenarios.py)
export RPOD_SCENARIO_FILE="$LOG_DIR/.scenario_$STAMP"

CFS_PID=""
CONSOLE_PID=""
SIM_PID=""
CLEANED_UP=0

# Fails the run as soon as something that should be up has died.
check_alive() {
    if [ -n "$CFS_PID" ] && ! kill -0 "$CFS_PID" 2>/dev/null; then
        CFS_PID=""
        fail "cFS stopped unexpectedly." "$CFS_LOG"
    fi
    if [ -n "$CONSOLE_PID" ] && ! kill -0 "$CONSOLE_PID" 2>/dev/null; then
        CONSOLE_PID=""
        fail "The ground console stopped unexpectedly." "$CONSOLE_LOG"
    fi
    if [ -n "$SIM_PID" ] && ! kill -0 "$SIM_PID" 2>/dev/null; then
        SIM_PID=""
        fail "The simulation stopped unexpectedly." "$SIM_LOG"
    fi
}

# shellcheck source=scripts/lib.sh
source "$ROOT/scripts/lib.sh"

cleanup() {
    [ "$CLEANED_UP" = 1 ] && return
    CLEANED_UP=1
    [ -n "$CFS_PID$CONSOLE_PID$SIM_PID" ] || return
    trap '' INT TERM
    rm -f "$RPOD_SCENARIO_FILE" "$RPOD_SCENARIO_FILE.current" "$RPOD_SCENARIO_FILE.tmp"
    echo
    say "Shutting down"
    [ -n "$SIM_PID" ] && kill "$SIM_PID" 2>/dev/null
    [ -n "$CONSOLE_PID" ] && kill "$CONSOLE_PID" 2>/dev/null
    if [ -n "$CFS_PID" ]; then
        cfs_stop 5
        wait "$CFS_PID" 2>/dev/null
    fi
    say "Stopped. Logs: $LOG_DIR/run_${STAMP}_*.log"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

console_up() { curl -fsS -o /dev/null --max-time 2 "$CONSOLE_URL/state" 2>/dev/null; }
nav_valid()  { grep -q '"RELNAV"' <<<"$(curl -fsS --max-time 2 "$CONSOLE_URL/state" 2>/dev/null)"; }
rx_packets() {   # telemetry packets the console has received so far
    curl -fsS --max-time 2 "$CONSOLE_URL/state" 2>/dev/null |
        python3 -c 'import json, sys; print(json.load(sys.stdin)["rx"]["packets"])' 2>/dev/null || echo 0
}

# --- Preflight -------------------------------------------------------------

case "$(rpod_platform)" in
    Darwin|Linux) ;;
    *) fail "run.sh supports macOS and Linux (the Trick simulation needs one of them)." ;;
esac
# shellcheck source=scripts/env.sh
source "$ROOT/scripts/env.sh"
[ -x "$TRICK_HOME/bin/trick-CP" ] || fail "NASA Trick not found at $TRICK_HOME (see docs/OPERATIONS.md)."
[ -d "$JEOD_HOME/models" ] || fail "NASA JEOD not found at $JEOD_HOME (see docs/OPERATIONS.md)."
[ -f "$ROOT/fsw/cfe/CMakeLists.txt" ] || fail "fsw/ submodules are missing. Run: git submodule update --init"
command -v curl >/dev/null || fail "curl is required."
python3 -c 'import sys; sys.exit(sys.version_info < (3, 10))' 2>/dev/null ||
    fail "ground/console_server.py needs Python 3.10 or newer."
python3 "$ROOT/ground/scenarios.py" --check "$SCENARIO" ||
    fail "No scenario \"$SCENARIO\". ./run.sh --list-scenarios shows them."
sim_running && fail "A simulation (S_main) is already running. Stop it first."
require_free UDP 5006 "the simulation (SimLink)"
require_free TCP 7777 "the simulation's variable server"
require_free UDP 2234 "the ground console"
require_free TCP 8080 "the ground console"

mkdir -p "$LOG_DIR"
docker_start "$DOCKER_TIMEOUT_S"

# --- The stages -------------------------------------------------------------

start_cfs() {
    say "Building (if needed) and starting the flight software"
    say "Follow along with: tail -f $CFS_LOG"
    cfs_start "$CFS_LOG"
    wait_until "cFS to boot" "$BUILD_TIMEOUT_S" "$CFS_LOG" cfs_ready "$CFS_LOG"
    say "cFS is up"
}

start_console() {
    say "Starting the ground console"
    (cd "$ROOT" && exec python3 -u ground/console_server.py) </dev/null >"$CONSOLE_LOG" 2>&1 &
    CONSOLE_PID=$!
    wait_until "the ground console" 15 "$CONSOLE_LOG" console_up
}

# The console enables telemetry when it starts, but that can be dropped, and a
# restarted cFS needs its own: resend until new packets arrive.
wait_telemetry() {  # wait_telemetry <packets received before this cFS>
    local start=$SECONDS next_enable=$((SECONDS + ${2:-5}))
    until [ "$(rx_packets)" -gt "$1" ]; do
        check_alive
        [ $((SECONDS - start)) -lt "$TELEMETRY_TIMEOUT_S" ] ||
            fail "No telemetry from cFS after ${TELEMETRY_TIMEOUT_S}s." "$CONSOLE_LOG"
        if [ "$SECONDS" -ge "$next_enable" ]; then
            curl -fsS -o /dev/null --max-time 2 -H 'Content-Type: application/json' \
                -d '{"cmd":"to_enable"}' "$CONSOLE_URL/cmd"
            next_enable=$((SECONDS + 5))
        fi
        sleep 1
    done
    say "Telemetry is flowing"
}

start_sim() {
    local start pace="as fast as cFS answers"
    [ "$REALTIME" = 1 ] && pace="paced to real time"
    say "Starting the simulation ($pace), scenario: $SCENARIO"
    (cd "$RPOD_SIM_DIR" && RPOD_SCENARIO="$SCENARIO" RPOD_REALTIME=$([ "$REALTIME" = 1 ] && echo 1) \
        exec "$EXE" RUN_nominal/input.py) </dev/null >"$SIM_LOG" 2>&1 &
    SIM_PID=$!
    echo "$SCENARIO" >"$RPOD_SCENARIO_FILE.current"

    wait_until "lock-step with cFS" "$ENGAGE_TIMEOUT_S" "$SIM_LOG" sim_engaged "$SIM_LOG"
    say "Lock-step engaged"

    # NAV can legitimately take longer from far away, so this one only warns.
    start=$SECONDS
    until nav_valid || [ $((SECONDS - start)) -ge "$NAV_TIMEOUT_S" ]; do
        check_alive
        sleep 1
    done
    if nav_valid; then
        say "NAV is valid"
    else
        warn "NAV not valid after ${NAV_TIMEOUT_S}s. Check the NAV panel before pressing GO."
    fi
}

# The console asked for a scenario: a fresh cFS and a fresh world, so nothing
# (a latched abort, a fired FDIR response) carries over from the last flight.
restart_flight() {
    local packets
    SCENARIO="$(cat "$RPOD_SCENARIO_FILE")"
    rm -f "$RPOD_SCENARIO_FILE"
    python3 "$ROOT/ground/scenarios.py" --check "$SCENARIO" || { warn "No scenario \"$SCENARIO\"; ignored."; return; }
    say "Restarting with scenario: $SCENARIO"
    kill "$SIM_PID" 2>/dev/null
    wait "$SIM_PID" 2>/dev/null
    SIM_PID=""
    cfs_stop 5
    wait "$CFS_PID" 2>/dev/null
    CFS_PID=""
    packets="$(rx_packets)"
    FLIGHT=$((FLIGHT + 1))
    CFS_LOG="$LOG_DIR/run_${STAMP}_${FLIGHT}_cfs.log"
    SIM_LOG="$LOG_DIR/run_${STAMP}_${FLIGHT}_sim.log"
    start_cfs
    wait_telemetry "$packets" 0
    start_sim
    say "Ready. Press GO at $CONSOLE_URL"
}

# --- Start everything -------------------------------------------------------

start_cfs
start_console
wait_telemetry 0
[ -n "${RPOD_NO_BROWSER:-}" ] || open_url "$CONSOLE_URL"

say "Building the simulation if needed (a first JEOD build takes ~15 minutes)"
EXE="$(sim_build "$SIM_BUILD_LOG")" || fail "The simulation did not build." "$SIM_BUILD_LOG"
[ -x "$EXE" ] || fail "No simulation executable in $RPOD_SIM_DIR after the build."
start_sim

[ -n "${RPOD_NO_BROWSER:-}" ] || open_url "$CONSOLE_URL/viewer/"
echo
say "Ready. Press GO at $CONSOLE_URL (or run: python3 ground/gnc_cmd.py go)"
say "3D view: $CONSOLE_URL/viewer/"
say "Press Ctrl+C here to stop everything."

# --- Run until something ends ----------------------------------------------

while kill -0 "$SIM_PID" 2>/dev/null; do
    sleep 1
    [ -f "$RPOD_SCENARIO_FILE" ] && restart_flight
    kill -0 "$SIM_PID" 2>/dev/null || break   # normal end (stop time): not a failure
    check_alive
done
SIM_PID=""
say "The simulation ended (see $SIM_LOG)"
