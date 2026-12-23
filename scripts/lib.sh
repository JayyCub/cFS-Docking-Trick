# SPDX-License-Identifier: Apache-2.0
# shellcheck shell=bash
# Shared helpers for the launch scripts (run.sh, tools/closed_loop.sh).
# Source it after setting ROOT to the repository root:
#
#   ROOT="$(cd "$(dirname "$0")" && pwd)"; source "$ROOT/scripts/lib.sh"
#
# Both the interactive launcher and the unattended test runs use these, so
# they start cFS the same way and agree on when it is ready.

RPOD_CONTAINER="${CFS_CONTAINER:-cfs-dev}"
RPOD_SIM_DIR="$ROOT/sim/SIM_rpod"
# The flight computer's working directory, as the host sees it: the cFS
# container mounts fsw/ at /cfs and runs from /cfs/build/exe/cpu1.
RPOD_CFS_EXE_DIR="$ROOT/fsw/build/exe/cpu1"
# shellcheck disable=SC2034  # used by the scripts that source this file
RPOD_CFS_CF_DIR="$RPOD_CFS_EXE_DIR/cf"

say()  { printf '==> %s\n' "$*"; }
warn() { printf 'WARNING: %s\n' "$*" >&2; }

# fail <message> [log file to show the end of]
fail() {
    printf '\nERROR: %s\n' "$1" >&2
    if [ -n "${2:-}" ] && [ -f "$2" ]; then
        printf '\n--- last lines of %s ---\n' "$2" >&2
        tail -n 25 "$2" >&2
    fi
    exit 1
}

# Scripts that supervise child processes define their own check_alive; the
# default does nothing.
if ! declare -F check_alive >/dev/null; then
    check_alive() { :; }
fi

# wait_until <description> <timeout s> <log for errors> <command...>
wait_until() {
    local what="$1" timeout="$2" log="$3" start=$SECONDS next_note=30
    shift 3
    until "$@"; do
        check_alive
        if [ $((SECONDS - start)) -ge "$timeout" ]; then
            fail "Timed out after ${timeout}s waiting for $what." "$log"
        fi
        if [ $((SECONDS - start)) -ge "$next_note" ]; then
            say "Still waiting for $what ($((SECONDS - start))s)"
            next_note=$((next_note + 30))
        fi
        sleep 1
    done
}

# --- Platform ------------------------------------------------------------

rpod_platform() { uname -s; }   # Darwin or Linux

open_url() {
    case "$(rpod_platform)" in
        Darwin) open "$1" ;;
        *) if command -v xdg-open >/dev/null && xdg-open "$1" >/dev/null 2>&1; then :; else say "Open $1"; fi ;;
    esac
}

# --- Ports ---------------------------------------------------------------

# Prints the process bound to a local port, if any. Only counts a socket bound
# to the port: lsof also lists sockets aimed at it, and Docker Desktop leaves
# one of those behind on 5006 after every run.
port_owner() {  # port_owner <TCP|UDP> <port>
    command -v lsof >/dev/null || return 0
    lsof -nP "-i$1:$2" 2>/dev/null | awk -v port=":$2" '
        NR > 1 {
            split($9, ends, "->")
            if (substr(ends[1], length(ends[1]) - length(port) + 1) == port) {
                print $1 " (PID " $2 ")"
                exit
            }
        }'
}

require_free() {  # require_free <TCP|UDP> <port> <what needs it>
    local owner
    owner="$(port_owner "$1" "$2")"
    [ -z "$owner" ] || fail "$1 port $2 is in use by $owner, and $3 needs it. Close that first (an earlier simulation or console still running is the usual cause)."
}

# --- Docker --------------------------------------------------------------

# Inside the all-in-one image (docker/sim.Dockerfile) cFS runs as a plain
# process next to the sim, and there is no Docker to talk to.
native_cfs() { [ "${RPOD_NATIVE_CFS:-0}" = 1 ]; }

docker_up() { native_cfs || docker info >/dev/null 2>&1; }

# Starts Docker if it is not running, and waits for it.
docker_start() {  # docker_start <timeout s>
    docker_up && return 0
    say "Starting Docker"
    case "$(rpod_platform)" in
        Darwin) open -a Docker || fail "Could not start Docker Desktop. Is it installed?" ;;
        *) fail "Docker is not running. Start it (e.g. 'sudo systemctl start docker') and try again." ;;
    esac
    wait_until "Docker to start" "$1" "" docker_up
}

# --- cFS -----------------------------------------------------------------

# Runs the flight software in the background, logging to <log>, and sets
# CFS_PID. By default it builds first if anything changed (a no-op otherwise;
# a first build takes about a minute and a half); pass "nobuild" to run the
# existing build as is (the Monte Carlo builds once up front). Any old
# container of the same name is replaced.
cfs_start() {  # cfs_start <log> [nobuild]
    local cmd='make && cd build/exe/cpu1 && exec ./core-cpu1'
    if [ "${2:-}" = nobuild ] || [ "${RPOD_PREBUILT:-0}" = 1 ]; then
        cmd='cd build/exe/cpu1 && exec ./core-cpu1'
    fi
    if native_cfs; then
        # A power cycle, as a new container is. Left to itself cFS finds the
        # last run's reserved memory and does a processor reset, after which SC
        # does not run RTS 1 and fault protection stays unarmed.
        cmd="$cmd --reset PO"
    else
        docker rm -f "$RPOD_CONTAINER" >/dev/null 2>&1 || true
    fi
    "$ROOT/scripts/cfs-dev.sh" bash -c "$cmd" </dev/null >"$1" 2>&1 &
    # shellcheck disable=SC2034  # read by the caller
    CFS_PID=$!
}

# Builds the flight software without starting it (no ports published, so it
# can run next to a live cFS).
cfs_build() {  # cfs_build <log>
    [ "${RPOD_PREBUILT:-0}" = 1 ] && { echo "using the prebuilt flight software" >"$1"; return 0; }
    CFS_NO_PORTS=1 CFS_CONTAINER="${RPOD_CONTAINER}-build" "$ROOT/scripts/cfs-dev.sh" make >"$1" 2>&1
}

cfs_stop() {  # cfs_stop [seconds before it is killed]
    if ! native_cfs; then
        docker stop -t "${1:-5}" "$RPOD_CONTAINER" >/dev/null 2>&1 || true
        return
    fi
    # cfs_start's chain of execs makes CFS_PID the flight executable itself
    [ -n "${CFS_PID:-}" ] || return 0
    kill -TERM "$CFS_PID" 2>/dev/null
    local end=$((SECONDS + ${1:-5}))
    while kill -0 "$CFS_PID" 2>/dev/null && [ "$SECONDS" -lt "$end" ]; do sleep 0.2; done
    kill -KILL "$CFS_PID" 2>/dev/null
    wait "$CFS_PID" 2>/dev/null
    return 0
}

# cFS is ready once ES is operational, the ground and simulation links are
# listening, and LC has armed fault protection (SC's power-on RTS 1).
cfs_ready() {  # cfs_ready <log>
    grep -q 'entering OPERATIONAL state' "$1" 2>/dev/null &&
    grep -q 'CI_LAB listening' "$1" &&
    grep -q 'SIM_IO: listening' "$1" &&
    grep -q 'Set LC state command: new state = 1' "$1"
}

# --- Simulation ----------------------------------------------------------

# Builds the Trick sim (sim/build.sh: a no-op when current, a clean build when
# a model header changed) and prints the executable's path.
sim_build() {  # sim_build <log>
    "$ROOT/sim/build.sh" >"$1" 2>&1 || return 1
    sim_exe
}

sim_exe() {
    local f
    for f in "$RPOD_SIM_DIR"/S_main_*.exe; do
        [ -e "$f" ] && { echo "$f"; return; }
    done
}

# True if any Trick sim is running (it would hold the SimLink and
# variable-server ports). Matches the executable as the command itself, not
# a linker or editor that has the name in its arguments.
sim_running() { pgrep -f "^[^ ]*S_main_[^ ]*[.]exe( |$)" >/dev/null 2>&1; }

sim_engaged() { grep -q 'lock-step engaged' "$1" 2>/dev/null; }  # sim_engaged <log>
