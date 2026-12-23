#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Unattended closed-loop run: cFS (Docker) + the Trick/JEOD sim, with
# tools/auto_go.py standing in for the operator's GO at each hold point.
#
#   tools/closed_loop.sh [RUN_dir] [stop_s]
#     RUN_dir  input directory under sim/SIM_rpod (default RUN_nominal)
#     stop_s   sim stop time (default 2400)
#
# Environment (optional; tools/monte_carlo.sh sets them so it knows every
# path in advance):
#   CLOSED_LOOP_DIR         directory for the logs (default run_logs)
#   CLOSED_LOOP_STAMP       name stamp of the logs (default the start time)
#   CLOSED_LOOP_SKIP_BUILD  1 = the caller already built the sim and the flight software
#
# Builds the sim first (sim/build.sh: a no-op when it is current, a clean build
# when a model header changed, so the run never uses stale member offsets).
# Leaves logs in <dir>/closed_loop_<stamp>_{sim_build,cfs,sim,auto_go}.log,
# the flight recorder files in <dir>/closed_loop_<stamp>_fdr/, and the sim's
# recordings in sim/SIM_rpod/<RUN_dir>/. Exit status: auto_go's (0 docked,
# 2 abort, 1 timeout), or 3 if something failed to build or start.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=scripts/lib.sh
source "$ROOT/scripts/lib.sh"
RUN="${1:-RUN_nominal}"
STOP="${2:-2400}"
STAMP="${CLOSED_LOOP_STAMP:-$(date +%Y%m%d_%H%M%S)}"
LOGS="${CLOSED_LOOP_DIR:-$ROOT/run_logs}"
PREFIX="$LOGS/closed_loop_${STAMP}"
BUILD_LOG="${PREFIX}_sim_build.log"
CFS_LOG="${PREFIX}_cfs.log"
SIM_LOG="${PREFIX}_sim.log"
GO_LOG="${PREFIX}_auto_go.log"
mkdir -p "$LOGS"

SIM_PID=""
CFS_STARTED=0
# shellcheck disable=SC2317,SC2329  # run by the EXIT trap below (0.9 says SC2317, 0.10+ SC2329)
cleanup() {
    [ -n "$SIM_PID" ] && kill "$SIM_PID" 2>/dev/null
    # Only the container this run started: an early exit (no build, Docker
    # down, another sim running) must not stop someone else's cFS.
    [ "$CFS_STARTED" = 1 ] && cfs_stop 3
}
trap cleanup EXIT

# shellcheck source=/dev/null
source "$ROOT/scripts/env.sh"
SIM_DIR="$RPOD_SIM_DIR"
if [ "${CLOSED_LOOP_SKIP_BUILD:-0}" != 1 ]; then
    "$ROOT/sim/build.sh" >"$BUILD_LOG" 2>&1 || {
        echo "closed_loop: the sim did not build (see $BUILD_LOG)"
        tail -20 "$BUILD_LOG"
        exit 3
    }
fi
EXE="$(sim_exe)"
[ -x "$EXE" ] || { echo "closed_loop: no sim executable; build it with sim/build.sh"; exit 3; }

docker_up || { echo "closed_loop: Docker is not running"; exit 3; }
# A sim left over from an earlier run of this checkout would hold the SimLink /
# variable-server ports. Match only this executable as the command itself: a
# bare "S_main_*.exe" pattern also matched the linker writing it, editors and
# other checkouts' sims.
pkill -f "^${EXE} " 2>/dev/null && sleep 1
# Any other sim (an interactive run, another checkout) holds them too: refuse,
# as run.sh does, rather than kill someone else's run.
if sim_running; then
    echo "closed_loop: another Trick sim is running (it holds the SimLink / variable-server ports); stop it first"
    pgrep -fl "^[^ ]*S_main_[^ ]*[.]exe( |$)"
    exit 3
fi
CFS_STARTED=1
rm -f "$RPOD_CFS_CF_DIR"/fdr_*.dat
# Builds the flight software first if anything changed (a no-op otherwise),
# unless the caller already built it.
if [ "${CLOSED_LOOP_SKIP_BUILD:-0}" = 1 ]; then
    cfs_start "$CFS_LOG" nobuild
else
    cfs_start "$CFS_LOG"
fi
start=$SECONDS
BOOT_TIMEOUT=600          # it may be compiling
[ "${CLOSED_LOOP_SKIP_BUILD:-0}" = 1 ] && BOOT_TIMEOUT=90
until cfs_ready "$CFS_LOG"; do
    if [ $((SECONDS - start)) -ge "$BOOT_TIMEOUT" ] || ! kill -0 "$CFS_PID" 2>/dev/null; then
        echo "closed_loop: cFS did not boot"; tail -20 "$CFS_LOG"; exit 3
    fi
    sleep 1
done

(cd "$SIM_DIR" && RPOD_STOP="$STOP" exec "$EXE" "$RUN/input.py") >"$SIM_LOG" 2>&1 &
SIM_PID=$!
python3 "$ROOT/tools/auto_go.py" "$CFS_LOG" --timeout 1800 >"$GO_LOG" 2>&1 &
GO_PID=$!

# The sim runs to its stop time (soft capture -> retraction -> hard mate
# happen after GNC reports DOCKED). auto_go's verdict is the exit status.
wait "$SIM_PID"
SIM_PID=""
if kill -0 "$GO_PID" 2>/dev/null; then
    kill "$GO_PID" 2>/dev/null
    wait "$GO_PID" 2>/dev/null
    RC=1
else
    wait "$GO_PID"
    RC=$?
fi

# Keep this run's flight recorder files (the next run deletes them). Stop
# cFS first so the recorder closes its files.
cfs_stop 3
shopt -s nullglob
FDR=("$RPOD_CFS_CF_DIR"/fdr_*.dat)
if [ ${#FDR[@]} -gt 0 ]; then
    mkdir -p "${PREFIX}_fdr"
    cp "${FDR[@]}" "${PREFIX}_fdr/"
fi
shopt -u nullglob

echo "closed_loop: auto_go exit $RC; logs ${PREFIX}_*.log"
grep -E "GNC mode|HOLD POINT|ABORT" "$CFS_LOG" | sed 's/.*GNC_APP [0-9]*: //' | tail -12
grep -E "DockingMechanism" "$SIM_LOG" | tail -12
exit $RC
