#!/usr/bin/env bash
# Unattended closed-loop run: cFS (Docker) + the Trick/JEOD sim, with
# tools/auto_go.py standing in for the operator's GO at each hold point.
#
#   tools/closed_loop.sh [RUN_dir] [stop_s]
#     RUN_dir  input directory under sim/SIM_rpod (default RUN_nominal)
#     stop_s   sim stop time (default 2400)
#
# Leaves logs in run_logs/closed_loop_<stamp>_{cfs,sim,auto_go}.log and the
# sim's recordings in sim/SIM_rpod/<RUN_dir>/. Exit status: auto_go's
# (0 docked, 2 abort, 1 timeout), or 3 if something failed to start.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUN="${1:-RUN_nominal}"
STOP="${2:-2400}"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOGS="$ROOT/run_logs"
CFS_LOG="$LOGS/closed_loop_${STAMP}_cfs.log"
SIM_LOG="$LOGS/closed_loop_${STAMP}_sim.log"
GO_LOG="$LOGS/closed_loop_${STAMP}_auto_go.log"
mkdir -p "$LOGS"

SIM_PID=""
cleanup() {
    [ -n "$SIM_PID" ] && kill "$SIM_PID" 2>/dev/null
    docker stop -t 3 cfs-dev >/dev/null 2>&1
}
trap cleanup EXIT

# shellcheck source=/dev/null
source "$ROOT/env.sh"
SIM_DIR="$ROOT/sim/SIM_rpod"
EXE="$(ls "$SIM_DIR"/S_main_*.exe 2>/dev/null | head -1)"
[ -x "$EXE" ] || { echo "closed_loop: build the sim first (cd sim/SIM_rpod && trick-CP TRICKIFIED=1)"; exit 3; }

docker info >/dev/null 2>&1 || { echo "closed_loop: Docker is not running"; exit 3; }
# A sim left over from an earlier run would hold the SimLink / variable-server ports.
pkill -f "[S]_main_.*[.]exe" 2>/dev/null && sleep 1
docker rm -f cfs-dev >/dev/null 2>&1
rm -f "$ROOT"/cFS/build-native_std/exe/cpu1/cf/fdr_*.dat
"$ROOT/cfs-dev.sh" bash -c 'cd build-native_std/exe/cpu1 && exec ./core-cpu1' </dev/null >"$CFS_LOG" 2>&1 &

for _ in $(seq 1 90); do
    grep -q 'Set LC state command: new state = 1' "$CFS_LOG" 2>/dev/null && break
    sleep 1
done
grep -q 'Set LC state command: new state = 1' "$CFS_LOG" || { echo "closed_loop: cFS did not boot"; tail -20 "$CFS_LOG"; exit 3; }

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

echo "closed_loop: auto_go exit $RC; logs run_logs/closed_loop_${STAMP}_*.log"
grep -E "GNC mode|HOLD POINT|ABORT" "$CFS_LOG" | sed 's/.*GNC_APP [0-9]*: //' | tail -12
grep -E "DockingMechanism" "$SIM_LOG" | tail -12
exit $RC
