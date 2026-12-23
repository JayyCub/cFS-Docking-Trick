#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Starts and stops the flight software several times in a row and requires every
# start to be a power-on that gets ready (fault protection armed), as a Monte
# Carlo and a scenario restart need.
#
#   tools/reboot_check.sh [times]      (default 3)
#
# Most useful inside the all-in-one container (compose.yaml), where the runs
# share one container's memory. Publishes cFS's ports: run it on its own.
# Logs: run_logs/reboot_<n>.log. Exit status: 0 if every start got ready.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=scripts/lib.sh
source "$ROOT/scripts/lib.sh"
mkdir -p "$ROOT/run_logs"
trap 'cfs_stop 3' EXIT

for n in $(seq 1 "${1:-3}"); do
    LOG="$ROOT/run_logs/reboot_$n.log"
    cfs_start "$LOG"
    wait_until "start $n of the flight software" 60 "$LOG" cfs_ready "$LOG"
    grep -q 'Starting the cFE with a POWER ON reset' "$LOG" || fail "Start $n was not a power-on." "$LOG"
    say "start $n: ready"
    cfs_stop 3
done
