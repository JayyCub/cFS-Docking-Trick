#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build SIM_rpod against the trickified JEOD library.
#
#   sim/build.sh              incremental; switches to a clean build by itself
#                             when a model header, S_define or S_overrides.mk
#                             changed
#   sim/build.sh --clean      always rebuild the sim from scratch (~1-2 min)
#   sim/build.sh --distclean  remove everything Trick generated (build tree,
#                             executable, RUN_* recordings and logs; each RUN_*
#                             input.py stays) and stop; nothing is built
#
# Why the automatic clean: Trick's generated attribute tables for the sim
# objects (io_S_source.cpp) hold member offsets, and an incremental build does
# not regenerate them when a model header's layout changes. The sim then runs
# with stale offsets: input-file settings and recorded values land in the
# wrong place without any error.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SIM_DIR="$ROOT/sim/SIM_rpod"

# Inside the shipped image (docker/sim.Dockerfile) the sim is already built,
# and there is no compiler
if [ "${RPOD_PREBUILT:-0}" = 1 ]; then
    echo "build.sh: using the prebuilt simulation"
    exit 0
fi

GENERATED=(build .trick trick.zip S_source.hh S_sie.resource makefile)

CLEAN=0
case "${1:-}" in
    "") ;;
    --clean) CLEAN=1 ;;
    --distclean)
        cd "$SIM_DIR"
        shopt -s nullglob
        rm -rf "${GENERATED[@]}" S_main_*.exe DP_Product MONTE_*
        for run in RUN_*/; do
            find "$run" -mindepth 1 -maxdepth 1 ! -name input.py -exec rm -rf {} +
        done
        echo "build.sh: removed the build tree, executable and RUN_* outputs in $SIM_DIR"
        exit 0
        ;;
    *)
        echo "usage: sim/build.sh [--clean | --distclean]" >&2
        exit 2
        ;;
esac

# shellcheck source=/dev/null
source "$ROOT/scripts/env.sh"
cd "$SIM_DIR"

IO="$(find build -name io_S_source.cpp 2>/dev/null | head -1 || true)"
if [ -z "$IO" ]; then
    CLEAN=1
elif [ -n "$(find S_define S_overrides.mk "$ROOT/sim/models" -newer "$IO" \( -name '*.hh' -o -name '*.h' -o -name S_define -o -name S_overrides.mk \) 2>/dev/null | head -1)" ]; then
    echo "build.sh: a header or S_define changed since the last full build -> clean build"
    CLEAN=1
fi

if [ "$CLEAN" = 1 ]; then
    rm -rf "${GENERATED[@]}" S_main_*.exe
    trick-CP TRICKIFIED=1
else
    make TRICKIFIED=1
fi
