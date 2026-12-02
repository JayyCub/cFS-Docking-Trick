#!/usr/bin/env bash
# Build SIM_rpod against the trickified JEOD library.
#
#   sim/build.sh            incremental; switches to a clean build by itself when
#                           a model header, S_define or S_overrides.mk changed
#   sim/build.sh --clean    always rebuild the sim from scratch (~1-2 min)
#
# Why the automatic clean: Trick's generated attribute tables for the sim
# objects (io_S_source.cpp) hold member offsets, and an incremental build does
# not regenerate them when a model header's layout changes. The sim then runs
# with stale offsets: input-file settings and recorded values land in the
# wrong place without any error.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=/dev/null
source "$ROOT/env.sh"
cd "$ROOT/sim/SIM_rpod"

IO="$(find build -name io_S_source.cpp 2>/dev/null | head -1 || true)"
CLEAN=0
[ "${1:-}" = "--clean" ] && CLEAN=1
if [ -z "$IO" ]; then
    CLEAN=1
elif [ -n "$(find S_define S_overrides.mk "$ROOT/sim/models" -newer "$IO" \( -name '*.hh' -o -name '*.h' -o -name S_define -o -name S_overrides.mk \) 2>/dev/null | head -1)" ]; then
    echo "build.sh: a header or S_define changed since the last full build -> clean build"
    CLEAN=1
fi

if [ "$CLEAN" = 1 ]; then
    rm -rf build .trick trick.zip S_source.hh S_sie.resource makefile S_main_*.exe
    trick-CP TRICKIFIED=1
else
    make TRICKIFIED=1
fi
