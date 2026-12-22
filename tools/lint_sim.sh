#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Compiler warnings for the RPOD sim models, without building the sim:
# clang (or $CXX) -fsyntax-only with strict warnings over every
# sim/models/rpod/**/*.cc, against the Trick and JEOD headers env.sh finds.
#
#   tools/lint_sim.sh            # all models
#   tools/lint_sim.sh FILE.cc..  # just these
#
# Trick and JEOD headers are included as system headers, so only warnings in
# this project's code are reported. The sim build itself (sim/build.sh) only
# has JEOD's -Wall; this adds -Wextra -Wshadow and friends. Exit status 1 if
# any file has a warning or error.

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# shellcheck source=/dev/null
source "$ROOT/scripts/env.sh"
CXX="${CXX:-clang++}"
command -v "$CXX" >/dev/null || { echo "lint_sim: $CXX not found (set CXX)"; exit 2; }
command -v trick-config >/dev/null || { echo "lint_sim: trick-config not found; check TRICK_HOME"; exit 2; }

# Same defines and include paths as the sim build (S_overrides.mk), minus code
# generation flags.
read -r -a TRICK_FLAGS <<<"$(trick-config --cflags | sed 's/-fcolor-diagnostics//')"
FLAGS=(-std=c++17 -fsyntax-only
       -Wall -Wextra -Wshadow -Wpedantic -Wimplicit-fallthrough -Wdouble-promotion
       "${TRICK_FLAGS[@]}"
       -isystem "$JEOD_HOME/models"
       -I"$ROOT/sim/models"
       -I"$ROOT/sim/models/rpod/simlink/shim"
       -I"$ROOT/fsw/apps/sim_io/fsw/inc")

if [ $# -gt 0 ]; then
    FILES=("$@")
else
    FILES=()
    while IFS= read -r f; do FILES+=("$f"); done < <(find "$ROOT/sim/models/rpod" -name '*.cc' | sort)
fi

bad=0
for f in "${FILES[@]}"; do
    out="$("$CXX" "${FLAGS[@]}" "$f" 2>&1)"
    if [ -n "$out" ]; then
        echo "$out"
        bad=1
    else
        echo "ok    ${f#"$ROOT"/}"
    fi
done
[ "$bad" = 0 ] && echo "lint_sim: no warnings" || echo "lint_sim: warnings above"
exit "$bad"
