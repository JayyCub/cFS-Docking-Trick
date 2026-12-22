# SPDX-License-Identifier: Apache-2.0
# shellcheck shell=bash
# Source this file to put NASA Trick and JEOD on the path for this project:
#
#   source scripts/env.sh
#
# Trick 25.1+ and JEOD 5.4+ are required (installing: docs/OPERATIONS.md,
# "Installing Trick and JEOD"). Where they are found, in order:
#   TRICK_HOME  1. TRICK_HOME if already set
#               2. the install that holds the trick-CP on PATH ($TRICK_HOME/bin)
#               3. ~/Documents/NASA_Trick_Playground/trick
#   JEOD_HOME   1. JEOD_HOME if already set
#               2. a "jeod" directory next to TRICK_HOME
#               3. ~/Documents/NASA_Trick_Playground/jeod
# Works when sourced from bash or zsh, including under set -eu.

if [ -z "${TRICK_HOME:-}" ]; then
    _cp="$(command -v trick-CP 2>/dev/null || true)"
    if [ -n "$_cp" ] && [ -x "$_cp" ]; then
        TRICK_HOME="$(cd "$(dirname "$_cp")/.." && pwd)"
    else
        TRICK_HOME="$HOME/Documents/NASA_Trick_Playground/trick"
    fi
    unset _cp
fi
if [ -z "${JEOD_HOME:-}" ]; then
    if [ -d "$(dirname "$TRICK_HOME")/jeod" ]; then
        JEOD_HOME="$(dirname "$TRICK_HOME")/jeod"
    else
        JEOD_HOME="$HOME/Documents/NASA_Trick_Playground/jeod"
    fi
fi
export TRICK_HOME JEOD_HOME

case ":$PATH:" in
    *":$TRICK_HOME/bin:"*) ;;
    *) export PATH="$TRICK_HOME/bin:$PATH" ;;
esac

# Trick's Java tools (trick-tv, trick-dp, trick-simcontrol) need JAVA_HOME.
if [ -z "${JAVA_HOME:-}" ] && [ -x /usr/libexec/java_home ]; then
    JAVA_HOME="$(/usr/libexec/java_home 2>/dev/null)" && export JAVA_HOME
fi

# Build in parallel; JEOD alone is several hundred translation units.
: "${MAKEFLAGS:=-j$(sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)}"
export MAKEFLAGS

for _d in "$TRICK_HOME" "$JEOD_HOME"; do
    if [ ! -d "$_d" ]; then
        echo "env.sh: WARNING: $_d does not exist. Set TRICK_HOME / JEOD_HOME, or see" \
            "docs/OPERATIONS.md (Installing Trick and JEOD)." >&2
    fi
done
unset _d
