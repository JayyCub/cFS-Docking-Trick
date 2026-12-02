# Source this file to put NASA Trick and JEOD on the path for this project:
#
#   source ./env.sh
#
# Override any of these before sourcing if your installs live elsewhere.
# Trick 25.1+ and JEOD 5.4+ are required (see Docs/OPERATIONS.md).

: "${TRICK_HOME:=$HOME/Documents/NASA_Trick_Playground/trick}"
: "${JEOD_HOME:=$HOME/Documents/NASA_Trick_Playground/jeod}"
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
    [ -d "$_d" ] || echo "env.sh: WARNING: $_d does not exist" >&2
done
unset _d
