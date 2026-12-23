#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Run a command in the flight-software container (fsw/ mounted at /cfs).
#
#   scripts/cfs-dev.sh                 a shell in the container
#   scripts/cfs-dev.sh make            build the flight software (fsw/build/exe)
#   scripts/cfs-dev.sh make unit-test  build and run the unit tests
#
# With no other options this starts the container named cfs-dev with the
# flight-computer ports published, which is how run.sh and
# tools/closed_loop.sh start the flight software. Environment:
#   CFS_CONTAINER   container name (default cfs-dev)
#   CFS_NO_PORTS=1  publish no ports (builds and tests next to a running cFS)
#   RPOD_NATIVE_CFS=1  no container: run the command in fsw/ right here. Set
#                   inside the all-in-one image (docker/sim.Dockerfile), which
#                   is itself the flight-software container.
#
# Ports:
#   5005/udp  host -> container  the simulation's SIM_STATE frames (SIM_IO)
#   1234/udp  host -> container  ground commands (CI_LAB)
#   5006/udp, 2234/udp  container -> host via host.docker.internal: valve
#             commands to the simulation (SIM_IO), telemetry to the ground (TO_LAB)
#
# The image (docker/Dockerfile) is built on first use and rebuilt whenever the
# Dockerfile changes: the image carries a label with the Dockerfile's hash.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
if [ "${RPOD_NATIVE_CFS:-0}" = 1 ]; then
    cd "$ROOT/fsw"
    exec "${@:-/bin/bash}"
fi

IMAGE="cfs-dev"
CONTAINER="${CFS_CONTAINER:-cfs-dev}"
DOCKERFILE="$ROOT/docker/Dockerfile"

want="$(cksum <"$DOCKERFILE" | cut -d' ' -f1)"
have="$(docker image inspect -f '{{index .Config.Labels "rpod.dockerfile"}}' "$IMAGE" 2>/dev/null || true)"
if [ "$want" != "$have" ]; then
    echo "==> Building the $IMAGE image (docker/Dockerfile changed or image missing)"
    # No build context: the Dockerfile copies nothing in.
    docker build --label "rpod.dockerfile=$want" -t "$IMAGE" - <"$DOCKERFILE"
fi

# Docker refuses -t without a terminal (run.sh and the test scripts have none).
TTY_FLAGS=()
[ -t 0 ] && [ -t 1 ] && TTY_FLAGS=(-it)

PORT_FLAGS=(-p 5005:5005/udp -p 1234:1234/udp)
[ "${CFS_NO_PORTS:-0}" = 1 ] && PORT_FLAGS=()

# On Linux, build as the calling user so fsw/build is not owned by root.
# (Docker Desktop on macOS maps ownership itself.)
USER_FLAGS=()
if [ "$(uname -s)" = "Linux" ]; then
    USER_FLAGS=(--user "$(id -u):$(id -g)" -e HOME=/tmp)
fi

exec docker run --rm ${TTY_FLAGS[@]+"${TTY_FLAGS[@]}"} \
    --name "$CONTAINER" \
    -v "$ROOT/fsw:/cfs" \
    ${PORT_FLAGS[@]+"${PORT_FLAGS[@]}"} \
    ${USER_FLAGS[@]+"${USER_FLAGS[@]}"} \
    --sysctl fs.mqueue.msg_max=256 \
    --add-host=host.docker.internal:host-gateway \
    "$IMAGE" \
    "${@:-/bin/bash}"
