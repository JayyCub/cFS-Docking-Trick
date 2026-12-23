# syntax=docker/dockerfile:1
# SPDX-License-Identifier: Apache-2.0
#
# The whole simulator in one image: NASA Trick and JEOD, the flight software
# (cFS), the ground console and the viewer. Used through compose.yaml:
#
#   docker compose up                                   fly it: http://localhost:8080
#   docker compose run --rm rpod tools/closed_loop.sh   one unattended docking
#
# docker/Dockerfile is a different image: only the flight software's toolchain,
# with the source mounted, for development next to a native Trick.
#
# Stages, slowest and least often changed first; only the last is shipped:
#   toolchain  compilers, and Trick built from a pinned commit
#   jeod       JEOD and its compiled ("trickified") library
#   build      this repository's sim and flight software
#   runtime    the two executables, the ground tools and Trick's run-time files

FROM ubuntu:22.04 AS toolchain
ENV DEBIAN_FRONTEND=noninteractive
# Compiler jobs at once; the default uses every core Docker has. Lower it on a
# machine you are using, or with under 1 GB of memory per core:
#   docker compose build --build-arg JOBS=4
ARG JOBS
RUN apt-get update && apt-get install -y --no-install-recommends \
        bison ca-certificates clang cmake curl flex g++ gcc git libc6-dev \
        libclang-dev libudunits2-dev libxml2-dev llvm llvm-dev make perl \
        procps python3 python3-dev swig zip zlib1g-dev \
    && rm -rf /var/lib/apt/lists/*

# The commit the results in docs/ were flown with (Trick 25.1 development)
ARG TRICK_COMMIT=6b248b90d18fd2a88d742872682a23884f063ebd
ENV TRICK_HOME=/opt/trick JEOD_HOME=/opt/jeod PYTHON_VERSION=3
RUN git init -q "$TRICK_HOME" && cd "$TRICK_HOME" \
    && git fetch -q --depth 1 https://github.com/nasa/trick.git "$TRICK_COMMIT" \
    && git checkout -q FETCH_HEAD \
    && ./configure --without-x --disable-java \
    && make -j"${JOBS:-$(nproc)}" \
    && rm -rf .git trick_sims test

FROM toolchain AS jeod
ARG JOBS
ARG JEOD_TAG=jeod_v5.4.2
RUN git clone -q --depth 1 --branch "$JEOD_TAG" https://github.com/nasa/jeod.git "$JEOD_HOME" \
    && rm -rf "$JEOD_HOME/.git" "$JEOD_HOME/docs" "$JEOD_HOME/verif"
RUN PATH="$TRICK_HOME/bin:$PATH" MAKEFLAGS="-j${JOBS:-$(nproc)}" make -C "$JEOD_HOME/trickified"
# JEOD's model library: the command its S_overrides would run during the first
# sim build, done here so that a sim edit does not repeat it. Debug is what
# those overrides choose for this sim, and what the results in docs/ flew with.
RUN cpu="$("$TRICK_HOME/bin/trick-gte" TRICK_HOST_CPU)" \
    && PATH="$TRICK_HOME/bin:$PATH" MAKEFLAGS="-j${JOBS:-$(nproc)}" make -C "$JEOD_HOME" \
        -f bin/jeod/makefile BUILD_TYPE=Debug BUILD_DIR="$JEOD_HOME/build_$cpu" \
        INSTALL_DIR="$JEOD_HOME/lib_jeod_$cpu" TRICK_BUILD=1 \
    && rm -rf "$JEOD_HOME/build_$cpu"

FROM jeod AS build
ARG JOBS
WORKDIR /rpod
# Only what each build reads, so a ground or docs edit rebuilds neither
COPY scripts scripts
COPY sim sim
COPY fsw/apps/sim_io/fsw/inc fsw/apps/sim_io/fsw/inc
RUN MAKEFLAGS="-j${JOBS:-$(nproc)}" sim/build.sh
COPY fsw fsw
RUN make -C fsw -j"${JOBS:-$(nproc)}"
# What JEOD needs at run time, at the paths compiled into the sim: its generated
# Python modules (one zip) and the planet ephemerides (loaded when the sim starts)
RUN mkdir /opt/jeod-runtime && cd "$JEOD_HOME" \
    && cp -r --parents trickified/python_* lib_jeod_*/de4xx_lib /opt/jeod-runtime \
    && mkdir /opt/jeod-runtime/models

# What flying needs, without compilers or sources of Trick and JEOD
FROM ubuntu:22.04 AS runtime
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        curl libpython3.10 libudunits2-0 libxml2 procps python3 zlib1g \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/trick/share /opt/trick/share
COPY --from=build /opt/trick/lib /opt/trick/lib
COPY --from=build /opt/trick/bin/trick-CP /opt/trick/bin/trick-CP
WORKDIR /rpod
COPY . .
COPY --from=build /rpod/sim/SIM_rpod sim/SIM_rpod
COPY --from=build /rpod/fsw/build/exe fsw/build/exe
COPY --from=build /opt/jeod-runtime /opt/jeod

# cFS, Trick and the ground tools share this container: the flight software's
# host.docker.internal is loopback (compose.yaml), and so is telemetry.
# RPOD_PREBUILT: there is nothing here to build with, so the scripts do not try.
ENV TRICK_HOME=/opt/trick JEOD_HOME=/opt/jeod RPOD_NATIVE_CFS=1 RPOD_PREBUILT=1 \
    RPOD_TLM_DEST=127.0.0.1 RPOD_HTTP_HOST=0.0.0.0 RPOD_NO_BROWSER=1
EXPOSE 8080 8090
CMD ["./run.sh"]
