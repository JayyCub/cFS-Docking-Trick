# Build and run environment for the RPOD flight software (fsw/).
#
# The image holds only the Linux toolchain; the source tree is mounted at
# /cfs by scripts/cfs-dev.sh, so edits on the host are seen without a rebuild.
# scripts/cfs-dev.sh rebuilds this image when this file changes.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

# gcc/libc6-dev/make/cmake: the cFE CMake build (C99, -Werror)
# git: cFE stamps module versions with "git describe"
# python3: tools that run next to the flight software in CI (SimLink smoke test)
RUN apt-get update && apt-get install -y --no-install-recommends \
        gcc \
        libc6-dev \
        make \
        cmake \
        git \
        python3 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /cfs

CMD ["/bin/bash"]
