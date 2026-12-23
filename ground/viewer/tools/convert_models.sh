#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Convert the ISS FBX model (from NASA's 3D Resources) to a compressed glTF
# binary for the viewer. Dragon is built in code: see crew_dragon.js.
#
# The FBX file came from the retired Unity project and lives in git history
# as a Git LFS object: `git show` alone gives the ~130-byte LFS pointer, not the
# model. Pipe it through `git lfs smudge` (needs git-lfs and access to the LFS
# store this repository was cloned from):
#   git show e70e1f0:cFS_DockingSim/Assets/Models/ISS/ISS_Reduced.fbx | git lfs smudge > ISS_Reduced.fbx
#
#   FBX2glTF -> meshopt geometry compression -> WebP textures, max 1024 px.
#   tools/convert_models.sh <dir with ISS_Reduced.fbx>
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="${1:?usage: convert_models.sh <fbx dir>}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
PAIRS="ISS_Reduced:iss"
for pair in $PAIRS; do
    in="$SRC/${pair%%:*}.fbx"
    size=$(($(wc -c < "$in")))
    if [ "$size" -lt 1024 ] || [ "$(head -c 64 "$in" | grep -c "git-lfs.github.com")" -gt 0 ]; then
        echo "$in is a Git LFS pointer ($size bytes), not the model: see the 'git lfs smudge' lines at the top of $0" >&2
        exit 1
    fi
done
B=node_modules/fbx2gltf/bin/$(uname -s)/FBX2glTF
chmod +x "$B"
for pair in $PAIRS; do
    in="${pair%%:*}"; out="${pair##*:}"
    cp "$SRC/$in.fbx" "$TMP/"          # FBX2glTF unpacks textures next to its input
    "$B" --binary --input "$TMP/$in.fbx" --output "$TMP/$out" >/dev/null
    npx gltf-transform optimize "$TMP/$out.glb" "assets/$out.glb" \
        --compress meshopt --texture-compress webp --texture-size 1024 >/dev/null
    ls -lh "assets/$out.glb"
done
