#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Convert the Dragon and ISS FBX models to compressed glTF binaries for the
# viewer. Sources: the ISS model is from NASA's 3D Resources; the Dragon model
# is from a Kerbal Space Program mod.
#
# The FBX files came from the retired Unity project and live in git history
# as Git LFS objects: `git show` alone gives the ~130-byte LFS pointer, not the
# model. Pipe it through `git lfs smudge` (needs git-lfs and access to the LFS
# store this repository was cloned from):
#   git show e70e1f0:cFS_DockingSim/Assets/Models/Dragon/Dragon_packaged.fbx | git lfs smudge > Dragon_packaged.fbx
#   git show e70e1f0:cFS_DockingSim/Assets/Models/ISS/ISS_Reduced.fbx | git lfs smudge > ISS_Reduced.fbx
#
#   FBX2glTF -> meshopt geometry compression -> WebP textures, max 1024 px.
#   tools/convert_models.sh <dir with Dragon_packaged.fbx and ISS_Reduced.fbx>
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="${1:?usage: convert_models.sh <fbx dir>}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
PAIRS="Dragon_packaged:dragon ISS_Reduced:iss"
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
