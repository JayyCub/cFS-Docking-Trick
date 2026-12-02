#!/usr/bin/env bash
# Convert the Dragon and ISS FBX models to compressed glTF binaries for the
# viewer. The FBX sources came from the retired Unity project; get them back
# from git history if you need to regenerate the GLBs:
#   git show e70e1f0:cFS_DockingSim/Assets/Models/Dragon/Dragon_packaged.fbx > Dragon_packaged.fbx
#   git show e70e1f0:cFS_DockingSim/Assets/Models/ISS/ISS_Reduced.fbx > ISS_Reduced.fbx
#
#   FBX2glTF -> meshopt geometry compression -> WebP textures, max 1024 px.
#   tools/convert_models.sh <dir with Dragon_packaged.fbx and ISS_Reduced.fbx>
set -euo pipefail
cd "$(dirname "$0")/.."
SRC="${1:?usage: convert_models.sh <fbx dir>}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
B=node_modules/fbx2gltf/bin/$(uname -s)/FBX2glTF
chmod +x "$B"
for pair in "Dragon_packaged:dragon" "ISS_Reduced:iss"; do
    in="${pair%%:*}"; out="${pair##*:}"
    cp "$SRC/$in.fbx" "$TMP/"          # FBX2glTF unpacks textures next to its input
    "$B" --binary --input "$TMP/$in.fbx" --output "$TMP/$out" >/dev/null
    npx gltf-transform optimize "$TMP/$out.glb" "assets/$out.glb" \
        --compress meshopt --texture-compress webp --texture-size 1024 >/dev/null
    ls -lh "assets/$out.glb"
done
